"""Executor-thread state machine for app-managed SLAM and frozen-map operation.

Disk work / process waits run on one worker. ROS futures are polled by the normal
executor; no nested spin and no blocking waits in the manual-control watchdog.
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import fcntl
import math
import time
import uuid

from .map_store import MapStore
from .managed_process import ManagedProcess, export_map
from .task_catalog import TASK_CONFIGS, task_catalog
from .tracks import SurveyTrack, TaskTrack

READ_ACTIONS = {"list", "preview"}


class RuntimeControl:
    def _init_runtime(self):
        defaults = dict(managed_runtime=False, workspace_root="", map_timezone="Asia/Shanghai",
                        scan_topic="/pavo2_scan", output_enabled=False, publish_lidar_tf=True, use_rtk=True,
                        use_wt102_heading=False, start_wt102_driver=True, wt102_port="/dev/ttyTHS1",
                        mapping_resolution=.05, rectangle_config="", l_config="", patrol_config="", localization_config="")
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.runtime_enabled = bool(self.get_parameter("managed_runtime").value)
        self.survey_status = None
        self.survey_track = SurveyTrack()
        self.runtime_pending = None
        self.runtime_process = None
        self.feature_processes = {}
        self.catalog_future = None
        self.runtime_pool = None
        self.runtime_lock = None
        self.runtime_epoch_ns = 0
        self.runtime_accept_map = False
        self.runtime_scan_received = 0.
        self.runtime_scan_valid = False
        self.runtime_last_scan_ns = 0
        self.runtime = dict(mode="idle", phase="IDLE", session_id="", current_map="",
                            message="等待建图或选择地图", last_saved=None, last_operation=None)
        if not self.runtime_enabled:
            return
        from cartographer_ros_msgs.srv import WriteState
        self.write_state_type = WriteState
        self.write_state_client = self.create_client(WriteState, "/write_state")
        self.map_store = MapStore(self.get_parameter("workspace_root").value,
                                  self.get_parameter("map_timezone").value)
        self.runtime_log = self.map_store.root.parent / "log" / "operator_runtime"
        self.runtime_log.mkdir(parents=True, exist_ok=True)
        self.runtime_lock = open(self.map_store.root / ".operator-runtime.lock", "a")
        try:
            fcntl.flock(self.runtime_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            self.runtime_lock.close()
            raise RuntimeError("该工作空间已有运行管理实例") from exc
        self.runtime_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="operator-runtime")
        resolution = float(self.get_parameter("mapping_resolution").value)
        if not math.isfinite(resolution) or not .01 <= resolution <= .5:
            raise ValueError("mapping_resolution 必须在 0.01 至 0.5 米之间")

    def _runtime_busy(self):
        pending = getattr(self, "runtime_pending", None)
        return bool(pending and pending["packet"]["action"] not in READ_ACTIONS)

    def _runtime_task_allowed(self):
        return (not getattr(self, "runtime_enabled", False) or
                (self.runtime["mode"] == "localization" and self.runtime["phase"] == "LOCALIZATION"
                 and not self._runtime_busy()))

    def _runtime_scan(self, message):
        if not self.runtime_enabled:
            return
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        previous = self.runtime_last_scan_ns
        self.runtime_last_scan_ns = stamp
        self.runtime_scan_received = time.monotonic()
        age = self.get_clock().now().nanoseconds - stamp
        self.runtime_scan_valid = (
            message.header.frame_id == "pavo2s_frame" and len(message.ranges) > 1
            and all(math.isfinite(x) for x in (message.angle_min, message.angle_max,
                                               message.angle_increment, message.range_min, message.range_max))
            and message.angle_increment != 0 and 0 <= message.range_min < message.range_max
            and abs(message.angle_min + (len(message.ranges)-1)*message.angle_increment - message.angle_max)
                <= max(.0001, abs(message.angle_increment)*1.5)
            and stamp > previous and 0 <= age < 500_000_000
            and any(x > 0 and message.range_min <= x <= message.range_max for x in message.ranges))

    def _survey_update(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp >= self.runtime_epoch_ns:
            self.survey_status = (stamp, dict(source=msg.source, trajectory_id=msg.trajectory_id, registered=msg.registered,
                                              position_fresh=msg.position_fresh, heading_valid=msg.heading_valid,
                                              gyro_calibrated=msg.gyro_calibrated,
                                              water_updating=msg.water_updating,
                                              water_capacity_exceeded=msg.water_capacity_exceeded,
                                              water_observations=msg.water_observations))

    def _survey_view(self):
        status = getattr(self, "survey_status", None)
        if status and 0 <= self.get_clock().now().nanoseconds - status[0] < 500_000_000:
            return status[1]
        return {}

    def _runtime_scan_fresh(self):
        return self.runtime_scan_valid and time.monotonic() - self.runtime_scan_received < .5

    def _runtime_reset(self):
        self.runtime_epoch_ns = self.get_clock().now().nanoseconds
        self.runtime_accept_map = False
        self.map_data = self.map_signature = self.pose = None
        self.map_revision += 1
        if hasattr(self, "map_stream"):
            self.map_stream.reset()
        self.survey_status = None
        self.survey_track = SurveyTrack()
        self._last_tracks = None
        if self.catalog_future is not None:
            self.catalog_future.cancel()
            self.catalog_future = None
        self.runtime.pop("available_tasks", None)
        if self.runtime.get("mode") in ("idle", "error"):
            self.runtime.pop("water_mode", None)
            self.runtime.pop("no_echo_radius_m", None)
            self.runtime.pop("water_resolution_m", None)
        self.task_unavailable_reasons = {}
        self.patrol_plan = {}
        self.tf_buffer.clear()
        self.tasks, self.task_received = {}, {}
        self.localization, self.localization_received = {}, 0.
        self.initial_pose_stamp = None
        self.task_tracks = {kind: TaskTrack() for kind in self.task_tracks}
        # Callers have confirmed no active/uncertain task before a mode switch.
        self.hub.broadcast(dict(type="map", map=None, runtime_session_id=self.runtime["session_id"]))

    def _runtime_conflicts(self):
        names = self.get_node_names()
        prefixes = ("cartographer", "pool_localization", "pool_controller", "l_controller", "area_patrol", "pool_perception", "l_perception")
        conflicts = [name for name in names if name.startswith(prefixes)]
        if self.get_parameter("publish_lidar_tf").value and "base_to_lidar_planar" in names:
            conflicts.append("base_to_lidar_planar")
        if self.count_publishers("/map"):
            conflicts.append("/map 已有发布者")
        if self.count_publishers("/f1/water_map"):
            conflicts.append("/f1/water_map 已有发布者")
        return conflicts

    def _runtime_request(self, client, packet):
        if not self.runtime_enabled:
            self._rpc_reply(client, packet, False, "请使用 operator_system.launch.py 启用建图与选图")
            return
        previous = self.operation_replies.get((client, packet["request_id"]))
        if previous:
            if previous[0] == packet:
                self.hub.send(client, previous[1])
            else:
                self.hub.send(client, dict(type="reply", op="mapping", request_id=packet["request_id"],
                                          success=False, message="request_id 已用于其他操作"))
            return
        pending = self.runtime_pending
        if pending:
            duplicate = pending["client"] == client and pending["packet"] == packet
            self.hub.send(client, dict(type="reply", op="mapping", request_id=packet["request_id"],
                success=duplicate, pending=duplicate, message="已有地图操作处理中"))
            return
        action = packet["action"]
        try:
            if action not in READ_ACTIONS:
                if self.command_pending or self.task_locks or self.uncertain_tasks:
                    raise ValueError("请先取消清洗任务并等待确认")
                if self.runtime["mode"] == "localization":
                    for kind in self.runtime.get("task_kinds", []):
                        if not self._source_fresh(self.tasks.get(kind, {}), self.task_received.get(kind, 0)):
                            raise ValueError("清洗控制器状态未确认，禁止切换模式")
                if action == "locate" and (self.runtime["phase"] != "MAP_LOADED" or
                                            packet["session_id"] != self.runtime["session_id"]):
                    raise ValueError("请先加载要定位的地图")
                if action == "enable_task":
                    self._check_feature_request(packet)
                if action in ("save", "save_end", "discard") and self.runtime["mode"] != "mapping":
                    raise ValueError("当前未处于建图模式")
                if action in ("start", "load") and self.runtime["mode"] == "mapping":
                    raise ValueError("请先保存并结束，或明确放弃当前建图")
                if action == "delete":
                    if not packet.get("confirm"):
                        raise ValueError("删除地图需要明确确认")
                    if packet["name"] == self.runtime.get("current_map"):
                        raise ValueError("请先卸载当前地图，再删除")
                if action == "unload" and self.runtime["mode"] not in ("map", "localization", "error", "idle"):
                    raise ValueError("请先保存或放弃当前建图")
                if action == "start" and not self._runtime_scan_fresh():
                    raise ValueError("雷达无新鲜有效扫描，请检查雷达状态")
                if action == "discard" and not packet.get("confirm"):
                    raise ValueError("放弃建图需要明确确认")
                if action in ("save", "save_end"):
                    MapStore.name(packet.get("name", ""))
                    if self.runtime.get("water_mode") == "outdoor" and not self._survey_view().get("water_observations"):
                        raise ValueError("等待岸边配准及有效的水域扫描，请检查固定解、IMU 和雷达")
                    if self.runtime.get("water_mode") == "indoor" and not (self.map_data or {}).get("has_measured_free"):
                        raise ValueError("尚无确认的空闲栅格，请继续缓慢探索")
                    observation = self._runtime_scan_fresh() or self._survey_view().get("source") == "gnss_imu"
                    if not self.map_data or not self.pose or not observation:
                        raise ValueError("当前地图、位姿或雷达未就绪，暂不能保存新快照")
                self._stop_manual("mapping_" + action)
            self.runtime_pending = dict(client=client, packet=packet, stage="handover",
                                        since=time.monotonic())
            if action in READ_ACTIONS:
                self._runtime_begin()
        except Exception as exc:
            self._rpc_reply(client, packet, False, str(exc))

    def _runtime_work(self, function, stage):
        self.runtime_pending.update(stage=stage, future=self.runtime_pool.submit(function))

    def _runtime_begin(self):
        packet = self.runtime_pending["packet"]
        action = packet["action"]
        if action == "list":
            def listing():
                entries = self.map_store.catalog()
                for transaction in self.map_store.recovered():
                    entries.append(dict(name=transaction["name"], valid=False, recoverable=True,
                        snapshot_id=Path(transaction["directory"]).name.removeprefix(".snapshot-"),
                        saved_at="", reason="快照已保留，可重试栅格导出"))
                return entries
            self._runtime_work(listing, "list")
        elif action == "delete":
            self._runtime_work(lambda: self.map_store.delete(packet["name"], packet.get("snapshot_id", "")), "deleted")
        elif action == "unload":
            self._runtime_stop("stopped")
        elif action == "preview":
            self._runtime_work(lambda: self.map_store.preview(packet["name"]), "preview")
        elif action == "load":
            self._runtime_work(lambda: self.map_store.display_map(packet["name"]), "prepared")
        elif action == "locate":
            if self._runtime_conflicts():
                raise ValueError("已有定位或任务节点，请等待其退出")
            self.runtime_pending["saved_raster"] = self.map_data
            self.runtime_epoch_ns = self.get_clock().now().nanoseconds
            self.runtime_accept_map = True
            self.runtime.update(mode="localization", phase="STARTING", message="正在启动定位")
            self._runtime_launch("fixed_map", self.runtime["current_map"], "spawned")
        elif action == "enable_task":
            self._check_feature_request(packet)
            kind = packet["task_type"]
            self._runtime_launch(kind, self.runtime["current_map"], "feature_spawned")
        elif action == "start":
            self._runtime_switch()
        elif action == "discard":
            self._runtime_stop("discarded")
        elif action in ("save", "save_end"):
            self.runtime.update(phase="SAVING", message="准备保存快照")
            track = getattr(self, "survey_track", None)
            samples = list(track.samples) if track else []
            mode = self.runtime.get("water_mode", "legacy")
            self._runtime_work(lambda: self.map_store.reserve(packet.get("name", ""), samples, mode), "reserved")
        elif action == "retry_export":
            def recovered():
                candidates = [t for t in self.map_store.recovered() if t["name"] == packet["name"]]
                if len(candidates) != 1:
                    raise ValueError("没有唯一可重试快照")
                return candidates[0]
            self._runtime_work(recovered, "retry")

    def _runtime_stop(self, stage):
        self.runtime_accept_map = False
        self.runtime.update(phase="STOPPING", message="正在退出当前模式")
        process = self.runtime_process
        children = list(self.feature_processes.values())
        def stop():
            for child in children:
                child.stop()
            if process:
                process.stop()
        self._runtime_work(stop, stage)

    def _runtime_switch(self):
        if self.command_pending or self.task_locks or self.uncertain_tasks:
            raise ValueError("准备地图期间任务状态改变，请先取消任务")
        if self.runtime_process:
            self._runtime_stop("stopped")
        else:
            self.runtime_pending.update(stage="stopped", future=None)

    def _runtime_spawn(self):
        packet = self.runtime_pending["packet"]
        resolution = packet.get("water_resolution_m", self.get_parameter("mapping_resolution").value)
        self.runtime.update(mode="mapping", phase="STARTING", session_id=uuid.uuid4().hex,
                            water_mode=packet.get("water_mode", "legacy"),
                            no_echo_radius_m=packet.get("no_echo_radius_m"),
                            water_resolution_m=resolution if packet.get("water_mode") == "outdoor" else None,
                            current_map="", message="启动建图", task_kinds=[])
        self._runtime_reset()
        self.runtime_accept_map = True
        self._runtime_launch("mapping", "", "spawned")

    def _runtime_launch(self, mode, name, stage):
        arguments = ["ros2", "launch", "f1_operator_gateway", "operator_mode.launch.py",
                     "mode:=" + mode]
        for key in ("scan_topic", "publish_lidar_tf", "use_rtk", "output_enabled",
                    "rectangle_config", "l_config", "patrol_config", "localization_config"):
            value = self.get_parameter(key).value
            if value != "":
                arguments.append(f"{key}:={str(value).lower() if isinstance(value, bool) else value}")
        resolution = self.runtime.get("water_resolution_m") or self.get_parameter("mapping_resolution").value
        arguments.append("resolution:=" + str(resolution))
        water_mode = self.runtime.get("water_mode", "legacy")
        if mode == "mapping" and water_mode in ("indoor", "outdoor"):
            arguments.append("water_mode:=" + water_mode)
            if water_mode == "outdoor":
                arguments.append("no_echo_radius_m:=" + str(self.runtime.get("no_echo_radius_m") or 3.))
        if self.get_parameter("use_wt102_heading").value or water_mode in ("indoor", "outdoor"):
            arguments.extend(["use_wt102_heading:=true", "wt102_port:=" + self.get_parameter("wt102_port").value])
            if not self.get_parameter("start_wt102_driver").value:
                arguments.append("start_wt102_driver:=false")
        if name:
            arguments.append("map:=" + str(self.map_store.path(name)))
        filename = self.runtime["session_id"]
        if mode in TASK_CONFIGS:
            filename += "-" + mode
        log = self.runtime_log / (filename + ".log")
        if stage == "spawned":
            self.runtime["log_path"] = str(log)
        self._runtime_work(lambda: ManagedProcess(arguments, log), stage)

    def _check_feature_request(self, packet):
        kind = packet["task_type"]
        if (self.runtime["phase"] != "LOCALIZATION" or packet["session_id"] != self.runtime["session_id"]
                or not self._task_localized(kind, self._localization_view())):
            raise ValueError("请先在当前地图完成定位")
        if kind not in self.runtime.get("available_tasks", []):
            raise ValueError(self.task_unavailable_reasons.get(kind, "正在检查地图支持的功能"))
        if kind in self.feature_processes:
            raise ValueError("该功能已启用")
        names = {"rectangle": ("pool_controller", "pool_perception"), "l": ("l_controller", "l_perception"),
                 "area_patrol": ("area_patrol",)}
        if set(names[kind]).intersection(self.get_node_names()) or self.task_clients[kind]["start"].service_is_ready():
            raise ValueError("已有同名任务节点或服务，请等待其退出")

    def _update_features(self):
        if self.runtime["phase"] != "LOCALIZATION":
            return
        for kind, process in list(self.feature_processes.items()):
            if not process.alive():
                self.task_unavailable_reasons[kind] = "功能进程退出，日志：" + process.log_path
                self.tasks.pop(kind, None)
                self.task_received.pop(kind, None)
                self.runtime["task_kinds"].remove(kind)
                del self.feature_processes[kind]
                self.runtime_pool.submit(process.stop)
        if "available_tasks" in self.runtime:
            return
        if self.catalog_future is None:
            loc = self._localization_view()
            if loc["ready"] or loc["patrol_ready"]:
                path = str(self.map_store.path(self.runtime["current_map"]))
                configs = {k: self.get_parameter(v[0]).value for k, v in TASK_CONFIGS.items()}
                self.catalog_future = self.runtime_pool.submit(task_catalog, path, configs)
        elif self.catalog_future.done():
            try:
                self.task_unavailable_reasons = self.catalog_future.result()
            except Exception as exc:
                self.task_unavailable_reasons = dict.fromkeys(TASK_CONFIGS, str(exc))
            self.runtime["available_tasks"] = [k for k in TASK_CONFIGS if k not in self.task_unavailable_reasons]
            self.catalog_future = None

    def _runtime_export(self, transaction):
        self.runtime_pending["transaction"] = transaction
        self.runtime.update(phase="SAVING", message="正在导出并校验栅格地图")
        def export():
            resolution = self.map_store.export_resolution(transaction, self.get_parameter("mapping_resolution").value)
            export_map(transaction["stem"], resolution,
                       Path(transaction["directory"]) / "export.log")
            return self.map_store.publish(transaction)
        self._runtime_work(export, "exported")

    def _runtime_finish(self, success, message, **fields):
        pending = self.runtime_pending
        if not pending:
            return
        self.runtime_pending = None
        action = pending["packet"]["action"]
        if action not in READ_ACTIONS:
            self.runtime["last_operation"] = dict(request_id=pending["packet"]["request_id"],
                action=action, success=success, message=message)
            self.runtime["message"] = message
        if self.runtime["phase"] == "SAVING":
            self.runtime["phase"] = {"mapping": "MAPPING", "localization": "LOCALIZATION"}.get(self.runtime["mode"], "IDLE")
        self._rpc_reply(pending["client"], pending["packet"], success, message, **fields)

    def _runtime_tick(self):
        if not getattr(self, "runtime_enabled", False):
            return
        pending = self.runtime_pending
        if not pending:
            if self.runtime_process and not self.runtime_process.alive() and self.runtime["mode"] != "error":
                self._stop_manual("runtime_process_exited")
                self.runtime_accept_map = False
                self.runtime.update(mode="error", phase="ERROR", message="地图进程退出，请检查日志后重新建图或选图")
                for process in self.feature_processes.values():
                    self.runtime_pool.submit(process.stop)
                self.feature_processes.clear()
                self.runtime["task_kinds"] = []
                self._runtime_reset()
            else:
                self._update_features()
            return
        stage = pending["stage"]
        try:
            if stage == "handover":
                if self.active_client != pending["client"]:
                    self._runtime_finish(False, "操作端已断开，未执行地图操作")
                    return
                if time.monotonic() - pending["since"] > 3:
                    self._runtime_finish(False, "控制权交接超时，未执行地图操作")
                    return
                if self._manual_acquires or any(not f.done() for f in self.manual_releases):
                    return
                if self.command_pending or self.task_locks or self.uncertain_tasks:
                    self._runtime_finish(False, "清洗任务状态改变，请先取消任务")
                    return
                state = self.control_state
                if self.get_parameter("output_enabled").value and time.monotonic() - self.control_received >= .3:
                    return
                if state.get("motion_authorized"):
                    return
                self._runtime_begin()
                return
            if stage == "stopped":
                future = pending.get("future")
                if future:
                    if not future.done():
                        return
                    future.result()
                self.feature_processes.clear()
                self.runtime_process = None
                # Wait for DDS discovery to remove old owners, rather than reusing their services.
                pending.update(stage="clear_graph", since=time.monotonic())
                self._runtime_reset()
                return
            if stage == "clear_graph":
                action = pending["packet"]["action"]
                # Rendering a saved raster claims no ROS publishers or services.
                if action != "load" and self._runtime_conflicts():
                    if time.monotonic() - pending["since"] > 8:
                        raise RuntimeError("仍有建图、定位或清洗节点运行，未启动重复实例")
                    return
                if action == "unload":
                    self.runtime.update(mode="idle", phase="IDLE", current_map="", task_kinds=[],
                                        session_id=uuid.uuid4().hex)
                    self._runtime_reset()
                    self._runtime_finish(True, "当前地图已卸载，返回待机")
                elif action == "load":
                    self.runtime.update(mode="map", phase="MAP_LOADED", current_map=pending["packet"]["name"],
                                        session_id=uuid.uuid4().hex, task_kinds=[])
                    self._show_saved_raster(pending.pop("raster"))
                    self._runtime_finish(True, "地图已载入，可以开始定位")
                else:
                    self._runtime_spawn()
                return
            if stage == "ready":
                if not self.runtime_process.alive():
                    raise RuntimeError("地图进程启动失败，日志：" + self.runtime["log_path"])
                mapping = self.runtime["mode"] == "mapping"
                ready = self.write_state_client.service_is_ready() if mapping else (
                    self.map_data is not pending["saved_raster"] and self.map_data is not None
                    and self._source_fresh(self.localization, self.localization_received)
                    and self.initial_pose_client.service_is_ready())
                if ready:
                    self.runtime["phase"] = "MAPPING" if mapping else "LOCALIZATION"
                    self._runtime_finish(True, "建图已启动，请缓慢操船探索" if mapping else "定位服务已就绪，请设置初始位姿")
                elif time.monotonic() - pending["since"] > 30:
                    raise RuntimeError("地图进程就绪超时，日志：" + self.runtime["log_path"])
                return
            if stage == "feature_ready":
                kind = pending["packet"]["task_type"]
                process = self.feature_processes[kind]
                if not process.alive() or time.monotonic() - pending["since"] > 30:
                    reason = "功能启动失败或超时，日志：" + process.log_path
                    self.task_unavailable_reasons[kind] = reason
                    pending["feature_error"] = reason
                    self._runtime_work(process.stop, "feature_stopped")
                elif self._source_fresh(self.tasks.get(kind, {}), self.task_received.get(kind, 0)):
                    self.runtime["task_kinds"].append(kind)
                    self.task_unavailable_reasons.pop(kind, None)
                    self._runtime_finish(True, "所选功能已启用，请检查启动条件")
                return
            if stage == "writing":
                future = pending["future"]
                if self.runtime_process and not self.runtime_process.alive():
                    self.runtime.update(mode="error", phase="ERROR")
                    self._runtime_reset()
                    raise RuntimeError("建图进程在保存期间退出；不能确认快照完整性")
                if not future.done():
                    if time.monotonic() - pending["since"] > 120:
                        self.runtime["message"] = "快照写入超时，结果待确认；保持会话，禁止重复写入"
                    return
                response = future.result()
                if response.status.code != 0:
                    raise RuntimeError("Cartographer 保存失败：" + response.status.message)
                transaction = pending["transaction"]
                path = Path(transaction["stem"] + ".pbstream")
                if not path.is_file() or path.stat().st_size == 0:
                    raise RuntimeError("Cartographer 未产生有效 pbstream")
                self._runtime_export(transaction)
                return
            future = pending.get("future")
            if future is None or not future.done():
                return
            value = future.result()
            if stage == "list":
                self._runtime_finish(True, "地图列表已更新", maps=value, maps_directory=str(self.map_store.root))
            elif stage == "deleted":
                if (self.runtime.get("last_saved") or {}).get("name") == value["name"]:
                    self.runtime["last_saved"] = None
                self._runtime_finish(True, "地图已删除：" + value["name"], deleted=value)
            elif stage == "preview":
                self._runtime_finish(True, "地图预览已加载", preview=value, name=pending["packet"]["name"])
            elif stage == "prepared":
                pending["raster"] = value
                self._runtime_switch()
            elif stage == "locate_stopped":
                self.runtime_process = None
                self._restore_loaded_map(pending)
                self._runtime_finish(False, pending["locate_error"])
            elif stage == "feature_spawned":
                self.feature_processes[pending["packet"]["task_type"]] = value
                pending.update(stage="feature_ready", since=time.monotonic())
            elif stage == "feature_stopped":
                kind = pending["packet"]["task_type"]
                self.feature_processes.pop(kind, None)
                self.tasks.pop(kind, None)
                self.task_received.pop(kind, None)
                self._runtime_finish(False, pending["feature_error"])
            elif stage == "spawned":
                self.runtime_process = value
                pending.update(stage="ready", since=time.monotonic())
            elif stage == "reserved":
                pending["transaction"] = value
                if not self.write_state_client.service_is_ready():
                    raise RuntimeError("Cartographer 保存服务不可用")
                request = self.write_state_type.Request(filename=value["stem"] + ".pbstream", include_unfinished_submaps=True)
                pending.update(stage="writing", since=time.monotonic(), future=self.write_state_client.call_async(request))
                self.runtime["message"] = "正在写入 Cartographer 快照"
            elif stage == "retry":
                self._runtime_export(value)
            elif stage == "exported":
                self.runtime["last_saved"] = value
                if pending["packet"]["action"] == "save_end":
                    self._runtime_stop("saved_end")
                else:
                    self._runtime_finish(True, "地图已保存：" + value["name"], saved=value)
            elif stage in ("discarded", "saved_end"):
                self.runtime_process = None
                self.runtime.update(mode="idle", phase="IDLE", current_map="", task_kinds=[])
                self._runtime_reset()
                self._runtime_finish(True, "地图已保存并结束建图" if stage == "saved_end" else "已放弃当前建图；此前保存的地图保留",
                                     saved=self.runtime["last_saved"] if stage == "saved_end" else None)
        except Exception as exc:
            message = str(exc)
            if pending["packet"]["action"] == "locate" and "saved_raster" in pending and stage != "locate_stopped":
                self.runtime_accept_map = False
                if self.runtime_process:
                    pending["locate_error"] = message
                    self._runtime_work(self.runtime_process.stop, "locate_stopped")
                else:
                    self._restore_loaded_map(pending)
                    self._runtime_finish(False, message)
                return
            if pending.get("transaction"):
                message += "；快照目录：" + pending["transaction"]["directory"]
            if self.runtime["phase"] in ("STARTING", "STOPPING") or stage in ("clear_graph", "ready"):
                self.runtime.update(mode="error", phase="ERROR")
                self.runtime_accept_map = False
                self._runtime_reset()
            self._runtime_finish(False, message)

    def _restore_loaded_map(self, pending):
        self._runtime_reset()
        self.runtime.update(mode="map", phase="MAP_LOADED")
        self._show_saved_raster(pending["saved_raster"])

    def _show_saved_raster(self, raster):
        self.runtime.update(water_mode=raster.get("water_mode", "legacy"),
                            water_resolution_m=raster.get("resolution") if raster.get("water_mode") == "outdoor" else None,
                            no_echo_radius_m=raster.get("no_echo_radius_m"))
        self.map_revision += 1
        self.map_data = dict(raster, revision=self.map_revision, runtime_session_id=self.runtime["session_id"])
        self.hub.broadcast(dict(type="map", map=self.map_data, runtime_session_id=self.runtime["session_id"]))

    def _runtime_view(self):
        if not getattr(self, "runtime_enabled", False):
            return {}
        value = dict(self.runtime, busy=self._runtime_busy(), scan_fresh=self._runtime_scan_fresh(),
                     survey=self._survey_view(), map_available=self.map_data is not None, pose_fresh=self.pose is not None,
                     maps_directory=str(self.map_store.root))
        if value.get("water_mode") == "indoor" and value["mode"] == "mapping":
            value["has_measured_free"] = bool((self.map_data or {}).get("has_measured_free"))
        value["feature_errors"] = dict(self.task_unavailable_reasons)
        value["target_map"] = value["current_map"]
        if value["mode"] not in ("map", "localization") or value["phase"] in ("STOPPING", "ERROR"):
            value["current_map"] = ""
        pending = self.runtime_pending
        value["operation"] = dict(action=pending["packet"]["action"], request_id=pending["packet"]["request_id"],
                                  stage=pending["stage"]) if pending else None
        return value

    def _close_runtime(self):
        if getattr(self, "runtime_pool", None):
            # A launched process may still be returning from the worker.
            self.runtime_pool.shutdown(wait=True)
            pending = self.runtime_pending
            if pending and pending["stage"] == "spawned":
                try:
                    self.runtime_process = pending["future"].result()
                except Exception:
                    pass
            if pending and pending["stage"] == "feature_spawned":
                try:
                    pending["future"].result().stop()
                except Exception:
                    pass
            for process in self.feature_processes.values():
                process.stop()
            if self.runtime_process:
                self.runtime_process.stop()
            self.runtime_lock.close()
