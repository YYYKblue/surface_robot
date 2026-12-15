"""WebSocket transport worker for the Qt operator app."""
import json
import math
import threading
import time
import zlib
from collections import deque

try:
    from .map_decoder import MapDecoder, prepare_map
    from .network_latency import NetworkLatency
except ImportError:
    from map_decoder import MapDecoder, prepare_map
    from network_latency import NetworkLatency

try:
    from PySide6.QtCore import QThread, Signal
except ImportError:
    from PyQt5.QtCore import QThread, pyqtSignal as Signal


class SocketWorker(QThread):
    message = Signal(dict)
    status = Signal(str)
    manual_expired = Signal()

    MANUAL_PERIOD = .05
    MANUAL_TTL = .25

    def __init__(self, url, *, mock=False, parent=None):
        super().__init__(parent)
        self.url, self.mock = url, mock
        self.latency = NetworkLatency(mock=mock)
        self.commands = deque()
        self.urgent_stop = None
        self.latest_manual = None
        self.latest_manual_at = 0.
        self.manual_generation = 0
        self.manual_intent = None
        self.manual_intent_at = 0.
        self.manual_next_at = 0.
        self._manual_intent_expired = False
        self._manual_session_enabled = False
        self.connection_generation = 0
        self._connected = False
        self._active_socket = None
        self._sender_stopped = None
        self._wire_manual_sequence = 0
        self.send_wake = threading.Event()
        self.queue_lock = threading.Lock()
        self.stop_requested = threading.Event()
        self.incoming_lock = threading.Lock()
        self.incoming_latest = {}
        self.incoming_reliable = deque()
        self.incoming_notified = False
        self.incoming_sequence = 0
        self.incoming_replaced = 0
        self.map_runtime_session = None
        self.map_decoder = MapDecoder(self._queue_incoming, self.status.emit)

    def _cancel_manual_locked(self):
        self.latest_manual = self.manual_intent = None
        self.manual_generation += 1

    def clear_manual_intent(self):
        """Invalidate both pending and extracted movement; keep an expiry latched."""
        with self.queue_lock:
            self._cancel_manual_locked()
        self.send_wake.set()

    @property
    def manual_intent_expired(self):
        with self.queue_lock:
            return self._manual_intent_expired

    def acknowledge_manual_expiry(self):
        """GUI calls this only after clearing keys, direction and auxiliaries."""
        with self.queue_lock:
            self._cancel_manual_locked()
            self._manual_intent_expired = False

    def activate_manual_session(self, generation):
        """Only a hello consumed by the GUI can enable this connection's intent."""
        with self.queue_lock:
            if (not self._connected or type(generation) is not int
                    or generation != self.connection_generation):
                return False
            self._cancel_manual_locked()
            self._manual_session_enabled = True
            return True

    def _expire_manual_locked(self, now):
        if self.manual_intent is None or now - self.manual_intent_at < self.MANUAL_TTL:
            return False
        self._cancel_manual_locked()
        self._manual_intent_expired = True
        self.urgent_stop = dict(op="manual_stop", reason="gui_input_expired")
        return True

    def update_manual_intent(self, packet):
        """Refresh GUI intent, not the send cadence. A stalled GUI cannot rearm it."""
        now = time.monotonic()
        packet = dict(packet)
        packet.pop("seq", None)  # The sender owns increasing on-wire input sequences.
        with self.queue_lock:
            expired = self._expire_manual_locked(now)
            accepted = (self._connected and self._manual_session_enabled
                        and not self._manual_intent_expired and not self.stop_requested.is_set())
            if accepted:
                if packet != self.manual_intent:
                    self._cancel_manual_locked()
                    self.manual_next_at = now
                self.manual_intent = packet
                self.manual_intent_at = now
        if expired:
            self.manual_expired.emit()
        self.send_wake.set()
        return accepted

    def send_packet(self, packet):
        rejected = False
        with self.queue_lock:
            if packet.get("op") == "manual_stop":
                # Stop has reserved capacity and invalidates extracted movement.
                self.urgent_stop = dict(packet)
                self._cancel_manual_locked()
            elif packet.get("op") == "manual_input":
                # One-shot compatibility path; GUI uses update_manual_intent.
                self._cancel_manual_locked()
                self.latest_manual = dict(packet)
                self.latest_manual_at = time.monotonic()
            else:
                if len(self.commands) >= 32:
                    rejected = True
                else:
                    self.commands.append(dict(packet))
                    self._cancel_manual_locked()
        if rejected:
            # GUI slots can immediately cancel intent and reacquire queue_lock.
            self.status.emit("操作队列已满，请等待响应")
            return False
        self.send_wake.set()
        return True

    def _take_outgoing(self, *, timed=False):
        now = time.monotonic()
        with self.queue_lock:
            expired = self._expire_manual_locked(now)
            packets = [(self.urgent_stop, None, None)] if self.urgent_stop is not None else []
            self.urgent_stop = None
            packets.extend((packet, None, None) for packet in self.commands)
            self.commands.clear()
            if self.latest_manual is not None:
                if now - self.latest_manual_at < self.MANUAL_TTL:
                    packets.append((self.latest_manual, self.latest_manual_at, self.manual_generation))
                self.latest_manual = None
            if self.manual_intent is not None and now >= self.manual_next_at:
                packets.append((dict(self.manual_intent), self.manual_intent_at, self.manual_generation))
                # Never catch up missed ticks by bursting old commands.
                self.manual_next_at = now + self.MANUAL_PERIOD
        if expired:
            self.manual_expired.emit()
        return packets if timed else [packet for packet, _, _ in packets]

    def _receive(self, packet, *, received_at=None, wire_bytes=None, parse_ms=None):
        """Keep large Python objects out of Qt's queued signal delivery."""
        if not isinstance(packet, dict):
            raise ValueError("网关消息必须是对象")
        packet = dict(packet)
        packet["_connection_generation"] = self.connection_generation
        packet["_received_monotonic"] = time.monotonic() if received_at is None else received_at
        packet["_transport"] = dict(wire_bytes=wire_bytes, parse_ms=parse_ms)
        with self.incoming_lock:
            self.incoming_sequence += 1
            order = self.incoming_sequence
        if packet.get("type") == "map":
            mapping = packet.get("map") or {}
            session = packet.get("runtime_session_id", mapping.get("runtime_session_id"))
            if session and session != self.map_runtime_session:
                self.map_runtime_session = session
                self.map_decoder.reset()
                with self.incoming_lock:
                    self.incoming_latest.pop("map", None)
            if packet.get("map") is not None:
                self.map_decoder.submit(packet, order)
                return
            self.map_decoder.reset()
        if packet.get("type") == "reply" and packet.get("preview"):
            # Saved-map previews are bounded to 512 pixels by the gateway.
            try:
                packet = prepare_map(packet, "preview")
            except (ValueError, TypeError, KeyError, zlib.error) as error:
                packet.pop("preview", None)
                packet.update(success=False, message="地图预览解码失败：" + str(error))
        self._queue_incoming(packet, order)

    def _queue_incoming(self, packet, order):
        notify = False
        with self.incoming_lock:
            kind = packet.get("type")
            if kind in ("telemetry", "map", "tracks"):
                previous = self.incoming_latest.get(kind)
                if previous and previous[0] > order:
                    return
                if previous:
                    self.incoming_replaced += 1
                self.incoming_latest[kind] = (order, packet)
            else:
                if len(self.incoming_reliable) >= 64:
                    raise ConnectionError("界面操作消息处理超时，正在重新连接")
                self.incoming_reliable.append((order, packet))
            if not self.incoming_notified:
                self.incoming_notified = True
                notify = True
        if notify:
            self.message.emit({"type": "incoming_ready"})

    def take_incoming(self):
        with self.incoming_lock:
            values = list(self.incoming_reliable) + list(self.incoming_latest.values())
            self.incoming_reliable.clear()
            self.incoming_latest.clear()
            self.incoming_notified = False
            replaced = self.incoming_replaced
        now = time.monotonic()
        packets = []
        for _, packet in sorted(values, key=lambda item: item[0]):
            packet["_transport"] = dict(packet.get("_transport") or {},
                gui_queue_ms=round(max(0., now - packet["_received_monotonic"]) * 1000, 2),
                replaced=replaced)
            packets.append(packet)
        return packets

    def _reset_incoming(self):
        self.map_decoder.reset()
        with self.incoming_lock:
            self.incoming_latest.clear()
            # Replies already received remain deliverable after disconnect.
            # A posted Qt wakeup stays armed until take_incoming consumes it.

    def _begin_connection(self, ws):
        self.latency.connect()
        with self.queue_lock:
            self.connection_generation += 1
            self._connected = True
            self._active_socket = ws
            self._manual_session_enabled = False
            self._manual_intent_expired = False
            self.commands.clear()
            self.urgent_stop = None
            self._cancel_manual_locked()
            return self.connection_generation

    def _end_connection(self):
        self.latency.disconnect()
        with self.queue_lock:
            self._connected = False
            self._active_socket = None
            self._sender_stopped = None
            self._manual_session_enabled = False
            self._manual_intent_expired = False
            self.commands.clear()
            self.urgent_stop = None
            self._cancel_manual_locked()

    @staticmethod
    def _abort_socket(ws):
        # shutdown wakes a recv waiting for the rest of a slow/partial frame.
        if ws is None:
            return
        try:
            ws.abort()
        except (AttributeError, OSError):
            try:
                import socket
                ws.sock.shutdown(socket.SHUT_RDWR)
            except (AttributeError, OSError):
                pass

    def close(self):
        self.latency.disconnect()
        self.stop_requested.set()
        self.send_wake.set()
        with self.queue_lock:
            ws, stopped = self._active_socket, self._sender_stopped
        # Give the sole sender a short chance to send the queued explicit stop.
        # Then interrupt even a sender/receiver stuck in a partial socket call.
        if stopped is None or not stopped.wait(.1):
            self._abort_socket(ws)
        self.map_decoder.close()

    def _sender_wait(self):
        with self.queue_lock:
            if self.urgent_stop is not None or self.commands or self.latest_manual is not None:
                return 0.
            if self.manual_intent is None:
                return self.MANUAL_PERIOD
            due = min(self.manual_next_at, self.manual_intent_at + self.MANUAL_TTL)
        return max(0., min(self.MANUAL_PERIOD, due - time.monotonic()))

    def _sender_loop(self, ws, done, errors):
        try:
            while not done.is_set():
                self.send_wake.clear()
                if self.stop_requested.is_set():
                    self._flush_urgent_stop(ws)
                    self._send_now(ws, dict(op="manual_stop", reason="app_closed"))
                    return
                self._flush(ws)
                # Control/STOP gets the first write; a probe never cancels an
                # intent, renews a lease, or occupies the command queue.
                payload = self.latency.probe()
                if payload is not None:
                    self._flush_urgent_stop(ws)
                    ws.ping(payload)
                self.send_wake.wait(self._sender_wait())
        except Exception as error:
            errors.append(error)
        finally:
            done.set()
            self._abort_socket(ws)

    def _run_connection(self, ws, websocket):
        done = threading.Event()
        stopped = threading.Event()
        errors = []
        with self.queue_lock:
            self._sender_stopped = stopped

        def send():
            try:
                self._sender_loop(ws, done, errors)
            finally:
                stopped.set()

        sender = threading.Thread(target=send, name="operator-send", daemon=True)
        sender.start()
        try:
            while not self.stop_requested.is_set() and not done.is_set():
                try:
                    opcode, raw = ws.recv_data(control_frame=True)
                except websocket.WebSocketTimeoutException:
                    continue
                received_at = time.monotonic()
                if opcode == websocket.ABNF.OPCODE_PONG:
                    self.latency.pong(raw, received_at)
                    continue
                if opcode == websocket.ABNF.OPCODE_PING:
                    continue  # websocket-client has already sent the Pong.
                if opcode == websocket.ABNF.OPCODE_CLOSE:
                    raise ConnectionError("网关已关闭连接")
                try:
                    packet = json.loads(raw)
                    parse_ms = round((time.monotonic() - received_at) * 1000, 2)
                    self._receive(packet, received_at=received_at,
                                  wire_bytes=len(raw.encode("utf-8") if isinstance(raw, str) else raw),
                                  parse_ms=parse_ms)
                except (TypeError, ValueError):
                    self.status.emit("网关发送了无效数据")
            if errors:
                raise errors[0]
        except Exception:
            if errors:
                raise errors[0]
            raise
        finally:
            if self.stop_requested.is_set() and not done.is_set():
                # The receiver may notice close before the sender wakes. Let the
                # sender attempt the explicit stop before aborting its socket.
                self.send_wake.set()
                stopped.wait(.1)
            done.set()
            self.send_wake.set()
            self._abort_socket(ws)
            # Abort bounds the network call. No sender survives into a reconnect.
            sender.join()

    def run(self):
        if self.mock:
            self._begin_connection(None)
            self.status.emit("模拟模式")
            try:
                self._mock_loop()
            finally:
                self._end_connection()
            return
        try:
            import websocket
        except ImportError:
            self.status.emit("缺少 websocket-client，请安装 requirements.txt")
            return
        while not self.stop_requested.is_set():
            ws = None
            try:
                ws = websocket.create_connection(self.url, timeout=.5, enable_multithread=True)
                ws.settimeout(.05)
                self._begin_connection(ws)
                if self.stop_requested.is_set():
                    break
                # Handshake precedes the sole application sender's lifetime.
                self._send_now(ws, {"op": "hello", "client": "f1-operator-qt", "version": 1})
                self.status.emit("已连接")
                self._run_connection(ws, websocket)
            except Exception as error:
                self.latency.disconnect()
                self._reset_incoming()
                if not self.stop_requested.is_set():
                    self.status.emit("连接失败：" + str(error) + "；正在重连")
            finally:
                self._end_connection()
                if ws is not None:
                    ws.close(timeout=.2)
            self.stop_requested.wait(.7)

    def _flush(self, ws):
        for packet, generated, generation in self._take_outgoing(timed=True):
            self._flush_urgent_stop(ws)
            if generated is not None:
                with self.queue_lock:
                    invalidated = generation != self.manual_generation
                if invalidated or time.monotonic() - generated >= self.MANUAL_TTL:
                    continue
            self._send_now(ws, packet)
        self._flush_urgent_stop(ws)

    def _flush_urgent_stop(self, ws):
        # Check between writes: a stop can arrive while an earlier operation is
        # in flight. Never hold the GUI-facing queue lock during socket writes.
        with self.queue_lock:
            packet, self.urgent_stop = self.urgent_stop, None
        if packet is not None:
            self._send_now(ws, packet)

    def _send_now(self, ws, packet):
        if packet.get("op") == "manual_input":
            with self.queue_lock:
                self._wire_manual_sequence += 1
                packet = dict(packet, seq=self._wire_manual_sequence)
        ws.send(json.dumps(packet, ensure_ascii=False, separators=(",", ":")))

    def _mock_loop(self):
        """Interactive UI fixture only; never opens a hardware connection."""
        import uuid
        drive_output = dict(min=0, max=100, step=1, firmware_protocol_version=3, available=True)
        self._receive({"type": "hello", "client_id": "mock", "session_id": "mock-stream",
                       "drive_output": dict(drive_output), "capabilities": ["task_selection", "initial_pose",
                       "start_conditions", "task_stop", "task_resume", "task_tracks", "mapping", "map_catalog", "map_delete", "map_unload", "on_demand_tasks",
                       "water_map_v1", "forward_boost", "cleaning_speed_v1", "area_patrol_v1", "continuous_drive_percent_v1"]})
        control = dict(state="READY", connected=True, source="NANO", motion_authorized=False,
            connection_id="mock-serial", epoch=1, armed=True,
            allow_fifth_thruster=True, firmware_protocol_version=3, firmware_protocol_compatible=True,
            direction="STOP", speed_percent=25, mode="BOTH", target_pwm_bl_br_fl_fr=[1500]*4,
            brush_enabled=False, brush_percent=0, thrust_enabled=False, thrust_percent=0,
            have_sequence=False, ack_sequence=0, sent_sequence=0, result="OK",
            ctrl_age_sec=0., ack_age_sec=0., command_remaining_sec=0.,
            rc_valid=False, rc_flags=0, rc_sequence=0, rc_age_sec=-1., rc_channels=[0]*14)
        mock_map = {"resolution": .02, "width": 160, "height": 100,
            "frame_id": "map", "revision": 1, "origin": {"x": 0, "y": 0, "yaw": 0}, "data": [0]*16000}
        self._receive({"type": "map", "map": dict(mock_map), "runtime_session_id": "mock-session"})
        runtime = dict(mode="map", phase="MAP_LOADED", session_id="mock-session", current_map="模拟地图",
                       scan_fresh=True, pose_fresh=True, map_available=True, busy=False, message="模拟模式，不连接硬件",
                       maps_directory="模拟工作空间/maps", last_saved=None)
        catalog = [dict(name="模拟地图", valid=True, saved_at="模拟数据", reason="")]

        def mock_raster(entry):
            if entry.get("water_mode") != "outdoor":
                return dict(mock_map)
            return dict(mock_map, resolution=entry.get("water_resolution_m") or .20, water_mode="outdoor",
                        data=[10 if 10 < x < 150 and 5 < y < 95 else 0
                              for y in range(100) for x in range(160)])

        def reset_map():
            runtime.update(mode="idle", phase="IDLE", current_map="", session_id=uuid.uuid4().hex,
                           water_mode="legacy", no_echo_radius_m=None, water_resolution_m=None, survey={})
            self._receive(dict(type="map", map=None, runtime_session_id=runtime["session_id"]))

        enabled_tasks = set()
        initialized = None
        active = None
        started = None
        tasks = {kind: dict(task_type=kind, phase="IDLE", run_id="", output_enabled=False,
                           cleaning_speed=0, forward_boost_percent=0,
                           forward_boost_enabled=False, forward_boost_active=False,
                           map_id="mock-map", edge_count=2 if kind == "l" else 4) for kind in ("l", "rectangle", "area_patrol")}
        pose = dict(x=1.15, y=1., yaw=0.)
        # Synthetic wall endpoints; target lines are independent centre segments.
        route = [[0., 2.], [3.2, 2.], [3.2, 0.], [0., 0.], [0., 2.]]
        segments = []
        for i, (a, b) in enumerate(zip(route, route[1:])):
            length = math.dist(a, b)
            tx, ty = (b[0]-a[0])/length, (b[1]-a[1])/length
            points = [[a[0]+tx*s+ty*.33, a[1]+ty*s-tx*.33]
                      for s in (.20, length-.40)]
            segments.append(dict(edge_id=str(i), points=points))
        for kind, task in tasks.items():
            task["actual_track"] = dict(frame_id="map", map_id="mock-map", run_id="",
                                        segments=[], point_count=0, truncated=False)
        def mock_patrol(spacing):
            t = tasks["area_patrol"]
            scale = (runtime.get("water_resolution_m") or .20)/.02 if runtime.get("water_mode") == "outdoor" else 1
            rows = max(1, math.floor(2.0 * scale / spacing))
            y0 = (2.0 * scale - (rows-1)*spacing) / 2
            points = []
            for row in range(rows):
                y = y0 + row*spacing
                xs = (.35, 2.85) if row % 2 == 0 else (2.85, .35)
                points.extend([[x * scale, y] for x in xs])
            plan_id = uuid.uuid4().hex
            t.update(lane_spacing_m=spacing, lane_count=rows, lanes_done=0, reachable_m2=6.4 * scale**2,
                     preview_lane_count=rows, skipped_m2=0., area_coverage=0., plan_id=plan_id,
                     completion_scope="area_patrol")
            t["actual_track"]["patrol_plan"] = dict(frame_id="map", map_id="mock-map",
                                                    plan_id=plan_id, points=points)

        mock_patrol(.8)
        start_pose = dict(pose)
        patrol_points, patrol_lane_ends = [], []
        last_tracks = 0.
        sequence = 0
        while not self.stop_requested.wait(.1):
            now = time.monotonic()
            ready = initialized is not None and now-initialized >= 1. and runtime["mode"] == "localization"
            occupied = active or next((k for k, t in tasks.items() if t["phase"] == "PAUSED"), None)
            for packet in self._take_outgoing():
                occupied = active or next((k for k, t in tasks.items() if t["phase"] == "PAUSED"), None)
                op = packet["op"]
                success, message = True, "模拟操作已接受"
                fields = {}
                if op in ("manual_input", "manual_stop"):
                    if not occupied or op == "manual_stop":
                        control = self._mock_drive_state(packet, control)
                    continue
                control = self._mock_drive_state(dict(op="manual_stop"), control)
                if op == "mapping":
                    action = packet["action"]
                    if occupied and action not in ("list", "preview"):
                        success, message = False, "请先停止清洗任务"
                    elif action == "list":
                        fields["maps"] = list(catalog)
                    elif action == "locate" and runtime["mode"] == "map" and packet.get("session_id") == runtime["session_id"]:
                        runtime.update(mode="localization", phase="LOCALIZATION")
                        message = "定位服务已就绪，请设置初始位姿"
                    elif action == "enable_task":
                        kind = packet.get("task_type")
                        if (ready and packet.get("session_id") == runtime["session_id"] and kind in tasks
                                and (kind == "area_patrol" or runtime.get("water_mode") != "outdoor")):
                            enabled_tasks.add(kind)
                            message = "所选功能已启用，请检查启动条件"
                        else:
                            success, message = False, "请先在当前地图完成定位"
                    elif action == "unload" and runtime["mode"] != "mapping":
                        enabled_tasks.clear()
                        initialized, ready = None, False
                        reset_map()
                    elif action == "delete" and packet.get("confirm") and packet["name"] != runtime.get("current_map"):
                        catalog[:] = [e for e in catalog if e["name"] != packet["name"]]
                        fields["deleted"] = dict(name=packet["name"])
                        runtime["last_saved"] = None
                        message = "地图已删除：" + packet["name"]
                    elif action == "preview":
                        entry = next((e for e in catalog if e["name"] == packet["name"]), {})
                        fields.update(preview=mock_raster(entry), name=packet["name"])
                    elif action == "start" and runtime["mode"] != "mapping":
                        enabled_tasks.clear()
                        initialized, ready = None, False
                        outdoor = packet.get("water_mode") == "outdoor"
                        runtime.update(mode="mapping", phase="MAPPING", session_id=uuid.uuid4().hex, current_map="",
                                       water_mode=packet.get("water_mode", "legacy"),
                                       no_echo_radius_m=packet.get("no_echo_radius_m"),
                                       water_resolution_m=packet.get("water_resolution_m"),
                                       survey=dict(registered=True, heading_valid=True, source="gnss_imu",
                                                   position_fresh=True, gyro_calibrated=True, water_updating=True,
                                                   water_observations=12) if outdoor else {})
                        mock_map["revision"] += 1
                        self._receive(dict(type="map", map=mock_raster(runtime), runtime_session_id=runtime["session_id"]))
                    elif action in ("save", "save_end") and runtime["mode"] == "mapping":
                        from datetime import datetime
                        base = packet.get("name", "").strip() or datetime.now().strftime("%Y%m%d_%H%M%S")
                        name, index = base, 0
                        while any(entry["name"] == name for entry in catalog):
                            index += 1
                            name = f"{base}_{index:02d}"
                        catalog.insert(0, dict(name=name, valid=True, saved_at="模拟数据", reason="",
                                               water_resolution_m=runtime["water_resolution_m"],
                                               water_mode=runtime["water_mode"], no_echo_radius_m=runtime["no_echo_radius_m"]))
                        suffixes = [".pbstream", ".pgm", ".yaml"]
                        if runtime["water_mode"] == "outdoor":
                            suffixes.extend([".water.yaml", ".water.pgm", ".water.meta.json"])
                        saved = dict(name=name, paths=[f"模拟工作空间/maps/{name}{s}" for s in suffixes])
                        fields["saved"] = saved
                        runtime["last_saved"] = saved
                        if action == "save_end":
                            reset_map()
                    elif action == "discard" and runtime["mode"] == "mapping" and packet.get("confirm"):
                        reset_map()
                    elif action == "load" and runtime["mode"] != "mapping":
                        enabled_tasks.clear()
                        initialized, ready = None, False
                        entry = next((e for e in catalog if e["name"] == packet["name"]), {})
                        runtime.update(mode="map", phase="MAP_LOADED", current_map=packet["name"],
                                       session_id=uuid.uuid4().hex, water_mode=entry.get("water_mode", "legacy"),
                                       water_resolution_m=entry.get("water_resolution_m"),
                                       no_echo_radius_m=entry.get("no_echo_radius_m"), survey={})
                        mock_map["revision"] += 1
                        self._receive(dict(type="map", map=mock_raster(entry), runtime_session_id=runtime["session_id"]))
                        for task in tasks.values():
                            task.update(phase="IDLE", run_id="", cleaning_speed=0, forward_boost_percent=0, forward_boost_enabled=False)
                            task["actual_track"].update(run_id="", segments=[], point_count=0)
                        mock_patrol(4. if entry.get("water_mode") == "outdoor" else .8)
                    else:
                        success, message = False, "当前模式不支持此操作"
                elif op == "initial_pose" and not occupied and runtime["mode"] == "localization":
                    initialized, ready = now, False
                    pose = {key: packet[key] for key in ("x", "y", "yaw")}
                elif op == "task":
                    kind, action = packet["task_type"], packet["action"]
                    if kind not in enabled_tasks:
                        success, message = False, "请先启用所选功能"
                    elif action == "set_lane_spacing" and kind == "area_patrol":
                        value = packet.get("spacing_m")
                        if type(value) not in (int, float) or not .10 <= value <= 10.:
                            success, message = False, "航线间距必须为 0.10–10 m"
                        elif occupied is None and tasks[kind]["phase"] in ("IDLE", "CANCELLED", "STOPPED", "COMPLETE"):
                            mock_patrol(value)
                        else:
                            success, message = False, "只能在任务开始前设置航线间距"
                    elif action == "set_cleaning_speed":
                        value = packet.get("value")
                        if type(value) is not int or not 0 <= value <= 100:
                            success, message = False, "清洗速度必须为 0–100 整数"
                        elif occupied is None and tasks[kind]["phase"] in ("IDLE", "CANCELLED", "STOPPED", "COMPLETE"):
                            tasks[kind].update(cleaning_speed=value, forward_boost_percent=(value+1)//2,
                                               forward_boost_enabled=value > 0)
                        else:
                            success, message = False, "只能在任务开始前设置清洗速度"
                    elif action == "start" and ready and occupied is None:
                        active, started = kind, now
                        region = dict(edge_id="edge_0", reference_wall_point=[.2, 2.],
                                      polygon=[[.1, 2.], [.3, 2.], [.3, 1.15], [.1, 1.15]])
                        tasks[kind].update(phase="APPROACH_START", run_id=uuid.uuid4().hex,
                                           start_edge_id="edge_0", current_edge_id="edge_0", start_region=region,
                                           completion_scope="remaining_open_route" if kind == "l" else "rectangle_route",
                                           coverage_complete=False, returning_to_start=False)
                        if kind == "area_patrol":
                            points = tasks[kind]["actual_track"]["patrol_plan"]["points"]
                            xy = [pose["x"], pose["y"]]
                            near = min(range(len(points)), key=lambda i: math.dist(xy, points[i]))
                            lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
                            reverse = math.fsum(lengths[:near]) > math.fsum(lengths[near:]) + 1e-9
                            indices = list(range(near, -1, -1) if reverse else range(near, len(points)))
                            patrol_points = [xy] + [points[i] for i in indices]
                            patrol_lane_ends = [j+2 for j, (a, b) in enumerate(zip(indices, indices[1:]))
                                                if min(a, b) % 2 == 0]
                            tasks[kind].update(phase="PATROLLING", lane_count=len(patrol_lane_ends), start_edge_id="", current_edge_id="",
                                               completion_scope="area_patrol", coverage_complete=None,
                                               lanes_done=0, area_coverage=0.)
                        tasks[kind].update(forward_boost_cutoff_reached=False, boost_edge_index=None)
                        start_pose = dict(pose)
                        tasks[kind]["actual_track"].update(run_id=tasks[kind]["run_id"],
                            segments=[[[pose["x"], pose["y"]]]], point_count=1)
                    elif action == "pause" and active == kind:
                        tasks[kind].update(paused_phase=tasks[kind]["phase"], phase="PAUSED",
                                           pause_kind="user", paused_elapsed=now-started)
                        active = None
                    elif (action == "resume" and tasks[kind]["phase"] == "PAUSED" and ready
                          and packet.get("run_id") == tasks[kind]["run_id"]):
                        active, started = kind, now-tasks[kind]["paused_elapsed"]
                        tasks[kind]["phase"] = tasks[kind]["paused_phase"]
                        tasks[kind]["actual_track"]["segments"].append([])
                    elif action in ("stop", "cancel"):
                        tasks[kind].update(phase="CANCELLED", pause_kind="")
                        active = None
                    else:
                        success, message = False, "模拟启动条件未满足"
                else:
                    continue
                self._receive(dict(type="reply", request_id=packet.get("request_id"), op=op,
                                       success=success, message=message, **fields))
            if active:
                elapsed = now-started
                if active == "area_patrol":
                    t = tasks[active]
                    points = patrol_points
                    progress = min(elapsed/8, 1.)*(len(points)-1)
                    idx = min(int(progress), len(points)-2)
                    a, b, fraction = points[idx], points[idx+1], progress-idx
                    # Coverage here is a display fixture based on completed work passes.
                    done = sum(end <= progress for end in patrol_lane_ends)
                    t.update(lanes_done=done, area_coverage=min(1., done*abs(points[-1][0]-points[-2][0])
                                                              * t["lane_spacing_m"]/t["reachable_m2"]))
                elif elapsed < 3:
                    a, b, fraction = [start_pose["x"], start_pose["y"]], segments[0]["points"][0], elapsed/3
                else:
                    progress = min((elapsed-3)/5, 1.)*tasks[active]["edge_count"]
                    index = min(int(progress), tasks[active]["edge_count"]-1)
                    a, b = segments[index]["points"]
                    fraction = progress-index
                    task = tasks[active]
                    if task.get("boost_edge_index") != index:
                        task.update(boost_edge_index=index, forward_boost_cutoff_reached=False)
                    task["map_front_clearance_m"] = math.dist(a, b)*(1-fraction)+.40
                    if task["map_front_clearance_m"] <= .8:
                        task["forward_boost_cutoff_reached"] = True
                pose = dict(x=a[0]+(b[0]-a[0])*fraction, y=a[1]+(b[1]-a[1])*fraction,
                            yaw=math.atan2(b[1]-a[1], b[0]-a[0]))
                history = tasks[active]["actual_track"]
                history["segments"][-1].append([pose["x"], pose["y"]])
                history["point_count"] += 1
                if now-started > 8:
                    tasks[active].update(phase="COMPLETE", completed_at_ns=time.time_ns(), coverage_complete=None if active == "area_patrol" else True)
                    active = None
                elif active != "area_patrol" and now-started > 3:
                    tasks[active]["phase"] = "FOLLOW"
            occupied = active or next((k for k, t in tasks.items() if t["phase"] == "PAUSED"), None)
            outdoor = runtime.get("water_mode") == "outdoor"
            for task in tasks.values():
                task_ready = ready and (not outdoor or task["task_type"] == "area_patrol")
                task.update(can_resume=task["phase"] == "PAUSED" and task_ready, resume_blockers=[])
                editable = task["phase"] in ("IDLE", "CANCELLED", "STOPPED", "COMPLETE")
                boost_active = (task["forward_boost_enabled"] and task["phase"] == "FOLLOW"
                                and not task.get("forward_boost_cutoff_reached", False))
                task.update(forward_boost_editable=editable,
                    can_set_forward_boost=editable and occupied is None,
                    can_set_cleaning_speed=editable and occupied is None, cleaning_speed_setting_error="",
                    forward_boost_active=boost_active,
                    forward_boost_reason=("disabled" if not task["forward_boost_enabled"] else
                        "active" if boost_active else "inactive_task" if editable else
                        "endpoint_cutoff" if task.get("forward_boost_cutoff_reached") else "waiting_follow"))
                if task["task_type"] == "area_patrol":
                    task.update(can_set_lane_spacing=editable and occupied is None, can_set_cleaning_speed=False)
                blockers = []
                if not task_ready:
                    blockers.append(dict(code="localization", message="等待定位稳定"))
                if occupied:
                    blockers.append(dict(code="phase", message="任务尚未结束，请继续或取消"))
                if task["task_type"] not in enabled_tasks:
                    blockers.append(dict(code="feature", message="请先启用所选功能"))
                task.update(fresh=task["task_type"] in enabled_tasks, can_start=not blockers, start_blockers=blockers,
                            wall_fresh=ready and not outdoor, wall_valid=ready and not outdoor,
                            center_wall_distance_m=.35 if ready and not outdoor else None)
            if now - last_tracks >= .5:
                last_tracks = now
                self._receive(dict(type="tracks", session_id="mock-stream", tasks=
                    json.loads(json.dumps({k: t["actual_track"] for k, t in tasks.items()}))))
            sequence += 1
            self._receive(dict(type="telemetry", stream=dict(session="mock-stream", sequence=sequence,
                generated_monotonic=now, generated_unix=time.time(), server_queue_ms=0., control_age_ms=0.), state=dict(control),
                drive_output=dict(drive_output), control_fresh=True,
                water_quality={"ph": dict(status="ok", value=7.90, temperature_c=26.5),
                    "ec": dict(status="ok", value=1000., temperature_c=26.5, salinity_ppm=500, tds_ppm=550),
                    "chlorine": dict(status="ok", value=.65),
                    "turbidity": dict(status="ok", value=3.25, temperature_c=21.9)},
                pose=pose if runtime["mode"] == "mapping" or initialized is not None else None,
                runtime=dict(runtime, scan_fresh=not outdoor or runtime["mode"] == "map",
                             available_tasks=(["area_patrol"] if outdoor else list(tasks)) if ready else [],
                             task_kinds=sorted(enabled_tasks)), tasks=json.loads(json.dumps({k: {field: value for field, value in t.items()
                    if field != "actual_track"} for k, t in tasks.items()})) if runtime["mode"] == "localization" else {}, task_busy=bool(occupied),
                operation_pending=False, active_tasks=[occupied] if occupied else [], active_client="mock",
                can_set_initial_pose=occupied is None and runtime["mode"] == "localization",
                localization=dict(fresh=True, ready=ready and not outdoor, patrol_ready=ready,
                    initial_pose_received=initialized is not None, outdoor=outdoor,
                    pose_source="gnss_imu" if outdoor and ready else "unavailable" if outdoor else "lidar",
                    state="LOCALIZATION_READY" if ready and not outdoor else "LOCALIZATION_CHECK", map_id="mock-map",
                    pose_fresh=ready, scan_fresh=not outdoor, map_available=True, stable_sec=1.,
                    stable_elapsed_sec=0. if initialized is None else now-initialized)))

    @staticmethod
    def _mock_drive_state(packet, previous):
        """Display fixture for accepted targets; no motor or vessel simulation."""
        state = dict(previous)
        if packet.get("op") == "manual_stop":
            state.update(direction="STOP", motion_authorized=False,
                         brush_enabled=False, brush_percent=0, thrust_enabled=False, thrust_percent=0)
        else:
            for key in ("direction", "speed_percent", "mode", "brush_enabled", "brush_percent",
                        "thrust_enabled", "thrust_percent"):
                state[key] = packet.get(key, state.get(key))
            if state["speed_percent"] == 0:
                state["direction"] = "STOP"
            sequence = state.get("sent_sequence", 0) + 1
            state.update(motion_authorized=True, have_sequence=True,
                         sent_sequence=sequence, ack_sequence=sequence)
        thrust = {"STOP": (0, 0, 0, 0), "FORWARD": (1, 1, 1, 1),
                  "REVERSE": (-1, -1, -1, -1), "LEFT": (-1, 1, -1, 1), "RIGHT": (1, -1, 1, -1)}
        mode = state["mode"]
        state["target_pwm_bl_br_fl_fr"] = [
            1500 if (mode == "FRONT" and index < 2) or (mode == "BACK" and index >= 2)
            else 1500 + sign*polarity*state["speed_percent"]*4
            for index, (sign, polarity) in enumerate(zip(thrust[state["direction"]], (1, 1, -1, 1)))]
        return state
