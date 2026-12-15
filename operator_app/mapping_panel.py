"""Mapping/catalogue controls; previews have a separate, pose-free canvas."""
import time
from pathlib import PurePosixPath

try:
    from PySide6.QtWidgets import (QComboBox, QDialog, QDoubleSpinBox, QGridLayout, QLabel, QLineEdit,
                                  QMessageBox, QPushButton, QVBoxLayout)
except ImportError:
    from PyQt5.QtWidgets import (QComboBox, QDialog, QDoubleSpinBox, QGridLayout, QLabel, QLineEdit,
                                QMessageBox, QPushButton, QVBoxLayout)
try:
    from .map_canvas import MapCanvas
except ImportError:
    from map_canvas import MapCanvas

PHASE_LABELS = {"IDLE": "待机", "STARTING": "启动中", "MAPPING": "建图中", "SAVING": "保存中",
                "MAP_LOADED": "地图已载入", "STOPPING": "退出当前模式", "LOCALIZATION": "地图定位", "ERROR": "模式异常"}
WATER_MODES = {"indoor": "室内封闭水域", "outdoor": "室外开阔水域"}
WATER_LEGEND = "青色为无回波推定空闲，蓝灰色为实测空闲，深色为未知。"


class MappingPanel:
    def _build_mapping(self, parent):
        self.catalog = []
        self.runtime_session = None
        self.preview_dialog = None
        self.displayed_saved_name = None
        box = QVBoxLayout(parent)
        box.setContentsMargins(4, 6, 4, 6)
        parent.setStyleSheet("QPushButton { padding: 6px 5px; }")
        self.mapping_status = QLabel("建图与选图需要受管网关支持")
        self.mapping_status.setWordWrap(True); box.addWidget(self.mapping_status)
        self.current_map_label = QLabel("当前使用地图：无")
        self.current_map_label.setWordWrap(True); box.addWidget(self.current_map_label)
        self.water_mode = QComboBox()
        for value, label in WATER_MODES.items():
            self.water_mode.addItem("新建地图 · " + label, value)
        self.water_mode.setToolTip("新建地图时选择环境。已保存地图自动沿用建图模式。")
        self.water_mode.currentIndexChanged.connect(self._refresh_controls)
        box.addWidget(self.water_mode)
        self.no_echo_radius = QDoubleSpinBox()
        self.no_echo_radius.setRange(.1, 30.)
        self.no_echo_radius.setDecimals(2)
        self.no_echo_radius.setSingleStep(.5)
        self.no_echo_radius.setValue(3.)
        self.no_echo_radius.setPrefix("无回波推定半径  ")
        self.no_echo_radius.setSuffix(" m")
        self.no_echo_radius.setToolTip("仅限室外健康扫描，按水域实际情况设置。先在岸边静止，再沿岸移动完成配准。")
        box.addWidget(self.no_echo_radius)
        self.water_resolution = QComboBox()
        for value in (.05, .10, .20, .25, .50):
            self.water_resolution.addItem(f"室外栅格  {value:.2f} m", value)
        self.water_resolution.setCurrentIndex(self.water_resolution.findData(.20))
        self.water_resolution.setToolTip("大范围选较粗栅格，细栅格更适合小水面。0.20 m 栅格建议留足边缘余量。")
        self.water_resolution.currentIndexChanged.connect(self._refresh_controls)
        box.addWidget(self.water_resolution)
        self.water_hint = QLabel(WATER_LEGEND)
        self.water_hint.setWordWrap(True)
        box.addWidget(self.water_hint)
        self.map_name = QLineEdit()
        self.map_name.setMaxLength(80)
        self.map_name.setPlaceholderText("地图名称（留空使用时间戳）")
        self.map_name.setToolTip("中文、字母、数字、下划线或短横线；重名自动加序号。输入时停止键盘驾驶。")
        box.addWidget(self.map_name)
        self.mapping_buttons = {}
        actions = QGridLayout()
        for index, (label, action) in enumerate((("开始建图", "start"), ("保存快照", "save"),
                                                ("保存并结束", "save_end"), ("放弃本次建图", "discard"))):
            button = QPushButton(label)
            button.setEnabled(False)
            button.clicked.connect(lambda checked=False, a=action: self._mapping_action(a))
            self.mapping_buttons[action] = button
            actions.addWidget(button, index // 2, index % 2)
        box.addLayout(actions)
        self.mapping_result = QLabel("地图保存在 Nano 工作空间 maps/。保存快照后可继续探索。")
        self.mapping_result.setWordWrap(True); box.addWidget(self.mapping_result)
        box.addWidget(QLabel("已保存地图"))
        self.saved_maps = QComboBox()
        self.saved_maps.currentIndexChanged.connect(self._selected_map_changed)
        box.addWidget(self.saved_maps)
        self.selected_map_info = QLabel("等待地图列表")
        self.selected_map_info.setWordWrap(True); box.addWidget(self.selected_map_info)
        catalogue_actions = QGridLayout()
        for index, (label, action) in enumerate((("刷新地图列表", "list"), ("预览所选地图", "preview"),
                                                ("使用此地图", "load"), ("重试快照导出", "retry_export"),
                                                ("卸载地图／返回待机", "unload"), ("删除所选地图", "delete"))):
            button = QPushButton(label)
            button.setEnabled(False)
            button.clicked.connect(lambda checked=False, a=action: self._mapping_action(a))
            self.mapping_buttons[action] = button
            catalogue_actions.addWidget(button, index // 2, index % 2)
        box.addLayout(catalogue_actions)
        note = QLabel("加载后到「自动任务」开始定位，指定船中心和船头方向，再选择巡游或清洗。")
        note.setWordWrap(True); box.addWidget(note)
        box.addStretch()

    def _selected_map_changed(self, *args):
        entry = self.saved_maps.currentData() or {}
        detail = WATER_MODES.get(entry.get("water_mode"), "")
        if entry.get("no_echo_radius_m"):
            detail += f" · 推定半径 {entry['no_echo_radius_m']:g} m"
        if entry.get("water_resolution_m"):
            detail += f" · 栅格 {entry['water_resolution_m']:.2f} m"
        if entry.get("water_capacity_exceeded"):
            detail += "\n建图曾超出容量，部分区域可能缺失，请预览核对"
        self.selected_map_info.setText("\n".join(str(x) for x in (
            detail, entry.get("saved_at"), "文件完整" if entry.get("valid") else entry.get("reason", "尚未选择地图")) if x))
        self._refresh_controls()

    def _mapping_action(self, action):
        if not self.mapping_buttons[action].isEnabled():
            return
        fields = dict(action=action)
        if action == "start" and "water_map_v1" in self.capabilities:
            fields["water_mode"] = self.water_mode.currentData()
            if fields["water_mode"] == "outdoor":
                fields["no_echo_radius_m"] = self.no_echo_radius.value()
                fields["water_resolution_m"] = self.water_resolution.currentData()
        if action in ("save", "save_end"):
            fields["name"] = self.map_name.text().strip()
        if action in ("preview", "load", "retry_export", "delete"):
            fields["name"] = (self.saved_maps.currentData() or {})["name"]
        if action == "delete":
            entry = self.saved_maps.currentData() or {}
            fields["snapshot_id"] = entry.get("snapshot_id", "")
            self._stop_all_manual("confirm_delete_map")
            answer = QMessageBox.question(self, "删除所选地图",
                "确认删除“" + fields["name"] + ("”的待导出快照？" if fields["snapshot_id"] else "”及其地图文件？"),
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if answer != QMessageBox.Yes:
                return
            fields["confirm"] = True
        if action == "discard":
            self._stop_all_manual("confirm_discard_mapping")
            answer = QMessageBox.question(self, "放弃本次建图", "退出当前建图并放弃尚未保存的内容？此前保存的地图会保留。",
                                          QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if answer != QMessageBox.Yes:
                return
            fields["confirm"] = True
        if action not in ("list", "preview"):
            self._stop("mapping_" + action)
        self._send_request("mapping", **fields)

    def _refresh_mapping(self, fresh, operator, local_pending):
        if not hasattr(self, "mapping_buttons"):
            return
        runtime = self.telemetry.get("runtime") or {}
        supported = {"mapping", "map_catalog"} <= self.capabilities
        busy = bool(runtime.get("busy") or self.telemetry.get("task_busy") or local_pending)
        available = fresh and supported and operator and not busy
        mode = runtime.get("mode", "idle")
        water_supported = "water_map_v1" in self.capabilities
        outdoor = runtime.get("water_mode") == "outdoor"
        survey = runtime.get("survey") or {}
        if mode == "mapping" and water_supported and runtime.get("water_mode") in WATER_MODES:
            self.water_mode.blockSignals(True)
            self.water_mode.setCurrentIndex(self.water_mode.findData(runtime["water_mode"]))
            self.water_mode.blockSignals(False)
            if outdoor and runtime.get("no_echo_radius_m"):
                self.water_resolution.blockSignals(True)
                value = runtime.get("water_resolution_m")
                if value:
                    idx = self.water_resolution.findData(value)
                    if idx < 0:
                        self.water_resolution.addItem(f"室外栅格  {value:g} m", value)
                        idx = self.water_resolution.count()-1
                    self.water_resolution.setCurrentIndex(idx)
                self.water_resolution.blockSignals(False)
                self.no_echo_radius.setMinimum(.1)
                self.no_echo_radius.setValue(runtime["no_echo_radius_m"])
        self.water_mode.setVisible(water_supported)
        self.water_mode.setEnabled(available and mode != "mapping")
        self.no_echo_radius.setVisible(water_supported and self.water_mode.currentData() == "outdoor")
        self.no_echo_radius.setEnabled(available and mode != "mapping")
        self.water_resolution.setVisible(water_supported and self.water_mode.currentData() == "outdoor")
        self.water_resolution.setEnabled(available and mode != "mapping")
        self.no_echo_radius.setMinimum(max(.1, self.water_resolution.currentData()))
        self.water_hint.setVisible(outdoor or (water_supported and self.water_mode.currentData() == "outdoor"))
        entry = self.saved_maps.currentData() or {}
        for action, button in self.mapping_buttons.items():
            enabled = available
            if action in ("list", "preview"):
                enabled = fresh and supported and not runtime.get("operation") and not local_pending
            if action == "start":
                enabled = enabled and mode != "mapping" and runtime.get("scan_fresh", False)
            elif action in ("save", "save_end"):
                enabled = (enabled and mode == "mapping" and (runtime.get("scan_fresh")
                           or survey.get("source") == "gnss_imu")
                           and (not outdoor or survey.get("water_observations", 0) > 0)
                           and runtime.get("has_measured_free", True)
                           and runtime.get("map_available") and runtime.get("pose_fresh"))
            elif action == "discard":
                enabled = enabled and mode == "mapping"
            elif action in ("load", "preview"):
                enabled = enabled and entry.get("valid", False) and (action != "load" or mode != "mapping")
            elif action == "delete":
                enabled = (enabled and "map_delete" in self.capabilities and bool(entry.get("name"))
                           and entry["name"] != runtime.get("current_map")
                           and (not entry.get("recoverable") or bool(entry.get("snapshot_id"))))
            elif action == "unload":
                enabled = enabled and "map_unload" in self.capabilities and mode in ("map", "localization", "error")
            elif action == "retry_export":
                enabled = enabled and entry.get("recoverable", False)
            button.setEnabled(bool(enabled))
        self.saved_maps.setEnabled(not local_pending)
        if not supported:
            text = "建图与选图需要 operator_system.launch.py 受管网关"
        elif not fresh:
            text = "连接中断或状态过期；重连后同步机器人端建图状态"
        else:
            text = PHASE_LABELS.get(runtime.get("phase"), "等待状态")
            if runtime.get("water_mode") in WATER_MODES:
                text += " · " + WATER_MODES[runtime["water_mode"]]
            if mode == "mapping" and outdoor:
                text += "\n" + ("水域图更新中" if survey.get("water_updating") else "水域图等待有效观测")
                text += " · " + ("有测距" if runtime.get("scan_fresh") else
                                 "无回波" if survey.get("water_updating") else "无有效测距")
                text += f" · 已写入 {survey.get('water_observations', 0)} 帧"
                if survey.get("water_capacity_exceeded"):
                    text += "\n已超出地图容量，部分区域未记录。请分区建图或调大栅格尺寸。"
            else:
                text += " · 雷达：" + ("正常" if runtime.get("scan_fresh") else "无有效测距")
            if mode == "mapping" and runtime.get("has_measured_free") is False:
                text += "\n正在积累空闲栅格，请继续缓慢探索"
            if survey and runtime.get("water_mode") != "indoor":
                sources = {"lidar": "岸线扫描", "gnss_imu": "湖面 RTK＋IMU 推算",
                           "new_shore": "按推算船位接入新岸线", "unavailable": "位姿不可用"}
                text += " · " + sources.get(survey.get("source"), "等待位姿")
                if survey.get("registered"):
                    text += "\n地理参考已建立"
                    text += " · " + ("固定解有效" if survey.get("position_fresh") else "等待固定解")
                elif mode == "localization" and outdoor:
                    text += "\n等待初始位姿和固定解"
                else:
                    # Position freshness is only reported after registration.
                    # The receiver may already have a fixed solution at rest.
                    text += "\n等待岸边移动配准"
                text += " · " + ("连续航向有效" if survey.get("heading_valid") else "等待连续航向参考")
                if mode == "mapping" and outdoor:
                    text += " · " + ("陀螺已校准" if survey.get("gyro_calibrated") else "建议靠岸静止校准")
            text += "\n" + runtime.get("message", "")
        self.mapping_status.setText(text)
        self.current_map_label.setText("当前使用地图：" + (runtime.get("current_map") or "无"))
        if runtime.get("phase") == "STARTING" and runtime.get("target_map"):
            self.current_map_label.setText("正在加载地图：" + runtime["target_map"])
        self.current_map_label.setToolTip(runtime.get("maps_directory", ""))

    def _show_saved_map(self, saved):
        self.displayed_saved_name = saved["name"]
        paths = saved["paths"]
        main = [PurePosixPath(p).name for p in paths if p.endswith((".pbstream", ".water.pgm"))]
        self.mapping_result.setText(f"已保存 {len(paths)} 个文件，悬停查看路径\n" + "\n".join(main))
        self.mapping_result.setToolTip("\n".join(paths))

    def _mapping_reply(self, packet):
        if packet.get("op") != "mapping" or packet.get("pending"):
            return
        if not packet.get("success"):
            self.mapping_result.setText(packet.get("message", "地图操作失败"))
            self.mapping_result.setToolTip("")
            return
        if "maps" in packet:
            selected = (self.saved_maps.currentData() or {}).get("name")
            self.catalog = packet["maps"]
            self.saved_maps.blockSignals(True)
            self.saved_maps.clear()
            for entry in self.catalog:
                suffix = "" if entry.get("valid") else "（待导出）" if entry.get("recoverable") else "（不可用）"
                self.saved_maps.addItem(entry["name"] + suffix, entry)
            for index, entry in enumerate(self.catalog):
                preferred = (getattr(self, "select_saved_name", None) or selected or
                             ((self.telemetry.get("runtime") or {}).get("last_saved") or {}).get("name"))
                if entry["name"] == preferred:
                    self.saved_maps.setCurrentIndex(index)
                    break
            self.select_saved_name = None
            self.saved_maps.blockSignals(False)
            self._selected_map_changed()
        if packet.get("preview"):
            self._stop("map_preview")
            if self.preview_dialog:
                self.preview_dialog.close()
            self.preview_dialog = QDialog(self)
            self.preview_dialog.setWindowTitle("地图预览：" + packet.get("name", ""))
            self.preview_dialog.resize(850, 650)
            layout = QVBoxLayout(self.preview_dialog)
            layout.addWidget(QLabel("保存的地图与建图航迹" if packet["preview"].get("survey") else "保存的栅格地图"))
            if packet["preview"].get("water_mode") == "outdoor":
                layout.addWidget(QLabel(WATER_LEGEND))
            canvas = MapCanvas()
            canvas.setToolTip("保存的栅格地图预览")
            canvas.set_telemetry(dict(type="map", map=packet["preview"], survey=packet["preview"].get("survey", []),
                                      _map_image=packet.get("_map_image")))
            layout.addWidget(canvas)
            self.preview_dialog.show()
        if packet.get("deleted"):
            if self.preview_dialog:
                self.preview_dialog.close()
                self.preview_dialog = None
            self.displayed_saved_name = self.select_saved_name = None
            self.mapping_result.setText(packet.get("message", "地图已删除"))
            self.mapping_result.setToolTip("")
            self._send_request("mapping", action="list")
        if packet.get("saved"):
            saved = packet["saved"]
            self.select_saved_name = saved["name"]
            self._show_saved_map(saved)
            self._send_request("mapping", action="list")

    def _mapping_telemetry(self, packet):
        runtime = packet.get("runtime") or {}
        session = runtime.get("session_id")
        if session is not None and session != self.runtime_session:
            previous = self.runtime_session
            self._retire_runtime_session(previous)
            self.runtime_session = session
            self.canvas.set_telemetry({"survey": self._survey_packet.get(session, [])})
            self._runtime_changed_at = packet.get("_received_monotonic", time.monotonic())
            # A map may finish decoding before or after its matching telemetry.
            # Preserve matching/future maps, but never retain the previous session's map.
            if (self._map_runtime_session != session
                    and self._map_received_at <= self._runtime_changed_at
                    and (previous is not None or self._map_runtime_session is not None)):
                self.canvas.set_telemetry(dict(type="map", map=None, pose=None))
                self._map_runtime_session = None
            self.completed_results.clear()
            self.initial_task_selected = False
            self.initial_pose = None
            self.pose_button.setChecked(False)
            self.canvas.set_task_overlay({}, live=False)
        operation = runtime.get("last_operation") or {}
        request_id = operation.get("request_id")
        if request_id in self.pending_requests:
            # Completion can precede reconnect; never replay an uncertain command.
            self.pending_requests.pop(request_id, None)
        saved = runtime.get("last_saved")
        if saved and self.displayed_saved_name != saved["name"]:
            self._show_saved_map(saved)
