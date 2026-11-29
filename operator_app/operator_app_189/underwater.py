"""Independent underwater controls and transport. Surface task gates do not apply."""
import math
import time
import uuid
from urllib.parse import urlsplit, urlunsplit

try:
    from PySide6.QtCore import Qt, QTimer
    from PySide6.QtWidgets import (QApplication, QAbstractSpinBox, QComboBox, QFrame, QGridLayout,
                                   QHBoxLayout, QLabel, QLineEdit, QPushButton, QSlider,
                                   QSpinBox, QVBoxLayout)
except ImportError:
    from PyQt5.QtCore import Qt, QTimer
    from PyQt5.QtWidgets import (QApplication, QAbstractSpinBox, QComboBox, QFrame, QGridLayout,
                                QHBoxLayout, QLabel, QLineEdit, QPushButton, QSlider,
                                QSpinBox, QVBoxLayout)

try:
    from .transport import SocketWorker
    from .network_latency import LatencyLabel
except ImportError:
    from transport import SocketWorker
    from network_latency import LatencyLabel

PROTOCOL = "under-operator-v1"
DEVICE = "h7_under_original_v6"
FLEET_DEVICE = "h7_under_rs485"
MODEL_NAMES = {"under_black": "普通黑色", "under_blue": "蓝色", "under_dvl": "黑色 DVL"}
ARROWS = {Qt.Key_Up: "FORWARD", Qt.Key_Down: "REVERSE",
          Qt.Key_Left: "LEFT", Qt.Key_Right: "RIGHT"}


def underwater_url(surface_url):
    parts = urlsplit(surface_url)
    if parts.scheme not in ("ws", "wss") or not parts.hostname:
        raise ValueError("invalid surface WebSocket URL")
    host = parts.hostname
    if ":" in host:
        host = f"[{host}]"
    return urlunsplit((parts.scheme, f"{host}:8766", "", "", ""))


class UnderwaterWorker(SocketWorker):
    device = DEVICE

    def _begin_connection(self, ws):
        self.device = DEVICE
        return super()._begin_connection(ws)

    def _send_now(self, ws, packet):
        super()._send_now(ws, dict(packet, protocol=PROTOCOL, device=DEVICE if packet.get("op") == "hello" else self.device))

    def _mock_loop(self):
        self._receive(dict(type="hello", protocol=PROTOCOL, device=FLEET_DEVICE,
                           session_id="under-mock", client_id="under-mock-client",
                           capabilities=["under_manual_v1", "h7_rs485"],
                           drive_output=dict(min=0, max=100, step=1, firmware_protocol_version=0x42)))
        state = dict(connected=True, connection_id="under-mock-serial", control_generation=1,
                     epoch=1, state="READY", available=True, source="NANO", owner=None,
                     armed=True, result="OK", reason="模拟就绪", last_stop_reason="",
                     report_age_sec=0., control_fresh=True, motion_enabled=True,
                     firmware_protocol_version=0x42, model="under_black", direction="STOP", speed_percent=0,
                     stop_confirmed=True)
        sequence = 0
        while not self.stop_requested.wait(.05):
            for packet in self._take_outgoing():
                if packet["op"] == "mock_model":
                    model = packet["model"]
                    state.update(model=model, connection_id="under-mock-" + model, direction="STOP",
                                 speed_percent=0, owner=None, control_generation=state["control_generation"] + 1,
                                 dvl_service=dict(id=0, pending=False, message="模拟就绪"), dvl={})
                elif packet["op"] == "manual_stop":
                    state.update(direction="STOP", speed_percent=0, owner=None,
                                 control_generation=state["control_generation"] + 1,
                                 last_stop_reason=packet.get("reason", "operator"))
                elif (packet["op"] == "manual_input" and
                      packet.get("control_generation") == state["control_generation"]):
                    direction, speed = packet["direction"], packet["speed_percent"]
                    if direction == "STOP" or speed == 0:
                        direction, speed = "STOP", 0
                    state.update(direction=direction, speed_percent=speed,
                                 owner="under-mock-client" if speed else None)
                elif (packet["op"] == "dvl" and state["model"] == "under_dvl"
                      and packet["control_generation"] == state["control_generation"]
                      and packet["previous_id"] == state["dvl_service"]["id"]):
                    state["dvl_service"] = dict(id=packet["previous_id"] + 1, pending=False,
                                                message="模拟已确认 · " + packet["action"])
            state.update(state="ACTIVE" if state["owner"] else "READY",
                         stop_confirmed=state["direction"] == "STOP")
            sequence += 1
            self._receive(dict(type="telemetry", protocol=PROTOCOL, device=FLEET_DEVICE,
                               session_id="under-mock", sequence=sequence, state=dict(state)))


class UnderwaterPanel(QFrame):
    def __init__(self, url, *, mock=False, log=None, parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.setMinimumWidth(265)
        self.log = log or (lambda *args: None)
        self.direction, self.speed = "STOP", 25
        self.pressed = set()
        self.mouse_direction = None
        self.state = {}
        self.client_id = self.session_id = self.identity = None
        self.last_telemetry_at = 0.
        self.sequence = -1
        self.handshake = False
        self.protocol_version = None
        self.locked = True
        self.worker = UnderwaterWorker(url, mock=mock, parent=self)
        self._build(url)
        self.worker.message.connect(self.message)
        self.worker.status.connect(self.status)
        self.worker.manual_expired.connect(self.expired)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)
        self.worker.start()

    def _build(self, url):
        box = QVBoxLayout(self)
        title = QLabel("水下机器人 · 方向键"); title.setObjectName("title"); box.addWidget(title)
        models = QHBoxLayout()
        self.model_selector = QComboBox()
        self.model_selector.setAccessibleName("水下机型")
        self.model_selector.setFocusPolicy(Qt.TabFocus)
        self.model_selector.setPlaceholderText("等待识别或选择机型")
        for model, name in MODEL_NAMES.items():
            self.model_selector.addItem(name, model)
        self.model_selector.setCurrentIndex(-1)
        self.model_selector.currentIndexChanged.connect(self._model_changed)
        models.addWidget(QLabel("水下机型"))
        models.addWidget(self.model_selector, 1)
        box.addLayout(models)
        self.connection = QLabel("正在连接水下网关…"); self.connection.setWordWrap(True)
        self.connection.setToolTip(url); box.addWidget(self.connection)
        self.network_latency = LatencyLabel(self.worker.latency, "", url)
        box.addWidget(self.network_latency)
        self.gate = QLabel("等待水下服务"); self.gate.setWordWrap(True); box.addWidget(self.gate)
        box.addWidget(QLabel("行走输出幅度（0–100%）"))
        row = QHBoxLayout()
        self.slider = QSlider(Qt.Horizontal); self.slider.setRange(0, 100); self.slider.setValue(25)
        self.slider.setFocusPolicy(Qt.NoFocus)
        self.speed_input = QSpinBox(); self.speed_input.setRange(0, 100); self.speed_input.setValue(25)
        self.speed_input.setSuffix(" %"); self.speed_input.setKeyboardTracking(False)
        self.slider.valueChanged.connect(self.set_speed)
        self.speed_input.valueChanged.connect(self.set_speed)
        self.speed_input.editingFinished.connect(self.finish_edit)
        row.addWidget(self.slider, 1); row.addWidget(self.speed_input); box.addLayout(row)
        grid = QGridLayout(); self.buttons = {}
        for r, c, label, direction in ((0, 1, "↑", "FORWARD"), (1, 0, "←", "LEFT"),
                                      (1, 1, "■", "STOP"), (1, 2, "→", "RIGHT"),
                                      (2, 1, "↓", "REVERSE")):
            button = QPushButton(label); button.setFocusPolicy(Qt.NoFocus)
            button.setMinimumSize(55, 48); self.buttons[direction] = button
            button.setToolTip(dict(FORWARD="前进（↑）", REVERSE="后退（↓）",
                                  LEFT="左转（←）", RIGHT="右转（→）", STOP="停止水下手动输出")[direction])
            if direction == "STOP":
                button.clicked.connect(lambda: self.stop("under_button"))
            else:
                button.pressed.connect(lambda d=direction: self.button_press(d))
                button.released.connect(self.button_release)
            grid.addWidget(button, r, c)
        box.addLayout(grid)
        box.addWidget(QLabel("按住箭头运行，松开停止\n← / → 为左转 / 右转"))
        self.stop_button = QPushButton("■  水下手动停止"); self.stop_button.setObjectName("stop")
        self.stop_button.setFocusPolicy(Qt.NoFocus)
        self.stop_button.clicked.connect(lambda: self.stop("under_button")); box.addWidget(self.stop_button)
        self.feedback = QLabel("H7 回报：等待新鲜状态"); self.feedback.setWordWrap(True); box.addWidget(self.feedback)
        self.dvl_box = QFrame()
        controls = QVBoxLayout(self.dvl_box)
        self.dvl_status = QLabel()
        self.dvl_status.setWordWrap(True)
        controls.addWidget(self.dvl_status)
        actions = QGridLayout()
        for i, (key, label) in enumerate((("start", "启动 DVL"), ("stop", "停止 DVL"),
                                         ("calibrate", "校正"), ("reset_origin", "原点清零"))):
            button = QPushButton(label)
            button.clicked.connect(lambda _, action=key: self._dvl_request(action))
            actions.addWidget(button, i // 2, i % 2)
        controls.addLayout(actions)
        box.addWidget(self.dvl_box)
        self.dvl_box.hide()
        box.addStretch()
        note = QLabel("行走、顶升与滚刷由当前水下机型联动。\n输出百分比不是实测速度。\n遥控接管时，App 停止不覆盖遥控输出，需遥控回中停车。")
        note.setWordWrap(True); note.setObjectName("muted"); box.addWidget(note)

    def _model_changed(self):
        self.stop("under_model_changed")
        self.locked = True
        if self.worker.mock:
            self.worker.send_packet(dict(op="mock_model", model=self.model_selector.currentData()))
        self.refresh()

    def _reported_model(self):
        model = self.state.get("model")
        if model is None and self.protocol_version in (6, 0x41):
            return "under_black"
        return model if isinstance(model, str) else None

    def _dvl_ready(self):
        service = self.state.get("dvl_service") or {}
        return (self.model_selector.currentData() == self._reported_model() == "under_dvl"
                and self._fresh_report() and type(service.get("id")) is int and not service.get("pending"))

    def _dvl_request(self, action):
        if not self._dvl_ready():
            return
        self.worker.send_packet(dict(op="dvl", action=action, request_id=uuid.uuid4().hex,
            control_generation=self.state.get("control_generation"),
            previous_id=(self.state.get("dvl_service") or {}).get("id")))

    def clear(self):
        self.worker.clear_manual_intent()
        self.direction = "STOP"
        self.pressed.clear()
        self.mouse_direction = None
        for button in self.buttons.values():
            button.setDown(False)

    def stop(self, reason):
        self.clear()
        self.worker.send_packet(dict(op="manual_stop", reason=reason))
        self.log("水下", "停止手动输出", {"reason": reason})

    def expired(self):
        if self.worker.manual_intent_expired:
            self.stop("gui_input_expired")
            self.worker.acknowledge_manual_expiry()

    def status(self, text):
        self.connection.setText("水下网关已连接" if text == "已连接" else text)
        if text.startswith("连接失败"):
            self.handshake = False
            self.last_telemetry_at = 0.
            self.clear()
        self.refresh()

    def _fresh_report(self):
        age = time.monotonic() - self.last_telemetry_at
        report_age = self.state.get("report_age_sec")
        return (self.handshake and self.last_telemetry_at > 0 and 0 <= age < .8
                and self.state.get("control_fresh") is True and type(report_age) in (int, float)
                and math.isfinite(report_age) and report_age >= 0 and report_age + age < .25)

    def block_reason(self):
        if not self.handshake:
            return "等待 H7 水下服务握手"
        if not self.last_telemetry_at or time.monotonic() - self.last_telemetry_at >= .8:
            return "水下遥测未收到或已过期"
        state = self.state
        if not self._fresh_report():
            if state.get("reason") == "控制桥状态过期":
                return "水下网关在线，Nano 控制桥状态已过期"
            if state.get("report_age_sec") is None:
                return "水下网关在线，尚无水下 H7 板回报"
            return "H7 回报未收到或已过期"
        model = self._reported_model()
        if model not in MODEL_NAMES:
            return "等待板端确认水下机型"
        if self.model_selector.currentData() != model:
            return f"已连接{MODEL_NAMES[model]}，当前选择与实机不符"
        if state.get("source") == "RC":
            return "遥控器控制中；需遥控回中停车"
        if (state.get("available") is not True or state.get("source") != "NANO"
                or state.get("armed") is not True or state.get("result") != "OK"):
            return "水下未就绪：" + str(state.get("reason", "等待停止握手"))
        if state.get("owner") not in (None, self.client_id):
            return "其他操作端正在控制水下机器人"
        if isinstance(QApplication.focusWidget(), (QLineEdit, QAbstractSpinBox)):
            return "输入框持有焦点"
        return ""

    def refresh(self):
        self.network_latency.refresh()
        reason = self.block_reason()
        locked = bool(reason)
        if locked and (not self.locked or self.direction != "STOP"):
            self.stop("under_control_unavailable")
        self.locked = locked
        self.gate.setText(reason or f"{self.model_selector.currentText()} · 水下可操作")
        for direction, button in self.buttons.items():
            if direction != "STOP":
                if locked and button.hasFocus():
                    self.window().setFocus(Qt.OtherFocusReason)
                button.setEnabled(not locked)
        state = self.state
        fresh = self._fresh_report()
        board = "等待新鲜状态"
        if fresh:
            if state.get("have_sequence") is False:
                board = "已收到板端状态，等待指令确认"
            else:
                board = f"{state.get('source', '—')} · {state.get('direction', '—')} · {state.get('speed_percent', '—')}%"
        self.dvl_box.setVisible(self.model_selector.currentData() == "under_dvl")
        service = state.get("dvl_service") or {}
        self.dvl_box.setEnabled(self._dvl_ready())
        if self._reported_model() == "under_dvl" and fresh:
            dvl = state.get("dvl") or {}
            self.dvl_status.setText(f"DVL · 速度 mm/s {dvl.get('velocity_mm_s') if dvl.get('velocity_valid') else '—'}"
                                    + (" · 等待板端确认" if service.get("pending") else " · " + service.get("message", "")))
        else:
            self.dvl_status.setText("DVL · 等待黑色 DVL 机型回报")
        self.feedback.setText(f"水下手动请求：{self.direction} · {self.requested_speed}%\nH7 回报：{board}")
        self.gate.setToolTip(str(state.get("reason") or "") if self.handshake and self.last_telemetry_at else "")

    @property
    def requested_speed(self):
        return self.speed if self.direction != "STOP" else 0

    def tick(self):
        self.refresh()
        if self.locked:
            self.clear()
            return
        generation = self.state.get("control_generation")
        if type(generation) is not int or generation < 1:
            self.clear()
            return
        if not self.worker.update_manual_intent(dict(op="manual_input", direction=self.direction,
                speed_percent=self.requested_speed,
                control_generation=generation)):
            self.clear()
            self.expired()

    def set_speed(self, value):
        self.speed = value
        for widget in (self.slider, self.speed_input):
            if widget.value() != value:
                previous = widget.blockSignals(True); widget.setValue(value); widget.blockSignals(previous)
        if value == 0:
            self.clear()
        self.tick()

    def finish_edit(self):
        if self.speed_input.hasFocus() or self.speed_input.lineEdit().hasFocus():
            self.window().setFocus(Qt.OtherFocusReason)

    def key(self, key, pressed, repeat=False):
        if key not in ARROWS or self.model_selector.hasFocus() or self.model_selector.view().isVisible():
            return False
        if repeat:
            return True
        if self.block_reason() or self.speed == 0:
            self.clear()
            return True
        if pressed:
            self.pressed.add(key)
        else:
            self.pressed.discard(key)
        self.direction = ARROWS[next(iter(self.pressed))] if len(self.pressed) == 1 else "STOP"
        self.tick()
        return True

    def button_press(self, direction):
        if not self.block_reason() and self.speed:
            self.pressed.clear()
            self.mouse_direction = direction
            self.direction = direction
            self.tick()

    def button_release(self):
        self.mouse_direction = None
        self.clear()
        self.tick()

    def message(self, packet):
        if packet.get("type") == "incoming_ready":
            for incoming in self.worker.take_incoming():
                self.message(incoming)
            return
        if packet.get("_connection_generation") != self.worker.connection_generation:
            return
        if packet.get("type") == "hello":
            fleet = "h7_rs485" in packet.get("capabilities", [])
            expected_device = FLEET_DEVICE if fleet else DEVICE
        else:
            expected_device = self.worker.device
        if packet.get("protocol") != PROTOCOL or packet.get("device") != expected_device:
            self.handshake = False
            self.clear()
            self.refresh()
            return
        if packet.get("type") == "hello":
            output = packet.get("drive_output", {})
            self.clear()
            packet_version = output.get("firmware_protocol_version") if fleet else 6
            self.handshake = ((packet_version in (0x41, 0x42) if fleet else packet_version == 6) and "under_manual_v1" in packet.get("capabilities", []) and
                all(type(output.get(k)) is int and output[k] == v for k, v in
                    (("min", 0), ("max", 100), ("step", 1), ("firmware_protocol_version", packet_version))))
            if self.handshake:
                self.worker.device = expected_device
                self.handshake = self.worker.activate_manual_session(packet["_connection_generation"])
            self.client_id, self.session_id = packet.get("client_id"), packet.get("session_id")
            self.protocol_version = packet_version if self.handshake else None
            self.state = {}
            self.identity = None
            self.sequence, self.last_telemetry_at = -1, 0.
        elif packet.get("type") == "telemetry" and self.handshake:
            received = packet.get("_received_monotonic")
            sequence = packet.get("sequence")
            if (packet.get("session_id") != self.session_id or type(sequence) is not int
                    or sequence <= self.sequence or type(received) not in (int, float)
                    or not math.isfinite(received) or not self.last_telemetry_at <= received <= time.monotonic()):
                return
            state = packet.get("state")
            if not isinstance(state, dict):
                return
            identity = tuple(state.get(k) for k in ("connection_id", "control_generation", "epoch", "source", "model"))
            if self.identity is not None and self.identity != identity:
                self.clear()
            self.identity = identity
            self.state, self.sequence, self.last_telemetry_at = state, sequence, received
            model = self._reported_model()
            if self.model_selector.currentIndex() < 0 and self._fresh_report() and model in MODEL_NAMES:
                self.model_selector.blockSignals(True)
                self.model_selector.setCurrentIndex(self.model_selector.findData(model))
                self.model_selector.blockSignals(False)
            self.log_state(state)
        elif packet.get("type") == "reply" and packet.get("op") == "dvl":
            self.log("水下", "DVL", {"message": packet.get("message"), "success": packet.get("success")})
        self.refresh()

    def log_state(self, state):
        key = tuple(state.get(k) for k in ("connection_id", "source", "state", "last_stop_reason"))
        if key != getattr(self, "_logged_state", None):
            self._logged_state = key
            self.log("水下", "控制状态", {k: state.get(k) for k in
                     ("state", "source", "reason", "last_stop_reason", "report_age_sec")})

    def shutdown(self):
        self.timer.stop()
        self.stop("window_closed")
        self.worker.close()
        self.worker.wait(2000)
