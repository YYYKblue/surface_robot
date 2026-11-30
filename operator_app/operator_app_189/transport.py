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
                if opcode == websocket.ABNF.OPCODE_PONG:
                    self.latency.pong(raw)
                    continue
                if opcode == websocket.ABNF.OPCODE_PING:
                    continue  # websocket-client has already sent the Pong.
                if opcode == websocket.ABNF.OPCODE_CLOSE:
                    raise ConnectionError("网关已关闭连接")
                received_at = time.monotonic()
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
        drive_output = dict(min=0, max=100, step=1, firmware_protocol_version=0x42, available=True)
        self._receive(dict(type="hello", client_id="mock", session_id="mock-stream",
                           drive_output=drive_output, capabilities=["h7_rs485", "continuous_drive_percent_v1",
                           "h7_navigation", "h7_task_plans_v1", "mapping", "map_catalog", "map_delete", "map_unload"]))
        control = dict(state="READY", connected=True, source="NANO", motion_authorized=False,
            connection_id="mock-serial", epoch=1, armed=True,
            allow_fifth_thruster=True, firmware_protocol_version=0x42, firmware_protocol_compatible=True,
            direction="STOP", speed_percent=25, mode="BOTH", target_pwm_bl_br_fl_fr=[1500]*4,
            brush_enabled=False, brush_percent=0, thrust_enabled=False, thrust_percent=0,
            have_sequence=False, ack_sequence=0, sent_sequence=0, result="OK",
            ctrl_age_sec=0., ack_age_sec=0., command_remaining_sec=0.,
            rc_valid=False, rc_flags=0, rc_sequence=0, rc_age_sec=-1., rc_channels=[0]*14)
        mock_map = {"resolution": .02, "width": 160, "height": 100,
            "frame_id": "map", "revision": 1, "origin": {"x": 0, "y": 0, "yaw": 0}, "data": [0]*16000}
        runtime = dict(mode="idle", phase="IDLE", session_id="mock-idle", current_map="", scan_fresh=True,
                       pose_fresh=False, map_available=False, busy=False, maps_directory="模拟工作空间/map")
        catalog = [dict(name="模拟地图", valid=True)]
        route = [[.4, .4], [2.8, .4], [2.8, 1.2], [.4, 1.2]]
        plan, bow, track = {}, {}, []
        started = None
        pose = None
        sequence = 0

        def change_map(mode, name=""):
            nonlocal pose
            session = uuid.uuid4().hex
            runtime.update(mode=mode, phase=mode.upper(), session_id=session, current_map=name,
                           map_available=mode != "idle", pose_fresh=mode != "idle")
            pose = dict(x=.4, y=.4, yaw=0.) if mode != "idle" else None
            plan.clear()
            bow.clear()
            track.clear()
            self._receive(dict(type="map", runtime_session_id=session, map=mock_map if pose else None))

        while not self.stop_requested.wait(.05):
            now = time.monotonic()
            for packet in self._take_outgoing():
                op, action = packet["op"], packet.get("action")
                name = packet.get("name", "")
                fields = {}
                success = True
                if op in ("manual_input", "manual_stop"):
                    if started is None or op == "manual_stop":
                        control = self._mock_drive_state(packet, control)
                    continue
                if op == "mapping":
                    known = any(entry["name"] == name for entry in catalog)
                    if action == "list":
                        fields["maps"] = list(catalog)
                    elif action == "preview" and known:
                        fields.update(preview=mock_map, name=name)
                    elif started is not None:
                        success = False
                    elif action == "start" and runtime["mode"] == "idle":
                        change_map("mapping")
                    elif action == "save_end" and runtime["mode"] == "mapping":
                        name = time.strftime("map_%Y%m%d_%H%M%S_") + str(time.time_ns() % 1000000)
                        catalog.insert(0, dict(name=name, valid=True))
                        change_map("idle")
                        runtime["last_saved"] = dict(name=name, paths=["map/" + name])
                        fields["maps"] = list(catalog)
                    elif action == "load" and known and runtime["mode"] == "idle":
                        change_map("localization", name)
                    elif action == "unload" and runtime["mode"] == "localization":
                        change_map("idle")
                    elif action == "delete" and known and packet.get("confirm") and runtime["mode"] == "idle":
                        catalog[:] = [entry for entry in catalog if entry["name"] != name]
                        fields.update(deleted=True, maps=list(catalog))
                    else:
                        success = False
                elif (op == "task" and packet.get("task_type") == "h7_bow" and runtime["mode"] == "localization"
                      and packet.get("map_name") == runtime["current_map"]):
                    if action == "preview" and started is None:
                        plan["bow"] = dict(frame_id="map", map_name=runtime["current_map"], points=route)
                        bow.update(map=runtime["current_map"], phase="idle", under_ready=True, segment_count=len(route)-1)
                    elif action in ("start", "start_paired") and plan and started is None:
                        started = now
                        track.clear()
                        bow.update(run_id=uuid.uuid4().hex, phase="track", lease_held=True, paired=action == "start_paired")
                    elif action == "cancel":
                        started = None
                        bow.update(phase="cancelled", lease_held=False, paired=False)
                    else:
                        success = False
                else:
                    success = False
                self._receive(dict(type="reply", op=op, request_id=packet.get("request_id"), success=success,
                                   message="模拟操作已接受" if success else "模拟操作条件未满足", **fields))
            if started is not None:
                elapsed = now-started
                for index, (a, b) in enumerate(zip(route, route[1:])):
                    distance = math.dist(a, b)
                    travel = 2.
                    duration = 1. + distance/.1 if bow["paired"] else travel
                    fraction = min(elapsed/travel, 1.)
                    if elapsed < duration or index == len(route)-2:
                        break
                    elapsed -= duration
                if bow["paired"]:
                    prior = sum(math.dist(route[i], route[i+1]) for i in range(index))
                    bow.update(under_earned_ms=int((prior+fraction*distance)*10+1e-8)*1000,
                               waiting_under=elapsed >= travel)
                pose = dict(x=a[0]+fraction*(b[0]-a[0]), y=a[1]+fraction*(b[1]-a[1]),
                            yaw=math.atan2(b[1]-a[1], b[0]-a[0]))
                track.append([pose["x"], pose["y"]])
                bow["segment"] = index+1
                if index == len(route)-2 and elapsed >= duration:
                    started = None
                    bow.update(phase="done", lease_held=False, paired=False)
            sequence += 1
            self._receive(dict(type="tracks", session_id="mock-stream", runtime_session_id=runtime["session_id"],
                               map_name=runtime["current_map"], survey=[list(track)] if track else [],
                               h7_plans=dict(plan), h7_track_kind="bow", h7_track_run=bow.get("run_id")))
            self._receive(dict(type="telemetry", stream=dict(session="mock-stream", sequence=sequence,
                               generated_monotonic=now), state=dict(control), control_fresh=True, drive_output=drive_output,
                               pose=pose, runtime=dict(runtime), task_busy=started is not None, h7_bow=dict(bow),
                               h7_active="bow" if started is not None else "", h7_localized=runtime["mode"] == "localization"))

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
