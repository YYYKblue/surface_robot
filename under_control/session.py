"""Monotonic-clock safety state. The serial worker owns its lock and all I/O."""
import secrets
import uuid

from .protocol import U32, VERSION, encode_reply, newer

INPUT_TTL = .250
REPORT_TTL = .400


class Session:
    def __init__(self, motion_enabled=False):
        self.motion_enabled = motion_enabled
        self.connected = False
        self.connection_id = ""
        self.generation = 1
        self.epoch = 0
        self.sequence = 0
        self.report = None
        self.report_at = None
        self.acknowledged = None
        self.sent = None
        self.host_boot = 0
        self.ready = False
        self.owner = None
        self.input_at = None
        self.intent = ("STOP", 0)
        self.reason = self.last_stop_reason = "not connected"

    def stop(self, reason, client=None):
        if client is not None and self.owner not in (None, client):
            return False
        self.sent = self.acknowledged = None
        self.generation += 1
        self.owner = self.input_at = None
        self.intent = ("STOP", 0)
        self.last_stop_reason = reason
        self.ready = False
        self.reason = reason
        return True

    def opened(self):
        self.stop("serial connected; new input required")
        self.connected = True
        self.connection_id = uuid.uuid4().hex
        self.epoch = self.sequence = 0
        self.report = self.report_at = None
        self.host_boot = secrets.randbelow(U32) + 1
        self.ready = False
        self.reason = "discovering H7"

    def disconnected(self, reason):
        self.stop(reason)
        self.connected = self.ready = False
        self.reason = reason

    def tick(self, now):
        if self.input_at is not None and now - self.input_at >= INPUT_TTL:
            self.stop("app input timeout")
        if self.ready and (self.report_at is None or now - self.report_at >= REPORT_TTL):
            self.stop("H7 feedback timeout")
            self.ready = False
            self.reason = "H7 feedback timeout"

    def submit(self, client, packet, now):
        self.tick(now)
        if self.owner not in (None, client):
            return False, "another operator owns underwater control"
        if packet["control_generation"] != self.generation:
            return False, "control session changed; release and press again"
        direction, speed = packet["direction"], packet["speed_percent"]
        if direction == "STOP" or speed == 0:
            direction, speed = "STOP", 0
        if direction != "STOP" and not (self.ready and self.motion_enabled):
            return False, "H7 not ready or motion disabled"
        # Neutral observers cannot renew someone else's lease (checked above).
        self.input_at = now
        self.intent = direction, speed
        self.owner = client if direction != "STOP" else None
        return True, "accepted"

    def receive(self, report, now):
        """Consume one fresh grant. Its status acknowledges the preceding reply."""
        self.tick(now)
        previous = self.report
        if previous and (previous.boot, previous.model) == (report.boot, report.model):
            if not newer(report.token, previous.token) or not newer(report.ms, previous.ms):
                return False
        elif previous:
            self.host_boot = secrets.randbelow(U32) + 1
        if previous and (previous.boot, previous.model, previous.epoch, previous.source) != (
                report.boot, report.model, report.epoch, report.source):
            self.stop("H7 control identity changed")

        self.report, self.report_at, self.epoch = report, now, report.epoch
        self.acknowledged = None
        if report.source == "RC":
            self.reason = "handheld remote owns control"
        elif not (report.result == "OK" and report.motor_ready and report.armed):
            self.reason = report.result
        elif self.sent and self.sent[0] == report.ack_seq:
            self.acknowledged = self.sent[1]
            if self.ready or self.acknowledged == ("STOP", 0):
                self.ready = True
                self.reason = "ready" if self.motion_enabled else "motion disabled"
                return True
        else:
            self.reason = "waiting for H7 command ACK"
        if self.ready or self.owner:
            self.stop(self.reason)
        return True

    def reply(self, now):
        self.tick(now)
        direction, speed = self.intent if self.ready and self.motion_enabled else ("STOP", 0)
        self.sequence = (self.sequence + 1) & U32
        self.sent = (self.sequence, (direction, speed))
        return encode_reply(self.report, self.host_boot, self.sequence, direction, speed,
                            int(now * 1000) & U32)

    def snapshot(self, now):
        self.tick(now)
        report = self.report
        age = None if self.report_at is None else max(0., now - self.report_at)
        fresh = self.connected and age is not None and age < REPORT_TTL
        source = report.source if fresh else "UNKNOWN"
        available = bool(self.ready and fresh and self.motion_enabled and source == "NANO")
        target = self.acknowledged if fresh else None
        return dict(connected=self.connected, connection_id=self.connection_id,
                    control_generation=self.generation, epoch=self.epoch,
                    state=("RC" if source == "RC" else "ACTIVE" if available and self.owner
                           else "READY" if available else "WAITING" if self.connected else "OFFLINE"),
                    available=available, source=source, owner=self.owner,
                    armed=bool(fresh and report.armed), result=report.result if fresh else "UNKNOWN",
                    reason=self.reason, last_stop_reason=self.last_stop_reason,
                    report_age_sec=age, control_fresh=fresh,
                    input_age_sec=None if self.input_at is None else max(0., now - self.input_at),
                    motion_enabled=self.motion_enabled, firmware_protocol_version=VERSION,
                    model=report.model if fresh else None, boot_id=report.boot if fresh else None,
                    direction=target[0] if target else None, speed_percent=target[1] if target else None,
                    motor_ready=bool(fresh and report.motor_ready),
                    imu_fresh=bool(fresh and report.flags & 1), imu_frames=report.imu_frames if fresh else None,
                    imu_age_ms=report.imu_age_ms if fresh else None,
                    yaw_deg=report.yaw_cd / 100 if fresh and report.flags & 1 else None,
                    ack_seq=report.ack_seq if fresh else None,
                    stop_confirmed=bool(fresh and self.ready and target == ("STOP", 0)))
