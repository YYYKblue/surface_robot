"""Robot A: the standalone underwater H7 is the RS485 master (05/06)."""
import binascii
from dataclasses import dataclass
import json
import struct

PROTOCOL = "under-operator-v1"
DEVICE = "h7_under_v4"
VERSION = 0x42
DIRECTIONS = ("STOP", "FORWARD", "REVERSE", "LEFT", "RIGHT")
U32 = 0xffffffff
MODELS = {1: "under_black", 2: "under_blue"}
RESULTS = ("DISABLED", "WAIT_NEUTRAL", "OK", "RC", "LINK_LOST", "BAD_TARGET",
           "INVALID", "STOPPED", "HEADING_FEEDBACK_FAULT")
POLL_HEADER = bytes((0xa5, 0x5a, VERSION, 5, 2, 3, 40, 0))
POLL_SIZE = 62


def newer(value, previous):
    return 0 < ((value - previous) & U32) < 0x80000000


@dataclass(frozen=True)
class Report:
    boot: int
    token: int
    ms: int
    model: str
    epoch: int
    ack_seq: int
    flags: int
    result: str
    imu_frames: int
    imu_age_ms: int
    yaw_cd: int

    @property
    def source(self):
        return "RC" if self.flags & 8 else "NANO"

    @property
    def armed(self):
        return bool(self.flags & 4)

    @property
    def motor_ready(self):
        return bool(self.flags & 2)


def decode_report(wire):
    if len(wire) != POLL_SIZE or not wire.startswith(POLL_HEADER):
        raise ValueError("expected underwater direct poll")
    if binascii.crc_hqx(wire[2:-2], 0xffff) != int.from_bytes(wire[-2:], "little"):
        raise ValueError("H7 frame CRC")
    boot, token, ms, node_boot, epoch, ack = struct.unpack_from("<6I", wire, 8)
    imu_frames, imu_age, yaw_cd = struct.unpack_from("<IHh", wire, 32)
    flags, result, reserved, caps, model, schema = struct.unpack_from("<HBBIBB", wire, 40)
    if (not boot or boot != node_boot or not epoch or model not in MODELS or
            caps != 7 or result >= len(RESULTS) or reserved or schema or
            wire[56:58] != bytes(2) or wire[59]):
        raise ValueError("invalid ordinary underwater node report")
    return Report(boot, token, ms, MODELS[model], epoch, ack, flags, RESULTS[result],
                  imu_frames, imu_age, yaw_cd)


class PollStream:
    """Recover a direct poll after noise, a split USB read, or a bad CRC."""
    def __init__(self):
        self.buffer = bytearray()
        self.errors = 0
        self.ends_with_poll = False

    def feed(self, data):
        self.buffer.extend(data)
        polls = []
        self.ends_with_poll = False
        while self.buffer:
            offset = self.buffer.find(POLL_HEADER)
            self.ends_with_poll = False
            if offset < 0:
                # Preserve only a prefix of the header crossing the read boundary.
                for size in range(min(len(self.buffer), len(POLL_HEADER) - 1), 0, -1):
                    if self.buffer.endswith(POLL_HEADER[:size]):
                        del self.buffer[:-size]
                        return polls
                self.buffer.clear()
                break
            del self.buffer[:offset]
            if len(self.buffer) < POLL_SIZE:
                break
            try:
                polls.append(decode_report(self.buffer[:POLL_SIZE]))
            except ValueError:
                self.errors += 1
                del self.buffer[0]
            else:
                del self.buffer[:POLL_SIZE]
                self.ends_with_poll = True
        return polls


def encode_reply(report, host_boot, sequence, direction, speed, host_ms):
    # A normal neutral command leaves the handheld remote in control.
    payload = struct.pack("<IIIIBBB5x", report.boot, report.boot, report.epoch, sequence,
                          1, DIRECTIONS.index(direction), speed) + bytes(24)
    body = struct.pack("<BBBBHIII", VERSION, 6, 3, 2, len(payload),
                       host_boot, report.token, host_ms) + payload
    return b"\xa5\x5a" + body + struct.pack("<H", binascii.crc_hqx(body, 0xffff))


def integer(value, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError("integer outside permitted range")
    return value


def _pairs(items):
    result = {}
    for key, value in items:
        if key in result:
            raise ValueError("duplicate JSON key")
        result[key] = value
    return result


def decode_request(raw):
    if not isinstance(raw, (bytes, str)) or len(raw) > 4096:
        raise ValueError("invalid request size")
    packet = json.loads(raw, object_pairs_hook=_pairs)
    if not isinstance(packet, dict) or packet.get("protocol") != PROTOCOL:
        raise ValueError("expected underwater protocol")
    if packet.get("device") != DEVICE:
        raise ValueError("wrong device profile")
    op = packet.get("op")
    if op == "hello":
        if type(packet.get("version")) is not int or packet["version"] != 1:
            raise ValueError("unsupported client version")
    elif op == "manual_input":
        integer(packet.get("seq"), 0, 2**64 - 1)
        integer(packet.get("control_generation"), 1, 2**63 - 1)
        integer(packet.get("speed_percent"), 0, 100)
        if packet.get("direction") not in DIRECTIONS:
            raise ValueError("invalid direction")
    elif op == "manual_stop":
        reason = packet.get("reason", "operator")
        if not isinstance(reason, str) or not 1 <= len(reason) <= 80:
            raise ValueError("invalid stop reason")
    else:
        raise ValueError("unsupported operation")
    return packet
