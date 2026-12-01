from dataclasses import replace
import binascii
import json
import struct

import pytest

from under_control.protocol import (DEVICE, PROTOCOL, PollStream, Report, decode_report,
                                    decode_request, encode_reply)
from under_control.session import Session

# One complete unsolicited frame captured on the direct H7 cable at 115200 baud.
CAPTURE = bytes.fromhex(
    "a5 5a 42 05 02 03 28 00 d7 00 00 00 a0 0c 00 00 5b e7 07 00 "
    "d7 00 00 00 02 00 00 00 00 00 00 00 8e c9 00 00 02 00 e3 ff "
    "03 00 01 00 07 00 00 00 01 00 00 00 00 00 00 00 00 00 00 00 fb 56")


def ready():
    session = Session(True)
    session.opened()
    poll = Report(215, 8, 3000, "under_black", 2, 0, 2, "WAIT_NEUTRAL", 150, 0, 0)
    assert session.receive(poll, 0)
    session.reply(0)
    poll = replace(poll, token=9, ms=3160, flags=6, result="OK", ack_seq=session.sequence)
    assert session.receive(poll, .16) and session.ready
    return session, poll


def next_poll(session, poll, now, **changes):
    fields = dict(token=(poll.token+1) & 0xffffffff, ms=(poll.ms+160) & 0xffffffff,
                  ack_seq=session.sequence)
    fields.update(changes)
    return session.receive(replace(poll, **fields), now)


def motion(session):
    return dict(direction="LEFT", speed_percent=60, control_generation=session.generation)


def test_field_capture_and_direct_reply():
    report = decode_report(CAPTURE)
    assert (report.boot, report.token, report.ms, report.model) == (215, 3232, 517979, "under_black")
    assert (report.imu_frames, report.imu_age_ms, report.yaw_cd) == (51598, 2, -29)
    frame = encode_reply(report, 17, 42, "LEFT", 60, 99)
    assert len(frame) == 70
    assert struct.unpack_from("<BBBBHIII", frame, 2) == (0x42, 6, 3, 2, 48, 17, 3232, 99)
    assert struct.unpack_from("<IIIIBBB", frame, 20) == (215, 215, 2, 42, 1, 3, 60)
    assert frame[39:-2] == bytes(29)
    assert int.from_bytes(frame[-2:], "little") == binascii.crc_hqx(frame[2:-2], 0xffff)


def test_stream_fragmentation_resync_and_trailing_data():
    stream = PollStream()
    bad = CAPTURE[:-1] + bytes((CAPTURE[-1] ^ 1,))
    assert not stream.feed(b"$GNGGA,0,0" + bad + CAPTURE[:1])
    assert stream.feed(CAPTURE[1:]) == [decode_report(CAPTURE)]
    assert stream.errors == 1 and stream.ends_with_poll
    assert len(stream.feed(CAPTURE + CAPTURE)) == 2
    assert stream.feed(CAPTURE + b"x") and not stream.ends_with_poll


@pytest.mark.parametrize("offset,value", [(2, 0x41), (3, 2), (4, 1), (5, 1), (6, 39),
                                          (20, 0), (24, 0), (48, 3), (49, 1), (56, 1)])
def test_checks_report_identity_envelope_and_layout(offset, value):
    wire = bytearray(CAPTURE)
    wire[offset] = value
    wire[-2:] = struct.pack("<H", binascii.crc_hqx(wire[2:-2], 0xffff))
    with pytest.raises(ValueError):
        decode_report(wire)


def test_old_ack_cannot_unlock_or_confirm_new_stop():
    core, poll = ready()
    core.reply(.16)
    core.stop("release")
    assert next_poll(core, poll, .32)
    assert not core.ready and not core.snapshot(.32)["stop_confirmed"]


@pytest.mark.parametrize("change", [dict(source="RC"), dict(epoch=3), dict(boot=216),
                                     dict(model="under_blue"), dict(result="HEADING_FEEDBACK_FAULT"),
                                     dict(ack_seq=0), dict(flags=2)])
def test_identity_rc_fault_or_missing_ack_drops_lease(change):
    core, poll = ready()
    old = motion(core)
    assert core.submit("a", old, .17)[0]
    assert not core.stop("other", "b")
    core.reply(.17)
    if "source" in change:
        change = dict(flags=8, result="RC")
    assert next_poll(core, poll, .32, **change)
    assert not core.ready and not core.submit("a", old, .32)[0]
    assert core.reply(.32)[36:39] == bytes((1, 0, 0))


def test_duplicate_poll_wrap_and_input_expiry():
    core, poll = ready()
    old = motion(core)
    core.submit("a", old, .16)
    assert core.reply(.17)[36:39] == bytes((1, 3, 60))
    assert not core.receive(poll, .18)
    assert core.report_at == .16
    core.report = replace(poll, token=0xffffffff, ms=0xfffffff0)
    assert next_poll(core, core.report, .32)
    assert core.reply(.42)[36:39] == bytes((1, 0, 0))
    assert not core.submit("a", old, .42)[0]
    assert not core.snapshot(.73)["control_fresh"]


@pytest.mark.parametrize("fields", [dict(speed_percent=True), dict(direction="UP"),
    dict(control_generation=0), dict(speed_percent=101), dict(seq=-1),
    dict(protocol="f1-operator-v1"), dict(device="f103"), dict(op="task")])
def test_reject_wrong_device_and_invalid_commands(fields):
    packet = dict(protocol=PROTOCOL, device=DEVICE, op="manual_input", seq=1,
                  control_generation=1, direction="FORWARD", speed_percent=25)
    packet.update(fields)
    with pytest.raises(ValueError):
        decode_request(json.dumps(packet))


def test_reject_duplicate_json_key():
    with pytest.raises(ValueError):
        decode_request('{"op":"hello","op":"manual_input"}')
