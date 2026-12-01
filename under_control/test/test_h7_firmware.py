"""A real firmware grant drives each reply; virtual milliseconds only."""
import ctypes

import pytest

from under_control.protocol import decode_report
from under_control.session import Session


@pytest.mark.parametrize("direction", ["FORWARD", "REVERSE", "LEFT", "RIGHT"])
def test_firmware_grants_handshake_motion_and_stop(h7, direction):
    session = Session(motion_enabled=True)
    session.opened()
    buffer = ctypes.create_string_buffer(512)
    feedback = []
    for ms in range(4600):
        now = ms / 1000
        h7.test_tick(ms)
        count = h7.test_read(buffer)
        if count:
            poll = decode_report(buffer.raw[:count])
            assert session.receive(poll, now)
            feedback.append(session.snapshot(now))
            reply = session.reply(now)
            h7.test_feed(reply, len(reply), ms + 1)
        if ms == 3500:
            assert session.ready
        if 3500 <= ms < 4000 and ms % 50 == 0:
            accepted, reason = session.submit("qt", dict(control_generation=session.generation,
                direction=direction, speed_percent=41), now)
            assert accepted, reason
        if ms == 3999:
            assert h7.test_output(0) > 0
        if ms == 4000:
            session.stop("released")
    assert feedback[-1]["model"] == {1: "under_black", 2: "under_blue"}[h7.test_model()]
    assert any(s["direction"] == direction and s["speed_percent"] == 41 for s in feedback)
    assert feedback[-1]["stop_confirmed"]
    assert all(h7.test_output(i) == 0 for i in range(4))
