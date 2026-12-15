import json
import math

import pytest

from operator_gateway.protocol import decode


def test_manual_input_is_a_plain_latest_intent():
    packet = decode(json.dumps({
        "op": "manual_input", "seq": 3, "direction": "FORWARD",
        "speed_percent": 25, "mode": "BOTH", "brush_enabled": False,
        "brush_percent": 0, "thrust_enabled": False, "thrust_percent": 0}).encode())
    assert packet["input"].direction == "FORWARD"
    assert packet["input"].sequence == 3


@pytest.mark.parametrize("packet", [
    {"op": "manual_input", "seq": -1, "direction": "FORWARD", "speed_percent": 25,
     "mode": "BOTH", "brush_enabled": False, "thrust_enabled": False},
    {"op": "manual_input", "seq": 1, "direction": "BAD", "speed_percent": 25,
     "mode": "BOTH", "brush_enabled": False, "thrust_enabled": False},
    {"op": "manual_input", "seq": 1, "direction": "FORWARD", "speed_percent": 101,
     "mode": "BOTH", "brush_enabled": False, "thrust_enabled": False},
    {"op": "task", "action": "acquire"},
])
def test_invalid_packet_rejected(packet):
    with pytest.raises(ValueError):
        decode(json.dumps(packet).encode())


@pytest.mark.parametrize("speed", [0, 1, 24, 25, 37, 50, 75, 99, 100])
def test_manual_speed_accepts_integer_percent_without_quantization(speed):
    packet = dict(op="manual_input", seq=1, direction="FORWARD", speed_percent=speed,
                  mode="BOTH", brush_enabled=False, thrust_enabled=False)
    assert decode(json.dumps(packet))["input"].speed_percent == speed


@pytest.mark.parametrize("speed", [-1, 101, True, False, 25.0, 25.5, "25", None,
                                  float("nan"), float("inf")])
def test_manual_speed_rejects_non_integer_and_out_of_range_values(speed):
    packet = dict(op="manual_input", seq=1, direction="FORWARD", speed_percent=speed,
                  mode="BOTH", brush_enabled=False, thrust_enabled=False)
    with pytest.raises(ValueError, match="speed_percent"):
        decode(json.dumps(packet))


def test_duplicate_keys_rejected():
    with pytest.raises(ValueError):
        decode(b'{"op":"hello","op":"manual_stop"}')


@pytest.mark.parametrize("action", ["start", "pause", "stop", "cancel"])
def test_task_selection_and_request_identity_survive_decoding(action):
    packet = decode(json.dumps(dict(op="task", action=action, task_type="l", request_id="start-1")))
    assert packet == dict(op="task", action=action, task_type="l", request_id="start-1")


@pytest.mark.parametrize("fields", [dict(x=float("nan")), dict(yaw=4.), dict(map_revision=0),
                                    dict(map_revision=True), dict(request_id=42)])
def test_bad_initial_pose_rejected(fields):
    packet = dict(op="initial_pose", x=1., y=2., yaw=0., map_revision=1, request_id="pose-1")
    packet.update(fields)
    with pytest.raises(ValueError):
        decode(json.dumps(packet))


def test_mapping_requests_require_ids_and_confine_file_names():
    import json
    from operator_gateway.protocol import decode
    assert decode(json.dumps(dict(op='mapping', action='save', name=' 一号池 ', request_id='a')))['name'] == '一号池'
    assert decode(json.dumps(dict(op='mapping', action='save', request_id='b')))['name'] == ''
    assert not decode(json.dumps(dict(op='mapping', action='discard', request_id='c', confirm='true')))['confirm']
    for packet in (dict(op='mapping', action='start'),
                   dict(op='mapping', action='load', name='../secret', request_id='a'),
                   dict(op='mapping', action='shell', request_id='a')):
        with pytest.raises(ValueError):
            decode(json.dumps(packet))


@pytest.mark.parametrize("enabled", [True, False])
def test_forward_boost_requires_boolean_and_request_identity(enabled):
    packet = dict(op="task", action="set_forward_boost", task_type="l", request_id="boost", enabled=enabled)
    assert decode(json.dumps(packet)) == packet
    for invalid in [None, 1, 0, "true", [], {}]:
        with pytest.raises(ValueError):
            decode(json.dumps(dict(packet, enabled=invalid)))
    with pytest.raises(ValueError):
        decode(json.dumps(dict(packet, request_id="")))


def test_resume_requires_current_run_identity():
    packet = dict(op='task', action='resume', task_type='l', request_id='resume-1')
    with pytest.raises(ValueError):
        decode(json.dumps(packet))
    packet['run_id'] = 'run-1'
    assert decode(json.dumps(packet)) == packet


def test_map_delete_and_unload_protocol():
    packet = dict(op='mapping', action='delete', name='地图', request_id='delete', confirm=True)
    assert decode(json.dumps(packet))['confirm'] is True
    for name in ('../escape', '/tmp/map', ''):
        with pytest.raises(ValueError):
            decode(json.dumps(dict(packet, name=name)))
    with pytest.raises(ValueError):
        decode(json.dumps(dict(packet, snapshot_id='../escape')))
    assert decode(json.dumps(dict(op='mapping', action='unload', request_id='unload')))['action'] == 'unload'


@pytest.mark.parametrize('value', [0, 1, 50, 75, 76, 99, 100])
def test_cleaning_speed_preserves_raw_integer(value):
    packet = dict(op='task', action='set_cleaning_speed', task_type='l',
                  request_id='speed', value=value)
    assert decode(json.dumps(packet)) == packet


@pytest.mark.parametrize('value', [-1, 101, True, False, 50.0, 50.5, '50', None,
                                  float('nan'), float('inf')])
def test_cleaning_speed_rejects_invalid_value(value):
    packet = dict(op='task', action='set_cleaning_speed', request_id='speed', value=value)
    with pytest.raises(ValueError, match='set_cleaning_speed'):
        decode(json.dumps(packet))


def test_cleaning_speed_requires_request_identity():
    with pytest.raises(ValueError, match='request_id'):
        decode(json.dumps(dict(op='task', action='set_cleaning_speed', value=50)))


def test_start_modes_defaults_and_outdoor_ranges():
    packet = dict(op="mapping", action="start", request_id="start")
    assert decode(json.dumps(packet)) == packet
    assert decode(json.dumps(dict(packet, water_mode="indoor"))) == dict(packet, water_mode="indoor")
    outside = dict(packet, water_mode="outdoor")
    assert decode(json.dumps(outside)) == dict(outside, no_echo_radius_m=3.)
    custom = dict(outside, no_echo_radius_m=5., water_resolution_m=.2)
    assert decode(json.dumps(custom)) == custom
    for bad in (dict(no_echo_radius_m=3., water_mode="indoor"), dict(water_mode="legacy"),
                dict(water_mode="indoor", water_resolution_m=.2),
                dict(no_echo_radius_m=0.), dict(no_echo_radius_m=30.1), dict(no_echo_radius_m=True),
                dict(no_echo_radius_m=math.inf), dict(water_resolution_m=.51),
                dict(water_resolution_m=.5, no_echo_radius_m=.1)):
        with pytest.raises(ValueError):
            decode(json.dumps(dict(outside, **bad)))
