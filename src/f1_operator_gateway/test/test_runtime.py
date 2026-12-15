from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
import time

import pytest

from operator_gateway.runtime import RuntimeControl
from operator_gateway.map_store import MapStore
from test_task_control import Gateway
from test_map_store import triplet


class RuntimeGateway(RuntimeControl, Gateway):
    def __init__(self, tmp_path):
        super().__init__()
        self.runtime_enabled = True
        self.runtime = dict(mode='idle', phase='IDLE', current_map='', session_id='', last_saved=None)
        self.runtime_pending = self.runtime_process = None
        self.feature_processes = {}
        self.catalog_future = None
        self.runtime_accept_map = False
        self.runtime_epoch_ns = 0
        self.runtime_scan_received = time.monotonic()
        self.runtime_scan_valid = True
        self.runtime_pool = ThreadPoolExecutor(max_workers=1)
        self.map_store = MapStore(tmp_path)
        self.runtime_log = tmp_path / 'log'
        self.params.update(mapping_resolution=.05, scan_topic='/pavo2_scan', publish_lidar_tf=True,
                           use_rtk=True, use_wt102_heading=True, wt102_port='/dev/ttyTHS1', start_wt102_driver=True,
                           output_enabled=False, rectangle_config='', l_config='', patrol_config='', localization_config='')
        self.pose = dict(x=0, y=0, yaw=0)
        self.map_signature = None
        self.tf_buffer = SimpleNamespace(clear=lambda: None)
        self.hub.broadcast = lambda packet: self.sent.append(packet)
        self.names = []
        self.get_node_names = lambda: self.names
        self.count_publishers = lambda topic: 0
        self.write_state_client = self.create_client(None, '/write_state')
        self.write_state_type = SimpleNamespace(Request=lambda **kwargs: SimpleNamespace(**kwargs))
        self.manual_stops = []
        self._stop_manual = self.manual_stops.append

    def close(self):
        self.runtime_pool.shutdown()


def request(action, **fields):
    return dict(dict(op='mapping', action=action, request_id=action), **fields)


def tick_until(node, predicate, timeout=3):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        node._runtime_tick()
        if predicate():
            return
        time.sleep(.005)
    raise AssertionError((node.runtime, node.runtime_pending, node.sent))


@pytest.fixture
def node(tmp_path):
    value = RuntimeGateway(tmp_path)
    yield value
    value.close()


def test_busy_and_stale_scan_prevent_mapping_and_manual_is_interlocked(node):
    node.task_locks.add('l')
    node._runtime_request('app', request('start'))
    assert not node.sent[-1]['success'] and node.runtime_pending is None
    node.task_locks.clear()
    node.runtime_scan_valid = False
    node._runtime_request('app', request('start', request_id='start2'))
    assert '雷达' in node.sent[-1]['message']
    node.runtime_scan_valid = True
    node._runtime_request('app', request('start', request_id='start3'))
    assert node._tasks_busy() and not node._runtime_task_allowed()
    node.active_client = None
    node._runtime_tick()
    assert node.runtime_pending is None and not node.sent[-1]['success']


def test_runtime_reset_invalidates_background_map_and_track_snapshot(node):
    resets = []
    node.map_stream = SimpleNamespace(reset=lambda: resets.append(True))
    node._last_tracks = {"l": "previous run"}
    node.runtime["session_id"] = "runtime-new-session"
    node._runtime_reset()
    assert resets == [True]
    assert node.map_data is None and node._last_tracks is None
    assert node.sent[-1]["type"] == "map" and node.sent[-1]["map"] is None
    assert node.sent[-1]["runtime_session_id"] == "runtime-new-session"
    assert "session_id" not in node.sent[-1]


def test_external_cartographer_conflict_never_starts_or_kills_process(node, monkeypatch):
    monkeypatch.setattr('operator_gateway.runtime.ManagedProcess', lambda *args: pytest.fail('must not launch'))
    node.names = ['cartographer_node']
    node._runtime_request('app', request('start'))
    node._runtime_tick()
    node._runtime_tick()
    node.runtime_pending['since'] -= 9
    node._runtime_tick()
    assert node.runtime_pending is None
    assert not node.sent[-1]['success'] and '重复' in node.sent[-1]['message']


def test_duplicate_start_only_spawns_once_and_reset_clears_old_map(node, monkeypatch):
    processes = []
    def spawn(command, log):
        processes.append(command)
        return SimpleNamespace(alive=lambda: True, stop=lambda: None)
    monkeypatch.setattr('operator_gateway.runtime.ManagedProcess', spawn)
    packet = request('start')
    node._runtime_request('app', packet)
    node._runtime_request('app', packet)
    assert node.sent[-1]['pending']
    tick_until(node, lambda: node.runtime_pending is None)
    assert node.runtime['mode'] == 'mapping' and node.runtime['phase'] == 'MAPPING'
    assert node.map_data is None and not node.tasks and not node.localization
    node._runtime_request('app', packet)
    assert len(processes) == 1
    assert 'mode:=mapping' in processes[0]
    assert 'use_rtk:=true' in processes[0]
    assert 'use_wt102_heading:=true' in processes[0] and 'wt102_port:=/dev/ttyTHS1' in processes[0]


def test_save_failure_preserves_mapping_and_snapshot_then_retry_succeeds(node, monkeypatch):
    node.runtime.update(mode='mapping', phase='MAPPING')
    node.runtime_process = SimpleNamespace(alive=lambda: True, stop=lambda: None)
    node._runtime_request('app', request('save_end', name='新场地'))
    tick_until(node, lambda: node.runtime_pending['stage'] == 'writing')
    write, future = node.write_state_client.calls[0]
    Path(write.filename).write_bytes(b'cartographer-state')
    def failure(*args):
        raise RuntimeError('export failed')
    monkeypatch.setattr('operator_gateway.runtime.export_map', failure)
    future.set_result(SimpleNamespace(status=SimpleNamespace(code=0, message='OK')))
    tick_until(node, lambda: node.runtime_pending is None)
    assert node.runtime['mode'] == 'mapping' and node.runtime['phase'] == 'MAPPING'
    assert not node.sent[-1]['success']
    assert not node.map_store.catalog() and len(node.map_store.recovered()) == 1
    def export(stem, *args):
        triplet(Path(stem).parent, Path(stem).name)
    monkeypatch.setattr('operator_gateway.runtime.export_map', export)
    node._runtime_request('app', request('retry_export', name='新场地'))
    tick_until(node, lambda: node.runtime_pending is None)
    assert node.sent[-1]['success']
    assert node.map_store.catalog()[0]['valid']
    assert node.runtime['mode'] == 'mapping'  # Retry is a snapshot, not an implicit exit.
    assert len(node.write_state_client.calls) == 1


def test_save_inflight_timeout_remains_uncertain_and_never_reissues(node):
    node.runtime.update(mode='mapping', phase='MAPPING')
    node._runtime_request('app', request('save', name='pending'))
    tick_until(node, lambda: node.runtime_pending['stage'] == 'writing')
    node.runtime_pending['since'] -= 121
    node._runtime_tick()
    node._runtime_request('app', request('save', name='pending'))
    assert node.runtime_pending['stage'] == 'writing'
    assert len(node.write_state_client.calls) == 1
    assert '待确认' in node.runtime['message']


def test_load_invalid_map_keeps_existing_mode_and_discard_requires_confirmation(node):
    node.runtime.update(mode='localization', phase='LOCALIZATION', current_map='existing')
    node._runtime_request('app', request('load', name='missing'))
    tick_until(node, lambda: node.runtime_pending is None)
    assert node.runtime['current_map'] == 'existing' and node.runtime['mode'] == 'localization'
    node.runtime.update(mode='mapping', phase='MAPPING')
    node._runtime_request('app', request('discard'))
    assert not node.sent[-1]['success']
    node._runtime_request('app', request('load', name='missing', request_id='load2'))
    assert not node.sent[-1]['success'] and node.runtime['mode'] == 'mapping'


def test_delete_guard_and_success(node):
    triplet(node.map_store.root, 'old')
    node.runtime['current_map'] = 'old'
    node._runtime_request('app', request('delete', name='old', confirm=True))
    assert not node.sent[-1]['success'] and node.map_store.path('old').exists()
    node.runtime['current_map'] = ''
    node._runtime_request('app', request('delete', request_id='missing-confirm', name='old'))
    assert not node.sent[-1]['success']
    node._runtime_request('app', request('delete', request_id='confirmed', name='old', confirm=True))
    tick_until(node, lambda: node.runtime_pending is None)
    assert node.sent[-1]['success'] and not node.map_store.path('old').exists()


def test_unload_clears_runtime_only_after_child_and_graph_exit(node):
    node.runtime.update(mode='localization', phase='LOCALIZATION', current_map='old', task_kinds=[])
    calls = []
    node.runtime_process = SimpleNamespace(stop=lambda: calls.append('stop'), alive=lambda: True)
    node.names = ['pool_controller']
    node._runtime_request('app', request('unload'))
    tick_until(node, lambda: node.runtime_pending['stage'] == 'clear_graph')
    node._runtime_tick()
    assert node.runtime_pending and calls == ['stop']
    node.names = []
    tick_until(node, lambda: node.runtime_pending is None)
    assert node.runtime['mode'] == 'idle' and not node.runtime['current_map']
    assert node.map_data is None and node.pose is None and not node.tasks


def test_lake_snapshot_without_echo_keeps_track_on_export_retry(node, monkeypatch):
    from operator_gateway.tracks import SurveyTrack
    node.runtime.update(mode='mapping', phase='MAPPING')
    node.runtime_scan_valid = False
    node.survey_track = SurveyTrack()
    for i in range(3):
        node.survey_track.update(dict(x=float(i), y=0., yaw=.5, stamp=dict(sec=i+1, nanosec=0)), 'gnss_imu')
    node.survey_track.update(None, 'unavailable')
    node.survey_track.update(dict(x=9., y=1., yaw=.7, stamp=dict(sec=10, nanosec=0)), 'lidar')
    now = node.get_clock().now().nanoseconds
    node.survey_status = (now, {'source': 'gnss_imu'})
    node._runtime_request('app', request('save', name='lake'))
    tick_until(node, lambda: node.runtime_pending['stage'] == 'writing')
    write, future = node.write_state_client.calls[0]
    Path(write.filename).write_bytes(b'state')
    future.set_result(SimpleNamespace(status=SimpleNamespace(code=0)))
    def fail(*args):
        raise RuntimeError("export interrupted")
    monkeypatch.setattr('operator_gateway.runtime.export_map', fail)
    tick_until(node, lambda: node.runtime_pending is None)
    assert len(node.map_store.recovered()) == 1
    monkeypatch.setattr('operator_gateway.runtime.export_map',
                        lambda stem, *args: triplet(Path(stem).parent, Path(stem).name))
    node._runtime_request('app', request('retry_export', name='lake'))
    tick_until(node, lambda: node.runtime_pending is None)
    import json
    track = json.loads(node.map_store.path('lake', '.track.json').read_text())
    assert track['samples'][-1] == [10_000_000_000, 9., 1., .7, 'lidar', 1]
    assert node.map_store.preview('lake')['survey'] == [[[0., 0.], [1., 0.], [2., 0.]], [[9., 1.]]]
    node.map_store.delete('lake')
    assert not node.map_store.path('lake', '.track.json').exists()


def test_short_wall_blocks_only_open_cleaning_after_localization(node, tmp_path, monkeypatch):
    from f1_pool_cleaning.synthetic_map import l_map
    from operator_gateway import runtime

    path = l_map(node.map_store.root)
    path.with_suffix(".pbstream").write_bytes(b"fixture-state")
    path.with_suffix(".track.json").write_text(
        '{"frame_id":"map","fields":["x","y"],"samples":[[-10,1],[-9,1],[-9,1.5]]}')
    # Recorded failure condition with a field override of the extracted route.
    config = tmp_path / "field.yaml"
    config.write_text("l_controller:\n  ros__parameters:\n    route_xy: [0., 0., 2., 0., 2., 0.65]\n")
    node.params["l_config"] = str(config)
    launched = []
    def spawn(command, log):
        launched.append(command)
        return SimpleNamespace(alive=lambda: True, stop=lambda: None, log_path=str(log))
    monkeypatch.setattr(runtime, "ManagedProcess", spawn)
    node._runtime_request("app", request("load", name=path.stem))
    tick_until(node, lambda: node.runtime_pending is None)
    assert node.runtime["phase"] == "MAP_LOADED" and not launched and node.map_data
    session = node.runtime["session_id"]
    node._runtime_request("app", request("enable_task", task_type="area_patrol", session_id=session))
    assert not node.sent[-1]["success"] and node.catalog_future is None

    node._runtime_request("app", request("locate", session_id=session))
    tick_until(node, lambda: node.runtime_pending["stage"] == "ready")
    node.map_data = dict(node.map_data)
    node.localization = dict(map_id=str(path.with_suffix("")), stamp_ns=time.time_ns(), ready=False)
    node.localization_received = time.monotonic()
    tick_until(node, lambda: node.runtime_pending is None)
    assert node.runtime["phase"] == "LOCALIZATION" and len(launched) == 1
    node._runtime_tick()
    assert node.catalog_future is None
    node.localization.update(ready=True, state="LOCALIZATION_READY", stamp_ns=time.time_ns())
    node.localization_received = time.monotonic()
    tick_until(node, lambda: "available_tasks" in node.runtime)
    assert "area_patrol" in node.runtime["available_tasks"] and "l" not in node.runtime["available_tasks"]
    reason = node.task_unavailable_reasons["l"]
    assert all(detail in reason for detail in ("edge_1", "0.650", "0.700"))
    node._runtime_request("app", request("enable_task", request_id="bad", task_type="l", session_id=session))
    assert not node.sent[-1]["success"] and node.sent[-1]["message"] == reason
    assert len(launched) == 1 and node.runtime["session_id"] == session


def test_failed_localization_keeps_loaded_raster_and_allows_retry(node, monkeypatch):
    triplet(node.map_store.root, "map1")
    node._runtime_request("app", request("load", name="map1"))
    tick_until(node, lambda: node.runtime_pending is None)
    session = node.runtime["session_id"]
    raster = node.map_data.copy()
    stopped = []
    monkeypatch.setattr("operator_gateway.runtime.ManagedProcess", lambda *args:
                        SimpleNamespace(alive=lambda: False, stop=lambda: stopped.append(True)))
    node._runtime_request("app", request("locate", session_id=session))
    tick_until(node, lambda: node.runtime_pending is None)
    assert stopped == [True] and not node.sent[-1]["success"]
    assert node.runtime["phase"] == "MAP_LOADED" and node.runtime["session_id"] == session
    assert node.map_data["data_zlib_base64"] == raster["data_zlib_base64"]
    assert node.map_data["revision"] > raster["revision"] and node.runtime_process is None


def test_failed_feature_process_leaves_localization_available(node):
    session = "active-map"
    node.runtime.update(mode="localization", phase="LOCALIZATION", current_map="map1", session_id=session,
                        available_tasks=["area_patrol"], task_kinds=[])
    node.runtime_process = SimpleNamespace(alive=lambda: True, stop=lambda: pytest.fail("localization stopped"))
    child = SimpleNamespace(alive=lambda: False, stop=lambda: None, log_path="feature.log")
    node.feature_processes["area_patrol"] = child
    node.runtime_pending = dict(client="app", packet=request("enable_task", task_type="area_patrol", session_id=session),
                                stage="feature_ready", since=time.monotonic())
    tick_until(node, lambda: node.runtime_pending is None)
    assert not node.sent[-1]["success"] and "feature.log" in node.sent[-1]["message"]
    assert node.runtime["phase"] == "LOCALIZATION" and node.runtime["session_id"] == session
    assert node.runtime_process.alive() and not node.feature_processes


def test_invalid_patrol_track_only_blocks_patrol(tmp_path):
    from f1_pool_cleaning.synthetic_map import rectangle_map
    from operator_gateway.task_catalog import TASK_CONFIGS, task_catalog

    path = rectangle_map(tmp_path)
    path.with_suffix(".track.json").write_text('{"frame_id":"wrong-map"}')
    errors = task_catalog(str(path), dict.fromkeys(TASK_CONFIGS, ""))
    assert "frame_id must be map" in errors["area_patrol"]
    assert "rectangle" not in errors
