"""Exercise RPC sequencing and stale-state interlocks without moving hardware."""
import json
import math
import time
from concurrent.futures import Future
from types import SimpleNamespace

import pytest
from builtin_interfaces.msg import Time
from std_msgs.msg import String

from operator_gateway.task_control import TaskControl


class Client:
    def __init__(self):
        self.calls = []
        self.available = True

    def service_is_ready(self):
        return self.available

    def call_async(self, request):
        future = Future()
        self.calls.append((request, future))
        return future


class Gateway(TaskControl):
    def __init__(self):
        self.params = {}
        self.sent = []
        self.clients = {}
        self.hub = SimpleNamespace(send=lambda client, packet: self.sent.append(packet))
        self._init_tasks()
        self.token = ""
        self.control_state = {}
        self._manual_acquires = 0
        self.manual_releases = []
        self.active_client = "app"
        self.map_revision = 1
        self.map_data = dict(frame_id="map", revision=1, width=100, height=100, resolution=.1,
                             origin=dict(x=0., y=0., yaw=0.))
        self.ready()

    def declare_parameter(self, name, value):
        self.params[name] = value

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def create_client(self, _, path):
        self.clients[path] = Client()
        return self.clients[path]

    def create_subscription(self, *args):
        pass

    def get_clock(self):
        class Clock:
            def now(self):
                ns = time.time_ns()
                return SimpleNamespace(nanoseconds=ns, to_msg=lambda: Time(sec=ns//10**9, nanosec=ns % 10**9))
        return Clock()

    def _stop_manual(self, reason):
        self.token = ""

    def _fresh_ready(self):
        return True

    def ready(self):
        self._localization(String(data=json.dumps(dict(stamp_ns=time.time_ns(), ready=True,
            state="LOCALIZATION_READY", map_id="map-a", initial_pose_received=True))))
        for kind in ("rectangle", "l"):
            self.status(kind)

    def status(self, kind, **fields):
        value = dict(stamp_ns=time.time_ns(), task_type=kind, map_id="map-a", can_start=True,
                     start_blockers=[], phase="IDLE", run_id="old")
        value.update(fields)
        self._task_status(kind, String(data=json.dumps(value)))


def task(kind="l", action="start", request_id="request-1"):
    return dict(op="task", task_type=kind, action=action, request_id=request_id,
                **({"run_id": "old"} if action == "resume" else {}))


def initial_pose():
    return dict(op="initial_pose", request_id="pose-1", map_revision=1, x=2., y=3., yaw=math.pi/2)


@pytest.mark.parametrize("kind", ["rectangle", "l"])
def test_forward_boost_setting_waits_for_ack_and_fresh_matching_status(kind):
    g = Gateway()
    g.status(kind, forward_boost_enabled=False, forward_boost_editable=True)
    packet = dict(task(kind, "set_forward_boost"), enabled=True)
    assert g._task_view(kind)["can_set_forward_boost"]
    g._operation_request("app", packet)
    client = g.task_clients[kind]["set_forward_boost"]
    assert client.calls[-1][0].data is True
    g._operation_request("app", packet)  # Duplicate never writes twice.
    assert len(client.calls) == 1
    respond(client)
    g._task_tick()
    assert g.command_pending["stage"] == "boost_status"
    g._operation_request("app", task(kind, request_id="start-before-confirmation"))
    assert not g.task_clients[kind]["start"].calls
    g.status(kind, forward_boost_enabled=True, forward_boost_editable=True)
    g._task_tick()
    assert g.command_pending is None and g.sent[-1]["success"]
    g._operation_request("app", packet)
    assert len(client.calls) == 1


@pytest.mark.parametrize("failure", ["running", "paused", "stale", "old_controller", "other_task", "service", "handover"])
def test_forward_boost_rejected_unless_confirmed_pre_start(failure):
    g = Gateway()
    g.status("l", forward_boost_enabled=False, forward_boost_editable=True)
    packet = dict(task("l", "set_forward_boost"), enabled=True)
    if failure == "running":
        g.status("l", phase="FOLLOW", forward_boost_enabled=False, forward_boost_editable=False)
    elif failure == "paused":
        g.status("l", phase="PAUSED", forward_boost_enabled=False, forward_boost_editable=False)
    elif failure == "stale":
        g.task_received["l"] -= 1
    elif failure == "old_controller":
        g.tasks["l"].pop("forward_boost_enabled")
    elif failure == "other_task":
        g.status("rectangle", phase="FOLLOW")
    elif failure == "service":
        g.task_clients["l"]["set_forward_boost"].available = False
    elif failure == "handover":
        g._manual_acquires = 1
        g._operation_request("app", packet)
        g.status("l", phase="FOLLOW")
        g._manual_acquires = 0
        g._task_tick()
    if failure != "handover":
        g._operation_request("app", packet)
    assert not g.task_clients["l"]["set_forward_boost"].calls
    assert not g.sent[-1]["success"]


def test_forward_boost_service_failure_does_not_change_reported_setting():
    g = Gateway()
    g.status("l", forward_boost_enabled=False, forward_boost_editable=True)
    g._operation_request("app", dict(task("l", "set_forward_boost"), enabled=True))
    respond(g.task_clients["l"]["set_forward_boost"], success=False)
    assert not g.sent[-1]["success"] and g.command_pending is None
    assert g._task_view("l")["forward_boost_enabled"] is False


def respond(client, success=True):
    client.calls[-1][1].set_result(SimpleNamespace(success=success, message="response"))


def test_routes_l_task_and_waits_for_new_run_snapshot():
    g = Gateway()
    g._operation_request("app", task())
    assert len(g.task_clients["l"]["start"].calls) == 1
    assert not g.task_clients["rectangle"]["start"].calls
    respond(g.task_clients["l"]["start"])
    assert g.command_pending["stage"] == "status"
    g._task_tick()
    assert g.command_pending  # Old idle snapshot is not proof of a new start.
    g.status("l", phase="PLANNING", run_id="new-run")
    g._task_tick()
    assert g.command_pending is None and g.sent[-1]["success"]
    assert g.task_locks == {"l"}
    g._operation_request("app", task("rectangle", request_id="other"))
    assert not g.sent[-1]["success"]
    assert not g.task_clients["rectangle"]["start"].calls


@pytest.mark.parametrize("failure", ["loc_age", "source_age", "task_age", "map", "type", "service"])
def test_start_rejects_bad_evidence(failure):
    g = Gateway()
    if failure == "loc_age":
        g.localization_received -= 1
    elif failure == "source_age":
        g.localization["stamp_ns"] -= 10**9
    elif failure == "task_age":
        g.task_received["l"] -= 1
    elif failure == "map":
        g.tasks["l"]["map_id"] = "other-map"
    elif failure == "type":
        g.tasks["l"]["task_type"] = "rectangle"
    else:
        g.task_clients["l"]["start"].available = False
    g._operation_request("app", task())
    assert not g.sent[-1]["success"]
    assert not g.task_clients["l"]["start"].calls


def test_start_waits_for_pending_manual_acquisition_and_release():
    g = Gateway()
    g._manual_acquires = 1
    g._operation_request("app", task())
    assert not g.task_clients["l"]["start"].calls
    g._manual_acquires = 0
    release = Future()
    g.manual_releases = [release]
    g._task_tick()
    assert not g.task_clients["l"]["start"].calls
    release.set_result(SimpleNamespace(success=True))
    g._task_tick()
    assert len(g.task_clients["l"]["start"].calls) == 1


def test_late_start_reply_is_followed_by_cancel_never_restarts():
    g = Gateway()
    g._operation_request("app", task())
    g.command_pending["since"] -= 4
    g._task_tick()
    assert g.command_pending and g.sent[-1]["pending"]
    g._operation_request("app", task(action="cancel", request_id="stop"))
    assert not g.task_clients["l"]["cancel"].calls
    respond(g.task_clients["l"]["start"])
    assert len(g.task_clients["l"]["cancel"].calls) == 1
    respond(g.task_clients["l"]["cancel"])
    assert g.command_pending is None
    assert len(g.task_clients["l"]["start"].calls) == 1


def test_cancel_while_waiting_for_start_snapshot_is_dispatched():
    g = Gateway()
    g._operation_request("app", task())
    respond(g.task_clients["l"]["start"])
    g._operation_request("app", task(action="pause", request_id="stop"))
    assert len(g.task_clients["l"]["pause"].calls) == 1


def test_duplicate_request_cannot_execute_twice():
    g = Gateway()
    packet = task(action="cancel")
    g._operation_request("app", packet)
    g._operation_request("app", packet)
    respond(g.task_clients["l"]["cancel"])
    g._operation_request("app", packet)
    assert len(g.task_clients["l"]["cancel"].calls) == 1


def test_stale_terminal_state_cannot_release_task_lock():
    g = Gateway()
    g.status("l", phase="FOLLOW")
    g.status("l", phase="COMPLETE", stamp_ns=time.time_ns()-10**9)
    assert "l" in g.task_locks
    g.status("l", phase="COMPLETE")
    assert not g.task_locks


def test_initial_pose_uses_map_frame_and_does_not_reuse_old_ready():
    g = Gateway()
    g._operation_request("app", initial_pose())
    request = g.initial_pose_client.calls[-1][0]
    assert request.pose.header.frame_id == "map"
    assert request.pose.pose.pose.position.x == 2.
    assert request.pose.pose.pose.orientation.z == pytest.approx(math.sqrt(.5))
    assert not g._localization_view()["ready"]
    stamp = g.initial_pose_stamp
    respond(g.initial_pose_client)
    assert not g._localization_view()["ready"]
    g.localization["initial_pose_stamp_ns"] = stamp
    g._localization(String(data=json.dumps(g.localization)))
    assert g._localization_view()["ready"]


@pytest.mark.parametrize("failure", ["revision", "bounds", "busy"])
def test_initial_pose_rejects_wrong_map_or_running_task(failure):
    g = Gateway()
    packet = initial_pose()
    if failure == "revision":
        packet["map_revision"] = 2
    elif failure == "bounds":
        packet["x"] = -1.
    else:
        g.status("rectangle", phase="NAVIGATING")
    g._operation_request("app", packet)
    assert not g.sent[-1]["success"]
    assert not g.initial_pose_client.calls


def test_unknown_start_result_stays_locked_until_explicit_cancel():
    g = Gateway()
    g._operation_request("app", task())
    g.task_clients["l"]["start"].calls[-1][1].set_exception(RuntimeError("transport lost"))
    g.status("l", phase="IDLE")
    assert "l" in g.task_locks
    g._operation_request("app", task(action="cancel", request_id="cancel"))
    respond(g.task_clients["l"]["cancel"])
    assert not g.task_locks and not g.uncertain_tasks


@pytest.mark.parametrize("action", ["pause", "stop", "cancel"])
def test_stop_action_after_late_start_response(action):
    g = Gateway()
    g._operation_request("app", task())
    g._operation_request("app", task(action=action, request_id="halt-1"))
    assert not g.task_clients["l"][action].calls
    respond(g.task_clients["l"]["start"])
    assert len(g.task_clients["l"][action].calls) == 1
    assert not g.task_clients["rectangle"][action].calls
    respond(g.task_clients["l"][action])
    assert g.command_pending is None


def pose_at(seconds, x=0., y=0.):
    return dict(x=x, y=y, stamp=dict(sec=int(seconds), nanosec=round(seconds % 1 * 1e9)))


def test_history_breaks_on_gaps_jumps_relocalization_and_keeps_terminal_snapshot():
    from operator_gateway.tracks import TaskTrack
    h = TaskTrack(limit=6)
    def update(t, x, **kw):
        h.update("map-a", "run-a", pose_at(t, x), recording=True, **kw)
    update(1., 0., epoch=1)
    update(1.25, .1, epoch=1)
    update(1.5, .1, epoch=1)  # No duplicate stationary points.
    assert h.count == 2
    update(2.5, .2, epoch=1)  # Missing localization.
    update(2.75, 1., epoch=1)  # Jump.
    update(3., 1.1, epoch=2)  # Localization restarted.
    assert [len(s) for s in h.snapshot()["segments"]] == [2, 1, 1, 1]
    before = h.snapshot()
    h.update("map-a", "run-a", pose_at(4., 2.), recording=False)
    assert h.snapshot() == before
    update(4.25, 2.1, epoch=2)
    update(4.5, 2.2, epoch=2)
    assert h.count == 6 and h.truncated
    assert h.snapshot()["segments"][0] == [[.1, 0.]]
    h.update("map-a", "new-run", pose_at(5., 0.), recording=True)
    assert h.count == 1 and not h.truncated
    h.update("map-b", "new-run", None, recording=False)
    assert h.count == 0


def test_task_telemetry_records_only_current_run_with_ready_localization():
    g = Gateway()
    g.pose = pose_at(1.)
    g.status("l", phase="FOLLOW", run_id="run")
    snapshot = g._task_telemetry()
    assert "actual_track" not in snapshot["tasks"]["l"]
    assert g.task_tracks["l"].snapshot()["point_count"] == 1
    assert g.task_tracks["rectangle"].snapshot()["point_count"] == 0
    g.localization_received -= 1
    g.pose = pose_at(1.25, .1)
    g._task_telemetry()
    assert g.task_tracks["l"].snapshot()["point_count"] == 1
    g.ready()
    g.status("l", phase="FOLLOW", run_id="run")
    g.pose = pose_at(1.5, .2)
    g._task_telemetry()
    track = g.task_tracks["l"].snapshot()
    assert track["segments"] == [[[0., 0.]], [[.2, 0.]]]
    g.status("l", phase="STOPPED", run_id="run")
    g.pose = pose_at(1.75, .3)
    g._task_telemetry()
    assert g.task_tracks["l"].snapshot() == track
    # A source-stale packet cannot replace this run's history.
    g.status("l", run_id="old", stamp_ns=time.time_ns()-10**9)
    g._task_telemetry()
    assert g.task_tracks["l"].snapshot() == track


def test_task_view_omits_expected_track_and_duplicate_localization():
    g = Gateway()
    g.status("l", expected_track={"points": [1, 2]}, localization_snapshot={"state": "ready"})
    view = g._task_telemetry()["tasks"]["l"]
    assert "expected_track" not in view and "localization_snapshot" not in view


def paused_gateway():
    g = Gateway()
    g.status('l', phase='PAUSED', pause_kind='user', can_resume=True, resume_sequence=0)
    return g


def test_pause_keeps_task_lock_and_resume_confirms_same_run():
    g = paused_gateway()
    assert g._tasks_busy() and g.task_locks == {'l'}
    assert not g._task_view('rectangle')['can_start']
    assert g._initial_pose_error(initial_pose())
    g._operation_request('app', task(action='resume'))
    respond(g.task_clients['l']['resume'])
    # A status emitted before the service executed may arrive after its reply.
    g.status("l", phase="PAUSED", pause_kind="user", can_resume=True, resume_sequence=0)
    g._task_tick()
    assert g.command_pending is not None
    g.status('l', phase='FOLLOW', run_id='old', resume_sequence=1)
    g._task_tick()
    assert g.command_pending is None and g.sent[-1]['success']
    g._operation_request('app', task(action='resume'))
    assert len(g.task_clients['l']['resume'].calls) == 1


def test_cancel_during_resume_is_dispatched_after_late_reply():
    g = paused_gateway()
    g._operation_request('app', task(action='resume'))
    g._operation_request('app', task(action='cancel', request_id='cancel'))
    assert not g.task_clients['l']['cancel'].calls
    respond(g.task_clients['l']['resume'])
    assert len(g.task_clients['l']['cancel'].calls) == 1
    respond(g.task_clients['l']['cancel'])
    g.status('l', phase='CANCELLED')
    assert not g.task_locks


def test_resume_rejects_request_for_old_run():
    g = paused_gateway()
    g._operation_request('app', dict(task(action='resume'), run_id='previous-run'))
    assert not g.sent[-1]['success']
    assert not g.task_clients['l']['resume'].calls


def speed_status(g, kind='l', value=0, **fields):
    status = dict(cleaning_speed=value, forward_boost_percent=(value+1)//2,
                  forward_boost_enabled=value > 0, forward_boost_editable=True)
    status.update(fields)
    g.status(kind, **status)


@pytest.mark.parametrize('kind', ['rectangle', 'l'])
@pytest.mark.parametrize('value', [0, 1, 50, 75, 100])
def test_cleaning_speed_waits_for_service_and_matching_fresh_raw_status(kind, value):
    g = Gateway()
    speed_status(g, kind)
    packet = dict(task(kind, 'set_cleaning_speed'), value=value)
    assert g._task_view(kind)['can_set_cleaning_speed']
    g._operation_request('app', packet)
    client = g.task_clients[kind]['set_cleaning_speed']
    assert client.calls[-1][0].value == value  # Gateway never quantizes.
    g._operation_request('app', packet)
    assert len(client.calls) == 1
    speed_status(g, kind, value)
    g._task_tick()
    assert g.command_pending['stage'] == 'service'
    respond(client)
    speed_status(g, kind, value, stamp_ns=g.command_pending['sent_ns']-1)
    g._task_tick()
    assert g.command_pending['stage'] == 'cleaning_speed_status'
    assert not g._task_view(kind)['can_start']
    assert not g._task_view(kind)['can_set_cleaning_speed']
    g._operation_request('app', task(kind, request_id='early-start'))
    assert not g.task_clients[kind]['start'].calls
    speed_status(g, kind, value)
    g._task_tick()
    assert g.command_pending is None and g.sent[-1]['success']
    g._operation_request('app', packet)
    assert len(client.calls) == 1
    assert g._task_view(kind)['cleaning_speed'] == value


@pytest.mark.parametrize('mismatch', ['raw', 'mapped', 'bool', 'map', 'kind'])
def test_cleaning_speed_confirmation_rejects_inconsistent_status(mismatch):
    g = Gateway()
    speed_status(g)
    g._operation_request('app', dict(task(action='set_cleaning_speed'), value=75))
    respond(g.task_clients['l']['set_cleaning_speed'])
    fields = {'raw': dict(cleaning_speed=76),  # Same mapped 38 is insufficient.
              'mapped': dict(forward_boost_percent=37),
              'bool': dict(forward_boost_enabled=False),
              'map': dict(map_id='different-map'),
              'kind': dict(task_type='rectangle')}[mismatch]
    speed_status(g, value=75, **fields)
    g._task_tick()
    assert g.command_pending is not None
    speed_status(g, value=75)
    g._task_tick()
    assert g.command_pending is None and g.sent[-1]['success']


@pytest.mark.parametrize('failure', ['running', 'paused', 'stale', 'old_controller',
    'other_task', 'service', 'handover', 'malformed', 'mapping', 'map', 'uncertain'])
def test_cleaning_speed_rejected_unless_confirmed_pre_start(failure):
    g = Gateway()
    speed_status(g)
    packet = dict(task(action='set_cleaning_speed'), value=75)
    if failure in ('running', 'paused'):
        speed_status(g, phase='FOLLOW' if failure == 'running' else 'PAUSED')
    elif failure == 'stale':
        g.task_received['l'] -= 1
    elif failure == 'old_controller':
        g.tasks['l'].pop('cleaning_speed')
    elif failure == 'other_task':
        g.status('rectangle', phase='FOLLOW')
    elif failure == 'service':
        g.task_clients['l']['set_cleaning_speed'].available = False
    elif failure == 'malformed':
        g.tasks['l']['cleaning_speed'] = False
    elif failure == 'mapping':
        g._runtime_busy = lambda: True
    elif failure == 'map':
        g.tasks['l']['map_id'] = 'different-map'
    elif failure == 'uncertain':
        g.uncertain_tasks.add('rectangle')
    elif failure == 'handover':
        g._manual_acquires = 1
        g._operation_request('app', packet)
        speed_status(g, phase='FOLLOW')
        g._manual_acquires = 0
        g._task_tick()
    if failure != 'handover':
        assert not g._task_view('l')['can_set_cleaning_speed']
        g._operation_request('app', packet)
    assert not g.task_clients['l']['set_cleaning_speed'].calls
    assert not g.sent[-1]['success']


def test_cleaning_speed_failure_and_timeout_never_claim_new_setting_or_retry():
    g = Gateway()
    speed_status(g, value=50)
    g._operation_request('app', dict(task(action='set_cleaning_speed'), value=75))
    client = g.task_clients['l']['set_cleaning_speed']
    respond(client, success=False)
    assert not g.sent[-1]['success'] and g.command_pending is None
    assert g._task_view('l')['cleaning_speed'] == 50
    g._operation_request('app', dict(task(action='set_cleaning_speed', request_id='retry'), value=75))
    respond(client)
    g.command_pending['since'] -= 4
    g._task_tick()
    assert not g.sent[-1]['success'] and g.sent[-1]['pending']
    assert g.command_pending is not None and len(client.calls) == 2
    speed_status(g, value=75)
    g._task_tick()
    assert g.command_pending is None and g.sent[-1]['success']


def test_patrol_spacing_waits_for_matching_readback_and_locks_other_tasks():
    g = Gateway()
    g.status("area_patrol", lane_spacing_m=.4)
    packet = dict(task("area_patrol","set_lane_spacing"), spacing_m=.55)
    assert g._task_view("area_patrol")["can_set_lane_spacing"]
    g._operation_request("app", packet)
    client = g.task_clients["area_patrol"]["set_lane_spacing"]
    assert client.calls[-1][0].spacing_m == .55
    respond(client)
    g._task_tick()
    assert g.command_pending
    g.status("area_patrol", lane_spacing_m=.55)
    g._task_tick()
    assert g.sent[-1]["success"] and not g.command_pending
    g.status("area_patrol", phase="PATROLLING")
    assert not g._task_view("area_patrol")["can_set_lane_spacing"]
    assert not g._task_view("rectangle")["can_start"]


def test_manual_handoff_with_fifth_thruster_locked_only_for_patrol():
    g = Gateway()
    g.token = "manual-token"
    g.control_state = dict(owner="operator_app", allow_fifth_thruster=False)
    for kind in ("area_patrol", "rectangle", "l"):
        g.status(kind, can_start=False, start_blockers=[dict(code="bridge", message="bridge is not READY")])
        assert g._task_view(kind)["can_start"] == (kind == "area_patrol")


def test_only_patrol_accepts_a_fresh_open_water_localization():
    g = Gateway()
    g.status("area_patrol")
    g.localization.update(ready=False, state="LOCALIZATION_CHECK", patrol_ready=True,
                          patrol_state="LOCALIZATION_READY", outdoor=True, pose_source="gnss_imu")
    assert g._task_view("area_patrol")["can_start"]
    assert not g._task_view("l")["can_start"]
    assert not g._task_view("rectangle")["can_start"]
    g.initial_pose_stamp = 123
    assert not g._task_view("area_patrol")["can_start"]
    g.initial_pose_stamp = None
    g.localization_received -= 1.
    assert not g._task_view("area_patrol")["can_start"]
    g.localization_received = time.monotonic()
    g.localization.update(ready=True, state="LOCALIZATION_READY", patrol_ready=False)
    assert not g._task_view("area_patrol")["can_start"]
    assert g._task_view("rectangle")["can_start"]
