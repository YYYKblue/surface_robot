"""ROS node integration with synthetic map-frame localization and TF."""
import json
import math
from pathlib import Path
import time

import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from f1_interfaces.srv import SetLaneSpacing
from f1_area_patrol.controller import PatrolNode


@pytest.fixture(autouse=True)
def isolated_ros(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "113")


def test_preview_pause_resume_and_fault(tmp_path):
    raster = tmp_path/'water.pgm'
    raster.write_bytes(b'P5\n100 60\n255\n'+np.full((60, 100), 255, np.uint8).tobytes())
    path = tmp_path/'water.yaml'
    path.write_text('image: water.pgm\nresolution: 0.05\norigin: [0,0,0]\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    rclpy.init()
    node = PatrolNode(parameter_overrides=[Parameter("map", value=str(path))])
    def update(y=1.):
        now = node.get_clock().now()
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
        tf.header.stamp = now.to_msg()
        tf.transform.translation.x, tf.transform.translation.y = 1., y
        tf.transform.rotation.w = 1.
        node.tf.set_transform(tf, 'test')
        node._localization(String(data=json.dumps(dict(ready=True, state="LOCALIZATION_READY",
            map_id=node.map_id, trajectory_id=1, initial_pose_stamp_ns=1, stamp_ns=now.nanoseconds))))
        node._tick()
    def action(name):
        return node._action(name, None, Trigger.Response()).success
    try:
        assert node.lease is None and not action('start')
        end = time.monotonic()+3.
        while node.route is None and time.monotonic()<end:
            node._tick()  # Map-only preview is available before localization.
            time.sleep(.005)
        node._status()
        assert node.route and node.plan_id and not action("start")
        old_plan = node.plan_id
        update(2.)
        assert action("start") and node.phase == "PATROLLING"
        assert node.plan_id == old_plan
        points = [node.route.legs[0].start] + [s.end for s in node.route.legs]
        nearest = min(range(len(points)), key=lambda i: math.dist(points[i], (1., 2.)))
        assert node.mission.waypoint == nearest
        mission = node.mission
        run_id = node.run_id
        update(2.12)
        assert action('pause') and not node._spacing(SetLaneSpacing.Request(spacing_m=.5), SetLaneSpacing.Response()).success
        assert action('resume') and node.resume_sequence == 1 and node.run_id == run_id
        update(2.12)
        assert node.phase == "PATROLLING" and node.mission is mission and node.plan_id == old_plan
        node._localization(String(data=json.dumps(dict(node.loc, ready=False))))
        assert node.phase == "PAUSED" and node.pause_kind == "fault" and not action("resume")
        assert action("cancel")
        assert node._spacing(SetLaneSpacing.Request(spacing_m=.5), SetLaneSpacing.Response()).success
        assert node.route is None
        update(2.12)
        assert action("start")
        end = time.monotonic()+3.
        while node.phase == "PLANNING" and time.monotonic()<end:
            update(2.12)
            time.sleep(.005)
        assert node.route.spacing == .5 and node.plan_id != old_plan
        assert node.phase == "PATROLLING" and action("cancel")
        assert node._spacing(SetLaneSpacing.Request(spacing_m=.6), SetLaneSpacing.Response()).success
        assert action("start") and node.phase == "PLANNING" and action("cancel")
        end = time.monotonic()+3.
        while node.future is not None and time.monotonic()<end:
            update(2.12)
            time.sleep(.005)
        assert node.route.spacing == .6
        update(2.12)
        assert node.phase == "CANCELLED" and node.lease is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("fault", ["takeover", "unreachable"])
def test_services_hold_and_release_simulated_bridge(tmp_path, fault):
    """Exercise async start, fault stop and the actual actuator topic over local DDS."""
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import SingleThreadedExecutor
    from f1_interfaces.msg import ActuatorCommand, ControlState
    from f1_interfaces.srv import AcquireControl, ReleaseControl

    path = tmp_path / "water.yaml"
    (tmp_path / "water.pgm").write_bytes(b"P5\n100 60\n255\n"+bytes([255])*6000)
    path.write_text("image: water.pgm\nresolution: 0.05\norigin: [0,0,0]\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    rclpy.init()
    config = Path(__file__).resolve().parents[1] / "config" / "area_patrol.yaml"
    node = PatrolNode(cli_args=["--ros-args", "--params-file", str(config)],
                      parameter_overrides=[Parameter("map", value=str(path)), Parameter("output_enabled", value=True)])
    peer = Node("patrol_simulated_bridge")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    state = ControlState(connected=True, state="READY", source="NANO", armed=True, result="OK",
                         connection_id="test", epoch=1, allow_fifth_thruster=False)
    commands, releases = [], []
    state_pub = peer.create_publisher(ControlState, "/f1/control_state", 5)
    peer.create_subscription(ActuatorCommand, "/f1/actuator_command", commands.append, qos_profile_sensor_data)
    def acquire(req, res):
        state.owner, state.state, state.motion_authorized = req.owner, "ACTIVE", True
        res.success, res.token, res.epoch = True, "patrol-token", 1
        return res
    def release(req, res):
        releases.append(req.token)
        state.owner, state.state, state.motion_authorized = "", "READY", False
        res.success = True
        return res
    peer.create_service(AcquireControl, "/f1/acquire_control", acquire)
    peer.create_service(ReleaseControl, "/f1/release_control", release)
    start = peer.create_client(Trigger, "/area_patrol/start")
    xy = (0., 0.)
    yaw = 0.
    def feedback():
        now = peer.get_clock().now()
        state.stamp = now.to_msg()
        state_pub.publish(state)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "map", "base_link"
        tf.header.stamp = now.to_msg()
        tf.transform.translation.x, tf.transform.translation.y = xy
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
        node.tf.set_transform(tf, "test")
        node._localization(String(data=json.dumps(dict(ready=True, state="LOCALIZATION_READY",
            map_id=node.map_id, trajectory_id=1, initial_pose_stamp_ns=1, stamp_ns=now.nanoseconds))))
    peer.create_timer(.03, feedback)
    def wait_for(condition):
        until = time.monotonic()+6.
        while not condition() and time.monotonic()<until:
            executor.spin_once(timeout_sec=.01)
        assert condition(), (node.phase, node.reason, node._blockers())
    try:
        wait_for(lambda: node.route is not None)
        first = node.route.legs[0]
        xy = first.start
        yaw = math.atan2(first.end[1]-xy[1], first.end[0]-xy[0])
        feedback()
        wait_for(lambda: start.service_is_ready() and not node._blockers())
        reply = start.call_async(Trigger.Request())
        wait_for(reply.done)
        assert reply.result().success
        wait_for(lambda: any(c.direction == ActuatorCommand.FORWARD and c.speed_percent == 15 for c in commands))
        if fault == "unreachable":
            xy = (first.start[0], -5.)
            wait_for(lambda: node.phase == "PAUSED")
            wait_for(lambda: bool(releases) and commands[-1].direction == ActuatorCommand.STOP)
            assert node.phase == "PAUSED" and node.pause_kind == "fault"
            assert "连通水域" in node.reason and not node.lease.token
            assert commands[-1].speed_percent == 0 and node.mission.finished_lanes == 0
            return
        heading = yaw
        yaw = heading - math.pi/2
        wait_for(lambda: any(c.direction == ActuatorCommand.LEFT and c.speed_percent == 30 for c in commands))
        yaw = heading + math.pi/2
        wait_for(lambda: any(c.direction == ActuatorCommand.RIGHT and c.speed_percent == 30 for c in commands))
        yaw = heading
        xy = first.end[0] - .30*math.cos(yaw), first.end[1] - .30*math.sin(yaw)
        wait_for(lambda: any(c.direction == ActuatorCommand.FORWARD and c.speed_percent == 10 for c in commands))
        assert state.owner.startswith("patrol:") and all(c.token=="patrol-token" and not c.brush_enabled for c in commands)
        for command in commands:
            assert not command.thrust_enabled and command.thrust_percent == command.brush_percent == 0.
            assert command.mode == {
                ActuatorCommand.FORWARD: ActuatorCommand.FRONT,
                ActuatorCommand.LEFT: ActuatorCommand.BOTH,
                ActuatorCommand.RIGHT: ActuatorCommand.BOTH,
                ActuatorCommand.STOP: ActuatorCommand.BOTH,
            }[command.direction]
        # Segment completion emits one STOP tick before the next segment command.
        xy = first.end
        commands.clear()
        wait_for(lambda: any(c.direction == ActuatorCommand.STOP for c in commands))
        wait_for(lambda: commands[-1].direction in (ActuatorCommand.LEFT, ActuatorCommand.RIGHT))
        stopped = commands[next(i for i,c in enumerate(commands) if c.direction == ActuatorCommand.STOP):-1]
        assert len(stopped) == 1 and not releases
        assert all(c.direction == ActuatorCommand.STOP and c.speed_percent == 0
                   and c.mode == ActuatorCommand.BOTH and c.token == "patrol-token" for c in stopped)
        assert commands[-1].sequence == stopped[0].sequence + 1
        assert commands[-1].mode == ActuatorCommand.BOTH and commands[-1].speed_percent == 30
        state.source = "RC"
        wait_for(lambda: bool(releases) and commands[-1].direction==ActuatorCommand.STOP and not commands[-1].thrust_enabled)
        assert commands[-1].mode == ActuatorCommand.BOTH and commands[-1].speed_percent == 0
        assert releases == ["patrol-token"] and node.pause_kind=="fault" and not node.lease.token
    finally:
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()


def test_outdoor_preset_patrol_readiness_and_unchanged_identity_gates(outdoor_map):
    from f1_area_patrol.mission import Settings
    rclpy.init()
    node = PatrolNode(parameter_overrides=[Parameter("map", value=str(outdoor_map))])

    def feedback(x=1., **overrides):
        now = node.get_clock().now()
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "map", "base_link"
        tf.header.stamp = now.to_msg()
        tf.transform.translation.x, tf.transform.translation.y = x, 1.
        tf.transform.rotation.w = 1.
        node.tf.set_transform(tf, "test")
        status = dict(ready=False, state="LOCALIZATION_PENDING", patrol_ready=True,
                      patrol_reason="", map_id=node.map_id, trajectory_id=7,
                      initial_pose_stamp_ns=5, stamp_ns=now.nanoseconds)
        status.update(overrides)
        node._localization(String(data=json.dumps(status)))
        node._tick()

    def action(name):
        return node._action(name, None, Trigger.Response())

    try:
        assert node.map_id == str(outdoor_map.with_suffix(""))
        assert node.cfg == Settings(4., .8, 1.5, 1.5, 25., 12.)
        node.future.result(timeout=3.)
        feedback()
        assert node.spacing == node.route.spacing == 4.
        assert node._spacing(SetLaneSpacing.Request(spacing_m=3.), SetLaneSpacing.Response()).success
        node.future.result(timeout=3.)
        feedback()
        assert node.route.spacing == 3. and node.cfg.lookahead_m == 1.5
        feedback(map_id=node.map_id+".water")
        assert not action("start").success
        feedback(stamp_ns=node.get_clock().now().nanoseconds-500_000_000)
        assert not action("start").success
        feedback()
        node.loc_received -= .51
        assert not action("start").success
        feedback(x=14.)  # known free, but across the unknown strip
        assert "连通水域" in action("start").message
        feedback()
        assert action("start").success
        feedback(ready=True, state="LOCALIZATION_READY", patrol_ready=False,
                 patrol_reason="巡游定位数据过期")
        assert node.pause_kind == "fault" and node.reason == "巡游定位数据过期"
        assert not action("resume").success and action("cancel").success
        for change in (dict(trajectory_id=8), dict(initial_pose_stamp_ns=6)):
            feedback()
            assert action("start").success
            feedback(**change)
            assert node.pause_kind == "fault" and node.reason == "定位轨迹发生变化"
            assert action("cancel").success
        feedback()
        assert action("start").success
        feedback(x=12.05)  # unknown cell
        assert node.phase == "PAUSED" and node.pause_kind == "fault"
        assert "连通水域" in node.reason
        assert not action("resume").success and action("cancel").success
    finally:
        node.destroy_node()
        rclpy.shutdown()
