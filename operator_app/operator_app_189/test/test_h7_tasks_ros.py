"""Qt -> loopback WebSocket -> ROS tasks with a synthetic pool map and simulated boat feedback."""
import json
import math
import os
import time

import pytest

pytestmark = pytest.mark.skipif(os.environ.get("USV_TEST_ROS") != "1" or
    os.environ.get("ROS_LOCALHOST_ONLY") != "1", reason="requires isolated ROS integration environment")


@pytest.mark.parametrize("paired", [False, True])
def test_h7_task_controls_and_map_layers(tmp_path, monkeypatch, paired):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from interfaces.msg import ActuatorCommand
    from interfaces.srv import AcquireControl, ReleaseControl
    from h7_robot_bringup.operator_gateway.endpoint import Endpoint
    from h7_robot_bringup.operator_gateway.gateway import Gateway
    from h7_robot_bringup.operator_gateway.navigation import Navigation
    from operator_app.operator_app_189.window import QApplication, OperatorWindow

    from PIL import Image, ImageDraw
    name = "test_pool"
    directory = tmp_path / "map" / name
    directory.mkdir(parents=True)
    grid = Image.new("L", (200, 140))
    ImageDraw.Draw(grid).rectangle((4, 4, 195, 135), fill=255)
    grid.save(directory / "map.pgm")
    (directory / "map.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0,0,0]\n")
    points = ("FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 3\nDATA ascii\n"
              "1 1 0\n2 1 0\n3 1 0\n")
    for file in ("globalmap.pcd", "trajectory.pcd"):
        (directory / file).write_text(points)
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    rclpy.init()
    node = rclpy.create_node("ws_task_fixture")
    gateway = Gateway(tmp_path, tmp_path / "map", node)
    # The fixture publishes calibrated odometry in place of the physical MID360.
    monkeypatch.setattr(gateway, "launch_fastlio", lambda kind, _: gateway.processes.launch(kind, ["sleep", "120"]))
    pose = Odometry()
    pose.header.frame_id, pose.child_frame_id = "map", "base_link"
    pose.pose.pose.orientation.w = 1.
    odom = node.create_publisher(Odometry, "/lidar_localization", 1)
    under = node.create_publisher(String, "/under/follow/status", 1)
    under_commands = []
    node.create_subscription(String, "/under/follow/command", lambda m: under_commands.append(json.loads(m.data)), 10)
    acquired, released, commands = [], [], []
    def acquire(req, res):
        acquired.append(req.owner)
        res.token, res.success, res.epoch = "fixture-token", True, 1
        return res
    def release(req, res):
        released.append(req.token)
        res.success = True
        return res
    node.create_service(AcquireControl, "/pool_cleaning/hardware/acquire_control", acquire)
    node.create_service(ReleaseControl, "/pool_cleaning/hardware/release_control", release)
    node.create_subscription(ActuatorCommand, "/pool_cleaning/hardware/actuator_command",
                             commands.append, qos_profile_sensor_data)
    endpoint = Endpoint("127.0.0.1", 0, "surface", lambda packet: None, Navigation(gateway))
    app = QApplication.instance() or QApplication([])
    endpoint.hub.start()
    url = f"ws://127.0.0.1:{endpoint.hub.server.sockets[0].getsockname()[1]}"
    window = OperatorWindow(url)
    window.show()
    last_tick = 0.
    def wait(predicate, seconds=12):
        nonlocal last_tick
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now - last_tick > .05:
                last_tick = now
                for kind in ("lidar", "imu"):
                    gateway.sensors.observe(kind, now, now)
                pose.header.stamp = node.get_clock().now().to_msg()
                odom.publish(pose)
                if paired:
                    status = dict(coverage_follow_v1=True, ready=True, feedback_fresh=True, imu_valid=True,
                                  yaw_deg=12., session="under-test", next_command_id=1, at=now)
                    if under_commands:
                        first = under_commands[0]
                        status.update(ready=False, phase="FORWARD", owner=first["owner"], command_id=1,
                                      command_session="under-test", elapsed_ms=0)
                    under.publish(String(data=json.dumps(status)))
                gateway.tick()
            rclpy.spin_once(node, timeout_sec=.003)
            endpoint.poll(dict(state="READY", connection_id="fixture", control_fresh=True, available=True))
            app.processEvents()
            if predicate():
                return
        pytest.fail(f"{window.h7_status.text()} / {window.status_bar.text()} / {list(gateway.state.logs)[-6:]}")

    def click(action):
        button = window.h7_actions[action]
        wait(lambda: button.isVisible() and button.isEnabled())
        button.click()

    def plan():
        return (window.canvas.task_overlay.get("patrol_plan") or {}).get("points", [])

    try:
        wait(lambda: window.saved_maps.findText(name) >= 0)
        window.saved_maps.setCurrentIndex(window.saved_maps.findText(name))
        wait(window.mapping_buttons["load"].isEnabled)
        window.mapping_buttons["load"].click()
        window.tabs.setCurrentIndex(1)
        wait(lambda: window.canvas.map_image is not None and window.telemetry.get("h7_localized"))
        assert set(window.h7_actions) == {"preview", "bow_start", "start_paired", "cancel"}
        assert not window.h7_actions["bow_start"].isEnabled()
        click("preview")
        wait(lambda: plan() and window.h7_actions["bow_start"].isEnabled())
        bow_plan = plan()
        assert bow_plan == gateway.state.get("bow_plan")["points"]
        assert len(bow_plan) > 2 and not acquired and not commands
        window.canvas.grab()
        assert len(window.canvas._plan_line) == len(bow_plan)
        (ax, ay), (bx, by) = bow_plan[:2]
        angle = math.atan2(by-ay, bx-ax)
        pose.pose.pose.position.x, pose.pose.pose.position.y = ax, ay
        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
        wait(lambda: abs(gateway.state.get("pose")["pose"][0]-ax) < .01)
        click("start_paired" if paired else "bow_start")
        wait(lambda: any(c.direction for c in commands) and window.telemetry.get("h7_active") == "bow")
        assert not window.h7_actions["preview"].isEnabled()
        pose.pose.pose.position.x += .12*math.cos(angle)
        pose.pose.pose.position.y += .12*math.sin(angle)
        wait(lambda: (window.canvas.task_overlay.get("actual_track") or {}).get("point_count", 0) >= 1)
        assert window.canvas._track_layers()
        if paired:
            wait(lambda: bool(under_commands))
            action = under_commands[0]["command"]
            assert action["op"] == "execute" and action["forward_ms"] == 1000 and action["forward_speed_percent"] == 20
        click("cancel")
        wait(lambda: released and window.telemetry.get("h7_bow", {}).get("phase") == "cancelled"
             and not window.telemetry["task_busy"])
        assert acquired[0].startswith("bow:") and released == ["fixture-token"]
        if paired:
            wait(lambda: any(p["command"]["op"] == "stop" for p in under_commands))
        else:
            assert not under_commands
        window.close()
        window = OperatorWindow(url)
        window.show()
        window.tabs.setCurrentIndex(1)
        wait(lambda: plan() == bow_plan)
        wait(window.mapping_buttons["unload"].isEnabled)
        window.mapping_buttons["unload"].click()
        wait(lambda: not gateway.active_map and window.canvas.map_image is None and not plan())
    finally:
        window.close()
        endpoint.hub.close()
        gateway.close()
        node.destroy_node()
        rclpy.try_shutdown()
        app.processEvents()
