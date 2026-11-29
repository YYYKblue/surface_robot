"""Qt -> loopback WebSocket -> ROS tasks with recorded map and simulated boat feedback."""
import json
import math
import os
from pathlib import Path
import time

import pytest

pytestmark = pytest.mark.skipif(os.environ.get("USV_TEST_ROS") != "1" or
    os.environ.get("ROS_LOCALHOST_ONLY") != "1", reason="requires isolated ROS integration environment")


def test_h7_task_controls_and_map_layers(tmp_path, monkeypatch):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from h7_pool_cleaning.msg import ActuatorCommand
    from h7_pool_cleaning.srv import AcquireControl, ReleaseControl
    from h7_cleaning.operator_gateway.endpoint import Endpoint
    from h7_cleaning.operator_gateway.gateway import Gateway
    from h7_cleaning.operator_gateway.navigation import Navigation
    from operator_app.operator_app_189.window import QApplication, OperatorWindow

    workspace = Path(os.environ.get("H7_WORKSPACE", Path(__file__).resolve().parents[3]))
    name = "map_20261108_150629_257455"
    if not (workspace / "map" / name).is_dir():
        pytest.skip("recorded H7 map unavailable")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    (tmp_path / "src/H7_pool_cleaning/path_planning").mkdir(parents=True)
    rclpy.init()
    node = rclpy.create_node("ws_task_fixture")
    gateway = Gateway(tmp_path, workspace / "map", node)
    # The fixture publishes calibrated odometry in place of the physical MID360.
    monkeypatch.setattr(gateway, "launch_fastlio", lambda kind, _: gateway.processes.launch(kind, ["sleep", "120"]))
    pose = Odometry()
    pose.header.frame_id, pose.child_frame_id = "map", "base_link"
    pose.pose.pose.orientation.w = 1.
    odom = node.create_publisher(Odometry, "/lidar_localization", 1)
    underwater = node.create_publisher(String, "/under/follow/status", 5)
    under_ready = False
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
                if under_ready:
                    underwater.publish(String(data=json.dumps(dict(version=1, session="fixture", at=now,
                        ready=True, neutral_ready=True, imu_valid=True, surface_fresh=True, feedback_fresh=True))))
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

    def select_mode(mode):
        button = window.h7_mode_buttons[mode]
        wait(lambda: button.isVisible() and button.isEnabled())
        button.click()
        assert button.isChecked()

    def plan():
        return (window.canvas.task_overlay.get("patrol_plan") or {}).get("points", [])

    try:
        wait(lambda: window.saved_maps.findText(name) >= 0)
        window.saved_maps.setCurrentIndex(window.saved_maps.findText(name))
        wait(window.mapping_buttons["load"].isEnabled)
        window.mapping_buttons["load"].click()
        window.tabs.setCurrentIndex(1)
        wait(lambda: window.canvas.map_image is not None and window.telemetry.get("h7_localized"))
        modes = [window.h7_mode_buttons[key] for key in ("edge", "follow", "bow")]
        assert all(button.isVisible() for button in modes)
        assert all(a.x() == b.x() and a.width() == b.width() and a.y() + a.height() <= b.y()
                   for a, b in zip(modes, modes[1:]))
        assert modes[0].isChecked()
        select_mode("bow")
        assert not window.h7_actions["bow_start"].isEnabled()
        click("preview")
        wait(lambda: plan() and window.h7_actions["bow_start"].isEnabled())
        bow_plan = plan()
        assert bow_plan == gateway.state.get("bow_plan")["points"]
        assert len(bow_plan) > 2 and not acquired and not commands
        window.canvas.grab()
        assert len(window.canvas._plan_line) == len(bow_plan)
        assert not gateway.processes.running("controller")
        (ax, ay), (bx, by) = bow_plan[:2]
        angle = math.atan2(by-ay, bx-ax)
        pose.pose.pose.position.x, pose.pose.pose.position.y = ax, ay
        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
        wait(lambda: abs(gateway.state.get("pose")["pose"][0]-ax) < .01)
        click("bow_start")
        wait(lambda: any(c.direction for c in commands) and window.telemetry.get("h7_active") == "bow")
        assert modes[2].isChecked() and all(not button.isEnabled() for button in modes)
        pose.pose.pose.position.x += .08*math.cos(angle)
        pose.pose.pose.position.y += .08*math.sin(angle)
        wait(lambda: (window.canvas.task_overlay.get("actual_track") or {}).get("point_count", 0) >= 1)
        assert window.canvas._track_layers()
        click("cancel")
        wait(lambda: released and window.telemetry.get("h7_bow", {}).get("phase") == "cancelled"
             and not window.telemetry["task_busy"])
        assert acquired[0].startswith("bow:") and released == ["fixture-token"]
        select_mode("edge")
        assert not plan() and not window.canvas._track_layers()
        click("preview")
        wait(lambda: plan() and not window.telemetry["task_busy"], seconds=50)
        edge_plan = plan()
        assert edge_plan == gateway.state.get("planned")["points"] and edge_plan != bow_plan
        window.canvas.grab()
        assert len(window.canvas._plan_line) == len(edge_plan)
        assert len(acquired) == 1
        assert window.telemetry["h7_follow"]["execution"] == "single_action_v1"
        select_mode("follow")
        assert plan() == edge_plan
        click("follow")
        wait(lambda: gateway.state.get("service_result").get("command") == "paired_start")
        assert not gateway.state.get("service_result")["success"]  # no underwater board in this fixture
        assert len(acquired) == 1
        under_ready = True
        wait(lambda: window.telemetry["h7_follow"].get("under_ready"))
        click("follow")
        wait(lambda: window.telemetry["h7_follow"]["follow_requested"] and
             gateway.state.get("service_result").get("success"))
        click("end_follow")
        wait(lambda: window.telemetry["h7_task"]["phase"] == "CANCELLED" and not window.telemetry["task_busy"])
        select_mode("edge")
        click("start")
        wait(lambda: gateway.state.get("service_result").get("command") == "start")
        click("pause")
        wait(lambda: window.telemetry["h7_task"]["phase"] == "PAUSED")

        window.close()
        window = OperatorWindow(url)
        window.show()
        window.tabs.setCurrentIndex(1)
        wait(lambda: plan() == edge_plan)
        select_mode("bow")
        assert plan() == bow_plan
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
