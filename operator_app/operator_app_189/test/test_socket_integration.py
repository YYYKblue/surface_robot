"""Real localhost WebSocket hub to Qt transport/display, without ROS or hardware."""
import base64
import json
import time
import zlib

import pytest

pytest.importorskip("websocket")
pytest.importorskip("websockets")
hub_module = pytest.importorskip("h7_cleaning.operator_gateway.websocket_hub")

try:
    from PySide6.QtWidgets import QApplication
except ImportError:
    from PyQt5.QtWidgets import QApplication

from operator_app.operator_app_189.window import OperatorWindow


def pump_events(app):
    app.processEvents()
    # Give the Python socket and server threads time between GUI updates.
    time.sleep(.01)


def test_real_socket_compact_map_pose_tracks_and_burst_recovery():
    app = QApplication.instance() or QApplication([])
    hub = hub_module.WebSocketHub("127.0.0.1", 0, None)
    hub.start()
    port = hub.server.sockets[0].getsockname()[1]
    window = OperatorWindow(f"ws://127.0.0.1:{port}")
    window.show()
    client = None
    sequence = 0
    track = dict(frame_id="map", map_id="test-map", run_id="run",
                 segments=[[[0., 0.], [1., 1.]]], point_count=2, truncated=False)
    mapping = dict(frame_id="map", revision=1, width=1000, height=1000, resolution=.05,
                   origin=dict(x=-2., y=-3., yaw=.3), encoding="indexed8_zlib",
                   data_zlib_base64=base64.b64encode(zlib.compress(bytes([0, 1, 2, 1]) * 250000)).decode())

    def send_telemetry():
        nonlocal sequence
        sequence += 1
        hub.send(client, dict(type="telemetry", stream=dict(session="stream", sequence=sequence,
            generated_monotonic=time.monotonic()), state=dict(state="READY", allow_fifth_thruster=True),
            control_fresh=True, pose=dict(x=sequence / 100., y=1., yaw=.1),
            tasks=dict(l=dict(task_type="l", map_id="test-map", run_id="run", fresh=True, phase="STOPPED")),
            localization=dict(map_id="test-map", fresh=True, ready=True), active_client=client))

    try:
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            for event in hub.poll():
                if event[0] == "packet" and json.loads(event[2]).get("op") == "hello":
                    client = event[1]
                    hub.send(client, dict(type="hello", session_id="stream", client_id=client,
                        capabilities=["task_selection", "initial_pose", "start_conditions", "task_tracks", "diagnostic_history"]))
                    hub.send(client, dict(type="map", map=mapping))
                    hub.send(client, dict(type="tracks", session_id="stream", tasks=dict(l=track)))
            if client:
                send_telemetry()
            pump_events(app)
            if (window.canvas.map_image is not None and window.last_telemetry_at
                    and window.canvas.task_overlay.get("actual_track", {}).get("point_count") == 2
                    and window.worker.latency.snapshot()[1] is not None):
                break
        assert window.canvas.map_image is not None, window.log_view.toPlainText()
        # Host scheduling (especially Qt offscreen on Windows) is part of the
        # measured RTT. Color boundaries are checked with an injected clock.
        assert window.worker.latency.snapshot()[1] is not None
        window.network_latency.refresh()
        assert "ms" in window.network_latency.text()
        assert window.canvas.map_image.width() == 1000
        assert window.canvas.map_image.pixelIndex(0, 999) == 0
        assert window.canvas.telemetry["map"]["origin"] == mapping["origin"]
        assert window.canvas.task_overlay["actual_track"]["point_count"] == 2
        assert "data_zlib_base64" not in window.canvas.telemetry["map"]
        assert not window.manual_locked
        for _ in range(500):
            send_telemetry()
        target = sequence
        deadline = time.monotonic() + 3
        while window._telemetry_sequence != target and time.monotonic() < deadline:
            pump_events(app)
        assert window._telemetry_sequence == target
        assert window.canvas.telemetry["pose"]["x"] == target / 100.
        assert hub.stats(include_clients=False)["pending_latest"] <= 3
        assert len(window.worker.incoming_latest) <= 3
    finally:
        window.close()
        hub.close()
        app.processEvents()


@pytest.mark.parametrize("model", ["under_black", "under_blue", "under_dvl"])
def test_h7_window_negotiates_both_devices_and_sends_session_bound_inputs(model):
    from h7_cleaning.operator_gateway.endpoint import Endpoint

    app = QApplication.instance() or QApplication([])
    seen = [[], []]
    endpoints = [Endpoint("127.0.0.1", 0, name, seen[i].append)
                 for i, name in enumerate(("surface", "underwater"))]
    endpoints[0].capabilities.append("h7_navigation")
    for endpoint in endpoints:
        endpoint.hub.start()
    urls = [f"ws://127.0.0.1:{endpoint.hub.server.sockets[0].getsockname()[1]}" for endpoint in endpoints]
    window = OperatorWindow(urls[0], under_url=urls[1])
    window.show()
    window.setFocus()

    def wait(predicate):
        deadline = time.monotonic()+4
        while time.monotonic() < deadline:
            for i, endpoint in enumerate(endpoints):
                endpoint.poll(dict(state='READY', connected=True, source='NANO', armed=True, result='OK',
                    available=True, control_fresh=True, report_age_sec=0., ctrl_age_sec=0., ack_age_sec=0.,
                    model=model if i else 'surface', dvl_service={'id': 0, 'pending': False} if model == 'under_dvl' and i else {},
                    epoch=1, connection_id=f'board-{i}', firmware_protocol_version=0x42))
            pump_events(app)
            if predicate():
                return
        raise AssertionError(window.log_view.toPlainText())

    try:
        wait(lambda: window.last_telemetry_at and not window.manual_locked and not window.under_panel.locked)
        panel = window.under_panel
        assert panel.model_selector.currentData() == model
        assert panel.dvl_box.isVisible() == (model == "under_dvl")
        assert window.tabs.widget(1) is window.h7_task_page
        visible_tabs = [window.tabs.tabText(i) for i in range(window.tabs.count()) if window.tabs.isTabVisible(i)]
        assert visible_tabs == ["手动控制", "自动任务", "建图与选图", "诊断日志"]
        window._set_direction('FORWARD')
        window.under_panel.button_press('LEFT')
        wait(lambda: any(p.get('direction') == 'FORWARD' for p in seen[0])
             and any(p.get('direction') == 'LEFT' for p in seen[1]))
        assert all(p['session'] == f'board-{i}' for i in range(2) for p in seen[i])
        other = 'under_black' if model == 'under_dvl' else 'under_dvl'
        panel.model_selector.setCurrentIndex(panel.model_selector.findData(other))
        assert panel.locked and panel.direction == "STOP"
        assert not panel.buttons["FORWARD"].isEnabled() and not panel.dvl_box.isEnabled()
        wait(lambda: any(p['op'] == 'manual_stop' for p in seen[1]))
        panel.model_selector.setCurrentIndex(panel.model_selector.findData(model))
        wait(lambda: not panel.locked)
        assert panel.direction == "STOP"
        if model == "under_dvl":
            from operator_app.operator_app_189.underwater import QPushButton
            actions = panel.dvl_box.findChildren(QPushButton)
            for button, action in zip(actions, ("start", "stop", "calibrate", "reset_origin")):
                button.click()
                wait(lambda: any(p.get("op") == "dvl" and p["action"] == action and p["previous_id"] == 0
                                 and p["session"] == "board-1" for p in seen[1]))
            assert len(actions) == 4
        window._stop_all_manual('test')
        wait(lambda: all(any(p['op'] == 'manual_stop' for p in packets) for packets in seen))
    finally:
        window.close()
        for endpoint in endpoints:
            endpoint.hub.close()
        app.processEvents()
