"""Exercise the real camera panels against explicitly configured RTSP sources."""
import os
import time

import pytest


@pytest.mark.parametrize("source", ["g11", "usb"])
def test_camera_first_frame_reconnect_and_close(source):
    env = "H7_TEST_CAMERA_URL" if source == "g11" else "H7_TEST_USB_CONTROL_URL"
    url = os.getenv(env)
    if not url:
        pytest.skip(f"set {env} to run the live video test")

    from operator_app.operator_app_189.window import QApplication, OperatorWindow

    app = QApplication.instance() or QApplication([])
    window = OperatorWindow(url if source == "usb" else "ws://127.0.0.1:8765", mock=True)
    panel = window.usb_camera if source == "usb" else window.camera
    window.show()
    if source == "g11":
        panel.address.setText(url)

    def wait(condition, timeout=25):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            app.processEvents()
            if condition():
                return
            time.sleep(.015)
        pytest.fail(panel.status.text())

    try:
        for attempt in range(2):
            panel.button.click()
            wait(lambda: panel.status.text().startswith("正在播放"))
            assert panel.video.isVisible()
            assert not panel.video.pixmap().isNull()
            assert panel.frame_size.width() > 0 and panel.frame_size.height() > 0
            if attempt == 0:
                panel.button.click()
                wait(lambda: panel.stream is None)
        window.close()
        wait(lambda: panel.stream is None and not window.isVisible())
    finally:
        window.close()
        wait(lambda: panel.stream is None)
