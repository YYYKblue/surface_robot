"""Exercise the real camera panels against explicitly configured RTSP sources."""
import os
import time

import pytest


def test_usb_camera_view_has_no_side_padding(monkeypatch):
    try:
        from PySide6.QtCore import QSize
        from PySide6.QtGui import QImage
        from PySide6.QtWidgets import QApplication
    except ImportError:
        from PyQt5.QtCore import QSize
        from PyQt5.QtGui import QImage
        from PyQt5.QtWidgets import QApplication

    from operator_app.operator_app_189.camera import CameraPanel
    from operator_app.operator_app_189.camera_stream import CameraStream

    monkeypatch.setattr(CameraStream, "start", lambda self: None)

    app = QApplication.instance() or QApplication([])
    panel = CameraPanel("Nano USB 摄像头", "rtsp://127.0.0.1:8554/usb", video_only=True)
    panel.resize(400, 400)
    panel.show()
    app.processEvents()

    panel.toggle()
    image = QImage(640, 480, QImage.Format_RGB32)
    image.fill(0xFF287C6D)
    panel.stream.take_frame = lambda: image
    panel._draw_frame()
    app.processEvents()

    try:
        assert panel.video.size() == QSize(400, 300)
        assert panel.video.pixmap().size() == panel.video.size()
        assert panel.video.isVisible()
        assert panel.address.isHidden()
        assert panel.status.isHidden()
        assert panel.button.isHidden()
    finally:
        panel.frame_timer.stop()
        panel.stream.requestInterruption()
        panel.stream.deleteLater()
        panel.stream = None
        panel.close()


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
            if source == "usb":
                assert panel.video.pixmap().size() == panel.video.size()
                assert panel.address.isHidden()
                assert panel.status.isHidden()
                assert panel.button.isHidden()
            if attempt == 0:
                panel.button.click()
                wait(lambda: panel.stream is None)
        window.close()
        wait(lambda: panel.stream is None and not window.isVisible())
    finally:
        window.close()
        wait(lambda: panel.stream is None)
