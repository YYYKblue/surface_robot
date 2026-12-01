"""Camera video panel; RTSP playback runs independently of the robot controls."""
import time

try:
    from PySide6.QtCore import Qt, QTimer, Signal
    from PySide6.QtGui import QPixmap
    from PySide6.QtWidgets import QFrame, QLabel, QLineEdit, QPushButton, QSizePolicy, QVBoxLayout
except ImportError:
    from PyQt5.QtCore import Qt, QTimer, pyqtSignal as Signal
    from PyQt5.QtGui import QPixmap
    from PyQt5.QtWidgets import QFrame, QLabel, QLineEdit, QPushButton, QSizePolicy, QVBoxLayout

try:
    from .camera_address import DEFAULT_URL, normalize_address
    from .camera_stream import CameraStream
except ImportError:
    from camera_address import DEFAULT_URL, normalize_address
    from camera_stream import CameraStream


class CameraPanel(QFrame):
    stopped = Signal()

    def __init__(self, title="前向摄像头", address=DEFAULT_URL):
        super().__init__()
        self.setObjectName("card")
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(title))
        self.video = QLabel()
        self.video.setAlignment(Qt.AlignCenter)
        self.video.setMinimumHeight(125)
        self.video.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Expanding)
        self.video.setStyleSheet("background: black")
        layout.addWidget(self.video)
        self.video.hide()
        self.address = QLineEdit(address)
        layout.addWidget(self.address)
        self.status = QLabel()
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.button = QPushButton("连接视频")
        self.button.clicked.connect(self.toggle)
        layout.addWidget(self.button)
        self.stream = None
        self.last_frame_at = 0.
        self.frame_size = None
        self.stop_reason = ""
        self.frame_timer = QTimer(self)
        self.frame_timer.setInterval(33)
        self.frame_timer.timeout.connect(self._draw_frame)

    def toggle(self):
        if self.stream is not None:
            self.stop()
            return
        try:
            url = normalize_address(self.address.text())
        except ValueError as error:
            self.status.setText(str(error))
            return
        self.address.setText(url)
        self.address.setEnabled(False)
        self.video.show()
        self.frame_size = None
        self.stop_reason = ""
        self.last_frame_at = time.monotonic()
        self.stream = CameraStream(url, self)
        self.stream.finished.connect(self._finished)
        self.button.setText("断开视频")
        self.status.setText("正在等待摄像头首帧…")
        self.frame_timer.start()
        self.stream.start()

    def _draw_frame(self):
        frame = self.stream.take_frame()
        if frame is not None:
            self.video.setPixmap(QPixmap.fromImage(frame).scaled(
                self.video.size(), Qt.KeepAspectRatio, Qt.FastTransformation))
            self.last_frame_at = time.monotonic()
            if self.frame_size != frame.size():
                self.frame_size = frame.size()
                self.status.setText(f"正在播放 · {frame.width()} × {frame.height()} · TCP")
        elif time.monotonic() - self.last_frame_at > (8 if self.frame_size else 20):
            self.stop_reason = "没有收到新画面，请检查摄像头后重新连接。"
            self.stop()

    def stop(self):
        if self.stream is not None:
            self.frame_timer.stop()
            self.status.setText(self.stop_reason or "正在断开视频…")
            self.button.setEnabled(False)
            self.stream.requestInterruption()

    def _finished(self):
        stream = self.stream
        self.stream = None
        self.frame_timer.stop()
        error = self.stop_reason or (stream.error if self.button.isEnabled() else "")
        stream.deleteLater()
        self.video.clear()
        self.video.hide()
        self.status.setText(error or "已断开")
        self.address.setEnabled(True)
        self.button.setText("连接视频")
        self.button.setEnabled(True)
        self.stopped.emit()
