"""Decode G11 RTSP/TCP outside Qt's control thread. Store only the latest frame."""
import threading

try:
    from PySide6.QtCore import QThread
    from PySide6.QtGui import QImage
except ImportError:
    from PyQt5.QtCore import QThread
    from PyQt5.QtGui import QImage


class CameraStream(QThread):
    def __init__(self, url, parent=None):
        super().__init__(parent)
        self.url = url
        self.error = ""
        self._lock = threading.Lock()
        self._frame = None

    def take_frame(self):
        with self._lock:
            image, self._frame = self._frame, None
        return image

    def run(self):
        try:
            import av
        except (ImportError, OSError):
            self.error = "缺少或无法加载视频解码库。请在运行 UI 的 Python 环境中安装 requirements.txt。"
            return
        try:
            with av.open(self.url, options={"rtsp_transport": "tcp"}, timeout=(8., 5.)) as source:
                if not source.streams.video:
                    raise ValueError("RTSP 服务未提供视频轨道")
                for packet in source.demux(source.streams.video[0]):
                    if self.isInterruptionRequested():
                        return
                    for frame in packet.decode():
                        rgb = frame.reformat(format="rgb24")
                        plane = rgb.planes[0]
                        # Frame buffers belong to FFmpeg. Qt must own the pixels across threads.
                        image = QImage(memoryview(plane), rgb.width, rgb.height, plane.line_size,
                                       QImage.Format_RGB888).copy()
                        with self._lock:
                            self._frame = image
                self.error = "摄像头已结束视频流。"
        except Exception as error:
            self.error = f"视频连接失败：{error}"
