"""Robot selection and startup for the Qt operator app."""
import argparse
import sys
from ipaddress import ip_address
from pathlib import Path

try:
    from PySide6.QtCore import QProcess
    from PySide6.QtWidgets import QApplication, QDialog, QLabel, QLineEdit, QPushButton, QStackedWidget, QVBoxLayout, QWidget
except ImportError:
    from PyQt5.QtCore import QProcess
    from PyQt5.QtWidgets import QApplication, QDialog, QLabel, QLineEdit, QPushButton, QStackedWidget, QVBoxLayout, QWidget

APP_DIR = Path(__file__).resolve().parent
DEFAULT_NANO_IPS = {"机器人A": "192.168.1.188", "机器人B": "192.168.1.189"}
ENTRY_POINTS = {"机器人A": APP_DIR / "robot_a_main.py", "机器人B": APP_DIR / "operator_app_189" / "main.py"}


class RobotSelectionDialog(QDialog):
    def __init__(self, *, surface_url=None, under_url=None, surface_only=False, mock=False):
        super().__init__()
        self.a_surface_url = surface_url
        self.a_under_url = under_url
        self.surface_only = surface_only
        self.mock = mock
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.ForwardedChannels)
        self.process.finished.connect(self.control_exited)
        self.process.errorOccurred.connect(self.process_error)
        self.setWindowTitle("选择机器人")
        self.setMinimumWidth(360)
        layout = QVBoxLayout(self)
        self.pages = QStackedWidget()
        layout.addWidget(self.pages)

        selection = QWidget()
        options = QVBoxLayout(selection)
        robot_a = QPushButton("机器人A · 水面 F103 / 水下 H7")
        robot_b = QPushButton("机器人B · 水面 H7 / 水下 H7")
        options.addWidget(robot_a)
        options.addWidget(robot_b)
        self.launch_error = QLabel()
        self.launch_error.setWordWrap(True)
        options.addWidget(self.launch_error)
        self.launch_error.hide()
        self.pages.addWidget(selection)

        self.address_page = QWidget()
        form = QVBoxLayout(self.address_page)
        form.addWidget(QLabel("Nano IP 地址"))
        self.address = QLineEdit()
        self.address.setPlaceholderText("输入 Nano IP 地址")
        form.addWidget(self.address)
        self.error_label = QLabel()
        self.error_label.hide()
        form.addWidget(self.error_label)
        self.enter = QPushButton("进入")
        form.addWidget(self.enter)
        cancel = QPushButton("返回选择")
        form.addWidget(cancel)
        self.pages.addWidget(self.address_page)

        robot_a.clicked.connect(lambda: self.select_robot("机器人A"))
        robot_b.clicked.connect(lambda: self.select_robot("机器人B"))
        self.enter.clicked.connect(self.submit_address)
        self.address.textChanged.connect(lambda: self.error_label.hide())
        cancel.clicked.connect(self.show_selection)

    def show_selection(self):
        self.setWindowTitle("选择机器人")
        self.pages.setCurrentIndex(0)
        self.enter.setDefault(False)
        self.show()

    def select_robot(self, robot):
        self.robot = robot
        self.launch_error.hide()
        if robot == "机器人A" and self.a_surface_url:
            self.launch(self.a_surface_url)
            return
        self.setWindowTitle(robot)
        self.address.setText(DEFAULT_NANO_IPS[robot])
        self.error_label.hide()
        self.pages.setCurrentWidget(self.address_page)
        self.address.setFocus()
        self.address.selectAll()
        self.enter.setDefault(True)

    def submit_address(self):
        raw = self.address.text().strip()
        try:
            address = ip_address(raw)
            if "%" in raw:
                raise ValueError
        except ValueError:
            self.error_label.setText("请输入有效的 IP 地址，无需填写协议或端口。")
            self.error_label.show()
            self.address.setFocus()
            return
        host = f"[{address}]" if address.version == 6 else str(address)
        self.launch(f"ws://{host}:8765")

    def launch(self, url):
        if self.process.state() != QProcess.NotRunning:
            return
        entry = ENTRY_POINTS[self.robot]
        args = [str(entry), "--url", url]
        if self.robot == "机器人A" and self.a_under_url:
            args.extend(["--under-url", self.a_under_url])
        if self.surface_only:
            args.append("--surface-only")
        if self.mock:
            args.append("--mock")
        self.process.setWorkingDirectory(str(entry.parent))
        self.hide()
        self.process.start(sys.executable, args)

    def process_error(self, error):
        if error == QProcess.FailedToStart:
            self.show_launch_error(self.process.errorString())

    def control_exited(self, code, status):
        if code or status == QProcess.CrashExit:
            self.show_launch_error(f"进程异常退出（退出码 {code}），请查看命令行输出。")
        else:
            self.show_selection()

    def show_launch_error(self, reason):
        self.launch_error.setText(f"{self.robot} 控制台启动或运行失败：{reason}")
        self.launch_error.show()
        self.show_selection()


def main():
    parser = argparse.ArgumentParser(description="选择机器人后输入 Nano IP 地址")
    parser.add_argument("--url", help="机器人A的预设水面连接地址（可选）")
    parser.add_argument("--under-url", help="机器人A的预设水下连接地址（默认同主机 8766）")
    parser.add_argument("--surface-only", action="store_true", help="hide underwater controls")
    parser.add_argument("--mock", action="store_true")
    args = parser.parse_args()
    app = QApplication(sys.argv)
    app.setQuitOnLastWindowClosed(False)
    selector = RobotSelectionDialog(surface_url=args.url, under_url=args.under_url,
                                   surface_only=args.surface_only, mock=args.mock)
    selector.finished.connect(app.quit)
    selector.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
