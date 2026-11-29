"""Robot selection and startup for the Qt operator app."""
import argparse
import sys
from ipaddress import ip_address

try:
    from PySide6.QtWidgets import QApplication, QDialog, QLabel, QLineEdit, QPushButton, QStackedWidget, QVBoxLayout, QWidget
except ImportError:
    from PyQt5.QtWidgets import QApplication, QDialog, QLabel, QLineEdit, QPushButton, QStackedWidget, QVBoxLayout, QWidget

try:
    from .window import OperatorWindow
    from .underwater import underwater_url
except ImportError:
    from window import OperatorWindow
    from underwater import underwater_url


class RobotSelectionDialog(QDialog):
    def __init__(self, *, surface_url=None, mock=False):
        super().__init__()
        self.surface_url = surface_url
        self.mock = mock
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
        self.pages.addWidget(selection)

        self.address_page = QWidget()
        form = QVBoxLayout(self.address_page)
        form.addWidget(QLabel("Nano IP 地址"))
        self.address = QLineEdit()
        self.address.setPlaceholderText("例如 192.168.1.188")
        form.addWidget(self.address)
        self.error_label = QLabel()
        self.error_label.hide()
        form.addWidget(self.error_label)
        self.enter = QPushButton("进入")
        form.addWidget(self.enter)
        cancel = QPushButton("返回选择")
        form.addWidget(cancel)
        self.pages.addWidget(self.address_page)

        self.pending = QWidget()
        info = QVBoxLayout(self.pending)
        info.addWidget(QLabel("水面 H7 / 水下 H7 控制界面待接入"))
        self.pending_address = QLabel()
        info.addWidget(self.pending_address)
        back = QPushButton("返回选择")
        info.addWidget(back)
        self.pages.addWidget(self.pending)

        robot_a.clicked.connect(lambda: self.select_robot("机器人A"))
        robot_b.clicked.connect(lambda: self.select_robot("机器人B"))
        self.enter.clicked.connect(self.submit_address)
        self.address.textChanged.connect(lambda: self.error_label.hide())
        cancel.clicked.connect(self.show_selection)
        back.clicked.connect(self.show_selection)

    def show_selection(self):
        self.setWindowTitle("选择机器人")
        self.pages.setCurrentIndex(0)
        self.enter.setDefault(False)

    def select_robot(self, robot):
        self.robot = robot
        if robot == "机器人A" and self.surface_url:
            self.accept()
            return
        self.setWindowTitle(robot)
        self.address.setText("127.0.0.1" if self.mock else "")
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
        if self.robot == "机器人B":
            self.pending_address.setText(f"Nano IP · {address}")
            self.pages.setCurrentWidget(self.pending)
            self.enter.setDefault(False)
            return
        host = f"[{address}]" if address.version == 6 else str(address)
        self.surface_url = f"ws://{host}:8765"
        self.accept()


def main():
    parser = argparse.ArgumentParser(description="选择机器人后输入 Nano IP 地址")
    parser.add_argument("--url", help="机器人A的预设水面连接地址（可选）")
    parser.add_argument("--under-url", help="water H7 service; defaults to the same host on port 8766")
    parser.add_argument("--surface-only", action="store_true", help="hide underwater controls")
    parser.add_argument("--mock", action="store_true")
    args = parser.parse_args()
    app = QApplication(sys.argv)
    selector = RobotSelectionDialog(surface_url=args.url, mock=args.mock)
    if selector.exec() != QDialog.Accepted:
        return
    try:
        under_url = None if args.surface_only else (args.under_url or underwater_url(selector.surface_url))
    except ValueError as error:
        parser.error(str(error))
    window = OperatorWindow(selector.surface_url, mock=args.mock, under_url=under_url)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
