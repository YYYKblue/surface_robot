"""Windows operator console."""
import argparse
import sys
from urllib.parse import urlsplit

try:
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication, QInputDialog
except ImportError:
    from PyQt5.QtCore import QSettings
    from PyQt5.QtWidgets import QApplication, QInputDialog

try:
    from .window import OperatorWindow
    from .underwater import underwater_url
except ImportError:
    from window import OperatorWindow
    from underwater import underwater_url


def websocket_url(value):
    parts = urlsplit(value.strip())
    if parts.scheme not in ('ws', 'wss') or not parts.hostname or parts.fragment or parts.port == 0:
        raise ValueError('请输入完整的 ws:// 或 wss:// 地址')
    return parts.geturl()


def main():
    parser = argparse.ArgumentParser(description="H7 Windows operator console")
    parser.add_argument("--url", help="surface WebSocket URL")
    parser.add_argument("--under-url", help="underwater WebSocket URL (default: same host, port 8766)")
    parser.add_argument("--surface-only", action="store_true", help="hide underwater controls")
    parser.add_argument("--mock", action="store_true", help="run the operator UI with simulated data")
    args = parser.parse_args()
    app = QApplication(sys.argv)
    settings = QSettings("H7", "Operator")
    url = args.url
    if not url and not args.mock:
        url, accepted = QInputDialog.getText(None, "连接机器人", "水面网关 WebSocket 地址",
                                            text=settings.value("surface_url", "ws://127.0.0.1:8765"))
        if not accepted:
            return
    try:
        url = websocket_url(url or 'ws://127.0.0.1:8765')
        under = None if args.surface_only else websocket_url(args.under_url or underwater_url(url))
    except ValueError as error:
        parser.error(str(error))
    if not args.mock:
        settings.setValue("surface_url", url)
    window = OperatorWindow(url, mock=args.mock, under_url=under)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
