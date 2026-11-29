"""Independent entry point for robot A."""
import argparse
import sys

try:
    from .underwater import underwater_url
    from .window import QApplication, OperatorWindow
except ImportError:
    from underwater import underwater_url
    from window import QApplication, OperatorWindow


def main():
    parser = argparse.ArgumentParser(description="机器人A 控制台")
    parser.add_argument("--url", default="ws://127.0.0.1:8765")
    parser.add_argument("--under-url")
    parser.add_argument("--surface-only", action="store_true")
    parser.add_argument("--mock", action="store_true")
    args = parser.parse_args()
    try:
        under = None if args.surface_only else (args.under_url or underwater_url(args.url))
    except ValueError as error:
        parser.error(str(error))
    app = QApplication(sys.argv)
    window = OperatorWindow(args.url, mock=args.mock, under_url=under)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
