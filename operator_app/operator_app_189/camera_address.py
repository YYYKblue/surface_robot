"""Validation is kept independent of Qt and the native decoder."""
import ipaddress
from urllib.parse import urlsplit

DEFAULT_URL = "rtsp://192.168.1.84:8554/stream=0"


def usb_camera_url(control_url):
    host = urlsplit(control_url if "://" in control_url else "//" + control_url).hostname
    if not host:
        raise ValueError("机器人地址缺少主机名。")
    if ":" in host:
        host = f"[{host}]"
    return f"rtsp://{host}:8554/usb"


def normalize_address(value: str) -> str:
    value = value.strip()
    if not value:
        raise ValueError("请输入 G11 的视频地址。")
    if any(c.isspace() for c in value):
        raise ValueError("地址中不能包含空格或换行。")
    if "://" not in value:
        try:
            ip = ipaddress.ip_address(value)
        except ValueError as error:
            raise ValueError("请输入 G11 的 IP，或以 rtsp:// 开头的完整地址。") from error
        host = f"[{ip}]" if ip.version == 6 else str(ip)
        value = f"rtsp://{host}:8554/stream=0"
    try:
        parsed = urlsplit(value)
        port = parsed.port
    except ValueError as error:
        raise ValueError("地址或端口格式不正确。") from error
    if parsed.scheme.lower() != "rtsp" or not parsed.hostname:
        raise ValueError("请填写 rtsp:// 开头的视频地址。")
    if parsed.username is not None or parsed.password is not None:
        raise ValueError("此版本接入 G11 的免登录视频地址，请移除账号和密码。")
    if port is not None and not 1 <= port <= 65535:
        raise ValueError("端口必须在 1 到 65535 之间。")
    if parsed.fragment:
        raise ValueError("请移除地址中 # 开头的附加内容。")
    return parsed._replace(scheme="rtsp").geturl()
