#!/usr/bin/python3
"""Serve Robot A's USB V4L2 camera as a shared RTSP stream."""
import signal
import gi

gi.require_version("Gst", "1.0")
gi.require_version("GstRtspServer", "1.0")
gi.require_version("GstRtsp", "1.0")
from gi.repository import GLib, Gst, GstRtsp, GstRtspServer

DEVICE = "/dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0"


def main():
    Gst.init(None)
    server = GstRtspServer.RTSPServer()
    server.set_service("8554")
    factory = GstRtspServer.RTSPMediaFactory()
    factory.set_shared(True)
    factory.set_protocols(GstRtsp.RTSPLowerTrans.TCP)
    factory.set_launch(
        f"( v4l2src device={DEVICE} "
        "! video/x-raw,format=YUY2,width=640,height=480,framerate=30/1 "
        "! videorate drop-only=true ! video/x-raw,framerate=15/1 "
        "! queue leaky=downstream max-size-buffers=1 max-size-bytes=0 max-size-time=0 "
        "! videoconvert ! video/x-raw,format=I420 "
        "! x264enc tune=zerolatency speed-preset=ultrafast bitrate=900 key-int-max=15 threads=2 "
        "! rtph264pay name=pay0 pt=96 config-interval=1 )"
    )
    server.get_mount_points().add_factory("/usb", factory)
    if not server.attach(None):
        raise RuntimeError("Unable to listen on TCP port 8554")
    loop = GLib.MainLoop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, sig, loop.quit)
    loop.run()

if __name__ == "__main__":
    main()
