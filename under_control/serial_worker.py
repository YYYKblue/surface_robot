"""Passively identify an underwater V4 master, then answer its direct polls."""
import errno
import os
import logging
from pathlib import Path
import select
import threading
import time

from .protocol import PollStream
from .session import REPORT_TTL, Session

# The board measures its 75 ms slot from the start of the poll. Reserve wire
# time for both frames (62 + 70 bytes at 115200 8N1) and USB turnaround.
HOST_BUDGET = .045
PARTIAL_TIMEOUT = .030
DISCOVERY_TIMEOUT = 1.5


def open_serial(port):
    import fcntl
    import serial
    import termios

    target = os.stat(port)
    for process in Path("/proc").iterdir():
        if not process.name.isdigit():
            continue
        try:
            for fd in (process / "fd").iterdir():
                try:
                    current = fd.stat()
                    if (current.st_dev, current.st_ino) == (target.st_dev, target.st_ino):
                        raise RuntimeError(f"serial already open by PID {process.name}")
                except (FileNotFoundError, PermissionError):
                    pass
        except (FileNotFoundError, PermissionError):
            pass
    handle = serial.Serial(port, 115200, timeout=0, write_timeout=0, exclusive=True)
    try:
        fcntl.ioctl(handle.fileno(), termios.TIOCEXCL)
        flags = fcntl.fcntl(handle.fileno(), fcntl.F_GETFL)
        fcntl.fcntl(handle.fileno(), fcntl.F_SETFL, flags | os.O_NONBLOCK)
        handle.reset_input_buffer()
    except BaseException:
        handle.close()
        raise
    return handle


def ch340_candidates():
    from serial.tools import list_ports

    return sorted(p.device for p in list_ports.comports()
                  if (p.vid, p.pid) == (0x1a86, 0x7523))


class SerialWorker:
    def __init__(self, port=None, *, motion_enabled=False):
        self.port = port
        self.core = Session(motion_enabled)
        self.lock = threading.RLock()
        self.quit = threading.Event()
        self.thread = None
        self.tx_count = self.invalid_lines = self.reconnects = 0

    def start(self):
        if self.port is not None:
            self.thread = threading.Thread(target=self._run, name="under-rs485", daemon=True)
            self.thread.start()

    def submit(self, client, packet):
        with self.lock:
            return self.core.submit(client, packet, time.monotonic())

    def stop(self, reason, client=None):
        with self.lock:
            return self.core.stop(reason, client)

    def disconnect_client(self, client):
        with self.lock:
            if self.core.owner == client:
                self.core.stop("operator disconnected", client)

    def snapshot(self):
        with self.lock:
            return dict(self.core.snapshot(time.monotonic()), tx_count=self.tx_count,
                        invalid_lines=self.invalid_lines, reconnects=self.reconnects)

    def close(self):
        self.stop("service stopping")
        # Give the board two direct polls to accept and acknowledge neutral.
        deadline = time.monotonic() + REPORT_TTL
        while self.thread and self.thread.is_alive() and time.monotonic() < deadline:
            state = self.snapshot()
            if not state["connected"] or state["stop_confirmed"]:
                break
            self.quit.wait(.005)
        self.quit.set()
        if self.thread:
            self.thread.join(2)

    def _run(self):
        automatic = self.port == "auto_ch340"
        candidates = []
        defer_until = {}
        while not self.quit.is_set():
            handle = None
            retry_delay = .5
            port = None if automatic else self.port
            try:
                if automatic:
                    if not candidates:
                        now = time.monotonic()
                        candidates = [candidate for candidate in ch340_candidates()
                                      if defer_until.get(candidate, 0) <= now]
                    if not candidates:
                        raise FileNotFoundError("waiting for an H7 adapter")
                    port = candidates.pop(0)
                try:
                    handle = open_serial(port)
                except (OSError, RuntimeError) as error:
                    if not automatic or (isinstance(error, OSError) and
                                         error.errno not in (errno.EBUSY, errno.EAGAIN, errno.ENOENT)):
                        raise
                    raise FileNotFoundError("no free H7 candidate")
                self._exchange(handle, port)
            except Exception as error:
                if isinstance(error, FileNotFoundError):
                    if automatic and port is not None:
                        # Allow the sensor's own service to claim this port.
                        defer_until[port] = time.monotonic() + 5.
                    retry_delay = 0. if candidates else 1.
                    reason = "waiting for H7 serial device: " + str(self.port)
                else:
                    reason = f"{type(error).__name__}: {error}"
                with self.lock:
                    changed = self.core.connected or self.core.reason != reason
                    if changed:
                        self.core.disconnected(reason)
                if changed:
                    logging.getLogger(__name__).info("H7 offline: %s", reason)
            finally:
                if handle is not None:
                    # Release TIOCEXCL explicitly; a PTY master may outlive this
                    # descriptor, and reconnect must still be possible.
                    import fcntl
                    import termios
                    try:
                        fcntl.ioctl(handle.fileno(), termios.TIOCNXCL)
                    except OSError:
                        pass
                    handle.close()
            self.quit.wait(retry_delay)

    def _exchange(self, handle, port):
        stream = PollStream()
        last_read = time.monotonic()
        last_byte = last_read
        deadline = last_read + DISCOVERY_TIMEOUT
        verified = False
        while not self.quit.is_set():
            # Polling frequently also expires GUI intent during a silent bus.
            readable = select.select([handle], [], [], .015)[0]
            now = time.monotonic()
            if now >= deadline:
                if verified:
                    raise TimeoutError("H7 direct poll timeout")
                raise FileNotFoundError("no underwater V4 poll")
            wait_started = last_read
            delayed = now - wait_started >= HOST_BUDGET
            last_read = now
            with self.lock:
                self.core.tick(now)
            if not readable:
                continue
            data = handle.read(4096)
            if now - last_byte > PARTIAL_TIMEOUT:
                stream.buffer.clear()
            last_byte = now
            polls = stream.feed(data)
            with self.lock:
                self.invalid_lines += stream.errors
                stream.errors = 0
                # A later frame, noise, queued TX or a scheduling stall can put
                # us outside the board's 75 ms slot. Wait for its next grant.
                if (len(polls) != 1 or not stream.ends_with_poll or delayed
                        or handle.in_waiting or handle.out_waiting):
                    continue
                if not verified:
                    self.core.opened()
                    self.reconnects += 1
                    verified = True
                    logging.getLogger(__name__).info("H7 V4 %s on %s", polls[0].model, port)
                now_tx = time.monotonic()
                if now_tx - wait_started >= HOST_BUDGET or not self.core.receive(polls[0], now):
                    continue
                packet = self.core.reply(now_tx)
                if os.write(handle.fileno(), packet) != len(packet):
                    raise OSError("partial H7 direct reply")
                self.tx_count += 1
                deadline = now + REPORT_TTL
