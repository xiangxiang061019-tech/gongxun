"""64 bit Linux V4L2 single-plane MJPG, explicit MONOTONIC clock source."""

from __future__ import annotations

from .controls import apply, supports_mjpeg
import mmap
import os
import select
import struct
import threading
import time

VIDIOC_QUERYCAP = 0x80685600  # _IOR('V', 0, struct v4l2_capability), 104 bytes
VIDEO_CAPTURE = 1
MMAP = 1
MJPG = int.from_bytes(b"MJPG", "little")


def command(number, size, read=True):
    return ((3 if read else 1) << 30) | (size << 16) | (ord("V") << 8) | number


def exposure(meta, now):
    flags = struct.unpack_from("<I", meta, 12)[0]
    sec, usec = struct.unpack_from("<qq", meta, 24)
    stamp = sec * 1_000_000_000 + usec * 1000
    if flags & 0xE000 == 0x2000 and 0 <= usec < 1_000_000 and 0 < stamp <= now:
        source = flags & 0x70000
        if source in (0, 0x10000):
            return stamp, "soe" if source else "eof"
    return now, "dequeue"


class Capture:
    def __init__(self, frame, fault):
        self.frame, self.fault = frame, fault
        self.fd = self.worker = None
        self.buffers = []
        self.stop = threading.Event()
        self.paused = threading.Event()
        self.active = False
        self.wake = None
        self.timestamp_source = "none"
        self.target = None
        self.status = {}
        self.kernel_clock = self.can_fast = False
        self.negotiated_fps = 0.0

    def probe(self, path):
        from fcntl import ioctl

        # Check both the by-path binding and the live file description. A new
        # camera can reuse the same video number after an unplug.
        if self.fd is None or os.stat(os.path.realpath(path)).st_rdev != self.device:
            raise OSError("USB 相机节点已改变")
        ioctl(self.fd, VIDIOC_QUERYCAP, bytearray(104), True)

    def verify(self, *, write=False):
        if self.target and self.fd is not None:
            self.status = apply(self._call, self.target, write=write)
        return self.status

    def _call(self, nr, buf, read=True):
        from fcntl import ioctl

        ioctl(self.fd, command(nr, len(buf), read), buf, True)
        return buf

    def _buffer(self, nr, i=0):
        buf = bytearray(88)
        struct.pack_into("<II", buf, 0, i, VIDEO_CAPTURE)
        struct.pack_into("<I", buf, 60, MMAP)
        return self._call(nr, buf)

    def _switch(self, enabled):
        if enabled == self.active:
            return
        if enabled:
            for i in range(len(self.buffers)):
                self._buffer(15, i)  # QBUF
        self._call(18 if enabled else 19, bytearray(struct.pack("<I", VIDEO_CAPTURE)), False)
        self.active = enabled

    def open(self, path, width, height, fps):
        if struct.calcsize("P") != 8 or not hasattr(os, "O_NONBLOCK"):
            raise OSError("64-bit Linux V4L2 required")
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
            self.device = os.fstat(self.fd).st_rdev
            if self.target:
                self.can_fast = supports_mjpeg(self._call, 1920, 1080, 30)
            fmt = bytearray(208)
            struct.pack_into("<I4xIIII", fmt, 0, VIDEO_CAPTURE, width, height, MJPG, 0)
            self._call(5, fmt)  # S_FMT
            if struct.unpack_from("<III", fmt, 8) != (width, height, MJPG):
                raise OSError("unsupported MJPEG geometry")
            parm = bytearray(204)
            struct.pack_into("<I8xII", parm, 0, VIDEO_CAPTURE, 1, fps)
            self._call(22, parm)
            den, num = struct.unpack_from("<II", parm, 12)
            self.negotiated_fps = num / den if den else 0.0
            if fps == 60 and not 59.5 <= self.negotiated_fps <= 60.5:
                raise OSError("driver refused 60 Hz")
            self.verify(write=True)
            req = bytearray(struct.pack("<IIIII", 4, VIDEO_CAPTURE, MMAP, 0, 0))
            self._call(8, req)  # REQBUFS
            count = struct.unpack_from("<I", req)[0]
            if not 4 <= count <= 32:
                raise OSError("unexpected V4L2 buffer count")
            for i in range(count):
                meta = self._buffer(9, i)
                off, length = struct.unpack_from("<I4xI", meta, 64)
                if not 0 < length <= 32 * 1024 * 1024:
                    raise OSError("invalid V4L2 mapping")
                self.buffers.append(
                    mmap.mmap(
                        self.fd,
                        length,
                        flags=mmap.MAP_SHARED,
                        prot=mmap.PROT_READ | mmap.PROT_WRITE,
                        offset=off,
                    )
                )
            self.wake = os.eventfd(0, os.EFD_CLOEXEC | os.EFD_NONBLOCK)
            self._switch(not self.paused.is_set())
            self.worker = threading.Thread(target=self._run, name="r1-mjpeg", daemon=True)
            self.worker.start()
        except Exception:
            self.close()
            raise

    def pause(self, value):
        if value:
            self.paused.set()
        else:
            self.paused.clear()
        if self.wake is not None:
            os.eventfd_write(self.wake, 1)

    def _run(self):
        try:
            while not self.stop.is_set():
                self._switch(not self.paused.is_set())
                fds = [self.wake, self.fd] if self.active else [self.wake]
                ready, _, _ = select.select(fds, [], [], 1.0 if self.active else None)
                if self.wake in ready:
                    os.eventfd_read(self.wake)
                    continue
                if not ready:
                    raise TimeoutError("V4L2 采集超时")
                try:
                    meta = self._buffer(17)
                except BlockingIOError:
                    continue
                i, _, used, flags = struct.unpack_from("<IIII", meta)
                now = time.monotonic_ns()
                stamp, source = exposure(meta, now)
                self.timestamp_source = source
                self.kernel_clock = source != "dequeue"
                if i >= len(self.buffers):
                    raise OSError("V4L2 缓冲序号无效")
                buf = self.buffers[i]
                jpeg = buf[:used] if 0 < used <= len(buf) and not flags & 0x40 else None
                self._buffer(15, i)
                if jpeg and jpeg[:2] == b"\xff\xd8" and not self.paused.is_set():
                    self.frame(jpeg, stamp, now, source)
        except Exception as exc:
            if not self.stop.is_set():
                self.fault(str(exc))

    def close(self):
        self.stop.set()
        self.pause(True)
        if self.worker is not None and self.worker.is_alive():
            self.worker.join(timeout=1.0)
            if self.worker.is_alive():
                raise TimeoutError("camera worker still active")
        if self.wake is not None:
            os.close(self.wake)
            self.wake = None
        if self.fd is None:
            return
        try:
            self._switch(False)
        except OSError:
            pass
        finally:
            for buf in self.buffers:
                buf.close()
            self.buffers.clear()
            os.close(self.fd)
            self.fd = None
