"""One producer, concurrent zero-copy BGR readers.

A publication carries a uint32 generation and signed int64 MONOTONIC ns.
Per-lease, independent open-file descriptions avoid process-wide POSIX lock
coalescing. The kernel drops locks on close, exception, exec or process exit.
"""

from __future__ import annotations
from contextlib import contextmanager
import ctypes as ct
from dataclasses import dataclass
import errno
import mmap
import os
from pathlib import Path
import platform
import struct
import tempfile
import threading
import time
import numpy as np

PAGE = 4096
STRIDE = 1920 * 1080 * 3 + 64
SLOTS = 3
SIZE = PAGE + STRIDE * SLOTS
HEAD = struct.Struct("<IHHqqI")
SOURCE = {"dequeue": 0, "eof": 1, "soe": 2}
_U = struct.Struct("<I")
# Independent wait generation and publisher-end flag in the reserved header.
# A close must invalidate a FUTEX_WAIT value even if no new frame is published.
WAKE, ENDED = 4, 8
_windows_cv = threading.Condition() if os.name == "nt" else None
if os.name != "nt":
    import fcntl

    _linux = ct.CDLL(None, use_errno=True)
    _futex_nr = {"aarch64": 98, "arm64": 98, "x86_64": 202, "riscv64": 98}.get(platform.machine())
    _linux.syscall.restype = ct.c_long
else:
    import msvcrt


def _lock(fd, index, write):
    try:
        if os.name == "nt":  # Exclusive test lease on Windows.
            os.lseek(fd, 32 + index, 0)
            msvcrt.locking(fd, msvcrt.LK_NBLCK, 1)
        else:
            op = fcntl.F_WRLCK if write else fcntl.F_RDLCK
            fcntl.fcntl(
                fd, fcntl.F_OFD_SETLK, struct.pack("@hhqqi4x", op, os.SEEK_SET, 32 + index, 1, 0)
            )
        return True
    except OSError as e:
        if e.errno in (errno.EAGAIN, errno.EACCES, errno.EDEADLK):
            return False
        raise


@dataclass
class FrameView:
    seq: int
    exposure_ns: int
    dequeue_ns: int
    source: str
    bgr: np.ndarray
    origin: tuple[int, int] = (0, 0)


class FrameRing:
    def __init__(self, path, *, create=False):
        self.path = Path(path)
        self.local = _windows_cv or threading.Condition()
        self.users = 0
        self.writable = create
        self.writer = threading.Lock()
        self.dropped = 0
        self.closed = False
        if create:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            fd, name = tempfile.mkstemp(dir=self.path.parent, prefix=".frames-")
            try:
                os.ftruncate(fd, SIZE)
                if hasattr(os, "posix_fallocate"):
                    os.posix_fallocate(fd, 0, SIZE)
            finally:
                os.close(fd)
            try:
                os.replace(name, self.path)
            finally:
                Path(name).unlink(missing_ok=True)
        with self.path.open("r+b") as f:
            if os.fstat(f.fileno()).st_size != SIZE:
                raise OSError("帧共享区长度错误")
            self.identity = os.fstat(f.fileno())
            self.buf = mmap.mmap(f.fileno(), SIZE, access=mmap.ACCESS_WRITE)
        if os.name != "nt" and (_futex_nr is None or not hasattr(fcntl, "F_OFD_SETLK")):
            self.close()
            raise OSError("要求 ARM64/x86_64 Linux OFD 锁和 futex")

    @property
    def seq(self):
        with self.local:
            return 0 if self.closed else _U.unpack_from(self.buf, 0)[0]

    @contextmanager
    def _using(self, *, write=False):
        # Count sleeping readers, exported views and a writer decoding into a slot.
        with self.local:
            if self.closed:
                if write:
                    raise RuntimeError("无写入租约")
                raise TimeoutError("帧共享区已关闭")
            self.users += 1
        try:
            yield
        finally:
            with self.local:
                self.users -= 1
                if not self.users:
                    self._close_idle()
                    self.local.notify_all()

    def _close_idle(self):
        if self.closed and not self.users and not self.buf.closed:
            try:
                self.buf.close()
            except BufferError:
                # An external buffer export still owns the mapping. A repeated
                # close can finish it after that export has been released.
                pass

    @contextmanager
    def _lease(self, slot, write):
        fd = os.open(self.path, os.O_RDWR | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_BINARY", 0))
        try:
            if not os.path.samestat(self.identity, os.fstat(fd)):
                raise OSError("帧发布者已更换，需重新连接")
            yield _lock(fd, slot, write)
        finally:
            os.close(fd)

    def _notify(self):
        with self.local:
            word = _U.unpack_from(self.buf, WAKE)[0]
            _U.pack_into(self.buf, WAKE, (word + 1) & 0xFFFFFFFF)
        if os.name == "nt":
            with self.local:
                self.local.notify_all()
        else:
            addr = ct.c_uint.from_buffer(self.buf, WAKE)
            if _linux.syscall(_futex_nr, ct.byref(addr), 1, 0x7FFFFFFF, 0, 0, 0) < 0:
                raise OSError(ct.get_errno(), "FUTEX_WAKE")

    def _sleep(self, word, ns):
        if os.name == "nt":
            with self.local:
                self.local.wait_for(
                    lambda: self.closed or _U.unpack_from(self.buf, WAKE)[0] != word, ns / 1e9
                )
        else:
            addr = ct.c_uint.from_buffer(self.buf, WAKE)
            tm = (ct.c_long * 2)(*divmod(ns, 1_000_000_000))
            r = _linux.syscall(_futex_nr, ct.byref(addr), 0, ct.c_uint(word), ct.byref(tm), 0, 0)
            if r < 0 and ct.get_errno() not in (errno.EAGAIN, errno.ETIMEDOUT, errno.EINTR):
                raise OSError(ct.get_errno(), "FUTEX_WAIT")

    def publish(self, width, height, stamp, dequeue, source, fill):
        if not self.writable or self.closed:
            raise RuntimeError("无写入租约")
        if (
            not 1 <= width <= 1920
            or not 1 <= height <= 1080
            or source not in SOURCE
            or type(stamp) != int
            or type(dequeue) != int
            or not 0 < stamp <= dequeue < 1 << 63
        ):
            raise ValueError("无效帧元数据")
        with self.writer, self._using(write=True):
            current = self.seq
            for inc in (1, 2, 3):
                seq = (current + inc) & 0xFFFFFFFF
                if not seq:
                    continue
                slot = seq % SLOTS
                if current and slot == current % SLOTS:
                    continue  # Never overwrite the last good frame on decode failure.
                off = PAGE + slot * STRIDE
                with self._lease(slot, True) as ok:
                    if not ok:
                        continue
                    _U.pack_into(self.buf, off, 0)
                    img = np.ndarray((height, width, 3), np.uint8, buffer=self.buf, offset=off + 64)
                    if not fill(img):
                        return False
                    HEAD.pack_into(self.buf, off, seq, width, height, stamp, dequeue, SOURCE[source])
                _U.pack_into(self.buf, 0, seq)
                self._notify()
                return True
            self.dropped += 1
            return False

    @contextmanager
    def latest(self, last=0, timeout=0.15):
        """Use the returned NumPy view strictly inside this context."""
        with self._using():
            yield from self._read(last, timeout)

    def _read(self, last, timeout):
        deadline = time.monotonic_ns() + int(timeout * 1e9)
        while True:
            word = _U.unpack_from(self.buf, WAKE)[0]
            if self.closed or _U.unpack_from(self.buf, ENDED)[0]:
                break
            seq = self.seq
            if seq and seq != last:
                slot = seq % SLOTS
                off = PAGE + slot * STRIDE
                with self._lease(slot, False) as ok:
                    if ok and seq == self.seq:
                        g, w, h, t, d, src = HEAD.unpack_from(self.buf, off)
                        if g == seq and 0 < w <= 1920 and 0 < h <= 1080 and 0 < t <= d and src <= 2:
                            img = np.ndarray((h, w, 3), np.uint8, buffer=self.buf, offset=off + 64)
                            img.setflags(write=False)
                            yield FrameView(g, t, d, ("dequeue", "eof", "soe")[src], img)
                            return
            remain = deadline - time.monotonic_ns()
            if remain <= 0:
                break
            self._sleep(word, remain)
        raise TimeoutError("无新的相机帧")

    def close(self):
        with self.local:
            if not self.closed:
                self.closed = True
                if self.writable:
                    _U.pack_into(self.buf, ENDED, 1)
                self._notify()
            self.local.wait_for(lambda: not self.users, 0.05)
            self._close_idle()
