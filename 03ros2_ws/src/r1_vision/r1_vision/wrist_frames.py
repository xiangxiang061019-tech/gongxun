"""Private single-reader stream. Never export an incomplete image to the shared ring."""

import ctypes as ct
from contextlib import contextmanager
from functools import lru_cache
import threading

import numpy as np

from .cap_kernel import library
from .local_frames import FrameView


@lru_cache(maxsize=1)
def native_reader():
    fn = getattr(library(), "r1_read_window", None)
    if fn is not None:
        fn.argtypes = [ct.c_void_p, ct.c_ulong, ct.c_void_p, ct.c_size_t] + [ct.c_uint] * 4
        fn.restype = ct.c_int
    return fn


class WindowFrames:
    """Take ownership of one immutable JPEG; the producer never waits for decode.

    Keep a four-pixel border out of the measurement. An independent decoder
    cannot interpolate chroma from outside the partial MCU window.
    """

    def __init__(self, tracker, rectangle):
        self.decode = native_reader()
        if self.decode is None:
            raise RuntimeError("未构建 JPEG 局部解码内核")
        self.rect = rectangle
        x, y, w, h = rectangle
        self.raw = np.empty((h, w, 3), np.uint8)
        self.ptr = self.raw.ctypes.data
        self.image = self.raw[4:-4, 4:-4]
        self.image.flags.writeable = False
        self.origin = x + 4, y + 4
        tracker.bind_window(self.origin, self.image.shape)
        self.cv = threading.Condition()
        self.seq = 0
        self.stamp = 0
        self.pending = None
        self.closed = False
        self.drops = 0

    def offer(self, item):
        with self.cv:
            if self.closed:
                return
            self.seq += 1
            if self.pending is not None:
                self.drops += 1
            self.pending = item
            self.cv.notify()

    def close(self):
        with self.cv:
            self.closed = True
            self.pending = None
            self.cv.notify_all()

    @contextmanager
    def latest(self, last=0, timeout=0.11):
        with self.cv:
            if not self.cv.wait_for(lambda: self.closed or self.seq != last, timeout):
                raise TimeoutError("没有新的手腕帧")
            if self.closed or self.pending is None:
                raise RuntimeError("手腕帧流已关闭")
            seq = self.seq
            jpeg, t, d, source = self.pending
            self.pending = None
        if not isinstance(jpeg, bytes) or not self.decode(
            jpeg, len(jpeg), self.ptr, self.raw.nbytes, *self.rect
        ):
            raise ValueError("手腕局部解码失败")
        self.stamp = t
        yield FrameView(seq, t, d, source, self.image, self.origin)
