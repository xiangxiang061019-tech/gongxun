import ctypes as ct
import os
import numpy as np
import cv2


class DirectMJPEG:
    """libturbojpeg writes directly to the leased shared-memory destination."""

    def __init__(self, *, library=None):
        self.handle = None
        if library is None and os.name == "nt":
            return
        try:
            lib = ct.CDLL("libturbojpeg.so.0") if library is None else library
            buf, sz, int32 = ct.c_void_p, ct.c_ulong, ct.c_int
            lib.tjInitDecompress.restype = buf
            lib.tjDecompressHeader3.argtypes = [buf, buf, sz] + [ct.POINTER(int32)] * 4
            lib.tjDecompress2.argtypes = [buf, buf, sz, buf] + [int32] * 5
            lib.tjDestroy.argtypes = [buf]
            self.lib = lib
            self.handle = lib.tjInitDecompress()
        except (OSError, AttributeError):
            pass

    def decode(self, jpeg, target):
        if (
            target.dtype != np.uint8
            or target.ndim != 3
            or target.shape[2] != 3
            or not target.flags.c_contiguous
            or not target.flags.writeable
        ):
            raise ValueError("需要可写的连续 BGR8 目标")
        src = np.frombuffer(jpeg, np.uint8)
        if self.handle:
            header = [ct.c_int() for _ in range(4)]
            args = self.handle, src.ctypes.data, src.size
            if self.lib.tjDecompressHeader3(*args, *(ct.byref(q) for q in header)):
                return False
            w, h = header[0].value, header[1].value
            if (h, w, 3) != target.shape:
                return False
            # TJPF_BGR, tight pitch. Default precise IDCT and smooth chroma.
            # Fast approximations introduced false silhouette motion on still caps.
            return self.lib.tjDecompress2(*args, target.ctypes.data, w, w * 3, h, 1, 0) == 0
        bgr = cv2.imdecode(src, cv2.IMREAD_COLOR)
        if bgr is None or bgr.shape != target.shape:
            return False
        np.copyto(target, bgr)
        return True

    def close(self):
        if self.handle:
            self.lib.tjDestroy(self.handle)
            self.handle = None
