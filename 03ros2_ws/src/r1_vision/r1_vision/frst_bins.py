"""Optional host-built replacements for two integer array operations in FRST."""

from __future__ import annotations

import ctypes as ct
import cv2
import numpy as np

from .cap_kernel import library


def _bind():
    lib = library()
    if lib is None:
        return None
    p, i = ct.c_void_p, ct.c_int
    lib.r1_edge_samples.argtypes = [p, i, i, i, p, i]
    lib.r1_edge_samples.restype = i
    lib.r1_edge_votes.argtypes = [p, p, p, p, i, p, i, p, i, i]
    lib.r1_edge_votes.restype = i
    return lib


_native = _bind()


def samples(mag, limit):
    if _native is None or mag.dtype != np.uint8 or mag.ndim != 2 or max(mag.shape) > 16384:
        return None
    mask = cv2.compare(mag, limit, cv2.CMP_GT)
    total = cv2.countNonZero(mask)
    if total < 80:
        return np.empty((0, 2), np.int32)
    stride = (total + 3599) // 3600
    result = np.empty(((total + stride - 1) // stride, 2), np.int32)
    if not mask.flags.c_contiguous:
        return None
    n = _native.r1_edge_samples(mask.ctypes.data, *mask.shape, stride, result.ctypes.data, len(result))
    return result if n == len(result) else None


def votes(pos, dx, dy, rr, bw, bh):
    if _native is None or not len(dx) or pos.shape != (2, len(dx)) or len(dy) != len(dx):
        return None
    arrays = (pos[0], pos[1], dx, dy, rr)
    if (
        any(x.dtype != np.float32 or x.size != len(x) for x in arrays)
        or not 1 <= bw <= 16384
        or not 1 <= bh <= 16384
        or len(rr) > 4096
        or len(dx) > 3600
    ):
        return None
    x, y, u, v, r = (np.ascontiguousarray(a) for a in arrays)
    bins = np.zeros((bh, bw), np.int32)
    n = _native.r1_edge_votes(
        x.ctypes.data,
        y.ctypes.data,
        u.ctypes.data,
        v.ctypes.data,
        len(dx),
        r.ctypes.data,
        len(r),
        bins.ctypes.data,
        bw,
        bh,
    )
    return bins if n == len(dx) * len(rr) else None
