"""Native Ø30 rim motion. The initial radius factors out wrist-Z image expansion."""

import ctypes as C
import math
import cv2
import numpy as np

from .cap_kernel import library

_T = np.arange(192) * math.tau / 192
_NORMALS = np.ascontiguousarray(np.column_stack([np.cos(_T), np.sin(_T)]))
_NPTR = _NORMALS.ctypes.data
_SIL_T = np.arange(72) * math.tau / 72
_SIL_U = np.ascontiguousarray(np.column_stack([np.cos(_SIL_T), np.sin(_SIL_T)]))
_SIL_BAND = np.arange(-9.0, 9.01, 0.75)
_SIL_ROWS = np.arange(len(_SIL_U))
_narrow = library().r1_narrow
_narrow.argtypes = [
    C.c_void_p,
    C.c_int,
    C.c_int,
    C.c_int,
    C.c_void_p,
    C.c_void_p,
    C.POINTER(C.c_double),
    C.POINTER(C.c_double),
]
_narrow.restype = C.c_int
_chord = library().r1_chord
_chord.argtypes = [
    C.c_void_p,
    C.c_int,
    C.c_int,
    C.c_int,
    C.c_void_p,
    C.POINTER(C.c_double),
    C.c_double,
    C.c_double,
    C.POINTER(C.c_double),
]
_chord.restype = C.c_int


class TopMotion:
    def __init__(self, lens, principal, axis, radius, tangent, height, depth):
        if (
            not 18.0 <= radius <= 200.0
            or not abs(tangent) > 1e-6
            or not 0 < height < depth
            or not all(map(math.isfinite, (axis.real, axis.imag, abs(tangent), height, depth)))
        ):
            raise ValueError("顶圆监测几何无效")
        self.initial = self.base = None
        self.base_out = (C.c_double * 2)()
        self.tangent = tangent / abs(tangent)
        self.size = getattr(lens, "size", None) or (1920, 1080)
        self.shape = (self.size[1], self.size[0], 3)
        self.lens = lens
        self.state = (C.c_double * 8)(
            principal.real, principal.imag, axis.real, axis.imag, radius, height / (depth * radius)
        )
        self.out = (C.c_double * 3)()
        self.model = None
        if lens.enabled:
            if lens.dist.size > 12 and np.any(lens.dist[12:]):
                raise ValueError("倾斜传感器模型未获快速下探支持")
            self.model = (C.c_double * 25)(
                *lens._inv.ravel(),
                lens.K[0, 0],
                lens.K[1, 1],
                lens.K[0, 2],
                lens.K[1, 2],
                *lens.dist[:12],
            )
        self.support = 0
        self.chords = 0
        self._sil_mode = False

    def window(self):
        """Propose a generous, MCU-aligned window once at witnessed hover."""
        w, h = self.size
        u, v = self.lens.native(self.p)
        if not (0 <= u < w and 0 <= v < h):
            raise ValueError("顶圆不在原图范围内")
        span = max(320, 32 * math.ceil((self.radius * 4.4 + 80) / 32))
        if span > min(h - 32, 960):
            return None
        left = max(0, min(w - span, 32 * round((u - span / 2) / 32)))
        top = max(0, min(h - span, 16 * round((v - span / 2) / 16)))
        return left, top, span, span

    def bind_window(self, origin, shape):
        if self.initial is not None:
            raise RuntimeError("下探中不能切换参考图像")
        self.state[6], self.state[7] = origin
        self.shape = shape

    @property
    def radius(self):
        return self.state[4]

    @property
    def p(self):
        return np.array(self.state[2:4])

    def sample(self, image):
        # An incoherent or missing face is unsafe. No unbounded reseed in descent.
        if self._sil_mode:
            return self._silhouette(image)
        first = self.initial is None
        res = self._narrow(image)
        if res is not None and (not first or self.support >= 75):
            return res
        # At coaxial hover (z ~ 105 mm), inner top-vs-flank contrast on matte
        # black/red pucks sits near r1_narrow's 52-ray cliff while the 360-deg
        # outer puck-vs-white-turntable silhouette has >90 BGR contrast.
        # Latch outer-silhouette mode on Frame 1 only (never mix estimators mid-plunge).
        if first:
            saved_state = tuple(self.state)
            saved_init = self.initial
            saved_sup = self.support
            self.initial = None
            sil = self._silhouette(image)
            if sil is not None and self.support >= 36:
                self._sil_mode = True
                return sil
            # Restore valid (if marginal) narrow result if silhouette didn't beat it
            if res is not None:
                for idx, val in enumerate(saved_state):
                    self.state[idx] = val
                self.initial = saved_init
                self.support = saved_sup
                return res
        return None

    def _silhouette(self, image):
        """Outer frustum silhouette tracker (all 6 colors vs white turntable) with Z-expansion cancellation."""
        if (
            image.dtype != np.uint8
            or image.ndim != 3
            or image.shape[2] != 3
            or image.strides[1:] != (3, 1)
        ):
            raise ValueError("期望按行存储的 BGR8")
        h, w = image.shape[:2]
        s = self.state
        cx, cy, x, y, r, k, sx, sy = s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]
        a = 1.0 / (1.0 + k * r)
        r_base = r * a * (25.0 / 15.0)
        ox = cx + a * (x - cx)
        oy = cy + a * (y - cy)
        rel_top = np.array([x - cx, y - cy], dtype=np.float64)
        top_proj = _SIL_U @ rel_top + r
        base_proj = _SIL_U @ (a * rel_top) + r_base
        is_top = top_proj > base_proj
        contact = np.where(
            is_top[:, None],
            np.array([x, y]) + r * _SIL_U,
            np.array([ox, oy]) + r_base * _SIL_U,
        )
        pts = contact[:, None, :] + _SIL_U[:, None, :] * _SIL_BAND[None, :, None]
        uv = self.lens.native(pts).astype(np.float32)
        uv[..., 0] -= float(sx)
        uv[..., 1] -= float(sy)
        in_bounds = (
            (uv[..., 0].min(axis=1) >= 1.0)
            & (uv[..., 0].max(axis=1) < w - 2.0)
            & (uv[..., 1].min(axis=1) >= 1.0)
            & (uv[..., 1].max(axis=1) < h - 2.0)
        )
        if np.count_nonzero(in_bounds) < 34:
            self.support = 0
            return None
        uv_safe = np.empty_like(uv)
        uv_safe[..., 0] = np.clip(uv[..., 0], 1.0, w - 2.0)
        uv_safe[..., 1] = np.clip(uv[..., 1], 1.0, h - 2.0)
        pix = cv2.remap(image, uv_safe, None, cv2.INTER_LINEAR).astype(np.float32)
        inner_rgb = pix[:, :5, :].mean(axis=1)
        outer_rgb = pix[:, -5:, :].mean(axis=1)
        outer_lum = 0.114 * outer_rgb[:, 0] + 0.587 * outer_rgb[:, 1] + 0.299 * outer_rgb[:, 2]
        diff_rgb = outer_rgb - inner_rgb
        contrast = np.linalg.norm(diff_rgb, axis=1)
        # Project each strip onto its own outward color step unit vector so red,
        # blue, yellow, green, and black pucks all get full 3-channel edge SNR,
        # while white gripper fingers (min_ch >= 145) and empty white fail cleanly.
        d_hat = diff_rgb / np.maximum(contrast[:, None], 1.0)
        proj = np.einsum("ijk,ik->ij", pix, d_hat)
        grad = proj[:, 4:] - proj[:, :-4]
        k_idx = grad[:, 1:-1].argmax(axis=1) + 1
        left = grad[_SIL_ROWS, k_idx - 1]
        peak = grad[_SIL_ROWS, k_idx]
        right = grad[_SIL_ROWS, k_idx + 1]
        delta = np.clip(
            0.5 * (right - left) / np.maximum(2.0 * peak - left - right, 1.0e-5),
            -0.5,
            0.5,
        )
        offset = _SIL_BAND[k_idx + 2] + 0.75 * delta
        inner_min_ch = inner_rgb.min(axis=1)
        ok = (
            in_bounds
            & (inner_min_ch < 140.0)
            & (outer_lum > 105.0)
            & (contrast > 38.0)
            & (peak > 14.0)
            & (peak >= left)
            & (peak >= right)
            & (np.abs(offset) < 7.2)
            & (np.abs(top_proj - base_proj) > 1.8)
        )
        if np.count_nonzero(ok) < 28:
            self.support = 0
            return None
        dr_base = (a * a) * ((25.0 / 15.0) - k * (_SIL_U @ rel_top))
        J = np.empty((len(_SIL_U), 3), dtype=np.float64)
        J[:, :2] = np.where(is_top[:, None], _SIL_U, a * _SIL_U)
        J[:, 2] = np.where(is_top, 1.0, dr_base)
        weight = ok.astype(np.float64)
        step = np.zeros(3, dtype=np.float64)
        for cut in (1.5, 0.75):
            ok_j, sol = cv2.solve(
                J * weight[:, None], (offset * weight).reshape(-1, 1), flags=cv2.DECOMP_SVD
            )
            if not ok_j:
                self.support = 0
                return None
            step = sol[:, 0]
            res = np.abs(offset - J @ step)
            weight = ok * np.sqrt(np.minimum(1.0, cut / np.maximum(res, 1.0e-5)))
            weight[res > 4.0 * cut] = 0.0
        res = np.abs(offset - J @ step)
        inlier_cut = max(1.8, 0.022 * r_base)
        keep = ok & (res < inlier_cut)
        count = int(keep.sum())
        if (
            count < 28
            or math.hypot(*(keep @ _SIL_U)) > 0.70 * count
            or abs(step[2]) > 6.0
            or math.hypot(step[0], step[1]) > 14.0
            or not all(math.isfinite(v) for v in step)
        ):
            self.support = 0
            return None
        self.support = count
        s[2] += float(step[0])
        s[3] += float(step[1])
        s[4] += float(step[2])
        point = complex(s[2] - s[0], s[3] - s[1])
        if self.initial is None:
            self.initial = point, s[4]
        ref, r0 = self.initial
        residual = point - ref * (s[4] / r0)
        return (residual * self.tangent.conjugate()).real, abs(residual)

    def chord(self, image):
        if (
            self._sil_mode
            or not self.support
            or image.dtype != np.uint8
            or image.ndim != 3
            or image.strides[1:] != (3, 1)
            or image.shape[2] != 3
        ):
            self.chords = 0
            return None
        h, w = image.shape[:2]
        self.chords = _chord(
            image.ctypes.data,
            w,
            h,
            image.strides[0],
            self.model,
            self.state,
            self.tangent.real,
            self.tangent.imag,
            self.base_out,
        )
        if not self.chords:
            return None
        q, r = self.base_out
        if self.base is None:
            self.base = (q, r)
        return q - self.base[0] * r / self.base[1]

    def _narrow(self, image):
        if (
            image.dtype != np.uint8
            or image.ndim != 3
            or image.shape[2] != 3
            or image.strides[1:] != (3, 1)
            or not 0 < image.strides[0] < 1 << 30
        ):
            raise ValueError("期望按行存储的 BGR8")
        h, w = image.shape[:2]
        s = self.state
        self.support = _narrow(image.ctypes.data, w, h, image.strides[0], _NPTR, self.model, s, self.out)
        if not self.support:
            return None
        s[2] += self.out[0]
        s[3] += self.out[1]
        s[4] += self.out[2]
        point = complex(s[2] - s[0], s[3] - s[1])
        if self.initial is None:
            self.initial = point, s[4]
        ref, r = self.initial
        residual = point - ref * (s[4] / r)
        return (residual * self.tangent.conjugate()).real, abs(residual)
