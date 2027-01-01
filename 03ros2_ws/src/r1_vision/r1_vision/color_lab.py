"""Single six-class CIE Lab classifier for disk, stack and renderer.

A regularized Mahalanobis distance on the a*,b* plane is evaluated once
per cell of a 5/6/5 BGR cube. Lightness distinguishes a dark blue from a
pale cyan with similar chroma. White gains are folded into the cube index.
"""

from __future__ import annotations

from functools import lru_cache
import json
import os
import ctypes as C
import tempfile
import threading

from .cap_kernel import library

_native = library().r1_lab565
_native.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_void_p, C.c_void_p, C.c_void_p]
_native.restype = C.c_int
from pathlib import Path
from typing import Protocol

import cv2
import numpy as np

# Reference BGRs at several exposures, only used before on-site calibration.
_REF = {
    1: [(18, 19, 74), (15, 18, 133), (24, 20, 206), (40, 49, 240), (50, 20, 186), (35, 64, 230)],
    2: [(20, 101, 130), (15, 195, 219), (41, 221, 235), (65, 190, 235), (40, 162, 174)],
    3: [
        (73, 20, 10),
        (121, 30, 18),
        (200, 70, 18),
        (223, 49, 35),
        (194, 91, 32),
        (237, 117, 38),
        (177, 67, 50),
        (135, 42, 22),
        (194, 30, 30),
    ],
    4: [(23, 91, 27), (36, 120, 18), (56, 195, 81), (81, 187, 21), (118, 192, 51), (44, 156, 74)],
    5: [(20, 20, 20), (35, 36, 40), (48, 48, 47), (57, 56, 55), (66, 67, 70)],
    6: [
        (210, 180, 130),
        (238, 206, 115),
        (234, 206, 168),
        (195, 174, 150),
        (237, 194, 92),
        (220, 183, 86),
        (215, 196, 111),
        (182, 159, 110),
        (220, 181, 151),
        (238, 204, 52),
    ],
}
_LEVELS = np.array((31, 63, 31))
_STRIDES = np.array((1, 32, 2048))


class DetectorBackend(Protocol):
    """Backends return the same mutually exclusive uint8 ID map (0 = unknown)."""

    def labels(self, bgr: np.ndarray, *, normalize: bool = True) -> np.ndarray: ...


def white_gains(bgr):
    """90th percentile of bright near-white samples, bounded for clipped whites."""
    h, w = bgr.shape[:2]
    sample = bgr[:: max(1, h // 28), :: max(1, w // 36)].reshape(-1, 3)
    # Relative threshold retains an off-white field at 4 ms while ignoring
    # coloured material and the black ring strokes.
    bright = sample.max(axis=1)
    floor = max(20.0, min(130.0, 0.63 * float(np.percentile(bright, 88))))
    candidates = sample[
        (sample.min(axis=1) >= floor) & (np.ptp(sample, axis=1) <= np.minimum(82.0, bright * 0.32 + 1))
    ]
    if len(candidates) < max(20, len(sample) // 16):
        return np.ones(3)
    k = int(0.90 * (len(candidates) - 1))
    white = np.partition(candidates, k, axis=0)[k].astype(np.float64)
    # Only correct supported neutral backgrounds, leave uniformly blue targets alone.
    # The two 8-bit channels are quantized independently. At the warm
    # venue limit, 170/243 is a valid 0.70 white after rounding.
    if white.min() + 0.5 < 0.70 * (white.max() - 0.5):
        return np.ones(3)
    return np.clip(white.mean() / white, 0.79, 1.24)


def white_balance(bgr):
    gains = white_gains(bgr)
    if np.max(abs(gains - 1.0)) < 0.005:
        return bgr
    table = np.clip(np.arange(256)[:, None] * gains + 0.5, 0, 255).astype(np.uint8)
    return cv2.LUT(bgr, table.reshape(1, 256, 3))


def _lab(bgr):
    x = np.asarray(bgr, np.uint8).reshape(-1, 1, 3)
    result = cv2.cvtColor(x, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float32)
    result[:, 0] *= 100.0 / 255.0
    result[:, 1:] -= 128.0
    return result


@lru_cache(maxsize=1)
def _grid():
    idx = np.arange(65536, dtype=np.int32)[:, None]
    values = np.rint((idx // _STRIDES % (_LEVELS + 1)) * (255.0 / _LEVELS))
    return _lab(values)


def _distance(d, inv):
    return inv[0, 0] * d[:, 0] ** 2 + 2.0 * inv[0, 1] * d[:, 0] * d[:, 1] + inv[1, 1] * d[:, 1] ** 2


class LabClassifier:
    def __init__(self, doc=None):
        doc = doc or {}
        settings = doc.get("lab") or {}
        self.c_max = float(settings.get("C_max", 10.0))
        self.l_max = float(settings.get("L_max", 37.0))
        if not 1 < self.c_max <= 20 or not 1 < self.l_max <= 50:
            raise ValueError("invalid black Lab bounds")
        grid = _grid()
        l, a, b = grid.T
        chroma = np.hypot(a, b)
        winner = np.zeros(len(l), np.uint8)
        loss = np.full(len(l), np.inf, np.float32)
        for cid, values in _REF.items():
            site = (settings.get("samples_bgr") or {}).get(str(cid), [])
            lab = _lab(values)
            if len(site) >= 3:
                selected = _lab(site)
                # Shrink sparse estimates toward default, protecting unseen exposures.
                lab = np.vstack((lab, np.tile(selected, (max(1, 2 * len(lab) // len(selected)), 1))))
            uv = lab[:, 1:]
            mean = uv.mean(axis=0)
            cov = np.cov(uv.T) + np.eye(2) * (4.0 if cid == 5 else 24.0)
            score = _distance(grid[:, 1:] - mean, np.linalg.inv(cov).astype(np.float32))
            if cid in (3, 5):
                # Similar chroma on a dim blue cap and black ink. Fit the full
                # correlated L,a,b ellipsoid; variance floors regularize small sets.
                cov3 = np.cov(lab.T) + np.diag((65.0, 5.0, 5.0) if cid == 5 else (70.0, 24.0, 24.0))
                delta = grid - lab.mean(axis=0)
                score = np.einsum("ni,ij,nj->n", delta, np.linalg.inv(cov3).astype("f"), delta)
            if cid == 5:
                black_loss = score
                continue
            cyan_site = cid == 6 and len(site) >= 3 and float(np.median(_lab(site)[:, 1])) < -6.0
            if cid == 6:
                score += (np.maximum(0.0, 58.0 - l) / 9.0) ** 2 + (
                    np.maximum(0.0, chroma - 42.0) / 7.0
                ) ** 2
                # Cool LED shadows on white mat/turntable shift toward b* < 0 with
                # neutral/positive a* (-1..+2), whereas calibrated cyan/light-blue
                # material stays strongly on the negative-a* side (a* <= -3.5) even
                # under direct overhead ceiling glare (where chroma drops to ~7-11).
                if cyan_site:
                    score += (np.maximum(0.0, a + 3.0) / 1.0) ** 2
                else:
                    score += (np.maximum(0.0, a + 1.0) / 1.8) ** 2
            elif cid == 3:
                score += (np.maximum(0.0, l - 62.0) / 8.0) ** 2
            c_floor = 6.5 if cyan_site else (11.5 if cid == 6 else np.where(l > 60.0, 11.0, 9.0))
            valid = (
                (chroma >= c_floor) & (score < 13.0) & (score < loss) & (l > 1.5)
            )
            if cyan_site:
                valid &= (a <= -3.5) & (b <= -3.0)
            winner[valid] = cid
            loss[valid] = score[valid]
        black = (
            ((winner == 0) | ((winner == 3) & (black_loss < loss)))
            & (chroma < self.c_max)
            & (l < self.l_max)
            & (black_loss < 25.0)
        )
        winner[black], loss[black] = 5, black_loss[black] * 0.2
        # Online observations are separate local distributions. One cluster
        # can move without having to move the factory clusters of the other IDs.
        site_loss = np.full(len(grid), np.inf, dtype=np.float32)
        for key, rows in (settings.get("samples_bgr") or {}).items():
            if len(rows) < 3:
                continue
            values = _lab(rows)
            if not 1 <= int(key) <= 6:
                raise ValueError("颜色编号越界")
            m = np.median(values, axis=0)
            delta = grid - m
            inv = np.linalg.inv(np.cov(values.T) + np.diag([28.0, 14.0, 14.0])).astype("f")
            d = np.einsum("ni,ij,nj->n", delta, inv, delta)
            near = (d < 5.0) & (d < site_loss)
            if int(key) == 6 and m[1] < -6.0:
                near &= (a <= -3.5) & (b <= -3.0) & (chroma >= 6.5)
            winner[near] = int(key)
            loss[near] = site_loss[near] = d[near]
        self.table = winner
        self.confidence = np.where(winner, np.clip(1.0 - loss / 16.0, 0.03, 1.0), 0.0).astype(np.float32)

    @staticmethod
    def _lut(bgr, normalize):
        gains = white_gains(bgr) if normalize else 1.0
        idx = np.minimum(_LEVELS, np.rint(np.arange(256)[:, None] * gains * (_LEVELS / 255.0)))
        return np.ascontiguousarray((idx * _STRIDES).T, dtype=np.uint16)

    def labels(self, bgr, *, normalize=True):
        if bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3:
            raise ValueError("需要 uint8 BGR 图像")
        if bgr.strides[1:] != (3, 1) or not 0 < bgr.strides[0] < 1 << 30:
            bgr = np.ascontiguousarray(bgr)
        idx = self._lut(bgr, normalize)
        out = np.empty(bgr.shape[:2], np.uint8)
        if _native(
            bgr.ctypes.data,
            bgr.shape[1],
            bgr.shape[0],
            bgr.strides[0],
            idx.ctypes.data,
            self.table.ctypes.data,
            out.ctypes.data,
        ):
            raise ValueError("图像尺寸或跨度错误")
        return out

    def classify(self, bgr, *, normalize=False):
        a = np.asarray(bgr, np.uint8)
        b = a.reshape(-1, 3)
        idx = self._lut(a if a.ndim == 3 else b[:, None, :], normalize)
        keys = (idx[0, b[:, 0]] | idx[1, b[:, 1]] | idx[2, b[:, 2]]).reshape(a.shape[:-1])
        return self.table[keys], self.confidence[keys]


@lru_cache(maxsize=6)
def _cached(path, sig):
    return LabClassifier(json.loads(path.read_text(encoding="utf8")) if sig else {})


_ACTIVE_PATH = None


def configure(path=None):
    """Called once from VisionNode before any backend is constructed."""
    global _ACTIVE_PATH
    _ACTIVE_PATH = path
    return classifier(path)


def classifier(path=None):
    path = path or _ACTIVE_PATH
    root = Path(os.environ.get("R1_CONFIG_HOME") or Path.home() / ".config")
    f = Path(path).expanduser() if path else root / "r1_vision" / "color_calib.json"
    try:
        s = f.stat()
        sig = s.st_mtime_ns, s.st_ctime_ns, s.st_size, s.st_ino
    except FileNotFoundError:
        sig = None
    return _cached(f, sig)


def support(mask, halo):
    """Bounding box of nonzero evidence plus the full morphological support.

    Never crop colour classification or the floor flood check. Beyond this
    rectangle closing/opening cannot change a single original zero.
    """
    x, y, w, h = cv2.boundingRect(mask)
    if w == 0:
        return None
    return np.s_[max(0, y - halo) : y + h + halo, max(0, x - halo) : x + w + halo]


def fill_glints(mask, *, maximum_fraction=0.22):
    """Fill small enclosed specular holes, preserving open stripes and ink rings."""
    box = support(mask, 4)
    result = mask.copy()
    if box is None:
        return result
    out = cv2.morphologyEx(
        mask[box], cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    )
    contours, hierarchy = cv2.findContours(out, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is not None:
        for i, (_, _, _, outer) in enumerate(hierarchy[0]):
            if outer >= 0 and cv2.contourArea(contours[i]) < maximum_fraction * cv2.contourArea(
                contours[outer]
            ):
                cv2.drawContours(out, contours, i, 255, -1)
    result[box] = out
    return result


_calibration_lock = threading.RLock()


def calibration_path(path=None):
    root = Path(os.environ.get("R1_CONFIG_HOME") or Path.home() / ".config")
    return Path(path or _ACTIVE_PATH or root / "r1_vision/color_calib.json").expanduser()


def calib_rect(bgr, cid, rect, path=None):
    if type(cid) != int or not 1 <= cid <= 6 or bgr.dtype != np.uint8:
        raise ValueError("无效的颜色或图像")
    x, y, w, h = map(int, rect)
    if min(x, y) < 0 or min(w, h) < 5 or x + w > bgr.shape[1] or y + h > bgr.shape[0]:
        raise ValueError("标定框越界或过小")
    # Store in the same white-balanced colour domain as the running classifier.
    gains = white_gains(bgr)
    patch = bgr[y : y + h : max(1, h // 16), x : x + w : max(1, w // 16)].reshape(-1, 3)
    patch = np.clip(np.rint(patch * gains), 0, 255).astype("B")
    middle = np.median(patch, axis=0)
    error = np.linalg.norm(patch - middle, axis=1)
    if np.median(error) > 34.0:
        raise ValueError("取样区混色，请缩小标定框")
    selected = patch[error <= max(4.0, np.percentile(error, 75.0))]
    rows = selected[np.linspace(0, len(selected) - 1, min(36, len(selected))).astype(int)]
    dest = calibration_path(path)
    with _calibration_lock:
        doc = json.loads(dest.read_text("utf-8-sig")) if dest.exists() else {}
        samples = doc.setdefault("lab", {}).setdefault("samples_bgr", {})
        samples[str(cid)] = rows.tolist()
        candidate = LabClassifier(doc)
        actual = candidate.classify(middle)[0].item()
        if actual != cid:
            raise ValueError("样本与已有颜色冲突，未写入")
        dest.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=".lab-", dir=dest.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf8") as f:
                json.dump(doc, f, ensure_ascii=False, allow_nan=False, indent=2)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, dest)
        finally:
            Path(tmp).unlink(missing_ok=True)
        _cached.cache_clear()
        current = classifier(dest)
        return dict(
            color=cid,
            count=len(samples[str(cid)]),
            median_bgr=middle.tolist(),
            measured=int(current.classify(middle)[0]),
        )


def calib_auto(bgr, cid, center, radius, path=None):
    x, y = center
    half = round(float(radius) * 0.38)
    if half < 3:
        raise ValueError("顶圆太小")
    return calib_rect(bgr, cid, (round(x) - half, round(y) - half, 2 * half, 2 * half), path)
