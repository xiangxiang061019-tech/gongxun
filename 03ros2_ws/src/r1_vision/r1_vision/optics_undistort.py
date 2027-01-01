"""Shared point optics. ROS coordinates are native sensor pixels.

K,dist describe the raw camera. R levels the rays to a virtual nadir view
with square pixels. A known-height plane is a similarity only in that view.
No map is applied to a full frame on the detection path.
"""

from __future__ import annotations

from functools import lru_cache
import json
import math
import os
from pathlib import Path

import cv2
import numpy as np


def _matrix(value, shape):
    a = np.asarray(value, np.float64)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError("invalid camera matrix or dimensions")
    return a


def level_rotation(normal):
    """Downward normal in camera coordinates. Preserve the direction of image u."""
    z = _matrix(normal, (3,))
    if abs(z[2]) < 1e-9:
        raise ValueError("plane is edge-on")
    z = z * np.sign(z[2]) / np.linalg.norm(z)
    if z[2] < math.cos(math.radians(35.0)):
        raise ValueError("invalid downward camera pose")
    y = np.cross(z, [1.0, 0.0, 0.0])
    y /= np.linalg.norm(y)
    return np.array((np.cross(y, z), y, z))


class Optics:
    def __init__(self, K=None, dist=(), *, size=None, R=None):
        self.enabled = K is not None
        self.size = None
        if not self.enabled:
            if len(dist) or R is not None:
                raise ValueError("missing K")
            return
        self.K = _matrix(K, (3, 3)).copy()
        self.dist = np.asarray(dist, np.float64).reshape(-1)
        if not self.dist.size:
            self.dist = np.zeros(5)
        if self.dist.size not in (4, 5, 8, 12, 14) or not np.isfinite(self.dist).all():
            raise ValueError("invalid distortion vector")
        fx, fy = self.K[0, 0], self.K[1, 1]
        if (
            min(fx, fy) < 1
            or max(fx, fy) > 1e6
            or not 0.5 < fx / fy < 2
            or not np.allclose(self.K[[0, 1, 2, 2, 2], [1, 0, 0, 1, 2]], [0, 0, 0, 0, 1])
        ):
            raise ValueError("invalid pinhole intrinsics")
        self.R = np.eye(3) if R is None else _matrix(R, (3, 3)).copy()
        if (
            not np.allclose(self.R @ self.R.T, np.eye(3), atol=1e-7)
            or np.linalg.det(self.R) < 0.999999
            or self.R[2, 2] < 0.81
        ):
            raise ValueError("invalid leveling rotation")
        self.P = self.K.copy()
        self.P[1, 1] = fx
        self._inv = self.R.T @ np.linalg.inv(self.P)
        self.f = float(fx)
        self.c = complex(*self.K[:2, 2])
        if size is not None:
            if len(size) != 2 or any(type(x) is not int or not 0 < x <= 16384 for x in size):
                raise ValueError("invalid calibrated image size")
            self.size = tuple(size)
            if not all(0 <= x < n for x, n in zip(self.K[:2, 2], size)):
                raise ValueError("principal point outside frame")
        for a in (self.K, self.dist, self.R, self.P, self._inv):
            a.setflags(write=False)

    @classmethod
    def load(cls, doc):
        if doc is None:
            return IDENTITY
        if isinstance(doc, cls):
            return doc
        return _from_json(json.dumps(doc, sort_keys=True, allow_nan=False))

    def document(self):
        if not self.enabled:
            return None
        return dict(
            K=self.K.tolist(),
            dist=self.dist.tolist(),
            R=self.R.tolist(),
            size=list(self.size) if self.size else None,
        )

    def for_size(self, size):
        if not self.enabled or not self.size or tuple(size) == self.size:
            return self
        sx, sy = (n / base for n, base in zip(size, self.size))
        if abs(sx - sy) > 1.0e-5:
            raise ValueError("camera aspect ratio differs from calibration")
        K = self.K.copy()
        K[:2] *= sx
        K[:2, 2] += (sx - 1.0) / 2
        return Optics(K, self.dist, size=size, R=self.R)

    def points(self, uv):
        """Native to level, with sufficient iterations for wide angle edges."""
        a = np.asarray(uv, np.float64)
        if not self.enabled or not a.size:
            return a
        q = np.ascontiguousarray(a.reshape(-1, 1, 2))
        # An approximate inverse can change the selected reach interval even
        # if only a few microns separate a target from its analytic boundary.
        # OpenCV 5 moved the iteration criterion to undistortPoints itself.
        stop = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, 1.0e-11)
        if hasattr(cv2, "undistortPointsIter"):
            p = cv2.undistortPointsIter(q, self.K, self.dist, self.R, self.P, stop)
        elif cv2.getVersionMajor() >= 5:
            p = cv2.undistortPoints(q, self.K, self.dist, R=self.R, P=self.P, criteria=stop)
        else:
            p = cv2.undistortPoints(q, self.K, self.dist, R=self.R, P=self.P)
        if not np.isfinite(p).all():
            raise ValueError("invalid ray")
        return p.reshape(a.shape)

    def native(self, uv):
        a = np.asarray(uv, np.float64)
        if not self.enabled or not a.size:
            return a
        p = a.reshape(-1, 2)
        ray = p @ self._inv[:, :2].T + self._inv[:, 2]
        if np.any(ray[:, 2] < 0.02):
            raise ValueError("point outside downward field")
        # Avoid the N x 15 Jacobian allocation on the frequent five-coefficient path.
        if self.dist.size in (4, 5):
            x, y = ray[:, 0] / ray[:, 2], ray[:, 1] / ray[:, 2]
            r = x * x + y * y
            k1, k2, p1, p2 = self.dist[:4]
            k3 = self.dist[4] if self.dist.size == 5 else 0.0
            gain = 1.0 + r * (k1 + r * (k2 + r * k3))
            xy = np.empty_like(p)
            xy[:, 0] = (x * gain + 2 * p1 * x * y + p2 * (r + 2 * x * x)) * self.K[0, 0] + self.K[0, 2]
            xy[:, 1] = (y * gain + 2 * p2 * x * y + p1 * (r + 2 * y * y)) * self.K[1, 1] + self.K[1, 2]
        else:
            xy = cv2.projectPoints(ray, np.zeros(3), np.zeros(3), self.K, self.dist)[0]
        return xy.reshape(a.shape)

    def point(self, z):
        return complex(*self.points([z.real, z.imag])) if self.enabled else z

    def raw(self, z):
        return complex(*self.native([z.real, z.imag])) if self.enabled else z

    @lru_cache(maxsize=2)
    def maps(self, size):
        lens = self.for_size(size)
        if not lens.enabled:
            return None
        return cv2.initUndistortRectifyMap(lens.K, lens.dist, lens.R, lens.P, size, cv2.CV_16SC2)

    def remap(self, img):
        maps = self.maps(img.shape[1::-1])
        return img if maps is None else cv2.remap(img, *maps, cv2.INTER_LINEAR)


IDENTITY = Optics()


@lru_cache(maxsize=24)
def _from_json(value):
    doc = json.loads(value)
    if not isinstance(doc, dict) or doc.get("K") is None:
        raise ValueError("calibration must include K")
    return Optics(doc["K"], doc.get("dist", ()), R=doc.get("R"), size=doc.get("size"))


@lru_cache(maxsize=6)
def _cached(path, signature):
    return Optics.load(json.loads(path.read_text(encoding="utf8")))


def current(size=None, path=None):
    root = Path(os.environ.get("R1_CONFIG_HOME") or Path.home() / ".config")
    path = Path(path) if path else root / "r1_vision" / "camera_intrinsics.json"
    try:
        s = path.stat()
    except FileNotFoundError:
        return IDENTITY
    lens = _cached(path, (s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns))
    return lens if size is None else lens.for_size(tuple(size))


def undistort_points(uv, K=None, dist=()):
    return (current() if K is None else Optics(K, dist)).points(uv)


def planar_pose(xyz, uv, lens, *, max_rms=1.0):
    """Solve metric board-to-camera pose, rejecting folded and poor solutions."""
    lens = Optics.load(lens)
    obj = np.ascontiguousarray(xyz, np.float64).reshape(-1, 3)
    img = np.ascontiguousarray(uv, np.float64).reshape(-1, 2)
    if (
        not lens.enabled
        or len(obj) != len(img)
        or len(obj) < 4
        or not np.isfinite(obj).all()
        or not np.isfinite(img).all()
        or np.linalg.matrix_rank(obj - obj.mean(axis=0)) != 2
        or np.ptp(obj[:, 2]) > 1.0e-6
    ):
        raise ValueError("need non-collinear planar fiducials and calibrated K")
    ok, r, t = cv2.solvePnP(obj, img, lens.K, lens.dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("PnP failed")
    rot = cv2.Rodrigues(r)[0]
    residual = cv2.projectPoints(obj, r, t, lens.K, lens.dist)[0].reshape(-1, 2) - img
    rms = np.sqrt(np.mean(np.sum(residual**2, axis=1)))
    if not ok or not 0.0 <= rms <= max_rms or np.min((obj @ rot.T + t.ravel())[:, 2]) <= 0:
        raise ValueError("invalid PnP / excessive error")
    normal = rot[:, 2]
    fitted = Optics(lens.K, lens.dist, size=lens.size, R=level_rotation(normal))
    return fitted, dict(
        rotation=rot.tolist(),
        translation_mm=t.ravel().tolist(),
        height_mm=abs(float(normal @ t.ravel())),
        rms_px=float(rms),
    )


def board_corners(image, dimensions, step_mm, *, charuco=None):
    """Inner-corner count for chessboard, square count for ChArUco."""
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    nx, ny = dimensions
    if min(nx, ny) < 3 or not math.isfinite(step_mm) or step_mm <= 0:
        raise ValueError("board geometry")
    if charuco is None:
        ok, corners = cv2.findChessboardCorners(gray, (nx, ny))
        if not ok:
            return None
        refined = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), (3, 40, 0.001))
        obj = np.zeros((nx * ny, 3), np.float32)
        obj[:, :2] = np.mgrid[:nx, :ny].T.reshape(-1, 2) * step_mm
        return obj, refined.reshape(-1, 2)
    if not math.isfinite(charuco) or not 0.0 < charuco < step_mm:
        raise ValueError("invalid marker length")
    if not hasattr(cv2, "aruco"):
        raise ValueError("ChArUco requires OpenCV aruco")
    ar = cv2.aruco
    dictionary = ar.getPredefinedDictionary(ar.DICT_4X4_100)
    if hasattr(ar, "CharucoDetector"):
        board = ar.CharucoBoard((nx, ny), step_mm, charuco, dictionary)
        points, ids, _, _ = ar.CharucoDetector(board).detectBoard(gray)
        obj = board.getChessboardCorners()
    else:
        board = ar.CharucoBoard_create(nx, ny, step_mm, charuco, dictionary)
        markers, marker_ids, _ = ar.detectMarkers(gray, dictionary)
        if marker_ids is None:
            return None
        _, points, ids = ar.interpolateCornersCharuco(markers, marker_ids, gray, board)
        obj = board.chessboardCorners
    if ids is None or len(ids) < 6:
        return None
    return obj[ids.ravel()], points.reshape(-1, 2)


def calibrate_intrinsics(views, size, *, max_rms=0.65):
    """Views are independently measured (xyz_mm, native_uv) pairs."""
    if len(views) < 6:
        raise ValueError("need six or more different calibration views")
    obj, img = zip(*views)
    unique = set()
    for xyz, uv in views:
        p = np.ascontiguousarray(xyz, np.float32)
        q = np.ascontiguousarray(uv, np.float32)
        if (
            p.shape != (len(p), 3)
            or q.shape != (len(p), 2)
            or len(p) < 6
            or not np.isfinite(p).all()
            or not np.isfinite(q).all()
            or np.ptp(p[:, 2]) > 1.0e-5
            or np.linalg.matrix_rank(p - p.mean(axis=0)) != 2
            or np.linalg.matrix_rank(q - q.mean(axis=0)) != 2
        ):
            raise ValueError("invalid board correspondences")
        unique.add((p.tobytes(), q.tobytes()))
    if len(unique) < 6:
        raise ValueError("need six distinct calibration views")
    rms, K, dist, _, _ = cv2.calibrateCamera(
        [np.asarray(x, np.float32) for x in obj],
        [np.asarray(x, np.float32) for x in img],
        tuple(size),
        None,
        None,
        flags=cv2.CALIB_FIX_K3,
    )
    if not 0.0 <= rms <= max_rms:
        raise ValueError("intrinsics RMS too high")
    return Optics(K, dist, size=size), float(rms)
