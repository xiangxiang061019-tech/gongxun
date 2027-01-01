"""Sensor geometry and independent 120 degree rest-to-rest onset from the accepted holdout."""

import ctypes as ct
import math
import os
import numpy as np
import cv2

H, F = 373.62, 373.62 * 2.835
COLORS = ((28, 28, 28), (81, 20, 9), (215, 185, 121), (25, 23, 192), (22, 123, 27), (18, 182, 209))
IDS = (5, 3, 6, 1, 4, 2)


class Sensor:
    """Forward project a Ø30/50 frustum independently of the estimator."""

    def __init__(self, index, fps, raw_z, h_eff, quality=94):
        self.index = index
        self.fps = fps
        self.size = (1280, 720) if fps == 60 else (1920, 1080)
        self.delivery = 0.005 if fps == 60 else 0.008
        self.orbit = 210.0 * (H - raw_z + 6.0 - h_eff) / F
        self.effective = raw_z - 6.0 + h_eff
        self.raw = raw_z
        self.quality = quality
        self.color = IDS[index % 6]
        self.sign = 1.0 if index % 2 else -1.0
        self.rng = np.random.default_rng(932100 + index)
        self.start = math.inf
        self.phase = (index * 2.391) % math.tau
        self.side = np.array(COLORS[index % 6], np.float32)
        w, h = self.size
        self.frame = np.full((h, w, 3), 237, np.uint8)
        self.scale = w / 1920
        self.f = F * self.scale
        self.u = 960.0 * self.scale + (0.5 * self.scale - 0.5)
        self.v = 540.0 * self.scale + (0.5 * self.scale - 0.5)
        r = int(128 * self.scale) + 8
        y = round(self.v + 0.102 * self.f)
        x = round(self.u)
        self.roi = self.frame[y - r : y + r, x - r : x + r]
        self.y, self.x = np.indices(self.roi.shape[:2], dtype=np.float32)
        self.y += y - r - self.v
        self.x += x - r - self.u

    def position(self, exposure):
        # Smooth rest-to-rest motion of exactly one index. The phase is
        # defined at the exposure centre, including the full shutter wait.
        s = min(1.0, max(0.0, (exposure - self.start) / 0.55))
        a = self.sign * math.tau / 3.0 * s * s * (3.0 - 2.0 * s)
        return self.orbit * math.sin(a), 20.0 - self.orbit * (1.0 - math.cos(a))

    def radiance(self, ts, z, noise):
        dx, dy = self.position(ts)
        depth = H + z - 134.0 - (self.raw - 6.0) - 60.0
        k = self.f / depth
        b = self.f / (depth + 60.0)
        x = self.x - dx * k
        y = self.y - dy * k
        top = cv2.magnitude(x, y)
        base = cv2.magnitude(self.x - dx * b, self.y - dy * b)
        side = 1.0 - 0.52 * np.clip((top - 15.0 * k) * 0.53 + 0.5, 0.0, 1.0)
        edge = np.clip((base - 25.0 * b) * 0.57 + 0.5, 0.0, 1.0)
        # Vertical specular streaks, smooth central glint and compression
        # blocks. No detector outputs or predicted poses enter this image.
        line = np.cos(6.0 * cv2.phase(x, y) + self.phase) > 0.995
        side[line & (side < 0.6)] = 1.65
        pixels = np.empty(self.roi.shape, np.float32) if noise is None else self.roi
        if noise is None:
            noise = 0.0
        for i, val in enumerate(self.side):
            pixels[..., i] = np.clip(
                val * side * (1.0 - edge) + 237.0 * edge + noise + (0.5 if pixels is self.roi else 0.0),
                0.0,
                255.0,
            )
        pixels[line & (side > 1.4)] = 229
        pixels[(x - 0.13 * 15.0 * k) ** 2 + (y + 0.31 * 15.0 * k) ** 2 < (0.105 * 15.0 * k) ** 2] = 241
        return pixels

    def jpeg(self, ts, z, *, descent=None):
        noise = self.rng.standard_normal(self.roi.shape[:2], dtype=np.float32) * 0.8
        if descent is None:
            self.radiance(ts, z, noise)
        else:
            # Five midpoints over a 4 ms shutter, including vertical
            # motion. Add read noise once, after integration, before JPEG.
            light = np.zeros(self.roi.shape, np.float32)
            for dt in (-0.0016, -0.0008, 0.0, 0.0008, 0.0016):
                light += self.radiance(ts + dt, descent(max(0.0, ts + dt)), None)
            self.roi[:] = np.clip(light * 0.2 + noise[..., None] + 0.5, 0.0, 255.0)
        cv2.GaussianBlur(self.roi, (5, 5), 0.78, dst=self.roi)
        ok, encoded = cv2.imencode(".jpg", self.frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        assert ok
        return encoded


class Curve(ct.Structure):
    _fields_ = [("data", ct.c_float * 15)]


class Ref(ct.Structure):
    _fields_ = [("p", ct.c_float), ("v", ct.c_float), ("a", ct.c_float), ("j", ct.c_float)]


def vertical(raw, speed=400.0):
    lib = ct.CDLL(os.path.abspath(os.environ["RK_RIG_LIB"]))
    lib.arm_short_drop.argtypes = [ct.POINTER(Curve), ct.c_float, ct.c_float, ct.c_float]
    lib.arm_short_drop.restype = ct.c_bool
    lib.arm_scurve_at.argtypes = [ct.POINTER(Curve), ct.c_float]
    lib.arm_scurve_at.restype = Ref
    curve = Curve()
    assert lib.arm_short_drop(curve, raw + 18.0, raw, speed)
    duration = curve.data[2]
    return duration, lambda t: float(lib.arm_scurve_at(curve, t).p)


def fixture(index, cid, sign, raw):
    s = Sensor(index, 60, raw, 20.0 + 22.0 * ((index * 37) % 100) / 99.0)
    s.color = cid
    s.sign = sign
    s.side = np.array(COLORS[IDS.index(cid)], np.float32)
    return s
