import math
from pathlib import Path
import random
import statistics
import sys
import unittest

R1_VISION_ROOT = Path(__file__).resolve().parents[1]
if str(R1_VISION_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_VISION_ROOT))

from r1_vision.disk_detect import DiskHit  # noqa: E402
from r1_vision.kalman_2d import Kalman2D  # noqa: E402
from r1_vision.vision_node import (  # noqa: E402
    _Tracker,
    filter_material_overlay_hits,
)


def _hit(cid, cx, cy, r=70.0, *, stable=True, stable_frames=3):
    st = {
        "r_disc": r * 0.6,
        "chroma": 85.0,
        "hue": 60.0,
        "hstd": 1.0,
        "sat": 140.0,
        "val": 200.0,
        "cvs": 0.04,
        "cvv": 0.04,
        "margin": 0.92,
        "score": 0.90,
    }
    h = DiskHit(cid, cx, cy, r, st)
    h.stable = stable
    h.stable_frames = stable_frames
    return h


class KalmanAndOverlayTest(unittest.TestCase):
    def test_kalman_2d_smooths_stationary_jitter(self):
        rng = random.Random(42)
        kf = Kalman2D(500.0, 300.0, now=1.0)
        raw_xs, filt_xs = [], []
        t = 1.0
        for i in range(60):
            t += 1.0 / 30.0
            mx = 500.0 + rng.gauss(0.0, 3.0)
            my = 300.0 + rng.gauss(0.0, 3.0)
            sx, sy = kf.update(mx, my, now=t)
            if i >= 15:
                raw_xs.append(mx)
                filt_xs.append(sx)
        self.assertLess(abs(statistics.mean(filt_xs) - 500.0), 1.5)
        self.assertLess(statistics.stdev(filt_xs) * 2.0, statistics.stdev(raw_xs))

    def test_kalman_2d_tracks_constant_velocity(self):
        kf = Kalman2D(200.0, 400.0, now=0.0)
        t = 0.0
        dt = 1.0 / 30.0
        vx_true, vy_true = 180.0, -90.0
        for _ in range(35):
            t += dt
            mx = 200.0 + vx_true * t
            my = 400.0 + vy_true * t
            sx, sy = kf.update(mx, my, now=t)
        self.assertLess(math.hypot(sx - (200.0 + vx_true * t), sy - (400.0 + vy_true * t)), 8.0)
        self.assertGreater(kf.vx, 100.0)
        self.assertLess(kf.vy, -40.0)

    def test_tracker_kalman_suppresses_glitch_and_tracks_motion(self):
        tr = _Tracker(need=3, tol=55.0, miss_grace=2)
        h0 = _hit(4, 600.0, 360.0, r=72.0)
        tr.update([h0], now=10.0)

        # Single-frame >120px outlier must be held back
        h_bad = _hit(4, 820.0, 500.0, r=72.0)
        tr.update([h_bad], now=10.033)
        self.assertAlmostEqual(h_bad.center_x, 600.0, places=2)
        self.assertAlmostEqual(h_bad.center_y, 360.0, places=2)

        # Returning to steady target continues Kalman smoothing
        h1 = _hit(4, 603.0, 361.0, r=72.0)
        tr.update([h1], now=10.066)
        self.assertTrue(600.0 < h1.center_x < 603.0)
        self.assertTrue(360.0 < h1.center_y < 361.0)

    def test_filter_material_overlay_hits_and_default_overlay_rejected(self):
        hits = [
            _hit(4, 500.0, 300.0, stable=True, stable_frames=5),
            _hit(1, 700.0, 320.0, stable=False, stable_frames=2),
            _hit(2, 900.0, 400.0, stable=False, stable_frames=1),  # 1-frame flicker -> filtered
            _hit(0, 200.0, 200.0, stable=True, stable_frames=5),   # unknown color -> filtered
        ]
        filtered = filter_material_overlay_hits(hits, min_frames=2)
        self.assertEqual([h.color_id for h in filtered], [4, 1])

        node_src = (R1_VISION_ROOT / "r1_vision" / "vision_node.py").read_text(encoding="utf-8")
        self.assertIn("self.declare_parameter('overlay_rejected', False)", node_src)


if __name__ == "__main__":
    unittest.main()
