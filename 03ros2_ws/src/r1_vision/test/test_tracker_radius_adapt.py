import sys
from pathlib import Path
import unittest

R1_VISION_ROOT = Path(__file__).resolve().parents[1]
if str(R1_VISION_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_VISION_ROOT))

from r1_vision.disk_detect import DiskHit  # noqa: E402
from r1_vision.vision_node import _Tracker  # noqa: E402


def _make_hit(cid, cx, cy, r):
    st = {
        "r_disc": r * 0.6,
        "chroma": 80.0,
        "hue": 5.0,
        "hstd": 1.0,
        "sat": 150.0,
        "val": 200.0,
        "cvs": 0.05,
        "cvv": 0.05,
        "margin": 0.9,
        "score": 0.9,
    }
    return DiskHit(cid, cx, cy, r, st)


class TrackerRadiusAdaptTest(unittest.TestCase):
    def test_radius_growth_does_not_freeze_position(self):
        tr = _Tracker(need=2, tol=55.0, miss_grace=2)
        h1 = _make_hit(1, 1437.0, 776.0, 60.0)
        tr.update([h1], now=1.0)
        self.assertEqual((h1.center_x, h1.center_y, h1.radius), (1437.0, 776.0, 60.0))

        # Edge partial view suddenly exposes full cylinder (r: 60 -> 180)
        h2 = _make_hit(1, 1663.0, 147.0, 180.0)
        tr.update([h2], now=1.1)
        # First frame suppresses radius outlier
        self.assertEqual((h2.center_x, h2.center_y), (1437.0, 776.0))

        # Second consecutive frame adapts immediately instead of freezing permanently
        h3 = _make_hit(1, 1663.0, 147.0, 180.0)
        tr.update([h3], now=1.2)
        self.assertEqual(h3.center_x, 1663.0)
        self.assertEqual(h3.center_y, 147.0)
        self.assertEqual(h3.radius, 180.0)

    def test_radius_shrink_does_not_freeze_position(self):
        tr = _Tracker(need=2, tol=55.0, miss_grace=2)
        h1 = _make_hit(4, 1500.0, 350.0, 180.0)
        tr.update([h1], now=2.0)

        h2 = _make_hit(4, 1100.0, 500.0, 110.0)
        tr.update([h2], now=2.1)
        self.assertEqual((h2.center_x, h2.center_y), (1500.0, 350.0))

        h3 = _make_hit(4, 1100.0, 500.0, 110.0)
        tr.update([h3], now=2.2)
        self.assertEqual(h3.center_x, 1100.0)
        self.assertEqual(h3.center_y, 500.0)
        self.assertEqual(h3.radius, 110.0)

    def test_single_frame_radius_glitch_is_suppressed(self):
        tr = _Tracker(need=2, tol=55.0, miss_grace=2)
        h1 = _make_hit(2, 871.0, 747.0, 131.0)
        tr.update([h1], now=3.0)

        # Single-frame radius glitch
        h_glitch = _make_hit(2, 900.0, 760.0, 200.0)
        tr.update([h_glitch], now=3.1)
        self.assertEqual((h_glitch.center_x, h_glitch.center_y, h_glitch.radius), (871.0, 747.0, 131.0))

        # Returns to normal radius next frame -> never jumped to 900
        h_ok = _make_hit(2, 872.0, 747.0, 131.0)
        tr.update([h_ok], now=3.2)
        self.assertLessEqual(abs(h_ok.center_x - 871.65), 1.0)
        self.assertEqual(h_ok.radius, 131.0)


if __name__ == "__main__":
    unittest.main()
