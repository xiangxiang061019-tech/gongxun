import sys
from pathlib import Path
import unittest

import cv2
import numpy as np

R1_VISION_ROOT = Path(__file__).resolve().parents[1]
if str(R1_VISION_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_VISION_ROOT))

from r1_vision import disk_detect  # noqa: E402


class DiskDetectBlackTest(unittest.TestCase):
    def setUp(self):
        self.cfg = disk_detect.DiskCfg(
            chroma_min=38.6,
            chroma_black_max=29.8,
            sat_blue_min=118.2,
        )

    def test_uniform_black_cylinder_on_white_turntable_detected(self):
        img = np.full((1080, 1920, 3), 215, dtype=np.uint8)
        cv2.circle(img, (640, 540), 82, (38, 38, 40), -1)
        kept = disk_detect.scan(img, self.cfg)
        black_hits = [h for h in kept if h.color_id == 5]
        self.assertEqual(len(black_hits), 1)
        self.assertAlmostEqual(black_hits[0].center_x, 640.0, delta=6.0)
        self.assertAlmostEqual(black_hits[0].center_y, 540.0, delta=6.0)

    def test_mecanum_wheel_corner_and_striped_dark_rejected(self):
        img = np.full((1080, 1920, 3), 200, dtype=np.uint8)
        # Simulated chassis corner + mecanum wheel with bright specular/gap stripes
        img[800:1080, 1620:1920] = (30, 30, 30)
        cv2.circle(img, (1760, 920), 105, (28, 28, 28), -1)
        for dy in range(-75, 80, 25):
            cv2.line(img, (1675, 920 + dy), (1845, 920 + dy), (195, 195, 195), 9)

        # Second striped wheel candidate fully in frame adjacent to dark chassis edge
        img[700:1020, 1340:1520] = (32, 32, 32)
        cv2.circle(img, (1300, 820), 85, (28, 28, 28), -1)
        for dx in range(-55, 65, 24):
            cv2.line(img, (1300 + dx, 755), (1300 + dx, 885), (190, 190, 190), 8)

        kept = disk_detect.scan(img, self.cfg)
        self.assertEqual([h for h in kept if h.color_id == 5], [])

    def test_live_like_mecanum_wheel_moderate_cvv_rejected(self):
        img = np.full((1080, 1920, 3), 185, dtype=np.uint8)
        # Chassis shadow below/left of wheel touching outer ring
        img[880:1080, 920:1320] = (45, 45, 45)
        cv2.circle(img, (1180, 835), 115, (28, 28, 28), -1)
        # Moderate-contrast wheel roller treads (cvv ~ 0.45-0.55)
        for off in (-60, -20, 20, 60):
            cv2.ellipse(img, (1180 + off, 835), (16, 75), 12, 0, 360, (78, 78, 78), -1)
        kept = disk_detect.scan(img, self.cfg)
        self.assertEqual([h for h in kept if h.color_id == 5], [])

    def test_metal_top_black_body_cylinder_preserved(self):
        img = np.full((1080, 1920, 3), 210, dtype=np.uint8)
        # Outer black cylinder body visible around rim + brushed metal top face
        cv2.circle(img, (960, 520), 94, (30, 30, 30), -1)
        cv2.circle(img, (960, 520), 74, (115, 130, 135), -1)
        kept = disk_detect.scan(img, self.cfg)
        black_hits = [h for h in kept if h.color_id == 5]
        self.assertTrue(black_hits, f"expected metal-top black hit, got kept={kept}")

    def test_hsv_contour_colors_moments_and_largest_only(self):
        self.assertEqual(self.cfg.detect_mode, "hsv_contour")
        img = np.full((1080, 1920, 3), 215, dtype=np.uint8)
        # Larger red cylinder & smaller red blob -> only largest red retained
        cv2.circle(img, (400, 420), 75, (25, 25, 220), -1)
        cv2.circle(img, (400, 820), 46, (25, 25, 220), -1)
        # Yellow, green, deep blue, light blue
        cv2.circle(img, (900, 350), 72, (35, 210, 225), -1)
        cv2.circle(img, (1350, 360), 70, (60, 190, 65), -1)
        cv2.circle(img, (900, 760), 68, (215, 70, 20), -1)
        cv2.circle(img, (1400, 760), 68, (210, 180, 130), -1)

        kept = disk_detect.scan(img, self.cfg)
        by_cid = {h.color_id: h for h in kept}
        self.assertEqual(set(by_cid.keys()), {1, 2, 3, 4, 6})
        self.assertAlmostEqual(by_cid[1].center_x, 400.0, delta=3.0)
        self.assertAlmostEqual(by_cid[1].center_y, 420.0, delta=3.0)
        self.assertAlmostEqual(by_cid[2].center_x, 900.0, delta=3.0)
        self.assertAlmostEqual(by_cid[4].center_x, 1350.0, delta=3.0)


if __name__ == "__main__":
    unittest.main()
