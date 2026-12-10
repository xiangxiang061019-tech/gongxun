import sys
from pathlib import Path
import unittest

R1_VISION_ROOT = Path(__file__).resolve().parents[1]
if str(R1_VISION_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_VISION_ROOT))

from r1_vision.vision_mode import VISION_MODES, compute_mode_flags, normalize_vision_mode


class VisionModeTest(unittest.TestCase):
    def test_aliases_normalize(self):
        self.assertEqual(normalize_vision_mode("idle"), "idle")
        self.assertEqual(normalize_vision_mode("0x01"), "idle")
        self.assertEqual(normalize_vision_mode("pickup"), "material_pickup")
        self.assertEqual(normalize_vision_mode("0x02"), "material_pickup")
        self.assertEqual(normalize_vision_mode("rings"), "ring_station")
        self.assertEqual(normalize_vision_mode("0x03"), "ring_station")
        self.assertEqual(normalize_vision_mode("stacked"), "ring_stacking")
        self.assertEqual(normalize_vision_mode("0x04"), "ring_stacking")
        self.assertEqual(normalize_vision_mode("turntable"), "turntable")
        self.assertEqual(normalize_vision_mode("0x05"), "turntable")
        self.assertEqual(normalize_vision_mode(""), "default")
        with self.assertRaises(ValueError):
            normalize_vision_mode("nonexistent_mode")

    def test_mutual_exclusion_and_default_restore(self):
        defaults = {
            "materials": True,
            "rings": True,
            "turntable": False,
            "pickup": False,
            "stacked": False,
            "turntable_every": 3,
            "pickup_every": 3,
            "stacked_every": 3,
        }
        for mode in VISION_MODES:
            flags = compute_mode_flags(mode, defaults)
            self.assertEqual(flags["mode"], mode)

        t = compute_mode_flags("turntable", defaults)
        self.assertTrue(t["turntable"])
        self.assertEqual(t["turntable_every"], 1)
        self.assertFalse(t["materials"] or t["pickup"] or t["rings"] or t["stacked"])

        p = compute_mode_flags("material_pickup", defaults)
        self.assertTrue(p["materials"] and p["pickup"])
        self.assertEqual(p["pickup_every"], 1)
        self.assertFalse(p["turntable"] or p["rings"] or p["stacked"])

        r = compute_mode_flags("ring_station", defaults)
        self.assertTrue(r["rings"])
        self.assertFalse(r["materials"] or r["turntable"] or r["pickup"] or r["stacked"])

        s = compute_mode_flags("ring_stacking", defaults)
        self.assertTrue(s["stacked"])
        self.assertFalse(s["materials"] or s["turntable"] or s["pickup"] or s["rings"])

        restored = compute_mode_flags("default", defaults)
        self.assertTrue(restored["materials"] and restored["rings"])
        self.assertFalse(restored["turntable"] or restored["pickup"] or restored["stacked"])
        self.assertEqual(restored["turntable_every"], 3)


if __name__ == "__main__":
    unittest.main()
