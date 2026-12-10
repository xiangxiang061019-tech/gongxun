import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

R1_UI_ROOT = Path(__file__).resolve().parents[1]
R1_MISSION_ROOT = Path(__file__).resolve().parents[2] / "r1_mission"
for p in (R1_UI_ROOT, R1_MISSION_ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from r1_mission.calibrate_ring_station import compute_ring_affine  # noqa: E402
from r1_mission.drive_plan import Pose  # noqa: E402
from r1_ui.ring_calib_session import RingCalibSession, normalize_vision_root  # noqa: E402


def _make_sample(centers, yaw_deg=0.0, jitter_px=0.35, confidence=0.98):
    return {
        "centers_px": [tuple(pt) for pt in centers],
        "yaw_deg": float(yaw_deg),
        "jitter_px": float(jitter_px),
        "confidence": float(confidence),
        "calibrated": False,
    }


def _vision_centers_for_disp(ref_centers, affine_2x2, m_true, disp):
    """Given body disp=(dx, dy, dyaw), invert u = M @ e to produce synthetic ring centers & yaw."""
    # Invert simple linear mapping u = -disp = M @ e -> solve e = M^{-1} @ u
    # Using det of M_xy (we test orthogonal xy + decoupled yaw).
    u = (-disp[0], -disp[1], -disp[2])
    a, b = m_true[0][0], m_true[0][1]
    c, d = m_true[1][0], m_true[1][1]
    det = a * d - b * c
    ex = (d * u[0] - b * u[1]) / det
    ey = (-c * u[0] + a * u[1]) / det
    eyaw = u[2] / m_true[2][2]
    # affine maps (du, dv) -> (ex, ey); invert 2x2 affine S = A^{-1}
    a00, a01 = affine_2x2[0]
    a10, a11 = affine_2x2[1]
    adet = a00 * a11 - a01 * a10
    du = (a11 * ex - a01 * ey) / adet
    dv = (-a10 * ex + a00 * ey) / adet
    shifted = [(pt[0] + du, pt[1] + dv) for pt in ref_centers]
    return shifted, eyaw


class RingCalibSessionTest(unittest.TestCase):
    def test_normalize_vision_root(self):
        self.assertEqual(
            normalize_vision_root("http://127.0.0.1:8091/api/v3"),
            "http://127.0.0.1:8091",
        )
        self.assertEqual(
            normalize_vision_root("http://127.0.0.1:8091/api/v3/"),
            "http://127.0.0.1:8091",
        )
        self.assertEqual(
            normalize_vision_root("http://localhost:8091/"),
            "http://localhost:8091",
        )
        self.assertEqual(normalize_vision_root(""), "http://127.0.0.1:8091")

    def test_quick_calibrate_preserves_existing_matrix_and_reloads(self):
        with tempfile.TemporaryDirectory() as td:
            ring_path = Path(td) / "ring_station.json"
            align_path = Path(td) / "station_align.json"
            align_path.write_text(
                json.dumps(
                    {
                        "rings": {
                            "chassis_image_to_motion": [
                                [0.0, 1.0, 0.0],
                                [-1.0, 0.0, 0.0],
                                [0.0, 0.0, -1.0],
                            ]
                        }
                    }
                ),
                encoding="utf-8",
            )
            reloaded_urls = []
            centers = [(340.0, 360.0), (640.0, 360.0), (940.0, 360.0)]
            sess = RingCalibSession(
                "http://127.0.0.1:8091/api/v3",
                ring_station_path=ring_path,
                station_align_path=align_path,
                sampler=lambda url, samples=5, timeout_s=8.0: _make_sample(centers, yaw_deg=-1.25),
                reloader=lambda url: (reloaded_urls.append(url) or True, "ok"),
            )
            res = sess.quick_calibrate(spacing_mm=150.0, samples=3)
            self.assertTrue(res["ok"])
            self.assertTrue(res["reloaded"])
            self.assertTrue(res["preserved_matrix"])
            self.assertEqual(reloaded_urls, ["http://127.0.0.1:8091"])
            self.assertAlmostEqual(res["px_per_mm"], 2.0, places=5)

            doc = json.loads(ring_path.read_text(encoding="utf-8"))
            self.assertEqual(
                doc["correction_calibration"]["chassis_image_to_motion"],
                [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
            )

    def test_full_odom_4step_solve_and_verify(self):
        with tempfile.TemporaryDirectory() as td:
            ring_path = Path(td) / "ring_station.json"
            align_path = Path(td) / "station_align.json"

            ref_centers = [(340.0, 360.0), (640.0, 360.0), (940.0, 360.0)]
            ref_yaw = 2.0
            affine, _ = compute_ring_affine(ref_centers, spacing_mm=150.0)
            m_true = [
                [0.0, 1.0, 0.0],
                [-1.0, 0.0, 0.0],
                [0.0, 0.0, -1.0],
            ]

            state = {
                "pose": Pose(1.0, 0.5, math.radians(90.0)),
                "sample": _make_sample(ref_centers, yaw_deg=ref_yaw),
            }
            sess = RingCalibSession(
                "http://127.0.0.1:8091/api/v3",
                pose_provider=lambda: state["pose"],
                ring_station_path=ring_path,
                station_align_path=align_path,
                sampler=lambda url, samples=5, timeout_s=8.0: state["sample"],
                reloader=lambda url: (True, "reloaded"),
            )

            with self.assertRaises(RuntimeError):
                sess.verify()

            r0 = sess.capture_step("ref", spacing_mm=150.0)
            self.assertEqual(r0["step"], "ref")
            self.assertFalse(sess.status()["session"]["ready_to_solve"])

            # Tiny odom nudge must be rejected.
            state["pose"] = Pose(1.001, 0.5, math.radians(90.0))
            with self.assertRaises(RuntimeError):
                sess.capture_step("x")

            # Robot heading is +90 deg world; +X body moves +Y world.
            steps = [
                ("x", (30.0, 0.0, 0.0), Pose(1.0, 0.530, math.radians(90.0))),
                ("y", (0.0, 28.0, 0.0), Pose(0.972, 0.500, math.radians(90.0))),
                ("yaw", (0.0, 0.0, 8.0), Pose(1.0, 0.500, math.radians(98.0))),
            ]
            for name, disp, next_pose in steps:
                centers_k, dyaw = _vision_centers_for_disp(ref_centers, affine, m_true, disp)
                state["pose"] = next_pose
                state["sample"] = _make_sample(centers_k, yaw_deg=ref_yaw + dyaw)
                cap = sess.capture_step(name)
                self.assertEqual(cap["source"], "odom")

            self.assertTrue(sess.status()["session"]["ready_to_solve"])
            solved = sess.solve_and_save()
            self.assertTrue(solved["ok"])
            self.assertLess(solved["metrics"]["rms_xy_mm"], 1e-3)
            for r in range(3):
                for c in range(3):
                    self.assertAlmostEqual(solved["matrix"][r][c], m_true[r][c], places=4)

            # Verify live static error -> safe chassis command without moving motors.
            test_centers, test_dyaw = _vision_centers_for_disp(
                ref_centers, affine, m_true, (20.0, -10.0, 0.0)
            )
            state["sample"] = _make_sample(test_centers, yaw_deg=ref_yaw + test_dyaw)
            ver = sess.verify()
            self.assertTrue(ver["ok"])
            # Body displaced (+20mm forward, -10mm right) => correction cmd should be vx < 0, vy > 0
            self.assertLess(ver["cmd_vx_mps"], 0.0)
            self.assertGreater(ver["cmd_vy_mps"], 0.0)
            self.assertAlmostEqual(ver["pos_err_mm"], math.hypot(20.0, 10.0), places=2)

            sess.reset()
            self.assertFalse(sess.status()["session"]["ready_to_solve"])

    def test_manual_mode_and_validation_guards(self):
        with tempfile.TemporaryDirectory() as td:
            ring_path = Path(td) / "ring_station.json"
            align_path = Path(td) / "station_align.json"
            ref_centers = [(340.0, 360.0), (640.0, 360.0), (940.0, 360.0)]
            affine, _ = compute_ring_affine(ref_centers, spacing_mm=150.0)
            m_true = [[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]]
            current = {"sample": _make_sample(ref_centers, yaw_deg=0.0)}

            sess = RingCalibSession(
                "http://127.0.0.1:8091",
                pose_provider=lambda: None,
                ring_station_path=ring_path,
                station_align_path=align_path,
                sampler=lambda url, samples=5, timeout_s=8.0: current["sample"],
                reloader=lambda url: (False, "connection refused"),
            )

            sess.capture_step("ref", spacing_mm=150.0)
            # Without odom and without manual_disp -> clear error.
            with self.assertRaises(RuntimeError):
                sess.capture_step("x")

            for name, disp in (("x", (30.0, 0.0, 0.0)), ("y", (0.0, 30.0, 0.0)), ("yaw", (0.0, 0.0, 8.0))):
                ck, dy = _vision_centers_for_disp(ref_centers, affine, m_true, disp)
                current["sample"] = _make_sample(ck, yaw_deg=dy)
                res = sess.capture_step(name, manual_disp=disp)
                self.assertEqual(res["source"], "manual")

            solved = sess.solve_and_save()
            self.assertFalse(solved["reloaded"])
            self.assertEqual(solved["reload_msg"], "connection refused")
            for r in range(3):
                for c in range(3):
                    self.assertAlmostEqual(solved["matrix"][r][c], m_true[r][c], places=4)


if __name__ == "__main__":
    unittest.main()
