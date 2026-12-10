import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

R1_MISSION_ROOT = Path(__file__).resolve().parents[1]
if str(R1_MISSION_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_MISSION_ROOT))

from r1_mission.calibrate_ring_station import (
    atomic_write_json,
    body_displacement_mm_deg,
    build_ring_station_doc,
    compute_ring_affine,
    ring_vision_error,
    save_station_align_matrix,
    solve_chassis_image_to_motion,
)
from r1_mission.drive_plan import Pose
from r1_mission.visual_align import StationAlignConfig, load_align_config, save_align_config


class RingCalibrationMathTest(unittest.TestCase):
    def test_compute_ring_affine_exact_inverse_across_orientations(self):
        spacing = 150.0
        px_per_mm = 1.65
        for tilt_deg in (0.0, 25.0, -90.0):
            rad = math.radians(tilt_deg)
            ux, uy = math.cos(rad), math.sin(rad)
            vx, vy = uy, -ux  # station +Y (90 deg CCW in right-handed station, i.e. image-up at 0 deg)
            mid = (640.0, 360.0)
            c_left = (mid[0] - spacing * px_per_mm * ux, mid[1] - spacing * px_per_mm * uy)
            c_right = (mid[0] + spacing * px_per_mm * ux, mid[1] + spacing * px_per_mm * uy)

            # Note: compute_ring_affine sorts by X; at -90 deg c_left/c_right share X, so test -80 deg for 3rd case or pass -80 deg
            if abs(tilt_deg + 90.0) < 1e-6:
                # Explicitly test near-vertical orientation (-80 deg) where X ordering is well-defined
                rad = math.radians(-80.0)
                ux, uy = math.cos(rad), math.sin(rad)
                vx, vy = uy, -ux
                c_left = (mid[0] - spacing * px_per_mm * ux, mid[1] - spacing * px_per_mm * uy)
                c_right = (mid[0] + spacing * px_per_mm * ux, mid[1] + spacing * px_per_mm * uy)

            a, scale = compute_ring_affine((c_right, mid, c_left), spacing_mm=spacing)
            self.assertAlmostEqual(scale, px_per_mm, places=5)

            dx_px = c_right[0] - c_left[0]
            dy_px = c_right[1] - c_left[1]
            # Must map span vector back to (+300.0 mm, 0.0 mm)
            mx = a[0][0] * dx_px + a[0][1] * dy_px
            my = a[1][0] * dx_px + a[1][1] * dy_px
            self.assertAlmostEqual(mx, 2.0 * spacing, places=5)
            self.assertAlmostEqual(my, 0.0, places=5)

            # 1 mm along station +Y in image pixels is (px_per_mm * vx, px_per_mm * vy) -> maps to (0.0, 1.0)
            py_px_x = px_per_mm * vx
            py_px_y = px_per_mm * vy
            nx = a[0][0] * py_px_x + a[0][1] * py_px_y
            ny = a[1][0] * py_px_x + a[1][1] * py_px_y
            self.assertAlmostEqual(nx, 0.0, places=5)
            self.assertAlmostEqual(ny, 1.0, places=5)

    def test_solve_chassis_image_to_motion_rotated_anisotropic_lever_arm(self):
        # Reference rings: 90 deg mounted camera (station +X along image +Y, so rotated 90 deg)
        # Anisotropic foreshortening: Y pixels compressed by 1 / 1.2 in station coordinates
        # Camera lever arm relative to base_link: (120 mm forward, 30 mm left)
        px_per_mm = 2.0
        ref_centers = ((440.0, 210.0), (640.0, 210.0), (840.0, 210.0))
        ref_yaw = 0.0
        affine, _ = compute_ring_affine(ref_centers, spacing_mm=150.0)

        # True linear camera model:
        # Chassis body move (dx_b, dy_b, dyaw_deg) shifts camera-observed center on rings by:
        #   cam_dx = dx_b - lever_y * rad(dyaw_deg)
        #   cam_dy = dy_b + lever_x * rad(dyaw_deg)
        # Camera rotated +90 deg relative to base_link, plus 1.2x Y foreshortening mismatch:
        #   du_px = -px_per_mm * cam_dy
        #   dv_px =  px_per_mm * cam_dx / 1.2
        lever_x_mm = 120.0
        lever_y_mm = 30.0
        y_stretch = 1.2

        def synth_obs(disp_body):
            dx_b, dy_b, dyaw_deg = disp_body
            dyaw_rad = math.radians(dyaw_deg)
            cam_dx = dx_b - lever_y_mm * dyaw_rad
            cam_dy = dy_b + lever_x_mm * dyaw_rad
            du = -px_per_mm * cam_dy
            dv = (px_per_mm / y_stretch) * cam_dx
            centers = [(c[0] + du, c[1] + dv) for c in ref_centers]
            return centers, ref_yaw - dyaw_deg

        nudges = [
            (30.0, 0.0, 0.0),
            (0.0, 30.0, 0.0),
            (0.0, 0.0, 8.0),
        ]
        samples = [(*synth_obs(d), d) for d in nudges]
        m, metrics = solve_chassis_image_to_motion(ref_centers, ref_yaw, affine, samples)

        self.assertEqual(metrics["sample_count"], 3)
        self.assertLess(metrics["rms_xy_mm"], 1e-4)
        self.assertLess(metrics["rms_yaw_deg"], 1e-4)

        # Test prediction on an unseen combined displacement!
        unseen = (22.0, -17.0, 5.5)
        u_centers, u_yaw = synth_obs(unseen)
        ex, ey, eyaw = ring_vision_error(u_centers, u_yaw, ref_centers, ref_yaw, affine)
        pred_vx = m[0][0] * ex + m[0][1] * ey + m[0][2] * eyaw
        pred_vy = m[1][0] * ex + m[1][1] * ey + m[1][2] * eyaw
        pred_wz = m[2][0] * ex + m[2][1] * ey + m[2][2] * eyaw
        self.assertAlmostEqual(pred_vx, -unseen[0], places=4)
        self.assertAlmostEqual(pred_vy, -unseen[1], places=4)
        self.assertAlmostEqual(pred_wz, -unseen[2], places=4)

    def test_degenerate_collinear_pushes_rejected(self):
        ref_centers = ((340.0, 360.0), (640.0, 360.0), (940.0, 360.0))
        affine, _ = compute_ring_affine(ref_centers, spacing_mm=150.0)
        # Only nudged along +X twice and zero in Y/Yaw -> rank 1 -> must reject!
        bad_samples = [
            ([(c[0] + 20.0, c[1]) for c in ref_centers], 0.0, (10.0, 0.0, 0.0)),
            ([(c[0] + 40.0, c[1]) for c in ref_centers], 0.0, (20.0, 0.0, 0.0)),
            ([(c[0] + 60.0, c[1]) for c in ref_centers], 0.0, (30.0, 0.0, 0.0)),
        ]
        with self.assertRaises(ValueError):
            solve_chassis_image_to_motion(ref_centers, 0.0, affine, bad_samples)

    def test_body_displacement_and_config_roundtrip(self):
        # Verify world->body projection at 90 deg yaw
        ref_p = Pose(2.0, 1.0, math.radians(90.0))
        cur_p = Pose(1.97, 1.04, math.radians(96.0))
        dx_b, dy_b, dyaw_b = body_displacement_mm_deg(ref_p, cur_p)
        self.assertAlmostEqual(dx_b, 40.0, places=4)
        self.assertAlmostEqual(dy_b, 30.0, places=4)
        self.assertAlmostEqual(dyaw_b, 6.0, places=4)

        with tempfile.TemporaryDirectory() as td:
            ring_path = Path(td) / "ring_station.json"
            align_path = Path(td) / "station_align.json"

            # Seed existing turntable config to verify preservation!
            cfg = StationAlignConfig()
            cfg.turntable.ref_x_px = 711.5
            cfg.turntable.pos_tol_mm = 2.2
            save_align_config(cfg, align_path)

            m = [
                [0.0, 1.1, -0.5],
                [-1.0, 0.0, 2.0],
                [0.0, 0.0, -1.0],
            ]
            doc = build_ring_station_doc(
                ((340.0, 360.0), (640.0, 360.0), (940.0, 360.0)),
                0.5,
                chassis_image_to_motion=m,
            )
            atomic_write_json(doc, ring_path)
            save_station_align_matrix(m, align_path)

            saved_ring = json.loads(ring_path.read_text(encoding="utf-8"))
            self.assertEqual(saved_ring["format_version"], 1)
            self.assertEqual(saved_ring["acceptance"]["maximum_position_error_mm"], 1.5)
            self.assertEqual(saved_ring["correction_calibration"]["chassis_image_to_motion"], m)

            reloaded_align = load_align_config(align_path)
            self.assertAlmostEqual(reloaded_align.turntable.ref_x_px, 711.5)
            self.assertAlmostEqual(reloaded_align.turntable.pos_tol_mm, 2.2)
            self.assertEqual(
                [list(r) for r in reloaded_align.rings.chassis_image_to_motion],
                m,
            )


if __name__ == "__main__":
    unittest.main()
