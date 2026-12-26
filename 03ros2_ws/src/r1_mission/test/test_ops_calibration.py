import math
from pathlib import Path
import sys
import unittest

R1_MISSION_ROOT = Path(__file__).resolve().parents[1]
if str(R1_MISSION_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_MISSION_ROOT))

from r1_mission.arm_executor import (
    ArmWorkcellExecutor,
    TrayTurntableConfig,
    WorkcellPoses,
)
from r1_mission.drive_plan import Pose, wrap
from r1_mission.mission_definition import StartZone, map_to_odom_yaw
from r1_mission.ops_calibration import OpsDriftCorrector, OpsUpdateConfig
from r1_mission.station_ops import StationOpsRunner
from r1_mission.task_code import parse_task_code
from r1_mission.visual_align import RingAlignConfig, RingAlignController, StationAlignConfig


class OpsDriftCorrectorTest(unittest.TestCase):
    def test_start_zone_se2_parity(self):
        for zone in (
            StartZone(zone=1, name="启停区1", x=2.25, y=0.15, yaw_deg=90.0),
            StartZone(zone=2, name="启停区2", x=0.15, y=0.15, yaw_deg=90.0),
        ):
            corr = OpsDriftCorrector()
            corr.reset_to_start_zone(zone, ops_reset_ros_yaw_deg=0.0)
            sample = Pose(0.18, -0.07, math.radians(-12.5))
            offset = map_to_odom_yaw(zone, 0.0)
            c, s = math.cos(offset), math.sin(offset)
            expected = Pose(
                zone.x + c * sample.x - s * sample.y,
                zone.y + s * sample.x + c * sample.y,
                wrap(sample.yaw + offset),
            )
            actual = corr.odom_to_map(sample)
            self.assertAlmostEqual(actual.x, expected.x, places=7)
            self.assertAlmostEqual(actual.y, expected.y, places=7)
            self.assertAlmostEqual(actual.yaw, expected.yaw, places=7)

    def test_exact_drift_clearing_and_subsequent_projection(self):
        corr = OpsDriftCorrector()
        start = StartZone(zone=1, name="启停区1", x=2.25, y=0.15, yaw_deg=90.0)
        corr.reset_to_start_zone(start, ops_reset_ros_yaw_deg=0.0)

        target_rough = Pose(0.35, 1.20, math.radians(-90.0))
        # Solve nominal raw odom at target, then inject +35mm X, -28mm Y, +2.4 deg drift in map frame.
        # Under start(yaw=90deg): map_x = 2.25 - odom_y, map_y = 0.15 + odom_x, map_yaw = odom_yaw + 90deg
        drifted_map = Pose(
            target_rough.x + 0.035,
            target_rough.y - 0.028,
            wrap(target_rough.yaw + math.radians(2.4)),
        )
        # Inverse back to raw odom corresponding to drifted_map under initial transform:
        raw_odom = Pose(
            drifted_map.y - 0.15,
            2.25 - drifted_map.x,
            wrap(drifted_map.yaw - math.radians(90.0)),
        )

        res = corr.update_from_station(
            "ROUGH_1",
            target_rough,
            raw_odom,
            (0.0, 0.0, 0.0),
            raw_odom_stamp=100.0,
            aligned=True,
            now_mono=100.05,
        )
        self.assertTrue(res.accepted)
        self.assertEqual(res.reason, "ok")
        self.assertAlmostEqual(res.dx_mm, -35.0, places=3)
        self.assertAlmostEqual(res.dy_mm, 28.0, places=3)
        self.assertAlmostEqual(res.dyaw_deg, -2.4, places=3)

        corrected = corr.odom_to_map(raw_odom)
        self.assertAlmostEqual(corrected.x, target_rough.x, places=6)
        self.assertAlmostEqual(corrected.y, target_rough.y, places=6)
        self.assertAlmostEqual(wrap(corrected.yaw - target_rough.yaw), 0.0, places=6)

        # Simulate driving +0.50m forward along chassis heading from rough station.
        # Forward in raw_odom moves along raw_odom.yaw; in map frame it must advance along -90 deg (map -Y).
        step_odom = Pose(
            raw_odom.x + 0.50 * math.cos(raw_odom.yaw),
            raw_odom.y + 0.50 * math.sin(raw_odom.yaw),
            raw_odom.yaw,
        )
        step_map = corr.odom_to_map(step_odom)
        self.assertAlmostEqual(step_map.x, target_rough.x, places=6)
        self.assertAlmostEqual(step_map.y, target_rough.y - 0.50, places=6)

    def test_2027_random_turntable_stages_rejected(self):
        corr = OpsDriftCorrector()
        corr.reset_identity()
        before_tf = corr.transform
        for stage in ("RAW_PICK_1", "RAW_PICK_2"):
            res = corr.update_from_station(
                stage,
                Pose(2.05, 1.20, math.radians(90.0)),
                Pose(2.14, 1.22, math.radians(90.0)),
                (0.0, 0.0, 0.0),
                raw_odom_stamp=10.0,
                aligned=True,
                now_mono=10.02,
            )
            self.assertFalse(res.accepted)
            self.assertEqual(res.reason, "stage_not_allowed")
            self.assertEqual(corr.transform, before_tf)

    def test_safety_gates(self):
        corr = OpsDriftCorrector(OpsUpdateConfig(max_xy_corr_m=0.15, max_yaw_corr_deg=12.0, odom_max_age_s=0.25))
        corr.reset_identity()
        target = Pose(0.35, 1.20, 0.0)

        r_unaligned = corr.update_from_station("ROUGH_1", target, Pose(0.35, 1.20, 0.0), raw_odom_stamp=10.0, aligned=False, now_mono=10.01)
        self.assertEqual(r_unaligned.reason, "not_aligned")

        r_stale = corr.update_from_station("ROUGH_1", target, Pose(0.35, 1.20, 0.0), raw_odom_stamp=9.5, aligned=True, now_mono=10.0)
        self.assertEqual(r_stale.reason, "odom_stale")

        r_moving = corr.update_from_station("ROUGH_1", target, Pose(0.35, 1.20, 0.0), (0.05, 0.0, 0.0), raw_odom_stamp=10.0, aligned=True, now_mono=10.01)
        self.assertEqual(r_moving.reason, "not_stationary")

        r_xy = corr.update_from_station("ROUGH_1", target, Pose(0.55, 1.20, 0.0), (0.0, 0.0, 0.0), raw_odom_stamp=10.0, aligned=True, now_mono=10.01)
        self.assertEqual(r_xy.reason, "xy_drift_exceeds_limit")

        r_yaw = corr.update_from_station("ROUGH_1", target, Pose(0.35, 1.20, math.radians(15.0)), (0.0, 0.0, 0.0), raw_odom_stamp=10.0, aligned=True, now_mono=10.01)
        self.assertEqual(r_yaw.reason, "yaw_drift_exceeds_limit")

    def test_correct_yaw_disabled_keeps_rotation(self):
        corr = OpsDriftCorrector(OpsUpdateConfig(correct_yaw=False))
        corr.reset_identity()
        target = Pose(1.20, 2.05, math.radians(180.0))
        odom = Pose(1.18, 2.07, math.radians(177.5))
        res = corr.update_from_station("STORAGE_1", target, odom, (0.0, 0.0, 0.0), raw_odom_stamp=1.0, aligned=True, now_mono=1.01)
        self.assertTrue(res.accepted)
        self.assertAlmostEqual(corr.transform.dyaw, 0.0, places=7)
        after = corr.odom_to_map(odom)
        self.assertAlmostEqual(after.x, target.x, places=6)
        self.assertAlmostEqual(after.y, target.y, places=6)
        self.assertAlmostEqual(after.yaw, odom.yaw, places=6)


class TwoStageRingAlignTest(unittest.TestCase):
    def test_coarse_yaw_priority_promotion_fine_slew_and_safety_stop(self):
        cfg = RingAlignConfig(
            chassis_image_to_motion=(
                (1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                (0.0, 0.0, 1.0),
            ),
            dual_stage=True,
            coarse_pos_tol_mm=6.0,
            coarse_yaw_tol_deg=2.0,
            coarse_confirm_frames=2,
            coarse_max_v_mps=0.10,
            fine_max_v_mps=0.045,
            pos_tol_mm=1.2,
            yaw_tol_deg=0.5,
            confirm_frames=3,
            yaw_priority_deg=4.0,
            yaw_priority_xy_scale=0.35,
            max_accel_mps2=0.40,
            max_alpha_rps2=1.20,
        )
        ctrl = RingAlignController(cfg)
        self.assertEqual(ctrl.phase, "coarse")

        # 1) Large yaw error (>4 deg): XY gets attenuated, stays in coarse, slew-rate ramps velocity.
        r1 = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 30.0, "error_y_mm": 0.0, "angle_error_deg": 6.0, "stamp_mono": 1.00}, 1.02)
        self.assertFalse(r1.aligned)
        self.assertLessEqual(r1.vx_mps, 0.40 * 0.04 + 1e-9)
        self.assertGreater(r1.wz_rps, 0.0)

        # Ramp over a few coarse steps and confirm coarse phase reaches speed > fine_max_v_mps when yaw is small.
        for i in range(6):
            r_fast = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 80.0, "error_y_mm": 0.0, "angle_error_deg": 0.5, "stamp_mono": 1.06 + 0.04 * i}, 1.08 + 0.04 * i)
        self.assertEqual(ctrl.phase, "coarse")
        self.assertGreater(r_fast.vx_mps, cfg.fine_max_v_mps)

        # 2) Enter coarse tolerance band for 2 frames -> promotes to fine.
        ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 4.0, "error_y_mm": 0.0, "angle_error_deg": 1.2, "stamp_mono": 2.00}, 2.02)
        self.assertEqual(ctrl.phase, "coarse")
        ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 3.5, "error_y_mm": 0.0, "angle_error_deg": 1.0, "stamp_mono": 2.04}, 2.06)
        self.assertEqual(ctrl.phase, "fine")

        # 3) In fine phase, large error is capped to <= fine_max_v_mps.
        r_fine = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 25.0, "error_y_mm": 0.0, "angle_error_deg": 0.2, "stamp_mono": 2.08}, 2.10)
        self.assertLessEqual(r_fine.vx_mps, cfg.fine_max_v_mps + 1e-9)

        # 4) Stale frame stops immediately with zero lag.
        r_stale = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 25.0, "error_y_mm": 0.0, "angle_error_deg": 0.2, "stamp_mono": 2.08}, 5.00)
        self.assertEqual((r_stale.vx_mps, r_stale.vy_mps, r_stale.wz_rps), (0.0, 0.0, 0.0))

        # 5) Fine lock requires 3 frames within <=1.2mm / <=0.5deg.
        for k in range(2):
            rk = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 0.8, "error_y_mm": -0.6, "angle_error_deg": 0.3, "stamp_mono": 5.04 + 0.04 * k}, 5.06 + 0.04 * k)
            self.assertFalse(rk.aligned)
        r_ok = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 0.7, "error_y_mm": -0.5, "angle_error_deg": 0.2, "stamp_mono": 5.12}, 5.14)
        self.assertTrue(r_ok.aligned)
        self.assertEqual((r_ok.vx_mps, r_ok.vy_mps, r_ok.wz_rps), (0.0, 0.0, 0.0))


class StationOpsWithUpdateOpsTest(unittest.TestCase):
    def test_two_batches_update_ops_at_ring_stations_only(self):
        arm = {
            "0": {"pos": 142.0, "homed": True, "moving": False, "state_name": "READY", "fault": 0, "bus_faulted": False, "motion_blocked": False},
            "1": {"pos": 10.0, "homed": True, "moving": False, "state_name": "READY", "fault": 0, "bus_faulted": False, "motion_blocked": False},
            "2": {"pos": 0.0, "homed": True, "moving": False, "state_name": "READY", "fault": 0, "bus_faulted": False, "motion_blocked": False},
        }
        grip = {"pos": 1809, "moving": False}
        grip_cal = {"captured_mask": 7}
        now = [10.0]

        def sleep_fn(dt):
            now[0] += dt

        def send_cmd(op, axis, target_cmm=0, speed=0, accel=0):
            if op == 2:
                arm[str(axis)]["pos"] = target_cmm / 100.0
            elif op == 20:
                grip["pos"] = 2726 if axis == 0 else 1809
            return True, "ok"

        poses = WorkcellPoses(
            grip_settle_s=0.05,
            move_timeout_s=2.0,
            tray_turntable=TrayTurntableConfig(enabled=True, servo_id=2, settle_s=0.02),
        )
        poses.tray_turntable.captured_mask = 7
        poses.tray_turntable.load_pose.saved = True
        poses.tray_turntable.load_pose.work_z = 65.
        executor = ArmWorkcellExecutor(
            poses,
            send_arm_cmd=send_cmd,
            read_arm_state=lambda: arm,
            read_gripper_state=lambda: (grip, grip_cal),
            sleep_fn=sleep_fn,
            now_fn=lambda: now[0],
        )

        corr = OpsDriftCorrector()
        corr.reset_to_start_zone(StartZone(zone=1, name="启停区1", x=2.25, y=0.15, yaw_deg=90.0))
        stage_targets = {
            "RAW_PICK_1": Pose(2.05, 1.20, math.radians(90.0)),
            "ROUGH_1": Pose(0.35, 1.20, math.radians(-90.0)),
            "STORAGE_1": Pose(1.20, 2.05, math.radians(180.0)),
            "RAW_PICK_2": Pose(2.05, 1.20, math.radians(90.0)),
            "ROUGH_2": Pose(0.35, 1.20, math.radians(-90.0)),
            "STORAGE_2": Pose(1.20, 2.05, math.radians(180.0)),
        }
        results = []

        def on_aligned(stage_label, align_res):
            target = stage_targets[stage_label]
            # Simulate small 15mm, 1deg drift before stationary Update_OPS.
            c_tf = corr.transform
            raw_odom = Pose(
                (target.x + 0.015 - c_tf.tx) * math.cos(-c_tf.dyaw) - (target.y - 0.010 - c_tf.ty) * math.sin(-c_tf.dyaw),
                (target.x + 0.015 - c_tf.tx) * math.sin(-c_tf.dyaw) + (target.y - 0.010 - c_tf.ty) * math.cos(-c_tf.dyaw),
                wrap(target.yaw + math.radians(1.0) - c_tf.dyaw),
            )
            results.append(
                corr.update_from_station(
                    stage_label,
                    target,
                    raw_odom,
                    (0.0, 0.0, 0.0),
                    raw_odom_stamp=now[0],
                    aligned=align_res.aligned,
                    now_mono=now[0],
                )
            )

        runner = StationOpsRunner(
            set_vision_mode=lambda _m, _r: (True, "ok"),
            publish_twist=lambda _vx, _vy, _wz: None,
            read_turntable=lambda: {"detected": True, "stable": True, "center_x_px": 640.0, "center_y_px": 360.0, "radius_px": 308.0, "stamp_mono": now[0]},
            read_pickup=lambda: {"detected": True, "ready": True, "calibrated": True, "motion_confirmed": True, "slot_colors": (1, 5, 6), "stamp_mono": now[0]},
            read_rings=lambda: {"detected": True, "stable": True, "calibrated": True, "error_x_mm": 0.4, "error_y_mm": -0.3, "angle_error_deg": 0.2, "position_error_mm": 0.5, "stamp_mono": now[0]},
            read_materials=lambda: [
                {"color_id": 1, "center_x": 500.0, "center_y": 320.0, "area_px": 1800.0, "stable": True},
                {"color_id": 5, "center_x": 780.0, "center_y": 320.0, "area_px": 1800.0, "stable": True},
                {"color_id": 6, "center_x": 640.0, "center_y": 500.0, "area_px": 1800.0, "stable": True},
            ],
            arm_executor=executor,
            report_progress=lambda *_args: None,
            align_cfg=StationAlignConfig(),
            enable_visual_align=True,
            sleep_fn=sleep_fn,
            now_fn=lambda: now[0],
            on_visual_aligned=on_aligned,
        )

        task = parse_task_code("156+123+516+231")
        for fn in (
            lambda: runner.run_raw_pick(task.batch1),
            lambda: runner.run_rough_station(task.batch1),
            lambda: runner.run_storage_station(task.batch1),
            lambda: runner.run_raw_pick(task.batch2),
            lambda: runner.run_rough_station(task.batch2),
            lambda: runner.run_storage_station(task.batch2),
        ):
            fn()

        summary = corr.summary()
        self.assertEqual(summary["accepted_count"], 4)
        self.assertEqual(summary["rejected_count"], 2)
        accepted_stages = [r.stage for r in results if r.accepted]
        rejected_stages = [r.stage for r in results if not r.accepted]
        self.assertEqual(accepted_stages, ["ROUGH_1", "STORAGE_1", "ROUGH_2", "STORAGE_2"])
        self.assertEqual(rejected_stages, ["RAW_PICK_1", "RAW_PICK_2"])


if __name__ == "__main__":
    unittest.main()
