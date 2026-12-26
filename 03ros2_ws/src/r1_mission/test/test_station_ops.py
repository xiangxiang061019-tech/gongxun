import math
import sys
import tempfile
from pathlib import Path
import unittest

R1_MISSION_ROOT = Path(__file__).resolve().parents[1]
if str(R1_MISSION_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_MISSION_ROOT))

from r1_mission.arm_executor import (
    ArmWorkcellExecutor,
    AxisPose,
    HandEyeLookAndMoveConfig,
    HeightModel,
    OP_TRAY_SERVO,
    TrayTurntableConfig,
    WorkcellPoses,
    Z_ROTATE_SAFE_MIN_MM,
    load_workcell_poses,
    save_workcell_poses,
)
from r1_mission.station_ops import StationOpsRunner
from r1_mission.task_code import parse_task_code
from r1_mission.visual_align import (
    RingAlignConfig,
    RingAlignController,
    StationAlignConfig,
    TurntableAlignConfig,
    TurntableAlignController,
    load_align_config,
    save_align_config,
)


class TaskCodeTest(unittest.TestCase):
    def test_valid_parse_and_same_color_stack_mapping(self):
        task = parse_task_code("156+123+516+231")
        self.assertEqual(task.batch1.colors, (1, 5, 6))
        self.assertEqual(task.batch1.rough_rings, (1, 2, 3))
        self.assertEqual(task.batch1.storage_rings, (1, 2, 3))
        self.assertFalse(task.batch1.stacked)

        # Batch 1 placed color 1->ring1, 5->ring2, 6->ring3.
        # Batch 2 picks colors (5,1,6) -> must stack on rings (2,1,3)!
        self.assertEqual(task.batch2.colors, (5, 1, 6))
        self.assertEqual(task.batch2.rough_rings, (2, 3, 1))
        self.assertEqual(task.batch2.storage_rings, (2, 1, 3))
        self.assertTrue(task.batch2.stacked)

    def test_invalid_codes_rejected(self):
        for bad in (
            "",
            "156+123+516",
            "112+123+112+123",
            "156+124+516+123",
            "156+123+234+123",
        ):
            with self.assertRaises(ValueError):
                parse_task_code(bad)


class VisualAlignTest(unittest.TestCase):
    def test_turntable_align_convergence(self):
        cfg = TurntableAlignConfig(ref_x_px=640.0, ref_y_px=360.0, pos_tol_mm=3.0, confirm_frames=2)
        ctrl = TurntableAlignController(cfg)

        stale = ctrl.step({"detected": True, "stable": True, "center_x_px": 700.0, "center_y_px": 360.0, "stamp_mono": 1.0}, 10.0)
        self.assertFalse(stale.valid_obs)
        self.assertEqual((stale.vx_mps, stale.vy_mps, stale.wz_rps), (0.0, 0.0, 0.0))

        moving = ctrl.step({"detected": True, "stable": True, "center_x_px": 640.0, "center_y_px": 300.0, "stamp_mono": 10.0}, 10.05)
        self.assertTrue(moving.valid_obs and not moving.aligned)
        self.assertGreater(abs(moving.vx_mps) + abs(moving.vy_mps), 0.01)

        s1 = ctrl.step({"detected": True, "stable": True, "center_x_px": 641.0, "center_y_px": 359.0, "stamp_mono": 10.1}, 10.12)
        self.assertFalse(s1.aligned)
        s2 = ctrl.step({"detected": True, "stable": True, "center_x_px": 641.0, "center_y_px": 359.0, "stamp_mono": 10.2}, 10.22)
        self.assertTrue(s2.aligned)
        self.assertEqual((s2.vx_mps, s2.vy_mps, s2.wz_rps), (0.0, 0.0, 0.0))

    def test_ring_align_uncalibrated_and_matrix(self):
        cfg = RingAlignConfig(
            chassis_image_to_motion=(
                (-1.0, 0.0, 0.0),
                (0.0, 0.9, 0.0),
                (0.0, 0.0, -1.0),
            ),
            pos_tol_mm=2.0,
            yaw_tol_deg=1.0,
            confirm_frames=2,
        )
        ctrl = RingAlignController(cfg)

        uncal = ctrl.step({"detected": True, "stable": True, "calibrated": False, "error_x_mm": 10.0, "error_y_mm": 0.0, "angle_error_deg": 0.0, "stamp_mono": 1.0}, 1.05)
        self.assertFalse(uncal.valid_obs)
        self.assertEqual((uncal.vx_mps, uncal.vy_mps, uncal.wz_rps), (0.0, 0.0, 0.0))

        act = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 12.0, "error_y_mm": -8.0, "angle_error_deg": 3.0, "position_error_mm": math.hypot(12.0, -8.0), "stamp_mono": 1.1}, 1.15)
        self.assertLess(act.vx_mps, 0.0)
        self.assertLess(act.vy_mps, 0.0)
        self.assertLess(act.wz_rps, 0.0)

        a1 = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 0.8, "error_y_mm": -0.5, "angle_error_deg": 0.4, "position_error_mm": 0.94, "stamp_mono": 1.2}, 1.25)
        self.assertFalse(a1.aligned)
        a2 = ctrl.step({"detected": True, "stable": True, "calibrated": True, "error_x_mm": 0.7, "error_y_mm": -0.4, "angle_error_deg": 0.3, "position_error_mm": 0.81, "stamp_mono": 1.3}, 1.35)
        self.assertTrue(a2.aligned)


class ArmAndStationOpsTest(unittest.TestCase):
    def test_config_roundtrip(self):
        with tempfile.TemporaryDirectory() as td:
            p_path = Path(td) / "poses.json"
            poses = WorkcellPoses()
            poses.ring_slots[2].work_z = 26.5
            poses.height_model.material_height_mm = 72.0
            poses.tray_turntable.slot_positions[1] = 2055
            poses.look_and_move.enabled = True
            save_workcell_poses(poses, p_path)
            loaded = load_workcell_poses(p_path)
            self.assertAlmostEqual(loaded.ring_slots[2].work_z, 26.5)
            self.assertAlmostEqual(loaded.height_model.material_height_mm, 72.0)
            self.assertEqual(loaded.tray_turntable.slot_positions[1], 2055)
            self.assertTrue(loaded.look_and_move.enabled)

            a_path = Path(td) / "align.json"
            acfg = StationAlignConfig()
            acfg.turntable.pos_tol_mm = 2.5
            save_align_config(acfg, a_path)
            aloaded = load_align_config(a_path)
            self.assertAlmostEqual(aloaded.turntable.pos_tol_mm, 2.5)

    def test_height_model_auto_radius_tof_and_look_and_move(self):
        hm = HeightModel(
            floor_z_mm=10.0,
            grip_offset_mm=22.0,
            material_height_mm=76.0,
            stack_clearance_mm=2.0,
            camera_height_at_view_z_mm=390.0,
            focal_radius_k=90900.0,
            min_table_height_mm=70.0,
            max_table_height_mm=115.0,
            safe_z_mm=150.0,
        )
        # 390 - 90900/303 = 90.0 mm -> table grab Z = 10 + 90 + 22 = 122.0 mm
        h_90 = hm.estimate_table_height_mm(303.0, 142.0, 142.0)
        self.assertAlmostEqual(h_90, 90.0, places=1)
        self.assertAlmostEqual(hm.table_grab_z(h_90), 122.0, places=1)

        # Closer turntable -> larger radius_px=324.64 -> 110.0 mm -> grab Z shifts +20 mm!
        h_110 = hm.estimate_table_height_mm(90900.0 / (390.0 - 110.0), 142.0, 142.0)
        self.assertAlmostEqual(h_110, 110.0, places=1)
        self.assertAlmostEqual(hm.table_grab_z(h_110), 142.0, places=1)

        # Ring floor vs stacked Z
        self.assertAlmostEqual(hm.ring_work_z(stacked=False), 32.0)
        self.assertAlmostEqual(hm.ring_work_z(stacked=True), 110.0)

        # Plan 3 ToF hook
        hm.tof_enabled = True
        hm.tof_offset_mm = 5.0
        hm.tof_grip_depth_from_top_mm = 30.0
        self.assertAlmostEqual(hm.tof_grab_z(142.0, 65.0), 142.0 - (65.0 - 5.0) - 30.0)

        # Hand-eye Look-and-Move bounds
        lm = HandEyeLookAndMoveConfig(enabled=True, target_u=640.0, target_v=360.0)
        in_bounds = lm.compute_target_xr(100.0, 0.0, 800.0, 240.0)
        self.assertIsNotNone(in_bounds)
        self.assertAlmostEqual(in_bounds[0], 100.0 + (-0.0833) * (-120.0), places=2)
        self.assertAlmostEqual(in_bounds[1], 0.0 + 0.0625 * 160.0, places=2)
        out_bounds = lm.compute_target_xr(100.0, 0.0, 2400.0, 360.0)
        self.assertIsNone(out_bounds)

    def test_z_safety_interlock_and_end_to_end_two_batches(self):
        # Simulated instant-ready hardware tracking command trace
        arm = {
            "0": {"pos": 30.0, "homed": True, "moving": False, "state_name": "READY", "fault": 0, "bus_faulted": False, "motion_blocked": False},
            "1": {"pos": 10.0, "homed": True, "moving": False, "state_name": "READY", "fault": 0, "bus_faulted": False, "motion_blocked": False},
            "2": {"pos": 0.0, "homed": True, "moving": False, "state_name": "READY", "fault": 0, "bus_faulted": False, "motion_blocked": False},
        }
        grip = {"pos": 1809, "moving": False}
        grip_cal = {"captured_mask": 7}
        cmds = []
        now = [100.0]

        def sleep_fn(dt):
            now[0] += dt

        def send_cmd(op, axis, target_cmm=0, speed=0, accel=0):
            cmds.append((op, axis, target_cmm))
            if op == 2:
                if axis == 2:
                    assert arm["0"]["pos"] >= Z_ROTATE_SAFE_MIN_MM - 0.5, f"R moved while Z={arm['0']['pos']}"
                arm[str(axis)]["pos"] = target_cmm / 100.0
            elif op == 20:
                grip["pos"] = 2726 if axis == 0 else 1809
            elif op == 9:
                grip["pos"] = target_cmm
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

        # Verify starting from low Z=30 forces Z lift >= 75 before R rotates.
        executor.move_xr(80.0, 25.0, 142.0)
        z_idx = next(i for i, c in enumerate(cmds) if c[0] == 2 and c[1] == 0 and c[2] >= 7500)
        r_idx = next(i for i, c in enumerate(cmds) if c[0] == 2 and c[1] == 2)
        self.assertLess(z_idx, r_idx)

        # Now run full 2-batch 6-material competition simulation via StationOpsRunner.
        mode_history = []
        progress_history = []
        twists = []

        def set_vision_mode(mode, reset_history):
            mode_history.append((mode, reset_history))
            return True, "ok"

        # Turntable radius corresponds to height ~95mm: K / (390 - 95) = 90900 / 295 = 308.14px
        def read_turntable():
            return {
                "detected": True,
                "stable": True,
                "center_x_px": 640.0,
                "center_y_px": 360.0,
                "radius_px": 308.1356,
                "stamp_mono": now[0],
            }

        def read_pickup():
            return {
                "detected": True,
                "ready": True,
                "calibrated": True,
                "motion_confirmed": True,
                "slot_colors": (1, 5, 6),  # left=1(红), right=5(黑), down=6(浅蓝)
                "stamp_mono": now[0],
            }

        def read_rings():
            return {
                "detected": True,
                "stable": True,
                "calibrated": True,
                "error_x_mm": 0.4,
                "error_y_mm": -0.3,
                "angle_error_deg": 0.2,
                "position_error_mm": 0.5,
                "stamp_mono": now[0],
            }

        runner = StationOpsRunner(
            set_vision_mode=set_vision_mode,
            publish_twist=lambda vx, vy, wz: twists.append((vx, vy, wz)),
            read_turntable=read_turntable,
            read_pickup=read_pickup,
            read_rings=read_rings,
            read_materials=lambda: [
                {"color_id": 1, "center_x": 500.0, "center_y": 320.0, "area_px": 1800.0, "stable": True},
                {"color_id": 5, "center_x": 780.0, "center_y": 320.0, "area_px": 1800.0, "stable": True},
                {"color_id": 6, "center_x": 640.0, "center_y": 500.0, "area_px": 1800.0, "stable": True},
            ],
            arm_executor=executor,
            report_progress=lambda g, p, gt, pt: progress_history.append((g, p, gt, pt)),
            align_cfg=StationAlignConfig(),
            enable_visual_align=True,
            sleep_fn=sleep_fn,
            now_fn=lambda: now[0],
        )

        task = parse_task_code("156+123+516+231")
        runner.reset_progress()
        cmds.clear()

        runner.run_raw_pick(task.batch1)
        self.assertAlmostEqual(executor.active_table_height_mm, 95.0, places=1)
        runner.run_rough_station(task.batch1)
        runner.run_storage_station(task.batch1)
        runner.run_raw_pick(task.batch2)
        runner.run_rough_station(task.batch2)
        runner.run_storage_station(task.batch2)

        # Verify task progress counters: 6 raw picks + 6 rough recoveries = 12 grabs; 6 rough + 6 storage = 12 places.
        self.assertEqual(progress_history[-1], (12, 12, 12, 12))

        # Verify auto table grab Z = floor(0) + table_h(95) + grip_offset(22) = 117.0 mm (11700 cmm) used 6 times!
        table_z_cmds = [c for c in cmds if c == (2, 0, 11700)]
        self.assertEqual(len(table_z_cmds), 6)

        # Verify rotatable onboard tray bus servo (op=28, axis=2) rotated to all 3 slots {682, 2048, 3413}!
        tray_cmds = [c[2] for c in cmds if c[0] == OP_TRAY_SERVO and c[1] == 2]
        self.assertEqual(set(tray_cmds), {682, 2048, 3413})

        # Verify parametric stacked Z = 0 + 22 + (76 + 2) = 100.0 mm -> 10000 cmm used 3 times during STORAGE_2!
        stack_z_cmds = [c for c in cmds if c == (2, 0, 10000)]
        self.assertEqual(len(stack_z_cmds), 3)

        # Verify ring_stacking mode was entered for Batch 2 storage.
        modes_only = [m for m, _ in mode_history]
        self.assertIn("turntable", modes_only)
        self.assertIn("material_pickup", modes_only)
        self.assertIn("ring_station", modes_only)
        self.assertEqual(modes_only[-2], "ring_stacking")
        self.assertEqual(modes_only[-1], "idle")
        # Always ends with zero twist.
        self.assertEqual(twists[-1], (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
