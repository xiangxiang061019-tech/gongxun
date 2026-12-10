from pathlib import Path
import math
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / '03ros2_ws/src/r1_mission'
sys.path.insert(0, str(PKG))

from r1_mission.drive_plan import Field, Pose, distance, wrap
from r1_mission.mission_definition import load_mission_definition
from r1_mission.ops_straight import Step, StepControl, checked_steps, safe_step_command, stopping_sweep_ok
from r1_mission.run_recorder import RunRecorder


def load_field():
    share = ROOT / '03ros2_ws/src/r1_navigation'
    map_dir = share / 'maps'
    m = yaml.safe_load((map_dir / 'competition_nominal.yaml').read_text(encoding='utf-8'))
    nav = yaml.safe_load((share / 'config/nav2.yaml').read_text(encoding='utf-8'))
    cfg = nav['global_costmap']['global_costmap']['ros__parameters']
    footprint = yaml.safe_load(cfg['footprint'])
    half = tuple(max(abs(pt[i]) for pt in footprint) + cfg['footprint_padding'] for i in (0, 1))
    header, bounds, scale, pixels = (map_dir / m['image']).read_bytes().split(b'\n', 3)
    assert header == b'P5' and scale == b'255'
    width, height = map(int, bounds.split())
    assert len(pixels) == width * height and not m['negate']
    data = bytes(0 if (255-color)/255 < m['free_thresh'] else 254
                 for row in range(height-1, -1, -1) for color in pixels[row*width:(row+1)*width])
    return Field(data, width, height, m['resolution'], Pose(*m['origin']), half)


class OpsStraightTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.field = load_field()
        cls.mission = load_mission_definition(PKG / 'config/mission.yaml')

    def test_both_zones_all_eight_legs_and_footprint(self):
        for zone, z in self.mission.start_zones.items():
            start = Pose(z.x, z.y, math.radians(z.yaw_deg))
            sequence = self.mission.checkpoint_sequence(zone)
            self.assertEqual(len(sequence), 8)
            for goal in sequence:
                with self.subTest(zone=zone, stage=goal.stage):
                    target = Pose(goal.x, goal.y, math.radians(goal.yaw_deg))
                    leg = self.mission.corridors.plan(self.field, start, target, allow_reverse=True)
                    self.assertIsNotNone(leg)
                    steps = checked_steps(self.field, leg.poses())
                    self.assertTrue(steps)
                    self.assertLess(distance(steps[-1].target, target), 1e-6)
                    self.assertLess(abs(wrap(steps[-1].target.yaw - target.yaw)), 1e-6)
                    for step in steps:
                        self.assertGreaterEqual(self.field.sweep_clearance(step.start, step.target), .004)
                        self.assertTrue(step.rotating or abs(wrap(step.target.yaw - step.start.yaw)) < 1e-7)
                    start = target

    def test_no_mixed_plan_and_no_pivot_at_start_wall(self):
        park = Pose(2.25, .15, math.pi/2)
        with self.assertRaisesRegex(ValueError, 'mixes'):
            checked_steps(self.field, (park, Pose(2.185, .30, math.pi)))
        with self.assertRaisesRegex(ValueError, 'clearance'):
            checked_steps(self.field, (park, Pose(park.x, park.y, math.pi)))

    def test_turn_and_translation_outputs_are_disjoint(self):
        pose = Pose(1.20, 1.20, 0)
        pivot = Step(pose, Pose(1.20, 1.20, math.pi/2))
        ctrl = StepControl(pivot, pose, .004, math.radians(1.5))
        vx, vy, wz = ctrl.tick(pose, (0., 0., 0.), 1.)
        self.assertEqual((vx, vy), (0., 0.))
        self.assertGreater(wz, 0.)
        line = Step(pivot.target, Pose(1.20, 2.0, math.pi/2))
        ctrl = StepControl(line, line.start, .004, math.radians(1.5))
        vx, vy, wz = ctrl.tick(Pose(1.208, 1.30, math.pi/2), (0., 0., 0.), 1.)
        self.assertGreater(vx, 0.)
        self.assertGreater(vy, 0.)
        self.assertEqual(wz, 0.)
        with self.assertRaisesRegex(ValueError, 'heading drift'):
            ctrl.tick(Pose(1.20, 1.30, math.pi/2 + .04), (0., 0., 0.), 1.1)
        with self.assertRaisesRegex(ValueError, 'deviation'):
            ctrl.tick(Pose(1.225, 1.30, math.pi/2), (0., 0., 0.), 1.1)

    def test_braking_sweep_can_reject_motion_at_nominal_legal_pose(self):
        pose = Pose(2.25, .154, math.pi/2)
        self.assertTrue(stopping_sweep_ok(self.field, pose, (0., 0., 0.), (0., 0., 0.)))
        self.assertFalse(stopping_sweep_ok(self.field, pose, (-.12, 0., 0.), (0., 0., 0.)))
        self.assertFalse(stopping_sweep_ok(self.field, pose, (float('nan'), 0., 0.), (0., 0., 0.)))

    def test_route_budget_closes_at_return_stop(self):
        for elapsed, status, finished, expected in (
            (59.75, "COMPLETED", True, True),
            (60.01, "COMPLETED", True, False),
            (59.75, "ERROR", False, None),
        ):
            with self.subTest(elapsed=elapsed, status=status), TemporaryDirectory() as tmp:
                recorder = RunRecorder(log_dir=tmp)
                with patch("r1_mission.run_recorder.time.monotonic", return_value=1.0):
                    recorder.start_run(start_zone=1, controller_mode="ops_straight", total_checkpoints=8)
                if finished:
                    with patch("r1_mission.run_recorder.time.monotonic", return_value=1.0 + elapsed):
                        recorder.mark_route_stopped()
                with patch("r1_mission.run_recorder.time.monotonic", return_value=66.0):
                    result = recorder.finish_run(status=status)
                import json
                summary = json.loads(Path(result["report_path"]).read_text(encoding="utf-8"))["summary"]
                self.assertEqual(summary["route_elapsed_s"], elapsed if finished else None)
                self.assertIs(summary["route_within_budget"], expected)

    def simulate_step(self, step, pose, xy_tol, yaw_tol):
        dt = 0.02
        velocity = (0.0, 0.0, 0.0)
        controller = StepControl(step, pose, xy_tol, yaw_tol)
        stopped = 0
        for tick in range(1600):
            command = safe_step_command(
                self.field, pose, velocity, controller.tick(pose, velocity, tick * dt)
            )
            self.assertFalse(command[2] and any(command[:2]))
            velocity = tuple(v + 0.22 * (u - v) for v, u in zip(velocity, command))
            vx, vy, wz = velocity
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            pose = Pose(pose.x + dt * (c * vx - s * vy),
                        pose.y + dt * (s * vx + c * vy), wrap(pose.yaw + dt * wz))
            at_rest = math.hypot(vx, vy) < 0.009 and abs(wz) < 0.045
            stopped = stopped + 1 if controller.ready(pose) and at_rest else 0
            if stopped >= 10:
                return pose, (tick + 1) * dt
        self.fail(f"{step} failed to settle at {pose}")

    def test_all_stage_transitions_in_synthetic_closed_loop(self):
        for zone, start in self.mission.start_zones.items():
            pose = Pose(start.x, start.y, math.radians(start.yaw_deg))
            actuation_s = 0.0
            for cp in self.mission.checkpoint_sequence(zone):
                with self.subTest(zone=zone, stage=cp.stage):
                    target = Pose(cp.x, cp.y, math.radians(cp.yaw_deg))
                    leg = self.mission.corridors.plan(self.field, pose, target,
                                                     recover=True, allow_reverse=True)
                    self.assertIsNotNone(leg)
                    steps = checked_steps(self.field, leg.poses())
                    xy_tol = 0.012 if cp.stage == "QR_SCAN" else 0.004
                    yaw_tol = math.radians(2.0 if cp.stage == "QR_SCAN" else 0.6)
                    for i, step in enumerate(steps):
                        terminal = i + 1 == len(steps)
                        final_xy = terminal or (i + 2 == len(steps) and steps[-1].rotating)
                        xy = xy_tol if final_xy else 0.008
                        yaw = (yaw_tol if terminal else math.radians(0.9)) if step.rotating else math.radians(1.5)
                        pose, t_s = self.simulate_step(step, pose, xy, yaw)
                        actuation_s += t_s
                    if abs(wrap(pose.yaw - target.yaw)) > yaw_tol:
                        trim = Pose(pose.x, pose.y, target.yaw)
                        step, = checked_steps(self.field, (pose, trim))
                        pose, t_s = self.simulate_step(step, pose, xy_tol, yaw_tol)
                        actuation_s += t_s
                    self.assertLessEqual(distance(pose, target), xy_tol)
                    self.assertLessEqual(abs(wrap(pose.yaw - target.yaw)), yaw_tol)
            print(f"zone={zone} synthetic_actuation_s={actuation_s:.2f}")


if __name__ == "__main__":
    unittest.main(verbosity=2)
