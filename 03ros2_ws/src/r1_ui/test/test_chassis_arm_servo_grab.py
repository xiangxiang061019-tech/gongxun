from pathlib import Path
import math
import sys
import threading
import time
import unittest

R1_UI_ROOT = Path(__file__).resolve().parents[1]
if str(R1_UI_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_UI_ROOT))

from r1_ui.chassis_arm_servo_grab import (  # noqa: E402
    ChassisArmServoRunner,
    is_below_turntable_center,
    solve_below_center_xr,
)


class _SimClock:
    def __init__(self, initial: float = 100.0) -> None:
        self._lock = threading.Lock()
        self._now = float(initial)

    def now(self) -> float:
        with self._lock:
            return self._now

    def sleep(self, seconds: float) -> None:
        with self._lock:
            self._now += max(0.0, float(seconds))
        time.sleep(0.0005)


class _FakeServoEnv:
    def __init__(self, *, z: float = 150.0, x: float = 38.0, r: float = 0.0, with_ops: bool = True) -> None:
        self.clock = _SimClock(100.0)
        self.lock = threading.Lock()
        self.z = float(z)
        self.z_target = float(z)
        self.z_moving = False
        self.x = float(x)
        self.x_vel = 0.0
        self.x_state = "READY"
        self.r = float(r)
        self.homed = True
        self.estop = False
        self.motion_enabled = False
        self.vision_mode = "idle"
        self.vision_modes_seen: list[str] = []

        self.with_ops = bool(with_ops)
        self.ops_x_mm = 1000.0
        self.ops_y_mm = 500.0
        self.ops_yaw_deg = 90.0

        self.vx_mm_s = 0.0
        self.vy_mm_s = 0.0
        self.wz_deg_s = 0.0

        # Material pixel errors relative to target_u/target_v (960, 540)
        self.err_u_px = 0.0
        self.err_v_px = 0.0
        # Turntable outer circle pixel errors relative to auto ref (960, 540 - 0.8*300 = 300)
        self.tt_detected = True
        self.tt_radius_px = 300.0
        self.tt_err_u_px = 0.0
        self.tt_err_v_px = 0.0

        self.px_per_mm = 6.0
        self.blind_drop_vision = False

        self.cmd_vels: list[tuple[float, float, float]] = []
        self.arm_cmds: list[dict] = []
        self.gripper_actions: list[str] = []
        self.tray_rotations: list[tuple[int, int]] = []
        self.xzr_moves: list[tuple[float, float, float]] = []
        self.xzr_tune_moves: list[tuple[float, float, float, int, int, int, int, int, int]] = []
        self.axis_moves: list[tuple[int, float, int, int]] = []
        self.arm_tuning: dict[str, dict[str, float]] = {}
        self.custom_materials: list[dict] | None = None
        self.stop_axes_calls = 0

        # Simulated physics tracking flags
        self.vy_seen_during_descent = False
        self.xvel_seen_during_descent = False
        self.cmd_vel_after_blind: list[tuple[float, float, float]] = []

    def step_physics(self, dt: float) -> None:
        import math

        with self.lock:
            if self.z_moving:
                step_z = 80.0 * dt
                diff = self.z_target - self.z
                if abs(diff) <= step_z:
                    self.z = self.z_target
                    self.z_moving = False
                else:
                    self.z += step_z if diff > 0 else -step_z

            # Integrate X velocity (sign_x=-1: positive vel reduces +err_v when physical x increases)
            dx_arm = self.x_vel * dt
            self.x = max(0.0, min(77.4, self.x + dx_arm))

            # Integrate chassis in world frame (ops_yaw_deg)
            rad = math.radians(self.ops_yaw_deg)
            c, s = math.cos(rad), math.sin(rad)
            dx_body = self.vx_mm_s * dt
            dy_body = self.vy_mm_s * dt
            self.ops_x_mm += c * dx_body - s * dy_body
            self.ops_y_mm += s * dx_body + c * dy_body
            self.ops_yaw_deg += self.wz_deg_s * dt

            # Move pixel errors according to default signs (sign_vy=-1, sign_x=-1, sign_vx=-1)
            self.err_u_px += (self.vy_mm_s * dt) * self.px_per_mm
            self.err_v_px += ((self.x_vel + self.vx_mm_s) * dt) * self.px_per_mm
            self.tt_err_u_px += (self.vx_mm_s * dt) * self.px_per_mm
            self.tt_err_v_px -= (self.vy_mm_s * dt) * self.px_per_mm

            if self.z_moving and self.z > 85.0:
                if abs(self.vy_mm_s) > 1.0:
                    self.vy_seen_during_descent = True
                if abs(self.x_vel) > 1.0:
                    self.xvel_seen_during_descent = True

    def read_arm_state(self) -> dict:
        with self.lock:
            return {
                "0": {
                    "state_name": "MOVING" if self.z_moving else "READY",
                    "homed": self.homed,
                    "moving": self.z_moving,
                    "pos": self.z,
                    "max_limit": 160.0,
                    "fault": 0,
                },
                "1": {
                    "state_name": self.x_state,
                    "homed": self.homed,
                    "moving": self.x_state == "VEL",
                    "pos": self.x,
                    "max_limit": 77.4,
                    "fault": 0,
                },
                "2": {
                    "state_name": "READY",
                    "homed": self.homed,
                    "moving": False,
                    "pos": self.r,
                    "max_limit": 360.0,
                    "fault": 0,
                },
            }

    def read_gripper_state(self) -> dict:
        return {"err_status": 0, "moving": False, "online": True, "valid": True, "age_ms": 0, "open_reached": True}

    def is_estop(self) -> bool:
        return self.estop

    def read_materials(self):
        with self.lock:
            if self.blind_drop_vision and self.z_moving and self.z <= 110.0:
                return [], self.clock.now()
            if self.custom_materials is not None:
                return [dict(m) for m in self.custom_materials], self.clock.now()
            return [{
                "color_id": 4,
                "center_x": 960.0 + self.err_u_px,
                "center_y": 540.0 + self.err_v_px,
                "area_px": 9000.0,
                "radius": 150.0,
                "stable": True,
            }], self.clock.now()

    def read_turntable(self):
        with self.lock:
            if not self.tt_detected:
                return {"detected": False, "radius_px": 0.0}, self.clock.now()
            v_ref = 540.0 - 0.80 * self.tt_radius_px
            return {
                "detected": True, "stable": True, "confidence": 0.9, "visible_arc_deg": 160, "fit_rms_px": 1,
                "center_x_px": 960.0 + self.tt_err_u_px,
                "center_y_px": v_ref + self.tt_err_v_px,
                "radius_px": self.tt_radius_px,
            }, self.clock.now()

    def read_odom_pose(self):
        with self.lock:
            if not self.with_ops:
                return None
            return (self.ops_x_mm, self.ops_y_mm, self.ops_yaw_deg)

    def set_vision_mode(self, mode: str, _reset: bool) -> None:
        self.vision_mode = mode
        self.vision_modes_seen.append(mode)

    def set_motion_enabled(self, enabled: bool):
        self.motion_enabled = bool(enabled)
        return True, "ok"

    def publish_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        with self.lock:
            self.vx_mm_s = float(vx)
            self.vy_mm_s = float(vy)
            self.wz_deg_s = float(wz)
            self.cmd_vels.append((self.vx_mm_s, self.vy_mm_s, self.wz_deg_s))
            if self.z_moving and self.z <= 85.0:
                self.cmd_vel_after_blind.append((self.vx_mm_s, self.vy_mm_s, self.wz_deg_s))

    def send_arm_cmd(self, cmd: dict) -> dict:
        with self.lock:
            self.arm_cmds.append(dict(cmd))
            op = int(cmd["op"])
            axis = int(cmd["axis"])
            if op == 27 and axis == 1:
                self.x_vel = float(cmd["target_cmm"]) / 100.0
                self.x_state = "READY" if abs(self.x_vel) < 0.05 else "VEL"
            elif op == 3 and axis == 1:
                self.x_vel = 0.0
                self.x_state = "READY"
            elif op == 2 and axis == 0:
                self.z_target = float(cmd["target_cmm"]) / 100.0
                self.z_moving = True
        return {"ok": True}

    def move_axis(
        self,
        axis: int,
        target: float,
        speed: int,
        accel: int,
        tol: float,
        timeout_s: float,
        cancel_ev: threading.Event,
    ) -> float:
        if cancel_ev.is_set():
            raise RuntimeError("user_stop")
        with self.lock:
            self.axis_moves.append((int(axis), float(target), int(speed), int(accel)))
            if axis == 0:
                self.z = float(target)
                self.z_target = float(target)
                self.z_moving = False
                return self.z
            if axis == 1:
                self.x = float(target)
                return self.x
            self.r = float(target)
            return self.r

    def move_xzr(self, x: float, z: float, r: float, sx: int, ax: int, sz: int, az: int, sr: int, ar: int, *_args) -> tuple[float, float, float]:
        with self.lock:
            self.x = float(x)
            self.z = float(z)
            self.r = float(r)
            self.xzr_moves.append((self.x, self.z, self.r))
            self.xzr_tune_moves.append((self.x, self.z, self.r, int(sx), int(ax), int(sz), int(az), int(sr), int(ar)))
            return self.x, self.z, self.r

    def move_gripper(self, action: str, _speed: int) -> None:
        self.gripper_actions.append(action)

    def rotate_tray_slot(self, slot: int, speed: int = 500) -> None:
        self.tray_rotations.append((int(slot), int(speed)))

    def stop_arm_axes(self) -> None:
        with self.lock:
            self.stop_axes_calls += 1
            self.x_vel = 0.0
            self.x_state = "READY"
            self.z_moving = False

    def sleep_with_physics(self, seconds: float) -> None:
        self.step_physics(seconds)
        self.clock.sleep(seconds)

    def teach_tray(self, x, r, work, speed=500):
        from r1_mission.servo_tray import TrayLoadPose
        self.tray.speed = speed
        self.tray.load_pose = TrayLoadPose(x, r, work, self.runner.config.safe_z_mm, True)
        return self.tray.load_pose

    def tray_action(self, slot, action, cancel):
        from r1_mission.arm_executor import ArmWorkcellExecutor, WorkcellPoses
        cfg = self.runner.config
        if not self.tray.load_pose.saved:
            raise RuntimeError("请先示教装盘位")
        if action == "check":
            self.tray.target(slot)
            return
        limits = {k: dict(min_limit=lo, max_limit=hi, safe=75.) for k, lo, hi in
                  (("z", 0, 160), ("x", 0, 100), ("r", -180, 360))}
        def feedback():
            return {str(k): dict(pos=v, state_name="READY", moving=False, homed=True, rx_mono=self.clock.now())
                    for k, v in enumerate((self.z, self.x, self.r))}
        def send(op, axis, target, speed, accel):
            assert op == 28 and axis == 2 and target == self.tray.target(slot)
            self.rotate_tray_slot(slot, speed)
            return True, "ok"
        ex = ArmWorkcellExecutor(WorkcellPoses(limits=limits, tray_turntable=self.tray),
            send, feedback, None, stop_requested=cancel.is_set, now_fn=self.clock.now,
            sleep_fn=self.sleep_with_physics)
        speed, accel = self.runner._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
        ex.move_z = lambda z: self.move_axis(0, z, speed, accel, 1., 8., cancel)
        ex.move_xr = lambda x, r, z: self.runner._move_xzr_tuned(x, z, r, cfg)
        ex.gripper_open = lambda: self.move_gripper("open", cfg.grip_speed)
        ex.tray_action(slot, action)

    def make_runner(self) -> ChassisArmServoRunner:
        from r1_mission.servo_tray import TrayTurntableConfig
        self.tray = TrayTurntableConfig(captured_mask=7)
        runner = ChassisArmServoRunner(
            read_arm_state=self.read_arm_state,
            read_gripper_state=self.read_gripper_state,
            is_estop=self.is_estop,
            read_materials=self.read_materials,
            read_turntable=self.read_turntable,
            read_odom_pose=self.read_odom_pose,
            set_vision_mode=self.set_vision_mode,
            set_motion_enabled=self.set_motion_enabled,
            publish_cmd_vel=self.publish_cmd_vel,
            send_arm_cmd=self.send_arm_cmd,
            move_axis=self.move_axis,
            move_xzr=self.move_xzr,
            move_gripper=self.move_gripper,
            tray_action=self.tray_action,
            stop_arm_axes=self.stop_arm_axes,
            read_arm_tuning=lambda: self.arm_tuning,
            sleep_fn=self.sleep_with_physics,
            now_fn=self.clock.now,
        )
        runner.configure(turntable_ref_taught=True, turntable_ref_u=960, turntable_ref_v=300, align_fence_mm=250, align_max_vel_mm_s=100, kp_align_xy=1.2)
        self.runner = runner
        return runner


def _wait_done(runner: ChassisArmServoRunner, timeout_s: float = 4.0) -> dict:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = runner.status()
        if not st["active"]:
            return st
        time.sleep(0.005)
    raise AssertionError(f"runner did not finish within {timeout_s}s: {runner.status()}")


class ChassisArmServoGrabTest(unittest.TestCase):
    def test_align_only_centers_turntable_without_touching_arm_axes(self):
        env = _FakeServoEnv(z=150.0, x=38.0, r=0.0)
        env.tt_err_u_px = 120.0
        env.tt_err_v_px = -90.0
        runner = env.make_runner()

        runner.start(mode="align_only", align_tol_px=35.0, align_hold_s=0.08)
        st = _wait_done(runner)

        self.assertEqual(st["state"], "done")
        self.assertEqual(st["reason"], "align_completed")
        self.assertEqual(env.vision_modes_seen, ["turntable"])
        self.assertEqual(env.xzr_moves, [(0.0, 150.0, 70.0)])
        self.assertAlmostEqual(env.r, 70.0, places=2)
        self.assertAlmostEqual(env.x, 0.0, places=2)
        non_stop_cmds = [c for c in env.arm_cmds if int(c["op"]) not in (3, 27) or abs(float(c.get("target_cmm", 0))) > 0]
        self.assertEqual(non_stop_cmds, [])
        self.assertEqual(env.gripper_actions, ["open"])
        self.assertEqual(env.cmd_vels[-1], (0.0, 0.0, 0.0))
        self.assertLess(abs(env.tt_err_u_px), 40.0)
        self.assertLess(abs(env.tt_err_v_px), 40.0)
        self.assertEqual(st["last_result"]["mode"], "align_only")

    def test_track_only_servos_chassis_and_x_without_touching_r_or_z(self):
        env = _FakeServoEnv()
        env.err_u_px = 60.0
        env.err_v_px = 50.0
        runner = env.make_runner()

        runner.start(mode="track_only", color=4)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            st = runner.status()
            lv = st["live"]
            if lv["target_visible"] and abs(lv["err_u_px"]) < 15.0 and abs(lv["err_v_px"]) < 15.0:
                break
            time.sleep(0.005)
        st = runner.stop("test_done")
        self.assertEqual(st["state"], "idle")
        self.assertTrue(env.motion_enabled)
        self.assertEqual(env.vision_mode, "material")
        r_cmds = [c for c in env.arm_cmds if int(c["axis"]) == 2]
        z_cmds = [c for c in env.arm_cmds if int(c["axis"]) == 0]
        self.assertEqual(r_cmds, [])
        self.assertEqual(z_cmds, [])
        self.assertEqual(env.cmd_vels[-1], (0.0, 0.0, 0.0))
        self.assertEqual(env.x_vel, 0.0)
        self.assertLess(abs(env.err_u_px), 20.0)
        self.assertLess(abs(env.err_v_px), 20.0)

    def test_ops_yaw_hold_and_body_geofence_clamping(self):
        env = _FakeServoEnv()
        runner = env.make_runner()
        cfg = runner.config
        ops_anchor = (1000.0, 500.0, 90.0)
        # Vehicle drifted +130mm along body Y (at fence limit) and +4 deg yaw
        cur_odom = (1000.0 - 130.0, 500.0, 94.0)
        vx_out, _vy_unused, wz, ops_act, _dx_b, dy_b, _dyaw = runner._compute_chassis_vel(
            -80.0, 0.0, 0.0, cfg, ops_anchor, cur_odom, False,
        )
        self.assertTrue(ops_act)
        self.assertAlmostEqual(dy_b, 130.0, places=2)
        self.assertEqual(vx_out, 0.0)
        self.assertLess(wz, 0.0)

        _, vy_out, _, _, _, _, _ = runner._compute_chassis_vel(
            -80.0, 0.0, 0.0, cfg, ops_anchor, cur_odom, False,
        )
        self.assertEqual(vy_out, 0.0)

        _, vy_in, _, _, _, _, _ = runner._compute_chassis_vel(
            80.0, 0.0, 0.0, cfg, ops_anchor, cur_odom, False,
        )
        self.assertLess(vy_in, 0.0)

    def test_full_grab_end_to_end_aligns_tracks_descends_and_places_in_tray(self):
        env = _FakeServoEnv(z=150.0, x=38.0, r=0.0)
        env.tt_err_u_px = 90.0
        env.tt_err_v_px = -80.0
        env.err_u_px = 45.0
        env.err_v_px = -40.0
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 本用例覆盖旧的极坐标/雅可比路径
        runner.configure(
        )
        env.teach_tray(32.9, 222.4, 91.98)

        # Inject mid-descent lateral drift once Z starts moving above blind_z
        orig_step = env.step_physics

        def _drifting_step(dt: float) -> None:
            orig_step(dt)
            with env.lock:
                if env.z_moving and 95.0 < env.z < 148.0:
                    env.err_u_px += 55.0 * dt
                    env.err_v_px -= 55.0 * dt

        env.step_physics = _drifting_step
        runner.start(
            mode="full_grab",
            color=4,
            below_center_grab_mode=False,
            align_turntable_first=True,
            freeze_chassis_after_align=False,
            align_tol_px=40.0,
            align_hold_s=0.06,
            lock_hold_s=0.08,
            blind_z_mm=85.0,
            grab_z_mm=50.0,
            place_in_tray=True,
            tray_slot=1,
            auto_next_slot=True,
        )
        st = _wait_done(runner)

        self.assertEqual(st["state"], "done")
        self.assertEqual(env.vision_modes_seen, ["turntable", "material"])
        self.assertTrue(env.vy_seen_during_descent)
        self.assertTrue(env.xvel_seen_during_descent)
        self.assertEqual(env.cmd_vel_after_blind[-1], (0.0, 0.0, 0.0))
        self.assertEqual(env.tray_rotations, [(1, 500)])
        self.assertEqual(env.xzr_moves, [(0.0, 150.0, 70.0), (32.9, 150.0, 222.4)])
        self.assertEqual(env.gripper_actions, ["open", "closed", "open"])
        self.assertEqual(st["last_result"]["placed_slot"], 1)
        self.assertEqual(st["tray_slot"], 2)
        self.assertAlmostEqual(env.z, 150.0, places=1)

    def test_full_grab_reanchors_ops_after_turntable_alignment(self):
        env = _FakeServoEnv(z=150.0, x=38.0, r=0.0)
        # Turntable offset forces >100mm chassis travel during align stage,
        # which would saturate tracking fence_y_mm=130mm if OPS weren't re-anchored.
        env.tt_err_u_px = 900.0
        env.tt_err_v_px = 0.0
        env.err_u_px = 0.0
        env.err_v_px = 0.0
        runner = env.make_runner()

        runner.start(
            mode="full_grab",
            color=4,
            below_center_grab_mode=False,
            align_turntable_first=True,
            freeze_chassis_after_align=False,
            align_fence_mm=250.0,
            fence_y_mm=100.0,
            align_tol_px=35.0,
            align_hold_s=0.05,
            lock_hold_s=0.05,
            place_in_tray=False,
        )
        st = _wait_done(runner)
        self.assertEqual(st["state"], "done")
        # Alignment moved ~150mm, then tracking re-anchored OPS and tracked err_u=60px (~10mm)
        self.assertLess(abs(env.err_u_px), 25.0)
        self.assertLess(abs(st["live"]["dy_mm"]), 60.0)

    def test_full_grab_freezes_chassis_after_turntable_alignment(self):
        """圆心对位稳定后底盘必须停止，抓取全程只由机械臂完成。"""
        env = _FakeServoEnv(z=150.0, x=38.0, r=0.0)
        # 对位零偏差：阶段 1 不动底盘，这样阶段 2 开始时物料仍在抓取窗口内。
        env.tt_err_u_px = 0.0
        env.tt_err_v_px = 0.0
        env.err_u_px = 0.0
        env.err_v_px = 90.0

        # 记录进入物料追踪模式后的所有底盘指令（即阶段 2 全部指令）。
        frozen_cmds: list[tuple[float, float, float]] = []
        orig_publish = env.publish_cmd_vel

        def _spy_publish(vx: float, vy: float, wz: float) -> None:
            if env.vision_mode == "material":
                frozen_cmds.append((vx, vy, wz))
            orig_publish(vx, vy, wz)

        env.publish_cmd_vel = _spy_publish
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 本用例覆盖旧的极坐标/雅可比路径

        runner.start(
            mode="full_grab",
            color=4,
            below_center_grab_mode=False,
            align_turntable_first=True,
            freeze_chassis_after_align=True,
            observe_x_mm=25.0,
            align_tol_px=35.0,
            align_hold_s=0.05,
            lock_hold_s=0.06,
            grab_z_mm=50.0,
            place_in_tray=False,
        )
        st = _wait_done(runner)

        self.assertEqual(st["state"], "done")
        # 阶段 2 期间底盘一条非零指令都不许发。
        self.assertTrue(frozen_cmds, "阶段 2 应当发布过底盘指令")
        self.assertEqual([c for c in frozen_cmds if c != (0.0, 0.0, 0.0)], [])
        # 底盘冻结后，深度误差仍然由机械臂 X 轴闭环修正。
        self.assertTrue(env.xvel_seen_during_descent)
        self.assertFalse(env.vy_seen_during_descent)

    def test_freeze_lock_timeout_blocks_instead_of_waiting_forever(self):
        """底盘冻结后 err_u 无法修正，等不到窗口必须以显式故障结束。"""
        env = _FakeServoEnv(z=150.0, x=38.0, r=0.0)
        env.tt_err_u_px = 0.0
        env.tt_err_v_px = 0.0
        env.err_u_px = 200.0  # 远超 lock_tol_u_px，冻结底盘后不可能收敛
        env.err_v_px = 0.0
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 本用例覆盖旧的极坐标/雅可比路径

        runner.start(
            mode="full_grab",
            color=4,
            below_center_grab_mode=False,
            align_turntable_first=True,
            freeze_chassis_after_align=True,
            freeze_lock_timeout_s=0.4,
            align_tol_px=35.0,
            align_hold_s=0.05,
            place_in_tray=False,
        )
        st = _wait_done(runner)

        self.assertEqual(st["state"], "blocked")
        self.assertEqual(st["reason"], "freeze_lock_timeout")
        self.assertEqual(env.gripper_actions, ["open"])

    def test_search_moves_chassis_until_disk_is_well_framed(self):
        """看不到圆盘时底盘要主动去找；看清之后停下并完成对位。"""
        env = _FakeServoEnv(z=150.0, x=25.0, r=70.0)
        env.tt_detected = False            # 一开始画面里没有圆盘
        env.tt_err_u_px = 0.0
        env.tt_err_v_px = 0.0

        moves: list[tuple[float, float]] = []
        orig = env.publish_cmd_vel

        def _hook(vx: float, vy: float, wz: float) -> None:
            if math.hypot(vx, vy) > 1.0:
                moves.append((vx, vy))
                if len(moves) >= 3:        # 已经走了一步 => 让圆盘进入视野
                    env.tt_detected = True
                    # 搜到之后把场景拉回参考位（模拟“对准位就在眼前”）
                    env.tt_err_u_px = 0.0
                    env.tt_err_v_px = 0.0
            orig(vx, vy, wz)

        env.publish_cmd_vel = _hook
        runner = env.make_runner()
        runner.configure(
            observe_x_mm=25.0,
            observe_r_deg=70.0,
            observe_z_mm=145.0,
            safe_z_mm=145.0,
            align_fence_mm=60.0,
            align_max_vel_mm_s=60.0,
            align_tol_px=12.0,
            align_hold_s=0.05,
            search_enabled=True,
            search_eval_timeout_s=0.3,
            search_step_mm=10.0,
            search_max_steps=4,
            search_settle_s=0.05,
            search_vel_mm_s=20.0,
        )
        runner.start(mode="align_only", color=4)
        st = _wait_done(runner, timeout_s=8.0)

        self.assertEqual(st["state"], "done")
        self.assertEqual(st["reason"], "align_completed")
        self.assertTrue(moves, "没检测到圆盘时底盘必须移动去找")
        # 默认方向 90°（车体左向）=> vy 为正、vx 约为 0
        self.assertTrue(all(abs(vy) > 1.0 and abs(vx) < 1.0 for vx, vy in moves),
                        f"搜圆方向应为车体 +y，实际 {moves[:3]}")
        self.assertEqual(env.cmd_vels[-1], (0.0, 0.0, 0.0))

    def test_search_disabled_keeps_waiting_like_before(self):
        """关掉搜圆后保持旧行为：不动底盘，等不到就超时。"""
        env = _FakeServoEnv(z=150.0, x=25.0, r=70.0)
        env.tt_detected = False
        runner = env.make_runner()
        runner.configure(
            search_enabled=False,
            align_timeout_s=2.0,
            align_fence_mm=60.0,
        )
        runner.start(mode="align_only", color=4)
        st = _wait_done(runner, timeout_s=8.0)

        self.assertEqual(st["state"], "blocked")
        self.assertEqual(st["reason"], "turntable_align_timeout")
        self.assertEqual([c for c in env.cmd_vels if math.hypot(c[0], c[1]) > 1.0], [])

    def test_arm_jacobian_servo_drives_material_to_gripper_center(self):
        """实测雅可比伺服：由像素残差反解 X/R，迭代到夹爪中心后再下压抓。"""
        env = _FakeServoEnv(z=145.0, x=0.0, r=70.0)
        jac = dict(du_dx=-0.03, dv_dx=5.77, du_dr=-10.53, dv_dr=1.34)
        tgt_u, tgt_v = 800.0, 600.0

        def read_mats():
            with env.lock:
                x, r = float(env.x), float(env.r)
            u = 500.0 + jac["du_dx"] * x + jac["du_dr"] * (r - 70.0)
            v = 620.0 + jac["dv_dx"] * x + jac["dv_dr"] * (r - 70.0)
            return ([{"color_id": 4, "center_x": u, "center_y": v, "area_px": 9000.0,
                      "radius": 52.0, "stable": True}], env.clock.now())

        env.read_materials = read_mats
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 本用例覆盖旧的极坐标/雅可比路径
        runner.configure(
            align_turntable_first=False,
            below_center_grab_mode=True,
            use_arm_jacobian=True,
            arm_jac_du_dx=jac["du_dx"], arm_jac_dv_dx=jac["dv_dx"],
            arm_jac_du_dr=jac["du_dr"], arm_jac_dv_dr=jac["dv_dr"],
            target_u=tgt_u, target_v=tgt_v,
            observe_x_mm=0.0, observe_r_deg=70.0, observe_z_mm=145.0, safe_z_mm=145.0,
            grab_z_mm=50.0, place_in_tray=False,
            arm_servo_tol_px=30.0, arm_servo_max_iters=4,
        )
        runner.start(mode="full_grab", color=4)
        st = _wait_done(runner, timeout_s=8.0)

        self.assertEqual(st["state"], "done")
        lr = st["last_result"]
        self.assertLessEqual(lr["servo_final_err_px"], 30.0)
        # 理论反解：dX=+3.15mm, dR=-28.50° => X≈3.15, R≈41.50
        self.assertAlmostEqual(lr["servo_grab_x_mm"], 3.15, delta=1.5)
        self.assertAlmostEqual(lr["servo_grab_r_deg"], 41.50, delta=2.0)
        self.assertAlmostEqual(env.z, 145.0, places=1)   # 抓完抬回安全高度

    def test_confirm_grab_presses_when_target_already_within_window(self):
        """单帧确认：目标停稳且在窗口内时不做修正，直接下压抓取。"""
        env = _FakeServoEnv(z=145.0, x=0.0, r=70.0)
        env.err_u_px = 30.0
        env.err_v_px = -20.0
        runner = env.make_runner()
        runner.configure(
            confirm_grab_mode=True,
            require_motion_first=False,
            align_turntable_first=False,
            below_center_grab_mode=True,
            place_in_tray=False,
            target_u=960.0, target_v=540.0,
            confirm_tol_px=60.0,
            safe_z_mm=145.0,
            grab_z_mm=50.0,
        )
        runner.start(mode="full_grab", color=4)
        st = _wait_done(runner, timeout_s=8.0)

        self.assertEqual(st["state"], "done")
        lr = st["last_result"]
        self.assertFalse(lr["confirm_corrected"], lr)
        self.assertAlmostEqual(lr["confirm_err_px"], math.hypot(30.0, 20.0), delta=1.0)
        # 只允许“到观测位”这一次联动，不应有修正动作
        self.assertLessEqual(len(env.xzr_moves), 1, env.xzr_moves)
        self.assertAlmostEqual(env.z, 145.0, places=1)   # 抓完抬回安全高度

    def test_confirm_grab_does_single_correction_when_target_far(self):
        """单帧确认：目标离夹爪中心太远时，只做一次雅可比修正再下压。"""
        env = _FakeServoEnv(z=145.0, x=0.0, r=70.0)
        # 物料像素随臂位姿变化（真实情况就是这样）：在 X=0,R=70 时偏左 200px，
        # 修正之后残差应该收敛，这样 A（下压前复检）和 B（下压中检查点）都能通过。
        jac = dict(du_dx=-0.03, dv_dx=5.77, du_dr=-10.53, dv_dr=1.34)

        def read_mats():
            with env.lock:
                x = float(env.x)
                r = float(env.r)
            u = 760.0 + jac["du_dx"] * x + jac["du_dr"] * (r - 70.0)
            v = 540.0 + jac["dv_dx"] * x + jac["dv_dr"] * (r - 70.0)
            return ([{"color_id": 4, "center_x": u, "center_y": v, "area_px": 9000.0,
                      "radius": 52.0, "stable": True}], env.clock.now())

        env.read_materials = read_mats
        runner = env.make_runner()
        runner.configure(
            confirm_grab_mode=True,
            require_motion_first=False,
            align_turntable_first=False,
            below_center_grab_mode=True,
            place_in_tray=False,
            target_u=960.0, target_v=540.0,
            confirm_tol_px=60.0,
            safe_z_mm=145.0,
            grab_z_mm=50.0,
        )
        runner.start(mode="full_grab", color=4)
        st = _wait_done(runner, timeout_s=8.0)

        self.assertEqual(st["state"], "done")
        lr = st["last_result"]
        self.assertTrue(lr["confirm_corrected"], lr)
        # eu=200, ev=0 -> dX=+4.41mm, dR=-19.01° (实测雅可比反解)
        last_x, last_z, last_r = env.xzr_moves[-1]
        # 下压现在会先到检查点(Z=130)再到底，检查点也走 axis_moves
        self.assertTrue(any(m[0] == 0 and abs(m[1] - 130.0) < 0.1 for m in env.axis_moves),
                        env.axis_moves)
        self.assertAlmostEqual(last_x, 4.41, delta=0.3)
        self.assertAlmostEqual(last_r, 50.99, delta=0.6)

    def test_track_grab_alias_survives_vision_loss_during_close_descent(self):
        env = _FakeServoEnv(z=150.0, x=38.0, r=0.0)
        env.err_u_px = 5.0
        env.err_v_px = 5.0
        env.blind_drop_vision = True
        runner = env.make_runner()

        runner.start(
            mode="track_grab",
            color=4,
            below_center_grab_mode=False,
            align_turntable_first=False,
            place_in_tray=False,
            lock_hold_s=0.06,
            grab_z_mm=50.0,
        )
        st = _wait_done(runner)
        self.assertEqual(st["state"], "done")
        self.assertEqual(env.gripper_actions, ["open", "closed"])
        self.assertEqual(env.tray_rotations, [])

    def test_teach_helpers_and_preview_tray(self):
        env = _FakeServoEnv(z=91.98, x=32.9, r=222.4)
        runner = env.make_runner()

        taught = env.teach_tray(env.x, env.r, env.z)
        self.assertTrue(taught.saved)
        self.assertAlmostEqual(taught.x, 32.9, places=2)
        self.assertAlmostEqual(taught.r, 222.4, places=2)
        self.assertAlmostEqual(taught.work_z, 91.98, places=2)

        with env.lock:
            env.z = 150.0
        runner.start_preview_tray(slot=2)
        st_prev = _wait_done(runner)
        self.assertEqual(st_prev["state"], "done")
        self.assertEqual(st_prev["reason"], "preview_tray_ok")
        self.assertEqual(env.tray_rotations, [(2, 500)])
        self.assertEqual(env.xzr_moves, [(32.9, 150.0, 222.4)])
        self.assertEqual(env.gripper_actions, [])

        with env.lock:
            env.z = 50.88
        st_z = runner.teach_grab_z()
        self.assertAlmostEqual(st_z["config"]["grab_z_mm"], 50.88, places=2)

        env.err_u_px = -25.5
        env.err_v_px = 14.0
        mats, mat_rx = env.read_materials()
        st_uv = runner.teach_target_uv(mats, mat_rx, color_id=4)
        self.assertAlmostEqual(st_uv["config"]["target_u"], 934.5, places=1)
        self.assertAlmostEqual(st_uv["config"]["target_v"], 554.0, places=1)

        env.tt_err_u_px = 12.0
        env.tt_err_v_px = -8.0
        tt, tt_rx = env.read_turntable()
        st_tt = runner.teach_turntable_ref(tt, tt_rx)
        self.assertFalse(st_tt["config"]["turntable_use_auto_ref"])
        self.assertAlmostEqual(st_tt["config"]["turntable_ref_u"], 972.0, places=1)
        self.assertAlmostEqual(st_tt["config"]["turntable_ref_v"], 292.0, places=1)

    def test_teach_observe_pose_and_go_observe(self):
        env = _FakeServoEnv(z=148.0, x=5.0, r=68.5)
        runner = env.make_runner()

        st_obs = runner.teach_observe_pose()
        self.assertTrue(st_obs["config"]["use_observe_pose"])
        self.assertAlmostEqual(st_obs["config"]["observe_x_mm"], 5.0, places=2)
        self.assertAlmostEqual(st_obs["config"]["observe_r_deg"], 68.5, places=2)
        self.assertAlmostEqual(st_obs["config"]["observe_z_mm"], 148.0, places=2)

        with env.lock:
            env.x = 30.0
            env.r = 0.0
            env.z = 120.0
        runner.start_go_observe()
        st_go = _wait_done(runner)
        self.assertEqual(st_go["state"], "done")
        self.assertEqual(st_go["reason"], "go_observe_ok")
        self.assertEqual(env.xzr_moves, [(5.0, 148.0, 68.5)])
        self.assertEqual(env.gripper_actions, ["open"])

    def test_use_observe_pose_then_move_to_start_pose(self):
        env = _FakeServoEnv(z=150.0, x=20.0, r=10.0)
        env.tt_err_u_px = 60.0
        env.tt_err_v_px = -50.0
        env.err_u_px = 20.0
        env.err_v_px = 15.0
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 本用例覆盖旧的极坐标/雅可比路径

        runner.start(
            mode="full_grab",
            color=4,
            below_center_grab_mode=False,
            use_observe_pose=True,
            observe_x_mm=0.0,
            observe_r_deg=70.0,
            observe_z_mm=150.0,
            move_to_start_pose=True,
            start_x_mm=38.0,
            start_r_deg=0.0,
            start_z_mm=150.0,
            place_in_tray=False,
            align_hold_s=0.05,
            lock_hold_s=0.05,
        )
        st = _wait_done(runner)
        self.assertEqual(st["state"], "done")
        self.assertEqual(env.xzr_moves, [(0.0, 150.0, 70.0), (38.0, 150.0, 0.0)])
        self.assertAlmostEqual(env.r, 0.0, places=2)

    def test_ops_optional_vs_required(self):
        env = _FakeServoEnv(with_ops=False)
        env.err_u_px = 0.0
        env.err_v_px = 0.0
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 覆盖旧路径

        runner.start(
            mode="full_grab",
            color=4,
            observe_x_mm=25.0,
            align_turntable_first=False,
            place_in_tray=False,
            require_ops=False,
            still_dwell_s=0.05,
        )
        st = _wait_done(runner)
        self.assertEqual(st["state"], "done")

        with self.assertRaisesRegex(RuntimeError, "ops_odom_unavailable"):
            runner.start(mode="track_only", color=4, require_ops=True)

    def test_blocks_uncalibrated_tray_and_aborts_if_z_drops_or_unhomed(self):
        env = _FakeServoEnv(z=150.0, x=38.0, r=0.0)
        runner = env.make_runner()
        with self.assertRaisesRegex(RuntimeError, "请先示教装盘位"):
            runner.start(mode="full_grab", color=4, place_in_tray=True)

        runner.start(mode="track_only", color=4)
        time.sleep(0.02)
        with env.lock:
            env.z = 10.0
        st = _wait_done(runner)
        self.assertEqual(st["state"], "blocked")
        self.assertIn("z_below_safe_height", st["reason"])
        self.assertEqual(env.cmd_vels[-1], (0.0, 0.0, 0.0))

        env2 = _FakeServoEnv(z=150.0, x=38.0, r=0.0)
        runner2 = env2.make_runner()
        runner2.start(mode="track_only", color=4)
        time.sleep(0.02)
        with env2.lock:
            env2.homed = False
        st2 = _wait_done(runner2)
        self.assertEqual(st2["state"], "blocked")
        self.assertEqual(st2["reason"], "arm_unhomed")

    def test_below_center_region_filter_and_polar_xr_solver(self):
        # Strictly below center (cx=600, cy=150, r=300)
        self.assertFalse(is_below_turntable_center(600.0, 100.0, 600.0, 150.0, 300.0))
        self.assertFalse(is_below_turntable_center(600.0, 165.0, 600.0, 150.0, 300.0, min_dv_px=20.0))
        self.assertFalse(is_below_turntable_center(1100.0, 350.0, 600.0, 150.0, 300.0, half_width_px=420.0))
        self.assertTrue(is_below_turntable_center(620.0, 380.0, 600.0, 150.0, 300.0))

        # Polar IK at obs_x=25, obs_r=70, L0=110, ppm=5.2, du=+52 (+10mm tangential), dv=+52 (+10mm radial)
        # Reference is turntable center (960, 540); below-center mode uses below_sign_x=+1.0
        x_t, r_t, ok, reason = solve_below_center_xr(
            1012.0, 592.0,
            obs_x_mm=25.0, obs_r_deg=70.0,
            target_u=960.0, target_v=540.0,
            px_per_mm_u=5.2, px_per_mm_v=5.2, polar_l0_mm=110.0,
            sign_x=1.0, sign_r=1.0,
            x_min_mm=2.0, x_max_mm=76.0, r_min_deg=-180.0, r_max_deg=360.0,
        )
        self.assertTrue(ok)
        self.assertEqual(reason, "ok")
        self.assertAlmostEqual(x_t, 35.34, places=2)
        self.assertAlmostEqual(r_t, 73.95, places=1)

        # Out-of-bounds X rejected. obs_x=25 + L0=110 时基准径向 135mm，
        # 反解后的总长必须超过 110+76=186mm 才算越界 → dv 需 > 265px，取 dv=+300px。
        _xb, _rb, ok_bad, bad_reason = solve_below_center_xr(
            960.0, 840.0,
            obs_x_mm=25.0, obs_r_deg=70.0,
            target_u=960.0, target_v=540.0,
            px_per_mm_u=5.2, px_per_mm_v=5.2, polar_l0_mm=110.0,
            sign_x=1.0, sign_r=1.0,
            x_min_mm=2.0, x_max_mm=76.0, r_min_deg=-180.0, r_max_deg=360.0,
        )
        self.assertFalse(ok_bad)
        self.assertEqual(bad_reason, "x_out_of_range")
        self.assertGreater(_xb, 76.0)

    def test_below_center_default_full_grab_with_written_tuning_and_no_speed_caps(self):
        env = _FakeServoEnv(z=150.0, x=10.0, r=0.0)
        env.arm_tuning = {
            "0": {"speed_mm_s": 500.0, "accel_mm_s2": 2000.0},
            "1": {"speed_mm_s": 400.0, "accel_mm_s2": 1500.0},
            "2": {"speed_mm_s": 350.0, "accel_mm_s2": 1400.0},
        }
        env.tt_err_u_px = 45.0
        env.tt_err_v_px = -30.0
        # Two green materials: large one ABOVE turntable center (must be ignored), smaller one BELOW center
        env.custom_materials = [
            {"color_id": 4, "center_x": 960.0, "center_y": 140.0, "area_px": 20000.0, "radius": 60.0, "stable": True},
            {"color_id": 4, "center_x": 1012.0, "center_y": 592.0, "area_px": 9000.0, "radius": 150.0, "stable": True},
        ]
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 本用例覆盖旧的极坐标/雅可比路径

        st_cfg = runner.configure(
            align_max_vel_mm_s=800.0,
            max_vy_mm_s=900.0,
            max_vx_mm_s=700.0,
            max_yaw_deg_s=180.0,
        )
        env.teach_tray(17.99, 224.33, 95.0)
        self.assertEqual(st_cfg["config"]["align_max_vel_mm_s"], 800.0)
        self.assertEqual(st_cfg["config"]["max_vy_mm_s"], 900.0)
        self.assertEqual(st_cfg["config"]["max_vx_mm_s"], 700.0)
        self.assertEqual(st_cfg["config"]["max_yaw_deg_s"], 180.0)

        mat_cmds: list[tuple[float, float, float]] = []
        orig_pub = env.publish_cmd_vel

        def _spy(vx: float, vy: float, wz: float) -> None:
            if env.vision_mode == "material":
                mat_cmds.append((vx, vy, wz))
            orig_pub(vx, vy, wz)

        env.publish_cmd_vel = _spy
        runner.start(
            mode="full_grab",
            color=4,
            observe_x_mm=0.0,
            observe_r_deg=70.0,
            observe_z_mm=150.0,
            grab_z_mm=52.5,
            use_arm_jacobian=False,   # 这个用例覆盖旧解析解算路径
            px_per_mm_u=7.29,
            px_per_mm_v=7.29,
            polar_l0_mm=110.0,
            sign_x=-1.0,
            sign_r=1.0,
            align_tol_px=35.0,
            align_hold_s=0.05,
            still_dwell_s=0.06,
            place_in_tray=True,
            tray_slot=0,
            auto_next_slot=True,
            require_ops=False,
            use_ops_fence=False,
        )
        st = _wait_done(runner)

        self.assertEqual(st["state"], "done")
        self.assertEqual(env.vision_modes_seen, ["turntable", "material"])
        self.assertEqual([c for c in mat_cmds if c != (0.0, 0.0, 0.0)], [])
        # 抓料位来自实时解算，期望值不硬编码（标定一变就会集体失真）。
        # 这里只校验结构 + 抓料位与结果自洽 + 落在臂行程内。
        self.assertEqual(len(env.xzr_moves), 4)
        self.assertEqual(env.xzr_moves[0], (0.0, 150.0, 70.0))      # 观测位
        self.assertEqual(env.xzr_moves[2], (17.99, 150.0, 224.33))  # 托盘
        self.assertEqual(env.xzr_moves[3], (0.0, 150.0, 70.0))      # 回观测位
        grab_x, grab_z, grab_r = env.xzr_moves[1]
        self.assertEqual(grab_z, 150.0)
        self.assertAlmostEqual(grab_x, st["last_result"]["solved_x_mm"], places=2)
        self.assertAlmostEqual(grab_r, st["last_result"]["solved_r_deg"], places=2)
        self.assertGreaterEqual(grab_x, 2.0)
        self.assertLessEqual(grab_x, 76.0)
        for _, _, _, sx, ax, sz, az, sr, ar in env.xzr_tune_moves:
            self.assertEqual((sx, ax, sz, az, sr, ar), (4000, 1500, 5000, 2000, 3500, 1400))
        self.assertEqual(
            env.axis_moves,
            [(0, 52.5, 5000, 2000), (0, 150.0, 5000, 2000), (0, 95.0, 5000, 2000), (0, 150.0, 5000, 2000)],
        )
        self.assertEqual(env.gripper_actions, ["open", "closed", "open"])
        self.assertEqual(st["last_result"]["placed_slot"], 0)
        self.assertEqual(st["tray_slot"], 1)

    def test_solve_preview_updates_live_xr_without_moving_or_descending(self):
        env = _FakeServoEnv(z=150.0, x=25.0, r=70.0)
        # Material below turntable center (cy=300, so mv=350 is 50px below center)
        env.custom_materials = [
            {"color_id": 4, "center_x": 1012.0, "center_y": 350.0, "area_px": 9000.0, "radius": 150.0, "stable": True},
        ]
        runner = env.make_runner()

        runner.start(
            mode="solve_preview",
            color=4,
            observe_x_mm=25.0,
            observe_r_deg=70.0,
            observe_z_mm=150.0,
            px_per_mm_u=5.2,
            px_per_mm_v=5.2,
            polar_l0_mm=110.0,
            sign_x=-1.0,
            sign_r=1.0,
        )
        deadline = time.monotonic() + 2.0
        lv = {}
        while time.monotonic() < deadline:
            st = runner.status()
            lv = st["live"]
            if lv.get("solved_in_bounds"):
                break
            time.sleep(0.005)
        self.assertTrue(lv.get("solved_in_bounds"), f"not solved_in_bounds: {lv}")
        self.assertAlmostEqual(lv["solved_x_mm"], 34.96, places=2)
        self.assertAlmostEqual(lv["solved_r_deg"], 73.96, places=2)
        st_stop = runner.stop("preview_done")
        self.assertEqual(st_stop["state"], "idle")
        self.assertEqual(env.gripper_actions, [])
        self.assertEqual(env.axis_moves, [])

    def test_grab_all_loops_observe_center_grab_place_return_until_3_slots_full(self):
        self.check_three_slots([0, 1, 2])

    def test_three_slots_from_second(self):
        self.check_three_slots([1, 2, 0])

    def test_three_slots_from_third(self):
        self.check_three_slots([2, 0, 1])

    def check_three_slots(self, sequence):
        env = _FakeServoEnv(z=150.0, x=10.0, r=20.0)
        env.arm_tuning = {
            "0": {"speed_mm_s": 500, "accel_mm_s2": 2000},
            "1": {"speed_mm_s": 400, "accel_mm_s2": 1500},
            "2": {"speed_mm_s": 350, "accel_mm_s2": 1400},
        }
        # 3 sequential below-center materials arriving at different image spots
        items_by_round = [
            [{"color_id": 4, "center_x": 1012.0, "center_y": 592.0, "area_px": 9000.0, "radius": 150.0, "stable": True}],
            [{"color_id": 4, "center_x": 960.0, "center_y": 540.0, "area_px": 9000.0, "radius": 150.0, "stable": True}],
            [{"color_id": 4, "center_x": 908.0, "center_y": 592.0, "area_px": 9000.0, "radius": 150.0, "stable": True}],
        ]
        env.custom_materials = list(items_by_round[0])
        orig_move_gripper = env.move_gripper
        chassis_cmds_after_first_align: list[tuple[float, float, float]] = []
        round_idx = {"value": 0}

        def _hook_gripper(action: str, speed: int) -> None:
            orig_move_gripper(action, speed)
            if action == "closed":
                round_idx["value"] += 1
                if round_idx["value"] < len(items_by_round):
                    env.custom_materials = list(items_by_round[round_idx["value"]])
                else:
                    env.custom_materials = []

        orig_pub = env.publish_cmd_vel

        def _hook_cmd_vel(vx: float, vy: float, wz: float) -> None:
            if round_idx["value"] >= 1:
                chassis_cmds_after_first_align.append((vx, vy, wz))
            orig_pub(vx, vy, wz)

        env.move_gripper = _hook_gripper
        env.publish_cmd_vel = _hook_cmd_vel

        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 本用例覆盖旧的极坐标/雅可比路径
        runner.configure(
            observe_x_mm=0.0,
            observe_r_deg=70.0,
            observe_z_mm=150.0,
            grab_z_mm=52.5,
            px_per_mm_u=7.29,
            px_per_mm_v=7.29,
            polar_l0_mm=110.0,
            sign_x=-1.0,
            sign_r=1.0,
            align_hold_s=0.04,
            still_dwell_s=0.05,
            return_to_observe_after_place=True,
            use_arm_jacobian=False,   # 覆盖旧解析解算路径
        )
        env.teach_tray(17.99, 224.33, 95.0)

        runner.select_tray_slot(sequence[0])
        runner.start(mode="grab_all", color=4, grab_count=3)
        st = _wait_done(runner, timeout_s=6.0)

        self.assertEqual(st["state"], "done")
        self.assertEqual(st["reason"], "completed")
        self.assertEqual(st["grabbed_count"], 3)
        self.assertEqual(st["tray_slot"], sequence[0])
        self.assertEqual(
            env.vision_modes_seen,
            ["turntable", "material", "turntable", "material", "turntable", "material"],
        )
        self.assertEqual([c for c in chassis_cmds_after_first_align if c != (0.0, 0.0, 0.0)], [])
        self.assertEqual(env.tray_rotations, [(slot, 500) for slot in sequence])
        # 3 轮循环，每轮 = 回观测位 + 抓料位 + 入盘位，最后再回一次观测位。
        # 抓料位由实时解算给出，这里只校验结构、行程与观测/托盘位，不硬编码解算值。
        self.assertEqual(len(env.xzr_moves), 10)
        self.assertEqual(env.xzr_moves[0], (0.0, 150.0, 70.0))
        self.assertEqual(env.xzr_moves[-1], (0.0, 150.0, 70.0))
        for idx in (1, 4, 7):
            grab_x, grab_z, grab_r = env.xzr_moves[idx]
            self.assertEqual(grab_z, 150.0)
            self.assertTrue(2.0 <= grab_x <= 76.0, f"第 {idx // 3 + 1} 轮抓料 X={grab_x} 超出行程")
            self.assertAlmostEqual(grab_r, 70.0, delta=15.0)
        for idx in (2, 5, 8):
            self.assertEqual(env.xzr_moves[idx], (17.99, 150.0, 224.33))
        for _, _, _, sx, ax, sz, az, sr, ar in env.xzr_tune_moves:
            self.assertEqual((sx, ax, sz, az, sr, ar), (4000, 1500, 5000, 2000, 3500, 1400))

    def test_grab_all_stops_cleanly_with_turntable_cleared_when_fewer_items_remain(self):
        env = _FakeServoEnv(z=150.0, x=25.0, r=70.0)
        items_by_round = [
            [{"color_id": 4, "center_x": 960.0, "center_y": 540.0, "area_px": 9000.0, "radius": 150.0, "stable": True}],
            [{"color_id": 1, "center_x": 1012.0, "center_y": 592.0, "area_px": 9000.0, "radius": 150.0, "stable": True}],
        ]
        env.custom_materials = list(items_by_round[0])
        orig_move_gripper = env.move_gripper
        closes = {"count": 0}

        def _hook_gripper(action: str, speed: int) -> None:
            orig_move_gripper(action, speed)
            if action == "closed":
                closes["count"] += 1
                if closes["count"] < len(items_by_round):
                    env.custom_materials = list(items_by_round[closes["count"]])
                else:
                    env.custom_materials = []

        env.move_gripper = _hook_gripper
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 本用例覆盖旧的极坐标/雅可比路径
        runner.configure(
            observe_x_mm=25.0,
            observe_r_deg=70.0,
            observe_z_mm=150.0,
            grab_z_mm=52.5,
            align_hold_s=0.04,
            still_dwell_s=0.05,
            below_wait_timeout_s=0.25,
            return_to_observe_after_place=True,
            use_arm_jacobian=False,   # 覆盖旧解析解算路径
        )
        env.teach_tray(17.99, 224.33, 95.0)

        runner.start(mode="grab_all", colors=[4, 1, 2], tray_slot=0, grab_count=3)
        st = _wait_done(runner, timeout_s=6.0)

        self.assertEqual(st["state"], "done")
        self.assertEqual(st["reason"], "turntable_cleared")
        self.assertEqual(st["grabbed_count"], 2)
        self.assertTrue(st["last_result"]["cleared_early"])
        self.assertEqual(env.tray_rotations, [(0, 500), (1, 500)])
        self.assertEqual(st["tray_slot"], 2)
        # Returned to observe pose before checking for round 3, and remained at observe pose
        self.assertEqual(env.xzr_moves[-1], (25.0, 150.0, 70.0))

    def test_grab_all_with_real_board_config_values(self):
        env = _FakeServoEnv(z=145.0, x=0.0, r=0.0)
        env.arm_tuning = {
            "0": {"speed_mm_s": 300, "accel_mm_s2": 320},
            "1": {"speed_mm_s": 250, "accel_mm_s2": 160},
            "2": {"speed_mm_s": 80, "accel_mm_s2": 100},
        }
        # Exact target_uv on r1-lan: (787.17, 613.41) -> with observe=(25.0, 70.0), l0=110.0,
        # sign_x=-1, sign_r=1, px_per_mm=5.2, a material at (787.17, 613.41) stays centered at (25.0, 70.0)
        env.custom_materials = [
            {"color_id": 4, "center_x": 787.17, "center_y": 613.41, "area_px": 9000.0, "radius": 150.0, "stable": True},
        ]
        # Set fake turntable reference to match board's turntable_ref_u/v = (587.7, 129.6)
        env.tt_radius_px = 560.0
        orig_tt = env.read_turntable

        def _real_tt():
            d, ts = orig_tt()
            d["center_x_px"] = 587.7
            d["center_y_px"] = 129.6
            return d, ts

        env.read_turntable = _real_tt
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 覆盖旧路径
        runner.configure(
            observe_x_mm=0.0,
            observe_r_deg=70.0,
            observe_z_mm=149.99,
            safe_z_mm=145.0,
            grab_z_mm=50.88,
            turntable_ref_u=587.7,
            turntable_ref_v=129.6,
            target_u=787.17,
            target_v=613.41,
            px_per_mm_u=7.29,
            px_per_mm_v=7.29,
            polar_l0_mm=110.0,
            sign_x=-1.0,
            sign_r=1.0,
            align_hold_s=0.04,
            still_dwell_s=0.05,
            use_arm_jacobian=False,   # 覆盖旧解析解算路径
        )
        env.teach_tray(17.99, 224.33, 95.0, 3000)
        runner.start(mode="grab_all", color=4, tray_slot=0, grab_count=3)
        st = _wait_done(runner, timeout_s=6.0)

        self.assertEqual(st["state"], "done")
        self.assertEqual(st["reason"], "completed")
        self.assertEqual(env.tray_rotations, [(0, 3000), (1, 3000), (2, 3000)])
        for _, _, _, sx, ax, sz, az, sr, ar in env.xzr_tune_moves:
            self.assertEqual((sx, ax, sz, az, sr, ar), (2500, 160, 3000, 320, 800, 100))
        self.assertEqual(env.xzr_moves[0], (0.0, 149.99, 70.0))
        self.assertEqual(env.xzr_moves[-1], (0.0, 149.99, 70.0))
        self.assertEqual(env.axis_moves[0], (0, 145.0, 3000, 320))
        self.assertEqual(env.axis_moves[1], (0, 50.88, 3000, 320))
        self.assertEqual(env.axis_moves[2], (0, 145.0, 3000, 320))
        self.assertEqual(env.axis_moves[3], (0, 95.0, 3000, 320))
        self.assertEqual(env.axis_moves[4], (0, 145.0, 3000, 320))

    def test_align_turntable_holds_smooth_velocity_across_duplicate_vision_frames(self):
        env = _FakeServoEnv(z=145.0, x=25.0, r=70.0)
        env.tt_err_u_px = 60.0
        env.tt_err_v_px = -40.0
        orig_tt = env.read_turntable
        tt_state = {"calls": 0, "cached": None}

        def _throttled_tt():
            idx = tt_state["calls"]
            tt_state["calls"] += 1
            if idx % 3 == 0 or tt_state["cached"] is None:
                tt_state["cached"] = orig_tt()
            return tt_state["cached"]

        env.read_turntable = _throttled_tt
        runner = env.make_runner()
        runner.configure(
            observe_x_mm=25.0,
            observe_r_deg=70.0,
            observe_z_mm=145.0,
            safe_z_mm=145.0,
            align_fence_mm=150.0,
            align_max_vel_mm_s=60.0,
            align_tol_px=12.0,
            align_hold_s=0.05,
        )
        runner.start(mode="align_only", color=4)
        st = _wait_done(runner, timeout_s=6.0)

        self.assertEqual(st["state"], "done")
        import math
        # Between initial motion onset and deceleration near target, duplicate frames must NOT zero cmd_vel
        speeds = [math.hypot(vx, vy) for vx, vy, _ in env.cmd_vels]
        nz_idx = [i for i, spd in enumerate(speeds) if spd > 1.0]
        fast_idx = [i for i, spd in enumerate(speeds) if spd > 10.0]
        self.assertTrue(len(fast_idx) >= 3)
        mid_slice = env.cmd_vels[nz_idx[0]:fast_idx[-1] + 1]
        self.assertTrue(all(math.hypot(vx, vy) > 1.0 for vx, vy, _ in mid_slice))

    def test_below_center_grab_all_without_align_skips_chassis_motion_enable(self):
        env = _FakeServoEnv(z=145.0, x=25.0, r=70.0)
        motion_calls: list[bool] = []

        def _blocked_motion(enabled: bool):
            motion_calls.append(bool(enabled))
            return False, "下位机处于急停或安全故障"

        env.set_motion_enabled = _blocked_motion
        env.custom_materials = [
            {"color_id": 4, "center_x": 960.0, "center_y": 540.0, "area_px": 9000.0, "radius": 150.0, "stable": True},
        ]
        runner = env.make_runner()
        runner.configure(confirm_grab_mode=False)  # 覆盖旧路径
        runner.configure(
            align_turntable_first=False,
            below_center_grab_mode=True,
            use_arm_jacobian=False,   # 这个用例只验证“纯臂路径不动底盘”，与解算方式无关
            observe_x_mm=25.0,
            observe_r_deg=70.0,
            observe_z_mm=145.0,
            safe_z_mm=145.0,
            grab_z_mm=50.88,
            still_dwell_s=0.04,
            align_hold_s=0.03,
        )
        env.teach_tray(17.99, 224.33, 95.0)

        # Solve preview must not touch chassis motion enable
        runner.start(mode="solve_preview", color=4)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if runner.status()["live"].get("solved_in_bounds"):
                break
            time.sleep(0.005)
        runner.stop("done_preview")
        if runner._thread is not None:
            runner._thread.join(timeout=2.0)
        self.assertEqual(motion_calls, [])

        # Arm-only grab_all (align_turntable_first=False) must succeed even when chassis motion_ready is False
        runner.start(mode="grab_all", color=4, tray_slot=0, grab_count=2)
        st = _wait_done(runner, timeout_s=6.0)
        self.assertEqual(st["state"], "done")
        self.assertEqual(st["grabbed_count"], 2)
        self.assertEqual(env.tray_rotations, [(0, 500), (1, 500)])
        self.assertEqual(motion_calls, [])


if __name__ == "__main__":
    unittest.main()


