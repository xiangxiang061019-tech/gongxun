"""Station choreography shared by competition runs and the operator's bench controls."""

from __future__ import annotations

import math
import sys
from dataclasses import replace
from .arm_executor import ring_z_ready, RING_Z_READBACK_TOL_MM
from .drive_plan import distance, wrap, projected_extents, SWEEP_MARGIN
from .camera_ops_extrinsic import active
from . import camera_station
from .look_and_move import LookAndMoveAligner, NoTarget, Alignment, CaptureError
from .station_calibration import (
    CalibrationError, FIXED, RAW, check_ring_geometry, mapping_from, profile, view_pose,
    angle, line_delta,
)
from .workcell_config import arm_detail, arm_feedback, checked, number
from .ring_assist import RingTarget, check_envelope, check_shift
from .station_nudge import MotionError, body_target, displacement, safe_target, turntable_clearance


class StationSession:
    def __init__(self, stage, nominal, *, motion, arm, store, poses, position,
                 wait_arm, vision, read_frame, event, update, fallback=lambda: False,
                 enable=lambda: None, reload_vision=lambda: None, layer=None, align_only=False):
        self.stage = stage
        self.nominal = nominal
        self.layer = layer or profile(stage)
        self.align_only = align_only
        if self.layer != profile(stage) and (stage, self.layer) != ("STORAGE_2", "rings"):
            raise CalibrationError("观测层与工位不一致")
        self.motion = motion
        self.arm = arm
        self.store = store
        self._poses = poses
        self._position = position
        self.wait_arm = wait_arm
        self.vision = vision
        self.event = event
        self.update = update
        self.allow_fallback = fallback
        self.enable = enable
        self.reload_vision = reload_vision
        self.align = LookAndMoveAligner(motion, read_frame, event=event, restart=self._observe_mode)
        self.view = view_pose(poses(), self.layer)
        self._lock = None
        self._pull_since = None
        self._settle_since = None
        self.motion._arm_check = self._arm_check
        self.motion.limit = self._limit
        self.motion.turntable = self.layer == "turntable"
        self.locked_circle = None
        self._ring_origin = None
        self._ring_lock = False
        self._transferring = False
        self._park_z = None
        self.ring_targets = {}
        self._direct = self._direct_origin = self.next_leg = None
        self._calibrating_camera = False
        self._capture_layer = None
        self._recentering = False
        self.local_bench = False
        self.recover_view = None
        self.ops_limits = (.15, 12.)

    def _limit(self, pose, view=None):
        calibrating = self.stage in FIXED and getattr(self, "_calibrating_camera", False)
        # In particular a scan never takes the chassis across a station lane.
        if self.stage in RAW:
            if getattr(self, "_recentering", False):
                self._raw_return_limit(pose)
            elif abs(pose.y-self.nominal.y) > .140000001 or not (
                    -.055000001 <= pose.x-self.nominal.x <= .125000001):
                raise MotionError("原料区微动超过车道或径向 -55..+125 mm 边界")
        elif self.stage == "QR_SCAN":
            if abs(pose.x-self.nominal.x) > .140000001 or abs(pose.y-self.nominal.y) > .020:
                raise MotionError("扫码微动越出车道")
        elif calibrating:
            x, y, yaw = displacement(self.nominal, pose)
            if not (abs(x) <= 220. and abs(y) <= 170. and abs(yaw) <= 21.):
                raise MotionError("外参标定车位越过局部包络")
            if self.local_bench:
                origin = camera_station.local_origin(self.motion.field, self.nominal)
                camera_station.check_local_delta(*displacement(origin, pose))
        elif self.stage in FIXED:
            check_envelope(self.nominal, pose)
            if self._ring_origin is not None:
                check_shift(self._ring_origin, pose)
        elif distance(pose, self.nominal) > .17:
            raise MotionError("不在所选工位附近，禁止微动")
        if not calibrating and abs(wrap(pose.yaw-self.nominal.yaw)) > math.radians(12.):
            raise MotionError("当前朝向与所选工位不符")
        view = self._lock if view is None else view
        if view and self.layer == "turntable":
            # Camera/slide overhang is above the target. Check the outer
            # walls as well as the chassis footprint against the costmap.
            f = self.motion.field
            # Reserve the full permitted X deflection, even between feedback frames.
            extension = (abs(view["x"])+2.)*.001
            if getattr(f, "layout", None):
                # The map includes a 150 mm outer raster border. Project the
                # locked chassis at the measured yaw onto the *physical* walls.
                ex, ey = projected_extents(f, pose.yaw)
                gap = min(min(pose.x, 2.4-pose.x)-ex, min(pose.y, 2.4-pose.y)-ey)
            else:
                gap = min(f.x1-pose.x, pose.x-f.x0, f.y1-pose.y, pose.y-f.y0) - f.radius
            if gap < extension + SWEEP_MARGIN:
                raise MotionError("伸臂状态下外墙净空不足")

    def _raw_return_limit(self, pose):
        # StationMotion.sample publishes its _last reading immediately before
        # invoking limit(item.pose). A feedback sample is not a command.
        # _move passes a separate target after wait(before_move=True).
        start = getattr(getattr(self.motion, "_last", None), "pose", None)
        dx, dy = pose.x-self.nominal.x, pose.y-self.nominal.y
        if not (-.070000001 <= dx <= .125000001 and abs(dy) <= .155000001):
            raise MotionError("原料区离站超过车道 ±155 mm 或径向 -70..+125 mm 边界")
        if pose is start:
            # The unchanged sample() checks predicted stopping clearance next.
            return
        if start is None:
            raise MotionError("原料区离站缺少当前 OPS 起点")
        sx, sy = start.x-self.nominal.x, start.y-self.nominal.y
        if (abs(dx) > abs(sx)+1e-9 or abs(dy) > abs(sy)+1e-9
                or (abs(dy) > .138000001 and abs(dy) >= abs(sy)-1e-9)
                or ((dx < -.055000001 or abs(dy) > .140000001)
                    and abs(dx)+abs(dy) >= abs(sx)+abs(sy)-1e-9)):
            raise MotionError("原料区离站只允许向标称点回正")
        field = self.motion.field
        safe_target(field, start, pose, exact=True, turntable=True)
        if not field.permits(start, pose, SWEEP_MARGIN):
            raise MotionError("原料区离站沿途扫掠净空不足")

    def _arm_check(self, *, moving=False):
        """Return a static wait reason. A fault or loss of lock never waits."""
        if self._lock is None:
            return
        snapshot = self._position()
        now = self.motion.now()
        try:
            axes = arm_feedback(snapshot, now, lock=self._lock)
        except RuntimeError as exc:
            raise MotionError(str(exc)) from exc
        if self._calibrating_camera or (self._direct and not self._ring_lock):
            self.arm.require_shift_gripper()
        if self._ring_lock:
            self.arm.require_shift_gripper(moving_check=moving)
            try:
                target_z = number(axes["z"][1].get("target"), "Z 目标")
            except (TypeError, ValueError, OverflowError) as exc:
                raise MotionError("直行补行程 Z 目标无效，已停机") from exc
            if (not ring_z_ready(self.arm.poses, axes["z"][0], target_z)
                    or not -.5 <= axes["x"][0] <= 4. or
                    any(info["state_name"] != "READY" or info.get("moving") is not False
                        or info.get("home_active") or info.get("arrived") is False
                        for _, info in axes.values())):
                raise MotionError("直行补行程机械臂联锁失效，已停机")
            # Before a material transfer, keep the existing trip on a new
            # downward crossing during motion. A settled encoder offset, a
            # soft-limit park and a travel-only departure use ring_z_ready.
            if not moving:
                self._park_z = axes["z"][0]
            elif self._transferring:
                z = self.arm.poses.limits["z"]
                floor = max(self.arm.poses.auto_safe_z, z["safe"])
                if self._park_z is None:
                    raise MotionError("缺少停稳后的 Z 回读，禁止直行补行程")
                if (floor + RING_Z_READBACK_TOL_MM < z["max_limit"]
                        and self._park_z >= floor > axes["z"][0]):
                    raise MotionError("抓放补行程中 Z 跌破已确认的安全高度，已停机")
        pulling = []
        pending = ""
        for k, (pos, info) in axes.items():
            lock = self._lock[k]
            name = k.upper() + " 轴"
            try:
                target = number(info.get("target"), "target")
            except (TypeError, ValueError, OverflowError) as exc:
                raise MotionError(f"{name}目标无效 {arm_detail(k, info, self._lock)}") from exc
            # Same centi-unit rounding used by ArmWorkcellExecutor._cmd.
            expected = getattr(self, "_locked_targets", {}).get(k, round(lock*100)/100.)
            if abs(target-expected) > 1e-7:
                raise MotionError(f"{name}目标改变 {arm_detail(k, info, self._lock)}")
            delta = abs(pos-lock)
            if delta > (2.5 if self._ring_lock and k == "x" else 2.)+1e-9:
                raise MotionError(f"{name}偏离观测位 {arm_detail(k, info, self._lock, 2.)}")
            pull = info.get("moving") or info["state_name"] == "MOVING"
            tol = (.50 if k == "r" else .80) if (self._calibrating_camera or self.motion.calibrating) else 1.5
            if self._ring_lock and k == "x":
                tol = 2.5 if pos <= 2. else 2.
            if moving and (self._calibrating_camera or self._direct) and (pull or delta > tol+1e-9):
                raise MotionError(f"{name}移动中失去观测锁定 {arm_detail(k, info, self._lock, tol)}")
            if pull:
                pulling.append(k)
            if not moving and (pull or delta > tol+1e-9):
                pending = f"{name}未停稳在观测位 {arm_detail(k, info, self._lock, tol)}"

        if moving and pulling:
            if self._pull_since is None:
                self._pull_since = now
            if len(pulling) > 1 or now-self._pull_since > .60+1e-9:
                reason = "多轴回拉" if len(pulling) > 1 else "回拉超过 0.60 s"
                details = " ".join(f"{k.upper()} 轴{arm_detail(k, axes[k][1], self._lock, 2.)}"
                                   for k in pulling)
                raise MotionError(f"{reason} {details}")
        else:
            self._pull_since = None

        # One READY sample between pullbacks does not buy a new 1.2 s.
        # Clear the timer after a previously confirmed still window.
        if moving or self.motion.rest_confirmed():
            self._settle_since = None
        if pending:
            if self._settle_since is None:
                self._settle_since = now
            if now-self._settle_since >= 1.2-1e-9:
                raise MotionError(f"{pending}，等待机械臂 1.20 s 超时")
        return pending

    def _check_saved(self):
        live = self._poses()
        if view_pose(live, self.layer) != self.view:
            raise CalibrationError("操作中观测位已变更，请重试")
        if self._direct:
            if active(live) != self._direct or active(self.arm.poses) != self._direct:
                raise CalibrationError("相机-OPS 外参或模式已变更，请重新开始")
            if self.align_only:
                return
        elif self._ring_origin is None:
            return
        # Do not transfer a measured displacement through a changed mapping.
        # File reads are between operations, never in the velocity loop.
        poses = self.arm.poses
        layers = ("rings", "stacking") if self.layer == "stacking" else ("rings",)
        for layer in (() if self._direct else layers):
            if (view_pose(live, layer) != view_pose(poses, layer)
                    or self.store.read(layer) != poses.visual_docs.get(layer)):
                raise CalibrationError("三环标定或观测位已变更，禁止补行程及抓放")
        if isinstance(live, dict) and (
                live.get("hand_eye") != poses.hand_eye or
                (self._direct and (live.get("hand_eye_scan") or {}) != poses.hand_eye_scan) or
                (live.get("hand_eye_reference") or {}) != poses.hand_eye_reference or
                live.get("auto_safe_z") != poses.auto_safe_z or
                live.get("assist_margin_mm", 2.) != poses.assist_margin_mm or
                not self._same_trim(live, poses) or
                any(live.get(k) != z for k, z in poses.work_z.items())):
            raise CalibrationError("手眼、余量或工作高度已变更，禁止补行程及抓放")

    @staticmethod
    def _same_trim(live, poses):
        from .speed_accuracy import trims
        return trims(live.get("ring_trim", {})) == trims(getattr(poses, "ring_trim", {}))

    def _mode(self, name):
        ok, reason = self.vision(name, True)
        if not ok:
            raise MotionError(f"无法切换视觉模式 {name} ({reason})")

    def _observe_mode(self):
        if self.layer != "qr":
            self._mode({"rings": "ring_station", "stacking": "ring_stacking",
                        "turntable": "turntable"}[self._capture_layer or self.layer])

    def _lock_view(self, pose):
        # A skipped near-zero move retains its actual command echo. Pin that
        # exact value so even a later 0.01 external change still stops motion.
        self._locked_targets = {}
        if hasattr(self.arm, "_pose_feedback"):
            live, feedback = self.arm._pose_feedback()
            for i, k in enumerate("zxr"):
                info = feedback.get(str(i)) or feedback.get(i) or {}
                goal = number(info.get("target"), "target")
                if abs(live[k]-pose[k]) <= .350000001 and abs(goal-pose[k]) <= .350000001:
                    self._locked_targets[k] = goal
        self._lock = pose

    def _enter(self, *, calibration=False):
        self.motion.calibrating = self._calibrating_camera or (calibration and not self._direct)
        self.wait_arm()
        pose = self.motion.wait()
        self._check_saved()
        self._limit(pose, self.view)
        self.event(dict(type="view", layer=self.layer, pose=self.view))
        if self.layer == "qr":
            self.arm.move_to_qr_view()
        elif self.layer == "turntable":
            self.arm.move_to_turntable_view()
        else:
            self.arm.move_to_place_view(stacked=self.layer == "stacking")
        self._lock_view(self.view)
        self.motion.reset_rest()
        self.motion.wait()
        if self._capture_layer == "rings" and self.layer == "stacking":
            ok, why = self.vision("ring_station", True)
            if not ok:
                self.event(dict(type="outer_fallback", reason=str(why)))
                from .camera_ops_extrinsic import principal_point
                principal_point(self._direct, self.arm.poses.hand_eye_scan)
                self._capture_layer = "stacking"
                self._observe_mode()
        else:
            self._observe_mode()
        if not calibration:
            self.enable()
            self.motion.deadline = self.motion.now()+13.
            dx, dy = self.store.offset(self.stage)
            pose = self.motion.wait()
            if self.stage in RAW and self.align.raw_lock is not None:
                return  # try the settled view before any yaw or lane preset
            if self.stage in RAW or self.layer == "qr":
                if abs(wrap(pose.yaw-self.nominal.yaw)) > math.radians(.4):
                    pose = self.align.go(pose._replace(yaw=self.nominal.yaw), "OPS 锁定车道航向", exact=True)
                if dx:
                    # Preserve the measured wall-normal coordinate, even
                    # when OPS drift has displaced the nominal centre.
                    p = (pose._replace(y=self.nominal.y+dx*.001) if self.stage in RAW
                         else pose._replace(x=self.nominal.x+dx*.001))
                    if distance(p, pose) <= .12:
                        self.align.go(p._replace(yaw=self.nominal.yaw), "观测预停偏置", exact=True)
            elif dx or dy:
                p = body_target(self.nominal, dx, dy)._replace(yaw=pose.yaw)
                if distance(p, pose) <= .04:
                    self.align.go(p, "观测预停偏置", exact=True)
                else:
                    self.event(dict(type="offset_skipped", reason="已偏离进站点，先静态观测"))

    def _release(self, *, static=False):
        self._capture_layer = None
        self.motion.calibrating = False
        if not static:
            self.motion.stop()
        self.motion.deadline = math.inf
        self._lock = self._pull_since = self._settle_since = None
        self.motion.reset_rest()
        failed = sys.exc_info()[0] is not None
        try:
            self._mode("idle")
        except Exception as exc:
            if not failed:
                raise
            self.event(dict(type="vision_release_error", error=str(exc)))

    def _verified(self):
        self.motion.wait()
        self.wait_arm()
        self._check_saved()
        self.motion.wait()

    def align_station(self):
        self.locked_circle = None
        if self.stage in FIXED:
            self._direct = active(self._poses())
            if self._direct is not None:
                return camera_station.direct_align(self)
            if active(getattr(self.arm, "poses", {})) is not None:
                raise CalibrationError("看图直抓模式在运行期间改变，请重新开始")
        mapping = self.store.load(self.layer, self.view)
        self.align.raw_lock = None
        poses = getattr(self.arm, "poses", None)
        if (self.stage in RAW and not self.align_only and getattr(poses, "quick_raw_lock", False)
                and poses.below_grab.enabled and poses.hand_eye_scan):
            from .below_grab import prepare_below, reachable_lower_window
            solver = prepare_below(poses, require_3d=True)
            self.align.raw_lock = lambda frame: reachable_lower_window(solver, frame)
        try:
            self._enter()
            begin = self.motion.now()
            try:
                # The unchanged aligner selects its detector by stage. Only its
                # profile lookup uses the first-layer key. Keep the actual target,
                # offset, events and OPS update tied to the current checkpoint.
                if self.stage == "STORAGE_2" and self.layer == "rings":
                    result = replace(self.align.align("STORAGE_1", mapping, self.nominal), stage=self.stage)
                else:
                    result = self.align.align(self.stage, mapping, self.nominal)
            except NoTarget:
                # Only a healthy camera positively reporting no target can
                # qualify. Stale frames, partial/tentative vision, or even
                # one earlier nudge make this a hard failure.
                pose = self.motion.wait()
                if not (self.stage == "STORAGE_2" and self.layer == "stacking" and not self.align.moves and
                        distance(pose, self.nominal) <= .004 and
                        abs(wrap(pose.yaw-self.nominal.yaw)) <= math.radians(.5)
                        and self.allow_fallback()):
                    raise
                self._verified()
                self.event(dict(type="ops_fallback", reason="码垛目标被遮挡，沿用 ROUGH_2 定位",
                                visual_aligned=False, update_ops=False))
                return Alignment(self.stage, 0, 0., 0., aligned=False, fallback=True)
            self._verified()
            if self.store.load(self.layer, self.view) != mapping:
                raise CalibrationError("对准期间标定被修改，禁止抓放")
            details = {}
            if self.layer == "turntable" and result.center_px:
                self.locked_circle = (*result.center_px, result.radius)
                if result.radial_clamped:
                    details = dict(radial_clamped=True, radial_residual_mm=result.radial_residual_mm,
                                   lane_residual_mm=result.lane_residual_mm,
                                   clearance_mm=result.clearance_mm, center_px=result.center_px,
                                   radius_px=result.radius)
            self.event(dict(type="aligned", steps=result.steps, xy_mm=result.xy_mm,
                            yaw_deg=result.angle_deg, seconds=round(self.motion.now()-begin, 3), **details))
            if self.stage in FIXED:
                self.update(self.stage, result)
            return result
        finally:
            self._release()

    def scan(self, reset_code, read_code, timeout):
        try:
            self._enter()
            self._mode("station_qr")
            reset_code()
            code = self.align.search_qr(self.nominal, read_code, timeout)
            self._verified()
            self.event(dict(type="qr_confirmed", steps=self.align.moves))
        finally:
            self._release()
        self.travel()
        return code

    def begin_ring_work(self, stacked, pixels):
        """Validate all three at the aligned exposure before touching the tray."""
        if self.stage not in FIXED or self.align_only or stacked != (self.stage == "STORAGE_2"):
            raise MotionError("当前工位不允许三环补行程")
        self._ring_origin = None
        self.ring_targets = {i: RingTarget(self.arm.poses, i, stacked, pixels,
                                           ground_plane=self._direct is not None) for i in (1, 2, 3)}
        for ring in self.ring_targets.values():
            checked("z", ring.z, self.arm.poses.limits)
        if self._direct:
            self._check_saved()
            if self._direct_origin is None:
                raise MotionError("缺少本次三环静态观测原点")
            actual = self.motion.aligned_pose()
            self._ring_origin = self._direct_origin
            for ring in self.ring_targets.values():
                ring.plan(self.stage, self.motion.field, self.nominal, self._ring_origin, actual)
            return
        if all(ring.direct_hit() for ring in self.ring_targets.values()):
            return  # No extra OPS wait on the ordinary direct route.
        self._ring_origin = origin = self.motion.aligned_pose()
        for ring in self.ring_targets.values():
            ring.plan(self.stage, self.motion.field, self.nominal, origin, origin)

    def _ring_step(self, reason, *, ring=None):
        if self.stage not in FIXED or self.align_only or self._ring_origin is None:
            raise MotionError("尚未建立三环对准原点")
        self.wait_arm()
        self._check_saved()
        try:
            targets = self.arm.park_for_ring_shift()
            self._lock_view(targets)
            self._ring_lock = True
            args = self.stage, self.motion.field, self.nominal, self._ring_origin
            for attempt in range(3):
                self._check_saved()
                self.motion.reset_rest()
                start = self.motion.wait(before_move=True)
                if ring is not None:
                    # Re-evaluate after arm parking. A sub-mm OPS shortfall
                    # may consume part of the inner reserve. Settle it while
                    # still locked, never using a large compensatory move.
                    hit = ring.plan(*args, start, settling=bool(attempt))
                    step = hit["step_mm"]
                    if not step:
                        return start, bool(attempt)
                    if attempt and abs(step) > 10.:
                        raise MotionError("补行程实测偏差过大，停止作业")
                else:
                    # Recompute after parking from a fresh, stationary OPS fix.
                    if distance(start, self.nominal) <= .012:
                        return start, False
                    step = displacement(start, self.nominal)[0]
                goal = body_target(start, forward_mm=step, left_mm=0., yaw_deg=0.)
                self._limit(goal)
                if ring is None and (distance(goal, self.nominal) > .012 or
                                     abs(displacement(goal, self.nominal)[2]) > 2.):
                    raise MotionError("纯直行无法回到发车窗口，禁止横移")
                safe_target(self.motion.field, start, goal, exact=True)
                self.motion.move_forward(step, fine=bool(attempt))
                self.motion.reset_rest()
                end = self.motion.wait()
                self._limit(end)
                self.event(dict(type="ring_shift", reason=reason, forward_mm=step,
                                left_mm=0., yaw_deg=0., measured=displacement(self._ring_origin, end),
                                trim=attempt, min_clearance_mm=1000.*self.motion.minimum_clearance))
                if ring is None or not ring.plan(*args, end, settling=True)["step_mm"]:
                    return end, True
            raise MotionError("直行补行程停稳后未进入安全区间，禁止抓放")
        finally:
            self.motion.stop()
            self._ring_lock = False
            self._lock = self._pull_since = self._settle_since = None

    def resolve_ring(self, idx):
        ring = self.ring_targets[idx]
        if self._ring_origin is None:
            return dict(ring.direct_hit(), ring_id=idx, stacked=ring.stacked)
        self._check_saved()
        self.motion.reset_rest()
        actual = self.motion.wait()
        args = self.stage, self.motion.field, self.nominal, self._ring_origin
        hit = ring.plan(*args, actual)
        if hit["step_mm"]:
            before_shift = actual
            self._park_z = None
            self._transferring = True
            try:
                actual, moved = self._ring_step(f"{idx} 号环", ring=ring)
            finally:
                self._transferring = False
                self._park_z = None
            self._check_saved()
            if (moved and getattr(self.arm.poses, "ring_shift_reobserve", True)
                    and abs(displacement(before_shift, actual)[0]) >= 15.-1.e-8):
                actual = camera_station.reobserve(self, actual)
                ring = self.ring_targets[idx]
                self._check_saved()
            # Never issue an arm command using the planned endpoint. If the
            # post-park fix was already direct, no move or trim is needed.
            hit = ring.plan(*args, actual, measured_only=moved)
            if hit["step_mm"]:
                raise MotionError("停稳位置未经验证，禁止抓放")
        self.event(dict(type="ring_target", ring=idx, stacked=ring.stacked,
                        measured=displacement(self._ring_origin, actual), **hit))
        return dict(hit, ring_id=idx, stacked=ring.stacked)

    def _ring_departure(self):
        # FastLeg.validate allows 15 mm and 2 degrees at a checked leg start.
        # Preserve an in-window offset. Otherwise project onto current +X only.
        actual = self.motion.wait()
        if distance(actual, self.nominal) > .012:
            step = displacement(actual, self.nominal)[0]
            goal = body_target(actual, forward_mm=step)
            if distance(goal, self.nominal) > .012 or abs(displacement(goal, self.nominal)[2]) > 2.:
                raise MotionError("纯直行无法回到发车窗口，禁止横移")
            self._ring_step("离站回发车窗口")
            self.wait_arm()
            self.arm.move_to_travel()
            actual = self.motion.wait()
        if (distance(actual, self.nominal) > .015 or abs(displacement(actual, self.nominal)[2]) > 2.
                or not self.motion.field.permits(actual, self.nominal, SWEEP_MARGIN)):
            raise MotionError("三环离站位置、航向或衔接净空不满足下一段路线要求")
        self.event(dict(type="ring_departure", actual=tuple(actual),
                        distance_mm=1000.*distance(actual, self.nominal)))
        self._ring_origin = None
        self.ring_targets = {}

    def travel(self):
        self.wait_arm()
        self.arm.move_to_travel()
        if self._direct_origin is not None:
            return camera_station.depart(self)
        if self._ring_origin is not None:
            self._ring_departure()
        if self.stage in RAW or self.stage == "QR_SCAN":
            self._lock_view(view_pose(self._poses(), "travel"))
            try:
                self.motion.reset_rest()
                self.motion.deadline = self.motion.now()+18.
                self._recentering = True
                try:
                    self.align.recenter(self.nominal)
                finally:
                    self._recentering = False
                self.motion.wait()
            finally:
                self.motion.stop()
                self._lock = None
                self.motion.deadline = math.inf

    def _capture(self):
        sample = self.align.capture(self.layer, count=5)
        if self.layer != "turntable":
            check_ring_geometry(sample.points)
        elif sample.radius <= 0.:
            raise CalibrationError("缺少转盘圆心半径")
        return sample

    def calibrate(self, action, *, reference_position=None):
        if action not in ("reference", "micro") or self.layer == "qr":
            raise ValueError("不支持的标定动作")
        try:
            # Include entry and the observation pose in the micro job's
            # budget. The UI owns the independent 120 s operator lease.
            if action == "micro":
                self.motion.deadline = min(self.motion.deadline, self.motion.now()+95.)
            self._enter(calibration=True)
            if action == "reference":
                self.motion.deadline = min(self.motion.deadline, self.motion.now()+52.)
            start = self.motion.wait()
            if action == "reference":
                frame = self._capture()
                self._verified()
                info = dict(type="reference", pose=self.view, message="基准已保存，微动标定前禁止对准")
                if self.layer == "turntable":
                    pose, source = (reference_position() if reference_position else
                                    (self.motion.wait(), "station_ops"))
                    gap = 1000.*turntable_clearance(self.motion.field, pose)
                    info.update(clearance_mm=round(gap, 3), clearance_source=source)
                    if gap < 20.-1e-9:
                        info["message"] += (f"。当前标定车位距地图转盘净空仅 {gap:.1f} mm，"
                                            "建议留足 ≥ 25 mm 净空或先校准地图转盘坐标")
                    else:
                        info["message"] += f"。距地图转盘静态净空 {gap:.1f} mm"
                    if source == "nominal":
                        info["message"] += "（无先前定位，按本次登记的标称车位估算）"
                ref = self.store.reference(self.layer, self.view, frame.points, radius=frame.radius)
                info["pixels"] = ref.ref
                self.event(info)
            else:
                self._micro(start)
            self.reload_vision()
            if action == "reference" and self.layer == "turntable":
                return info
        finally:
            self._release()

    def _micro(self, start):
        layer = self.layer
        original = self.store.read(layer)
        ref = mapping_from(original, layer, self.view, reference_only=True)
        # A matrix solve is stricter than using a saved calibration. It must
        # use the identical camera pose and return to the measured origin.
        if original.get("calibrated_view_pose") != self.view:
            raise CalibrationError("标定观测位已变更，请重新设为工位基准")

        def at_origin(*, post_move=False):
            frame = self._capture()
            targets = (ref.ref,) if layer == "turntable" else ref.centres
            if len(frame.points) != len(targets) or not targets:
                raise CalibrationError("基准与复检的圆心数量不符")
            errors = [math.dist(a, b) for a, b in zip(frame.points, targets)]
            if not all(map(math.isfinite, errors)):
                raise CalibrationError("复检圆心像素偏差非有限")
            worst = max(errors)
            if layer == "turntable":
                check_radius(frame, ref.radius)
                limit = 18.0 if post_move else 10.0
            else:
                check_ring_geometry(frame.points, ref.centres)
                limit = 14.0 if post_move else 8.0
            if worst > limit:
                phase = "回原位复检" if post_move else "微动前确认"
                raise CalibrationError(
                    f"{phase}未回到基准像素 (max={worst:.2f} px > {limit:.1f} px)，请摆正后重设基准")
            return frame

        def check_radius(frame, radius):
            if radius <= 0. or not .88 <= frame.radius/radius <= 1.12:
                raise CalibrationError(
                    f"转盘半径变化超过 12% 或缺少半径 ({radius:.2f} → {frame.radius:.2f} px)")

        def differential(origin, sample):
            # StationStore.solve accepts one zero. Express each independent
            # centre and line-angle difference about that same zero, without
            # changing the stored reference, affine or solver checks.
            if layer == "turntable":
                check_radius(sample, origin.radius)
                check_radius(sample, ref.radius)
                return (tuple(b+p-o for b, p, o in zip(
                    baseline.points[0], sample.points[0], origin.points[0])),)
            a, p, b = check_ring_geometry(sample.points, ref.centres)
            x, y = (v+d-z for v, d, z in zip(baseline.points[1], p, origin.points[1]))
            theta = math.radians(line_delta(angle(baseline.points), angle(origin.points)))
            c, s = math.cos(theta), math.sin(theta)
            def rebase(pt):
                dx, dy = pt[0]-p[0], pt[1]-p[1]
                return x+c*dx-s*dy, y+s*dx+c*dy
            return rebase(a), (x, y), rebase(b)

        def checked_goal(name, pose, offset):
            goal = body_target(pose, *offset)
            try:
                self._limit(goal)
                return safe_target(self.motion.field, pose, goal, exact=True)
            except MotionError as exc:
                raise MotionError(f"微动 {name} 移动前检查失败，未发出该步指令 ({exc})") from exc

        def checked_move(name, move):
            x, y, yaw = map(abs, move)
            if name == "Yaw":
                valid = 2. <= yaw <= 8. and math.hypot(x, y) <= 12.
            else:
                main, cross = (x, y) if name == "X" else (y, x)
                valid = 15. <= main <= 48. and cross <= 12. and yaw <= 2.5
            if not valid:
                raise CalibrationError(
                    f"微动 {name} 主方向或步长不合格 (dx={move[0]:+.3f} mm, "
                    f"dy={move[1]:+.3f} mm, dyaw={move[2]:+.3f} deg)")

        baseline = step_origin = at_origin()
        start = step_start = self.motion.wait()
        offsets = [("X", (30., 0., 0.)), ("Y", (0., 30., 0.))]
        if layer != "turntable":
            offsets.append(("Yaw", (0., 0., 4.)))
        # Reject a known obstruction before enabling any calibration motion.
        for name, offset in offsets:
            checked_goal(name, start, offset)
        samples = []
        self.enable()
        for name, request in offsets:
            self._check_saved()
            target = checked_goal(name, step_start, request)
            try:
                if (name == "Yaw" and getattr(self.motion.field, "layout", None)
                        and self.motion.field.clearance(target) < .020):
                    for deg in (2., 3.25):
                        self.align.go(body_target(step_start, yaw_deg=deg), "标定转向过渡",
                                      exact=True, calibration=True)
                self.align.go(target, f"微动 {name}", exact=True, speed=.07, calibration=True)
                sample = self._capture()
                pos = self.motion.wait()
                move = displacement(step_start, pos)
                checked_move(name, move)
                samples.append((differential(step_origin, sample), move))
            except (CaptureError, CalibrationError) as exc:
                # Only a data error allows a new motion. A motor, OPS, arm,
                # clearance, lease or abort fault must leave the drive stopped.
                self._check_saved()
                try:
                    self.align.go(start, "标定几何异常，OPS 回原位", exact=True,
                                  speed=.07, calibration=True)
                except MotionError as recovery:
                    raise MotionError(f"微动 {name} 失败 ({exc})，回位受阻 ({recovery})") from recovery
                raise type(exc)(f"微动 {name} 失败，已回原位 ({exc})") from exc
            except MotionError as exc:
                raise MotionError(f"微动 {name} 停机 ({exc})") from exc
            self.align.go(start, "OPS 回原位", exact=True, speed=.07, calibration=True)
            step_origin = at_origin(post_move=True)
            step_start = self.motion.wait()
        self._verified()
        result = self.store.solve(layer, self.view, samples, original, origin=baseline.points)
        self.event(dict(type="calibration", layer=layer, matrix=result.matrix,
                        pose=self.view, measured=[v for _, v in samples]))
