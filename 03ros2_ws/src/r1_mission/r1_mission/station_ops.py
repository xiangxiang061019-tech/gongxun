"""Competition workcell station runner combining vision mode, chassis align, and arm skills."""

from __future__ import annotations

import math
import time

from .arm_executor import ArmWorkcellExecutor
from .below_grab import DescentCheck, TurntableMovedAbort, wait_below
from .task_code import BatchPlan, COLOR_NAMES
from .turntable_phase import TurntablePhase
from .visual_align import (
    RingAlignController,
    StationAlignConfig,
    TurntableAlignController,
)

PICKUP_SLOT_NAMES = ("left", "right", "down")


def station_dwell(seconds, enabled):
    return min(seconds, .1) if enabled else seconds


class _StationWorkflow:
    """Executes raw-turntable, rough-processing, and storage/stacking station workflows."""

    def __init__(
        self,
        *,
        set_vision_mode,
        publish_twist,
        read_turntable,
        read_pickup,
        read_rings,
        read_materials=None,
        arm_executor: ArmWorkcellExecutor,
        report_progress,
        align_cfg: StationAlignConfig,
        enable_visual_align: bool = True,
        stop_reason=None,
        sleep_fn=time.sleep,
        now_fn=time.monotonic,
        log_fn=None,
        pickup_timeout_s: float = 30.0,
        on_visual_aligned=None,
        align_settle_s: float = 0.15,
        session_factory=None,
    ) -> None:
        self._set_vision_mode = set_vision_mode
        # Kept as an argument for older arm-only hosts. This class no longer
        # owns a velocity publisher. Every motorised correction goes via OPS.
        self.session_factory = session_factory
        self._static_stop = lambda: publish_twist(0., 0., 0.)
        self._read_turntable = read_turntable
        self._read_pickup = read_pickup
        self._read_rings = read_rings
        self._read_materials = read_materials or (lambda: ())
        self.arm = arm_executor
        self._report_progress = report_progress
        self.align_cfg = align_cfg
        self.enable_visual_align = bool(enable_visual_align)
        self._stop_reason = stop_reason or (lambda: "")
        self._sleep = sleep_fn
        self._now = now_fn
        self._log = log_fn or (lambda _msg: None)
        self.pickup_timeout_s = float(pickup_timeout_s)
        self._on_visual_aligned = on_visual_aligned
        self._align_settle_s = max(0.0, float(align_settle_s))

        self.turntable_align = TurntableAlignController(align_cfg.turntable)
        self.ring_align = RingAlignController(align_cfg.rings)

        self.grab_ok = 0
        self.place_ok = 0
        self.grab_total = 12
        self.place_total = 12

    def reset_progress(self, grab_total: int = 12, place_total: int = 12) -> None:
        self.grab_ok = 0
        self.place_ok = 0
        self.grab_total = int(grab_total)
        self.place_total = int(place_total)
        self._emit_progress()

    def _emit_progress(self) -> None:
        self._report_progress(self.grab_ok, self.place_ok, self.grab_total, self.place_total)

    def _check_stop(self) -> None:
        reason = self._stop_reason()
        if reason:
            raise RuntimeError(str(reason))

    def _switch_mode(self, mode: str, reset_history: bool = True) -> None:
        ok, msg = self._set_vision_mode(mode, reset_history)
        if not ok:
            raise RuntimeError(f"failed switching vision mode -> {mode}: {msg}")

    def _run_align_loop(self, controller, read_obs, timeout_s, label, **kwargs):
        """Legacy arm-only qualification for a target already in tolerance.

        It can observe and veto but cannot command the chassis. Competition
        and the Web UI always supply a StationSession.
        """
        controller.reset()
        until = self._now() + timeout_s
        while self._now() < until:
            self._check_stop()
            obs = read_obs()
            res = controller.step(obs, self._now())
            if res.aligned:
                self._static_stop()
                return res
            if any((res.vx_mps, res.vy_mps, res.wz_rps)):
                raise RuntimeError(f"{label} 需要 OPS 闭环对准，禁止盲抓放")
            self._sleep(.04)
        raise RuntimeError(f"{label} 静态观测未达标")

    def _arrive(self, stage, stacked=False):
        factory = getattr(self, "session_factory", None)
        if factory is not None:
            session = factory(stage)
            result = session.align_station()
            if not result.aligned and not result.fallback:
                raise RuntimeError(f"{stage} 未对准")
            if getattr(session, "align_only", False):
                return session, result.radius
            if not stage.startswith("RAW_") and getattr(getattr(self.arm, "poses", None), "hand_eye", None):
                poses = self.arm.poses
                if (not getattr(session, "_direct", None) and getattr(session, "store", None)
                        and hasattr(session.store, "read")):
                    for layer in (("rings", "stacking") if stacked else ("rings",)):
                        if session.store.read(layer) != poses.visual_docs.get(layer):
                            raise ValueError("三环基准已改变，请重新启动任务")
                self.arm._rings = {stacked: getattr(result, "ring_pixels", ())}
                # Validate all three before taking the first item off the tray.
                if hasattr(session, "begin_ring_work"):
                    session.begin_ring_work(stacked, self.arm._rings[stacked])
                else:
                    # A standalone arm host cannot approve a chassis maneuver.
                    for idx in range(1, 4):
                        self.arm._ring_target(idx, stacked)
            elif not stage.startswith("RAW_") and getattr(getattr(self.arm, "poses", None), "limits", None):
                poses = self.arm.poses
                if not all(poses.ring_slots_saved.values()):
                    raise ValueError("请先完成自动手眼标定")
            return session, result.radius

        # Backwards-compatible static observation for standalone arm tests.
        raw = stage.startswith("RAW_PICK_")
        if raw:
            self.arm.move_to_turntable_view()
        else:
            self.arm.move_to_place_view(stacked=stacked)
        radius = 0.
        if self.enable_visual_align:
            mode = "turntable" if raw else ("ring_stacking" if stacked else "ring_station")
            self._switch_mode(mode, True)
            try:
                result = self._run_align_loop(
                    self.turntable_align if raw else self.ring_align,
                    self._read_turntable if raw else self._read_rings,
                    (self.align_cfg.turntable if raw else self.align_cfg.rings).timeout_s, stage)
                if self._on_visual_aligned is not None:
                    self._on_visual_aligned(stage, result)
            finally:
                self._switch_mode("idle", False)
        if raw:
            obs = self._read_turntable()
            if obs and obs.get("detected"):
                radius = float(obs.get("radius_px") or 0.)
        return None, radius

    def _depart(self, session):
        if session is None:
            self.arm.move_to_travel()
        else:
            session.travel()

    def run_align_only(self, stage: str) -> None:
        session, _ = self._arrive(stage)
        self._depart(session)

    def _find_target_uv(self, target_color: int) -> tuple[float, float] | None:
        items = self._read_materials() or ()
        hits = [m for m in items if int(m.get("color_id") or 0) == target_color]
        if self.session_factory:
            # Optional arm hand-eye refinement must use the current pickup
            # window. A valid calibrated slot still works without a centroid.
            hits = [item for item in hits if item.get("stable")
                    and self._pickup_begin < item.get("captured", 0.) <= self._now()
                    and self._now() - item["captured"] < .60]
        if not hits:
            return None
        best = max(hits, key=lambda m: (1 if m.get("stable") else 0, float(m.get("area_px") or 0.0)))
        return float(best.get("center_x") or 0.0), float(best.get("center_y") or 0.0)

    def _wait_pickup_slot(self, target_color: int) -> str:
        deadline = self._now() + self.pickup_timeout_s
        self._switch_mode("material_pickup", True)
        started = self._pickup_begin = self._now()
        seen_ready_stamp = None
        while self._now() < deadline:
            self._check_stop()
            obs = self._read_pickup()
            if (obs and obs.get("ready") and
                    (getattr(self, "session_factory", None) is None or
                     (obs.get("detected") and obs.get("calibrated") and
                      started < obs.get("captured", 0.) <= self._now() and
                      self._now()-obs["captured"] < .6))):
                stamp = obs.get("stamp_mono")
                slots = tuple(int(v) for v in (obs.get("slot_colors") or (0, 0, 0))[:3])
                if target_color in slots:
                    idx = slots.index(target_color)
                    return PICKUP_SLOT_NAMES[idx]
                if stamp != seen_ready_stamp:
                    seen_ready_stamp = stamp
                    # Target color was not present at this stop; re-arm for the next turntable stop.
                    self._log(
                        f"pickup ready slots={slots} missing color={target_color}"
                        f"({COLOR_NAMES.get(target_color, '?')}), re-arming"
                    )
                    self._switch_mode("material_pickup", True)
                    started = self._pickup_begin = self._now()
            self._sleep(0.04)
        raise RuntimeError(f"timed out waiting for color {target_color}({COLOR_NAMES.get(target_color, '?')}) on turntable")

    def _locked_circle(self, session, aligned_radius):
        # StationSession has just checked this mapping against the view,
        # and already released the camera to idle.
        circle = getattr(session, "locked_circle", None)
        if circle and len(circle) == 3 and all(map(math.isfinite, circle)) and circle[2] > 20.:
            return circle
        if session and getattr(session, "store", None) is not None:
            mapping = session.store.load("turntable", session.view)
            circle = (*mapping.ref, aligned_radius if aligned_radius > 20 else mapping.radius)
            if all(map(math.isfinite, circle)) and circle[2] > 20:
                return circle
        obs = self._read_turntable() if self._read_turntable else None
        if obs and obs.get("detected") and 0 <= self._now() - obs.get("captured", -math.inf) < .6:
            circle = (obs["center_x_px"], obs["center_y_px"], obs["radius_px"])
            if all(map(math.isfinite, circle)) and circle[2] > 20:
                return circle
        raise RuntimeError("转盘对准后缺少有效圆心或半径，禁止解算抓取")

    def run_raw_pick(self, batch: BatchPlan) -> None:
        self._log(f"raw_pick batch {batch.batch_index}: colors={batch.colors}")
        session, med_r = self._arrive(f"RAW_PICK_{batch.batch_index}")
        poses = getattr(self.arm, "poses", None)
        cfg = getattr(poses, "below_grab", None)
        # Standalone, uncalibrated legacy benches have neither an aligned
        # station session nor a soft-limit map / exposure-time material stream.
        below = cfg is not None and cfg.enabled and (session is not None or bool(poses.limits))
        if not below and med_r > 50.:
            est_h = self.arm.update_table_height_from_radius(med_r)
            if est_h is not None:
                self._log(f"estimated turntable height={est_h:.1f}mm (median radius={med_r:.1f}px)")

        try:
            circle = None
            for tray_idx, target_color in enumerate(batch.colors):
                self._check_stop()
                if tray_idx:
                    self.arm.move_to_turntable_view()
                if below:
                    if circle is None:
                        circle = self._locked_circle(session, med_r)
                    self._switch_mode("material", True)
                    hit = wait_below(poses, circle, target_color, self._read_materials,
                                     self._check_stop, self._now, self._sleep, COLOR_NAMES[target_color])
                    slot_name = f"下方 ({hit['u']:.1f},{hit['v']:.1f})"
                else:
                    slot_name = self._wait_pickup_slot(target_color)
                    target_uv = self._find_target_uv(target_color)
                self._switch_mode("idle", False)
                self._log(
                    f"picking color={target_color}({COLOR_NAMES.get(target_color, '?')}) "
                    f"from {slot_name} -> tray[{tray_idx}]"
                )
                if session:
                    session.wait_arm()
                self._check_stop()
                if below:
                    if not 0 <= self._now() - hit["captured"] < .6:
                        raise RuntimeError(f"{COLOR_NAMES[target_color]}色物料在等待机械臂时画面过期，已取消抓取")
                    self.arm.pick_below_uv_to_tray(hit["u"], hit["v"], tray_idx)
                else:
                    self.arm.pick_turntable_slot_to_tray(slot_name, tray_idx, target_uv=target_uv)
                self.grab_ok += 1
                self._emit_progress()
        finally:
            try:
                self._switch_mode("idle", False)
            except Exception:
                pass
        self._depart(session)

    @staticmethod
    def _ring_args(session, ring_id):
        if getattr(session, "ring_targets", None):
            return dict(ring_hit=session.resolve_ring(ring_id))
        return {}

    def _place_batch(self, session, rings, stacked=False, *, storage=False):
        # Pre-position only the next *tray* on a direct station. No next ring
        # solution is consumed until the usual per-transfer OPS check.
        targets = getattr(session, "ring_targets", None)
        pipeline = (isinstance(self.arm, ArmWorkcellExecutor) and self.arm.poses.lift_overlap
                    and self.arm.poses.limits and targets
                    and all(hasattr(item, "direct_hit") and item.direct_hit() for item in targets.values()))
        try:
            for i, ring_id in enumerate(rings):
                if isinstance(self.arm, ArmWorkcellExecutor):
                    self.arm._check_stop()
                kwargs = self._ring_args(session, ring_id)
                if pipeline and abs(kwargs["ring_hit"].get("shift_target_mm", 0.)) <= 2.:
                    if i+1 < len(rings):
                        kwargs["next_tray"] = i+1
                    elif storage:
                        kwargs["departing"] = True
                self.arm.place_tray_to_ring(i, ring_id, stacked=stacked, **kwargs)
                self.place_ok += 1
                self._emit_progress()
        finally:
            if pipeline:
                self.arm._staged_tray = None

    def run_rough_station(self, batch: BatchPlan) -> None:
        self._log(f"rough_station batch {batch.batch_index}: rings={batch.rough_rings}")
        session, _ = self._arrive(f"ROUGH_{batch.batch_index}")

        self._place_batch(session, batch.rough_rings)

        for tray_idx, ring_id in enumerate(batch.rough_rings):
            self.arm.pick_ring_to_tray(ring_id, tray_idx, **self._ring_args(session, ring_id))
            self.grab_ok += 1
            self._emit_progress()

        self._depart(session)

    def run_storage_station(self, batch: BatchPlan) -> None:
        session, _ = self._arrive(f"STORAGE_{batch.batch_index}", stacked=batch.stacked)

        self._place_batch(session, batch.storage_rings, batch.stacked, storage=True)

        self._depart(session)


class StationOpsRunner(_StationWorkflow):
    """Keep calibrated-slot operation separate from exposure-gated picks."""

    def run_raw_pick(self, batch: BatchPlan) -> None:
        poses = getattr(self.arm, "poses", None)
        cfg = getattr(poses, "below_grab", None)
        if (cfg is None or not cfg.enabled or
                (self.session_factory is None and not poses.limits)):
            return super().run_raw_pick(batch)

        self._log(f"raw_pick batch {batch.batch_index}: colors={batch.colors}")
        session, med_r = self._arrive(f"RAW_PICK_{batch.batch_index}")
        try:
            circle = self._locked_circle(session, med_r)
            phase = None
            for tray_idx, target_color in enumerate(batch.colors):
                self._check_stop()
                if tray_idx:
                    self.arm.move_to_turntable_view()
                following = batch.colors[tray_idx+1] if tray_idx+1 < len(batch.colors) else None
                phase = self._pick_fresh(session, circle, target_color, tray_idx,
                                         return_to_view=following is not None,
                                         next_color=following, phase=phase)
                self.grab_ok += 1
                self._emit_progress()
        finally:
            try:
                self._switch_mode("idle", False)
            except Exception as exc:
                self._log(f"vision release failed: {exc}")
        self._depart(session)

    def _pick_fresh(self, session, circle, color, tray_idx, *, return_to_view,
                    next_color=None, phase=None):
        label = COLOR_NAMES[color]
        for attempt in range(3):
            self._check_stop()
            if phase is None:
                self._switch_mode("material", True)
            hit = wait_below(self.arm.poses, circle, color, self._read_materials,
                             self._check_stop, self._now, self._sleep, label,
                             require_motion_first=True, min_timeout_s=35., status=self._log, phase=phase)
            phase = None  # never reuse a turn on a retry
            self._log(f"picking color={color}({label}) from 下方 ({hit['u']:.1f},{hit['v']:.1f}) "
                      f"-> tray[{tray_idx}] motion_reason={hit['motion_reason']} "
                      f"wait_s={hit['wait_s']:.3f} dwell_s={hit['dwell_s']:.3f} frames={hit['frames']}")
            if session:
                session.wait_arm()
            self._check_stop()
            if not 0 <= self._now()-hit["captured"] < .6:
                raise RuntimeError(f"{label}色物料在等待机械臂时画面过期，已取消抓取")
            check = DescentCheck(self.arm, hit, color, self._read_materials, self._check_stop,
                                 self._now, self._sleep, lambda: self._switch_mode("idle", False))
            poses = self.arm.poses
            tracking = (next_color is not None and getattr(poses, "turntable_phase_tracking", False)
                        and poses.hand_eye_scan and isinstance(self.arm, ArmWorkcellExecutor))

            def start_tracking():
                nonlocal phase
                self._check_stop()
                self._switch_mode("material", True)
                phase = TurntablePhase(poses, circle, next_color, self._now())
                self.arm._poll_return = lambda state: phase.poll(state, self._read_materials(), self._now())

            try:
                check.before_move()
                if tracking:
                    self.arm._on_return_view = start_tracking
                try:
                    self.arm.pick_below_uv_to_tray(hit["u"], hit["v"], tray_idx,
                                                   pre_descent_check=check, return_to_view=return_to_view)
                finally:
                    if tracking:
                        self.arm._on_return_view = self.arm._poll_return = None
            except TurntableMovedAbort as exc:
                self._check_stop()
                detail = f"pre-descent abort color={color} tray={tray_idx} reason={exc}"
                if attempt == 2:
                    self._log(f"{detail} retries exhausted 2/2")
                    raise RuntimeError(f"{label}色落爪前复检连续失败，已重试 2 次，停止抓取") from exc
                self._log(f"{detail} retry {attempt+1}/2")
                self._switch_mode("idle", False)
                self._check_stop()
                if session:
                    session.wait_arm()
                self.arm.move_to_turntable_view()
                continue
            self._log(f"tray={tray_idx} pre-descent={check.verdict} return_to_view={return_to_view}")
            if phase:
                self._log(f"next={next_color} last_motion_ts={phase.last_motion_ts} "
                          f"still_since_ts={phase.still_since_ts}")
            return phase
