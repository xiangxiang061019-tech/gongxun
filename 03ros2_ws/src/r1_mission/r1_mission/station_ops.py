"""Competition workcell station runner combining vision mode, chassis align, and arm skills."""

from __future__ import annotations

from statistics import median
import time

from .arm_executor import ArmWorkcellExecutor
from .task_code import BatchPlan, COLOR_NAMES
from .visual_align import (
    AlignStepResult,
    RingAlignController,
    StationAlignConfig,
    TurntableAlignController,
)

PICKUP_SLOT_NAMES = ("left", "right", "down")


class StationOpsRunner:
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
    ) -> None:
        self._set_vision_mode = set_vision_mode
        self._publish_twist = publish_twist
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

    def _run_align_loop(
        self,
        controller,
        read_obs,
        timeout_s: float,
        label: str,
        *,
        radius_samples: list[float] | None = None,
        stop_on_fine_phase: bool = False,
        reset_controller: bool = True,
    ) -> AlignStepResult:
        if reset_controller:
            controller.reset()
        deadline = self._now() + max(0.5, float(timeout_s))
        try:
            while self._now() < deadline:
                self._check_stop()
                obs = read_obs()
                if radius_samples is not None and obs and obs.get("detected"):
                    r_px = float(obs.get("radius_px") or 0.0)
                    if r_px > 50.0:
                        radius_samples.append(r_px)
                res = controller.step(obs, self._now())
                self._publish_twist(res.vx_mps, res.vy_mps, res.wz_rps)
                if res.aligned or (stop_on_fine_phase and getattr(controller, "phase", None) == "fine"):
                    self._publish_twist(0.0, 0.0, 0.0)
                    if not stop_on_fine_phase and self._align_settle_s > 0.0:
                        self._sleep(self._align_settle_s)
                    self._log(f"{label} visual align done: {res.detail}")
                    return res
                self._sleep(0.04)
            raise RuntimeError(f"{label} visual alignment timed out after {timeout_s:.1f}s")
        finally:
            self._publish_twist(0.0, 0.0, 0.0)

    def _run_ring_station_align(self, stage_label: str, mode: str) -> AlignStepResult:
        coarse_z = self.align_cfg.rings.coarse_view_z_mm
        fine_z = self.align_cfg.rings.fine_view_z_mm
        self._switch_mode(mode, True)
        try:
            if coarse_z is not None and fine_z is not None:
                self.arm.move_z(float(coarse_z))
                res = self._run_align_loop(
                    self.ring_align,
                    self._read_rings,
                    self.align_cfg.rings.timeout_s,
                    f"{stage_label}_COARSE",
                    stop_on_fine_phase=True,
                )
                if not res.aligned:
                    self.arm.move_z(float(fine_z))
                    self._switch_mode(mode, True)
                    self.ring_align.force_phase("fine")
                    res = self._run_align_loop(
                        self.ring_align,
                        self._read_rings,
                        self.align_cfg.rings.timeout_s,
                        stage_label,
                        reset_controller=False,
                    )
                elif self._align_settle_s > 0.0:
                    self._sleep(self._align_settle_s)
                return res
            return self._run_align_loop(
                self.ring_align,
                self._read_rings,
                self.align_cfg.rings.timeout_s,
                stage_label,
            )
        finally:
            try:
                self._switch_mode("idle", False)
            except Exception:
                pass

    def _find_target_uv(self, target_color: int) -> tuple[float, float] | None:
        items = self._read_materials() or ()
        hits = [m for m in items if int(m.get("color_id") or 0) == target_color]
        if not hits:
            return None
        best = max(hits, key=lambda m: (1 if m.get("stable") else 0, float(m.get("area_px") or 0.0)))
        return float(best.get("center_x") or 0.0), float(best.get("center_y") or 0.0)

    def _wait_pickup_slot(self, target_color: int) -> str:
        deadline = self._now() + self.pickup_timeout_s
        self._switch_mode("material_pickup", True)
        seen_ready_stamp = None
        while self._now() < deadline:
            self._check_stop()
            obs = self._read_pickup()
            if obs and obs.get("ready"):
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
            self._sleep(0.04)
        raise RuntimeError(f"timed out waiting for color {target_color}({COLOR_NAMES.get(target_color, '?')}) on turntable")

    def _run_arm_assisted_turntable_align(
        self, stage_label: str, radius_samples: list[float]
    ) -> AlignStepResult:
        """
        机械臂辅助视觉对圆。
        当相机看不到转盘圆心时（机器人太近/角度问题），先将机械臂沿X轴移动
        让相机能看到圆心，检测圆心位置后计算底盘补偿量，最后底盘移动到位。

        补偿公式：
            chassis_move = vision_offset - arm_offset
        其中：
            vision_offset  = image_to_body_mm * [du_px, dv_px]  (圆心相对目标的底盘坐标偏移)
            arm_offset     = 机械臂移动量在底盘坐标系的投影
        """
        cfg = self.align_cfg.turntable
        arm_shift_x_mm = float(getattr(cfg, "arm_scan_shift_x_mm", 110.0))
        scan_timeout_s = float(getattr(cfg, "arm_scan_timeout_s", 5.0))

        self._log(f"arm-assisted align: shifting arm X by {arm_shift_x_mm:.0f}mm to expose turntable center")

        # 步骤1：机械臂X轴移动（让相机能看到圆心）
        try:
            self.arm.move_x(arm_shift_x_mm)
        except Exception as e:
            self._log(f"arm move_x failed: {e}, aborting arm-assisted align")
            return AlignStepResult(0.0, 0.0, 0.0, False, False, float("inf"), 0.0, f"arm_move_failed:{e}")

        # 步骤2：等待检测到转盘圆心
        self._log("waiting for turntable detection after arm shift...")
        deadline = self._now() + scan_timeout_s
        obs = None
        while self._now() < deadline:
            self._check_stop()
            obs = self._read_turntable()
            if obs and obs.get("detected"):
                break
            self._sleep(0.04)

        if not obs or not obs.get("detected"):
            self._log("turntable not detected even after arm shift, returning arm and skipping align")
            try:
                self.arm.move_x(-arm_shift_x_mm)
            except Exception:
                pass
            return AlignStepResult(0.0, 0.0, 0.0, True, False, float("inf"), 0.0, "arm_scan_no_detection")

        # 步骤3：取多帧平均减少噪声
        cx_samples, cy_samples, r_samples = [], [], []
        sample_deadline = self._now() + 0.5
        while self._now() < sample_deadline:
            self._check_stop()
            s = self._read_turntable()
            if s and s.get("detected"):
                cx_samples.append(float(s.get("center_x_px") or s.get("center", {}).get("x", 0)))
                cy_samples.append(float(s.get("center_y_px") or s.get("center", {}).get("y", 0)))
                r_samples.append(float(s.get("radius_px") or 0.0))
            self._sleep(0.04)

        if not cx_samples:
            cx_samples = [float(obs.get("center_x_px") or obs.get("center", {}).get("x", 0))]
            cy_samples = [float(obs.get("center_y_px") or obs.get("center", {}).get("y", 0))]
            r_samples  = [float(obs.get("radius_px") or 0.0)]

        cx_px = sum(cx_samples) / len(cx_samples)
        cy_px = sum(cy_samples) / len(cy_samples)
        r_px  = sum(r_samples)  / len(r_samples)
        if r_px > 50.0:
            radius_samples.append(r_px)

        self._log(f"turntable center detected at ({cx_px:.0f}, {cy_px:.0f})px r={r_px:.0f}px ({len(cx_samples)} samples)")

        # 步骤4：计算底盘补偿
        #   像素偏移（圆心距目标参考点）
        du_px = cx_px - cfg.ref_x_px
        dv_px = cy_px - cfg.ref_y_px
        m = cfg.image_to_body_mm
        #   圆心相对目标点的底盘偏移 (mm)
        cam_dx_mm = m[0][0] * du_px + m[0][1] * dv_px
        cam_dy_mm = m[1][0] * du_px + m[1][1] * dv_px
        #   底盘需要移动 = 相机偏移 - 机械臂偏移
        chassis_dx_mm = cam_dx_mm - arm_shift_x_mm
        chassis_dy_mm = cam_dy_mm

        self._log(
            f"chassis compensation: pixel_err=({du_px:.0f},{dv_px:.0f})px "
            f"cam_offset=({cam_dx_mm:.1f},{cam_dy_mm:.1f})mm "
            f"arm_offset=({arm_shift_x_mm:.1f},0)mm "
            f"-> chassis_move=({chassis_dx_mm:.1f},{chassis_dy_mm:.1f})mm"
        )

        # 步骤5：底盘移动补偿
        import math as _math
        total_mm = _math.hypot(chassis_dx_mm, chassis_dy_mm)
        max_chassis_move_mm = float(getattr(cfg, "arm_scan_max_chassis_move_mm", 200.0))
        if total_mm > max_chassis_move_mm:
            self._log(
                f"chassis move {total_mm:.0f}mm exceeds limit {max_chassis_move_mm:.0f}mm, clamping"
            )
            scale = max_chassis_move_mm / total_mm
            chassis_dx_mm *= scale
            chassis_dy_mm *= scale
            total_mm = max_chassis_move_mm

        v_mps = cfg.max_v_mps
        move_duration_s = (total_mm / 1000.0) / v_mps if v_mps > 0 and total_mm > 1.0 else 0.0

        if move_duration_s > 0.05:
            vx = -(chassis_dx_mm / 1000.0) / move_duration_s
            vy = -(chassis_dy_mm / 1000.0) / move_duration_s
            # 匀速移动
            deadline = self._now() + move_duration_s
            while self._now() < deadline:
                self._check_stop()
                self._publish_twist(vx, vy, 0.0)
                self._sleep(0.04)
            self._publish_twist(0.0, 0.0, 0.0)
            self._sleep(0.1)
            self._log(f"chassis moved {total_mm:.1f}mm in {move_duration_s:.2f}s")
        else:
            self._log("chassis move too small, skipping")

        # 步骤6：机械臂归位
        self._log("returning arm to original X position")
        try:
            self.arm.move_x(-arm_shift_x_mm)
        except Exception as e:
            self._log(f"arm return failed: {e}")

        # 步骤7：再次精对齐（如果现在能看到转盘）
        self._sleep(0.2)
        obs2 = self._read_turntable()
        if obs2 and obs2.get("detected"):
            self._log("running fine alignment after arm-assisted coarse align")
            res = self._run_align_loop(
                self.turntable_align, self._read_turntable,
                cfg.timeout_s, stage_label,
                radius_samples=radius_samples,
            )
            return res

        self._log("arm-assisted align done (no fine stage)")
        return AlignStepResult(0.0, 0.0, 0.0, True, True, float(total_mm), 0.0, "arm_assisted_aligned")

    def run_raw_pick(self, batch: BatchPlan) -> None:
        self._log(f"raw_pick batch {batch.batch_index}: colors={batch.colors}")
        self.arm.move_to_turntable_view()
        radii: list[float] = []
        if self.enable_visual_align:
            self._switch_mode("turntable", True)
            stage_label = f"RAW_PICK_{batch.batch_index}"

            # 步骤1: 尝试检测转盘（机械臂已在标准观测位置）
            self._log("Attempting turntable detection from standard view...")
            obs = self._read_turntable()
            detected_initial = obs and obs.get("detected", False)

            if detected_initial:
                # 转盘在标准视图中可见，进行精对齐
                self._log(f"Turntable detected at standard view, running fine alignment")
                res = self._run_align_loop(
                    self.turntable_align, self._read_turntable,
                    self.align_cfg.turntable.timeout_s, stage_label,
                    radius_samples=radii,
                )
                if self._on_visual_aligned is not None:
                    self._on_visual_aligned(stage_label, res)
            else:
                # 步骤2: 转盘在标准视图不可见，使用机械臂辅助对齐
                self._log("Turntable not detected at standard view, using arm-assisted alignment...")
                res = self._run_arm_assisted_turntable_align(stage_label, radii)
                if self._on_visual_aligned is not None:
                    self._on_visual_aligned(stage_label, res)
        else:
            obs = self._read_turntable()
            if obs and obs.get("detected") and float(obs.get("radius_px") or 0.0) > 50.0:
                radii.append(float(obs["radius_px"]))

        if radii:
            med_r = float(median(radii))
            est_h = self.arm.update_table_height_from_radius(med_r)
            if est_h is not None:
                self._log(f"estimated turntable height={est_h:.1f}mm (median radius={med_r:.1f}px)")

        try:
            for tray_idx, target_color in enumerate(batch.colors):
                slot_name = self._wait_pickup_slot(target_color)
                target_uv = self._find_target_uv(target_color)
                self._switch_mode("idle", False)
                self._log(
                    f"picking color={target_color}({COLOR_NAMES.get(target_color, '?')}) "
                    f"from {slot_name} -> tray[{tray_idx}]"
                )
                self.arm.pick_turntable_slot_to_tray(slot_name, tray_idx, target_uv=target_uv)
                self.grab_ok += 1
                self._emit_progress()
        finally:
            try:
                self._switch_mode("idle", False)
            except Exception:
                pass
        self.arm.move_to_travel()

    def run_rough_station(self, batch: BatchPlan) -> None:
        self._log(f"rough_station batch {batch.batch_index}: rings={batch.rough_rings}")
        self.arm.move_to_travel()
        if self.enable_visual_align:
            stage_label = f"ROUGH_{batch.batch_index}"
            res = self._run_ring_station_align(stage_label, "ring_station")
            if self._on_visual_aligned is not None:
                self._on_visual_aligned(stage_label, res)

        for tray_idx, ring_id in enumerate(batch.rough_rings):
            self.arm.place_tray_to_ring(tray_idx, ring_id, stacked=False)
            self.place_ok += 1
            self._emit_progress()

        for tray_idx, ring_id in enumerate(batch.rough_rings):
            self.arm.pick_ring_to_tray(ring_id, tray_idx)
            self.grab_ok += 1
            self._emit_progress()

        self.arm.move_to_travel()

    def run_storage_station(self, batch: BatchPlan) -> None:
        mode = "ring_stacking" if batch.stacked else "ring_station"
        self._log(f"storage_station batch {batch.batch_index}: rings={batch.storage_rings} stacked={batch.stacked}")
        self.arm.move_to_travel()
        if self.enable_visual_align:
            stage_label = f"STORAGE_{batch.batch_index}"
            res = self._run_ring_station_align(stage_label, mode)
            if self._on_visual_aligned is not None:
                self._on_visual_aligned(stage_label, res)

        for tray_idx, ring_id in enumerate(batch.storage_rings):
            self.arm.place_tray_to_ring(tray_idx, ring_id, stacked=batch.stacked)
            self.place_ok += 1
            self._emit_progress()

        self.arm.move_to_travel()
