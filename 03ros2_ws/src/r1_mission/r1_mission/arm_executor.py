"""ROS-free 3-axis arm + bus-servo gripper + rotatable tray workcell primitives."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
import time

DEFAULT_POSES_PATH = Path.home() / ".config" / "r1_arm" / "workcell_poses.json"
Z_ROTATE_SAFE_MIN_MM = 75.0
OP_TRAY_SERVO = 28


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(value)))


@dataclass
class AxisPose:
    z: float
    x: float
    r: float


@dataclass
class SlotPose:
    x: float
    r: float
    work_z: float
    safe_z: float = 142.0
    stack_z: float | None = None


@dataclass
class HeightModel:
    """Parametric Z height model + monocular radius estimator (Plan 1+2) + ToF hook (Plan 3)."""

    use_parametric: bool = True
    floor_z_mm: float = 0.0
    grip_offset_mm: float = 22.0
    material_height_mm: float = 76.0
    stack_clearance_mm: float = 2.0
    default_table_height_mm: float = 90.0
    min_table_height_mm: float = 70.0
    max_table_height_mm: float = 115.0
    tray_deck_height_mm: float = 43.0
    safe_z_mm: float = 142.0

    # Plan 2: monocular focal-radius constant K = radius_px_ref * (cam_h_mm - table_h_ref)
    auto_height_from_radius: bool = True
    camera_height_at_view_z_mm: float = 390.0
    focal_radius_k: float = 90900.0

    # Plan 3: optional downward ToF sensor hook
    tof_enabled: bool = False
    tof_offset_mm: float = 0.0
    tof_grip_depth_from_top_mm: float = 35.0

    def clamp_table_height(self, height_mm: float) -> float:
        return _clamp(height_mm, self.min_table_height_mm, self.max_table_height_mm)

    def estimate_table_height_mm(
        self, radius_px: float, arm_z_mm: float, view_z_mm: float,
    ) -> float | None:
        if not self.auto_height_from_radius or radius_px <= 50.0 or self.focal_radius_k <= 0.0:
            return None
        cam_h = self.camera_height_at_view_z_mm + (float(arm_z_mm) - float(view_z_mm))
        est = cam_h - (self.focal_radius_k / float(radius_px))
        return self.clamp_table_height(est)

    def table_grab_z(self, table_height_mm: float | None = None) -> float:
        h = self.default_table_height_mm if table_height_mm is None else float(table_height_mm)
        h = self.clamp_table_height(h)
        return _clamp(self.floor_z_mm + h + self.grip_offset_mm, self.floor_z_mm + 5.0, self.safe_z_mm - 2.0)

    def ring_work_z(self, *, stacked: bool = False) -> float:
        extra = (self.material_height_mm + self.stack_clearance_mm) if stacked else 0.0
        return _clamp(
            self.floor_z_mm + self.grip_offset_mm + extra,
            self.floor_z_mm + 5.0,
            self.safe_z_mm - 2.0,
        )

    def tray_work_z(self) -> float:
        return _clamp(
            self.floor_z_mm + self.tray_deck_height_mm + self.grip_offset_mm,
            self.floor_z_mm + 5.0,
            self.safe_z_mm - 2.0,
        )

    def tof_grab_z(self, arm_z_mm: float, tof_distance_mm: float) -> float:
        raw = float(arm_z_mm) - (float(tof_distance_mm) - self.tof_offset_mm) - self.tof_grip_depth_from_top_mm
        return _clamp(raw, self.floor_z_mm + 5.0, self.safe_z_mm - 2.0)


@dataclass
class TrayTurntableConfig:
    """Onboard rotatable 3-slot storage turntable driven by a bus servo (op=28)."""

    enabled: bool = True
    servo_id: int = 2
    slot_positions: dict[int, int] = field(default_factory=lambda: {0: 682, 1: 2048, 2: 3413})
    speed: int = 500
    settle_s: float = 0.55
    load_pose: AxisPose = field(default_factory=lambda: AxisPose(z=142.0, x=20.0, r=-85.0))


@dataclass
class HandEyeLookAndMoveConfig:
    """Direct 2x2 pixel-to-(X, R) projection from high-view vision to grab pose."""

    enabled: bool = False
    target_u: float = 640.0
    target_v: float = 360.0
    pixel_to_xr: tuple[tuple[float, float], tuple[float, float]] = (
        (0.0, -0.0833),
        (0.0625, 0.0),
    )
    x_min: float = 10.0
    x_max: float = 230.0
    r_min: float = -85.0
    r_max: float = 85.0

    def compute_target_xr(
        self, view_x: float, view_r: float, cx: float, cy: float,
    ) -> tuple[float, float] | None:
        if not self.enabled:
            return None
        du = float(cx) - self.target_u
        dv = float(cy) - self.target_v
        m = self.pixel_to_xr
        tx = float(view_x) + m[0][0] * du + m[0][1] * dv
        tr = float(view_r) + m[1][0] * du + m[1][1] * dv
        if not (self.x_min <= tx <= self.x_max and self.r_min <= tr <= self.r_max):
            return None
        return tx, tr


def _default_turntable_slots() -> dict[str, SlotPose]:
    return {
        "left": SlotPose(x=110.0, r=-28.0, work_z=112.0, safe_z=142.0),
        "right": SlotPose(x=110.0, r=28.0, work_z=112.0, safe_z=142.0),
        "down": SlotPose(x=65.0, r=0.0, work_z=112.0, safe_z=142.0),
    }


def _default_tray_slots() -> dict[int, SlotPose]:
    return {
        0: SlotPose(x=20.0, r=-85.0, work_z=65.0, safe_z=142.0),
        1: SlotPose(x=20.0, r=-85.0, work_z=65.0, safe_z=142.0),
        2: SlotPose(x=20.0, r=-85.0, work_z=65.0, safe_z=142.0),
    }


def _default_ring_slots() -> dict[int, SlotPose]:
    return {
        1: SlotPose(x=115.0, r=-30.0, work_z=22.0, safe_z=142.0, stack_z=100.0),
        2: SlotPose(x=115.0, r=0.0, work_z=22.0, safe_z=142.0, stack_z=100.0),
        3: SlotPose(x=115.0, r=30.0, work_z=22.0, safe_z=142.0, stack_z=100.0),
    }


@dataclass
class WorkcellPoses:
    travel: AxisPose = field(default_factory=lambda: AxisPose(z=142.0, x=10.0, r=0.0))
    turntable_view: AxisPose = field(default_factory=lambda: AxisPose(z=142.0, x=25.0, r=0.0))
    turntable_slots: dict[str, SlotPose] = field(default_factory=_default_turntable_slots)
    tray_slots: dict[int, SlotPose] = field(default_factory=_default_tray_slots)
    ring_slots: dict[int, SlotPose] = field(default_factory=_default_ring_slots)
    height_model: HeightModel = field(default_factory=HeightModel)
    tray_turntable: TrayTurntableConfig = field(default_factory=TrayTurntableConfig)
    look_and_move: HandEyeLookAndMoveConfig = field(default_factory=HandEyeLookAndMoveConfig)
    z_speed: int = 900
    z_accel: int = 650
    x_speed: int = 850
    x_accel: int = 650
    r_speed: int = 800
    r_accel: int = 500
    grip_speed: int = 400
    fallback_open_pos: int = 1809
    fallback_close_pos: int = 2726
    grip_settle_s: float = 0.45
    move_timeout_s: float = 8.0


def _parse_slot(raw: dict, fallback: SlotPose) -> SlotPose:
    stack_val = raw.get("stack_z", fallback.stack_z)
    return SlotPose(
        x=float(raw.get("x", fallback.x)),
        r=float(raw.get("r", fallback.r)),
        work_z=float(raw.get("work_z", fallback.work_z)),
        safe_z=float(raw.get("safe_z", fallback.safe_z)),
        stack_z=None if stack_val is None else float(stack_val),
    )


def _parse_axis(raw: dict, fallback: AxisPose) -> AxisPose:
    return AxisPose(
        z=float(raw.get("z", fallback.z)),
        x=float(raw.get("x", fallback.x)),
        r=float(raw.get("r", fallback.r)),
    )


def load_workcell_poses(path: str | Path = DEFAULT_POSES_PATH) -> WorkcellPoses:
    p = Path(path)
    if not p.is_file():
        return WorkcellPoses()
    data = json.loads(p.read_text(encoding="utf-8"))
    base = WorkcellPoses()

    travel = _parse_axis(data.get("travel") or {}, base.travel)
    tview = _parse_axis(data.get("turntable_view") or {}, base.turntable_view)

    ts_raw = data.get("turntable_slots") or {}
    turntable_slots = {
        name: _parse_slot(ts_raw.get(name) or {}, default)
        for name, default in base.turntable_slots.items()
    }
    tray_raw = data.get("tray_slots") or {}
    tray_slots = {
        idx: _parse_slot(tray_raw.get(str(idx)) or tray_raw.get(idx) or {}, default)
        for idx, default in base.tray_slots.items()
    }
    ring_raw = data.get("ring_slots") or {}
    ring_slots = {
        idx: _parse_slot(ring_raw.get(str(idx)) or ring_raw.get(idx) or {}, default)
        for idx, default in base.ring_slots.items()
    }

    hm_raw = data.get("height_model") or {}
    hm_def = base.height_model
    height_model = HeightModel(
        use_parametric=bool(hm_raw.get("use_parametric", hm_def.use_parametric)),
        floor_z_mm=float(hm_raw.get("floor_z_mm", hm_def.floor_z_mm)),
        grip_offset_mm=float(hm_raw.get("grip_offset_mm", hm_def.grip_offset_mm)),
        material_height_mm=float(hm_raw.get("material_height_mm", hm_def.material_height_mm)),
        stack_clearance_mm=float(hm_raw.get("stack_clearance_mm", hm_def.stack_clearance_mm)),
        default_table_height_mm=float(hm_raw.get("default_table_height_mm", hm_def.default_table_height_mm)),
        min_table_height_mm=float(hm_raw.get("min_table_height_mm", hm_def.min_table_height_mm)),
        max_table_height_mm=float(hm_raw.get("max_table_height_mm", hm_def.max_table_height_mm)),
        tray_deck_height_mm=float(hm_raw.get("tray_deck_height_mm", hm_def.tray_deck_height_mm)),
        safe_z_mm=float(hm_raw.get("safe_z_mm", hm_def.safe_z_mm)),
        auto_height_from_radius=bool(hm_raw.get("auto_height_from_radius", hm_def.auto_height_from_radius)),
        camera_height_at_view_z_mm=float(
            hm_raw.get("camera_height_at_view_z_mm", hm_def.camera_height_at_view_z_mm)
        ),
        focal_radius_k=float(hm_raw.get("focal_radius_k", hm_def.focal_radius_k)),
        tof_enabled=bool(hm_raw.get("tof_enabled", hm_def.tof_enabled)),
        tof_offset_mm=float(hm_raw.get("tof_offset_mm", hm_def.tof_offset_mm)),
        tof_grip_depth_from_top_mm=float(
            hm_raw.get("tof_grip_depth_from_top_mm", hm_def.tof_grip_depth_from_top_mm)
        ),
    )

    tt_raw = data.get("tray_turntable") or {}
    tt_def = base.tray_turntable
    sp_raw = tt_raw.get("slot_positions") or {}
    slot_positions = {
        idx: int(sp_raw.get(str(idx), sp_raw.get(idx, val)))
        for idx, val in tt_def.slot_positions.items()
    }
    tray_turntable = TrayTurntableConfig(
        enabled=bool(tt_raw.get("enabled", tt_def.enabled)),
        servo_id=int(tt_raw.get("servo_id", tt_def.servo_id)),
        slot_positions=slot_positions,
        speed=int(tt_raw.get("speed", tt_def.speed)),
        settle_s=float(tt_raw.get("settle_s", tt_def.settle_s)),
        load_pose=_parse_axis(tt_raw.get("load_pose") or {}, tt_def.load_pose),
    )

    lm_raw = data.get("look_and_move") or {}
    lm_def = base.look_and_move
    px_raw = lm_raw.get("pixel_to_xr")
    pixel_to_xr = (
        (
            (float(px_raw[0][0]), float(px_raw[0][1])),
            (float(px_raw[1][0]), float(px_raw[1][1])),
        )
        if isinstance(px_raw, (list, tuple)) and len(px_raw) == 2
        else lm_def.pixel_to_xr
    )
    look_and_move = HandEyeLookAndMoveConfig(
        enabled=bool(lm_raw.get("enabled", lm_def.enabled)),
        target_u=float(lm_raw.get("target_u", lm_def.target_u)),
        target_v=float(lm_raw.get("target_v", lm_def.target_v)),
        pixel_to_xr=pixel_to_xr,
        x_min=float(lm_raw.get("x_min", lm_def.x_min)),
        x_max=float(lm_raw.get("x_max", lm_def.x_max)),
        r_min=float(lm_raw.get("r_min", lm_def.r_min)),
        r_max=float(lm_raw.get("r_max", lm_def.r_max)),
    )

    return WorkcellPoses(
        travel=travel,
        turntable_view=tview,
        turntable_slots=turntable_slots,
        tray_slots=tray_slots,
        ring_slots=ring_slots,
        height_model=height_model,
        tray_turntable=tray_turntable,
        look_and_move=look_and_move,
        z_speed=int(data.get("z_speed", base.z_speed)),
        z_accel=int(data.get("z_accel", base.z_accel)),
        x_speed=int(data.get("x_speed", base.x_speed)),
        x_accel=int(data.get("x_accel", base.x_accel)),
        r_speed=int(data.get("r_speed", base.r_speed)),
        r_accel=int(data.get("r_accel", base.r_accel)),
        grip_speed=int(data.get("grip_speed", base.grip_speed)),
        fallback_open_pos=int(data.get("fallback_open_pos", base.fallback_open_pos)),
        fallback_close_pos=int(data.get("fallback_close_pos", base.fallback_close_pos)),
        grip_settle_s=float(data.get("grip_settle_s", base.grip_settle_s)),
        move_timeout_s=float(data.get("move_timeout_s", base.move_timeout_s)),
    )


def save_workcell_poses(poses: WorkcellPoses, path: str | Path = DEFAULT_POSES_PATH) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    raw = asdict(poses)
    raw["tray_slots"] = {str(k): v for k, v in raw["tray_slots"].items()}
    raw["ring_slots"] = {str(k): v for k, v in raw["ring_slots"].items()}
    raw["tray_turntable"]["slot_positions"] = {
        str(k): v for k, v in raw["tray_turntable"]["slot_positions"].items()
    }
    tmp = p.with_suffix(".tmp")
    tmp.write_text(json.dumps(raw, indent=2, sort_keys=True), encoding="utf-8")
    tmp.replace(p)
    return p


class ArmWorkcellExecutor:
    """Executes calibrated workcell pick/store/place/stack motions over injected callbacks."""

    def __init__(
        self,
        poses: WorkcellPoses,
        send_arm_cmd,
        read_arm_state,
        read_gripper_state,
        read_tof_mm=None,
        stop_requested=None,
        sleep_fn=time.sleep,
        now_fn=time.monotonic,
    ) -> None:
        self.poses = poses
        self._send_arm_cmd = send_arm_cmd
        self._read_arm_state = read_arm_state
        self._read_gripper_state = read_gripper_state
        self._read_tof_mm = read_tof_mm
        self._stop_requested = stop_requested or (lambda: False)
        self._sleep = sleep_fn
        self._now = now_fn
        self.active_table_height_mm: float | None = None
        self._current_tray_slot: int | None = None

    def _check_stop(self) -> None:
        reason = self._stop_requested()
        if reason:
            raise RuntimeError(str(reason) if isinstance(reason, str) else "operation stopped")

    def _cmd(self, op: int, axis: int, target_cmm: int = 0, speed: int = 0, accel: int = 0) -> None:
        self._check_stop()
        ok, msg = self._send_arm_cmd(op, axis, target_cmm, speed, accel)
        if not ok:
            raise RuntimeError(f"arm cmd op={op} axis={axis} failed: {msg}")

    def _wait_axes(self, targets: dict[int, float], tol: float = 1.5) -> None:
        deadline = self._now() + self.poses.move_timeout_s
        while self._now() < deadline:
            self._check_stop()
            arm_map = self._read_arm_state() or {}
            all_ready = True
            for axis, goal in targets.items():
                info = arm_map.get(str(axis)) or arm_map.get(axis) or {}
                if not info:
                    all_ready = False
                    break
                if info.get("fault") or info.get("bus_faulted") or info.get("motion_blocked"):
                    raise RuntimeError(f"axis {axis} faulted ({info.get('fault_name', info.get('state_name'))})")
                if not info.get("homed"):
                    raise RuntimeError(f"axis {axis} not homed")
                pos = float(info.get("pos") or 0.0)
                state_name = str(info.get("state_name") or "")
                if state_name != "READY" or info.get("moving") or abs(pos - goal) > tol:
                    all_ready = False
                    break
            if all_ready:
                return
            self._sleep(0.03)
        raise RuntimeError(f"timed out waiting for axes {sorted(targets)}")

    def move_z(self, target_mm: float) -> None:
        target = float(target_mm)
        self._cmd(2, 0, int(round(target * 100.0)), self.poses.z_speed, self.poses.z_accel)
        self._wait_axes({0: target})

    def move_x(self, delta_x_mm: float) -> None:
        """Move arm X axis by relative offset (positive = right)."""
        arm_map = self._read_arm_state() or {}
        x_info = arm_map.get("1") or arm_map.get(1) or {}
        cur_x = float(x_info.get("pos") or 0.0) if x_info else 0.0
        target_x = cur_x + float(delta_x_mm)
        self._cmd(2, 1, int(round(target_x * 100.0)), self.poses.x_speed, self.poses.x_accel)
        self._wait_axes({1: target_x}, tol=1.0)

    def move_xr(self, target_x_mm: float, target_r_deg: float, safe_z_mm: float | None = None) -> None:
        req_z = max(Z_ROTATE_SAFE_MIN_MM, float(safe_z_mm if safe_z_mm is not None else self.poses.travel.z))
        arm_map = self._read_arm_state() or {}
        z_info = arm_map.get("0") or arm_map.get(0) or {}
        cur_z = float(z_info.get("pos") or 0.0) if z_info else 0.0
        # Always lift Z to safe height before rotating R to protect the vertical belt & prevent collisions.
        if not z_info or cur_z < (req_z - 1.5) or str(z_info.get("state_name") or "") != "READY":
            self.move_z(req_z)

        tx = float(target_x_mm)
        tr = float(target_r_deg)
        self._cmd(2, 1, int(round(tx * 100.0)), self.poses.x_speed, self.poses.x_accel)
        self._cmd(2, 2, int(round(tr * 100.0)), self.poses.r_speed, self.poses.r_accel)
        self._wait_axes({1: tx, 2: tr}, tol=2.0)

    def _move_gripper(self, slot: int, fallback_pos: int) -> None:
        _, cal = self._read_gripper_state()
        mask = int((cal or {}).get("captured_mask") or 0)
        if mask & (1 << slot):
            self._cmd(20, slot, 0, self.poses.grip_speed, 0)
        else:
            self._cmd(9, 0, int(fallback_pos), self.poses.grip_speed, 0)

        deadline = self._now() + max(0.8, self.poses.grip_settle_s * 3.0)
        start = self._now()
        while self._now() < deadline:
            self._check_stop()
            grip, _ = self._read_gripper_state()
            elapsed = self._now() - start
            if elapsed >= 0.25 and grip and grip.get("moving") is False:
                return
            if elapsed >= self.poses.grip_settle_s:
                return
            self._sleep(0.03)

    def gripper_open(self) -> None:
        self._move_gripper(2, self.poses.fallback_open_pos)

    def gripper_close(self) -> None:
        self._move_gripper(0, self.poses.fallback_close_pos)

    def update_table_height_from_radius(self, radius_px: float) -> float | None:
        arm_map = self._read_arm_state() or {}
        z_info = arm_map.get("0") or arm_map.get(0) or {}
        cur_z = float(z_info.get("pos") or self.poses.turntable_view.z) if z_info else self.poses.turntable_view.z
        est = self.poses.height_model.estimate_table_height_mm(
            radius_px, cur_z, self.poses.turntable_view.z,
        )
        if est is not None:
            self.active_table_height_mm = est
        return est

    def rotate_tray_to_slot(self, tray_idx: int) -> None:
        tt = self.poses.tray_turntable
        if not tt.enabled:
            return
        if tray_idx not in tt.slot_positions:
            raise KeyError(f"unknown rotatable tray slot: {tray_idx!r}")
        if self._current_tray_slot == tray_idx:
            return
        target_ticks = int(_clamp(tt.slot_positions[tray_idx], 0, 4095))
        self._cmd(OP_TRAY_SERVO, int(tt.servo_id), target_ticks, int(tt.speed), 0)
        self._sleep(max(0.0, float(tt.settle_s)))
        self._current_tray_slot = tray_idx

    def _resolve_z(
        self, kind: str, slot_pose: SlotPose, *, stacked: bool = False, use_tof: bool = False,
    ) -> float:
        hm = self.poses.height_model
        arm_map = self._read_arm_state() or {}
        z_info = arm_map.get("0") or arm_map.get(0) or {}
        cur_z = float(z_info.get("pos") or slot_pose.safe_z) if z_info else slot_pose.safe_z

        if use_tof and hm.tof_enabled and self._read_tof_mm is not None:
            dist = self._read_tof_mm()
            if dist is not None and 15.0 <= float(dist) <= 400.0:
                return hm.tof_grab_z(cur_z, float(dist))

        if hm.use_parametric:
            if kind == "table":
                return hm.table_grab_z(self.active_table_height_mm)
            if kind == "ring":
                return hm.ring_work_z(stacked=stacked)
            if kind == "tray":
                return hm.tray_work_z()

        if stacked:
            return slot_pose.stack_z if slot_pose.stack_z is not None else slot_pose.work_z + 60.0
        return slot_pose.work_z

    def _tray_slot_pose(self, tray_idx: int) -> SlotPose:
        tt = self.poses.tray_turntable
        if tt.enabled:
            return SlotPose(
                x=tt.load_pose.x,
                r=tt.load_pose.r,
                work_z=self.poses.height_model.tray_work_z(),
                safe_z=tt.load_pose.z,
            )
        if tray_idx not in self.poses.tray_slots:
            raise KeyError(f"unknown tray slot: {tray_idx!r}")
        return self.poses.tray_slots[tray_idx]

    def move_to_travel(self) -> None:
        self.move_xr(self.poses.travel.x, self.poses.travel.r, self.poses.travel.z)
        self.move_z(self.poses.travel.z)

    def move_to_turntable_view(self) -> None:
        self.move_xr(self.poses.turntable_view.x, self.poses.turntable_view.r, self.poses.turntable_view.z)
        self.move_z(self.poses.turntable_view.z)

    def _pick_at_coords(
        self, tx: float, tr: float, safe_z: float, z_resolver,
    ) -> None:
        self.gripper_open()
        self.move_xr(tx, tr, safe_z)
        work_z = float(z_resolver())
        self.move_z(work_z)
        self.gripper_close()
        self.move_z(safe_z)

    def _place_at_coords(
        self, tx: float, tr: float, safe_z: float, z_resolver,
    ) -> None:
        self.move_xr(tx, tr, safe_z)
        target_z = float(z_resolver())
        self.move_z(target_z)
        self.gripper_open()
        self.move_z(safe_z)

    def pick_turntable_slot_to_tray(
        self,
        slot_name: str,
        tray_idx: int,
        *,
        target_uv: tuple[float, float] | None = None,
    ) -> None:
        key = str(slot_name).strip().lower()
        if key not in self.poses.turntable_slots:
            raise KeyError(f"unknown turntable slot: {slot_name!r}")
        slot_pose = self.poses.turntable_slots[key]

        # Plan 2 optional Look-and-Move directly to visible material centroid
        tx, tr = slot_pose.x, slot_pose.r
        if target_uv is not None:
            computed = self.poses.look_and_move.compute_target_xr(
                self.poses.turntable_view.x,
                self.poses.turntable_view.r,
                target_uv[0],
                target_uv[1],
            )
            if computed is not None:
                tx, tr = computed

        self._pick_at_coords(
            tx, tr, slot_pose.safe_z,
            lambda: self._resolve_z("table", slot_pose, use_tof=True),
        )
        self.rotate_tray_to_slot(tray_idx)
        tray_pose = self._tray_slot_pose(tray_idx)
        self._place_at_coords(
            tray_pose.x, tray_pose.r, tray_pose.safe_z,
            lambda: self._resolve_z("tray", tray_pose),
        )

    def place_tray_to_ring(self, tray_idx: int, ring_id: int, *, stacked: bool = False) -> None:
        if ring_id not in self.poses.ring_slots:
            raise KeyError(f"unknown ring slot: {ring_id!r}")
        self.rotate_tray_to_slot(tray_idx)
        tray_pose = self._tray_slot_pose(tray_idx)
        self._pick_at_coords(
            tray_pose.x, tray_pose.r, tray_pose.safe_z,
            lambda: self._resolve_z("tray", tray_pose),
        )
        ring_pose = self.poses.ring_slots[ring_id]
        self._place_at_coords(
            ring_pose.x, ring_pose.r, ring_pose.safe_z,
            lambda: self._resolve_z("ring", ring_pose, stacked=stacked, use_tof=stacked),
        )

    def pick_ring_to_tray(self, ring_id: int, tray_idx: int) -> None:
        if ring_id not in self.poses.ring_slots:
            raise KeyError(f"unknown ring slot: {ring_id!r}")
        ring_pose = self.poses.ring_slots[ring_id]
        self._pick_at_coords(
            ring_pose.x, ring_pose.r, ring_pose.safe_z,
            lambda: self._resolve_z("ring", ring_pose, use_tof=True),
        )
        self.rotate_tray_to_slot(tray_idx)
        tray_pose = self._tray_slot_pose(tray_idx)
        self._place_at_coords(
            tray_pose.x, tray_pose.r, tray_pose.safe_z,
            lambda: self._resolve_z("tray", tray_pose),
        )
