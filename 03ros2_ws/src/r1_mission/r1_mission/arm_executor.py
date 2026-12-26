"""ROS-free 3-axis arm + bus-servo gripper + rotatable tray workcell primitives."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path
import math
import time

from .workcell_config import (
    ARM_CAL_FILE, DEFAULT_POSES_PATH, FACTORY, NAMES, Z_ROTATE_SAFE_MIN_MM,
    arm_feedback, arm_positions, bounded_defaults, calibrated_profiles, calibration, checked,
    checked_pose, merge, number, read_doc, update_file,
)

from .below_grab import BelowGrabConfig, DescentCheck, prepare_below
from .hand_eye import PARK_R_TOL_DEG
from .workcell_geometry import Z_KEYS, resolved_doc, station_docs, ring_solution
from .servo_tray import TrayTurntableConfig, parse_tray, tick, integer, slot_index

OP_TRAY_SERVO = 28
# Only for settled Z readback of a confirmed safe command, never for targets.
SAFE_Z_READBACK_TOL_MM = 0.5
RING_Z_READBACK_TOL_MM = 0.25


def ring_park_height(poses):
    z = poses.limits["z"]
    floor = max(poses.auto_safe_z, z["safe"])
    return min(z["max_limit"], floor + SAFE_Z_READBACK_TOL_MM + .1)


def ring_z_ready(poses, live, target):
    """The command must hold the full floor. Only the encoder has a tolerance."""
    safe = poses.limits["z"]["safe"]
    floor = max(poses.auto_safe_z, safe)
    return (target >= floor - 1e-6
            and live >= max(safe, floor - RING_Z_READBACK_TOL_MM))


_PROFILE_FAULT_NAMES = {
    1: "参数非法", 2: "FD投递失败", 3: "总线占用异常",
    4: "FD应答失败", 5: "电机未使能", 6: "堵转保护锁存",
    7: "位置反馈超时", 8: "状态反馈超时", 9: "释放总线异常",
}


def arm_motor_detail(raw: bytes) -> dict:
    """Only Z/X MOTOR faults own E1..E9. R always reports its Z gate."""
    if len(raw) < 36 or raw[3] not in (0, 1) or raw[1] != 2 or not 0xE1 <= raw[33] <= 0xE9:
        return {}
    code = raw[33] & 0x0F
    return dict(fault_detail=code, fault_detail_name=_PROFILE_FAULT_NAMES[code],
                motor_flags=f"0x{raw[34]:02X}")


def _axis_info(feedback, axis):
    return feedback.get(str(axis)) or feedback.get(axis) or {}


def _target_matches(info, goal):
    """Compare the echoed command at the same resolution as MOVE_ABS."""
    if "target" not in info:  # Legacy position-only feedback
        return True
    try:
        target = number(info["target"], "target")
    except (ValueError, TypeError, OverflowError):
        return False
    return abs(target - round(goal * 100) / 100.) <= 1e-7


def _needs_move(feedback, axis, goal):
    info = _axis_info(feedback, axis)
    # A nearby encoder value alone cannot confirm that the drive holds this
    # command. Position-only legacy reports omit the echo and arrival bit.
    return (info.get("state_name") != "READY" or info.get("moving") is not False
            or not info.get("arrived", True) or not _target_matches(info, goal)
            or abs(float(info["pos"])-goal) > .350000001)


def _settled_z_target(z, goal):
    # arm_positions has already checked freshness, homing and faults.
    return (z.get("state_name") == "READY" and z.get("moving") is False
            and not z.get("home_active") and z.get("arrived", True)
            and "target" in z and _target_matches(z, goal))


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(value)))


@dataclass
class AxisPose:
    z: float
    x: float
    r: float


@dataclass
class PlaceView(AxisPose):
    stack_z: float | None = None


@dataclass
class SlotPose:
    x: float
    r: float
    work_z: float
    safe_z: float = FACTORY["z"][1]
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
    safe_z_mm: float = FACTORY["z"][1]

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
        "left": SlotPose(x=110.0, r=-28.0, work_z=112.0, safe_z=FACTORY["z"][1]),
        "right": SlotPose(x=110.0, r=28.0, work_z=112.0, safe_z=FACTORY["z"][1]),
        "down": SlotPose(x=65.0, r=0.0, work_z=112.0, safe_z=FACTORY["z"][1]),
    }


def _default_tray_slots() -> dict[int, SlotPose]:
    return {
        0: SlotPose(x=20.0, r=-85.0, work_z=65.0, safe_z=FACTORY["z"][1]),
        1: SlotPose(x=20.0, r=-85.0, work_z=65.0, safe_z=FACTORY["z"][1]),
        2: SlotPose(x=20.0, r=-85.0, work_z=65.0, safe_z=FACTORY["z"][1]),
    }


def _default_ring_slots() -> dict[int, SlotPose]:
    return {
        1: SlotPose(x=115.0, r=-30.0, work_z=22.0, safe_z=FACTORY["z"][1], stack_z=100.0),
        2: SlotPose(x=115.0, r=0.0, work_z=22.0, safe_z=FACTORY["z"][1], stack_z=100.0),
        3: SlotPose(x=115.0, r=30.0, work_z=22.0, safe_z=FACTORY["z"][1], stack_z=100.0),
    }


@dataclass
class WorkcellPoses:
    travel: AxisPose = field(default_factory=lambda: AxisPose(Z_ROTATE_SAFE_MIN_MM, 0., 0.))
    turntable_view: AxisPose = field(default_factory=lambda: AxisPose(z=FACTORY["z"][1], x=25.0, r=0.0))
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
    qr_view: AxisPose = field(default_factory=lambda: AxisPose(FACTORY["z"][1], 0., 0.))
    place_view: PlaceView = field(default_factory=lambda: PlaceView(FACTORY["z"][1], 25., 0.))
    limits: dict = field(default_factory=dict, repr=False)
    work_z: dict = field(default_factory=dict)
    auto_safe_z: float = 0.
    visual_docs: dict = field(default_factory=dict, repr=False)
    hand_eye: dict = field(default_factory=dict)
    hand_eye_reference: dict = field(default_factory=dict, repr=False)
    below_grab: BelowGrabConfig = field(default_factory=BelowGrabConfig)
    ring_slots_saved: dict[int, bool] = field(default_factory=lambda: dict.fromkeys(range(1, 4), False))
    ring_stack_z_saved: dict[int, bool] = field(default_factory=lambda: dict.fromkeys(range(1, 4), False))
    hand_eye_scan: dict = field(default_factory=dict, repr=False)
    assist_margin_mm: float = 2.
    camera_ops_extrinsic: dict | None = field(default=None, repr=False)
    camera_ops_mode: str = "auto"


def ring_height(pose, stacked):
    if not stacked:
        return pose.work_z
    return pose.stack_z if pose.stack_z is not None else pose.work_z + 60.


def checked_ring(pose, limits, *, stacked):
    """Check the destination before picking anything up."""
    checked("x", pose.x, limits)
    checked("r", pose.r, limits)
    safe = checked("z", pose.safe_z, limits)
    z = checked("z", ring_height(pose, stacked), limits)
    if safe < max(limits["z"]["safe"], z):
        raise ValueError("环位安全 Z 低于旋转门槛或目标高度")
    return z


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


def load_workcell_poses(path: str | Path = DEFAULT_POSES_PATH, *,
                        calibration_path=ARM_CAL_FILE, require_saved=False, live=None,
                        selected=None) -> WorkcellPoses:
    raw = read_doc(path)
    limits = calibration(calibration_path, live)
    docs = station_docs(path)
    data = resolved_doc(path, raw, limits, docs)
    defaults = bounded_defaults(limits)
    base = WorkcellPoses()
    gripper = read_doc(calibration_path).get("gripper")
    grip_speed = gripper.get("speed") if isinstance(gripper, dict) else None
    if type(grip_speed) is not int or not 0 <= grip_speed <= 4095:
        grip_speed = int(data.get("grip_speed", base.grip_speed))
    cal_open = gripper.get("open_raw") if isinstance(gripper, dict) else None
    fallback_open = cal_open if type(cal_open) is int and 0 <= cal_open <= 4095 else int(data.get("fallback_open_pos", base.fallback_open_pos))
    cal_close = gripper.get("closed_raw") if isinstance(gripper, dict) else None
    fallback_close = cal_close if type(cal_close) is int and 0 <= cal_close <= 4095 else int(data.get("fallback_close_pos", base.fallback_close_pos))
    top = limits["z"]["max_limit"]
    base.height_model.safe_z_mm = top
    def default_value(axis, value):
        row = limits[axis]
        return min(row["max_limit"], max(row["min_limit"], value))
    for group in (base.turntable_slots, base.tray_slots, base.ring_slots):
        for slot in group.values():
            slot.safe_z = top
            slot.x = default_value("x", slot.x)
            slot.r = default_value("r", slot.r)
            slot.work_z = default_value("z", slot.work_z)
            if slot.stack_z is not None:
                slot.stack_z = default_value("z", slot.stack_z)
    views = {}
    for key in NAMES:
        # A default shown in the editor is not a taught camera position.
        if selected and key != selected:
            views[key] = defaults[key]
            continue
        required = "zxr" if key == "qr_view" else "xr"
        if require_saved and not all(k in (raw.get(key) or {}) for k in required):
            raise ValueError(f"请先在机械臂页示教或保存 {key}")
        views[key] = checked_pose(key, merge(defaults[key], data.get(key) or {}), limits)
    for k in "zxr":
        speed, accel = k + "_speed", k + "_accel"
        data[speed], data[accel] = calibrated_profiles(
            limits, k, data.get(speed, getattr(base, speed)), data.get(accel, getattr(base, accel)))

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
    ring_slots, ring_saved, stack_saved = {}, {}, {}
    for idx, default in base.ring_slots.items():
        key = str(idx)
        row = ring_raw.get(key) or {}
        # Missing stack_z uses work_z + 60, never the factory example's 100.
        ring_slots[idx] = _parse_slot({"stack_z": None, **row}, default)
        ring_saved[idx] = ((data.get("ring_slots_saved") or {}).get(key) is True
                           and all(k in row for k in ("x", "r", "work_z")))
        stack_saved[idx] = (row.get("stack_z") is not None and
                            (data.get("ring_stack_z_saved") or {}).get(key, True) is True)
    below = BelowGrabConfig.from_document(data if selected is None else {}, limits)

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

    tray_turntable = parse_tray(
        data.get("tray_turntable", {}) if selected in (None, "tray_turntable") else {}, limits)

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
        limits=limits, visual_docs=docs, hand_eye=data.get("hand_eye") or {},
        hand_eye_reference=data.get("hand_eye_reference") or {},
        hand_eye_scan=data.get("hand_eye_scan") or {},
        camera_ops_extrinsic=data.get("camera_ops_extrinsic"),
        camera_ops_mode=data.get("camera_ops_mode", "auto"),
        assist_margin_mm=data.get("assist_margin_mm", 2.),
        auto_safe_z=data["auto_safe_z"], work_z={k: data[k] for k in Z_KEYS if data.get(k) is not None},
        travel=AxisPose(**views["travel"]),
        qr_view=AxisPose(**views["qr_view"]),
        place_view=PlaceView(**views["place_view"]),
        turntable_view=AxisPose(**views["turntable_view"]),
        turntable_slots=turntable_slots,
        tray_slots=tray_slots,
        ring_slots=ring_slots,
        ring_slots_saved=ring_saved,
        ring_stack_z_saved=stack_saved,
        below_grab=below,
        height_model=height_model,
        tray_turntable=tray_turntable,
        look_and_move=look_and_move,
        z_speed=int(data.get("z_speed", base.z_speed)),
        z_accel=int(data.get("z_accel", base.z_accel)),
        x_speed=int(data.get("x_speed", base.x_speed)),
        x_accel=int(data.get("x_accel", base.x_accel)),
        r_speed=int(data.get("r_speed", base.r_speed)),
        r_accel=int(data.get("r_accel", base.r_accel)),
        grip_speed=grip_speed,
        fallback_open_pos=fallback_open,
        fallback_close_pos=fallback_close,
        grip_settle_s=float(data.get("grip_settle_s", base.grip_settle_s)),
        move_timeout_s=float(data.get("move_timeout_s", base.move_timeout_s)),
    )


def save_workcell_poses(poses: WorkcellPoses, path: str | Path = DEFAULT_POSES_PATH) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    raw = asdict(poses)
    raw.update(raw.pop("work_z"))
    raw.pop("visual_docs")
    if poses.camera_ops_extrinsic is None:
        raw.pop("camera_ops_extrinsic")
    if poses.camera_ops_mode == "auto":
        raw.pop("camera_ops_mode")
    raw.pop("auto_safe_z")
    limits = raw.pop("limits") or calibration()
    raw["below_grab"] = asdict(poses.below_grab.validate(limits))
    for field_name in ("ring_slots_saved", "ring_stack_z_saved"):
        raw[field_name] = {str(k): v is True for k, v in raw[field_name].items()}
    for idx, saved in poses.ring_slots_saved.items():
        if saved:
            for stacked in (False, True):
                checked_ring(poses.ring_slots[idx], limits, stacked=stacked)
    for name in NAMES:
        raw[name] = checked_pose(name, raw[name], limits)
    raw["tray_slots"] = {str(k): v for k, v in raw["tray_slots"].items()}
    raw["ring_slots"] = {str(k): v for k, v in raw["ring_slots"].items()}
    raw["tray_turntable"]["slot_positions"] = {
        str(k): v for k, v in raw["tray_turntable"]["slot_positions"].items()
    }
    if poses.tray_turntable.load_pose.saved:
        poses.tray_turntable.require(limits, ())
    # Calibration is authoritative at runtime. Do not copy it into legacy overrides.
    for k in "zxr":
        for suffix, field_name in (("_speed", "speed_mm_s"), ("_accel", "accel_mm_s2")):
            if field_name in limits[k]:
                raw.pop(k + suffix, None)
    update_file(p, raw)
    return p


class _WorkcellMotion:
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
        self._sent = {}
        self._linked_tray_floor = None
        self._cleared = set()
        self._rings = {}
        self._send_arm_cmd = send_arm_cmd
        self._read_arm_state = read_arm_state
        self._read_gripper_state = read_gripper_state
        self._read_tof_mm = read_tof_mm
        self._stop_requested = stop_requested or (lambda: False)
        self._sleep = sleep_fn
        self._now = now_fn
        self.active_table_height_mm: float | None = None

    def stop_issued_axes(self):
        # Stop remains available on cancel, timeout and feedback faults.
        for axis in tuple(self._sent):
            self._send_arm_cmd(3, axis, 0, 0, 0)
        self._sent.clear()

    def _check_stop(self) -> None:
        reason = self._stop_requested()
        if reason:
            raise RuntimeError(str(reason) if isinstance(reason, str) else "operation stopped")

    def _cmd(self, op: int, axis: int, target_cmm: int = 0, speed: int = 0, accel: int = 0,
             *, linked_tray=False) -> None:
        self._check_stop()
        if op == OP_TRAY_SERVO:
            self.guard_tray(linked=linked_tray)
        if op == 2:
            self._sent[axis] = self._now()
        ok, msg = self._send_arm_cmd(op, axis, target_cmm, speed, accel)
        if not ok:
            raise RuntimeError(f"arm cmd op={op} axis={axis} failed: {msg}")

    def _wait_axes(self, targets: dict[int, float], tol: float = 1.5, *, park: bool = False) -> None:
        deadline = self._now() + self.poses.move_timeout_s
        detail = ""
        while self._now() < deadline:
            self._check_stop()
            arm_map = self._read_arm_state() or {}
            if getattr(self, "_linked_tray_floor", None) is not None:
                self._guard_tray_transit(arm_map)
            all_ready = True
            for axis, goal in targets.items():
                info = _axis_info(arm_map, axis)
                if not info:
                    all_ready = False
                    break
                if info.get("fault") or info.get("bus_faulted") or info.get("motion_blocked"):
                    reason = info.get("fault_name", info.get("state_name"))
                    if info.get("fault_detail_name"):
                        reason = f"MOTOR: {info['fault_detail_name']}"
                        if info.get("motor_flags") is not None:
                            reason += f", mf={info['motor_flags']}"
                    raise RuntimeError(f"axis {axis} faulted ({reason})")
                if not info.get("homed"):
                    raise RuntimeError(f"axis {axis} not homed")
                stamp = info.get("rx_mono")
                if stamp is not None and (stamp <= self._sent.get(axis, -math.inf)
                                          or self._now() - stamp > .60):
                    all_ready = False
                    break
                pos = float(info["pos"])
                if not math.isfinite(pos) or info.get("motor_ok") is False:
                    raise RuntimeError("invalid motor feedback")
                if axis == 0 and goal >= self._safe_height():
                    detail = f" (live={pos:.2f}mm, safe={goal:.2f}mm)"
                state_name = str(info.get("state_name") or "")
                limit = PARK_R_TOL_DEG if park and axis == 2 else tol
                if (state_name != "READY" or info.get("moving") or not info.get("arrived", True)
                        or abs(pos - goal) > limit or not _target_matches(info, goal)):
                    all_ready = False
                    break
            if all_ready:
                for axis in targets:
                    self._sent.pop(axis, None)
                return
            self._sleep(0.03)
        raise RuntimeError(f"timed out waiting for axes {sorted(targets)}{detail}")

    def _recover_timeout(self, feedback):
        # Pre-motion only. Verify every axis before issuing even one CLEAR_FAULT.
        if self._sent or not self.poses.limits:
            return feedback
        candidates = []
        for axis, k in enumerate("zxr"):
            info = _axis_info(feedback, axis)
            if (not info.get("homed") or info.get("moving") is not False
                    or info.get("motor_ok") is not True or info.get("bus_faulted")
                    or info.get("motion_blocked") or info.get("estop") or info.get("limit_sw")
                    or info.get("home_active") or info.get("emergency_stop")
                    or not 0 <= self._now()-number(info.get("rx_mono"), "rx_mono") <= .60):
                return feedback
            row = self.poses.limits[k]
            pos = number(info.get("pos"), k)
            board_top = info.get("max_limit")
            # Only healthy peers may straddle a limit by an encoder increment.
            tol = .5 if info.get("state_name") == "READY" and not info.get("fault") else 0.
            if board_top is not None and pos > number(board_top, "驱动器上限") + tol:
                return feedback
            if not row["min_limit"] - tol <= pos <= row["max_limit"] + tol:
                return feedback
            if info.get("state_name") == "FAULT" and type(info.get("fault")) is int and info["fault"] == 1:
                checked(k, info.get("pos"), self.poses.limits)
                if axis in self._cleared:
                    return feedback
                candidates.append(axis)
            elif info.get("fault") or info.get("state_name") != "READY":
                return feedback
        if len(candidates) != 1:
            return feedback
        axis, = candidates
        self._cleared.add(axis)
        issued = self._now()
        self._cmd(4, axis)
        while self._now()-issued < 2.:
            self._check_stop()
            self._sleep(.03)
            self._check_stop()
            fresh = self._read_arm_state() or {}
            info = _axis_info(fresh, axis)
            if info.get("estop") or info.get("emergency_stop") or info.get("limit_sw"):
                break
            if info.get("fault") not in (0, 1) or info.get("moving") or info.get("bus_faulted") or info.get("motion_blocked"):
                break
            if (info.get("rx_mono", 0.) > issued and info.get("state_name") == "READY"
                    and info.get("motor_ok") and info.get("moving") is False and not info.get("fault")):
                checked("zxr"[axis], info["pos"], self.poses.limits)
                return fresh
        raise RuntimeError("清除历史 TIMEOUT 后未确认 READY，禁止继续")

    def _pose_feedback(self):
        """Validate position, state and freshness on the same snapshot as target."""
        self._check_stop()
        feedback = self._read_arm_state() or {}
        if any(_axis_info(feedback, i).get("fault") == 1 for i in range(3)):
            feedback = self._recover_timeout(feedback)
        current = arm_positions(feedback, self._now(), require_stamp=bool(self.poses.limits))
        for k, live in current.items():
            if self.poses.limits:
                row = self.poses.limits[k]
                if not row["min_limit"]-1.5 <= live <= row["max_limit"]+1.5:
                    raise RuntimeError(f"{k.upper()} 实测超软限位")
        return current, feedback

    def _position(self):
        return self._pose_feedback()[0]

    def _target(self, k, value):
        if self.poses.limits:
            return checked(k, value, self.poses.limits)
        return float(value)

    def _safe_height(self):
        return self.poses.limits.get("z", {}).get("safe", Z_ROTATE_SAFE_MIN_MM)

    def move_z(self, target_mm: float) -> None:
        target = self._target("z", target_mm)
        current, feedback = self._pose_feedback()
        if not _needs_move(feedback, 0, target) and (current["z"] >= self._safe_height() or target < self._safe_height()):
            return
        self._cmd(2, 0, round(target * 100), self.poses.z_speed, self.poses.z_accel)
        self._wait_axes({0: target})

    def _ensure_safe_z(self, goal, *, floor=False, error="Z 未达到安全高度"):
        """Return one READY snapshot for the following move. Never lower for clearance."""
        goal = self._target("z", goal)
        if goal < self._safe_height():
            raise ValueError("安全 Z 低于旋转联锁高度")
        current, feedback = self._pose_feedback()
        live = current["z"]
        if floor and live >= goal + .005:
            return feedback
        z = _axis_info(feedback, 0)
        if _settled_z_target(z, goal) and abs(live - goal) <= SAFE_Z_READBACK_TOL_MM:
            return feedback
        # Position-only legacy reports must reach the full height.
        if live >= min(goal, self._safe_height()) and not _needs_move(feedback, 0, goal):
            return feedback
        self.move_z(goal)
        current, feedback = self._pose_feedback()
        live, z = current["z"], _axis_info(feedback, 0)
        if (not _target_matches(z, goal) or live < goal - SAFE_Z_READBACK_TOL_MM
                or (live < goal and not _settled_z_target(z, goal))):
            raise RuntimeError(f"{error} (live={live:.2f}mm, safe={goal:.2f}mm, target={z.get('target')})")
        return feedback

    def move_x(self, delta_x_mm: float) -> None:
        pos = self._position()
        self.move_xr(pos["x"] + float(delta_x_mm), pos["r"], self._safe_height())

    def move_xr(self, target_x_mm: float, target_r_deg: float, safe_z_mm: float | None = None,
                *, park: bool = False) -> None:
        tx = self._target("x", target_x_mm)
        tr = self._target("r", target_r_deg)
        safe = self._safe_height()
        req_z = max(safe, safe_z_mm if safe_z_mm is not None else self.poses.travel.z)
        reason = "Z 实测高度低于旋转联锁" if req_z == safe else "未达到要求的安全高度"
        feedback = self._ensure_safe_z(req_z, floor=True, error=reason + "，禁止伸臂或转动")
        self._issue_xr(tx, tr, feedback, park=park)

    def _issue_xr(self, tx, tr, feedback, *, park=False):
        pending = {}
        for axis, k, value in ((1, "x", tx), (2, "r", tr)):
            if _needs_move(feedback, axis, value):
                self._cmd(2, axis, round(value * 100), getattr(self.poses, k+"_speed"),
                          getattr(self.poses, k+"_accel"))
                pending[axis] = value
        if pending:
            self._wait_axes(pending, tol=1.5, park=park)

    def _move_gripper(self, slot: int, fallback_pos: int) -> None:
        before_grip, cal = self._read_gripper_state()
        before_rx = before_grip.get("rx_mono")
        before_pos = before_grip.get("pos")
        live = bool(before_grip)
        mask = int((cal or {}).get("captured_mask") or 0)
        if mask & (1 << slot):
            self._cmd(20, slot, 0, self.poses.grip_speed, 0)
        else:
            self._cmd(9, 0, int(fallback_pos), self.poses.grip_speed, 0)

        start = self._now()
        settle = self.poses.grip_settle_s
        deadline = start + max(2.0, settle * 4.0)
        last_rx = before_rx
        seen_motion = False
        still_since = hold_until = None
        low = high = 0
        while True:
            self._check_stop()
            grip, _ = self._read_gripper_state()
            now = self._now()
            elapsed = now - start
            if now >= deadline:
                raise RuntimeError("等待夹爪停稳超时")
            # A lost stream must never downgrade a live operation to a timed wait.
            live = live or bool(grip)
            if not live and elapsed >= settle:
                return

            # Timestamped feedback must advance. Re-reading a cached frame
            # cannot establish either movement or a zero-speed interval.
            rx = grip.get("rx_mono")
            unstamped = last_rx is None and "rx_mono" not in grip
            timely = (type(rx) in (int, float) and 0 <= now - rx <= .6
                      and (last_rx is None or rx >= last_rx))
            moving = grip.get("moving")
            if type(moving) is not bool or not (unstamped or timely):
                still_since = hold_until = None
            elif unstamped or last_rx is None or rx > last_rx:
                if last_rx is not None and rx - last_rx > .6:
                    still_since = None
                last_rx = rx
                pos = grip.get("pos")
                has_pos = type(pos) in (int, float) and math.isfinite(pos)
                displaced = has_pos and type(before_pos) in (int, float) and abs(pos - before_pos) >= 8
                seen_motion = seen_motion or moving or displaced
                stopped = not moving and (seen_motion or elapsed >= max(.55, settle))

                # A loaded servo may stay marked moving. Require a bounded
                # position range over distinct zero-speed samples during close.
                speed = grip.get("speed")
                if slot == 0 and moving and type(speed) in (int, float) and speed == 0 and has_pos:
                    stamp = now if unstamped else rx
                    low, high = min(low, pos), max(high, pos)
                    if still_since is None or high - low > 3:
                        still_since = stamp
                        low = high = pos
                    stopped = elapsed >= .35 and stamp - still_since >= .18
                else:
                    still_since = None

                if not stopped:
                    hold_until = None
                elif slot != 0:
                    return
                elif hold_until is None:
                    hold_until = now + .12

            # Keep polling for cancellation and renewed motion during the hold.
            if hold_until is not None and now >= hold_until:
                return
            self._sleep(min(.02, deadline - now, (hold_until or deadline) - now))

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

    def _tray_limits(self):
        # Standalone callers may not have an RK calibration file.
        return self.poses.limits or {
            k: dict(min_limit=lo, max_limit=hi, safe=self._safe_height())
            for k, (lo, hi) in FACTORY.items()
        }

    def guard_tray(self, *, linked=False):
        self._check_stop()
        return self.poses.tray_turntable.guard(
            self._read_arm_state() or {}, self._now(), self._tray_limits(),
            require_stamp=bool(self.poses.limits), linked=linked)

    def _guard_tray_transit(self, feedback):
        # A full tray guard requires all axes READY. During the linked XR
        # transfer only X/R may move. Keep checking the Z floor at every
        # feedback poll, including bus faults and the original floor tolerance.
        live, z = arm_feedback(feedback, self._now(), require_stamp=bool(self.poses.limits))["z"]
        floor = self._linked_tray_floor
        target = checked("z", z.get("target", live), self._tray_limits())
        tolerance = 1.5 if z.get("arrived", True) else .02
        at_floor = (_settled_z_target(z, floor) and z.get("arrived") is True
                    and live >= floor-SAFE_Z_READBACK_TOL_MM)
        if (z.get("state_name") != "READY" or z.get("moving") or z.get("home_active")
                or abs(live-target) > tolerance or (live < floor and not at_floor)):
            raise RuntimeError("托盘与 XR 联动期间 Z 未保持安全高度")

    def _start_tray(self, target, speed=None, *, linked=False):
        tt = self.poses.tray_turntable
        speed = integer(tt.speed if speed is None else speed, "托盘速度", 4095)
        self._cmd(OP_TRAY_SERVO, 2, tick(target), speed, linked_tray=linked)
        # Count from a successful reply, never from before transmission.
        return self._now() + tt.settle_s

    def _wait_tray(self, deadline, *, linked):
        while True:
            self.guard_tray(linked=linked)
            remaining = deadline - self._now()
            if remaining <= 0.:
                return
            self._sleep(min(.03, max(.0001, remaining)))

    def rotate_tray(self, target, speed=None, *, linked=False):
        deadline = self._start_tray(target, speed, linked=linked)
        self._wait_tray(deadline, linked=linked)

    def rotate_tray_to_slot(self, tray_idx: int, *, linked=False) -> None:
        self.rotate_tray(self.poses.tray_turntable.target(tray_idx), linked=linked)

    def tray_action(self, tray_idx, action):
        """Only linked moves may lift automatically. Manual rotation is guarded in _cmd."""
        if action not in ("go_safe", "go_work", "test_place", "test_pick"):
            raise ValueError("未知托盘动作")
        if tray_idx is None and action.startswith("test"):
            raise ValueError("取放测试需要指定槽号")
        pose = self._tray_slot_pose(tray_idx)
        if action == "test_pick":
            self.gripper_open()
        self._ensure_safe_z(pose.safe_z, floor=True)
        self.guard_tray(linked=True)
        tray_deadline = self._now()
        if tray_idx is not None:
            tray_deadline = self._start_tray(self.poses.tray_turntable.target(tray_idx), linked=True)
            self._linked_tray_floor = pose.safe_z
        try:
            self.move_xr(pose.x, pose.r, pose.safe_z)
        finally:
            self._linked_tray_floor = None
        self.guard_tray(linked=True)
        self._ensure_safe_z(pose.safe_z)
        self._wait_tray(tray_deadline, linked=True)
        if action == "go_safe":
            return
        self.move_z(self._resolve_z("tray", pose))
        if action == "go_work":
            return
        if action == "test_place":
            self.gripper_open()
        else:
            self.gripper_close()
        self.move_z(pose.safe_z)
        self.guard_tray(linked=True)

    def _resolve_z(
        self, kind: str, slot_pose: SlotPose, *, stacked: bool = False, use_tof: bool = False,
    ) -> float:
        if kind == "tray" and self.poses.tray_turntable.enabled:
            return self.poses.tray_turntable.require(self._tray_limits(), ()).work_z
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

    def _tray_slot_pose(self, tray_idx: int | None) -> SlotPose:
        lp = self.poses.tray_turntable.require(
            self._tray_limits(), () if tray_idx is None else (tray_idx,))
        return SlotPose(x=lp.x, r=lp.r, work_z=lp.work_z, safe_z=lp.safe_z)

    def move_to_pose(self, pose: AxisPose) -> None:
        target = self._target("z", pose.z)
        _, feedback = self._pose_feedback()
        self._target("x", pose.x)
        self._target("r", pose.r)
        if _needs_move(feedback, 1, pose.x) or _needs_move(feedback, 2, pose.r):
            self.move_xr(pose.x, pose.r, max(self._safe_height(), self.poses.auto_safe_z))
        if target >= self._safe_height():
            self._ensure_safe_z(target)
        else:
            _, feedback = self._pose_feedback()
            if _needs_move(feedback, 0, target):
                self.move_z(target)
                self._position()

    def move_to_travel(self) -> None:
        if self.poses.travel.z < self._safe_height():
            raise ValueError("跑图位低于旋转联锁高度")
        self.move_to_pose(self.poses.travel)

    def ensure_gripper_open(self) -> None:
        """Open gripper for observation views unless fresh telemetry already confirms open."""
        grip, cal = self._read_gripper_state()
        grip = grip or {}
        cal = cal or {}
        mask = int(cal.get("captured_mask") or 0)
        opened = cal.get("open_raw") if (mask & 4) else None
        if opened is None:
            opened = self.poses.fallback_open_pos
        pos = grip.get("pos")
        moving = grip.get("moving")
        rx = grip.get("rx_mono")
        fresh = rx is None or (type(rx) in (int, float) and 0.0 <= self._now() - rx <= 0.6)
        if (
            fresh
            and grip.get("online", True) is not False
            and pos is not None
            and moving is False
            and abs(int(pos) - int(opened)) <= 35
        ):
            return
        self.gripper_open()

    def require_shift_gripper(self):
        # Every transfer is scheduled BETWEEN complete tray/ring operations.
        # Never open an unknown or loaded claw merely to pass this interlock.
        grip, cal = self._read_gripper_state()
        grip, cal = grip or {}, cal or {}
        opened = cal.get("open_raw") if int(cal.get("captured_mask") or 0) & 4 else None
        if opened is None:
            opened = self.poses.fallback_open_pos
        if (cal.get("active") or grip.get("online") is not True or grip.get("err")
                or grip.get("moving") is not False or type(grip.get("rx_mono")) not in (float, int)
                or not 0. <= self._now()-grip["rx_mono"] <= .6
                or type(grip.get("pos")) not in (float, int)
                or not 0 <= opened <= 4095 or not abs(grip["pos"]-opened) <= 35):
            raise RuntimeError("补行程要求空爪张开且反馈新鲜、在线、无故障并已停稳")

    def park_for_ring_shift(self):
        """Raise first and retract. Return command echoes to lock during OPS."""
        self.require_shift_gripper()
        floor = max(self.poses.auto_safe_z, self._safe_height())
        tx = self._target("x", 0.)
        live, feedback = self._pose_feedback()
        target = number(_axis_info(feedback, 0).get("target"), "Z 目标")
        if target < floor - 1e-6:
            self.move_z(ring_park_height(self.poses))
            live, feedback = self._pose_feedback()
            target = number(_axis_info(feedback, 0).get("target"), "Z 目标")
        if not ring_z_ready(self.poses, live["z"], target):
            raise RuntimeError("补行程抬升未达到安全 Z，禁止收臂或移动")
        # Use this checked READY snapshot. A second generic Z settle could
        # lower a higher park command or apply the looser ordinary tolerance.
        tr = self._target("r", number(_axis_info(feedback, 2).get("target"), "R 目标"))
        self._issue_xr(tx, tr, feedback)
        live, feedback = self._pose_feedback()
        targets = {k: number(_axis_info(feedback, i).get("target"), k) for i, k in enumerate("zxr")}
        if (not ring_z_ready(self.poses, live["z"], targets["z"])
                or abs(live["x"]) > 1. or targets["x"] != 0.):
            raise RuntimeError("补行程前必须达到安全 Z 并收回 X 至 0±1 mm")
        self.require_shift_gripper()
        return targets

    def move_to_qr_view(self) -> None:
        self.move_to_pose(self.poses.qr_view)

    def move_to_turntable_view(self) -> None:
        self.move_to_pose(self.poses.turntable_view)
        self.ensure_gripper_open()

    def move_to_place_view(self, stacked=False) -> None:
        p = self.poses.place_view
        z = p.stack_z if stacked and p.stack_z is not None else p.z
        self.move_to_pose(AxisPose(z, p.x, p.r))
        self.ensure_gripper_open()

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
        self._tray_slot_pose(tray_idx)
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

        z1 = self.poses.work_z.get(Z_KEYS[0])
        self._pick_at_coords(
            tx, tr, self.poses.auto_safe_z if z1 is not None else slot_pose.safe_z,
            lambda: z1 if z1 is not None else self._resolve_z("table", slot_pose, use_tof=True),
        )
        self.tray_action(tray_idx, "test_place")

    def pick_below_uv_to_tray(self, u, v, tray_idx, *, dry_run=False):
        limits = self._tray_limits()
        tray_idx = slot_index(tray_idx)
        self.poses.tray_turntable.require(limits, (tray_idx,))
        solver = prepare_below(self.poses, dry_run=dry_run)
        cfg = solver.cfg
        view = self.poses.turntable_view
        checked_pose("turntable_view", asdict(view), limits)
        safe_z = checked("z", max(self._safe_height(), view.z, self.poses.auto_safe_z), limits)
        tx, tr, ok, reason = solver.solve(u, v)
        if not ok:
            raise RuntimeError(f"转盘下方解算超限或无效: {reason}")
        if cfg.grab_z_saved and cfg.grab_z_mm > safe_z:
            raise ValueError("抓料 Z 高于观测安全高度")
        self._check_stop()
        if dry_run:
            # move_xr verifies the full observation height before either axis.
            self.move_xr(tx, tr, safe_z)
            return
        self._pick_at_coords(tx, tr, safe_z, lambda: cfg.grab_z_mm)
        self.tray_action(tray_idx, "test_place")
        self.move_xr(view.x, view.r, safe_z)
        self.move_to_pose(view)

    def _ring_target(self, ring_id, stacked, *, ring_hit=None):
        if self.poses.hand_eye:
            if ring_hit is not None:
                # Only an in-place solution for this transfer can reach the
                # arm. Reject a preview, a planned endpoint or another slot.
                from .ring_assist import direct_bounds
                hit = ring_hit
                if (hit.get("reach") != "direct" or hit.get("step_mm") != 0.
                        or hit.get("ring_id") != ring_id or hit.get("stacked") is not stacked
                        or hit.get("z") != self.poses.work_z[Z_KEYS[2 if stacked else 1]]
                        or hit["x"] > direct_bounds(self.poses)[1]):
                    raise ValueError("环位解未经停稳复核或目标不符，禁止抓放")
            else:
                hit = ring_solution(self.poses, ring_id, stacked, self._rings.get(stacked))
            checked("x", hit["x"], self.poses.limits)
            checked("r", hit["r"], self.poses.limits)
            z = checked("z", hit["z"], self.poses.limits)
            return SlotPose(hit["x"], hit["r"], z, self.poses.auto_safe_z), z
        if ring_id not in self.poses.ring_slots:
            raise KeyError(f"unknown ring slot: {ring_id!r}")
        ring_pose = self.poses.ring_slots[ring_id]
        if self.poses.limits:
            z = checked_ring(ring_pose, self.poses.limits, stacked=stacked)
        else:
            # Legacy standalone arm hosts have no calibrated X/R envelope.
            z = checked("z", ring_height(ring_pose, stacked), self._tray_limits())
        return ring_pose, z

    def place_tray_to_ring(self, tray_idx: int, ring_id: int, *, stacked: bool = False, ring_hit=None) -> None:
        ring_pose, z = self._ring_target(ring_id, stacked, ring_hit=ring_hit)
        self.tray_action(slot_index(tray_idx), "test_pick")
        self._place_at_coords(
            ring_pose.x, ring_pose.r, ring_pose.safe_z,
            lambda: z,
        )

    def pick_ring_to_tray(self, ring_id: int, tray_idx: int, *, stacked=False, ring_hit=None) -> None:
        ring_pose, z = self._ring_target(ring_id, stacked, ring_hit=ring_hit)
        self._tray_slot_pose(slot_index(tray_idx))
        self._pick_at_coords(
            ring_pose.x, ring_pose.r, ring_pose.safe_z,
            lambda: z,
        )
        self.tray_action(tray_idx, "test_place")


class ArmWorkcellExecutor(_WorkcellMotion):
    """The original taught pick and dry run remain the default API."""

    def pick_below_uv_to_tray(self, u, v, tray_idx, *, dry_run=False,
                              pre_descent_check=None, return_to_view: bool = True):
        if type(return_to_view) is not bool:
            raise ValueError("return_to_view 必须为布尔值")
        if pre_descent_check is not None and not callable(pre_descent_check):
            raise TypeError("pre_descent_check 必须可调用")
        if dry_run or (pre_descent_check is None and return_to_view):
            return super().pick_below_uv_to_tray(u, v, tray_idx, dry_run=dry_run)

        # Keep the exact Layer 90 preflight for the extended pick as well.
        limits = self._tray_limits()
        tray_idx = slot_index(tray_idx)
        self.poses.tray_turntable.require(limits, (tray_idx,))
        solver = prepare_below(self.poses, dry_run=dry_run)
        cfg = solver.cfg
        view = self.poses.turntable_view
        checked_pose("turntable_view", asdict(view), limits)
        safe_z = checked("z", max(self._safe_height(), view.z, self.poses.auto_safe_z), limits)
        tx, tr, ok, reason = solver.solve(u, v)
        if not ok:
            raise RuntimeError(f"转盘下方解算超限或无效: {reason}")
        if cfg.grab_z_saved and cfg.grab_z_mm > safe_z:
            raise ValueError("抓料 Z 高于观测安全高度")
        self._check_stop()
        self.ensure_gripper_open()
        if isinstance(pre_descent_check, DescentCheck):
            pre_descent_check.before_move()
        self.move_xr(tx, tr, safe_z)
        self._check_stop()
        if pre_descent_check is not None:
            pre_descent_check(tx, tr)
        self._check_stop()
        self.move_z(cfg.grab_z_mm)
        self.gripper_close()
        self.move_z(safe_z)
        self.tray_action(tray_idx, "test_place")
        if return_to_view:
            self.move_xr(view.x, view.r, safe_z)
            self.move_to_pose(view)
