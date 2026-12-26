"""ID 2 rotary tray. A suggested encoder tick is never a taught slot."""
from dataclasses import asdict, dataclass, field
from contextvars import ContextVar

# Only the executor currently dispatching the single linked op=28 may
# present a rising-Z proof to the independent ROS/UI transport guards.
LIFT_DISPATCH = ContextVar("lift_dispatch", default=None)

from .workcell_config import FACTORY, arm_positions, checked, number


def integer(value, label, maximum):
    v = number(value, label)
    if not v.is_integer() or not 0 <= v <= maximum:
        raise ValueError(f"{label} 必须是 0 到 {maximum} 的整数")
    return int(v)


def slot_index(value):
    return integer(value, "槽号", 2)


def tick(value):
    return integer(value, "舵机刻度", 4095)


@dataclass
class TrayLoadPose:
    x: float = 20.
    r: float = -85.
    work_z: float = 0.
    safe_z: float = FACTORY["z"][1]
    saved: bool = False

    @property
    def z(self):   # legacy reader
        return self.safe_z


def checked_load(raw, limits):
    values = {}
    for key in ("x", "r", "work_z", "safe_z"):
        axis = key if key in ("x", "r") else "z"
        value = checked(axis, raw.get(key), limits)
        if axis != "r" and value < 0:
            raise ValueError(f"{key} 不允许为负")
        values[key] = round(value * 100) / 100
    minimum = max(limits["z"]["safe"], values["work_z"])
    if (values["safe_z"] < minimum or
            float(raw["safe_z"]) < max(limits["z"]["safe"], float(raw["work_z"]))):
        raise ValueError(f"安全 Z 必须同时达到旋转门槛和工作 Z（至少 {minimum:g} mm）")
    return TrayLoadPose(**values, saved=True)


@dataclass
class TrayTurntableConfig:
    enabled: bool = True
    servo_id: int = 2
    slot_positions: dict[int, int] = field(default_factory=lambda: {0: 682, 1: 2048, 2: 3413})
    speed: int = 1500
    settle_s: float = .55
    load_pose: TrayLoadPose = field(default_factory=TrayLoadPose)
    captured_mask: int = 0
    step_deg: float = 60.
    direction: int = 1
    base_tick: int | None = None
    calibration_mode: str = "independent"

    def document(self):
        data = asdict(self)
        data["slot_positions"] = {str(k): v for k, v in self.slot_positions.items()}
        return data

    def validate_bus(self):
        if self.enabled is not True or self.servo_id != 2:
            raise ValueError("车载旋转托盘须启用 ID=2")
        integer(self.speed, "托盘速度", 4095)
        integer(self.captured_mask, "槽位标定掩码", 7)
        if number(self.settle_s, "托盘等待时间") <= 0:
            raise ValueError("托盘等待时间应大于 0")

    def target(self, index):
        self.validate_bus()
        index = slot_index(index)
        if not self.captured_mask & (1 << index) or index not in self.slot_positions:
            raise ValueError(f"料盘 {index+1}（槽{index}）未标定")
        return tick(self.slot_positions[index])

    def require(self, limits, slots=range(3)):
        self.validate_bus()
        for index in slots:
            self.target(index)
        if self.load_pose.saved is not True:
            raise ValueError("请先示教或保存托盘统一装料位")
        return checked_load(asdict(self.load_pose), limits)

    def guard(self, arm, now, limits, *, require_stamp=True, linked=False):
        from .arm_executor import SAFE_Z_READBACK_TOL_MM, _settled_z_target
        self.validate_bus()
        proof = LIFT_DISPATCH.get() if linked else None
        if proof is not None:
            plan = proof._overlap
            if (not plan or not plan["started"] or not self.load_pose.saved
                    or self.load_pose.safe_z != plan["z"]
                    or plan["gate"] < limits["z"]["safe"]+5.
                    or plan["tray"] not in (self.target(i) for i in range(3)
                                              if self.captured_mask & (1 << i))):
                raise RuntimeError("旋转托盘抬升许可与标定不一致")
            checked("z", plan["z"], limits)
            proof._lift_guard(arm)
            proof._verify_xr(arm)
            return
        pos = arm_positions(arm, now, require_stamp=require_stamp)
        z = arm.get("0") or arm.get(0)
        target = number(z.get("target", pos["z"]), "Z 目标")
        floor = max(limits["z"]["safe"], checked("z", self.load_pose.safe_z, limits))
        # Z_SEEK and manual zero finish READY at target with ARRIVED cleared.
        # Require an exact match then. A normal completed move also reports ARRIVED.
        tolerance = 1.5 if z.get("arrived", True) else .02
        # Allow quantisation only for a completed MOVE_ABS to the saved floor.
        # Manual zero, home and position-only feedback cannot prove that move.
        at_floor = (linked and self.load_pose.saved and z.get("arrived") is True and
                    _settled_z_target(z, floor) and pos["z"] >= floor - SAFE_Z_READBACK_TOL_MM)
        top = limits["z"]["max_limit"]
        if pos["z"] > top + max(1.5, tolerance, SAFE_Z_READBACK_TOL_MM):
            raise RuntimeError(f"禁止转盘，实测 Z 超软上限 (live={pos['z']:.2f}mm, max={top:.2f}mm)")
        checked("z", target, limits)
        if z.get("home_active") or abs(pos["z"] - target) > tolerance:
            raise RuntimeError(f"禁止转盘，实测 Z 未停稳 (live={pos['z']:.2f}mm, target={target:.2f}mm)")
        if (pos["z"] < limits["z"]["safe"] or target < limits["z"]["safe"]
                or (pos["z"] < floor and not at_floor)):
            raise RuntimeError(f"禁止转盘，请先停稳并将实测 Z 抬至 {floor:g} mm 以上 "
                               f"(live={pos['z']:.2f}mm, safe={floor:.2f}mm, target={target:.2f}mm)")
        return pos


def parse_tray(raw, limits):
    """Read legacy z, but never promote guessed defaults to measured coordinates."""
    if not isinstance(raw, dict):
        raise ValueError("tray_turntable 格式错误")
    tt = TrayTurntableConfig()
    tt.enabled = raw.get("enabled", True) is True
    tt.servo_id = integer(raw.get("servo_id", 2), "托盘 ID", 253)
    tt.speed = integer(raw.get("speed", 1500), "托盘速度", 4095)
    tt.settle_s = number(raw.get("settle_s", .55), "托盘等待时间")
    tt.captured_mask = integer(raw.get("captured_mask", 0), "槽位标定掩码", 7)
    slots = raw.get("slot_positions") or {}
    for k in range(3):
        value = slots.get(str(k), slots.get(k))
        if value is None:
            tt.captured_mask &= ~(1 << k)
        else:
            tt.slot_positions[k] = tick(value)
    tt.step_deg = number(raw.get("step_deg", 60), "每格角度")
    tt.direction = raw.get("direction", 1)
    tt.base_tick = raw.get("base_tick")
    tt.calibration_mode = raw.get("calibration_mode", "independent")
    pose = dict(raw.get("load_pose") or {})
    if "safe_z" not in pose and "z" in pose:
        pose["safe_z"] = pose["z"]
    lp = tt.load_pose
    lp.safe_z = limits["z"]["max_limit"]
    for name in ("x", "r", "work_z", "safe_z"):
        row = limits[name if name in ("x", "r") else "z"]
        default = min(row["max_limit"], max(row["min_limit"], getattr(lp, name)))
        setattr(lp, name, number(pose.get(name, default), name))
    lp.saved = pose.get("saved") is True and all(k in pose for k in ("x", "r", "work_z", "safe_z"))
    return tt
