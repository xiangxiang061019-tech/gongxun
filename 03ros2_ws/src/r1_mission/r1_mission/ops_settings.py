"""Shared OPS settings and standstill checks. No device or ROS dependency."""
from dataclasses import asdict, dataclass
import math
import os
from pathlib import Path
import struct

from .workcell_config import read_doc, update_file, wheels_still


def settings_path():
    root = Path(os.environ.get("R1_CONFIG_HOME") or Path.home() / ".config")
    return root / "r1_mission" / "ops_calibration.json"


def bounded(v, lo, hi, name):
    # Check before rounding. JSON booleans are not calibration values.
    if type(v) not in (float, int) or not lo <= v <= hi:
        raise ValueError(f"{name} 必须是 {lo:g} 到 {hi:g} 的有限数值")
    return float(v)


def mount_deg(v):
    return bounded(v, -8., 8., "OPS 安装偏角")


@dataclass(frozen=True)
class OpsCalibration:
    ops_pos_scale: float = 1.
    ops_mount_yaw_deg: float = 0.

    def __post_init__(self):
        scale = bounded(self.ops_pos_scale, .85, 1.15, "OPS 距离倍率")
        object.__setattr__(self, "ops_pos_scale", round(scale, 4))
        object.__setattr__(self, "ops_mount_yaw_deg", mount_deg(self.ops_mount_yaw_deg))

    @property
    def wire_scale(self):
        # MotorDebug.srv float32, followed by r1_base's round(x * 1000).
        value, = struct.unpack("<f", struct.pack("<f", self.ops_pos_scale))
        return round(value * 1000.) / 1000.

    def request(self, request_type):
        req = request_type()
        req.action = "position_scale"
        req.position_scale = self.ops_pos_scale
        return req

    def as_dict(self):
        return asdict(self)

    def snapshot(self):
        return dict(self.as_dict(), wire_scale=self.wire_scale, hardware_readback=False)


def load_ops_calibration():
    path = settings_path()
    if not path.exists():
        return OpsCalibration()
    data = read_doc(path)
    if not {"ops_pos_scale", "ops_mount_yaw_deg"} <= data.keys():
        raise ValueError("ops_calibration.json 缺少距离倍率或安装偏角")
    return OpsCalibration(data["ops_pos_scale"], data["ops_mount_yaw_deg"])


def save_ops_calibration(ops_pos_scale, ops_mount_yaw_deg, *, before_replace=None):
    cfg = OpsCalibration(ops_pos_scale, ops_mount_yaw_deg)
    # Same-directory mkstemp, fsync and os.replace, shared with the arm config.
    update_file(settings_path(), cfg.as_dict(), before_replace=before_replace)
    return cfg


def stationary_velocity(speed):
    try:
        vx, vy, wz = speed
        return math.hypot(vx, vy) <= .009 and abs(wz) <= .045
    except (TypeError, ValueError, OverflowError):
        return False


def stop_problem(diag, age, *, recovery=False):
    """Require a fresh hardware stop and zero demand, including between segments."""
    try:
        if (diag["serial_connected"] != "True" or not 0. <= age <= .60
                or not 0. <= float(diag["status_age_s"]) < .25
                or not 0 <= int(diag["lower_uptime_ms"]) <= 0xffffffff):
            return "下位机未连接或状态过期"
        flags = int(str(diag["flags"]), 0)
        if diag["emergency_stop"] != "False" or flags & 4 or not 0 <= flags <= 0xffff:
            return "急停或状态未知"
        if flags & 0x42:
            return "底盘正在运动或导航段未结束"
        if not flags & 8:
            return "F429 尚未确认安全停稳"
        if ("wheel_rpm" not in diag or int(str(diag["actual_valid_mask"]), 0) != 15
                or not wheels_still(diag, 10)):
            return "底盘轮速未停稳或反馈不全"
        safety = int(str(diag["safety_flags"]), 0)
        # Base stop mask, startup failure and wheel-feedback loss. Motor
        # fault is handled separately so op 15 can clear that protection.
        if not 0 <= safety <= 0xff or safety & 0xf1:
            return "下位机安全标志禁止操作"
        if not recovery and (diag["motor_ready"] != "True" or safety & 4):
            return "底盘保护或电机未就绪"
    except (KeyError, TypeError, ValueError, OverflowError):
        return "底盘停稳诊断不完整"
    return ""
