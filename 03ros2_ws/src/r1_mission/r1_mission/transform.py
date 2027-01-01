"""T_map_ops. OPS positions are already scaled in the V6 EKF."""

from dataclasses import dataclass
from math import cos, sin, radians, pi
from .spline import wrap


@dataclass(frozen=True)
class Transform:
    tx: float
    ty: float
    angle: float
    yaw_offset: float

    @classmethod
    def at_start(cls, pose, mount_deg):
        if not -8 <= mount_deg <= 8:
            raise ValueError("OPS 安装角越界")
        return cls(pose[0] * 0.001, pose[1] * 0.001, pose[2] + radians(mount_deg), -radians(mount_deg))

    def wire(self):
        return (self.tx, self.ty, self.angle, 1.0, 1.0, 1.0, self.yaw_offset, 0.0, 0.0)

    def apply(self, state):
        x = state["ekf_x_cmm"] * 0.01
        y = state["ekf_y_cmm"] * 0.01
        c, s = cos(self.angle), sin(self.angle)
        return (
            self.tx * 1000 + x * c - y * s,
            self.ty * 1000 + x * s + y * c,
            wrap(self.angle + self.yaw_offset + radians(state["ekf_yaw_mdeg"] * 0.001)),
        )

    def corrected(self, state, observed):
        before = self.apply(state)
        da = wrap(observed[2] - before[2])
        if abs(da) > pi / 15 or (observed[0] - before[0]) ** 2 + (observed[1] - before[1]) ** 2 > 150**2:
            raise ValueError("固定站外参修正越界")
        a = self.angle + da
        x, y = state["ekf_x_cmm"] * 1e-5, state["ekf_y_cmm"] * 1e-5
        return Transform(
            observed[0] * 0.001 - cos(a) * x + sin(a) * y,
            observed[1] * 0.001 - sin(a) * x - cos(a) * y,
            a,
            self.yaw_offset,
        )
