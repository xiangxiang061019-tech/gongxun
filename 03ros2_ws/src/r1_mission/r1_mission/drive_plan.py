"""Shared footprint checks, measured lateral travel and short pose control."""

import math
from dataclasses import dataclass
from typing import NamedTuple

from .ops_settings import mount_deg


TRACK_VY = 0.10
LATERAL_LIMIT = 0.12
DOCK_LATERAL_LIMIT = 0.14
SWEEP_MARGIN = 0.004


class Pose(NamedTuple):
    x: float
    y: float
    yaw: float


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def distance(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)


def in_body(dx, dy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def shell_yaw(field, ops_yaw):
    """Pose, twists and camera registrations stay in the OPS frame."""
    alpha = getattr(field, "ops_mount_yaw_deg", 0.)
    return wrap(ops_yaw - math.radians(alpha)) if alpha else ops_yaw


def projected_extents(field, ops_yaw):
    angle = shell_yaw(field, ops_yaw)
    c, s = abs(math.cos(angle)), abs(math.sin(angle))
    return (field.half_x*c + field.half_y*s, field.half_x*s + field.half_y*c)


class Field:
    def __init__(self, data, width, height, resolution, origin, half_extents, *, ops_mount_yaw_deg=0.):
        if (
            len(data) != width * height or min(width, height) <= 0
            or not 0 < resolution <= 0.05 or abs(origin.yaw) > 1e-6
        ):
            raise ValueError("invalid axis-aligned costmap")
        self.half_x, self.half_y = half_extents
        self.ops_mount_yaw_deg = mount_deg(ops_mount_yaw_deg)
        self.radius = math.hypot(*half_extents)
        self.resolution = resolution
        self.x0, self.y0 = origin[:2]
        self.x1 = self.x0 + width * resolution
        self.y1 = self.y0 + height * resolution
        self.boxes = []
        # Merge runs of lethal/unknown cells. Inflation is a planning cost,
        # not a physical obstacle for the oriented footprint test.
        active = {}
        for row in range(height + 1):
            runs = set()
            left = None
            if row < height:
                for col in range(width + 1):
                    blocked = col < width and data[row * width + col] >= 254
                    if blocked and left is None:
                        left = col
                    if not blocked and left is not None:
                        runs.add((left, col))
                        left = None
            for lo, hi in active.keys() - runs:
                first = active.pop((lo, hi))
                self.boxes.append((
                    self.x0 + (lo + hi) * resolution / 2,
                    self.y0 + (first + row) * resolution / 2,
                    (hi - lo) * resolution / 2,
                    (row - first) * resolution / 2,
                ))
            for run in runs:
                active.setdefault(run, row)

    def braking_region(self, pose, travel, initial):
        """Filter only boxes provably farther than the starting clearance.

        For any yaw the entire footprint fits in the circumscribed circle.
        A centre path of length <= travel cannot reach an excluded box.
        """
        reach = self.radius + travel + max(0.,initial) + 1e-8
        region = object.__new__(Field)
        region.__dict__.update(self.__dict__)
        region.boxes = tuple(box for box in self.boxes
                             if abs(pose.x-box[0]) <= reach+box[2]
                             and abs(pose.y-box[1]) <= reach+box[3])
        return region

    def clearance(self, pose):
        x, y, yaw = pose
        yaw = shell_yaw(self, yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        ac, asc = abs(c), abs(s)
        hx, hy = self.half_x, self.half_y
        ex, ey = ac * hx + asc * hy, asc * hx + ac * hy
        best = min(x - self.x0 - ex, self.x1 - x - ex,
                   y - self.y0 - ey, self.y1 - y - ey)
        for bx, by, rx, ry in self.boxes:
            dx, dy = x - bx, y - by
            a, b = abs(dx) - ex - rx, abs(dy) - ey - ry
            if a >= best or b >= best:
                continue
            # The gap between enclosing axis-aligned boxes is a lower
            # bound on Euclidean clearance, exact for orthogonal corners.
            # Retain the two oriented axes when the enclosures overlap.
            best = min(best, max(
                math.hypot(max(0.,a),max(0.,b)), a, b,
                abs(c * dx + s * dy) - hx - ac * rx - asc * ry,
                abs(-s * dx + c * dy) - hy - asc * rx - ac * ry,
            ))
        return best

    def sweep_clearance(self, a, b, stop_below=-math.inf):
        turn = wrap(b.yaw - a.yaw)
        n = max(1, math.ceil((distance(a, b) + self.radius * abs(turn)) / 0.005))
        minimum = math.inf
        for i in range(n + 1):
            t = i / n
            pose = Pose(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.yaw + t * turn)
            minimum = min(minimum, self.clearance(pose))
            if minimum < stop_below:
                break
        return minimum

    def permits(self, a, b, margin=SWEEP_MARGIN):
        return self.sweep_clearance(a, b, stop_below=margin) >= margin


@dataclass
class LateralTravel:
    """Integrate measured displacement in the robot frame, not commanded vy."""

    previous: Pose | None = None
    continuous: float = 0.0
    longest: float = 0.0
    forward: float = 0.0

    def update(self, pose, dt):
        previous, self.previous = self.previous, pose
        if previous is None or not 0 < dt <= 0.25:
            return
        yaw = previous.yaw + 0.5 * wrap(pose.yaw - previous.yaw)
        dx, dy = in_body(pose.x - previous.x, pose.y - previous.y, yaw)
        if abs(dy) > 0.006 * dt:
            self.continuous += abs(dy)
            self.longest = max(self.longest, self.continuous)
            self.forward = 0.0
        elif abs(dx) > 0.02 * dt:
            self.forward += abs(dx)
            if self.forward >= 0.08:
                self.continuous = 0.0

    def should_brake(self, measured_vy):
        # Leave room for one command period, serial delivery and lateral coast.
        return self.continuous >= LATERAL_LIMIT - 0.003 - 0.15 * abs(measured_vy)


class GoalYawController:
    """Small PID used only for the stopped-pose yaw alignment."""

    def __init__(self, *, kp=2.4, kp_large=3.6, ki=0.12, kd=0.0, max_wz=1.05, brake_accel=1.25, lead_s=0.11):
        self.kp, self.kp_large, self.ki, self.kd = kp, kp_large, ki, kd
        self.max_wz = max_wz
        self.brake_accel = brake_accel
        self.lead_s = lead_s
        self.target = 0.0
        self.integral = 0.0
        self.last_stamp = None
        self._turn_sign = 0.0

    def reset(self, target):
        self.target = wrap(target)
        self.integral = 0.0
        self.last_stamp = None
        self._turn_sign = 0.0

    def command(self, yaw, measured_rate, stamp):
        error = wrap(self.target - yaw)
        if abs(error) >= math.radians(150.0):
            if self._turn_sign == 0.0:
                self._turn_sign = 1.0 if error >= 0.0 else -1.0
            error = self._turn_sign * abs(error)
        elif abs(error) <= math.radians(120.0):
            self._turn_sign = 0.0
        dt = 0.0 if self.last_stamp is None else min(0.08, max(0.0, stamp - self.last_stamp))
        self.last_stamp = stamp
        if abs(error) <= math.radians(0.45) and abs(measured_rate) <= math.radians(3.5):
            self.integral = 0.0
            return 0.0
        blend = min(1.0, max(0.0, (abs(error) - math.radians(6.0)) / math.radians(14.0)))
        lead = self.lead_s * blend
        predicted_error = wrap(self.target - (yaw + measured_rate * lead))
        if self._turn_sign != 0.0:
            predicted_error = self._turn_sign * abs(predicted_error)
        if dt > 0.0 and abs(error) <= math.radians(2.5):
            self.integral = max(-math.radians(1.5), min(
                math.radians(1.5), self.integral + error * dt
            ))
        else:
            self.integral *= 0.90
        kp = self.kp + (self.kp_large - self.kp) * blend
        raw = kp * predicted_error + self.ki * self.integral - self.kd * measured_rate
        brake_cap = min(self.max_wz, math.sqrt(2.0 * self.brake_accel * abs(predicted_error)) + 0.03)
        command = max(-brake_cap, min(brake_cap, raw))
        if abs(error) > math.radians(0.45) and abs(command) < 0.022:
            command = math.copysign(0.022, error)
        return 0.0 if abs(command) < 0.006 else command


def pose_velocity(current, target, *, max_vx=0.30, yaw_command=None):
    dx, dy = in_body(target.x - current.x, target.y - current.y, current.yaw)
    angle = wrap(target.yaw - current.yaw)
    if math.hypot(dx, dy) <= 0.0035:
        vx = vy = 0.0
    else:
        vx, vy = 3.2 * dx, 2.6 * dy
        max_vx = min(max_vx, math.sqrt(1.10 * abs(dx)) + 0.010)
        scale = max(1.0, abs(vx) / max_vx, abs(vy) / TRACK_VY)
        vx, vy = vx / scale, vy / scale
        if math.hypot(vx, vy) < 0.018:
            scale = 0.018 / math.hypot(vx, vy)
            vx, vy = vx * scale, vy * scale
    wz = yaw_command
    if wz is None:
        wz = 0.0 if abs(angle) <= math.radians(0.45) else math.copysign(
            min(1.30, max(0.022, 2.0 * abs(angle))), angle
        )
    return vx, vy, wz
