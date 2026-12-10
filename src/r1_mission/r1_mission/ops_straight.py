"""Single-owner OPS feedback: stop, turn in place, stop, translate."""

from dataclasses import dataclass
from itertools import pairwise
import math

from .drive_plan import GoalYawController, Pose, SWEEP_MARGIN, distance, in_body, wrap

FORWARD_LIMIT_MPS = 0.42
REVERSE_LIMIT_MPS = 0.26
CONNECTOR_LIMIT_MPS = 0.20
LATERAL_LIMIT_MPS = 0.075
TURN_LIMIT_RADPS = 0.90


@dataclass(frozen=True)
class Step:
    start: Pose
    target: Pose

    @property
    def rotating(self):
        return distance(self.start, self.target) < 1e-6


def checked_steps(field, poses):
    steps = []
    for a, b in pairwise(poses):
        move = distance(a, b) >= 1e-6
        turn = abs(wrap(b.yaw - a.yaw)) >= 1e-6
        if move and turn:
            raise ValueError('OPS plan mixes translation and rotation')
        if not (move or turn):
            continue
        if not field.permits(a, b):
            raise ValueError('OPS plan does not leave enough chassis clearance')
        steps.append(Step(a, b))
    return tuple(steps)


def connector_poses(start, target):
    # Station approaches keep the docking heading; a pivot against a field edge
    # may not fit. Translate at a fixed yaw, then rotate at the endpoint.
    return start, Pose(target.x, target.y, start.yaw), target


def _bounded(value, limit):
    return min(limit, max(-limit, value))


class StepControl:
    def __init__(self, step, pose, xy_tol, yaw_tol):
        self.step = step
        self.anchor = pose
        self.xy_tol = xy_tol
        self.yaw_tol = yaw_tol
        self.yaw = GoalYawController(max_wz=TURN_LIMIT_RADPS, brake_accel=1.0)
        self.yaw.reset(step.target.yaw)
        self.line_yaw = math.atan2(step.target.y-step.start.y, step.target.x-step.start.x)

    def ready(self, pose):
        heading_ok = abs(wrap(self.step.target.yaw - pose.yaw)) <= self.yaw_tol
        return heading_ok and (self.step.rotating or distance(pose, self.step.target) <= self.xy_tol)

    def path_from(self, pose):
        goal = self.step.target
        return (Pose(pose.x, pose.y, goal.yaw) if self.step.rotating
                else Pose(goal.x, goal.y, pose.yaw))

    def tick(self, pose, velocity, stamp):
        step, goal = self.step, self.step.target
        if step.rotating:
            if distance(pose, self.anchor) > .010 or distance(pose, goal) > max(self.xy_tol, .010):
                raise ValueError('OPS: chassis translated during an in-place pivot')
            if self.ready(pose):
                return 0., 0., 0.
            return 0., 0., self.yaw.command(pose.yaw, velocity[2], stamp)

        if abs(wrap(goal.yaw - pose.yaw)) > self.yaw_tol or abs(velocity[2]) > .12:
            raise ValueError('OPS: heading drift during a straight segment')
        along, cross = in_body(goal.x - pose.x, goal.y - pose.y, self.line_yaw)
        if abs(cross) > .018 or along < -.025:
            raise ValueError('OPS: straight segment exceeded deviation limit')
        if self.ready(pose):
            return 0., 0., 0.
        # Position and measured velocity are in OPS-derived frames. Lower
        # speed near the endpoint; cross-track correction uses translation only.
        # Use the faster envelope only on long, forward corridor segments.
        forward = math.cos(self.line_yaw - goal.yaw) > 0.99
        reverse = math.cos(self.line_yaw - goal.yaw) < -0.99
        limit = FORWARD_LIMIT_MPS if forward else REVERSE_LIMIT_MPS if reverse else CONNECTOR_LIMIT_MPS
        vx_line = _bounded(3.2 * along, min(limit, math.sqrt(.80 * abs(along))))
        vy_line = _bounded(2.3 * cross, .040)
        h = wrap(self.line_yaw - pose.yaw)
        c, s = math.cos(h), math.sin(h)
        vx, vy = c * vx_line - s * vy_line, s * vx_line + c * vy_line
        speed = math.hypot(vx, vy)
        if 0. < speed < .014:
            vx, vy = vx * .014 / speed, vy * .014 / speed
        scale = max(1., vx / FORWARD_LIMIT_MPS, -vx / REVERSE_LIMIT_MPS, abs(vy) / LATERAL_LIMIT_MPS)
        return vx/scale, vy/scale, 0.


def stopping_sweep_ok(field, pose, actual, command):
    """Check measured and intended near-term sweeps, including zero command braking."""
    if field.clearance(pose) < SWEEP_MARGIN:
        return False
    for vx, vy, wz in (actual, command):
        if not all(math.isfinite(v) for v in (vx, vy, wz)):
            return False
        if abs(vx) > .55 or abs(vy) > .25 or abs(wz) > 1.6:
            return False
        if max(abs(vx), abs(vy), abs(wz)) < 1e-5:
            continue
        # Account for command/actuator lag, then conservative deceleration.
        x = vx * (.08 + abs(vx)/1.0)
        y = vy * (.08 + abs(vy)/.50)
        a = wz * (.08 + abs(wz)/2.0)
        h = pose.yaw + .5 * a
        stop = Pose(pose.x + x*math.cos(h) - y*math.sin(h),
                    pose.y + x*math.sin(h) + y*math.cos(h), pose.yaw + a)
        if not field.permits(pose, stop):
            return False
    return True


def safe_step_command(field, pose, velocity, command):
    """Reject unsafe measured motion; only reduce a prospective command."""
    zero = (0.0, 0.0, 0.0)
    if not stopping_sweep_ok(field, pose, velocity, zero):
        raise ValueError("OPS: insufficient clearance for the measured braking sweep")
    for _ in range(5):
        if stopping_sweep_ok(field, pose, zero, command):
            return command
        command = tuple(0.5 * value for value in command)
    raise ValueError("OPS: insufficient clearance for the commanded braking sweep")
