"""OPS tracking and braking checks for the centred in-field route."""

from bisect import bisect_right
from collections import deque
from itertools import pairwise
import math

from .drive_plan import Pose, SWEEP_MARGIN, distance, in_body, wrap


SLOW_CTE = 0.015
STOP_CTE = 0.025
ARC_SPEED = 0.18
ARC_YAW_RATE = 0.90
ARC_CLEARANCE = 0.020
BRAKE_DELAY = 0.25
ARC_CRUISE_SPEED = 0.10
ARC_FEEDFORWARD_YAW_LIMIT = 0.55
CENTER_STRAIGHT_SPEED = 0.40


def clip(value, limit):
    return max(-limit, min(limit, value))


def center_speed_scale(error):
    return max(0.0, min(1.0, (STOP_CTE - abs(error)) / (STOP_CTE - SLOW_CTE)))


class LaneEntry:
    """Require sustained, measured alignment with the outgoing lane."""

    def __init__(self):
        self.key = None
        self.since = None
        self.last = None
        self.released = False
        self.offset = self.drift = 0.0
        self.samples = deque()
        self.started = self.last_progress = None
        self.converging = False
        self.reason = ''

    def ready(self, key, ref, pose, velocity, stamp, predicted=None):
        if self.key != key:
            self.key, self.since, self.released = key, None, False
            self.started = self.last_progress = stamp
            self.samples.clear()
            self.converging = False
            self.reason = ''
        _, self.offset = in_body(ref.x - pose.x, ref.y - pose.y, ref.yaw)
        _, self.drift = in_body(*velocity[:2], ref.yaw - pose.yaw)
        if self.released:
            return True
        if self.last is not None and not 0 <= stamp - self.last <= .06 + 1e-9:
            self.since = None
            self.samples.clear()
        self.last = stamp
        if not self.samples or stamp > self.samples[-1][0]:
            self.samples.append((stamp, abs(self.offset)))
        while len(self.samples) > 1 and self.samples[1][0] <= stamp - .30:
            self.samples.popleft()
        # Compare the ends of the last 300 ms, smoothing position noise.
        if stamp - self.samples[0][0] >= .30 - 1e-9:
            early = [e for t, e in self.samples if t <= stamp - .20]
            late = [e for t, e in self.samples if t >= stamp - .10]
            self.converging = sum(early)/len(early) - sum(late)/len(late) >= .0005
            if self.converging:
                self.last_progress = stamp
        else:
            self.converging = False
        if abs(self.offset) < .005:
            self.last_progress = stamp
        # A car crossing the centre at speed isn't settled. Check the lateral
        # component in the lane frame, including drift from a heading error.
        aligned = (abs(self.offset) < .005 and abs(self.drift) < .015
                   and abs(wrap(ref.yaw - pose.yaw)) < math.radians(1)
                   and abs(velocity[2]) < .08)
        if predicted is not None:
            _, ahead = in_body(ref.x - predicted.x, ref.y - predicted.y, ref.yaw)
            aligned &= abs(ahead) < .005 and abs(wrap(ref.yaw - predicted.yaw)) < math.radians(1)
        if not aligned:
            self.since = None
        elif self.since is None:
            self.since = stamp
        elif stamp - self.since >= .10 - 1e-9:
            self.released = True
        return self.released

    def recovery_cap(self, advance, stamp):
        """Return a lane-frame travel cap. Never extend the checked straight."""
        if self.released:
            return math.inf
        if advance >= .220 or stamp - self.started >= 2.5:
            raise ValueError('lane recovery exceeded 220 mm or 2.5 s')
        if stamp - self.last_progress >= .50 - 1e-9:
            raise ValueError('lane recovery: no lateral convergence for 500 ms')
        if advance >= .120:
            self.reason = 'extended_recovery' if self.converging else 'hold_for_correction'
            return min(.09, approach_speed(.220 - advance)) if self.converging else 0.
        self.reason = 'aligning'
        return math.inf


def stopping_clearance(field, pose, *velocities, f429=False):
    """Sample the delay and braking sweep from each observed velocity."""
    minimum = field.clearance(pose)
    if minimum <= 0.:
        return minimum
    dt = 0.02
    for velocity in velocities:
        if not all(map(math.isfinite, velocity)):
            return -math.inf
        vx, vy, wz = velocity
        sample = pose
        # Each smoother axis brakes independently. Bound the stop with
        # deceleration rates below the configured command limits.
        decels = (1.60, .95, 5.0) if f429 else (0.65, 0.25, 1.75)
        braking = max(abs(v) / a for v, a in zip(velocity, decels))
        # Direct GROUP_STOP preempts the next velocity group. The independent
        # RK smoother delay only applies to velocity-mode control.
        delay = .15 if f429 else BRAKE_DELAY
        horizon = delay + braking
        area = field
        if f429 and hasattr(field,"braking_region"):
            if not any(velocity):
                continue
            travel = sum(abs(v)*(delay+.5*abs(v)/a+dt) for v,a in zip(velocity[:2],decels))
            area = field.braking_region(pose,travel,minimum)
        for i in range(math.ceil(horizon / dt)):
            step = min(dt, horizon - i * dt)
            t = max(0.0, (i * dt + step / 2.0) - delay)
            bx, by, bz = (math.copysign(max(0.0, abs(v) - a * t), v)
                          for v, a in zip((vx, vy, wz), decels))
            turn = bz * step
            heading = sample.yaw + turn / 2.0
            c, s = math.cos(heading), math.sin(heading)
            end = Pose(sample.x + (c * bx - s * by) * step,
                       sample.y + (s * bx + c * by) * step,
                       wrap(sample.yaw + turn))
            minimum = min(minimum, area.sweep_clearance(sample, end))
            if minimum < (0. if f429 else SWEEP_MARGIN):
                return minimum
            sample = end
    return minimum


def approach_speed(remaining, decel=0.45):
    """Limit speed so delay travel plus the braking distance fit the approach."""
    # Reserve extra lead for the velocity smoother to respond to the profile.
    lead = decel * (BRAKE_DELAY + 0.10)
    return math.sqrt(lead * lead + 2.0 * decel * max(0.0, remaining)) - lead


class OpsArcController:
    """Continuous straight–arc–straight tracking with a local OPS projection."""

    def __init__(self, track):
        self.poses = track.poses
        self.s = [0.0]
        self.curvature = []
        for a, b in pairwise(self.poses):
            ds = distance(a, b)
            if ds <= 1e-7:
                raise ValueError("OPS rounding produced duplicate track points")
            self.s.append(self.s[-1] + ds)
            self.curvature.append(wrap(b.yaw - a.yaw) / ds)
        self.spans = [(self.s[i], self.s[j], max(abs(k) for k in self.curvature[i:j]))
                      for i, j in track.arc_spans]
        if not self.spans:
            raise ValueError("OPS rounded track has no arc spans")
        self.progress = 0.0
        self.entry = LaneEntry()
        self.recovery_cap = math.inf

    def _index(self, s):
        return max(0, min(len(self.s) - 2, bisect_right(self.s, s) - 1))

    def sample(self, s):
        s = max(0.0, min(self.s[-1], s))
        i = self._index(s)
        a, b = self.poses[i:i + 2]
        f = (s - self.s[i]) / (self.s[i + 1] - self.s[i])
        return Pose(a.x + f * (b.x - a.x), a.y + f * (b.y - a.y),
                    wrap(a.yaw + f * wrap(b.yaw - a.yaw)))

    def project(self, pose):
        # A local search cannot jump across a corner to a nearby later leg.
        first = self._index(self.progress - 0.04)
        last = self._index(self.progress + 0.18)
        best = (math.inf, self.progress)
        for i in range(first, last + 1):
            a, b = self.poses[i:i + 2]
            dx, dy = b.x - a.x, b.y - a.y
            f = max(0.0, min(1.0, ((pose.x - a.x) * dx + (pose.y - a.y) * dy) / (dx * dx + dy * dy)))
            best = min(best, (math.hypot(pose.x - a.x - f * dx, pose.y - a.y - f * dy),
                              self.s[i] + f * (self.s[i + 1] - self.s[i])))
        self.progress = best[1]
        return self.sample(self.progress)

    def command(self, pose, velocity, stamp):
        if not all(map(math.isfinite, (*pose, *velocity, stamp))):
            raise ValueError("non-finite OPS arc input")
        near = self.project(pose)
        _, left = in_body(near.x - pose.x, near.y - pose.y, near.yaw)
        end = self.poses[-1]
        remaining, end_left = in_body(end.x - pose.x, end.y - pose.y, end.yaw)
        tail = self.s[-1] - self.progress < 0.09
        look = min(0.035, 0.14 * max(0.04, velocity[0]))
        future = self.sample(self.progress + look)
        curvature = wrap(future.yaw - near.yaw) / look
        error = wrap(near.yaw - pose.yaw)
        upcoming = [(a, b, k) for a, b, k in self.spans if self.progress <= b + 0.035]
        near_arc = any(a - 0.08 <= self.progress <= b + 0.035 for a, b, _ in self.spans)
        speed = min(0.35, approach_speed(self.s[-1] - self.progress))
        for entry, exit_, k in upcoming:
            cap = min(ARC_CRUISE_SPEED, ARC_FEEDFORWARD_YAW_LIMIT / k)
            if self.progress < entry:
                available = max(0.0, entry - self.progress - BRAKE_DELAY * max(0.0, velocity[0]))
                speed = min(speed, math.sqrt(cap * cap + 0.90 * available))
            elif self.progress <= exit_ + 0.035:
                speed = min(speed, cap)
        # Stay at arc speed until the measured car has joined the tangent.
        # A distance-only release can accelerate while yaw and slip remain.
        last_exit = max((b for _, b, _ in self.spans if b <= self.progress), default=0.)
        self.recovery_cap = math.inf
        if not any(a <= self.progress < b for a, b, _ in self.spans):
            if not self.entry.ready(last_exit, near, pose, velocity, stamp):
                near_arc = True
                speed = min(speed, ARC_CRUISE_SPEED if last_exit else .06)
                self.recovery_cap = self.entry.recovery_cap(self.progress - last_exit, stamp)
        if tail:
            speed = clip(2.8 * (remaining - 0.15 * velocity[0]), min(0.10, approach_speed(abs(remaining))))
            left = end_left
        speed = clip(speed, self.recovery_cap)
        speed *= center_speed_scale(left) * max(0.25, math.cos(min(math.pi / 2, 2.0 * abs(error))))
        _, drift = in_body(*velocity[:2], near.yaw - pose.yaw)
        side = clip(2.2 * left - .12 * drift, 0.035)
        if tail and distance(pose, end) <= 0.003:
            speed = side = 0.0
        c, s = math.cos(near.yaw), math.sin(near.yaw)
        vx, vy = in_body(c * speed - s * side, s * speed + c * side, pose.yaw)
        if near_arc:
            scale = max(1.0, math.hypot(vx, vy) / ARC_SPEED)
            vx, vy = vx / scale, vy / scale
        if self.recovery_cap < math.inf:
            vx = clip(vx, math.sqrt(max(0., self.recovery_cap**2 - vy**2)))
        angular = clip(curvature * speed + 2.5 * error, ARC_YAW_RATE)
        if tail and abs(error) < math.radians(0.45) and abs(velocity[2]) < 0.045:
            angular = 0.0
        return (vx, vy, angular), left, near_arc
