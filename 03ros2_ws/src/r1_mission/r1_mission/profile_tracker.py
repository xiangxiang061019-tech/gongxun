"""Windows experiment: forward speed shaped by curvature and braking distance."""

from bisect import bisect_right
from itertools import pairwise
import math

from .drive_plan import Pose, in_body, wrap


def clip(value, bound):
    return max(-bound, min(bound, value))


class TrackProfile:
    def __init__(
        self, poses, *, vx_max=0.35, wz_curve=0.65, min_speed=0.08,
        transition_speed=0.11, steering_lead_s=0.08,
        heading_lead_fraction=0.10, departure=None
    ):
        self.poses = poses
        self.min_speed = min_speed
        self.steering_lead_s = steering_lead_s
        self.heading_lead_fraction = heading_lead_fraction
        self.s = [0.0]
        self.curvature = []
        self.progress = 0.0
        cap = [vx_max] * len(poses)
        shift_end, turn_end = departure if departure is not None else (0, 0)
        for i, (a, b) in enumerate(pairwise(poses)):
            length = math.hypot(b.x - a.x, b.y - a.y)
            self.s.append(self.s[-1] + length)
            rate = wrap(b.yaw - a.yaw) / length
            self.curvature.append(rate)
            if abs(rate) > 1e-4:
                cap[i] = min(cap[i], wz_curve / abs(rate))
                cap[i + 1] = min(cap[i + 1], wz_curve / abs(rate))
            elif i < shift_end:
                _, side = in_body(b.x - a.x, b.y - a.y, a.yaw)
                limit = min(0.10, 0.035 * length / max(abs(side), 1e-9))
                cap[i] = min(cap[i], limit)
                cap[i + 1] = min(cap[i + 1], limit)
        self.shift_length = self.s[shift_end]
        if departure is not None:
            for i in range(shift_end, turn_end + 1):
                cap[i] = min(cap[i], 0.075)
            for i in range(turn_end + 1, len(poses)):
                if self.s[i] - self.s[turn_end] >= 0.10:
                    break
                cap[i] = min(cap[i], 0.12)
        for i, (a, b) in enumerate(pairwise(self.curvature), 1):
            if abs(a - b) > 1.0:
                cap[i] = min(cap[i], transition_speed)
        self.speed_squared = [v * v for v in cap]
        self.speed_squared[0] = self.speed_squared[-1] = 0.0
        for i in range(1, len(self.s)):
            advance = 2 * 0.50 * (self.s[i] - self.s[i - 1])
            self.speed_squared[i] = min(self.speed_squared[i], self.speed_squared[i - 1] + advance)
        for i in range(len(self.s) - 2, -1, -1):
            stop = 2 * 0.45 * (self.s[i + 1] - self.s[i])
            self.speed_squared[i] = min(self.speed_squared[i], self.speed_squared[i + 1] + stop)

    @property
    def length(self):
        return self.s[-1]

    def _index(self, along):
        return max(0, min(len(self.s) - 2, bisect_right(self.s, along) - 1))

    def sample(self, along):
        along = max(0.0, min(along, self.length))
        i = self._index(along)
        a, b = self.poses[i:i + 2]
        t = (along - self.s[i]) / (self.s[i + 1] - self.s[i])
        point = Pose(a.x + (b.x - a.x) * t,
                     a.y + (b.y - a.y) * t,
                     a.yaw + wrap(b.yaw - a.yaw) * t)
        speed = math.sqrt((1 - t) * self.speed_squared[i] + t * self.speed_squared[i + 1])
        return point, speed

    def project(self, pose):
        first, last = self._index(self.progress - 0.08), self._index(self.progress + 0.35)
        best = (math.inf, self.progress)
        for i in range(first, last + 1):
            a, b = self.poses[i:i + 2]
            dx, dy = b.x - a.x, b.y - a.y
            length = self.s[i + 1] - self.s[i]
            t = max(0.0, min(1.0, ((pose.x - a.x) * dx + (pose.y - a.y) * dy) / (length * length)))
            error = math.hypot(a.x + dx * t - pose.x, a.y + dy * t - pose.y)
            best = min(best, (error, self.s[i] + t * length))
        self.progress = max(self.progress - 0.010, best[1])
        return best[0]

    def command(self, pose, vx_measured):
        # The generated track was checked against the footprint when planned.
        # Do not abort a valid run because OPS noise temporarily increases the
        # projected cross-track error. OPS velocity is also too noisy to feed
        # directly into steering: a single turn transient can multiply a 4.5/m
        # curvature into angular saturation and make the mecanum wheels cross
        # zero repeatedly. Use the geometry-derived speed profile instead.
        del vx_measured
        self.project(pose)
        if self.length - self.progress <= 0.012:
            return None
        near, _ = self.sample(self.progress)
        _, reference_speed = self.sample(self.progress)
        lead = 0.010 + 0.105 * reference_speed
        _, speed = self.sample(self.progress + lead)
        if self.progress < self.shift_length:
            a, _ = self.sample(self.progress - 0.006)
            b, _ = self.sample(min(self.shift_length, self.progress + 0.006))
            dx, dy = b.x - a.x, b.y - a.y
            length = math.hypot(dx, dy)
            forward, side = in_body(dx / length, dy / length, pose.yaw)
            _, error_left = in_body(near.x - pose.x, near.y - pose.y, pose.yaw)
            return (max(0.0, forward * speed),
                    clip(side * speed + 1.8 * error_left, 0.030),
                    clip(5.0 * wrap(near.yaw - pose.yaw), 0.45))
        center = self.progress + self.steering_lead_s * reference_speed
        steering, _ = self.sample(center)
        _, left = in_body(near.x - pose.x, near.y - pose.y, near.yaw)
        yaw_lead = self.heading_lead_fraction * wrap(steering.yaw - near.yaw)
        desired = near.yaw + yaw_lead + clip(math.atan2(2.8 * left, max(0.10, speed)), 0.22)
        err = wrap(desired - pose.yaw)
        before, _ = self.sample(center - 0.027)
        after, _ = self.sample(center + 0.027)
        curvature = wrap(after.yaw - before.yaw) / 0.054
        # Slow down whenever cross-track error grows so lateral + heading
        # correction can pull the chassis back to the centreline before the
        # outer corner approaches a yellow zone.
        cte_scale = max(0.35, 1.0 - max(0.0, abs(left) - 0.010) / 0.030)
        vx = max(0.035, speed) * max(0.35, math.cos(err) ** 2) * cte_scale
        if abs(err) <= math.radians(20.0) and abs(left) <= 0.015:
            vx = max(vx, self.min_speed)
        vy = clip(2.4 * left, 0.045)
        heading_correction = clip(3.2 * err, 0.55)
        wz = clip(curvature * vx + heading_correction, 1.20)
        return vx, vy, wz
