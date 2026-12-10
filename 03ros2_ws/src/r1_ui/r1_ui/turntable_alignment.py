"""Observation gates and measured image-to-command mapping at the taught view pose."""
import math


def alignment_velocity(eu, ev, gain, limit):
    # Inverse of the local response measured on 2026-12-07:
    # du ~= 5.3 dx + 0.64 dy; dv ~= 0.9 dx - 5.1 dy (px / commanded mm).
    # This map is for coarse alignment at X25/R70/Z150, not descent tracking.
    vx = gain * (-0.185 * eu - 0.023 * ev)
    vy = gain * (-0.033 * eu + 0.185 * ev)
    scale = min(1.0, limit / max(math.hypot(vx, vy), 1e-9))
    return vx * scale, vy * scale


class CircleGate:
    """Only new, consistent frames qualify; rejected frames never move the anchor."""
    def __init__(self):
        self.last_stamp = float('-inf')
        self.anchor = None
        self.count = 0
        self.reason = 'waiting_for_circle'

    def update(self, circle, stamp, now, started):
        self.reason = 'duplicate_circle'
        if stamp is None or stamp <= self.last_stamp:
            return False
        self.last_stamp = stamp
        if stamp < started or not 0 <= now - stamp <= 0.25:
            self.reason = 'stale_circle'
            self.count = 0
            return False
        self.reason = 'unreliable_circle'
        values = [circle.get(k) for k in ('center_x_px', 'center_y_px', 'radius_px')]
        if (not circle.get('detected') or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)
                or values[2] < 20 or float(circle.get('confidence', 0)) < 0.70
                or float(circle.get('visible_arc_deg', 0)) < 90
                or not math.isfinite(float(circle.get('fit_rms_px', math.inf)))
                or float(circle.get('fit_rms_px', math.inf)) > 3.0):
            self.count = 0
            return False
        u, v, radius = values
        if self.anchor is not None:
            au, av, ar = self.anchor
            if math.hypot(u - au, v - av) > 35 or abs(radius - ar) > max(15, ar * 0.04):
                self.reason = 'circle_jump_rejected'
                self.count = 0
                return False
        # Unstable frames can support continuity, but cannot command motion or completion.
        self.anchor = (u, v, radius)
        if not circle.get('stable'):
            self.count = 0
            self.reason = 'waiting_for_stable_circle'
            return False
        self.count += 1
        self.reason = 'confirming_circle' if self.count < 3 else 'accepted'
        return self.count >= 3


class StopGate:
    """Require fresh odometry with low measured translation and yaw for 0.3 seconds."""
    def __init__(self):
        self.previous = None
        self.since = None

    def update(self, pose, now):
        if pose is None:
            self.previous = None
            self.since = None
            return False
        prior = self.previous
        self.previous = (pose, now)
        if prior is None:
            return False
        old, stamp = prior
        dt = now - stamp
        speed = math.hypot(pose[0]-old[0], pose[1]-old[1]) / max(dt, 1e-6)
        yaw_rate = abs((pose[2]-old[2]+180) % 360-180) / max(dt, 1e-6)
        if not 0 < dt <= 0.15 or speed > 3.0 or yaw_rate > 1.0:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= 0.3
