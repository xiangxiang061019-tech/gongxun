"""Short fixed-heading transfers between a station and its rotation gate."""
from dataclasses import dataclass
import math

from .drive_plan import distance, in_body, wrap
from .ops_arc import STOP_CTE, clip
from .wheel_model import UPDATE_S, allocate, rpm


def settle_axis(error, pending_error, gain, deadband, tolerance, limit):
    """Brake to zero before reversing a correction already in flight."""
    if error * pending_error <= 0. or abs(pending_error) <= tolerance:
        return 0.
    demand = gain * abs(pending_error)
    if abs(error) > tolerance:
        demand = max(deadband, demand)
    return math.copysign(min(limit, demand), pending_error)


@dataclass
class StationSlide:
    index: int
    started: bool
    since: float | None = None
    last_stamp: float | None = None
    progress: float = 0.
    cross: float = 0.

    def _stable(self, ready, stamp, duration):
        if not ready:
            self.since = None
            return False
        if self.since is None:
            self.since = stamp
        return stamp - self.since >= duration

    def command(self, part, reading, predicted, smooth):
        pose, speed, stamp = reading.pose, reading.velocity, reading.stamp
        if self.last_stamp is not None and not 0. <= stamp - self.last_stamp <= .06:
            self.since = None
        self.last_stamp = stamp
        b = part.points[-1]
        self.progress = progress = part.project(pose, 0.)
        heading = wrap(b.yaw - pose.yaw)
        cross, remaining = in_body(b.x-pose.x, b.y-pose.y, b.yaw)
        self.cross = cross
        px, py = in_body(b.x-predicted.x, b.y-predicted.y, b.yaw)
        pw = wrap(b.yaw-predicted.yaw)
        if distance(pose, part.point_at(progress)) >= STOP_CTE or abs(heading) > .28:
            raise ValueError(f'slide: lost path, cross {1000*cross:.1f} mm, yaw {math.degrees(heading):.1f} deg')

        # A turn can reach its projected endpoint while still rotating.
        quiet = (math.hypot(*speed[:2]) <= .012 and abs(speed[2]) <= .035
                 and math.hypot(*smooth[:2]) <= .009 and abs(smooth[2]) <= .025)
        aligned = max(abs(heading), abs(pw)) <= math.radians(.45)
        ready = quiet and aligned and max(abs(cross), abs(px)) <= .004
        if not self.started and self._stable(ready, stamp, .08):
            self.started = True
            self.since = None

        # Leave room for drift after the smoother and wheels come to rest.
        # The two 1.2 mm axis deadbands fit inside the 2.2 mm capture circle.
        vx = settle_axis(cross, px, 2.4, .006, .0012, .025)
        wz = settle_axis(heading, pw, 2.4, .012, .003, .12)
        vy = 0.
        if self.started:
            vy = settle_axis(remaining, py, 2.5, .006, .0012, part.peak)
            vy = clip(vy, math.sqrt(2*part.acceleration*abs(py)))
            # Slew only on acceleration. The smoother handles braking.
            vy = clip(vy, abs(smooth[1]) + part.acceleration*UPDATE_S)
        x, y = in_body(vx, vy, predicted.yaw-b.yaw)
        command, limit = allocate((x, y, wz), smooth)
        settled = quiet and aligned and max(distance(pose,b), distance(predicted,b)) <= .0022
        done = self.started and self._stable(settled, stamp, .10)
        if not self.started:
            limit = 'heading_settle'
        elif settled:
            command = (0., 0., 0.)
            limit = 'slide_settle'
        metrics = dict(part=self.index, progress_m=progress, fraction=progress/part.length,
                       cte_mm=1000*cross, predicted_cte_mm=1000*px, remaining_mm=1000*remaining,
                       heading_error_rad=heading, predicted_heading_error_rad=pw, target_rpm=rpm(command),
                       limit=limit or 'slide')
        return command, metrics, done
