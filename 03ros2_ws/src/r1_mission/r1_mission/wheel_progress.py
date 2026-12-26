"""Compare independent wheel and OPS travel on sustained straight segments."""
from collections import deque
import math

from .wheel_model import MAX_RPM, PER_RPM


class WheelProgress:
    """Compare distances at the wheel sample time. Never dead-reckon the pose."""

    def __init__(self):
        self.poses = deque(maxlen=48)
        self.wheels = deque(maxlen=12)
        self.segment = None

    @staticmethod
    def isolated_vx_spike(frame, prior, peak):
        """Bound one RK outlier corroborated by the board and all wheels.

        Require the same straight, fresh advancing board telemetry, and all
        four measured wheels. Never give a second distinct bad sample credit.
        """
        if (not prior or frame['phase'] not in ('f429_line', 'f429_reverse')
                or any(frame[k] != prior.get(k) for k in ('token', 'phase', 'part'))
                or not 0. <= frame['rk_age_ms'] <= 60.
                or not 0 <= frame['ops_age_ms'] <= 60
                or not 0. <= frame.get('wheel_age_s', math.inf) <= .120
                or frame.get('actual_valid_mask') != 15):
            return None
        rpm = frame.get('actual_rpm_x10', ())
        if len(rpm) != 4 or not all(math.isfinite(x) and abs(x) <= 10 * MAX_RPM for x in rpm):
            return None
        fl, fr, rr, rl = rpm
        wheel = (fl - fr + rr + rl) * PER_RPM / 40.
        sign = 1. if frame['phase'] == 'f429_line' else -1.
        board = sign * frame['board_velocity'][0]
        request = sign * frame['command'][0]
        rk = sign * frame['ops'][0]
        if not (0.05 < request <= peak + .05 and .10 < board <= peak
                and abs(sign * wheel - board) <= .10 and 0. < sign * wheel <= peak
                and rk > max(peak + .20, 1.5 * board, board + .35)):
            return None
        x, y, yaw = frame['pose']
        bx, by, byaw = frame['board_pose']
        if not (math.hypot(x-bx, y-by) <= .015 and
                abs(math.remainder(yaw-byaw, math.tau)) <= .015):
            return None
        dt = frame['stamp'] - prior['stamp']
        ticks = (frame['tick_ms'] - prior['tick_ms']) & 0xFFFFFFFF
        if dt == 0. and prior.get('rk_spike'):
            # A second poll of one immutable /odom sample is not a new spike.
            if ticks > 80 or frame['ops'] != prior['ops'] or frame['pose'] != prior['pose']:
                return None
        elif not (0. < dt <= .080 and 0 < ticks <= 80 and not prior.get('rk_spike')
                  and 0. < sign * prior['ops'][0] <= peak + .05
                  and abs(prior['ops'][0] - prior['board_velocity'][0]) <= .12):
            return None
        return sign * (peak + .05)

    def update(self, phase, part, command, reading, feedback):
        if (phase not in ('f429_line', 'f429_reverse') or abs(command[0]) < .020
                or feedback is None):
            self.segment = None
            return None
        key = (phase, part, command[0] > 0.)
        if self.segment != key:
            self.poses.clear()
            self.wheels.clear()
            self.segment = key
        now, pose = reading.stamp, reading.pose
        if not self.poses or now > self.poses[-1][0]:
            self.poses.append((now, pose))
        stamp, data = feedback
        # Repeated reports are common between 10 Hz diagnostic frames.
        if data.get('actual_valid_mask') != 15 or not -.025 <= now - stamp <= .20:
            self.wheels.clear()
            return None
        if self.wheels and stamp - self.wheels[-1][0] < .045:
            return None
        rpm = data.get('actual_rpm_x10', ())
        if len(rpm) != 4 or not all(math.isfinite(v) for v in rpm):
            self.wheels.clear()
            return None
        if self.wheels and stamp - self.wheels[-1][0] > .23:
            self.wheels.clear()
        sample = next((p for t,p in reversed(self.poses) if 0. <= stamp-t <= .05), None)
        if sample is None:
            return None
        # The base reports signed electrical RPM in FL, FR, RR, RL order.
        # The right front is reversed. Opposite pairs cancel rotation.
        fl, fr, rr, rl = rpm
        scale = PER_RPM / (20. * math.sqrt(2.))
        rates = ((rl-fr)*scale, (fl+rr)*scale)
        self.wheels.append((stamp, sample, rates))
        while self.wheels and stamp - self.wheels[0][0] > .55:
            self.wheels.popleft()
        span = stamp - self.wheels[0][0]
        if len(self.wheels) < 4 or span < .32:
            return None
        _, first, _ = self.wheels[0]
        c, s = math.cos(first.yaw), math.sin(first.yaw)
        dx, dy = sample.x-first.x, sample.y-first.y
        x, y = c*dx+s*dy, c*dy-s*dx
        observed = ((x+y)/math.sqrt(2.), (x-y)/math.sqrt(2.))
        result = dict(span_s=round(span, 3), wheel_mm=[], ops_mm=[], inconsistent=False)
        for i in range(2):
            total = 0.
            previous = self.wheels[0]
            for current in self.wheels:
                total += .5*(previous[2][i]+current[2][i])*(current[0]-previous[0])
                previous = current
            result['wheel_mm'].append(round(total*1000, 2))
            result['ops_mm'].append(round(observed[i]*1000, 2))
            # Only a sustained near-total loss of one measured component.
            # Small corrections and braking reversals are not evidence.
            if (abs(total) >= .025 and abs(observed[i]) < .20*abs(total)
                    and all(row[2][i]*total > 0. for row in self.wheels)):
                result['inconsistent'] = True
        return result
