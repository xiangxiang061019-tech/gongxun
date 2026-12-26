"""R1/F429 wheel envelope, in physical FL, FR, RR, RL order.

Use signed chassis wheel speeds internally. The electrical direction signs
are applied by the lower controller and do not belong in ROS coordinates.
"""
import math

RADIUS = .0375
ARM = .288
PER_RPM = math.tau * RADIUS / 60
MAX_RPM = 280.
TASK_S = .020
UPDATE_S = .050
TARGET_RAMP = 1000.
MOTOR_RAMP = 540.
SIDE_GAIN = 1.45  # r1_base -1.45 followed by F429 CHASSIS_GAIN_LEFT -1
TURN_GAIN = .78
DELAYS = (.175, .205, .155)
ZERO = (0., 0., 0., 0.)


def rpm(command):
    """Logical wheel setpoints, before saturation."""
    x, y, w = command
    y *= SIDE_GAIN
    turn = ARM * TURN_GAIN * w
    return ((x - y - turn) / PER_RPM, (x + y + turn) / PER_RPM,
            (x - y + turn) / PER_RPM, (x + y - turn) / PER_RPM)


def body(wheels):
    """Inverse map back to equivalent ROS commands, before floor response."""
    fl, fr, rr, rl = wheels
    return (sum(wheels) * PER_RPM / 4,
            (fr + rl - fl - rr) * PER_RPM / (4 * SIDE_GAIN),
            (fr + rr - fl - rl) * PER_RPM / (4 * ARM * TURN_GAIN))


def response(wheels, side_gain=1.35, yaw_gain=1.01):
    # End-to-end estimates, not additional wire gains.
    x, y, w = body(wheels)
    return .992 * x, y * (side_gain if abs(y) >= .035 else 1.), w * yaw_gain


def targets(command):
    raw = rpm(command)
    scale = max(1., max(map(abs, raw)) / MAX_RPM)
    return tuple(round(v / scale, 1) for v in raw)


def ramp(old, target, step):
    value = old + max(-step, min(step, target - old))
    return 0. if old * value < 0. else value


class WheelModel:
    """Two different clocks for F429 target slew and X42S sample-and-hold."""

    def __init__(self):
        self.target = self.sent = self.actual = ZERO
        self.next_task = self.next_update = None

    def step(self, now, dt, command, efficiency=(1., 1., 1., 1.)):
        if self.next_task is None:
            self.next_task = self.next_update = now
        if now + 1e-9 >= self.next_task:
            self.target = tuple(ramp(a, b, TASK_S * TARGET_RAMP)
                                for a, b in zip(self.target, targets(command)))
            self.next_task += TASK_S
        if now + 1e-9 >= self.next_update:
            self.sent = self.target
            self.next_update += UPDATE_S
        self.actual = tuple(ramp(a, b * k, dt * MOTOR_RAMP * k)
                            for a, b, k in zip(self.actual, self.sent, efficiency))
        return self.actual


def delayed_input(history, now, extra_delay=0.):
    # DELAYS include mean sample-and-hold age. The two clocks below
    # account for this age once, in both playback and prediction.
    extra = extra_delay if isinstance(extra_delay, tuple) else (extra_delay,) * 3
    return tuple(next((v[i] for stamp, v in reversed(history)
                       if stamp <= now - lag - extra[i] + .5*(TASK_S + UPDATE_S) + 1e-8), 0.)
                 for i, lag in enumerate(DELAYS))


def pending_motion(history, stamp, measured):
    """Roll forward from current OPS velocity, never from future samples."""
    model = WheelModel()
    vx, vy, wz = measured
    # Start from the observed motion. The inferred wheels are only a
    # short-horizon estimate, never substituted for diagnostic feedback.
    initial = targets((vx/.992, vy/(1.35 if abs(vy) >= .04725 else 1.), wz/1.01))
    model.actual = model.target = model.sent = initial
    pending = [0., 0., 0.]
    dt = .010
    for i in range(math.ceil(max(DELAYS)/dt)):
        t = i * dt
        if i % 2 == 0:
            command = delayed_input(history, stamp + t)
        wheels = model.step(stamp+t, dt, command)
        for axis, value in enumerate(response(wheels)):
            pending[axis] += value * max(0., min(dt, DELAYS[axis] - t))
    return pending


def allocate(command, smooth):
    """Reserve wheel speed and rising-edge slew for side/yaw first.

    Never force continued forward motion when the controller is braking.
    The smoother and lower ramp still enforce deceleration and zero crossing.
    """
    x, y, w = command
    limit = MAX_RPM * PER_RPM
    transverse = SIDE_GAIN * abs(y) + ARM * TURN_GAIN * abs(w)
    factor = max(1., abs(y) / .10, transverse / limit)
    y, w = y / factor, w / factor
    cap = min(.60, max(0., limit - transverse / factor))
    reason = 'wheel_speed' if abs(x) > cap or factor > 1. else ''
    _, last_y, last_w = smooth
    # Only the next smoother tick can consume this tick's wheel slew.
    # Charging a complete yaw step here starves simultaneous translation.
    yaw_accel = 4. if w * last_w >= 0 and abs(w) > abs(last_w) else 4.5
    demand = (SIDE_GAIN * min(abs(y-last_y), .50 * UPDATE_S)
              + ARM * TURN_GAIN * min(abs(w-last_w), yaw_accel * UPDATE_S))
    delta = max(0., MOTOR_RAMP * UPDATE_S * PER_RPM - demand)
    rising = (abs(smooth[0]) if smooth[0] * x >= 0. else 0.) + delta
    if abs(x) > rising and rising < cap:
        cap = rising
        reason = 'wheel_slew'
    return (math.copysign(min(abs(x), cap), x), y, w), reason
