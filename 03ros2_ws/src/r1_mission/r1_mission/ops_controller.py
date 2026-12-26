"""OPS feedback for footprint-checked, fixed-heading straight segments."""

import math
from dataclasses import asdict, dataclass

from .drive_plan import GoalYawController, distance, in_body, wrap


@dataclass(frozen=True)
class LineSettings:
    max_vx_m_s: float = 0.60
    max_vy_m_s: float = 0.08
    reverse_limit_m_s: float = 0.12
    position_kp_s_inv: float = 4.5
    station_position_kp_s_inv: float = 2.6
    lateral_position_kp_s_inv: float = 1.9
    lateral_rate_gain: float = 0.12
    terminal_zone_m: float = 0.10
    terminal_side_speed_m_s: float = 0.030
    terminal_forward_speed_m_s: float = 0.10
    brake_accel_m_s2: float = 1.20
    response_delay_s: float = 0.15
    lateral_response_delay_s: float = 0.18
    lateral_brake_accel_m_s2: float = 0.25
    velocity_filter_s: float = 0.08
    xy_deadband_m: float = 0.003
    command_lookback_s: float = 0.175
    command_max_gap_s: float = 0.09
    terminal_kp_s_inv: float = 3.2
    predicted_deadband_m: float = 0.0015
    arrival_speed_m_s: float = 0.03
    station_command_lookback_s: float = 0.15
    station_predict_kp_s_inv: float = 2.8
    station_lateral_response_gain: float = 1.45
    station_forward_speed_m_s: float = 0.16
    station_side_speed_m_s: float = 0.045


LINE_SETTINGS = LineSettings()
PIVOT_PARAMETERS = dict(
    kp=2.8, kp_large=5.0, ki=0.0, kd=0.22, max_wz=2.70,
    brake_accel=3.0, lead_s=0.10,
)
LINE_YAW_PARAMETERS = dict(
    kp=2.5, kp_large=3.5, ki=0.0, kd=0.12, max_wz=0.60,
    brake_accel=1.25, lead_s=0.10,
)


def settings_snapshot():
    return {
        "line": asdict(LINE_SETTINGS), "line_yaw": dict(LINE_YAW_PARAMETERS),
        "pivot_yaw": dict(PIVOT_PARAMETERS),
    }


def pivot_controller():
    """Use measured angular rate to brake before the next straight starts."""
    return GoalYawController(**PIVOT_PARAMETERS)


def pending_translation(history, stamp, *, lookback_s=LINE_SETTINGS.command_lookback_s):
    """Integrate fresh smoother outputs over the expected actuation delay.

    Each sample is held until the next one. Missing coverage falls back to
    OPS speed prediction, rather than being mistaken for a zero command.
    """
    start = stamp - lookback_s
    previous = None
    dx = dy = 0.0
    for sample_time, values in history:
        if sample_time > stamp:
            break
        if not math.isfinite(sample_time):
            return None
        if previous is not None and sample_time > start:
            then, (vx, vy, _) = previous
            if not 0.0 < sample_time - then <= LINE_SETTINGS.command_max_gap_s + 1e-9:
                return None
            dt = sample_time - max(start, then)
            dx += vx * dt
            dy += vy * dt
        elif previous is None and sample_time > start:
            return None
        previous = sample_time, values
    if previous is None:
        return None
    then, (vx, vy, _) = previous
    if stamp - then > LINE_SETTINGS.command_max_gap_s:
        return None
    dt = stamp - max(start, then)
    result = dx + vx * dt, dy + vy * dt
    return result if all(map(math.isfinite, result)) else None


def ops_pose_velocity(current, target, velocity, *, max_vx, yaw_command, pending=None):
    """Brake station translation using measured forward and lateral momentum."""
    if not all(math.isfinite(v) for v in (*current, *target, *velocity, max_vx, yaw_command)):
        raise ValueError("non-finite OPS station control input")
    forward_error, side_error = in_body(target.x - current.x, target.y - current.y, current.yaw)
    if distance(current, target) <= LINE_SETTINGS.xy_deadband_m:
        return 0.0, 0.0, yaw_command
    max_vx = min(max_vx, LINE_SETTINGS.station_forward_speed_m_s)
    side_max = LINE_SETTINGS.station_side_speed_m_s
    if pending is not None:
        # The station step is at nearly fixed heading. The model gain is a
        # speed magnitude in ROS body coordinates, not a wire-axis sign.
        kp = LINE_SETTINGS.station_predict_kp_s_inv
        return (
            max(-max_vx, min(max_vx, kp * (forward_error - pending[0]))),
            max(-side_max, min(side_max, kp * (
                side_error - LINE_SETTINGS.station_lateral_response_gain * pending[1]
            ))),
            yaw_command,
        )
    predicted_forward = forward_error - LINE_SETTINGS.response_delay_s * max(-0.65, min(0.65, velocity[0]))
    predicted_side = side_error - LINE_SETTINGS.lateral_response_delay_s * max(-0.20, min(0.20, velocity[1]))
    forward_cap = min(max_vx, math.sqrt(2.0 * LINE_SETTINGS.brake_accel_m_s2 * abs(predicted_forward)))
    side_cap = min(side_max, math.sqrt(
        2.0 * LINE_SETTINGS.lateral_brake_accel_m_s2 * abs(predicted_side)
    ))
    return (
        max(-forward_cap, min(forward_cap, LINE_SETTINGS.station_position_kp_s_inv * predicted_forward)),
        max(-side_cap, min(side_cap, LINE_SETTINGS.station_position_kp_s_inv * predicted_side)),
        yaw_command,
    )


class OpsLineController:
    """Position feedback in the line frame, transformed to the ROS body frame.

    The velocity smoother remains the single acceleration limiter. A filtered
    OPS velocity predicts the distance travelled during its response delay.
    Lateral position and heading have independent feedback on a mecanum base.
    """

    def __init__(self, poses, *, max_vx=LINE_SETTINGS.max_vx_m_s):
        if len(poses) < 2 or any(not all(map(math.isfinite, p)) for p in poses):
            raise ValueError("OPS straight segment needs finite start and end poses")
        self.start, self.end = poses[0], poses[-1]
        self.heading = self.start.yaw
        self.length, side = in_body(
            self.end.x - self.start.x, self.end.y - self.start.y, self.heading
        )
        if self.length <= 1e-6 or abs(side) > 1e-5:
            raise ValueError("OPS straight segment must travel forward along its heading")
        for pose in poses:
            along, side = in_body(pose.x - self.start.x, pose.y - self.start.y, self.heading)
            if (abs(side) > 1e-5 or not -1e-5 <= along <= self.length + 1e-5
                    or abs(wrap(pose.yaw - self.heading)) > 1e-5):
                raise ValueError("OPS straight segment contains a curve or heading change")
        if not 0.0 < max_vx <= LINE_SETTINGS.max_vx_m_s:
            raise ValueError("OPS forward speed exceeds the configured smoother range")
        self.max_vx = max_vx
        self._velocity = (0.0, 0.0, 0.0)
        self._stamp = None
        self.yaw_control = GoalYawController(**LINE_YAW_PARAMETERS)
        self.yaw_control.reset(self.heading)

    def command(self, pose, velocity, stamp, *, command_history=()):
        if not all(math.isfinite(v) for v in (*pose, *velocity, stamp)):
            raise ValueError("non-finite OPS pose or velocity")
        # Reject isolated derivative spikes without allowing a stale sample to
        # advance the filter. Position feedback always uses the current pose.
        dt = 0.0 if self._stamp is None else max(0.0, min(0.10, stamp - self._stamp))
        alpha = 1.0 if self._stamp is None else dt / (LINE_SETTINGS.velocity_filter_s + dt)
        bounds = (0.65, 0.20, 3.4)
        self._velocity = tuple(
            previous + alpha * (max(-bound, min(bound, measured)) - previous)
            for previous, measured, bound in zip(self._velocity, velocity, bounds)
        )
        self._stamp = stamp if self._stamp is None else max(self._stamp, stamp)
        vx, vy, rate = self._velocity
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        along_speed, side_speed = in_body(c * vx - s * vy, s * vx + c * vy, self.heading)
        remaining, left = in_body(self.end.x - pose.x, self.end.y - pose.y, self.heading)
        heading_error = abs(wrap(self.heading - pose.yaw))
        pending = pending_translation(command_history, stamp) if heading_error < math.radians(8.0) else None
        if pending is None:
            predicted = remaining - LINE_SETTINGS.response_delay_s * along_speed
            proportional = LINE_SETTINGS.position_kp_s_inv * predicted
        else:
            heading_delta = pose.yaw - self.heading
            forward_pending = math.cos(heading_delta) * pending[0] - math.sin(heading_delta) * pending[1]
            predicted = remaining - forward_pending
            if abs(predicted) < LINE_SETTINGS.predicted_deadband_m:
                proportional = 0.0
            else:
                proportional = LINE_SETTINGS.terminal_kp_s_inv * predicted
        forward_limit = min(
            self.max_vx, math.sqrt(2.0 * LINE_SETTINGS.brake_accel_m_s2 * abs(predicted))
        )
        forward = max(-LINE_SETTINGS.reverse_limit_m_s, min(
            forward_limit, max(-forward_limit, proportional)
        ))
        # Keep the lateral loop slower than the delayed wheel response. The
        # last 100 mm also taper both axes so a residual error cannot summon
        # a full-speed correction after braking.
        fraction = min(1.0, abs(remaining) / LINE_SETTINGS.terminal_zone_m)
        side_cap = LINE_SETTINGS.terminal_side_speed_m_s + fraction * (
            LINE_SETTINGS.max_vy_m_s - LINE_SETTINGS.terminal_side_speed_m_s
        )
        tail_vx = LINE_SETTINGS.terminal_forward_speed_m_s + fraction * (
            self.max_vx - LINE_SETTINGS.terminal_forward_speed_m_s
        )
        forward = max(-min(tail_vx, LINE_SETTINGS.reverse_limit_m_s), min(tail_vx, forward))
        # Large heading disturbances are corrected with progressively less
        # advance. The heading loop remains active throughout the straight.
        forward *= max(0.0, math.cos(min(math.pi / 2, 2.0 * heading_error)))
        lateral = max(-side_cap, min(
            side_cap,
            LINE_SETTINGS.lateral_position_kp_s_inv * left - LINE_SETTINGS.lateral_rate_gain * side_speed,
        ))
        if distance(pose, self.end) <= LINE_SETTINGS.xy_deadband_m:
            lateral = 0.0
            if pending is None or abs(along_speed) <= LINE_SETTINGS.arrival_speed_m_s:
                forward = 0.0
        c, s = math.cos(self.heading), math.sin(self.heading)
        body_vx, body_vy = in_body(
            c * forward - s * lateral, s * forward + c * lateral, pose.yaw
        )
        # Preserve the world-frame correction direction if body-side velocity
        # reaches the smoother's limit.
        scale = max(1.0, abs(body_vx) / self.max_vx, abs(body_vy) / LINE_SETTINGS.max_vy_m_s)
        angular = self.yaw_control.command(pose.yaw, rate, stamp)
        return body_vx / scale, body_vy / scale, angular
