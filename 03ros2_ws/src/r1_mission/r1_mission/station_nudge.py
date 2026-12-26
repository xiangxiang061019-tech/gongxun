"""Low-speed OPS point controller for a *single* stationary camera measurement.

A visual estimate chooses one map target. Only OPS and the velocity smoother
are in the loop during motion. There is never a duration-based displacement.
"""
from __future__ import annotations

import math
import time

from .drive_plan import Pose, SWEEP_MARGIN, distance, in_body, projected_extents, shell_yaw, wrap
from .ops_arc import stopping_clearance
from .ops_controller import pending_translation

ZERO = (0., 0., 0.)
DELAY = .200
INTERVAL = .050
STATIC_AGE = .400
ACTIVE_AGE = .300
NEW_OPS_TIMEOUT = .280
LOOP_TIMEOUT = .220
STILL_GAP = .100
TURNTABLE_PLAN_CLEARANCE_M = .014
# Allow for the swept mesh, final 0.65 mm tolerance and tracking error.
_TURNTABLE_RESERVE_M = .002
# At the controller's 2.5 lateral gain ceiling, 11 mm/s requests give
# 27.5 mm/s. The existing 250 ms delay + .25 m/s² brake cost ~8.4 mm.
_TURNTABLE_INWARD_MPS = .011


class MotionError(RuntimeError):
    pass


class _DeadlineExpired(MotionError):
    """Outer station budget expired during a blocking read."""


def _missing_ops(age, since_new, detail=""):
    suffix = f", last_reject={detail}" if detail else ""
    return MotionError(f"工位微动缺少新 OPS 采样 (age={age*1000:.1f} ms, "
                       f"limit={ACTIVE_AGE*1000:.0f} ms, since_new={since_new*1000:.1f} ms, "
                       f"new_limit={NEW_OPS_TIMEOUT*1000:.0f} ms{suffix})")


class _StaticGap(MotionError):
    """Only a quiet, command-free wait may poll again after an age miss."""


def feedback_age(item, now, detail=""):
    suffix = f", last_reject={detail}" if detail else ""
    if item is None:
        raise MotionError(f"工位 OPS 反馈过期或无效 (item=None{suffix})")
    if not all(map(math.isfinite, (*item.pose, *item.velocity, item.stamp, now))):
        raise MotionError(f"工位 OPS 反馈过期或无效 (non-finite pose/velocity/stamp{suffix})")
    age = now-item.stamp
    if age < -.002:
        raise MotionError(f"工位 OPS 反馈过期或无效 (age={age*1000:.1f} ms, future stamp{suffix})")
    return age


def body_target(pose, forward_mm=0., left_mm=0., yaw_deg=0.):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return Pose(pose.x + (c*forward_mm-s*left_mm)*.001,
                pose.y + (s*forward_mm+c*left_mm)*.001,
                wrap(pose.yaw + math.radians(yaw_deg)))


def displacement(start, end):
    x, y = in_body(end.x-start.x, end.y-start.y, start.yaw)
    return x*1000., y*1000., math.degrees(wrap(end.yaw-start.yaw))


def _between(a, b, f):
    return Pose(a.x+f*(b.x-a.x), a.y+f*(b.y-a.y), wrap(a.yaw+f*wrap(b.yaw-a.yaw)))


def turntable_clearance(field, pose):
    """Static distance from the oriented chassis to the mapped disk, in metres."""
    disk = (getattr(field, "layout", None) or {}).get("turntable")
    if not disk:
        return field.clearance(pose)
    x, y = in_body(disk["center_x_mm"]*.001-pose.x, disk["center_y_mm"]*.001-pose.y,
                   shell_yaw(field, pose.yaw))
    return math.hypot(max(0., abs(x)-field.half_x), max(0., abs(y)-field.half_y)) - disk["diameter_mm"]*.0005


def turntable_limit_x(field, ops_yaw=math.pi/2):
    """RAW faces +Y. The disk's leftmost occupied column bounds approach along +X."""
    disk = (getattr(field, "layout", None) or {}).get("turntable")
    if not disk:
        return math.inf  # No mapped disk, so no radial completion exception.
    left = (disk["center_x_mm"] - disk["diameter_mm"]*.5)*.001
    # Round towards the lane, just like field_layout._fill on the live costmap.
    col = math.floor((left-field.x0)/field.resolution + 1e-9)
    extent = (projected_extents(field, ops_yaw)[0]
              if getattr(field, "ops_mount_yaw_deg", 0.) else field.half_y)
    return (field.x0 + col*field.resolution - extent
            - TURNTABLE_PLAN_CLEARANCE_M - _TURNTABLE_RESERVE_M)


def safe_target(field, pose, target, *, exact=False, turntable=False):
    """Constrain the whole swept footprint, including a rotation in place."""
    if not all(map(math.isfinite, (*pose, *target))) or field.clearance(pose) < SWEEP_MARGIN:
        raise MotionError("起点无效或当前车体净空不足 4 mm")
    margin = SWEEP_MARGIN
    if turntable and not exact and target.x >= pose.x:
        # Preserve lane and heading. Never command a retreat just to clip X.
        limit = min(turntable_limit_x(field, p.yaw) for p in (pose, target))
        target = target._replace(x=min(target.x, max(pose.x, limit)))
        margin = TURNTABLE_PLAN_CLEARANCE_M
        if field.clearance(pose) < margin:
            raise MotionError("转盘起点净空不足 14 mm，禁止继续靠近")
    # Do not rely only on the endpoint. Sample at <=1 mm of swept travel,
    # reserving half that mesh length for between-sample extrema.
    length = distance(pose, target)+field.radius*abs(wrap(target.yaw-pose.yaw))
    n = max(1, math.ceil(length/.001))
    last = pose
    for i in range(1, n+1):
        q = _between(pose, target, i/n)
        if field.clearance(q) < margin + length/(2*n):
            # An unrelated obstacle is not a reason to accept a partial lane move.
            if exact or turntable or i <= 2:
                raise MotionError("目标或沿途扫掠净空不足，禁止移动")
            return last
        last = q
    return target


def _step_velocity(remaining, old, accel, decel, maximum, minimum, deadband, kp=13.):
    """Invert the stop distance including a 50 ms velocity sample-and-hold."""
    if abs(remaining) <= deadband or old*remaining < 0.:
        return 0.
    h = .5*INTERVAL*decel
    braking = math.sqrt(h*h + 2.*decel*abs(remaining))-h
    magnitude = min(maximum, abs(old)+accel*INTERVAL, braking, kp*abs(remaining))
    return math.copysign(max(minimum, magnitude), remaining)


class StationMotion:
    def __init__(self, field, read, command, zero, quiet, blocker, *,
                 smoother=lambda: (), now=time.monotonic, sleep=time.sleep,
                 arm_check=lambda *, moving=False: None):
        self.field = field
        self._read = read
        self._command = command
        self.stop = zero
        self._quiet = quiet
        self._blocker = blocker
        self._smoother = smoother
        self._arm_check = arm_check
        self._arm_pending = ""
        self.static_guard = lambda: ""
        self.static_reason = ""
        self._stationary_pose = None
        self.now = now
        self.sleep = sleep
        self._still = None
        self._last = None
        self._last_active = -math.inf
        self._gain = [1., 2.35, 1.]
        self._lateral_observed = False
        self._lag = DELAY
        self.minimum_clearance = math.inf
        self.limit = None
        self.turntable = False
        self.calibrating = False
        self.deadline = math.inf
        self.feedback_detail = lambda: ""

    def sample(self, *, static=False):
        reason = self._blocker()
        if reason:
            raise MotionError(str(reason))
        self._arm_pending = self._arm_check(moving=not static) or ""
        item = self._read()
        now = self.now()
        if now >= self.deadline:
            raise _DeadlineExpired("工位操作超时")
        detail = self.feedback_detail()
        if item is None:
            # The validity signal may have changed between guard and read.
            detail = self._blocker() or detail
        age = feedback_age(item, now, detail)
        quiet = (static and now-self._last_active >= DELAY+INTERVAL
                 and self.stationary(item))
        limit = STATIC_AGE if quiet else ACTIVE_AGE
        if age > limit:
            self._still = None
            if not static:
                since_new = now-self._last.stamp if self._last is not None else age
                raise _missing_ops(age, since_new, detail)
            suffix = f", last_reject={detail}" if detail else ""
            error = _StaticGap if quiet else MotionError
            raise error(f"工位 OPS 反馈过期或无效 (age={age*1000:.1f} ms, "
                        f"limit={limit*1000:.0f} ms{suffix})")
        if static and self._stationary_pose is not None:
            # A restart of the detector or a new wait() must never hide a
            # displacement between reaching the OPS target and exposure 1.
            if reason := self.static_guard():
                raise MotionError(str(reason))
            shift = distance(self._stationary_pose, item.pose)
            angle = wrap(item.pose.yaw-self._stationary_pose.yaw)
            max_shift, max_yaw = (.003, .5) if self.calibrating else (.006, 1.)
            if shift > max_shift+1e-9 or abs(angle) > math.radians(max_yaw)+1e-9:
                raise MotionError(self._unsteady(item))
        if self._last is not None:
            dt = item.stamp-self._last.stamp
            if (dt < 0. or distance(item.pose, self._last.pose) > .006+.30*dt
                    or abs(wrap(item.pose.yaw-self._last.pose.yaw)) > math.radians(1.2)+.85*dt):
                raise MotionError("工位 OPS 位姿跳变，停止微动")
            if dt > (STILL_GAP+1e-9 if quiet else .065):
                self._still = None
        self._last = item
        if self.limit is not None:
            self.limit(item.pose)
        clearance = stopping_clearance(self.field, item.pose, item.velocity)
        self.minimum_clearance = min(self.minimum_clearance, clearance)
        if clearance < SWEEP_MARGIN:
            raise MotionError(f"工位 OPS 刹停净空 {clearance*1000:.2f} mm 不足")
        if not self._arm_pending and self.stationary(item):
            if self._still is None:
                self._still = item.stamp
        else:
            self._still = None
        return item

    def stationary(self, item):
        return (math.hypot(*item.velocity[:2]) <= .012 and abs(item.velocity[2]) <= .03
                and self._quiet(item))

    def settled(self, item):
        return (self._still is not None and item.stamp-self._still >= .120-1e-8
                and item.stamp-self._last_active >= DELAY+INTERVAL)

    def rest_confirmed(self):
        return self._last is not None and self.settled(self._last)

    def reset_rest(self):
        """Discard the previous reference only on an actual change of pose."""
        self._still = self._stationary_pose = None
        self.static_reason = ""

    def aligned_pose(self):
        # Update_OPS changes map->odom at a verified stop. Do not compare
        # samples across those frames. Build a fresh stationary window.
        self.reset_rest()
        self._last = None
        return self.wait(before_move=True)

    def wait(self, timeout=1.6, *, before_move=False):
        end = min(self.now()+timeout, self.deadline)
        stale = None
        previous = self._last
        while self.now() < end:
            try:
                item = self.sample(static=True)
            except _StaticGap as exc:
                # No stale pose or vote is returned. Recheck interlocks every
                # poll, and rebuild the entire still window after a gap.
                stale = str(exc)
            else:
                stale = None
                if self.settled(item):
                    # An old, previously settled sample is not a new endpoint
                    # after a slow mode/arm switch. Wait for fresh evidence.
                    if previous and item.stamp == previous.stamp and self.now()-item.stamp > STILL_GAP:
                        self._still = None
                    elif not before_move or self.now()-item.stamp <= ACTIVE_AGE:
                        if self._stationary_pose is None:
                            self._stationary_pose = item.pose
                        return item.pose
                    else:
                        self._still = None
            self.sleep(.01)
        if self._arm_pending:
            raise MotionError(self._arm_pending + "，等待停稳超时")
        if stale:
            raise MotionError(f"{stale}，等待新 /odom 超时")
        if self.now() >= self.deadline:
            raise MotionError("工位操作超时")
        if self._stationary_pose is not None and self._last is not None:
            raise MotionError(self._unsteady(self._last) + "，等待连续 120 ms 停稳超时")
        raise MotionError("未取得连续 120 ms 底盘静止与四轮停稳反馈")

    def _unsteady(self, item):
        shift = distance(self._stationary_pose, item.pose)
        angle = wrap(item.pose.yaw-self._stationary_pose.yaw)
        return (f"静态采样时底盘未停稳 (v={1000*math.hypot(*item.velocity[:2]):.2f} mm/s, "
                f"w={math.degrees(item.velocity[2]):+.2f} deg/s, "
                f"shift={shift*1000:.3f} mm, yaw={math.degrees(angle):+.3f} deg)")

    def observe_static(self, until):
        """One nonblocking poll. Rebuild the same 120 ms window as wait().

        Never rebase the stop pose on a recoil. Keep polling the camera for
        freshness while votes are suspended, including during an OPS gap.
        """
        if self._stationary_pose is None:
            raise MotionError("静态采样缺少停稳基准")
        try:
            item = self.sample(static=True)
        except _StaticGap as exc:
            self.static_reason = str(exc)
        else:
            # A transient wheel-speed vote invalidates the whole group.
            # sample() has already checked the fixed pose, command guard,
            # arm lock and braking clearance. Never rebase the stop pose.
            if (self.now()-self._last_active < DELAY+INTERVAL-1e-8
                    or self.now()-item.stamp > STILL_GAP):
                self._still = None
            if self.settled(item):
                self.static_reason = ""
                return True
            self.static_reason = self._arm_pending or self._unsteady(item)
        if self.now() >= until:
            raise MotionError(self.static_reason)
        return False

    def _pending(self, issued, item):
        now = self.now()
        window = self._lag+max(0., now-item.stamp)
        history = self._smoother()
        pending = pending_translation(history, now, lookback_s=window)
        # A new /cmd_vel_nav request takes effect on the next smoother
        # tick. The previous output is held until then. Count that tail
        # both in the stop prediction and when estimating the issued
        # distance that has actually reached the wheels.
        lead = 0.
        if pending is not None:
            lead = min(INTERVAL, max(0., history[-1][0]+INTERVAL-now))
        else:
            history = issued
            pending = pending_translation(history, now, lookback_s=window)
        if pending is None:
            # No valid command history. Fall back to measured momentum.
            return tuple(v*window for v in item.velocity)
        turn = sum(v[2]*max(0., min(b, now)-max(a, now-window))
                   for (a, v), (b, _) in zip(history, (*history[1:], (now, ZERO))))
        return tuple(q+v*lead for q, v in zip((*pending, turn), history[-1][1]))

    def _translation_history(self, issued, item, moved, begin, now):
        """Estimate lag from measured forward travel, independent of roller slip.

        The first velocity response alone cannot resolve the phase between
        20 ms chassis control and the 50 ms motor group update. Compare real
        OPS travel with the integrated smoother output up to the estimated
        response time. Use only a complete history of this step.
        """
        history = self._smoother()
        queued = self._pending(issued, item)
        if not history or now-begin >= .70:
            return queued, None
        measured = pending_translation(history, now, lookback_s=now-begin)
        if measured is None:
            return queued, None
        lead = max(0., min(INTERVAL, history[-1][0]+INTERVAL-now))
        measured = tuple(a+b*lead for a, b in zip(measured, history[-1][1]))
        applied_x = measured[0]-queued[0]
        if abs(moved[0]) > .0018 and abs(applied_x) > .001 and applied_x*moved[0] > 0.:
            vx = next((v[0] for t, v in reversed(history)
                       if t <= item.stamp-self._lag+1e-6), 0.)
            if abs(vx) > .035 and vx*applied_x > 0.:
                correction = (applied_x-moved[0])/vx
                lag = self._lag + .75*max(-.035, min(.035, correction))
                self._lag = min(.25, max(.135, lag))
                queued = self._pending(issued, item)
        return queued, measured

    def _guard(self, item, requested):
        for scale in (1., .65, .4, .2, .1):
            values = tuple(scale*x for x in requested)
            # The lateral wire gain is accounted for once, solely for the
            # safety envelope. Body coordinates keep their normal signs.
            physical = (values[0], max(1.45, self._gain[1])*values[1], values[2])
            gap = stopping_clearance(self.field, item.pose, physical)
            if gap >= SWEEP_MARGIN:
                self.minimum_clearance = min(self.minimum_clearance, gap)
                return values
        raise MotionError("工位指令的预测刹停净空不足")

    def move(self, target, *, exact=False, interrupt=lambda: False, speed=.12,
             calibration: bool = False):
        """Stop and verify at the clipped map target, or stop and raise."""
        try:
            return self._move(target, exact, interrupt, speed, calibration)
        finally:
            self.stop()

    def move_forward(self, forward_mm, *, fine=False):
        """Ring assist only. Never correct a residual with a strafe or a turn."""
        try:
            if self.turntable or not math.isfinite(forward_mm) or abs(forward_mm) > 401.:
                raise MotionError("直行补行程请求无效")
            return self._move(None, True, lambda: False, .12, False, forward_mm=forward_mm, fine=fine)
        finally:
            self.stop()

    def turn_in_place(self, yaw_deg):
        """Calibration only. Translation drift is measured, never servoed away."""
        try:
            if self.turntable or not math.isfinite(yaw_deg) or abs(yaw_deg) > 8.05:
                raise MotionError("原地旋转超出标定单步范围")
            return self._move(None, True, lambda: False, .08, False, turn_deg=yaw_deg)
        finally:
            self.stop()

    def move_coarse(self, target, *, speed=.075):
        """One checked field move. No sub-millimetre trim of station entry."""
        try:
            if self.turntable:
                raise MotionError("转盘不允许三环粗拉回")
            return self._move(target, True, lambda: False, speed, False, coarse=True)
        finally:
            self.stop()

    def _move(self, target, exact, interrupt, speed, calibration, *, forward_mm=None, fine=False,
              turn_deg=None, coarse=False):
        start = self.wait(before_move=True)
        straight = forward_mm is not None
        pivot = turn_deg is not None
        if straight:
            target = body_target(start, forward_mm=forward_mm, left_mm=0., yaw_deg=0.)
        elif pivot:
            target = body_target(start, yaw_deg=turn_deg)
        target = safe_target(self.field, start, target, exact=exact, turntable=self.turntable)
        if (pivot or coarse or straight) and not self.field.permits(start, target, SWEEP_MARGIN):
            raise MotionError("工位移动整段扫掠净空不足")
        close_in = (self.turntable and not exact and target.x >= start.x
                    and self.field.clearance(target) < .040)
        if self.limit is not None:
            self.limit(target)
        if (distance(start, target) > (.401001 if straight else .165) or abs(wrap(target.yaw-start.yaw)) > math.radians(8.05)
                or not 0. < speed <= .14):
            raise MotionError("微动超出局部 OPS 控制范围")
        self._stationary_pose = None
        begin = self.now()
        # Include a bounded correction window and budget pure rotations too.
        length = distance(start, target)
        angle = abs(wrap(target.yaw-start.yaw))
        strict = calibration or self.calibrating or pivot
        precise = strict or getattr(self, "precision_finish", False)
        if calibration:
            budget = 7.0 + length/.045 + angle/.10
            xy_tol, yaw_tol = .0025, math.radians(.50)
            dist_limit, yaw_limit = length+.025, angle+math.radians(3.8)
        else:
            budget = (4.5 if strict else 6.5) + length/min(speed, .055) + angle/.12
            xy_tol, yaw_tol = .00065, math.radians(.15)
            dist_limit, yaw_limit = length+.014, angle+math.radians(2.)
            if not precise:
                xy_tol, yaw_tol = .002, math.radians(.35)
                dist_limit, yaw_limit = length+.025, angle+math.radians(3.5)
        if coarse:
            xy_tol, yaw_tol = .005, math.radians(.65)
        end = min(self.deadline, begin+budget)
        previous_tick = begin
        item = self._last
        last = ZERO
        total = [0., 0., 0.]
        issued = [(begin-k*INTERVAL, ZERO) for k in range(9, 0, -1)]
        dx0, dy0, _ = displacement(start, target)
        # With both translations active, vx and 1.45 vy add at a wheel.
        # Leave margin for normal correction and reduce motor ramp delay.
        mixed = not exact and abs(dx0) > 5. and abs(dy0) > 5.
        if mixed:
            speed = min(speed, .085)
        next_command = begin
        decided = None
        onset = None
        # Avoid re-pulsing at 10 Hz when a 50 ms motor update misses
        # alternating smoother commands. Re-evaluate after a fresh OPS response.
        coast = [-math.inf]*3
        pulse = [None]*3
        while self.now() < end-1e-8:
            # Polling every 10 ms for a new OPS frame is not scheduler lag.
            tick = self.now()
            if tick-previous_tick > LOOP_TIMEOUT+1e-9:
                raise MotionError("工位控制调度中断")
            previous_tick = tick
            try:
                item = self.sample()
            except _DeadlineExpired:
                break
            if onset is None and any(abs(v) > vmin and v*w > 0. for v, w, vmin in
                                     zip(item.velocity, last, (.004, .004, .012))):
                onset = item.stamp-begin
                first = next((t for t, cmd in self._smoother() if t >= begin and any(cmd)), begin)
                delay = item.stamp-first-.010
                if .12 <= delay <= .27:
                    self._lag = min(.24, max(.14, delay))
            now = self.now()
            if now >= end:
                break
            if now-tick > LOOP_TIMEOUT+1e-9:
                raise MotionError("工位控制调度中断")
            if interrupt():
                self.stop()
                return self.wait()
            offsets = (*in_body(target.x-item.pose.x, target.y-item.pose.y, item.pose.yaw),
                       wrap(target.yaw-item.pose.yaw))
            moved = (*in_body(item.pose.x-start.x, item.pose.y-start.y, start.yaw),
                     wrap(item.pose.yaw-start.yaw))
            travelled = math.hypot(*moved[:2])
            if travelled > dist_limit+1e-12 or abs(moved[2]) > yaw_limit+1e-12:
                dx, dy, dyaw = displacement(start, item.pose)
                raise MotionError(
                    f"工位移动大幅偏离目标 (moved=({dx:+.3f} mm, {dy:+.3f} mm, {dyaw:+.3f} deg), "
                    f"dist_mm={travelled*1000:.3f}, dist_limit_mm={dist_limit*1000:.3f}, "
                    f"dyaw_deg={dyaw:+.3f}, yaw_limit_deg={math.degrees(yaw_limit):.3f}, "
                    f"gain={tuple(round(v, 4) for v in self._gain)})")
            if straight:
                side_limit, heading_limit = (.003, .75) if strict else (.012, 2.5)
                if abs(moved[1]) > side_limit+1e-12 or abs(moved[2]) > math.radians(heading_limit)+1e-12:
                    raise MotionError("直行补行程横向或偏航残差过大，禁止横移纠偏")
                # Only longitudinal error is controllable. The remaining
                # axes are observed and enter the post-stop rigid transform.
                offsets = (forward_mm*.001-moved[0], 0., 0.)
            elif pivot:
                if travelled > .006:
                    raise MotionError("原地标定转动时实测平移超限，停止运动")
                offsets = (0., 0., offsets[2])
            position_ok = math.hypot(*offsets[:2]) <= xy_tol
            reached = position_ok and abs(offsets[2]) <= yaw_tol
            if fine and reached and offsets[0]*forward_mm > 1.e-12:
                # A shortfall at the boundary is not enough for the inner
                # arm reserve. Allow the minimum pulse, still OPS-closed.
                reached = False
            if reached and self.settled(item):
                self._stationary_pose = item.pose
                return item.pose
            duplicate = decided is not None and item.stamp <= decided
            if duplicate and now-decided > NEW_OPS_TIMEOUT+1e-9:
                raise _missing_ops(now-item.stamp, now-decided, self.feedback_detail())
            if now < next_command-1e-8:
                self.sleep(min(.01, next_command-now, end-now))
                continue
            if duplicate:
                # Nav2 holds its last input for 250 ms. End a nonzero pulse
                # once at its scheduled boundary. Never refresh a stale
                # velocity or spend an old observation on another decision.
                if any(last):
                    self.stop()
                    for i, value in enumerate(last):
                        total[i] += value*(now-issued[-1][0])
                    last = ZERO
                    issued.append((now, ZERO))
                # Wake just beyond the inclusive OPS boundary, even
                # when the 10 ms poll grid is out of phase with /odom.
                remaining = NEW_OPS_TIMEOUT-(now-decided)
                self.sleep(min(.01, max(.001, remaining), end-now))
                continue
            decided = item.stamp
            next_command = max(next_command+INTERVAL, now+.035)
            queued, measured = self._translation_history(issued, item, moved, begin, now)
            residual = []
            for i in range(3):
                total[i] += last[i]*(now-issued[-1][0])
                applied = total[i]-queued[i]
                if measured is not None and i < 2:
                    applied = measured[i]-queued[i]
                if abs(applied) > (.010, .0036, .028)[i] and moved[i]*applied > 0.:
                    estimate = min((1.5, 2.5, 1.5)[i], max((.93, .72, .91)[i], moved[i]/applied))
                    self._gain[i] += (.72 if i == 1 else .25)*(estimate-self._gain[i])
                    if i == 1:
                        self._lateral_observed = True
                gap = offsets[i]/self._gain[i]-queued[i]
                if i < 2 and moved[i]*offsets[i] < 0.:
                    if i == 1:
                        gap *= .65
                    elif not last[0] and abs(gap) > .00065:
                        # Soften the first X pulse after crossing the
                        # target. Do not shrink sub-mm trim into deadband.
                        gap = math.copysign(max(.00065, .75*abs(gap)), gap)
                # Brake before reversal. A change of sign in the predicted
                # error alone cannot reverse the current correction.
                # An axis already within its share of the final error budget
                # must not hunt while an independent, longer axis finishes.
                threshold = ((.00036, .00054, math.radians(.15)) if precise
                             else (.00090, .00100, math.radians(.25)))
                done = abs(offsets[i]) <= threshold[i]
                # After a Y overshoot, damping plus a high measured gain
                # can bury a real error below the smoother deadband.
                # Only trim after the queue drains, never during coasting.
                if (i == 1 and not done and not position_ok and self.settled(item)
                        and abs(queued[i]) < .00001 and 0. < abs(gap) <= .00016):
                    gap = math.copysign(.00017, gap)
                residual.append(gap if not done and gap*offsets[i] > 0. else 0.)
            # Before the first OPS response keep the lateral distance still
            # in the queue bounded even with high roller slip amplification.
            side_cap = min(speed, .032 if not self._lateral_observed else .075/self._gain[1], .055)
            if close_in and residual[1] < 0.:
                side_cap = min(side_cap, _TURNTABLE_INWARD_MPS)
            # The station smoother has 5 mm/s and 0.01 rad/s deadbands.
            values = tuple(_step_velocity(err, v, *limits) for err, v, limits in zip(
                residual, last, ((.30, .32, speed, .006, .00032),
                                 (.245, .22, side_cap, .0051, .00016, 15.),
                                 (1., 1.225, .40, .015, .00125, 19.))))
            if reached:
                values = ZERO
            if pivot:
                values = (0., 0., values[2])
            if straight:
                forward = values[0]
                if fine and position_ok and not reached:
                    # A minimum trim pulse must pass the same coast and
                    # 20/50 ms phase guards as all other OPS corrections.
                    forward = math.copysign(.006, offsets[0]) if self.settled(item) else 0.
                values = (forward, 0., 0.)
            adjusted = list(values)
            for i, value in enumerate(values):
                if last[i] and not value:
                    coast[i] = now + DELAY
                elif value and not last[i]:
                    # A new OPS sample can justify continuing the same
                    # approach after one smoother interval. Reserve the full
                    # coast before a reversal or when queued motion can
                    # already consume the remaining error.
                    approach = (mixed and i < 2 and moved[i]*value > 0.
                                and abs(offsets[i]) > .0008 and item.velocity[i]*value >= 0.
                                and abs(queued[i])*self._gain[i] < abs(offsets[i]))
                    resume_at = coast[i] - (DELAY - INTERVAL if approach else 0.)
                    if now < resume_at-1e-6:
                        adjusted[i] = 0.
                    elif pulse[i] is not None:
                        # 20 ms control / 50 ms group updates repeat every
                        # 100 ms. Do not retry a missed fine correction at
                        # the same phase without an observed displacement.
                        began, position = pulse[i]
                        flat = abs(position-moved[i]) < (.00010, .00010, .00024)[i]
                        if flat and round((now-began)/INTERVAL) % 2 == 0:
                            adjusted[i] = 0.
            values = self._guard(item, adjusted)
            ready = self.now()
            if ready >= end:
                break
            if ready-tick > LOOP_TIMEOUT+1e-9:
                raise MotionError("工位控制调度中断")
            for i, value in enumerate(values):
                if value and not last[i]:
                    pulse[i] = now, moved[i]
            if any(values):
                self._last_active = now
                self._still = None
            self._command(item, values)
            last = values
            issued.append((now, values))
        dx, dy, dyaw = displacement(item.pose, target)
        raise MotionError(
            f"低速 OPS 点到点未到达，已停机 (dx={dx:+.3f} mm, dy={dy:+.3f} mm, "
            f"dyaw={dyaw:+.3f} deg, elapsed={self.now()-begin:.3f} s, "
            f"settled={self.settled(item)})")
