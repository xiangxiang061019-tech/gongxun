"""Spatial OPS tracking with trapezoidal feed-forward and checked turn handoffs."""

from dataclasses import dataclass
from itertools import pairwise
import math

from .drive_plan import Pose, distance, in_body, wrap, SWEEP_MARGIN
from .ops_arc import (ARC_CLEARANCE, ARC_SPEED, ARC_YAW_RATE, BRAKE_DELAY,
                      STOP_CTE, LaneEntry, center_speed_scale, clip, stopping_clearance)
from .rounded_track import CORNER_CLEARANCE, round_tracks
from .station_motion import StationSlide, settle_axis
from .wheel_model import DELAYS, SIDE_GAIN, UPDATE_S, allocate, pending_motion, rpm


HALF_PI = math.pi / 2


def mounted_access(right, bottom, alpha, *, home):
    """Keep the entire narrow connector at the OPS heading of the aligned shell."""
    # QR Y is editable down to 260 mm. Decouple it from the pivot when it
    # would put a turn inside the box or create a sub-20 mm launch line.
    if bottom < .320:
        bottom = .340
    yaw = math.radians(90. + alpha)
    zone = Pose(2.25 if right else .15, .15, yaw)
    inner = Pose(2.16 if right else .24, .30, yaw)
    # The straight has zero lateral displacement in the *OPS* frame. A
    # vertical map line here would be rejected by the F429 segment parser.
    lane = Pose(inner.x - (bottom-inner.y)*math.tan(math.radians(alpha)), bottom, yaw)
    gate = lane._replace(yaw=math.pi if home and not right else 0.)
    return zone, inner, lane, gate


def _home_reference(zone):
    """S2-lock stops inside a 3.5 mm ball, usually short on the lateral axis.

    Compensate that shortfall towards the side wall and start braking earlier
    towards Y=0. Only the servo reference moves. The map, goal and final OPS
    are unchanged. Final checks constrain both reference and official centre.
    """
    return zone._replace(x=zone.x + (.00200 if zone.x > 1.2 else -.00200),
                         y=zone.y + .00155)


STATION_PIVOT_MARGIN = .008
RAW_PIVOT_MARGIN = .020


def wall_pair(zone, inner, scale, *, home):
    side = zone._replace(y=inner.y)
    if home:
        return [motion('slide', (inner,side), .106*scale, .52*scale**2),
                motion('reverse', (side,_home_reference(zone)), .20*scale, .55*scale**2)]
    return [motion('line', (zone,side), .35*scale, .85*scale**2),
            motion('slide', (side,inner), .20*scale, 1.30*scale**2)]


def route_margin(field, stage, part):
    if part.kind == "zone":
        return SWEEP_MARGIN
    a,b = part.points[0],part.points[-1]
    if stage in ("QR_SCAN","RETURN_TO_START") and a.yaw == b.yaw == HALF_PI:
        for x,inner in ((.15,.24),(2.25,2.16)):
            zone = Pose(x,.15,HALF_PI)
            home = stage == "RETURN_TO_START"
            y = a.y if home else b.y
            if .25 <= y <= .39 and any(part.kind == p.kind and part.points == p.points
                    for p in wall_pair(zone,Pose(inner,y,HALF_PI),1.,home=home)):
                return SWEEP_MARGIN
    if part.kind == "turn" and getattr(field,"layout",None):
        from .field_layout import locations, MATERIAL
        loc = locations(field.layout)
        if loc["RAW_PICK"] in (a,b) and a[:2] == b[:2]:
            return RAW_PIVOT_MARGIN
        for key,rect in MATERIAL.items():
            dock = loc[key.upper()]
            if dock not in (a,b) or a[:2] != b[:2]:
                continue
            # Only the solid strip may spend the station allowance. Check
            # every other occupied cell within reach against the full disk.
            l,d,r,t = rect
            reach = field.radius + CORNER_CLEARANCE
            for row in range(max(0,math.floor((a.y-reach)*200)+30),min(540,math.ceil((a.y+reach)*200)+30)):
                for col in range(max(0,math.floor((a.x-reach)*200)+30),min(540,math.ceil((a.x+reach)*200)+30)):
                    if field.grid[row*540+col] < 254:
                        continue
                    x,y = (col-30)*5,(row-30)*5
                    if l <= x < r and d <= y < t:
                        continue
                    if math.hypot(max(0.,abs((x+2.5)*.001-a.x)-.0025),
                                  max(0.,abs((y+2.5)*.001-a.y)-.0025)) < reach:
                        return CORNER_CLEARANCE
            return STATION_PIVOT_MARGIN
    return CORNER_CLEARANCE


@dataclass(frozen=True)
class Motion:
    kind: str
    points: tuple
    length: float
    initial: float
    peak: float
    final: float
    acceleration: float
    sweep: float = 0.

    def arc_frame(self):
        a, b = self.points[0], self.points[-1]
        sweep = self.sweep or wrap(b.yaw-a.yaw)
        return math.atan2(b.y-a.y, b.x-a.x) - .5*sweep, self.length/sweep

    @property
    def early_brake(self):
        return (self.kind == "arc" and self.initial == self.peak and
                self.initial > self.final > 0. and
                abs(wrap(self.points[-1].yaw-self.points[0].yaw))<1e-4)

    def speed_at(self, s):
        if self.early_brake:
            return math.sqrt(max(self.final**2,self.initial**2-2*self.acceleration*s))
        return min(self.peak,math.sqrt(self.initial**2+2*self.acceleration*max(0.,s)),
                   math.sqrt(self.final**2+2*self.acceleration*max(0.,self.length-s)))

    @property
    def duration(self):
        if self.early_brake:
            braking = (self.initial-self.final)/self.acceleration
            return braking + (self.length-.5*(self.initial+self.final)*braking)/self.final
        return (self.length + ((self.peak - self.initial)**2 + (self.peak - self.final)**2)
                / (2 * self.acceleration)) / self.peak

    def progress(self, elapsed):
        elapsed = max(0., min(self.duration, elapsed))
        remaining = self.duration - elapsed
        accel = self.acceleration
        if self.early_brake:
            t=min(elapsed,(self.initial-self.final)/accel)
            return t*(self.initial-.5*accel*t)+(elapsed-t)*self.final
        if elapsed * accel < self.peak - self.initial:
            progress = elapsed * (self.initial + .5 * elapsed * accel)
        elif remaining * accel < self.peak - self.final:
            progress = self.length - remaining * (self.final + .5 * remaining * accel)
        else:
            progress = elapsed * self.peak - (self.peak - self.initial)**2 / (2 * accel)
        return progress

    def time_at(self, s):
        """Invert the trapezoid. Use distance in m, or radians for a pivot."""
        s = min(self.length, max(0., s))
        a = self.acceleration
        if self.early_brake:
            if self.speed_at(s)<=self.final:
                return self.duration-(self.length-s)/self.final
            return 2*s/(self.initial+self.speed_at(s))
        if 2*a*s < self.peak**2 - self.initial**2:
            return (math.sqrt(self.initial**2 + 2*a*s) - self.initial) / a
        if 2*a*(self.length-s) < self.peak**2 - self.final**2:
            return self.duration - (math.sqrt(self.final**2 + 2*a*(self.length-s)) - self.final) / a
        return (s + (self.peak-self.initial)**2/(2*a)) / self.peak

    def project(self, pose, anchor):
        """Only the active motion, never another arm of a crossing."""
        if self.kind == 'turn':
            a, b = self.points
            sign = math.copysign(1., wrap(b.yaw-a.yaw))
            # Unwrap around the last projected angle, including half turns.
            angle = anchor + wrap(sign * (pose.yaw-a.yaw) - anchor)
            return max(0., min(self.length, angle))
        count = len(self.points) - 1
        step = self.length / count
        lower, upper = max(0., anchor - .14), min(self.length, anchor + .18)
        if self.kind == 'arc':
            a = self.points[0]
            tangent, radius = self.arc_frame()
            along, left = in_body(pose.x-a.x, pose.y-a.y, tangent)
            angle = math.atan2(along/radius, 1.-left/radius)
            return max(lower, min(upper, radius*angle))
        best = math.inf, lower
        for i in range(min(count-1, int(lower/step)), min(count, int(upper/step)+1)):
            a, b = self.points[i:i+2]
            dx, dy = b.x - a.x, b.y - a.y
            fraction = ((pose.x-a.x)*dx + (pose.y-a.y)*dy)/(dx*dx + dy*dy)
            s = max(lower, min(upper, (i + max(0., min(1., fraction))) * step))
            f = s / step - i
            best = min(best, (math.hypot(pose.x-a.x-f*dx, pose.y-a.y-f*dy), s))
        return best[1]

    def sample(self, elapsed):
        return self.point_at(self.progress(elapsed))

    def point_at(self, progress):
        if self.kind == 'arc':
            a = self.points[0]
            tangent, radius = self.arc_frame()
            theta = tangent + max(0., min(progress, self.length))/radius
            locked = abs(wrap(self.points[-1].yaw-a.yaw)) < 1e-4
            return Pose(a.x + radius*(math.sin(theta)-math.sin(tangent)),
                        a.y - radius*(math.cos(theta)-math.cos(tangent)), a.yaw if locked else wrap(theta))
        index = max(0., min(1., progress / self.length)) * (len(self.points) - 1)
        low = min(int(index), len(self.points) - 2)
        first, last = self.points[low:low + 2]
        fraction = index - low
        return Pose(first.x + fraction * (last.x - first.x),
                    first.y + fraction * (last.y - first.y),
                    wrap(first.yaw + fraction * wrap(last.yaw - first.yaw)))


def motion(kind, points, limit, accel, initial=0., final=0., *, sweep=0.):
    length = (abs(wrap(points[-1].yaw - points[0].yaw)) if kind == 'turn'
              else sum(distance(first, last) for first, last in pairwise(points)))
    if kind == 'arc':
        # Fillet samples are for collision checks. Track the actual circle
        # between the samples, without chord sag or polygon tangent changes.
        sweep = sweep or wrap(points[-1].yaw - points[0].yaw)
        turn = abs(sweep)
        if not .001 <= turn <= math.pi:
            raise ValueError('missing arc angle')
        length = turn * distance(points[0], points[-1]) / (2 * math.sin(.5 * turn))
    peak = min(limit, math.sqrt(accel * length + .5 * (initial**2 + final**2)))
    if length < 1e-6 or peak + 1e-8 < max(initial, final):
        raise ValueError('insufficient distance for speed profile')
    return Motion(kind, tuple(points), length, initial, peak, final, accel, sweep)


@dataclass(frozen=True)
class FastLeg:
    stage: str
    start: Pose
    goal: Pose
    parts: tuple
    f429: bool = False
    detour: bool = False

    def start_margin(self, pose, velocity=(0.,0.,0.), *, command=False):
        """Tolerance only in the first 30 mm away from both starting walls."""
        if not (self.f429 and self.stage=="QR_SCAN" and self.parts and
                self.parts[0].kind in ("zone","line") and distance(pose,self.start)<.030):
            return SWEEP_MARGIN
        sign = 1 if self.start.x < 1.2 else -1
        if (min(sign*(pose.x-self.start.x),pose.y-self.start.y)<-.0025 - 1e-12 or
                abs(wrap(pose.yaw-self.start.yaw))>math.radians(1.5) + 1e-12):
            return SWEEP_MARGIN
        vx,vy,w = velocity
        c,s = math.cos(pose.yaw),math.sin(pose.yaw)
        # 155032: at rest the requested yaw correction was -0.0556 rad/s.
        # A corrective command must not pass neutral in the next 150 ms.
        # Both measured rates retain their original bound. Every sweep still
        # uses the full rate, including the one requested by the controller.
        err = wrap(pose.yaw - self.start.yaw)
        correcting = command and err*w < 0 and .150*abs(w) <= abs(err)
        if (min(sign*(c*vx-s*vy),s*vx+c*vy)<-.005 or (abs(w)>.05 and not correcting) or
                math.hypot(vx,vy)>.14):
            return SWEEP_MARGIN
        return .0015

    def poses(self):
        return (self.start, *(pose for part in self.parts for pose in part.points[1:]))

    @property
    def duration(self):
        return sum(part.duration for part in self.parts)

    def locate(self, elapsed):
        for index, part in enumerate(self.parts):
            if elapsed <= part.duration or index == len(self.parts) - 1:
                return index, part.sample(elapsed)
            elapsed -= part.duration

    def validate(self, field, actual):
        if distance(actual, self.start) > .015 or abs(wrap(actual.yaw - self.start.yaw)) > math.radians(2):
            raise ValueError(f'{self.stage}: start outside checked connection')
        if not field.permits(actual, self.start, self.start_margin(actual)):
            raise ValueError(f'{self.stage}: blocked access')
        previous = self.start
        for part in self.parts:
            margin = route_margin(field,self.stage,part) if self.f429 else (
                SWEEP_MARGIN if part.kind == 'zone' else CORNER_CLEARANCE)
            if distance(previous, part.points[0]) > 1e-6 or abs(wrap(previous.yaw - part.points[0].yaw)) > 1e-6:
                raise ValueError('disconnected fast path')
            for first, last in pairwise(part.points):
                if not field.permits(first, last, margin):
                    raise ValueError(f'{self.stage}: {part.kind} sweep below {1000 * margin:g} mm')
            previous = part.points[-1]
        target = self.goal
        if self.f429 and self.stage == 'RETURN_TO_START' and self.parts and self.parts[-1].kind in ('zone','reverse'):
            target = _home_reference(self.goal)
            if (distance(target, self.goal) >= .003 or
                    not field.permits(target, self.goal, SWEEP_MARGIN)):
                raise ValueError('unsafe return reference')
        if distance(previous, target) > 1e-6 or abs(wrap(previous.yaw - target.yaw)) > 1e-6:
            raise ValueError('fast path misses target')


def plan_fast(network, field, actual, goal, stage, reverse_speed=0., *, split_stations=True, f429=False, speed_scale=1.):
    """Build only known station connections. An obstructed connection needs replanning."""
    if f429 and speed_scale not in (.75, .85, .90, .95, 1.):
        raise ValueError('Unsupported F429 speed scale')
    if not 0 <= reverse_speed <= (.90 if f429 else .45):
        raise ValueError('QR reverse limit exceeds the active profile')
    alpha = getattr(field, 'ops_mount_yaw_deg', 0.)
    access = bool(alpha and stage in ('QR_SCAN', 'RETURN_TO_START'))
    if access and stage == 'RETURN_TO_START' and goal.yaw == HALF_PI:
        goal = goal._replace(yaw=math.radians(90. + alpha))
    if f429 and getattr(field, 'layout', None):
        from .detour_route import plan
        return plan(field, actual, goal, stage, reverse_speed or .60, speed_scale)
    center_x, center_y = network.center_axes(field)
    left, _, right = network.x
    bottom, _, top = network.y
    raw = Pose(right, center_y, HALF_PI)
    rough = Pose(left, center_y, -HALF_PI)
    storage = Pose(center_x, top, math.pi)
    scan = Pose(center_x, bottom, 0.)
    zone_right = (actual if stage == 'QR_SCAN' else goal).x > center_x
    direction = -1 if zone_right else 1
    zone = Pose(2.25 if zone_right else .15, .15, HALF_PI)
    # In segment mode reach the lane centre at fixed heading. The full
    # footprint can pivot here without translating during the turn.
    inset = Pose((2.16 if zone_right else .24) if f429 else zone.x + direction * .09,
                 bottom if f429 else .25, HALF_PI)
    if access:
        zone, inner, inset, mounted_gate = mounted_access(
            zone_right, bottom, alpha, home=stage == 'RETURN_TO_START')
    starts = {'QR_SCAN': zone, 'RAW_PICK_1': scan, 'RAW_PICK_2': storage,
              'ROUGH_1': raw, 'ROUGH_2': raw, 'STORAGE_1': rough, 'STORAGE_2': rough,
              'RETURN_TO_START': storage}
    if stage not in starts:
        raise ValueError('unknown fast route stage')
    start = starts[stage]
    parts = []

    def connect(target, kind='turn'):
        previous = parts[-1].points[-1] if parts else start
        if kind == 'turn':
            shift = distance(previous, target)
            if f429:
                if shift > 1e-6:
                    raise ValueError('a segment pivot must keep its centre fixed')
                portal = access and (previous, target) == (
                    (inset, mounted_gate) if stage == 'QR_SCAN' else (mounted_gate, inset))
                if not portal and abs(abs(wrap(target.yaw - previous.yaw)) - HALF_PI) > 1e-6:
                    raise ValueError('non-quarter turn on straight F429 route')
                parts.append(motion(kind, (previous, target), 3.18, 5.95))
            elif shift < 1e-6 and abs(wrap(target.yaw-previous.yaw)) > .75*math.pi:
                # A stopped half-turn has no outgoing lane to absorb yaw coast.
                parts.append(motion(kind, (previous, target), 1.20, 2.2))
            else:
                parts.append(motion(kind, (previous, target), 1.68 if shift > .06 else 2.4, 3.8))
        else:
            # The outgoing connector moves away from the wall. Brake more
            # gently on the return without changing the RK sweep threshold.
            limits = (.115, .48)
            if f429:
                limits = (.121, .464) if stage == 'RETURN_TO_START' else (.24, .95)
            parts.append(motion(kind, (previous, target), *limits))

    def station(target, *, entering):
        # The legacy OPS planner still uses split station slides.
        if f429 or not split_stations:
            connect(target)
            return
        current = parts[-1].points[-1] if parts else start
        if entering:
            connect(current._replace(yaw=target.yaw))
        a = parts[-1].points[-1] if parts else start
        b = target._replace(yaw=a.yaw)
        parts.append(motion('slide', (a, b), .20 if f429 else .055, 1.30 if f429 else .32))
        if not entering:
            connect(target)

    def road(*points):
        segments = []
        for first, last in pairwise(points):
            heading = math.atan2(last.y - first.y, last.x - first.x)
            segments.append((first._replace(yaw=heading), last._replace(yaw=heading)))
        if f429:
            # Consecutive street segments meet at a checked in-place pivot.
            # All parts of the leg are uploaded in one transaction.
            for i, segment in enumerate(segments):
                if i:
                    connect(segment[0])
                parts.append(motion('line', segment, 1., 1.95))
            return
        tracks = round_tracks(field, segments, min(.24, network.corner_radius))
        for index, track in enumerate(tracks):
            if index:
                connect(track.poses[0])
            if track.arc_spans:
                entry, exit_index = track.arc_spans[0]
                arc = track.poses[entry:exit_index + 1]
                radius = sum(distance(first, last) for first, last in pairwise(arc)) / HALF_PI
                speed = min(.168, .73 * radius)
                # Set the approach speed before entering a tight bend. Leave
                # room for side correction and the delayed braking sweep.
                tight = min(map(field.clearance, arc)) < ARC_CLEARANCE + STOP_CTE
                if tight:
                    speed = min(speed, .120)
                # Reserve stopping distance at the entry of a confined arc,
                # before the first OPS observation can affect the wheels.
                entry_speed = min(speed, .040 if tight else .120)
                exit_speed = min(.09, .375 * radius)
                # Leave the wheel ramp available for yaw at the tangent.
                # Complete the straight deceleration one actuator delay and
                # one yaw ramp before the geometric entry point.
                run_in = speed * (max(DELAYS) + (speed / radius) / 4.0)
                tangent = Pose(arc[0].x - run_in * math.cos(arc[0].yaw),
                               arc[0].y - run_in * math.sin(arc[0].yaw), arc[0].yaw)
                if distance(track.poses[0], arc[0]) <= run_in:
                    raise ValueError('insufficient straight for arc run-in')
                parts.extend((motion('line', (track.poses[0], tangent), .60, 1.15, final=entry_speed),
                              motion('line', (tangent, arc[0]), entry_speed, 1.15, entry_speed, entry_speed),
                              motion('arc', arc, speed, .13, entry_speed, exit_speed),
                              motion('line', (arc[-1], track.poses[-1]), .60, 1.15, initial=exit_speed)))
            else:
                parts.append(motion('line', (track.poses[0], track.poses[-1]), .60, 1.15))

    rough_gate = Pose(left + .068, center_y, 0.)
    store_gate = Pose(center_x, top - .068, HALF_PI)
    if f429:
        rough_gate, store_gate = rough._replace(yaw=0.), storage._replace(yaw=HALF_PI)
    crossing = Pose(center_x, center_y, 0.)
    if stage == 'QR_SCAN':
        connect(inner if access else inset, 'zone')
        if access:
            parts.append(motion('line', (inner, inset), 1. if f429 else .35, 1.95 if f429 else .85))
        if f429 and zone_right and not reverse_speed:
            # The right-hand entry needs a reverse traverse to finish at
            # yaw zero without a half turn. Legacy OPS retains its opt-in.
            reverse_speed = .60
        reverse = zone_right and reverse_speed > 0
        lane_y = inset.y if access else bottom
        approach = scan._replace(y=lane_y) if access else scan
        if reverse:
            reverse_gate = Pose(inset.x, lane_y, scan.yaw)
            reverse = (field.permits(inset, reverse_gate, CORNER_CLEARANCE)
                       and field.permits(reverse_gate, approach, CORNER_CLEARANCE))
            if f429 and not reverse:
                raise ValueError('blocked right-hand reverse lane')
        gate = Pose(inset.x, lane_y, math.pi if zone_right and not reverse else 0.)
        connect(gate)
        if reverse:
            parts.append(motion('reverse', (gate, approach), reverse_speed, 1.85 if f429 else .95))
        else:
            road(gate, approach)
            if zone_right:
                connect(approach)
        if approach != scan:
            parts.append(motion('slide', (approach, scan), .20 if f429 else .055, 1.30 if f429 else .32))
    elif stage == 'RAW_PICK_1':
        road(scan, Pose(right, bottom, 0.), raw)
    elif stage.startswith('ROUGH'):
        connect(raw._replace(yaw=math.pi))
        road(raw, rough_gate)
        station(rough, entering=True)
    elif stage.startswith('STORAGE'):
        station(rough_gate, entering=False)
        road(rough_gate, crossing, store_gate)
        station(storage, entering=True)
    else:
        station(store_gate._replace(yaw=-HALF_PI), entering=False)
        if stage == 'RAW_PICK_2':
            road(store_gate, crossing, raw)
            connect(raw)
        else:
            lane_y = inset.y if access else bottom
            road(store_gate, scan._replace(y=lane_y), Pose(inset.x, lane_y, 0.))
            connect(inset)
            if access:
                parts.append(motion('reverse', (inset, inner), .90 if f429 else .20, 1.85 if f429 else .55))
            connect(_home_reference(zone) if f429 else zone, 'zone')
    if f429 and speed_scale != 1.:
        # Re-time the entire leg, including triangular peaks and both sides of every join.
        parts = [motion(p.kind, p.points, p.peak*speed_scale, p.acceleration*speed_scale**2,
                        p.initial*speed_scale, p.final*speed_scale, sweep=p.sweep) for p in parts]
    leg = FastLeg(stage, start, goal, tuple(parts), f429)
    leg.validate(field, actual)
    return leg


def predict(pose, stamp, history, velocity=(0., 0., 0.)):
    """Integrate outstanding smoother outputs, accounting for different actuator lags."""
    if not history or stamp - history[-1][0] > .15:
        raise ValueError('missing velocity smoother feedback')
    history = tuple((t, v) for t, v in history if t <= stamp)
    if not history:
        raise ValueError('missing velocity smoother feedback')
    until = stamp
    for then, values in reversed(history):
        if not 0. <= until - then <= .15 or not all(map(math.isfinite, values)):
            raise ValueError('invalid smoother history')
        until = then
        if then <= stamp - max(DELAYS):
            break
    forward, side, turn = pending_motion(history, stamp, velocity)
    heading = pose.yaw + turn / 2
    return Pose(pose.x + math.cos(heading) * forward - math.sin(heading) * side,
                pose.y + math.sin(heading) * forward + math.cos(heading) * side,
                wrap(pose.yaw + turn))


def braking_reserve(field, part):
    """Checked straight extension beyond a waypoint, excluding the stop reserve."""
    end = part.points[-1]
    direction = -1 if part.kind == 'reverse' else 1
    previous = end
    for step in range(1, 37):
        offset = direction * step * .005
        point = Pose(end.x + offset * math.cos(end.yaw), end.y + offset * math.sin(end.yaw), end.yaw)
        if not field.permits(previous, point, .020):
            return max(0., (step - 1) * .005 - .018)
        previous = point
    return .162


class FastTracker:
    """Spatial line/arc reference and synchronized position/yaw station motions."""

    def __init__(self, leg, field):
        self.leg = leg
        self.field = field
        self.reserves = {index: braking_reserve(field, part) for index, part in enumerate(leg.parts)
                         if part.kind in ('line', 'reverse') and not part.final}
        self.elapsed = 0.
        self.last = None
        self.entry = LaneEntry()
        self.waiting = False
        self.phase = 'start'
        self.side = 0.
        self.arc_guard = False
        self.metrics = {}
        self.starts = [sum(p.duration for p in leg.parts[:i]) for i in range(len(leg.parts))]
        self.release_at = None
        self.bias_key = None
        self.side_bias = self.turn_bias = 0.
        self.speed_gain = 1.
        self.arc_drift = 0.
        self.curvature_bias = 0.
        self.arc_cap = None
        self.arc_y = 0.
        self.damp_stop = False
        self.damp_tracking = False
        self.damping = 0.
        self.quiet_time = 0.
        self.high_response = False
        self.amplified_at = None
        self.bias_signs = [0., 0.]
        self.pivot_ready_since = None
        self.pivot_key = None
        self.slide = None

    @staticmethod
    def rest_history_ready(history, stamp):
        """A station dwell can outlast the smoother's zero publication window."""
        until = stamp
        for then, values in reversed(history):
            if then > stamp:
                continue
            if not 0. <= until - then <= .15 or any(values):
                return False
            if then <= stamp - max(DELAYS):
                return True
            until = then
        return False

    def _arc_bias(self, stamp, velocity, history, interval, curvature):
        """Estimate excess turn per metre only during settled arc motion."""
        vx, vy, wz = velocity
        past = [u for t, u in history if .10 <= stamp-t <= .27]
        if (len(past) >= 3 and vx > .07 and abs(vy) < .015 and
                min(u[0] for u in past) > .07 and
                max(u[0] for u in past)-min(u[0] for u in past) < .010 and
                all(.65 < u[2]/(curvature*u[0]) < 1.35 for u in past)):
            rates = [u[2]/u[0] for u in past]
            observed = wz/vx
            # Retain the estimate while any plausible delayed sample explains
            # the observation. Do not chase a different bus phase each tick.
            explained = observed - self.curvature_bias*curvature
            outside = observed - max(min(rates),min(max(rates),explained))
            bias = clip(outside/curvature, .12)
            if abs(bias) < .025:
                bias = 0.
            self.curvature_bias += interval/(.04 + interval)*(bias - self.curvature_bias)
        return self.curvature_bias

    def _bend_command(self, pose, command):
        """Find a feasible corrective command before the independent stop check.

        Keep the tangent and yaw coupled. Never change
        measured or already sent velocities used by the final sweep guard.
        """
        x, y, w = command
        if abs(y) < .012:
            return command, False
        fallback = None
        for ratio in (1., .75, .5, .25):
            vy = y*ratio
            margin = stopping_clearance(self.field, pose, (x, SIDE_GAIN*vy, w))
            if margin >= ARC_CLEARANCE + .003:
                return (x, vy, w), ratio < 1.
            if margin >= ARC_CLEARANCE and fallback is None:
                fallback = (x, vy, w), ratio < 1.
        # If none fits, leave the rejection and fault record to the guard.
        return fallback or (command, False)

    def _arc_slip(self, stamp, vy, history, interval):
        """Estimate external body-side velocity, excluding delayed steering."""
        # Allow a bus update either side of the estimated lateral latency.
        # A changing command alone must not create a fictitious disturbance.
        expected = [v[1] * (1.35 if abs(v[1]) >= .035 else 1.) for t, v in history
                    if DELAYS[1] - .08 <= stamp-t <= DELAYS[1] + .10]
        residual = 0.
        if len(expected) >= 2:
            residual = vy - max(min(expected), min(max(expected), vy))
            # The chassis can amplify its own small steering commands. An
            # external slide against the steering has the opposite sign.
            peak = max(expected) if vy > 0. else min(expected)
            if (vy * peak > 0. and abs(peak) >= .005 and
                    abs(vy) > 1.25 * abs(peak) + .004):
                # A single pulse can be external slip. Require amplification
                # in both directions within two lateral response windows.
                if self.amplified_at is not None:
                    last, previous = self.amplified_at
                    if stamp - last <= 2*DELAYS[1] and previous*vy < 0.:
                        self.damp_tracking = True
                self.amplified_at = (stamp, vy)
            if max(map(abs,expected)) < .010 and abs(vy) > .004 and abs(residual) > .002:
                residual = vy - sum(expected)/len(expected)
            # Once the car is sliding away from the centreline, the first
            # steering response can bring OPS velocity back into the command
            # envelope. Zero velocity then means cancellation, not zero slip.
            if abs(self.arc_drift) > .004 and self.side*self.arc_drift < 0.:
                relative = vy - sum(expected)/len(expected)
                if relative*self.arc_drift > 0.:
                    residual = relative
        delta = clip(residual, .040) - self.arc_drift
        # Extrapolate a growing disturbance only before steering can explain
        # the motion. Require consecutive, signed OPS observations. Limit
        # the lead to less than one smoother tick of side acceleration.
        lead = 0.
        if (interval > 0. and residual*delta > 0. and abs(residual) > .0012 and
                residual*self.arc_drift > 0. and all(abs(u)<.010 for u in expected)):
            lead = clip(.27*delta/(.04+interval), .016)
        self.arc_drift += interval/(.04 + interval)*delta
        return self.arc_drift + clip(.8*delta, .010) + lead

    def _arc_correction(self, requested, drift):
        """Avoid reversing the correction on a brief velocity zero crossing."""
        if abs(self.arc_drift) > .008 and self.side*self.arc_drift < 0.:
            direction = math.copysign(1., self.side)
            closing = max(0., direction*drift)
            still_off = abs(self.side) - closing*(DELAYS[1] + UPDATE_S)
            if still_off > 0.:
                hold = min(abs(self.arc_drift), 4.5*still_off)
                requested = direction * max(direction*requested, hold)
        return clip(requested, .046)

    def _slide(self, index, reading, predicted, history):
        self.waiting = self.arc_guard = False
        part = self.leg.parts[index]
        if self.slide is None or self.slide.index != index:
            self.slide = StationSlide(index, started=index == 0)
        command, self.metrics, done = self.slide.command(part, reading, predicted, history[-1][1])
        self.side = self.slide.cross
        if done:
            self.elapsed = min(self.leg.duration, self.starts[index] + part.duration + 1e-7)
        elif self.slide.started:
            local = part.time_at(self.slide.progress)
            self.elapsed = self.starts[index] + min(part.duration-1e-8, max(1e-8, local))
        return command

    def _straight_bias(self, index, stamp, velocity, history, interval):
        """Observed side/yaw disturbance per metre of straight travel.

        Compare delayed commands with body feedback only on a straight.
        Low-pass a bounded velocity residual, never integrate position error.
        """
        if self.bias_key != index:
            self.side_bias = self.turn_bias = 0.
            self.bias_signs = [0., 0.]
            self.speed_gain = 1.
            self.bias_key = index
        vx, vy, wz = velocity
        if abs(vx) < .095 or abs(wz) > .20 or abs(vy) > .06:
            return
        # Estimate excess speed only from a sustained plateau, never from
        # the normal delay between a braking command and wheel deceleration.
        plateau = [v[0] for t,v in history if 0. <= stamp-t <= .30]
        if (len(plateau) >= 5 and min(plateau)*max(plateau) > 0.
                and abs(plateau[-1]) > .30 and max(plateau)-min(plateau) < .018):
            self.speed_gain = max(self.speed_gain, min(1.10, vx / plateau[0]))
            if abs(vx) > 1.025 * max(map(abs, plateau)):
                self.high_response = True
        def residual(axis, observed, gain):
            # Ignore discrepancies explained by +/- one bus period of lag.
            candidates = [u[axis]*gain for t,u in history
                          if DELAYS[axis]-.05 <= stamp-t <= DELAYS[axis]+.10]
            if len(candidates) < 2:
                return None
            return observed - min(max(candidates), max(min(candidates), observed))

        sy = residual(1, vy, 1.)
        sw = residual(2, wz, 1.01)
        if sy is None or sw is None:
            return
        alpha = interval / (.09 + interval)
        self.side_bias += alpha * (clip(sy / vx, .04) - self.side_bias)
        if abs(sw) < .010:
            sw = 0.
        self.turn_bias += alpha * (clip(sw / vx, .15) - self.turn_bias)
        # A fixed wheel imbalance does not change sign on the same straight.
        # Once the estimate swings both ways, stop chasing the delayed
        # response. Keep the lower bandwidth through the following bend.
        for i, (bias, threshold) in enumerate(((self.side_bias, .010), (self.turn_bias, .050))):
            if abs(bias) >= threshold:
                if bias * self.bias_signs[i] < 0.:
                    self.damp_tracking = True
                self.bias_signs[i] = bias

    def _recover_speed(self, interval, side, heading, velocity):
        """Release transient damping only on a settled, moving straight."""
        if self.damp_tracking and not self.damping:
            self.damping = 1.
        if not self.damping:
            return
        self.high_response = True
        vx, vy, wz = velocity
        quiet = (abs(vx) > .10 and max(abs(self.side), abs(side)) < .003
                 and abs(heading) < math.radians(.45) and abs(vy) < .015 and abs(wz) < .05)
        self.quiet_time = self.quiet_time + interval if quiet else 0.
        if self.quiet_time > .35:
            self.damping = max(0., self.damping - interval/.8)
        elif not quiet:
            self.damping = min(1., self.damping + interval/.15)
        self.damp_tracking = self.damping > 0.
        if not self.damp_tracking:
            self.bias_signs = [0., 0.]
            self.quiet_time = 0.

    def command(self, reading, history):
        pose, velocity, stamp = reading.pose, reading.velocity, reading.stamp
        if not all(map(math.isfinite, (*pose, *velocity, stamp))):
            raise ValueError('invalid OPS sample')
        interval = 0. if self.last is None else stamp - self.last
        if not 0 <= interval <= .12:
            raise ValueError('OPS tracking time discontinuity')
        self.last = stamp
        predicted = predict(pose, stamp, history, velocity)
        index, ref = self.leg.locate(self.elapsed)
        part = self.leg.parts[index]
        self.phase = part.kind
        if part.kind == 'slide':
            return self._slide(index, reading, predicted, history)
        spatial = part.kind in ('line', 'reverse', 'arc')
        turning = part.kind == 'turn'
        zone = part.kind == 'zone'
        local = self.elapsed - self.starts[index]
        anchor = part.progress(local)
        progress = part.project(pose, anchor)
        measured_ref = part.point_at(progress)
        forecast = part.length
        terminal = self.elapsed >= self.leg.duration
        if not terminal:
            forecast = part.project(predicted, progress)
            local = part.time_at(forecast)
            ref = part.point_at(forecast)
        after_arc = index > 0 and self.leg.parts[index - 1].kind == 'arc'
        exit_along = None
        if after_arc and spatial:
            # The command can already be straight while the measured vehicle
            # is still on the fillet. Keep the two references distinct.
            bend = self.leg.parts[index - 1]
            b = bend.points[-1]
            exit_along, _ = in_body(pose.x-b.x, pose.y-b.y, b.yaw)
            if exit_along < 0.:
                measured_ref = bend.point_at(bend.project(pose, bend.length))
        forward, side = in_body(ref.x - predicted.x, ref.y - predicted.y, ref.yaw)
        yaw_error = wrap(ref.yaw - predicted.yaw)
        if turning and not terminal:
            sign = math.copysign(1., wrap(part.points[-1].yaw - part.points[0].yaw))
            # Projection must not hide a discontinuous OPS angle. The last
            # forecast advances by the observed rotation between samples.
            innovation = wrap(predicted.yaw - part.point_at(anchor).yaw - velocity[2]*interval)
            if abs(innovation) > .28:
                raise ValueError(f'turn: lost path, heading jump {math.degrees(innovation):.1f} deg')
        if part.kind == 'arc':
            # The projected position is 175 ms ahead, yaw only 155 ms.
            # Compare the predicted yaw with the tangent at its own horizon.
            yaw_ref = part.sample(local + DELAYS[2] - DELAYS[0])
            yaw_error = wrap(yaw_ref.yaw - predicted.yaw)
        _, self.side = in_body(measured_ref.x - pose.x, measured_ref.y - pose.y, measured_ref.yaw)
        if abs(self.side) >= STOP_CTE or distance(predicted, ref) > .080 or abs(yaw_error) > .28:
            raise ValueError(f'{part.kind}: lost path, lateral error {self.side * 1000:.1f} mm, '
                             f'predicted distance {1000*distance(predicted, ref):.1f} mm, '
                             f'heading error {math.degrees(yaw_error):.1f} deg')
        lane_scale = center_speed_scale(self.side)
        if part.kind in ('line', 'reverse'):
            lane_scale = min(lane_scale, center_speed_scale(side))
            lane_scale *= 1. - .20 * min(1., max(0., (max(abs(side), abs(self.side)) - .005) / .010))
        scale = lane_scale
        after_turn = index > 0 and self.leg.parts[index - 1].kind == 'turn'
        entering = (after_arc or after_turn) and part.kind in ('line', 'reverse', 'zone')
        was_waiting = self.waiting
        self.waiting = entering and not self.entry.ready(
            index, part.points[0], pose, velocity, stamp, predicted)
        if was_waiting and not self.waiting:
            self.release_at = stamp
        waiting = self.waiting and after_arc
        releasing_turn = self.waiting and after_turn
        self.arc_guard = part.kind == 'arc' or waiting
        recovery_cap = math.inf
        if self.waiting:
            if abs(self.entry.offset) >= STOP_CTE:
                raise ValueError(f'{part.kind}: lane entry offset {self.entry.offset * 1000:.1f} mm')
            advance = max(0., exit_along) if exit_along is not None else distance(part.points[0], pose)
            recovery_cap = self.entry.recovery_cap(advance, stamp)
            scale = min(scale, center_speed_scale(self.entry.offset))
        if releasing_turn:
            # Hold the reference at the turn endpoint. Correct both axes
            # there instead of building a time debt and surging on release.
            scale = 0.
            if spatial:
                ref = part.points[0]
                forward, side = in_body(ref.x - predicted.x, ref.y - predicted.y, ref.yaw)
        if forward * (-1 if part.kind == 'reverse' else 1) > .025 and part.kind in ('line', 'reverse'):
            scale *= .6
        if waiting:
            advance = distance(part.points[0], ref)
            scale *= part.initial / min(part.peak, math.sqrt(part.initial**2 + 2 * part.acceleration * advance))
        shift = distance(*part.points) if turning else 0.
        sync_error = 0.
        shift_fraction = None
        if shift > 1e-6:
            # Constrain rotation by achieved displacement along the checked
            # station connection. Lateral wheel limits bind before yaw does.
            start, end = part.points
            dx, dy = end.x - start.x, end.y - start.y
            shift_fraction = ((pose.x-start.x)*dx + (pose.y-start.y)*dy) / shift**2
            sync_error = ((ref.x - predicted.x) * dx + (ref.y - predicted.y) * dy) / shift
            # Yaw progress selects the translation target. If the translation
            # falls behind, ease yaw to zero without commanding a reversal.
            scale *= max(0., min(1., (.004 - sync_error) / .003))
        pivot = part.kind == 'turn' and shift < 1e-6
        holding_pivot = False
        if pivot and self.elapsed < self.leg.duration:
            radius_error = distance(predicted, ref)
            if self.pivot_key != index:
                if index and self.leg.parts[index-1].kind in ('line', 'reverse'):
                    # Require the actual chassis AND the pending wheel motion to
                    # settle before starting yaw, not just a projected crossing.
                    stable = (max(distance(pose, ref), radius_error) <= .004
                              and math.hypot(*velocity[:2]) <= .015
                              and math.hypot(*history[-1][1][:2]) <= .009
                              and abs(velocity[2]) <= .06)
                    if not stable or interval > .06:
                        self.pivot_ready_since = None
                    elif self.pivot_ready_since is None:
                        self.pivot_ready_since = stamp
                    holding_pivot = (self.pivot_ready_since is None or
                                     stamp - self.pivot_ready_since < .10)
                else:
                    holding_pivot = radius_error > .005
                if not holding_pivot:
                    self.pivot_key = index
                    self.pivot_ready_since = None
            # Once turning, the yaw reference must keep moving through a
            # position correction. Freezing it commands a reversal under lag.
            scale = 0. if holding_pivot else min(scale, center_speed_scale(radius_error))
        horizon = .05
        future = part.sample(local + horizon * scale)
        if releasing_turn:
            future = ref
        along, lateral = in_body(future.x - ref.x, future.y - ref.y, ref.yaw)
        if part.kind == 'arc':
            # Body velocity follows the tangent. Yaw feed-forward already
            # produces the chord's lateral displacement during the turn.
            along = part.progress(local + horizon*scale) - part.progress(local)
            lateral = 0.
        travel = along / horizon + 4.8 * forward
        correction = lateral / horizon + 4.5 * side
        angular = wrap(future.yaw - ref.yaw) / horizon + 5.0 * yaw_error
        heading_limited = False
        arc_limited = False
        if part.kind != 'arc':
            self.arc_drift = 0.
            self.amplified_at = None
            self.curvature_bias = 0.
            self.arc_cap = None
            self.arc_y = 0.
        if self.damp_tracking:
            self.high_response = True
        if not spatial or part.kind == 'arc' or self.waiting:
            self.quiet_time = 0.
        next_part = self.leg.parts[index+1] if index+1 < len(self.leg.parts) else None
        before_pivot = (next_part is not None and next_part.kind == 'turn'
                        and distance(*next_part.points) < 1e-6)
        final_line = (part.kind in ('line', 'reverse') and (next_part is None or before_pivot)
                      and not self.waiting)
        # A released straight should have little transverse motion. Once it
        # starts to swing, keep damping through the zero crossings.
        if final_line and (abs(self.side) >= .005 or abs(velocity[1]) >= .030):
            self.damp_stop = True
        approach = final_line and self.damp_stop and not terminal
        if spatial:
            _, drift = in_body(*velocity[:2], measured_ref.yaw - pose.yaw)
            correction -= .10 * clip(drift, .12)
            curvature = wrap(part.points[-1].yaw - part.points[0].yaw) / part.length
            angular -= .08 * clip(velocity[2] - curvature * velocity[0], .6)
            if part.kind == 'arc':
                # The pending wheel model cannot see external lateral slip.
                slip = self._arc_slip(stamp, velocity[1], history, interval)
                correction -= 1.10*slip + .35*drift
                correction = self._arc_correction(correction, drift)
                if abs(slip) > .008 and drift*slip > 0. and self.arc_drift*slip > 0.:
                    # Cancel a growing external slide before the next bus
                    # update, while the measured velocity is still outbound.
                    correction -= clip(slip - self.arc_drift, .012)
                # An earlier high-gain straight must not take steering
                # authority away from a confirmed lateral disturbance.
                if (self.high_response or self.damp_tracking) and abs(self.arc_drift) < .005:
                    correction = 2.1 * side - .05 * drift - .25 * slip
                if part.initial < part.peak:
                    if self.arc_cap is None:
                        self.arc_cap = part.initial
                    if (self.high_response or self.damp_tracking) and part.initial < .09:
                        # Single-frame lateral velocity spikes can exceed the
                        # equivalent of a full steering input on tight bends.
                        # Use the filtered residual to forecast path error.
                        offset = max(abs(self.side), abs(side - self.arc_drift * DELAYS[1]))
                        target = min(part.peak, part.final)
                        fraction = max(0., min(1., (offset - .003) / .004))
                        target -= fraction * (target - part.initial)
                        if progress < part.initial * DELAYS[1]:
                            target = part.initial
                        self.arc_cap += max(-.30 * interval, min(part.acceleration * interval,
                                                                 target - self.arc_cap))
                    elif progress < part.initial*DELAYS[1] or abs(slip)>.006 or abs(self.side)>.003:
                        self.arc_cap = max(part.initial, self.arc_cap - interval*.65)
                    else:
                        self.arc_cap = min(part.peak, self.arc_cap + part.acceleration*interval)
                    if travel > self.arc_cap:
                        arc_limited = True
                        angular -= curvature*(travel-self.arc_cap)
                        travel = self.arc_cap
                bias = self._arc_bias(stamp, velocity, history, interval, curvature)
                angular -= bias * curvature * travel * (1. + 5.*DELAYS[2])
                if self.high_response and part.initial < .09 and progress < .04:
                    # The previous straight may still be braking. Do not
                    # turn at its residual speed on the tight inlet.
                    angular = clip(angular, abs(curvature)*max(travel, part.initial) + .10)
            if part.kind == 'line' and part.final and index+1 < len(self.leg.parts):
                bend = self.leg.parts[index+1]
                if bend.kind == 'arc':
                    # Centre the smoother's yaw ramp on the entry tangent.
                    rate = bend.initial * wrap(bend.points[-1].yaw-bend.points[0].yaw) / bend.length
                    ramp = abs(rate) / 4.
                    until = part.duration-local + DELAYS[0]-DELAYS[2]
                    if until < .5*(ramp + UPDATE_S):
                        angular += rate * (.5 + (.5*UPDATE_S-until)/ramp)
                        self.arc_guard = True
            if part.final > 0. and not releasing_turn:
                floor = min(part.final, self.arc_cap) if self.arc_cap is not None else part.final
                travel = max(travel, floor * scale)
            if self.release_at is not None and entering and not self.waiting:
                travel = clip(travel, part.initial + 1.15 * (stamp - self.release_at + .025))
            if part.kind in ('line', 'reverse') and not self.waiting:
                self._straight_bias(index, stamp, velocity, history, interval)
                self._recover_speed(interval, side, wrap(ref.yaw-pose.yaw), velocity)
                travel /= self.speed_gain
                # Dampen transient feedback, not the sustained wheel bias.
                correction *= min(.50 if approach else 1., 1. - .55*self.damping)
                angular *= min(.70 if approach else 1., 1. - .40*self.damping)
                # Compensate the continuing disturbance and its effect during
                # the command delay. Fade automatically as travel tends to zero.
                correction -= (1.-self.damping)*self.side_bias * travel * (1 + 3.0 * DELAYS[1])
                angular -= (1.-self.damping)*self.turn_bias * travel * (1 + 3.5 * DELAYS[2])
                if self.damp_tracking:
                    travel = clip(travel, max(.60-.28*self.damping, abs(history[-1][1][0]) - .035))
                # Accelerate progressively during a heading transient. Leave
                # braking and lateral correction independent of this limit.
                heading = abs(wrap(ref.yaw - pose.yaw))
                # Until a sustained wheel imbalance is cancelled, leave time
                # to observe its yaw response before the next speed increase.
                uncertainty = max(heading, abs(velocity[2]) * DELAYS[2],
                                  abs(self.turn_bias * travel) * DELAYS[2])
                # A persistent wheel imbalance consumes yaw authority on
                # each acceleration step. Reduce the step, never the trim.
                imbalance = min(1., max(0., (abs(self.turn_bias) - .04) / .04))
                ramp_scale = clip(math.radians(.14 - .04*imbalance) / max(.001, uncertainty), 1.)
                speed_cap = abs(history[-1][1][0]) + .060 * max(.18, ramp_scale)
                if abs(travel) > speed_cap:
                    heading_limited = True
                    travel = clip(travel, speed_cap)
        if releasing_turn:
            travel = clip(travel, .045)
            correction = clip(correction, .025)
        if waiting:
            # Limit lateral coast at the exit without weakening the sweep check.
            correction = clip(correction + 1.5*side, .032)
            travel = clip(travel, min(part.initial, recovery_cap))
        if part.kind == 'arc':
            until_exit = part.duration - local
            if until_exit < .16:
                angular *= max(0., (until_exit - .025) / .135)
        if turning and not terminal and not holding_pivot:
            # Allow for one more motor update before yaw braking takes effect.
            remaining_yaw = part.length - forecast
            # Coupled station turns share the wheel ramp with translation.
            # Begin braking while there is still room for the pending yaw.
            accel = min(part.acceleration, 2.4) if not pivot else part.acceleration
            lead = (.10 if not pivot else .05) * accel
            cap = math.sqrt(lead**2 + 2*accel*remaining_yaw) - lead
            rate = max(0., sign*velocity[2])
            pending = max(0., sign*history[-1][1][2])
            limit = min(part.peak, 1.22) if not pivot else part.peak
            # Feedback can only brake a forward rotation. Reverse correction
            # belongs to final settling once the measured rotation is over.
            angular = sign * min(max(0., sign*angular), limit, cap, pending + accel*UPDATE_S)
            if rate > cap:
                angular *= max(0., 1. - .4*(rate-cap))
        if zone and self.leg.stage == 'RETURN_TO_START':
            remaining_y = max(0., predicted.y - self.leg.goal.y)
            remaining_x = abs(predicted.x - self.leg.goal.x)
            travel = max(travel, -min(.080, 2.0 * remaining_y))
            correction = clip(correction, min(.076, 1.8 * remaining_x))
            # The two axes coast towards different walls. On a chassis
            # showing amplified response, start slowing both axes before
            # the delayed OPS velocity peaks at the edge of the start box.
            if self.high_response:
                travel = max(travel, -min(.045, 1.35 * remaining_y))
                correction = clip(correction, min(.036, 1.18 * remaining_x))
            if max(remaining_y, remaining_x) < .035:
                # Near the corner a diagonal projection can drive the nearer
                # axis past its target. Brake each wall-normal independently.
                goal = self.leg.goal
                ex, ey = in_body(goal.x-pose.x, goal.y-pose.y, goal.yaw)
                px, py = in_body(goal.x-predicted.x, goal.y-predicted.y, goal.yaw)
                travel = settle_axis(ex, px, 1.35, .006, .0029, .045)
                correction = settle_axis(ey, py, 1.30, .007, .0014, .036)
            if distance(pose, self.leg.goal) > .0035:
                if remaining_y > .0024 and travel < 0.:
                    travel = min(travel, -.006)
                if remaining_x > .0024 and correction:
                    correction = math.copysign(max(abs(correction), .007), correction)
        brake_limited = False
        if part.kind == 'reverse':
            travel = max(-part.peak, min(.10, travel))
        if part.kind in ('line', 'reverse'):
            direction = -1 if part.kind == 'reverse' else 1
            remaining, _ = in_body(part.points[-1].x - predicted.x, part.points[-1].y - predicted.y, ref.yaw)
            brake = math.sqrt(part.final**2 + 2.16 * max(0., direction * remaining))
            if approach:
                # A final straight has no following tangent to absorb coast.
                # Leave a smoother tick in the brake envelope and keep the
                # transverse command within one tick of zero during approach.
                left = max(0., direction * remaining)
                lead = UPDATE_S * .90
                brake = min(brake, math.sqrt(lead**2 + 1.8 * left) - lead)
                correction = clip(correction, .025)
            if index in self.reserves:
                spare = self.reserves[index]
                if self.high_response:
                    travel = clip(travel, .38 if part.length < 1. else .46)
                # Short straights may never have a plateau to measure gain.
                # Keep one additional bus tick in the braking envelope there.
                extra = .05 if part.length < 1. else 0.
                # If OPS confirms a faster plateau, allow for the excess
                # distance over braking and one delayed smoother update.
                excess = self.speed_gain - 1.
                lead = .65 * (BRAKE_DELAY + .07 + max(extra, excess * .8)
                              + min(.14, max(0., excess - .015) * 5.))
                envelope = math.sqrt(lead**2 + 1.30 * max(0., direction * remaining + spare)) - lead
                brake = min(brake, envelope)
            brake_limited = direction * travel > brake
            travel = clip(direction * min(direction * travel, brake), part.peak * lane_scale)
        if holding_pivot or (terminal and part.kind != 'zone'):
            # The profile has finished. Do not feed cruise disturbance
            # compensation or velocity damping back into a parked chassis.
            ex, ey = in_body(ref.x-pose.x, ref.y-pose.y, ref.yaw)
            travel = settle_axis(ex, forward, 2.8, .006, .0016, .040)
            lateral_floor = .0075 if part.kind == 'turn' else .006
            correction = settle_axis(ey, side, 1.8, lateral_floor, .0016, .018)
            angular = settle_axis(wrap(ref.yaw-pose.yaw), yaw_error,
                                        2.8, .012, .003, .080)
        elif terminal:
            if distance(predicted, ref) < .0017:
                travel = correction = 0.
            if abs(yaw_error) < .003:
                angular = 0.
        body_x, body_y = in_body(travel, correction, predicted.yaw - ref.yaw)
        if (self.high_response and spatial and not terminal
                and (part.kind != 'arc' or abs(self.arc_drift) < .005)):
            # One smoother update can cancel the whole lateral command.
            body_y = clip(body_y, .018)
        if part.kind in ('turn', 'zone'):
            body_y /= 1.30
        if shift > .06:
            body_x = clip(body_x, .066)
            # Reserve extra room below the .035 m/s response transition
            # when the preceding straight shows an uncommanded turn.
            # At .25 m/s, .04 rad/m corresponds to the yaw deadband.
            side_limit = .028 if abs(self.turn_bias) > .04 else .032
            body_y = clip(body_y, side_limit)
        # Leave 2% yaw response headroom below the arc command ceiling.
        angular = clip(angular, .98 * ARC_YAW_RATE if self.arc_guard else 2.70)
        if self.arc_guard:
            if part.kind == 'arc':
                # Stay below the lateral gain transition unless the measured
                # motion and slip estimate agree and we are opposing both.
                opposing = (abs(slip) > .012 and abs(velocity[1]) > .006 and
                            body_y*velocity[1] < 0. and body_y*slip < 0.)
                centered = (abs(self.side) < .0016 and abs(slip) < .004 and abs(drift) < .004)
                if centered and abs(body_y) >= .005:
                    # Enforce the deadband in the smoother's body frame.
                    body_y = 0.
                # Above 35 mm/s the drive can amplify a correction by 35%.
                # Bound the delayed lateral pulse to about 50 mm/s even
                # when the external slip ends before the next bus update.
                # At the slow inlet of a tight bend, side velocity can be
                # as large as forward travel. A counter-steer while the
                # previous pulse is in flight must fit one smoother tick.
                side_limit = .037 if opposing else .033
                if part.initial < .09:
                    # Let the first pulse reach the floor before asking for
                    # another above the lateral gain transition. Keep the
                    # sustained correction below it for one response window.
                    if any(.20 <= stamp-t < .40 and abs(u[1]) >= .030 for t, u in history):
                        side_limit = .032
                    if any(0. <= stamp-t < .40 and abs(u[1]) > .022 and u[1]*body_y < 0.
                           for t, u in history):
                        side_limit = .024
                body_y = clip(body_y, side_limit)
                if self.arc_y:
                    # A confirmed outbound slide needs the full next ramp
                    # step. The smoother still applies its own slew limit.
                    step = max(interval, UPDATE_S) if opposing and interval > 0. else interval
                    body_y = self.arc_y + clip(body_y-self.arc_y, .50*step)
            body_x = clip(body_x, math.sqrt(max(0., ARC_SPEED**2 - body_y**2)))
        if recovery_cap < math.inf:
            body_x = clip(body_x, math.sqrt(max(0., recovery_cap**2 - body_y**2)))
        command, limit = allocate((body_x, body_y, angular), history[-1][1])
        if part.kind == 'arc':
            command, constrained = self._bend_command(pose, command)
            self.arc_y = 0. if centered and abs(command[1]) < .005 else command[1]
            if constrained:
                limit = 'arc_clearance'
        self.metrics = dict(part=index, progress_m=progress if not turning else None,
                            shift_fraction=shift_fraction,
                            remaining_yaw_rad=wrap(part.points[-1].yaw-pose.yaw) if turning else None,
                            pending_yaw_rad=wrap(predicted.yaw-pose.yaw) if turning else None,
                            arc_drift_m_s=self.arc_drift, exit_along_m=exit_along,
                            curvature_bias=self.curvature_bias, arc_cap_m_s=self.arc_cap,
                            fraction=progress/part.length, cte_mm=1000*self.side,
                            side_bias=self.side_bias, turn_bias=self.turn_bias, speed_gain=self.speed_gain,
                            predicted_cte_mm=1000*side, heading_error_rad=wrap(measured_ref.yaw - pose.yaw),
                            predicted_heading_error_rad=yaw_error, target_rpm=rpm(command),
                            recovery=self.entry.reason if self.waiting else '',
                            damp_stop=self.damp_stop,
                            damp_tracking=self.damp_tracking, damping=self.damping,
                            high_response=self.high_response, sync_error_mm=sync_error*1000,
                            slow_turn=turning and (scale < 1. or (not pivot and part.peak > 1.22)),
                            limit=limit or ('pivot_settle' if holding_pivot else
                                            'terminal_damping' if terminal and not zone else
                                            'terminal' if terminal else
                                            self.entry.reason if self.waiting else
                                            'brake' if brake_limited else
                                            'arc_reserve' if arc_limited else
                                            'heading_ramp' if heading_limited else
                                            'station_approach' if approach else
                                            'lateral' if lane_scale < 1. else ''))
        if not terminal and not releasing_turn and not holding_pivot:
            # elapsed is an inverse profile coordinate. No clock-based advance.
            reached = part.length - forecast < (.001 if part.final else .002)
            if turning:
                reached = (part.length - forecast < .010 and part.length - progress < .045
                           and distance(predicted, part.points[-1]) < .005)
            elif zone:
                reached = distance(predicted, part.points[-1]) < .0035 and distance(pose, part.points[-1]) < .010
            if reached and not self.waiting:
                self.elapsed = min(self.leg.duration, self.starts[index] + part.duration + 1e-7)
            else:
                self.elapsed = self.starts[index] + max(1e-8, min(local, part.duration - 1e-8))
        return command
