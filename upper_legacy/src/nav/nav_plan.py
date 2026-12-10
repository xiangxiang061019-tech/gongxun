"""A* plus timed elastic band, with one uploaded route representation."""
from dataclasses import dataclass, replace
from math import ceil, cos, hypot, radians, sin

from .nav_astar import search
from .nav_dock import dock_curve
from .nav_map import GRID, Pose, lerp, wrap
from .nav_teb import arc, optimize, quantize, valid_band

MAX_POINTS = 512
MAX_SPEED = 450


@dataclass(frozen=True, slots=True)
class Node:
    pose: Pose
    speed: int
    stop: bool
    dwell: bool = False


@dataclass(frozen=True, slots=True)
class Plan:
    grid_path: tuple[Pose, ...]
    points: tuple[Node, ...]
    rounded: int
    optimized: int
    pivots: int
    distance: float
    goal_indices: tuple[int, ...]  # Last point of each leg, indexed in points.


def _length(a, b):
    return hypot(b.x-a.x, b.y-a.y)


def _direction(a,b):
    theta = radians(a.yaw)
    forward = -(b.x-a.x)*sin(theta)+(b.y-a.y)*cos(theta)
    left = -(b.x-a.x)*cos(theta)-(b.y-a.y)*sin(theta)
    if abs(left) > abs(forward):
        return 2 if left > 0 else -2
    return 1 if forward > 0 else -1


def _edges(states):
    """Coalesce equal-heading, equal-direction straight steps."""
    runs = []
    for a,b in zip(states,states[1:]):
        sign = _direction(a,b) if _length(a,b)>0 else 0
        if sign and runs and runs[-1][2] == sign and runs[-1][0].yaw == a.yaw:
            runs[-1] = (runs[-1][0],b,sign)
        else:
            runs.append((a,b,sign))
    # A lattice path can represent one in-place reversal as several 90-degree
    # pivots.  Within a leg those are one continuous rotation; merge them here.
    merged = []
    for a,b,sign in runs:
        if (sign == 0 and merged and merged[-1][2] == 0 and
                _length(merged[-1][0], a) < 0.5 and
                _length(a, b) < 0.5 and
                abs(wrap(b.yaw - merged[-1][0].yaw)) <= 180.1):
            merged[-1] = (merged[-1][0], b, 0)
        else:
            merged.append((a,b,sign))
    return merged


def plan(field, start, destinations, speed=350, *, straight_step_mm=42.0, round_dock=False):
    if not 20 <= speed <= MAX_SPEED:
        raise ValueError("规划限速应在 20–450 mm/s")
    if not destinations:
        raise ValueError("请先在地图上选择目标点")
    if not field.fits(start):
        raise ValueError("起点无法容纳车身，请检查启停区与障碍")
    points = [Node(quantize(start), 0, True)]
    goal_indices = []
    debug_path = [start]
    rounded = optimized = pivots = 0
    dock = dock_curve(field, start, speed) if round_dock else None

    def mark_stop():
        points[-1] = replace(points[-1], stop=True)

    def translation(end, v):
        begin = points[-1].pose
        end = quantize(end)
        if end == begin:
            return
        n = max(1, ceil(_length(begin,end)/straight_step_mm))
        for i in range(1,n+1):
            points.append(Node(quantize(lerp(begin,end,i/n)), int(max(5,round(v))), False))

    def append_dock(reverse=False):
        nonlocal rounded, optimized
        poses, speeds = dock.poses, dock.speeds
        if reverse:
            poses, speeds = poses[::-1], speeds[::-1]
        points.extend(Node(p, v, False) for p, v in zip(poses[1:], speeds))
        rounded += 1
        optimized += int(dock.optimized)

    for leg, destination in enumerate(destinations):
        goal = destination[:2]
        heading = destination[2] if len(destination)==3 else None
        leaving = dock is not None and leg == 0
        arriving = (dock is not None and not leaving and leg == len(destinations)-1
                    and goal == (start.x, start.y) and heading == round(start.yaw/90) % 4)
        if leaving or arriving:
            join = dock.poses[-1]
            leg_start = join if leaving else points[-1].pose
            leg_goal = (join.x, join.y) if arriving else goal
            leg_heading = round(join.yaw/90) % 4 if arriving else heading
            try:
                states = search(field, leg_start, leg_goal, leg_heading)
            except ValueError:
                leaving = arriving = False
                states = search(field, points[-1].pose, goal, heading)
        else:
            states = search(field, points[-1].pose, goal, heading)
        if leaving:
            append_dock()
            debug_path.extend(dock.poses[1:])
        if _length(points[-1].pose, states[0]) > 0.01:
            raise ValueError("上段终点没有落在规划栅格上")
        debug_path.extend(states[1:])
        runs = _edges(states)
        corners = {}
        for i in range(1,len(runs)-1):
            a,b,first = runs[i-1]
            p,q,spin = runs[i]
            c,d,last = runs[i+1]
            if spin or abs(first) != 1 or first != last or abs(abs(wrap(q.yaw-p.yaw))-90) > 0.1:
                continue
            max_r = min(_length(a,b), _length(c,d))*0.49
            for radius in (200,175,150,125,100,75,50):
                if radius>max_r:
                    continue
                seed = arc(a,p,d,radius)
                # Require continuous space in both the arc and its joins.
                if not valid_band(field, [a,*seed,d]):
                    continue
                local_speed = min(speed if first>0 else 250, 350)
                band, speeds, used = optimize(field, seed, local_speed, reverse=first<0)
                corners[i] = band,speeds
                rounded += 1
                optimized += int(used)
                break
        for i,(a,b,sign) in enumerate(runs):
            if i in corners:
                band,speeds = corners[i]
                for p,v in zip(band[1:], speeds):
                    points.append(Node(quantize(p),max(5, round(v)), False))
            elif not sign:
                mark_stop()
                points.append(Node(quantize(b), 0, True))
                pivots += 1
            else:
                end = corners[i+1][0][0] if i+1 in corners else b
                translation(end, min(speed, 300 if abs(sign)==2 else 250) if sign!=1 else speed)
        if arriving:
            append_dock(reverse=True)
            debug_path.extend(dock.poses[-2::-1])
        if runs or leaving or arriving:
            mark_stop()
        points[-1] = replace(points[-1], stop=True, dwell=True)
        goal_indices.append(len(points)-1)
    if len(points)<2:
        raise ValueError("目标与起点重合，请选择其它目标")
    if len(points)>MAX_POINTS:
        if dock is not None:
            return plan(field, start, destinations, speed, straight_step_mm=straight_step_mm)
        raise ValueError(f"路线含 {len(points)} 个点，超过 {MAX_POINTS}，请减少停靠点")
    for a,b in zip(points,points[1:]):
        delta = abs(wrap(b.pose.yaw-a.pose.yaw))
        distance = _length(a.pose,b.pose)
        if (not field.sweep(a.pose,b.pose) or distance > 65 or
                (distance == 0 and (b.speed != 0 or not 0 < delta <= 180.1)) or
                (distance and (delta>30 or b.speed<5))):
            raise ValueError("路径平滑或取整后越界，请调整障碍或目标")
    return Plan(tuple(debug_path),tuple(points),rounded,optimized,pivots,
                sum(_length(a.pose,b.pose) for a,b in zip(points,points[1:])),tuple(goal_indices))
