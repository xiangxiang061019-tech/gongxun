"""Adapt logistics-car's map, four-neighbour A* and TEB-lite to this car.

The reference files in reference_planner are kept byte-for-byte. This adapter
owns the 300 mm footprint, conservative timing and continuous safety checks.
"""
import math
from dataclasses import replace
from reference_planner.map_config import make_default_map
from reference_planner.grid import build_blocked_grid, grid_to_world, world_to_grid
from reference_planner.astar import astar
from reference_planner.planner import _simplify_path, _align_path_endpoints
from reference_planner.heading import select_translation_yaw
from reference_planner.trajectory import TebLiteConfig, generate_teb_lite_trajectory
from reference_planner.trajectory_transfer import TrajectorySample, encode_sample

MAP_FRAME = "logistics-reference-xy-v1"
MAX_SPEED = 120.0
MAX_ACCEL = 100.0
MAX_YAW_SPEED = 30.0
MAX_YAW_ACCEL = 60.0
_GRID_CACHE = {}


def reference_map(closures=()):
    result = make_default_map()
    result.config = replace(result.config, grid_mm=25, robot_width_mm=300,
                            robot_length_mm=300, safety_margin_mm=20)
    result.closures = list(closures)
    return result


def wrap(angle):
    return (angle + 180.0) % 360.0 - 180.0


def reference_pose_path(checker, start, goal, closures=()):
    """Reference XY search followed by heading selection and body sweep checks.

    Reject an XY solution if its turns do not fit the real car. The caller's
    heading-aware search is then the constrained fallback on the SAME map.
    """
    plan_map = reference_map(closures)
    key = tuple((r.x_min_mm, r.y_min_mm, r.x_max_mm, r.y_max_mm)
                for r in plan_map.all_blocking_rects())
    if key not in _GRID_CACHE:
        if len(_GRID_CACHE) > 8:
            _GRID_CACHE.clear()
        _GRID_CACHE[key] = build_blocked_grid(plan_map)
    blocked = _GRID_CACHE[key]

    def terminal(point):
        base = world_to_grid(plan_map, point)
        candidates = []
        # A valid exact endpoint may round into a blocked cell. Search nearby
        # FREE cells, and validate the entire connector to the exact endpoint.
        for dx in range(-3, 4):
            for dy in range(-3, 4):
                cell = base[0] + dx, base[1] + dy
                if not (0 <= cell[0] < 96 and 0 <= cell[1] < 96) or cell in blocked:
                    continue
                xy = grid_to_world(plan_map, cell)
                if checker.segment_clear(point, xy, start[2]):
                    candidates.append((math.dist(point[:2], xy), cell))
        return min(candidates)[1] if candidates else None

    first, last = terminal(start), terminal(goal)
    if first is None or last is None:
        return None
    raw = astar(plan_map, first, last, blocked)
    if not raw:
        return None
    path = _simplify_path([grid_to_world(plan_map, p) for p in raw])
    path = _align_path_endpoints(path, start[:2], goal[:2]) if len(path) > 1 else [start[:2], goal[:2]]
    out = [start]
    for endpoint in path[1:]:
        previous = out[-1]
        dx, dy = endpoint[0] - previous[0], endpoint[1] - previous[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            continue
        requested = math.degrees(math.atan2(dy, dx))
        # Choose forward/reverse before selecting a cardinal chassis heading.
        requested = min((requested, wrap(requested + 180.0)),
                        key=lambda a: abs(wrap(a - previous[2])))
        heading = select_translation_yaw(requested, previous[2], distance_mm=distance)
        lateral = abs(-math.sin(math.radians(heading))*dx + math.cos(math.radians(heading))*dy)
        if lateral > 100.0 + 1e-6:
            return None
        if abs(wrap(heading - previous[2])) > 1e-5:
            if not checker.can_rotate_robot(*previous[:2]):
                return None
            out.append((*previous[:2], heading))
        if not checker.segment_clear(previous, endpoint, heading):
            return None
        out.append((*endpoint, heading))
    if abs(wrap(goal[2] - out[-1][2])) > 1e-5:
        if not checker.can_rotate_robot(*goal[:2]):
            return None
        out.append(goal)
    return out


def _point_at(path, distance):
    for a, b in zip(path, path[1:]):
        length = math.dist(a, b)
        if length > 1e-9 and distance <= length:
            ratio = max(0.0, distance / length)
            return (a[0] + ratio*(b[0]-a[0]), a[1] + ratio*(b[1]-a[1]))
        distance -= length
    return path[-1]


def local_trajectory(start, goal, *, checker=None, to_ops=None):
    """Eight reference TEB-lite nodes, retimed to zero-speed endpoints.

    The reference's fixed 1 s horizon can be infeasible for a long leg.
    Quintic timing enforces this car's linear/angular speed and acceleration
    bounds. Each segment remains inside the globally checked corridor.
    """
    length = math.dist(start[:2], goal[:2])
    delta = wrap(goal[2] - start[2])
    if length > 1e-6 and abs(delta) > 1e-5:
        raise ValueError("Translation and in-place rotation must be separate")
    if checker:
        if length > 1e-6 and not checker.segment_clear(start,goal,start[2]):
            raise ValueError("Local translation crosses an obstacle")
        if abs(delta)>1e-5 and not checker.can_rotate_robot(*start[:2]):
            raise ValueError("Insufficient clearance for local rotation")
    duration = max(0.6, 1.875*length/MAX_SPEED,
                   math.sqrt(5.78*length/MAX_ACCEL),
                   1.875*abs(delta)/MAX_YAW_SPEED,
                   math.sqrt(5.78*abs(delta)/MAX_YAW_ACCEL))
    duration_ms = math.ceil(duration*1000.0)
    duration = duration_ms/1000.0
    if length > 1e-6:
        nodes = generate_teb_lite_trajectory(
            [start[:2], goal[:2]], start_yaw_deg=start[2],
            config=TebLiteConfig(node_count=8, horizon_ms=duration_ms,
                                 max_speed_mm_s=MAX_SPEED, hold_heading=True),
            is_state_valid=(lambda p: checker.can_place_robot(*p, start[2])) if checker else None)
        path = [(p.x_mm, p.y_mm) for p in nodes]
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    else:
        path = [start[:2], goal[:2]]
    samples = []
    for i in range(8):
        u = i/7.0
        blend = 10*u**3 - 15*u**4 + 6*u**5
        slope = (30*u*u - 60*u**3 + 30*u**4)/duration
        x, y = _point_at(path, length*blend)
        heading = start[2] + delta*blend
        vx, vy = ((goal[0]-start[0])*slope, (goal[1]-start[1])*slope)
        yaw_rate = delta*slope
        if checker and not checker.can_place_robot(x, y, heading):
            raise ValueError("Local trajectory body crosses a map boundary")
        if to_ops:
            ox, oy, a = to_ops(x, y, heading)
            nx, ny, _ = to_ops(x+vx, y+vy, heading)
            _, _, na = to_ops(x, y, heading+yaw_rate*0.001)
            x, y, vx, vy = ox, oy, nx-ox, ny-oy
            yaw_rate = wrap(na-a)*1000.0
            heading = a
        samples.append(TrajectorySample(round(duration_ms*u), x, y, heading,
                                         vx, vy, math.radians(yaw_rate)*1000.0))
    if checker:
        for a, b in zip(samples, samples[1:]):
            # Map sweep is checked before coordinate conversion below by the
            # caller's global segment/rotation checks; samples are also gated.
            if not all(math.isfinite(v) for v in (a.x_mm, a.y_mm, b.x_mm, b.y_mm)):
                raise ValueError("Invalid trajectory coordinate")
    return samples


def local_wire(start, goal, *, checker=None, to_ops=None):
    return [encode_sample(s) for s in local_trajectory(start, goal, checker=checker, to_ops=to_ops)]
