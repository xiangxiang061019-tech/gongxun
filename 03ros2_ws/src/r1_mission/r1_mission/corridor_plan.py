"""Plan on the field's corridor centre lines and check the oriented footprint."""

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count, pairwise, product
import math

from .drive_plan import LATERAL_LIMIT, Pose, distance, in_body, wrap


@dataclass(frozen=True)
class Leg:
    start: Pose
    departure: Pose
    segments: tuple[tuple[Pose, Pose], ...]
    approach: Pose
    goal: Pose

    def poses(self):
        points = [self.start, self.departure]
        for first, last in self.segments:
            points.extend((first, last))
        points.extend((self.approach, self.goal))
        return tuple(p for i, p in enumerate(points) if i == 0 or p != points[i - 1])


class CorridorNetwork:
    def __init__(self, config):
        self.x = self._axes(config["x_m"])
        self.y = self._axes(config["y_m"])
        self.corner_radius = float(config.get("corner_radius_m", 0.0))
        if not 0.0 <= self.corner_radius <= 0.30:
            raise ValueError("corner_radius_m must be between 0 and 0.30 m")
        self.gates = {
            self._point(item["terminal_m"]): self._point(item["lane_m"])
            for item in config["access"]
        }
        if not all(self._on_lane(gate) for gate in self.gates.values()):
            raise ValueError("a station access point is not on a corridor")

    @staticmethod
    def _point(coords):
        x, y = map(float, coords)
        if not all(map(math.isfinite, (x, y))):
            raise ValueError("invalid corridor coordinates")
        return x, y

    @staticmethod
    def _axes(coords):
        values = sorted(set(map(float, coords)))
        if not values or not all(map(math.isfinite, values)):
            raise ValueError("invalid corridor centre lines")
        return tuple(values)

    def _on_lane(self, point):
        x, y = point
        if y in self.y:
            limits = [*self.x, *(p[0] for p in self.gates.values() if p[1] == y)]
            if min(limits) <= x <= max(limits):
                return True
        return (x in self.x and self.y[0] <= y <= self.y[-1])

    def center_axes(self, field):
        """Find the middle of opposing obstacle edges on both cross arms."""
        if len(self.x) != 3 or len(self.y) != 3:
            raise ValueError("OPS centering requires a three-by-three corridor network")

        def middle(axes, crossing, swap=False):
            centers = []
            for side in (0, 2):
                probe = (crossing[1] + crossing[side]) / 2.0
                spans = []
                for x, y, hx, hy in field.boxes:
                    cross, along, cross_half, half = (y, x, hy, hx) if swap else (x, y, hx, hy)
                    if abs(cross - probe) < cross_half:
                        spans.append((along - half, along + half))
                low = max((b for _, b in spans if b <= axes[1]), default=-math.inf)
                high = min((a for a, _ in spans if a >= axes[1]), default=math.inf)
                center = (low + high) / 2.0
                if not math.isfinite(center) or abs(center - axes[1]) > field.resolution:
                    raise ValueError("Opposing yellow-zone edges do not define the configured centerline")
                centers.append(center)
            if abs(centers[0] - centers[1]) > field.resolution:
                raise ValueError("Inconsistent yellow-zone aisle centers")
            # Avoid carrying float32 costmap origin noise into the path.
            return round(sum(centers) / 2.0, 6)

        return middle(self.x, self.y, True), middle(self.y, self.x)

    def _access(self, pose, recover):
        if pose[:2] in self.gates:
            return (Pose(*self.gates[pose[:2]], pose.yaw),)
        if recover:
            near_gate = min(
                (
                    (math.hypot(pose.x - tx, pose.y - ty), gate)
                    for (tx, ty), gate in self.gates.items()
                    if math.hypot(pose.x - tx, pose.y - ty) <= 0.015
                ),
                default=None,
            )
            if near_gate is not None:
                return (Pose(*near_gate[1], pose.yaw),)
        if self._on_lane(pose[:2]):
            return (pose,)
        if not recover:
            return ()
        # Attach a stopped, displaced robot to a nearby centre line. The
        # bounded short approach still goes through the measured lateral guard.
        options = {(pose.x, y) for y in self.y} | {(x, pose.y) for x in self.x}
        return tuple(sorted(
            (Pose(*point, pose.yaw) for point in options if self._on_lane(point)
             and distance(pose, Pose(*point, pose.yaw)) <= LATERAL_LIMIT - 0.009),
            key=lambda candidate: (distance(pose, candidate), candidate),
        ))

    def access_points(self, field, start, goal, *, recover=False, spent_lateral=0.0):
        for departure in self._access(start, recover):
            _, side = in_body(departure.x - start.x, departure.y - start.y, start.yaw)
            if abs(side) > max(0.0, LATERAL_LIMIT - 0.008 - spent_lateral) + 1e-6:
                continue
            if not field.permits(start, departure):
                continue
            for approach in self._access(goal, False):
                if field.permits(approach, goal):
                    yield departure, approach

    def preference_mask(self, width, height, resolution, x0, y0):
        """Give lane centres lower planning cost without creating obstacles."""
        # Match Nav2 worldToMap. A single preferred cell prevents 5 mm
        # side trips between the two sides of a line on a cell boundary.
        def col(x):
            return math.floor((x - x0) / resolution)

        def row(y):
            return math.floor((y - y0) / resolution)

        gates = tuple(self.gates.values())
        first_col = col(min(*self.x, *(point[0] for point in gates)))
        last_col = col(max(*self.x, *(point[0] for point in gates)))
        first_row, last_row = row(self.y[0]), row(self.y[-1])
        columns = {col(x) for x in self.x}
        rows = {row(y) for y in self.y}
        return bytes(
            0 if ((i in columns and first_row <= j <= last_row)
                  or (j in rows and first_col <= i <= last_col))
            else 99
            for j in range(height) for i in range(width)
        )

    def _graph(self, departure, approach):
        nodes = set(product(self.x, self.y)) | set(self.gates.values())
        nodes.update((departure[:2], approach[:2]))
        links = {p: [] for p in nodes}
        for axis, tracks in ((0, self.y), (1, self.x)):
            for track in tracks:
                line = sorted(p for p in nodes if p[1 - axis] == track)
                for a, b in pairwise(line):
                    links[a].append(b)
                    links[b].append(a)
        return links

    def _main_segments(self, field, departure, approach):
        links = self._graph(departure, approach)
        order = count()
        queue = [(0.0, next(order), departure, ())]
        best = {departure: 0.0}
        finish = math.inf
        result = None
        checked = {}
        while queue:
            cost, _, current, path = heappop(queue)
            if cost >= finish:
                break
            if cost > best[current]:
                continue
            if current[:2] == approach[:2] and field.permits(current, approach):
                total = cost + 0.12 * abs(wrap(approach.yaw - current.yaw))
                if total < finish:
                    finish, result = total, path
            for point in links[current[:2]]:
                heading = math.atan2(point[1] - current.y, point[0] - current.x)
                first, last = Pose(*current[:2], heading), Pose(*point, heading)
                turn = abs(wrap(heading - current.yaw))
                if (first, last) not in checked:
                    checked[first, last] = field.permits(first, last, 0.012)
                if not checked[first, last] or not field.permits(current, first):
                    continue
                # Prefer the central cross when two routes are similar in
                # length. This is a tie preference, not a shortcut off a lane.
                middle = (first.x == last.x == self.x[len(self.x) // 2]
                          or first.y == last.y == self.y[len(self.y) // 2])
                candidate = cost + distance(first, last) * (1.0 if middle else 1.04) + 0.12 * turn
                if candidate >= best.get(last, math.inf) - 1e-9:
                    continue
                best[last] = candidate
                if path and path[-1][1] == first:
                    segments = (*path[:-1], (path[-1][0], last))
                else:
                    segments = (*path, (first, last))
                heappush(queue, (candidate, next(order), last, segments))
        return result

    def plan(self, field, start, goal, *, recover=False, spent_lateral=0.0):
        for departure, approach in self.access_points(
            field, start, goal, recover=recover, spent_lateral=spent_lateral
        ):
            segments = self._main_segments(field, departure, approach)
            if segments is not None:
                return Leg(start, departure, segments, approach, goal)
        return None
