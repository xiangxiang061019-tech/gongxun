"""Connect checked lattice straights with tangent arcs for one FollowPath goal."""

from dataclasses import dataclass
from itertools import pairwise
import math

from .drive_plan import Pose, distance, wrap


CORNER_CLEARANCE = 0.025
MIN_RADIUS = 0.12


@dataclass(frozen=True)
class DrivingTrack:
    poses: tuple[Pose, ...]
    arc_count: int = 0
    departure: tuple[int, int] | None = None  # end of inward shift, end of bend
    arc_spans: tuple[tuple[int, int], ...] = ()  # inclusive tangent point indices


def _straight(start, end):
    n = max(1, math.ceil(distance(start, end) / 0.020))
    return tuple(
        Pose(start.x + (end.x - start.x) * i / n,
             start.y + (end.y - start.y) * i / n, start.yaw)
        for i in range(1, n)
    ) + (end,)


def _fillet(field, incoming, outgoing, max_radius):
    start, corner = incoming
    join, end = outgoing
    turn = wrap(join.yaw - corner.yaw)
    if distance(corner, join) > 1e-6 or abs(abs(turn) - math.pi / 2) > 1e-5:
        return ()
    tangent = math.tan(abs(turn) / 2)
    # A line shared by two fillets always keeps some straight length.
    radius = min(max_radius, 0.48 * min(distance(start, corner), distance(join, end)) / tangent)
    turn_sign = math.copysign(1.0, turn)
    while radius >= MIN_RADIUS - 1e-7:
        lead = radius * tangent
        x = corner.x - lead * math.cos(corner.yaw)
        y = corner.y - lead * math.sin(corner.yaw)
        cx = x - turn_sign * radius * math.sin(corner.yaw)
        cy = y + turn_sign * radius * math.cos(corner.yaw)
        n = math.ceil(max(radius * abs(turn) / 0.020, abs(turn) / math.radians(5)))
        poses = tuple(
            Pose(cx + turn_sign * radius * math.sin(theta),
                 cy - turn_sign * radius * math.cos(theta), wrap(theta))
            for i in range(n + 1)
            for theta in (corner.yaw + turn * i / n,)
        )
        if all(field.permits(a, b, CORNER_CLEARANCE) for a, b in pairwise(poses)):
            return poses
        radius -= 0.02
    return ()


def round_tracks(field, segments, radius):
    if not segments:
        return ()
    tracks = []
    current = [segments[0][0]]
    spans = []
    for index, (_, end) in enumerate(segments):
        arc = (
            _fillet(field, segments[index], segments[index + 1], radius)
            if radius and index + 1 < len(segments) else ()
        )
        if arc:
            current.extend(_straight(current[-1], arc[0]))
            entry = len(current) - 1
            current.extend(arc[1:])
            spans.append((entry, len(current) - 1))
        else:
            current.extend(_straight(current[-1], end))
            tracks.append(DrivingTrack(tuple(current), len(spans), arc_spans=tuple(spans)))
            if index + 1 < len(segments):
                current = [segments[index + 1][0]]
                spans = []
    return tuple(tracks)


def round_departure(field, start, track, max_radius):
    """Blend the short inward move and the first turn into a single track."""
    first = track.poses[0]
    turn = wrap(first.yaw - start.yaw)
    if abs(abs(turn) - math.pi / 2) > 1e-5:
        return None
    fx, fy = math.cos(start.yaw), math.sin(start.yaw)
    tx, ty = math.cos(first.yaw), math.sin(first.yaw)
    lane_forward = (first.x - start.x) * fx + (first.y - start.y) * fy
    radius = min(max_radius, 0.14, lane_forward - 0.045)
    if radius < MIN_RADIUS:
        return None

    # Just enough room to swing a 280 mm chassis past the outside boundary.
    shift = 0.055
    run = lane_forward - radius
    n = math.ceil(math.hypot(run, 2 * shift) / 0.007)
    prefix = []
    for i in range(n + 1):
        t = i / n
        offset = shift * t**3 * (10 - 15 * t + 6 * t * t)
        prefix.append(Pose(start.x + fx * run * t + tx * offset,
                           start.y + fy * run * t + ty * offset, start.yaw))

    # The arc rejoins the Lattice straight after its original turn-in point.
    # Do not replace any segment beyond the first straight.
    reach = shift + radius - ((first.x - start.x) * tx + (first.y - start.y) * ty)
    if reach <= 0.0:
        return None
    merge = Pose(first.x + reach * tx, first.y + reach * ty, first.yaw)
    for index, point in enumerate(track.poses[1:], start=1):
        if abs(wrap(point.yaw - first.yaw)) > 1e-5:
            return None
        ahead = (point.x - merge.x) * tx + (point.y - merge.y) * ty
        if ahead >= 0.005:
            break
    else:
        return None

    def eased_turn(t):
        return t - math.sin(math.tau * t) / math.tau

    # Integrate the tangent directions. Curvature is zero at both ends, so
    # the drive does not have to step the angular velocity at the joins.
    begin = prefix[-1]
    n = 48
    angles = [math.pi / 2 * eased_turn((i + 0.5) / n) for i in range(n)]
    step = radius / sum(math.cos(angle) for angle in angles)
    arc = [begin]
    for i, angle in enumerate(angles[:-1], start=1):
        previous = arc[-1]
        forward, sideways = step * math.cos(angle), step * math.sin(angle)
        arc.append(Pose(previous.x + forward * fx + sideways * tx,
                        previous.y + forward * fy + sideways * ty,
                        wrap(start.yaw + turn * eased_turn(i / n))))
    arc.append(merge)
    if not all(field.permits(a, b, CORNER_CLEARANCE) for a, b in pairwise(arc)):
        return None
    points = (*prefix, *arc[1:], *track.poses[index:])
    if not all(field.permits(a, b) for a, b in pairwise(points)):
        return None
    return DrivingTrack(points, track.arc_count + 1, (len(prefix) - 1, len(prefix) + len(arc) - 2))
