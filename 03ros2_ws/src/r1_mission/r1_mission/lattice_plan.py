"""Validate and compact the straight and turning actions returned by Smac."""

from dataclasses import dataclass
from itertools import pairwise
import math

from .drive_plan import Pose, distance, in_body, wrap
from .rounded_track import DrivingTrack, round_departure, round_tracks


LATTICE_RESOLUTION = 0.005


@dataclass(frozen=True)
class LatticeLeg:
    start: Pose
    departure: Pose
    tracks: tuple[DrivingTrack, ...]
    approach: Pose
    goal: Pose
    alignment: tuple[Pose, ...]
    center_axes: tuple[float, float] | None = None

    def poses(self):
        points = [self.start]
        if not self.tracks or self.tracks[0].departure is None:
            points.append(self.departure)
        for track in self.tracks:
            points.extend(track.poses)
        points.append(self.approach)
        points.extend(self.alignment)
        return tuple(p for i, p in enumerate(points) if i == 0 or p != points[i - 1])


def _station_alignment(field, approach, goal):
    if approach == goal:
        return ()
    forward, lateral = in_body(goal.x - approach.x, goal.y - approach.y, approach.yaw)
    if abs(forward) >= 0.15 and abs(lateral) >= 0.02:
        # The two start zones need both a long retreat and a short side step.
        # Keep the initial 0.16 m longitudinal so OPS can observe forward
        # travel between the lane correction and the final side step.
        run = forward - math.copysign(0.04, forward)
        staging = Pose(approach.x + run * math.cos(approach.yaw),
                       approach.y + run * math.sin(approach.yaw), approach.yaw)
        if field.permits(approach, staging) and field.permits(staging, goal):
            return staging, goal
    return (goal,)


def checked_leg(
    field, start, departure, approach, goal, points, *, radius=0.0, lattice_departure=None,
    round_start=False, center_axes=None,
):
    if not points or any(not all(map(math.isfinite, point)) for point in points):
        raise ValueError("Lattice returned no valid poses")
    for requested, actual in ((lattice_departure or departure, points[0]), (approach, points[-1])):
        if distance(requested, actual) > LATTICE_RESOLUTION or (
            abs(wrap(requested.yaw - actual.yaw)) > 1e-5
        ):
            raise ValueError("Lattice did not reach the requested position and heading")

    moves = []
    for a, b in pairwise(points):
        if distance(a, b) <= 1e-6:
            continue
        forward, sideways = in_body(b.x - a.x, b.y - a.y, a.yaw)
        if forward <= 0 or abs(sideways) > 1e-6 or abs(wrap(a.yaw - b.yaw)) > 1e-6:
            raise ValueError(f"Lattice returned a non-forward main segment: {a} -> {b}")
        if moves and moves[-1][1] == a:
            moves[-1] = moves[-1][0], b
        else:
            moves.append((a, b))

    if center_axes is not None:
        # Smac centers are displaced by half a cell; move the shared corner
        # on both legs together so the fillet remains tangent to both lines.
        def center(pose):
            x, y, yaw = pose
            cx, cy = center_axes
            return Pose(cx if abs(x - cx) <= LATTICE_RESOLUTION else x,
                        cy if abs(y - cy) <= LATTICE_RESOLUTION else y, yaw)

        moved = [(center(a), center(b)) for a, b in moves]
        moves = []
        for a, b in moved:
            forward, side = in_body(b.x - a.x, b.y - a.y, a.yaw)
            if abs(side) > 1e-6 or forward < -1e-6:
                raise ValueError("Centering does not preserve straight lattice geometry")
            if forward > 1e-6:
                moves.append((a, b))

    tracks = round_tracks(field, moves, radius)
    if round_start and tracks and radius:
        rounded = round_departure(field, start, tracks[0], radius)
        if rounded is not None:
            tracks = (rounded, *tracks[1:])
    leg = LatticeLeg(start, departure, tracks, approach, goal,
                     _station_alignment(field, approach, goal), center_axes)
    if any(not field.permits(a, b) for a, b in pairwise(leg.poses())):
        raise ValueError("Lattice path does not leave enough clearance for the chassis")
    if center_axes is not None:
        # A rejected fillet leaves two tracks separated by a stopped pivot.
        for a, b in pairwise(tracks):
            if not field.permits(a.poses[-1], b.poses[0], 0.025):
                raise ValueError("No safe circular arc or stopped turn at corridor junction")
    return leg
