"""Checked curves between a corner start zone and the QR-side lane."""
from dataclasses import dataclass
from math import atan2, ceil, degrees, hypot

from .nav_map import Pose, wrap
from .nav_teb import arc, optimize, quantize, valid_band


@dataclass(frozen=True, slots=True)
class DockCurve:
    poses: tuple[Pose, ...]
    speeds: tuple[int, ...]
    direction: int
    optimized: bool


def dock_curve(field, start, speed):
    """Leave the flush dock with fixed yaw before steering into the lane."""
    qr_x, qr_y = field.destinations["二维码区前"]
    inward_x = 1 if qr_x > start.x else -1
    inward_y = 1 if qr_y > start.y else -1
    horizontal = abs(qr_x - start.x) > abs(qr_y - start.y)
    gear = inward_y  # The dock heading is +Y, so the upper docks initially reverse.
    radius = 100
    entry_y = qr_y - inward_y * radius if horizontal else start.y + inward_y * 100
    entry = Pose(start.x + inward_x * 100, entry_y, start.yaw)

    # Shift in both axes while yaw stays fixed. The shift tapers to zero lateral
    # speed at the tangent and is capped below the lower controller's 20 mm/s.
    lead = [start]
    speeds = []
    count = ceil(hypot(entry.x - start.x, entry.y - start.y) / 20)
    for i in range(1, count + 1):
        t = i / count
        pose = quantize(Pose(start.x + (entry.x - start.x) * t * (2 - t),
                             start.y + (entry.y - start.y) * t, start.yaw))
        lateral = abs(pose.x - lead[-1].x)
        distance = hypot(lateral, pose.y - lead[-1].y)
        speeds.append(int(min(speed, 120, 45 * distance / max(1, lateral))))
        lead.append(pose)

    turn_speed = min(speed, 120)
    if horizontal:
        corner = Pose(entry.x, qr_y, entry.yaw)
        turn_end = Pose(entry.x + inward_x * radius, qr_y, (-inward_x * gear * 90) % 360)
        seed = arc(entry, corner, turn_end, radius)
        if not valid_band(field, [*lead, *seed[1:]]):
            return None
        band, limits, optimized = optimize(field, seed, turn_speed, reverse=gear < 0)
        continuation = Pose(turn_end.x + inward_x * 50, turn_end.y, turn_end.yaw)
    else:
        # Parallel to the start heading: shift toward the QR lane with a
        # tangent at each end. Follow the tangent in forward or reverse gear.
        offset_x, offset_y = qr_x - entry.x, inward_y * 350
        band = [entry]
        samples = ceil(hypot(offset_x, offset_y) / 20)
        for i in range(1, samples + 1):
            t = i / samples
            yaw = degrees(atan2(-gear * offset_x * 6 * t * (1 - t), gear * offset_y))
            band.append(Pose(entry.x + offset_x * t*t * (3 - 2*t), entry.y + offset_y * t, yaw))
        if not valid_band(field, [*lead, *band[1:]]):
            return None
        band, limits, optimized = optimize(field, band, min(turn_speed, 110), reverse=gear < 0)
        continuation = Pose(qr_x, entry.y + offset_y + inward_y * 50, start.yaw)

    poses = tuple(quantize(p) for p in [*lead, *band[1:], continuation])
    if not valid_band(field, poses):
        return None
    speeds.extend(max(5, round(limit)) for limit in limits)
    speeds.append(turn_speed)
    return DockCurve(poses, tuple(speeds), gear, bool(optimized))
