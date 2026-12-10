from __future__ import annotations

from dataclasses import dataclass, field
from math import hypot, isfinite, sin, cos, radians
from typing import Optional

from .planner_config import (
    MAP_CHANNEL_CLOSURE_LENGTH_MM,
    MAP_CHANNEL_WIDTH_MM,
    MAP_GRID_MM,
    MAP_HEIGHT_MM,
    MAP_ROBOT_LENGTH_MM,
    MAP_ROBOT_WIDTH_MM,
    MAP_SAFETY_MARGIN_MM,
    MAP_WIDTH_MM,
)


@dataclass(frozen=True)
class MapConfig:
    width_mm: int = MAP_WIDTH_MM
    height_mm: int = MAP_HEIGHT_MM
    grid_mm: int = MAP_GRID_MM
    robot_width_mm: int = MAP_ROBOT_WIDTH_MM
    robot_length_mm: int = MAP_ROBOT_LENGTH_MM
    safety_margin_mm: int = MAP_SAFETY_MARGIN_MM
    channel_width_mm: int = MAP_CHANNEL_WIDTH_MM
    channel_closure_length_mm: int = MAP_CHANNEL_CLOSURE_LENGTH_MM


@dataclass(frozen=True)
class Rect:
    x_min_mm: float
    y_min_mm: float
    x_max_mm: float
    y_max_mm: float

    def __post_init__(self) -> None:
        if self.x_min_mm > self.x_max_mm or self.y_min_mm > self.y_max_mm:
            raise ValueError("rectangle minimum must not exceed maximum")

    def contains(self, point_mm: tuple[float, float]) -> bool:
        x_mm, y_mm = point_mm
        return (self.x_min_mm <= x_mm <= self.x_max_mm and
                self.y_min_mm <= y_mm <= self.y_max_mm)

    def intersects(self, other: "Rect") -> bool:
        return not (
            self.x_max_mm < other.x_min_mm or
            other.x_max_mm < self.x_min_mm or
            self.y_max_mm < other.y_min_mm or
            other.y_max_mm < self.y_min_mm
        )


@dataclass(frozen=True)
class Semicircle:
    center_mm: tuple[float, float]
    radius_mm: float
    inward_side: str = "left"

    def __post_init__(self) -> None:
        if self.radius_mm <= 0.0:
            raise ValueError("semicircle radius must be positive")
        if self.inward_side not in {"left", "right", "up", "down"}:
            raise ValueError("unsupported semicircle direction")

    def contains(self, point_mm: tuple[float, float]) -> bool:
        dx = point_mm[0] - self.center_mm[0]
        dy = point_mm[1] - self.center_mm[1]
        if dx * dx + dy * dy > self.radius_mm * self.radius_mm:
            return False
        if self.inward_side == "left":
            return dx <= 0.0
        if self.inward_side == "right":
            return dx >= 0.0
        if self.inward_side == "up":
            return dy >= 0.0
        return dy <= 0.0


@dataclass(frozen=True)
class Channel:
    channel_id: str
    rect: Rect
    orientation: str


@dataclass(frozen=True)
class ChannelClosure:
    channel_id: str
    center_mm: tuple[float, float]
    barrier: Rect


@dataclass
class PlannerMap:
    config: MapConfig
    forbidden_rects: list[Rect] = field(default_factory=list)
    station_regions: dict[str, Rect] = field(default_factory=dict)
    channels: list[Channel] = field(default_factory=list)
    labels: dict[str, str] = field(default_factory=dict)
    ring_centers: dict[str, list[tuple[float, float]]] = field(default_factory=dict)
    semicircle_regions: dict[str, Semicircle] = field(default_factory=dict)
    closures: list[ChannelClosure] = field(default_factory=list)

    def within_bounds(self, point_mm: tuple[float, float]) -> bool:
        x_mm, y_mm = point_mm
        return (0.0 <= x_mm <= self.config.width_mm and
                0.0 <= y_mm <= self.config.height_mm)

    def point_in_forbidden_area(self, point_mm: tuple[float, float]) -> bool:
        return any(rect.contains(point_mm) for rect in self.forbidden_rects)

    def point_in_station_region(self, point_mm: tuple[float, float]) -> bool:
        return (
            any(rect.contains(point_mm) for rect in self.station_regions.values()) or
            any(region.contains(point_mm) for region in self.semicircle_regions.values())
        )

    def robot_footprint(self, center_mm: tuple[float, float]) -> Rect:
        """Return the axis-aligned 270 mm x 260 mm chassis footprint."""
        half_width = self.config.robot_width_mm / 2.0
        half_length = self.config.robot_length_mm / 2.0
        return Rect(
            center_mm[0] - half_width,
            center_mm[1] - half_length,
            center_mm[0] + half_width,
            center_mm[1] + half_length,
        )

    def can_place_robot(self, center_mm: tuple[float, float]) -> bool:
        """Check that the complete chassis fits in bounds and avoids blockers."""
        footprint = self.robot_footprint(center_mm)
        if (footprint.x_min_mm < 0.0 or
                footprint.y_min_mm < 0.0 or
                footprint.x_max_mm > self.config.width_mm or
                footprint.y_max_mm > self.config.height_mm):
            return False
        return not any(footprint.intersects(rect)
                       for rect in self.all_blocking_rects())

    def can_rotate_robot(
        self, center_mm: tuple[float, float], position_tolerance_mm: float = 0.0,
    ) -> bool:
        """用车体外接圆检查整段旋转，包含安全余量及径向到位误差，覆盖角点扫掠。"""
        if (not all(isfinite(value) for value in (*center_mm, position_tolerance_mm))
                or position_tolerance_mm < 0.0):
            return False
        radius = (hypot(self.config.robot_width_mm, self.config.robot_length_mm) / 2.0
                  + self.config.safety_margin_mm + position_tolerance_mm)
        x, y = center_mm
        if (x < radius or y < radius or x + radius > self.config.width_mm
                or y + radius > self.config.height_mm):
            return False
        return all(_distance_to_rect(center_mm, rect) > radius
                   for rect in self.all_blocking_rects())

    def can_place_oriented_robot(self, center_mm: tuple[float, float], yaw_deg: float,
                                 extra_margin_mm: float = 0.0, *, safety_margin_mm: float | None = None) -> bool:
        """按真实航向检查车体矩形和障碍的欧氏距离；额外余量包含跟踪及采样误差。"""
        if not all(isfinite(v) for v in (*center_mm, yaw_deg, extra_margin_mm)) or extra_margin_mm < 0:
            return False
        a = radians(yaw_deg)
        c, s = cos(a), sin(a)
        hl, hw = self.config.robot_length_mm / 2, self.config.robot_width_mm / 2
        polygon = [(center_mm[0] + c*x - s*y, center_mm[1] + s*x + c*y)
                   for x, y in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]
        margin = (self.config.safety_margin_mm if safety_margin_mm is None else safety_margin_mm) + extra_margin_mm
        if not isfinite(margin) or margin < 0:
            return False
        if any(x <= margin or y <= margin or x >= self.config.width_mm-margin
               or y >= self.config.height_mm-margin for x, y in polygon):
            return False

        def point_segment(p, a, b):
            dx, dy = b[0]-a[0], b[1]-a[1]
            t = max(0.0, min(1.0, ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
            return hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)

        min_x, max_x = min(p[0] for p in polygon), max(p[0] for p in polygon)
        min_y, max_y = min(p[1] for p in polygon), max(p[1] for p in polygon)
        for rect in self.all_blocking_rects():
            # 外接矩形之间已留足余量时，真实矩形只会更远；跳过昂贵的边距计算。
            if (max_x + margin < rect.x_min_mm or min_x - margin > rect.x_max_mm
                    or max_y + margin < rect.y_min_mm or min_y - margin > rect.y_max_mm):
                continue
            other = [(rect.x_min_mm, rect.y_min_mm), (rect.x_max_mm, rect.y_min_mm),
                     (rect.x_max_mm, rect.y_max_mm), (rect.x_min_mm, rect.y_max_mm)]
            # 分离轴检查实体相交；分离后再按边到点的距离计入圆角安全余量。
            separated = False
            for nx, ny in ((1, 0), (0, 1), (c, s), (-s, c)):
                first = [x*nx+y*ny for x, y in polygon]
                second = [x*nx+y*ny for x, y in other]
                if max(first) < min(second) or max(second) < min(first):
                    separated = True
                    break
            if not separated:
                return False
            distance = min(point_segment(p, shape[i], shape[(i+1) % 4])
                           for points, shape in ((polygon, other), (other, polygon))
                           for p in points for i in range(4))
            if distance <= margin:
                return False
        return True

    def robot_fits_station(self, center_mm: tuple[float, float], station_name: str) -> bool:
        station = self.station_regions.get(station_name)
        # The fixed start docks are entered from the side: the 270 mm chassis
        # length lies along X and the 260 mm width lies along Y (for both
        # mirrored dock headings).  Keep this station check consistent with
        # the prescribed poses in mission.py.
        half_length = self.config.robot_length_mm / 2.0
        half_width = self.config.robot_width_mm / 2.0
        return station is not None and station.contains((
            center_mm[0] - half_length,
            center_mm[1] - half_width,
        )) and station.contains((
            center_mm[0] + half_length,
            center_mm[1] + half_width,
        ))

    def clamp_robot_center_to_station(
        self,
        center_mm: tuple[float, float],
        station_name: str,
    ) -> tuple[float, float]:
        station = self.station_regions.get(station_name)
        if station is None:
            raise ValueError(f"unknown station: {station_name}")
        half_length = self.config.robot_length_mm / 2.0
        half_width = self.config.robot_width_mm / 2.0
        if ((station.x_max_mm - station.x_min_mm) < 2.0 * half_length or
                (station.y_max_mm - station.y_min_mm) < 2.0 * half_width):
            raise ValueError(f"station too small for chassis: {station_name}")
        return (
            min(max(center_mm[0], station.x_min_mm + half_length),
                station.x_max_mm - half_length),
            min(max(center_mm[1], station.y_min_mm + half_width),
                station.y_max_mm - half_width),
        )

    def _channel_for_point(self, point_mm: tuple[float, float]) -> Optional[Channel]:
        matches = [channel for channel in self.channels
                   if channel.rect.contains(point_mm)]
        if not matches:
            return None
        return min(
            matches,
            key=lambda channel: _distance_to_rect(point_mm, channel.rect),
        )

    def is_allowed_obstacle_point(self, point_mm: tuple[float, float]) -> bool:
        if not self.within_bounds(point_mm) or self.point_in_forbidden_area(point_mm):
            return False
        barrier = self._obstacle_barrier_for_point(point_mm)
        if barrier is None:
            return False
        return not any(self._rects_overlap(barrier, rect) for rect in self.forbidden_rects) and not any(
            self._keepout_intersects_rect(region, barrier)
            for region in self._station_keepout_rects()
        )

    def _station_keepout_rects(self) -> list[Rect]:
        clearance_x = self.config.robot_width_mm / 2.0 + self.config.safety_margin_mm
        clearance_y = self.config.robot_length_mm / 2.0 + self.config.safety_margin_mm
        keepouts = [
            Rect(
                rect.x_min_mm - clearance_x,
                rect.y_min_mm - clearance_y,
                rect.x_max_mm + clearance_x,
                rect.y_max_mm + clearance_y,
            )
            for rect in self.station_regions.values()
        ]
        for region in self.semicircle_regions.values():
            x, y = region.center_mm
            if region.inward_side == "left":
                keepouts.append(Rect(
                    x - region.radius_mm - clearance_x,
                    y - region.radius_mm - clearance_y,
                    x + clearance_x,
                    y + region.radius_mm + clearance_y,
                ))
            else:
                keepouts.append(Rect(
                    x - region.radius_mm - clearance_x,
                    y - region.radius_mm - clearance_y,
                    x + region.radius_mm + clearance_x,
                    y + region.radius_mm + clearance_y,
                ))
        return keepouts

    @staticmethod
    def _keepout_intersects_rect(keepout: Rect, obstacle: Rect) -> bool:
        return PlannerMap._rects_overlap(keepout, obstacle)

    @staticmethod
    def _rects_overlap(first: Rect, second: Rect) -> bool:
        return not (
            first.x_max_mm <= second.x_min_mm or
            second.x_max_mm <= first.x_min_mm or
            first.y_max_mm <= second.y_min_mm or
            second.y_max_mm <= first.y_min_mm
        )

    def _obstacle_barrier_for_point(self, point_mm: tuple[float, float]) -> Optional[Rect]:
        channel = self._channel_for_point(point_mm)
        if channel is not None:
            half_length = self.config.channel_closure_length_mm / 2.0
            if channel.orientation == "horizontal":
                return Rect(
                    point_mm[0] - half_length,
                    channel.rect.y_min_mm,
                    point_mm[0] + half_length,
                    channel.rect.y_max_mm,
                )
            return Rect(
                channel.rect.x_min_mm,
                point_mm[1] - half_length,
                channel.rect.x_max_mm,
                point_mm[1] + half_length,
            )
        half_size = self.config.channel_closure_length_mm / 2.0
        return Rect(
            point_mm[0] - half_size,
            point_mm[1] - half_size,
            point_mm[0] + half_size,
            point_mm[1] + half_size,
        )

    def obstacle_barrier_at(self, point_mm: tuple[float, float]) -> Optional[Rect]:
        """Return the obstacle rectangle that would be created at a center."""
        return self._obstacle_barrier_for_point(point_mm)

    def add_channel_closure(
        self,
        point_mm: tuple[float, float],
    ) -> Optional[ChannelClosure]:
        if not self.is_allowed_obstacle_point(point_mm):
            return None
        channel = self._channel_for_point(point_mm)
        barrier = self._obstacle_barrier_for_point(point_mm)
        if barrier is None:
            return None
        closure = ChannelClosure(channel.channel_id if channel else "free", point_mm, barrier)
        self.closures.append(closure)
        return closure

    def remove_closure_at(self, point_mm: tuple[float, float], tolerance_mm: float = 100.0) -> bool:
        for index, closure in enumerate(self.closures):
            if hypot(
                closure.center_mm[0] - point_mm[0],
                closure.center_mm[1] - point_mm[1],
            ) <= tolerance_mm:
                del self.closures[index]
                return True
        return False

    def clear_closures(self) -> None:
        self.closures.clear()

    def all_blocking_rects(self) -> list[Rect]:
        # The raw turntable is a physical semicircle, not an empty label.
        # Include its conservative inward bounding box in generic A* and
        # return-route checks; the reference's dedicated arc sweep still
        # applies its exact circular geometry.
        semicircles = []
        for region in self.semicircle_regions.values():
            x,y=region.center_mm
            if region.inward_side == "left":
                semicircles.append(Rect(x-region.radius_mm,y-region.radius_mm,x,y+region.radius_mm))
            else:
                semicircles.append(Rect(x,y-region.radius_mm,x+region.radius_mm,y+region.radius_mm))
        return self.forbidden_rects + [closure.barrier for closure in self.closures] + semicircles


def _distance_to_rect(point_mm: tuple[float, float], rect: Rect) -> float:
    x_mm, y_mm = point_mm
    dx = max(rect.x_min_mm - x_mm, 0.0, x_mm - rect.x_max_mm)
    dy = max(rect.y_min_mm - y_mm, 0.0, y_mm - rect.y_max_mm)
    return hypot(dx, dy)
