from __future__ import annotations

from dataclasses import dataclass, field, replace
from math import atan2, degrees, hypot, sin, cos, radians, ceil

from .corners import corner_geometry, corner_poses, line_poses
from .planner_config import (MISSION_ENTRY_ROTATE_ENABLE, MISSION_ENTRY_ROTATE_LENGTHS_MM,
    MISSION_RAW_ENTRY_TURN_ACCEPTANCE_MM,
    MISSION_RAW_SIDE_CORRIDOR_X_MM, MISSION_RAW_ENTRY_LATERAL_MM,
    MISSION_RAW_ENTRY_TRANSITION_MM, MISSION_RAW_ENTRY_ACCEPTANCE_MM,
    MISSION_RAW_CORNER_PRESTEER_MAX_MM, MISSION_RAW_CORNER_PRESTEER_YAW_DEG,
    MISSION_ENTRY_ROTATE_EXIT_MM, MISSION_ENTRY_ROTATE_HANDOFF_MM,
    MISSION_ENTRY_ROTATE_START_ACCEPT_MM, MISSION_ENTRY_ROTATE_YAW_ENVELOPE_DEG)
from .planner_config import (MISSION_TRANSIT_CORNER_ENABLE, MISSION_TRANSIT_CORNER_RADII_MM,
    MISSION_TRANSIT_CORNER_TRACK_RESERVE_MM, MISSION_TRANSIT_CORNER_YAW_RESERVE_DEG,
    MISSION_TRANSIT_CORNER_BOUNDARY_RESERVE_MM,
    MISSION_CORNER_MIN_APPROACH_MM, MISSION_CORNER_HANDOFF_RESERVE_MM, MISSION_CORNER_VERTEX_SHIFTS_MM)
from .heading import select_translation_yaw
from .model import PlannerMap, Rect
from .planner import PlanningResult, plan_route
from .planner_config import (
    MISSION_QR_MAX_LATERAL_MM,
    MISSION_QR_TURN_SEARCH_STEP_MM,
    MISSION_QR_TRANSIT_TURN_ACCEPTANCE_MM,
    MISSION_QR_DETOUR_TURN_COST_MM,
    MISSION_QR_DETOUR_LANE_OFFSETS_MM,
    MISSION_LATERAL_DIRECTION_RATIO,
    MISSION_LATERAL_STOP_ACCEPTANCE_MM,
    MISSION_QR_RAW_PIVOT_ENABLE,
    MISSION_QR_RAW_PIVOT_RADIUS_MM,
    MISSION_QR_RAW_PIVOT_LANE_SHIFT_MM,
    MISSION_QR_RAW_PIVOT_ROW_SHIFT_MM,
    MISSION_QR_RAW_PIVOT_TRACK_ERROR_MM,
    MISSION_QR_RAW_PIVOT_HARD_ERROR_MM,
    MISSION_QR_RAW_PIVOT_OBSTACLE_DIAMETER_MM,
    MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM,
    MISSION_QR_RAW_PIVOT_SAMPLE_DEG,
    MISSION_QR_RAW_PIVOT_SAMPLE_MM,
    MISSION_QR_RAW_PIVOT_CLEARANCE_MM,
    MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM,
    MISSION_QR_RAW_PIVOT_YAW_ENVELOPE_DEG,
    MISSION_CORNER_PRESTEER_MAX_MM,
    MISSION_CORNER_PRESTEER_YAW_DEG,
    MISSION_DEBUG_NAVIGATION_POINTS,
    MISSION_DEBUG_QR_APPROACH_POINT_MM,
    MISSION_DEBUG_QR_APPROACH_YAW_DEG,
    MISSION_DEBUG_RAW_APPROACH_POINT_MM,
    MISSION_DEBUG_RAW_APPROACH_YAW_DEG,
    MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM,
    MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM,
    MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG,
    MISSION_PASS_THROUGH_ACCEPTANCE_MM,
    MISSION_RAW_DEPARTURE_DISTANCE_MM,
    MISSION_RAW_DEPARTURE_ACCEPTANCE_MM,
    MISSION_ROUGH_ENTRY_TURN_ENABLE,
    MISSION_ROUGH_ENTRY_TURN_ACCEPTANCE_MM,
    MISSION_STORAGE_PASS_THROUGH_ACCEPTANCE_MM,
    MISSION_STORAGE_SECOND_ACCEPTANCE_MM as CONFIG_STORAGE_SECOND_ACCEPTANCE_MM,
    MISSION_STORAGE_SECOND_MIN_TIMEOUT_MS as CONFIG_STORAGE_SECOND_MIN_TIMEOUT_MS,
    MISSION_STORAGE_TURN_ACCEPTANCE_MM,
    MISSION_STORAGE_TRANSIT_BODY_HALF_LENGTH_MM,
    MISSION_STORAGE_TRANSIT_CLEARANCE_MM,
    MISSION_STORAGE_TRANSIT_Y_OFFSET_MM,
    MISSION_QR_SHORT_LATERAL_MERGE_MM,
    MISSION_STOP_ACCEPTANCE_MM,
    MISSION_QR_STOP_ACCEPTANCE_MM,
    MISSION_CORNER_APPROACH_CORRECT_MAX_MM,
    MISSION_CORNER_APPROACH_TRACK_RESERVE_MM,
    MISSION_CORNER_APPROACH_YAW_RESERVE_DEG,
    PLANNER_SHORT_TRANSLATION_MM as SHORT_TRANSLATION_MM,
)


COLOR_NAMES = {
    1: "红色",
    2: "黄色",
    3: "蓝色",
    4: "绿色",
    5: "黑色",
    6: "浅蓝色",
}

# Long, unobstructed corridor legs are sent as a single target. Real corners
# and protected approach/action points remain explicit waypoints.
APPROACH_DISTANCE_MM = 100.0
STORAGE_APPROACH_DISTANCE_MM = 200.0
# Offset the storage action poses independently of the upper transit lane.
STORAGE_TARGET_DOWNWARD_OFFSET_MM = 0.0
# The second visit faces blocks already placed on the rings. Dock farther
# out, and settle the chassis before translating beside the occupied row.
STORAGE_SECOND_TARGET_DOWNWARD_OFFSET_MM = 0.0
# Raw materials are on the east, rough processing on the west (world -X).
STORAGE_SECOND_TARGET_WEST_OFFSET_MM = 0.0
STORAGE_SECOND_ACCEPTANCE_MM = CONFIG_STORAGE_SECOND_ACCEPTANCE_MM
STORAGE_SECOND_MIN_TIMEOUT_MS = CONFIG_STORAGE_SECOND_MIN_TIMEOUT_MS
STORAGE_SECOND_WEST_TURN_X_MM = 250.0
MIN_APPROACH_LEG_MM = 450.0
PASS_THROUGH_ACCEPTANCE_MM = MISSION_PASS_THROUGH_ACCEPTANCE_MM
# Heading noise from a slightly sloped map segment is not useful to the
# chassis.  Keep the previous heading for small corrections so the mecanum
# base handles them with translation instead of repeatedly rotating.
SMALL_TURN_DEADBAND_DEG = 20.0
# 二维码站位向场地内侧外移；名义停靠点与视觉逼近参数分开，防止调试点
# 被误当成正式任务目标。
QR_TARGET_OUTWARD_OFFSET_MM = 45.0
# Wheel odometry and map calibration have several millimetres of error.  A
# 5 mm terminal radius makes the vehicle hunt around the goal and often never
# declares the final station reached.  Keep pass-through points loose, while
# allowing a realistic 40 mm final docking tolerance.
STOP_ACCEPTANCE_MM = MISSION_STOP_ACCEPTANCE_MM
# 名义动作目标只使用地图几何和固定底盘安全余量；现场修正值保存在
# planner_config 调试点中，不混入自动任务路线。
RAW_TARGET_INSET_MM = -30.0
RAW_TARGET_FORWARD_OFFSET_MM = 0.0
RAW_TARGET_FIRST_RIGHT_OFFSET_MM = 0.0
RAW_TARGET_SECOND_BACK_OFFSET_MM = 0.0
RAW_TARGET_SECOND_OUTWARD_OFFSET_MM = 0.0
ROUGH_TARGET_OUTWARD_OFFSET_MM = 30.0
ROUGH_TARGET_TOWARD_START_TWO_MM = 0.0
ROUGH_TARGET_SECOND_INWARD_OFFSET_MM = 0.0
# Keep the QR-to-raw leg on the east side of the right yellow block.  The
# chassis footprint then leaves a 45 mm gap to the block's x=1950 edge.
RAW_SIDE_CORRIDOR_X_MM = 2110.0
CAMERA_QR_TASK_CODE = "camera-qr"

# 实测路线锚点。只有候选航段需要经过对应通道且整车包络安全时才作为可选经过点。
NAVIGATION_ANCHORS = {
    name: tuple(point_yaw[0])
    for name, point_yaw in MISSION_DEBUG_NAVIGATION_POINTS.items()
}
CENTER_ANCHOR_MM = NAVIGATION_ANCHORS["CENTER"]
LEFT_TURN_ANCHOR_MM = NAVIGATION_ANCHORS["LEFT_TURN"]
RIGHT_TURN_ANCHOR_MM = NAVIGATION_ANCHORS["RIGHT_TURN"]
LEFT_TURN_ANCHOR_YAW_DEG = MISSION_DEBUG_NAVIGATION_POINTS["LEFT_TURN"][1]
RIGHT_TURN_ANCHOR_YAW_DEG = MISSION_DEBUG_NAVIGATION_POINTS["RIGHT_TURN"][1]


@dataclass(frozen=True)
class TaskCode:
    batch1_colors: tuple[int, int, int]
    batch1_rings: tuple[int, int, int]
    batch2_colors: tuple[int, int, int]
    batch2_rings: tuple[int, int, int]
    source: str = "manual"

    @property
    def normalized(self) -> str:
        if self.source == "camera":
            return CAMERA_QR_TASK_CODE
        groups = (
            self.batch1_colors,
            self.batch1_rings,
            self.batch2_colors,
            self.batch2_rings,
        )
        return "+".join("".join(str(value) for value in group) for group in groups)

    @classmethod
    def from_camera(cls) -> "TaskCode":
        """Create route metadata for a QR code read by the lower camera."""
        empty_group = (0, 0, 0)
        return cls(empty_group, empty_group, empty_group, empty_group, "camera")


@dataclass(frozen=True)
class MissionWaypoint:
    stage: str
    point_mm: tuple[float, float]
    batch: int | None = None
    item_index: int | None = None
    color: int | None = None
    ring: int | None = None
    yaw_deg: float = 0.0
    action: str = "NONE"
    action_arg: int = 0

    @property
    def color_name(self) -> str:
        return COLOR_NAMES.get(self.color, "") if self.color is not None else ""


@dataclass(frozen=True)
class MissionRouteResult:
    success: bool
    path_mm: list[tuple[float, float]]
    length_mm: float
    reason: str
    task: TaskCode
    waypoints: list[MissionWaypoint] = field(default_factory=list)
    legs: list[PlanningResult] = field(default_factory=list)
    start_pose: RoutePose | None = None
    goal_pose: RoutePose | None = None
    execution_waypoints: list[ExecutionWaypoint] = field(default_factory=list)


@dataclass(frozen=True)
class RoutePose:
    point_mm: tuple[float, float]
    yaw_deg: float
    zone: str


def fixed_zone_pose(plan_map: PlannerMap, zone: str) -> RoutePose:
    """Return the prescribed docking pose for the two fixed bottom start zones."""
    if zone == "启停区2":
        # Zone 2: heading right, with the 270 mm chassis length against the
        # upper edge and the 260 mm width against the right edge.
        return RoutePose((150.0,150.0),0.0,zone)
    if zone == "启停区1":
        # Zone 1 is the mirrored pose: heading left and touching its upper-left
        # corner with the same length/width orientation.
        return RoutePose((2250.0,150.0),180.0,zone)
    raise ValueError(f"未知启停区：{zone}")


def fixed_start_point_pose(plan_map: PlannerMap, start_point_id: int) -> RoutePose:
    """Return the fixed pose selected by the lower-screen start button."""
    if start_point_id == 2:
        return fixed_zone_pose(plan_map, "启停区2")
    if start_point_id == 1:
        return fixed_zone_pose(plan_map, "启停区1")
    raise ValueError("起点编号必须为 1 或 2")


@dataclass(frozen=True)
class ExecutionWaypoint:
    point_mm: tuple[float, float]
    yaw_deg: float
    timeout_ms: int
    acceptance_mm: int
    flags: tuple[str, ...]
    action: str
    action_arg: int
    stage_id: int
    stage: str
    motion: str = "FORWARD"
    turn_deg: float = 0.0
    corner_radius_mm: int = 0       # v4圆角半径，单位mm；0为普通航点
    corner_sweep_deg: float = 0.0   # v4车头/路径同向角增量，世界CCW为正；与倒车独立
    entry_length_mm: int = 0        # v5沿通道平移并旋转车头的长度，单位mm；普通及切线圆角为0


def parse_task_code(text: str) -> TaskCode:
    if text is None:
        raise ValueError("任务码不能为空")
    digits: list[int] = []
    for char in text.strip():
        if char in "+ ":
            continue
        if not char.isdigit():
            raise ValueError("任务码只能包含数字和加号")
        digits.append(int(char))
    if len(digits) != 12:
        raise ValueError("任务码必须包含12位数字")

    task = TaskCode(
        tuple(digits[0:3]),
        tuple(digits[3:6]),
        tuple(digits[6:9]),
        tuple(digits[9:12]),
    )
    if any(color not in COLOR_NAMES for color in task.batch1_colors + task.batch2_colors):
        raise ValueError("颜色编号必须为1～6")
    if any(ring not in (1, 2, 3) for ring in task.batch1_rings + task.batch2_rings):
        raise ValueError("圆环编号必须为1～3")
    return task


def _qr_target(plan_map: PlannerMap) -> tuple[float, float]:
    """Return the single QR docking point shared with planner_config.py."""
    return tuple(MISSION_DEBUG_QR_APPROACH_POINT_MM)


def _qr_alignment_target(plan_map: PlannerMap) -> tuple[float, float]:
    target = _qr_target(plan_map)
    return (target[0], target[1] - QR_TARGET_OUTWARD_OFFSET_MM)


def _raw_target(plan_map: PlannerMap, batch: int) -> tuple[float, float]:
    # Raw-material approach is a field-calibrated point from planner_config.
    # Batch-specific corrections remain explicit and configurable here.
    configured = MISSION_DEBUG_RAW_APPROACH_POINT_MM
    x, y = configured
    if batch == 1:
        x += RAW_TARGET_FIRST_RIGHT_OFFSET_MM
        y += RAW_TARGET_FORWARD_OFFSET_MM
    elif batch == 2:
        x -= RAW_TARGET_SECOND_OUTWARD_OFFSET_MM
        y -= RAW_TARGET_SECOND_BACK_OFFSET_MM
    return (x, y)


def _rough_target(
    plan_map: PlannerMap,
    ring: int,
    batch: int | None = None,
) -> tuple[float, float]:
    # Each rough-processing ring has its own measured chassis approach point.
    configured = MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[ring - 1]
    x, y = configured
    if batch == 2:
        x -= ROUGH_TARGET_SECOND_INWARD_OFFSET_MM
    return (x, y)


def _storage_target(plan_map: PlannerMap, ring: int, batch: int | None = None) -> tuple[float, float]:
    # Storage action points are field-calibrated values owned by planner_config.
    configured = MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[ring - 1]
    return (
        configured[0] - (STORAGE_SECOND_TARGET_WEST_OFFSET_MM if batch == 2 else 0.0),
        configured[1] - (STORAGE_SECOND_TARGET_DOWNWARD_OFFSET_MM if batch == 2 else 0.0),
    )


def _storage_transit_y(plan_map: PlannerMap) -> float:
    """Return a transit centerline that leaves the chassis clear of storage.

    The old fixed offset placed the chassis center at y=2100 mm.  With the
    configured 270 mm chassis length that leaves only 15 mm to the storage
    strip, so normal localization error can physically enter the strip even
    when the center point is outside it.  Derive the upper bound from the
    configured keep-out rectangle and the chassis clearance instead of
    baking a field coordinate into the route.
    """
    requested_y = (
        max(point[1] for point in MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM) +
        MISSION_STORAGE_TRANSIT_Y_OFFSET_MM
    )
    action_x_min = min(point[0] for point in MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM)
    action_x_max = max(point[0] for point in MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM)
    lower_bound = None
    clearance_limit = None
    for rect in plan_map.forbidden_rects:
        if rect.y_max_mm < requested_y:
            candidate = (
                rect.y_max_mm + MISSION_STORAGE_TRANSIT_BODY_HALF_LENGTH_MM +
                plan_map.config.safety_margin_mm
            )
            lower_bound = candidate if lower_bound is None else max(
                lower_bound, candidate
            )
        if rect.y_min_mm < requested_y:
            continue
        candidate = (
            rect.y_min_mm - plan_map.config.robot_length_mm / 2.0 -
            MISSION_STORAGE_TRANSIT_CLEARANCE_MM
        )
        clearance_limit = candidate if clearance_limit is None else min(
            clearance_limit, candidate
        )
    # Use the lowest line that clears the upper obstacle.  This minimizes
    # unnecessary northward travel; the storage-strip limit remains a guard
    # against selecting a line that is too high.
    transit_y = lower_bound if lower_bound is not None else requested_y
    if clearance_limit is not None:
        transit_y = min(transit_y, clearance_limit)
    return transit_y


def _zone_pose(plan_map: PlannerMap, point_mm: tuple[float, float]) -> RoutePose:
    for zone, yaw_deg in (("启停区2", 0.0), ("启停区1", 180.0)):
        if plan_map.station_regions[zone].contains(point_mm):
            return fixed_zone_pose(plan_map, zone)
    raise ValueError("起点和终点必须位于启停区1或启停区2")


def _normalize_yaw(yaw_deg: float) -> float:
    while yaw_deg > 180.0:
        yaw_deg -= 360.0
    while yaw_deg <= -180.0:
        yaw_deg += 360.0
    return yaw_deg


def _normalize_turn_delta(previous_yaw_deg: float, yaw_deg: float) -> float:
    """Return clockwise-positive turn from one absolute yaw to the next."""
    delta = previous_yaw_deg - yaw_deg
    while delta > 180.0:
        delta -= 360.0
    while delta <= -180.0:
        delta += 360.0
    return delta


def _path_length(path_mm: list[tuple[float, float]]) -> float:
    return sum(
        hypot(end[0] - start[0], end[1] - start[1])
        for start, end in zip(path_mm, path_mm[1:])
    )


def _insert_approach_point(
    path_mm: list[tuple[float, float]],
    approach_distance_mm: float = APPROACH_DISTANCE_MM,
) -> tuple[list[tuple[float, float]], tuple[float, float] | None]:
    total_length = _path_length(path_mm)
    if (len(path_mm) < 2 or total_length < MIN_APPROACH_LEG_MM or
            approach_distance_mm <= 0.0 or approach_distance_mm >= total_length):
        return list(path_mm), None

    distance_from_start = total_length - approach_distance_mm
    travelled = 0.0
    result = [path_mm[0]]
    for segment_index, (start, end) in enumerate(zip(path_mm, path_mm[1:])):
        segment_length = hypot(end[0] - start[0], end[1] - start[1])
        if segment_length > 0.0 and travelled < distance_from_start < travelled + segment_length:
            ratio = (distance_from_start - travelled) / segment_length
            approach = (
                start[0] + (end[0] - start[0]) * ratio,
                start[1] + (end[1] - start[1]) * ratio,
            )
            result.append(approach)
            result.append(end)
            result.extend(path_mm[segment_index + 2:])
            return _deduplicate_points(result), approach
        result.append(end)
        travelled += segment_length

    return list(path_mm), None


def _deduplicate_points(
    points: list[tuple[float, float]],
) -> list[tuple[float, float]]:
    result: list[tuple[float, float]] = []
    for point in points:
        if not result or hypot(point[0] - result[-1][0], point[1] - result[-1][1]) > 1e-6:
            result.append(point)
    return result


def _resample_path(
    path_mm: list[tuple[float, float]],
    protected_points: tuple[tuple[float, float], ...] = (),
) -> list[tuple[float, float]]:
    if len(path_mm) < 2:
        return list(path_mm)

    protected = set(protected_points)
    compressed = [path_mm[0]]
    for point in path_mm[1:]:
        compressed.append(point)
        while len(compressed) >= 3:
            first, middle, last = compressed[-3:]
            if middle in protected:
                break
            first_to_middle = (
                middle[0] - first[0], middle[1] - first[1]
            )
            middle_to_last = (
                last[0] - middle[0], last[1] - middle[1]
            )
            cross = (
                first_to_middle[0] * middle_to_last[1]
                - first_to_middle[1] * middle_to_last[0]
            )
            dot = (
                first_to_middle[0] * middle_to_last[0]
                + first_to_middle[1] * middle_to_last[1]
            )
            if abs(cross) <= 1e-6 and dot >= 0.0:
                compressed.pop(-2)
            else:
                break

    return _deduplicate_points(compressed)


def _direct_segment_is_safe(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
) -> bool:
    """连续采样检查一条直线是否始终容纳底盘。"""
    distance = hypot(goal_mm[0] - start_mm[0], goal_mm[1] - start_mm[1])
    samples = max(1, int(distance / 25.0))
    return all(
        plan_map.can_place_robot((
            start_mm[0] + (goal_mm[0] - start_mm[0]) * index / samples,
            start_mm[1] + (goal_mm[1] - start_mm[1]) * index / samples,
        ))
        for index in range(samples + 1)
    )


def _merge_qr_short_lateral_corrections(
    plan_map: PlannerMap,
    path_mm: list[tuple[float, float]],
) -> list[tuple[float, float]]:
    """合并二维码入口连续的小修正，保留最终对准段并逐段检查安全性。

    二维码入口常由栅格规划产生两个很短的斜向修正。若从修正前一点
    直接连到修正后一点仍能容纳底盘，就把短折点删除，让全向底盘用一
    条浅斜线完成横向修正。只处理二维码专用路径，避免改变工作区通道。
    """
    if len(path_mm) < 4:
        return list(path_mm)

    result = list(path_mm)
    target = result[-1]
    changed = True
    while changed and len(result) > 3:
        changed = False
        # 从后向前处理连续修正，避免先删外层折点后丢失内层合并机会。
        for index in range(len(result) - 2, 0, -1):
            current = result[index]
            following = result[index + 1]
            if _same_point(current, target):
                continue
            short_length = hypot(
                following[0] - current[0], following[1] - current[1]
            )
            if short_length > MISSION_QR_SHORT_LATERAL_MERGE_MM:
                continue
            # 末端纵向靠近段是二维码对准动作的一部分，不并入斜线。
            if abs(following[0] - current[0]) <= 1e-6:
                continue
            previous = result[index - 1]
            previous_length = hypot(
                current[0] - previous[0], current[1] - previous[1]
            )
            # 保留前面的长直行，只合并连续短修正形成的浅斜线。
            if previous_length > MISSION_QR_SHORT_LATERAL_MERGE_MM:
                continue
            if not _direct_segment_is_safe(plan_map, previous, following):
                continue
            del result[index]
            changed = True
            break
    return _deduplicate_points(result)


def _choose_qr_approach_leg(plan_map, start_mm, goal_mm, service_yaw):
    """直达时合并浅斜线；封路时比较轴向通道，不把整条绕行当作保持航向横移。"""
    def safe_line(start, end):
        # 2mm采样覆盖实际航向，完整封路矩形和普通地图余量仍参与检查。
        return all(plan_map.can_place_robot(xy) and
                   plan_map.can_place_oriented_robot(xy, service_yaw, 1, safety_margin_mm=0)
                   for xy, _ in line_poses(start, end, service_yaw))

    dx, dy = goal_mm[0]-start_mm[0], goal_mm[1]-start_mm[1]
    length = hypot(dx, dy)
    side = abs(-sin(radians(service_yaw))*dx+cos(radians(service_yaw))*dy)
    if length > 0 and side/length < MISSION_LATERAL_DIRECTION_RATIO and safe_line(start_mm, goal_mm):
        return PlanningResult(True, [start_mm, goal_mm], length, '扫码直达：合并浅斜线，无中间停车')

    alignment = _qr_alignment_target(plan_map)
    fallback = _plan_via_points(plan_map, start_mm, goal_mm, (alignment,))
    if not fallback.success:
        return fallback
    candidates = []
    # 原锚点只选择通道所在侧；转弯顶点取中心通道交点，不强制经过旧扫码栅格折线。
    lane_y = CENTER_ANCHOR_MM[1]
    # 扫码点北侧靠近黄色块，服务转身留在既有南侧对准点，完整扫掠单独复核。
    approach = alignment
    for anchor in (LEFT_TURN_ANCHOR_MM, RIGHT_TURN_ANCHOR_MM):
        for offset in MISSION_QR_DETOUR_LANE_OFFSETS_MM:
            lane_x = anchor[0]+offset
            points = _deduplicate_points([start_mm, (lane_x, start_mm[1]),
                        (lane_x, lane_y), (approach[0], lane_y), approach, goal_mm])
            if not _direct_axis_path_is_safe(plan_map, tuple(points)):
                continue
            candidates.append(PlanningResult(True, points, _path_length(points), '扫码绕行：轴向通道与连续转弯'))
    # 无规则通道可用时保留A*结果，只压缩同一直线，避免短斜线跨过真正绕行拐角。
    path = _resample_path(fallback.path_mm, (alignment,))
    fallback = PlanningResult(True, path, _path_length(path), '扫码绕行：栅格安全回退')
    candidates.append(fallback)
    return min(candidates, key=lambda leg: (
        leg.length_mm + MISSION_QR_DETOUR_TURN_COST_MM*max(0, len(leg.path_mm)-2),
        leg.length_mm))


def _same_point(
    first: tuple[float, float],
    second: tuple[float, float] | None,
) -> bool:
    return second is not None and hypot(first[0] - second[0], first[1] - second[1]) <= 1e-6


def _select_execution_yaw(travel_yaw: float, service_yaw: float) -> float:
    """Avoid small heading changes; the mecanum base can translate sideways."""
    delta = _normalize_yaw(service_yaw - travel_yaw)
    return service_yaw if abs(delta) >= 90.0 else travel_yaw


def _apply_heading_deadband(previous_yaw: float, requested_yaw: float) -> float:
    """Keep the current chassis heading for small corrections.

    A shallow path slope is better realized by the mecanum translation
    controller (sideways or forward/reverse) than by a small in-place turn.
    Deliberate service turns, such as the 90-degree raw pickup turn, remain
    unchanged because they are outside this deadband.
    """
    requested_yaw = _normalize_yaw(requested_yaw)
    if abs(_normalize_turn_delta(previous_yaw, requested_yaw)) < SMALL_TURN_DEADBAND_DEG:
        return _normalize_yaw(previous_yaw)
    return requested_yaw


def _execution_timeout_ms(
    distance_mm: float,
    stop_at_target: bool,
    yaw_delta_deg: float = 0.0,
) -> int:
    """Return enough time for both translation and heading convergence.

    A pass-through waypoint at a map corner still has to rotate the chassis.
    Previously its timeout was derived from translation distance only, so a
    90-degree turn over a short leg could fault before the IMU reached the
    requested heading.
    """
    travel_ms = int(distance_mm / 200.0 * 1000.0) + 2000
    rotation_ms = int(abs(yaw_delta_deg) / 20.0 * 1000.0) + 3000
    travel_ms = max(travel_ms, rotation_ms)
    if abs(yaw_delta_deg) >= 70.0:
        # The chassis is limited to roughly 28 deg/s and needs margin for
        # acceleration, odometry settling, and the final heading deadband.
        travel_ms = max(travel_ms, 10000)
    if stop_at_target:
        # Action points must allow the chassis to settle its position and
        # heading after a pass-through approach.  A short 5 s timeout caused
        # the QR point to fault while the pose was still converging.
        travel_ms += 8000
        return max(12000, min(20000, travel_ms))
    return max(3000, min(15000, travel_ms))


def _angle_distance(first_deg: float, second_deg: float) -> float:
    return abs(_normalize_yaw(first_deg - second_deg))


def _select_segment_motion(current_yaw: float, travel_yaw: float) -> tuple[float, str]:
    """Choose the least-turning forward/reverse realization of a segment.

    Reverse is not merely metadata: to move along ``travel_yaw`` backwards,
    the chassis must face the opposite absolute yaw.
    """
    forward_yaw = _normalize_yaw(travel_yaw)
    reverse_yaw = _normalize_yaw(travel_yaw + 180.0)
    forward_error = _angle_distance(current_yaw, forward_yaw)
    reverse_error = _angle_distance(current_yaw, reverse_yaw)
    if reverse_error < forward_error:
        return reverse_yaw, "REVERSE"
    return forward_yaw, "FORWARD"


def _segment_motion_for_path(
    path: list[tuple[float, float]],
    current_yaw: float,
    protected_headings: tuple[tuple[tuple[float, float], float], ...] = (),
) -> str:
    """Choose one motion mode for a whole corridor leg.

    Short corrections are ignored when selecting the mode.  For each
    candidate (forward or reverse), score the heading changes over all long
    segments, penalizing a 180-degree turn before comparing the total turn.
    The selected mode is then kept for the complete leg so corners cannot
    silently switch a reverse run back to forward motion.
    """
    segments = []
    for start, end in zip(path, path[1:]):
        if hypot(end[0] - start[0], end[1] - start[1]) <= SHORT_TRANSLATION_MM:
            continue
        segments.append((
            end,
            _normalize_yaw(degrees(atan2(
                end[1] - start[1], end[0] - start[0]
            ))),
        ))

    if not segments:
        return "FORWARD"

    def score(motion: str) -> tuple[int, float, int]:
        previous = current_yaw
        u_turns = 0
        total_turn = 0.0
        for endpoint, travel_yaw in segments:
            heading = _yaw_for_segment(travel_yaw, motion)
            turn = _angle_distance(previous, heading)
            if turn >= 150.0:
                u_turns += 1
            total_turn += turn
            previous = heading
            for protected_point, protected_yaw in protected_headings:
                if _same_point(endpoint, protected_point):
                    protected_turn = _angle_distance(heading, protected_yaw)
                    if protected_turn >= 150.0:
                        u_turns += 1
                    total_turn += protected_turn
        # Preserve forward motion on exact ties for deterministic routes.
        return (u_turns, total_turn, 0 if motion == "FORWARD" else 1)

    return min(("FORWARD", "REVERSE"), key=score)


def _yaw_for_segment(travel_yaw: float, motion: str) -> float:
    """Return chassis yaw for the requested travel direction and motion."""
    return _normalize_yaw(
        travel_yaw + (180.0 if motion == "REVERSE" else 0.0)
    )


def _build_waypoints(
    plan_map: PlannerMap,
    task: TaskCode,
    qr_yaw_deg: float,
    goal_mm: tuple[float, float],
    goal_yaw_deg: float,
) -> list[MissionWaypoint]:
    waypoints = [MissionWaypoint(
        "QR_SCAN", _qr_target(plan_map),
        yaw_deg=qr_yaw_deg, action="SCAN_QR",
    )]
    for batch in (1, 2):
        waypoints.append(MissionWaypoint(
            f"BATCH{batch}_RAW", _raw_target(plan_map, batch), batch=batch,
            yaw_deg=90.0, action="PICK_RAW", action_arg=batch,
        ))
        waypoints.append(MissionWaypoint(
            f"BATCH{batch}_ROUGH", _rough_target(plan_map, 2, batch=batch),
            batch=batch, yaw_deg=-90.0,
            action="PLACE_ROUGH", action_arg=batch,
        ))
        waypoints.append(MissionWaypoint(
            f"BATCH{batch}_STORAGE", _storage_target(plan_map, 2, batch=batch),
            batch=batch, yaw_deg=MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG,
            action="PLACE_STORAGE", action_arg=batch,
        ))
    waypoints.append(MissionWaypoint(
        "FINISH", goal_mm,
        yaw_deg=goal_yaw_deg, action="FINISH",
    ))
    return waypoints
'''DISABLED_OLD_BUILD_WAYPOINTS
    waypoints = [MissionWaypoint(
        "二维码扫描", _qr_target(plan_map),
        yaw_deg=qr_yaw_deg, action="SCAN_QR",
    )]
    for batch, colors, rings in (
        (1, task.batch1_colors, task.batch1_rings),
        (2, task.batch2_colors, task.batch2_rings),
    ):
        batch_label = "第一批" if batch == 1 else "第二批"
        waypoints.append(MissionWaypoint(
            f"{batch_label}原料区", _raw_target(plan_map, batch), batch=batch,
            yaw_deg=90.0, action="PICK_RAW", action_arg=batch,
        ))
        waypoints.append(MissionWaypoint(
            f"{batch_label}PLACE_ROUGH",
            _rough_target(plan_map, 2),
            batch=batch, yaw_deg=-90.0,
            action="PLACE_ROUGH", action_arg=batch,
        ))
        if False:
            for index, (color, ring) in enumerate(zip(colors, rings)):
                break
        if False:
            for index, (color, ring) in enumerate(zip(colors, rings)):
            waypoints.append(MissionWaypoint(
                f"{batch_label}粗加工区{ring}",
                _rough_target(plan_map, ring),
                batch=batch, item_index=index, color=color, ring=ring,
                yaw_deg=-90.0, action="PLACE_ROUGH", action_arg=ring,
            ))
        if False:
            for index, (color, ring) in enumerate(zip(colors, rings)):
                break
        waypoints.append(MissionWaypoint(
            f"{batch_label}PLACE_STORAGE",
            _storage_target(plan_map, 2),
            batch=batch, yaw_deg=180.0,
            action="PLACE_STORAGE", action_arg=batch,
        ))
        waypoints.append(MissionWaypoint(
                f"{batch_label}暂存区{ring}",
                _storage_target(plan_map, ring),
                batch=batch, item_index=index, color=color, ring=ring,
                yaw_deg=180.0, action="PLACE_STORAGE", action_arg=ring,
            ))
    waypoints.append(MissionWaypoint(
        "返回终点", goal_mm,
        yaw_deg=goal_yaw_deg, action="FINISH",
    ))
    return waypoints
'''


def _plan_via_points(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
    via_points: tuple[tuple[float, float], ...],
) -> PlanningResult:
    """Plan a task leg through prescribed competition-map corridors."""
    points = (start_mm,) + via_points + (goal_mm,)
    combined: list[tuple[float, float]] = []
    total_length = 0.0
    for segment_start, segment_goal in zip(points, points[1:]):
        if segment_start == segment_goal:
            continue
        dx = segment_goal[0] - segment_start[0]
        dy = segment_goal[1] - segment_start[1]
        if abs(dx) <= 1e-6 or abs(dy) <= 1e-6:
            step = max(abs(dx), abs(dy), 1.0)
            samples = max(1, int(step / 25.0))
            safe = all(
                plan_map.can_place_robot((
                    segment_start[0] + dx * index / samples,
                    segment_start[1] + dy * index / samples,
                ))
                for index in range(samples + 1)
            )
        else:
            safe = False
        if safe:
            segment_path = [segment_start, segment_goal]
            segment_length = hypot(dx, dy)
        else:
            segment = plan_route(plan_map, segment_start, segment_goal)
            if not segment.success:
                return segment
            segment_path = segment.path_mm
            segment_length = segment.length_mm
        combined.extend(segment_path if not combined else segment_path[1:])
        total_length += segment_length
    return PlanningResult(True, combined or [start_mm], total_length, "缁忚瀹氶€氶亾")


def _safe_navigation_anchor(
    plan_map: PlannerMap,
    anchor_mm: tuple[float, float],
) -> tuple[float, float] | None:
    """仅在底盘可以安全占据实测锚点时返回该点。"""
    return anchor_mm if plan_map.can_place_robot(anchor_mm) else None


def _anchor_via_points(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
    anchors: tuple[tuple[float, float], ...],
) -> tuple[tuple[float, float], ...]:
    """根据安全的实测锚点生成轴对齐经过点。

    实测点只作为可选信息；障碍物和通道封闭检查优先，避免旧标定值产生不安全目标。
    """
    safe = [anchor for anchor in anchors
            if _safe_navigation_anchor(plan_map, anchor) is not None]
    if not safe:
        return ()
    via: list[tuple[float, float]] = []
    current = start_mm
    for anchor in safe:
        if abs(current[0] - anchor[0]) > 1e-6:
            via.append((anchor[0], current[1]))
        via.append(anchor)
        current = anchor
    if abs(current[0] - goal_mm[0]) > 1e-6:
        via.append((goal_mm[0], current[1]))
    return tuple(via)


def _direct_axis_path_is_safe(
    plan_map: PlannerMap,
    points: tuple[tuple[float, float], ...],
) -> bool:
    """检查锚点路线的轴对齐直行段，不允许规划器绕行后仍声称经过锚点。"""
    for start, goal in zip(points, points[1:]):
        dx = goal[0] - start[0]
        dy = goal[1] - start[1]
        if abs(dx) > 1e-6 and abs(dy) > 1e-6:
            return False
        samples = max(1, int(max(abs(dx), abs(dy)) / 25.0))
        for index in range(samples + 1):
            point = (
                start[0] + dx * index / samples,
                start[1] + dy * index / samples,
            )
            if not plan_map.can_place_robot(point):
                return False
    return True


def _raw_departure_point(point_mm: tuple[float, float]) -> tuple[float, float]:
    """原料区位于地图东侧，离场时保持作业航向向场内（世界 -X）横移。"""
    return (point_mm[0] - MISSION_RAW_DEPARTURE_DISTANCE_MM, point_mm[1])


def _choose_raw_departure_leg(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
) -> PlanningResult:
    """先校验固定横移段，再从离场点沿已有安全通道规划到粗加工区。"""
    departure = _raw_departure_point(start_mm)
    if not _direct_segment_is_safe(plan_map, start_mm, departure):
        # 固定横移是转向前提；受阻时不能用绕行或原地旋转替代。
        return PlanningResult(False, [], 0.0, "原料区横移离场段无法安全容纳底盘")

    via_points: tuple[tuple[float, float], ...] = ()
    direct_vias = ((departure[0], goal_mm[1]),)
    if _direct_axis_path_is_safe(plan_map, (departure, goal_mm)):
        via_points = ()
    elif _direct_axis_path_is_safe(plan_map, (departure, *direct_vias, goal_mm)):
        via_points = direct_vias
    else:
        # 横移后的续行仍复用原来的左右通道选择，中心锚点只作为安全回退。
        anchor_candidates: list[tuple[float, tuple[tuple[float, float], ...]]] = []
        for anchor in (LEFT_TURN_ANCHOR_MM, RIGHT_TURN_ANCHOR_MM):
            candidate_vias = _anchor_via_points(
                plan_map, departure, goal_mm, (anchor,)
            )
            if not candidate_vias:
                continue
            candidate = _plan_via_points(plan_map, departure, goal_mm, candidate_vias)
            if candidate.success:
                corner_cost = 250.0 * max(0, len(candidate.path_mm) - 2)
                anchor_candidates.append((
                    candidate.length_mm + corner_cost, candidate_vias,
                ))
        if anchor_candidates:
            via_points = min(anchor_candidates, key=lambda item: item[0])[1]
        else:
            via_points = _anchor_via_points(
                plan_map, departure, goal_mm, (CENTER_ANCHOR_MM,)
            )
    continuation = _plan_via_points(plan_map, departure, goal_mm, via_points)
    if not continuation.success:
        return continuation
    path = _deduplicate_points([start_mm, *continuation.path_mm])
    return PlanningResult(True, path, _path_length(path), continuation.reason)


def _raw_entry_staging_point(goal: tuple[float, float]) -> tuple[float, float]:
    return (goal[0] - MISSION_RAW_ENTRY_LATERAL_MM, goal[1])


def _raw_lateral_entry_leg(
    plan_map: PlannerMap, leg: PlanningResult, goal: tuple[float, float]
) -> PlanningResult:
    """保留全局选路，在原料区入口先向场内待靠，最后横移到动作点。"""
    if not leg.success:
        return leg
    staging = _raw_entry_staging_point(goal)
    path = list(leg.path_mm)
    vertical = next((i for i in range(len(path)-2, -1, -1)
        if abs(path[i][0]-RAW_SIDE_CORRIDOR_X_MM) < 1
        and abs(path[i+1][0]-path[i][0]) < 1
        and abs(path[i+1][1]-path[i][1]) > MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM), None)
    if vertical is not None:
        start = path[vertical]
        upward = path[vertical+1][1] > start[1]
        lane = MISSION_RAW_SIDE_CORRIDOR_X_MM if upward else RAW_SIDE_CORRIDOR_X_MM
        corner = (lane, start[1])
        transition = (lane, goal[1]+(-1 if upward else 1)*MISSION_RAW_ENTRY_TRANSITION_MM)
        path = path[:vertical] + [corner, transition, staging, goal]
    else:
        # 中心通道来车沿原水平线到待靠点，再按既有工作航向转身。
        path = path[:-1] + [staging, goal]
    path = _deduplicate_points(path)
    # 新增的入口段按实际工作航向检查完整车身，并遵守完整封路。
    reserve = (MISSION_RAW_ENTRY_ACCEPTANCE_MM*2**0.5
               + MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM + MISSION_QR_RAW_PIVOT_SAMPLE_MM/2)
    segments = list(zip(path, path[1:]))
    for i, (start, end) in enumerate(segments):
        yaw = (MISSION_DEBUG_RAW_APPROACH_YAW_DEG
               if vertical is not None or i == len(segments)-1
               else degrees(atan2(end[1]-start[1], end[0]-start[0])))
        # 长通行段仍由原全局规划验证；只校验替换后的局部尾段及入向侧线。
        if vertical is not None and i<vertical-1:
            continue
        if vertical is None and i<len(segments)-2:
            continue
        if vertical is not None and i==vertical-1:
            yaw = degrees(atan2(end[1]-start[1], end[0]-start[0]))
        for xy, _ in line_poses(start, end, yaw):
            if not all(plan_map.can_place_oriented_robot(xy, yaw+d, reserve, safety_margin_mm=0)
                       and _qr_raw_pivot_obstacles_clear(plan_map, xy, yaw+d, reserve)
                       for d in (-MISSION_CORNER_APPROACH_YAW_RESERVE_DEG, 0,
                                 MISSION_CORNER_APPROACH_YAW_RESERVE_DEG)):
                return PlanningResult(False, [], 0.0, "原料末段横移进场或侧通道扫掠受阻")
    return PlanningResult(True, path, _path_length(path), leg.reason)


def _choose_raw_approach_leg(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
) -> PlanningResult:
    """Choose the safest low-complexity approach to the raw area.

    The old implementation always forced the east-side via points.  That made
    the route depend on a hand-written branch even when the direct north
    corridor was open.  Evaluate both corridor orders and the unrestricted
    planner result, then prefer the shortest route with the fewest corners.
    """
    candidates: list[PlanningResult] = []
    candidate_vias = (
        ((RAW_SIDE_CORRIDOR_X_MM, start_mm[1]),
         (RAW_SIDE_CORRIDOR_X_MM, goal_mm[1])),
        ((start_mm[0], goal_mm[1]),),
        (),
    )
    for via_points in candidate_vias:
        candidate = _plan_via_points(plan_map, start_mm, goal_mm, via_points)
        if candidate.success:
            candidates.append(candidate)
    if not candidates:
        return PlanningResult(False, [], 0.0, "没有可行路线")
    # A 25 mm grid shortcut is not worth an additional chassis corner.  Make
    # turn complexity part of the decision instead of blindly preferring the
    # shortest geometric polyline.
    turn_penalty_mm = 250.0
    return min(
        candidates,
        key=lambda result: (
            result.length_mm + turn_penalty_mm * max(0, len(result.path_mm) - 2),
            result.length_mm,
        ),
    )


def _choose_storage_approach_leg(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
    second_visit: bool = False,
) -> PlanningResult:
    """Choose a safe storage approach using configured anchors when possible."""
    corridor_y = _storage_transit_y(plan_map)
    candidates: list[tuple[int, PlanningResult]] = []

    # 按离场点所在侧选择拐点：西侧离场优先走左侧通道，东侧离场优先走右侧通道，
    # 避免无必要地横穿中心并引入反向掉头。离场点接近中心时仍优先中心，
    # 侧向通道不可用时中心路线保留为安全候选。
    if start_mm[0] < CENTER_ANCHOR_MM[0]:
        preferred_anchor = LEFT_TURN_ANCHOR_MM
    elif start_mm[0] > CENTER_ANCHOR_MM[0]:
        preferred_anchor = RIGHT_TURN_ANCHOR_MM
    else:
        preferred_anchor = None

    def anchor_priority(anchor: tuple[float, float] | None) -> int:
        if preferred_anchor is None:
            return 0 if anchor is None else 1
        if anchor is None:
            return 1
        return 0 if anchor == preferred_anchor else 2

    center_vias = (
        (CENTER_ANCHOR_MM[0], start_mm[1]),
        CENTER_ANCHOR_MM,
        (CENTER_ANCHOR_MM[0], corridor_y),
        (goal_mm[0], corridor_y),
    )
    center_candidate = _plan_via_points(plan_map, start_mm, goal_mm, center_vias)
    center_points = [start_mm, *center_vias, goal_mm]
    if (center_candidate.success and
            center_candidate.path_mm == center_points and
            _direct_axis_path_is_safe(plan_map, tuple(center_points))):
        candidates.append((anchor_priority(None), center_candidate))

    for anchor in (LEFT_TURN_ANCHOR_MM, RIGHT_TURN_ANCHOR_MM):
        if _safe_navigation_anchor(plan_map, anchor) is None:
            continue
        anchor_vias = (
            (anchor[0], start_mm[1]),
            anchor,
            (anchor[0], corridor_y),
            (goal_mm[0], corridor_y),
        )
        candidate = _plan_via_points(plan_map, start_mm, goal_mm, anchor_vias)
        if not candidate.success or anchor not in candidate.path_mm:
            continue
        if max(point[1] for point in candidate.path_mm) > max(corridor_y, goal_mm[1]):
            continue
        candidates.append((anchor_priority(anchor), candidate))

    fallback_vias: list[tuple[tuple[float, float], ...]] = [
        ((goal_mm[0], start_mm[1]),),
        ((start_mm[0], corridor_y), (goal_mm[0], corridor_y)),
        ((RAW_SIDE_CORRIDOR_X_MM, corridor_y), (goal_mm[0], corridor_y)),
    ]
    if second_visit:
        fallback_vias.extend((
            ((STORAGE_SECOND_WEST_TURN_X_MM, start_mm[1]),
             (STORAGE_SECOND_WEST_TURN_X_MM, corridor_y),
             (goal_mm[0], corridor_y)),
            ((RAW_SIDE_CORRIDOR_X_MM, start_mm[1]),
             (RAW_SIDE_CORRIDOR_X_MM, corridor_y),
             (goal_mm[0], corridor_y)),
        ))
    for via_points in fallback_vias:
        candidate = _plan_via_points(plan_map, start_mm, goal_mm, via_points)
        if not candidate.success:
            continue
        if second_visit and (len(candidate.path_mm) < 3 or
                              candidate.path_mm[1] != via_points[0]):
            continue
        if max(point[1] for point in candidate.path_mm) <= max(corridor_y, goal_mm[1]):
            candidates.append((2, candidate))

    if not candidates:
        return PlanningResult(False, [], 0.0, "??????")
    turn_penalty_mm = 250.0
    return min(
        candidates,
        key=lambda item: (
            item[0],
            item[1].length_mm + turn_penalty_mm * max(0, len(item[1].path_mm) - 2),
            item[1].length_mm,
        ),
    )[1]


def _choose_storage_return_leg(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
) -> PlanningResult:
    """Choose a storage return that stays clear of the rough station."""
    corridor_y = _storage_transit_y(plan_map)
    candidates: list[tuple[int, PlanningResult]] = []

    rough = plan_map.station_regions.get("粗加工区")
    rough_clearance: tuple[float, float, float, float] | None = None
    if rough is not None:
        half_width = plan_map.config.robot_width_mm / 2.0
        half_length = plan_map.config.robot_length_mm / 2.0
        margin = plan_map.config.safety_margin_mm
        rough_clearance = (
            rough.x_min_mm - half_width,
            rough.x_max_mm + half_width,
            rough.y_min_mm - half_length,
            rough.y_max_mm + half_length,
        )

    def route_clears_rough(path: list[tuple[float, float]]) -> bool:
        if rough_clearance is None:
            return True
        x_min, x_max, y_min, y_max = rough_clearance
        for start, goal in zip(path, path[1:]):
            distance = hypot(goal[0] - start[0], goal[1] - start[1])
            samples = max(1, int(distance / 10.0))
            for index in range(samples + 1):
                point = (
                    start[0] + (goal[0] - start[0]) * index / samples,
                    start[1] + (goal[1] - start[1]) * index / samples,
                )
                if x_min <= point[0] <= x_max and y_min <= point[1] <= y_max:
                    return False
        return True

    def append_candidate(via_points: tuple[tuple[float, float], ...],
                         priority: int = 1) -> None:
        candidate = _plan_via_points(plan_map, start_mm, goal_mm, via_points)
        if (candidate.success and
                max(point[1] for point in candidate.path_mm) <=
                max(corridor_y, start_mm[1]) and
                route_clears_rough(candidate.path_mm)):
            candidates.append((priority, candidate))

    # Prefer the calibrated upper corner on the side of the final start
    # zone.  A shortest-path fallback can otherwise cross the centre lane and
    # make the chassis reverse its heading by 180 degrees at the west side.
    preferred_anchor = (
        LEFT_TURN_ANCHOR_MM
        if goal_mm[0] < CENTER_ANCHOR_MM[0]
        else RIGHT_TURN_ANCHOR_MM
    )
    if _safe_navigation_anchor(plan_map, preferred_anchor) is not None:
        if preferred_anchor == LEFT_TURN_ANCHOR_MM and rough_clearance is not None:
            lower_blocker_y = min(
                (rect.y_min_mm for rect in plan_map.forbidden_rects),
                default=rough_clearance[2],
            )
            bottom_lane_y = lower_blocker_y - plan_map.config.robot_length_mm / 2.0 \
                - plan_map.config.safety_margin_mm - 10.0
            preferred_vias = (
                (start_mm[0], corridor_y),
                (preferred_anchor[0], corridor_y),
                preferred_anchor,
                (preferred_anchor[0], bottom_lane_y),
                (goal_mm[0], bottom_lane_y),
            )
        else:
            # 右上锚点X=2000只作拓扑选择；其南向车身外廓距黄块不足。
            # 返程沿已有原料侧通道，给圆角/原地转向和后续直线留出实体空间。
            return_lane_x = RAW_SIDE_CORRIDOR_X_MM
            preferred_vias = (
                (start_mm[0], corridor_y),
                (return_lane_x, corridor_y),
                (return_lane_x, preferred_anchor[1]),
                (return_lane_x, goal_mm[1]),
            )
        append_candidate(preferred_vias, priority=0)

    for via_points in (
        (),
        ((start_mm[0], corridor_y), (goal_mm[0], corridor_y)),
        ((start_mm[0], corridor_y), (RAW_SIDE_CORRIDOR_X_MM, corridor_y)),
    ):
        append_candidate(via_points, priority=1)

    if not candidates:
        return PlanningResult(False, [], 0.0, "没有避开暂存区的可行返回路线")
    return min(candidates, key=lambda item: (
        item[0],
        item[1].length_mm + 250.0 * max(0, len(item[1].path_mm) - 2),
        item[1].length_mm,
    ))[1]


def _build_execution_waypoints(
    start_mm: tuple[float, float],
    start_yaw_deg: float,
    waypoints: list[MissionWaypoint],
    legs: list[PlanningResult],
) -> list[ExecutionWaypoint]:
    execution: list[ExecutionWaypoint] = []
    previous_point = start_mm
    previous_yaw = _normalize_yaw(start_yaw_deg)

    for stage_id, (stage, leg) in enumerate(zip(waypoints, legs), start=1):
        previous_stage = waypoints[stage_id - 2] if stage_id > 1 else None
        raw_departure_point = (
            _raw_departure_point(previous_stage.point_mm)
            if previous_stage is not None and previous_stage.action == "PICK_RAW"
            else None
        )
        second_storage = stage.action == "PLACE_STORAGE" and stage.batch == 2
        storage_turn_point = leg.path_mm[1] if second_storage else None
        storage_anchor_point = next(
            (anchor for anchor in (LEFT_TURN_ANCHOR_MM, RIGHT_TURN_ANCHOR_MM)
             if any(_same_point(anchor, point) for point in leg.path_mm)),
            None,
        )
        storage_anchor_heading = None
        if storage_anchor_point is not None:
            storage_anchor_heading = (
                LEFT_TURN_ANCHOR_YAW_DEG
                if _same_point(storage_anchor_point, LEFT_TURN_ANCHOR_MM)
                else RIGHT_TURN_ANCHOR_YAW_DEG
            )
        # 扫码直达只保留一个目标；绕行自带南侧对准点和最后45mm对位。
        # 不再插入通用靠近点，避免重新拆出短横移及同坐标空转向。
        if stage.action == "SCAN_QR":
            path_with_approach, approach_point = list(leg.path_mm), None
        elif stage.action == "PICK_RAW":
            path_with_approach=list(leg.path_mm)
            approach_point=_raw_entry_staging_point(stage.point_mm)
        else:
            approach_distance = (
                STORAGE_APPROACH_DISTANCE_MM
                if stage.action == "PLACE_STORAGE"
                else APPROACH_DISTANCE_MM
            )
            path_with_approach, approach_point = _insert_approach_point(
                leg.path_mm, approach_distance
            )
        protected = tuple(
            p for p in (approach_point, storage_turn_point,
                        raw_departure_point,
                        leg.path_mm[-3] if stage.action == "PICK_RAW" and len(leg.path_mm)>3 else None,
                        leg.path_mm[-2] if stage.action == 'SCAN_QR' and
                        leg.reason.startswith('扫码绕行') and len(leg.path_mm)>2 else None)
            if p is not None
        )
        sampled = _resample_path(path_with_approach, protected)
        # Service legs may keep the current heading for short corrections,
        # but every long segment is aligned to its travel axis below.  This
        # lets the chassis use forward/reverse motion through long corridors
        # and reserves mecanum lateral translation for the final short settle.
        storage_anchor_route = (
            stage.action == "PLACE_STORAGE" and storage_anchor_point is not None
        )
        # A measured storage turn anchor is also a work-area safety pose. Keep
        # its established forward entry heading; the generic scorer applies
        # to ordinary corridor legs without this physical constraint.
        # The second-batch center point remains protected for resampling and
        # stopping, but its final storage heading must not bias the whole
        # corridor's forward/reverse mode selection.
        protected_headings = ()
        if storage_anchor_point is not None and storage_anchor_heading is not None:
            protected_headings += ((storage_anchor_point, storage_anchor_heading),)
        # Keep the established forward entry on anchored storage routes, but
        # never force a U-turn at the first departure segment.  This retains
        # the work-side clearance geometry while allowing a reverse exit when
        # the preceding rough-area heading is exactly opposite to the lane.
        # Score the complete anchored leg as well.  Forcing FORWARD here can
        # make the first northbound segment oppose the rough-area heading and
        # emit a 180-degree TURN_IN_PLACE before the left corner.
        leg_motion = _segment_motion_for_path(
            sampled, previous_yaw, protected_headings
        )
        if storage_anchor_route and len(sampled) >= 2:
            departure_index = 1
            if storage_anchor_point is not None:
                for index, candidate in enumerate(sampled[1:], start=1):
                    if _same_point(candidate, storage_anchor_point):
                        departure_index = index
                        break
            departure_start = sampled[departure_index - 1]
            departure_end = sampled[departure_index]
            first_travel_yaw = _normalize_yaw(degrees(atan2(
                departure_end[1] - departure_start[1],
                departure_end[0] - departure_start[0],
            )))
            forward_turn = _angle_distance(
                previous_yaw, _yaw_for_segment(first_travel_yaw, "FORWARD")
            )
            reverse_turn = _angle_distance(
                previous_yaw, _yaw_for_segment(first_travel_yaw, "REVERSE")
            )
            if forward_turn >= 150.0 and reverse_turn < forward_turn:
                leg_motion = "REVERSE"
        storage_entry_yaw = stage.yaw_deg
        continuous_heading = stage.action in (
            "FINISH", "PLACE_ROUGH", "PLACE_STORAGE"
        ) or (
            stage.action == "PICK_RAW" and stage.batch == 2
        )
        # FINISH uses the same least-turning motion selection as every other
        # corridor leg.  A blanket reverse convention can make the first
        # return segment exactly opposite to the current storage heading and
        # insert the 180-degree turn that the route is meant to avoid.
        for point_index, point in enumerate(sampled[1:], start=1):
            terminal = point_index == len(sampled) - 1
            approach = _same_point(point, approach_point) and not terminal
            raw_departure = _same_point(point, raw_departure_point) and not terminal
            distance = hypot(point[0] - previous_point[0], point[1] - previous_point[1])
            travel_yaw = _normalize_yaw(degrees(atan2(
                point[1] - previous_point[1],
                point[0] - previous_point[0],
            )))
            long_translation = distance > SHORT_TRANSLATION_MM
            axis_heading_required = long_translation and distance > 1e-6
            terminal_service_turn_required = (
                terminal
                and stage.action not in ("FINISH", "SCAN_QR")
                and axis_heading_required
                and min(
                    _angle_distance(stage.yaw_deg, travel_yaw),
                    abs(_angle_distance(stage.yaw_deg, travel_yaw) - 180.0),
                ) > SMALL_TURN_DEADBAND_DEG
            )
            # 暂存入口最后短平移不足以承载大角度旋转时，先在安全点原地转向，
            # 再以工作航向进入最终动作点，避免边平移边旋转造成入口过冲。
            storage_short_terminal_turn_required = (
                terminal
                and stage.action == "PLACE_STORAGE"
                and not axis_heading_required
                and min(
                    _angle_distance(stage.yaw_deg, previous_yaw),
                    abs(_angle_distance(stage.yaw_deg, previous_yaw) - 180.0),
                ) > SMALL_TURN_DEADBAND_DEG
            )
            if terminal:
                # Only the actual action/docking point applies the service
                # heading.  Its translation mode is chosen to match the
                # approach direction, keeping the work area on the chassis'
                # right side without adding a premature U-turn.
                if axis_heading_required and (
                        stage.action == "FINISH" or terminal_service_turn_required):
                    # Align long terminal motion to the travel axis. Service
                    # actions turn at the target after the chassis has stopped.
                    yaw_deg = _yaw_for_segment(travel_yaw, leg_motion)
                else:
                    yaw_deg = stage.yaw_deg
                if (stage.action == "PLACE_ROUGH" and
                        _angle_distance(yaw_deg, travel_yaw) >= 89.0):
                    # Fuse the final right-angle turn with arrival at the
                    # rough-processing action point.  Keep the established
                    # corridor motion while FieldNavigation rotates and
                    # settles at the same target before the action starts.
                    motion = leg_motion
                else:
                    motion = leg_motion if continuous_heading else (
                        "REVERSE" if _angle_distance(yaw_deg, travel_yaw) > 90.0
                        else "FORWARD"
                    )
            elif approach:
                # An approach marker is still part of the corridor.  Keep the
                # leg's motion mode and heading continuous; the service yaw is
                # applied only at the terminal action point.
                motion = leg_motion
                yaw_deg = (
                    _yaw_for_segment(travel_yaw, motion)
                    if axis_heading_required else previous_yaw
                ) if continuous_heading else _yaw_for_segment(travel_yaw, motion)
            else:
                # Ordinary points follow the current straight route segment;
                # 90-degree map corners therefore produce real 90-degree
                # turns, as expected for the competition map.
                # Rough-processing targets are approached from below on the
                # west side. Keep the service heading (-90 deg) and reverse
                # north so the work area stays on the chassis right side.
                if (
                    stage.action == "PLACE_ROUGH"
                    and abs(travel_yaw - 90.0) <= 20.0
                    and point[0] <= 350.0
                ):
                    yaw_deg, motion = stage.yaw_deg, "REVERSE"
                else:
                    motion = leg_motion
                    yaw_deg = (
                        _yaw_for_segment(travel_yaw, motion)
                        if axis_heading_required else previous_yaw
                    ) if continuous_heading else _yaw_for_segment(travel_yaw, motion)

            storage_entry_reverse = (
                storage_anchor_route
                and abs(travel_yaw) <= 1e-6
                and point[0] > storage_anchor_point[0]
            )
            if storage_entry_reverse:
                yaw_deg, motion = storage_entry_yaw, "REVERSE"
            elif (storage_anchor_point is not None and
                  storage_anchor_heading is not None and
                  _same_point(point, storage_anchor_point)):
                # Keep the measured anchor heading on arrival.  This lets a
                # rough-area departure enter the left corner in reverse when
                # the anchor is configured at -90 degrees, without adding a
                # compensating 180-degree turn at the corner.
                yaw_deg = storage_anchor_heading
                motion = leg_motion

            if not terminal and not continuous_heading:
                yaw_deg = select_translation_yaw(
                    yaw_deg, previous_yaw, distance_mm=distance
                )
            raw_entry_transition = (
                stage.action == "PICK_RAW" and approach
                and distance <= MISSION_RAW_ENTRY_TRANSITION_MM*2
                and _angle_distance(previous_yaw, stage.yaw_deg) < 1e-6
            )
            if raw_entry_transition:
                # 侧通道只向场内平移，保持原料工作航向到待靠点。
                yaw_deg = stage.yaw_deg
            yaw_deg = _apply_heading_deadband(previous_yaw, yaw_deg)
            if terminal or approach:
                if (terminal and stage.action == "PLACE_ROUGH" and
                        _angle_distance(yaw_deg, travel_yaw) >= 89.0):
                    motion = leg_motion
                elif terminal and stage.action in ("FINISH", "PICK_RAW"):
                    motion = leg_motion
                else:
                    motion = leg_motion if continuous_heading else (
                        "REVERSE" if _angle_distance(yaw_deg, travel_yaw) > 90.0
                        else "FORWARD"
                    )
            if storage_entry_reverse:
                yaw_deg, motion = storage_entry_yaw, "REVERSE"

            if continuous_heading and not terminal and not axis_heading_required:
                # Keep the current heading only for short corrections. Long
                # segments must align the chassis with their travel axis.
                yaw_deg = previous_yaw
                motion = leg_motion
            if stage.action == "SCAN_QR":
                # 二维码入口的斜线和短纵向修正由麦轮平移完成，保持进入扫码区
                # 的车头航向，不为路径切线额外插入原地旋转。
                yaw_deg = previous_yaw
            if raw_departure:
                # 固定横移段保持原料作业航向，即使调整横移距离超过短平移
                # 阈值，也不能在尚未离开原料区时插入旋转。
                yaw_deg = previous_yaw
            turn_deg = _normalize_turn_delta(previous_yaw, yaw_deg)

            # Grid paths can contain short 45-degree diagonals.  Treat those
            # as translation instead of inserting a visible heading change;
            # only deliberate cardinal/service turns become turn points.
            terminal_raw_service_turn = (
                terminal and stage.action == "PICK_RAW" and stage.batch == 2
            )
            if (abs(turn_deg) >= 70.0 and
                    (not continuous_heading or axis_heading_required or
                     terminal_raw_service_turn or
                     storage_short_terminal_turn_required) and
                    stage.action != "SCAN_QR" and
                    not (terminal and stage.action == "PLACE_ROUGH")):
                turn_point = (
                    point if terminal and stage.action == "PLACE_ROUGH"
                    else previous_point
                )
                execution.append(ExecutionWaypoint(
                    point_mm=turn_point,
                    yaw_deg=yaw_deg,
                    timeout_ms=12000,
                    acceptance_mm=(MISSION_STORAGE_TURN_ACCEPTANCE_MM
                                   if stage.action == "PLACE_STORAGE"
                                   else STOP_ACCEPTANCE_MM),
                    flags=("TURN_IN_PLACE",),
                    action="NONE",
                    action_arg=0,
                    stage_id=stage_id,
                    stage=stage.stage,
                    motion=leg_motion,
                    turn_deg=turn_deg,
                ))
                previous_yaw = yaw_deg
                turn_deg = 0.0

            if raw_departure:
                # 100 mm 横移不能使用同为 100 mm 的经过点容差，否则底盘
                # 可能在起点直接放行；独立停靠到位后才启动后续转向。
                flags = ("STOP_ACTION",)
            elif terminal:
                flags = (
                    ("STOP_ACTION", "IGNORE_YAW")
                    if stage.action == "FINISH"
                    else ("STOP_ACTION",)
                )
            else:
                flags = (
                    ("PASS_THROUGH", "APPROACH")
                    if approach else ("PASS_THROUGH",)
                )
            if motion == "REVERSE" and "REVERSE" not in flags:
                flags = tuple(flags) + ("REVERSE",)
            storage_turn_stop = second_storage and _same_point(point, storage_turn_point)
            if storage_turn_stop:
                flags = tuple(flag for flag in flags if flag != "PASS_THROUGH") + ("STOP_ACTION",)
            timeout_ms = _execution_timeout_ms(
                distance, terminal or storage_turn_stop or raw_departure,
                yaw_deg - previous_yaw
            )
            if second_storage:
                # The tighter 10 mm tolerance also takes longer to reach at
                # pass-through points under the proportional controller.
                # This is a deadline, not an additional dwell at the point.
                timeout_ms = max(STORAGE_SECOND_MIN_TIMEOUT_MS, timeout_ms)
            execution.append(ExecutionWaypoint(
                point_mm=point,
                yaw_deg=yaw_deg,
                timeout_ms=timeout_ms,
                acceptance_mm=(MISSION_RAW_ENTRY_ACCEPTANCE_MM
                               if stage.action == "PICK_RAW" and (terminal or approach)
                               else MISSION_RAW_DEPARTURE_ACCEPTANCE_MM
                               if raw_departure
                               else STORAGE_SECOND_ACCEPTANCE_MM
                               if (second_storage and terminal)
                               else STORAGE_SECOND_ACCEPTANCE_MM
                               if storage_turn_stop and second_storage
                               else MISSION_STORAGE_TURN_ACCEPTANCE_MM
                               if storage_turn_stop
                               else MISSION_QR_STOP_ACCEPTANCE_MM
                               if terminal and stage.action == "SCAN_QR"
                               else STOP_ACCEPTANCE_MM
                               if terminal
                               else MISSION_STORAGE_PASS_THROUGH_ACCEPTANCE_MM
                               if stage.action == "PLACE_STORAGE"
                               else PASS_THROUGH_ACCEPTANCE_MM),
                flags=flags,
                action=("NONE" if terminal_service_turn_required else
                        stage.action if terminal else "NONE"),
                action_arg=stage.action_arg if terminal else 0,
                stage_id=stage_id,
                stage=stage.stage,
                motion=motion,
                turn_deg=turn_deg,
            ))
            # 中途停车点只确认位置，不提前执行最终暂存作业航向；后续长段
            # 会按实际通行轴向转弯，最终作业点再单独完成航向对准。
            if terminal_service_turn_required:
                service_turn_deg = _normalize_turn_delta(yaw_deg, stage.yaw_deg)
                execution.append(ExecutionWaypoint(
                    point_mm=point, yaw_deg=stage.yaw_deg, timeout_ms=12000,
                    acceptance_mm=STOP_ACCEPTANCE_MM,
                    flags=("TURN_IN_PLACE",), action="NONE", action_arg=0,
                    stage_id=stage_id, stage=stage.stage,
                    motion=leg_motion, turn_deg=service_turn_deg,
                ))
                action_flags = ("STOP_ACTION",)
                if motion == "REVERSE":
                    action_flags = action_flags + ("REVERSE",)
                execution.append(ExecutionWaypoint(
                    point_mm=point, yaw_deg=stage.yaw_deg, timeout_ms=12000,
                    acceptance_mm=STOP_ACCEPTANCE_MM,
                    flags=action_flags, action=stage.action,
                    action_arg=stage.action_arg, stage_id=stage_id,
                    stage=stage.stage, motion=leg_motion, turn_deg=0.0,
                ))
                previous_yaw = stage.yaw_deg
            previous_point = point
            if not terminal_service_turn_required:
                previous_yaw = yaw_deg
            if raw_departure:
                # 在横移停靠点完成下一条长直线所需的转向。其前面可能还有
                # 很短的通道坐标修正，保留该点并用麦轮平移完成，不能把转向
                # 延后到该修正点，更不能提前到原料作业点。
                continuation_segments = list(zip(
                    sampled[point_index:], sampled[point_index + 1:]
                ))
                turn_start, turn_end = next(
                    ((start, end) for start, end in continuation_segments
                     if hypot(end[0] - start[0], end[1] - start[1]) > SHORT_TRANSLATION_MM),
                    continuation_segments[0],
                )
                departure_yaw = _yaw_for_segment(_normalize_yaw(degrees(atan2(
                    turn_end[1] - turn_start[1], turn_end[0] - turn_start[0],
                ))), leg_motion)
                departure_turn = _normalize_turn_delta(previous_yaw, departure_yaw)
                if abs(departure_turn) >= 70.0:
                    execution.append(ExecutionWaypoint(
                        point_mm=point, yaw_deg=departure_yaw, timeout_ms=12000,
                        acceptance_mm=MISSION_RAW_DEPARTURE_ACCEPTANCE_MM,
                        flags=("TURN_IN_PLACE",), action="NONE", action_arg=0,
                        stage_id=stage_id, stage=stage.stage,
                        motion=leg_motion, turn_deg=departure_turn,
                    ))
                    previous_yaw = departure_yaw

    # A turn point is normally inserted at the previous execution point.  If
    # that point was emitted as PASS_THROUGH, the route runner can start the
    # turn in the same control cycle while the chassis is still carrying
    # translation speed.  Storage lanes are narrow, so make only those
    # immediate pre-turn points explicit stop points; long straight storage
    # segments remain pass-through and keep their throughput.
    for index in range(len(execution) - 1):
        current = execution[index]
        following = execution[index + 1]
        if (current.stage_id == following.stage_id and
                current.action == "NONE" and
                current.stage.endswith("STORAGE") and
                "PASS_THROUGH" in current.flags and
                "TURN_IN_PLACE" in following.flags and
                _same_point(current.point_mm, following.point_mm)):
            stop_flags = tuple(
                flag for flag in current.flags
                if flag not in ("PASS_THROUGH", "APPROACH")
            ) + ("STOP_ACTION",)
            execution[index] = ExecutionWaypoint(
                point_mm=current.point_mm,
                yaw_deg=current.yaw_deg,
                timeout_ms=max(
                    current.timeout_ms,
                    _execution_timeout_ms(0.0, True),
                ),
                acceptance_mm=MISSION_STORAGE_TURN_ACCEPTANCE_MM,
                flags=stop_flags,
                action=current.action,
                action_arg=current.action_arg,
                stage_id=current.stage_id,
                stage=current.stage,
                motion=current.motion,
                turn_deg=current.turn_deg,
            )

    return _separate_rough_entry_turns(execution)


def _separate_rough_entry_turns(
    execution: list[ExecutionWaypoint],
) -> list[ExecutionWaypoint]:
    """将粗加工末端短段的大角度航向调整拆为安全点转向、工作航向平移。"""
    if not MISSION_ROUGH_ENTRY_TURN_ENABLE:
        return execution
    result: list[ExecutionWaypoint] = []
    for waypoint in execution:
        previous = result[-1] if result else None
        if (waypoint.action == "PLACE_ROUGH" and previous is not None
                and previous.stage_id == waypoint.stage_id
                and previous.action == "NONE" and "APPROACH" in previous.flags
                and "PASS_THROUGH" in previous.flags
                and 0.0 < hypot(waypoint.point_mm[0] - previous.point_mm[0],
                                waypoint.point_mm[1] - previous.point_mm[1]) <= SHORT_TRANSLATION_MM
                and _angle_distance(previous.yaw_deg, waypoint.yaw_deg) >= 70.0):
            # 旧 APPROACH 在转向前会启动伸缩预备；将其移到转向之后，
            # 复用路线既有预备和控制权门禁，不让伸出的机械臂参与车体旋转。
            acceptance = min(previous.acceptance_mm, MISSION_ROUGH_ENTRY_TURN_ACCEPTANCE_MM)
            result[-1] = replace(previous, acceptance_mm=acceptance,
                                 flags=tuple(flag for flag in previous.flags if flag != "APPROACH"))
            result.append(replace(
                previous, yaw_deg=waypoint.yaw_deg, timeout_ms=12000,
                # 转向自身不满足连续点条件，APPROACH 只在转向完成后
                # 允许下一动作启动预备，复用已有路线交接而不增加空行程。
                acceptance_mm=acceptance, flags=("TURN_IN_PLACE", "APPROACH"),
                turn_deg=_normalize_turn_delta(previous.yaw_deg, waypoint.yaw_deg),
            ))
            waypoint = replace(waypoint, turn_deg=0.0)
        result.append(waypoint)
    return result


def qr_raw_pivot_poses(entry: tuple[float, float]) -> list[tuple[tuple[float, float], float]]:
    """兼容原函数名；输入原直角交点，返回移向通道中部的切向圆角。"""
    radius = MISSION_QR_RAW_PIVOT_RADIUS_MM
    x = entry[0]+MISSION_QR_RAW_PIVOT_LANE_SHIFT_MM
    y = entry[1]+MISSION_QR_RAW_PIVOT_ROW_SHIFT_MM-radius
    count = ceil(90/MISSION_QR_RAW_PIVOT_SAMPLE_DEG)
    return [((x+radius-radius*cos(a), y+radius*sin(a)), 90-degrees(a))
            for a in (radians(90*i/count) for i in range(count+1))]


def _qr_raw_pivot_obstacles_clear(plan_map: PlannerMap, center_mm: tuple[float, float],
                                  yaw_deg: float, extra_margin_mm: float) -> bool:
    """局部旋转/圆角按封路中心圆形实物检查车身；相切也拒绝，余量含采样补偿。"""
    a = radians(yaw_deg)
    c, s = cos(a), sin(a)
    half_length = plan_map.config.robot_length_mm/2
    half_width = plan_map.config.robot_width_mm/2
    raw = plan_map.semicircle_regions.get("原料区")
    if raw is not None:
        dx,dy = raw.center_mm[0]-center_mm[0],raw.center_mm[1]-center_mm[1]
        gx=max(0.0,abs(c*dx+s*dy)-half_length)
        gy=max(0.0,abs(-s*dx+c*dy)-half_width)
        if hypot(gx,gy) <= raw.radius_mm+extra_margin_mm:
            return False
    radius = MISSION_QR_RAW_PIVOT_OBSTACLE_DIAMETER_MM/2+extra_margin_mm
    for closure in plan_map.closures:
        dx, dy = closure.center_mm[0]-center_mm[0], closure.center_mm[1]-center_mm[1]
        # 转至车体坐标，求圆心到实体矩形最近点的距离，保留圆角外可用空间。
        gap_x = max(0.0, abs(c*dx+s*dy)-half_length)
        gap_y = max(0.0, abs(-s*dx+c*dy)-half_width)
        # 1e-9mm仅抵消坐标旋转的浮点误差，防止相切被舍入成可通行。
        if hypot(gap_x, gap_y)-radius <= 1e-9:
            return False
    return True


def _apply_qr_raw_pivot(plan_map: PlannerMap, execution: list[ExecutionWaypoint]) -> tuple[list[ExecutionWaypoint], str]:
    """只改二维码后第一批原料的中心右弯；障碍或形状不匹配时保留原动作。"""
    if not MISSION_QR_RAW_PIVOT_ENABLE:
        return execution, ""
    # 固件仍检查固定场地实体；固定禁行区不能删除/修改，额外实物另作局部扫掠检查。
    from .map_config import make_default_map
    standard = make_default_map()
    if (plan_map.config.width_mm != standard.config.width_mm
            or plan_map.config.height_mm != standard.config.height_mm
            or plan_map.config.robot_width_mm != standard.config.robot_width_mm
            or plan_map.config.robot_length_mm != standard.config.robot_length_mm):
        return execution, "；中心圆角场地或车体尺寸不匹配，保留原地转向"
    fixed_rects = standard.all_blocking_rects()
    if not all(rect in plan_map.all_blocking_rects() for rect in fixed_rects):
        return execution, "；中心圆角固定禁行区已修改，保留原地转向"
    qr_index = next((i for i, p in enumerate(execution) if p.action == "SCAN_QR"), None)
    raw_index = next((i for i, p in enumerate(execution) if p.action == "PICK_RAW"), None)
    if qr_index is None or raw_index is None:
        return execution, ""
    for index in range(qr_index + 3, raw_index - 1):
        incoming, turn, outgoing = execution[index-1:index+2]
        qr, setup = execution[index-3:index-1]
        if (incoming.action != "NONE" or turn.action != "NONE" or outgoing.action != "NONE"
                or qr.action != "SCAN_QR" or setup.action != "NONE"
                or setup.flags != ("TURN_IN_PLACE",) or setup.yaw_deg != 90.0
                or not _same_point(qr.point_mm, setup.point_mm)
                or setup.stage_id != incoming.stage_id
                or incoming.point_mm[0] != setup.point_mm[0]
                or incoming.point_mm[1] - setup.point_mm[1] < 200
                or incoming.stage_id != turn.stage_id or turn.stage_id != outgoing.stage_id
                or execution[raw_index].stage_id != turn.stage_id
                or execution[raw_index].action_arg != 1
                or incoming.yaw_deg != 90.0 or turn.yaw_deg != 0.0
                or outgoing.yaw_deg != 0.0 or "TURN_IN_PLACE" not in turn.flags
                or not _same_point(incoming.point_mm, turn.point_mm)
                or incoming.point_mm[1] != outgoing.point_mm[1]
                or "APPROACH" in incoming.flags
                or outgoing.point_mm[0] - turn.point_mm[0] < 400):
            continue
        entry = incoming.point_mm
        poses = qr_raw_pivot_poses(entry)
        endpoint = poses[-1][0]
        startpoint = poses[0][0]
        # 红块表示整通道禁走，实物仅在标记中心；只为本圆角建立实体碰撞视图。
        # 普通A*仍使用原地图的大红块，完整禁行区与额外实体均不缩小，也不改写原地图。
        collision_map = replace(plan_map, closures=[])

        def can_place_trial_body(center_mm, yaw_deg, extra_margin_mm):
            """固定/额外禁行矩形与封路中心圆形实物均须通过实体检查。"""
            return (collision_map.can_place_oriented_robot(center_mm, yaw_deg, extra_margin_mm,
                        safety_margin_mm=MISSION_QR_RAW_PIVOT_CLEARANCE_MM)
                    and _qr_raw_pivot_obstacles_clear(plan_map, center_mm, yaw_deg,
                        extra_margin_mm+MISSION_QR_RAW_PIVOT_CLEARANCE_MM))

        body_radius = hypot(plan_map.config.robot_length_mm,plan_map.config.robot_width_mm)/2
        # 北向接近覆盖原线到偏移入口线的过渡、停车残差、航向误差和采样间位移。
        approach_count = ceil((startpoint[1]-setup.point_mm[1])/MISSION_QR_RAW_PIVOT_SAMPLE_MM)
        approach_center = (setup.point_mm[0]+startpoint[0])/2
        approach_extra = (abs(startpoint[0]-setup.point_mm[0])/2 + MISSION_QR_RAW_PIVOT_SAMPLE_MM/2
            + max(MISSION_CORNER_APPROACH_TRACK_RESERVE_MM,
                  min(setup.acceptance_mm,MISSION_QR_TRANSIT_TURN_ACCEPTANCE_MM)*2**0.5))
        if approach_count <= 0 or not all(can_place_trial_body(
                (approach_center, setup.point_mm[1]+i*(startpoint[1]-setup.point_mm[1])/approach_count),
                90+d, approach_extra)
                for i in range(approach_count+1)
                for d in (-MISSION_CORNER_APPROACH_YAW_RESERVE_DEG,0,
                          MISSION_CORNER_APPROACH_YAW_RESERVE_DEG)):
            return execution, "；中心圆角接近走廊受阻，保留原地转向"
        from .corners import line_poses
        prepare_start = (startpoint[0],startpoint[1]-MISSION_CORNER_PRESTEER_MAX_MM)
        if not all(can_place_trial_body(p,yaw+d,approach_extra)
                   for p,yaw in line_poses(prepare_start,startpoint,90)
                   for d in (-MISSION_QR_RAW_PIVOT_YAW_ENVELOPE_DEG,0,
                              MISSION_QR_RAW_PIVOT_YAW_ENVELOPE_DEG)):
            return execution, "；中心圆角预转车身扫掠受阻，保留原地转向"
        # 圆角名义旋转矩形与实际实体保持独立验证。
        # 圆角中车心与车体同步转动，半步角点位移补偿覆盖采样缝隙中的圆形实物。
        sample_margin = (MISSION_QR_RAW_PIVOT_RADIUS_MM+body_radius)*radians(MISSION_QR_RAW_PIVOT_SAMPLE_DEG)/2
        if not all(can_place_trial_body(p, yaw, sample_margin) for p, yaw in poses):
            return execution, "；中心圆角实体扫掠受阻，保留原地转向"
        # 出口前移和后续合流均检查完整名义车身；运行时航向/脱轨保护由下位机继续负责。
        exit_count = ceil(MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM/MISSION_QR_RAW_PIVOT_SAMPLE_MM)
        sweep = [((endpoint[0]+i*MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM/exit_count,endpoint[1]),0)
                 for i in range(exit_count+1)]
        exit_end = (endpoint[0]+MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM,endpoint[1])
        merge_count = ceil(hypot(outgoing.point_mm[0]-exit_end[0],outgoing.point_mm[1]-exit_end[1])/MISSION_QR_RAW_PIVOT_SAMPLE_MM)
        merge = [((exit_end[0]+i*(outgoing.point_mm[0]-exit_end[0])/merge_count,
                   exit_end[1]+i*(outgoing.point_mm[1]-exit_end[1])/merge_count),0)
                 for i in range(merge_count+1)]
        if not all(can_place_trial_body(p, yaw, MISSION_QR_RAW_PIVOT_SAMPLE_MM/2) for p, yaw in sweep+merge):
            return execution, "；中心圆角实体扫掠受阻，保留原地转向"
        pivot = replace(turn, point_mm=endpoint, flags=("PASS_THROUGH", "PIVOT_BR_CW"),
                        acceptance_mm=int(MISSION_QR_RAW_PIVOT_TRACK_ERROR_MM),
                        motion="FORWARD", turn_deg=-90.0,
                        corner_radius_mm=int(MISSION_QR_RAW_PIVOT_RADIUS_MM), corner_sweep_deg=-90.0,
                        timeout_ms=max(incoming.timeout_ms, turn.timeout_ms))
        result = execution[:index-1] + [pivot] + execution[index+1:]
        # 扫码点和后续转向各自收紧容差，北向窄通道不沿用普通作业停车宽容差。
        # 只收紧扫码完成后的转向对位，不改变启动直达速度和稳定圆角几何。
        result[index-2] = replace(setup, acceptance_mm=min(
            setup.acceptance_mm, MISSION_QR_TRANSIT_TURN_ACCEPTANCE_MM))
        return result, "；中心右弯启用通道中部连续圆角试验；扫码后转向使用独立精确对位"
    return execution, "；本路线不满足中心偏心右弯试验形状，保留原动作"


def plan_task_route(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    task_text: str | tuple[float, float] | None = None,
    goal_mm: tuple[float, float] | None = None,
) -> MissionRouteResult:
    # The route carries only the fixed action sequence. The 12 QR digits are
    # read by the legacy Camera_Revice link after the vehicle reaches SCAN_QR.
    # Also accept the old positional (map, start, goal) form.
    if goal_mm is None:
        if isinstance(task_text, (tuple, list)):
            goal_mm = (float(task_text[0]), float(task_text[1]))
            task_text = None
        elif task_text is None:
            goal_mm = start_mm
        else:
            raise ValueError("终点坐标不能为空")
    task = (
        TaskCode.from_camera()
        if task_text is None or not str(task_text).strip()
        else parse_task_code(str(task_text))
    )
    start_pose = _zone_pose(plan_map, start_mm)
    goal_pose = _zone_pose(plan_map, goal_mm)
    # The GUI uses the zone only as a selector. Execution always uses the
    # prescribed docking corner for deterministic physical placement.
    start_mm = start_pose.point_mm
    goal_mm = goal_pose.point_mm
    waypoints = _build_waypoints(
        plan_map,
        task,
        start_pose.yaw_deg,
        goal_mm,
        goal_pose.yaw_deg,
    )
    path_mm: list[tuple[float, float]] = []
    legs: list[PlanningResult] = []
    total_length = 0.0
    previous = start_mm

    for index, waypoint in enumerate(waypoints, start=1):
        previous_stage = waypoints[index - 2] if index > 1 else None
        via_points: tuple[tuple[float, float], ...] = ()
        # Raw and storage approaches compare corridor alternatives rather
        # than forcing a midpoint that can become a detour after a closure.
        forced_leg: PlanningResult | None = None
        if waypoint.action == "SCAN_QR":
            forced_leg = _choose_qr_approach_leg(
                plan_map, previous, waypoint.point_mm, waypoint.yaw_deg)
        elif (previous_stage is not None and
                previous_stage.action == "SCAN_QR" and
                waypoint.action == "PICK_RAW"):
            forced_leg = _choose_raw_approach_leg(
                plan_map, previous, waypoint.point_mm
            )
        elif waypoint.action == "PLACE_STORAGE":
            forced_leg = _choose_storage_approach_leg(
                plan_map, previous, waypoint.point_mm, second_visit=waypoint.batch == 2
            )
        elif (previous_stage is not None and
              previous_stage.action == "PLACE_STORAGE" and
              waypoint.action == "PICK_RAW" and
              waypoint.batch == 2):
            # Keep the whole horizontal transit at the safe lane height.
            corridor_y = _storage_transit_y(plan_map)
            raw_corridor_y = plan_map.semicircle_regions["原料区"].center_mm[1]
            # The outward-shifted docking X is too close to the yellow block
            # for a north-to-south transit. Descend on the existing east lane,
            # then enter the docking point through the middle corridor.
            via_points = (
                (previous[0], corridor_y),
                (RAW_SIDE_CORRIDOR_X_MM, corridor_y),
                (RAW_SIDE_CORRIDOR_X_MM, raw_corridor_y),
                (waypoint.point_mm[0], raw_corridor_y),
            )
        elif (previous_stage is not None and
              previous_stage.action == "PLACE_STORAGE" and
              waypoint.action == "FINISH"):
            forced_leg = _choose_storage_return_leg(
                plan_map, previous, waypoint.point_mm
            )
        elif (previous_stage is not None and
              previous_stage.action == "PICK_RAW" and
              waypoint.action == "PLACE_ROUGH"):
            forced_leg = _choose_raw_departure_leg(
                plan_map, previous, waypoint.point_mm
            )
        leg = forced_leg or _plan_via_points(
            plan_map, previous, waypoint.point_mm, via_points
        )
        if waypoint.action == "PICK_RAW":
            leg = _raw_lateral_entry_leg(plan_map,leg,waypoint.point_mm)
        if not leg.success:
            return MissionRouteResult(
                success=False,
                path_mm=path_mm,
                length_mm=total_length,
                reason=f"第{index}段（{waypoint.stage}）规划失败：{leg.reason}",
                task=task,
                waypoints=waypoints,
                legs=legs,
                start_pose=start_pose,
                goal_pose=goal_pose,
            )
        path_mm.extend(leg.path_mm if not path_mm else leg.path_mm[1:])
        legs.append(leg)
        total_length += leg.length_mm
        previous = waypoint.point_mm

    execution = _build_execution_waypoints(start_mm, start_pose.yaw_deg, waypoints, legs)
    execution, lateral_reason = _align_qr_transit(plan_map, execution, start_mm, start_pose.yaw_deg)
    execution, pivot_reason = _apply_qr_raw_pivot(plan_map, execution)
    execution, transit_reason = _apply_transit_corners(plan_map, execution)
    execution, entry_reason = _apply_entry_rotations(plan_map, execution)
    execution = _organize_stopped_service_entries(execution)
    for index, point in enumerate(execution):
        if (point.action == "PLACE_ROUGH" and index >= 1
                and "APPROACH" in execution[index - 1].flags
                and "TURN_IN_PLACE" in execution[index - 1].flags):
            turn = execution[index - 1]
            if not plan_map.can_rotate_robot(turn.point_mm, turn.acceptance_mm):
                return MissionRouteResult(
                    success=False, path_mm=path_mm, length_mm=total_length,
                    reason=f"粗加工入口转向空间不足：{turn.point_mm}，请调整路线或障碍",
                    task=task, waypoints=waypoints, legs=legs,
                    start_pose=start_pose, goal_pose=goal_pose,
                )
    execution, finish_reason = _merge_finish_translation(plan_map, execution)
    execution, lateral_stop_reason = _stop_lateral_translations(execution, start_mm)
    if finish_reason or entry_reason:
        # 末端平移可能删除此前未满足圆角条件的转向，详情只保留实际仍执行的停车原因。
        remaining_turns = {f"{p.stage}@({p.point_mm[0]:.0f},{p.point_mm[1]:.0f})"
                           for p in execution if 'TURN_IN_PLACE' in p.flags}
        transit_reason = '；'.join(reason for reason in transit_reason.split('；')
            if '保留停车转向：' not in reason or reason.split('保留停车转向：',1)[0] in remaining_turns)
    pivot_reason += '；'+legs[0].reason + lateral_reason + entry_reason + transit_reason + finish_reason + lateral_stop_reason
    return MissionRouteResult(
        success=True,
        path_mm=path_mm,
        length_mm=total_length,
        reason="任务路线完成" + pivot_reason,
        task=task,
        waypoints=waypoints,
        legs=legs,
        start_pose=start_pose,
        goal_pose=goal_pose,
        execution_waypoints=execution,
    )


def _stop_lateral_translations(execution, start_mm):
    """全程横移到位停车；不允许经过点或同向前瞻把横移接到后续直行。"""
    previous=start_mm
    result=[]
    reasons=[]
    for p in execution:
        dx,dy=p.point_mm[0]-previous[0],p.point_mm[1]-previous[1]
        distance=hypot(dx,dy)
        side=abs(-sin(radians(p.yaw_deg))*dx+cos(radians(p.yaw_deg))*dy)
        if (distance>1 and side/distance>=MISSION_LATERAL_DIRECTION_RATIO and not p.corner_radius_mm and not p.entry_length_mm
                and 'TURN_IN_PLACE' not in p.flags):
            # 普通直线也须在横移起点停稳，不能把高速前进残速带入侧向软件斜坡。
            if result:
                before=result[-1]
                if not before.corner_radius_mm and not before.entry_length_mm and 'TURN_IN_PLACE' not in before.flags:
                    before_flags=tuple(f for f in before.flags if f!='PASS_THROUGH')
                    if 'STOP_ACTION' not in before_flags:before_flags+=('STOP_ACTION',)
                    result[-1]=replace(before,flags=before_flags,
                        acceptance_mm=min(before.acceptance_mm,MISSION_LATERAL_STOP_ACCEPTANCE_MM))
            flags=tuple(f for f in p.flags if f!='PASS_THROUGH')
            if 'STOP_ACTION' not in flags:flags+=('STOP_ACTION',)
            p=replace(p,flags=flags,acceptance_mm=min(p.acceptance_mm,MISSION_LATERAL_STOP_ACCEPTANCE_MM))
            reasons.append(f'{p.stage}@({p.point_mm[0]:.0f},{p.point_mm[1]:.0f})横移{side:.0f}mm到位停车'
                +('（工作航向/完整扫掠约束，保留限速横移）' if side>MISSION_QR_MAX_LATERAL_MM else ''))
        result.append(p)
        previous=p.point_mm
    return result,('；全程横移边界：'+'，'.join(reasons) if reasons else '')


def _align_qr_transit(plan_map, execution, start_mm, start_yaw):
    """扫码绕行长侧移改为沿轴前进/倒车；边界附近先短平移至安全转身位置。"""
    result=[]
    previous, yaw=start_mm, start_yaw
    reasons=[]
    collision_map=replace(plan_map,closures=[])
    tolerance=MISSION_QR_TRANSIT_TURN_ACCEPTANCE_MM
    radius=hypot(plan_map.config.robot_length_mm/2,plan_map.config.robot_width_mm/2)
    margin=tolerance+MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM+radius*radians(MISSION_QR_RAW_PIVOT_SAMPLE_DEG)/2

    def clear_turn(point, old, new):
        delta=_normalize_turn_delta(old,new)
        count=max(1,ceil(abs(delta)/MISSION_QR_RAW_PIVOT_SAMPLE_DEG))
        return all(collision_map.can_place_oriented_robot(point,old+delta*i/count,margin,safety_margin_mm=0)
            and _qr_raw_pivot_obstacles_clear(plan_map,point,old+delta*i/count,margin)
            for i in range(count+1))

    def clear_line(start,end,heading):
        # 平移仍核对完整封路矩形；只让局部转身使用圆形实物语义。
        return all(plan_map.can_place_oriented_robot(xy,heading,1+tolerance,safety_margin_mm=0)
                   for xy,_ in line_poses(start,end,heading))

    def turn(template,point,new_yaw):
        nonlocal yaw
        if result and _same_point(result[-1].point_mm,point) and result[-1].action=='NONE':
            result[-1]=replace(result[-1],acceptance_mm=tolerance)
        result.append(replace(template,point_mm=point,yaw_deg=new_yaw,action='NONE',action_arg=0,
            flags=('TURN_IN_PLACE',),acceptance_mm=tolerance,timeout_ms=12000,
            turn_deg=_normalize_turn_delta(yaw,new_yaw),motion='FORWARD'))
        yaw=new_yaw

    for p in execution:
        if p.stage_id!=1:
            result.append(p)
            continue
        dx,dy=p.point_mm[0]-previous[0],p.point_mm[1]-previous[1]
        distance=hypot(dx,dy)
        side=abs(-sin(radians(yaw))*dx+cos(radians(yaw))*dy)
        if p.action=='SCAN_QR':
            # 恢复既有扫码工作航向，旋转必须在最后一段起点完成。
            if _angle_distance(yaw,p.yaw_deg)>1:
                if not clear_turn(previous,yaw,p.yaw_deg) or not clear_line(previous,p.point_mm,p.yaw_deg):
                    return execution,'；扫码长横移回退：工作航向恢复扫掠不足，采用固件220mm/s侧移包络'
                turn(p,previous,p.yaw_deg)
            result.append(p)
        elif side>MISSION_QR_MAX_LATERAL_MM and distance>0:
            travel=_normalize_yaw(degrees(atan2(dy,dx)))
            axis=select_translation_yaw(travel,yaw,distance_mm=distance)
            choices=sorted((axis,_normalize_yaw(axis+180)),
                key=lambda h:(_angle_distance(yaw,h),_angle_distance(p.yaw_deg,h)))
            found=None
            # 只在原已获准航段内搜索，不借小障碍语义跨过封路。
            for offset in range(0,int(MISSION_QR_MAX_LATERAL_MM)+1,int(MISSION_QR_TURN_SEARCH_STEP_MM)):
                q=(previous[0]+dx*offset/distance,previous[1]+dy*offset/distance)
                if offset>=distance:break
                for candidate in choices:
                    if (clear_line(previous,q,yaw) and clear_turn(q,yaw,candidate)
                            and clear_line(q,p.point_mm,candidate)):
                        found=(q,candidate,offset)
                        break
                if found:break
            if not found:
                return execution,f'；扫码长横移回退：{previous}→{p.point_mm}无安全转身扫掠，采用固件220mm/s侧移包络'
            q,candidate,offset=found
            if offset:
                before = result[-1] if result else None
                before_start = result[-2].point_mm if len(result)>1 else start_mm
                if (before is not None and before.stage_id==p.stage_id and
                        before.action=='NONE' and 'PASS_THROUGH' in before.flags and
                        clear_line(before_start,q,yaw)):
                    # 场界旁40mm转向净空并入已有接近线，避免两次停靠再转身。
                    result[-1]=replace(before,point_mm=q,acceptance_mm=tolerance)
                else:
                    result.append(replace(p,point_mm=q,yaw_deg=yaw,acceptance_mm=tolerance,
                        flags=('PASS_THROUGH',),action='NONE',turn_deg=0))
            turn(p,q,candidate)
            reverse=_angle_distance(candidate,travel)>90
            result.append(replace(p,yaw_deg=candidate,motion='REVERSE' if reverse else 'FORWARD',
                flags=tuple(f for f in p.flags if f!='REVERSE')+(('REVERSE',) if reverse else ()),turn_deg=0))
            reasons.append(f'{previous}→{p.point_mm}')
        else:
            if reasons and not clear_line(previous,p.point_mm,yaw):
                return execution,f'；扫码长横移回退：{previous}→{p.point_mm}新航向短对位扫掠不足，采用固件侧移停车包络'
            result.append(replace(p,yaw_deg=yaw,turn_deg=0))
        previous=p.point_mm
    return result,('；扫码长横移改为轴向行驶：'+','.join(reasons) if reasons else '')


def _apply_transit_corners(plan_map: PlannerMap, execution: list[ExecutionWaypoint]):
    """只替换同阶段通行折角；动作/预备/横移停靠和航向平移保持原语义。"""
    if not MISSION_TRANSIT_CORNER_ENABLE:
        return execution, "；通行圆角关闭"
    from .map_config import make_default_map
    standard = make_default_map()
    compatible = (plan_map.config.width_mm == standard.config.width_mm
        and plan_map.config.height_mm == standard.config.height_mm
        and plan_map.config.robot_width_mm == standard.config.robot_width_mm
        and plan_map.config.robot_length_mm == standard.config.robot_length_mm
        and all(r in plan_map.forbidden_rects for r in standard.forbidden_rects))
    collision_map = replace(plan_map, closures=[])
    body_radius = hypot(plan_map.config.robot_length_mm, plan_map.config.robot_width_mm)/2
    def boundary_clear(poses, margin):
        # 场界必须覆盖仍未达到固件脱轨门槛的偏差。外接圆覆盖任意车头航向，
        # 避免只用20mm软纠偏余量，把圆角/出口推至场边后才发现已无纠偏空间。
        boundary_margin = (body_radius + MISSION_TRANSIT_CORNER_BOUNDARY_RESERVE_MM
                           + MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM + margin)
        return all(boundary_margin < p[0] < plan_map.config.width_mm-boundary_margin
                   and boundary_margin < p[1] < plan_map.config.height_mm-boundary_margin
                   for p, _ in poses)

    def clear(poses, margin, turning=False):
        # 新弯离散核对±20度动态航向、20mm横偏以及固件5mm实体门槛，
        # 包含10度指令前瞻和差异响应滞后；扫码稳定弯仍使用独立判定。
        offsets = (-MISSION_TRANSIT_CORNER_YAW_RESERVE_DEG,
                   -MISSION_QR_RAW_PIVOT_YAW_ENVELOPE_DEG, 0,
                   MISSION_QR_RAW_PIVOT_YAW_ENVELOPE_DEG,
                   MISSION_TRANSIT_CORNER_YAW_RESERVE_DEG) if turning else (0,)
        margin += MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM
        if turning:
            margin += MISSION_TRANSIT_CORNER_TRACK_RESERVE_MM
        return all(collision_map.can_place_oriented_robot(p,yaw+d,margin,safety_margin_mm=0)
                   and _qr_raw_pivot_obstacles_clear(plan_map,p,yaw+d,margin)
                   for p,yaw in poses for d in offsets)
    result = list(execution)
    reasons = []
    i = 1
    while i < len(result)-1:
        turn = result[i]
        if 'TURN_IN_PLACE' not in turn.flags:
            i += 1
            continue
        incoming, outgoing = result[i-1], result[i+1]
        label = f"{turn.stage}@({turn.point_mm[0]:.0f},{turn.point_mm[1]:.0f})"
        reason = "业务停车/预备/作业航向边界"
        # 暂存旧布局在同坐标转向前生成的空动作停车可移除；其余STOP绝不授权删除。
        transit = ('PASS_THROUGH' in incoming.flags or
                   (incoming.stage.endswith('STORAGE') and incoming.action == 'NONE'
                    and 'STOP_ACTION' in incoming.flags))
        eligible = (i >= 2 and incoming.stage_id == turn.stage_id == outgoing.stage_id
            and incoming.action == turn.action == outgoing.action == 'NONE'
            and _same_point(incoming.point_mm,turn.point_mm) and transit
            and not any('APPROACH' in p.flags for p in (incoming,turn))
            and 'PASS_THROUGH' in outgoing.flags and 'TURN_IN_PLACE' not in outgoing.flags)
        if eligible:
            previous = result[i-2]
            dx,dy = turn.point_mm[0]-previous.point_mm[0],turn.point_mm[1]-previous.point_mm[1]
            ex,ey = outgoing.point_mm[0]-turn.point_mm[0],outgoing.point_mm[1]-turn.point_mm[1]
            lin,lout = hypot(dx,dy),hypot(ex,ey)
            delta = _normalize_yaw(turn.yaw_deg-incoming.yaw_deg)
            path_delta = _normalize_yaw(degrees(atan2(ey,ex))-degrees(atan2(dy,dx)))
            same_motion = incoming.motion == turn.motion == outgoing.motion
            aligned = (lin > 0 and lout > 0 and abs(abs(path_delta)-90) < 0.01
                and abs(delta-path_delta) < 0.01 and same_motion
                and _angle_distance(incoming.yaw_deg,_yaw_for_segment(degrees(atan2(dy,dx)),incoming.motion))<0.01
                and _angle_distance(turn.yaw_deg,outgoing.yaw_deg)<0.01)
            reason = "保持航向平移、倒车切换或非90度车头/路径关系"
            if aligned:
                reason = "场地/车体/固定禁行区与固件不匹配"
                if compatible:
                    reason = "前后直段不足（需半径、入口余长及300mm出口+100mm交接余长）"
                    # 实际入口距原顶点为shift-radius。优先较早入弯，不能为保留
                    # 大半径先向场边推顶点，再以更长的出口横移补回原通道。
                    candidates = sorted(((r,shift) for r in MISSION_TRANSIT_CORNER_RADII_MM
                                         for shift in MISSION_CORNER_VERTEX_SHIFTS_MM),
                                        key=lambda candidate: (candidate[1]-candidate[0],
                                                               abs(candidate[1]), -candidate[0]))
                    for radius,shift in candidates:
                        previous_reserve = (MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM+
                            max(MISSION_CORNER_MIN_APPROACH_MM,MISSION_CORNER_HANDOFF_RESERVE_MM)
                            if 'PIVOT_BR_CW' in previous.flags else MISSION_CORNER_MIN_APPROACH_MM)
                        if (lin+shift-radius < previous_reserve or
                            lout-radius < MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM+MISSION_CORNER_HANDOFF_RESERVE_MM):
                            continue
                        endpoint = (turn.point_mm[0]+dx/lin*shift+ex/lout*radius,
                                    turn.point_mm[1]+dy/lin*shift+ey/lout*radius)
                        entry,center,u,v = corner_geometry(endpoint,turn.yaw_deg,radius,delta,incoming.motion=='REVERSE')
                        exit_end = (endpoint[0]+v[0]*MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM,
                                    endpoint[1]+v[1]*MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM)
                        merge_point = (turn.point_mm[0]+v[0]*(radius+MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM+MISSION_CORNER_HANDOFF_RESERVE_MM),
                                       turn.point_mm[1]+v[1]*(radius+MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM+MISSION_CORNER_HANDOFF_RESERVE_MM))
                        reason = "接近段实体扫掠受阻"
                        # 前一停车点的每轴容差形成误差带，不能只验证名义中心线。
                        # 接近线执行时由固件先纠偏；规划仍覆盖停车端可能的偏差。
                        stop_reserve = (previous.acceptance_mm*2**0.5
                            if 'STOP_ACTION' in previous.flags or 'TURN_IN_PLACE' in previous.flags else 0)
                        approach_margin = (MISSION_QR_RAW_PIVOT_SAMPLE_MM/2 +
                            max(MISSION_CORNER_APPROACH_CORRECT_MAX_MM, stop_reserve))
                        approach = line_poses(previous.point_mm,entry,incoming.yaw_deg)
                        if not all(clear([(p,yaw+d) for p,yaw in approach],approach_margin)
                            for d in (-MISSION_CORNER_APPROACH_YAW_RESERVE_DEG,0,
                                      MISSION_CORNER_APPROACH_YAW_RESERVE_DEG)):
                            continue
                        # 固件在名义切点前建立角速度，世界平移仍沿原直线。
                        # 覆盖整个准备段±前瞻航向，不把直线接近门槛套在预转车头上。
                        raw_corner=(incoming.motion!='REVERSE' and u[0]>0.99 and v[1]>0.99
                            and center[0]>plan_map.config.width_mm/2 and center[1]<plan_map.config.height_mm/2)
                        prepare_distance=(MISSION_RAW_CORNER_PRESTEER_MAX_MM if raw_corner else MISSION_CORNER_PRESTEER_MAX_MM)
                        prepare_yaw=(MISSION_RAW_CORNER_PRESTEER_YAW_DEG if raw_corner else MISSION_CORNER_PRESTEER_YAW_DEG)
                        prepare_start = (entry[0]-u[0]*prepare_distance,
                                         entry[1]-u[1]*prepare_distance)
                        preparation = line_poses(prepare_start,entry,incoming.yaw_deg)
                        if not all(clear([(p,yaw+d) for p,yaw in preparation],approach_margin)
                            for d in (-prepare_yaw,0,prepare_yaw)):
                            reason = "入弯角速度准备段实体扫掠受阻"
                            continue
                        margin=(radius+body_radius)*radians(MISSION_QR_RAW_PIVOT_SAMPLE_DEG)/2
                        arc_poses = corner_poses(endpoint,turn.yaw_deg,radius,delta,incoming.motion=='REVERSE')
                        reason = "圆角场界纠偏余量不足"
                        if not boundary_clear(arc_poses, margin):
                            continue
                        reason = "完整圆角实体扫掠受阻"
                        if not clear(arc_poses,margin,True):
                            continue
                        reason = "出口修正或合流段实体扫掠受阻"
                        # 交接可能在出口0..300mm任意位置发生，不能只检查最迟合流。
                        # 两端合流线间的横向间距不超过80mm，小于260mm车宽；
                        # 同航向实体矩形连续重叠，配合半步位移补偿覆盖中间交接包络。
                        merge_poses = (line_poses(endpoint,merge_point,turn.yaw_deg)+
                                       line_poses(exit_end,merge_point,turn.yaw_deg)) if shift else []
                        exit_poses = line_poses(endpoint,exit_end,turn.yaw_deg)
                        reason = "出口修正或合流段场界纠偏余量不足"
                        if not boundary_clear(exit_poses+merge_poses, MISSION_QR_RAW_PIVOT_SAMPLE_MM/2):
                            continue
                        reason = "出口修正或合流段实体扫掠受阻"
                        if (not clear(exit_poses,
                                      MISSION_QR_RAW_PIVOT_SAMPLE_MM/2,True)
                                or not clear(merge_poses+line_poses(merge_point if shift else exit_end,
                                                                 outgoing.point_mm,turn.yaw_deg),
                                             MISSION_QR_RAW_PIVOT_SAMPLE_MM/2)):
                            continue
                        flags=('PASS_THROUGH','PIVOT_BR_CW') + (('REVERSE',) if incoming.motion=='REVERSE' else ())
                        pivot=replace(turn,point_mm=endpoint,flags=flags,corner_radius_mm=radius,
                            corner_sweep_deg=delta,acceptance_mm=int(MISSION_QR_RAW_PIVOT_TRACK_ERROR_MM),
                            timeout_ms=max(incoming.timeout_ms,turn.timeout_ms),turn_deg=delta)
                        # 偏移出口线后显式接回原通道；下一圆角仍从合流后的直线判断切向，
                        # 不能把两圆角出口间的斜连线误当作新的入弯方向。
                        merge = replace(pivot,point_mm=merge_point,corner_radius_mm=0,corner_sweep_deg=0,
                                        flags=('PASS_THROUGH',)+(('REVERSE',) if incoming.motion=='REVERSE' else ()),
                                        turn_deg=0)
                        result[i-1:i+1]=[pivot,merge] if shift else [pivot]
                        reasons.append(label+f"连续圆角R{radius}，虚拟顶点沿入向偏移{shift}mm，绕过原折角")
                        i -= 1
                        break
                    else:
                        reasons.append(label+"保留停车转向："+reason)
                        i += 1
                        continue
                    i += 1
                    continue
        reasons.append(label+"保留停车转向："+reason)
        i += 1
    return result, '；'+'；'.join(reasons) if reasons else ''


def _organize_stopped_service_entries(execution):
    """到点转向的预备标志归转向完成边界；原料入口收紧转身位置误差。"""
    result=list(execution)
    for index in range(1,len(result)-1):
        before,turn,action=result[index-1:index+2]
        if ('TURN_IN_PLACE' not in turn.flags or turn.action!='NONE' or
            action.action not in ('PICK_RAW','PLACE_ROUGH','PLACE_STORAGE') or
            not _same_point(before.point_mm,turn.point_mm) or
            before.stage_id!=turn.stage_id or action.stage_id!=turn.stage_id):
            continue
        if 'APPROACH' in before.flags:
            result[index-1]=replace(before,flags=tuple(f for f in before.flags if f!='APPROACH'))
            if 'APPROACH' not in turn.flags:turn=replace(turn,flags=turn.flags+('APPROACH',))
        if action.action=='PICK_RAW':
            result[index-1]=replace(result[index-1],acceptance_mm=min(before.acceptance_mm,MISSION_RAW_ENTRY_TURN_ACCEPTANCE_MM))
            turn=replace(turn,acceptance_mm=min(turn.acceptance_mm,MISSION_RAW_ENTRY_TURN_ACCEPTANCE_MM))
        result[index]=turn
    return result


def _apply_entry_rotations(plan_map: PlannerMap, execution: list[ExecutionWaypoint]):
    """将作业点前独立转身替换成沿原通道移动的小旋转，预备在航向完成之后。"""
    if not MISSION_ENTRY_ROTATE_ENABLE:
        return execution, '；作业入口采用到安全点后原地转向：移动旋转模型耗时更长，粗加工差异响应会触发实体保护；工作航向完成后才预备'
    result=list(execution)
    reasons=[]
    for index in range(len(result)-2,1,-1):
        turn=result[index]
        if 'TURN_IN_PLACE' not in turn.flags or turn.action!='NONE':
            continue
        incoming,previous,action=result[index-1],result[index-2],result[index+1]
        if (action.action not in ('PICK_RAW','PLACE_ROUGH','PLACE_STORAGE') or
            incoming.action!='NONE' or not _same_point(incoming.point_mm,turn.point_mm) or
            incoming.stage_id!=turn.stage_id or action.stage_id!=turn.stage_id or
            previous.stage_id!=turn.stage_id or 'STOP_ACTION' in incoming.flags or
            'TURN_IN_PLACE' in previous.flags):
            continue
        sweep=_normalize_yaw(turn.yaw_deg-incoming.yaw_deg)
        if abs(abs(sweep)-90)>0.01:
            continue
        # 原料完成后的100mm停靠属于另一阶段，绝不能作为入口优化候选。
        # 沿前一车头/倒车方向延伸通道中线，避免将圆角后45mm末端合流斜线
        # 当作旋转通道；原料入口可先在通道中线转好车头，再横移至原动作点。
        axis=radians(incoming.yaw_deg+(180 if incoming.motion=='REVERSE' else 0))
        ux,uy=cos(axis),sin(axis)
        dx=incoming.point_mm[0]-previous.point_mm[0]
        dy=incoming.point_mm[1]-previous.point_mm[1]
        length=dx*ux+dy*uy
        if length<1:
            reasons.append(f'{turn.stage}入口移动旋转保留原地转向：沿入向可用长度{length:.1f}mm不足')
            continue
        cross=abs(dx*uy-dy*ux)
        if cross>MISSION_QR_RAW_PIVOT_HARD_ERROR_MM:
            reasons.append(f'{turn.stage}入口移动旋转保留原地转向：入向通道横偏{cross:.1f}mm超过{MISSION_QR_RAW_PIVOT_HARD_ERROR_MM:.0f}mm')
            continue
        reserve=MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM if 'PIVOT_BR_CW' in previous.flags else 0
        enabled=False
        tried_geometry=False
        rejected_segments=set()
        for distance in MISSION_ENTRY_ROTATE_LENGTHS_MM:
            if length-distance-MISSION_ENTRY_ROTATE_HANDOFF_MM < reserve+(
                    MISSION_CORNER_HANDOFF_RESERVE_MM if reserve else MISSION_CORNER_MIN_APPROACH_MM):
                continue
            tried_geometry=True
            end=(previous.point_mm[0]+ux*(length-MISSION_ENTRY_ROTATE_HANDOFF_MM),
                 previous.point_mm[1]+uy*(length-MISSION_ENTRY_ROTATE_HANDOFF_MM))
            start=(end[0]-ux*distance,end[1]-uy*distance)
            from .corners import entry_rotation_poses
            poses=entry_rotation_poses(start,end,turn.yaw_deg,sweep)
            body_radius=hypot(plan_map.config.robot_length_mm,plan_map.config.robot_width_mm)/2
            margin=(1+body_radius*radians(1.5*abs(sweep)/ceil(distance/2))/2+
                    MISSION_ENTRY_ROTATE_START_ACCEPT_MM+MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM)
            collision_map=replace(plan_map,closures=[])
            if not all(collision_map.can_place_oriented_robot(p,yaw,
                       1+MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM,safety_margin_mm=0)
                       and _qr_raw_pivot_obstacles_clear(plan_map,p,yaw,1+MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM)
                       for p,yaw in line_poses(previous.point_mm,start,incoming.yaw_deg)):
                rejected_segments.add('旋转前接近段车身扫掠受阻')
                continue
            # 已选择的通道不变；局部旋转可用原30mm软余量，实物和真正禁行区仍保护。
            if not all(collision_map.can_place_oriented_robot(p,yaw+offset,margin,safety_margin_mm=0)
                       and _qr_raw_pivot_obstacles_clear(plan_map,p,yaw+offset,margin)
                       for p,yaw in poses for offset in (-MISSION_ENTRY_ROTATE_YAW_ENVELOPE_DEG,0,MISSION_ENTRY_ROTATE_YAW_ENVELOPE_DEG)):
                rejected_segments.add('移动旋转完整车身扫掠受阻')
                continue
            end_extra=(end[0]+ux*MISSION_ENTRY_ROTATE_EXIT_MM,end[1]+uy*MISSION_ENTRY_ROTATE_EXIT_MM)
            if not all(collision_map.can_place_oriented_robot(p,yaw,
                       1+MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM,safety_margin_mm=0)
                       and _qr_raw_pivot_obstacles_clear(plan_map,p,yaw,
                           1+MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM)
                       for p,yaw in line_poses(end,end_extra,turn.yaw_deg)+line_poses(end_extra,incoming.point_mm,turn.yaw_deg)):
                rejected_segments.add('旋转出口残速或合流段车身扫掠受阻')
                continue
            base_flags=('PASS_THROUGH',)+(('REVERSE',) if incoming.motion=='REVERSE' else ())
            start_point=replace(incoming,point_mm=start,flags=base_flags,
                acceptance_mm=MISSION_ENTRY_ROTATE_START_ACCEPT_MM,turn_deg=0)
            rotate=replace(turn,point_mm=end,flags=base_flags+('ENTRY_ROTATE',),
                entry_length_mm=distance,corner_sweep_deg=sweep,corner_radius_mm=0,
                timeout_ms=max(turn.timeout_ms,12000),acceptance_mm=25)
            ready=replace(incoming,yaw_deg=turn.yaw_deg,flags=base_flags+('APPROACH',),turn_deg=0)
            result[index-1:index+1]=[start_point,rotate,ready]
            reasons.append(f'{turn.stage}入口移动旋转：({start[0]:.0f},{start[1]:.0f})→({end[0]:.0f},{end[1]:.0f})，车头{incoming.yaw_deg:.0f}→{turn.yaw_deg:.0f}度；完成后才机械预备')
            enabled=True
            break
        if not enabled:
            detail='、'.join(sorted(rejected_segments)) if tried_geometry else (
                f'前段{length:.0f}mm不足以容纳旋转、{reserve:.0f}mm前弯修正和前后交接余长')
            reasons.append(f'{turn.stage}入口移动旋转保留原地转向：{detail}')
    return result, ''.join('；'+reason for reason in reversed(reasons))


def _merge_finish_translation(plan_map: PlannerMap, execution: list[ExecutionWaypoint]):
    """仅合并最终停靠前的通行折线；保持到达车头、前倒车及最终停车门禁。"""
    if not execution or execution[-1].action != 'FINISH' or 'IGNORE_YAW' not in execution[-1].flags:
        return execution, ''
    # IGNORE_YAW实际继承上一段车头；协议中的名义航向也须一致，
    # 否则上位机把末端100mm看作纵向，下位机却按实际车头横移。
    if len(execution)>1:
        before=execution[-2]
        execution=list(execution)
        execution[-1]=replace(execution[-1],yaw_deg=before.yaw_deg,motion=before.motion,turn_deg=0)
    final = execution[-1]
    rough = plan_map.station_regions.get('粗加工区')
    rough_map = replace(plan_map,forbidden_rects=[rough],closures=[]) if rough else None

    def clear(start, goal, yaw):
        # 返程平移继续遵守完整红色封路矩形及普通30mm余量；不沿用圆角的局部放宽。
        return all(plan_map.can_place_oriented_robot(xy,yaw,MISSION_QR_RAW_PIVOT_SAMPLE_MM/2)
                   and (rough_map is None or rough_map.can_place_oriented_robot(
                       xy,yaw,MISSION_QR_RAW_PIVOT_SAMPLE_MM/2,safety_margin_mm=0))
                   for xy,_ in line_poses(start,goal,yaw,MISSION_QR_RAW_PIVOT_SAMPLE_MM))

    blocked = False
    for index in range(2,len(execution)-1):
        turn, incoming, previous = execution[index],execution[index-1],execution[index-2]
        if (turn.stage_id != final.stage_id or 'TURN_IN_PLACE' not in turn.flags
                or incoming.stage_id != final.stage_id or incoming.action != 'NONE'
                or 'PASS_THROUGH' not in incoming.flags or 'APPROACH' in incoming.flags
                or not _same_point(turn.point_mm,incoming.point_mm)):
            continue
        tail = execution[index:-1]
        # 只移除末端空通行折线，不能跨越圆角、动作或独立停车；FINISH本身完整保留。
        if any(p.stage_id != final.stage_id or p.action != 'NONE'
               or 'STOP_ACTION' in p.flags or 'PIVOT_BR_CW' in p.flags for p in tail):
            continue
        length = hypot(incoming.point_mm[0]-previous.point_mm[0],
                       incoming.point_mm[1]-previous.point_mm[1])
        if length <= 0:
            continue
        lead = min(length,incoming.acceptance_mm)
        early = (incoming.point_mm[0]-(incoming.point_mm[0]-previous.point_mm[0])*lead/length,
                 incoming.point_mm[1]-(incoming.point_mm[1]-previous.point_mm[1])*lead/length)
        # 经过点可能在acceptance范围内提前交接，同时检查最早交接和名义连线。
        # 两线间距不超过100mm，低于车宽，同向矩形重叠覆盖中间合流位置。
        if not (clear(incoming.point_mm,final.point_mm,incoming.yaw_deg)
                and clear(early,final.point_mm,incoming.yaw_deg)):
            blocked = True
            continue
        distance = hypot(final.point_mm[0]-incoming.point_mm[0],
                         final.point_mm[1]-incoming.point_mm[1])
        reverse_flags = ('REVERSE',) if incoming.motion == 'REVERSE' else ()
        dock = replace(final,yaw_deg=incoming.yaw_deg,motion=incoming.motion,turn_deg=0,
                       flags=('STOP_ACTION','IGNORE_YAW')+reverse_flags,
                       timeout_ms=_execution_timeout_ms(distance,True,0))
        merged = []
        if distance > APPROACH_DISTANCE_MM:
            approach = (final.point_mm[0]+(incoming.point_mm[0]-final.point_mm[0])*APPROACH_DISTANCE_MM/distance,
                        final.point_mm[1]+(incoming.point_mm[1]-final.point_mm[1])*APPROACH_DISTANCE_MM/distance)
            merged.append(replace(dock,point_mm=approach,action='NONE',action_arg=0,
                                  flags=('PASS_THROUGH','APPROACH')+reverse_flags,
                                  acceptance_mm=PASS_THROUGH_ACCEPTANCE_MM))
        return execution[:index]+merged+[dock], (
            f'；返程末端合并平移：{incoming.point_mm}直达{final.point_mm}，'
            f'保持车头{incoming.yaw_deg:.0f}度，删除{sum("TURN_IN_PLACE" in p.flags for p in tail)}次原地转向')
    return execution, '；返程末端合并平移受阻（车身/封路/粗加工区扫掠），保留原路线' if blocked else ''
