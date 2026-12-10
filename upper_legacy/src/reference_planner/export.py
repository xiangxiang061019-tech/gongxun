from __future__ import annotations

import json
from math import atan2, degrees, hypot
from pathlib import Path
from typing import Any

from .heading import select_translation_yaw
from .planner import PlanningResult


def build_execution_route_document(result: PlanningResult) -> dict[str, Any]:
    """Convert a normal two-point planning result to protocol JSON v2.

    Single-segment planning has no mission stages, but it is still useful for
    commissioning the localization and navigation loop.  The final point is
    marked FINISH so the STM32 runtime can execute it as a complete route.
    """
    if not result.success or not result.path_mm:
        raise ValueError("规划结果不可执行")
    points = list(result.path_mm)
    waypoints: list[dict[str, Any]] = []
    previous_yaw: float | None = None
    for index, point in enumerate(points):
        if index:
            segment_start, segment_end = points[index - 1], point
        elif len(points) > 1:
            segment_start, segment_end = point, points[index + 1]
        else:
            segment_start = segment_end = point
        dx = segment_end[0] - segment_start[0]
        dy = segment_end[1] - segment_start[1]
        yaw_deg = degrees(atan2(dy, dx))
        is_last = index == len(points) - 1
        if is_last and previous_yaw is not None:
            yaw_deg = previous_yaw
        else:
            yaw_deg = select_translation_yaw(
                yaw_deg, previous_yaw, distance_mm=hypot(dx, dy),
            )
        waypoints.append({
            "index": index,
            "stage_id": 0,
            "stage": "单段测试" if not is_last else "单段测试终点",
            "x_mm": round(point[0], 2),
            "y_mm": round(point[1], 2),
            "yaw_deg": round(yaw_deg, 2),
            "timeout_ms": 15000,
            "acceptance_mm": 40,
            "flags": ["STOP_ACTION", "IGNORE_YAW"] if is_last else [],
            "action": "FINISH" if is_last else "NONE",
            "action_arg": 0,
        })
        previous_yaw = yaw_deg
    return {
        "schema": "mission-route",
        "version": 2,
        "task_code": "single-segment-test",
        "coordinate_system": {
            "origin": "left-bottom",
            "x_positive": "right",
            "y_positive": "up",
            "yaw_zero": "+X",
            "yaw_positive": "CCW",
            "distance_unit": "mm",
            "angle_unit": "deg",
        },
        "start_pose": {"x_mm": points[0][0], "y_mm": points[0][1], "yaw_deg": waypoints[0]["yaw_deg"]},
        "goal_pose": {"x_mm": points[-1][0], "y_mm": points[-1][1], "yaw_deg": waypoints[-1]["yaw_deg"]},
        "waypoints": waypoints,
    }


def _pose_document(pose) -> dict[str, Any]:
    return {
        "zone": pose.zone,
        "x_mm": round(pose.point_mm[0], 2),
        "y_mm": round(pose.point_mm[1], 2),
        "yaw_deg": round(pose.yaw_deg, 2),
    }


def build_route_document(
    result: PlanningResult,
    metadata: dict[str, Any] | None = None,
) -> dict[str, Any]:
    output: dict[str, Any] = {
        "success": result.success,
        "reason": result.reason,
        "length_mm": round(result.length_mm, 2),
        "waypoints_mm": [
            {"x": round(point[0], 2), "y": round(point[1], 2)}
            for point in result.path_mm
        ],
        "metadata": metadata or {},
    }

    execution_waypoints = getattr(result, "execution_waypoints", None)
    start_pose = getattr(result, "start_pose", None)
    goal_pose = getattr(result, "goal_pose", None)
    task = getattr(result, "task", None)
    stages = getattr(result, "waypoints", None)
    if not execution_waypoints or start_pose is None or goal_pose is None or task is None:
        return output

    output.update({
        "schema": "mission-route",
        "version": 4 if any(p.entry_length_mm for p in execution_waypoints) else 3 if any(p.corner_radius_mm for p in execution_waypoints) else 2,
        "task_code": task.normalized,
        "coordinate_system": {
            "origin": "left-bottom",
            "x_positive": "right",
            "y_positive": "up",
            "yaw_zero": "+X",
            "yaw_positive": "CCW",
            "distance_unit": "mm",
            "angle_unit": "deg",
        },
        "start_pose": _pose_document(start_pose),
        "goal_pose": _pose_document(goal_pose),
        "waypoints": [
            {
                "index": index,
                "stage_id": waypoint.stage_id,
                "stage": waypoint.stage,
                "x_mm": round(waypoint.point_mm[0], 2),
                "y_mm": round(waypoint.point_mm[1], 2),
                "yaw_deg": round(waypoint.yaw_deg, 2),
                "timeout_ms": waypoint.timeout_ms,
                "acceptance_mm": waypoint.acceptance_mm,
                "flags": list(waypoint.flags),
                "action": waypoint.action,
                "action_arg": waypoint.action_arg,
                "motion": waypoint.motion,
                "turn_deg": round(waypoint.turn_deg, 2),
                "corner_radius_mm": waypoint.corner_radius_mm,
                "corner_sweep_deg": waypoint.corner_sweep_deg,
                "entry_length_mm": waypoint.entry_length_mm,
            }
            for index, waypoint in enumerate(execution_waypoints)
        ],
    })

    stage_documents: list[dict[str, Any]] = []
    for stage_id, stage in enumerate(stages or [], start=1):
        indices = [
            index for index, waypoint in enumerate(execution_waypoints)
            if waypoint.stage_id == stage_id
        ]
        stage_documents.append({
            "stage_id": stage_id,
            "name": stage.stage,
            "batch": stage.batch,
            "item_index": stage.item_index,
            "color": stage.color,
            "color_name": stage.color_name,
            "ring": stage.ring,
            "yaw_deg": round(stage.yaw_deg, 2),
            "action": stage.action,
            "action_arg": stage.action_arg,
            "first_waypoint_index": indices[0],
            "last_waypoint_index": indices[-1],
        })
    output["stages"] = stage_documents
    return output


def export_route(
    result: PlanningResult,
    path: str | Path,
    metadata: dict[str, Any] | None = None,
) -> None:
    output = build_route_document(result, metadata)
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(output, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
