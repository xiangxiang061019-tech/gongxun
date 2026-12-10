from __future__ import annotations

from .planner_config import (
    MAP_CHANNEL_CLOSURE_LENGTH_MM,
    MAP_CHANNEL_WIDTH_MM,
    MAP_GRID_MM,
    MAP_HEIGHT_MM,
    MAP_ROBOT_LENGTH_MM,
    MAP_ROBOT_WIDTH_MM,
    MAP_SAFETY_MARGIN_MM,
    MAP_STORAGE_KEEP_OUT_RECT_MM,
    MAP_WIDTH_MM,
)
from .model import Channel, MapConfig, PlannerMap, Rect, Semicircle


DEFAULT_CONFIG = MapConfig(
    width_mm=MAP_WIDTH_MM,
    height_mm=MAP_HEIGHT_MM,
    grid_mm=MAP_GRID_MM,
    robot_width_mm=MAP_ROBOT_WIDTH_MM,
    robot_length_mm=MAP_ROBOT_LENGTH_MM,
    safety_margin_mm=MAP_SAFETY_MARGIN_MM,
    channel_width_mm=MAP_CHANNEL_WIDTH_MM,
    channel_closure_length_mm=MAP_CHANNEL_CLOSURE_LENGTH_MM,
)


def make_default_map() -> PlannerMap:
    """Create a fresh map instance so GUI edits do not leak between runs."""
    plan_map = PlannerMap(
        config=DEFAULT_CONFIG,
        forbidden_rects=[
            # Four yellow blocks are symmetric 450 mm squares around the
            # 400 mm central corridors in the field drawing.
            Rect(550, 1400, 1000, 1850),
            Rect(1400, 1400, 1850, 1850),
            Rect(550, 550, 1000, 1000),
            Rect(1400, 550, 1850, 1000),
            # 暂存区实体长条完全禁行；动作停靠点位于条带外侧。
            Rect(*MAP_STORAGE_KEEP_OUT_RECT_MM),
        ],
        station_regions={
            "启停区2": Rect(0, 0, 300, 300),
            "启停区1": Rect(2100, 0, 2400, 300),
            "二维码区": Rect(1050, 0, 1350, 50),
            "粗加工区": Rect(0, 910, 150, 1490),
            "暂存区": Rect(910, 2250, 1490, 2400),
        },
        channels=[
            Channel("west", Rect(0, 1000, 1000, 1400), "horizontal"),
            Channel("east", Rect(1400, 1000, 2400, 1400), "horizontal"),
            Channel("south", Rect(1000, 0, 1400, 1000), "vertical"),
            Channel("north", Rect(1000, 1400, 1400, 2400), "vertical"),
        ],
        labels={
            "启停区1": "启停区1",
            "启停区2": "启停区2",
            "二维码区": "二维码区",
            "原料区": "原料区",
            "粗加工区": "粗加工区",
            "暂存区": "暂存区",
        },
        ring_centers={
            "粗加工区": [(75.0, 1050.0), (75.0, 1200.0), (75.0, 1350.0)],
            "暂存区": [(1050.0, 2325.0), (1200.0, 2325.0), (1350.0, 2325.0)],
        },
        semicircle_regions={
            # The 300 mm diameter material disk is centered 70 mm outside
            # the 2400 mm field edge; only its inward-facing semicircle is
            # available to the planner.
            "原料区": Semicircle((2470.0, 1200.0), 150.0, "left"),
        },
    )
    return plan_map


DEFAULT_MAP = make_default_map()
