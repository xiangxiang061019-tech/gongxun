"""高位固定视角下的转盘物料抓取区归属与运动判定（v3 板端移植版）。

与参考工程 ``material_pickup_detector.py`` 的关系（按 ARCHITECTURE_V3_ALGO.md §2）：
  * 保留：MaterialRegion、配置校验（_normalise_rectangle/_contains/_overlap/
    validate_material_pickup_config）、唯一归属规则、运动状态机、标注函数、配置文档形状；
  * 不移植：参考工程那套 HSV inRange 颜色掩膜与 0.5 缩放检测 —— 板端主链路
    ``disk_detect.scan()`` 已给出更准的 DiskHit（原图像素、含稳定帧数），
    颜色/位置结果全部复用主链路；
  * 运动判定改为用节点 ``_Tracker`` 的平滑坐标（sx/sy）算位移：Hough 静态
    抖动 p50≈5px，直接用参考工程的 30/25 px/s 阈值会误判，故阈值放宽、按
    连续帧位移判「动过 / 停稳」。

诚实失败语义：没有配置抓取区时照常给颜色与件数，但 zone 一律为空、
detail 说明无法判断左/右/下，绝不伪造归属。
"""

from __future__ import annotations

from dataclasses import dataclass
import itertools
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time

import cv2
import numpy as np


NAME = "pickup"
LABEL = "抓取区"
CONFIG_DIR = Path(os.path.expanduser("~/.config/r1_vision"))
DEFAULT_CONFIG_PATH = CONFIG_DIR / "material_pickup_detector.json"

SLOT_NAMES = ("left", "right", "down")
COLOR_NAMES = {
    0: "empty",
    1: "red",
    2: "yellow",
    3: "blue",
    4: "green",
    5: "black",
    6: "light_blue",
}
SLOT_LABELS = {"left": "左", "right": "右", "down": "下"}


class MaterialPickupError(ValueError):
    """抓取区配置或输入不满足要求。"""


@dataclass(frozen=True)
class MaterialRegion:
    color_id: int
    name: str
    center_x_px: float
    center_y_px: float
    area_px: float = 0.0
    confidence: float = 0.0

    @property
    def slug(self):
        return COLOR_NAMES.get(int(self.color_id), "unknown")


@dataclass(frozen=True)
class MaterialPickupDetection:
    detected: bool
    ready: bool
    calibrated: bool
    state: str
    material_count: int
    slot_colors: tuple[int, int, int] | None
    max_speed_px_s: float
    motion_confirmed: bool
    moving_frames: int
    required_moving_frames: int
    low_speed_frames: int
    required_low_speed_frames: int
    processing_ms: float
    detail: str
    regions: tuple[MaterialRegion, ...] = ()

    @property
    def stable(self):
        return self.ready


# ------------------------------- 默认配置 -------------------------------
_DEFAULT_DOCUMENT = {
    "format_version": 1,
    "image_width": 1280,
    "image_height": 720,
    "calibrated": False,
    "regions": {"workspace": None, "left": None, "right": None, "down": None},
    "detection": {
        "processing_scale": 0.5,
        "open_kernel_px": 5,
        "close_kernel_px": 11,
        "minimum_area_px": 450.0,
        "maximum_area_px": 26000.0,
        "minimum_dimension_px": 18.0,
        "maximum_dimension_px": 210.0,
        "maximum_aspect_ratio": 2.35,
        "minimum_solidity": 0.55,
        "minimum_extent": 0.28,
        "maximum_material_count": 3,
        "slot_interior_margin_px": 5.0,
        "maximum_match_distance_px": 80.0,
    },
    "motion": {
        "moving_speed_px_s": 60.0,
        "near_stop_speed_px_s": 25.0,
        "required_moving_frames": 3,
        "required_low_speed_frames": 4,
        "minimum_frame_interval_s": 0.02,
        "maximum_frame_interval_s": 0.5,
    },
}


def default_document():
    return json.loads(json.dumps(_DEFAULT_DOCUMENT))


def _require(condition, detail):
    if not condition:
        raise MaterialPickupError(detail)


# ------------------------------- 配置校验（逐条移植） -------------------------------
def _normalise_rectangle(value, name, width, height):
    try:
        rectangle = {
            "x": int(value["x"]),
            "y": int(value["y"]),
            "width": int(value["width"]),
            "height": int(value["height"]),
        }
    except (KeyError, TypeError, ValueError) as error:
        raise MaterialPickupError("%s区域格式无效" % name) from error
    _require(rectangle["width"] > 0 and rectangle["height"] > 0,
             "%s区域宽高必须大于0" % name)
    _require(rectangle["x"] >= 0 and rectangle["y"] >= 0,
             "%s区域不能超出图像左上边界" % name)
    _require(rectangle["x"] + rectangle["width"] <= width
             and rectangle["y"] + rectangle["height"] <= height,
             "%s区域超出%dx%d图像边界" % (name, width, height))
    return rectangle


def _contains(outer, inner):
    return bool(
        inner["x"] >= outer["x"]
        and inner["y"] >= outer["y"]
        and inner["x"] + inner["width"] <= outer["x"] + outer["width"]
        and inner["y"] + inner["height"] <= outer["y"] + outer["height"]
    )


def _overlap(first, second):
    return bool(
        max(first["x"], second["x"])
        < min(first["x"] + first["width"], second["x"] + second["width"])
        and max(first["y"], second["y"])
        < min(first["y"] + first["height"], second["y"] + second["height"])
    )


def _point_in_rectangle(x, y, rectangle, margin=0.0):
    if rectangle is None:
        return False
    return bool(
        rectangle["x"] + margin <= x <= rectangle["x"] + rectangle["width"] - margin
        and rectangle["y"] + margin <= y
        <= rectangle["y"] + rectangle["height"] - margin
    )


def validate_material_pickup_config(document):
    try:
        _require(isinstance(document, dict), "物料配置根节点必须是对象")
        _require(int(document["format_version"]) == 1, "不支持的物料配置版本")
        width = int(document["image_width"])
        height = int(document["image_height"])
        calibrated = document["calibrated"]
        _require(isinstance(calibrated, bool), "calibrated必须为布尔值")
        regions = document["regions"]
        _require(isinstance(regions, dict), "regions必须是对象")
        expected = {"workspace", *SLOT_NAMES}
        _require(set(regions) == expected, "必须配置活动区和左/右/下三区")

        rectangles = {}
        if calibrated:
            for name in ("workspace", *SLOT_NAMES):
                rectangles[name] = _normalise_rectangle(
                    regions[name], name, width, height
                )
            workspace = rectangles["workspace"]
            for slot_name in SLOT_NAMES:
                _require(_contains(workspace, rectangles[slot_name]),
                         "%s抓取区必须完全位于活动区内" % slot_name)
            for first, second in itertools.combinations(SLOT_NAMES, 2):
                _require(not _overlap(rectangles[first], rectangles[second]),
                         "%s与%s抓取区不能重叠" % (first, second))
        else:
            _require(all(regions[name] is None for name in ("workspace", *SLOT_NAMES)),
                     "未标定配置的四个区域必须为null")

        detection = document["detection"]
        scale = float(detection["processing_scale"])
        _require(0.25 <= scale <= 1.0, "processing_scale必须在0.25～1.0")
        for key in ("open_kernel_px", "close_kernel_px"):
            value = int(detection[key])
            _require(value >= 1 and value % 2 == 1, "%s必须是正奇数" % key)
        minimum_area = float(detection["minimum_area_px"])
        maximum_area = float(detection["maximum_area_px"])
        _require(0.0 < minimum_area < maximum_area, "物料面积范围无效")
        minimum_dimension = float(detection["minimum_dimension_px"])
        maximum_dimension = float(detection["maximum_dimension_px"])
        _require(0.0 < minimum_dimension < maximum_dimension, "物料尺寸范围无效")
        _require(float(detection["maximum_aspect_ratio"]) >= 1.0,
                 "maximum_aspect_ratio不能小于1")
        _require(0.0 < float(detection["minimum_solidity"]) <= 1.0,
                 "minimum_solidity必须在0～1")
        _require(0.0 < float(detection["minimum_extent"]) <= 1.0,
                 "minimum_extent必须在0～1")
        _require(int(detection["maximum_material_count"]) == 3,
                 "当前协议最多支持3件物料")
        margin = float(detection["slot_interior_margin_px"])
        _require(margin >= 0.0, "抓取区内部边距不能为负数")
        _require(float(detection["maximum_match_distance_px"]) > 0.0,
                 "跨帧匹配距离必须大于0")
        if calibrated:
            for slot_name in SLOT_NAMES:
                rectangle = rectangles[slot_name]
                _require(margin * 2 < min(rectangle["width"], rectangle["height"]),
                         "%s抓取区小于两倍内部边距" % slot_name)

        motion = document["motion"]
        moving_speed = float(motion["moving_speed_px_s"])
        near_stop_speed = float(motion["near_stop_speed_px_s"])
        _require(moving_speed > near_stop_speed, "转动确认速度必须大于接近停稳速度")
        _require(int(motion["required_moving_frames"]) >= 1, "转动确认帧数必须大于0")
        _require(near_stop_speed > 0.0, "低速阈值必须大于0")
        _require(int(motion["required_low_speed_frames"]) >= 1, "低速确认帧数必须大于0")
        minimum_interval = float(motion["minimum_frame_interval_s"])
        maximum_interval = float(motion["maximum_frame_interval_s"])
        _require(0.0 < minimum_interval < maximum_interval, "有效帧间隔范围无效")
    except (KeyError, TypeError, ValueError) as error:
        if isinstance(error, MaterialPickupError):
            raise
        raise MaterialPickupError("物料配置字段格式无效") from error
    return document


def config_from_document(document):
    return validate_material_pickup_config(
        document if isinstance(document, dict) else default_document()
    )


def _resolve_document(document):
    """校验配置：已标定时按完整规则校验；未标定时允许「部分区域」的中间态。

    ★ 逐区标定是一个中间过程（先 active 再 left/right/down），中间态配置
      不是合法完整配置，但不能因此让参数读写/检测全部失败——只校验
      detection/motion 两段，区域段留到四区齐全时再严格校验。
    """
    document = json.loads(json.dumps(
        document if document is not None else default_document()))
    try:
        if document.get("calibrated"):
            return config_from_document(document)
        probe = json.loads(json.dumps(document))
        probe["calibrated"] = False
        probe["regions"] = {"workspace": None, "left": None, "right": None, "down": None}
        config_from_document(probe)            # 只校验 detection / motion / image
        return document
    except MaterialPickupError:
        # 现场先摆区域后调整布局：overlap / 出活动区这类「布局问题」不让参数读写
        # 和单帧运行整条挂掉，只做结构校验；运行时归属判定会诚实报
        # 「位于抓取区重叠边界」，保存配置时同样宽松（布局问题留给现场调）。
        probe = json.loads(json.dumps(document))
        probe["calibrated"] = False
        probe["regions"] = {"workspace": None, "left": None, "right": None, "down": None}
        config_from_document(probe)
        return document


def load_document(path=None):
    path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    if not path.exists():
        return default_document()
    return _resolve_document(json.loads(path.read_text(encoding="utf-8")))


def save_document(document, path=None):
    path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    _resolve_document(document)
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    temporary = tempfile.NamedTemporaryFile(
        "w", suffix=".json", dir=str(path.parent), delete=False, encoding="utf-8"
    )
    try:
        json.dump(document, temporary, ensure_ascii=False, indent=2)
        temporary.write("\n")
        temporary.close()
        os.replace(temporary.name, str(path))
    finally:
        if os.path.exists(temporary.name):
            try:
                os.unlink(temporary.name)
            except OSError:
                pass
    return str(path)


def set_region(document, name, x0, y0, x1, y1):
    """按原始像素写一个区域；坐标系与主链路 DiskHit 一致。"""
    name = str(name or "").strip()
    # 契约里活动区叫 active，参考配置里叫 workspace —— 两个名字都收。
    if name == "active":
        name = "workspace"
    if name not in ("workspace", *SLOT_NAMES):
        raise MaterialPickupError("区域名必须是 active/left/right/down（或 workspace）")
    document = json.loads(json.dumps(document if document is not None else default_document()))
    width = int(document["image_width"])
    height = int(document["image_height"])
    left, right = sorted((float(x0), float(x1)))
    top, bottom = sorted((float(y0), float(y1)))
    left = min(max(left, 0.0), width - 1.0)
    right = min(max(right, left + 1.0), float(width))
    top = min(max(top, 0.0), height - 1.0)
    bottom = min(max(bottom, top + 1.0), float(height))
    rectangle = {
        "x": int(round(left)),
        "y": int(round(top)),
        "width": int(round(right - left)),
        "height": int(round(bottom - top)),
    }
    _normalise_rectangle(rectangle, name, width, height)
    document["regions"][name] = rectangle
    # 逐区标定时中间状态允许只有部分区域；四个区齐了才做「在活动区内且互不重叠」校验。
    document["calibrated"] = all(
        document["regions"][item] is not None for item in ("workspace", *SLOT_NAMES)
    )
    if document["calibrated"]:
        _resolve_document(document)
    return document


def clear_regions(document=None):
    document = json.loads(json.dumps(document if document is not None else default_document()))
    document["calibrated"] = False
    document["regions"] = {"workspace": None, "left": None, "right": None, "down": None}
    config_from_document(document)
    return document


# ------------------------------- 运动判定 -------------------------------
class PickupMotion:
    """用主链路 _Tracker 的平滑坐标判「动过 / 停稳」。

    参考工程按 30/25 px/s 阈值直接套原始检测坐标；Hough 静态抖动本身就能到
    5～11 px/帧，等价速度上百 px/s，会天天误报「转过了」。这里输入的是节点
    EMA+中值平滑后的坐标（抖动 <1px），静态速度接近 0，阈值自然宽松。
    """

    def __init__(self, document=None):
        motion = (document or default_document())["motion"]
        self.moving_speed = float(motion["moving_speed_px_s"])
        self.near_stop_speed = float(motion["near_stop_speed_px_s"])
        self.required_moving = max(1, int(motion["required_moving_frames"]))
        self.required_low = max(1, int(motion["required_low_speed_frames"]))
        self.minimum_interval = float(motion["minimum_frame_interval_s"])
        self.maximum_interval = float(motion["maximum_frame_interval_s"])
        self.maximum_match_distance = float(
            (document or default_document())["detection"]["maximum_match_distance_px"]
        )
        self.reset()

    def reset(self):
        self._previous = None
        self._previous_ts = None
        self._moving_frames = 0
        self._low_frames = 0
        self._confirmed = False
        self._previous_slots = None
        self._last_speed = 0.0
        self._last_state = "WAITING_FOR_MOTION"
        self._last_detail = "已建立跟踪基线"

    def update(self, positions, slots, timestamp_s):
        """positions: {color_id: (x, y)}（平滑坐标）；slots: (L,R,D) 或 None。"""
        positions = positions or {}
        if self._previous_ts is None:
            self._previous = dict(positions)
            self._previous_ts = float(timestamp_s)
            return self._snapshot("已建立跟踪基线，必须先观察到转盘转动")
        interval = float(timestamp_s) - float(self._previous_ts)
        if not (self.minimum_interval <= interval <= self.maximum_interval):
            self._previous = dict(positions)
            self._previous_ts = float(timestamp_s)
            return self._snapshot("帧间隔 %.3fs 无效，已重建跟踪基线" % interval)
        base_state = "ACQUIRING" if self._confirmed else "WAITING_FOR_MOTION"
        speed = self._match_speed(positions, interval)
        if speed is None:
            self._previous = dict(positions)
            self._previous_ts = float(timestamp_s)
            return self._snapshot("物料数量或颜色变化，重新建立测速基线", base_state)
        self._previous = dict(positions)
        self._previous_ts = float(timestamp_s)
        self._last_speed = speed
        if speed >= self.moving_speed:
            self._moving_frames += 1
            self._low_frames = 0
            if self._moving_frames >= self.required_moving:
                self._confirmed = True
                self._moving_frames = self.required_moving
                return self._snapshot(
                    "已确认转盘转动，速度 %.1fpx/s，等待减速" % speed, "MOVING")
            return self._snapshot(
                "转动证据 %d/%d，速度 %.1fpx/s"
                % (self._moving_frames, self.required_moving, speed),
                "CONFIRMING_MOTION")
        if not self._confirmed:
            self._moving_frames = 0
            self._low_frames = 0
            return self._snapshot(
                "当前 %.1fpx/s；尚未观察到本周期转动，禁止上报" % speed,
                "WAITING_FOR_MOTION")
        if speed > self.near_stop_speed:
            self._low_frames = 0
            return self._snapshot("转盘正在减速，当前 %.1fpx/s" % speed, "SETTLING")
        if slots is None:
            self._low_frames = 0
            return self._snapshot("抓取位置尚未确认，重新确认", "POSITIONING")
        if self._previous_slots is not None and slots != self._previous_slots:
            self._low_frames = 0
            self._previous_slots = slots
            return self._snapshot("抓取位置颜色刚发生变化，重新确认", "POSITIONING")
        self._previous_slots = slots
        self._low_frames += 1
        return self._snapshot(
            "低速证据 %d/%d" % (self._low_frames, self.required_low), "NEAR_STOP")

    def _match_speed(self, positions, interval):
        previous = self._previous or {}
        common = [key for key in previous if key in positions]
        if len(common) != len(positions) or not common:
            return None
        maximum = float(self.maximum_match_distance)
        distances = []
        for key in common:
            dx = positions[key][0] - previous[key][0]
            dy = positions[key][1] - previous[key][1]
            distance = math.hypot(dx, dy)
            if distance > maximum:
                return None
            distances.append(distance)
        if not distances:
            return None
        return max(distances) / max(interval, 1e-3)

    def _snapshot(self, detail, state=None):
        self._last_state = state or self._last_state
        self._last_detail = detail
        return {
            "state": self._last_state,
            "detail": detail,
            "moving": bool(self._confirmed and self._last_state != "NEAR_STOP"),
            "motion_confirmed": bool(self._confirmed),
            "speed_px_s": round(float(self._last_speed), 2),
            "moving_frames": int(self._moving_frames),
            "required_moving_frames": int(self.required_moving),
            "low_speed_frames": int(self._low_frames),
            "required_low_speed_frames": int(self.required_low),
        }


# ------------------------------- 检测入口 -------------------------------
def _hit_value(hit, name, default=0.0):
    if isinstance(hit, dict):
        return hit.get(name, default)
    return getattr(hit, name, default)


def _hit_center(hit, positions):
    color_id = int(_hit_value(hit, "color_id", 0) or 0)
    if positions and color_id in positions:
        x, y = positions[color_id]
        return float(x), float(y)
    return float(_hit_value(hit, "center_x", 0.0)), float(_hit_value(hit, "center_y", 0.0))


def _regions_from_hits(hits, positions):
    regions = []
    for hit in hits or ():
        color_id = int(_hit_value(hit, "color_id", 0) or 0)
        if color_id <= 0:
            continue
        x, y = _hit_center(hit, positions)
        radius = float(_hit_value(hit, "radius", 0.0) or 0.0)
        regions.append(MaterialRegion(
            color_id=color_id,
            name=COLOR_NAMES.get(color_id, "unknown"),
            center_x_px=x,
            center_y_px=y,
            area_px=math.pi * radius * radius,
            confidence=float(_hit_value(hit, "chroma", 0.0) or 0.0),
        ))
    return tuple(regions[:3])


def _assign_slots(regions, document):
    margin = float(document["detection"]["slot_interior_margin_px"])
    assignments = {}
    for region in regions:
        matched = [
            name for name in SLOT_NAMES
            if _point_in_rectangle(region.center_x_px, region.center_y_px,
                                   document["regions"][name], margin)
        ]
        if len(matched) != 1:
            if not matched:
                return None, "%s尚未唯一进入抓取区" % region.name
            return None, "%s位于抓取区重叠边界" % region.name
        name = matched[0]
        if name in assignments:
            return None, "%s抓取区内检测到多件物料" % name
        assignments[name] = region
    return tuple(
        assignments[name].color_id if name in assignments else 0
        for name in SLOT_NAMES
    ), "位置归属有效"


_MOTION_CACHE = {"instance": None, "signature": None}


def _motion_for(document):
    motion = document["motion"]
    signature = json.dumps(motion, sort_keys=True)
    if _MOTION_CACHE["instance"] is None or _MOTION_CACHE["signature"] != signature:
        _MOTION_CACHE["instance"] = PickupMotion(document)
        _MOTION_CACHE["signature"] = signature
    return _MOTION_CACHE["instance"]


def reset_motion():
    _MOTION_CACHE["instance"] = None
    _MOTION_CACHE["signature"] = None


def detect_frame(hits, document=None, positions=None, timestamp=None):
    """主链路 DiskHit 列表 -> 契约 §3 的 pickup state（带 process_ms）。"""
    started = time.perf_counter()
    document = _resolve_document(document)
    timestamp = time.monotonic() if timestamp is None else float(timestamp)
    regions = _regions_from_hits(hits, positions)
    count = len(regions)
    calibrated = bool(document.get("calibrated"))
    slots = None
    assign_detail = ""
    motion = {"state": "UNCALIBRATED", "detail": "", "moving": False,
              "motion_confirmed": False, "speed_px_s": 0.0,
              "moving_frames": 0, "required_moving_frames": 3,
              "low_speed_frames": 0, "required_low_speed_frames": 4}

    if calibrated:
        slots, assign_detail = _assign_slots(regions, document)
        motion_state = _motion_for(document)
        motion = motion_state.update(positions or {}, slots, timestamp)
        state = motion["state"]
        ready = bool(
            motion["motion_confirmed"] and slots is not None
            and motion["low_speed_frames"] >= motion["required_low_speed_frames"]
        )
        detail = "%s；%s" % (motion["detail"], assign_detail)
        if slots is None:
            detail = "%s；%s（有料但没归到唯一抓取区，不上报位置）" % (
                motion["detail"], assign_detail)
    else:
        state = "UNCALIBRATED"
        ready = False
        if count:
            detail = "未标定抓取区：颜色可用，但无法判断左/右/下（检测到 %d 件）" % count
        else:
            detail = "未标定抓取区：颜色可用，但无法判断左/右/下；当前画面没有物料"
    processing_ms = (time.perf_counter() - started) * 1000.0

    slots_out = None
    if slots is not None:
        slots_out = tuple(int(value) for value in slots)
    zone_colors = {name: None for name in SLOT_NAMES}
    if slots_out:
        for name, color_id in zip(SLOT_NAMES, slots_out):
            if color_id:
                zone_colors[name] = COLOR_NAMES.get(color_id, None)
    width = float(document["image_width"])
    height = float(document["image_height"])
    assignments = {}
    if slots_out:
        for name, color_id in zip(SLOT_NAMES, slots_out):
            if color_id:
                assignments[color_id] = name
    materials = []
    for region in regions:
        zone = assignments.get(int(region.color_id))
        angle = math.degrees(math.atan2(
            region.center_y_px - height / 2.0, region.center_x_px - width / 2.0))
        materials.append({
            "slug": region.slug,
            "zone": zone,
            "angle_deg": round(angle, 2),
            "cx": round(region.center_x_px, 1),
            "cy": round(region.center_y_px, 1),
        })
    assigned = sum(1 for item in materials if item["zone"])
    return {
        "available": True,
        "enabled": False,
        "detected": bool(count),
        "moving": bool(motion["moving"]),
        "calibrated": calibrated,
        "state": state,
        "ready": bool(ready),
        "material_count": count,
        "slot_colors": list(slots_out) if slots_out else None,
        "slot_detail": assign_detail,
        "regions": {name: document["regions"][name] for name in ("workspace", *SLOT_NAMES)},
        "zone_colors": zone_colors,
        "materials": materials,
        "unknown_count": max(0, count - assigned),
        "speed_px_s": motion["speed_px_s"],
        "motion_confirmed": bool(motion["motion_confirmed"]),
        "moving_frames": motion["moving_frames"],
        "required_moving_frames": motion["required_moving_frames"],
        "low_speed_frames": motion["low_speed_frames"],
        "required_low_speed_frames": motion["required_low_speed_frames"],
        "process_ms": round(processing_ms, 2),
        "detail": detail,
    }


def empty_state(detail, available=True):
    return {
        "available": bool(available),
        "enabled": False,
        "detected": False,
        "moving": False,
        "calibrated": False,
        "state": "IDLE",
        "ready": False,
        "material_count": 0,
        "slot_colors": None,
        "slot_detail": "",
        "regions": {name: None for name in ("workspace", *SLOT_NAMES)},
        "zone_colors": {name: None for name in SLOT_NAMES},
        "materials": [],
        "unknown_count": 0,
        "speed_px_s": 0.0,
        "motion_confirmed": False,
        "moving_frames": 0,
        "required_moving_frames": 3,
        "low_speed_frames": 0,
        "required_low_speed_frames": 4,
        "process_ms": 0.0,
        "detail": str(detail),
    }


# ------------------------------- 参数表 -------------------------------
_GROUPS = {"detection": "区域检测", "motion": "运动判定"}
_PARAM_LABELS = {
    "detection.processing_scale": "处理缩放（主链路已算好，仅记录）",
    "detection.minimum_area_px": "最小物料面积（平方像素）",
    "detection.maximum_area_px": "最大物料面积（平方像素）",
    "detection.minimum_dimension_px": "最小物料尺寸（像素）",
    "detection.maximum_dimension_px": "最大物料尺寸（像素）",
    "detection.maximum_material_count": "最多物料件数（固定 3）",
    "detection.slot_interior_margin_px": "抓取区内部边距（像素）",
    "detection.maximum_match_distance_px": "跨帧匹配最大位移（像素）",
    "motion.moving_speed_px_s": "判定「在转」的速度（px/s，平滑坐标）",
    "motion.near_stop_speed_px_s": "判定「快停」的速度（px/s）",
    "motion.required_moving_frames": "确认转动的连续帧数",
    "motion.required_low_speed_frames": "确认停稳的连续帧数",
    "motion.minimum_frame_interval_s": "有效帧间隔下限（秒）",
    "motion.maximum_frame_interval_s": "有效帧间隔上限（秒）",
}
_PARAM_BOUNDS = {
    "detection.processing_scale": (0.25, 1.0),
    "detection.minimum_area_px": (10.0, 20000.0),
    "detection.maximum_area_px": (1000.0, 200000.0),
    "detection.minimum_dimension_px": (2.0, 200.0),
    "detection.maximum_dimension_px": (20.0, 800.0),
    "detection.maximum_material_count": (1.0, 3.0),
    "detection.slot_interior_margin_px": (0.0, 60.0),
    "detection.maximum_match_distance_px": (10.0, 400.0),
    "motion.moving_speed_px_s": (10.0, 400.0),
    "motion.near_stop_speed_px_s": (1.0, 200.0),
    "motion.required_moving_frames": (1.0, 30.0),
    "motion.required_low_speed_frames": (1.0, 30.0),
    "motion.minimum_frame_interval_s": (0.005, 0.2),
    "motion.maximum_frame_interval_s": (0.05, 5.0),
}


def _iter_leaves(document):
    defaults = default_document()
    for section in ("detection", "motion"):
        for key, default_value in defaults[section].items():
            if isinstance(default_value, bool) or not isinstance(default_value, (int, float)):
                continue
            yield section, key, default_value, document[section].get(key, default_value)


def param_specs(document=None):
    document = _resolve_document(document)
    specs = []
    for section, key, default_value, value in _iter_leaves(document):
        path = "%s.%s" % (section, key)
        kind = "int" if isinstance(default_value, int) else "float"
        lo, hi = _PARAM_BOUNDS.get(path, (0.0, max(abs(float(default_value)) * 10.0, 1.0)))
        number = float(value)
        specs.append({
            "key": path,
            "label": _PARAM_LABELS.get(path, path),
            "group": _GROUPS.get(section, section),
            "kind": kind,
            "value": int(round(number)) if kind == "int" else round(number, 4),
            "default": int(default_value) if kind == "int" else float(default_value),
            "source": "default",
            "shadowed": None,
            "min": lo, "max": hi, "lo": lo, "hi": hi,
            "note": "v3 板端按主链路 DiskHit 适配后的参数",
        })
    return specs


def set_param(document, key, value):
    document = json.loads(json.dumps(document if document is not None else default_document()))
    spec = next((item for item in param_specs(document) if item["key"] == key), None)
    if spec is None:
        raise KeyError(str(key))
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError("参数 %s 需要数值" % key) from error
    if not math.isfinite(number):
        raise ValueError("参数 %s 需要有限数值" % key)
    number = min(max(number, float(spec["min"])), float(spec["max"]))
    coerced = int(round(number)) if spec["kind"] == "int" else float(number)
    section, name = key.split(".", 1)
    document[section][name] = coerced
    _resolve_document(document)
    return document, coerced


# ------------------------------- 标注 -------------------------------
def draw(frame, state, document=None):
    canvas = frame.copy()
    document = document or default_document()
    colors = {"workspace": (170, 170, 170), "left": (0, 220, 255),
              "right": (255, 180, 0), "down": (0, 0, 255)}
    regions = document.get("regions") or {}
    for name, color in colors.items():
        rectangle = regions.get(name)
        if not rectangle:
            continue
        p0 = (int(rectangle["x"]), int(rectangle["y"]))
        p1 = (int(rectangle["x"] + rectangle["width"]),
              int(rectangle["y"] + rectangle["height"]))
        cv2.rectangle(canvas, p0, p1, color, 1 if name == "workspace" else 2)
        cv2.putText(canvas, name.upper(), (p0[0] + 6, p0[1] + 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
    display_bgr = {1: (0, 0, 255), 2: (0, 255, 255), 3: (255, 0, 0),
                   4: (0, 255, 0), 5: (80, 80, 80), 6: (255, 255, 0)}
    for item in state.get("materials", ()):
        point = (int(item.get("cx", 0)), int(item.get("cy", 0)))
        slug = str(item.get("slug") or "?")
        color = (255, 255, 255)
        for color_id, name in COLOR_NAMES.items():
            if name == slug:
                color = display_bgr.get(color_id, color)
                break
        cv2.circle(canvas, point, 26, color, 2)
        label = slug + ("@" + str(item.get("zone")) if item.get("zone") else "")
        cv2.putText(canvas, label, (point[0] + 30, point[1] + 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
    lines = [
        "PICKUP %s  detected=%d  materials=%d  unknown=%d"
        % (state.get("state", "?"), 1 if state.get("detected") else 0,
           int(state.get("material_count", 0)), int(state.get("unknown_count", 0))),
        "slots=%s  ready=%s  speed=%.1fpx/s  %.1fms"
        % (state.get("slot_colors"), state.get("ready"),
           float(state.get("speed_px_s", 0.0)), float(state.get("process_ms", 0.0))),
    ]
    cv2.rectangle(canvas, (8, 8), (1000, 76), (0, 0, 0), -1)
    for index, text in enumerate(lines):
        cv2.putText(canvas, text, (16, 34 + index * 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2, cv2.LINE_AA)
    return canvas


# ------------------------------- 自检 -------------------------------
def _check(checks, name, condition, detail=""):
    checks.append((bool(condition), name, str(detail)))


def selftest(verbose=True):
    checks = []
    document = default_document()
    _check(checks, "默认配置可校验", isinstance(config_from_document(document), dict))
    _check(checks, "默认未标定", document["calibrated"] is False)
    specs = param_specs()
    _check(checks, "参数表非空", len(specs) >= 14, "%d 项" % len(specs))
    try:
        _, clamped = set_param(document, "motion.moving_speed_px_s", 9999)
        _check(checks, "参数越界会夹取", float(clamped) <= 400.0, clamped)
    except Exception as error:                  # noqa: BLE001
        _check(checks, "参数越界会夹取", False, "%s" % error)

    hits = [
        {"color_id": 1, "center_x": 430.0, "center_y": 110.0, "radius": 40.0},
        {"color_id": 2, "center_x": 800.0, "center_y": 110.0, "radius": 40.0},
        {"color_id": 3, "center_x": 650.0, "center_y": 400.0, "radius": 40.0},
    ]
    state = detect_frame(hits, document)
    _check(checks, "未标定也有颜色件数", state["detected"] and state["material_count"] == 3)
    _check(checks, "未标定不伪造归属", all(item["zone"] is None for item in state["materials"]))
    _check(checks, "未标定 detail 非空", "未标定" in state["detail"], state["detail"])

    calibrated = json.loads(json.dumps(document))
    calibrated["calibrated"] = True
    calibrated["regions"] = {
        "workspace": {"x": 327, "y": 7, "width": 623, "height": 516},
        "left": {"x": 347, "y": 26, "width": 239, "height": 148},
        "right": {"x": 712, "y": 27, "width": 220, "height": 156},
        "down": {"x": 544, "y": 301, "width": 221, "height": 197},
    }
    calibrated = config_from_document(calibrated)
    reset_motion()
    outcome = detect_frame(hits, calibrated, positions={
        1: (430.0, 110.0), 2: (800.0, 110.0), 3: (650.0, 400.0),
    })
    _check(checks, "标定后唯一归属有效", outcome["slot_colors"] == [1, 2, 3],
           outcome.get("slot_detail"))
    _check(checks, "静态不会误报 ready", not outcome["ready"])

    # 同一抓取区两件 -> 不归属
    reset_motion()
    crowded = detect_frame(
        [{"color_id": 1, "center_x": 430.0, "center_y": 100.0, "radius": 30.0},
         {"color_id": 2, "center_x": 450.0, "center_y": 100.0, "radius": 30.0}],
        calibrated)
    _check(checks, "同区多件不投票", crowded["slot_colors"] is None, crowded["slot_detail"])

    # 连续帧静态：不移动
    reset_motion()
    motion = PickupMotion(calibrated)
    timestamp = 1000.0
    for _ in range(6):
        snapshot = motion.update({1: (430.0, 110.0), 2: (800.0, 110.0),
                                  3: (650.0, 400.0)}, (1, 2, 3), timestamp)
        timestamp += 0.05
    _check(checks, "静态坐标不判转动", snapshot["motion_confirmed"] is False)
    # 连续帧位移：先动后停
    reset_motion()
    motion = PickupMotion(calibrated)
    timestamp = 1000.0
    confirmed = False
    for step in range(1, 8):
        snapshot = motion.update({1: (430.0 + step * 20.0, 110.0),
                                  2: (800.0 + step * 20.0, 110.0),
                                  3: (650.0 + step * 20.0, 400.0)},
                                 (1, 2, 3), timestamp)
        timestamp += 0.05
        if snapshot["motion_confirmed"]:
            confirmed = True
    _check(checks, "连续位移会确认转动", confirmed)

    annotated = draw(np.full((720, 1280, 3), 50, dtype=np.uint8), outcome, calibrated)
    _check(checks, "标注图尺寸不变", annotated.shape == (720, 1280, 3))

    try:
        regions_cfg = set_region(default_document(), "left", 100, 100, 300, 260)
        regions_cfg = set_region(regions_cfg, "right", 700, 100, 900, 260)
        regions_cfg = set_region(regions_cfg, "down", 400, 350, 600, 520)
        regions_cfg = set_region(regions_cfg, "workspace", 50, 50, 950, 600)
        regions_cfg = set_region(regions_cfg, "left", 100, 100, 300, 260)
        _check(checks, "set_region 可建完整标定", regions_cfg["calibrated"] is True)
        _check(checks, "clear_regions 回到未标定",
               clear_regions(regions_cfg)["calibrated"] is False)
    except Exception as error:                  # noqa: BLE001
        _check(checks, "set_region 可建完整标定", False, "%s: %s" % (type(error).__name__, error))

    if verbose:
        failed = [item for item in checks if not item[0]]
        for ok, name, detail in checks:
            print("  %s %s%s" % ("[OK]  " if ok else "[FAIL]",
                                 name, ("  " + detail) if detail else ""))
        print("pickup_detect selftest: %d/%d 通过"
              % (len(checks) - len(failed), len(checks)))
    return all(item[0] for item in checks)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if "--selftest" in argv:
        return 0 if selftest() else 1
    if "--dump-default" in argv:
        print(json.dumps(default_document(), ensure_ascii=False, indent=2))
        return 0
    print("用法：python3 -m r1_vision.pickup_detect --selftest | --dump-default")
    return 0


if __name__ == "__main__":
    sys.exit(main())
