"""Mission configuration and checkpoint sequencing without ROS dependencies."""

from dataclasses import dataclass, replace
import math
from pathlib import Path

import yaml

from .corridor_plan import CorridorNetwork
from .ops_settings import mount_deg


@dataclass(frozen=True)
class StartZone:
    zone: int
    name: str
    x: float
    y: float
    yaw_deg: float


@dataclass(frozen=True)
class Checkpoint:
    name: str
    stage: str
    x: float
    y: float
    yaw_deg: float
    dwell_s: float = 0.0
    wait_for_task_code: bool = False
    timeout_s: float = 120.0


@dataclass(frozen=True)
class StartupScanPose:
    x: float
    y: float
    yaw_deg: float


def ops_start(start, ops_mount_yaw_deg=0.):
    """Only start-zone marks describe the shell. All station poses describe OPS."""
    alpha = mount_deg(ops_mount_yaw_deg)
    return replace(start, yaw_deg=start.yaw_deg + alpha) if alpha else start


def ops_sequence(sequence, ops_mount_yaw_deg=0.):
    if not ops_mount_yaw_deg:
        return sequence
    return tuple(ops_start(cp, ops_mount_yaw_deg) if cp.stage == "RETURN_TO_START"
                 else cp for cp in sequence)


def map_to_odom_yaw(
    start: StartZone,
    ops_reset_ros_yaw_deg: float,
    ops_mount_yaw_deg: float = 0.,
) -> float:
    """Return the ROS map->odom yaw for a reset OPS at the start zone."""

    start = ops_start(start, ops_mount_yaw_deg)
    return math.atan2(
        math.sin(
            math.radians(start.yaw_deg - ops_reset_ros_yaw_deg)
        ),
        math.cos(
            math.radians(start.yaw_deg - ops_reset_ros_yaw_deg)
        ),
    )


def startup_scan_poses(
    start: StartZone,
    departure_m: float,
    clockwise_deg: float,
) -> tuple[StartupScanPose, StartupScanPose]:
    yaw = math.radians(start.yaw_deg)
    departure = StartupScanPose(
        x=start.x + departure_m * math.cos(yaw),
        y=start.y + departure_m * math.sin(yaw),
        yaw_deg=start.yaw_deg,
    )
    rotated_yaw = math.atan2(
        math.sin(yaw - math.radians(clockwise_deg)),
        math.cos(yaw - math.radians(clockwise_deg)),
    )
    rotated = StartupScanPose(
        x=departure.x,
        y=departure.y,
        yaw_deg=math.degrees(rotated_yaw),
    )
    return departure, rotated


@dataclass(frozen=True)
class MissionDefinition:
    frame_id: str
    start_zones: dict[int, StartZone]
    checkpoints: tuple[Checkpoint, ...]
    corridors: CorridorNetwork

    def checkpoint_sequence(self, zone: int) -> tuple[Checkpoint, ...]:
        start = self.start_zones.get(zone)
        if start is None:
            raise ValueError(f"unknown start zone {zone}")
        sequence = []
        for checkpoint in self.checkpoints:
            if checkpoint.stage == "RETURN_TO_START":
                sequence.append(
                    Checkpoint(
                        name=f"返回{start.name}",
                        stage=checkpoint.stage,
                        x=start.x,
                        y=start.y,
                        yaw_deg=start.yaw_deg,
                        dwell_s=checkpoint.dwell_s,
                        timeout_s=checkpoint.timeout_s,
                    )
                )
            else:
                sequence.append(checkpoint)
        return tuple(sequence)


def load_mission_definition(path: str | Path) -> MissionDefinition:
    with open(path, "r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream) or {}
    root = document.get("mission", document)
    zones = {}
    for item in root.get("start_zones", []):
        zone = int(item["zone"])
        zones[zone] = StartZone(
            zone=zone,
            name=str(item["name"]),
            x=float(item["x"]),
            y=float(item["y"]),
            yaw_deg=float(item.get("yaw_deg", 0.0)),
        )
    checkpoints = tuple(
        Checkpoint(
            name=str(item["name"]),
            stage=str(item.get("stage", item["name"])),
            x=float(item["x"]),
            y=float(item["y"]),
            yaw_deg=float(item.get("yaw_deg", 0.0)),
            dwell_s=float(item.get("dwell_s", 0.0)),
            wait_for_task_code=bool(item.get("wait_for_task_code", False)),
            timeout_s=float(item.get("timeout_s", 120.0)),
        )
        for item in root.get("checkpoints", [])
    )
    if not zones:
        raise ValueError("mission config has no start zones")
    if not checkpoints:
        raise ValueError("mission config has no checkpoints")
    return MissionDefinition(
        frame_id=str(root.get("frame_id", "map")),
        start_zones=zones,
        checkpoints=checkpoints,
        corridors=CorridorNetwork(root["corridors"]),
    )
