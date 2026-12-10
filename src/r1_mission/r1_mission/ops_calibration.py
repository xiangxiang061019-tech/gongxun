"""ROS-free SE(2) map->odom drift corrector (Update_OPS equivalent) for r1_mission."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time

from .drive_plan import Pose, wrap
from .mission_definition import StartZone, map_to_odom_yaw


@dataclass(frozen=True)
class RigidTransform2D:
    """Rigid 2D transform mapping odom coordinates into map coordinates."""

    tx: float = 0.0
    ty: float = 0.0
    dyaw: float = 0.0

    def apply(self, odom_pose: Pose) -> Pose:
        c = math.cos(self.dyaw)
        s = math.sin(self.dyaw)
        return Pose(
            self.tx + c * odom_pose.x - s * odom_pose.y,
            self.ty + s * odom_pose.x + c * odom_pose.y,
            wrap(odom_pose.yaw + self.dyaw),
        )

    def as_dict(self) -> dict:
        return {
            "tx_m": round(float(self.tx), 5),
            "ty_m": round(float(self.ty), 5),
            "dyaw_deg": round(math.degrees(wrap(float(self.dyaw))), 3),
        }


@dataclass
class OpsUpdateConfig:
    """Safety and stage rules for stationary Update_OPS drift clearing."""

    enabled: bool = True
    max_xy_corr_m: float = 0.15
    max_yaw_corr_deg: float = 12.0
    max_linear_speed_mps: float = 0.02
    max_angular_speed_rps: float = 0.08
    odom_max_age_s: float = 0.25
    correct_yaw: bool = True
    # 2027 rule: raw turntable placement varies by +-100mm; only fixed ring stations update global OPS.
    allowed_stages: tuple[str, ...] = ("ROUGH_1", "STORAGE_1", "ROUGH_2", "STORAGE_2")


@dataclass(frozen=True)
class OpsUpdateResult:
    """Outcome of a single Update_OPS calibration attempt."""

    accepted: bool
    stage: str
    reason: str
    before_map_pose: Pose | None
    target_map_pose: Pose
    raw_odom_pose: Pose | None
    dx_mm: float
    dy_mm: float
    dist_mm: float
    dyaw_deg: float
    new_transform: RigidTransform2D | None
    stamp_mono: float

    def as_dict(self) -> dict:
        return {
            "accepted": bool(self.accepted),
            "stage": self.stage,
            "reason": self.reason,
            "dx_mm": round(float(self.dx_mm), 2) if math.isfinite(self.dx_mm) else None,
            "dy_mm": round(float(self.dy_mm), 2) if math.isfinite(self.dy_mm) else None,
            "dist_mm": round(float(self.dist_mm), 2) if math.isfinite(self.dist_mm) else None,
            "dyaw_deg": round(float(self.dyaw_deg), 3) if math.isfinite(self.dyaw_deg) else None,
            "new_transform": self.new_transform.as_dict() if self.new_transform is not None else None,
            "stamp_mono": round(float(self.stamp_mono), 3),
        }


class OpsDriftCorrector:
    """Maintains exact map->odom SE(2) transform and clears OPS drift at fixed stations."""

    def __init__(self, cfg: OpsUpdateConfig | None = None) -> None:
        self.cfg = cfg or OpsUpdateConfig()
        self.transform = RigidTransform2D()
        self.initialized = False
        self.history: list[OpsUpdateResult] = []

    def reset_to_start_zone(
        self, start: StartZone, ops_reset_ros_yaw_deg: float = 0.0
    ) -> RigidTransform2D:
        dyaw = map_to_odom_yaw(start, ops_reset_ros_yaw_deg)
        self.transform = RigidTransform2D(float(start.x), float(start.y), dyaw)
        self.initialized = True
        self.history.clear()
        return self.transform

    def reset_identity(self) -> RigidTransform2D:
        self.transform = RigidTransform2D(0.0, 0.0, 0.0)
        self.initialized = True
        self.history.clear()
        return self.transform

    def odom_to_map(self, odom_pose: Pose) -> Pose:
        return self.transform.apply(odom_pose)

    def _reject(
        self,
        stage: str,
        reason: str,
        target_map_pose: Pose,
        raw_odom_pose: Pose | None,
        now: float,
        *,
        before: Pose | None = None,
        dx_mm: float = 0.0,
        dy_mm: float = 0.0,
        dist_mm: float = 0.0,
        dyaw_deg: float = 0.0,
    ) -> OpsUpdateResult:
        res = OpsUpdateResult(
            accepted=False,
            stage=stage,
            reason=reason,
            before_map_pose=before,
            target_map_pose=target_map_pose,
            raw_odom_pose=raw_odom_pose,
            dx_mm=dx_mm,
            dy_mm=dy_mm,
            dist_mm=dist_mm,
            dyaw_deg=dyaw_deg,
            new_transform=None,
            stamp_mono=now,
        )
        self.history.append(res)
        return res

    def update_from_station(
        self,
        stage: str,
        target_map_pose: Pose,
        raw_odom_pose: Pose | None,
        raw_odom_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0),
        raw_odom_stamp: float | None = None,
        *,
        aligned: bool = True,
        now_mono: float | None = None,
        force: bool = False,
    ) -> OpsUpdateResult:
        now = time.monotonic() if now_mono is None else float(now_mono)

        if not self.cfg.enabled and not force:
            return self._reject(stage, "disabled", target_map_pose, raw_odom_pose, now)
        if not aligned and not force:
            return self._reject(stage, "not_aligned", target_map_pose, raw_odom_pose, now)
        if not force and stage not in self.cfg.allowed_stages:
            return self._reject(stage, "stage_not_allowed", target_map_pose, raw_odom_pose, now)
        if raw_odom_pose is None:
            return self._reject(stage, "odom_unavailable", target_map_pose, None, now)
        if raw_odom_stamp is not None and (now - float(raw_odom_stamp)) > self.cfg.odom_max_age_s:
            return self._reject(stage, "odom_stale", target_map_pose, raw_odom_pose, now)

        lin_speed = math.hypot(float(raw_odom_velocity[0]), float(raw_odom_velocity[1]))
        ang_speed = abs(float(raw_odom_velocity[2]))
        if lin_speed > self.cfg.max_linear_speed_mps or ang_speed > self.cfg.max_angular_speed_rps:
            return self._reject(stage, "not_stationary", target_map_pose, raw_odom_pose, now)

        before = self.transform.apply(raw_odom_pose)
        dx = float(target_map_pose.x) - before.x
        dy = float(target_map_pose.y) - before.y
        dist = math.hypot(dx, dy)
        dyaw = wrap(float(target_map_pose.yaw) - before.yaw) if self.cfg.correct_yaw else 0.0
        dx_mm = dx * 1000.0
        dy_mm = dy * 1000.0
        dist_mm = dist * 1000.0
        dyaw_deg = math.degrees(dyaw)

        if not force:
            if dist > self.cfg.max_xy_corr_m:
                return self._reject(
                    stage,
                    "xy_drift_exceeds_limit",
                    target_map_pose,
                    raw_odom_pose,
                    now,
                    before=before,
                    dx_mm=dx_mm,
                    dy_mm=dy_mm,
                    dist_mm=dist_mm,
                    dyaw_deg=dyaw_deg,
                )
            if abs(dyaw_deg) > self.cfg.max_yaw_corr_deg:
                return self._reject(
                    stage,
                    "yaw_drift_exceeds_limit",
                    target_map_pose,
                    raw_odom_pose,
                    now,
                    before=before,
                    dx_mm=dx_mm,
                    dy_mm=dy_mm,
                    dist_mm=dist_mm,
                    dyaw_deg=dyaw_deg,
                )

        if self.cfg.correct_yaw:
            new_dyaw = wrap(float(target_map_pose.yaw) - float(raw_odom_pose.yaw))
            c = math.cos(new_dyaw)
            s = math.sin(new_dyaw)
            new_tx = float(target_map_pose.x) - (c * float(raw_odom_pose.x) - s * float(raw_odom_pose.y))
            new_ty = float(target_map_pose.y) - (s * float(raw_odom_pose.x) + c * float(raw_odom_pose.y))
        else:
            new_dyaw = self.transform.dyaw
            new_tx = self.transform.tx + dx
            new_ty = self.transform.ty + dy

        new_tf = RigidTransform2D(new_tx, new_ty, new_dyaw)
        self.transform = new_tf
        self.initialized = True
        res = OpsUpdateResult(
            accepted=True,
            stage=stage,
            reason="ok",
            before_map_pose=before,
            target_map_pose=target_map_pose,
            raw_odom_pose=raw_odom_pose,
            dx_mm=dx_mm,
            dy_mm=dy_mm,
            dist_mm=dist_mm,
            dyaw_deg=dyaw_deg,
            new_transform=new_tf,
            stamp_mono=now,
        )
        self.history.append(res)
        return res

    def summary(self) -> dict:
        accepted = [r for r in self.history if r.accepted]
        rejected = [r for r in self.history if not r.accepted]
        return {
            "initialized": self.initialized,
            "transform": self.transform.as_dict(),
            "accepted_count": len(accepted),
            "rejected_count": len(rejected),
            "total_xy_corr_mm": round(sum(r.dist_mm for r in accepted), 2),
            "last_update": self.history[-1].as_dict() if self.history else None,
            "history": [r.as_dict() for r in self.history[-10:]],
        }
