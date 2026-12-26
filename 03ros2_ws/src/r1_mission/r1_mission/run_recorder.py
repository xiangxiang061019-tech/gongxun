"""Automatic structured telemetry recorder for competition map runs."""

from __future__ import annotations

import csv
from datetime import datetime
import json
import math
import numbers
import os
from pathlib import Path
import time

try:
    import yaml
except ImportError:  # pragma: no cover - optional on minimal Windows test Python
    yaml = None

from .drive_plan import in_body, wrap


BASE_CONTROL_PARAMETERS = (
    "twist_filter_alpha",
    "max_vx_m_s",
    "max_vy_m_s",
    "max_wz_rad_s",
    "command_y_sign",
    "command_yaw_sign",
    "ops_x_sign",
    "ops_y_sign",
    "ops_yaw_sign",
    "ops_yaw_offset_deg",
    "odom_x_offset_m",
    "odom_y_offset_m",
    "status_timeout_s",
    "cmd_timeout_s",
    "pose_timeout_s",
    "maximum_pose_dt_s",
    "ops_text_timeout_s",
    "require_ops_ready",
    "motion_enabled",
)


SMOOTHER_CONTROL_PARAMETERS = (
    "max_velocity", "min_velocity", "max_accel", "max_decel",
    "smoothing_frequency", "deadband_velocity", "feedback", "velocity_timeout",
)


SUMMARY_COLUMNS = (
    "run_id",
    "started_at",
    "finished_at",
    "start_zone",
    "status",
    "controller_mode",
    "task_code",
    "completed_checkpoints",
    "total_checkpoints",
    "total_duration_s",
    "driving_duration_s",
    "dwell_duration_s",
    "planned_route_length_m",
    "actual_travel_m",
    "min_clearance_mm",
    "min_clearance_stage",
    "max_abs_cte_mm",
    "mppi_max_dt_ms",
    "mppi_over_80ms_count",
    "mppi_stale_count",
    "return_xy_err_mm",
    "return_yaw_err_deg",
    "max_vx_m_s",
    "max_abs_vy_m_s",
    "max_abs_wz_rad_s",
    "longest_lateral_mm",
    "total_replans",
    "error_message",
)


def _expand_path(raw: str) -> Path:
    return Path(os.path.expanduser(os.path.expandvars(str(raw).strip())))


def _pose_dict(pose) -> dict | None:
    if pose is None:
        return None
    return {
        "x": round(float(pose.x), 4),
        "y": round(float(pose.y), 4),
        "yaw_deg": round(math.degrees(wrap(float(pose.yaw))), 2),
    }


def _finite_round(value: float | None, digits: int) -> float | None:
    if value is None or not math.isfinite(value):
        return None
    return round(float(value), digits)


def signed_cross_track_error(pose, ref_poses) -> tuple[float | None, float | None]:
    """Return signed lateral error (m, +left) and heading error (rad) to ref_poses."""
    if pose is None or not ref_poses or len(ref_poses) < 2:
        return None, None
    best_dist_sq = math.inf
    best_cte = None
    best_yaw_err = None
    px, py, pyaw = float(pose.x), float(pose.y), float(pose.yaw)
    for i in range(len(ref_poses) - 1):
        a, b = ref_poses[i], ref_poses[i + 1]
        dx = float(b.x) - float(a.x)
        dy = float(b.y) - float(a.y)
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq <= 1e-12:
            continue
        t = ((px - float(a.x)) * dx + (py - float(a.y)) * dy) / seg_len_sq
        t = max(0.0, min(1.0, t))
        cx = float(a.x) + t * dx
        cy = float(a.y) + t * dy
        ex = px - cx
        ey = py - cy
        dist_sq = ex * ex + ey * ey
        if dist_sq < best_dist_sq:
            best_dist_sq = dist_sq
            seg_yaw = math.atan2(dy, dx)
            _, lateral = in_body(ex, ey, seg_yaw)
            best_cte = lateral
            best_yaw_err = wrap(pyaw - seg_yaw)
    return best_cte, best_yaw_err


def downsample_poses(poses, min_step_m: float = 0.05) -> list[dict]:
    """Keep first, last, and poses spaced by min_step_m or >=10 deg yaw change."""
    if not poses:
        return []
    kept = []
    last = None
    min_yaw = math.radians(10.0)
    for idx, pose in enumerate(poses):
        if idx == 0 or idx + 1 == len(poses):
            kept.append(_pose_dict(pose))
            last = pose
            continue
        step = math.hypot(float(pose.x) - float(last.x), float(pose.y) - float(last.y))
        dyaw = abs(wrap(float(pose.yaw) - float(last.yaw)))
        if step >= min_step_m or dyaw >= min_yaw:
            kept.append(_pose_dict(pose))
            last = pose
    return kept


def _read_yaml_file(path_str: str) -> dict | None:
    if yaml is None or not path_str:
        return None
    try:
        path = _expand_path(path_str)
        if not path.is_file():
            return None
        loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
        return loaded if isinstance(loaded, dict) else None
    except Exception:
        return None


def load_config_snapshot(
    *, mission_file: str = "", nav2_file: str = "", base_file: str = ""
) -> dict:
    """Capture key runtime parameters so every log stays reproducible."""
    snapshot: dict = {}

    if mission_doc := _read_yaml_file(mission_file):
        m = mission_doc.get("mission", {})
        corridors = m.get("corridors", {})
        snapshot["mission"] = {
            "corner_radius_m": corridors.get("corner_radius_m"),
            "x_m": corridors.get("x_m"),
            "y_m": corridors.get("y_m"),
            "dwell_s": [cp.get("dwell_s") for cp in m.get("checkpoints", [])],
        }

    if nav2_doc := _read_yaml_file(nav2_file):
        ctrl = nav2_doc.get("controller_server", {}).get("ros__parameters", {})
        follow = ctrl.get("FollowPath", {})
        checker = ctrl.get("general_goal_checker", {})
        local_cm = (
            nav2_doc.get("local_costmap", {})
            .get("local_costmap", {})
            .get("ros__parameters", {})
        )
        smoother = nav2_doc.get("velocity_smoother", {}).get("ros__parameters", {})
        snapshot["nav2"] = {
            "controller_frequency": ctrl.get("controller_frequency"),
            "general_goal_checker": {
                k: checker.get(k) for k in ("xy_goal_tolerance", "yaw_goal_tolerance")
                if k in checker
            },
            "FollowPath": {
                k: follow.get(k)
                for k in (
                    "vx_max",
                    "vx_min",
                    "vy_max",
                    "wz_max",
                    "ax_max",
                    "ax_min",
                    "ay_max",
                    "ay_min",
                    "az_max",
                    "time_steps",
                    "batch_size",
                    "CostCritic",
                    "PathAlignCritic",
                    "PathFollowCritic",
                    "PathAngleCritic",
                    "PreferForwardCritic",
                )
                if k in follow
            },
            "local_costmap": {
                "footprint": local_cm.get("footprint"),
                "cost_scaling_factor": local_cm.get("inflation_layer", {}).get(
                    "cost_scaling_factor"
                ),
                "inflation_radius": local_cm.get("inflation_layer", {}).get(
                    "inflation_radius"
                ),
            },
            "velocity_smoother": {
                k: smoother.get(k)
                for k in SMOOTHER_CONTROL_PARAMETERS
                if k in smoother
            },
        }

    if base_doc := _read_yaml_file(base_file):
        base = base_doc.get("r1_base", {}).get("ros__parameters", {})
        snapshot["r1_base"] = {
            k: base.get(k)
            for k in BASE_CONTROL_PARAMETERS
            if k in base
        }

    return snapshot


def _append_summary_csv(csv_path: Path, summary: dict) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    write_header = not csv_path.exists() or csv_path.stat().st_size == 0
    ret = summary.get("return_to_start") or {}
    row = {
        "run_id": summary["run_id"],
        "started_at": summary["started_at"],
        "finished_at": summary["finished_at"],
        "start_zone": summary["start_zone"],
        "status": summary["status"],
        "controller_mode": summary["controller_mode"],
        "task_code": summary["task_code"],
        "completed_checkpoints": summary["completed_checkpoints"],
        "total_checkpoints": summary["total_checkpoints"],
        "total_duration_s": summary["total_duration_s"],
        "driving_duration_s": summary["driving_duration_s"],
        "dwell_duration_s": summary["dwell_duration_s"],
        "planned_route_length_m": summary["planned_route_length_m"],
        "actual_travel_m": summary["actual_travel_m"],
        "min_clearance_mm": "" if summary["min_clearance_mm"] is None else summary["min_clearance_mm"],
        "min_clearance_stage": summary["min_clearance_stage"] or "",
        "max_abs_cte_mm": "" if summary["max_abs_cte_mm"] is None else summary["max_abs_cte_mm"],
        "mppi_max_dt_ms": "" if summary["mppi_max_dt_ms"] is None else summary["mppi_max_dt_ms"],
        "mppi_over_80ms_count": summary["mppi_over_80ms_count"],
        "mppi_stale_count": summary["mppi_stale_count"],
        "return_xy_err_mm": "" if ret.get("xy_err_mm") is None else ret["xy_err_mm"],
        "return_yaw_err_deg": "" if ret.get("yaw_err_deg") is None else ret["yaw_err_deg"],
        "max_vx_m_s": summary["max_vx_m_s"],
        "max_abs_vy_m_s": summary["max_abs_vy_m_s"],
        "max_abs_wz_rad_s": summary["max_abs_wz_rad_s"],
        "longest_lateral_mm": summary["longest_lateral_mm"],
        "total_replans": summary["total_replans"],
        "error_message": summary["error_message"],
    }
    with csv_path.open("a", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=SUMMARY_COLUMNS)
        if write_header:
            writer.writeheader()
        writer.writerow(row)


def _json_scalar(value):
    """ROS fixed-size arrays can yield NumPy scalars even in error frames."""
    if isinstance(value, numbers.Integral):
        return int(value)
    if isinstance(value, numbers.Real):
        return float(value) if math.isfinite(value) else None
    raise TypeError(f"unsupported telemetry value {type(value).__name__}")


class RunRecorder:
    """Buffer per-run telemetry in memory and flush it once the robot stops."""

    def __init__(
        self,
        *,
        log_dir: str = "~/r1_run_logs",
        log_file: str = "",
        record_trajectory: bool = True,
        sample_interval_s: float = 0.10,
    ) -> None:
        self.log_dir = str(log_dir or "~/r1_run_logs")
        self.log_file = str(log_file or "")
        self.record_trajectory = bool(record_trajectory)
        self.sample_interval_s = max(0.0, float(sample_interval_s))
        self.active = False
        self._run_id = ""
        self._started_at = ""
        self._start_mono = 0.0
        self._last_sample_mono = float("-inf")
        self._start_zone = 0
        self._controller_mode = "mppi"
        self._total_checkpoints = 0
        self._planned_route_length_m = 0.0
        self._navigation_setup_duration_s = 0.0
        self._task_code = ""
        self._config_snapshot: dict = {}
        self._start_diag: dict | None = None
        self._diag_events: list[dict] = []
        self._station_events: list[dict] = []
        self._legs: list[dict] = []
        self._trajectory: list[dict] = []

    def start_run(
        self,
        *,
        start_zone: int,
        controller_mode: str,
        total_checkpoints: int,
        planned_route_length_m: float = 0.0,
        config_snapshot: dict | None = None,
        start_diag: dict | None = None,
    ) -> None:
        now = datetime.now().astimezone()
        self._run_id = now.strftime("%Y%m%d_%H%M%S")
        self._started_at = now.isoformat(timespec="seconds")
        self._start_mono = time.monotonic()
        self._last_sample_mono = float("-inf")
        self._start_zone = int(start_zone)
        self._controller_mode = str(controller_mode)
        self._total_checkpoints = int(total_checkpoints)
        self._planned_route_length_m = round(float(planned_route_length_m), 3)
        self._navigation_setup_duration_s = 0.0
        self._task_code = ""
        self._config_snapshot = dict(config_snapshot or {})
        self._start_diag = dict(start_diag) if start_diag else None
        self._diag_events = []
        self._station_events = []
        self._legs = []
        self._trajectory = []
        self.active = True

    def set_planned_route_length(self, length_m: float) -> None:
        if self.active and math.isfinite(length_m):
            self._planned_route_length_m = round(float(length_m), 3)

    def set_config_snapshot(self, snapshot: dict) -> None:
        if self.active:
            self._config_snapshot = dict(snapshot)

    def record_navigation_setup_duration(self, seconds: float) -> None:
        """Accumulate preparation, planning and startup motion outside leg runs."""
        if self.active and math.isfinite(seconds) and seconds >= 0.0:
            self._navigation_setup_duration_s += seconds

    def set_task_code(self, task_code: str) -> None:
        if self.active and task_code:
            self._task_code = str(task_code)

    def record_diag_event(self, event: dict) -> None:
        if not self.active or len(self._diag_events) >= 50:
            return
        entry = dict(event)
        entry.setdefault("t_s", round(max(0.0, time.monotonic() - self._start_mono), 3))
        self._diag_events.append(entry)

    def record_station_event(self, event: dict) -> None:
        """Keep the complete bounded station sequence, independent of diagnostic bursts."""
        if self.active:
            entry = dict(event)
            entry.setdefault("t_s", round(max(0., time.monotonic()-self._start_mono), 3))
            self._station_events.append(entry)

    def record_sample(
        self,
        *,
        stage: str,
        phase: str,
        pose,
        velocity: tuple[float, float, float],
        command: tuple[float, float, float],
        clearance_m: float,
        nav_command: tuple[float, float, float] = (0.0, 0.0, 0.0),
        smoothed_command: tuple[float, float, float] = (0.0, 0.0, 0.0),
        cte_m: float | None = None,
        heading_err_rad: float | None = None,
    ) -> None:
        if not self.active or not self.record_trajectory or pose is None:
            return
        now = time.monotonic()
        if (
            self.sample_interval_s > 0.0
            and now - self._last_sample_mono < self.sample_interval_s - 1e-6
        ):
            return
        self._last_sample_mono = now
        self._trajectory.append(
            {
                "t_s": round(max(0.0, now - self._start_mono), 3),
                "stage": stage,
                "phase": phase,
                "x": round(float(pose.x), 4),
                "y": round(float(pose.y), 4),
                "yaw_deg": round(math.degrees(wrap(float(pose.yaw))), 2),
                "vx": round(float(velocity[0]), 3),
                "vy": round(float(velocity[1]), 3),
                "wz": round(float(velocity[2]), 3),
                "cmd_vx": round(float(command[0]), 3),
                "cmd_vy": round(float(command[1]), 3),
                "cmd_wz": round(float(command[2]), 3),
                "nav_vx": round(float(nav_command[0]), 3),
                "nav_vy": round(float(nav_command[1]), 3),
                "nav_wz": round(float(nav_command[2]), 3),
                "smooth_vx": round(float(smoothed_command[0]), 3),
                "smooth_vy": round(float(smoothed_command[1]), 3),
                "smooth_wz": round(float(smoothed_command[2]), 3),
                "cte_mm": _finite_round(None if cte_m is None else cte_m * 1000.0, 1),
                "heading_err_deg": _finite_round(
                    None if heading_err_rad is None else math.degrees(heading_err_rad), 2
                ),
                "clearance_mm": _finite_round(clearance_m * 1000.0, 1),
            }
        )

    def record_leg(
        self,
        *,
        index: int,
        stage: str,
        name: str,
        target_pose,
        metrics: dict | None,
        ok: bool,
        error: str = "",
        dwell_s: float = 0.0,
    ) -> None:
        if not self.active:
            return
        m = dict(metrics or {})
        phase_s = dict(
            m.get("phase_s") or {"departure": 0.0, "pivot": 0.0, "mppi": 0.0, "dock": 0.0}
        )
        mppi_timing = dict(
            m.get("mppi_timing")
            or {
                "frames": 0,
                "avg_dt_ms": None,
                "max_dt_ms": None,
                "over_80ms_count": 0,
                "stale_count": 0,
            }
        )
        self._legs.append(
            {
                "index": int(index),
                "stage": str(stage),
                "name": str(name),
                "ok": bool(ok),
                "error": str(error or ""),
                "target_pose": _pose_dict(target_pose),
                "final_pose": m.get("final_pose"),
                "braking_frames": m.get("braking_frames", []),
                "executor": m.get("executor"),
                "max_poll_gap_ms": _finite_round(m.get("max_poll_gap_ms"), 2),
                "duration_s": round(float(m.get("duration_s", 0.0)), 3),
                "dwell_s": round(float(dwell_s), 3),
                "phase_s": {
                    key: round(float(phase_s.get(key, 0.0)), 3)
                    for key in dict.fromkeys(("departure", "pivot", "mppi", "dock", *phase_s))
                },
                "xy_err_mm": _finite_round(m.get("xy_err_mm"), 2),
                "yaw_err_deg": _finite_round(m.get("yaw_err_deg"), 2),
                "min_clearance_mm": _finite_round(m.get("min_clearance_mm"), 1),
                "min_clearance_pose": m.get("min_clearance_pose"),
                "max_abs_cte_mm": _finite_round(m.get("max_abs_cte_mm"), 1),
                "max_cte_left_mm": _finite_round(m.get("max_cte_left_mm"), 1),
                "max_cte_right_mm": _finite_round(m.get("max_cte_right_mm"), 1),
                "mppi_timing": mppi_timing,
                "max_vx_m_s": round(float(m.get("max_vx_m_s", 0.0)), 3),
                "max_abs_vy_m_s": round(float(m.get("max_abs_vy_m_s", 0.0)), 3),
                "max_abs_wz_rad_s": round(float(m.get("max_abs_wz_rad_s", 0.0)), 3),
                "actual_travel_m": round(float(m.get("actual_travel_m", 0.0)), 3),
                "attempts": int(m.get("attempts", 1)),
                "track_count": int(m.get("track_count", 0)),
                "planned_poses": list(m.get("planned_poses") or ()),
            }
        )

    def finish_run(
        self,
        *,
        status: str,
        error_message: str = "",
        longest_lateral_mm: float = 0.0,
        total_replans: int = 0,
        end_diag: dict | None = None,
    ) -> dict | None:
        if not self.active:
            return None
        self.active = False

        finished_now = datetime.now().astimezone()
        wall_s = max(0.0, time.monotonic() - self._start_mono)
        total_duration_s = round(wall_s, 3)
        driving_duration_s = round(sum(leg["duration_s"] for leg in self._legs), 3)
        navigation_setup_duration_s = round(self._navigation_setup_duration_s, 3)
        navigation_duration_s = round(driving_duration_s + navigation_setup_duration_s, 3)
        dwell_duration_s = round(sum(leg["dwell_s"] for leg in self._legs), 3)
        actual_travel_m = round(sum(leg["actual_travel_m"] for leg in self._legs), 3)
        completed_checkpoints = sum(1 for leg in self._legs if leg["ok"])

        worst_clr = math.inf
        worst_stage = None
        worst_pose = None
        max_cte = -1.0
        max_cte_stage = None
        mppi_max_dt = 0.0
        mppi_over_80 = 0
        mppi_stale = 0
        for leg in self._legs:
            clr = leg.get("min_clearance_mm")
            if clr is not None and clr < worst_clr:
                worst_clr = clr
                worst_stage = leg["stage"]
                worst_pose = leg.get("min_clearance_pose")
            cte = leg.get("max_abs_cte_mm")
            if cte is not None and cte > max_cte:
                max_cte = cte
                max_cte_stage = leg["stage"]
            timing = leg.get("mppi_timing") or {}
            if timing.get("max_dt_ms") is not None:
                mppi_max_dt = max(mppi_max_dt, float(timing["max_dt_ms"]))
            mppi_over_80 += int(timing.get("over_80ms_count", 0))
            mppi_stale += int(timing.get("stale_count", 0))

        return_leg = next(
            (leg for leg in reversed(self._legs) if leg["stage"] == "RETURN_TO_START"),
            None,
        )
        return_summary = (
            {
                "xy_err_mm": return_leg["xy_err_mm"],
                "yaw_err_deg": return_leg["yaw_err_deg"],
                "final_pose": return_leg["final_pose"],
                "duration_s": return_leg["duration_s"],
            }
            if return_leg is not None
            else None
        )

        max_vx = max((leg["max_vx_m_s"] for leg in self._legs), default=0.0)
        max_vy = max((leg["max_abs_vy_m_s"] for leg in self._legs), default=0.0)
        max_wz = max((leg["max_abs_wz_rad_s"] for leg in self._legs), default=0.0)

        summary = {
            "run_id": self._run_id,
            "started_at": self._started_at,
            "finished_at": finished_now.isoformat(timespec="seconds"),
            "start_zone": self._start_zone,
            "status": str(status),
            "error_message": str(error_message or ""),
            "controller_mode": self._controller_mode,
            "task_code": self._task_code,
            "completed_checkpoints": completed_checkpoints,
            "total_checkpoints": self._total_checkpoints,
            "total_duration_s": total_duration_s,
            # Keep the existing navigation-only metric for historic reports.
            # The eight-stop result includes preparation, dwell and cleanup.
            "eight_stop_wall_60s_met": (
                status == "COMPLETED" and len(self._legs) == 8
                and completed_checkpoints == self._total_checkpoints == 8
                and return_leg is self._legs[-1]
                and all(leg["dwell_s"] >= 1.0 for leg in self._legs)
                and wall_s <= 60.0
            ),
            "route_time_target_s": 60.0,
            "route_time_target_basis": "navigation_duration_s",
            "route_time_target_met": (
                status == "COMPLETED"
                and completed_checkpoints == self._total_checkpoints
                and navigation_duration_s <= 60.0
            ),
            "driving_duration_s": driving_duration_s,
            "navigation_setup_duration_s": navigation_setup_duration_s,
            "navigation_duration_s": navigation_duration_s,
            "dwell_duration_s": dwell_duration_s,
            "planned_route_length_m": self._planned_route_length_m,
            "actual_travel_m": actual_travel_m,
            "min_clearance_mm": _finite_round(worst_clr, 1),
            "min_clearance_stage": worst_stage,
            "min_clearance_pose": worst_pose,
            "max_abs_cte_mm": round(max_cte, 1) if max_cte >= 0.0 else None,
            "max_abs_cte_stage": max_cte_stage,
            "mppi_max_dt_ms": round(mppi_max_dt, 1) if mppi_max_dt > 0.0 else None,
            "mppi_over_80ms_count": mppi_over_80,
            "mppi_stale_count": mppi_stale,
            "max_vx_m_s": round(max_vx, 3),
            "max_abs_vy_m_s": round(max_vy, 3),
            "max_abs_wz_rad_s": round(max_wz, 3),
            "longest_lateral_mm": round(float(longest_lateral_mm), 1),
            "total_replans": int(total_replans),
            "return_to_start": return_summary,
        }
        payload = {
            "summary": summary,
            "config_snapshot": self._config_snapshot,
            "diagnostics": {
                "start": self._start_diag,
                "end": dict(end_diag) if end_diag else None,
                "events": list(self._diag_events),
            },
            "station_events": list(self._station_events),
            "legs": list(self._legs),
            "trajectory": list(self._trajectory),
        }

        summary_csv_path: str | None = None
        latest_path: str | None = None
        if self.log_file.strip():
            target = _expand_path(self.log_file)
            target.parent.mkdir(parents=True, exist_ok=True)
            suffix = target.suffix.lower()
            if suffix == ".jsonl":
                with target.open("a", encoding="utf-8") as handle:
                    handle.write(json.dumps(payload, default=_json_scalar, ensure_ascii=False) + "\n")
            elif suffix == ".csv":
                _append_summary_csv(target, summary)
                summary_csv_path = str(target)
            else:
                target.write_text(
                    json.dumps(payload, default=_json_scalar, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8",
                )
                csv_target = target.parent / "runs_summary.csv"
                _append_summary_csv(csv_target, summary)
                summary_csv_path = str(csv_target)
            report_path = str(target)
        else:
            directory = _expand_path(self.log_dir)
            directory.mkdir(parents=True, exist_ok=True)
            safe_status = str(status).lower()
            report = directory / f"run_{self._run_id}_zone{self._start_zone}_{safe_status}.json"
            text = json.dumps(payload, default=_json_scalar, ensure_ascii=False, indent=2) + "\n"
            report.write_text(text, encoding="utf-8")
            latest = directory / "latest_run.json"
            latest.write_text(text, encoding="utf-8")
            csv_target = directory / "runs_summary.csv"
            _append_summary_csv(csv_target, summary)
            report_path = str(report)
            latest_path = str(latest)
            summary_csv_path = str(csv_target)

        return {
            "report_path": report_path,
            "summary_csv_path": summary_csv_path,
            "latest_path": latest_path,
            "summary": summary,
        }
