"""ROS-free web UI calibration session for ring_station.json and station_align.json."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Callable, Sequence

from r1_mission.calibrate_ring_station import (
    DEFAULT_RING_STATION_PATH,
    atomic_write_json,
    body_displacement_mm_deg,
    build_ring_station_doc,
    compute_ring_affine,
    reload_vision_rings,
    ring_vision_error,
    sample_rings_from_api,
    save_station_align_matrix,
    solve_chassis_image_to_motion,
)
from r1_mission.drive_plan import Pose
from r1_mission.visual_align import (
    DEFAULT_ALIGN_CONFIG_PATH,
    RingAlignController,
    load_align_config,
)

VALID_STEPS = ("ref", "x", "y", "yaw")


def normalize_vision_root(board_api: str) -> str:
    """Convert BridgeNode board_api URL into root expected by sample_rings_from_api."""
    root = str(board_api or "").strip().rstrip("/")
    if root.endswith("/api/v3"):
        root = root[: -len("/api/v3")]
    return root or "http://127.0.0.1:8091"


def _read_json_safe(path: Path) -> dict | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except Exception:
        return None


def _is_valid_3x3(matrix: object) -> bool:
    if not isinstance(matrix, (list, tuple)) or len(matrix) != 3:
        return False
    for row in matrix:
        if not isinstance(row, (list, tuple)) or len(row) != 3:
            return False
        if any(not math.isfinite(float(v)) for v in row):
            return False
    return True


def _is_valid_2x2(matrix: object) -> bool:
    if not isinstance(matrix, (list, tuple)) or len(matrix) != 2:
        return False
    for row in matrix:
        if not isinstance(row, (list, tuple)) or len(row) != 2:
            return False
        if any(not math.isfinite(float(v)) for v in row):
            return False
    return True


class RingCalibSession:
    """Thread-safe 1-click & 4-step hand-push calibration workflow for the R1 Web UI."""

    def __init__(
        self,
        vision_root: str,
        *,
        pose_provider: Callable[[], Pose | None] | None = None,
        ring_station_path: str | Path = DEFAULT_RING_STATION_PATH,
        station_align_path: str | Path = DEFAULT_ALIGN_CONFIG_PATH,
        sampler: Callable[..., dict] = sample_rings_from_api,
        reloader: Callable[[str], tuple[bool, str]] = reload_vision_rings,
    ) -> None:
        self.vision_root = normalize_vision_root(vision_root)
        self._pose_provider = pose_provider
        self.ring_station_path = Path(os.path.expanduser(str(ring_station_path)))
        self.station_align_path = Path(os.path.expanduser(str(station_align_path)))
        self._sampler = sampler
        self._reloader = reloader
        self._lock = threading.RLock()
        self.spacing_mm = 150.0
        self.steps: dict[str, dict | None] = {k: None for k in VALID_STEPS}

    def _existing_chassis_matrix(self) -> list[list[float]] | None:
        align_doc = _read_json_safe(self.station_align_path)
        if align_doc is not None:
            mat = (align_doc.get("rings") or {}).get("chassis_image_to_motion")
            if _is_valid_3x3(mat):
                return [[float(mat[r][c]) for c in range(3)] for r in range(3)]
        ring_doc = _read_json_safe(self.ring_station_path)
        if ring_doc is not None:
            mat = (ring_doc.get("correction_calibration") or {}).get(
                "chassis_image_to_motion"
            )
            if _is_valid_3x3(mat):
                return [[float(mat[r][c]) for c in range(3)] for r in range(3)]
        return None

    def _pose_snapshot(self) -> tuple[bool, dict | None]:
        pose = self._pose_provider() if self._pose_provider is not None else None
        if pose is None:
            return False, None
        return True, {
            "x_mm": round(float(pose.x) * 1000.0, 2),
            "y_mm": round(float(pose.y) * 1000.0, 2),
            "yaw_deg": round(math.degrees(float(pose.yaw)), 3),
        }

    def status(self) -> dict:
        """Return saved calibration file metadata, /odom readiness, and 4-step progress."""
        with self._lock:
            ring_doc = _read_json_safe(self.ring_station_path)
            ref = (ring_doc or {}).get("reference") or {}
            geom = (ring_doc or {}).get("geometry") or {}
            centers = ref.get("ring_centers_px")
            affine = ref.get("image_to_station_affine")
            ring_calibrated = (
                isinstance(centers, list)
                and len(centers) == 3
                and _is_valid_2x2(affine)
            )
            ring_info = {
                "path": str(self.ring_station_path),
                "exists": self.ring_station_path.is_file(),
                "calibrated": ring_calibrated,
                "px_per_mm": ref.get("px_per_mm"),
                "station_yaw_deg": ref.get("station_yaw_deg"),
                "ring_centers_px": centers,
                "spacing_mm": geom.get("center_spacing_mm"),
                "saved_at_utc": (ring_doc or {}).get("saved_at_utc"),
            }

            align_doc = _read_json_safe(self.station_align_path)
            align_mat = ((align_doc or {}).get("rings") or {}).get(
                "chassis_image_to_motion"
            )
            align_info = {
                "path": str(self.station_align_path),
                "exists": self.station_align_path.is_file(),
                "calibrated": _is_valid_3x3(align_mat),
                "chassis_image_to_motion": align_mat if _is_valid_3x3(align_mat) else None,
            }

            odom_ready, odom_pose = self._pose_snapshot()

            step_summary = {}
            for key in VALID_STEPS:
                entry = self.steps[key]
                if entry is None:
                    step_summary[key] = {
                        "captured": False,
                        "source": None,
                        "disp_mm_deg": None,
                        "vision_err": None,
                        "jitter_px": None,
                    }
                else:
                    step_summary[key] = {
                        "captured": True,
                        "source": entry.get("source"),
                        "disp_mm_deg": entry.get("disp_mm_deg"),
                        "vision_err": entry.get("vision_err"),
                        "jitter_px": round(float(entry.get("jitter_px", 0.0)), 3),
                    }

            return {
                "vision_root": self.vision_root,
                "ring_station": ring_info,
                "station_align": align_info,
                "odom_ready": odom_ready,
                "odom_pose": odom_pose,
                "session": {
                    "spacing_mm": self.spacing_mm,
                    "steps": step_summary,
                    "ready_to_solve": all(self.steps[k] is not None for k in VALID_STEPS),
                },
            }

    def quick_calibrate(self, *, spacing_mm: float = 150.0, samples: int = 5) -> dict:
        """One-click capture of ring_station.json while preserving any existing 3x3 matrix."""
        spacing = float(spacing_mm)
        if not math.isfinite(spacing) or spacing <= 0.0:
            raise ValueError(f"三圆环间距必须 > 0 mm，当前: {spacing_mm}")
        n_samples = max(1, int(samples))
        sample = self._sampler(self.vision_root, samples=n_samples)
        with self._lock:
            existing_matrix = self._existing_chassis_matrix()
            doc = build_ring_station_doc(
                sample["centers_px"],
                sample["yaw_deg"],
                spacing_mm=spacing,
                chassis_image_to_motion=existing_matrix,
            )
            saved_path = atomic_write_json(doc, self.ring_station_path)
            self.spacing_mm = spacing
        reloaded, reload_msg = self._reloader(self.vision_root)
        ref = doc["reference"]
        return {
            "ok": True,
            "saved_path": str(saved_path),
            "reloaded": reloaded,
            "reload_msg": reload_msg,
            "px_per_mm": ref["px_per_mm"],
            "yaw_deg": ref["station_yaw_deg"],
            "jitter_px": round(float(sample.get("jitter_px", 0.0)), 3),
            "centers_px": ref["ring_centers_px"],
            "preserved_matrix": existing_matrix is not None,
            "status": self.status(),
        }

    def capture_step(
        self,
        step: str,
        *,
        spacing_mm: float | None = None,
        samples: int = 5,
        manual_disp: Sequence[float] | None = None,
    ) -> dict:
        """Capture one of the 4 steps ('ref', 'x', 'y', 'yaw') for 3x3 direction matrix."""
        key = str(step or "").strip().lower()
        if key not in VALID_STEPS:
            raise ValueError(f"无效的标定步骤: {step!r}，应为 {VALID_STEPS}")
        if spacing_mm is not None:
            spacing = float(spacing_mm)
            if not math.isfinite(spacing) or spacing <= 0.0:
                raise ValueError(f"三圆环间距必须 > 0 mm，当前: {spacing_mm}")
        else:
            spacing = None

        n_samples = max(1, int(samples))
        sample = self._sampler(self.vision_root, samples=n_samples)
        cur_pose = self._pose_provider() if self._pose_provider is not None else None

        with self._lock:
            if key == "ref":
                use_spacing = spacing if spacing is not None else self.spacing_mm
                affine, px_per_mm = compute_ring_affine(
                    sample["centers_px"], spacing_mm=use_spacing
                )
                self.spacing_mm = use_spacing
                self.steps = {k: None for k in VALID_STEPS}
                self.steps["ref"] = {
                    "centers_px": [tuple(pt) for pt in sample["centers_px"]],
                    "yaw_deg": float(sample["yaw_deg"]),
                    "jitter_px": float(sample.get("jitter_px", 0.0)),
                    "confidence": float(sample.get("confidence", 0.0)),
                    "pose": cur_pose,
                    "affine": affine,
                    "px_per_mm": px_per_mm,
                    "source": "odom" if cur_pose is not None else "vision_only",
                    "disp_mm_deg": [0.0, 0.0, 0.0],
                    "vision_err": [0.0, 0.0, 0.0],
                }
                return {
                    "ok": True,
                    "step": "ref",
                    "source": self.steps["ref"]["source"],
                    "px_per_mm": round(px_per_mm, 5),
                    "yaw_deg": round(float(sample["yaw_deg"]), 3),
                    "disp_mm_deg": [0.0, 0.0, 0.0],
                    "vision_err": [0.0, 0.0, 0.0],
                    "jitter_px": round(float(sample.get("jitter_px", 0.0)), 3),
                    "status": self.status(),
                }

            ref = self.steps.get("ref")
            if ref is None:
                raise RuntimeError("请先采集基准点 (1. 采基准 Ref)")

            if manual_disp is not None:
                if len(manual_disp) != 3:
                    raise ValueError("manual_disp 必须包含 3 个数值 [dx_mm, dy_mm, dyaw_deg]")
                disp = tuple(float(v) for v in manual_disp)
                if any(not math.isfinite(v) for v in disp):
                    raise ValueError("manual_disp 包含无效数值")
                if math.hypot(disp[0], disp[1]) < 1.0 and abs(disp[2]) < 0.5:
                    raise ValueError("手动手推位移过小（至少平移 >= 1mm 或旋转 >= 0.5°）")
                source = "manual"
            elif ref.get("pose") is not None and cur_pose is not None:
                disp = body_displacement_mm_deg(ref["pose"], cur_pose)
                if math.hypot(disp[0], disp[1]) < 3.0 and abs(disp[2]) < 1.0:
                    raise RuntimeError(
                        f"OPS /odom 检测位移过小 ({disp[0]:+.1f}mm, {disp[1]:+.1f}mm, {disp[2]:+.2f}°)，"
                        "请先按对应方向手推车体后再采集"
                    )
                source = "odom"
            else:
                raise RuntimeError(
                    "当前无 /odom 数据，请勾选或填写手动手推位移后再采集，或先启动 r1-base"
                )

            ex, ey, eyaw = ring_vision_error(
                sample["centers_px"],
                sample["yaw_deg"],
                ref["centers_px"],
                ref["yaw_deg"],
                ref["affine"],
            )
            disp_list = [round(disp[0], 2), round(disp[1], 2), round(disp[2], 3)]
            err_list = [round(ex, 3), round(ey, 3), round(eyaw, 3)]
            self.steps[key] = {
                "centers_px": [tuple(pt) for pt in sample["centers_px"]],
                "yaw_deg": float(sample["yaw_deg"]),
                "jitter_px": float(sample.get("jitter_px", 0.0)),
                "confidence": float(sample.get("confidence", 0.0)),
                "disp": disp,
                "source": source,
                "disp_mm_deg": disp_list,
                "vision_err": err_list,
            }
            return {
                "ok": True,
                "step": key,
                "source": source,
                "disp_mm_deg": disp_list,
                "vision_err": err_list,
                "jitter_px": round(float(sample.get("jitter_px", 0.0)), 3),
                "status": self.status(),
            }

    def solve_and_save(self) -> dict:
        """Solve 3x3 chassis_image_to_motion from 4 captured steps and persist both files."""
        with self._lock:
            missing = [k for k in VALID_STEPS if self.steps[k] is None]
            if missing:
                raise RuntimeError(f"尚未完成全部 4 步采集，缺少: {', '.join(missing)}")
            ref = self.steps["ref"]
            assert ref is not None
            offset_samples = [
                (
                    self.steps[k]["centers_px"],  # type: ignore[index]
                    self.steps[k]["yaw_deg"],  # type: ignore[index]
                    self.steps[k]["disp"],  # type: ignore[index]
                )
                for k in ("x", "y", "yaw")
            ]
            matrix, metrics = solve_chassis_image_to_motion(
                ref["centers_px"],
                ref["yaw_deg"],
                ref["affine"],
                offset_samples,
            )
            doc = build_ring_station_doc(
                ref["centers_px"],
                ref["yaw_deg"],
                spacing_mm=self.spacing_mm,
                chassis_image_to_motion=matrix,
            )
            ring_path = atomic_write_json(doc, self.ring_station_path)
            align_path = save_station_align_matrix(matrix, self.station_align_path)
            px_per_mm = ref["px_per_mm"]

        reloaded, reload_msg = self._reloader(self.vision_root)
        return {
            "ok": True,
            "matrix": matrix,
            "metrics": metrics,
            "px_per_mm": round(float(px_per_mm), 5),
            "reloaded": reloaded,
            "reload_msg": reload_msg,
            "ring_station_path": str(ring_path),
            "station_align_path": str(align_path),
            "status": self.status(),
        }

    def verify(self) -> dict:
        """Compute live ring error and predicted safe chassis velocity without moving motors."""
        with self._lock:
            ring_doc = _read_json_safe(self.ring_station_path)
            ref = (ring_doc or {}).get("reference") or {}
            centers = ref.get("ring_centers_px")
            affine = ref.get("image_to_station_affine")
            if not (isinstance(centers, list) and len(centers) == 3 and _is_valid_2x2(affine)):
                raise RuntimeError("ring_station.json 尚未标定，请先点击「一键标定三圆环」或完成基准采集")
            ref_yaw = float(ref.get("station_yaw_deg") or 0.0)
            align_cfg = load_align_config(self.station_align_path)

        sample = self._sampler(self.vision_root, samples=1, timeout_s=3.0)
        ex_mm, ey_mm, eyaw_deg = ring_vision_error(
            sample["centers_px"],
            sample["yaw_deg"],
            centers,
            ref_yaw,
            affine,
        )
        pos_err_mm = math.hypot(ex_mm, ey_mm)
        now = time.monotonic()
        ctrl = RingAlignController(align_cfg.rings)
        step_res = ctrl.step(
            {
                "detected": True,
                "stable": True,
                "calibrated": True,
                "error_x_mm": ex_mm,
                "error_y_mm": ey_mm,
                "angle_error_deg": eyaw_deg,
                "position_error_mm": pos_err_mm,
                "stamp_mono": now,
            },
            now,
        )
        return {
            "ok": True,
            "error_x_mm": round(ex_mm, 3),
            "error_y_mm": round(ey_mm, 3),
            "angle_error_deg": round(eyaw_deg, 3),
            "pos_err_mm": round(pos_err_mm, 3),
            "within_1ring_tol": bool(pos_err_mm <= 1.5 and abs(eyaw_deg) <= 0.6),
            "cmd_vx_mps": round(step_res.vx_mps, 4),
            "cmd_vy_mps": round(step_res.vy_mps, 4),
            "cmd_wz_rps": round(step_res.wz_rps, 4),
            "aligned": bool(step_res.aligned),
            "detail": step_res.detail,
            "status": self.status(),
        }

    def reset(self) -> dict:
        """Clear in-progress 4-step calibration samples."""
        with self._lock:
            self.steps = {k: None for k in VALID_STEPS}
            return {"ok": True, "status": self.status()}
