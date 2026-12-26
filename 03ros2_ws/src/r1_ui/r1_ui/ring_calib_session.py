"""One independent, motor-free hand-push session per observation layer."""
from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time

from r1_mission.calibrate_ring_station import (
    DEFAULT_RING_STATION_PATH, atomic_write_json, body_displacement_mm_deg,
    build_ring_station_doc, compute_ring_affine, reload_vision_rings, ring_vision_error,
    sample_rings_from_api, save_station_align_matrix, solve_chassis_image_to_motion,
)
from r1_mission.look_and_move import _median_frame
from r1_mission.station_calibration import (
    StationStore, angle, check_ring_geometry, finite, line_delta, mapping_from, solve_table,
)
from r1_mission.visual_align import (
    DEFAULT_ALIGN_CONFIG_PATH, RingAlignController, StationAlignConfig, check_scale,
    load_align_config,
)

VALID_STEPS = ("ref", "x", "y", "yaw")
MODES = {"rings": "ring_station", "stacking": "ring_stacking", "turntable": "turntable"}


def normalize_vision_root(board_api: str) -> str:
    root = str(board_api or "").strip().rstrip("/")
    if root.endswith("/api/v3"):
        root = root[:-len("/api/v3")]
    return root or "http://127.0.0.1:8091"


def sample_static(layer, read, guard, *, now=time.monotonic, sleep=time.sleep):
    """Five distinct exposures after the mode reset and a quiet window."""
    start = last_rx = now()
    after = start + .120
    stamp = 0
    group = []
    refilling = False
    table = layer == "turntable"
    while now() - start < 7.:
        guard()
        obs = read() or {}
        t = now()
        if t - last_rx >= 1.2:
            raise RuntimeError(f"{layer} 连续 1.2 s 无新相机帧，请核对视觉模式")
        if (obs.get("layer") != layer or obs.get("stamp_ns", 0) <= stamp
                or not start < obs.get("captured", 0.) <= t or t-obs["captured"] >= .6):
            sleep(.008)
            continue
        stamp, last_rx = obs["stamp_ns"], t
        if (obs["captured"] <= after or not obs.get("detected") or not obs.get("stable")
                or obs.get("partial") or len(obs["centres"]) != (1 if table else 3)):
            group.clear()
            refilling = False
            continue
        if table:
            points = (tuple(map(finite, obs["centres"][0])),)
            radius = finite(obs["radius_px"])
            if radius <= 0.:
                raise ValueError("缺少转盘半径")
        else:
            points = check_ring_geometry(obs["centres"])
            radius = 0.
        group.append((points, radius, stamp))
        if len(group) == 5:
            frame = _median_frame(group, False, layer)
            if frame is None:
                if refilling:
                    group.clear()
                refilling = bool(group)
                continue
            if table and any(abs(r/frame.radius-1.) > .12 for _, r, _ in group):
                raise ValueError("静态帧转盘半径变化超过 12%")
            jitter = max(math.dist(p, q) for pts, _, _ in group
                         for p, q in zip(pts, frame.points))
            guard()
            return dict(centers_px=frame.points, radius_px=frame.radius, jitter_px=jitter,
                        yaw_deg=0. if table else angle(frame.points), stamps_ns=frame.stamps)
    raise RuntimeError(f"{layer} 未取得 5 帧稳定目标，请停稳后重采")


def _valid(matrix, n):
    try:
        return len(matrix) == n and all(len(row) == n and all(
            math.isfinite(finite(x)) for x in row) for row in matrix)
    except (TypeError, ValueError, OverflowError):
        return False


class RingCalibSession:
    def __init__(self, vision_root, *, layer="rings", pose_provider=None, view_provider=None,
                 ring_station_path=DEFAULT_RING_STATION_PATH,
                 station_align_path=DEFAULT_ALIGN_CONFIG_PATH,
                 sampler=sample_rings_from_api, reloader=reload_vision_rings):
        if layer not in MODES:
            raise ValueError("未知手推标定图层")
        if layer != "rings" and (view_provider is None or sampler is sample_rings_from_api):
            raise ValueError("需要该图层的观测位和采样器")
        self.layer, self.table = layer, layer == "turntable"
        self.keys = VALID_STEPS[:3] if self.table else VALID_STEPS
        self.store = StationStore(station_align_path, ring_station_path)
        self.ring_station_path = self.store.paths["stacking" if layer == "stacking" else "rings"]
        self.station_align_path = self.store.paths["turntable"]
        self.path = self.store.paths[layer]
        self.vision_root = normalize_vision_root(vision_root)
        self._view, self._pose_provider = view_provider, pose_provider
        self._sampler, self._reloader = sampler, reloader
        self._lock = threading.RLock()
        self.spacing_mm = 150.
        self.steps = dict.fromkeys(self.keys)

    def _pose(self):
        pose = self._pose_provider() if self._pose_provider else None
        if pose is not None and not all(map(math.isfinite, pose)):
            raise ValueError("OPS 数据无效")
        return pose

    def _read(self):
        return self.store.read(self.layer, missing_ok=True)

    def status(self):
        with self._lock:
            try:
                doc = self._read()
            except ValueError:
                doc = {}
            ref = doc.get("turntable" if self.table else "reference") or {}
            key = "image_to_body_mm" if self.table else "chassis_image_to_motion"
            matrix = (ref if self.table else doc.get("correction_calibration") or {}).get(key)
            valid = _valid(matrix, 2 if self.table else 3)
            pose = self._pose()
            odom = None if pose is None else dict(x_mm=round(pose.x*1000, 2),
                y_mm=round(pose.y*1000, 2), yaw_deg=round(math.degrees(pose.yaw), 3))
            summary = {}
            for key, step in self.steps.items():
                fields = ("source", "disp_mm_deg", "vision_err", "jitter_px", "radius_px")
                summary[key] = dict(captured=step is not None,
                                    **{f: (step or {}).get(f) for f in fields})
            centers = ref.get("ring_centers_px")
            ring = dict(path=str(self.ring_station_path), exists=self.ring_station_path.is_file(),
                        calibrated=bool(centers and _valid(ref.get("image_to_station_affine"), 2)),
                        px_per_mm=ref.get("px_per_mm"), station_yaw_deg=ref.get("station_yaw_deg"),
                        ring_centers_px=centers, spacing_mm=(doc.get("geometry") or {}).get("center_spacing_mm"),
                        saved_at_utc=doc.get("saved_at_utc"))
            align = dict(path=str(self.station_align_path), exists=self.station_align_path.is_file(),
                         calibrated=valid, chassis_image_to_motion=matrix if valid and not self.table else None)
            return dict(layer=self.layer, vision_root=self.vision_root, ring_station=ring,
                        station_align=align, saved_path=str(self.path), calibrated=valid,
                        radius_px=ref.get("reference_radius_px"), odom_ready=pose is not None,
                        odom_pose=odom, session=dict(steps=summary, spacing_mm=self.spacing_mm,
                            ref_odom=(self.steps["ref"] or {}).get("pose") is not None,
                            ready_to_solve=all(self.steps.values())))

    def _sample(self, samples):
        view = self._view() if self._view else None
        first = self._pose()
        data = self._sampler(self.vision_root, samples=max(1, int(samples)))
        pose = self._pose()
        if self._view and view != self._view():
            raise RuntimeError("采集期间观测位已变化")
        if first is not None and pose is not None:
            x, y, yaw = body_displacement_mm_deg(first, pose)
            if math.hypot(x, y) > 3. or abs(yaw) > .5:
                raise RuntimeError("采样期间底盘移动，请停稳重采")
        pts = tuple(tuple(map(finite, point)) for point in data["centers_px"])
        if self.table:
            radius = finite(data["radius_px"])
            if radius <= 0. or len(pts) != 1 or len(pts[0]) != 2:
                raise ValueError("需要唯一转盘圆心和有效半径")
            yaw = 0.
        else:
            pts = check_ring_geometry(pts)
            radius = 0.
            yaw = angle(pts) if self._view else finite(data["yaw_deg"])
        return dict(centers_px=pts, radius_px=radius, yaw_deg=yaw,
                    calibrated_view_pose=view, pose=pose, jitter_px=finite(data.get("jitter_px", 0.)))

    def capture_step(self, step, *, spacing_mm=None, samples=5, manual_disp=None, fallback_disp=None):
        key = str(step or "").strip().lower()
        if key not in self.keys:
            raise ValueError(f"{self.layer} 无效的标定步骤 {key}")
        with self._lock:
            ref = self.steps["ref"]
            if key != "ref" and not ref:
                raise RuntimeError("请先采集基准点 Ref")
            sample = self._sample(samples)
            if key == "ref":
                spacing = self.spacing_mm if spacing_mm is None else finite(spacing_mm)
                if spacing <= 0.:
                    raise ValueError("环间距必须为正数")
                if not self.table:
                    sample["affine"], sample["px_per_mm"] = compute_ring_affine(
                        sample["centers_px"], spacing_mm=spacing)
                sample["original"] = self._read()
                self.spacing_mm = spacing
                self.steps = dict.fromkeys(self.keys)
                source = "odom" if sample["pose"] is not None else "vision_only"
                disp, error = (0., 0., 0.), (0., 0., 0.)
            else:
                if sample["calibrated_view_pose"] != ref["calibrated_view_pose"]:
                    raise RuntimeError("观测位已修改，必须重新采集基准")
                if manual_disp is None and ref["pose"] is not None and sample["pose"] is not None:
                    disp = body_displacement_mm_deg(ref["pose"], sample["pose"])
                    if math.hypot(*disp[:2]) < 3. and abs(disp[2]) < 1.:
                        raise RuntimeError("OPS /odom 检测位移过小，请按方向手推后再采集")
                    source = "odom"
                else:
                    values = manual_disp if manual_disp is not None else fallback_disp
                    if values is None:
                        raise RuntimeError("基准或本步无 /odom，请填写相对基准的手推位移")
                    if not isinstance(values, (list, tuple)) or len(values) != 3:
                        raise ValueError("手推位移需要 X、Y、Yaw 三个数值")
                    disp = tuple(map(finite, values))
                    if math.hypot(*disp[:2]) < 1. and abs(disp[2]) < .5:
                        raise ValueError("手动手推位移过小")
                    source = "manual"
                if self.table:
                    if abs(sample["radius_px"]/ref["radius_px"]-1.) > .12:
                        raise ValueError("与转盘基准半径相差超过 12%")
                    error = tuple(x-y for x, y in zip(sample["centers_px"][0], ref["centers_px"][0]))
                else:
                    check_ring_geometry(sample["centers_px"], ref["centers_px"])
                    error = ring_vision_error(sample["centers_px"], sample["yaw_deg"],
                        ref["centers_px"], ref["yaw_deg"], ref["affine"])
            sample.update(source=source, disp=disp, disp_mm_deg=list(disp),
                          vision_err=list(error[:2] if self.table else error))
            self.steps[key] = sample
            return dict(ok=True, step=key, status=self.status(), **{k: sample.get(k) for k in (
                "source", "disp_mm_deg", "vision_err", "jitter_px", "radius_px", "px_per_mm", "yaw_deg")})

    def _document(self, ref, original, matrix, spacing):
        view = ref["calibrated_view_pose"]
        doc = dict(original)
        if self.table:
            x, y = ref["centers_px"][0]
            doc["turntable"] = dict(original.get("turntable", {}), ref_x_px=x, ref_y_px=y,
                reference_radius_px=ref["radius_px"], image_to_body_mm=matrix,
                calibrated_view_pose=view)
        else:
            new = build_ring_station_doc(ref["centers_px"], ref["yaw_deg"],
                spacing_mm=spacing, chassis_image_to_motion=matrix)
            for k, value in new.items():
                if isinstance(value, dict):
                    value = {**value, **original.get(k, {})}
                doc[k] = value
            for k in ("geometry", "reference", "correction_calibration"):
                doc[k].update(new[k])
            limits = doc["acceptance"]
            for k, cap in (("maximum_position_error_mm", 1.), ("maximum_angle_error_deg", .4)):
                limits[k] = min(cap, finite(limits[k]))
            doc["layer"] = self.layer
        if self._view:
            doc["calibrated_view_pose"] = view
            mapping_from(doc, self.layer, view, reference_only=matrix is None)
        return doc

    def _commit(self, doc, ref, original):
        json.dumps(doc, allow_nan=False)
        if self._view and self._view() != ref["calibrated_view_pose"]:
            raise RuntimeError("观测位已修改，必须重新采集基准")
        if original != self._read():
            raise RuntimeError("采样期间标定文件被修改，未覆盖，请重新采基准")
        atomic_write_json(doc, self.path)
        if self._view:
            self.store.load(self.layer, ref["calibrated_view_pose"],
                            reference_only=not doc["micro_calibration"]["complete"])
        elif self.layer == "rings" and doc["micro_calibration"]["complete"]:
            # Compatibility for the original standalone, unbound helper only.
            save_station_align_matrix(doc["correction_calibration"]["chassis_image_to_motion"],
                                      self.station_align_path)
        try:
            reloaded, msg = self._reloader(self.vision_root)
        except Exception as exc:
            reloaded, msg = False, str(exc)
        if ref is self.steps["ref"]:
            ref["original"] = self._read()
        else:
            self.steps = dict.fromkeys(self.keys)
        return dict(ok=True, saved_path=str(self.path), reloaded=reloaded, reload_msg=msg,
                    status=self.status())

    def solve_and_save(self):
        with self._lock:
            if not all(self.steps.values()):
                raise RuntimeError(f"尚未完成全部 {len(self.keys)} 步采集")
            ref = self.steps["ref"]
            offsets = [self.steps[k] for k in self.keys[1:]]
            if self.table:
                matrix = solve_table(ref["centers_px"][0], [
                    (s["centers_px"][0], s["disp"]) for s in offsets])
                check_scale(matrix)
                metrics = dict(sample_count=2)
            else:
                yaw = ref["yaw_deg"]
                matrix, metrics = solve_chassis_image_to_motion(
                    ref["centers_px"], yaw, ref["affine"], [
                        (s["centers_px"], yaw+line_delta(s["yaw_deg"], yaw), s["disp"])
                        for s in offsets])
            original = ref["original"]
            doc = self._document(ref, original, matrix, self.spacing_mm)
            doc["micro_calibration"] = dict(complete=True, method="hand_push", metrics=metrics,
                measured=[list(s["disp"]) for s in offsets], sources=[s["source"] for s in offsets])
            return dict(self._commit(doc, ref, original), matrix=matrix, metrics=metrics,
                        px_per_mm=ref.get("px_per_mm"), ring_station_path=str(self.ring_station_path),
                        station_align_path=str(self.station_align_path))

    def quick_calibrate(self, *, spacing_mm=150., samples=5):
        with self._lock:
            spacing = finite(spacing_mm)
            if spacing <= 0:
                raise ValueError("环间距必须为正数")
            ref, original = self._sample(samples), self._read()
            matrix = None
            if self.table:
                if original.get("turntable", {}).get("calibrated_view_pose") == ref["calibrated_view_pose"]:
                    matrix = original["turntable"].get("image_to_body_mm")
            elif original.get("calibrated_view_pose") == ref["calibrated_view_pose"]:
                matrix = original.get("correction_calibration", {}).get("chassis_image_to_motion")
                if not self._view and matrix is None:
                    cfg = self.store.read("turntable", missing_ok=True)
                    matrix = cfg.get("rings", {}).get("chassis_image_to_motion")
            doc = self._document(ref, original, matrix, spacing)
            doc["micro_calibration"] = (dict(original.get("micro_calibration", {}), complete=True)
                                         if matrix is not None else dict(complete=False))
            self.spacing_mm = spacing
            return dict(self._commit(doc, ref, original), centers_px=ref["centers_px"],
                        px_per_mm=doc.get("reference", {}).get("px_per_mm"), yaw_deg=ref["yaw_deg"],
                        jitter_px=ref["jitter_px"], preserved_matrix=matrix is not None)

    def verify(self):
        with self._lock:
            doc = self._read()
            ref = doc.get("reference") or {}
            if self.table:
                bound = self.store.load(self.layer, self._view())
                sample = self._sample(5)
                x, y, _ = bound.correction(sample["centers_px"])
                return dict(ok=True, error_x_mm=x, error_y_mm=y, angle_error_deg=0.,
                            pos_err_mm=math.hypot(x, y), radius_px=sample["radius_px"], status=self.status())
            if not ref.get("ring_centers_px"):
                raise RuntimeError("尚未标定，请先完成采集")
            if self._view:
                bound = mapping_from(doc, self.layer, self._view())
                cfg = StationAlignConfig()
                cfg.rings.chassis_image_to_motion = bound.matrix
            else:
                cfg = load_align_config(self.station_align_path)
            sample = self._sample(1)
            x, y, yaw = ring_vision_error(sample["centers_px"], sample["yaw_deg"],
                ref["ring_centers_px"], ref["station_yaw_deg"], ref["image_to_station_affine"])
            err = math.hypot(x, y)
            now = time.monotonic()
            step = RingAlignController(cfg.rings).step(dict(detected=True, stable=True,
                calibrated=True, error_x_mm=x, error_y_mm=y, angle_error_deg=yaw,
                position_error_mm=err, stamp_mono=now), now)
            return dict(ok=True, error_x_mm=round(x, 3), error_y_mm=round(y, 3),
                        angle_error_deg=round(yaw, 3), pos_err_mm=round(err, 3),
                        within_1ring_tol=err <= 1.5 and abs(yaw) <= .6, cmd_vx_mps=step.vx_mps,
                        cmd_vy_mps=step.vy_mps, cmd_wz_rps=step.wz_rps, aligned=step.aligned,
                        detail=step.detail, status=self.status())

    def reset(self):
        with self._lock:
            self.steps = dict.fromkeys(self.keys)
            return dict(ok=True, status=self.status())
