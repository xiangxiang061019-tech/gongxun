"""Camera-mount specific calibration, independent of ROS and of the gripper recipes.

A table maps pixels directly to a *correction* in base_link. For rings the
stored affine first maps pixels to station mm. Only the product with the
translation block of the 3x3 correction has units of mm per pixel.
"""

from dataclasses import dataclass
from pathlib import Path
import json
import math

from .calibrate_ring_station import (
    DEFAULT_RING_STATION_PATH, atomic_write_json, build_ring_station_doc,
    solve_chassis_image_to_motion,
)
from .visual_align import DEFAULT_ALIGN_CONFIG_PATH, check_matrix, check_scale

FIXED = ("ROUGH_1", "STORAGE_1", "ROUGH_2", "STORAGE_2")
RAW = ("RAW_PICK_1", "RAW_PICK_2")
STATIONS = ("QR_SCAN",) + RAW + FIXED
LAYERS = ("rings", "stacking", "turntable")
RECALIBRATE = "观测位已修改，请一键重跑自动微动标定"


class CalibrationError(ValueError):
    """A profile may still be sampled but must never be used to move."""


def profile(stage):
    if stage in RAW:
        return "turntable"
    if stage in FIXED:
        return "stacking" if stage == "STORAGE_2" else "rings"
    if stage == "QR_SCAN":
        return "qr"
    raise CalibrationError(f"未知工位 {stage}")


def finite(value):
    if isinstance(value, bool):
        raise CalibrationError("标定含无效数值")
    result = float(value)
    if not math.isfinite(result):
        raise CalibrationError("标定含非有限数值")
    return result


def view_pose(poses, layer):
    key = {"turntable": "turntable_view", "rings": "place_view",
           "stacking": "place_view", "qr": "qr_view", "travel": "travel"}[layer]
    p = poses[key] if isinstance(poses, dict) else getattr(poses, key)
    pose = p if isinstance(p, dict) else vars(p)
    result = {k: finite(pose[k]) for k in "zxr"}
    if layer == "stacking" and pose.get("stack_z") is not None:
        result["z"] = finite(pose["stack_z"])
    return result


def check_view(saved, current):
    if not isinstance(saved, dict) or not all(k in saved for k in "zxr"):
        raise CalibrationError("缺少观测位快照，请先设为工位基准并自动微动标定")
    dz, dx, dr = [finite(current[k]) - finite(saved[k]) for k in "zxr"]
    dr = (dr + 180.) % 360. - 180.
    if abs(dz) > 3. or abs(dx) > 5. or abs(dr) > 15.:
        raise CalibrationError(f"{RECALIBRATE} (ΔZ {dz:+.2f} mm, ΔX {dx:+.2f} mm, ΔR {dr:+.2f}°)")
    if abs(dr) > .005:
        # The optical centre need not lie on the R shaft. A pure 2D rotation
        # cannot compensate a change of origin without camera extrinsics.
        raise CalibrationError(f"相机随 R 转动 {dr:+.2f}°，光心偏置未知。{RECALIBRATE}")


def check_bound_view(saved, current):
    check_view(saved, current)
    # The historical coarse check allows ±3 mm, including accidental edits.
    # A saved camera profile is bound to the exact height used for calibration.
    if abs(finite(current["z"])-finite(saved["z"])) > 1e-6:
        raise CalibrationError("观测 Z 已变更，请重标对应工位基准和底盘映射")


def ordered(points):
    """Order along the dominant baseline, including vertical/mirrored cameras."""
    pts = [(finite(x), finite(y)) for x, y in points]
    if len(pts) != 3:
        raise CalibrationError("必须同时检出 1 / 2 / 3 号靶")
    spans = [max(c) - min(c) for c in zip(*pts)]
    axis = int(spans[1] > spans[0])
    return tuple(sorted(pts, key=lambda p: p[axis]))


def angle(points):
    a, _, b = ordered(points)
    return math.degrees(math.atan2(b[1]-a[1], b[0]-a[0]))


def line_delta(deg, ref):
    return (deg - ref + 90.) % 180. - 90.


def dot(rows, vec):
    return tuple(sum(a*b for a, b in zip(row, vec)) for row in rows)


def pixel_motion(affine, motion):
    return [[sum(motion[i][k]*affine[k][j] for k in range(2))
             for j in range(2)] for i in range(2)]


def check_ring_geometry(points, reference=None):
    a, m, b = ordered(points)
    l, r = math.dist(m, a), math.dist(m, b)
    if (not .10-1e-8 <= 300./max(1., math.dist(a, b)) <= .80+1e-8
            or not .80 <= l/max(1., r) <= 1.25
            or abs(line_delta(angle((a, m, b)), math.degrees(math.atan2(
                m[1]-a[1], m[0]-a[0])))) > 4.):
        raise CalibrationError("三环间距、共线性或尺度不符，拒绝对准")
    if reference is not None:
        p, _, q = ordered(reference)
        if not .87 <= math.dist(a, b)/math.dist(p, q) <= 1.13:
            raise CalibrationError("当前三环跨度与基准不符，请检查镜头、分辨率和观测位")
    return a, m, b


def solve_table(origin, samples):
    """Two measured OPS displacements. Columns are pixel *changes*, not commands."""
    if len(samples) != 2:
        raise CalibrationError("转盘需要两个独立微动")
    (p, dp), (q, dq) = samples
    a, c = (finite(k)-finite(k0) for k, k0 in zip(p, origin))
    b, d = (finite(k)-finite(k0) for k, k0 in zip(q, origin))
    det = a*d-b*c
    if abs(det) <= max(1e-7, .15*math.hypot(a, c)*math.hypot(b, d)):
        raise CalibrationError("转盘微动方向不独立，无法求逆")
    rows = [[(-finite(dp[i])*d+finite(dq[i])*c)/det,
             (finite(dp[i])*b-finite(dq[i])*a)/det] for i in (0, 1)]
    check_scale(rows)
    return rows


@dataclass(frozen=True)
class Mapping:
    layer: str
    ref: tuple
    matrix: tuple
    tolerance: float
    centres: tuple = ()
    affine: tuple = ()
    yaw: float = 0.
    radius: float = 0.

    def correction(self, pts):
        if self.layer == "turntable":
            x, y = pts[0]
            return (*dot(self.matrix, (x-self.ref[0], y-self.ref[1])), 0.)
        _, (x, y), _ = check_ring_geometry(pts, self.centres)
        ex, ey = dot(self.affine, (x-self.ref[0], y-self.ref[1]))
        return dot(self.matrix, (ex, ey, line_delta(angle(pts), self.yaw)))


def mapping_from(doc, layer, view, *, reference_only=False):
    try:
        if doc.get("layer", layer) != layer and layer != "turntable":
            raise CalibrationError("标定层与观测位不一致")
        if layer == "turntable":
            t = doc["turntable"]
            ref = (finite(t["ref_x_px"]), finite(t["ref_y_px"]))
            check_bound_view(t.get("calibrated_view_pose", doc.get("calibrated_view_pose")), view)
            rows = () if reference_only else check_scale(t["image_to_body_mm"])
            radius = finite(t.get("reference_radius_px", 0.0))
            tol = min(4., max(.3, finite(t.get("pos_tol_mm", 4.))))
            return Mapping(layer, ref, rows, tol, radius=radius)
        if layer not in ("rings", "stacking"):
            raise CalibrationError("未知标定类型")
        check_bound_view(doc.get("calibrated_view_pose"), view)
        ref = doc["reference"]
        pts = check_ring_geometry(ref["ring_centers_px"])
        affine = check_scale(ref["image_to_station_affine"])
        # A stored affine with the wrong camera scale cannot be trusted,
        # even when its matrix happens to be nonsingular.
        span = dot(affine, (pts[2][0]-pts[0][0], pts[2][1]-pts[0][1]))
        if abs(math.hypot(*span)-300.) > 15.:
            raise CalibrationError("三环仿射变换与 300 mm 实际跨度不符")
        matrix = ()
        if not reference_only:
            matrix = check_matrix(doc["correction_calibration"]["chassis_image_to_motion"], 3)
            check_scale(pixel_motion(affine, matrix))
            if not .5 <= abs(matrix[2][2]) <= 1.5:
                raise CalibrationError("偏航标定异常")
        tol = min(1.2, max(.2, finite(doc.get("acceptance", {}).get("maximum_position_error_mm", 1.0))))
        return Mapping(layer, pts[1], matrix, tol, pts, affine, angle(pts))
    except CalibrationError:
        raise
    except (KeyError, AttributeError, TypeError, IndexError, ValueError, OverflowError) as exc:
        raise CalibrationError(f"{layer} 标定缺失或无效，请重新设基准并自动微动标定 ({exc})") from exc


class StationStore:
    """One atomic commit per profile. Each alignment reads its own file anew."""

    def __init__(self, align_path=DEFAULT_ALIGN_CONFIG_PATH, ring_path=DEFAULT_RING_STATION_PATH):
        ring = Path(ring_path).expanduser()
        self.paths = {"turntable": Path(align_path).expanduser(), "rings": ring,
                      "stacking": ring.with_name(ring.stem + "_stack.json")}

    def read(self, layer, *, missing_ok=False):
        path = self.paths[layer]
        if not path.exists() and missing_ok:
            return {}
        try:
            doc = json.loads(path.read_text(encoding="utf8"))
            if not isinstance(doc, dict):
                raise ValueError("根节点必须为对象")
            return doc
        except (ValueError, OSError) as exc:
            raise CalibrationError(f"{path.name} 不可读，请先设工位基准并自动微动标定 ({exc})") from exc

    def offset(self, stage):
        offsets = self.read("turntable", missing_ok=True).get("station_offsets_mm", {})
        if not isinstance(offsets, dict) or not isinstance(offsets.get(stage, {}), dict):
            raise CalibrationError(f"{stage} 预停偏置必须按工位和轴填写")
        cfg = offsets.get(stage, {})
        x, y = (finite(cfg.get(k, 0.)) for k in ("forward_mm", "left_mm"))
        if math.hypot(x, y) > 20. or (stage in RAW + ("QR_SCAN",) and y):
            raise CalibrationError("预停偏置超出 20 mm，随机站只允许沿车道偏置")
        return x, y

    def load(self, layer, view, *, reference_only=False):
        return mapping_from(self.read(layer), layer, view, reference_only=reference_only)

    def reference(self, layer, view, pts, *, radius=0.):
        """Replacing a reference always invalidates the previous motion solve."""
        doc = self.read(layer, missing_ok=True)
        if layer == "turntable":
            t = doc.setdefault("turntable", {})
            x, y = pts[0]
            t.update(ref_x_px=finite(x), ref_y_px=finite(y), reference_radius_px=finite(radius),
                     image_to_body_mm=None, calibrated_view_pose=dict(view), pos_tol_mm=4.)
            for key in ("arm_scan_shift_x_mm", "arm_scan_timeout_s", "arm_scan_max_chassis_move_mm"):
                t.pop(key, None)
        else:
            triples = check_ring_geometry(pts)
            new = build_ring_station_doc(triples, angle(triples), spacing_mm=150.)
            for key, value in new.items():
                if isinstance(value, dict):
                    doc[key] = {**value, **doc.get(key, {})}
                else:
                    doc[key] = value
            doc.update(layer=layer)
            doc["reference"].update(new["reference"])
            doc["correction_calibration"] = {"chassis_image_to_motion": None}
            doc["acceptance"].update(maximum_position_error_mm=1.0, maximum_angle_error_deg=.4)
        doc["calibrated_view_pose"] = dict(view)
        doc["micro_calibration"] = {"complete": False}
        result = mapping_from(doc, layer, view, reference_only=True)
        json.dumps(doc, allow_nan=False)
        atomic_write_json(doc, self.paths[layer])
        return result

    def solve(self, layer, view, samples, original, *, origin=None):
        """samples contain (centres, measured body displacement in mm/mm/deg)."""
        doc = self.read(layer)
        if doc != original:
            raise CalibrationError("微动期间基准被修改，未覆盖新文件")
        ref = mapping_from(doc, layer, view, reference_only=True)
        # Calibrate differentials with this run's measured zero, not a
        # slightly different pose at which the reference was first taught.
        if layer == "turntable":
            start = ref.ref if origin is None else origin[0]
            rows = solve_table(start, [(pts[0], move) for pts, move in samples])
            doc["turntable"]["image_to_body_mm"] = rows
            metrics = {"sample_count": len(samples)}
        else:
            start = ref.centres if origin is None else check_ring_geometry(origin, ref.centres)
            yaw = angle(start)
            offsets = [(check_ring_geometry(p, ref.centres),
                        yaw + line_delta(angle(p), yaw), move) for p, move in samples]
            rows, metrics = solve_chassis_image_to_motion(start, yaw, ref.affine, offsets)
            doc["correction_calibration"]["chassis_image_to_motion"] = rows
        doc["micro_calibration"] = dict(complete=True, metrics=metrics,
                                        measured=[list(obs[1]) for obs in samples])
        result = mapping_from(doc, layer, view)
        json.dumps(doc, allow_nan=False)
        atomic_write_json(doc, self.paths[layer])
        return result
