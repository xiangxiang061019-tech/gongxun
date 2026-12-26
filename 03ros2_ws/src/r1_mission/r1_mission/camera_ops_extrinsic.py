"""Planar camera calibration and station localization. No ROS, I/O or motor commands.

Pose is in metres/radians. All complex vectors below are (forward, left) in
mm, or (u, v) in pixels. Ring arrays in the public math API are labelled
1,2,3. At the detector boundary image_order=True binds anonymous centres.
"""
from __future__ import annotations

import cmath
from dataclasses import dataclass
from itertools import combinations
import math
from statistics import median

from .drive_plan import Pose, wrap
from .field_layout import template
from .station_calibration import CalibrationError, FIXED, view_pose
from .station_nudge import displacement

KEY = "camera_ops_extrinsic"
MODE = "camera_ops_mode"
RMS_MM, MAX_MM, ANGLE_DEG = 1.5, 2.5, .35
RUNTIME_RING_MM, STACK_MM = 5., 10.
SPAN_MM = 300.
EPS = 1.e-8


def _value(src, key, default=None):
    return src.get(key, default) if isinstance(src, dict) else getattr(src, key, default)


def _num(v):
    if type(v) not in (int, float) or not math.isfinite(v):
        raise CalibrationError("相机-OPS 标定含无效或非有限数值")
    return float(v)


def _z(xy):
    if not isinstance(xy, (tuple, list)) or len(xy) != 2:
        raise CalibrationError("相机-OPS 需要二维坐标")
    return complex(_num(xy[0]), _num(xy[1]))


def _xy(z):
    return z.real, z.imag


def _unit(radians):
    return cmath.rect(1., radians)


def _phase(z):
    return math.degrees(cmath.phase(z))


def _mean(values):
    return sum(values)/len(values)


def _points(pixels):
    if not isinstance(pixels, (list, tuple)) or len(pixels) != 3:
        raise CalibrationError("必须完整见到三环或三料")
    return tuple(_z(p) for p in pixels)


def _view(raw):
    if not isinstance(raw, dict) or not all(k in raw for k in "zxr"):
        raise CalibrationError("缺少 place_view 快照，请重新标定相机-OPS 外参")
    return {k: _num(raw[k]) for k in "zxr"}


def _mount(col_u):
    # The sign of the image column is measured, not assumed. Report PCB
    # mounting error about the nearest horizontal orientation.
    return _phase(col_u if col_u.real >= 0 else -col_u)


@dataclass(frozen=True)
class Extrinsic:
    u_ops: float
    v_ops: float
    ppm: float
    rot_2x2: tuple
    theta_cam_deg: float
    rms_mm: float
    max_mm: float
    angle_residual_deg: float
    calibrated_view_pose: dict
    ops_offset_body_mm: tuple = (0., 0.)

    def __post_init__(self):
        for key in ("u_ops", "v_ops", "ppm", "theta_cam_deg", "rms_mm", "max_mm", "angle_residual_deg"):
            _num(getattr(self, key))
        _view(self.calibrated_view_pose)
        # OPS-9 is the chassis origin. Do not silently treat an offset
        # measured from a different reference point as this origin.
        if _z(self.ops_offset_body_mm) != 0:
            raise CalibrationError("本车 OPS-9 必须以车体中心为原点")
        if not .05 < self.ppm < 50:
            raise CalibrationError("相机-OPS 地面比例无效")
        if not isinstance(self.rot_2x2, (list, tuple)) or len(self.rot_2x2) != 2:
            raise CalibrationError("相机-OPS 旋转矩阵形状无效")
        a, b = map(_z, self.rot_2x2)
        if max(abs(abs(a)-1), abs(abs(b)-1), abs((a.conjugate()*b).real)) > 1.e-6:
            raise CalibrationError("相机-OPS 旋转矩阵不正交")
        theta = _mount(complex(a.real, b.real))
        if abs(theta) > 25.+EPS or abs(theta-self.theta_cam_deg) > 1.e-5:
            raise CalibrationError("相机安装偏角或方向异常，须在 ±25° 内")
        if not (0 <= self.rms_mm <= RMS_MM+EPS and self.rms_mm <= self.max_mm+EPS
                and self.max_mm <= MAX_MM+EPS and 0 <= self.angle_residual_deg <= ANGLE_DEG+EPS):
            raise CalibrationError(f"相机-OPS 回投影超限 RMS {self.rms_mm:.3f} mm，"
                                   f"最大 {self.max_mm:.3f} mm，角残差 {self.angle_residual_deg:.3f}°")

    @property
    def inverse_px(self):
        (a, b), (c, d) = self.rot_2x2
        return ((a*self.ppm, c*self.ppm), (b*self.ppm, d*self.ppm))

    def body(self, pixel):
        z = (_z(pixel)-complex(self.u_ops, self.v_ops))/self.ppm
        return tuple((_z(row).conjugate()*z).real for row in self.rot_2x2)

    def pixel(self, body_mm):
        p = _z(body_mm)
        u, v = ((_z(row).conjugate()*p).real for row in self.inverse_px)
        return u+self.u_ops, v+self.v_ops

    def document(self, *, hand_eye=None, scan=None):
        (a, b), (c, d) = self.rot_2x2
        data = dict(vars(self), version=1, ring1_side="left" if a < 0 else "right",
                    handedness=1 if a*d-b*c > 0 else -1)
        if hand_eye:
            data["arm_offset_body_mm"] = self.body((hand_eye["u_O"], hand_eye["v_O"]))
        if scan:
            data["camera_offset_body_mm"] = self.body((scan["cx"], scan["cy"]))
        return data

    @classmethod
    def load(cls, data, view):
        if not isinstance(data, dict) or data.get("version", 1) != 1:
            raise CalibrationError("未标定或无法读取相机-OPS 外参")
        if _view(data.get("calibrated_view_pose")) != _view(view):
            raise CalibrationError("place_view 的 Z / X / R 已修改，请重新标定相机-OPS 外参")
        try:
            obj = cls(**{k: data[k] for k in cls.__dataclass_fields__ if k in data})
        except (TypeError, OverflowError) as exc:
            raise CalibrationError("相机-OPS 外参字段不完整或无效，请重标") from exc
        if (data.get("ring1_side", obj.document()["ring1_side"]) != obj.document()["ring1_side"]
                or data.get("handedness", obj.document()["handedness"]) != obj.document()["handedness"]):
            raise CalibrationError("相机-OPS 手性或环序与标定不符")
        return obj


def outer_for_stack(poses):
    """The outer contours are on the floor even when the release is on layer 2."""
    return (_value(poses, MODE, "auto") == "direct"
            and view_pose(poses, "rings") == view_pose(poses, "stacking"))


class OuterRings(tuple):
    """Unprojected, image-ordered ring_station observations at the shared view."""


def active(poses):
    """No extrinsic means legacy. Invalid active data must never quietly fall back."""
    mode = _value(poses, MODE, "auto")
    data = _value(poses, KEY)
    if mode not in ("auto", "direct", "legacy"):
        raise CalibrationError("相机-OPS 模式无效")
    if mode == "legacy" or (mode == "auto" and data is None):
        return None
    return Extrinsic.load(data, view_pose(poses, "rings"))


@dataclass(frozen=True)
class Fix:
    pose: Pose
    pixels: tuple


def _fit(fixes, ppm, h, *, image_order):
    # Q(p) = a*(u + i*h*v). For every pose pair and ring:
    # A*a - B*t = D, B=exp(-i*dpsi)-1. Project both columns
    # off B before solving the constrained least-squares phase |a|=1.
    origin = _mean([p for _, points in fixes for p in points])
    def local(p):
        v = (p-origin)/ppm
        return complex(v.real, h*v.imag)
    rows = []
    for (pa, qa), (pb, qb) in combinations(fixes, 2):
        dx, dy, yaw = displacement(pa, pb)
        r = _unit(-math.radians(yaw))
        for u, v in zip(qa, qb):
            rows.append((r*local(u)-local(v), r-1., r*complex(dx, dy)))
    energy = sum(abs(b)**2 for _, b, _ in rows)
    if energy < 1.e-8:
        raise CalibrationError("旋转观测退化")
    ba = sum(b.conjugate()*a for a, b, _ in rows)/energy
    bd = sum(b.conjugate()*d for _, b, d in rows)/energy
    ad = sum((a-b*ba).conjugate()*(d-b*bd) for a, b, d in rows)
    if abs(ad) < 1.e-6:
        raise CalibrationError("直行位移不足以辨别相机方向")
    phase = ad/abs(ad)
    t = phase*ba-bd
    pixel = origin + ppm*complex((t/phase).real, h*(t/phase).imag)
    rot = ((phase.real, -h*phase.imag), (phase.imag, h*phase.real))
    # Reproject all four stops, not only the end-to-end baseline.
    # In the OPS frame each role must stay fixed. Also check the physical
    # 150-mm grid to catch a consistent error of the middle ring.
    worlds, headings = [], []
    for pose, points in fixes:
        pts = [phase*local(p)-t for p in points]
        if image_order and phase.real > 0:
            pts.reverse()
        forward = pts[0]-pts[2]
        if abs(_phase(forward)) > 25.+EPS or _mean(pts).imag >= 0:
            raise CalibrationError("车头与三环 3→1 方向或右侧观测几何不符，请核对环序")
        world = [1000.*complex(pose.x, pose.y)+_unit(pose.yaw)*p for p in pts]
        worlds.append(world)
        headings.append((world[0]-world[2])/abs(forward))
    axis = _mean(headings)
    if abs(axis) < .5:
        raise CalibrationError("姿态间三环朝向矛盾")
    axis /= abs(axis)
    angle = max(abs(_phase(v/axis)) for v in headings)
    centre = _mean([_mean(w) for w in worlds])
    errors = [abs(p-centre-f*axis) for w in worlds for f, p in zip((150., 0., -150.), w)]
    rms = math.sqrt(_mean([e*e for e in errors]))
    return dict(u_ops=pixel.real, v_ops=pixel.imag, ppm=ppm, rot_2x2=rot,
                theta_cam_deg=_mount(phase), rms_mm=rms, max_mm=max(errors), angle_residual_deg=angle)


def solve_extrinsic(samples, view, *, image_order=False):
    """Four measured static fixes, in order P0, P1, P2, P3. No idealized OPS step."""
    if len(samples) != 4:
        raise CalibrationError("需要 P0 / P1 / P2 / P3 四个实测静态姿态")
    fixes = []
    for sample in samples:
        pose = Pose(*map(_num, sample.pose))
        points = _points(sample.pixels)
        if image_order:
            points = sorted(points, key=lambda z: z.real)
        fixes.append((pose, points))
    spans = [abs(p[0]-p[2]) for _, p in fixes]
    span = median(spans)
    if span <= 0 or (max(spans)-min(spans))/span > .02+EPS:
        raise CalibrationError("四姿态 1↔3 跨距波动超过 2% 或跨度无效")
    angle = max(abs(wrap(a.yaw-b.yaw)) for (a, _), (b, _) in combinations(fixes, 2))
    if math.degrees(angle) < 12.-EPS:
        raise CalibrationError("实测最大转角跨度不足 12°")
    forward, left, _ = displacement(fixes[0][0], fixes[1][0])
    if forward <= 0 or abs(left) > forward*math.tan(math.radians(25.)):
        raise CalibrationError("P0→P1 实测位移方向与车体前进方向不符")
    valid, failures = [], []
    for h in (1, -1):
        try:
            fit = _fit(fixes, span/SPAN_MM, h, image_order=image_order)
            valid.append(Extrinsic(**fit, calibrated_view_pose=_view(view)))
        except CalibrationError as exc:
            failures.append(str(exc))
    if len(valid) != 1:
        raise CalibrationError("无法唯一确定相机-OPS 外参和手性。" + "。".join(dict.fromkeys(failures)))
    return valid[0]


def map_rings(stage):
    """Absolute fiducials in mm from competition_field.json, never the dock."""
    if stage not in FIXED:
        raise CalibrationError("仅限加工区与暂存区三环")
    station = stage.rsplit("_", 1)[0].lower()
    points = _points(template()["stations"][station]["rings"])
    if abs(abs(points[0]-points[2])-SPAN_MM) > EPS or abs(points[1]-(points[0]+points[2])/2) > EPS:
        raise CalibrationError("地图三环间距不是 150 mm")
    return points


def map_pixels(ext, stage, pose):
    """Predict *ground* pixels at the stated pose for preflight or guarded OPS fallback."""
    origin = 1000.*complex(pose.x, pose.y)
    inv = _unit(-pose.yaw)
    return tuple(ext.pixel(_xy(inv*(p-origin))) for p in map_rings(stage))


def principal_point(ext, scan, *, require_scan=True):
    if not isinstance(scan, dict) or not all(k in scan for k in ("cx", "cy")):
        raise CalibrationError("二层码垛需要 hand_eye_scan 已标定的光心，请重新扫描手眼")
    if "view_pose" in scan and _view(scan["view_pose"]) != ext.calibrated_view_pose:
        raise CalibrationError("手眼扫描与 place_view 不匹配，请重新扫描")
    if "ppm" in scan and not .05 < _num(scan["ppm"]) < 50.:
        raise CalibrationError("手眼扫描比例无效，请重新扫描")
    # Full saved scans carry their own calibration quality gates. A caller
    # of the standalone geometry API can also supply only the optical centre.
    if require_scan or any(k in scan for k in ("H_cam_mm", "rot_rms_mm", "ring_centers_px", "s_r", "u_O", "v_O")):
        from .hand_eye import validate_scan
        try:
            validate_scan(scan)
        except (TypeError, KeyError, ValueError, OverflowError) as exc:
            raise CalibrationError(f"二层手眼扫描无效，请重新扫描。{exc}") from exc
    return _z((scan["cx"], scan["cy"]))


def _geometry(points, limit):
    a, b, c = points
    span = abs(a-c)
    if abs(span-SPAN_MM) > 12.+EPS:
        raise CalibrationError(f"1↔3 跨距 {span:.2f} mm 不在 300±12 mm 内")
    if abs(b-(a+c)*.5) > limit+EPS:
        raise CalibrationError("三环不共线或不等距，禁止定位")
    center = _mean(points)
    axis = (a-c)/span
    errors = [abs(p-center-q*axis) for p, q in zip(points, (150., 0., -150.))]
    if max(errors) > limit+EPS:
        raise CalibrationError(f"三点刚体配准残差 {max(errors):.2f} mm 超过 {limit:g} mm")
    return axis, center, max(errors)


def _project(ext, pixels, stacked, scan, image_order):
    obs = _points(pixels)
    if image_order:
        obs = sorted(obs, key=lambda p: p.real, reverse=ext.rot_2x2[0][0] > 0)
    if stacked:
        center = principal_point(ext, scan, require_scan=False)
        ppm_obs = abs(obs[0]-obs[2])/SPAN_MM
        if not .75-EPS <= ppm_obs/ext.ppm <= 1.85+EPS:
            raise CalibrationError("二层实测跨距比例超出地面 0.75～1.85 倍")
        obs = [center+(p-center)*(ext.ppm/ppm_obs) for p in obs]
    return tuple(map(_xy, obs))


def _checked_body(ext, ground, stacked):
    body = [_z(ext.body(_xy(z))) for z in _points(ground)]
    axis, center, _ = _geometry(body, STACK_MM if stacked else RUNTIME_RING_MM)
    if abs(_phase(axis)) > 25.+EPS or center.imag >= 0:
        raise CalibrationError("环序、朝向或三环观测侧异常")
    return body


def ground_pixels(ext, pixels, *, stacked=False, scan=None, image_order=False):
    """Project once about the measured optical centre, then validate the physical grid."""
    result = _project(ext, pixels, stacked, scan, image_order)
    _checked_body(ext, result, stacked)
    return result


@dataclass(frozen=True)
class Registration:
    true_pose: Pose
    ground: tuple
    max_mm: float
    angle_deg: float


def register(ext, stage, pixels, *, stacked=False, scan=None, image_order=False):
    ground = _project(ext, pixels, stacked, scan, image_order)
    return register_ground(ext, stage, ground, stacked=stacked)


def register_ground(ext, stage, ground, *, stacked=False):
    """Validate labelled ground points, including revalidation at the TF boundary."""
    if stacked and stage != "STORAGE_2":
        raise CalibrationError("仅暂存二层允许透视反投影")
    body = _checked_body(ext, ground, stacked)
    world = map_rings(stage)
    # SE(2) least squares. The argument of this complex covariance is the
    # angle of the directed match, with no ambiguity at the +/-pi seam.
    b, m = _mean(body), _mean(world)
    cov = sum((v-b).conjugate()*(w-m) for v, w in zip(body, world))
    if abs(cov) < EPS:
        raise CalibrationError("三环几何退化，无法定位")
    rotation = cov/abs(cov)
    t = m-rotation*b
    residual = max(abs(w-(t+rotation*v)) for v, w in zip(body, world))
    if residual > (STACK_MM if stacked else RUNTIME_RING_MM)+EPS:
        raise CalibrationError("三环地图配准残差超限")
    angle = max(abs(_phase(rotation*(body[i]-body[i+1])/(world[i]-world[i+1]))) for i in (0, 1))
    return Registration(Pose(.001*t.real, .001*t.imag, cmath.phase(rotation)), ground, residual, angle)


def status(poses):
    """Shared diagnostic for the pose editor, station panel and readiness."""
    raw = _value(poses, KEY)
    mode = _value(poses, MODE, "auto")
    result = dict(mode=mode, enabled=False, calibrated=False, error="", stack_error="")
    if raw is None and mode in ("legacy", "auto"):
        return result
    try:
        ext = Extrinsic.load(raw, view_pose(poses, "rings"))
        if mode not in ("auto", "direct", "legacy"):
            raise CalibrationError("相机-OPS 模式无效")
        result.update(ext.document(), enabled=mode != "legacy", calibrated=True)
        eye = _value(poses, "hand_eye")
        ref = _value(poses, "hand_eye_reference") or {}
        view = ext.calibrated_view_pose
        if (isinstance(eye, dict) and all(k in eye for k in ("u_O", "v_O"))
                and eye.get("calib_view_z_mm", view["z"]) == view["z"]
                and (not ref or (isinstance(ref, dict) and isinstance(ref.get("view_pose"), dict)
                                 and all(ref["view_pose"].get(k) == view[k] for k in view)))):
            result["arm_offset_body_mm"] = ext.body((eye["u_O"], eye["v_O"]))
        try:
            c = principal_point(ext, _value(poses, "hand_eye_scan"))
            result["camera_offset_body_mm"] = ext.body(_xy(c))
        except CalibrationError as exc:
            if not outer_for_stack(poses):
                result["stack_error"] = str(exc)
            else:
                result["stack_fallback_error"] = str(exc)
        result["outer_for_stack"] = outer_for_stack(poses)
    except (TypeError, KeyError, ValueError, OverflowError) as exc:
        result.update(enabled=False, error=str(exc))
    return result
