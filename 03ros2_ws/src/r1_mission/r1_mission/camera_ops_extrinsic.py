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

from r1_vision.optics_undistort import Optics, current, planar_pose
from .geometry import Pose, wrap
from .field_layout import template
from .station_calibration import CalibrationError, FIXED, view_pose
from .geometry import displacement

KEY = "camera_ops_extrinsic"
MODE = "camera_ops_mode"
RMS_MM, MAX_MM, ANGLE_DEG = 1.5, 2.5, 0.35
RUNTIME_RING_MM, STACK_MM = 5.0, 16.0
SPAN_MM = 300.0
EPS = 1.0e-8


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
    return cmath.rect(1.0, radians)


def _phase(z):
    return math.degrees(cmath.phase(z))


def _mean(values):
    return sum(values) / len(values)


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
    ops_offset_body_mm: tuple = (0.0, 0.0)
    optics: dict | None = None
    pose_6d: dict | None = None

    @property
    def lens(self):
        return Optics.load(self.optics)

    def __post_init__(self):
        try:
            Optics.load(self.optics)
        except (ValueError, TypeError) as exc:
            raise CalibrationError("相机-OPS 内参无效") from exc
        for key in (
            "u_ops",
            "v_ops",
            "ppm",
            "theta_cam_deg",
            "rms_mm",
            "max_mm",
            "angle_residual_deg",
        ):
            _num(getattr(self, key))
        _view(self.calibrated_view_pose)
        # OPS-9 is the chassis origin. Do not silently treat an offset
        # measured from a different reference point as this origin.
        if _z(self.ops_offset_body_mm) != 0:
            raise CalibrationError("本车 OPS-9 必须以车体中心为原点")
        if not 0.05 < self.ppm < 50:
            raise CalibrationError("相机-OPS 地面比例无效")
        if not isinstance(self.rot_2x2, (list, tuple)) or len(self.rot_2x2) != 2:
            raise CalibrationError("相机-OPS 旋转矩阵形状无效")
        a, b = map(_z, self.rot_2x2)
        if max(abs(abs(a) - 1), abs(abs(b) - 1), abs((a.conjugate() * b).real)) > 1.0e-6:
            raise CalibrationError("相机-OPS 旋转矩阵不正交")
        theta = _mount(complex(a.real, b.real))
        if abs(theta) > 25.0 + EPS or abs(theta - self.theta_cam_deg) > 1.0e-5:
            raise CalibrationError("相机安装偏角或方向异常，须在 ±25° 内")
        if not (
            0 <= self.rms_mm <= RMS_MM + EPS
            and self.rms_mm <= self.max_mm + EPS
            and self.max_mm <= MAX_MM + EPS
            and 0 <= self.angle_residual_deg <= ANGLE_DEG + EPS
        ):
            raise CalibrationError(
                f"相机-OPS 回投影超限 RMS {self.rms_mm:.3f} mm，"
                f"最大 {self.max_mm:.3f} mm，角残差 {self.angle_residual_deg:.3f}°"
            )

    @property
    def inverse_px(self):
        (a, b), (c, d) = self.rot_2x2
        return ((a * self.ppm, c * self.ppm), (b * self.ppm, d * self.ppm))

    def body(self, pixel):
        z = (self.lens.point(_z(pixel)) - complex(self.u_ops, self.v_ops)) / self.ppm
        return tuple((_z(row).conjugate() * z).real for row in self.rot_2x2)

    def pixel(self, body_mm):
        p = _z(body_mm)
        u, v = ((_z(row).conjugate() * p).real for row in self.inverse_px)
        return _xy(self.lens.raw(complex(u + self.u_ops, v + self.v_ops)))

    def document(self, *, hand_eye=None, scan=None):
        (a, b), (c, d) = self.rot_2x2
        data = dict(
            vars(self),
            version=1,
            ring1_side="left" if a < 0 else "right",
            handedness=1 if a * d - b * c > 0 else -1,
        )
        if self.optics is None:
            data.pop("optics")
        if self.pose_6d is None:
            data.pop("pose_6d")
        if hand_eye:
            data["arm_offset_body_mm"] = self.body(
                _xy(self.lens.raw(complex(hand_eye["u_O"], hand_eye["v_O"])))
            )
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
        if (
            data.get("ring1_side", obj.document()["ring1_side"]) != obj.document()["ring1_side"]
            or data.get("handedness", obj.document()["handedness"]) != obj.document()["handedness"]
        ):
            raise CalibrationError("相机-OPS 手性或环序与标定不符")
        return obj


def stack_view_delta(poses):
    """Z shift of the wrist from the calibrated ground image, in millimetres."""
    return view_pose(poses, "stacking")["z"] - view_pose(poses, "rings")["z"]


def outer_for_stack(poses):
    """A measured feature plane takes precedence over a printed ground target."""
    scan = _value(poses, "hand_eye_scan") or {}
    return (
        isinstance(scan, dict)
        and scan.get("h_eff_mm") is None
        and _value(poses, MODE, "auto") == "direct"
        and view_pose(poses, "rings") == view_pose(poses, "stacking")
    )


class OuterRings(tuple):
    """Unprojected, image-ordered ring_station observations at the shared view."""


def active(poses):
    """Activate only a binding measured at this view."""
    data = _value(poses, KEY)
    if not data:
        raise CalibrationError("请先完成相机与 OPS 外参标定")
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
        v = (p - origin) / ppm
        return complex(v.real, h * v.imag)

    rows = []
    for (pa, qa), (pb, qb) in combinations(fixes, 2):
        dx, dy, yaw = displacement(pa, pb)
        r = _unit(-math.radians(yaw))
        for u, v in zip(qa, qb):
            rows.append((r * local(u) - local(v), r - 1.0, r * complex(dx, dy)))
    energy = sum(abs(b) ** 2 for _, b, _ in rows)
    if energy < 1.0e-8:
        raise CalibrationError("旋转观测退化")
    ba = sum(b.conjugate() * a for a, b, _ in rows) / energy
    bd = sum(b.conjugate() * d for _, b, d in rows) / energy
    ad = sum((a - b * ba).conjugate() * (d - b * bd) for a, b, d in rows)
    if abs(ad) < 1.0e-6:
        raise CalibrationError("直行位移不足以辨别相机方向")
    phase = ad / abs(ad)
    t = phase * ba - bd
    pixel = origin + ppm * complex((t / phase).real, h * (t / phase).imag)
    rot = ((phase.real, -h * phase.imag), (phase.imag, h * phase.real))
    # Reproject all four stops, not only the end-to-end baseline.
    # In the OPS frame each role must stay fixed. Also check the physical
    # 150-mm grid to catch a consistent error of the middle ring.
    worlds, headings = [], []
    for pose, points in fixes:
        pts = [phase * local(p) - t for p in points]
        if image_order and phase.real > 0:
            pts.reverse()
        forward = pts[0] - pts[2]
        if abs(_phase(forward)) > 25.0 + EPS or _mean(pts).imag >= 0:
            raise CalibrationError("车头与三环 3→1 方向或右侧观测几何不符，请核对环序")
        world = [1000.0 * complex(pose.x, pose.y) + _unit(pose.yaw) * p for p in pts]
        worlds.append(world)
        headings.append((world[0] - world[2]) / abs(forward))
    axis = _mean(headings)
    if abs(axis) < 0.5:
        raise CalibrationError("姿态间三环朝向矛盾")
    axis /= abs(axis)
    angle = max(abs(_phase(v / axis)) for v in headings)
    centre = _mean([_mean(w) for w in worlds])
    errors = [abs(p - centre - f * axis) for w in worlds for f, p in zip((150.0, 0.0, -150.0), w)]
    rms = math.sqrt(_mean([e * e for e in errors]))
    return dict(
        u_ops=pixel.real,
        v_ops=pixel.imag,
        ppm=ppm,
        rot_2x2=rot,
        theta_cam_deg=_mount(phase),
        rms_mm=rms,
        max_mm=max(errors),
        angle_residual_deg=angle,
    )


def _check_pose6(ext, fixes, image_order):
    # The panel has a fixed centre and yaw in OPS coordinates. Recover a metric
    # planar target from all four fixes, then solve camera pose using native UV.
    world, native = [], []
    for pose, points in fixes:
        pts = list(points)
        if image_order and ext.rot_2x2[0][0] > 0:
            pts.reverse()
        raw = [_xy(ext.lens.raw(z)) for z in pts]
        native.extend(raw)
        world.append(
            [1000 * complex(pose.x, pose.y) + _unit(pose.yaw) * _z(ext.body(p)) for p in raw]
        )
    mid = _mean([_mean(row) for row in world])
    axis = _mean([row[0] - row[2] for row in world])
    axis /= abs(axis)
    xyz = []
    for pose, _ in fixes:
        for shift in (150.0, 0.0, -150.0):
            p = (mid + axis * shift - 1000 * complex(pose.x, pose.y)) * _unit(-pose.yaw)
            xyz.append([p.real, p.imag, 0.0])
    try:
        _, pose = planar_pose(xyz, native, ext.lens, max_rms=RMS_MM * ext.ppm)
    except ValueError as exc:
        raise CalibrationError("相机六自由度回投影不合格") from exc
    if abs(pose["height_mm"] - ext.lens.f / ext.ppm) > 10.0:
        raise CalibrationError("相机高度与内参比例不一致")
    return pose


def solve_extrinsic(samples, view, *, image_order=False, optics=None):
    """Four measured static fixes, in order P0, P1, P2, P3. No idealized OPS step."""
    if len(samples) != 4:
        raise CalibrationError("需要 P0 / P1 / P2 / P3 四个实测静态姿态")
    lens = current() if optics is None else Optics.load(optics)
    fixes = []
    for sample in samples:
        pose = Pose(*map(_num, sample.pose))
        points = tuple(map(lens.point, _points(sample.pixels)))
        if image_order:
            points = sorted(points, key=lambda z: z.real)
        fixes.append((pose, points))
    spans = [abs(p[0] - p[2]) for _, p in fixes]
    span = median(spans)
    if span <= 0 or (max(spans) - min(spans)) / span > 0.02 + EPS:
        raise CalibrationError("四姿态 1↔3 跨距波动超过 2% 或跨度无效")
    angle = max(abs(wrap(a.yaw - b.yaw)) for (a, _), (b, _) in combinations(fixes, 2))
    if math.degrees(angle) < 12.0 - EPS:
        raise CalibrationError("实测最大转角跨度不足 12°")
    forward, left, _ = displacement(fixes[0][0], fixes[1][0])
    if forward <= 0 or abs(left) > forward * math.tan(math.radians(25.0)):
        raise CalibrationError("P0→P1 实测位移方向与车体前进方向不符")
    valid, failures = [], []
    for h in (1, -1):
        try:
            fit = _fit(fixes, span / SPAN_MM, h, image_order=image_order)
            ext = Extrinsic(**fit, calibrated_view_pose=_view(view), optics=lens.document())
            if lens.enabled:
                from dataclasses import replace

                ext = replace(ext, pose_6d=_check_pose6(ext, fixes, image_order))
            valid.append(ext)
        except CalibrationError as exc:
            failures.append(str(exc))
    if len(valid) != 1:
        raise CalibrationError(
            "无法唯一确定相机-OPS 外参和手性。" + "。".join(dict.fromkeys(failures))
        )
    return valid[0]


def map_rings(stage):
    """Absolute fiducials in mm from competition_field.json, never the dock."""
    if stage not in FIXED:
        raise CalibrationError("仅限加工区与暂存区三环")
    station = stage.rsplit("_", 1)[0].lower()
    points = _points(template()["stations"][station]["rings"])
    if (
        abs(abs(points[0] - points[2]) - SPAN_MM) > EPS
        or abs(points[1] - (points[0] + points[2]) / 2) > EPS
    ):
        raise CalibrationError("地图三环间距不是 150 mm")
    return points


def map_pixels(ext, stage, pose):
    """Predict *ground* pixels at the stated pose for preflight or guarded OPS fallback."""
    origin = 1000.0 * complex(pose.x, pose.y)
    inv = _unit(-pose.yaw)
    return tuple(ext.pixel(_xy(inv * (p - origin))) for p in map_rings(stage))


def principal_point(ext, scan, *, require_scan=True):
    if not isinstance(scan, dict) or not all(k in scan for k in ("cx", "cy")):
        raise CalibrationError("二层码垛需要 hand_eye_scan 已标定的光心，请重新扫描手眼")
    if "view_pose" in scan and _view(scan["view_pose"]) != ext.calibrated_view_pose:
        raise CalibrationError("手眼扫描与 place_view 不匹配，请重新扫描")
    if "ppm" in scan and not 0.05 < _num(scan["ppm"]) < 50.0:
        raise CalibrationError("手眼扫描比例无效，请重新扫描")
    # Full saved scans carry their own calibration quality gates. A caller
    # of the standalone geometry API can also supply only the optical centre.
    if require_scan or any(
        k in scan for k in ("H_cam_mm", "rot_rms_mm", "ring_centers_px", "s_r", "u_O", "v_O")
    ):
        from .hand_eye import validate_scan

        try:
            validate_scan(scan)
        except (TypeError, KeyError, ValueError, OverflowError) as exc:
            raise CalibrationError(f"二层手眼扫描无效，请重新扫描。{exc}") from exc
    return _z((scan["cx"], scan["cy"]))


def _geometry(points, limit):
    a, b, c = points
    span = abs(a - c)
    span_limit = max(12.0, 2.0 * limit)
    if abs(span - SPAN_MM) > span_limit + EPS:
        raise CalibrationError(f"1↔3 跨距 {span:.2f} mm 不在 300±{span_limit:g} mm 内")
    if abs(b - (a + c) * 0.5) > limit + EPS:
        raise CalibrationError("三环不共线或不等距，禁止定位")
    center = _mean(points)
    axis = (a - c) / span
    errors = [abs(p - center - q * axis) for p, q in zip(points, (150.0, 0.0, -150.0))]
    if max(errors) > limit + EPS:
        raise CalibrationError(f"三点刚体配准残差 {max(errors):.2f} mm 超过 {limit:g} mm")
    return axis, center, max(errors)


def _project(ext, pixels, stacked, scan, image_order, view_delta):
    lens = ext.lens
    obs = tuple(map(lens.point, _points(pixels)))
    if image_order:
        # R1 is forward of R3 in the body frame. A screen-x comparison
        # reverses this order under a rotated mount or a near-vertical row.
        axis = _z(ext.rot_2x2[0])
        obs = sorted(obs, key=lambda p: (axis.conjugate() * p).real, reverse=True)
    if stacked:
        center = principal_point(ext, scan, require_scan=False)
        if scan.get("h_eff_mm") is not None:
            if scan.get("optics") != ext.optics:
                raise CalibrationError("手眼扫描和相机外参镜头不一致")
            h, H = _num(scan["h_eff_mm"]), _num(scan.get("H_cam_mm"))
            depth = H + _num(view_delta) - h
            if not 0 < h <= 120.0 or not 80.0 <= depth <= 900.0 or H <= h:
                raise CalibrationError("二层特征高度异常")
            # Back-project into the *original* ground view. The stack view
            # has its own Z setting. The focal length and principal ray do not change.
            factor = depth / H
        elif lens.enabled:
            raise CalibrationError("请先完成双高度放料标定")
        else:
            # L92 compatibility only. Do not silently apply to an optical calibration.
            ratio = abs(obs[0] - obs[2]) / (SPAN_MM * ext.ppm)
            if not 0.75 - EPS <= ratio <= 1.85 + EPS:
                raise CalibrationError("二层实测跨距比例超出地面 0.75～1.85 倍")
            factor = 1.0 / ratio
        obs = [center + (p - center) * factor for p in obs]
    return tuple(_xy(lens.raw(z)) for z in obs)


def _checked_body(ext, ground, stacked):
    body = [_z(ext.body(_xy(z))) for z in _points(ground)]
    axis, center, _ = _geometry(body, STACK_MM if stacked else RUNTIME_RING_MM)
    if abs(_phase(axis)) > 25.0 + EPS or center.imag >= 0:
        raise CalibrationError("环序、朝向或三环观测侧异常")
    return body


def ground_pixels(ext, pixels, *, stacked=False, scan=None, image_order=False, view_delta=0.0):
    """Project once about the measured optical centre, then validate the physical grid."""
    result = _project(ext, pixels, stacked, scan, image_order, view_delta)
    _checked_body(ext, result, stacked)
    return result


@dataclass(frozen=True)
class Registration:
    true_pose: Pose
    ground: tuple
    max_mm: float
    angle_deg: float

    def paper_grid(self, ext, paper):
        """Project fully measured rims onto their directed 150 mm pitch.

        Both the direction and the origin must agree with the actual supports.
        A partial, reversed or translated pattern supplies no placement prior.
        """
        if not ext.optics or paper is None or len(paper) != 3:
            return None
        try:
            marks = _checked_body(ext, paper, False)
            supports = _checked_body(ext, self.ground, True)
            axis = marks[0] - marks[2]
            mean = _mean(marks)
            if abs(abs(axis) - 300.0) > 1.0 or abs(axis) < EPS:
                return None
            step = 150.0 * axis / abs(axis)
            grid = (mean + step, mean, mean - step)
            if (
                max(abs(m - g) for m, g in zip(marks, grid)) > 0.50
                or max(abs(c - m) for c, m in zip(supports, marks)) > 2.0
                or max(abs(c - g) for c, g in zip(supports, grid)) > 2.0
                or abs(_phase((supports[0] - supports[2]) / axis)) > 0.75
            ):
                return None
            return tuple(ext.pixel(_xy(point)) for point in grid)
        except (ValueError, TypeError):
            return None

    def placement_pixels(self, ext, stage, paper=None):
        """Keep the measured registration intact. Limit any placement adjustment.

        On the second layer a cap carries both the first release error and the
        cap measurement error. The independently fitted 150 mm pitch provides
        a reference for the non-rigid component, bounded at 0.25 mm. If
        all three ground rings are visible in the SAME frame, use their
        direct measurements instead. Split the difference between centering
        on the ring and centering on the support, up to 5% of its radius.
        Larger discrepancies disable the independent paper measurement.
        """
        if stage != "STORAGE_2" or not ext.optics:
            return self.ground
        pose = self.true_pose
        origin = 1000.0 * complex(pose.x, pose.y)
        inverse = cmath.rect(1.0, -pose.yaw)
        caps = [_z(ext.body(pixel)) for pixel in self.ground]
        offsets = [inverse * (ring - origin) - cap for ring, cap in zip(map_rings(stage), caps)]
        direct = False
        paper = self.paper_grid(ext, paper)
        if paper is not None and len(paper) == len(caps):
            measured = [_z(ext.body(pixel)) - cap for pixel, cap in zip(paper, caps)]
            direct = all(abs(offset) <= 2.0 for offset in measured)
            if direct:
                offsets = measured
        targets = []
        for cap, delta in zip(caps, offsets):
            weight = 0.75 / max(1.5, abs(delta)) if direct else 0.5 / (1.0 + abs(delta) ** 2)
            targets.append(ext.pixel(_xy(cap + weight * delta)))
        return tuple(targets)


def register(ext, stage, pixels, *, stacked=False, scan=None, image_order=False, view_delta=0.0):
    ground = _project(ext, pixels, stacked, scan, image_order, view_delta)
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
    cov = sum((v - b).conjugate() * (w - m) for v, w in zip(body, world))
    if abs(cov) < EPS:
        raise CalibrationError("三环几何退化，无法定位")
    rotation = cov / abs(cov)
    t = m - rotation * b
    residual = max(abs(w - (t + rotation * v)) for v, w in zip(body, world))
    if residual > (STACK_MM if stacked else RUNTIME_RING_MM) + EPS:
        raise CalibrationError("三环地图配准残差超限")
    angle = max(
        abs(_phase(rotation * (body[i] - body[i + 1]) / (world[i] - world[i + 1]))) for i in (0, 1)
    )
    return Registration(
        Pose(0.001 * t.real, 0.001 * t.imag, cmath.phase(rotation)), ground, residual, angle
    )
