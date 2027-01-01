"""Ground-plane calibration at a repeatable arm-mounted camera pose (mm, degrees)."""

from dataclasses import asdict, dataclass
from math import atan2, cos, degrees, radians, sin, sqrt

from r1_vision.optics_undistort import Optics, current
from .workcell_config import checked, number


def unit(t):
    return complex(cos(t), sin(t))


@dataclass(frozen=True)
class HandEye:
    u_O: float
    v_O: float
    L0_mm: float
    ppm: float
    theta0_rad: float
    s_r: int
    calib_view_z_mm: float
    rms_mm: float = 0.0
    k1_radial: float = 0.0
    cx: float = 960.0
    cy: float = 540.0
    optics: dict | None = None

    def __post_init__(self):
        object.__setattr__(self, "_lens", Optics.load(self.optics))
        for key, value in asdict(self).items():
            if key == "optics":
                continue
            if type(value) not in (int, float):
                raise ValueError("手眼参数类型错误")
            number(value, key)
        if not -0.16 <= self.k1_radial <= 0.32:
            raise ValueError("径向畸变超出已验证的单调区间")
        if (
            self.s_r not in (-1, 1)
            or not 50 <= self.L0_mm <= 600
            or not 0.05 < self.ppm < 50
            or not 0 <= self.rms_mm <= 3.5
        ):
            raise ValueError("手眼参数或残差超限")

    def undistort(self, u, v):
        """Measured pixels to the linear plane. k1 uses a 1000 px reference."""
        raw = self._lens.point(complex(number(u, "u"), number(v, "v")))
        d = raw - complex(self.cx, self.cy)
        k = self.k1_radial * abs(d) ** 2 * 1.0e-6
        if 1.0 + 3.0 * k <= 0.05:
            raise ValueError("像素超出手眼畸变模型单调区间")
        return raw + k * d

    def project(self, ideal):
        return self._lens.raw(self._project_level(ideal))

    def _project_level(self, ideal):
        if self.k1_radial == 0.0:
            return ideal
        center = complex(self.cx, self.cy)
        delta = ideal - center
        k = self.k1_radial * abs(delta) ** 2 * 1.0e-6
        scale = 1.0
        for _ in range(16):
            slope = 1.0 + 3.0 * k * scale**2
            if slope <= 0.05:
                raise ValueError("手眼径向反解超出有效视场")
            step = (scale + k * scale**3 - 1.0) / slope
            scale -= step
            if abs(step) < 1.0e-12 and scale > 0:
                return center + scale * delta
        raise ValueError("手眼径向反解未收敛")

    def forward(self, x, r):
        a = self.theta0_rad + self.s_r * radians(number(r, "R"))
        p = complex(self.u_O, self.v_O) + self.ppm * (self.L0_mm + number(x, "X")) * unit(a)
        p = self.project(p)
        return p.real, p.imag

    def inverse(self, u, v, center_r=90.0, limits=None):
        d = self.undistort(u, v) - complex(self.u_O, self.v_O)
        x = abs(d) / self.ppm - self.L0_mm
        a = self.s_r * degrees(atan2(d.imag, d.real) - self.theta0_rad)
        center_r = number(center_r, "中心角")
        r = center_r + (a - center_r + 180.0) % 360.0 - 180.0
        if limits:
            x, r = checked("x", x, limits), checked("r", r, limits)
        return x, r


def _solve(matrix, rhs):
    rows = [list(row) + [b] for row, b in zip(matrix, rhs)]
    for i in range(len(rows)):
        j = max(range(i, len(rows)), key=lambda j: abs(rows[j][i]))
        rows[i], rows[j] = rows[j], rows[i]
        if abs(rows[i][i]) < 1e-12:
            raise ValueError("标定点退化")
        rows[i] = [v / rows[i][i] for v in rows[i]]
        for j, row in enumerate(rows):
            if j != i:
                rows[j] = [a - row[i] * b for a, b in zip(row, rows[i])]
    return [row[-1] for row in rows]


def _xy(points):
    if not isinstance(points, (list, tuple)) or len(points) != 3:
        raise ValueError("必须同时看到三个圆环")
    pts = []
    for pair in points:
        if not isinstance(pair, (tuple, list)) or len(pair) != 2:
            raise ValueError("圆心坐标格式无效")
        pts.append(complex(number(pair[0], "圆心 U"), number(pair[1], "圆心 V")))
    a, b, c = sorted(pts, key=lambda p: p.real)
    if not a.real < b.real < c.real or abs(c - a) < 1.0 or abs(2 * b - a - c) > 0.08 * abs(c - a):
        raise ValueError("三环左右顺序、间距或共线性异常")
    return a, b, c


def _mean(seq):
    values = list(seq)
    return sum(values) / len(values)


def _sample(row):
    if not isinstance(row, dict):
        raise ValueError("缺少三环扫描记录")
    return (
        {k: number(row.get(k), k) for k in "xrz"},
        _xy(row.get("centres", row.get("ring_centers_px"))),
    )


def fit_ring_motion_scan(
    p0, pz=None, pl=None, pr=None, px=None, *, spacing_mm=150.0, view_pose=None, optics=None
):
    """Fit P0/PZ/PL/PR and optional PX. Rows contain measured x,r,z and centres.

    Accept either the individual rows or a mapping keyed by the pose names.
    view_pose is the commanded reference. Measurements drive the optics.
    """
    if isinstance(p0, dict) and "P0" in p0:
        p0, pz, pl, pr, px = (p0.get(key) for key in ("P0", "PZ", "PL", "PR", "PX"))
    lens = current() if optics is None else Optics.load(optics)

    def level(row):
        coord, pts = _sample(row)
        return coord, tuple(lens.point(p) for p in pts)

    m0, q0 = level(p0)
    mz, qz = level(pz)
    ml, ql = level(pl)
    mr, qr = level(pr)
    spacing = number(spacing_mm, "环距")
    if spacing <= 0:
        raise ValueError("环距必须为正")
    ppm = abs(q0[2] - q0[0]) / (2 * spacing)
    ppm_z = abs(qz[2] - qz[0]) / (2 * spacing)
    dz = m0["z"] - mz["z"]
    ratio = ppm_z / ppm
    if dz < 25.0 or ratio <= 1.03:
        raise ValueError(f"Z 高差或缩放不足，实测 ΔZ={dz:.2f} mm，比例={ratio:.4f}")
    height = dz * ppm_z / (ppm_z - ppm)
    if not 150.0 <= height <= 900.0:
        raise ValueError(f"镜头离地高度异常 {height:.2f} mm")
    center = _mean((z - ratio * p) / (1.0 - ratio) for p, z in zip(q0, qz))
    try:
        import json as _json
        from pathlib import Path as _Path
        _Path("/tmp/last_scan_debug.json").write_text(
            _json.dumps(
                dict(
                    dz=dz,
                    ppm=ppm,
                    ppm_z=ppm_z,
                    ratio=ratio,
                    scan_height_mm=height,
                    lens_height_mm=(lens.f / ppm) if lens.enabled else None,
                    scan_center=[center.real, center.imag],
                    lens_center=[lens.c.real, lens.c.imag] if lens.enabled else None,
                    dc_mm=(abs(center - lens.c) / ppm) if lens.enabled else None,
                    dh_mm=(height - lens.f / ppm) if lens.enabled else None,
                    scan_fx_implied=height * ppm,
                    lens_fx=lens.f if lens.enabled else None,
                ),
                indent=2,
            ),
            encoding="utf8",
        )
    except Exception:
        pass
    rail_center = center
    if lens.enabled:
        if abs(center - lens.c) / ppm > 10.0 or abs(height - lens.f / ppm) > 10.0:
            raise ValueError(
                f"内参与扫描主点或镜头高度不符（主点差 {abs(center - lens.c) / ppm:.1f} mm，"
                f"高度 扫描 {height:.1f} vs 内参 {lens.f / ppm:.1f} mm）"
            )
        center, height = lens.c, lens.f / ppm
    scale_rms = sqrt(_mean(abs(z - center - ratio * (p - center)) ** 2 for p, z in zip(q0, qz))) / ppm_z
    if scale_rms > 2.5:
        raise ValueError(f"Z 缩放残差过大 {scale_rms:.2f} mm")

    left, right = ml["r"] - m0["r"], mr["r"] - m0["r"]

    def observed(row):
        w = (row[2] - row[0]) / (q0[2] - q0[0])
        return degrees(atan2(w.imag, w.real))

    al, ar = observed(ql), observed(qr)
    # A 6 degree command can lose up to 0.8 degrees at either endpoint.
    if (
        not left < 0 < right
        or min(-left, right) < 6.0 - 2 * 0.8 - 1e-9
        or al * ar >= 0
        or max(abs(abs(al) + left), abs(abs(ar) - right)) > 2.0 + 1e-9
    ):
        raise ValueError(
            f"三环与实测转角不符，图像 {al:.2f}° / {ar:.2f}°，编码器 {left:.2f}° / {right:.2f}°"
        )
    sign = -1 if ar > 0 else 1
    pairs = [(unit(-sign * radians(angle)), row) for angle, row in ((left, ql), (right, qr))]
    pivot = _mean((q - w * p) / (1 - w) for w, row in pairs for p, q in zip(q0, row))
    rms = (
        sqrt(_mean(abs((q - pivot) - w * (p - pivot)) ** 2 for w, row in pairs for p, q in zip(q0, row)))
        / ppm
    )
    if rms > 2.5:
        raise ValueError(f"三环旋转残差过大 {rms:.2f} mm")

    on_x, shift = None, None
    measured = dict(P0=m0, PZ=mz, PL=ml, PR=mr, PX=None)
    if px is not None:
        mx, qx = level(px)
        measured["PX"] = mx
        dx = mx["x"] - m0["x"]
        d_px = _mean(q - p for p, q in zip(q0, qx))
        shift = abs(d_px)
        on_x = shift >= 5.0
        if dx <= 0 or (on_x and abs(shift / dx - ppm) / ppm > 0.12 + 1e-9):
            raise ValueError(f"伸臂校验不符，X 变化 {dx:.2f} mm，图像移动 {shift:.2f} px")
    view = m0 if view_pose is None else {k: number(view_pose.get(k), k) for k in "xrz"}
    scan = dict(
        u_O=pivot.real,
        v_O=pivot.imag,
        ppm=ppm,
        s_r=sign,
        H_cam_mm=height,
        cx=center.real,
        cy=center.imag,
        z_rail_cx=rail_center.real,
        z_rail_cy=rail_center.imag,
        rot_rms_mm=rms,
        scale_rms_mm=scale_rms,
        view_pose=view,
        ring_centers_px=[[q.real, q.imag] for q in _sample(p0)[1]],
        cam_on_x=on_x,
        x_shift_px=shift,
        spacing_mm=spacing,
        measured=measured,
    )
    if lens.enabled:
        scan["optics"] = lens.document()
    if on_x:
        scan["x_shift_dir"] = [d_px.real / shift, d_px.imag / shift]
    validate_scan(scan)
    return scan


def validate_scan(scan, poses=None):
    """Validate persisted optics before opening the gripper or moving an axis."""
    if not isinstance(scan, dict) or not isinstance(scan.get("view_pose"), dict):
        raise ValueError("请先空爪扫描三环")
    view = {k: number(scan["view_pose"].get(k), k) for k in "xrz"}
    if poses is not None and any(view[k] != getattr(poses.place_view, k) for k in view):
        raise ValueError("放置观测位 X/R/Z 已变化，请重新扫描三环")
    for k in ("u_O", "v_O", "cx", "cy", "H_cam_mm", "ppm", "rot_rms_mm", "s_r"):
        if not isinstance(scan.get(k), (int, float)):
            raise ValueError(f"扫描参数 {k} 无效")
        number(scan[k], k)
    if "x_shift_dir" in scan:
        v = scan["x_shift_dir"]
        if (
            not isinstance(v, (list, tuple))
            or len(v) != 2
            or not all(type(x) in (int, float) for x in v)
            or abs(abs(complex(number(v[0], "方向 U"), number(v[1], "方向 V"))) - 1.0) > 1e-6
        ):
            raise ValueError("x_shift_dir 必须为有限二维单位向量")
    lens = Optics.load(scan.get("optics"))
    a, _, b = map(lens.point, _xy(scan.get("ring_centers_px")))
    spacing = number(scan.get("spacing_mm", 150.0), "环距")
    if (
        scan["s_r"] not in (-1, 1)
        or not 0.05 < scan["ppm"] < 50
        or not 150 <= scan["H_cam_mm"] <= 900
        or not 0 <= scan["rot_rms_mm"] <= 2.5
        or spacing <= 0
        or abs(abs(b - a) / scan["ppm"] - 2 * spacing) > 0.5
    ):
        raise ValueError("扫描参数、比例或旋转残差无效，请重新扫描")
    return view


def _scan_model(scan, ground, x_mm, r_deg):
    d = ground - complex(scan["u_O"], scan["v_O"])
    length = abs(d) / scan["ppm"] - number(x_mm, "实测 X")
    theta = atan2(d.imag, d.real) - scan["s_r"] * radians(number(r_deg, "实测 R"))
    return HandEye(
        scan["u_O"],
        scan["v_O"],
        length,
        scan["ppm"],
        theta,
        scan["s_r"],
        scan["view_pose"]["z"],
        scan["rot_rms_mm"],
        optics=scan.get("optics"),
    )


def solve_from_scan_and_ring(scan, ring_idx, x_mm, r_deg):
    validate_scan(scan)
    if type(ring_idx) is not int or ring_idx not in (1, 2, 3):
        raise ValueError("请指定 1 至 3 号环")
    p = Optics.load(scan.get("optics")).point(_xy(scan["ring_centers_px"])[ring_idx - 1])
    return _scan_model(scan, p, x_mm, r_deg)


def solve_from_scan_and_drop(
    scan, top, x_mm, r_deg, height_mm, *, observation="top", effective_height_mm=None
):
    """A legacy top point, a material centroid and a floor mark have different depths."""
    validate_scan(scan)
    center = complex(scan["cx"], scan["cy"])
    height, h = scan["H_cam_mm"], number(height_mm, "物料高度")
    if observation == "floor":
        h = 0.0
    elif observation == "centroid":
        h_eff = number(28.0 if effective_height_mm is None else effective_height_mm, "有效质心高度")
        if not 0.0 < h_eff <= h:
            raise ValueError("有效质心高度应大于零且不超过物料高度")
        h = h_eff
    elif observation != "top" or effective_height_mm is not None:
        raise ValueError("请指定顶面、物料质心或地面基准")
    if (observation != "floor" and h <= 0.0) or h >= height:
        raise ValueError("物料高度必须为正且低于镜头")
    pixel = complex(number(top[0], "落点 U"), number(top[1], "落点 V"))
    pixel = Optics.load(scan.get("optics")).point(pixel)
    ground = center + ((height - h) / height) * (pixel - center)
    return _scan_model(scan, ground, x_mm, r_deg)


def _binding(scan, ring_model, raw_model):
    import json
    import hashlib

    def canonical(obj):
        return {k: v for k, v in obj.items() if k != "optics" or v is not None}

    payload = json.dumps(
        [scan, canonical(ring_model), canonical(raw_model)],
        allow_nan=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf8")
    return hashlib.sha256(payload).hexdigest()


def scanned_model(poses):
    """The refined ground fit must never move the calibrated turntable camera."""
    from .workcell_geometry import model_for

    model = model_for(poses)
    ref = poses.hand_eye_reference or {}
    scan = poses.hand_eye_scan
    validate_scan(scan, poses)
    if ref.get("turntable_model") is not None:
        model = HandEye(**ref["turntable_model"])
    if (
        any(scan[k] != getattr(model, k) for k in ("u_O", "v_O", "ppm", "s_r"))
        or ("ring_centers_px" in ref and ref["ring_centers_px"] != scan["ring_centers_px"])
        or abs(model.calib_view_z_mm - poses.place_view.z) > 1.0e-6
    ):
        raise ValueError("三环扫描与手眼模型不匹配，请完成 02 手眼解算")
    return model
