"""Three measured releases, followed by a separate physical validation pass.

The scan fixes image scale, rotation sign and principal point. No uncalibrated
distortion parameter from a different camera or a web request is used here.
"""

from __future__ import annotations

from dataclasses import replace
import math
from .hand_eye import _solve, unit, validate_scan
from .workcell_config import number


def _point(pair):
    if not isinstance(pair, (tuple, list)) or len(pair) != 2:
        raise ValueError("质心或目标坐标无效")
    return complex(number(pair[0], "u"), number(pair[1], "v"))


def measure_parallax(scan, high, low, high_z, low_z, *, material_height_mm=70.0):
    """Use only the measured image motion along a plumb line and encoder travel."""
    from r1_vision.optics_undistort import Optics

    lens = Optics.load(scan.get("optics"))
    c = complex(scan.get("z_rail_cx", scan["cx"]), scan.get("z_rail_cy", scan["cy"]))
    a, b = (lens.point(_point(p)) - c for p in (high, low))
    dz = number(high_z, "Z high") - number(low_z, "Z low")
    H = number(scan["H_cam_mm"], "镜头高度") + high_z - scan["view_pose"]["z"]
    if not 25.0 - 1.0e-8 <= dz <= 46.0 or abs(a) < max(40.0, 50.0 * scan["ppm"]):
        raise ValueError("视差基线不足，请选外环并检查 Z 行程")
    ratio = abs(b) / abs(a)
    if not 1.03 < ratio < 1.8 or abs(b - ratio * a) > max(0.7, 0.4 * scan["ppm"]):
        raise ValueError("视差非径向或尺度异常，请检查底盘静止和光心")
    depth = dz * ratio / (ratio - 1.0)
    h = H - depth
    if not 1.0 <= h <= min(number(material_height_mm, "物料高度"), 60.0) or depth - dz < 80.0:
        raise ValueError(f"双高度反解 h_eff={h:.2f} mm 超出物理范围")
    return dict(
        h_eff_mm=h,
        D_high_mm=depth,
        high_z_mm=high_z,
        low_z_mm=low_z,
        high_px=list(high),
        low_px=list(low),
        ratio=ratio,
        radial_residual_px=abs(b - ratio * a),
    )


def measured_base(scan, proof, high, low):
    """Project the two observed base rims to the scan Z, after undistortion.

    Z-stage travel follows the measured Z-rail epipole (z_rail_cx, z_rail_cy),
    while vertical projection from height h to the ground plane at view_pose Z
    follows the levelled optical center (cx, cy).
    """
    from r1_vision.optics_undistort import Optics

    lens = Optics.load(scan.get("optics"))
    c_lens = complex(scan["cx"], scan["cy"])
    c_rail = complex(scan.get("z_rail_cx", scan["cx"]), scan.get("z_rail_cy", scan["cy"]))
    H = scan["H_cam_mm"]
    ppm = scan["ppm"]

    def project(pair, z, height):
        # 1) Transport observation at height `height` from wrist Z back to view_pose Z along Z-rail epipole.
        d_view = H - height
        d_z = d_view + z - scan["view_pose"]["z"]
        at_view = c_rail + (lens.point(_point(pair)) - c_rail) * (d_z / d_view)
        # 2) Project from height `height` down to ground plane (height=0) at view_pose Z along optical center.
        return c_lens + (at_view - c_lens) * (d_view / H)

    a = project(high, proof["high_z_mm"], 0.0)
    b = project(low, proof["low_z_mm"], 0.0)
    mid = (a + b) / 2.0
    spread = abs(a - b) / ppm
    error = max(
        abs(project(proof[k + "_px"], proof[k + "_z_mm"], proof["h_eff_mm"]) - mid) / ppm
        for k in ("high", "low")
    )
    try:
        import json as _json
        from pathlib import Path as _Path
        _Path("/tmp/last_drop_debug.json").write_text(
            _json.dumps(
                dict(
                    h_eff_mm=proof["h_eff_mm"],
                    ratio=proof["ratio"],
                    radial_residual_px=proof["radial_residual_px"],
                    spread_mm=spread,
                    centroid_gap_mm=error,
                    high_top=proof["high_px"],
                    low_top=proof["low_px"],
                    high_base=list(high),
                    low_base=list(low),
                    c_lens=[c_lens.real, c_lens.imag],
                    c_rail=[c_rail.real, c_rail.imag],
                ),
                indent=2,
            ),
            encoding="utf8",
        )
    except Exception:
        pass
    if not (spread < 1.0 and error < 1.8):
        raise ValueError(
            f"双高度实测底边与质心视差不一致（底边差 {spread:.2f} mm，质心差 {error:.2f} mm，h_eff={proof['h_eff_mm']:.1f} mm）"
        )
    pixel = lens.raw(mid)
    return dict(
        high_px=list(high),
        low_px=list(low),
        floor_px=[pixel.real, pixel.imag],
        spread_mm=spread,
        centroid_gap_mm=error,
    )


def _plane(scan, height):
    h = number(height, "有效质心高度")
    if not 0.0 < h < scan["H_cam_mm"]:
        raise ValueError("质心高度须在地面与镜头之间")
    return complex(scan["cx"], scan["cy"]), 1.0 - h / scan["H_cam_mm"]


def projected_ground(model, scan, centroid_px, effective_height_mm):
    c, f = _plane(scan, effective_height_mm)
    return c + f * (model.undistort(*centroid_px) - c)


def drop_error(model, scan, sample, effective_height_mm):
    center = projected_ground(model, scan, sample["centroid_px"], effective_height_mm)
    goal = model.undistort(*sample["target_px"])
    return abs(center - goal) / model.ppm


def fit_three_ring_drop(scan, seed, samples, effective_height_mm=28.0):
    """Fit the pivot, extension, angular zero and K1 in a common mm frame.

    Removing K1 from a measured centroid is done *before* height correction.
    Equation in the image plane:
        pivot + ppm (L0 + X) exp(i theta) = c + (1-h/H) U(centroid-c).
    U(d) = d (1 + K1 |d/1000|²). The normalized Jacobian is only 6 x 5.
    """
    validate_scan(scan)
    if len(samples) != 3 or {s["ring_id"] for s in samples} != {1, 2, 3}:
        raise ValueError("需要 1/2/3 号环各一次独立实放")
    if (
        seed.ppm != scan["ppm"]
        or seed.s_r != scan["s_r"]
        or seed.calib_view_z_mm != scan["view_pose"]["z"]
    ):
        raise ValueError("手眼与扫描不一致")
    center, f = _plane(scan, effective_height_mm)
    ppm = seed.ppm
    rows = []
    for item in samples:
        pixel = seed._lens.point(_point(item["centroid_px"]))
        d = pixel - center
        x = number(item["x_mm"], "释放 X")
        r = math.radians(number(item["r_deg"], "释放 R")) * seed.s_r
        rows.append((x, r, (center + f * d) / ppm, f * d * abs(d) ** 2 / (ppm * 1.0e6)))
    if len({round(r, 4) for _, r, _, _ in rows}) < 3:
        raise ValueError("放料角度退化")
    initial = [
        seed.u_O / ppm,
        seed.v_O / ppm,
        seed.L0_mm,
        seed.theta0_rad * 200.0,
        seed.k1_radial * 50.0,
    ]

    def linearize(q):
        a, b, L, angle, k = q
        for x, r, p, jk in rows:
            ray = unit(angle / 200.0 + r)
            v = (L + x) * ray
            err = complex(a, b) + v - p - (k / 50.0) * jk
            yield err, (1.0 + 0j, 1j, ray, 1j * v / 200.0, -jk / 50.0)

    q = list(initial)
    for iteration in range(20):
        eq = list(linearize(q))

        def dot(i, j):
            return sum((jac[i].conjugate() * jac[j]).real for _, jac in eq)

        normal = [[dot(i, j) for j in range(5)] for i in range(5)]
        rhs = [-sum((jac[i].conjugate() * error).real for error, jac in eq) for i in range(5)]
        step = _solve(normal, rhs)
        loss = sum(abs(e) ** 2 for e, _ in eq)
        for i in range(12):
            candidate = [a + b * 0.5**i for a, b in zip(q, step)]
            if sum(abs(e) ** 2 for e, _ in linearize(candidate)) <= loss + 1.0e-12:
                q = candidate
                break
        else:
            raise ValueError("三环精校迭代不收敛")
        if max(map(abs, step)) * 0.5**i < 1.0e-7:
            break
    if (
        math.dist(q[:2], initial[:2]) > 30.0
        or abs(q[2] - initial[2]) > 30.0
        or abs(q[3] - initial[3]) > 200.0 * math.radians(10.0)
    ):
        raise ValueError("三环精校修正过大，请检查扫描、质心高度和夹爪")
    errors = [abs(e) for e, _ in linearize(q)]
    if max(errors) > 2.0 + 1.0e-8:
        raise ValueError(f"实放拟合残差 {max(errors):.3f} mm 超过 2 mm")
    model = replace(
        seed,
        u_O=q[0] * ppm,
        v_O=q[1] * ppm,
        L0_mm=q[2],
        theta0_rad=q[3] / 200.0,
        k1_radial=q[4] / 50.0,
        cx=center.real,
        cy=center.imag,
        rms_mm=math.sqrt(sum(e * e for e in errors) / 3.0),
    )
    for item in samples:
        model.undistort(*item["centroid_px"])
    return model, errors


def release_residual(model, ext, scan, goal_px, landing_px, height, trim=(0.0, 0.0)):
    """Actual minus target in the current body frame; additive X/R corrections."""
    import cmath

    measured = projected_ground(model, scan, landing_px, height)
    target = model.undistort(*goal_px)
    pivot = complex(model.u_O, model.v_O)
    a, b = target - pivot, measured - pivot
    if not min(abs(a), abs(b)) > 5.0 * model.ppm:
        raise ValueError("实落中心过近，无法测量回拍残差")
    actual = model.project(measured)
    here = ext.body((actual.real, actual.imag))
    want = ext.body(goal_px)
    dx, dy = (float(h - v) for h, v in zip(here, want))
    d_x = (abs(a) - abs(b)) / model.ppm
    d_r = model.s_r * math.degrees(cmath.phase(a / b))
    if not math.hypot(dx, dy) <= 5.0:
        raise ValueError("实放偏离目标超过 5 mm，请检查外参、示教和物料")
    tx, tr = round(trim[0] + d_x, 2), round(trim[1] + d_r, 2)
    if not (abs(tx) <= 5.0 and abs(tr) <= 3.0):
        raise ValueError("累积微调超过 X ±5 mm 或 R ±3°，请复核手眼")
    return dict(
        dx_mm=dx,
        dy_mm=dy,
        offset_mm=math.hypot(dx, dy),
        delta_x_mm=float(d_x),
        delta_r_deg=float(d_r),
        previous=dict(dx_mm=trim[0], dr_deg=trim[1]),
        suggested=dict(dx_mm=tx, dr_deg=tr),
    )
