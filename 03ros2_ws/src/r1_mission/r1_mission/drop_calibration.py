"""Three measured releases, followed by a separate physical validation pass.

The scan fixes image scale, rotation sign and principal point. No uncalibrated
distortion parameter from a different camera or a web request is used here.
"""
from __future__ import annotations

from dataclasses import replace
import math

from .hand_eye import (HandEye, _at, _checked_view, _ring_median, _solve,
                       stable_pixel, unit, validate_scan)
from .workcell_config import checked, number


def _point(pair):
    if not isinstance(pair, (tuple, list)) or len(pair) != 2:
        raise ValueError("质心或目标坐标无效")
    return complex(number(pair[0], "u"), number(pair[1], "v"))


def _plane(scan, height):
    h = number(height, "有效质心高度")
    if not 0. < h < scan["H_cam_mm"]:
        raise ValueError("质心高度须在地面与镜头之间")
    return complex(scan["cx"], scan["cy"]), 1.-h/scan["H_cam_mm"]


def projected_ground(model, scan, centroid_px, effective_height_mm):
    c, f = _plane(scan, effective_height_mm)
    return c+f*(model.undistort(*centroid_px)-c)


def drop_error(model, scan, sample, effective_height_mm):
    center = projected_ground(model, scan, sample["centroid_px"], effective_height_mm)
    goal = model.undistort(*sample["target_px"])
    return abs(center-goal)/model.ppm


def fit_three_ring_drop(scan, seed, samples, effective_height_mm=28.):
    """Fit the pivot, extension, angular zero and K1 in a common mm frame.

    Removing K1 from a measured centroid is done *before* height correction.
    Equation in the image plane:
        pivot + ppm (L0 + X) exp(i theta) = c + (1-h/H) U(centroid-c).
    U(d) = d (1 + K1 |d/1000|²). The normalized Jacobian is only 6 x 5.
    """
    validate_scan(scan)
    if len(samples)!=3 or {s["ring_id"] for s in samples} != {1, 2, 3}:
        raise ValueError("需要 1/2/3 号环各一次独立实放")
    if (seed.ppm != scan["ppm"] or seed.s_r != scan["s_r"]
            or seed.calib_view_z_mm != scan["view_pose"]["z"]):
        raise ValueError("手眼与扫描不一致")
    center, f = _plane(scan, effective_height_mm)
    ppm = seed.ppm
    rows = []
    for item in samples:
        pixel = _point(item["centroid_px"])
        d = pixel-center
        x = number(item["x_mm"], "释放 X")
        r = math.radians(number(item["r_deg"], "释放 R"))*seed.s_r
        rows.append((x, r, (center+f*d)/ppm, f*d*abs(d)**2/(ppm*1.e6)))
    if len({round(r,4) for _,r,_,_ in rows}) < 3:
        raise ValueError("放料角度退化")
    initial = [seed.u_O/ppm, seed.v_O/ppm, seed.L0_mm, seed.theta0_rad*200., seed.k1_radial*50.]
    def linearize(q):
        a,b,L,angle,k = q
        for x,r,p,jk in rows:
            ray = unit(angle/200.+r)
            v = (L+x)*ray
            err = complex(a,b)+v-p-(k/50.)*jk
            yield err, (1.+0j, 1j, ray, 1j*v/200., -jk/50.)
    q = list(initial)
    for iteration in range(20):
        eq = list(linearize(q))
        def dot(i, j):
            return sum((jac[i].conjugate()*jac[j]).real for _,jac in eq)
        normal = [[dot(i,j) for j in range(5)] for i in range(5)]
        rhs = [-sum((jac[i].conjugate()*error).real for error,jac in eq) for i in range(5)]
        step = _solve(normal, rhs)
        loss = sum(abs(e)**2 for e,_ in eq)
        for i in range(12):
            candidate = [a+b*.5**i for a,b in zip(q,step)]
            if sum(abs(e)**2 for e,_ in linearize(candidate)) <= loss+1.e-12:
                q = candidate
                break
        else:
            raise ValueError("三环精校迭代不收敛")
        if max(map(abs,step))*.5**i < 1.e-7:
            break
    if (math.dist(q[:2],initial[:2]) > 30. or abs(q[2]-initial[2]) > 30.
            or abs(q[3]-initial[3]) > 200.*math.radians(10.)):
        raise ValueError("三环精校修正过大，请检查扫描、质心高度和夹爪")
    errors = [abs(e) for e,_ in linearize(q)]
    if max(errors)>2.+1.e-8:
        raise ValueError(f"实放拟合残差 {max(errors):.3f} mm 超过 2 mm")
    model = replace(seed, u_O=q[0]*ppm, v_O=q[1]*ppm, L0_mm=q[2], theta0_rad=q[3]/200.,
                    k1_radial=q[4]/50., cx=center.real, cy=center.imag,
                    rms_mm=math.sqrt(sum(e*e for e in errors)/3.))
    for item in samples:
        model.undistort(*item["centroid_px"])
    return model, errors


def _safe_targets(arm, points, model):
    from .ring_assist import direct_bounds
    xmin, xmax, rmin, rmax = direct_bounds(arm.poses)
    rows = []
    for idx, pixel in enumerate(points,1):
        x,r = model.inverse(*pixel, limits=arm.poses.limits)
        if not (xmin <= x <= xmax and rmin <= r <= rmax and r+.5 < rmax-5.):
            raise ValueError(f"{idx} 号环需移车或 R 预靠余量不足，请在空地面调整到三环全直达")
        rows.append(dict(ring_id=idx, target_px=list(pixel), x=x, r=r))
    return rows


def calibrate_three_ring_drop(arm, scan, color, read, mode, progress, *, read_rings, tray_idx=0):
    """One known material starts and ends in the selected taught tray slot.

    All approaches and both passes use the real executor. No chassis move, no
    blind recovery pickup, no configuration write before measured acceptance.
    """
    from .camera_ops_extrinsic import active, ground_pixels
    from .workcell_geometry import model_for
    from .servo_tray import slot_index
    p = arm.poses
    view = validate_scan(scan, p)
    _checked_view(p)
    from .hand_eye import scanned_model
    scanned_model(p)
    seed = model_for(p)
    if type(color) is not int or color not in range(7):
        raise ValueError("请选择自动或指定物料颜色")
    if not p.ring_one_way:
        raise ValueError("三环精校需要开启 R 单向趋近")
    tray_idx = slot_index(tray_idx)
    p.tray_turntable.require(p.limits, (tray_idx,))
    z = checked("z", p.work_z.get("ground_layer1_z"), p.limits)
    safe = checked("z", p.auto_safe_z, p.limits)
    h = p.material_centroid_mm
    height = p.work_z.get("ground_layer2_z", z+p.height_model.material_height_mm)-z
    if not (0. < h <= height and z < safe and safe >= arm._safe_height() and view["z"] >= arm._safe_height()):
        raise ValueError("请检查物料质心高度、工作 Z 和安全高度")
    _plane(scan, h)
    ext = active(p)
    def camera():
        arm.move_to_place_view()
        _at(arm, view)
        try:
            mode("ring_station")
            pts = _ring_median(arm, view, read_rings)["centres"]
        finally:
            mode("idle")
        if ext:
            return ground_pixels(ext, pts, image_order=True)
        from .station_calibration import check_ring_geometry
        return check_ring_geometry(pts, scan["ring_centers_px"])
    def check_station(now):
        if max(math.dist(a,b) for a,b in zip(targets,now))/seed.ppm > 2.:
            raise RuntimeError("三环基准移动超过 2 mm，禁止继续或保存")
    def run_pass(model, phase):
        nonlocal color
        plan = _safe_targets(arm, targets, model)
        samples = []
        for item in plan:
            n = item["ring_id"]
            progress(n+3*phase, ("独立验放" if phase else "采样") + f" · {n} 号环")
            arm._check_stop()
            arm.require_shift_gripper(wait_s=1.2)
            arm.tray_action(tray_idx, "test_pick")
            arm.approach_ring(item["x"], item["r"], safe)
            drop = dict(x=item["x"], r=item["r"], z=z)
            arm.move_z(z)
            live = _at(arm, drop, release=True)
            arm.gripper_open()
            arm.move_z(safe)
            measured = camera()
            check_station(measured)
            try:
                mode("material_pickup")
                color, uv = stable_pixel(read, color, lambda: _at(arm, view), arm._now, arm._sleep,
                                         auto_ids=(1,2,3))
            finally:
                mode("idle")
            _at(arm, view)
            sample = dict(ring_id=n, target_px=list(measured[n-1]), centroid_px=list(uv),
                          x_mm=live["x"], r_deg=live["r"])
            error = drop_error(model, scan, sample, h)
            # Do not reach for a far or misidentified part. Reuse the measured
            # release pose, not a pixel inverse from the still unvalidated fit.
            if error > 25.:
                raise RuntimeError(f"{n} 号环实放偏差 {error:.2f} mm 过大，禁止盲抓")
            offset = projected_ground(model, scan, uv, h) - model.undistort(*sample["target_px"])
            samples.append(dict(sample, error_mm=error, delta_px=[offset.real, offset.imag]))
            arm.require_shift_gripper(wait_s=1.2)
            arm.approach_ring(live["x"], live["r"], safe)
            arm.move_z(z)
            _at(arm, dict(x=live["x"],r=live["r"],z=z), release=True)
            arm.gripper_close()
            arm.move_z(safe)
            arm.tray_action(tray_idx, "test_place")
            arm.require_shift_gripper(wait_s=1.2)
        return samples
    try:
        arm.require_shift_gripper(wait_s=1.2)
        targets = camera()
        samples = run_pass(seed, 0)
        model, fit = fit_three_ring_drop(scan, seed, samples, h)
        check_station(camera())
        measured = run_pass(model, 1)
        maximum = max(s["error_mm"] for s in measured)
        check_station(camera())
        if maximum > 2.+1.e-8:
            raise ValueError(f"独立验放最大偏差 {maximum:.3f} mm 超过 2 mm，未保存")
        arm._check_stop()
        return model, dict(samples=samples, validation=measured, fit_mm=fit, max_mm=maximum,
                           effective_height_mm=h, tray_idx=tray_idx, color=color,
                           order="descending_r", manual_trim_applied=False)
    except Exception:
        arm.stop_issued_axes()
        raise
