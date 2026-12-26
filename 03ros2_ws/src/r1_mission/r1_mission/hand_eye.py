"""Ground-plane calibration at a repeatable arm-mounted camera pose (mm, degrees)."""
from dataclasses import asdict, dataclass
from math import atan2, cos, degrees, dist, radians, sin, sqrt
from statistics import median

from .workcell_config import checked, number
from .below_grab import fresh_materials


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
    rms_mm: float = 0.
    k1_radial: float = 0.
    cx: float = 960.
    cy: float = 540.

    def __post_init__(self):
        for key, value in asdict(self).items():
            if type(value) not in (int, float):
                raise ValueError("手眼参数类型错误")
            number(value, key)
        if not -.16 <= self.k1_radial <= .32:
            raise ValueError("径向畸变超出已验证的单调区间")
        if (self.s_r not in (-1, 1) or not 50 <= self.L0_mm <= 600
                or not .05 < self.ppm < 50 or not 0 <= self.rms_mm <= 3.5):
            raise ValueError("手眼参数或残差超限")

    def undistort(self, u, v):
        """Measured pixels to the linear plane. k1 uses a 1000 px reference."""
        raw = complex(number(u, "u"), number(v, "v"))
        d = raw-complex(self.cx, self.cy)
        k = self.k1_radial*abs(d)**2*1.e-6
        if 1.+3.*k <= .05:
            raise ValueError("像素超出手眼畸变模型单调区间")
        return raw+k*d

    def project(self, ideal):
        if self.k1_radial == 0.:
            return ideal
        center = complex(self.cx, self.cy)
        delta = ideal-center
        k = self.k1_radial*abs(delta)**2*1.e-6
        scale = 1.
        for _ in range(16):
            slope = 1.+3.*k*scale**2
            if slope <= .05:
                raise ValueError("手眼径向反解超出有效视场")
            step = (scale+k*scale**3-1.)/slope
            scale -= step
            if abs(step) < 1.e-12 and scale > 0:
                return center+scale*delta
        raise ValueError("手眼径向反解未收敛")

    def forward(self, x, r):
        a = self.theta0_rad + self.s_r*radians(number(r, "R"))
        p = complex(self.u_O, self.v_O) + self.ppm*(self.L0_mm+number(x, "X"))*unit(a)
        p = self.project(p)
        return p.real, p.imag

    def inverse(self, u, v, center_r=90., limits=None):
        d = self.undistort(u, v)-complex(self.u_O, self.v_O)
        x = abs(d)/self.ppm-self.L0_mm
        a = self.s_r*degrees(atan2(d.imag, d.real)-self.theta0_rad)
        center_r = number(center_r, "中心角")
        r = center_r+(a-center_r+180.) % 360.-180.
        if limits:
            x, r = checked("x", x, limits), checked("r", r, limits)
        return x, r


def _solve(matrix, rhs):
    rows = [list(row)+[b] for row, b in zip(matrix, rhs)]
    for i in range(len(rows)):
        j = max(range(i, len(rows)), key=lambda j: abs(rows[j][i]))
        rows[i], rows[j] = rows[j], rows[i]
        if abs(rows[i][i]) < 1e-12:
            raise ValueError("标定点退化")
        rows[i] = [v/rows[i][i] for v in rows[i]]
        for j, row in enumerate(rows):
            if j != i:
                rows[j] = [a-row[i]*b for a, b in zip(row, rows[i])]
    return [row[-1] for row in rows]


def fit_hand_eye(samples, view_z):
    """P1/P2 same R, P3/P4 same X. Refine both rotation senses in pixel space."""
    if len(samples) != 4:
        raise ValueError("需要四点")
    pts = [(number(x, "X"), radians(number(r, "R")),
            complex(number(u, "u"), number(v, "v"))) for x, r, u, v in samples]
    (x, r, p), (y, s, q), (z, a, h), (w, b, k) = pts
    if abs(y-x) < 8 or abs(s-r) > .015 or abs(z-w) > 1 or abs(sin((b-a)/2)) < .10:
        raise ValueError("标定跨度不足或点序错误")
    slope = (q-p)/(y-x)
    ppm = abs(slope)
    if not .05 < ppm < 50:
        raise ValueError("标定像素比例无效")
    best = None
    for sign in (-1, 1):
        angle = atan2(slope.imag, slope.real)-sign*r
        length = abs(k-h)/abs(unit(b)-unit(a))/ppm-(z+w)/2
        origin = p-slope*(length+x)
        def errors(o, l, scale, t):
            return [o+scale*(l+X)*unit(t+sign*R)-point for X, R, point in pts]
        def loss(args):
            return sum(abs(e)**2 for e in errors(*args))
        args = origin, length, ppm, angle
        damping = 1e-4
        for _ in range(40):
            o, l, scale, t = args
            jac = []
            for X, R, _point in pts:
                e = unit(t+sign*R)
                jac.append([1., 1j, scale*e, (l+X)*e, 1j*scale*(l+X)*e])
            cols = list(zip(*jac))
            def dot(u, v):
                return sum((a.conjugate()*b).real for a, b in zip(u, v))
            mat = [[dot(u, v) for v in cols] for u in cols]
            for i in range(5):
                mat[i][i] *= 1+damping
            delta = _solve(mat, [-dot(col, errors(*args)) for col in cols])
            dx, dy, dl, dp, dt = delta
            trial = o+complex(dx, dy), l+dl, scale+dp, t+dt
            if loss(trial) < loss(args) and trial[2] > .05:
                args, damping = trial, max(1e-10, damping/4)
            else:
                damping *= 10
            if max(map(abs, delta)) < 1e-9:
                break
        o, l, scale, t = args
        rms = sqrt(loss(args)/4)/scale
        if not (50 <= l <= 450 and .05 < scale < 50 and rms <= 2.5):
            continue
        model = HandEye(o.real, o.imag, l, scale, t, sign, view_z, rms)
        for X, R, point in pts:
            xi, ri = model.inverse(point.real, point.imag, degrees(R))
            if abs((l+xi)*unit(radians(ri))-(l+X)*unit(R)) >= 2.5:
                break
        else:
            if best is None or rms < best.rms_mm:
                best = model
    if best is None:
        raise ValueError("手眼拟合不合格，请检查四点识别、工作高度和相机")
    return best


def two_point(samples, view_z, *, ppm, s_r):
    """Two manual correspondences require an independent scale and known handedness."""
    (x, r, u, v), (y, s, a, b) = samples
    ppm = number(ppm, "ppm")
    if ppm <= 0 or s_r not in (-1, 1):
        raise ValueError("方向/比例无效")
    e, f = unit(s_r*radians(r)), unit(s_r*radians(s))
    d = complex(a-u, b-v)/ppm
    if abs(e-f) < .1:
        raise ValueError("两点必须有足够角度差")
    radicand = (abs(d)**2-(x-y)**2)/abs(e-f)**2 + (x-y)**2/4
    if radicand <= 0:
        raise ValueError("两点与比例不一致")
    l = sqrt(radicand)-(x+y)/2
    slope = d/((l+y)*f-(l+x)*e)
    o = complex(u, v)-ppm*slope*(l+x)*e
    return HandEye(o.real, o.imag, l, ppm, atan2(slope.imag, slope.real), s_r, view_z)


def sample_plan(limits, view_r=90.0):
    xl, xh = limits["x"]["min_limit"]+8, limits["x"]["max_limit"]-10
    rl, rh = limits["r"]["min_limit"]+5, limits["r"]["max_limit"]-5
    x1, x2 = max(10., xl), min(55., xh)
    if x2-x1 < 12 or rh-rl < 30:
        raise ValueError("软限位内没有足够标定跨度")
    mid = min(rh-15, max(rl+15, number(view_r, "观测角")))
    angle = min(20., mid-rl, rh-mid)
    # Keep the two side samples beyond the open fingertips in the view.
    x3 = min(x2, max(x1, 45.))
    return [(x1, mid), (x2, mid), (x3, mid-angle), (x3, mid+angle)]


def stable_pixel(read, color, check, now, sleep, timeout=5., *, auto_ids=(1, 2, 3, 4, 6)):
    start = last = now()
    frames = []
    while now()-start < timeout:
        check()
        hits = fresh_materials(read(), now(), last)
        if hits:
            last = hits[0]["captured"]
            # Black wheels can be the only visible object between detections.
            # Require an explicit choice of black to use those detections.
            if color == 0:
                choices = [h for h in hits if h["color_id"] in auto_ids]
            else:
                choices = [h for h in hits if h["color_id"] == color]
            if len(choices) != 1 or choices[0].get("stable") is False:
                frames.clear()
            else:
                h = choices[0]
                if frames and (frames[-1][0] != h["color_id"] or last-frames[-1][1] > .35):
                    frames.clear()
                frames.append((h["color_id"], last, h["center_x"], h["center_y"]))
                frames = frames[-5:]
                if len(frames) == 5:
                    uv = tuple(median(axis) for axis in list(zip(*frames))[2:])
                    if max(dist(uv, row[2:]) for row in frames) <= 3.:
                        return h["color_id"], uv
        sleep(.02)
    raise RuntimeError("未找到唯一且连续五帧稳定的物料，检查遮挡和颜色")


# Legacy arm_executor import. Camera observations never use park tolerances.
PARK_R_TOL_DEG = 2.0


def calibrate(arm, color, read, mode, progress):
    poses, limits = arm.poses, arm.poses.limits
    if type(color) is not int or color not in range(7):
        raise ValueError("请选择自动、红、绿或蓝")
    z = checked("z", poses.work_z.get("ground_layer1_z"), limits)
    safe = poses.auto_safe_z
    view = poses.place_view
    # Snapshot the full camera pose and validate it before releasing the block.
    vx, vr, vz = (checked(k, getattr(view, k), limits) for k in "xrz")
    if z >= safe or vz <= z:
        raise ValueError("请先确认一层 Z 低于观测位及安全位")
    points = sample_plan(limits, vr)
    samples = []

    def check():
        arm._check_stop()

    def at(x, r, height, *, camera=False):
        check()
        actual = arm._position()
        # Only the release coordinates are measured inputs to the fit.
        # Camera observations must share the same X, R and Z on every frame.
        tol = (.8, .8, .5) if camera else (.8, 1., .8)
        if any(abs(actual[k]-goal) > limit+1e-9
               for k, goal, limit in zip("xrz", (x, r, height), tol)):
            where = "拍照位" if camera else "采样位"
            raise RuntimeError(f"{where}位置偏差过大 (X={actual['x']:.2f}/{x:.2f}, "
                               f"R={actual['r']:.2f}/{r:.2f}, Z={actual['z']:.2f}/{height:.2f})")
        return actual

    def check_view():
        return at(vx, vr, vz, camera=True)

    try:
        for n, (x, r) in enumerate(points, 1):
            check()
            progress(n, "放料")
            arm.move_z(safe)
            arm.move_xr(x, r, safe)
            arm.move_z(z)
            actual = at(x, r, z)
            arm.gripper_open()
            arm.move_z(safe)
            progress(n, "返回拍照位")
            arm.move_xr(vx, vr, safe)
            arm.move_z(vz)
            check_view()
            arm._sleep(.15)
            check_view()
            progress(n, "采集五帧")
            try:
                mode("material_pickup")
                color, uv = stable_pixel(read, color, check_view, arm._now, arm._sleep)
                check_view()
            finally:
                mode("idle")
            samples.append((actual["x"], actual["r"], *uv))
            check()
            progress(n, "夹回")
            arm.move_z(safe)
            arm.move_xr(x, r, safe)
            arm.move_z(z)
            at(x, r, z)
            arm.gripper_close()
            arm.move_z(safe)
        check()
        return fit_hand_eye(samples, vz)
    except Exception:
        # Never attempt a blind recovery pick or descend following a lost frame.
        arm.stop_issued_axes()
        raise


# The ground and the top of the material have different perspective scales.
# Keep all optical quantities in the P0 image until the final arm inverse.
def _xy(points):
    if not isinstance(points, (list, tuple)) or len(points) != 3:
        raise ValueError("必须同时看到三个圆环")
    pts = []
    for pair in points:
        if not isinstance(pair, (tuple, list)) or len(pair) != 2:
            raise ValueError("圆心坐标格式无效")
        pts.append(complex(number(pair[0], "圆心 U"), number(pair[1], "圆心 V")))
    a, b, c = sorted(pts, key=lambda p: p.real)
    if not a.real < b.real < c.real or abs(c-a) < 1. or abs(2*b-a-c) > .08*abs(c-a):
        raise ValueError("三环左右顺序、间距或共线性异常")
    return a, b, c


def _mean(seq):
    values = list(seq)
    return sum(values)/len(values)


def _sample(row):
    if not isinstance(row, dict):
        raise ValueError("缺少三环扫描记录")
    return ({k: number(row.get(k), k) for k in "xrz"},
            _xy(row.get("centres", row.get("ring_centers_px"))))


def fit_ring_motion_scan(p0, pz=None, pl=None, pr=None, px=None, *, spacing_mm=150., view_pose=None):
    """Fit P0/PZ/PL/PR and optional PX. Rows contain measured x,r,z and centres.

    Accept either the individual rows or a mapping keyed by the pose names.
    view_pose is the commanded reference. Measurements drive the optics.
    """
    if isinstance(p0, dict) and "P0" in p0:
        p0, pz, pl, pr, px = (p0.get(key) for key in ("P0", "PZ", "PL", "PR", "PX"))
    m0, q0 = _sample(p0)
    mz, qz = _sample(pz)
    ml, ql = _sample(pl)
    mr, qr = _sample(pr)
    spacing = number(spacing_mm, "环距")
    if spacing <= 0:
        raise ValueError("环距必须为正")
    ppm = abs(q0[2]-q0[0])/(2*spacing)
    ppm_z = abs(qz[2]-qz[0])/(2*spacing)
    dz = m0["z"]-mz["z"]
    ratio = ppm_z/ppm
    if dz < 25. or ratio <= 1.03:
        raise ValueError(f"Z 高差或缩放不足，实测 ΔZ={dz:.2f} mm，比例={ratio:.4f}")
    height = dz*ppm_z/(ppm_z-ppm)
    if not 150. <= height <= 900.:
        raise ValueError(f"镜头离地高度异常 {height:.2f} mm")
    center = _mean((z-ratio*p)/(1.-ratio) for p, z in zip(q0, qz))
    scale_rms = sqrt(_mean(abs(z-center-ratio*(p-center))**2 for p, z in zip(q0, qz)))/ppm_z
    if scale_rms > 2.5:
        raise ValueError(f"Z 缩放残差过大 {scale_rms:.2f} mm")

    left, right = ml["r"]-m0["r"], mr["r"]-m0["r"]
    def observed(row):
        w = (row[2]-row[0])/(q0[2]-q0[0])
        return degrees(atan2(w.imag, w.real))
    al, ar = observed(ql), observed(qr)
    # A 6 degree command can lose up to 0.8 degrees at either endpoint.
    if (not left < 0 < right or min(-left, right) < 6.-2*.8-1e-9 or al*ar >= 0
            or max(abs(abs(al)+left), abs(abs(ar)-right)) > 2.0+1e-9):
        raise ValueError(f"三环与实测转角不符，图像 {al:.2f}° / {ar:.2f}°，编码器 {left:.2f}° / {right:.2f}°")
    sign = -1 if ar > 0 else 1
    pairs = [(unit(-sign*radians(angle)), row) for angle, row in ((left, ql), (right, qr))]
    pivot = _mean((q-w*p)/(1-w) for w, row in pairs for p, q in zip(q0, row))
    rms = sqrt(_mean(abs((q-pivot)-w*(p-pivot))**2
                     for w, row in pairs for p, q in zip(q0, row)))/ppm
    if rms > 2.5:
        raise ValueError(f"三环旋转残差过大 {rms:.2f} mm")

    on_x, shift = None, None
    measured = dict(P0=m0, PZ=mz, PL=ml, PR=mr, PX=None)
    if px is not None:
        mx, qx = _sample(px)
        measured["PX"] = mx
        dx = mx["x"]-m0["x"]
        d_px = _mean(q-p for p, q in zip(q0, qx))
        shift = abs(d_px)
        on_x = shift >= 5.
        if dx <= 0 or (on_x and abs(shift/dx-ppm)/ppm > .12+1e-9):
            raise ValueError(f"伸臂校验不符，X 变化 {dx:.2f} mm，图像移动 {shift:.2f} px")
    view = m0 if view_pose is None else {k: number(view_pose.get(k), k) for k in "xrz"}
    scan = dict(u_O=pivot.real, v_O=pivot.imag, ppm=ppm, s_r=sign, H_cam_mm=height,
                cx=center.real, cy=center.imag, rot_rms_mm=rms, scale_rms_mm=scale_rms,
                view_pose=view, ring_centers_px=[[q.real, q.imag] for q in q0],
                cam_on_x=on_x, x_shift_px=shift, spacing_mm=spacing, measured=measured)
    if on_x:
        scan["x_shift_dir"] = [d_px.real/shift, d_px.imag/shift]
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
        if (not isinstance(v, (list, tuple)) or len(v) != 2
                or not all(type(x) in (int, float) for x in v)
                or abs(abs(complex(number(v[0], "方向 U"), number(v[1], "方向 V")))-1.) > 1e-6):
            raise ValueError("x_shift_dir 必须为有限二维单位向量")
    a, _, b = _xy(scan.get("ring_centers_px"))
    spacing = number(scan.get("spacing_mm", 150.), "环距")
    if (scan["s_r"] not in (-1, 1) or not .05 < scan["ppm"] < 50
            or not 150 <= scan["H_cam_mm"] <= 900 or not 0 <= scan["rot_rms_mm"] <= 2.5
            or spacing <= 0 or abs(abs(b-a)/scan["ppm"]-2*spacing) > .5):
        raise ValueError("扫描参数、比例或旋转残差无效，请重新扫描")
    return view


def _scan_model(scan, ground, x_mm, r_deg):
    d = ground-complex(scan["u_O"], scan["v_O"])
    length = abs(d)/scan["ppm"]-number(x_mm, "实测 X")
    theta = atan2(d.imag, d.real)-scan["s_r"]*radians(number(r_deg, "实测 R"))
    return HandEye(scan["u_O"], scan["v_O"], length, scan["ppm"], theta, scan["s_r"],
                   scan["view_pose"]["z"], scan["rot_rms_mm"])


def solve_from_scan_and_ring(scan, ring_idx, x_mm, r_deg):
    validate_scan(scan)
    if type(ring_idx) is not int or ring_idx not in (1, 2, 3):
        raise ValueError("请指定 1 至 3 号环")
    return _scan_model(scan, _xy(scan["ring_centers_px"])[ring_idx-1], x_mm, r_deg)


def solve_from_scan_and_drop(scan, top, x_mm, r_deg, height_mm, *,
                             observation="top", effective_height_mm=None):
    """A legacy top point, a material centroid and a floor mark have different depths."""
    validate_scan(scan)
    center = complex(scan["cx"], scan["cy"])
    height, h = scan["H_cam_mm"], number(height_mm, "物料高度")
    if observation == "floor":
        h = 0.
    elif observation == "centroid":
        h_eff = number(28. if effective_height_mm is None else effective_height_mm, "有效质心高度")
        if not 0. < h_eff <= h:
            raise ValueError("有效质心高度应大于零且不超过物料高度")
        h = h_eff
    elif observation != "top" or effective_height_mm is not None:
        raise ValueError("请指定顶面、物料质心或地面基准")
    if (observation != "floor" and h <= 0.) or h >= height:
        raise ValueError("物料高度必须为正且低于镜头")
    pixel = complex(number(top[0], "落点 U"), number(top[1], "落点 V"))
    ground = center+((height-h)/height)*(pixel-center)
    return _scan_model(scan, ground, x_mm, r_deg)


def _checked_view(poses):
    return {k: checked(k, getattr(poses.place_view, k), poses.limits) for k in "xrz"}


def _at(arm, target, *, release=False):
    arm._check_stop()
    actual = arm._position()
    tolerance = (.8, 1., .8) if release else (.8, .8, .5)
    if any(abs(number(actual[k], k)-target[k]) > tol+1e-9 for k, tol in zip("xrz", tolerance)):
        label = "落料位" if release else "拍照位"
        values = ", ".join(f"{k.upper()}={actual[k]:.2f}/{target[k]:.2f}" for k in "xrz")
        raise RuntimeError(f"{label}位置偏差过大 ({values})")
    return actual


def _ring_median(arm, target, read, timeout=4.):
    # The deadline and exposure cutoff both start AFTER the reset reply.
    start = last = arm._now()
    frames = []
    while arm._now()-start < timeout:
        _at(arm, target)
        obs = read() or {}
        now = arm._now()
        stamp = obs.get("captured")
        if isinstance(stamp, (int, float)) and last < stamp <= now and now-stamp < .6:
            if stamp-last > .35:
                frames.clear()
            last = stamp
            if (obs.get("detected") and obs.get("stable") and not obs.get("partial")
                    and obs.get("layer", "rings") == "rings"):
                try:
                    points = _xy(obs.get("centres"))
                except (ValueError, TypeError):
                    frames.clear()
                else:
                    frames.append((points, _at(arm, target)))
                    frames = frames[-3:]
                    if len(frames) == 3:
                        med = [complex(median(v.real for v in col), median(v.imag for v in col))
                               for col in zip(*(pts for pts, _ in frames))]
                        if max(abs(q-mid) for pts, _ in frames for q, mid in zip(pts, med)) <= 3.:
                            pos = {k: median(row[k] for _, row in frames) for k in "xrz"}
                            return dict(pos, centres=[[q.real, q.imag] for q in med])
            else:
                frames.clear()
        arm._sleep(.02)
    raise RuntimeError("三环未连续三帧完整、稳定且新鲜，请检查视野和遮挡")


def scan_rings(arm, read, mode, progress):
    poses = arm.poses
    view = _checked_view(poses)
    x, r, z = (view[k] for k in "xrz")
    gate = poses.limits["z"]["safe"]
    low = max(gate+5., z-45.)
    rot = poses.limits["r"]
    dr = min(10., r-rot["min_limit"]-5., rot["max_limit"]-5.-r)
    dx = min(25., poses.limits["x"]["max_limit"]-10.-x)
    if z-low < 25. or dr < 6.:
        raise ValueError("扫描空间不足，Z 高差需至少 25 mm，左右转角各需至少 6°")
    plan = [("P0", view), ("PZ", dict(view, z=low)), ("PL", dict(view, r=r-dr)),
            ("PR", dict(view, r=r+dr))]
    if dx >= 10.:
        plan.append(("PX", dict(view, x=x+dx)))
    samples = {}
    try:
        arm._check_stop()
        arm.move_z(z)
        arm.gripper_open()
        try:
            for index, (label, target) in enumerate(plan, 1):
                arm._check_stop()
                progress(index, f"{label} · 扫描三环")
                if label != "PZ":
                    if label == "PL":
                        arm.move_z(z)
                    arm.move_xr(target["x"], target["r"], z)
                else:
                    arm.move_z(low)
                _at(arm, target)
                arm._sleep(.12)
                _at(arm, target)
                mode("ring_station")
                samples[label] = _ring_median(arm, target, read)
            arm._check_stop()
            progress(len(plan), "回放置观测位")
            arm.move_xr(x, r, z)
            _at(arm, view)
        except Exception:
            # A synchronous idle request may block. Stop pending motors first.
            arm.stop_issued_axes()
            raise
        finally:
            mode("idle")
        arm._check_stop()
        return fit_ring_motion_scan(samples, view_pose=view)
    except Exception:
        arm.stop_issued_axes()
        raise


def calibrate_single_drop(arm, scan, color, read, mode, progress):
    poses = arm.poses
    if type(color) is not int or color not in range(7):
        raise ValueError("请选择自动或物料颜色")
    view = validate_scan(scan, poses)
    limits, work = poses.limits, poses.work_z
    _checked_view(poses)
    z = checked("z", work.get("ground_layer1_z"), limits)
    safe = checked("z", poses.auto_safe_z, limits)
    if not z < safe or view["z"] < limits["z"]["safe"] or safe < limits["z"]["safe"]:
        raise ValueError("请核对一层 Z、观测高度和旋转安全高度")
    if work.get("ground_layer2_z") is not None:
        height = checked("z", work["ground_layer2_z"], limits)-z
    else:
        height = min(120., max(20., number(poses.height_model.material_height_mm, "物料高度")))
    if not 0 < height < scan["H_cam_mm"]:
        raise ValueError("物料高度与镜头高度不符")
    lo, hi = limits["x"]["min_limit"]+8., limits["x"]["max_limit"]-10.
    if lo > hi:
        raise ValueError("X 行程不足，无法安全落料")
    drop = dict(x=min(max(25., lo), hi), r=view["r"], z=z)
    try:
        arm._check_stop()
        progress(1, "居中落料")
        arm.move_z(safe)
        arm.approach_ring(drop["x"], drop["r"], safe)
        arm.move_z(z)
        actual = _at(arm, drop, release=True)
        arm.gripper_open()
        progress(2, "回放置观测位")
        arm.move_z(safe)
        arm.move_xr(view["x"], view["r"], safe)
        arm.move_z(view["z"])
        _at(arm, view)
        arm._sleep(.15)
        _at(arm, view)
        progress(3, "采集五帧物料质心")
        try:
            mode("material_pickup")
            _, top = stable_pixel(read, color, lambda: _at(arm, view), arm._now, arm._sleep,
                                  auto_ids=(1, 2, 3))
            _at(arm, view)
        finally:
            mode("idle")
        arm._check_stop()
        return solve_from_scan_and_drop(scan, top, actual["x"], actual["r"], height,
                                        observation="centroid", effective_height_mm=poses.material_centroid_mm)
    except Exception:
        arm.stop_issued_axes()
        raise


def fit_three_ring_drop(scan, seed, samples, effective_height_mm=28.):
    from .drop_calibration import fit_three_ring_drop as fit
    return fit(scan, seed, samples, effective_height_mm)


def calibrate_three_ring_drop(arm, scan, color, read, mode, progress, *, read_rings, tray_idx=0):
    from .drop_calibration import calibrate_three_ring_drop as run
    return run(arm, scan, color, read, mode, progress, read_rings=read_rings, tray_idx=tray_idx)


def _binding(scan, ring_model, raw_model):
    import json
    import hashlib
    payload = json.dumps([scan, ring_model, raw_model], allow_nan=False,
                         sort_keys=True, separators=(",", ":")).encode("utf8")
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
    if (any(scan[k] != getattr(model, k) for k in ("u_O", "v_O", "ppm", "s_r"))
            or ("ring_centers_px" in ref and ref["ring_centers_px"] != scan["ring_centers_px"])
            or abs(model.calib_view_z_mm-poses.place_view.z) > 1.e-6):
        raise ValueError("三环扫描与手眼模型不匹配，请完成 02 手眼解算")
    return model


def fine_reference(poses, model, report):
    scan = poses.hand_eye_scan
    raw = asdict(scanned_model(poses))
    return dict(view_pose={k:getattr(poses.place_view, k) for k in "xrz"},
                ring_centers_px=scan["ring_centers_px"], turntable_model=raw,
                fine_binding=_binding(scan, asdict(model), raw), three_ring_drop=report)
