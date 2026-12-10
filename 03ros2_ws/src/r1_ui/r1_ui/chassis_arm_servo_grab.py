"""Unified R1 workflow: Turntable outer-circle alignment -> track-while-descending grab -> onboard 3-slot tray."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
import threading
import time
from typing import Any, Callable
from .turntable_alignment import CircleGate, StopGate, alignment_velocity

Z_ROTATE_SAFE_MIN_MM = 75.0
COLOR_NAMES = {
    0: "任意色",
    1: "红",
    2: "黄",
    3: "蓝",
    4: "绿",
    5: "黑",
    6: "浅蓝",
}
_COLOR_ALIASES = {
    "0": 0, "any": 0, "任意": 0, "任意色": 0,
    "1": 1, "red": 1, "r": 1, "红": 1, "红色": 1,
    "2": 2, "yellow": 2, "y": 2, "黄": 2, "黄色": 2,
    "3": 3, "blue": 3, "b": 3, "蓝": 3, "蓝色": 3,
    "4": 4, "green": 4, "g": 4, "绿": 4, "绿色": 4,
    "5": 5, "black": 5, "k": 5, "黑": 5, "黑色": 5,
    "6": 6, "light_blue": 6, "lightblue": 6, "cyan": 6, "lb": 6, "浅蓝": 6, "浅蓝色": 6,
}

_OBS_BETA = 0.22
_OBS_JUMP_PX = 80.0
_OBS_DECAY_PX = 8.0
_OBS_MAX_VEL_PX_S = 1500.0
_X_SOFT_MARGIN_MM = 1.5
_X_LIMIT_LOOKAHEAD_S = 0.16


def is_below_turntable_center(
    u: float,
    v: float,
    cx_tt: float,
    cy_tt: float,
    radius_px: float,
    *,
    min_dv_px: float = 20.0,
    half_width_px: float = 420.0,
    max_radius_ratio: float = 1.15,
) -> bool:
    """Return True iff pixel (u, v) lies inside the catch window below turntable center."""
    if not all(math.isfinite(val) for val in (u, v, cx_tt, cy_tt, radius_px)):
        return False
    du = float(u) - float(cx_tt)
    dv = float(v) - float(cy_tt)
    if dv < float(min_dv_px):
        return False
    if float(half_width_px) > 0.0 and abs(du) > float(half_width_px):
        return False
    if float(radius_px) > 20.0 and float(max_radius_ratio) > 0.0:
        if math.hypot(du, dv) > float(radius_px) * float(max_radius_ratio):
            return False
    return True


def solve_below_center_xr(
    u: float,
    v: float,
    *,
    obs_x_mm: float,
    obs_r_deg: float,
    target_u: float,
    target_v: float,
    px_per_mm_u: float,
    px_per_mm_v: float,
    polar_l0_mm: float,
    sign_x: float,
    sign_r: float,
    x_min_mm: float,
    x_max_mm: float,
    r_min_deg: float,
    r_max_deg: float,
) -> tuple[float, float, bool, str]:
    """Solve real-time polar arm (X_mm, R_deg) from image pixel (u, v) relative to observation pose."""
    du = float(u) - float(target_u)
    dv = float(v) - float(target_v)
    dr_mm = float(sign_x) * (dv / max(float(px_per_mm_v), 1e-6))
    dt_mm = float(sign_r) * (du / max(float(px_per_mm_u), 1e-6))
    r_t = (float(polar_l0_mm) + float(obs_x_mm)) + dr_mm
    if not math.isfinite(r_t) or r_t <= 5.0:
        return 0.0, round(float(obs_r_deg), 2), False, "target_behind_pivot"
    x_target = round(math.hypot(r_t, dt_mm) - float(polar_l0_mm), 2)
    r_target = round(float(obs_r_deg) + math.degrees(math.atan2(dt_mm, r_t)), 2)
    if x_target < float(x_min_mm) or x_target > float(x_max_mm):
        return x_target, r_target, False, "x_out_of_range"
    if r_target < float(r_min_deg) or r_target > float(r_max_deg):
        return x_target, r_target, False, "r_out_of_range"
    return x_target, r_target, True, "ok"


def resolve_color_id(value: Any) -> int:
    """Resolve integer id, slug, or Chinese color name to 0..6."""
    if isinstance(value, bool):
        raise ValueError(f"invalid color: {value!r}")
    if isinstance(value, (int, float)):
        cid = int(value)
        if cid in COLOR_NAMES:
            return cid
        raise ValueError(f"unsupported color_id: {cid}")
    key = str(value or "").strip().lower().replace("-", "_").replace(" ", "_")
    if key in _COLOR_ALIASES:
        return _COLOR_ALIASES[key]
    raise ValueError(f"unsupported color: {value!r}")


def _color_label(color_id: int) -> str:
    return COLOR_NAMES.get(int(color_id), str(color_id))


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(value)))


def _wrap_deg(angle: float) -> float:
    """Normalize angle difference into [-180, 180) degrees."""
    return (float(angle) + 180.0) % 360.0 - 180.0


def _slew_step(cur: float, target: float, accel: float, v_max: float, dt: float) -> float:
    """Advance velocity command toward target with acceleration/deceleration slew limit."""
    step = max(1e-3, float(accel)) * _clamp(dt, 0.005, 0.15)
    if abs(target) < abs(cur) or (target * cur) < 0.0:
        step *= 1.5
    nxt = min(target, cur + step) if cur < target else max(target, cur - step)
    nxt = _clamp(nxt, -v_max, v_max)
    if abs(target) < 0.05 and abs(nxt) < 0.5:
        return 0.0
    return nxt


def _taper_by_fence(v_des: float, disp_mm: float, limit_mm: float, soft_margin_mm: float) -> float:
    """Smoothly taper outbound chassis velocity near ±limit_mm while always allowing return."""
    lim = max(1.0, float(limit_mm))
    margin = _clamp(soft_margin_mm, 1.0, lim)
    if v_des > 0.0:
        rem = lim - disp_mm
        if rem <= 0.0:
            return 0.0
        if rem < margin:
            return v_des * (rem / margin)
    elif v_des < 0.0:
        rem = lim + disp_mm
        if rem <= 0.0:
            return 0.0
        if rem < margin:
            return v_des * (rem / margin)
    return v_des


@dataclass
class ChassisArmServoConfig:
    """Unified config: turntable align -> chassis+X visual servo grab -> onboard rotary tray."""

    # Heights & poses (R stays locked during alignment, tracking & descent)
    safe_z_mm: float = 150.0
    blind_z_mm: float = 85.0
    grab_z_mm: float = 50.88
    observe_x_mm: float = 0.0
    observe_r_deg: float = 70.0
    observe_z_mm: float = 150.0
    use_observe_pose: bool = True
    start_x_mm: float = 38.0
    start_r_deg: float = 0.0
    start_z_mm: float = 150.0
    move_to_start_pose: bool = False

    # Stage 1: Turntable outer-circle coarse alignment
    align_turntable_first: bool = True
    turntable_use_auto_ref: bool = False
    turntable_ref_taught: bool = False
    turntable_slot_ratio: float = 0.80
    turntable_ref_u: float = 960.0
    turntable_ref_v: float = 280.0
    align_tol_px: float = 45.0
    # ── 视觉对圆（独立动作 align_circle）─────────────────────
    align_view_x_mm: float = 5.0       # 先把 X 收到这里让相机看到完整圆盘
    align_ref_u: float = 960.0         # 圆心应对准的画面像素
    align_ref_v: float = 540.0
    align_circle_tol_px: float = 25.0
    align_circle_steps: int = 1      # 底盘补偿次数（1=一次到位）
    align_circle_step_mm: float = 8.0
    align_circle_settle_s: float = 1.20
    align_calibrate: bool = True      # 现场标定底盘->像素映射
    align_cal_probe_mm: float = 20.0  # 标定探测距离
    # 底盘命令(0°,90°两轴) → 圆心像素的实测雅可比：J=[[a,b],[c,d]]，单位 px/mm
    # 2026-12-09 实测（转盘位，20mm 步长，圆心抖动 1.2px）：
    #   0°  20mm → Δ(+284.0,  -6.0)px ；90° 20mm → Δ( -14.9, +60.4)px
    # 抓取前用盘心把 X 调到参考位（相机随臂动，动 X 即让相机对准盘面）
    # 记忆停位：转盘每次停的位置固定，学到过就直接放行（省掉停稳确认时间）
    align_jac_a: float = 14.20
    align_jac_b: float = -0.745
    align_jac_c: float = -0.30
    align_jac_d: float = 3.02
    align_max_move_mm: float = 120.0   # 单次补偿距离上限（安全）
    align_px_per_mm: float = 5.0      # 仅作无雅可比时的兜底比例
    align_x_step_mm: float = 12.0     # X 每次伸出的步长
    align_x_stable_frames: int = 3    # 连续几次吻合的检出才算稳定
    align_hold_s: float = 0.4
    align_timeout_s: float = 8.0
    kp_align_xy: float = 0.22
    align_max_vel_mm_s: float = 20.0
    align_fence_mm: float = 30.0
    # 如果盘心已经在参考位这个容差内，就整段跳过对圆（省 ~3s）。0 = 不跳过。
    # 比赛要「停转后 4s 内抓完」时必须打开，让对圆落在停转窗口之外。
    align_skip_tol_px: float = 0.0
    # 更强的时间预算手段：车自上次对圆成功后位移不超过 tol 且在 age 秒内，直接跳过对圆。
    # tol=0 关闭。
    align_skip_move_tol_mm: float = 5.0
    align_skip_age_s: float = 300.0

    # 阶段 1a：搜圆。定位把车送到取料位后，圆盘可能在视野里、可能只露出一小段弧、
    # 也可能完全不在视野里。判据是「看得够不够清楚」，不清楚就动底盘去找：
    #   search_arc_min_deg —— 可见弧太短时圆拟合是病态的（半径/圆心互相抵消），
    #                         所以要求弧长足够才认为“看清了”
    #   search_conf_min    —— 置信度门槛
    #   search_radius_*_px —— 期望半径区间（0 = 不限）；命中区间才算认对盘子
    search_enabled: bool = True
    search_arc_min_deg: float = 120.0
    search_conf_min: float = 0.66
    search_radius_min_px: float = 0.0
    search_radius_max_px: float = 0.0
    search_eval_timeout_s: float = 2.0
    search_step_mm: float = 15.0
    search_max_steps: int = 5
    search_settle_s: float = 0.5
    search_vel_mm_s: float = 15.0
    # 车体坐标系下的搜圆方向（0=前, 90=左, 180=后, 270=右）。
    # 搜圆就是**朝转盘方向靠过去找**：定位把车送偏了、圆盘不在视野或只露一小段
    # 弧时，沿这个方向挪一步再看。
    #
    # 270°（车体 -y）是 2026-12-08 实测出来的，别凭直觉改：
    #   走 90°(+y) 15mm -> 检测半径 -14.5px、白盘面积 1.13%->0.06%  = 更远
    #   走 270°(-y) 15mm -> 检测半径 +19.2px、白盘面积 1.15%->4.22% = 更近
    search_dir_deg: float = 270.0
    # 连续多少帧“看得清”才认为找到（单帧侥幸通过会导致搜圆被跳过、随后对位超时）
    search_confirm_frames: int = 5
    # 对位过程中连续这么久拿不到有效圆盘，就再挪一步去找
    align_lost_s: float = 3.0

    # Stage 2 (New default): 观测位锁定转盘圆心后，仅对圆心下方色块实时解算 (X, R) 并按抓料Z直接下抓
    below_center_grab_mode: bool = True
    below_min_dv_px: float = 20.0
    below_half_width_px: float = 800.0
    below_max_radius_ratio: float = 1.15
    # 现场标定值（观测位处 = 7.29 px/mm）。默认值取现场值，避免“默认一套、实车另一套”。
    px_per_mm_u: float = 7.29
    px_per_mm_v: float = 7.29
    polar_l0_mm: float = 110.0
    # below_sign_x: 圆心下方解算模式专用的 V->X 径向符号。
    # 追踪模式 sign_x=-1（下压时目标 V 增大 -> X 反向）在解算中的物理含义相反：
    # 物料在夹爪中心下方 (dv>0) 意味着目标更远，臂应外伸，dr_mm 应为正。
    # 默认 -1.0 维持旧行为，实际标定时需根据 px_per_mm 调整为 +1.0
    below_sign_x: float = 1.0
    sign_r: float = 1.0
    r_min_deg: float = -180.0
    r_max_deg: float = 360.0
    still_px: float = 8.0
    still_dwell_s: float = 0.25
    below_wait_timeout_s: float = 20.0
    grab_all_count: int = 3
    return_to_observe_after_place: bool = True

    # 机械臂像素->(X,R) 实测雅可比（2026-12-08 在观测位 X=0/R=70/Z=150 探测得）：
    #   X 只管上下：dv/dX = +5.77 px/mm（X 增大 -> 物料在画面里往下走）
    #   R 只管左右：du/dR = -10.53 px/°（R 增大 -> 物料往左走）
    # 用实测映射代替解析式（polar_l0/px_per_mm/sign 那套没标定过，落点必然偏）。
    use_arm_jacobian: bool = True
    arm_jac_du_dx: float = -0.03
    arm_jac_dv_dx: float = 5.77
    arm_jac_du_dr: float = -10.53
    arm_jac_dv_dr: float = 1.34
    arm_servo_tol_px: float = 30.0
    arm_servo_max_iters: int = 4
    arm_servo_max_step_mm: float = 40.0
    arm_servo_max_step_deg: float = 45.0
    # 跟踪式抓取：转盘还在转的时候臂就跟着目标走，停稳瞬间只剩“下压+合爪”，
    # 这是「停转后 4s 内抓完」的关键。
    track_while_moving: bool = True
    # 判定“转盘停了”的目标速度阈值（px/s）与确认时长（s）。
    # 阈值按参考方案取 25px/s：太小会把检测抖动当运动，永远判不到“停”。
    stop_speed_px_s: float = 25.0
    # 停机判定的“位移判据”：stop_window_s 内物料位移 < stop_disp_px 就认停稳。
    # 比“速度<=X px/s”快得多：转盘减速尾巴上速度在 10~20px/s 徘徊，
    # 按速度判要多等半秒，等判完转盘可能又转起来了。
    stop_window_s: float = 0.30
    stop_disp_px: float = 6.0
    stop_confirm_s: float = 0.12
    # 残差超过这个值才动臂（避免抖动式微调）
    track_tol_px: float = 40.0
    # ── 单帧确认抓取（相机随臂动，不做持续跟踪、不解算极坐标）──────────
    # 链路：臂到固定观测位 → 帧间测速判断转盘停稳 → 单帧量一次目标偏差
    #       → 偏差在窗口内直接下压，超出就做一次雅可比修正再下压。
    confirm_grab_mode: bool = True
    # 帧间测速：≥ motion 连续 moving_frames 帧算“转过”；≤ stop_speed 连续 stop_frames 帧算“停稳”
    motion_speed_px_s: float = 30.0
    moving_frames_required: int = 2
    stop_frames_required: int = 3
    # 必须先在画面里看到转盘真的转过，才允许判“停稳”：
    # 如果进入等待时它已经静止，就无从知道它停了多久、还能停多久，抓取窗口没有依据。
    require_motion_first: bool = True
    # 启动时转盘可能本来就是停的：等这么久还不见运动就认它停稳，别死等
    motion_first_grace_s: float = 3.0
    # 帧间隔合法区间（超出就重建测速基线）
    frame_interval_min_s: float = 0.02
    frame_interval_max_s: float = 0.25
    # 帧间同一个颜色的最大位移，超过认为不是同一个物料
    confirm_match_max_px: float = 400.0
    # 测速基线时长：用这段时间内首尾两帧算平均速度，抖动被摊平（逐帧差分会骗人）
    speed_window_s: float = 0.12
    # 单帧确认：偏差不超过这个值就直接抓（约 8mm @7.29px/mm）
    confirm_tol_px: float = 60.0
    # 偏差超出窗口时做修正。一次修正受单步限幅约束，偏差大时要迭代几次才能收敛。
    one_shot_correct: bool = True
    confirm_max_correct_iters: int = 4
    # ── 边转边跟（track-while-moving）────────────────────────────
    # 转盘还在转的时候就让臂跟着物料走，等它一停下，臂已经在料正上方，
    # 直接下压（不必等停下来再花 2~3 秒做修正，那时料已经被转走了）。
    track_confirm_mode: bool = False   # 单帧确认链路的边转边跟（独立开关）
    # ── 提前量预测（lead）───────────────────────────────────────
    # 转盘上的料在动：量两帧算出像素速度，直接把臂瞄向“料 predict_lead_s 秒后
    # 会到的地方”。臂走过去正好 0.4 秒左右，料也刚好到那儿——不用跟踪，
    # 停下那一刻臂就已经在料上方。
    predict_enabled: bool = True
    grab_while_moving: bool = False   # 只在允许抓运动目标时才做预测（等停链路下用不到）
    predict_lead_s: float = 0.45
    # ── 圆心检测 ────────────────────────────────────────────────
    # 到观测位后先检测转盘圆心（外圆拟合），用来核对物料确实在盘上、
    # 并给"一步到位"提供参照。检测不到就跳过，不影响抓取。
    circle_detect_enabled: bool = True
    circle_detect_timeout_s: float = 2.0
    circle_conf_min: float = 0.45
    track_confirm_tol_px: float = 45.0  # 偏差超过它才跟一步
    track_step_mm: float = 6.0          # 单步 X 限幅
    track_step_deg: float = 5.0         # 单步 R 限幅
    # ── 自适应雅可比 ─────────────────────────────────────────────
    # 臂动作→像素变化的比例会随相机/夹爪机械变化而失效。抓取前现场探测两次
    # （X 走一小步、R 转一小步，看物料像素怎么动），把映射系数实测出来，
    # 不再依赖几个月前标定的常数。
    auto_jacobian: bool = False   # 默认关；实车开（抓取前现场实测映射系数）
    # ── 物料扫描 ─────────────────────────────────────────────
    # 转盘每次停的位置不同，物料可能不在观测位视野里。观测位看不到料时，
    # 让 R 轴按步长左右扫几个位置，找到料再进入伺服修正。
    r_scan_enabled: bool = True
    r_scan_step_deg: float = 25.0
    r_scan_max_steps: int = 6
    r_scan_settle_s: float = 0.45
    jac_probe_dx_mm: float = 8.0
    jac_probe_dr_deg: float = 8.0
    jac_probe_settle_s: float = 0.35
    # 等目标停稳的总超时
    confirm_wait_timeout_s: float = 40.0
    # 下压到位后先停稳再合爪：加速度高时臂到目标会抖一下，抖动期间合爪会夹空
    close_settle_s: float = 0.30
    # ── 转盘在“下压途中”又开始转的防护 ─────────────────────────────
    # A: 真正下压前再读一帧确认；超窗就放弃这次下压、重新等停
    pre_descent_tol_px: float = 70.0
    pre_descent_retries: int = 2
    verify_wait_s: float = 0.15
    # 偏差已经很小（<= 这个值）时跳过 A 复检，省一次取帧等待。0 = 永远不跳。
    fast_verify_skip_px: float = 30.0
    # ── R 轴惯性处理 ────────────────────────────────────────────────
    # 旋转轴惯性大，指令到位后还会再滑一下。到位后要等它真正停稳，
    # 停稳后若仍偏离目标超过 tol 就补一次 R 修正。
    settle_eps_deg: float = 0.15       # 相邻两次读数变化小于它算“没在动”
    settle_stable_s: float = 0.12      # 连续这么久没动才算停稳
    settle_tol_deg: float = 0.80       # 停稳后偏离目标超过它就要补正
    settle_timeout_s: float = 1.20
    # R 轴两段式到位：大角度先高速到“目标前 r_creep_deg 度”，最后一小段用低速
    # 小加速度贴近。这样既快又不会因为惯性冲过头来回摆（实测全程高速会回摆 1.3°）。
    r_creep_deg: float = 0.0   # 默认关；实车开 8（前段高速 + 末段 8° 低速贴近）
    r_creep_speed_deg_s: float = 55.0
    r_creep_accel_deg_s2: float = 110.0
    # ── R 轴速度模式 P 环 ──────────────────────────────────────────
    # 位置模式是“梯形曲线末尾硬停”，惯性会让轴到位后再滑一下；改用速度模式做
    # P 控制，接近目标时速度自然收敛，不存在硬停，因此不会有惯性回摆。
    use_r_velocity_servo: bool = False
    r_servo_kp: float = 8.0            # 1/s：v_des = kp * 角度误差
    r_servo_vmax_deg_s: float = 200.0
    r_servo_amax_deg_s2: float = 600.0
    r_servo_tol_deg: float = 0.40
    r_servo_stop_deg_s: float = 6.0
    r_servo_timeout_s: float = 4.0
    # 刹车曲线：v <= margin * sqrt(2 * a_brake * |误差|)。纯 P 控制不知道刹车距离，
    # 到点才降速必然冲过头（实测冲 15°）。
    r_servo_abrake_deg_s2: float = 350.0
    r_servo_brake_margin: float = 0.65
    # 速度模式在 R 轴上有 ~17°/s 的硬上限（实测饱和），所以只用于“最后一段精确贴近”，
    # 大角度仍然用位置模式走。超过这个角度就走位置模式。
    r_servo_max_move_deg: float = 12.0
    # ── 主动阻尼（electronic damping）─────────────────────────────
    # 位置模式末尾是硬停，会激起臂的欠阻尼摆动（实测 1.4s 不衰减）。到位后立刻
    # 用速度模式跑一个 PD 环：v = kp*误差 - kd*实际速度，主动反向施力把摆压下去。
    # 这样高速档（350/900）也能用，不必为了不摆而牺牲速度。
    r_damp_enabled: bool = False
    r_damp_kp: float = 6.0             # 1/s
    r_damp_kd: float = 0.05            # s
    r_damp_vmax_deg_s: float = 17.0    # 速度模式硬上限
    r_damp_time_s: float = 0.45
    r_damp_tol_deg: float = 0.12
    r_damp_min_deg: float = 20.0      # 只有单次摆动超过这个角度才做主动阻尼
    # ── Posicast（位置指令版输入整形）──────────────────────────────
    # 大角度摆动分两步：先到“目标前 r_posicast_short_deg 度”，停 r_posicast_delay_s
    # （半振荡周期，实测 0.22s ≈ 2.3Hz 的半周期），再补完最后一段。
    # 第二步的冲量抵消第一步硬停激起的振动。实测 350/900 下摆幅 2.14° → 0.07°，
    # 落点还更准（219.67 → 220.00），速度保持高速档。
    r_posicast_enabled: bool = False
    r_posicast_short_deg: float = 30.0
    r_posicast_delay_s: float = 0.22
    r_posicast_min_deg: float = 60.0   # 只有单次摆动超过这个角度才用
    # B: 下压途中检查点（Z 先到 check 位，再确认一次；动了就中止抬回）
    #    实测 z>=130 时视觉仍能稳定跟踪目标，z<125 会跳到别的物料上。
    descent_check_z_mm: float = 130.0
    descent_abort_tol_px: float = 80.0
    # 物料尺寸过滤：正常物料在这个半径带里；被推倒/侧躺或误检的小圆要排除，
    # 否则会被当成目标白等停稳、下压到一半又中止。
    target_radius_min_px: float = 0.0
    target_radius_max_px: float = 5000.0

    lead_grab_enabled: bool = True
    lead_grab_time_s: float = 0.75      # 从发令到夹住的总延迟（走位+下压）
    lead_grab_window_px: float = 45.0   # 预测落点与夹爪中心的允许偏差
    lead_grab_max_wait_s: float = 25.0
    # X 顶到行程端时自动“把车退一点再试”。相机不是广角，退多了转盘弧长会不够，
    # 所以每次只退一小步、可分多次。
    x_sat_shift_deg: float = 90.0
    x_sat_shift_mm: float = 20.0
    x_sat_max_retries: int = 3
    # 单次 R 换向超过这个角度就先单独转 R 再走 X/Z（避免 R 轴堵转超时）。0=关闭。
    big_move_r_deg: float = 0.0   # 默认关；实车开 60（大角度先单独转 R，避免堵转超时）

    # Stage 2 (Legacy tracking mode): 圆盘圆心对位稳定后锁死底盘，抓取全部交给机械臂。
    # 底盘在追踪/下压期间继续爬行会让臂对准的目标漂走，抓空或撞盘。
    # 关掉本项即回到旧的「底盘 + X 轴同时伺服」行为。
    freeze_chassis_after_align: bool = True
    # 锁定底盘后等待物料进入抓取窗口的上限（0 = 不设上限）。超时以显式故障停下，
    # 而不是一直停在那里等。
    freeze_lock_timeout_s: float = 20.0

    # Calibrated gripper center pixel (target UV)
    target_u: float = 960.0
    target_v: float = 540.0

    # Vision target selection & lock gates
    deadband_px: float = 12.0
    lock_tol_u_px: float = 22.0
    lock_tol_v_px: float = 22.0
    lock_hold_s: float = 0.15
    require_stable: bool = False
    vision_timeout_s: float = 0.35
    search_timeout_s: float = 15.0
    vision_alpha: float = 0.75

    # Chassis lateral strafe vy (image U error)
    kp_vy: float = 0.22
    kd_vy: float = 0.02
    sign_vy: float = -1.0
    max_vy_mm_s: float = 100.0
    accel_vy_mm_s2: float = 360.0

    # Arm X velocity mode op=27 (image V error)
    kp_x: float = 0.30
    kd_x: float = 0.02
    sign_x: float = -1.0
    max_x_vel_mm_s: float = 65.0
    x_accel: int = 450
    x_min_mm: float = 2.0
    x_max_mm: float = 76.0

    # Chassis longitudinal vx assist (image V error)
    use_chassis_vx: bool = True
    kp_vx: float = 0.08
    sign_vx: float = -1.0
    max_vx_mm_s: float = 50.0
    accel_vx_mm_s2: float = 240.0

    # OPS yaw hold & body-frame geofence
    use_ops_fence: bool = True
    require_ops: bool = False
    kp_yaw: float = 1.8
    yaw_deadband_deg: float = 0.6
    max_yaw_deg_s: float = 25.0
    fence_x_mm: float = 80.0
    fence_y_mm: float = 130.0
    fence_soft_margin_mm: float = 20.0

    # Descent / gripper / onboard 3-slot tray placement
    z_speed: int = 1100
    z_accel: int = 400
    descent_timeout_s: float = 6.0
    grip_speed: int = 3000
    close_wait_s: float = 0.45
    open_wait_s: float = 0.35
    open_timeout_s: float = 2.0    # 开爪到位轮询上限（夹爪行程长时要等得住）
    place_in_tray: bool = True
    tray_x_mm: float = 20.0
    tray_r_deg: float = -85.0
    tray_place_z_mm: float = 65.0
    tray_pose_taught: bool = False
    tray_slot: int = 0
    auto_next_slot: bool = True
    tray_speed: int = 500
    tray_settle_s: float = 0.55
    # 夹住后抬升到的高度（0 = 用 safe_z）。托盘投放位比 safe_z 低，抬到中间高度
    # 就能省掉"抬到顶再降下来"的往返行程。
    post_grab_lift_z_mm: float = 0.0
    # 入盘时把"摆到托盘位"和"降到投放高度"合成一次联动（省一次指令往返）。
    merge_tray_approach: bool = False
    # 放完盘后立刻把托盘预转到下一个槽位：一是视觉上能看到“进下一槽”，
    # 二是把这次转动挪出「停转后 4s」窗口。
    pre_rotate_next_slot: bool = False
    loop_dt_s: float = 0.03

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class _Observer2D:
    """2D Alpha-Beta pixel observer for velocity feed-forward."""

    def __init__(self) -> None:
        self.uv: tuple[float, float] | None = None
        self.vel: tuple[float, float] = (0.0, 0.0)
        self.last_mono: float = float("-inf")

    def reset(self) -> None:
        self.uv = None
        self.vel = (0.0, 0.0)
        self.last_mono = float("-inf")

    def update(
        self, cx: float, cy: float, vision_mono: float, alpha_base: float, max_age_s: float,
    ) -> tuple[float, float, float, float]:
        dt_raw = vision_mono - self.last_mono
        if dt_raw <= 0.0 and self.uv is not None:
            return (*self.uv, *self.vel)
        if self.uv is None or dt_raw > max_age_s:
            self.uv = (cx, cy)
            self.vel = (0.0, 0.0)
            self.last_mono = vision_mono
            return (cx, cy, 0.0, 0.0)

        dt = _clamp(dt_raw, 0.01, 0.25)
        self.last_mono = vision_mono
        u_hat, v_hat = self.uv
        vu_hat, vv_hat = self.vel
        u_pred = u_hat + vu_hat * dt
        v_pred = v_hat + vv_hat * dt
        ru = cx - u_pred
        rv = cy - v_pred
        res_norm = math.hypot(ru, rv)
        if res_norm > _OBS_JUMP_PX:
            alpha = max(alpha_base, 0.85)
            u_next = u_pred + alpha * ru
            v_next = v_pred + alpha * rv
            vu_next, vv_next = 0.0, 0.0
        else:
            u_next = u_pred + alpha_base * ru
            v_next = v_pred + alpha_base * rv
            vu_next = vu_hat + (_OBS_BETA / dt) * ru
            vv_next = vv_hat + (_OBS_BETA / dt) * rv
            if res_norm < _OBS_DECAY_PX:
                vu_next *= 0.85
                vv_next *= 0.85
        vu_next = _clamp(vu_next, -_OBS_MAX_VEL_PX_S, _OBS_MAX_VEL_PX_S)
        vv_next = _clamp(vv_next, -_OBS_MAX_VEL_PX_S, _OBS_MAX_VEL_PX_S)
        self.uv = (u_next, v_next)
        self.vel = (vu_next, vv_next)
        return (u_next, v_next, vu_next, vv_next)


class ChassisArmServoRunner:
    """Unified thread-safe workflow: turntable align -> chassis+X servo grab -> onboard tray."""

    _FLOAT_FIELDS = (
        "safe_z_mm", "blind_z_mm", "grab_z_mm",
        "observe_x_mm", "observe_r_deg", "observe_z_mm",
        "start_x_mm", "start_r_deg", "start_z_mm",
        "turntable_slot_ratio", "turntable_ref_u", "turntable_ref_v",
        "align_tol_px", "align_hold_s", "align_timeout_s", "kp_align_xy", "align_max_vel_mm_s", "align_fence_mm",
        "align_view_x_mm", "align_ref_u", "align_ref_v", "align_circle_tol_px", "align_circle_step_mm", "align_circle_settle_s", "align_cal_probe_mm", "align_x_step_mm", "align_px_per_mm",
        "align_skip_tol_px", "align_skip_move_tol_mm", "align_skip_age_s",
        "search_arc_min_deg", "search_conf_min", "search_radius_min_px", "search_radius_max_px",
        "search_eval_timeout_s", "search_step_mm", "search_settle_s", "search_vel_mm_s", "search_dir_deg",
        "align_lost_s",
        "below_min_dv_px", "below_half_width_px", "below_max_radius_ratio",
        "px_per_mm_u", "px_per_mm_v", "polar_l0_mm", "below_sign_x", "sign_r", "r_min_deg", "r_max_deg",
        "still_px", "still_dwell_s", "below_wait_timeout_s",
        "arm_jac_du_dx", "arm_jac_dv_dx", "arm_jac_du_dr", "arm_jac_dv_dr",
        "jac_probe_dx_mm", "jac_probe_dr_deg", "jac_probe_settle_s",
        "track_confirm_tol_px", "track_step_mm", "track_step_deg", "predict_lead_s",
        "circle_detect_timeout_s", "circle_conf_min",
        "r_scan_step_deg", "r_scan_settle_s",
        "arm_servo_tol_px", "arm_servo_max_step_mm", "arm_servo_max_step_deg",
        "stop_speed_px_s", "stop_window_s", "stop_disp_px", "stop_confirm_s", "track_tol_px",
        "motion_speed_px_s", "frame_interval_min_s", "frame_interval_max_s",
        "confirm_match_max_px", "confirm_tol_px", "confirm_wait_timeout_s",
        "speed_window_s",
        "pre_descent_tol_px", "verify_wait_s", "descent_check_z_mm", "descent_abort_tol_px",
        "fast_verify_skip_px", "settle_eps_deg", "settle_stable_s", "settle_tol_deg", "settle_timeout_s",
        "r_creep_deg", "r_creep_speed_deg_s", "r_creep_accel_deg_s2",
        "r_servo_kp", "r_servo_vmax_deg_s", "r_servo_amax_deg_s2", "r_servo_tol_deg",
        "r_servo_stop_deg_s", "r_servo_timeout_s",
        "r_servo_abrake_deg_s2", "r_servo_brake_margin", "r_servo_max_move_deg",
        "r_damp_kp", "r_damp_kd", "r_damp_vmax_deg_s", "r_damp_time_s", "r_damp_tol_deg",
        "r_damp_min_deg",
        "r_posicast_short_deg", "r_posicast_delay_s", "r_posicast_min_deg",
        "target_radius_min_px", "target_radius_max_px",
        "x_sat_shift_deg", "x_sat_shift_mm",
        "lead_grab_time_s", "lead_grab_window_px", "lead_grab_max_wait_s", "big_move_r_deg",
        "freeze_lock_timeout_s",
        "target_u", "target_v",
        "deadband_px", "lock_tol_u_px", "lock_tol_v_px", "lock_hold_s",
        "vision_timeout_s", "search_timeout_s", "vision_alpha",
        "kp_vy", "kd_vy", "sign_vy", "max_vy_mm_s", "accel_vy_mm_s2",
        "kp_x", "kd_x", "sign_x", "max_x_vel_mm_s", "x_min_mm", "x_max_mm",
        "kp_vx", "sign_vx", "max_vx_mm_s", "accel_vx_mm_s2",
        "kp_yaw", "yaw_deadband_deg", "max_yaw_deg_s",
        "fence_x_mm", "fence_y_mm", "fence_soft_margin_mm",
        "descent_timeout_s", "close_wait_s", "open_wait_s", "open_timeout_s", "close_settle_s",
        "tray_x_mm", "tray_r_deg", "tray_place_z_mm", "tray_settle_s", "loop_dt_s",
        "post_grab_lift_z_mm",
    )
    _INT_FIELDS = ("x_accel", "z_speed", "z_accel", "grip_speed", "tray_slot", "tray_speed", "grab_all_count",
                   "search_max_steps", "search_confirm_frames", "arm_servo_max_iters",
                   "x_sat_max_retries", "moving_frames_required", "stop_frames_required",
                   "pre_descent_retries", "confirm_max_correct_iters")
    _BOOL_FIELDS = (
        "use_observe_pose", "move_to_start_pose", "align_turntable_first", "turntable_use_auto_ref", "align_calibrate",
        "turntable_ref_taught", "search_enabled", "use_arm_jacobian", "track_while_moving",
        "confirm_grab_mode", "require_motion_first", "one_shot_correct",
        "lead_grab_enabled",
        "require_stable", "use_chassis_vx", "use_ops_fence", "require_ops",
        "below_center_grab_mode", "return_to_observe_after_place", "freeze_chassis_after_align",
        "place_in_tray", "tray_pose_taught", "auto_next_slot", "pre_rotate_next_slot",
        "merge_tray_approach", "use_r_velocity_servo", "r_damp_enabled", "r_posicast_enabled", "auto_jacobian", "r_scan_enabled", "track_confirm_mode", "predict_enabled", "grab_while_moving", "circle_detect_enabled",
    )

    def __init__(
        self,
        *,
        read_arm_state: Callable[[], dict],
        read_gripper_state: Callable[[], dict],
        is_estop: Callable[[], bool],
        read_materials: Callable[[], tuple[list[dict], float | None]],
        read_turntable: Callable[[], tuple[dict | None, float | None]],
        read_odom_pose: Callable[[], tuple[float, float, float] | None],
        set_vision_mode: Callable[[str, bool], None],
        set_motion_enabled: Callable[[bool], tuple[bool, str]],
        publish_cmd_vel: Callable[[float, float, float], None],
        send_arm_cmd: Callable[[dict], Any],
        move_axis: Callable[[int, float, int, int, float, float, threading.Event], float],
        move_xzr: Callable[
            [float, float, float, int, int, int, int, int, int, threading.Event],
            tuple[float, float, float],
        ],
        move_gripper: Callable[[str, int], None],
        rotate_tray_slot: Callable[[int, int], None],
        stop_arm_axes: Callable[[], None],
        read_chassis_stopped=None,
        read_arm_tuning: Callable[[], dict[str, dict[str, float]]] | None = None,
        sleep_fn: Callable[[float], None] = time.sleep,
        now_fn: Callable[[], float] = time.monotonic,
        log_fn: Callable[[str], None] | None = None,
    ) -> None:
        self._read_arm_state = read_arm_state
        self._read_gripper_state = read_gripper_state
        self._is_estop = is_estop
        self._read_materials = read_materials
        self._read_turntable = read_turntable
        self._read_odom_pose = read_odom_pose
        self._set_vision_mode = set_vision_mode
        self._set_motion_enabled = set_motion_enabled
        self._publish_cmd_vel = publish_cmd_vel
        self._send_arm_cmd = send_arm_cmd
        self._move_axis = move_axis
        self._move_xzr = move_xzr
        self._move_gripper = move_gripper
        self._rotate_tray_slot = rotate_tray_slot
        self._stop_arm_axes = stop_arm_axes
        self._read_chassis_stopped = read_chassis_stopped
        self._read_arm_tuning = read_arm_tuning
        self._sleep = sleep_fn
        self._now = now_fn
        self._log = log_fn or (lambda _msg: None)

        self._lock = threading.RLock()
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None

        self.config = ChassisArmServoConfig()
        self._active = False
        self._mode = "full_grab"
        self._state = "idle"
        self._reason = ""
        self._detail = "转盘对圆 → 边追边抓 → 车载入盘待命"
        self._color_id = 4
        self._active_slot = 0
        self._batch_index = 0
        self._batch_total = 1
        self._grabbed_count = 0
        self._last_result: dict[str, Any] | None = None
        # 上一次对圆成功时的 OPS 位姿与时间：车没动过就可以直接跳过对圆，省 ~2s
        self._last_align_pose: tuple[float, float, float] | None = None
        self._last_align_at: float = float("-inf")
        # 上一次锁到的转盘圆心：车没动过就可以直接复用，省掉重新认圆的 1~1.5s
        self._last_circle: tuple[float, float, float] | None = None
        self._live: dict[str, Any] = self._empty_live()

    @staticmethod
    def _empty_live() -> dict[str, Any]:
        return {
            "tt_detected": False,
            "tt_radius_px": None,
            "tt_center_u_px": None,
            "tt_center_v_px": None,
            "tt_err_u_px": None,
            "tt_err_v_px": None,
            "solved_x_mm": None,
            "solved_r_deg": None,
            "solved_in_bounds": False,
            "solved_reason": "",
            "still_progress": 0.0,
            "err_u_px": None,
            "err_v_px": None,
            "vx_mm_s": 0.0,
            "vy_mm_s": 0.0,
            "wz_deg_s": 0.0,
            "x_vel_mm_s": 0.0,
            "cur_z_mm": None,
            "cur_x_mm": None,
            "ops_active": False,
            "dx_mm": 0.0,
            "dy_mm": 0.0,
            "dyaw_deg": 0.0,
            "lock_progress": 0.0,
            "blind_phase": False,
            "target_visible": False,
        }

    def is_active(self) -> bool:
        with self._lock:
            return bool(self._active or (self._thread is not None and self._thread.is_alive()))

    def _arm_tuning_snapshot(self) -> dict[str, dict[str, float]]:
        if self._read_arm_tuning is None:
            return {}
        try:
            tuning = self._read_arm_tuning() or {}
        except Exception:
            return {}
        out: dict[str, dict[str, float]] = {}
        for ax in ("0", "1", "2"):
            entry = tuning.get(ax) or tuning.get(int(ax)) or {}
            item: dict[str, float] = {}
            if entry.get("speed_mm_s") is not None:
                item["speed_mm_s"] = round(float(entry["speed_mm_s"]), 1)
            if entry.get("accel_mm_s2") is not None:
                item["accel_mm_s2"] = round(float(entry["accel_mm_s2"]), 1)
            if item:
                out[ax] = item
        return out

    def _axis_speed_accel(self, axis: int, default_speed_0p1: int, default_accel: int) -> tuple[int, int]:
        spd_0p1 = int(default_speed_0p1)
        acc = int(default_accel)
        if self._read_arm_tuning is not None:
            try:
                tuning = self._read_arm_tuning() or {}
            except Exception:
                tuning = {}
            entry = tuning.get(str(axis)) or tuning.get(axis) or {}
            raw_spd = entry.get("speed_mm_s")
            if raw_spd is not None:
                val = float(raw_spd)
                if math.isfinite(val) and val > 0.0:
                    spd_0p1 = int(round(val * 10.0))
            raw_acc = entry.get("accel_mm_s2")
            if raw_acc is not None:
                val = float(raw_acc)
                if math.isfinite(val) and val > 0.0:
                    acc = int(round(val))
        return max(1, min(32767, spd_0p1)), max(1, min(65535, acc))

    def _move_xzr_tuned(self, x: float, z: float, r: float, cfg: ChassisArmServoConfig) -> tuple[float, float, float]:
        z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
        x_spd, x_acc = self._axis_speed_accel(1, int(round(cfg.max_x_vel_mm_s * 10.0)), cfg.x_accel)
        r_spd, r_acc = self._axis_speed_accel(2, 750, 110)
        arm = self._read_arm_state() or {}
        cur_r = float((arm.get("2") or arm.get(2) or {}).get("pos") or 0.0)
        cur_x = float((arm.get("1") or arm.get(1) or {}).get("pos") or 0.0)
        cur_z = float((arm.get("0") or arm.get(0) or {}).get("pos") or 0.0)
        # 大角度换向时先单独把 R 转到位，再走 X/Z；而且 R 本身也要分段：
        # 下位机对单条指令有运动超时，一次摆 170°（抓取位 ~50° → 托盘位 220°）
        # 会被判 TIMEOUT 并锁存，只能断电清。
        delta_r = _wrap_deg(r - cur_r)
        # Posicast：大角度分两步走，靠第二步抵消第一步硬停激起的振动
        if (cfg.r_posicast_enabled and abs(delta_r) > max(cfg.r_posicast_min_deg,
                                                          cfg.r_posicast_short_deg)):
            stage_r = r - math.copysign(cfg.r_posicast_short_deg, delta_r)
            self._move_xzr(x, z, stage_r, x_spd, x_acc, z_spd, z_acc, r_spd, r_acc, self._cancel)
            self._sleep_cancelable(cfg.r_posicast_delay_s)
            return self._move_xzr(x, z, r, x_spd, x_acc, z_spd, z_acc, r_spd, r_acc, self._cancel)
        if cfg.big_move_r_deg > 0.0 and abs(delta_r) > cfg.big_move_r_deg:
            steps = int(math.ceil(abs(delta_r) / cfg.big_move_r_deg))
            for i in range(1, steps + 1):
                self._check_cancel()
                self._move_xzr(cur_x, cur_z, cur_r + delta_r * i / steps,
                               x_spd, x_acc, z_spd, z_acc, r_spd, r_acc, self._cancel)
                self._sleep_cancelable(0.12)
            self._sleep_cancelable(0.15)
        # R 轴两段式到位：前段高速，最后 r_creep_deg 度低速贴近，避免惯性回摆
        creep = float(cfg.r_creep_deg)
        if creep > 0.0 and abs(delta_r) > creep * 1.5:
            pre_r = r - math.copysign(creep, delta_r)
            self._move_xzr(cur_x, cur_z, pre_r,
                           x_spd, x_acc, z_spd, z_acc, r_spd, r_acc, self._cancel)
            self._move_xzr(x, z, r, x_spd, x_acc, z_spd, z_acc,
                           max(1, int(round(cfg.r_creep_speed_deg_s * 10.0))),
                           max(1, int(round(cfg.r_creep_accel_deg_s2))),
                           self._cancel)
            return (x, z, r)
        result = self._move_xzr(x, z, r, x_spd, x_acc, z_spd, z_acc, r_spd, r_acc, self._cancel)
        return result

    def status(self) -> dict[str, Any]:
        tuning = self._arm_tuning_snapshot()
        with self._lock:
            return {
                "active": self._active,
                "mode": self._mode,
                "state": self._state,
                "reason": self._reason,
                "detail": self._detail,
                "color_id": self._color_id,
                "tray_slot": self.config.tray_slot,
                "active_slot": self._active_slot,
                "batch_index": self._batch_index,
                "batch_total": self._batch_total,
                "grabbed_count": self._grabbed_count,
                "config": self.config.to_dict(),
                "arm_tuning": tuning,
                "live": dict(self._live),
                "last_result": dict(self._last_result) if self._last_result else None,
            }

    def configure(self, **kwargs: Any) -> dict[str, Any]:
        with self._lock:
            cfg = self.config
            for key in self._FLOAT_FIELDS:
                if key in kwargs and kwargs[key] is not None:
                    val = float(kwargs[key])
                    if not math.isfinite(val):
                        raise ValueError(f"{key} must be finite")
                    if key in ("sign_vy", "sign_x", "sign_vx", "sign_r", "below_sign_x"):
                        val = -1.0 if val < 0.0 else 1.0
                    setattr(cfg, key, val)
            for key in self._INT_FIELDS:
                if key in kwargs and kwargs[key] is not None:
                    setattr(cfg, key, int(kwargs[key]))
            for key in self._BOOL_FIELDS:
                if key in kwargs and kwargs[key] is not None:
                    setattr(cfg, key, bool(kwargs[key]))

            cfg.safe_z_mm = max(Z_ROTATE_SAFE_MIN_MM, cfg.safe_z_mm)
            cfg.observe_x_mm = _clamp(cfg.observe_x_mm, 0.0, 250.0)
            cfg.observe_r_deg = _clamp(cfg.observe_r_deg, -180.0, 360.0)
            cfg.observe_z_mm = _clamp(cfg.observe_z_mm, Z_ROTATE_SAFE_MIN_MM, 260.0)
            cfg.start_z_mm = max(Z_ROTATE_SAFE_MIN_MM, cfg.start_z_mm)
            cfg.grab_z_mm = _clamp(cfg.grab_z_mm, 0.0, cfg.safe_z_mm)
            cfg.blind_z_mm = _clamp(cfg.blind_z_mm, cfg.grab_z_mm, cfg.safe_z_mm)
            cfg.turntable_slot_ratio = _clamp(cfg.turntable_slot_ratio, 0.2, 1.2)
            cfg.align_tol_px = _clamp(cfg.align_tol_px, 5.0, 250.0)
            cfg.align_hold_s = _clamp(cfg.align_hold_s, 0.05, 2.0)
            cfg.align_timeout_s = _clamp(cfg.align_timeout_s, 1.0, 30.0)
            cfg.kp_align_xy = max(0.0, cfg.kp_align_xy)
            cfg.align_max_vel_mm_s = max(1.0, cfg.align_max_vel_mm_s)
            cfg.align_fence_mm = _clamp(cfg.align_fence_mm, 20.0, 1000.0)
            cfg.align_skip_tol_px = _clamp(cfg.align_skip_tol_px, 0.0, 200.0)
            cfg.align_skip_move_tol_mm = _clamp(cfg.align_skip_move_tol_mm, 0.0, 200.0)
            cfg.align_skip_age_s = _clamp(cfg.align_skip_age_s, 0.0, 3600.0)
            cfg.search_arc_min_deg = _clamp(cfg.search_arc_min_deg, 30.0, 360.0)
            cfg.search_conf_min = _clamp(cfg.search_conf_min, 0.0, 1.0)
            cfg.search_radius_min_px = _clamp(cfg.search_radius_min_px, 0.0, 4000.0)
            cfg.search_radius_max_px = _clamp(cfg.search_radius_max_px, 0.0, 4000.0)
            if cfg.search_radius_max_px > 0.0 and cfg.search_radius_min_px >= cfg.search_radius_max_px:
                cfg.search_radius_max_px = cfg.search_radius_min_px + 1.0
            cfg.search_eval_timeout_s = _clamp(cfg.search_eval_timeout_s, 0.2, 10.0)
            cfg.search_step_mm = _clamp(cfg.search_step_mm, 3.0, 80.0)
            cfg.search_settle_s = _clamp(cfg.search_settle_s, 0.0, 3.0)
            cfg.search_vel_mm_s = _clamp(cfg.search_vel_mm_s, 5.0, 80.0)
            cfg.search_max_steps = max(0, min(20, int(cfg.search_max_steps)))
            cfg.search_confirm_frames = max(1, min(60, int(cfg.search_confirm_frames)))
            cfg.align_lost_s = _clamp(cfg.align_lost_s, 0.5, 30.0)
            cfg.arm_servo_tol_px = _clamp(cfg.arm_servo_tol_px, 5.0, 200.0)
            cfg.arm_servo_max_iters = max(1, min(8, int(cfg.arm_servo_max_iters)))
            cfg.arm_servo_max_step_mm = _clamp(cfg.arm_servo_max_step_mm, 5.0, 76.0)
            cfg.arm_servo_max_step_deg = _clamp(cfg.arm_servo_max_step_deg, 2.0, 120.0)
            cfg.stop_speed_px_s = _clamp(cfg.stop_speed_px_s, 1.0, 300.0)
            cfg.stop_confirm_s = _clamp(cfg.stop_confirm_s, 0.0, 1.0)
            cfg.track_tol_px = _clamp(cfg.track_tol_px, 5.0, 200.0)
            cfg.x_sat_shift_deg = _clamp(cfg.x_sat_shift_deg, -180.0, 360.0)
            cfg.x_sat_shift_mm = _clamp(cfg.x_sat_shift_mm, 0.0, 60.0)
            cfg.x_sat_max_retries = max(0, min(6, int(cfg.x_sat_max_retries)))
            cfg.lead_grab_time_s = _clamp(cfg.lead_grab_time_s, 0.1, 3.0)
            cfg.lead_grab_window_px = _clamp(cfg.lead_grab_window_px, 5.0, 200.0)
            cfg.motion_speed_px_s = _clamp(cfg.motion_speed_px_s, 1.0, 500.0)
            cfg.stop_speed_px_s = _clamp(cfg.stop_speed_px_s, 1.0, 300.0)
            cfg.frame_interval_min_s = _clamp(cfg.frame_interval_min_s, 0.005, 0.5)
            cfg.frame_interval_max_s = _clamp(cfg.frame_interval_max_s, 0.02, 2.0)
            cfg.confirm_match_max_px = _clamp(cfg.confirm_match_max_px, 20.0, 2000.0)
            cfg.confirm_tol_px = _clamp(cfg.confirm_tol_px, 5.0, 300.0)
            cfg.confirm_wait_timeout_s = _clamp(cfg.confirm_wait_timeout_s, 3.0, 300.0)
            cfg.speed_window_s = _clamp(cfg.speed_window_s, 0.03, 1.0)
            cfg.moving_frames_required = max(1, min(20, int(cfg.moving_frames_required)))
            cfg.stop_frames_required = max(1, min(20, int(cfg.stop_frames_required)))
            cfg.close_settle_s = _clamp(cfg.close_settle_s, 0.0, 3.0)
            cfg.open_timeout_s = _clamp(cfg.open_timeout_s, 0.2, 10.0)
            cfg.pre_descent_tol_px = _clamp(cfg.pre_descent_tol_px, 10.0, 300.0)
            cfg.verify_wait_s = _clamp(cfg.verify_wait_s, 0.05, 2.0)
            cfg.fast_verify_skip_px = _clamp(cfg.fast_verify_skip_px, 0.0, 300.0)
            cfg.settle_eps_deg = _clamp(cfg.settle_eps_deg, 0.02, 5.0)
            cfg.settle_stable_s = _clamp(cfg.settle_stable_s, 0.02, 1.0)
            cfg.settle_tol_deg = _clamp(cfg.settle_tol_deg, 0.1, 20.0)
            cfg.settle_timeout_s = _clamp(cfg.settle_timeout_s, 0.2, 5.0)
            cfg.r_creep_deg = _clamp(cfg.r_creep_deg, 0.0, 60.0)
            cfg.r_creep_speed_deg_s = _clamp(cfg.r_creep_speed_deg_s, 5.0, 400.0)
            cfg.r_creep_accel_deg_s2 = _clamp(cfg.r_creep_accel_deg_s2, 10.0, 2000.0)
            cfg.r_servo_kp = _clamp(cfg.r_servo_kp, 0.5, 60.0)
            cfg.r_servo_vmax_deg_s = _clamp(cfg.r_servo_vmax_deg_s, 10.0, 600.0)
            cfg.r_servo_amax_deg_s2 = _clamp(cfg.r_servo_amax_deg_s2, 20.0, 4000.0)
            cfg.r_servo_tol_deg = _clamp(cfg.r_servo_tol_deg, 0.05, 10.0)
            cfg.r_servo_stop_deg_s = _clamp(cfg.r_servo_stop_deg_s, 0.5, 60.0)
            cfg.r_servo_timeout_s = _clamp(cfg.r_servo_timeout_s, 0.3, 20.0)
            cfg.r_servo_abrake_deg_s2 = _clamp(cfg.r_servo_abrake_deg_s2, 20.0, 4000.0)
            cfg.r_servo_brake_margin = _clamp(cfg.r_servo_brake_margin, 0.2, 1.0)
            cfg.r_servo_max_move_deg = _clamp(cfg.r_servo_max_move_deg, 0.0, 90.0)
            cfg.r_damp_kp = _clamp(cfg.r_damp_kp, 0.5, 60.0)
            cfg.r_damp_kd = _clamp(cfg.r_damp_kd, 0.0, 0.5)
            cfg.r_damp_vmax_deg_s = _clamp(cfg.r_damp_vmax_deg_s, 1.0, 60.0)
            cfg.r_damp_time_s = _clamp(cfg.r_damp_time_s, 0.05, 3.0)
            cfg.r_damp_tol_deg = _clamp(cfg.r_damp_tol_deg, 0.02, 5.0)
            cfg.r_damp_min_deg = _clamp(cfg.r_damp_min_deg, 0.0, 180.0)
            cfg.r_posicast_short_deg = _clamp(cfg.r_posicast_short_deg, 0.0, 90.0)
            cfg.r_posicast_delay_s = _clamp(cfg.r_posicast_delay_s, 0.0, 1.0)
            cfg.r_posicast_min_deg = _clamp(cfg.r_posicast_min_deg, 0.0, 180.0)
            cfg.descent_check_z_mm = _clamp(cfg.descent_check_z_mm, 0.0, 200.0)
            cfg.descent_abort_tol_px = _clamp(cfg.descent_abort_tol_px, 10.0, 400.0)
            cfg.target_radius_min_px = _clamp(cfg.target_radius_min_px, 0.0, 2000.0)
            cfg.target_radius_max_px = _clamp(cfg.target_radius_max_px, 50.0, 5000.0)
            cfg.lead_grab_max_wait_s = _clamp(cfg.lead_grab_max_wait_s, 3.0, 120.0)
            cfg.below_min_dv_px = max(0.0, cfg.below_min_dv_px)
            cfg.below_half_width_px = max(0.0, cfg.below_half_width_px)
            cfg.below_max_radius_ratio = max(0.0, cfg.below_max_radius_ratio)
            cfg.px_per_mm_u = max(0.1, cfg.px_per_mm_u)
            cfg.px_per_mm_v = max(0.1, cfg.px_per_mm_v)
            cfg.polar_l0_mm = max(10.0, cfg.polar_l0_mm)
            cfg.r_min_deg = _clamp(cfg.r_min_deg, -360.0, 360.0)
            cfg.r_max_deg = _clamp(cfg.r_max_deg, cfg.r_min_deg + 5.0, 360.0)
            cfg.still_px = max(0.5, cfg.still_px)
            cfg.still_dwell_s = _clamp(cfg.still_dwell_s, 0.02, 5.0)
            cfg.below_wait_timeout_s = max(0.0, cfg.below_wait_timeout_s)
            cfg.grab_all_count = max(1, min(6, cfg.grab_all_count))
            cfg.freeze_lock_timeout_s = _clamp(cfg.freeze_lock_timeout_s, 0.0, 120.0)
            cfg.deadband_px = _clamp(cfg.deadband_px, 0.0, 100.0)
            cfg.lock_tol_u_px = _clamp(cfg.lock_tol_u_px, 2.0, 150.0)
            cfg.lock_tol_v_px = _clamp(cfg.lock_tol_v_px, 2.0, 150.0)
            cfg.lock_hold_s = _clamp(cfg.lock_hold_s, 0.02, 2.0)
            cfg.vision_timeout_s = _clamp(cfg.vision_timeout_s, 0.1, 2.0)
            cfg.search_timeout_s = _clamp(cfg.search_timeout_s, 1.0, 60.0)
            cfg.vision_alpha = _clamp(cfg.vision_alpha, 0.1, 1.0)
            cfg.kp_vy = max(0.0, cfg.kp_vy)
            cfg.kd_vy = max(0.0, cfg.kd_vy)
            cfg.kp_x = max(0.0, cfg.kp_x)
            cfg.kd_x = max(0.0, cfg.kd_x)
            cfg.kp_vx = max(0.0, cfg.kp_vx)
            cfg.kp_yaw = max(0.0, cfg.kp_yaw)
            cfg.max_vy_mm_s = max(1.0, cfg.max_vy_mm_s)
            cfg.accel_vy_mm_s2 = max(1.0, cfg.accel_vy_mm_s2)
            cfg.max_x_vel_mm_s = max(1.0, cfg.max_x_vel_mm_s)
            cfg.x_accel = max(1, min(65535, cfg.x_accel))
            cfg.x_min_mm = _clamp(cfg.x_min_mm, 0.0, 240.0)
            cfg.x_max_mm = _clamp(cfg.x_max_mm, cfg.x_min_mm + 5.0, 250.0)
            cfg.max_vx_mm_s = max(0.0, cfg.max_vx_mm_s)
            cfg.accel_vx_mm_s2 = max(1.0, cfg.accel_vx_mm_s2)
            cfg.yaw_deadband_deg = _clamp(cfg.yaw_deadband_deg, 0.0, 10.0)
            cfg.max_yaw_deg_s = max(1.0, cfg.max_yaw_deg_s)
            cfg.fence_x_mm = _clamp(cfg.fence_x_mm, 5.0, 500.0)
            cfg.fence_y_mm = _clamp(cfg.fence_y_mm, 5.0, 500.0)
            cfg.fence_soft_margin_mm = _clamp(cfg.fence_soft_margin_mm, 1.0, 200.0)
            cfg.z_speed = max(1, min(32767, cfg.z_speed))
            cfg.z_accel = max(1, min(65535, cfg.z_accel))
            cfg.descent_timeout_s = _clamp(cfg.descent_timeout_s, 1.0, 20.0)
            cfg.grip_speed = max(0, min(4095, cfg.grip_speed))
            cfg.close_wait_s = _clamp(cfg.close_wait_s, 0.05, 3.0)
            cfg.open_wait_s = _clamp(cfg.open_wait_s, 0.05, 3.0)
            cfg.tray_slot = max(0, min(2, cfg.tray_slot))
            cfg.tray_speed = max(0, min(4095, cfg.tray_speed))
            cfg.tray_settle_s = _clamp(cfg.tray_settle_s, 0.1, 3.0)
            cfg.loop_dt_s = _clamp(cfg.loop_dt_s, 0.015, 0.10)
            return self.status()

    def _require_homed_axes(self, arm_map: dict, axes: tuple[str, ...]) -> None:
        for ax in axes:
            info = arm_map.get(ax) or arm_map.get(int(ax)) or {}
            if not info or not info.get("homed"):
                raise RuntimeError(f"axis_{ax}_not_homed")

    def teach_observe_pose(self, arm_map: dict | None = None) -> dict[str, Any]:
        with self._lock:
            if self.is_active():
                raise RuntimeError("chassis_arm_servo_running")
            arm = arm_map if arm_map is not None else (self._read_arm_state() or {})
            self._require_homed_axes(arm, ("0", "1", "2"))
            z_pos = float((arm.get("0") or arm.get(0))["pos"])
            x_pos = float((arm.get("1") or arm.get(1))["pos"])
            r_pos = float((arm.get("2") or arm.get(2))["pos"])
            self.config.observe_x_mm = round(x_pos, 2)
            self.config.observe_r_deg = round(r_pos, 2)
            self.config.observe_z_mm = round(max(Z_ROTATE_SAFE_MIN_MM, z_pos), 2)
            self.config.use_observe_pose = True
            self._detail = (
                f"已记当前为观测对圆位 X={self.config.observe_x_mm:.2f}mm, "
                f"R={self.config.observe_r_deg:.2f}°, Z={self.config.observe_z_mm:.2f}mm"
            )
            self._log(self._detail)
            return self.status()

    def teach_start_pose(self, arm_map: dict | None = None) -> dict[str, Any]:
        with self._lock:
            if self.is_active():
                raise RuntimeError("chassis_arm_servo_running")
            arm = arm_map if arm_map is not None else (self._read_arm_state() or {})
            self._require_homed_axes(arm, ("0", "1", "2"))
            z_pos = float((arm.get("0") or arm.get(0))["pos"])
            x_pos = float((arm.get("1") or arm.get(1))["pos"])
            r_pos = float((arm.get("2") or arm.get(2))["pos"])
            self.config.start_x_mm = round(x_pos, 2)
            self.config.start_r_deg = round(r_pos, 2)
            self.config.start_z_mm = round(max(Z_ROTATE_SAFE_MIN_MM, z_pos), 2)
            self.config.move_to_start_pose = True
            self._detail = (
                f"已记当前为追踪起点 X={self.config.start_x_mm:.2f}mm, "
                f"R={self.config.start_r_deg:.2f}°, Z={self.config.start_z_mm:.2f}mm"
            )
            self._log(self._detail)
            return self.status()

    def teach_tray_pose(self, arm_map: dict | None = None) -> dict[str, Any]:
        with self._lock:
            if self.is_active():
                raise RuntimeError("chassis_arm_servo_running")
            arm = arm_map if arm_map is not None else (self._read_arm_state() or {})
            self._require_homed_axes(arm, ("0", "1", "2"))
            z_pos = float((arm.get("0") or arm.get(0))["pos"])
            x_pos = float((arm.get("1") or arm.get(1))["pos"])
            r_pos = float((arm.get("2") or arm.get(2))["pos"])
            self.config.tray_x_mm = round(x_pos, 2)
            self.config.tray_r_deg = round(r_pos, 2)
            self.config.tray_place_z_mm = round(z_pos, 2)
            self.config.tray_pose_taught = True
            self._detail = (
                f"已记当前为装盘位 X={self.config.tray_x_mm:.2f}mm, "
                f"R={self.config.tray_r_deg:.2f}°, Z={self.config.tray_place_z_mm:.2f}mm"
            )
            self._log(self._detail)
            return self.status()

    def teach_grab_z(self, arm_map: dict | None = None) -> dict[str, Any]:
        with self._lock:
            if self.is_active():
                raise RuntimeError("chassis_arm_servo_running")
            arm = arm_map if arm_map is not None else (self._read_arm_state() or {})
            self._require_homed_axes(arm, ("0",))
            z_pos = float((arm.get("0") or arm.get(0))["pos"])
            self.config.grab_z_mm = round(z_pos, 2)
            self._detail = f"已记录抓料高度 Z={self.config.grab_z_mm:.2f}mm"
            self._log(self._detail)
            return self.status()

    def teach_target_uv(self, materials: list[dict], rx_at: float | None, color_id: int = 0) -> dict[str, Any]:
        with self._lock:
            if self.is_active():
                raise RuntimeError("chassis_arm_servo_running")
            now = self._now()
            if rx_at is None or (now - rx_at) > 1.2:
                raise RuntimeError("视觉检测已超时，请先切到「物料识别」确认看见色块")
            cid = max(0, min(6, int(color_id)))
            hits = [
                m for m in (materials or [])
                if (cid == 0 and int(m.get("color_id") or 0) in (1, 2, 3, 4, 5, 6))
                or int(m.get("color_id") or 0) == cid
            ]
            if not hits:
                raise RuntimeError("当前视野没有匹配色块，请把物料正对放在夹爪圆环正下方后抬升Z轴再点校准")
            hit = max(hits, key=lambda m: float(m.get("area_px") or 0.0))
            tu = round(float(hit["center_x"]), 1)
            tv = round(float(hit["center_y"]), 1)
            self.config.target_u = tu
            self.config.target_v = tv
            self._detail = f"已校准夹爪中心UV = ({tu}, {tv})"
            self._log(self._detail)
            return self.status()

    def teach_turntable_ref(self, tt: dict | None, rx_at: float | None) -> dict[str, Any]:
        with self._lock:
            if self.is_active():
                raise RuntimeError("chassis_arm_servo_running")
            now = self._now()
            if rx_at is None or (now - rx_at) > 0.25 or not tt or not tt.get("detected") or not tt.get("stable"):
                raise RuntimeError("请先切到「转盘外圆」模式并确认已稳定检出转盘外圆")
            ru = round(float(tt["center_x_px"]), 1)
            rv = round(float(tt["center_y_px"]), 1)
            self.config.turntable_ref_u = ru
            self.config.turntable_ref_v = rv
            self.config.turntable_use_auto_ref = False
            self.config.turntable_ref_taught = True
            self._detail = f"已记录圆盘基准像素 ({ru}, {rv})，并切换为使用实测基准"
            self._log(self._detail)
            return self.status()

    def _set_state(self, **updates: Any) -> None:
        with self._lock:
            for key in ("active", "mode", "state", "reason", "detail", "last_result"):
                if key in updates:
                    setattr(self, f"_{key}", updates[key])
            if "live" in updates and isinstance(updates["live"], dict):
                self._live = dict(updates["live"])

    def _check_cancel(self) -> None:
        if self._cancel.is_set():
            raise RuntimeError("user_stop")
        if self._is_estop():
            raise RuntimeError("emergency_stop")

    def _sleep_cancelable(self, seconds: float) -> None:
        end = self._now() + max(0.0, float(seconds))
        while self._now() < end:
            self._check_cancel()
            rem = end - self._now()
            self._sleep(min(0.04, max(0.005, rem)))

    def _precheck(self, mode: str, place_in_tray: bool) -> ChassisArmServoConfig:
        if self._is_estop():
            raise RuntimeError("emergency_stop")
        if (mode == "align_only" or (mode in ("full_grab", "grab_all") and self.config.align_turntable_first)) and (
                self.config.turntable_use_auto_ref or not self.config.turntable_ref_taught):
            raise RuntimeError("请先在正确停靠位置记录圆盘基准")
        arm = self._read_arm_state() or {}
        for ax in ("0", "1", "2"):
            info = arm.get(ax) or arm.get(int(ax)) or {}
            if not info or info.get("state_name") != "READY" or not info.get("homed"):
                raise RuntimeError(f"axis_{ax}_not_ready")
            if info.get("fault") or info.get("bus_faulted") or info.get("motion_blocked"):
                raise RuntimeError(f"axis_{ax}_fault")
        if mode == "grab_all" or (mode in ("full_grab", "preview_tray") and place_in_tray):
            if not self.config.tray_pose_taught:
                raise RuntimeError("请先示教装盘位（将机械臂移到车载托盘落料处后点击「记当前为装盘位(X/R/Z)」）")
        if mode in ("full_grab", "grab_all"):
            grp = self._read_gripper_state() or {}
            if int(grp.get("err_status") or 0) != 0:
                raise RuntimeError(f"gripper_err_{grp.get('err_status')}")
        if mode not in ("go_observe", "preview_tray", "solve_preview", "align_circle") and self.config.require_ops and self._read_odom_pose() is None:
            raise RuntimeError("ops_odom_unavailable")
        with self._lock:
            if self.is_active():
                raise RuntimeError("chassis_arm_servo_running")
            return ChassisArmServoConfig(**asdict(self.config))

    def start_go_observe(self) -> dict[str, Any]:
        with self._lock:
            cfg = self._precheck("go_observe", False)
            obs_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.observe_z_mm)
            self._cancel.clear()
            self._active = True
            self._mode = "go_observe"
            self._state = "go_observe"
            self._reason = ""
            self._detail = (
                f"移动至观测对圆位 X={cfg.observe_x_mm:.1f}mm "
                f"R={cfg.observe_r_deg:.1f}° Z={obs_z:.1f}mm"
            )
            th = threading.Thread(
                target=self._run_go_observe,
                args=(cfg,),
                daemon=True,
                name="chassis_arm_servo_go_observe",
            )
            self._thread = th
            th.start()
        return self.status()

    def _run_go_observe(self, cfg: ChassisArmServoConfig) -> None:
        try:
            obs_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.observe_z_mm)
            x_arr, z_arr, r_arr = self._move_xzr_tuned(cfg.observe_x_mm, obs_z, cfg.observe_r_deg, cfg)
            self._open_for_observation(cfg)
            self._set_state(
                active=False,
                state="done",
                reason="go_observe_ok",
                detail=f"已到位观测对圆位 X={x_arr:.1f}mm R={r_arr:.1f}° Z={z_arr:.1f}mm",
            )
        except Exception as exc:
            try:
                self._stop_arm_axes()
            except Exception:
                pass
            reason = str(exc)
            stopped = reason in ("user_stop", "emergency_stop")
            self._set_state(
                active=False,
                state="idle" if stopped else "blocked",
                reason=reason,
                detail=f"前往观测位终止: {reason}",
            )

    def start_preview_tray(self, slot: int | None = None) -> dict[str, Any]:
        with self._lock:
            use_slot = self.config.tray_slot if slot is None else max(0, min(2, int(slot)))
            cfg = self._precheck("preview_tray", True)
            self._cancel.clear()
            self._active = True
            self._mode = "preview_tray"
            self._state = "preview_tray"
            self._reason = ""
            self._active_slot = use_slot
            self._detail = f"安全高度试移至槽位 {use_slot} 装盘上方 (Z={cfg.safe_z_mm:.1f}mm)"
            th = threading.Thread(
                target=self._run_preview_tray,
                args=(cfg, use_slot),
                daemon=True,
                name="chassis_arm_servo_preview_tray",
            )
            self._thread = th
            th.start()
        return self.status()

    def _run_preview_tray(self, cfg: ChassisArmServoConfig, slot: int) -> None:
        try:
            t_tray = self._now()
            try:
                self._rotate_tray_slot(int(slot), int(cfg.tray_speed))
            except TypeError:
                self._rotate_tray_slot(int(slot))
            x_arr, z_arr, r_arr = self._move_xzr_tuned(cfg.tray_x_mm, cfg.safe_z_mm, cfg.tray_r_deg, cfg)
            rem = cfg.tray_settle_s - (self._now() - t_tray)
            if rem > 0.0:
                self._sleep_cancelable(rem)
            self._set_state(
                active=False,
                state="done",
                reason="preview_tray_ok",
                detail=f"已悬停在槽位 {slot} 上方 X={x_arr:.1f}mm R={r_arr:.1f}° Z={z_arr:.1f}mm（未下降）",
            )
        except Exception as exc:
            try:
                self._stop_arm_axes()
            except Exception:
                pass
            reason = str(exc)
            stopped = reason in ("user_stop", "emergency_stop")
            self._set_state(
                active=False,
                state="idle" if stopped else "blocked",
                reason=reason,
                detail=f"试移终止: {reason}",
            )

    def start(
        self,
        *,
        mode: str = "full_grab",
        color: Any = 4,
        tray_slot: int | None = None,
        place_in_tray: bool | None = None,
        grab_count: int | None = None,
        colors: list[Any] | None = None,
        **overrides: Any,
    ) -> dict[str, Any]:
        mode_norm = str(mode or "full_grab").strip().lower()
        if mode_norm == "track_grab":
            mode_norm = "full_grab"
        if mode_norm not in ("full_grab", "grab_all", "align_only", "align_circle", "move_test", "track_only", "solve_preview"):
            raise ValueError(f"unsupported mode: {mode!r}")
        cid = 0 if str(color) == "0" else resolve_color_id(color)
        with self._lock:
            if overrides:
                self.configure(**overrides)
            if place_in_tray is not None:
                self.config.place_in_tray = bool(place_in_tray)
            if tray_slot is not None:
                self.config.tray_slot = max(0, min(2, int(tray_slot)))
            if grab_count is not None:
                self.config.grab_all_count = max(1, min(6, int(grab_count)))
            cfg = self._precheck(mode_norm, self.config.place_in_tray)
            use_slot = cfg.tray_slot
            if mode_norm == "grab_all" and colors:
                color_seq = [0 if str(c) == "0" else resolve_color_id(c) for c in list(colors)[:6]]
                total_count = len(color_seq)
            elif mode_norm == "grab_all":
                total_count = cfg.grab_all_count
                color_seq = [cid] * total_count
            else:
                total_count = 1
                color_seq = [cid]
            self._cancel.clear()
            self._active = True
            self._mode = mode_norm
            self._state = "preparing"
            self._reason = ""
            self._color_id = color_seq[0]
            self._active_slot = use_slot
            self._batch_index = 1 if mode_norm == "grab_all" else 0
            self._batch_total = total_count
            self._grabbed_count = 0
            self._live = self._empty_live()
            labels = {
                "full_grab": (
                    "一键观测锁圆→圆心下方解算(X/R)抓→入盘"
                    if cfg.below_center_grab_mode else
                    "一键转盘对圆→边追边抓→入盘"
                ),
                "grab_all": f"一键连抓转盘全部物料 ({total_count}件)",
                "align_only": "转盘外圆粗对位",
                "align_circle": "视觉对圆（X 看圆心→底盘补偿→臂回位）",
                "move_test": "底盘方向标定（走一段看圆心位移）",
                "track_only": "悬停联合追踪调试",
                "solve_preview": "观测位圆心下方实时解算(X/R)预览",
            }
            self._detail = f"启动{labels[mode_norm]} [{_color_label(cid)}]"
            th = threading.Thread(
                target=self._run_worker,
                args=(cfg, mode_norm, cid, use_slot, color_seq),
                daemon=True,
                name="chassis_arm_servo",
            )
            self._thread = th
            th.start()
        return self.status()

    def stop(self, reason: str = "user_stop") -> dict[str, Any]:
        with self._lock:
            was_active = self.is_active()
            self._cancel.set()
            if was_active:
                self._active = False
                self._state = "idle"
                self._reason = str(reason or "user_stop")
                self._detail = f"已停止 ({self._reason})"
        if was_active:
            self._safe_zero_outputs(stop_z=True)
        return self.status()

    def _safe_zero_outputs(self, *, stop_z: bool = False) -> None:
        for _ in range(2):
            try:
                self._publish_cmd_vel(0.0, 0.0, 0.0)
            except Exception:
                pass
        try:
            x_spd, x_acc = self._axis_speed_accel(1, int(round(self.config.max_x_vel_mm_s * 10.0)), self.config.x_accel)
            self._send_arm_cmd({
                "op": 27, "axis": 1, "target_cmm": 0,
                "speed": x_spd,
                "accel": x_acc,
            })
        except Exception:
            pass
        try:
            self._send_arm_cmd({"op": 3, "axis": 1})
        except Exception:
            pass
        if stop_z:
            try:
                self._stop_arm_axes()
            except Exception:
                pass

    def _select_target(self, materials: list[dict], color_id: int, cfg: ChassisArmServoConfig) -> dict | None:
        cands = [
            m for m in (materials or [])
            if (color_id == 0 and int(m.get("color_id") or 0) in (1, 2, 3, 4, 5, 6))
            or int(m.get("color_id") or 0) == color_id
        ]
        if not cands:
            return None
        if cfg.require_stable:
            stable = [m for m in cands if m.get("stable")]
            if not stable:
                return None
            cands = stable
        return min(
            cands,
            key=lambda m: (
                math.hypot(float(m.get("center_x") or 0.0) - cfg.target_u, float(m.get("center_y") or 0.0) - cfg.target_v),
                -float(m.get("area_px") or 0.0),
            ),
        )

    def _compute_arm_x_vel(
        self,
        err_v: float,
        vv_hat: float,
        arm_x_info: dict,
        cfg: ChassisArmServoConfig,
        *,
        max_x_vel: float | None = None,
        x_accel: int | None = None,
    ) -> float:
        if abs(err_v) <= cfg.deadband_px:
            return 0.0
        pos_x = float(arm_x_info.get("pos") or 0.0)
        hw_max = arm_x_info.get("max_limit")
        lower = cfg.x_min_mm + _X_SOFT_MARGIN_MM
        upper = min(cfg.x_max_mm, float(hw_max) - _X_SOFT_MARGIN_MM) if (hw_max is not None and float(hw_max) > 0.0) else (cfg.x_max_mm - _X_SOFT_MARGIN_MM)
        if lower >= upper:
            return 0.0

        vmax_x = max(1.0, float(cfg.max_x_vel_mm_s if max_x_vel is None else max_x_vel))
        acc_x = max(1, int(cfg.x_accel if x_accel is None else x_accel))
        e_eff = math.copysign(abs(err_v) - cfg.deadband_px, err_v)
        ff = _clamp(cfg.kd_x * vv_hat, -0.5 * vmax_x, 0.5 * vmax_x)
        v_raw = cfg.sign_x * (cfg.kp_x * e_eff + ff)
        v_des = vmax_x * math.tanh(v_raw / vmax_x)

        if v_des > 0.0:
            d_eff = (upper - pos_x) - max(0.0, v_des) * _X_LIMIT_LOOKAHEAD_S
            v_cap = 0.0 if d_eff <= 0.0 else math.sqrt(2.0 * (0.8 * acc_x) * d_eff)
            v_des = min(v_des, v_cap)
        elif v_des < 0.0:
            d_eff = (pos_x - lower) - max(0.0, -v_des) * _X_LIMIT_LOOKAHEAD_S
            v_cap = 0.0 if d_eff <= 0.0 else -math.sqrt(2.0 * (0.8 * acc_x) * d_eff)
            v_des = max(v_des, v_cap)
        return _clamp(v_des, -vmax_x, vmax_x)

    def _apply_ops_fence_and_yaw(
        self,
        vx_des: float,
        vy_des: float,
        cfg: ChassisArmServoConfig,
        ops_anchor: tuple[float, float, float] | None,
        cur_odom: tuple[float, float, float] | None,
        *,
        fence_x_mm: float,
        fence_y_mm: float,
        hold_yaw: bool,
    ) -> tuple[float, float, float, bool, float, float, float]:
        wz_des = 0.0
        ops_active = False
        dx_body, dy_body, dyaw_deg = 0.0, 0.0, 0.0
        if cfg.use_ops_fence and ops_anchor is not None and cur_odom is not None:
            ops_active = True
            x0, y0, yaw0 = ops_anchor
            cx_mm, cy_mm, cyaw = cur_odom
            wx = cx_mm - x0
            wy = cy_mm - y0
            rad0 = math.radians(yaw0)
            c0, s0 = math.cos(rad0), math.sin(rad0)
            dx_body = c0 * wx + s0 * wy
            dy_body = -s0 * wx + c0 * wy
            dyaw_deg = _wrap_deg(yaw0 - cyaw)

            vx_des = _taper_by_fence(vx_des, dx_body, fence_x_mm, cfg.fence_soft_margin_mm)
            vy_des = _taper_by_fence(vy_des, dy_body, fence_y_mm, cfg.fence_soft_margin_mm)
            if hold_yaw and abs(dyaw_deg) > cfg.yaw_deadband_deg:
                err_yaw = math.copysign(abs(dyaw_deg) - cfg.yaw_deadband_deg, dyaw_deg)
                wz_des = _clamp(cfg.kp_yaw * err_yaw, -cfg.max_yaw_deg_s, cfg.max_yaw_deg_s)
        return vx_des, vy_des, wz_des, ops_active, dx_body, dy_body, dyaw_deg

    def _compute_chassis_vel(
        self,
        err_u: float,
        err_v: float,
        vu_hat: float,
        cfg: ChassisArmServoConfig,
        ops_anchor: tuple[float, float, float] | None,
        cur_odom: tuple[float, float, float] | None,
        blind_halt: bool,
    ) -> tuple[float, float, float, bool, float, float, float]:
        vx_des, vy_des = 0.0, 0.0
        if not blind_halt:
            if abs(err_u) > cfg.deadband_px:
                eu_eff = math.copysign(abs(err_u) - cfg.deadband_px, err_u)
                ff_u = _clamp(cfg.kd_vy * vu_hat, -0.5 * cfg.max_vy_mm_s, 0.5 * cfg.max_vy_mm_s)
                vy_raw = cfg.sign_vy * (cfg.kp_vy * eu_eff + ff_u)
                vy_des = cfg.max_vy_mm_s * math.tanh(vy_raw / max(cfg.max_vy_mm_s, 1e-3))
            if cfg.use_chassis_vx and abs(err_v) > cfg.deadband_px:
                ev_eff = math.copysign(abs(err_v) - cfg.deadband_px, err_v)
                vx_raw = cfg.sign_vx * (cfg.kp_vx * ev_eff)
                vx_des = cfg.max_vx_mm_s * math.tanh(vx_raw / max(cfg.max_vx_mm_s, 1e-3))

        return self._apply_ops_fence_and_yaw(
            vx_des, vy_des, cfg, ops_anchor, cur_odom,
            fence_x_mm=cfg.fence_x_mm, fence_y_mm=cfg.fence_y_mm, hold_yaw=(not blind_halt),
        )

    def _disk_quality(self, tt: dict | None, cfg: ChassisArmServoConfig) -> tuple[bool, str]:
        """这一帧转盘检测是否“看得够清楚”，能不能拿它的圆心当基准。

        为什么不能只看 detected：只有一小段弧时，自由半径的圆拟合是病态的
        （半径和圆心互相抵消），圆心会乱跳；所以必须要求可见弧足够长。

        这里**不检查 stable**：stable 是单帧的“连续确认”标志，实测只有约三成
        帧满足，用它做准入会让搜圆永远等不到；时间上的一致性由后面的
        CircleGate 连续三帧确认负责。
        """
        if not tt:
            return False, "无转盘数据"
        if not tt.get("detected"):
            return False, "未检出"
        conf = float(tt.get("confidence") or 0.0)
        if conf < cfg.search_conf_min:
            return False, f"置信度 {conf:.2f}<{cfg.search_conf_min:.2f}"
        arc = float(tt.get("visible_arc_deg") or 0.0)
        if arc < cfg.search_arc_min_deg:
            return False, f"可见弧 {arc:.0f}°<{cfg.search_arc_min_deg:.0f}°"
        rad = float(tt.get("radius_px") or 0.0)
        if cfg.search_radius_min_px > 0.0 and rad < cfg.search_radius_min_px:
            return False, f"半径 {rad:.0f}<{cfg.search_radius_min_px:.0f}px"
        if cfg.search_radius_max_px > 0.0 and rad > cfg.search_radius_max_px:
            return False, f"半径 {rad:.0f}>{cfg.search_radius_max_px:.0f}px"
        return True, "ok"

    def _wait_disk_quality(
        self, cfg: ChassisArmServoConfig, timeout_s: float,
    ) -> tuple[bool, str, dict | None]:
        """在 timeout_s 内等“连续 search_confirm_frames 帧看得清”的转盘；期间底盘不动。

        为什么要连续多帧：单帧侥幸通过（弧长/置信度瞬时达标）会让搜圆被跳过，
        随后对位阶段又被 CircleGate 拒帧，白等一个 align_timeout。
        """
        t_end = self._now() + max(0.0, float(timeout_s))
        need = max(1, int(cfg.search_confirm_frames))
        why = "等待中"
        tt = None
        good = 0
        while True:
            self._check_cancel()
            self._publish_cmd_vel(0.0, 0.0, 0.0)
            tt, _rx = self._read_turntable()
            ok, why = self._disk_quality(tt, cfg)
            good = good + 1 if ok else 0
            if good >= need:
                return True, "ok", tt
            if self._now() >= t_end:
                return False, why, tt
            self._sleep(cfg.loop_dt_s)

    def _chassis_step(self, cfg: ChassisArmServoConfig, direction_deg: float, dist_mm: float) -> None:
        """沿车体方向直走一小段（搜圆用），带取消与柔停。"""
        v = max(3.0, min(float(cfg.search_vel_mm_s), 80.0))
        rad = math.radians(float(direction_deg))
        vx, vy = v * math.cos(rad), v * math.sin(rad)
        t_end = self._now() + max(0.05, abs(float(dist_mm)) / v)
        while self._now() < t_end:
            self._check_cancel()
            self._publish_cmd_vel(vx, vy, 0.0)
            self._sleep(cfg.loop_dt_s)
        for _ in range(3):
            self._publish_cmd_vel(0.0, 0.0, 0.0)
            self._sleep(cfg.loop_dt_s)

    def _run_move_test(self, cfg: ChassisArmServoConfig, direction_deg: float,
                       dist_mm: float) -> dict[str, Any]:
        """标定用：读圆心 → 沿 direction_deg 走 dist_mm → 再读圆心，返回像素位移。"""
        self._set_vision_mode("turntable", False)
        self._sleep_cancelable(0.6)

        def read_center():
            for _ in range(6):
                c = self._read_turntable() or (None, None)
                tt, _rx = c if isinstance(c, tuple) else (c, None)
                if tt and tt.get("detected"):
                    return (float(tt.get("center_x_px") or 0.0),
                            float(tt.get("center_y_px") or 0.0),
                            float(tt.get("radius_px") or 0.0))
                self._sleep_cancelable(0.15)
            return None

        before = read_center()
        if before is None:
            self._set_vision_mode("material", False)
            raise RuntimeError("no_circle_for_move_test")
        self._set_state(state="move_test",
                        detail=f"沿 {direction_deg:.0f}° 走 {dist_mm:.0f}mm 标定方向…")
        self._chassis_step(cfg, direction_deg, dist_mm)
        self._sleep_cancelable(1.2)
        after = read_center()
        self._set_vision_mode("material", False)
        moved = None
        if after is not None:
            moved = (after[0] - before[0], after[1] - before[1])
        return {
            "mode": "move_test",
            "direction_deg": direction_deg,
            "dist_mm": dist_mm,
            "before": None if before is None else [round(v, 1) for v in before],
            "after": None if after is None else [round(v, 1) for v in after],
            "delta_px": None if moved is None else [round(moved[0], 1), round(moved[1], 1)],
            "px_per_mm": None if moved is None else [
                round(moved[0] / dist_mm, 3), round(moved[1] / dist_mm, 3)],
        }

    def _run_align_circle(self, cfg: ChassisArmServoConfig) -> dict[str, Any]:
        """视觉对圆：找位姿看清圆心 → 标定底盘->像素映射 → 迭代补偿 → 臂回位。

        为什么要找位姿：臂在抓取位时相机只能看到盘的一段弧，解不出圆心。
        把 X 伸出去（必要时配合 R 转一点）让圆心进画面，才量得到。
        怎么算补偿：现场标定“底盘沿两个方向各走一段 → 圆心像素怎么动”的 2x2 映射，
        再求逆解出要走的距离；不依赖任何旧标定常数。
        """
        t0 = self._now()
        arm0 = self._read_arm_state() or {}
        x0 = float((arm0.get("1") or arm0.get(1) or {}).get("pos") or 0.0)
        z0 = float((arm0.get("0") or arm0.get(0) or {}).get("pos") or 0.0)
        r0 = float((arm0.get("2") or arm0.get(2) or {}).get("pos") or 0.0)
        z_safe = max(cfg.observe_z_mm, Z_ROTATE_SAFE_MIN_MM)

        # 整个对圆过程都停留在转盘识别模式，避免每次测量都切模式（每次 4s 级开销）
        self._set_vision_mode("turntable", False)
        # 切完模式要等视觉节点开始发新帧，否则第一次采样必然为空
        self._sleep_cancelable(0.6)

        # ---- 1) X 逐段伸出，直到“稳定”检出圆心 ----
        # 判定稳定：连续 align_x_stable_frames 次检测（每次内部已做聚类）互相吻合，
        # 才算这个位姿可用；单帧检出不算，避免拿假圆去算补偿。
        def detect_stable(need: int) -> tuple[float, float, float, float] | None:
            got: list[tuple[float, float, float, float]] = []
            for _try in range(need + 3):
                c = self._detect_circle_center(cfg, switch_mode=False)
                if c is not None:
                    if not got or (math.hypot(c[0] - got[-1][0], c[1] - got[-1][1]) <= 45.0
                                   and abs(c[2] - got[-1][2]) <= 60.0):
                        got.append(c)
                        if len(got) >= need:
                            return c
                    else:
                        got = [c]
                self._sleep_cancelable(0.15)
            return None

        circle = None
        x_view, r_view = x0, r0
        need = max(2, int(cfg.align_x_stable_frames))
        step = max(4.0, float(cfg.align_x_step_mm))
        # X 逐段伸出，每个 X 上再试几个 R 角；X 和 R 都可以动（用户确认）
        r_offsets = (0.0, 10.0, -10.0, 20.0, -20.0)
        xv = _clamp(cfg.align_view_x_mm, cfg.x_min_mm, cfg.x_max_mm)
        found = False
        while not found:
            for roff in r_offsets:
                rv = _clamp(_wrap_deg(r0 + roff), cfg.r_min_deg, cfg.r_max_deg)
                self._set_state(
                    state="aligning_turntable",
                    detail=f"X={xv:.1f} R={rv:.1f} 找圆心（需连续 {need} 次稳定）…",
                )
                self._move_xzr_tuned(xv, max(z0, z_safe), rv, cfg)
                # 视觉节点要连续 4~5 帧一致才报 stable，先静置再要稳定检出
                self._sleep_cancelable(0.55)
                circle = detect_stable(need)
                if circle is not None:
                    x_view, r_view = xv, rv
                    found = True
                    self._set_state(
                        state="aligning_turntable",
                        detail=(f"X={xv:.1f} R={rv:.1f} 稳定检出圆心 "
                                f"({circle[0]:.0f},{circle[1]:.0f}) r={circle[2]:.0f}，开始补偿"),
                    )
                    break
            if found:
                break
            if xv >= cfg.x_max_mm - 0.5:
                self._move_xzr_tuned(x0, z0, r0, cfg)
                raise RuntimeError("circle_not_stable_after_pose_scan")
            xv = _clamp(xv + step, cfg.x_min_mm, cfg.x_max_mm)

        # ---- 2) 现场标定：前后 / 左右 各测一次方向与比例 ----
        def measure() -> tuple[float, float, float] | None:
            # 圆检测偶发单帧失败，取样要重试几次再判失败，否则标定会因为一次抖动整段作废
            for _try in range(4):
                c = self._detect_circle_center(cfg, switch_mode=False)
                if c is not None:
                    return (c[0], c[1], c[2])
                self._sleep_cancelable(0.2)
            return None

        probe = float(cfg.align_cal_probe_mm)

        def probe_axis(base_dir: float, use_u: bool) -> tuple[float, float] | None:
            """沿 base_dir 走 probe，返回 (px_per_mm, 该方向的真实代号)。测不出就试反向。

            use_u=True 表示这一路主要影响像素 u（横向），否则看 v（前后）。
            返回的第二个值是“走多少 mm 会让像素往正方向变”的方向代号。
            """
            c0 = measure()
            if c0 is None:
                return None
            for sign, d in ((1.0, base_dir), (-1.0, (base_dir + 180.0) % 360.0)):
                self._chassis_step(cfg, d, probe)
                self._sleep_cancelable(cfg.align_circle_settle_s)
                c1 = measure()
                self._chassis_step(cfg, (d + 180.0) % 360.0, probe)
                self._sleep_cancelable(cfg.align_circle_settle_s)
                if c1 is None:
                    continue
                delta = (c1[0] - c0[0]) if use_u else (c1[1] - c0[1])
                if abs(delta) >= 3.0:
                    return (delta / probe, d)
            return None

        forward_axis = None
        lateral_axis = None
        if bool(cfg.align_calibrate):
            self._set_state(state="aligning_turntable",
                            detail=f"标定底盘两轴（各走 {probe:.0f}mm，正反都试）…")
            forward_axis = probe_axis(0.0, use_u=False)     # 前后主要影响 v
            lateral_axis = probe_axis(90.0, use_u=True)     # 左右主要影响 u
            self._set_state(
                state="aligning_turntable",
                detail=(f"标定完成：前后 {forward_axis}，左右 {lateral_axis}"),
            )
            got = measure()
            if got is not None:
                circle = got

        # ---- 3) 一次性补偿：按像素偏差算出总距离，底盘一条指令走过去 ----
        # 用户要求：臂先把圆心找准，然后底盘一次到位，不要一步步试探。
        # 轴映射实测：vx(0/180°) 改画面横向 u，vy(90/270°) 改竖向 v。
        steps = 0
        err = None
        move_tries = max(1, int(getattr(cfg, "align_circle_steps", 1)))
        while steps < move_tries:
            cx, cy, rr = circle[0], circle[1], circle[2]
            du = cx - cfg.align_ref_u
            dv = cy - cfg.align_ref_v
            err = math.hypot(du, dv)
            self._set_state(
                state="aligning_turntable",
                detail=(f"圆心 ({cx:.0f},{cy:.0f}) r={rr:.0f} 偏差 Δu={du:+.0f} Δv={dv:+.0f}px"
                        f" → 底盘一次补偿"),
            )
            if err <= cfg.align_circle_tol_px:
                break
            # 用实测雅可比解方程：J · [mm0, mm90] = [-du, -dv]
            ja = float(cfg.align_jac_a)
            jb = float(cfg.align_jac_b)
            jc = float(cfg.align_jac_c)
            jd = float(cfg.align_jac_d)
            det = ja * jd - jb * jc
            if abs(det) < 1e-6:
                # 雅可比退化：退回单比例兜底
                k = max(1.0, float(cfg.align_px_per_mm))
                mm0, mm90 = -du / k, -dv / k
            else:
                mm0 = (-du * jd + dv * jb) / det
                mm90 = (du * jc - dv * ja) / det
            move_cap = max(5.0, float(cfg.align_max_move_mm))
            mag0 = math.hypot(mm0, mm90)
            if mag0 > move_cap:
                scale = move_cap / mag0
                mm0 *= scale
                mm90 *= scale
                mag0 = move_cap
            if mag0 < 0.8:
                break
            direction = math.degrees(math.atan2(mm90, mm0))
            distance = mag0
            self._set_state(
                state="aligning_turntable",
                detail=(f"底盘补偿：轴0={mm0:+.1f}mm 轴90={mm90:+.1f}mm"
                        f" → 沿 {direction:.0f}° 走 {distance:.1f}mm"
                        f"（Δu={du:+.0f} Δv={dv:+.0f}px）"),
            )
            self._chassis_step(cfg, direction, distance)
            self._sleep_cancelable(cfg.align_circle_settle_s)
            nxt = None
            for _try in range(4):
                nxt = self._detect_circle_center(cfg, switch_mode=False)
                if nxt is not None:
                    break
                self._sleep_cancelable(0.3)
            steps += 1
            if nxt is None:
                self._set_state(state="aligning_turntable",
                                detail="补偿后没再识别到圆心，按已走距离结束")
                break
            circle = nxt

        # ---- 4) 臂回原位 ----
        self._set_vision_mode("material", False)
        self._set_state(state="aligning_turntable",
                        detail=f"对圆结束，臂回原位 X={x0:.1f} Z={z0:.1f} R={r0:.1f}")
        self._move_xzr_tuned(x0, z0, r0, cfg)

        final = None
        if circle is not None:
            final = {
                "cx": round(circle[0], 1), "cy": round(circle[1], 1),
                "radius_px": round(circle[2], 1),
                "err_px": round(err, 1) if err is not None else None,
            }
        ok = bool(err is not None and err <= cfg.align_circle_tol_px)
        self._set_state(
            state="done" if ok else "blocked",
            reason="align_circle_ok" if ok else "align_circle_not_converged",
            detail=(f"对圆{'完成' if ok else '未收敛'}: 最终偏差 "
                    f"{err if err is None else round(err, 1)}px（参考点 "
                    f"{cfg.align_ref_u:.0f},{cfg.align_ref_v:.0f}，位姿 X={x_view:.1f} R={r_view:.1f}）"),
        )
        return {
            "mode": "align_circle",
            "ok": ok,
            "x_view_mm": round(x_view, 1),
            "r_view_deg": round(r_view, 1),
            "steps": steps,
            "forward_cal": forward_axis, "lateral_cal": lateral_axis,
            "mm_axis0": None if err is None else round(mm0, 1),
            "mm_axis90": None if err is None else round(mm90, 1),
            "final_err_px": None if err is None else round(err, 1),
            "circle": final,
            "elapsed_s": round(self._now() - t0, 2),
        }

    def _run_align_turntable(
        self,
        cfg: ChassisArmServoConfig,
        ops_anchor: tuple[float, float, float] | None,
    ) -> tuple[tuple[float, float, float] | None, float | None, float | None, tuple[float, float, float] | None]:
        """Stage 1: coarsely align chassis to turntable outer circle, then re-anchor OPS."""
        if cfg.turntable_use_auto_ref or not cfg.turntable_ref_taught:
            raise RuntimeError("请先在正确停靠位置记录圆盘基准；自动推算基准已停用")
        if ops_anchor is None:
            raise RuntimeError("ops_odom_unavailable")
        self._set_vision_mode("turntable", True)
        self._set_state(state="aligning_turntable", detail="切换转盘外圆识别，搜索并粗对位转盘...")

        # ---- 阶段 1a：搜圆 —— 看不清楚就朝转盘方向挪车去找 ----
        # 定位把车送到取料位后，圆盘可能完全不在视野、也可能只露出一小段弧。
        # 等是等不来的：沿 search_dir_deg（默认朝转盘一侧）挪一小步再看，
        # 连续两步没让弧长变好就自动反向再试。
        search_steps = 0
        search_state = {"best_arc": -1.0, "stale": 0, "direction": float(cfg.search_dir_deg)}
        search_fence = cfg.align_fence_mm + cfg.search_max_steps * cfg.search_step_mm

        def _search_step(note: str) -> None:
            """挪一步去找圆盘：方向连续两步没让弧长变好就自动反向。"""
            nonlocal search_steps
            if search_steps >= cfg.search_max_steps:
                raise RuntimeError(f"turntable_search_exhausted ({note})")
            tt_now, _rx = self._read_turntable()
            arc = float((tt_now or {}).get("visible_arc_deg") or 0.0)
            st = search_state
            if arc > st["best_arc"] + 5.0:
                st["best_arc"], st["stale"] = arc, 0
            else:
                st["stale"] += 1
                if st["stale"] >= 2:
                    st["direction"] = (st["direction"] + 180.0) % 360.0
                    st["stale"], st["best_arc"] = 0, -1.0
            cur = self._read_odom_pose()
            if cur is not None and ops_anchor is not None:
                if math.hypot(cur[0] - ops_anchor[0], cur[1] - ops_anchor[1]) > search_fence:
                    raise RuntimeError("search_displacement_limit")
            self._set_state(
                state="searching_turntable",
                detail=(f"{note} | 搜圆 第 {search_steps + 1}/{cfg.search_max_steps} 步: "
                        f"沿 {st['direction']:.0f}° 走 {cfg.search_step_mm:.0f}mm (arc={arc:.0f}°)"),
            )
            self._chassis_step(cfg, st["direction"], cfg.search_step_mm)
            self._sleep_cancelable(cfg.search_settle_s)
            search_steps += 1

        if cfg.search_enabled and cfg.search_max_steps > 0:
            while True:
                ok, why, _tt = self._wait_disk_quality(cfg, cfg.search_eval_timeout_s)
                if ok:
                    break
                _search_step(why)
            if search_steps:
                # 搜过一段路，锚点要重设，否则后面的对位围栏一上来就判超限
                ops_anchor = self._read_odom_pose() or ops_anchor
                self._log(f"搜圆完成：走动 {search_steps} 步后看清圆盘")

        t_start = self._now()
        last_valid_at = t_start
        last_step_t = t_start
        vx_cmd, vy_cmd, wz_cmd = 0.0, 0.0, 0.0
        hold_since: float | None = None
        last_err_u: float | None = None
        last_err_v: float | None = None
        last_circle: tuple[float, float, float] | None = None
        circle_gate = CircleGate()
        stop_gate = StopGate()

        while True:
            self._check_cancel()
            now = self._now()
            dt = _clamp(now - last_step_t, 0.005, 0.15)
            last_step_t = now
            if (now - t_start) > cfg.align_timeout_s:
                raise RuntimeError("turntable_align_timeout")

            arm = self._read_arm_state() or {}
            z_info = arm.get("0") or arm.get(0) or {}
            x_info = arm.get("1") or arm.get(1) or {}
            cur_z = float(z_info.get("pos") or 0.0)
            cur_x = float(x_info.get("pos") or 0.0)
            if not z_info.get("homed") or not x_info.get("homed"):
                raise RuntimeError("arm_unhomed")
            if cur_z < (Z_ROTATE_SAFE_MIN_MM - 5.0):
                raise RuntimeError(f"z_below_safe_height ({cur_z:.1f}mm)")

            tt, tt_rx = self._read_turntable()
            fresh = tt is not None and tt_rx is not None and tt_rx >= t_start and (now - tt_rx) <= 0.60
            rad = float(tt.get("radius_px") or 0.0) if (fresh and tt) else 0.0
            valid = bool(fresh and tt and circle_gate.update(tt, tt_rx, now, t_start))

            cur_odom = self._read_odom_pose() if ops_anchor is not None else None
            if cur_odom is None:
                raise RuntimeError("ops_odom_unavailable")
            if math.hypot(cur_odom[0]-ops_anchor[0], cur_odom[1]-ops_anchor[1]) > cfg.align_fence_mm:
                raise RuntimeError("alignment_displacement_limit")
            measured_stopped = stop_gate.update(cur_odom, now)
            if self._read_chassis_stopped is not None:
                measured_stopped = measured_stopped and bool(self._read_chassis_stopped())
            if valid:
                last_valid_at = now
            elif (cfg.search_enabled and search_steps < cfg.search_max_steps
                  and (now - last_valid_at) > cfg.align_lost_s):
                # 对位过程中连续看不清 -> 再朝转盘挪一步去找，搜圆时间不计入对位超时
                _search_step(f"对位丢圆({circle_gate.reason})")
                # 搜圆是刻意的重新定位：锚点要跟着挪，否则对位围栏会立刻判超限
                ops_anchor = self._read_odom_pose() or ops_anchor
                last_valid_at = self._now()
                t_start = last_valid_at
                continue
            if not valid:
                duplicate_hold = bool(
                    fresh and tt is not None
                    and circle_gate.reason == 'duplicate_circle'
                    and (now - tt_rx) <= 0.1
                )
                if duplicate_hold:
                    # 视觉偶发重复帧（帧节流/同一帧重发）：保持上一拍指令，
                    # 不要把速度清 0，否则对圆过程中会每三帧掉一次速。
                    vx_des, vy_des, wz_des = vx_cmd, vy_cmd, wz_cmd
                    ops_act, dx_b, dy_b, dyaw_b = False, 0.0, 0.0, 0.0
                else:
                    hold_since = None
                    vx_des, vy_des = 0.0, 0.0
                    vx_des, vy_des, wz_des, ops_act, dx_b, dy_b, dyaw_b = self._apply_ops_fence_and_yaw(
                        vx_des, vy_des, cfg, ops_anchor, cur_odom,
                        fence_x_mm=cfg.align_fence_mm, fence_y_mm=cfg.align_fence_mm, hold_yaw=False,
                    )
                err_u, err_v = None, None
            else:
                duplicate_hold = False
                cx = float(tt["center_x_px"])
                cy = float(tt["center_y_px"])
                last_circle = (cx, cy, rad)
                if cfg.turntable_use_auto_ref:
                    u_ref = cfg.target_u
                    v_ref = cfg.target_v - cfg.turntable_slot_ratio * rad
                else:
                    u_ref = cfg.turntable_ref_u
                    v_ref = cfg.turntable_ref_v
                err_u = cx - u_ref
                err_v = cy - v_ref
                last_err_u, last_err_v = err_u, err_v
                err_norm = math.hypot(err_u, err_v)

                if err_norm <= cfg.align_tol_px:
                    hold_since = now if hold_since is None else hold_since
                    vx_des, vy_des = 0.0, 0.0
                else:
                    hold_since = None
                    vmax = cfg.align_max_vel_mm_s
                    vx_des, vy_des = alignment_velocity(err_u, err_v, cfg.kp_align_xy, vmax)

                vx_des, vy_des, wz_des, ops_act, dx_b, dy_b, dyaw_b = self._apply_ops_fence_and_yaw(
                    vx_des, vy_des, cfg, ops_anchor, cur_odom,
                    fence_x_mm=cfg.align_fence_mm, fence_y_mm=cfg.align_fence_mm, hold_yaw=True,
                )

            vx_cmd = _slew_step(vx_cmd, vx_des, cfg.accel_vx_mm_s2, cfg.align_max_vel_mm_s, dt)
            vy_cmd = _slew_step(vy_cmd, vy_des, cfg.accel_vy_mm_s2, cfg.align_max_vel_mm_s, dt)
            wz_cmd = _clamp(wz_des, -cfg.max_yaw_deg_s, cfg.max_yaw_deg_s)
            # Rejecting a circle sends zero immediately, rather than chasing it while decelerating.
            # 重复帧属于“没有新信息”，保持上一拍，不当作拒绝。
            if not valid and not duplicate_hold:
                vx_cmd, vy_cmd, wz_cmd = 0.0, 0.0, 0.0
            self._publish_cmd_vel(vx_cmd, vy_cmd, wz_cmd)

            self._set_state(
                live={
                    **self._empty_live(),
                    "tt_detected": valid,
                    "tt_radius_px": round(rad, 1) if valid else None,
                    "tt_center_u_px": round(cx, 1) if valid else None,
                    "tt_center_v_px": round(cy, 1) if valid else None,
                    "tt_err_u_px": round(err_u, 1) if err_u is not None else None,
                    "tt_err_v_px": round(err_v, 1) if err_v is not None else None,
                    "vx_mm_s": round(vx_cmd, 1),
                    "vy_mm_s": round(vy_cmd, 1),
                    "wz_deg_s": round(wz_cmd, 1),
                    "cur_z_mm": round(cur_z, 2),
                    "cur_x_mm": round(cur_x, 2),
                    "ops_active": ops_act,
                    "dx_mm": round(dx_b, 1),
                    "dy_mm": round(dy_b, 1),
                    "dyaw_deg": round(dyaw_b, 2),
                },
                detail=(
                    f"转盘外圆粗对位: 偏差 Δu={err_u:+.0f}px Δv={err_v:+.0f}px (r={rad:.0f}px)"
                    if valid
                    else f"等待可靠圆盘: {circle_gate.reason}"
                ),
            )

            if (valid and hold_since is not None and (now - hold_since) >= cfg.align_hold_s
                    and measured_stopped and abs(vx_cmd) < 0.5 and abs(vy_cmd) < 0.5
                    and abs(dyaw_b) <= cfg.yaw_deadband_deg):
                break
            self._sleep(cfg.loop_dt_s)

        for _ in range(2):
            self._publish_cmd_vel(0.0, 0.0, 0.0)
        new_anchor = self._read_odom_pose() if cfg.use_ops_fence else None
        # 记下对圆成功时的车体位姿：下一次如果车没动过，就可以整段跳过对圆
        self._last_align_pose = self._read_odom_pose()
        self._last_align_at = self._now()
        if last_circle is not None:
            self._last_circle = last_circle
        return new_anchor, last_err_u, last_err_v, last_circle

    def _latch_turntable_center(self, cfg: ChassisArmServoConfig) -> tuple[float, float, float]:
        """At the current fixed observation pose, wait for a stable turntable circle without moving chassis."""
        self._set_vision_mode("turntable", True)
        self._set_state(state="aligning_turntable", detail="在观测位识别并锁定转盘外圆圆心...")
        t_start = self._now()
        circle_gate = CircleGate()
        while True:
            self._check_cancel()
            now = self._now()
            if (now - t_start) > cfg.align_timeout_s:
                raise RuntimeError("turntable_center_timeout")

            arm = self._read_arm_state() or {}
            z_info = arm.get("0") or arm.get(0) or {}
            x_info = arm.get("1") or arm.get(1) or {}
            cur_z = float(z_info.get("pos") or 0.0)
            cur_x = float(x_info.get("pos") or 0.0)
            if not z_info.get("homed") or not x_info.get("homed"):
                raise RuntimeError("arm_unhomed")
            if cur_z < (Z_ROTATE_SAFE_MIN_MM - 5.0):
                raise RuntimeError(f"z_below_safe_height ({cur_z:.1f}mm)")

            self._publish_cmd_vel(0.0, 0.0, 0.0)
            tt, tt_rx = self._read_turntable()
            fresh = tt is not None and tt_rx is not None and tt_rx >= t_start and (now - tt_rx) <= 0.60
            accepted = bool(fresh and tt and circle_gate.update(tt, tt_rx, now, t_start))
            rad = float(tt.get("radius_px") or 0.0) if accepted and tt else 0.0
            cx = float(tt["center_x_px"]) if accepted and tt else None
            cy = float(tt["center_y_px"]) if accepted and tt else None
            self._set_state(
                live={
                    **self._empty_live(),
                    "tt_detected": accepted,
                    "tt_radius_px": round(rad, 1) if accepted else None,
                    "tt_center_u_px": round(cx, 1) if cx is not None else None,
                    "tt_center_v_px": round(cy, 1) if cy is not None else None,
                    "cur_z_mm": round(cur_z, 2),
                    "cur_x_mm": round(cur_x, 2),
                },
                detail=(
                    f"已锁定转盘圆心 ({cx:.0f}, {cy:.0f}) r={rad:.0f}px"
                    if accepted and cx is not None and cy is not None
                    else f"观测位等待可靠圆盘圆心: {circle_gate.reason}"
                ),
            )
            if accepted and cx is not None and cy is not None:
                # 记住这次锁到的圆心，车不动时下次可直接复用
                self._last_circle = (cx, cy, rad)
                return (cx, cy, rad)
            self._sleep(cfg.loop_dt_s)

    def _finish_grab_and_place(
        self,
        cfg: ChassisArmServoConfig,
        mode: str,
        color_id: int,
        slot: int,
        t_start: float,
        result_extra: dict[str, Any],
        *,
        finalize_state: bool = True,
        place_in_tray_override: bool | None = None,
        return_to_observe: bool = False,
        label_prefix: str = "",
    ) -> dict[str, Any]:
        """Shared Stage 3: close gripper, lift safely, optionally place into onboard rotating tray."""
        self._set_state(state="closing_gripper", detail=f"{label_prefix}到位合爪夹紧物料...")
        # 臂刚走完最后一段会抖一下，先等它停稳再合爪，否则夹空
        if cfg.close_settle_s > 0.0:
            self._sleep_cancelable(cfg.close_settle_s)
        self._move_gripper("closed", cfg.grip_speed)
        self._sleep_cancelable(cfg.close_wait_s)
        # 夹爪读数只作遥测记录，不据此判断“有没有夹到”（物料不大时夹爪同样能
        # 闭合到底，用位置反推会误判）。
        grip_after = self._read_gripper_state() or {}
        grip_pos_raw = grip_after.get("pos")
        grip_load = grip_after.get("load")
        grip_holding = None

        # 抬起高度：托盘投放位比 safe_z 低，抬到中间高度能省一次上下往返
        lift_z = cfg.safe_z_mm
        if (cfg.post_grab_lift_z_mm > 0.0
                and cfg.tray_place_z_mm < cfg.post_grab_lift_z_mm < cfg.safe_z_mm):
            lift_z = float(cfg.post_grab_lift_z_mm)
        self._set_state(state="lifting", detail=f"{label_prefix}抬升到 Z={lift_z:.1f}mm")
        z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
        self._move_axis(0, lift_z, z_spd, z_acc, 1.0, 8.0, self._cancel)

        use_place = cfg.place_in_tray if place_in_tray_override is None else bool(place_in_tray_override)
        placed_slot = None
        if use_place:
            if not cfg.tray_pose_taught:
                raise RuntimeError("tray_pose_not_taught")
            self._set_state(
                state="placing_in_tray",
                detail=f"{label_prefix}托盘转槽位 {slot} 并三轴联动入盘释放...",
            )
            t_tray = self._now()
            try:
                self._rotate_tray_slot(int(slot), int(cfg.tray_speed))
            except TypeError:
                self._rotate_tray_slot(int(slot))
            # 一次联动直接到"托盘位 + 投放高度"：省掉“先到位再下降”的第二次指令往返。
            # 摆动过程中 Z 在 lift_z 与投放位之间，物料顶面高度已低于这条轨迹。
            if cfg.merge_tray_approach:
                self._move_xzr_tuned(cfg.tray_x_mm, cfg.tray_place_z_mm, cfg.tray_r_deg, cfg)
            else:
                self._move_xzr_tuned(cfg.tray_x_mm, lift_z, cfg.tray_r_deg, cfg)
                z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                self._move_axis(0, cfg.tray_place_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)
            rem = cfg.tray_settle_s - (self._now() - t_tray)
            if rem > 0.0:
                self._sleep_cancelable(rem)
            self._move_gripper("open", cfg.grip_speed)
            self._sleep_cancelable(cfg.open_wait_s)
            # 释放后必须抬起来再让托盘转下一槽，否则臂还插在托盘里会撞
            z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
            self._move_axis(0, lift_z, z_spd, z_acc, 1.0, 8.0, self._cancel)
            placed_slot = slot
            with self._lock:
                if self.config.auto_next_slot:
                    self.config.tray_slot = (placed_slot + 1) % 3
            if cfg.pre_rotate_next_slot:
                next_slot = (placed_slot + 1) % 3
                self._set_state(
                    state="placing_in_tray",
                    detail=f"{label_prefix}放盘完成，托盘预转到下一槽位 {next_slot}",
                )
                try:
                    self._rotate_tray_slot(int(next_slot), int(cfg.tray_speed))
                except TypeError:
                    self._rotate_tray_slot(int(next_slot))

        if return_to_observe and cfg.use_observe_pose:
            obs_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.observe_z_mm)
            self._set_state(
                state="returning_observe",
                detail=f"{label_prefix}放盘完成，返回观测位 X={cfg.observe_x_mm:.1f}mm R={cfg.observe_r_deg:.1f}° Z={obs_z:.1f}mm",
            )
            # 先单独抬到安全高度，再横摆回观测位：
            # 低位时 Z 和 R 同时动，摆臂会扫到转盘/托盘上的物料。
            _arm_now = self._read_arm_state() or {}
            _cur_z = float((_arm_now.get("0") or _arm_now.get(0) or {}).get("pos") or 0.0)
            if _cur_z < obs_z - 1.0:
                _z_spd, _z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                self._set_state(
                    state="returning_observe",
                    detail=f"{label_prefix}先抬到 Z={obs_z:.1f}mm 再横摆（防止低位扫到物料）",
                )
                self._move_axis(0, obs_z, _z_spd, _z_acc, 1.0,
                                cfg.descent_timeout_s, self._cancel)
            self._move_xzr_tuned(cfg.observe_x_mm, obs_z, cfg.observe_r_deg, cfg)

        elapsed_s = round(self._now() - t_start, 2)
        result = {
            "mode": mode,
            "color_id": color_id,
            "grab_z_mm": round(cfg.grab_z_mm, 2),
            "placed_slot": placed_slot,
            "elapsed_s": elapsed_s,
            "grip_pos_raw": grip_pos_raw,
            "grip_load": grip_load,
            **result_extra,
        }
        if finalize_state:
            with self._lock:
                self._last_result = result
                self._active = False
                self._state = "done"
                self._reason = "completed"
                slot_msg = f"，已放托盘槽位 {placed_slot}" if placed_slot is not None else ""
                hold_msg = f"（夹爪 pos={grip_pos_raw} load={grip_load}）" if grip_pos_raw is not None else ""
                self._detail = (
                    f"完成：[{_color_label(color_id)}] 抓取{slot_msg}{hold_msg}，耗时 {elapsed_s:.2f}s"
                )
            self._log(self._detail)
        return result

    def _solve_arm_jacobian(
        self, eu_px: float, ev_px: float, cfg: ChassisArmServoConfig,
    ) -> tuple[float, float, bool]:
        """把像素残差 (eu, ev) 用实测雅可比反解成臂增量 (dX_mm, dR_deg)。

        模型: [du, dv]^T = J [dX, dR]^T，其中
              J = [[du/dX, du/dR], [dv/dX, dv/dR]]
        """
        a, b = cfg.arm_jac_du_dx, cfg.arm_jac_du_dr
        c, d = cfg.arm_jac_dv_dx, cfg.arm_jac_dv_dr
        det = a * d - b * c
        if abs(det) < 1e-6:
            return 0.0, 0.0, False
        d_x = (eu_px * d - ev_px * b) / det
        d_r = (a * ev_px - c * eu_px) / det
        d_x = _clamp(d_x, -cfg.arm_servo_max_step_mm, cfg.arm_servo_max_step_mm)
        d_r = _clamp(d_r, -cfg.arm_servo_max_step_deg, cfg.arm_servo_max_step_deg)
        return d_x, d_r, True

    def _wait_stopped_target(
        self, cfg: ChassisArmServoConfig, color_id: int, deadline: float,
    ) -> tuple[dict, float, float, float]:
        """帧间测速状态机：等目标物料“确实转动过 → 连续低速 → 停稳”。

        思路照搬参考方案 material_pickup_detector._update_motion：按颜色匹配
        前后两帧的同一物料，用位移/帧间隔算速度；低速要连续若干帧才算停稳。
        不做持续跟踪、不预测、不伺服。
        """
        prev = None            # (color_id, u, v, rx)
        history: list[tuple[float, float, float]] = []   # (rx, u, v) 最近若干帧
        moving_frames = 0
        stop_frames = 0
        motion_confirmed = not bool(cfg.require_motion_first)
        # 宽限：程序启动时转盘可能本来就是停的，等不到“转动”就会一直卡着。
        # 超过 motion_first_grace_s 一直没见到运动、且目标始终在低速，就认它停稳。
        grace_until = (self._now() + cfg.motion_first_grace_s) if cfg.require_motion_first else 0.0
        last_speed = 0.0

        def _history_speed() -> float | None:
            """用较长基线算速度：逐帧差分会被检测抖动骗（25px/s ≈ 0.8px/帧），
            而抖动本身就有几 px。取窗口内首尾两帧算平均速度，抖动被摊平。"""
            if len(history) < 2:
                return None
            t_last, u_last, v_last = history[-1]
            for t0, u0, v0 in reversed(history[:-1]):
                dt = t_last - t0
                if dt >= cfg.speed_window_s:
                    dist = math.hypot(u_last - u0, v_last - v0)
                    if dist > cfg.confirm_match_max_px:
                        return None
                    return dist / dt
            return None

        while True:
            self._check_cancel()
            now = self._now()
            mats, rx = self._read_materials()
            best = self._select_material(cfg, mats, color_id) if (mats and rx is not None) else None

            if best is None:
                prev = None
                history.clear()
                moving_frames = 0
                stop_frames = 0
                self._set_state(
                    live={**self._empty_live(), "target_visible": False},
                    detail="等目标：画面里还没有能抓的物料",
                )
            else:
                _d, mat, cid, mu, mv = best
                if prev is not None and prev[0] != cid:
                    history.clear()          # 换了目标，速度历史作废
                if rx is not None:
                    history.append((float(rx), mu, mv))
                    if len(history) > 8:
                        history.pop(0)
                    prev = (cid, mu, mv, rx)
                speed = _history_speed()

                # 边转边跟：料还在动且偏差大时，臂先跟一步（小步、限幅）。
                # 臂一动，画面变化里就混进了臂自己的位移，速度历史必须作废，
                # 否则会把“臂在动”误判成“转盘在动”。
                if (cfg.track_confirm_mode and speed is not None
                        and abs(speed) > cfg.stop_speed_px_s):
                    err_now = math.hypot(cfg.target_u - mu, cfg.target_v - mv)
                    if err_now > cfg.track_confirm_tol_px:
                        arm = self._read_arm_state() or {}
                        tc_x = float((arm.get("1") or arm.get(1) or {}).get("pos") or 0.0)
                        tc_z = float((arm.get("0") or arm.get(0) or {}).get("pos") or 0.0)
                        tc_r = float((arm.get("2") or arm.get(2) or {}).get("pos") or 0.0)
                        td_x, td_r, tok = self._solve_arm_jacobian(
                            cfg.target_u - mu, cfg.target_v - mv, cfg)
                        if tok:
                            td_x = _clamp(td_x, -cfg.track_step_mm, cfg.track_step_mm)
                            td_r = _clamp(td_r, -cfg.track_step_deg, cfg.track_step_deg)
                            nx = _clamp(tc_x + td_x, cfg.x_min_mm, cfg.x_max_mm)
                            nr = _clamp(tc_r + td_r, cfg.r_min_deg, cfg.r_max_deg)
                            if abs(nx - tc_x) > 0.2 or abs(_wrap_deg(nr - tc_r)) > 0.2:
                                self._set_state(
                                    state="servo_arm",
                                    detail=(f"跟着转盘走：偏差 {err_now:.0f}px，"
                                            f"X {tc_x:.1f}->{nx:.1f} R {tc_r:.1f}->{nr:.1f}"),
                                )
                                self._move_xzr(nx, tc_z, nr, *self._xzr_speeds(cfg),
                                               self._cancel)
                                history.clear()
                                prev = None
                                moving_frames = 0
                                stop_frames = 0
                                continue

                if speed is None:
                    moving_frames = 0
                    stop_frames = 0
                else:
                    last_speed = speed
                    if speed >= cfg.motion_speed_px_s:
                        moving_frames += 1
                        stop_frames = 0
                        if moving_frames >= cfg.moving_frames_required:
                            motion_confirmed = True
                    elif speed <= cfg.stop_speed_px_s:
                        stop_frames = stop_frames + 1 if motion_confirmed else 0
                    else:
                        stop_frames = 0
                    # 位移判据：窗口内几乎没动就直接认停稳（比速度判据快）
                    if motion_confirmed and cfg.stop_window_s > 0.0:
                        t_last, u_last, v_last = history[-1]
                        for t0h, u0h, v0h in reversed(history[:-1]):
                            if t_last - t0h >= cfg.stop_window_s:
                                if math.hypot(u_last - u0h, v_last - v0h) <= cfg.stop_disp_px:
                                    stop_frames = max(stop_frames, cfg.stop_frames_required)
                                break
                    # 宽限期满仍没见到运动、却一直低速 → 认定为本来就停着
                    if (not motion_confirmed and grace_until > 0.0
                            and self._now() >= grace_until
                            and speed <= cfg.stop_speed_px_s):
                        motion_confirmed = True
                        stop_frames = 1

                self._set_state(
                    live={
                        **self._empty_live(),
                        "servo_err_px": round(math.hypot(cfg.target_u - mu, cfg.target_v - mv), 1),
                        "target_speed_px_s": round(last_speed, 1),
                        "moving_frames": moving_frames,
                        "stop_frames": stop_frames,
                        "target_visible": True,
                    },
                    detail=(
                        f"等目标停稳: 速度 {last_speed:.0f}px/s, 低速证据 "
                        f"{stop_frames}/{cfg.stop_frames_required}"
                        + ("" if motion_confirmed else "（尚未确认转动）")
                    ),
                )
                # 距离门限：物料离夹爪太远时即使"停稳"也不接受——
                # 此时转盘可能只是路过，硬接受会导致大修正把物料弄出视野。
                accept_max = float(getattr(cfg, "confirm_accept_max_px", 450.0))
                dist_to_gripper = math.hypot(cfg.target_u - mu, cfg.target_v - mv)
                far_guard = accept_max > 0 and dist_to_gripper > accept_max
                if motion_confirmed and stop_frames >= cfg.stop_frames_required and not far_guard:
                    return mat, mu, mv, (rx if rx is not None else now)

            if now > deadline:
                raise RuntimeError(
                    f"confirm_wait_timeout (速度 {last_speed:.0f}px/s, 低速证据 {stop_frames})"
                )
            self._sleep(cfg.loop_dt_s)

    def _settle_rotation(
        self, cfg: ChassisArmServoConfig, target_r: float | None,
        cur_x: float, cur_z: float,
    ) -> float:
        """等 R 轴惯性停稳；若停稳后仍偏离目标超差，补一次 R 修正。

        旋转轴停指令下发后会因为惯性再滑一点，抓取点因此偏掉。这里先等它
        真正停住（相邻读数变化 < settle_eps 且持续 settle_stable_s），
        再看偏差，必要时低速补一次。
        """
        last: float | None = None
        stable_since: float | None = None
        end = self._now() + max(0.2, cfg.settle_timeout_s)
        while self._now() < end:
            arm = self._read_arm_state() or {}
            r = float((arm.get("2") or arm.get(2) or {}).get("pos") or 0.0)
            if last is not None and abs(r - last) <= cfg.settle_eps_deg:
                if stable_since is None:
                    stable_since = self._now()
                elif (self._now() - stable_since) >= cfg.settle_stable_s:
                    break
            else:
                stable_since = None
            last = r
            self._sleep(0.02)

        if last is None or target_r is None:
            return last if last is not None else (target_r or 0.0)
        if abs(target_r - last) <= cfg.settle_tol_deg:
            return last
        # 惯性滑过头：补一次
        self._set_state(
            state="servo_arm",
            detail=(f"R 轴惯性滑到 {last:.1f}°（目标 {target_r:.1f}°），补一次修正"),
        )
        self._move_xzr_tuned(cur_x, cur_z, target_r, cfg)
        self._sleep_cancelable(0.12)
        arm = self._read_arm_state() or {}
        return float((arm.get("2") or arm.get(2) or {}).get("pos") or target_r)

    def _damp_rotation(self, cfg: ChassisArmServoConfig, target_r: float) -> float:
        """主动阻尼：用速度模式 PD 环把 R 轴到位后的惯性摆动作动压掉。

        位置模式末尾硬停会激起臂的欠阻尼摆动（实测周期 ~0.3s、1.4s 不衰减）。
        这里在到位后立刻切速度模式，用 v = kp*误差 - kd*实际速度 反向施力，
        相当于给系统加一个"电子阻尼器"，摆动会被快速吸收。
        """
        r_spd, r_acc = self._axis_speed_accel(2, 750, 110)
        dt = max(0.01, float(cfg.loop_dt_s))
        v_cmd = 0.0
        prev_pos: float | None = None
        prev_t: float | None = None
        deadline = self._now() + max(0.1, cfg.r_damp_time_s)
        try:
            while self._now() < deadline:
                self._check_cancel()
                arm = self._read_arm_state() or {}
                info = arm.get("2") or arm.get(2) or {}
                pos = float(info.get("pos") or 0.0)
                now = self._now()
                err = _wrap_deg(target_r - pos)
                d_pos = 0.0
                if prev_pos is not None and prev_t is not None and now > prev_t:
                    d_pos = (pos - prev_pos) / (now - prev_t)
                prev_pos, prev_t = pos, now
                if abs(err) <= cfg.r_damp_tol_deg and abs(d_pos) <= cfg.r_damp_tol_deg:
                    break
                v_des = _clamp(cfg.r_damp_kp * err - cfg.r_damp_kd * d_pos,
                               -cfg.r_damp_vmax_deg_s, cfg.r_damp_vmax_deg_s)
                v_cmd = _slew_step(v_cmd, v_des, cfg.r_servo_amax_deg_s2,
                                   cfg.r_damp_vmax_deg_s, dt)
                self._send_arm_cmd({
                    "op": 27, "axis": 2,
                    "target_cmm": int(round(v_cmd * 100.0)),
                    "speed": r_spd, "accel": r_acc,
                })
                self._sleep(dt)
        finally:
            try:
                self._send_arm_cmd({"op": 27, "axis": 2, "target_cmm": 0,
                                    "speed": r_spd, "accel": r_acc})
                self._send_arm_cmd({"op": 3, "axis": 2})
                self._sleep(0.05)
            except Exception:                      # noqa: BLE001
                pass
        arm = self._read_arm_state() or {}
        return float((arm.get("2") or arm.get(2) or {}).get("pos") or target_r)

    def _xzr_speeds(self, cfg: ChassisArmServoConfig) -> tuple[int, int, int, int, int, int]:
        """当前三轴的 (x_spd, x_acc, z_spd, z_acc, r_spd, r_acc)，供直接调用 _move_xzr。"""
        x_spd, x_acc = self._axis_speed_accel(
            1, int(round(cfg.max_x_vel_mm_s * 10.0)), cfg.x_accel)
        z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
        r_spd, r_acc = self._axis_speed_accel(2, 750, 110)
        return (x_spd, x_acc, z_spd, z_acc, r_spd, r_acc)

    def _servo_r_velocity(self, cfg: ChassisArmServoConfig, target_r: float) -> float:
        """用速度模式（op=27）把 R 轴伺服到目标角。

        位置模式在梯形曲线末尾是硬停，惯性会让轴到位后再滑一下（实测 0.6~1.3°）。
        速度模式用 P 控制：误差大就快、误差小就慢，接近目标时速度自然收敛，
        没有硬停这个动作，因此不回摆。
        """
        r_spd, r_acc = self._axis_speed_accel(2, 750, 110)
        dt = max(0.01, float(cfg.loop_dt_s))
        v_cmd = 0.0
        deadline = self._now() + max(0.3, cfg.r_servo_timeout_s)
        try:
            while True:
                self._check_cancel()
                arm = self._read_arm_state() or {}
                info = arm.get("2") or arm.get(2) or {}
                r = float(info.get("pos") or 0.0)
                err = _wrap_deg(target_r - r)
                if abs(err) <= cfg.r_servo_tol_deg and abs(v_cmd) <= cfg.r_servo_stop_deg_s:
                    break
                if self._now() > deadline:
                    break
                v_des = _clamp(cfg.r_servo_kp * err,
                               -cfg.r_servo_vmax_deg_s, cfg.r_servo_vmax_deg_s)
                # 刹车曲线限速：保证“以当前速度能在误差距离内刹住”
                v_brake = (cfg.r_servo_brake_margin
                           * math.sqrt(max(0.0, 2.0 * cfg.r_servo_abrake_deg_s2 * abs(err))))
                if abs(v_des) > v_brake:
                    v_des = math.copysign(v_brake, v_des)
                v_cmd = _slew_step(v_cmd, v_des, cfg.r_servo_amax_deg_s2,
                                   cfg.r_servo_vmax_deg_s, dt)
                self._send_arm_cmd({
                    "op": 27, "axis": 2,
                    "target_cmm": int(round(v_cmd * 100.0)),
                    "speed": r_spd, "accel": r_acc,
                })
                self._sleep(dt)
        finally:
            try:
                self._send_arm_cmd({"op": 27, "axis": 2, "target_cmm": 0,
                                    "speed": r_spd, "accel": r_acc})
            except Exception:                      # noqa: BLE001
                pass
            # 必须显式停轴，把 R 从速度模式切回位置模式；否则后续位置指令会被忽略
            try:
                self._send_arm_cmd({"op": 3, "axis": 2})
                self._sleep(0.05)
            except Exception:                      # noqa: BLE001
                pass
        arm = self._read_arm_state() or {}
        final_r = float((arm.get("2") or arm.get(2) or {}).get("pos") or target_r)
        # 收尾：仍有残差就用位置模式补一次（距离已很小，不会有惯性回摆）
        if abs(_wrap_deg(target_r - final_r)) > cfg.r_servo_tol_deg:
            arm0 = self._read_arm_state() or {}
            cur_x0 = float((arm0.get("1") or arm0.get(1) or {}).get("pos") or 0.0)
            cur_z0 = float((arm0.get("0") or arm0.get(0) or {}).get("pos") or 0.0)
            x_spd, x_acc = self._axis_speed_accel(
                1, int(round(cfg.max_x_vel_mm_s * 10.0)), cfg.x_accel)
            z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
            self._move_xzr(cur_x0, cur_z0, target_r,
                           x_spd, x_acc, z_spd, z_acc, r_spd, r_acc, self._cancel)
            arm = self._read_arm_state() or {}
            final_r = float((arm.get("2") or arm.get(2) or {}).get("pos") or target_r)
        return final_r

    def _scan_material_by_r(self, cfg: ChassisArmServoConfig, color_id: int) -> bool:
        """观测位看不到料时，让 R 轴按步长左右扫，找到料就停在那个位置。

        转盘每次停的角度不同，物料可能落在视野外。这里在观测高度安全地转动 R，
        每个候选角取一帧，看到合格物料就停；找不到就回观测位。
        """
        z = max(Z_ROTATE_SAFE_MIN_MM, cfg.safe_z_mm)
        base_r = cfg.observe_r_deg
        step = abs(cfg.r_scan_step_deg)
        offsets: list[float] = []
        for i in range(1, max(1, int(cfg.r_scan_max_steps)) + 1):
            offsets.append(step * i)
            offsets.append(-step * i)
        tried = 0
        for off in offsets:
            r = base_r + off
            if r > cfg.r_max_deg or r < cfg.r_min_deg:
                continue
            tried += 1
            self._set_state(state="servo_arm",
                            detail=f"视野内没看到物料，扫描 R={r:.0f}°")
            self._move_xzr_tuned(cfg.observe_x_mm, z, r, cfg)
            self._sleep_cancelable(cfg.r_scan_settle_s)
            mat, _u, _v, _rx = self._read_target_once(
                cfg, color_id, self._now() - 1.0, 1.0)
            if mat is not None:
                self._set_state(state="servo_arm",
                                detail=f"扫描到物料（R={r:.0f}°），开始伺服修正")
                return True
            if self._cancel.is_set():
                break
        self._set_state(state="servo_arm",
                        detail=f"扫描 {tried} 个角度没找到物料，回观测位")
        self._move_xzr_tuned(cfg.observe_x_mm, z, base_r, cfg)
        return False

    def _auto_calibrate_jacobian(self, cfg: ChassisArmServoConfig, color_id: int) -> bool:
        """现场实测“臂动作→物料像素”的映射系数（自适应标定）。

        相机/夹爪的机械关系一变，写死的 arm_jac_* 就失效，修正会越走越偏。
        这里在当前位姿做两次小探测：X 走一小步、R 转一小步，各测一次物料像素
        位移，直接算出 du/dX、dv/dX、du/dR、dv/dR。测完回到原位。
        """
        def measure(tag: str) -> tuple[float, float] | None:
            self._sleep_cancelable(cfg.jac_probe_settle_s)
            mat, u, v, _rx = self._read_target_once(cfg, color_id, self._now() - 1.0, 1.2)
            if mat is None:
                return None
            return (u, v)

        p0 = measure("基准")
        if p0 is None:
            return False
        arm = self._read_arm_state() or {}
        x0 = float((arm.get("1") or arm.get(1) or {}).get("pos") or 0.0)
        z0 = float((arm.get("0") or arm.get(0) or {}).get("pos") or 0.0)
        r0 = float((arm.get("2") or arm.get(2) or {}).get("pos") or 0.0)
        spe = self._xzr_speeds(cfg)

        self._set_state(state="servo_arm", detail="自适应标定：X 探测中…")
        dx = cfg.jac_probe_dx_mm
        if x0 + dx > cfg.x_max_mm:
            dx = -dx
        self._move_xzr(x0 + dx, z0, r0, *spe, self._cancel)
        p1 = measure("X")
        self._move_xzr(x0, z0, r0, *spe, self._cancel)
        if p1 is None or abs(dx) < 1e-6:
            return False

        self._set_state(state="servo_arm", detail="自适应标定：R 探测中…")
        dr = cfg.jac_probe_dr_deg
        if r0 + dr > cfg.r_max_deg:
            dr = -dr
        self._move_xzr(x0, z0, r0 + dr, *spe, self._cancel)
        p2 = measure("R")
        self._move_xzr(x0, z0, r0, *spe, self._cancel)
        if p2 is None or abs(dr) < 1e-6:
            return False

        du_dx = (p1[0] - p0[0]) / dx
        dv_dx = (p1[1] - p0[1]) / dx
        du_dr = (p2[0] - p0[0]) / dr
        dv_dr = (p2[1] - p0[1]) / dr
        # 合理性检查：系数太小/太大说明探测期间目标丢了或动了，别覆盖原值
        det = du_dx * dv_dr - dv_dx * du_dr
        if abs(du_dr) < 0.3 or abs(dv_dx) < 0.3 or abs(det) < 1.0:
            self._set_state(
                state="servo_arm",
                detail=(f"自适应标定结果异常（du/dR={du_dr:.2f} dv/dX={dv_dx:.2f} "
                        f"det={det:.1f}），沿用原系数"),
            )
            return False
        cfg.arm_jac_du_dx = du_dx
        cfg.arm_jac_dv_dx = dv_dx
        cfg.arm_jac_du_dr = du_dr
        cfg.arm_jac_dv_dr = dv_dr
        self._set_state(
            state="servo_arm",
            detail=(f"自适应标定完成：du/dX={du_dx:+.2f} dv/dX={dv_dx:+.2f} "
                    f"du/dR={du_dr:+.2f} dv/dR={dv_dr:+.2f}"),
        )
        return True

    def _material_radius_ok(self, cfg: ChassisArmServoConfig, mat: dict) -> bool:
        """物料半径必须落在目标带内：排除被推倒、侧躺和远距离误检的小圆。"""
        if cfg.target_radius_min_px <= 0.0 and cfg.target_radius_max_px >= 5000.0:
            return True
        try:
            rad = float(mat.get("radius") or mat.get("radius_px") or 0.0)
        except (TypeError, ValueError):
            return False
        if rad <= 0.0:
            return True                      # 没有半径信息就不拦
        return cfg.target_radius_min_px <= rad <= cfg.target_radius_max_px

    def _detect_circle_center(
        self, cfg: ChassisArmServoConfig, switch_mode: bool = True,
    ) -> tuple[float, float, float, float] | None:
        """检测转盘圆心。优先用视觉节点自己的“稳定帧”（它内部做了多帧稳定判定），
        拿不到稳定帧时才退回本地多帧聚类。返回 (cx, cy, r_px, conf)。
        """
        deadline = self._now() + max(0.3, cfg.circle_detect_timeout_s)
        if switch_mode:
            self._set_vision_mode("turntable", True)
        samples: list[tuple[float, float, float, float]] = []
        stable_hit: tuple[float, float, float, float] | None = None
        try:
            while True:
                self._check_cancel()
                tt, _rx = self._read_turntable() or (None, None)
                if tt and tt.get("detected"):
                    cen = tt.get("center") or {}
                    cx = float(tt.get("center_x_px") or cen.get("x") or 0.0)
                    cy = float(tt.get("center_y_px") or cen.get("y") or 0.0)
                    rr = float(tt.get("radius_px") or 0.0)
                    cf = float(tt.get("confidence") or 0.0)
                    arc = float(tt.get("visible_arc_deg") or 0.0)
                    if rr > 50.0 and cf >= cfg.circle_conf_min:
                        samples.append((cx, cy, rr, arc))
                        # 视觉节点判定稳定的帧直接用，不再自己猜
                        if bool(tt.get("stable")):
                            stable_hit = (cx, cy, rr, cf)
                            break
                if self._now() > deadline:
                    break
                self._sleep(0.04)
        finally:
            if switch_mode:
                self._set_vision_mode("material", False)

        if stable_hit is not None:
            return stable_hit
        if not samples:
            return None
        # 退路：本地聚类取出现最多的那一簇
        clusters: list[list[tuple[float, float, float, float]]] = []
        for sp in samples:
            for cl in clusters:
                ref = cl[0]
                if (math.hypot(sp[0] - ref[0], sp[1] - ref[1]) <= 70.0
                        and abs(sp[2] - ref[2]) <= 90.0):
                    cl.append(sp)
                    break
            else:
                clusters.append([sp])
        best_cl = max(clusters, key=len)
        if len(best_cl) < 3:
            return None
        xs = sorted(sp[0] for sp in best_cl)
        ys = sorted(sp[1] for sp in best_cl)
        rs = sorted(sp[2] for sp in best_cl)
        arcs = sorted(sp[3] for sp in best_cl)
        mid = len(best_cl) // 2
        if arcs[mid] < 80.0:
            return None
        return (xs[mid], ys[mid], rs[mid], round(len(best_cl) / max(1, len(samples)), 2))

    def _select_material(
        self, cfg: ChassisArmServoConfig, mats: list[dict], color_id: int,
    ) -> tuple[float, dict, int, float, float] | None:
        """从候选里挑目标物料。

        盘上有多颗料时，按“离夹爪中心最近”挑会在修正后换目标（修正完另一颗
        反而更近），导致往错方向修、最后抓空。所以一旦锁定目标，后续都按
        “离锁定位置最近且同色”挑，保证始终追同一颗。
        """
        lock = getattr(self, "_target_lock", None)
        best = None
        for m in mats:
            cid = int(m.get("color_id") or 0)
            if not ((color_id == 0 and cid in (1, 2, 3, 4, 5, 6)) or cid == color_id):
                continue
            if not self._material_radius_ok(cfg, m):
                continue
            mu = float(m.get("center_x") or 0.0)
            mv = float(m.get("center_y") or 0.0)
            if lock is not None:
                lu, lv, lcid = lock
                if color_id == 0 and lcid and cid != lcid:
                    continue
                d_lock = math.hypot(mu - lu, mv - lv)
                if d_lock > cfg.confirm_match_max_px:
                    continue
                score = d_lock
            else:
                score = math.hypot(mu - cfg.target_u, mv - cfg.target_v)
            if best is None or score < best[0]:
                best = (score, m, cid, mu, mv)
        return best

    def _read_target_once(
        self, cfg: ChassisArmServoConfig, color_id: int, newer_than: float | None,
        wait_s: float,
    ) -> tuple[dict | None, float, float, float | None]:
        """等一帧“比 newer_than 更新”的画面，返回当前锁定的目标物料。"""
        deadline = self._now() + max(0.05, wait_s)
        while True:
            self._check_cancel()
            mats, rx = self._read_materials()
            if mats and rx is not None and (newer_than is None or rx > newer_than + 0.004):
                best = self._select_material(cfg, mats, color_id)
                if best is not None:
                    return best[1], best[3], best[4], rx
            if self._now() > deadline:
                return None, 0.0, 0.0, None
            self._sleep(0.02)

    def _run_confirm_grab(
        self,
        cfg: ChassisArmServoConfig,
        mode: str,
        color_id: int,
        slot: int,
        t_start: float,
        circle: tuple[float, float, float] | None,
        tt_err: tuple[float | None, float | None],
        mark_descent: Callable[[], None],
        *,
        finalize_state: bool = True,
        place_in_tray_override: bool | None = None,
        return_to_observe: bool = False,
        label_prefix: str = "",
    ) -> dict[str, Any]:
        """单帧确认抓取：固定观测位量一次偏差 →（必要时一次修正）→ 下压抓取。

        相机随臂动，所以只在“臂停在固定观测位”那一刻量像素；量到之后不做
        持续跟踪，也不再解算极坐标，最多做一次雅可比修正就下压。
        """
        self._set_vision_mode("material", False)
        self._target_lock = None      # 本轮重新锁定目标，避免串到上一轮
        obs_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.safe_z_mm)
        self._set_state(state="servo_arm",
                        detail=f"{label_prefix}臂到固定观测位，等转盘停稳")
        arm_now = self._read_arm_state() or {}
        ax = float((arm_now.get("1") or arm_now.get(1) or {}).get("pos") or 0.0)
        az = float((arm_now.get("0") or arm_now.get(0) or {}).get("pos") or 0.0)
        ar = float((arm_now.get("2") or arm_now.get(2) or {}).get("pos") or 0.0)
        if (abs(ax - cfg.observe_x_mm) > 1.5 or abs(az - obs_z) > 1.5
                or abs(_wrap_deg(ar - cfg.observe_r_deg)) > 1.5):
            self._move_xzr_tuned(cfg.observe_x_mm, obs_z, cfg.observe_r_deg, cfg)
        self._open_for_observation(cfg)

        # 第 2 步：检测转盘圆心（外圆拟合），确认料在盘上、给出参照
        circle_uvr: tuple[float, float, float, float] | None = None
        if cfg.circle_detect_enabled:
            self._set_state(state="servo_arm", detail="检测转盘圆心…")
            circle_uvr = self._detect_circle_center(cfg)
            if circle_uvr is not None:
                self._set_state(
                    state="servo_arm",
                    detail=(f"圆心 ({circle_uvr[0]:.0f},{circle_uvr[1]:.0f}) "
                            f"半径 {circle_uvr[2]:.0f}px 置信 {circle_uvr[3]:.2f}，等料停稳"),
                )
            else:
                self._set_state(state="servo_arm", detail="没检测到圆心，直接等料停稳")
            # 把圆心结果写进返回，便于外部确认这一步真的执行了
            if circle_uvr is not None:
                self._last_circle = {
                    "cx": round(circle_uvr[0], 1), "cy": round(circle_uvr[1], 1),
                    "radius_px": round(circle_uvr[2], 1), "conf": round(circle_uvr[3], 3),
                }
            else:
                self._last_circle = None

        # 转盘每次停的角度不同：视野里没有料就先扫描 R 找人
        if cfg.r_scan_enabled:
            pre = self._read_target_once(cfg, color_id, self._now() - 1.0, 1.0)[0]
            if pre is None and not self._scan_material_by_r(cfg, color_id):
                raise RuntimeError("no_material_in_view")

        # 等停之前就锁定一颗料：否则每帧都按“离夹爪中心最近”重挑，
        # 盘上有好几颗时目标会在帧间跳变，测速直接被污染（实测跳到 585px/s，
        # 于是永远判不出“停稳”）。锁死一颗之后速度才是真实的。
        if self._target_lock is None:
            _mats0, _ = self._read_materials()
            if _mats0:
                _pre0 = self._select_material(cfg, _mats0, color_id)
                if _pre0 is not None:
                    self._target_lock = (_pre0[3], _pre0[4], _pre0[2])
                    self._set_state(
                        state="servo_arm",
                        detail=(f"锁定目标：色 {_pre0[2]} @ "
                                f"({_pre0[3]:.0f},{_pre0[4]:.0f})，等它停稳"),
                    )

        # 自适应：相机/夹爪机械关系变了，写死的映射系数就失效。抓取前现场实测一次。
        if cfg.auto_jacobian:
            try:
                self._auto_calibrate_jacobian(cfg, color_id)
            except Exception as exc:                      # noqa: BLE001
                self._set_state(state="servo_arm",
                                detail=f"自适应标定跳过：{exc}")

        deadline = self._now() + cfg.confirm_wait_timeout_s
        attempts = 0
        err = corrected = False
        eu = ev = 0.0
        mat = None
        while True:
            attempts += 1
            # 每次重试都重新计时：复用最初的 deadline 会让“修正→复检不过→再来一次”
            # 直接撞上已过期的预算，表现为明明一直在动却瞬间报超时。
            deadline = self._now() + cfg.confirm_wait_timeout_s
            mat, mu, mv, mat_rx = self._wait_stopped_target(cfg, color_id, deadline)
            if mat is not None and self._target_lock is None:
                # 第一次量到就锁定这颗料，后面始终追它（盘上有好几颗时不会串）
                self._target_lock = (mu, mv, int(mat.get("color_id") or 0))
            eu = cfg.target_u - mu
            ev = cfg.target_v - mv
            err = math.hypot(eu, ev)
            # 预测：料在动就用两帧算像素速度，瞄“lead 秒后”的位置。
            # 注意：这条链路是“等料停稳才抓”，停稳后 speed≈0，预测用不上，
            # 所以只在允许抓运动目标时才走这里，避免白等一帧。
            if (cfg.predict_enabled and cfg.grab_while_moving and cfg.predict_lead_s > 0.0
                    and err > cfg.confirm_tol_px and mat_rx is not None):
                _m2p, u2p, v2p, rx2p = self._read_target_once(
                    cfg, color_id, mat_rx, 0.7)
                if _m2p is not None and rx2p is not None and rx2p > mat_rx:
                    dtp = max(0.04, rx2p - mat_rx)
                    vx_p = (u2p - mu) / dtp
                    vy_p = (v2p - mv) / dtp
                    speed_p = math.hypot(vx_p, vy_p)
                    if speed_p > cfg.stop_speed_px_s:
                        pu = u2p + vx_p * cfg.predict_lead_s
                        pv = v2p + vy_p * cfg.predict_lead_s
                        self._target_lock = (u2p, v2p,
                                             int(_m2p.get("color_id") or 0))
                        self._set_state(
                            state="servo_arm",
                            detail=(f"预测：料在以 {speed_p:.0f}px/s 移动，"
                                    f"瞄 {cfg.predict_lead_s:.2f}s 后的位置"),
                        )
                        eu = cfg.target_u - pu
                        ev = cfg.target_v - pv
                        err = math.hypot(eu, ev)
            corrected = False
            # 偏差大时一次修正（受单步限幅）不够：测一次→修一次→再测，迭代到收敛
            for _it in range(max(1, int(cfg.confirm_max_correct_iters))):
                if not (err > cfg.confirm_tol_px and cfg.one_shot_correct):
                    break
                arm = self._read_arm_state() or {}
                cur_x = float((arm.get("1") or arm.get(1) or {}).get("pos") or 0.0)
                cur_z = float((arm.get("0") or arm.get(0) or {}).get("pos") or 0.0)
                cur_r = float((arm.get("2") or arm.get(2) or {}).get("pos") or 0.0)
                d_x, d_r, ok = self._solve_arm_jacobian(eu, ev, cfg)
                if ok:
                    new_x = _clamp(cur_x + d_x, cfg.x_min_mm, cfg.x_max_mm)
                    new_r = _clamp(cur_r + d_r, cfg.r_min_deg, cfg.r_max_deg)
                    self._set_state(
                        state="servo_arm",
                        detail=(f"{label_prefix}单帧确认偏差 {err:.0f}px，一次修正 "
                                f"X {cur_x:.1f}->{new_x:.1f}mm R {cur_r:.1f}->{new_r:.1f}°"),
                    )
                    if (cfg.use_r_velocity_servo
                            and 0.0 < abs(_wrap_deg(new_r - cur_r)) <= cfg.r_servo_max_move_deg):
                        # 小角度修正走速度模式 P 环：位置模式会因惯性回摆 0.6~1.3°，
                        # 速度环能精确落在目标上（实测 0.07°）。
                        self._move_xzr(cur_x, cur_z, cur_r,
                                       *self._xzr_speeds(cfg), self._cancel)
                        self._servo_r_velocity(cfg, new_r)
                    else:
                        self._move_xzr_tuned(new_x, cur_z, new_r, cfg)
                    corrected = True
                    # 惯性：到目标后还会再动一下，等停稳并确认落点
                    self._settle_rotation(cfg, new_r, new_x, cur_z)
                    mat_rx = self._now()
                    # 只有还需要下一次迭代时才重新量（否则白等一帧）
                    if _it + 1 >= max(1, int(cfg.confirm_max_correct_iters)):
                        break
                    # 重新量一次，看修正后收敛了多少
                    _m4, u4, v4, rx4 = self._read_target_once(cfg, color_id, mat_rx, cfg.verify_wait_s)
                    if _m4 is None:
                        break
                    self._target_lock = (u4, v4, int(_m4.get("color_id") or 0)
                                         or (self._target_lock[2] if self._target_lock else 0))
                    eu = cfg.target_u - u4
                    ev = cfg.target_v - v4
                    err = math.hypot(eu, ev)
                    mat_rx = self._now()

            # (A) 真正下压前再读一帧确认：转盘可能刚又转起来了。
            #     偏差本来就很小时跳过这一步，省一次取帧等待。
            if cfg.fast_verify_skip_px > 0.0 and err <= cfg.fast_verify_skip_px:
                self._set_state(
                    state="descending_grab",
                    detail=(f"{label_prefix}偏差 {err:.0f}px 已在快通带内，跳过复检直接下压"),
                )
                break
            _m2, u2, v2, rx2 = self._read_target_once(cfg, color_id, mat_rx, cfg.verify_wait_s)
            if _m2 is None:
                err2 = float("nan")
                ok2 = False
            else:
                err2 = math.hypot(cfg.target_u - u2, cfg.target_v - v2)
                ok2 = err2 <= cfg.pre_descent_tol_px
            if not ok2 and attempts <= cfg.pre_descent_retries:
                self._set_state(
                    state="servo_arm",
                    detail=(f"{label_prefix}下压前复检不通过（偏差 {err2:.0f}px 或目标丢失），"
                            f"放弃本次下压、重新等停 ({attempts}/{cfg.pre_descent_retries + 1})"),
                )
                continue
            break

        self._set_state(
            state="descending_grab",
            detail=f"{label_prefix}下压前复检通过，按设定高度下压 Z -> {cfg.grab_z_mm:.2f}mm",
        )
        mark_descent()
        z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)

        # (B) 下压中途检查点：先降到 check 高度，再确认一次。
        # 只有“目标仍然可见但明显移动了”才中止——目标只是从视野里消失时无法
        # 区分是转盘转了还是视场变了，继续下压（宁可抓，也不误判中止）。
        check_z = float(cfg.descent_check_z_mm)
        if check_z > cfg.grab_z_mm + 2.0:
            self._move_axis(0, check_z, z_spd, z_acc, 1.0, cfg.descent_timeout_s, self._cancel)
            _m3, u3, v3, _rx3 = self._read_target_once(cfg, color_id, None, cfg.verify_wait_s)
            if _m3 is None:
                self._set_state(
                    state="descending_grab",
                    detail=(f"{label_prefix}检查点 Z={check_z:.0f}: 目标已不在视野，无法判定，继续下压"),
                )
            else:
                err3 = math.hypot(cfg.target_u - u3, cfg.target_v - v3)
                if err3 > cfg.descent_abort_tol_px:
                    self._set_state(
                        state="lifting",
                        detail=(f"{label_prefix}下降中目标明显移动（偏差 {err3:.0f}px），"
                                f"中止抓取并抬回 {cfg.safe_z_mm:.1f}mm"),
                    )
                    self._move_axis(0, cfg.safe_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)
                    raise RuntimeError("descent_target_moved")
        self._move_axis(0, cfg.grab_z_mm, z_spd, z_acc, 1.0, cfg.descent_timeout_s, self._cancel)

        return self._finish_grab_and_place(
            cfg, mode, color_id, slot, t_start,
            {
                "confirm_err_px": round(err, 1),
                "confirm_err_u_px": round(eu, 1),
                "confirm_err_v_px": round(ev, 1),
                "confirm_corrected": corrected,
                "confirm_color_id": int(mat.get("color_id") or 0),
                "circle": getattr(self, "_last_circle", None),
            },
            finalize_state=finalize_state,
            place_in_tray_override=place_in_tray_override,
            return_to_observe=return_to_observe,
            label_prefix=label_prefix,
        )

    def _pick_arm_target(
        self, cfg: ChassisArmServoConfig, color_id: int,
    ) -> tuple[dict | None, float, float, float | None]:
        """挑一个离夹爪中心最近的物料，返回 (物料, 当前臂X, 当前臂R, 该帧接收时间)。"""
        arm = self._read_arm_state() or {}
        cur_x = float((arm.get("1") or arm.get(1) or {}).get("pos") or 0.0)
        cur_r = float((arm.get("2") or arm.get(2) or {}).get("pos") or 0.0)
        mats, mat_rx = self._read_materials()
        best = None
        for m in (mats or []):
            cid_m = int(m.get("color_id") or 0)
            if not ((color_id == 0 and cid_m in (1, 2, 3, 4, 5, 6)) or cid_m == color_id):
                continue
            mu = float(m.get("center_x") or 0.0)
            mv = float(m.get("center_y") or 0.0)
            dist = math.hypot(mu - cfg.target_u, mv - cfg.target_v)
            if best is None or dist < best[0]:
                best = (dist, m)
        return (best[1] if best else None), cur_x, cur_r, mat_rx

    def _run_arm_jacobian_grab(
        self,
        cfg: ChassisArmServoConfig,
        mode: str,
        color_id: int,
        slot: int,
        t_start: float,
        circle: tuple[float, float, float] | None,
        tt_err: tuple[float | None, float | None],
        mark_descent: Callable[[], None],
        *,
        finalize_state: bool = True,
        place_in_tray_override: bool | None = None,
        return_to_observe: bool = False,
        label_prefix: str = "",
    ) -> dict[str, Any]:
        """阶段 2：用实测雅可比把物料伺服到夹爪中心，然后下压抓取。

        为什么迭代而不是一次算完：雅可比只在观测位附近线性有效，物料离得远时
        一次反解会有非线性残差；每动一步重新测一次，残差会单调收敛。
        """
        # 切到物料识别。这里 reset=False：强制重置检测器会多花约 1s 才出第一帧，
        # 停转后的窗口里等不起。
        self._set_vision_mode("material", False)
        self._set_state(state="servo_arm", detail=f"{label_prefix}视觉伺服机械臂到夹爪中心...")

        loop_start = self._now()
        target_mat = None
        cur_x = cur_r = 0.0
        last_eu = last_ev = 0.0
        prev_uv: tuple[float, float, float] | None = None
        stop_since: float | None = None
        saturated = 0
        shifts_done = 0
        obs = _Observer2D()
        track_deadline = loop_start + max(1.0, cfg.below_wait_timeout_s)

        # 跟踪式伺服：转盘还在转的时候就让臂跟着目标走，停稳的瞬间只剩“下压+合爪”，
        # 这样才能把「停转后 4 秒内抓完」做出来。
        while True:
            self._check_cancel()
            self._publish_cmd_vel(0.0, 0.0, 0.0)
            now = self._now()
            arm = self._read_arm_state() or {}
            z_info = arm.get("0") or arm.get(0) or {}
            if not z_info.get("homed"):
                raise RuntimeError("arm_unhomed")
            cur_z = float(z_info.get("pos") or 0.0)
            if cur_z < (Z_ROTATE_SAFE_MIN_MM - 5.0):
                raise RuntimeError(f"z_below_safe_height ({cur_z:.1f}mm)")

            target_mat, cur_x, cur_r, mat_rx = self._pick_arm_target(cfg, color_id)
            if target_mat is None:
                prev_uv = None
                stop_since = None
                if (now - loop_start) > cfg.below_wait_timeout_s:
                    raise RuntimeError("below_center_wait_timeout")
                self._sleep(cfg.loop_dt_s)
                continue

            mu = float(target_mat["center_x"])
            mv = float(target_mat["center_y"])
            # 用 alpha-beta 观测器平滑位置并估计速度：直接拿相邻两帧差分会把检测
            # 抖动（±几十 px）当速度，导致“停稳”判据永远不成立（实测白磨 12s）。
            if mat_rx is not None:
                u_hat, v_hat, vu_hat, vv_hat = obs.update(
                    mu, mv, mat_rx, cfg.vision_alpha, cfg.vision_timeout_s,
                )
                obs_spd = math.hypot(vu_hat, vv_hat)
            else:
                obs.reset()
                u_hat, v_hat, obs_spd = mu, mv, None
            eu = cfg.target_u - u_hat
            ev = cfg.target_v - v_hat
            last_eu, last_ev = eu, ev
            err = math.hypot(eu, ev)

            speed_px_s = obs_spd
            if mat_rx is not None:
                prev_uv = (mu, mv, mat_rx)

            if speed_px_s is not None and speed_px_s <= cfg.stop_speed_px_s:
                if stop_since is None:
                    stop_since = now
            else:
                stop_since = None
            stop_elapsed = 0.0 if stop_since is None else max(0.0, now - stop_since)

            self._set_state(
                live={
                    **self._empty_live(),
                    "servo_err_px": round(err, 1),
                    "err_u_px": round(eu, 1),
                    "err_v_px": round(ev, 1),
                    "target_speed_px_s": round(speed_px_s, 1) if speed_px_s is not None else None,
                    "stop_elapsed_s": round(stop_elapsed, 2),
                    "cur_x_mm": round(cur_x, 2),
                    "cur_r_deg": round(cur_r, 2),
                    "cur_z_mm": round(cur_z, 2),
                    "target_visible": True,
                },
                detail=(f"{label_prefix}跟踪目标 残差 {err:.0f}px (du={eu:+.0f} dv={ev:+.0f}) "
                        f"速度 {(speed_px_s or 0.0):.0f}px/s "
                        + (f"已停稳 {stop_elapsed:.1f}s" if stop_since is not None else "转动中")),
            )

            # ---- 转盘一直在转：不追，做一次“提前量预判”后一步走位再下压 ----
            # 追逐会让 R 轴大幅摆动并触发下位机运动超时（实测把 R 轴拉成 TIMEOUT），
            # 所以这里改成：按测得速度预测 T_lead 秒后物料会到哪，一次走到位。
            if (cfg.lead_grab_enabled and not cfg.track_while_moving
                    and speed_px_s is not None and speed_px_s > cfg.stop_speed_px_s):
                t_lead = cfg.lead_grab_time_s
                pred_u = u_hat + vu_hat * t_lead
                pred_v = v_hat + vv_hat * t_lead
                eu_lead = cfg.target_u - pred_u
                ev_lead = cfg.target_v - pred_v
                lead_err = math.hypot(eu_lead, ev_lead)
                self._set_state(
                    live={
                        **self._empty_live(),
                        "servo_err_px": round(err, 1),
                        "lead_err_px": round(lead_err, 1),
                        "target_speed_px_s": round(speed_px_s, 1),
                        "cur_x_mm": round(cur_x, 2),
                        "cur_r_deg": round(cur_r, 2),
                        "cur_z_mm": round(cur_z, 2),
                        "target_visible": True,
                    },
                    detail=(f"预判抓取: 目标 {speed_px_s:.0f}px/s, {t_lead:.2f}s 后偏差 "
                            f"{lead_err:.0f}px (窗口 {cfg.lead_grab_window_px:.0f}px)"),
                )
                if lead_err <= cfg.lead_grab_window_px:
                    d_x, d_r, ok = self._solve_arm_jacobian(eu_lead, ev_lead, cfg)
                    if ok:
                        fire_x = _clamp(cur_x + d_x, cfg.x_min_mm, cfg.x_max_mm)
                        fire_r = _clamp(cur_r + d_r, cfg.r_min_deg, cfg.r_max_deg)
                        self._move_xzr_tuned(fire_x, cur_z, fire_r, cfg)
                        last_eu, last_ev = eu_lead, ev_lead
                        break
                if (now - loop_start) > cfg.lead_grab_max_wait_s:
                    raise RuntimeError("lead_grab_timeout")
                self._sleep(cfg.loop_dt_s)
                continue

            # 抓取判据：目标已停稳（或本来静止） + 已落在夹爪中心容差内
            if err <= cfg.arm_servo_tol_px and stop_elapsed >= cfg.stop_confirm_s:
                break

            can_move = bool(cfg.track_while_moving) or (stop_since is not None)
            if can_move and err > cfg.track_tol_px:
                d_x, d_r, ok = self._solve_arm_jacobian(eu, ev, cfg)
                if not ok:
                    raise RuntimeError("arm_jacobian_singular")
                new_x = _clamp(cur_x + d_x, cfg.x_min_mm, cfg.x_max_mm)
                new_r = _clamp(cur_r + d_r, cfg.r_min_deg, cfg.r_max_deg)
                if abs(new_x - cur_x) < 0.05 and abs(new_r - cur_r) < 0.05:
                    raise RuntimeError(f"arm_servo_blocked (err={err:.0f}px, 行程到限)")
                # X 顶在行程端、残差又不再变小时：说明“车距/基准”没给臂留余量。
                # 注意：只有 R 也几乎没活要干时才算“X 饱和”——否则 R 的大幅换向
                # 期间 X 也会被夹在下限，那不是缺余量，误判会白退车。
                if abs(new_x - cur_x) < 0.2 and abs(new_r - cur_r) < 1.0:
                    saturated += 1
                else:
                    saturated = 0
                if saturated >= 2:
                    if shifts_done >= cfg.x_sat_max_retries or cfg.x_sat_shift_mm <= 0.0:
                        raise RuntimeError(
                            f"arm_x_saturated (X={cur_x:.1f}mm 已到行程端, err={err:.0f}px, "
                            f"已自动退 {shifts_done} 次)"
                        )
                    shifts_done += 1
                    self._set_state(
                        state="chassis_shift",
                        detail=(f"X 顶到行程端，底盘沿 {cfg.x_sat_shift_deg:.0f}° 退 "
                                f"{cfg.x_sat_shift_mm:.0f}mm 后重试 "
                                f"({shifts_done}/{cfg.x_sat_max_retries})"),
                    )
                    ok_mot, _msg_mot = self._set_motion_enabled(True)
                    try:
                        if ok_mot:
                            self._chassis_step(cfg, cfg.x_sat_shift_deg, cfg.x_sat_shift_mm)
                    finally:
                        if ok_mot:
                            self._set_motion_enabled(False)   # 退完就不再让底盘动
                    self._sleep_cancelable(0.25)
                    obs.reset()
                    prev_uv = None
                    stop_since = None
                    saturated = 0
                    continue
                self._move_xzr_tuned(new_x, cur_z, new_r, cfg)

            if now > track_deadline:
                raise RuntimeError("arm_track_timeout")
            self._sleep(cfg.loop_dt_s)

        if target_mat is None:
            raise RuntimeError("below_center_wait_timeout")

        err = math.hypot(last_eu, last_ev)
        if err > cfg.arm_servo_tol_px * 2.0:
            raise RuntimeError(f"arm_servo_not_converged ({err:.0f}px)")

        self._set_state(
            state="descending_grab",
            detail=(f"{label_prefix}已对准(残差 {err:.0f}px) 按设定高度下压 Z -> {cfg.grab_z_mm:.2f}mm"),
        )
        mark_descent()
        z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
        self._move_axis(0, cfg.grab_z_mm, z_spd, z_acc, 1.0, cfg.descent_timeout_s, self._cancel)

        return self._finish_grab_and_place(
            cfg, mode, color_id, slot, t_start,
            {
                "last_err_u_px": round(last_eu, 1),
                "last_err_v_px": round(last_ev, 1),
                "servo_final_err_px": round(err, 1),
                "servo_grab_x_mm": round(cur_x, 2),
                "servo_grab_r_deg": round(cur_r, 2),
                "tt_center_u_px": round(circle[0], 1) if circle else None,
                "tt_center_v_px": round(circle[1], 1) if circle else None,
                "tt_err_u_px": round(tt_err[0], 1) if tt_err[0] is not None else None,
                "tt_err_v_px": round(tt_err[1], 1) if tt_err[1] is not None else None,
            },
            finalize_state=finalize_state,
            place_in_tray_override=place_in_tray_override,
            return_to_observe=return_to_observe,
            label_prefix=label_prefix,
        )

    def _run_below_center_solve_and_grab(
        self,
        cfg: ChassisArmServoConfig,
        mode: str,
        color_id: int,
        slot: int,
        t_start: float,
        circle: tuple[float, float, float],
        tt_err: tuple[float | None, float | None],
        mark_descent: Callable[[], None],
        *,
        finalize_state: bool = True,
        place_in_tray_override: bool | None = None,
        return_to_observe: bool = False,
        label_prefix: str = "",
    ) -> dict[str, Any]:
        """Stage 2+3: 等目标停稳后，单帧确认偏差并抓取（默认链路）。"""
        # 相机随臂动，不做极坐标解算、不做持续跟踪：固定观测位量一次，
        # 偏差在窗口内直接下压，超出就做一次雅可比修正再下压。
        if cfg.confirm_grab_mode and mode != "solve_preview":
            return self._run_confirm_grab(
                cfg, mode, color_id, slot, t_start, circle, tt_err, mark_descent,
                finalize_state=finalize_state,
                place_in_tray_override=place_in_tray_override,
                return_to_observe=return_to_observe,
                label_prefix=label_prefix,
            )
        # 旧的极坐标解算路径（保留作对比/兜底）
        # 默认走「实测雅可比 + 迭代视觉伺服」：解析式依赖 polar_l0/px_per_mm/符号三个
        # 未标定常数，落点会偏；实测映射按像素闭环，落点靠视觉收敛。
        if cfg.use_arm_jacobian and mode != "solve_preview":
            return self._run_arm_jacobian_grab(
                cfg, mode, color_id, slot, t_start, circle, tt_err, mark_descent,
                finalize_state=finalize_state,
                place_in_tray_override=place_in_tray_override,
                return_to_observe=return_to_observe,
                label_prefix=label_prefix,
            )
        cx_tt, cy_tt, r_tt = circle
        arm_obs = self._read_arm_state() or {}
        obs_x_cur = float((arm_obs.get("1") or arm_obs.get(1) or {}).get("pos", cfg.observe_x_mm))
        obs_r_cur = float((arm_obs.get("2") or arm_obs.get(2) or {}).get("pos", cfg.observe_r_deg))

        self._set_vision_mode("material", True)
        self._set_state(
            state="solving_below_center",
            detail=(
                f"{label_prefix}圆心({cx_tt:.0f},{cy_tt:.0f})下方解算(X/R) · "
                + ("实时预览" if mode == "solve_preview" else f"等待 [{_color_label(color_id)}] 停稳")
            ),
        )

        loop_start = self._now()
        still_anchor: tuple[float, float] | None = None
        still_since: float | None = None
        grab_x: float | None = None
        grab_r: float | None = None
        last_err_u, last_err_v = 0.0, 0.0
        prefer_v = max(cy_tt + cfg.below_min_dv_px, cfg.target_v)

        while True:
            self._check_cancel()
            now = self._now()
            arm = self._read_arm_state() or {}
            z_info = arm.get("0") or arm.get(0) or {}
            x_info = arm.get("1") or arm.get(1) or {}
            cur_z = float(z_info.get("pos") or 0.0)
            cur_x = float(x_info.get("pos") or 0.0)
            z_state = str(z_info.get("state_name") or "")
            x_state = str(x_info.get("state_name") or "")
            if z_state in ("FAULT", "TIMEOUT") or x_state in ("FAULT", "TIMEOUT"):
                raise RuntimeError(f"arm_fault (Z={z_state}, X={x_state})")
            if not z_info.get("homed") or not x_info.get("homed"):
                raise RuntimeError("arm_unhomed")
            if cur_z < (Z_ROTATE_SAFE_MIN_MM - 5.0):
                raise RuntimeError(f"z_below_safe_height ({cur_z:.1f}mm)")

            self._publish_cmd_vel(0.0, 0.0, 0.0)

            mats, mat_rx = self._read_materials()
            fresh = mat_rx is not None and mat_rx >= loop_start and (now - mat_rx) <= cfg.vision_timeout_s
            cands = []
            if fresh:
                for m in (mats or []):
                    cid_m = int(m.get("color_id") or 0)
                    if not ((color_id == 0 and cid_m in (1, 2, 3, 4, 5, 6)) or cid_m == color_id):
                        continue
                    if cfg.require_stable and not m.get("stable"):
                        continue
                    mu = float(m.get("center_x") or 0.0)
                    mv = float(m.get("center_y") or 0.0)
                    if is_below_turntable_center(
                        mu, mv, cx_tt, cy_tt, r_tt,
                        min_dv_px=cfg.below_min_dv_px,
                        half_width_px=cfg.below_half_width_px,
                        max_radius_ratio=cfg.below_max_radius_ratio,
                    ):
                        cands.append(m)

            target_mat = (
                min(
                    cands,
                    key=lambda m: (
                        math.hypot(float(m.get("center_x") or 0.0) - cx_tt, float(m.get("center_y") or 0.0) - prefer_v),
                        -float(m.get("area_px") or 0.0),
                    ),
                )
                if cands else None
            )

            solved_x: float | None = None
            solved_r: float | None = None
            in_bounds = False
            xr_reason = ""
            err_u, err_v = 0.0, 0.0
            target_visible = target_mat is not None

            if target_visible:
                mu = float(target_mat["center_x"])
                mv = float(target_mat["center_y"])
                err_u = mu - cfg.target_u
                err_v = mv - cfg.target_v
                last_err_u, last_err_v = err_u, err_v
                solved_x, solved_r, in_bounds, xr_reason = solve_below_center_xr(
                    mu, mv,
                    obs_x_mm=obs_x_cur,
                    obs_r_deg=obs_r_cur,
                    target_u=cx_tt,
                    target_v=cy_tt,
                    px_per_mm_u=cfg.px_per_mm_u,
                    px_per_mm_v=cfg.px_per_mm_v,
                    polar_l0_mm=cfg.polar_l0_mm,
                    sign_x=cfg.below_sign_x,
                    sign_r=cfg.sign_r,
                    x_min_mm=cfg.x_min_mm,
                    x_max_mm=cfg.x_max_mm,
                    r_min_deg=cfg.r_min_deg,
                    r_max_deg=cfg.r_max_deg,
                )
                if not in_bounds:
                    still_anchor = None
                    still_since = None
                elif still_anchor is None or math.hypot(mu - still_anchor[0], mv - still_anchor[1]) > cfg.still_px:
                    still_anchor = (mu, mv)
                    still_since = now
            else:
                still_anchor = None
                still_since = None

            still_elapsed = 0.0 if still_since is None else max(0.0, now - still_since)
            still_prog = _clamp(still_elapsed / max(cfg.still_dwell_s, 1e-3), 0.0, 1.0) if in_bounds else 0.0

            if not target_visible:
                detail_msg = f"{label_prefix}圆心({cx_tt:.0f},{cy_tt:.0f})下方暂未见 [{_color_label(color_id)}]，等待旋转进入..."
            elif not in_bounds:
                detail_msg = f"{label_prefix}解算超程 ({xr_reason}): X={solved_x:.1f}mm R={solved_r:.1f}°"
            else:
                detail_msg = (
                    f"{label_prefix}解算目标 X={solved_x:.2f}mm R={solved_r:.2f}° (Z={cfg.grab_z_mm:.2f}mm)"
                    + (f" 静止 {int(still_prog * 100)}%" if mode in ("full_grab", "grab_all") else " [实时预览]")
                )

            self._set_state(
                live={
                    **self._empty_live(),
                    "tt_detected": True,
                    "tt_radius_px": round(r_tt, 1),
                    "tt_center_u_px": round(cx_tt, 1),
                    "tt_center_v_px": round(cy_tt, 1),
                    "tt_err_u_px": round(tt_err[0], 1) if tt_err[0] is not None else None,
                    "tt_err_v_px": round(tt_err[1], 1) if tt_err[1] is not None else None,
                    "solved_x_mm": solved_x,
                    "solved_r_deg": solved_r,
                    "solved_in_bounds": in_bounds,
                    "solved_reason": xr_reason,
                    "still_progress": round(still_prog, 2),
                    "err_u_px": round(err_u, 1) if target_visible else None,
                    "err_v_px": round(err_v, 1) if target_visible else None,
                    "cur_z_mm": round(cur_z, 2),
                    "cur_x_mm": round(cur_x, 2),
                    "target_visible": target_visible,
                },
                detail=detail_msg,
            )

            if mode in ("full_grab", "grab_all"):
                if cfg.below_wait_timeout_s > 0.0 and (now - loop_start) > cfg.below_wait_timeout_s:
                    raise RuntimeError("below_center_wait_timeout")
                if target_visible and in_bounds and still_elapsed >= cfg.still_dwell_s and solved_x is not None and solved_r is not None:
                    grab_x = solved_x
                    grab_r = solved_r
                    break

            self._sleep(cfg.loop_dt_s)

        assert grab_x is not None and grab_r is not None
        self._set_state(
            state="moving_to_grab",
            detail=f"{label_prefix}移至解算抓料位 X={grab_x:.2f}mm R={grab_r:.2f}° (安全Z={cfg.safe_z_mm:.1f}mm)",
        )
        self._move_xzr_tuned(grab_x, cfg.safe_z_mm, grab_r, cfg)

        mark_descent()
        self._set_state(
            state="descending_grab",
            detail=f"{label_prefix}按设定高度下压抓料 Z -> {cfg.grab_z_mm:.2f}mm",
        )
        z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
        self._move_axis(0, cfg.grab_z_mm, z_spd, z_acc, 1.0, cfg.descent_timeout_s, self._cancel)

        return self._finish_grab_and_place(
            cfg, mode, color_id, slot, t_start,
            {
                "last_err_u_px": round(last_err_u, 1),
                "last_err_v_px": round(last_err_v, 1),
                "solved_x_mm": grab_x,
                "solved_r_deg": grab_r,
                "tt_center_u_px": round(cx_tt, 1),
                "tt_center_v_px": round(cy_tt, 1),
                "tt_err_u_px": round(tt_err[0], 1) if tt_err[0] is not None else None,
                "tt_err_v_px": round(tt_err[1], 1) if tt_err[1] is not None else None,
            },
            finalize_state=finalize_state,
            place_in_tray_override=place_in_tray_override,
            return_to_observe=return_to_observe,
            label_prefix=label_prefix,
        )

    def _run_grab_all(
        self,
        cfg: ChassisArmServoConfig,
        color_seq: list[int],
        start_slot: int,
        t_start: float,
        mark_descent: Callable[[], None],
    ) -> None:
        """Loop: observe -> align/latch circle -> grab below center -> place tray -> return observe -> repeat."""
        total = len(color_seq)
        picks: list[dict[str, Any]] = []
        cleared_early = False

        for idx, cur_color in enumerate(color_seq):
            self._check_cancel()
            cur_slot = (start_slot + idx) % 3
            prefix = f"[第 {idx + 1}/{total} 件] "
            with self._lock:
                self._batch_index = idx + 1
                self._batch_total = total
                self._color_id = cur_color
                self._active_slot = cur_slot

            if cfg.use_observe_pose:
                obs_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.observe_z_mm)
                self._set_state(
                    state="aligning_turntable",
                    detail=(
                        f"{prefix}移至观测位 X={cfg.observe_x_mm:.1f}mm "
                        f"R={cfg.observe_r_deg:.1f}° Z={obs_z:.1f}mm"
                    ),
                )
                self._move_xzr_tuned(cfg.observe_x_mm, obs_z, cfg.observe_r_deg, cfg)
            else:
                arm0 = self._read_arm_state() or {}
                z0 = arm0.get("0") or arm0.get(0) or {}
                cur_z0 = float(z0.get("pos") or 0.0) if z0 else 0.0
                if not z0 or cur_z0 < cfg.safe_z_mm - 1.5 or str(z0.get("state_name") or "") != "READY":
                    z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                    self._move_axis(0, cfg.safe_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)

            self._open_for_observation(cfg)

            tt_err: tuple[float | None, float | None] = (None, None)
            if cfg.confirm_grab_mode:
                # 单帧确认抓取不依赖转盘圆心：不对圆、不锁圆
                circle = (0.0, 0.0, 0.0)
            elif idx == 0 and cfg.align_turntable_first:
                ops_anchor = self._read_odom_pose()
                if cfg.require_ops and ops_anchor is None:
                    raise RuntimeError("ops_odom_unavailable")
                _new_anchor, tt_u, tt_v, circle = self._run_align_turntable(cfg, ops_anchor)
                tt_err = (tt_u, tt_v)
                if circle is None:
                    circle = self._latch_turntable_center(cfg)
            else:
                circle = self._latch_turntable_center(cfg)

            arm0 = self._read_arm_state() or {}
            z0 = arm0.get("0") or arm0.get(0) or {}
            cur_z0 = float(z0.get("pos") or 0.0) if z0 else 0.0
            if not z0 or abs(cur_z0 - cfg.safe_z_mm) > 1.5 or str(z0.get("state_name") or "") != "READY":
                z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                self._move_axis(0, cfg.safe_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)

            try:
                pick_res = self._run_below_center_solve_and_grab(
                    cfg, "grab_all", cur_color, cur_slot, self._now(),
                    circle, tt_err, mark_descent,
                    finalize_state=False,
                    place_in_tray_override=True,
                    return_to_observe=False,
                    label_prefix=prefix,
                )
            except RuntimeError as exc:
                if str(exc) == "below_center_wait_timeout" and idx > 0:
                    cleared_early = True
                    break
                raise

            picks.append(pick_res)
            with self._lock:
                self._grabbed_count = len(picks)

        if not cleared_early and cfg.return_to_observe_after_place and cfg.use_observe_pose:
            obs_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.observe_z_mm)
            self._set_state(
                state="returning_observe",
                detail=f"全部入盘完毕，返回观测位 X={cfg.observe_x_mm:.1f}mm R={cfg.observe_r_deg:.1f}° Z={obs_z:.1f}mm",
            )
            self._move_xzr_tuned(cfg.observe_x_mm, obs_z, cfg.observe_r_deg, cfg)

        elapsed_s = round(self._now() - t_start, 2)
        reason = "turntable_cleared" if cleared_early else "completed"
        result = {
            "mode": "grab_all",
            "grabbed_count": len(picks),
            "requested_count": total,
            "cleared_early": cleared_early,
            "picks": picks,
            "placed_slot": picks[-1]["placed_slot"] if picks else None,
            "elapsed_s": elapsed_s,
        }
        with self._lock:
            self._last_result = result
            self._active = False
            self._state = "done"
            self._reason = reason
            self._detail = (
                f"完成连抓：共抓取并入盘 {len(picks)}/{total} 件"
                + ("（转盘下方已无剩余物料）" if cleared_early else "")
                + f"，耗时 {elapsed_s:.2f}s"
            )
        self._log(self._detail)

    def _open_for_observation(self, cfg):
        # 已经张开时：命令照发（幂等），但跳过等待与确认，省时间（停转窗口很宝贵）
        grip_now = self._read_gripper_state() or {}
        already_open = bool(
            grip_now.get("valid") and grip_now.get("online") and grip_now.get("open_reached")
            and not grip_now.get("moving") and not grip_now.get("err_status")
        )
        self._move_gripper("open", cfg.grip_speed)
        if already_open:
            return
        # 开爪要等它真正到位：固定 sleep 会在夹爪还在运动时就做判定（实测被误判）
        deadline = self._now() + max(0.3, cfg.open_timeout_s)
        while True:
            self._sleep(0.05)
            grip = self._read_gripper_state() or {}
            if grip.get("valid") and grip.get("online") and not grip.get("moving"):
                if float(grip.get("age_ms", 1e9)) > 300 or grip.get("err_status"):
                    raise RuntimeError("gripper_open_feedback_stale_or_fault")
                if grip.get("open_reached"):
                    return
            if self._now() > deadline:
                raise RuntimeError("gripper_open_position_not_reached")

    def _run_worker(self, cfg: ChassisArmServoConfig, mode: str, color_id: int, slot: int, color_seq: list[int]) -> None:
        t_start = self._now()
        obs = _Observer2D()
        vx_cmd, vy_cmd, wz_cmd, x_vel_cmd = 0.0, 0.0, 0.0, 0.0
        descent_issued = False
        completed_ok = False
        tt_err: tuple[float | None, float | None] = (None, None)
        latched_circle: tuple[float, float, float] | None = None

        def _mark_descent() -> None:
            nonlocal descent_issued
            descent_issued = True

        try:
            # 独立的“视觉对圆”动作：X 让相机看到圆心 → 底盘补偿 → 臂回原位。
            # 只做对位，不抓取，方便单独验证和手动触发。
            if mode == "move_test":
                ok_mot, msg_mot = self._set_motion_enabled(True)
                if not ok_mot:
                    raise RuntimeError(f"chassis_motion_not_enabled: {msg_mot}")
                result = self._run_move_test(cfg,
                                             float(getattr(cfg, "move_test_dir_deg", 0.0)),
                                             float(getattr(cfg, "move_test_dist_mm", 60.0)))
                completed_ok = True
                with self._lock:
                    self._last_result = result
                return
            if mode == "align_circle":
                ok_mot, msg_mot = self._set_motion_enabled(True)
                if not ok_mot:
                    raise RuntimeError(f"chassis_motion_not_enabled: {msg_mot}")
                result = self._run_align_circle(cfg)
                completed_ok = True
                with self._lock:
                    self._last_result = result
                return
            use_below_center = (mode == "solve_preview") or (mode == "full_grab" and cfg.below_center_grab_mode)
            # 单帧确认链路：不解算极坐标、不检测转盘圆心、不动底盘。
            # solve_preview 仍走旧的解算预览路径（它要真圆心才能预览）。
            use_confirm_path = bool(cfg.confirm_grab_mode) and mode != "solve_preview"
            # 纯机械臂流程（圆心下方解算 / 连抓 / 预览）全程不动底盘，就不该去打开
            # 底盘运动使能：否则下位机一旦处于急停或安全故障，整个抓取会被一起掐断。
            needs_chassis_motion = (
                mode in ("align_only", "track_only")
                or (mode in ("full_grab", "grab_all") and bool(cfg.align_turntable_first)
                    and not use_confirm_path)
                or (mode == "full_grab" and not use_below_center and not use_confirm_path)
            )
            if needs_chassis_motion:
                ok_mot, msg_mot = self._set_motion_enabled(True)
                if not ok_mot:
                    raise RuntimeError(f"chassis_motion_enable_failed: {msg_mot}")

            if mode == "grab_all":
                self._run_grab_all(cfg, color_seq, slot, t_start, _mark_descent)
                completed_ok = True
                return
            # 开爪时机：确认抓取这条主链路（below_center 模式）不会提前开爪——
            # 只在臂到达观测位之后由 _run_confirm_grab 里的 _open_for_observation 打开。
            # 下面这行只服务旧的追踪路径（它本身就先去观测/起始位）。
            if mode == "full_grab" and not cfg.align_turntable_first and not use_below_center:
                self._move_gripper("open", cfg.grip_speed)

            ops_anchor = None
            need_align = mode == "align_only" or (
                mode == "full_grab" and cfg.align_turntable_first and not use_confirm_path
            )
            # 时间预算：对圆只跟“盘心在画面里的位置”有关，与转盘转不转无关。
            # 如果车从上次对圆成功之后就没动过（OPS 位姿一致），对圆结果依然成立，
            # 直接跳过（省 ~2.3s），把停转后的窗口全留给 伺服+下压+合爪。
            if need_align and mode != "align_only" and cfg.align_skip_move_tol_mm > 0.0:
                cur_odom_skip = self._read_odom_pose()
                if (cur_odom_skip is not None and self._last_align_pose is not None
                        and (self._now() - self._last_align_at) <= cfg.align_skip_age_s
                        and math.hypot(cur_odom_skip[0] - self._last_align_pose[0],
                                       cur_odom_skip[1] - self._last_align_pose[1])
                        <= cfg.align_skip_move_tol_mm):
                    self._log(
                        f"车自上次对圆后未移动 (<= {cfg.align_skip_move_tol_mm:.0f}mm)，跳过对圆省时间"
                    )
                    need_align = False
                    # 车没动 = 盘心在画面里的位置也没变，上次锁的圆心可以直接复用，
                    # 省掉重新认圆的 1~1.5s
                    if self._last_circle is not None:
                        latched_circle = tuple(self._last_circle)
            # 备用判据：盘心已经在参考位容差内也能跳过（直接看视觉）
            if need_align and cfg.align_skip_tol_px > 0.0:
                tt_skip, _rx_skip = self._read_turntable()
                if tt_skip and tt_skip.get("detected") and tt_skip.get("stable"):
                    du_skip = float(tt_skip.get("center_x_px") or 0.0) - cfg.turntable_ref_u
                    dv_skip = float(tt_skip.get("center_y_px") or 0.0) - cfg.turntable_ref_v
                    if math.hypot(du_skip, dv_skip) <= cfg.align_skip_tol_px:
                        self._log(
                            f"对圆已就位 (Δu={du_skip:+.1f} Δv={dv_skip:+.1f}px <= "
                            f"{cfg.align_skip_tol_px:.0f}px)，跳过对圆省时间"
                        )
                        need_align = False
                        latched_circle = (
                            float(tt_skip["center_x_px"]),
                            float(tt_skip["center_y_px"]),
                            float(tt_skip.get("radius_px") or 0.0),
                        )
            freeze_chassis = bool(cfg.freeze_chassis_after_align and need_align)

            # Stage 1: Move to observation pose & align (or latch) turntable outer circle
            if need_align:
                if cfg.use_observe_pose:
                    obs_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.observe_z_mm)
                    self._set_state(
                        state="aligning_turntable",
                        detail=(
                            f"先移至观测位 X={cfg.observe_x_mm:.1f}mm "
                            f"R={cfg.observe_r_deg:.1f}° Z={obs_z:.1f}mm 准备对圆"
                        ),
                    )
                    self._move_xzr_tuned(cfg.observe_x_mm, obs_z, cfg.observe_r_deg, cfg)
                else:
                    arm0 = self._read_arm_state() or {}
                    z0 = arm0.get("0") or arm0.get(0) or {}
                    cur_z0 = float(z0.get("pos") or 0.0) if z0 else 0.0
                    if not z0 or cur_z0 < cfg.safe_z_mm - 1.5 or str(z0.get("state_name") or "") != "READY":
                        z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                        self._move_axis(0, cfg.safe_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)

                self._open_for_observation(cfg)
                ops_anchor = self._read_odom_pose()
                if cfg.require_ops and ops_anchor is None:
                    raise RuntimeError("ops_odom_unavailable")

                ops_anchor, tt_u, tt_v, latched_circle = self._run_align_turntable(cfg, ops_anchor)
                tt_err = (tt_u, tt_v)
                if mode == "align_only":
                    elapsed_s = round(self._now() - t_start, 2)
                    result = {
                        "mode": mode,
                        "tt_err_u_px": round(tt_u, 1) if tt_u is not None else None,
                        "tt_err_v_px": round(tt_v, 1) if tt_v is not None else None,
                        "elapsed_s": elapsed_s,
                    }
                    with self._lock:
                        self._last_result = result
                        self._active = False
                        self._state = "done"
                        self._reason = "align_completed"
                        self._detail = f"转盘外圆粗对位完成 (Δu={tt_u:+.1f}px, Δv={tt_v:+.1f}px)，耗时 {elapsed_s:.2f}s"
                    completed_ok = True
                    self._log(self._detail)
                    return

            if use_below_center:
                if not need_align:
                    if cfg.use_observe_pose:
                        obs_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.observe_z_mm)
                        arm_now = self._read_arm_state() or {}
                        ax = float((arm_now.get("1") or arm_now.get(1) or {}).get("pos") or 0.0)
                        az = float((arm_now.get("0") or arm_now.get(0) or {}).get("pos") or 0.0)
                        ar = float((arm_now.get("2") or arm_now.get(2) or {}).get("pos") or 0.0)
                        already_there = (
                            abs(ax - cfg.observe_x_mm) <= 1.5
                            and abs(az - obs_z) <= 1.5
                            and abs(_wrap_deg(ar - cfg.observe_r_deg)) <= 1.5
                        )
                        if already_there:
                            # 臂已经在观测位，省掉这一次移动（停转窗口内很宝贵）
                            self._set_state(state="aligning_turntable",
                                            detail="臂已在观测位，直接开始抓取")
                        else:
                            self._set_state(
                                state="aligning_turntable",
                                detail=(
                                    f"先移至观测位 X={cfg.observe_x_mm:.1f}mm "
                                    f"R={cfg.observe_r_deg:.1f}° Z={obs_z:.1f}mm"
                                ),
                            )
                            self._move_xzr_tuned(cfg.observe_x_mm, obs_z, cfg.observe_r_deg, cfg)
                    else:
                        arm0 = self._read_arm_state() or {}
                        z0 = arm0.get("0") or arm0.get(0) or {}
                        cur_z0 = float(z0.get("pos") or 0.0) if z0 else 0.0
                        if not z0 or cur_z0 < cfg.safe_z_mm - 1.5 or str(z0.get("state_name") or "") != "READY":
                            z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                            self._move_axis(0, cfg.safe_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)
                    if mode == "full_grab":
                        self._open_for_observation(cfg)
                    # 单帧确认抓取不需要转盘圆心：不锁圆，给个占位就行
                    if latched_circle is None and not use_confirm_path:
                        latched_circle = self._latch_turntable_center(cfg)
                elif latched_circle is None and not use_confirm_path:
                    latched_circle = self._latch_turntable_center(cfg)
                if latched_circle is None:
                    latched_circle = (0.0, 0.0, 0.0)

                # Stay at the exact observation X/R pose where circle center was measured;
                # only align Z to safe_z_mm if different.
                arm0 = self._read_arm_state() or {}
                z0 = arm0.get("0") or arm0.get(0) or {}
                cur_z0 = float(z0.get("pos") or 0.0) if z0 else 0.0
                if not z0 or abs(cur_z0 - cfg.safe_z_mm) > 1.5 or str(z0.get("state_name") or "") != "READY":
                    z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                    self._move_axis(0, cfg.safe_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)

                self._run_below_center_solve_and_grab(
                    cfg, mode, color_id, slot, t_start, latched_circle, tt_err, _mark_descent,
                    finalize_state=True,
                    return_to_observe=bool(mode == "full_grab" and cfg.place_in_tray and cfg.return_to_observe_after_place),
                )
                completed_ok = True
                return

            if cfg.move_to_start_pose:
                start_z = max(Z_ROTATE_SAFE_MIN_MM, cfg.safe_z_mm, cfg.start_z_mm)
                self._move_xzr_tuned(cfg.start_x_mm, start_z, cfg.start_r_deg, cfg)
                if abs(start_z - cfg.safe_z_mm) > 1.2:
                    z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                    self._move_axis(0, cfg.safe_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)
            else:
                arm0 = self._read_arm_state() or {}
                z0 = arm0.get("0") or arm0.get(0) or {}
                cur_z0 = float(z0.get("pos") or 0.0) if z0 else 0.0
                if not z0 or abs(cur_z0 - cfg.safe_z_mm) > 1.5 or str(z0.get("state_name") or "") != "READY":
                    z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                    self._move_axis(0, cfg.safe_z_mm, z_spd, z_acc, 1.0, 8.0, self._cancel)

            if not need_align:
                ops_anchor = self._read_odom_pose() if cfg.use_ops_fence else None
                if cfg.require_ops and ops_anchor is None:
                    raise RuntimeError("ops_odom_unavailable")

            # Stage 2: Switch to material mode & track-while-descending grab
            self._set_vision_mode("material", True)
            self._set_state(
                state="tracking",
                detail=(
                    f"实时追踪 [{_color_label(color_id)}]"
                    + ("" if ops_anchor is not None else " (无OPS电子围栏)")
                ),
            )

            loop_start = self._now()
            last_step_t = loop_start
            lock_since: float | None = None
            descent_started_at = 0.0
            last_seen_at = float("-inf")
            seen_once = False
            blind_latched = False
            last_err_u, last_err_v = 0.0, 0.0

            while True:
                self._check_cancel()
                now = self._now()
                dt = _clamp(now - last_step_t, 0.005, 0.15)
                last_step_t = now

                arm = self._read_arm_state() or {}
                z_info = arm.get("0") or arm.get(0) or {}
                x_info = arm.get("1") or arm.get(1) or {}
                cur_z = float(z_info.get("pos") or 0.0)
                cur_x = float(x_info.get("pos") or 0.0)
                z_state = str(z_info.get("state_name") or "")
                x_state = str(x_info.get("state_name") or "")
                if z_state in ("FAULT", "TIMEOUT") or x_state in ("FAULT", "TIMEOUT"):
                    raise RuntimeError(f"arm_fault (Z={z_state}, X={x_state})")
                if not z_info.get("homed") or not x_info.get("homed"):
                    raise RuntimeError("arm_unhomed")
                if not descent_issued and cur_z < (Z_ROTATE_SAFE_MIN_MM - 5.0):
                    raise RuntimeError(f"z_below_safe_height ({cur_z:.1f}mm)")

                mats, mat_rx = self._read_materials()
                vision_fresh = mat_rx is not None and mat_rx >= loop_start and (now - mat_rx) <= cfg.vision_timeout_s
                target_mat = self._select_target(mats, color_id, cfg) if vision_fresh else None

                err_u, err_v, vu_hat, vv_hat = 0.0, 0.0, 0.0, 0.0
                target_visible = target_mat is not None
                if target_visible:
                    seen_once = True
                    last_seen_at = now
                    u_hat, v_hat, vu_hat, vv_hat = obs.update(
                        float(target_mat["center_x"]),
                        float(target_mat["center_y"]),
                        mat_rx,
                        cfg.vision_alpha,
                        cfg.vision_timeout_s,
                    )
                    err_u = u_hat - cfg.target_u
                    err_v = v_hat - cfg.target_v
                    last_err_u, last_err_v = err_u, err_v
                else:
                    obs.reset()
                    if not seen_once and (now - loop_start) > cfg.search_timeout_s:
                        raise RuntimeError("search_target_timeout")

                cur_odom = self._read_odom_pose() if ops_anchor is not None else None

                x_spd_0p1, x_acc = self._axis_speed_accel(1, int(round(cfg.max_x_vel_mm_s * 10.0)), cfg.x_accel)
                x_max_vel = max(1.0, x_spd_0p1 / 10.0)

                if not descent_issued:
                    if not target_visible:
                        vx_des, vy_des = 0.0, 0.0
                        x_vel_des = 0.0
                        lock_since = None
                        _, _, wz_des, ops_act, dx_b, dy_b, dyaw_b = self._compute_chassis_vel(
                            0.0, 0.0, 0.0, cfg, ops_anchor, cur_odom, True,
                        )
                    else:
                        vx_des, vy_des, wz_des, ops_act, dx_b, dy_b, dyaw_b = self._compute_chassis_vel(
                            err_u, err_v, vu_hat, cfg, ops_anchor, cur_odom, False,
                        )
                        x_vel_des = self._compute_arm_x_vel(
                            err_v, vv_hat, x_info, cfg, max_x_vel=x_max_vel, x_accel=x_acc,
                        )

                        in_tol = abs(err_u) <= cfg.lock_tol_u_px and abs(err_v) <= cfg.lock_tol_v_px
                        if in_tol:
                            lock_since = now if lock_since is None else lock_since
                        else:
                            lock_since = None

                        # 底盘已锁死时 err_u 无法再被底盘修正，只能等转盘把物料送进窗口；
                        # 因此这里必须有上限，否则会无限等待。
                        if (freeze_chassis and lock_since is None
                                and cfg.freeze_lock_timeout_s > 0.0
                                and (now - loop_start) > cfg.freeze_lock_timeout_s):
                            raise RuntimeError("freeze_lock_timeout")

                        if mode == "full_grab" and lock_since is not None and (now - lock_since) >= cfg.lock_hold_s:
                            descent_issued = True
                            descent_started_at = now
                            z_spd, z_acc = self._axis_speed_accel(0, cfg.z_speed, cfg.z_accel)
                            self._send_arm_cmd({
                                "op": 2,
                                "axis": 0,
                                "target_cmm": int(round(cfg.grab_z_mm * 100.0)),
                                "speed": z_spd,
                                "accel": z_acc,
                            })
                            self._set_state(
                                state="descending_track",
                                detail=(
                                    f"已锁定目标，底盘锁定，仅机械臂下压 Z -> {cfg.grab_z_mm:.1f}mm"
                                    if freeze_chassis else
                                    f"已锁定目标，边追边下压 Z -> {cfg.grab_z_mm:.1f}mm"
                                ),
                            )
                else:
                    if cur_z <= cfg.blind_z_mm or not target_visible:
                        blind_latched = True
                    if (now - descent_started_at) > cfg.descent_timeout_s:
                        raise RuntimeError("descent_timeout")

                    if blind_latched:
                        vx_des, vy_des = 0.0, 0.0
                        x_vel_des = 0.0
                        _, _, wz_des, ops_act, dx_b, dy_b, dyaw_b = self._compute_chassis_vel(
                            0.0, 0.0, 0.0, cfg, ops_anchor, cur_odom, True,
                        )
                    else:
                        vx_des, vy_des, wz_des, ops_act, dx_b, dy_b, dyaw_b = self._compute_chassis_vel(
                            err_u, err_v, vu_hat, cfg, ops_anchor, cur_odom, False,
                        )
                        x_vel_des = self._compute_arm_x_vel(
                            err_v, vv_hat, x_info, cfg, max_x_vel=x_max_vel, x_accel=x_acc,
                        )

                if freeze_chassis:
                    # 圆盘圆心已对位稳定：底盘就此冻结，抓取全部交给机械臂。
                    # 解算仍然跑（dx/dy/dyaw 只用于界面显示），但速度一律压成 0。
                    vx_des = 0.0
                    vy_des = 0.0
                    wz_des = 0.0

                vx_cmd = _slew_step(vx_cmd, vx_des, cfg.accel_vx_mm_s2, cfg.max_vx_mm_s, dt)
                vy_cmd = _slew_step(vy_cmd, vy_des, cfg.accel_vy_mm_s2, cfg.max_vy_mm_s, dt)
                wz_cmd = _clamp(wz_des, -cfg.max_yaw_deg_s, cfg.max_yaw_deg_s)
                x_vel_cmd = _slew_step(x_vel_cmd, x_vel_des, float(x_acc), x_max_vel, dt)

                self._publish_cmd_vel(vx_cmd, vy_cmd, wz_cmd)

                if abs(x_vel_cmd) >= 0.05 or x_state == "VEL":
                    self._send_arm_cmd({
                        "op": 27,
                        "axis": 1,
                        "target_cmm": int(round(x_vel_cmd * 100.0)),
                        "speed": x_spd_0p1,
                        "accel": x_acc,
                    })

                lock_prog = 0.0 if lock_since is None else _clamp((now - lock_since) / max(cfg.lock_hold_s, 1e-3), 0.0, 1.0)
                self._set_state(
                    live={
                        **self._empty_live(),
                        "tt_err_u_px": round(tt_err[0], 1) if tt_err[0] is not None else None,
                        "tt_err_v_px": round(tt_err[1], 1) if tt_err[1] is not None else None,
                        "err_u_px": round(err_u, 1) if target_visible else None,
                        "err_v_px": round(err_v, 1) if target_visible else None,
                        "vx_mm_s": round(vx_cmd, 1),
                        "vy_mm_s": round(vy_cmd, 1),
                        "wz_deg_s": round(wz_cmd, 1),
                        "x_vel_mm_s": round(x_vel_cmd, 1),
                        "cur_z_mm": round(cur_z, 2),
                        "cur_x_mm": round(cur_x, 2),
                        "ops_active": ops_act,
                        "dx_mm": round(dx_b, 1),
                        "dy_mm": round(dy_b, 1),
                        "dyaw_deg": round(dyaw_b, 2),
                        "lock_progress": round(lock_prog, 2),
                        "blind_phase": blind_latched,
                        "target_visible": target_visible,
                    },
                )

                if (
                    descent_issued
                    and (now - descent_started_at) >= 0.08
                    and z_state == "READY"
                    and not z_info.get("moving", False)
                    and abs(cur_z - cfg.grab_z_mm) <= 1.5
                ):
                    break

                if not target_visible and seen_once and (now - last_seen_at) > 0.5 and not descent_issued:
                    self._set_state(detail="目标暂离视野，底盘/X轴已柔停等待重现...")
                elif not descent_issued and target_visible:
                    self._set_state(
                        detail=(
                            f"追踪中 Δu={err_u:+.0f}px Δv={err_v:+.0f}px | "
                            f"vy={vy_cmd:+.0f} Xv={x_vel_cmd:+.0f}"
                            + (f" 锁定 {int(lock_prog * 100)}%" if mode == "full_grab" else "")
                            + (" ｜底盘已锁定，仅臂跟踪" if freeze_chassis else "")
                        ),
                    )

                self._sleep(cfg.loop_dt_s)

            # Stop chassis + X cleanly before closing gripper
            self._safe_zero_outputs(stop_z=False)
            self._finish_grab_and_place(
                cfg, mode, color_id, slot, t_start,
                {
                    "last_err_u_px": round(last_err_u, 1),
                    "last_err_v_px": round(last_err_v, 1),
                },
            )
            completed_ok = True
        except Exception as exc:
            reason = str(exc)
            stopped = reason in ("user_stop", "emergency_stop")
            self._set_state(
                active=False,
                state="idle" if stopped else "blocked",
                reason=reason,
                detail=f"已停止: {reason}" if stopped else f"受阻: {reason}",
            )
            self._log(f"chassis_arm_servo ended: {reason}")
        finally:
            self._safe_zero_outputs(stop_z=(descent_issued and not completed_ok))
            if mode == "align_only":
                self._set_motion_enabled(False)
            with self._lock:
                self._active = False
































