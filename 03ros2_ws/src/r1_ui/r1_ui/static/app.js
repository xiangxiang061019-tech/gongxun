"use strict";

const $ = (id) => document.getElementById(id);

const AXES = [
  { id: 0, name: "Z", label: "升降轴", unit: "mm", step: 1, defSpeed: 100, defAccel: 320 },
  { id: 1, name: "X", label: "伸缩轴", unit: "mm", step: 1, defSpeed: 75, defAccel: 160 },
  { id: 2, name: "R", label: "旋转轴", unit: "°", step: 1, defSpeed: 75, defAccel: 100 },
];

const COLORS = {
  1: { name: "红", hex: "#e5484d" },
  2: { name: "黄", hex: "#eab308" },
  3: { name: "蓝", hex: "#2563eb" },
  4: { name: "绿", hex: "#10b981" },
  5: { name: "黑", hex: "#334155" },
  6: { name: "浅蓝", hex: "#0ea5e9" },
};

const ARM_STATES = {
  READY: "就绪",
  MOVING: "运动中",
  INIT: "初始化",
  HOMING: "回零中",
  JOG: "点动",
  TRAVEL: "测程",
  VEL: "跟随",
  FAULT: "故障",
  UNKNOWN: "未知",
};

const FAULTS = {
  NONE: "正常",
  TIMEOUT: "通信超时",
  STALL: "堵转",
  OVERHEAT: "过热",
  LIMIT: "限位",
  OVERTRAVEL: "超程",
  DRIVER: "驱动器",
  ABORTED: "已中止",
};

const REJECTS = {
  NONE: "",
  NOT_HOMED: "未回零",
  BAD_STATE: "状态不允许",
  QUEUE_FULL: "队列满",
  Z_BELOW_ROTATE_SAFE_HEIGHT: "Z<75mm禁转",
};

const AUTO_HOME_STATES = {
  idle: "待命",
  waiting_ready: "等待就绪",
  homing_r: "R轴先归零中",
  homing_xz: "X/Z 同步回零中",
  homing_x: "X轴回零中",
  homing_z: "Z轴回零中",
  restoring_limits: "恢复限位中",
  lifting_z: "抬升Z轴中",
  done: "回零完成",
  aborted: "已中止",
  failed: "失败",
};

const SERVO_GRAB_STATES = {
  idle: "待命",
  preparing: "准备使能",
  go_observe: "前往观测位",
  aligning_turntable: "转盘外圆粗对位",
  solving_below_center: "圆心下方解算(X/R)",
  moving_to_grab: "移至目标(X/R)",
  descending_grab: "下降抓取",
  tracking: "联合追踪中",
  descending_track: "边追边下压",
  closing_gripper: "合爪夹紧",
  lifting: "安全抬升",
  placing_in_tray: "转盘入槽",
  returning_observe: "返回观测位",
  preview_tray: "安全Z试移",
  done: "抓取完成",
  blocked: "受阻",
};

const STREAM_URLS = {
  "main-ov": "/api/vision/stream?camera=main&overlay=1",
  "main-raw": "/api/vision/stream?camera=main&overlay=0",
  "qr-ov": "/api/vision/stream?camera=qr&overlay=1",
};

const state = {
  data: null,
  ringCalib: null,
  tab: "vision",
  streamSrcKey: "main-ov",
  lastArm: {},
  servoGrabFilled: false,
  armSpeedsFilled: false,
  gripSpeedFilled: false,
  traySpeedFilled: false,
  workcellLoaded: false,
  toastTimer: null,
  modalResolve: null,
};

const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(Number(v)) ? "—" : Number(v).toFixed(d));
const num = (v) => (v === "" || v === null || v === undefined || !Number.isFinite(Number(v)) ? null : Number(v));

function esc(s) {
  return String(s ?? "").replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;").replace(/"/g, "&quot;");
}

function setText(id, text) {
  const el = $(id);
  if (el && el.textContent !== text) el.textContent = text;
}

function setPill(el, text, cls = "") {
  if (!el) return;
  el.textContent = text;
  el.className = "pill" + (cls ? " " + cls : "");
}

function toast(msg, ok = true) {
  const el = $("toast");
  if (!el) return;
  el.textContent = msg;
  el.className = "toast" + (ok ? "" : " bad");
  el.hidden = false;
  clearTimeout(state.toastTimer);
  state.toastTimer = setTimeout(() => { el.hidden = true; }, 3200);
}

function confirmDialog(title, bodyHtml, okLabel = "确认") {
  $("modal-title").textContent = title;
  $("modal-body").innerHTML = bodyHtml;
  $("modal-ok").textContent = okLabel;
  $("modal-mask").hidden = false;
  return new Promise((resolve) => { state.modalResolve = resolve; });
}

async function api(path, opts = {}) {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), opts.timeout || 5000);
  const init = { method: opts.method || "GET", signal: ctrl.signal, headers: {} };
  if (opts.body !== undefined) {
    init.headers["Content-Type"] = "application/json";
    init.body = JSON.stringify(opts.body);
  }
  try {
    const resp = await fetch(path, init);
    const data = await resp.json().catch(() => ({}));
    if (!resp.ok || data.ok === false) {
      throw new Error(data.error || data.message || `HTTP ${resp.status}`);
    }
    return data;
  } finally {
    clearTimeout(timer);
  }
}

/* ---------------- Tabs & Global ---------------- */
function bindGlobal() {
  document.querySelectorAll(".tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      state.tab = btn.dataset.tab;
      document.querySelectorAll(".tab-btn").forEach((b) => b.classList.toggle("active", b === btn));
      document.querySelectorAll(".page").forEach((p) => p.classList.toggle("active", p.id === `page-${state.tab}`));
    });
  });

  $("modal-cancel").addEventListener("click", () => {
    $("modal-mask").hidden = true;
    if (state.modalResolve) { state.modalResolve(false); state.modalResolve = null; }
  });
  $("modal-ok").addEventListener("click", () => {
    $("modal-mask").hidden = true;
    if (state.modalResolve) { state.modalResolve(true); state.modalResolve = null; }
  });

  $("btn-stop").addEventListener("click", async () => {
    try { await api("/api/control/stop", { method: "POST", body: {} }); toast("已发送软停止"); }
    catch (e) { toast(e.message, false); }
  });
  $("btn-estop").addEventListener("click", async () => {
    try { await api("/api/control/estop", { method: "POST", body: {} }); toast("已触发急停", false); }
    catch (e) { toast(e.message, false); }
  });
}

/* ---------------- Vision & Stream ---------------- */
function setStreamSource(key, force = false) {
  state.streamSrcKey = key in STREAM_URLS ? key : "main-ov";
  document.querySelectorAll("#stream-source-seg .seg-btn").forEach((b) => {
    b.classList.toggle("active", b.dataset.src === state.streamSrcKey);
  });
  const base = STREAM_URLS[state.streamSrcKey];
  const img = $("vision-stream");
  if (force || !img.getAttribute("src") || !img.src.includes(base)) {
    $("video-placeholder").hidden = true;
    img.src = `${base}&_t=${Date.now()}`;
  }
  const desc = {
    "main-ov": "已开启算法结果叠加（?overlay=1）",
    "main-raw": "主摄像头原始画面（?overlay=0）",
    "qr-ov": "扫码摄像头叠加画面（?camera=qr&overlay=1）",
  };
  setText("stream-meta", desc[state.streamSrcKey]);
}

function bindVision() {
  const img = $("vision-stream");
  img.addEventListener("error", () => { $("video-placeholder").hidden = false; });
  img.addEventListener("load", () => { $("video-placeholder").hidden = true; });

  document.querySelectorAll("#stream-source-seg .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => setStreamSource(btn.dataset.src, true));
  });
  $("btn-stream-reconnect").addEventListener("click", () => setStreamSource(state.streamSrcKey, true));

  $("btn-stream-start").addEventListener("click", async () => {
    try {
      await api("/api/stream/start", { method: "POST", body: {}, timeout: 8000 });
      setStreamSource(state.streamSrcKey, true);
      toast("视频推流已启动");
    } catch (e) { toast(e.message, false); }
  });
  $("btn-stream-stop").addEventListener("click", async () => {
    try {
      await api("/api/stream/stop", { method: "POST", body: {} });
      toast("视频推流已停止");
    } catch (e) { toast(e.message, false); }
  });

  document.querySelectorAll("#vision-mode-btns .mode-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const mode = btn.dataset.mode;
      try {
        const res = await api("/api/vision/mode", { method: "POST", body: { mode, reset_history: true } });
        toast(`视觉模式已切换: ${res.mode}`);
        setStreamSource(state.streamSrcKey, true);
        refreshOnce();
      } catch (e) { toast(e.message, false); }
    });
  });

  document.querySelectorAll("button[data-board-run]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const feat = btn.dataset.boardRun;
      try {
        const res = await api(`/api/board/action/${feat}/run`, { timeout: 10000 });
        $("diag-preview-box").hidden = false;
        setText("diag-preview-title", `单帧算法结果 (${feat})`);
        $("diag-preview-img").src = `/api/board/preview/${feat}?_t=${Date.now()}`;
        $("diag-preview-meta").textContent = JSON.stringify(res, null, 2);
      } catch (e) { toast(e.message, false); }
    });
  });
  $("btn-diag-close").addEventListener("click", () => { $("diag-preview-box").hidden = true; });

  $("btn-calib-auto").addEventListener("click", async () => {
    try {
      const res = await api("/api/board/action/calibration/auto?apply=1", { timeout: 10000 });
      $("diag-preview-box").hidden = false;
      setText("diag-preview-title", "六色自动标定结果");
      $("diag-preview-img").src = `/api/board/preview/detection?_t=${Date.now()}`;
      $("diag-preview-meta").textContent = JSON.stringify(res, null, 2);
      toast("六色自动标定已执行");
    } catch (e) { toast(e.message, false); }
  });

  bindRingCalib();
  bindServoGrab();
}

function showRingCalibOut(text) {
  const out = $("rc-output");
  if (!out) return;
  out.hidden = false;
  out.textContent = text;
}

function renderRingCalib(st) {
  if (!st) return;
  state.ringCalib = st;
  const rs = st.ring_station || {};
  const sa = st.station_align || {};
  const steps = st.session?.steps || {};

  let pillText = "未标定";
  let pillCls = "warn";
  if (rs.calibrated && sa.calibrated) {
    pillText = "已全标定";
    pillCls = "ok";
  } else if (rs.calibrated) {
    pillText = "仅标三环";
    pillCls = "accent";
  }
  setPill($("rc-status-pill"), pillText, pillCls);

  const rsTxt = rs.calibrated
    ? `三环已标 (${fmt(rs.px_per_mm, 3)} px/mm, yaw=${fmt(rs.station_yaw_deg, 2)}°)`
    : "ring_station.json 未标定";
  const saTxt = sa.calibrated ? "3×3 矩阵已保存" : "3×3 矩阵默认(未手推标定)";
  const odomTxt = st.odom_ready && st.odom_pose
    ? `/odom 在线 (${fmt(st.odom_pose.x_mm, 0)}, ${fmt(st.odom_pose.y_mm, 0)}mm, ${fmt(st.odom_pose.yaw_deg, 1)}°)`
    : "/odom 离线(将用手动手推参考值)";
  setText("rc-status-summary", `${rsTxt} | ${saTxt} | ${odomTxt}`);

  const labels = {
    ref: "1. 采基准(Ref)",
    x: "2. 前推(+X)",
    y: "3. 左推(+Y)",
    yaw: "4. 左转(+Yaw)",
  };
  for (const key of ["ref", "x", "y", "yaw"]) {
    const btn = $(`btn-rc-step-${key}`);
    if (!btn) continue;
    const cap = !!steps[key]?.captured;
    btn.classList.toggle("done", cap);
    btn.classList.toggle("ghost", !cap);
    btn.textContent = cap ? `${labels[key]} ✓` : labels[key];
  }
  if ($("btn-rc-solve")) {
    $("btn-rc-solve").disabled = !st.session?.ready_to_solve;
  }
}

async function refreshRingCalibStatus() {
  try {
    const st = await api("/api/ring_calib/status", { timeout: 2500 });
    renderRingCalib(st);
  } catch {
    setPill($("rc-status-pill"), "离线", "warn");
  }
}

function bindRingCalib() {
  const withBusy = async (btn, fn) => {
    if (btn) btn.disabled = true;
    try { await fn(); }
    catch (e) {
      showRingCalibOut(`错误: ${e.message}`);
      toast(e.message, false);
    } finally {
      if (btn) btn.disabled = false;
      renderRingCalib(state.ringCalib);
    }
  };

  $("btn-rc-refresh").addEventListener("click", () => withBusy($("btn-rc-refresh"), async () => {
    const st = await api("/api/ring_calib/status", { timeout: 3000 });
    renderRingCalib(st);
    toast("三圆环标定状态已刷新");
  }));

  $("btn-rc-quick").addEventListener("click", () => withBusy($("btn-rc-quick"), async () => {
    const spacing = num($("rc-spacing").value) ?? 150;
    const res = await api("/api/ring_calib/quick", {
      method: "POST",
      body: { spacing_mm: spacing, samples: 5 },
      timeout: 15000,
    });
    renderRingCalib(res.status);
    const reloadNote = res.reloaded
      ? `已热重载 r1-vision (${res.reload_msg})`
      : `请执行 sudo systemctl restart r1-vision 以加载新配置 (${res.reload_msg})`;
    showRingCalibOut(
      `[一键标定三圆环完成]\n` +
      `保存路径: ${res.saved_path}\n` +
      `比例尺 px/mm=${fmt(res.px_per_mm, 4)}  参考角度=${fmt(res.yaw_deg, 2)}°  抖动=${fmt(res.jitter_px, 2)}px\n` +
      `热重载: ${reloadNote}`
    );
    toast(res.reloaded ? "三圆环基准已保存并热重载" : "三圆环已保存，请重启 r1-vision");
  }));

  $("btn-rc-verify").addEventListener("click", () => withBusy($("btn-rc-verify"), async () => {
    const res = await api("/api/ring_calib/verify", {
      method: "POST",
      body: {},
      timeout: 10000,
    });
    renderRingCalib(res.status);
    const tolTag = res.within_1ring_tol ? "已达 ±1.5mm(1环) 精度 ✓" : "尚未进入 1 环精度(正常，用于验证箭头/速度符号)";
    showRingCalibOut(
      `[静态方向验证 · 电机未通电输出]\n` +
      `当前三环误差: ex=${fmt(res.error_x_mm, 2)} mm, ey=${fmt(res.error_y_mm, 2)} mm, yaw=${fmt(res.angle_error_deg, 2)}° (合误差 ${fmt(res.pos_err_mm, 2)} mm)\n` +
      `预测底盘指令: vx=${fmt(res.cmd_vx_mps, 3)} m/s, vy=${fmt(res.cmd_vy_mps, 3)} m/s, wz=${fmt(res.cmd_wz_rps, 3)} rad/s\n` +
      `状态: ${tolTag}`
    );
    toast(`当前合误差 ${fmt(res.pos_err_mm, 2)}mm | vx=${fmt(res.cmd_vx_mps, 3)} vy=${fmt(res.cmd_vy_mps, 3)}`);
  }));

  document.querySelectorAll("button[data-rc-step]").forEach((btn) => {
    btn.addEventListener("click", () => withBusy(btn, async () => {
      const step = btn.dataset.rcStep;
      const spacing = num($("rc-spacing").value) ?? 150;
      const useManual = $("rc-use-manual").checked || !state.ringCalib?.odom_ready;
      const payload = { step, spacing_mm: spacing, samples: 5 };
      if (step !== "ref" && useManual) {
        const dx = num($("rc-dx").value) ?? 30;
        const dy = num($("rc-dy").value) ?? 30;
        const dyaw = num($("rc-dyaw").value) ?? 8;
        if (step === "x") payload.manual_disp = [dx, 0, 0];
        else if (step === "y") payload.manual_disp = [0, dy, 0];
        else if (step === "yaw") payload.manual_disp = [0, 0, dyaw];
      }
      const res = await api("/api/ring_calib/capture", {
        method: "POST",
        body: payload,
        timeout: 15000,
      });
      renderRingCalib(res.status);
      showRingCalibOut(
        `[采集步骤 ${step.toUpperCase()} 完成 · 来源=${res.source}]\n` +
        `体位移(mm/°): [${res.disp_mm_deg.map((v) => fmt(v, 2)).join(", ")}]\n` +
        `视觉误差(mm/°): [${res.vision_err.map((v) => fmt(v, 2)).join(", ")}]  抖动=${fmt(res.jitter_px, 2)}px`
      );
      toast(`步骤 ${step.toUpperCase()} 采集成功`);
    }));
  });

  $("btn-rc-solve").addEventListener("click", () => withBusy($("btn-rc-solve"), async () => {
    const res = await api("/api/ring_calib/solve", {
      method: "POST",
      body: {},
      timeout: 15000,
    });
    renderRingCalib(res.status);
    const matRows = res.matrix.map((r) => `  [${r.map((v) => Number(v).toFixed(4)).join(", ")}]`).join("\n");
    showRingCalibOut(
      `[3×3 底盘方向矩阵解算并保存成功]\n` +
      `ring_station: ${res.ring_station_path}\n` +
      `station_align: ${res.station_align_path}\n` +
      `拟合残差: rms_xy=${fmt(res.metrics.rms_xy_mm, 3)}mm, rms_yaw=${fmt(res.metrics.rms_yaw_deg, 3)}°, cond=${fmt(res.metrics.cond_est, 2)}\n` +
      `chassis_image_to_motion =\n${matRows}\n` +
      `热重载 r1-vision: ${res.reloaded ? "成功 ✓" : `未生效 (${res.reload_msg})`}`
    );
    toast("3×3 方向矩阵与三圆环基准已保存");
  }));

  $("btn-rc-reset").addEventListener("click", () => withBusy($("btn-rc-reset"), async () => {
    const res = await api("/api/ring_calib/reset", { method: "POST", body: {}, timeout: 5000 });
    renderRingCalib(res.status);
    showRingCalibOut("已清空四步手推采集缓存。");
    toast("标定步骤已重置");
  }));
}

function bindServoGrab() {
  const fillInputs = (sg) => {
    const cfg = sg?.config || {};
    $("sg-obs-x").value = cfg.observe_x_mm ?? 0;
    $("sg-obs-r").value = cfg.observe_r_deg ?? 70;
    $("sg-obs-z").value = cfg.observe_z_mm ?? 150;
    $("sg-safe-z").value = cfg.safe_z_mm ?? 150;
    $("sg-blind-z").value = cfg.blind_z_mm ?? 85;
    $("sg-grab-z").value = cfg.grab_z_mm ?? 50.88;
    $("sg-ppm-u").value = cfg.px_per_mm_u ?? 5.2;
    $("sg-ppm-v").value = cfg.px_per_mm_v ?? 5.2;
    $("sg-l0").value = cfg.polar_l0_mm ?? 110;
    $("sg-sign-r").value = cfg.sign_r ?? 1;
    $("sg-below-dv").value = cfg.below_min_dv_px ?? 20;
    $("sg-below-hw").value = cfg.below_half_width_px ?? 420;
    $("sg-still-px").value = cfg.still_px ?? 8;
    $("sg-still-dwell").value = cfg.still_dwell_s ?? 0.25;
    $("sg-grab-count").value = cfg.grab_all_count ?? 3;
    $("sg-tray-x").value = cfg.tray_x_mm ?? 20;
    $("sg-tray-r").value = cfg.tray_r_deg ?? -85;
    $("sg-tray-z").value = cfg.tray_place_z_mm ?? 65;
    $("sg-align-tol").value = cfg.align_tol_px ?? 45;
    $("sg-tt-ratio").value = cfg.turntable_slot_ratio ?? 0.80;
    $("sg-align-vmax").value = cfg.align_max_vel_mm_s ?? 60;
    $("sg-align-fence").value = cfg.align_fence_mm ?? 150;
    $("sg-kp-vy").value = cfg.kp_vy ?? 0.22;
    $("sg-max-vy").value = cfg.max_vy_mm_s ?? 100;
    $("sg-sign-vy").value = cfg.sign_vy ?? -1;
    $("sg-kp-x").value = cfg.kp_x ?? 0.30;
    $("sg-sign-x").value = cfg.sign_x ?? -1;
    $("sg-kp-vx").value = cfg.kp_vx ?? 0.08;
    $("sg-max-vx").value = cfg.max_vx_mm_s ?? 50;
    $("sg-sign-vx").value = cfg.sign_vx ?? -1;
    $("sg-kp-yaw").value = cfg.kp_yaw ?? 1.8;
    $("sg-fence-x").value = cfg.fence_x_mm ?? 80;
    $("sg-fence-y").value = cfg.fence_y_mm ?? 130;
    $("sg-deadband").value = cfg.deadband_px ?? 12;
    $("sg-lock-tol").value = cfg.lock_tol_u_px ?? 22;
    $("sg-lock-hold").value = cfg.lock_hold_s ?? 0.15;
    $("sg-grip-speed").value = cfg.grip_speed ?? 3000;
    $("sg-tray-speed").value = cfg.tray_speed ?? 500;
    $("sg-below-mode").checked = cfg.below_center_grab_mode !== false;
    $("sg-ret-obs").checked = cfg.return_to_observe_after_place !== false;
    $("sg-use-obs").checked = cfg.use_observe_pose !== false;
    $("sg-align-first").checked = cfg.align_turntable_first !== false;
    $("sg-place-tray").checked = cfg.place_in_tray !== false;
    $("sg-tt-auto-ref").checked = cfg.turntable_use_auto_ref !== false;
    $("sg-auto-next").checked = cfg.auto_next_slot !== false;
    $("sg-use-vx").checked = cfg.use_chassis_vx !== false;
    $("sg-freeze-chassis").checked = cfg.freeze_chassis_after_align !== false;
    $("sg-use-ops").checked = cfg.use_ops_fence !== false;
    $("sg-req-stable").checked = !!cfg.require_stable;
    $("sg-move-start").checked = !!cfg.move_to_start_pose;
    state.servoGrabFilled = true;
  };

  const readConfig = () => {
    const tol = num($("sg-lock-tol").value) ?? 22;
    return {
      observe_x_mm: num($("sg-obs-x").value) ?? 0,
      observe_r_deg: num($("sg-obs-r").value) ?? 70,
      observe_z_mm: num($("sg-obs-z").value) ?? 150,
      safe_z_mm: num($("sg-safe-z").value) ?? 150,
      blind_z_mm: num($("sg-blind-z").value) ?? 85,
      grab_z_mm: num($("sg-grab-z").value) ?? 50.88,
      px_per_mm_u: num($("sg-ppm-u").value) ?? 5.2,
      px_per_mm_v: num($("sg-ppm-v").value) ?? 5.2,
      polar_l0_mm: num($("sg-l0").value) ?? 110,
      sign_r: num($("sg-sign-r").value) ?? 1,
      below_min_dv_px: num($("sg-below-dv").value) ?? 20,
      below_half_width_px: num($("sg-below-hw").value) ?? 420,
      still_px: num($("sg-still-px").value) ?? 8,
      still_dwell_s: num($("sg-still-dwell").value) ?? 0.25,
      grab_all_count: Math.max(1, Math.min(6, Math.round(num($("sg-grab-count").value) ?? 3))),
      tray_x_mm: num($("sg-tray-x").value) ?? 20,
      tray_r_deg: num($("sg-tray-r").value) ?? -85,
      tray_place_z_mm: num($("sg-tray-z").value) ?? 65,
      align_tol_px: num($("sg-align-tol").value) ?? 45,
      turntable_slot_ratio: num($("sg-tt-ratio").value) ?? 0.80,
      align_max_vel_mm_s: num($("sg-align-vmax").value) ?? 60,
      align_fence_mm: num($("sg-align-fence").value) ?? 150,
      kp_vy: num($("sg-kp-vy").value) ?? 0.22,
      max_vy_mm_s: num($("sg-max-vy").value) ?? 100,
      sign_vy: num($("sg-sign-vy").value) ?? -1,
      kp_x: num($("sg-kp-x").value) ?? 0.30,
      sign_x: num($("sg-sign-x").value) ?? -1,
      kp_vx: num($("sg-kp-vx").value) ?? 0.08,
      max_vx_mm_s: num($("sg-max-vx").value) ?? 50,
      sign_vx: num($("sg-sign-vx").value) ?? -1,
      kp_yaw: num($("sg-kp-yaw").value) ?? 1.8,
      fence_x_mm: num($("sg-fence-x").value) ?? 80,
      fence_y_mm: num($("sg-fence-y").value) ?? 130,
      deadband_px: num($("sg-deadband").value) ?? 12,
      lock_tol_u_px: tol,
      lock_tol_v_px: tol,
      lock_hold_s: num($("sg-lock-hold").value) ?? 0.15,
      grip_speed: Math.round(num($("sg-grip-speed").value) ?? 3000),
      tray_speed: Math.round(num($("sg-tray-speed").value) ?? 500),
      below_center_grab_mode: $("sg-below-mode").checked,
      return_to_observe_after_place: $("sg-ret-obs").checked,
      use_observe_pose: $("sg-use-obs").checked,
      align_turntable_first: $("sg-align-first").checked,
      place_in_tray: $("sg-place-tray").checked,
      turntable_use_auto_ref: $("sg-tt-auto-ref").checked,
      auto_next_slot: $("sg-auto-next").checked,
      use_chassis_vx: $("sg-use-vx").checked,
      freeze_chassis_after_align: $("sg-freeze-chassis").checked,
      use_ops_fence: $("sg-use-ops").checked,
      require_stable: $("sg-req-stable").checked,
      move_to_start_pose: $("sg-move-start").checked,
    };
  };

  const startMode = async (mode) => {
    try {
      await api("/api/control/chassis_arm_servo", {
        method: "POST",
        body: {
          action: "start",
          mode,
          color: Number($("sg-color").value),
          tray_slot: Number($("sg-slot").value),
          ...readConfig(),
        },
      });
      const msgs = {
        grab_all: "已启动：连续抓完转盘（观测认圆→解算抓→入盘→回观测循环）",
        full_grab: "已启动：观测锁圆 → 圆心下方解算(X/R)抓 → 入盘",
        align_only: "已启动：转盘外圆粗对位",
        solve_preview: "已启动：圆心下方实时解算(X/R)预览（不下降）",
        track_only: "已启动：悬停联合追踪调试",
      };
      toast(msgs[mode] || "已启动");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  };

  $("btn-sg-grab-all").addEventListener("click", () => startMode("grab_all"));
  $("btn-sg-grab").addEventListener("click", () => startMode("full_grab"));
  $("btn-sg-align").addEventListener("click", () => startMode("align_only"));
  $("btn-sg-solve").addEventListener("click", () => startMode("solve_preview"));
  $("btn-sg-track").addEventListener("click", () => startMode("track_only"));
  $("btn-sg-stop").addEventListener("click", async () => {
    try {
      await api("/api/control/chassis_arm_servo", { method: "POST", body: { action: "stop" } });
      toast("已停止转盘抓取流程");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-teach-observe").addEventListener("click", async () => {
    try {
      const res = await api("/api/control/chassis_arm_servo", { method: "POST", body: { action: "teach_observe" } });
      fillInputs(res.chassis_arm_servo);
      toast("已保存当前 X/R/Z 为观测对圆位");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-go-observe").addEventListener("click", async () => {
    try {
      await api("/api/control/chassis_arm_servo", { method: "POST", body: { action: "go_observe" } });
      toast("正移至观测对圆位...");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-teach-tray").addEventListener("click", async () => {
    try {
      const res = await api("/api/control/chassis_arm_servo", { method: "POST", body: { action: "teach_tray" } });
      fillInputs(res.chassis_arm_servo);
      toast("已保存当前 X/R/Z 为车载装盘位");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-teach-grab-z").addEventListener("click", async () => {
    try {
      const res = await api("/api/control/chassis_arm_servo", { method: "POST", body: { action: "teach_grab_z" } });
      fillInputs(res.chassis_arm_servo);
      toast("已记录当前 Z 为抓料高度");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-teach-uv").addEventListener("click", async () => {
    try {
      const res = await api("/api/control/chassis_arm_servo", {
        method: "POST",
        body: { action: "teach_target_uv", color: Number($("sg-color").value) },
      });
      fillInputs(res.chassis_arm_servo);
      const c = res.chassis_arm_servo?.config || {};
      toast(`已校准夹爪中心UV = (${c.target_u}, ${c.target_v})`);
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-teach-start").addEventListener("click", async () => {
    try {
      const res = await api("/api/control/chassis_arm_servo", { method: "POST", body: { action: "teach_start_pose" } });
      fillInputs(res.chassis_arm_servo);
      toast("已记录当前 X/R/Z 为追踪起点");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-teach-ttref").addEventListener("click", async () => {
    try {
      const res = await api("/api/control/chassis_arm_servo", { method: "POST", body: { action: "teach_turntable_ref" } });
      fillInputs(res.chassis_arm_servo);
      toast("已记录圆盘像素基准（并切为使用实测基准）");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-preview-tray").addEventListener("click", async () => {
    try {
      await api("/api/control/chassis_arm_servo", {
        method: "POST",
        body: { action: "preview_tray", tray_slot: Number($("sg-slot").value) },
      });
      toast(`安全高度试移槽位 ${$("sg-slot").value} 上方（不下降）`);
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-sg-save").addEventListener("click", async () => {
    try {
      const res = await api("/api/control/chassis_arm_servo", {
        method: "POST",
        body: { action: "config", ...readConfig() },
      });
      fillInputs(res.chassis_arm_servo);
      toast("转盘抓取流程参数已保存");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  bindServoGrab._fill = fillInputs;
}

function renderVision(s) {
  const v = s.vision || {};
  const mode = v.mode || "material";
  setText("chip-mode", `模式 ${mode}`);
  setText("hud-mode", `mode: ${mode}`);
  document.querySelectorAll("#vision-mode-btns .mode-btn").forEach((b) => {
    b.classList.toggle("active", b.dataset.mode === mode);
  });

  const qrTask = s.qr?.task || "";
  setText("chip-qr", `任务码 ${qrTask || "未读到"}${s.qr?.confirmed ? " ✓" : ""}`);

  const mats = Array.isArray(v.materials) ? v.materials : [];
  setText("hud-mat", `物料: ${mats.length}`);
  setText("mat-count", `${mats.length} 件`);
  setPill($("vision-age-pill"), v.age_s != null ? `${v.age_s}s` : "无数据", v.age_s != null && v.age_s <= 1.0 ? "ok" : "warn");

  if (!mats.length) {
    $("mat-list").innerHTML = `<div class="sub">当前模式无物料检出</div>`;
  } else {
    $("mat-list").innerHTML = mats.map((m) => {
      const c = COLORS[m.color_id] || { name: m.color_name || "?", hex: "#64748b" };
      return `<div class="mat-item">
        <span><i class="swatch" style="background:${c.hex}"></i><b>${esc(c.name)}</b> (#${m.color_id})</span>
        <span class="mono">(${fmt(m.center_x, 0)}, ${fmt(m.center_y, 0)}) · r=${fmt(m.radius, 0)}</span>
        <span class="pill ${m.stable ? "ok" : "warn"}">${m.stable ? "已稳" : "晃动"}</span>
      </div>`;
    }).join("");
  }

  const tt = v.turntable;
  setText("det-turntable", tt
    ? `${tt.detected ? (tt.stable ? "已稳" : "已锁") : "未检出"} · 圆心(${tt.center_x_px}, ${tt.center_y_px}) · r=${tt.radius_px}px · arc=${tt.visible_arc_deg}°`
    : "未在转盘模式或暂无结果");

  const pu = v.pickup;
  setText("det-pickup", pu
    ? `[${pu.state}] ready=${pu.ready} · 槽色=${JSON.stringify(pu.slot_colors)} · ${pu.detail}`
    : "未在抓取区模式或暂无结果");

  const rg = v.rings;
  setText("det-rings", rg
    ? `${rg.detected ? (rg.within_tolerance ? "已对准" : "已检出") : "未检出"} · dx=${rg.error_x_mm}mm · dy=${rg.error_y_mm}mm · yaw=${rg.angle_error_deg}°`
    : "未在圆环/码垛模式或暂无结果");

  renderServoGrab(s);
}

function renderServoGrab(s) {
  const sg = s.debug?.chassis_arm_servo;
  if (!sg) return;
  const cfg = sg.config || {};
  const mats = Array.isArray(s.vision?.materials) ? s.vision.materials : [];
  const sgState = sg.state || "idle";
  setPill(
    $("sg-state-pill"),
    SERVO_GRAB_STATES[sgState] || sgState,
    sgState === "done" ? "ok" : (sgState === "blocked" ? "bad" : (sg.active ? "accent" : "")),
  );
  setText("sg-detail", sg.detail || "等待示教装盘位或直接启动调试");

  const obsTxt = cfg.use_observe_pose !== false
    ? `观测位(${fmt(cfg.observe_x_mm, 1)}, ${fmt(cfg.observe_r_deg, 1)}°, Z=${fmt(cfg.observe_z_mm, 1)})`
    : "跳过观测位";
  const taughtTxt = cfg.tray_pose_taught
    ? `装盘位(${fmt(cfg.tray_x_mm, 1)}, ${fmt(cfg.tray_r_deg, 1)}°, Z=${fmt(cfg.tray_place_z_mm, 1)})`
    : "⚠️ 未示教装盘位";
  const ttModeTxt = cfg.align_turntable_first
    ? (cfg.turntable_use_auto_ref ? `对圆(自动 槽轨比=${fmt(cfg.turntable_slot_ratio, 2)})` : `对圆(基准 ${fmt(cfg.turntable_ref_u, 0)},${fmt(cfg.turntable_ref_v, 0)})`)
    : "跳过对圆";
  const tune = sg.arm_tuning || s.debug?.arm_cal_saved || {};
  const tuneTxt = ["0", "1", "2"].map((ax) => {
    const nm = ax === "0" ? "Z" : (ax === "1" ? "X" : "R");
    const e = tune[ax] || {};
    return `${nm}=${e.speed_mm_s != null ? fmt(e.speed_mm_s, 0) : "--"}/${e.accel_mm_s2 != null ? fmt(e.accel_mm_s2, 0) : "--"}`;
  }).join(" ");
  const batchTxt = sg.mode === "grab_all"
    ? `[第 ${sg.batch_index || 0}/${sg.batch_total || 3} 件 · 已抓 ${sg.grabbed_count || 0}] `
    : "";
  setText("sg-pose-summary", `${batchTxt}${obsTxt} | ${taughtTxt} | 抓Z=${fmt(cfg.grab_z_mm, 1)} | ${ttModeTxt} | 臂速/阻尼: ${tuneTxt}`);

  const tu = cfg.target_u ?? 960;
  const tv = cfg.target_v ?? 540;
  const sgCol = Number($("sg-color")?.value ?? 4);
  const matchMats = mats.filter((m) => (sgCol === 0 && m.color_id >= 1 && m.color_id <= 6) || Number(m.color_id) === sgCol);
  let uvTxt = `夹爪UV=(${fmt(tu, 1)}, ${fmt(tv, 1)})`;
  if (matchMats.length > 0) {
    const nearest = matchMats.reduce((best, m) => {
      const d1 = Math.hypot((m.center_x ?? 0) - tu, (m.center_y ?? 0) - tv);
      const d0 = Math.hypot((best.center_x ?? 0) - tu, (best.center_y ?? 0) - tv);
      return d1 < d0 ? m : best;
    });
    const du = (nearest.center_x ?? 0) - tu;
    const dv = (nearest.center_y ?? 0) - tv;
    uvTxt += ` · 料心=(${fmt(nearest.center_x, 0)}, ${fmt(nearest.center_y, 0)}) 偏差 Δ(${du >= 0 ? "+" : ""}${fmt(du, 0)}, ${dv >= 0 ? "+" : ""}${fmt(dv, 0)})px`;
  } else {
    uvTxt += " · 视野暂未见目标色块";
  }
  setText("sg-uv-info", uvTxt);

  const lv = sg.live || {};
  const errTxt = sgState === "aligning_turntable"
    ? (lv.tt_detected ? `圆心(${fmt(lv.tt_center_u_px, 0)},${fmt(lv.tt_center_v_px, 0)}) 偏差Δ(${fmt(lv.tt_err_u_px, 0)},${fmt(lv.tt_err_v_px, 0)})px r=${fmt(lv.tt_radius_px, 0)}` : "搜索外圆中")
    : (lv.target_visible ? `Δu=${fmt(lv.err_u_px, 0)}px Δv=${fmt(lv.err_v_px, 0)}px` : "未见目标");
  const solveTxt = lv.solved_x_mm != null && lv.solved_r_deg != null
    ? ` | 解算 X=${fmt(lv.solved_x_mm, 2)} R=${fmt(lv.solved_r_deg, 2)}°${lv.solved_in_bounds ? "" : `[${lv.solved_reason}]`}`
    : (lv.tt_center_u_px != null ? ` | 圆心(${fmt(lv.tt_center_u_px, 0)},${fmt(lv.tt_center_v_px, 0)})` : "");
  const opsTxt = lv.ops_active
    ? `OPS Δ(${fmt(lv.dx_mm, 0)},${fmt(lv.dy_mm, 0)})mm Δψ=${fmt(lv.dyaw_deg, 1)}°`
    : "OPS未启";
  const blindTxt = lv.blind_phase ? " [盲区直落]" : "";
  setText(
    "sg-live-metrics",
    `${errTxt}${solveTxt} | 底盘 v(${fmt(lv.vx_mm_s, 0)},${fmt(lv.vy_mm_s, 0)}) wz=${fmt(lv.wz_deg_s, 1)} | Xv=${fmt(lv.x_vel_mm_s, 0)} Z=${fmt(lv.cur_z_mm, 1)} | ${opsTxt}${blindTxt}`,
  );
  if ($("sg-slot") && document.activeElement !== $("sg-slot") && sg.tray_slot != null) {
    $("sg-slot").value = String(sg.tray_slot);
  }
  if (!state.servoGrabFilled && typeof bindServoGrab._fill === "function") {
    bindServoGrab._fill(sg);
  }
}

/* ---------------- Arm, Gripper, Tray, HeightModel ---------------- */
async function armCommand(op, axis, extra = {}) {
  return api("/api/control/arm", { method: "POST", body: { op, axis, ...extra }, timeout: 8000 });
}

function buildAxes() {
  $("axis-grid").innerHTML = AXES.map((ax) => `
    <article class="card axis-card" data-axis="${ax.id}">
      <div class="axis-head">
        <div class="axis-name">${ax.name}<small>${ax.label}</small></div>
        <div class="btn-row">
          <span class="pill axis-state">--</span>
          <span class="pill axis-homed">--</span>
        </div>
      </div>
      <div class="axis-pos mono"><span class="axis-pos-num">--</span><small>${ax.unit}</small></div>
      <div class="axis-sub">
        <span>目标 <b class="axis-target">--</b></span>
        <span>上限 <b class="axis-max">--</b></span>
        <span>每圈 <b class="axis-mpr">--</b></span>
        <span>状态 <b class="axis-fault">--</b></span>
      </div>
      <div class="axis-actions">
        <button class="btn ghost sm" data-act="home" type="button">回零</button>
        <button class="btn ghost sm" data-act="zero" type="button">设零</button>
        <button class="btn danger sm" data-act="stop" type="button">停止</button>
      </div>
      <div class="jog-row">
        ${[-10, -2, 2, 10].map((d) => `<button class="btn ghost sm" data-act="jog" data-delta="${d}" type="button">${d > 0 ? "+" : ""}${d}</button>`).join("")}
      </div>
      <div class="axis-move">
        <input class="axis-target-input" type="number" step="${ax.step}" placeholder="目标 ${ax.unit}">
        <input class="axis-speed-input" type="number" min="1" step="5" value="${ax.defSpeed}" title="移动速度 (${ax.unit}/s)" placeholder="速度 ${ax.unit}/s">
        <input class="axis-accel-input" type="number" min="1" step="10" value="${ax.defAccel}" title="加速度/阻尼 (越小越柔和丝滑)" placeholder="阻尼 ${ax.unit}/s²">
        <button class="btn primary sm" data-act="move" type="button">移动</button>
        <button class="btn ghost sm" data-act="set-speed" type="button">写入速度/阻尼</button>
      </div>
      ${ax.id === 2 ? `<div class="axis-move">
        <input class="axis-rotmin-input" type="number" step="1" placeholder="旋转下限 °">
        <input class="axis-rotmax-input" type="number" step="1" placeholder="旋转上限 °">
        <button class="btn soft-blue sm" data-act="set-rotlim" type="button">写入 R 限位</button>
      </div>
      <div class="axis-move">
        <input class="axis-rotz-input" type="number" step="5" min="0" max="220" placeholder="允许旋转的最低 Z (mm)，默认 75">
        <button class="btn ghost sm" data-act="set-rotz" type="button">写入旋转高度</button>
      </div>` : ""}
      <details class="axis-cal">
        <summary class="summary-toggle">量程与限位校准</summary>
        <div class="sub mt8">${ax.id === 0 ? "Z轴禁碰撞测程，请升至最高安全点后设软上限" : (ax.id === 2 ? "R旋转轴行程 -180° ~ +360°（支持负角度与整圈旋转，阻尼越小越丝滑）" : "软上限与每圈行程设置（阻尼越小启停越柔和）")}</div>
        <div class="btn-row wrap mt8">
          ${ax.id === 1 ? `<button class="btn soft-blue sm" data-act="travel" type="button">自动测程(op=8)</button>` : ""}
          ${ax.id !== 2 ? `<button class="btn ghost sm" data-act="set-max-cur" type="button">当前设为软上限</button>` : ""}
        </div>
        ${ax.id === 2 ? "" : `<div class="axis-cal-row">
          <input class="axis-max-input" type="number" step="0.1" placeholder="软上限 ${ax.unit}">
          <button class="btn ghost sm" data-act="set-max" type="button">设上限</button>
        </div>`}
        <div class="axis-cal-row">
          <input class="axis-mpr-input" type="number" step="0.1" placeholder="每圈 ${ax.unit}">
          <button class="btn ghost sm" data-act="set-mpr" type="button">设每圈</button>
        </div>
      </details>
    </article>`).join("");

  $("axis-grid").addEventListener("click", async (ev) => {
    const btn = ev.target.closest("button[data-act]");
    if (!btn) return;
    const card = btn.closest(".axis-card");
    const axis = AXES[Number(card.dataset.axis)];
    const act = btn.dataset.act;
    try {
      if (act === "home") {
        if (!await confirmDialog("轴回零", `确认对 <b>${axis.name}（${axis.label}）</b> 执行回零？`, "回零")) return;
        await armCommand(1, axis.id);
        toast(`${axis.name} 轴回零已发送`);
      } else if (act === "zero") {
        if (!await confirmDialog("设软零点", `把 <b>${axis.name} 轴</b> 当前位置设为 0？`, "设零")) return;
        await armCommand(5, axis.id);
        toast(`${axis.name} 轴已设零`);
      } else if (act === "stop") {
        await armCommand(3, axis.id);
        toast(`${axis.name} 轴已停止`);
      } else if (act === "jog") {
        const delta = Number(btn.dataset.delta);
        const spd = num(card.querySelector(".axis-speed-input")?.value);
        const acc = num(card.querySelector(".axis-accel-input")?.value);
        const axState = state.lastArm?.[String(axis.id)] || {};
        const basePos = (axState.moving && num(axState.target) !== null) ? num(axState.target) : num(axState.pos);
        if (spd !== null && spd > 0 && basePos !== null) {
          const extra = { target_cmm: Math.round((basePos + delta) * 100), speed: Math.round(spd * 10) };
          if (acc !== null && acc > 0) extra.accel = Math.round(acc);
          await armCommand(2, axis.id, extra);
        } else {
          await armCommand(6, axis.id, { target_cmm: Math.round(delta * 100) });
        }
        toast(`${axis.name} 点动 ${delta > 0 ? "+" : ""}${delta}${axis.unit}`);
      } else if (act === "set-speed") {
        const spd = num(card.querySelector(".axis-speed-input")?.value);
        const acc = num(card.querySelector(".axis-accel-input")?.value);
        if (spd === null || spd <= 0) return toast("速度需大于 0", false);
        if (acc !== null && acc <= 0) return toast("阻尼/加速度需大于 0", false);
        await api("/api/control/arm_speed", {
          method: "POST",
          body: { axis: axis.id, speed_mm_s: spd, ...(acc !== null ? { accel_mm_s2: acc } : {}) },
        });
        toast(`${axis.name} 已写入 速度=${spd} ${acc !== null ? `阻尼=${acc}` : ""}`);
      } else if (act === "move") {
        const val = num(card.querySelector(".axis-target-input").value);
        if (val === null) return toast("请输入目标位置", false);
        const spd = num(card.querySelector(".axis-speed-input")?.value);
        const acc = num(card.querySelector(".axis-accel-input")?.value);
        const extra = { target_cmm: Math.round(val * 100) };
        if (spd !== null && spd > 0) extra.speed = Math.round(spd * 10);
        if (acc !== null && acc > 0) extra.accel = Math.round(acc);
        await armCommand(2, axis.id, extra);
        toast(`${axis.name} 移动到 ${val}${axis.unit}`);
      } else if (act === "travel" && axis.id === 1) {
        if (!await confirmDialog("X轴自动测程", "确认 X 轴无障碍且已回零，开始碰撞测程？", "开始")) return;
        await armCommand(8, axis.id);
        toast("X 轴自动测程已启动");
      } else if (act === "set-max-cur") {
        const curPos = num(state.lastArm?.[String(axis.id)]?.pos);
        if (curPos === null || curPos < 1 || curPos > 500) return toast("当前位置需在 1 ~ 500 之间", false);
        await armCommand(13, axis.id, { target_cmm: Math.round(curPos * 100) });
        toast(`${axis.name} 软上限设为 ${fmt(curPos, 2)}`);
      } else if (act === "set-max") {
        const val = num(card.querySelector(".axis-max-input").value);
        if (val === null || val < 1 || val > 500) return toast("软上限需在 1 ~ 500", false);
        await armCommand(13, axis.id, { target_cmm: Math.round(val * 100) });
        toast(`${axis.name} 软上限设为 ${val}`);
      } else if (act === "set-rotlim") {
        const lo = num(card.querySelector(".axis-rotmin-input").value);
        const hi = num(card.querySelector(".axis-rotmax-input").value);
        if (lo === null && hi === null) return toast("请至少填一个角度", false);
        if (lo !== null && hi !== null && lo >= hi) return toast("下限必须小于上限", false);
        const body = {};
        if (lo !== null) body.min_deg = lo;
        if (hi !== null) body.max_deg = hi;
        const r = await api("/api/control/rotate_limit", { method: "POST", body, timeout: 8000 });
        toast(`R 轴限位已写入：${r.min_deg ?? "-"}° ~ ${r.max_deg ?? "-"}°`);
      } else if (act === "set-rotz") {
        const z = num(card.querySelector(".axis-rotz-input").value);
        if (z === null || z < 0 || z > 220) return toast("旋转高度需在 0~220mm", false);
        const r = await api("/api/control/rotate_limit", { method: "POST", body: { min_z_mm: z }, timeout: 8000 });
        toast(`R 轴旋转最低高度已设为 ${r.rotate_min_z_mm}mm`);
      } else if (act === "set-mpr") {
        const val = num(card.querySelector(".axis-mpr-input").value);
        if (val === null || val < 5 || val > 500) return toast("每圈需在 5 ~ 500", false);
        await armCommand(12, axis.id, { target_cmm: Math.round(val * 100) });
        toast(`${axis.name} 每圈设为 ${val}`);
      }
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
}

function bindGripperAndWorkcell() {
  $("btn-autohome-start").addEventListener("click", async () => {
    if (!await confirmDialog("全轴自动回零", "确认清空机械臂运动并按 R先归零 → X与Z同步回零 → 抬升顺序执行全轴回零？", "开始回零")) return;
    try {
      await api("/api/control/arm_auto_home", { method: "POST", body: { action: "start", force_all: true } });
      toast("已启动全轴回零");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-xzr-fill").addEventListener("click", () => {
    const a = state.lastArm || {};
    if (a["1"]?.pos != null) $("xzr-x").value = Number(a["1"].pos).toFixed(1);
    if (a["0"]?.pos != null) $("xzr-z").value = Number(a["0"].pos).toFixed(1);
    if (a["2"]?.pos != null) $("xzr-r").value = Number(a["2"].pos).toFixed(1);
    toast("已填入当前三轴坐标");
  });
  $("btn-xzr-move").addEventListener("click", async () => {
    const body = {};
    const vx = num($("xzr-x").value);
    const vz = num($("xzr-z").value);
    const vr = num($("xzr-r").value);
    if (vx !== null) body.x = vx;
    if (vz !== null) body.z = vz;
    if (vr !== null) body.r = vr;
    if (Object.keys(body).length === 0) return toast("请至少填写 X、Z、R 中的一个目标值", false);
    const readAxisTune = (axId, keySpd, keyAcc) => {
      const card = document.querySelector(`.axis-card[data-axis="${axId}"]`);
      const spd = num(card?.querySelector(".axis-speed-input")?.value);
      const acc = num(card?.querySelector(".axis-accel-input")?.value);
      if (spd !== null && spd > 0) body[keySpd] = spd;
      if (acc !== null && acc > 0) body[keyAcc] = acc;
    };
    readAxisTune(0, "z_speed", "z_accel");
    readAxisTune(1, "x_speed", "x_accel");
    readAxisTune(2, "r_speed", "r_accel");
    try {
      await api("/api/control/arm_move_xzr", { method: "POST", body, timeout: 10000 });
      toast("已下发三轴联动移动");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-autohome-stop").addEventListener("click", async () => {
    try {
      await api("/api/control/arm_auto_home", { method: "POST", body: { action: "stop" } });
      toast("已中止自动回零");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("autohome-enabled").addEventListener("change", async () => {
    try {
      await api("/api/control/arm_auto_home", {
        method: "POST",
        body: { action: "config", enabled: $("autohome-enabled").checked },
      });
      toast($("autohome-enabled").checked ? "已开启开机自动回零" : "已关闭开机自动回零");
    } catch (e) { toast(e.message, false); }
  });

  $("btn-grip-move").addEventListener("click", async () => {
    const position = num($("grip-pos").value);
    const speed = num($("grip-speed").value) ?? 400;
    if (position === null) return toast("请输入有效夹爪刻度", false);
    try {
      await api("/api/control/gripper", { method: "POST", body: { position, speed } });
      toast(`夹爪移动到 ${position}`);
    } catch (e) { toast(e.message, false); }
  });
  $("btn-grip-save-speed").addEventListener("click", async () => {
    const raw = num($("grip-speed").value);
    if (raw === null) return toast("请输入有效夹爪速度 (0-4095)", false);
    const speed = Math.max(0, Math.min(4095, Math.round(raw)));
    $("grip-speed").value = speed;
    try {
      await api("/api/control/gripper_cal", { method: "POST", body: { action: "set_speed", speed } });
      toast(`已写入夹爪速度 ${speed}`);
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });

  document.querySelectorAll("button[data-grip-apply]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      try {
        await api("/api/control/gripper_cal", {
          method: "POST",
          body: { action: "apply", point: btn.dataset.gripApply, speed: num($("grip-speed").value) ?? 400 },
        });
        toast(`夹爪执行 ${btn.dataset.gripApply}`);
      } catch (e) { toast(e.message, false); }
    });
  });

  $("btn-grip-cal-enter").addEventListener("click", async () => {
    try { await api("/api/control/gripper_cal", { method: "POST", body: { action: "enter" } }); toast("夹爪已卸力进入标定"); }
    catch (e) { toast(e.message, false); }
  });
  $("btn-grip-cal-mid").addEventListener("click", async () => {
    if (!await confirmDialog("舵机置中(2048)", "请先将夹爪手工掰至半开，再点击置中清除跨零偏置。", "置中")) return;
    try { await api("/api/control/gripper_cal", { method: "POST", body: { action: "set_midpoint" } }); toast("舵机零点已置中为 2048"); }
    catch (e) { toast(e.message, false); }
  });
  document.querySelectorAll("button[data-grip-cap]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      try {
        await api("/api/control/gripper_cal", { method: "POST", body: { action: "capture", point: btn.dataset.gripCap } });
        toast(`已记录标定点: ${btn.dataset.gripCap}`);
        refreshOnce();
      } catch (e) { toast(e.message, false); }
    });
  });
  $("btn-grip-cal-exit").addEventListener("click", async () => {
    try { await api("/api/control/gripper_cal", { method: "POST", body: { action: "exit" } }); toast("夹爪已锁力退出标定"); }
    catch (e) { toast(e.message, false); }
  });
  $("btn-grip-cal-clear").addEventListener("click", async () => {
    if (!await confirmDialog("清空夹爪标定", "确认清空已保存的闭合/中位/张开三点记录？", "清空")) return;
    try { await api("/api/control/gripper_cal", { method: "POST", body: { action: "clear" } }); toast("已清空夹爪标定"); }
    catch (e) { toast(e.message, false); }
  });

  document.querySelectorAll("button[data-tray-slot]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const slot = Number(btn.dataset.traySlot);
      try {
        const res = await api("/api/control/tray", { method: "POST", body: { slot, speed: num($("tray-speed").value) ?? 500 } });
        setText("tray-result", `已转至槽位 ${slot} (tick=${res.pos})`);
        toast(`车载托盘转至槽位 ${slot}`);
        refreshOnce();
      } catch (e) { toast(e.message, false); }
    });
  });
  $("btn-tray-move").addEventListener("click", async () => {
    const pos = num($("tray-tick").value);
    const speed = num($("tray-speed").value) ?? 500;
    if (pos === null) return toast("请输入刻度 (0-4095)", false);
    try {
      const res = await api("/api/control/tray", { method: "POST", body: { pos, speed } });
      setText("tray-result", `手动定位 tick=${res.pos}`);
      toast(`托盘转到 ${res.pos}`);
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-tray-save-speed").addEventListener("click", async () => {
    const raw = num($("tray-speed").value);
    if (raw === null) return toast("请输入有效托盘速度 (0-4095)", false);
    const speed = Math.max(0, Math.min(4095, Math.round(raw)));
    $("tray-speed").value = speed;
    try {
      await api("/api/control/tray", { method: "POST", body: { action: "set_speed", speed } });
      setText("tray-result", `已写入并保存托盘默认速度: ${speed}`);
      toast(`已写入托盘速度 ${speed}`);
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-tray-cal-enter").addEventListener("click", async () => {
    try {
      await api("/api/control/tray_cal", { method: "POST", body: { action: "enter" } });
      toast("已切换到托盘舵机 ID=2 并卸力，可手转对准");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-tray-cal-mid").addEventListener("click", async () => {
    if (!await confirmDialog("托盘舵机置中(2048)", "请先手转托盘到槽位0装料基准，再点击置中。置中后重新记录一次基准。", "置中")) return;
    try {
      await api("/api/control/tray_cal", { method: "POST", body: { action: "set_midpoint" } });
      toast("托盘舵机 ID=2 零点已置中为 2048");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  async function saveTrayIndexing() {
    return api("/api/control/tray_cal", { method: "POST", body: {
      action: "configure_indexing", step_deg: num($("tray-step-deg").value) ?? 60,
      direction: Number($("tray-direction").value),
    }});
  }
  $("btn-tray-index-save").addEventListener("click", async () => {
    try { await saveTrayIndexing(); toast("已保存每格角度与方向"); refreshOnce(); }
    catch (e) { toast(e.message, false); }
  });
  $("btn-tray-base").addEventListener("click", async () => {
    try {
      await saveTrayIndexing();
      await api("/api/control/tray_cal", { method: "POST", body: {action: "capture_base"} });
      toast("已记录槽位0，其余槽位按角度生成"); refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-tray-cal-exit").addEventListener("click", async () => {
    try {
      await api("/api/control/tray_cal", { method: "POST", body: { action: "exit" } });
      toast("已锁力并切回夹爪舵机 ID=1 遥测");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });
  $("btn-tray-cal-clear").addEventListener("click", async () => {
    if (!await confirmDialog("清空托盘标定标记", "确认清除槽位 0/1/2 的已校准标记？", "清空")) return;
    try {
      await api("/api/control/tray_cal", { method: "POST", body: { action: "clear" } });
      toast("已清空托盘标定标记");
      refreshOnce();
    } catch (e) { toast(e.message, false); }
  });

  $("btn-wc-reload").addEventListener("click", () => loadWorkcellPoses(true));
  $("btn-wc-save").addEventListener("click", saveWorkcellPoses);
  ["hm-floor", "hm-grip", "hm-mat-h", "hm-stack-clr", "hm-table-h", "hm-tray-h", "hm-safe-z"].forEach((id) => {
    $(id).addEventListener("input", updateHeightPreview);
  });
}

function updateHeightPreview() {
  const floor = num($("hm-floor").value) ?? 0;
  const grip = num($("hm-grip").value) ?? 22;
  const matH = num($("hm-mat-h").value) ?? 76;
  const clr = num($("hm-stack-clr").value) ?? 2;
  const tblH = num($("hm-table-h").value) ?? 90;
  const trayH = num($("hm-tray-h").value) ?? 43;
  setText("hm-preview",
    `推算Z(mm)：转盘 ${(floor + tblH + grip).toFixed(1)} · 环首层 ${(floor + grip).toFixed(1)} · 码垛 ${(floor + grip + matH + clr).toFixed(1)} · 托盘 ${(floor + trayH + grip).toFixed(1)}`);
}

async function loadWorkcellPoses(notify = false) {
  try {
    const res = await api("/api/workcell/poses");
    const hm = res.poses?.height_model || {};
    $("hm-floor").value = hm.floor_z_mm ?? 0;
    $("hm-grip").value = hm.grip_offset_mm ?? 22;
    $("hm-mat-h").value = hm.material_height_mm ?? 76;
    $("hm-stack-clr").value = hm.stack_clearance_mm ?? 2;
    $("hm-table-h").value = hm.default_table_height_mm ?? 90;
    $("hm-tray-h").value = hm.tray_deck_height_mm ?? 43;
    $("hm-safe-z").value = hm.safe_z_mm ?? 142;
    $("hm-focal-k").value = hm.focal_radius_k ?? 90900;
    $("hm-use-param").checked = hm.use_parametric !== false;
    $("hm-auto-radius").checked = hm.auto_height_from_radius !== false;
    $("hm-tof").checked = !!hm.tof_enabled;
    const tt = res.poses?.tray_turntable || {};
    if (tt.speed !== undefined) $("tray-speed").value = tt.speed;
    updateHeightPreview();
    state.workcellLoaded = true;
    if (notify) toast("已重载参数化高度模型");
  } catch (e) { if (notify) toast(e.message, false); }
}

async function saveWorkcellPoses() {
  const height_model = {
    floor_z_mm: num($("hm-floor").value) ?? 0,
    grip_offset_mm: num($("hm-grip").value) ?? 22,
    material_height_mm: num($("hm-mat-h").value) ?? 76,
    stack_clearance_mm: num($("hm-stack-clr").value) ?? 2,
    default_table_height_mm: num($("hm-table-h").value) ?? 90,
    tray_deck_height_mm: num($("hm-tray-h").value) ?? 43,
    safe_z_mm: num($("hm-safe-z").value) ?? 142,
    focal_radius_k: num($("hm-focal-k").value) ?? 90900,
    use_parametric: $("hm-use-param").checked,
    auto_height_from_radius: $("hm-auto-radius").checked,
    tof_enabled: $("hm-tof").checked,
  };
  try {
    await api("/api/workcell/poses", { method: "POST", body: { height_model } });
    updateHeightPreview();
    toast("高度模型已保存到 workcell_poses.json");
  } catch (e) { toast(e.message, false); }
}

function renderArm(s) {
  const ah = s.debug?.arm_auto_home || {};
  const ahState = ah.state || "idle";
  setPill($("autohome-state-pill"), AUTO_HOME_STATES[ahState] || ahState,
    ahState === "done" ? "ok" : (ahState === "failed" ? "bad" : (ah.active ? "accent" : "")));
  setText("autohome-reason", ah.reason ? `状态说明: ${ah.reason}` : "开机或下位机复位后自动执行三轴归零（R先归零，X/Z同步归0mm）");
  if ($("autohome-enabled") && ah.enabled !== undefined && document.activeElement !== $("autohome-enabled")) {
    $("autohome-enabled").checked = !!ah.enabled;
  }

  const arm = s.debug?.arm || {};
  const armSaved = s.debug?.arm_cal_saved || {};
  state.lastArm = arm;
  for (const ax of AXES) {
    const card = document.querySelector(`.axis-card[data-axis="${ax.id}"]`);
    if (!card) continue;
    const item = arm[String(ax.id)] || {};
    const spdInput = card.querySelector(".axis-speed-input");
    const accInput = card.querySelector(".axis-accel-input");
    const savedSpd = armSaved[String(ax.id)]?.speed_mm_s;
    const savedAcc = armSaved[String(ax.id)]?.accel_mm_s2;
    if (!state.armSpeedsFilled && spdInput && savedSpd != null && document.activeElement !== spdInput) {
      spdInput.value = savedSpd;
    }
    if (!state.armSpeedsFilled && accInput && savedAcc != null && document.activeElement !== accInput) {
      accInput.value = savedAcc;
    }
    const unit = item.unit || ax.unit;
    const stateName = item.state_name || "UNKNOWN";
    const fault = item.fault_name || "NONE";
    const homed = !!item.homed;
    const faulted = fault !== "NONE" || stateName === "FAULT";

    card.querySelector(".axis-pos-num").textContent = fmt(item.pos, 2);
    card.querySelector(".axis-target").textContent = `${fmt(item.target, 2)} ${unit}`;
    card.querySelector(".axis-max").textContent = item.max_limit != null ? `${fmt(item.max_limit, 1)} ${unit}` : "--";
    card.querySelector(".axis-mpr").textContent = item.units_per_rev != null ? fmt(item.units_per_rev, 2) : "--";

    const reject = item.last_reject_name || "NONE";
    card.querySelector(".axis-fault").textContent = fault !== "NONE"
      ? (FAULTS[fault] || fault)
      : (reject !== "NONE" ? (REJECTS[reject] || reject) : "正常");

    setPill(card.querySelector(".axis-state"), ARM_STATES[stateName] || stateName,
      faulted ? "bad" : (["MOVING", "VEL", "TRAVEL"].includes(stateName) ? "accent" : (homed ? "ok" : "warn")));
    setPill(card.querySelector(".axis-homed"), homed ? "已回零" : "未回零", homed ? "ok" : "warn");
  }
  if (!state.armSpeedsFilled && Object.keys(armSaved).length > 0) {
    state.armSpeedsFilled = true;
  }

  const grip = s.debug?.gripper || {};
  const gcal = s.debug?.gripper_cal || {};
  const gsaved = s.debug?.gripper_cal_saved || {};
  const tcal = s.debug?.tray_cal || {};
  if (document.activeElement !== $("tray-step-deg") && !state.trayIndexFilled) {
    $("tray-step-deg").value = tcal.step_deg ?? 60;
    $("tray-direction").value = String(tcal.direction ?? 1);
    state.trayIndexFilled = true;
  }
  if (!state.gripSpeedFilled && $("grip-speed") && gsaved.speed != null && document.activeElement !== $("grip-speed")) {
    $("grip-speed").value = gsaved.speed;
    state.gripSpeedFilled = true;
  }
  if (!state.traySpeedFilled && $("tray-speed") && tcal.speed != null && document.activeElement !== $("tray-speed")) {
    $("tray-speed").value = tcal.speed;
    state.traySpeedFilled = true;
  }
  const mask = Number(gcal.captured_mask ?? grip.captured_mask ?? 0);
  const savedMask = (gsaved.closed_raw != null ? 1 : 0) | (gsaved.center_raw != null ? 2 : 0) | (gsaved.open_raw != null ? 4 : 0);

  if (tcal.active) {
    setPill($("grip-online"), "被托盘占用", "warn");
    setPill($("grip-torque"), "等待切回", "");
    setText("grip-live-pos", "托盘标定中(总线正读 ID=2)");
  } else {
    setPill($("grip-online"), grip.online ? "在线" : "离线", grip.online ? "ok" : "warn");
    setPill($("grip-torque"), grip.torque_enabled ? "锁力中" : "已释力", grip.torque_enabled ? "accent" : "");
    setText("grip-live-pos", grip.wrapped_negative
      ? `跨零 ${grip.pos_signed}（先置中2048）`
      : (grip.pos != null ? `${grip.pos}${grip.moving ? " (运动中)" : ""}` : "--"));
  }
  setPill($("grip-cal-pill"),
    (!tcal.active && gcal.active) ? "标定中" : (((mask & 5) === 5 || (savedMask & 5) === 5) ? "已校准" : "未校准"),
    (!tcal.active && gcal.active) ? "accent" : (((mask & 5) === 5 || (savedMask & 5) === 5) ? "ok" : "warn"));

  const cVal = (mask & 1) ? gcal.closed_raw : gsaved.closed_raw;
  const mVal = (mask & 2) ? gcal.center_raw : gsaved.center_raw;
  const oVal = (mask & 4) ? gcal.open_raw : gsaved.open_raw;
  setText("grip-cal-points", `闭 ${cVal ?? "—"} / 中 ${mVal ?? "—"} / 开 ${oVal ?? "—"}`);

  setText("grip-result", (!tcal.active && grip.err_status)
    ? `异常码 ${grip.err_status}${grip.err_status & 32 ? "（过载，先释力再置中2048）" : ""}`
    : ((!tcal.active && grip.wrapped_negative) ? "当前编码器跨零，请掰半开后点「舵机置中(2048)」" : "三点标定会自动持久化；已校准可直接点一键开合。"));

  const tMask = Number(tcal.captured_mask ?? 0);
  const tSlots = tcal.slot_positions || {};
  setPill($("tray-online"),
    tcal.active ? (tcal.telemetry_fresh ? (tcal.online ? "ID=2在线" : "ID=2离线") : "切换中...") : "待标定",
    tcal.active ? (tcal.online ? "ok" : "warn") : "");
  setPill($("tray-torque"),
    tcal.active ? (tcal.torque_enabled ? "锁力中" : "已释力") : "锁力待命",
    tcal.active ? (tcal.torque_enabled ? "accent" : "warn") : "");
  setPill($("tray-cal-pill"),
    tcal.active ? "标定中" : ((tMask & 7) === 7 ? "已校准" : `已标 ${(tMask & 1 ? 1 : 0) + (tMask & 2 ? 1 : 0) + (tMask & 4 ? 1 : 0)}/3`),
    tcal.active ? "accent" : ((tMask & 7) === 7 ? "ok" : "warn"));
  setText("tray-live-pos", tcal.active
    ? (tcal.wrapped_negative
      ? `跨零 ${tcal.pos_signed}（先置中2048）`
      : (tcal.pos != null ? `${tcal.pos}${tcal.moving ? " (运动中)" : ""}` : (tcal.telemetry_fresh ? "无读数" : "等待ID=2...")))
    : "点击「进入对准(释力)」后实时显示");
  setText("tray-cal-points",
    `${tSlots["0"] ?? "—"}${(tMask & 1) ? "✓" : ""} / ${tSlots["1"] ?? "—"}${(tMask & 2) ? "✓" : ""} / ${tSlots["2"] ?? "—"}${(tMask & 4) ? "✓" : ""}`);
  if (tcal.active) {
    setText("tray-result", tcal.err_status
      ? `ID=2 异常码 ${tcal.err_status}${tcal.err_status & 32 ? "（过载，先置中2048）" : ""}`
      : (tcal.wrapped_negative ? "托盘编码器跨零，请在槽位0基准位置点「舵机置中(2048)」" : "正在实时读取托盘 ID=2 编码器，手转槽位0对准装料位置后记录一次基准，再点「退出锁力」。"));
  } else if ($("tray-result")?.textContent === "--") {
    setText("tray-result", (tMask & 7) === 7
      ? "三槽位已校准，可直接点击上方「一键槽位 0/1/2」转动。"
      : "点「进入对准(释力)」后可手转托盘直接记录 3 个槽位刻度。");
  }
}

function renderTopAndLogs(s) {
  const chip = $("chip-link");
  const linkOk = !!s.serial_open;
  chip.className = "link-chip " + (s.status?.estop ? "warn" : (linkOk ? "ok" : ""));
  setText("chip-link-txt", s.status?.estop ? "急停锁止" : (linkOk ? "桥接在线" : "下位机离线"));

  const evs = Array.isArray(s.events) ? s.events.slice(-15).reverse() : [];
  $("event-log").innerHTML = evs.length
    ? evs.map(([ts, msg]) => `<div>[${fmt(ts, 1)}s] ${esc(msg)}</div>`).join("")
    : `<div class="sub">暂无操作日志</div>`;
}

async function refreshOnce() {
  try {
    const s = await api("/api/state", { timeout: 2500 });
    state.data = s;
    renderTopAndLogs(s);
    renderVision(s);
    renderArm(s);
  } catch {
    const chip = $("chip-link");
    if (chip) chip.className = "link-chip";
    setText("chip-link-txt", "UI 断连");
  }
}

async function pollStreamStats() {
  refreshRingCalibStatus();
  try {
    const st = await api("/api/stream/status", { timeout: 2500 });
    setText("hud-stream-fps", st.fps ? `流 ${fmt(st.fps, 1)} fps` : (st.active ? "推流中" : "未启动"));
  } catch {
    setText("hud-stream-fps", "流状态未知");
  }
}

document.addEventListener("DOMContentLoaded", () => {
  buildAxes();
  bindGlobal();
  bindVision();
  bindGripperAndWorkcell();
  setStreamSource("main-ov", true);
  loadWorkcellPoses(false);
  refreshOnce();
  pollStreamStats();
  setInterval(refreshOnce, 250);
  setInterval(pollStreamStats, 2000);
});
