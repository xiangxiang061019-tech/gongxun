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
  MOTOR: "电机/总线异常",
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
  Z_BELOW_ROTATE_SAFE_HEIGHT: "Z 低于标定旋转高度，禁止旋转",
};

const AUTO_HOME_STATES = {
  idle: "待命",
  waiting_ready: "等待就绪",
  homing_r: "R 轴归零中",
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
  tab: "vision",
  streamSrcKey: "main-ov",
  lastArm: {},
  armSpeedsFilled: false,
  gripSpeedFilled: false,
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

  bindStationLab();
  bindWorkcellPick();
}

function bindWorkcellPick() {
  const panel = $("workcell-pick"), color = $("wc-color"), slot = $("sg-slot");
  const controls = panel.querySelectorAll("input, select, button:not(#wc-stop)");
  const checks = panel.querySelectorAll("[data-check]");
  const trimX = $("wc-trim-x"), trimR = $("wc-trim-r");
  const motionFirst = $("wc-motion-first"), pref = "r1.workcell.require_motion_first";
  // This browser preference is never written to the robot's pose file.
  try { motionFirst.checked = localStorage.getItem(pref) === "true"; }
  catch { motionFirst.checked = false; }
  motionFirst.addEventListener("change", () => {
    try { localStorage.setItem(pref, String(motionFirst.checked)); }
    catch { result("浏览器无法保存选项，本次页面仍可使用", true); }
  });
  const tune = [...panel.querySelectorAll("input[data-tune]")];
  const unsaved = () => tune.filter(el => el.dataset.dirty);
  for (const field of tune) field.addEventListener("input", () => {
    field.dataset.dirty = "yes";
    setText("tune-state", "参数尚未保存");
  });
  function readTuning() {
    const values = {};
    for (const el of unsaved()) {
      if (!el.checkValidity()) {
        el.focus();
        throw new Error("请按标示范围输入有效数值，最多两位小数");
      }
      const {ring, tune:key} = el.dataset;
      const group = ring ? ((values.ring_trim ??= {})[ring] ??= {}) : values;
      group[key] = el.type === "checkbox" ? el.checked : el.valueAsNumber;
    }
    if (!Object.keys(values).length) throw new Error("参数没有改动");
    return values;
  }
  function paintTuning(doc) {
    const cfg = doc.speed_accuracy;
    for (const el of tune) {
      if (el.dataset.dirty || document.activeElement === el) continue;
      const {ring, tune:key} = el.dataset;
      const value = ring ? cfg?.ring_trim?.[ring]?.[key] : cfg?.[key];
      if (el.type === "checkbox") el.checked = value === true;
      else if (Number.isFinite(value)) el.value = String(value);
    }
    const fine = doc.three_ring_drop;
    const labels = {ROUGH:"加工预估", STORAGE:"暂存预估", VIEW:"当前画面", REF:"标定基准"};
    const advice = Object.entries(doc.parking || {}).map(([key, mm]) =>
      labels[key] + " · " + (mm === 0 ? "三环全直达，无需移车" : Number.isFinite(mm) ?
        "参考停靠点向" + (mm > 0 ? "前" : "后") + "移 " + fmt(Math.abs(mm), 1) + " mm" :
        "当前朝向没有共同直达位置"));
    setText("wc-parking", advice.length ? advice.join("\n") + "\n仅供停靠参考，试验不会驱动底盘。" : "");
    setText("fine-report", fine?.validation?.length === 3 ?
      "独立验放 · " + fine.validation.map(row => row.ring_id + " 环 " + format(row.error_mm, " mm")).join(" / ") +
      "\n峰值 " + format(fine.max_mm, " mm") + " · k1 " + fmt(doc.hand_eye.k1_radial,5) +
      (Number.isFinite(fine.effective_height_mm) && cfg?.material_centroid_mm !== fine.effective_height_mm ?
        "\n质心高度已改变，上次验放按 " + format(fine.effective_height_mm, " mm") + " 计算，请重新精校。" : "") +
      (Object.values(cfg?.ring_trim || {}).some(row => row.dx_mm || row.dr_deg) ?
        "\n已启用微调，以上验放值不含微调。" : "") : "");
  }
  const heights = panel.querySelectorAll(".wc-z");
  for (const row of heights) {
    const input = row.querySelector("input");
    input.addEventListener("input", () => { row.dataset.dirty = "yes"; });
    for (const step of row.querySelectorAll("[data-adjust]")) {
      step.addEventListener("click", () => {
        if (!Number.isFinite(input.valueAsNumber)) return result("请先手输或示教该高度", true);
        input.value = (input.valueAsNumber + Number(step.dataset.adjust)).toFixed(2);
        input.dispatchEvent(new Event("input", {bubbles:true}));
      });
    }
  }
  let trimEdited = false;
  for (const field of [trimX, trimR]) field.addEventListener("input", () => { trimEdited = true; });
  const bar = panel.querySelector(".wc-tools"), halt = $("wc-stop");
  // Reuse the same stop button if the operator scrolls away or changes tabs.
  function locateStop() {
    const rect = bar.getBoundingClientRect();
    const top = Math.max(0, $("main").getBoundingClientRect().top);
    if (!rect.height || rect.top < top || rect.bottom > innerHeight) {
      if (halt.parentElement !== document.body) document.body.append(halt);
    } else if (halt.parentElement !== bar) bar.insertBefore(halt, $("wc-result"));
  }
  function watchStop(on) {
    const change = on ? "addEventListener" : "removeEventListener";
    document[change]("scroll", locateStop, true);
    window[change]("resize", locateStop);
    document.querySelectorAll(".tab-btn").forEach(b => b[change]("click", locateStop));
    if (on) locateStop();
    else if (halt.parentElement !== bar) bar.insertBefore(halt, $("wc-result"));
  }
  let data, busy = false, pending = false, stopped = false, revision = 0;
  let activeKind = "hand_eye";
  const format = (v, unit) => Number.isFinite(v) ? fmt(v, 2) + unit : "未标定";
  function result(text, error = false) {
    $("wc-result").classList.toggle("bad", error);
    setText("wc-result", text);
  }
  function describe(hit, showZ) {
    if (hit?.error) return hit.error;
    if (!hit) return "等待标定";
    const base = "X " + format(hit.x," mm") + "　R " + format(hit.r,"°");
    const signed = value => (value >= 0 ? "+" : "") + format(value, " mm");
    const steps = hit.station_steps;
    const distinct = steps && Math.abs(steps.ROUGH - steps.STORAGE) > 0.005;
    const reach = hit.reach === "assist" ?
      "自动直行 " + (distinct ? "加工 " + signed(steps.ROUGH) + " / 暂存 " + signed(steps.STORAGE) :
        signed(hit.step_mm)) + " 补行程 · " : hit.reach === "direct" ? "原地可达 · " : "";
    return reach + (showZ ? hit.source + " · " + base + "　Z " + format(hit.z," mm") : base);
  }
  function paintRing() {
    const selected = $("wc-ring").value, layer = $("wc-layer").value;
    const records = data?.solutions?.[layer], hit = records?.[selected];
    $("wc-outer").hidden = layer !== "2" || !data?.camera_ops?.outer_for_stack;
    const warnings = data?.warnings || {};
    const stale = (data?.camera_ops?.mode !== "legacy" && warnings.camera_ops_extrinsic) ||
      warnings.hand_eye || warnings.rings || (layer === "2" && warnings.stacking);
    setText("wc-ring-summary", ["1", "2", "3"].map(k =>
      (k === selected ? "已选 " : "") + k + " 号环　" + describe(records?.[k], k === selected)).join("\n"));
    setText("wc-ring-hint", stale ? stale + "，试放和试抓均已拦截。" : hit?.reach === "assist" ?
      "此环需在比赛工位完成 OPS 对准后自动直行。单环试验不驱动底盘，试放和试抓均已拦截。" :
      hit?.source === "地图预估" ? "当前为地图预估。请到观测位拍摄完整三环，再进行单环试验。" : "");
  }
  function paint(doc) {
    data = doc;
    paintTuning(doc);
    let count = 0;
    checks.forEach(el => {
      const ready = !!doc.lamps?.[el.dataset.check];
      el.dataset.ready = String(ready);
      el.title = doc.errors?.[el.dataset.check] || "";
      if (ready) count++;
    });
    setText("wc-count", "就绪 " + count + " / 5");
    setText("wc-ready", doc.message);
    $("wc-ready").classList.toggle("ok", doc.ready);
    heights.forEach(row => {
      const input = row.querySelector("input"), z = doc.work_z?.[row.dataset.height];
      row.querySelector("output").textContent = format(z, " mm");
      if (row.dataset.dirty !== "yes" && document.activeElement !== input)
        input.value = Number.isFinite(z) ? z.toFixed(2) : "";
      if (doc.z_limits) {
        input.min = doc.z_limits.min_limit;
        input.max = doc.z_limits.max_limit;
      }
    });
    setText("wc-safe", "自动安全抬升 Z　" + format(doc.auto_safe_z, " mm"));
    setText("eye-step", doc.progress || "");
    const scan = doc.hand_eye_scan;
    $("eye-scan").dataset.ready = String(!!scan);
    setText("eye-scan", scan ?
      "已扫描 · H_cam " + format(scan.H_cam_mm," mm") + " · " + format(scan.ppm," px/mm") +
      "\n转向 " + (scan.s_r === 1 ? "+1" : "−1") + " · 旋转残差 " + format(scan.rot_rms_mm," mm") +
      (scan.cam_on_x == null ? "" : (scan.cam_on_x ? " · 相机随 X" : " · 相机不随 X")) :
      doc.errors?.hand_eye_scan || "尚未扫描");
    const model = doc.hand_eye;
    setText("eye-model", model?.ppm ? "L0 " + format(model.L0_mm," mm") + " · " +
      format(model.ppm," px/mm") + " · RMS " + format(model.rms_mm," mm") : "等待标定");
    setText("eye-rings", model?.ppm ? ["1","2","3"].map(k =>
      k + " 号环　" + describe(doc.solutions?.["1"]?.[k], false)).join("\n") : "");
    const p = doc.preview || {};
    setText("wc-motion-status", doc.below_wait || "");
    if (!trimEdited) {
      trimX.value = doc.below_grab?.offset_x_mm ?? 0;
      trimR.value = doc.below_grab?.offset_r_deg ?? 0;
    }
    const is3D = p.mode === "3d_hand_eye";
    $("wc-projection").dataset.ready = String(is3D);
    const source = p.circle_source === "live" ? "实时外圆" : p.circle_source === "station" ? "标定外圆" : "等待外圆";
    setText("wc-projection", is3D ?
      "3D 手眼自动解算 · 顶面比例 " + format(p.ppm_top, " px/mm") + " · D_top " + fmt(p.d_top_mm, 1) + " mm" +
      "\n理论夹爪 UV (" + p.jaw_uv.map(v => fmt(v, 1)).join(", ") + ") · " + source :
      p.mode === "legacy_uv" ? (doc.below_grab?.uv_saved ? "旧版 UV 解算 · " + source : "请先完成 02 手眼标定") :
      "3D 解算不可用");
    setText("wc-preview", (p.ok ? describe({x:p.x_mm,r:p.r_deg},false) + " · " : "") + (p.status || "等待物料"));
    paintRing();
  }
  async function poll(force = false) {
    if (!force && (pending || state.tab !== "vision" || document.hidden)) return;
    pending = true;
    const rev = ++revision;
    try {
      const doc = await api("/api/workcell/readiness?color=" + color.value, {timeout:2200});
      if (rev === revision && doc.checks) paint(doc);
    } catch (e) {
      if (rev !== revision) return;
      data = null;
      checks.forEach(b => delete b.dataset.ready);
      $("wc-ready").classList.remove("ok");
      setText("wc-count", "就绪 — / 5");
      setText("wc-ready", "核验失败 · " + e.message);
      setText("eye-rings", "");
      paintRing();
      $("wc-projection").dataset.ready = "false";
      setText("wc-projection", "无法核对转盘标定");
      setText("wc-preview", "实时画面不可用");
    } finally {
      if (rev === revision) pending = false;
    }
  }
  async function execute(button) {
    if (busy) return;
    const action = button.dataset.act, kind = button.closest("[data-work]").dataset.work;
    const ring = Number($("wc-ring").value), stacked = $("wc-layer").value === "2";
    const isRing = kind === "ring_slot";
    const fine = action === "calibrate_three_ring_drop";
    const selectedSlot = fine ? $("eye-slot") : isRing ? $("wc-slot") : slot;
    const n = Number(selectedSlot.value);
    const bind = action === "bind_ring";
    const height = button.closest(".wc-z");
    const motion = !["teach_z","save_z","teach_uv","bind_ring","save_config","save_accuracy","outer_view"].includes(action);
    const body = {action, color:Number(kind === "hand_eye" ? $("eye-color").value : color.value),
                  ring_id:bind ? Number($("eye-ring").value) : ring, stacked, tray_idx:n, key:button.dataset.key};
    const below = kind === "below_grab" && (action === "dry_run" || action === "pick_to_tray");
    if (below) body.require_motion_first = motionFirst.checked;
    const target = isRing ? ring + " 号环" + (stacked ? "二层" : "一层") + "，车载槽 " + n :
      fine ? "请确认空爪，三环清空且全部直达。槽 " + n + " 仅放一颗料，颜色选为 " +
        $("eye-color").selectedOptions[0].text + "。请核对有效质心高度 " +
        format(data?.speed_accuracy?.material_centroid_mm, " mm") +
        "。将自动抓放并回收 6 次。中止后请先检查物料位置。" :
      action === "scan_rings" ? "确认空爪、三环无遮挡。夹爪将张开，机械臂会升降、转动和伸缩。" :
      action === "single_drop" ? "确认夹好一颗物料，地面可放料。放下后会回观测位拍照，物料留在地面。" :
      bind ? "确认空爪中心已对准 " + body.ring_id + " 号环。将读取当前 X/R 并保存模型。" :
      color.selectedOptions[0].text + "，车载槽 " + n +
      (below ? (body.require_motion_first ? "，等待转盘转停" : "，静态试抓模式") : "");
    try {
      if (!data) throw new Error("请先核对工位状态");
      if (action === "save_accuracy") {
        body.values = readTuning();
        if (body.values.arm_fast_profile && !await confirmDialog("启用高速轴参数",
            "确认下位机为 F429-R5.12，且已核对各轴速度、加速度与机械净空。", "确认启用")) return;
      } else if (unsaved().length && motion) throw new Error("请先保存 02 的落点微调与参数");
      if (fine) {
        if (!data.hand_eye?.ppm || !data.speed_accuracy?.ring_one_way)
          throw new Error("请先完成手眼解算，并启用 R 单向趋近");
        trayClean(n);
      }
      if (action === "save_z") {
        const input = height.querySelector("input");
        if (!input.checkValidity() || !Number.isFinite(input.valueAsNumber)) {
          input.focus();
          throw new Error("请按 Z 轴限位输入有效高度，最多两位小数");
        }
        body.key = height.dataset.height;
        body.z = input.valueAsNumber;
      }
      if (action === "save_config") {
        if (!trimX.checkValidity() || !trimR.checkValidity()) throw new Error("请输入 X ±15 mm、R ±5° 内的微调值");
        body.values = {offset_x_mm:trimX.valueAsNumber, offset_r_deg:trimR.valueAsNumber};
      } else if (kind === "below_grab" && trimEdited) {
        throw new Error("微调值尚未保存，请先确认并保存");
      }
      if ((bind || fine || action === "single_drop") && !data.hand_eye_scan)
        throw new Error(data.errors?.hand_eye_scan || "请先空爪扫描三环");
      if ((fine || action === "single_drop") && !Number.isFinite(data.work_z?.ground_layer1_z))
        throw new Error("请先记录地面一层 Z");
      if (isRing && motion && data.hand_eye?.ppm) {
        const hit = data.solutions?.[stacked ? "2" : "1"]?.[ring];
        if (!hit || hit.error) throw new Error(hit?.error || "缺少环位预解");
        if ($("wc-ring-hint").textContent) throw new Error($("wc-ring-hint").textContent);
      }
      if (motion && kind !== "hand_eye") trayClean(n);
      if (bind && !await confirmDialog(button.textContent, target, "确认保存")) return;
      if (motion && !await confirmDialog(button.textContent, target +
          "<br>确认底盘停稳，机械臂和托盘范围内无人，目标位与槽位正确。", "确认执行")) return;
      if (!data || busy || n !== Number(selectedSlot.value) ||
          (fine && Number($("eye-color").value) !== body.color) ||
          (action === "save_accuracy" && JSON.stringify(readTuning()) !== JSON.stringify(body.values)) ||
          (below && (motionFirst.checked !== body.require_motion_first || Number(color.value) !== body.color)))
        throw new Error("状态已变化，请重新确认");
      busy = true;
      stopped = false;
      activeKind = kind;
      controls.forEach(el => el.disabled = true);
      result(body.require_motion_first ? "等待转盘转动进入新鲜停稳窗口" : button.textContent + "中…");
      if (motion) watchStop(true);
      const endpoint = action === "save_z" ? "work_z" : kind;
      // Honour long saved waits without shortening the existing motion budget.
      const wait = below ? Number(data.below_grab?.wait_timeout_s) : 0;
      const timeout = fine ? 600000 : Number.isFinite(wait) && wait > 0 && wait <= 600 ?
        Math.max(240000, Math.ceil(wait * 1000) + 60000) : 240000;
      const reply = await api("/api/workcell/" + endpoint, {method:"POST", body, timeout});
      if (action === "save_config") trimEdited = false;
      if (action === "save_accuracy") {
        for (const el of tune) delete el.dataset.dirty;
        setText("tune-state", "");
      }
      if (!stopped && data && reply.hand_eye && reply.rings)
        paint({...data, hand_eye:reply.hand_eye, solutions:{...data.solutions, "1":reply.rings}});
      if (!stopped) result(button.textContent + "已完成" + (below && reply.frames ?
        " · 等待 " + fmt(reply.wait_s, 2) + " s · 停稳 " + fmt(reply.dwell_s, 2) + " s / " + reply.frames + " 帧" : ""));
      if (height) {
        height.dataset.dirty = "no";
        height.querySelector("input").value = reply.z.toFixed(2);
        await loadWorkcellPoses();
      }
    } catch (e) {
      if (e.name === "AbortError" && motion) await stop();
      if (!busy || !stopped) result(e.message, true);
    } finally {
      if (busy) {
        busy = false;
        if (motion) watchStop(false);
        controls.forEach(el => el.disabled = false);
        await poll(true);
      }
    }
  }
  async function stop() {
    stopped = true;
    result("正在停止…", true);
    try {
      await api("/api/workcell/" + activeKind, {method:"POST", body:{action:"stop"}, timeout:15000});
      result("已发出停止请求，请核对轴状态", true);
    } catch (e) { result("停止未确认，请使用急停 · " + e.message, true); }
  }

  $("wc-ring").addEventListener("change", paintRing);
  $("wc-layer").addEventListener("change", paintRing);
  panel.addEventListener("click", e => {
    const b = e.target.closest("button");
    if (!b) return;
    if (busy) return;

    if (b.dataset.act) execute(b);
  });
  halt.addEventListener("click", stop);
  color.addEventListener("change", () => { setText("wc-preview", "重新解算…"); poll(true); });
  poll(true);
  setInterval(poll, 400);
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
        <input class="axis-rotz-input" type="number" step="0.01" min="0" max="220" placeholder="允许旋转的最低 Z (mm)，默认 75">
        <button class="btn ghost sm" data-act="set-rotz" type="button">写入旋转高度</button>
      </div><div id="gate-feedback" class="sub mt8" role="status">等待 F429 回读旋转高度
      </div>` : ""}
      <details class="axis-cal">
        <summary class="summary-toggle">量程与限位校准</summary>
        <div class="sub mt8">${ax.id === 0 ? "Z 向上寻顶，退开 1.5 mm 后为校准上限。底部为 0。修改行程会同步更新当前坐标，禁止自动测程。" : (ax.id === 2 ? "R旋转轴行程 -180° ~ +360°（支持负角度与整圈旋转，阻尼越小越丝滑）" : "软上限与每圈行程设置（阻尼越小启停越柔和）")}</div>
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
        if (!await confirmDialog("轴回零", axis.id === 0 ? "确认上下行程空旷且可急停。新版向上寻顶后下退 1.5 mm，旧版向下回零。继续？" : `确认对 <b>${axis.name}（${axis.label}）</b> 执行回零？`, "回零")) return;
        await armCommand(1, axis.id);
        toast(`${axis.name} 轴回零已发送`);
      } else if (act === "zero") {
        if (!await confirmDialog("设软零点", axis.id === 0 ? "手动设零会把当前位置记为底部 0 mm。请确认已在底部，且上方有完整行程。" : `把 <b>${axis.name} 轴</b> 当前位置设为 0？`, "设零")) return;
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
        card.querySelector(".axis-rotz-input").value = r.rotate_min_z_mm;
        renderGateFeedback(r.rotate_min_z_mm, null);
        try {
          updateDockPanels(await api("/api/workcell/poses"));
          dockMessage("最低旋转高度已更新为 " + r.rotate_min_z_mm + " mm，未保存的位姿输入已保留。");
        } catch (refreshError) {
          dockMessage("高度已写入，位姿区间刷新失败。请重新读取。 " + refreshError.message, true);
        }
        toast("R 轴最低旋转高度已保存并下发 " + r.rotate_min_z_mm + " mm");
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
    if (!await confirmDialog("全轴自动回零", "确认上下行程空旷且可急停。先恢复 Z 上限，X/Z 同步回零，最后处理 R。新版向上寻顶后下退 1.5 mm，旧版向下回零。", "开始回零")) return;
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

  bindTray();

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
  setText("hm-preview",
    `推算Z(mm)：转盘 ${(floor + tblH + grip).toFixed(1)} · 环首层 ${(floor + grip).toFixed(1)} · 码垛 ${(floor + grip + matH + clr).toFixed(1)} · 托盘使用独立示教 Z`);
}

const DOCK_NAMES = {
  travel: "跑图位", qr_view: "扫码位", turntable_view: "转盘观测位", place_view: "放置观测位",
};
const DOCK_AXES = {z: "Z / mm", x: "X / mm", r: "R / °", stack_z: "码垛观测 Z / mm"};

function dockMessage(message, error = false) {
  $("dock-message").textContent = message;
  $("dock-message").dataset.error = error ? "yes" : "no";
}

function bindDockPanels() {
  const grid = $("dock-grid");
  for (const [name, label] of Object.entries(DOCK_NAMES)) {
    const panel = document.createElement("div");
    panel.className = "dock-panel";
    panel.id = "dock-" + name;
    panel.dataset.name = name;
    const makeButton = (task, text, style, stack = false) =>
      '<button class="btn sm ' + style + '" type="button" data-task="' + task +
      '" data-stack="' + stack + '">' + text + '</button>';
    const row = (k) => {
      const id = panel.id + "-" + k;
      const nudge = (d, symbol) => '<button class="btn ghost sm" type="button" data-delta="' + d +
        '" aria-label="' + label + ' ' + DOCK_AXES[k] + ' ' + symbol + '0.5">' + symbol + '0.5</button>';
      return '<div class="dock-row"><label for="' + id + '">' + DOCK_AXES[k] + '</label>' +
        nudge(-0.5, "−") + '<input type="number" step="0.01" inputmode="decimal" id="' + id +
        '" data-coordinate="' + k + '" placeholder="' + (k === "stack_z" ? "沿用 Z" : "") + '">' +
        nudge(0.5, "+") + '</div>';
    };
    const stack = name === "place_view";
    panel.innerHTML = '<header><strong>' + label + '</strong><span class="dock-state"></span></header>' +
      ["z","x","r"].map(row).join("") +
      (stack ? row("stack_z") + '<div class="dock-actions">' +
        makeButton("teach", "示教码垛 Z/X/R", "soft-blue", true) +
        makeButton("go", "前往码垛观测", "soft-blue", true) + '</div>' : '') +
      '<footer class="dock-actions">' + makeButton("save", "保存", "ghost") +
      makeButton("teach", "示教当前位", "soft-blue") + makeButton("go", "一键前往", "primary") + '</footer>';
    grid.append(panel);
  }
  grid.addEventListener("input", (event) => {
    const panel = event.target.closest(".dock-panel");
    panel.dataset.dirty = "yes";
    panel.querySelector(".dock-state").textContent = "待保存";
  });
  grid.addEventListener("click", async (event) => {
    const button = event.target.closest("button");
    if (!button || state.dockBusy || !state.dockLimits) return;
    const panel = button.closest(".dock-panel");
    const name = panel.dataset.name;
    const label = DOCK_NAMES[name];
    if (button.dataset.delta) {
      const input = button.parentElement.querySelector("input");
      const base = input.value || (input.dataset.coordinate === "stack_z" ? $(panel.id + "-z").value : "");
      if (!base || input.validity.badInput) return dockMessage("请先输入有效坐标", true);
      input.value = (Number(base) + Number(button.dataset.delta)).toFixed(2);
      input.dispatchEvent(new Event("input", {bubbles:true}));
      return;
    }
    const action = button.dataset.task;
    const use_stack_z = button.dataset.stack === "true";
    const body = {action, pose:name, use_stack_z};
    if (action === "save") {
      body.values = {};
      for (const input of panel.querySelectorAll("input")) {
        const k = input.dataset.coordinate;
        if (k === "stack_z" && input.value === "" && !input.validity.badInput) {
          body.values[k] = null;
          continue;
        }
        if (!input.checkValidity() || !Number.isFinite(input.valueAsNumber)) {
          input.focus();
          dockMessage(label + " · 请按校准限位填写 " + DOCK_AXES[k], true);
          return;
        }
        body.values[k] = input.valueAsNumber;
      }
    } else if (panel.dataset.dirty === "yes") {
      dockMessage("本位姿有未保存的修改，请先保存或重新读取。", true);
      return;
    } else if ((action === "go" || use_stack_z) && panel.dataset.saved !== "yes") {
      dockMessage("请先保存或示教" + label + "的 Z、X、R。", true);
      return;
    }
    state.dockBusy = true;
    const controls = grid.querySelectorAll("button,input");
    controls.forEach(el => el.disabled = true);
    $("dock-refresh").disabled = true;
    dockMessage(label + " · " + button.textContent + "中…");
    try {
      const result = await api("/api/control/workcell_pose", {method:"POST", body, timeout:60000});
      updateDockPanels(result, name);
      dockMessage(label + " · " + (action === "go" ? "已到位" : "已保存"));
    } catch (error) {
      dockMessage(error.message, true);
    } finally {
      controls.forEach(el => el.disabled = false);
      $("dock-refresh").disabled = false;
      state.dockBusy = false;
    }
  });
  $("dock-refresh").addEventListener("click", async () => {
    try {
      updateDockPanels(await api("/api/workcell/poses"), "all");
      dockMessage("已从上位机重新读取四个位姿。");
    } catch (error) { dockMessage(error.message, true); }
  });
}

function updateDockPanels(res, selected) {
  if (res.limits?.z) {
    const z = res.limits.z;
    setText("tray-gate", `安全 Z ≥ 工作 Z 和门槛 ${fmt(z.safe ?? res.rotate_min_z_mm)} mm，上限 ${fmt(z.max_limit)} mm。`);
  }
  if (!res.limits) return;
  state.dockLimits = res.limits;
  setText("dock-warnings", Object.values(res.warnings || {}).join("。"));
  const range = (k) => {
    const v = res.limits[k];
    return k.toUpperCase() + "  " + v.min_limit + " ～ " + v.max_limit + (k === "r" ? "°" : " mm");
  };
  setText("dock-limits", ["z","x","r"].map(range).join("　·　") + "　·　旋转前 Z ≥ " + res.limits.z.safe + " mm");
  const zInput = document.querySelector(".axis-rotz-input");
  if (zInput) {
    zInput.max = Math.min(220, res.limits.z.max_limit);
    zInput.placeholder = "当前最低旋转高度 " + (res.rotate_min_z_mm ?? res.limits.z.safe) + " mm";
  }
  for (const name of Object.keys(DOCK_NAMES)) {
    const panel = $("dock-" + name);
    const refresh = selected === "all" || name === selected || panel.dataset.dirty !== "yes";
    for (const input of panel.querySelectorAll("input")) {
      const k = input.dataset.coordinate;
      const lim = res.limits[k === "stack_z" ? "z" : k];
      input.min = name !== "qr_view" && (k === "z" || k === "stack_z") ? lim.safe : lim.min_limit;
      input.max = lim.max_limit;
      if (refresh) input.value = res.poses[name][k] ?? "";
    }
    if (!refresh) continue;
    const saved = res.saved.includes(name);
    panel.dataset.dirty = "no";
    panel.dataset.saved = saved ? "yes" : "no";
    panel.querySelector(".dock-state").textContent = saved ? "已保存" : "待示教";
  }
}

async function loadWorkcellPoses(notify = false) {
  try {
    const res = await api("/api/workcell/poses");
    updateDockPanels(res);
    const hm = res.poses?.height_model || {};
    $("hm-floor").value = hm.floor_z_mm ?? 0;
    $("hm-grip").value = hm.grip_offset_mm ?? 22;
    $("hm-mat-h").value = hm.material_height_mm ?? 76;
    $("hm-stack-clr").value = hm.stack_clearance_mm ?? 2;
    $("hm-table-h").value = hm.default_table_height_mm ?? 90;
    $("hm-tray-h").value = hm.tray_deck_height_mm ?? 43;
    $("hm-safe-z").value = hm.safe_z_mm ?? res.limits.z.max_limit;
    $("hm-focal-k").value = hm.focal_radius_k ?? 90900;
    $("hm-use-param").checked = hm.use_parametric !== false;
    $("hm-auto-radius").checked = hm.auto_height_from_radius !== false;
    $("hm-tof").checked = !!hm.tof_enabled;
    paintTray(res.tray_turntable || res.poses?.tray_turntable);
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
    safe_z_mm: num($("hm-safe-z").value) ?? state.dockLimits.z.max_limit,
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

function renderGateFeedback(saved, actual) {
  const label = $("gate-feedback");
  if (!label) return;
  const pending = actual == null || Math.round(100 * saved) !== Math.round(100 * actual);
  const display = actual == null ? "等待回读" : actual + " mm" + (pending ? "（待同步）" : "（已同步）");
  label.textContent = "保存值 " + saved + " mm　·　F429 " + display;
  label.dataset.pending = pending ? "yes" : "no";
}
function renderArm(s) {
  const ah = s.debug?.arm_auto_home || {};
  const ahState = ah.state || "idle";
  setPill($("autohome-state-pill"), AUTO_HOME_STATES[ahState] || ahState,
    ahState === "done" ? "ok" : (ahState === "failed" ? "bad" : (ah.active ? "accent" : "")));
  setText("autohome-reason", ah.reason ? `状态说明: ${ah.reason}` : "恢复 Z 上限 → X/Z 同步回零 → 核对高度 → R 回零。");
  if ($("autohome-enabled") && ah.enabled !== undefined && document.activeElement !== $("autohome-enabled")) {
    $("autohome-enabled").checked = !!ah.enabled;
  }

  const arm = s.debug?.arm || {};
  const armSaved = s.debug?.arm_cal_saved || {};
  state.lastArm = arm;
  const limitKey = JSON.stringify([armSaved, ...["0","1","2"].map(k => arm[k]?.max_limit)]);
  if (state.dockLimitKey !== limitKey && !state.dockBusy) {
    state.dockLimitKey = limitKey;
    api("/api/workcell/poses").then(res => updateDockPanels(res))
      .catch(err => { state.dockLimitKey = null; dockMessage(err.message, true); });
  }
  for (const ax of AXES) {
    const card = document.querySelector(`.axis-card[data-axis="${ax.id}"]`);
    if (!card) continue;
    const item = arm[String(ax.id)] || {};
    const spdInput = card.querySelector(".axis-speed-input");
  renderGateFeedback(armSaved["2"]?.rotate_min_z_mm ?? 75, s.debug?.rotate_min_z_feedback);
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
      ? (fault === "MOTOR" && item.fault_detail_name
         ? item.fault_detail_name + " · mf=" + item.motor_flags : FAULTS[fault] || fault)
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
  if (!state.gripSpeedFilled && $("grip-speed") && gsaved.speed != null && document.activeElement !== $("grip-speed")) {
    $("grip-speed").value = gsaved.speed;
    state.gripSpeedFilled = true;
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

  paintTray(s.tray_turntable ?? s.debug?.tray_turntable, tcal);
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
    const rev = trayRevision;
    const s = await api("/api/state", { timeout: 2500 });
    if (rev !== trayRevision && trayDoc) s.tray_turntable = trayDoc;
    state.data = s;
    opsPanel?.receive(s.ops_calibration);
    window.dispatchEvent(new CustomEvent("r1-map-state", {detail:s}));
    renderTopAndLogs(s);
    renderVision(s);
    renderArm(s);
  } catch {
    const chip = $("chip-link");
    if (chip) chip.className = "link-chip";
    setText("chip-link-txt", "UI 断连");
    opsPanel?.receive(null);
  }
}

async function pollStreamStats() {
  try {
    const st = await api("/api/stream/status", { timeout: 2500 });
    setText("hud-stream-fps", st.fps ? `流 ${fmt(st.fps, 1)} fps` : (st.active ? "推流中" : "未启动"));
  } catch {
    setText("hud-stream-fps", "流状态未知");
  }
}

const loadKeys = ["x", "r", "work_z", "safe_z"];
let trayDoc, trayBusy = false, trayRevision = 0;
const trayDirty = id => !!$(id)?.hasAttribute("data-dirty");

function paintTray(doc, cal) {
  if (!doc || trayBusy) return;
  trayDoc = doc;
  if (doc.error) {
    setText("tray-result", doc.error);
    return;
  }
  const lp = doc.load_pose || {}, selected = Number(doc.selected_tray_slot ?? 0);
  const fill = (id, value) => {
    if (!trayDirty(id) && document.activeElement !== $(id)) $(id).value = value ?? "";
  };
  let n = 0;
  for (let slot = 0; slot < 3; slot++) {
    const tick = doc.slot_positions?.[slot], ready = Boolean(doc.captured_mask & (1 << slot));
    if (ready) n++;
    const button = document.querySelector(`[data-tray=select_slot][data-slot="${slot}"]`);
    button.setAttribute("aria-pressed", String(slot === selected));
    setText("tray-val-" + slot, tick ?? "—");
    setText("tray-flag-" + slot, ready ? "已标定" : "未标定");
    $("tray-flag-" + slot).classList.toggle("ready", ready);
    fill("tray-tick-" + slot, tick);
  }
  setPill($("tray-cal-pill"), `已标 ${n}/3`, n === 3 ? "ok" : "warn");
  setText("tray-target", `料盘 ${selected + 1} (槽${selected})`);
  $("sg-slot").value = String(selected);
  fill("tray-speed", doc.speed);
  fill("tray-step-deg", doc.step_deg ?? 60);
  fill("tray-direction", doc.direction ?? 1);
  loadKeys.forEach(k => fill("tray-" + k, lp[k]));
  const ready = lp.saved && !doc.load_error;
  setPill($("tray-saved"), doc.load_error ? "需重新标定" : (ready ? "已标定" : "未标定"), ready ? "ok" : "warn");
  if (cal) {
    const hint = !cal.active ? "未进入" : cal.wrapped_negative ? "编码器跨零，请置中重标" :
      cal.err_status ? `异常码 ${cal.err_status}` : !cal.telemetry_fresh ? "等待新遥测" :
      !cal.online ? "离线" : `${cal.torque_enabled ? "锁力" : "释力"} · ${cal.pos ?? "—"} ${cal.moving ? "运动中" : ""}`;
    setText("tray-live-pos", hint);
  }
}

function trayInput(id) {
  const el = $(id), v = el.valueAsNumber;
  if (!Number.isFinite(v) || !el.validity.valid) throw new Error("请填写有效数值并检查范围或小数位数");
  return v;
}

function trayClean(slot) {
  if (!trayDoc || trayDoc.error || trayBusy) throw new Error("请先等托盘配置加载完成");
  if (trayDirty("tray-speed") || trayDirty("tray-tick-" + slot) || loadKeys.some(k => trayDirty("tray-" + k)))
    throw new Error("有未保存的刻度、速度或装料位，请先保存再动作");
}

async function trayAction(action, slot) {
  if (trayBusy) return;
  const q = {action};
  const dirty = [];
  const panel = $("servo-tray");
  try {
    const target = trayDoc?.selected_tray_slot ?? 0;
    if (["move","go_safe","go_work","test_place","test_pick"].includes(action)) {
      trayClean(target);
      q.slot = target;
    }
    if (slot != null) q.slot = Number(slot);
    if (action === "manual") {
      trayClean(target);
      q.action = "move"; q.pos = trayInput("tray-tick");
    }
    if (action === "set_speed") {
      q.speed = trayInput("tray-speed"); dirty.push("tray-speed");
    }
    if (action === "set_slot") {
      q.pos = trayInput("tray-tick-" + slot); dirty.push("tray-tick-" + slot);
    }
    if (["save_load_pose","teach_load_pose","teach_load_safe_z"].includes(action)) {
      if (action === "save_load_pose")
        for (const k of loadKeys) q[k] = trayInput("tray-" + k);
      dirty.push(...(action === "teach_load_safe_z" ? ["tray-safe_z"] : loadKeys.map(k => "tray-" + k)));
    }
    if (action === "capture_slot") dirty.push("tray-tick-" + slot);
    if (action === "capture_base") {
      q.step_deg = trayInput("tray-step-deg"); q.direction = Number($("tray-direction").value);
      dirty.push("tray-step-deg", "tray-direction", ...[0,1,2].map(n => "tray-tick-" + n));
    }
    const prompts = {clear:"清空三槽标定标志，保留装料位", set_midpoint:"置中将使三槽标定失效", capture_base:"按槽0基准重新推算，会覆盖三槽刻度"};
    if (prompts[action] && !await confirmDialog("确认托盘标定", prompts[action], "确认")) return;
    if (trayBusy) return;
    trayBusy = true;
    trayRevision++;
    panel.querySelectorAll("button, input, select").forEach(el => el.disabled = true);
    $("sg-slot").disabled = true;
    setText("tray-result", "正在处理…");
    const cal = ["enter","exit","clear","capture_slot","capture_base","set_midpoint"].includes(action);
    const res = await api(cal ? "/api/control/tray_cal" : "/api/control/tray",
                          {method:"POST", body:q, timeout:90000});
    dirty.forEach(id => $(id).removeAttribute("data-dirty"));
    trayBusy = false;
    trayRevision++;
    paintTray(res.tray_turntable, res.tray_cal);
    const msg = ({select_slot:"已切换目标，托盘未转动", enter:"已释力，请手转托盘，对准后记录", exit:"已锁力并恢复夹爪 ID=1",
      go_work:"已到工作位，转槽前请先升 Z", test_pick:"已取料并抬回安全位", test_place:"已放料并抬回安全位",
      move:"已转至刻度 " + res.pos, manual:"已转至刻度 " + res.pos, go_safe:"已到安全位"})[action] || "托盘标定已保存";
    $("tray-result").dataset.error = "false";
    setText("tray-result", msg);
    if (action !== "select_slot") toast(msg);
  } catch(e) {
    $("tray-result").dataset.error = "true";
    setText("tray-result", e.message);
    toast(e.message, false);
    $("sg-slot").value = String(trayDoc?.selected_tray_slot ?? 0);
  } finally {
    trayBusy = false;
    panel.querySelectorAll("button, input, select").forEach(el => el.disabled = false);
    $("sg-slot").disabled = false;
  }
}

function bindTray() {
  const panel = $("servo-tray");
  panel.addEventListener("input", e => e.target.setAttribute("data-dirty", ""));
  panel.addEventListener("click", e => {
    const button = e.target.closest("button");
    if (!button || trayBusy) return;
    if (button.dataset.delta) {
      const el = button.parentElement.querySelector("input");
      if (!Number.isFinite(el.valueAsNumber)) return;
      el.value = (el.valueAsNumber + Number(button.dataset.delta) * .1).toFixed(2);
      el.setAttribute("data-dirty", "");
    } else if (button.dataset.tray) trayAction(button.dataset.tray, button.dataset.slot);
  });
  $("sg-slot").addEventListener("change", e => trayAction("select_slot", e.target.value));
}

document.addEventListener("DOMContentLoaded", () => {
  buildAxes();
  bindGlobal();
  opsPanel = bindOpsPanel();
  bindVision();
  bindDockPanels();
  bindGripperAndWorkcell();
  setStreamSource("main-ov", true);
  loadWorkcellPoses(false);
  refreshOnce();
  pollStreamStats();
  setInterval(refreshOnce, 250);
  setInterval(pollStreamStats, 2000);
});

function bindStationLab() {
  const field = $("st-stage");
  if (!field) return;
  const titles = {
    rings: ["放置观测位 · 一层三环", "去放置观测位并自动对准底盘（一层）"],
    stacking: ["放置观测位 · 二层码垛", "去放置观测位并自动对准底盘（二层码垛）"],
    turntable: ["转盘观测位", "去转盘观测位并自动对准底盘"]
  };
  const states = {
    idle:"空闲", waiting:"等待执行器", running:"执行中", stopping:"正在中止",
    done:"已完成", error:"已拦截"
  };
  const layer = () => field.value.startsWith("RAW_") ? "turntable" :
    field.value === "STORAGE_2" ? "stacking" : "rings";
  const post = (path, body = {}) => api("/api/stations/" + path, {method:"POST", body, timeout:1100});
  const val = (num, unit=" mm") => Number.isFinite(num) ? num.toFixed(2) + unit : "—";
  const delta = v => val(v[0]) + " / " + val(v[1]) + " / " + val(v[2], "°");
  const cameraAPI = "/api/workcell/camera_ops_extrinsic";
  let camera = {}, ops = null;
  function showCamera(busy, p) {
    const ground = layer()==="rings", available=!!camera.calibrated;
    $("st-camera").hidden=layer()==="turntable";
    $("st-extrinsic").disabled=busy || !ground || !p.view;
    const measure=["ROUGH_1","STORAGE_1"].includes(field.value);
    $("st-mount").hidden=!measure;
    opsPanel?.station(busy,available && !!p.view,field.value);
    $("st-camera-mode").disabled=busy || (!available && !(camera.error && camera.mode!=="legacy"));
    setText("st-camera-mode",camera.enabled || (camera.error && camera.mode!=="legacy") ?
      "切回旧版精对准" : "启用看图直抓");
    setPill($("st-camera-badge"), camera.enabled ? "看图直抓" : camera.error && camera.mode!=="legacy" ?
      "需要重标" : "旧版精对准",camera.enabled?"ok":"warn");
    setText("st-camera-guide",ground ?
      "空爪，地面三环完整入画即可。前进 40 mm，原地转至 ±8°，全程不横移。成功后启用看图直抓。" :
      "请在一层地面三环标定外参。二层用手眼光心和实测跨度换算，无需另设工位基准。");
    const stats=[];
    if(available){
      stats.push("OPS 像素  ("+val(camera.u_ops,"")+", "+val(camera.v_ops,"")+")　"+
        val(camera.ppm," px/mm")+"　偏角 "+val(camera.theta_cam_deg,"°")+"　1 号环在"+(camera.ring1_side==="right"?"右":"左"));
      stats.push("回投影 RMS "+val(camera.rms_mm)+"　最大 "+val(camera.max_mm)+"　角残差 "+val(camera.angle_residual_deg,"°"));
      for(const [label,v] of [["R 轴相对 OPS",camera.arm_offset_body_mm],["光心相对 OPS",camera.camera_offset_body_mm]]){
        if(Array.isArray(v))stats.push(label+"　X "+val(v[0])+"　Y "+val(v[1]));
      }
    }
    setText("st-camera-data",stats.join("\n"));
    setText("st-camera-warning", camera.error || (camera.enabled && camera.stack_error) || "");
    const saved=!!ops?.true_pose;
    $("st-absolute").hidden=!saved;
    if(saved){
      const pose=p=>p?delta([p.x_mm,p.y_mm,p.yaw_deg]):"—";
      setText("st-absolute-title",ops.stage+" · "+(ops.accepted?"已刷新 OPS":"刷新被拒绝　"+ops.reason));
      setText("st-true",pose(ops.true_pose));
      setText("st-before",pose(ops.ops_before));
      setText("st-correction",delta([ops.dx_mm,ops.dy_mm,ops.dyaw_deg]));
    }
  }
  let profiles = {}, owned = "", active = false, last = {}, polling = false, error = "";
  let nextRead = 0, starting = false, generation = 0;
  const show = () => {
    const p = profiles[layer()] || {};
    const view = p.view || {};
    const busy = starting || active || Boolean(owned);
    showCamera(busy,p);
    field.disabled = busy;
    $("st-anchor").disabled = busy || !p.view;
    $("st-reference").disabled = busy || !p.view;
    $("st-micro").disabled = busy || !p.reference;
    $("st-align").disabled = busy || !p.ready;
    $("st-cancel").disabled = !busy;
    setText("st-profile", titles[layer()][0]);
    setText("st-align", p.direct ? "拍摄三环并预演绝对定位" : titles[layer()][1]);
    setText("st-axes", "Z " + val(view.z) + "　X " + val(view.x) + "　R " + val(view.r, "°"));
    setText("st-note", p.direct && p.ready ? "已绑定地面观测位。进站按图定位，超行程时沿车身直行补偿。" :
      p.ready ? "基准像素 (" + (p.pixels || []).map(v=>val(v,"")).join(", ") + ")" :
      p.error || "先在机械臂页保存对应的观测位。");
    setPill($("st-bound"), p.ready ? "已标定" : p.reference ? "待微动" : "待设基准",
            p.ready ? "ok" : "warn");
    const rotation = layer() !== "turntable" ? "，再转 +4°" : "";
    setText("st-recipe", p.direct ? "上方 1、2 两项供旧版精对准使用。看图直抓无需登记标称车位或标定横移。" :
      "手动摆正后设基准，取 5 帧中值。自动标定沿车身 X、Y 各走 +30 mm" +
      rotation + "，每次都回原位。已标定时，先登记标称车位，再推偏测试。");
    const shown = !last.stage || field.value === last.stage;
    const kind = shown ? last.kind : "idle";
    setPill($("st-state"), states[kind] || "等待连接", kind==="error" ? "bad" :
      busy ? "accent" : kind==="done" ? "ok" : "");
    const rows = [];
    let residual = {};
    for (const e of (shown ? last.events || [] : [])) {
      if (e.type==="view") rows.push("切换至" + titles[e.layer][0]);
      if (e.type==="camera_origin" && e.source==="local_only") rows.push("无地图初值，使用临时局部坐标，未写入比赛定位。");
      if (e.type==="camera_fix") rows.push(e.point+" 已采集 "+e.frames+" 帧　OPS "+delta([e.ops.x_mm,e.ops.y_mm,e.ops.yaw_deg]));
      if (e.type==="camera_saved") rows.push("外参已保存并启用　回投影 RMS "+val(e.rms_mm));
      if (e.type==="registration") rows.push("地图真值　"+delta([e.true_pose.x_mm,e.true_pose.y_mm,e.true_pose.yaw_deg]));
      if (e.type==="capture") rows.push("静止采样 " + e.frames + " 帧" + (e.partial ? " · 局部环" : ""));
      if (e.type==="residual") {
        residual = e;
        rows.push((e.step ? "第 " + e.step + " 步" : "初始") + "残差　" + delta([e.ex,e.ey,e.eyaw]));
      }
      if (e.type==="move") rows.push(e.action + "　实走 " + delta(e.actual) +
        "　刹停净空 " + val(e.min_clearance_mm));
      if (e.type==="aligned") rows.push("最终残差　" + val(e.xy_mm) + " / " + val(e.yaw_deg,"°") +
        "　" + e.steps + " 步　" + val(e.seconds," s"));
      if (e.type==="ops_preview") rows.push("Update_OPS 预演　" +
        delta([e.dx_mm,e.dy_mm,e.dyaw_deg]) + (e.accepted ? "　未写比赛坐标" : "　" + e.reason));
      if (e.type==="reference") rows.push(e.message);
      if (e.type==="calibration") rows.push("映射已保存　" +
        e.matrix.map(row=>"[" + row.map(v=>v.toFixed(4)).join(", ") + "]").join(" "));
      if (e.type==="anchor") rows.push("已登记本次调试的标称车位");
      if (e.type==="mount_yaw") rows.push("静态偏角 "+val(e.measured_deg,"°")+"　最大残差 "+val(e.max_mm));
    }
    setText("st-ex",val(residual.ex));
    setText("st-ey",val(residual.ey));
    setText("st-yaw",val(residual.eyaw,"°"));
    const log = $("st-log");
    const key = rows.join("\n");
    if (log.dataset.key !== key) {
      log.dataset.key = key;
      log.replaceChildren(...rows.map(line=>{
        const row=document.createElement("div");
        row.textContent=line;
        return row;
      }));
      log.scrollTop=log.scrollHeight;
    }
    const failed = error || (shown && last.error);
    $("st-result").classList.toggle("bad",Boolean(failed));
    setText("st-result",failed || (busy ? "请保持页面前台运行，人员远离底盘和机械臂。" :
      "单站测试仅预演固定站修正，转盘不修改 OPS。"));
  };
  const accept = data => {
    if (owned && data.owned_measurement && !data.active && data.action==="mount_yaw" && data.kind==="done" && !data.error) {
      const result=(data.events||[]).find(e=>e.type==="mount_yaw" && e.stage===data.stage);
      if(result) opsPanel?.measured(result);
    }
    if (data.profiles) profiles = data.profiles;
    if (data.camera_ops) camera=data.camera_ops;
    if ("last_ops" in data) ops=data.last_ops;
    last = data;
    active = data.active;
    if (!active) owned = "";
    if (active && data.stage) field.value = data.stage;
    show();
  };
  async function refresh() {
    if (document.hidden || starting || (polling && polling.token===owned) || (!owned && performance.now()<nextRead)) return;
    const request = {token:owned, generation};
    polling=request;
    const token=owned;
    try {
      const data = token ? await post("pulse",{job:token}) :
        await api("/api/stations/status",{timeout:1100});
      if (starting || request.generation !== generation || token !== owned) return;
      accept(data);
    } catch (exc) {
      if (token && request.generation === generation && token === owned) {
        ++generation;
        owned="";
        error="心跳中断，已请求中止。请确认停稳。";
        post("cancel").catch(()=>{});
        show();
      }
    } finally {
      if (polling===request) polling=false;
      nextRead = token ? 0 : performance.now()+(active ? 400 : 1650);
    }
  }
  function relinquish() {
    ++generation;
    owned="";
    nextRead=0;
  }
  async function run(action) {
    const ticket = ++generation;
    const cancelled = () => ticket!==generation || document.hidden;
    const label = $("st-"+action).textContent;
    const at = field.value;
    const where = field.options[field.selectedIndex].text;
    const what = {
      extrinsic:"确认所选站正确、地面三环完整入画且夹爪空载。机械臂到放置观测位并张开，底盘前进 40 mm 后返回，再原地转至 +8° 和 −8° 并回原位。首次无定位请确认相对进站点前后 ±30 mm、向环靠近不超过 10 mm 或远离不超过 30 mm，外壳偏航在 ±6° 内。成功后将替换外参并启用直抓。",
      mount_yaw:"请将车身外框严格贴线摆正，确认夹爪空载、三只地面环完整可见。机械臂将到放置观测位并张开，底盘保持静止。采集 5 帧后显示偏角，应用前不改标定值。",
      reference:"请把车摆在理想取放位置。将移动机械臂、重设基准，并使该层旧映射失效。",
      micro:"底盘会逐轴微动并回原位。请先确认车仍在基准点。",
      align:profiles[layer()]?.direct ? "机械臂到观测位，预演绝对定位。仅在视野或可达性不足时粗调，不写比赛坐标。" :
        "机械臂将切换至观测位，底盘会自动微动。请确认已登记车位，当前站点正确。",
      anchor:"请确认车辆已在所选工位的标称点摆正。只登记本次调试坐标。"
    }[action];
    if (!await confirmDialog(label, where+"<br>"+what+"<br>确认人员远离，周围无障碍并可随时急停。","确认执行")) return;
    if (cancelled() || at!==field.value || active || owned || starting) return;
    opsPanel?.measured(null);
    error="";
    active=true;
    starting=true;
    show();
    try {
      const res=action==="extrinsic" ?
        await api(cameraAPI,{method:"POST",body:{action:"calibrate",stage:at,confirmed:true},timeout:1100}) :
        await post("run",{action,stage:at,confirmed:true});
      if (cancelled()) {
        post("cancel",{job:res.job}).catch(()=>{});
        return;
      }
      owned=res.job;
      // Immediately confirm the lease. The mission node cannot start on
      // a queued or abandoned HTTP request alone.
      const response=await post("pulse",{job:owned});
      if (!cancelled() && owned===res.job) accept(response);
    } catch (exc) {
      if (cancelled()) return;
      if (owned) post("cancel",{job:owned}).catch(()=>{});
      owned="";
      active=false;
      error=exc.message;
      show();
    } finally { starting=false; nextRead=0; show(); }
  }
  for (const action of ["anchor","reference","micro","align","extrinsic","mount_yaw"]) {
    $("st-"+action).addEventListener("click",()=>run(action));
  }
  $("ops-measure").addEventListener("click",()=>{
    if(active || starting || owned || !camera.calibrated) return;
    field.value=$("ops-stage").value;
    document.querySelector('[data-tab="vision"]').click();
    error=""; show();
    $("st-mount").scrollIntoView({block:"center"});
    if(!$("st-mount_yaw").disabled) run("mount_yaw");
  });
  $("st-camera-mode").addEventListener("click",async()=>{
    const ticket=++generation;
    const mode=camera.enabled || (camera.error && camera.mode!=="legacy") ? "legacy" : "direct";
    if(!await confirmDialog($("st-camera-mode").textContent,mode==="legacy" ?
        "将使用旧工位基准和底盘映射。已标定的相机外参继续保留。" :
        "下次到站将按三环实测位置刷新 OPS 并直接抓放。","确认切换"))return;
    if(ticket!==generation || document.hidden || active || owned || starting)return;
    starting=true;error="";show();
    try {
      const data=await api(cameraAPI,{method:"POST",body:{action:"mode",mode,confirmed:true}});
      camera=data.camera_ops;
      accept(await api("/api/stations/status"));
    }catch(exc){error=exc.message;}
    finally{starting=false;nextRead=0;show();}
  });
  document.addEventListener("hand-saved", ({detail}) => {
    if (starting || owned || active || !detail.data?.profiles) return;
    ++generation;
    if (layer() !== detail.layer) {
      field.value = {rings:"ROUGH_1", stacking:"STORAGE_2", turntable:"RAW_PICK_1"}[detail.layer];
    }
    error = "";
    accept(detail.data);
  });
  field.addEventListener("change",()=>{error="";show();});
  $("st-cancel").addEventListener("click",async()=>{
    relinquish();
    try { accept({...last,...await post("cancel"),kind:"stopping"}); }
    catch { error="中止未确认，请立即检查现场。";show(); }
  });
  $("st-estop").addEventListener("click",async()=>{
    relinquish();
    try { await api("/api/control/estop",{method:"POST",body:{}});toast("已触发急停",false); }
    catch { error="急停未确认，请立即使用现场急停。";show(); }
  });
  function leave() {
    const job = owned;
    relinquish();
    if (job || starting) {
      navigator.sendBeacon("/api/stations/cancel",new Blob([JSON.stringify({job})],{type:"application/json"}));
    }
  }
  for (const id of ["btn-stop","btn-estop"]) {
    $(id).addEventListener("click",relinquish,true);
  }
  window.addEventListener("pagehide",leave);
  document.addEventListener("visibilitychange",()=>{ if (document.hidden) leave(); else refresh(); });
  show();
  refresh();
  setInterval(refresh,210);
}

let opsPanel;
function bindOpsPanel() {
  const scale=$("ops-scale"), yaw=$("ops-yaw"), apply=$("st-mount-apply");
  const path="/api/control/ops_calibration";
  let current=null, original=null, dirty=false, writing=false, candidate=null;
  let stationBusy=false, cameraReady=false, stage="";
  const signed=a=>(a>0?"+":"")+Number(a.toFixed(4))+"°";
  const message=(s,bad=false)=>{
    setText("ops-action-result",s);
    $("ops-action-result").classList.toggle("bad",bad);
  };
  const values=c=>({ops_pos_scale:c.ops_pos_scale,ops_mount_yaw_deg:c.ops_mount_yaw_deg});
  function paint() {
    const c=current;
    const known=Number.isFinite(c?.ops_pos_scale)&&Number.isFinite(c?.ops_mount_yaw_deg);
    const idle=known && c.idle && !writing && !stationBusy;
    const stamp=c?.synced_at?new Date(c.synced_at*1000).toLocaleString("zh-CN",{hour12:false}):"—";
    setPill($("ops-sync"),c?.synced?"已同步 F429 · 服务已受理":"待同步 F429",c?.synced?"ok":"warn");
    setText("ops-saved", known ? "已保存  "+c.ops_pos_scale.toFixed(4)+"  /  "+signed(c.ops_mount_yaw_deg) : "未取得标定值");
    setText("ops-wire",known?"协议倍率 "+fmt(c.wire_scale,3)+" · 最近受理 "+stamp+"。状态依据服务回执，硬件无倍率读回。":"");
    $("ops-scale-help").hidden=!known || c.wire_scale===1;
    setText("ops-reason",writing?"正在处理…":(c?.pending_reason||c?.idle_reason||(!c?"等待连接":"")));
    $("ops-save").disabled=!idle;
    $("ops-zero").disabled=!c?.idle || writing || stationBusy;
    $("ops-reinit").disabled=!c?.can_reinit || writing || stationBusy;
    $("ops-read").disabled=writing;
    $("ops-measure").disabled=!idle || !cameraReady;
    $("st-mount_yaw").disabled=!idle || !cameraReady || !["ROUGH_1","STORAGE_1"].includes(stage);
    $("ops-measure").title=cameraReady?"打开三环定位并确认贴线工位":"请先标定相机-OPS 外参";
    for (const el of document.querySelectorAll("#ops-panel .ops-step :is(input,button)")) el.disabled=writing||!known;
    apply.hidden=!candidate || candidate.stage!==stage;
    apply.disabled=!idle || dirty;
    if (candidate && !apply.hidden) {
      setText("st-mount-result","测得 "+signed(candidate.measured_deg)+" · 5 帧 · 最大残差 "+
              fmt(candidate.max_mm,2)+" mm · 角残差 "+fmt(candidate.angle_deg,3)+"°"+
              (dirty?"。地图页有未保存改动，请先保存或重读。":""));
    } else if (!candidate || candidate.stage!==stage) setText("st-mount-result","");
  }
  function receive(c) {
    if (!writing) {
      current=c;
      if (!dirty && Number.isFinite(c?.ops_pos_scale) && Number.isFinite(c?.ops_mount_yaw_deg)) {
        original=values(c);
        if(document.activeElement!==scale) scale.value=c.ops_pos_scale.toFixed(4);
        if(document.activeElement!==yaw) yaw.value=String(c.ops_mount_yaw_deg);
      }
    }
    paint();
  }
  function measured(result) {
    candidate=result && result.frames===5 && Number.isFinite(result.measured_deg) &&
              Math.abs(result.measured_deg)<=8 && Number.isFinite(result.max_mm) &&
              result.max_mm>=0 && result.max_mm<=2.50000001 && Number.isFinite(result.angle_deg) &&
              result.angle_deg>=0 && result.angle_deg<=.35000001 ? result : null;
    paint();
  }
  function station(busy,available,at) {
    if(!available || at!==stage) candidate=null;
    stationBusy=busy; cameraReady=available; stage=at; paint();
  }
  for (const input of [scale,yaw]) input.oninput=()=>{dirty=true;paint();};
  for (const step of document.querySelectorAll("#ops-panel [data-step]")) {
    step.onclick=()=>{
      const input=step.parentNode.querySelector("input");
      if(!Number.isFinite(input.valueAsNumber))return;
      input.value=String(Number((Math.min(+input.max,Math.max(+input.min,input.valueAsNumber+Number(step.dataset.step)))).toFixed(4)));
      input.dispatchEvent(new Event("input"));
    };
  }
  async function commit(measuredYaw) {
    if (writing || !current?.idle || !original) return;
    const a=measuredYaw ?? yaw.valueAsNumber;
    const k=measuredYaw==null ? scale.valueAsNumber : original.ops_pos_scale;
    if(!(k>=.85 && k<=1.15 && a>=-8 && a<=8)) {
      message("请填写 0.85 至 1.15 的距离倍率和 ±8° 内的偏角。",true);
      return;
    }
    writing=true;paint();
    try {
      const result=await api(path,{method:"POST",body:{ops_pos_scale:k,ops_mount_yaw_deg:a,expected:original}});
      dirty=false;
      current=result.ops_calibration;
      candidate=null;
      toast(result.message,!!current.synced);
      message(result.message+"。下次发车将使用新标定。");
      if (measuredYaw!=null) {
        document.querySelector('[data-tab="map"]').click();
        $("ops-panel").scrollIntoView({block:"center"});
      }
      window.dispatchEvent(new CustomEvent("r1-ops-saved",{detail:current}));
    } catch(e) {message(e.message,true);toast(e.message,false);}
    finally {writing=false; receive(current);}
  }
  $("ops-save").onclick=()=>commit();
  apply.onclick=()=>{if(candidate && candidate.stage===stage && !dirty)commit(candidate.measured_deg);};
  $("ops-read").onclick=async()=>{
    if(writing)return;
    try {
      const info=await api(path);
      dirty=false;receive(info.ops_calibration);message("已重读保存值。");
    } catch(e) {message(e.message,true);}
  };
  async function shortcut(reset) {
    const text=reset?"确认底盘已经停稳，并已排除触发保护的原因。将重新初始化四轮驱动，随后请检查电机就绪状态。":
      "确认底盘静止。将依次发送 OPS STOP 和 START，重设里程计原点。距离倍率保留，旧车位登记失效。";
    if(writing||!await confirmDialog(reset?"底盘重初始化（清保护）":"仅清零 OPS",text,"确认执行"))return;
    if(writing || !(reset?current?.can_reinit:current?.idle))return;
    writing=true; paint();message("");
    try {
      const r=await api("/api/control/"+(reset?"motor":"ops_zero"),
        {method:"POST",body:reset?{action:"reinit"}:{},timeout:8000});
      message(reset ? "重初始化指令已受理，请检查电机就绪状态。" :
        "已收到新定位 · X "+r.ops.pose_x_mm+" mm · Y "+r.ops.pose_y_mm+" mm · OPS "+fmt(Number(r.ops.yaw_mdeg)/1000,2)+"°");
    }catch(e){message(e.message,true);}
    finally {writing=false;paint();refreshOnce();}
  }
  $("ops-zero").onclick=()=>shortcut(false);
  $("ops-reinit").onclick=()=>shortcut(true);
  paint();
  return {receive,measured,station};
}
