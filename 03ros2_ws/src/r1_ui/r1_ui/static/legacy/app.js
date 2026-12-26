const COLORS = {1:"红色",2:"黄色",3:"蓝色",4:"绿色",5:"黑色",6:"浅蓝色"};
const ROUTE_NAMES = ["待规划","接收路线","路线已保存","跟踪路线","已到达","已停止","路线故障"];
const PHASE_NAMES = {
  idle:"空闲", planned:"路线已规划", connecting:"连接下位机", align:"起点对齐",
  upload:"上传路线", starting:"启动中", running:"比赛运行中", stopping:"停止中",
  stopped:"已停止", estopping:"急停中", estopped:"已急停", done:"任务完成",
  error:"故障", disconnected:"链路断开"
};
let latest = null;
let latestPlan = null;
let planRevision = -1;
let field = null;
let pendingZone = null;
let planError = "";
let fetchingPlan = false;
let manifest = null;
let selectedFeature = "detection";
let lastAction = null;
let jogVector = null;
let jogTimer = null;

const $ = id => document.getElementById(id);
const text = (id, value) => { const el=$(id); if (el) el.textContent = value ?? "--"; };
const esc = value => String(value ?? "").replace(/[&<>"']/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
const jsonText = value => { try { return JSON.stringify(value ?? null, null, 2); } catch (_) { return String(value); } };
const fmt = (value, digits=1) => value == null || Number.isNaN(Number(value)) ? "--" : Number(value).toFixed(digits);

async function api(path, {method="GET", body=null, timeout=12000}={}) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), timeout);
  try {
    const options = {method, cache:"no-store", signal:controller.signal};
    if (body !== null) {
      options.headers = {"Content-Type":"application/json"};
      options.body = JSON.stringify(body);
    }
    const response = await fetch(path, options);
    const raw = await response.text();
    let data;
    try { data = raw ? JSON.parse(raw) : {}; } catch (_) { data = {raw}; }
    if (!response.ok || data.ok === false) throw new Error(data.error || `HTTP ${response.status}`);
    return data;
  } finally {
    clearTimeout(timer);
  }
}

function parseTask(task) {
  const groups = String(task || "").split("+");
  if (groups.length !== 4) return null;
  const values = groups.map(group => [...group].map(Number));
  if (values.some(group => group.length !== 3 || group.some(Number.isNaN))) return null;
  return [
    values[0].map((c,i)=>({color:COLORS[c]||`颜色${c}`,ring:values[1][i]})),
    values[2].map((c,i)=>({color:COLORS[c]||`颜色${c}`,ring:values[3][i]})),
  ];
}

function renderBatch(id, rows) {
  const el = $(id);
  el.innerHTML = "";
  if (!rows) { el.innerHTML = '<p class="muted">等待任务码</p>'; return; }
  rows.forEach((item, index) => {
    const row = document.createElement("div");
    row.className = "batch-row";
    row.innerHTML = `<span class="idx">${index+1}</span><span>${esc(item.color)}</span><span>放到 ${esc(item.ring)} 号圆环</span>`;
    el.appendChild(row);
  });
}

function render(state) {
  latest = state;
  const status = state.status || {};
  const board = state.board || {};
  const qr = state.qr || {};
  const debug = state.debug || {};
  const chassis = debug.chassis || {};
  const diag = debug.diag || {};
  const phase = state.phase || "idle";
  const plan = state.plan || {};

  text("phase", PHASE_NAMES[phase] || phase);
  text("phase-detail", PHASE_NAMES[phase] || phase);
  text("serial", `串口 ${state.serial_port || "--"} · ${state.serial_open ? "已打开" : "未打开"}`);
  text("clock", new Date().toLocaleTimeString("zh-CN", {hour12:false}));
  text("ov-link", chassis.status_age_s && chassis.status_age_s !== "never" &&
    Number(chassis.status_age_s) <= .5 && state.serial_open ? "有应答" : "无有效应答");
  text("ov-ops", status.ops_ready ? "有效" : "未就绪");
  text("ov-motor", status.motor_ready ? "就绪" : "未就绪");
  text("route-detail", pendingZone ? "正在规划" : plan.available ?
    `${fmt(plan.distance_mm/1000, 2)} m · ${plan.point_count} 点` : "尚未规划");
  text("route-state", pendingZone ? `正在规划启停区 ${pendingZone}` :
    (plan.available ? `启停区 ${plan.zone} · 可预览` : "未选择"));
  text("route-progress", phase === "running" || phase === "done" ?
    `${status.index}/${status.count}` : "尚未执行");
  const error = planError || (pendingZone ? "" : state.error) || "";
  $("route-error").hidden = !error;
  text("route-error", error);
  text("execution-hint", state.execution_ready ?
    "设备就绪。需要执行时，在车载比赛屏确认启动。" :
    (state.execution_blocker || "等待下位机状态；不影响路线规划。"));
  $("execution-hint").classList.toggle("ready", Boolean(state.execution_ready));
  for (const zone of [1, 2]) {
    const button = $(`plan${zone}`);
    button.disabled = pendingZone !== null || phase === "running";
    button.setAttribute("aria-pressed", String(zone === (pendingZone ?? plan.zone)));
  }

  text("pose-xya", `X ${status.x ?? "--"}  Y ${status.y ?? "--"}  A ${fmt(status.yaw)}°`);
  text("pose-flags", `OPS=${status.ops_ready?"有效":"无效"}  MOTOR=${status.motor_ready?"就绪":"未就绪"}`);
  const flags = Number(status.flags || 0);
  text("link-health", flags & 1 ? "心跳正常" : "等待心跳");
  text("link-stats", `valid ${chassis.valid_frames ?? "--"} / bad ${chassis.bad_frames ?? "--"} / uart ${chassis.uart_errors ?? "--"}`);
  text("chassis-route", ROUTE_NAMES[status.state] || phase);
  text("chassis-progress", `${status.index ?? "--"}/${status.count ?? "--"} · #${status.identifier ?? "--"}`);
  text("safe-state", status.estop ? "急停" : (status.stopped ? "安全停止" : "正常"));
  const sourceName = value => ({0:"UART4",1:"USART1",255:"无"}[value] || `#${value}`);
  text("diag-state", `UART4#${diag.uart4_rx_seq ?? "--"} · USART1#${diag.usart1_rx_seq ?? "--"} · 运动源 ${sourceName(diag.motion_source)} · heap ${diag.free_heap ?? "--"}`);
  text("chassis-json", jsonText(debug));
  text("ops-log", (debug.ops_lines || []).slice(-18).join("\n") || "暂无 OPS 文本");

  text("ov-qr-code", qr.task || "--");
  text("ov-qr-meta", qr.confirmed || qr.latched ? "已确认" : "尚未识别");
  text("qr-code", qr.task || "--");
  text("qr-meta", qr.confirmed || qr.latched ? `识别年龄 ${qr.age_s ?? "--"} s` : "等待二维码识别");
  text("qr-json", jsonText(qr));
  const task = parseTask(qr.task);
  renderBatch("batch1", task && task[0]);
  renderBatch("batch2", task && task[1]);

  const connection = board.connection || {};
  const detection = board.detection || {};
  text("board-connection", connection.online ? "在线" : "离线");
  text("board-camera", connection.camera_ok ? "有画面" : "无画面");
  text("board-fps", `${fmt(connection.fps)} fps · ${fmt(connection.process_ms)} ms`);
  text("board-detection", `${detection.kept ?? "--"}/${detection.expected ?? 6}`);
  text("board-backend", "CV 颜色圆盘");
  text("device-link", state.serial_open ? "在线" : "未连接");
  text("device-port", `${state.serial_port || "--"} · owner ${state.control_owner || "--"}`);
  text("device-board", jsonText(board));
  text("vision-state", jsonText(board));
  text("all-state", jsonText(state));
  if (selectedFeature === "detection" && Array.isArray(board.params) &&
      $("params")?.dataset.loaded !== "1") {
    renderParameters("detection", board.params);
  }
  const events = (state.events || []).map(([ts,msg]) => `[${new Date(ts*1000).toLocaleTimeString("zh-CN",{hour12:false})}] ${msg}`);
  text("events", events.join("\n") || "暂无事件");

  const arm = debug.arm || {};
  text("arm-z", jsonText(arm["0"] || "等待 Z 轴状态"));
  text("arm-x", jsonText(arm["1"] || "等待 X 轴状态"));
  text("arm-r", jsonText(arm["2"] || "等待 R 轴状态"));
  text("arm-track-state", jsonText(debug.arm_track || "未启动跟随"));
  text("gripper-state", jsonText(debug.gripper || "等待夹爪状态"));

  if (pendingZone === null) {
    if (!plan.available) {
      latestPlan = null;
      planRevision = -1;
    } else if (Number(plan.revision) !== planRevision && !fetchingPlan) {
      refreshPlan();
    }
  }
  drawMap(status);
}

async function refreshPlan() {
  fetchingPlan = true;
  try {
    const {plan} = await api("/api/plan");
    if (pendingZone !== null || !plan?.available ||
        Number(plan.revision) !== Number(latest?.plan?.revision)) return;
    latestPlan = plan;
    loadField();
    planRevision = Number(plan.revision);
    drawMap(latest?.status);
  } catch (err) {
    planError = `无法读取预览：${err.message}`;
  } finally {
    fetchingPlan = false;
  }
}

async function loadField() {
  try {
    field = await api("/api/field");
    drawMap(latest?.status);
  } catch (_) {
    if (field === null) setTimeout(loadField, 1800);
  }
}

function drawMap(status={}) {
  drawCompetitionField($("map"), field, latestPlan, status,
    pendingZone ?? latestPlan?.zone ?? latest?.plan?.zone);
}

async function postControl(kind, body={}) {
  const result = await api(`/api/control/${kind}`, {method:"POST", body});
  if (kind !== "velocity") text("action-result", jsonText(result));
  return result;
}

function currentVector(kind) {
  const speed = Number($("jog-speed").value || 100);
  const yaw = Number($("jog-speed").value || 100) * 1200;
  if (kind === "forward") return {vx:speed, vy:0, yaw:0};
  if (kind === "back") return {vx:-speed, vy:0, yaw:0};
  if (kind === "left") return {vx:0, vy:speed, yaw:0};
  if (kind === "right") return {vx:0, vy:-speed, yaw:0};
  if (kind === "yaw-left") return {vx:0, vy:0, yaw};
  if (kind === "yaw-right") return {vx:0, vy:0, yaw:-yaw};
  return {vx:0,vy:0,yaw:0};
}

function stopJog() {
  if (jogTimer) clearInterval(jogTimer);
  jogTimer = null;
  const wasMoving = jogVector !== null;
  jogVector = null;
  if (wasMoving) postControl("velocity", {vx:0,vy:0,yaw:0,enabled:false}).catch(()=>{});
}

function beginJog(kind) {
  stopJog();
  const vector = currentVector(kind);
  jogVector = kind;
  const send = () => postControl("velocity", {...vector, enabled:true}).catch(err => text("action-result", err.message));
  send();
  jogTimer = setInterval(send, 120);
}

function armBody(opValue) {
  const op = Number(opValue);
  const axis = Number($("arm-axis").value);
  const mm = Number($("arm-target").value || 0);
  const moving = op === 2 || op === 6;
  return {
    op, axis,
    target_cmm: moving ? Math.round(mm * 100) : 0,
    speed: Number($("arm-speed").value || 100),
    accel: Number($("arm-accel").value || 20),
  };
}

async function loadManifest(force=false) {
  try {
    const payload = await api("/api/board/manifest");
    manifest = payload.data || payload;
    const features = manifest.features || [];
    const select = $("feature-select");
    select.innerHTML = "";
    for (const feature of features) {
      if (!["connection","params","calibration","detection","rings","turntable","stacked","pickup","workflow"].includes(feature.name)) continue;
      const option = document.createElement("option");
      option.value = feature.name;
      option.textContent = feature.label || feature.name;
      select.appendChild(option);
    }
    if ([...select.options].some(opt => opt.value === selectedFeature)) select.value = selectedFeature;
    else if (select.options.length) selectedFeature = select.value;
    await loadFeature(selectedFeature);
    text("action-result", `已同步 ${features.length} 个板端功能模块`);
  } catch (err) {
    text("action-result", `板端清单读取失败：${err.message}`);
  }
}

async function loadFeature(name) {
  selectedFeature = name || $("feature-select").value || "detection";
  const holder = $("feature-actions");
  holder.innerHTML = "";
  const feature = (manifest?.features || []).find(item => item.name === selectedFeature) || {};
  for (const action of feature.actions || []) {
    if (action.name === "preview") continue;
    const button = document.createElement("button");
    button.type = "button";
    button.textContent = action.label || action.name;
    button.title = action.hint || "";
    button.onclick = () => {
      lastAction = {feature:selectedFeature, name:action.name};
      const query = parseActionQuery();
      executeAction(selectedFeature, action.name, query);
    };
    holder.appendChild(button);
  }
  const preview = $("feature-preview");
  preview.hidden = false;
  preview.src = `/api/board/preview/${encodeURIComponent(selectedFeature)}?t=${Date.now()}`;
  preview.onerror = () => { preview.hidden = true; };
  await loadParams(selectedFeature);
}

function parseActionQuery() {
  const raw = $("action-query").value.trim();
  if (!raw) return {};
  try {
    const value = JSON.parse(raw);
    return value && typeof value === "object" ? value : {};
  } catch (err) {
    text("action-result", `参数 JSON 格式错误：${err.message}`);
    throw err;
  }
}

async function executeAction(feature, action, query={}) {
  const path = `/api/board/action/${encodeURIComponent(feature)}/${encodeURIComponent(action)}`;
  try {
    text("action-result", `${feature}/${action} 执行中...`);
    const result = await api(path, {method:"POST", body:query, timeout:18000});
    text("action-result", jsonText(result));
    const preview = $("feature-preview");
    if (!preview.hidden) preview.src = `/api/board/preview/${encodeURIComponent(feature)}?t=${Date.now()}`;
  } catch (err) {
    text("action-result", `执行失败：${err.message}`);
  }
}

function renderParameters(feature, params) {
  const holder = $("params");
  holder.dataset.feature = feature;
  holder.dataset.loaded = "1";
  holder.innerHTML = "";
  if (!Array.isArray(params)) {
    params = Object.entries(params || {}).map(([key,value]) => ({key, label:key, value, kind:typeof value}));
  }
  if (!params.length) { holder.innerHTML = '<p class="muted">该模块没有可编辑参数。</p>'; return; }
  params.forEach(param => {
    const row = document.createElement("div");
    row.className = "param";
    const info = document.createElement("div");
    info.innerHTML = `<strong>${esc(param.label || param.key)}</strong><small>${esc(param.key)} · ${esc(param.kind || "value")}</small>`;
    const input = document.createElement("input");
    input.value = param.value ?? "";
    if (param.kind === "number" || param.kind === "float" || param.kind === "int") input.type = "number";
    const button = document.createElement("button");
    button.textContent = "应用";
    button.onclick = () => executeAction(feature, "set", {key:param.key, value:input.value});
    row.append(info,input,button);
    holder.appendChild(row);
  });
}

async function loadParams(feature) {
  const holder = $("params");
  holder.dataset.feature = feature;
  holder.dataset.loaded = "0";
  holder.innerHTML = '<p class="muted params-pending">读取参数中...</p>';
  try {
    let params = [];
    if (feature === "detection" || feature === "params") {
      if (!Array.isArray(latest?.board?.params)) {
        holder.innerHTML = '<p class="muted params-pending">等待板端状态...</p>';
        return;
      }
      params = latest.board.params;
    } else {
      const payload = await api(`/api/board/action/${encodeURIComponent(feature)}/params`, {timeout:15000});
      params = payload.data?.params ?? payload.data ?? payload.params ?? [];
    }
    renderParameters(feature, params);
  } catch (err) {
    holder.innerHTML = `<p class="muted">参数读取失败：${esc(err.message)}</p>`;
  }
}

function bindPageNavigation() {
  document.querySelectorAll("nav button").forEach(btn => {
    btn.onclick = () => {
      document.querySelectorAll("nav button").forEach(b=>b.classList.remove("active"));
      document.querySelectorAll(".page").forEach(p=>p.classList.remove("active"));
      btn.classList.add("active");
      $(`page-${btn.dataset.page}`).classList.add("active");
      if (btn.dataset.page === "vision") {
        $("stream").src = `/api/vision/stream?camera=${encodeURIComponent($("camera-select").value)}&t=${Date.now()}`;
        if (!manifest) loadManifest();
        else loadFeature(selectedFeature);
      }
      if (btn.dataset.page === "overview") drawMap((latest && latest.status) || {});
    };
  });
}

function bindControls() {
  $("connect").onclick = () => api("/api/control/connect",{method:"POST",body:{}}).then(r=>text("phase",r.opened?"串口已打开":"串口未打开")).catch(e=>text("phase",e.message));
  $("disconnect").onclick = () => api("/api/control/disconnect",{method:"POST",body:{}}).then(()=>text("phase","已断开")).catch(e=>text("phase",e.message));
  for (const zone of [1, 2]) $(`plan${zone}`).onclick = () => requestPlan(zone);
  $("stop").onclick = () => api("/api/control/stop",{method:"POST",body:{}}).then(()=>text("safe-state","停止命令已提交")).catch(e=>text("safe-state",e.message));
  $("estop").onclick = () => api("/api/control/estop",{method:"POST",body:{}}).then(()=>text("safe-state","急停命令已提交")).catch(e=>text("safe-state",e.message));

  document.querySelectorAll("[data-move]").forEach(btn => {
    const kind = btn.dataset.move;
    if (kind === "zero") btn.onclick = stopJog;
    else {
      btn.onpointerdown = e => { e.preventDefault(); beginJog(kind); };
      btn.onpointerup = stopJog;
      btn.onpointercancel = stopJog;
      btn.onpointerleave = stopJog;
    }
  });
  document.querySelectorAll("[data-yaw]").forEach(btn => {
    const kind = Number(btn.dataset.yaw) > 0 ? "yaw-left" : "yaw-right";
    btn.onpointerdown = e => { e.preventDefault(); beginJog(kind); };
    btn.onpointerup = stopJog;
    btn.onpointercancel = stopJog;
    btn.onpointerleave = stopJog;
  });
  $("jog-speed").oninput = () => text("jog-speed-out", `${$("jog-speed").value} mm/s`);
  $("service-reset").onclick = () => postControl("service_reset").catch(e=>text("action-result",e.message));

  $("motor-run").onclick = () => {
    const wheel = Number($("wheel").value), rpm = Number($("motor-rpm").value);
    const body = wheel < 0 ? {action:"all",rpm} : {action:"wheel",wheel,rpm};
    postControl("motor",body).catch(e=>text("action-result",e.message));
  };
  $("motor-zero").onclick = () => postControl("motor",{action:"all",rpm:0}).catch(e=>text("action-result",e.message));
  $("motor-clear").onclick = () => postControl("motor",{action:"clear"}).catch(e=>text("action-result",e.message));
  $("motor-reinit").onclick = () => postControl("motor",{action:"reinit"}).catch(e=>text("action-result",e.message));
  $("scale-apply").onclick = () => postControl("motor",{action:"position_scale",scale:Number($("position-scale").value)}).catch(e=>text("action-result",e.message));
  $("ops-send").onclick = () => postControl("ops",{command:$("ops-command").value}).then(()=>text("ops-log","OPS 命令已提交")).catch(e=>text("ops-log",e.message));

  $("arm-send").onclick = () => postControl("arm",armBody($("arm-op").value)).catch(e=>text("gripper-state",e.message));
  $("arm-clear").onclick = () => postControl("arm",{op:4,axis:Number($("arm-axis").value)}).catch(e=>text("gripper-state",e.message));
  $("arm-zero").onclick = () => postControl("arm",{op:5,axis:Number($("arm-axis").value)}).catch(e=>text("gripper-state",e.message));
  $("arm-stop").onclick = () => {
    postControl("arm_track",{action:"stop"}).catch(()=>{});
    postControl("arm",{op:3,axis:Number($("arm-axis").value)}).catch(e=>text("gripper-state",e.message));
  };
  $("track-start").onclick = () => postControl("arm_track",{action:"start",color:Number($("track-color").value)}).then(r=>text("arm-track-state",jsonText(r.arm_track))).catch(e=>text("arm-track-state",e.message));
  $("track-stop").onclick = () => postControl("arm_track",{action:"stop"}).then(r=>text("arm-track-state",jsonText(r.arm_track))).catch(e=>text("arm-track-state",e.message));
  $("grip-pos").oninput = () => text("grip-pos-out", $("grip-pos").value);
  $("grip-send").onclick = () => postControl("gripper",{position:Number($("grip-pos").value),speed:Number($("grip-speed").value)}).catch(e=>text("gripper-state",e.message));
  $("grip-zero").onclick = () => postControl("arm",{op:14,axis:0}).catch(e=>text("gripper-state",e.message));
  $("grip-clear").onclick = () => postControl("arm",{op:4,axis:0}).catch(e=>text("gripper-state",e.message));

  $("stream-reload").onclick = () => { $("stream").src = `/api/vision/stream?camera=${encodeURIComponent($("camera-select").value)}&t=${Date.now()}`; };
  $("camera-select").onchange = $("stream-reload").onclick;
  $("manifest-reload").onclick = () => loadManifest(true);
  $("feature-select").onchange = () => loadFeature($("feature-select").value);
  $("params-reload").onclick = () => loadParams(selectedFeature);
  $("action-json").onclick = () => {
    const action = lastAction || {feature:selectedFeature,name:"probe"};
    executeAction(action.feature, action.name, parseActionQuery());
  };
  document.querySelectorAll("[data-action]").forEach(btn => {
    btn.onclick = () => {
      const [feature,action] = btn.dataset.action.split("/");
      const query = JSON.parse(btn.dataset.query || "{}");
      executeAction(feature,action,query);
    };
  });

  $("qr-generate").onclick = async () => {
    const code = $("qr-input").value.trim();
    try {
      const info = await api(`/api/tools/qr/info?code=${encodeURIComponent(code)}`);
      if (!info.ok) throw new Error((info.errors||[]).join("；"));
      $("qr-image").src = `/api/tools/qr.png?code=${encodeURIComponent(code)}&t=${Date.now()}`;
      $("qr-download").href = `/api/tools/qr.png?code=${encodeURIComponent(code)}&px=1600`;
      $("qr-pdf").href = `/api/tools/qr.pdf?code=${encodeURIComponent(code)}`;
      $("qr-maker-info").textContent = [info.description, ...(info.notes||[]), jsonText(info.info)].filter(Boolean).join("\n\n");
    } catch (err) {
      $("qr-maker-info").textContent = `生成失败：${err.message}`;
    }
  };
  $("board-refresh").onclick = () => loadManifest(true);
  window.addEventListener("resize", () => drawMap((latest && latest.status) || {}));
  window.addEventListener("blur", stopJog);
  document.addEventListener("visibilitychange", () => { if (document.hidden) stopJog(); });
}

async function poll() {
  try {
    const state = await api("/api/state", {timeout:4000});
    render(state);
  } catch (err) {
    text("phase", "网页后端离线");
    text("phase-detail", err.message);
  } finally {
    setTimeout(poll, 500);
  }
}

async function requestPlan(zone) {
  if (pendingZone !== null) return;
  pendingZone = zone;
  planError = "";
  latestPlan = null;
  planRevision = -1;
  render(latest || {});
  try {
    const {plan} = await api("/api/screen/plan",{method:"POST",body:{zone},timeout:45000});
    latestPlan = plan;
    loadField();
    planRevision = Number(plan.revision);
    latest = {...latest, plan, zone, error:""};
  } catch (err) {
    planError = err.message;
  } finally {
    pendingZone = null;
    render(latest || {});
  }
}

bindPageNavigation();
bindControls();
loadField();
loadManifest();
poll();
