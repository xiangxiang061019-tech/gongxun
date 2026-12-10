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
  text("owner", `控制源 ${state.control_owner || "--"}`);
  text("serial", `串口 ${state.serial_port || "--"} · ${state.serial_open ? "已打开" : "未打开"}`);
  text("clock", new Date().toLocaleTimeString("zh-CN", {hour12:false}));
  text("ov-link", state.serial_open ? "在线" : "未连接");
  text("ov-port", state.serial_port || "--");
  text("ov-ops", status.ops_ready ? "有效" : "未就绪");
  text("ov-pose", `X ${status.x ?? "--"}  Y ${status.y ?? "--"}  A ${fmt(status.yaw)}°`);
  text("ov-motor", status.motor_ready ? "就绪" : "未就绪");
  text("ov-rpm", "RPM " + (state.rpm || []).map(v=>v==null?"--":fmt(v)).join(" / "));
  text("route-detail", plan.available ? `启停区${plan.zone} · ${(plan.distance_mm/1000).toFixed(2)} m · ${plan.point_count} 点` : "尚未规划");
  text("route-state", ROUTE_NAMES[status.state] || phase);
  text("route-progress", status.count != null ? `${status.index}/${status.count} · #${status.identifier}` : "--");
  text("route-error", status.error ? `错误码 ${status.error}` : (state.error || "无"));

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
  const backend = detection.backend || {};
  text("board-connection", connection.online ? "在线" : "离线");
  text("board-camera", connection.camera_ok ? "有画面" : "无画面");
  text("board-fps", `${fmt(connection.fps)} fps · ${fmt(connection.process_ms)} ms`);
  text("board-detection", `${detection.kept ?? "--"}/${detection.expected ?? 6}`);
  text("board-backend", `${backend.requested || "cv"} → ${backend.used || "--"}`);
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
  text("gripper-state", jsonText(debug.gripper || "等待夹爪状态"));

  if (plan.available && Number(plan.revision) !== planRevision) {
    planRevision = Number(plan.revision);
    refreshPlan();
  }
  drawMap(status);
}

async function refreshPlan() {
  try {
    const result = await api("/api/plan");
    latestPlan = result.plan || null;
    drawMap((latest && latest.status) || {});
  } catch (err) {
    text("route-error", err.message);
  }
}

function roundRectPath(ctx, x, y, w, h, radius) {
  const r = Math.max(0, Math.min(radius, Math.abs(w)/2, Math.abs(h)/2));
  ctx.beginPath();
  ctx.moveTo(x+r,y);
  ctx.lineTo(x+w-r,y);
  ctx.quadraticCurveTo(x+w,y,x+w,y+r);
  ctx.lineTo(x+w,y+h-r);
  ctx.quadraticCurveTo(x+w,y+h,x+w-r,y+h);
  ctx.lineTo(x+r,y+h);
  ctx.quadraticCurveTo(x,y+h,x,y+h-r);
  ctx.lineTo(x,y+r);
  ctx.quadraticCurveTo(x,y,x+r,y);
  ctx.closePath();
}

function drawMap(status={}) {
  const canvas = $("map");
  if (!canvas) return;
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(320, Math.floor(rect.width));
  const h = Math.max(260, Math.floor(rect.height));
  if (canvas.width !== Math.floor(w*dpr) || canvas.height !== Math.floor(h*dpr)) {
    canvas.width = Math.floor(w*dpr);
    canvas.height = Math.floor(h*dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr,0,0,dpr,0,0);
  ctx.clearRect(0,0,w,h);
  const bg = ctx.createRadialGradient(w*.2,0,0,w*.2,0,Math.max(w,h));
  bg.addColorStop(0,"#0d2230");
  bg.addColorStop(1,"#071018");
  ctx.fillStyle = bg;
  ctx.fillRect(0,0,w,h);
  const pad = 18;
  const size = Math.max(100, Math.min(w,h) - 2*pad);
  const ox = (w-size)/2;
  const oy = (h-size)/2;
  const scale = size/2400;
  const point = (x,y) => [ox+x*scale, oy+(2400-y)*scale];

  ctx.save();
  ctx.shadowColor = "rgba(0,0,0,.55)";
  ctx.shadowBlur = 20;
  roundRectPath(ctx,ox-2,oy-2,size+4,size+4,12);
  ctx.fillStyle = "#07131c";
  ctx.fill();
  ctx.restore();
  roundRectPath(ctx,ox,oy,size,size,9);
  const fieldBg = ctx.createLinearGradient(ox,oy,ox+size,oy+size);
  fieldBg.addColorStop(0,"#0e202b");
  fieldBg.addColorStop(1,"#0a1720");
  ctx.fillStyle = fieldBg;
  ctx.fill();
  ctx.strokeStyle = "#345a70";
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.strokeStyle = "#183245";
  ctx.lineWidth = 1;
  for (let v=0; v<=2400; v+=200) {
    const [gx] = point(v,0);
    const [,gy] = point(0,v);
    ctx.setLineDash([2,5]);
    ctx.strokeStyle = v===1200 ? "#284a60" : "#173245";
    ctx.beginPath(); ctx.moveTo(gx,oy+1); ctx.lineTo(gx,oy+size-1); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(ox+1,gy); ctx.lineTo(ox+size-1,gy); ctx.stroke();
  }
  ctx.setLineDash([]);
  const lanes = [[0,1850,2400,2400],[0,0,2400,550],[0,0,550,2400],[1850,0,2400,2400],[0,1000,2400,1400],[1000,0,1400,2400]];
  ctx.fillStyle = "#1a2c35";
  ctx.strokeStyle = "#29424e";
  lanes.forEach(([x1,y1,x2,y2]) => {
    const [a,b] = point(x1,y2); const [c,d] = point(x2,y1);
    ctx.fillRect(a,b,c-a,d-b);
    ctx.strokeRect(a+.5,b+.5,c-a-1,d-b-1);
  });
  const yellows = [[550,550,1000,1000],[1400,550,1850,1000],[550,1400,1000,1850],[1400,1400,1850,1850]];
  yellows.forEach(([x1,y1,x2,y2]) => {
    const [a,b] = point(x1,y2); const [c,d] = point(x2,y1);
    roundRectPath(ctx,a+1,b+1,c-a-2,d-b-2,7);
    ctx.fillStyle = "#342c18"; ctx.fill();
    ctx.strokeStyle = "#8c7134"; ctx.lineWidth = 1.5; ctx.stroke();
    ctx.save();
    roundRectPath(ctx,a+2,b+2,c-a-4,d-b-4,6); ctx.clip();
    ctx.strokeStyle = "#554321"; ctx.lineWidth = 1;
    for(let q=-Math.ceil(d-b); q<c-a; q+=10){
      ctx.beginPath(); ctx.moveTo(a+q,b); ctx.lineTo(a+q+(d-b),d); ctx.stroke();
    }
    ctx.restore();
    ctx.fillStyle="#c5a45a"; ctx.font="bold 9px sans-serif";
    ctx.textAlign="center"; ctx.textBaseline="middle";
    ctx.fillText("禁行区",(a+c)/2,(b+d)/2);
  });
  const stations = [
    ["启停区 2",0,0,300,300,"#123448","#2b809a"],
    ["启停区 1",2100,0,2400,300,"#123448","#2b809a"],
    ["粗加工区",0,910,150,1490,"#193b2b","#3f9b68"],
    ["暂存区",910,2250,1490,2400,"#292a48","#7771bd"],
    ["二维码区",1050,0,1350,50,"#153d43","#2da2b2"],
    ["原料区",2320,1050,2400,1350,"#3a263a","#aa5d86"],
  ];
  stations.forEach(([name,x1,y1,x2,y2,fill,edge]) => {
    const [a,b] = point(x1,y2); const [c,d] = point(x2,y1);
    roundRectPath(ctx,a+1,b+1,c-a-2,d-b-2,6);
    ctx.fillStyle=fill; ctx.fill();
    ctx.strokeStyle=edge; ctx.lineWidth=1.5; ctx.stroke();
    ctx.fillStyle="#d9edf6"; ctx.font="600 9px sans-serif";
    ctx.textAlign="center"; ctx.textBaseline="middle";
    ctx.fillText(name,(a+c)/2,(b+d)/2);
  });
  if (latestPlan && latestPlan.points && latestPlan.points.length) {
    const routeScreen=latestPlan.points.map(p=>point(p.x,p.y));
    ctx.beginPath();
    routeScreen.forEach(([x,y],i) => {
      if (i) ctx.lineTo(x,y); else ctx.moveTo(x,y);
    });
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.strokeStyle = "#0b3b62"; ctx.lineWidth = 9; ctx.stroke();
    ctx.strokeStyle = "#258cff"; ctx.lineWidth = 5; ctx.stroke();
    ctx.strokeStyle = "#77e9ff"; ctx.lineWidth = 2; ctx.stroke();
    let arrowDistance=0;
    for(let i=1;i<routeScreen.length;i++){
      const [ax,ay]=routeScreen[i-1],[bx,by]=routeScreen[i];
      const dx=bx-ax,dy=by-ay,len=Math.hypot(dx,dy);
      if(len<.1)continue;
      arrowDistance+=len;
      if(arrowDistance<90)continue;
      arrowDistance=0;
      const ux=dx/len,uy=dy/len,nx=-uy,ny=ux;
      ctx.beginPath();
      ctx.moveTo(bx+ux*5,by+uy*5);
      ctx.lineTo(bx-ux*4+nx*3.5,by-uy*4+ny*3.5);
      ctx.lineTo(bx-ux*4-nx*3.5,by-uy*4-ny*3.5);
      ctx.closePath();
      ctx.fillStyle="#d5fbff";ctx.fill();
      ctx.strokeStyle="#0a314b";ctx.lineWidth=1;ctx.stroke();
    }
    (latestPlan.checkpoints || []).forEach((cp,index,all) => {
      const [x,y] = point(cp.x,cp.y);
      ctx.beginPath(); ctx.arc(x,y,8,0,Math.PI*2);
      ctx.fillStyle="#071018"; ctx.fill();
      ctx.strokeStyle=index===all.length-1?"#ff5b62":"#ffbf3f";
      ctx.lineWidth=3; ctx.stroke();
      ctx.fillStyle="#fff"; ctx.font="bold 8px Consolas,monospace";
      ctx.textAlign="center"; ctx.textBaseline="middle";
      ctx.fillText(String(index+1),x,y+.5);
    });
  }
  const cx=ox+size-24, cy=oy+24;
  ctx.beginPath(); ctx.arc(cx,cy,16,0,Math.PI*2);
  ctx.fillStyle="#0b1c27"; ctx.fill(); ctx.strokeStyle="#315a70"; ctx.lineWidth=1; ctx.stroke();
  ctx.beginPath(); ctx.moveTo(cx,cy-12); ctx.lineTo(cx-5,cy+6); ctx.lineTo(cx,cy+2); ctx.lineTo(cx+5,cy+6); ctx.closePath();
  ctx.fillStyle="#18c5d8"; ctx.fill();
  ctx.fillStyle="#a9c9d8"; ctx.font="bold 8px Consolas,monospace"; ctx.fillText("N",cx,cy-22);
  const bar=500*scale, sx=ox+size-bar-14, sy=oy+size-14;
  ctx.strokeStyle="#d7e8f1"; ctx.lineWidth=2;
  ctx.beginPath(); ctx.moveTo(sx,sy); ctx.lineTo(sx+bar,sy); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(sx,sy-4); ctx.lineTo(sx,sy+4); ctx.moveTo(sx+bar,sy-4); ctx.lineTo(sx+bar,sy+4); ctx.stroke();
  ctx.fillStyle="#8fa9b8"; ctx.font="8px Consolas,monospace"; ctx.fillText("500 mm",sx+bar/2,sy-8);
  if (status.pose_valid && status.x != null && status.y != null) {
    const [x,y] = point(status.x,status.y);
    const a=Number(status.yaw||0)*Math.PI/180;
    const side=Math.max(30,Math.min(52,300*scale*.78));
    const half=side/2;
    const f=[-Math.sin(a),-Math.cos(a)], r=[Math.cos(a),-Math.sin(a)];
    const corner=(ff,rr)=>[x+f[0]*ff+r[0]*rr,y+f[1]*ff+r[1]*rr];
    ctx.save();
    ctx.shadowColor="rgba(24,197,216,.55)"; ctx.shadowBlur=14;
    const body=[corner(-half,-half),corner(half,-half),corner(half,half),corner(-half,half)];
    ctx.beginPath(); body.forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p)); ctx.closePath();
    ctx.fillStyle="#123247"; ctx.fill(); ctx.strokeStyle="#72f1ff"; ctx.lineWidth=2; ctx.stroke();
    ctx.restore();
    for(const ff of [-half*.48,half*.48]) for(const rr of [-half*1.05,half*1.05]){
      const w0=corner(ff-half*.25,rr-3),w1=corner(ff+half*.25,rr-3),w2=corner(ff+half*.25,rr+3),w3=corner(ff-half*.25,rr+3);
      ctx.beginPath(); ctx.moveTo(...w0);ctx.lineTo(...w1);ctx.lineTo(...w2);ctx.lineTo(...w3);ctx.closePath();
      ctx.fillStyle="#05090d";ctx.fill();ctx.strokeStyle="#668697";ctx.lineWidth=1;ctx.stroke();
    }
    const nose=[corner(half*.92,0),corner(half*.45,-half*.34),corner(half*.45,half*.34)];
    ctx.beginPath(); nose.forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p));ctx.closePath();
    ctx.fillStyle="#a5f7ff";ctx.fill();
    ctx.beginPath();ctx.arc(x,y,4,0,Math.PI*2);ctx.fillStyle="#05202c";ctx.fill();ctx.strokeStyle="#18c5d8";ctx.lineWidth=2;ctx.stroke();
  }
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
      if (!["connection","params","calibration","detection","rings","turntable","stacked","pickup","yolo","workflow"].includes(feature.name)) continue;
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
  $("connect").onclick = () => api("/api/control/connect",{method:"POST",body:{}}).then(r=>text("phase",r.opened?"串口已打开":"正在打开")).catch(e=>text("phase",e.message));
  $("disconnect").onclick = () => api("/api/control/disconnect",{method:"POST",body:{}}).then(()=>text("phase","已断开")).catch(e=>text("phase",e.message));
  $("plan1").onclick = () => api("/api/screen/plan",{method:"POST",body:{zone:1},timeout:18000}).then(r=>{latestPlan=r.plan; planRevision=r.plan.revision; drawMap(); text("route-detail","启停区1路线已生成");}).catch(e=>text("route-error",e.message));
  $("plan2").onclick = () => api("/api/screen/plan",{method:"POST",body:{zone:2},timeout:18000}).then(r=>{latestPlan=r.plan; planRevision=r.plan.revision; drawMap(); text("route-detail","启停区2路线已生成");}).catch(e=>text("route-error",e.message));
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
  $("arm-stop").onclick = () => postControl("arm",{op:3,axis:Number($("arm-axis").value)}).catch(e=>text("gripper-state",e.message));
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

bindPageNavigation();
bindControls();
loadManifest();
poll();
