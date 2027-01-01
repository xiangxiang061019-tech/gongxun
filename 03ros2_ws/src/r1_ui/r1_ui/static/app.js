'use strict';
const $ = (id) => document.getElementById(id);
const all = (sel) => Array.from(document.querySelectorAll(sel));
const put = (id, v) => {
  $(id).textContent = v ?? '—';
};
const val = (id) => $(id).value;
const fix = (n, d = 1) => (Number.isFinite(n) ? n.toFixed(d) : '—');
const copy = (o) => JSON.parse(JSON.stringify(o));
const axes = ['z', 'x', 'r'];
let suggestion = null;
let runList = [];
let wasRunning = false;
const stages = {
  QR_SCAN: '扫码区',
  RAW_PICK_1: '转盘取料 Ⅰ',
  ROUGH_1: '粗加工 Ⅰ',
  STORAGE_1: '暂存 Ⅰ',
  RAW_PICK_2: '转盘取料 Ⅱ',
  ROUGH_2: '粗加工 Ⅱ',
  STORAGE_2: '二层码垛',
  RETURN_TO_START: '返回启停区',
};
const tasks = ['01OPS-V3.1', 'F429-V6.2', '电机与双舵机', '限位与旋转门槛', '相机与零拷贝', '光学与手眼'];
const tabs = { race: '比赛', field: '场地', arm: '机械臂', vision: '相机', hand: '手眼', diag: '诊断' };
const colors = ['不限', '红', '黄', '蓝', '绿', '黑', '白'];
const icons = {
  race: 'M5 21V3m0 1q4-3 9 0t7 0v10q-4 2-8 0t-8 0',
  field: 'M3 3h18v18H3z M8 3v18M16 3v18M3 12h5m8 0h5',
  arm: 'M3 21h13M7 21l-3-9 10-8 5 5-8 6 2 6 M7 12l4 3m7-5 3 3-2 4m-4-5-1 4 3 3',
  vision: 'M2 7h5l2-3h6l2 3h5v13H2z M16 13a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
  hand: 'M4 9V4h5m6 0h5v5M4 15v5h5m6 0h5v-5 M16 12a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
  diag: 'M2 13h5l3-9 5 16 3-7h4',
  stop: 'M8 3h8l5 5v8l-5 5H8l-5-5V8z M9 9h6v6H9z',
  reload: 'M21 4v6h-6m6 0a9 9 0 1 0-1 8',
  se: 'M5 5l14 14V8m0 11H8',
  sw: 'M19 5 5 19V8m0 11h11',
  play: 'M7 4v16l13-8z',
  arrow: 'M4 12h16m-6-6 6 6-6 6',
  scan: 'M3 9V3h6m6 0h6v6M3 15v6h6m6 0h6v-6M3 12h18',
};
const icon = (k) =>
  `<svg viewBox="0 0 24 24" fill="${k === 'play' ? 'currentColor' : 'none'}" stroke="currentColor" stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round" aria-hidden="true"><path d="${icons[k]}"/></svg>`;
const field = (id, label, value = '', step = 'any') =>
  `<label>${label}<input type="number" step="${step}" id="${id}" value="${value}"></label>`;
const fields = (id, rows) => $(id).insertAdjacentHTML('beforeend', rows.map((row) => field(...row)).join(''));
const btn = (op, label, key = '') => `<button data-op="${op}" data-key="${key}">${label}</button>`;
const choices = (id, labels, base) => $(id).replaceChildren(...labels.map((v, i) => new Option(v, i + base)));
const limits = ['min_limit', 'max_limit', 'speed_mm_s', 'accel_mm_s2'];
const zkeys = {
  turntable_grab_z: '转盘抓取',
  ground_layer1_z: '地面一层',
  ground_layer2_z: '二层码垛',
  tray_work_z: '托盘装卸',
};
const geom = {
  qr: [['center_x_mm', '二维码板 X']],
  turntable: [
    ['center_x_mm', '转盘 X'],
    ['center_y_mm', '转盘 Y'],
    ['diameter_mm', '转盘直径'],
  ],
  docks: [
    ['bottom_y_mm', '扫码 Y'],
    ['raw_x_mm', '原料 X'],
    ['rough_x_mm', '加工 X'],
    ['storage_y_mm', '暂存 Y'],
  ],
};
const obCols = [
  ['x_mm', '中心 X'],
  ['y_mm', '中心 Y'],
  ['diameter_mm', '直径'],
  ['width_mm', '宽度'],
  ['height_mm', '高度'],
];
function build() {
  $('tabs').innerHTML = Object.entries(tabs)
    .map(([id, title]) => `<a href="#${id}">${icon(id)}${title}</a>`)
    .join('');
  all('[data-icon]').forEach((n) => (n.outerHTML = icon(n.dataset.icon)));
  for (const [key, items] of Object.entries(geom))
    fields(
      key === 'docks' ? 'docks' : 'objects',
      items.map(([k, t]) => [key + k, t]),
    );
  fields('obFields', obCols);
  $('axes').innerHTML = axes
    .map(
      (k) =>
        `<div class="axis"><b id="live-${k}">${k.toUpperCase()} —</b>${field('move-' + k, '目标' + (k === 'r' ? ' °' : ' mm'))}${btn('move', '移动', k)}${btn('clear_fault', '清故障', k)}</div>`,
    )
    .join('');
  $('heights').innerHTML = Object.entries(zkeys)
    .map(
      ([k, title]) =>
        `<div class="teach">${field(k, title)}${btn('work_z', '保存', k)}${btn('work_z', '示教', k + '!')}</div>`,
    )
    .join('');
  $('limits').innerHTML = axes
    .map(
      (k) =>
        `<div class="limits">${limits.map((v, i) => field(k + '-' + v, k.toUpperCase() + ' ' + ['下限', '上限', '速度', '加速度'][i])).join('')}</div>`,
    )
    .join('');
  fields('pose', [
    ['poseZ', 'Z · mm'],
    ['poseX', 'X · mm'],
    ['poseR', 'R · °'],
    ['stackZ', '码垛 Z · mm'],
  ]);
  for (const id of ['grip', 'tray']) {
    const grip = id === 'grip';
    let rows = `<div class="teach">${field(id + 'Target', '目标刻度', '', 1)}${btn('servo_tick', '移动', id)}${field(id + 'Speed', '速度', '', 1)}${btn('servo_speeds', '保存速度', id)}</div>`;
    for (let i = 0; i < 3; i++) {
      const key = grip ? ['closed', 'center', 'open'][i] : String(i);
      const word = grip ? ['闭合', '中位', '全开'][i] : `槽位 ${i + 1}`;
      rows += `<div class="teach">${field(id + key, word, '', 1)}${btn(id + '_cal', '保存', key)}${btn(id + '_cal', '取回读', key + '!')}${btn(id, '到位', key)}</div>`;
    }
    $(id + 'Panel').innerHTML = rows;
  }
  fields('rectangle', [
    ['rx', '左上 X', 760],
    ['ry', '左上 Y', 420],
    ['rw', '宽度', 400],
    ['rh', '高度', 240],
  ]);
  fields('lens', [
    ['cols', '内角点列', 9, 1],
    ['rows', '内角点行', 6, 1],
    ['step', '方格 · mm', 20],
  ]);
  fields('scales', [
    ['scale_x', 'X 倍率'],
    ['scale_y', 'Y 倍率'],
    ['mount_deg', '安装角 · °'],
  ]);
  fields('tableInputs', [
    ['pitch_mm', '节圆直径 · mm', 200],
    ['tableX', 'X 微调 · mm'],
    ['tableR', 'R 微调 · °'],
  ]);
  fields('trims', [
    ['trimX', 'X 微调 · mm'],
    ['trimR', 'R 微调 · °'],
  ]);
  fields('release', [
    ['releaseX', '释放 X · mm'],
    ['releaseR', '释放 R · °'],
  ]);
  for (const id of ['labColor', 'pickColor']) choices(id, colors.slice(1), 1);
  for (const id of ['dropColor', 'trialColor']) choices(id, colors, 0);
  for (const id of ['pickSlot', 'trialSlot']) choices(id, ['1 号槽', '2 号槽', '3 号槽'], 0);
  for (const id of ['ring', 'bindRing']) choices(id, ['1 号环', '2 号环', '3 号环'], 1);
}

let view = 'race',
  cfg = {},
  info = {},
  data = {},
  route = {},
  draft,
  selected = -1,
  leg = -1,
  stream = '',
  busy = false,
  changed = false;
let lastQR = '',
  lastRun = -1,
  lastQrRevision = -1,
  toastTimer = 0,
  stateTime = 0,
  seq = 0,
  switching = false;
let editVersion = '',
  loadingRoute = false,
  lastDraw = '',
  nextDiag = 0;
function message(text, bad = false) {
  clearTimeout(toastTimer);
  put('toast', text);
  $('toast').hidden = false;
  $('toast').classList.toggle('bad', bad);
  toastTimer = setTimeout(() => ($('toast').hidden = true), bad ? 5800 : 3000);
}
function log(label, result, bad = false) {
  const item = document.createElement('details');
  const summary = document.createElement('summary');
  summary.textContent = `${new Date().toLocaleTimeString('zh-CN', { hour12: false })}　${label}`;
  if (bad) summary.className = 'error';
  const pre = document.createElement('pre');
  pre.textContent = JSON.stringify(result, null, 2);
  item.append(summary, pre);
  $('log').prepend(item);
  if ($('log').children.length > 40) $('log').lastElementChild.remove();
}
function num(id) {
  const n = Number(val(id));
  if (!Number.isFinite(n) || val(id).trim() === '')
    throw new Error(`请填写「${$(id).parentElement.textContent.trim()}」`);
  return n;
}
function set(id, v) {
  $(id).value = v ?? '';
}
function list(id, rows) {
  const dl = document.createElement('dl');
  for (const [k, v] of rows) {
    const box = document.createElement('div'),
      term = document.createElement('dt'),
      value = document.createElement('dd');
    box.className = 'row';
    term.textContent = k;
    value.textContent = v ?? '—';
    box.append(term, value);
    dl.append(box);
  }
  $(id).replaceChildren(dl);
}
async function api(path, params) {
  const opts = { cache: 'no-store', headers: { 'X-R1-Client': 'web' } };
  if (params !== undefined) {
    opts.method = 'POST';
    opts.headers['Content-Type'] = 'application/json';
    opts.body = JSON.stringify(params);
  }
  const response = await fetch('/api/' + path, opts);
  const result = await response.json();
  if (!response.ok || !result.ok) throw new Error(result.message || '请求被拒绝');
  return result;
}
function showCam(which) {
  stream = which;
  const img = $('preview');
  img.removeAttribute('src');
  img.hidden = !which;
  if (which) img.src = '/api/stream/' + which;
  $('frame').className = which;
  all('[data-cam]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.cam === which));
  if (which === 'main') drawRect();
}
function changeView() {
  const hash = location.hash.slice(1);
  view = Object.hasOwn(tabs, hash) ? hash : 'race';
  if (view !== 'vision') showCam('');
  all('.page').forEach((s) => (s.hidden = s.id !== view));
  all('nav a').forEach((a) => a.classList.toggle('active', a.hash === '#' + view));
  put(
    'title',
    view === 'race'
      ? '赛场总览'
      : tabs[view] +
          ({ field: '编辑', arm: '与舵机', vision: '与标定', hand: '与三环', diag: '与校准' }[view] || ''),
  );
  window.scrollTo(0, 0);
  lastDraw = '';
  nextDiag = 0;
  render();
}
function drawRect() {
  const ctx = $('roi').getContext('2d');
  ctx.clearRect(0, 0, 960, 540);
  ctx.strokeStyle = '#5af1df';
  ctx.lineWidth = 4;
  ctx.strokeRect(...['rx', 'ry', 'rw', 'rh'].map((id) => Number(val(id)) / 2));
}
function pointer(canvas, fn) {
  let first;
  function point(e) {
    const r = canvas.getBoundingClientRect();
    return [(e.clientX - r.left) / r.width, (e.clientY - r.top) / r.height].map((n) =>
      Math.max(0, Math.min(1, n)),
    );
  }
  canvas.onpointerdown = (e) => {
    canvas.setPointerCapture(e.pointerId);
    first = point(e);
    fn(first, first, true);
  };
  canvas.onpointermove = (e) => {
    if (first) fn(first, point(e), false);
  };
  canvas.onlostpointercapture = () => {
    first = undefined;
  };
}
function poseFields() {
  const current = cfg.views?.[val('view')] || {};
  for (const k of axes) set('pose' + k.toUpperCase(), current[k]);
  set('stackZ', current.stack_z);
  $('stackZ').parentElement.hidden = val('view') !== 'place_view';
}
function trimFields() {
  const values = cfg.ring_trim?.[val('bindRing')] || {};
  set('trimX', values.dx_mm ?? 0);
  set('trimR', values.dr_deg ?? 0);
}
function configFields() {
  for (const k of axes) for (const name of limits) set(k + '-' + name, cfg.limits?.[k]?.[name]);
  set('safe', cfg.limits?.z?.safe);
  set('rBack', cfg.r_backlash_deg ?? 0);
  set('xBack', cfg.x_backlash_mm ?? 0);
  set('positive', cfg.unidirectional_approach ? '1' : '0');
  for (const name of Object.keys(zkeys)) set(name, cfg.work_z?.[name]);
  for (const name of ['closed', 'center', 'open']) set('grip' + name, cfg.gripper?.[name + '_raw']);
  for (let j = 0; j < 3; j++) set('tray' + j, cfg.tray?.slot_positions?.[j]);
  for (const k of ['scale_x', 'scale_y', 'mount_deg']) set(k, cfg[k]);
  set('traySpeed', cfg.tray_speed);
  set('gripSpeed', cfg.grip_speed);
  set('trialSlot', cfg.tray_slot ?? 0);
  set('pickSlot', cfg.tray_slot ?? 0);
  const load = cfg.tray?.load_pose;
  put(
    'trayLoad',
    load?.saved ? `装卸位　X ${load.x}　R ${load.r}°　Z ${cfg.work_z.tray_work_z} mm` : '尚未示教装卸位',
  );
  set('pitch_mm', cfg.table?.pitch_mm ?? 200);
  set('tableX', cfg.turntable_trim?.x ?? 0);
  set('tableR', cfg.turntable_trim?.r ?? 0);
  poseFields();
  trimFields();
  put('boards', `${info.session?.boards || 0} 帧`);
  put('fixes', `${info.session?.fixes || 0} / 4 · ${cfg.extrinsic ? '已绑定' : '待解算'}`);
  put('eye', cfg.hand_eye ? '已保存' : cfg.scan ? '扫描完成' : '未标定');
  put('rim', cfg.table?.rim_px ? '已标定' : '未标定');
  put('problems', Object.values(cfg.problems || {}).join(' · '));
  put('metrics', JSON.stringify(info.metrics || {}, null, 2));
  drawChecks();
}
function drawChecks() {
  const rows = info.preflight?.checks || tasks.map((label) => ({ label, detail: '待检查' }));
  $('checks').replaceChildren(
    ...rows.map((item) => {
      const box = document.createElement('div'),
        h = document.createElement('strong'),
        p = document.createElement('span');
      box.className = 'check ' + (item.ok === undefined ? '' : item.ok ? 'pass' : 'fail');
      h.textContent = item.label;
      p.textContent = item.detail;
      box.append(h, p);
      return box;
    }),
  );
  const shown = info.preflight?.stamp_ns;
  put('report-age', shown ? '上次体检记录 · 每次发车重新核验' : '发车前自动复核六项条件');
}

// One active read-only preview and one replaceable pending draft per editor.
// A late response can never replace the saved course or revive a discarded edit.
let draftSeq = 0, draftTimer = 0, draftActive = false, draftPending = false, draftRoute;
function clearDraftPreview(hint) {
  ++draftSeq;
  clearTimeout(draftTimer);
  draftTimer = 0;
  draftPending = false;
  draftRoute = undefined;
  put('draftHint', hint);
}
function scheduleDraft() {
  if (!draftPending || draftActive || draftTimer) return;
  draftTimer = setTimeout(tryDraft, 48);
}
function markDraft() {
  changed = true;
  $('start').disabled = $('flySwitch').disabled = true;
  ++draftSeq;
  draftRoute = undefined;
  draftPending = true;
  put('draftHint', '草稿未保存，正在试算…');
  scheduleDraft();
  drawMap(true);
}
async function tryDraft() {
  draftTimer = 0;
  if (!draftPending || !changed) return;
  draftPending = false;
  const serial = draftSeq;
  const live = data.mission;
  draftActive = true;
  try {
    if (!data.connected || !live || live.running) throw Error('请在比赛节点空闲后编辑');
    if (editVersion !== route.route_revision || editVersion !== live.route_revision)
      throw Error('路线已经更新，请先撤销编辑');
    const result = await api('route/preview', {
      layout: copy(geometry()), route_revision: editVersion, flyby_qr: !!route.flyby_qr,
    });
    if (serial !== draftSeq || !changed) return;
    if (!data.connected || data.mission?.running || data.mission?.run_id !== live.run_id ||
        data.mission?.route_revision !== editVersion) throw Error('比赛状态已变化，请重新试算');
    const doc = result.preview;
    const time = doc.legs.reduce((s, l) => s + l.seconds, 0);
    const gap = Math.min(...doc.legs.map(l => l.gap_mm), doc.flyby?.gap_mm ?? Infinity);
    const fly = doc.flyby ? ' · 飞越 ' + fix(time - doc.legs[0].seconds - doc.legs[1].seconds +
        doc.flyby.seconds, 2) + ' s' : ' · 仅停靠';
    draftRoute = doc;
    put('draftHint', '草稿未保存 · 试算 ' + Math.round(result.plan_ms) + ' ms · 停靠 ' +
        fix(time, 2) + ' s' + fly + ' · 最小净空 ' + fix(gap, 2) + ' mm');
    drawMap(true);
  } catch (e) {
    if (serial === draftSeq && changed) put('draftHint', '草稿未保存 · ' + e.message);
  } finally {
    draftActive = false;
    scheduleDraft();
  }
}
function loadDraft() {
  if (!route.layout) return;
  draft = copy(route.layout);
  editVersion = route.route_revision;
  for (const [key, items] of Object.entries(geom)) for (const [k] of items) set(key + k, draft[key][k]);
  changed = false;
  clearDraftPreview('保存后才能使用新路线发车。');
  loadObstacle(draft.obstacles.length ? 0 : -1);
}
function loadObstacle(index) {
  selected = index;
  const row = draft?.obstacles[index] || {
    shape: 'circle',
    enabled: true,
    x_mm: 1200,
    y_mm: 1200,
    diameter_mm: 90,
    width_mm: 90,
    height_mm: 90,
  };
  set('obName', row.label ?? '');
  set('shape', row.shape);
  $('enabled').checked = row.enabled;
  for (const [key] of obCols) set(key, row[key]);
  $('obstacles').replaceChildren(
    ...(draft?.obstacles || []).map((ob, i) => {
      const item = document.createElement('button');
      item.textContent = ob.label + (ob.enabled ? '' : ' · 停用');
      item.className = selected === i ? 'chosen' : '';
      item.onclick = () => loadObstacle(i);
      return item;
    }),
  );
  $('remove').disabled = index < 0;
  shapeFields();
  drawMap(true);
}
function shapeFields() {
  const circle = val('shape') === 'circle';
  $('diameter_mm').parentElement.hidden = !circle;
  for (const item of ['height_mm', 'width_mm']) $(item).parentElement.hidden = circle;
}
function editObstacle() {
  if (!draft) throw new Error('尚未读取场地');
  const id = draft.obstacles[selected]?.id || 'o' + Date.now();
  const item = {
    id,
    label: val('obName').trim() || `障碍 ${(selected < 0 ? draft.obstacles.length : selected) + 1}`,
    shape: val('shape'),
    enabled: $('enabled').checked,
  };
  for (const [key] of obCols) item[key] = num(key);
  if (selected < 0) selected = draft.obstacles.length;
  draft.obstacles[selected] = item;
  markDraft();
  loadObstacle(selected);
}
function geometry() {
  for (const [key, items] of Object.entries(geom)) for (const [k] of items) draft[key][k] = num(key + k);
  return draft;
}
function drawMap(edit = false) {
  const ctx = $(edit ? 'editor' : 'track').getContext('2d');
  const m = data.mission || {};
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.clearRect(0, 0, 980, 980);
  ctx.setTransform(0.38, 0, 0, -0.38, 34, 946);
  function box(x, y, w, h, fill, stroke, width = 3) {
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fillRect(x, y, w, h);
    }
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = width;
      ctx.strokeRect(x, y, w, h);
    }
  }
  function circle(x, y, r, fill, stroke, width = 4) {
    ctx.beginPath();
    ctx.arc(x, y, r, 0, 2 * Math.PI);
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke) {
      ctx.lineWidth = width;
      ctx.strokeStyle = stroke;
      ctx.stroke();
    }
  }
  function text(x, y, label, color = '#374e5c', size = 52) {
    ctx.save();
    ctx.translate(x, y);
    ctx.scale(1, -1);
    ctx.fillStyle = color;
    ctx.font = `600 ${size}px "Microsoft YaHei","Noto Sans CJK SC",sans-serif`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, 0, 0);
    ctx.restore();
  }
  box(0, 0, 2400, 2400, '#f6f9f9', '#a9bfbd', 5);
  for (let p = 150; p < 2400; p += 150) {
    const color = p % 300 ? '#eaf0ef' : '#d6e2e0';
    box(p, 0, 2, 2400, color);
    box(0, p, 2400, 2, color);
  }
  for (let p = 0; p <= 2400; p += 600) {
    text(p, -47, String(p), '#6a7d82', 39);
    if (p > 0) text(-46, p, String(p), '#6a7d82', 39);
  }
  ctx.save();
  ctx.beginPath();
  ctx.rect(0, 0, 2400, 2400);
  ctx.clip();
  const paths = edit && changed ? draftRoute || {} : route;
  const solids = paths.solids || route.solids || [];
  for (const [i, [label, [x, y, r, t], radius]] of solids.entries()) {
    if (edit && i >= 6) continue;
    if (i < 4) {
      box(x, y, r - x, t - y, '#d1dbdd', '#b0c0c3');
      ctx.save();
      ctx.beginPath();
      ctx.rect(x, y, r - x, t - y);
      ctx.clip();
      ctx.transform(1, 0, 0.72, 1, x, y);
      for (let j = -345; j < 500; j += 56) box(j, 0, 9, 450, '#c2cfd2');
      ctx.restore();
    } else if (i < 6) {
      box(x, y, r - x, t - y, '#d8e6fc');
      for (const step of [-150, 0, 150]) {
        const px = (x + r) / 2 + (i === 5 ? step : 0),
          py = (y + t) / 2 + (i === 4 ? step : 0);
        circle(px, py, 52, '#fff', '#7494c7', 8);
        circle(px, py, 27, null, '#9db8e1', 4);
      }
    } else if (radius)
      circle((x + r) / 2, (y + t) / 2, radius, i === 7 ? '#F7CC93' : '#f0b9ae', '#c88859', 6);
    else box(x, y, r - x, t - y, i === 6 ? '#142b35' : '#f0b9ae', '#c88859');
  }
  for (const [z, x] of [
    [1, 2100],
    [2, 0],
  ]) {
    const active = z === m.zone;
    box(x, 0, 300, 300, active ? '#b1ebcf' : '#e2ebea', active ? '#1c9775' : '#aabbb9', 5);
    const occupied = active && (route.legs?.length || m.pose_valid);
    text(
      occupied ? (z === 1 ? x - 110 : x + 410) : x + 150,
      145,
      '0' + z,
      active ? '#035338' : '#839690',
      85,
    );
  }
  const index = edit && changed ? -1 : leg >= 0 ? leg : (paths.legs || []).findIndex((l) => l.stage === m.stage && m.running);
  function line(item, highlight, shade) {
    const pts = item.path;
    if (!pts?.length) return;
    ctx.beginPath();
    ctx.moveTo(pts[0][0], pts[0][1]);
    for (const p of pts.slice(1)) ctx.lineTo(...p);
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.lineWidth = highlight ? 24 : 15;
    ctx.strokeStyle = shade ? '#adbfbb' : highlight ? '#096e52' : '#339778';
    ctx.stroke();
    if (!shade) {
      const i = Math.floor(pts.length * 0.55),
        a = pts[Math.max(0, i - 1)],
        b = pts[i];
      ctx.save();
      ctx.translate(...b);
      ctx.rotate(Math.atan2(b[1] - a[1], b[0] - a[0]));
      ctx.fillStyle = highlight ? '#053e33' : '#157758';
      ctx.beginPath();
      ctx.moveTo(39, 0);
      ctx.lineTo(-28, 34);
      ctx.lineTo(-28, -34);
      ctx.fill();
      ctx.restore();
    }
  }
  if (edit && changed) ctx.setLineDash([26, 18]);
  (paths.legs || []).forEach((l, i) => {
    if (i !== index) line(l, false, index >= 0);
  });
  if (paths.legs?.[index]) line(paths.legs[index], true, false);
  ctx.setLineDash([]);
  for (const [i, [x, y]] of (paths.points || []).entries()) {
    if (i >= 1 && i <= 4) {
      circle(x, y, 42, '#fff', '#167451', 11);
      circle(x, y, 16, '#177855');
    }
  }
  if (paths.flyby) {
    const fly = paths.flyby;
    ctx.save();
    ctx.strokeStyle = '#175d9e';
    ctx.lineWidth = index === 0 || index === 1 ? 17 : 10;
    ctx.setLineDash([25, 16]);
    ctx.beginPath();
    for (const [i, pt] of fly.path.entries()) {
      if (i) ctx.lineTo(...pt);
      else ctx.moveTo(...pt);
    }
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.strokeStyle = '#155db1';
    ctx.lineWidth = 20;
    ctx.beginPath();
    ctx.moveTo(...fly.window[0]);
    ctx.lineTo(...fly.window[1]);
    ctx.stroke();
    const [x, y] = paths.qr_fallback.point;
    circle(x, y, paths.qr_fallback.radius_mm, '#fff3d4b8', '#b46408', 8);
    text(x, y + 112, '备用停靠', '#824909', 45);
    ctx.restore();
  }
  const field = edit && draft ? draft : route.layout;
  text(1200, 1950, '暂存区');
  text(field?.qr?.center_x_mm ?? 1200, 226, '扫码区');
  text(442, 1321, '加工区', '#374e5c', 47);
  text(1947, (field?.turntable?.center_y_mm ?? 1200) + 119, '转盘');
  if (m.pose_valid) {
    ctx.save();
    ctx.translate(m.x_mm, m.y_mm);
    ctx.rotate(m.yaw_rad);
    box(-145, -140, 290, 280, '#1d4262bd', '#103f68', 8);
    ctx.beginPath();
    ctx.moveTo(115, 0);
    ctx.lineTo(-40, 73);
    ctx.lineTo(-40, -73);
    ctx.fillStyle = '#fff';
    ctx.fill();
    ctx.restore();
  }
  if (edit && draft) {
    const tt = draft.turntable;
    circle(tt.center_x_mm, tt.center_y_mm, tt.diameter_mm / 2, '#f4dcb2', '#b3773c', 6);
    box(draft.qr.center_x_mm - 150, 0, 300, 25, '#233e47');
    draft.obstacles.forEach((o, j) => {
      const c = j === selected ? '#bb4025' : o.enabled ? '#99573a' : '#a4b0ad';
      ctx.setLineDash(o.enabled ? [] : [16, 10]);
      if (o.shape === 'rect')
        box(o.x_mm - o.width_mm / 2, o.y_mm - o.height_mm / 2, o.width_mm, o.height_mm, c + '60', c, 8);
      else circle(o.x_mm, o.y_mm, o.diameter_mm / 2, c + '60', c, 8);
      text(o.x_mm, o.y_mm, String(j + 1), c, 46);
    });
  }
  ctx.restore();
}
function course() {
  const rows = route.legs || [];
  put('total', rows.length ? fix(rows.reduce((a, b) => a + b.seconds, 0)) + ' s' : '—');
  const fly = route.flyby;
  $('flySwitch').setAttribute('aria-pressed', String(!!route.flyby_qr));
  put('flySwitch', route.flyby_qr ? '飞越扫码 · 开' : '飞越扫码 · 关');
  put('flyTime', fly ? fix(rows.slice(2).reduce((a, b) => a + b.seconds, fly.seconds), 2) + ' s' : '停靠扫码');
  put('flyNote', fly ? '蓝线为飞越首段，低速窗口 ' + fix(fly.window_s, 2) + ' s。橙圈为备用停靠点。扫码姿态不符时自动停靠。' : route.qr_fallback?.reason || '使用停靠路线');
  $('legs').replaceChildren(
    ...rows.map((row, i) => {
      const button = document.createElement('button');
      button.innerHTML = `<span class="index">0${i + 1}</span><span>${stages[row.stage] || '未知'}<small>净空 ${fix(row.gap_mm)} mm</small></span><em>${fix(row.seconds)} s</em>`;
      button.onclick = () => {
        leg = leg === i ? -1 : i;
        lastDraw = '';
        render();
      };
      return button;
    }),
  );
  lastDraw = '';
}
async function loadRoute(reset = false) {
  if (loadingRoute) return;
  loadingRoute = true;
  try {
    const result = await api('route');
    route = result.route;
    leg = -1;
    if (!changed || reset) loadDraft();
    else if (editVersion !== route.route_revision) clearDraftPreview('路线已变化，请撤销编辑后重试。');
    if (result.message) message(result.message, true);
    course();
    render();
  } catch (e) {
    message(e.message, true);
  } finally {
    loadingRoute = false;
  }
}
function taskCode(q, m) {
  if (m.run_id == null || m.run_id < lastRun) return;
  if (m.run_id !== lastRun) {
    lastRun = m.run_id;
    lastQR = '';
    lastQrRevision = -1;
    $('digits').innerHTML = '<span>等待扫码</span>';
    $('batches').replaceChildren();
    $('big-code').replaceChildren();
    $('big-batches').replaceChildren();
    $('full').close();
  }
  if (!q || q.run_id !== m.run_id || !q.confirmed || q.revision <= lastQrRevision || (q.manual && m.running))
    return;
  if (!/^[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}$/.test(q.text)) return;
  const [a, b, c, d] = q.text.split('+');
  const sorted = (x) => [...x].sort().join('');
  if (new Set(a).size !== 3 || sorted(a) !== sorted(c) || sorted(b) !== '123' || sorted(d) !== '123') return;
  lastQR = q.text;
  lastQrRevision = q.revision;
  let html = '',
    cards = '';
  for (const [i, [codes, rings]] of [
    [a, b],
    [c, d],
  ].entries()) {
    const storage = [...codes].map((x) => b[a.indexOf(x)]).join(' ');
    const group = (part) => [...part].map((ch, j) => `<b class="c${codes[j]}">${ch}</b>`).join('');
    html += `<div class="big-row">${group(codes)}+${group(rings)}${i ? '' : '+'}</div>`;
    cards += `<div class="batch"><b>第 ${i + 1} 批　${[...codes].map((x) => colors[x]).join(' ')}</b>加工　${[...rings].join(' ')}<br>${i ? '码垛' : '暂存'}　${storage}</div>`;
  }
  for (const id of ['digits', 'big-code']) $(id).innerHTML = html;
  for (const id of ['batches', 'big-batches']) $(id).innerHTML = cards;
}

function diagnostics() {
  const s = data.state || {},
    d = data.diag || {},
    fmt = (x, k = 1, div = 1) => fix(x / div, k);
  const hz = (x) => fmt(x) + ' Hz';
  put('state', JSON.stringify(s, null, 2));
  put('diagRaw', JSON.stringify(d, null, 2));
  put('epoch', '代次 ' + (s.ops_epoch_id ?? '—'));
  list('opsData', [
    ['OPS 序号 / 时龄', `${s.ops_seq ?? '—'} / ${s.ops_age_ms ?? '—'} ms`],
    ['X / Y · mm', fmt(s.ekf_x_cmm, 2, 100) + ' / ' + fmt(s.ekf_y_cmm, 2, 100)],
    ['航向', fmt(s.ekf_yaw_mdeg, 3, 1000) + '°'],
    ['双轴倍率', fmt(s.scale_x_x10000, 4, 10000) + ' / ' + fmt(s.scale_y_x10000, 4, 10000)],
    ['零偏 53 / 52', `${d.ops_b53_mdps ?? '—'} / ${d.ops_b52_mdps ?? '—'} mdps`],
    ['Z / X 上限', fmt(d.z_max_cmm, 2, 100) + ' / ' + fmt(d.x_max_cmm, 2, 100) + ' mm'],
    ['旋转门槛', fmt(d.r_safe_z_cmm, 2, 100) + ' mm'],
  ]);
  list('faults', [
    ['安全故障', s.safety_fault_code],
    ['四轮在线 / 故障掩码', s.wheel_fault_mask?.toString(16)],
    ['转速 FL FR RR RL', ['fl', 'fr', 'rr', 'rl'].map((k) => fmt(s[k + '_rpm_x10'], 1, 10)).join(' / ')],
    ['Z / X / R 故障', axes.map((k) => s[k + '_fault'] ?? '—').join(' / ')],
    ['夹爪 / 托盘标志', `${s.grip_flags ?? '—'} / ${s.tray_flags ?? '—'}`],
    ['轨迹 / 错误', `${s.traj_state ?? '—'} / ${s.traj_err ?? '—'}`],
    ['CBF 边距', fmt(s.cbf_min_h_cmm, 2, 100) + ' mm'],
    ['通信', info.link_error || '待机'],
  ]);
  list(
    'cameraData',
    Object.values(info.cameras || {}).flatMap((c) => [
      [c.name === 'main' ? '主相机' : '扫码相机', c.error || (c.paused ? '已暂停' : hz(c.hz))],
      ['缓冲 / 订阅 / 编码', `${c.buffers} / ${c.viewers} / ${c.encoded}`],
      ['档位 / 时标', `${c.mode} / ${c.source}`],
      ['曝光 / 白平衡', `${c.exposure_locked ? '锁定' : '未锁'} / ${c.wb_locked ? '锁定' : '未锁'}`],
    ]),
  );
}
function render() {
  const m = data.mission || {},
    s = data.state || {},
    d = data.diag || {};
  const online = !!(data.connected && data.mission && performance.now() - stateTime < 1600);
  const uart = !!(s.received_ns && data.now_ns - s.received_ns < 200000000);
  put('net', !online ? '连接中断' : uart ? '已连接' : '等待底盘');
  $('net').classList.toggle('online', online && uart);
  put('run', '第 ' + (m.run_id ?? 0) + ' 局');
  put('phase', m.phase);
  put('activity', busy ? '正在执行操作…' : online ? m.detail : '等待比赛节点连接');
  if (wasRunning && !m.running) setTimeout(loadRuns, 350);
  wasRunning = !!m.running;
  const blocked = busy || !online || m.running;
  all('button[data-op],button[data-zone],#speed').forEach((n) => (n.disabled = !!blocked));
  if (changed) {
    all('button[data-zone],#speed').forEach(n => (n.disabled = true));
    if ((draftPending || draftRoute || (draftActive && !draftTimer)) &&
        (!online || m.running || m.route_revision !== editVersion)) {
      clearDraftPreview('草稿未保存 · 状态已变化，请重新编辑。');
      drawMap(true);
    }
  }
  $('applyRelease').disabled = !!blocked || !suggestion;
  $('flySwitch').disabled = !!blocked || changed || !route.route_revision;
  $('start').disabled = !!(
    blocked ||
    changed ||
    switching ||
    !uart ||
    !route.route_revision ||
    route.route_revision !== m.route_revision ||
    Math.abs(m.speed_scale * 100 - num('speed')) > 0.01
  );
  all('[data-zone]').forEach((n) => n.setAttribute('aria-pressed', String(m.zone) === n.dataset.zone));
  if (!switching && document.activeElement !== $('speed') && m.speed_scale)
    set('speed', Math.round(m.speed_scale * 100));
  put('speed-out', `速度 ${val('speed')}%`);
  const seconds = Math.max(0, m.elapsed_s || 0);
  const tenth = Math.floor(seconds * 10);
  put(
    'elapsed',
    String(Math.floor(tenth / 600)).padStart(2, '0') + ':' + ((tenth % 600) / 10).toFixed(1).padStart(4, '0'),
  );
  set('clock', seconds);
  put('px', m.pose_valid ? fix(m.x_mm) : '—');
  put('py', m.pose_valid ? fix(m.y_mm) : '—');
  put('pyaw', m.pose_valid ? fix((m.yaw_rad * 180) / Math.PI) : '—');
  taskCode(data.qr, m);
  const p = data.progress && data.progress.run_id === m.run_id ? data.progress : {};
  put('operation', p.operation || '等待抓取');
  put('count', `${p.completed || 0} / 24`);
  set('progress', p.completed || 0);
  if (view === 'race') {
    const drawKey = [
      m.pose_valid,
      m.zone,
      fix(m.x_mm),
      fix(m.y_mm),
      fix(m.yaw_rad, 3),
      leg,
      m.stage,
      m.running,
    ].join('/');
    if (drawKey !== lastDraw) {
      drawMap();
      all('#legs button').forEach((b, i) =>
        b.classList.toggle(
          'chosen',
          leg === i || (leg < 0 && m.running && route.legs?.[i]?.stage === m.stage),
        ),
      );
      lastDraw = drawKey;
    }
  }
  if (view === 'field' && !lastDraw) {
    drawMap(true);
    lastDraw = 'field';
  }
  if (view === 'arm') {
    put('takeupRead', uart && Number.isFinite(d.x_backlash_cmm) ?
      'R ' + fix(d.r_backlash_cdeg / 100, 2) + '° · X ' + fix(d.x_backlash_cmm / 100, 2) + ' mm' : '等待回读');
    put('safeRead', '回读 ' + (uart ? fix(d.r_safe_z_cmm / 100, 2) : '—') + ' mm');
    for (const k of axes)
      put(
        'live-' + k,
        k.toUpperCase() + ' ' + (uart ? fix(s[k === 'r' ? 'r_cdeg' : k + '_cmm'] / 100, 2) : '—'),
      );
    put(
      'axis-status',
      !uart ? '无反馈' : axes.every((k) => (s[k + '_stat'] & 191) === 18) ? '已回零并停稳' : '检查轴状态',
    );
    put('grip-read', uart ? String(s.grip_pos) + (s.grip_flags & 32 ? ' · 已夹稳' : '') : '—');
    put('tray-read', uart ? String(s.tray_pos) : '—');
  }
  if (performance.now() > nextDiag) {
    nextDiag = performance.now() + 250;
    if (view === 'diag') diagnostics();
    if (view === 'vision') {
      const c = info.cameras?.[stream];
      put('resolution', c ? '1920 × 1080' : '按需推流');
      put(
        'stream-info',
        c
          ? c.error || `${fix(c.hz)} fps　·　${c.source}　·　${c.exposure_locked ? '锁曝' : '曝光未锁定'}`
          : '关闭预览后停止编码',
      );
      list('observations', [
        ['三环', data.rings?.detail],
        ['物料', data.materials?.color_id.map((v) => colors[v]).join(' ')],
        ['转盘', data.turntable?.status],
        ['半径', fix(data.turntable?.radius_px, 2) + ' px'],
      ]);
    }
  }
}
function payload(op, key) {
  const teach = key.endsWith('!'),
    k = teach ? key.slice(0, -1) : key,
    view = val('view');
  const slot = num('trialSlot'),
    stage = val('dock'),
    ring = num('ring'),
    color = num('trialColor');
  const xy = (prefix) => ({ x: num(prefix + 'X'), r: num(prefix + 'R') });
  const dimensions = () => Object.fromEntries(['cols', 'rows', 'step'].map((v) => [v, num(v)]));
  switch (op) {
    case 'home':
      return { mechanical_zero: true };
    case 'move':
      return { axis: k, value: num('move-' + k) };
    case 'clear_fault':
      return { axis: k };
    case 'work_z':
      return { key: k, value: teach ? null : num(k) };
    case 'teach':
    case 'goto':
      return { view };
    case 'view': {
      const pose = { ...xy('pose'), z: num('poseZ') };
      if (view === 'place_view') pose.stack_z = val('stackZ') === '' ? null : num('stackZ');
      return { view, pose };
    }
    case 'limits': {
      const rows = {};
      for (const a of axes) rows[a] = Object.fromEntries(limits.map((v) => [v, num(a + '-' + v)]));
      rows.z.safe = num('safe');
      return { limits: rows };
    }
    case 'rotate':
      return { z: num('safe') };
    case 'torque':
      return { enable: Number(k) };
    case 'servo_midpoint':
      return { kind: k || 'grip' };
    case 'grip':
      return { mode: k === 'closed' ? 'close' : k };
    case 'grip_cal':
      return { point: k, value: teach ? null : num('grip' + k) };
    case 'tray':
      return { slot: Number(k) };
    case 'tray_cal':
      return { slot: Number(k), value: teach ? null : num('tray' + k) };
    case 'servo_tick':
      return { kind: k, value: num(k + 'Target') };
    case 'servo_speeds':
      return { kind: k, speed: num(k + 'Speed') };
    case 'flyby_qr':
      return { route_revision: route.route_revision, enabled: !route.flyby_qr };
    case 'backlash':
      return { r_backlash_deg: num('rBack'), x_backlash_mm: num('xBack'), unidirectional_approach: val('positive') === '1' };
    case 'measure_backlash':
      return { unidirectional_approach: val('positive') === '1' };
    case 'apply_release':
      if (!suggestion) throw new Error('请先完成回拍');
      return { token: suggestion.token };
    case 'ops_scale':
      return { scale_x: num('scale_x'), scale_y: num('scale_y'), mount_deg: num('mount_deg') };
    case 'field':
      if (editVersion !== route.route_revision) throw new Error('路线已经更新，请重新载入场地后再编辑');
      return { layout: copy(geometry()), route_revision: route.route_revision };
    case 'trim':
      return { ring: num('bindRing'), ...xy('trim') };
    case 'bind_ring':
      return { ring: num('bindRing') };
    case 'table_trim':
      return xy('table');
    case 'single_drop':
      return { color: num('dropColor'), ...xy('release') };
    case 'extrinsic':
      return { stage };
    case 'test_grab':
    case 'measure_release':
    case 'test_place':
      return { slot, stage, ring, color };
    case 'calibrate_three_ring_drop':
      return { slot, color };
    case 'test_pick':
      return { color: num('pickColor'), slot: num('pickSlot') };
    case 'calibrate_table':
      return { pitch_mm: num('pitch_mm') };
    case 'lens_capture':
    case 'lens_level':
      return dimensions();
    case 'calib_six':
    case 'calib_auto':
    case 'calib_rect':
      return { rect: ['rx', 'ry', 'rw', 'rh'].map(num), color: num('labColor') };
    case 'exposure':
      return { camera: k === 'qr' ? 'qr' : 'main', mode: k };
    case 'ops_zero':
    case 'ops_bias':
    case 'rls_reset':
    case 'reset':
    case 'fold':
    case 'tray_pose':
    case 'lens_clear':
    case 'lens_solve':
    case 'scan_rings':
    case 'rings':
    case 'fix':
    case 'fix_clear':
    case 'solve_ext':
    case 'stack_reference':
    case 'prepare':
    case 'preflight':
    case 'qr_scan':
      return {};
    default:
      throw new Error('未绑定操作');
  }
}
const warnings = {
  start: '核对启停区、车头方向、工作空间和托盘空载状态。体检通过后将自动清零 OPS 并立即行驶。',
  home: '确认已对准 R 机械零位，夹爪空载，三轴全行程无遮挡。将按 Z、X、R 顺序回零，并自动折叠、张开夹爪和归位托盘。',
  reset: '确认故障原因已排除，车辆已停稳。复机后请重新检查机械臂和电机反馈。',
  limits: '按页面输入更新三轴软限位、速度和旋转门槛，请核对机械行程。',
  rotate: '更新旋转安全高度。请确认该高度能让机械臂避开托盘和物料。',
  ops_zero: '确认车辆静止。清零后原有预览保留，场地坐标需重新绑定。',
  backlash: '将补偿参数写入下位机并核对诊断回读。请先停稳并清空夹爪。',
  measure_backlash: '即将往返移动 R ±4°、X ±4 mm。请确认三环全部可见，夹爪张开且运动范围安全。',
  measure_release: '将从托盘取料，试放后回到观测位拍照。必要时底盘会微动，请清空动作区域。',
  apply_release: '将使用最近一次回拍的建议更新对应环号的微调值。',
  ops_scale: '写入倍率和安装角。请复核已有外参。',
  ops_bias: '请保持静止，等待惯性测量完成。',
  rls_reset: '清除底盘学习量，请确认车辆静止。',
  single_drop: '请确认物料已夹稳。机械臂将下探至一层 Z，释放物料，再升降测量视差。',
  extrinsic: '确认车辆处在所选工位的名义停靠点，台面为空，周围留有直移和转向余量。将自动移车、旋转和伸臂。',
  test_grab: '核对停靠点、环号与空槽。将伸臂抓取物料，必要时底盘会微动。',
  test_place: '核对停靠点、环号与槽内物料。将从托盘取料放到目标环，必要时底盘会微动。',
  test_pick: '确认空爪和指定槽空置，按选定颜色从转盘试抓并送入托盘。',
  calibrate_three_ring_drop: '确认指定槽内有单颗物料。机械臂将连续完成六次落点采集与回收。',
  scan_rings: '将进行五个观测姿态的自动升降、摆动和伸缩。请确认手臂与三环区域净空。',
  lens_solve: '更新当前光学标定。后续需复核手眼和相机外参。',
  lens_level: '请确认机械臂处于三环观测位。更新后需复核手眼标定。',
  servo_midpoint: '将把当前舵机物理位置写入为 2048 硬件中位（写入舵机 EEPROM）。请先卸扭矩并手动把夹爪/托盘摆到行程中间位置；设完后请重新点击「取回读」标定闭合、中位和全开刻度。',
};
const motion = new Set([
  'move',
  'fold',
  'prepare',
  'servo_tick',
  'grip',
  'tray',
  'torque',
  'goto',
  'calibrate_table',
  'stack_reference',
  'clear_fault',
]);
function confirmAction(op, label, body) {
  if (!warnings[op] && !motion.has(op)) return Promise.resolve(true);
  put('ask-title', label);
  let notice = warnings[op] || '请确认手臂、夹爪及托盘的动作范围内无人且无遮挡。';
  if (op === 'start') notice = `启停区 0${body.zone}　速度 ${Math.round(body.speed_scale * 100)}%　` + notice;
  else if (op === 'rotate') notice += '　Z ≥ ' + body.z + ' mm';
  else if (op === 'move') notice += `　${body.axis.toUpperCase()} → ${body.value}`;
  else if (body.stage) notice += '　' + stages[body.stage];
  put('ask-text', notice);
  return new Promise((resolve) => {
    const dialog = $('ask');
    dialog.returnValue = '';
    dialog.oncancel = () => resolve(false);
    dialog.onclose = () => resolve(dialog.returnValue === 'yes');
    $('no').onclick = () => {
      resolve(false);
      dialog.close('no');
    };
    $('yes').onclick = () => {
      resolve(true);
      dialog.close('yes');
    };
    dialog.showModal();
  });
}

const pendingEdits = new Map();
function remember(e) {
  const t = e.target;
  if (!t.id || !t.closest('#arm,#vision,#hand,#diag') || t.type !== 'number') return;
  pendingEdits.set(t.id, t.value);
}
function acceptEdits(op, body) {
  const take = (...ids) => ids.forEach((k) => pendingEdits.delete(k));
  if (op === 'work_z') take(body.key);
  if (op === 'rotate' || op === 'limits') take('safe');
  if (op === 'limits') for (const a of axes) take(...limits.map((k) => a + '-' + k));
  if (op === 'view' || op === 'teach') take('poseZ', 'poseX', 'poseR', 'stackZ');
  if (op === 'tray_cal') take('tray' + body.slot);
  if (op === 'tray_pose') take('tray_work_z');
  if (op === 'grip_cal') take('grip' + body.point);
  if (op === 'servo_speeds') take(body.kind + 'Speed');
  if (['trim', 'apply_release'].includes(op)) take('trimX', 'trimR');
  if (['backlash', 'measure_backlash'].includes(op)) take('rBack', 'xBack');
  if (op === 'table_trim') take('tableX', 'tableR');
  if (op === 'ops_scale') take('scale_x', 'scale_y', 'mount_deg');
}
async function config(reload = false) {
  const number = ++seq;
  try {
    const doc = await api('config');
    if (number !== seq) return;
    info = doc;
    cfg = doc.config;
    if (reload) {
      configFields();
      for (const [k, v] of pendingEdits) set(k, v);
    } else {
      drawChecks();
      put('metrics', JSON.stringify(doc.metrics || {}, null, 2));
    }
    nextDiag = 0;
    render();
  } catch (e) {
    if (reload) message(e.message, true);
  }
}
async function execute(op, label, key = '') {
  if (busy) return;
  busy = true;
  render();
  try {
    const args =
      op === 'start'
        ? { zone: route.zone, speed_scale: route.speed_scale, route_revision: route.route_revision }
        : payload(op, key);
    if (!(await confirmAction(op, label, args))) return;
    if (op === 'start' && changed) throw Error('请先保存或撤销场地编辑');
    if (op === 'start') showCam('');
    if (['test_place', 'test_grab', 'measure_release', 'start', 'trim'].includes(op)) {
      suggestion = null;
      $('releaseResult').replaceChildren();
    }
    const result =
      op === 'start'
        ? await api('mission/start', args)
        : op === 'qr_scan'
          ? await api('qr/scan', {})
          : await api('command', { op, ...args });
    const failed = op === 'preflight' && !result.data?.ok;
    log(label, result.data ?? result, failed);
    message(failed ? '体检未通过，请查看各项原因' : result.message || label + '完成', failed);
    acceptEdits(op, args);
    if (op === 'field' || op === 'flyby_qr') await loadRoute(true);
    if (op === 'measure_release') {
      suggestion = result.data;
      const r = suggestion;
      list('releaseResult', [
        ['第 ' + r.ring + ' 环 · 偏心', fix(r.offset_mm, 2) + ' mm'],
        ['车体 Δx / Δy', fix(r.dx_mm, 2) + ' / ' + fix(r.dy_mm, 2) + ' mm'],
        ['建议增量 ΔX / ΔR', fix(r.delta_x_mm, 2) + ' mm / ' + fix(r.delta_r_deg, 2) + '°'],
        ['应用后 X / R', fix(r.suggested.dx_mm, 2) + ' mm / ' + fix(r.suggested.dr_deg, 2) + '°'],
      ]);
    }
    if (op === 'apply_release') {
      set('bindRing', suggestion.ring);
      put('releaseResult', '已更新第 ' + suggestion.ring + ' 环。请再试放一颗复核。');
      suggestion = null;
    }
    if (op === 'backlash' || op === 'measure_backlash') {
      const t = result.data;
      put('takeupResult', '已回读 R ' + fix(t.r_backlash_cdeg / 100, 2) + '°、X ' +
        fix(t.x_backlash_cmm / 100, 2) + ' mm' + (t.after ? '。复测回差 ' +
        fix(t.after.r.gap, 2) + '° / ' + fix(t.after.x.gap, 2) + ' mm' : ''));
    }
    if (op !== 'start') await config(true);
    if (op === 'preflight') $('checks').scrollIntoView({ block: 'nearest' });
  } catch (e) {
    message(label + ' · ' + e.message, true);
    log(label, e.message, true);
  } finally {
    busy = false;
    render();
  }
}
async function select(zone) {
  if (busy || switching) return;
  switching = true;
  busy = true;
  render();
  try {
    const r = await api('zone', { zone, speed_scale: num('speed') / 100 });
    await loadRoute();
    message(r.message);
  } catch (e) {
    message(e.message, true);
  } finally {
    switching = false;
    busy = false;
    $('speed').blur();
    render();
  }
}
async function stop() {
  for (const id of ['ask', 'full']) if ($(id).open) $(id).close('stop');
  try {
    const r = await api('stop', {});
    log('急停', r);
    message(r.message, true);
  } catch (e) {
    message('急停未确认，请立即使用现场停机措施。' + e.message, true);
  }
}
function reviewRun() {
  const match = runList[Number(val('runChoice'))];
  const el = $('runRows');
  el.replaceChildren();
  $('runSelect').hidden = !match;
  $('runImage').hidden = true;
  $('runImage').removeAttribute('href');
  if (!match) {
    put('slowStage', '暂无比赛记录');
    put('runInfo', '比赛结束后可在此查看最近 30 局的分段用时和视觉残差。');
    return;
  }
  const time = match.totals;
  put('slowStage', fix(time.total_s, 2) + ' s · 最慢工位 ' + (stages[match.slowest] || '—'));
  put('runInfo', (match.detail || '') + '　重叠 ' + fix(time.overlap_s, 2) + ' s · 其余 ' + fix(time.other_s, 2) + ' s');
  if (match.jpeg && /^[0-9]{1,21}$/.test(match.id)) {
    $('runImage').href = '/api/runs/' + match.id + '/last.jpg';
    $('runImage').hidden = false;
  }
  const peak = Math.max(.001, ...match.stages.map((s) => s.total_s));
  for (const stage of match.stages) {
    const row = document.createElement('details');
    const head = document.createElement('summary');
    const name = document.createElement('b');
    name.textContent = stages[stage.stage] || stage.stage;
    const bar = document.createElement('progress');
    bar.max = peak;
    bar.value = stage.total_s;
    const amount = document.createElement('span');
    amount.textContent = fix(stage.total_s, 2) + ' s';
    head.append(name, bar, amount);
    row.append(head);
    if (stage.stage === match.slowest) row.open = true;
    const detail = document.createElement('div');
    detail.className = 'runMetrics';
    const metrics = [['行驶', 'drive'], ['机械臂', 'axes'], ['等待', 'wait'], ['夹爪', 'grip'], ['重叠', 'overlap'], ['其他', 'other']];
    for (const [label, key] of metrics) {
      const field = document.createElement('span');
      field.textContent = label + ' ' + fix(stage[key + '_s'], 2) + ' s';
      detail.append(field);
    }
    row.append(detail);
    const note = (line) => {
      const p = document.createElement('p');
      p.textContent = line;
      row.append(p);
    };
    if (stage.windows || stage.onsets) note('停顿窗 ' + stage.windows + ' 次 · 下降中重启 ' + stage.onsets + ' 次');
    for (const v of stage.vision || []) {
      note((v.occluded ? '遮挡 · ' : '') + '圆心 RMS ' + fix(v.rms_px, 3) + ' px · 抖动 ' + fix(v.std_px, 3) + ' px' +
        (Number.isFinite(v.max_mm) ? ' · 最大配准误差 ' + fix(v.max_mm, 2) + ' mm' : ''));
      if (v.ring_offset_mm?.length) {
        const label = v.reference === 'before_drop' ? '加工回观' : '暂存底料';
        note(label + ' · ' + v.ring_offset_mm.map((n, i) => Number.isFinite(n)
          ? (i + 1) + ' 环偏心 ' + fix(n, 2) + ' mm' : (i + 1) + ' 环遮挡，未实测').join('　'));
      } else if (v.ring_fit_mm?.length) {
        note('配准残差 · ' + v.ring_fit_mm.map((n, i) => Number.isFinite(n)
          ? (i + 1) + ' 环 ' + fix(n, 2) + ' mm' : (i + 1) + ' 环遮挡，未实测').join('　'));
      }
    }
    for (const q of stage.ops || []) note('OPS 修正 ' + fix(q.dx_mm, 2) + ' / ' + fix(q.dy_mm, 2) + ' mm · ' + fix(q.dyaw_deg, 2) + '°');
    el.append(row);
  }
}

async function loadRuns() {
  try {
    const data = await api('runs');
    runList = data.runs || [];
    $('runChoice').replaceChildren(...runList.map((r, i) => new Option(
      (r.run_id ? '第 ' + r.run_id + ' 局' : '发车前') + ' · ' +
      ({ finished: '完成', aborted: '中止', running: '阶段记录' }[r.status] || '未完成') + ' · ' +
      new Date(r.started_utc).toLocaleString('zh-CN'), i)));
    reviewRun();
    if (data.record_error) put('runInfo', '记录异常 · ' + data.record_error);
  } catch (e) {
    put('slowStage', '暂时无法读取复盘');
    put('runInfo', e.message);
  }
}

function listen() {
  $('runChoice').onchange = reviewRun;
  $('refreshRuns').onclick = loadRuns;
  loadRuns();
  all('[data-op]').forEach((n) => (n.onclick = () => execute(n.dataset.op, n.textContent, n.dataset.key)));
  all('[data-go]').forEach((n) => (n.onclick = () => (location.hash = n.dataset.go)));
  all('[data-zone]').forEach((n) => (n.onclick = () => select(Number(n.dataset.zone))));
  all('[data-cam]').forEach(
    (n) =>
      (n.onclick = () => {
        showCam(n.dataset.cam);
        config();
      }),
  );
  window.addEventListener('hashchange', changeView);
  document.addEventListener('input', remember);
  $('view').onchange = () => {
    acceptEdits('view');
    poseFields();
  };
  $('bindRing').onchange = () => {
    acceptEdits('trim');
    trimFields();
  };
  $('speed').oninput = () => put('speed-out', `速度 ${val('speed')}%`);
  $('speed').onchange = () => select(data.mission?.zone || 1);
  $('refresh').onclick = () => {
    pendingEdits.clear();
    config(true);
    loadRoute();
  };
  $('digits').onclick = () => {
    if (lastQR) $('full').showModal();
  };
  $('close-code').onclick = () => $('full').close();
  $('start').onclick = () => execute('start', '开始比赛');
  for (const id of ['stop', 'stopAsk', 'stopCode']) $(id).onclick = stop;
  $('new').onclick = () => loadObstacle(-1);
  $('shape').onchange = shapeFields;
  $('apply').onclick = () => {
    try {
      editObstacle();
    } catch (e) {
      message(e.message, true);
    }
  };
  $('remove').onclick = () => {
    if (selected >= 0) {
      draft.obstacles.splice(selected, 1);
      markDraft();
      loadObstacle(-1);
    }
  };
  $('revert').onclick = () => loadRoute(true);
  for (const id of ['docks', 'objects'])
    $(id).oninput = () => {
      try { geometry(); } catch {}
      markDraft();
    };
  pointer($('editor'), (a, b, start) => {
    if (!draft) return;
    const x = Math.round((b[0] * 980 - 34) / 0.38),
      y = Math.round((946 - b[1] * 980) / 0.38);
    if (Math.min(x, y) < 0 || Math.max(x, y) > 2400) return;
    if (start) {
      const index = draft.obstacles.findIndex((o) =>
        o.shape === 'circle'
          ? Math.hypot(x - o.x_mm, y - o.y_mm) <= Math.max(o.diameter_mm / 2, 35)
          : Math.abs(x - o.x_mm) <= o.width_mm / 2 && Math.abs(y - o.y_mm) <= o.height_mm / 2,
      );
      if (index >= 0) {
        loadObstacle(index);
        return;
      }
      if (selected >= 0) loadObstacle(-1);
    }
    set('x_mm', x);
    set('y_mm', y);
    try {
      editObstacle();
    } catch (e) {
      message(e.message, true);
    }
  });
  pointer($('roi'), (a, b, start) => {
    if (start) return;
    for (const [i, k, w, span] of [
      [0, 'rx', 'rw', 1920],
      [1, 'ry', 'rh', 1080],
    ]) {
      const low = Math.round(Math.min(a[i], b[i]) * span);
      set(k, low);
      set(w, Math.round(Math.max(a[i], b[i]) * span) - low);
    }
    drawRect();
  });
  $('rectangle').oninput = drawRect;
  $('preview').onerror = () => {
    if (stream) put('stream-info', '相机流已断开，重新点选相机可重试');
  };
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) showCam('');
  });
}
function connect() {
  const feed = new EventSource('/api/live');
  let previous = '',
    running = false;
  feed.onmessage = (e) => {
    const value = JSON.parse(e.data);
    if (!value.mission) return;
    data = value;
    stateTime = performance.now();
    if (previous !== value.mission.route_revision) {
      previous = value.mission.route_revision;
      loadRoute();
    }
    if (running !== value.mission.running) {
      running = value.mission.running;
      if (running) {
        showCam('');
        leg = -1;
      }
      config();
    }
    render();
  };
  feed.onerror = () => {
    data.connected = false;
    render();
  };
  setInterval(() => {
    if (!document.hidden && performance.now() - stateTime > 1450) render();
  }, 700);
  setInterval(() => {
    if (!document.hidden && !busy && ['vision', 'diag'].includes(view)) config();
  }, 1700);
}
build();
listen();
changeView();
config(true);
loadRoute();
connect();
