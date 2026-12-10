"""R1 competition screen: map, route preview, explicit start, then QR result."""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
import tkinter as tk
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from queue import Empty, Queue
from urllib.error import HTTPError, URLError

SRC = Path(__file__).resolve().parents[1]
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from nav import nav_wire as W  # noqa: E402
from nav.nav_map import Field  # noqa: E402
from nav.nav_mission import COLORS, parse_task, plan_competition  # noqa: E402
from .field_map import draw_field, draw_vehicle

BG = '#071018'
PANEL = '#101d2d'
PANEL_2 = '#182940'
TEXT = '#eaf4ff'
DIM = '#8aa2b7'
CYAN = '#18c5d8'
BLUE = '#278cff'
GREEN = '#30d27f'
AMBER = '#ffbf3f'
RED = '#ff5b62'
WHITE = '#ffffff'
PLAN_SPEED_MM_S = 150
ACTIVE_PHASES = ('connecting', 'align', 'upload', 'starting', 'running')


@dataclass(frozen=True)
class RoutePoint:
    x: float
    y: float
    yaw: float
    speed: int
    stop: bool


@dataclass(frozen=True)
class RouteCheckpoint:
    name: str
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class PlanView:
    points: tuple[RoutePoint, ...]
    checkpoints: tuple[RouteCheckpoint, ...]
    distance_mm: float
    zone: int
    revision: int


def plan_for_zone(zone: int):
    """Plan only; no serial communication occurs here."""
    field = Field()
    mission = plan_competition(field, zone, speed=PLAN_SPEED_MM_S)
    if len(mission.route.points) > W.MAX_POINTS:
        raise ValueError(f'路线点数 {len(mission.route.points)} 超过下位机上限')
    if any(point.speed > PLAN_SPEED_MM_S for point in mission.route.points):
        raise ValueError('规划路线速度超过下位机上限')
    return field, mission


def plan_view_from_document(document) -> PlanView:
    points = tuple(
        RoutePoint(float(p['x']), float(p['y']), float(p['yaw']),
                   int(p.get('speed', 0)), bool(p.get('stop')))
        for p in document.get('points', [])
    )
    checkpoints = tuple(
        RouteCheckpoint(str(p.get('name', '')), float(p['x']),
                        float(p['y']), float(p.get('yaw', 0)))
        for p in document.get('checkpoints', [])
    )
    if not points:
        raise ValueError('后端返回的路线为空')
    return PlanView(points, checkpoints, float(document.get('distance_mm', 0)),
                    int(document['zone']), int(document.get('revision', 0)))


def load_field_document():
    relative = Path('ros2_ws/src/r1_navigation/maps/competition_field.json')
    for path in (Path.home() / relative, SRC.parent.parent / relative):
        if path.is_file():
            return json.loads(path.read_text(encoding='utf-8'))
    return None


def request_json(base, path, payload=None, timeout=3.0):
    data = None if payload is None else json.dumps(
        payload, ensure_ascii=False).encode('utf-8')
    request = urllib.request.Request(
        base.rstrip('/') + path, data=data,
        headers={'Content-Type': 'application/json'},
        method='GET' if payload is None else 'POST')
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            body = json.loads(response.read().decode('utf-8', 'replace'))
    except HTTPError as exc:
        try:
            body = json.loads(exc.read().decode('utf-8', 'replace'))
        except Exception:
            body = {'error': str(exc)}
        raise RuntimeError(body.get('error') or str(exc)) from exc
    except URLError as exc:
        raise RuntimeError(f'无法连接 R1 运行服务：{exc.reason}') from exc
    if isinstance(body, dict) and body.get('ok') is False:
        raise RuntimeError(body.get('error') or '运行服务返回失败')
    return body


def plan_from_runtime(api_url, zone: int) -> PlanView:
    # Nav2 may need several seconds for a multi-stop SMAC route on the R1.
    # The old three-second browser timeout reported a false failure while
    # the mission node was still computing an otherwise valid route.
    response = request_json(
        api_url, '/api/screen/plan', {'zone': zone}, timeout=46.0)
    return plan_view_from_document(response.get('plan') or {})


def decompose_task(text: str):
    batches = parse_task(text)
    out = []
    for batch_index, items in enumerate(batches, start=1):
        rows = [
            {
                'color_id': int(color),
                'color': COLORS[int(color) - 1],
                'ring': int(ring),
            }
            for color, ring in items
        ]
        out.append({'batch': batch_index, 'items': rows})
    return out


class ScreenHMI:
    def __init__(self, root: tk.Tk, *, port: str, baud: int,
                 vision_url: str, api_url: str, demo: bool = False):
        self.root = root
        self.port = port
        self.baud = baud
        self.vision_url = vision_url.rstrip('/')
        self.api_url = api_url.rstrip('/')
        self.demo = demo
        self.map_test_mode = False
        self.zone: int | None = None
        self.plan = None
        self.field = load_field_document()
        self.plan_pending = False
        self.start_pending = False
        self.action_error = ''
        self.runtime_state = {}
        self.runtime_online = False
        self.mission_phase = 'idle'
        self.route_id = 0
        self.last_pose = None
        self.qr_result = None
        self.qr_shown = False
        self._closed = False
        self._executor = ThreadPoolExecutor(max_workers=1,
                                            thread_name_prefix='screen-plan')
        self._plan_queue = Queue()
        self._start_queue = Queue()
        self._state_queue = Queue(maxsize=4)
        self._state_stop = threading.Event()
        self._state_thread = threading.Thread(
            target=self._poll_runtime_loop,
            name='screen-state',
            daemon=True,
        )

        root.title('智能搬运 · 比赛主屏')
        root.configure(bg=BG)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self._build()
        self._show_map()
        self._refresh_controls()
        if not self.demo:
            self._state_thread.start()
        self._poll()

    # ── layout ────────────────────────────────────────────────────────────────
    def _build(self):
        head = tk.Frame(self.root, bg=PANEL, height=56)
        head.pack(fill='x')
        head.pack_propagate(False)
        tk.Label(head, text='R1  /  智能搬运', bg=PANEL, fg=TEXT,
                 font=('Noto Sans CJK SC', 17, 'bold')).pack(
                     side='left', padx=(20, 12))
        tk.Label(head, text='初赛路线', bg=PANEL, fg=DIM,
                 font=('Noto Sans CJK SC', 10)).pack(side='left')
        self.clock = tk.Label(head, text='', bg=PANEL, fg=DIM,
                              font=('Consolas', 13))
        self.clock.pack(side='right', padx=24)
        self.task_button = tk.Button(
            head, text='查看任务码', command=lambda: self._show_qr(self.qr_result),
            bg=PANEL_2, fg=TEXT, activebackground='#263e77', activeforeground=WHITE,
            font=('Noto Sans CJK SC', 10), relief='flat', padx=9, state='disabled')
        self.task_button.pack(side='right')

        self.body = tk.Frame(self.root, bg=BG)
        self.body.pack(fill='both', expand=True)

        self.map_page = tk.Frame(self.body, bg=BG)
        self.qr_page = tk.Frame(self.body, bg=BG)

        self.map_page.columnconfigure(0, weight=1)
        self.map_page.columnconfigure(1, weight=0)
        self.map_page.rowconfigure(0, weight=1)

        canvas_wrap = tk.Frame(self.map_page, bg='#f7f9fc')
        canvas_wrap.grid(row=0, column=0, sticky='nsew', padx=(14, 7), pady=12)
        map_header = tk.Frame(canvas_wrap, bg='#f7f9fc')
        map_header.pack(fill='x', padx=15, pady=(9, 6))
        tk.Label(map_header, text='初赛场地', bg='#f7f9fc', fg='#172841',
                 font=('Noto Sans CJK SC', 14, 'bold')).pack(side='left')
        tk.Label(map_header, text='2,400 × 2,400 mm', bg='#f7f9fc', fg='#53647a',
                 font=('DejaVu Sans Mono', 9)).pack(side='right')
        self.canvas = tk.Canvas(
            canvas_wrap, bg='#edf2f8', highlightthickness=0, width=200, height=200)
        self.canvas.pack(fill='both', expand=True, padx=9)
        self.canvas.bind('<Configure>', lambda _e: self._draw_map())
        legend = tk.Frame(canvas_wrap, bg='#f7f9fc')
        legend.pack(pady=5)
        for color, name in (
            ('#dbe2ec', '车道'), ('#f9eabd', '禁行区'), ('#b9cdf9', '启停区'),
            ('#f6dabc', '转盘'), ('#274fc4', '预览路线'),
        ):
            tk.Label(legend, bg=color, width=1, height=1).pack(side='left', padx=(7, 3))
            tk.Label(legend, bg='#f7f9fc', fg='#4e6078', text=name,
                     font=('Noto Sans CJK SC', 9)).pack(side='left')

        side = tk.Frame(self.map_page, bg=PANEL, width=302)
        side.grid(row=0, column=1, sticky='ns', padx=(7, 14), pady=12)
        side.pack_propagate(False)

        tk.Label(side, text='01  /  路线预览', bg=PANEL, fg='#a2c1ff',
                 font=('Noto Sans CJK SC', 10, 'bold')).pack(
                     anchor='w', padx=16, pady=(12, 3))
        tk.Label(side, text='选择启停区', bg=PANEL, fg=TEXT,
                 font=('Noto Sans CJK SC', 16, 'bold')).pack(anchor='w', padx=16)
        self.zone_var = tk.StringVar(value='')
        zones = tk.Frame(side, bg=PANEL)
        zones.pack(fill='x', padx=16, pady=(7, 8))
        self.zone_buttons = []
        for zone, text in ((2, '02  左下'), (1, '01  右下')):
            rb = tk.Radiobutton(
                zones, text=text, value=str(zone), variable=self.zone_var,
                command=self._zone_changed, bg=PANEL_2, fg=TEXT,
                activebackground='#263e77', activeforeground=WHITE,
                selectcolor='#263e77', font=('Noto Sans CJK SC', 11, 'bold'),
                indicatoron=False, relief='flat', bd=0, padx=10, pady=7,
                cursor='hand2')
            rb.pack(side='left', fill='x', expand=True, padx=(0, 4))
            self.zone_buttons.append(rb)

        self.plan_title = tk.Label(
            side, text='尚未规划', bg=PANEL, fg=TEXT,
            font=('Noto Sans CJK SC', 12, 'bold'), anchor='w')
        self.plan_title.pack(fill='x', padx=16, pady=(2, 2))
        self.plan_detail = tk.Label(
            side, text='未连接 OPS 也可预览，不会启动车辆。',
            bg=PANEL, fg=DIM, font=('Noto Sans CJK SC', 9),
            anchor='w', justify='left', wraplength=265)
        self.plan_detail.pack(fill='x', padx=16)

        tk.Frame(side, bg='#2a4057', height=1).pack(fill='x', padx=16, pady=11)
        tk.Label(side, text='02  /  实车执行', bg=PANEL, fg='#a2c1ff',
                 font=('Noto Sans CJK SC', 10, 'bold')).pack(anchor='w', padx=16)
        self.pose_status = tk.Label(
            side, text='OPS · 未就绪', bg=PANEL, fg=DIM,
            font=('Noto Sans CJK SC', 10), anchor='w')
        self.pose_status.pack(fill='x', padx=16, pady=(5, 2))
        self.route_status = tk.Label(
            side, text='下位机 · 等待状态', bg=PANEL, fg=DIM,
            font=('Noto Sans CJK SC', 10), anchor='w')
        self.route_status.pack(fill='x', padx=16)

        self.start_button = tk.Button(
            side, text='开始实车', command=self._start_competition,
            bg=PANEL_2, fg=WHITE, activebackground='#4169d2',
            activeforeground=WHITE, disabledforeground='#9fb1cc',
            font=('Noto Sans CJK SC', 13, 'bold'), relief='flat',
            bd=0, pady=8, cursor='hand2', state='disabled')
        self.start_button.pack(fill='x', padx=16, pady=(9, 7))

        self.status_label = tk.Label(
            side, text='运行需要有效定位及下位机应答。', bg=PANEL, fg=DIM,
            font=('Noto Sans CJK SC', 9), anchor='w', justify='left',
            wraplength=265)
        self.status_label.pack(fill='x', padx=16)

        self._build_qr_page()

    def _build_qr_page(self):
        self.qr_page.rowconfigure(1, weight=1)
        self.qr_page.columnconfigure(0, weight=1)
        head = tk.Frame(self.qr_page, bg=PANEL, height=78)
        head.grid(row=0, column=0, sticky='ew')
        head.pack_propagate(False)
        tk.Label(head, text='二维码识别完成', bg=PANEL, fg=TEXT,
                 font=('Microsoft YaHei UI', 22, 'bold')).pack(
                     side='left', padx=28)
        self.qr_meta = tk.Label(head, text='', bg=PANEL, fg=DIM,
                                font=('Microsoft YaHei UI', 11))
        self.qr_meta.pack(side='right', padx=28)
        tk.Button(
            head, text='返回路线', command=self._show_map, bg=PANEL_2, fg=TEXT,
            activebackground='#263e77', activeforeground=WHITE,
            font=('Noto Sans CJK SC', 11), relief='flat', padx=12,
        ).pack(side='right')

        content = tk.Frame(self.qr_page, bg=BG)
        content.grid(row=1, column=0, sticky='nsew', padx=28, pady=22)
        content.columnconfigure(0, weight=1)
        content.columnconfigure(1, weight=1)
        content.rowconfigure(1, weight=1)

        code_card = tk.Frame(content, bg=PANEL, highlightthickness=1,
                             highlightbackground='#24475d')
        code_card.grid(row=0, column=0, columnspan=2, sticky='ew',
                       pady=(0, 18))
        tk.Label(code_card, text='任务码', bg=PANEL, fg=DIM,
                 font=('Microsoft YaHei UI', 12)).pack(pady=(18, 2))
        self.qr_code = tk.Label(code_card, text='--', bg=PANEL, fg=CYAN,
                                font=('Consolas', 38, 'bold'))
        self.qr_code.pack(pady=(2, 20))

        self.batch_cards = []
        for batch, col in ((1, 0), (2, 1)):
            card = tk.Frame(content, bg=PANEL, highlightthickness=1,
                            highlightbackground='#24475d')
            card.grid(row=1, column=col, sticky='nsew',
                      padx=((0, 9) if col == 0 else (9, 0)))
            tk.Label(card, text=f'第 {batch} 批任务', bg=PANEL, fg=TEXT,
                     font=('Microsoft YaHei UI', 18, 'bold')).pack(
                         anchor='w', padx=22, pady=(20, 12))
            rows = tk.Frame(card, bg=PANEL)
            rows.pack(fill='both', expand=True, padx=22, pady=(0, 20))
            self.batch_cards.append((card, rows))
        self.qr_footer = tk.Label(
            content, text='车辆任务继续执行', bg=BG, fg=DIM,
            font=('Microsoft YaHei UI', 11), anchor='w')
        self.qr_footer.grid(row=2, column=0, columnspan=2, sticky='ew',
                            pady=(16, 0))

    # ── pages ────────────────────────────────────────────────────────────────
    def _show_map(self):
        self.qr_page.pack_forget()
        self.map_page.pack(fill='both', expand=True)

    def _show_qr(self, data):
        if not data:
            return
        self.qr_result = dict(data)
        task = str(data.get('task') or '').strip()
        if not task:
            return
        try:
            batches = decompose_task(task)
        except Exception:
            batches = []
        self.qr_code.configure(text=task)
        self.task_button.configure(state='normal')
        age = data.get('age_s')
        try:
            age_text = f'{float(age):.1f} 秒前识别'
        except Exception:
            age_text = '刚刚识别'
        self.qr_meta.configure(text=age_text)
        for _card, rows in self.batch_cards:
            for child in rows.winfo_children():
                child.destroy()
        for out in batches:
            _card, rows = self.batch_cards[out['batch'] - 1]
            for index, item in enumerate(out['items'], start=1):
                line = tk.Frame(rows, bg=PANEL_2)
                line.pack(fill='x', pady=5)
                tk.Label(line, text=f'{index}', bg=CYAN, fg='#021116',
                         font=('Consolas', 14, 'bold'), width=3).pack(
                             side='left', padx=8, pady=8)
                tk.Label(line, text=item['color'], bg=PANEL_2, fg=TEXT,
                         font=('Microsoft YaHei UI', 15, 'bold')).pack(
                             side='left', padx=14)
                tk.Label(line, text=f"放置 {item['ring']} 号圆环",
                         bg=PANEL_2, fg=AMBER,
                         font=('Microsoft YaHei UI', 14)).pack(
                             side='right', padx=14)
        self.map_page.pack_forget()
        self.qr_page.pack(fill='both', expand=True)
        self.qr_shown = True

    # ── planning ─────────────────────────────────────────────────────────────
    def _zone_changed(self):
        value = self.zone_var.get()
        if not value or self.plan_pending or self.start_pending or \
                self.mission_phase in ACTIVE_PHASES:
            self.zone_var.set(str(self.zone or ''))
            return
        zone = int(value)
        self.zone = zone
        self.plan = None
        self.qr_result = None
        self.qr_shown = False
        self.task_button.configure(state='disabled')
        self.action_error = ''
        self.plan_pending = True
        self._refresh_controls()
        self._draw_map()
        future = self._executor.submit(self._plan_task, zone)
        future.add_done_callback(self._plan_queue.put)

    def _plan_task(self, zone):
        if self.demo:
            _, mission = plan_for_zone(zone)
            return plan_view_from_document({
                'zone': zone,
                'points': [
                    {'x': p.pose.x, 'y': p.pose.y, 'yaw': p.pose.yaw,
                     'speed': p.speed, 'stop': p.stop}
                    for p in mission.route.points
                ],
                'checkpoints': [
                    {'name': c.name, 'x': c.pose.x, 'y': c.pose.y,
                     'yaw': c.pose.yaw}
                    for c in mission.checkpoints
                ],
                'distance_mm': mission.route.distance,
            })
        return plan_from_runtime(self.api_url, zone)

    def _plan_done(self, future):
        self.plan_pending = False
        try:
            self.plan = future.result()
            self.zone = self.plan.zone
        except Exception as exc:
            self.action_error = str(exc)
        self._refresh_controls()
        self._draw_map()

    # ── mission ──────────────────────────────────────────────────────────────
    def _start_competition(self):
        if not self._can_start():
            return
        self.action_error = ''
        if self.demo:
            self.mission_phase = 'running'
            self._refresh_controls()
            return
        self.start_pending = True
        self._refresh_controls()
        future = self._executor.submit(
            request_json, self.api_url, '/api/screen/start',
            {'zone': self.plan.zone, 'revision': self.plan.revision}, 16.0)
        future.add_done_callback(self._start_queue.put)

    def _start_done(self, future):
        self.start_pending = False
        try:
            result = future.result()
            self.route_id = int(result.get('route_id') or 0)
            self.mission_phase = 'connecting'
        except Exception as exc:
            self.action_error = str(exc)
        self._refresh_controls()

    def _can_start(self):
        if (not self.plan or self.plan_pending or self.start_pending or
                self.mission_phase in (*ACTIVE_PHASES, 'done')):
            return False
        if self.demo:
            return True
        remote_plan = self.runtime_state.get('plan') or {}
        return (self.runtime_online and self.runtime_state.get('execution_ready')
                and remote_plan.get('available')
                and remote_plan.get('revision') == self.plan.revision
                and remote_plan.get('zone') == self.plan.zone)

    def _refresh_controls(self):
        active = self.start_pending or self.mission_phase in ACTIVE_PHASES
        for button in self.zone_buttons:
            button.configure(state='disabled' if active or self.plan_pending else 'normal')
        if self.plan_pending:
            title, detail = f'正在规划启停区 {self.zone}…', '按地图计算，不启动车辆。'
        elif self.plan:
            title = f'启停区 {self.plan.zone} · 预览就绪'
            detail = (f'{self.plan.distance_mm/1000:.2f} m  ·  {len(self.plan.points)} 点  ·  '
                      f'{len(self.plan.checkpoints)} 个停靠点')
        else:
            title, detail = '尚未规划', '未连接 OPS 也可预览，不会启动车辆。'
        self.plan_title.configure(text=title, fg=GREEN if self.plan else TEXT)
        self.plan_detail.configure(text=detail)

        state = self.runtime_state
        status = state.get('status') or {}
        if self.last_pose:
            x, y, yaw = self.last_pose
            self.pose_status.configure(text=f'OPS · X {x:.0f}  Y {y:.0f}  {yaw:.1f}°', fg=GREEN)
        elif status.get('pose_valid'):
            self.pose_status.configure(text='OPS · 定位有效，尚未对齐赛场', fg=GREEN)
        else:
            self.pose_status.configure(text='OPS · 未就绪', fg=DIM)
        if self.mission_phase == 'running':
            link = f"任务进度 · {status.get('index', 0)}/{status.get('count', 0)}"
        else:
            link = '下位机 · 电机就绪' if status.get('motor_ready') else '下位机 · 未就绪'
        self.route_status.configure(text=link)
        ready = bool(self._can_start())
        if self.mission_phase == 'done':
            button_text = '路线执行完成'
        elif self.mission_phase == 'running':
            button_text = '模拟运行中' if self.demo else '实车运行中'
        elif active:
            button_text = '正在启动…'
        else:
            button_text = '播放预览' if self.demo else '开始实车'
        self.start_button.configure(text=button_text, state='normal' if ready else 'disabled',
                                    bg='#2854bd' if ready else PANEL_2)
        if self.action_error or state.get('error'):
            hint, color = self.action_error or state['error'], '#ffbdbd'
        elif active:
            hint, color = 'Nav2 正在逐站执行。', DIM
        elif ready:
            hint, color = '预览就绪。' if self.demo else '设备就绪，确认车位已对齐后启动。', GREEN
        elif self.demo:
            hint, color = '演示模式不会启动车辆。', DIM
        elif not self.runtime_online:
            hint, color = '等待 R1 规划服务；不会启动车辆。', AMBER
        else:
            hint = state.get('execution_blocker') or '请先选择启停区。'
            color = AMBER
        self.status_label.configure(text=hint, fg=color)

    # ── status / QR ──────────────────────────────────────────────────────────
    def _qr_arrived(self, data):
        if self.mission_phase not in ('running', 'starting', 'done') and not self.demo:
            return
        self._show_qr(data)

    def _poll(self):
        if self._closed:
            return
        self.clock.configure(text=time.strftime('%H:%M:%S'))
        while True:
            try:
                future = self._plan_queue.get_nowait()
            except Empty:
                break
            self._plan_done(future)
        while True:
            try:
                future = self._start_queue.get_nowait()
            except Empty:
                break
            self._start_done(future)
        newest = None
        while True:
            try:
                newest = self._state_queue.get_nowait()
            except Empty:
                break
        if newest is not None and not self.demo:
            state, error = newest
            if state is not None:
                self.runtime_online = True
                self.runtime_state = state
                self._apply_runtime_state(state)
            elif error:
                self.runtime_online = False
                self.runtime_state = {}
                self.last_pose = None
                self._draw_live_pose()
                self._refresh_controls()
        self.root.after(120, self._poll)

    def _poll_runtime_loop(self):
        """Read network state off the Tk thread.

        A missing or slow network must never stop the HDMI display from
        repainting. Only the newest sample is kept, so a slow request cannot
        build an unbounded backlog.
        """
        while not self._state_stop.wait(0.20):
            try:
                state = request_json(
                    self.api_url, '/api/state', timeout=1.2)
                summary = state.get('plan') or {}
                if self.field is None:
                    state['_field'] = request_json(self.api_url, '/api/field', timeout=1.2)
                if (summary.get('available') and not self.plan_pending
                        and (self.plan is None or
                             summary.get('revision') != self.plan.revision)):
                    restored = request_json(
                        self.api_url, '/api/plan', timeout=1.2)
                    state['_plan_full'] = restored.get('plan') or {}
                item = (state, '')
            except Exception as exc:
                item = (None, f'运行服务连接异常：{exc}')
            try:
                self._state_queue.put_nowait(item)
            except Exception:
                try:
                    self._state_queue.get_nowait()
                except Empty:
                    pass
                try:
                    self._state_queue.put_nowait(item)
                except Exception:
                    pass

    def _apply_runtime_state(self, state):
        reported_id = int(state.get('route_id') or 0)
        phase = str(state.get('phase') or 'idle')
        if self.mission_phase != 'connecting' or reported_id == self.route_id or phase == 'idle':
            self.mission_phase = phase
            self.route_id = reported_id
        mission_options = state.get('mission_options') or {}
        self.map_test_mode = (
            mission_options.get('startup_scan_enabled') is False and
            mission_options.get('wait_for_task_code') is False
        )
        status = state.get('status') or {}
        pose = (status.get('x'), status.get('y'), status.get('yaw'))
        self.last_pose = pose if status.get('map_pose_valid') and None not in pose else None
        redraw = False
        if state.get('_field'):
            self.field = state['_field']
            redraw = True
        plan_doc = state.get('_plan_full') or {}
        summary = state.get('plan') or {}
        if self.plan and not self.plan_pending and not summary.get('available') and phase == 'idle':
            self.plan = None
            self.zone = None
            self.zone_var.set('')
            redraw = True
        if (not self.plan_pending and plan_doc.get('available')
                and plan_doc.get('revision') == summary.get('revision')
                and (self.plan is None or plan_doc['revision'] != self.plan.revision)):
            try:
                self.plan = plan_view_from_document(plan_doc)
                self.zone = self.plan.zone
                self.zone_var.set(str(self.zone))
                self.action_error = ''
                redraw = True
            except (TypeError, KeyError, ValueError) as exc:
                self.action_error = str(exc)
        if redraw:
            self._draw_map()
        else:
            self._draw_live_pose()
        self._refresh_controls()

        qr = state.get('qr') or {}
        task = str(qr.get('task') or '').strip()
        confirmed = bool(qr.get('confirmed') or qr.get('latched'))
        if (not self.map_test_mode and task and confirmed and
                not self.qr_shown and
                self.mission_phase in ('running', 'starting', 'done')):
            self._qr_arrived(qr)

    # ── map drawing ──────────────────────────────────────────────────────────
    def _draw_map(self):
        draw_field(self.canvas, self.field, self.plan, self.zone)
        self._draw_live_pose()

    def _draw_live_pose(self):
        draw_vehicle(self.canvas, self.field, self.last_pose)

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._state_stop.set()
        self._executor.shutdown(wait=False, cancel_futures=True)
        self.root.destroy()


def selftest():
    for zone in (1, 2):
        _field, mission = plan_for_zone(zone)
        assert mission.route.points
        assert max(point.speed for point in mission.route.points) <= PLAN_SPEED_MM_S
        assert len(mission.route.points) <= W.MAX_POINTS
    batches = decompose_task('156+123+516+231')
    assert len(batches) == 2
    assert batches[0]['items'][0]['color'] == '红色'
    assert batches[1]['items'][0]['ring'] == 2
    print('PASS screen workflow: zone 1/2 planning + QR task decomposition')


def main(argv=None):
    parser = argparse.ArgumentParser(description='R1 competition screen')
    parser.add_argument('--port', default=os.environ.get(
        'UPPER_SERIAL_PORT', '/dev/ttyS7'))
    parser.add_argument('--baud', type=int, default=int(os.environ.get(
        'UPPER_SERIAL_BAUD', '460800')))
    parser.add_argument('--vision-url', default=os.environ.get(
        'R1_VISION_URL', 'http://127.0.0.1:8090'))
    parser.add_argument('--api-url', default=os.environ.get(
        'R1_CONTROL_API', 'http://127.0.0.1:80'))
    parser.add_argument('--fullscreen', action='store_true')
    parser.add_argument(
        '--kiosk-x', type=int,
        default=(int(os.environ['R1_SCREEN_X'])
                 if os.environ.get('R1_SCREEN_X') else None),
        help='absolute X offset of the HDMI kiosk screen')
    parser.add_argument('--kiosk-y', type=int,
                        default=int(os.environ.get('R1_SCREEN_Y', '0')))
    parser.add_argument(
        '--kiosk-width', type=int,
        default=int(os.environ.get('R1_SCREEN_WIDTH', '1024')))
    parser.add_argument(
        '--kiosk-height', type=int,
        default=int(os.environ.get('R1_SCREEN_HEIGHT', '600')))
    parser.add_argument('--demo', action='store_true')
    parser.add_argument('--selftest', action='store_true')
    args = parser.parse_args(argv)
    if args.selftest:
        selftest()
        return 0
    root = tk.Tk()
    if args.kiosk_x is not None:
        root.overrideredirect(True)
        root.geometry(
            f'{args.kiosk_width}x{args.kiosk_height}+{args.kiosk_x}+{args.kiosk_y}')
    else:
        root.geometry('1440x900')
    if args.fullscreen and args.kiosk_x is None:
        root.attributes('-fullscreen', True)
    app = ScreenHMI(root, port=args.port, baud=args.baud,
                    vision_url=args.vision_url, api_url=args.api_url,
                    demo=args.demo)
    if args.kiosk_x is not None:
        root.attributes('-topmost', True)
        root.lift()
        root.focus_force()
    root.mainloop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
