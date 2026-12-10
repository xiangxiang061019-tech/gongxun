# -*- coding: utf-8 -*-
import csv
import queue
import re
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

_here = Path(__file__).resolve().parent
if str(_here) not in sys.path:
    sys.path.insert(0, str(_here))

# vendor/ 里是 pyserial。本页可能被单独加载（不经 legacy 适配层），
# 不能只靠 rk_upper_gui.py 或 legacy/__init__.py 先把 vendor 塞进 sys.path，
# 否则加载顺序一变就退化成「缺少 pyserial」。
_vendor = _here / "vendor"
if _vendor.is_dir() and str(_vendor) not in sys.path:
    sys.path.insert(0, str(_vendor))

# 纯外观层：颜色令牌 / ttk 样式 / chip 构件。不参与协议与串口时序。
import ui_theme as T

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

# ── Color tokens ─────────────────────────────────────────────────────────────
# 全部指向共享主题，保证三个标签页视觉完全一致。
BG          = T.BG
SURFACE     = T.SURFACE
SURFACE_ALT = T.SURFACE_ALT
RAISED      = T.RAISED
BORDER      = T.BORDER
BORDER_SOFT = T.BORDER_SOFT
BORDER_HI   = T.BORDER_HI
BG_DEEP     = T.BG_DEEP
TEXT        = T.TEXT
TEXT_STRONG = T.TEXT_STRONG
TEXT_DIM    = T.TEXT_DIM
TEXT_FAINT  = T.TEXT_FAINT
TEXT_GHOST  = T.TEXT_GHOST
ACCENT      = T.ACCENT
ACCENT_DEEP = T.ACCENT_DEEP
SUCCESS     = T.SUCCESS
WARNING     = T.WARNING
DANGER      = T.DANGER
INFO        = T.INFO
VIOLET      = T.VIOLET
TRAJ_LINE   = T.TRAJ_LINE
TRAJ_GLOW   = T.TRAJ_GLOW
TRAJ_HEAD   = T.TRAJ_HEAD
GRID_CLR    = T.GRID_MAJOR
GRID_MINOR  = T.GRID_MINOR
AXIS_CLR    = T.AXIS_CLR

FONT_MONO   = T.FONT_MONO
FONT_VAL    = T.FONT_VAL
FONT_VAL_S  = T.FONT_VAL_S
FONT_LBL    = T.FONT_LBL
FONT_STATUS = T.FONT_STATUS
FONT_BTN    = T.FONT_BTN
FONT_LOG    = T.FONT_MONO_S

POSE_RE = re.compile(
    r'X=([-+]?\d+\.(?:\d{3}|\d)),Y=([-+]?\d+\.(?:\d{3}|\d)),'
    r'A=([-+]?\d+\.(?:\d{3}|\d)),N=(\d+),C=(\d{3})')
IMU_RE = re.compile(
    r'IMU,GZ=(-?\d+(?:\.\d)?),B=(-?\d+(?:\.\d)?),T=(-?\d+(?:\.\d)?),'
    r'K=(-?\d+(?:\.\d)?),N=(\d+),C=(\d{3})')
CSV_HEADER = ['time', 'x_mm', 'y_mm', 'yaw_deg',
              'gz_dps', 'bias_dps', 'temp_c', 'kf_variance', 'seq', 'crc']
STATE_NAMES = {'WAIT': '等待开始定位', 'CALIBRATING': '等待 HWT101 有效数据',
               'RUNNING': '定位运行中', 'ERROR': '定位失败，请停稳后重新开始定位'}
HW_CAL_NAMES = {0: '空闲', 1: '正在启动', 2: '校准中', 3: '正在停止',
                4: '已完成', 5: '已取消', 6: '发送失败'}

# 日志面板最小可见高度（低于此值就整块收起，而不是压成一条缝）
LOG_MIN_H = 130


# ── Pure functions (protocol, unchanged) ─────────────────────────────────────

def crc8(data):
    """Firmware CRC8: reflected polynomial 0x8C, initial value 0xFF."""
    value = 0xFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8C if value & 1 else 0)
    return value


def decode_telemetry(line):
    """Return verified pose/IMU values; reject damaged telemetry before display."""
    match = POSE_RE.fullmatch(line)
    kind = 'pose'
    if match is None:
        match = IMU_RE.fullmatch(line)
        kind = 'imu'
    if match is None:
        if line.startswith(('X=', 'IMU,')):
            raise ValueError('数据帧格式错误')
        return None
    values = match.groups()
    seq, checksum = int(values[-2]), int(values[-1])
    if not (0 <= seq <= 0xFFFFFFFF and 0 <= checksum <= 255):
        raise ValueError('序号或 CRC 超出范围')
    payload = line.rsplit(',C=', 1)[0].encode('ascii')
    if crc8(payload) != checksum:
        raise ValueError('CRC 校验失败')
    if kind == 'pose':
        numbers = tuple(float(v) for v in values[:3])
        if any(abs(n) >= (214748364.8 if len(v.rsplit('.', 1)[1]) == 1 else 2147483.648)
               for v, n in zip(values[:3], numbers)):
            raise ValueError('位姿超出范围')
    else:
        if any('.' in v for v in values[:4]):
            if not all('.' in v for v in values[:4]):
                raise ValueError('IMU 数据格式混用')
            numbers = tuple(float(v) for v in values[:4])
            if any(abs(v) >= 214748364.8 for v in numbers):
                raise ValueError('IMU 数据超出范围')
        else:
            integers = tuple(int(v) for v in values[:4])
            if any(not (-2147483648 < v < 2147483648) for v in integers):
                raise ValueError('IMU 数据超出范围')
            numbers = (integers[0] / 1000, integers[1] / 1000,
                       integers[2] / 100, integers[3] / 1000000)
    return kind, numbers, seq, checksum


def format_value(value):
    text = f'{value:.1f}'
    return '0.0' if text == '-0.0' else text


def csv_row(row):
    return [row[0], *(format_value(v) if v != '' else '' for v in row[1:8]), *row[8:]]


def translate_status(line):
    replies = {
        'OK,CALIBRATING': '等待 HWT101 有效数据',
        'OK,READY': '定位运行中',
        'OK,RUNNING': '定位已在运行',
        'OK,STOP': '定位已停止',
        'OK,IMUCAL_DONE': '陀螺仪校准完成，请重新开始定位',
        'OK,IMUCAL_STOPPING': '正在停止陀螺仪校准',
        'OK,IMUCAL_CANCELLED': '陀螺仪校准已取消',
        'ERR,IMUCAL_ACTIVE': '陀螺仪正在校准，请完成或取消后再开始定位',
        'ERR,IMUCAL_BUSY': '陀螺仪校准已在进行',
        'ERR,IMUCAL_IDLE': '当前没有正在进行的陀螺仪校准',
        'ERR,IMUCAL_TX': '陀螺仪校准命令发送失败，请检查 USART1 连接',
        'ERR,IMU_ZERO_PENDING': 'HWT101 上电归零尚未完成，请稍后再校准',
        'ERR,IMU_ZERO_TX': 'HWT101 上电归零命令发送失败',
        'ERR,IMU_ZERO_TIMEOUT': 'HWT101 上电归零超时，请检查陀螺仪数据',
    }
    if line in replies:
        return replies[line]
    if line.startswith('OK,IMUCAL_START'):
        match = re.search(r'(?:^|,)KEEP_STILL_MS=(\d+)', line)
        seconds = int(match.group(1)) / 1000 if match else 20
        return f'陀螺仪校准中，请保持车辆静止约 {seconds:g} 秒'
    if line.startswith('STATE='):
        fields = dict(f.split('=', 1) for f in line.split(',') if '=' in f)
        state = STATE_NAMES.get(fields.get('STATE'), fields.get('STATE', '未知'))
        parts = [state]
        if 'IMU' in fields:
            parts.append('IMU 数据有效' if fields['IMU'] == '1' else 'IMU 数据无效')
        if 'HW_CAL' in fields:
            try:
                cal = HW_CAL_NAMES.get(int(fields['HW_CAL']), fields['HW_CAL'])
            except ValueError:
                cal = fields['HW_CAL']
            parts.append('硬件校准：' + cal)
        for key, name in [('N', '时隙'), ('TX', '已发送'), ('DROP', '未发时隙'),
                          ('CANCEL', '已取消'), ('ERR', '发送错误'),
                          ('RXOV', '命令溢出'), ('Q', '队列')]:
            if key in fields:
                parts.append(name + '=' + fields[key])
        return '；'.join(parts)
    if line.startswith('ERR,'):
        return '设备错误：' + line[4:]
    return None


# ── Stream statistics ─────────────────────────────────────────────────────────

class StreamStats:
    def __init__(self):
        self.last_seq = None
        self.missing_frames = 0
        self.bad_frames = 0
        self.duplicate_frames = 0
        self.arrivals = deque()

    def accept(self, seq, now):
        if self.last_seq is not None:
            delta = (seq - self.last_seq) & 0xFFFFFFFF
            if delta == 0:
                self.duplicate_frames += 1
                return False
            if delta < 0x80000000:
                self.missing_frames += delta - 1
            else:
                self.arrivals.clear()
        self.last_seq = seq
        self.arrivals.append(now)
        self.frame_rate(now)
        return True

    def frame_rate(self, now):
        while self.arrivals and now - self.arrivals[0] > 1:
            self.arrivals.popleft()
        if len(self.arrivals) < 2:
            return 0.0
        duration = now - self.arrivals[0]
        return (len(self.arrivals) - 1) / duration if duration > 0 else 0.0


# ── Theme helper ──────────────────────────────────────────────────────────────

def apply_theme(root):
    """把共享主题装到 root。保留原函数名，供 unified_upper 调用。"""
    T.apply_theme(root)


# ── App ───────────────────────────────────────────────────────────────────────

class App:
    def __init__(self, root, *, embedded=False):
        self.root = root
        self.window = root.winfo_toplevel()
        self.closed = False
        self.after_id = None
        self._embedded = embedded
        if not embedded:
            self.window.title('OPS9 定位与 HWT101 监控')
            self.window.geometry('1280x860')
            self.window.minsize(960, 660)
            T.dpi_aware()
            apply_theme(self.window)

        self.ser = None
        self.stop = threading.Event()
        self.reader_thread = None
        self.connection_id = 0
        self.q = queue.Queue()
        self.rows = []
        self.recording = False
        self.stats = StreamStats()
        self.last_imu = None
        self.last_imu_tick = None
        self.last_recorded_row = None
        self.redraw_pending = False
        self._connected = False
        # OPS9 已接到下位机 USART2：本页不再自己开串口，数据/命令都走底盘链路
        self.external = False
        self.external_sender = None

        self._build_ui()
        self.after_id = self.root.after(100, self.poll)

    # ── UI construction ───────────────────────────────────────────────────────

    def _build_ui(self):
        root = self.root

        # ── 顶栏：连接控制 ────────────────────────────────────────────────────
        top_shell = tk.Frame(root, bg=BORDER_SOFT, bd=0)
        top_shell.pack(fill='x', padx=10, pady=(8, 5))
        topbar = tk.Frame(top_shell, bg=SURFACE)
        topbar.pack(fill='x', padx=1, pady=1)

        inner_top = tk.Frame(topbar, bg=SURFACE)
        inner_top.pack(fill='x', padx=14, pady=(8, 2))

        # 独立运行才显示页面标题；嵌入标签页时标题栏已由外壳提供
        if not self._embedded:
            tk.Label(inner_top, text='OPS9 监控', bg=SURFACE, fg=ACCENT,
                     font=T.FONT_TITLE).pack(side='left', padx=(0, 22))

        # 串口
        tk.Label(inner_top, text='串口', bg=SURFACE, fg=TEXT_DIM,
                 font=FONT_LBL).pack(side='left', padx=(0, 6))
        self.port_var = tk.StringVar(value='COM3')
        self.port_combo = ttk.Combobox(inner_top, textvariable=self.port_var, width=11,
                                       style='TCombobox')
        self.port_combo.pack(side='left', padx=(0, 4))
        ttk.Button(inner_top, text='刷新', width=5, style='Ghost.TButton',
                   command=self._scan_ports).pack(side='left', padx=(0, 16))

        # 波特率
        tk.Label(inner_top, text='波特率', bg=SURFACE, fg=TEXT_DIM,
                 font=FONT_LBL).pack(side='left', padx=(0, 6))
        self.baud_var = tk.StringVar(value='115200')
        ttk.Combobox(inner_top, textvariable=self.baud_var,
                     values=['9600','19200','38400','57600','115200','230400','460800','921600'],
                     width=9, style='TCombobox').pack(side='left', padx=(0, 16))

        # 连接 / 断开
        self.btn_connect = ttk.Button(inner_top, text='连接', style='Accent.TButton',
                                      command=self.connect)
        self.btn_connect.pack(side='left', padx=(0, 6))
        self.btn_disconnect = ttk.Button(inner_top, text='断开', style='Danger.TButton',
                                         command=self.disconnect)
        self.btn_disconnect.pack(side='left')

        # 状态行：状态点 + 文字 + 右侧帧率速览
        status_line = tk.Frame(topbar, bg=SURFACE)
        status_line.pack(fill='x', padx=14, pady=(2, 7))
        self.status_dot = tk.Canvas(status_line, width=16, height=16,
                                    bg=SURFACE, highlightthickness=0, bd=0)
        self.status_dot.pack(side='left', padx=(0, 7))
        self._dot_ring = self.status_dot.create_oval(1, 1, 15, 15,
                                                     fill='', outline=BORDER_HI, width=1)
        self._dot_id = self.status_dot.create_oval(4, 4, 12, 12, fill=DANGER, outline='')
        self.state = tk.StringVar(value='未连接')
        status_label = tk.Label(status_line, textvariable=self.state, bg=SURFACE, fg=TEXT,
                               font=FONT_STATUS, anchor='w', justify='left')
        status_label.pack(side='left', fill='x', expand=True)
        status_line.bind('<Configure>', lambda event: status_label.configure(wraplength=max(300, event.width - 30)))

        # ── 操作栏 ────────────────────────────────────────────────────────────
        actbar = tk.Frame(root, bg=BG)
        actbar.pack(fill='x', padx=10, pady=(0, 5))

        btn_defs = [
            ('开始定位',  'Success.TButton', lambda: self.send('START\r\n')),
            ('停止定位',  'Danger.TButton',  lambda: self.send('STOP\r\n')),
            ('陀螺仪校准','Warn.TButton',    self.start_imu_cal),
            ('取消校准',  'TButton',         self.cancel_imu_cal),
            ('查询状态',  'TButton',         lambda: self.send('STATUS\r\n')),
            ('清零轨迹',  'TButton',         self.clear),
            ('开始记录',  'Accent.TButton',  self.start_record),
            ('停止记录',  'TButton',         self.stop_record),
            ('导出 CSV',  'Info.TButton',    self.export),
        ]
        for text, style, fn in btn_defs:
            ttk.Button(actbar, text=text, style=style, command=fn).pack(side='left', padx=(0, 5))

        # ── 指标卡：位置/姿态一组（蓝青），IMU 一组（紫），统计一组（灰） ──────
        cards_frame = tk.Frame(root, bg=BG)
        cards_frame.pack(fill='x', padx=10, pady=(0, 5))

        self.vars = {}
        # (键, 单位, 数值颜色) —— 分组着色，一眼区分位姿 / IMU / 统计
        metrics = [
            ('X', 'mm', ACCENT), ('Y', 'mm', ACCENT), ('航向', '°', ACCENT),
            ('Z角速度', '°/s', VIOLET), ('零偏', '°/s', VIOLET),
            ('温度', '°C', VIOLET), ('KF方差', '', VIOLET),
            ('帧率', 'Hz', SUCCESS), ('序号缺口', '', WARNING),
        ]
        for column in range(5):
            cards_frame.columnconfigure(column, weight=1, uniform='metric')
        for index, (key, unit, color) in enumerate(metrics):
            outer, card = T.card(cards_frame, padx=11, pady=6)
            outer.grid(row=index // 5, column=index % 5, sticky='nsew', padx=3, pady=3)
            # 顶部细色条标识分组
            tk.Frame(card, bg=color, height=2).pack(fill='x', pady=(0, 4))
            head = tk.Frame(card, bg=SURFACE)
            head.pack(fill='x')
            tk.Label(head, text=key, bg=SURFACE, fg=TEXT_DIM,
                     font=FONT_LBL).pack(side='left')
            if unit:
                tk.Label(head, text=unit, bg=SURFACE, fg=TEXT_FAINT,
                         font=FONT_LBL).pack(side='right')
            var = tk.StringVar(value='--')
            self.vars[key] = var
            tk.Label(card, textvariable=var, bg=SURFACE, fg=color,
                     font=T.FONT_VAL_S).pack(anchor='e', pady=(1, 0))

        # Map old key names used by parse() to the shorter card keys
        self._key_map = {
            'X(mm)': 'X', 'Y(mm)': 'Y', '航向(°)': '航向',
            'Z角速度(°/s)': 'Z角速度', '零偏(°/s)': '零偏',
            '温度(°C)': '温度', 'KF方差': 'KF方差',
            '帧率(Hz)': '帧率', '序号缺口': '序号缺口',
        }

        # ── 主区：轨迹画布 + 日志 ─────────────────────────────────────────────
        pane_shell = tk.Frame(root, bg=BORDER_SOFT, bd=0)
        pane_shell.pack(fill='both', expand=True, padx=10, pady=(0, 7))

        self.pane = tk.PanedWindow(pane_shell, orient='vertical', bg=SURFACE,
                                   sashwidth=6, sashrelief='flat',
                                   handlesize=0, bd=0,
                                   sashcursor='sb_v_double_arrow')
        self.pane.pack(fill='both', expand=True, padx=1, pady=1)
        pane = self.pane

        # 轨迹画布
        canvas_frame = tk.Frame(pane, bg=SURFACE)
        chart_head = tk.Frame(canvas_frame, bg=SURFACE)
        chart_head.pack(fill='x', padx=12, pady=(7, 0))
        bar = tk.Frame(chart_head, bg=ACCENT, width=3, height=12)
        bar.pack(side='left', padx=(0, 7))
        bar.pack_propagate(False)
        tk.Label(chart_head, text='轨迹', bg=SURFACE, fg=TEXT,
                 font=T.FONT_LBL_S).pack(side='left')
        tk.Label(chart_head, text='X / Y 平面  单位 mm', bg=SURFACE, fg=TEXT_FAINT,
                 font=FONT_LBL).pack(side='right')

        self.canvas = tk.Canvas(canvas_frame, bg=T.PLOT_BG, highlightthickness=0, bd=0)
        self.canvas.pack(fill='both', expand=True, padx=8, pady=(4, 7))
        pane.add(canvas_frame, minsize=150, height=260)

        self.points = []
        self.canvas.bind('<Configure>', lambda _: self._schedule_redraw())

        # 日志面板
        log_frame = tk.Frame(pane, bg=SURFACE)
        self._log_frame = log_frame
        log_head = tk.Frame(log_frame, bg=SURFACE)
        log_head.pack(fill='x', padx=12, pady=(7, 0))
        bar2 = tk.Frame(log_head, bg=VIOLET, width=3, height=12)
        bar2.pack(side='left', padx=(0, 7))
        bar2.pack_propagate(False)
        tk.Label(log_head, text='通信日志', bg=SURFACE, fg=TEXT,
                 font=T.FONT_LBL_S).pack(side='left')

        log_body = tk.Frame(log_frame, bg=SURFACE)
        log_body.pack(fill='both', expand=True, padx=8, pady=(4, 7))
        log_scroll = ttk.Scrollbar(log_body, orient='vertical')
        self.log = tk.Text(log_body, height=5, state='normal')
        T.style_log_text(self.log, height=5)
        log_scroll.configure(command=self.log.yview)
        self.log.configure(yscrollcommand=log_scroll.set)
        log_scroll.pack(side='right', fill='y')
        self.log.pack(fill='both', expand=True)
        # Tag colours for log lines
        self.log.tag_config('rx',  foreground=TEXT_DIM)
        self.log.tag_config('tx',  foreground=ACCENT)
        self.log.tag_config('err', foreground=DANGER)
        self.log.tag_config('ok',  foreground=SUCCESS)
        pane.add(log_frame, minsize=95, height=135)

        # 高度不足时自动收起日志面板，优先保住轨迹图（只改 pane 里的成员，不动逻辑）
        self._log_visible = True
        self._compact = None
        self.window.bind('<Configure>', self._on_root_configure, add='+')
        # PanedWindow 首次布局时按默认比例分配，日志会被压成一条缝；
        # 映射后显式把分隔条拉到「底部留 LOG_MIN_H」的位置。
        self.pane.bind('<Map>', self._place_sash, add='+')
        self.pane.bind('<Configure>', self._place_sash, add='+')

        # Initial port scan
        self._scan_ports()

    def _place_sash(self, _event=None):
        """把分隔条放到让日志面板占 LOG_MIN_H 的位置。只影响视觉分配。"""
        try:
            if not self._log_visible:
                return
            total = self.pane.winfo_height()
            if total <= 1:
                return
            target = max(120, total - LOG_MIN_H)
            if target < total - 40:
                self.pane.sash_place(0, 0, target)
        except Exception:
            pass

    def _on_root_configure(self, event):
        """矮窗口时把日志面板从 PanedWindow 里移出，高窗口时加回。"""
        if event.widget is not self.window:
            return
        try:
            height = self.window.winfo_height()
        except Exception:
            return
        compact = height < 930
        if compact == self._compact:
            return
        self._compact = compact
        try:
            if compact:
                self.pane.forget(self._log_frame)
                self._log_visible = False
            else:
                if self._log_frame not in self.pane.panes():
                    self.pane.add(self._log_frame, minsize=95, height=135)
                self._log_visible = True
        except Exception:
            pass

    # ── Port scanning ─────────────────────────────────────────────────────────

    def _scan_ports(self):
        if serial is None:
            self.port_combo['values'] = ['COM3']
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        if not ports:
            ports = ['COM3']
        self.port_combo['values'] = ports
        if self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _set_dot(self, color):
        self.status_dot.itemconfig(self._dot_id, fill=color)
    def _schedule_redraw(self):
        self.redraw_pending = True

    # ── Log ───────────────────────────────────────────────────────────────────

    def append_log(self, message, tag=''):
        self.log.insert('end', message + '\n', tag)
        lines = int(self.log.index('end-1c').split('.')[0])
        if lines > 1500:
            self.log.delete('1.0', '501.0')
        self.log.see('end')

    # ── Stream state ──────────────────────────────────────────────────────────

    def reset_stream(self):
        self.stats = StreamStats()
        self.last_imu = self.last_imu_tick = self.last_recorded_row = None
        self.vars['帧率'].set('0.0')
        self.vars['序号缺口'].set('0')

    # ── Connection ────────────────────────────────────────────────────────────

    def connect(self):
        if self.external:
            self.state.set('OPS 已接到下位机：数据由底盘串口转发，本页不需要连接')
            self.append_log('OPS 走底盘串口转发，本页不占用串口', 'err')
            return
        if self.ser is not None and self.ser.is_open:
            self.state.set('已连接 ' + self.ser.port)
            return
        self.disconnect()
        try:
            if serial is None:
                raise RuntimeError('缺少 pyserial，请安装后再运行')
            port = serial.Serial(self.port_var.get().strip(),
                                 int(self.baud_var.get()),
                                 timeout=.1, write_timeout=1)
            self.ser = port
            self.stop = threading.Event()
            self.reset_stream()
            self.reader_thread = threading.Thread(
                target=self.reader,
                args=(port, self.stop, self.connection_id), daemon=True)
            self.reader_thread.start()
            self._connected = True
            self._set_dot(SUCCESS)
            self.state.set('已连接 ' + port.port)
        except Exception as error:
            messagebox.showerror('连接失败', str(error), parent=self.window)

    def disconnect(self):
        if self.external and self.ser is None:
            self._connected = False
            self._set_dot(DANGER)
            return
        self.connection_id += 1
        self.stop.set()
        port, self.ser = self.ser, None
        if port is not None:
            try:
                port.close()
            except Exception:
                pass
        if self.reader_thread is not None:
            self.reader_thread.join(timeout=.3)
            self.reader_thread = None
        self._connected = False
        self._set_dot(DANGER)
        self.reset_stream()
        self.state.set('未连接')

    def send(self, command):
        if self.external:
            return self._send_via_chassis(command)
        if self.ser is None or not self.ser.is_open:
            self.state.set('请先连接串口')
            return False
        try:
            data = command.encode('ascii')
            written = self.ser.write(data)
            if written != len(data):
                raise OSError('命令未完整发送')
            self.append_log('TX ' + repr(command), 'tx')
            return True
        except Exception as error:
            self.disconnect()
            self.state.set('发送失败：' + str(error))
            self.append_log('发送失败：' + str(error), 'err')
            return False

    # ── 外部数据源：跟随底盘串口（OPS 接到下位机 USART2）────────────────────

    def attach_chassis(self, sender=None, label='底盘串口'):
        """切到“跟随底盘串口”：本页不再自己开串口，收/发都走这条链路。"""
        self.external = True
        self.external_sender = sender
        self._set_dot(SUCCESS)
        self.state.set('跟随底盘串口：先到「底盘电机」页连接串口（OPS 已接到下位机 USART2）')
        self.append_log('OPS 数据改由「%s」转发，本页不再占用串口' % label, 'rx')
        for widget in (getattr(self, 'port_combo', None),
                       getattr(self, 'btn_connect', None),
                       getattr(self, 'btn_disconnect', None)):
            if widget is not None:
                try:
                    widget.configure(state='disabled')
                except Exception:
                    pass

    def detach_chassis(self):
        self.external = False
        self.external_sender = None
        self._set_dot(DANGER)
        self.state.set('未连接')
        for widget in (getattr(self, 'port_combo', None),
                       getattr(self, 'btn_connect', None),
                       getattr(self, 'btn_disconnect', None)):
            if widget is not None:
                try:
                    widget.configure(state='normal')
                except Exception:
                    pass

    def feed_line(self, line, arrived_at=None):
        """底盘链路送来的一行 OPS ASCII；放进队列，由 poll 在主线程解析。"""
        text = (line or '').strip()
        if not text or not self.external:
            return
        self.q.put((self.connection_id, 'line', text,
                    time.monotonic() if arrived_at is None else arrived_at,
                    datetime.now()))

    def _send_via_chassis(self, command):
        text = command.strip()
        sender = self.external_sender
        if not text or sender is None or not sender(text):
            self.state.set('底盘串口未连接，OPS 命令没有发出')
            self.append_log('OPS 命令未发出：底盘串口未连接', 'err')
            return False
        self.append_log('TX(转发) ' + repr(text), 'tx')
        return True

    def start_imu_cal(self):
        if self.send('IMUCAL\r\n'):
            self.state.set('正在启动陀螺仪校准')

    def cancel_imu_cal(self):
        if self.send('IMUCANCEL\r\n'):
            self.state.set('正在停止陀螺仪校准')

    # ── Reader thread ─────────────────────────────────────────────────────────

    def reader(self, port, stop, connection_id):
        buf = b''
        try:
            while not stop.is_set():
                data = port.read(512)
                if not data:
                    continue
                buf += data
                while b'\n' in buf:
                    raw_line, buf = buf.split(b'\n', 1)
                    line = raw_line.decode('ascii', 'replace').strip()
                    if line:
                        self.q.put((connection_id, 'line', line,
                                    time.monotonic(), datetime.now()))
                if len(buf) > 4096:
                    buf = b''
                    self.q.put((connection_id, 'log',
                                '丢弃无换行的过长数据', None, None))
        except Exception as error:
            if not stop.is_set():
                self.q.put((connection_id, 'error', str(error), None, None))
        finally:
            try:
                port.close()
            except Exception:
                pass

    # ── Poll / parse ──────────────────────────────────────────────────────────

    def poll(self):
        if self.closed:
            return
        for _ in range(1000):
            try:
                connection_id, kind, line, arrived_at, received_at = self.q.get_nowait()
            except queue.Empty:
                break
            if connection_id != self.connection_id:
                continue
            if kind == 'line':
                self.parse(line, arrived_at, received_at)
            elif kind == 'error':
                self.disconnect()
                self.state.set('接收失败：' + line)
                self.append_log('接收失败：' + line, 'err')
            else:
                self.append_log(line, 'err')
        self.vars['帧率'].set(f'{self.stats.frame_rate(time.monotonic()):.1f}')
        if self.redraw_pending:
            self.draw()
            self.redraw_pending = False
        self.after_id = self.root.after(100, self.poll)

    def parse(self, line, arrived_at=None, received_at=None):
        # 位姿/IMU 行最高 50Hz，逐行写 Text 日志会拖慢主线程并导致串口漏收；
        # 只记录状态行、错误和每 50 条数据行抽样，既保留可见性又不拖性能。
        is_telemetry = line.startswith(('X=', 'IMU,'))
        self._data_lines = getattr(self, '_data_lines', 0) + 1
        if not is_telemetry or self._data_lines % 50 == 0 or line.startswith('STATE='):
            self.append_log('RX ' + line, 'rx')
        now = time.monotonic() if arrived_at is None else arrived_at
        status = translate_status(line)
        if status is not None:
            self.state.set(status)
            # Update dot color based on status keywords
            if line.partition(',')[0] == 'STATE=ERROR':
                self._set_dot(DANGER)
            elif '运行' in status or '完成' in status or '已停止' in status:
                self._set_dot(SUCCESS)
            elif '校准' in status or '等待' in status:
                self._set_dot(WARNING)
            elif '失败' in status or '错误' in status or '超时' in status:
                self._set_dot(DANGER)
            return
        try:
            telemetry = decode_telemetry(line)
        except ValueError as error:
            self.stats.bad_frames += 1
            self.append_log(
                f'丢弃数据：{error}（累计错误帧 {self.stats.bad_frames}）', 'err')
            return
        if telemetry is None:
            return
        kind, numbers, seq, checksum = telemetry
        if kind == 'pose':
            if not self.stats.accept(seq, now):
                return
            raw_x, raw_y, angle = numbers
            x, y = raw_y, raw_x
            self.vars['X'].set(format_value(x))
            self.vars['Y'].set(format_value(y))
            self.vars['航向'].set(format_value(angle))
            self.vars['帧率'].set(f'{self.stats.frame_rate(now):.1f}')
            bad = getattr(self.stats, 'bad_frames', 0)
            self.vars['序号缺口'].set(f"{self.stats.missing_frames}"
                                     + (f" (坏帧{bad})" if bad else ""))
            self.points.append((x, y))
            if len(self.points) > 10000:
                del self.points[:-10000]
            self.redraw_pending = True
            self.last_recorded_row = None
            if self.recording:
                timestamp = received_at or datetime.now()
                imu_values = [''] * 4
                if self.last_imu is not None and 0 <= now - self.last_imu_tick <= 1:
                    imu_values = list(self.last_imu)
                row = [timestamp.isoformat(sep=' ', timespec='milliseconds'),
                       x, y, angle, *imu_values, seq, checksum]
                self.rows.append(row)
                self.last_recorded_row = row
        else:
            gz, bias, temperature, variance = numbers
            self.vars['Z角速度'].set(format_value(gz))
            self.vars['零偏'].set(format_value(bias))
            self.vars['温度'].set(format_value(temperature))
            self.vars['KF方差'].set(format_value(variance))
            self.last_imu, self.last_imu_tick = numbers, now
            row = self.last_recorded_row
            if self.recording and row is not None and row[8] == seq:
                row[4:8] = numbers

    # ── Trajectory canvas ─────────────────────────────────────────────────────

    def draw(self):
        c = self.canvas
        c.delete('all')
        w, h = c.winfo_width(), c.winfo_height()
        if w < 10 or h < 10:
            return

        # 网格：每 4 格一条主线，其余为次线，读图时更容易定位
        grid_step = 40
        for index, gx in enumerate(range(0, w, grid_step)):
            c.create_line(gx, 0, gx, h,
                          fill=GRID_CLR if index % 4 == 0 else GRID_MINOR, width=1)
        for index, gy in enumerate(range(0, h, grid_step)):
            c.create_line(0, gy, w, gy,
                          fill=GRID_CLR if index % 4 == 0 else GRID_MINOR, width=1)

        # 顶部与底部留出信息条高度，避免读数和轨迹打架
        top_band, bot_band = 22, 20
        plot_top, plot_bottom = top_band, h - bot_band

        if not self.points:
            # 空闲态：居中提示 + 一圈淡色准星，避免大片空白
            cx, cy = w // 2, (plot_top + plot_bottom) // 2
            r = 26
            c.create_oval(cx - r, cy - r, cx + r, cy + r,
                          outline=T.BORDER_SOFT, width=1)
            c.create_line(cx - r - 10, cy, cx + r + 10, cy, fill=T.BORDER_SOFT)
            c.create_line(cx, cy - r - 10, cx, cy + r + 10, fill=T.BORDER_SOFT)
            c.create_text(cx, cy + r + 26, text='无轨迹数据',
                          fill=TEXT_DIM, font=('Microsoft YaHei UI', 13))
            c.create_text(cx, cy + r + 48, text='连接设备后点击「开始定位」',
                          fill=TEXT_FAINT, font=('Microsoft YaHei UI', 10))
            return

        margin = 44
        xs, ys = zip(*self.points)
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        span_x = max(max_x - min_x, 1)
        span_y = max(max_y - min_y, 1)
        avail_w = max(1.0, w - 2 * margin)
        avail_h = max(1.0, (plot_bottom - plot_top) - 2 * margin)
        scale = min(avail_w / span_x, avail_h / span_y)
        # 居中：把实际绘图尺寸与可用尺寸的差值一半作为偏移
        off_x = margin + (avail_w - span_x * scale) / 2.0
        off_y = plot_top + margin + (avail_h - span_y * scale) / 2.0

        def to_canvas(x, y):
            cx = off_x + (x - min_x) * scale
            cy = plot_bottom - margin - (y - min_y) * scale
            return cx, cy

        # 原点十字轴（若原点在可视范围内）
        ox, oy = to_canvas(0.0, 0.0)
        if margin <= ox <= w - margin:
            c.create_line(ox, margin * 0.4, ox, h - margin * 0.4, fill=AXIS_CLR)
            c.create_text(ox + 4, margin * 0.4 + 6, text='Y', anchor='w',
                          fill=AXIS_CLR, font=FONT_LOG)
        if margin <= oy <= h - margin:
            c.create_line(margin * 0.4, oy, w - margin * 0.4, oy, fill=AXIS_CLR)
            c.create_text(w - margin * 0.4 - 4, oy - 6, text='X', anchor='e',
                          fill=AXIS_CLR, font=FONT_LOG)

        # 起点标记：绿圈 + 小十字
        sx, sy = to_canvas(self.points[0][0], self.points[0][1])
        c.create_oval(sx - 5, sy - 5, sx + 5, sy + 5,
                      outline=SUCCESS, width=2)
        c.create_line(sx - 8, sy, sx + 8, sy, fill=SUCCESS)
        c.create_line(sx, sy - 8, sx, sy + 8, fill=SUCCESS)

        # 轨迹线：外层暗色描边（发光感）+ 内层亮线
        flat = [v for pt in self.points for v in to_canvas(*pt)]
        if len(flat) >= 4:
            c.create_line(*flat, fill=TRAJ_GLOW, width=5,
                          smooth=True, splinesteps=12)
            c.create_line(*flat, fill=TRAJ_LINE, width=2,
                          smooth=True, splinesteps=12)

        # 当前位置：光晕 + 实心点
        px, py = to_canvas(*self.points[-1])
        c.create_oval(px - 11, py - 11, px + 11, py + 11,
                      outline=TRAJ_HEAD, width=1)
        c.create_oval(px - 5, py - 5, px + 5, py + 5,
                      fill=TRAJ_HEAD, outline=T.BG_DEEP, width=1)

        # 比例尺（左下角，避开右下角的坐标读数）
        bar_len = 100 * scale
        bx0, by0 = margin, h - 14
        if bar_len > 6 and bx0 + bar_len < w * 0.5:
            c.create_line(bx0, by0, bx0 + bar_len, by0, fill=TEXT_DIM, width=2)
            c.create_line(bx0, by0 - 4, bx0, by0 + 4, fill=TEXT_DIM, width=1)
            c.create_line(bx0 + bar_len, by0 - 4, bx0 + bar_len, by0 + 4,
                          fill=TEXT_DIM, width=1)
            c.create_text(bx0 + bar_len / 2, by0 - 11, text='100 mm',
                          fill=TEXT_DIM, font=FONT_LOG)

        # 左上：点数 + 跨度
        c.create_text(margin, 15,
                      text=f'点数 {len(self.points)}   跨度 {span_x:.0f} × {span_y:.0f} mm',
                      fill=TEXT_FAINT, font=FONT_LOG, anchor='w')

        # 右下：实时坐标读数，加一个底衬便于在轨迹上阅读
        readout = (f'X {format_value(self.points[-1][0])} mm    '
                   f'Y {format_value(self.points[-1][1])} mm')
        tx, ty = w - 12, h - 12
        tid = c.create_text(tx, ty, text=readout, fill=TEXT_STRONG,
                            font=FONT_LOG, anchor='se')
        try:
            bx1, by1, bx2, by2 = c.bbox(tid)
            rect = c.create_rectangle(bx1 - 6, by1 - 3, bx2 + 6, by2 + 3,
                                      fill=T.SURFACE, outline=BORDER_SOFT)
            c.tag_lower(rect, tid)
        except Exception:
            pass

    # ── Recording & export ────────────────────────────────────────────────────

    def clear(self):
        self.points = []
        self.canvas.delete('all')
        self.draw()

    def start_record(self):
        self.recording = True
        self.append_log('▶ 开始记录', 'ok')

    def stop_record(self):
        self.recording = False
        self.last_recorded_row = None
        self.append_log(f'■ 停止记录（共 {len(self.rows)} 行）', 'ok')

    def export(self):
        path = filedialog.asksaveasfilename(
            initialfile='ops9_data.csv', defaultextension='.csv',
            filetypes=[('CSV 文件', '*.csv'), ('所有文件', '*.*')], parent=self.window)
        if path:
            try:
                with open(path, 'w', newline='', encoding='utf-8-sig') as f:
                    csv.writer(f).writerows(
                        [CSV_HEADER, *(csv_row(row) for row in self.rows)])
                self.append_log(f'已导出 {len(self.rows)} 行 → {path}', 'ok')
            except OSError as error:
                messagebox.showerror('导出失败', str(error), parent=self.window)

    def restyle(self):
        """主题热切换后重刷画布与日志配色，并重绘轨迹。只改外观。"""
        try:
            self.canvas.configure(bg=T.PLOT_BG)
            T.style_log_text(self.log, height=int(self.log.cget('height')))
            self.draw()
        except Exception:
            pass

    def shutdown(self):
        if self.closed:
            return
        self.closed = True
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None
        self.disconnect()

    def close(self):
        self.shutdown()
        self.window.destroy()


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    root = tk.Tk()
    app = App(root)
    root.protocol('WM_DELETE_WINDOW', app.close)
    T.set_icon(root)
    root.update_idletasks()
    T.dark_titlebar(root)
    root.mainloop()


if __name__ == '__main__':
    main()
