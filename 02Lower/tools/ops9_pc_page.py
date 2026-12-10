# -*- coding: utf-8 -*-
import csv
import queue
import re
import threading
import time
from collections import deque
from datetime import datetime
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

# ── Color tokens (One Dark-inspired) ─────────────────────────────────────────
BG        = '#1e2128'   # window / outermost background
SURFACE   = '#282c34'   # card / panel surface
RAISED    = '#2f3340'   # button / entry surface
BORDER    = '#3d4152'   # border / divider
TEXT      = '#abb2bf'   # body text  (WCAG AA on SURFACE)
TEXT_DIM  = '#5c6370'   # muted / placeholder
ACCENT    = '#61afef'   # primary accent – blue
SUCCESS   = '#98c379'   # running / ok – green
WARNING   = '#e5c07b'   # calibrating / warn – amber
DANGER    = '#e06c75'   # error – red
TRAJ_LINE = '#61afef'   # trajectory stroke
TRAJ_HEAD = '#e06c75'   # current-position dot
GRID_CLR  = '#2a2f3a'   # canvas grid lines

FONT_MONO   = ('Consolas', 11)
FONT_VAL    = ('Consolas', 20, 'bold')
FONT_LBL    = ('Microsoft YaHei UI', 8)
FONT_STATUS = ('Microsoft YaHei UI', 11)
FONT_BTN    = ('Microsoft YaHei UI', 9)
FONT_LOG    = ('Consolas', 9)

POSE_RE = re.compile(
    r'X=([-+]?\d+\.(?:\d{3}|\d)),Y=([-+]?\d+\.(?:\d{3}|\d)),'
    r'A=([-+]?\d+\.(?:\d{3}|\d)),N=(\d+),C=(\d{3})')
IMU_RE = re.compile(
    r'IMU,GZ=(-?\d+(?:\.\d)?),B=(-?\d+(?:\.\d)?),T=(-?\d+(?:\.\d)?),'
    r'K=(-?\d+(?:\.\d)?),N=(\d+),C=(\d{3})')
CSV_HEADER = ['time', 'x_mm', 'y_mm', 'yaw_deg',
              'gz_dps', 'bias_dps', 'temp_c', 'kf_variance', 'seq', 'crc']
STATE_NAMES = {'WAIT': '等待开始定位', 'CALIBRATING': '等待 HWT101 有效数据',
               'RUNNING': '定位运行中', 'ERROR': '定位启动失败'}
HW_CAL_NAMES = {0: '空闲', 1: '正在启动', 2: '校准中', 3: '正在停止',
                4: '已完成', 5: '已取消', 6: '发送失败'}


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
        for key, name in [('N', '时隙'), ('TX', '已发送'), ('DROP', '本地丢帧'),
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
    style = ttk.Style(root)
    style.theme_use('clam')

    root.configure(bg=BG)
    style.configure('.',
        background=BG, foreground=TEXT,
        bordercolor=BORDER, darkcolor=SURFACE, lightcolor=SURFACE,
        troughcolor=SURFACE, selectbackground=ACCENT, selectforeground=BG,
        font=FONT_BTN)

    style.configure('TFrame', background=BG)
    style.configure('Card.TFrame', background=SURFACE, relief='flat')

    style.configure('TLabel', background=BG, foreground=TEXT)
    style.configure('Card.TLabel', background=SURFACE, foreground=TEXT)
    style.configure('Muted.TLabel', background=SURFACE, foreground=TEXT_DIM, font=FONT_LBL)
    style.configure('Value.TLabel', background=SURFACE, foreground=TEXT, font=FONT_VAL)

    style.configure('TEntry',
        fieldbackground=RAISED, foreground=TEXT,
        insertcolor=TEXT, bordercolor=BORDER, lightcolor=BORDER,
        darkcolor=BORDER, relief='flat', padding=(6, 4))
    style.map('TEntry', bordercolor=[('focus', ACCENT)])

    for name, fg in [('Accent.TButton', ACCENT), ('Success.TButton', SUCCESS),
                     ('Danger.TButton', DANGER), ('Warn.TButton', WARNING),
                     ('TButton', TEXT)]:
        style.configure(name,
            background=RAISED, foreground=fg, bordercolor=BORDER,
            focusthickness=2, focuscolor=ACCENT, padding=(10, 5), relief='flat')
        style.map(name,
            background=[('active', BORDER), ('pressed', BG)],
            relief=[('pressed', 'flat')])

    style.configure('TCombobox',
        fieldbackground=RAISED, foreground=TEXT,
        background=RAISED, arrowcolor=TEXT_DIM,
        bordercolor=BORDER, lightcolor=BORDER, darkcolor=BORDER)
    style.map('TCombobox', fieldbackground=[('readonly', RAISED)])

    style.configure('Separator.TFrame', background=BORDER)

    root.option_add('*TCombobox*Listbox.background', RAISED)
    root.option_add('*TCombobox*Listbox.foreground', TEXT)
    root.option_add('*TCombobox*Listbox.selectBackground', ACCENT)
    root.option_add('*TCombobox*Listbox.font', FONT_BTN)


# ── App ───────────────────────────────────────────────────────────────────────

class App:
    def __init__(self, root, *, embedded=False):
        self.root = root
        self.window = root.winfo_toplevel()
        self.closed = False
        self.after_id = None
        if not embedded:
            self.window.title('OPS9 定位与 HWT101 监控')
            self.window.geometry('1200x800')
            self.window.minsize(900, 640)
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

        self._build_ui()
        self.after_id = self.root.after(100, self.poll)

    # ── UI construction ───────────────────────────────────────────────────────

    def _build_ui(self):
        root = self.root

        # ── Top bar: connection controls ──────────────────────────────────────
        topbar = tk.Frame(root, bg=SURFACE, pady=0)
        topbar.pack(fill='x')

        inner_top = tk.Frame(topbar, bg=SURFACE)
        inner_top.pack(fill='x', padx=12, pady=8)

        # App title
        tk.Label(inner_top, text='OPS9 监控', bg=SURFACE, fg=ACCENT,
                 font=('Microsoft YaHei UI', 13, 'bold')).pack(side='left', padx=(0, 20))

        # Serial port
        tk.Label(inner_top, text='串口', bg=SURFACE, fg=TEXT_DIM,
                 font=FONT_LBL).pack(side='left')
        self.port_var = tk.StringVar(value='COM3')
        self.port_combo = ttk.Combobox(inner_top, textvariable=self.port_var, width=10,
                                       style='TCombobox')
        self.port_combo.pack(side='left', padx=(4, 2))
        ttk.Button(inner_top, text='↺', width=3,
                   command=self._scan_ports).pack(side='left', padx=(0, 10))

        # Baud rate
        tk.Label(inner_top, text='波特率', bg=SURFACE, fg=TEXT_DIM,
                 font=FONT_LBL).pack(side='left')
        self.baud_var = tk.StringVar(value='115200')
        ttk.Combobox(inner_top, textvariable=self.baud_var,
                     values=['9600','19200','38400','57600','115200','230400','460800','921600'],
                     width=9, style='TCombobox').pack(side='left', padx=(4, 12))

        # Connect / Disconnect
        self.btn_connect = ttk.Button(inner_top, text='连接', style='Accent.TButton',
                                      command=self.connect)
        self.btn_connect.pack(side='left', padx=2)
        self.btn_disconnect = ttk.Button(inner_top, text='断开', style='Danger.TButton',
                                         command=self.disconnect)
        self.btn_disconnect.pack(side='left', padx=2)

        # Status indicator (right-aligned)
        status_line = tk.Frame(topbar, bg=SURFACE)
        status_line.pack(fill='x', padx=12, pady=(0, 6))
        self.status_dot = tk.Canvas(status_line, width=12, height=12,
                                    bg=SURFACE, highlightthickness=0)
        self.status_dot.pack(side='left', padx=(0, 4))
        self._dot_id = self.status_dot.create_oval(2, 2, 10, 10, fill=DANGER, outline='')
        self.state = tk.StringVar(value='未连接')
        status_label = tk.Label(status_line, textvariable=self.state, bg=SURFACE, fg=TEXT,
                               font=FONT_STATUS, anchor='w', justify='left')
        status_label.pack(side='left', fill='x', expand=True)
        status_line.bind('<Configure>', lambda event: status_label.configure(wraplength=max(300, event.width - 30)))

        # Divider
        tk.Frame(root, bg=BORDER, height=1).pack(fill='x')

        # ── Action bar ────────────────────────────────────────────────────────
        actbar = tk.Frame(root, bg=BG)
        actbar.pack(fill='x', padx=12, pady=6)

        btn_defs = [
            ('开始定位',  'Success.TButton', lambda: self.send('START\r\n')),
            ('停止定位',  'Danger.TButton',  lambda: self.send('STOP\r\n')),
            ('陀螺仪校准','Warn.TButton',    self.start_imu_cal),
            ('取消校准',  'TButton',         self.cancel_imu_cal),
            ('查询状态',  'TButton',         lambda: self.send('STATUS\r\n')),
            ('清零轨迹',  'TButton',         self.clear),
            ('开始记录',  'Accent.TButton',  self.start_record),
            ('停止记录',  'TButton',         self.stop_record),
            ('导出 CSV',  'TButton',         self.export),
        ]
        for text, style, fn in btn_defs:
            ttk.Button(actbar, text=text, style=style, command=fn).pack(side='left', padx=2)

        # ── Metrics cards ─────────────────────────────────────────────────────
        cards_frame = tk.Frame(root, bg=BG)
        cards_frame.pack(fill='x', padx=12, pady=(0, 6))

        self.vars = {}
        metrics = [
            ('X', 'mm'), ('Y', 'mm'), ('航向', '°'), ('Z角速度', '°/s'),
            ('零偏', '°/s'), ('温度', '°C'), ('KF方差', ''), ('帧率', 'Hz'), ('丢帧', ''),
        ]
        for column in range(5):
            cards_frame.columnconfigure(column, weight=1, uniform='metric')
        for index, (key, unit) in enumerate(metrics):
            card = tk.Frame(cards_frame, bg=SURFACE, padx=10, pady=8)
            card.grid(row=index // 5, column=index % 5, sticky='nsew', padx=3, pady=3)
            label_text = f'{key}  {unit}' if unit else key
            tk.Label(card, text=label_text, bg=SURFACE, fg=TEXT_DIM,
                     font=FONT_LBL).pack(anchor='w')
            var = tk.StringVar(value='--')
            self.vars[key] = var
            tk.Label(card, textvariable=var, bg=SURFACE, fg=TEXT,
                     font=FONT_VAL).pack(anchor='e')

        # Map old key names used by parse() to the shorter card keys
        self._key_map = {
            'X(mm)': 'X', 'Y(mm)': 'Y', '航向(°)': '航向',
            'Z角速度(°/s)': 'Z角速度', '零偏(°/s)': '零偏',
            '温度(°C)': '温度', 'KF方差': 'KF方差',
            '帧率(Hz)': '帧率', '丢帧': '丢帧',
        }

        # ── Main pane: trajectory canvas + log ───────────────────────────────
        pane = tk.PanedWindow(root, orient='vertical', bg=BG,
                              sashwidth=4, sashrelief='flat',
                              handlesize=0)
        pane.pack(fill='both', expand=True, padx=12, pady=(0, 8))

        # Canvas with dark background and grid
        canvas_frame = tk.Frame(pane, bg=SURFACE)
        self.canvas = tk.Canvas(canvas_frame, bg=SURFACE, highlightthickness=0)
        self.canvas.pack(fill='both', expand=True, padx=1, pady=1)
        pane.add(canvas_frame, minsize=200, height=420)

        self.points = []
        self.canvas.bind('<Configure>', lambda _: self._schedule_redraw())

        # Log panel
        log_frame = tk.Frame(pane, bg=SURFACE)
        log_scroll = ttk.Scrollbar(log_frame, orient='vertical')
        self.log = tk.Text(log_frame, height=7, bg=SURFACE, fg=TEXT,
                           insertbackground=TEXT, selectbackground=ACCENT,
                           font=FONT_LOG, relief='flat', padx=6, pady=4,
                           yscrollcommand=log_scroll.set, state='normal')
        log_scroll.configure(command=self.log.yview)
        log_scroll.pack(side='right', fill='y')
        self.log.pack(fill='both', expand=True)
        # Tag colours for log lines
        self.log.tag_config('rx',  foreground=TEXT_DIM)
        self.log.tag_config('tx',  foreground=ACCENT)
        self.log.tag_config('err', foreground=DANGER)
        self.log.tag_config('ok',  foreground=SUCCESS)
        pane.add(log_frame, minsize=80, height=150)

        # Initial port scan
        self._scan_ports()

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
        self.vars['丢帧'].set('0')

    # ── Connection ────────────────────────────────────────────────────────────

    def connect(self):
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

    # ── External source（数据由底盘链路 0x03 帧转发过来） ─────────────────────

    def feed_line(self, raw):
        """底盘链路转发来的一行 OPS 原文（bytes 或 str）。"""
        if not self._connected:
            return
        text = (raw.decode('ascii', 'ignore') if isinstance(raw, (bytes, bytearray))
                else str(raw)).strip('\r\n')
        if not text:
            return
        self.q.put((self.connection_id, 'line', text, time.monotonic(), datetime.now()))

    def attach_external(self):
        """不打开 OPS 串口，改为跟随底盘链路。"""
        self.connection_id += 1
        self.reset_stream()
        self._connected = True
        self._set_dot(SUCCESS)
        self.state.set('跟随底盘串口')

    def detach_external(self):
        self.connection_id += 1
        self._connected = False
        self.reset_stream()
        self._set_dot(DANGER)
        self.state.set('未连接')

    def send(self, command):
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
        self.append_log('RX ' + line, 'rx')
        now = time.monotonic() if arrived_at is None else arrived_at
        status = translate_status(line)
        if status is not None:
            self.state.set(status)
            # Update dot color based on status keywords
            if '运行' in status or '完成' in status or '已停止' in status:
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
            self.vars['丢帧'].set(str(self.stats.missing_frames))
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

        # Grid
        grid_step = 80
        for gx in range(0, w, grid_step):
            c.create_line(gx, 0, gx, h, fill=GRID_CLR, width=1)
        for gy in range(0, h, grid_step):
            c.create_line(0, gy, w, gy, fill=GRID_CLR, width=1)

        if not self.points:
            c.create_text(w // 2, h // 2, text='无轨迹数据',
                          fill=TEXT_DIM, font=('Microsoft YaHei UI', 13))
            return

        margin = 30
        xs, ys = zip(*self.points)
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        span_x = max(max_x - min_x, 1)
        span_y = max(max_y - min_y, 1)
        scale = min((w - 2 * margin) / span_x, (h - 2 * margin) / span_y)

        def to_canvas(x, y):
            cx = margin + (x - min_x) * scale
            cy = h - margin - (y - min_y) * scale
            return cx, cy

        # Trajectory line
        flat = [v for pt in self.points for v in to_canvas(*pt)]
        if len(flat) >= 4:
            c.create_line(*flat, fill=TRAJ_LINE, width=2,
                          smooth=True, splinesteps=12)

        # Current position dot
        px, py = to_canvas(*self.points[-1])
        r = 6
        c.create_oval(px - r, py - r, px + r, py + r,
                      fill=TRAJ_HEAD, outline=BG, width=2)

        # Axis labels
        c.create_text(w - 4, h - 4,
                      text=f'X: {format_value(self.points[-1][0])} mm  '
                           f'Y: {format_value(self.points[-1][1])} mm',
                      fill=TEXT_DIM, font=FONT_LOG, anchor='se')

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
    root.mainloop()


if __name__ == '__main__':
    main()
