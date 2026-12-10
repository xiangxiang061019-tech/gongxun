# -*- coding: utf-8 -*-
"""02Lower RK 协议可视化上位机（串口调试 / 遥控 / 状态监视）。

用法:
    pip install pyserial
    python rk_upper_gui.py
    python rk_upper_gui.py --selftest

接线（115200 8N1，共地；必须与下位机 USART1 配置一致）:
    USB-TTL RX  <-  板 PA9  (USART1 TX)
    USB-TTL TX  ->  板 PA10 (USART1 RX)
    USB-TTL GND <-> 板 GND

协议（见 App/rk_protocol.h / App/rk_link.c）:
    帧: A5 5A ver(01) type seq(u16 LE) len(u16 LE) payload crc16(u16 LE)
    CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, 覆盖 ver..payload 末尾
    下行 0x01 (16B): vx(i32 LE mm/s) vy(i32 LE mm/s) yaw(i32 LE mdeg/s) flags(b0 使能, b1 急停) +3 保留
    下行 0x02 (16B): x(i32 LE mm) y(i32 LE mm) goal_id(u32 LE) flags +3 保留
    上行 0x81 (48B): 38B 轮速状态后追加 x(i32) y(i32) nav_state(u8) ops_flags(u8)
    坐标与 OPS 页面一致: X=OPS 原始 Y，Y=OPS 原始 X，原点为 OPS START，单位 mm。
    同时兼容旧版 28B/38B 状态帧；旧固件不开放目标坐标控制。
"""

import math
import sys
import time
from collections import deque
from pathlib import Path

# Protocol checks also run on Python installations without a Tk runtime.
try:
    import tkinter as tk
    from tkinter import messagebox, ttk
except ImportError:
    tk = messagebox = ttk = None

# Keep the recovered app's serial dependency beside it, without changing the
# user's global Python installation.
_vendor = Path(__file__).resolve().parent / "vendor"
if _vendor.is_dir():
    sys.path.insert(0, str(_vendor))

try:
    import serial
    from serial.tools import list_ports
except Exception:
    serial = None
    list_ports = None

SOF0 = 0xA5
SOF1 = 0x5A
PROTOCOL_VERSION = 0x01
MSG_CMD_VELOCITY = 0x01
MSG_CMD_TARGET = 0x02
MSG_OPS_TEXT = 0x03
MSG_OPS_CMD = 0x04
MSG_CHASSIS_STATUS = 0x81
MAX_PAYLOAD = 96
HEADER_SIZE = 8
CMD_PAYLOAD_SIZE = 16
KIN_VARIANT_MAGIC = 0xA5
STATUS_LEGACY_PAYLOAD_SIZE = 28
STATUS_RPM_PAYLOAD_SIZE = 38
STATUS_PAYLOAD_SIZE = 48
STATUS_ACTUAL_RPM_OFFSET = STATUS_LEGACY_PAYLOAD_SIZE
STATUS_ACTUAL_VALID_MASK_OFFSET = STATUS_ACTUAL_RPM_OFFSET + 8

FLAG_LINK_ALIVE = 0x0001
FLAG_ENABLED = 0x0002
FLAG_EMERGENCY_STOP = 0x0004
FLAG_SAFE_STOPPED = 0x0008
FLAG_MOTOR_READY = 0x0010
FLAG_OPS_VALID = 0x0020
FLAG_NAV_ACTIVE = 0x0040
FLAG_NAV_ARRIVED = 0x0080
FLAG_NAV_FAULT = 0x0100

OPS_FLAG_POSE_VALID = 0x01
OPS_FLAG_READY = 0x02
NAV_IDLE = 0
NAV_ACTIVE = 1
NAV_ARRIVED = 2
NAV_CANCELLED = 3
NAV_POSE_LOST = 4
NAV_TIMEOUT = 5
NAV_INVALID = 6
NAV_TERMINAL_STATES = frozenset((NAV_ARRIVED, NAV_CANCELLED, NAV_POSE_LOST, NAV_TIMEOUT, NAV_INVALID))
NAV_NAMES = {
    NAV_IDLE: "空闲", NAV_ACTIVE: "前往目标", NAV_ARRIVED: "已到达",
    NAV_CANCELLED: "已取消", NAV_POSE_LOST: "定位丢失", NAV_TIMEOUT: "导航超时",
    NAV_INVALID: "目标无效",
}

CMD_FLAG_ENABLE = 0x01
CMD_FLAG_ESTOP = 0x02

FLAG_INFO = (
    (FLAG_LINK_ALIVE, "指令在线"),
    (FLAG_ENABLED, "已使能"),
    (FLAG_EMERGENCY_STOP, "急停"),
    (FLAG_SAFE_STOPPED, "已停机"),
    (FLAG_MOTOR_READY, "电机就绪"),
    (FLAG_OPS_VALID, "OPS 有效"),
    (FLAG_NAV_ACTIVE, "导航中"),
    (FLAG_NAV_ARRIVED, "已到达"),
    (FLAG_NAV_FAULT, "导航故障"),
)

WHEEL_RADIUS_MM = 30.0
HALF_LENGTH_MM = 150.0
HALF_WIDTH_MM = 150.0
SAFE_MAX_RPM = 3000

WHEEL_NAMES = ("FL", "FR", "RR", "RL")
WHEEL_COLORS = ("#e74c3c", "#3498db", "#2ecc71", "#f1c40f")
PLOT_SAMPLES = 300
TX_PERIOD_S = 0.05
STATUS_TIMEOUT_S = 2.5
TARGET_ACK_TIMEOUT_S = 1.0
TARGET_COORD_LIMIT_MM = 1000000

KEY_SPEED_MM_S = 500
KEY_YAW_DEG_S = 120


def calculate_wheel_rpm(vx_mm_s, vy_mm_s, yaw_deg_s):
    """Match 02Lower/APP/chassis.c, including proportional saturation."""
    scale = 60.0 / (2.0 * math.pi * WHEEL_RADIUS_MM)
    yaw_mm_s = yaw_deg_s * math.pi / 180.0 * (HALF_LENGTH_MM + HALF_WIDTH_MM)
    raw = (
        (vx_mm_s - vy_mm_s - yaw_mm_s) * scale,
        (vx_mm_s + vy_mm_s + yaw_mm_s) * scale,
        (vx_mm_s - vy_mm_s + yaw_mm_s) * scale,
        (vx_mm_s + vy_mm_s - yaw_mm_s) * scale,
    )
    peak = max(abs(value) for value in raw)
    factor = min(1.0, SAFE_MAX_RPM / peak) if peak else 1.0
    return [
        int(value * factor + (0.5 if value >= 0.0 else -0.5))
        for value in raw
    ]


def display_rpm_limit(values):
    """Expand the display range so plotted and labelled values remain exact."""
    peak = max((abs(value) for value in values if value is not None), default=0)
    return max(300, math.ceil(peak / 100.0) * 100)


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_velocity_frame(seq, vx_mm_s, vy_mm_s, yaw_mdeg_s, enabled, estop, kin_variant=None):
    """kin_variant=None 时保留字节全 0，固件用 CHASSIS_KIN_VARIANT_DEFAULT；
    指定 0..15 时 payload[13]=变体、payload[14]=0xA5 魔法字，固件按本帧切换运动学。"""
    payload = bytearray()
    payload += int(vx_mm_s).to_bytes(4, "little", signed=True)
    payload += int(vy_mm_s).to_bytes(4, "little", signed=True)
    payload += int(yaw_mdeg_s).to_bytes(4, "little", signed=True)
    flags = 0
    if enabled:
        flags |= CMD_FLAG_ENABLE
    if estop:
        flags |= CMD_FLAG_ESTOP
    if kin_variant is None:
        payload += bytes([flags, 0, 0, 0])
    else:
        payload += bytes([flags, int(kin_variant) & 0x0F, KIN_VARIANT_MAGIC, 0])
    return _build_frame(MSG_CMD_VELOCITY, seq, payload)


def build_target_frame(seq, x_mm, y_mm, goal_id, enabled, estop):
    """Encode one target; repeat the same goal_id for its 20 Hz heartbeat."""
    payload = bytearray()
    payload += int(x_mm).to_bytes(4, "little", signed=True)
    payload += int(y_mm).to_bytes(4, "little", signed=True)
    payload += int(goal_id).to_bytes(4, "little", signed=False)
    flags = (CMD_FLAG_ENABLE if enabled else 0) | (CMD_FLAG_ESTOP if estop else 0)
    payload += bytes([flags, 0, 0, 0])
    return _build_frame(MSG_CMD_TARGET, seq, payload)


def _build_frame(frame_type, seq, payload):
    header = (
        bytes([SOF0, SOF1, PROTOCOL_VERSION, frame_type])
        + (seq & 0xFFFF).to_bytes(2, "little")
        + len(payload).to_bytes(2, "little")
    )
    crc = crc16_ccitt(header[2:] + payload)
    return header + bytes(payload) + crc.to_bytes(2, "little")


def parse_status(payload):
    if len(payload) < STATUS_LEGACY_PAYLOAD_SIZE:
        return None
    status = {
        "uptime_ms": int.from_bytes(payload[0:4], "little"),
        "rpm": [
            int.from_bytes(payload[4 + i * 2:6 + i * 2], "little", signed=True)
            for i in range(4)
        ],
        "flags": int.from_bytes(payload[12:14], "little"),
        "last_seq": int.from_bytes(payload[14:16], "little"),
        "valid": int.from_bytes(payload[16:20], "little"),
        "bad": int.from_bytes(payload[20:24], "little"),
        "overruns": int.from_bytes(payload[24:26], "little"),
        "uart_errors": int.from_bytes(payload[26:28], "little"),
        # The legacy frame has no actual-speed fields. Keep zeroes in the
        # array and use the mask to make that absence explicit to the UI.
        "actual_rpm_x10": [0, 0, 0, 0],
        "actual_valid_mask": 0,
        "navigation_supported": False,
        "x_mm": None,
        "y_mm": None,
        "nav_state": None,
        "ops_flags": 0,
        "pose_valid": False,
        "ops_ready": False,
    }
    if len(payload) >= STATUS_RPM_PAYLOAD_SIZE:
        status["actual_rpm_x10"] = [
            int.from_bytes(
                payload[STATUS_ACTUAL_RPM_OFFSET + i * 2:STATUS_ACTUAL_RPM_OFFSET + i * 2 + 2],
                "little",
                signed=True,
            )
            for i in range(4)
        ]
        status["actual_valid_mask"] = int.from_bytes(
            payload[STATUS_ACTUAL_VALID_MASK_OFFSET:STATUS_ACTUAL_VALID_MASK_OFFSET + 2],
            "little",
        )
        status["actual_rpm"] = [
            value / 10.0 if status["actual_valid_mask"] & (1 << i) else None
            for i, value in enumerate(status["actual_rpm_x10"])
        ]
    else:
        status["actual_rpm"] = [None, None, None, None]
    if len(payload) >= STATUS_PAYLOAD_SIZE:
        status.update(
            navigation_supported=True,
            x_mm=int.from_bytes(payload[38:42], "little", signed=True),
            y_mm=int.from_bytes(payload[42:46], "little", signed=True),
            nav_state=payload[46],
            ops_flags=payload[47],
            pose_valid=bool(payload[47] & OPS_FLAG_POSE_VALID),
            ops_ready=bool(payload[47] & OPS_FLAG_READY),
        )
    return status


class FrameParser:
    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.bad_versions = 0

    def feed(self, data):
        self.buf.extend(data)
        frames = []
        while True:
            idx = self.buf.find(b"\xa5\x5a")
            if idx < 0:
                if len(self.buf) and self.buf[-1] == SOF0:
                    del self.buf[:-1]
                else:
                    self.buf.clear()
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < HEADER_SIZE:
                break
            length = int.from_bytes(self.buf[6:8], "little")
            if length > MAX_PAYLOAD:
                del self.buf[0]
                continue
            total = HEADER_SIZE + length + 2
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            calc = crc16_ccitt(frame[2:HEADER_SIZE + length])
            recv = int.from_bytes(frame[HEADER_SIZE + length:total], "little")
            if frame[2] != PROTOCOL_VERSION:
                self.bad_versions += 1
                del self.buf[0]
                continue
            if calc != recv:
                self.crc_errors += 1
                del self.buf[0]
                continue
            frames.append((frame[3], frame[HEADER_SIZE:HEADER_SIZE + length]))
            del self.buf[:total]
        return frames


class App:
    def __init__(self, root, *, embedded=False):
        self.root = root
        self.window = root.winfo_toplevel()
        self.closed = False
        self.after_id = None
        self.focus_after_id = None
        self.active = True
        self.ser = None
        self.parser = FrameParser()
        self.seq = 0
        self.tx_count = 0
        self.rx_count = 0
        self.last_rx_time = 0.0
        self.last_tx_time = 0.0
        self.last_plot_time = 0.0
        self.estop_state = False
        self.history = deque(maxlen=PLOT_SAMPLES)
        self.pressed_keys = set()
        self.rx_bytes = 0
        self.first_byte_time = 0.0
        self.warned_no_frame = False
        self.last_status = None
        self.goal = None
        self.goal_first_seq = None
        self.goal_start_time = 0.0
        self.goal_acknowledged = False
        self.goal_id = (time.time_ns() & 0xFFFFFFFF) or 1
        self._updating_manual = False
        self.ops_text_cb = None      # 收到 0x03（OPS 原文行）时的回调：fn(bytes)
        self.ops_cmd_tx_count = 0
        self.kin_variant = None      # None=用固件默认变体；0..15=本帧显式指定

        if not embedded:
            self.window.title("底盘上位机 · 02Lower (RK 协议)")
            self.window.minsize(1000, 720)
        self._build_ui()
        self.refresh_ports()
        if not embedded:
            self.window.protocol("WM_DELETE_WINDOW", self.on_close)
            self.window.bind("<KeyPress>", self.on_key_press)
            self.window.bind("<KeyRelease>", self.on_key_release)
            self.window.bind("<FocusOut>", self._schedule_focus_release, add="+")
        self.after_id = self.root.after(15, self.tick)

    def _build_ui(self):
        top = ttk.LabelFrame(self.root, text="串口")
        top.pack(fill="x", padx=8, pady=(8, 4))

        ttk.Label(top, text="端口:").grid(row=0, column=0, padx=(8, 2), pady=6)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=12, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=2)
        ttk.Button(top, text="刷新", width=6, command=self.refresh_ports).grid(row=0, column=2, padx=4)

        ttk.Label(top, text="波特率:").grid(row=0, column=3, padx=(12, 2))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(
            top,
            textvariable=self.baud_var,
            width=10,
            state="normal",
            values=("9600", "57600", "115200", "230400", "460800", "490000", "921600"),
        ).grid(row=0, column=4, padx=2)

        self.connect_button = ttk.Button(top, text="连接", width=10, command=self.toggle_connection)
        self.connect_button.grid(row=0, column=5, padx=10)

        self.link_chip = tk.Label(top, text="未连接", bg="#555555", fg="white", width=10)
        self.link_chip.grid(row=0, column=6, padx=4)

        body = ttk.Frame(self.root)
        body.pack(fill="both", expand=True, padx=8, pady=4)

        left = ttk.LabelFrame(body, text="运动控制")
        left.pack(side="left", fill="y", padx=(0, 6))

        self.enable_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(left, text="使能（勾选后允许运动）", variable=self.enable_var, command=self.on_enable_changed).pack(
            anchor="w", padx=8, pady=(8, 2)
        )

        self.estop_button = tk.Button(
            left, text="急停", width=26, relief="raised", command=self.toggle_estop
        )
        self.estop_button.pack(anchor="w", padx=8, pady=4)

        self.var_vx = tk.IntVar(value=0)
        self.var_vy = tk.IntVar(value=0)
        self.var_yaw = tk.IntVar(value=0)

        tk.Scale(
            left, label="前进 vx (mm/s)", from_=-1500, to=1500, resolution=10,
            orient="horizontal", length=300, variable=self.var_vx, command=self.on_manual_changed,
        ).pack(padx=8, pady=2)
        tk.Scale(
            left, label="左移 vy (mm/s)", from_=-1500, to=1500, resolution=10,
            orient="horizontal", length=300, variable=self.var_vy, command=self.on_manual_changed,
        ).pack(padx=8, pady=2)
        tk.Scale(
            left, label="旋转 yaw (°/s，逆时针为正)", from_=-300, to=300, resolution=1,
            orient="horizontal", length=300, variable=self.var_yaw, command=self.on_manual_changed,
        ).pack(padx=8, pady=2)

        row = ttk.Frame(left)
        row.pack(fill="x", padx=8, pady=4)
        ttk.Button(row, text="全部回零", command=self.zero_all).pack(side="left")
        self.teleop_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="键盘点动", variable=self.teleop_var, command=self.on_teleop_toggle).pack(
            side="left", padx=8
        )

        ttk.Label(left, text="键盘: W/S 前后  A/D 左右  Q/E 旋转", foreground="#555").pack(
            anchor="w", padx=8
        )
        self.preview_label = ttk.Label(left, text="预计轮速: --", foreground="#333", wraplength=310)
        self.preview_label.pack(anchor="w", padx=8, pady=(4, 8))

        kin_row = ttk.Frame(left)
        kin_row.pack(fill="x", padx=8, pady=(0, 8))
        ttk.Label(kin_row, text="运动学变体:").pack(side="left")
        self.kin_variant_var = tk.StringVar(value="固件默认")
        self.kin_combo = ttk.Combobox(
            kin_row,
            textvariable=self.kin_variant_var,
            values=["固件默认"] + [str(i) for i in range(16)],
            width=8,
            state="readonly",
        )
        self.kin_combo.pack(side="left", padx=(4, 0))
        self.kin_combo.bind("<<ComboboxSelected>>", lambda _e: self.on_kin_variant_change())
        ttk.Label(kin_row, text="0=标准X", foreground="#777").pack(side="left", padx=(6, 0))

        target_box = ttk.LabelFrame(left, text="目标坐标 · mm")
        target_box.pack(fill="x", padx=8, pady=(0, 8))
        self.target_x_var = tk.StringVar(value="0")
        self.target_y_var = tk.StringVar(value="0")
        ttk.Label(target_box, text="X:").grid(row=0, column=0, padx=(8, 3), pady=6)
        ttk.Entry(target_box, textvariable=self.target_x_var, width=12).grid(row=0, column=1)
        ttk.Label(target_box, text="Y:").grid(row=0, column=2, padx=(8, 3))
        ttk.Entry(target_box, textvariable=self.target_y_var, width=12).grid(row=0, column=3, padx=(0, 8))
        self.target_button = ttk.Button(target_box, text="前往目标", command=self.start_target, state="disabled")
        self.target_button.grid(row=1, column=0, columnspan=2, padx=8, pady=(0, 6), sticky="ew")
        self.cancel_target_button = ttk.Button(target_box, text="取消目标", command=self.cancel_target, state="disabled")
        self.cancel_target_button.grid(row=1, column=2, columnspan=2, padx=8, pady=(0, 6), sticky="ew")
        ttk.Label(target_box, text="原点: OPS START；X=OPS Y，Y=OPS X", wraplength=300).grid(
            row=2, column=0, columnspan=4, padx=8, pady=(0, 4), sticky="w"
        )
        self.target_hint_label = ttk.Label(target_box, text="请连接底盘", wraplength=300, foreground="#666")
        self.target_hint_label.grid(row=3, column=0, columnspan=4, padx=8, pady=(0, 6), sticky="w")

        right = ttk.LabelFrame(body, text="底盘状态")
        right.pack(side="left", fill="both", expand=True)

        chips = ttk.Frame(right)
        chips.pack(fill="x", padx=8, pady=(8, 2))
        self.flag_chips = {}
        for index, (bit, name) in enumerate(FLAG_INFO):
            chip = tk.Label(chips, text=name, bg="#555555", fg="white", width=8)
            chip.grid(row=index // 5, column=index % 5, padx=3, pady=2)
            self.flag_chips[bit] = chip

        self.pose_label = ttk.Label(right, text="当前坐标: X -- mm   Y -- mm", font=("Consolas", 11))
        self.pose_label.pack(anchor="w", padx=8, pady=(6, 0))
        self.nav_label = ttk.Label(right, text="导航状态: 等待定位状态")
        self.nav_label.pack(anchor="w", padx=8, pady=(2, 0))

        self.counters_label = ttk.Label(right, text="运行: -- s   最近序号: --", font=("Consolas", 10))
        self.counters_label.pack(anchor="w", padx=8, pady=(6, 0))
        self.stats_label = ttk.Label(right, text="有效: --   坏帧: --   溢出: --   串口错误: --", font=("Consolas", 10))
        self.stats_label.pack(anchor="w", padx=8, pady=(2, 0))
        self.local_label = ttk.Label(right, text="已发: 0 帧   已收: 0 帧   原始字节: 0   本地CRC错: 0", font=("Consolas", 10))
        self.local_label.pack(anchor="w", padx=8, pady=(2, 0))
        self.raw_label = ttk.Label(right, text="最近原始: —", font=("Consolas", 9), foreground="#666")
        self.raw_label.pack(anchor="w", padx=8, pady=(2, 6))

        panes = ttk.Frame(right)
        panes.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        self.bars_canvas = tk.Canvas(panes, width=430, height=200, bg="white", highlightthickness=1, highlightbackground="#bbb")
        self.bars_canvas.pack(fill="x")
        self.bars_canvas.bind("<Configure>", lambda _event: self.draw_bars(self.last_status) if self.last_status else None)
        self.plot_canvas = tk.Canvas(panes, width=600, height=200, bg="white", highlightthickness=1, highlightbackground="#bbb")
        self.plot_canvas.pack(fill="both", expand=True, pady=(6, 0))
        self.plot_canvas.bind("<Configure>", lambda _event: self.draw_plot())

        log_frame = ttk.LabelFrame(self.root, text="日志")
        log_frame.pack(fill="both", padx=8, pady=(0, 4))
        self.log_text = tk.Text(log_frame, height=6, state="disabled", font=("Consolas", 9))
        self.log_text.pack(fill="both", expand=True, padx=4, pady=4)

        status_bar = ttk.Label(
            self.root,
            text="接线: RX<-PA9  TX->PA10  GND 共地 | 板子周期上报状态帧 | 命令 20Hz 持续发送，超时无命令板子自动停机",
            foreground="#555",
        )
        status_bar.pack(fill="x", padx=8, pady=(0, 6))

    def log(self, message):
        stamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state="normal")
        self.log_text.insert("end", f"[{stamp}] {message}\n")
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 300:
            self.log_text.delete("1.0", f"{lines - 300}.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def refresh_ports(self):
        ports = []
        if list_ports is not None:
            ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        if not ports:
            self.port_var.set("")

    def toggle_connection(self):
        if self.ser is None:
            self.connect()
        else:
            self.disconnect()

    def connect(self):
        if serial is None:
            messagebox.showerror("缺少依赖", "未安装 pyserial，请先运行: pip install pyserial", parent=self.window)
            return
        port = self.port_var.get()
        if not port:
            messagebox.showwarning("提示", "未找到串口，请插入 USB-TTL 后点刷新", parent=self.window)
            return
        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            messagebox.showerror("参数错误", "波特率必须是整数", parent=self.window)
            return
        try:
            self.ser = serial.Serial(port, baud, timeout=0, write_timeout=0.5)
        except Exception as exc:
            self.ser = None
            messagebox.showerror("连接失败", f"{port}: {exc}", parent=self.window)
            self.log(f"连接失败 {port}: {exc}")
            return
        self.seq = 0
        self.tx_count = 0
        self.rx_count = 0
        self.rx_bytes = 0
        self.first_byte_time = 0.0
        self.warned_no_frame = False
        self.parser = FrameParser()
        self.history.clear()
        self.last_status = None
        self.goal = None
        self.goal_first_seq = None
        self.goal_start_time = 0.0
        self.goal_acknowledged = False
        self.enable_var.set(False)
        self.teleop_var.set(False)
        self.pressed_keys.clear()
        self._zero_manual()
        self.last_rx_time = 0.0
        self.last_tx_time = 0.0
        self.raw_label.configure(text="最近原始: —")
        self.connect_button.configure(text="断开")
        self.port_combo.configure(state="disabled")
        self.log(f"已连接 {port} @ {baud} 8N1")
        self.send_command()
        self.last_tx_time = time.monotonic()
        self.update_local_counters()
        self.update_target_controls()

    def disconnect(self, quiet=False):
        self.enable_var.set(False)
        self.pressed_keys.clear()
        self.teleop_var.set(False)
        self.cancel_target("串口断开", send_stop=False)
        if self.ser is not None:
            try:
                self.ser.write(build_velocity_frame(self.seq, 0, 0, 0, False, True))
                self.ser.flush()
            except Exception:
                pass
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.last_status = None
        self.last_rx_time = 0.0
        self.connect_button.configure(text="连接")
        self.port_combo.configure(state="readonly")
        self.flag_chips[FLAG_LINK_ALIVE].configure(bg="#555555")
        self.link_chip.configure(text="未连接", bg="#555555")
        self.pose_label.configure(text="当前坐标: X -- mm   Y -- mm")
        self.nav_label.configure(text="导航状态: 未连接")
        self.update_target_controls()
        if not quiet:
            self.log("已断开（断开前发送停机帧）")

    def toggle_estop(self):
        self.estop_state = not self.estop_state
        self.enable_var.set(False)
        self.pressed_keys.clear()
        self.zero_all()
        if self.estop_state:
            self.estop_button.configure(text="急停中 · 点击解除", bg="#c0392b", fg="white")
            self.log("急停已触发")
        else:
            self.estop_button.configure(text="急停", bg="SystemButtonFace", fg="black")
            self.log("急停已解除")

    def _zero_manual(self):
        self._updating_manual = True
        try:
            self.var_vx.set(0)
            self.var_vy.set(0)
            self.var_yaw.set(0)
            self.update_preview()
        finally:
            self._updating_manual = False

    def zero_all(self):
        self.cancel_target("全部回零")

    def on_kin_variant_change(self):
        """切换运动学变体：只影响后续速度帧的保留字节，不需要重连。"""
        text = self.kin_variant_var.get()
        if text == "固件默认":
            self.kin_variant = None
            self.log("运动学变体：使用固件默认（CHASSIS_KIN_VARIANT_DEFAULT）")
        else:
            try:
                value = int(text)
            except ValueError:
                self.kin_variant = None
                return
            self.kin_variant = value & 0x0F
            self.log("运动学变体：%d（本帧起生效，松手后重新使能）" % self.kin_variant)
        self.update_preview()

    def on_enable_changed(self):
        if not self.enable_var.get():
            self.pressed_keys.clear()
            self.cancel_target("取消使能")
        self.update_target_controls()

    def on_manual_changed(self, _value=None):
        if (not self._updating_manual and self.goal is not None
                and any((self.var_vx.get(), self.var_vy.get(), self.var_yaw.get()))):
            self.cancel_target("切换手动速度")
        self.update_preview()

    def target_start_reason(self, now=None):
        """Return why starting is blocked, using only chassis telemetry."""
        if self.ser is None or not self.ser.is_open:
            return "请连接底盘"
        if not self.active:
            return "请切换到底盘控制页面"
        if self.estop_state:
            return "请先解除急停，再勾选使能"
        if not self.enable_var.get():
            return "请先勾选使能"
        status = self.last_status
        if status is None:
            return "等待底盘状态"
        if not status["navigation_supported"]:
            return "当前固件未上报定位状态（需要 48B 状态帧）"
        now = time.monotonic() if now is None else now
        if self.last_rx_time == 0.0 or now - self.last_rx_time > STATUS_TIMEOUT_S:
            return "底盘状态丢失"
        if not (status["pose_valid"] and status["ops_ready"] and status["flags"] & FLAG_OPS_VALID):
            return "OPS 定位未就绪"
        if not status["flags"] & FLAG_MOTOR_READY:
            return "电机未就绪"
        if status["flags"] & FLAG_EMERGENCY_STOP:
            return "底盘处于急停状态"
        return ""

    def update_target_controls(self):
        reason = self.target_start_reason()
        self.target_button.configure(state="disabled" if reason else "normal")
        self.cancel_target_button.configure(state="normal" if self.goal is not None else "disabled")
        if reason:
            text = reason
        elif self.goal is not None:
            text = f"正在前往 X {self.goal[1]}，Y {self.goal[2]} mm"
        else:
            text = "定位就绪；填写整数坐标并点击前往目标"
        self.target_hint_label.configure(text=text)

    def start_target(self):
        reason = self.target_start_reason()
        if reason:
            self.log(f"无法执行目标: {reason}")
            self.update_target_controls()
            return
        try:
            x_mm = int(self.target_x_var.get().strip())
            y_mm = int(self.target_y_var.get().strip())
            if not (-TARGET_COORD_LIMIT_MM <= x_mm <= TARGET_COORD_LIMIT_MM
                    and -TARGET_COORD_LIMIT_MM <= y_mm <= TARGET_COORD_LIMIT_MM):
                raise ValueError
        except ValueError:
            messagebox.showerror(
                "坐标错误", f"X、Y 必须为整数，范围 {-TARGET_COORD_LIMIT_MM} 至 {TARGET_COORD_LIMIT_MM} mm。",
                parent=self.window,
            )
            return
        self.pressed_keys.clear()
        self.teleop_var.set(False)
        self._zero_manual()
        self.goal_id = (self.goal_id + 1) & 0xFFFFFFFF
        if self.goal_id == 0:
            self.goal_id = 1
        self.goal = (self.goal_id, x_mm, y_mm)
        self.goal_first_seq = None
        self.goal_start_time = time.monotonic()
        self.goal_acknowledged = False
        self.log(f"执行目标 X {x_mm}，Y {y_mm} mm")
        self.send_command()
        self.last_tx_time = time.monotonic()
        self.update_target_controls()

    def cancel_target(self, reason="用户取消", *, send_stop=True):
        had_goal = self.goal is not None
        self.goal = None
        self.goal_first_seq = None
        self.goal_start_time = 0.0
        self.goal_acknowledged = False
        self.pressed_keys.clear()
        self._zero_manual()
        if had_goal:
            self.log(f"目标结束: {reason}；速度已回零")
        if send_stop and self.ser is not None:
            self.send_command()
            self.last_tx_time = time.monotonic()
        self.update_target_controls()

    def goal_ack_expired(self, now=None):
        now = time.monotonic() if now is None else now
        return (self.goal is not None and not self.goal_acknowledged
                and now - self.goal_start_time >= TARGET_ACK_TIMEOUT_S)

    def on_teleop_toggle(self):
        if not self.teleop_var.get():
            self.pressed_keys.clear()
            self.zero_all()
        else:
            self.cancel_target("切换键盘点动")
            self.log("键盘点动已开启（W/S/A/D/Q/E）")

    def on_key_press(self, event):
        if not self.active or not self.teleop_var.get() or self.estop_state:
            return
        focus = self.root.focus_get()
        if isinstance(focus, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text, tk.Scale, ttk.Scale)):
            return
        key = event.keysym.lower()
        if key in {"w", "s", "a", "d", "q", "e", "up", "down", "left", "right"}:
            if self.goal is not None:
                self.cancel_target("键盘手动接管")
            self.pressed_keys.add(key)

    def on_key_release(self, event):
        self.pressed_keys.discard(event.keysym.lower())

    def apply_teleop(self):
        if not self.active or not self.teleop_var.get() or self.estop_state or self.goal is not None:
            return
        keys = self.pressed_keys
        vx = KEY_SPEED_MM_S * ((1 if ("w" in keys or "up" in keys) else 0) - (1 if ("s" in keys or "down" in keys) else 0))
        vy = KEY_SPEED_MM_S * ((1 if ("a" in keys or "left" in keys) else 0) - (1 if ("d" in keys or "right" in keys) else 0))
        yaw = KEY_YAW_DEG_S * ((1 if "q" in keys else 0) - (1 if "e" in keys else 0))
        self.var_vx.set(vx)
        self.var_vy.set(vy)
        self.var_yaw.set(yaw)
        self.update_preview()

    def update_preview(self):
        rpm = calculate_wheel_rpm(
            self.var_vx.get(), self.var_vy.get(), self.var_yaw.get()
        )
        suffix = "" if self.kin_variant is None else "   [变体 {}，轮速按固件换算]".format(self.kin_variant)
        self.preview_label.configure(
            text="预计轮速 FL {:+d}  FR {:+d}  RR {:+d}  RL {:+d} rpm{}".format(*rpm, suffix)
        )

    def tick(self):
        if self.closed:
            return
        if self.ser is not None:
            self.read_serial()
            if self.ser is None:
                self.after_id = self.root.after(15, self.tick)
                return
            self.apply_teleop()
            now = time.monotonic()
            ack_expired = self.goal_ack_expired(now)
            if self.goal is not None and (self.target_start_reason(now) or ack_expired):
                self.enable_var.set(False)
                self.teleop_var.set(False)
                self.cancel_target("目标指令确认超时" if ack_expired else "定位或通信状态丢失")
            if now - self.last_tx_time >= TX_PERIOD_S:
                self.send_command()
                if self.ser is None:
                    self.after_id = self.root.after(15, self.tick)
                    return
                self.last_tx_time = now
            self.update_link_chip(now)
            self.update_local_counters()
            self.update_target_controls()
        self.after_id = self.root.after(15, self.tick)

    def read_serial(self):
        try:
            waiting = self.ser.in_waiting
            data = self.ser.read(waiting) if waiting else b""
        except Exception as exc:
            self.log(f"串口读取异常: {exc}")
            self.disconnect()
            return
        if not data:
            return
        self.rx_bytes += len(data)
        if self.first_byte_time == 0.0:
            self.first_byte_time = time.monotonic()
        for frame_type, payload in self.parser.feed(data):
            if frame_type == MSG_CHASSIS_STATUS:
                self.on_status(parse_status(payload))
            elif frame_type == MSG_OPS_TEXT:
                if self.ops_text_cb is not None:
                    try:
                        self.ops_text_cb(payload)
                    except Exception as exc:      # 回调异常不能拖垮串口线程
                        self.log(f"OPS 文本回调异常: {exc}")
            else:
                self.log(f"收到未知类型帧 type=0x{frame_type:02X}")
        self.raw_label.configure(text="最近原始: " + " ".join(f"{b:02X}" for b in data[:20]))
        if (not self.warned_no_frame and self.rx_count == 0
                and time.monotonic() - self.first_byte_time > 2.0):
            self.warned_no_frame = True
            self.log("收到原始字节但无法成帧：波特率/信号质量/适配器问题（收到的是乱码）")

    def update_local_counters(self):
        self.local_label.configure(
            text=f"已发: {self.tx_count} 帧   已收: {self.rx_count} 帧   原始字节: {self.rx_bytes}   本地CRC错: {self.parser.crc_errors}"
        )

    def send_command(self):
        if self.ser is None or not self.ser.is_open:
            return
        if self.goal_ack_expired():
            self.enable_var.set(False)
            self.teleop_var.set(False)
            self.cancel_target("目标指令确认超时", send_stop=False)
        if self.goal is not None and self.target_start_reason():
            self.cancel_target("控制条件不满足", send_stop=False)
        enabled = self.active and self.enable_var.get() and not self.estop_state
        if self.goal is not None:
            goal_id, x_mm, y_mm = self.goal
            frame = build_target_frame(self.seq, x_mm, y_mm, goal_id, enabled, self.estop_state)
            if self.goal_first_seq is None:
                self.goal_first_seq = self.seq
        else:
            frame = build_velocity_frame(
                self.seq,
                self.var_vx.get() if enabled else 0,
                self.var_vy.get() if enabled else 0,
                self.var_yaw.get() * 1000 if enabled else 0,
                enabled,
                self.estop_state,
                self.kin_variant,
            )
        self.seq = (self.seq + 1) & 0xFFFF
        try:
            self.ser.write(frame)
            self.tx_count += 1
        except Exception as exc:
            self.log(f"发送失败: {exc}")
            self.disconnect()

    def send_ops_command(self, text):
        """把一条 ASCII 命令透传给 OPS（0x04 帧，不含 CR/LF）。返回 True = 已写串口。"""
        if self.ser is None or not self.ser.is_open:
            return False
        body = text.encode("ascii", "ignore") if isinstance(text, str) else bytes(text)
        body = body.replace(b"\r", b"").replace(b"\n", b"")
        if not body or len(body) > 32:
            return False
        frame = _build_frame(MSG_OPS_CMD, self.seq, body)
        self.seq = (self.seq + 1) & 0xFFFF
        try:
            self.ser.write(frame)
            self.ops_cmd_tx_count += 1
            return True
        except Exception as exc:
            self.log(f"OPS 命令发送失败: {exc}")
            self.disconnect()
            return False

    def update_link_chip(self, now):
        if self.ser is None:
            self.link_chip.configure(text="未连接", bg="#555555")
            return
        if self.last_rx_time == 0.0:
            self.link_chip.configure(text="等待数据", bg="#b8860b")
            return
        if now - self.last_rx_time <= STATUS_TIMEOUT_S:
            self.link_chip.configure(text="状态正常", bg="#1e8449")
        else:
            self.link_chip.configure(text="状态丢失", bg="#c0392b")

    def on_status(self, status):
        if status is None:
            return
        self.last_status = status
        self.last_rx_time = time.monotonic()
        self.rx_count += 1

        flags = status["flags"]
        for bit, chip in self.flag_chips.items():
            chip.configure(bg="#1e8449" if flags & bit else "#555555")

        if status["navigation_supported"]:
            validity = "" if status["pose_valid"] and status["ops_ready"] else "（定位无效）"
            self.pose_label.configure(text=f"当前坐标: X {status['x_mm']} mm   Y {status['y_mm']} mm {validity}")
            nav_name = NAV_NAMES.get(status["nav_state"], f"未知状态 {status['nav_state']}")
            self.nav_label.configure(text=f"导航状态: {nav_name}")
        else:
            self.pose_label.configure(text="当前坐标: 旧版固件未上报定位")
            self.nav_label.configure(text="导航状态: 不支持目标坐标")

        if self.goal_ack_expired(self.last_rx_time):
            self.enable_var.set(False)
            self.teleop_var.set(False)
            self.cancel_target("目标指令确认超时")
        if self.goal is not None:
            # Status has no goal_id. Wait until last_seq acknowledges the first
            # target frame before treating terminal states as this goal's result.
            acknowledged = (self.goal_first_seq is not None and status["last_seq"] != 0xFFFF
                            and ((status["last_seq"] - self.goal_first_seq) & 0xFFFF) < 0x8000)
            if acknowledged:
                self.goal_acknowledged = True
            if self.target_start_reason(self.last_rx_time):
                self.enable_var.set(False)
                self.teleop_var.set(False)
                self.cancel_target("定位、电机或急停状态不满足")
            elif self.goal_acknowledged and (status["nav_state"] in NAV_TERMINAL_STATES
                                    or flags & (FLAG_NAV_ARRIVED | FLAG_NAV_FAULT)):
                self.teleop_var.set(False)
                self.cancel_target(NAV_NAMES.get(status["nav_state"], "导航结束"))
        self.update_target_controls()

        last_seq = "—" if status["last_seq"] == 0xFFFF else str(status["last_seq"])
        self.counters_label.configure(
            text=f"运行: {status['uptime_ms'] / 1000.0:.1f} s   最近序号: {last_seq}"
        )
        self.stats_label.configure(
            text="有效: {}   坏帧: {}   溢出: {}   串口错误: {}".format(
                status["valid"], status["bad"], status["overruns"], status["uart_errors"]
            )
        )

        self.draw_bars(status)
        self.history.append((tuple(status["rpm"]), tuple(status["actual_rpm"])))
        now = time.monotonic()
        if now - self.last_plot_time >= 0.08:
            self.last_plot_time = now
            self.draw_plot()

    def draw_bars(self, status):
        canvas = self.bars_canvas
        canvas.delete("all")
        width = max(int(canvas["width"]), canvas.winfo_width())
        height = max(int(canvas["height"]), canvas.winfo_height())
        center = (70 + width - 170) / 2
        half = max(20, (width - 240) / 2)
        row_h = height / 4.0
        target_rpm = status["rpm"]
        actual_rpm = status["actual_rpm"]
        display_limit = display_rpm_limit(target_rpm + actual_rpm)
        for i, name in enumerate(WHEEL_NAMES):
            y = row_h * (i + 0.5)
            canvas.create_text(14, y, text=name, anchor="w", font=("Consolas", 10, "bold"))
            canvas.create_line(center, y - 14, center, y + 14, fill="#888")
            target = target_rpm[i]
            x = center + target / display_limit * half
            color = "#1e8449" if target >= 0 else "#c0392b"
            canvas.create_rectangle(center, y - 10, x, y + 10, fill=color, outline="")

            actual = actual_rpm[i]
            if actual is not None:
                actual_x = center + actual / display_limit * half
                canvas.create_line(
                    actual_x, y - 14, actual_x, y + 14,
                    fill="#222222", width=2,
                )
                actual_text = f"{actual:+.1f}"
            else:
                actual_text = "--"
            canvas.create_text(
                width - 8, y, text=f"T {target:+d}  A {actual_text}",
                anchor="e", font=("Consolas", 9),
            )
        canvas.create_text(14, height - 8, text=f"目标 T（色条）  实际 A（黑线）  ±{display_limit} rpm", anchor="w", fill="#777")

    def draw_plot(self):
        canvas = self.plot_canvas
        canvas.delete("all")
        width = canvas.winfo_width()
        height = canvas.winfo_height()
        if width <= 1:
            width = int(canvas["width"])
        if height <= 1:
            height = int(canvas["height"])
        left, right, top, bottom = 55, 8, 20, 16
        plot_w = max(1, width - left - right)
        plot_h = max(1, height - top - bottom)
        display_limit = display_rpm_limit(
            value for sample in self.history for group in sample for value in group
        )
        for level in (-display_limit, -display_limit // 2, 0, display_limit // 2, display_limit):
            y = top + (display_limit - level) / (2.0 * display_limit) * plot_h
            color = "#999" if level == 0 else "#ddd"
            canvas.create_line(left, y, left + plot_w, y, fill=color)
            canvas.create_text(left - 6, y, text=str(level), anchor="e", fill="#777", font=("Consolas", 8))
        if len(self.history) >= 2:
            step = plot_w / (PLOT_SAMPLES - 1)
            offset = PLOT_SAMPLES - len(self.history)
            for wheel in range(4):
                target_points = []
                actual_segments = []
                actual_points = []
                for i, sample in enumerate(self.history):
                    x = left + (offset + i) * step
                    target = sample[0][wheel]
                    target_y = top + (display_limit - target) / (2.0 * display_limit) * plot_h
                    target_points.extend((x, target_y))

                    actual = sample[1][wheel]
                    if actual is None:
                        if len(actual_points) >= 4:
                            actual_segments.append(actual_points)
                        actual_points = []
                    else:
                        actual_y = top + (display_limit - actual) / (2.0 * display_limit) * plot_h
                        actual_points.extend((x, actual_y))
                if len(actual_points) >= 4:
                    actual_segments.append(actual_points)

                # The command/target is dashed; feedback is solid. Invalid
                # feedback samples intentionally split the solid line.
                canvas.create_line(
                    *target_points, fill=WHEEL_COLORS[wheel], width=1, dash=(5, 3),
                )
                for segment in actual_segments:
                    canvas.create_line(*segment, fill=WHEEL_COLORS[wheel], width=2)
        for wheel, name in enumerate(WHEEL_NAMES):
            canvas.create_text(
                52 + wheel * 34, 10, text=name, anchor="w",
                fill=WHEEL_COLORS[wheel], font=("Consolas", 9, "bold"),
            )
        canvas.create_text(
            width - 8, 10, text="目标虚线 / 实际实线", anchor="e",
            fill="#555", font=("Consolas", 8),
        )

    def suspend_controls(self):
        """Release motion controls before hiding the page or leaving the window."""
        self.enable_var.set(False)
        self.teleop_var.set(False)
        self.pressed_keys.clear()
        self.zero_all()

    def _schedule_focus_release(self, _event=None):
        if not self.closed and self.focus_after_id is None:
            self.focus_after_id = self.root.after_idle(self._release_if_outside)

    def _release_if_outside(self):
        self.focus_after_id = None
        if self.closed:
            return
        focus = self.root.focus_get()
        if focus is None or focus.winfo_toplevel() is not self.window:
            self.suspend_controls()

    def shutdown(self):
        if self.closed:
            return
        self.closed = True
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None
        if self.focus_after_id is not None:
            self.root.after_cancel(self.focus_after_id)
            self.focus_after_id = None
        self.disconnect(quiet=True)

    def on_close(self):
        self.shutdown()
        self.window.destroy()


def run_selftest():
    assert calculate_wheel_rpm(100, 0, 0) == [32, 32, 32, 32]
    assert calculate_wheel_rpm(0, 100, 0) == [-32, 32, -32, 32]
    assert calculate_wheel_rpm(0, 0, 60) == [-100, 100, 100, -100]
    assert calculate_wheel_rpm(20000, 10000, 0) == [1000, 3000, 1000, 3000]
    assert display_rpm_limit([32, -32, None]) == 300
    assert display_rpm_limit([1000, 3000, -3100.1]) == 3200
    assert crc16_ccitt(b"123456789") == 0x29B1, "CRC-16/CCITT-FALSE check value"
    frame = build_velocity_frame(0, 100, 0, 0, True, False)
    assert frame.hex() == "a55a010100001000640000000000000000000000010000003fe9", frame.hex()
    target_frame = build_target_frame(0x1234, -1250, 2300, 0xFEDCBA98, True, False)
    assert target_frame[0:8] == bytes.fromhex("a55a010234121000")
    assert target_frame[8:24] == bytes.fromhex("1efbfffffc08000098badcfe01000000")
    assert int.from_bytes(target_frame[-2:], "little") == crc16_ccitt(target_frame[2:-2])
    assert build_target_frame(1, 0, 0, 7, False, True)[20:24] == b"\x02\x00\x00\x00"

    payload = bytearray(STATUS_PAYLOAD_SIZE)
    payload[0:4] = (123456).to_bytes(4, "little")
    payload[4:6] = (-123).to_bytes(2, "little", signed=True)
    payload[6:8] = (250).to_bytes(2, "little", signed=True)
    payload[12:14] = (FLAG_LINK_ALIVE | FLAG_MOTOR_READY).to_bytes(2, "little")
    payload[14:16] = (77).to_bytes(2, "little")
    payload[16:20] = (1000).to_bytes(4, "little")
    payload[20:24] = (3).to_bytes(4, "little")
    payload[28:30] = (-1205).to_bytes(2, "little", signed=True)
    payload[30:32] = (987).to_bytes(2, "little", signed=True)
    payload[32:34] = (-1).to_bytes(2, "little", signed=True)
    payload[34:36] = (0).to_bytes(2, "little", signed=True)
    payload[36:38] = (0b0011).to_bytes(2, "little")
    payload[38:42] = (-7890).to_bytes(4, "little", signed=True)
    payload[42:46] = (12345).to_bytes(4, "little", signed=True)
    payload[46] = NAV_ACTIVE
    payload[47] = OPS_FLAG_POSE_VALID | OPS_FLAG_READY
    header = bytes([SOF0, SOF1, PROTOCOL_VERSION, MSG_CHASSIS_STATUS]) + (5).to_bytes(2, "little") + (STATUS_PAYLOAD_SIZE).to_bytes(2, "little")
    status_frame = header + bytes(payload) + crc16_ccitt(header[2:] + payload).to_bytes(2, "little")

    parser = FrameParser()
    got = parser.feed(b"\x00\xff" + frame + status_frame[:9])
    assert got == [(MSG_CMD_VELOCITY, bytes(build_velocity_frame(0, 100, 0, 0, True, False)[8:24]))], got
    got = parser.feed(status_frame[9:])
    assert len(got) == 1 and got[0][0] == MSG_CHASSIS_STATUS, got
    status = parse_status(got[0][1])
    assert status["uptime_ms"] == 123456
    assert status["rpm"] == [-123, 250, 0, 0]
    assert status["actual_rpm_x10"] == [-1205, 987, -1, 0]
    assert status["actual_valid_mask"] == 0b0011
    assert status["actual_rpm"] == [-120.5, 98.7, None, None]
    assert status["flags"] == (FLAG_LINK_ALIVE | FLAG_MOTOR_READY)
    assert status["last_seq"] == 77 and status["valid"] == 1000 and status["bad"] == 3
    assert status["navigation_supported"]
    assert (status["x_mm"], status["y_mm"], status["nav_state"]) == (-7890, 12345, NAV_ACTIVE)
    assert status["pose_valid"] and status["ops_ready"]

    rpm_status = parse_status(bytes(payload[:STATUS_RPM_PAYLOAD_SIZE]))
    assert rpm_status["actual_rpm"] == [-120.5, 98.7, None, None]
    assert not rpm_status["navigation_supported"]
    assert rpm_status["x_mm"] is None and rpm_status["nav_state"] is None

    legacy_payload = bytes(payload[:STATUS_LEGACY_PAYLOAD_SIZE])
    legacy_status = parse_status(legacy_payload)
    assert legacy_status["rpm"] == [-123, 250, 0, 0]
    assert legacy_status["actual_valid_mask"] == 0
    assert legacy_status["actual_rpm"] == [None, None, None, None]
    assert not legacy_status["navigation_supported"] and not legacy_status["pose_valid"]
    assert parse_status(bytes(27)) is None

    corrupted = bytearray(status_frame)
    corrupted[10] ^= 0xFF
    parser2 = FrameParser()
    assert parser2.feed(bytes(corrupted) + status_frame)[0][0] == MSG_CHASSIS_STATUS
    assert parser2.crc_errors == 1
    print("selftest ok: CRC / velocity + target frames / 28B + 38B + 48B status / measured RPM / mecanum kinematics")


def main():
    if "--selftest" in sys.argv:
        run_selftest()
        return
    if tk is None:
        print("当前 Python 没有 Tkinter，请使用带 Tkinter 的 Python 启动界面。")
        return
    if serial is None:
        print("未安装 pyserial，请先运行: pip install pyserial")
        return
    try:
        import ctypes

        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    root = tk.Tk()
    style = ttk.Style(root)
    try:
        style.theme_use("vista")
    except Exception:
        pass
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
