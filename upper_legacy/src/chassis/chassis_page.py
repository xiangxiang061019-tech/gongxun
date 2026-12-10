# -*- coding: utf-8 -*-
"""02Lower RK 协议可视化上位机（串口调试 / 遥控 / 状态监视）。

用法:
    pip install pyserial
    python rk_upper_gui.py
    python rk_upper_gui.py --selftest

接线（460800 8N1，共地；必须与下位机 UART4 配置一致）:
    R1/PC TX  ->  底板“串口4” U12-3 / PA1 (UART4 RX)
    R1/PC RX  <-  底板“串口4” U12-4 / PA0 (UART4 TX)
    R1/PC GND <-> 底板“串口4” U12-2 / GND

协议（见 App/rk_protocol.h / App/rk_link.c）:
    帧: A5 5A ver(01) type seq(u16 LE) len(u16 LE) payload crc16(u16 LE)
    CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, 覆盖 ver..payload 末尾
    下行 0x01 (16B): vx(i32 LE mm/s) vy(i32 LE mm/s) yaw(i32 LE mdeg/s) flags(b0 使能, b1 急停) +3 保留
    上行 0x81 (38B): 旧版 28B 字段后追加四轮实际 RPM(i16 x4，单位 0.1 RPM) 和实际值有效掩码(u16)
    上位机同时兼容旧版 28B 状态帧（此时实际转速显示为 --）。
"""

import math
import os
import struct
import sys
import time
import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import messagebox, ttk

import ui_theme as T
from rk.rk_protocol import (FrameParser, build_abs_frame as _build_abs_frame,
                            build_ops_cmd_frame, build_rel_frame, build_velocity_frame, crc16_ccitt)
from rk.rk_serial import RkSerial, list_ports, serial
from navigation import navigation_debug as nav_debug

SOF0 = 0xA5
SOF1 = 0x5A
PROTOCOL_VERSION = 0x01
HEADER_SIZE = 8        # SOF(2) + 版本(1) + 类型(1) + 序号(2) + 长度(2)
CRC_SIZE = 2
MAX_PAYLOAD = 256              # 单帧 payload 上限（防异常长度刷爆内存）
OPS_CMD_MAX = 32               # 0x04 OPS 文本命令最大长度
MSG_CHASSIS_STATUS = 0x81      # 底盘状态
MSG_REL_FAULT = 0x8A           # 定距超差明细，紧接着发送对应的 0x81
REL_FAULT_PAYLOAD = struct.Struct("<HBBhhh")
REL_FAULT_PHASE = {1: "平移", 2: "原地转向", 3: "末端补偿"}
REL_FAULT_REASON = {
    1: "横偏超限",
    2: "纵向反走或过冲",
    3: "航向超限",
    4: "车体位置漂移超限",
    5: "平移落点未通过转向前验收",
    6: "终点位移超出补偿范围",
    7: "终点航向超出补偿范围",
    8: "补偿后仍未达标",
}
STATUS_LEGACY_PAYLOAD_SIZE = 38  # 旧版 0x81
STATUS_PAYLOAD_SIZE = 57         # 当前 0x81（含 OPS/导航/yaw/调试字段）
STATUS_ACTUAL_RPM_OFFSET = 28    # 实测 RPM×10 起始偏移
STATUS_ACTUAL_VALID_MASK_OFFSET = 36  # 实测有效掩码偏移
MSG_CMD_VELOCITY = 0x01
MSG_OPS_TEXT = 0x03          # 下位机转发上来的 OPS9 ASCII 行
MSG_OPS_CMD = 0x04           # 上位机发给 OPS9 的 ASCII 命令（由下位机转发到 USART2）
MSG_CMD_REL_MOVE = 0x07      # 车体坐标定距点动
MSG_CMD_TARGET = 0x02        # 绝对坐标目标（x/y mm + goal_id，OPS 闭环）
# 2026-11-17：使用参考工程原地图，启停区2左下、启停区1右下。
# 新路线须在所选启停区中心按实际车头重新标定。
DEFAULT_WP_START = (150, 150, 0)
def _competition_waypoint_text(zone):
    from navigation import navigation_map as nav_map
    dock = nav_map.START_DOCK[zone]
    points, error = nav_map.plan_mission(zone, current_pose=dock)
    if points is None:
        raise ValueError("默认比赛路线不可用：%s" % error)
    return "\n".join("%.3f,%.3f,%.3f" % p[:3] for p in points)


ROUTE_ZONE2 = _competition_waypoint_text(2)
ROUTE_ZONE1 = _competition_waypoint_text(1)
DEFAULT_WP_POINTS = ROUTE_ZONE2

FLAG_LINK_ALIVE = 0x0001
FLAG_ENABLED = 0x0002
FLAG_EMERGENCY_STOP = 0x0004
FLAG_SAFE_STOPPED = 0x0008
SAFETY_FLAG_STARTUP = 0x80
STARTUP_ERROR_TEXT = "下位机 FreeRTOS 启动失败，请检查任务和队列创建"
FLAG_MOTOR_READY = 0x0010
FLAG_RELATIVE = 0x0200
FLAG_REL_DEVIATION = 0x0400
FLAG_REL_SUPPORTED = 0x0800

CMD_FLAG_ENABLE = 0x01
CMD_FLAG_ESTOP = 0x02

FLAG_INFO = (
    (FLAG_LINK_ALIVE, "指令在线"),
    (FLAG_ENABLED, "已使能"),
    (FLAG_EMERGENCY_STOP, "急停"),
    (FLAG_SAFE_STOPPED, "已停机"),
    (FLAG_MOTOR_READY, "电机就绪"),
)

WHEEL_RADIUS_MM = 40.0   # 实测：驱动轮直径 80mm
HALF_LENGTH_MM = 144.0  # 与固件一致（R=40 时 L+W≈288mm）
HALF_WIDTH_MM = 144.0
SAFE_MAX_RPM = 3000

WHEEL_NAMES = ("FL", "FR", "RR", "RL")
WHEEL_COLORS = T.WHEEL_COLORS
PLOT_SAMPLES = 300
FIELD_BODY_LATERAL_SIGN = 1.0   # 场地横向 -> 车体横向符号（与固件 rel 变换一致）
TX_PERIOD_S = 0.02   # 50Hz：目标帧心跳需快于固件链路超时(200ms)
STATUS_TIMEOUT_S = 2.5
DISTANCE_STATUS_TIMEOUT_S = 0.6
DISTANCE_ACK_TIMEOUT_S = 1.0
DISTANCE_MIN_SPEED_MM_S = 10
DISTANCE_MAX_SPEED_MM_S = 150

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


NAV_STATE_NAMES = {
    0: "空闲", 1: "运动中", 2: "已到位",
    3: "已取消", 4: "位姿丢失", 5: "超时", 6: "参数非法",
}

def build_abs_frame(seq, x_mm, y_mm, goal_id, enabled, estop, yaw_mdeg=None, flags8=0):
    return _build_abs_frame(seq, x_mm, y_mm, goal_id, enabled, estop,
                            yaw_mdeg, flags8, quantize=int)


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
    }
    if len(payload) >= STATUS_PAYLOAD_SIZE:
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
    # 扩展字段：OPS 位姿/导航状态（固件 0x81 已扩到 53 字节）
    if len(payload) >= 46:
        status["x_mm"] = int.from_bytes(payload[38:42], "little", signed=True)
        status["y_mm"] = int.from_bytes(payload[42:46], "little", signed=True)
    if len(payload) >= 47:
        status["nav_state"] = payload[46]
    if len(payload) >= 48:
        status["ops_flags"] = payload[47]
    if len(payload) >= 49:
        status["safety_flags"] = payload[48]
    if len(payload) >= 53:
        status["yaw_mdeg"] = int.from_bytes(payload[49:53], "little", signed=True)
    if len(payload) >= 57:
        status["nav_heading_cdeg"] = int.from_bytes(payload[53:55], "little", signed=True)
        status["nav_yaw_err_cdeg"] = int.from_bytes(payload[55:57], "little", signed=True)
    if len(payload) >= 95:
        status["route_state"] = payload[87]
        status["route_index"] = payload[88]
        status["route_count"] = payload[89]
        status["route_error"] = payload[90]
        status["route_id"] = int.from_bytes(payload[91:93], "little")
        status["nav_goal_id16"] = int.from_bytes(payload[93:95], "little")
    if len(payload) >= 73:
        status["wheel_x_mm"] = int.from_bytes(payload[57:61], "little", signed=True)
        status["wheel_y_mm"] = int.from_bytes(payload[61:65], "little", signed=True)
        status["wheel_yaw_mdeg"] = int.from_bytes(payload[65:69], "little", signed=True)
        status["odom_flags"] = int.from_bytes(payload[69:71], "little")
        status["odom_corr_mm_x10"] = int.from_bytes(payload[71:73], "little", signed=True)
    return status


class App:
    @property
    def ser(self):
        return self.rk.port

    @property
    def parser(self):
        return self.rk.parser

    @property
    def tx_count(self):
        return self.rk.tx_count

    def __init__(self, root, *, embedded=False):
        self.root = root
        self.window = root.winfo_toplevel()
        self.closed = False
        self.after_id = None
        self.active = True
        self.rk = RkSerial()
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
        self.distance_running = False
        self.distance_seq = None
        self.distance_acknowledged = False
        self.distance_fault = None
        # 点位序列状态
        self.wp_running = False
        self.wp_points = []
        self.wp_index = 0
        self.wp_target = None
        self.wp_calib = None
        self.wp_goal_id = 0
        self.wp_goal_seq = None
        self.wp_start_ms = 0.0
        self.wp_point_start_ms = 0.0
        self.wp_results = []
        self.wp_teach_start = None
        self.distance_deadline = 0.0
        # OPS9 数据改由底盘链路（0x03 上行 / 0x04 下行）转发
        self.ops_text_cb = None
        self.ops_text_count = 0

        if not embedded:
            self.window.title("底盘上位机 · 02Lower (RK 协议)")
            self.window.minsize(1000, 720)
        self._build_ui()
        self.refresh_ports()
        if not embedded:
            self.window.protocol("WM_DELETE_WINDOW", self.on_close)
            self.window.bind("<KeyPress>", self.on_key_press)
            self.window.bind("<KeyRelease>", self.on_key_release)
        self.after_id = self.root.after(15, self.tick)

    def _build_ui(self):
        root = self.root

        # ── 串口栏 ────────────────────────────────────────────────────────────
        top_shell = tk.Frame(root, bg=T.BORDER_SOFT, bd=0)
        top_shell.pack(fill="x", padx=8, pady=(8, 6))
        top = tk.Frame(top_shell, bg=T.SURFACE, bd=0, padx=12, pady=9)
        top.pack(fill="x", padx=1, pady=1)

        tk.Label(top, text="串口", bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).grid(row=0, column=0, padx=(0, 6))
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=12, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=(0, 6))
        ttk.Button(top, text="刷新", width=6, style="Ghost.TButton",
                   command=self.refresh_ports).grid(row=0, column=2, padx=(0, 16))

        tk.Label(top, text="波特率", bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).grid(row=0, column=3, padx=(0, 6))
        self.baud_var = tk.StringVar(
            value=os.environ.get('UPPER_SERIAL_BAUD', '460800'))
        ttk.Combobox(
            top,
            textvariable=self.baud_var,
            width=10,
            state="normal",
            values=("9600", "57600", "115200", "230400", "460800", "490000", "921600"),
        ).grid(row=0, column=4, padx=(0, 16))

        self.connect_button = ttk.Button(top, text="连接", width=10, style="Accent.TButton",
                                         command=self.toggle_connection)
        self.connect_button.grid(row=0, column=5, padx=(0, 12))

        self.link_chip = tk.Label(top, text="未连接", bg=T.CHIP_OFF_BG, fg=T.CHIP_TXT_DIM,
                                  width=10, bd=0, font=T.FONT_LBL_S, padx=6, pady=4)
        self.link_chip.grid(row=0, column=6)
        ttk.Button(top, text="导航调试", style="Ghost.TButton", width=10,
                   command=self.open_nav_debug).grid(row=0, column=7, padx=(10, 0))
        top.columnconfigure(8, weight=1)

        body = ttk.Frame(root)
        body.pack(fill="both", expand=True, padx=8, pady=0)

        # ── 运动控制卡片 ──────────────────────────────────────────────────────
        left_shell = tk.Frame(body, bg=T.BORDER_SOFT, bd=0)
        left_shell.pack(side="left", fill="y", padx=(0, 8))
        left = tk.Frame(left_shell, bg=T.SURFACE, bd=0)
        left.pack(fill="both", expand=True, padx=1, pady=1)

        T.section(left, "运动控制", note="20 Hz 下发", pady=(11, 5))
        T.hairline(left).pack(fill="x", padx=14)

        self.enable_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(left, text="使能（勾选后按下方速度运动）", variable=self.enable_var).pack(
            anchor="w", padx=14, pady=(8, 5)
        )

        self.estop_button = tk.Button(
            left, text="急停", width=26, relief="raised", command=self.toggle_estop
        )
        T.style_danger_button(self.estop_button, armed=False)
        self.estop_button.pack(anchor="w", padx=14, pady=(0, 8), fill="x")

        # 键盘点动/速度内部变量保留（兼容旧代码路径，界面不再暴露滑条）
        self.var_vx = tk.IntVar(value=0)
        self.var_vy = tk.IntVar(value=0)
        self.var_yaw = tk.IntVar(value=0)

        T.section(left, "距离运动（OPS 闭环）", note="输入位移后自动走", pady=(8, 2))
        self.var_dist_x = tk.StringVar(value="0")
        self.var_dist_y = tk.StringVar(value="0")
        self.var_dist_yaw = tk.StringVar(value="0")
        self.var_dist_speed = tk.StringVar(value="100")

        for label, var, unit in (
            ("前进 (+前/-后)", self.var_dist_x, "mm"),
            ("左移 (+左/-右)", self.var_dist_y, "mm"),
            ("旋转 (+逆时针)", self.var_dist_yaw, "°"),
            ("速度上限", self.var_dist_speed, "mm/s"),
        ):
            rowd = tk.Frame(left, bg=T.SURFACE)
            rowd.pack(fill="x", padx=14, pady=1)
            tk.Label(rowd, text=label, bg=T.SURFACE, fg=T.TEXT_DIM,
                     font=T.FONT_LBL, width=14, anchor="w").pack(side="left")
            tk.Entry(rowd, textvariable=var, width=8, justify="right").pack(
                side="left", padx=(2, 4))
            tk.Label(rowd, text=unit, bg=T.SURFACE, fg=T.TEXT_FAINT,
                     font=T.FONT_LBL).pack(side="left")

        btn_row = tk.Frame(left, bg=T.SURFACE)
        btn_row.pack(fill="x", padx=14, pady=(6, 2))
        self.btn_exec = ttk.Button(btn_row, text="执行距离运动", command=self.execute_distance)
        self.btn_exec.pack(side="left", fill="x", expand=True)
        ttk.Button(btn_row, text="停止", command=self.stop_distance).pack(
            side="left", padx=(6, 0))

        self.dist_label = tk.Label(
            left, text="位置: --   航向: --   导航: --",
            bg=T.SURFACE, fg=T.TEXT_DIM, font=T.FONT_MONO_S,
            anchor="w", justify="left",
        )
        self.dist_label.pack(fill="x", padx=14, pady=(2, 4))

        # ── 点位序列（场地坐标）────────────���────────────────────────────────
        T.section(left, "点位序列（场地坐标 mm）", note="起点标定后顺序跑点", pady=(8, 2))
        self.var_wp_x = tk.StringVar(value=str(DEFAULT_WP_START[0]))
        self.var_wp_y = tk.StringVar(value=str(DEFAULT_WP_START[1]))
        self.var_wp_h = tk.StringVar(value=str(DEFAULT_WP_START[2]))
        calib_row = tk.Frame(left, bg=T.SURFACE)
        calib_row.pack(fill="x", padx=14, pady=1)
        for label, var, width in (("起点X", self.var_wp_x, 6),
                                  ("起点Y", self.var_wp_y, 6),
                                  ("车头°", self.var_wp_h, 4)):
            tk.Label(calib_row, text=label, bg=T.SURFACE, fg=T.TEXT_DIM,
                     font=T.FONT_LBL).pack(side="left")
            tk.Entry(calib_row, textvariable=var, width=width, justify="right").pack(
                side="left", padx=(1, 5))
        route_row = tk.Frame(left, bg=T.SURFACE)
        route_row.pack(fill="x", padx=14, pady=(1, 1))
        tk.Label(route_row, text="预置", bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).pack(side="left")
        self.wp_route_var = tk.StringVar(value="启停区2（左上）")
        ttk.Combobox(route_row, textvariable=self.wp_route_var, state="readonly", width=12,
                     values=["启停区2（左上）", "启停区1（左下）"]).pack(side="left", padx=(2, 4))
        ttk.Button(route_row, text="载入规则路线", style="Ghost.TButton",
                   command=self.load_route).pack(side="left")
        teach_row = tk.Frame(left, bg=T.SURFACE)
        teach_row.pack(fill="x", padx=14, pady=(1, 1))
        self.wp_ops_var = tk.BooleanVar(value=True)
        tk.Checkbutton(teach_row, text="示教坐标(OPS)", variable=self.wp_ops_var,
                       bg=T.SURFACE, fg=T.TEXT_DIM, selectcolor=T.SURFACE,
                       activebackground=T.SURFACE, font=T.FONT_LBL).pack(side="left")
        self.teach_teleop_var = tk.BooleanVar(value=False)
        tk.Checkbutton(teach_row, text="键盘遥控", variable=self.teach_teleop_var,
                       bg=T.SURFACE, fg=T.TEXT_DIM, selectcolor=T.SURFACE,
                       activebackground=T.SURFACE, font=T.FONT_LBL).pack(side="left", padx=(4, 0))
        ttk.Button(teach_row, text="记录当前点", style="Ghost.TButton",
                   command=self.record_point).pack(side="left", padx=(4, 0))
        self.wp_text = tk.Text(left, height=6, width=26, font=T.FONT_MONO_S,
                               undo=False, wrap="none")
        self.wp_text.pack(fill="x", padx=14, pady=(2, 2))
        self.wp_text.insert("1.0", DEFAULT_WP_POINTS)
        wp_btns = tk.Frame(left, bg=T.SURFACE)
        wp_btns.pack(fill="x", padx=14, pady=(2, 2))
        self.btn_wp_run = ttk.Button(wp_btns, text="开始跑点", command=self.execute_waypoints)
        self.btn_wp_run.pack(side="left", fill="x", expand=True)
        ttk.Button(wp_btns, text="跳过", width=5,
                   command=self.skip_waypoint).pack(side="left", padx=(4, 0))
        ttk.Button(wp_btns, text="停止", width=5,
                   command=self.stop_waypoints).pack(side="left", padx=(4, 0))
        self.wp_single_var = tk.BooleanVar(value=False)
        tk.Checkbutton(wp_btns, text="单步", variable=self.wp_single_var,
                       bg=T.SURFACE, fg=T.TEXT_DIM, selectcolor=T.SURFACE,
                       activebackground=T.SURFACE, font=T.FONT_LBL).pack(
                           side="left", padx=(4, 0))
        self.wp_label = tk.Label(left, text="点位: --", bg=T.SURFACE, fg=T.TEXT_DIM,
                                 font=T.FONT_MONO_S, anchor="w", justify="left")
        self.wp_label.pack(fill="x", padx=14, pady=(2, 6))

        row = tk.Frame(left, bg=T.SURFACE)
        row.pack(fill="x", padx=14, pady=(2, 5))
        ttk.Button(row, text="全部回零", style="Ghost.TButton",
                   command=self.zero_all).pack(side="left")
        self.teleop_var = tk.BooleanVar(value=False)

        # 预计轮速：四轮用各自的配色标出，和右侧图表呼应
        preview_shell = tk.Frame(left, bg=T.BORDER_SOFT)
        preview_shell.pack(fill="x", padx=14, pady=(8, 12))
        preview_inner = tk.Frame(preview_shell, bg=T.SURFACE_ALT, padx=10, pady=7)
        preview_inner.pack(fill="x", padx=1, pady=1)
        tk.Label(preview_inner, text="预计轮速", bg=T.SURFACE_ALT, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).pack(anchor="w")
        self.preview_label = tk.Label(
            preview_inner, text="--", bg=T.SURFACE_ALT, fg=T.TEXT_STRONG,
            font=T.FONT_MONO_S, justify="left", anchor="w",
        )
        self.preview_label.pack(anchor="w", fill="x")

        # ── 底盘状态卡片 ──────────────────────────────────────────────────────
        right_shell = tk.Frame(body, bg=T.BORDER_SOFT, bd=0)
        right_shell.pack(side="left", fill="both", expand=True)
        right = tk.Frame(right_shell, bg=T.SURFACE, bd=0)
        right.pack(fill="both", expand=True, padx=1, pady=1)

        T.section(right, "底盘状态", note="板子周期上报", pady=(11, 5))
        T.hairline(right).pack(fill="x", padx=14)

        chips = tk.Frame(right, bg=T.SURFACE)
        chips.pack(fill="x", padx=14, pady=(7, 3))
        self.flag_chips = {}
        for bit, name in FLAG_INFO:
            chip = T.make_chip(chips, name, width=9, state="off")
            chip.pack(side="left", padx=(0, 6))
            self.flag_chips[bit] = chip

        # 指标网格：四个只读文本块
        info = tk.Frame(right, bg=T.SURFACE)
        info.pack(fill="x", padx=14, pady=(5, 2))

        self.counters_label = tk.Label(info, text="运行: -- s   最近序号: --",
                                       bg=T.SURFACE_ALT, fg=T.TEXT,
                                       font=T.FONT_MONO_S, anchor="w", padx=10, pady=4)
        self.counters_label.grid(row=0, column=0, sticky="ew", padx=(0, 6), pady=(0, 3))
        self.stats_label = tk.Label(info, text="有效: --   坏帧: --   溢出: --   串口错误: --",
                                    bg=T.SURFACE_ALT, fg=T.TEXT,
                                    font=T.FONT_MONO_S, anchor="w", padx=10, pady=4)
        self.stats_label.grid(row=0, column=1, sticky="ew", padx=(0, 6), pady=(0, 3))
        self.local_label = tk.Label(
            info, text="已发: 0 帧   已收: 0 帧   原始字节: 0   本地CRC错: 0",
            bg=T.SURFACE_ALT, fg=T.TEXT, font=T.FONT_MONO_S, anchor="w", padx=10, pady=4)
        self.local_label.grid(row=1, column=0, sticky="ew", padx=(0, 6))
        self.raw_label = tk.Label(info, text="最近原始: —", bg=T.SURFACE_ALT,
                                  fg=T.TEXT_DIM, font=T.FONT_MONO_S, anchor="w",
                                  padx=10, pady=4)
        self.raw_label.grid(row=1, column=1, sticky="ew", padx=(0, 6))
        info.columnconfigure(0, weight=1, uniform="i")
        info.columnconfigure(1, weight=1, uniform="i")

        panes = tk.Frame(right, bg=T.SURFACE)
        panes.pack(fill="both", expand=True, padx=14, pady=(3, 10))
        # 用 grid 权重让两张图按比例分享剩余高度：
        # 固定高度在矮窗口下会把曲线压成一条缝。
        panes.columnconfigure(0, weight=1)
        panes.rowconfigure(1, weight=2)     # 四轮转速
        panes.rowconfigure(3, weight=3)     # 实时曲线（给多一点）

        chart_head = tk.Frame(panes, bg=T.SURFACE)
        chart_head.grid(row=0, column=0, sticky="ew", pady=(0, 3))
        bar = tk.Frame(chart_head, bg=T.SUCCESS, width=3, height=12)
        bar.pack(side="left", padx=(0, 7))
        bar.pack_propagate(False)
        tk.Label(chart_head, text="四轮转速", bg=T.SURFACE, fg=T.TEXT,
                 font=T.FONT_LBL_S).pack(side="left")
        tk.Label(chart_head, text="色条 = 目标   白线 = 实际", bg=T.SURFACE,
                 fg=T.TEXT_FAINT, font=T.FONT_LBL).pack(side="right")

        self.bars_canvas = tk.Canvas(panes, width=430, height=110)
        T.style_canvas(self.bars_canvas)
        self.bars_canvas.grid(row=1, column=0, sticky="nsew")
        self.bars_canvas.bind("<Configure>", lambda _event: self.draw_bars(self.last_status) if self.last_status else None)

        plot_head = tk.Frame(panes, bg=T.SURFACE)
        plot_head.grid(row=2, column=0, sticky="ew", pady=(5, 3))
        bar2 = tk.Frame(plot_head, bg=T.ACCENT, width=3, height=12)
        bar2.pack(side="left", padx=(0, 7))
        bar2.pack_propagate(False)
        tk.Label(plot_head, text="实时曲线", bg=T.SURFACE, fg=T.TEXT,
                 font=T.FONT_LBL_S).pack(side="left")
        tk.Label(plot_head, text="虚线 = 目标   实线 = 实际", bg=T.SURFACE,
                 fg=T.TEXT_FAINT, font=T.FONT_LBL).pack(side="right")

        self.plot_canvas = tk.Canvas(panes, width=600, height=110)
        T.style_canvas(self.plot_canvas)
        self.plot_canvas.grid(row=3, column=0, sticky="nsew")
        self.plot_canvas.bind("<Configure>", lambda _event: self.draw_plot())
        self.plot_canvas.bind("<Map>", lambda _event: self.draw_plot())
        self.bars_canvas.bind("<Map>", lambda _event: self.draw_bars(self.last_status))

        # ── 日志（高度不足时自动收起，保证图表优先可见） ──────────────────────
        self.log_shell = tk.Frame(root, bg=T.BORDER_SOFT, bd=0)
        self.log_shell.pack(fill="x", padx=8, pady=(0, 6))
        log_frame = tk.Frame(self.log_shell, bg=T.SURFACE, bd=0)
        log_frame.pack(fill="x", padx=1, pady=1)

        log_head = tk.Frame(log_frame, bg=T.SURFACE)
        log_head.pack(fill="x", padx=12, pady=(7, 0))
        bar3 = tk.Frame(log_head, bg=T.VIOLET, width=3, height=12)
        bar3.pack(side="left", padx=(0, 7))
        bar3.pack_propagate(False)
        tk.Label(log_head, text="日志", bg=T.SURFACE, fg=T.TEXT,
                 font=T.FONT_LBL_S).pack(side="left")
        self.log_hint = tk.Label(log_head, text="", bg=T.SURFACE, fg=T.TEXT_FAINT,
                                 font=T.FONT_LBL)
        self.log_hint.pack(side="right")

        log_body = tk.Frame(log_frame, bg=T.SURFACE)
        log_body.pack(fill="both", expand=True, padx=8, pady=(4, 7))
        log_scroll = ttk.Scrollbar(log_body, orient="vertical")
        self.log_text = tk.Text(log_body, height=4, state="disabled")
        T.style_log_text(self.log_text, height=4)
        log_scroll.configure(command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=log_scroll.set)
        log_scroll.pack(side="right", fill="y")
        self.log_text.pack(fill="both", expand=True)

        self._log_visible = True
        self._compact = None
        self._log_lines = 4
        # 高度不足时收起日志，优先保住两张图（只改显隐）。
        # 注意：嵌入标签页时 self.root 是本页 Frame，必须绑到顶层窗口才收得到尺寸变化。
        self.window.bind("<Configure>", self._on_root_configure, add="+")

        # ── 底栏 ──────────────────────────────────────────────────────────────
        status_bar = tk.Label(
            root,
            text="接线  R1 TX → 串口4-3/PA1   R1 RX ← 串口4-4/PA0   GND → 串口4-2    |    板子周期上报状态帧    |    命令 20 Hz 持续发送，超时无命令板子自动停机",
            bg=T.BG_DEEP, fg=T.TEXT_FAINT, font=T.FONT_LBL, anchor="w", padx=12, pady=5,
        )
        status_bar.pack(fill="x", padx=8, pady=(0, 7))

    def _on_root_configure(self, event):
        """按可用高度自适应日志面板：够高全显示，中等压到 2 行，太矮才收起。

        只改日志面板的显隐与行数，不碰任何逻辑。
        """
        if event.widget is not self.window:
            return
        try:
            height = self.window.winfo_height()
        except Exception:
            return
        if height >= 1000:
            mode = "full"
        elif height >= 880:
            mode = "short"
        else:
            mode = "hidden"
        if mode == self._compact:
            return
        self._compact = mode
        try:
            if mode == "hidden":
                self.log_shell.pack_forget()
                self._log_visible = False
            else:
                if not self._log_visible:
                    self.log_shell.pack(fill="x", padx=8, pady=(0, 6))
                    self._log_visible = True
                lines = 4 if mode == "full" else 2
                self.log_text.configure(height=lines)
        except Exception:
            pass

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
        configured = os.environ.get('UPPER_SERIAL_PORT', '')
        if configured and configured not in ports:
            ports.insert(0, configured)
        if os.name != 'nt' and os.path.exists('/dev/ttyS7') and '/dev/ttyS7' not in ports:
            ports.insert(0, '/dev/ttyS7')
        self.port_combo["values"] = ports
        if configured in ports:
            self.port_var.set(configured)
        elif '/dev/ttyS7' in ports and os.name != 'nt':
            self.port_var.set('/dev/ttyS7')
        elif ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        if not ports:
            self.port_var.set("")

    def open_nav_debug(self):
        """打开路线跑点调试窗口（路线常驻下位机模式）。"""
        try:
            from navigation.navigation_window import ReferenceNavigationWindow
            win = getattr(self, "nav_debug_win", None)
            if win is not None and win.winfo_exists():
                win.lift()
                win.focus_set()
                return
            self.nav_debug_win = ReferenceNavigationWindow(self)
            self.log("已打开参考工程导航窗口")
        except Exception as exc:
            import traceback
            self.log("打开导航调试失败: %s" % exc)
            traceback.print_exc()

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
            self.rk.open(port, baud)
        except Exception as exc:
            messagebox.showerror("连接失败", f"{port}: {exc}", parent=self.window)
            self.log(f"连接失败 {port}: {exc}")
            return
        self.rx_count = 0
        self.rx_bytes = 0
        self.first_byte_time = 0.0
        self.warned_no_frame = False
        self.history.clear()
        self.last_status = None
        self.last_rx_time = 0.0
        self.last_tx_time = 0.0
        self.raw_label.configure(text="最近原始: —")
        self.connect_button.configure(text="断开")
        self.port_combo.configure(state="disabled")
        self.log(f"已连接 {port} @ {baud} 8N1")
        self.send_command()
        self.last_tx_time = time.monotonic()
        self.update_local_counters()

    def disconnect(self, quiet=False):
        self._distance_done()
        self.wp_running = False
        self.wp_target = None
        self.btn_wp_run.configure(state="normal", text="开始跑点")
        nav = getattr(self, "nav_debug_win", None)
        if nav is not None:
            nav.transport.invalidate()
        self.last_status = None
        self.enable_var.set(False)
        self.pressed_keys.clear()
        self.zero_all()
        try:
            self.rk.close()
        except OSError as exc:
            self.log(f"断开时发送停机失败: {exc}")
        self.connect_button.configure(text="连接")
        self.port_combo.configure(state="readonly")
        T.chip_paint(self.flag_chips[FLAG_LINK_ALIVE], "off")
        T.chip_paint(self.link_chip, "off")
        self.link_chip.configure(text="未连接")
        if not quiet:
            self.log("已断开（断开前发送停机帧）")

    def toggle_estop(self):
        self.estop_state = not self.estop_state
        self.enable_var.set(False)
        self.pressed_keys.clear()
        self.zero_all()
        if self.estop_state:
            nav = getattr(self, "nav_debug_win", None)
            if nav is not None:
                nav.transport.invalidate()
            self.stop_waypoints()
            if self.distance_running:
                self.stop_distance()
            self.estop_button.configure(text="急停中 · 点击解除")
            T.style_danger_button(self.estop_button, armed=True)
            self.log("急停已触发")
        else:
            self.estop_button.configure(text="急停")
            T.style_danger_button(self.estop_button, armed=False)
            self.log("急停已解除")
        if self.ser is not None:
            self.send_command()

    def zero_all(self):
        self.var_vx.set(0)
        self.var_vy.set(0)
        self.var_yaw.set(0)
        self.update_preview()

    def on_teleop_toggle(self):
        if not self.teleop_var.get():
            self.pressed_keys.clear()
            self.zero_all()
        else:
            self.log("键盘点动已开启（W/S/A/D/Q/E）")

    def on_key_press(self, event):
        if (not self.active or self.estop_state or self.distance_running
                or not (self.teleop_var.get() or getattr(self, 'teach_teleop_var', None) and self.teach_teleop_var.get())):
            return
        focus = self.root.focus_get()
        if isinstance(focus, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text, tk.Scale, ttk.Scale)):
            return
        self.pressed_keys.add(event.keysym.lower())

    def on_key_release(self, event):
        self.pressed_keys.discard(event.keysym.lower())

    def apply_teleop(self):
        if not self.active or not self.teleop_var.get() or self.estop_state or self.distance_running:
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
        # 用等宽字体对齐，每轮前加一个色块标记，与右侧图表配色一致
        marks = "  ".join(
            f"{WHEEL_NAMES[i]} {rpm[i]:+5d}" for i in range(4)
        )
        self.preview_label.configure(text=f"{marks}\n单位 rpm")

    def tick(self):
        try:
            self._tick_once()
        except Exception:
            import traceback
            detail = traceback.format_exc(limit=3).replace("\n", " | ")
            try:
                self.log("内部错误（已捕获，定时器继续）: " + detail[-280:])
            except Exception:
                pass
        if not self.closed:
            self.after_id = self.root.after(15, self.tick)

    def _tick_once(self):
        if self.closed:
            return
        self._wp_check_timeout()
        if self.ser is not None:
            self.read_serial()
            if self.ser is None:
                self.after_id = self.root.after(15, self.tick)
                return
            self.apply_teleop()
            now = time.monotonic()
            self._distance_check_timeout(now)
            if self.ser is None:
                return
            if now - self.last_tx_time >= TX_PERIOD_S:
                self.send_command()
                if self.ser is None:
                    self.after_id = self.root.after(15, self.tick)
                    return
                self.last_tx_time = now
            self.update_link_chip(now)
            self.update_local_counters()

    def read_serial(self):
        try:
            data = self.rk.read_available()
        except Exception as exc:
            self.log(f"串口读取异常: {exc}")
            self.disconnect()
            return
        if not data:
            return
        self.rx_bytes += len(data)
        if self.first_byte_time == 0.0:
            self.first_byte_time = time.monotonic()
        for frame_type, payload, frame_seq in self.parser.feed(data, include_seq=True):
            fault = self.distance_fault
            self.distance_fault = None
            if frame_type == MSG_REL_FAULT:
                if self.distance_running and len(payload) == REL_FAULT_PAYLOAD.size:
                    detail = REL_FAULT_PAYLOAD.unpack(payload)
                    if (detail[0] == self.distance_seq and detail[1] in REL_FAULT_PHASE
                            and detail[2] in REL_FAULT_REASON):
                        self.distance_fault = (frame_seq, detail)
                continue
            if frame_type == MSG_CHASSIS_STATUS:
                status = parse_status(payload)
                if (fault is not None and status is not None
                        and ((fault[0] + 1) & 0xFFFF) == frame_seq
                        and fault[1][0] == status.get("nav_goal_id16")):
                    status["distance_fault"] = fault[1]
                self.on_status(status)
            elif frame_type == MSG_OPS_TEXT:
                self.on_ops_text(payload)
            elif frame_type in (0x16, 0x17):
                # 路线操作 ACK/NACK：转给「导航调试」窗口
                cb = getattr(self, "nav_debug_ack_cb", None)
                if cb is not None:
                    try:
                        cb(frame_type, payload)
                    except Exception:
                        pass
            elif frame_type == 0x89 and payload:
                cb = getattr(self, "reference_nav_frame_cb", None)
                if cb is not None:
                    cb(payload[0], payload[1:])
            elif frame_type in (0x86, 0x87, 0x88):
                # 机械臂/夹爪/诊断帧：由「机械臂」页处理，本页静默忽略（避免刷屏）
                self._ignored_frames = getattr(self, "_ignored_frames", 0) + 1
            else:
                self.log(f"收到未知类型帧 type=0x{frame_type:02X}")
        self.raw_label.configure(text="最近原始: " + " ".join(f"{b:02X}" for b in data[:20]))
        if (not self.warned_no_frame and self.rx_count == 0
                and time.monotonic() - self.first_byte_time > 2.0):
            self.warned_no_frame = True
            self.log("收到原始字节但无法成帧：波特率/信号质量/适配器问题（收到的是乱码）")

    def on_ops_text(self, payload):
        """下位机转发上来的一行 OPS9 ASCII（不含换行）。"""
        text = payload.decode("ascii", "replace").strip()
        if not text:
            return
        self.ops_text_count += 1
        callback = self.ops_text_cb
        if callback is None:
            return
        try:
            callback(text)
        except Exception as exc:
            self.log(f"OPS 文本回调异常: {exc}")

    def send_ops_command(self, text):
        """把一行 ASCII 命令发给 OPS9（经下位机 USART2 转发）。

        返回是否真的写进了串口。只有底盘串口连着时才能发。
        """
        if self.ser is None or not self.ser.is_open:
            return False
        data = str(text).strip().encode("ascii", "ignore")[:OPS_CMD_MAX]
        if not data:
            return False
        try:
            self.rk.send(build_ops_cmd_frame, data)
            self.log("TX(OPS) " + data.decode("ascii", "replace"))
            return True
        except Exception as exc:
            self.log(f"OPS 命令发送失败: {exc}")
            self.disconnect()
            return False

    def update_local_counters(self):
        self.local_label.configure(
            text=f"已发: {self.tx_count} 帧   已收: {self.rx_count} 帧   原始字节: {self.rx_bytes}   本地CRC错: {self.parser.crc_errors}"
        )

    def execute_distance(self):
        """发送一次定距请求，等待对应的下位机结果。"""
        if self.estop_state:
            self.log("急停中，不能执行距离运动")
            return
        if getattr(self, "distance_running", False):
            self.log("上一次距离运动还在执行：请等它完成，或先点「停止」")
            return
        if self.ser is None or not self.ser.is_open:
            self.log("未连接串口，无法执行距离运动")
            return
        if self.wp_running or getattr(self, "route_mode", False):
            self.log("请先停止当前路线")
            return
        try:
            dx = int(round(float(self.var_dist_x.get())))
            dy = int(round(float(self.var_dist_y.get())))
            dyaw = int(round(float(self.var_dist_yaw.get()) * 1000.0))
            spd = int(round(float(self.var_dist_speed.get())))
        except (ValueError, OverflowError):
            self.log("距离/角度/速度不是数字")
            return
        if dx == 0 and dy == 0 and dyaw == 0:
            self.log("位移和旋转都为 0，无需运动")
            return
        if max(abs(dx), abs(dy)) >= 2000 or abs(dyaw) >= 360000:
            self.log("每轴位移须小于 2000 mm，转角须小于 360°")
            return
        if not DISTANCE_MIN_SPEED_MM_S <= spd <= DISTANCE_MAX_SPEED_MM_S:
            self.log("速度上限请输入 10 到 150 mm/s")
            return
        st = self.last_status or {}
        if st.get("safety_flags", 0) & SAFETY_FLAG_STARTUP:
            self.log(STARTUP_ERROR_TEXT)
            return
        now = time.monotonic()
        if now - self.last_rx_time > DISTANCE_STATUS_TIMEOUT_S or not st:
            self.log("暂无新鲜的底盘状态，无法执行距离运动")
            return
        flags = st.get("flags", 0)
        if not flags & FLAG_REL_SUPPORTED or "nav_goal_id16" not in st:
            self.log("下位机固件不支持新版定距反馈，请先更新 S2 固件")
            return
        if (st.get("ops_flags", 0) & 3) != 3:
            self.log("OPS 未就绪，无法执行距离运动")
            return
        if not flags & FLAG_MOTOR_READY or not flags & FLAG_SAFE_STOPPED or flags & FLAG_EMERGENCY_STOP:
            if flags & FLAG_EMERGENCY_STOP:
                self.log("底盘处于急停状态")
            elif not flags & FLAG_MOTOR_READY:
                self.log("底盘电机未就绪，请查看下位机电机状态")
            else:
                self.log("底盘正在等待四轮停机确认")
            return
        self.enable_var.set(False)
        self.pressed_keys.clear()
        self.zero_all()
        latched = st["nav_goal_id16"] if flags & FLAG_RELATIVE else None
        try:
            request_seq = self.rk.send(build_rel_frame, dx, dy, dyaw, spd, True, False,
                                       avoid_sequence=latched)
        except Exception as exc:
            self.log(f"发送距离指令失败: {exc}")
            self.disconnect()
            return
        self.distance_running = True
        self.distance_seq = request_seq
        self.distance_acknowledged = False
        self.distance_fault = None
        self.distance_start_ms = time.monotonic()
        yaw = abs(dyaw) / 1000.0
        turn_mm = math.radians(yaw) * (HALF_LENGTH_MM + HALF_WIDTH_MM)
        travel_s = math.hypot(dx, dy) / spd + max(turn_mm / spd, yaw / 50.0)
        self.distance_deadline = self.distance_start_ms + travel_s + 8.0
        # 记录起点和换算后的目标（与固件同一套公式，用于显示剩余距离）
        st0 = self.last_status or {}
        try:
            x0 = float(st0.get("x_mm", 0)); y0 = float(st0.get("y_mm", 0))
            a0 = float(st0.get("yaw_mdeg", 0)) / 1000.0
            h = (a0 + 180.0) * math.pi / 180.0
            ex = -math.sin(h) * dx - math.cos(h) * dy
            ey = math.cos(h) * dx - math.sin(h) * dy
            self.distance_start = (x0, y0)
            self.distance_target = (x0 + ex, y0 + ey)
        except Exception:
            self.distance_start = None
            self.distance_target = None
        try:
            self.btn_exec.configure(state="disabled", text="执行中…")
        except Exception:
            pass
        self.log("定距点动：前进 %d mm，左移 %d mm，旋转 %.1f°，限速 %d mm/s" % (dx, dy, dyaw / 1000.0, spd))

    def stop_distance(self):
        self._distance_done()
        self.enable_var.set(False)
        self.pressed_keys.clear()
        self.zero_all()
        if self.ser is None or not self.ser.is_open:
            return
        try:
            self.rk.send(build_velocity_frame, 0, 0, 0, False, self.estop_state)
        except Exception as exc:
            self.log(f"发送停止指令失败: {exc}")
            self.disconnect()
            return
        self.log("已发送停止指令（取消距离运动）")

    def _distance_check_timeout(self, now):
        if not self.distance_running:
            return
        if now - self.last_rx_time > DISTANCE_STATUS_TIMEOUT_S:
            self.log("距离运动停止：底盘状态丢失")
        elif not self.distance_acknowledged and now - self.distance_start_ms > DISTANCE_ACK_TIMEOUT_S:
            self.log("距离运动停止：未收到本次指令的确认")
        elif now > self.distance_deadline:
            self.log("距离运动超时：请检查 OPS 和电机状态")
        else:
            return
        self.stop_distance()

    def _send_point_target(self):
        return self.rk.send(build_abs_frame, self.wp_target[0], self.wp_target[1],
                            self.wp_goal_id, True, False,
                            getattr(self, "wp_target_yaw", None), flags8=0x01)

    def send_command(self):
        if not self.rk.connected:
            return
        try:
            if not self.estop_state and self.wp_running and self.wp_target is not None:
                self._send_point_target()
                return
            if not self.estop_state and self.distance_running:
                self.rk.send(build_velocity_frame, 0, 0, 0, True, False)
                return
            enabled = self.active and self.enable_var.get() and not self.estop_state
            manual = enabled and not getattr(self, 'route_mode', False)
            self.rk.send(build_velocity_frame,
                         self.var_vx.get() if manual else 0,
                         self.var_vy.get() if manual else 0,
                         self.var_yaw.get() * 1000 if manual else 0,
                         enabled, self.estop_state)
        except OSError as exc:
            self.log(f"发送失败: {exc}")
            self.disconnect()

    def update_link_chip(self, now):
        if self.ser is None:
            self.link_chip.configure(text="未连接")
            T.chip_paint(self.link_chip, "off")
            return
        if self.last_rx_time == 0.0:
            self.link_chip.configure(text="等待数据")
            T.chip_paint(self.link_chip, "warn")
            return
        if now - self.last_rx_time <= STATUS_TIMEOUT_S:
            self.link_chip.configure(text="状态正常")
            T.chip_paint(self.link_chip, "on")
        else:
            self.link_chip.configure(text="状态丢失")
            T.chip_paint(self.link_chip, "err")

    def on_status(self, status):
        if status is None:
            return
        if (status.get("safety_flags", 0) & SAFETY_FLAG_STARTUP
                and not (self.last_status or {}).get("safety_flags", 0) & SAFETY_FLAG_STARTUP):
            self.log(STARTUP_ERROR_TEXT)
        if not self.last_status or status["uptime_ms"] != self.last_status["uptime_ms"]:
            self.last_rx_time = time.monotonic()
        self.last_status = status
        self.rx_count += 1

        flags = status["flags"]
        for bit, chip in self.flag_chips.items():
            T.chip_paint(chip, "on" if flags & bit else "off")

        last_seq = "—" if status["last_seq"] == 0xFFFF else str(status["last_seq"])
        self.counters_label.configure(
            text=f"运行: {status['uptime_ms'] / 1000.0:.1f} s   最近序号: {last_seq}"
        )
        self.stats_label.configure(
            text="有效: {}   坏帧: {}   溢出: {}   串口错误: {}".format(
                status["valid"], status["bad"], status["overruns"], status["uart_errors"]
            )
        )

        self.update_distance_panel(status)
        self.update_waypoint_panel(status)
        self.draw_bars(status)
        self.history.append((tuple(status["rpm"]), tuple(status["actual_rpm"])))
        now = time.monotonic()
        if now - self.last_plot_time >= 0.08:
            self.last_plot_time = now
            self.draw_plot()

    def update_distance_panel(self, status):
        x_mm = status.get("x_mm")
        y_mm = status.get("y_mm")
        yaw = status.get("yaw_mdeg")
        nav = status.get("nav_state")
        flags = status["flags"]
        ops = status.get("ops_flags", 0)
        nav_name = NAV_STATE_NAMES.get(nav, "--") if nav is not None else "--"
        if flags & FLAG_RELATIVE and flags & FLAG_REL_DEVIATION:
            nav_name = "位移或航向偏差过大"
        elif flags & FLAG_RELATIVE and nav == 6:
            nav_name = "电机故障或动作无效"
        ops_txt = "有效" if (ops & 0x01) else "无效"
        if x_mm is None:
            self.dist_label.configure(
                text="位置: --（固件未上报 OPS）   导航: %s" % nav_name)
        else:
            wheel_txt = ""
            if status.get("wheel_x_mm") is not None:
                corr = status.get("odom_corr_mm_x10")
                wheel_txt = "  轮式: %+.0f,%+.0f" % (
                    status["wheel_x_mm"], status["wheel_y_mm"])
                if corr is not None:
                    wheel_txt += " (差 %.0fmm)" % (corr / 10.0)
            self.dist_label.configure(
                text="位置: %+.0f, %+.0f mm   航向: %s°   OPS: %s%s   导航: %s" % (
                    x_mm, y_mm,
                    ("%.1f" % (yaw / 1000.0)) if yaw is not None else "--",
                    ops_txt, wheel_txt, nav_name))

        if not self.distance_running:
            return
        last_seq = status.get("last_seq")
        if (not flags & FLAG_RELATIVE or status.get("nav_goal_id16") != self.distance_seq
                or last_seq is None or ((last_seq - self.distance_seq) & 0xFFFF) >= 0x8000):
            self.dist_label.configure(text="等待本次定距指令确认…")
            return
        self.distance_acknowledged = True
        # 进度显示：剩余距离 + 已用时间
        elapsed = time.monotonic() - getattr(self, "distance_start_ms", time.monotonic())
        remain_txt = ""
        target = getattr(self, "distance_target", None)
        if target is not None and x_mm is not None:
            remain = math.hypot(target[0] - x_mm, target[1] - y_mm)
            remain_txt = "   剩余 %.0fmm" % remain
        try:
            self.dist_label.configure(
                text="执行中 %.1fs%s   导航: %s" % (elapsed, remain_txt, nav_name))
        except Exception:
            pass
        if nav == 2 and flags & FLAG_SAFE_STOPPED:
            self.log("距离运动完成：OPS 确认到位（用时 %.1fs）" % elapsed)
            self._distance_done()
            self.enable_var.set(False)
        elif nav in (3, 4, 5, 6):
            self.log("距离运动终止：%s（用时 %.1fs）" % (nav_name, elapsed))
            fault = status.get("distance_fault")
            if flags & FLAG_REL_DEVIATION and fault is not None and fault[0] == self.distance_seq:
                seq, phase, reason, along, cross, yaw_error = fault
                self.log("定距超差 #%d：%s · %s；OPS 残差（目标减实测）："
                         "纵向 %+.1f mm，横向 %+.1f mm，航向 %+.2f°" %
                         (seq, REL_FAULT_PHASE[phase], REL_FAULT_REASON[reason],
                          along / 10.0, cross / 10.0, yaw_error / 100.0))
            self.stop_distance()

    def _distance_done(self):
        self.distance_running = False
        self.distance_seq = None
        self.distance_acknowledged = False
        self.distance_fault = None
        try:
            self.btn_exec.configure(state="normal", text="执行距离运动")
        except Exception:
            pass

    # ── 点位序列 ───────────────────────────────────────────────────────────────

    def _wp_parse_points(self):
        points = []
        for line in self.wp_text.get("1.0", "end").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace("，", ",").replace(" ", ",").split(",")
            parts = [item for item in parts if item]
            try:
                x = float(parts[0])
                y = float(parts[1])
                heading = float(parts[2]) if len(parts) > 2 else None
                if not (math.isfinite(x) and math.isfinite(y) and
                        (heading is None or math.isfinite(heading))):
                    raise ValueError("nonfinite waypoint")
            except (ValueError, IndexError):
                return None, "点位格式错误：%s（应写成 x,y 或 x,y,朝向）" % line
            points.append((x, y, heading))
        if not points:
            return None, "点位表为空"
        return points, None

    def _wp_field_to_ops(self, field_x, field_y):
        """场地坐标 -> OPS 显示坐标（起点标定，并按现场结果修正横向镜像）。"""
        x0, y0, a0, fx0, fy0, theta = self.wp_calib
        dxf = field_x - fx0
        dyf = field_y - fy0
        bx = dxf * math.cos(theta) + dyf * math.sin(theta)
        by = -dxf * math.sin(theta) + dyf * math.cos(theta)
        by *= FIELD_BODY_LATERAL_SIGN
        angle = math.radians(a0)
        sina = math.sin(angle)
        cosa = math.cos(angle)
        return (x0 + bx * sina + by * cosa,
                y0 - bx * cosa + by * sina)

    def _wp_field_heading_to_yaw(self, heading_deg):
        """场地航向角 -> OPS 目标航向（0.001°）：A = A0 + (ψ - θ0)。"""
        x0, y0, a0, fx0, fy0, theta = self.wp_calib
        delta = heading_deg - math.degrees(theta)
        while delta > 180.0:
            delta -= 360.0
        while delta <= -180.0:
            delta += 360.0
        return int(round((a0 + delta) * 1000.0))

    def record_point(self):
        """把当前 OPS 位姿记录为路径点（示教模式）。"""
        st = self.last_status or {}
        if st.get("x_mm") is None or not (st.get("ops_flags", 0) & 0x01):
            self.log("OPS 位姿无效，无法记录点位")
            return
        x = st["x_mm"]; y = st["y_mm"]
        yaw = (st.get("yaw_mdeg") or 0) / 1000.0
        content = self.wp_text.get("1.0", "end")
        prefix = "" if content.strip() == "" or content.endswith("\n") else "\n"
        self.wp_text.insert("end", prefix + "%d,%d,%.1f\n" % (int(x), int(y), yaw))
        if self.wp_ops_var.get() and self.wp_teach_start is None:
            self.wp_teach_start = (float(x), float(y), yaw)
            self.log("示教起点已记录 (%d,%d) 朝向 %.1f°——回放时车要放在这里附近" % (
                int(x), int(y), yaw))
        pts, _err = self._wp_parse_points()
        self.log("已记录点位 (%d,%d) 朝向 %.1f°（累计 %d 点）" % (
            int(x), int(y), yaw, len(pts) if pts else 0))

    def execute_waypoints(self):
        if self.estop_state:
            self.log("急停中，不能跑点")
            return
        if self.wp_running:
            self.log("跑点正在进行：请先停止")
            return
        if self.ser is None or not self.ser.is_open:
            self.log("未连接串口")
            return
        if self.distance_running:
            self.log("距离运动进行中，请先等它完成")
            return
        st = self.last_status or {}
        if not (st.get("ops_flags", 0) & 0x01) or st.get("x_mm") is None:
            self.log("OPS 位姿无效，不能跑点（先确认 OPS 已 READY）")
            return
        points, error = self._wp_parse_points()
        if error:
            self.log(error)
            return
        if getattr(self, "wp_ops_var", None) is not None and self.wp_ops_var.get():
            # 示教模式：点位就是 OPS 坐标 + OPS 朝向，不需任何场地换算
            self.wp_calib = None
        else:
            try:
                fx0 = float(self.var_wp_x.get())
                fy0 = float(self.var_wp_y.get())
                heading = float(self.var_wp_h.get())
            except ValueError:
                self.log("起点坐标/朝向不是数字")
                return
            a0 = float(st.get("yaw_mdeg", 0)) / 1000.0
            self.wp_calib = (float(st["x_mm"]), float(st["y_mm"]), a0,
                             fx0, fy0, math.radians(heading))
            from navigation import navigation_map as nav_map
            content = self.wp_text.get("1.0", "end").strip()
            if content in (ROUTE_ZONE1, ROUTE_ZONE2):
                zone = 1 if content == ROUTE_ZONE1 else 2
                planned, plan_error = nav_map.plan_mission(zone,
                    current_pose=(fx0, fy0, heading))
            else:
                table = [(x, y, heading if h is None else h, 1, 45.0, 4.0)
                         for x, y, h in points]
                planned, plan_error = nav_map.plan_waypoints(table, (fx0, fy0, heading))
            if planned is None:
                self.log("场地路线规划失败：%s" % plan_error)
                return
            points = [p[:3] for p in planned]
        if self.wp_calib is None and self.wp_teach_start is not None:
            sx, sy, syaw = self.wp_teach_start
            dx = float(st["x_mm"]) - sx
            dy = float(st["y_mm"]) - sy
            da = abs(((float(st.get("yaw_mdeg", 0)) / 1000.0) - syaw + 180.0) % 360.0 - 180.0)
            if math.hypot(dx, dy) > 200.0 or da > 20.0:
                self.log("当前不在示教起点（偏差 %.0fmm / %.0f°），先自动回示教起点" % (
                    math.hypot(dx, dy), da))
                points = [(sx, sy, syaw)] + list(points)
        # 长段警告（示教模式相邻点 >800mm 容易斜穿区域）
        for i in range(1, len(points)):
            d = math.hypot(points[i][0] - points[i-1][0], points[i][1] - points[i-1][1])
            if d > 800.0:
                self.log("注意：第 %d→%d 点距离 %.0fmm 较长，可能斜穿其它区域" % (i, i+1, d))
        self.wp_points = points
        self.wp_index = 0
        self.wp_results = []
        self.wp_goal_echo_ok = False   # 本轮重新学习：固件是否回显 goal_id
        self.wp_running = True
        self.wp_start_ms = time.monotonic()
        self.wp_point_start_ms = self.wp_start_ms
        self.btn_wp_run.configure(state="disabled", text="跑点中…")
        if self.wp_calib is None:
            self.log("开始跑点（示教模式，OPS 坐标）：共 %d 点" % len(points))
        else:
            self.log("开始跑点：起点(%.0f,%.0f) 车头 %.0f°，共 %d 点" % (
                fx0, fy0, heading, len(points)))
        self._wp_goto_current()

    def _wp_goto_current(self):
        if self.wp_index >= len(self.wp_points):
            self._wp_finish()
            return
        point = self.wp_points[self.wp_index]
        fx, fy = point[0], point[1]
        heading = point[2] if len(point) > 2 else None
        if self.wp_calib is None:
            # 示教模式：直接使用记录的 OPS 坐标/朝向
            self.wp_target = (fx, fy)
            self.wp_target_yaw = (None if heading is None else int(round(heading * 1000)))
        else:
            self.wp_target = self._wp_field_to_ops(fx, fy)
            self.wp_target_yaw = (None if heading is None
                                  else self._wp_field_heading_to_yaw(heading))
        self.wp_goal_id = (self.wp_goal_id + 1) & 0xFFFFFFFF
        self.wp_goal_active = False   # 必须观察到 nav=运动中 才算新目标已生效
        self.wp_retry = 0
        self.wp_point_start_ms = time.monotonic()
        self.log("→ 第 %d/%d 点 场地(%.0f,%.0f)%s → OPS(%.0f,%.0f)" % (
            self.wp_index + 1, len(self.wp_points), fx, fy,
            (" 朝向%.0f°" % heading) if heading is not None else "",
            self.wp_target[0], self.wp_target[1]))
        # 立即发一帧，后续由 send_command 每 50ms 重发
        try:
            self.wp_goal_seq = self._send_point_target()
        except Exception as exc:
            self.log("发送目标失败: %s" % exc)
            self.disconnect()
            self.stop_waypoints()

    def _wp_check_timeout(self):
        if self.wp_running and time.monotonic() - self.wp_point_start_ms > 45.0:
            self.log("第 %d 点超时 45s，跑点已停止" % (self.wp_index + 1))
            self._wp_abort()
            return True
        return False

    def _wp_status_acknowledged(self, status):
        # 0x81 回显最近接受的指令序号，先确认固件见过本点再处理导航状态。
        seq = status.get("last_seq")
        first_seq = self.wp_goal_seq
        return (seq is not None and first_seq is not None
                and ((seq - first_seq) & 0xFFFF) < 0x8000)

    def update_waypoint_panel(self, status):
        if not self.wp_running:
            return
        if self._wp_check_timeout():
            return
        if status.get("flags", 0) & FLAG_RELATIVE:
            return
        nav = status.get("nav_state")
        x_mm = status.get("x_mm")
        y_mm = status.get("y_mm")
        nav_name = NAV_STATE_NAMES.get(nav, "--") if nav is not None else "--"
        elapsed = time.monotonic() - self.wp_start_ms
        remain_txt = ""
        remain_mm = None
        if x_mm is not None and y_mm is not None and self.wp_target is not None:
            remain_mm = math.hypot(self.wp_target[0] - x_mm, self.wp_target[1] - y_mm)
            remain_txt = "剩余 %.0fmm" % remain_mm
        now_mono = time.monotonic()
        if now_mono - getattr(self, "wp_last_log_ms", 0.0) >= 1.5:
            self.wp_last_log_ms = now_mono
            self.log("  [%d] nav=%s pos=(%s,%s) 目标=(%.0f,%.0f) 剩余=%s" % (
                self.wp_index + 1, nav_name,
                ("%d" % x_mm) if x_mm is not None else "--",
                ("%d" % y_mm) if y_mm is not None else "--",
                self.wp_target[0] if self.wp_target else 0,
                self.wp_target[1] if self.wp_target else 0,
                ("%.0f" % remain_mm) if remain_mm is not None else "--"))
        try:
            self.wp_label.configure(
                text="第 %d/%d 点  %.1fs  %s  %s" % (
                    self.wp_index + 1, len(self.wp_points),
                    time.monotonic() - self.wp_point_start_ms,
                    remain_txt, nav_name))
        except Exception:
            pass
        if not self._wp_status_acknowledged(status):
            return
        # 0x81 [93..94] 回显本帧 nav_state 所属目标的 goal_id 低 16 位。
        # 导航终态（到位/取消/超时）会锁存到下一条目标被接受为止，串口在途帧里
        # 会出现「上一目标的 ARRIVED」紧跟新目标，仅靠 nav==1 无法区分。
        # 固件支持回显时第一次匹配就打开开关，之后不匹配的状态帧一律丢弃；
        # 旧固件（这两个字节是栈上的随机值）永不匹配，开关保持关闭，行为与旧版一致。
        echoed_goal = status.get("nav_goal_id16")
        if echoed_goal is not None:
            if echoed_goal == (self.wp_goal_id & 0xFFFF):
                self.wp_goal_echo_ok = True
            elif getattr(self, "wp_goal_echo_ok", False):
                return
        if nav == 1:
            self.wp_goal_active = True
        elif nav == 2:
            fx, fy = self.wp_points[self.wp_index][0], self.wp_points[self.wp_index][1]
            if not self.wp_goal_active:
                return
            if remain_mm is None or remain_mm > 25.0:
                return
            if self.wp_target_yaw is not None:
                yaw = status.get("yaw_mdeg")
                if yaw is None:
                    return
                yaw_error = (self.wp_target_yaw - yaw + 180000) % 360000 - 180000
                if abs(yaw_error) > 3000:
                    return
            error_mm = remain_mm
            self.wp_results.append((fx, fy, error_mm))
            self.log("第 %d 点到位 场地(%.0f,%.0f) 误差 %.0fmm 用时 %.1fs" % (
                self.wp_index + 1, fx, fy, error_mm or 0.0,
                time.monotonic() - self.wp_point_start_ms))
            if self.wp_single_var.get():
                self.log("单步：第 %d 点完成，已暂停（取消勾选单步后继续跑点）" % self.wp_index)
                self.wp_running = False
                self.wp_target = None
                self.wp_target_yaw = None
                self.wp_goal_active = False
                self.btn_wp_run.configure(state="normal", text="开始跑点")
                self.wp_index += 1
                return
            self.wp_index += 1
            self._wp_goto_current()
        elif nav == 3 and self.wp_retry < 2:
            self.wp_retry += 1
            self.wp_goal_active = False
            self.wp_goal_id = (self.wp_goal_id + 1) & 0xFFFFFFFF
            self.log("第 %d 点被取消（可能链路短暂超时），自动重试 %d/2" % (
                self.wp_index + 1, self.wp_retry))
            try:
                self.wp_goal_seq = self._send_point_target()
            except Exception:
                pass
        elif nav in (3, 4, 5, 6):
            self.log("第 %d 点异常终止：%s，跑点已停止" % (self.wp_index + 1, nav_name))
            self._wp_abort()

    def skip_waypoint(self):
        if not self.wp_running:
            return
        self.log("跳过第 %d 点" % (self.wp_index + 1))
        self.wp_index += 1
        self._wp_goto_current()

    def stop_waypoints(self):
        was_running = self.wp_running
        self.wp_running = False
        self.wp_target = None
        self.enable_var.set(False)
        try:
            self.btn_wp_run.configure(state="normal", text="开始跑点")
        except Exception:
            pass
        if was_running and self.ser is not None and self.ser.is_open:
            try:
                self.rk.send(build_velocity_frame, 0, 0, 0, False, self.estop_state)
            except Exception:
                pass
        if was_running:
            self.log("跑点已停止")

    def _wp_abort(self):
        self.stop_waypoints()

    def _wp_finish(self):
        total = time.monotonic() - self.wp_start_ms
        self.wp_running = False
        self.wp_target = None
        try:
            self.btn_wp_run.configure(state="normal", text="开始跑点")
        except Exception:
            pass
        self.log("跑点完成：%d 点，总用时 %.1fs" % (len(self.wp_results), total))
        for index, (fx, fy, error_mm) in enumerate(self.wp_results, 1):
            self.log("  点%d (%.0f,%.0f) 误差 %.0fmm" % (index, fx, fy, error_mm or 0.0))

    def load_route(self):
        """按所选起点区载入规则路线，并同步起点坐标/车头朝向。"""
        if self.wp_running:
            self.log("跑点进行中，不能更换路线")
            return
        if "启停区1" in self.wp_route_var.get():
            text, fx, fy, heading = ROUTE_ZONE1, "2250", "150", "180"
        else:
            text, fx, fy, heading = ROUTE_ZONE2, "150", "150", "0"
        self.wp_text.delete("1.0", "end")
        self.wp_text.insert("1.0", text)
        self.var_wp_x.set(fx)
        self.var_wp_y.set(fy)
        self.var_wp_h.set(heading)
        self.log("已载入规则路线：%s，起点(%s,%s) 车头 %s°（如实际朝向不同请改车头°）" % (
            self.wp_route_var.get(), fx, fy, heading))

    def draw_bars(self, status):
        canvas = self.bars_canvas
        canvas.delete("all")
        width = max(int(canvas["width"]), canvas.winfo_width())
        height = max(int(canvas["height"]), canvas.winfo_height())
        # 布局：左侧 62px 轮名，右侧 210px 读数，中间为对称条形区。
        # 条形严格不越过 label_x，避免长条压住读数。
        label_x = width - 210
        zone_left = 62
        center = (zone_left + label_x) / 2.0
        half = max(20.0, (label_x - zone_left) / 2.0)
        # 底部留 18px 给图例，四行均分剩余高度
        row_h = (height - 18) / 4.0

        def row_backdrop(i):
            if i % 2 == 0:
                canvas.create_rectangle(0, row_h * i, width, row_h * (i + 1),
                                        fill=T.ROW_TINT, outline="")

        if status is None:
            # 空闲态：画刻度骨架，避免整块空白
            for i, name in enumerate(WHEEL_NAMES):
                y = row_h * (i + 0.5)
                row_backdrop(i)
                canvas.create_text(16, y, text=name, anchor="w",
                                   fill=T.TEXT_GHOST, font=(T.MONO_FAMILY, 10, "bold"))
                canvas.create_line(center, y - 12, center, y + 12, fill=T.AXIS_CLR)
                canvas.create_text(width - 12, y, text="T --   A --", anchor="e",
                                   font=(T.MONO_FAMILY, 9), fill=T.TEXT_GHOST)
            canvas.create_text(16, height - 8, text="等待状态帧",
                               anchor="w", fill=T.TEXT_GHOST, font=(T.MONO_FAMILY, 8))
            return

        target_rpm = status["rpm"]
        actual_rpm = status["actual_rpm"]
        display_limit = display_rpm_limit(target_rpm + actual_rpm)
        for i, name in enumerate(WHEEL_NAMES):
            y = row_h * (i + 0.5)
            row_backdrop(i)
            canvas.create_text(16, y, text=name, anchor="w",
                               fill=T.WHEEL_COLORS[i],
                               font=(T.MONO_FAMILY, 10, "bold"))
            canvas.create_line(center, y - 12, center, y + 12, fill=T.AXIS_CLR)
            target = target_rpm[i]
            x = center + target / display_limit * half
            color = T.BAR_POS if target >= 0 else T.BAR_NEG
            canvas.create_rectangle(center, y - 8, x, y + 8, fill=color, outline="")

            actual = actual_rpm[i]
            if actual is not None:
                actual_x = center + actual / display_limit * half
                canvas.create_line(
                    actual_x, y - 13, actual_x, y + 13,
                    fill=T.MARK_ACTUAL, width=2,
                )
                actual_text = f"{actual:+.1f}"
            else:
                actual_text = "--"
            canvas.create_text(
                width - 12, y, text=f"T {target:+d}   A {actual_text}",
                anchor="e", font=(T.MONO_FAMILY, 9), fill=T.TEXT,
            )
        canvas.create_text(16, height - 8, text=f"目标 T（色条）   实际 A（白线）   ±{display_limit} rpm",
                           anchor="w", fill=T.TEXT_FAINT, font=(T.MONO_FAMILY, 8))

    def draw_plot(self):
        canvas = self.plot_canvas
        canvas.delete("all")
        width = canvas.winfo_width()
        height = canvas.winfo_height()
        if width <= 1:
            width = int(canvas["width"])
        if height <= 1:
            height = int(canvas["height"])
        left, right, top, bottom = 52, 10, 20, 16
        plot_w = max(1, width - left - right)
        plot_h = max(1, height - top - bottom)
        display_limit = display_rpm_limit(
            value for sample in self.history for group in sample for value in group
        )

        # 纵向次网格：把大格再切 4 份，读数时更容易定位
        for i in range(1, 5):
            x = left + plot_w * i / 5.0
            canvas.create_line(x, top, x, top + plot_h, fill=T.GRID_MINOR)

        # 横向刻度按可用高度自适应：矮图上少画几条，避免数字挤在一起
        if plot_h >= 150:
            levels = (-display_limit, -display_limit // 2, 0,
                      display_limit // 2, display_limit)
        else:
            levels = (-display_limit, 0, display_limit)
        for level in levels:
            y = top + (display_limit - level) / (2.0 * display_limit) * plot_h
            color = T.AXIS_CLR if level == 0 else T.GRID_MAJOR
            canvas.create_line(left, y, left + plot_w, y, fill=color)
            canvas.create_text(left - 7, y, text=str(level), anchor="e",
                               fill=T.TEXT_FAINT, font=(T.MONO_FAMILY, 8))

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

                color = WHEEL_COLORS[wheel]
                dash = T.WHEEL_DASHES[wheel]
                # 目标：细虚线（每条线用不同线型，颜色分辨不出也能区分）
                canvas.create_line(*target_points, fill=color, width=1,
                                   dash=dash if dash else (5, 3))
                # 实际：实线，下面垫一层暗色描边让它更立体
                for segment in actual_segments:
                    canvas.create_line(*segment, fill=T.PLOT_BG, width=4)
                for segment in actual_segments:
                    canvas.create_line(*segment, fill=color, width=2)
        else:
            canvas.create_text(
                left + plot_w // 2, top + plot_h // 2, text="等待状态帧…",
                fill=T.TEXT_GHOST, font=("Microsoft YaHei UI", 11),
            )

        # 图例：色块 + 轮名，放在左上角（线型说明由上方小节头承担）
        lx = left - 4
        for wheel, name in enumerate(WHEEL_NAMES):
            x0 = lx + wheel * 46
            canvas.create_line(x0, 10, x0 + 14, 10, fill=WHEEL_COLORS[wheel], width=2)
            canvas.create_text(x0 + 19, 10, text=name, anchor="w",
                               fill=WHEEL_COLORS[wheel],
                               font=(T.MONO_FAMILY, 9, "bold"))

    def suspend_controls(self):
        """Release motion controls before hiding the page or leaving the window."""
        self.enable_var.set(False)
        self.teleop_var.set(False)
        self.pressed_keys.clear()
        self.zero_all()
        if self.ser is not None:
            self.send_command()

    def restyle(self):
        """主题热切换后重刷本页的 tk 原生控件与画布。只改外观。"""
        try:
            T.restyle_legacy_widgets(self.root)
            T.style_danger_button(self.estop_button, armed=self.estop_state)
            T.style_canvas(self.bars_canvas)
            T.style_canvas(self.plot_canvas)
            self.draw_bars(self.last_status)
            self.draw_plot()
        except Exception:
            pass

    def shutdown(self):
        if self.closed:
            return
        self.closed = True
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None
        self.disconnect(quiet=True)

    def on_close(self):
        self.shutdown()
        self.window.destroy()


def run_selftest():
    assert calculate_wheel_rpm(100, 0, 0) == [24, 24, 24, 24]
    assert calculate_wheel_rpm(0, 100, 0) == [-24, 24, -24, 24]
    assert calculate_wheel_rpm(0, 0, 60) == [-72, 72, 72, -72]
    assert calculate_wheel_rpm(20000, 10000, 0) == [1000, 3000, 1000, 3000]
    assert display_rpm_limit([32, -32, None]) == 300
    assert display_rpm_limit([1000, 3000, -3100.1]) == 3200
    assert crc16_ccitt(b"123456789") == 0x29B1, "CRC-16/CCITT-FALSE check value"
    frame = build_velocity_frame(0, 100, 0, 0, True, False)
    assert frame.hex() == "a55a010100001000640000000000000000000000010000003fe9", frame.hex()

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

    legacy_payload = bytes(payload[:STATUS_LEGACY_PAYLOAD_SIZE])
    legacy_status = parse_status(legacy_payload)
    assert legacy_status["rpm"] == [-123, 250, 0, 0]
    assert legacy_status["actual_valid_mask"] == 0
    assert legacy_status["actual_rpm"] == [None, None, None, None]

    corrupted = bytearray(status_frame)
    corrupted[10] ^= 0xFF
    parser2 = FrameParser()
    assert parser2.feed(bytes(corrupted) + status_frame)[0][0] == MSG_CHASSIS_STATUS
    assert parser2.crc_errors == 1
    print("selftest ok: CRC / frames / measured RPM / mecanum kinematics / display range")


def main():
    if "--selftest" in sys.argv:
        run_selftest()
        return
    if serial is None:
        print("未安装 pyserial，请先运行: pip install pyserial")
        return
    T.dpi_aware()
    root = tk.Tk()
    T.apply_theme(root)
    T.set_icon(root)
    App(root)
    root.update_idletasks()
    T.dark_titlebar(root)
    root.mainloop()


if __name__ == "__main__":
    main()
