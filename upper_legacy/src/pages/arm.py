# -*- coding: utf-8 -*-
"""机械臂调试页：直连下位机串口（A5 5A 协议），控制/监视 Z(升降) 与 X(伸缩) 两轴。

协议实现已抽到 `core/rk_protocol.py`（常量来源固件 `APP/rk_protocol.h`，可单独
自测）；本文件只负责 UI + 串口会话 + 运行态调度。

线程模型（P0-1）：
- 后台线程（串口读线程 / init / calib / multi / seq worker）**绝不碰 Tk**：
  更新界面一律 `ctx.call_soon(...)`（内部 shell.post → 主线程队列）；`_append_log`
  在后台线程调用时只投递，真正写 Text 前 `assert in_main_thread()`。
- 等待轴状态/夹爪状态用 `threading.Event` + `time.monotonic()`，不 sleep 轮询。

生命周期（P0-2 / P0-4）：
- 页面定时器一律用 `Page.after()`（基类登记，teardown 时统一 after_cancel）；
- 串口读线程异常退出 → `SerialWorker.on_closed` 回调 → 主线程置“已断线”→
  释放句柄 → 事件驱动退避重连 1s→2s→4s→8s，连续失败 10 次停止并提示手动重连；
- 主题热切换只重建 UI：串口会话/收帧数据/日志由 `snapshot()`/`state_keep()` 保留。

运行态互斥（P0-5）：
- `self._busy_kind ∈ {None,'init','calib','seq','move'}`；任一流程开始前
  `_begin_busy()`，冲突直接拒绝；忙态禁用所有运动命令按钮，只放行停止/急停/
  清故障/清堵转保护；急停强制清 busy。

串口租约（P1-2）：打开前向 `core.serial_lease` 登记端口，与 legacy 旧页面
（底盘/OPS9）共用同一张表，避免两页同时抢占同一个 COM 口。
"""
import threading
import time
import traceback
from collections import deque
import tkinter as tk
from tkinter import ttk

try:
    import serial
    import serial.tools.list_ports
except Exception:  # pragma: no cover - vendor 不在 path 时给出可读提示
    serial = None

import ui_theme as T
from rk import rk_protocol as proto
from core import serial_lease
from core import ui
from core.page import Page, in_main_thread
from core.registry import page

# ── 协议常量（唯一来源 core/rk_protocol.py；这里保留模块级别名兼容旧引用）──
FRAME_HEAD = proto.FRAME_HEAD
PROTO_VER = proto.PROTO_VER
MSG_ARM_CMD = proto.MSG_ARM_CMD
MSG_ARM_STATUS = proto.MSG_ARM_STATUS
MSG_GRIPPER_STATUS = proto.MSG_GRIPPER_STATUS
MSG_CHASSIS_STATUS = proto.MSG_CHASSIS_STATUS
MSG_DIAG_STATUS = proto.MSG_DIAG_STATUS
ARM_STATUS_LEN = proto.ARM_STATUS_LEN
GRIPPER_STATUS_LEN = proto.GRIPPER_STATUS_LEN
DIAG_STATUS_LEN = proto.DIAG_STATUS_LEN
MAX_PAYLOAD = proto.MAX_PAYLOAD

OP_HOME = proto.OP_HOME
OP_MOVE = proto.OP_MOVE
OP_STOP = proto.OP_STOP
OP_CLEAR = proto.OP_CLEAR
OP_SETZERO = proto.OP_SETZERO
OP_JOG = proto.OP_JOG
OP_CLEAR_PROTECT = proto.OP_CLEAR_PROTECT
OP_TRAVEL_TEST = proto.OP_TRAVEL_TEST
OP_GRIPPER = proto.OP_GRIPPER
OP_SET_MPR = proto.OP_SET_MPR
OP_SET_MAX = proto.OP_SET_MAX
OP_GRIP_ZERO = proto.OP_GRIP_ZERO
OP_NAMES = proto.OP_NAMES
STATE_NAMES = proto.STATE_NAMES
FAULT_NAMES = proto.FAULT_NAMES
AXES = proto.AXES
JOG_MM = proto.JOG_MM

crc16_ccitt = proto.crc16_ccitt
build_frame = proto.build_frame
arm_cmd_frame = proto.arm_cmd_frame
parse_arm_status = proto.parse_arm_status
parse_gripper_status = proto.parse_gripper_status

BAUD_DEFAULT = 460800
RECONNECT_MAX = 10            # 连续失败 10 次停止自动重连（P0-4）
RECONNECT_CAP_MS = 8000       # 退避上限 8s
BUSY_TEXT = {
    'init': '初始化中…（Z、X 依次回原点）',
    'calib': '校准中…（Z 然后 X）',
    'seq': '序列运行中…',
    'move': '联动/应用校准中…',
}
BUSY_LABEL = {'init': '初始化', 'calib': '校准', 'seq': '序列', 'move': '运动'}


class SerialWorker:
    """后台串口读写线程：收帧解析 → 回调；发送走同一把锁。

    所有回调都发生在**后台线程**：页面必须自己 `ctx.call_soon` 回主线程再碰 Tk。
    `on_closed(reason)` 只在「非主动停止」的异常断开时回调一次（P0-4）。
    """

    def __init__(self, port, baud, on_arm, on_chassis, on_error,
                 on_gripper=None, on_closed=None, on_diag=None):
        self.on_gripper = on_gripper
        self.on_closed = on_closed
        self.on_diag = on_diag
        self.port = port
        self.baud = baud
        self.on_arm = on_arm
        self.on_chassis = on_chassis
        self.on_error = on_error
        self.ser = None
        self._stop = threading.Event()
        self._tx_lock = threading.Lock()
        self._seq_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._thread = None
        self._seq = 0
        self._closed_reported = False
        self.frames = 0
        self.bad = 0
        self.last_rx = 0.0        # time.monotonic() 时间戳
        self.rate_hz = 0.0
        self._rate_ts = 0.0
        self._rate_n = 0
        self.buf = bytearray()

    # ── 生命周期 ────────────────────────────────────────────────────────────
    def start(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.05,
                                 write_timeout=0.5)
        self.ser.reset_input_buffer()
        self._thread = threading.Thread(target=self._loop, name='arm-serial',
                                        daemon=True)
        self._thread.start()

    def alive(self):
        """读线程是否还活着（断线检测/状态灯用）。"""
        th = self._thread
        return bool(th is not None and th.is_alive() and not self._stop.is_set())

    def stop(self):
        """主动停止：先置 stop 让读线程退出，再关句柄（不触发 on_closed）。"""
        self._stop.set()
        th = self._thread
        if th is not None and th is not threading.current_thread():
            th.join(timeout=1.5)
        self._thread = None
        self._close_serial()
        with self._state_lock:
            self._closed_reported = True    # 主动停止不再上报“断线”

    def _close_serial(self):
        ser, self.ser = self.ser, None
        try:
            if ser is not None and getattr(ser, 'is_open', False):
                ser.close()
        except Exception:
            pass

    def _report_closed(self, reason):
        """异常断开：只回调一次（幂等），页面在主线程释放句柄 + 退避重连。"""
        if self._stop.is_set():
            return
        with self._state_lock:
            if self._closed_reported:
                return
            self._closed_reported = True
        try:
            self._close_serial()
        except Exception:
            pass
        if self.on_closed is not None:
            try:
                self.on_closed(reason)
            except Exception:
                traceback.print_exc()

    # ── 发送 ────────────────────────────────────────────────────────────────
    def next_seq(self):
        with self._seq_lock:            # P1-8：worker 线程也会取序号，必须加锁
            self._seq = (self._seq + 1) & 0xFFFF
            return self._seq

    def send(self, data):
        ser = self.ser
        if ser is None or not getattr(ser, 'is_open', False):
            return False
        try:
            with self._tx_lock:
                ser.write(data)
            return True
        except Exception as exc:
            self.on_error('串口发送失败：%s' % exc)
            self._report_closed('串口发送失败：%s' % exc)
            return False

    # ── 接收 ────────────────────────────────────────────────────────────────
    def _loop(self):
        while not self._stop.is_set():
            ser = self.ser
            try:
                data = ser.read(256) if ser is not None else b''
            except Exception as exc:
                if not self._stop.is_set():
                    self.on_error('串口读取失败：%s' % exc)
                    self._report_closed('串口读取失败：%s' % exc)
                break
            if data:
                self.buf += data
                try:
                    frames, bad = proto.extract_frames(self.buf)
                except Exception:
                    # 解析异常不能让接收线程退出
                    self.buf.clear()
                    self.bad += 1
                    continue
                self.bad += bad
                for msg_type, payload, _seq in frames:
                    try:
                        self._dispatch(msg_type, payload)
                    except Exception:
                        # 单个回调出错也不能让接收线程退出（页面自己兜异常）
                        traceback.print_exc()

    def _dispatch(self, msg_type, payload):
        self.frames += 1
        now = time.monotonic()
        self.last_rx = now
        if self._rate_ts == 0.0:
            self._rate_ts = now
        else:
            self._rate_n += 1
            span = now - self._rate_ts
            if span >= 1.0:
                self.rate_hz = self._rate_n / span
                self._rate_ts = now
                self._rate_n = 0
        if msg_type == proto.MSG_ARM_STATUS:
            st = proto.parse_arm_status(payload, rx_ms=time.time())
            if st is not None:
                self.on_arm(st)
        elif msg_type == proto.MSG_GRIPPER_STATUS:
            gst = proto.parse_gripper_status(payload, rx_ms=time.time())
            if gst is not None and self.on_gripper is not None:
                self.on_gripper(gst)
        elif msg_type == proto.MSG_CHASSIS_STATUS:
            self.on_chassis(proto.parse_chassis_status(payload))
        elif msg_type == proto.MSG_DIAG_STATUS:
            dst = proto.parse_diag_status(payload, rx_ms=time.time())
            if dst is not None and self.on_diag is not None:
                self.on_diag(dst)


@page('dev.arm', '机械臂', order=15, group='device')
class ArmPage(Page):
    """机械臂调试：连接串口、查看两轴状态、发 HOME/JOG/MOVE 等命令。"""

    PORT_HINT = '460800 8N1，同一串口被「底盘电机」占用时需先断开'
    LOG_MAX_LINES = 400

    def __init__(self):
        super().__init__()
        # ── 连接 / 收帧状态（跨主题重建用 snapshot/state_keep 保留）──
        self._lock = threading.Lock()
        self._rx_event = threading.Event()   # 收到任一状态帧时置位，等待用，不轮询
        self._axis_state = {}
        self._gripper = None
        self._diag_status = None      # 0x88 固件诊断帧（Phase2 新增，1Hz）
        self._link_frames = 0
        self._link_bad = 0
        self._pending_error = None
        self._worker = None
        self._port = ''
        self._baud = BAUD_DEFAULT
        self._want_conn = False          # 用户希望保持连接（断线后自动重连）
        self._reconnecting = False
        self._reconnect_tries = 0
        self._reconnect_after = None
        # ── 运行态互斥（P0-5）──
        self._busy_kind = None
        self._abort = threading.Event()
        self._seq_stop = threading.Event()
        self._cmd_buttons = []
        self._calib_results = {}
        # ── UI 运行期状态 ──
        self._log_lines = 0
        self._chart_sample_t = 0.0
        self._tick_id = None

    def build(self, parent, ctx):
        parent.configure(bg=T.BG)
        self._cmd_buttons = []
        self._tick_id = None
        self._log_lines = 0
        self._chart_sample_t = 0.0

        # ── 可滚动容器：内容高度大于窗口时上下滚动，避免卡片被裁掉 ──
        holder = tk.Frame(parent, bg=T.BG)
        holder.pack(fill='both', expand=True)
        canvas = tk.Canvas(holder, bg=T.BG, highlightthickness=0, bd=0)
        vbar = ttk.Scrollbar(holder, orient='vertical', command=canvas.yview)
        canvas.configure(yscrollcommand=vbar.set)
        vbar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        page_frame = tk.Frame(canvas, bg=T.BG)
        win_id = canvas.create_window((0, 0), window=page_frame, anchor='nw')
        page_frame.bind('<Configure>',
                        lambda e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>',
                    lambda e: canvas.itemconfigure(win_id, width=e.width))

        def _on_wheel(event):
            canvas.yview_scroll(int(-event.delta / 120), 'units')
        canvas.bind_all('<MouseWheel>', _on_wheel)
        self._scroll_canvas = canvas
        self._wheel_handler = _on_wheel

        head = tk.Frame(page_frame, bg=T.BG)
        head.pack(fill='x', padx=12, pady=(12, 6))
        ui.label(head, '机械臂调试', font=T.FONT_TITLE, fg=T.TEXT_STRONG,
                 bg=T.BG).pack(side='left')
        ui.notice(head, '直连下位机串口；回零前请确认限位开关已在固件里配置好。',
                  'dim').pack(side='left', fill='x', expand=True, padx=(12, 0))

        self._build_toolbar(page_frame)

        body = tk.Frame(page_frame, bg=T.BG)
        body.pack(fill='x', padx=12, pady=(0, 8))

        # 三列：左=连接/动作/两轴，中=夹爪/曲线，右=联动/序列/校准
        col_left = tk.Frame(body, bg=T.BG)
        col_left.pack(side='left', fill='y', padx=(0, 10))
        col_mid = tk.Frame(body, bg=T.BG)
        col_mid.pack(side='left', fill='both', expand=True, padx=(0, 10))
        col_right = tk.Frame(body, bg=T.BG)
        col_right.pack(side='left', fill='both', expand=True)

        self._build_conn(col_left)
        self._build_actions(col_left)
        self._build_axes(col_left)
        self._build_gripper(col_mid)
        self._build_chart(col_mid)
        self._build_multi(col_right)
        self._build_sequence(col_right)
        self._build_calib(col_right)
        self._build_bottom(page_frame)
        self._bind_hotkeys(parent)

        # 页面定时器走 Page.after：teardown 时由基类统一 after_cancel（P0-2）
        self._tick_id = self.after(120, self._tick)

    # ── 运动命令按钮登记（忙态统一禁用，P0-5）──────────────────────────────
    def _motion_btn(self, parent, text, command, **kwargs):
        btn = ui.button(parent, text, command, **kwargs)
        self._cmd_buttons.append(btn)
        return btn

    # ── 顶部工具条 ─────────────────────────────────────────────────────────
    def _build_toolbar(self, parent):
        bar = tk.Frame(parent, bg=T.BG)
        bar.pack(fill='x', padx=12, pady=(0, 6))
        self.led_canvas = tk.Canvas(bar, width=12, height=12, bg=T.BG,
                                   highlightthickness=0)
        self.led_canvas.pack(side='left', padx=(0, 6))
        self.led_item = self.led_canvas.create_oval(2, 2, 10, 10,
                                                    fill=T.TEXT_FAINT, outline='')
        self.tool_lbl = ui.label(bar, '未连接', fg=T.TEXT_FAINT, bg=T.BG)
        self.tool_lbl.pack(side='left')

        # 右侧主操作：初始化（双轴回零）→ 停止 → 急停；故障/校准在各自卡片
        self.btn_estop = ui.button(bar, '急停', self._tool_estop, kind='danger')
        self.btn_estop.pack(side='right', padx=(8, 0))
        self.btn_stop = ui.button(bar, '停止', self._tool_stop_all)
        self.btn_stop.pack(side='right', padx=(8, 0))
        self.btn_init = self._motion_btn(bar, '初始化（双轴回零）', self._tool_init,
                                         kind='primary')
        self.btn_init.pack(side='right', padx=(8, 0))
        self.btn_clear = ui.button(bar, '清故障', self._tool_clear_all)
        self.btn_clear.pack(side='right', padx=(8, 0))
        self.btn_protect = ui.button(bar, '清堵转保护', self._tool_clear_protect)
        self.btn_protect.pack(side='right', padx=(8, 0))

    # ── 后台线程 → 主线程（P0-1）──────────────────────────────────────────
    def _ui(self, fn, *args):
        """后台线程回主线程更新 UI 的唯一入口：只投递，绝不在后台线程执行回调。

        （旧实现“主循环未运行时直接调用 fn”会在串口线程里碰 Tk → 崩溃/卡死。）
        """
        self.ctx.call_soon(fn, *args)

    def _say(self, text, level='warn'):
        """页面内提示：写日志 + 底部状态条，不弹窗（P1-4 弹窗只留给高层确认）。"""
        self._append_log(text)
        try:
            self.ctx.log(level, text, self.key)
            self.ctx.shell.set_status(
                text, 'warn' if level in ('warn', 'err', 'error') else 'info')
        except Exception:
            pass

    # ── 运行态互斥（P0-5）──────────────────────────────────────────────────
    def _begin_busy(self, kind):
        """开始一个独占流程；已有流程在跑时返回 False（直接拒绝，不排队）。"""
        if self._busy_kind is not None:
            running = BUSY_LABEL.get(self._busy_kind, self._busy_kind)
            self._say('已有「%s」流程在运行，本次操作已拒绝' % running)
            return False
        self._busy_kind = kind
        self._abort = threading.Event()      # 新流程 = 新的中止信号
        self._apply_busy_state()
        self._set_busy_text(BUSY_TEXT.get(kind, '运行中…'), T.ACCENT)
        return True

    def _end_busy(self):
        """流程结束（主线程调用）：解除互斥、恢复运动按钮。"""
        self._busy_kind = None
        self._apply_busy_state()

    def _apply_busy_state(self):
        """按忙态禁用/恢复所有运动命令按钮；停止/急停/清故障始终可用。"""
        busy = self._busy_kind is not None
        state = 'disabled' if busy else 'normal'
        for btn in list(self._cmd_buttons) + [getattr(self, 'btn_init', None),
                                              getattr(self, 'btn_cal_start', None)]:
            if btn is None:
                continue
            try:
                btn.configure(state=state)
            except Exception:
                pass
        if not busy:
            # 校准时“应用结果”只有在有结果时才可用
            try:
                self.cal_apply_btn.configure(
                    state='normal' if self._calib_results else 'disabled')
            except Exception:
                pass

    def _guard_busy(self, what='该操作'):
        """忙态拒绝（返回 True 表示已拒绝）。按钮/快捷键入口统一先调它。"""
        if self._busy_kind is None:
            return False
        self._say('忙（%s）：%s 已拒绝' % (
            BUSY_LABEL.get(self._busy_kind, self._busy_kind), what))
        return True

    def _set_busy_text(self, text, color=T.ACCENT):
        try:
            self.tool_lbl.configure(text=text, fg=color)
        except Exception:
            pass

    # ── 顶部工具条动作（安全命令：任何时候都放行）────────────────────────
    def _tool_estop(self):
        """急停：两轴 STOP + 中止所有在飞流程 + 强制清 busy（P0-5）。"""
        self._abort.set()
        self._seq_stop.set()
        if self._worker is not None:
            for axis, _name, _addr in AXES:
                self._send(OP_STOP, 0, 0, 0, axis=axis)
            self._append_log('急停：两轴已发 STOP')
        else:
            self._append_log('急停：串口未连接，仅中止本页流程')
        self._end_busy()                      # 急停强制清 busy
        self._set_busy_text('急停已发送，请检查机械臂状态', T.DANGER)
        # 急停路径禁止弹窗（P1-4），只写日志 + 状态条
        self.ctx.log('warn', '机械臂急停：两轴已下发 STOP，本页流程已中止', self.key)

    def _tool_stop_all(self):
        """停止：两轴 STOP + 置中止信号；不弹窗。"""
        self._abort.set()
        self._seq_stop.set()
        if self._worker is None:
            self._append_log('停止：串口未连接，仅中止本页流程')
            self._end_busy()
            return
        for axis, _name, _addr in AXES:
            self._send(OP_STOP, 0, 0, 0, axis=axis)
        self._append_log('停止：两轴已下发 STOP')
        self._set_busy_text('已下发停止', T.WARNING)

    def _tool_clear_all(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        for axis, _name, _addr in AXES:
            self._send(OP_CLEAR, 0, 0, 0, axis=axis)
        self._append_log('清故障：两轴已下发 CLEAR_FAULT')

    def _tool_clear_protect(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        for axis, _name, _addr in AXES:
            self._send(OP_CLEAR_PROTECT, 0, 0, 0, axis=axis)
        self._append_log('清堵转保护：两轴已下发')

    # ── 初始化：X、Z 依次回原点 ────────────────────────────────────────────
    def _tool_init(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        if not self._begin_busy('init'):
            return
        self._append_log('==== 初始化开始：Z → X 依次回原点 ====')
        threading.Thread(target=self._init_worker, daemon=True,
                         name='arm-init').start()

    def _finish_flow(self, text, level=T.TEXT_DIM):
        """流程收尾（主线程）：写日志 + 恢复顶部标签。"""
        self._append_log(text)
        self._set_busy_text(text, level)

    def _init_worker(self):
        try:
            ok_all = True
            for axis, name, _addr in AXES:
                if self._abort.is_set():
                    self._append_log('初始化被中止')
                    ok_all = False
                    break
                self._send(OP_HOME, 0, 0, 0, axis=axis)
                self._append_log('%s 回零已下发' % name)
                self._wait_state(axis, lambda s: s['state'] == 1, 25)
                st = self._wait_state(
                    axis, lambda s: s['state'] == 2 and (s['flags'] & 0x01), 120)
                if st is None:
                    ok_all = False
                    self._append_log('%s 回零失败/超时' % name)
                    break
                self._append_log('%s 回零完成 pos=%.2fmm'
                                 % (name, st['pos_cmm'] / 100.0))
            if ok_all and not self._abort.is_set():
                # 初始化同时把夹爪当前位置记为 0°，方便后续按角度操作
                self._send(OP_GRIP_ZERO, 0, 0, 0)
                self._append_log('夹爪当前位置已设为 0°')
                self._wait_gripper(lambda g: g.get('zero_valid', False), 2.0)
            text = ('初始化完成：双轴已回原点' if ok_all
                    else '初始化未完成，请查看日志')
            self._ui(self._finish_flow, text)
        finally:
            self._ui(self._end_busy)
    # ── 实时曲线 ───────────────────────────────────────────────────────────
    CHART_SPAN_S = 30.0

    def _build_chart(self, parent):
        outer, box = ui.card(parent, '实时曲线（30 秒）',
                            'Z/X 位置（mm）与夹爪电流（mA）')
        outer.pack(fill='both', expand=True, pady=(0, 10))
        self.chart = tk.Canvas(box, height=170, bg=T.BG_DEEP,
                               highlightthickness=0)
        self.chart.pack(fill='both', expand=True)
        self._chart_hist = {'t': deque(maxlen=240),
                            'z': deque(maxlen=240),
                            'x': deque(maxlen=240),
                            'i': deque(maxlen=240)}
        legend = tk.Frame(box, bg=T.SURFACE)
        legend.pack(fill='x', pady=(4, 0))
        for text, color in (('Z 位置', T.ACCENT), ('X 位置', T.SUCCESS),
                            ('夹爪电流', T.WARNING)):
            tk.Label(legend, text='■ ' + text, bg=T.SURFACE, fg=color,
                     font=T.FONT_LBL).pack(side='left', padx=(0, 12))

    def _paint_chart(self):
        c = getattr(self, 'chart', None)
        if c is None:
            return
        now = time.monotonic()          # P1-7：间隔/超时统一 monotonic
        if now - getattr(self, '_chart_sample_t', 0.0) < 0.15:
            return
        self._chart_sample_t = now
        hist = self._chart_hist
        with self._lock:
            states = dict(self._axis_state)
            grip = self._gripper
        z = states.get(0, {}).get('pos_cmm')
        x = states.get(1, {}).get('pos_cmm')
        cur = (grip or {}).get('current_ma')
        hist['t'].append(now)
        hist['z'].append(z / 100.0 if z is not None else float('nan'))
        hist['x'].append(x / 100.0 if x is not None else float('nan'))
        hist['i'].append(float(cur) if cur is not None else float('nan'))

        c.delete('all')
        w = max(c.winfo_width(), 120)
        h = max(c.winfo_height(), 80)
        t0 = now - self.CHART_SPAN_S
        pad_l, pad_r, pad_t, pad_b = 46, 54, 14, 18

        # 取值窗口
        zs, xs, is_ = [], [], []
        for t_, zv, xv, iv in zip(hist['t'], hist['z'], hist['x'], hist['i']):
            if t_ < t0:
                continue
            if zv == zv:
                zs.append(zv)
            if xv == xv:
                xs.append(xv)
            if iv == iv:
                is_.append(iv)

        # mm 轴自适应（留 15% 边距，最小跨度 10mm）
        vals = zs + xs
        if vals:
            lo = min(vals)
            hi = max(vals)
            span = max(hi - lo, 10.0)
            lo = lo - span * 0.15
            hi = hi + span * 0.15
        else:
            lo, hi = 0.0, 160.0
        i_max = max(is_) * 1.2 if is_ else 500.0
        i_max = max(i_max, 200.0)

        def sx(t_):
            return pad_l + (t_ - t0) / self.CHART_SPAN_S * (w - pad_l - pad_r)

        def sy_mm(v):
            return h - pad_b - (v - lo) / (hi - lo) * (h - pad_t - pad_b)

        def sy_i(v):
            return h - pad_b - (v / i_max) * (h - pad_t - pad_b)

        # 网格 + 左轴（mm）刻度
        for k in range(5):
            frac = k / 4.0
            y = pad_t + (h - pad_t - pad_b) * frac
            c.create_line(pad_l, y, w - pad_r, y, fill=T.BORDER_SOFT)
            val = hi - (hi - lo) * frac
            c.create_text(pad_l - 4, y, anchor='e', text='%.1f' % val,
                          fill=T.TEXT_FAINT, font=T.FONT_LBL)
        # 右轴（电流）刻度
        for k in range(3):
            frac = k / 2.0
            y = pad_t + (h - pad_t - pad_b) * frac
            val = i_max * (1 - frac)
            c.create_text(w - pad_r + 4, y, anchor='w',
                          text='%.0f' % val, fill=T.WARNING, font=T.FONT_LBL)
        c.create_text(4, 4, anchor='nw', text='mm', fill=T.TEXT_FAINT,
                      font=T.FONT_LBL)
        c.create_text(w - 4, 4, anchor='ne', text='mA', fill=T.WARNING,
                      font=T.FONT_LBL)

        def draw(channel_key, ys, conv, color, width=2):
            pts = []
            for t_, v in zip(hist['t'], hist[channel_key]):
                if t_ < t0 or v != v:
                    continue
                pts.extend((sx(t_), conv(v)))
            if len(pts) >= 4:
                c.create_line(*pts, fill=color, width=width, capstyle='round')
                c.create_oval(pts[-2] - 2, pts[-1] - 2, pts[-2] + 2, pts[-1] + 2,
                              fill=color, outline='')

        draw('i', is_, sy_i, T.WARNING, width=1)
        draw('x', xs, sy_mm, T.SUCCESS, width=2)
        draw('z', zs, sy_mm, T.ACCENT, width=2)

        if not vals and not is_:
            c.create_text(w / 2, h / 2, text='等待数据…', fill=T.TEXT_FAINT,
                          font=T.FONT_BODY)

        # 右上角实时值
        z_txt = '%.2f' % zs[-1] if zs else '--'
        x_txt = '%.2f' % xs[-1] if xs else '--'
        i_txt = '%.0f' % is_[-1] if is_ else '--'
        c.create_text(pad_l + 6, pad_t + 2, anchor='nw',
                      text='Z %s mm   X %s mm   夹爪 %s mA' % (z_txt, x_txt, i_txt),
                      fill=T.TEXT_DIM, font=T.FONT_LBL)
    # ── 底部：日志 + 链路诊断 ───────────────────────────────────────────────
    def _build_bottom(self, parent):
        bottom = tk.Frame(parent, bg=T.BG)
        bottom.pack(fill='both', expand=False, padx=12, pady=(0, 12))
        self._build_log(bottom)
        self._build_diag(bottom)

    def _build_diag(self, parent):
        outer, box = ui.card(parent, '链路诊断')
        outer.pack(side='right', fill='y', padx=(10, 0))
        grid = tk.Frame(box, bg=T.SURFACE)
        grid.pack(fill='both')
        self._diag_refs = {}
        items = [
            ('loop', '循环周期'), ('frames', '上行帧'), ('loss', 'CRC 错'),
            ('age', '状态年龄'), ('txrx', '舵机收发'), ('volt', '舵机电压'),
            ('temp', '舵机温度'), ('cur', '舵机电流'), ('baud', '波特率'),
            ('safety', '安全状态'), ('beat', '心跳丢失'), ('iwdg', '看门狗'),
            # 0x88 固件诊断帧（Phase2 新增，1Hz；没收到时显示 --）
            ('heap', '空闲堆'), ('emin', 'EMM回帧'), ('cloop', '底盘周期'),
        ]
        for idx, (key, title) in enumerate(items):
            row = idx // 3
            col = idx % 3
            cell = tk.Frame(grid, bg=T.SURFACE_ALT)
            cell.grid(row=row, column=col, sticky='nsew', padx=3, pady=3)
            ui.label(cell, title, fg=T.TEXT_FAINT, bg=T.SURFACE_ALT,
                     font=T.FONT_LBL).pack(anchor='w', padx=6, pady=(4, 0))
            lbl = tk.Label(cell, text='--', bg=T.SURFACE_ALT, fg=T.TEXT_STRONG,
                           font=T.FONT_MONO, anchor='w')
            lbl.pack(anchor='w', padx=6, pady=(0, 4))
            self._diag_refs[key] = lbl
        for col in range(3):
            grid.columnconfigure(col, weight=1)

    def _paint_diag(self):
        refs = getattr(self, '_diag_refs', None)
        if not refs:
            return
        with self._lock:
            grip = self._gripper
            diag = self._diag_status
        worker = self._worker
        if worker is not None:
            refs['frames'].configure(text=str(worker.frames))
            refs['loss'].configure(text=str(worker.bad))
        if diag:
            # 0x88 固件诊断帧（Phase2 新增）：堆/延迟/控制周期
            free_heap = diag.get('free_heap', 0)
            min_heap = diag.get('min_free_heap', 0)
            refs['heap'].configure(
                text='%dK / %dK' % (free_heap // 1024, min_heap // 1024),
                fg=T.SUCCESS if min_heap > 4 * 1024 else T.WARNING)
            refs['emin'].configure(text='%dus' % diag.get('emm_reply_us', 0))
            refs['cloop'].configure(
                text='%dms' % diag.get('chassis_loop_max_ms', 0),
                fg=T.SUCCESS if diag.get('chassis_loop_max_ms', 0) <= 22
                else T.WARNING)
        if grip:
            lm = grip.get('loop_max_ms', 0)
            ll = grip.get('loop_last_ms', 0)
            refs['loop'].configure(
                text='%d/%dms' % (lm, ll),
                fg=T.SUCCESS if lm <= 25 else T.WARNING)
            refs['age'].configure(text='%dms' % grip.get('age_ms', 0))
            refs['txrx'].configure(text='%d/%d' % (grip.get('tx', 0),
                                                   grip.get('rx', 0)))
            refs['volt'].configure(text='%.1fV' % (grip.get('voltage', 0) / 10.0))
            refs['temp'].configure(text='%d℃' % grip.get('temperature', 0))
            refs['cur'].configure(text='%dmA' % grip.get('current_ma', 0))
            refs['baud'].configure(text='%d' % grip.get('baud', 0))
            sf = grip.get('safety_flags', 0)
            bad = [n for n, m in (('心跳', 0x01), ('电机', 0x04), ('舵机', 0x08)) if sf & m]
            refs['safety'].configure(
                text='正常' if not bad else '故障:' + ','.join(bad),
                fg=T.SUCCESS if not bad else T.DANGER)
            refs['beat'].configure(text='%d' % grip.get('beat_miss', 0),
                                   fg=T.SUCCESS if grip.get('beat_miss', 0) == 0 else T.WARNING)
            refs['iwdg'].configure(text='开启' if grip.get('iwdg', 0) else '关闭')

    # ── 快捷键 ─────────────────────────────────────────────────────────────
    def _bind_hotkeys(self, parent):
        self._hotkey_widget = parent
        try:
            parent.configure(takefocus=1)
            parent.bind('<KeyPress>', self._on_hotkey)
        except Exception:
            pass

    def _on_hotkey(self, event):
        if self._worker is None:
            return
        key = event.keysym.lower()
        if key in ('w', 's', 'a', 'd'):
            # P0-5：快捷键与按钮走同一套忙态检查，不能绕过禁用
            if self._guard_busy('快捷键点动'):
                return
            axis = 0 if key in ('w', 's') else 1
            mm = JOG_MM if key in ('w', 'd') else -JOG_MM
            self._jog_axis(axis, mm)
            self._append_log('快捷键 %s：%s %.2fmm' % (
                key.upper(), AXES[axis][1], mm))
        elif key == 'space':
            self._tool_stop_all()          # 停止始终放行
        elif key == 'h':
            if self._guard_busy('快捷键初始化'):
                return
            self._tool_init()
    # ── UI 构建 ────────────────────────────────────────────────────────────
    def _build_conn(self, parent):
        outer, box = ui.card(parent, '串口连接', self.PORT_HINT)
        outer.pack(fill='x', pady=(0, 10))

        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x')
        ui.label(row, '端口', fg=T.TEXT_DIM).pack(side='left')
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(row, textvariable=self.port_var, width=12,
                                     values=self._list_ports(), state='readonly')
        self.port_box.pack(side='left', padx=6)
        ui.button(row, '刷新', self._refresh_ports, kind='ghost').pack(side='left')
        self.btn_conn = ui.button(row, '连接', self._toggle_conn, kind='primary')
        self.btn_conn.pack(side='left', padx=6)

        self.lbl_link = ui.label(box, '未连接', fg=T.TEXT_DIM)
        self.lbl_link.pack(fill='x', pady=(6, 0))
        if serial is None:
            ui.label(box, '缺少 pyserial：检查 src/vendor 是否在 sys.path',
                     fg=T.DANGER).pack(fill='x')

    def _build_actions(self, parent):
        outer, box = ui.card(parent, '调试动作')
        outer.pack(fill='x', pady=(0, 10))

        ui.label(box, '轴', fg=T.TEXT_DIM).pack(anchor='w')
        self.axis_var = tk.IntVar(value=0)
        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x', pady=(2, 8))
        for idx, name, _addr in AXES:
            tk.Radiobutton(row, text=name, variable=self.axis_var, value=idx,
                           bg=T.SURFACE, fg=T.TEXT, selectcolor=T.SURFACE_ALT,
                           activebackground=T.SURFACE, activeforeground=T.TEXT_STRONG,
                           font=T.FONT_BODY, command=self._refresh_axis_choice
                           ).pack(side='left', padx=(0, 10))


        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x', pady=(0, 10))
        self._motion_btn(row, '当前位置设零', lambda: self._send(OP_SETZERO),
                         kind='ghost').pack(side='left')

        ui.label(box, '点动（慢速 2mm/s）', fg=T.TEXT_DIM).pack(anchor='w')
        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x', pady=(2, 8))
        for step in (0.1, 0.5, 1.0):
            mm = step
            self._motion_btn(row, '-%.1f' % mm, lambda m=mm: self._jog(-m),
                             width=5).pack(side='left')
            self._motion_btn(row, '+%.1f' % mm, lambda m=mm: self._jog(+m),
                             width=5).pack(side='left', padx=(2, 8))

        ui.label(box, '绝对定位（需已回零）', fg=T.TEXT_DIM).pack(anchor='w')
        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x', pady=(2, 0))
        self.target_var = tk.StringVar(value='0.00')
        tk.Entry(row, textvariable=self.target_var, width=9, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT,
                 relief='flat', font=T.FONT_MONO).pack(side='left')
        ui.label(row, 'mm', fg=T.TEXT_DIM).pack(side='left', padx=4)
        self._motion_btn(row, '前往', lambda: self._move(),
                         kind='success').pack(side='left', padx=6)

        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x', pady=(4, 0))
        ui.label(row, '速度', fg=T.TEXT_DIM).pack(side='left')
        self.speed_var = tk.StringVar(value='')
        tk.Entry(row, textvariable=self.speed_var, width=6, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        ui.label(row, 'mm/s', fg=T.TEXT_DIM).pack(side='left')
        ui.label(row, '加速度', fg=T.TEXT_DIM).pack(side='left', padx=(10, 0))
        self.accel_var = tk.StringVar(value='')
        tk.Entry(row, textvariable=self.accel_var, width=7, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        ui.label(row, 'mm/s²（留空=默认）', fg=T.TEXT_FAINT).pack(side='left')

    # ── 多轴联动 ───────────────────────────────────────────────────────────
    # ── 夹爪（HX-30HM 总线舵机）─────────────────────────────────────────────
    def _build_gripper(self, parent):
        outer, box = ui.card(parent, '夹爪（HX-30HM 总线舵机）',
                            '角度制：0° 为夹爪初始位置，180° 打开')
        outer.pack(fill='x', pady=(0, 10))
        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x')
        ui.label(row, '角度', fg=T.TEXT_DIM).pack(side='left')
        self.grip_deg_var = tk.StringVar(value='0')
        tk.Entry(row, textvariable=self.grip_deg_var, width=6, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        ui.label(row, '°', fg=T.TEXT_DIM).pack(side='left')
        ui.label(row, '速度', fg=T.TEXT_DIM).pack(side='left', padx=(8, 0))
        self.grip_speed_var = tk.StringVar(value='1000')
        tk.Entry(row, textvariable=self.grip_speed_var, width=6, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        self._motion_btn(row, '转到', self._grip_apply, kind='primary').pack(
            side='left', padx=6)
        self._motion_btn(row, '打开 180°', lambda: self._grip_preset('open'),
                         kind='success').pack(side='left', padx=(10, 0))
        self._motion_btn(row, '闭合 0°', lambda: self._grip_preset('close')).pack(
            side='left', padx=4)
        self._motion_btn(row, '位置设为 0°', self._grip_set_zero).pack(
            side='left', padx=4)
        self._build_grip_cards(box)
        self.grip_lbl = ui.label(box, '未连接', fg=T.TEXT_FAINT, wrap=520)
        self.grip_lbl.pack(fill='x', pady=(6, 0))
    def _build_grip_cards(self, parent):
        grid = tk.Frame(parent, bg=T.SURFACE)
        grid.pack(fill='x', pady=(8, 0))
        specs = [
            ('pos', '位置', '°', T.ACCENT),
            ('speed', '速度', '步/s', T.ACCENT),
            ('load', '负载', '%', T.VIOLET),
            ('current', '电流', 'mA', T.WARNING),
            ('voltage', '电压', 'V', T.INFO),
            ('temp', '温度', '℃', T.WARNING),
            ('moving', '状态', '', T.SUCCESS),
            ('error', '错误', '', T.DANGER),
        ]
        self._grip_cards = {}
        for idx, (key, title, unit, color) in enumerate(specs):
            col = idx % 4
            rowi = idx // 4
            cell = tk.Frame(grid, bg=T.BG_DEEP, bd=0,
                            highlightthickness=1,
                            highlightbackground=T.BORDER_SOFT)
            cell.grid(row=rowi, column=col, sticky='nsew', padx=3, pady=3)
            top = tk.Frame(cell, bg=T.BG_DEEP)
            top.pack(fill='x', padx=8, pady=(5, 0))
            ui.label(top, title, fg=T.TEXT_DIM, bg=T.BG_DEEP,
                     font=T.FONT_LBL).pack(side='left')
            ui.label(top, unit, fg=T.TEXT_FAINT, bg=T.BG_DEEP,
                     font=T.FONT_LBL).pack(side='right')
            val = tk.Label(cell, text='--', bg=T.BG_DEEP, fg=color,
                           font=T.FONT_MONO, anchor='w')
            val.pack(fill='x', padx=8, pady=(0, 5))
            self._grip_cards[key] = val
        for c in range(4):
            grid.columnconfigure(c, weight=1, uniform='g')
    def _grip_preset(self, kind):
        self.grip_deg_var.set('180' if kind == 'open' else '0')
        self._grip_apply()

    def _grip_zero(self):
        g = self._gripper or {}
        if not g.get('zero_valid'):
            return 0
        return g.get('zero_raw', 0)

    def _grip_apply(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        if self._guard_busy('夹爪角度'):
            return
        try:
            deg = float(self.grip_deg_var.get())
            speed = int(round(float(self.grip_speed_var.get())))
        except Exception:
            self._say('夹爪角度/速度不是数字')
            return
        g = self._gripper or {}
        if not g.get('zero_valid'):
            self._say('请先点「位置设为 0°」建立角度零点')
            return
        raw = int(round(g.get('zero_raw', 0) + deg * 4096.0 / 360.0)) % 4096
        self._send(OP_GRIPPER, raw, speed, 0)
        self._append_log('夹爪 → %.1f°（raw %d）速度 %d' % (deg, raw, speed))

    def _grip_set_zero(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        if self._guard_busy('夹爪零点'):
            return
        self._send(OP_GRIP_ZERO, 0, 0, 0)
        self._append_log('夹爪：当前位置已设为 0°')
    def _paint_gripper(self):
        g = self._gripper
        cards = getattr(self, '_grip_cards', {})
        if not g:
            for lbl in cards.values():
                lbl.configure(text='--')
            self.grip_lbl.configure(text='未收到夹爪状态', fg=T.TEXT_FAINT)
            return
        pos = g.get('pos', 0)
        pos_mod = pos & 0xFFF
        deg = pos_mod * 360.0 / 4096.0
        speed = g.get('speed', 0)
        load = abs(g.get('load', 0))
        load_pct = (load & 0x7FF) / 10.0 if load > 1023 else load / 10.0
        moving = g.get('moving', 0)
        online = bool(g.get('flags', 0) & 0x01)
        vals = {
            'pos': ('%.1f°' % (g.get('rel_deg_x10', 0) / 10.0)
                    if g.get('zero_valid') else '未设0°'),
            'speed': '%d' % speed,
            'load': '%.1f' % load_pct,
            'current': '%d' % g.get('current_ma', 0),
            'voltage': '%.1f' % (g.get('voltage', 0) / 10.0),
            'temp': '%d' % g.get('temperature', 0),
            'moving': '运动中' if moving else '停止',
            'error': '无' if g.get('err_status', 0) == 0 else '0x%02X' % g.get('err_status', 0),
        }
        for key, text in vals.items():
            if key in cards:
                cards[key].configure(text=text)
        txt = '在线' if online else '离线'
        txt += ' ｜ raw %d ｜ 零点 %s' % (pos_mod,
                                    ('%d' % g.get('zero_raw', 0)
                                     if g.get('zero_valid') else '未设置'))
        txt += ' ｜ 收发 %d/%d' % (g.get('tx', 0), g.get('rx', 0))
        if g.get('err'):
            txt += ' ｜ 应答错误 0x%02X' % g.get('err', 0)
        self.grip_lbl.configure(text=txt, fg=T.SUCCESS if online else T.DANGER)
    def _build_multi(self, parent):
        outer, box = ui.card(parent, '多轴联动',
                            'Z 与 X 同时下发（间隔 30ms），两轴并行运动')
        outer.pack(fill='x', pady=(0, 10))
        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x')
        ui.label(row, 'Z', fg=T.TEXT_DIM).pack(side='left')
        self.mz_var = tk.StringVar(value='60.0')
        tk.Entry(row, textvariable=self.mz_var, width=7, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        ui.label(row, 'mm', fg=T.TEXT_DIM).pack(side='left')
        ui.label(row, 'X', fg=T.TEXT_DIM).pack(side='left', padx=(10, 0))
        self.mx_var = tk.StringVar(value='0.0')
        tk.Entry(row, textvariable=self.mx_var, width=7, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        ui.label(row, 'mm', fg=T.TEXT_DIM).pack(side='left')
        ui.label(row, '速度', fg=T.TEXT_DIM).pack(side='left', padx=(10, 0))
        self.ms_var = tk.StringVar(value='80')
        tk.Entry(row, textvariable=self.ms_var, width=5, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)

        row2 = tk.Frame(box, bg=T.SURFACE)
        row2.pack(fill='x', pady=(4, 0))
        ui.label(row2, '加速度', fg=T.TEXT_DIM).pack(side='left')
        self.ma_var = tk.StringVar(value='500')
        tk.Entry(row2, textvariable=self.ma_var, width=6, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        self._motion_btn(row2, '联动前往', self._multi_move,
                         kind='primary').pack(side='left', padx=8)
        self.multi_lbl = ui.label(box, '两轴都需已回零', fg=T.TEXT_FAINT, wrap=520)
        self.multi_lbl.pack(fill='x', pady=(6, 0))

    # ── 动作序列 ───────────────────────────────────────────────────────────
    def _build_sequence(self, parent):
        outer, box = ui.card(parent, '动作序列',
                            '每行一步：Z(mm),X(mm),停留(ms)；# 开头为注释')
        outer.pack(fill='both', expand=True, pady=(0, 10))
        self.seq_text = tk.Text(box, height=6, width=38, bg=T.BG_DEEP,
                                insertbackground=T.ACCENT, relief='flat',
                                font=T.FONT_MONO_S, wrap='none')
        self.seq_text.pack(fill='both', expand=True)
        self.seq_text.insert('1.0',
                             '0,0,0\n'
                             '60,0,200\n'
                             '60,70,200\n'
                             '10,70,300\n'
                             '60,70,200\n'
                             '60,0,200\n')
        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x', pady=(6, 0))
        self._motion_btn(row, '运行序列', self._run_sequence,
                         kind='success').pack(side='left')
        ui.button(row, '停止', self._stop_sequence,
                  kind='danger').pack(side='left', padx=6)
        self.seq_lbl = ui.label(box, '空闲', fg=T.TEXT_DIM)
        self.seq_lbl.pack(fill='x', pady=(4, 0))

    def _build_calib(self, parent):
        outer, box = ui.card(parent, '行程校准（双轴，双原点）',
                            '依次：Z、X 回下原点 → 慢速走到上端原点 → 算 mm/rev')
        outer.pack(fill='x', pady=(0, 10))

        row = tk.Frame(box, bg=T.SURFACE)
        row.pack(fill='x')
        ui.label(row, 'Z 行程', fg=T.TEXT_DIM).pack(side='left')
        self.nominal_z_var = tk.StringVar(value='144.7')
        tk.Entry(row, textvariable=self.nominal_z_var, width=6, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        ui.label(row, 'mm', fg=T.TEXT_DIM).pack(side='left')
        ui.label(row, 'X 行程', fg=T.TEXT_DIM).pack(side='left', padx=(10, 0))
        self.nominal_x_var = tk.StringVar(value='77.4')
        tk.Entry(row, textvariable=self.nominal_x_var, width=6, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        ui.label(row, 'mm', fg=T.TEXT_DIM).pack(side='left')

        row2 = tk.Frame(box, bg=T.SURFACE)
        row2.pack(fill='x', pady=(4, 0))
        ui.label(row2, '测试速度', fg=T.TEXT_DIM).pack(side='left')
        self.cal_speed_var = tk.StringVar(value='20')
        tk.Entry(row2, textvariable=self.cal_speed_var, width=5, bg=T.BG_DEEP,
                 fg=T.TEXT_STRONG, insertbackground=T.ACCENT, relief='flat',
                 font=T.FONT_MONO).pack(side='left', padx=3)
        ui.label(row2, 'mm/s', fg=T.TEXT_DIM).pack(side='left')

        row3 = tk.Frame(box, bg=T.SURFACE)
        row3.pack(fill='x', pady=(6, 0))
        self.btn_cal_start = self._motion_btn(row3, '开始校准（Z → X）',
                                              self._start_calib, kind='primary')
        self.btn_cal_start.pack(side='left')
        self.cal_apply_btn = self._motion_btn(row3, '应用校准结果（双轴）',
                                              self._apply_calib)
        self.cal_apply_btn.pack(side='left', padx=8)
        self.cal_apply_btn.configure(state='disabled')

        self.calib_lbl = ui.label(box, '尚未校准', fg=T.TEXT_FAINT, wrap=520)
        self.calib_lbl.pack(fill='x', pady=(6, 0))
        self._calib_results = {}

    def _start_calib(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        try:
            nominal = {0: float(self.nominal_z_var.get()),
                       1: float(self.nominal_x_var.get())}
            speed = float(self.cal_speed_var.get())
        except Exception:
            self._say('行程/速度不是数字')
            return
        if any(v <= 0 for v in nominal.values()) or speed <= 0:
            self._say('行程/速度必须大于 0')
            return
        if not self._begin_busy('calib'):
            return
        self._calib_results = {}
        self.cal_apply_btn.configure(state='disabled')
        self.calib_lbl.configure(text='校准中…（Z 然后 X）', fg=T.ACCENT)
        threading.Thread(target=self._calib_worker, args=(nominal, speed),
                         daemon=True, name='arm-calib').start()

    def _calib_worker(self, nominal, speed):
        try:
            lines = []
            for axis, name, _addr in AXES:
                if self._abort.is_set():
                    lines.append('%s：校准被中止' % name)
                    break
                want = nominal[axis]
                self._append_log('---- %s 校准开始（名义 %.1fmm）----' % (name, want))
                # 若已回零且停在原点附近，直接以当前位置为零点，避免反复回零
                st0 = self._get_state(axis)
                if st0 and (st0['flags'] & 0x01) and abs(st0['pos_cmm']) < 200:
                    self._append_log('%s 已在原点附近（%.2fmm），跳过回零'
                                     % (name, st0['pos_cmm'] / 100.0))
                    st = st0
                else:
                    # 先解除驱动器保护/故障，避免停在限位时回零推不动
                    self._send(OP_CLEAR_PROTECT, 0, 0, 0, axis=axis)
                    self._send(OP_CLEAR, 0, 0, 0, axis=axis)
                    self._wait_clear_ack(axis, self._get_state(axis).get('clear_seq', 0), 2.0)
                    self._send(OP_HOME, 0, 0, 0, axis=axis)
                    self._wait_state(axis, lambda s: s['state'] == 1, 25)
                    st = self._wait_state(
                        axis, lambda s: s['state'] == 2 and (s['flags'] & 0x01), 120)
                if st is None:
                    lines.append('%s：回零失败' % name)
                    self._append_log('%s 回零失败，跳过' % name)
                    continue
                raw0 = st.get('raw_tenths', 0)
                mpr0 = st.get('mm_per_rev_cmm', 4000) / 100.0
                self._send(OP_TRAVEL_TEST, 0, int(round(speed * 10)), 0, axis=axis)
                self._wait_state(axis, lambda s: s['state'] == 7, 10)
                st = self._wait_state(axis, lambda s: s['state'] != 7, 120)
                if st is None or st.get('state') == 4:
                    lines.append('%s：行程测试失败' % name)
                    self._append_log('%s 行程测试失败' % name)
                    continue
                raw1 = st.get('raw_tenths', 0)
                delta = abs(raw1 - raw0)
                if delta < 100:
                    lines.append('%s：行程增量过小(%d)，上端限位可能未触发' % (name, delta))
                    continue
                revs = delta / 3600.0
                mpr = want * 3600.0 / delta
                stroke_cur = revs * mpr0
                self._calib_results[axis] = (mpr, want)
                lines.append('%s：编码器 %.1f°（%.3f圈）→ 当前%.2fmm ｜ 名义%.1f → mm/rev=%.3f'
                             % (name, delta / 10.0, revs, stroke_cur, want, mpr))
                self._append_log(lines[-1])
                # 校准后该轴停在上端原点处，回到下原点以便后续使用
                stx = self._get_state(axis)
                if stx and abs(stx.get('pos_cmm', 0)) > 200:
                    self._send(OP_HOME, 0, 0, 0, axis=axis)
                self._wait_state(axis, lambda s: s['state'] == 2 and (s['flags'] & 0x01), 120)
            text = '\n'.join(lines) if lines else '校准失败'
            self._ui(self._calib_done, text)
        except Exception as exc:
            self._ui(self._calib_failed, exc)
        finally:
            self._ui(self._end_busy)

    def _calib_done(self, text):
        """校准收尾（主线程）：更新标签 + 写日志。"""
        if getattr(self, 'calib_lbl', None) is not None:
            self.calib_lbl.configure(
                text=text, fg=T.SUCCESS if self._calib_results else T.DANGER)
        self._append_log(text)

    def _calib_failed(self, exc):
        if getattr(self, 'calib_lbl', None) is not None:
            self.calib_lbl.configure(text='校准异常：%s' % exc, fg=T.DANGER)
        self._append_log('校准异常：%s' % exc)

    def _apply_calib(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        if not self._calib_results:
            self._say('还没有校准结果')
            return
        if not self._begin_busy('move'):
            return
        threading.Thread(target=self._apply_calib_worker,
                         args=(dict(self._calib_results),), daemon=True,
                         name='arm-apply-calib').start()

    def _apply_calib_worker(self, results):
        try:
            # 固件每轴有独立命令队列，可以连续下发；这里按回读确认逐条生效
            for axis, (mpr, nominal) in sorted(results.items()):
                if self._abort.is_set():
                    break
                tgt_mpr = int(round(mpr * 100))
                tgt_max = int(round(nominal * 100))
                self._send(OP_SET_MPR, tgt_mpr, 0, 0, axis=axis)
                ok1 = self._wait_field(axis, 'mm_per_rev_cmm', tgt_mpr, 2, 2.0) is not None
                self._send(OP_SET_MAX, tgt_max, 0, 0, axis=axis)
                # 回读单位是 0.1mm，下发单位是 0.01mm
                ok2 = self._wait_field(axis, 'max_mm_cmm', tgt_max // 10, 2, 2.0) is not None
                self._append_log('应用校准：axis%d mm/rev=%.3f 软上限=%.1fmm %s' % (
                    axis, mpr, nominal, 'OK' if (ok1 and ok2) else '回读超时'))
        finally:
            self._ui(self._end_busy)
    # ── 轴状态读取辅助 ─────────────────────────────────────────────────────
    def _get_state(self, axis):
        with self._lock:
            return dict(self._axis_state.get(axis) or {})

    def _wait_state(self, axis, pred, timeout_s):
        """等状态满足条件：串口线程置位 _rx_event 唤醒 + monotonic 超时，不轮询。

        停止/急停置位 self._abort 后，所有等待立即返回 None（P0-5/P1-7）。
        """
        deadline = time.monotonic() + timeout_s
        while not self._abort.is_set():
            st = self._get_state(axis)
            if st and pred(st):
                return st
            remain = deadline - time.monotonic()
            if remain <= 0:
                return None
            self._rx_event.wait(min(0.2, max(0.005, remain)))
            self._rx_event.clear()
        return None

    def _wait_field(self, axis, key, expected, tol, timeout_s):
        """等某个状态字段回读到目标值（事件驱动，不 sleep）。"""
        return self._wait_state(
            axis, lambda s: abs(s.get(key, 0) - expected) <= tol, timeout_s)

    def _wait_clear_ack(self, axis, prev_seq, timeout_s):
        """等清零应答计数变化：说明 CLEAR/PROTECT 帧已被驱动器应答。"""
        return self._wait_state(
            axis, lambda s: s.get('clear_seq', prev_seq) != prev_seq, timeout_s)

    def _wait_gripper(self, pred, timeout_s):
        """等夹爪状态满足条件（事件驱动 + monotonic 超时）。"""
        deadline = time.monotonic() + timeout_s
        while not self._abort.is_set():
            with self._lock:
                g = dict(self._gripper or {})
            if g and pred(g):
                return g
            remain = deadline - time.monotonic()
            if remain <= 0:
                return None
            self._rx_event.wait(min(0.2, max(0.005, remain)))
            self._rx_event.clear()
        return None

    def _calib_log(self, text):
        """后台线程写日志：_append_log 内部会投递回主线程（P0-1）。"""
        self._append_log(text)

    def _calib_fail(self, text):
        self._calib_log('[校准失败] ' + text)
        self._ui(self._calib_failed, text)

    def _build_axes(self, parent):
        self._axis_ui = {}
        for idx, name, addr in AXES:
            outer, box = ui.card(parent, '%s（电机 %d）' % (name, addr))
            outer.pack(fill='x', pady=(0, 10))
            grid = tk.Frame(box, bg=T.SURFACE)
            grid.pack(fill='x')

            def mk(col, row, text, fg=None, mono=False):
                ui.label(grid, text, fg=fg or T.TEXT_DIM).grid(
                    row=row, column=col * 2, sticky='w', padx=(0, 4), pady=2)
                lbl = tk.Label(grid, text='-', bg=T.SURFACE, fg=T.TEXT_STRONG,
                               font=T.FONT_MONO if mono else T.FONT_BODY, anchor='w')
                lbl.grid(row=row, column=col * 2 + 1, sticky='w', padx=(0, 18), pady=2)
                return lbl

            refs = {
                'state': mk(0, 0, '状态'),
                'flags': mk(1, 0, '标志'),
                'pos': mk(0, 1, '位置', mono=True),
                'target': mk(1, 1, '目标', mono=True),
                'raw': mk(0, 2, '原始角', mono=True),
                'switch': mk(1, 2, '原点开关'),
                'diag': mk(0, 3, '诊断'),
                'limit': mk(1, 3, '反向限位'),
            }
            self._axis_ui[idx] = refs
        self._refresh_axis_choice()

    def _build_log(self, parent):
        frame = tk.Frame(parent, bg=T.BG)
        frame.pack(side='left', fill='both', expand=True)
        ui.label(frame, '日志', fg=T.TEXT_DIM, bg=T.BG).pack(anchor='w')
        box, self.log_txt = ui.log_text(frame, height=7)
        box.pack(fill='both', expand=True)

    # ── 串口连接 / 断线重连（P0-4）─────────────────────────────────────────
    def _list_ports(self):
        if serial is None:
            return []
        try:
            return [p.device for p in serial.tools.list_ports.comports()]
        except Exception:
            return []

    def _refresh_ports(self):
        vals = self._list_ports()
        self.port_box.configure(values=vals)
        if vals and not self.port_var.get():
            # 优先选名字里带 COM 的第一个
            self.port_var.set(vals[0])
        self._append_log('刷新端口：%s' % (', '.join(vals) if vals else '无'))

    def _open_worker(self, port, baud=None):
        """打开串口并启动读线程（主线程调用）。失败返回 (None, 中文原因)。"""
        if serial is None:
            return None, '缺少 pyserial（检查 src/vendor 是否在 sys.path）'
        baud = int(baud or self._baud or BAUD_DEFAULT)
        worker = SerialWorker(port, baud, self._on_arm, self._on_chassis,
                              self._on_serial_error, self._on_gripper,
                              on_closed=self._on_worker_closed,
                              on_diag=self._on_diag)
        try:
            worker.start()
        except Exception as exc:
            return None, '打开串口失败：%s' % exc
        return worker, ''

    def _toggle_conn(self):
        if self._worker is not None:
            self._disconnect(user=True)
            return
        port = (self.port_var.get() or '').strip()
        if not port:
            self.ctx.warn('机械臂', '请先选择串口')
            return
        # P1-2：串口租约（与 legacy 底盘/OPS9 页共用一张表）
        ok, occupant = serial_lease.acquire(port, self, '机械臂')
        if not ok:
            self.ctx.warn('串口被占用', '串口 %s 正被「%s」占用：先到那一页断开连接。'
                          % (port, occupant or '其它页面'))
            return
        self._cancel_reconnect()
        self._reconnect_tries = 0
        worker, err = self._open_worker(port)
        if worker is None:
            serial_lease.release(port, self)
            self._append_log('连接失败：%s（是否被「底盘电机」页占用？）' % err)
            self.ctx.warn('机械臂', '连接串口失败：%s\n（是否被「底盘电机」页占用？）'
                          % err)
            return
        self._worker = worker
        self._port = port
        self._want_conn = True
        self.btn_conn.configure(text='断开')
        self.lbl_link.configure(text='已连接 %s ｜ 上行帧 %d ｜ CRC错 %d'
                                % (port, worker.frames, worker.bad), fg=T.SUCCESS)
        self._append_log('已连接 %s %d 8N1' % (port, self._baud))

    def _disconnect(self, user=True):
        """主动断开：取消重连、停线程、释放串口租约（幂等）。"""
        if user:
            self._want_conn = False
        self._cancel_reconnect()
        self._abort.set()
        self._seq_stop.set()
        worker, self._worker = self._worker, None
        if worker is not None:
            worker.stop()
        if self._port:
            serial_lease.release(self._port, self)
        self._end_busy()
        self.btn_conn.configure(text='连接')
        self.lbl_link.configure(text='未连接', fg=T.TEXT_DIM)
        self._append_log('已断开')

    def _on_worker_closed(self, reason):
        """串口线程异常退出（后台线程）→ 投递回主线程处理，绝不在这里碰 Tk。"""
        self.ctx.call_soon(self._handle_worker_closed, reason)

    def _handle_worker_closed(self, reason):
        """断线处理（主线程）：置状态 → 释放句柄/租约 → 事件驱动退避重连。"""
        worker, self._worker = self._worker, None
        if worker is not None:
            worker.stop()
        if self._port:
            serial_lease.release(self._port, self)
        self._abort.set()
        self._seq_stop.set()
        self._end_busy()
        self._append_log('串口断线：%s' % reason)
        self.ctx.log('warn', '机械臂串口断线：%s（自动重连中）' % reason, self.key)
        if not self._want_conn:
            return
        self._schedule_reconnect()

    def _cancel_reconnect(self):
        """取消在排队的重连定时器（不断言用户意图）。"""
        tid, self._reconnect_after = self._reconnect_after, None
        if tid is not None:
            self.after_cancel(tid)
        self._reconnecting = False

    def _backoff_ms(self):
        """1s→2s→4s→8s（上限 8s）。"""
        n = max(0, self._reconnect_tries - 1)
        return int(min(RECONNECT_CAP_MS, 1000 * (2 ** n)))

    def _schedule_reconnect(self, delay_ms=None):
        """事件驱动退避重连：用 Page.after 定时，不 sleep 轮询。"""
        if not self._want_conn or self._worker is not None or not self._port:
            return
        if self._reconnect_after is not None:
            self.after_cancel(self._reconnect_after)
            self._reconnect_after = None
        delay = int(delay_ms if delay_ms is not None else self._backoff_ms())
        self._reconnecting = True
        try:
            self.lbl_link.configure(
                text='已断线：%.0fs 后第 %d/%d 次重连 %s'
                     % (delay / 1000.0, self._reconnect_tries + 1,
                        RECONNECT_MAX, self._port),
                fg=T.WARNING)
            self.btn_conn.configure(text='连接')
        except Exception:
            pass
        self._append_log('断线重连：%.0fs 后第 %d/%d 次尝试'
                         % (delay / 1000.0, self._reconnect_tries + 1, RECONNECT_MAX))
        self._reconnect_after = self.after(delay, self._try_reconnect)

    def _try_reconnect(self):
        """重连一次（主线程，由 Page.after 触发）。"""
        self._reconnect_after = None
        self._reconnecting = False
        if not self._want_conn or self._worker is not None or not self._port:
            return
        self._reconnect_tries += 1
        ok, occupant = serial_lease.acquire(self._port, self, '机械臂')
        if not ok:
            self._append_log('重连等待：%s 被「%s」占用'
                             % (self._port, occupant or '其它页面'))
            if self._reconnect_tries >= RECONNECT_MAX:
                self._give_up_reconnect('串口被「%s」占用' % (occupant or '其它页面'))
            else:
                self._schedule_reconnect()
            return
        worker, err = self._open_worker(self._port)
        if worker is None:
            serial_lease.release(self._port, self)
            self._append_log('重连失败（第 %d/%d 次）：%s'
                             % (self._reconnect_tries, RECONNECT_MAX, err))
            if self._reconnect_tries >= RECONNECT_MAX:
                self._give_up_reconnect(err)
            else:
                self._schedule_reconnect()
            return
        self._worker = worker
        self._reconnect_tries = 0
        try:
            self.btn_conn.configure(text='断开')
            self.lbl_link.configure(text='已重连 %s' % self._port, fg=T.SUCCESS)
        except Exception:
            pass
        self._append_log('重连成功：%s' % self._port)
        self.ctx.log('info', '机械臂串口已重连：%s' % self._port, self.key)

    def _give_up_reconnect(self, reason):
        """连续失败 RECONNECT_MAX 次：停止自动重连并提示手动处理。"""
        self._want_conn = False
        self._reconnecting = False
        try:
            self.lbl_link.configure(
                text='已断线：自动重连失败（%d 次），请手动点「连接」' % RECONNECT_MAX,
                fg=T.DANGER)
            self.btn_conn.configure(text='连接')
        except Exception:
            pass
        self._append_log('自动重连已停止：%s' % reason)
        self.ctx.warn('机械臂断线',
                      '串口 %s 自动重连失败（%d 次）：%s\n请检查线缆后手动点「连接」。'
                      % (self._port, RECONNECT_MAX, reason))

    def _on_serial_error(self, text):
        """串口线程错误（后台）→ 交给 _tick 统一写日志，不弹窗（P0-4）。"""
        with self._lock:
            self._pending_error = text

    # ── 收帧回调（后台线程；只碰内存，不碰 Tk）─────────────────────────────
    def _on_arm(self, st):
        with self._lock:
            self._axis_state[st['axis']] = st
        self._rx_event.set()

    def _on_gripper(self, st):
        with self._lock:
            self._gripper = st
        self._rx_event.set()

    def _on_chassis(self, st):
        with self._lock:
            self._link_frames += 1
        self._rx_event.set()

    def _on_diag(self, st):
        """0x88 固件诊断帧（后台线程）：只存内存，由 _tick 在主线程渲染。"""
        with self._lock:
            self._diag_status = st
        self._rx_event.set()

    # ── 命令发送 ────────────────────────────────────────────────────────────
    def _send(self, op, target_cmm=0, speed=0, accel=0, axis=None):
        """发一帧命令；主线程/后台线程都能调（日志由 _append_log 安全投递）。

        未连接时只写日志、不弹窗（P0-4）；运动命令的忙态拦截在 UI 入口做，
        内部流程（已持有 busy）不受影响。
        """
        worker = self._worker
        if worker is None:
            self._append_log('发送失败：串口未连接（%s）' % OP_NAMES.get(op, op))
            return False
        if axis is None:
            axis = int(self.axis_var.get())
        frame = arm_cmd_frame(worker.next_seq(), op, axis, target_cmm, speed, accel)
        ok = worker.send(frame)
        # P0-1.5：发送日志走 _append_log（内部即 ctx.call_soon），后台线程安全
        self._append_log('%s %s → axis%d target=%.2fmm' % (
            '发送' if ok else '发送失败', OP_NAMES.get(op, str(op)), axis,
            target_cmm / 100.0))
        return ok

    def _jog(self, mm):
        if self._guard_busy('点动'):
            return
        self._send(OP_JOG, int(round(mm * 100)))

    def _jog_axis(self, axis, mm):
        if self._guard_busy('点动'):
            return
        self._send(OP_JOG, int(round(mm * 100)), 0, 0, axis=axis)

    def _move(self):
        if self._guard_busy('绝对定位'):
            return
        try:
            mm = float(self.target_var.get())
        except Exception:
            self._say('目标值不是数字')
            return
        self._send(OP_MOVE, int(round(mm * 100)))

    # ── 周期刷新 ────────────────────────────────────────────────────────────
    def _tick(self):
        try:
            with self._lock:
                states = dict(self._axis_state)
                err = self._pending_error
                self._pending_error = None
            if self._worker is not None:
                self.lbl_link.configure(
                    text='已连接 %s ｜ 上行帧 %d ｜ CRC错 %d' % (
                        self._worker.port, self._worker.frames, self._worker.bad))
            if err:
                # 串口错误只记日志（P0-4：未连接/断线不弹窗）
                self._append_log(err)
            self._paint_led()
            for axis, refs in self._axis_ui.items():
                try:
                    self._paint_axis(refs, states.get(axis))
                except Exception:
                    pass
            self._paint_gripper()
            self._paint_chart()
            self._paint_diag()
        except Exception:
            traceback.print_exc()
        self._tick_id = self.after(100, self._tick)

    def _set_tool_label(self, text, color=T.TEXT_FAINT):
        """顶部状态标签：忙态时统一加“运行中”后缀，避免被 100ms 刷新覆盖。"""
        busy = BUSY_LABEL.get(self._busy_kind)
        if busy:
            try:
                self.tool_lbl.configure(text='%s中… ｜ %s' % (busy, text),
                                        fg=T.ACCENT)
                return
            except Exception:
                return
        try:
            self.tool_lbl.configure(text=text, fg=color)
        except Exception:
            pass

    def _paint_led(self):
        led = getattr(self, 'led_canvas', None)
        if led is None:
            return
        worker = self._worker
        if worker is None:
            if self._reconnecting:
                led.itemconfigure(self.led_item, fill=T.WARNING)
                self._set_tool_label('已断线：自动重连中…', T.WARNING)
            else:
                led.itemconfigure(self.led_item, fill=T.TEXT_FAINT)
                self._set_tool_label('未连接', T.TEXT_FAINT)
            return
        last = getattr(worker, 'last_rx', 0.0)
        if not worker.alive():
            led.itemconfigure(self.led_item, fill=T.DANGER)
            self._set_tool_label('读线程已退出（等待重连）', T.DANGER)
            return
        if not last:
            led.itemconfigure(self.led_item, fill=T.WARNING)
            self._set_tool_label('等待数据…（已连接 %s）' % worker.port,
                                 T.TEXT_DIM)
            return
        age = time.monotonic() - last          # P1-7：monotonic
        if age < 1.0:
            led.itemconfigure(self.led_item, fill=T.SUCCESS)
            self._set_tool_label(
                '在线 %s ｜ %.0f Hz ｜ %d ms 前收到帧' % (
                    worker.port, worker.rate_hz, int(age * 1000)), T.SUCCESS)
        elif age < 3.0:
            led.itemconfigure(self.led_item, fill=T.WARNING)
            self._set_tool_label('数据超时 %.1fs' % age, T.WARNING)
        else:
            led.itemconfigure(self.led_item, fill=T.DANGER)
            self._set_tool_label('无数据 %.1fs' % age, T.DANGER)
    def _paint_axis(self, refs, st):
        if not st:
            refs['state'].configure(text='无数据', fg=T.TEXT_FAINT)
            return
        state = st['state']
        flags = st['flags']
        refs['state'].configure(
            text='%s%s' % (STATE_NAMES[state] if state < len(STATE_NAMES) else '?',
                           '' if state != 4 else '（%s）' % FAULT_NAMES.get(st['fault'], '?')),
            fg=T.DANGER if state in (4, 5) else (
                T.SUCCESS if state == 2 else T.ACCENT))
        f = []
        if flags & 0x01:
            f.append('已回零')
        if flags & 0x02:
            f.append('运动中')
        if flags & 0x04:
            f.append('到位')
        if flags & 0x08:
            f.append('开关高')
        if flags & 0x10:
            f.append('电机就绪')
        if flags & 0x40:
            f.append('中断边沿')
        if flags & 0x80:
            f.append('反向限位')
        refs['flags'].configure(text=' '.join(f) or '-')
        refs['pos'].configure(text='%+.2f mm' % (st['pos_cmm'] / 100.0))
        refs['target'].configure(text='%+.2f mm' % (st['tgt_cmm'] / 100.0))
        refs['raw'].configure(text='%d (0.1°)' % st['raw_tenths'])
        bus = st.get('bus_flags', 0)    # bit2=回零开关已配置 bit3=反向限位已配置
        home_en = bool(bus & 0x04)
        lim_en = bool(bus & 0x08)
        raw_high = bool(flags & 0x20)   # bit5：引脚原始电平
        active = bool(flags & 0x08)     # bit3：按配置极性判定后的“触发”
        if home_en:
            refs['switch'].configure(
                text='引脚=%s ｜ %s' % ('高' if raw_high else '低',
                                       '触发' if active else '未触发'),
                fg=T.WARNING if active else T.TEXT_DIM)
        else:
            refs['switch'].configure(text='未接', fg=T.TEXT_FAINT)
        if lim_en:
            lim_active = bool(flags & 0x80)
            lim_raw = bool(bus & 0x10)   # bit4：限位引脚原始电平
            refs['limit'].configure(
                text='引脚=%s ｜ %s' % ('高' if lim_raw else '低',
                                        '触发（保护中）' if lim_active else '未触发'),
                fg=T.DANGER if lim_active else T.TEXT_DIM)
        else:
            refs['limit'].configure(text='未接（待接线）', fg=T.TEXT_FAINT)
        fd = st.get('fd_status', 0)
        diag_text = '总线=0x%02X 位置帧=%s 速度=%.1f 加速度=%d' % (
            st.get('bus_flags', 0),
            'OK' if fd == 2 else ('0x%02X' % fd),
            st.get('spd_cmm_s', 0) / 10.0, st.get('accel_mm_s2', 0))
        reject = st.get('reject', 0)      # 0x86[32]：Phase2 新增拒绝原因码
        if reject:
            diag_text += ' ｜ 最近拒绝=%s' % proto.ARM_REJECT_NAMES.get(
                reject, '0x%02X' % reject)
        refs['diag'].configure(text=diag_text,
                               fg=T.WARNING if reject else T.TEXT_FAINT)

    # ── 多轴联动 / 序列执行 ───────────────────────────────────────────────
    def _parse_common_motion(self):
        try:
            s = (self.ms_var.get() or '').strip()
            a = (self.ma_var.get() or '').strip()
            speed = int(round(float(s) * 10)) if s else 0
            accel = int(round(float(a))) if a else 0
        except Exception:
            self._say('速度/加速度不是数字')
            return None
        return speed, accel

    def _send_pair(self, z_mm, x_mm, speed, accel):
        # 固件每轴独立命令队列，两轴可连续下发，无需人为间隔
        self._send(OP_MOVE, int(round(z_mm * 100)), speed, accel, axis=0)
        self._send(OP_MOVE, int(round(x_mm * 100)), speed, accel, axis=1)

    def _wait_axis_arrive(self, axis, target_cmm, timeout_s):
        def pred(s):
            return (s.get('state') == 2 and
                    abs(s.get('pos_cmm', 0) - target_cmm) <= 15)
        return self._wait_state(axis, pred, timeout_s)

    def _multi_move(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        if self._guard_busy('多轴联动'):
            return
        try:
            z = float(self.mz_var.get())
            x = float(self.mx_var.get())
        except Exception:
            self._say('Z/X 目标不是数字')
            return
        ca = self._parse_common_motion()
        if ca is None:
            return
        if not self._begin_busy('move'):
            return
        threading.Thread(target=self._multi_worker,
                         args=(z, x, ca[0], ca[1]), daemon=True,
                         name='arm-multi').start()

    def _multi_worker(self, z, x, speed, accel):
        try:
            self._send_pair(z, x, speed, accel)
            okz = self._wait_axis_arrive(0, int(round(z * 100)), 20)
            okx = self._wait_axis_arrive(1, int(round(x * 100)), 20)
            msg = '联动结果：Z %s ｜ X %s' % ('到位' if okz else '未到位',
                                              '到位' if okx else '未到位')
            self._calib_log(msg)
            self._ui(self._multi_done, msg, bool(okz and okx))
        except Exception as exc:
            self._calib_log('联动异常：%s' % exc)
        finally:
            self._ui(self._end_busy)

    def _multi_done(self, msg, ok):
        if getattr(self, 'multi_lbl', None) is not None:
            self.multi_lbl.configure(text=msg,
                                     fg=T.SUCCESS if ok else T.WARNING)

    def _run_sequence(self):
        if self._worker is None:
            self._say('请先连接串口')
            return
        if self._guard_busy('序列'):
            return
        steps = []
        for line in self.seq_text.get('1.0', 'end').splitlines():
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = [p.strip() for p in line.replace('，', ',').split(',')]
            if len(parts) < 2:
                continue
            try:
                z = float(parts[0])
                x = float(parts[1])
                dwell = int(float(parts[2])) if len(parts) > 2 and parts[2] else 0
            except Exception:
                continue
            steps.append((z, x, dwell))
        if not steps:
            self._say('序列为空')
            return
        ca = self._parse_common_motion()
        if ca is None:
            return
        if not self._begin_busy('seq'):
            return
        # P1-6：序列停止用专用 Event，dwell 直接 wait(dwell)，不做 50ms 轮询
        self._seq_stop = threading.Event()
        threading.Thread(target=self._seq_worker,
                         args=(steps, ca[0], ca[1]), daemon=True,
                         name='arm-seq').start()

    def _stop_sequence(self):
        """停止序列：置停止事件（dwell 立即醒）+ 置中止信号（等待轴到位也立即退出）。"""
        self._seq_stop.set()
        self._abort.set()
        self._calib_log('序列停止请求')

    def _seq_worker(self, steps, speed, accel):
        total = len(steps)
        try:
            for idx, (z, x, dwell) in enumerate(steps):
                if self._seq_stop.is_set() or self._abort.is_set():
                    self._calib_log('序列已停止')
                    break
                msg = '步骤 %d/%d：Z=%.1f X=%.1f' % (idx + 1, total, z, x)
                self._calib_log(msg)
                self._ui(self._seq_note, msg, T.ACCENT)
                self._send_pair(z, x, speed, accel)
                okz = self._wait_axis_arrive(0, int(round(z * 100)), 20)
                okx = self._wait_axis_arrive(1, int(round(x * 100)), 20)
                if not (okz and okx):
                    self._calib_log('步骤 %d 未到位，序列停止' % (idx + 1))
                    break
                if dwell > 0 and self._seq_stop.wait(dwell / 1000.0):
                    self._calib_log('序列已停止（dwell 中被停止）')
                    break
            else:
                self._calib_log('序列完成')
        finally:
            self._ui(self._seq_note, '空闲', T.TEXT_DIM)
            self._ui(self._end_busy)

    def _seq_note(self, text, color):
        if getattr(self, 'seq_lbl', None) is not None:
            self.seq_lbl.configure(text=text, fg=color)

    def _refresh_axis_choice(self):
        try:
            self._append_log('当前轴：%s' % AXES[int(self.axis_var.get())][1])
        except Exception:
            pass

    # ── 日志（P0-1：后台线程只投递；写 Text 前断言主线程）─────────────────
    def _append_log(self, text):
        if not in_main_thread():
            # 后台线程：只投递回主线程，绝不碰 Tk（旧实现直接 insert 会崩）
            self.ctx.call_soon(self._append_log, text)
            return
        assert in_main_thread(), '页面日志只能在 Tk 主线程写'
        if not hasattr(self, 'log_txt') or self.log_txt is None:
            return
        try:
            stamp = time.strftime('%H:%M:%S')
            self.log_txt.configure(state='normal')
            self.log_txt.insert('end', '[%s] %s\n' % (stamp, text))
            self._log_lines += 1
            if self._log_lines > self.LOG_MAX_LINES:
                self.log_txt.delete('1.0', '200.0')
                self._log_lines -= 199
            self.log_txt.see('end')
            self.log_txt.configure(state='disabled')
        except Exception:
            # 控件已销毁（页面正在 teardown）时静默丢弃，不能拖垮主线程
            pass

    # ── 生命周期：主题重建保留串口会话 / 收帧数据 / 日志 / 用户输入 ──────
    _KEEP_VARS = ('axis_var', 'target_var', 'speed_var', 'accel_var',
                  'grip_deg_var', 'grip_speed_var', 'mz_var', 'mx_var',
                  'ms_var', 'ma_var', 'nominal_z_var', 'nominal_x_var',
                  'cal_speed_var', 'port_var')

    def snapshot(self):
        """主题重建前保存：串口会话、收帧数据、日志、用户输入、忙态。"""
        vars_ = {}
        for name in self._KEEP_VARS:
            var = getattr(self, name, None)
            if var is not None:
                try:
                    vars_[name] = var.get()
                except Exception:
                    pass
        log_text = ''
        try:
            if getattr(self, 'log_txt', None) is not None:
                log_text = self.log_txt.get('1.0', 'end-1c')
        except Exception:
            pass
        with self._lock:
            axis_state = dict(self._axis_state)
            gripper = self._gripper
        return {
            'worker': self._worker,
            'port': self._port,
            'baud': self._baud,
            'want_conn': self._want_conn,
            'reconnect_tries': self._reconnect_tries,
            'busy_kind': self._busy_kind,
            'abort': self._abort,
            'seq_stop': self._seq_stop,
            'axis_state': axis_state,
            'gripper': gripper,
            'link_frames': self._link_frames,
            'link_bad': self._link_bad,
            'calib_results': dict(self._calib_results),
            'log_text': log_text,
            'log_lines': self._log_lines,
            'vars': vars_,
        }

    def state_keep(self, snap):
        """build() 之后恢复 snapshot()：控件/变量/数据/串口会话。"""
        if not snap:
            return
        self._worker = snap.get('worker')
        self._port = snap.get('port') or ''
        self._baud = snap.get('baud') or BAUD_DEFAULT
        self._want_conn = bool(snap.get('want_conn'))
        self._reconnect_tries = int(snap.get('reconnect_tries') or 0)
        self._busy_kind = snap.get('busy_kind')
        self._abort = snap.get('abort') or threading.Event()
        self._seq_stop = snap.get('seq_stop') or threading.Event()
        with self._lock:
            self._axis_state = dict(snap.get('axis_state') or {})
            self._gripper = snap.get('gripper')
        self._link_frames = snap.get('link_frames', 0)
        self._link_bad = snap.get('link_bad', 0)
        self._calib_results = dict(snap.get('calib_results') or {})
        for name, value in (snap.get('vars') or {}).items():
            var = getattr(self, name, None)
            if var is not None:
                try:
                    var.set(value)
                except Exception:
                    pass
        log_text = snap.get('log_text') or ''
        if log_text and getattr(self, 'log_txt', None) is not None:
            try:
                self.log_txt.configure(state='normal')
                tail = '' if log_text.endswith('\n') else '\n'
                self.log_txt.insert('end', log_text + tail)
                self.log_txt.see('end')
                self.log_txt.configure(state='disabled')
                self._log_lines = int(snap.get('log_lines') or 0)
            except Exception:
                self._log_lines = 0
        worker = self._worker
        if worker is not None:
            try:
                self.btn_conn.configure(text='断开')
                self.lbl_link.configure(
                    text='已连接 %s ｜ 上行帧 %d ｜ CRC错 %d' % (
                        worker.port, worker.frames, worker.bad), fg=T.SUCCESS)
            except Exception:
                pass
        self._apply_busy_state()
        if self._busy_kind is not None:
            self._set_busy_text(BUSY_TEXT.get(self._busy_kind, '运行中…'), T.ACCENT)
        # 主题重建时基类取消了定时器：正在退避重连的话重新挂上（不 sleep 轮询）
        if self._want_conn and self._worker is None and self._port:
            self._schedule_reconnect()

    # ── 生命周期（基类 teardown 负责取消定时器/退订；这里只清本页资源）────
    def on_teardown(self):
        try:
            self._scroll_canvas.unbind_all('<MouseWheel>')
        except Exception:
            pass
        self._cancel_reconnect()
        if self._teardown_reason == 'theme':
            # 主题热切换：只重建 UI，串口会话/收帧数据保留（定时器已由基类停掉）
            return
        self._abort.set()
        self._seq_stop.set()
        self._disconnect(user=True)
        self._worker = None

    def on_show(self):
        self._refresh_ports()
