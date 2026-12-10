# -*- coding: utf-8 -*-
"""导航调试页：路线常驻下位机的跑点调试窗口。

按参考工程（logistics-car）的思路实现：
  上位机只负责「编辑/上传路线 + 启动/取消 + 看状态」，
  路线在下位机常驻并自主逐点执行，串口断开也不中断。

协议（A5 5A 帧）：
  0x10 ROUTE_BEGIN  [0]ver [1..2]route_id [3]count
  0x11 ROUTE_POINT  20B: x i32 | y i32 | yaw i32(mdeg) | timeout u16(0.1s)
                        | acceptance u16 | flags u8 | action u8 | index u8 | 保留 u8
  0x12 ROUTE_COMMIT [0..1]checksum u16（航点及局部轨迹原始字节累加）
  0x18 LOCAL_CHUNK index/offset/count + 1..3个28B轨迹节点
  0x13 ROUTE_START  [0]start_index
  0x14 ROUTE_CANCEL
  0x15 ROUTE_STATUS_REQ
  0x16/0x17 ACK/NACK [0]操作类型 [1]错误码
状态经 0x81 扩展字段回报：[87]state [88]index [89]count [90]error [91..92]route_id
"""
import json
import math
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import ui_theme as T
import navigation.navigation_map as nav_map
from navigation.navigation_service import local_wire, MAP_FRAME
from navigation.navigation_transfer import RouteUploader

SOF0, SOF1, VERSION = 0xA5, 0x5A, 1
MSG_BEGIN, MSG_POINT, MSG_COMMIT = 0x10, 0x11, 0x12
MSG_START, MSG_CANCEL, MSG_STATUS_REQ = 0x13, 0x14, 0x15
MSG_ACK, MSG_NACK = 0x16, 0x17

def wrap_angle(a):
    a = (float(a) + 180.0) % 360.0 - 180.0
    return a


ROUTE_STATE_NAMES = {0: "空闲", 1: "已装载", 2: "运行中", 3: "完成", 4: "错误"}
ROUTE_ERROR_NAMES = {
    0: "无", 1: "点序号非法", 2: "点数非法", 3: "校验和不匹配",
    4: "导航超时", 5: "定位丢失", 6: "导航非法", 7: "上位机取消",
    8: "单点超时",
}
NAV_STATE_NAMES = {
    0: "空闲", 1: "导航中", 2: "到位", 3: "已取消",
    4: "定位丢失", 5: "超时", 6: "非法",
}
FLAG_TURN_FIRST = 0x01
FLAG_TIGHT = 0x02

# 场地（U 系：原点左下、X 右、Y 上，与现场摆放一致）
FIELD_W, FIELD_H = 2400.0, 2400.0

DEFAULT_POINTS = [
    (600.0, 300.0, 0.0),
    (1000.0, 300.0, 0.0),
    (150.0, 150.0, 0.0),
]


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def pack_point(index, x_mm, y_mm, yaw_deg, flags, timeout_ds, acceptance_mm):
    return (
        int(round(x_mm)).to_bytes(4, "little", signed=True)
        + int(round(y_mm)).to_bytes(4, "little", signed=True)
        + int(round(yaw_deg * 1000.0)).to_bytes(4, "little", signed=True)
        + int(timeout_ds).to_bytes(2, "little")
        + int(acceptance_mm).to_bytes(2, "little")
        + bytes([flags & 0xFF, 0, index & 0xFF, 0])
    )


def route_checksum(points_bytes):
    total = 0
    for payload in points_bytes:
        for byte in payload:
            total = (total + byte) & 0xFFFF
    return total


class NavDebugWindow(tk.Toplevel):
    """路线跑点调试窗口。"""

    def __init__(self, app):
        super().__init__(app.window)
        self.app = app
        self.title("导航调试 · 参考地图 · A* + TEB-lite 2026-11-17")
        self.geometry("1180x720")
        self.minsize(1020, 640)
        self.configure(bg=T.BG)
        self._after_id = None
        self._points = []          # 目标点表
        self._planned = []         # A* 规划出的完整航点
        self._points_ops = False   # True: 点表是 OPS 示教坐标（上传不换算）
        self._start_zone = 2       # 比赛起点启停区编号
        self._calib = None         # (ox,oy,oyaw, fx,fy,fyaw)：场地↔OPS 标定
        self._mirror = False       # 兼容旧镜像开关
        self._sx = 1.0             # 场地 X 轴符号
        self._sy = 1.0             # 场地 Y 轴符号
        self._points_bytes = []
        self._route_active = False
        self._last_ack = ""
        self._last_tx_log = 0.0
        self._uploader = RouteUploader(self._send)
        self._upload_payloads = []
        self._uploaded_points = []
        self._upload_state = "idle"
        self._pending_start = False
        self._start_deadline = 0.0
        self._next_route_id = int(time.monotonic() * 1000) & 0xFFFF
        self._plan_start = None
        self._calib_last_uptime = None

        app.nav_debug_ack_cb = self._on_ack
        self._build()
        self.canvas.bind("<Button-3>",self._toggle_blockage)
        self.log("参考地图：启停2在左下、启停1在右下；地图右键标记/移除封路，修改后须重新规划。")
        self._load_defaults()
        self._poll()
        self.protocol("WM_DELETE_WINDOW", self._on_close)


    def _editing_allowed(self):
        busy = (getattr(self,"_route_active",False) or getattr(self,"_pending_start",False)
                or (getattr(self,"_uploader",None) is not None and self._uploader.state=="uploading"))
        if busy:
            self.log("请先取消当前上传或路线，再编辑")
        return not busy

    def _invalidate_upload(self):
        if getattr(self,"_uploader",None) is not None:
            self._uploader.cancel()
        self._points_bytes=[]
        self._uploaded_points=[]
        self._upload_payloads=[]
        self._planned=[]
        self._plan_start=None
        self._upload_state="idle"

    def _current_field_pose(self):
        st=self.app.last_status or {}
        last_rx = getattr(self.app,"last_rx_time",None)
        if last_rx is not None and (last_rx<=0 or time.monotonic()-last_rx>0.5):
            return None
        if self._calib is None or (st.get("ops_flags",0)&3)!=3 or st.get("yaw_mdeg") is None:
            return None
        if st.get("x_mm") is None or st.get("y_mm") is None:
            return None
        x,y=self._ops_to_field(st["x_mm"],st["y_mm"])
        a=math.radians(st["yaw_mdeg"]/1000.)
        nx,ny=self._ops_to_field(st["x_mm"]+math.sin(a),st["y_mm"]-math.cos(a))
        return x,y,wrap_angle(math.degrees(math.atan2(ny-y,nx-x)))

    def _sync_upload_state(self):
        state=self._uploader.state
        if state==self._upload_state:
            return
        self._upload_state=state
        if state=="ready":
            self._points_bytes=list(self._upload_payloads)
            self.log("下位机已确认提交：路线%d，共%d点，可以启动" % (self._uploader.route_id,len(self._points_bytes)))
        elif state=="error":
            self._points_bytes=[]
            self.log("上传失败："+self._uploader.error)

    def _check_reference_status(self, status):
        if self._calib is None or not status:
            return
        uptime=status.get("uptime_ms",status.get("uptime"))
        previous=getattr(self,"_calib_last_uptime",None)
        restarted=uptime is not None and previous is not None and uptime<previous
        if (status.get("ops_flags",0)&3)!=3 or restarted:
            self._calib=None
            self._calib_last_uptime=None
            self._invalidate_upload()
            self.log("定位会话已变化，请回启停区中心重新标定、规划和上传")
        else:
            self._calib_last_uptime=uptime

    # ── 布局 ────────────────────────────────────────────────────────────────
    def _build(self):
        bar = tk.Frame(self, bg=T.SURFACE_ALT)
        bar.pack(fill="x", padx=10, pady=(10, 6))
        tk.Label(bar, text="导航调试（路线常驻下位机）", bg=T.SURFACE_ALT,
                 fg=T.TEXT_STRONG, font=T.FONT_TITLE_S if hasattr(T, "FONT_TITLE_S") else T.FONT_LBL).pack(side="left", padx=8)
        self.link_var = tk.StringVar(value="未连接")
        tk.Label(bar, textvariable=self.link_var, bg=T.SURFACE_ALT, fg=T.TEXT_DIM,
                 font=T.FONT_MONO_S).pack(side="right", padx=10)

        body = tk.Frame(self, bg=T.BG)
        body.pack(fill="both", expand=True, padx=10, pady=(0, 8))

        # 左：路线表 + 编辑
        left_shell = tk.Frame(body, bg=T.BORDER_SOFT)
        left_shell.pack(side="left", fill="both", expand=False)
        left = tk.Frame(left_shell, bg=T.SURFACE)
        left.pack(fill="both", expand=True, padx=1, pady=1)

        tk.Label(left, text="路线点位（x,y,朝向°）", bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).pack(anchor="w", padx=8, pady=(8, 2))

        cols = ("idx", "x", "y", "yaw", "turn", "tight", "timeout", "acc")
        self.tree = ttk.Treeview(left, columns=cols, show="headings", height=13)
        for key, text, width in (
                ("idx", "#", 38), ("x", "X", 62), ("y", "Y", 62), ("yaw", "朝向°", 58),
                ("turn", "先转", 44), ("tight", "严格", 44),
                ("timeout", "超时s", 52), ("acc", "容差mm", 58)):
            self.tree.heading(key, text=text)
            self.tree.column(key, width=width, anchor="center")
        self.tree.pack(fill="both", expand=True, padx=8, pady=(0, 4))
        self.tree.bind("<<TreeviewSelect>>", self._on_select)

        form = tk.Frame(left, bg=T.SURFACE)
        form.pack(fill="x", padx=8, pady=(0, 4))
        self.var_x = tk.StringVar()
        self.var_y = tk.StringVar()
        self.var_yaw = tk.StringVar(value="0")
        self.var_timeout = tk.StringVar(value="60")
        self.var_acc = tk.StringVar(value="4")
        self.var_turn = tk.IntVar(value=1)
        self.var_tight = tk.IntVar(value=0)
        for col, (label, var, width) in enumerate((
                ("X", self.var_x, 7), ("Y", self.var_y, 7), ("朝向°", self.var_yaw, 6))):
            tk.Label(form, text=label, bg=T.SURFACE, fg=T.TEXT_FAINT,
                     font=T.FONT_LBL).grid(row=0, column=col * 2, sticky="e", padx=(4, 2))
            tk.Entry(form, textvariable=var, width=width, bg=T.BG_DEEP, fg=T.TEXT,
                     relief="flat", font=T.FONT_MONO_S).grid(row=0, column=col * 2 + 1, padx=(0, 4))
        row2 = tk.Frame(left, bg=T.SURFACE)
        row2.pack(fill="x", padx=8, pady=(0, 6))
        tk.Checkbutton(row2, text="先转后走", variable=self.var_turn, bg=T.SURFACE,
                       fg=T.TEXT_DIM, selectcolor=T.SURFACE, activebackground=T.SURFACE,
                       font=T.FONT_LBL).pack(side="left", padx=(4, 8))
        tk.Checkbutton(row2, text="严格对接", variable=self.var_tight, bg=T.SURFACE,
                       fg=T.TEXT_DIM, selectcolor=T.SURFACE, activebackground=T.SURFACE,
                       font=T.FONT_LBL).pack(side="left", padx=(0, 8))
        tk.Label(row2, text="超时s", bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side="left")
        tk.Entry(row2, textvariable=self.var_timeout, width=4, bg=T.BG_DEEP, fg=T.TEXT,
                 relief="flat", font=T.FONT_MONO_S).pack(side="left", padx=(2, 8))
        tk.Label(row2, text="容差mm", bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side="left")
        tk.Entry(row2, textvariable=self.var_acc, width=4, bg=T.BG_DEEP, fg=T.TEXT,
                 relief="flat", font=T.FONT_MONO_S).pack(side="left", padx=(2, 0))

        btns = tk.Frame(left, bg=T.SURFACE)
        btns.pack(fill="x", padx=8, pady=(0, 8))
        for text, cmd in (("添加", self._add_point), ("更新选中", self._update_point),
                          ("删除", self._del_point), ("清空", self._clear_points),
                          ("示例3点", self._load_defaults)):
            ttk.Button(btns, text=text, style="Ghost.TButton", width=9,
                       command=cmd).pack(side="left", padx=2)
        io_btns = tk.Frame(left, bg=T.SURFACE)
        io_btns.pack(fill="x", padx=8, pady=(0, 8))
        ttk.Button(io_btns, text="导入JSON", style="Ghost.TButton",
                   command=self._import_json).pack(side="left", padx=2)
        ttk.Button(io_btns, text="导出JSON", style="Ghost.TButton",
                   command=self._export_json).pack(side="left", padx=2)

        # 右：状态 + 地图 + 操作
        right = tk.Frame(body, bg=T.BG)
        right.pack(side="left", fill="both", expand=True, padx=(8, 0))

        card = tk.Frame(right, bg=T.BORDER_SOFT)
        card.pack(fill="x")
        inner = tk.Frame(card, bg=T.SURFACE)
        inner.pack(fill="x", padx=1, pady=1)
        self.status_labels = {}
        rows = (("route_state", "路线状态"), ("route_progress", "点进度"),
                ("route_error", "错误"), ("route_id", "路线号"),
                ("ops_pose", "OPS 位姿"), ("nav", "导航状态"),
                ("heading", "目标/误差"), ("wheel", "轮式观测"))
        for i, (key, label) in enumerate(rows):
            tk.Label(inner, text=label, bg=T.SURFACE, fg=T.TEXT_FAINT,
                     font=T.FONT_LBL).grid(row=i // 2, column=(i % 2) * 2,
                                           sticky="e", padx=(10, 4), pady=3)
            var = tk.StringVar(value="--")
            self.status_labels[key] = var
            tk.Label(inner, textvariable=var, bg=T.SURFACE, fg=T.TEXT,
                     font=T.FONT_MONO_S, anchor="w").grid(
                row=i // 2, column=(i % 2) * 2 + 1, sticky="w", padx=(0, 18), pady=3)

        self.canvas = tk.Canvas(right, bg="#10151b", highlightthickness=0, height=300)
        self.canvas.pack(fill="both", expand=True, pady=6)

        ops = tk.Frame(right, bg=T.SURFACE_ALT)
        ops.pack(fill="x")
        tk.Label(ops, text="起点", bg=T.SURFACE_ALT, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side="left", padx=(8, 2))
        self.zone_var = tk.StringVar(value="2")
        for z in ("2", "1"):
            tk.Radiobutton(ops, text="启停区" + z, value=z, variable=self.zone_var,
                           command=self._on_zone, bg=T.SURFACE_ALT, fg=T.TEXT_DIM,
                           selectcolor=T.SURFACE, activebackground=T.SURFACE_ALT,
                           font=T.FONT_LBL, indicatoron=0, bd=0, padx=6, pady=2).pack(side="left")
        tk.Label(ops, text="车头", bg=T.SURFACE_ALT, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side="left", padx=(6, 2))
        self.heading_var = tk.StringVar(value="0 朝场地右方")
        ttk.Combobox(ops, textvariable=self.heading_var, width=10, state="readonly",
                     values=("-90 朝场地下方", "0 朝场地右方", "90 朝场地上方", "180 朝场地左方")
                     ).pack(side="left")
        self.sx_var = tk.IntVar(value=0)
        self.sy_var = tk.IntVar(value=0)
        for _name, _var in (("X反", self.sx_var), ("Y反", self.sy_var)):
            tk.Checkbutton(ops, text=_name, variable=_var,
                           command=self._on_axis,
                           bg=T.SURFACE_ALT, fg=T.TEXT_DIM, selectcolor=T.SURFACE,
                           activebackground=T.SURFACE_ALT,
                           font=T.FONT_LBL).pack(side="left", padx=1)
        self.mirror_var = tk.IntVar(value=0)
        tk.Checkbutton(ops, text="镜像", variable=self.mirror_var,
                       command=self._on_mirror, bg=T.SURFACE_ALT, fg=T.TEXT_DIM,
                       selectcolor=T.SURFACE, activebackground=T.SURFACE_ALT,
                       font=T.FONT_LBL).pack(side="left", padx=(2, 2))
        ttk.Button(ops, text="记录当前点(示教)", style="Accent.TButton",
                   command=self._record_point).pack(side="left", padx=(8, 2), pady=6)
        ttk.Button(ops, text="标定起点", style="Accent.TButton",
                   command=self._calibrate_start).pack(side="left", padx=(8, 2), pady=6)
        ttk.Button(ops, text="比赛路线(A*)", style="Accent.TButton",
                   command=self._plan_mission).pack(side="left", padx=(8, 4), pady=6)
        ttk.Button(ops, text="规划A*路线", style="Accent.TButton",
                   command=self._plan).pack(side="left", padx=(8, 4), pady=6)
        ttk.Button(ops, text="清除规划", style="Ghost.TButton",
                   command=self._clear_plan).pack(side="left", padx=4)
        self.btn_upload = ttk.Button(ops, text="上传路线", style="Accent.TButton",
                                     command=self._upload)
        self.btn_upload.pack(side="left", padx=(8, 4), pady=6)
        self.btn_start = ttk.Button(ops, text="启动", style="Accent.TButton",
                                    command=self._start)
        self.btn_start.pack(side="left", padx=4)
        ttk.Button(ops, text="从选中点启动", style="Ghost.TButton",
                   command=self._start_selected).pack(side="left", padx=4)
        ttk.Button(ops, text="取消", style="Ghost.TButton",
                   command=self._cancel).pack(side="left", padx=4)
        ttk.Button(ops, text="查询状态", style="Ghost.TButton",
                   command=self._query).pack(side="left", padx=4)
        self.ack_var = tk.StringVar(value="")
        tk.Label(ops, textvariable=self.ack_var, bg=T.SURFACE_ALT, fg=T.TEXT_FAINT,
                 font=T.FONT_MONO_S).pack(side="left", padx=10)

        log_frame = tk.Frame(right, bg=T.BG)
        log_frame.pack(fill="both", expand=False, pady=(6, 0))
        self.log_text = tk.Text(log_frame, height=9, bg=T.BG_DEEP, fg=T.TEXT,
                                insertbackground=T.TEXT, relief="flat",
                                font=T.FONT_MONO_S, wrap="none")
        scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scroll.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

    # ── 路线编辑 ────────────────────────────────────────────────────────────
    def _refresh_tree(self):
        self.tree.delete(*self.tree.get_children())
        for i, (x, y, yaw, flags, timeout_s, acc) in enumerate(self._planned or self._points):
            self.tree.insert("", "end", iid=str(i), values=(
                i + 1, "%.0f" % x, "%.0f" % y, "%.1f" % yaw,
                "√" if flags & FLAG_TURN_FIRST else "–",
                "√" if flags & FLAG_TIGHT else "–",
                "%.0f" % timeout_s, "%.0f" % acc))

    def _read_form(self):
        try:
            x = float(self.var_x.get())
            y = float(self.var_y.get())
            yaw = float(self.var_yaw.get())
            timeout_s = max(1.0, float(self.var_timeout.get()))
            acc = max(1.0, float(self.var_acc.get()))
            if not all(math.isfinite(v) for v in (x, y, yaw, timeout_s, acc)):
                raise ValueError("nonfinite waypoint")
            if timeout_s > 6553.5 or acc > 50.0:
                raise ValueError("waypoint limits")
        except ValueError:
            self.log("点位填写不完整或不是数字")
            return None
        flags = (FLAG_TURN_FIRST if self.var_turn.get() else 0) | \
                (FLAG_TIGHT if self.var_tight.get() else 0)
        return (x, y, yaw, flags, timeout_s, acc)

    def _add_point(self):
        if not self._editing_allowed():
            return
        point = self._read_form()
        if point is None:
            return
        self._points.append(point)
        self._invalidate_upload()
        self._refresh_tree()

    def _update_point(self):
        if not self._editing_allowed() or self._planned:
            self.log("请先清除规划，再编辑目标点表")
            return
        sel = self.tree.selection()
        point = self._read_form()
        if not sel or point is None:
            return
        self._points[int(sel[0])] = point
        self._invalidate_upload()
        self._refresh_tree()

    def _del_point(self):
        if not self._editing_allowed() or self._planned:
            self.log("请先清除规划，再编辑目标点表")
            return
        sel = self.tree.selection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self._points):
            del self._points[idx]
            self._invalidate_upload()
            self._refresh_tree()

    def _clear_points(self):
        if not self._editing_allowed():
            return
        self._invalidate_upload()
        self._points = []
        self._points_ops = False
        self._planned = []
        self._refresh_tree()

    def _load_defaults(self):
        if not self._editing_allowed():
            return
        self._invalidate_upload()
        self._points_ops = False
        self._planned = []
        self._points = [(x, y, yaw, FLAG_TURN_FIRST, 60.0, 4.0) for x, y, yaw in DEFAULT_POINTS]
        self._refresh_tree()

    def _on_select(self, _event=None):
        sel = self.tree.selection()
        if not sel:
            return
        idx = int(sel[0])
        shown = self._planned or self._points
        if 0 <= idx < len(shown):
            x, y, yaw, flags, timeout_s, acc = shown[idx]
            self.var_x.set("%.0f" % x)
            self.var_y.set("%.0f" % y)
            self.var_yaw.set("%.1f" % yaw)
            self.var_turn.set(1 if flags & FLAG_TURN_FIRST else 0)
            self.var_tight.set(1 if flags & FLAG_TIGHT else 0)
            self.var_timeout.set("%.0f" % timeout_s)
            self.var_acc.set("%.0f" % acc)

    def _import_json(self):
        if not self._editing_allowed():
            return
        path = filedialog.askopenfilename(parent=self, title="导入路线 JSON",
                                          filetypes=[("JSON", "*.json"), ("全部", "*.*")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            if not (isinstance(data,dict) and data.get("coordinates")=="ops"):
                if not isinstance(data,dict) or data.get("map_frame")!=MAP_FRAME:
                    raise ValueError("旧版场地坐标不能直接复用，请按参考地图重新规划或示教")
            points = []
            items = data.get("points", []) if isinstance(data, dict) else data
            for item in items:
                if isinstance(item, dict):
                    x, y = float(item["x"]), float(item["y"])
                    yaw = float(item.get("yaw", item.get("heading", 0.0)))
                    flags = int(item.get("flags", FLAG_TURN_FIRST))
                    timeout_s = float(item.get("timeout_s", 60.0))
                    acc = float(item.get("acceptance_mm", 4.0))
                else:
                    x, y = float(item[0]), float(item[1])
                    yaw = float(item[2]) if len(item) > 2 else 0.0
                    flags, timeout_s, acc = FLAG_TURN_FIRST, 60.0, 4.0
                if (not all(math.isfinite(v) for v in (x,y,yaw,timeout_s,acc))
                        or not 1 <= timeout_s <= 6553.5 or not 1 <= acc <= 50):
                    raise ValueError("点位超出范围")
                points.append((x, y, yaw, flags, timeout_s, acc))
            self._invalidate_upload()
            self._points_ops = isinstance(data, dict) and data.get("coordinates") == "ops"
            self._points = points
            self._refresh_tree()
            self.log("已导入 %d 个点：%s" % (len(points), path))
        except Exception as exc:
            self.log("导入失败：%s" % exc)

    def _export_json(self):
        path = filedialog.asksaveasfilename(parent=self, title="导出路线 JSON",
                                            defaultextension=".json",
                                            filetypes=[("JSON", "*.json")])
        if not path:
            return
        try:
            payload = {"map_frame": MAP_FRAME, "coordinates": "ops" if self._points_ops else "field", "points": [
                {"x": x, "y": y, "yaw": yaw, "flags": flags,
                 "timeout_s": timeout_s, "acceptance_mm": acc}
                for x, y, yaw, flags, timeout_s, acc in self._points]}
            with open(path, "w", encoding="utf-8") as fh:
                json.dump(payload, fh, ensure_ascii=False, indent=2)
            self.log("已导出：%s" % path)
        except Exception as exc:
            self.log("导出失败：%s" % exc)

    # ── 协议收发 ────────────────────────────────────────────────────────────
    def _send(self, msg_type, payload=b""):
        app = self.app
        if app.ser is None or not app.ser.is_open:
            self.log("串口未连接，无法发送")
            return False
        try:
            app.rk.send_frame(msg_type, payload)
            return True
        except Exception as exc:
            self.log("发送失败：%s" % exc)
            try:
                app.disconnect()
            except Exception:
                pass
            return False

    def _on_zone(self):
        if not self._editing_allowed():
            self.zone_var.set(str(self._start_zone))
            return
        self._start_zone = int(self.zone_var.get())
        self._calib = None
        self._invalidate_upload()
        self.log("起点改为启停区%d，请在该区中心重新标定" % self._start_zone)

    def _plan_mission(self):
        if not self._editing_allowed():
            return
        dock = nav_map.START_DOCK[self._start_zone]
        current = self._current_field_pose() if self._calib is not None else None
        if current is None:
            heading = float(str(self.heading_var.get()).split()[0])
            current = (dock[0], dock[1], heading)
        waypoints, targets = nav_map.plan_mission(self._start_zone, current_pose=current)
        if waypoints is None:
            self.log("比赛路线规划失败：" + str(targets))
            return
        self._invalidate_upload()
        self._points = [t[:6] for t in targets]
        self._points_ops = False
        self._planned = waypoints
        self._plan_start = current
        self._refresh_tree()
        self.log("名义比赛路线：%d阶段、%d航点；起终点按启停区中心" % (len(targets),len(waypoints)))

    def _on_axis(self):
        if not self._editing_allowed():
            self.sx_var.set(self._sx < 0)
            self.sy_var.set(self._sy < 0)
            return
        self._sx = -1.0 if self.sx_var.get() else 1.0
        self._sy = -1.0 if self.sy_var.get() else 1.0
        self._invalidate_upload()
        self.log("场地轴设置已更新，请重新规划并上传")

    def _on_mirror(self):
        if not self._editing_allowed():
            self.mirror_var.set(self._mirror)
            return
        self._mirror = bool(self.mirror_var.get())
        self._invalidate_upload()
        self.log("镜像设置已更新，请重新规划并上传")

    def _record_point(self):
        if not self._editing_allowed():
            return
        if self._points and not self._points_ops:
            self.log("请先清空场地点表，再记录OPS示教点")
            return
        st = self.app.last_status or {}
        if st.get("x_mm") is None or st.get("y_mm") is None or st.get("yaw_mdeg") is None or (st.get("ops_flags",0)&3) != 3:
            self.log("OPS尚未就绪，无法记录")
            return
        self._invalidate_upload()
        self._points.append((float(st["x_mm"]),float(st["y_mm"]),st["yaw_mdeg"]/1000.,FLAG_TURN_FIRST,60.,4.))
        self._points_ops = True
        self._refresh_tree()
        self.log("已记录第%d个OPS示教点" % len(self._points))

    # ── 场地↔OPS 标定 ────────────────────────────────────────────────────────
    def _calibrate_start(self):
        if not self._editing_allowed():
            return
        status = self.app.last_status or {}
        if (status.get("x_mm") is None or status.get("y_mm") is None or status.get("yaw_mdeg") is None
                or (status.get("ops_flags",0)&3) != 3):
            self.log("OPS尚未就绪，无法标定")
            return
        dock = nav_map.START_DOCK[self._start_zone]
        heading = float(str(self.heading_var.get()).split()[0])
        self._invalidate_upload()
        self._calib = (float(status["x_mm"]),float(status["y_mm"]),status["yaw_mdeg"]/1000.,dock[0],dock[1],heading)
        self._calib_last_uptime=status.get("uptime_ms",status.get("uptime"))
        self.log("标定完成：启停区%d中心(%.0f,%.0f)，实际车头%.0f°" % (self._start_zone,dock[0],dock[1],heading))

    def _field_to_ops(self, fx, fy, fyaw_deg=0.0):
        if self._calib is None:
            raise ValueError("场地路线需要先标定起点")
        ox,oy,oyaw,fx0,fy0,heading0 = self._calib
        sx = self._sx * (-1.0 if self._mirror else 1.0)
        sy = self._sy
        theta = math.atan2(sy*math.sin(math.radians(heading0)), sx*math.cos(math.radians(heading0)))
        a0 = math.radians(oyaw)
        dx,dy = sx*(fx-fx0), sy*(fy-fy0)
        bx = dx*math.cos(theta)+dy*math.sin(theta)
        by = -dx*math.sin(theta)+dy*math.cos(theta)
        target_heading = math.atan2(sy*math.sin(math.radians(fyaw_deg)), sx*math.cos(math.radians(fyaw_deg)))
        return (ox+bx*math.sin(a0)+by*math.cos(a0),
                oy-bx*math.cos(a0)+by*math.sin(a0),
                wrap_angle(oyaw+math.degrees(target_heading-theta)))

    def _ops_to_field(self, x, y):
        if self._calib is None:
            raise ValueError("场地坐标尚未标定")
        ox,oy,oyaw,fx0,fy0,heading0 = self._calib
        sx = self._sx * (-1.0 if self._mirror else 1.0)
        sy = self._sy
        theta = math.atan2(sy*math.sin(math.radians(heading0)),sx*math.cos(math.radians(heading0)))
        a0 = math.radians(oyaw)
        dx,dy = x-ox,y-oy
        bx = dx*math.sin(a0)-dy*math.cos(a0)
        by = dx*math.cos(a0)+dy*math.sin(a0)
        return (fx0+sx*(bx*math.cos(theta)-by*math.sin(theta)),
                fy0+sy*(bx*math.sin(theta)+by*math.cos(theta)))

    # ── A* 规划 ─────────────────────────────────────────────────────────────
    def _plan(self):
        if not self._editing_allowed():
            return
        if self._points_ops:
            self.log("OPS示教点不使用场地A*；请单独上传示教路线")
            return
        if not self._points:
            self.log("先添加目标点")
            return
        current = self._current_field_pose()
        if current is None:
            self.log("请在启停区中心标定起点，并确认OPS已就绪")
            return
        waypoints,error = nav_map.plan_waypoints(self._points,current)
        if waypoints is None:
            self.log("规划失败："+error)
            return
        self._invalidate_upload()
        self._planned = waypoints
        self._plan_start = current
        self._refresh_tree()
        self.log("规划完成：%d个航点；参考地图A*，长段沿车头前后行驶" % len(waypoints))

    def _clear_plan(self):
        if not self._editing_allowed():
            return
        self._invalidate_upload()
        self._refresh_tree()
        self.log("已清除规划及上传确认")

    def _upload(self):
        if not self._editing_allowed():
            return
        st = self.app.last_status or {}
        if (st.get("ops_flags",0)&3) != 3:
            self.log("OPS尚未就绪，无法准备路线")
            return
        last_rx = getattr(self.app,"last_rx_time",None)
        if last_rx is not None and (last_rx<=0 or time.monotonic()-last_rx>0.5):
            self.log("底盘状态已过期，请先恢复连接")
            return
        if not self._points_ops and not self._planned:
            self._plan()
            if not self._planned:
                return
        if self._points_ops:
            if st.get("x_mm") is None or st.get("y_mm") is None or st.get("yaw_mdeg") is None:
                self.log("当前OPS位姿不完整")
                return
            try:
                points = nav_map.prepare_taught_route(self._points,
                    (st["x_mm"],st["y_mm"],st["yaw_mdeg"]/1000.))
            except ValueError as error:
                self.log(str(error))
                return
            self._planned = points
            self._refresh_tree()
        else:
            points = list(self._planned or self._points)
        if not points or len(points)>64:
            self.log("路线必须包含1到64个航点")
            return
        if not self._points_ops:
            current = self._current_field_pose()
            if current is None or self._plan_start is None:
                self.log("请先标定并重新规划")
                return
            if math.hypot(current[0]-self._plan_start[0],current[1]-self._plan_start[1])>10 or abs(wrap_angle(current[2]-self._plan_start[2]))>3:
                self.log("规划后小车位置或朝向已变化，请重新规划")
                return
        try:
            payloads=[]
            trajectories=[]
            if self._points_ops:
                previous=(float(st["x_mm"]),float(st["y_mm"]),st["yaw_mdeg"]/1000.)
                checker=None
                transform=None
            else:
                previous=self._plan_start
                checker=nav_map.FieldPlanner()
                transform=self._field_to_ops
            for i,(x,y,yaw,flags,timeout_s,acc) in enumerate(points):
                if not all(math.isfinite(v) for v in (x,y,yaw,timeout_s,acc)):
                    raise ValueError("点位含无效数值")
                ox,oy,oyaw = (x,y,yaw) if self._points_ops else self._field_to_ops(x,y,yaw)
                # TEB-lite nodes use the same field/OPS transform as endpoints.
                samples=local_wire(previous,(x,y,yaw),checker=checker,to_ops=transform)
                payloads.append(pack_point(i,ox,oy,wrap_angle(oyaw),flags|0x10,int(round(timeout_s*10)),int(round(acc))))
                trajectories.append(samples)
                previous=(x,y,yaw)
        except (ValueError,OverflowError) as error:
            self.log("路线无法打包：%s" % error)
            return
        self._points_bytes=[]
        self._upload_payloads=payloads
        self._uploaded_points=points
        self._next_route_id=(self._next_route_id+1)&0xFFFF
        self._uploader.start(payloads,self._next_route_id,time.monotonic(),trajectories=trajectories)
        self._sync_upload_state()
        self.log("开始上传%d段与局部轨迹，逐帧等待应答" % len(points))

    def _start(self, start_index=0):
        if self._uploader.state != "ready" or not self._points_bytes:
            self.log("路线尚未提交成功，请等待上传确认")
            return
        if self._pending_start or self._route_active:
            self.log("路线正在启动或运行")
            return
        if not 0 <= start_index < len(self._uploaded_points):
            self.log("起始航点超出范围")
            return
        if getattr(self.app,"estop_state",False):
            self.log("急停未解除，不能启动路线")
            return
        st = self.app.last_status or {}
        if (st.get("ops_flags",0)&3) != 3:
            self.log("OPS尚未就绪，不能启动路线")
            return
        last_rx = getattr(self.app,"last_rx_time",None)
        if last_rx is not None and (last_rx<=0 or time.monotonic()-last_rx>0.5):
            self.log("底盘状态已过期，不能启动路线")
            return
        self.app.wp_running=False
        self.app.distance_running=False
        self.app.zero_all()
        self.app.active=True
        self.app.enable_var.set(True)
        self.app.route_mode=True
        hold=bytearray(16)
        hold[12]=1
        if not self._send(0x01,hold) or not self._send(MSG_START,bytes([start_index,0])):
            self.app.route_mode=False
            return
        self._pending_start=True
        self._start_deadline=time.monotonic()+1.5
        self.log("启动指令已发送，等待下位机确认")

    def _start_selected(self):
        sel = self.tree.selection()
        if not sel:
            self.log("请先在表格里选中一个点")
            return
        self._start(int(sel[0]))

    def _cancel(self):
        self._send(MSG_CANCEL)
        if self._uploader.state == "uploading":
            self._uploader.cancel()
            self._points_bytes=[]
        self._pending_start=False
        self._route_active=False
        self.app.route_mode=False
        self.log("取消指令已发送，请查看下位机状态")

    def _query(self):
        self._send(MSG_STATUS_REQ)

    def _on_ack(self, frame_type, payload):
        if len(payload)<2:
            return
        now=time.monotonic()
        self._uploader.acknowledge(frame_type,payload,now)
        self._sync_upload_state()
        op,code=payload[:2]
        if op==MSG_START and self._pending_start:
            self._pending_start=False
            self._route_active=(frame_type==MSG_ACK and code==0)
            self.app.route_mode=self._route_active
            self.log("下位机已确认启动" if self._route_active else "启动被拒绝，错误码%d" % code)
        self._last_ack="%s op=0x%02X code=%d" % ("ACK" if frame_type==MSG_ACK else "NACK",op,code)
        self.ack_var.set(self._last_ack)

    # ── 状态刷新 ────────────────────────────────────────────────────────────
    def _poll(self):
        try:
            now=time.monotonic()
            self._uploader.poll(now)
            self._sync_upload_state()
            if self._pending_start and now>=self._start_deadline:
                self._pending_start=False
                self._send(MSG_CANCEL)
                self.app.route_mode=False
                self.log("启动确认超时，已发送取消，请查看下位机状态")
            self._update_status()
        except Exception as exc:
            self._append_log("刷新异常：%s" % exc)
        if self.winfo_exists():
            self._after_id=self.after(50,self._poll)

    def _set(self, key, text, color=None):
        var = self.status_labels.get(key)
        if var is None:
            return
        var.set(text)

    def _update_status(self):
        app = self.app
        connected = app.ser is not None and getattr(app.ser, "is_open", False)
        self.link_var.set("串口已连接 %s" % getattr(app, "port_var", tk.StringVar()).get()
                          if connected else "未连接")
        status = app.last_status or {}
        self._check_reference_status(status)
        if status.get("route_state") is not None:
            state = status["route_state"]
            idx = status.get("route_index", 0)
            cnt = status.get("route_count", 0)
            err = status.get("route_error", 0)
            rid = status.get("route_id", 0)
            self._set("route_state", "%d %s" % (state, ROUTE_STATE_NAMES.get(state, "?")))
            self._set("route_progress", "%d / %d" % (idx + 1 if cnt else 0, cnt))
            self._set("route_error", "%d %s" % (err, ROUTE_ERROR_NAMES.get(err, "?")))
            self._set("route_id", str(rid))
            if state == 3:
                self._route_active = False
                self.app.route_mode = False
                self._append_log_throttled("路线完成")
            elif state == 4:
                self._route_active = False
                self.app.route_mode = False
                self._append_log_throttled("路线错误: %s" % ROUTE_ERROR_NAMES.get(err, err))
            # 高亮当前点
            if cnt and 0 <= idx < len(self.tree.get_children()):
                children = self.tree.get_children()
                if idx < len(children):
                    try:
                        self.tree.selection_set(children[idx])
                    except Exception:
                        pass
        else:
            self._set("route_state", "固件未上报路线字段")
        if status.get("x_mm") is not None:
            self._set("ops_pose", "(%+d, %+d) %.1f°" % (
                status["x_mm"], status["y_mm"], (status.get("yaw_mdeg") or 0) / 1000.0))
            self._set("nav", "%d %s" % (status.get("nav_state", -1),
                                        NAV_STATE_NAMES.get(status.get("nav_state"), "?")))
            h = status.get("nav_heading_cdeg")
            e = status.get("nav_yaw_err_cdeg")
            if h is not None and e is not None:
                self._set("heading", "%.2f° / %+.2f°" % (h / 100.0, e / 100.0))
            if status.get("wheel_x_mm") is not None:
                self._set("wheel", "(%+d, %+d) %.1f°" % (
                    status["wheel_x_mm"], status["wheel_y_mm"],
                    (status.get("wheel_yaw_mdeg") or 0) / 1000.0))
        self._draw_map(status)

    def _append_log_throttled(self, text):
        now = time.monotonic()
        if now - self._last_tx_log < 1.0:
            return
        self._last_tx_log = now
        self._append_log(text)

    def _append_log(self, text):
        try:
            stamp = time.strftime("%H:%M:%S")
            self.log_text.insert("end", "%s %s\n" % (stamp, text))
            self.log_text.see("end")
            if int(self.log_text.index("end-1c").split(".")[0]) > 400:
                self.log_text.delete("1.0", "50.0")
        except Exception:
            pass

    # ── 地图 ────────────────────────────────────────────────────────────────
    def _draw_map(self, status):
        c = self.canvas
        if c is None:
            return
        c.delete("all")
        w = max(c.winfo_width(), 260)
        h = max(c.winfo_height(), 160)
        scale = min((w - 16) / nav_map.FIELD_W, (h - 16) / nav_map.FIELD_H)
        ox = 8 + (w - 16 - nav_map.FIELD_W * scale) / 2.0
        oy = 8 + (h - 16 - nav_map.FIELD_H * scale) / 2.0

        def tc(x_mm, y_mm):
            return ox + x_mm * scale, oy + (nav_map.FIELD_H - y_mm) * scale

        def rect(r, fill=None, outline=None, dash=None, width=1):
            ax, ay = tc(r[0], r[3])
            bx, by = tc(r[2], r[1])
            c.create_rectangle(ax, ay, bx, by, fill=fill or "",
                               outline=outline or "", width=width, dash=dash)

        # 场地底色
        rect((0, 0, nav_map.FIELD_W, nav_map.FIELD_H), fill="#161d24", outline="#2b3a45")
        # 中央十字车道
        for lane in nav_map.LANES:
            rect(lane, fill="#202a33")
        # 黄色区域（禁行）
        for rect_ in nav_map.YELLOW_BLOCKS:
            rect(rect_, fill="#3c3a1e", outline="#8a7d33", width=1)
        # 工作环带
        rect(nav_map.ROUGH_STRIP, fill="#2a3440", outline="#5d7385")
        rect(nav_map.STORAGE_STRIP, fill="#2a3440", outline="#5d7385")
        # 原料转盘
        cx, cy = tc(nav_map.RAW_DISK[0], nav_map.RAW_DISK[1])
        r = nav_map.RAW_DISK[2] * scale
        c.create_oval(cx - r, cy - r, cx + r, cy + r, fill="#223b45", outline="#4f8a9c")
        # 二维码板
        rect(nav_map.QR_BOARD, fill="#0a0d10", outline="#c8cdd2")
        # 启停区
        rect(nav_map.START_ZONE_2, fill="#153a6b", outline="#2f6bb8")
        rect(nav_map.START_ZONE_1, fill="#153a6b", outline="#2f6bb8")

        small = ("Microsoft YaHei", 7)
        for name, rect_ in nav_map.ZONES.items():
            tx, ty = tc((rect_[0] + rect_[2]) / 2.0, (rect_[1] + rect_[3]) / 2.0)
            c.create_text(tx, ty, text=name, fill="#8fa6b8", font=small)
        tx, ty = tc(*nav_map.START_DOCK[2][:2])
        c.create_text(tx, ty, text="启停2", fill="#9fc4ee", font=small)
        tx, ty = tc(*nav_map.START_DOCK[1][:2])
        c.create_text(tx, ty, text="启停1", fill="#9fc4ee", font=small)
        tx, ty = tc(*nav_map.RAW_DISK[:2])
        c.create_text(tx, ty, text="原料", fill="#7fb6c9", font=small)

        for closure in nav_map.CLOSURES:
            rect(nav_map._rect_tuple(closure.barrier),fill="#742f35",outline="#ff6b6b")
        self._map_projection=(ox,oy,scale)

        # 站点作业点
        for name, (sx, sy, syaw) in nav_map.STATIONS.items():
            px, py = tc(sx, sy)
            c.create_line(px - 3, py, px + 3, py, fill="#c9a227")
            c.create_line(px, py - 3, px, py + 3, fill="#c9a227")
            if name.endswith("2") or name in ("二维码", "原料区"):
                c.create_text(px + 5, py - 5, text=name, fill="#a9a173",
                              font=small, anchor="w")

        # 目标点表
        for i, (x, y, yaw, flags, _t, _a) in enumerate(self._points):
            px, py = tc(x, y)
            color = "#2ca02c" if flags & FLAG_TIGHT else "#4c9be8"
            c.create_oval(px - 4, py - 4, px + 4, py + 4, fill=color, outline="#e6edf3")
            c.create_text(px + 6, py - 6, text=str(i + 1), fill="#cfe0ee",
                          anchor="w", font=small)

        # A* 规划路径
        if self._planned:
            pts = [tc(x, y) for (x, y, _yaw, _f, _t, _a) in self._planned]
            if len(pts) >= 2:
                c.create_line(*[v for p in pts for v in p], fill="#27c1e0",
                              width=2, smooth=False)
            for px, py in pts:
                c.create_oval(px - 2, py - 2, px + 2, py + 2, fill="#27c1e0")

        # 当前位姿（OPS → 场地坐标）
        if status.get("x_mm") is not None and self._calib is not None:
            pfx, pfy = self._ops_to_field(status["x_mm"], status["y_mm"])
            px, py = tc(pfx, pfy)
            yaw = math.radians((status.get("yaw_mdeg") or 0) / 1000.0)
            if self._calib is not None:
                field_pose = self._current_field_pose()
                yaw = math.radians(field_pose[2] if field_pose else self._calib[5])
            dx, dy = math.cos(yaw) * 16, -math.sin(yaw) * 16
            c.create_line(px - dx, py - dy, px + dx, py + dy, fill="#ff8c00", width=2)
            c.create_oval(px - 3, py - 3, px + 3, py + 3, fill="#ff8c00")

    def _toggle_blockage(self,event):
        if not self._editing_allowed() or not hasattr(self,"_map_projection"):
            return
        ox,oy,scale=self._map_projection
        x=(event.x-ox)/scale
        y=nav_map.FIELD_H-(event.y-oy)/scale
        self.log(nav_map.toggle_blockage(x,y))
        self._invalidate_upload()
        self._refresh_tree()

    # ── 关闭 ────────────────────────────────────────────────────────────────
    def _on_close(self):
        try:
            if self._after_id is not None:
                self.after_cancel(self._after_id)
        except Exception:
            pass
        try:
            self.app.nav_debug_ack_cb = None
        except Exception:
            pass
        self.destroy()

    def log(self, text):
        self._append_log(text)

    # UI 里统一用 log()
    def _log(self, text):
        self._append_log(text)
