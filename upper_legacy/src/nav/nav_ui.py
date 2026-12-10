"""Standalone Windows navigation console for single-route S2 firmware."""
from collections import deque
from colorsys import hsv_to_rgb
from concurrent.futures import ThreadPoolExecutor
from math import cos, hypot, radians, sin
from struct import pack
from time import monotonic
import tkinter as tk
from tkinter import ttk

from . import nav_wire as w
from .nav_map import Field, Pose, SIZE, GRID, HALF, lerp
from .nav_mission import CompetitionRoute, QR_EXAMPLE, plan_competition
from .nav_plan import plan
from .nav_serial import SerialLink

BG, PANEL, INSET = "#101825", "#192437", "#101a2a"
INK, QUIET, GOLD, CYAN, ORANGE = "#edf4ff", "#a8b9cd", "#f7cc69", "#73e3d9", "#ff9e7a"
FONT = ("Microsoft YaHei UI", 10)
LEG_COLORS = ("#5fe5c9", "#ffc470", "#b3a2ff", "#abe46d",
              "#ff91ca", "#67c6ff", "#ff8787", "#f2ea78")


def leg_color(index):
    if index <= len(LEG_COLORS):
        return LEG_COLORS[index-1]
    hue = (index * 0.618034) % 1
    rgb = tuple(round(channel * 255) for channel in hsv_to_rgb(hue, 0.60, 0.90))
    return "#%02x%02x%02x" % rgb


class Console:
    def __init__(self, root, demo=False):
        self.root, self.demo = root, demo
        self.field = Field()
        self.start_zone = 2
        self.goals = []
        self.result = self.future = self.link = None
        self.checkpoints = ()
        self.checkpoint_window = None
        self.highlighted_leg = None
        self.busy = None
        self.last_telemetry = 0.0
        self.aligned_layout = None
        self.route_id = (int(monotonic()*1000) & 0xffff) or 1
        self.uploaded = None
        self.report = self.rpm = None
        self.note = "选好场地和启停区，点击「初赛自动规划」。"
        self.plan_text = "等待规划"
        self.transfer = "—"
        self.mode = tk.StringVar(value="目标")
        self.zone_var = tk.StringVar(value="启停区2")
        self.task_code = tk.StringVar(value=QR_EXAMPLE if demo else "")
        self.speed = tk.StringVar(value="350")
        self.com = tk.StringVar(value="COM12")
        self.trace = deque(maxlen=140)
        self.static_dirty = True
        self.demo_start = None
        self.demo_pose = None
        self.pool = ThreadPoolExecutor(max_workers=1,thread_name_prefix="nav-planner")
        self.closing = False
        self.close_at = 0.0
        self._build()
        self.task_code.trace_add("write", self._task_changed)
        if demo:
            self._plan_request(competition=True)
        self._tick()

    def _label(self, parent, text, **kwargs):
        defaults = {"font": FONT, "fg": INK, "bg": PANEL, "anchor": "w", "justify": "left"}
        defaults.update(kwargs)
        return tk.Label(parent, text=text, **defaults)

    def _button(self, parent, text, action, hot=False):
        return ttk.Button(parent, text=text, command=action, style="Accent.TButton" if hot else "TButton")

    def _build(self):
        root = self.root
        root.title("智能搬运 · 单路线导航台")
        root.configure(bg=BG)
        root.geometry("1180x820")
        root.minsize(970,750)
        root.protocol("WM_DELETE_WINDOW",self._close)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TButton",background="#26374d",foreground=INK,borderwidth=0,padding=(10,6),font=FONT)
        style.map("TButton",background=[("disabled",PANEL),("active","#334b67")],foreground=[("disabled","#7c90a6")])
        style.configure("Accent.TButton",background=CYAN,foreground="#0b2630",padding=(10,6),font=(FONT[0],10,"bold"))
        style.map("Accent.TButton",background=[("disabled",PANEL),("active","#b5faf1")],foreground=[("disabled","#7c90a6")])
        style.configure("TCombobox",fieldbackground=INSET,foreground=INK,background="#26374d",arrowcolor=INK,padding=4)
        style.map("TCombobox",fieldbackground=[("readonly",INSET)],foreground=[("readonly",INK)])
        style.configure("TEntry",fieldbackground=INSET,foreground=INK,insertcolor=INK,padding=4)
        style.configure("TRadiobutton",background=PANEL,foreground=INK,font=FONT)
        style.map("TRadiobutton",background=[("active",PANEL)],foreground=[("active",CYAN)])
        header = tk.Frame(root,bg=BG)
        header.pack(side="top",fill="x",padx=22,pady=(14,11))
        self._label(header,"智能搬运 / 单路线导航",bg=BG,font=(FONT[0],20,"bold")).pack(side="left")
        self.link_label = self._label(header,"离线规划",bg="#243349",fg=CYAN,padx=12,pady=5)
        self.link_label.pack(side="right")
        body = tk.Frame(root,bg=BG)
        body.pack(fill="both",expand=True,padx=22)
        self.canvas = tk.Canvas(body,background=INSET,highlightthickness=0,width=720,height=650)
        self.canvas.pack(side="left",fill="both",expand=True)
        self.canvas.bind("<Configure>",lambda _: self._needs_map())
        self.canvas.bind("<Button-1>",self._map_click)
        self.canvas.bind("<Button-3>",lambda event:self._map_click(event, True))
        self.canvas.bind("<Motion>",self._hover)
        self.canvas.bind("<Leave>", lambda _: self._highlight_leg())
        side = tk.Frame(body,bg=PANEL,width=350)
        side.pack(side="right",fill="y",padx=(14,0))
        side.pack_propagate(False)
        controls = tk.Frame(side,bg=PANEL)
        controls.pack(fill="both",expand=True,padx=14,pady=10)

        def section(title):
            self._label(controls,title,fg=CYAN,font=(FONT[0],10,"bold")).pack(fill="x",pady=(9,4))

        def row():
            f = tk.Frame(controls,bg=PANEL)
            f.pack(fill="x",pady=(0,4))
            return f

        section("场地与障碍")
        f=row()
        self.zone_box=ttk.Combobox(f,textvariable=self.zone_var,values=("启停区1","启停区2"),state="readonly",width=12,font=FONT)
        self.zone_box.pack(side="left"); self.zone_box.bind("<<ComboboxSelected>>",self._change_map)
        self._label(controls,"0° = ↑ · 车身 300 mm · 方格 50 mm",fg=QUIET).pack(fill="x",pady=(0,4))
        f=row()
        for name in ("目标","放障碍","删障碍"):
            ttk.Radiobutton(f,text=name,value=name,variable=self.mode).pack(side="left",padx=(0,7))
        f=row()
        self.goal_box=ttk.Combobox(f,values=tuple(self.field.destinations),state="readonly",width=11,font=FONT)
        self.goal_box.set("选工位"); self.goal_box.pack(side="left",padx=(0,5)); self.goal_box.bind("<<ComboboxSelected>>",self._station)
        self.undo_button=self._button(f,"撤目标",self._undo_goal); self.undo_button.pack(side="left",padx=(0,4))
        self.clear_button=self._button(f,"清障碍",self._clear_obstacles); self.clear_button.pack(side="left")

        section("路线规划")
        f=row()
        self._label(f,"任务码（选填）",fg=QUIET).pack(side="left",padx=(0,5))
        self.task_entry=ttk.Entry(f,textvariable=self.task_code,width=20,font=FONT)
        self.task_entry.pack(side="left",fill="x",expand=True)
        f=row()
        self.competition_button=self._button(f,"初赛自动规划",lambda: self._plan_request(competition=True),True)
        self.competition_button.pack(side="left",padx=(0,5))
        self.checkpoint_button=self._button(f,"查看到站顺序",self._show_checkpoints)
        self.checkpoint_button.pack(side="left")
        f=row(); ttk.Entry(f,textvariable=self.speed,width=5,font=FONT).pack(side="left")
        self._label(f,"mm/s",fg=QUIET,padx=5).pack(side="left")
        self.plan_button=self._button(f,"手动规划",self._plan_request); self.plan_button.pack(side="left",padx=(0,4))
        self.return_button=self._button(f,"加返程",self._return_goal); self.return_button.pack(side="left")
        self.plan_summary=self._label(controls,"等待规划",fg=QUIET,wraplength=312)
        self.plan_summary.pack(fill="x",pady=(0,3))

        section("串口与底盘调试")
        f=row(); ttk.Entry(f,textvariable=self.com,width=8,font=FONT).pack(side="left",padx=(0,5))
        self.connect_button=self._button(f,"连接串口",self._connect);self.connect_button.pack(side="left",padx=(0,5))
        self._label(f,"460800 · 8N1",fg=QUIET).pack(side="left")
        f=row()
        self.align_button=self._button(f,"标定起点",self._align); self.align_button.pack(side="left",padx=(0,5))
        self.upload_button=self._button(f,"下发路线",self._upload); self.upload_button.pack(side="left",padx=(0,5))
        self.start_button=self._button(f,"开始执行",self._start,True); self.start_button.pack(side="left")
        f=row()
        self.stop_button=self._button(f,"停止",self._stop); self.stop_button.pack(side="left",padx=(0,6))
        self.estop_button=self._button(f,"急停锁存",lambda:self._stop(True)); self.estop_button.pack(side="left")
        self._label(f,"制动确认见状态",fg=QUIET,padx=8).pack(side="left")
        f=row()
        self.reset_button=self._button(f,"电机清零",self._reset_chassis)
        self.reset_button.pack(side="left",padx=(0,6))
        self._label(f,"实体键：短按启动，长按2s复位",fg=QUIET).pack(side="left")

        section("OPS 实时位姿")
        self.pose_label=self._label(controls,"等待串口状态",font=("Consolas",11),fg=INK)
        self.pose_label.pack(fill="x",pady=(0,2))
        self.state_label=self._label(controls,"未连接",fg=QUIET,wraplength=315); self.state_label.pack(fill="x")
        self.rpm_label=self._label(controls,"四轮 rpm：—",fg=QUIET,wraplength=310); self.rpm_label.pack(fill="x",pady=(2,0))
        self.log_label=self._label(controls,self.note,bg=INSET,fg=GOLD,padx=8,pady=7,wraplength=305)
        self.log_label.pack(fill="x",side="bottom",pady=(8,0))
        self.footer=self._label(root,"坐标：左下角原点 · X 向右 · Y 向上    |    灰：道路  黄：禁行  红：障碍  蓝：启停区",bg=BG,fg=QUIET)
        self.footer.pack(fill="x",padx=22,pady=(6,9))

    def _needs_map(self):
        self.static_dirty=True

    def _editable(self):
        connected_unknown = self.link and (self.report is None or monotonic()-self.last_telemetry>0.6)
        running = self.report and self.report.state==w.RUNNING
        return not (self.future or self.busy or running or connected_unknown or self.demo_start is not None)

    def _invalidate(self):
        self.result=self.uploaded=None
        self.checkpoints = ()
        if self.checkpoint_window is not None and self.checkpoint_window.winfo_exists():
            self.checkpoint_window.destroy()
        self.checkpoint_window = None
        self.plan_text="等待重新规划"
        self.static_dirty=True

    def _task_changed(self, *_):
        if self.checkpoints:
            self._invalidate()
            self.note = "任务码已修改，请重新生成初赛路线。"

    def _show_checkpoints(self):
        if not self.checkpoints:
            return
        if self.checkpoint_window is not None and self.checkpoint_window.winfo_exists():
            self.checkpoint_window.lift()
            return
        window = self.checkpoint_window = tk.Toplevel(self.root)
        window.title("初赛到站顺序")
        window.configure(bg=PANEL)
        window.transient(self.root)
        window.resizable(False, False)
        frame = tk.Frame(window, bg=PANEL, padx=16, pady=12)
        frame.pack(fill="both", expand=True)
        self._label(frame, f"从启停区{self.start_zone}出发 · 共 8 次停靠", fg=CYAN,
                    font=(FONT[0], 13, "bold")).pack(fill="x", pady=(0, 8))
        for index, checkpoint in enumerate(self.checkpoints, 1):
            pose = checkpoint.pose
            row = tk.Frame(frame, bg=INSET, padx=10, pady=5)
            row.pack(fill="x", pady=(0, 4))
            head = tk.Frame(row, bg=INSET)
            head.pack(fill="x")
            label = self._label(head, f"{index}   {checkpoint.name}", bg=INSET,
                                fg=leg_color(index), font=(FONT[0], 10, "bold"))
            label.pack(side="left")
            label.bind("<Enter>", lambda _, i=index: self._highlight_leg(i))
            label.bind("<Leave>", lambda _: self._highlight_leg())
            self._label(head, f"X {pose.x:.0f}   Y {pose.y:.0f} mm   航向 {pose.yaw%360:.0f}°",
                        bg=INSET, fg=QUIET).pack(side="right", padx=(16, 0))
            self._label(row, checkpoint.instructions, bg=INSET, fg=QUIET,
                        wraplength=520).pack(fill="x")
        self._label(frame, "工序供规划预览。底盘调试到站短停后直接继续。", fg=GOLD).pack(fill="x", pady=(4, 0))

    def _change_map(self,_event):
        if not self._editable(): return
        self.start_zone=int(self.zone_var.get()[-1])
        self.aligned_layout=None
        self.goals=[]
        self.trace.clear()
        self._invalidate()
        self.note="启停区已切换。执行前请将实车放到新起点并重新标定。"

    def _xy(self,x,y):
        dx,dy,length=self.rect
        return dx+x/SIZE*length,dy+(1-y/SIZE)*length

    def _map_coordinates(self,event):
        if not hasattr(self,"rect"): return None
        dx,dy,length=self.rect
        x=(event.x-dx)*SIZE/length
        y=(1-(event.y-dy)/length)*SIZE
        return (x,y) if 0<=x<SIZE and 0<=y<SIZE else None

    def _hover(self,event):
        p=self._map_coordinates(event)
        self.footer.configure(text=(f"地图坐标  X {p[0]:.0f} mm   Y {p[1]:.0f} mm   |   左键编辑 · 右键删除障碍"
                                    if p else "原点在左下 · X 向右 · Y 向上 · 左键编辑 · 右键删除障碍"))
        marker = next((tag for tag in self.canvas.gettags("current") if tag.startswith("goal_marker_")), None)
        self._highlight_leg(int(marker.removeprefix("goal_marker_")) if marker else None)

    def _map_click(self,event,erase=False):
        if not self._editable(): return
        p=self._map_coordinates(event)
        if p is None: return
        mode="删障碍" if erase else self.mode.get()
        if mode=="目标":
            self.goals.append(tuple(round(q/GRID)*GRID for q in p))
        else:
            cell=tuple(int(q//GRID) for q in p)
            cells=set(self.field.occupied)
            if mode=="放障碍": cells.add(cell)
            else: cells.discard(cell)
            self.field=Field(cells)
        self._invalidate()

    def _undo_goal(self):
        if self.goals and self._editable(): self.goals.pop(); self._invalidate()

    def _clear_obstacles(self):
        if self._editable(): self.field=Field(); self._invalidate()

    def _station(self,_event):
        if self._editable() and self.goal_box.get() in self.field.destinations:
            self.goals.append(self.field.destinations[self.goal_box.get()]);self._invalidate()
        self.goal_box.set("选工位")

    def _return_goal(self):
        if self._editable():
            p=self.field.start(self.start_zone)
            self.goals.append((p.x,p.y,round(p.yaw/90)%4))
            self._invalidate()

    def _plan_request(self, competition=False):
        if not self._editable(): return
        try: speed=int(self.speed.get())
        except ValueError: self.note="限速请输入整数。"; return
        self._invalidate()
        self.plan_text="正在搜索可通行路线并优化转弯…"
        if competition:
            task_code = self.task_code.get()
            self.task_entry.configure(state="disabled")
            self.future = self.pool.submit(plan_competition, self.field, self.start_zone, speed, task_code)
        else:
            self.future = self.pool.submit(plan, self.field, self.field.start(self.start_zone), tuple(self.goals), speed)

    def _connect(self):
        if self.demo: return
        if self.link:
            self.link.close()
            self.busy="closing"
            self.note="正在发停止并断开串口…"
        elif self.com.get().strip():
            self.link=SerialLink(self.com.get().strip())
            self.report=self.rpm=self.uploaded=self.aligned_layout=None
            self.note="等待新版 S2 的导航状态…"

    def _submit(self, op, *args):
        self.busy=op
        self.link.submit(op,*args)

    def _align(self):
        start=self.field.start(self.start_zone)
        self.uploaded=self.aligned_layout=None
        self.trace.clear()
        self._submit(w.ALIGN,pack("<HHi",round(start.x),round(start.y),round(start.yaw*1000)))
        self.note=f"正在将 OPS 对齐到启停区{self.start_zone}，地图航向 0°（向上）。"

    def _upload(self):
        if self.result is None: return
        self.route_id=(self.route_id+1)&0xffff or 1
        self.uploaded=None
        self.transfer="传输中"
        self._submit("upload",self.result.points,self.route_id)
        self.note="连续发送路径点；等待 S2 校验整条路线。"

    def _start(self):
        if self.demo:
            if self.result:
                self.trace.clear(); self.demo_start=monotonic()
            return
        if self.report and self.uploaded==self.report.identifier and self.report.state==w.READY:
            self.trace.clear()
            self._submit(w.START,pack("<H",self.uploaded))

    def _reset_chassis(self):
        if self.demo or not self.link:
            return
        # X42S service command 19: 0x0A 0x6D position clear on all four
        # chassis addresses.  This does not re-initialize the drives.
        self._submit(w.MOTOR_CLEAR, b"\x13" + b"\x00" * 15)
        self.note="已发送四个底盘电机位置清零命令（0A 6D）。"

    def _stop(self,emergency=False):
        if self.demo:
            self.demo_start=None;self.demo_pose=None;return
        if self.link:
            self.link.stop(emergency)
            self.uploaded=None;self.busy="stop"
            self.note="急停请求已提交，等待控制板状态。" if emergency else "停止请求已提交，等待控制板状态。"

    def _close(self):
        if self.closing: return
        self.closing=True
        self.close_at=monotonic()+1.05
        if self.link: self.link.close()

    def _serial_events(self):
        if not self.link: return
        self.report,self.rpm,self.last_telemetry=self.link.snapshot()
        from queue import Empty
        while True:
            try: event,value=self.link.events.get_nowait()
            except Empty: break
            if event=="closed":
                self.link=None
                self.busy=self.report=self.uploaded=None
                break
            if event=="reboot":
                self.uploaded=self.aligned_layout=None
                self.note="S2 已重启，请重新标定并下发。"
            elif event=="opened":
                self.note=f"{value} 已打开。标定前请将实车放在蓝区中心，车头朝图上方。"
            elif event=="error":
                if self.busy=="upload": self.transfer="失败"
                self.note=value
                if self.busy!="closing": self.busy=None
            elif event=="upload":
                self.uploaded=self.route_id
                self.transfer=f"{value.elapsed:.3f} s"
                self.note=f"S2 已保存路线 #{self.route_id}；{value.bytes_sent} 字节，重试 {value.retries} 批。"
                self.busy=None
            elif event==w.ALIGN:
                self.aligned_layout=self.start_zone
                self.note="起点标定成功，可以下发路线。"
                self.busy=None
            elif event==w.START:
                self.note="S2 已启动，沿规划路线用 OPS 自主跟踪。"
                self.busy=None
            elif event==w.MOTOR_CLEAR:
                self.note="四个底盘电机位置清零命令已受理。"
                self.busy=None
            elif event=="stopped":
                self.note="S2 已收到停止请求，请查看电机停机确认。"
                if self.busy!="closing": self.busy=None

    def _highlight_leg(self, index=None):
        if self.highlighted_leg == index:
            return
        self.highlighted_leg = index
        canvas = self.canvas
        canvas.delete("highlighted_leg")
        if index is None:
            return
        coords = canvas.coords(f"route_leg_{index}")
        if coords:
            item = canvas.create_line(*coords, fill=leg_color(index), width=6,
                                      joinstyle="round", capstyle="round", tags="highlighted_leg")
            canvas.tag_raise(item, "planned_leg")

    def _draw_route(self):
        canvas = self.canvas
        points = self.result.points
        first = 0
        stops = []
        for index, end in enumerate(self.result.goal_indices, 1):
            color = leg_color(index)
            if end > first:
                nodes = points[first:end+1]
                coords = [v for node in nodes for v in self._xy(node.pose.x, node.pose.y)]
                canvas.create_line(*coords, fill=color, width=3, joinstyle="round",
                                   capstyle="round", tags=("planned_leg", f"route_leg_{index}"))
                stops.extend((node.pose, color) for node in nodes[1:] if node.stop)
            first = end
        for pose, color in stops:
            x, y = self._xy(pose.x, pose.y)
            canvas.create_oval(x-3, y-3, x+3, y+3, fill=color, outline=INSET)

    def _draw_goal_markers(self):
        canvas = self.canvas
        if self.result:
            poses = (self.result.points[i].pose for i in self.result.goal_indices)
            goals = ((pose.x, pose.y) for pose in poses)
        else:
            goals = (p[:2] for p in self.goals)

        markers = {}
        for index, xy in enumerate(goals, 1):
            markers.setdefault(xy, []).append(index)
        for (px, py), indices in markers.items():
            x, y = self._xy(px, py)
            widths = [12 + 7*len(str(index)) for index in indices]
            left = x - (sum(widths) + 2*(len(indices)-1))/2
            for index, width in zip(indices, widths):
                color = leg_color(index) if self.result else GOLD
                tag = f"goal_marker_{index}"
                canvas.create_rectangle(left, y-9, left+width, y+9, fill=color,
                                        outline=INSET, width=2, tags=tag)
                canvas.create_text(left+width/2, y, text=str(index), fill=INSET,
                                   font=("Consolas", 9, "bold"), tags=tag)
                left += width + 2

    def _draw_static(self):
        c=self.canvas
        c.delete("all")
        self.highlighted_leg = None
        width,height=c.winfo_width(),c.winfo_height()
        length=max(20,min(width-80,height-70))
        self.rect=(max(42,(width-length)/2), max(26,(height-length)/2-4),length)
        a,b=self._xy(0,SIZE),self._xy(SIZE,0)
        c.create_rectangle(*a,*b,fill="#344457",outline="#687e99",width=2)
        for n in range(0,SIZE+1,GRID):
            color="#5b6d83" if n%400==0 else "#42536a"
            c.create_line(*self._xy(n,0),*self._xy(n,SIZE),fill=color)
            c.create_line(*self._xy(0,n),*self._xy(SIZE,n),fill=color)
            if n%400==0:
                x,y=self._xy(n,0); c.create_text(x,y+13,text=str(n),fill=QUIET,font=("Consolas",9))
                x,y=self._xy(0,n); c.create_text(x-7,y,text=str(n),fill=QUIET,font=("Consolas",9),anchor="e")
        for r in self.field.yellow:
            c.create_rectangle(*self._xy(r.x0,r.y1),*self._xy(r.x1,r.y0),fill="#dfcd83",outline="#e8d8a3")
        for name,r in self.field.stations.items():
            chosen=name==self.zone_var.get()
            fill="#2c7db6" if chosen else ("#244f85" if name.startswith("启停") else "#293343")
            c.create_rectangle(*self._xy(r.x0,r.y1),*self._xy(r.x1,r.y0),fill=fill,outline=CYAN if chosen else "#7a8ca4",width=2 if chosen else 1)
            x,y=self._xy((r.x0+r.x1)/2,(r.y0+r.y1)/2)
            if name=="二维码区": c.create_text(x,y-6,text=name,fill=INK,font=(FONT[0],8))
            elif not name.startswith("启停"): c.create_text(x,y,text=name,fill=INK,font=(FONT[0],8))
            else: c.create_text(x,y+length/25.0,text=name,fill=INK,font=(FONT[0],8))
        for r in self.field.obstacles:
            c.create_rectangle(*self._xy(r.x0,r.y1),*self._xy(r.x1,r.y0),fill="#ff785f",outline="#ffd0bf")
        c.create_text(a[0],a[1]-13,anchor="w",text="场地 2400 × 2400 mm  /  50 mm 网格",fill=QUIET,font=(FONT[0],9))
        c.create_text(b[0],a[1]-13,anchor="e",text="↑  Y / 0°",fill=CYAN,font=(FONT[0],9))
        if self.result:
            coords = [v for pose in self.result.grid_path for v in self._xy(pose.x, pose.y)]
            c.create_line(*coords, fill="#718096", width=1, dash=(5, 4))
            self._draw_route()
        start=self.field.start(self.start_zone)
        self._draw_vehicle(start,draft=True,tag="start")
        self._draw_goal_markers()
        self.static_dirty=False

    def _draw_vehicle(self,p,draft=False,tag="live"):
        c=self.canvas;theta=radians(p.yaw);a,b=-sin(theta),cos(theta)
        corners=[v for x,y in ((HALF,HALF),(-HALF,HALF),(-HALF,-HALF),(HALF,-HALF))
                 for v in self._xy(p.x+a*x-b*y,p.y+b*x+a*y)]
        color="#a5adc1" if draft else CYAN
        c.create_polygon(*corners,fill="" if draft else "#0e5a63",outline=color,width=2,dash=(5,3) if draft else (),tags=tag)
        c.create_line(*self._xy(p.x,p.y),*self._xy(p.x+a*120,p.y+b*120),fill=color,
                      width=2,arrow="last",arrowshape=(8,10,3),tags=tag)

    def _simulate(self):
        if self.demo_start is None or not self.result: return
        elapsed=monotonic()-self.demo_start
        for a,b in zip(self.result.points,self.result.points[1:]):
            distance=hypot(b.pose.x-a.pose.x,b.pose.y-a.pose.y)
            span=max(.12,distance/max(b.speed,10)*.26)
            if elapsed<=span:
                self.demo_pose=lerp(a.pose,b.pose,elapsed/span)
                return
            elapsed-=span
        self.demo_pose=self.result.points[-1].pose;self.demo_start=None

    def _tick(self):
        self._serial_events()
        if self.closing and (not self.link or monotonic()>=self.close_at):
            self.pool.shutdown(wait=False,cancel_futures=True);self.root.destroy();return
        if self.future and self.future.done():
            job=self.future;self.future=None
            try:
                planned = job.result()
                if isinstance(planned, CompetitionRoute):
                    self.result, self.checkpoints = planned.route, planned.checkpoints
                else:
                    self.result = planned
                r=self.result
                self.plan_text=f"{len(r.points)} 点 · {r.distance/1000:.2f} m · 圆角 {r.rounded} / 停转 {r.pivots}"
                if self.checkpoints:
                    self.note = "初赛路线已生成。悬停到站编号可突出对应路段。"
                else:
                    self.note = f"TEB 优化 {r.optimized} 个圆角，已检查 300 mm 车身的扫掠范围。"
            except Exception as e: self.plan_text="规划失败"; self.note=str(e)
            self._needs_map()
        self._simulate()
        if self.static_dirty:self._draw_static()
        c=self.canvas;c.delete("live")
        s=self.report
        fresh=bool(s and monotonic()-self.last_telemetry<0.6)
        if fresh and s.pose_valid:
            live=Pose(s.x,s.y,s.yaw)
        else:
            live=self.demo_pose if self.demo else None
        if live:
            if not self.trace or hypot(live.x-self.trace[-1].x,live.y-self.trace[-1].y)>2:
                self.trace.append(live)
            if len(self.trace)>1:
                c.create_line(*[v for p in self.trace for v in self._xy(p.x,p.y)],fill=ORANGE,width=2,tags="live")
            self._draw_vehicle(live)
        self.link_label.configure(text="离线演示" if self.demo else ("S2 已连接" if fresh else "等待 S2" if self.link else "离线规划"))
        self.plan_summary.configure(text=f"{self.plan_text}   |   最近下发 {self.transfer}")
        self.pose_label.configure(text=f"X {live.x:7.1f}   Y {live.y:7.1f}   A {live.yaw:5.1f}°" if live else "X    —     Y    —     A    —")
        if fresh:
            ready="电机就绪" if s.motor_ready else "电机未就绪"
            stop="停机已确认" if s.stopped else "停机未确认"
            state=(w.STATE_TEXT[s.state] if 0<=s.state<len(w.STATE_TEXT) else str(s.state))
            self.state_label.configure(text=f"{state} {s.index}/{s.count} · {ready}　{stop}" + (f"\n{w.error_text(s.error)}" if s.error else "") + (" · 急停" if s.estop else ""))
        else: self.state_label.configure(text="模拟位姿" if self.demo else "状态离线 / 等待新版 S2")
        self.rpm_label.configure(text="四轮 rpm："+(" / ".join("—" if v is None else f"{v:.1f}" for v in self.rpm) if self.rpm and fresh else "—"))
        self.log_label.configure(text=self.note)
        edit=self._editable()
        for b in (self.plan_button,self.competition_button,self.task_entry,self.return_button,self.clear_button,self.undo_button):
            b.configure(state="normal" if edit else "disabled")
        self.checkpoint_button.configure(state="normal" if self.checkpoints else "disabled")
        for b in (self.zone_box,self.goal_box): b.configure(state="readonly" if edit else "disabled")
        idle=bool(fresh and not self.busy and s.state!=w.RUNNING and s.stopped and not s.estop)
        self.align_button.configure(state="normal" if idle and s.ops_ready else "disabled")
        aligned=bool(fresh and s.pose_valid and self.aligned_layout==self.start_zone)
        self.upload_button.configure(state="normal" if idle and aligned and self.result and not self.future else "disabled")
        begin=bool(idle and s.state==w.READY and s.identifier==self.uploaded and aligned and s.motor_ready)
        self.start_button.configure(state="normal" if begin or (self.demo and self.result and self.demo_start is None) else "disabled",
                                    text="播放模拟" if self.demo else "开始执行")
        self.stop_button.configure(state="normal" if self.link or self.demo else "disabled")
        self.estop_button.configure(state="normal" if self.link else "disabled")
        self.reset_button.configure(state="normal" if idle and self.link else "disabled")
        self.connect_button.configure(text="断开串口" if self.link else "连接串口",state="disabled" if self.demo or self.busy=="closing" else "normal")
        self.root.after(55,self._tick)
