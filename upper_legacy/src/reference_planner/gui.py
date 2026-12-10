from __future__ import annotations

import json
from pathlib import Path
from datetime import datetime
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from math import cos, hypot, radians, sin

from .export import export_route
from .corners import execution_path, corner_poses, entry_rotation_poses
from types import SimpleNamespace
from .grid import build_blocked_grid, grid_to_world
from .mission import (
    MissionRouteResult,
    fixed_start_point_pose,
    fixed_zone_pose,
    plan_task_route,
)
from .model import PlannerMap, Rect
from .route_transfer import (
    ROUTE_ACK,
    ROUTE_BEGIN,
    ROUTE_CHUNK,
    ROUTE_COMMIT,
    ROUTE_NACK,
    ROUTE_STATUS,
    ROUTE_STATUS_START_POINT_OFFSET,
    encode_route_frames,
)
from .serial_transport import SerialTransport
from .status_diagnostics import NAV_FAULT_NAMES, format_route_diagnostics, format_trajectory_status
from .trajectory import (
    TebLiteConfig,
    generate_teb_lite_trajectory,
    smooth_corner_path,
)
from .trajectory_transfer import TRAJ_ACK, TRAJ_STATUS
from .planner_config import (
    GUI_CANVAS_SIZE,
    GUI_DEFAULT_BAUDRATE,
    GUI_DEFAULT_PORT,
    GUI_DEFAULT_ROUTE_ID,
    GUI_GRID_LABEL_STEP_MM,
    GUI_MAX_LOG_LINES,
    GUI_ROUTE_ARROW_LENGTH_PX,
    GUI_ROUTE_ARROW_SPACING_PX,
    GUI_TASK_ROUTE_COLORS,
    GUI_WINDOW_GEOMETRY,
    GUI_WINDOW_MIN_HEIGHT,
    GUI_WINDOW_MIN_WIDTH,
    SERIAL_ROUTE_COMMIT_TIMEOUT_S,
)
import time


class PathPlannerApp:
    """中文比赛地图规划界面；地图坐标原点位于左下角，单位为 mm。"""

    CANVAS_SIZE = GUI_CANVAS_SIZE
    GRID_LABEL_STEP_MM = GUI_GRID_LABEL_STEP_MM
    MAX_LOG_LINES = GUI_MAX_LOG_LINES
    ROUTE_ARROW_SPACING_PX = GUI_ROUTE_ARROW_SPACING_PX
    ROUTE_ARROW_LENGTH_PX = GUI_ROUTE_ARROW_LENGTH_PX
    TASK_ROUTE_COLORS = GUI_TASK_ROUTE_COLORS

    def __init__(self, root: tk.Tk, plan_map: PlannerMap):
        self.root = root
        self.plan_map = plan_map
        self.start_mm: tuple[float, float] | None = None
        self.goal_mm: tuple[float, float] | None = None
        self.last_result: MissionRouteResult | None = None
        self.last_task_result: MissionRouteResult | None = None
        self.transport: SerialTransport | None = None
        self._serial_log_history: list[str] = []  # 本次上位机运行的完整日志；清屏、显示裁剪和串口重连均不清除
        self.loaded_route_document: dict | None = None
        self.teb_committed_session_id: int | None = None
        self.teb_preview_path: list[tuple[float, float]] | None = None
        self.route_id_var = tk.StringVar(value=GUI_DEFAULT_ROUTE_ID)
        self.current_route_id: int | None = None
        self.pending_route_id: int | None = None  # 正在等待控制板提交确认的路线 ID；None 表示没有待确认下发
        self._route_upload_deadline = 0.0  # 本次路线发送完毕后的 ACK 截止时间，单位为 monotonic 秒
        self.mode = tk.StringVar(value="add")
        self.start_point_id: int | None = None
        self.start_point_var = tk.StringVar(value="等待下位机选择起点")
        self._next_status_request = 0.0
        self.port_var = tk.StringVar(value=GUI_DEFAULT_PORT)
        self.baud_var = tk.StringVar(value=str(GUI_DEFAULT_BAUDRATE))
        self.coordinate_var = tk.StringVar(value="坐标：x=0 mm，y=0 mm")
        self.status_var = tk.StringVar(value="请选择起点")
        self.dragging_mode: str | None = None
        self.dragging_station: str | None = None
        self.dragging_obstacle_mm: tuple[float, float] | None = None

        root.title("物流小车比赛地图路径规划")
        root.geometry(GUI_WINDOW_GEOMETRY)
        root.minsize(GUI_WINDOW_MIN_WIDTH, GUI_WINDOW_MIN_HEIGHT)
        self._build_widgets()
        self._draw_map()

    def _build_widgets(self) -> None:
        toolbar = ttk.Frame(self.root, padding=8)
        toolbar.pack(side=tk.TOP, fill=tk.X)
        ttk.Label(toolbar, text="操作模式：").pack(side=tk.LEFT)
        for label, value in (("设置障碍", "add"), ("删除障碍", "delete")):
            ttk.Radiobutton(toolbar, text=label, value=value, variable=self.mode).pack(
                side=tk.LEFT, padx=3
            )
        ttk.Button(toolbar, text="清空障碍", command=self._clear_closures).pack(side=tk.LEFT, padx=3)
        ttk.Button(toolbar, text="导出路线 JSON", command=self._export).pack(side=tk.LEFT, padx=3)

        serial = ttk.LabelFrame(self.root, text="USART1 串口路线下发（不发送速度控制）", padding=5)
        serial.pack(side=tk.TOP, fill=tk.X, padx=8)
        ttk.Label(serial, text="端口").pack(side=tk.LEFT)
        ttk.Entry(serial, textvariable=self.port_var, width=9).pack(side=tk.LEFT, padx=3)
        ttk.Label(serial, text="波特率").pack(side=tk.LEFT)
        ttk.Entry(serial, textvariable=self.baud_var, width=9).pack(side=tk.LEFT, padx=3)
        ttk.Button(serial, text="连接", command=self._connect_serial).pack(side=tk.LEFT, padx=3)
        ttk.Button(serial, text="断开", command=self._disconnect_serial).pack(side=tk.LEFT, padx=3)
        ttk.Label(serial, text="路线ID").pack(side=tk.LEFT, padx=(12, 2))
        ttk.Entry(serial, textvariable=self.route_id_var, width=6).pack(side=tk.LEFT, padx=2)
        ttk.Button(serial, text="导入路线JSON", command=self._import_route_json).pack(side=tk.LEFT, padx=3)
        ttk.Button(serial, text="发送TEB轨迹", command=self._send_teb_to_car).pack(side=tk.LEFT, padx=3)
        ttk.Button(serial, text="启动TEB轨迹", command=self._start_teb_on_car).pack(side=tk.LEFT, padx=3)
        ttk.Button(serial, text="查询状态", command=self._request_route_status).pack(side=tk.LEFT, padx=3)

        mission = ttk.LabelFrame(self.root, text="二维码任务路线", padding=5)
        mission.pack(side=tk.TOP, fill=tk.X, padx=8, pady=(0, 2))
        ttk.Button(mission, text="生成并下发路线", command=self._plan_and_send_route).pack(side=tk.LEFT, padx=3)
        ttk.Label(mission, text="导入 JSON 后点击此按钮下发；二维码由下位机相机识别").pack(
            side=tk.LEFT, padx=10,
        )

        body = ttk.Frame(self.root, padding=(8, 4, 8, 8))
        body.pack(fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(
            body, width=self.CANVAS_SIZE, height=self.CANVAS_SIZE,
            background="#f7f8fa", highlightthickness=1, highlightbackground="#777",
        )
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=False)
        self.canvas.bind("<ButtonPress-1>", self._on_canvas_press)
        self.canvas.bind("<B1-Motion>", self._on_canvas_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_canvas_release)
        self.canvas.bind("<Motion>", self._on_canvas_motion)

        side = ttk.Frame(body, padding=(14, 4, 4, 4))
        side.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        ttk.Label(side, text="地图信息", font=("Microsoft YaHei", 11, "bold")).pack(anchor=tk.W)
        ttk.Label(
            side,
            text=(
                f"场地尺寸：{self.plan_map.config.width_mm} × {self.plan_map.config.height_mm} mm\n"
                f"中央通道：{self.plan_map.config.channel_width_mm} mm\n"
                f"底盘：长{self.plan_map.config.robot_length_mm} × 宽{self.plan_map.config.robot_width_mm} mm\n"
                f"安全余量：{self.plan_map.config.safety_margin_mm} mm"
            ),
            justify=tk.LEFT,
        ).pack(anchor=tk.W, pady=(3, 8))
        ttk.Label(side, textvariable=self.coordinate_var).pack(anchor=tk.W)
        ttk.Label(side, textvariable=self.start_point_var).pack(anchor=tk.W)
        ttk.Label(side, textvariable=self.status_var, wraplength=330).pack(anchor=tk.W, pady=8)
        self.details = tk.Text(side, width=38, height=12, state=tk.DISABLED)
        self.details.pack(fill=tk.BOTH, expand=True)
        logs = ttk.LabelFrame(side, text=f"下位机日志（显示最近{self.MAX_LOG_LINES}行，保存全部）", padding=4)
        logs.pack(fill=tk.BOTH, expand=True, pady=(6, 0))
        log_buttons = ttk.Frame(logs)
        log_buttons.pack(fill=tk.X)
        ttk.Button(log_buttons, text="清空显示", command=self._clear_serial_log).pack(side=tk.LEFT)
        ttk.Button(log_buttons, text="保存日志", command=self._save_serial_log).pack(side=tk.LEFT, padx=4)
        log_body = ttk.Frame(logs)
        log_body.pack(fill=tk.BOTH, expand=True)
        self.log_text = tk.Text(log_body, width=38, height=10, state=tk.DISABLED, wrap=tk.WORD)
        scrollbar = ttk.Scrollbar(log_body, orient=tk.VERTICAL, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        ttk.Label(
            side,
            text=(
                "图例：黄色为固定禁行区，浅蓝为功能区域，灰色为通道，"
                "红色为临时封闭，蓝色为规划路线。坐标原点在左下角。"
            ),
            wraplength=330,
            justify=tk.LEFT,
        ).pack(anchor=tk.W, pady=8)

    def _world_to_canvas(self, point_mm: tuple[float, float]) -> tuple[float, float]:
        scale = self.CANVAS_SIZE / self.plan_map.config.width_mm
        return point_mm[0] * scale, self.CANVAS_SIZE - point_mm[1] * scale

    def _canvas_to_world(self, event: tk.Event) -> tuple[float, float]:
        scale = self.CANVAS_SIZE / self.plan_map.config.width_mm
        x_mm = max(0.0, min(self.plan_map.config.width_mm, event.x / scale))
        y_mm = max(0.0, min(self.plan_map.config.height_mm,
                             (self.CANVAS_SIZE - event.y) / scale))
        return x_mm, y_mm

    def _station_color(self, name: str) -> tuple[str, str]:
        if name.startswith("启停区"):
            return "#3157c9", "#18347f"
        if name == "二维码区":
            return "#d9f0d2", "#4c8b45"
        if name == "原料区":
            return "#dcecff", "#3977b8"
        if name == "粗加工区":
            return "#f2dfb0", "#a47d27"
        return "#e6eaf0", "#657080"

    def _draw_map(self) -> None:
        self.canvas.delete("all")
        for channel in self.plan_map.channels:
            self._draw_rect(channel.rect.x_min_mm, channel.rect.y_min_mm,
                            channel.rect.x_max_mm, channel.rect.y_max_mm,
                            fill="#edf0f4", outline="#d3d8df", tags="channel")

        if self.last_result and self.last_result.success:
            blocked = build_blocked_grid(self.plan_map)
            for point in blocked:
                world = grid_to_world(self.plan_map, point)
                half = self.plan_map.config.grid_mm / 2.0
                self._draw_rect(world[0] - half, world[1] - half,
                                world[0] + half, world[1] + half,
                                fill="#f4b7b7", outline="", tags="inflated")

        for rect in self.plan_map.forbidden_rects:
            self._draw_rect(rect.x_min_mm, rect.y_min_mm, rect.x_max_mm, rect.y_max_mm,
                            fill="#fff0a8", outline="#b99d22", tags="forbidden")

        for name, rect in self.plan_map.station_regions.items():
            fill, outline = self._station_color(name)
            self._draw_rect(rect.x_min_mm, rect.y_min_mm, rect.x_max_mm, rect.y_max_mm,
                            fill=fill, outline=outline, tags="station")
            center = ((rect.x_min_mm + rect.x_max_mm) / 2,
                      (rect.y_min_mm + rect.y_max_mm) / 2)
            x, y = self._world_to_canvas(center)
            self.canvas.create_text(x, y - 18,
                                    text=self.plan_map.labels.get(name, name),
                                    fill="#172033", font=("Microsoft YaHei", 10, "bold"))
            self._draw_dimension_text(rect, x, y + 2)

        for name, region in self.plan_map.semicircle_regions.items():
            self._draw_semicircle(region, self.plan_map.labels.get(name, name))

        for name, centers in self.plan_map.ring_centers.items():
            for index, center in enumerate(centers, start=1):
                self._draw_ring(center, str(index), name)

        for closure in self.plan_map.closures:
            rect = closure.barrier
            self._draw_rect(rect.x_min_mm, rect.y_min_mm, rect.x_max_mm, rect.y_max_mm,
                            fill="#e34747", outline="#9d1717", tags="closure")
            x, y = self._world_to_canvas(closure.center_mm)
            self.canvas.create_text(x, y, text="封闭", fill="white",
                                    font=("Microsoft YaHei", 9, "bold"))

        dragging_obstacle_mm = getattr(self, "dragging_obstacle_mm", None)
        if dragging_obstacle_mm is not None:
            barrier = self.plan_map.obstacle_barrier_at(dragging_obstacle_mm)
            if barrier is not None:
                self._draw_rect(
                    barrier.x_min_mm, barrier.y_min_mm,
                    barrier.x_max_mm, barrier.y_max_mm,
                    fill="#f4b7b7", outline="#9d1717", tags="obstacle_preview",
                )

        self._draw_grid_and_axes()
        loaded_route = getattr(self, "loaded_route_document", None)
        if loaded_route is not None:
            waypoints = loaded_route.get("waypoints", [])
            loaded_points = [SimpleNamespace(
                point_mm=(float(p['x_mm']),float(p['y_mm'])), yaw_deg=float(p['yaw_deg']),
                flags=p.get('flags',()), motion=p.get('motion','REVERSE' if 'REVERSE' in p.get('flags',()) else 'FORWARD'),
                corner_radius_mm=p.get('corner_radius_mm',0),corner_sweep_deg=p.get('corner_sweep_deg',0))
                for p in waypoints]
            start_pose = loaded_route.get('start_pose',{})
            loaded_start = (start_pose.get('x_mm',waypoints[0]['x_mm']),
                            start_pose.get('y_mm',waypoints[0]['y_mm'])) if waypoints else (0,0)
            loaded_path = execution_path(loaded_points,loaded_start)
            if len(loaded_path) >= 2:
                self._draw_route_segment(
                    loaded_path, "#d97706",
                    route_tag="loaded_route",
                    arrow_tag="loaded_route_arrow",
                )
                self._draw_entry_rotations(loaded_points,loaded_start)
                teb_options = loaded_route.get("teb", {})
                if isinstance(teb_options, dict) and teb_options.get("smooth_corners", False):
                    try:
                        preview_path = smooth_corner_path(
                            loaded_path,
                            radius_mm=float(teb_options.get("corner_radius_mm", 200.0)),
                            samples_per_corner=int(teb_options.get("corner_samples", 8)),
                        )
                    except (TypeError, ValueError):
                        preview_path = []
                    if len(preview_path) >= 2:
                        self._draw_route_segment(
                            preview_path,
                            "#0f766e",
                            route_tag="teb_preview",
                            arrow_tag="teb_preview_arrow",
                        )
            for index, point_mm in enumerate([p.point_mm for p in loaded_points], start=1):
                x, y = self._world_to_canvas(point_mm)
                self.canvas.create_oval(
                    x - 5, y - 5, x + 5, y + 5,
                    fill="#fff7ed", outline="#d97706", width=2,
                    tags="loaded_waypoint",
                )
                self.canvas.create_text(
                    x + 8, y - 8, text=str(index), anchor=tk.SW,
                    fill="#b45309", font=("Microsoft YaHei", 8, "bold"),
                    tags="loaded_waypoint_label",
                )
        if self.last_result and self.last_result.success:
            if self.last_task_result is not None:
                self._draw_task_route(self.last_task_result)
                self._draw_execution_waypoints(self.last_task_result)
                self._draw_task_poses(self.last_task_result)
            else:
                for point in self.last_result.path_mm[1:-1]:
                    self._draw_robot(point, "#126bd1", "")
                self._draw_route_segment(
                    self.last_result.path_mm,
                    "#126bd1",
                    route_tag="route",
                    arrow_tag="route_arrow",
                )
        if self.start_mm is not None:
            self._draw_oriented_robot(
                self.start_mm,
                self._zone_yaw(self.start_mm),
                "#178546",
                "起点",
                "#d8f0df",
            )
        teb_preview_path = getattr(self, "teb_preview_path", None)
        if teb_preview_path is not None and len(teb_preview_path) >= 2:
            self._draw_route_segment(
                teb_preview_path,
                "#0f766e",
                route_tag="teb_preview",
                arrow_tag="teb_preview_arrow",
            )
        if self.goal_mm is not None:
            self._draw_oriented_robot(
                self.goal_mm,
                self._zone_yaw(self.goal_mm),
                "#7139a4",
                "终点",
                "#eadcf5",
            )

    def _draw_task_route(self, result: MissionRouteResult) -> None:
        """分色显示通道路线；有专用标志的航段按实际下发几何显示名义圆角。"""
        for index, leg in enumerate(result.legs):
            color = self.TASK_ROUTE_COLORS[index % len(self.TASK_ROUTE_COLORS)]
            stage_points = [p for p in result.execution_waypoints if p.stage_id == index+1]
            start = result.start_pose.point_mm if index == 0 else result.waypoints[index-1].point_mm
            path = execution_path(stage_points,start)
            self._draw_route_segment(
                path,
                color,
                route_tag="task_route",
                arrow_tag="task_arrow",
            )
            self._draw_entry_rotations(stage_points,start)

    def _draw_entry_rotations(self, points, start):
        """按实际下发起终点突出移动旋转，并画中间车头，避免误画为切线圆角。"""
        previous=start
        for p in points:
            if 'ENTRY_ROTATE' in p.flags:
                self._draw_route_segment([previous,p.point_mm],'#0891b2',
                    route_tag='entry_rotation',arrow_tag='entry_rotation_arrow')
                poses=entry_rotation_poses(previous,p.point_mm,p.yaw_deg,p.corner_sweep_deg)
                for fraction in (0.25,0.5,0.75):
                    xy,yaw=poses[round((len(poses)-1)*fraction)]
                    self._draw_oriented_robot(xy,yaw,'#0891b2','','',body_tag='task_robot_body',
                        heading_tag='entry_rotation_heading',heading_color='#0891b2')
            previous=p.point_mm

    def _draw_task_poses(self, result: MissionRouteResult) -> None:
        for index, waypoint in enumerate(result.waypoints, start=1):
            color = self.TASK_ROUTE_COLORS[(index - 1) % len(self.TASK_ROUTE_COLORS)]
            self._draw_oriented_robot(
                waypoint.point_mm,
                waypoint.yaw_deg,
                color,
                "",
                "",
                body_tag="task_robot_body",
                heading_tag="task_heading",
                heading_color="#111827",
            )
            x, y = self._world_to_canvas(waypoint.point_mm)
            self.canvas.create_text(
                x + 8,
                y - 8,
                text=f"{index:02d}  {waypoint.yaw_deg:.0f}°",
                anchor=tk.SW,
                fill=color,
                font=("Microsoft YaHei", 8, "bold"),
                tags="task_yaw",
            )

    def _draw_execution_waypoints(self, result: MissionRouteResult) -> None:
        for waypoint in result.execution_waypoints:
            x, y = self._world_to_canvas(waypoint.point_mm)
            color = self.TASK_ROUTE_COLORS[
                (waypoint.stage_id - 1) % len(self.TASK_ROUTE_COLORS)
            ]
            radius = 4.0 if "APPROACH" in waypoint.flags else 3.0
            self.canvas.create_oval(
                x - radius,
                y - radius,
                x + radius,
                y + radius,
                fill="white" if "PASS_THROUGH" in waypoint.flags else color,
                outline=color,
                width=2,
                tags="execution_waypoint",
            )

    def _draw_route_segment(
        self,
        path_mm: list[tuple[float, float]],
        color: str,
        *,
        route_tag: str,
        arrow_tag: str,
    ) -> None:
        points = [self._world_to_canvas(point) for point in path_mm]
        if len(points) < 2:
            return
        flattened = [value for point in points for value in point]
        self.canvas.create_line(
            *flattened,
            fill=color,
            width=4,
            capstyle=tk.ROUND,
            joinstyle=tk.ROUND,
            tags=route_tag,
        )

        segment_lengths: list[float] = []
        total_length = 0.0
        for start, end in zip(points, points[1:]):
            length = hypot(end[0] - start[0], end[1] - start[1])
            segment_lengths.append(length)
            total_length += length
        if total_length <= 1.0:
            return

        spacing = self.ROUTE_ARROW_SPACING_PX
        arrow_targets: list[float] = []
        target = spacing / 2.0
        while target < total_length - spacing / 3.0:
            arrow_targets.append(target)
            target += spacing
        if not arrow_targets:
            arrow_targets.append(total_length / 2.0)

        for distance_from_start in arrow_targets:
            remaining = distance_from_start
            for index, (start, end, segment_length) in enumerate(
                zip(points, points[1:], segment_lengths)
            ):
                if segment_length <= 0.0:
                    continue
                if remaining > segment_length:
                    remaining -= segment_length
                    continue

                ratio = remaining / segment_length
                center_x = start[0] + (end[0] - start[0]) * ratio
                center_y = start[1] + (end[1] - start[1]) * ratio
                direction_x = (end[0] - start[0]) / segment_length
                direction_y = (end[1] - start[1]) / segment_length
                half_length = min(self.ROUTE_ARROW_LENGTH_PX / 2.0, segment_length / 3.0)
                arrow_start = (
                    center_x - direction_x * half_length,
                    center_y - direction_y * half_length,
                )
                arrow_end = (
                    center_x + direction_x * half_length,
                    center_y + direction_y * half_length,
                )
                self.canvas.create_line(
                    arrow_start[0], arrow_start[1], arrow_end[0], arrow_end[1],
                    fill=color,
                    width=3,
                    arrow=tk.LAST,
                    arrowshape=(10, 12, 4),
                    tags=arrow_tag,
                )
                break

    def _draw_grid_and_axes(self) -> None:
        self.canvas.create_rectangle(0, 0, self.CANVAS_SIZE, self.CANVAS_SIZE,
                                     outline="#303642", width=2)
        for value in range(0, self.plan_map.config.width_mm + 1, self.GRID_LABEL_STEP_MM):
            x, _ = self._world_to_canvas((value, 0.0))
            _, y = self._world_to_canvas((0.0, value))
            self.canvas.create_line(x, 0, x, self.CANVAS_SIZE, fill="#dfe3e8")
            self.canvas.create_line(0, y, self.CANVAS_SIZE, y, fill="#dfe3e8")
            self.canvas.create_text(x + 3, self.CANVAS_SIZE - 13, text=str(value),
                                    anchor=tk.W, fill="#596273", font=("Arial", 8))
            self.canvas.create_text(4, y - 2, text=str(value), anchor=tk.SW,
                                    fill="#596273", font=("Arial", 8))
        self.canvas.create_text(self.CANVAS_SIZE - 8, self.CANVAS_SIZE - 10,
                                text="X / mm", anchor=tk.SE, fill="#303642")
        self.canvas.create_text(8, 8, text="Y / mm", anchor=tk.NW, fill="#303642")

    def _draw_dimension_text(self, rect: Rect, x: float, y: float) -> None:
        width = rect.x_max_mm - rect.x_min_mm
        height = rect.y_max_mm - rect.y_min_mm
        self.canvas.create_text(x, y, text=f"{width:.0f}×{height:.0f}",
                                fill="#4c5668", font=("Arial", 8))

    def _draw_ring(self, point_mm: tuple[float, float], label: str, station: str) -> None:
        x, y = self._world_to_canvas(point_mm)
        radius = max(7.0, self.CANVAS_SIZE * 18.0 / self.plan_map.config.width_mm)
        self.canvas.create_oval(x - radius, y - radius, x + radius, y + radius,
                                fill="#252a33", outline="#11151c", width=1,
                                tags=f"ring_{station}")
        self.canvas.create_oval(x - radius / 2, y - radius / 2,
                                x + radius / 2, y + radius / 2,
                                fill="#f8f8f8", outline="#c2c8d0", width=1)
        self.canvas.create_text(x, y, text=label, fill="#11151c",
                                font=("Arial", 10, "bold"), tags=f"ring_label_{station}")

    def _draw_semicircle(self, region, label: str) -> None:
        cx, cy = self._world_to_canvas(region.center_mm)
        radius = self.CANVAS_SIZE * region.radius_mm / self.plan_map.config.width_mm
        self.canvas.create_arc(
            cx - radius, cy - radius, cx + radius, cy + radius,
            start=90, extent=180, style=tk.PIESLICE,
            fill="#dcecff", outline="#3977b8", width=2, tags="semicircle",
        )
        self.canvas.create_text(
            cx - radius * 0.55, cy,
            text=f"{label}\nR={region.radius_mm:.0f} mm",
            fill="#172033", font=("Microsoft YaHei", 9, "bold"),
        )

    def _draw_rect(self, x_min: float, y_min: float, x_max: float, y_max: float,
                   fill: str, outline: str, tags: str) -> None:
        left, bottom = self._world_to_canvas((x_min, y_min))
        right, top = self._world_to_canvas((x_max, y_max))
        self.canvas.create_rectangle(left, top, right, bottom, fill=fill,
                                     outline=outline, tags=tags)

    def _zone_yaw(self, point_mm: tuple[float, float]) -> float:
        if self.plan_map.station_regions["启停区1"].contains(point_mm):
            return 180.0
        return 0.0

    def _draw_oriented_robot(
        self,
        point_mm: tuple[float, float],
        yaw_deg: float,
        color: str,
        label: str,
        fill: str,
        *,
        body_tag: str = "robot_body",
        heading_tag: str = "robot_heading",
        heading_color: str | None = None,
    ) -> None:
        yaw_rad = radians(yaw_deg)
        forward = (cos(yaw_rad), sin(yaw_rad))
        left = (-sin(yaw_rad), cos(yaw_rad))
        half_length = self.plan_map.config.robot_length_mm / 2.0
        half_width = self.plan_map.config.robot_width_mm / 2.0
        world_corners = [
            (
                point_mm[0] + forward[0] * length_sign * half_length
                + left[0] * width_sign * half_width,
                point_mm[1] + forward[1] * length_sign * half_length
                + left[1] * width_sign * half_width,
            )
            for length_sign, width_sign in ((1, 1), (1, -1), (-1, -1), (-1, 1))
        ]
        canvas_corners = [self._world_to_canvas(point) for point in world_corners]
        flattened = [value for point in canvas_corners for value in point]
        self.canvas.create_polygon(
            *flattened,
            fill=fill,
            outline=color,
            width=2,
            tags=body_tag,
        )

        center = self._world_to_canvas(point_mm)
        front = self._world_to_canvas((
            point_mm[0] + forward[0] * half_length,
            point_mm[1] + forward[1] * half_length,
        ))
        self.canvas.create_line(
            center[0], center[1], front[0], front[1],
            fill=heading_color or color,
            width=3,
            arrow=tk.LAST,
            arrowshape=(9, 11, 4),
            tags=heading_tag,
        )
        if label:
            self.canvas.create_text(
                center[0] + 10,
                center[1],
                text=f"{label}  {yaw_deg:.0f}°",
                anchor=tk.W,
                fill=color,
                font=("Microsoft YaHei", 9, "bold"),
            )

    def _draw_robot(self, point_mm: tuple[float, float], color: str, label: str) -> None:
        half_width = self.plan_map.config.robot_width_mm / 2.0
        half_length = self.plan_map.config.robot_length_mm / 2.0
        self._draw_rect(
            point_mm[0] - half_width,
            point_mm[1] - half_length,
            point_mm[0] + half_width,
            point_mm[1] + half_length,
            fill="#d8f0df" if label == "起点" else "#eadcf5" if label == "终点" else "",
            outline=color,
            tags="robot",
        )
        x, y = self._world_to_canvas(point_mm)
        if label:
            self.canvas.create_text(x + 10, y, text=label, anchor=tk.W,
                                    fill=color, font=("Microsoft YaHei", 9, "bold"))

    def _on_canvas_motion(self, event: tk.Event) -> None:
        point = self._canvas_to_world(event)
        self.coordinate_var.set(f"坐标：x={point[0]:.0f} mm，y={point[1]:.0f} mm")

    def _start_station_for_point(self, point: tuple[float, float]) -> str | None:
        for name in ("启停区1", "启停区2"):
            if self.plan_map.station_regions[name].contains(point):
                return name
        return None

    def _apply_start_point(self, start_point_id: int) -> None:
        pose = fixed_start_point_pose(self.plan_map, start_point_id)
        changed = self.start_point_id != start_point_id
        self.start_point_id = start_point_id
        self.start_mm = pose.point_mm
        self.goal_mm = pose.point_mm
        start_point_var = getattr(self, "start_point_var", None)
        if start_point_var is not None:
            start_point_var.set(
                f"下位机起点：起点{start_point_id}，坐标=({pose.point_mm[0]:.0f}, "
                f"{pose.point_mm[1]:.0f}) mm"
            )
        if changed:
            self.last_result = None
            self.last_task_result = None
            draw_map = getattr(self, "_draw_map", None)
            if draw_map is not None:
                draw_map()

    def _ensure_start_goal(self) -> bool:
        start_point_id = getattr(self, "start_point_id", None)
        if start_point_id in (1, 2):
            self._apply_start_point(start_point_id)
            return True
        # Keep programmatic/manual test callers compatible, but the GUI no
        # longer exposes controls for changing these values.
        if (getattr(self, "start_mm", None) is not None and
                getattr(self, "goal_mm", None) is not None):
            return True
        self.status_var.set("等待下位机按键选择起点1或起点2")
        return False

    def _update_dragged_robot(self, point: tuple[float, float]) -> None:
        if self.dragging_mode not in {"start", "goal"} or self.dragging_station is None:
            return
        center = self.plan_map.clamp_robot_center_to_station(point, self.dragging_station)
        if self.dragging_mode == "start":
            self.start_mm = center
            self.status_var.set(f"正在拖动起点（{self.dragging_station}）")
        else:
            self.goal_mm = center
            self.status_var.set(f"正在拖动终点（{self.dragging_station}）")
        self.last_result = None
        self.last_task_result = None
        self._draw_map()

    def _update_dragged_obstacle(self, point: tuple[float, float]) -> None:
        if self.dragging_mode != "obstacle":
            return
        if self.plan_map.is_allowed_obstacle_point(point):
            self.dragging_obstacle_mm = point
            self.status_var.set("正在拖动障碍，松开鼠标放置")
        else:
            self.status_var.set("当前位置不能放置障碍，保持上一个合法位置")
        self._draw_map()

    def _on_canvas_press(self, event: tk.Event) -> None:
        point = self._canvas_to_world(event)
        mode = self.mode.get()
        if mode == "start":
            station = self._start_station_for_point(point)
            if station is None:
                self.status_var.set("起点只能放在启停区1或启停区2内")
                return
            self.dragging_mode = mode
            self.dragging_station = station
            self._update_dragged_robot(point)
        elif mode == "goal":
            station = self._start_station_for_point(point)
            if station is None:
                self.status_var.set("终点只能放在启停区1或启停区2内")
                return
            self.dragging_mode = mode
            self.dragging_station = station
            self._update_dragged_robot(point)
        elif mode == "add":
            if not self.plan_map.is_allowed_obstacle_point(point):
                self.status_var.set("障碍不能放在黄色禁行区、功能区或其保护范围内")
                return
            self.dragging_mode = "obstacle"
            self.dragging_obstacle_mm = point
            self._update_dragged_obstacle(point)

    def _on_canvas_drag(self, event: tk.Event) -> None:
        point = self._canvas_to_world(event)
        if self.dragging_mode == "obstacle":
            self._update_dragged_obstacle(point)
        else:
            self._update_dragged_robot(point)

    def _on_canvas_release(self, event: tk.Event) -> None:
        point = self._canvas_to_world(event)
        if self.dragging_mode in {"start", "goal"}:
            self._update_dragged_robot(point)
            if self.dragging_station is not None:
                fixed = fixed_zone_pose(self.plan_map, self.dragging_station)
                if self.dragging_mode == "start":
                    self.start_mm = fixed.point_mm
                else:
                    self.goal_mm = fixed.point_mm
            if self.dragging_mode == "start":
                self.status_var.set(f"已固定起点：{self.dragging_station}右上角")
            else:
                self.status_var.set(f"已固定终点：{self.dragging_station}右上角")
            self.dragging_mode = None
            self.dragging_station = None
            return
        if self.dragging_mode == "obstacle":
            center = self.dragging_obstacle_mm
            self.dragging_mode = None
            self.dragging_obstacle_mm = None
            if center is not None and self.plan_map.add_channel_closure(center) is not None:
                self.status_var.set("已放置障碍")
            else:
                self.status_var.set("障碍放置失败")
            self._draw_map()
            return
        mode = self.mode.get()
        self.last_result = None
        self.last_task_result = None
        if mode == "add":
            closure = self.plan_map.add_channel_closure(point)
            self.status_var.set(
                f"已设置{closure.channel_id}区域障碍" if closure
                else "障碍不能放在黄色禁行区、功能区或其保护范围内"
            )
        elif mode == "delete":
            self.status_var.set("已删除附近的障碍" if self.plan_map.remove_closure_at(point)
                                else "附近没有障碍")
        self._draw_map()

    def _on_canvas_click(self, event: tk.Event) -> None:
        """Compatibility wrapper for callers that still invoke click directly."""
        self._on_canvas_press(event)
        self._on_canvas_release(event)

    def _plan_and_send_route(self) -> None:
        """按钮统一入口：生成任务路线后下发；已导入 JSON 时直接下发该路线。"""
        if self.pending_route_id is not None:
            self.status_var.set(f"路线{self.pending_route_id}正在等待控制板确认，请稍候")
            return
        if self.loaded_route_document is None:
            if not self._ensure_start_goal():
                return
            self._plan_task()
            if self.last_task_result is None or not self.last_task_result.success:
                return
        self._send_route_to_car()

    def _plan_task(self) -> None:
        if not self._ensure_start_goal():
            return
        try:
            result = plan_task_route(
                self.plan_map,
                self.start_mm,
                None,
                self.goal_mm,
            )
        except ValueError as exc:
            self.last_task_result = None
            self.last_result = None
            self.status_var.set(f"任务路线参数错误：{exc}")
            return

        self.last_task_result = result
        self.last_result = result
        self.loaded_route_document = None
        self.status_var.set(
            f"{result.reason}：总长度 {result.length_mm:.0f} mm，"
            f"任务阶段 {len(result.waypoints)} 个，"
            f"执行航点 {len(result.execution_waypoints)} 个"
            if result.success else result.reason
        )
        self.details.configure(state=tk.NORMAL)
        self.details.delete("1.0", tk.END)
        self.details.insert(tk.END, f"二维码来源：{result.task.normalized}\n")
        if not result.success:
            self.details.insert(tk.END, f"任务路线规划失败：{result.reason}\n")
        else:
            # 状态栏会被下发成功等消息覆盖；把本次策略及回退原因保留在路线详情。
            corner_mode = ("连续圆角" if "中心右弯启用" in result.reason
                           else "普通航点与原地转向")
            self.details.insert(tk.END, f"扫码后右弯：{corner_mode}\n规划结果：{result.reason}\n")
            count = sum('PIVOT_BR_CW' in p.flags for p in result.execution_waypoints)
            self.details.insert(tk.END, f"入口移动旋转：{sum('ENTRY_ROTATE' in p.flags for p in result.execution_waypoints)}处；正式默认到安全点后快速转向，完成工作航向再预备。\n")
            self.details.insert(tk.END, f"全程连续圆角：{count}处；半径和回退原因见规划结果。\n")
            self.details.insert(tk.END, "扫码：安全直达走浅斜线；受阻绕行用轴向行驶和可行圆角。前向斜线使用普通巡航，侧向主导横移仍停车后交接。\n")
        self.details.insert(
            tk.END,
            f"执行航点：{len(result.execution_waypoints)} 个（直线合并，保留拐角与靠近点）\n",
        )
        self.details.insert(tk.END, "任务阶段：\n")
        for index, waypoint in enumerate(result.waypoints, start=1):
            detail = waypoint.stage
            if waypoint.color_name:
                detail += f"（{waypoint.color_name}）"
            self.details.insert(
                tk.END,
                f"{index:02d}：{detail}，yaw={waypoint.yaw_deg:.0f}° → "
                f"({waypoint.point_mm[0]:.0f}, {waypoint.point_mm[1]:.0f})\n",
            )
        self.details.configure(state=tk.DISABLED)
        self._draw_map()

    def _clear_closures(self) -> None:
        self.plan_map.clear_closures()
        self.last_result = None
        self.last_task_result = None
        self.status_var.set("已清空所有临时封闭")
        self._draw_map()

    def _export(self) -> None:
        if self.last_result is None or not self.last_result.success:
            messagebox.showwarning("无法导出", "请先规划出一条可行路线")
            return
        path = filedialog.asksaveasfilename(
            title="导出规划路线", defaultextension=".json",
            filetypes=[("JSON 文件", "*.json"), ("所有文件", "*.*")],
        )
        if not path:
            return
        metadata = {
            "map_width_mm": self.plan_map.config.width_mm,
            "map_height_mm": self.plan_map.config.height_mm,
            "robot_width_mm": self.plan_map.config.robot_width_mm,
            "robot_length_mm": self.plan_map.config.robot_length_mm,
            "safety_margin_mm": self.plan_map.config.safety_margin_mm,
            "coordinate_origin": "左下角",
        }
        if self.last_task_result is not None:
            metadata.update({
                "task_code": self.last_task_result.task.normalized,
                "task_stages": [
                    {
                        "stage": waypoint.stage,
                        "batch": waypoint.batch,
                        "item_index": waypoint.item_index,
                        "color": waypoint.color,
                        "color_name": waypoint.color_name,
                        "ring": waypoint.ring,
                        "x_mm": round(waypoint.point_mm[0], 2),
                        "y_mm": round(waypoint.point_mm[1], 2),
                    }
                    for waypoint in self.last_task_result.waypoints
                ],
            })
        export_route(self.last_result, path, metadata)
        self.status_var.set(f"已导出：{path}")

    def _handle_serial_log(self, line: str) -> None:
        entry = f"[{datetime.now():%H:%M:%S}] {line}"
        # 导出历史独立于界面保留上限，保存时沿用接收时刻和原有顺序。
        self._serial_log_history.append(entry)
        follow_tail = self.log_text.yview()[1] >= 0.999
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, entry + "\n")
        line_count = int(self.log_text.index("end-1c").split(".")[0]) - 1
        if line_count > self.MAX_LOG_LINES:
            self.log_text.delete("1.0", f"{line_count - self.MAX_LOG_LINES + 1}.0")
        self.log_text.configure(state=tk.DISABLED)
        if follow_tail:
            self.log_text.see(tk.END)

    def _clear_serial_log(self) -> None:
        """只清空显示，保留本次会话的完整日志供后续导出。"""
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.delete("1.0", tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _save_serial_log(self) -> None:
        path = filedialog.asksaveasfilename(
            title="保存下位机日志", defaultextension=".txt",
            initialfile=f"car-log-{datetime.now():%Y%m%d-%H%M%S}.txt",
            filetypes=[("文本日志", "*.txt"), ("所有文件", "*.*")],
        )
        if not path:
            return
        try:
            Path(path).write_text("\n".join(self._serial_log_history), encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("保存日志失败", str(exc))

    def _connect_serial(self) -> None:
        self._finish_route_upload(False, "串口重新连接")
        try:
            self.transport = SerialTransport(self.port_var.get(), int(self.baud_var.get()))
            self.transport.set_frame_callback(self._handle_serial_frame)
            self.transport.set_log_callback(self._handle_serial_log)
            self.transport.open()
            self.teb_committed_session_id = None
            self.start_point_id = None
            self.start_mm = None
            self.goal_mm = None
            self.start_point_var.set("等待下位机选择起点")
            self._next_status_request = 0.0
            self.status_var.set("USART1串口已连接，可生成并下发路线")
            self.root.after(50, self._poll_serial)
        except (ValueError, RuntimeError, OSError) as exc:
            self.transport = None
            self.status_var.set(f"串口连接失败：{exc}")

    def _disconnect_serial(self) -> None:
        self._finish_route_upload(False, "串口连接已断开")
        if self.transport is not None:
            self.transport.close()
        self.transport = None
        self.teb_committed_session_id = None
        self.start_point_id = None
        self.start_mm = None
        self.goal_mm = None
        self.start_point_var.set("等待下位机选择起点")
        self.status_var.set("USART1串口已断开")

    def _route_id(self) -> int:
        try:
            route_id = int(self.route_id_var.get())
        except (TypeError, ValueError) as exc:
            raise ValueError("路线ID必须是0到65535之间的整数") from exc
        if not 0 <= route_id <= 0xFFFF:
            raise ValueError("路线ID必须是0到65535之间的整数")
        return route_id

    def _require_transport(self) -> SerialTransport:
        if self.transport is None or not self.transport.connected:
            raise RuntimeError("请先连接串口")
        return self.transport

    def _load_route_json(self, path: str | Path) -> dict:
        document = json.loads(Path(path).read_text(encoding="utf-8"))
        # Encoding validates schema/version and every execution waypoint.
        encode_route_frames(document, route_id=0)
        return document

    def _import_route_json(self) -> None:
        path = filedialog.askopenfilename(
            title="导入任务路线", filetypes=[("路线 JSON", "*.json"), ("所有文件", "*.*")]
        )
        if not path:
            return
        try:
            self.loaded_route_document = self._load_route_json(path)
        except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
            self.loaded_route_document = None
            messagebox.showerror("导入失败", f"路线JSON无效：{exc}")
            self.status_var.set("路线JSON导入失败")
            return
        count = len(self.loaded_route_document["waypoints"])
        self._draw_map()
        self.status_var.set(f"已导入路线JSON：{count}个执行点；点击“生成并下发路线”下发此路线")

    def _route_source(self):
        if self.loaded_route_document is not None:
            return self.loaded_route_document
        if self.last_task_result is not None and self.last_task_result.success:
            return self.last_task_result
        if self.last_task_result is not None:
            raise RuntimeError(f"任务路线规划失败：{self.last_task_result.reason}")
        raise RuntimeError("请先生成任务路线或导入有效的路线JSON")

    def _send_route_to_car(self) -> None:
        if getattr(self, "pending_route_id", None) is not None:
            self.status_var.set(f"路线{self.pending_route_id}正在等待控制板确认，请稍候")
            return
        try:
            transport = self._require_transport()
            # 先处理串口中已经缓存的旧确认及起点状态，再读取本次路线，
            # 避免旧回复确认新事务，或起点变化后仍发送失效的规划结果。
            poll = getattr(transport, "poll", None)
            if callable(poll):
                poll()
            if not self._ensure_start_goal() and self.loaded_route_document is None:
                return
            route_id = self._route_id()
            source = self._route_source()
            # ACK 等待在 GUI 轮询中完成，不阻塞等待。
            self.pending_route_id = route_id
            start_pose = None
            task_result = getattr(self, "last_task_result", None)
            start_mm = getattr(self, "start_mm", None)
            if task_result is not None:
                start_pose = task_result.start_pose
            elif start_mm is not None:
                station = self._start_station_for_point(start_mm)
                if station is not None:
                    start_pose = fixed_zone_pose(self.plan_map, station)
            if start_pose is not None:
                transport.send_pose_base(*start_pose.point_mm, start_pose.yaw_deg)
            transport.send_route(source, route_id=route_id)
        except (RuntimeError, ValueError, KeyError, TypeError, OSError) as exc:
            self.pending_route_id = None
            self._route_upload_deadline = 0.0
            self.status_var.set(f"路线下发失败：{exc}")
            self._handle_serial_log(f"ERR：路线下发失败：{exc}")
            return
        self.current_route_id = route_id
        self._route_upload_deadline = time.monotonic() + SERIAL_ROUTE_COMMIT_TIMEOUT_S
        self.status_var.set(f"路线{route_id}已发送，等待控制板确认；不会自动启动")

    def _finish_route_upload(self, success: bool, detail: str = "") -> None:
        """结束一次待确认下发并记录结果；success 仅用于匹配的 COMMIT 成功 ACK。"""
        route_id = getattr(self, "pending_route_id", None)
        if route_id is None:
            return
        self.pending_route_id = None
        self._route_upload_deadline = 0.0
        message = (f"OK：路线{route_id}下发成功" if success else
                   f"ERR：路线{route_id}下发失败：{detail}")
        self._handle_serial_log(message)
        self.status_var.set(message)

    def _send_teb_to_car(self) -> None:
        self.teb_committed_session_id = None
        try:
            teb_config = TebLiteConfig()
            if self.loaded_route_document is not None:
                waypoints = self.loaded_route_document.get("waypoints")
                if not isinstance(waypoints, list):
                    raise ValueError("导入路线缺少执行航点")
                teb_options = self.loaded_route_document.get("teb", {})
                if teb_options is None:
                    teb_options = {}
                if not isinstance(teb_options, dict):
                    raise ValueError("导入路线的 teb 配置无效")
                allowed_options = {
                    "node_count", "horizon_ms", "gradient_iterations", "max_speed_mm_s",
                    "smooth_corners", "corner_radius_mm", "corner_samples", "hold_heading",
                }
                unknown_options = set(teb_options) - allowed_options
                if unknown_options:
                    raise ValueError(
                        f"导入路线包含未知 TEB 参数：{sorted(unknown_options)}"
                    )
                teb_config = TebLiteConfig(
                    node_count=int(teb_options.get("node_count", teb_config.node_count)),
                    horizon_ms=int(teb_options.get("horizon_ms", teb_config.horizon_ms)),
                    gradient_iterations=int(teb_options.get(
                        "gradient_iterations", teb_config.gradient_iterations,
                    )),
                    max_speed_mm_s=float(teb_options.get(
                        "max_speed_mm_s", teb_config.max_speed_mm_s,
                    )),
                    smooth_corners=bool(teb_options.get(
                        "smooth_corners", teb_config.smooth_corners,
                    )),
                    corner_radius_mm=float(teb_options.get(
                        "corner_radius_mm", teb_config.corner_radius_mm,
                    )),
                    corner_samples=int(teb_options.get(
                        "corner_samples", teb_config.corner_samples,
                    )),
                    hold_heading=bool(teb_options.get(
                        "hold_heading", teb_config.hold_heading,
                    )),
                )
                path_mm = [
                    (float(waypoint["x_mm"]), float(waypoint["y_mm"]))
                    for waypoint in waypoints
                ]
                start_yaw_deg = float(waypoints[0].get("yaw_deg", 0.0))
                goal_yaw_deg = float(waypoints[-1].get("yaw_deg", start_yaw_deg))
            else:
                source_result = self.last_task_result or self.last_result
                if source_result is None or not source_result.success:
                    raise ValueError("请先规划一条可行路线或导入路线 JSON")
                path_mm = source_result.path_mm
                start_yaw_deg = (
                    source_result.start_pose.yaw_deg
                    if source_result.start_pose is not None else 0.0
                )
                goal_yaw_deg = (
                    source_result.goal_pose.yaw_deg
                    if source_result.goal_pose is not None else None
                )
            session_id = self._route_id() or 1
            samples = generate_teb_lite_trajectory(
                path_mm,
                start_yaw_deg=start_yaw_deg,
                goal_yaw_deg=goal_yaw_deg,
                config=teb_config,
                is_state_valid=self.plan_map.can_place_robot,
            )
            self._require_transport().send_trajectory(samples, session_id=session_id)
            self.teb_committed_session_id = session_id
            self.teb_preview_path = [(sample.x_mm, sample.y_mm) for sample in samples]
            if hasattr(self, "canvas"):
                self._draw_map()
        except (RuntimeError, ValueError, KeyError, TypeError, OSError) as exc:
            self.status_var.set(f"TEB轨迹下发失败：{exc}")
            return
        self.status_var.set(f"TEB轨迹会话{session_id}已发送，等待显式启动")

    def _start_teb_on_car(self) -> None:
        try:
            session_id = self._route_id() or 1
            if getattr(self, "teb_committed_session_id", None) != session_id:
                raise RuntimeError("TEB轨迹尚未收到0x3B成功ACK")
            self._require_transport().send_trajectory_start(session_id)
        except (RuntimeError, ValueError, OSError) as exc:
            self.status_var.set(f"TEB轨迹启动失败：{exc}")
            return
        self.status_var.set(f"已发送TEB轨迹会话{session_id}启动命令")

    def _start_route_on_car(self) -> None:
        self._send_route_control("启动", "send_route_start")

    def _request_route_status(self) -> None:
        self._send_route_control("查询状态", "request_route_status")
        try:
            transport = self._require_transport()
            request_trajectory_status = getattr(
                transport, "request_trajectory_status", None
            )
            if callable(request_trajectory_status):
                request_trajectory_status(self._route_id() or 1)
        except (RuntimeError, ValueError, OSError) as exc:
            self.status_var.set(f"TEB状态查询失败：{exc}")

    def _send_route_control(self, label: str, method_name: str) -> None:
        try:
            route_id = self._route_id()
            method = getattr(self._require_transport(), method_name)
            method(route_id)
        except (RuntimeError, ValueError, OSError) as exc:
            self.status_var.set(f"{label}失败：{exc}")
            return
        self.status_var.set(f"已发送路线{route_id}{label}命令")

    def _handle_serial_frame(self, frame) -> None:
        if frame.message_type == TRAJ_ACK and len(frame.payload) >= 4:
            command = frame.payload[0]
            status = frame.payload[1]
            session_id = int.from_bytes(frame.payload[2:4], "little")
            result = "成功" if status == 0 else f"失败(状态码{status})"
            self.status_var.set(
                f"控制板确认：TEB会话{session_id} 命令0x{command:02X} {result}"
            )
        elif frame.message_type == TRAJ_STATUS and len(frame.payload) >= 24:
            self.status_var.set(format_trajectory_status(frame.payload))
        elif frame.message_type in (ROUTE_ACK, ROUTE_NACK) and len(frame.payload) >= 4:
            command = frame.payload[0]
            status = frame.payload[1]
            route_id = int.from_bytes(frame.payload[2:4], "little")
            result = "成功" if status == 0 and frame.message_type == ROUTE_ACK else f"失败(状态码{status})"
            if command == ROUTE_COMMIT:
                result += {3: "：分块数量或航点数量不完整",
                           4: "：路线CRC不一致",
                           5: "：控制板无法装载路线"}.get(status, "")
            self.status_var.set(f"控制板确认：路线{route_id} 命令0x{command:02X} {result}")
            if (route_id == getattr(self, "pending_route_id", None) and
                    command in (ROUTE_BEGIN, ROUTE_CHUNK, ROUTE_COMMIT)):
                # BEGIN/CHUNK 成功只能表示收到了部分数据；只有控制板校验
                # 并装载路线后的 COMMIT 成功，才在返回日志中显示 OK。
                if status != 0 or frame.message_type == ROUTE_NACK:
                    self._finish_route_upload(False, f"命令0x{command:02X} {result}")
                elif command == ROUTE_COMMIT:
                    self._finish_route_upload(True)
        elif frame.message_type == ROUTE_STATUS and len(frame.payload) >= 6:
            start_point_id = frame.payload[ROUTE_STATUS_START_POINT_OFFSET]
            if start_point_id in (1, 2):
                self._apply_start_point(start_point_id)
            elif start_point_id == 0 and self.start_point_id is not None:
                self.start_point_id = None
                self.start_mm = None
                self.goal_mm = None
                self.start_point_var.set("等待下位机选择起点")
            names = ("空闲", "执行中", "已完成", "错误")
            state = frame.payload[0]
            state_name = names[state] if state < len(names) else f"未知({state})"
            message = (
                f"控制板状态：{state_name}，执行点{frame.payload[1]}/{frame.payload[2]}，"
                f"接收中={frame.payload[3]}，已提交={frame.payload[4]}"
            )
            if len(frame.payload) >= 17 and frame.payload[16]:
                x_mm = int.from_bytes(frame.payload[6:10], "little", signed=True)
                y_mm = int.from_bytes(frame.payload[10:14], "little", signed=True)
                yaw_deg = int.from_bytes(frame.payload[14:16], "little", signed=True) / 100.0
                message += f"；世界坐标 x={x_mm} mm，y={y_mm} mm，yaw={yaw_deg:.1f}°"
            if len(frame.payload) >= 19:
                fault_names = NAV_FAULT_NAMES
                fault = frame.payload[18]
                fault_name = fault_names[fault] if fault < len(fault_names) else f"未知({fault})"
                message += f"；当前导航状态={frame.payload[17]}，导航故障={fault_name}"
            message += format_route_diagnostics(frame.payload)
            self._show_route_status(message, frame.payload)

    def _show_route_status(self, message: str, payload: bytes) -> None:
        self.status_var.set(message)

    def _poll_serial(self) -> None:
        if self.transport is None:
            return
        now = time.monotonic()
        if now >= self._next_status_request:
            try:
                self.transport.request_route_status(self._route_id())
            except (RuntimeError, ValueError, OSError):
                pass
            self._next_status_request = now + 0.5
        try:
            self.transport.poll()
        except (RuntimeError, OSError) as exc:
            self._finish_route_upload(False, f"串口接收失败：{exc}")
            self.status_var.set(f"串口接收失败：{exc}")
            return
        if not self.transport.connected:
            self._finish_route_upload(False, "串口连接已断开")
            return
        if (getattr(self, "pending_route_id", None) is not None and
                time.monotonic() >= self._route_upload_deadline):
            self._finish_route_upload(False, "等待控制板提交确认超时")
        if self.transport.connected:
            self.root.after(50, self._poll_serial)
