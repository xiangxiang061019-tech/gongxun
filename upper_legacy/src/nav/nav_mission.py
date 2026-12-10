"""Preliminary-round stops and optional QR instructions for the S2 route."""
from dataclasses import dataclass, replace
from math import hypot
import re

from .nav_map import Pose
from .nav_plan import Node, Plan, plan


COLORS = ("红色", "黄色", "蓝色", "绿色", "黑色", "浅蓝")
# Vehicle heading indices (90-degree steps) that put each work area on the
# chassis' right side. 0=+Y, 1=-X, 2=-Y, 3=+X.
STATION_HEADINGS = {"二维码区前": 3, "原料区前": 0, "粗加工区前": 2, "暂存区前": 1}
QR_EXAMPLE = "156+123+516+231"


@dataclass(frozen=True, slots=True)
class Checkpoint:
    name: str
    pose: Pose
    instructions: str


@dataclass(frozen=True, slots=True)
class CompetitionRoute:
    route: Plan
    checkpoints: tuple[Checkpoint, ...]


def parse_task(text):
    text = text.strip().replace("＋", "+")
    if not re.fullmatch(r"[1-6]{3}\s*\+\s*[1-3]{3}\s*\+\s*[1-6]{3}\s*\+\s*[1-3]{3}", text):
        raise ValueError(f"任务码应是四组三位数，例如 {QR_EXAMPLE}。颜色编号为 1–6，圆环编号为 1–3。")
    colors1, rings1, colors2, rings2 = (part.strip() for part in text.split("+"))
    if len(set(colors1)) != 3 or set(colors2) != set(colors1):
        raise ValueError("第一批须为三种不同颜色，第二批须是同样三种颜色，顺序可不同。")
    if len(set(rings1)) != 3 or len(set(rings2)) != 3:
        raise ValueError("每批的三个粗加工圆环编号须各不相同。")
    return tuple(zip(colors1, rings1)), tuple(zip(colors2, rings2))


def _color(code):
    return COLORS[int(code)-1]


def plan_competition(field, zone, speed=350, task_code=""):
    """Plan one docking visit per work area and batch (three pieces on board)."""
    task = parse_task(task_code) if task_code.strip() else None
    checkpoints = []

    def visit(station, name, instructions):
        x, y = field.destinations[station]
        heading = (STATION_HEADINGS[station] + field.rotation) % 4
        checkpoints.append(Checkpoint(name, Pose(x, y, heading*90), instructions))

    visit("二维码区前", "扫描任务码", "读取并显示任务码，确定两批物料的取放顺序。")
    for batch in (1, 2):
        pick = "按任务码的颜色顺序逐个取料并装车。"
        rough = "按该批任务码放到指定圆环，再依序取回装车。"
        storage = "按第一批任务码将物料放到指定圆环。" if batch == 1 else "按第二批顺序叠到第一批的同色物料上。"
        if task:
            items = task[batch-1]
            pick = " → ".join(_color(color) for color, _ in items) + "，逐个装车。"
            rough = " → ".join(f"{_color(color)}放{ring}号环" for color, ring in items) + "，再依序取回装车。"
            if batch == 1:
                storage = " → ".join(f"{_color(color)}放{ring}号环" for color, ring in items) + "。"
            else:
                first_rings = dict(task[0])
                sequence = " → ".join(f"{_color(color)} {first_rings[color]}号环" for color, _ in items)
                storage = f"按 {sequence} 的顺序叠到第一批同色物料上。"
        visit("原料区前", f"第{batch}批 · 原料取料", pick)
        visit("粗加工区前", f"第{batch}批 · 粗加工", rough)
        visit("暂存区前", f"第{batch}批 · 暂存" if batch == 1 else "第2批 · 同色码垛", storage)

    start = field.start(zone)
    checkpoints.append(Checkpoint(f"返回启停区{zone}", start, "返回原启停区停车。"))
    for checkpoint in checkpoints:
        if not field.fits(checkpoint.pose):
            raise ValueError(f"{checkpoint.name}的停靠点被挡住，请核对现场障碍。")
    goals = tuple((p.pose.x, p.pose.y, round(p.pose.yaw/90) % 4) for p in checkpoints)
    # The S2 wire limit is 65 mm between samples. Use 60 mm on straight runs
    # to leave space for detours in the 512-point route without changing TEB sampling.
    route = plan(field, start, goals, speed, straight_step_mm=60.0, round_dock=True)
    adjusted = []
    for node in route.points:
        x, y = node.pose.x, node.pose.y
        speed = min(node.speed, 120) if len(adjusted) < 8 else node.speed
        adjusted.append(Node(Pose(x, y, node.pose.yaw), speed,
                             node.stop, node.dwell))
    # In an obstacle-detour route, a same-heading 90-degree dogleg cannot be
    # time-parameterized as one continuous leg safely: cut cornering can close
    # a narrow gap. End each detour leg at the corner instead.
    if field.obstacles:
        for i in range(1, len(adjusted) - 1):
            a, b = adjusted[i - 1].pose, adjusted[i].pose
            c = adjusted[i + 1].pose
            ax, ay = b.x - a.x, b.y - a.y
            bx, by = c.x - b.x, c.y - b.y
            if (hypot(ax, ay) > 1.0 and hypot(bx, by) > 1.0 and
                    abs(ax * bx + ay * by) < 1.0):
                adjusted[i] = replace(adjusted[i], stop=True, dwell=True)
    for a, b in zip(adjusted, adjusted[1:]):
        if not field.sweep(a.pose, b.pose):
            raise ValueError(
                "安全偏置后路径越界："
                f"({a.pose.x:.1f},{a.pose.y:.1f},{a.pose.yaw:.1f}°) -> "
                f"({b.pose.x:.1f},{b.pose.y:.1f},{b.pose.yaw:.1f}°)")
    route = replace(route, points=tuple(adjusted),
                    distance=sum(hypot(b.pose.x-a.pose.x, b.pose.y-a.pose.y)
                                 for a, b in zip(adjusted, adjusted[1:])))
    return CompetitionRoute(route, tuple(checkpoints))
