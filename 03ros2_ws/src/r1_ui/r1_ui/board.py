"""Logical 1024 × 600 court and two-line task board. All digit ink is vector."""

from __future__ import annotations
from functools import lru_cache
import math
from r1_vision.task_code import parse_task_code, COLOR_NAMES

W, H = 1024, 600
INK = 134
BG = "#101928"
PANEL = "#1a293e"
SUB = "#afbed0"
TEXT = "#f3f6fb"
TEAL = "#59e1c0"
COLORS = ("#000000", "#ff514f", "#ffdb47", "#5eabff", "#4be697", "#080a0e", "#ffffff")
STAGES = {
    "QR_SCAN": "扫码区",
    "RAW_PICK_1": "转盘取料 1",
    "RAW_PICK_2": "转盘取料 2",
    "ROUGH_1": "粗加工 1",
    "ROUGH_2": "粗加工 2",
    "STORAGE_1": "暂存区 1",
    "STORAGE_2": "暂存码垛 2",
    "RETURN_TO_START": "返回启停区",
}


def ink_mm(width=1024, height=600, diagonal_in=5.0):
    ppi = math.hypot(width, height) / diagonal_in
    return INK * min(width / W, height / H) * 25.4 / ppi


@lru_cache(maxsize=6)
def glyph(digit):
    """Stroke endpoints use inclusive ink height, independent of font metrics."""
    if digit == 1:
        return [
            [
                (17, 25),
                (43, 0),
                (61, 0),
                (61, 116),
                (81, 116),
                (81, 134),
                (16, 134),
                (16, 116),
                (40, 116),
                (40, 29),
                (27, 41),
            ]
        ]
    segments = {2: "abged", 3: "abgcd", 4: "fgbc", 5: "afgcd", 6: "afgecd"}[digit]

    def bar(y):
        return [(4, y + 5), (10, y), (74, y), (80, y + 5), (68, y + 18), (16, y + 18)]

    def side(x, y):
        return [(x + 9, y), (x + 18, y + 9), (x + 18, y + 46), (x + 9, y + 55), (x, y + 46), (x, y + 9)]

    shapes = {
        "a": bar(0),
        "g": bar(58),
        "d": bar(116),
        "f": side(0, 7),
        "b": side(66, 7),
        "c": side(66, 72),
        "e": side(0, 72),
    }
    if digit == 4:  # Both upright endpoints count toward the ink specification.
        shapes["f"] = [(0, 0), (18, 0), (18, 53), (9, 62), (0, 53)]
        shapes["b"] = [(66, 0), (84, 0), (84, 53), (75, 62), (66, 53)]
        shapes["c"] = [(66, 81), (75, 72), (84, 81), (84, 134), (66, 134)]
    return [shapes[s] for s in segments]


def digit_row(task, batch):
    group = task.batch1 if batch == 1 else task.batch2
    return [
        (x, y, num, cid)
        for column, col in enumerate((group.colors, group.rough_rings))
        for i, (num, cid) in enumerate(zip(col, group.colors))
        for x, y in [(97 + column * 467 + i * 129, 88 + (batch - 1) * 164)]
    ]


class Board:
    def __init__(self):
        self.run = -1
        self.rev = -1
        self.task = None
        self.page = "route"
        self.data = {}
        self.connected = False
        self.buttons = []
        self.note = ""

    def update(self, data):
        state = data.get("mission") or {}
        run = int(state.get("run_id", -1))
        if run < 0 or run < self.run:
            return
        self.data.update(data)
        self.connected = data.get("connected", True)
        if run > self.run:
            self.run, self.rev = run, -1
            self.page = "route"
            self.task = None
            self.note = ""
        qr = data.get("qr") or {}
        if (
            qr.get("run_id") != self.run
            or not qr.get("confirmed")
            or qr.get("revision", 0) <= self.rev
            or (qr.get("manual") and state.get("running"))
        ):
            return
        try:
            task = parse_task_code(qr.get("text"))
        except ValueError:
            return
        self.task = task
        self.page = "code"
        self.rev = qr.get("revision", 0)

    def visible(self):
        """Fields which produce pixels. Telemetry heartbeats need no redraw."""
        status = self.data.get("mission", {})
        key = (self.page, self.run, self.rev, self.connected, status.get("stage"), status.get("phase"))
        if self.page == "code":
            return key + (self.data.get("progress"),)
        return key + (
            self.note,
            self.data.get("route"),
            status.get("zone"),
            status.get("running"),
            status.get("speed_scale"),
            status.get("detail"),
            status.get("pose_valid"),
            status.get("x_mm"),
            status.get("y_mm"),
            status.get("yaw_rad"),
            round(status.get("elapsed_s", 0.0), 1),
        )

    def at(self, x, y):
        for action, l, t, w, h in self.buttons:
            if l <= x < l + w and t <= y < t + h:
                return action
        return None

    def button(self, g, name, title, x, y, w, h, *, color=PANEL, text=TEXT, size=19):
        g.box(x, y, w, h, 12, color)
        g.text(x + w / 2, y + h / 2, title, size, text, "center")
        self.buttons.append((name, x, y, w, h))

    def draw(self, g):
        self.buttons = []
        if self.page == "code" and self.task:
            self._code(g)
        else:
            g.box(0, 0, W, H, 0, BG)
            self._route(g)

    def code_panel(self, g):
        """Static backdrop and input regions. Contains no live code or progress."""
        g.box(0, 0, W, H, 0, BG)
        g.text(34, 33, "R1   /   任务码", 23, TEXT)
        self.button(g, "back", "返回路线图", 831, 10, 168, 48)
        for idx in range(2):
            y = 88 + idx * 164
            g.text(44, y + 67, "0" + str(idx + 1), 23, SUB, "center")
            for u in (501, 960) if not idx else (501,):
                g.box(u - 30, y + 59, 60, 16, 3, TEXT)
                g.box(u - 8, y + 37, 16, 60, 3, TEXT)
            x = 28 + idx * 490
            g.box(x, 411, 478, 103, 14, PANEL)
            g.text(x + 17, 437, "第 %d 批" % (idx + 1), 19, TEAL)
        g.box(30, 574, 704, 7, 3, PANEL)
        self.button(g, "stop", "急停", 817, 530, 177, 55, color="#b8303a", size=23)

    @staticmethod
    def numeral(g, x, y, num, cid):
        if cid == 5:
            g.box(x - 11, y - 8, 106, 150, 12, "#eceff4")
        for poly in glyph(num):
            g.polygon([(x + a, y + b) for a, b in poly], COLORS[cid])

    def _code(self, g):
        progress = self.data.get("progress") or {}
        state = self.data.get("mission", {})
        if progress.get("run_id") != self.run:
            progress = {}
        done = progress.get("completed", 0)
        cache = getattr(g, "tiles", None)
        if cache is None:
            self.code_panel(g)
        else:
            cache.panel(g, self.buttons)
        g.text(230, 34, "第 %02d 局" % self.run, 19, SUB)
        g.text(384, 34, STAGES.get(state.get("stage"), state.get("phase", "待机")), 19, TEAL)
        for idx, b in enumerate((self.task.batch1, self.task.batch2)):
            for x, top, num, cid in digit_row(self.task, idx + 1):
                if cache is None:
                    self.numeral(g, x, top, num, cid)
                else:
                    cache.numeral(g, x, top, num, cid)
            x = 28 + idx * 490
            g.text(x + 111, 437, "   ".join(COLOR_NAMES[i] for i in b.colors), 19, TEXT)
            ring = lambda seq: "  ".join(map(str, seq))
            g.text(x + 17, 480, "加工  " + ring(b.rough_rings), 21, TEXT)
            g.text(x + 246, 480, ("码垛" if idx else "暂存") + "  " + ring(b.storage_rings), 21, TEXT)
        g.text(
            30,
            550,
            progress.get("operation", "等待抓取") if self.connected else "状态连接中断",
            21,
            TEXT,
        )
        g.text(734, 550, "%02d / 24" % done, 20, TEAL, "right")
        if done:
            g.box(30, 574, 704 * min(24, done) / 24, 7, 3, TEAL)

    def _route(self, g):
        st = self.data.get("mission") or {}
        route = self.data.get("route") or {}
        zone = st.get("zone", 1)
        running = st.get("running", False)
        g.text(27, 34, "R1    /    赛场", 24, TEXT)
        g.text(506, 35, "2400 × 2400 mm", 15, SUB, "right")
        g.box(24, 68, 484, 484, 13, "#f2f5f8")
        pt = lambda x, y: (39 + x * 0.189, 537 - y * 0.189)
        for j in range(9):
            g.line([pt(0, 300 * j), pt(2400, 300 * j)], 1, "#dce3e9")
            g.line([pt(300 * j, 0), pt(300 * j, 2400)], 1, "#dce3e9")
        for shape in route.get("solids", []):
            label, rect, r = shape
            x, y = pt(rect[0], rect[3])
            w, h = 0.189 * (rect[2] - rect[0]), 0.189 * (rect[3] - rect[1])
            color = "#55657b" if label.startswith("block") else "#9baaba"
            if label == "转盘":
                # The disk centre can lie outside the court. Clip its outline
                # at the border so it never extends onto the control area.
                arc = [
                    (
                        min(pt(2400, 0)[0], x + w / 2 + w / 2 * math.cos(j * math.tau / 80)),
                        y + h / 2 + h / 2 * math.sin(j * math.tau / 80),
                    )
                    for j in range(80)
                ]
                g.polygon(arc, color)
                for j, ch in enumerate("转盘"):
                    g.text(min(x - 13, 465), y + h / 2 - 10 + j * 20, ch, 16, BG, "center")
            elif r:
                g.circle(x + w / 2, y + h / 2, r * 0.189, color)
            else:
                g.box(x, y, max(3, w), max(3, h), 3, color)
                if label == "storage":
                    g.text(x + w / 2, y + h / 2, "暂存区", 16, BG, "center")
                elif label == "rough":
                    for j, ch in enumerate("加工区"):
                        g.text(x + w / 2, y + h / 2 - 21 + j * 21, ch, 16, BG, "center")
                elif label == "二维码板":
                    g.text(x + w / 2, y - 16, "扫码区", 16, BG, "center")
        for i, x in ((1, 2100), (2, 0)):
            u, v = pt(x, 300)
            g.box(u, v, 56, 56, 4, "#93edce" if i == zone else "#c8d5de")
            occupied = st.get("pose_valid") and abs(st["x_mm"] - x - 150) < 235 and st["y_mm"] < 380
            occupied = occupied or (i == route.get("zone") and route.get("legs"))
            label = (u - 21 if i == 1 else u + 77) if occupied else u + 28
            g.text(label, v + 28, str(i).zfill(2), 19, BG, "center")
        # The two batches share the cross passage. Draw the current leg last.
        active = st.get("stage")
        legs = enumerate(route.get("legs", []))
        for j, leg in sorted(legs, key=lambda v: v[1]["stage"] == active):
            path = [pt(x, y) for x, y in leg["path"]]
            if len(path) > 1:
                g.line(path, 3.8 if leg["stage"] == active else 2.3, "#008a75" if j < 4 else "#3076ce")
                g.circle(*path[-1], 5, "#18467c")
        if st.get("pose_valid"):
            x, y = pt(st["x_mm"], st["y_mm"])
            a = st["yaw_rad"]
            points = [
                (x + d * math.cos(a) - b * math.sin(a), y - d * math.sin(a) - b * math.cos(a))
                for d, b in [(21, 0), (-12, 13), (-8, 0), (-12, -13)]
            ]
            g.polygon(points, "#e75231")
        g.text(30, 576, "橙色车位    绿色首批    蓝色次批及返程", 15, SUB)
        g.text(548, 44, "比赛控制", 28, TEXT)
        g.text(
            990,
            45,
            "已连接" if self.connected else "等待连接",
            18,
            TEAL if self.connected else SUB,
            "right",
        )
        g.text(549, 106, "选择启停区", 20, SUB)
        for i, x, title in ((1, 548, "01   右下"), (2, 778, "02   左下")):
            self.button(
                g,
                "zone" + str(i),
                title,
                x,
                135,
                214,
                72,
                color="#23546a" if zone == i else PANEL,
                text=TEAL if zone == i else TEXT,
                size=24,
            )
        g.box(548, 230, 444, 147, 15, PANEL)
        g.text(
            570,
            262,
            "第 %02d 局    /    %d%% 速度" % (max(0, self.run), round(100 * st.get("speed_scale", 1.0))),
            18,
            SUB,
        )
        g.text(570, 305, STAGES.get(st.get("stage"), st.get("phase", "待机")), 26, TEXT)
        g.text(970, 305, "%.1f s" % st.get("elapsed_s", 0), 23, TEAL, "right")
        g.text(570, 347, (self.note or st.get("detail", "请选择启停区"))[:24], 16, SUB)
        if self.task:
            self.button(g, "code", "显示任务码", 548, 392, 214, 58)
        else:
            self.button(g, "scan", "测试扫码", 548, 392, 214, 58)
        self.button(g, "stop", "急停", 778, 392, 214, 58, color="#b8303a", size=23)
        self.button(
            g,
            "start",
            "比赛进行中" if running else "开始实车",
            548,
            467,
            444,
            85,
            color=PANEL if running else TEAL,
            text=SUB if running else BG,
            size=30,
        )
        g.text(770, 576, "启动时自动清零 OPS 并核验旋转高度", 15, SUB, "center")
