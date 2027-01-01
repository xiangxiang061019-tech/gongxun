"""One GTK3 process. The Web ROS bridge forwards typed events over local SSE."""

from __future__ import annotations
from functools import lru_cache
import math
import os
import re
import signal
import subprocess
import threading

ORIGIN = "http://127.0.0.1"


class _Loopback:
    """Defer networking, TLS and board dependencies until after signal setup."""

    @staticmethod
    @lru_cache(maxsize=1)
    def client():
        from urllib.request import build_opener, ProxyHandler

        return build_opener(ProxyHandler({}))

    def open(self, request, **kwargs):
        return self.client().open(request, **kwargs)


HTTP = _Loopback()


def api(path, body=None):
    import json
    from urllib.error import HTTPError
    from urllib.request import Request

    data = json.dumps(body).encode() if body is not None else None
    req = Request(
        ORIGIN + "/api/" + path,
        data=data,
        headers={"Content-Type": "application/json", "X-R1-Client": "kiosk"},
    )
    try:
        with HTTP.open(req, timeout=18.0) as f:
            msg = json.load(f)
    except HTTPError as exc:
        with exc:
            try:
                error = json.load(exc)
            except (OSError, ValueError):
                error = None
        detail = error.get("message") if isinstance(error, dict) else None
        raise RuntimeError(detail or f"控制台请求失败（HTTP {exc.code}）") from exc
    if not msg.get("ok", True):
        raise RuntimeError(msg.get("message", "请求失败"))
    return msg


def messages(stream):
    import json

    for line in stream:
        if line.startswith(b"data:"):
            yield json.loads(line[5:])


@lru_cache(maxsize=48)
def rgb(color):
    return tuple(int(color[i : i + 2], 16) / 255.0 for i in (1, 3, 5))


class Painter:
    def __init__(self, ctx, tiles=None):
        self.ctx = ctx
        self.tiles = tiles

    def ink(self, color):
        self.ctx.set_source_rgb(*rgb(color))

    def box(self, x, y, w, h, r, color):
        ctx = self.ctx
        self.ink(color)
        r = min(r, w / 2, h / 2)
        if not r:
            ctx.rectangle(x, y, w, h)
        else:
            ctx.new_sub_path()
            for i, (a, b) in enumerate(
                ((x + w - r, y + r), (x + w - r, y + h - r), (x + r, y + h - r), (x + r, y + r))
            ):
                ctx.arc(a, b, r, (i - 1) * math.pi / 2, i * math.pi / 2)
            ctx.close_path()
        ctx.fill()

    def line(self, pts, width, color):
        self.ink(color)
        self.ctx.move_to(*pts[0])
        for p in pts[1:]:
            self.ctx.line_to(*p)
        self.ctx.set_line_width(width)
        self.ctx.stroke()

    def circle(self, x, y, r, color):
        self.ink(color)
        self.ctx.arc(x, y, r, 0, math.tau)
        self.ctx.fill()

    def polygon(self, pts, color):
        self.ink(color)
        self.ctx.move_to(*pts[0])
        for p in pts[1:]:
            self.ctx.line_to(*p)
        self.ctx.close_path()
        self.ctx.fill()

    def text(self, x, y, text, size, color, align="left"):
        self.ink(color)
        ctx = self.ctx
        ctx.select_font_face("Noto Sans CJK SC", 0, int(size >= 19))
        ctx.set_font_size(size)
        left, top, w, h, _, _ = ctx.text_extents(text)
        offset = {"left": 0, "center": w / 2, "right": w}[align]
        ctx.move_to(x - offset - left, y - top - h / 2)
        ctx.show_text(text)
        ctx.new_path()


class CodeTiles:
    """Cache only immutable artwork for a 1:1 display. Run state stays in Board."""

    def __init__(self, target):
        import cairo
        from .board import Board, W, H, BG

        def tile(w, h):
            area = target.create_similar(cairo.CONTENT_COLOR, w, h)
            return area, Painter(cairo.Context(area))

        blank = Board()
        self.background, brush = tile(W, H)
        blank.code_panel(brush)
        self.buttons = tuple(blank.buttons)
        self.glyphs = {}
        for color in range(1, 7):
            # Ring numbers are 1..3 and carry the paired item's color.
            for digit in sorted({1, 2, 3, color}):
                surface, brush = tile(106, 150)
                brush.box(0, 0, 106, 150, 0, BG)
                blank.numeral(brush, 11, 8, digit, color)
                self.glyphs[digit, color] = surface

    def panel(self, g, buttons):
        g.ctx.set_source_surface(self.background, 0, 0)
        g.ctx.paint()
        buttons.extend(self.buttons)

    def numeral(self, g, x, y, digit, color):
        ctx = g.ctx
        ctx.set_source_surface(self.glyphs[digit, color], x - 11, y - 8)
        ctx.rectangle(x - 11, y - 8, 106, 150)
        ctx.fill()


def arrange_displays():
    """Wait for X11 and keep the HDMI panel to the right of the DSI output."""
    if not os.environ.get("DISPLAY"):
        return False
    try:
        info = subprocess.run(
            ["xrandr", "--query"], capture_output=True, text=True, timeout=1.5, check=True
        ).stdout
    except FileNotFoundError:
        # A minimal single-panel system may have Xlib but no xrandr command.
        import ctypes

        try:
            x = ctypes.CDLL("libX11.so.6")
            x.XOpenDisplay.restype = ctypes.c_void_p
            display = x.XOpenDisplay(None)
            if display:
                x.XCloseDisplay(ctypes.c_void_p(display))
            return bool(display)
        except OSError:
            return False
    except (OSError, subprocess.SubprocessError):
        return False
    outputs = {}
    for line in info.splitlines():
        words = line.split()
        if len(words) >= 2 and words[1] == "connected":
            geo = re.search(r"(\d+)x(\d+)([+-]\d+)([+-]\d+)", line)
            outputs[words[0]] = tuple(map(int, geo.groups())) if geo else None
    if {"DSI-1", "HDMI-1"} <= outputs.keys():
        dsi, hdmi = outputs["DSI-1"], outputs["HDMI-1"]
        width = dsi[0] if dsi else 1024
        if not dsi or dsi[2:] != (0, 0) or hdmi != (1024, 600, width, 0):
            try:
                subprocess.run(
                    [
                        "xrandr",
                        "--output",
                        "DSI-1",
                        "--auto",
                        "--pos",
                        "0x0",
                        "--output",
                        "HDMI-1",
                        "--mode",
                        "1024x600",
                        "--pos",
                        f"{width}x0",
                    ],
                    capture_output=True,
                    timeout=1.5,
                    check=True,
                )
            except (OSError, subprocess.SubprocessError):
                return False
    return bool(outputs)


def choose_monitor(screen):
    options = []
    for n in range(screen.get_n_monitors()):
        name = screen.get_monitor_plug_name(n) or ""
        r = screen.get_monitor_geometry(n)
        options.append(
            (
                (
                    "HDMI" in name.upper(),
                    (r.width, r.height) == (1024, 600),
                    -abs(r.width - 1024) - abs(r.height - 600),
                ),
                n,
            )
        )
    return max(options)[1] if options else None


def main():
    halt = threading.Event()

    def stop(*_):
        halt.set()

    # Do not construct a Gtk.Window (or initialise GDK) before X is ready.
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    while not halt.is_set() and not arrange_displays():
        halt.wait(2.0)
    if halt.is_set():
        return

    import gi
    from .board import Board, W, H, ink_mm, TEXT

    gi.require_version("Gtk", "3.0")
    gi.require_version("Gdk", "3.0")
    from gi.repository import Gtk, Gdk, GLib

    while not halt.is_set():
        ready = Gtk.init_check()
        if isinstance(ready, tuple):
            ready = ready[0]
        screen = Gdk.Screen.get_default() if ready else None
        index = choose_monitor(screen) if screen else None
        if index is not None:
            break
        halt.wait(2.0)
        arrange_displays()
    else:
        return

    board = Board()
    window = Gtk.Window(title="R1 赛场")
    window.set_decorated(False)
    window.set_default_size(W, H)
    surface = Gtk.DrawingArea()
    window.add(surface)
    surface.add_events(Gdk.EventMask.BUTTON_PRESS_MASK)
    busy = threading.Lock()

    def viewport():
        w, h = surface.get_allocated_width(), surface.get_allocated_height()
        k = max(0.001, min(w / W, h / H))
        return (w - k * W) / 2, (h - k * H) / 2, k

    tiles = None

    def draw(_, ctx):
        nonlocal tiles
        x, y, k = viewport()
        if tiles is None:
            # Resolve CJK fallback, sizes and glyph paths offscreen on startup.
            # Never create a QR event or paint a sample code in the real window.
            import cairo

            cache = ctx.get_target().create_similar(cairo.CONTENT_COLOR, W, 100)
            font = Painter(cairo.Context(cache))
            tiles = CodeTiles(ctx.get_target())
            font.text(4, 82, "00 / 24", 20, TEXT)
            font.text(4, 16, "R1 / 任务码 0123456789 急停", 23, TEXT)
            font.text(4, 49, "红黄蓝绿黑白 第批局 扫码区 0123456789", 19, TEXT)
            font.text(
                4, 82, "加工 暂存 码垛 等待抓取 正在确认任务码 返回路线图 0123456789 /", 21, TEXT
            )
            cache.flush()
        if x or y:
            ctx.set_source_rgb(0.04, 0.07, 0.1)
            ctx.paint()
        ctx.translate(x, y)
        ctx.scale(k, k)
        board.draw(Painter(ctx, tiles if k == 1 else None))
        return False

    redraw = 0

    def route_frame():
        nonlocal redraw
        redraw = 0
        if board.page == "route":
            surface.queue_draw()
        return False

    def put(data):
        nonlocal redraw
        before = board.visible()
        page, run, online = board.page, board.run, board.connected
        if "mission" in data:
            board.update(data)
        elif "route" in data:
            if data["route"].get("route_revision") == board.data.get("mission", {}).get(
                "route_revision"
            ):
                board.data["route"] = data["route"]
        else:
            board.connected = False
        if before != board.visible():
            # Collapse route telemetry into a 20 Hz map. Page and run
            # transitions bypass this clock, as does a disconnected link.
            urgent = (
                board.page == "code"
                or board.page != page
                or board.run != run
                or board.connected != online
            )
            if urgent:
                if redraw:
                    GLib.source_remove(redraw)
                    redraw = 0
                surface.queue_draw()
            elif not redraw:
                redraw = GLib.timeout_add(50, route_frame)
        return False

    # SSE always carries a complete snapshot including the QR latch. Queue
    # one GTK callback and use the newest sample if rendering falls behind.
    pending = None
    updates = threading.Lock()

    def refresh():
        nonlocal pending
        with updates:
            row, pending = pending, None
        return put(row)

    def schedule(state):
        nonlocal pending
        with updates:
            queued = pending is not None
            pending = state
        if not queued:
            code = state.get("qr") or {}
            priority = (
                GLib.PRIORITY_HIGH
                if code.get("confirmed")
                and code.get("run_id") == (state.get("mission") or {}).get("run_id")
                else GLib.PRIORITY_HIGH_IDLE
            )
            GLib.idle_add(refresh, priority=priority)

    def notice(text):
        board.note = text
        surface.queue_draw()
        return False

    def command(path, body, urgent=False):
        if not urgent and not busy.acquire(False):
            return
        try:
            result = api(path, body)
            GLib.idle_add(notice, result.get("message", "请求已提交"))
        except Exception as e:
            GLib.idle_add(notice, str(e))
        finally:
            if not urgent:
                busy.release()

    def button(_, event):
        x, y, k = viewport()
        action = board.at((event.x - x) / k, (event.y - y) / k)
        if not action:
            return
        if action in ("back", "code"):
            board.page = "route" if action == "back" else action
            surface.queue_draw()
            return
        state = board.data.get("mission", {})
        if action != "stop" and (not board.connected or state.get("running")):
            return
        if action.startswith("zone"):
            path, body = (
                "zone",
                dict(zone=int(action[-1]), speed_scale=state.get("speed_scale", 1.0)),
            )
        else:
            path = {"start": "mission/start", "stop": "stop", "scan": "qr/scan"}[action]
            body = {"origin": "kiosk"}
            if action == "start":
                body.update({k: state[k] for k in ("zone", "speed_scale", "route_revision")})
        threading.Thread(target=command, args=(path, body, action == "stop"), daemon=True).start()

    def route():
        try:
            GLib.idle_add(put, api("route"))
        except Exception as e:
            GLib.idle_add(notice, str(e))

    def events():
        while not halt.is_set():
            revision = None
            try:
                with HTTP.open(ORIGIN + "/api/live?view=kiosk", timeout=3.0) as stream:
                    for state in messages(stream):
                        if halt.is_set():
                            return
                        schedule(state)
                        current = state.get("mission", {}).get("route_revision", "")
                        if current != revision:
                            revision = current
                            threading.Thread(target=route, daemon=True).start()
            except Exception:
                schedule({})
            halt.wait(0.5)

    window.connect("destroy", lambda *_: (halt.set(), Gtk.main_quit()))
    surface.connect("draw", draw)
    surface.connect("button-press-event", button)
    selected = None

    def show_panel(available=True):
        nonlocal selected
        if halt.is_set():
            return False
        index = choose_monitor(screen) if available else None
        if index is None:
            selected = None
            window.hide()
            return False
        r = screen.get_monitor_geometry(index)
        key = index, r.x, r.y, r.width, r.height
        if key != selected:
            selected = key
            window.fullscreen_on_monitor(screen, index)
            window.show_all()
            height = ink_mm(r.width, r.height, float(os.environ.get("R1_SCREEN_INCHES", "5")))
            print(f"HDMI {index}  {r.width}x{r.height}  理论墨迹 {height:.2f} mm", flush=True)
        return False

    def monitors():
        while not halt.wait(2.0):
            # Never run a blocking xrandr subprocess in the GTK paint loop.
            available = arrange_displays()
            if not halt.is_set():
                GLib.idle_add(show_panel, available)

    def shutdown(*_):
        halt.set()
        GLib.idle_add(Gtk.main_quit)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    if halt.is_set():
        return
    show_panel()
    threading.Thread(target=monitors, daemon=True, name="kiosk-monitors").start()
    threading.Thread(target=events, daemon=True, name="kiosk-sse").start()
    try:
        Gtk.main()
    finally:
        halt.set()


if __name__ == "__main__":
    main()
