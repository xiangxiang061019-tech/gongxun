"""Same-origin console. One long-lived stream delivers small snapshots to each display."""

from __future__ import annotations
from http.server import ThreadingHTTPServer
from pathlib import Path
import socket
import re
import threading
import time
from urllib.parse import urlsplit

from r1_base.local_api import Handler, rpc, connection, encode

PUBLIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/app.css": ("app.css", "text/css; charset=utf-8"),
    "/mark.svg": ("mark.svg", "image/svg+xml"),
}


class Feed:
    def __init__(self, monitor=None):
        self.monitor = monitor
        self.lock = threading.Condition()
        self.rows = {}
        self.count = 0
        self.last = 0

    def put(self, channel, row):
        key = "qr" if channel == "task_code" else channel
        with self.lock:
            if key == "mission":
                if row["run_id"] < self.rows.get("mission", {}).get("run_id", 0):
                    return
                now = time.monotonic_ns()
                interrupted = bool(self.last and now - self.last >= 450_000_000)
                self.last = now
            if key == "qr":
                current = self.rows.get("qr", {})
                if (row["run_id"], row["revision"]) < (
                    current.get("run_id", 0),
                    current.get("revision", 0),
                ):
                    return
            self.rows[key] = row
            if key in ("mission", "progress", "qr"):
                self.count += 1
                self.lock.notify_all()
            if key == "mission" and self.monitor:
                self.monitor(not interrupted, row)

    def snapshot(self, previous=-1):
        with self.lock:
            if self.count == previous:
                self.lock.wait_for(lambda: self.count != previous, 0.45)
            doc = self.rows.copy()
            now = time.monotonic_ns()
            doc["connected"] = bool(self.last and now - self.last < 450_000_000)
            doc["now_ns"] = now
            if self.monitor:
                self.monitor(doc["connected"], doc.get("mission", {}))
            return self.count, doc

    def validate_start(self, body):
        _, data = self.snapshot()
        mission = data.get("mission", {})
        if not mission or not data["connected"]:
            raise ConnectionError("未连接比赛节点")
        if mission.get("running"):
            raise RuntimeError("已有比赛正在执行")
        if not mission["route_revision"]:
            raise ValueError("请先修复场地并生成路线")
        if (
            body.get("zone") != mission["zone"]
            or body.get("route_revision") != mission["route_revision"]
            or not abs(body.get("speed_scale", -1.0) - mission["speed_scale"]) < 0.00001
        ):
            raise ValueError("路线已更新，请按最新预览发车")
        return {k: mission[k] for k in ("zone", "speed_scale", "route_revision")}


class Console(Handler):
    def do_GET(self):
        endpoint = urlsplit(self.path).path
        if endpoint in PUBLIC:
            blob, mime = self.server.assets[endpoint]
            self.headers_out(mime, len(blob))
            self.wfile.write(blob)
            return
        if endpoint == "/api/live":
            self.events()
            return
        if endpoint in ("/api/stream/main", "/api/stream/qr"):
            self.mjpeg(endpoint[4:])
            return
        try:
            if endpoint in ("/api/route", "/api/config", "/api/runs"):
                self.result(self.server.rpc(endpoint[4:]))
            elif re.fullmatch(r"/api/runs/[0-9]{1,21}/last\.jpg", endpoint):
                with self.server.connection(endpoint[4:], None, 4.0) as response:
                    if response.status != 200 or response.getheader("Content-Type") != "image/jpeg":
                        self.send_error(404)
                        return
                    jpeg = response.read(10 * 1024 * 1024 + 1)
                    if len(jpeg) > 10 * 1024 * 1024 or not jpeg.startswith(b"\xff\xd8"):
                        raise ValueError("诊断图像无效")
                    self.headers_out("image/jpeg", len(jpeg))
                    self.wfile.write(jpeg)
            elif endpoint == "/api/status":
                self.result(dict(ok=True, **self.server.bridge.feed.snapshot()[1]))
            else:
                self.send_error(404)
        except Exception as exc:
            self.error(exc)

    def events(self):
        kiosk = urlsplit(self.path).query == "view=kiosk"
        self.headers_out("text/event-stream; charset=utf-8")
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        index = -1
        try:
            while not self.server.halt.is_set():
                index, data = self.server.bridge.feed.snapshot(index)
                if kiosk:
                    data = {
                        k: data[k] for k in ("mission", "qr", "progress", "connected") if k in data
                    }
                self.wfile.write(b"data:" + encode(data) + b"\n\n")
                self.wfile.flush()
        except OSError:
            pass

    def mjpeg(self, endpoint):
        if not self.server.streams.acquire(False):
            self.send_error(429)
            return
        try:
            with self.server.connection(endpoint) as response:
                mime = response.getheader("Content-Type", "")
                if not mime.startswith("multipart/x-mixed-replace"):
                    self.send_error(503)
                    return
                self.headers_out(mime)
                while not self.server.halt.is_set():
                    data = response.read1(64 * 1024)
                    if not data:
                        break
                    self.wfile.write(data)
        except OSError:
            pass
        finally:
            self.server.streams.release()

    def do_POST(self):
        ns = time.monotonic_ns()
        try:
            raw = self.payload()
            client = self.headers.get("X-R1-Client")
            source = self.headers.get("Origin")
            if client not in ("web", "kiosk", "pd1") or (
                source is not None and source != "http://" + self.headers.get("Host", "")
            ):
                raise ValueError("仅接受本机和同源控制台操作")
            if client != "web" and self.client_address[0] != "127.0.0.1":
                raise ValueError("该入口仅限本机")
            body = self.body(raw)
            bridge = self.server.bridge
            if self.path == "/api/stop":
                result = self.server.rpc("/stop", {})
            elif self.path == "/api/route/preview" and client == "web":
                result = self.server.draft(body)
            elif self.path == "/api/zone":
                result = bridge.zone(body)
            elif self.path == "/api/mission/start":
                if client == "pd1":
                    ns = body.get("requested_ns", 0)
                args = bridge.feed.validate_start(body)
                result = bridge.start(dict(args, origin=client, requested_ns=ns))
            elif self.path in ("/api/command", "/api/qr/scan"):
                if self.path.endswith("scan"):
                    body = dict(op="qr_scan")
                result = self.server.rpc("/command", body)
            else:
                self.send_error(404)
                return
            self.result(result)
        except Exception as exc:
            self.error(exc)


class Web(ThreadingHTTPServer):
    request_queue_size = 48
    allow_reuse_address = True

    def __init__(self, bridge, address=("0.0.0.0", 80), *, request=rpc, media=connection):
        self.bridge = bridge
        self.rpc, self.connection = request, media
        self.streams = threading.BoundedSemaphore(8)
        self.preview_slot = threading.BoundedSemaphore(1)
        self.halt = threading.Event()
        folder = Path(__file__).with_name("static")
        self.assets = {
            path: ((folder / name).read_bytes(), mime) for path, (name, mime) in PUBLIC.items()
        }
        super().__init__(address, Console)

    def draft(self, body):
        """Read-only planning in the Web process. Never reserve or publish a course."""
        from r1_mission.route import preview

        if (
            set(body) != {"layout", "route_revision", "flyby_qr"}
            or type(body["flyby_qr"]) is not bool
        ):
            raise ValueError("草稿需要场地、路线版本及飞越开关")

        def context():
            _, data = self.bridge.feed.snapshot()
            m = data.get("mission", {})
            if not data["connected"] or not m or m.get("running", True):
                raise ValueError("仅在比赛节点空闲时试算")
            key = m["route_revision"]
            if body["route_revision"] != key or (key and key.endswith("-F") != body["flyby_qr"]):
                raise ValueError("路线已经更新，请重新载入场地")
            # Recovery uses the same defaults as Supervisor.layout().
            return (m["zone"] if key else 1, m["speed_scale"] if key else 1.0, m["run_id"])

        if not self.preview_slot.acquire(False):
            raise ValueError("另一台终端正在试算，稍后再试")
        try:
            zone, speed, run_id = context()
            start = time.monotonic()
            doc = preview(body["layout"], zone, speed, flyby_qr=body["flyby_qr"]).document
            elapsed = (time.monotonic() - start) * 1000
            if (zone, speed, run_id) != context():
                raise ValueError("比赛状态已变化，请重新试算")
            draft = {k: doc[k] for k in ("legs", "points", "flyby", "qr_fallback", "solids")}
            return dict(ok=True, preview=draft, plan_ms=round(elapsed, 2))
        finally:
            self.preview_slot.release()

    def serve(self):
        worker = threading.Thread(target=self.serve_forever, name="r1-web", daemon=True)
        worker.start()

    def close(self):
        self.halt.set()
        self.shutdown()
        self.server_close()
