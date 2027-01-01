"""Private workstation RPC. Motion start never uses this local maintenance channel."""

from __future__ import annotations
from contextlib import contextmanager
from dataclasses import asdict, is_dataclass
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler
from pathlib import Path
import json
import os
import re
import socket
import threading
from socketserver import ThreadingMixIn

MAX_BODY = 256 * 1024


def path():
    return (
        Path(os.environ.get("R1_RUNTIME_DIR", str(Path.home() / ".local/state/r1"))) / "core.sock"
    )


def _default(v):
    if is_dataclass(v):
        return asdict(v)
    if hasattr(v, "tolist"):
        return v.tolist()
    if isinstance(v, Path):
        return str(v)
    raise ValueError("无法序列化 " + type(v).__name__)


def encode(value):
    return json.dumps(
        value, default=_default, allow_nan=False, ensure_ascii=False, separators=(",", ":")
    ).encode("utf8")


def invalid(value):
    raise ValueError("无效数值 " + str(value))


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.0"
    server_version = "R1"
    sys_version = ""

    def setup(self):
        self.request.settimeout(8.0)
        super().setup()

    def log_message(self, *_):
        pass

    def headers_out(self, mime, length=None, code=200):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; img-src 'self' data:; object-src 'none'; frame-ancestors 'none'",
        )
        if length is not None:
            self.send_header("Content-Length", str(length))
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True

    def result(self, data, code=200):
        body = encode(data)
        self.headers_out("application/json; charset=utf-8", len(body), code)
        self.wfile.write(body)

    def payload(self):
        # Read exactly one bounded entity before closing HTTP/1.0. Leaving
        # a valid request body unread can reset the connection on Windows.
        if (
            "Transfer-Encoding" in self.headers
            or len(self.headers.get_all("Content-Length", [])) != 1
        ):
            raise ValueError("需要定长 JSON 请求")
        n = int(self.headers["Content-Length"])
        if not 2 <= n <= MAX_BODY:
            raise ValueError("正文长度不合法")
        raw = self.rfile.read(n)
        if len(raw) != n:
            raise ValueError("请求正文不完整")
        if self.headers.get_content_type() != "application/json":
            raise ValueError("需要定长 JSON 请求")
        return raw

    def body(self, raw=None):
        if raw is None:
            raw = self.payload()
        data = json.loads(raw.decode("utf8"), parse_constant=invalid)
        if not isinstance(data, dict):
            raise ValueError("需要参数对象")
        return data

    def error(self, exc):
        try:
            self.result(
                dict(ok=False, message=str(exc)),
                400 if isinstance(exc, (ValueError, KeyError)) else 409,
            )
        except OSError:
            pass


class LocalHandler(Handler):
    def do_GET(self):
        owner = self.server.owner
        if self.path in ("/stream/main", "/stream/qr"):
            camera = owner.cameras[self.path.split("/")[-1]]
            stream = None
            try:
                # The generator opens the camera lazily. Commit HTTP 200 only
                # after the first frame has actually arrived and encoded.
                try:
                    stream = camera.mjpeg()
                    jpeg = next(stream)
                except (StopIteration, OSError, RuntimeError, ValueError) as exc:
                    self.result(dict(ok=False, message="相机预览不可用 · " + str(exc)), 503)
                    return
                self.headers_out("multipart/x-mixed-replace; boundary=r1frame")
                while True:
                    self.wfile.write(
                        b"--r1frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(jpeg)).encode()
                        + b"\r\n\r\n"
                        + jpeg
                        + b"\r\n"
                    )
                    jpeg = next(stream)
            except (StopIteration, OSError, RuntimeError, ValueError):
                return
            finally:
                if stream is not None:
                    stream.close()
        try:
            if self.path == "/config":
                self.result(dict(ok=True, **owner.config()))
            elif self.path == "/route":
                self.result(dict(ok=True, **owner.route_doc()))
            elif self.path == "/runs":
                self.result(dict(ok=True, **owner.logs.recent()))
            elif match := re.fullmatch(r"/runs/([0-9]{1,21})/last\.jpg", self.path):
                jpeg = owner.logs.image(match[1])
                if jpeg is None:
                    self.send_error(404)
                    return
                self.headers_out("image/jpeg", len(jpeg))
                self.wfile.write(jpeg)
            else:
                self.send_error(404)
        except Exception as exc:
            self.error(exc)

    def do_POST(self):
        owner = self.server.owner
        try:
            params = self.body()
            if self.path == "/stop":
                owner.stop()
                self.result(dict(ok=True, message="急停已发出，请核对回读"))
            elif self.path == "/command":
                result = owner.control(params.pop("op"), params)
                self.result(dict(ok=True, data=result, message="操作完成"))
            else:
                self.send_error(404)
        except Exception as exc:
            self.error(exc)


def open_rpc(owner):
    import fcntl
    from socketserver import UnixStreamServer

    class SocketServer(ThreadingMixIn, UnixStreamServer):
        daemon_threads = True
        request_queue_size = 32

    target = path()
    target.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    if target.parent.stat().st_uid != os.getuid() or target.parent.stat().st_mode & 0o077:
        raise PermissionError("需要独占的运行时目录 " + str(target.parent))
    lock = (target.parent / "core.lock").open("ab")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    target.unlink(missing_ok=True)
    server = SocketServer(str(target), LocalHandler)
    server.lock, server.owner = lock, owner
    threading.Thread(target=server.serve_forever, daemon=True, name="r1-private").start()
    return server


class Connection(HTTPConnection):
    def connect(self):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(self.timeout)
        self.sock.connect(str(path()))


@contextmanager
def connection(endpoint, params=None, timeout=5.0):
    client = Connection("localhost", timeout=timeout)
    try:
        client.request(
            "GET" if params is None else "POST",
            endpoint,
            None if params is None else encode(params),
            {"Content-Type": "application/json"},
        )
        with client.getresponse() as response:
            yield response
    finally:
        client.close()


def rpc(endpoint, params=None):
    with connection(endpoint, params, 180.0 if endpoint == "/command" else 7.0) as response:
        doc = json.load(response)
        if not doc["ok"]:
            raise RuntimeError(doc.get("message", "执行失败"))
        return doc
