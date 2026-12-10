# -*- coding: utf-8 -*-
"""MJPEG 视频流读取：板端 8090 的 /stream（直连，不走 SSH 隧道）。

页面只从 get_frame() 拿最新一帧 JPEG，坏了自动重连；所有网络动作在本模块的
后台线程里，绝不阻塞 Tk 主线程。不在主线程里弹窗，状态用 status() 暴露。
"""
import threading
import time
import urllib.error
import urllib.request

_UA = 'UnifiedUpper/3.0 (MJPEG reader)'
_JPEG_START = b'\xff\xd8'
_JPEG_END = b'\xff\xd9'


class MjpegReader:
    """后台线程读 MJPEG 流；__enter__/__exit__ 支持 with 用法。"""

    def __init__(self, url, *, timeout=4.0, on_status=None, reconnect_s=1.0):
        self.url = url
        self.timeout = timeout
        self.on_status = on_status
        self.reconnect_s = reconnect_s
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frame = None
        self._frame_at = 0.0
        self._resp = None
        self._thread = None
        self._online = False
        self._error = ''
        self._frames = 0
        self._stamps = []
        self._opened_at = 0.0

    # ── 生命周期 ────────────────────────────────────────────────────────────
    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return self
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name='mjpeg',
                                        daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        resp = self._resp
        if resp is not None:
            try:
                resp.close()
            except Exception:
                pass
        th = self._thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=1.5)
        self._thread = None
        self._online = False

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()
        return False

    # ── 对外状态 ────────────────────────────────────────────────────────────
    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    @property
    def online(self):
        return self._online

    @property
    def error(self):
        return self._error

    def fps(self):
        now = time.time()
        with self._lock:
            stamps = [t for t in self._stamps if now - t <= 4.0]
            self._stamps = stamps
            n = len(stamps)
        if n < 2:
            return 0.0
        span = max(0.2, stamps[-1] - stamps[0])
        return round((n - 1) / span, 1)

    def get_frame(self):
        with self._lock:
            return self._frame

    def frame_age(self):
        with self._lock:
            return round(time.time() - self._frame_at, 2) if self._frame_at else None

    def stats(self):
        with self._lock:
            return {'url': self.url, 'online': self._online,
                    'frames': self._frames, 'error': self._error,
                    'age': round(time.time() - self._frame_at, 2)
                    if self._frame_at else None}

    # ── 内部 ────────────────────────────────────────────────────────────────
    def _notify(self, state, detail=''):
        if self.on_status is not None:
            try:
                self.on_status(state, detail)
            except Exception:
                pass

    def _run(self):
        while not self._stop.is_set():
            try:
                self._open_and_pump()
            except Exception as exc:  # 网络/解析异常统一重连
                if self._stop.is_set():
                    break
                self._online = False
                self._error = _friendly_error(exc)
                self._notify('error', self._error)
            finally:
                resp = self._resp
                if resp is not None:
                    try:
                        resp.close()
                    except Exception:
                        pass
                self._resp = None
            if self._stop.wait(self.reconnect_s):
                break

    def _open_and_pump(self):
        req = urllib.request.Request(self.url, headers={'User-Agent': _UA})
        resp = urllib.request.urlopen(req, timeout=self.timeout)
        self._resp = resp
        ctype = (resp.headers.get('Content-Type') or '').lower()
        if 'multipart' not in ctype and 'jpeg' not in ctype and 'image' not in ctype:
            raise RuntimeError('板端返回的不是视频流（Content-Type: %s）'
                               % (ctype or '空'))
        self._online = True
        self._error = ''
        self._opened_at = time.time()
        self._notify('open', self.url)
        buf = b''
        while not self._stop.is_set():
            chunk = resp.read(8192)
            if not chunk:
                raise RuntimeError('视频流被板端断开')
            buf += chunk
            while True:
                i = buf.find(_JPEG_START)
                if i < 0:
                    if len(buf) > 4:
                        buf = buf[-3:]
                    break
                j = buf.find(_JPEG_END, i + 2)
                if j < 0:
                    if i > 0:
                        buf = buf[i:]
                    break
                frame = buf[i:j + 2]
                buf = buf[j + 2:]
                with self._lock:
                    self._frame = frame
                    self._frame_at = time.time()
                    self._frames += 1
                    self._stamps.append(self._frame_at)
                    if len(self._stamps) > 240:
                        self._stamps = self._stamps[-120:]


def _friendly_error(exc):
    if isinstance(exc, urllib.error.HTTPError):
        return '板端视频地址返回 %d（检查 8090 端口和 /stream 是否开着）' % exc.code
    if isinstance(exc, urllib.error.URLError):
        reason = getattr(exc, 'reason', exc)
        return '连不上板端视频流：%s（检查 WiFi/网线、板子是否开机）' % reason
    if isinstance(exc, TimeoutError):
        return '视频流出图超时（可能是网络卡或板端没推流）'
    text = str(exc)
    return text or exc.__class__.__name__
