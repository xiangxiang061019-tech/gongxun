# -*- coding: utf-8 -*-
"""板端连接层（协议 v3）：SSH 隧道 + V3Client + 线程池 + 中文错误。

- 连接：ssh -L 127.0.0.1:<随机端口> -> 板端 127.0.0.1:8091，然后
  GET /api/v3/health 校验 protocol==3，再 GET /api/v3/manifest 存下功能模块清单。
- 之后 shell 每秒轮询 /api/v3/state；所有动作/参数/预览请求都走本模块线程池。
- 画面（MJPEG 8090）**不经过隧道**，由页面用 link.host 直连板端。
- 版本不匹配、隧道失败、板端 5xx、超时，全部在这里翻成中文，页面不再判断版本。

设置持久化：%LOCALAPPDATA%\\UnifiedUpper\\link_v3.json
"""
import concurrent.futures
import json
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

PROTOCOL = 3
API_PREFIX = '/api/v3'
DEFAULT_HOST = (os.environ.get('UPPER_BOARD_HOST') or
                ('127.0.0.1' if os.name != 'nt' else '10.128.203.46'))
DEFAULT_USER = 'youyeetoo'
DEFAULT_SSH_PORT = '22'
DEFAULT_API_PORT = 8091
DEFAULT_STREAM_PORT = 8090
SETTINGS_FILE = 'link_v3.json'

_CREATE_NO_WINDOW = 0x08000000 if os.name == 'nt' else 0

DEFAULT_SETTINGS = {
    'host': DEFAULT_HOST,
    'user': DEFAULT_USER,
    'ssh_port': DEFAULT_SSH_PORT,
    'api_port': DEFAULT_API_PORT,
    'stream_port': DEFAULT_STREAM_PORT,
    'mock': False,
}


# ── 配置文件 ─────────────────────────────────────────────────────────────────
def settings_dir():
    if os.name == 'nt':
        base = os.environ.get('LOCALAPPDATA') or str(Path.home() / 'AppData' / 'Local')
    else:
        base = os.environ.get('XDG_CONFIG_HOME') or str(Path.home() / '.config')
    d = Path(base) / 'UnifiedUpper'
    try:
        d.mkdir(parents=True, exist_ok=True)
    except Exception:
        pass
    return d


def load_settings():
    cfg = dict(DEFAULT_SETTINGS)
    path = settings_dir() / SETTINGS_FILE
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
        if isinstance(data, dict):
            for k in DEFAULT_SETTINGS:
                if data.get(k) not in (None, ''):
                    cfg[k] = data[k]
    except Exception:
        pass
    return cfg


def save_settings(**values):
    cfg = load_settings()
    for k, v in values.items():
        if k in cfg:
            cfg[k] = v
    try:
        (settings_dir() / SETTINGS_FILE).write_text(
            json.dumps(cfg, ensure_ascii=False, indent=2), encoding='utf-8')
    except Exception:
        pass
    return cfg


# ── 错误 ────────────────────────────────────────────────────────────────────
class ApiError(Exception):
    """板端/连接层错误。message 是给人看的中文，action 是下一步建议。"""

    def __init__(self, code, message, action='', detail=None, http=0):
        super().__init__(message)
        self.code = code or 'internal'
        self.message = message or '未知错误'
        self.action = action or ''
        self.detail = detail
        self.http = http

    def __str__(self):
        if self.action:
            return '%s（%s）' % (self.message, self.action)
        return self.message


def describe_exc(exc):
    if isinstance(exc, ApiError):
        return str(exc)
    name = type(exc).__name__
    text = str(exc).strip()
    return '%s: %s' % (name, text) if text else name


def describe_error(exc):
    return describe_exc(exc)


_NET_HINT = '检查：板子是否开机 / 网线 / SSH 免密登录；设备页的 SSH 终端可以先手连一次试试'


def _api_error_from_body(http, body, url):
    """HTTP 错误响应体里可能还是 v3 信封，尽量把板端的中文 message 透出来。"""
    code, message, action, detail = 'http_%d' % http, '', '', None
    try:
        payload = json.loads(body.decode('utf-8', 'replace'))
        err = (payload or {}).get('error') or {}
        code = err.get('code') or code
        message = err.get('message') or ''
        action = err.get('action') or ''
        detail = err.get('detail')
    except Exception:
        text = (body or b'').decode('utf-8', 'replace').strip()
        message = text[:200]
    if not message:
        message = '板端接口返回 HTTP %d（%s）' % (http, url)
    return ApiError(code, message, action, detail, http)


def _decode_payload(raw, url, http=200, want_payload=False):
    if not raw:
        raise ApiError('bad_json', '板端回了空响应（%s）' % url)
    try:
        payload = json.loads(raw.decode('utf-8', 'replace'))
    except Exception:
        snippet = raw[:120].decode('utf-8', 'replace')
        raise ApiError('bad_json', '板端响应不是 JSON（%s）：%s' % (url, snippet),
                       '板端 r1_vision 可能还是旧版')
    if not isinstance(payload, dict):
        return payload
    if payload.get('ok') is False:
        err = payload.get('error') or {}
        raise ApiError(err.get('code') or 'internal',
                       err.get('message') or '板端返回失败',
                       err.get('action') or '', err.get('detail'), http)
    if 'ok' not in payload:
        raise ApiError('protocol', '板端响应的不是 v3 信封（%s）' % url,
                       '把板端 r1_vision 更新到 v3')
    if want_payload:
        return payload
    data = payload.get('data')
    if data is None:
        return {}
    if isinstance(data, dict):
        return data
    return {'value': data}


# ── SSH 隧道 ────────────────────────────────────────────────────────────────
def find_ssh():
    exe = shutil.which('ssh')
    if exe:
        return exe
    cands = [
        Path(os.environ.get('SystemRoot', r'C:\Windows')) / 'System32' / 'OpenSSH' / 'ssh.exe',
        Path(r'C:\Program Files\OpenSSH\ssh.exe'),
    ]
    for p in cands:
        if p.is_file():
            return str(p)
    return None


def default_key_file():
    p = Path(os.environ.get('USERPROFILE', str(Path.home()))) / '.ssh' / 'id_ed25519'
    return str(p) if p.is_file() else ''


def _port_open(port, timeout=0.25):
    try:
        with socket.create_connection(('127.0.0.1', int(port)), timeout):
            return True
    except OSError:
        return False


def _free_port():
    s = socket.socket()
    try:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]
    finally:
        s.close()


def _is_local_host(host):
    return str(host or '').strip().lower() in ('127.0.0.1', 'localhost', '::1')


class Tunnel:
    """一根 SSH 本地转发（-L）。只管隧道，不懂协议。"""

    def __init__(self):
        self.proc = None
        self.local_port = 0
        self.remote_port = 0
        self.host = ''
        self._err_lines = []
        self._err_lock = threading.Lock()

    def alive(self):
        return bool(self.proc and self.proc.poll() is None)

    def _read_err(self, proc):
        try:
            for line in iter(proc.stderr.readline, b''):
                text = line.decode('utf-8', 'replace').strip()
                if text:
                    with self._err_lock:
                        self._err_lines.append(text)
                        del self._err_lines[:-12]
        except Exception:
            pass

    def error_text(self):
        with self._err_lock:
            text = '\n'.join(self._err_lines[-4:]).strip()
        return text

    def start(self, host, user=DEFAULT_USER, ssh_port=DEFAULT_SSH_PORT,
              remote_port=DEFAULT_API_PORT, remote_host='127.0.0.1',
              key_file=None, timeout=15.0, should_abort=None):
        """成功返回 (True, '')，失败返回 (False, 中文原因)。

        should_abort：可选回调；关窗时返回 True 会尽快结束等待并杀掉 ssh，
        避免进程退出时卡在建隧道的线程里（P0-6）。
        """
        ssh = find_ssh()
        if not ssh:
            return False, ('找不到 ssh.exe：Windows 没装 OpenSSH 客户端，'
                           '到「设置→应用→可选功能」里添加 OpenSSH 客户端')
        self.stop()
        self.host = host
        self.remote_port = int(remote_port)
        self.local_port = _free_port()
        key = key_file if key_file is not None else default_key_file()
        args = [ssh,
                '-o', 'BatchMode=yes',
                '-o', 'StrictHostKeyChecking=accept-new',
                '-o', 'ExitOnForwardFailure=yes',
                '-o', 'ConnectTimeout=6',
                '-o', 'ServerAliveInterval=15',
                '-N',
                '-L', '127.0.0.1:%d:%s:%d' % (self.local_port, remote_host, int(remote_port)),
                '-p', str(ssh_port)]
        if key:
            args += ['-i', key, '-o', 'IdentitiesOnly=yes']
        args.append('%s@%s' % (user, host))
        try:
            self.proc = subprocess.Popen(
                args, stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                creationflags=_CREATE_NO_WINDOW)
        except Exception as e:
            return False, '启动 SSH 隧道失败：%s' % describe_exc(e)
        threading.Thread(target=self._read_err, args=(self.proc,),
                         name='ssh-tunnel-err', daemon=True).start()

        deadline = time.time() + float(timeout)
        while time.time() < deadline:
            if should_abort is not None:
                try:
                    if should_abort():
                        self.stop()
                        return False, '窗口正在关闭，已取消连接'
                except Exception:
                    pass
            if self.proc.poll() is not None:
                break
            if _port_open(self.local_port):
                return True, ''
            time.sleep(0.15)
        detail = self.error_text()
        rc = self.proc.poll()
        self.stop()
        if detail:
            low = detail.lower()
            if 'permission denied' in low or 'publickey' in low:
                reason = ('SSH 登录被拒（免密没配好）：先把公钥放到板子 ~/.ssh/authorized_keys，'
                          '或在设备页 SSH 终端用密码连一次')
            elif 'connection refused' in low:
                reason = '板子的 SSH 端口拒绝连接（22 端口没开 / IP 对不对？）'
            elif 'timed out' in low or 'timeout' in low:
                reason = '连板子超时（板子没开机、网线/网段不对）'
            elif 'could not resolve' in low:
                reason = '板子 IP 解析不了（%s）' % host
            elif 'address already in use' in low:
                reason = '本机端口被占用，换一次再试'
            else:
                reason = 'SSH 隧道建不起来：%s' % detail.splitlines()[-1][:160]
        elif rc is not None:
            reason = 'SSH 隧道建不起来（ssh 退出码 %s），检查板子电源/网线/免密登录' % rc
        else:
            reason = 'SSH 隧道在 %.0f 秒内没建起来：检查板子电源/网线/免密登录' % timeout
        return False, reason

    def stop(self):
        proc, self.proc = self.proc, None
        if proc is None:
            return
        try:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
        except Exception:
            pass
        for stream in (proc.stdout, proc.stderr):
            try:
                stream and stream.close()
            except Exception:
                pass
        self.local_port = 0


# ── HTTP 客户端 ─────────────────────────────────────────────────────────────
def _fix_latin1_text(value):
    """HTTP 头固定按 latin-1 解码：板端把 UTF-8 中文塞进 X-Preview-Meta 会变乱码。

    这里做一次 latin-1 → utf-8 还原；还原失败就原样返回（不猜业务内容）。
    """
    if not isinstance(value, str):
        return value
    if not any(ord(ch) > 0x7F for ch in value):
        return value
    try:
        return value.encode('latin-1').decode('utf-8')
    except (UnicodeEncodeError, UnicodeDecodeError):
        return value


def _fix_latin1_value(value):
    """递归修 meta 里的字符串（含 list/dict 嵌套）；数字、布尔不动。"""
    if isinstance(value, str):
        return _fix_latin1_text(value)
    if isinstance(value, list):
        return [_fix_latin1_value(item) for item in value]
    if isinstance(value, tuple):
        return tuple(_fix_latin1_value(item) for item in value)
    if isinstance(value, dict):
        return {_fix_latin1_value(k): _fix_latin1_value(v)
                for k, v in value.items()}
    return value


def _parse_preview_meta(text):
    """X-Preview-Meta 头 → dict（中文先按 latin-1 还原，再解析 JSON）。"""
    if not text:
        return {}
    fixed = _fix_latin1_text(text)
    try:
        meta = json.loads(fixed)
    except Exception:
        return {'raw': fixed}
    return _fix_latin1_value(meta)


class V3Client:
    """只懂协议 v3：发请求、拆信封、翻中文错误。线程安全（无共享状态）。"""

    def __init__(self, base_url, timeout=8.0):
        self.base_url = base_url.rstrip('/')
        self.timeout = float(timeout)

    def _url(self, path, query=None):
        url = self.base_url + (path if path.startswith('/') else '/' + path)
        if query:
            url += '?' + urllib.parse.urlencode(query)
        return url

    def request(self, path, query=None, timeout=None, want_meta=False,
                want_payload=False):
        url = self._url(path, query)
        req = urllib.request.Request(url, headers={
            'Accept': 'application/json, image/jpeg, */*'})
        try:
            with urllib.request.urlopen(req, timeout=timeout or self.timeout) as resp:
                raw = resp.read()
                headers = {k.lower(): v for k, v in resp.headers.items()}
                http = resp.status
        except urllib.error.HTTPError as e:
            body = b''
            try:
                body = e.read()
            except Exception:
                pass
            raise _api_error_from_body(e.code, body, path)
        except urllib.error.URLError as e:
            reason = getattr(e, 'reason', e)
            if isinstance(reason, (socket.timeout, TimeoutError)):
                raise ApiError('timeout', '板端回应超时（%s）' % path, _NET_HINT)
            raise ApiError('net', '请求不到板端接口：%s' % reason, _NET_HINT)
        except (socket.timeout, TimeoutError):
            raise ApiError('timeout', '板端回应超时（%s）' % path, _NET_HINT)
        except OSError as e:
            raise ApiError('net', '网络错误：%s' % describe_exc(e), _NET_HINT)
        if want_meta:
            return raw, headers
        return _decode_payload(raw, path, http, want_payload=want_payload)

    # 内核端点
    def health(self):
        return self.request('/health', timeout=5.0, want_payload=True)

    def manifest(self):
        return self.request('/manifest')

    def state(self, timeout=None):
        return self.request('/state', timeout=timeout or self.timeout)

    def actions(self):
        return self.request('/actions')

    # feature 动作
    def action(self, feature, name, **query):
        q = {k: v for k, v in query.items() if v is not None}
        return self.request('/%s/%s' % (feature, name), q)

    def preview(self, color=0, dim=0.25):
        raw, headers = self.request('/detection/preview',
                                    {'color': int(color), 'dim': float(dim)},
                                    timeout=8.0, want_meta=True)
        return raw, _parse_preview_meta(headers.get('x-preview-meta'))

    def feature_preview(self, feature):
        """任意 feature 的标注预览图：/<f>/preview → (jpeg, meta)。

        契约 V3_ALGO §3：返回 JPEG + X-Preview-Meta 头
        （meta = {feature, process_ms, detected, detail}）。
        """
        raw, headers = self.request('/%s/preview' % feature, timeout=10.0,
                                    want_meta=True)
        return raw, _parse_preview_meta(headers.get('x-preview-meta'))


# ── 动作名解析（workflow.next.action → feature/路由）────────────────────────
ACTION_ROUTES = {
    'calib_auto': ('calibration', 'auto'),
    'calib_learn': ('calibration', 'learn'),
    'calib_apply': ('calibration', 'apply'),
    'calib_sample': ('calibration', 'sample'),
    'calib_reset': ('calibration', 'reset'),
    'rect_learn': ('calibration', 'rect'),
    'probe': ('detection', 'probe'),
    'params_reset': ('params', 'reset'),
}

# 算法调试 feature（契约 V3_ALGO §3）：每个都有 state/run/preview/params/set/save/reset
ALGO_FEATURES = ('turntable', 'stacked', 'pickup', 'rings')


def params_list(data):
    """把 params 动作的回包统一成 list。

    板端可能回 {'params': [...]} / {'values': [...]} / 直接 list，
    这里只做形状归一，不猜业务字段。
    """
    if isinstance(data, list):
        return data
    if isinstance(data, dict):
        for key in ('params', 'values', 'items', 'list'):
            value = data.get(key)
            if isinstance(value, list):
                return value
    return []


# ── 连接门面 ────────────────────────────────────────────────────────────────
class BoardLink:
    """页面唯一能碰的连接对象：连接/断开/状态/动作/预览/线程池调度。"""

    def __init__(self, on_event=None, force_mock=False, settings=None):
        self.on_event = on_event          # fn(level, text)，可能从后台线程调
        self.force_mock = bool(force_mock)
        self.settings = dict(settings or load_settings())
        self.tunnel = None
        self.client = None
        self.mock = None
        self.mock_mode = False
        self.connected = False
        self.proto = 0
        self.app = ''
        self.version = ''
        self.manifest = {}
        self.last_state = {}
        self.last_error = ''
        self._pool = concurrent.futures.ThreadPoolExecutor(
            max_workers=6, thread_name_prefix='link')
        self._dispatcher = None
        self._lock = threading.Lock()
        self._closed = False
        self._connecting = False
        # P0-6：关窗取消在飞请求
        self.closing = threading.Event()
        self._futures = set()
        self._futures_lock = threading.Lock()
        # P1-5：断线检测（state 连续失败 → degraded + 指数退避重建隧道）
        self.fail_count = 0
        self.degraded = False
        self.rebuild_count = 0
        self._rebuild_thread = None
        self._rebuild_stop = threading.Event()
        self._health_lock = threading.Lock()

    # ── 基础 ────────────────────────────────────────────────────────────────
    def set_dispatcher(self, fn):
        """fn(callback, *args)：把后台回调送回 Tk 主线程。"""
        self._dispatcher = fn

    def _dispatch(self, fn, *args):
        if fn is None:
            return
        try:
            if self._dispatcher is not None:
                self._dispatcher(fn, *args)
            else:
                fn(*args)
        except Exception:
            import traceback
            traceback.print_exc()

    def log(self, level, text):
        if self.on_event:
            try:
                self.on_event(level, text)
            except Exception:
                pass
        else:
            print('[%s] %s' % (level, text), file=sys.stderr)

    def info(self):
        return {'connected': self.connected, 'host': self.settings.get('host', ''),
                'user': self.settings.get('user', ''), 'version': self.version,
                'app': self.app, 'mock': self.mock_mode,
                'features': len(self.manifest.get('features') or []),
                'degraded': self.degraded, 'fail_count': self.fail_count,
                'rebuild_count': self.rebuild_count}

    def set_settings(self, **values):
        self.settings = save_settings(**values)
        return self.settings

    # ── 连接 / 断开 ────────────────────────────────────────────────────────
    def connect(self, host=None, ssh_port=None, api_port=None, user=None,
                mock=None, key_file=None):
        # P0-6：网络动作放锁外，锁只保护状态字段，避免 15s 建隧道时 disconnect/其它请求全被卡住
        with self._lock:
            if self.connected:
                return self.info()
            if self._connecting:
                raise ApiError('busy', '正在连接板子，请稍候', '等这次连接结束再操作')
            st = dict(self.settings)
            if host:
                st['host'] = str(host).strip()
            if user:
                st['user'] = str(user).strip()
            if ssh_port:
                st['ssh_port'] = str(ssh_port).strip()
            if api_port:
                st['api_port'] = int(api_port)
            mock_mode = bool(mock if mock is not None
                             else (self.force_mock or st.get('mock')))
            self.settings = st
            self.mock_mode = mock_mode
            self._connecting = True
        try:
            if self.closing.is_set():
                raise ApiError('closing', '窗口正在关闭，取消连接', '')
            save_settings(**st)
            if mock_mode:
                self._connect_mock()
            else:
                self._connect_real(key_file)
        except Exception:
            with self._lock:
                self._connecting = False
                self.mock_mode = False
                self.connected = False
            raise
        if self.closing.is_set():
            # 关窗竞态：连接过程中窗口已关闭 → 立刻收掉隧道，不留下孤儿 ssh 进程
            self.disconnect(quiet=True)
            with self._lock:
                self._connecting = False
            raise ApiError('closing', '窗口正在关闭，已取消连接', '')
        with self._lock:
            self._connecting = False
            self.connected = True
            self.last_error = ''
        self.log('info', '已连上板子 %s%s · 协议 v%d · v%s · %d 个功能模块'
                 % (st['host'], '（模拟数据）' if mock_mode else '',
                    self.proto, self.version,
                    len(self.manifest.get('features') or [])))
        return self.info()

    def _connect_mock(self):
        from core import mock as mock_mod
        self.mock = mock_mod.MockBoard()
        health = self.mock.health()
        self.proto = health.get('protocol', PROTOCOL)
        self.version = health.get('v', '3.0.0')
        self.app = health.get('app', 'r1-vision')
        self.manifest = self.mock.manifest()

    def _connect_real(self, key_file=None):
        st = self.settings
        if _is_local_host(st['host']):
            client = V3Client('http://%s:%d%s'
                              % (st['host'], int(st.get('api_port', DEFAULT_API_PORT)),
                                 API_PREFIX))
            health = client.health()
            proto = int(health.get('protocol') or 0)
            if proto != PROTOCOL:
                raise ApiError(
                    'protocol',
                    '板端协议是 v%s，上位机要求 v%d —— 本地 r1_vision 还是旧版'
                    % (health.get('protocol'), PROTOCOL),
                    '把板端更新到 v3')
            manifest = client.manifest()
            self.tunnel = None
            self.client = client
            self.proto = proto
            self.version = str(health.get('v') or manifest.get('version') or '')
            self.app = str(health.get('app') or manifest.get('app') or '')
            self.manifest = manifest or {}
            return
        tun = Tunnel()
        ok, reason = tun.start(st['host'], user=st['user'],
                               ssh_port=st.get('ssh_port', DEFAULT_SSH_PORT),
                               remote_port=int(st.get('api_port', DEFAULT_API_PORT)),
                               key_file=key_file,
                               should_abort=self.closing.is_set)
        if not ok:
            raise ApiError('tunnel', '没连上板子：%s' % reason,
                           _NET_HINT)
        client = V3Client('http://127.0.0.1:%d%s' % (tun.local_port, API_PREFIX))
        try:
            health = client.health()
            proto = int(health.get('protocol') or 0)
            if proto != PROTOCOL:
                raise ApiError(
                    'protocol',
                    '板端协议是 v%s，上位机要求 v%d —— 板上的 r1_vision 还是旧版'
                    % (health.get('protocol'), PROTOCOL),
                    '把板端更新到 v3（/api/v2、/tune/*、/calib/* 已不再支持）')
            manifest = client.manifest()
        except Exception:
            tun.stop()
            raise
        self.tunnel = tun
        self.client = client
        self.proto = proto
        self.version = str(health.get('v') or manifest.get('version') or '')
        self.app = str(health.get('app') or manifest.get('app') or '')
        self.manifest = manifest or {}

    def disconnect(self, quiet=False):
        # P0-6：tunnel.stop() 可能阻塞到 3s（terminate+wait），放到锁外
        with self._lock:
            was = self.connected
            self.connected = False
            self.client = None
            self.mock = None
            self.manifest = {}
            self.last_state = {}
            self.proto = 0
            tunnel, self.tunnel = self.tunnel, None
            self.mock_mode = False
            self.degraded = False
            self.fail_count = 0
        self._rebuild_stop.set()
        if tunnel is not None:
            try:
                tunnel.stop()
            except Exception:
                pass
        if was and not quiet:
            self.log('info', '已断开板子')

    # ── 关闭 / 取消在飞请求（P0-6）────────────────────────────────────────
    def cancel_all(self):
        """取消线程池里所有还没开始的任务（关窗时用），不阻塞。"""
        self.closing.set()
        with self._futures_lock:
            futures = list(self._futures)
            self._futures.clear()
        for fut in futures:
            try:
                fut.cancel()
            except Exception:
                pass
        try:
            # Python 3.9+：cancel_futures 把排队任务直接丢掉
            self._pool.shutdown(wait=False, cancel_futures=True)
        except TypeError:            # pragma: no cover - 老解释器兜底
            self._pool.shutdown(wait=False)
        except Exception:
            pass

    def shutdown(self, wait=False):
        self._closed = True
        self.closing.set()
        self._rebuild_stop.set()
        self.disconnect(quiet=True)
        self.cancel_all()

    # ── 请求（阻塞；页面请用 submit / ctx.run）────────────────────────────
    def _require(self):
        if not self.connected:
            raise ApiError('not_connected', '还没连上板子：先点上面的「连接」',
                           _NET_HINT)
        return self.client if self.client is not None else self.mock

    @property
    def stream_base(self):
        host = self.settings.get('host', '')
        port = int(self.settings.get('stream_port') or DEFAULT_STREAM_PORT)
        return 'http://%s:%d' % (host, port)

    @property
    def host(self):
        return self.settings.get('host', '')

    @property
    def user(self):
        return self.settings.get('user', '')

    def refresh_state(self, timeout=None):
        """取板端状态；失败计数用于断线检测（P1-5），成功则清除 degraded。"""
        try:
            state = self._require().state(timeout=timeout)
        except Exception:
            self._note_request_failure()
            raise
        self._note_request_success()
        self.last_state = state if isinstance(state, dict) else {}
        return self.last_state

    # ── 断线检测 / 隧道指数退避重建（P1-5）────────────────────────────────
    def _note_request_success(self):
        with self._health_lock:
            self.fail_count = 0
            if self.degraded:
                self.degraded = False
                self._rebuild_stop.set()
                self.log('info', '板端请求已恢复：解除「链路降级」标记')

    def _note_request_failure(self):
        if (self.closing.is_set() or self.mock_mode or not self.connected):
            return
        with self._health_lock:
            self.fail_count += 1
            count = self.fail_count
            if count < 3:
                return
            self.degraded = True
        self._start_rebuild_loop()

    def _start_rebuild_loop(self):
        """连续 3 次 state 失败后，后台指数退避重建 SSH 隧道（只起一个线程）。"""
        if self.mock_mode or not self.connected or self.closing.is_set():
            return
        with self._health_lock:
            th = self._rebuild_thread
            if th is not None and th.is_alive():
                return
            self._rebuild_stop.clear()
            th = threading.Thread(target=self._rebuild_loop, name='link-rebuild',
                                  daemon=True)
            self._rebuild_thread = th
        th.start()

    def _rebuild_loop(self):
        delay = 2.0
        attempt = 0
        while (not self.closing.is_set() and self.degraded and self.connected
               and attempt < 10):
            attempt += 1
            self.log('warn', '链路降级：第 %d 次尝试重建隧道（%ds 后）…'
                     % (attempt, int(delay)))
            if self._rebuild_stop.wait(delay):
                return
            if self.closing.is_set() or not self.degraded:
                return
            try:
                ok = self._rebuild_tunnel_once()
            except Exception as exc:
                ok = False
                self.log('warn', '重建隧道失败：%s' % describe_exc(exc))
            if ok:
                with self._health_lock:
                    self.fail_count = 0
                    self.degraded = False
                    self.rebuild_count += 1
                    count = self.rebuild_count
                self.log('info', '隧道已重建成功（累计 %d 次），链路恢复' % count)
                return
            delay = min(delay * 2, 30.0)
        if self.degraded:
            self.log('err', '链路降级：隧道重建连续失败，已停止自动重建，'
                            '请手动「断开」后重连')

    def _rebuild_tunnel_once(self):
        """重建 SSH 隧道并换新 client；成功返回 True（旧隧道最后再关）。"""
        st = self.settings
        if self.mock_mode or not self.connected:
            return False
        if _is_local_host(st['host']):
            try:
                client = V3Client('http://%s:%d%s'
                                  % (st['host'], int(st.get('api_port', DEFAULT_API_PORT)),
                                     API_PREFIX))
                client.health()
                manifest = client.manifest()
            except Exception:
                return False
            with self._lock:
                if not self.connected or self.closing.is_set():
                    return False
                self.client = client
                self.tunnel = None
                self.manifest = manifest or {}
            return True
        tun = Tunnel()
        ok, reason = tun.start(st['host'], user=st['user'],
                               ssh_port=st.get('ssh_port', DEFAULT_SSH_PORT),
                               remote_port=int(st.get('api_port', DEFAULT_API_PORT)),
                               should_abort=self.closing.is_set)
        if not ok:
            self.log('warn', '重建隧道失败：%s' % reason)
            return False
        client = V3Client('http://127.0.0.1:%d%s' % (tun.local_port, API_PREFIX))
        try:
            client.health()
            manifest = client.manifest()
        except Exception:
            tun.stop()
            return False
        with self._lock:
            if not self.connected or self.closing.is_set():
                # 期间用户主动断开了：不要把手动重建的隧道偷偷换回去
                keep = False
            else:
                keep = True
                old, self.tunnel = self.tunnel, tun
                self.client = client
                self.manifest = manifest or {}
        if not keep:
            tun.stop()
            return False
        if old is not None:
            try:
                old.stop()
            except Exception:
                pass
        return True

    def action(self, feature, name, **query):
        return self._require().action(feature, name, **query)

    def preview(self, color=0, dim=0.25):
        return self._require().preview(color=color, dim=dim)

    # ── 算法调试（turntable / stacked / pickup / rings，契约 V3_ALGO §3）──
    # 每个算法 feature 的统一原语：state / run / preview / params / set / save / reset。
    def algo_state(self, feature):
        return self.action(feature, 'state')

    def algo_run(self, feature):
        """对最近一帧强制跑一次，回 {result, process_ms}。"""
        return self.action(feature, 'run')

    def algo_preview(self, feature):
        """该算法自己的标注图 → (jpeg, meta)。

        meta 来自 X-Preview-Meta 头（{feature, process_ms, detected, detail}）。
        mock 板端没有算法端点，用通用预览图顶替，便于先验渲染。
        """
        board = self._require()
        if self.mock_mode:
            jpeg, meta = board.preview(0, 0.25)
            meta = dict(meta or {})
            meta.setdefault('feature', feature)
            meta['mock'] = True
            return jpeg, meta
        return board.feature_preview(feature)

    def algo_params(self, feature):
        return params_list(self.action(feature, 'params'))

    def algo_set_param(self, feature, key, value):
        return self.action(feature, 'set', key=key, value=value)

    def algo_save(self, feature):
        return self.action(feature, 'save')

    def algo_reset(self, feature):
        return self.action(feature, 'reset')

    # 转盘外圆
    def turntable_state(self):
        return self.algo_state('turntable')

    def turntable_run(self):
        return self.algo_run('turntable')

    def turntable_preview(self):
        return self.algo_preview('turntable')

    def turntable_params(self):
        return self.algo_params('turntable')

    def turntable_set(self, key, value):
        return self.algo_set_param('turntable', key, value)

    def turntable_save(self):
        return self.algo_save('turntable')

    def turntable_reset(self):
        return self.algo_reset('turntable')

    # 叠放位
    def stacked_state(self):
        return self.algo_state('stacked')

    def stacked_run(self):
        return self.algo_run('stacked')

    def stacked_preview(self):
        return self.algo_preview('stacked')

    def stacked_params(self):
        return self.algo_params('stacked')

    def stacked_set(self, key, value):
        return self.algo_set_param('stacked', key, value)

    def stacked_save(self):
        return self.algo_save('stacked')

    def stacked_reset(self):
        return self.algo_reset('stacked')

    def stacked_calibrate(self, frames=None):
        """自动找中环 + 上下基准线；frames 不给则由板端用默认帧数。"""
        query = {} if frames is None else {'frames': int(frames)}
        return self.action('stacked', 'calibrate', **query)

    # 抓取区
    def pickup_state(self):
        return self.algo_state('pickup')

    def pickup_run(self):
        return self.algo_run('pickup')

    def pickup_preview(self):
        return self.algo_preview('pickup')

    def pickup_params(self):
        return self.algo_params('pickup')

    def pickup_set(self, key, value):
        return self.algo_set_param('pickup', key, value)

    def pickup_save(self):
        return self.algo_save('pickup')

    def pickup_reset(self):
        return self.algo_reset('pickup')

    def pickup_set_region(self, name, x0, y0, x1, y1):
        """框选抓取区（原始像素）；name ∈ active/left/right/down。"""
        x0, x1 = sorted((int(round(x0)), int(round(x1))))
        y0, y1 = sorted((int(round(y0)), int(round(y1))))
        return self.action('pickup', 'set_region', name=str(name),
                           x0=x0, y0=y0, x1=x1, y1=y1)

    def pickup_clear_regions(self):
        return self.action('pickup', 'clear_regions')

    # 三圆环（只在 rings 上补 run/preview）
    def rings_run(self):
        return self.algo_run('rings')

    def rings_preview(self):
        return self.algo_preview('rings')

    # YOLO 物料（task-6；板端 yolo feature，契约同其他算法）
    def yolo_state(self):
        return self.algo_state('yolo')

    def yolo_run(self):
        return self.algo_run('yolo')

    def yolo_preview(self):
        return self.algo_preview('yolo')

    def yolo_params(self):
        return self.algo_params('yolo')

    def yolo_set(self, key, value):
        return self.algo_set_param('yolo', key, value)

    def yolo_save(self):
        return self.algo_save('yolo')

    def yolo_reset(self):
        return self.algo_reset('yolo')

    # 物料识别后端（detection 动作 set_backend：'cv' | 'yolo'）
    def set_detection_backend(self, value):
        """切物料识别后端：/api/v3/detection/set_backend?backend=cv|yolo

        板端回包 data.backend 是 dict（requested/used/backend_fallback/...），
        页面拿这个 dict 或下一次 /state 的 detection.backend 显示即可。
        """
        value = str(value or '').strip()
        if value not in ('cv', 'yolo'):
            raise ApiError('bad_param',
                           '物料识别后端只能是 cv 或 yolo（收到 %r）' % (value,),
                           '选「颜色分割」或「YOLO 模型」再试')
        return self.action('detection', 'set_backend', backend=value)

    # 参数（数据都在 state.data.params 里，这里只是便捷入口）
    def get_param(self, key):
        params = (self.last_state.get('data') or {}).get('params') or []
        for item in params:
            if isinstance(item, dict) and item.get('key') == key:
                return item
        raise ApiError('bad_param', '没有这个参数：%s' % key)

    def set_param(self, key, value):
        return self.action('params', 'set', **{str(key): value})

    def discard_params(self, keys):
        if isinstance(keys, str):
            keys = [keys]
        result = {}
        for k in keys:
            result = self.action('params', 'discard', key=k)
        return result

    def reset_params(self):
        return self.action('params', 'reset')

    def probe(self, **query):
        return self.action('detection', 'probe', **query)

    def calib(self, name, **query):
        return self.action('calibration', name, **query)

    # 动作名解析：manifest 里找，找不到用内置路由表
    def resolve_action(self, name):
        for feat in (self.manifest.get('features') or []):
            for act in (feat.get('actions') or []):
                act_name = act.get('name') if isinstance(act, dict) else act
                if act_name == name:
                    return feat.get('name'), act_name, act if isinstance(act, dict) else {}
        route = ACTION_ROUTES.get(name)
        if route:
            return route[0], route[1], {}
        return None, None, {}

    def action_any(self, name, **query):
        feature, act, _meta = self.resolve_action(name)
        if not feature:
            raise ApiError('feature_missing', '板端没有这个动作：%s' % name,
                           '板端版本和上位机不一致，检查 r1_vision 是否已升级到 v3')
        return self.action(feature, act, **query)

    def ssh_exec(self, command, timeout=20.0):
        """在板子上跑一条命令（只在设备/推流这类控制里用）。"""
        ssh = find_ssh()
        if not ssh:
            raise ApiError('ssh_missing', '找不到 ssh.exe（装 Windows OpenSSH 客户端）')
        key = default_key_file()
        args = [ssh, '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=accept-new',
                '-o', 'ConnectTimeout=6', '-p', str(self.settings.get('ssh_port', 22))]
        if key:
            args += ['-i', key, '-o', 'IdentitiesOnly=yes']
        args += ['%s@%s' % (self.settings.get('user'), self.settings.get('host')), command]
        try:
            proc = subprocess.run(args, capture_output=True, text=True,
                                  timeout=timeout, creationflags=_CREATE_NO_WINDOW)
        except subprocess.TimeoutExpired:
            raise ApiError('timeout', '板端命令执行超时（%s）' % command)
        except Exception as e:
            raise ApiError('net', '执行板端命令失败：%s' % describe_exc(e))
        out = ((proc.stdout or '') + (proc.stderr or '')).strip()
        return proc.returncode == 0, out

    # ── 线程池 ─────────────────────────────────────────────────────────────
    def submit(self, fn, *args, on_done=None, on_error=None, label='', **kwargs):
        """后台执行 fn(*args)，回调统一经过 dispatcher（Tk 主线程）。

        P0-6：返回 future 并登记，关窗时 cancel_all() 可以取消排队任务。
        """
        if self._closed or self.closing.is_set():
            return None

        def _work():
            if self.closing.is_set():
                return
            try:
                result = fn(*args, **kwargs)
            except ApiError as e:
                self.last_error = str(e)
                self._dispatch(on_error, e)
            except Exception as e:
                err = ApiError('internal', '出错了：%s' % describe_exc(e))
                self.last_error = str(err)
                self._dispatch(on_error, err)
            else:
                self._dispatch(on_done, result)

        try:
            fut = self._pool.submit(_work)
        except RuntimeError:
            return None
        with self._futures_lock:
            self._futures.add(fut)
        fut.add_done_callback(self._forget_future)
        return fut

    def _forget_future(self, fut):
        with self._futures_lock:
            self._futures.discard(fut)
