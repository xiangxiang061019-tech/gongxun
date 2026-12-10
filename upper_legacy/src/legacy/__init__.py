# -*- coding: utf-8 -*-
"""旧页面适配层。

旧版单文件页面（底盘/ops9/R1 查找/SSH 终端）不改内部代码，由 LegacyPage 包一层
挂进新架构：只负责 import、实例化、主题切换时调它们的 restyle()、退出时 shutdown()。
"""
import importlib.util
import os
import sys
import traceback
from pathlib import Path

import ui_theme as T
from core.page import Page

# 运行期根目录：开发时是 src/，onefile 打包后是 _MEIPASS。
# 旧页面脚本与 vendor/（pyserial）都放在这个根下。任何一处路径推算失效，
# 页面就会报「缺少 pyserial」，所以这里把候选根都试一遍再定 SRC_DIR。
_candidates = [Path(__file__).resolve().parent.parent]
_meipass = getattr(sys, '_MEIPASS', '')
if _meipass:
    _candidates.append(Path(_meipass))
_candidates.append(Path(sys.executable).resolve().parent)
SRC_DIR = next((d for d in _candidates if (d / 'ops9_pc_page.py').is_file()),
               _candidates[0])
VENDOR_DIR = SRC_DIR / 'vendor'
for _root in _candidates:
    for _p in (str(_root), str(_root / 'vendor')):
        if os.path.isdir(_p) and _p not in sys.path:
            sys.path.insert(0, _p)

_modules = {}


def load_legacy(name):
    """按文件路径加载旧模块（开发时在 src/，打包后在 _MEIPASS 根）。"""
    if name in sys.modules and getattr(sys.modules[name], '__file__', ''):
        return sys.modules[name]
    path = SRC_DIR / (name + '.py')
    if not path.is_file():
        raise ImportError('找不到旧页面模块：%s' % path)
    spec = importlib.util.spec_from_file_location(name, str(path))
    if spec is None or spec.loader is None:
        raise ImportError('加载不了旧页面模块：%s' % path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    try:
        spec.loader.exec_module(mod)
    except Exception:
        sys.modules.pop(name, None)
        raise
    _modules[name] = mod
    return mod


def loaded_legacy_modules():
    return [m for m in _modules.values() if m is not None]


# ── 串口互斥：底盘和 OPS9 不能抢同一个串口 ──────────────────────────────────
# 具体登记表在 core/serial_lease.py（机械臂页也共用同一张表，P1-2）；
# 这里只负责给旧 App 的 connect/disconnect 包一层租约检查。
from core import serial_lease  # noqa: E402  （放在文件中部，避免和路径注入抢顺序）


def _app_port(app):
    var = getattr(app, 'port_var', None)
    try:
        return (var.get() or '').strip() if var is not None else ''
    except Exception:
        return ''


def _norm_port(port):
    return serial_lease.normalize_port(port)


def install_serial_guard(app, label, warn_fn):
    """给旧 App 的 connect()/disconnect() 加互斥检查（同一个 COM 口只允许一页占）。"""
    if app is None or getattr(app, '_serial_guarded', False):
        return
    app._serial_guarded = True
    orig_connect = getattr(app, 'connect', None)
    orig_disconnect = getattr(app, 'disconnect', None)

    def guarded_connect(*args, **kwargs):
        port = _app_port(app)
        ok, occupant = serial_lease.acquire(port, app, label)
        if not ok:
            warn_fn('串口 %s 正被「%s」占用' % (port, occupant or '其它页面'),
                    '先到「%s」页把连接断开，再回来连这个串口。'
                    % (occupant or '其它页面'))
            return None
        try:
            result = orig_connect(*args, **kwargs) if orig_connect else None
        except Exception:
            serial_lease.release(port, app)
            raise
        # 旧页面 connect 失败时 ser 仍为 None / external 模式不开串口 → 归还租约
        ser = getattr(app, 'ser', None)
        if ser is None or not getattr(ser, 'is_open', False):
            serial_lease.release(port, app)
        return result

    def guarded_disconnect(*args, **kwargs):
        try:
            return orig_disconnect(*args, **kwargs) if orig_disconnect else None
        finally:
            serial_lease.release(_app_port(app), app)

    if orig_connect is not None:
        guarded_connect._serial_guard = True
        app.connect = guarded_connect
    if orig_disconnect is not None:
        app.disconnect = guarded_disconnect


class LegacyPage(Page):
    """旧页面通用适配器；子类只需要填 module_name（+ 可选 _wire）。"""

    module_name = ''
    class_name = 'App'
    close_methods = ('shutdown', 'close')

    def build(self, parent, ctx):
        parent.configure(bg=T.BG)
        holder = ctx.window  # noqa: F841  （旧 App 用 root 做 after()）
        self.legacy_module = load_legacy(self.module_name)
        try:
            T.refresh_module_aliases([self.legacy_module])
        except Exception:
            pass
        cls = getattr(self.legacy_module, self.class_name)
        self.app = cls(parent, embedded=True)
        try:
            self.app.unified_ctx = ctx
        except Exception:
            pass
        self._wire(ctx)
        ctx.log('info', '旧页面「%s」已挂载（%s）'
                % (self.title, self.module_name), self.key)

    def _wire(self, ctx):
        """子类在这里做适配：串口互斥、SSH 主机预填等。"""

    # 旧页面自己会轮询/读串口，状态刷新交给它们；这里只兜住异常
    def on_state(self, state):
        self._last_state = state

    def on_theme(self):
        if not getattr(self, 'app', None):
            return
        try:
            T.refresh_module_aliases([self.legacy_module])
            restyle = getattr(self.app, 'restyle', None)
            if restyle is not None:
                restyle()
        except Exception:
            traceback.print_exc()

    def on_teardown(self):
        app = getattr(self, 'app', None)
        if app is not None:
            for name in self.close_methods:
                fn = getattr(app, name, None)
                if fn is None:
                    continue
                try:
                    fn()
                    break
                except Exception:
                    traceback.print_exc()
            # P1-2：页面销毁时归还该旧 App 名下的串口租约（shutdown 可能没走 disconnect）
            try:
                serial_lease.release_by_owner(app)
            except Exception:
                traceback.print_exc()
        self.app = None
