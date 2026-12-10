# -*- coding: utf-8 -*-
"""Page 基类 + 页面上下文（Ctx）。

契约（ARCHITECTURE_V3.md §2.1 / §2.2）：
    @page(key='vision', title='视觉', order=20, group='main', requires=('detection',))
    class VisionPage(Page):
        def build(self, parent, ctx): ...
        def on_state(self, state): ...
        def on_event(self, evt): ...

页面**不自己连板端**、**不自己弹错误**：
- 请求：ctx.run(fn, on_done=..., label='做某事') → 走 link 线程池，失败由 shell 统一写日志
  （Ctx.run 默认 popup=False，只有用户主动点击的高层动作才显式 popup=True）；
- 成功回调用 ctx.call_soon / 主线程（link 已把回调 post 回 Tk 主线程）；
- 状态：shell 每秒把 /api/v3/state 的 data 广播给所有页面 on_state；
- 连接事件：on_event({'topic': 'conn', ...})；日志事件：on_event({'topic': 'log', ...})。

线程模型（P0-1）：
- 后台线程**永远不碰 Tk**：要更新界面一律 ctx.call_soon(fn, *args)（内部走 shell.post）；
- 页面自己的定时器一律用 Page.after(...)，由基类登记，teardown 时统一 after_cancel；
- 订阅事件用 ctx.events.on(topic, cb, owner=self)，teardown 时 events.off_owner(self)。

生命周期（P0-2）：
    shell.mount  → mount(): build() → on_state(最近一次状态)
    主题切换      → on_theme(): snapshot() → teardown() → 清空子控件 → mount() → state_keep(snapshot)
    关窗/销毁     → teardown(): 取消定时器 + 退订事件 + on_teardown()（子类清理线程/串口）
子类**只重写 on_teardown()**，不要再写 teardown()，否则基类的统一清理会被跳过。
"""
import functools
import threading
import traceback

_MISSING = object()


def in_main_thread():
    """日志/状态回调可能来自后台线程；Tk 控件只能在主线程碰。"""
    return threading.current_thread() is threading.main_thread()


class Ctx:
    """Shell 提供给页面的唯一运行时入口。"""

    def __init__(self, *, shell, link, events, cfg, window):
        self.shell = shell
        self.link = link
        self.events = events
        self.cfg = cfg            # 连接配置 dict（host/ssh_port/api_port/stream_port/user）
        self.window = window      # Tk 根窗口
        self.state = {}           # 最近一次 /api/v3/state 的 data
        self.manifest = {}        # /api/v3/manifest 的 data
        self.features = []        # 板端 feature 列表（manifest）

    # ── 日志 / 弹窗 ────────────────────────────────────────────────────────
    def log(self, level, text, where=''):
        self.events.log(level, text, where)

    def warn(self, title, text):
        """弹窗警告：只允许在主线程调用（后台线程用 warn_async）。"""
        self.shell.warn(title, text)

    def warn_async(self, title, text):
        """后台线程安全版 warn：投递回主线程再弹。"""
        self.call_soon(self.shell.warn, title, text)

    def ask(self, title, text):
        return self.shell.ask(title, text)

    # ── 后台线程 → 主线程（P0-1 唯一入口）──────────────────────────────────
    def call_soon(self, fn, *args, **kwargs):
        """把 fn(*args, **kwargs) 投递到 Tk 主线程执行。

        内部用 shell.post（线程安全队列，由 shell._drain 在 after 循环里消费）；
        没有 shell 的离线环境（例如单元测试）退化为：仅主线程直接调用。
        """
        if fn is None:
            return
        post = getattr(self.shell, 'post', None)
        if post is not None:
            if kwargs:
                post(functools.partial(fn, *args, **kwargs))
            else:
                post(fn, *args)
            return
        if in_main_thread():
            fn(*args, **kwargs)

    # ── 后台请求（全部经 link 线程池）──────────────────────────────────────
    def run(self, fn, *args, on_done=None, on_error=None, label='', popup=False,
            **kwargs):
        """后台执行请求。默认失败只写日志/状态条，不弹窗（P1-4）。

        用户主动点击的高层动作（总览页「重新检测」这类）才传 popup=True。
        """
        if on_error is None:
            def on_error(err):
                self.shell.report_error(err, label, popup=popup)  # noqa: E306
        return self.link.submit(fn, *args, on_done=on_done,
                                on_error=on_error, label=label, **kwargs)

    # ── Tk 主线程定时器 ───────────────────────────────────────────────────
    def after(self, ms, cb, *args):
        return self.shell.root.after(ms, cb, *args)

    def after_cancel(self, tid):
        try:
            self.shell.root.after_cancel(tid)
        except Exception:
            pass

    # ── 导航 / 状态 ────────────────────────────────────────────────────────
    def goto(self, key, action=None):
        self.shell.goto(key, action)

    def connected(self):
        return bool(getattr(self.link, 'connected', False))

    def data(self, name, default=None):
        d = (self.state or {}).get('data') or {}
        return d.get(name, default if default is not None else {})

    def flow(self):
        return (self.state or {}).get('flow') or {}

    def warnings(self):
        return (self.state or {}).get('warnings') or []

    def is_mock(self):
        return bool(getattr(self.link, 'mock_mode', False))

    def has_feature(self, name):
        return any(f.get('name') == name for f in (self.features or ()))


class Page:
    """所有页面的基类。子类只需要实现 build()，按需覆盖 on_state/on_event/on_teardown。"""

    key = ''
    title = ''
    order = 100
    group = 'main'          # main→一级 tab；device→设备子 tab
    requires = ()           # 依赖的板端 feature（缺失时 shell 禁用入口）

    def __init__(self):
        self.frame = None
        self.ctx = None
        self._mounted = False
        self._last_state = None
        self._timers = set()          # Page.after 登记的 after id
        self._teardown_reason = 'page'
        self._restore_snapshot = _MISSING

    # ── 生命周期（shell 调用）──────────────────────────────────────────────
    def mount(self, parent, ctx):
        self.frame = parent
        self.ctx = ctx
        snap = self._restore_snapshot
        self._restore_snapshot = _MISSING
        self.build(parent, ctx)
        self._mounted = True
        if snap is not _MISSING:
            try:
                self.state_keep(snap)
            except Exception:
                traceback.print_exc()
        if self._last_state is not None:
            try:
                self.on_state(self._last_state)
            except Exception:
                traceback.print_exc()

    def build(self, parent, ctx):
        raise NotImplementedError

    def on_state(self, state):
        self._last_state = state

    def on_event(self, evt):
        pass

    # ── 主题切换：先 teardown 再重建，定时器/订阅/线程不会成倍泄漏 ─────────
    def on_theme(self):
        """主题切换：默认销毁并重建自己的 UI。

        旧实现只 destroy+build，导致 after 定时器、EventBus 订阅、后台线程
        在每次换主题后多一份。现在统一走 snapshot/teardown/mount：
        - 数据类状态由子类 snapshot() 保存、state_keep() 恢复；
        - 硬件连接（例如机械臂串口会话）也由子类在 snapshot/state_keep 里维护。
        """
        if not self._mounted or self.frame is None:
            return
        snap = self.snapshot()
        self.teardown(reason='theme')
        for w in list(self.frame.winfo_children()):
            try:
                w.destroy()
            except Exception:
                pass
        self._restore_snapshot = snap
        self.mount(self.frame, self.ctx)

    # ── 子类清理钩子（重写这个，不要重写 teardown）─────────────────────────
    def on_teardown(self):
        """子类清理：停线程/关串口/释放租约等。

        注意 teardown(reason='theme') 表示只是主题重建（会紧接着 mount），
        硬件会话这类需要跨主题保留的资源可以按 reason 区别处理。
        """

    def teardown(self, reason='page'):
        """统一清理：取消登记的定时器 + 退订事件 + 调子类 on_teardown()。"""
        self._mounted = False
        self._teardown_reason = reason
        ctx = self.ctx
        if ctx is not None:
            for tid in list(self._timers):
                self._timers.discard(tid)
                try:
                    ctx.after_cancel(tid)
                except Exception:
                    pass
            try:
                ctx.events.off_owner(self)
            except Exception:
                traceback.print_exc()
        try:
            self.on_teardown()
        except Exception:
            traceback.print_exc()

    # ── 状态快照（主题重建保留用户输入/数据；基类默认不保留）───────────────
    def snapshot(self):
        """返回需要在主题重建后恢复的状态（dict 或 None）。"""
        return None

    def state_keep(self, snapshot):
        """build() 之后调用，把 snapshot() 的状态恢复到新控件上。"""

    # ── 定时器：登记后由 teardown 统一取消 ─────────────────────────────────
    def after(self, ms, fn, *args):
        """页面定时器：自动登记，触发后自动注销；teardown 时统一 after_cancel。"""
        if self.ctx is None:
            return None
        holder = {}

        def _fire():
            self._timers.discard(holder.get('id'))
            try:
                fn(*args)
            except Exception:
                traceback.print_exc()

        tid = self.ctx.after(ms, _fire)
        holder['id'] = tid
        self._timers.add(tid)
        return tid

    def after_cancel(self, tid):
        if tid is None:
            return
        self._timers.discard(tid)
        if self.ctx is not None:
            self.ctx.after_cancel(tid)

    # ── 便捷封装 ───────────────────────────────────────────────────────────
    @property
    def link(self):
        return self.ctx.link

    @property
    def state_data(self):
        return (self._last_state or {}).get('data') or {}

    @property
    def flow(self):
        return (self._last_state or {}).get('flow') or {}

    def data(self, name, default=None):
        return self.ctx.data(name, default)

    def feat(self, name):
        """按 feature 名取 state 数据。"""
        return self.state_data.get(name) or {}

    def log(self, level, text):
        self.ctx.log(level, text, self.key)

    def warn(self, title, text):
        self.ctx.warn(title, text)

    def run(self, fn, *a, **kw):
        return self.ctx.run(fn, *a, **kw)

    def emit_action_done(self, text, level='info'):
        """动作成功后的统一日志。"""
        self.ctx.log(level, text, self.key)
