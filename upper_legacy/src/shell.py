# -*- coding: utf-8 -*-
"""主窗口外壳（Shell）：头 / 连接条 / 导航 / 页面容器 / 页脚。

职责（页面一律不做这些）：
- 读页面注册表并把页面挂进来；group=main 进一级导航，group=device 由设备页收编；
- 连接条：SSH 隧道连板子 / 断开 / 状态灯 / 板端地址与版本；
- 统一 /api/v3/state 轮询（1s）并广播给页面；同一时刻只允许一个请求在飞；
- 统一错误提示：弹窗 + 日志 + 底部状态条；
- 主题切换、全屏、快捷键、窗口几何记忆。
"""
import json
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
import traceback

import ui_theme as T
from core import registry, ui
from core.events import EventBus
from core.link import (DEFAULT_HOST, BoardLink, ApiError, describe_error,
                       load_settings, save_settings)
from core.page import Ctx

APP_TITLE = '统一工业调试上位机'
APP_SUB = 'V3 · Shell + 页面注册表'
APP_VERSION = '3.0.0'
SETTINGS_FILE = 'shell_v3.json'
DEFAULT_GEOMETRY = '1520x940'


# ── 外壳自己的偏好（窗口/主题）─────────────────────────────────────────────
def _prefs_path():
    base = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~'),
                        'UnifiedUpper')
    try:
        os.makedirs(base, exist_ok=True)
    except Exception:
        pass
    return os.path.join(base, SETTINGS_FILE)


def load_prefs():
    data = {'theme': 'dark', 'fullscreen': False, 'geometry': '',
            'auto_connect': True}
    path = _prefs_path()
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            saved = json.load(fh)
        if isinstance(saved, dict):
            data.update({k: v for k, v in saved.items() if k in data})
    except Exception:
        pass
    if data.get('theme') not in ('dark', 'light'):
        data['theme'] = 'dark'
    return data


def save_prefs(**values):
    data = load_prefs()
    data.update({k: v for k, v in values.items()
                 if k in ('theme', 'fullscreen', 'geometry', 'auto_connect')})
    try:
        with open(_prefs_path(), 'w', encoding='utf-8') as fh:
            json.dump(data, fh, ensure_ascii=False, indent=1)
    except Exception:
        pass
    return data


class Shell:
    """主窗口外壳；页面只能通过 Ctx 与它交互。"""

    def __init__(self, root, *, force_mock=False, mock=None, auto_connect=None):
        self.root = root
        self.prefs = load_prefs()
        self.force_mock = bool(force_mock)
        self.mock_hint = mock
        self.auto_connect = (self.prefs.get('auto_connect', True)
                             if auto_connect is None else bool(auto_connect))

        self.events = EventBus()
        self.link = BoardLink(on_event=self._on_link_log,
                              force_mock=self.force_mock,
                              settings=load_settings())
        self.link.set_dispatcher(self.post)
        self.cfg = dict(self.link.settings)
        self.ctx = Ctx(shell=self, link=self.link, events=self.events,
                       cfg=self.cfg, window=root)
        self.pages = {}
        self.metas = {}
        self._nav_items = {}
        self.current = None
        self._connected_once = False
        self._connecting = False
        self._poll_busy = False
        self._poll_fail = 0
        self._poll_after = None
        self._tick_after = None
        self._drain_after = None
        self._ui_queue = queue.Queue()
        self._closing = False
        self._destroyed = False

        root.title('%s · %s' % (APP_TITLE, APP_SUB))
        root.minsize(1180, 760)
        self._restore_geometry()

        self._build_chrome()
        self._mount_pages()
        self._bind_shortcuts()
        root.protocol('WM_DELETE_WINDOW', self.shutdown)
        try:
            T.set_icon(root)
            T.dark_titlebar(root, dark=(T.palette_name() == 'dark'))
        except Exception:
            pass

        self.events.on('log', lambda level, text, where='': None)
        self._drain()
        self._schedule_tick()
        self._start_poll()

        if self.prefs.get('fullscreen'):
            self.root.after(120, lambda: self.set_fullscreen(True))
        if self.auto_connect:
            self.root.after(260, lambda: self.connect(silent=True))

    # ── 跨线程投递 ──────────────────────────────────────────────────────────
    def post(self, fn, *args):
        """后台线程 → Tk 主线程的唯一入口（link 的 dispatcher 就是它）。"""
        if self._closing or fn is None:
            return
        self._ui_queue.put((fn, args))

    def _drain(self):
        if self._closing:
            return
        now = time.time()
        while True:
            try:
                fn, args = self._ui_queue.get_nowait()
            except queue.Empty:
                break
            try:
                fn(*args)
            except Exception:
                traceback.print_exc()
            if time.time() - now > 0.25:   # 别让一帧被队列拖太久
                break
        self._drain_after = self.root.after(35, self._drain)

    def _on_link_log(self, level, text):
        """link 从后台线程发来的日志 → 投递回主线程。"""
        self.post(self._log_ui, level, text)

    def _log_ui(self, level, text):
        self.events.log(level, text, 'link')
        self._sync_footer_log(level, text)

    # ── 界面搭建 ────────────────────────────────────────────────────────────
    def _build_chrome(self):
        self._build_header()
        self._build_connbar()
        self._build_nav()
        self._build_footer()
        self._build_body()

    def _build_header(self):
        head = tk.Frame(self.root, bg=T.BG_DEEP, height=62)
        head.pack(side='top', fill='x')
        head.pack_propagate(False)
        self.header = head

        bar = tk.Frame(head, bg=T.ACCENT, width=4, height=34)
        bar.pack(side='left', padx=(16, 10), pady=14)
        bar.pack_propagate(False)
        titles = tk.Frame(head, bg=T.BG_DEEP)
        titles.pack(side='left', pady=10)
        tk.Label(titles, text=APP_TITLE, bg=T.BG_DEEP, fg=T.TEXT_STRONG,
                 font=T.FONT_TITLE_L, anchor='w').pack(anchor='w')
        tk.Label(titles, text=APP_SUB, bg=T.BG_DEEP, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(anchor='w')

        # 右侧：时钟 / 主题 / 全屏
        self.clock_lbl = tk.Label(head, text='--:--:--', bg=T.BG_DEEP,
                                  fg=T.TEXT_DIM, font=T.FONT_MONO_S)
        self.clock_lbl.pack(side='right', padx=(10, 16))
        self.full_btn = ui.button(head, '全屏', self.toggle_fullscreen,
                                  kind='ghost')
        self.full_btn.pack(side='right', padx=4, pady=14)
        self.theme_var = tk.StringVar(value=T.palette_name())
        for name, label in (('dark', '暗色'), ('light', '亮色')):
            rb = tk.Radiobutton(head, text=label, value=name,
                                variable=self.theme_var,
                                command=lambda n=name: self.set_theme(n),
                                bg=T.BG_DEEP, fg=T.TEXT_DIM,
                                activebackground=T.BG_DEEP,
                                activeforeground=T.TEXT_STRONG,
                                selectcolor=T.SURFACE,
                                font=T.FONT_BTN, bd=0, highlightthickness=0,
                                cursor='hand2', indicatoron=0, padx=10, pady=4)
            rb.pack(side='right', padx=2, pady=14)

    def _build_connbar(self):
        bar = tk.Frame(self.root, bg=T.SURFACE_ALT, height=44)
        bar.pack(side='top', fill='x')
        bar.pack_propagate(False)
        self.connbar = bar

        # 状态灯
        self.conn_dot = tk.Canvas(bar, width=14, height=14, bg=T.SURFACE_ALT,
                                  highlightthickness=0)
        self.conn_dot.pack(side='left', padx=(16, 4), pady=15)
        self._dot_id = self.conn_dot.create_oval(2, 2, 12, 12,
                                                 fill=T.TEXT_FAINT, outline='')
        self.conn_lbl = tk.Label(bar, text='未连接', bg=T.SURFACE_ALT,
                                 fg=T.TEXT_DIM, font=T.FONT_STATUS)
        self.conn_lbl.pack(side='left', padx=(0, 12))

        # 板子地址
        tk.Label(bar, text='板子 IP', bg=T.SURFACE_ALT, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left', padx=(4, 4))
        self.host_var = tk.StringVar(value=self.cfg.get('host', '')
                                     or DEFAULT_HOST)
        self.host_entry = tk.Entry(bar, textvariable=self.host_var, width=16,
                                   bg=T.BG_DEEP, fg=T.TEXT,
                                   insertbackground=T.TEXT,
                                   relief='flat', bd=4, font=T.FONT_MONO_S)
        self.host_entry.pack(side='left', padx=(0, 8))

                # 模拟板端只对本次运行有效：不读持久化值，避免下次打开莫名其妙进了模拟模式
        self.mock_var = tk.BooleanVar(value=bool(self.link.force_mock))
        self.mock_chk = tk.Checkbutton(
            bar, text='模拟板端', variable=self.mock_var, bg=T.SURFACE_ALT,
            fg=T.TEXT_FAINT, activebackground=T.SURFACE_ALT,
            selectcolor=T.SURFACE, font=T.FONT_LBL, bd=0,
            highlightthickness=0, cursor='hand2',
            command=self._on_mock_toggle)
        self.mock_chk.pack(side='left', padx=(0, 8))

        self.conn_btn = ui.button(bar, '连接', self.connect, kind='primary',
                                  width=6)
        self.conn_btn.pack(side='left', padx=3)
        self.disc_btn = ui.button(bar, '断开', self.disconnect, kind='ghost',
                                  width=5)
        self.disc_btn.pack(side='left', padx=3)

        # 右侧：板端信息 + 画面/识别小灯
        self.board_lbl = tk.Label(bar, text='板端：未连接', bg=T.SURFACE_ALT,
                                  fg=T.TEXT_FAINT, font=T.FONT_LBL_S)
        self.board_lbl.pack(side='right', padx=(8, 16))
        self.vis_dot, self.vis_lbl = self._mini_dot(bar, '画面')
        self.cal_dot, self.cal_lbl = self._mini_dot(bar, '六色')

    def _mini_dot(self, parent, text):
        lbl = tk.Label(parent, text=text, bg=T.SURFACE_ALT, fg=T.TEXT_FAINT,
                       font=T.FONT_LBL_S)
        lbl.pack(side='right', padx=(2, 8))
        cv = tk.Canvas(parent, width=10, height=10, bg=T.SURFACE_ALT,
                       highlightthickness=0)
        cv.pack(side='right', pady=17)
        dot = cv.create_oval(1, 1, 9, 9, fill=T.TEXT_FAINT, outline='')
        return (cv, dot), lbl

    def _build_nav(self):
        nav = tk.Frame(self.root, bg=T.BG_DEEP, height=42)
        nav.pack(side='top', fill='x')
        nav.pack_propagate(False)
        self.nav = nav
        for meta in registry.main_pages():
            cell = tk.Frame(nav, bg=T.BG_DEEP)
            cell.pack(side='left', padx=(4, 0), pady=(6, 0))
            btn = tk.Button(cell, text=meta.title, command=lambda k=meta.key: self.show(k),
                            bg=T.BG_DEEP, fg=T.TEXT_DIM,
                            activebackground=T.BG_DEEP,
                            activeforeground=T.TEXT_STRONG,
                            relief='flat', bd=0, padx=18, pady=6,
                            font=T.FONT_BODY, cursor='hand2',
                            highlightthickness=0)
            btn.pack()
            underline = tk.Frame(cell, bg=T.BG_DEEP, height=2)
            underline.pack(fill='x')
            self._nav_items[meta.key] = (btn, underline, meta)
        tk.Frame(nav, bg=T.BORDER_SOFT, height=1).pack(side='bottom', fill='x')

    def _build_body(self):
        body = tk.Frame(self.root, bg=T.BG)
        body.pack(side='top', fill='both', expand=True)
        body.rowconfigure(0, weight=1)
        body.columnconfigure(0, weight=1)
        self.body = body

    def _build_footer(self):
        foot = tk.Frame(self.root, bg=T.BG_DEEP, height=30)
        foot.pack(side='bottom', fill='x')
        foot.pack_propagate(False)
        self.footer = foot
        self.status = ui.notice(foot, '就绪：点“连接”建立 SSH 隧道后开始轮询板端状态', 'dim')
        self.status.pack(side='left', fill='x', expand=True, padx=(10, 10), pady=5)
        hint = ('Ctrl+1~5 切页 · Ctrl-T 换主题 · F11 全屏 · '
                'Ctrl-R 重连 · 上位机 v%s' % APP_VERSION)
        tk.Label(foot, text=hint, bg=T.BG_DEEP, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='right', padx=12)

    # ── 页面挂载 ────────────────────────────────────────────────────────────
    def _mount_pages(self):
        metas = registry.discover()
        if not metas:
            ui.label(self.body, '没有发现任何页面：检查 src/pages/ 下是否有 @page 注册',
                     fg=T.DANGER, bg=T.BG).pack(pady=40)
            self.set_status('没有发现页面模块', 'err')
            return
        registry.discover()  # 再取一次保证排序稳定
        order = [m for m in registry.main_pages()]
        for meta in order:
            holder = tk.Frame(self.body, bg=T.BG)
            holder.grid(row=0, column=0, sticky='nsew')
            try:
                page = meta.cls()
                page.mount(holder, self.ctx)
                self.pages[meta.key] = page
                self.metas[meta.key] = meta
                self.events  # noqa: B018
                page.on_event({'topic': 'conn', 'connected': False,
                               'mock': self.link.mock_mode})
            except Exception:
                traceback.print_exc()
                ui.label(holder, '页面「%s」加载失败：\n%s'
                         % (meta.title, traceback.format_exc().strip().splitlines()[-1]),
                         fg=T.DANGER, bg=T.BG, justify='left').pack(pady=30)
        if self.pages:
            first = next(iter(self.pages))
            self.show(first)

    def _page_holder(self, key):
        page = self.pages.get(key)
        return page.frame if page is not None else None

    # ── 导航 ────────────────────────────────────────────────────────────────
    def show(self, key, action=None):
        page = self.pages.get(key)
        if page is None:
            self.set_status('没有这个页面：%s' % key, 'warn')
            return False
        meta = self.metas.get(key)
        if meta is not None and self._requires_unmet(meta):
            self.set_status('页面「%s」需要的板端模块没上线，先检查板端版本' % meta.title,
                            'warn')
            return False
        try:
            page.frame.tkraise()
        except Exception:
            return False
        if self.current != key:
            self.current = key
            self._paint_nav()
            for other_key, other in self.pages.items():
                if other_key != key and hasattr(other, 'on_hide'):
                    try:
                        other.on_hide()
                    except Exception:
                        traceback.print_exc()
            if hasattr(page, 'on_show'):
                try:
                    page.on_show()
                except Exception:
                    traceback.print_exc()
        if action and hasattr(page, 'goto_action'):
            try:
                page.goto_action(action)
            except Exception:
                traceback.print_exc()
        return True

    def goto(self, key, action=None):
        return self.show(key, action)

    def _paint_nav(self):
        for key, (btn, underline, _meta) in self._nav_items.items():
            active = (key == self.current)
            disabled = self._requires_unmet(_meta)
            btn.configure(fg=T.ACCENT if active else
                          (T.TEXT_FAINT if disabled else T.TEXT_DIM),
                          bg=T.SURFACE if active else T.BG_DEEP,
                          activebackground=T.SURFACE if active else T.BG_DEEP,
                          state='disabled' if disabled else 'normal')
            underline.configure(bg=T.ACCENT if active else T.BG_DEEP)

    def _requires_unmet(self, meta):
        feats = self.link.manifest.get('features') if self.link.manifest else None
        if not feats:
            return False
        names = {f.get('name') for f in feats if isinstance(f, dict)}
        return any(r not in names for r in (meta.requires or ()))

    # ── 连接 ────────────────────────────────────────────────────────────────
    def _sync_cfg(self):
        """P1-3：Ctx.cfg 与 link.settings 保持同一份 dict（原地更新，不换对象）。

        旧实现 `self.cfg = dict(self.link.settings)` 每次都换新 dict，页面 Ctx.cfg
        仍指向旧的启动配置，二维码页等读到的 host/stream_port 永远是旧值。
        """
        try:
            self.cfg.clear()
            self.cfg.update(self.link.settings)
        except Exception:
            traceback.print_exc()

    def connect(self, silent=False):
        if self._closing:
            return
        if self._connecting:
            return
        if self.link.connected:
            self._poll_now()
            return
        host = (self.host_var.get() or '').strip()
        if not host:
            self.warn('还没填板子地址', '先填板子 IP（默认 10.128.203.46）再点连接。')
            return
        mock = bool(self.mock_var.get())
        self._connecting = True
        self._set_conn_ui('connecting')
        self.conn_btn.configure(text='连接中…')
        self.set_status('正在连接板子 %s%s…' % (host, '（模拟）' if mock else ''), 'info')
        self.link.submit(self.link.connect, host=host, mock=mock,
                         label='连接板子', on_done=self._on_connect_ok,
                         on_error=self._on_connect_err)

    def _on_connect_ok(self, info):
        self._connecting = False
        self._sync_cfg()             # P1-3：原地同步 Ctx.cfg
        self._connected_once = True
        self.conn_btn.configure(text='连接')
        self._set_conn_ui('ok')
        self._update_board_label()
        self._gate_nav()
        self.events.conn({'connected': True, 'mock': self.link.mock_mode,
                          'host': info.get('host', ''), 'version': info.get('version', '')})
        for page in self.pages.values():
            try:
                page.on_event({'topic': 'conn', 'connected': True,
                               'mock': self.link.mock_mode})
            except Exception:
                traceback.print_exc()
        if self.link.mock_mode:
            self.events.log('warn', '当前是「模拟板端」：状态/参数/标定都是抓包快照，'
                                    '不是真板数据；要连真板请取消勾选后重连。', 'shell')
            self.set_status('已连接模拟板端（快照数据，不是真板）· v%s' %
                            info.get('version', ''), 'warn')
        else:
            self.set_status('已连上板子 %s · 协议 v%d · v%s · %d 个模块'
                            % (info.get('host', ''), self.link.proto,
                               info.get('version', ''), info.get('features', 0)), 'ok')
        save_settings(**self.link.settings)
        self._poll_now()

    def _on_connect_err(self, err):
        self._connecting = False
        self.conn_btn.configure(text='连接')
        self._set_conn_ui('err', describe_error(err))
        self.report_error(err, '连接板子')

    def disconnect(self):
        if self._closing:
            return
        if not self.link.connected and not self._connecting:
            self.set_status('本来就没连板子', 'dim')
            return
        if messagebox.askyesno('断开板子', '要断开和板子的连接吗？', parent=self.root):
            self.link.submit(self.link.disconnect, quiet=False, label='断开板子',
                             on_done=lambda _r: self._after_disconnect(),
                             on_error=lambda e: self.report_error(e, '断开板子'))

    def _after_disconnect(self):
        self._sync_cfg()
        self._set_conn_ui('off')
        self._update_board_label()
        self._gate_nav()
        self.events.conn({'connected': False})
        for page in self.pages.values():
            try:
                page.on_event({'topic': 'conn', 'connected': False})
            except Exception:
                traceback.print_exc()
        self.set_status('已断开板子', 'dim')

    def _set_conn_ui(self, state, detail=''):
        colors = {'off': T.TEXT_FAINT, 'connecting': T.WARNING,
                  'ok': T.SUCCESS, 'err': T.DANGER}
        self.conn_dot.itemconfigure(self._dot_id,
                                    fill=colors.get(state, T.TEXT_FAINT))
        text = {'off': '未连接', 'connecting': '连接中…',
                'ok': '已连接', 'err': '连接失败'}.get(state, '未连接')
        self.conn_lbl.configure(text=text,
                                fg=T.SUCCESS if state == 'ok' else (
                                    T.DANGER if state == 'err' else T.TEXT_DIM))
        self.disc_btn.configure(state='normal' if state == 'ok' else 'disabled')

    def _update_board_label(self):
        info = self.link.info()
        if not info.get('connected'):
            self.board_lbl.configure(text='板端：未连接', fg=T.TEXT_FAINT)
            return
        rebuilds = int(info.get('rebuild_count') or 0)
        tail = (' ｜ 链路降级·重建中' if info.get('degraded') else
                (' ｜ 隧道重建 %d 次' % rebuilds if rebuilds else ''))
        if info.get('mock'):
            text = '板端：模拟数据（没连真板）· v%s · %d 个模块%s' % (
                info.get('version', ''), info.get('features', 0), tail)
            self.board_lbl.configure(text=text, fg=T.WARNING)
            return
        text = '板端：%s · v%s · %d 个模块%s' % (info.get('host', ''),
                                           info.get('version', ''),
                                           info.get('features', 0), tail)
        self.board_lbl.configure(
            text=text, fg=T.WARNING if info.get('degraded') else T.TEXT_DIM)

    def _on_mock_toggle(self):
        if self.link.connected:
            self.set_status('已连着板子：要切换真板/模拟，请先「断开」再重连', 'warn')
            return
        if self.mock_var.get():
            self.set_status('已勾选「模拟板端」：点「连接」后看到的是快照数据（不连真板）', 'warn')
        else:
            self.set_status('已取消「模拟板端」：点「连接」连真板', 'dim')

    # ── 状态轮询 ────────────────────────────────────────────────────────────
    def _start_poll(self):
        self._poll_after = self.root.after(1000, self._poll_state)

    def _poll_now(self):
        try:
            if self._poll_after is not None:
                self.root.after_cancel(self._poll_after)
        except Exception:
            pass
        self._poll_after = self.root.after(60, self._poll_state)

    def _poll_state(self):
        if self._closing:
            return
        interval = 1000
        try:
            if self.link.connected and not self._poll_busy:
                self._poll_busy = True
                self.link.submit(self.link.refresh_state, label='刷新状态',
                                 on_done=self._on_state_ok,
                                 on_error=self._on_state_err)
        except Exception:
            traceback.print_exc()
        self._poll_after = self.root.after(interval, self._poll_state)

    def _on_state_ok(self, state):
        self._poll_busy = False
        self._poll_fail = 0
        if not isinstance(state, dict):
            return
        self._apply_state(state)

    def _on_state_err(self, err):
        self._poll_busy = False
        self._poll_fail += 1
        text = describe_error(err)
        # 轮询失败不弹窗（会烦），状态条 + 日志 说清原因
        self._set_conn_ui('err' if self._poll_fail >= 3 else 'connecting', text)
        if self.link.degraded:
            self.set_status('链路降级：后台正在重建隧道（已重建 %d 次），'
                            '失败原因：%s' % (self.link.rebuild_count, text), 'warn')
        else:
            self.set_status('刷新板端状态失败：%s' % text, 'warn')
        self.events.log('warn', '刷新板端状态失败：%s' % text, 'shell')
        self._update_board_label()
        if self._poll_fail == 3:
            self.events.log('err', '连续 3 次拿不到板端状态，检查板子电源/网线/服务',
                            'shell')

    def _apply_state(self, state):
        self.ctx.state = state
        self.ctx.manifest = self.link.manifest or {}
        self.ctx.features = self.ctx.manifest.get('features') or []
        self.events.state(state)

        data = state.get('data') or {}
        conn = data.get('connection') or {}
        det = data.get('detection') or {}
        cal = data.get('calibration') or {}
        # 小灯：画面 / 六色
        ok_vis = bool(conn.get('online'))
        self._paint_mini(self.vis_dot, T.SUCCESS if ok_vis else T.TEXT_FAINT)
        try:
            kept, exp = int(det.get('kept') or 0), int(det.get('expected') or 6)
        except Exception:
            kept, exp = 0, 6
        self._paint_mini(self.cal_dot, T.SUCCESS if kept >= exp else T.WARNING)
        self._update_board_label()
        if self.link.connected:
            self._set_conn_ui('ok')
        # 广播给页面（单个页面报错不影响其他页）
        for key, page in self.pages.items():
            try:
                page.on_state(state)
            except Exception:
                traceback.print_exc()
                self.events.log('err', '页面「%s」渲染状态出错（见控制台）' % key, 'shell')
        self._gate_nav()
        self.set_status(self._state_line(conn, det, cal), 'dim' if ok_vis else 'warn')

    def _state_line(self, conn, det, cal):
        bits = []
        if conn:
            fps = conn.get('fps')
            bits.append('画面 %s fps' % ('--' if fps is None else fps))
            frames = conn.get('frames') or {}
            if frames.get('in') is not None:
                bits.append('帧 %s/%s' % (frames.get('done'), frames.get('in')))
        if det:
            bits.append('识别 %s/%s' % (det.get('kept'), det.get('expected')))
        if cal:
            bits.append('标定%s' % ('已应用' if cal.get('applied') else '未应用'))
        warn = (self.ctx.state or {}).get('warnings') or []
        text = ' · '.join(bits) or '板端在线'
        if warn:
            text += ' · 注意：' + str(warn[0])
        return text

    def _paint_mini(self, pair, color):
        cv, dot = pair
        try:
            cv.itemconfigure(dot, fill=color)
        except Exception:
            pass

    def _gate_nav(self):
        self._paint_nav()
        feats = self.link.manifest.get('features') if self.link.manifest else None
        if not feats:
            return
        for meta_key, (btn, underline, meta) in self._nav_items.items():
            if self._requires_unmet(meta) and meta_key in self.pages:
                self.events.log('warn', '板端没有「%s」模块，页面「%s」暂时不可用'
                                % ('/'.join(meta.requires), meta.title), 'shell')

    # ── 统一提示 ────────────────────────────────────────────────────────────
    def report_error(self, err, label='', popup=True):
        text = describe_error(err) if not isinstance(err, str) else err
        action = getattr(err, 'action', '') or ''
        title = ('%s失败' % label) if label else '操作失败'
        full = text + (('\n\n怎么办：%s' % action) if action else '')
        self.set_status('%s：%s' % (title, text), 'err')
        self.events.log('error', '%s：%s' % (title, text) + (
            '（%s）' % action if action else ''), 'shell')
        if popup and not self._closing:
            try:
                messagebox.showerror(title, full, parent=self.root)
            except Exception:
                pass

    def warn(self, title, text):
        self.set_status('%s：%s' % (title, text), 'warn')
        self.events.log('warn', '%s：%s' % (title, text), 'shell')
        if not self._closing:
            try:
                messagebox.showwarning(title, text, parent=self.root)
            except Exception:
                pass

    def ask(self, title, text):
        try:
            return messagebox.askyesno(title, text, parent=self.root)
        except Exception:
            return False

    def set_status(self, text, level='dim'):
        try:
            self.status.set(text, level)
        except Exception:
            pass

    def _sync_footer_log(self, level, text):
        lv = {'error': 'err', 'err': 'err', 'warn': 'warn',
              'ok': 'ok', 'info': 'info', 'debug': 'dim'}.get(level, 'dim')
        if lv in ('err', 'warn', 'ok'):
            self.set_status(text, lv)

    # ── 主题 / 全屏 / 快捷键 ────────────────────────────────────────────────
    def set_theme(self, name):
        if name not in ('dark', 'light') or name == T.palette_name():
            return
        try:
            T.set_palette(name)
            T.rebuild_fonts()
            legacy = [sys.modules[m] for m in (
                'rk_upper_gui', 'ops9_pc_page', 'board_finder',
                'ssh_terminal', 'qr_maker') if m in sys.modules]
            if legacy:
                T.refresh_module_aliases(legacy)
            T.apply_theme(self.root)
            T.remap_widgets(self.root)
        except Exception:
            traceback.print_exc()
        for page in self.pages.values():
            try:
                page.on_theme()
            except Exception:
                traceback.print_exc()
        self.theme_var.set(name)
        self.prefs = save_prefs(theme=name)
        try:
            T.set_icon(self.root)
            T.dark_titlebar(self.root, dark=(name == 'dark'))
        except Exception:
            pass
        self.set_status('已切换为%s主题' % ('暗色' if name == 'dark' else '亮色'), 'dim')

    def toggle_fullscreen(self):
        self.set_fullscreen(self.root.state() != 'fullscreen')

    def set_fullscreen(self, on):
        try:
            self.root.state('fullscreen' if on else 'normal')
        except Exception:
            self.root.attributes('-fullscreen', bool(on))
        self.full_btn.configure(text='退出全屏' if on else '全屏')
        self.prefs = save_prefs(fullscreen=bool(on))

    def _bind_shortcuts(self):
        r = self.root
        r.bind_all('<Control-Tab>', lambda e: self._cycle(1))
        r.bind_all('<Control-Shift-Tab>', lambda e: self._cycle(-1))
        for i in range(1, 10):
            r.bind_all('<Control-Key-%d>' % i,
                       lambda e, i=i: self._choose(i))
        r.bind_all('<F11>', lambda e: self.toggle_fullscreen())
        r.bind_all('<Control-t>', lambda e: self.set_theme(
            'light' if T.palette_name() == 'dark' else 'dark'))
        r.bind_all('<Control-r>', lambda e: self.connect())
        r.bind_all('<Escape>', lambda e: self._escape())

    def _escape(self):
        if self.root.state() == 'fullscreen':
            self.set_fullscreen(False)

    def _cycle(self, step):
        keys = list(self.pages.keys())
        if not keys:
            return
        try:
            idx = keys.index(self.current)
        except ValueError:
            idx = 0
        self.show(keys[(idx + step) % len(keys)])

    def _choose(self, n):
        keys = list(self.pages.keys())
        if 1 <= n <= len(keys):
            self.show(keys[n - 1])

    # ── 时钟 / 清理 / 运行 ──────────────────────────────────────────────────
    def _schedule_tick(self):
        self._tick_after = self.root.after(500, self._tick)

    def _tick(self):
        if self._closing:
            return
        try:
            self.clock_lbl.configure(text=time.strftime('%H:%M:%S'))
        except Exception:
            pass
        self._tick_after = self.root.after(500, self._tick)

    def _restore_geometry(self):
        geo = self.prefs.get('geometry') or DEFAULT_GEOMETRY
        try:
            self.root.geometry(geo)
        except Exception:
            self.root.geometry(DEFAULT_GEOMETRY)

    def _save_geometry(self):
        try:
            if self.root.state() == 'normal':
                self.prefs = save_prefs(geometry=self.root.geometry())
        except Exception:
            pass

    def shutdown(self):
        """关窗：置 closing → 停 UI 轮询/页面 → 后台 disconnect（3s 硬超时）→ destroy。

        P0-6：旧实现同步 disconnect（SSH 隧道 terminate+wait 最多 3s、线程池任务
        还在跑）关窗可能卡 15s+。现在网络动作全部挪到后台线程，UI 用 after 轮询
        收尾，最多等 3s。
        """
        if self._closing:
            return
        self._closing = True
        self._destroyed = False
        for tid in (self._poll_after, self._tick_after, self._drain_after):
            try:
                if tid is not None:
                    self.root.after_cancel(tid)
            except Exception:
                pass
        self._poll_after = self._tick_after = self._drain_after = None
        # 页面先收拾自己的线程/串口/定时器（都在主线程，很快）
        for page in list(self.pages.values()):
            try:
                page.teardown()
            except Exception:
                traceback.print_exc()
        try:
            self._save_geometry()
            save_prefs(theme=T.palette_name())
        except Exception:
            traceback.print_exc()

        done = threading.Event()

        def _worker():
            try:
                self.link.disconnect(quiet=True)
            except Exception:
                traceback.print_exc()
            try:
                self.link.cancel_all()
            except Exception:
                traceback.print_exc()
            done.set()

        threading.Thread(target=_worker, name='shell-shutdown',
                         daemon=True).start()
        deadline = time.monotonic() + 3.0

        def _finish():
            if not done.is_set() and time.monotonic() < deadline:
                try:
                    self.root.after(50, _finish)
                except Exception:
                    self._destroy()
                return
            self._destroy()

        try:
            self.root.after(0, _finish)
        except Exception:
            self._destroy()

    def _destroy(self):
        if self._destroyed:
            return
        self._destroyed = True
        try:
            self.link.shutdown()      # 幂等：隧道已断，只收线程池
        except Exception:
            traceback.print_exc()
        try:
            self.root.destroy()
        except Exception:
            pass

    def run(self):
        self.root.mainloop()
