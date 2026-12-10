# -*- coding: utf-8 -*-
"""设备页：底盘 / OPS9 / R1 查找 / SSH 终端的统一容器。

旧页面不改内部实现，用 legacy.LegacyPage 包一层挂进来（group='device'）。
页面懒加载：点开哪个子页才创建那个旧 App，避免启动时同时初始化四路串口/SSH。
"""
import tkinter as tk
import traceback

import ui_theme as T
from core import ui
from core.page import Page
from core.registry import device_pages, page
from legacy import LegacyPage, install_serial_guard


@page('devices', '设备', order=40)
class DevicesPage(Page):
    """设备调试工具集合；连接板子仍走顶部连接条，这些页只管本机设备。"""

    NAV_W = 158

    def build(self, parent, ctx):
        parent.configure(bg=T.BG)
        self._metas = device_pages()
        self._built = {}
        self._current = None
        self._page_frames = {}

        head = tk.Frame(parent, bg=T.BG)
        head.pack(fill='x', padx=12, pady=(12, 6))
        tk.Label(head, text='设备调试', bg=T.BG, fg=T.TEXT_STRONG,
                 font=T.FONT_TITLE, anchor='w').pack(side='left')
        self._hint = ui.notice(
            head, '底盘电机直连本机串口；OPS9 已接到下位机，数据随底盘串口转发。'
                  'R1 查找、SSH 终端直连板子。', 'dim')
        self._hint.pack(side='left', fill='x', expand=True, padx=(12, 0))

        body = tk.Frame(parent, bg=T.BG)
        body.pack(fill='both', expand=True, padx=12, pady=(0, 12))
        body.rowconfigure(0, weight=1)
        body.columnconfigure(1, weight=1)
        self._body = body

        self._nav = tk.Frame(body, bg=T.BG_DEEP, width=self.NAV_W)
        self._nav.grid(row=0, column=0, sticky='ns', padx=(0, 10))
        self._nav.pack_propagate(False)
        self._nav_btns = {}

        self._content = tk.Frame(body, bg=T.BG)
        self._content.grid(row=0, column=1, sticky='nsew')
        self._content.rowconfigure(0, weight=1)
        self._content.columnconfigure(0, weight=1)

        if not self._metas:
            ui.label(self._content, '没有注册任何设备子页：检查 pages/devices.py',
                     fg=T.DANGER, bg=T.BG).pack(pady=40)
            return

        for meta in self._metas:
            holder = tk.Frame(self._content, bg=T.BG)
            holder.grid(row=0, column=0, sticky='nsew')
            self._page_frames[meta.key] = holder
            btn = tk.Button(
                self._nav, text=meta.title, anchor='w', relief='flat', bd=0,
                padx=14, pady=9, bg=T.BG_DEEP, fg=T.TEXT_DIM,
                activebackground=T.SURFACE, activeforeground=T.TEXT_STRONG,
                font=T.FONT_BODY, cursor='hand2', highlightthickness=0,
                command=lambda k=meta.key: self._select(k))
            btn.pack(fill='x', pady=(3, 0))
            self._nav_btns[meta.key] = btn
        tk.Label(self._nav, text='（第一次打开某页时才加载它）',
                 bg=T.BG_DEEP, fg=T.TEXT_GHOST, font=T.FONT_LBL,
                 wraplength=self.NAV_W - 20, justify='left').pack(
            side='bottom', fill='x', padx=12, pady=10)

        self._current = self._metas[0].key
        self._select(self._current)

    # ── 子页切换 / 懒加载 ───────────────────────────────────────────────────
    def _select(self, key):
        if key not in self._page_frames:
            return
        if self._current != key:
            self._hide_current()
        self._current = key
        page_obj = self._ensure(key)
        holder = self._page_frames[key]
        try:
            holder.tkraise()
        except Exception:
            pass
        for k, btn in self._nav_btns.items():
            active = (k == key)
            btn.configure(bg=T.SURFACE if active else T.BG_DEEP,
                          fg=T.ACCENT if active else T.TEXT_DIM)
        if page_obj is not None and hasattr(page_obj, 'on_show'):
            try:
                page_obj.on_show()
            except Exception:
                traceback.print_exc()

    def _hide_current(self):
        page_obj = self._built.get(self._current)
        if page_obj is not None and hasattr(page_obj, 'on_hide'):
            try:
                page_obj.on_hide()
            except Exception:
                traceback.print_exc()

    def _ensure(self, key):
        if key in self._built:
            return self._built[key]
        meta = next((m for m in self._metas if m.key == key), None)
        if meta is None:
            return None
        holder = self._page_frames[key]
        # 占位，避免用户以为界面卡死
        wait = ui.label(holder, '正在加载「%s」…' % meta.title, fg=T.TEXT_FAINT,
                        bg=T.BG)
        wait.pack(pady=30)
        try:
            page_obj = meta.cls()
            page_obj.mount(holder, self.ctx)
            self._built[key] = page_obj
            # 挂载成功后必须把占位提示撤掉，否则它会一直压在旧页面上面
            try:
                wait.destroy()
            except Exception:
                pass
            return page_obj
        except Exception:
            traceback.print_exc()
            detail = traceback.format_exc().strip().splitlines()[-1]
            try:
                wait.destroy()
            except Exception:
                pass
            ui.label(holder, '「%s」加载失败：\n%s\n\n这页通常是因为缺依赖或串口异常，'
                     '看控制台日志。' % (meta.title, detail),
                     fg=T.DANGER, bg=T.BG, justify='left').pack(pady=30)
            self.ctx.events.log('err', '设备子页「%s」加载失败：%s'
                                % (meta.title, detail), self.key)
            return None

    # ── 生命周期 ────────────────────────────────────────────────────────────
    def on_show(self):
        if self._current:
            self._ensure(self._current)

    def on_theme(self):
        # 不重建旧 App（会丢掉串口/SSH 会话），只让它们各自 restyle
        for page_obj in self._built.values():
            try:
                page_obj.on_theme()
            except Exception:
                traceback.print_exc()
        try:
            self._hint.set('底盘电机直连本机串口；OPS9 已接到下位机，数据随底盘串口转发。'
                           'R1 查找、SSH 终端直连板子。', 'dim')
            for k, btn in self._nav_btns.items():
                active = (k == self._current)
                btn.configure(bg=T.SURFACE if active else T.BG_DEEP,
                              fg=T.ACCENT if active else T.TEXT_DIM)
        except Exception:
            traceback.print_exc()

    def on_teardown(self):
        for page_obj in list(self._built.values()):
            try:
                page_obj.teardown()
            except Exception:
                traceback.print_exc()
        self._built.clear()


# ── 设备子页（group='device'）───────────────────────────────────────────────
# OPS9 已经接到下位机 USART2：它的数据由底盘串口转发上来（0x03），命令也经
# 底盘串口下发（0x04），所以两个页面需要互相找到对方的 App。
_apps = {}


def _feed_ops_text(text):
    """底盘页收到一条 OPS 文本行 → 交给 OPS 页解析显示。"""
    ops = _apps.get('dev.ops9')
    if ops is not None and getattr(ops, 'external', False):
        try:
            ops.feed_line(text)
        except Exception:
            traceback.print_exc()


def _send_ops_via_chassis(text):
    """OPS 页要发命令 → 通过底盘页的串口发 0x04 帧。"""
    motor = _apps.get('dev.motor')
    if motor is None:
        return False
    try:
        return bool(motor.send_ops_command(text))
    except Exception:
        traceback.print_exc()
        return False


@page('dev.motor', '底盘电机', order=10, group='device')
class MotorDevicePage(LegacyPage):
    module_name = 'rk_upper_gui'

    def _wire(self, ctx):
        install_serial_guard(self.app, '底盘电机',
                             lambda title, text: ctx.warn(title, text))
        _apps['dev.motor'] = self.app
        self.app.ops_text_cb = _feed_ops_text

    def on_teardown(self):
        if _apps.get('dev.motor') is self.app:
            _apps.pop('dev.motor', None)
        super().on_teardown()      # LegacyPage：shutdown 旧 App + 归还串口租约


@page('dev.ops9', 'OPS9 定位', order=20, group='device')
class Ops9DevicePage(LegacyPage):
    module_name = 'ops9_pc_page'

    def _wire(self, ctx):
        install_serial_guard(self.app, 'OPS9 定位',
                             lambda title, text: ctx.warn(title, text))
        _apps['dev.ops9'] = self.app
        # 不再自己开串口：跟随底盘页那条链路
        self.app.attach_chassis(_send_ops_via_chassis, '底盘电机串口')

    def on_teardown(self):
        if _apps.get('dev.ops9') is self.app:
            _apps.pop('dev.ops9', None)
        super().on_teardown()      # LegacyPage：shutdown 旧 App + 归还串口租约


@page('dev.board', 'R1 查找', order=30, group='device')
class BoardFinderDevicePage(LegacyPage):
    module_name = 'board_finder'


@page('dev.ssh', 'SSH 终端', order=40, group='device')
class SshDevicePage(LegacyPage):
    module_name = 'ssh_terminal'

    def _wire(self, ctx):
        """SSH 终端默认填上连接条里的板子地址，少敲一遍。"""
        try:
            cfg = dict(ctx.cfg or {})
            host = (cfg.get('host') or '').strip()
            user = (cfg.get('user') or '').strip() or None
            if host:
                self.app.set_host(host, user)
        except Exception:
            traceback.print_exc()
