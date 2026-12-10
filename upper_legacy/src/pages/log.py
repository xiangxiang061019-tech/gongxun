# -*- coding: utf-8 -*-
"""日志页：整个上位机的事件流（连接/动作/错误）都在这里，可筛选、搜索、保存。

日志来源只有 EventBus（ctx.events.log），页面不自己去问 link 要日志。

生命周期（P0-2）：订阅带 owner=self，teardown 时由 Page 基类统一
events.off_owner(self) 退订；主题重建时 base.on_theme → snapshot → teardown →
mount → state_keep，日志内容/筛选条件都保留，且不会重复订阅/重复插入。
Text 控件插入后按 MAX_LINES 同步裁剪（P1-1），避免长时间运行无限增长。
"""
import time
import tkinter as tk
from tkinter import filedialog

import ui_theme as T
from core import ui
from core.page import Page, in_main_thread
from core.registry import page

MAX_LINES = 3000
LEVELS = ('all', 'info', 'ok', 'warn', 'err')
_LEVEL_GROUP = {'error': 'err', 'warn': 'warn', 'warning': 'warn',
                'ok': 'ok', 'info': 'info', 'debug': 'debug'}
_GROUP_LABEL = {'err': '错误', 'warn': '警告', 'ok': '成功',
                'info': '信息', 'debug': '调试'}


@page('log', '日志', order=90)
class LogPage(Page):
    """全部日志 + 高级筛选；出错时优先来这里看完整上下文。"""

    def __init__(self):
        super().__init__()
        self._lines = []          # [(ts, level, text, where)]，跨主题重建保留
        self._paused = False

    def build(self, parent, ctx):
        parent.configure(bg=T.BG)
        self._level = tk.StringVar(value='all')
        self._search = tk.StringVar()

        bar = tk.Frame(parent, bg=T.SURFACE_ALT)
        bar.pack(fill='x', padx=12, pady=(12, 6))

        tk.Label(bar, text='级别', bg=T.SURFACE_ALT, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left', padx=(4, 6))
        for value, text in (('all', '全部'), ('info', '信息'),
                            ('ok', '成功'), ('warn', '警告'), ('err', '错误')):
            tk.Radiobutton(bar, text=text, value=value, variable=self._level,
                           command=self._render, bg=T.SURFACE_ALT,
                           fg=T.TEXT_DIM, activebackground=T.SURFACE_ALT,
                           activeforeground=T.TEXT_STRONG,
                           selectcolor=T.SURFACE, font=T.FONT_BTN, bd=0,
                           highlightthickness=0, cursor='hand2',
                           indicatoron=0, padx=8, pady=3).pack(side='left', padx=2)

        tk.Label(bar, text='搜索', bg=T.SURFACE_ALT, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left', padx=(14, 4))
        entry = tk.Entry(bar, textvariable=self._search, width=20, bg=T.BG_DEEP,
                         fg=T.TEXT, insertbackground=T.TEXT, relief='flat',
                         bd=4, font=T.FONT_MONO_S)
        entry.pack(side='left')
        entry.bind('<Return>', lambda e: self._render())
        self._search.trace_add('write', lambda *a: self._render())

        # 右侧按钮
        ui.button(bar, '保存…', self._save, kind='ghost').pack(side='right', padx=3)
        ui.button(bar, '复制', self._copy, kind='ghost').pack(side='right', padx=3)
        ui.button(bar, '清空', self._clear, kind='ghost').pack(side='right', padx=3)
        self.pause_btn = ui.button(bar, '暂停滚动', self._toggle_pause, kind='ghost')
        self.pause_btn.pack(side='right', padx=3)

        frame, self.text = ui.log_text(parent, height=24)
        frame.pack(fill='both', expand=True, padx=12, pady=(0, 4))
        for tag, color in (('err', T.DANGER), ('warn', T.WARNING),
                           ('ok', T.SUCCESS), ('info', T.TEXT),
                           ('debug', T.TEXT_FAINT)):
            self.text.tag_configure(tag, foreground=color)

        self.foot = ui.notice(parent, '共 0 条 · 错误 0 · 警告 0', 'dim')
        self.foot.pack(fill='x', padx=12, pady=(0, 10))

        # 订阅带 owner：teardown 时基类 events.off_owner(self) 一次性退订
        ctx.events.on('log', self._on_log, owner=self)
        self._render()

    # ── 主题重建状态保留（P0-2：替代旧的 getattr/hasattr 状态抢救）─────────
    def snapshot(self):
        return {'lines': list(self._lines), 'paused': self._paused,
                'level': self._level.get() if getattr(self, '_level', None) else 'all',
                'search': self._search.get() if getattr(self, '_search', None) else ''}

    def state_keep(self, snap):
        if not snap:
            return
        self._lines = list(snap.get('lines') or [])
        self._paused = bool(snap.get('paused'))
        try:
            self._level.set(snap.get('level') or 'all')
            self._search.set(snap.get('search') or '')
            if self._paused:
                self.pause_btn.configure(text='继续滚动')
        except Exception:
            pass
        self._render()

    # ── 事件 ────────────────────────────────────────────────────────────────
    def _on_log(self, level, text, where=''):
        if not in_main_thread():
            # 后台线程：只投递回主线程，不碰 Tk（P0-1）
            self.ctx.call_soon(self._on_log, level, text, where)
            return
        level = _LEVEL_GROUP.get(str(level), 'info')
        self._lines.append((time.strftime('%H:%M:%S'), level, str(text),
                            str(where or '')))
        if len(self._lines) > MAX_LINES:
            self._lines = self._lines[-MAX_LINES:]
        self._append_line(self._lines[-1])
        self._render_counts()

    def _match(self, line):
        if self._level.get() != 'all' and line[1] != self._level.get():
            return False
        q = (self._search.get() or '').strip().lower()
        if q and q not in (line[2] + ' ' + line[3]).lower():
            return False
        return True

    def _line_text(self, line):
        return '%s [%s]%s %s\n' % (
            line[0], _GROUP_LABEL.get(line[1], line[1]),
            (' ' + line[3]) if line[3] else '', line[2])

    def _append_line(self, line):
        if self._paused or not self._match(line):
            return
        try:
            self.text.configure(state='normal')
            self.text.insert('end', self._line_text(line), line[1])
            self._trim_text()
            self.text.see('end')
            self.text.configure(state='disabled')
        except Exception:
            pass

    def _trim_text(self):
        """P1-1：Text 插入后按 MAX_LINES 同步裁剪，避免无限增长。"""
        try:
            lines = int(self.text.index('end-1c').split('.')[0])
        except Exception:
            return
        if lines > MAX_LINES:
            # 多删 1 行，保证 end 前始终不到 MAX_LINES+1
            self.text.delete('1.0', '%d.0' % (lines - MAX_LINES + 1))

    def _render(self):
        if not getattr(self, 'text', None):
            return
        try:
            self.text.configure(state='normal')
            self.text.delete('1.0', 'end')
            visible = [ln for ln in self._lines if self._match(ln)]
            if visible:
                chunk = ''.join(self._line_text(ln) for ln in visible)
                self.text.insert('end', chunk)
            self._trim_text()
            self.text.see('end')
            self.text.configure(state='disabled')
        except Exception:
            pass
        self._render_counts()

    def _render_counts(self):
        if not getattr(self, 'foot', None):
            return
        errs = sum(1 for ln in self._lines if ln[1] == 'err')
        warns = sum(1 for ln in self._lines if ln[1] == 'warn')
        shown = sum(1 for ln in self._lines if self._match(ln))
        self.foot.set('共 %d 条（显示 %d）· 错误 %d · 警告 %d%s'
                      % (len(self._lines), shown, errs, warns,
                         ' · 已暂停滚动' if self._paused else ''),
                      'warn' if warns else 'dim')

    # ── 工具栏动作 ──────────────────────────────────────────────────────────
    def _toggle_pause(self):
        self._paused = not self._paused
        self.pause_btn.configure(text='继续滚动' if self._paused else '暂停滚动')
        self._render_counts()

    def _clear(self):
        self._lines = []
        self._render()

    def _copy(self):
        text = self.text.get('1.0', 'end').strip()
        try:
            self.ctx.window.clipboard_clear()
            self.ctx.window.clipboard_append(text)
            self.emit_action_done('已复制 %d 行日志到剪贴板' % len(text.splitlines()), 'ok')
        except Exception as exc:
            self.warn('复制失败', str(exc))

    def _save(self):
        path = filedialog.asksaveasfilename(
            parent=self.ctx.window, title='保存日志',
            defaultextension='.log',
            filetypes=[('日志文件', '*.log'), ('文本文件', '*.txt')],
            initialfile='unified_upper_%s.log' % time.strftime('%Y%m%d_%H%M%S'))
        if not path:
            return
        try:
            with open(path, 'w', encoding='utf-8') as fh:
                for stamp, level, text, where in self._lines:
                    fh.write('%s [%s]%s %s\n' % (stamp, level,
                                                 (' ' + where) if where else '',
                                                 text))
            self.emit_action_done('日志已保存到 %s' % path, 'ok')
        except Exception as exc:
            self.warn('保存失败', str(exc))
