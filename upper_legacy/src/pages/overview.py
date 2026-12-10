# -*- coding: utf-8 -*-
"""总览页：一屏看清该干什么。

内容：四步流程（来自板端 flow，不在前端判断）、识别 6/6、标定状态、参数覆盖数、
告警、最近事件；动作按钮只做两件事——跳页面、发板端动作（全部走 shell/link）。
"""
import tkinter as tk

import ui_theme as T
from core import ui
from core.page import Page
from core.registry import page


@page('overview', '总览', order=10)
class OverviewPage(Page):
    """开工前先看这一页：流程到哪一步、下一步点什么。"""

    def __init__(self):
        super().__init__()
        self._events = []          # 最近事件，跨主题重建保留

    def build(self, parent, ctx):
        parent.configure(bg=T.BG)
        self._events = []

        top = tk.Frame(parent, bg=T.BG)
        top.pack(fill='x', padx=12, pady=(12, 6))
        for i in range(3):
            top.columnconfigure(i, weight=1, uniform='stat')
        self._stats = {
            'video': self._stat_card(top, 0, '画面', '--', 'fps',
                                     '板端 8090 MJPEG', T.ACCENT),
            'detect': self._stat_card(top, 1, '识别结果', '--', '/6',
                                      '六色物料计数', T.SUCCESS),
            'calib': self._stat_card(top, 2, '六色标定', '未连接', '',
                                     '阈值来源', T.VIOLET),
        }

        mid = tk.Frame(parent, bg=T.BG)
        mid.pack(fill='both', expand=True, padx=12, pady=6)
        mid.rowconfigure(0, weight=1)
        mid.columnconfigure(0, weight=3)
        mid.columnconfigure(1, weight=2)

        # 左：四步流程
        left, lb = ui.card(mid, '开始流程', '板端给的步骤，前端只负责显示', alt=True)
        left.grid(row=0, column=0, sticky='nsew', padx=(0, 8))
        self.steps = ui.StepRow(lb)
        self.steps.pack(fill='x', pady=(4, 2))
        self.warn_line = ui.notice(lb, '等待板端状态…', 'dim')
        self.warn_line.pack(fill='x', pady=(8, 6))
        btns = tk.Frame(lb, bg=T.SURFACE_ALT)
        btns.pack(fill='x', pady=(2, 0))
        ui.button(btns, '一键六色标定', lambda: ctx.goto('vision', 'calib_auto'),
                  kind='primary').pack(side='left', padx=(0, 6))
        ui.button(btns, '框选学习', lambda: ctx.goto('vision', 'rect_learn')).pack(
            side='left', padx=6)
        ui.button(btns, '阈值预览', lambda: ctx.goto('vision', 'preview')).pack(
            side='left', padx=6)
        ui.button(btns, '重新检测', self._probe, kind='ghost').pack(
            side='left', padx=6)
        ui.button(btns, '刷新状态', self._refresh, kind='ghost').pack(
            side='right')

        # 右：板端状态
        right, rb = ui.card(mid, '板端状态', '连接/版本/覆盖参数')
        right.grid(row=0, column=1, sticky='nsew', padx=(8, 0))
        self.kv = ui.KVTable(rb, [
            ('板端应用', '--'), ('版本', '--'), ('协议', '--'),
            ('连接方式', '--'), ('相机话题', '--'),
            ('覆盖参数', '--'), ('框选样本', '--'), ('识别缺失', '--'),
        ], columns=1, key_width=8)
        self.kv.pack(fill='x', pady=2)
        self.ring_line = ui.notice(rb, '圆环：未识别', 'dim')
        self.ring_line.pack(fill='x', pady=(8, 2))

        bottom = tk.Frame(parent, bg=T.BG)
        bottom.pack(fill='both', padx=12, pady=(6, 12))
        bottom.columnconfigure(0, weight=2)
        bottom.columnconfigure(1, weight=3)
        bottom.rowconfigure(0, weight=1)

        bl, bb = ui.card(bottom, '告警', '板端 warnings')
        bl.grid(row=0, column=0, sticky='nsew', padx=(0, 8))
        self.warn_box = tk.Frame(bb, bg=T.SURFACE)
        self.warn_box.pack(fill='both', expand=True)
        self._warn_labels = []

        br, brb = ui.card(bottom, '最近事件', '连接 / 动作 / 错误')
        br.grid(row=0, column=1, sticky='nsew', padx=(8, 0))
        frame, self.ev_text = ui.log_text(brb, height=5)
        frame.pack(fill='both', expand=True)
        self._unsub = ctx.events.on('log', self._on_log, owner=self)
        self._render_state(ctx.state)

    # ── 状态 ────────────────────────────────────────────────────────────────
    def on_state(self, state):
        self._render_state(state)

    def _render_state(self, state):
        if not getattr(self, '_stats', None):
            return
        data = (state or {}).get('data') or {}
        flow = (state or {}).get('flow') or {}
        conn = data.get('connection') or {}
        det = data.get('detection') or {}
        cal = data.get('calibration') or {}
        params = data.get('params') or []
        rings = data.get('rings') or {}

        # 统计卡
        v = self._stats['video']
        if conn:
            v['value'].configure(text=str(conn.get('fps', '--')))
            frames = conn.get('frames') or {}
            v['note'].configure(text='帧 %s/%s · 处理 %sms' % (
                frames.get('done', '--'), frames.get('in', '--'),
                conn.get('process_ms', '--')))
            v['tag'].configure(text='在线' if conn.get('online') else '掉线')
        else:
            v['value'].configure(text='--')
            v['note'].configure(text='未连接板端')
            v['tag'].configure(text='未连接')

        d = self._stats['detect']
        if det:
            kept, exp = det.get('kept', 0), det.get('expected', 6)
            d['value'].configure(text='%s' % kept)
            missing = det.get('missing') or []
            d['note'].configure(text='缺失：%s' % ('无' if not missing else '、'.join(
                str(m) for m in missing)))
            d['tag'].configure(text='稳定' if det.get('stable') else '抖动')
        else:
            d['value'].configure(text='--')
            d['note'].configure(text='等待识别结果')

        c = self._stats['calib']
        if cal:
            applied = bool(cal.get('applied'))
            c['value'].configure(text='已应用' if applied else '未应用')
            need = cal.get('need') or {}
            c['note'].configure(text='%s · 样本 %s（每色需 %s）' % (
                cal.get('applied_ago') or '--', cal.get('sample_total', 0),
                need.get('per_color', 3)))
            c['tag'].configure(text='可用' if applied else '待标定')
        else:
            c['value'].configure(text='未连接')
            c['note'].configure(text='连接板子后读取标定状态')

        # 步骤 + 下一步
        steps = flow.get('steps') or (data.get('workflow') or {}).get('steps') or []
        nxt = flow.get('next') or (data.get('workflow') or {}).get('next') or {}
        self.steps.set_steps(steps)

        # 键值
        overrides = [p for p in params if p.get('source') == 'override']
        rect = [p for p in params if p.get('source') == 'rect']
        info = self.link.info()
        self.kv.update_rows([
            ('板端应用', info.get('app') or '--'),
            ('版本', info.get('version') or '--'),
            ('协议', 'v%d' % self.link.proto if self.link.proto else '--'),
            ('连接方式', '模拟板端' if info.get('mock') else
             ('SSH 隧道 → 127.0.0.1:%s' % self._local_port())),
            ('相机话题', (conn.get('topic') or '--')),
            ('覆盖参数', '%d 项被改' % len(overrides) if overrides else '无'),
            ('框选样本', '%d 个' % len(rect) if rect else '无'),
            ('识别缺失', '、'.join(str(m) for m in (det.get('missing') or [])) or '无'),
        ])
        if rings:
            ok = rings.get('detected')
            self.ring_line.set('圆环：%s' % (rings.get('detail') or (
                '已识别' if ok else '未识别')),
                'ok' if ok else ('warn' if rings.get('enabled') else 'dim'))

        # 告警
        warnings = (state or {}).get('warnings') or []
        for lbl in self._warn_labels:
            lbl.destroy()
        self._warn_labels = []
        if not warnings:
            lbl = ui.notice(self.warn_box, '没有告警，板端状态正常。', 'ok')
            lbl.pack(fill='x', pady=2)
            self._warn_labels.append(lbl)
        else:
            for text in warnings[:5]:
                lbl = ui.notice(self.warn_box, '· %s' % text, 'warn', wrap=520)
                lbl.pack(fill='x', pady=2)
                self._warn_labels.append(lbl)

        # 顶部/流程区提示
        if not self.ctx.connected():
            self.warn_line.set('还没连板子：点上面「连接」建立 SSH 隧道。', 'warn')
        elif nxt:
            self.warn_line.set('下一步：%s · %s' % (nxt.get('label') or '',
                                                 nxt.get('hint') or ''), 'info')
        else:
            self.warn_line.set('四步都完成了，可以开始任务。', 'ok')

    def _local_port(self):
        tun = getattr(self.link, 'tunnel', None)
        return getattr(tun, 'local_port', '--') if tun else '--'

    # ── 事件 ────────────────────────────────────────────────────────────────
    def _on_log(self, level, text, where=''):
        from core.page import in_main_thread
        if not in_main_thread():
            # 后台线程：只投递回主线程（P0-1）
            self.ctx.call_soon(self._on_log, level, text, where)
            return
        self._events.append((str(level), str(text)))
        self._events = self._events[-40:]
        self._render_events()

    def _render_events(self):
        if not getattr(self, 'ev_text', None):
            return
        try:
            self.ev_text.configure(state='normal')
            self.ev_text.delete('1.0', 'end')
            for level, text in self._events[-8:]:
                self.ev_text.insert('end', '[%s] %s\n' % (level, text))
            self.ev_text.see('end')
            self.ev_text.configure(state='disabled')
        except Exception:
            pass

    def on_event(self, evt):
        if isinstance(evt, dict) and evt.get('topic') == 'conn':
            self._on_log('info', '已连接板子' if evt.get('connected') else '已断开板子')

    # ── 动作 ────────────────────────────────────────────────────────────────
    def _refresh(self):
        # 用户主动点击的高层动作：失败允许弹窗（P1-4），其它请求默认只写日志
        self._run(self.link.refresh_state, label='刷新状态', popup=True)

    def _probe(self):
        def done(result):
            kept = (result or {}).get('kept')
            self.emit_action_done('重新检测完成：识别到 %s 件' % kept, 'ok')

        self._run(self.link.probe, label='重新检测', on_done=done, popup=True)

    def _run(self, fn, **kw):
        if not self.ctx.connected():
            self.warn('还没连板子', '先在上面点「连接」，连上板子才能检测。')
            return
        self.ctx.run(fn, **kw)

    # ── 主题重建状态保留（P0-2）─────────────────────────────────────────────
    def snapshot(self):
        return {'events': list(self._events)}

    def state_keep(self, snap):
        if snap:
            self._events = list(snap.get('events') or [])
        self._render_events()

    # ── 小零件 ──────────────────────────────────────────────────────────────
    def _stat_card(self, parent, col, title, value, unit, note, color):
        outer, body = ui.card(parent)
        outer.grid(row=0, column=col, sticky='nsew',
                   padx=(0 if col == 0 else 8, 8 if col < 2 else 0))
        head = tk.Frame(body, bg=T.SURFACE)
        head.pack(fill='x')
        tk.Label(head, text=title, bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        tg = ui.tag(head, '未连接', 'off')
        tg.pack(side='right')
        line = tk.Frame(body, bg=T.SURFACE)
        line.pack(fill='x', pady=(2, 0))
        val = tk.Label(line, text=value, bg=T.SURFACE, fg=color,
                       font=T.FONT_VAL)
        val.pack(side='left')
        tk.Label(line, text=unit, bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_SUB).pack(side='left', padx=(6, 0), pady=(8, 0))
        nt = tk.Label(body, text=note, bg=T.SURFACE, fg=T.TEXT_FAINT,
                      font=T.FONT_LBL, anchor='w')
        nt.pack(fill='x')
        return {'value': val, 'note': nt, 'tag': tg}
