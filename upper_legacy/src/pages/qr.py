# -*- coding: utf-8 -*-
"""二维码页：唯一的二维码入口 —— 生成（qr_maker）+ 识别结果（板端/手动解析）。

- 左边：任务码 → 二维码预览 → 导出 PNG / A4 打样 PNG / PDF；
- 右边：板端上报的识别结果（轮询板端 8090 `/qr/result`）、手动解析任务码、操作记录。
页面不连板端：识别数据只读 HTTP（和实时画面同一条直连链路），生成全部在本机完成。
"""
import json
import threading
import time
import tkinter as tk
import urllib.request
from tkinter import filedialog, ttk

import ui_theme as T
from core import ui
from core.page import Page, in_main_thread
from core.registry import page
import qr_maker as Q

DEFAULT_CODE = '156+123+516+231'
POS_MAX_DEF = 3
EC_CHOICES = ('L', 'M', 'Q', 'H')
MASK_CHOICES = ('自动', '0', '1', '2', '3', '4', '5', '6', '7')
VERSION_CHOICES = ('自动', '1', '2', '3', '4', '5', '6', '7', '8', '9', '10')
EC_NOTE = {
    'L': '约 7% 容错，码点最疏，打印/贴纸清楚时用这个',
    'M': '约 15% 容错，官方样张默认',
    'Q': '约 25% 容错，贴歪/反光多一点时用',
    'H': '约 30% 容错，最抗脏但码点最密',
}
MODE_LABEL = {Q.MODE_NUMBER: '纯数字', Q.MODE_ALPHA_NUM: '字母数字',
              Q.MODE_BYTE: '字节（UTF-8）'}


@page('qr', '二维码', order=30)
class QrPage(Page):
    """任务码生成 + 识别结果，一页搞定。"""

    def __init__(self):
        super().__init__()
        self._history = []        # 最近告警记录（跨主题重建保留）
        self._qr_last = {}        # 最近一次 /qr/result
        self._qr_stop = threading.Event()
        self._qr_thread = None

    def build(self, parent, ctx):
        parent.configure(bg=T.BG)
        self._photo = None
        self._grid = None
        self._png = None
        self._info = None
        self._history = []
        self._qr_last = {}
        self._qr_stop = threading.Event()
        self._qr_thread = None

        head = tk.Frame(parent, bg=T.BG)
        head.pack(fill='x', padx=12, pady=(12, 6))
        tk.Label(head, text='二维码 / 任务码', bg=T.BG, fg=T.TEXT_STRONG,
                 font=T.FONT_TITLE, anchor='w').pack(side='left')
        self._head_note = ui.notice(
            head, '左边生成、右边看识别结果；6 色位序示例：%s' % DEFAULT_CODE, 'dim')
        self._head_note.pack(side='left', fill='x', expand=True, padx=(12, 0))

        body = tk.Frame(parent, bg=T.BG)
        body.pack(fill='both', expand=True, padx=12, pady=(0, 12))
        body.rowconfigure(0, weight=1)
        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=2)

        left, lb = ui.card(body, '生成二维码', '本机用 qr_maker 生成，不依赖板子')
        left.grid(row=0, column=0, sticky='nsew', padx=(0, 8))
        self._build_gen(lb)

        right = tk.Frame(body, bg=T.BG)
        right.grid(row=0, column=1, sticky='nsew', padx=(8, 0))
        right.rowconfigure(1, weight=1)
        right.columnconfigure(0, weight=1)

        # 板端识别结果
        r1, r1b = ui.card(right, '板端识别结果', '板端上报的任务码/位置')
        r1.grid(row=0, column=0, sticky='nsew')
        self._board_kv = ui.KVTable(r1b, [
            ('识别内容', '--'), ('任务码结构', '--'), ('识别状态', '--'),
            ('颜色/位置', '--'), ('更新时间', '--'),
        ], columns=1, key_width=8)
        self._board_kv.pack(fill='x', pady=2)
        self._board_note = ui.notice(r1b, '等待板端识别结果…', 'dim', wrap=430)
        self._board_note.pack(fill='x', pady=(6, 0))

        # 手动解析 + 记录
        r2, r2b = ui.card(right, '手动解析 / 记录', '把板端或现场拿到的任务码贴进来校验')
        r2.grid(row=1, column=0, sticky='nsew', pady=(10, 0))
        r2b.rowconfigure(2, weight=1)
        r2b.columnconfigure(0, weight=1)

        line = tk.Frame(r2b, bg=T.SURFACE)
        line.grid(row=0, column=0, sticky='ew')
        self._parse_var = tk.StringVar()
        ent = tk.Entry(line, textvariable=self._parse_var, bg=T.BG_DEEP,
                       fg=T.TEXT, insertbackground=T.TEXT, relief='flat',
                       bd=5, font=T.FONT_MONO_S)
        ent.pack(side='left', fill='x', expand=True)
        ent.bind('<Return>', lambda e: self._parse_once())
        ui.button(line, '解析', self._parse_once, kind='primary',
                  width=5).pack(side='left', padx=(6, 0))
        ui.button(line, '填入生成器', self._use_parsed,
                  kind='ghost').pack(side='left', padx=(6, 0))
        self._parse_note = ui.notice(r2b, '粘贴 4 段任务码（如 %s）后回车' % DEFAULT_CODE,
                                     'dim', wrap=430)
        self._parse_note.grid(row=1, column=0, sticky='ew', pady=(6, 6))
        frame, self._log_text = ui.log_text(r2b, height=6)
        frame.grid(row=2, column=0, sticky='nsew')
        self._unsub = ctx.events.on('log', self._on_log, owner=self)
        self._render_board(ctx.state)
        self._start_qr_poll()

    # ── 板端识别结果轮询（板端 8090 /qr/result，和实时画面走同一条直连） ─────
    def _qr_base(self):
        cfg = dict(self.ctx.cfg or {})
        host = str(cfg.get('host') or '').strip()
        port = cfg.get('stream_port') or 8090
        return 'http://%s:%s' % (host, port) if host else ''

    def _start_qr_poll(self):
        try:
            if getattr(self.ctx.link, 'mock_mode', False):
                self._board_note.set('模拟板端：二维码识别结果只在真板上才有。', 'dim')
                return
        except Exception:
            pass
        if self._qr_thread is not None:
            return
        self._qr_thread = threading.Thread(
            target=self._qr_loop, name='qr-poll', daemon=True)
        self._qr_thread.start()

    def _qr_loop(self):
        # 捕获本次线程自己的停止事件：主题重建会换新 Event，旧线程必须认旧的
        # 停止信号，否则旧线程会一直活着、每重建一次多一条（P0-2 线程泄漏）。
        stop = self._qr_stop
        while not stop.is_set():
            try:
                if not self.ctx.connected():
                    stop.wait(1.2)
                    continue
                base = self._qr_base()
                if not base:
                    stop.wait(1.5)
                    continue
                with urllib.request.urlopen(base + '/qr/result', timeout=2.0) as fh:
                    data = json.loads(fh.read().decode('utf-8', 'replace'))
                if isinstance(data, dict):
                    # 后台线程 → 主线程投递（P0-1）
                    self.ctx.call_soon(self._on_qr_result, data)
            except Exception:
                pass   # 板端没开推流/短暂断连都不算错，下一个周期再试
            stop.wait(1.0)

    # ── 识别结果渲染 ────────────────────────────────────────────────────────
    def _on_qr_result(self, data):
        if not getattr(self, '_board_kv', None):
            return
        self._qr_last = dict(data)
        self._render_qr(data)

    def _render_qr(self, data):
        """把 /qr/result 的字段翻成人话（task/confirmed/latched/digits/age_s）。"""
        task = str(data.get('task') or '').strip()
        digits = data.get('digits') or []
        confirmed = bool(data.get('confirmed'))
        latched = bool(data.get('latched'))
        age = data.get('age_s')
        try:
            age = float(age)
        except Exception:
            age = -1.0
        if not task:
            self._board_kv.update_rows([
                ('识别内容', '等待识别'), ('任务码结构', '--'),
                ('识别状态', '板端扫码节点在跑，还没有读到二维码'
                 if not digits else '读到码但没通过格式校验'),
                ('颜色/位置', ' · '.join(str(d) for d in digits[:12]) or '--'),
                ('更新时间', '--'),
            ])
            self._board_note.set(
                '把二维码贴在分拣盘前方、对准扫码相机（扫码相机是另一个 USB 口）；'
                '读到时这里会自动刷新。板端未上报时也可以用下面的手动解析。',
                'dim' if not digits else 'warn')
            return
        try:
            desc = Q.describe(task)
            ok, errors, _ = Q.validate(task)
        except Exception:
            desc, ok, errors = '', False, []
        pos = ' · '.join(str(d) for d in digits) if digits else '--'
        ts_text = ('%.1f 秒前' % age) if age >= 0 else '--'
        self._board_kv.update_rows([
            ('识别内容', task),
            ('任务码结构', desc or '--'),
            ('识别状态', ('已锁存' if latched else ('已确认' if confirmed else '识别中'))
             if ok else ('无效：%s' % '；'.join(errors[:2]))),
            ('颜色/位置', pos),
            ('更新时间', ts_text),
        ])
        self._board_note.set('板端识别结果：%s' % (desc or task),
                             'ok' if ok else 'warn')
        if ok:
            self._head_note.set('板端已读到任务码 %s（%s）' % (task, desc), 'ok')

    # ── 生成区 ──────────────────────────────────────────────────────────────
    def _build_gen(self, body):
        form = tk.Frame(body, bg=T.SURFACE)
        form.pack(fill='x')
        form.columnconfigure(1, weight=1)

        tk.Label(form, text='任务码', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).grid(row=0, column=0, sticky='w', pady=3)
        self._code_var = tk.StringVar(value=DEFAULT_CODE)
        ent = tk.Entry(form, textvariable=self._code_var, bg=T.BG_DEEP,
                       fg=T.TEXT, insertbackground=T.TEXT, relief='flat',
                       bd=5, font=T.FONT_MONO)
        ent.grid(row=0, column=1, sticky='ew', padx=(6, 6), pady=3)
        self._code_var.trace_add('write', lambda *a: self._on_code_change())
        ui.button(form, '随机', self._random_code, kind='ghost',
                  width=4).grid(row=0, column=2, pady=3)

        opts = tk.Frame(body, bg=T.SURFACE)
        opts.pack(fill='x', pady=(6, 2))
        tk.Label(opts, text='纠错', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        self._ec_var = tk.StringVar(value='M')
        ec = ttk.Combobox(opts, textvariable=self._ec_var, values=EC_CHOICES,
                             width=3, state='readonly', font=T.FONT_MONO_S)
        ec.pack(side='left', padx=(4, 12))
        tk.Label(opts, text='掩码', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        self._mask_var = tk.StringVar(value=MASK_CHOICES[0])
        ttk.Combobox(opts, textvariable=self._mask_var, values=MASK_CHOICES,
                        width=5, state='readonly',
                        font=T.FONT_MONO_S).pack(side='left', padx=(4, 12))
        tk.Label(opts, text='版本', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        self._ver_var = tk.StringVar(value=VERSION_CHOICES[0])
        ttk.Combobox(opts, textvariable=self._ver_var,
                        values=VERSION_CHOICES, width=5, state='readonly',
                        font=T.FONT_MONO_S).pack(side='left', padx=(4, 0))

        btns = tk.Frame(body, bg=T.SURFACE)
        btns.pack(fill='x', pady=(8, 4))
        ui.button(btns, '生成预览', self._generate, kind='primary').pack(side='left')
        ui.button(btns, '保存 PNG', self._save_png, kind='ghost').pack(
            side='left', padx=6)
        ui.button(btns, '保存 A4 打样图', self._save_board_png, kind='ghost').pack(
            side='left', padx=6)
        ui.button(btns, '保存 PDF', self._save_pdf, kind='ghost').pack(side='left')

        self._valid_note = ui.notice(body, '', 'dim', wrap=520)
        self._valid_note.pack(fill='x', pady=(4, 6))

        # 预览
        self._prev_box = tk.Frame(body, bg=T.SURFACE_ALT, height=360)
        self._prev_box.pack(fill='both', expand=True)
        self._prev_box.pack_propagate(False)
        self._prev_lbl = tk.Label(self._prev_box, bg=T.SURFACE_ALT,
                                  fg=T.TEXT_FAINT, font=T.FONT_LBL,
                                  text='点「生成预览」看二维码')
        self._prev_lbl.pack(expand=True)

        info_line = tk.Frame(body, bg=T.SURFACE)
        info_line.pack(fill='x', pady=(8, 0))
        self._gen_info = ui.KVTable(info_line, [
            ('版本', '--'), ('纠错', '--'), ('掩码', '--'),
            ('模块', '--'), ('编码', '--'), ('容错', '--'),
        ], columns=2, key_width=5)
        self._gen_info.pack(fill='x')
        self._on_code_change()

    # ── 输入校验 / 生成 ─────────────────────────────────────────────────────
    def _on_code_change(self):
        code = self._code_var.get().strip()
        try:
            ok, errors, notes = Q.validate(code, POS_MAX_DEF)
        except Exception as exc:
            self._valid_note.set('校验失败：%s' % exc, 'err')
            return
        if not code:
            self._valid_note.set('先填任务码：4 段「颜色号+位置号」，用 + 连接', 'dim')
            return
        if ok:
            extra = ('　备注：%s' % '；'.join(notes)) if notes else ''
            self._valid_note.set('%s%s' % (Q.describe(code), extra), 'ok')
        else:
            self._valid_note.set('格式不对：%s' % '；'.join(errors[:3]), 'warn')

    def _generate(self):
        code = self._code_var.get().strip()
        ok, errors, _notes = Q.validate(code, POS_MAX_DEF)
        if not ok:
            self._valid_note.set('生成失败：%s' % '；'.join(errors[:3]), 'err')
            self.log('warn', '二维码内容不合法，没生成：%s' % '；'.join(errors[:3]))
            return
        ec = Q.EC_ORDER.get(self._ec_var.get(), Q.EC_M)
        version = None if self._ver_var.get() == '自动' else int(self._ver_var.get())
        mask = None if self._mask_var.get() == '自动' else int(self._mask_var.get())
        try:
            info = Q.encode_info(code, ec=ec, version=version, mask=mask)
            grid = info['grid']
            png = Q.qr_png(grid, px=520, quiet=4)
            photo = tk.PhotoImage(data=png)
        except Exception as exc:
            self._valid_note.set('生成失败：%s' % exc, 'err')
            self.log('err', '二维码生成失败：%s' % exc)
            return
        self._info, self._grid, self._png, self._photo = info, grid, png, photo
        self._prev_lbl.configure(image=photo, text='')
        self._prev_lbl.image = photo
        self._gen_info.set({
            '版本': 'V%s' % info.get('version'),
            '纠错': Q.EC_NAMES.get(ec, '?'),
            '掩码': '掩码 %s' % info.get('mask'),
            '模块': '%s×%s' % (info.get('size'), info.get('size')),
            '编码': MODE_LABEL.get(info.get('mode'), '?'),
            '容错': EC_NOTE.get(Q.EC_NAMES.get(ec, 'M'), ''),
        })
        self._valid_note.set('%s　→ 已生成（V%s / %s / 掩码%s）' % (
            Q.describe(code), info.get('version'), Q.EC_NAMES.get(ec, '?'),
            info.get('mask')), 'ok')
        self.log('ok', '生成二维码：%s（V%s，%s，掩码%s）' % (
            code, info.get('version'), Q.EC_NAMES.get(ec, '?'), info.get('mask')))

    def _random_code(self):
        try:
            code = Q.random_code(POS_MAX_DEF)
        except Exception as exc:
            self.log('err', '生成随机任务码失败：%s' % exc)
            return
        self._code_var.set(code)
        self._generate()

    # ── 导出 ────────────────────────────────────────────────────────────────
    def _ensure_generated(self):
        if not self._grid:
            self._generate()
        return self._grid is not None

    def _save_bytes(self, data, title, suffix, filename):
        if not self._ensure_generated():
            return
        path = filedialog.asksaveasfilename(
            parent=self.ctx.window, title=title,
            defaultextension=suffix, initialfile=filename,
            filetypes=[('所有文件', '*.*')] if suffix == '.pdf'
            else [('对应格式', '*' + suffix), ('所有文件', '*.*')])
        if not path:
            return
        try:
            with open(path, 'wb') as fh:
                fh.write(data)
        except Exception as exc:
            self.warn('保存失败', '写文件出错：%s\n换个目录再试。' % exc)
            self.log('err', '保存失败：%s' % exc)
            return
        self.log('ok', '已保存：%s' % path)
        self._head_note.set('已保存：%s' % path, 'ok')

    def _save_png(self):
        if not self._ensure_generated():
            return
        try:
            png = Q.qr_png(self._grid, px=945, quiet=4)
        except Exception as exc:
            self.warn('导出失败', '生成 PNG 出错：%s' % exc)
            return
        code = self._code_var.get().strip().replace('+', '-')
        self._save_bytes(png, '保存二维码 PNG', '.png', 'qr_%s.png' % code)

    def _save_board_png(self):
        if not self._ensure_generated():
            return
        try:
            png = Q.board_png(self._grid)
        except Exception as exc:
            self.warn('导出失败', '生成 A4 打样图出错：%s' % exc)
            return
        code = self._code_var.get().strip().replace('+', '-')
        self._save_bytes(png, '保存 A4 打样 PNG', '.png', 'board_%s.png' % code)

    def _save_pdf(self):
        if not self._ensure_generated():
            return
        try:
            pdf = Q.board_pdf(self._grid)
        except Exception as exc:
            self.warn('导出失败', '生成 PDF 出错：%s' % exc)
            return
        code = self._code_var.get().strip().replace('+', '-')
        self._save_bytes(pdf, '保存 PDF', '.pdf', 'board_%s.pdf' % code)

    # ── 识别结果 ────────────────────────────────────────────────────────────
    def _render_board(self, state):
        # 优先用轮询到的 /qr/result（v3 的 state 里没有二维码数据）
        if getattr(self, '_qr_last', None):
            self._render_qr(self._qr_last)
            return
        data = ((state or {}).get('data') or {})
        qr = data.get('qr') or data.get('qrcode') or {}
        if isinstance(qr, dict) and qr:
            code = str(qr.get('code') or qr.get('text') or qr.get('value') or '')
            try:
                desc = Q.describe(code) if code else ''
                ok, errors, _ = Q.validate(code) if code else (False, ['没有内容'], [])
            except Exception:
                desc, ok, errors = '', False, []
            pos = qr.get('positions') or qr.get('pos') or qr.get('colors') or '--'
            ts = qr.get('ts') or qr.get('time') or ''
            try:
                ts_text = time.strftime('%H:%M:%S', time.localtime(float(ts)))
            except Exception:
                ts_text = str(ts or '--')
            self._board_kv.update_rows([
                ('识别内容', code or '--'),
                ('任务码结构', desc or '--'),
                ('识别状态', '有效' if ok else ('无效：%s' % '；'.join(errors[:2]))),
                ('颜色/位置', pos if isinstance(pos, str) else str(pos)),
                ('更新时间', ts_text or '--'),
            ])
            self._board_note.set('板端已上报识别结果%s'
                                 % ('' if ok else '，但内容没通过校验'), 'ok' if ok else 'warn')
        elif not self.ctx.connected():
            self._board_kv.update_rows([('识别内容', '未连接'),
                                        ('任务码结构', '--'), ('识别状态', '--'),
                                        ('颜色/位置', '--'), ('更新时间', '--')])
            self._board_note.set('还没连板子：连上后这里显示板端识别到的任务码。'
                                 '现在可以用下面的「手动解析」。', 'dim')
        else:
            self._board_kv.update_rows([('识别内容', '板端未上报'),
                                        ('任务码结构', '--'), ('识别状态', '--'),
                                        ('颜色/位置', '--'), ('更新时间', '--')])
            self._board_note.set('板端这一版没有上报二维码数据（v3 state 不含 qr）；'
                                 '识别结果以板端画面叠加为准，这里可以手动解析。', 'warn')

    def _parse_once(self):
        code = self._parse_var.get().strip()
        if not code:
            self._parse_note.set('先粘贴一个任务码', 'warn')
            return
        try:
            ok, errors, notes = Q.validate(code)
            desc = Q.describe(code)
        except Exception as exc:
            self._parse_note.set('解析失败：%s' % exc, 'err')
            return
        if ok:
            self._parse_note.set('%s%s' % (desc, ('。%s' % '；'.join(notes)) if notes else ''), 'ok')
            self.log('ok', '解析任务码：%s → %s' % (code, desc))
        else:
            self._parse_note.set('不合法：%s' % '；'.join(errors[:3]), 'err')
            self.log('warn', '任务码不合法：%s（%s）' % (code, '；'.join(errors[:3])))

    def _use_parsed(self):
        code = self._parse_var.get().strip()
        if not code:
            self._parse_note.set('先把任务码粘进来', 'warn')
            return
        self._code_var.set(code)
        self._generate()

    # ── 事件 / 主题 / 清理 ──────────────────────────────────────────────────
    def on_state(self, state):
        self._last_state = state
        def apply():
            if not getattr(self, '_board_kv', None):
                return
            try:
                self._render_board(state)
            except Exception:
                pass
        if in_main_thread():
            apply()
        else:
            # 后台线程 → 主线程投递（P0-1）
            self.ctx.call_soon(apply)

    def _on_log(self, level, text, where=''):
        if not in_main_thread():
            self.ctx.call_soon(self._on_log, level, text, where)
            return
        lv = {'error': 'err', 'err': 'err', 'warn': 'warn', 'ok': 'ok'}.get(level, 'info')
        if lv in ('err', 'warn'):
            self._history.append((lv, str(text)))
            self._history = self._history[-200:]
            self._render_history()

    def _render_history(self):
        if not getattr(self, '_log_text', None):
            return
        try:
            self._log_text.configure(state='normal')
            self._log_text.delete('1.0', 'end')
            for lv, text in self._history[-60:]:
                self._log_text.insert('end', '[%s] %s\n' % (lv, text))
            self._log_text.see('end')
            self._log_text.configure(state='disabled')
        except Exception:
            pass

    def log(self, level, text):
        self.ctx.log(level, text, self.key)

    # ── 主题重建状态保留（P0-2：替代 _unsub_log/on_theme 手工重订阅）──────
    def snapshot(self):
        return {'history': list(self._history), 'qr_last': dict(self._qr_last),
                'parse_text': self._parse_var.get() if getattr(
                    self, '_parse_var', None) else ''}

    def state_keep(self, snap):
        if not snap:
            return
        self._history = list(snap.get('history') or [])
        self._qr_last = dict(snap.get('qr_last') or {})
        try:
            if getattr(self, '_parse_var', None) is not None:
                self._parse_var.set(snap.get('parse_text') or '')
        except Exception:
            pass
        self._render_history()
        try:
            self._render_board(self._last_state)
        except Exception:
            pass

    def on_teardown(self):
        """真正销毁页面/主题重建都要停掉轮询线程（避免线程泄漏，P0-2）。"""
        try:
            self._qr_stop.set()
        except Exception:
            pass
        th = getattr(self, '_qr_thread', None)
        if th is not None and th is not threading.current_thread():
            try:
                th.join(timeout=0.5)
            except Exception:
                pass
            self._qr_thread = None
        self._qr_last = {}
        self._board_kv = None
        self._log_text = None

