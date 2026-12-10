# -*- coding: utf-8 -*-
"""视觉页：上位机唯一的视觉入口。

一块页面上做完视觉相关的所有事：
- 实时画面（板端 8090 MJPEG 直连，自动重连）与阈值预览（板端 /detection/preview）切换；
- 框选学习（拖框 → 板端 calibration/rect）；
- 一键六色标定 / 学习阈值 / 应用 / 采样 / 撤销 / 复位；
- 检测参数表（生效值 / 来源 / 默认值，双击改值、丢弃覆盖、全部复位）；
- 候选明细（板端 detection/probe 为什么保留/丢掉）。
页面自己不作业务判断：阈值、颜色、步骤、来源全由板端给（§0 单一事实来源）。
"""
import io
import tkinter as tk
from tkinter import simpledialog, ttk
import traceback

import ui_theme as T
from core import media, ui
from core.page import Page, in_main_thread
from core.registry import page

try:
    from PIL import Image, ImageTk
    _PIL_OK = True
except Exception:                     # pragma: no cover - 打包环境一定带 Pillow
    _PIL_OK = False

COLORS = (
    ('red', '红', '#D9413F'),
    ('yellow', '黄', '#E0B32E'),
    ('green', '绿', '#3FA45B'),
    ('blue', '蓝', '#2F6BD8'),
    ('light_blue', '浅蓝', '#7FB3EE'),
    ('black', '黑', '#2B2B31'),
)
SLUG_NAME = {slug: name for slug, name, _c in COLORS}
PREVIEW_COLORS = ((0, '全部颜色（压暗背景）'),) + tuple(
    (i + 1, '%s（%d）' % (name, i + 1)) for i, (slug, name, _c) in enumerate(COLORS))
SOURCE_LABEL = {'override': '覆盖', 'calib': '标定', 'ros': '默认',
                'rect': '框选', 'default': '默认'}
PREVIEW_MS = 420      # 阈值预览刷新间隔
LIVE_MS = 90          # 实时画面刷新间隔（实际受流帧率限制）
_MIN_BOX = 8

# 算法调试（契约 V3_ALGO §3/§4）：每个算法一个按钮，点一下跑一次 + 显示它自己的标注图。
ALGO_MODES = ('turntable', 'rings', 'stacked', 'pickup', 'yolo')
ALGO_LABELS = {'turntable': '转盘外圆', 'rings': '三圆环',
               'stacked': '叠放位', 'pickup': '抓取区', 'yolo': 'YOLO 物料'}
ALGO_SHORT = {'turntable': '转盘', 'rings': '三圆环',
              'stacked': '叠放位', 'pickup': '抓取区', 'yolo': 'YOLO'}
# 有参数/保存/复位的 feature；rings 契约只补了 run/preview。
ALGO_HAS_PARAMS = ('turntable', 'stacked', 'pickup', 'yolo')
REGION_NAMES = (('active', '活动区'), ('left', '左区'),
                ('right', '右区'), ('down', '下方'))
MODE_ORDER = (('live', '实时画面'), ('turntable', '转盘外圆'),
              ('rings', '三圆环'), ('stacked', '叠放位'),
              ('pickup', '抓取区'), ('yolo', 'YOLO 物料'),
              ('preview', '阈值预览'))
# 物料识别后端（detection 参数 material_backend）：显示名 ↔ 板端值
BACKEND_OPTIONS = (('cv', '颜色分割 (cv)'), ('yolo', 'YOLO 模型 (yolo)'))
BACKEND_TEXT = dict(BACKEND_OPTIONS)
BACKEND_VALUE = {text: slug for slug, text in BACKEND_OPTIONS}
# 板端模型/框数的字段名在这里收口，页面只按字段名取值、不判断业务
YOLO_MODEL_KEYS = ('model', 'model_name', 'model_path', 'model_file',
                   'weights', 'model_kind', 'classes_name', 'classes')
YOLO_COUNT_KEYS = ('count', 'detected_count', 'num', 'box_count',
                   'boxes', 'detections', 'objects')
READONLY_PARAM_KEYS = ('model_path', 'model_file', 'weights', 'model')


def _backend_text(value):
    if value in (None, ''):
        return '--'
    return BACKEND_TEXT.get(str(value), str(value))


def _first_text(obj, keys):
    """从板端回包里按字段名取第一个非空文本（取不到返回 ''）。"""
    if not isinstance(obj, dict):
        return ''
    for key in keys:
        value = obj.get(key)
        if value in (None, '', [], {}):
            continue
        if isinstance(value, (list, tuple)):
            return '%d 项' % len(value) if value else ''
        return str(value)
    return ''


def _yolo_box_count(result):
    """YOLO 回包里「几个框」的数目：先找计数键，再数列表键（字段名板端定）。"""
    if not isinstance(result, dict):
        return None
    for key in YOLO_COUNT_KEYS:
        value = result.get(key)
        if isinstance(value, bool):
            continue
        if isinstance(value, int):
            return value
        if isinstance(value, float) and value.is_integer():
            return int(value)
        if isinstance(value, (list, tuple)):
            return len(value)
    return None


def _model_text(obj):
    """从板端回包/state 里拼模型描述：model_kind + num_classes + 模型文件名。"""
    if not isinstance(obj, dict):
        return ''
    kind = _first_text(obj, ('model_kind', 'model_name', 'model'))
    num = obj.get('num_classes')
    path = _first_text(obj, ('model_path', 'model_file', 'weights'))
    file_name = path.rsplit('/', 1)[-1] if '/' in path else path
    parts = []
    if kind:
        parts.append(str(kind))
    if isinstance(num, int) and num > 0:
        parts.append('%d 类' % num)
    if file_name and file_name not in parts:
        parts.append(str(file_name))
    text = ' · '.join(parts)
    return text if len(text) <= 40 else text[:39] + '…'


def _param_text(value):
    """参数表里的值文本：长列表/字典只显示项数（例如 class_names 80 类）。"""
    if isinstance(value, (list, tuple, dict)):
        return '共 %d 项' % len(value)
    return _fmt_value(value)


def _backend_info(det):
    """归一化 detection.backend：板端实际是 dict（requested/used/backend_fallback/…）。"""
    det = det or {}
    raw = det.get('backend')
    info = raw if isinstance(raw, dict) else {}
    used = info.get('used') or info.get('requested')
    if used not in ('cv', 'yolo'):
        used = raw if raw in ('cv', 'yolo') else None
    reason = _first_text(info, ('fallback_reason', 'yolo_error', 'detail'))
    if not reason:
        reason = _first_text(det, ('backend_detail', 'backend_reason',
                                   'fallback_reason', 'reason',
                                   'backend_message', 'detail'))
    return {
        'used': used,
        'requested': info.get('requested') if isinstance(raw, dict) else None,
        'fallback': bool(info.get('backend_fallback'))
                    or bool(det.get('backend_fallback')),
        'reason': reason,
        'yolo_available': info.get('yolo_available', det.get('yolo_available')),
        'yolo_boxes': info.get('yolo_boxes'),
        'yolo_ms': info.get('yolo_ms'),
    }



def _fmt_value(value, kind=''):
    if isinstance(value, bool):
        return '开' if value else '关'
    if isinstance(value, float):
        text = ('%.3f' % value).rstrip('0').rstrip('.')
        return text or '0'
    if value is None:
        return '--'
    return str(value)


@page('vision', '视觉', order=20, requires=('detection',))
class VisionPage(Page):
    """实时画面 + 阈值预览 + 标定 + 参数 + 候选。"""

    def build(self, parent, ctx):
        # 定时器由 Page 基类统一登记/teardown 取消（P0-2），这里只重置本次 build 的 UI 状态
        self._live_after = None
        self._preview_after = None
        parent.configure(bg=T.BG)
        self._reader = None               # 旧 reader 已在 on_teardown 里停掉
        self._frame_bytes = None
        self._src_pil = None
        self._photo = None
        self._map = None
        self._mode = 'live'               # 主题重建时由 state_keep() 恢复
        self._preview_busy = False
        self._preview_fail = 0
        self._rect_armed = False
        self._drag = None
        self._params = {}
        self._candidates = []
        # 注意：不要重置 self._last_state（基类 mount 会用它回放最近状态）
        # 算法调试状态（主题重建时保留当前模式/测距开关，见 snapshot/state_keep）
        self._mode_btns = {}
        self._measure_on = False
        self._measure_var = None
        self._measure_pts = []
        self._algo_feature = None
        self._algo_result = None
        self._algo_meta = {}
        self._algo_busy = False
        self._algo_params = {}
        self._algo_params_open = False
        self._pickup_region_var = tk.StringVar(value=REGION_NAMES[0][1])

        head = tk.Frame(parent, bg=T.BG)
        head.pack(fill='x', padx=12, pady=(12, 6))
        tk.Label(head, text='视觉', bg=T.BG, fg=T.TEXT_STRONG,
                 font=T.FONT_TITLE, anchor='w').pack(side='left')
        self._head_note = ui.notice(
            head, '唯一视觉入口：实时画面 / 算法标注（转盘·三圆环·叠放位·抓取区·'
                  'YOLO 物料）/ 阈值预览 / 框选学习 / 六色标定 / 参数 / 候选', 'dim')
        self._head_note.pack(side='left', fill='x', expand=True, padx=(12, 0))

        body = tk.Frame(parent, bg=T.BG)
        body.pack(fill='both', expand=True, padx=12, pady=(0, 12))
        body.rowconfigure(0, weight=1)
        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=2)

        left, lb = ui.card(body, '画面', '板端 8090 直连 MJPEG；坏了自动重连')
        left.grid(row=0, column=0, sticky='nsew', padx=(0, 8))
        self._build_video(lb)

        right = tk.Frame(body, bg=T.BG)
        right.grid(row=0, column=1, sticky='nsew', padx=(8, 0))
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)

        # 物料识别后端（detection 参数 material_backend）：常驻在右栏顶部，
        # 生效值与回退警告都只认板端 state。
        c2 = tk.Frame(right, bg=T.SURFACE, padx=10, pady=8)
        c2.grid(row=0, column=0, sticky='ew')
        self._build_backend(c2)

        bottom = ttk.Notebook(right)
        bottom.grid(row=1, column=0, sticky='nsew', pady=(8, 0))
        self._bottom_nb = bottom
        calib_tab = tk.Frame(bottom, bg=T.SURFACE, padx=10, pady=8)
        params_tab = tk.Frame(bottom, bg=T.SURFACE, padx=10, pady=8)
        cand_tab = tk.Frame(bottom, bg=T.SURFACE, padx=10, pady=8)
        algo_tab = tk.Frame(bottom, bg=T.SURFACE, padx=10, pady=8)
        bottom.add(calib_tab, text='六色标定')
        bottom.add(params_tab, text='检测参数')
        bottom.add(cand_tab, text='候选明细')
        bottom.add(algo_tab, text='算法结果')
        self._build_calib(calib_tab)
        self._build_params(params_tab)
        self._build_candidates(cand_tab)
        self._build_algo_panel(algo_tab)

        self._paint_mode()
        # 自动开画面/轮询交给 on_show / on_event(conn) / on_theme 处理，
        # 避免主题重建时 build 先按默认 live 拉流、state_keep 再切算法模式。
        # （最近一次 state 由基类 mount 在 build 后回放）

    # ── 画面区 ──────────────────────────────────────────────────────────────
    def _build_video(self, body):
        # 画面模式：实时画面 | 转盘外圆 | 三圆环 | 叠放位 | 抓取区 | 阈值预览
        # 点算法按钮 = 让板端跑一次该算法 + 显示它自己的标注图（契约 V3_ALGO §4）。
        bar = tk.Frame(body, bg=T.SURFACE)
        bar.pack(fill='x')
        # 两行按钮：第一行 4 个（实时画面 + 前 3 个算法），第二行 3 个（抓取区/YOLO/阈值预览）
        # 固定两行，1520x940 和全屏都不裁切（窗口最小 1180 宽也够）。
        for row_modes in (MODE_ORDER[:4], MODE_ORDER[4:]):
            row = tk.Frame(bar, bg=T.SURFACE)
            row.pack(fill='x', pady=(0, 4))
            for mode, text in row_modes:
                btn = ui.button(row, text, lambda m=mode: self._on_mode_btn(m))
                btn.pack(side='left', padx=(0, 4))
                self._mode_btns[mode] = btn

        # 第二行：左侧说明 + 右侧叠加/测距/重连（窗口缩到最小 1180 宽也不被裁掉）
        ctrl_bar = tk.Frame(bar, bg=T.SURFACE)
        ctrl_bar.pack(fill='x', pady=(4, 0))
        tk.Label(ctrl_bar, text='点算法按钮 = 让板端跑一次，看这个算法自己的标注图',
                 bg=T.SURFACE, fg=T.TEXT_FAINT, font=T.FONT_LBL).pack(side='left')
        right_bar = tk.Frame(ctrl_bar, bg=T.SURFACE)
        right_bar.pack(side='right')
        self._measure_var = tk.BooleanVar(value=self._measure_on)
        tk.Checkbutton(right_bar, text='测距', variable=self._measure_var,
                       bg=T.SURFACE, fg=T.TEXT_FAINT, activebackground=T.SURFACE,
                       selectcolor=T.RAISED, font=T.FONT_LBL, bd=0,
                       highlightthickness=0, cursor='hand2',
                       command=self._on_measure_toggle).pack(
            side='right', padx=(6, 0))
        self._overlay_var = tk.BooleanVar(value=True)
        tk.Checkbutton(right_bar, text='板端叠加', variable=self._overlay_var,
                       bg=T.SURFACE, fg=T.TEXT_FAINT, activebackground=T.SURFACE,
                       selectcolor=T.RAISED, font=T.FONT_LBL, bd=0,
                       highlightthickness=0, cursor='hand2',
                       command=self._restart_reader).pack(side='right')
        ui.button(right_bar, '重连画面', self._restart_reader,
                  kind='ghost').pack(side='right', padx=(0, 8))

        # 阈值预览的小工具条（只有阈值预览模式显示）
        self._preview_bar = tk.Frame(body, bg=T.SURFACE)
        tk.Label(self._preview_bar, text='预览色', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        self._prev_color_var = tk.StringVar(value=PREVIEW_COLORS[0][1])
        self._prev_color_box = ttk.Combobox(
            self._preview_bar, textvariable=self._prev_color_var,
            values=[text for _i, text in PREVIEW_COLORS], width=16,
            state='readonly', font=T.FONT_LBL_S)
        self._prev_color_box.pack(side='left', padx=(4, 10))
        self._prev_color_box.bind('<<ComboboxSelected>>',
                                  lambda e: self._refresh_preview_now())
        tk.Label(self._preview_bar, text='压暗', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        self._dim_var = tk.DoubleVar(value=0.25)
        tk.Scale(self._preview_bar, from_=0.0, to=0.7, resolution=0.05,
                 orient='horizontal', variable=self._dim_var, showvalue=False,
                 length=76, bg=T.SURFACE, fg=T.TEXT_DIM, troughcolor=T.BG_DEEP,
                 highlightthickness=0, bd=0,
                 command=lambda v: self._refresh_preview_now()).pack(
            side='left', padx=(4, 10))
        self._preview_bar.pack(fill='x', pady=(4, 0))
        self._preview_bar.pack_forget()   # 默认实时画面模式，先藏起来

        self._stream_note = ui.notice(body, '画面：还没连板子', 'dim')
        self._stream_note.pack(fill='x', pady=(6, 4))

        self._canvas = tk.Canvas(body, bg=T.SURFACE_ALT, highlightthickness=0,
                                 height=380)
        self._canvas.pack(fill='both', expand=True)
        self._canvas.bind('<Configure>', lambda e: self._render_canvas())
        self._canvas.bind('<ButtonPress-1>', self._drag_press)
        self._canvas.bind('<B1-Motion>', self._drag_move)
        self._canvas.bind('<ButtonRelease-1>', self._drag_release)

        foot = tk.Frame(body, bg=T.SURFACE)
        foot.pack(fill='x', pady=(6, 0))
        tk.Label(foot, text='框选颜色', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        self._rect_color_var = tk.StringVar(value=COLORS[0][1])
        ttk.Combobox(foot, textvariable=self._rect_color_var,
                     values=[name for _s, name, _c in COLORS], width=6,
                     state='readonly', font=T.FONT_LBL_S).pack(
            side='left', padx=(4, 8))
        self._rect_btn = ui.button(foot, '框选学习', self._arm_rect, kind='ghost')
        self._rect_btn.pack(side='left')
        self._rect_note = ui.notice(
            foot, '先把颜色选好，再点「框选学习」，然后在画面上拖一个框', 'dim')
        self._rect_note.pack(side='left', fill='x', expand=True, padx=(10, 0))
        self._rect_bar = foot

        # 抓取区自己的框选条（只有抓取区模式显示）：下拉选区域 → 画面上拖框 = set_region
        self._pickup_bar = tk.Frame(body, bg=T.SURFACE)
        tk.Label(self._pickup_bar, text='框选区域', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        self._pickup_region_box = ttk.Combobox(
            self._pickup_bar, textvariable=self._pickup_region_var,
            values=[name for _slug, name in REGION_NAMES], width=7,
            state='readonly', font=T.FONT_LBL_S)
        self._pickup_region_box.pack(side='left', padx=(4, 8))
        ui.button(self._pickup_bar, '清空区域', self._clear_pickup_regions,
                  kind='ghost').pack(side='left')
        self._pickup_note = ui.notice(
            self._pickup_bar, '在画面上按住左键拖一个框 = 把当前区域设成这个框',
            'dim')
        self._pickup_note.pack(side='left', fill='x', expand=True, padx=(10, 0))
        self._pickup_bar.pack(fill='x', pady=(6, 0))
        self._pickup_bar.pack_forget()

    # ── 标定区 ──────────────────────────────────────────────────────────────
    def _build_calib(self, body):
        self._calib_kv = ui.KVTable(body, [
            ('状态', '--'), ('阈值来源', '--'), ('样本总计', '--'),
            ('背景样本', '--'), ('学习结果', '--'), ('告警', '--'),
        ], columns=2, key_width=12)
        self._calib_kv.pack(fill='x')
        self._sample_line = ui.notice(body, '各色样本：--', 'dim')
        self._sample_line.pack(fill='x', pady=(4, 0))

        grid = tk.Frame(body, bg=T.SURFACE)
        grid.pack(fill='x', pady=(8, 4))
        for i in range(3):
            grid.columnconfigure(i, weight=1)
        ui.button(grid, '一键六色标定', self._auto_calib,
                  kind='primary').grid(row=0, column=0, sticky='ew', padx=(0, 4))
        ui.button(grid, '学习阈值', self._learn).grid(
            row=0, column=1, sticky='ew', padx=4)
        ui.button(grid, '应用标定', self._apply).grid(
            row=0, column=2, sticky='ew', padx=(4, 0))
        ui.button(grid, '撤销一步', self._undo).grid(
            row=1, column=0, sticky='ew', padx=(0, 4), pady=(4, 0))
        ui.button(grid, '清除样本', self._clear).grid(
            row=1, column=1, sticky='ew', padx=4, pady=(4, 0))
        ui.button(grid, '复位标定', self._reset_calib, kind='danger').grid(
            row=1, column=2, sticky='ew', padx=(4, 0), pady=(4, 0))

        sample_line = tk.Frame(body, bg=T.SURFACE)
        sample_line.pack(fill='x', pady=(4, 0))
        tk.Label(sample_line, text='采样色号', bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side='left')
        self._sample_color_var = tk.StringVar(value=COLORS[0][1])
        ttk.Combobox(sample_line, textvariable=self._sample_color_var,
                     values=[name for _s, name, _c in COLORS], width=7,
                     state='readonly', font=T.FONT_LBL_S).pack(
            side='left', padx=(4, 6))
        ui.button(sample_line, '采样一次', self._sample, kind='ghost').pack(
            side='left')
        self._action_note = ui.notice(body, '动作结果会显示在这里', 'dim', wrap=420)
        self._action_note.pack(fill='x', pady=(6, 0))

    # ── 物料识别后端（detection 参数 material_backend）──────────────────────
    def _build_backend(self, body):
        # 生效值只认板端 state；板端说回退（backend_fallback=true）就在下面黄字提示。
        bk = tk.Frame(body, bg=T.SURFACE)
        bk.pack(fill='x')
        tk.Label(bk, text='物料识别后端', bg=T.SURFACE, fg=T.TEXT_STRONG,
                 font=T.FONT_LBL).pack(side='left')
        self._backend_actual = None
        self._backend_busy = False
        self._backend_var = tk.StringVar(value=BACKEND_OPTIONS[0][1])
        self._backend_box = ttk.Combobox(
            bk, textvariable=self._backend_var,
            values=[_text for _slug, _text in BACKEND_OPTIONS], width=16,
            state='readonly', font=T.FONT_LBL_S)
        self._backend_box.pack(side='left', padx=(4, 8))
        self._backend_box.bind('<<ComboboxSelected>>', self._on_backend_change)
        self._backend_note = ui.notice(body, '生效：--', 'dim', wrap=420)
        self._backend_note.pack(fill='x', pady=(2, 0))
        # 黄字警告固定占一个 holder，收起时只 pack_forget 里面的 notice，
        # 这样展开时不会跑到别的控件下面去。
        self._backend_warn_holder = tk.Frame(body, bg=T.SURFACE)
        self._backend_warn_holder.pack(fill='x')
        self._backend_warn = ui.notice(self._backend_warn_holder, '', 'warn',
                                       wrap=420)
        self._backend_warn_visible = False

    # ── 参数区 ──────────────────────────────────────────────────────────────
    def _build_params(self, body):

        bar = tk.Frame(body, bg=T.SURFACE)
        bar.pack(fill='x', pady=(0, 4))
        ui.button(bar, '丢弃此项', self._discard_one, kind='ghost').pack(side='left')
        ui.button(bar, '丢弃全部覆盖', self._discard_all,
                  kind='ghost').pack(side='left', padx=4)
        ui.button(bar, '全部复位', self._reset_params,
                  kind='ghost').pack(side='left', padx=4)
        ui.button(bar, '刷新', self._refresh, kind='ghost').pack(side='right')
        cols = ('label', 'value', 'source', 'default')
        self._tv_params = ui.tree(
            body, cols, headings=('参数', '生效值', '来源', '默认值'),
            widths=(150, 66, 52, 62), height=5, mono_cols=(1, 3),
            on_double=self._edit_param)
        self._tv_params.tag_configure('override', foreground=T.ACCENT)
        self._tv_params.tag_configure('calib', foreground=T.VIOLET)
        self._tv_params.tag_configure('rect', foreground=T.WARNING)
        self._tv_params.tag_configure('ros', foreground=T.TEXT_DIM)
        self._tv_params._frame.pack(fill='both', expand=True)
        self._param_note = ui.notice(body, '双击某一行改值；改过的行会用颜色标出来', 'dim')
        self._param_note.pack(fill='x', pady=(4, 0))

    # ── 物料识别后端（detection 参数 material_backend）──────────────────────
    def _on_backend_change(self, event=None):
        slug = BACKEND_VALUE.get(self._backend_var.get())
        if slug is None:
            return
        if slug == self._backend_actual and not self._backend_busy:
            return
        if slug == 'yolo' and not self.ctx.has_feature('yolo'):
            self._backend_note.set('板端未就绪：manifest 里没有 yolo 模块，'
                                   '切不了 YOLO 后端（等板端更新）', 'warn')
            self._backend_var.set(_backend_text(self._backend_actual))
            return
        if not self._require_link('切换识别后端'):
            self._backend_var.set(_backend_text(self._backend_actual))
            return
        self._backend_busy = True
        self._backend_note.set('正在把物料识别后端切到 %s …' % _backend_text(slug),
                               'info')
        ctx = self.ctx

        def done(result):
            self._backend_busy = False
            used = ''
            if isinstance(result, dict):
                used = _backend_info({'backend': result.get('backend')})['used'] or ''
            self._backend_note.set(
                '已切到 %s（板端回包）；以板端 state 生效值为准'
                % _backend_text(used or slug), 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        def err(exc):
            self._backend_busy = False
            self._backend_note.set('切后端失败：%s' % exc, 'err')
            self._backend_var.set(_backend_text(self._backend_actual))

        ctx.run(self.link.set_detection_backend, slug,
                on_done=done, on_error=err, label='切换识别后端')

    def _render_backend(self, det, data):
        """按板端 state 显示：实际生效后端 + 回退警告 + 模型信息（都原样显示）。"""
        det = det or {}
        data = data or {}
        if not getattr(self, '_backend_note', None):
            return
        info = _backend_info(det)
        used = info['used']
        fallback = info['fallback']
        if used:
            self._backend_actual = used
        if not self._backend_busy:
            try:
                self._backend_var.set(_backend_text(self._backend_actual))
            except Exception:
                pass
        if used:
            note_text = '生效：%s' % _backend_text(used)
            requested = info['requested']
            if requested and requested != used:
                note_text += '（请求 %s）' % _backend_text(requested)
        else:
            note_text = '生效：--（板端 state 还没给 backend 字段）'
        if info['yolo_available'] is False:
            note_text += '；板端 YOLO 模型不可用'
        ylo = data.get('yolo') if isinstance(data, dict) else None
        model = _model_text(ylo)
        # 正在用 YOLO（且没回退）时才单独一行写模型：板端给什么模型就显示什么
        # （现在是 coco，回退时这行没有意义，只留黄字警告）。
        if model and used == 'yolo' and not fallback:
            note_text += '\n模型：%s（板端）' % model
        self._backend_note.set(note_text,
                               'dim' if used not in (None, '') else 'warn')
        if fallback:
            reason = info['reason']
            if len(reason) > 16:
                reason = reason[:15] + '…'
            self._backend_warn.set(
                '已自动回退到颜色分割'
                + ('：%s' % reason if reason else ''), 'warn')
            if not self._backend_warn_visible:
                self._backend_warn.pack(fill='x', pady=(2, 0))
                self._backend_warn_visible = True
        elif self._backend_warn_visible:
            self._backend_warn.pack_forget()
            self._backend_warn_visible = False

    def _state_detection(self):
        state = self._last_state or {}
        return ((state.get('data') or {}).get('detection') or {})

    def _fallback_note(self):
        """板端 state 说已回退（backend_fallback=true）时的中文提示。"""
        info = _backend_info(self._state_detection())
        if not info['fallback']:
            return ''
        return ('板端已自动回退到颜色分割（backend_fallback=true）'
                + ('：%s' % info['reason'] if info['reason'] else ''))

    # ── 候选区 ──────────────────────────────────────────────────────────────
    def _build_candidates(self, body):
        bar = tk.Frame(body, bg=T.SURFACE)
        bar.pack(fill='x', pady=(0, 4))
        ui.button(bar, '扫一次看候选', self._scan, kind='primary').pack(side='left')
        self._cand_note = ui.notice(bar, '还没扫', 'dim')
        self._cand_note.pack(side='left', fill='x', expand=True, padx=(8, 0))
        cols = ('slug', 'pos', 'r', 'why', 'chroma')
        self._tv_cand = ui.tree(
            body, cols, headings=('颜色', '位置', '半径', '为什么', '色度'),
            widths=(58, 86, 46, 92, 52), height=6, mono_cols=(1, 2, 4))
        self._tv_cand.tag_configure('kept', foreground=T.SUCCESS)
        self._tv_cand.tag_configure('drop', foreground=T.TEXT_FAINT)
        self._tv_cand._frame.pack(fill='both', expand=True)

    # ── 算法结果 / 算法参数（契约 V3_ALGO §3/§4）───────────────────────────
    def _build_algo_panel(self, body):
        self._algo_note = ui.notice(
            body, '点上面「转盘外圆 / 三圆环 / 叠放位 / 抓取区 / YOLO 物料」按钮：'
                  '板端跑一次，画面显示它自己的标注图，这里显示数值', 'dim')
        self._algo_note.pack(fill='x')

        # 算法专属标定按钮（按当前算法显示：叠放位=基准线；抓取区=清空区域）
        self._algo_tools = tk.Frame(body, bg=T.SURFACE)
        self._algo_tools.pack(fill='x', pady=(6, 0))
        self._btn_stacked_calib = ui.button(
            self._algo_tools, '自动标定基准线', self._stacked_calibrate,
            kind='primary')

        # 折叠：算法参数（双击改值 → <f>/set；保存配置 → save；恢复默认 → reset）
        self._algo_params_toggle = ui.button(
            body, '算法参数 ▸', self._toggle_algo_params, kind='ghost')
        self._algo_params_toggle.pack(fill='x', pady=(6, 4))

        # 数值区可滚动：板端算法字段多（转盘 15+ 项），结果 tab 放不下
        scroll_box, inner = ui.scroll(body, height=180)
        scroll_box.pack(fill='both', expand=True, pady=(2, 0))
        self._algo_kv_holder = tk.Frame(inner, bg=T.SURFACE)
        self._algo_kv_holder.pack(fill='x', padx=2)
        self._algo_kv = ui.KVTable(
            self._algo_kv_holder, [('状态', '点上面算法按钮跑一次')],
            columns=1, key_width=14)
        self._algo_kv.pack(fill='x')
        self._algo_params_box = tk.Frame(inner, bg=T.SURFACE)
        pbar = tk.Frame(self._algo_params_box, bg=T.SURFACE)
        pbar.pack(fill='x')
        ui.button(pbar, '保存配置', self._algo_save,
                  kind='ghost').pack(side='left')
        ui.button(pbar, '恢复默认', self._algo_reset,
                  kind='ghost').pack(side='left', padx=4)
        ui.button(pbar, '刷新参数', self._load_algo_params,
                  kind='ghost').pack(side='right')
        self._tv_algo = ui.tree(
            self._algo_params_box, ('label', 'value', 'default', 'range'),
            headings=('参数', '现值', '默认', '范围'),
            widths=(215, 72, 72, 118), height=5, mono_cols=(1, 2, 3),
            on_double=self._edit_algo_param)
        self._tv_algo.tag_configure('override', foreground=T.ACCENT)
        self._tv_algo.tag_configure('readonly', foreground=T.TEXT_FAINT)
        self._tv_algo._frame.pack(fill='both', expand=True, pady=(4, 0))
        self._algo_param_note = ui.notice(
            self._algo_params_box,
            '双击改值 → 板端内存生效；改完想留着点「保存配置」', 'dim')
        self._algo_param_note.pack(fill='x', pady=(4, 0))
        self._algo_params_box.pack_forget()
        self._algo_params_open = False

    # ── 模式：实时 / 算法 / 阈值预览 ────────────────────────────────────────
    def _on_mode_btn(self, mode):
        """再点一次当前算法按钮 = 回实时画面（契约 V3_ALGO §4）。"""
        if mode in ALGO_MODES and self._mode == mode:
            self.set_mode('live')
            return
        self.set_mode(mode)

    def set_mode(self, mode):
        if mode not in ('live', 'preview') and mode not in ALGO_MODES:
            mode = 'live'
        self._mode = mode
        self._measure_pts = []
        self._paint_mode()
        self._cancel_loops()
        if mode == 'live':
            self._start_live()
            self._start_loops()
            return
        # 算法/阈值预览模式不需要 MJPEG 流，停掉读线程省 CPU
        self._stop_reader()
        self._render_canvas()
        if mode == 'preview':
            if not self.ctx.connected():
                self._stream_note.set('阈值预览需要先连板子', 'warn')
                return
            self._start_preview_loop()
        else:
            self._run_algo(mode)

    def _stop_reader(self):
        if self._reader is not None:
            try:
                self._reader.stop()
            except Exception:
                traceback.print_exc()
            self._reader = None
        self._frame_bytes = None

    def _paint_mode(self):
        mode = getattr(self, '_mode', 'live')
        for key, btn in getattr(self, '_mode_btns', {}).items():
            active = (key == mode)
            btn.configure(bg=T.ACCENT_DEEP if active else T.RAISED_HI,
                          fg=T.TEXT_STRONG if active else T.TEXT_DIM)
        # 阈值预览工具条 / 框选学习条 / 抓取区框选条：按模式显示
        try:
            if mode == 'preview':
                self._preview_bar.pack(fill='x', pady=(4, 0))
            else:
                self._preview_bar.pack_forget()
            if mode == 'pickup':
                self._rect_bar.pack_forget()
                self._pickup_bar.pack(fill='x', pady=(6, 0))
            else:
                self._pickup_bar.pack_forget()
                self._rect_bar.pack(fill='x', pady=(6, 0))
        except Exception:
            pass
        # 算法专属工具按钮 + 算法参数折叠区：只在该算法模式显示
        try:
            feat = mode if mode in ALGO_MODES else None
            for child in self._algo_tools.pack_slaves():
                child.pack_forget()
            if feat == 'stacked':
                self._btn_stacked_calib.pack(side='left')
            if feat in ALGO_HAS_PARAMS:
                self._algo_params_toggle.pack(fill='x', pady=(8, 4))
                self._algo_params_toggle.configure(
                    text='算法参数 %s' % ('▾' if self._algo_params_open else '▸'))
                if self._algo_params_open:
                    self._pack_algo_params()
            else:
                self._algo_params_toggle.pack_forget()
                self._algo_params_box.pack_forget()
        except Exception:
            pass
        try:
            self._canvas.configure(
                cursor='crosshair'
                if (mode == 'pickup' or self._rect_armed) else '')
        except Exception:
            pass

    def _start_live(self):
        if not self.ctx.connected():
            self._stream_note.set('画面：还没连板子', 'dim')
            return
        if not _PIL_OK:
            self._stream_note.set('画面：缺 Pillow，显示不了图像', 'err')
            return
        if self._reader is not None and self._reader.running:
            return
        overlay = 1 if self._overlay_var.get() else 0
        url = '%s/stream?overlay=%d' % (self.link.stream_base, overlay)
        self._reader = media.MjpegReader(
            url, on_status=lambda *a: self.ctx.shell.post(self._on_stream_status, *a))
        self._reader.start()
        self._stream_note.set('画面：正在连 %s …' % url, 'info')

    def _restart_reader(self):
        if self._reader is not None:
            try:
                self._reader.stop()
            except Exception:
                traceback.print_exc()
            self._reader = None
        self._start_live()
        self._start_loops()

    def _on_stream_status(self, state, detail=''):
        if not getattr(self, '_stream_note', None):
            return
        if state == 'online':
            self._stream_note.set('画面：已连上板端 8090', 'ok')
        elif state == 'error':
            self._stream_note.set('画面连不上：%s' % (detail or '检查板子电源/网线、'
                                                    '板端画面服务是否在跑'), 'err')
        else:
            self._stream_note.set('画面：%s' % (detail or state), 'dim')

    def _start_loops(self):
        if self._mode == 'live':
            self._live_after = self.after(LIVE_MS, self._poll_live)
        else:
            self._start_preview_loop()

    def _cancel_loops(self):
        for attr in ('_live_after', '_preview_after'):
            tid = getattr(self, attr, None)
            if tid is not None:
                self.after_cancel(tid)
                setattr(self, attr, None)

    def _poll_live(self):
        self._live_after = None
        if not getattr(self, '_canvas', None):
            return
        reader = self._reader
        if reader is not None:
            frame = reader.get_frame()
            if frame and frame is not self._frame_bytes:
                self._frame_bytes = frame
                self._show_jpeg(frame)
            if self._stream_note is not None:
                if reader.online:
                    age = reader.frame_age()
                    if self._measure_on:
                        self._stream_note.set(self._measure_hint(), 'info')
                    else:
                        self._stream_note.set(
                            '画面：在线 · 帧龄 %ss（板端 8090 直连）'
                            % ('--' if age is None else '%.2f' % age), 'ok')
                elif reader.error:
                    self._stream_note.set('画面：%s（自动重连中）' % reader.error,
                                          'warn')
        if self._mode == 'live':
            self._live_after = self.after(LIVE_MS, self._poll_live)

    # ── 阈值预览 ────────────────────────────────────────────────────────────
    def _start_preview_loop(self):
        self._preview_fail = 0
        if getattr(self, '_preview_after', None) is None:
            self._preview_after = self.after(10, self._preview_tick)

    def _refresh_preview_now(self):
        if self._mode != 'preview':
            return
        self._preview_fail = 0
        self._preview_tick()

    def _preview_tick(self):
        self._preview_after = None
        if not getattr(self, '_canvas', None) or self._mode != 'preview':
            return
        if not self.ctx.connected():
            self._stream_note.set('阈值预览需要先连板子', 'warn')
            return
        if not self._preview_busy:
            self._preview_busy = True
            color = PREVIEW_COLORS[self._prev_color_box.current()
                                   if self._prev_color_box.current() >= 0 else 0][0]
            dim = float(self._dim_var.get())
            self.ctx.run(self.link.preview, color, dim,
                         on_done=self._on_preview_ok,
                         on_error=self._on_preview_err,
                         label='阈值预览')
        self._preview_after = self.after(PREVIEW_MS, self._preview_tick)

    def _on_preview_ok(self, result):
        self._preview_busy = False
        self._preview_fail = 0
        if not isinstance(result, (tuple, list)) or len(result) < 1:
            return
        jpeg = result[0]
        meta = result[1] if len(result) > 1 else {}
        if not jpeg:
            return
        self._show_jpeg(jpeg)
        if getattr(self, '_stream_note', None) is not None:
            kept = meta.get('kept') if isinstance(meta, dict) else None
            self._stream_note.set('阈值预览：颜色 %s · 保留 %s 件（板端算的）'
                                  % (meta.get('color', '?') if isinstance(meta, dict) else '?',
                                     '--' if kept is None else kept), 'info')

    def _on_preview_err(self, err):
        self._preview_busy = False
        self._preview_fail += 1
        if getattr(self, '_stream_note', None) is not None:
            self._stream_note.set('阈值预览失败：%s' % err, 'err')
        if self._preview_fail >= 3:
            self._mode = 'live'
            self._paint_mode()
            self._cancel_loops()
            self._start_live()
            self._start_loops()

    # ── 画面渲染 / 拖框 ─────────────────────────────────────────────────────
    def _show_jpeg(self, data):
        if not _PIL_OK or not getattr(self, '_canvas', None):
            return
        try:
            img = Image.open(io.BytesIO(data))
            img.load()
        except Exception:
            return
        self._src_pil = img
        self._render_canvas()

    def _render_canvas(self):
        cv = getattr(self, '_canvas', None)
        if cv is None or not _PIL_OK:
            return
        w = max(cv.winfo_width(), 10)
        h = max(cv.winfo_height(), 10)
        cv.delete('frame')
        cv.delete('hint')
        cv.delete('drag')
        self._map = None
        if self._src_pil is None:
            cv.create_text(w // 2, h // 2, text='等待画面…\n先连上板子，画面直连 8090',
                           fill=T.TEXT_FAINT, font=T.FONT_LBL, tags='hint')
            return
        iw, ih = self._src_pil.size
        scale = min((w - 4) / float(iw), (h - 4) / float(ih))
        dw, dh = max(1, int(iw * scale)), max(1, int(ih * scale))
        ox, oy = (w - dw) // 2, (h - dh) // 2
        try:
            disp = self._src_pil.resize((dw, dh), Image.BILINEAR)
            self._photo = ImageTk.PhotoImage(disp)
        except Exception:
            traceback.print_exc()
            return
        cv.create_image(ox, oy, image=self._photo, anchor='nw', tags='frame')
        self._map = (ox, oy, dw, dh, iw, ih)
        self._draw_measure_overlay()

    def _canvas_to_image(self, x, y):
        if not self._map:
            return None
        ox, oy, dw, dh, iw, ih = self._map
        if not (ox <= x <= ox + dw and oy <= y <= oy + dh):
            return None
        ix = int((x - ox) * iw / float(dw))
        iy = int((y - oy) * ih / float(dh))
        return max(0, min(iw - 1, ix)), max(0, min(ih - 1, iy))

    # ── 像素测距（纯客户端，契约 V3_ALGO §4）──────────────────────────────
    def _on_measure_toggle(self):
        self._measure_on = bool(self._measure_var.get())
        if not self._measure_on:
            self._measure_pts = []
            self._draw_measure_overlay()
        try:
            self._canvas.configure(
                cursor='crosshair'
                if (self._measure_on or self._mode == 'pickup'
                    or self._rect_armed) else '')
        except Exception:
            pass
        if self._measure_on:
            self._stream_note.set(self._measure_hint(), 'info')
        else:
            self._stream_note.set('测距已关闭', 'dim')

    def _measure_hint(self):
        pts = self._measure_pts
        if len(pts) == 2:
            (x0, y0), (x1, y1) = pts
            dx, dy = x1 - x0, y1 - y0
            dist = (dx * dx + dy * dy) ** 0.5
            return ('测距：dx=%d px · dy=%d px · 距离=%.1f px（第三次点击清空）'
                    % (dx, dy, dist))
        if len(pts) == 1:
            return '测距：已点第 1 个点，再点一下量距离（第三次点击清空）'
        return '测距：左键点两个点算 dx/dy/距离，第三次点击清空'

    def _measure_click(self, x, y):
        point = self._canvas_to_image(x, y)
        if point is None:
            return
        # 契约：第三次点击清空（不是从新点重新开始）
        if len(self._measure_pts) >= 2:
            self._measure_pts = []
            self._draw_measure_overlay()
            self._stream_note.set('测距已清空：再点两个点重新量', 'dim')
            return
        self._measure_pts.append(point)
        self._draw_measure_overlay()
        if len(self._measure_pts) == 2:
            (x0, y0), (x1, y1) = self._measure_pts
            dx, dy = x1 - x0, y1 - y0
            dist = (dx * dx + dy * dy) ** 0.5
            self._stream_note.set(
                '测距：dx=%d px · dy=%d px · 距离=%.1f px（原图像素）'
                % (dx, dy, dist), 'ok')

    def _draw_measure_overlay(self):
        cv = getattr(self, '_canvas', None)
        if cv is None:
            return
        try:
            cv.delete('measure')
        except Exception:
            return
        if not self._map or not self._measure_pts:
            return
        ox, oy, dw, dh, iw, ih = self._map
        rx, ry = dw / float(iw), dh / float(ih)
        pts = self._measure_pts
        colors = ['#e5c07b', '#61afef']

        def screen(pt):
            return ox + pt[0] * rx, oy + pt[1] * ry

        for i, pt in enumerate(pts):
            sx, sy = screen(pt)
            cv.create_oval(sx - 5, sy - 5, sx + 5, sy + 5,
                           outline=colors[i], width=2, tags='measure')
            cv.create_text(sx + 9, sy - 10, text='(%d,%d)' % pt,
                           fill=colors[i], anchor='w', font=T.FONT_LBL,
                           tags='measure')
        if len(pts) == 2:
            (x0, y0), (x1, y1) = pts
            ax, ay = screen(pts[0])
            bx, by = screen(pts[1])
            cv.create_line(ax, ay, bx, by, fill=T.ACCENT,
                           width=2, dash=(6, 4), tags='measure')
            dx, dy = x1 - x0, y1 - y0
            dist = (dx * dx + dy * dy) ** 0.5
            cv.create_text((ax + bx) / 2, (ay + by) / 2 - 12,
                           text='dx=%d dy=%d  距离=%.1f px' % (dx, dy, dist),
                           fill=T.TEXT_STRONG, font=T.FONT_MONO_S,
                           tags='measure')

    def _arm_rect(self):
        if self._mode != 'live':
            self.set_mode('live')
        if not self.ctx.connected():
            self.warn('还没连板子', '先点上面「连接」，连上板子才能框选学习。')
            return
        self._rect_armed = not self._rect_armed
        self._rect_btn.configure(bg=T.ACCENT_DEEP if self._rect_armed
                                 else T.RAISED_HI)
        if self._rect_armed:
            self._rect_note.set('框选学习已就绪：在画面上按住左键拖一个框，'
                                '松手后学到「%s」' % self._rect_color_var.get(), 'info')
            try:
                self._canvas.configure(cursor='crosshair')
            except Exception:
                pass
        else:
            self._rect_note.set('已取消框选学习', 'dim')
            try:
                self._canvas.configure(cursor='')
            except Exception:
                pass

    # ── 拖框：像素测距 / 抓取区 / 框选学习 ──────────────────────────────────
    def _drag_press(self, event):
        if self._measure_on:
            self._measure_click(event.x, event.y)
            return
        if not self._map:
            return
        can_drag = (self._mode == 'pickup'
                    or (self._rect_armed and self._mode == 'live'))
        if not can_drag:
            return
        if self._canvas_to_image(event.x, event.y) is None:
            return
        self._drag = (event.x, event.y, None)
        self._canvas.delete('drag')

    def _drag_move(self, event):
        if not self._drag:
            return
        x0, y0, _rect = self._drag
        self._canvas.delete('drag')
        self._canvas.create_rectangle(x0, y0, event.x, event.y,
                                      outline=T.ACCENT, width=2, tags='drag')

    def _drag_release(self, event):
        if not self._drag:
            return
        x0, y0, _rect = self._drag
        self._drag = None
        self._canvas.delete('drag')
        if abs(event.x - x0) < _MIN_BOX or abs(event.y - y0) < _MIN_BOX:
            return
        p0 = self._canvas_to_image(x0, y0)
        p1 = self._canvas_to_image(event.x, event.y)
        if p0 is None or p1 is None:
            return
        (ix0, iy0), (ix1, iy1) = p0, p1
        x0, x1 = min(ix0, ix1), max(ix0, ix1)
        y0, y1 = min(iy0, iy1), max(iy0, iy1)
        if self._mode == 'pickup':
            self._set_pickup_region(x0, y0, x1, y1)
            return
        name = self._rect_color_var.get()
        slug = next((s for s, n, _c in COLORS if n == name), 'red')
        self._rect_armed = False
        self._rect_btn.configure(bg=T.RAISED_HI)
        try:
            self._canvas.configure(cursor='')
        except Exception:
            pass
        if not self.ctx.ask('框选学习',
                            '把框里的颜色学到「%s」并应用吗？\n'
                            '框选区域：(%d,%d)-(%d,%d)' % (name, x0, y0, x1, y1)):
            self._rect_note.set('框选学习取消', 'dim')
            return
        ctx = self.ctx

        def done(result):
            self._rect_note.set('框选学习已应用到「%s」：%s'
                                % (name, _short_result(result)), 'ok')
            self._calib_note('框选学习完成（%s）' % name, result, 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        self._rect_note.set('正在把框选区域发给板端…', 'info')
        ctx.run(self.link.calib, 'rect', color=slug, apply=1,
                x0=x0, y0=y0, x1=x1, y1=y1, on_done=done,
                label='框选学习')

    # ── 抓取区（契约 V3_ALGO §3：pickup/set_region、pickup/clear_regions）──
    def _set_pickup_region(self, x0, y0, x1, y1):
        if not self._require_link('框选抓取区'):
            return
        name = self._pickup_region_var.get()
        slug = next((s for s, n in REGION_NAMES if n == name), 'active')
        self._pickup_note.set('正在把「%s」设成 (%d,%d)-(%d,%d) …'
                              % (name, x0, y0, x1, y1), 'info')
        ctx = self.ctx

        def done(result):
            self._pickup_note.set('「%s」已写入板端：%s'
                                  % (name, _short_result(result)), 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        ctx.run(self.link.pickup_set_region, slug, x0, y0, x1, y1,
                on_done=done, label='框选%s' % name)

    def _clear_pickup_regions(self):
        if not getattr(self, '_pickup_note', None):
            return
        if not self._require_link('清空抓取区'):
            return
        if not self.ctx.ask('清空抓取区',
                            '把板端 左区 / 右区 / 下方 三个抓取区都清掉吗？'):
            return
        self._pickup_note.set('正在清空抓取区…', 'info')
        ctx = self.ctx

        def done(result):
            self._pickup_note.set('抓取区已清空：%s' % _short_result(result), 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        ctx.run(self.link.pickup_clear_regions, on_done=done,
                label='清空抓取区')

    # ── 算法动作：run + preview（契约 V3_ALGO §3/§4）───────────────────────
    def _reset_algo_kv(self, first=('状态', '正在跑…')):
        """清掉上一次算法留下的字段（换算法不混行）；只用 ui.KVTable 公开 API。"""
        holder = getattr(self, '_algo_kv_holder', None)
        if holder is None or not holder.winfo_exists():
            return None
        for child in holder.winfo_children():
            child.destroy()
        self._algo_kv = ui.KVTable(holder, [first], columns=1, key_width=14)
        self._algo_kv.pack(fill='x')
        return self._algo_kv

    def _run_algo(self, feature):
        label = ALGO_LABELS.get(feature, feature)
        if not self._require_link(label):
            self._mode = 'live'
            self._paint_mode()
            self._start_live()
            self._start_loops()
            return
        # manifest 里没有这个 feature = 板端还没上线：诚实提示「板端未就绪」，不抛异常
        if not self.ctx.has_feature(feature):
            self._algo_feature = feature
            self._algo_busy = False
            self._algo_result = None
            self._algo_meta = {}
            self._stream_note.set('「%s」板端未就绪：manifest 里没有这个模块' % label,
                                  'warn')
            self._algo_note.set('板端未就绪：manifest 里没有「%s」模块，'
                                '等板端更新后再点这个按钮' % label, 'warn')
            try:
                self._reset_algo_kv(('状态', '板端未就绪'))
                self._algo_kv.update_rows(
                    [('原因', 'manifest 里没有 feature「%s」' % feature)])
            except Exception:
                traceback.print_exc()
            self._paint_mode()
            return
        self._algo_feature = feature
        self._algo_busy = True
        self._algo_result = None
        self._algo_meta = {}
        self._stream_note.set('正在让板端跑「%s」：取数值 + 标注图…' % label, 'info')
        try:
            self._reset_algo_kv(('状态', '正在跑…'))
        except Exception:
            traceback.print_exc()
        run = getattr(self.link, '%s_run' % feature)
        preview = getattr(self.link, '%s_preview' % feature)

        def work():
            data = run()
            jpeg, meta = preview()
            return data, jpeg, meta

        ctx = self.ctx

        def done(result):
            self._algo_busy = False
            if not isinstance(result, (tuple, list)) or len(result) < 2:
                self._algo_note.set('板端回包看不懂：%r' % (result,), 'warn')
                return
            data, jpeg = result[0], result[1]
            meta = result[2] if len(result) > 2 else {}
            if not isinstance(meta, dict):
                meta = {}
            if jpeg:
                self._show_jpeg(jpeg)
            self._render_algo_result(feature, data, meta)

        def err(exc):
            self._algo_busy = False
            self._stream_note.set('「%s」没跑成：%s' % (label, exc), 'err')
            self._algo_note.set('板端说：%s' % exc, 'err')
            try:
                self._reset_algo_kv(('状态', '失败'))
                self._algo_kv.update_rows([('原因', str(exc))])
            except Exception:
                traceback.print_exc()
            self.log('warn', '算法「%s」失败：%s' % (label, exc))

        ctx.run(work, on_done=done, on_error=err, label='跑%s' % label)

    def _render_algo_result(self, feature, data, meta):
        """把板端 run 回包按字段名逐项渲染（不写死业务文案）。"""
        result = None
        process_ms = None
        if isinstance(data, dict):
            result = data.get('result')
            process_ms = data.get('process_ms', meta.get('process_ms'))
        if result is None:
            result = data if isinstance(data, dict) else {'result': data}
        if process_ms is None and isinstance(result, dict):
            process_ms = result.get('process_ms')
        rows = self._algo_rows(result, meta)
        try:
            self._reset_algo_kv(('状态', '已完成'))
            self._algo_kv.update_rows(rows or [('status', '板端没给字段')])
        except Exception:
            traceback.print_exc()
        self._algo_result = result if isinstance(result, dict) else {'result': result}
        self._algo_meta = meta
        detected = meta.get('detected')
        if detected is None and isinstance(result, dict):
            detected = result.get('detected')
        detail = meta.get('detail') or (result.get('detail')
                                        if isinstance(result, dict) else '') or ''
        head = ALGO_LABELS.get(feature, feature)
        if process_ms is not None:
            head += ' · %s ms' % _fmt_value(process_ms)
        if detected is not None:
            head += ' · ' + ('检测到' if detected else '未检测到')
        if feature == 'yolo':
            # 状态行写清楚「几个框」；模型信息照板端回包显示（现在板端是 COCO）
            count = _yolo_box_count(result)
            model = _model_text(result)
            yerr = ''
            classes = None
            if isinstance(result, dict):
                yerr = str(result.get('error') or '')
                classes = result.get('classes')
            yhead = 'YOLO 物料'
            if process_ms is not None:
                yhead += ' · %s ms' % _fmt_value(process_ms)
            if count is not None:
                yhead += ' · 检测到 %d 个框' % count
                if isinstance(classes, (list, tuple)) and classes and count:
                    names = '/'.join(str(c) for c in classes[:3])
                    if len(classes) > 3:
                        names += '…'
                    yhead += '：%s' % names
            elif detected is not None:
                yhead += ' · ' + ('检测到' if detected else '未检测到')
            self._stream_note.set('%s（板端标注图）' % yhead,
                                  'ok' if (count or detected) else 'warn')
            if yerr:
                note = '板端 YOLO 报错：%s' % yerr
            elif detail:
                note = detail
                if model:
                    note += '；模型：%s' % model
            elif model:
                note = '板端已跑完 YOLO；模型：%s' % model
            else:
                note = '板端已跑完 YOLO；数值是板端回包原字段'
            fb = self._fallback_note()
            if fb:
                note = fb + '；' + note
            self._algo_note.set(note,
                                'warn' if (yerr or detected is False or fb)
                                else 'dim')
            try:
                self._bottom_nb.select(3)
            except Exception:
                pass
            if feature in ALGO_HAS_PARAMS and self._algo_params_open:
                self._load_algo_params()
            self._paint_mode()
            return
        self._stream_note.set('%s（板端标注图）' % head,
                              'ok' if detected else 'warn')
        self._algo_note.set(
            detail or '%s 已跑完；数值是板端回包原字段' % ALGO_LABELS.get(feature, feature),
            'warn' if detected is False else 'dim')
        try:
            self._bottom_nb.select(3)
        except Exception:
            pass
        if feature in ALGO_HAS_PARAMS and self._algo_params_open:
            self._load_algo_params()
        self._paint_mode()

    def _algo_rows(self, result, meta):
        rows = []
        seen = set()

        def add(key, value):
            key = str(key)
            if key in seen:
                return
            seen.add(key)
            rows.append((key, _algo_value_text(value)))

        if isinstance(result, dict):
            for key, value in result.items():
                add(key, value)
        elif result is not None:
            add('result', result)
        if isinstance(meta, dict):
            for key in ('feature', 'process_ms', 'detected'):
                if key in meta and meta.get(key) is not None:
                    add(key, meta.get(key))
        return rows

    def _pack_algo_params(self):
        """算法参数折叠区固定放在数值区上方（数值区可滚动，放下面会被滚出视野）。"""
        holder = getattr(self, '_algo_kv_holder', None)
        try:
            if holder is not None and holder.winfo_exists():
                self._algo_params_box.pack(fill='both', expand=True,
                                           before=holder)
            else:
                self._algo_params_box.pack(fill='both', expand=True)
        except Exception:
            traceback.print_exc()

    def _toggle_algo_params(self):
        self._algo_params_open = not self._algo_params_open
        if self._algo_params_open:
            self._pack_algo_params()
            self._load_algo_params()
        else:
            self._algo_params_box.pack_forget()
        try:
            self._algo_params_toggle.configure(
                text='算法参数 %s' % ('▾' if self._algo_params_open else '▸'))
        except Exception:
            pass

    def _load_algo_params(self):
        feature = self._algo_feature
        if feature not in ALGO_HAS_PARAMS:
            if getattr(self, '_algo_param_note', None) is not None:
                self._algo_param_note.set('这个算法没有可调参数', 'dim')
            return
        if not self._require_link('拉算法参数'):
            return
        self._algo_param_note.set('正在从板端拉「%s」参数…'
                                  % ALGO_SHORT.get(feature, feature), 'info')
        ctx = self.ctx

        def done(params):
            self._render_algo_params(feature, params or [])

        def err(exc):
            self._algo_param_note.set('拉参数失败：%s' % exc, 'err')

        ctx.run(getattr(self.link, '%s_params' % feature),
                on_done=done, on_error=err, label='拉算法参数')

    def _render_algo_params(self, feature, params):
        if isinstance(params, dict):
            values = params.get('params')
            if values is None:
                values = params.get('values') or params.get('items')
            params = values if isinstance(values, list) else []
        tv = getattr(self, '_tv_algo', None)
        if tv is None:
            return
        try:
            tv.delete(*tv.get_children())
        except Exception:
            return
        self._algo_params = {}
        readonly_count = 0
        count = 0
        for item in params:
            if not isinstance(item, dict):
                continue
            key = item.get('key')
            if key in (None, ''):
                continue
            key = str(key)
            readonly = (bool(item.get('readonly') or item.get('read_only')
                             or item.get('fixed'))
                        or key in READONLY_PARAM_KEYS)
            self._algo_params[key] = item
            lo = item.get('lo', item.get('min'))
            hi = item.get('hi', item.get('max'))
            if lo is None and hi is None:
                rng = '--'
            elif hi is None:
                rng = '≥ %s' % _fmt_value(lo)
            elif lo is None:
                rng = '≤ %s' % _fmt_value(hi)
            else:
                rng = '%s ~ %s' % (_fmt_value(lo), _fmt_value(hi))
            tags = []
            if item.get('source') == 'override':
                tags.append('override')
            if readonly:
                tags.append('readonly')
                readonly_count += 1
            try:
                tv.insert('', 'end',
                          values=(item.get('label') or key,
                                  _param_text(item.get('value')),
                                  _param_text(item.get('default')), rng),
                          tags=tuple(tags))
            except Exception:
                traceback.print_exc()
                continue
            count += 1
        if count:
            note = '共 %d 项；双击改值 → 板端内存生效，要保留就点「保存配置」' % count
            if readonly_count:
                note += '（%d 项只读，双击会提示）' % readonly_count
            self._algo_param_note.set(note, 'dim')
        else:
            self._algo_param_note.set('板端说这个算法没有参数（或还没实现）', 'warn')

    def _edit_algo_param(self, event=None):
        tv = getattr(self, '_tv_algo', None)
        if tv is None:
            return
        feature = self._algo_feature
        if feature not in ALGO_HAS_PARAMS:
            return
        row = tv.identify_row(event.y) if event is not None else ''
        if not row:
            selection = tv.selection()
            row = selection[0] if selection else ''
        if not row:
            return
        try:
            key = list(self._algo_params.keys())[tv.index(row)]
        except Exception:
            self._algo_param_note.set('不知道该改哪一项，刷新参数再试', 'warn')
            return
        item = self._algo_params.get(key) or {}
        if (item.get('readonly') or item.get('read_only') or item.get('fixed')
                or key in READONLY_PARAM_KEYS):
            self._algo_param_note.set('「%s」由板端决定，只读（不能在这里改）'
                                      % (item.get('label') or key), 'warn')
            return
        current = item.get('value')
        shown = simpledialog.askstring(
            '改算法参数',
            '%s（%s）\n当前：%s\n默认：%s'
            % (item.get('label') or key, key, _fmt_value(current),
               _fmt_value(item.get('default'))),
            initialvalue='' if current is None else _fmt_value(current),
            parent=self.frame)
        if shown is None:
            return
        try:
            value = _parse_like(shown, current)
        except (TypeError, ValueError):
            self._algo_param_note.set('输入的不是合法值：%s' % shown, 'err')
            return
        lo = item.get('lo', item.get('min'))
        hi = item.get('hi', item.get('max'))
        try:
            if lo is not None and float(value) < float(lo):
                raise ValueError
            if hi is not None and float(value) > float(hi):
                raise ValueError
        except (TypeError, ValueError):
            self._algo_param_note.set('超出板端允许范围 %s ~ %s'
                                      % (_fmt_value(lo), _fmt_value(hi)), 'warn')
            return
        ctx = self.ctx

        def done(result):
            self._algo_param_note.set('已改「%s」= %s：%s'
                                      % (item.get('label') or key,
                                         _fmt_value(value), _short_result(result)),
                                      'ok')
            self._load_algo_params()

        def err(exc):
            self._algo_param_note.set('改参数失败：%s' % exc, 'err')

        self._algo_param_note.set('正在把 %s = %s 发给板端…'
                                  % (key, _fmt_value(value)), 'info')
        ctx.run(getattr(self.link, '%s_set' % feature), key, value,
                on_done=done, on_error=err, label='改算法参数')

    def _algo_save(self):
        feature = self._algo_feature
        if feature not in ALGO_HAS_PARAMS:
            if getattr(self, '_algo_param_note', None) is not None:
                self._algo_param_note.set('这个算法没有可保存的参数', 'dim')
            return
        if not self._require_link('保存配置'):
            return
        ctx = self.ctx
        self._algo_param_note.set('正在让板端保存「%s」配置…'
                                  % ALGO_SHORT.get(feature, feature), 'info')

        def done(result):
            self._algo_param_note.set('已保存：%s' % _short_result(result), 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        def err(exc):
            self._algo_param_note.set('保存失败：%s' % exc, 'err')

        ctx.run(getattr(self.link, '%s_save' % feature),
                on_done=done, on_error=err, label='保存配置')

    def _algo_reset(self):
        feature = self._algo_feature
        if feature not in ALGO_HAS_PARAMS:
            return
        if not self._require_link('恢复默认'):
            return
        if not self.ctx.ask('恢复默认', '把「%s」参数恢复成板端默认值吗？'
                            % ALGO_SHORT.get(feature, feature)):
            return
        ctx = self.ctx
        self._algo_param_note.set('正在恢复默认…', 'info')

        def done(result):
            self._algo_param_note.set('已恢复默认：%s' % _short_result(result), 'ok')
            self._load_algo_params()

        def err(exc):
            self._algo_param_note.set('恢复默认失败：%s' % exc, 'err')

        ctx.run(getattr(self.link, '%s_reset' % feature),
                on_done=done, on_error=err, label='恢复默认')

    def _stacked_calibrate(self):
        if not self._require_link('自动标定基准线'):
            return
        ctx = self.ctx
        self._algo_note.set('正在让板端找中环和上下基准线…', 'info')

        def done(result):
            self._algo_note.set('基准线标定完成：%s' % _short_result(result), 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')
            if self._mode == 'stacked':
                self._run_algo('stacked')

        def err(exc):
            self._algo_note.set('基准线标定失败：%s' % exc, 'err')

        ctx.run(self.link.stacked_calibrate, on_done=done,
                on_error=err, label='自动标定基准线')

    # ── 标定动作 ────────────────────────────────────────────────────────────
    def _calib_note(self, title, result, level='ok'):
        if getattr(self, '_action_note', None) is not None:
            self._action_note.set('%s：%s' % (title, _short_result(result)), level)
        self.log({'ok': 'ok', 'warn': 'warn'}.get(level, 'info'),
                 '%s：%s' % (title, _short_result(result)))

    def _auto_calib(self):
        if not self._require_link('一键六色标定'):
            return
        ctx = self.ctx
        self._action_note.set('正在让板端拾取六色（先不应用）…', 'info')

        def dry(result):
            res = result if isinstance(result, dict) else {}
            picked = res.get('picked') or []
            if isinstance(picked, (list, tuple)):
                n = len(picked)
                names = '、'.join(str(it.get('name') or it.get('color') or '?')
                                 for it in picked if isinstance(it, dict))
            else:                                    # 兼容 picked=<个数>
                n, names = int(picked or 0), ''
            note = res.get('note') or ''
            warns = [str(w) for w in (res.get('warnings') or [])]
            kept_after = res.get('kept_after')
            if n < 6:
                text = '只拾取到 %d 件（%s），没有应用。%s' % (n, names or '—', note)
                self._action_note.set(text, 'warn')
                self.log('warn', '一键标定只拾取到 %d 件：%s' % (n, '；'.join(warns[:2]) or note))
                ctx.run(self.link.refresh_state, label='刷新状态')
                return
            diff = res.get('diff') or {}
            bands = diff.get('hue_bands')
            band_txt = ''
            if isinstance(bands, (list, tuple)) and len(bands) >= 2:
                band_txt = ' '.join('[%s..%s]' % (b[1], b[2])
                                    for b in (bands[1] or [])
                                    if isinstance(b, (list, tuple)) and len(b) >= 3)
            msg = ('板端拾取到 %d 件：%s\n\n新色带：%s\n应用后预计认出 %s/6 件。'
                   % (n, names or '—', band_txt or '（见色带表）',
                      kept_after if kept_after is not None else '?'))
            if warns:
                msg += '\n\n板端提醒：\n- ' + '\n- '.join(warns[:3])
            msg += '\n\n现在应用到运行参数吗？'
            if not ctx.ask('一键六色标定', msg):
                self._action_note.set('板端已拾取六色，但没有应用（可以稍后点「应用标定」）',
                                      'warn')
                ctx.run(self.link.refresh_state, label='刷新状态')
                return

            def applied(res2):
                got = (res2 or {}).get('kept_after')
                self._calib_note('一键六色标定（已应用）',
                                 {'applied': True, 'kept_after': got}, 'ok')
                self._action_note.set(
                    '一键六色标定已应用：认出 %s/6 件' % (got if got is not None else '?'),
                    'ok')
                ctx.run(self.link.refresh_state, label='刷新状态')

            ctx.run(self.link.calib, 'auto', apply=1, on_done=applied,
                    label='应用一键标定')

        ctx.run(self.link.calib, 'auto', apply=0, on_done=dry,
                label='一键六色标定')

    def _learn(self):
        self._simple_calib('learn', '学习阈值')

    def _apply(self):
        self._simple_calib('apply', '应用标定')

    def _undo(self):
        self._simple_calib('undo', '撤销一步标定')

    def _clear(self):
        self._confirm_calib('clear', '清除样本',
                            '清除板端收集的所有颜色样本？清完要重新采样/标定。')

    def _reset_calib(self):
        self._confirm_calib('reset', '复位标定',
                            '把板端标定复位到默认？运行中的识别会回到未标定状态。')

    def _sample(self):
        if not self._require_link('采样'):
            return
        name = self._sample_color_var.get()
        slug = next((s for s, n, _c in COLORS if n == name), 'red')
        ctx = self.ctx

        def done(result):
            self._calib_note('采样「%s」' % name, result, 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        ctx.run(self.link.calib, 'sample', color=slug, on_done=done,
                label='采样 %s' % name)

    def _simple_calib(self, name, label):
        if not self._require_link(label):
            return
        ctx = self.ctx

        def done(result):
            self._calib_note(label, result, 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        ctx.run(self.link.calib, name, on_done=done, label=label)

    def _confirm_calib(self, name, label, text):
        if not self._require_link(label):
            return
        if not self.ctx.ask(label, text + '\n\n确定吗？'):
            return
        self._simple_calib(name, label)

    # ── 参数 ────────────────────────────────────────────────────────────────
    def _render_params(self, params):
        tv = getattr(self, '_tv_params', None)
        if tv is None:
            return
        self._params = {p.get('key'): p for p in params if isinstance(p, dict)}
        try:
            selected = tv.selection()
        except Exception:
            selected = ()
        tv.delete(*tv.get_children())
        for key, item in self._params.items():
            source = str(item.get('source') or '')
            tag = source if source in ('override', 'calib', 'rect', 'ros') else ''
            values = (item.get('label') or key,
                      _fmt_value(item.get('value'), item.get('kind')),
                      SOURCE_LABEL.get(source, source or '--'),
                      _fmt_value(item.get('default'), item.get('kind')))
            tv.insert('', 'end', iid=key, values=values, tags=(tag,) if tag else ())
        for key in selected:
            if tv.exists(key):
                try:
                    tv.selection_set(key)
                except Exception:
                    pass
        if getattr(self, '_param_note', None) is not None:
            changed = [p for p in params if isinstance(p, dict)
                       and p.get('source') == 'override']
            if changed:
                self._param_note.set('%d 项参数被改过（颜色高亮）；双击可再改，'
                                     '改坏了点「丢弃全部覆盖」' % len(changed), 'info')
            else:
                self._param_note.set('双击某一行改值；改过的行会用颜色标出来', 'dim')

    def _selected_param(self):
        tv = getattr(self, '_tv_params', None)
        if tv is None:
            return None
        sel = tv.selection()
        if not sel:
            self.warn('没选参数', '先在上面参数表里点一行，再点按钮。')
            return None
        return self._params.get(sel[0])

    def _edit_param(self, event=None):
        item = None
        tv = getattr(self, '_tv_params', None)
        if tv is None:
            return
        if event is not None:
            row = tv.identify_row(event.y)
            if row:
                item = self._params.get(row)
        if item is None:
            item = self._selected_param()
        if item is None:
            return
        key = item.get('key')
        kind = str(item.get('kind') or '')
        current = item.get('value')
        lo, hi = item.get('min'), item.get('max')
        hint = item.get('note') or ''
        prompt = '当前值：%s\n%s\n输入新值：%s' % (
            _fmt_value(current, kind),
            ('范围 %s ~ %s' % (_fmt_value(lo), _fmt_value(hi))) if lo is not None else '',
            ('（开/关，1/0）' if kind == 'bool' else ''))
        text = simpledialog.askstring(
            '改参数：%s' % (item.get('label') or key),
            prompt + (('\n说明：%s' % hint) if hint else ''),
            initialvalue=_fmt_value(current, kind), parent=self.ctx.window)
        if text is None:
            return
        try:
            value = _parse_value(text, kind)
        except ValueError as exc:
            self.warn('值不对', '%s' % exc)
            return
        if lo is not None or hi is not None:
            try:
                if lo is not None and value < lo:
                    self.warn('超出范围', '最小是 %s' % _fmt_value(lo))
                    return
                if hi is not None and value > hi:
                    self.warn('超出范围', '最大是 %s' % _fmt_value(hi))
                    return
            except TypeError:
                pass
        ctx = self.ctx

        def done(result):
            self._param_note.set('已设置 %s = %s（板端返回：%s）'
                                 % (key, _fmt_value(value, kind),
                                    _short_result(result)), 'ok')
            self.log('ok', '设置参数 %s = %s' % (key, _fmt_value(value, kind)))
            ctx.run(self.link.refresh_state, label='刷新状态')

        ctx.run(self.link.set_param, key, value, on_done=done, label='改参数 %s' % key)

    def _discard_one(self):
        item = self._selected_param()
        if item is None or not self._require_link('丢弃参数覆盖'):
            return
        key = item.get('key')
        if item.get('source') != 'override':
            self._param_note.set('「%s」当前来源是%s，没被覆盖过，不用丢弃'
                                 % (item.get('label') or key,
                                    SOURCE_LABEL.get(item.get('source'), '默认')), 'dim')
            return
        ctx = self.ctx

        def done(result):
            self._param_note.set('已丢弃 %s 的覆盖，回到板端默认/标定值' % key, 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        ctx.run(self.link.discard_params, [key], on_done=done,
                label='丢弃 %s 的覆盖' % key)

    def _discard_all(self):
        if not self._require_link('丢弃全部覆盖'):
            return
        keys = [k for k, p in self._params.items() if p.get('source') == 'override']
        if not keys:
            self._param_note.set('没有覆盖过的参数，全是默认/标定值', 'dim')
            return
        if not self.ctx.ask('丢弃全部覆盖',
                            '把 %d 项被改过的参数全部丢回默认？' % len(keys)):
            return
        ctx = self.ctx

        def done(result):
            self._param_note.set('已丢弃 %d 项覆盖' % len(keys), 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        ctx.run(self.link.discard_params, keys, on_done=done,
                label='丢弃全部覆盖')

    def _reset_params(self):
        if not self._require_link('复位参数'):
            return
        if not self.ctx.ask('全部复位', '把所有检测参数复位到板端默认值？'):
            return
        ctx = self.ctx

        def done(result):
            self._param_note.set('参数已全部复位到默认', 'ok')
            ctx.run(self.link.refresh_state, label='刷新状态')

        ctx.run(self.link.reset_params, on_done=done, label='全部复位参数')

    def _refresh(self):
        if not self.ctx.connected():
            self.warn('还没连板子', '先点上面「连接」。')
            return
        self.ctx.run(self.link.refresh_state, label='刷新状态',
                     on_done=lambda _r: self._param_note.set('已刷新', 'ok'))

    # ── 候选 ────────────────────────────────────────────────────────────────
    def _scan(self):
        if not self._require_link('扫候选'):
            return
        ctx = self.ctx

        def done(result):
            data = result if isinstance(result, dict) else {}
            cands = data.get('candidates') or []
            kept = data.get('kept')
            expected = data.get('expected', 6)
            tv = self._tv_cand
            tv.delete(*tv.get_children())
            for i, c in enumerate(cands[:80]):
                if not isinstance(c, dict):
                    continue
                ok = bool(c.get('kept')) if 'kept' in c else bool(c.get('why') == '通过')
                pos = '(%s,%s)' % (_fmt_value(c.get('cx')), _fmt_value(c.get('cy')))
                tv.insert('', 'end',
                          values=(SLUG_NAME.get(c.get('slug'), c.get('slug') or '?'),
                                  pos, _fmt_value(c.get('r')),
                                  c.get('why') or ('通过' if ok else '--'),
                                  _fmt_value(c.get('chroma'))),
                          tags=('kept' if ok else 'drop',))
            self._cand_note.set('候选 %d 个 · 板端保留 %s/%s'
                                % (len(cands), kept if kept is not None else '--',
                                   expected), 'ok')
            self.log('info', '扫候选：%d 个候选，板端保留 %s/%s'
                     % (len(cands), kept, expected))

        ctx.run(self.link.probe, on_done=done, label='扫候选')

    # ── 状态 / 事件 / 生命周期 ──────────────────────────────────────────────
    def _require_link(self, label):
        if self.ctx.connected():
            return True
        self.warn('还没连板子', '「%s」要先连上板子：点上面「连接」。' % label)
        return False

    def _per_color_text(self, per_color):
        """把板端 per_color 渲染成人话（板端每色可能是数字或 {n,hue,sat,chroma}）。"""
        parts = []
        for slug, _name, _c in COLORS:
            val = per_color.get(slug, 0)
            if isinstance(val, dict):
                val = val.get('n', val.get('samples', 0))
            parts.append('%s%s' % (SLUG_NAME.get(slug, slug), val))
        return ' '.join(parts)

    def on_state(self, state):
        self._last_state = state
        data = (state or {}).get('data') or {}
        if not getattr(self, '_calib_kv', None):
            return
        conn = data.get('connection') or {}
        cal = data.get('calibration') or {}
        det = data.get('detection') or {}
        params = data.get('params') or []
        if cal:
            applied = bool(cal.get('applied'))
            need = cal.get('need') or {}
            per_color = cal.get('per_color') or {}
            warns = cal.get('warnings') or []
            self._calib_kv.update_rows([
                ('状态', '已应用（%s）' % (cal.get('applied_ago') or '--')
                 if applied else '未应用'),
                ('阈值来源', '板端标定' if applied else '板端默认'),
                ('样本总计', '共 %s 个（每色至少 %s）'
                 % (cal.get('sample_total', 0), need.get('per_color', 3))),
                ('背景样本', '%s/%s' % (cal.get('bg_samples', 0), need.get('bg', 5))),
                ('学习结果', '已学习' if cal.get('learned') else '未学习'),
                ('告警', '；'.join(str(w) for w in warns[:2]) if warns else '无'),
            ])
            if getattr(self, '_sample_line', None) is not None:
                self._sample_line.set('各色样本：%s'
                                      % (self._per_color_text(per_color) or '--'), 'dim')
        self._render_params(params)
        self._render_backend(det, data)
        # 算法模式：用板端 /state 里缓存的该算法结果刷新「算法结果」卡
        algo_feature = self._mode if self._mode in ALGO_MODES else None
        if algo_feature and not self._algo_busy:
            cached = data.get(algo_feature)
            if isinstance(cached, dict) and cached:
                rows = self._algo_rows(cached, None)
                if rows:
                    try:
                        if self._algo_result is None:
                            self._reset_algo_kv(('状态', '板端当前状态'))
                        self._algo_kv.update_rows(rows)
                    except Exception:
                        traceback.print_exc()
                    self._algo_result = cached
        if getattr(self, '_cand_note', None) is not None and det:
            self._cand_note.set('当前识别 %s/%s%s' % (
                det.get('kept'), det.get('expected', 6),
                '，缺失：' + '、'.join(str(m) for m in (det.get('missing') or []))
                if det.get('missing') else ''), 'ok' if det.get('kept') else 'warn')
        if getattr(self, '_head_note', None) is not None:
            if self.ctx.is_mock():
                self._head_note.set('模拟板端：画面来自 8090（如果板子在线），'
                                    '状态/参数/标定都是模拟数据', 'warn')
            elif conn and not conn.get('online'):
                self._head_note.set('板端画面掉线：%s' % (conn.get('ring') or {}).get(
                    'detail', '检查相机话题'), 'warn')

    def on_event(self, evt):
        if not isinstance(evt, dict) or evt.get('topic') != 'conn':
            return
        if evt.get('connected'):
            if self._mode == 'live':
                self._start_live()
                self._start_loops()
            elif self._mode in ALGO_MODES:
                self._run_algo(self._mode)
            else:
                self._start_loops()
        else:
            self._cancel_loops()
            self._stop_reader()
            self._src_pil = None
            self._render_canvas()
            if getattr(self, '_stream_note', None) is not None:
                self._stream_note.set('画面：板子已断开', 'dim')

    def on_show(self):
        if self._mode == 'live':
            self._start_live()
        self._start_loops()

    def on_hide(self):
        self._cancel_loops()
        self._stop_reader()

    # ── 主题重建状态保留（P0-2：替代 build 里的 getattr 状态抢救）──────────
    def snapshot(self):
        try:
            region = self._pickup_region_var.get()
        except Exception:
            region = None
        return {'mode': getattr(self, '_mode', 'live'),
                'measure_on': bool(getattr(self, '_measure_on', False)),
                'pickup_region': region}

    def state_keep(self, snap):
        if not snap:
            return
        self._mode = snap.get('mode') or 'live'
        self._measure_on = bool(snap.get('measure_on'))
        try:
            if self._measure_var is not None:
                self._measure_var.set(self._measure_on)
            if self._pickup_region_var is not None and snap.get('pickup_region'):
                self._pickup_region_var.set(snap['pickup_region'])
        except Exception:
            pass
        self._paint_mode()

    def on_theme(self):
        # 基类 on_theme 已完成 snapshot → teardown（停 reader/loops）→ build → state_keep
        super().on_theme()
        if not self.ctx.connected():
            return
        if self._mode == 'live':
            self._start_live()
            self._start_loops()
        elif self._mode in ALGO_MODES:
            self.after(30, lambda: self._run_algo(self._mode))
        else:
            self._start_loops()

    def on_teardown(self):
        """停轮询定时器 + MJPEG reader 线程（主题重建/关窗都走这里，P0-2）。"""
        self._cancel_loops()
        self._stop_reader()


def _parse_value(text, kind):
    text = str(text).strip()
    kind = (kind or '').lower()
    if kind == 'bool':
        low = text.lower()
        if low in ('1', 'true', 'on', 'yes', '开', '是'):
            return True
        if low in ('0', 'false', 'off', 'no', '关', '否'):
            return False
        raise ValueError('这个参数只认开/关（1/0）')
    if kind == 'int':
        try:
            return int(float(text))
        except ValueError:
            raise ValueError('这个参数要填整数')
    if kind == 'float':
        try:
            return float(text)
        except ValueError:
            raise ValueError('这个参数要填数字')
    return text


def _short_result(result, limit=110):
    """把板端动作回执压成一句话（回执字段由板端决定，这里只显示）。"""
    if result is None:
        return '完成'
    if isinstance(result, dict):
        parts = []
        for key, value in result.items():
            if value is None or isinstance(value, (dict, list, tuple)):
                continue
            parts.append('%s=%s' % (key, _fmt_value(value)))
            if len(parts) >= 4:
                break
        text = '，'.join(parts)
        return text or '完成'
    if isinstance(result, (list, tuple)):
        return '完成（%d 项）' % len(result)
    text = str(result)
    return text[:limit] + ('…' if len(text) > limit else '')


def _parse_like(text, sample):
    """按现值类型解析用户输入（算法参数没有 kind 字段，靠现值推断）。"""
    text = str(text).strip()
    if isinstance(sample, bool):
        low = text.lower()
        if low in ('1', 'true', 'on', 'yes', '开', '是'):
            return True
        if low in ('0', 'false', 'off', 'no', '关', '否'):
            return False
        raise ValueError('这个参数只认开/关')
    if isinstance(sample, int) and not isinstance(sample, bool):
        return int(float(text))
    if isinstance(sample, float):
        return float(text)
    return text


def _algo_value_text(value):
    """算法结果字段值 → 可读文本（键名照板端原样，值做轻度格式化）。"""
    if isinstance(value, bool):
        return '开' if value else '关'
    if value is None:
        return '--'
    if isinstance(value, float):
        return _fmt_value(value)
    if isinstance(value, dict):
        return ', '.join('%s=%s' % (key, _algo_value_text(val))
                         for key, val in list(value.items())[:8])
    if isinstance(value, (list, tuple)):
        if len(value) <= 6 and all(isinstance(v, (str, int, float, bool))
                                   for v in value):
            return ', '.join(_algo_value_text(v) for v in value)
        return '共 %d 项' % len(value)
    text = str(value)
    return text[:120] + ('…' if len(text) > 120 else '')

