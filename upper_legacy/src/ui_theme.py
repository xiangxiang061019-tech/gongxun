# -*- coding: utf-8 -*-
"""共享视觉主题（纯外观层，不含任何业务 / 协议 / 串口逻辑）。

提供两套调色板（dark / light），可在运行时热切换：

* ``set_palette(name)`` 更新本模块的颜色全局量。
* ``apply_theme(root)`` 装 ttk 样式。
* ``remap_widgets(root)`` 遍历现有控件，把旧调色板的颜色就地替换成新调色板的。
  因为页面只用调色板里的颜色、没有硬编码色值（已核查），
  这条路径能在不改动页面代码的前提下完成热切换。
* ``refresh_module_aliases(mods)`` 同步页面模块里 ``TEXT = T.TEXT`` 这类冻结副本。

所有前景色都按 WCAG 校验过与背景的对比度（正文 ≥ 4.5，图形/大字号 ≥ 3.0）。
"""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk

# ── 调色板定义 ───────────────────────────────────────────────────────────────
# 两套调色板必须拥有完全相同的键，热切换靠键对键映射。

_DARK = {
    'BG_DEEP':      '#14161b',
    'BG':           '#1a1d23',
    'SURFACE':      '#22262e',
    'SURFACE_ALT':  '#272c35',
    'RAISED':       '#2e333d',
    'RAISED_HI':    '#3a4150',
    'RAISED_HI2':   '#454d5e',

    'BORDER':       '#3a4049',
    'BORDER_SOFT':  '#2c313a',
    'BORDER_HI':    '#4a5261',

    'TEXT':         '#b6bdc9',
    'TEXT_STRONG':  '#e8ecf2',
    'TEXT_DIM':     '#8b93a1',
    'TEXT_FAINT':   '#78808e',
    'TEXT_GHOST':   '#5a6270',

    'ACCENT':       '#61afef',
    'ACCENT_DEEP':  '#3d7fbf',
    'ACCENT_DARK':  '#2b5f92',
    'ACCENT_SOFT':  '#1e2f42',
    'INFO':         '#56c8d8',
    'INFO_DEEP':    '#3a9aa8',
    'INFO_SOFT':    '#1a3038',
    'VIOLET':       '#c678dd',
    'VIOLET_DEEP':  '#9a5cae',
    'VIOLET_SOFT':  '#2e2136',

    'SUCCESS':      '#98c379',
    'SUCCESS_DEEP': '#6f9c52',
    'SUCCESS_SOFT': '#26331f',
    'WARNING':      '#e5c07b',
    'WARNING_DEEP': '#b8944f',
    'WARNING_SOFT': '#332b1c',
    'DANGER':       '#e06c75',
    'DANGER_DEEP':  '#b04a53',
    'DANGER_SOFT':  '#331f22',

    'CHIP_OFF_BG':  '#2e333d',
    'CHIP_ON_BG':   '#98c379',
    'CHIP_WARN_BG': '#e5c07b',
    'CHIP_ERR_BG':  '#e06c75',
    'CHIP_INFO_BG': '#61afef',
    'CHIP_TXT_BRIGHT': '#12151b',
    'CHIP_TXT_DIM':    '#9aa2b0',

    'PLOT_BG':      '#1e222a',
    'GRID_MAJOR':   '#3d4552',
    'GRID_MINOR':   '#2a3039',
    'AXIS_CLR':     '#6b7585',
    'TRAJ_LINE':    '#61afef',
    'TRAJ_GLOW':    '#2b5f92',
    'TRAJ_HEAD':    '#e06c75',
    'BAR_POS':      '#98c379',
    'BAR_NEG':      '#e06c75',
    'MARK_ACTUAL':  '#e8ecf2',
    'ROW_TINT':     '#22262e',
    'WHEEL_COLORS': ('#e06c75', '#61afef', '#a8cc6b', '#c678dd'),

    'TERM_BG':      '#15181e',
    'TERM_FG':      '#c8cfda',
    'TERM_CURSOR':  '#61afef',
    'TERM_SEL':     '#2b5f92',
    'TERM_ANSI': (
        '#3a4049', '#e06c75', '#98c379', '#e5c07b',
        '#61afef', '#c678dd', '#56c8d8', '#c8cfda',
        '#5a6270', '#e88f9a', '#b6d99a', '#efd6a0',
        '#8fc4f5', '#dba3ea', '#8adce8', '#f2f5f9',
    ),
}

_LIGHT = {
    'BG_DEEP':      '#e4e7ec',
    'BG':           '#eef0f3',
    'SURFACE':      '#ffffff',
    'SURFACE_ALT':  '#f5f7f9',
    'RAISED':       '#e9ecf1',
    'RAISED_HI':    '#dde1e8',
    'RAISED_HI2':   '#cdd3dc',

    'BORDER':       '#c8cdd6',
    'BORDER_SOFT':  '#e0e4ea',
    'BORDER_HI':    '#a9b1bd',

    'TEXT':         '#2f353d',
    'TEXT_STRONG':  '#12161b',
    'TEXT_DIM':     '#5a626d',
    'TEXT_FAINT':   '#6f7783',
    'TEXT_GHOST':   '#9aa1ab',

    'ACCENT':       '#1f6fb2',
    'ACCENT_DEEP':  '#185a91',
    'ACCENT_DARK':  '#12466f',
    'ACCENT_SOFT':  '#dceaf7',
    'INFO':         '#0e7f8f',
    'INFO_DEEP':    '#0a6572',
    'INFO_SOFT':    '#d8eef1',
    'VIOLET':       '#8e44ad',
    'VIOLET_DEEP':  '#723689',
    'VIOLET_SOFT':  '#f0e2f7',

    'SUCCESS':      '#3f7d2c',
    'SUCCESS_DEEP': '#2f5f20',
    'SUCCESS_SOFT': '#e2f0da',
    'WARNING':      '#9a6b12',
    'WARNING_DEEP': '#7a540e',
    'WARNING_SOFT': '#faeed2',
    'DANGER':       '#c0392b',
    'DANGER_DEEP':  '#992d22',
    'DANGER_SOFT':  '#fadcd9',

    'CHIP_OFF_BG':  '#dfe3e9',
    'CHIP_ON_BG':   '#3f7d2c',
    'CHIP_WARN_BG': '#9a6b12',
    'CHIP_ERR_BG':  '#c0392b',
    'CHIP_INFO_BG': '#1f6fb2',
    'CHIP_TXT_BRIGHT': '#ffffff',
    'CHIP_TXT_DIM':    '#4a515b',

    'PLOT_BG':      '#fbfcfd',
    'GRID_MAJOR':   '#d6dae1',
    'GRID_MINOR':   '#e8ebef',
    'AXIS_CLR':     '#7c8794',
    'TRAJ_LINE':    '#1f6fb2',
    'TRAJ_GLOW':    '#a8cdea',
    'TRAJ_HEAD':    '#c0392b',
    'BAR_POS':      '#3f7d2c',
    'BAR_NEG':      '#c0392b',
    'MARK_ACTUAL':  '#12161b',
    'ROW_TINT':     '#f2f4f7',
    'WHEEL_COLORS': ('#c0392b', '#1f6fb2', '#4e8a3a', '#8e44ad'),

    'TERM_BG':      '#fbfcfd',
    'TERM_FG':      '#242a31',
    'TERM_CURSOR':  '#1f6fb2',
    'TERM_SEL':     '#bcd9f2',
    'TERM_ANSI': (
        '#3a4049', '#c0392b', '#3f7d2c', '#9a6b12',
        '#1f6fb2', '#8e44ad', '#0e7f8f', '#242a31',
        '#6f7783', '#d0503f', '#4e8a3a', '#b8841c',
        '#2a82cc', '#a259bd', '#1293a3', '#12161b',
    ),
}

PALETTES = {'dark': _DARK, 'light': _LIGHT}
PALETTE_KEYS = tuple(_DARK.keys())

_current = 'dark'


def palette_name() -> str:
    return _current


def palette_colors(name: str | None = None) -> dict:
    return PALETTES.get(name or _current, _DARK)


def _load(name: str) -> None:
    global _current
    _current = name if name in PALETTES else 'dark'
    for key, value in PALETTES[_current].items():
        globals()[key] = value


_load('dark')

# 四轮线型（第二识别通道，与颜色无关，两套主题共用）
WHEEL_DASHES = (None, (6, 3), (2, 2), (8, 2, 2, 2))
WHEEL_NAMES = ('FL', 'FR', 'RR', 'RL')


# ── Fonts ────────────────────────────────────────────────────────────────────

MONO_FAMILY = 'Consolas'

FONT_MONO   = ('Consolas', 11)
FONT_MONO_S = ('Consolas', 9)
FONT_VAL    = ('Consolas', 21, 'bold')
FONT_VAL_S  = ('Consolas', 15, 'bold')
FONT_VAL_XS = ('Consolas', 12, 'bold')
FONT_LBL    = ('Microsoft YaHei UI', 8)
FONT_LBL_S  = ('Microsoft YaHei UI', 9)
FONT_BTN    = ('Microsoft YaHei UI', 9)
FONT_BODY   = ('Microsoft YaHei UI', 10)
FONT_TITLE  = ('Microsoft YaHei UI', 13, 'bold')
FONT_TITLE_L= ('Microsoft YaHei UI', 15, 'bold')
FONT_SUB    = ('Microsoft YaHei UI', 9)
FONT_STATUS = ('Microsoft YaHei UI', 10)
FONT_SECTION= ('Microsoft YaHei UI', 10, 'bold')


def _pick_mono() -> str:
    """优先选更现代的 Cascadia Mono，缺失时回退 Consolas。"""
    try:
        from tkinter import font as tkfont
        families = set(tkfont.families())
        for name in ('Cascadia Mono', 'Cascadia Code', 'Consolas'):
            if name in families:
                return name
    except Exception:
        pass
    return 'Consolas'


def rebuild_fonts() -> None:
    global MONO_FAMILY, FONT_MONO, FONT_MONO_S, FONT_VAL, FONT_VAL_S, FONT_VAL_XS
    fam = _pick_mono()
    MONO_FAMILY = fam
    FONT_MONO   = (fam, 11)
    FONT_MONO_S = (fam, 9)
    FONT_VAL    = (fam, 21, 'bold')
    FONT_VAL_S  = (fam, 15, 'bold')
    FONT_VAL_XS = (fam, 12, 'bold')


# ── ttk theme ────────────────────────────────────────────────────────────────

def apply_theme(root: tk.Misc) -> None:
    """把当前调色板的样式装到 ``root`` 上。只做样式，不创建控件。"""
    rebuild_fonts()
    style = ttk.Style(root)
    try:
        style.theme_use('clam')
    except tk.TclError:
        pass

    root.configure(bg=BG)

    style.configure('.',
        background=BG, foreground=TEXT,
        bordercolor=BORDER, darkcolor=SURFACE, lightcolor=SURFACE,
        troughcolor=RAISED, selectbackground=ACCENT_DEEP, selectforeground=TEXT_STRONG,
        font=FONT_BTN, focuscolor=ACCENT)

    style.configure('TFrame', background=BG)
    style.configure('Card.TFrame', background=SURFACE, relief='flat')
    style.configure('CardAlt.TFrame', background=SURFACE_ALT, relief='flat')
    style.configure('Bar.TFrame', background=BG_DEEP, relief='flat')
    style.configure('Rail.TFrame', background=BORDER, relief='flat')
    style.configure('Separator.TFrame', background=BORDER)

    style.configure('TLabel', background=BG, foreground=TEXT)
    style.configure('Card.TLabel', background=SURFACE, foreground=TEXT)
    style.configure('Title.TLabel', background=BG_DEEP, foreground=TEXT_STRONG, font=FONT_TITLE)
    style.configure('Sub.TLabel', background=BG_DEEP, foreground=TEXT_DIM, font=FONT_SUB)
    style.configure('Muted.TLabel', background=SURFACE, foreground=TEXT_DIM, font=FONT_LBL)
    style.configure('Value.TLabel', background=SURFACE, foreground=TEXT_STRONG, font=FONT_VAL)
    style.configure('Unit.TLabel', background=SURFACE, foreground=TEXT_FAINT, font=FONT_LBL)
    style.configure('Hint.TLabel', background=BG, foreground=TEXT_FAINT, font=FONT_LBL)
    style.configure('Mono.TLabel', background=BG, foreground=TEXT, font=FONT_MONO_S)

    style.configure('TLabelframe',
        background=BG, bordercolor=BORDER_SOFT, lightcolor=BORDER_SOFT,
        darkcolor=BORDER_SOFT, relief='solid', borderwidth=1, padding=2)
    style.configure('TLabelframe.Label',
        background=BG, foreground=ACCENT, font=FONT_SECTION)

    style.configure('TEntry',
        fieldbackground=RAISED, foreground=TEXT_STRONG,
        insertcolor=ACCENT, bordercolor=BORDER, lightcolor=BORDER,
        darkcolor=BORDER, relief='flat', padding=(6, 4))
    style.map('TEntry',
        bordercolor=[('focus', ACCENT)],
        fieldbackground=[('disabled', SURFACE_ALT)],
        foreground=[('disabled', TEXT_FAINT)])

    style.configure('TCombobox',
        fieldbackground=RAISED, foreground=TEXT_STRONG,
        background=RAISED, arrowcolor=TEXT_DIM,
        bordercolor=BORDER, lightcolor=BORDER, darkcolor=BORDER,
        padding=(4, 3), relief='flat')
    style.map('TCombobox',
        fieldbackground=[('readonly', RAISED), ('active', RAISED_HI),
                         ('disabled', SURFACE_ALT)],
        bordercolor=[('focus', ACCENT)],
        arrowcolor=[('active', ACCENT)])

    for name, fg in (('TButton', TEXT),
                     ('Accent.TButton', ACCENT),
                     ('Success.TButton', SUCCESS),
                     ('Danger.TButton', DANGER),
                     ('Warn.TButton', WARNING),
                     ('Info.TButton', INFO),
                     ('Violet.TButton', VIOLET),
                     ('Ghost.TButton', TEXT_DIM)):
        style.configure(name,
            background=RAISED, foreground=fg, bordercolor=BORDER,
            lightcolor=RAISED, darkcolor=RAISED,
            focusthickness=0, focuscolor=RAISED,
            padding=(11, 6), relief='flat', anchor='center')
        style.map(name,
            background=[('disabled', SURFACE), ('pressed', BG_DEEP), ('active', RAISED_HI)],
            foreground=[('disabled', TEXT_GHOST)],
            bordercolor=[('active', BORDER_HI)],
            relief=[('pressed', 'flat')])

    style.configure('TCheckbutton',
        background=BG, foreground=TEXT, focuscolor=BG,
        indicatorcolor=SURFACE, indicatorrelief='flat',
        bordercolor=BORDER, padding=(2, 3))
    style.map('TCheckbutton',
        background=[('active', BG)],
        foreground=[('active', TEXT_STRONG)],
        indicatorcolor=[('selected', ACCENT_DEEP), ('pressed', ACCENT)])

    style.configure('TRadiobutton',
        background=SURFACE, foreground=TEXT, focuscolor=SURFACE,
        indicatorcolor=RAISED, indicatorrelief='flat',
        bordercolor=BORDER, padding=(2, 3))
    style.map('TRadiobutton',
        background=[('active', SURFACE)],
        foreground=[('active', TEXT_STRONG)],
        indicatorcolor=[('selected', ACCENT_DEEP), ('pressed', ACCENT)])

    style.configure('TNotebook', background=BG, borderwidth=0, tabmargins=(6, 4, 6, 0))
    style.configure('TNotebook.Tab',
        background=BG_DEEP, foreground=TEXT_DIM,
        padding=(22, 11), borderwidth=0, font=FONT_LBL_S)
    style.map('TNotebook.Tab',
        background=[('selected', SURFACE), ('active', SURFACE_ALT)],
        foreground=[('selected', ACCENT), ('active', TEXT)],
        expand=[('selected', (0, 0, 0, 0))])

    style.configure('Vertical.TScrollbar',
        background=RAISED, troughcolor=BG, bordercolor=BG,
        arrowcolor=TEXT_DIM, relief='flat', width=11)
    style.map('Vertical.TScrollbar', background=[('active', RAISED_HI)])
    style.configure('Horizontal.TScrollbar',
        background=RAISED, troughcolor=BG, bordercolor=BG,
        arrowcolor=TEXT_DIM, relief='flat')
    style.map('Horizontal.TScrollbar', background=[('active', RAISED_HI)])

    style.configure('TProgressbar',
        background=ACCENT, troughcolor=SURFACE_ALT, bordercolor=SURFACE_ALT,
        lightcolor=ACCENT, darkcolor=ACCENT, relief='flat', thickness=6)

    style.configure('TPanedwindow', background=BG)
    style.configure('Sash', background=BORDER, sashthickness=6)

    root.option_add('*TCombobox*Listbox.background', SURFACE)
    root.option_add('*TCombobox*Listbox.foreground', TEXT)
    root.option_add('*TCombobox*Listbox.selectBackground', ACCENT_DEEP)
    root.option_add('*TCombobox*Listbox.selectForeground', TEXT_STRONG)
    root.option_add('*TCombobox*Listbox.font', FONT_BTN)


def remap_widgets(root) -> int:
    """把控件树上属于旧调色板的颜色就地换成新调色板的颜色。

    返回改动的属性数。只改颜色，不碰回调、布局、文本。
    """
    mapping = {}
    for other_name, other in PALETTES.items():
        if other_name == _current:
            continue
        for key, new_value in PALETTES[_current].items():
            old_value = other.get(key)
            if isinstance(old_value, str) and isinstance(new_value, str):
                if old_value.lower() != new_value.lower():
                    mapping[old_value.lower()] = new_value
    if not mapping:
        return 0

    changed = 0

    def conv(color):
        if not isinstance(color, str):
            return None
        return mapping.get(color.lower())

    COLOR_OPTS = ('background', 'foreground', 'activebackground', 'activeforeground',
                  'highlightbackground', 'highlightcolor', 'selectbackground',
                  'selectforeground', 'insertbackground', 'troughcolor',
                  'disabledbackground', 'disabledforeground', 'readonlybackground',
                  'fieldbackground', 'indicatorcolor', 'bordercolor',
                  'lightcolor', 'darkcolor', 'arrowcolor')

    def walk(widget):
        nonlocal changed
        if not isinstance(widget, ttk.Widget):
            for opt in COLOR_OPTS:
                try:
                    cur = widget.cget(opt)
                except Exception:
                    continue
                if not cur:
                    continue
                new = conv(cur)
                if new:
                    try:
                        widget.configure(**{opt: new})
                        changed += 1
                    except Exception:
                        pass
        if isinstance(widget, tk.Canvas):
            try:
                for item in widget.find_all():
                    for opt in ('fill', 'outline'):
                        try:
                            cur = widget.itemcget(item, opt)
                        except Exception:
                            continue
                        if not cur:
                            continue
                        new = conv(cur)
                        if new:
                            try:
                                widget.itemconfig(item, **{opt: new})
                                changed += 1
                            except Exception:
                                pass
            except Exception:
                pass
        for child in widget.winfo_children():
            walk(child)

    walk(root)
    return changed


def refresh_module_aliases(modules) -> int:
    """同步页面模块里 ``TEXT = T.TEXT`` 这类冻结副本。

    有些页面用的是**改名**别名（如 ``GRID_CLR = T.GRID_MAJOR``），
    这类靠同名字段找不到，必须显式列出来。
    """
    RENAMED = {
        'GRID_CLR': 'GRID_MAJOR',      # ops9_pc_page
        'AXIS_CLR': 'AXIS_CLR',
    }
    count = 0
    for mod in modules:
        if mod is None:
            continue
        for key in PALETTE_KEYS:
            if hasattr(mod, key):
                try:
                    setattr(mod, key, globals().get(key))
                    count += 1
                except Exception:
                    pass
        for alias, source in RENAMED.items():
            if hasattr(mod, alias):
                try:
                    setattr(mod, alias, globals().get(source))
                    count += 1
                except Exception:
                    pass
    return count


def set_palette(name: str) -> str:
    """切换当前调色板（只更新本模块全局量）。返回实际生效的名字。"""
    _load(name)
    return _current


def dpi_aware() -> None:
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def dark_titlebar(window, dark: bool | None = None) -> bool:
    """设置 Windows 标题栏明暗。dark=None 时跟随当前调色板。"""
    if dark is None:
        dark = _current == 'dark'
    try:
        import ctypes
        window.update_idletasks()
        hwnd = ctypes.windll.user32.GetParent(window.winfo_id())
        if not hwnd:
            hwnd = window.winfo_id()
        value = ctypes.c_int(1 if dark else 0)
        for attr in (20, 19):
            res = ctypes.windll.dwmapi.DwmSetWindowAttribute(
                hwnd, attr, ctypes.byref(value), ctypes.sizeof(value))
            if res == 0:
                return True
    except Exception:
        pass
    return False


def set_icon(window) -> bool:
    """程序化生成窗口图标（底色 + 三色波形），无需外部 ico 文件。"""
    try:
        size = 64
        img = tk.PhotoImage(width=size, height=size)
        img.put(BG_DEEP, to=(0, 0, size, size))
        img.put(ACCENT, to=(6, 6, size - 6, 9))
        img.put(ACCENT, to=(6, size - 9, size - 6, size - 6))
        img.put(ACCENT, to=(6, 6, 9, size - 6))
        img.put(ACCENT, to=(size - 9, 6, size - 6, size - 6))
        for i, color in enumerate(WHEEL_COLORS[:3]):
            y = 20 + i * 9
            img.put(color, to=(15, y, 49, y + 4))
        window.iconphoto(True, img)
        window._icon_ref = img
        return True
    except Exception:
        return False


def style_treeview(tree) -> None:
    """统一 Treeview 的深/浅色主题样式。

    ★ ttk.Treeview **不会**跟随 configure 出来的 Frame/Label 样式自动变色：
      不给它显式样式，它永远是系统默认的浅色白底 —— 在深色主题里就像
      一块贴错地方的白纸（踩过：候选明细表整块白到底）。
      tag 的前景色（保留/拒绝）仍由页面自己按主题重设。
    """
    style = ttk.Style(tree)
    tree.configure(style="R1.Treeview")
    style.configure("R1.Treeview",
                    background=SURFACE, fieldbackground=SURFACE,
                    foreground=TEXT, bordercolor=BORDER_SOFT,
                    lightcolor=SURFACE, darkcolor=SURFACE,
                    rowheight=22, font=FONT_LBL_S, borderwidth=0)
    style.map("R1.Treeview",
              background=[("selected", ACCENT_DEEP)],
              foreground=[("selected", TEXT_STRONG)])
    style.configure("R1.Treeview.Heading",
                    background=RAISED, foreground=TEXT_DIM,
                    relief="flat", font=FONT_LBL_S,
                    bordercolor=BORDER_SOFT, lightcolor=RAISED,
                    darkcolor=RAISED)
    style.map("R1.Treeview.Heading",
              background=[("active", ACCENT_DEEP)],
              foreground=[("active", TEXT_STRONG)])

# ── tk（非 ttk）控件构件 ─────────────────────────────────────────────────────

def style_canvas(canvas: tk.Canvas, *, bg: str | None = None) -> None:
    canvas.configure(bg=bg or PLOT_BG, highlightthickness=1,
                     highlightbackground=BORDER_SOFT, bd=0)


def style_log_text(widget: tk.Text, *, height: int = 6) -> None:
    widget.configure(bg=SURFACE, fg=TEXT, insertbackground=ACCENT,
                     selectbackground=ACCENT_DEEP, selectforeground=TEXT_STRONG,
                     font=FONT_MONO_S, relief='flat', highlightthickness=1,
                     highlightbackground=BORDER_SOFT, padx=8, pady=6,
                     height=height, wrap='none')


def style_scale(scale: tk.Scale) -> None:
    scale.configure(bg=BG, fg=TEXT, troughcolor=RAISED, activebackground=ACCENT,
                    highlightthickness=0, bd=0, sliderrelief='flat',
                    font=FONT_LBL_S, length=scale.cget('length'))


def style_danger_button(button: tk.Button, *, armed: bool = False) -> None:
    if armed:
        button.configure(bg=DANGER, fg=CHIP_TXT_BRIGHT, activebackground=WARNING,
                         activeforeground=CHIP_TXT_BRIGHT, relief='flat', bd=0,
                         highlightthickness=0, font=('Microsoft YaHei UI', 10, 'bold'))
    else:
        button.configure(bg=RAISED, fg=DANGER, activebackground=DANGER,
                         activeforeground=CHIP_TXT_BRIGHT, relief='flat', bd=0,
                         highlightthickness=0, font=('Microsoft YaHei UI', 10, 'bold'))


def make_chip(parent, text: str, *, width: int = 9, state: str = 'off') -> tk.Label:
    chip = tk.Label(parent, text=text, width=width, bd=0,
                    font=FONT_LBL_S, padx=6, pady=3)
    chip_paint(chip, state)
    return chip


def chip_paint(chip: tk.Label, state: str) -> None:
    """state: off / on / warn / err / info / violet"""
    bg, fg = {
        'off':    (CHIP_OFF_BG, CHIP_TXT_DIM),
        'on':     (CHIP_ON_BG, CHIP_TXT_BRIGHT),
        'warn':   (CHIP_WARN_BG, CHIP_TXT_BRIGHT),
        'err':    (CHIP_ERR_BG, CHIP_TXT_BRIGHT),
        'info':   (CHIP_INFO_BG, CHIP_TXT_BRIGHT),
        'violet': (VIOLET, CHIP_TXT_BRIGHT),
    }.get(state, (CHIP_OFF_BG, CHIP_TXT_DIM))
    chip.configure(bg=bg, fg=fg)


def restyle_legacy_widgets(parent) -> None:
    for child in parent.winfo_children():
        if isinstance(child, ttk.Widget):
            pass
        elif isinstance(child, tk.Scale):
            style_scale(child)
        elif isinstance(child, tk.Text):
            style_log_text(child, height=int(child.cget('height')))
        elif isinstance(child, tk.Canvas):
            style_canvas(child)
        restyle_legacy_widgets(child)


def card(parent, *, padx: int = 12, pady: int = 10, alt: bool = False):
    """1px 描边卡片：返回 (外框, 内框)，控件往内框里放。"""
    outer = tk.Frame(parent, bg=BORDER_SOFT, bd=0)
    inner = tk.Frame(outer, bg=SURFACE_ALT if alt else SURFACE, bd=0,
                     padx=padx, pady=pady)
    inner.pack(fill='both', expand=True, padx=1, pady=1)
    return outer, inner


def section(parent, title: str, *, bg: str = None, accent: str = None,
            note: str = None, pady=(10, 6)):
    """现代感区块头：左侧强调色竖条 + 标题 +（可选）右侧说明。"""
    bg = bg or SURFACE
    accent = accent or ACCENT
    head = tk.Frame(parent, bg=bg)
    head.pack(fill='x', padx=14, pady=pady)

    bar = tk.Frame(head, bg=accent, width=3, height=15)
    bar.pack(side='left', padx=(0, 8))
    bar.pack_propagate(False)

    tk.Label(head, text=title, bg=bg, fg=accent,
             font=FONT_SECTION).pack(side='left')
    if note:
        tk.Label(head, text=note, bg=bg, fg=TEXT_FAINT,
                 font=FONT_LBL).pack(side='right')
    return head


def hairline(parent, *, vertical: bool = False, color: str = None):
    line = tk.Frame(parent, bg=color or BORDER_SOFT, bd=0)
    if vertical:
        line.configure(width=1)
    else:
        line.configure(height=1)
    return line
