# -*- coding: utf-8 -*-
"""通用界面零件：卡片 / 分区 / 键值表 / 步骤条 / 标签 / 图片视图 / 按钮 / 提示条。

页面的“长相”都从这里来，业务逻辑一律不进这里。所有颜色字体取自 ui_theme，
换主题时只要重建控件（Page.on_theme 的默认实现）就能全部跟着变。
"""
import io
import tkinter as tk
from tkinter import ttk

import ui_theme as T


# ── 基础小件 ────────────────────────────────────────────────────────────────
def label(parent, text='', *, font=None, fg=None, bg=None, wrap=None,
          anchor='w', justify='left', **kw):
    w = tk.Label(parent, text=text, font=font or T.FONT_BODY,
                 fg=fg or T.TEXT, bg=bg or T.SURFACE, anchor=anchor,
                 justify=justify, **kw)
    if wrap:
        w.configure(wraplength=wrap)
    return w


def button(parent, text, command, *, kind='normal', width=None, font=None,
           state='normal'):
    """kind: normal / primary / danger / ghost / success"""
    colors = {
        'normal': (T.RAISED_HI, T.TEXT, T.RAISED_HI2),
        'primary': (T.ACCENT_DEEP, T.TEXT_STRONG, T.ACCENT_DARK),
        'success': (T.SUCCESS_DEEP, T.TEXT_STRONG, T.SUCCESS),
        'danger': (T.DANGER_DEEP, T.TEXT_STRONG, T.DANGER),
        'ghost': (T.BG_DEEP, T.TEXT_DIM, T.RAISED),
    }
    bg, fg, active = colors.get(kind, colors['normal'])
    btn = tk.Button(parent, text=text, command=command, bg=bg, fg=fg,
                    activebackground=active, activeforeground=T.TEXT_STRONG,
                    relief='flat', bd=0, padx=10, pady=4, cursor='hand2',
                    font=font or T.FONT_BTN, state=state,
                    highlightthickness=0, takefocus=1)
    if width:
        btn.configure(width=width)
    return btn


def hline(parent, *, color=None, pady=0):
    line = T.hairline(parent, color=color)
    line.pack(fill='x', pady=pady)
    return line


def scroll(parent, *, height=120):
    """带纵向滚动条的容器，返回 (container, body)。"""
    container = tk.Frame(parent, bg=T.SURFACE)
    canvas = tk.Canvas(container, bg=T.SURFACE, highlightthickness=0, height=height)
    bar = ttk.Scrollbar(container, orient='vertical', command=canvas.yview)
    body = tk.Frame(canvas, bg=T.SURFACE)
    win = canvas.create_window((0, 0), window=body, anchor='nw')
    canvas.configure(yscrollcommand=bar.set)

    def _fit(_e=None):
        canvas.configure(scrollregion=canvas.bbox('all'))

    def _width(event):
        canvas.itemconfigure(win, width=event.width)

    body.bind('<Configure>', _fit)
    canvas.bind('<Configure>', _width)
    canvas.pack(side='left', fill='both', expand=True)
    bar.pack(side='right', fill='y')
    return container, body


# ── 卡片 / 分区 ─────────────────────────────────────────────────────────────
def card(parent, title=None, note=None, *, padx=12, pady=10, alt=False):
    """1px 边框卡片；返回 (outer, content)。title 有值时 content 上方多一行标题。

    content 是一个独立的空 frame：里面用 pack 还是 grid 都不冲突。
    """
    outer, body = T.card(parent, padx=padx, pady=pady, alt=alt)
    bg = T.SURFACE_ALT if alt else T.SURFACE
    if title:
        head = tk.Frame(body, bg=bg)
        head.pack(fill='x', pady=(0, 6))
        bar = tk.Frame(head, bg=T.ACCENT, width=3, height=13)
        bar.pack(side='left', padx=(0, 7))
        bar.pack_propagate(False)
        tk.Label(head, text=title, bg=head['bg'], fg=T.TEXT_STRONG,
                 font=T.FONT_SECTION).pack(side='left')
        if note:
            tk.Label(head, text=note, bg=head['bg'], fg=T.TEXT_FAINT,
                     font=T.FONT_LBL).pack(side='right')
    content = tk.Frame(body, bg=bg)
    content.pack(fill='both', expand=True)
    return outer, content


def section(parent, title, note=None, *, bg=None, accent=None):
    """分区标题 + 下方内容区；返回内容区 frame（内容往里面装）。"""
    bg = bg or T.SURFACE
    T.section(parent, title, bg=bg, accent=accent, note=note, pady=(2, 4))
    body = tk.Frame(parent, bg=bg)
    body.pack(fill='both', expand=True, padx=14, pady=(0, 8))
    return body


# ── 键值表 ──────────────────────────────────────────────────────────────────
class KVTable(tk.Frame):
    """两列键值表：k 用弱色，v 用亮色/等宽；支持 update 与值着色。"""

    def __init__(self, parent, rows=None, *, key_width=14, value_width=22,
                 bg=None, columns=1):
        super().__init__(parent, bg=bg or T.SURFACE)
        self._bg = bg or T.SURFACE
        self._rows = {}
        self._key_width = max(4, int(key_width))
        self._value_width = value_width
        self._columns = max(1, int(columns))
        self._cells = {}
        self.update_rows(rows or [])

    def update_rows(self, rows):
        """rows: [(key, value)] 或 [(key, value, color)]；重复更新不重建控件。"""
        for item in rows:
            key, value = item[0], item[1]
            color = item[2] if len(item) > 2 else T.TEXT_STRONG
            if key in self._cells:
                self._cells[key][1].configure(text=str(value), fg=color)
                continue
            r, c = divmod(len(self._cells), self._columns)
            cell = tk.Frame(self, bg=self._bg)
            cell.grid(row=r, column=c, sticky='w', padx=(0, 18), pady=2)
            shown = str(key)
            # 中文按 2 个字符宽估算，避免「阈值来源」被截成「值来源」
            need = sum(2 if ord(ch) > 0x2E80 else 1 for ch in shown) + 1
            kl = tk.Label(cell, text=shown, bg=self._bg, fg=T.TEXT_DIM,
                          font=T.FONT_SUB, anchor='w',
                          width=max(self._key_width, need))
            kl.pack(side='left')
            vl = tk.Label(cell, text=str(value), bg=self._bg, fg=color,
                          font=T.FONT_MONO_S, anchor='w',
                          wraplength=240, justify='left')
            vl.pack(side='left', padx=(6, 0))
            self._cells[key] = (kl, vl, cell)
            self._rows[key] = value
        self._place()

    def _place(self):
        n = len(self._cells)
        for i, (key, (_kl, _vl, cell)) in enumerate(self._cells.items()):
            r, c = divmod(i, self._columns)
            cell.grid_configure(row=r, column=c)
        if n == 0:
            return

    def set(self, data):
        self.update_rows(list(data.items()))

    def value(self, key):
        return self._cells[key][1].cget('text')


# ── 步骤条 ──────────────────────────────────────────────────────────────────
class StepRow(tk.Frame):
    """一排步骤：序号圆点 + 名称 + 说明；done 变绿，当前步高亮。"""

    def __init__(self, parent, steps=None, *, bg=None, compact=False):
        super().__init__(parent, bg=bg or T.SURFACE)
        self._bg = bg or T.SURFACE
        self._items = []
        self._steps = []
        self.set_steps(steps or [], [])

    def set_steps(self, steps, next_info=None):
        self._steps = list(steps or [])
        if len(self._items) != len(self._steps):
            for w in self.winfo_children():
                w.destroy()
            self._items = []
            self._next_lbl = None      # 下一步提示行也被销毁，set_next 里会重建
            for i, _s in enumerate(self._steps):
                if i:
                    tk.Frame(self, bg=T.BORDER, height=1).pack(
                        fill='x', padx=10, pady=2)
                cell = tk.Frame(self, bg=self._bg)
                cell.pack(fill='x')
                dot = tk.Canvas(cell, width=22, height=22, bg=self._bg,
                                highlightthickness=0)
                dot.pack(side='left', padx=(0, 8))
                lbl = tk.Label(cell, bg=self._bg, fg=T.TEXT, font=T.FONT_BODY,
                               anchor='w', justify='left')
                lbl.pack(side='left', fill='x', expand=True)
                det = tk.Label(cell, bg=self._bg, fg=T.TEXT_FAINT,
                               font=T.FONT_LBL_S, anchor='e')
                det.pack(side='right', padx=(8, 0))
                self._items.append((dot, lbl, det))
        for (dot, lbl, det), step in zip(self._items, self._steps):
            done = bool(step.get('done'))
            dot.delete('all')
            if done:
                dot.create_oval(2, 2, 20, 20, fill=T.SUCCESS_DEEP, outline='')
                dot.create_text(11, 11, text='✓', fill=T.TEXT_STRONG,
                                font=('Microsoft YaHei UI', 9, 'bold'))
            else:
                dot.create_oval(2, 2, 20, 20, fill='', outline=T.BORDER_HI, width=1)
                dot.create_text(11, 11, text='·', fill=T.TEXT_FAINT,
                                font=T.FONT_MONO)
            lbl.configure(text=step.get('label') or step.get('id') or '',
                          fg=T.TEXT_STRONG if done else T.TEXT_DIM)
            det.configure(text=str(step.get('detail') or ''))

    def set_next(self, info, *, on_click=None):
        """显示“下一步”提示行；有 info 才建控件。"""
        lbl = getattr(self, '_next_lbl', None)
        if lbl is None or not lbl.winfo_exists():
            lbl = tk.Label(self, bg=self._bg, fg=T.TEXT_DIM,
                           font=T.FONT_SUB, anchor='w', justify='left')
            self._next_lbl = lbl
        if not info:
            self._next_lbl.pack_forget()
            return
        self._next_lbl.configure(text='下一步：%s · %s' % (
            info.get('label') or info.get('action') or '',
            info.get('hint') or ''))
        self._next_lbl.pack(fill='x', pady=(8, 0))


# ── 标签 ────────────────────────────────────────────────────────────────────
_TAG_COLORS = {
    'off': ('CHIP_OFF_BG', 'TEXT_DIM'),
    'info': ('CHIP_INFO_BG', 'INFO'),
    'on': ('CHIP_ON_BG', 'SUCCESS'),
    'ok': ('CHIP_ON_BG', 'SUCCESS'),
    'warn': ('CHIP_WARN_BG', 'WARNING'),
    'err': ('CHIP_ERR_BG', 'DANGER'),
    'violet': ('VIOLET_SOFT', 'VIOLET'),
    'accent': ('ACCENT_SOFT', 'ACCENT'),
}


def tag(parent, text='', state='info', *, width=None):
    bg_name, fg_name = _TAG_COLORS.get(state, _TAG_COLORS['info'])
    lbl = tk.Label(parent, text=text, bg=getattr(T, bg_name, T.RAISED),
                   fg=getattr(T, fg_name, T.TEXT), font=T.FONT_LBL_S,
                   padx=6, pady=1)
    if width:
        lbl.configure(width=width)
    return lbl


def paint_tag(lbl, text=None, state=None):
    if text is not None:
        lbl.configure(text=text)
    if state is not None:
        bg_name, fg_name = _TAG_COLORS.get(state, _TAG_COLORS['info'])
        lbl.configure(bg=getattr(T, bg_name, T.RAISED),
                      fg=getattr(T, fg_name, T.TEXT))


# ── 图片视图 ────────────────────────────────────────────────────────────────
class ImageView(tk.Frame):
    """显示一帧 JPEG（MJPEG 帧 / 预览 JPEG），自动等比缩放到可用区域。"""

    def __init__(self, parent, *, height=320, bg=None, placeholder='等待画面…',
                 on_click=None):
        super().__init__(parent, bg=bg or T.BG_DEEP, bd=0,
                         highlightthickness=1,
                         highlightbackground=T.BORDER_SOFT)
        self._bg = bg or T.BG_DEEP
        self.canvas = tk.Canvas(self, bg=self._bg, highlightthickness=0,
                                height=height)
        self.canvas.pack(fill='both', expand=True)
        self._pil = None
        self._photo = None
        self._item = None
        self._placeholder = placeholder
        self._text_id = self.canvas.create_text(
            10, 10, anchor='nw', text=placeholder, fill=T.TEXT_FAINT,
            font=T.FONT_SUB)
        self._fitted = None
        self.canvas.bind('<Configure>', self._on_resize)
        if on_click:
            self.canvas.bind('<Button-1>', on_click)

    # 兼容旧代码里的 .latest / .get()
    def get(self):
        return self._pil

    def set_jpeg(self, data):
        """喂一帧 JPEG 字节；解码失败返回 False 且保持上一帧。"""
        if not data:
            return False
        try:
            from PIL import Image
            img = Image.open(io.BytesIO(data))
            img.load()
            if img.mode not in ('RGB', 'RGBA'):
                img = img.convert('RGB')
            self._pil = img
        except Exception:
            return False
        self._render()
        return True

    def set_pil(self, img):
        self._pil = img
        self._render()

    def set_text(self, text):
        self._placeholder = text
        if self._pil is None:
            self.canvas.itemconfigure(self._text_id, text=text)
            self.canvas.itemconfigure(self._text_id, state='normal')
        else:
            self.canvas.itemconfigure(self._text_id, state='normal',
                                      text=text)

    def clear(self):
        self._pil = None
        self._photo = None
        if self._item is not None:
            self.canvas.delete(self._item)
            self._item = None
        self.canvas.itemconfigure(self._text_id, text=self._placeholder,
                                  state='normal')

    def _on_resize(self, event):
        self._fitted = None
        if self._pil is not None:
            self._render()

    def _render(self):
        if self._pil is None:
            return
        try:
            from PIL import ImageTk
        except Exception:
            self.canvas.itemconfigure(self._text_id, text='缺少 Pillow，无法显示画面')
            return
        cw = max(40, self.canvas.winfo_width())
        ch = max(40, self.canvas.winfo_height())
        iw, ih = self._pil.size
        scale = min(cw / float(iw), ch / float(ih))
        size = (max(1, int(iw * scale)), max(1, int(ih * scale)))
        if self._fitted != size:
            self._fitted = size
            self._photo = ImageTk.PhotoImage(self._pil.resize(size))
            if self._item is None:
                self._item = self.canvas.create_image(cw // 2, ch // 2,
                                                      image=self._photo)
                self.canvas.tag_lower(self._item)
                self.canvas.itemconfigure(self._text_id, state='hidden')
            else:
                self.canvas.itemconfigure(self._item, image=self._photo)
        self.canvas.coords(self._item, cw // 2, ch // 2)


# ── 提示条 ──────────────────────────────────────────────────────────────────
class Notice(tk.Label):
    """一行提示：level = info / ok / warn / err / dim"""

    _COLORS = {
        'info': ('INFO_SOFT', 'INFO'),
        'ok': ('SUCCESS_SOFT', 'SUCCESS'),
        'warn': ('WARNING_SOFT', 'WARNING'),
        'err': ('DANGER_SOFT', 'DANGER'),
        'dim': ('BG_DEEP', 'TEXT_DIM'),
        'accent': ('ACCENT_SOFT', 'ACCENT'),
    }

    def __init__(self, parent, text='', level='dim', *, bg=None, wrap=None):
        super().__init__(parent, text=text, font=T.FONT_SUB, anchor='w',
                         justify='left', padx=8, pady=3, bd=0)
        if wrap:
            self.configure(wraplength=wrap)
        self.set(text, level)

    def set(self, text='', level=None):
        if level:
            bg_name, fg_name = self._COLORS.get(level, self._COLORS['dim'])
            self.configure(bg=getattr(T, bg_name, T.SURFACE),
                           fg=getattr(T, fg_name, T.TEXT))
        self.configure(text=text)


def notice(parent, text='', level='dim', *, wrap=None):
    return Notice(parent, text, level, wrap=wrap)


# ── 表格 ────────────────────────────────────────────────────────────────────
def tree(parent, columns, *, headings=None, widths=None, height=8,
         mono_cols=(), on_double=None, selectmode='browse'):
    """统一风格的 Treeview（带滚动条）；返回 tree 控件。

    headings / widths 既可以是 {列名: ...} 字典，也可以是与 columns 等长的序列。
    """
    frame = tk.Frame(parent, bg=T.SURFACE)
    cols = list(columns)

    def _pick(spec, index, column):
        if isinstance(spec, dict):
            return spec.get(column)
        if spec:
            seq = list(spec)
            if index < len(seq):
                return seq[index]
        return None

    tv = ttk.Treeview(frame, columns=cols, show='headings', height=height,
                      selectmode=selectmode)
    for i, c in enumerate(cols):
        head = _pick(headings, i, c) or c
        width = _pick(widths, i, c) or 110
        tv.heading(c, text=str(head))
        tv.column(c, width=int(width), anchor='w',
                  stretch=(c in ('why', 'note')))
    bar = ttk.Scrollbar(frame, orient='vertical', command=tv.yview)
    tv.configure(yscrollcommand=bar.set)
    tv.pack(side='left', fill='both', expand=True)
    bar.pack(side='right', fill='y')
    try:
        T.style_treeview(tv)
    except Exception:
        pass
    if on_double:
        tv.bind('<Double-1>', on_double)
    tv._frame = frame
    return tv


def tree_fill(tv, rows, tag_for=None):
    """清空后批量填行；rows: [(iid_or_None, values, tag)]"""
    for iid in tv.get_children():
        tv.delete(iid)
    for row in rows:
        iid, values = row[0], row[1]
        tag = row[2] if len(row) > 2 else ''
        kwargs = {'values': values}
        if tag:
            kwargs['tags'] = (tag,)
        if iid:
            tv.insert('', 'end', iid=str(iid), **kwargs)
        else:
            tv.insert('', 'end', **kwargs)


# ── 日志视图 ────────────────────────────────────────────────────────────────
def log_text(parent, *, height=8):
    """带滚动条的等宽日志框；返回 (frame, text_widget)。"""
    frame = tk.Frame(parent, bg=T.TERM_BG)
    txt = tk.Text(frame, height=height, bg=T.TERM_BG, fg=T.TERM_FG,
                  insertbackground=T.TERM_CURSOR, relief='flat', bd=0,
                  font=T.FONT_MONO_S, wrap='word', state='disabled')
    bar = ttk.Scrollbar(frame, orient='vertical', command=txt.yview)
    txt.configure(yscrollcommand=bar.set)
    txt.pack(side='left', fill='both', expand=True)
    bar.pack(side='right', fill='y')
    try:
        T.style_log_text(txt, height=height)
    except Exception:
        pass
    return frame, txt
