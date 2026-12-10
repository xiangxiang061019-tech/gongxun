#!/usr/bin/env python3
"""把 `/r1/overlay/*` 上的图元画到相机画面上（供现场调试）。

════════════════════════════════════════════════════════════════════
为什么渲染放在 r1_stream 而不是检测节点
════════════════════════════════════════════════════════════════════
检测节点（r1_qr / r1_vision）只看「识别出了什么」，它们在 0.4 倍图上跑、
10Hz 出结果；画面是 r1_stream 手里的原始 JPEG，30fps。如果让检测节点自己
画，它们就得各自持有一份 1280x720 原图、各自 imdecode/imencode 一遍 ——
两路相机两个节点，白烧两次 CPU，还会因为「检测 10Hz / 画面 30fps」出现
标注和画面对不上的错位。

所以职责切干净：
  · 检测节点只发**图元描述**（OverlaySet：圆在哪、四角在哪、写什么字）；
  · r1_stream 在真正要给人看的时候（有人在拉 ?overlay=1）才解码+绘制+重编码。

════════════════════════════════════════════════════════════════════
成本（板端 RK3588 实测）
════════════════════════════════════════════════════════════════════
  imdecode BGR          9.2 ms
  绘制 4 个圆+4 行中文  0.76 ms   ← 文字用 sprite 缓存，见下
  imencode JPEG q75      7.7 ms
  合计                  约 17.7 ms/帧

17.7ms × 30fps = 531ms/s，占一个核的 53%。所以**默认不开**，且即使开了
也只用「渲染线程限速 + 多客户端共享同一份结果」的办法，绝不让每个浏览器
连接各渲染一遍。

════════════════════════════════════════════════════════════════════
为什么文字不用 PIL 直接画
════════════════════════════════════════════════════════════════════
PIL 直接 `ImageDraw.text` 要先把整幅 BGR 转成 PIL Image 再转回来：
BGR->PIL 9.8ms + 画 3.5ms + PIL->BGR 若干 = 17ms，比解码还贵。

改成「**每个标签预渲染一次**成小 sprite（RGB + alpha 掩膜），之后只用
numpy 切片做 alpha 混合」：首次 1.0ms/标签，之后缓存命中约 0.05ms/标签。
标签文本种类很少（色号+色名+色度，一共就那几十种组合），缓存命中率极高。

文字带黑色描边（PIL stroke），这样压在亮桌面或暗物料上都看得清，不用
额外画底框。
"""
from __future__ import annotations

import math
import os
import threading

import cv2
import numpy as np

# ── 命题色号 → 显示色（BGR）────────────────────────────────────────
# 与 HDMI 任务码看板 `qr_board_v4.py:162 COLOR_RGB` 同一套色，保证「屏幕上
# 的色名」和「推流画面上的圈」看起来是同一个颜色。黑色用浅灰：纯黑在暗
# 桌面上等于看不见。
COLOR_BGR = {
    0: (219, 209, 201),   # unknown：中性浅灰
    1: (86, 95, 255),     # 红 #ff5f56
    2: (102, 209, 255),   # 黄 #ffd166
    3: (255, 169, 90),    # 蓝 #5aa9ff
    4: (168, 230, 94),    # 绿 #5ee6a8
    5: (219, 209, 201),   # 黑 #c9d1db（浅灰，避免在黑底上消失）
    6: (255, 216, 143),   # 浅蓝 #8fd8ff
}

# 图元种类，必须与 `r1_interfaces/msg/Overlay.msg` 的常量一致
KIND_CIRCLE = 1
KIND_RECT = 2
KIND_POLY = 3
KIND_CROSS = 4
KIND_TEXT = 5

# 中文字体候选（板端实测存在 NotoSansCJK-Regular.ttc）
_FONT_CANDIDATES = (
    '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
    '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',
    '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf',
    '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
)

_font_path_cache: list[str | None] = []


def find_cjk_font() -> str | None:
    """找一个能写中文的字体文件；找不到返回 None（调用方退回 cv2 英文）。"""
    if _font_path_cache:
        return _font_path_cache[0]
    found = None
    for p in _FONT_CANDIDATES:
        if os.path.exists(p):
            found = p
            break
    _font_path_cache.append(found)
    return found


class _Sprite:
    """预渲染的文字小图：BGR 颜色 + 浮点 alpha（0..1）。"""

    __slots__ = ('bgr', 'alpha', 'h', 'w')

    def __init__(self, bgr: np.ndarray, alpha: np.ndarray):
        self.bgr = bgr
        self.alpha = alpha
        self.h, self.w = bgr.shape[:2]


class OverlayRenderer:
    """把 OverlaySet 的图元画到一张 BGR 图上。

    线程安全性：sprite 缓存用锁保护；渲染本身是无状态的，可在多线程里调，
    但流节点每路相机只有一个渲染线程，实际不会并发。
    """

    def __init__(self, *, text_size: int = 26, line_width: int = 3,
                 show_badge: bool = True, badge_text: str = '调试叠加'):
        self.text_size = int(text_size)
        self.line_width = max(1, int(line_width))
        self.show_badge = bool(show_badge)
        self.badge_text = str(badge_text)
        self._sprite_lk = threading.Lock()
        self._sprites: dict[tuple, _Sprite] = {}
        self._font = None
        self._font_tried = False
        self._last_badge = ''

    # ── 文字 sprite ──────────────────────────────────────────────────
    def _get_font(self, size: int):
        if self._font_tried:
            return self._font
        self._font_tried = True
        path = find_cjk_font()
        if not path:
            return None
        try:
            from PIL import ImageFont
            self._font = ImageFont.truetype(path, size)
        except Exception:
            self._font = None
        return self._font

    def _sprite(self, text: str, color_bgr: tuple) -> _Sprite | None:
        key = (text, self.text_size, color_bgr)
        with self._sprite_lk:
            sp = self._sprites.get(key)
        if sp is not None:
            return sp

        font = self._get_font(self.text_size)
        if font is None:
            return None
        try:
            from PIL import Image, ImageDraw
            bb = font.getbbox(text)
            pad = 4
            w = max(1, bb[2] - bb[0] + pad * 2)
            h = max(1, bb[3] - bb[1] + pad * 2)
            img = Image.new('RGB', (w, h), (0, 0, 0))
            d = ImageDraw.Draw(img)
            # 黑色描边 → 亮背景/暗背景都能读
            d.text((pad - bb[0], pad - bb[1]), text, font=font,
                   fill=tuple(int(c) for c in color_bgr[::-1]),
                   stroke_width=2, stroke_fill=(0, 0, 0))
            rgb = np.asarray(img, dtype=np.uint8)
        except Exception:
            return None

        bgr = rgb[:, :, ::-1].copy()
        # alpha = 该像素「非纯黑」的程度：描边和字都保留，底色透明
        alpha = (rgb.max(axis=2).astype(np.float32) / 255.0)
        sp = _Sprite(bgr, alpha)
        with self._sprite_lk:
            if len(self._sprites) > 256:      # 上限，防标签爆炸
                self._sprites.clear()
            self._sprites[key] = sp
        return sp

    def _blit(self, img: np.ndarray, x: int, y: int, sp: _Sprite):
        """把 sprite 以 alpha 混合贴到 img 的 (x,y)（左上角）。"""
        ih, iw = img.shape[:2]
        x0, y0 = max(0, x), max(0, y)
        x1, y1 = min(iw, x + sp.w), min(ih, y + sp.h)
        if x1 <= x0 or y1 <= y0:
            return
        sx0, sy0 = x0 - x, y0 - y
        sub = img[y0:y1, x0:x1]
        sa = sp.bgr[sy0:sy0 + (y1 - y0), sx0:sx0 + (x1 - x0)]
        al = sp.alpha[sy0:sy0 + (y1 - y0), sx0:sx0 + (x1 - x0)][:, :, None]
        # 只在 alpha>0 的区域混合，其余原样保留（避免整块变暗）
        m = (al > 0.004)
        if not m.any():
            return
        blended = sub * (1.0 - al) + sa * al
        sub[:] = np.where(m, blended, sub)

    def text(self, img, x, y, text, color_bgr, *, anchor='tl'):
        """画一行文字。anchor: 'tl' 左上 / 'bc' 底部居中。"""
        sp = self._sprite(text, color_bgr)
        if sp is None:
            # 没有中文字体时退回 cv2 英文渲染，至少能看出位置
            cv2.putText(img, text, (int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, color_bgr, 2, cv2.LINE_AA)
            return
        if anchor == 'bc':
            x = x - sp.w // 2
            y = y - sp.h
        self._blit(img, int(x), int(y), sp)

    # ── 图元绘制 ────────────────────────────────────────────────────
    @staticmethod
    def _pt(item, i: int):
        pts = item.pts
        if len(pts) < (i + 1) * 2:
            return None
        return int(round(pts[i * 2])), int(round(pts[i * 2 + 1]))

    def draw_item(self, img: np.ndarray, item) -> None:
        kind = int(item.kind)
        col = COLOR_BGR.get(int(item.color_id), COLOR_BGR[0])
        w = int(round(float(item.width))) if float(item.width) > 0 else self.line_width
        w = max(1, w)

        if kind == KIND_CIRCLE:
            c = self._pt(item, 0)
            if c is None:
                return
            r = int(round(float(item.radius)))
            if r <= 0:
                return
            cv2.circle(img, c, r, col, w, cv2.LINE_AA)
            # 圆心十字：调试时判断「检测中心 vs 物料真实中心」偏了多少。
            # ★ 无条件画（不跟 width 挂钩）：圆心偏没偏是现场调参最先要看
            #   的东西，被拒候选（细灰圈）的圆心同样有参考价值。
            arm = max(6, r // 5)
            cv2.drawMarker(img, c, col, cv2.MARKER_CROSS, arm * 2, 2,
                           cv2.LINE_AA)
            if item.label:
                self.text(img, c[0], c[1] - r - 6, str(item.label), col,
                          anchor='bc')

        elif kind in (KIND_RECT, KIND_POLY):
            n = len(item.pts) // 2
            if n < 3:
                return
            arr = np.array(item.pts[:n * 2], dtype=np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [arr], True, col, w, cv2.LINE_AA)
            if kind == KIND_RECT and n == 4:
                # 四角点小方块：二维码角点对齐调试用
                for i in range(4):
                    p = self._pt(item, i)
                    if p:
                        cv2.rectangle(img, (p[0] - 4, p[1] - 4),
                                      (p[0] + 4, p[1] + 4), col, -1)
            if item.label:
                p = self._pt(item, 0)
                if p:
                    self.text(img, p[0], p[1] - 6, str(item.label), col,
                              anchor='bc')

        elif kind == KIND_CROSS:
            c = self._pt(item, 0)
            if c is None:
                return
            arm = int(round(float(item.radius))) or 12
            cv2.drawMarker(img, c, col, cv2.MARKER_CROSS, arm * 2, w,
                           cv2.LINE_AA)
            if item.label:
                self.text(img, c[0], c[1] - arm - 4, str(item.label), col,
                          anchor='bc')

        elif kind == KIND_TEXT:
            p = self._pt(item, 0)
            if p is None or not item.label:
                return
            self.text(img, p[0], p[1], str(item.label), col)

    # ── JPEG 进出（供 r1_stream 的 HTTP 线程调用）────────────────────
    def render_jpeg(self, src_jpeg: bytes, items, *,
                    quality: int = 78) -> bytes | None:
        """一段 JPEG 进，叠加后重新编码成 JPEG 出。

        ★ 为什么走 JPEG 而不是传图像对象：
          `r1_stream` 的缓存里存的是压缩后的 JPEG（省内存、跨线程只读），
          检测节点又是 10Hz 独立跑的。JPEG→numpy→JPEG 是唯一不引入
          「图像对象跨线程共享」风险的做法。
        ★ 为什么返回 None 而不是抛异常：
          这是调试通路，坏一帧就退回原图，绝不能把推流打断。
        """
        try:
            buf = np.frombuffer(src_jpeg, np.uint8)
            bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            if bgr is None:
                return None
            bgr = self.render(bgr, items, badge=self.badge_text)
            ok, enc = cv2.imencode('.jpg', bgr,
                                   [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
            return enc.tobytes() if ok else None
        except Exception:
            return None

    # ── 整帧渲染 ────────────────────────────────────────────────────
    def render(self, bgr: np.ndarray, items, *, age_s: float = 0.0,
               badge: str = '') -> np.ndarray:
        """在 bgr 上叠加全部图元，返回同一张图（就地修改）。

        age_s: OverlaySet 距今多久（秒），用于 TTL 判定。
        badge: 右下角状态角标（空 = 不画）。
        """
        for item in items:
            ttl = float(item.ttl_s)
            if ttl > 0.0 and age_s > ttl:
                continue        # 过期的标注不画：检测停摆时不能留残影
            try:
                self.draw_item(bgr, item)
            except Exception:
                continue        # 单个图元画坏了不能拖垮整帧
        if self.show_badge and badge:
            self._draw_badge(bgr, badge)
        return bgr

    def _draw_badge(self, img: np.ndarray, text: str):
        """左下角半透明角标：一眼看出「叠加是开的」。

        ★ 必须用 PIL sprite 画，不能用 cv2.putText：
          putText 只支持 ASCII（Hershey 矢量字体），中文会渲染成
          `????????????`。第一版就是栽在这里 —— 而且**不报错**，
          只有肉眼看画面才发现。
        """
        sp = self._sprite(text, (150, 230, 150))
        if sp is None:
            return
        h, w = img.shape[:2]
        pad = 8
        x0 = 10
        y0 = max(0, h - sp.h - pad * 2)
        x1 = min(w, x0 + sp.w + pad * 2)
        # 压暗做底
        if x1 > x0 and h > y0:
            roi = img[y0:h, x0:x1]
            roi[:] = (roi * 0.35).astype(np.uint8)
        self._blit(img, x0 + pad, y0 + pad, sp)
        self._last_badge = text


# ── 单元自检 ─────────────────────────────────────────────────────────
def _selftest() -> int:
    ok = 0
    bad = 0

    def chk(name, cond):
        nonlocal ok, bad
        if cond:
            ok += 1
        else:
            bad += 1
            print(f'  ✗ {name}')

    class _It:
        def __init__(self, kind, pts, radius=0.0, color_id=0, label='',
                     width=0.0, ttl_s=0.0):
            self.kind = kind
            self.pts = pts
            self.radius = radius
            self.color_id = color_id
            self.label = label
            self.width = width
            self.ttl_s = ttl_s

    r = OverlayRenderer()
    img = np.full((360, 640, 3), 60, np.uint8)

    # 圆
    r.draw_item(img, _It(KIND_CIRCLE, [320, 180], 60, 1, '1 红 ch100'))
    chk('圆画上了（图变了）', int(img.sum()) != int(60 * 360 * 640 * 3))
    chk('圆心处是红色', img[180, 320, 2] > img[180, 320, 0])

    # 矩形（二维码四角）
    img2 = np.full((360, 640, 3), 60, np.uint8)
    r.draw_item(img2, _It(KIND_RECT, [100, 100, 300, 100, 300, 300, 100, 300],
                          0, 3, 'QR 231+456+123+165'))
    chk('矩形画上了', int(img2.sum()) != int(60 * 360 * 640 * 3))

    # 多边形 / 十字 / 文字 都不许抛
    for it in (_It(KIND_POLY, [10, 10, 100, 20, 60, 120]),
               _It(KIND_CROSS, [500, 300], 14),
               _It(KIND_TEXT, [10, 300], label='3 蓝 ch126 r82'),
               _It(KIND_TEXT, [600, 20], label=''),
               _It(KIND_CIRCLE, [5, 5], 50),          # 贴左上边
               _It(KIND_CIRCLE, [639, 359], 50),      # 贴右下边
               _It(KIND_CIRCLE, [320, 180], 0),       # 半径 0
               _It(KIND_RECT, [1, 1]),                # 点数不足
               _It(KIND_CIRCLE, []),):                # 空坐标
        try:
            r.draw_item(img, it)
            chk(f'不抛 {it.kind}', True)
        except Exception as e:                     # noqa: BLE001
            print(f'  ✗ 图元 {it.kind} 抛了 {type(e).__name__}: {e}')
            bad += 1

    # TTL：过期的不画
    a = np.full((100, 100, 3), 60, np.uint8)
    r.render(a, [_It(KIND_CIRCLE, [50, 50], 30, 1, ttl_s=1.0)], age_s=5.0)
    chk('TTL 过期不画', int(a.sum()) == int(60 * 100 * 100 * 3))

    a2 = np.full((100, 100, 3), 60, np.uint8)
    r.render(a2, [_It(KIND_CIRCLE, [50, 50], 30, 1, ttl_s=1.0)], age_s=0.2)
    chk('TTL 未过期要画', int(a2.sum()) != int(60 * 100 * 100 * 3))

    # 空 items 不崩
    r.render(img, [], age_s=0.0)

    # sprite 缓存命中率（同标签第二次不该重建）
    n0 = len(r._sprites)
    for _ in range(5):
        r.render(np.full((200, 200, 3), 60, np.uint8),
                 [_It(KIND_TEXT, [10, 10], label='5 黑 ch28')])
    chk('sprite 缓存不重复建', len(r._sprites) <= n0 + 1)

    print(f'overlay 自检：{ok} 通过 / {bad} 失败')
    return 0 if bad == 0 else 1


if __name__ == '__main__':
    import sys
    sys.exit(_selftest())
