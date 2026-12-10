#!/usr/bin/env python3
"""颜色标定的端到端自检 —— 合成图跑完「采样 → 学习 → 应用 → 复检」。

════════════════════════════════════════════════════════════════════
它证明的是这三件事（缺一件这个功能就不算能用）
════════════════════════════════════════════════════════════════════
1. **默认阈值真会判错**：合成一套「漂移过的物料」（绿偏黄、黑偏亮、
   浅蓝偏艳），用出厂 DiskCfg 跑，确实有一半认不出来 —— 否则标定
   就没有存在的必要，说明测试场景白造了。
2. **标定能把它们学正**：每色单独摆一件 → `pick_sample` 取候选 →
   `ColorCalib.add_sample` → `learn` → `apply`，再用学出来的 cfg 复检，
   六件全对。
3. **判色路径真的换了**：不是「参数看着变了」而是 `cfg.hue_lut` 非空、
   `classify_disk` 走查表分支，且新 LUT 与老 if 链在默认区间上等价。

场景里的 HSV 都是**故意挑的漂移值**，不是随手写的，每件对应一种真实
现场会遇到的退化（换批物料、补光变强、相机增益不同）。

运行：`python3 -m r1_vision.calib_e2e`（PC 上就能跑，不需要相机/板子）
"""
from __future__ import annotations

import cv2
import numpy as np

from .color_calib import COLOR_NAMES, DEFAULT_HUE_BANDS, ColorCalib
from .disk_detect import DiskCfg, classify_disk, pick_sample, scan

# 合成物料规格：color_id -> (hue, sat, val)。★ 这些不是"真值"，是**漂移值**：
#   · 绿 hue 84：出厂绿区间 40..80 装不下它，而青区间从 85 起 —— 正好卡在
#     缝里 → 默认判不出色（'nohue'）。模拟"换了一批偏黄的绿料"。
#   · 黑 chroma = 95*160/255 ≈ 59.6：出厂 chroma_black_max=45 容不下 →
#     会掉进色相分支被判成黄。模拟"黑料换成了偏灰的哑光件 + 补光更强"。
#   · 浅蓝 S=145 / 蓝 S=170：都高于出厂 sat_blue_min=130 → 默认两件都判蓝。
#     模拟"浅蓝件颜色变艳了"。
SPECS = {
    1: (6, 172, 231),      # 红：正常
    2: (30, 120, 245),     # 黄：正常
    4: (84, 110, 210),     # 绿：色相右移，默认区间外
    3: (108, 170, 180),    # 蓝：正常色相，S 高
    6: (104, 145, 228),    # 浅蓝：色相同蓝，S 偏高（默认会和蓝混）
    5: (30, 95, 160),      # 黑：chroma 高到出厂黑带之外，色相像黄
}
# 六件料的摆位（原始像素，1280x720）
LAYOUT = {1: (160, 230), 2: (400, 230), 4: (640, 230),
          3: (880, 230), 6: (1120, 230), 5: (640, 560)}
RADIUS = 70
BG_BGR = (70, 74, 78)          # 浅木台面：实测 chroma 8-11
CENTER = (640, 360)


def scene(objects, size=(1280, 720), *, bg_bgr=BG_BGR, noise=2.0,
          seed=7) -> np.ndarray:
    """objects=[(color_id, cx, cy, r), ...] → 合成 BGR 图（带轻微噪声）。

    背景刻意做成低饱和浅色、物料是纯色圆盘：这样「chroma 闸门挡背景」
    和「dch 闸门挡同质假圆」在测试里都真的被走到，而不是被绕开。
    """
    w, h = size
    rng = np.random.default_rng(seed)
    img = np.empty((h, w, 3), np.float32)
    img[:] = np.array(bg_bgr, np.float32)
    if noise > 0:
        img += rng.normal(0.0, noise, img.shape).astype(np.float32)
    img = np.clip(img, 0, 255).astype(np.uint8)
    for cid, cx, cy, r in objects:
        patch = np.full((2 * r, 2 * r, 3), SPECS[cid], np.uint8)
        bgr = cv2.cvtColor(patch, cv2.COLOR_HSV2BGR)
        ys, xs = np.ogrid[-r:r, -r:r]
        m = (xs * xs + ys * ys) <= r * r
        y0, y1 = max(0, cy - r), min(h, cy + r)
        x0, x1 = max(0, cx - r), min(w, cx + r)
        if y1 <= y0 or x1 <= x0:
            continue
        sub = img[y0:y1, x0:x1]
        subm = m[(y0 - (cy - r)):(y1 - (cy - r)),
                 (x0 - (cx - r)):(x1 - (cx - r))]
        sub[subm] = bgr[subm]
    return img


def judged(bgr, cfg):
    """跑一次检测，返回 {color_id: 判出来的 slug}（按摆位就近匹配）。"""
    hits = scan(bgr, cfg)
    out = {}
    for cid, (cx, cy) in LAYOUT.items():
        best = None
        for h in hits:
            d = (h.center_x - cx) ** 2 + (h.center_y - cy) ** 2
            if best is None or d < best[0]:
                best = (d, h)
        out[cid] = best[1].color_slug if best and best[0] < 60 ** 2 else '(未检出)'
    return out


def _cfg(**kw):
    base = dict(scale=0.40, param2=22, chroma_min=23.5,
                chroma_black_max=45.0, sat_blue_min=130.0,
                dch_min=17.2, max_count=6)
    base.update(kw)
    return DiskCfg(**base)


def _selftest() -> int:
    import os
    import tempfile

    fails = []

    def check(name, cond, extra=''):
        if not cond:
            fails.append('%s %s' % (name, extra))

    print('颜色标定端到端自检（合成图，无需相机）')

    # ── 0. 先确认这套场景在默认阈值下真的「判错」──────────────────
    full = scene([(c, *LAYOUT[c], RADIUS) for c in SPECS])
    start = judged(full, _cfg())
    print('  出厂阈值下的判定：')
    for cid in SPECS:
        mark = 'OK  ' if start[cid] == _slug(cid) else 'MISS'
        print('    %s %-2s %-10s 实测 %s'
              % (mark, COLOR_NAMES[cid], _slug(cid), start[cid]))
    bad = [cid for cid in SPECS if start[cid] != _slug(cid)]
    check('造的场景里确实有物料被出厂阈值判错（否则测不出标定的价值）',
          len(bad) == 3, '判错 %d 件：%s' % (len(bad), bad))
    check('判错的是绿/浅蓝/黑',
          set(bad) == {4, 6, 5}, bad)

    # ── 1. 逐件采样（模拟现场：一次只摆一件，点一下「采这个色」）──
    path = os.path.join(tempfile.gettempdir(), 'r1_calib_e2e.json')
    if os.path.exists(path):
        os.remove(path)
    calib = ColorCalib(path=path)
    calib.set_base(chroma_min=23.5, chroma_black_max=45.0, sat_blue_min=130.0)
    cfg0 = _cfg()
    for cid in SPECS:
        one = scene([(cid, CENTER[0], CENTER[1], RADIUS)])
        _, rows = scan(one, cfg0, return_all=True)
        row = pick_sample(rows, cfg0)
        check('第 %d 件能取到样例（%s）' % (cid, COLOR_NAMES[cid]),
              row is not None, '候选 %d 个' % len(rows))
        if row is None:
            continue
        # 再补两次，模拟「多点几下取平均」——现场本来就会这么干
        for k in range(2):
            one2 = scene([(cid, CENTER[0], CENTER[1], RADIUS)], seed=11 + k)
            _, rows2 = scan(one2, cfg0, return_all=True)
            row2 = pick_sample(rows2, cfg0)
            if row2 is not None:
                calib.add_sample(cid, row2['st'],
                                 ring_chroma=row2['st']['chroma'] - row2['dch'])
        calib.add_sample(cid, row['st'],
                         ring_chroma=row['st']['chroma'] - row['dch'])

    # ── 2. 学习 ──────────────────────────────────────────────────
    res = calib.learn()
    prop = res['proposal']
    print('  学习结果：')
    for k in ('chroma_min', 'chroma_black_max', 'sat_blue_min'):
        print('    %-18s %s → %s' % (k, res['base'].get(k), prop.get(k)))
    print('    色相区间 %s' % (prop.get('hue_bands'),))
    for w in res['warnings']:
        print('    警告：%s' % w)
    check('学到 chroma_min', 'chroma_min' in prop, res['warnings'])
    check('学到 chroma_black_max', 'chroma_black_max' in prop, res['warnings'])
    check('学到 sat_blue_min', 'sat_blue_min' in prop, res['warnings'])
    check('学到四段色相', len(prop.get('hue_bands') or []) == 4, prop)
    check('学习过程没有警告', not res['warnings'], res['warnings'])

    # ── 3. 应用 + 复检 ──────────────────────────────────────────
    calib.apply(prop)
    check('apply 后 hue_lut 非空', calib.hue_lut() is not None)
    kw = dict(scale=0.40, param2=22, dch_min=17.2, max_count=6)
    kw.update(calib.param_overrides())
    kw['hue_bands'] = calib.bands
    cfg1 = DiskCfg(**kw)
    after = judged(full, cfg1)
    print('  标定后的判定：')
    for cid in SPECS:
        mark = 'OK  ' if after[cid] == _slug(cid) else 'MISS'
        print('    %s %-2s %-10s 实测 %s'
              % (mark, COLOR_NAMES[cid], _slug(cid), after[cid]))
    for cid in SPECS:
        check('%s 标定后判对' % COLOR_NAMES[cid],
              after[cid] == _slug(cid), after[cid])
    check('标定后六件全对', all(after[c] == _slug(c) for c in SPECS), after)

    # ── 4. 判色路径确实换了：LUT 生效 + 与老链路等价 ──────────────
    check('cfg.hue_lut 生效', cfg1.hue_lut is not None)
    check('未标定 cfg 没有 hue_lut（走老 if 链）', cfg0.hue_lut is None)
    # ★ 等价性必须比较**两条真实代码分支**（classify_disk 的 if 链 vs 查表），
    #   而不是在测试里复刻一遍逻辑 —— 复刻只会证明测试自己写得对。
    #   扫描范围覆盖：全部 180 个色相 × 蓝/浅蓝分界两侧 × 四条色度带
    #   （背景 / 黑 / 彩色 / 高色度）。
    cfg_legacy = DiskCfg(**{'scale': 0.40})                        # hue_lut=None
    cfg_default = DiskCfg(**{'scale': 0.40,
                             'hue_bands': DEFAULT_HUE_BANDS})       # 查表
    mismatch = []
    for h in range(180):
        for sat in (60.0, 200.0):
            for ch in (5.0, 30.0, 60.0, 100.0):
                st = {'chroma': ch, 'hue': float(h), 'hstd': 2.0,
                      'sat': sat, 'val': 200.0, 'cvs': 0.01, 'cvv': 0.01}
                a = classify_disk(st, cfg_legacy)
                b = classify_disk(st, cfg_default)
                if a != b:
                    mismatch.append((h, sat, ch, a, b))
    check('默认区间下「查表」与「老 if 链」逐点等价（%d 组）'
          % (180 * 2 * 4), not mismatch, mismatch[:5])

    # ── 5. reset 之后回到出厂 ────────────────────────────────────
    calib.reset()
    check('reset 后无 hue_lut', calib.hue_lut() is None)
    check('reset 后回到出厂判定一致',
          judged(full, _cfg()) == start, 'reset 前后不一致')

    if fails:
        for f in fails:
            print('FAIL %s' % f)
        print('%d 项失败' % len(fails))
        return 1
    print('→ 全部通过：出厂 3 件判错 → 标定后 6 件全对，且未标定路径与旧版等价')
    return 0


def _slug(cid):
    from .color_calib import COLOR_SLUGS
    return COLOR_SLUGS[cid]


if __name__ == '__main__':
    raise SystemExit(_selftest())
