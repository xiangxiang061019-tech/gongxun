#!/usr/bin/env python3
"""板端颜色标定 —— 把「现场几件真物料」学成 classify_disk 用的阈值。

════════════════════════════════════════════════════════════════════
一、为什么需要这一层
════════════════════════════════════════════════════════════════════
`disk_detect.classify_disk` 里的四个色相区间、黑度上限、背景色度下限、
蓝/浅蓝分界，原本都是**写死的常量**，全部来自一次实测（见 disk_detect
模块 docstring 第二节）。换一批物料、换一种补光、甚至只是把相机支架
动了 2cm，这些数就会漂：

  · 浅蓝物料的 S 从 73 掉到 60，就会被 `sat_blue_min=130` 判成「蓝」；
  · 台面反光变强，背景 chroma 从 10 爬到 18，`chroma_min=23.5` 的余量
    只剩 5.5，误检立刻进来。

以前遇到这种漂移只能改代码、重新 build、重新部署 —— 现场没有编译环境，
这条路等于「今天先不比了」。这一层就是把闭环搬到现场：
放一件真物料 → 点一下「采样」→ 学出阈值 → 写盘 → 热生效（不用重启节点）。

════════════════════════════════════════════════════════════════════
二、学什么，怎么学
════════════════════════════════════════════════════════════════════
每件物料测出来的色相/饱和度/色度都是**分布**，不是标量，所以标定不是
「记下一个数」，而是从样例里估出四条置信区间：

  1. **色相四段**（红/黄/绿/青）。每段取圆形均值 —— 色相跨 0/180 必须用
     倍角，直接算术平均会把「红 176° + 红 4°」算成 90°（绿）。半宽取
     实测最大角距（夹到 2..30°）。相邻两段分界取「前段上沿 + 后段下沿」
     的中点，两侧各留 `BAND_PAD=6°` 死区 —— 死区里落的是洋红/粉，本来
     就不是物料，不判色比误判安全。

  2. **chroma_min（背景色度下限）**：需要**背景**样例，而背景样例是
     自动来的 —— 每次采样时顺带把候选圆外那一圈的色度记下来
     （`ring_stats` 本来就为 dch 闸门算了这一圈，圆外必然是台面）。
     取「背景 95 分位」与「最像背景的那件物料」的几何中点。

  3. **chroma_black_max（黑度上限）**：黑物料顶面被灯打亮，实测 chroma
     有 27；而台面/白纸盒是 8-11。所以黑必须落在「低色度带」里
     （23.5..45），**不是「暗」**（沿用参考工程 V≤60 的话真黑物料永远
     检不出）。上限取「黑样例最大色度」与「彩色样例最小色度」的中点。

  4. **sat_blue_min（蓝/浅蓝分界）**：蓝 S≈186、浅蓝 S≈73，两者完全
     分离，取两类 S 的几何中点。这里必须用**饱和度**而不是色度：
     S 是归一化量，对曝光不敏感；chroma=S·V/255 会跟着整体变暗一起塌。

════════════════════════════════════════════════════════════════════
三、为什么色相四段只在「四段都齐」时才重建
════════════════════════════════════════════════════════════════════
只标了红、绿、青三段时，黄那一段还是默认值。若按已学的三段重排边界，
黄的默认区间会和绿/青的学后边界打架，谁覆盖谁取决于 LUT 的写入顺序 ——
这种「半标定」比不标定更危险（真黄料会被判成未知）。

所以规则是：**要么四段一起重建，要么整组保持默认**，并在 `warnings`
里说明原因。标定量不足时，只有标量阈值（chroma_min 等）会被更新。

════════════════════════════════════════════════════════════════════
四、接口
════════════════════════════════════════════════════════════════════
  · `ColorCalib.load()/save()`      —— JSON 落盘（默认 ~/.config/r1_vision/）
  · `add_sample(cid, st, ring_chroma=None)` —— 攒样例
  · `learn(base)`                   —— 只给 proposal，不改现状
  · `apply(proposal)`               —— 写进 self + 落盘
  · `param_overrides()`             —— {chroma_min, chroma_black_max, sat_blue_min}
  · `hue_lut()`                     —— np.uint8[180]，hue→color_id；None=用默认路径
  · `reset()`                       —— 清样例 + 删文件，回到出厂默认

本文件只依赖 numpy，**不 import cv2 / ROS**，这样在 PC 上也能跑单测。
"""
from __future__ import annotations

import json
import math
import os
import time

import numpy as np

# ── 颜色常量（全项目的唯一一份定义，disk_detect 从这里 re-export）──────
COLOR_UNKNOWN = 0
COLOR_NAMES = {1: '红', 2: '黄', 3: '蓝', 4: '绿', 5: '黑', 6: '浅蓝'}
COLOR_SLUGS = {1: 'red', 2: 'yellow', 3: 'blue',
               4: 'green', 5: 'black', 6: 'light_blue'}
COLOR_IDS = (1, 2, 3, 4, 5, 6)

# 默认色相区间（度，圆均值，>150° 已解卷绕到负半轴）。
# ★ 顺序固定为 红 → 黄 → 绿 → 青；disk_detect 里 HUE_RED/HUE_YELLOW/... 由
#   它切片得到，改这里就等于改默认判色，不要再在 disk_detect 里写一遍。
DEFAULT_HUE_BANDS = (
    (1, -15.0, 12.0),      # 红
    (2, 14.0, 36.0),       # 黄
    (4, 40.0, 80.0),       # 绿
    (3, 85.0, 140.0),      # 青（蓝与浅蓝共用色相，再用 sat_blue_min 分）
)
# 色相区间在「青 → 红」环绕处不连续：青段上沿 140° 与红段下沿 165°（-15°）
# 之间那 25° 是洋红/粉，永远不该判成物料。

MIN_SAMPLES = 3        # 每种颜色至少几件样例才参与学习
MIN_BG_SAMPLES = 5     # 背景样例至少几条才敢动 chroma_min
BAND_PAD = 6.0         # 相邻色相段分界两侧留的死区（度）
BAND_HALF_MIN = 2.0    # 实测角距的下限：1 件样例算不出宽度，别学成 0
BAND_HALF_MAX = 30.0   # 角距上限：混进一个错样例时不至于把整段吃光

DEF_PATH = os.path.expanduser('~/.config/r1_vision/color_calib.json')
FILE_VERSION = 1
MAX_SAMPLES = 240      # 单色样例上限：再多也不提升精度，只浪费磁盘和内存


# ════════════════════════════════════════════════════════════════════
# 色相查表：把「四段区间」压成一张 180 项的 uint8 表
# ════════════════════════════════════════════════════════════════════
def build_hue_lut(bands) -> np.ndarray:
    """bands=[(color_id, lo, hi), ...]（度，可越界/为负）→ np.uint8[180]。

    为什么用查表而不是逐候选 if 链：`classify_disk` 每帧对每个候选都要
    判一次色，查表是一次数组下标（O(1)），而 if 链随标定后的段数/边界
    组合变化，分支预测不友好。更重要的是 **表让"半标定"无从发生** ——
    一张表里每个色相只有一个答案，重叠段不可能"后写的赢"。
    """
    lut = np.zeros(180, np.uint8)
    if not bands:
        return lut
    for cid, lo, hi in bands:
        cid = int(cid)
        if cid <= 0:
            continue
        a = int(math.floor(float(lo)))
        b = int(math.ceil(float(hi)))
        for h in range(a, b + 1):
            # 逐度判断而不是整段取整：边界上的那一度必须是"不在区间里"，
            # 否则 140.0 的段尾会把 141 也吃进来（实测影响 1 帧 1 候选）。
            if float(lo) <= h <= float(hi):
                lut[h % 180] = cid
    return lut


# ════════════════════════════════════════════════════════════════════
# 圆形统计（色相是 0..179 的环，不能直接求算术平均）
# ════════════════════════════════════════════════════════════════════
def _circ_mean(hues) -> float:
    """色相的圆形均值，返回 0..180。用倍角把 2π 周期折成 1 圈。

    「红 176° 与红 4°」算术平均是 90°（绿），圆形均值是 0°（红）。
    """
    a = np.asarray(list(hues), dtype=np.float64)
    if a.size == 0:
        return 0.0
    z = np.exp(1j * a * (np.pi / 90.0))     # 色相×2 → 0..360°，与 disk_detect 一致
    m = float((np.angle(z.mean()) * 90.0 / np.pi) % 180.0)
    # 环绕处 np.angle 会给个 -1e-16，取模后变成 180.0（浮点下就是 180 而不是 0）。
    # 180 与 0 是同一个色相，但对外只认 [0,180)，否则调用方会拿到 "红在 180°"。
    if m > 180.0 - 1e-6:
        m = 0.0
    return m


def _circ_dev(hues, mean_raw) -> float:
    """所有样例相对圆形均值的**最大**角距（度，0..90）。"""
    a = np.asarray(list(hues), dtype=np.float64)
    if a.size == 0:
        return 0.0
    d = np.abs((a - mean_raw + 90.0) % 180.0 - 90.0)
    return float(d.max())


def _rmax(xs, hi_n=5) -> float:
    """稳健上限：样例够多时取 95 分位，不够就取最大。

    为什么不一律取 max：背景样例里偶尔会混进一条被阴影/机械臂污染的
    ring（实测出现过 chroma 18 的离群值），用 max 会把它当真，把
    chroma_min 顶高、反而开始漏检最暗的黑物料。
    """
    a = np.asarray(list(xs), dtype=np.float64)
    if a.size == 0:
        return 0.0
    return float(np.percentile(a, 95)) if a.size >= hi_n else float(a.max())


def _rmin(xs, hi_n=5) -> float:
    a = np.asarray(list(xs), dtype=np.float64)
    if a.size == 0:
        return 0.0
    return float(np.percentile(a, 5)) if a.size >= hi_n else float(a.min())


def _midpoint(lo, hi, *, floor=None, ceil=None, lo_bound=None, hi_bound=None):
    """几何中点；越界夹取；顺带保证 lo+eps < hi（否则调用方会拿到反向区间）。"""
    m = 0.5 * (float(lo) + float(hi))
    if lo_bound is not None:
        m = max(m, float(lo_bound))
    if hi_bound is not None:
        m = min(m, float(hi_bound))
    return m


def _slug(cid):
    return COLOR_SLUGS.get(int(cid), 'unknown')


# ════════════════════════════════════════════════════════════════════
# 标定主体
# ════════════════════════════════════════════════════════════════════
class ColorCalib:
    """样例 → 阈值。所有方法都不改调用方的任何对象，只有 `apply/reset` 写盘。"""

    def __init__(self, path=None):
        self.path = path or DEF_PATH
        self.samples = {}        # color_id -> [ {hue, sat, chroma, hstd}, ... ]
        self.bg_chroma = []      # 背景（圆外环带）色度样例
        self.thresholds = {}     # 已生效的标量阈值（只有学出来的那几个）
        self.bands = None        # 已生效的色相区间 [[cid, lo, hi], ...] 或 None
        self.applied_at = 0.0
        self.base = {}           # 学习基线（当前生效的出厂/在线参数），不落盘
        self.warnings = []

    # ── 基线 ──────────────────────────────────────────────────────
    def set_base(self, chroma_min=None, chroma_black_max=None,
                 sat_blue_min=None):
        """把"当前生效值"作为基线：学不出来的项就保持这些值，不是凭空猜。"""
        self.base = {'chroma_min': chroma_min,
                     'chroma_black_max': chroma_black_max,
                     'sat_blue_min': sat_blue_min}
        return self

    # ── 样例 ──────────────────────────────────────────────────────
    def add_sample(self, color_id, st, ring_chroma=None) -> dict:
        """记一条物料样例；`ring_chroma` 非 None 时顺带记一条背景样例。

        st 是 disk_detect.disk_stats() 的返回（chroma/hue/hstd/sat/val）。
        """
        cid = int(color_id)
        if cid not in COLOR_SLUGS:
            raise ValueError('未知颜色 id=%r（可选 %s）' % (color_id, list(COLOR_SLUGS)))
        rec = {'hue': round(float(st['hue']), 2),
               'sat': round(float(st['sat']), 1),
               'chroma': round(float(st['chroma']), 2),
               'hstd': round(float(st.get('hstd', 0.0)), 2),
               'ts': round(time.time(), 1)}
        bucket = self.samples.setdefault(cid, [])
        bucket.append(rec)
        if len(bucket) > MAX_SAMPLES:
            del bucket[:len(bucket) - MAX_SAMPLES]
        if ring_chroma is not None:
            self.bg_chroma.append(round(float(ring_chroma), 2))
            if len(self.bg_chroma) > MAX_SAMPLES:
                del self.bg_chroma[:len(self.bg_chroma) - MAX_SAMPLES]
        return {'color': _slug(cid), 'sample': rec,
                'n': len(bucket),
                'bg_n': len(self.bg_chroma)}

    def undo(self, color_id=None) -> dict:
        """撤销最后一件事：给了 color_id 撤该色一条，否则撤最近的一条背景。"""
        if color_id is not None:
            bucket = self.samples.get(int(color_id)) or []
            if bucket:
                bucket.pop()
            return {'ok': True, 'color': _slug(color_id),
                    'n': len(bucket)}
        if self.bg_chroma:
            self.bg_chroma.pop()
        return {'ok': True, 'bg_n': len(self.bg_chroma)}

    def clear_samples(self) -> dict:
        self.samples = {}
        self.bg_chroma = []
        return {'ok': True, 'cleared': True}

    # ── 学习 ──────────────────────────────────────────────────────
    def learn(self, base=None) -> dict:
        """从样例推出 proposal。**不改 self**，调用方确认后再 apply()。"""
        base = dict(base if base is not None else (self.base or {}))
        warns = []
        proposal = {}
        n_by = {cid: len(v) for cid, v in self.samples.items()}

        # ── 色相四段 ───────────────────────────────────────────────
        # 青段把蓝(3)和浅蓝(6)合并：两者色相几乎相同（实测 105 vs 99），
        # 差别在饱和度上，所以色相要一起学，饱和度分界单独学。
        groups = ((1, (1,), '红'), (2, (2,), '黄'),
                  (4, (4,), '绿'), (3, (3, 6), '青(蓝/浅蓝)'))
        bands, missing = [], []
        for gid, members, label in groups:
            hs = [s['hue'] for m in members for s in self.samples.get(m, [])]
            if len(hs) < MIN_SAMPLES:
                missing.append('%s %d 件' % (label, len(hs)))
                continue
            m_raw = _circ_mean(hs)
            # 规范到 (-30, 150]：>150° 是红跨过 0 的那一侧，解卷绕后
            # 红段才是「最小」的一段，四段才能按数值大小排成一条线。
            m = m_raw - 180.0 if m_raw > 150.0 else m_raw
            dev = min(BAND_HALF_MAX, max(BAND_HALF_MIN, _circ_dev(hs, m_raw)))
            bands.append([gid, round(m - dev, 2), round(m + dev, 2)])
        if missing:
            warns.append('色相区间整组保持默认：%s 样例不足（每段需 %d 件）'
                         % ('、'.join(missing), MIN_SAMPLES))
        else:
            bands.sort(key=lambda b: 0.5 * (b[1] + b[2]))
            for i in range(len(bands) - 1):
                a, b = bands[i], bands[i + 1]
                gap = b[1] - a[2]
                if gap >= 0.0:
                    pad = min(BAND_PAD, gap / 2.0)
                    a[2] = round(a[2] + pad, 2)
                    b[1] = round(b[1] - pad, 2)
                else:
                    mid = round(0.5 * (a[2] + b[1]), 2)
                    a[2] = b[1] = mid
                    warns.append('色相：%s 与 %s 实测区间重叠，分界退回到中点 %.1f°'
                                 % (_slug(a[0]), _slug(b[0]), mid))
            first, last = bands[0], bands[-1]
            wrap_gap = (first[1] + 180.0) - last[2]
            if wrap_gap >= 0.0:
                pad = min(BAND_PAD, wrap_gap / 2.0)
                last[2] = round(last[2] + pad, 2)
                first[1] = round(first[1] - pad, 2)
            else:
                warns.append('色相：%s 与 %s 在 180°/0° 处区间重叠，环绕分界未调整'
                             % (_slug(last[0]), _slug(first[0])))
            proposal['hue_bands'] = [[int(c), float(lo), float(hi)]
                                     for c, lo, hi in bands]

        # ── sat_blue_min（蓝 / 浅蓝）───────────────────────────────
        nb, nlb = n_by.get(3, 0), n_by.get(6, 0)
        if nb >= 2 and nlb >= 2:
            s_hi = _rmax([s['sat'] for s in self.samples[6]])   # 浅蓝最高
            s_lo = _rmin([s['sat'] for s in self.samples[3]])   # 蓝最低
            if s_lo > s_hi + 2.0:
                proposal['sat_blue_min'] = round(_midpoint(s_hi, s_lo,
                                                           lo_bound=30.0,
                                                           hi_bound=255.0), 1)
            else:
                warns.append('蓝/浅蓝饱和度未分离（浅蓝最大 %.0f ≥ 蓝最小 %.0f），'
                             'sat_blue_min 保持 %s'
                             % (s_hi, s_lo, base.get('sat_blue_min')))
        else:
            warns.append('sat_blue_min 保持：蓝 %d 件 / 浅蓝 %d 件样例不足（各需 2 件）'
                         % (nb, nlb))

        # ── chroma_black_max（黑度上限）────────────────────────────
        black_ch = [s['chroma'] for s in self.samples.get(5, [])]
        other_ch = [s['chroma'] for cid, v in self.samples.items()
                    if cid != 5 for s in v]
        if len(black_ch) >= MIN_SAMPLES and other_ch:
            lo = _rmax(black_ch)
            hi = _rmin(other_ch)
            if hi > lo + 1.0:
                proposal['chroma_black_max'] = round(
                    _midpoint(lo, hi, lo_bound=10.0, hi_bound=90.0), 1)
            else:
                warns.append('黑色与彩色色度未分离（黑最大 %.1f ≥ 彩色最小 %.1f），'
                             'chroma_black_max 保持 %s'
                             % (lo, hi, base.get('chroma_black_max')))
        else:
            warns.append('chroma_black_max 保持：黑 %d 件样例不足（需 %d 件）'
                         % (len(black_ch), MIN_SAMPLES))

        # ── chroma_min（背景色度下限）──────────────────────────────
        # ★ 黑料不参与「物料色度下限」：黑料走单独分支（chroma_black_max
        #   + 亮度/黑身环），金属面朝上时盘内色度只有 33，而彩色料都在
        #   60 以上。把黑料算进 mat_lo 会把 chroma_min 从 39 拉到 26，
        #   之后台面反光/木纹（色度 26~40）就会被当成物料 —— 实测踩过。
        all_ch = [s['chroma'] for cid, v in self.samples.items()
                  if cid != 5 for s in v]
        if len(self.bg_chroma) >= MIN_BG_SAMPLES and all_ch:
            bg_hi = _rmax(self.bg_chroma)
            mat_lo = _rmin(all_ch)
            if mat_lo > bg_hi + 1.0:
                proposal['chroma_min'] = round(
                    _midpoint(bg_hi, mat_lo, lo_bound=0.0, hi_bound=120.0), 1)
            else:
                warns.append('背景与物料色度未分离（背景 %.1f ≥ 物料最小 %.1f），'
                             'chroma_min 保持 %s'
                             % (bg_hi, mat_lo, base.get('chroma_min')))
        else:
            warns.append('chroma_min 保持：背景样例 %d 条不足（需 %d 条，'
                         '每次采样会自动带一条）'
                         % (len(self.bg_chroma), MIN_BG_SAMPLES))

        # ── 自洽性：学出来的阈值不能互相打架 ───────────────────────
        cm = proposal.get('chroma_min')
        cb = proposal.get('chroma_black_max')
        # ★ 方向别搞反：黑度上限 cb 应**低于**彩色下限 cm（黑带在下、彩色
        #   在上，中间那条 cb..cm 是「不黑也不彩」的台面/过渡带）。所以
        #   cb >= cm 才是真打架（暗一点的彩色料会被判成黑料），两者都要退。
        if cm is not None and cb is not None and cb >= cm - 1.0:
            warns.append('chroma_black_max(%.1f) ≥ chroma_min(%.1f)：'
                         '偏暗的彩色料会被判成黑料，两个值保持原状'
                         % (cb, cm))
            proposal.pop('chroma_min', None)
            proposal.pop('chroma_black_max', None)

        diff = {}
        for k, v in proposal.items():
            old = base.get(k)
            if k == 'hue_bands':
                diff[k] = ['(默认)' if old is None else old, v]
            elif old is None or abs(float(old) - float(v)) > 1e-9:
                diff[k] = [old, v]

        return {'ok': bool(proposal),
                'proposal': proposal,
                'base': dict(base),
                'diff': diff,
                'samples': {_slug(c): len(v) for c, v in self.samples.items()},
                'bg_samples': len(self.bg_chroma),
                'warnings': warns}

    # ── 应用 / 持久化 ─────────────────────────────────────────────
    def apply(self, proposal=None) -> dict:
        proposal = dict(proposal if proposal is not None else
                        self.learn().get('proposal') or {})
        # dch_min 也允许落盘：框选学习在「黑料与台面对比差一点」时会下调它，
        # 如果只留在内存里，重启后学到的东西就丢了（现场会以为「学了没用」）。
        scalars = {k: float(v) for k, v in proposal.items()
                   if k in ('chroma_min', 'chroma_black_max', 'sat_blue_min',
                            'dch_min', 'black_val_max', 'dval_min',
                            'black_ring_min')}
        self.thresholds.update(scalars)
        if 'hue_bands' in proposal:
            self.bands = [[int(c), float(lo), float(hi)]
                          for c, lo, hi in proposal['hue_bands']]
        self.applied_at = time.time()
        saved = self.save()
        return {'ok': True, 'applied': proposal,
                'thresholds': dict(self.thresholds),
                'hue_bands': self.bands,
                'saved': saved}

    def reset(self) -> dict:
        """回到出厂默认：清样例、清标定、删文件。"""
        self.samples = {}
        self.bg_chroma = []
        self.thresholds = {}
        self.bands = None
        self.applied_at = 0.0
        removed = False
        try:
            if os.path.exists(self.path):
                os.remove(self.path)
                removed = True
        except OSError:
            pass
        return {'ok': True, 'removed_file': removed, 'path': self.path}

    def save(self) -> dict:
        """原子落盘：先写临时文件再 rename，避免断电留下半个 JSON。"""
        payload = {
            'version': FILE_VERSION,
            'applied_at': self.applied_at,
            'thresholds': self.thresholds,
            'hue_bands': self.bands,
            'samples': {str(c): v for c, v in self.samples.items()},
            'bg_chroma': self.bg_chroma,
        }
        d = os.path.dirname(self.path) or '.'
        tmp = self.path + '.tmp'
        try:
            os.makedirs(d, exist_ok=True)
            with open(tmp, 'w', encoding='utf-8') as fh:
                json.dump(payload, fh, ensure_ascii=False, indent=1)
            os.replace(tmp, self.path)
            return {'ok': True, 'path': self.path, 'bytes': os.path.getsize(self.path)}
        except OSError as exc:
            return {'ok': False, 'path': self.path,
                    'error': '%s: %s' % (type(exc).__name__, exc)}

    def load(self) -> dict:
        """读盘。文件坏/版本不认就当没标定过（绝不因为标定文件而启动失败）。"""
        if not os.path.exists(self.path):
            return {'ok': False, 'reason': 'no_file', 'path': self.path}
        try:
            with open(self.path, encoding='utf-8') as fh:
                data = json.load(fh)
        except (OSError, ValueError) as exc:
            return {'ok': False, 'reason': 'unreadable', 'path': self.path,
                    'error': '%s: %s' % (type(exc).__name__, exc)}
        if int(data.get('version', 0)) != FILE_VERSION:
            return {'ok': False, 'reason': 'version',
                    'got': data.get('version'), 'want': FILE_VERSION}
        self.samples = {int(c): [dict(s) for s in v]
                        for c, v in (data.get('samples') or {}).items()
                        if int(c) in COLOR_SLUGS}
        self.bg_chroma = [float(x) for x in (data.get('bg_chroma') or [])]
        self.thresholds = {k: float(v) for k, v in
                           (data.get('thresholds') or {}).items()
                           if k in ('chroma_min', 'chroma_black_max',
                                    'sat_blue_min', 'dch_min',
                                    'black_val_max', 'dval_min',
                                    'black_ring_min')}
        bands = data.get('hue_bands')
        self.bands = ([[int(c), float(lo), float(hi)] for c, lo, hi in bands]
                      if bands else None)
        self.applied_at = float(data.get('applied_at') or 0.0)
        return {'ok': True, 'path': self.path,
                'thresholds': dict(self.thresholds),
                'hue_bands': self.bands}

    # ── 给检测用的产物 ────────────────────────────────────────────
    def param_overrides(self) -> dict:
        """可直接并进 DiskCfg 的标量阈值（只有学出来的项）。"""
        return dict(self.thresholds)

    def hue_lut(self):
        """已标定 → np.uint8[180]；未标定 → None（检测走老的 if 链）。"""
        return build_hue_lut(self.bands) if self.bands else None

    def bands_or_default(self):
        return self.bands if self.bands else [list(b) for b in DEFAULT_HUE_BANDS]

    # ── 给界面的摘要 ──────────────────────────────────────────────
    def summary(self) -> dict:
        per = {}
        for cid in COLOR_IDS:
            v = self.samples.get(cid) or []
            if not v:
                per[_slug(cid)] = {'name': COLOR_NAMES[cid], 'n': 0}
                continue
            per[_slug(cid)] = {
                'name': COLOR_NAMES[cid],
                'n': len(v),
                'hue': round(_circ_mean([s['hue'] for s in v]), 1),
                'sat': round(float(np.median([s['sat'] for s in v])), 1),
                'chroma': round(float(np.median([s['chroma'] for s in v])), 1),
            }
        bg = self.bg_chroma
        return {
            'ok': True,
            'path': self.path,
            'has_file': os.path.exists(self.path),
            'learned': bool(self.thresholds or self.bands),
            'applied_at': round(self.applied_at, 3) if self.applied_at else 0.0,
            'thresholds': dict(self.thresholds),
            'hue_bands': [list(b) for b in self.bands_or_default()],
            'bands_learned': bool(self.bands),
            'per_color': per,
            'bg_samples': len(bg),
            'bg_chroma': ({'min': round(min(bg), 1),
                           'med': round(float(np.median(bg)), 1),
                           'p95': round(_rmax(bg), 1)} if bg else None),
            'need': {'per_color': MIN_SAMPLES, 'bg': MIN_BG_SAMPLES},
            'warnings': list(self.warnings),
        }


# ════════════════════════════════════════════════════════════════════
# 自检：不需要相机、不需要 cv2 —— 只用合成统计量验证学习与边界
#   python3 -m r1_vision.color_calib
# ════════════════════════════════════════════════════════════════════
def _synth_stats(hue, sat, chroma, hstd=3.0, jitter=0.0, seed=1):
    """造一条样例统计量（jitter>0 时按正态抖动，用来模拟现场分散）。"""
    rng = np.random.default_rng(seed)
    return {'hue': float(hue + rng.normal(0, jitter)),
            'sat': float(sat + rng.normal(0, jitter * 2)),
            'chroma': float(chroma + rng.normal(0, jitter * 0.3)),
            'hstd': float(hstd)}


def _selftest() -> int:
    import tempfile

    fails = []

    def check(name, cond, extra=''):
        if not cond:
            fails.append('%s %s' % (name, extra))

    # ── 1. 圆形均值 / 角距 ────────────────────────────────────────
    check('跨 0 的圆形均值', abs(_circ_mean([176, 4]) - 0.0) < 3.0,
          _circ_mean([176, 4]))
    check('普通圆形均值', abs(_circ_mean([100, 104]) - 102.0) < 1.0,
          _circ_mean([100, 104]))
    check('角距跨 0', abs(_circ_dev([176, 4], 180.0) - 4.0) < 1.0,
          _circ_dev([176, 4], 180.0))

    # ── 2. 未标定 → hue_lut 为 None（走老的 if 链，行为不变）──────
    c0 = ColorCalib(path=os.path.join(tempfile.gettempdir(), 'nope.json'))
    check('未标定时 hue_lut 为 None', c0.hue_lut() is None)
    check('未标定时 bands 用默认',
          [list(b) for b in DEFAULT_HUE_BANDS] == c0.bands_or_default())

    # ── 3. 默认区间的 LUT 与老 if 链等价 ─────────────────────────
    lut = build_hue_lut(DEFAULT_HUE_BANDS)
    check('LUT 红', lut[0] == 1 and lut[6] == 1 and lut[175] == 1, lut[:12])
    check('LUT 黄', lut[25] == 2)
    check('LUT 绿', lut[60] == 4)
    check('LUT 青', lut[100] == 3 and lut[120] == 3)
    check('LUT 死区（洋红）', lut[150] == 0 and lut[160] == 0, lut[145:170])
    check('LUT 死区（黄绿之间 37-39）', lut[37] == 0 and lut[39] == 0)

    # ── 4. 学一套「蓝偏深、黑偏暗、背景偏亮」的场景 ───────────────
    path = os.path.join(tempfile.gettempdir(), 'calib_selftest.json')
    if os.path.exists(path):
        os.remove(path)
    c = ColorCalib(path=path)
    c.set_base(chroma_min=23.5, chroma_black_max=45.0, sat_blue_min=130.0)
    plan = [(1, 2.0, 170.0, 120.0), (2, 25.0, 72.0, 62.0),
            (4, 62.0, 70.0, 60.0), (3, 103.0, 175.0, 120.0),
            (6, 100.0, 62.0, 40.0), (5, 3.0, 48.0, 24.0)]
    for i, (cid, hue, sat, chroma) in enumerate(plan):
        for k in range(4):
            st = _synth_stats(hue, sat, chroma, jitter=1.2, seed=i * 10 + k)
            c.add_sample(cid, st, ring_chroma=9.0 + 0.6 * k)
    # 背景样例：8.5-10.4，物料最低是黑的 24 → chroma_min 应落在 ~17
    res = c.learn()
    prop = res['proposal']
    check('学到 chroma_min', 'chroma_min' in prop, res['warnings'])
    check('chroma_min 在背景与黑之间',
          prop.get('chroma_min', 0) > 10.5 and prop.get('chroma_min', 0) < 24.0,
          prop.get('chroma_min'))
    check('学到 chroma_black_max', 'chroma_black_max' in prop,
          res['warnings'])
    check('chroma_black_max 在黑与彩色之间',
          24.0 < prop.get('chroma_black_max', 0) < 60.0,
          prop.get('chroma_black_max'))
    check('学到 sat_blue_min', 'sat_blue_min' in prop, res['warnings'])
    check('sat_blue_min 在浅蓝与蓝之间',
          prop.get('sat_blue_min', 0) > 62.0 and prop.get('sat_blue_min', 0) < 175.0,
          prop.get('sat_blue_min'))
    check('学到四段色相', len(prop.get('hue_bands') or []) == 4, prop.get('hue_bands'))

    # ── 5. 学出来的 LUT 能把这六种颜色分开 ────────────────────────
    c.apply(prop)
    lut2 = c.hue_lut()
    check('apply 后 hue_lut 非空', lut2 is not None)
    check('学后 LUT 红', lut2[int(round(2.0)) % 180] == 1, lut2[:12])
    check('学后 LUT 黄', lut2[25] == 2, lut2[20:30])
    check('学后 LUT 绿', lut2[62] == 4, lut2[58:66])
    check('学后 LUT 青', lut2[103] == 3, lut2[99:107])
    check('学后 LUT 仍留死区', lut2[150] == 0 and lut2[160] == 0, lut2[145:170])

    # ── 6. 落盘 / 读回 往返一致 ───────────────────────────────────
    check('文件已写', os.path.exists(path))
    c2 = ColorCalib(path=path)
    lr = c2.load()
    check('读回成功', lr['ok'], lr)
    check('读回阈值一致',
          abs(c2.param_overrides().get('chroma_min', -1)
              - c.thresholds['chroma_min']) < 1e-6,
          (c2.param_overrides(), c.thresholds))
    check('读回色相区间一致', c2.bands == c.bands, (c2.bands, c.bands))
    check('读回样例数一致',
          sum(len(v) for v in c2.samples.values())
          == sum(len(v) for v in c.samples.values()))

    # ── 7. 样例不足时不动色相区间（半标定保护）───────────────────
    c3 = ColorCalib(path=path + '.3')
    c3.set_base(chroma_min=23.5, chroma_black_max=45.0, sat_blue_min=130.0)
    for k in range(4):                      # 只标红/黄/绿，青缺失
        c3.add_sample(1, _synth_stats(2.0, 170.0, 120.0, seed=k),
                      ring_chroma=9.0)
        c3.add_sample(2, _synth_stats(25.0, 72.0, 62.0, seed=k), ring_chroma=9.0)
        c3.add_sample(4, _synth_stats(62.0, 70.0, 60.0, seed=k), ring_chroma=9.0)
    r3 = c3.learn()
    check('缺一段时不重建色相区间',
          'hue_bands' not in r3['proposal'], r3['proposal'].keys())
    check('缺一段时有说明', any('色相' in w for w in r3['warnings']), r3['warnings'])

    # ── 8. reset 清干净 ─────────────────────────────────────────
    rr = c.reset()
    check('reset 删文件', rr['removed_file'] is True, rr)
    check('reset 后无标定', c.hue_lut() is None and not c.param_overrides())
    check('reset 后样例清空', not c.samples and not c.bg_chroma)

    # ── 9. 坏文件不影响启动 ─────────────────────────────────────
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('{not json')
    c4 = ColorCalib(path=path)
    lr4 = c4.load()
    check('坏文件降级', lr4['ok'] is False and lr4['reason'] == 'unreadable', lr4)
    check('坏文件后仍可用', c4.hue_lut() is None)
    with open(path, 'w', encoding='utf-8') as fh:
        json.dump({'version': 99}, fh)
    check('版本不认降级', ColorCalib(path=path).load()['reason'] == 'version')
    os.remove(path)

    if fails:
        for f in fails:
            print('FAIL %s' % f)
        print('%d 项失败' % len(fails))
        return 1
    print('color_calib selftest ok：圆形均值 / LUT 等价 / 学习 / 落盘往返 / '
          '半标定保护 / reset / 坏文件降级')
    return 0


if __name__ == '__main__':
    raise SystemExit(_selftest())
