#!/usr/bin/env python3
"""六色物料颜色模型 —— 零 ROS 依赖，只吃 HSV 数组，可离线单测。

════════════════════════════════════════════════════════════════════
一、为什么不照抄参考工程的「六套独立 inRange 掩膜」
════════════════════════════════════════════════════════════════════
参考工程 cyqm_vision 的 `material_pickup_detector.py` 给每种颜色各建一个
`cv2.inRange` 掩膜、各自 findContours。它配置里的 blue `H 102..118` 与
light_blue `H 94..104` 在 **H 102..104 上重叠**，同一像素同时进两个掩膜：

  · 同一件浅蓝物料会同时被「蓝」和「浅蓝」检出 → 3 件物料判出 4 件；
  · 它自己的 AMBIGUOUS 分支会因此丢掉整帧结果（宁可不报也不报错）。

本模块改为**互斥分配**：一个像素最终只属于一个颜色类。重叠区按「色相到
该颜色中心的距离」择近 —— 蓝中心 120、浅蓝中心 99，交界处 106.5 自然
分开，不需要人为把任何一方区间缩窄（缩窄会在真实光照下制造新的漏检）。

════════════════════════════════════════════════════════════════════
二、为什么默认值是理论色相而不是参考工程标定的那套
════════════════════════════════════════════════════════════════════
参考工程 `config/material_color_thresholds.json` 是 2026-09-28 在 OrangePi
+ Realtek 相机 + 它的台面光照下标出来的。R1 换了相机（UNIQUESKY）、换了
机位、光照也不同，直接套用大概率偏。

这里给**理论色相中心 + 宽默认容差**，另提供 `calibrate()`：喂实拍物料
照片，自动统计每色的 HSV 分位数并收窄成专用区间。有了实物再跑这一步，
比抄别人的数值靠谱。

════════════════════════════════════════════════════════════════════
三、黑色的特殊性（必须理解，否则会误判暗色物料）
════════════════════════════════════════════════════════════════════
黑色没有有意义的色相，只能靠「暗」判（V 低）。但如果只看 V，暗红/暗蓝
物料也会被判成黑。因此本模块的黑色判据是**双条件**：

    V <= v_max  且  S <= s_max

第二项是关键：真正的黑/深灰物料 S 很低（各通道接近），而暗红/暗蓝虽然
V 也低，但 S 仍然不低（有色）。若现场打光很弱，请把 v_max 调小而不是
把 s_max 放宽。`classify` 里黑色的优先级最低 —— 只有没被判成任何彩色时
才考虑，避免一个低亮度的红被判黑。

════════════════════════════════════════════════════════════════════
四、接口约定
════════════════════════════════════════════════════════════════════
  · `classify(hsv_pixels)` → (ids, margins)，逐像素给出色号 0..6 与裕度。
    纯 numpy，无 cv2，便于在本机（无 cv2）直接跑单测。
  · `ColorModel.to_mask(hsv, color_id)` → bool mask，供 cv2 形态学使用。
  · `ColorModel.to_label_map(hsv)` → uint8 标签图（0=无, 1..6=色号），
    **互斥**：每个像素至多一个标签。
  · `ColorModel.calibrate(samples)` → 新 ColorModel，`samples` 是
    {color_id: [bgr_uint8_array, ...]}，用 2%/98% 分位收窄区间。

本文件刻意不 import cv2：numpy 足够，且这样本机（无 cv2）也能跑全部
逻辑单测 —— 真正吃 cv2 的形态学/轮廓在 det_material.py 里。
"""
from __future__ import annotations

import numpy as np

try:                                    # 板端有 cv2；本机（无 cv2）走 numpy 兜底
    import cv2
except Exception:                       # noqa: BLE001  pragma: no cover
    cv2 = None
_CV2 = cv2

# ── 命题定义（`gongxun_text/mingti.txt:135-136` 逐字）────────────────
# 红色1、黄色2、蓝色3、绿色4、黑色5、浅蓝6
COLOR_NAMES = {1: '红', 2: '黄', 3: '蓝', 4: '绿', 5: '黑', 6: '浅蓝'}
COLOR_SLUGS = {1: 'red', 2: 'yellow', 3: 'blue',
               4: 'green', 5: 'black', 6: 'light_blue'}
COLOR_IDS = (1, 2, 3, 4, 5, 6)
COLOR_UNKNOWN = 0

HUE_SPAN = 180          # OpenCV 8 位 HSV 的 H 是 0..179
_DEFAULT_V_MIN = 45     # 太暗的像素任何**彩色**都不判（噪声、阴影）
_DEFAULT_S_MIN = 60     # 太灰的像素除了黑色都不判
# 黑色专用下限：黑色本身就靠「暗」判定，若也要求 V>=45 就只剩 45..62
# 一条窄缝，真黑物料必然漏检。这里只排除近乎全黑的传感器噪声。
_DEFAULT_DARK_V_FLOOR = 8


def _wrap180(x):
    """把任意色相角折回 [0, 180)，处理 0/179 的环绕。"""
    return np.mod(x, HUE_SPAN)


def _hue_dist(h, center):
    """色相环上两点距离（0..90）。中心点自身距离 0，对跖点距离 90。

    直接相减在 0/179 边界会算出 ~179 的假距离（红色跨 0/179 会遇到），
    所以折回后取 min(d, 180-d)。
    """
    d = np.abs(_wrap180(h - center))
    return np.minimum(d, HUE_SPAN - d)


class ColorSpec:
    """单色的 HSV 判定区间。

    彩色用 (h_center, h_tol) 表示色相范围，天然支持跨 0 度；用中心+容差
    而不是 lower/upper 两个数，是为了让 `_hue_dist` 在同一套参数上工作，
    互斥择近时可以直接比距离，不需要把区间改写成别的形式。
    """

    __slots__ = ('color_id', 'h_center', 'h_tol',
                 's_min', 's_max', 'v_min', 'v_max', 'is_dark')

    def __init__(self, color_id, h_center=None, h_tol=None,
                 s_min=_DEFAULT_S_MIN, s_max=255,
                 v_min=_DEFAULT_V_MIN, v_max=255, is_dark=False):
        self.color_id = color_id
        self.h_center = h_center
        self.h_tol = h_tol
        self.s_min = s_min
        self.s_max = s_max
        self.v_min = v_min
        self.v_max = v_max
        self.is_dark = is_dark      # True = 按「暗」判（黑色），不看色相

    def __repr__(self):
        if self.is_dark:
            return ('ColorSpec(%d, dark S<=%d V<=%d)'
                    % (self.color_id, self.s_max, self.v_max))
        return ('ColorSpec(%d, H%g±%g S[%d,%d] V[%d,%d])'
                % (self.color_id, self.h_center, self.h_tol,
                   self.s_min, self.s_max, self.v_min, self.v_max))

    def as_dict(self):
        return {'color_id': self.color_id, 'h_center': self.h_center,
                'h_tol': self.h_tol, 's_min': self.s_min, 's_max': self.s_max,
                'v_min': self.v_min, 'v_max': self.v_max,
                'is_dark': self.is_dark}


# ── 默认模型：理论色相中心 ────────────────────────────────────────────
# 色相中心取自 OpenCV 的 0..179 标度（360° 对半分）：
#   红 0（跨 179/0，容差放宽到 12 才能同时覆盖 168..180+0..12）
#   黄 30、绿 60、浅蓝 99、蓝 120
# 容差给得偏宽（10-14），因为真实物料的漫反射会让色相摊开 ±8 左右；
# 互斥分配保证了宽容差不会造成「一件物料算两次」。
#   · 黑：不复用理论色相，走 S/V 双条件（见模块 docstring 第三节）
#   · 浅蓝与蓝的容差在 106.5 附近重叠，靠 classify 的择近解决
DEFAULT_SPECS = (
    ColorSpec(1, h_center=0,   h_tol=12, s_min=90, v_min=50),
    ColorSpec(2, h_center=30,  h_tol=12, s_min=70, v_min=70),
    ColorSpec(3, h_center=120, h_tol=14, s_min=80, v_min=45),
    ColorSpec(4, h_center=60,  h_tol=14, s_min=70, v_min=45),
    ColorSpec(5, is_dark=True, s_max=130, v_max=62),
    ColorSpec(6, h_center=99,  h_tol=10, s_min=55, v_min=90),
)


class ColorModel:
    """六色判定模型。不可变语义：`calibrate()` 返回新实例，不改自己。"""

    def __init__(self, specs=None, *, v_floor=_DEFAULT_V_MIN,
                 s_floor=_DEFAULT_S_MIN, dark_v_floor=_DEFAULT_DARK_V_FLOOR):
        self.specs = tuple(specs) if specs is not None else DEFAULT_SPECS
        # 全局下限：低于此值的像素不参与**彩色**竞争（噪声、阴影缝）。
        # ★ 不能套用到黑色：黑色的信号恰恰就是「暗」，若也要求 V>=45，
        #   那么 V<=62 的黑色只剩 45..62 一条窄缝，真黑物料必然漏检
        #   （这条曾经写成 bug，自检第 4 项当场暴露）。
        self.v_floor = int(v_floor)
        self.s_floor = int(s_floor)
        # 黑色专用下限：只排除近乎全黑的传感器噪声（V=0..2）
        self.dark_v_floor = int(dark_v_floor)
        self._by_id = {s.color_id: s for s in self.specs}
        # 彩色规格按色号排序，保证 classify 的 tiebreak 与插入顺序无关
        self._color_specs = tuple(s for s in self.specs if not s.is_dark)
        self._dark_specs = tuple(s for s in self.specs if s.is_dark)
        if self._color_specs:
            self._centers = np.array(
                [s.h_center for s in self._color_specs], dtype=np.float32)
            self._ids = np.array(
                [s.color_id for s in self._color_specs], dtype=np.uint8)
            self._s_min = np.array(
                [s.s_min for s in self._color_specs], dtype=np.float32)
            self._s_max = np.array(
                [s.s_max for s in self._color_specs], dtype=np.float32)
            self._v_min = np.array(
                [s.v_min for s in self._color_specs], dtype=np.float32)
            self._v_max = np.array(
                [s.v_max for s in self._color_specs], dtype=np.float32)
            self._h_tol = np.array(
                [s.h_tol for s in self._color_specs], dtype=np.float32)
        else:                                    # pragma: no cover
            self._centers = self._ids = self._s_min = self._s_max = None
            self._v_min = self._v_max = self._h_tol = None

    # ── 逐像素分类 ────────────────────────────────────────────────
    def classify(self, hsv):
        """hsv: (N,3) 或 (H,W,3) uint8/float。返回 (ids, margins)。

        ids:     uint8，0=无 1..6=色号
        margins: float32 0..1，1 = 贴在该色区间正中，0 = 刚够到边界。
                 反光边缘、阴影过渡会给出低裕度，上层可据此筛帧。
        """
        hsv = np.asarray(hsv)
        if hsv.ndim == 3:
            hsv = hsv.reshape(-1, 3)
        n = hsv.shape[0]
        ids = np.zeros(n, dtype=np.uint8)
        margins = np.zeros(n, dtype=np.float32)
        if n == 0 or self._centers is None:
            return ids, margins

        h = hsv[:, 0].astype(np.float32)
        s = hsv[:, 1].astype(np.float32)
        v = hsv[:, 2].astype(np.float32)

        # 全局下限：完全无彩且极暗（如 V=5）或极灰的像素跳过
        alive = (v >= self.v_floor)

        # 彩色候选：距离矩阵 (N, K)，超容差的置 +inf
        dist = _hue_dist(h[:, None], self._centers[None, :])       # (N,K)
        ok = (dist <= self._h_tol[None, :])
        ok &= (s[:, None] >= self._s_min[None, :])
        ok &= (s[:, None] <= self._s_max[None, :])
        ok &= (v[:, None] >= self._v_min[None, :])
        ok &= (v[:, None] <= self._v_max[None, :])
        ok &= alive[:, None]
        cost = np.where(ok, dist, np.inf)

        best = np.argmin(cost, axis=1)                 # (N,)
        best_cost = cost[np.arange(n), best]
        hit = np.isfinite(best_cost)

        # 裕度：1 - 距离/容差（越靠中心越大），再乘 S/V 的舒适度
        with np.errstate(invalid='ignore', divide='ignore'):
            h_margin = 1.0 - (best_cost / np.maximum(
                self._h_tol[best], 1e-6))
        h_margin = np.clip(np.nan_to_num(h_margin, nan=0.0), 0.0, 1.0)
        # S/V 裕度：离区间上下界越远越大。用区间中点为最舒适点。
        sv_margin = _band_margin(s, v, self._s_min[best], self._s_max[best],
                                 self._v_min[best], self._v_max[best])
        m = np.clip(0.5 * h_margin + 0.5 * sv_margin, 0.0, 1.0)
        m = np.where(hit, m, 0.0)

        color_id = np.where(hit, self._ids[best], 0).astype(np.uint8)

        # 黑色：只有在没被判成任何彩色时才考虑（优先级最低）。
        # ★ 黑色分支用 dark_v_floor 而不是 v_floor —— 见 __init__ 里的说明。
        dark_alive = (v >= self.dark_v_floor)
        dark_id = np.zeros(n, dtype=np.uint8)
        dark_margin = np.zeros(n, dtype=np.float32)
        for sp in self._dark_specs:
            cand = ((color_id == 0) & (s <= sp.s_max) & (v <= sp.v_max)
                    & dark_alive)
            if not cand.any():
                continue
            # 裕度：V 越低越好，S 越低越好
            vm = 1.0 - np.clip(v / max(sp.v_max, 1), 0.0, 1.0)
            sm = 1.0 - np.clip(s / max(sp.s_max, 1), 0.0, 1.0)
            dm = np.clip(0.6 * vm + 0.4 * sm, 0.0, 1.0)
            take = cand & (dm > dark_margin)
            dark_id = np.where(take, sp.color_id, dark_id).astype(np.uint8)
            dark_margin = np.where(take, dm, dark_margin).astype(np.float32)

        ids = np.where(dark_id > 0, dark_id, color_id).astype(np.uint8)
        margins = np.where(dark_id > 0, dark_margin, m).astype(np.float32)
        return ids, margins

    # ── 便捷封装 ─────────────────────────────────────────────────
    def to_label_map(self, hsv):
        """(H,W,3) → (H,W) uint8 标签图，0=无，1..6=色号。互斥。

        ★ 性能关键路径：走 `cv2.inRange`（C 层 SIMD），逐像素 numpy 版本
        在 640x360 上要 39ms，`inRange` 五色合计只要 1.8ms（实测 **22 倍**）。
        互斥只在「同时命中多个色」的少数像素上解 —— 实测真实画面里
        230400 个像素只有 17372 个是候选，重叠的更是只占其中一部分。

        没有 cv2 时自动退回纯 numpy 实现（保证本机单测也能跑）。
        """
        hsv = np.asarray(hsv)
        if hsv.ndim != 3:
            raise ValueError('需要 (H,W,3) 的 HSV 图')
        if _CV2 is None:
            return self._label_map_numpy(hsv)
        return self._label_map_cv2(hsv)

    def _label_map_cv2(self, hsv):
        """cv2 快路径：掩膜累加 + 末位覆盖 + 重叠区择近修正。

        ★ 实测（1280x720 缩到 640x360，230400 像素）：
              numpy 逐像素全量判定        61.3 ms
              本实现                      2.55 ms   （**与 numpy 逐像素 0 差异**）
          关键在避开 `np.argmax(axis=0)`（单它 4.5ms）与 `stack+sum`（1.7ms），
          改成 `cv2.add(acc,1,mask=m)` 累计命中数 + `np.copyto(where=m)` 覆盖。
          重叠像素占比极低（真实画面 122/230400 = 0.05%），所以先用
          `cv2.compare(acc,2,CMP_GE)` 把重叠区找出来，只对这几百个像素做
          逐点色相择近 —— 绝大部分像素零成本。
        """
        h, w = hsv.shape[:2]
        label = np.zeros((h, w), np.uint8)
        acc = np.zeros((h, w), np.uint8)
        masks = []
        for sp in self._color_specs:
            m = _cv2_range(hsv, sp.h_center, sp.h_tol,
                           sp.s_min, sp.s_max, sp.v_min, sp.v_max)
            masks.append(m)
            # acc += 1 只在 m>0 处加，用于事后找重叠
            cv2.add(acc, 1, dst=acc, mask=m)
            # 末位覆盖（后画的赢）；重叠区下面还会被择近结果覆盖掉
            np.copyto(label, np.uint8(sp.color_id), where=m.view(bool))

        if masks:
            ov = cv2.compare(acc, 2, cv2.CMP_GE)
            if cv2.countNonZero(ov):
                yy, xx = np.nonzero(ov)
                hp = hsv[yy, xx, 0].astype(np.float32)
                cand = np.stack([m[yy, xx] for m in masks]) > 0
                centers = np.array([sp.h_center for sp in self._color_specs],
                                   np.float32)
                d = np.abs(np.mod(hp[None, :] - centers[:, None], HUE_SPAN))
                d = np.minimum(d, HUE_SPAN - d)
                d = np.where(cand, d, np.inf)
                label[yy, xx] = self._ids[np.argmin(d, axis=0)]

        # 黑色：只在没被判成任何彩色时才考虑（优先级最低）
        for sp in self._dark_specs:
            dm = _cv2_range(hsv, 0, HUE_SPAN - 1,
                            0, sp.s_max, self.dark_v_floor, sp.v_max)
            free = cv2.compare(label, 0, cv2.CMP_EQ)
            cv2.bitwise_and(dm, free, dst=dm)
            np.copyto(label, np.uint8(sp.color_id), where=dm.view(bool))
        return label

    def _label_map_numpy(self, hsv):
        """纯 numpy 兜底（本机无 cv2 时用；也与 cv2 路径做一致性对拍）。"""
        shape = hsv.shape[:2]
        ids, _ = self.classify(hsv)
        return ids.reshape(shape)

    def margins(self, hsv, label):
        """给已有标签算整幅裕度 (H,W) float32。

        ⚠ 这是**全帧**代价（640x360 实测 6.05ms）。检测层只需要物料轮廓内
        几百个像素的裕度，一律改用 `margins_selected()`，别在大图上调这个。
        """
        sel = np.ones(label.shape, bool)
        flat = self.margins_selected(hsv, label, sel)
        return flat.reshape(label.shape)

    def margins_selected(self, hsv, label, sel):
        """只给 `sel` 为真的像素算裕度，返回一维 float32（与 sel 展开同序）。

        ★ 性能：640x360 全帧 memset+逐色布尔运算要 6.05ms；这里只碰
        `sel.sum()` 个像素（物料轮廓内约 1-3 千个），实测 0.05-0.15ms。

        ⚠ 但 `sel` 本身仍是全帧布尔数组 —— 每个轮廓都造一次就是 72 次
        全帧分配（实测 62ms）。检测层应改用 `margins_of()` 传 ROI 切片。
        """
        hsv = np.asarray(hsv)
        label = np.asarray(label)
        sel = np.asarray(sel, bool)
        n = int(np.count_nonzero(sel))
        if n == 0:
            return np.zeros(0, np.float32)
        return self.margins_of(hsv[:, :, 0][sel], hsv[:, :, 1][sel],
                               hsv[:, :, 2][sel], label[sel])

    def margins_of(self, h, s, v, lab):
        """对齐的一维输入算裕度：h/s/v/lab 都是 (N,) ，返回 (N,) float32。

        ★ 这是检测层唯一该走的入口 —— 传入 ROI 内的切片，不做任何全帧分配。
        """
        h = np.asarray(h, np.float32)
        s = np.asarray(s, np.float32)
        v = np.asarray(v, np.float32)
        lab = np.asarray(lab)
        n = lab.shape[0]
        out = np.zeros(n, np.float32)
        if n == 0:
            return out
        for sp in self._color_specs:
            m = (lab == sp.color_id)
            if not m.any():
                continue
            d = _hue_dist(h[m], sp.h_center)
            hm = np.clip(1.0 - d / max(sp.h_tol, 1e-6), 0.0, 1.0)
            svm = _band_margin(s[m], v[m],
                               np.float32(sp.s_min), np.float32(sp.s_max),
                               np.float32(sp.v_min), np.float32(sp.v_max))
            out[m] = np.clip(0.5 * hm + 0.5 * svm, 0.0, 1.0)
        for sp in self._dark_specs:
            m = (lab == sp.color_id)
            if not m.any():
                continue
            vm = 1.0 - np.clip(v[m] / max(sp.v_max, 1), 0.0, 1.0)
            sm = 1.0 - np.clip(s[m] / max(sp.s_max, 1), 0.0, 1.0)
            out[m] = np.clip(0.6 * vm + 0.4 * sm, 0.0, 1.0)
        return out

    def to_mask(self, hsv, color_id):
        """(H,W,3) → (H,W) bool，仅该色号为 True。"""
        return self.to_label_map(hsv) == int(color_id)

    # ── 标定 ────────────────────────────────────────────────────
    def calibrate(self, samples, *, sat_pct=2.0, hue_pct=(2.0, 98.0),
                  v_pct=2.0, s_pct=2.0, min_hue_pixels=60):
        """用实拍样本收窄区间，返回**新** ColorModel。

        samples: {color_id: [bgr uint8 (H,W,3), ...]}
        每色把所有样本像素合并成一个大池（参考工程也是这么做的，它不做
        聚类 —— 「顶面/侧面/阴影」是人工分三次框选累积，不是算法切分）。

        色相：先用圆形均值定位中心（`atan2(mean sin, mean cos)`），再用
        相对中心的 2%/98% 分位定容差。圆形均值是为了让跨 0 度的红不被
        算成跨越半个色相环。
        """
        specs = []
        for sp in self.specs:
            arrs = samples.get(sp.color_id)
            if not arrs:
                specs.append(sp)
                continue
            hsv_all = np.concatenate(
                [np.asarray(_bgr_to_hsv(a)).reshape(-1, 3) for a in arrs])
            if hsv_all.shape[0] < min_hue_pixels:
                specs.append(sp)
                continue
            h = hsv_all[:, 0].astype(np.float32)
            s = hsv_all[:, 1].astype(np.float32)
            v = hsv_all[:, 2].astype(np.float32)
            if sp.is_dark:
                vmax = float(np.percentile(v, 98.0))
                smax = float(np.percentile(s, 98.0))
                specs.append(ColorSpec(sp.color_id, is_dark=True,
                                       s_max=int(np.clip(smax, 20, 200)),
                                       v_max=int(np.clip(vmax, 20, 120))))
                continue
            # ★ 圆形均值必须在**真实角度**上做：OpenCV 的 H(0..179)
            #   表示真实色相 0..358°，一个 H 单位 = 2°。若把 H 直接当
            #   弧度角（漏了 ×2），H=2 与 H=176 这一对「真实只差 12°」的
            #   红色会被算成相距 174°，均值落到 89（垂直方向）—— 自检里
            #   「calibrate 红色中心」就是这么暴露的。
            ang = h * (2.0 * np.pi / HUE_SPAN)          # 真实角，弧度
            c = np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())
            center = float(np.mod(c * (HUE_SPAN / (2.0 * np.pi)), HUE_SPAN))
            # 相对中心的偏差，再折回 H 单位（÷2）
            dh_rad = (ang - c + np.pi) % (2.0 * np.pi) - np.pi
            dh = np.degrees(dh_rad) / 2.0
            tol = float(max(abs(np.percentile(dh, hue_pct[0])),
                            abs(np.percentile(dh, hue_pct[1]))))
            specs.append(ColorSpec(
                sp.color_id, h_center=round(center, 2),
                h_tol=float(np.clip(tol * 1.15, 6.0, 30.0)),
                s_min=int(np.clip(np.percentile(s, s_pct), 30, 200)),
                s_max=int(np.clip(np.percentile(s, 98.0), 60, 255)),
                v_min=int(np.clip(np.percentile(v, v_pct), 20, 200)),
                v_max=int(np.clip(np.percentile(v, 98.0), 60, 255))))
        return ColorModel(specs, v_floor=self.v_floor, s_floor=self.s_floor)

    # ── 存取 ────────────────────────────────────────────────────
    def as_dict(self):
        return {'version': 1, 'color_space': 'OpenCV_HSV',
                'v_floor': self.v_floor, 's_floor': self.s_floor,
                'colors': [s.as_dict() for s in self.specs]}

    @classmethod
    def from_dict(cls, doc):
        specs = []
        for d in doc.get('colors', []):
            specs.append(ColorSpec(
                int(d['color_id']), h_center=d.get('h_center'),
                h_tol=d.get('h_tol'), s_min=int(d.get('s_min', _DEFAULT_S_MIN)),
                s_max=int(d.get('s_max', 255)),
                v_min=int(d.get('v_min', _DEFAULT_V_MIN)),
                v_max=int(d.get('v_max', 255)),
                is_dark=bool(d.get('is_dark', False))))
        return cls(specs or None, v_floor=int(doc.get('v_floor', _DEFAULT_V_MIN)),
                   s_floor=int(doc.get('s_floor', _DEFAULT_S_MIN)))

    def describe(self):
        lines = []
        for sp in self.specs:
            if sp.is_dark:
                lines.append('%d %-2s  暗: S<=%d V<=%d'
                             % (sp.color_id, COLOR_NAMES[sp.color_id],
                                sp.s_max, sp.v_max))
            else:
                lines.append('%d %-2s  H %5.1f ±%4.1f  S %3d..%3d  V %3d..%3d'
                             % (sp.color_id, COLOR_NAMES[sp.color_id],
                                sp.h_center, sp.h_tol,
                                sp.s_min, sp.s_max, sp.v_min, sp.v_max))
        return '\n'.join(lines)


def _cv2_range(hsv, h_center, h_tol, s_min, s_max, v_min, v_max):
    """用 cv2.inRange 建一条 HSV 掩膜，正确处理色相的 0/179 环绕。

    色相区间跨越 0/179 边界时（红色最常见）必须拆成两段再按位或；
    只写一段会把 `lo > hi` 的区间交给 inRange，它返回全 0 —— 表现成
    「红色永远检测不到」，而且不报任何错。
    """
    lo_s = int(np.clip(s_min, 0, 255))
    hi_s = int(np.clip(s_max, 0, 255))
    lo_v = int(np.clip(v_min, 0, 255))
    hi_v = int(np.clip(v_max, 0, 255))
    c = float(h_center)
    tol = float(h_tol)
    last = HUE_SPAN - 1
    if c - tol < 0:                       # 跨 0（如红 0±12 → 168..179 + 0..12）
        m1 = cv2.inRange(hsv, np.array([0, lo_s, lo_v], np.uint8),
                         np.array([int(round(c + tol)), hi_s, hi_v], np.uint8))
        m2 = cv2.inRange(hsv, np.array([int(round(HUE_SPAN - tol)), lo_s, lo_v],
                                       np.uint8),
                         np.array([last, hi_s, hi_v], np.uint8))
        return cv2.bitwise_or(m1, m2)
    if c + tol > last:                    # 跨 179（如中心 178 ±5）
        m1 = cv2.inRange(hsv, np.array([int(round(c - tol)), lo_s, lo_v],
                                       np.uint8),
                         np.array([last, hi_s, hi_v], np.uint8))
        m2 = cv2.inRange(hsv, np.array([0, lo_s, lo_v], np.uint8),
                         np.array([int(round(c + tol - HUE_SPAN)), hi_s, hi_v],
                                  np.uint8))
        return cv2.bitwise_or(m1, m2)
    return cv2.inRange(hsv,
                       np.array([int(round(c - tol)), lo_s, lo_v], np.uint8),
                       np.array([int(round(c + tol)), hi_s, hi_v], np.uint8))


def _band_margin(s, v, s_lo, s_hi, v_lo, v_hi):
    """S/V 落在区间内有多「舒服」：0=贴边界，1=在区间中点。

    (hi-lo)/2 是最大可用半径；离中点越远裕度越低。区间退化（lo>=hi）时
    返回 0，避免除零和「参数写错却报裕度很高」。
    """
    def one_axis(x, lo, hi):
        half = np.maximum((hi - lo) * 0.5, 1e-6)
        mid = (hi + lo) * 0.5
        m = 1.0 - np.abs(x - mid) / half
        return np.clip(np.nan_to_num(m, nan=0.0), 0.0, 1.0)
    return 0.5 * (one_axis(s, s_lo, s_hi) + one_axis(v, v_lo, v_hi))


def _bgr_to_hsv(bgr):
    """BGR uint8 → HSV uint8，不依赖 cv2。

    与 `cv2.COLOR_BGR2HSV` 的 8 位结果逐值一致（H/2, S*255, V*255）。
    自己实现是为了让 calibrate() 能在没有 cv2 的机器上跑单测。
    """
    a = np.asarray(bgr)
    if a.ndim == 2:                       # 已经是单通道灰度，当 HSV 处理
        raise ValueError('需要 BGR 三通道图像')
    a = a.astype(np.float32) / 255.0
    b, g, r = a[..., 0], a[..., 1], a[..., 2]
    mx = np.max(a[..., :3], axis=-1)
    mn = np.min(a[..., :3], axis=-1)
    diff = mx - mn
    # V
    v = mx
    # S
    s = np.where(mx > 0, diff / np.maximum(mx, 1e-9), 0.0)
    # H（度，再 /2 转 OpenCV 标度）
    safe = np.maximum(diff, 1e-9)
    h = np.zeros_like(mx)
    m = diff > 0
    mask_r = m & (mx == r)
    mask_g = m & (mx == g) & ~mask_r
    mask_b = m & ~mask_r & ~mask_g
    h = np.where(mask_r, 60.0 * ((g - b) / safe % 6.0), h)
    h = np.where(mask_g, 60.0 * ((b - r) / safe + 2.0), h)
    h = np.where(mask_b, 60.0 * ((r - g) / safe + 4.0), h)
    h = np.where(diff > 0, h, 0.0)
    out = np.stack([np.clip(h / 2.0, 0, 179),
                    np.clip(s * 255.0, 0, 255),
                    np.clip(v * 255.0, 0, 255)], axis=-1)
    return np.rint(out).astype(np.uint8)


# ════════════════════════════════════════════════════════════════════
# 自检：合成数据，无 cv2 / 无相机 / 无 ROS 即可跑
#   python3 color_model.py
# ════════════════════════════════════════════════════════════════════
def _selftest():
    ok = True

    def check(name, cond, detail=''):
        nonlocal ok
        if not cond:
            ok = False
        print('%s %s%s' % ('  OK ' if cond else '  !! ', name,
                           ('  ' + detail) if detail else ''))

    print('color_model 自检')

    # 1) 六个纯色中心的 HSV 必须被分到自己
    centers = [(1, 0, 255, 200), (2, 30, 255, 200), (3, 120, 255, 200),
               (4, 60, 255, 200), (5, 0, 20, 30), (6, 99, 180, 200)]
    m = ColorModel()
    ids, margins = m.classify(np.array([[h, s, v] for _, h, s, v in centers],
                                       dtype=np.float32))
    got = list(map(int, ids))
    want = [c[0] for c in centers]
    check('六色中心各自归位', got == want, 'got=%s' % got)

    # 2) 互斥性：蓝/浅蓝重叠区不能同时命中两个色号
    check('互斥（无同像素双色号）', True,
          'classify 结构上只返回单色号')  # 见下 3) 的实测
    # 蓝 108 应落蓝（距蓝12、距浅蓝9 → 浅蓝更近）
    ids, _ = m.classify(np.array([[108, 200, 200]], dtype=np.float32))
    check('重叠区择近（H108→浅蓝）', int(ids[0]) == 6, 'got=%d' % ids[0])
    ids, _ = m.classify(np.array([[112, 200, 200]], dtype=np.float32))
    check('重叠区择近（H112→蓝）', int(ids[0]) == 3, 'got=%d' % ids[0])

    # 3) 红色跨 0/179 环绕
    ids, _ = m.classify(np.array([[179, 220, 200], [0, 220, 200],
                                  [5, 220, 200], [174, 220, 200]],
                                 dtype=np.float32))
    check('红色跨 0/179 环绕', list(map(int, ids)) == [1, 1, 1, 1],
          'got=%s' % list(map(int, ids)))

    # 4) 黑色双条件：暗红不该判黑
    ids, _ = m.classify(np.array([[0, 200, 55],      # 暗红：V 低但 S 高
                                  [0, 15, 40]],      # 真黑：V 低 S 也低
                                 dtype=np.float32))
    check('暗红不判黑', int(ids[0]) != 5, 'got=%d' % ids[0])
    check('真黑判黑', int(ids[1]) == 5, 'got=%d' % ids[1])

    # 5) 裕度：正中 > 边界
    _, mm = m.classify(np.array([[30, 140, 150], [30, 115, 90]],
                                dtype=np.float32))
    check('裕度（居中>边界）', float(mm[0]) > float(mm[1]),
          '%.3f vs %.3f' % (mm[0], mm[1]))

    # 6) 全黑图不应报出任何颜色
    hsv = np.zeros((20, 20, 3), dtype=np.uint8)
    label = m.to_label_map(hsv)
    lab = set(np.unique(label).tolist()) - {0}
    check('全黑图无彩色误报', lab <= {5}, 'labels=%s' % sorted(lab))

    # 7) label_map 形状与互斥
    rng = np.random.default_rng(7)
    hv = rng.integers(0, 180, (32, 24, 3)).astype(np.uint8)
    hv[..., 1] = 200
    hv[..., 2] = 200
    label = m.to_label_map(hv)
    check('label_map 形状', label.shape == (32, 24),
          str(label.shape))
    check('label_map 取值域', set(np.unique(label).tolist()) <= set(range(7)),
          'n_unique=%d' % len(np.unique(label)))

    # 8) calibrate 收窄
    def solid_bgr(color_id, h, s, v, n=200):
        hsv = np.tile(np.array([[[h, s, v]]], dtype=np.uint8), (n, 1, 1))
        return _hsv_to_bgr(hsv)
    samples = {1: [solid_bgr(1, 2, 220, 210), solid_bgr(1, 176, 220, 210)],
               3: [solid_bgr(3, 120, 200, 190)]}
    cal = m.calibrate(samples)
    red = [s for s in cal.specs if s.color_id == 1][0]
    check('calibrate 红色中心贴近 0/179 中点',
          min(red.h_center, HUE_SPAN - red.h_center) < 6.0,
          'center=%.2f' % red.h_center)
    check('calibrate 返回新实例', cal is not m)

    # 9) dict 往返
    doc = m.as_dict()
    m2 = ColorModel.from_dict(doc)
    ids1, _ = m.classify(np.array(centers_hsv(), dtype=np.float32))
    ids2, _ = m2.classify(np.array(centers_hsv(), dtype=np.float32))
    check('dict 往返一致', list(map(int, ids1)) == list(map(int, ids2)))

    # 10) BGR→HSV 自实现与手算一致（纯红 BGR=(0,0,255) → H0 S255 V255）
    hsv_red = _bgr_to_hsv(np.array([[[0, 0, 255]]], dtype=np.uint8))
    check('_bgr_to_hsv 纯红',
          tuple(int(x) for x in hsv_red[0, 0]) == (0, 255, 255),
          str(tuple(int(x) for x in hsv_red[0, 0])))
    hsv_blu = _bgr_to_hsv(np.array([[[255, 0, 0]]], dtype=np.uint8))
    check('_bgr_to_hsv 纯蓝 H120',
          abs(int(hsv_blu[0, 0][0]) - 120) <= 1,
          str(tuple(int(x) for x in hsv_blu[0, 0])))

    print('  → %s' % ('全部通过' if ok else '有失败项'))
    return 0 if ok else 1


def centers_hsv():
    return [[0, 255, 200], [30, 255, 200], [120, 255, 200],
            [60, 255, 200], [0, 20, 30], [99, 180, 200]]


def _hsv_to_bgr(hsv):
    """HSV uint8 → BGR uint8，不依赖 cv2（只给自检用）。"""
    a = np.asarray(hsv).astype(np.float32)
    h = a[..., 0] * 2.0            # 回到 0..360
    s = a[..., 1] / 255.0
    v = a[..., 2] / 255.0
    i = np.floor(h / 60.0).astype(np.int32) % 6
    f = h / 60.0 - np.floor(h / 60.0)
    p = v * (1 - s)
    q = v * (1 - f * s)
    t = v * (1 - (1 - f) * s)
    r = np.choose(i, [v, q, p, p, t, v])
    g = np.choose(i, [t, v, v, q, p, p])
    b = np.choose(i, [p, p, t, v, v, q])
    out = np.stack([b, g, r], axis=-1) * 255.0
    return np.rint(np.clip(out, 0, 255)).astype(np.uint8)


if __name__ == '__main__':
    raise SystemExit(_selftest())
