#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""识别：当前认出了什么 + 全候选扫描（probe）+ 阈值预览图（preview）。

★ 这一组参数必须与 vision_node.py 里 declare_parameter 的那一组一一对应；
  参数在这里声明（label/范围/默认值都在这里），params 模块负责汇总与来源判断。
★ 本模块不含任何识别算法：判定逻辑全在 disk_detect.py，节点只读调用。
"""
from __future__ import annotations

from ..framework import ApiError, Feature, q_get, q_int, q_num, round_num

#: 比赛物料固定六件；流程「验证识别」以它为准。
EXPECTED = 6

#: 参数分组（前端按这个把滑条分到不同折叠区）与中文名。
PARAM_GROUPS = (
    ('hough', '霍夫找圆'),
    ('color', '颜色判据'),
    ('black', '黑料判据'),
    ('ring', '外环统计'),
    ('output', '输出'),
)

#: (key, label, kind, lo, hi, default, group, note)
PARAM_TABLE = (
    ('param2', 'Hough 累加器阈值', 'int', 8.0, 60.0, 22,
     'hough', '小=多找圈也多误检'),
    ('scale', '处理缩放', 'float', 0.20, 1.00, 0.40,
     'hough', '小=快，但小物料会丢'),
    ('min_visible', '最小可见比例', 'float', 0.20, 1.00, 0.40,
     'hough', '圆至少多少比例在画面内才统计'),
    ('chroma_min', '最低色度', 'float', 0.0, 120.0, 23.5,
     'color', '低于此值一律不算物料'),
    ('dch_min', '圈内外色度差', 'float', 0.0, 60.0, 17.2,
     'color', '挡住同质表面上的假圆'),
    ('hstd_max', '色相离散上限', 'float', 2.0, 60.0, 26.0,
     'color', '单位度，越大越宽松'),
    ('sat_blue_min', '蓝/浅蓝分界', 'float', 30.0, 255.0, 130.0,
     'color', '饱和度 S 的分界'),
    ('chroma_black_max', '判黑色度上限', 'float', 10.0, 90.0, 45.0,
     'black', '色度低于此值判为黑（消色差面）'),
    ('black_val_max', '黑料亮度上限', 'float', 20.0, 160.0, 90.0,
     'black', '盘面 V 低于此值才可能是黑料'),
    ('dval_min', '黑料亮度反差', 'float', 0.0, 120.0, 40.0,
     'black', '环外比盘面亮多少才认黑'),
    ('black_ring_min', '黑身环比例阈值', 'float', 0.0, 0.90, 0.20,
     'black', '金属面朝上时靠它认黑'),
    ('disc_frac', '颜色采样盘比例', 'float', 0.30, 0.95, 0.60,
     'ring', '采样盘半径 = 半径 × 此比例'),
    ('ring_in', '外环内径比例', 'float', 1.00, 1.80, 1.12,
     'ring', '外环内径 = 半径 × 此比例'),
    ('ring_out', '外环外径比例', 'float', 1.05, 2.20, 1.38,
     'ring', '外环外径 = 半径 × 此比例'),
    ('max_count', '最多输出件数', 'int', 1.0, 20.0, 6,
     'output', '超过这个数的候选会被丢掉'),
)


class DetectionFeature(Feature):
    name = 'detection'
    label = '识别'
    order = 40
    requires = ()

    def setup(self, app):
        for key, label, kind, lo, hi, default, group, note in PARAM_TABLE:
            app.param(key, label=label, kind=kind, lo=lo, hi=hi,
                      default=default, group=group, note=note,
                      get=self._getter(key, kind))

        app.route('GET', 'state', self.h_state)
        app.route('GET', 'probe', self.h_probe)
        app.route('GET', 'preview', self.h_preview)

        app.action('probe', '重新检测',
                   '用最近一帧重跑一遍全候选扫描，列出每个圆为什么被留下/丢掉。')
        app.action('preview', '阈值预览',
                   '把当前阈值切出来的画面压暗显示，直接看漏选和串色。')

    # ── 参数读取（ROS 参数层）──────────────────────────────────────
    def _getter(self, key, kind):
        def get():
            node = self.node()
            if node is None:
                return None
            try:
                raw = node.get_parameter(key).value
            except Exception:
                return None
            if raw is None:
                return None
            try:
                return int(round(float(raw))) if kind == 'int' else float(raw)
            except (TypeError, ValueError):
                return None
        return get

    # ── 其它 feature 的静态表（颜色表的唯一事实来源在 calibration）───
    def _colors(self):
        try:
            return self.dep('calibration').color_table()
        except Exception:
            return []

    # ── 视图 ───────────────────────────────────────────────────────
    def state(self):
        colors = self._colors()
        order = [c['slug'] for c in colors]
        names = {c['slug']: c['name'] for c in colors}
        node = self.node()
        base = {
            'available': node is not None,
            'kept': 0,
            'expected': EXPECTED,
            'stable': 0,
            'colors': [],
            'colors_name': [],
            'missing': list(order),
            'missing_name': [names[s] for s in order],
            'materials': [],
            'process_ms': 0.0,
            'backend': {'requested': 'cv', 'used': 'cv'},
        }
        if node is None:
            base['reason'] = '视觉节点未连接：识别状态要等节点起来才有。'
            return base
        try:
            status = node.status()
        except Exception as exc:
            raise ApiError('not_ready',
                           '视觉节点在，但识别状态读不出来（%s）。'
                           % type(exc).__name__,
                           '稍后重试；一直这样看 journalctl -u r1-vision。')
        materials = status.get('materials') or []
        slugs = [m.get('slug') for m in materials if m.get('slug')]
        got = [s for s in order if s in slugs]
        missing = [s for s in order if s not in slugs]
        base.update({
            'kept': len(materials),
            'stable': int(status.get('stable_count', 0) or 0),
            'stable_all': bool(status.get('stable', False)),
            'colors': got,
            'colors_name': [names[s] for s in got],
            'missing': missing,
            'missing_name': [names[s] for s in missing],
            'materials': materials,
            'process_ms': round_num(status.get('process_ms', 0.0), 2),
        })
        return base

    def h_state(self, query):
        return self.state()

    def h_probe(self, query):
        node = self.node()
        if node is None:
            raise ApiError('not_ready', '视觉节点未连接，不能重新检测。',
                           '等 r1-vision 服务起来；看 /api/v3/health 的 attached。')
        try:
            res = node.probe()
        except Exception as exc:
            raise ApiError('internal',
                           '重新检测失败了（%s）。' % type(exc).__name__,
                           '确认相机流正常，稍后再试。')
        if not isinstance(res, dict):
            raise ApiError('internal', '节点返回的检测结果格式不认识。',
                           '稍后再试；持续这样请把 journalctl -u r1-vision 发给维护者。')
        if res.get('ok') is False:
            raise ApiError('not_ready',
                           res.get('error') or '还没有图像帧，无法检测。',
                           '等相机出帧（connection.camera_ok=true）后再试。')
        out = dict(res)
        out.pop('ok', None)
        kept = out.get('kept') or []
        out['kept_count'] = len(kept)
        out['count'] = int(out.get('count', len(kept)) or 0)
        return out

    def h_preview(self, query):
        node = self.node()
        if node is None:
            raise ApiError('not_ready', '视觉节点未连接，预览需要节点在线。',
                           '等 r1-vision 服务起来后重试。')
        color = q_int(query, 'color', 0) or 0
        dim = q_num(query, 'dim', 0.25)
        dim = min(max(float(dim), 0.05), 1.0)
        try:
            jpeg, meta = node.preview(color=color, dim=dim)
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '相机还没出帧，预览不可用。',
                           '看 /api/v3/state 的 connection.camera_ok；等 1-2 秒再试。')
        return ('jpeg', jpeg, dict(meta or {}))

    # ── 静态声明 ───────────────────────────────────────────────────
    def manifest_extra(self):
        return {
            'expected': EXPECTED,
            'param_groups': [{'id': gid, 'label': label}
                             for gid, label in PARAM_GROUPS],
        }

    def warnings(self):
        st = self.state()
        if not st.get('available'):
            return []
        if st['kept'] < EXPECTED:
            missing = st.get('missing_name') or []
            tail = ('，缺：' + '、'.join(missing)) if missing else ''
            return ['只认出 %d/%d 件%s。' % (st['kept'], EXPECTED, tail)]
        return []
