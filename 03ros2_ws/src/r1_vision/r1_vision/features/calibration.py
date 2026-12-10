#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""颜色标定：采样 / 学习 / 一键 / 框选 / 应用 / 复位 / 撤销。

算法与持久化都在 color_calib.py / vision_node.py 里，本模块只做三件事：
  1. 把节点的标定结果整理成前端要的形状（bands / per_color / need）；
  2. 把 HTTP 参数校验好再转给节点方法；
  3. 失败时给中文原因和下一步建议。
"""
from __future__ import annotations

from ..framework import (ApiError, Feature, fmt_ago, q_get, q_int, q_num,
                        round_num)

#: 六色物料表（gid = 颜色 id，band = 色带组）——前端颜色选择器直接用。
COLORS = (
    {'id': 1, 'slug': 'red', 'name': '红', 'band': 1},
    {'id': 2, 'slug': 'yellow', 'name': '黄', 'band': 2},
    {'id': 3, 'slug': 'blue', 'name': '蓝', 'band': 3},
    {'id': 4, 'slug': 'green', 'name': '绿', 'band': 4},
    {'id': 5, 'slug': 'black', 'name': '黑', 'band': 0},
    {'id': 6, 'slug': 'light_blue', 'name': '浅蓝', 'band': 3},
)

COLOR_BY_SLUG = {c['slug']: c for c in COLORS}

#: 色带分组（同一个色带里的颜色互相借阈值，例如蓝和浅蓝同属青色带）。
BAND_NAMES = {
    1: ('red', '红'),
    2: ('yellow', '黄'),
    3: ('cyan', '青（蓝/浅蓝）'),
    4: ('green', '绿'),
}

CALIB_ACTIONS = ('sample', 'auto', 'learn', 'apply', 'reset', 'undo',
                 'clear', 'rect', 'rect_undo')


class CalibrationFeature(Feature):
    name = 'calibration'
    label = '颜色标定'
    order = 30
    requires = ()
    aliases = ('calib',)

    def setup(self, app):
        app.route('GET', 'state', self.h_state)
        app.route('GET', 'info', self.h_state)
        app.route('GET', 'sample', self.h_sample)
        app.route('GET', 'auto', self.h_auto)
        app.route('GET', 'learn', self._mk_action('learn'))
        app.route('GET', 'apply', self._mk_action('apply'))
        app.route('GET', 'reset', self._mk_action('reset'))
        app.route('GET', 'undo', self.h_undo)
        app.route('GET', 'clear', self._mk_action('clear'))
        app.route('GET', 'rect', self.h_rect)
        app.route('GET', 'rect_undo', self._mk_action('rect_undo'))

        app.action('sample', '采集样例',
                   '把某一件料摆到画面里点一下；同色采 3 条更准。')
        app.action('auto', '一键六色标定',
                   '把六件料摆到台面中央，点一下自动认全并学阈值（不会直接应用）。')
        app.action('learn', '学习阈值',
                   '用已采集的样例算颜色阈值；样例不够会提示先采集。')
        app.action('apply', '应用标定',
                   '把学到的阈值固化生效；不满意可以「复位标定」回默认。')
        app.action('reset', '复位标定',
                   '丢掉学到的阈值和样例，回到 ROS 参数里的默认值。')
        app.action('undo', '撤销一条样例',
                   '采错颜色时用；不带 color 就撤销最后一条。')
        app.action('clear', '清空样例',
                   '把所有颜色样例清掉（已应用阈值不动）。')
        app.action('rect', '框选学习',
                   '某色认不出时把那一件框住，用框内像素补课。')
        app.action('rect_undo', '撤销框选',
                   '撤掉最近一次框选学习。')

    # ── 视图 ───────────────────────────────────────────────────────
    @staticmethod
    def _empty(reason, need=None):
        return {
            'available': False,
            'reason': reason,
            'applied': False,
            'applied_at': 0.0,
            'applied_ago': '',
            'learned': False,
            'thresholds': {},
            'in_use': {},
            'bands': [],
            'per_color': {},
            'sample_total': 0,
            'bg_samples': 0,
            'bg_chroma': None,
            'need': need or {'per_color': 3, 'bg': 5},
            'warnings': [],
        }

    def _bands(self, hue_bands, per_color):
        out = []
        for row in hue_bands or []:
            try:
                gid, lo, hi = int(row[0]), float(row[1]), float(row[2])
            except (TypeError, ValueError, IndexError):
                continue
            slug, name = BAND_NAMES.get(gid, ('band%d' % gid, '第 %d 色带' % gid))
            members = [c['slug'] for c in COLORS if c['band'] == gid]
            samples = 0
            for slug_m in members:
                got = per_color.get(slug_m) or {}
                try:
                    samples += int(got.get('n', 0) or 0)
                except (TypeError, ValueError):
                    pass
            out.append({
                'gid': gid,
                'slug': slug,
                'name': name,
                'lo': round_num(lo, 2),
                'hi': round_num(hi, 2),
                'members': members,
                'samples': samples,
            })
        return out

    def state(self):
        node = self.node()
        if node is None:
            return self._empty('视觉节点未连接：颜色标定需要节点在线。')
        getter = getattr(node, 'calib_info', None)
        if not callable(getter):
            return self._empty('这个版本的节点不支持标定接口。')
        try:
            info = getter()
        except Exception as exc:
            return self._empty('读标定信息失败（%s）；'
                               '看 journalctl -u r1-vision 有没有异常。'
                               % type(exc).__name__)
        if isinstance(info, dict) and info.get('ok') is False:
            return self._empty(str(info.get('error') or '节点报告标定不可用。'))
        if not isinstance(info, dict):
            return self._empty('节点返回的标定信息格式不认识。')

        per_color = info.get('per_color') or {}
        sample_total = 0
        for got in per_color.values():
            try:
                sample_total += int((got or {}).get('n', 0) or 0)
            except (TypeError, ValueError):
                pass
        bands = self._bands(info.get('hue_bands'), per_color)
        applied_at = float(info.get('applied_at') or 0.0)
        need = info.get('need') or {}
        return {
            'available': True,
            'path': info.get('path', ''),
            'has_file': bool(info.get('has_file', False)),
            'applied': applied_at > 0,
            'applied_at': round_num(applied_at, 3),
            'applied_ago': fmt_ago(applied_at),
            'learned': bool(info.get('learned', False)),
            'bands_learned': bool(info.get('bands_learned', False)),
            'thresholds': info.get('thresholds') or {},
            'in_use': info.get('in_use') or {},
            'bands': bands,
            'per_color': per_color,
            'sample_total': sample_total,
            'bg_samples': int(info.get('bg_samples', 0) or 0),
            'bg_chroma': info.get('bg_chroma'),
            'need': {
                'per_color': int(need.get('per_color', 3) or 3),
                'bg': int(need.get('bg', 5) or 5),
            },
            'warnings': list(info.get('warnings') or []),
        }

    def h_state(self, query):
        return self.state()

    def color_table(self):
        """六色静态表（detection / 前端要颜色表时都从这里取，单一事实来源）。"""
        return [dict(c) for c in COLORS]

    # ── 动作执行 ───────────────────────────────────────────────────
    def _run(self, method, **kwargs):
        res = self.app.link_call('calib', method, **kwargs)
        if not res.get('ok'):
            raise ApiError('not_ready',
                           res.get('error') or '标定动作没执行：视觉节点未连接。',
                           '等 1-2 秒重试；一直这样就看 /api/v3/health 的 attached。')
        inner = res.get('calib')
        if not isinstance(inner, dict):
            return {'result': inner}
        if inner.get('ok') is False:
            raise ApiError('calib_failed',
                           inner.get('error') or '标定没有通过。',
                           inner.get('reason') or '把六件料摆正、在画面里露全，再试一次。',
                           {'result': inner})
        return inner

    def _need_color(self, query):
        color = q_get(query, 'color')
        if color is None:
            raise ApiError('bad_param',
                           '缺少 color 参数（红/黄/蓝/绿/黑/浅蓝，或 red 这类英文名）。',
                           '例如 /api/v3/calib/sample?color=red。')
        return color

    def _mk_action(self, method):
        """不带参数（或只带 color）的标定动作 → handler。"""
        def handler(query):
            return self._run(method)
        return handler

    def h_sample(self, query):
        color = self._need_color(query)
        cx = q_num(query, 'cx')
        cy = q_num(query, 'cy')
        return self._run('sample', color=color, cx=cx, cy=cy)

    def h_auto(self, query):
        apply_ = q_int(query, 'apply', 0) or 0
        frame = q_get(query, 'frame')
        return self._run('auto', apply=1 if apply_ else 0, frame=frame)

    def h_undo(self, query):
        return self._run('undo', color=q_get(query, 'color'))

    def h_rect(self, query):
        color = self._need_color(query)
        box = {}
        for key in ('x0', 'y0', 'x1', 'y1'):
            value = q_num(query, key)
            if value is None:
                raise ApiError('bad_param',
                               '框选学习缺少 %s（像素坐标）。' % key,
                               '四个角都要给：x0,y0,x1,y1。')
            box[key] = value
        apply_ = q_int(query, 'apply', 1)
        force = q_int(query, 'force', 0)
        return self._run('rect', color=color, apply=1 if apply_ is None else apply_,
                         force=1 if force else 0, **box)

    # ── 静态声明给前端 ─────────────────────────────────────────────
    def manifest_extra(self):
        band_groups = [{'gid': gid, 'slug': slug, 'name': name}
                       for gid, (slug, name) in sorted(BAND_NAMES.items())]
        return {
            'colors': [dict(c) for c in COLORS],
            'band_groups': band_groups,
        }

    # ── 提醒 ───────────────────────────────────────────────────────
    def warnings(self):
        st = self.state()
        if not st.get('available'):
            return []
        out = []
        if not st.get('applied'):
            out.append('颜色标定还没应用：当前用的是 ROS 参数里的默认阈值。')
        for msg in list(st.get('warnings') or [])[:3]:
            out.append('标定提示：%s' % msg)
        return out
