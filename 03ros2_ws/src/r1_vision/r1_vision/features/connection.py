#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""连接状态：板端节点是否在线、相机流帧率/耗时、最近一帧多新。

这个模块只读 vision_node 的只读接口（status()），不参与识别。
"""
from __future__ import annotations

from ..framework import ApiError, Feature, round_num, fmt_ago


class ConnectionFeature(Feature):
    name = 'connection'
    label = '连接'
    order = 10
    requires = ()

    def setup(self, app):
        # 单段取用（调试 / 上位机只想要连接状态时不必拉全量 /state）
        app.route('GET', 'status', self.h_status)
        app.route('GET', 'state', self.h_status)
        app.action('status', '刷新连接状态',
                   '重新读一次板端节点状态；连不上时先看 r1-camera / r1-vision 服务。')

    # ── 视图 ───────────────────────────────────────────────────────
    def _age(self, status):
        try:
            return float(status.get('last_frame_age_s', 999.0))
        except (TypeError, ValueError):
            return 999.0

    def state(self):
        node = self.node()
        if node is None:
            return {
                'online': False,
                'reason': '视觉节点未连接：r1-vision 服务可能没起来，或还在启动中。',
                'topic': '',
                'fps': 0.0,
                'process_ms': 0.0,
                'frames': {'in': 0, 'done': 0, 'skipped': 0, 'decode_fail': 0},
                'last_frame_age_s': 999.0,
                'process_hz': 0.0,
                'scale': 0.0,
                'camera_ok': False,
                'override_count': len(self.app.overrides()),
                'ring': {'enabled': False, 'ok': False, 'detail': '节点未连接'},
            }
        try:
            status = node.status()
        except Exception as exc:  # 节点在但状态读不出来，如实说
            raise ApiError('not_ready',
                           '视觉节点在，但状态读不出来：%s' % type(exc).__name__,
                           '稍后重试；一直这样就看 journalctl -u r1-vision。')
        age = self._age(status)
        rings = status.get('rings') or {}
        cfg = status.get('cfg') or {}
        return {
            'online': True,
            'topic': status.get('image_topic', ''),
            'fps': round_num(status.get('fps', 0.0), 2),
            'process_ms': round_num(status.get('process_ms', 0.0), 2),
            'frames': {
                'in': int(status.get('frames_in', 0)),
                'done': int(status.get('frames_done', 0)),
                'skipped': int(status.get('frames_skipped', 0)),
                'decode_fail': int(status.get('decode_fail', 0)),
            },
            'last_frame_age_s': round_num(age, 2),
            'process_hz': round_num(getattr(node, 'process_hz', 0.0) or 0.0, 2),
            'scale': round_num(cfg.get('scale', 0.0), 3),
            'camera_ok': age < 1.0,
            'override_count': len(self.app.overrides()),
            'ring': {
                'enabled': bool(rings.get('enabled', False)),
                'ok': bool(rings.get('detected', False)),
                'detail': str(rings.get('detail') or ''),
            },
        }

    def _view(self):
        return self.state()

    def h_status(self, query):
        return self._view()

    # ── 提醒 ───────────────────────────────────────────────────────
    def warnings(self):
        out = []
        st = self.state()
        if not st.get('online'):
            out.append('板端节点未连接：标定、预览、参数都需要节点在线。')
            return out
        age = float(st.get('last_frame_age_s') or 999.0)
        if age > 1.0:
            out.append('相机 %.0f 秒没来新帧（r1-camera 服务正常吗？）' % age)
        n = int(st.get('override_count') or 0)
        if n:
            out.append('有 %d 个参数是在线临时改的（重启后回到标定值/默认值），'
                       '确认满意后请用「颜色标定 → 应用」或重启固化。' % n)
        return out
