#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""转盘三圆环：检测状态 + 三个圆的几何观测。

识别算法在 ring_detect.py，本模块只读节点的缓存结果并整理成前端要的形状。
"""
from __future__ import annotations

from ..framework import ApiError, Feature, round_num


class RingsFeature(Feature):
    name = 'rings'
    label = '转盘圆环'
    order = 50
    requires = ()

    def setup(self, app):
        app.route('GET', 'state', self.h_state)
        app.route('GET', 'run', self.h_run)
        app.route('GET', 'preview', self.h_preview)
        app.route('GET', 'params', self.h_params)
        app.route('POST', 'reload', self.h_reload)
        app.action('run', '跑一次圆环检测',
                   '对最近一帧强制跑一次三圆环检测（不影响主链路，默认每帧已在跑）。')
        app.action('preview', '看圆环标注图',
                   '返回带三个圆标注的 JPEG 预览。')
        app.action('reload', '重载圆环标定',
                   '重新读取 ~/.config/r1_vision/ring_station.json 并热更新圆环检测器。')

    # ── 视图 ───────────────────────────────────────────────────────
    @staticmethod
    def _empty(detail, available=False, enabled=False):
        return {
            'available': available,
            'enabled': enabled,
            'detected': False,
            'stable': False,
            'detail': detail,
            'rings': [],
        }

    def _observe(self, node):
        """把 RingObs 列表整理成纯 JSON（只读节点缓存，不重新检测）。"""
        last = getattr(node, '_ring_last', None)
        rings = []
        for obs in getattr(last, 'rings', ()) or ():
            rings.append({
                'cx': round_num(getattr(obs, 'center_x', 0.0), 1),
                'cy': round_num(getattr(obs, 'center_y', 0.0), 1),
                'diameter_px': round_num(getattr(obs, 'diameter_px', 0.0), 1),
                'angle_deg': round_num(getattr(obs, 'angle_deg', 0.0), 2),
                'support': int(getattr(obs, 'support', 0) or 0),
                'bands': int(getattr(obs, 'bands', 0) or 0),
            })
        return rings

    def state(self):
        node = self.node()
        if node is None:
            return self._empty('视觉节点未连接：圆环状态要等节点起来才有。')
        try:
            summary = (node.status() or {}).get('rings') or {}
        except Exception:
            return self._empty('读圆环状态失败；看 journalctl -u r1-vision。',
                               available=True)
        if not summary.get('enabled'):
            return self._empty('三圆环检测未启用（rings_enable=false）。',
                               available=True, enabled=False)
        return {
            'available': True,
            'enabled': True,
            'detected': bool(summary.get('detected', False)),
            'stable': bool(summary.get('stable', False)),
            'calibrated': bool(summary.get('calibrated', False)),
            'confidence': round_num(summary.get('confidence', 0.0), 3),
            'yaw_deg': round_num(summary.get('yaw_deg', 0.0), 2),
            'angle_error_deg': round_num(summary.get('angle_error_deg', 0.0), 2),
            'position_error_mm': round_num(summary.get('position_error_mm', 0.0), 2),
            'within_tolerance': bool(summary.get('within_tolerance', False)),
            'process_ms': round_num(summary.get('process_ms', 0.0), 2),
            'scope': summary.get('scope', ''),
            'detail': str(summary.get('detail') or ''),
            'ring_count': int(summary.get('ring_count', 0) or 0),
            'rings': self._observe(node),
        }

    def h_state(self, query):
        return self.state()

    def h_run(self, query):
        node = self.node()
        if node is None:
            raise ApiError('not_ready',
                           '视觉节点未连接：圆环检测需要 r1-vision 在线。',
                           '等 r1-vision 服务起来后重试。')
        try:
            return node.rings_run()
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '还没有图像帧，无法跑圆环检测。',
                           '等相机出帧（connection.camera_ok=true）后再试。')

    def h_params(self, query):
        """三圆环只读参数表（v3 形状）；这些值来自 ROS 参数，不能在线改。"""
        node = self.node()
        if node is None:
            raise ApiError('not_ready',
                           '视觉节点未连接：圆环参数需要 r1-vision 在线。',
                           '等 r1-vision 服务起来后重试。')
        try:
            return {'params': node.rings_params()}
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '三圆环参数不可用。',
                           '看 journalctl -u r1-vision 里三圆环初始化那几行。')

    def h_preview(self, query):
        node = self.node()
        if node is None:
            raise ApiError('not_ready',
                           '视觉节点未连接：圆环预览需要 r1-vision 在线。',
                           '等 r1-vision 服务起来后重试。')
        try:
            jpeg, meta = node.rings_preview()
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '相机还没出帧，预览不可用。',
                           '看 /api/v3/state 的 connection.camera_ok；等 1-2 秒再试。')
        return ('jpeg', jpeg, dict(meta or {}))

    def h_reload(self, query):
        node = self.node()
        if node is None:
            raise ApiError('not_ready',
                           '视觉节点未连接：重载圆环标定需要 r1-vision 在线。',
                           '等 r1-vision 服务起来后重试。')
        path = str((query or {}).get('path') or '').strip()
        try:
            return node.rings_reload(path)
        except Exception as exc:
            raise ApiError('bad_param',
                           '重载圆环标定失败：%s' % exc,
                           '检查 ~/.config/r1_vision/ring_station.json 格式或路径。')

    # ── 静态声明 ───────────────────────────────────────────────────
    def manifest_extra(self):
        return {'single_frame': True}
