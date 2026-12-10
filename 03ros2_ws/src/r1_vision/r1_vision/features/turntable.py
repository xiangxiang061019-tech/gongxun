#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""转盘检测（移植参考工程 turntable_detector：粗定位 Hough + 径向鲁棒拟合）。

算法本体在 turntable_detect.py（纯 cv2/numpy，不 import ROS/串口），本模块只做
v3 传输层：七个路由（state / run / preview / params / set / save / reset）。
现场没有转盘实物时也是「诚实的失败」：detected=false + 中文 detail，不抛异常、
不返回假圆心。

★ 本模块不 import cv2 / 算法模块：一律走节点（vision_node）的算法管理方法，
  这样 tune_server --selftest 在没有相机、没有 cv2 的机器上也能跑。
"""
from __future__ import annotations

from ..framework import ApiError, Feature, q_get, q_num  # noqa: F401

#: 算法名（与 vision_node._algo 的键、/api/v3/<name> 前缀一致）。
ALGO = 'turntable'
CONFIG_PATH = '~/.config/r1_vision/turntable_detector.json'


class TurntableFeature(Feature):
    name = ALGO
    label = '转盘检测'
    order = 55
    requires = ()

    def setup(self, app):
        app.route('GET', 'state', self.h_state)
        app.route('GET', 'run', self.h_run)
        app.route('GET', 'preview', self.h_preview)
        app.route('GET', 'params', self.h_params)
        app.route('GET', 'set', self.h_set)
        app.route('GET', 'save', self.h_save)
        app.route('GET', 'reset', self.h_reset)
        app.action('run', '跑一次转盘检测',
                   '对最近一帧跑一次，返回外圆圆心/半径；没转盘时 detected=false。')
        app.action('preview', '看标注图',
                   '返回带外圆/圆心/物料中心标注的 JPEG 预览。')
        app.action('save', '保存转盘参数',
                   '把当前参数写入 %s。' % CONFIG_PATH)
        app.action('reset', '恢复转盘默认参数',
                   '恢复出厂默认并落盘（现场没有转盘时也安全）。')

    # ── 节点桥 ─────────────────────────────────────────────────────
    def _require_node(self, what='转盘检测'):
        node = self.node()
        if node is None:
            raise ApiError('not_ready',
                           '视觉节点未连接：%s需要 r1-vision 在线。' % what,
                           '等 r1-vision 服务起来（/api/v3/health 的 attached=true）后重试。')
        return node

    @staticmethod
    def _offline(detail='视觉节点未连接：转盘检测要等 r1-vision 起来。'):
        return {
            'available': False, 'enabled': False, 'detected': False,
            'stable': False, 'center': {'x': 0.0, 'y': 0.0}, 'radius_px': 0.0,
            'visible_arc_deg': 0.0, 'fit_rms_px': None, 'confidence': 0.0,
            'process_ms': 0.0, 'tracking_mode': 'idle', 'detail': detail,
            'material_centers': [],
        }

    def _state(self):
        node = self.node()
        if node is None:
            return self._offline()
        try:
            return node.algorithm_status(ALGO)
        except Exception as exc:                        # noqa: BLE001
            return self._offline('读转盘状态失败（%s）；看 journalctl -u r1-vision。'
                                 % type(exc).__name__)

    # ── 路由 ───────────────────────────────────────────────────────
    def state(self):
        return self._state()

    def h_state(self, query):
        return self._state()

    def h_run(self, query):
        node = self._require_node()
        try:
            return node.algorithm_run(ALGO)
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '还没有图像帧，无法跑转盘检测。',
                           '等相机出帧（connection.camera_ok=true）后再试。')

    def h_preview(self, query):
        node = self._require_node('转盘预览')
        try:
            jpeg, meta = node.algorithm_preview(ALGO)
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '相机还没出帧，预览不可用。',
                           '看 /api/v3/state 的 connection.camera_ok；等 1-2 秒再试。')
        return ('jpeg', jpeg, dict(meta or {}))

    def h_params(self, query):
        node = self._require_node('转盘参数')
        try:
            return {'params': node.algorithm_params(ALGO)}
        except RuntimeError as exc:
            raise ApiError('not_ready', str(exc) or '转盘参数不可用。',
                           '看 journalctl -u r1-vision 里「转盘检测模块加载失败」那一行。')

    def h_set(self, query):
        key = q_get(query, 'key')
        value = q_get(query, 'value')
        if not key:
            raise ApiError('bad_param', '缺少参数 key。',
                           '用法：/api/v3/turntable/set?key=coarse_search.image_scale&value=0.4')
        if value is None or str(value).strip() == '':
            raise ApiError('bad_param', '缺少参数 value。',
                           '同一个 URL 里带上 &value=数值，例如 value=0.4')
        node = self._require_node('转盘参数')
        try:
            return node.algorithm_set(ALGO, str(key), value)
        except KeyError:
            raise ApiError('bad_param', '转盘没有参数 %s。' % key,
                           '先 GET /api/v3/turntable/params 看可用 key。')
        except ValueError as exc:
            raise ApiError('bad_param', str(exc) or '参数值不合法。',
                           '参数要传有限数值；越界会夹到范围内。')

    def h_save(self, query):
        node = self._require_node('保存转盘参数')
        return node.algorithm_save(ALGO)

    def h_reset(self, query):
        node = self._require_node('恢复转盘默认参数')
        return node.algorithm_reset(ALGO)

    # ── 静态声明 ───────────────────────────────────────────────────
    def manifest_extra(self):
        return {
            'algorithm': ALGO,
            'config_path': CONFIG_PATH,
            'single_frame': True,
        }
