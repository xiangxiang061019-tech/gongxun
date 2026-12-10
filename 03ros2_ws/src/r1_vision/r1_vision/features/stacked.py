#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""叠放位对位（移植参考工程 stacked_ring_detector：中环 + 上下基准线）。

算法本体在 stacked_detect.py（纯 cv2/numpy，不 import ROS/串口），本模块只做
v3 传输层：七个标准路由 + 额外的 calibrate（现场标定中环/基准线用）。

★ 叠放位算法是有状态的、要连续帧才 stable：单帧 /run 返回 stable=false
  属于「诚实的单帧结果」，不要为了好看去伪造。连续跑由节点在
  stacked_enable=true 时按 every 累积。
★ 依赖圆环工位标定（~/.config/r1_vision/ring_station.json）；现场没标定时
  detected=false + 中文 detail，不崩不假成功。
"""
from __future__ import annotations

from ..framework import ApiError, Feature, q_get, q_int  # noqa: F401

ALGO = 'stacked'
CONFIG_PATH = '~/.config/r1_vision/stacked_ring_detector.json'


class StackedFeature(Feature):
    name = ALGO
    label = '叠放位对位'
    order = 56
    requires = ()

    def setup(self, app):
        app.route('GET', 'state', self.h_state)
        app.route('GET', 'run', self.h_run)
        app.route('GET', 'preview', self.h_preview)
        app.route('GET', 'params', self.h_params)
        app.route('GET', 'set', self.h_set)
        app.route('GET', 'save', self.h_save)
        app.route('GET', 'reset', self.h_reset)
        app.route('GET', 'calibrate', self.h_calibrate)
        app.action('run', '跑一次叠放位检测',
                   '对最近一帧跑一次；单帧不会 stable，连续结果要看 enable+every。')
        app.action('preview', '看标注图',
                   '返回带中环/外环/上下基准线的 JPEG 预览。')
        app.action('calibrate', '标定叠放位',
                   '自动找中环与上下基准线（需先标好三圆环工位）。')
        app.action('save', '保存叠放位参数',
                   '把当前参数写入 %s。' % CONFIG_PATH)
        app.action('reset', '恢复叠放位默认参数',
                   '恢复出厂默认并落盘。')

    # ── 节点桥 ─────────────────────────────────────────────────────
    def _require_node(self, what='叠放位检测'):
        node = self.node()
        if node is None:
            raise ApiError('not_ready',
                           '视觉节点未连接：%s需要 r1-vision 在线。' % what,
                           '等 r1-vision 服务起来（/api/v3/health 的 attached=true）后重试。')
        return node

    @staticmethod
    def _offline(detail='视觉节点未连接：叠放位检测要等 r1-vision 起来。'):
        return {
            'available': False, 'enabled': False, 'detected': False,
            'stable': False,
            'middle': {'cx': 0.0, 'cy': 0.0, 'rx': 0.0, 'ry': 0.0,
                       'angle_deg': 0.0},
            'outer': {'cx': 0.0, 'cy': 0.0, 'rx': 0.0, 'ry': 0.0,
                      'angle_deg': 0.0},
            'lines': [], 'present_angle_deg': 0.0, 'search_calibrated': False,
            'confidence': 0.0, 'within_tolerance': False, 'process_ms': 0.0,
            'detail': detail,
        }

    def _state(self):
        node = self.node()
        if node is None:
            return self._offline()
        try:
            return node.algorithm_status(ALGO)
        except Exception as exc:                        # noqa: BLE001
            return self._offline('读叠放位状态失败（%s）；看 journalctl -u r1-vision。'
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
                           str(exc) or '还没有图像帧，无法跑叠放位检测。',
                           '等相机出帧（connection.camera_ok=true）后再试。')

    def h_preview(self, query):
        node = self._require_node('叠放位预览')
        try:
            jpeg, meta = node.algorithm_preview(ALGO)
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '相机还没出帧，预览不可用。',
                           '看 /api/v3/state 的 connection.camera_ok；等 1-2 秒再试。')
        return ('jpeg', jpeg, dict(meta or {}))

    def h_params(self, query):
        node = self._require_node('叠放位参数')
        try:
            return {'params': node.algorithm_params(ALGO)}
        except RuntimeError as exc:
            raise ApiError('not_ready', str(exc) or '叠放位参数不可用。',
                           '看 journalctl -u r1-vision 里「叠放位模块加载失败」那一行。')

    def h_set(self, query):
        key = q_get(query, 'key')
        value = q_get(query, 'value')
        if not key:
            raise ApiError('bad_param', '缺少参数 key。',
                           '用法：/api/v3/stacked/set?key=middle_circle.search_half_width_px&value=170')
        if value is None or str(value).strip() == '':
            raise ApiError('bad_param', '缺少参数 value。',
                           '同一个 URL 里带上 &value=数值，例如 value=170')
        node = self._require_node('叠放位参数')
        try:
            return node.algorithm_set(ALGO, str(key), value)
        except KeyError:
            raise ApiError('bad_param', '叠放位没有参数 %s。' % key,
                           '先 GET /api/v3/stacked/params 看可用 key。')
        except ValueError as exc:
            raise ApiError('bad_param', str(exc) or '参数值不合法。',
                           '参数要传有限数值；越界会夹到范围内。')

    def h_save(self, query):
        node = self._require_node('保存叠放位参数')
        return node.algorithm_save(ALGO)

    def h_reset(self, query):
        node = self._require_node('恢复叠放位默认参数')
        return node.algorithm_reset(ALGO)

    def h_calibrate(self, query):
        frames = q_int(query, 'frames', 8) or 8
        frames = min(max(int(frames), 1), 20)
        node = self._require_node('标定叠放位')
        try:
            return node.algorithm_calibrate(ALGO, frames=frames)
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '还没有图像帧，无法标定叠放位。',
                           '等相机出帧后再点「标定叠放位」；先确认三圆环工位已标定。')

    # ── 静态声明 ───────────────────────────────────────────────────
    def manifest_extra(self):
        return {
            'algorithm': ALGO,
            'config_path': CONFIG_PATH,
            'single_frame': True,
            'needs_ring_calibration': True,
        }
