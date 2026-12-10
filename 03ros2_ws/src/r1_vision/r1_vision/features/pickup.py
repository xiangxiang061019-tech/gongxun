#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""抓取区（移植参考工程 material_pickup_detector 的「唯一归属 + 运动判定」）。

★ 颜色识别不重写：直接复用主链路 disk_detect.scan() 的 DiskHit（原图像素）
  与节点 _Tracker 的平滑坐标。本模块只负责：区域（active/left/right/down）
  的标定与校验、唯一归属判定、转盘动/停判定、标注。
★ 现场没摆抓取区时：detected 照实报，calibrated=false + 中文 detail
  「未标定抓取区：颜色可用，但无法判断左/右/下」，绝不伪造归属。
"""
from __future__ import annotations

from ..framework import ApiError, Feature, q_get, q_num

ALGO = 'pickup'
CONFIG_PATH = '~/.config/r1_vision/material_pickup_detector.json'
REGION_NAMES = ('active', 'left', 'right', 'down')


class PickupFeature(Feature):
    name = ALGO
    label = '抓取区'
    order = 57
    requires = ()

    def setup(self, app):
        app.route('GET', 'state', self.h_state)
        app.route('GET', 'run', self.h_run)
        app.route('GET', 'preview', self.h_preview)
        app.route('GET', 'params', self.h_params)
        app.route('GET', 'set', self.h_set)
        app.route('GET', 'save', self.h_save)
        app.route('GET', 'reset', self.h_reset)
        app.route('GET', 'set_region', self.h_set_region)
        app.route('GET', 'clear_regions', self.h_clear_regions)
        app.action('run', '跑一次抓取区检测',
                   '用主链路当前物料结果判归属/转动；没标定区域时只报颜色。')
        app.action('preview', '看标注图',
                   '返回带四个区域框与物料圈标注的 JPEG 预览。')
        app.action('set_region', '标定抓取区',
                   'GET set_region?name=active&x0=&y0=&x1=&y1=（原始像素）。')
        app.action('clear_regions', '清空抓取区',
                   '清掉四个区域，回到「只报颜色、不判左右下」。')
        app.action('save', '保存抓取区参数',
                   '把区域与阈值写入 %s。' % CONFIG_PATH)
        app.action('reset', '恢复抓取区默认参数',
                   '恢复出厂默认（四区清空）并落盘。')

    # ── 节点桥 ─────────────────────────────────────────────────────
    def _require_node(self, what='抓取区检测'):
        node = self.node()
        if node is None:
            raise ApiError('not_ready',
                           '视觉节点未连接：%s需要 r1-vision 在线。' % what,
                           '等 r1-vision 服务起来（/api/v3/health 的 attached=true）后重试。')
        return node

    @staticmethod
    def _offline(detail='视觉节点未连接：抓取区检测要等 r1-vision 起来。'):
        return {
            'available': False, 'enabled': False, 'detected': False,
            'moving': False, 'calibrated': False, 'state': 'OFFLINE',
            'ready': False, 'material_count': 0, 'slot_colors': [0, 0, 0],
            'slot_detail': '', 'regions': [], 'zone_colors': {},
            'materials': [], 'unknown_count': 0, 'process_ms': 0.0,
            'detail': detail,
        }

    def _state(self):
        node = self.node()
        if node is None:
            return self._offline()
        try:
            return node.algorithm_status(ALGO)
        except Exception as exc:                        # noqa: BLE001
            return self._offline('读抓取区状态失败（%s）；看 journalctl -u r1-vision。'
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
                           str(exc) or '还没有图像帧，无法跑抓取区检测。',
                           '等相机出帧（connection.camera_ok=true）后再试。')

    def h_preview(self, query):
        node = self._require_node('抓取区预览')
        try:
            jpeg, meta = node.algorithm_preview(ALGO)
        except RuntimeError as exc:
            raise ApiError('not_ready',
                           str(exc) or '相机还没出帧，预览不可用。',
                           '看 /api/v3/state 的 connection.camera_ok；等 1-2 秒再试。')
        return ('jpeg', jpeg, dict(meta or {}))

    def h_params(self, query):
        node = self._require_node('抓取区参数')
        try:
            return {'params': node.algorithm_params(ALGO)}
        except RuntimeError as exc:
            raise ApiError('not_ready', str(exc) or '抓取区参数不可用。',
                           '看 journalctl -u r1-vision 里「抓取区模块加载失败」那一行。')

    def h_set(self, query):
        key = q_get(query, 'key')
        value = q_get(query, 'value')
        if not key:
            raise ApiError('bad_param', '缺少参数 key。',
                           '用法：/api/v3/pickup/set?key=detection.maximum_material_count&value=3')
        if value is None or str(value).strip() == '':
            raise ApiError('bad_param', '缺少参数 value。',
                           '同一个 URL 里带上 &value=数值，例如 value=3')
        node = self._require_node('抓取区参数')
        try:
            return node.algorithm_set(ALGO, str(key), value)
        except KeyError:
            raise ApiError('bad_param', '抓取区没有参数 %s。' % key,
                           '先 GET /api/v3/pickup/params 看可用 key。')
        except ValueError as exc:
            raise ApiError('bad_param', str(exc) or '参数值不合法。',
                           '参数要传有限数值；越界会夹到范围内。')

    def h_save(self, query):
        node = self._require_node('保存抓取区参数')
        return node.algorithm_save(ALGO)

    def h_reset(self, query):
        node = self._require_node('恢复抓取区默认参数')
        return node.algorithm_reset(ALGO)

    def h_set_region(self, query):
        name = str(q_get(query, 'name', '') or '').strip().lower()
        if name not in REGION_NAMES and name != 'workspace':
            raise ApiError('bad_param',
                           '区域名必须是 active/left/right/down（或 workspace），收到 %r。' % name,
                           '例如 /api/v3/pickup/set_region?name=left&x0=0&y0=0&x1=400&y1=720')
        values = []
        for key in ('x0', 'y0', 'x1', 'y1'):
            raw = q_get(query, key)
            if raw is None or str(raw).strip() == '':
                raise ApiError('bad_param', '缺少坐标 %s。' % key,
                               '四个坐标都要给：x0&y0&x1&y1（原始像素）。')
            try:
                values.append(float(raw))
            except (TypeError, ValueError):
                raise ApiError('bad_param', '坐标 %s 不是数字：%r' % (key, raw),
                               '坐标用原始像素整数，例如 x0=347&y0=26&x1=586&y1=174')
        node = self._require_node('标定抓取区')
        try:
            return node.pickup_set_region(name, *values)
        except KeyError:
            raise ApiError('bad_param', '区域名不认识：%s' % name,
                           '区域名必须是 active/left/right/down。')
        except ValueError as exc:
            raise ApiError('bad_param', str(exc) or '区域不合法。',
                           '检查坐标是否在画面内、三个抓取区是否在 active 内且不重叠。')

    def h_clear_regions(self, query):
        node = self._require_node('清空抓取区')
        return node.pickup_clear_regions()

    # ── 静态声明 ───────────────────────────────────────────────────
    def manifest_extra(self):
        return {
            'algorithm': ALGO,
            'config_path': CONFIG_PATH,
            'single_frame': True,
            'regions': list(REGION_NAMES),
            'uses_main_chain_hits': True,
        }
