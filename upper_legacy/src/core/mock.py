# -*- coding: utf-8 -*-
"""板端 v3 的「模拟板端」：数据全部来自真板抓包的快照重放。

用途：没有板子、或板子还没升级到 v3 时，上位机也能完整跑起来
（`python src\\unified_upper.py --mock`，或在界面上勾「模拟板端」再连）。

设计
----
* `mock_data.json` 是真板 `/api/v3/manifest` + `/api/v3/state` + 常见动作回包的
  原样快照（由 `_board\\tmp\\build_mock_data.py` 抓取生成），所以模拟出来的
  参数表、色带、认色结果、候选明细都和真板**逐字一致**；
* 只把「会随时间变的字段」做动态：帧号、fps、单帧耗时、最后一帧多久以前、
  「标定已应用多久以前」；
* 动作（改参数/采样/学习/应用/一键标定/框选/扫候选）会同时改这份快照，
  所以点完动作再刷新，看到的数字是真的变了，而不是假成功；
* 页面协议完全一致：本类方法签名 = `core.link.V3Client`，错误也抛 `ApiError`。
"""
from __future__ import annotations

import copy
import json
import math
import os
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_PATH = os.path.join(HERE, 'mock_data.json')
PREVIEW_PATH = os.path.join(HERE, 'mock_preview.jpg')

PROTOCOL = 3

_bundle: dict = {}
_manifest: dict = {}
_state0: dict = {}
_actions: dict = {}


def _load():
    global _bundle, _manifest, _state0, _actions
    try:
        with open(DATA_PATH, encoding='utf-8') as f:
            _bundle = json.load(f)
    except Exception:
        _bundle = {}
    _manifest = _bundle.get('manifest') or {}
    _state0 = _bundle.get('state') or {}
    _actions = _bundle.get('actions') or {}


_load()

_FALLBACK_MANIFEST = {
    'app': 'r1-vision', 'version': '3.0.0', 'protocol': PROTOCOL,
    'features': [], 'actions': [], 'errors': [], 'colors': [],
    'band_groups': [], 'expected': 6, 'param_groups': [], 'steps': [],
}
_FALLBACK_STATE = {
    'features': [], 'warnings': [],
    'data': {'connection': {'online': False, 'fps': 0.0, 'process_ms': 0.0,
                            'frames': {}, 'last_frame_age_s': 999.0,
                            'override_count': 0, 'ring': {}},
             'params': [], 'calibration': {}, 'detection': {},
             'rings': {}, 'workflow': {}},
    'flow': {},
}


def _ago(sec: float) -> str:
    sec = max(0, int(sec))
    if sec < 60:
        return '%d 秒前' % sec
    if sec < 3600:
        return '%d 分钟前' % (sec // 60)
    return '%.1f 小时前' % (sec / 3600.0)


class MockBoard:
    """一块跑着 r1_vision v3 的假板子（数据来自真板快照）。"""

    def __init__(self):
        self.t0 = time.time()
        self._state = copy.deepcopy(_state0 or _FALLBACK_STATE)
        self._manifest_doc = copy.deepcopy(_manifest or _FALLBACK_MANIFEST)
        self._actions = copy.deepcopy(_actions)
        self._applied_at = float(
            ((self._data().get('calibration') or {}).get('applied_at') or 0.0))
        self._log = []
        self._overrides: dict = {}

    # ── 内核端点 ────────────────────────────────────────────────────────────
    def health(self):
        return {'ok': True, 'app': self._manifest_doc.get('app') or 'r1-vision',
                'v': self._manifest_doc.get('version') or '3.0.0',
                'ts': time.time(), 'protocol': PROTOCOL, 'attached': True}

    def manifest(self):  # 与 V3Client 同名
        return copy.deepcopy(self._manifest_doc)

    def state(self, timeout=None):
        st = copy.deepcopy(self._state)
        data = st.setdefault('data', {})
        conn = data.setdefault('connection', {})
        el = time.time() - self.t0
        frames = conn.setdefault('frames', {})
        base = int(frames.get('in') or 0)
        cur = base + int(el * 29.6)
        frames.update({'in': cur, 'done': cur, 'skipped': 0, 'decode_fail': 0})
        conn['fps'] = round(29.5 + 0.45 * math.sin(el / 2.3), 2)
        conn['process_ms'] = round(17.2 + 0.55 * math.sin(el / 1.7), 2)
        conn['last_frame_age_s'] = round(0.02 + 0.02 * abs(math.sin(el)), 3)
        conn['online'] = True

        cal = data.setdefault('calibration', {})
        if cal.get('applied') and self._applied_at:
            cal['applied_ago'] = _ago(time.time() - self._applied_at)
        return st

    # ── 动作 ────────────────────────────────────────────────────────────────
    def action(self, feature, name, **query):
        key = '%s_%s' % (feature, name)
        if feature == 'params':
            return self._params_action(name, query)
        if feature == 'calibration':
            return self._calib_action(name, query)
        if feature == 'detection' and name == 'probe':
            return self._recorded('probe', error_key='probe')
        if feature == 'workflow':
            return copy.deepcopy(self._state.get('flow') or {})
        if feature == 'rings':
            return copy.deepcopy((self._data().get('rings') or {}))
        raise self._err('bad_path', '模拟板端没有接口 /api/v3/%s/%s' % (feature, name),
                        '先 GET /api/v3/manifest 看板端有哪些 feature 与动作。')

    def preview(self, color=0, dim=0.25):
        try:
            with open(PREVIEW_PATH, 'rb') as f:
                raw = f.read()
        except Exception:
            raw = b''
        detection = self._data().get('detection') or {}
        meta = {
            'color': int(color), 'dim': float(dim),
            'kept': detection.get('kept', 0),
            'source': 'mock（真板抓图）',
            'at': round(time.time() - self.t0, 2),
        }
        return raw, meta

    # ── 参数动作 ────────────────────────────────────────────────────────────
    def _params_action(self, name, query):
        params = self._data().setdefault('params', [])
        index = {p.get('key'): p for p in params if isinstance(p, dict)}
        conn = self._data().setdefault('connection', {})
        if name == 'set':
            changed = {}
            rejected = {}
            for key, value in query.items():
                item = index.get(str(key))
                if item is None:
                    rejected[str(key)] = '未知参数'
                    continue
                old = item.get('value')
                new = self._coerce(item, value)
                item['source'] = 'override'
                item['shadowed'] = old if item.get('default') == old else item.get('shadowed')
                item['value'] = new
                changed[str(key)] = [old, new]
            conn['override_count'] = sum(
                1 for p in params if p.get('source') == 'override')
            if not changed:
                raise self._err('bad_param',
                                '没有可识别的参数：%s' % '、'.join(rejected),
                                '检查参数名和取值范围；未知参数名会被拒绝。')
            return {'ok': True, 'changed': changed, 'reset_tracking': True,
                    'rejected': rejected, 'source': 'mock'}
        if name == 'discard':
            keys = query.get('key')
            if isinstance(keys, str):
                keys = [keys]
            keys = [str(k) for k in (keys or [])]
            discarded = []
            for key in keys:
                item = index.get(key)
                if item is None:
                    continue
                item['value'] = item.get('default')
                item['source'] = 'ros'
                item['shadowed'] = None
                discarded.append(key)
            conn['override_count'] = sum(
                1 for p in params if p.get('source') == 'override')
            if not discarded:
                raise self._err('bad_param', '没有这个参数：%s' % '、'.join(keys),
                                '刷新参数表再试。')
            return {'ok': True, 'discarded': discarded, 'source': 'mock'}
        if name == 'reset':
            for item in params:
                item['value'] = item.get('default')
                item['source'] = 'ros'
                item['shadowed'] = None
            conn['override_count'] = 0
            return {'ok': True, 'reset': True, 'source': 'mock'}
        if name == 'history':
            hist = self._recorded('params_history').get('history') or []
            return {'history': hist, 'limit': 40, 'source': 'mock'}
        raise self._err('bad_path', '参数模块没有动作 %s' % name,
                        '可用动作见 /api/v3/manifest。')

    @staticmethod
    def _coerce(item, value):
        kind = item.get('kind')
        try:
            if kind == 'int':
                return int(float(value))
            return float(value)
        except Exception:
            return value

    # ── 标定动作 ────────────────────────────────────────────────────────────
    def _calib_action(self, name, query):
        cal = self._data().setdefault('calibration', {})
        if name == 'auto':
            apply_flag = str(query.get('apply', '0')).lower() in ('1', 'true', 'yes')
            data = copy.deepcopy(
                (self._actions.get('calib_auto_dry') or {}).get('data') or {})
            data['apply'] = apply_flag
            if apply_flag:
                self._mark_applied()
                data['applied'] = True
                data['kept_after'] = (cal.get('in_use') and
                                      (self._data().get('detection') or {}).get('kept')) or 6
                data['detail'] = '模拟：一键六色标定已应用（数据取自真板快照）'
            data['source'] = 'mock'
            return data
        if name == 'sample':
            color = str(query.get('color') or query.get('slug') or 'red')
            data = copy.deepcopy(
                (self._actions.get('calib_sample') or {}).get('data') or {})
            per = cal.setdefault('per_color', {})
            item = per.get(color)
            if isinstance(item, dict):
                item['n'] = int(item.get('n') or 0) + 1
            else:
                per[color] = (int(item or 0) + 1)
            cal['sample_total'] = int(cal.get('sample_total') or 0) + 1
            data['color'] = color
            data['n'] = (per.get(color) or {}).get('n') if isinstance(
                per.get(color), dict) else per.get(color)
            data['bg_n'] = int(cal.get('bg_samples') or 0) + 1
            data.setdefault('warnings', [])
            data['source'] = 'mock'
            return data
        if name == 'learn':
            data = copy.deepcopy(
                (self._actions.get('calib_learn') or {}).get('data') or {})
            data['source'] = 'mock'
            return data
        if name == 'apply':
            self._mark_applied()
            data = copy.deepcopy(
                (self._actions.get('calib_learn') or {}).get('data') or {})
            return {'ok': True, 'applied': True, 'keep': 6,
                    'kept_after': (self._data().get('detection') or {}).get('kept', 6),
                    'diff': data.get('diff') or {}, 'warnings': [],
                    'source': 'mock'}
        if name == 'undo':
            return {'ok': True, 'undo': True, 'source': 'mock'}
        if name == 'clear':
            cal['sample_total'] = 0
            cal['bg_samples'] = 0
            for item in (cal.get('per_color') or {}).values():
                if isinstance(item, dict):
                    item['n'] = 0
                else:
                    pass
            return {'ok': True, 'cleared': True, 'source': 'mock'}
        if name == 'reset':
            cal['applied'] = False
            cal['applied_ago'] = ''
            self._applied_at = 0.0
            return {'ok': True, 'applied': False, 'source': 'mock'}
        if name == 'rect':
            apply_flag = str(query.get('apply', '0')).lower() in ('1', 'true', 'yes')
            data = copy.deepcopy(
                (self._actions.get('calib_rect_dry') or {}).get('data') or {})
            data['apply'] = apply_flag
            if apply_flag:
                data['applied'] = False
                data['no_change'] = True
                data['source'] = 'mock'
            else:
                data['source'] = 'mock'
            return data
        if name == 'rect_undo':
            return {'ok': True, 'undo': True, 'source': 'mock'}
        if name in ('state', 'info'):
            return {'ok': True, 'calibration': copy.deepcopy(cal), 'source': 'mock'}
        raise self._err('bad_path', '标定模块没有动作 %s' % name,
                        '可用动作见 /api/v3/manifest。')

    def _mark_applied(self):
        cal = self._data().setdefault('calibration', {})
        cal['applied'] = True
        cal['learned'] = True
        cal['bands_learned'] = True
        cal['applied_ago'] = '刚刚'
        self._applied_at = time.time()

    # ── 内部 ────────────────────────────────────────────────────────────────
    def _data(self):
        return self._state.setdefault('data', {})

    def _recorded(self, key, error_key=None):
        entry = self._actions.get(key) or {}
        if entry.get('ok'):
            return copy.deepcopy(entry.get('data') or {})
        err = entry.get('error') or {}
        raise self._err(err.get('code') or (error_key or 'bad_path'),
                        err.get('message') or '模拟板端没有这个动作',
                        err.get('action') or '')

    @staticmethod
    def _err(code, message, action=''):
        from core.link import ApiError
        return ApiError(code, message, action)
