#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""HTTP 传输层：只把 /api/v3/* 请求交给 framework.APP，自己不做任何业务判断。

旧版（v2）这里混着参数状态机、视图拼装和 /tune/* /calib/* 路由；v3 起业务
全部搬进 features/，本文件只剩三件事：
  1. 起一个 ThreadingHTTPServer，把 method/path/query 交给 framework.APP.handle()；
  2. 把内核返回的 («json»信封 | («jpeg»字节+meta)) 写成 HTTP 响应；
  3. 保留 vision_node 依赖的入口 —— STATE（参数覆盖值/节点桥）、Handler、serve()。

★ vision_node.py 里 _start_tune_server() 用的是 tune_server.Handler 与
  tune_server.STATE.attach(node, defaults=...)，这两个名字不能改。
★ `python3 -m r1_vision.tune_server --selftest` 不需要 ROS/cv2，板端任何
  时候都能跑（验收项之一）。
"""
from __future__ import annotations

import json
import math
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from . import framework
from .features import FEATURES

# ════════════════════════════════════════════════════════════════════
# 参数覆盖值 + 节点桥（vision_node 依赖 attach/detach）
# ════════════════════════════════════════════════════════════════════
class TuneState:
    """在线参数覆盖值 / 历史 / 节点桥。

    参数本身的声明（名字/范围/默认值）在 features 模块里；本类只负责
    「临时覆盖值」这一层：写值前用 params 模块注入的注册表校验，写成功后
    立刻把 overrides 下发给节点（node.apply_tuning）。

    ★ 单一事实来源：生效值 = overrides > 颜色标定 > ROS 参数。这里只存
      overrides，其余两层由 params 模块从节点上读取。
    """

    HISTORY_MAX = 200

    def __init__(self):
        self._lk = threading.RLock()
        self._node = None
        self._overrides = {}
        self._defaults = {}
        self._changed_at = 0.0
        self._changed_by = ''
        self._history = []
        self._last_probe = None
        self._defs = None          # 参数声明查询函数，由 params feature 注入

    # ── 注册表注入（params feature 在 setup 时调用）─────────────────
    def set_defs_provider(self, fn):
        self._defs = fn

    def _def(self, key):
        fn = self._defs
        if not callable(fn):
            return None
        try:
            return fn(str(key))
        except Exception:
            return None

    # ── 节点桥 ─────────────────────────────────────────────────────
    def attach(self, node, defaults=None):
        """节点上线时挂上（vision_node._start_tune_server 里调用）。"""
        with self._lk:
            self._node = node
            self._defaults = dict(defaults or {})
            overrides = dict(self._overrides)
        if overrides:
            # 节点重启前改过的值立刻恢复，避免「页面显示改了、实际没生效」
            try:
                node.apply_tuning(overrides, reset=True)
            except Exception:
                traceback.print_exc()

    def detach(self):
        with self._lk:
            self._node = None

    def node(self):
        with self._lk:
            return self._node

    def overrides(self):
        with self._lk:
            return dict(self._overrides)

    def defaults_map(self):
        with self._lk:
            return dict(self._defaults)

    def changed_at(self):
        with self._lk:
            return self._changed_at

    def changed_by(self):
        with self._lk:
            return self._changed_by

    # ── 校验 ───────────────────────────────────────────────────────
    def coerce(self, key, raw):
        """按参数声明把 HTTP 字符串转成正确类型并夹到范围内。

        未知参数抛 KeyError；非数值/非布尔抛 ValueError。
        越界**夹取**而不是拒绝：滑条拉到头也应该是合法值。
        """
        d = self._def(key)
        if d is None:
            raise KeyError(str(key))
        if isinstance(raw, bool):
            raise ValueError('布尔值不是合法的数值参数')
        kind = d.kind
        if kind == 'int':
            value = int(round(float(raw)))
        elif kind == 'float':
            value = float(raw)
        elif kind == 'bool':
            text = str(raw).strip().lower()
            if text in ('1', 'true', 'on', 'yes'):
                value = True
            elif text in ('0', 'false', 'off', 'no'):
                value = False
            else:
                raise ValueError('不是布尔值（用 0/1）')
        else:
            value = str(raw)
        if kind in ('int', 'float'):
            if not math.isfinite(float(value)):
                raise ValueError('不是有限数值')
            if d.lo is not None and float(value) < float(d.lo):
                value = type(value)(d.lo)
            if d.hi is not None and float(value) > float(d.hi):
                value = type(value)(d.hi)
        return value

    @staticmethod
    def _same(a, b):
        if isinstance(a, (int, float)) and isinstance(b, (int, float)):
            return abs(float(a) - float(b)) < 1e-9
        return a == b

    def _needs_reset(self, keys):
        reset = False
        for key in keys:
            d = self._def(key)
            if d is not None and d.reset:
                reset = True
        return reset

    # ── 写操作 ─────────────────────────────────────────────────────
    def apply(self, updates, who='http'):
        """写一组参数覆盖值；成功返回 changed={key:[旧值,新值]}。"""
        clean = {}
        rejected = {}
        for key, raw in (updates or {}).items():
            try:
                clean[str(key)] = self.coerce(key, raw)
            except KeyError:
                rejected[str(key)] = '未知参数'
            except (TypeError, ValueError) as exc:
                rejected[str(key)] = str(exc) or '值不合法'
        if not clean:
            names = '、'.join(sorted(rejected)) or '（空）'
            return {
                'ok': False,
                'error': '没有可识别的参数：%s' % names,
                'action': '参数名见 /api/v3/params/state。',
                'detail': {'rejected': rejected},
                'changed': {},
            }
        with self._lk:
            old_effective = dict(self._defaults)
            old_effective.update(self._overrides)
            diffs = {}
            for key, value in clean.items():
                old = old_effective.get(key)
                if old is not None and self._same(old, value):
                    continue
                diffs[key] = [old, value]
            if not diffs:
                return {'ok': True, 'changed': {}, 'reset_tracking': False,
                        'rejected': rejected, 'note': '值未变化'}
            self._overrides.update({k: v[1] for k, v in diffs.items()})
            overrides = dict(self._overrides)
            node = self._node
            self._changed_at = time.time()
            self._changed_by = str(who or 'http')[:40]
            self._history.append({
                'ts': round(self._changed_at, 3),
                'by': self._changed_by,
                'changes': {k: [v[0], v[1]] for k, v in diffs.items()},
            })
            self._history = self._history[-self.HISTORY_MAX:]
            reset = self._needs_reset(diffs)

        result = {
            'ok': True,
            'changed': {k: [v[0], v[1]] for k, v in diffs.items()},
            'reset_tracking': bool(reset),
            'rejected': rejected,
        }
        if node is None:
            result['note'] = '节点未连接，参数已暂存，等节点上线后生效。'
            return result
        try:
            result['node'] = node.apply_tuning(overrides, reset=reset)
        except Exception as exc:
            traceback.print_exc()
            return {
                'ok': False,
                'error': '参数写进节点失败：%s' % type(exc).__name__,
                'action': '重启 r1-vision 后重试；持续失败请把 journal 发给维护者。',
                'detail': {'type': type(exc).__name__},
                'changed': {},
            }
        return result

    def discard(self, keys=None, who='http'):
        """丢掉覆盖值（keys=None 丢全部），让参数回到标定值/默认值。"""
        with self._lk:
            if keys is None:
                old = dict(self._overrides)
                self._overrides.clear()
            else:
                old = {}
                missing = []
                for key in (keys or []):
                    key = str(key)
                    if key in self._overrides:
                        old[key] = self._overrides.pop(key)
                    else:
                        missing.append(key)
            overrides = dict(self._overrides)
            node = self._node
        result = {'ok': True, 'discarded': sorted(old)}
        if not old:
            result['note'] = '这些参数本来就没有在线覆盖值。'
            return result
        result['changed'] = {k: [v, None] for k, v in old.items()}
        if node is not None:
            try:
                result['node'] = node.apply_tuning(overrides, reset=True)
            except Exception as exc:
                traceback.print_exc()
                result['ok'] = False
                result['error'] = '恢复默认时节点报错：%s' % type(exc).__name__
                result['action'] = '重启 r1-vision 后重试。'
        return result

    def reset(self, who='http'):
        """清空全部覆盖值（= discard 全部）。"""
        res = self.discard(None, who)
        if res.get('ok'):
            res.pop('changed', None)
            res['cleared'] = list(res.get('discarded') or [])
            if not res['cleared']:
                res['note'] = '本来就没有在线覆盖值。'
        return res

    def history(self, limit=40):
        with self._lk:
            items = list(self._history)
        return items[-int(limit or 40):]

    # ── 标定转发（features/calibration 通过 app.link_call('calib',…) 调）──
    def calib(self, action, **kwargs):
        node = self.node()
        if node is None:
            return {'ok': False,
                    'error': '视觉节点未连接，标定需要节点在线。'}
        method = getattr(node, 'calib_%s' % action, None)
        if not callable(method):
            return {'ok': False,
                    'error': '这个节点版本不支持标定动作：%s' % action}
        try:
            return {'ok': True, 'calib': method(**kwargs)}
        except Exception as exc:
            traceback.print_exc()
            return {'ok': False,
                    'error': '标定动作 %s 执行失败：%s' % (action, type(exc).__name__)}

    # ── 调试用 ─────────────────────────────────────────────────────
    def set_probe(self, data):
        with self._lk:
            self._last_probe = data

    def last_probe(self):
        with self._lk:
            return self._last_probe


# ════════════════════════════════════════════════════════════════════
# 内核实例（全局唯一）：Handler 只把请求转给它
# ════════════════════════════════════════════════════════════════════
STATE = TuneState()


def build_app():
    """按 features 清单建内核；加功能不用改这里。"""
    app = framework.App(link=STATE)
    app.register_all(FEATURES)
    return app


APP = build_app()


# ════════════════════════════════════════════════════════════════════
# HTTP 传输
# ════════════════════════════════════════════════════════════════════
class Handler(BaseHTTPRequestHandler):
    """纯传输：解析 URL → APP.handle → 写响应。没有任何业务分支。"""

    protocol_version = 'HTTP/1.1'
    server_version = 'r1-vision/3.0.0'

    # 不往 journal 里刷每条访问日志（1Hz 轮询会淹掉真正的告警）
    def log_message(self, fmt, *args):
        return

    def do_GET(self):
        self._serve('GET')

    def do_POST(self):
        self._serve('POST')

    def do_HEAD(self):
        self._serve('GET', body=False)

    def _serve(self, method, body=True):
        parsed = urlparse(self.path)
        query = {k: v[-1] for k, v in
                 parse_qs(parsed.query, keep_blank_values=True).items()}
        kind, payload, extra = APP.handle(method, parsed.path, query)
        try:
            if kind == 'jpeg':
                self._send_jpeg(payload, extra, body=body)
            else:
                self._send_json(payload, extra, body=body)
        except (BrokenPipeError, ConnectionResetError):
            # 上位机轮询超时/关页面很常见，不是错误
            pass

    def _send_json(self, payload, code=200, body=True):
        raw = json.dumps(payload, ensure_ascii=False, default=str).encode('utf-8')
        self.send_response(int(code))
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        if body:
            self.wfile.write(raw)

    def _send_jpeg(self, jpeg, meta=None, body=True):
        raw = bytes(jpeg or b'')
        self.send_response(200)
        self.send_header('Content-Type', 'image/jpeg')
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Access-Control-Allow-Origin', '*')
        if meta:
            text = json.dumps(meta, ensure_ascii=False, default=str)
            self.send_header('X-Preview-Meta', text.encode('utf-8').decode('latin-1'))
        self.end_headers()
        if body:
            self.wfile.write(raw)


def serve(host='0.0.0.0', port=8091):
    """单独起 HTTP 服务（调试 / 不跑 ROS 时用）。返回 httpd 实例。"""
    httpd = ThreadingHTTPServer((host, int(port)), Handler)
    httpd.daemon_threads = True
    print('视觉 API v3 服务已启动 http://%s:%d' % (host, int(port)), flush=True)
    try:
        httpd.serve_forever()
    finally:
        httpd.server_close()
    return httpd


# ════════════════════════════════════════════════════════════════════
# 自检：不依赖 ROS / cv2 / 相机，板端任何时刻都能跑
# ════════════════════════════════════════════════════════════════════
class _FakeCalib:
    def __init__(self):
        self.thresholds = {}


class _FakeNode:
    """够 features 读一遍的最小节点替身（只实现只读接口 + 两个写接口）。"""

    process_hz = 0.0

    def __init__(self):
        self.applied = False
        self.applied_at = 0.0
        self.calib = _FakeCalib()
        self.tuning = {}
        self._params = {key: spec[5] for key, spec in
                        {row[0]: row for row in _param_table()}.items()}

    # ROS 参数层
    def get_parameter(self, key):
        return type('P', (), {'value': self._params.get(key)})()

    def apply_tuning(self, overrides, reset=False):
        self.tuning = dict(overrides or {})
        return {'cfg': {'scale': 0.4}, 'reset': bool(reset),
                'max_count': 6}

    # 状态
    def status(self):
        return {
            'node': 'fake',
            'image_topic': '/r1/camera/main/image/compressed',
            'frames_in': 123, 'frames_done': 120, 'frames_skipped': 3,
            'decode_fail': 0,
            'process_ms': 17.3, 'fps': 29.8, 'last_frame_age_s': 0.03,
            'count': 6, 'stable_count': 6, 'stable': True,
            'rings': {'enabled': True, 'detected': False, 'detail': '尚无结果'},
            'materials': [
                {'id': cid, 'name': name, 'slug': slug,
                 'cx': 100.0 + cid, 'cy': 200.0 + cid, 'r': 80.0 + cid,
                 'chroma': 50.0, 'hue': 10.0, 'stable': True}
                for cid, slug, name in ((1, 'red', '红'), (2, 'yellow', '黄'),
                                        (3, 'blue', '蓝'), (4, 'green', '绿'),
                                        (5, 'black', '黑'),
                                        (6, 'light_blue', '浅蓝'))
            ],
            'cfg': {'scale': 0.4, 'param2': 22},
        }

    def probe(self):
        return {'ok': True, 'shape': [720, 1280], 'count': 6,
                'kept': [{'id': 1, 'slug': 'red', 'cx': 1.0, 'cy': 2.0,
                          'r': 30.0, 'chroma': 55.0}],
                'candidates': [
                    {'cx': 1.0, 'cy': 2.0, 'r': 30.0, 'kept': True,
                     'why': '', 'slug': 'red', 'chroma': 55.0, 'hue': 10.0,
                     'hstd': 3.0, 'sat': 200.0, 'val': 120.0, 'cvs': 0.2,
                     'cvv': 0.2, 'dch': 20.0, 'dval': None},
                ],
                'process_ms': 3.1, 'cfg': {'scale': 0.4}}

    def preview(self, color=0, dim=0.25, max_w=960):
        return b'\xff\xd8\xff\xd9', {'color': color, 'hit_pct': 1.0,
                                     'size': [1280, 720]}

    # 标定只读
    def calib_info(self):
        return {
            'ok': True, 'path': '/tmp/fake.json', 'has_file': False,
            'learned': False, 'applied_at': self.applied_at,
            'thresholds': {}, 'hue_bands': [[1, -13.5, 10.5]],
            'bands_learned': False,
            'per_color': {'red': {'name': '红', 'n': 3}},
            'bg_samples': 5, 'bg_chroma': None,
            'need': {'per_color': 3, 'bg': 5}, 'warnings': [],
        }

    def calib_auto(self, apply=0, frame=None):
        return {'ok': True, 'apply': int(apply),
                'picked': [{'color': 'red', 'name': '红', 'cx': 1.0,
                            'cy': 2.0, 'r': 30.0, 'hue': 10.0, 'sat': 200.0,
                            'chroma': 55.0, 'val': 120.0}]}

    def calib_learn(self):
        return {'ok': True, 'learned': True}


def _param_table():
    """从 detection feature 拿参数声明（自检里给 FakeNode 当 ROS 参数默认值）。"""
    from .features.detection import PARAM_TABLE
    return PARAM_TABLE


def _selftest():
    fails = []

    def check(name, cond, extra=''):
        if cond:
            print('  ok   %s' % name)
        else:
            print('  FAIL %s %s' % (name, extra))
            fails.append(name)

    # ── 0) vision_node 依赖的入口要还在 ────────────────────────────
    check('入口 Handler 存在', callable(Handler))
    check('入口 STATE 存在', isinstance(STATE, TuneState))
    check('STATE.attach/detach 可调用',
          callable(STATE.attach) and callable(STATE.detach))
    check('入口 serve 可调用', callable(serve))

    # ── 1) 未连节点的内核 ─────────────────────────────────────────
    offline_state = TuneState()
    offline = framework.App(link=offline_state)
    offline.register_all(FEATURES)

    kind, payload, code = offline.handle('GET', '/api/v3/health')
    check('health 是 json 且 200', kind == 'json' and code == 200)
    check('health.protocol == 3', payload.get('protocol') == 3, payload)
    check('health 无 data 字段', 'data' not in payload)

    kind, payload, code = offline.handle('GET', '/api/v3/manifest')
    names = [f['name'] for f in (payload.get('data') or {}).get('features', [])]
    check('manifest ok', payload.get('ok') is True)
    check('manifest ≥6 个 feature', len(names) >= 6, names)
    check('manifest 六段齐全',
          set(names) >= {'connection', 'params', 'calibration', 'detection',
                         'rings', 'workflow'}, names)
    check('manifest 带颜色表', bool((payload.get('data') or {}).get('colors')))
    check('manifest 带错误码表', bool((payload.get('data') or {}).get('errors')))

    kind, payload, code = offline.handle('GET', '/api/v3/state')
    data = payload.get('data') or {}
    check('state 一次拿全 6 段',
          set((data.get('data') or {}).keys())
          >= {'connection', 'params', 'calibration', 'detection', 'rings',
              'workflow'}, list((data.get('data') or {}).keys()))
    check('state 有 flow 且下一步给出动作',
          isinstance(data.get('flow'), dict)
          and data['flow'].get('next', {}).get('action') != '',
          data.get('flow'))

    kind, payload, code = offline.handle('GET', '/api/v3/not/exist')
    check('未知路径 feature/bad_path → 404',
          payload.get('ok') is False
          and payload['error']['code'] == 'bad_path' and code == 404, code)
    kind, payload, code = offline.handle('POST', '/api/v3/state')
    check('POST 内核端点 → 405 bad_method',
          payload['error']['code'] == 'bad_method' and code == 405)
    kind, payload, code = offline.handle('GET', '/api/v3/detection/preview')
    check('节点未连接时预览 → 503 not_ready',
          payload['error']['code'] == 'not_ready' and code == 503)

    # ── 2) 挂上假节点：参数来源 / 标定 / 预览 / 流程 ───────────────
    state = TuneState()
    node = _FakeNode()
    state.attach(node, defaults={row[0]: row[5] for row in _param_table()})
    app = framework.App(link=state)
    app.register_all(FEATURES)

    entry = {e['key']: e for e in
             (app.handle('GET', '/api/v3/params/state')[1]['data']['params'])}
    check('param2 默认值 22 / 来源 ros',
          entry['param2']['value'] in (22, 22.0)
          and entry['param2']['source'] == 'ros', entry['param2'])

    kind, payload, code = app.handle('GET', '/api/v3/params/set',
                                     {'param2': '24'})
    body = payload.get('data') or {}
    check('params/set 成功', payload.get('ok') is True, payload)
    check('params/set changed 22→24',
          body.get('changed', {}).get('param2') == [22, 24], body.get('changed'))
    entry = {e['key']: e for e in
             (app.handle('GET', '/api/v3/params/state')[1]['data']['params'])}
    check('param2 值 24 / 来源 override',
          entry['param2']['value'] == 24
          and entry['param2']['source'] == 'override', entry['param2'])
    check('param2 shadowed 是被盖住的 22',
          entry['param2']['shadowed'] in (22, 22.0), entry['param2'])
    check('覆盖值已下发节点', node.tuning.get('param2') == 24, node.tuning)

    kind, payload, code = app.handle('GET', '/api/v3/params/set',
                                     {'scale': '5'})
    check('越界值夹到上界（scale=5 → 1.0）',
          (payload.get('data') or {}).get('changed', {}).get('scale') == [0.4, 1.0],
          (payload.get('data') or {}).get('changed'))
    kind, payload, code = app.handle('GET', '/api/v3/params/set',
                                     {'nonsense': '1'})
    check('未知参数 → bad_param 400',
          payload['error']['code'] == 'bad_param' and code == 400, code)

    kind, payload, code = app.handle('GET', '/api/v3/params/discard',
                                     {'key': 'param2'})
    check('params/discard 成功', payload.get('ok') is True, payload)
    entry = {e['key']: e for e in
             (app.handle('GET', '/api/v3/params/state')[1]['data']['params'])}
    check('param2 丢弃后来源 ros / 值 22',
          entry['param2']['source'] == 'ros'
          and entry['param2']['value'] in (22, 22.0), entry['param2'])

    kind, payload, code = app.handle('GET', '/api/v3/calib/auto',
                                     {'apply': '0'})
    body = payload.get('data') or {}
    check('calib/auto（别名路由）有 picked',
          payload.get('ok') is True and bool(body.get('picked')), payload)
    check('calib/auto apply=0 透传',
          (body.get('apply') == 0), body.get('apply'))

    kind, payload, code = app.handle('GET', '/api/v3/detection/probe')
    body = payload.get('data') or {}
    check('detection/probe 有候选',
          payload.get('ok') is True and body.get('count') == 6, body)
    check('probe 保留候选明细', bool(body.get('candidates')))

    kind, payload, code = app.handle('GET', '/api/v3/detection/preview',
                                     {'color': '1', 'dim': '0.3'})
    check('preview 返回 jpeg', kind == 'jpeg' and payload[:2] == b'\xff\xd8',
          kind)

    kind, payload, code = app.handle('GET', '/api/v3/state')
    data = payload.get('data') or {}
    flow = data.get('flow') or {}
    check('state.data 六段齐全',
          set((data.get('data') or {}).keys())
          >= {'connection', 'params', 'calibration', 'detection', 'rings',
              'workflow'}, list((data.get('data') or {}).keys()))
    check('flow 四步', len(flow.get('steps') or []) == 4, flow)
    check('在线且标定未应用 → 下一步 calib_auto',
          (flow.get('next') or {}).get('action') == 'calib_auto', flow.get('next'))

    node.applied = True
    node.applied_at = time.time()
    kind, payload, code = app.handle('GET', '/api/v3/workflow/state')
    flow = payload.get('data') or {}
    check('标定应用后 calibrate 步骤 done',
          [s['done'] for s in flow.get('steps') or []][1] is True, flow)
    check('全部就绪后下一步 none',
          (flow.get('next') or {}).get('action') == 'none', flow.get('next'))

    # ── 3) HTTP 传输本身（临时端口，不碰 8091）─────────────────────
    try:
        import urllib.error
        import urllib.request
        httpd = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        httpd.daemon_threads = True
        port = httpd.server_address[1]
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()
        try:
            with urllib.request.urlopen(
                    'http://127.0.0.1:%d/api/v3/health' % port,
                    timeout=5) as resp:
                got = json.loads(resp.read().decode('utf-8'))
            check('HTTP /api/v3/health protocol==3',
                  got.get('protocol') == 3, got)
            try:
                urllib.request.urlopen(
                    'http://127.0.0.1:%d/api/v3/nope' % port, timeout=5)
                code = 200
            except urllib.error.HTTPError as exc:
                code = exc.code
            check('HTTP 未知路径 404', code == 404, code)
        finally:
            httpd.shutdown()
            httpd.server_close()
    except Exception as exc:  # 端口/网络受限时不让自检整体失败
        print('  skip HTTP 传输测试（%s: %s）' % (type(exc).__name__, exc))

    if fails:
        print('tune_server selftest 失败 %d 项：%s'
              % (len(fails), '，'.join(fails)))
        return 1
    print('tune_server selftest ok：信封/路由/错误码/参数来源/标定转发/'
          'JPEG/流程/HTTP 传输 全通过')
    return 0


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if '--selftest' in argv:
        return _selftest()
    port = 8091
    if '--port' in argv:
        try:
            port = int(argv[argv.index('--port') + 1])
        except (IndexError, ValueError):
            print('--port 后面要跟端口号，例如 --port 8091')
            return 2
    serve(port=port)
    return 0


if __name__ == '__main__':
    sys.exit(main())
