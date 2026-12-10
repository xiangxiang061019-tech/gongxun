#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""API v3 内核：Feature / App / 路由 / 统一信封 / 状态聚合 / 固定错误码。

══════════════════════════════════════════════════════════════════════
内核只做四件事（ARCHITECTURE_V3.md §0）
══════════════════════════════════════════════════════════════════════
  1. 注册表：按 FEATURES 清单发现功能模块，按 order 排序、按 requires 查依赖；
  2. 路由/分发：把 /api/v3/<feature>/<动作> 派给对应模块的 handler；
  3. 统一信封：成功 ok/app/v/ts/data，失败 error{code,message,action,detail}；
  4. 状态聚合：把各模块的 state() 合成 /api/v3/state。

★ 内核里不许出现任何具体业务字段。这里不认识「颜色」「转盘」「标定」
  —— 那些全部住在 features/ 里，模块自己带 label/order/依赖/路由/状态片段/
  参数声明/动作清单。加功能 = 复制一个 feature 文件 + 在 FEATURES 加一行，
  前端与内核都不用改。
══════════════════════════════════════════════════════════════════════
"""
from __future__ import annotations

import math
import threading
import time
import traceback

APP_NAME = 'r1-vision'
VERSION = '3.0.0'
PROTOCOL = 3

#: 固定错误码。message 给人看（中文、说清楚为什么），action 给下一步怎么办。
#: http 是该错误默认的 HTTP 状态码（calib_failed 是业务失败，仍走 200）。
ERRORS = {
    'bad_path': {
        'http': 404,
        'message': '这个接口不存在。',
        'action': '先 GET /api/v3/manifest 看板端有哪些 feature 与动作。',
    },
    'bad_method': {
        'http': 405,
        'message': '这个接口不支持该请求方法。',
        'action': 'API v3 的所有接口都用 GET（curl / 浏览器 / 上位机统一处理）。',
    },
    'bad_param': {
        'http': 400,
        'message': '参数不合法。',
        'action': '检查 query 里的参数名与数值；参数表见 /api/v3/manifest。',
    },
    'not_ready': {
        'http': 503,
        'message': '板端还没准备好（视觉节点未连接或还没有图像帧）。',
        'action': '等 1-2 秒重试；一直这样就看 r1-vision / r1-camera 服务是否 active。',
    },
    'calib_failed': {
        'http': 200,
        'message': '标定没有通过。',
        'action': '看 detail 里的提示；把六件料摆正、在画面里露全，再试一次。',
    },
    'feature_missing': {
        'http': 404,
        'message': '这个功能模块当前不可用。',
        'action': 'GET /api/v3/manifest 看现有 feature；缺依赖的模块会被整体隐藏。',
    },
    'internal': {
        'http': 500,
        'message': '板端内部错误，这次请求没处理完。',
        'action': '稍后重试；持续失败请把请求路径和 /api/v3/health 发给维护者。',
    },
}

METHODS = ('GET', 'POST')


# ── 通用小工具（feature 也可以复用）──────────────────────────────────
def q_get(query, key, default=None):
    """从已解析的 query（{key: value} 单值 dict）取一个值；空串算没给。"""
    value = (query or {}).get(key)
    if value is None or value == '':
        return default
    return value


def q_num(query, key, default=None, cast=float):
    """取数值参数；缺省或解析失败都返回 default。"""
    raw = q_get(query, key, None)
    if raw is None:
        return default
    try:
        return cast(float(raw))
    except (TypeError, ValueError):
        return default


def q_int(query, key, default=None):
    return q_num(query, key, default, cast=int)


def fmt_ago(ts):
    """时间戳 → 「43 分钟前」这种给人看的相对时间。"""
    if not ts:
        return ''
    delta = max(0.0, time.time() - float(ts))
    if delta < 90:
        return '%.0f 秒前' % delta
    if delta < 5400:
        return '%.0f 分钟前' % (delta / 60.0)
    if delta < 172800:
        return '%.1f 小时前' % (delta / 3600.0)
    return '%.1f 天前' % (delta / 86400.0)


def round_num(value, nd=4):
    """把数值四舍五入到 nd 位；非数值原样返回，nan/inf 转 None（JSON 合法）。"""
    try:
        out = float(value)
    except (TypeError, ValueError):
        return value
    if not math.isfinite(out):
        return None
    return round(out, nd)


class ApiError(Exception):
    """带固定错误码的接口错误。message / action 直接给操作员看。"""

    def __init__(self, code, message=None, action=None, detail=None):
        if code not in ERRORS:
            code = 'internal'
        spec = ERRORS[code]
        self.code = code
        self.message = message or spec['message']
        self.action = spec['action'] if action is None else action
        self.detail = dict(detail or {})
        super().__init__(self.message)


class ParamDef:
    """一条参数声明（纯数据）。参数住在声明它的 feature 里，params 模块只管汇总。"""

    __slots__ = ('key', 'owner', 'label', 'kind', 'lo', 'hi', 'default',
                 'group', 'note', 'get', 'set', 'reset')

    def __init__(self, key, owner, label=None, kind='float', lo=None, hi=None,
                 default=None, group='other', note='', get=None, set=None,
                 reset=True):
        self.key = str(key)
        self.owner = owner
        self.label = label or self.key
        self.kind = kind if kind in ('int', 'float', 'bool', 'str') else 'float'
        self.lo = lo
        self.hi = hi
        self.default = default
        self.group = group
        self.note = note
        self.get = get
        self.set = set
        self.reset = bool(reset)

    def schema(self):
        """给 manifest / params 状态用的声明部分。"""
        return {
            'key': self.key,
            'label': self.label,
            'kind': self.kind,
            'min': self.lo,
            'max': self.hi,
            'default': self.default,
            'group': self.group,
            'note': self.note,
            'owner': self.owner,
        }


class Feature:
    """功能模块基类。子类只声明元信息 + 实现 setup/state，不许碰内核其余部分。"""

    name = ''        # 唯一 id：路由前缀 /api/v3/<name>/...，状态键 data.<name>
    label = ''       # 中文名（manifest / 状态聚合里给人看）
    order = 50       # 聚合与导航顺序，10 一档
    requires = ()     # 依赖的 feature name；缺依赖时本模块整体隐藏
    aliases = ()     # 额外路由前缀别名（如 calibration 也接受 calib）

    def __init__(self, app):
        self.app = app

    # ── 子类实现（setup/state 是主入口，其余可选）────────────────────
    def setup(self, app):
        """注册本模块的路由 / 参数 / 动作。只在这里拿 app。"""

    def state(self):
        """本模块的状态片段，/api/v3/state 时合并到 data.<name>。"""
        return {}

    def warnings(self):
        """给操作员的一句提醒（可选），合并到 state.warnings。"""
        return []

    def manifest_extra(self):
        """本模块额外声明给前端的静态数据（可选），合并到 manifest 顶层。
        例如颜色表 colors、步骤定义 steps —— 内核不认识它们的内容。"""
        return {}

    def flow(self):
        """整条流程「现在该做哪一步」（可选，通常只有 workflow 模块实现）。
        内核按 order 取第一个非 None 的结果放进 state.flow。"""
        return None

    def params_schema(self):
        """本模块声明的参数（默认由内核注册表按 owner 过滤）。"""
        return self.app.param_schema(self.name)

    # ── 给子类的只读工具 ────────────────────────────────────────────
    def node(self):
        """ROS 节点对象；未连接时 None。模块只能调它的只读方法。"""
        return self.app.node()

    def dep(self, name_or_cls):
        """取另一个 feature 实例（做流程推导 / 复用参数来源）。"""
        return self.app.dep(name_or_cls)


class App:
    """内核：注册表 + 路由 + 信封 + 状态聚合。"""

    def __init__(self, link=None, app_name=APP_NAME, version=VERSION,
                 protocol=PROTOCOL):
        self.app_name = app_name
        self.version = version
        self.protocol = protocol
        self.link = link                  # TuneState 桥：只用来取节点对象
        self._features = {}               # name -> Feature 实例
        self._order = []                  # 注册顺序（已按 order 排好）
        self._hidden = set()              # 缺依赖 / setup 失败而隐藏的模块
        self._routes = {}                 # '/api/v3/x/y' -> {'GET': handler}
        self._route_owner = {}            # '/api/v3/x/y' -> feature name
        self._defs = {}                   # 参数 key -> ParamDef（按声明顺序）
        self._actions = []                # 动作清单
        self._flow_owner = None
        self._current = None              # 正在 setup 的 feature
        self._lock = threading.RLock()

    # ── 注册 ────────────────────────────────────────────────────────
    def register_all(self, feature_classes):
        """两趟：先全部实例化（查依赖），再按 order 逐个 setup()。"""
        instances = []
        for cls in feature_classes:
            feat = cls(self)
            if not getattr(feat, 'name', ''):
                raise RuntimeError('feature %r 没有声明 name' % (cls,))
            with self._lock:
                self._features[feat.name] = feat
            instances.append(feat)

        instances.sort(key=lambda f: (getattr(f, 'order', 50), f.name))
        for feat in instances:
            missing = [need for need in feat.requires
                       if need not in self._features]
            if missing:
                with self._lock:
                    self._hidden.add(feat.name)
                print('[framework] feature %s 缺依赖 %s，整体隐藏'
                      % (feat.name, ','.join(missing)), flush=True)
                continue
            with self._lock:
                self._current = feat
            try:
                feat.setup(self)
            except Exception:
                traceback.print_exc()
                with self._lock:
                    self._hidden.add(feat.name)
                print('[framework] feature %s setup 失败，整体隐藏'
                      % feat.name, flush=True)
            finally:
                with self._lock:
                    self._current = None
        with self._lock:
            self._order = [f.name for f in instances]
        return self

    def available(self):
        with self._lock:
            out = [self._features[name] for name in self._order
                   if name in self._features and name not in self._hidden]
        return out

    def dep(self, name_or_cls):
        name = (name_or_cls if isinstance(name_or_cls, str)
                else getattr(name_or_cls, 'name', ''))
        with self._lock:
            feat = self._features.get(name)
        if feat is None:
            raise ApiError('feature_missing', '功能模块「%s」没注册。' % name,
                           '检查 features/__init__.py 的 FEATURES 清单。')
        return feat

    # ── 给 feature 用的注册接口（只在 setup() 里调）─────────────────
    def route(self, method, name, handler):
        """注册路由：最终路径 /api/v3/<当前feature>/<name>，只支持 GET/POST。

        feature 若声明了 aliases（如 calibration 也接受 calib），同一 handler
        会同时挂到别名前缀下，前端/验收命令用哪个名字都行。
        """
        feat = self._require_current('route')
        method = str(method or 'GET').upper()
        if method not in METHODS:
            raise RuntimeError('route() 只支持 GET/POST，收到 %r' % method)
        tail = str(name).strip('/')
        paths = ['/api/v3/%s/%s' % (feat.name, tail)]
        for alias in getattr(feat, 'aliases', ()) or ():
            paths.append('/api/v3/%s/%s' % (str(alias).strip('/'), tail))
        with self._lock:
            for path in paths:
                self._routes.setdefault(path, {})[method] = handler
                self._route_owner[path] = feat.name
        return paths[0]

    def param(self, key, **spec):
        """声明一条参数；落库（取值/写值/来源计算）由 params feature 负责。"""
        feat = self._require_current('param')
        with self._lock:
            self._defs[str(key)] = ParamDef(str(key), feat.name, **spec)
        return key

    def action(self, name, label, hint='', enabled=None, reason=None):
        """登记一个动作，供前端列按钮；path 由内核按当前 feature 拼好。"""
        feat = self._require_current('action')
        item = {
            'feature': feat.name,
            'name': str(name),
            'label': label,
            'hint': hint,
            'path': '/api/v3/%s/%s' % (feat.name, name),
            'method': 'GET',
        }
        if enabled is not None:
            item['enabled'] = enabled
        if reason:
            item['reason'] = reason
        with self._lock:
            self._actions.append(item)

    def _require_current(self, who):
        feat = self._current
        if feat is None:
            raise RuntimeError('app.%s() 只能在 Feature.setup() 里调用' % who)
        return feat

    # ── 参数注册表（params feature 读它算 value/source/shadowed）──────
    def param_defs(self, owner=None):
        with self._lock:
            defs = list(self._defs.values())
        if owner is None:
            return defs
        return [d for d in defs if d.owner == owner]

    def param_def(self, key):
        with self._lock:
            return self._defs.get(str(key))

    def param_schema(self, owner=None):
        return [d.schema() for d in self.param_defs(owner)]

    # ── 节点桥 ─────────────────────────────────────────────────────
    def node(self):
        """视觉节点对象；未连接返回 None（不抛异常）。"""
        link = self.link
        if link is None:
            return None
        getter = getattr(link, 'node', None)
        if not callable(getter):
            return None
        try:
            return getter()
        except Exception:
            traceback.print_exc()
            return None

    def overrides(self):
        """当前在线覆盖值（{参数名: 值}），只读快照；未连接返回 {}。"""
        link = self.link
        getter = getattr(link, 'overrides', None) if link is not None else None
        if not callable(getter):
            return {}
        try:
            return dict(getter() or {})
        except Exception:
            traceback.print_exc()
            return {}

    def link_call(self, name, *args, **kwargs):
        """调用 TuneState 桥上的写操作（apply/discard/reset/history…）。"""
        fn = getattr(self.link, name, None) if self.link is not None else None
        if not callable(fn):
            raise ApiError('not_ready',
                           '板端参数存储还没就绪（视觉节点未连接）。',
                           '等 1-2 秒重试；一直这样就看 r1-vision 服务状态。')
        return fn(*args, **kwargs)

    # ── manifest / actions / state ─────────────────────────────────
    def actions(self):
        out = []
        with self._lock:
            actions = [dict(a) for a in self._actions]
            hidden = set(self._hidden)
        for item in actions:
            if item['feature'] in hidden:
                continue
            enabled = item.pop('enabled', None)
            if callable(enabled):
                try:
                    item['enabled'] = bool(enabled())
                except Exception:
                    traceback.print_exc()
                    item['enabled'] = True
            elif enabled is None:
                item['enabled'] = True
            else:
                item['enabled'] = bool(enabled)
            out.append(item)
        return out

    def manifest(self):
        feats = self.available()
        actions = self.actions()
        items = []
        extras = {}
        for feat in feats:
            try:
                params = feat.params_schema()
            except Exception:
                traceback.print_exc()
                params = []
            items.append({
                'name': feat.name,
                'label': feat.label,
                'order': feat.order,
                'requires': list(feat.requires),
                'actions': [a for a in actions if a['feature'] == feat.name],
                'params_schema': params,
            })
            try:
                extra = feat.manifest_extra() or {}
            except Exception:
                traceback.print_exc()
                extra = {}
            if isinstance(extra, dict):
                extras.update(extra)
        data = {
            'app': self.app_name,
            'version': self.version,
            'protocol': self.protocol,
            'features': items,
            'actions': actions,
            'errors': [{'code': code, 'message': spec['message'],
                        'action': spec['action']}
                       for code, spec in ERRORS.items()],
        }
        data.update(extras)
        return data

    def aggregate(self):
        feats = self.available()
        data = {}
        warnings = []
        for feat in feats:
            try:
                data[feat.name] = feat.state()
            except ApiError as exc:
                data[feat.name] = {'error': {'code': exc.code,
                                             'message': exc.message}}
                warnings.append('%s：%s' % (feat.label or feat.name, exc.message))
            except Exception as exc:
                traceback.print_exc()
                data[feat.name] = {'error': {'code': 'internal',
                                             'message': '本模块状态读取失败'}}
                warnings.append('%s：模块内部异常（%s），状态可能不完整。'
                                % (feat.label or feat.name, type(exc).__name__))
            try:
                got = feat.warnings() or []
            except Exception:
                traceback.print_exc()
                got = []
            for msg in got:
                if msg:
                    warnings.append(str(msg))
        flow = None
        for feat in feats:
            try:
                got = feat.flow()
            except Exception:
                traceback.print_exc()
                continue
            if got is not None:
                flow = got
                break
        return {
            'features': [{'name': f.name, 'label': f.label, 'order': f.order,
                          'requires': list(f.requires)} for f in feats],
            'data': data,
            'warnings': warnings,
            'flow': flow,
        }

    # ── 信封 / 分发 ────────────────────────────────────────────────
    def _ok(self, data=None, **extra):
        env = {
            'ok': True,
            'app': self.app_name,
            'v': self.version,
            'ts': round(time.time(), 3),
            'data': data if data is not None else {},
        }
        env.update(extra)
        return env

    def _err(self, code, message=None, action=None, detail=None):
        spec = ERRORS.get(code) or ERRORS['internal']
        env = {
            'ok': False,
            'app': self.app_name,
            'v': self.version,
            'ts': round(time.time(), 3),
            'error': {
                'code': code if code in ERRORS else 'internal',
                'message': message or spec['message'],
                'action': spec['action'] if action is None else action,
            },
        }
        if detail:
            env['error']['detail'] = detail
        return env

    def _health(self):
        return {
            'ok': True,
            'app': self.app_name,
            'v': self.version,
            'ts': round(time.time(), 3),
            'protocol': self.protocol,
            'attached': self.node() is not None,
        }

    def handle(self, method, path, query=None):
        """HTTP 传输层唯一入口：返回 (kind, payload, code_or_meta)。

        kind='json' → payload 是信封 dict；kind='jpeg' → payload 是 JPEG bytes，
        code_or_meta 是响应头用的 meta dict。
        """
        method = str(method or 'GET').upper()
        try:
            return self._dispatch(method, path, query or {})
        except ApiError as exc:
            return 'json', self._err(exc.code, exc.message, exc.action,
                                     exc.detail), ERRORS[exc.code]['http']
        except Exception as exc:
            traceback.print_exc()
            return ('json',
                    self._err('internal', detail={'type': type(exc).__name__}),
                    500)

    def _dispatch(self, method, path, query):
        path = _norm_path(path)
        if path == '/api/v3':
            if method != 'GET':
                raise ApiError('bad_method')
            return 'json', self._ok({
                'endpoints': ['/api/v3/health', '/api/v3/manifest',
                              '/api/v3/state', '/api/v3/actions'],
                'features': [f.name for f in self.available()],
            }), 200
        if path in ('/api/v3/health', '/api/v3/manifest',
                    '/api/v3/state', '/api/v3/actions'):
            if method != 'GET':
                raise ApiError('bad_method')
            if path == '/api/v3/health':
                return 'json', self._health(), 200
            if path == '/api/v3/manifest':
                return 'json', self._ok(self.manifest()), 200
            if path == '/api/v3/actions':
                return 'json', self._ok({'actions': self.actions()}), 200
            return 'json', self._ok(self.aggregate()), 200

        entry = self._routes.get(path)
        if entry is None:
            raise ApiError('bad_path',
                           '接口 %s 不存在。' % path,
                           '先 GET /api/v3/manifest 看板端有哪些 feature 与动作。')
        owner = self._route_owner.get(path, '')
        if owner in self._hidden:
            feat = self._features.get(owner)
            raise ApiError('feature_missing',
                           '「%s」功能模块当前不可用。'
                           % (getattr(feat, 'label', '') or owner),
                           'GET /api/v3/manifest 看现有 feature。')
        handler = entry.get(method)
        if handler is None:
            raise ApiError('bad_method',
                           '接口 %s 不支持 %s。' % (path, method),
                           '所有接口都用 GET。')
        try:
            out = handler(dict(query))
        except ApiError:
            raise
        except KeyError as exc:
            raise ApiError('bad_param', '缺少或未知的参数：%s' % (exc,),
                           '看 /api/v3/manifest 里该 feature 的动作参数。')
        except (TypeError, ValueError) as exc:
            raise ApiError('bad_param', '参数值非法：%s' % (exc,),
                           '数值参数只接受数字；再检查参数名拼写。')
        except Exception as exc:
            traceback.print_exc()
            raise ApiError('internal', detail={'type': type(exc).__name__,
                                               'path': path})

        if isinstance(out, tuple) and len(out) == 3 and out[0] == 'jpeg':
            return 'jpeg', out[1], dict(out[2] or {})
        if isinstance(out, dict):
            return 'json', self._ok(out), 200
        if out is None:
            return 'json', self._ok({}), 200
        raise ApiError('internal', detail={'type': 'bad_handler_return',
                                           'path': path})


def _norm_path(path):
    path = str(path or '/').strip()
    if not path.startswith('/'):
        path = '/' + path
    if len(path) > 1:
        path = path.rstrip('/')
    return path or '/'
