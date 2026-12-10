#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""参数注册表：只做「汇总 + 计算来源」，不自己声明任何业务参数。

参数由真正用到它的模块在自己 setup() 里声明（例如 detection 声明 Hough 的
param2）。本模块把内核注册表里的声明渲染成前端要的列表，并算好：

    value    当前生效值
    source   这个值从哪来：override（在线临时改）| calib（颜色标定学过）| ros（节点参数）
    shadowed 被当前层盖住的下一层值（没有就 null）

单一事实来源：同一个参数只有一个 value；来源判断只在这里做一次，
前端拿到 source/shadowed 直接显示，不再自己猜。
"""
from __future__ import annotations

from ..framework import ApiError, Feature, q_get, round_num


class ParamsFeature(Feature):
    name = 'params'
    label = '参数'
    order = 20
    requires = ()

    def setup(self, app):
        # 把内核注册表接到 TuneState 的命令行校验器上。声明发生在别的模块里、
        # 且可能晚于本模块 setup，所以传函数而不是快照，写值时再查。
        link = app.link
        provider = getattr(link, 'set_defs_provider', None) if link is not None else None
        if callable(provider):
            provider(app.param_def)

        app.route('GET', 'state', self.h_state)
        app.route('GET', 'list', self.h_state)
        app.route('GET', 'set', self.h_set)
        app.route('GET', 'discard', self.h_discard)
        app.route('GET', 'reset', self.h_reset)
        app.route('GET', 'history', self.h_history)
        app.action('discard', '全部恢复默认',
                   '丢掉所有在线覆盖值，参数回到颜色标定值 / 出厂默认。')

    # ── 来源计算 ───────────────────────────────────────────────────
    def _calib_thresholds(self):
        node = self.node()
        calib = getattr(node, 'calib', None) if node is not None else None
        thresholds = getattr(calib, 'thresholds', None) if calib is not None else None
        if isinstance(thresholds, dict):
            return thresholds
        try:
            return dict(thresholds or {})
        except (TypeError, ValueError):
            return {}

    def _effective(self, d):
        """返回 (value, source, shadowed)。层级：override > calib > ros。"""
        overrides = self.app.overrides()
        calib = self._calib_thresholds()
        if d.key in overrides:
            value, source = overrides[d.key], 'override'
            shadowed = calib[d.key] if d.key in calib else self._ros_value(d)
        elif d.key in calib:
            value, source = calib[d.key], 'calib'
            shadowed = self._ros_value(d)
        else:
            value, source, shadowed = self._ros_value(d), 'ros', None
        return value, source, shadowed

    def _ros_value(self, d):
        """节点参数层的值；节点不在线或没声明过就退回出厂默认。"""
        if d.get is not None:
            try:
                value = d.get()
            except Exception:
                value = None
            if value is not None:
                return value
        return d.default

    @staticmethod
    def _fmt(value):
        if isinstance(value, bool):
            return value
        if isinstance(value, float):
            return round_num(value, 4)
        return value

    def entries(self):
        out = []
        for d in self.app.param_defs():
            value, source, shadowed = self._effective(d)
            out.append({
                'key': d.key,
                'label': d.label,
                'group': d.group,
                'kind': d.kind,
                'value': self._fmt(value),
                'default': self._fmt(d.default),
                'source': source,
                'shadowed': None if shadowed is None else self._fmt(shadowed),
                'min': d.lo,
                'max': d.hi,
                'note': d.note,
            })
        return out

    # ── handlers ───────────────────────────────────────────────────
    def state(self):
        """契约 §1.4：/api/v3/state 里的 data.params 直接是参数条目列表。

        /api/v3/params/state 另外给带统计的字典，两者读的是同一份 entries()。
        """
        return self.entries()

    def h_state(self, query):
        entries = self.entries()
        return {
            'params': entries,
            'count': len(entries),
            'override_count': len(self.app.overrides()),
        }

    def h_set(self, query):
        updates = {k: v for k, v in (query or {}).items() if k != 'who'}
        # 兼容旧写法 ?key=param2&value=24
        if 'key' in updates and 'value' in updates:
            updates[updates.pop('key')] = updates.pop('value')
        if not updates:
            raise ApiError('bad_param',
                           '至少带一个参数，例如 /api/v3/params/set?param2=24。',
                           '参数名见 /api/v3/params/state 或 /api/v3/manifest。')
        who = str(q_get(query, 'who', 'http'))[:40]
        res = self.app.link_call('apply', updates, who)
        if not res.get('ok'):
            raise ApiError('bad_param',
                           res.get('error') or '参数没写进去。',
                           '检查参数名和取值范围；未知参数名会被拒绝。',
                           res.get('detail') or {})
        changed = res.get('changed') or {}
        res['params'] = [e for e in self.entries() if e['key'] in changed]
        return res

    def h_discard(self, query):
        raw = q_get(query, 'key') or q_get(query, 'keys') or ''
        keys = [k.strip() for k in str(raw).split(',') if k.strip()] or None
        who = str(q_get(query, 'who', 'http'))[:40]
        res = self.app.link_call('discard', keys, who)
        if not res.get('ok'):
            raise ApiError('bad_param', res.get('error') or '丢弃覆盖值失败。',
                           res.get('action') or '稍后重试。')
        gone = set(res.get('discarded') or [])
        res['params'] = [e for e in self.entries() if e['key'] in gone]
        return res

    def h_reset(self, query):
        who = str(q_get(query, 'who', 'http'))[:40]
        res = self.app.link_call('reset', who)
        if not res.get('ok'):
            raise ApiError('bad_param', res.get('error') or '恢复默认失败。',
                           '稍后重试。')
        res['params'] = self.entries()
        return res

    def h_history(self, query):
        limit = int(q_get(query, 'limit', 40) or 40)
        limit = max(1, min(200, limit))
        history = self.app.link_call('history', limit)
        return {'history': list(history or []), 'limit': limit}
