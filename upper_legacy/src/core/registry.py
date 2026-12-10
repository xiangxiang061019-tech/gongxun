# -*- coding: utf-8 -*-
"""页面注册表：@page(...) 装饰器 + discover()。

加一个新功能 = 在 pages/ 下新建一个模块、写一个 @page 类、在 pages/__init__.py
里 import 一行。shell 不需要改（见 ARCHITECTURE_V3.md §1.5 / §2）。
"""
import sys
import traceback
from dataclasses import dataclass, field


@dataclass
class PageMeta:
    key: str
    title: str
    order: int
    group: str
    requires: tuple
    cls: type
    module: str = ''
    loaded: bool = True

    def __str__(self):
        return '%s(%s)' % (self.key, self.title)


REGISTRY = {}
_discovered = False


def page(key, title, order=100, group='main', requires=()):
    """把页面类登记进注册表。"""

    def deco(cls):
        if key in REGISTRY:
            raise ValueError('页面 key 重复：%s' % key)
        cls.key = key
        cls.title = title
        cls.order = int(order)
        cls.group = group
        cls.requires = tuple(requires or ())
        REGISTRY[key] = PageMeta(
            key=key, title=title, order=int(order), group=group,
            requires=tuple(requires or ()), cls=cls,
            module=getattr(cls, '__module__', ''))
        return cls

    return deco


def discover(force=False):
    """显式 import pages 包（触发全部 @page 注册），返回按 order 排序的元数据。"""
    global _discovered
    if force or not _discovered:
        try:
            import pages  # noqa: F401  —— 模块内显式 import 所有页面
        except Exception:
            traceback.print_exc()
            print('[registry] 页面包导入失败，界面会缺少页面', file=sys.stderr)
        _discovered = True
    return sorted(REGISTRY.values(), key=lambda m: (m.group != 'main', m.order, m.title))


def main_pages():
    return [m for m in discover() if m.group == 'main']


def device_pages():
    return [m for m in discover() if m.group == 'device']


def get(key):
    discover()
    return REGISTRY.get(key)


def page_keys():
    return [m.key for m in discover()]
