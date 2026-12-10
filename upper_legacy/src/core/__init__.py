# -*- coding: utf-8 -*-
"""上位机 v3 内核：link（连接）/ events（事件）/ ui（组件）/ page（页面基类）/ registry（注册表）。

设计原则（见 ARCHITECTURE_V3.md §0）：
- 内核只做「注册表 / 路由 / 信封 / 状态聚合」；
- 页面模块自治：自己声明 title/order/group，自己渲染自己那块；
- 页面里不出现板端业务判断：连接、轮询、错误提示全部由 shell + link 统一做。
"""

__all__ = ['link', 'events', 'ui', 'page', 'registry', 'media', 'mock']
