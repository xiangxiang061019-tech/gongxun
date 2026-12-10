# -*- coding: utf-8 -*-
"""页面包：新增一个功能页 = 在这里加一行 import，页面自己用 @page 注册。

shell / registry 只认这里被 import 到的模块，没 import 的页面不会出现。
顺序由各页 @page(order=...) 决定。
"""
from pages import overview   # noqa: F401  总览（四步流程 / 6/6 识别 / 参数覆盖 / 告警）
from pages import vision     # noqa: F401  视觉（唯一视觉入口：画面/标定/参数/候选）
from pages import qr         # noqa: F401  二维码（唯一二维码入口：生成 + 识别结果）
from pages import arm        # noqa: F401  机械臂调试（Z 升降 / X 伸缩，A5 5A 协议）
from pages import devices    # noqa: F401  设备（底盘 / OPS9 / R1 查找 / SSH 终端）
from pages import log        # noqa: F401  日志（统一事件流）
