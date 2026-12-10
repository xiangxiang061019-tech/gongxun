#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""功能模块清单（唯一的「加功能入口」）。

加一个新功能只需要两步：
  1. 复制一个现有 feature 文件，改 name/label/order（用不用得到 requires 看情况）；
  2. 在下面的 FEATURES 里加一行 import 出来的类。
内核 framework.py、tune_server.py、前端都不用动 —— 重启后 /api/v3/manifest
里就会自动多出这个 feature，/api/v3/state 里自动多出它的状态段。

FEATURES 的顺序不重要：内核按每个类的 order 排序、按 requires 检查依赖。
"""
from __future__ import annotations

from .connection import ConnectionFeature
from .params import ParamsFeature
from .calibration import CalibrationFeature
from .detection import DetectionFeature
from .rings import RingsFeature
from .turntable import TurntableFeature
from .stacked import StackedFeature
from .pickup import PickupFeature
from .workflow import WorkflowFeature

#: 板端实际加载的功能模块（加功能就在这加一行）。
FEATURES = [
    ConnectionFeature,    # order=10  连接 / 帧率 / 耗时 / 相机
    ParamsFeature,        # order=20  参数注册表（别的模块往里声明参数）
    CalibrationFeature,   # order=30  颜色标定
    DetectionFeature,     # order=40  识别 / 预览
    RingsFeature,         # order=50  转盘三圆环
    TurntableFeature,     # order=55  转盘检测（参考工程移植）
    StackedFeature,       # order=56  叠放位对位（参考工程移植）
    PickupFeature,        # order=57  抓取区（复用主链路结果）
    WorkflowFeature,      # order=60  四步流程（从上面几段推导）
]

__all__ = ['FEATURES']
