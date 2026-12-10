# -*- coding: utf-8 -*-
"""PyInstaller 运行期钩子：把 vendor/（pyserial）提前放进 sys.path。

为什么需要它：旧页面（rk_upper_gui.py / ops9_pc_page.py）是在运行期用
importlib 按文件路径加载的，PyInstaller 的静态分析看不到它们内部的
`import serial`；而 vendor/serial 是以数据文件形式随包分发的，不进 PYZ。
一旦页面先于 legacy 适配层加载，`import serial` 就会失败，界面上表现为
「缺少 pyserial，请安装后再运行」。这个钩子在入口脚本之前执行，保证无论
加载顺序如何，vendor 都在搜索路径里。

只做路径插入，不 import 任何东西，避免影响启动速度。
"""
import os
import sys

_candidates = []

_meipass = getattr(sys, '_MEIPASS', '')
if _meipass:
    _candidates.append(os.path.join(_meipass, 'vendor'))
    _candidates.append(_meipass)

# 源码方式运行（没有 _MEIPASS）时，入口脚本所在目录旁边的 vendor。
if not _meipass:
    _here = os.path.dirname(os.path.abspath(sys.argv[0] or __file__))
    _candidates.append(os.path.join(_here, 'vendor'))

for _path in reversed(_candidates):
    if os.path.isdir(_path) and _path not in sys.path:
        sys.path.insert(0, _path)
