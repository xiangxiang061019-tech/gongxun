"""核对 exe 内嵌的运行期脚本：字节数 + 与外盘逐字节比对。

★ 必须二进制读！早前用文本模式比对，Windows 换行翻译会造成假阳性
   —— 明明一致却报不一致，浪费时间。
"""
from __future__ import annotations

import sys
from pathlib import Path

from PyInstaller.archive.readers import CArchiveReader

EXE = Path(sys.argv[1])
SRC = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(
    r"C:\Users\xiang\Desktop\TEST\上位机\src")

WANT = ['vision_page.py', 'tune_page.py', 'qr_page.py',
        'qr_maker.py', 'board_finder.py', 'ssh_terminal.py', 'ui_theme.py',
        'ops9_pc_page.py', 'rk_upper_gui.py', 'qr_detect.py']

r = CArchiveReader(str(EXE))
names = [e[-1] if isinstance(e, tuple) else e for e in r.toc]
print(f"exe {EXE.name} {EXE.stat().st_size} B / 条目 {len(names)}")

fails = []
for w in WANT:
    if w not in names:
        fails.append(f"{w} 不在归档里")
        print(f"  ❌ {w:20s} 缺失")
        continue
    got = r.extract(w)
    if isinstance(got, tuple):
        got = got[1]
    disk = (SRC / w).read_bytes()
    same = got == disk
    if not same:
        fails.append(f"{w} 字节不一致（内嵌 {len(got)} vs 外盘 {len(disk)}）")
    print(f"  {'✅' if same else '❌'} {w:20s} 内嵌 {len(got):>7d} B  外盘 {len(disk):>7d} B")

# 关键：vision_page 里必须真的带上了叠加开关
vp = r.extract('vision_page.py')
if isinstance(vp, tuple):
    vp = vp[1]
    for token, desc in [(b'overlay_var', '叠加开关变量'),
                        (b'on_toggle_overlay', '叠加切换方法'),
                        (b'?overlay=1', '叠加 URL 参数'),
                        (b'FRAME_POLL_MS', '帧轮询间隔常量')]:
        ok = token in vp
        if not ok:
            fails.append(f"vision_page 缺 {desc}（{token!r}）")
        print(f"  {'✅' if ok else '❌'} vision_page 含 {desc}")

tune = r.extract('tune_page.py')
if isinstance(tune, tuple):
    tune = tune[1]
    for token, desc in [(b'class Tunnel', 'SSH 隧道类'),
                        (b'/tune/set', '改参数端点'),
                        (b'/tune/probe', '候选探测端点'),
                        (b'reset_params', '恢复默认方法')]:
        ok = token in tune
        if not ok:
            fails.append(f"tune_page 缺 {desc}（{token!r}）")
        print(f"  {'✅' if ok else '❌'} tune_page 含 {desc}")

print()
if fails:
    print(f"❌ {len(fails)} 项失败")
    for f in fails:
        print("   " + f)
    raise SystemExit(1)
print("✅ 全部一致")
