# -*- coding: utf-8 -*-
"""对已启动的 exe 窗口做「截图 / 点击 / 关闭」，用于点击级验收。

为什么不用 pywinauto/UI Automation：Tk 控件没有 UIA 树，只能按坐标点。
所以这个工具刻意做成三条独立命令，坐标由人看着截图量出来再传进去：

    python tools\\diag_gui.py launch                     # 启动 exe 并等窗口出现
    python tools\\diag_gui.py shot shots\\a.png           # 截当前窗口
    python tools\\diag_gui.py click 785 150              # 在客户区坐标(785,150)点一下
    python tools\\diag_gui.py close                      # 关掉

★ 坐标是**客户区**坐标（不含标题栏），内部用 ClientToScreen 换算成屏幕坐标
  再 SetCursorPos + 真实鼠标事件 —— Tk 对 PostMessage 合成消息的 enter/leave
  处理不完整，点上去有时不生效。
"""
from __future__ import annotations

import argparse
import ctypes
import sys
import time
from ctypes import wintypes
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import diag_exe  # noqa: E402  find_window / grab / EXE

USER32 = ctypes.windll.user32

# ★ 必须开 DPI 感知，否则 Windows 会把本进程当成「不知道高 DPI 的老程序」，
#   GetWindowRect / GetClientRect 返回的是**按 150% 缩放折算后**的虚拟尺寸
#   （实测 1276x987 的真窗口被报成 865x695，截图也跟着变小），
#   按这个坐标去点就会全部点偏。
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)      # per-monitor
except Exception:
    try:
        USER32.SetProcessDPIAware()                      # 老系统兜底
    except Exception:
        pass


def main_hwnd():
    """取面积最大的那个 top-level 窗口（Tk 还有一个 158x26 的辅助窗口）。"""
    info = diag_exe.find_window()
    if not info:
        return None, None

    def _area(h):
        r = wintypes.RECT()
        USER32.GetWindowRect(h, ctypes.byref(r))
        return max(0, r.right - r.left) * max(0, r.bottom - r.top)

    hwnd, title = max(info, key=lambda t: _area(t[0]))
    # ★ 安全阀：Tk 会额外挂一个同标题的辅助窗口（实测 158x26 / 237x39），
    #   一旦枚举时机不对就可能抓到它，截出来是一块标题栏/图标。
    #   真主窗口在 1120x800 以上，小于这个尺寸就当成没找到。
    if _area(hwnd) < 300 * 200:
        print(f'  ⚠️ 只找到小窗口 {title!r}（{_area(hwnd)} px²），当没找到')
        return None, None
    return hwnd, title


def client_origin(hwnd):
    pt = wintypes.POINT(0, 0)
    USER32.ClientToScreen(hwnd, ctypes.byref(pt))
    return pt.x, pt.y


def do_launch(secs):
    import subprocess
    if not diag_exe.EXE.is_file():
        print('  ❌ 找不到 exe')
        return 1
    p = subprocess.Popen([str(diag_exe.EXE)])
    diag_exe._target_pids.add(p.pid)
    t0 = time.time()
    hwnd, title = None, None
    while time.time() - t0 < 25:
        hwnd, title = main_hwnd()
        if hwnd:
            break
        time.sleep(0.5)
    if not hwnd:
        print('  ❌ 25 秒内没找到窗口')
        return 1
    time.sleep(secs)          # 等 Tk 布局与首帧
    hwnd, title = main_hwnd()
    r = wintypes.RECT()
    USER32.GetWindowRect(hwnd, ctypes.byref(r))
    ox, oy = client_origin(hwnd)
    print(f'  ✅ 窗口 {title!r}')
    print(f'     hwnd={hwnd}  外框={r.right-r.left}x{r.bottom-r.top}  客户区原点=({ox},{oy})')
    return 0


def do_shot(path):
    hwnd, _ = main_hwnd()
    if not hwnd:
        print('  ❌ 没找到窗口')
        return 1
    out = diag_exe.grab(hwnd, Path(path))
    print(f'  ✅ 截图 {out}' if out else '  ❌ 截图失败')
    return 0 if out else 1


def do_click(x, y, double=False):
    hwnd, _ = main_hwnd()
    if not hwnd:
        print('  ❌ 没找到窗口')
        return 1
    USER32.SetForegroundWindow(hwnd)
    time.sleep(0.25)
    ox, oy = client_origin(hwnd)
    sx, sy = ox + x, oy + y
    USER32.SetCursorPos(sx, sy)
    time.sleep(0.15)
    n = 2 if double else 1
    for _ in range(n):
        USER32.mouse_event(0x0002, 0, 0, 0, 0)   # LEFTDOWN
        time.sleep(0.05)
        USER32.mouse_event(0x0004, 0, 0, 0, 0)   # LEFTUP
        time.sleep(0.1)
    print(f'  ✅ 点击客户区 ({x},{y}) -> 屏幕 ({sx},{sy})' + ('  双击' if double else ''))
    time.sleep(0.8)
    return 0


def do_close():
    import subprocess
    hwnd, _ = main_hwnd()
    if not hwnd:
        print('  （没有窗口）')
        return 0
    USER32.PostMessageW(hwnd, 0x0010, 0, 0)      # WM_CLOSE
    time.sleep(2.0)
    left = diag_exe.find_window()
    if left:
        subprocess.run(['taskkill', '/F', '/IM', 'UnifiedUpper.exe'],
                       capture_output=True)
        print('  强制结束（子进程未响应 WM_CLOSE）')
    else:
        print('  ✅ 已关闭')
    return 0


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('launch')
    p.add_argument('--secs', type=float, default=6.0)
    p = sub.add_parser('shot')
    p.add_argument('path')
    p = sub.add_parser('click')
    p.add_argument('x', type=int)
    p.add_argument('y', type=int)
    p.add_argument('--double', action='store_true')
    sub.add_parser('close')
    args = ap.parse_args()

    if args.cmd == 'launch':
        return do_launch(args.secs)
    if args.cmd == 'shot':
        return do_shot(args.path)
    if args.cmd == 'click':
        return do_click(args.x, args.y, args.double)
    return do_close()


if __name__ == '__main__':
    raise SystemExit(main())
