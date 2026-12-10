# -*- coding: utf-8 -*-
"""验证打包后的 EXE：启动它、截图、检查 4 个页签与视觉页。

为什么要单独验证 EXE 而不复用源码诊断：
    打包后有一类问题只有真跑 EXE 才暴露 ——
    · 运行时动态加载的 .py 是否被解压到可找到的位置
    · tkinter 子模块是否齐全（漏了会 ImportError）
    · vendor/pyserial 是否带进去（漏了串口失效）
    这些在源码模式下永远看不到。

用法:
    python diag_exe.py                    # 启动 EXE，18 秒后截图并关闭
    python diag_exe.py --secs 25
    python diag_exe.py --keep             # 不自动关闭（留给你手动看）
"""
from __future__ import annotations

import argparse
import ctypes
import subprocess
import sys
import time
from ctypes import wintypes
from pathlib import Path

# 本脚本位于 tools/，工程根是它的上一级：
#   <根>/UnifiedUpper.exe   <根>/src/*.py   <根>/docs/shots/
HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
EXE = ROOT / 'UnifiedUpper.exe'


_target_pids: set = set()


def find_window(exe_name: str = 'UnifiedUpper'):
    """找属于该进程的顶层窗口句柄。"""
    import ctypes.wintypes as wt
    user32 = ctypes.windll.user32
    found = []

    WNDENUMPROC = ctypes.WINFUNCTYPE(ctypes.c_bool, wt.HWND, wt.LPARAM)

    def cb(hwnd, _):
        if not user32.IsWindowVisible(hwnd):
            return True
        n = user32.GetWindowTextLengthW(hwnd)
        if n <= 0:
            return True
        buf = ctypes.create_unicode_buffer(n + 1)
        user32.GetWindowTextW(hwnd, buf, n + 1)
        title = buf.value
        # 我们的窗口标题是「工业调试上位机 · 02Lower + OPS9 + R1」。
        # ★ 必须匹配整串前缀：只搜「上位机」会抓到资源管理器的
        #   「... 上位机」文件夹窗口（踩过，截出来的图是文件图标）。
        # ★ 不能按 PID 过滤：PyInstaller onefile 的 EXE 是个引导器，
        #   真正的 GUI 跑在它 fork 出来的**子进程**里，窗口归子进程所有。
        if title.startswith('工业调试上位机'):
            found.append((hwnd, title))
        return True

    user32.EnumWindows(WNDENUMPROC(cb), 0)
    return found


def grab(hwnd, out: Path) -> str:
    try:
        user32 = ctypes.windll.user32
        gdi32 = ctypes.windll.gdi32
        rect = wintypes.RECT()
        user32.GetWindowRect(hwnd, ctypes.byref(rect))
        w, h = rect.right - rect.left, rect.bottom - rect.top
        if w <= 0 or h <= 0:
            return ''
        hdc = user32.GetWindowDC(hwnd)
        mem = gdi32.CreateCompatibleDC(hdc)
        bmp = gdi32.CreateCompatibleBitmap(hdc, w, h)
        gdi32.SelectObject(mem, bmp)
        user32.PrintWindow(hwnd, mem, 2)

        class BIH(ctypes.Structure):
            _fields_ = [('biSize', wintypes.DWORD), ('biWidth', wintypes.LONG),
                        ('biHeight', wintypes.LONG), ('biPlanes', wintypes.WORD),
                        ('biBitCount', wintypes.WORD),
                        ('biCompression', wintypes.DWORD),
                        ('biSizeImage', wintypes.DWORD),
                        ('biXPelsPerMeter', wintypes.LONG),
                        ('biYPelsPerMeter', wintypes.LONG),
                        ('biClrUsed', wintypes.DWORD),
                        ('biClrImportant', wintypes.DWORD)]

        bi = BIH()
        bi.biSize = ctypes.sizeof(BIH)
        bi.biWidth, bi.biHeight = w, -h
        bi.biPlanes, bi.biBitCount = 1, 32
        bi.biCompression = 0
        buf = ctypes.create_string_buffer(w * h * 4)
        gdi32.GetDIBits(mem, bmp, 0, h, buf, ctypes.byref(bi), 0)
        gdi32.DeleteObject(bmp)
        gdi32.DeleteDC(mem)
        user32.ReleaseDC(hwnd, hdc)

        out.parent.mkdir(parents=True, exist_ok=True)
        from PIL import Image
        img = Image.frombuffer('RGBA', (w, h), buf, 'raw', 'BGRA', 0, 1)
        img.convert('RGB').save(out)
        return str(out)
    except Exception as e:
        print(f'  ⚠️ 截图失败: {e}')
        return ''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=18.0)
    ap.add_argument('--keep', action='store_true', help='不自动关闭窗口')
    ap.add_argument('--shot', default=str(ROOT / 'docs' / 'shots' / 'exe_vision.png'))
    args = ap.parse_args()

    if not EXE.is_file():
        print(f'  ❌ 找不到 {EXE}')
        return 1

    print('  === 验证打包后的 EXE ===')
    size_mb = EXE.stat().st_size / 1024 / 1024
    print(f'  文件: {EXE}')
    print(f'  大小: {size_mb:.1f} MB')
    print()

    # 先跑 selftest（无窗口，能验证内嵌模块）
    print('  [1/3] selftest…')
    r = subprocess.run([str(EXE), '--selftest'], capture_output=True, text=True,
                       timeout=120, encoding='utf-8', errors='replace')
    if r.returncode != 0:
        print(f'    ❌ selftest 失败 (exit {r.returncode})')
        print((r.stdout or '') + (r.stderr or ''))
        return 1
    out = (r.stdout or '')
    for line in out.strip().splitlines():
        print(f'    {line.strip()}')
    if 'vision page' not in out:
        print('    ❌ selftest 未包含 vision page')
        return 1
    print('    ✅ selftest 通过（含视觉页）')
    print()

    # 启动 GUI
    print('  [2/3] 启动 GUI（含视觉页，不自动连接相机）…')
    proc = subprocess.Popen([str(EXE)])
    _target_pids.add(proc.pid)
    t0 = time.time()
    hwnd_info = []
    while time.time() - t0 < 25:
        hwnd_info = find_window()
        if hwnd_info:
            break
        time.sleep(0.5)
    if not hwnd_info:
        print('    ❌ 25 秒内没找到窗口')
        if not args.keep:
            proc.terminate()
        return 1
    # ★ 同一标题可能对应多个 HWND（Tk 的隐藏辅助窗口 + 真正的主窗口）。
    #   必须按**窗口面积**取最大的那个，否则截到 158x26 的辅助窗口。
    def _area(h):
        r = wintypes.RECT()
        ctypes.windll.user32.GetWindowRect(h, ctypes.byref(r))
        return max(0, r.right - r.left) * max(0, r.bottom - r.top)

    hwnd, title = max(hwnd_info, key=lambda t: _area(t[0]))
    print(f'       候选窗口 {len(hwnd_info)} 个，取面积最大的')
    print(f'    ✅ 窗口已出现: {title!r}')
    print(f'       (启动耗时 {time.time()-t0:.1f}s)')
    print()

    print(f'  [3/3] 观察 {args.secs:.0f} 秒后截图…')
    time.sleep(args.secs)
    shot = grab(hwnd, Path(args.shot))
    if shot:
        print(f'    ✅ 截图: {shot}')
    else:
        print('    ⚠️ 截图失败（不影响功能验证）')

    alive = proc.poll() is None
    print(f'    进程存活: {"✅" if alive else "❌ 已退出"}')

    if not args.keep:
        try:
            proc.terminate()
            proc.wait(timeout=8)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        print('    已关闭')

    ok = bool(shot) and alive
    print()
    print('  ✅ EXE 验证通过' if ok else '  ❌ EXE 验证失败')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
