# -*- coding: utf-8 -*-
"""视觉页端到端诊断 —— 离屏启动 Tk，截图并验证双路视频与识别。

为什么不能只跑 selftest：
    selftest 只校验纯逻辑，而这一页真正的风险在 UI 层：
    画布贴图是否正常、双路流是否都收到帧、任务码是否显示。
    这些必须真起窗口才能验证，所以本脚本用 Tk 离屏渲染 + 截图。

用法:
    python diag_vision_page.py                 # 连默认板子地址，跑 12 秒后截图
    python diag_vision_page.py --host 10.33.211.46 --secs 15
    python diag_vision_page.py --offline       # 不连相机，只验证 UI 骨架
"""
from __future__ import annotations

import argparse
import importlib.util
import os
import sys
import time
import tkinter as tk
from pathlib import Path

# 本脚本位于 tools/，工程根是上一级，运行期源码在 <根>/src/。
HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SRC = ROOT / 'src'
for _p in (str(SRC), str(HERE)):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='10.33.211.46')
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--secs', type=float, default=12.0)
    ap.add_argument('--offline', action='store_true')
    ap.add_argument('--shot', default=str(ROOT / 'docs' / 'shots' / 'vision_page.png'))
    args = ap.parse_args()

    T = _load('diag_ui_theme', SRC / 'ui_theme.py')
    vis = _load('diag_vision_page', SRC / 'vision_page.py')

    print('  === 视觉页诊断 ===')
    print(f'  板子: {args.host}:{args.port}   运行 {args.secs}s')
    if args.offline:
        print('  模式: 离线（不连相机）')
    print()

    root = tk.Tk()
    root.title('视觉页诊断')
    root.geometry('1400x900+40+40')
    T.dpi_aware()
    T.apply_theme(root)

    app = vis.App(root, embedded=False)
    app.host_var.set(args.host)
    app.port_var.set(str(args.port))

    if not args.offline:
        root.after(300, app.on_connect)
    else:
        app.log('离线模式：只验证 UI 骨架')

    checks = {}

    def sample():
        """采集中间态用于报告。"""
        checks['main_frames'] = app.reader_main.frames if app.reader_main else 0
        checks['qr_frames'] = app.reader_qr.frames if app.reader_qr else 0
        checks['main_conn'] = bool(app.reader_main and app.reader_main.connected)
        checks['qr_conn'] = bool(app.reader_qr and app.reader_qr.connected)
        checks['canvas_main_items'] = len(app.canvas_main.find_all())
        checks['canvas_qr_items'] = len(app.canvas_qr.find_all())
        checks['scan_count'] = app.scan_count
        checks['scan_hit'] = app.scan_hit
        # 识别自 2026-10-15 起改由板端做（板端 zxing），PC 端不再持有解码器：
        # 既没有 vis.HAVE_QR 常量，App 上也没有 detector 属性。
        # 这里只记录「本机是否具备本地解码能力」，缺失是**正常**的，不算失败。
        checks['has_qr_module'] = False
        checks['detector'] = '板端识别（PC 端无需解码器）'
        try:
            checks['task_label'] = app.lbl_task.cget('text')
            checks['digits_label'] = app.lbl_digits.cget('text')
        except Exception:
            pass

    def _finish():
        """采样并退出。

        ★ 必须兜异常：原来写成 `lambda: (sample(), root.quit())`，一旦 sample()
          抛异常（曾因 vis.HAVE_QR 不存在而必然抛），root.quit() 就永远执行不到，
          窗口不关、mainloop 不停 —— 诊断脚本会**无限期挂住**而不报错。
        """
        try:
            sample()
        except Exception as e:
            print(f'  ⚠️ 采样失败: {type(e).__name__}: {e}')
        finally:
            root.quit()

    root.after(int(args.secs * 1000), _finish)
    root.mainloop()

    # ── 截图 ──────────────────────────────────────────────────────────────
    shot = Path(args.shot)
    shot.parent.mkdir(parents=True, exist_ok=True)
    saved = ''
    try:
        root.update_idletasks()
        root.update()
        time.sleep(0.3)
        # Windows 上用 PrintWindow 抓窗口（对 Tk 有效）
        import ctypes
        from ctypes import wintypes

        hwnd = ctypes.windll.user32.GetParent(root.winfo_id())
        if not hwnd:
            hwnd = root.winfo_id()
        rect = wintypes.RECT()
        ctypes.windll.user32.GetWindowRect(hwnd, ctypes.byref(rect))
        w = rect.right - rect.left
        h = rect.bottom - rect.top
        if w > 0 and h > 0:
            hdc = ctypes.windll.user32.GetWindowDC(hwnd)
            mem = ctypes.windll.gdi32.CreateCompatibleDC(hdc)
            bmp = ctypes.windll.gdi32.CreateCompatibleBitmap(hdc, w, h)
            ctypes.windll.gdi32.SelectObject(mem, bmp)
            ctypes.windll.user32.PrintWindow(hwnd, mem, 2)

            class BITMAPINFOHEADER(ctypes.Structure):
                _fields_ = [('biSize', wintypes.DWORD),
                            ('biWidth', wintypes.LONG),
                            ('biHeight', wintypes.LONG),
                            ('biPlanes', wintypes.WORD),
                            ('biBitCount', wintypes.WORD),
                            ('biCompression', wintypes.DWORD),
                            ('biSizeImage', wintypes.DWORD),
                            ('biXPelsPerMeter', wintypes.LONG),
                            ('biYPelsPerMeter', wintypes.LONG),
                            ('biClrUsed', wintypes.DWORD),
                            ('biClrImportant', wintypes.DWORD)]

            bi = BITMAPINFOHEADER()
            bi.biSize = ctypes.sizeof(BITMAPINFOHEADER)
            bi.biWidth = w
            bi.biHeight = -h
            bi.biPlanes = 1
            bi.biBitCount = 32
            bi.biCompression = 0
            buf = ctypes.create_string_buffer(w * h * 4)
            ctypes.windll.gdi32.GetDIBits(mem, bmp, 0, h, buf,
                                          ctypes.byref(bi), 0)
            ctypes.windll.gdi32.DeleteObject(bmp)
            ctypes.windll.gdi32.DeleteDC(mem)
            ctypes.windll.user32.ReleaseDC(hwnd, hdc)
            # BGRA -> PNG via Tk PhotoImage 的 PPM 并不合适，改用 PIL（若有）
            try:
                from PIL import Image
                img = Image.frombuffer('RGBA', (w, h), buf, 'raw', 'BGRA', 0, 1)
                img.convert('RGB').save(shot)
                saved = str(shot)
            except ImportError:
                # 没有 PIL：退化成 PPM（仍可人工查看）
                ppm = shot.with_suffix('.ppm')
                with open(ppm, 'wb') as f:
                    f.write(b'P6\n%d %d\n255\n' % (w, h))
                    for y in range(h):
                        row = buf[y * w * 4:(y + 1) * w * 4]
                        for x in range(w):
                            b, g, r = row[x * 4], row[x * 4 + 1], row[x * 4 + 2]
                            f.write(bytes((r, g, b)))
                saved = str(ppm)
    except Exception as e:
        print(f'  ⚠️ 截图失败: {e}')

    try:
        app.shutdown()
        root.destroy()
    except Exception:
        pass

    # ── 报告 ──────────────────────────────────────────────────────────────
    print('  === 结果 ===')
    print(f'    识别位置        : 板端（PC 端不解码，符合设计）')
    if not args.offline:
        print(f'    主相机          : {"✅" if checks.get("main_conn") else "❌"} '
              f'{checks.get("main_frames")} 帧')
        print(f'    扫码相机        : {"✅" if checks.get("qr_conn") else "❌"} '
              f'{checks.get("qr_frames")} 帧')
        print(f'    主相机画布      : {checks.get("canvas_main_items")} 个图元 '
              f'{"✅" if checks.get("canvas_main_items", 0) > 0 else "❌"}')
        print(f'    扫码画布        : {checks.get("canvas_qr_items")} 个图元 '
              f'{"✅" if checks.get("canvas_qr_items", 0) > 0 else "❌"}')
        print(f'    识别次数/命中   : {checks.get("scan_count")} / {checks.get("scan_hit")}')
        print(f'    任务码显示      : {checks.get("task_label")!r}')
        print(f'    12位数字显示    : {checks.get("digits_label")!r}')
    if saved:
        print(f'    截图            : {saved}')

    # 判定。
    # ★ 不再检查 has_qr_module：识别自 2026-10-15 起由板端完成，
    #   PC 端没有解码器是**设计如此**，不是缺失（原来这里恒判失败）。
    ok = True
    reasons = []
    if not args.offline:
        if not checks.get('main_conn'):
            ok = False
            reasons.append('主相机未连接')
        if not checks.get('qr_conn'):
            ok = False
            reasons.append('扫码相机未连接')
        if checks.get('canvas_main_items', 0) <= 0:
            ok = False
            reasons.append('主相机画布无内容')
        if checks.get('canvas_qr_items', 0) <= 0:
            ok = False
            reasons.append('扫码画布无内容')
    print()
    if ok:
        print('  ✅ 诊断通过')
        return 0
    print('  ❌ 诊断失败: ' + '; '.join(reasons))
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
