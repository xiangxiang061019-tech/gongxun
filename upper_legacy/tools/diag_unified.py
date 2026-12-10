# -*- coding: utf-8 -*-
"""统一上位机端到端诊断 —— 离屏启动完整 GUI，验证四个页签与视觉页。

为什么要起完整 GUI 而不只测视觉页：
    视觉页嵌在 Notebook 里，风险在于「嵌入式模式下」的行为 ——
    主题热切换重绘、页签切换时视频是否继续、shutdown 是否正确释放线程。
    这些只有把 unified_upper 整起来才能验证。

用法:
    python diag_unified.py                         # 12 秒，自动连视觉页
    python diag_unified.py --secs 20 --host 10.128.203.46
    python diag_unified.py --no-connect            # 不连相机，只验证骨架
    python diag_unified.py --start-board           # 额外测「启动板子推流」按钮
    python diag_unified.py --fake-board            # 本机起假板子(MJPEG+识别结果)
                                                   # 无真板也能全链路回归
"""
from __future__ import annotations

import argparse
import ctypes
import importlib.util
import socket
import sys
import threading
import time
import tkinter as tk
from ctypes import wintypes
from pathlib import Path

# 本脚本位于 tools/，工程根是上一级，运行期源码在 <根>/src/。
HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SRC = ROOT / 'src'
for _p in (str(SRC), str(HERE)):
    if _p not in sys.path:
        sys.path.insert(0, _p)


# ── 假板子：本机 MJPEG 服务 + 识别结果 JSON ──────────────────────────────────
def run_fake_board(port: int, stop: threading.Event):
    """在本机起一个极简「板子」：/stream 与 /qr/stream 推运动渐变图，
    /qr/result 返回稳定 JSON。用于没有真板时的全链路回归。"""
    try:
        from PIL import Image, ImageDraw
    except Exception:
        print('  [warn] 无 PIL，假板子不可用')
        return
    import io
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    def jpeg(color, text):
        img = Image.new('RGB', (320, 240), color)
        d = ImageDraw.Draw(img)
        d.text((20, 100), text, fill='white')
        buf = io.BytesIO()
        img.save(buf, 'JPEG', quality=70)
        return buf.getvalue()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path in ('/stream', '/qr/stream'):
                self.send_response(200)
                self.send_header('Content-Type',
                                 'multipart/x-mixed-replace; '
                                 'boundary=frameboundary')
                self.end_headers()
                color = (30, 90, 160) if self.path == '/stream' else (150, 60, 30)
                text = 'FAKE MAIN' if self.path == '/stream' else 'FAKE QR'
                while not stop.is_set():
                    try:
                        self.wfile.write(b'--frameboundary\r\n')
                        data = jpeg(color, text)
                        self.wfile.write(
                            f'Content-Length: {len(data)}\r\n\r\n'.encode())
                        self.wfile.write(data + b'\r\n')
                        self.wfile.flush()
                    except Exception:
                        return
                    stop.wait(0.1)
            elif self.path == '/qr/result':
                body = (b'{"task":"A1","digits":"123 456 789 012",'
                        b'"points":[],"decoder":"fake","ms":1,"scans":2,'
                        b'"hits":2,"streak":2,"confirmed":true,'
                        b'"enabled":true,"error":null}')
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_response(404)
                self.end_headers()

    try:
        srv = ThreadingHTTPServer(('127.0.0.1', port), H)
    except Exception as e:
        print(f'  [warn] 假板子端口 {port} 占用: {e}')
        return
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f'  [fake-board] 127.0.0.1:{port} 上线')
    while not stop.is_set():
        stop.wait(30.0)


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def grab_window(root: tk.Tk, out: Path) -> str:
    """抓 Tk 窗口截图（Windows PrintWindow）。"""
    try:
        root.update_idletasks()
        root.update()
        time.sleep(0.4)
        hwnd = ctypes.windll.user32.GetParent(root.winfo_id()) or root.winfo_id()
        rect = wintypes.RECT()
        ctypes.windll.user32.GetWindowRect(hwnd, ctypes.byref(rect))
        w, h = rect.right - rect.left, rect.bottom - rect.top
        if w <= 0 or h <= 0:
            return ''
        hdc = ctypes.windll.user32.GetWindowDC(hwnd)
        gdi = ctypes.windll.gdi32
        mem = gdi.CreateCompatibleDC(hdc)
        bmp = gdi.CreateCompatibleBitmap(hdc, w, h)
        gdi.SelectObject(mem, bmp)
        ctypes.windll.user32.PrintWindow(hwnd, mem, 2)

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
        gdi.GetDIBits(mem, bmp, 0, h, buf, ctypes.byref(bi), 0)
        gdi.DeleteObject(bmp)
        gdi.DeleteDC(mem)
        ctypes.windll.user32.ReleaseDC(hwnd, hdc)

        out.parent.mkdir(parents=True, exist_ok=True)
        from PIL import Image
        img = Image.frombuffer('RGBA', (w, h), buf, 'raw', 'BGRA', 0, 1)
        img.convert('RGB').save(out)
        return str(out)
    except Exception as e:
        print(f'  [warn] 截图失败: {e}')
        return ''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='10.128.203.46')
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--secs', type=float, default=12.0)
    ap.add_argument('--no-connect', action='store_true')
    ap.add_argument('--start-board', action='store_true',
                    help='额外点击「启动板子推流」按钮（会 SSH 到板子）')
    ap.add_argument('--shot', default=str(ROOT / 'docs' / 'shots' / 'unified_vision.png'))
    ap.add_argument('--fake-board', action='store_true',
                    help='本机起假板子（MJPEG+识别结果），无真板也能回归')
    args = ap.parse_args()

    fake_stop = None
    if args.fake_board:
        fake_stop = threading.Event()
        threading.Thread(target=run_fake_board, args=(args.port, fake_stop),
                         daemon=True).start()
        args.host = '127.0.0.1'
        time.sleep(0.5)

    uu = _load('diag_unified_upper', SRC / 'unified_upper.py')
    # unified_upper._load_module 用「unified_vision_page」这个名字加载视觉页，
    # 诊断里必须 patch 同一个模块对象，伪造才对 on_connect 生效。
    _vp = sys.modules['unified_vision_page']

    print('  === 统一上位机诊断 ===')
    print(f'  运行 {args.secs}s   视觉页连 {args.host}:{args.port}')
    print()

    root = tk.Tk()
    app = uu.UnifiedApp(root)
    # 记录门禁初始状态（必须在伪造 _ssh_ready 之前）
    app.vision._gate_initial_locked = (
        str(app.vision.btn_connect.instate(['disabled'])) == 'True')
    pending = getattr(app, '_fullscreen_after_id', None)
    if pending is not None:
        try:
            root.after_cancel(pending)
        except Exception:
            pass
        app._fullscreen_after_id = None
    app.set_fullscreen(False)
    root.geometry('1520x940+30+30')

    def goto_vision():
        idx = app.notebook.index(app.vision_page)
        app.notebook.select(idx)
        app.vision.host_var.set(args.host)
        app.vision.port_var.set(str(args.port))
        if args.start_board:
            app.vision.on_start_board()
        elif not args.no_connect:
            # 新门禁：SSH 未连接时 on_connect 会被拦截。诊断里伪造
            # 「SSH 会话已连接」——把检查函数临时替换为恒真，验证
            # 「解锁后能连」的完整路径。
            app.vision._ssh_ready = True
            app.vision.btn_connect.configure(state='normal')
            _vp._session_ssh_ready = (lambda w: True)  # 伪造 SSH 会话
            app.vision.on_connect()
    root.after(400, goto_vision)

    results = {}

    def sample():
        v = app.vision
        results['tabs'] = app.notebook.index('end')
        results['active_tab'] = app.notebook.index(app.notebook.select())
        results['main_frames'] = v.reader_main.frames if v.reader_main else 0
        results['qr_frames'] = v.reader_qr.frames if v.reader_qr else 0
        results['main_conn'] = bool(v.reader_main and v.reader_main.connected)
        results['qr_conn'] = bool(v.reader_qr and v.reader_qr.connected)
        results['canvas_main'] = len(v.canvas_main.find_all())
        results['canvas_qr'] = len(v.canvas_qr.find_all())
        results['scan_count'] = v.scan_count
        results['scan_hit'] = v.scan_hit
        results['task'] = v.lbl_task.cget('text')
        results['digits'] = v.lbl_digits.cget('text')
        results['task_hook'] = getattr(app, 'task_code', '') or ''
        results['board_btn'] = hasattr(v, 'btn_start_board')
        # 新增：SSH 门禁诊断（未伪造前的初始状态必须锁定）
        results['gate_initial'] = getattr(v, '_gate_initial_locked', None)
        results['gate_now'] = getattr(v, '_ssh_ready', False)
        results['btn_locked'] = str(v.btn_connect.instate(['disabled']))
        try:
            app.set_theme('light')
            results['theme_light_ok'] = True
            app.set_theme('dark')
            results['theme_dark_ok'] = True
        except Exception as e:
            results['theme_err'] = str(e)[:80]

    root.after(int(args.secs * 1000), lambda: (sample(), root.quit()))
    root.mainloop()

    shot = grab_window(root, Path(args.shot))
    try:
        app.shutdown()
        root.destroy()
    except Exception:
        pass
    if fake_stop is not None:
        fake_stop.set()

    print('  === 结果 ===')
    print(f'    页签数量        : {results.get("tabs")} '
          f'{"OK" if results.get("tabs") == 4 else "FAIL"}')
    print(f'    当前页签索引    : {results.get("active_tab")}  (3 = 视觉页)')
    print(f'    启动板子推流按钮: '
          f'{"存在" if results.get("board_btn") else "缺失"}')
    print(f'    SSH 门禁        : 初始'
          f'{"锁定" if results.get("gate_initial") else "未锁定(异常)"} / '
          f'现在{"解锁(伪造)" if results.get("gate_now") else "锁定"} / '
          f'按钮当前{results.get("btn_locked")}')
    if not args.no_connect:
        print(f'    主相机          : {"OK" if results.get("main_conn") else "FAIL"} '
              f'{results.get("main_frames")} 帧')
        print(f'    扫码相机        : {"OK" if results.get("qr_conn") else "FAIL"} '
              f'{results.get("qr_frames")} 帧')
        print(f'    主画面布图元    : {results.get("canvas_main")}')
        print(f'    扫码画布图元    : {results.get("canvas_qr")}')
        print(f'    板端扫描/命中   : {results.get("scan_count")} / {results.get("scan_hit")}')
        print(f'    任务码显示      : {results.get("task")!r}')
        print(f'    12位数字        : {results.get("digits")!r}')
        print(f'    主窗口收到任务码: {results.get("task_hook")!r}')
    print(f'    主题热切换      : '
          f'亮 {"OK" if results.get("theme_light_ok") else "FAIL"} / '
          f'暗 {"OK" if results.get("theme_dark_ok") else "FAIL"}')
    if results.get('theme_err'):
        print(f'      错误: {results["theme_err"]}')
    if shot:
        print(f'    截图            : {shot}')

    ok = True
    bad = []
    if results.get('tabs') != 4:
        ok = False
        bad.append('页签数不为 4')
    if not results.get('board_btn'):
        ok = False
        bad.append('缺少启动板子推流按钮')
    if results.get('gate_initial') is not True:
        ok = False
        bad.append('SSH 门禁初始未锁定')
    if not (results.get('theme_light_ok') and results.get('theme_dark_ok')):
        ok = False
        bad.append('主题热切换失败')
    if not args.no_connect:
        if not results.get('main_conn'):
            ok = False
            bad.append('主相机未连接')
        if not results.get('qr_conn'):
            ok = False
            bad.append('扫码相机未连接')
        if results.get('canvas_main', 0) <= 0:
            ok = False
            bad.append('主画面布空')
        if results.get('canvas_qr', 0) <= 0:
            ok = False
            bad.append('扫码画布空')
        if not results.get('task'):
            ok = False
            bad.append('未收到任务码')
    print()
    print('  ✅ 诊断通过' if ok else ('  ❌ 诊断失败: ' + '; '.join(bad)))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
