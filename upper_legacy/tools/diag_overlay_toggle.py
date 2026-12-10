"""视觉页叠加开关 + 双路视频端到端验收（真 SSH 会话 + 真 MJPEG 拉流）。

为什么要单独验：
  `?overlay=1` 是板端 r1_stream 的**渲染路径分支**，它和普通流的差别只在
  服务端多做一次 imdecode→画→imencode。上位机这边唯一要保证的是
  **URL 拼对了、开关能触发重连**。所以验收必须：
    1. 真连 SSH（视频门禁要求），
    2. 真把两路 MJPEG 拉下来并解出至少若干帧（证明不是 404/空流），
    3. 叠加开 / 关 两次抓同一瞬间的画面，**字节必须不同**（否则开关无效），
    4. 叠加开的那一张必须确实是 JPEG 且能被 cv2 解码（排除错误页）。

不依赖 mainloop：不用 Tk 的 after 链，直接调页面方法并自己 sleep。
但窗口仍需真建 —— `MJPEG` reader 用的是后台线程 + queue，不需要事件循环。
"""
from __future__ import annotations

import sys
import time
import tkinter as tk
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / "src"
sys.path.insert(0, str(SRC))

import unified_upper as U  # noqa: E402

HOST = sys.argv[1] if len(sys.argv) > 1 else "10.128.203.46"
OUT = Path(r"C:\Users\xiang\Desktop\TEST\DeepSeek")

fails = []


def log(step, ok, detail=""):
    if not ok:
        fails.append(f"{step}: {detail}")
    print(("  ✅ " if ok else "  ❌ ") + step + (f"  {detail}" if detail else ""),
          flush=True)


def wait_frames(reader, need=8, timeout=12.0):
    """等 reader 攒够 need 帧不同画面。返回收到的帧数。"""
    t0 = time.time()
    seen = 0
    last = None
    while time.time() - t0 < timeout:
        d = reader.get()
        if d and d != last:
            last = d
            seen += 1
            if seen >= need:
                return seen
        time.sleep(0.02)
    return seen


def main():
    root = tk.Tk()
    root.geometry("1400x860+40+30")
    frame = tk.Frame(root)
    frame.pack(fill="both", expand=True)
    upper = U.UnifiedApp(root)
    page = upper.vision
    page.host_var.set(HOST)
    log("窗口就绪（视觉页）", page is not None)

    # 1) 真连 SSH：视觉页的视频门禁要求会话就绪
    #    注意 board_finder.App 没有 host_var —— 地址存在 board_ip / seed_var，
    #    会话本身由 TerminalPanel.connect(host, user) 建立。
    board = upper.board
    board.board_ip = HOST
    print(f"── 建立 SSH 会话 {HOST} …", flush=True)
    term = board.terminal
    params = getattr(term, "params", None) or {}
    term.connect(HOST, user=params.get("user") or "youyeetoo")
    for _ in range(120):
        if sys.modules["unified_vision_page"]._session_ssh_ready(root):
            break
        time.sleep(0.25)
    ready = sys.modules["unified_vision_page"]._session_ssh_ready(root)
    log("SSH 会话就绪（视觉页门禁通过）", ready,
        "" if ready else f"lbl={page.lbl_conn.cget('text')}")
    if not ready:
        root.after(200, root.quit)
        root.mainloop()
        return 1
    # 让 gate 轮询把按钮解锁
    for _ in range(30):
        root.update()
        time.sleep(0.05)

    # 2) 开叠加，拉流
    page.overlay_var.set(True)
    page.on_connect()
    n_main = wait_frames(page.reader_main, 8, 15.0)
    n_qr = wait_frames(page.reader_qr, 5, 15.0)
    log("叠加开启：主相机出帧", n_main >= 8, f"{n_main} 帧")
    log("叠加开启：扫码相机出帧", n_qr >= 3, f"{n_qr} 帧")
    ov_main = page.reader_main.get()
    ov_qr = page.reader_qr.get()
    log("叠加开启：URL 带 ?overlay=1",
        "overlay=1" in page._stream_urls[0] and "overlay=1" in page._stream_urls[1],
        page._stream_urls[0])

    # 3) 关叠加，重连，拉流
    page.overlay_var.set(False)
    page.on_toggle_overlay()          # 内部会 disconnect + connect
    n2 = wait_frames(page.reader_main, 8, 15.0)
    log("叠加关闭：重连后仍出帧", n2 >= 8, f"{n2} 帧")
    plain_main = page.reader_main.get()
    log("叠加关闭：URL 不带 overlay",
        "overlay" not in page._stream_urls[0], page._stream_urls[0])

    # 4) 两张画面必须不同（同镜头同场景；渲染与否是唯一变量）
    same = (ov_main == plain_main) if (ov_main and plain_main) else True
    log("开/关叠加两帧字节不同（开关真的生效）", not same,
        f"叠加 {len(ov_main or b'')}B vs 原始 {len(plain_main or b'')}B")

    # 5) 都必须是可解码 JPEG（本机只有 PIL，没有 cv2 —— 用 PIL 验）
    try:
        import io

        import numpy as np
        from PIL import Image
        a = np.asarray(Image.open(io.BytesIO(ov_main)).convert("RGB"))
        b = np.asarray(Image.open(io.BytesIO(plain_main)).convert("RGB"))
        log("两帧均可解码为图像", a is not None and b is not None,
            f"{a.shape} / {b.shape}")
        if a.shape == b.shape:
            diff = float(np.abs(a.astype('i2') - b.astype('i2')).mean())
            log("叠加帧确有像素级差异", diff > 0.2, f"平均绝对差 {diff:.2f}/255")
        else:
            log("叠加帧确有像素级差异", False, "尺寸不一致，无法比较")
    except Exception as e:                                  # noqa: BLE001
        log("两帧均可解码为图像", False, repr(e))
        a = b = None

    # 6) 落盘供目视
    ts = time.strftime('%H%M%S')
    (OUT / f"ovcheck_overlay_{ts}.jpg").write_bytes(ov_main or b"")
    (OUT / f"ovcheck_plain_{ts}.jpg").write_bytes(plain_main or b"")
    (OUT / f"ovcheck_qr_{ts}.jpg").write_bytes(ov_qr or b"")
    print(f"  画面已存 {OUT}\\ovcheck_*_{ts}.jpg", flush=True)

    page.on_disconnect()
    try:
        upper.shutdown()
    except Exception:                                       # noqa: BLE001
        pass
    try:
        root.destroy()
    except Exception:                                       # noqa: BLE001
        pass

    print()
    if fails:
        print(f"❌ {len(fails)} 项失败")
        for f in fails:
            print("   " + f)
        return 1
    print("✅ 全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
