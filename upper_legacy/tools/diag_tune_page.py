"""视觉调参页端到端验收：真开窗口 + 真建 SSH 隧道 + 真拉参数/改参数。

为什么不能只跑 run_selftest：
  自检只验「界面能建起来、连不上时降级」。真正容易坏的是**跨进程链路**
  —— ssh -L 转发、板端 8091 的响应、滑块到 DiskCfg 的传导，这些必须
  真连一次才知道。而真连需要 mainloop 在跑（Tk 的 after 链要事件循环
  才前进），所以这里用 root.mainloop() + 定时退出，而不是 update() 循环
  —— 用过 update() 轮询，标签会显示假值（探针饿死事件循环），踩过。

验收项：
  1. 窗口起来，调参页存在；
  2. 点「连接板端视觉」→ 隧道通 → 参数面板建出滑条；
  3. state 轮询真的拿到 frames_in / process_ms（证明链路活）；
  4. 改一个参数（chroma_min）→ 板端 cfg 真的变了；
  5. 恢复默认 → 板端 cfg 回到 22/23.5；
  6. probe 返回候选明细且能填进 Treeview。
"""
from __future__ import annotations

import json
import sys
import time
import tkinter as tk
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / "src"
sys.path.insert(0, str(SRC))

import unified_upper as U  # noqa: E402

HOST = sys.argv[1] if len(sys.argv) > 1 else "10.128.203.46"
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 45.0

result = {"steps": [], "fails": []}


def log(step, ok, detail=""):
    result["steps"].append((step, bool(ok), detail))
    if not ok:
        result["fails"].append(f"{step}: {detail}")
    print(("  ✅ " if ok else "  ❌ ") + step + (f"  {detail}" if detail else ""),
          flush=True)


def main():
    root = tk.Tk()
    root.geometry("1400x860+40+30")
    app = tk.Frame(root)
    app.pack(fill="both", expand=True)
    upper = U.UnifiedApp(root)

    page = upper.tune
    page.host_var.set(HOST)
    log("窗口与调参页就绪", page is not None)

    state = {"phase": "connect", "t0": time.time(), "seen_frames": 0,
             "cfg_before": None, "cfg_changed": None, "cfg_reset": None,
             "probe_ok": False, "probe_rows": 0, "poll_ok": False}

    def arm_connect():
        print(f"── 连接 {HOST} …", flush=True)
        page.connect()

    def phase_connect():
        # 等隧道 + 首次 state 成功
        if page.client is not None and page.last_state:
            node = (page.last_state.get("node") or {})
            state["poll_ok"] = int(node.get("frames_in") or 0) > 0
            params = page.last_state.get("params") or []
            log("SSH 隧道建立", page.tunnel.alive,
                f"本地 {page.tunnel.local_port} → 板端 {page.tunnel.remote_port}")
            log("参数表已拉到", len(params) >= 10, f"{len(params)} 项")
            log("state 轮询有真实数据", state["poll_ok"],
                f"frames_in={node.get('frames_in')} "
                f"process_ms={node.get('process_ms')}")
            # 进入改参数阶段：把 chroma_min 拖到一个明显不同的值
            eff = {p["name"]: p["value"] for p in params}
            state["cfg_before"] = dict(eff)
            entry = page._sliders.get("chroma_min")
            if entry is None:
                log("找到 chroma_min 滑块", False, "滑块不存在")
                root.after(400, root.quit)
                return
            entry["var"].set(30.0)
            page._commit("chroma_min")
            state["phase"] = "check_change"
            root.after(1200, phase_check_change)
            return
        if time.time() - state["t0"] > 25:
            log("SSH 隧道建立", False,
                f"超时；页面状态：{page.lbl_conn.cget('text')}")
            root.after(300, root.quit)
        else:
            root.after(400, phase_connect)

    def phase_check_change():
        st = page.last_state or {}
        eff = {p["name"]: p["value"] for p in (st.get("params") or [])}
        state["cfg_changed"] = eff
        ok = abs(float(eff.get("chroma_min") or 0) - 30.0) < 0.01
        log("改 chroma_min=30 已生效", ok,
            f"板端回读 chroma_min={eff.get('chroma_min')}"
            f"（原 {state['cfg_before'].get('chroma_min')}）")
        # 恢复默认
        page.reset_params()
        state["phase"] = "check_reset"
        root.after(1600, phase_check_reset)

    def phase_check_reset():
        st = page.last_state or {}
        eff = {p["name"]: p["value"] for p in (st.get("params") or [])}
        state["cfg_reset"] = eff
        ok = abs(float(eff.get("chroma_min") or 0) - 23.5) < 0.01
        log("恢复默认生效", ok, f"板端回读 chroma_min={eff.get('chroma_min')}")
        # 拉候选明细
        page.probe_once()
        state["phase"] = "check_probe"
        root.after(2000, phase_check_probe)

    def phase_check_probe():
        rows = page.tree.get_children()
        cands = (page.last_probe or {}).get("candidates") or []
        state["probe_rows"] = len(rows)
        state["probe_ok"] = bool(cands) and len(rows) == len(cands)
        log("候选明细已填表", state["probe_ok"],
            f"Treeview {len(rows)} 行 / API {len(cands)} 个候选")
        kept = [r for r in cands if r.get("kept")]
        log("probe 检出真实物料", len(kept) >= 1,
            f"{len(kept)} 件：" + " ".join(
                f"{r['slug']}({r['cx']:.0f},{r['cy']:.0f})" for r in kept))
        state["phase"] = "done"
        root.after(300, root.quit)

    root.after(900, arm_connect)
    root.after(1200, phase_connect)
    root.after(int(SECS * 1000), lambda: (log("总时限", False, "超时退出"),
                                          root.quit()))
    root.mainloop()

    try:
        upper.shutdown()
    except Exception:                                      # noqa: BLE001
        pass
    try:
        root.destroy()
    except Exception:                                      # noqa: BLE001
        pass

    print()
    if result["fails"]:
        print(f"❌ {len(result['fails'])} 项失败")
        for f in result["fails"]:
            print("   " + f)
        return 1
    print(f"✅ 全部 {len(result['steps'])} 项通过")
    print(json.dumps({k: v for k, v in state.items() if k != "phase"},
                     ensure_ascii=False, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
