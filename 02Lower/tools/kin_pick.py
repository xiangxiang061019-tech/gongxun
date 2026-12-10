#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把“纸片测试”的四个方向换算成唯一匹配的运动学变体，并可一键写入+编译+烧录。

用法（交互）：
    py -3 tools/kin_pick.py
    # 按提示依次输入 FL/FR/RR/RL 的纸片去向：后左 / 后右 / 前左 / 前右

用法（一条命令）：
    py -3 tools/kin_pick.py --fl 后左 --fr 后右 --rr 后左 --rl 后右
    py -3 tools/kin_pick.py --fl 后左 --fr 后右 --rr 后左 --rl 后右 --apply

换算依据
--------
前进时轮下纸片被搓的方向 ∝ (-1, s)：
    后左 -> s=+1      后右 -> s=-1
    前右 -> s=+1      前左 -> s=-1
标准 X 型的 s 向量（行序 FL/FR/RR/RL）恒为 (-1, +1, -1, +1)；
某个轮子滚筒被镜像安装，就是该位取反。所以 4 个 s 值唯一确定变体 0..7。
"""

import argparse
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# 变体号 -> (说明, s 向量 FL/FR/RR/RL)，s = ±1
S_TABLE = {
    0: ("标准 X 型（四轮手性一致）", (-1, +1, -1, +1)),
    1: ("左侧 FL+RL 镜像", (+1, +1, -1, -1)),
    2: ("右侧 FR+RR 镜像", (-1, -1, +1, +1)),
    3: ("前侧 FL+FR 镜像", (+1, -1, -1, +1)),
    4: ("后侧 RR+RL 镜像", (-1, +1, +1, -1)),
    5: ("对角 FL+RR 镜像", (+1, +1, +1, +1)),
    6: ("对角 FR+RL 镜像", (-1, -1, -1, -1)),
    7: ("四轮全镜像（O 型）", (+1, -1, +1, -1)),
}

# 同一 s 向量、但 ω 系数不同的“对调型”变体，用于旋转不对时换着试
S_PARTNER = {0: 11, 1: 13, 2: 14, 3: 10, 4: 8, 5: 9, 6: 12, 7: 15}

_DIR_TO_S = {
    "后左": +1, "前右": +1,
    "后右": -1, "前左": -1,
}


def s_from_dir(text):
    t = (text or "").strip().replace(" ", "")
    if t in _DIR_TO_S:
        return _DIR_TO_S[t]
    raise SystemExit("看不懂的方向：%r（只能是 后左/后右/前左/前右）" % text)


def find_variant(s_vec):
    for v, (_, sv) in S_TABLE.items():
        if sv == tuple(s_vec):
            return v
    return None


def patch_config(variant):
    path = os.path.join(ROOT, "APP", "app_config.h")
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()
    new, n = re.subn(r"(#define\s+CHASSIS_KIN_VARIANT_DEFAULT\s+)\d+U",
                     r"\g<1>%dU" % variant, text)
    if n == 0:
        raise SystemExit("没在 app_config.h 里找到 CHASSIS_KIN_VARIANT_DEFAULT")
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write(new)
    print("已写入 %s: CHASSIS_KIN_VARIANT_DEFAULT = %dU" % (path, variant))


def build_and_flash():
    uv = r"C:\Users\xiang\AppData\Local\Keil_v5\UV4\UV4.exe"
    proj = os.path.join(ROOT, "MDK-ARM", "S2.uvprojx")
    logdir = os.path.join(ROOT, "MDK-ARM", "buildlogs")
    os.makedirs(logdir, exist_ok=True)
    for action, logname in (("-b", "kin_pick_build.log"), ("-f", "kin_pick_flash.log")):
        log = os.path.join(logdir, logname)
        if os.path.exists(log):
            os.remove(log)
        print("UV4 %s ..." % action)
        p = subprocess.run([uv, action, proj, "-j0", "-o", log])
        if p.returncode != 0:
            raise SystemExit("UV4 %s 失败，exit=%d，看 %s" % (action, p.returncode, log))
        if os.path.exists(log):
            with open(log, "r", encoding="utf-8", errors="replace") as f:
                tail = [ln for ln in f.read().splitlines() if ln.strip()][-4:]
            print("   " + "\n   ".join(tail))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fl")
    ap.add_argument("--fr")
    ap.add_argument("--rr")
    ap.add_argument("--rl")
    ap.add_argument("--apply", action="store_true", help="写入宏并编译+烧录")
    a = ap.parse_args()

    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

    dirs = [a.fl, a.fr, a.rr, a.rl]
    if any(d is None for d in dirs):
        print("依次输入纸片去向（后左/后右/前左/前右）：")
        names = ["FL 前左(地址1)", "FR 前右(地址2)", "RR 后右(地址3)", "RL 后左(地址4)"]
        dirs = []
        for n in names:
            dirs.append(input("  %-16s -> " % n).strip())

    s_vec = [s_from_dir(d) for d in dirs]
    variant = find_variant(s_vec)
    print("\n各轮手性 s = FL%+d FR%+d RR%+d RL%+d" % tuple(s_vec))
    if variant is None:
        raise SystemExit("这四个值不构成任何已知变体，检查是否测错/看错方向")

    desc = S_TABLE[variant][0]
    partner = S_PARTNER[variant]
    print("匹配变体：%d  —— %s" % (variant, desc))
    print("若平移正确但【旋转】不对，改试同 s 的对调型变体 %d。" % partner)

    if a.apply:
        patch_config(variant)
        build_and_flash()
        print("\n完成。请上地面验证：左移/右移应平移，旋转应原地转。")
    else:
        print("\n确认无误后执行：")
        print("  py -3 tools\\kin_pick.py %s --apply"
              % " ".join("--%s %s" % (k, d) for k, d in zip(["fl", "fr", "rr", "rl"], dirs)))


if __name__ == "__main__":
    main()
