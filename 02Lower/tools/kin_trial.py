#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""运动学变体试车器：按一次键做一个动作，用 OPS9 位姿量出真实位移。

固件已把 16 组“每轮 vy/yaw 修正”做成运行期可选的变体（APP/chassis.c:
kin_variants），本工具在速度帧保留字节 [13] 里下发变体号，**不用重新烧录**。

用法：
    cd C:\\Users\\xiang\\Desktop\\project\\IndustrialTraining\\02Lower
    py -3 tools/kin_trial.py COM12

键位：
    W/S  前进/后退      A/D  左移/右移
    Q/E  逆时针/顺时针   [ ]  变体 -1/+1
    R    变体归零并清空记录
    X    退出（退出前发零速 + 取消使能）

判读（车要放在地上、前面留出 10~20cm 空间）：
  * 发 A（左移）时：正确变体会“整体向左平移”，|D| 与前进一段相当；
    错误变体几乎不动、或一边平移一边乱转。
  * 发 Q（左转）时：正确变体应原地转，|D| 接近 0。

每个动作结束后打印一行：变体号、动作、Δx、Δy、|Δ|。
把“左移/右移明显、转动时 |Δ| 最小”的那个变体号告诉我，我写进默认值。
"""

import math
import os
import sys
import time

if os.name == "nt":
    os.system("chcp 65001 >nul 2>nul")
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import kin_scan as k  # noqa: E402  (同目录工具，自带 pyserial 兜底)

try:
    import msvcrt
except ImportError:  # 非 Windows 平台用回车触发
    msvcrt = None

SPEED_MM_S = 50
YAW_DEG_S = 40
ACTION_SECONDS = 1.2

ACTIONS = {
    "w": ("前进", SPEED_MM_S, 0, 0),
    "s": ("后退", -SPEED_MM_S, 0, 0),
    "a": ("左移", 0, SPEED_MM_S, 0),
    "d": ("右移", 0, -SPEED_MM_S, 0),
    "q": ("逆时针", 0, 0, YAW_DEG_S),
    "e": ("顺时针", 0, 0, -YAW_DEG_S),
}


def run_action(ch, name, vx, vy, yaw, variant):
    """持续下发一段动作，返回该段内的位姿变化 (dx, dy) 和平均 applied rpm。"""
    ch.pump(0.35, 0, 0, 0, variant=variant)      # 停稳，取基准
    start = ch.parser.status
    if start is None:
        return None
    x0, y0 = start["x"], start["y"]
    ch.pump(ACTION_SECONDS, vx, vy, yaw, variant=variant)
    end = ch.parser.status
    ch.pump(0.35, 0, 0, 0, variant=variant)      # 收尾停稳
    if end is None:
        return None
    return (end["x"] - x0, end["y"] - y0, start["rpm"])


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM12"
    ch = k.Chassis(port, 115200)
    variant = 0
    records = []
    try:
        ch.pump(0.8, 0, 0, 0, variant=variant)
        st = ch.parser.status
        if st is None:
            print("没有收到状态帧：检查串口名/波特率/是否被别的上位机占用")
            return 2
        print("已连接 %s  flags=0x%04X mask=0x%04X  位姿 x=%d y=%d"
              % (port, st["flags"], st["mask"], st["x"], st["y"]))
        if not (st["flags"] & k.FLAG_MOTOR_READY):
            print("警告：电机就绪位=0，动作不会下发（先看底盘状态）")
        if st["mask"] != 0x000F:
            print("警告：四轮反馈 mask=0x%04X（应为 0x000F）" % st["mask"])
        print("\nW/S 前进后退  A/D 左移右移  Q/E 旋转  [ ] 换变体  R 重置  X 退出")
        print("当前变体 0（X 型标准）\n")

        while True:
            key = None
            if msvcrt is not None:
                while msvcrt.kbhit():
                    key = msvcrt.getwch().lower()
                    if key in ("\x1b", "x", "\x03"):
                        raise KeyboardInterrupt
                    if key in ACTIONS or key in ("[", "]", "r"):
                        break
            else:
                key = (sys.stdin.readline() or "x").strip().lower()[:1]

            if key == "[":
                variant = (variant - 1) % 16
                print("--> 变体 %2d  %s" % (variant, k.VARIANT_DESC[variant]))
            elif key == "]":
                variant = (variant + 1) % 16
                print("--> 变体 %2d  %s" % (variant, k.VARIANT_DESC[variant]))
            elif key == "r":
                variant = 0
                records.clear()
                print("--> 变体归零，记录已清空")
            elif key in ACTIONS:
                name, vx, vy, yaw = ACTIONS[key]
                res = run_action(ch, name, vx, vy, yaw, variant)
                if res is None:
                    print("  [%s] 没拿到状态帧，跳过" % name)
                    continue
                dx, dy, rpm = res
                mag = math.hypot(dx, dy)
                records.append((variant, name, dx, dy, mag))
                print("  var %2d %-4s Δx=%+5.0f Δy=%+5.0f |Δ|=%5.0f mm  "
                      "目标轮速=%s" % (variant, name, dx, dy, mag, tuple(rpm)))
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\n退出中…")
    finally:
        ch.close()
        if records:
            print("\n=== 记录汇总 ===")
            for var, name, dx, dy, mag in records:
                print("var %2d %-4s Δ=(%+.0f, %+.0f) |Δ|=%5.0f" % (var, name, dx, dy, mag))
            print("\n选“左移/右移 |Δ| 最大、旋转 |Δ| 最小”的变体号，告诉我后固件会把"
                  "它写进默认值。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
