# -*- coding: utf-8 -*-
"""运动学标定：慢速发几个"纯粹"的动作，用 OPS9 位姿测出底盘真实响应。

阶段依次：前进 / 后退 / 左移 / 右移 / 原地左转 / 原地右转。
每个阶段 1.4 s，速度 <= 25 mm/s，转 30 deg/s，记录起始与结束位姿差。

用法：
    python tools/kin_calib.py --port COM12
    python tools/kin_calib.py --port COM12 --speed 20 --turn 25 --dwell 1.2
"""
import argparse
import math
import sys
import time

import chassis_diag as cd

PHASES = [
    ("前进 vx=-S", -1, 0, 0),
    ("后退 vx=+S", 1, 0, 0),
    ("左移 vy=+S", 0, 1, 0),
    ("右移 vy=-S", 0, -1, 0),
    ("左转 yaw=+T", 0, 0, 1),
    ("右转 yaw=-T", 0, 0, -1),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM12")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=float, default=25.0, help="mm/s")
    ap.add_argument("--turn", type=float, default=30.0, help="deg/s")
    ap.add_argument("--dwell", type=float, default=1.4, help="每个动作持续时间 s")
    args = ap.parse_args()

    try:
        ser = cd.serial.Serial(args.port, args.baud, timeout=0.02, write_timeout=0.2)
    except Exception as exc:  # noqa: BLE001
        print("!! 打开 %s 失败: %s" % (args.port, exc))
        print("   如果 '拒绝访问'，请先在上位机点『断开』。")
        return 2

    ser.reset_input_buffer()
    parser = cd.Parser()
    seq = 0

    def pump(duration, vx=0, vy=0, yaw=0, enabled=True):
        """持续发指令 duration 秒，返回 (第一帧, 最后一帧, 帧数)。"""
        nonlocal seq
        end = time.time() + duration
        first = last = None
        n = 0
        while time.time() < end:
            ser.write(cd.velocity_frame(seq, vx=vx, vy=vy, yaw_mdeg=yaw, enabled=enabled))
            seq += 1
            time.sleep(0.02)
            chunk = ser.read(ser.in_waiting or 1)
            for d in parser.feed(chunk):
                n += 1
                if first is None:
                    first = d
                last = d
        return first, last, n

    # 握手：确认板子在线
    f, l, n = pump(0.8, enabled=False)
    if l is None:
        print("!! 收不到状态帧：检查端口/板子是否在跑二进制固件。")
        ser.close()
        return 1
    print("在线：uptime=%.1fs flags=%s OPS_VALID=%d pose=(%d,%d)" % (
        l["uptime"] / 1000.0, cd.flag_str(l["flags"]),
        1 if l["flags"] & 0x0020 else 0,
        l.get("x", 0), l.get("y", 0)))

    print("\n%-14s %-10s %-22s %-12s %s" % ("动作", "Δ位姿(mm)", "applied", "actual", "备注"))

    rows = []
    for name, kx, ky, kz in PHASES:
        pump(0.5, enabled=False)  # 先停稳
        _, start, _ = pump(0.15)  # 静止基准（不发运动，只保持使能）
        vx = kx * args.speed
        vy = ky * args.speed
        yaw = kz * int(args.turn * 1000)
        _, last, cnt = pump(args.dwell, vx=vx, vy=vy, yaw=yaw)
        _, after, _ = pump(0.15, enabled=False)
        if start is None or after is None or "x" not in after:
            print("%-14s 数据不足（没收到带位姿的状态帧）" % name)
            continue
        dx = after["x"] - start["x"]
        dy = after["y"] - start["y"]
        dist = math.hypot(dx, dy)
        rows.append((name, dx, dy, dist, last))
        applied = last["wheel"] if last else [0, 0, 0, 0]
        actual = last["actual"] if last else [0, 0, 0, 0]
        print("%-14s (%+5d,%+5d) d=%5.1f  %-22s %-12s %s" % (
            name, dx, dy, dist, str(applied), str(actual), cd.flag_str(last["flags"])))

    pump(0.4, enabled=False)
    ser.close()

    print("\n===== 读数说明 =====")
    print("位姿是 OPS9 显示坐标（OPS_COORD_USE_DISPLAY=1，显示X=报文Y，显示Y=报文X）。")
    print("判读：")
    print("  平移动作 -> 位移矢量应该沿某一条轴；")
    print("  旋转动作 -> 位移应接近 0，若明显平移说明对角轮符号不一致。")
    print("把上面这张表贴给我，或者由我直接按它改运动学。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
