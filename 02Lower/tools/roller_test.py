#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单轮滚筒手性测试（架空即可，不需要在地上跑）。

原理
----
麦轮每个轮子转起来之后，接触点的表面速度并不是“正后”，而是一个 45° 斜向：
    前进（vx>0）时，轮下纸片被搓的方向 ∝ (-1, s_i)
        s_i = +1  ->  纸往【后左】跑
        s_i = -1  ->  纸往【后右】跑
所以只要在前进的同时，依次把一张纸/纸板垫到四个轮子底下，看纸被搓向
“后左”还是“后右”，就能直接读出每个轮子的滚筒手性 s_i。

标准 X 型（理论值，用于对照）：
    FL=-1(后右)  FR=+1(后左)  RR=-1(后右)  RL=+1(后左)

用法
----
    python tools/roller_test.py --port COM12 --seconds 48

脚本会自动：连串口 -> 等电机就绪 -> 以 --speed 前进若干秒（每 10 秒提示测哪个轮子）
-> 停车 -> 发送停止帧。全程约 --seconds 秒，期间请把纸依次垫到 4 个轮子下面。
"""

import argparse
import os
import struct
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "vendor"))  # 仓库自带 pyserial

import serial  # noqa: E402

FRAME_HEAD = b"\xA5\x5A"
PROTOCOL_VERSION = 0x01
MSG_VELOCITY = 0x01
CMD_FLAG_ENABLE = 0x0002

WHEELS = ["FL(前左,地址1)", "FR(前右,地址2)", "RR(后右,地址3)", "RL(后左,地址4)"]


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(msg_type, seq, payload):
    body = struct.pack("<BBHH", PROTOCOL_VERSION, msg_type,
                       seq & 0xFFFF, len(payload)) + payload
    return FRAME_HEAD + body + struct.pack("<H", crc16_ccitt(body))


def velocity_frame(seq, vx=0, vy=0, yaw_mdeg=0, enabled=True):
    """普通帧：payload[13..15] 全 0 -> 固件用 CHASSIS_KIN_VARIANT_DEFAULT。"""
    payload = struct.pack("<iiiB", int(vx), int(vy), int(yaw_mdeg),
                          CMD_FLAG_ENABLE if enabled else 0) + b"\x00\x00\x00"
    return build_frame(MSG_VELOCITY, seq, payload)


class StatusParser:
    """只取状态帧里的 applied rpm / flags，用来确认电机真的在转。"""

    def __init__(self):
        self.buf = bytearray()
        self.wheel = None
        self.flags = 0

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(FRAME_HEAD)
            if i < 0:
                if len(self.buf) > 4096:
                    del self.buf[:-1]
                return
            if i:
                del self.buf[:i]
            if len(self.buf) < 8:
                return
            length = struct.unpack_from("<H", self.buf, 6)[0]
            if length > 64:
                del self.buf[:2]
                continue
            total = 8 + length + 2
            if len(self.buf) < total:
                return
            frame = bytes(self.buf[:total])
            del self.buf[:total]
            body = frame[2:total - 2]
            crc_rx = struct.unpack_from("<H", frame, total - 2)[0]
            if crc_rx != crc16_ccitt(body):
                continue
            payload = frame[8:8 + length]
            if len(payload) >= 38:
                self.wheel = list(struct.unpack_from("<4h", payload, 4))
                self.flags = struct.unpack_from("<H", payload, 12)[0]


def main():
    ap = argparse.ArgumentParser(description="单轮滚筒手性（纸片）测试")
    ap.add_argument("--port", default="COM12")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=int, default=150, help="前进线速度 mm/s")
    ap.add_argument("--seconds", type=int, default=48, help="总时长，每 10 秒提示一个轮子")
    args = ap.parse_args()

    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

    ser = serial.Serial(args.port, args.baud, timeout=0.01)
    parser = StatusParser()
    seq = 1
    t_start = time.time()
    deadline = t_start + args.seconds

    print("=" * 74)
    print(" 单轮滚筒手性测试  ——  车架空，轮子悬空即可")
    print("=" * 74)
    print("1) 拿一张 A4 纸或快递纸板，太薄易撕，硬一点的更好；")
    print("2) 测试开始后四个轮子会一起【前进方向】转；")
    print("3) 按提示把纸垫到对应轮子底下 1~2 秒，看纸被搓向哪个斜方向：")
    print("   · 纸往【后左】跑  ->  该轮 s = +1")
    print("   · 纸往【后右】跑  ->  该轮 s = -1")
    print("   （一定是斜的，不会往正前/正后；只需看它是偏左还是偏右）")
    print("4) 依次测 4 个轮子，把 4 个方向告诉我即可。")
    print("-" * 74)

    # 先发几帧唤醒链路，等电机就绪
    ready = False
    t0 = time.time()
    while time.time() - t0 < 3.0:
        ser.write(velocity_frame(seq, vx=0, enabled=True))
        seq = (seq + 1) & 0xFFFF
        d = ser.read(256)
        if d:
            parser.feed(d)
        if parser.flags & 0x0010:  # MOTOR_READY
            ready = True
            break
        time.sleep(0.05)
    print("电机就绪: %s   指令轮速=%s" % ("是" if ready else "否(仍在继续)",
                                          parser.wheel))
    if not ready:
        print("警告：没等到 MOTOR_READY，若下面轮子不转，先确认已使能/EMU 上电。")

    print("\n>>> 开始前进，轮子正在转 ...\n")
    idx = -1
    while time.time() < deadline:
        elapsed = time.time() - t_start
        if elapsed < 0:
            continue
        seg = int(elapsed // 10)
        if seg != idx and seg < 4:
            idx = seg
            left = deadline - time.time()
            print("[%4.1fs] 现在测：%-16s  （总剩余 %3.0fs）"
                  % (elapsed, WHEELS[seg], left))
        ser.write(velocity_frame(seq, vx=args.speed, enabled=True))
        seq = (seq + 1) & 0xFFFF
        d = ser.read(256)
        if d:
            parser.feed(d)
        time.sleep(0.04)

    # 收尾：先发零速使能帧，再发停止
    for _ in range(6):
        ser.write(velocity_frame(seq, vx=0, enabled=True))
        seq = (seq + 1) & 0xFFFF
        time.sleep(0.04)
    for _ in range(3):
        ser.write(velocity_frame(seq, vx=0, enabled=False))
        seq = (seq + 1) & 0xFFFF
        time.sleep(0.04)
    ser.flush()
    ser.close()

    print("\n>>> 已停车。最后读到：轮速=%s flags=0x%04X" % (parser.wheel, parser.flags))
    print("\n请把这 4 个结果告诉我：")
    for w in WHEELS:
        print("   %-16s 纸往 ____ （后左 / 后右 / 前左 / 前右）" % w)


if __name__ == "__main__":
    main()
