#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地面扫变体：自动逐个切换运动学变体，让观察者指出哪一个是对的。

用法（车放在地面/桌面上，留出约 1/4 米活动空间）：
    py -3 tools/kin_scan_ground.py --port COM12 --speed 80

节奏（每个变体约 5.6 秒）：左移 2.2s -> 停 0.8s -> 左转 2.0s -> 停 0.6s

观察要点：哪一个序号下，车是**真正往左平移**（车身朝向不变），
并且**左转是原地自转**。把那个序号告诉我即可。

变体通过速度帧的 payload[13] 传给固件（payload[14]=0xA5 表示本帧显式指定），
不需要重新烧录。
"""

import argparse
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "vendor"))
import serial  # noqa: E402

MAGIC = 0xA5
HDR = b"\xA5\x5A"


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Port(object):
    def __init__(self, name, baud):
        self.ser = serial.Serial(name, baud, timeout=0.02, write_timeout=1.0)
        time.sleep(0.2)
        self.ser.reset_input_buffer()
        self.seq = 0
        self.buf = bytearray()
        self.flags = 0
        self.wheels = (0, 0, 0, 0)
        self.variant_seen = None

    def velocity(self, vx=0, vy=0, yaw_deg=0, enabled=True, variant=None):
        payload = bytearray(16)
        struct.pack_into("<iii", payload, 0, int(vx), int(vy), int(yaw_deg * 1000))
        payload[12] = 1 if enabled else 0
        if variant is not None:
            payload[13] = variant & 0x0F
            payload[14] = MAGIC
        body = bytes([0x01, 0x01]) + struct.pack("<HH", self.seq, len(payload)) + bytes(payload)
        frame = HDR + body + struct.pack("<H", crc16(body))
        self.seq = (self.seq + 1) & 0xFFFF
        self.ser.write(frame)
        self.ser.flush()

    def pump(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            data = self.ser.read(512)
            if data:
                self.buf.extend(data)
                self._parse()
            time.sleep(0.005)

    def _parse(self):
        while True:
            start = self.buf.find(HDR)
            if start < 0:
                self.buf.clear()
                return
            if start:
                del self.buf[:start]
            if len(self.buf) < 8:
                return
            length = struct.unpack_from("<H", self.buf, 6)[0]
            total = 8 + length + 2
            if len(self.buf) < total:
                return
            frame = bytes(self.buf[:total])
            del self.buf[:total]
            if crc16(frame[2:8 + length]) != struct.unpack_from("<H", frame, 8 + length)[0]:
                continue
            if frame[3] == 0x81 and length >= 14:
                self.flags = struct.unpack_from("<H", frame, 8 + 12)[0]
                self.wheels = struct.unpack_from("<4h", frame, 8 + 4)

    def close(self):
        for _ in range(5):
            self.velocity()
            self.pump(0.03)
        self.ser.close()


def banner(text):
    print("\n" + "=" * 70)
    for line in text.splitlines():
        print(" " + line)
    print("=" * 70)
    sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM12")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=float, default=80.0, help="平移速度 mm/s")
    ap.add_argument("--yaw", type=float, default=40.0, help="旋转速度 deg/s")
    ap.add_argument("--variants", default="0,1,2,3,4,5,6,7")
    a = ap.parse_args()

    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

    variants = [int(x) for x in a.variants.split(",") if x.strip() != ""]
    port = Port(a.port, a.baud)

    banner("地面扫变体：共 %d 个，每个约 5.6 秒\n"
           "  顺序：左移 %.0fmm/s 2.2s -> 停 0.8s -> 左转 %.0f°/s 2.0s -> 停 0.6s\n"
           "  观察：哪一个序号下『左移是平移、左转是原地转』\n"
           "  记住那个序号，测完告诉我" % (len(variants), a.speed, a.yaw))

    for idx, variant in enumerate(variants):
        banner("【变体 %d】  （第 %d/%d 个，接下来 5.6 秒）"
               % (variant, idx + 1, len(variants)))
        # 左移
        end = time.time() + 2.2
        while time.time() < end:
            port.velocity(0, a.speed, 0, True, variant)
            port.pump(0.05)
        # 停
        end = time.time() + 0.8
        while time.time() < end:
            port.velocity(0, 0, 0, True, variant)
            port.pump(0.05)
        # 左转
        end = time.time() + 2.0
        while time.time() < end:
            port.velocity(0, 0, a.yaw, True, variant)
            port.pump(0.05)
        end = time.time() + 0.6
        while time.time() < end:
            port.velocity(0, 0, 0, True, variant)
            port.pump(0.05)
        print("  四轮目标 rpm = %s   flags=0x%04X"
              % (list(port.wheels), port.flags))
        if port.flags and not (port.flags & 0x0010):
            print("  (提示：状态帧显示电机未就绪)")

    port.close()
    banner("扫完了。告诉我：哪一个变体号下『左移真的往左平移』？")


if __name__ == "__main__":
    main()
