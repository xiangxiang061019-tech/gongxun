#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""运动学变体扫描：自动找出与实车装配匹配的一组麦轮符号。

背景：前进/后退已验证正确，vx 列的符号固定不动；平移与旋转只可能因为
滚筒手性、左右/前后轮装反而需要某些行的 vy / yaw 取反。固件把 8 种组合
做成了“变体 0..7”（APP/chassis.c: kin_variants），由速度帧保留字节 [13]
在运行期选择。本工具逐个下发变体，让车做同一段平移，用 OPS9 位姿的
位移量判断哪一组是对的。

用法（先关掉其它上位机，串口独占）：
    py -3 tools/kin_scan.py --port COM12
    py -3 tools/kin_scan.py --port COM12 --speed 60 --hold 2.0 --only 0,1,2,3

判读：正确变体应当“横向平移到位”(Disp 大、Angle 接近 ±90°)；错误变体
会原地自转，位移很小(Disp 接近 0)。旋转项另外单独验证。
"""

import argparse
import math
import struct
import sys
import time

try:
    import serial
except ImportError:  # 使用工程自带的 pyserial
    import os

    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "vendor"))
    import serial  # noqa: E402

FRAME_HEAD = b"\xA5\x5A"
PROTOCOL_VERSION = 0x01
MSG_VELOCITY = 0x01
MSG_STATUS = 0x81
HEADER_LEN = 8
STATUS_LEN = 48
FLAG_ENABLE = 0x0002
FLAG_LINK_ALIVE = 0x0001
FLAG_MOTOR_READY = 0x0010
FLAG_ESTOP = 0x0004

VARIANT_DESC = {
    0: "标准 X 型",
    1: "左侧 FL+RL 滚筒镜像",
    2: "右侧 FR+RR 滚筒镜像",
    3: "前侧 FL+FR 滚筒镜像",
    4: "后侧 RR+RL 滚筒镜像",
    5: "对角 FL+RR 滚筒镜像",
    6: "对角 FR+RL 滚筒镜像",
    7: "四轮全镜像(O 型)",
    8: "左侧 FL+RL 左右对调",
    9: "右侧 FR+RR 左右对调",
    10: "前侧 FL+FR 左右对调",
    11: "后侧 RR+RL 左右对调",
    12: "四轮全部左右对调",
    13: "左侧镜像+右侧对调",
    14: "右侧镜像+左侧对调",
    15: "预留(等同标准)",
}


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


def build_velocity_frame(seq, vx, vy, yaw_mdeg, enabled=True, variant=0):
    """payload[13]=变体号，payload[14]=0xA5 表示“本帧显式指定变体”。
    不带 0xA5（普通上位机发全 0）时，固件用 CHASSIS_KIN_VARIANT_DEFAULT。"""
    payload = struct.pack("<iiiB3B", int(vx), int(vy), int(yaw_mdeg),
                          0x01 if enabled else 0x00, variant & 0x0F, 0xA5, 0)
    body = struct.pack("<BBHH", PROTOCOL_VERSION, MSG_VELOCITY,
                       seq & 0xFFFF, len(payload)) + payload
    return FRAME_HEAD + body + struct.pack("<H", crc16_ccitt(body))


class StatusParser:
    def __init__(self):
        self.buf = bytearray()
        self.status = None

    def feed(self, data: bytes):
        self.buf.extend(data)
        while True:
            idx = self.buf.find(FRAME_HEAD)
            if idx < 0:
                if len(self.buf) > 1:
                    del self.buf[:-1]
                return
            if idx:
                del self.buf[:idx]
            if len(self.buf) < HEADER_LEN:
                return
            ver, mtype, seq, plen = struct.unpack_from("<BBHH", self.buf, 2)
            total = HEADER_LEN + plen + 2
            if ver != PROTOCOL_VERSION or mtype != MSG_STATUS or plen > 64:
                del self.buf[:1]
                continue
            if len(self.buf) < total:
                return
            frame = bytes(self.buf[:total])
            del self.buf[:total]
            body, crc_rx = frame[2:-2], struct.unpack_from("<H", frame, total - 2)[0]
            if crc16_ccitt(body) != crc_rx:
                continue
            self.status = self._parse(seq, frame[HEADER_LEN:-2])

    @staticmethod
    def _parse(seq, p):
        rpm = struct.unpack_from("<4h", p, 4)
        flags = struct.unpack_from("<H", p, 12)[0]
        actual = struct.unpack_from("<4h", p, 28)
        mask = struct.unpack_from("<H", p, 36)[0]
        x, y = struct.unpack_from("<ii", p, 38)
        return {
            "seq": seq, "rpm": rpm, "flags": flags, "actual": actual,
            "mask": mask, "x": x, "y": y,
            "uptime": struct.unpack_from("<I", p, 0)[0],
        }


class Chassis:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.parser = StatusParser()
        self.seq = 0

    def close(self):
        try:
            self.send(0, 0, 0, enabled=False)
            self.ser.close()
        except Exception:
            pass

    def send(self, vx, vy, yaw_deg, enabled=True, variant=0):
        frame = build_velocity_frame(self.seq, vx, vy, int(yaw_deg * 1000),
                                     enabled, variant)
        self.seq = (self.seq + 1) & 0xFFFF
        self.ser.write(frame)

    def pump(self, duration, vx, vy, yaw_deg, variant=0, enabled=True):
        """以 20Hz 持续下发指令并收集状态，返回该段时间内的位姿采样。"""
        samples = []
        end = time.time() + duration
        while time.time() < end:
            self.send(vx, vy, yaw_deg, enabled, variant)
            self.parser.feed(self.ser.read(256))
            if self.parser.status is not None:
                samples.append((time.time(), self.parser.status["x"],
                                self.parser.status["y"],
                                self.parser.status["rpm"],
                                self.parser.status["actual"]))
            time.sleep(0.05)
        return samples


def pose_delta(samples):
    if len(samples) < 3:
        return None
    x0, y0 = samples[0][1], samples[0][2]
    xs = [s[1] for s in samples[3:]]
    ys = [s[2] for s in samples[3:]]
    return (sum(xs) / len(xs) - x0, sum(ys) / len(ys) - y0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM12")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=int, default=50, help="mm/s")
    ap.add_argument("--hold", type=float, default=1.8, help="每个动作的保持秒数")
    ap.add_argument("--only", default="", help="只测这些变体, 例如 0,1,2")
    args = ap.parse_args()

    variants = [int(v) for v in args.only.split(",") if v != ""] or list(range(16))
    ch = Chassis(args.port, args.baud)
    try:
        # 预热：等状态帧与位姿有效
        ch.pump(0.8, 0, 0, 0)
        if ch.parser.status is None:
            print("没有收到状态帧，检查串口/波特率/是否已连 COM12")
            return 2
        st = ch.parser.status
        print("flags=0x%04X mask=0x%04X 起始位姿 x=%d y=%d"
              % (st["flags"], st["mask"], st["x"], st["y"]))
        if not (st["flags"] & FLAG_MOTOR_READY):
            print("警告：电机就绪位为 0，动作不会被下发")

        # 1) 先用“前进”确定车头方向（世界系里的一段位移方向）
        ch.pump(1.0, 0, 0, 0)
        fwd = pose_delta(ch.pump(args.hold, -args.speed, 0, 0))
        ch.pump(0.6, 0, 0, 0)
        if fwd is None or math.hypot(*fwd) < 20:
            print("前进位移量太小(%.1f mm)，请把车放到 OPS9 有效范围/地面上再试"
                  % (math.hypot(*fwd) if fwd else 0))
            return 2
        fx, fy = fwd
        flen = math.hypot(fx, fy)
        print("\n前进基准: Δ=(%+.0f, %+.0f) mm  |Δ|=%.0f" % (fx, fy, flen))

        # 2) 逐个变体做同一段“左移”，看能否真正平移
        print("\n%-4s %-18s %10s %10s %8s %7s %6s" %
              ("var", "说明", "Δx(mm)", "Δy(mm)", "|Δ|", "角度°", "纯度"))
        best = []
        for v in variants:
            ch.pump(0.6, 0, 0, 0)
            d = pose_delta(ch.pump(args.hold, 0, args.speed, 0, variant=v))
            ch.pump(0.6, 0, 0, 0)
            if d is None:
                print("%-4d %-18s   数据不足" % (v, VARIANT_DESC[v]))
                continue
            dx, dy = d
            mag = math.hypot(dx, dy)
            # 位移方向与“车头方向”的夹角：正确左移应约 +90°(世界系手性由实车定)
            ang = math.degrees(math.atan2(fx * dy - fy * dx, fx * dx + fy * dy))
            purity = mag / flen if flen else 0.0   # 1.0 表示与前进同等位移
            best.append((purity, v))
            print("%-4d %-18s %+10.0f %+10.0f %8.0f %7.0f %6.2f"
                  % (v, VARIANT_DESC[v], dx, dy, mag, ang, purity))
        if best:
            best.sort(reverse=True)
            print("\n按位移量排序：")
            for purity, v in best:
                print("  var %d (%s) 纯度 %.2f" % (v, VARIANT_DESC[v], purity))
            print("\n建议：取纯度最高且角度稳定的一组；然后单独验证旋转(vy=0,yaw=±30)"
                  "是否原地逆时针转。确认后把该变体号写进上位的默认值。")
        return 0
    finally:
        ch.close()


if __name__ == "__main__":
    sys.exit(main())
