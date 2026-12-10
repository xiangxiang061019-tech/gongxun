# -*- coding: utf-8 -*-
"""底盘串口诊断：直连 USART1(115200)，发速度指令并按阶段解码 0x81 状态帧。

用途：判断"电机不转"卡在哪一层——
  * 收不到状态帧      -> 板子没跑 / 串口不对
  * MOTOR_READY=0     -> emm_v5_init 失败或发送链路被锁存
  * applied 变但 actual 恒 0 -> 帧已发到 USART3，驱动器未执行（供电/模式/使能）
  * applied 不变      -> 固件没把指令转成轮速（导航/使能/链路闸）

用法：
  python chassis_diag.py --port COM12
  python chassis_diag.py --port COM12 --vx -40 -80 -40 0
"""
import argparse
import struct
import sys
import time

try:
    import serial
except ImportError:  # 允许直接用工程内 vendor 目录
    sys.path.insert(0, r"C:\Users\xiang\Desktop\project\IndustrialTraining\02Lower\tools\vendor")
    import serial

HEADER = 8
MSG_VELOCITY = 0x01
MSG_STATUS = 0x81
PROTO_VER = 0x01
FLAG_ENABLE = 0x01
FLAG_ESTOP = 0x02

STATUS_FLAGS = [
    (0x0001, "LINK_ALIVE"),
    (0x0002, "ENABLED"),
    (0x0004, "ESTOP"),
    (0x0008, "SAFE_STOPPED"),
    (0x0010, "MOTOR_READY"),
    (0x0020, "OPS_VALID"),
    (0x0040, "NAV_ACTIVE"),
    (0x0080, "NAV_ARRIVED"),
    (0x0100, "NAV_FAULT"),
]


def crc16_ccitt(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def build_frame(msg_type, seq, payload):
    body = bytes([PROTO_VER, msg_type]) + struct.pack("<HH", seq & 0xFFFF, len(payload)) + payload
    return b"\xA5\x5A" + body + struct.pack("<H", crc16_ccitt(body))


def velocity_frame(seq, vx=0, vy=0, yaw_mdeg=0, enabled=True, estop=False):
    flags = (FLAG_ENABLE if enabled else 0) | (FLAG_ESTOP if estop else 0)
    payload = struct.pack("<iiiB", vx, vy, yaw_mdeg, flags) + b"\x00\x00\x00"
    return build_frame(MSG_VELOCITY, seq, payload)


def decode_status(p):
    if len(p) < 38:
        return None
    d = {"uptime": struct.unpack_from("<I", p, 0)[0],
         "wheel": list(struct.unpack_from("<4h", p, 4)),
         "flags": struct.unpack_from("<H", p, 12)[0],
         "last_seq": struct.unpack_from("<H", p, 14)[0],
         "valid": struct.unpack_from("<I", p, 16)[0],
         "bad": struct.unpack_from("<I", p, 20)[0],
         "overrun": struct.unpack_from("<H", p, 24)[0],
         "uart_err": struct.unpack_from("<H", p, 26)[0],
         "actual": list(struct.unpack_from("<4h", p, 28)),
         "mask": struct.unpack_from("<H", p, 36)[0]}
    if len(p) >= 48:
        d["x"], d["y"] = struct.unpack_from("<ii", p, 38)
        d["nav_state"], d["ops_flags"] = p[46], p[47]
    return d


def flag_str(flags):
    on = [n for m, n in STATUS_FLAGS if flags & m]
    return "|".join(on) if on else "-"


class Parser:
    """流式解析 A5 5A 帧，容忍粘包/分包。"""

    def __init__(self):
        self.buf = bytearray()
        self.status_count = 0
        self.crc_errors = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"\xA5\x5A")
            if i < 0:
                if len(self.buf) > 4096:
                    del self.buf[:-1]
                return out
            if i:
                del self.buf[:i]
            if len(self.buf) < HEADER:
                return out
            length = struct.unpack_from("<H", self.buf, 6)[0]
            if length > 64:
                del self.buf[:2]
                continue
            total = HEADER + length + 2
            if len(self.buf) < total:
                return out
            frame = bytes(self.buf[:total])
            del self.buf[:total]
            body = frame[2:total - 2]
            if struct.unpack_from("<H", frame, total - 2)[0] != crc16_ccitt(body):
                self.crc_errors += 1
                continue
            if body[1] == MSG_STATUS:
                d = decode_status(frame[8:8 + length])
                if d:
                    self.status_count += 1
                    out.append(d)
        return out


def run(port, baud, vx_steps, dwell, enabled):
    try:
        ser = serial.Serial(port, baud, timeout=0.02, write_timeout=0.2)
    except Exception as exc:  # noqa: BLE001 - 给人看的信息
        print("!! 打开 %s 失败: %s" % (port, exc))
        print("   如果提示 PermissionError/Access is denied，先在『设备调试 → 底盘电机』点『断开』。")
        return 2

    ser.reset_input_buffer()
    parser = Parser()
    seq = 0
    print("已打开 %s @ %d 8N1, 每阶段 %.1f s" % (port, baud, dwell))
    print("%-6s %-7s %-34s %-22s %-22s %s" % ("t", "vx", "flags", "applied(rpm)", "actual(rpm)", "mask"))

    results = []
    t0 = time.time()
    for step_vx in vx_steps:
        phase_end = time.time() + dwell
        last = None
        while time.time() < phase_end:
            ser.write(velocity_frame(seq, vx=step_vx, enabled=enabled))
            seq += 1
            time.sleep(0.05)
            chunk = ser.read(ser.in_waiting or 1)
            for d in parser.feed(chunk):
                last = d
            if last and time.time() + 0.001 >= phase_end - dwell:  # 每分钟段打印最近一帧
                pass
        if last is None:
            print("%-6.1f %-7d (无状态帧)" % (time.time() - t0, step_vx))
            results.append((step_vx, None))
        else:
            print("%-6.1f %-7d %-34s %-22s %-22s 0x%04X" % (
                time.time() - t0, step_vx, flag_str(last["flags"]),
                str(last["wheel"]), str(last["actual"]), last["mask"]))
            results.append((step_vx, last))

    # 收尾：发停 (enabled=0)
    for _ in range(6):
        ser.write(velocity_frame(seq, vx=0, enabled=False))
        seq += 1
        time.sleep(0.05)
        for d in parser.feed(ser.read(ser.in_waiting or 1)):
            pass
    ser.close()

    print("\n===== 结论 =====")
    print("状态帧: %d 帧, CRC 错 %d" % (parser.status_count, parser.crc_errors))
    if parser.status_count == 0:
        print("-> 一帧都没收到：板子没运行本固件 / COM 口不对 / 不是 115200。")
        return 1
    got = [r for r in results if r[1]]
    if not got:
        return 1
    _, first = got[0]
    print("最后一次 MOTOR_READY=%s, ENABLED=%s, SAFE_STOPPED=%s" % (
        "1" if first["flags"] & 0x0010 else "0",
        "1" if first["flags"] & 0x0002 else "0",
        "1" if first["flags"] & 0x0008 else "0"))
    moved = any(any(abs(a) > 3 for a in d["actual"]) for _, d in got)
    applic = [d["wheel"] for _, d in got]
    if not any(any(abs(w) > 0 for w in ap) for ap in applic):
        print("-> 固件算出的 applied 转速一直是 0：问题在固件侧（使能位/链路/导航状态）。")
    elif moved:
        print("-> applied 有值且 actual 有转速：电机其实在转，问题可能在机械/联轴器/轮子。")
    else:
        print("-> applied 有值但 actual 恒 0：指令已经下发到 USART3，驱动器没执行。")
        print("   查：驱动器 12~24V 主电源、控制模式(串口/闭环)、使能状态、PB10 上是否有 F6 帧。")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM12")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--vx", type=int, nargs="+", default=[0, -40, -80, -40])
    ap.add_argument("--dwell", type=float, default=2.0)
    ap.add_argument("--disable", action="store_true", help="指令里不带 ENABLE 位（对照组）")
    args = ap.parse_args()
    return run(args.port, args.baud, args.vx, args.dwell, not args.disable)


if __name__ == "__main__":
    sys.exit(main())
