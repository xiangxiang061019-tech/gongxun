"""Single route protocol for the matching S2 firmware."""
import binascii
from dataclasses import dataclass
from struct import Struct, pack, unpack

ALIGN, BEGIN, DATA, COMMIT, START, STOP, ACK = range(0x40,0x47)
ESTOP = 0x47
RESET = 0x07
MOTOR_CLEAR = 0x05
STATUS, CHASSIS = 0x8B, 0x81
MAGIC = b"\xa5\x5a"
VERSION = 1
MAX_PAYLOAD = 96
CHUNK = 11
WINDOW = 8
MAX_POINTS = 512
STOP_BIT = 0x8000
DWELL_BIT = 0x4000
IDLE, RECEIVING, READY, RUNNING, DONE, STOPPED, ERROR = range(7)
STATE_TEXT = ("待规划", "接收路线", "路线已保存", "跟踪路线", "已到达", "已停止", "路线故障")
ERROR_TEXT = ("成功", "路线格式无效", "底盘忙", "路线编号不一致", "路线不完整或顺序错误", "整条路线 CRC 不匹配",
              "OPS 位姿无效或过期", "实车不在路线起点或朝向不符", "偏离路线", "跟踪超时", "底盘未就绪或操作已取消")
_STATUS = Struct("<BBBBHHHiiiI")
_NODE = Struct("<HHhH")


def error_text(code):
    return ERROR_TEXT[code] if 0 <= code < len(ERROR_TEXT) else f"错误码 {code}"


def crc(data):
    return binascii.crc_hqx(data, 0xffff)


def frame(op, seq, payload=b""):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("帧太长")
    body = pack("<BBHH", VERSION, op, seq, len(payload)) + payload
    return MAGIC + body + pack("<H", crc(body))


class Parser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            where = self.buffer.find(MAGIC)
            if where < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1] == 0xa5 else b""
                break
            del self.buffer[:where]
            if len(self.buffer) < 8:
                break
            ver, op, seq, length = unpack("<BBHH", self.buffer[2:8])
            if ver != VERSION or length > MAX_PAYLOAD:
                del self.buffer[0]
                continue
            n = length + 10
            if len(self.buffer) < n:
                break
            if crc(self.buffer[2:n-2]) != unpack("<H", self.buffer[n-2:n])[0]:
                del self.buffer[0]
                continue
            frames.append((op, seq, bytes(self.buffer[8:n-2])))
            del self.buffer[:n]
        return frames


@dataclass(frozen=True, slots=True)
class Status:
    state: int
    error: int
    flags: int
    identifier: int
    index: int
    count: int
    x: int
    y: int
    yaw: float
    uptime: int

    @property
    def pose_valid(self): return bool(self.flags & 2)
    @property
    def calibrated(self): return bool(self.flags & 1)
    @property
    def motor_ready(self): return bool(self.flags & 4)
    @property
    def stopped(self): return bool(self.flags & 8)
    @property
    def estop(self): return bool(self.flags & 16)
    @property
    def ops_ready(self): return bool(self.flags & 32)


def status(payload):
    if len(payload) != _STATUS.size or payload[0] != VERSION:
        return None
    _, state, error, flags, rid, index, count, x, y, yaw, uptime = _STATUS.unpack(payload)
    return Status(state,error,flags,rid,index,count,x,y,yaw/1000,uptime)


def encode_route(points, route_id):
    if not 1 <= route_id <= 65535 or not 2 <= len(points) <= MAX_POINTS:
        raise ValueError("路线长度或编号无效")
    payload = b"".join(_NODE.pack(round(n.pose.x), round(n.pose.y), round(n.pose.yaw*100),
                                  n.speed | (STOP_BIT if n.stop else 0) |
                                  (DWELL_BIT if n.dwell else 0)) for n in points)
    groups = [[(BEGIN,pack("<BHHH",VERSION,route_id,len(points),crc(payload)))]]
    blocks = [(DATA,pack("<HH",route_id,i)+payload[i*8:(i+CHUNK)*8])
              for i in range(0,len(points),CHUNK)]
    groups.extend(blocks[i:i+WINDOW] for i in range(0,len(blocks),WINDOW))
    groups.append([(COMMIT,pack("<H",route_id))])
    return groups
