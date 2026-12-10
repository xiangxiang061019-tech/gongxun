from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Any, Iterable

from .serial_protocol import Frame, crc16, encode_frame


#============================== 路线协议固定值 ==============================
ROUTE_BEGIN                    = 0x30  # 固定协议值：路线传输开始帧
ROUTE_CHUNK                    = 0x31  # 固定协议值：路线航点分片帧
ROUTE_COMMIT                   = 0x32  # 固定协议值：路线传输提交帧
ROUTE_START                    = 0x33  # 固定协议值：启动指定路线
ROUTE_CANCEL                   = 0x34  # 固定协议值：取消指定路线
ROUTE_STATUS_REQUEST           = 0x35  # 固定协议值：查询指定路线状态
ROUTE_ACK                      = 0x36  # 固定协议值：下位机确认响应
ROUTE_NACK                     = 0x37  # 固定协议值：下位机拒绝响应
ROUTE_STATUS                   = 0x38  # 固定协议值：路线状态上报
ROUTE_STATUS_START_POINT_OFFSET = 5    # 状态帧起点编号偏移，单位 byte；由协议字段布局决定

ROUTE_PROTOCOL_VERSION         = 1    # 路线协议版本号；与下位机接收端保持一致
ROUTE_PIVOT_PROTOCOL_VERSION   = 4    # 固定协议值：通用圆角v4，拒绝旧v2/v3；前20字节保持，追加4字节几何
CORNER_WIRE_SIZE                = 24   # v4半径u16mm+转角i16cdeg追加于前20字节
ROUTE_ENTRY_PROTOCOL_VERSION    = 5    # 新入口移动旋转明确版本，旧v4含义不变
ENTRY_WIRE_SIZE                 = 28   # v5在24字节后追加入口长度u16mm及保留u16=0
WAYPOINT_WIRE_SIZE              = 20   # 单个航点编码长度，单位 byte；由二进制字段布局决定
# USART1 的 DMA 缓冲区为 128 字节。5 个航点时：
# 7 字节帧开销 + (4 + 5 * 20) 字节 CHUNK 负载 = 111 字节，留有余量。
#============================== 路线分片参数 ================================
DEFAULT_WAYPOINTS_PER_CHUNK    = 5    # 每个 CHUNK 默认航点数；需小于 USART1 DMA 缓冲区限制

#============================== 动作与标志编码 ==============================
ACTION_CODES = {
    "NONE": 0,          # 无机械动作，仅通过该航点
    "SCAN_QR": 1,       # 触发二维码扫描流程
    "PICK_RAW": 2,      # 触发原料抓取流程
    "PLACE_ROUGH": 3,   # 触发粗加工区放置流程
    "PLACE_STORAGE": 4, # 触发暂存区放置流程
    "FINISH": 5,        # 触发路线结束收尾流程
}
ACTION_NAMES = {value: key for key, value in ACTION_CODES.items()}
FLAG_BITS = {
    "PASS_THROUGH": 0x01,  # 通过点：允许较宽位置容差
    "APPROACH": 0x02,      # 动作靠近点：动作前的准备位置
    "STOP_ACTION": 0x04,   # 动作停靠点：需要停稳后执行动作
    "REVERSE": 0x08,       # 该段使用倒车运动
    "TURN_IN_PLACE": 0x10, # 该点需要原地转向
    "IGNORE_YAW": 0x20,    # 到点时忽略航向角要求
    "ENTRY_ROTATE": 0x40,  # 仅v5入口移动旋转，旧版本不将该位解释为新动作
    "PIVOT_BR_CW": 0x80,   # 固定协议标志名保留：v4通用连续圆角；半径和CCW转角见扩展字段
}
FLAG_NAMES = {value: key for key, value in FLAG_BITS.items()}


class RouteTransferError(ValueError):
    pass


@dataclass(frozen=True)
class DecodedRoute:
    route_id: int
    waypoints: list[dict[str, Any]]


def _u16(value: int) -> bytes:
    if not 0 <= value <= 0xFFFF:
        raise RouteTransferError("uint16 value out of range")
    return value.to_bytes(2, "little")


def _i16(value: int) -> bytes:
    if not -0x8000 <= value <= 0x7FFF:
        raise RouteTransferError("int16 value out of range")
    return value.to_bytes(2, "little", signed=True)


def _i32(value: int) -> bytes:
    if not -0x80000000 <= value <= 0x7FFFFFFF:
        raise RouteTransferError("int32 value out of range")
    return value.to_bytes(4, "little", signed=True)


def _encode_flags(flags: Iterable[str]) -> int:
    value = 0
    for flag in flags:
        try:
            value |= FLAG_BITS[flag]
        except KeyError as exc:
            raise RouteTransferError(f"unknown waypoint flag: {flag}") from exc
    return value


def _decode_flags(value: int) -> list[str]:
    return [name for bit, name in FLAG_NAMES.items() if value & bit]


def encode_waypoint(waypoint: dict[str, Any], *, extended: bool = False, entry_extended: bool = False) -> bytes:
    yaw_deg = float(waypoint["yaw_deg"])
    if not isfinite(yaw_deg):
        raise RouteTransferError("waypoint yaw must be finite")
    try:
        action = ACTION_CODES[str(waypoint["action"])]
    except KeyError as exc:
        raise RouteTransferError(f"unknown waypoint action: {waypoint['action']}") from exc
    motion = str(waypoint.get("motion", "FORWARD"))
    if motion not in ("FORWARD", "REVERSE"):
        raise RouteTransferError(f"unknown waypoint motion: {motion}")
    flags = list(waypoint.get("flags", ()))
    if motion == "REVERSE" and "REVERSE" not in flags:
        flags.append("REVERSE")
    payload = b"".join((
        _i32(round(float(waypoint["x_mm"]))),
        _i32(round(float(waypoint["y_mm"]))),
        _i16(round(yaw_deg * 100.0)),
        int(waypoint["timeout_ms"]).to_bytes(4, "little"),
        _u16(int(waypoint["acceptance_mm"])),
        bytes((_encode_flags(flags), action,
               int(waypoint.get("action_arg", 0)), int(waypoint["stage_id"]))),
    ))
    if len(payload) != WAYPOINT_WIRE_SIZE:
        raise AssertionError("unexpected waypoint wire size")
    radius = float(waypoint.get("corner_radius_mm",0))
    sweep = float(waypoint.get("corner_sweep_deg",0))
    corner = "PIVOT_BR_CW" in flags
    entry = "ENTRY_ROTATE" in flags
    entry_length=float(waypoint.get('entry_length_mm',0))
    if not isfinite(entry_length):
        raise RouteTransferError('entry length must be finite')
    if not isfinite(radius) or not isfinite(sweep):
        raise RouteTransferError("corner geometry must be finite")
    if entry:
        if (not entry_extended or corner or radius!=0 or abs(sweep)!=90 or not 120<=entry_length<=500
                or entry_length!=round(entry_length) or action!=0 or int(waypoint.get('action_arg',0))!=0
                or 'PASS_THROUGH' not in flags or set(flags)-{'PASS_THROUGH','ENTRY_ROTATE','REVERSE'}):
            raise RouteTransferError('入口移动旋转需要JSON v4/BEGIN v5、120~500mm长度、正负90度，无动作/预备/停车')
    elif entry_length!=0:
        raise RouteTransferError('ordinary/corner waypoint must have zero entry length')
    if corner:
        if "motion" in waypoint and ((motion == "REVERSE") != ("REVERSE" in flags)):
            raise RouteTransferError("corner motion and REVERSE flag disagree")
        if not extended or not 120 <= radius <= 240 or radius != round(radius) or abs(sweep) != 90:
            raise RouteTransferError("通用圆角需要JSON v3及显式120~240mm半径/正负90度转角，请重新生成路线")
        if (set(flags)-{"PASS_THROUGH","PIVOT_BR_CW","REVERSE"} or "PASS_THROUGH" not in flags
                or action != 0 or int(waypoint.get("action_arg",0)) != 0):
            raise RouteTransferError("corner cannot carry an action, stop or approach")
    elif not entry and (radius != 0 or sweep != 0):
        raise RouteTransferError("ordinary waypoint must have zero corner geometry")
    if extended:
        payload += _u16(round(radius))+_i16(round(sweep*100))
    if entry_extended:
        payload += _u16(round(entry_length))+_u16(0)
    return payload


def decode_waypoint(payload: bytes, index: int) -> dict[str, Any]:
    if len(payload) not in (WAYPOINT_WIRE_SIZE, CORNER_WIRE_SIZE,ENTRY_WIRE_SIZE):
        raise RouteTransferError("invalid waypoint wire size")
    flags = payload[16]
    # 旧v1/v4的0x40保持保留位语义，不能解释成入口移动旋转。
    if len(payload) != ENTRY_WIRE_SIZE:
        flags &= ~FLAG_BITS['ENTRY_ROTATE']
    action_code = payload[17]
    if action_code not in ACTION_NAMES:
        raise RouteTransferError("unknown waypoint action code")
    return {
        "index": index,
        "stage_id": payload[19],
        "stage": "",
        "x_mm": int.from_bytes(payload[0:4], "little", signed=True),
        "y_mm": int.from_bytes(payload[4:8], "little", signed=True),
        "yaw_deg": int.from_bytes(payload[8:10], "little", signed=True) / 100.0,
        "timeout_ms": int.from_bytes(payload[10:14], "little"),
        "acceptance_mm": int.from_bytes(payload[14:16], "little"),
        "flags": _decode_flags(flags),
        "action": ACTION_NAMES[action_code],
        "action_arg": payload[18],
        "motion": "REVERSE" if flags & FLAG_BITS["REVERSE"] else "FORWARD",
        "corner_radius_mm": int.from_bytes(payload[20:22],"little") if len(payload)>=CORNER_WIRE_SIZE else 0,
        "corner_sweep_deg": int.from_bytes(payload[22:24],"little",signed=True)/100 if len(payload)>=CORNER_WIRE_SIZE else 0,
        "entry_length_mm": int.from_bytes(payload[24:26],'little') if len(payload)==ENTRY_WIRE_SIZE else 0,
    }


def _wire_waypoints(document: dict[str, Any]) -> bytes:
    if document.get("schema") != "mission-route" or document.get("version") not in (2,3,4):
        raise RouteTransferError("only mission-route JSON version 2/3/4 can be transferred")
    waypoints = document.get("waypoints")
    if not isinstance(waypoints, list) or not waypoints:
        raise RouteTransferError("route has no execution waypoints")
    if len(waypoints) > 128:
        raise RouteTransferError("route has too many waypoints")
    has_corner = any("PIVOT_BR_CW" in p.get("flags",()) for p in waypoints)
    has_entry=any('ENTRY_ROTATE' in p.get('flags',()) for p in waypoints)
    if has_entry and document['version']!=4:
        raise RouteTransferError('入口移动旋转需要JSON v4；旧版本不能静默改变动作')
    if has_corner and document["version"] not in (3,4):
        raise RouteTransferError("旧JSON v2圆角含义不兼容，请重新生成并下发JSON v3路线")
    return b"".join(encode_waypoint(waypoint,extended=has_corner or has_entry,entry_extended=has_entry) for waypoint in waypoints)


def encode_route_frames(
    document: dict[str, Any],
    *,
    route_id: int = 1,
    waypoints_per_chunk: int = DEFAULT_WAYPOINTS_PER_CHUNK,
) -> list[Frame]:
    if not 0 <= route_id <= 0xFFFF:
        raise RouteTransferError("route id out of range")
    if not 1 <= waypoints_per_chunk <= 8:
        raise RouteTransferError("waypoints_per_chunk must be between 1 and 8")
    wire = _wire_waypoints(document)
    entry_extended=any('ENTRY_ROTATE' in p.get('flags',()) for p in document['waypoints'])
    extended = any("PIVOT_BR_CW" in p.get("flags",()) for p in document["waypoints"])
    wire_size = ENTRY_WIRE_SIZE if entry_extended else CORNER_WIRE_SIZE if extended else WAYPOINT_WIRE_SIZE
    # 128字节DMA上限包括帧头/CRC及4字节CHUNK头；v4最多4点，整帧107字节。
    waypoints_per_chunk = min(waypoints_per_chunk,(128-11)//wire_size)
    waypoint_count = len(wire) // wire_size
    chunk_count = (waypoint_count + waypoints_per_chunk - 1) // waypoints_per_chunk
    route_crc = crc16(wire)
    version = ROUTE_ENTRY_PROTOCOL_VERSION if entry_extended else ROUTE_PIVOT_PROTOCOL_VERSION if extended else ROUTE_PROTOCOL_VERSION
    begin = bytes((version,)) + _u16(route_id) + _u16(waypoint_count) + _u16(chunk_count) + _u16(route_crc)
    frames = [Frame(ROUTE_BEGIN, begin)]
    for chunk_index, start in enumerate(range(0, waypoint_count, waypoints_per_chunk)):
        count = min(waypoints_per_chunk, waypoint_count - start)
        payload = _u16(route_id) + bytes((start, count)) + wire[
            start * wire_size:(start + count) * wire_size
        ]
        frames.append(Frame(ROUTE_CHUNK, payload))
    frames.append(Frame(ROUTE_COMMIT, _u16(route_id) + _u16(route_crc)))
    return frames


def build_route_control_frame(message_type: int, route_id: int) -> Frame:
    if message_type not in (ROUTE_START, ROUTE_CANCEL, ROUTE_STATUS_REQUEST):
        raise RouteTransferError("unsupported route control message")
    return Frame(message_type, _u16(route_id))


def encode_frames_for_serial(frames: Iterable[Frame]) -> bytes:
    return b"".join(encode_frame(frame.message_type, frame.payload) for frame in frames)


def decode_route_frames(frames: Iterable[Frame]) -> DecodedRoute:
    frame_list = list(frames)
    if len(frame_list) < 3 or frame_list[0].message_type != ROUTE_BEGIN:
        raise RouteTransferError("route transfer is missing begin frame")
    begin = frame_list[0].payload
    if len(begin) != 9 or begin[0] not in (ROUTE_PROTOCOL_VERSION, ROUTE_PIVOT_PROTOCOL_VERSION,ROUTE_ENTRY_PROTOCOL_VERSION):
        raise RouteTransferError("invalid route begin payload")
    wire_size = ENTRY_WIRE_SIZE if begin[0]==ROUTE_ENTRY_PROTOCOL_VERSION else CORNER_WIRE_SIZE if begin[0] == ROUTE_PIVOT_PROTOCOL_VERSION else WAYPOINT_WIRE_SIZE
    route_id = int.from_bytes(begin[1:3], "little")
    waypoint_count = int.from_bytes(begin[3:5], "little")
    chunk_count = int.from_bytes(begin[5:7], "little")
    expected_crc = int.from_bytes(begin[7:9], "little")
    wire = bytearray()
    expected_start = 0
    actual_chunks = 0
    commit_crc = None
    for frame in frame_list[1:]:
        if frame.message_type == ROUTE_CHUNK:
            payload = frame.payload
            if len(payload) < 4 or int.from_bytes(payload[0:2], "little") != route_id:
                raise RouteTransferError("route chunk route id mismatch")
            start, count = payload[2], payload[3]
            if start != expected_start or count == 0 or len(payload) != 4 + count * wire_size:
                raise RouteTransferError("route chunks are not contiguous")
            wire.extend(payload[4:])
            expected_start += count
            actual_chunks += 1
        elif frame.message_type == ROUTE_COMMIT:
            if len(frame.payload) != 4 or int.from_bytes(frame.payload[0:2], "little") != route_id:
                raise RouteTransferError("route commit route id mismatch")
            commit_crc = int.from_bytes(frame.payload[2:4], "little")
        else:
            raise RouteTransferError("unexpected frame in route transfer")
    if commit_crc is None or actual_chunks != chunk_count or expected_start != waypoint_count:
        raise RouteTransferError("route transfer is incomplete")
    if commit_crc != expected_crc or crc16(bytes(wire)) != expected_crc:
        raise RouteTransferError("route transfer CRC mismatch")
    if begin[0] == ROUTE_PROTOCOL_VERSION and any(wire[i] & FLAG_BITS["PIVOT_BR_CW"]
            for i in range(16, len(wire), wire_size)):
        raise RouteTransferError("corner flag requires route protocol v4")
    if begin[0]==ROUTE_ENTRY_PROTOCOL_VERSION:
        for i in range(0,len(wire),wire_size):
            if int.from_bytes(wire[i+26:i+28],'little')!=0:
                raise RouteTransferError('entry reserved field must be zero')
    return DecodedRoute(
        route_id=route_id,
        waypoints=[
            decode_waypoint(bytes(wire[offset:offset + wire_size]), index)
            for index, offset in enumerate(range(0, len(wire), wire_size))
        ],
    )
