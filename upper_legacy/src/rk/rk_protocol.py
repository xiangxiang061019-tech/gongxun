# -*- coding: utf-8 -*-
"""RK 私有串口协议（A5 5A）——与固件保持一致的唯一常量/组帧/解析实现。

**常量来源**：下位机固件 `02Lower/APP/rk_protocol.h`（以及 `arm.h` 的 OP/状态码）。
改任何一个常量/字段偏移，必须同时改这两处，并在 `tools/gen_rk_protocol.py`
里对照固件头文件跑一遍自检（`python tools/gen_rk_protocol.py --header <路径>`）。

帧结构（多字节字段一律小端）：
    偏移   0     1     2      3      4..5     6..7     8..       末尾 2 字节
    内容  0xA5  0x5A  ver    type   seq(L)   len(L)  payload    CRC16(L)
    CRC16：多项式 0x1021、初值 0xFFFF（CRC-16/CCITT-FALSE），范围 = ver..payload 末字节。

长度常量（固件当前版本，2026-11-15 对齐）：
    RK_PROTOCOL_MAX_PAYLOAD        96   单帧 payload 上限（旧代码按 128 收，偏大）
    RK_ARM_CMD_PAYLOAD_SIZE        16   0x05 机械臂命令
    RK_ARM_STATUS_PAYLOAD_SIZE     36   0x86 机械臂状态（旧代码 ARM_STATUS_LEN=28 是错的；
                                        固件 Phase2 扩到 36，[32] 为 reject 原因码）
    RK_GRIPPER_STATUS_PAYLOAD_SIZE 40   0x87 夹爪状态
    RK_STATUS_PAYLOAD_SIZE         49   0x81 底盘状态（固件 Phase1 扩到 49，[48] safety_flags）
    RK_DIAG_STATUS_PAYLOAD_SIZE    32   0x88 诊断帧（固件 Phase2 新增，1Hz）

兼容策略：解析函数先校验“最小可解长度”，之后每个字段按 `if len(payload) >= N`
逐个判长度；老固件短帧不会 IndexError，缺的字段给默认值。
"""
import time

# ── 帧格式 ──────────────────────────────────────────────────────────────────
FRAME_HEAD = b'\xA5\x5A'
PROTO_VER = 0x01
HEADER_LEN = 8
CRC_LEN = 2
MAX_PAYLOAD = 96                  # RK_PROTOCOL_MAX_PAYLOAD

# ── 消息类型 ────────────────────────────────────────────────────────────────
MSG_CMD_VELOCITY = 0x01           # (下行) 底盘速度指令
MSG_CMD_TARGET = 0x02             # (下行) 绝对目标 x/y mm
MSG_CMD_SET_POSE = 0x08
MSG_CMD_REL_MOVE = 0x07           # (下行) 相对位移 dx/dy/dyaw（车体坐标）
MSG_SERVICE_RESET = 0x07          # 新固件：安全停机后的会话复位，payload=5A A5
MSG_OPS_TEXT = 0x03               # (上行) OPS 定位原文
MSG_OPS_CMD = 0x04                # (下行) 透传 OPS 命令
MSG_ARM_CMD = 0x05                # (下行) 机械臂动作命令
MSG_ARM_MULTI = 0x06              # (下行) 机械臂多轴同步命令
MSG_CHASSIS_STATUS = 0x81         # (上行) 底盘状态
MSG_ARM_STATUS = 0x86             # (上行) 机械臂状态
MSG_GRIPPER_STATUS = 0x87         # (上行) 夹爪（HX-30HM 总线舵机）状态
MSG_DIAG_STATUS = 0x88            # (上行) 固件实时诊断帧（1Hz，任务栈/堆/队列）

# ── 各 payload 长度 ─────────────────────────────────────────────────────────
CMD_VELOCITY_PAYLOAD_LEN = 16
CMD_TARGET_PAYLOAD_LEN = 16
CMD_REL_PAYLOAD_LEN = 16           # RK_CMD_REL_PAYLOAD_SIZE
OPS_TEXT_MAX = 94                 # RK_OPS_TEXT_MAX
OPS_CMD_MAX = 32                  # RK_OPS_CMD_MAX
ARM_CMD_PAYLOAD_LEN = 16          # RK_ARM_CMD_PAYLOAD_SIZE
ARM_MULTI_PAYLOAD_LEN = 34        # RK_ARM_MULTI_PAYLOAD_SIZE（4 + 3*10）
ARM_MULTI_ENTRY_LEN = 10
ARM_STATUS_LEN = 36               # RK_ARM_STATUS_PAYLOAD_SIZE（Phase2：+[32]reject）
ARM_STATUS_MIN_LEN = 32           # 旧代码的 24/28 字节帧直接判短帧，不再猜字段
GRIPPER_STATUS_LEN = 40           # RK_GRIPPER_STATUS_PAYLOAD_SIZE
GRIPPER_STATUS_MIN_LEN = 10       # 位置/错误/标志/年龄/收发计数
CHASSIS_STATUS_LEN = 95           # RK_STATUS_PAYLOAD_SIZE，含路线状态
CHASSIS_STATUS_MIN_LEN = 16       # uptime + 4 轮 RPM + flags + 回显序号
DIAG_STATUS_LEN = 56              # RK_DIAG_STATUS_PAYLOAD_SIZE（0x88，1Hz）

# ── 机械臂动作码（arm.h：ARM_CMD_*）───────────────────────────────────────
OP_HOME = 1
OP_MOVE = 2
OP_STOP = 3
OP_CLEAR = 4                      # CLEAR_FAULT
OP_SETZERO = 5
OP_JOG = 6
OP_CLEAR_PROTECT = 7
OP_TRAVEL_TEST = 8
OP_GRIPPER = 9
OP_GRIPPER_SET = 10
OP_GRIPPER_BAUD = 11
OP_SET_MPR = 12
OP_SET_MAX = 13
OP_GRIP_ZERO = 14

# 唯一键：旧代码 OP_TRAVEL_TEST 在 dict 里重复写了两遍（P1-8 清理）
OP_NAMES = {
    OP_HOME: 'HOME',
    OP_MOVE: 'MOVE',
    OP_STOP: 'STOP',
    OP_CLEAR: 'CLEAR',
    OP_SETZERO: 'SETZERO',
    OP_JOG: 'JOG',
    OP_CLEAR_PROTECT: 'CLEAR_PROTECT',
    OP_TRAVEL_TEST: 'TRAVEL_TEST',
    OP_GRIPPER: 'GRIPPER',
    OP_GRIPPER_SET: 'GRIPPER_SET',
    OP_GRIPPER_BAUD: 'GRIPPER_BAUD',
    OP_SET_MPR: 'SET_MPR',
    OP_SET_MAX: 'SET_MAX',
    OP_GRIP_ZERO: 'GRIP_ZERO',
}

# 不需要“运行态互斥”即可下发的安全命令（停止/急停/清故障/清堵转保护）
SAFE_OPS = frozenset((OP_STOP, OP_CLEAR, OP_CLEAR_PROTECT))

# ── 状态/故障码（arm.h：ARM_STATE_* / ARM_FAULT_*）────────────────────────
STATE_NAMES = ['初始化', '回零中', '就绪', '定位中', '故障', '离线', '点动中', '行程测试']
FAULT_NAMES = {0: '无', 1: '超时', 2: '电机', 3: '限位', 4: '中止'}
# arm.h：last_reject（0x86 payload[32]，Phase2 新增）
ARM_REJECT_NAMES = {0: '无', 1: '未回零', 2: '状态不允许', 3: '队列满'}
# safety.h：safety_get_flags()（0x86 夹爪安全字节 / 0x88[29] / 0x81[48] 共用）
SAFETY_FLAGS = {'beat_miss': 0x01, 'iwdg_on': 0x02,
                'motor_fault': 0x04, 'servo_off': 0x08, 'estop': 0x10}
AXES = [(0, 'Z 升降轴', 5), (1, 'X 伸缩轴', 6)]
JOG_MM = 0.5


# ── 基础编解码 ──────────────────────────────────────────────────────────────
def crc16_ccitt(data):
    """CRC-16/CCITT-FALSE：多项式 0x1021、初值 0xFFFF、不反转、无末尾异或。"""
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
    """组一帧（自动加帧头/长度/CRC）。payload 超长直接报错，避免发坏帧。"""
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError('payload 太长：%d > %d' % (len(payload), MAX_PAYLOAD))
    body = (bytes([PROTO_VER, msg_type & 0xFF])
            + int(seq & 0xFFFF).to_bytes(2, 'little')
            + len(payload).to_bytes(2, 'little')
            + payload)
    return FRAME_HEAD + body + crc16_ccitt(body).to_bytes(2, 'little')


def arm_cmd_frame(seq, op, axis, target_cmm=0, speed=0, accel=0, goal=0):
    """机械臂命令帧（0x05，16 字节 payload）。"""
    p = bytearray(ARM_CMD_PAYLOAD_LEN)
    p[0] = op & 0xFF
    p[1] = axis & 0xFF
    p[4:8] = int(target_cmm).to_bytes(4, 'little', signed=True)
    p[8:10] = int(speed).to_bytes(2, 'little')
    p[10:12] = int(accel).to_bytes(2, 'little')
    p[12:16] = int(goal).to_bytes(4, 'little')
    return build_frame(MSG_ARM_CMD, seq, bytes(p))


def arm_multi_frame(seq, entries):
    """机械臂多轴同步命令帧（0x06）：entries = [(axis, target_cmm, speed, accel), ...]。

    固件 `RK_ARM_MULTI_PAYLOAD_SIZE = 4 + 3*10`，最多 3 轴。这里留作协议层
    对外接口，页面当前用逐轴 0x05（固件每轴独立队列，行为一致）。
    """
    payload = bytearray(ARM_MULTI_PAYLOAD_LEN)
    payload[0] = len(entries) & 0xFF
    for idx, (axis, target_cmm, speed, accel) in enumerate(entries[:3]):
        off = 4 + idx * ARM_MULTI_ENTRY_LEN
        payload[off] = axis & 0xFF
        payload[off + 1] = 0
        payload[off + 2:off + 6] = int(target_cmm).to_bytes(4, 'little', signed=True)
        payload[off + 6:off + 8] = int(speed).to_bytes(2, 'little')
        payload[off + 8:off + 10] = int(accel).to_bytes(2, 'little')
    return build_frame(MSG_ARM_MULTI, seq, bytes(payload))


# ── 流式切帧 ────────────────────────────────────────────────────────────────
def extract_frames(buf, max_payload=MAX_PAYLOAD):
    """从 bytearray 缓冲区里切出所有完整有效帧（就地消费）。

    返回 (frames, bad)：
        frames = [(msg_type, payload: bytes, seq), ...]
        bad    = 本次丢掉的坏帧数（长度非法 / CRC 错）
    假帧头防护：长度非法或 CRC 错只丢 2 字节重新同步，绝不把半帧当有效帧。
    """
    frames = []
    bad = 0
    while True:
        idx = buf.find(FRAME_HEAD)
        if idx < 0:
            if len(buf) > 8192:      # 全是垃圾：别让缓冲区无限涨
                buf.clear()
            return frames, bad
        if idx > 0:
            del buf[:idx]
        if len(buf) < HEADER_LEN:
            return frames, bad
        length = int.from_bytes(buf[6:8], 'little')
        if length > max_payload:
            bad += 1
            del buf[:2]
            continue
        total = HEADER_LEN + length + CRC_LEN
        if len(buf) < total:
            return frames, bad
        frame = bytes(buf[:total])
        want = int.from_bytes(frame[HEADER_LEN + length:total], 'little')
        if crc16_ccitt(frame[2:HEADER_LEN + length]) != want:
            bad += 1
            del buf[:2]
            continue
        seq = int.from_bytes(frame[4:6], 'little')
        payload = frame[HEADER_LEN:HEADER_LEN + length]
        frames.append((frame[3], payload, seq))
        del buf[:total]


def parse_frame(frame):
    """校验一整帧（不流式）；合法返回 (msg_type, payload, seq)，否则 None。"""
    if len(frame) < HEADER_LEN + CRC_LEN or not frame.startswith(FRAME_HEAD):
        return None
    length = int.from_bytes(frame[6:8], 'little')
    total = HEADER_LEN + length + CRC_LEN
    if length > MAX_PAYLOAD or len(frame) != total:
        return None
    want = int.from_bytes(frame[HEADER_LEN + length:total], 'little')
    if crc16_ccitt(frame[2:HEADER_LEN + length]) != want:
        return None
    return frame[3], frame[HEADER_LEN:HEADER_LEN + length], \
        int.from_bytes(frame[4:6], 'little')


# ── 字段读取（越界给默认值，不抛异常）──────────────────────────────────────
def _u16(payload, off, default=0):
    return (int.from_bytes(payload[off:off + 2], 'little')
            if len(payload) >= off + 2 else default)


def _i16(payload, off, default=0):
    return (int.from_bytes(payload[off:off + 2], 'little', signed=True)
            if len(payload) >= off + 2 else default)


def _u32(payload, off, default=0):
    return (int.from_bytes(payload[off:off + 4], 'little')
            if len(payload) >= off + 4 else default)


def _i32(payload, off, default=0):
    return (int.from_bytes(payload[off:off + 4], 'little', signed=True)
            if len(payload) >= off + 4 else default)


# ── 上行解析 ────────────────────────────────────────────────────────────────
def parse_arm_status(payload, rx_ms=None):
    """0x86 机械臂状态：短帧（<32B）返回 None，缺字段用默认值（P0-3）。

    布局（固件 rk_link_send_arm_status，Phase2 共 36 字节）：
      [0]状态 [1]故障 [2]flags [3]轴号 [4..7]位置(0.01mm) [8..11]目标
      [12..15]驱动器原始位置(0.1°) [16]清零应答计数 [17]总线状态
      [18..19]tx_failed [20..21]queue_full [22]位置帧应答 [23]命令计数
      [24..25] 本次速度(0.1mm/s) [26..27]加速度 [28..29]mm/rev*100 [30..31]软上限(0.1mm)
      [32]最近一次拒绝原因码（Phase2 新增 last_reject；含义见 ARM_REJECT_NAMES）
    """
    if payload is None or len(payload) < ARM_STATUS_MIN_LEN:
        return None
    return {
        'state': payload[0],
        'fault': payload[1],
        'flags': payload[2],
        'axis': payload[3],
        'pos_cmm': _i32(payload, 4),
        'tgt_cmm': _i32(payload, 8),
        'raw_tenths': _i32(payload, 12),
        'clear_seq': payload[16],
        'bus_flags': payload[17],
        'tx_failed': _u16(payload, 18),
        'queue_full': _u16(payload, 20),
        'fd_status': payload[22],
        'cmd_count': payload[23],
        'spd_cmm_s': _u16(payload, 24),
        'accel_mm_s2': _u16(payload, 26),
        # 旧固件没有这两个字段：保留原来的兜底默认值，页面显示不变
        'mm_per_rev_cmm': _u16(payload, 28, 4000),
        'max_mm_cmm': _u16(payload, 30, 15000),
        # Phase2：拒绝原因码（长度不够给 0 = 没拒绝过）
        'reject': payload[32] if len(payload) >= 33 else 0,
        'rx_ms': rx_ms if rx_ms is not None else time.time(),
    }


def parse_gripper_status(payload, rx_ms=None):
    """0x87 夹爪状态：按字段逐个判长度，短帧不会 IndexError（P0-3）。

    布局（固件 rk_link_send_gripper_status，40 字节）：
      [0..1]位置 [2]应答错误 [3]flags(bit0在线/bit1位置有效) [4..5]年龄ms
      [6..7]tx [8..9]rx [10..13]baud [14..15]原始字节数 [16]末字节
      [18..19]速度 [20..21]负载 [22]电压(0.1V) [23]温度 [24..25]电流mA
      [26]错误状态 [27]移动标志 [28..29]控制循环最大周期 [30..31]最近周期
      [32]安全标志 [33]心跳丢失 [34]看门狗 [35]零点已设置
      [36..37]相对角度(0.1°) [38..39]零点 raw
    """
    if payload is None or len(payload) < GRIPPER_STATUS_MIN_LEN:
        return None
    st = {
        'pos': _u16(payload, 0),
        'err': payload[2],
        'flags': payload[3],
        'age_ms': _u16(payload, 4),
        'tx': _u16(payload, 6),
        'rx': _u16(payload, 8),
        'baud': _u32(payload, 10),
        'raw_bytes': _u16(payload, 14),
        'last_byte': payload[16] if len(payload) > 16 else 0,
        # 以下字段老固件没有：默认 0，页面显示 --/0
        'speed': 0, 'load': 0, 'voltage': 0, 'temperature': 0,
        'current_ma': 0, 'err_status': 0, 'moving': 0,
        'loop_max_ms': 0, 'loop_last_ms': 0,
        'safety_flags': 0, 'beat_miss': 0, 'iwdg': 0,
        'zero_valid': False, 'rel_deg_x10': 0, 'zero_raw': 0,
        'rx_ms': rx_ms if rx_ms is not None else time.time(),
    }
    if len(payload) >= 28:
        st.update({
            'speed': _i16(payload, 18),
            'load': _i16(payload, 20),
            'voltage': payload[22],
            'temperature': payload[23],
            'current_ma': _u16(payload, 24),
            'err_status': payload[26],
            'moving': payload[27],
        })
    if len(payload) >= 32:
        st.update({
            'loop_max_ms': _u16(payload, 28),
            'loop_last_ms': _u16(payload, 30),
        })
    if len(payload) >= 36:
        st.update({
            'safety_flags': payload[32],
            'beat_miss': payload[33],
            'iwdg': payload[34],
            'zero_valid': bool(payload[35]),
        })
    if len(payload) >= 40:
        st.update({
            'rel_deg_x10': _i16(payload, 36),
            'zero_raw': _u16(payload, 38),
        })
    return st


def parse_chassis_status(payload, rx_ms=None):
    """0x81 底盘状态（Phase1 共 49 字节，固件 rk_link_send_status）。

      +0 u32 uptime_ms            +4 4×i16 四轮 RPM
      +12 u16 flags               +14 u16 最近接受序号（无则 0xFFFF）
      +16 u32 valid_frames        +20 u32 bad_frames
      +24 u16 rx_overruns         +26 u16 uart_errors
      +28 4×i16 实测 RPM×10       +36 u16 实测值有效掩码
      +38 i32 x_mm                +42 i32 y_mm
      +46 nav_state               +47 ops_flags
      +48 safety_flags（Phase1 新增）
    """
    if payload is None or len(payload) < CHASSIS_STATUS_MIN_LEN:
        return None
    st = {
        'uptime_ms': _u32(payload, 0),
        'wheel_rpm': [_i16(payload, 4 + i * 2) for i in range(4)],
        'flags': _u16(payload, 12),
        'last_rx_seq': _u16(payload, 14, 0xFFFF),
        'valid_frames': _u32(payload, 16),
        'bad_frames': _u32(payload, 20),
        'rx_overruns': _u16(payload, 24),
        'uart_errors': _u16(payload, 26),
        'actual_rpm_x10': [_i16(payload, 28 + i * 2) for i in range(4)],
        'actual_valid_mask': _u16(payload, 36),
        'x_mm': _i32(payload, 38),
        'y_mm': _i32(payload, 42),
        'nav_state': payload[46] if len(payload) > 46 else 0,
        'ops_flags': payload[47] if len(payload) > 47 else 0,
        # Phase1 新增：安全状态位（长度不够给 0）
        'safety_flags': payload[48] if len(payload) > 48 else 0,
        'rx_ms': rx_ms if rx_ms is not None else time.time(),
    }
    if len(payload) >= 46:
        st['x_mm'] = int.from_bytes(payload[38:42], 'little', signed=True)
        st['y_mm'] = int.from_bytes(payload[42:46], 'little', signed=True)
    if len(payload) >= 47:
        st['nav_state'] = payload[46]
    if len(payload) >= 48:
        st['ops_flags'] = payload[47]
    if len(payload) >= 49:
        st['safety_flags'] = payload[48]
    if len(payload) >= 53:
        st['yaw_mdeg'] = int.from_bytes(payload[49:53], 'little', signed=True)
    if len(payload) >= 57:
        st['nav_heading_cdeg'] = int.from_bytes(payload[53:55], 'little', signed=True)
        st['nav_yaw_err_cdeg'] = int.from_bytes(payload[55:57], 'little', signed=True)
    if len(payload) >= 73:
        st['wheel_x_mm'] = int.from_bytes(payload[57:61], 'little', signed=True)
        st['wheel_y_mm'] = int.from_bytes(payload[61:65], 'little', signed=True)
        st['wheel_yaw_mdeg'] = int.from_bytes(payload[65:69], 'little', signed=True)
        st['odom_flags'] = int.from_bytes(payload[69:71], 'little')
        st['odom_corr_mm_x10'] = int.from_bytes(payload[71:73], 'little', signed=True)
    if len(payload) >= 93:
        st.update(route_state=payload[87], route_index=payload[88],
                  route_count=payload[89], route_error=payload[90],
                  route_id=int.from_bytes(payload[91:93], 'little'))
    return st


def parse_diag_status(payload, rx_ms=None):
    """0x88 固件实时诊断帧（32 字节，1Hz；固件 Phase2 新增）。

    字段按固件定义原样解析（不猜业务含义，页面只展示）：
      [0..3]  uptime_ms           固件运行时间
      [4..7]  free_heap           当前 FreeRTOS 剩余堆
      [8..11] min_free_heap       历史最小剩余堆
      [12..13] emm_reply_us       EMM 总线回帧延迟最大值（us）
      [14..15] chassis_loop_max_ms 底盘控制循环最大周期（ms）
      [16..23] task_stack        8 个任务栈高水位（单位：字/word，固件顺序
                                 safety/emm/chassis/arm/linkRx/monitor/rkTx/default）
      [24..25] rk_tx_free        rkTx 发送队列剩余深度（固件写 u16，[25] 恒 0）
      [26]    arm_queue_0        arm 命令队列 0 深度（固件原样）
      [27]    arm_queue_1        arm 命令队列 1 深度（固件原样）
      [28]    emm_tx_free        EMM 发送队列剩余深度
      [29]    safety_flags       安全状态位（含义见 SAFETY_FLAGS）
      [30] UART4/USART1 DMA 状态；[31] 有效帧计数低 8 位
      [50..53] UART4/USART1 最近接收序号；[54] 当前运动源；[55] 路线源
    """
    if payload is None or len(payload) < 52:
        return None
    st = {
        'uptime_ms': _u32(payload, 0),
        'free_heap': _u32(payload, 4),
        'min_free_heap': _u32(payload, 8),
        'emm_reply_us': _u16(payload, 12),
        'chassis_loop_max_ms': _u16(payload, 14),
        'task_stack': list(payload[16:24]),
        'rk_tx_free': payload[24],
        'arm_queue_0': payload[26],
        'arm_queue_1': payload[27],
        'emm_tx_free': payload[28],
        'safety_flags': payload[29],
        'rx_ms': rx_ms if rx_ms is not None else time.time(),
    }
    if len(payload) >= 56:
        st.update(
            uart4_rx_seq=_u16(payload, 50, 0xFFFF),
            usart1_rx_seq=_u16(payload, 52, 0xFFFF),
            motion_source=payload[54],
            nav_source=payload[55],
        )
    return st


# ── 下行组帧便捷函数（底盘页/其它页以后可以复用）──────────────────────────
def velocity_frame(seq, vx_mm_s=0, vy_mm_s=0, wz_mrad_s=0, flags=0):
    """0x01 底盘速度指令（16 字节，工作区字段 [4..7]/[8..11]/[12..13]/[14..15]）。"""
    p = bytearray(CMD_VELOCITY_PAYLOAD_LEN)
    p[4:8] = int(vx_mm_s).to_bytes(4, 'little', signed=True)
    p[8:12] = int(vy_mm_s).to_bytes(4, 'little', signed=True)
    p[12:14] = int(wz_mrad_s).to_bytes(2, 'little', signed=True)
    p[14:16] = int(flags).to_bytes(2, 'little')
    return build_frame(MSG_CMD_VELOCITY, seq, bytes(p))


def build_set_pose_frame(seq, x_mm, y_mm, yaw_mdeg):
    """0x08 绝对位姿校正（视觉/上位机用）"""
    payload = (int(round(x_mm)).to_bytes(4, "little", signed=True)
               + int(round(y_mm)).to_bytes(4, "little", signed=True)
               + int(round(yaw_mdeg)).to_bytes(4, "little", signed=True))
    return build_frame(MSG_CMD_SET_POSE, seq, payload)


def build_abs_frame(seq, x_mm, y_mm, goal_id, enabled=True, estop=False,
                    yaw_mdeg=None, flags8=0, *, quantize=round):
    """0x02 绝对坐标目标；flags8 bit0=先转后走 bit1=严格对接"""
    size = 20 if yaw_mdeg is not None else 16
    payload = bytearray(size)
    payload[0:4] = int(quantize(x_mm)).to_bytes(4, "little", signed=True)
    payload[4:8] = int(quantize(y_mm)).to_bytes(4, "little", signed=True)
    payload[8:12] = (int(goal_id) & 0xFFFFFFFF).to_bytes(4, "little")
    flags = 0x01 if enabled else 0x00
    if estop:
        flags |= 0x02
    if yaw_mdeg is not None:
        flags |= 0x04
        payload[16:20] = int(quantize(yaw_mdeg)).to_bytes(4, "little", signed=True)
    payload[12] = flags
    payload[13] = flags8 & 0xFF
    return build_frame(MSG_CMD_TARGET, seq, bytes(payload))


CMD_FLAG_ENABLE = 0x01
CMD_FLAG_ESTOP = 0x02
MSG_OPS_CMD = 0x04
OPS_CMD_MAX = 32


def build_velocity_frame(seq, vx_mm_s, vy_mm_s, yaw_mdeg_s, enabled, estop):
    """Current chassis velocity, with signed 32-bit mm/s and mdeg/s fields."""
    flags = (CMD_FLAG_ENABLE if enabled else 0) | (CMD_FLAG_ESTOP if estop else 0)
    axes = (vx_mm_s, vy_mm_s, yaw_mdeg_s)
    return build_frame(MSG_CMD_VELOCITY, seq,
                       b''.join(int(v).to_bytes(4, 'little', signed=True) for v in axes)
                       + bytes((flags, 0, 0, 0)))


def build_rel_frame(seq, dx_mm, dy_mm, dyaw_mdeg, speed_mm_s, enabled, estop):
    flags = (CMD_FLAG_ENABLE if enabled else 0) | (CMD_FLAG_ESTOP if estop else 0)
    axes = (dx_mm, dy_mm, dyaw_mdeg)
    return build_frame(MSG_CMD_REL_MOVE, seq,
                       b''.join(int(v).to_bytes(4, 'little', signed=True) for v in axes)
                       + int(speed_mm_s).to_bytes(2, 'little') + bytes((flags, 0x5A)))


def build_ops_cmd_frame(seq, data):
    return build_frame(MSG_OPS_CMD, seq, bytes(data)[:OPS_CMD_MAX])


class FrameParser:
    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.bad_versions = 0

    def feed(self, data, *, include_seq=False):
        self.buf.extend(data)
        frames = []
        while True:
            idx = self.buf.find(b"\xa5\x5a")
            if idx < 0:
                if len(self.buf) and self.buf[-1] == FRAME_HEAD[0]:
                    del self.buf[:-1]
                else:
                    self.buf.clear()
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < HEADER_LEN:
                break
            length = int.from_bytes(self.buf[6:8], "little")
            if length > 256:
                del self.buf[0]
                continue
            total = HEADER_LEN + length + 2
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            calc = crc16_ccitt(frame[2:HEADER_LEN + length])
            recv = int.from_bytes(frame[HEADER_LEN + length:total], "little")
            if frame[2] != PROTO_VER:
                self.bad_versions += 1
                del self.buf[0]
                continue
            if calc != recv:
                self.crc_errors += 1
                del self.buf[0]
                continue
            payload = frame[HEADER_LEN:HEADER_LEN + length]
            if include_seq:
                frames.append((frame[3], payload, int.from_bytes(frame[4:6], "little")))
            else:
                frames.append((frame[3], payload))
            del self.buf[:total]
        return frames


