"""Display the optional v1 route-status diagnostic extension (legacy prefix kept)."""

STATUS_DIAGNOSTIC_SIZE = 71
STATUS_DIAGNOSTIC_VERSION = 1
ERROR_NAMES = (
    "无错误", "导航启动失败", "导航运行失败", "区域动作接口缺失",
    "区域动作启动失败", "区域动作失败", "区域动作状态异常",
)
NAV_FAULT_NAMES = ("无故障", "超时", "定位无效", "底盘命令失败", "转向验证失败", "连续转弯保护触发")


def format_trajectory_status(payload):
    """Format the read-only 0x40 trajectory status payload."""
    if len(payload) < 24:
        return ""
    state_names = ("IDLE", "RECEIVING", "COMMITTED", "ACTIVE", "DONE", "FAULT")
    state = payload[0]
    session = int.from_bytes(payload[2:4], "little")
    samples = int.from_bytes(payload[4:6], "little")
    received = int.from_bytes(payload[6:8], "little")
    consumed = int.from_bytes(payload[8:10], "little")
    buffered = int.from_bytes(payload[10:12], "little")
    return (f"TEB state={state_names[state] if state < len(state_names) else state} "
            f"session={session} samples={received}/{samples} consumed={consumed} "
            f"buffered={buffered} fault={payload[1]}")


def _name(names, value):
    return names[value] if value < len(names) else f"未知({value})"


def _health_text(payload, offset, label):
    pose_valid, imu_valid, valid_mask, stale_mask = payload[offset:offset + 4]
    wheels = []
    for index in range(4):
        bit = 1 << index
        age_offset = offset + 4 + 4 * index
        age = int.from_bytes(payload[age_offset:age_offset + 4], "little")
        if not valid_mask & bit or age == 0xFFFFFFFF:
            value = "无反馈"
        else:
            value = f"{age}ms" + ("(超时)" if stale_mask & bit else "")
        wheels.append(f"M{index + 1}={value}")
    return (
        f"{label}定位={'有效' if pose_valid else '无效'}，"
        f"{label}IMU={'有效' if imu_valid else '无效'}；"
        + "，".join(wheels)
    )


def format_route_diagnostics(payload):
    """Unknown/truncated extensions are ignored, not guessed or zero-filled."""
    if (len(payload) < STATUS_DIAGNOSTIC_SIZE or
            payload[20] != STATUS_DIAGNOSTIC_VERSION):
        return ""
    lines = []
    if payload[21]:
        index = payload[23]
        tick = int.from_bytes(payload[47:51], "little")
        lines.append(
            f"首次错误：{_name(ERROR_NAMES, payload[22])}；"
            f"故障点索引={index}（第{index + 1}个航点）"
        )
        lines.append(
            f"原始导航状态={payload[24]}，"
            f"原始导航故障={_name(NAV_FAULT_NAMES, payload[25])}，"
            f"动作状态={payload[26]}，记录tick={tick}ms"
        )
        lines.append(_health_text(payload, 27, "故障时"))
    lines.append(_health_text(payload, 51, "当前"))
    if len(payload) >= 137 and payload[71] == 1:
        lines.extend(_area_text(payload, 73, "当前区域"))
        if payload[72]:
            lines.extend(_area_text(payload, 105, "首次区域故障"))
    return "\n" + "\n".join(lines)


# 阶段表保留公共枚举的原始编号，包括保留阶段。
AREA_PHASE_NAMES = (
    '空闲',
    '等待扫码姿态软件斜坡',
    '等待扫码姿态稳定',
    '等待扫码模式确认',
    '等待二维码',
    '下发扫码返回升降',
    '启动扫码返回回转',
    '等待扫码返回软件斜坡',
    '等待扫码返回回转稳定',
    '等待扫码返回升降预算',
    '等待跟踪模式确认',
    '等待原料姿态软件斜坡',
    '等待原料姿态稳定',
    '发送原料批次',
    '等待原料批次确认',
    '选择原料目标',
    '等待原料位置及抓取许可',
    '启动原料抓取',
    '等待原料抓取完成',
    '等待原料识别重新伸出',
    '发送原料结果',
    '等待原料结果确认',
    '发送相机空闲',
    '等待相机空闲确认',
    '等待原料机械收尾',
    '等待粗加工姿态软件斜坡',
    '等待粗加工姿态稳定',
    '准备粗加工圆环',
    '启动粗加工圆环视觉',
    '等待粗加工圆环对中',
    '启动粗加工放置',
    '等待粗加工放置完成',
    '粗加工停止相机保留阶段',
    '启动粗加工回收',
    '等待粗加工回收完成',
    '启动粗加工回位',
    '等待粗加工回位软件斜坡',
    '等待粗加工回位稳定',
    '等待暂存姿态软件斜坡',
    '等待暂存姿态稳定',
    '准备暂存圆环',
    '启动暂存圆环视觉',
    '等待暂存圆环对中',
    '启动暂存放置或堆叠',
    '等待暂存放置或堆叠完成',
    '暂存停止相机保留阶段',
    '启动暂存回位',
    '等待暂存回位软件斜坡',
    '等待暂存回位稳定',
)
AREA_WAIT_NAMES = ("无", "软件斜坡", "动作预算/稳定等待", "发送相机请求", "相机ACK", "二维码结果", "新鲜匹配位置", "GRAB_READY", "机械完成", "圆环视觉对中", "动作下发")
AREA_STATUS_NAMES = ("空闲", "运行中", "完成", "故障", "停机失败")
AREA_ACTION_NAMES = ("无", "扫码", "原料抓取", "粗加工放置", "暂存放置", "结束")
AREA_FAULT_NAMES = ("无", "区域失败", "取消停机发送失败")


AREA_PHASE_NAMES = AREA_PHASE_NAMES + ('等待底盘到达原料逼近点',)


def _area_text(payload, offset, label):
    import struct
    (action, arg, status, phase, wait, target, color, ring, session,
     result, busy, camera_error, flags, retry, fault,
     action_ms, phase_ms, wait_ms, tick) = struct.unpack_from("<8BH6B4I", payload, offset)
    return [
        f"{label}：动作={_name(AREA_ACTION_NAMES, action)}，参数={arg}，"
        f"状态={_name(AREA_STATUS_NAMES, status)}，阶段={_name(AREA_PHASE_NAMES, phase)}，"
        f"等待={_name(AREA_WAIT_NAMES, wait)}",
        f"目标下标={'无' if target == 255 else target}，颜色={_name(('未知', '红', '绿', '蓝'), color)}，"
        f"圆环={ring}，会话={session}；机械结果={result}，机械忙={busy}，相机错误={camera_error}，"
        f"二维码缓存={'有效' if flags & 1 else '无效'}，并行机械收尾={'是' if flags & 2 else '否'}，"
        f"重试={retry}，故障类型={_name(AREA_FAULT_NAMES, fault)}",
        f"动作耗时={action_ms}ms，阶段耗时={phase_ms}ms，等待耗时={wait_ms}ms，记录tick={tick}ms",
    ]
