"""RK owns geometry and task supervision. The F429 owns all segment servos."""
import math
import secrets
import time
from threading import RLock

from r1_interfaces.msg import MotionSegment, SegmentCommand, SegmentStatus
from .drive_plan import wrap

KINDS = ('line', 'reverse', 'arc', 'turn', 'slide', 'zone')
REASONS = ('OK', '运动段格式错误', '底盘忙', '任务编号不匹配', '运动段顺序或连接错误',
           '整段校验失败', 'OPS 样本无效或会话已变化', '运动段起点不匹配',
           '轨迹或定位偏差超限', '下位机执行或心跳超时', '运动条件失效',
           '出弯横偏连续 500 ms 未收敛', '出弯回中超过 220 mm 或 2.5 s')


def make_upload(leg, transform, token, timeout):
    parts = []
    for part in leg.parts:
        a, b = part.points[0], part.points[-1]
        parts.append(MotionSegment(
            kind=KINDS.index(part.kind), start=list(map(float,a)), end=list(map(float,b)),
            initial=float(part.initial), peak=float(part.peak), final_speed=float(part.final),
            acceleration=float(part.acceleration), sweep=(getattr(part,"sweep",0.) or wrap(b.yaw-a.yaw))))
    return SegmentCommand(action=SegmentCommand.UPLOAD, token=token,
                          sent_ns=time.monotonic_ns(), timeout_ms=round(timeout*1000),
                          map_from_odom=[transform.tx,transform.ty,transform.dyaw], parts=parts)


class SegmentClient:
    def __init__(self, node, transform, callback_group):
        self.transform = transform
        self._lock = RLock()
        self._token = 0
        self._latest = None
        self.max_poll_gap = 0.
        self._publisher = node.create_publisher(SegmentCommand, '/r1/base/segments', 10)
        self._subscriber = node.create_subscription(
            SegmentStatus, '/r1/base/segment_status', self._feedback, 10,
            callback_group=callback_group)

    def _feedback(self, msg):
        with self._lock:
            if msg.token == self._token:
                if self._latest:
                    prev = self._latest[1]
                    if prev.state >= prev.DONE:
                        return
                    if msg.state < msg.DONE and not 0 < (msg.tick_ms-prev.tick_ms) % 2**32 < 2**31:
                        return
                self._latest = time.monotonic(), msg

    def _send(self, action):
        self._publisher.publish(SegmentCommand(action=action, token=self._token,
                                               sent_ns=time.monotonic_ns()))

    def upload(self, leg, timeout):
        with self._lock:
            if self._token:
                raise ValueError('上一段尚未释放底盘')
            token = secrets.randbelow(0xffffffff)+1
            req = make_upload(leg, self.transform(), token, timeout)
            self._latest = None
            self._started = False
            self._running = False
            self.max_poll_gap = 0.
            self._last_poll = self._last_pulse = self._uploaded = time.monotonic()
            self._count = len(leg.parts)
            self._token = token
            self._publisher.publish(req)

    def poll(self, now):
        with self._lock:
            if not self._token:
                raise ValueError('运动段已取消')
            self.max_poll_gap = max(self.max_poll_gap, now-self._last_poll)
            self._last_poll = now
            if not self._started and now-self._uploaded > 1.4:
                raise ValueError('F429 未确认运动段，请检查固件版本与上传状态')
            msg = self._latest[1] if self._latest else None
            if msg is not None:
                if msg.state in (msg.ERROR, msg.STOPPED):
                    reason = REASONS[msg.error] if 0 < msg.error < len(REASONS) else '执行中断'
                    raise ValueError(msg.detail or f'F429 段 {msg.index} {reason}')
                if msg.count != self._count or msg.index >= msg.count:
                    raise ValueError('F429 返回的运动段编号不合法')
                if now-self._latest[0] > .20:
                    raise ValueError('F429 运动段状态中断')
                if msg.state in (msg.READY,msg.RUNNING,msg.DONE) and not 0 <= msg.ops_age_ms <= 120:
                    raise ValueError("F429 板端 OPS 反馈过期")
                if msg.state == msg.READY and not self._started:
                    self._send(SegmentCommand.START)
                    self._start_sent = now
                    self._last_pulse = now
                    self._started = True
                if msg.state == msg.RUNNING:
                    self._running = True
                if msg.state == msg.DONE:
                    if not self._started or msg.index+1 != msg.count:
                        raise ValueError('F429 提前报告完成')
                    return msg
            if self._started and not self._running and now-self._start_sent > .4:
                raise ValueError('F429 未确认开始执行，已取消运动段')
            # Only a healthy supervisor can feed the MCU. No independent
            # timer may extend the lease after a blocked callback or cancel.
            if now-self._last_pulse >= .020-1e-6:
                self._send(SegmentCommand.PULSE)
                self._last_pulse = now
            return msg

    def cancel(self):
        with self._lock:
            if self._token:
                self._send(SegmentCommand.CANCEL)
                self._token = 0
                self._latest = None
