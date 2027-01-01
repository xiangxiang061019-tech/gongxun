"""Single reader and serialized wire writer. No ROS callback on the UART thread."""

from __future__ import annotations
from collections import deque
from dataclasses import dataclass
import os
import threading
import time

from .protocol import ACK, SPEC, Frame, Stream, forward, pack


def bits(names, key="sys_flags"):
    return sum(1 << SPEC[key].index(name) for name in names.split())


class Rejected(RuntimeError):
    def __init__(self, name, code, detail):
        self.code, self.detail = code, detail
        reason = ACK[code] if 0 <= code < len(ACK) else "INVALID_ACK"
        super().__init__(f"{name} {reason} ({detail})")


class TickClock:
    """Unwrap ms and track the lower envelope of serial transit + queue time.

    The packet starts before the last byte by the exact 8N1 wire time.
    Re-estimate from a short trailing window to bound oscillator drift.
    """

    def __init__(self):
        self.samples = deque(maxlen=100)
        self.tick = None
        self.total = 0
        self.received = 0

    def update(self, tick, stamp):
        if self.tick is None or stamp - self.received > 500_000_000:
            self.samples.clear()
            self.total = tick
        elif not forward(tick, self.tick, 32):
            return False
        else:
            self.total += (tick - self.tick) & 0xFFFFFFFF
        self.tick, self.received = tick, stamp
        offset = stamp - round(106 * 10 * 1e9 / SPEC["baud"]) - self.total * 1_000_000
        self.samples.append(offset)
        self.offset = min(self.samples)
        return True

    def aligned_ns(self, tick):
        if self.tick is None:
            raise RuntimeError("无时钟基准")
        delta = ((tick - self.tick + 2**31) & 0xFFFFFFFF) - 2**31
        return self.offset + (self.total + delta) * 1_000_000

    def tick_at(self, exposure_ns):
        if (
            type(exposure_ns) != int
            or len(self.samples) < 3
            or abs(exposure_ns - self.received) > 200_000_000
        ):
            raise RuntimeError("曝光时间与底盘时钟不同步")
        return round((exposure_ns - self.offset) / 1_000_000) & 0xFFFFFFFF


@dataclass
class Ticket:
    packet: Frame
    answer: dict | None = None
    error: str = ""


class Link:
    """Only one owner may open ttyS7. Flight and response share a condition."""

    def __init__(self, device="/dev/ttyS7", *, writer=None):
        self.device = device
        self.writer = writer
        self.port = None
        self.halt = threading.Event()
        self.cv = threading.Condition()
        self.tx = threading.RLock()
        self.pending = {}
        self.seq = int.from_bytes(os.urandom(2), "little")
        self.stream = Stream()
        self.state = self.diag = None
        self.clock = TickClock()
        self.history = deque(maxlen=200)
        self.events = deque(maxlen=16)
        self.pd1 = None
        self.long_pressed = False
        self.session = 0
        self.error = ""
        self.unmatched = 0
        self.thread = None
        self.interrupt = 0

    def open(self):
        if self.thread:
            raise RuntimeError("串口已启动")
        self.thread = threading.Thread(target=self._run, daemon=True, name="r1-uart")
        self.thread.start()
        return self

    def _run(self):
        import serial

        while not self.halt.is_set():
            try:
                with serial.Serial(
                    self.device, SPEC["baud"], timeout=0.08, write_timeout=0.15, exclusive=True
                ) as port:
                    port.reset_input_buffer()
                    # Old request cache expires before a process restart may
                    # transmit a new command with an unrelated sequence base.
                    with self.tx:
                        self.port = port
                        self.stream = Stream()
                        self.ready_ns = time.monotonic_ns() + 610_000_000
                    while not self.halt.is_set():
                        first = port.read(1)
                        if first:
                            self.receive(first + port.read(port.in_waiting))
            except (OSError, serial.SerialException) as exc:
                self.error = str(exc)
            finally:
                with self.tx:
                    self.port = None
                with self.cv:
                    self._disconnect()
            self.halt.wait(0.5)

    def _disconnect(self):
        self.state = self.diag = None
        self.history.clear()
        self.events.clear()
        self.session += 1
        self.pd1 = None
        self.long_pressed = False
        self.clock = TickClock()
        for t in self.pending.values():
            t.error = "串口已断开或控制器时钟重启"
        self.cv.notify_all()

    def close(self):
        self.halt.set()
        if self.thread:
            self.thread.join(1.0)

    def receive(self, data, stamp=None):
        ns = time.monotonic_ns() if stamp is None else stamp
        frames = self.stream.feed(data, ns)
        # If several frames were buffered, account for later wire bytes.
        rest = sum(len(f.payload) + 10 for f in frames)
        for f in frames:
            rest -= len(f.payload) + 10
            now = ns - round(rest * 10 * 1e9 / SPEC["baud"])
            fields = f.fields()
            with self.cv:
                if f.name == "CMD_ACK":
                    t = self.pending.get(fields["req_seq"])
                    if t and t.packet.kind == fields["req_type"] and not t.answer:
                        t.answer = dict(fields, received_ns=now)
                    else:
                        self.unmatched += 1
                elif f.name == "ROBOT_STATE":
                    if fields["proto_schema"] != SPEC["schema"]:
                        self.error = "底盘状态协议不符"
                        continue
                    # After a feedback gap no pre-reset origin, button or
                    # diagnostic may be re-used. Normal tick wrap is continuous.
                    if self.clock.tick is not None and now - self.clock.received > 500_000_000:
                        self._disconnect()
                    if not self.clock.update(fields["tick_ms"], now):
                        continue
                    self.state = dict(fields, received_ns=now, seq=f.seq)
                    self.history.append(self.state)
                    self.error = ""
                    seq = fields["pd1_seq"]
                    held = bool(fields["sys_flags"] & bits("PD1_LONG"))
                    if self.pd1 is not None:
                        if held and not self.long_pressed:
                            self.events.append(("PD1_LONG", seq, now))
                        elif (
                            not held
                            and fields["sys_flags"] & bits("PD1_SHORT")
                            and forward(seq, self.pd1, 8)
                        ):
                            self.events.append(("PD1_SHORT", seq, now))
                    self.pd1 = seq
                    self.long_pressed = held
                elif f.name == "DIAG_SNAPSHOT":
                    if (
                        self.diag
                        and now - self.diag["received_ns"] < 1_200_000_000
                        and not forward(fields["uptime_ms"], self.diag["uptime_ms"], 32)
                    ):
                        continue
                    self.diag = dict(fields, received_ns=now, seq=f.seq)
                else:
                    continue
                self.cv.notify_all()

    @property
    def ready(self):
        return self.writer is not None or (self.port and time.monotonic_ns() >= self.ready_ns)

    def _write(self, frame):
        data = frame.encode()
        urgent = (
            frame.name == "ARM_CMD"
            and frame.payload[0] == 4
            or frame.name == "SYS_CTRL"
            and frame.payload[0] == 1
            or frame.name == "TRAJ_CTRL"
            and frame.payload[0] == 3
        )
        if self.writer:
            self.writer(data)
        elif self.port is None or (not urgent and not self.ready):
            raise ConnectionError("等待串口就绪")
        elif self.port.write(data) != len(data):
            raise ConnectionError("串口未完成写入")

    def _ticket(self, name, payload, wait):
        with self.cv:
            self.seq = (self.seq + 1) & 65535
            if self.seq in self.pending:
                raise RuntimeError("序号仍在使用")
            t = Ticket(Frame(name, self.seq, payload))
            if wait:
                self.pending[self.seq] = t
            return t

    def send(self, name, payload):
        """One wire submission. STOP never waits behind an ACK or a retry."""
        with self.tx:
            if (
                name == "ARM_CMD"
                and payload[0] == 4
                or name == "SYS_CTRL"
                and payload[0] == 1
                or name == "TRAJ_CTRL"
                and payload[0] == 3
            ):
                self.interrupt += 1
            t = self._ticket(name, payload, False)
            self._write(t.packet)
            return t.packet.seq

    def upload(self, parts, cancel, *, window=2):
        """Ordered two-frame pipeline, bounded by the 256-byte UART4 ring.

        Two 98-byte SEGs and a heartbeat fit together. A lost ACK can
        only repeat its own ticket, well within the MCU transaction cache.
        A lost SEG or a bad CRC fails closed before START. Never pipeline
        START, ZERO, config writes or any other motion commands.
        """
        if not (
            3 <= len(parts) <= 26
            and parts[0][0] == "TRAJ_BEGIN"
            and parts[-1][0] == "TRAJ_COMMIT"
            and all(name == "TRAJ_SEG" for name, _ in parts[1:-1])
            and window in (1, 2)
        ):
            raise ValueError("轨迹事务顺序无效")
        generation = self.interrupt
        queue = deque()
        next_index = 0

        def guard():
            if cancel.is_set() or self.interrupt != generation:
                raise InterruptedError("轨迹上传已中断")

        try:
            while queue or next_index < len(parts):
                guard()
                while len(queue) < window and next_index < len(parts):
                    with self.tx:
                        guard()
                        name, payload = parts[next_index]
                        t = self._ticket(name, payload, True)
                        queue.append(t)
                        self._write(t.packet)
                    next_index += 1
                t = queue[0]
                with self.cv:
                    self.cv.wait_for(lambda: t.answer or t.error or cancel.is_set(), 0.040)
                guard()
                if not t.answer and not t.error:
                    with self.tx:
                        guard()
                        if not t.answer and not t.error:
                            self._write(t.packet)
                    with self.cv:
                        self.cv.wait_for(lambda: t.answer or t.error or cancel.is_set(), 0.040)
                guard()
                if t.error:
                    raise ConnectionError(t.error)
                if not t.answer:
                    raise TimeoutError(f"{t.packet.name} 未收到匹配确认")
                if t.answer["code"]:
                    raise Rejected(t.packet.name, t.answer["code"], t.answer["detail"])
                with self.cv:
                    self.pending.pop(queue.popleft().packet.seq, None)
        finally:
            with self.cv:
                for t in queue:
                    self.pending.pop(t.packet.seq, None)

    def request(self, name, payload, *, timeout=0.12, attempts=2, receipt=False, cancel=None):
        if name == "CHASSIS_MANUAL" or (name == "TRAJ_CTRL" and payload[0] == 2):
            self.send(name, payload)
            return 0
        if timeout <= 0 or attempts < 1:
            raise TimeoutError(f"{name} 无剩余预算")
        t = None
        writes = 0
        deadline = time.monotonic() + timeout
        try:
            for attempt in range(attempts):
                with self.tx:
                    # A stop can acquire tx after the caller inspected its
                    # state but before the first ticket exists. Do not send
                    # a post-stop START, arm command, or retransmission.
                    if cancel is not None and cancel.is_set():
                        raise InterruptedError("动作已取消")
                    if t is None:
                        generation = self.interrupt
                        t = self._ticket(name, payload, True)
                    if self.interrupt != generation:
                        raise InterruptedError("控制已中断")
                    if not t.answer and not t.error:
                        self._write(t.packet)
                        writes += 1
                with self.cv:
                    self.cv.wait_for(
                        lambda: t.answer or t.error,
                        max(0.0, deadline - time.monotonic()) / (attempts - attempt),
                    )
                    if t.error:
                        raise ConnectionError(t.error)
                    if t.answer:
                        if t.answer["code"]:
                            raise Rejected(name, t.answer["code"], t.answer["detail"])
                        return dict(t.answer, retried=writes > 1) if receipt else t.answer["detail"]
                if time.monotonic() >= deadline:
                    break
            raise TimeoutError(f"{name} 未收到匹配的确认")
        finally:
            if t:
                with self.cv:
                    self.pending.pop(t.packet.seq, None)

    def wait(self, predicate, timeout, *, diag=False, after=0, cancel=None):
        deadline = time.monotonic() + timeout
        with self.cv:
            while True:
                if cancel and cancel.is_set():
                    raise InterruptedError("已取消")
                data = self.diag if diag else self.state
                if data and data["received_ns"] > after and predicate(data):
                    return data
                remain = deadline - time.monotonic()
                if remain <= 0:
                    raise TimeoutError("诊断回读超时" if diag else "等待状态超时")
                self.cv.wait(min(remain, 0.05) if cancel else remain)

    def fresh(self, *, diag=False, max_age=None):
        d = self.diag if diag else self.state
        limit = max_age if max_age is not None else (1.2 if diag else 0.20)
        if not d or not 0 <= time.monotonic_ns() - d["received_ns"] <= limit * 1e9:
            raise ConnectionError("诊断过期" if diag else "底盘状态过期")
        return d

    def stop_arm(self):
        return self.send("ARM_CMD", pack("ARM_CMD", cmd=4))

    def emergency(self):
        try:
            self.send("SYS_CTRL", pack("SYS_CTRL", cmd=1))
        finally:
            self.send("ARM_CMD", pack("ARM_CMD", cmd=4, axis_or_param=255))
