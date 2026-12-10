"""A single thread owns the port and pipelines DATA frames by bounded windows."""
from collections import deque
from dataclasses import dataclass
from queue import Empty, Queue
from struct import pack, unpack
from threading import Event, Lock, Thread
from time import monotonic

from . import nav_wire as w
from rk import rk_protocol as R


@dataclass(frozen=True, slots=True)
class Transfer:
    elapsed: float
    bytes_sent: int
    frames_sent: int
    retries: int


class LinkError(Exception):
    pass


class Cancelled(LinkError):
    pass


class Exchange:
    """The real serial transaction loop, also used against the host firmware replay."""
    def __init__(self, port, frame_received=lambda op, payload: None, stop_requested=lambda: False):
        self.port = port
        self.parser = w.Parser()
        self.sequence = 0
        self.frame_received = frame_received
        self.stop_requested = stop_requested
        self.bytes_sent = self.frames_sent = self.retries = 0

    def make(self, op, payload):
        self.sequence = (self.sequence + 1) & 65535
        return self.sequence, w.frame(op,self.sequence,payload)

    def write(self, data):
        if self.port.write(data) != len(data):
            raise LinkError("串口写入不完整")
        self.bytes_sent += len(data)

    def read(self):
        data = self.port.read(max(1,min(self.port.in_waiting,4096)))
        for op, seq, payload in self.parser.feed(data):
            if op == w.ACK and len(payload) == 4:
                yield unpack("<HBB",payload)
            else:
                self.frame_received(op,payload)

    def window(self, commands, *, allow_retry=True, stoppable=True):
        pending = {}
        for op,payload in commands:
            seq,frame = self.make(op, payload)
            pending[seq] = (op,frame)
        for attempt in range(2 if allow_retry else 1):
            if stoppable and self.stop_requested():
                raise Cancelled("操作已被停止")
            self.write(b"".join(f for _,f in pending.values()))
            self.frames_sent += len(pending)
            deadline = monotonic()+0.20
            while pending and monotonic()<deadline:
                if stoppable and self.stop_requested():
                    raise Cancelled("操作已被停止")
                for sequence, op, result in self.read():
                    match = pending.get(sequence)
                    if match is None or match[0] != op:
                        continue
                    if result:
                        raise LinkError(w.error_text(result))
                    del pending[sequence]
            if not pending:
                return
            if allow_retry and not attempt:
                self.retries += 1
        raise LinkError("等待控制板确认超时，请确认已烧录同版 S2")

    def upload(self, points, route_id):
        groups = w.encode_route(points, route_id)
        start = monotonic()
        counters = self.bytes_sent, self.frames_sent, self.retries
        for batch in groups:
            self.window(batch)
        return Transfer(monotonic()-start, self.bytes_sent-counters[0],
                        self.frames_sent-counters[1], self.retries-counters[2])

    def _send_frame(self, frame):
        self.write(frame)

    def send_velocity(self, vx, vy, yaw, enabled, estop=False):
        self.sequence = (self.sequence + 1) & 65535
        seq = self.sequence
        frame = R.build_velocity_frame(
            seq, vx, vy, yaw, bool(enabled), bool(estop))
        self._send_frame(frame)

    def send_arm(self, op, axis=0, target_cmm=0, speed=0, accel=0, goal=0):
        self.sequence = (self.sequence + 1) & 65535
        frame = R.arm_cmd_frame(
            self.sequence, op, axis, target_cmm, speed, accel, goal)
        self._send_frame(frame)

    def send_ops(self, command):
        self.sequence = (self.sequence + 1) & 65535
        self._send_frame(R.build_ops_cmd_frame(self.sequence, command))

    def send_service_reset(self):
        self.sequence = (self.sequence + 1) & 65535
        self._send_frame(R.build_frame(
            R.MSG_SERVICE_RESET, self.sequence, b"\x5a\xa5"))


class SerialLink:
    def __init__(self, name):
        self.name = name
        self.events, self.jobs = Queue(), Queue()
        self.stop_requested, self.shutdown, self.emergency = Event(), Event(), Event()
        self._lock = Lock()
        self._latest, self._rpm, self._updated = None, None, 0.0
        self._debug = {
            'chassis': None,
            'arm': {},
            'gripper': None,
            'diag': None,
            'ops_lines': deque(maxlen=80),
            'rx_ms': 0.0,
        }
        self._velocity = (0, 0, 0, False, False)
        self._velocity_until = 0.0
        self._opened = False
        self.thread = Thread(target=self._run,daemon=True,name="nav-serial")
        self.thread.start()

    def submit(self, op, *args):
        self.jobs.put((op,args))

    def stop(self, emergency=False):
        with self._lock:
            if emergency: self.emergency.set()
            self._velocity_until = 0.0
            self._velocity = (0, 0, 0, False, False)
            self.stop_requested.set()

    def close(self):
        with self._lock:
            self.shutdown.set()
            self.stop_requested.set()

    def snapshot(self):
        with self._lock:
            return self._latest, self._rpm, self._updated

    def debug_snapshot(self):
        with self._lock:
            return {
                'chassis': dict(self._debug['chassis'])
                if self._debug['chassis'] else None,
                'arm': {str(k): dict(v)
                        for k, v in self._debug['arm'].items()},
                'gripper': dict(self._debug['gripper'])
                if self._debug['gripper'] else None,
                'diag': dict(self._debug['diag'])
                if self._debug['diag'] else None,
                'ops_lines': list(self._debug['ops_lines']),
                'rx_ms': self._debug['rx_ms'],
            }

    def is_open(self):
        with self._lock:
            return self._opened

    def set_velocity(self, vx, vy, yaw, enabled=True, estop=False,
                     lease_s=0.35):
        command = (int(vx), int(vy), int(yaw), bool(enabled), bool(estop))
        with self._lock:
            self._velocity = command
            self._velocity_until = (
                monotonic() + max(0.08, float(lease_s)) if enabled else 0.0)
        if not enabled or estop:
            self.jobs.put(('velocity_once', command))

    def submit_arm(self, op, axis=0, target_cmm=0, speed=0, accel=0, goal=0):
        self.jobs.put(('arm', (op, axis, target_cmm, speed, accel, goal)))

    def submit_ops(self, command):
        self.jobs.put(('ops', (str(command),)))

    def submit_service_reset(self):
        self.jobs.put(('service_reset', ()))

    def submit_motor_debug(self, wheel, rpm):
        wheel = int(wheel)
        if wheel == -1:
            self.submit_arm(17, 0, int(rpm) * 10)
        else:
            self.submit_arm(16, wheel, int(rpm) * 10)

    def submit_position_scale(self, scale):
        self.submit_arm(18, 0, round(float(scale) * 1000))

    def submit_motor_reinit(self):
        self.submit_arm(15)

    def submit_motor_clear(self):
        self.submit_arm(19)

    def _receive(self, op, payload):
        now = monotonic()
        with self._lock:
            self._debug['rx_ms'] = now
            if op == w.STATUS:
                s = w.status(payload)
                if s:
                    reboot = self._latest is not None and s.uptime < self._latest.uptime
                    self._latest,self._updated = s,monotonic()
                    if reboot:
                        self.events.put(("reboot", None))
            elif op == w.CHASSIS and len(payload) == 95:
                mask = unpack("<H",payload[36:38])[0]
                self._rpm = tuple(v/10 if mask & (1<<i) else None
                                  for i,v in enumerate(unpack("<hhhh",payload[28:36])))
                chassis = R.parse_chassis_status(payload, now)
                if chassis:
                    self._debug['chassis'] = chassis
            elif op == R.MSG_ARM_STATUS:
                arm = R.parse_arm_status(payload, now)
                if arm:
                    self._debug['arm'][str(arm.get('axis', 0))] = arm
            elif op == R.MSG_GRIPPER_STATUS:
                gripper = R.parse_gripper_status(payload, now)
                if gripper:
                    self._debug['gripper'] = gripper
            elif op == R.MSG_DIAG_STATUS:
                diag = R.parse_diag_status(payload, now)
                if diag:
                    self._debug['diag'] = diag
            elif op == R.MSG_OPS_TEXT:
                line = payload.decode('ascii', 'replace').strip()
                if line:
                    self._debug['ops_lines'].append(line)

    def _run(self):
        try:
            import serial
            port = serial.Serial(port=None, baudrate=460800, timeout=0.006, write_timeout=0.18)
            port.dtr = port.rts = False
            port.port = self.name
            port.open()
            try:
                with self._lock:
                    self._opened = True
                self.events.put(("opened", self.name))
                ex = Exchange(port, self._receive, self.stop_requested.is_set)
                next_velocity = 0.0
                while True:
                    if self.stop_requested.is_set() or self.shutdown.is_set():
                        with self._lock:
                            op = w.ESTOP if self.emergency.is_set() else w.STOP
                            self.emergency.clear()
                            self.stop_requested.clear()
                            exiting = self.shutdown.is_set()
                        while True:
                            try: self.jobs.get_nowait()
                            except Empty: break
                        try:
                            ex.window([(op,b"")], allow_retry=True, stoppable=False)
                            self.events.put(("stopped",None))
                        except LinkError as e:
                            self.events.put(("error",str(e)))
                        if exiting and not self.stop_requested.is_set(): break
                        continue
                    now = monotonic()
                    with self._lock:
                        velocity = self._velocity
                        velocity_live = velocity[3] and now < self._velocity_until
                    if velocity_live and now >= next_velocity:
                        ex.send_velocity(*velocity)
                        next_velocity = now + 0.05
                    try:
                        op,args = self.jobs.get_nowait()
                    except Empty:
                        for _ in ex.read(): pass
                        continue
                    try:
                        if op == "upload":
                            self.events.put((op,ex.upload(*args)))
                        elif op == "arm":
                            ex.send_arm(*args)
                        elif op == "ops":
                            ex.send_ops(*args)
                        elif op == "velocity_once":
                            ex.send_velocity(*args)
                        elif op == "service_reset":
                            ex.send_service_reset()
                        else:
                            # A START timeout is ambiguous. Ask for a stop,
                            # never automatically start the same route again.
                            ex.window([(op,args[0])],allow_retry=False)
                            self.events.put((op,None))
                    except LinkError as e:
                        if op == w.START: self.stop_requested.set()
                        self.events.put(("error",str(e)))
            finally:
                with self._lock:
                    self._opened = False
                port.close()
        except Exception as e:
            self.events.put(("error",str(e)))
        finally:
            self.events.put(("closed",None))
