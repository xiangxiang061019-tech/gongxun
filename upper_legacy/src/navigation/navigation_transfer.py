"""Nonblocking, acknowledged A5/5A route upload. No GUI or port ownership."""
import copy
import struct
import time

from reference_planner.export import build_route_document
from reference_planner.route_transfer import encode_route_frames
from reference_planner.serial_protocol import Frame
from rk.rk_protocol import build_frame, build_velocity_frame

BEGIN, POINT, COMMIT = 0x10, 0x11, 0x12
ACK, NACK = 0x16, 0x17
LOCAL_CHUNK = 0x18


class RouteUploader:
    def __init__(self, send, timeout_s=1.0, gap_s=0.02):
        self.send = send
        self.timeout_s = timeout_s
        self.gap_s = gap_s
        self.cancel()

    def cancel(self):
        self.state = "idle"
        self.error = ""
        self.route_id = None
        self.operations = []
        self.index = 0
        self.pending = None
        self.deadline = 0.0
        self.next_send = 0.0

    def start(self, payloads, route_id, now, trajectories=None):
        self.cancel()
        if not 1 <= len(payloads) <= 64 or any(len(p) != 20 for p in payloads):
            raise ValueError("路线必须包含1到64个完整航点")
        self.route_id = int(route_id) & 0xFFFF
        trajectories = trajectories or [None]*len(payloads)
        if len(trajectories)!=len(payloads):
            raise ValueError("Local trajectory count mismatch")
        for point,samples in zip(payloads,trajectories):
            if bool(point[16]&0x10) != bool(samples):
                raise ValueError("Local trajectory flag mismatch")
            if samples and (len(samples)!=8 or any(len(s)!=28 for s in samples)):
                raise ValueError("Each local trajectory requires eight 28-byte samples")
        checksum = (sum(sum(p) for p in payloads) +
                    sum(sum(sum(s) for s in samples) for samples in trajectories if samples)) & 0xFFFF
        self.operations = [(BEGIN, bytes([1]) + self.route_id.to_bytes(2,"little")
                            + bytes([len(payloads)]))]
        for i,(point,samples) in enumerate(zip(payloads,trajectories)):
            self.operations.append((POINT,bytes(point)))
            if samples:
                for offset in range(0,8,3):
                    part=samples[offset:offset+3]
                    self.operations.append((LOCAL_CHUNK,bytes((i,offset,len(part)))+b"".join(part)))
        self.operations += [(COMMIT, checksum.to_bytes(2,"little"))]
        self.state = "uploading"
        self.next_send = now
        self.poll(now)

    def fail(self, message):
        self.state = "error"
        self.error = message
        self.pending = None

    def poll(self, now):
        if self.state != "uploading":
            return
        if self.pending is not None:
            if now >= self.deadline:
                self.fail("等待0x%02X应答超时，请重新上传" % self.pending)
            return
        if now < self.next_send:
            return
        op, payload = self.operations[self.index]
        self.pending = op
        self.deadline = now + self.timeout_s
        if not self.send(op, payload):
            self.fail("串口发送失败，路线未提交")

    def acknowledge(self, frame_type, payload, now):
        if (self.state != "uploading" or self.pending is None or len(payload) < 2
                or frame_type not in (ACK,NACK) or payload[0] != self.pending):
            return False
        if frame_type == NACK or payload[1] != 0:
            self.fail("0x%02X被拒绝，错误码%d" % (payload[0],payload[1]))
            return True
        self.index += 1
        self.pending = None
        self.next_send = now + self.gap_s
        if self.index == len(self.operations):
            self.state = "ready"
        return True


def frame_bytes(sequence,operation,payload=b''):
    return build_frame(0x29, sequence, bytes((operation,)) + payload)



class SharedReferenceTransport:
    """Same native reference operations, wrapped by the existing A5/5A link."""
    def __init__(self,host,callback):
        self.host=host;self.callback=callback
        self.operations=[];self.index=0;self.pending=None;self.deadline=0
        self.committed_id=None;self.route_id=None;self.error='';self.calibrated=False
        self.last_status=None;self.active=False;self.requested=None
    @property
    def connected(self):
        return self.host.rk.connected
    def _send(self,op,payload=b''):
        if not self.connected:raise RuntimeError('请先连接底盘串口')
        self.host.rk.send(frame_bytes, op, payload)
    def _check_idle(self):
        if self.pending is not None:raise RuntimeError('请等待当前传输完成')
    def _release_controls(self):
        owned=getattr(self.host,'route_mode',False)
        self.host.route_mode=False
        if owned:self.host.zero_all()
    def invalidate(self):
        self.pending=None;self.operations=[];self.committed_id=None
        self.calibrated=False;self.active=False;self._release_controls()
    def _start_transaction(self,operations):
        self._check_idle()
        self.operations=list(operations);self.index=0;self.error=''
        try:self._next()
        except (RuntimeError,OSError):
            self.pending=None;self.operations=[];self.committed_id=None
            self._release_controls()
            raise
    def _next(self):
        if self.index>=len(self.operations):self.pending=None;return
        self.pending=self.operations[self.index][0];self.deadline=time.monotonic()+1.5
        self._send(*self.operations[self.index])
    def poll(self):
        if self.pending is not None and time.monotonic()>self.deadline:
            command=self.pending
            self.error='等待参考协议0x%02X确认超时'%command
            self.pending=None;self.operations=[];self.committed_id=None
            if command==0x20:self.calibrated=False
            if command in (0x33,0x34):
                self.active=False;self._release_controls()
                # START may have arrived even when its ACK was lost.
                try:
                    self._send(0x34,int(self.route_id or 0).to_bytes(2,'little'))
                    self._send_disabled_zero()
                except (RuntimeError,OSError):pass
            self.callback(Frame(0x37,bytes((command,9))+int(self.route_id or 0).to_bytes(2,'little')))
        return []
    def receive(self,op,payload):
        if op==0x38 and len(payload)>=20:
            self.last_status=bytes(payload);self.active=payload[0]==1
            if not payload[19]:
                self.calibrated=False;self.committed_id=None
            if not self.active and self.pending!=0x33:self._release_controls()
        if op in (0x36,0x37) and len(payload)>=4:
            command,code=payload[:2];rid=int.from_bytes(payload[2:4],'little')
            matching=(command==0x20 or rid==self.route_id)
            if self.pending==command and matching:
                self.pending=None
                if code or op==0x37:
                    self.error='参考操作0x%02X被拒绝，错误码%d'%(command,code)
                    self.operations=[];self.committed_id=None
                    if command==0x20:self.calibrated=False
                    if command in (0x33,0x34):self.active=False;self._release_controls()
                else:
                    if command==0x20:self.calibrated=True
                    if command==0x32:self.committed_id=rid
                    if command==0x33:self.active=True
                    if command==0x34:self.active=False
                    self.index+=1;self._next()
        self.callback(Frame(op,bytes(payload)))
    def calibrate(self,x,y,yaw,zone):
        self._check_idle()
        self.calibrated=False;self.committed_id=None
        self._start_transaction([(0x20,struct.pack('<iiiB',round(x),round(y),round(yaw*1000),zone))])
    def send_route(self,source,*,route_id):
        self._check_idle()
        if not 1<=route_id<=65535:raise ValueError('路线ID必须为1到65535')
        if not self.calibrated:raise RuntimeError('请先在所选启停区标定起点')
        if self.active:raise RuntimeError('请先停止当前路线')
        document=copy.deepcopy(source if isinstance(source,dict) else build_route_document(source))
        self.route_id=route_id;self.committed_id=None
        for p in document['waypoints']:
            # The reference geometry/flags stay intact. The slower car needs
            # a longer deadline, while real stop points use a tighter window.
            p['timeout_ms']=120000
            if 'STOP_ACTION' in p['flags']:p['acceptance_mm']=4
        frames=encode_route_frames(document,route_id=route_id,waypoints_per_chunk=3)
        self._start_transaction([(f.message_type,f.payload) for f in frames])
    def send_route_start(self,route_id):
        self._check_idle()
        if self.active:raise RuntimeError('路线已在执行')
        if getattr(self.host,'distance_running',False):raise RuntimeError('请先停止当前距离运动')
        if not self.calibrated:raise RuntimeError('起点标定已失效')
        if self.committed_id!=route_id:raise RuntimeError('路线尚未获得匹配的COMMIT确认')
        self.route_id=route_id
        status=self.host.last_status or {}
        if getattr(self.host,'estop_state',False):raise RuntimeError('急停尚未解除')
        if (status.get('ops_flags',0)&3)!=3 or time.monotonic()-self.host.last_rx_time>.5:
            raise RuntimeError('OPS定位未就绪或状态已过期')
        self.host.wp_running=False
        if hasattr(self.host,'pressed_keys'):self.host.pressed_keys.clear()
        if hasattr(self.host,'teleop_var'):self.host.teleop_var.set(False)
        self.host.zero_all();self.host.active=True;self.host.enable_var.set(True);self.host.route_mode=True
        # Enabled zero heartbeat is accepted through the existing port owner.
        self.host.rk.send(build_velocity_frame, 0, 0, 0, True, False)
        self._start_transaction([(0x33,int(route_id).to_bytes(2,'little'))])
    def _send_disabled_zero(self):
        self.host.enable_var.set(False)
        self.host.rk.send(build_velocity_frame, 0, 0, 0, False, getattr(self.host, 'estop_state', False))
    def send_route_cancel(self,route_id):
        self.pending=None;self.operations=[];self.active=False;self.committed_id=None
        self._release_controls()
        try:self._start_transaction([(0x34,int(route_id).to_bytes(2,'little'))])
        finally:
            if self.connected:self._send_disabled_zero()
    def request_route_status(self,route_id=0):
        if self.pending is None:self._send(0x35,int(route_id).to_bytes(2,'little'))
    def send_pose_base(self,*args):
        # The inherited send button cannot silently reset localization after
        # the car has moved. Calibration has its own explicit, confirmed step.
        if not self.calibrated:raise RuntimeError('请先标定起点')
    def close(self):
        self.pending=None;self.operations=[]


