"""PC planner and uploader -> production C parser/tracker, no real serial port."""
import ctypes as C
import json
from math import cos, hypot, radians, sin
from pathlib import Path
from struct import pack
import sys
from time import monotonic, sleep

ROOT=Path(__file__).resolve().parents[2]
UPPER=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else ROOT/'upper'
sys.path.insert(0,str(UPPER/'src'))
from nav.nav_map import HALF, SIZE, Field, Pose, rectangle_separation, wrap
from nav.nav_mission import QR_EXAMPLE, plan_competition
from nav.nav_plan import Node, plan
from nav.nav_serial import Exchange, LinkError
from nav import nav_wire as w

RATES=460800


class Output(C.Structure):
    _fields_=[(s,C.c_float) for s in ('forward','left','yaw')]


class Snapshot(C.Structure):
    _fields_=[('x',C.c_float),('y',C.c_float),('yaw',C.c_float),('id',C.c_uint16),('count',C.c_uint16),
              ('index',C.c_uint16),('state',C.c_uint8),('error',C.c_uint8),('calibrated',C.c_uint8),
              ('pose_valid',C.c_uint8),('at_stop',C.c_uint8)]


class Board:
    def __init__(self, library):
        self.lib=C.CDLL(str(library))
        for method,typ in {
            'init':[], 'rx':[C.c_char_p,C.c_uint16,C.c_uint8], 'old_dma_event':[], 'poll':[],
            'service':[C.c_uint32,C.c_uint8,C.c_uint8,C.POINTER(Output)],
            'pose':[C.c_float,C.c_float,C.c_float,C.c_uint32,C.c_uint32,C.c_uint32],
            'snapshot':[C.POINTER(Snapshot)], 'tx':[C.c_void_p,C.c_uint16], 'uart_error':[],
            'stops':[], 'manual':[], 'bad_frames':[],
        }.items():
            f=getattr(self.lib,'test_board_'+method)
            f.argtypes=typ
            f.restype={'tx':C.c_uint16,'stops':C.c_uint32,'manual':C.c_int32,
                       'bad_frames':C.c_uint32}.get(method)
            setattr(self,'_'+method,f)
        self.reset()

    def reset(self):
        self.ms=1000
        self._init()
        self.sample()

    def sample(self, x=0, y=0, yaw=0, generation=7, stamp=None):
        self._pose(x,y,yaw,generation,self.ms if stamp is None else stamp,self.ms)

    def cycle(self, stationary=True, allowed=True):
        out=Output()
        self._service(self.ms,stationary,allowed,C.byref(out))
        return out

    def snapshot(self):
        snapshot=Snapshot()
        self._snapshot(C.byref(snapshot))
        return snapshot

    def raw(self, data):
        for i in range(0,len(data),107):
            segment=data[i:i+107]
            self._rx(segment,len(segment),i+len(segment)==len(data))
            self._poll()
        # A stale callback with a different reported Size must not copy bytes again.
        self._old_dma_event()
        self._poll()

    def tx(self):
        buf=C.create_string_buffer(8192)
        return buf.raw[:0] if not (n:=self._tx(buf,8192)) else buf.raw[:n]


class TimedWire:
    """Model 8N1 wire time, a 20 ms ChassisTask tick and USB latency.

    This runs the real C ingress and ACK generation, not fake successful ACKs.
    It does not model Windows drivers, RTOS jitter or physical motor response.
    """
    def __init__(self,board,delay=0.008,drop_first_data_ack=False):
        self.board=board
        self.delay=delay
        self.drop=drop_first_data_ack
        self.buffer=bytearray()
        self.start=monotonic()
        self.boot=board.ms

    def write(self,b):
        sleep(len(b)*10/RATES+self.delay)
        self.board.ms=self.boot+int((monotonic()-self.start)*1000)
        self.board.sample()
        self.board.raw(b)
        wait=(20-self.board.ms%20)%20
        if wait: sleep(wait/1000)
        self.board.ms+=wait
        self.board.cycle()
        data=self.board.tx()
        if self.drop and b[3]==w.DATA and data:
            self.drop=False
            data=data[14:]
        sleep(len(data)*10/RATES+self.delay)
        self.buffer.extend(data)
        return len(b)

    @property
    def in_waiting(self): return len(self.buffer)

    def read(self,n):
        if not self.buffer: sleep(0.003)
        result=bytes(self.buffer[:n]); del self.buffer[:n]; return result


def immediate(board, op, payload=b'',seq=1,stationary=True,allowed=True):
    board.raw(w.frame(op,seq,payload)); board.cycle(stationary,allowed)
    frames=w.Parser().feed(board.tx())
    assert len(frames)==1 and frames[0][0]==w.ACK,(op,frames)
    assert frames[0][2][:3]==pack('<HB',seq,op),frames
    return frames[0][2][3]


def setup(board, start, points, id=19):
    board.reset()
    assert immediate(board,w.ALIGN,pack('<HHi',round(start.x),round(start.y),round(start.yaw*1000)))==0
    for group in w.encode_route(points,id):
        board.raw(b''.join(w.frame(op,k+2,p) for k,(op,p) in enumerate(group)))
        board.cycle()
        replies=w.Parser().feed(board.tx())
        assert len(replies)==len(group) and all(r[2][3]==0 for r in replies),replies
    assert board.snapshot().state==w.READY
    return id


def replay(board, field, route, zone, station_indices=()):
    start=field.start(zone)
    id=setup(board,start,route.points)
    assert immediate(board,w.START,pack('<H',id))==0
    x,y,yaw=start.x,start.y,start.yaw
    forward=left=omega=0.0
    last_command=Output(0,0,0)
    last_send=board.ms-60
    dt=0.02
    max_gap=0.0
    confirmed_stops = []
    for i in range(45000):
        a=radians(yaw)
        ca,sa=cos(a),sin(a)
        # The blue start can be flush with the field edge. Allow 5 mm for
        # fixed-step integration and heading quantization, not a route margin.
        assert min(x,y,SIZE-x,SIZE-y) + 5.000 >= HALF*(abs(ca)+abs(sa)), (field.rotation,zone,i,x,y,yaw)
        assert all(rectangle_separation(x,y,ca,sa,b) >= 0 for b in field.boxes), (field.rotation,zone,i,x,y,yaw)
        board.ms+=20
        # OPS_COORD_USE_DISPLAY=0. Supply the raw field X/Y displacement.
        board.sample(x-start.x,y-start.y,wrap(yaw-start.yaw))
        stopped=max(abs(forward),abs(left),abs(omega))<0.35
        request=board.cycle(stationary=stopped)
        s=board.snapshot()
        if s.at_stop and s.index in station_indices and s.index not in confirmed_stops:
            confirmed_stops.append(s.index)
        if s.state!=w.RUNNING:
            assert s.state==w.DONE,(zone,field.rotation,s.state,s.error,s.index,
                                   (x,y,yaw),route.points[max(0,s.index-1):s.index+1])
            assert hypot(x-route.points[-1].pose.x,y-route.points[-1].pose.y)<5.0
            assert tuple(confirmed_stops) == station_indices
            return i, max_gap
        if (not (request.forward or request.left or request.yaw) or board.ms-last_send>=60):
            last_command=request;last_send=board.ms
        forward+=0.40*(last_command.forward*0.91-forward)
        # The wire field named left is chassis vy (+right) on this board.
        # NAV_LATERAL_COMMAND_SIGN=-1, NAV_YAW_COMMAND_SIGN=+1.
        left+=0.40*(-last_command.left*0.77-left)
        omega+=0.40*(last_command.yaw*0.90-omega)
        # Field yaw 0 faces +Y; left is +90. Forward=(-sin, cos),
        # left=(-cos, -sin).
        x+=dt*(-sa*forward-ca*left)
        y+=dt*(ca*forward-sa*left)
        yaw=wrap(yaw+dt*omega)
        dst=min(s.index,len(route.points)-1)
        max_gap=max(max_gap,hypot(x-route.points[dst].pose.x,y-route.points[dst].pose.y))
    raise AssertionError('trajectory replay did not finish')


def check_align_and_stop(board, start, route):
    align = pack('<HHi', round(start.x), round(start.y), round(start.yaw*1000))
    route_id = setup(board, start, route.points)
    start_cmd = pack('<H', route_id)
    assert immediate(board, w.ALIGN, align, stationary=False) == 2
    assert board.snapshot().state == w.READY
    assert immediate(board, w.START, start_cmd, allowed=False) == 10
    assert board.snapshot().state == w.READY
    assert immediate(board, w.START, start_cmd) == 0
    assert immediate(board, w.ALIGN, align) == 2
    assert board.snapshot().state == w.RUNNING

    board.raw(w.frame(w.STOP, 30))
    assert board._stops() == 1
    stopped = board.cycle()
    assert (stopped.forward, stopped.left, stopped.yaw) == (0, 0, 0)
    assert board.snapshot().state == w.STOPPED
    assert w.Parser().feed(board.tx())[0][2] == pack('<HBB', 30, w.STOP, 0)
    assert immediate(board, w.START, start_cmd) == 10

    route_id = setup(board, start, route.points)
    board.sample(100, -200, -90)
    assert immediate(board, w.ALIGN, align) == 0
    s = board.snapshot()
    assert s.state == w.IDLE and s.id == s.count == 0 and s.calibrated and s.pose_valid
    assert immediate(board, w.START, pack('<H', route_id)) != 0
    # A -10 mm display-X change maps directly to field -X; the yaw zero
    # offset does not rotate the position frame.
    board.sample(90, -200, -90)
    s = board.snapshot()
    assert hypot(s.x-start.x+10, s.y-start.y) < 0.01 and abs(s.yaw-start.yaw) < 0.01


def check_competition(board):
    layout = Field(quarter_turns=3)
    nominal = plan_competition(layout, 2, task_code=QR_EXAMPLE)
    assert plan_competition(layout, 2).route.points == nominal.route.points
    assert "黑色放2号环 → 红色放3号环 → 浅蓝放1号环" in nominal.checkpoints[5].instructions
    assert "黑色 2号环 → 红色 1号环 → 浅蓝 3号环" in nominal.checkpoints[6].instructions
    for invalid in ("156+123", "156+123+512+231", "156+122+516+231"):
        try:
            plan_competition(layout, 2, task_code=invalid)
        except ValueError:
            pass
        else:
            raise AssertionError(f'invalid QR accepted: {invalid}')
    try:
        plan_competition(Field([(7, 24)], 3), 2)
    except ValueError as error:
        assert '扫描任务码' in str(error)
    else:
        raise AssertionError('obstructed QR dock accepted')

    cases = ((0, 1, ()), (0, 2, ()), (3, 2, ()), (3, 2, ((23, 23),)), (0, 2, ((7, 7),)))
    measurements = []
    for rotation, zone, obstacles in cases:
        field = Field(obstacles, rotation)
        started = monotonic()
        mission = plan_competition(field, zone, task_code=QR_EXAMPLE)
        planning = monotonic() - started
        route = mission.route
        order = ('二维码区前', '原料区前', '粗加工区前', '暂存区前', '原料区前', '粗加工区前', '暂存区前')
        expected_xy = [field.destinations[key] for key in order]
        start = field.start(zone)
        expected_xy.append((start.x, start.y))
        assert [(p.pose.x,p.pose.y) for p in mission.checkpoints] == expected_xy
        assert mission.checkpoints[-1].pose == start
        station_indices = []
        for checkpoint in mission.checkpoints:
            first = station_indices[-1]+1 if station_indices else 1
            station_indices.append(next(i for i in range(first, len(route.points))
                if route.points[i].stop and route.points[i].pose.x == checkpoint.pose.x
                and route.points[i].pose.y == checkpoint.pose.y
                and abs(wrap(route.points[i].pose.yaw-checkpoint.pose.yaw)) < 0.01))
        assert station_indices[-1] == len(route.points)-1
        if obstacles == ((23, 23),):
            assert any(not field.sweep(a.pose,b.pose) for a,b in zip(nominal.route.points,nominal.route.points[1:]))
        # Before reaching the QR station, the bend must change position and
        # heading together, without the old stop-and-pivot sequence at the dock.
        qr_x, qr_y = expected_xy[0]
        first_at_qr = next(i for i, node in enumerate(route.points)
                           if (node.pose.x, node.pose.y) == (qr_x, qr_y))
        departure = route.points[:first_at_qr+1]
        rounded_exit = any(not a.stop and not b.stop and
                           hypot(b.pose.x-a.pose.x, b.pose.y-a.pose.y) > 0 and
                           abs(wrap(b.pose.yaw-a.pose.yaw)) > 0.5
                           for a, b in zip(departure, departure[1:]))
        if obstacles != ((7, 7),):
            qr_heading = mission.checkpoints[0].pose.yaw
            requires_spot_turn = (
                field.rotation % 2 == 1 and
                abs(wrap(qr_heading - start.yaw)) > 170)
            assert rounded_exit and (
                requires_spot_turn or
                not any(node.stop for node in departure[1:-1]))
        else:
            assert not rounded_exit  # The obstacle blocks the dock curve but leaves a detour.
        board.reset()
        tx = Exchange(TimedWire(board)).upload(route.points, zone)
        assert tx.elapsed < 1.0 and board.snapshot().state == w.READY
        assert board.snapshot().count == len(route.points)
        steps, _ = replay(board, field, route, zone, tuple(station_indices))
        measurements.append(dict(zone=zone, map_rotation_deg=rotation*90, obstacles=obstacles,
            checkpoints=len(mission.checkpoints), points=len(route.points), rounded=route.rounded,
            rounded_exit=rounded_exit,
            distance_m=round(route.distance/1000, 3), plan_s=round(planning, 4),
            elapsed_s=round(tx.elapsed, 4), simulation_s=round(steps*.02, 1)))
        print(f'competition zone {zone}, map {rotation*90}deg, obstacles {obstacles}: {len(route.points)} points, '
              f'{planning:.3f}s plan, {tx.elapsed:.3f}s upload; all 8 stops reached in OPS replay')
    return measurements


def main():
    library=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/'02Lower/tests/_build/nav_board.dll'
    board=Board(library.resolve())
    board.lib.test_board_tx_regression.restype = None
    board.lib.test_board_tx_regression()
    board.reset()
    print('PASS UART4 TX DMA ACK priority, stable in-flight data, timeout and abort failure')
    field=Field()
    start=field.start(2)
    center=field.destinations['十字中心']
    simple=plan(field,start,[center])
    assert field.fits(Pose(1200,750,90)) and not field.fits(Pose(1200,750,45))
    assert not field.sweep(start,Pose(start.x,start.y,90))

    # Field yaw 0 faces +Y. Chassis vy is positive to the right.
    # The legacy structure kept the old field name, see output_world().
    for target, axis, sign in (((250,150), 'left', 1), ((150,250), 'forward', 1)):
        points=[Node(Pose(150,150,0),0,True), Node(Pose(210,150,0),55,False),
                Node(Pose(target[0],target[1],0),5,True)]
        if target[1] != 150:
            points=[Node(Pose(150,150,0),0,True), Node(Pose(150,210,0),55,False),
                    Node(Pose(150,target[1],0),5,True)]
        board.reset(); route_id=setup(board,start,points)
        assert immediate(board,w.START,pack('<H',route_id))==0
        value=0.0
        for _ in range(10):
            value=getattr(board.cycle(),axis)
        assert sign*value > 10 and abs(getattr(board.cycle(),'left' if axis=='forward' else 'forward')) < 1

    obstruction=(23,23)
    detour=plan(Field([obstruction]),start,[field.destinations['暂存区前']])
    assert all(Field([obstruction]).sweep(a.pose,b.pose) for a,b in zip(detour.points,detour.points[1:]))
    assert field.occupied==frozenset() and plan(Field(),start,[center]).points==simple.points
    try: plan(Field([(3,3)]),start,[center])
    except ValueError: pass
    else: raise AssertionError('blocked start accepted')
    measurements=[]
    for rotation,zone in ((0,1),(0,2),(3,2)):
        f=Field(quarter_turns=rotation);p=f.start(zone)
        goals=[f.destinations[key] for key in ('十字中心','二维码区前','粗加工区前','暂存区前','原料区前')]
        route=plan(f,p,[*goals,(p.x,p.y,0)])
        assert route.rounded>0 and route.optimized>0
        board.reset()
        tx=Exchange(TimedWire(board)).upload(route.points,zone)
        assert tx.elapsed<1.0,tx
        assert board.snapshot().state==w.READY and board.snapshot().count==len(route.points)
        steps,gap=replay(board,f,route,zone)
        measurements.append(dict(zone=zone,map_rotation_deg=rotation*90,points=len(route.points),bytes=tx.bytes_sent,frames=tx.frames_sent,
                                 elapsed_s=round(tx.elapsed,4),rounds=route.optimized,pivots=route.pivots,
                                 simulation_s=round(steps*.02,1)))
        print(f'zone {zone}, map {rotation*90}deg: {len(route.points)} nodes, {route.optimized} TEB curves, {route.pivots} pivots; '
              f'{tx.elapsed:.3f}s upload ({tx.bytes_sent} B); completed OPS replay inside field '
              f'({steps} control ticks, {gap:.1f}mm max target gap)')

    # Exercise the full 512-record buffer with representable close-spaced poses.
    full=[Node(Pose(150+i*4,300,0),0 if i==0 else 55,i in (0,511)) for i in range(512)]
    board.reset(); tx=Exchange(TimedWire(board)).upload(full,55)
    assert tx.elapsed<1.0 and board.snapshot().state==w.READY
    print(f'maximum 512 nodes: {tx.bytes_sent} B, {tx.elapsed:.3f}s to COMMIT ACK')
    measurements.append(dict(points=512,bytes=tx.bytes_sent,frames=tx.frames_sent,elapsed_s=round(tx.elapsed,4)))

    board.reset()
    tx=Exchange(TimedWire(board,drop_first_data_ack=True)).upload(simple.points,6)
    assert tx.retries==1 and board.snapshot().state==w.READY
    print('PASS missing DATA ACK retry, idempotent data reception')

    # Bad CRC, missing chunks, bad start and legacy ingress cannot move the car.
    board.reset(); groups=w.encode_route(simple.points,19)
    begin=bytearray(groups[0][0][1]); begin[-1]^=1
    assert immediate(board,w.BEGIN,begin)==0
    assert immediate(board,w.START,pack('<H',19))!=0
    assert immediate(board,w.COMMIT,pack('<H',19))==4
    for group in groups[1:-1]:
        for op,p in group: assert immediate(board,op,p)==0
    assert immediate(board,w.COMMIT,pack('<H',19))==5
    assert board.snapshot().state==w.ERROR

    # A bad segment that crosses a DATA boundary must still fail even with a valid CRC.
    malformed = [Node(Pose(400 + 10*i + (100 if i >= w.CHUNK else 0), 400, 0),
                      0 if i == 0 else 55, i in (0, 15)) for i in range(16)]
    board.reset()
    for group in w.encode_route(malformed, 19):
        for op, payload in group:
            assert immediate(board, op, payload) == (1 if op == w.COMMIT else 0)
    assert board.snapshot().state == w.ERROR

    before=board._bad_frames()
    for op in (0x02,0x07,0x10,0x13,0x89): board.raw(w.frame(op,22,b'\0'*16))
    assert board._bad_frames()==before+5
    assert immediate(board,w.RESET,b'\x5a\xa5')==0
    assert immediate(board,w.MOTOR_CLEAR,b'\x13'+b'\0'*15)==0

    id=setup(board,start,simple.points)
    # A queued START discarded by STOP, even if a following frame arrives quickly.
    board.raw(w.frame(w.START,33,pack('<H',id))+w.frame(w.STOP,34))
    board.cycle(); replies=w.Parser().feed(board.tx())
    assert board.snapshot().state!=w.RUNNING and board._stops()==1
    assert any(r[2]==pack('<HBB',33,w.START,10) for r in replies)
    id=setup(board,start,simple.points)
    board.sample(40,0)
    assert immediate(board,w.START,pack('<H',id))==7
    board.sample()
    assert immediate(board,w.START,pack('<H',id))==0
    board.raw(w.frame(0x01,100,pack('<iiiB3x',75,0,0,1)))
    assert board._manual()==0
    prev=board.ms;board.ms+=120;board.sample(stamp=prev)
    o=board.cycle();s=board.snapshot()
    assert s.state==w.ERROR and s.error==6 and (o.forward,o.left,o.yaw)==(0,0,0)
    id=setup(board,start,simple.points)
    assert immediate(board,w.START,pack('<H',id))==0
    board.sample(generation=8)
    o=board.cycle();s=board.snapshot()
    assert s.state==w.ERROR and not s.calibrated and (o.forward,o.left,o.yaw)==(0,0,0)
    id=setup(board,start,simple.points)
    assert immediate(board,w.ESTOP)==0 and board._stops()==1
    assert board.snapshot().state!=w.RUNNING
    check_align_and_stop(board, start, simple)
    print('PASS CRC/length, legacy rejection, OPS generation/timeout, start interlocks, re-alignment, stop and manual exclusion')
    competition = check_competition(board)
    out=Path(sys.argv[3]).resolve() if len(sys.argv)>3 else ROOT/'logs/nav_upload_metrics.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(dict(mode='offline UART and ChassisTask timing simulation',
        measurements=measurements, competition=competition),indent=2),encoding='utf-8')


if __name__=='__main__': main()
