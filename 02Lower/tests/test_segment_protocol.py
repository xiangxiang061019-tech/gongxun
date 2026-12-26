"""Run real UART4 decoding, ownership, local OPS servo and report encoding."""
from binascii import crc_hqx
import ctypes as C
from itertools import count
from math import pi
import struct
import sys

TOKENS = count(100)
LINE = (0, 0., 0., 0., .30, 0., 0., 0., .3, 0., .8, 0.)
READY, RUNNING, DONE, ERROR = 2, 3, 4, 6


class Board:
    def __init__(self, lib):
        self.lib = lib
        self.lib.test_board_init()
        self.token = next(TOKENS)
        self.ref = struct.pack('<I', self.token)
        self.seq = 0
        self.now = 1000
        self.out = (C.c_float * 3)()
        self.report = (C.c_ubyte * 68)()

    def send(self, op, payload=None, *, debug=False, corrupt=False):
        self.seq += 1
        payload = self.ref if payload is None else payload
        packet = struct.pack('<BBHH', 1, op, self.seq, len(payload)) + payload
        crc = crc_hqx(packet, 0xffff) ^ int(corrupt)
        frame = bytes((165, 90)) + packet + struct.pack('<H', crc)
        rx = self.lib.test_board_debug_rx if debug else self.lib.test_board_rx
        rx(frame, len(frame), 1)
        self.lib.test_board_poll()

    def upload(self, parts=(LINE,), *, crc_error=False, reorder=False, debug=False, limits=(.6, .5, 2.7)):
        first = struct.pack('<IBBI14f', self.token, 2, len(parts), 20000,
                            0., 0., 0., -1., -1., 1., pi/2, 0., 0., -1.45, .78, *limits)
        self.send(0x48, first, debug=debug)
        crc = crc_hqx(first, 0xffff)
        for i, part in enumerate(parts):
            payload = struct.pack('<IBB11f', self.token, i + int(reorder), *part)
            self.send(0x49, payload, debug=debug)
            crc = crc_hqx(payload, crc)
        self.send(0x4a, self.ref + struct.pack('<H', crc ^ int(crc_error)), debug=debug)

    def tick(self, x=0, y=0, yaw=0, *, flags=7, age=0, generation=1, pulse=False):
        if pulse:
            self.send(0x4c)
        self.now += 20
        raw = (C.c_float * 3)(y, -x, yaw - 90.)
        self.lib.test_segment_tick(self.now, self.now-age, generation, raw, flags,
                                   self.out, self.report)
        token, _, self.state, self.error, self.index, _, *v = struct.unpack(
            '<IIBBBB13fHH', bytes(self.report))
        self.values = v
        if self.state != RUNNING:
            assert not any(self.out), (self.state, list(self.out))
        return self.state if token == self.token else None

    def start(self, parts=(LINE,)):
        self.upload(parts)
        assert self.tick() == READY
        self.send(0x4b)
        assert self.tick() == RUNNING


def main():
    lib = C.CDLL(sys.argv[1])
    balance = (C.c_float * 2)()
    for sign in (-1, 1):
        for x, y, expected in ((3, 0, (1, -1)), (0, 3, (-1, -1))):
            b = Board(lib)
            b.start([(3, 0., 0., 0., 0., 0., sign*pi/2, 0., 2., 0., 3.35, sign*pi/2)])
            for _ in range(4):
                assert b.tick(x, y, pulse=True) == RUNNING
                assert b.out[0] == b.out[1] == 0 and sign*b.out[2] > 0
                lib.test_segment_balance(balance)
                assert all(0. < v*s*sign <= .075001 for v,s in zip(balance,expected))
            assert b.tick(x, y, flags=3) == ERROR
            lib.test_segment_balance(balance)
            assert not any(balance)
    # SEG_BEGIN and SEG_PART share the RK binary32 limits.
    for kind,v,a,ok in [(0,1.,2.,True),(0,1.001,2.,False),(0,1.,2.001,False),
                        (3,3.2,6.,True),(3,3.201,6.,False),(3,3.2,6.001,False)]:
        b = Board(lib)
        item = ((3,0.,0.,0.,0.,0.,pi/2,0.,v,0.,a,pi/2) if kind else
                (0,0.,0.,0.,.3,0.,0.,0.,v,0.,a,0.))
        b.upload([item], limits=(1.,.5,3.2))
        assert b.tick() == (READY if ok else ERROR)
    b = Board(lib)
    b.upload(debug=True)
    assert b.tick() is None
    for kwargs, err in [({'crc_error': True}, 5), ({'reorder': True}, 4),
                        ({'parts': [(0, *LINE[1:4], -.1, *LINE[5:])]}, 1)]:
        b = Board(lib)
        b.upload(**kwargs)
        assert b.tick() == ERROR and b.error == err, (kwargs, b.state, b.error)
    b = Board(lib)
    b.upload()
    assert b.tick() == READY
    b.send(0x4b, corrupt=True)
    b.send(0x4b, struct.pack('<I', b.token + 1))
    assert b.tick() == READY
    b.send(0x4b)
    b.send(0x45, b'')
    assert b.tick() == ERROR
    b = Board(lib)
    b.start()
    assert abs(b.out[0] - 16.) < .01  # 0.8 m/s^2 for one 20 ms release
    manual = struct.pack('<iiiI', 500, 0, 0, 1)
    b.send(1, manual)
    b.send(1, manual, debug=True)
    assert lib.test_board_command_vx(b.now) == 0x7fffffff
    assert b.tick(3, 6, 1) == RUNNING
    assert abs(b.values[3]-.003)<1e-6 and abs(b.values[4]-.006)<1e-6
    assert b.out[1] > 0 and b.out[2] < 0
    assert abs(b.out[1]+1450*b.values[10]) < .001
    assert abs(b.out[2]-.78*b.values[11]*180/pi) < .001
    b.send(1, bytes(16))
    assert b.tick() == ERROR
    b.send(0x4b)
    assert b.tick() == ERROR
    for kwargs, err in [({'age': 101}, 6), ({'generation': 2}, 6),
                        ({'y': 26}, 8), ({'flags': 6}, 6), ({'flags': 3}, 10)]:
        b = Board(lib)
        b.start()
        assert b.tick(**kwargs) == ERROR and b.error == err, (kwargs, b.state, b.error)
    b = Board(lib)
    b.start()
    lib.test_board_uart_error()
    assert b.tick() == ERROR
    b = Board(lib)
    b.start()
    for _ in range(10):
        b.tick()
    assert b.state == ERROR and b.error == 9
    assert b.tick(pulse=True) == ERROR
    b = Board(lib)
    b.start()
    for i in range(1, 80):
        assert b.tick(min(300, 6*i), flags=5, pulse=True) == RUNNING
    assert b.tick(300, pulse=True) == DONE
    # While DONE is travelling to the RK, a previously queued pulse for the
    # same token may arrive. It cannot move, refresh or fault this segment.
    buf=(C.c_uint8*2048)()
    lib.test_board_tx(buf, len(buf))
    tick=bytes(b.report)[4:8]
    assert b.tick(300,pulse=True)==DONE and not any(b.out)
    assert bytes(b.report)[4:8]==tick
    sent=bytes(buf[:lib.test_board_tx(buf,len(buf))])
    assert struct.pack('<HBB',b.seq,0x4c,10) not in sent, sent.hex()
    b.send(0x4c,struct.pack('<I',b.token+1))
    assert b.tick(300)==DONE and not any(b.out)
    sent=bytes(buf[:lib.test_board_tx(buf,len(buf))])
    assert struct.pack('<HBB',b.seq,0x4c,10) in sent, sent.hex()

    # A pivot keeps its fixed center, then issues translation on the crossing tick.
    b = Board(lib)
    pivot = (3, 0., 0., 0., 0., 0., pi/2, 0., 2.5, 0., 4., pi/2)
    b.upload([(3, 0., 0., 0., .05, 0., pi/2, 0., 2.5, 0., 4., pi/2)])
    assert b.tick() == ERROR and b.error == 1
    b = Board(lib)
    b.start([pivot,(0, 0., 0., pi/2, 0., .4, pi/2, 0., .4, 0., 1., 0.)])
    for i in range(1,91):
        assert b.tick(yaw=i, flags=5, pulse=True)==RUNNING
        assert not b.out[0] and not b.out[1]
    for i in range(15):
        assert b.tick(yaw=90., flags=5, pulse=True)==RUNNING
        if b.index==1:
            assert b.out[0]>0, list(b.out)
            break
    assert b.index==1 and i<5  # filtered yaw, no stopped bit or extra dwell
    # Reach the turn with a moving bus. Starting rotation and changing the
    # reported segment must be atomic, including on a final pivot.
    b=Board(lib)
    b.start([LINE,(3,.30,0.,0., .30,0.,pi/2, 0.,3.,0.,5.5,pi/2)])
    for i in range(1,90):
        assert b.tick(min(296,i*5),flags=5,pulse=True)==RUNNING
        if b.index==1:
            assert b.out[2]>0
            break
    assert b.index==1
    for i in range(1,91):
        assert b.tick(300,yaw=i,flags=5,pulse=True)==RUNNING
    for _ in range(16):
        assert b.tick(300,yaw=90.,flags=5,pulse=True)==RUNNING
    assert b.tick(300,yaw=90.,pulse=True)==DONE

    # A quarter circle followed by a long outgoing tangent.
    parts = [(2, 0., 0., 0., .24, .24, pi/2, 0., .12, .09, .13, pi/2),
             (0, .24, .24, pi/2, .24, .64, pi/2, .09, .3, 0., .9, 0.)]
    from math import sin, cos
    for mode in ('improving', 'stalled', 'distance', 'time'):
        b = Board(lib)
        b.start(parts)
        for i in range(1, 91):
            assert b.tick(240*sin(i*pi/180), 240*(1-cos(i*pi/180)), i, pulse=True) == RUNNING
        assert b.index == 1
        for i in range(1, 131):
            x = 221 + ((.06 if mode == 'time' else .07)*i if mode != 'stalled' else 0.)
            y = 240 + i*(1 if mode == 'time' else 3)
            if b.tick(x, y, 90., pulse=True) != RUNNING:
                break
            if mode == 'improving' and i == 43:
                assert 0 < b.out[0] <= 90.01 and b.values[0] > .12
                break
        if mode == 'improving':
            assert b.state == RUNNING and i == 43
        else:
            assert b.state == ERROR and b.error == (11 if mode=='stalled' else 12), (mode,i,b.error)
    print('PASS segment UART transfer, CRC, coordinate gains, ownership, cancellation, '
          'freshness, timeout, stop confirmation and arc recovery')


if __name__ == '__main__':
    main()
