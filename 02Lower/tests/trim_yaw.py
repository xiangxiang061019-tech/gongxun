"""Isolated signed-speed disturbance, real segment protocol and 20 ms control tick.
All inputs are memory-only test_nav_board DLL calls on synthetic OPS samples.
"""
import ctypes as C
import sys, math, csv
from pathlib import Path
from collections import deque
from test_segment_protocol import Board,READY,RUNNING,DONE,TOKENS
import struct

def profile(lib,d,sign,xdelay,wdelay):
    board=Board(lib)
    x=y=yaw=0.
    result=[]
    length=2.
    for leg in range(4):
        direction=sign*(-1)**leg
        start=0. if leg%2==0 else length*sign
        goal=start+direction*length
        v=.65 if direction>0 else .49
        board.token=next(TOKENS)
        board.ref=struct.pack('<I',board.token)
        board.upload([(int(direction<0),start,0.,0.,goal,0.,0.,0.,v,0.,1.1,0.)],limits=(1.,.50,3.2))
        prev=(x,y,yaw)
        def tick(run=False):
            xs,ys,hs=(.75*a+.25*b for a,b in zip(prev,(x,y,yaw)))
            return board.tick(xs*1000,ys*1000,math.degrees(hs),age=15,generation=5,pulse=run)
        assert tick()==READY
        board.send(0x4b)
        pipe=deque([(0.,0.,0.)]*16,maxlen=16)
        samples=[]
        for i in range(550):
            state=tick(i>0)
            if state==DONE:break
            assert state==RUNNING,(leg,state,board.error)
            u=tuple(board.values[9:12])
            pipe.appendleft(u)
            vx=pipe[xdelay//20][0]
            vy=pipe[4][1]*1.35
            w=pipe[wdelay//20][2]+d*vx
            samples.append((i*.02,x,y,math.degrees(yaw),*u,vx,vy,w))
            prev=(x,y,yaw)
            a=yaw+.01*w
            x+=.02*(vx*math.cos(a)-vy*math.sin(a))
            y+=.02*(vy*math.cos(a)+vx*math.sin(a))
            yaw+=.02*w
        assert state==DONE and not any(board.out) and not any(board.values[9:12])
        cruise=next(q[0] for q in samples if abs(q[7])>=v-.002)
        plateau=[q for q in samples if q[0]>=cruise and min(abs(q[4]),abs(q[7]))>=v-.002]
        # Report the whole plateau, including acquisition, separately. After
        # 1 s at constant speed (5 worst-case delays) no further settling is excluded.
        steady=[q for q in plateau if q[0]>=cruise+1.]
        assert len(steady)>20
        peak=lambda seq:max(abs(q[3]) for q in seq)
        start_peak=peak([q for q in samples if q[0]<=cruise+.2])
        tail=peak([q for q in samples if q[0]>=steady[-1][0]])
        overshoot=max(0,max(direction*(q[1]-goal)*1000 for q in samples))
        result.append([d,xdelay,wdelay,sign,leg+1,direction,round(start_peak,4),round(peak(steady),4),
                       round(tail,4),round(abs(math.degrees(yaw)),4),round(overshoot,4),
                       round(1000*math.hypot(x-goal,y),4),round(sum(q[6]/q[4] for q in steady)/len(steady),5),round(peak(plateau),4),round(peak(q for q in plateau if q[0]>=cruise+.4),4)])
        if d==.085 and sign==1:
            with (directory/f'line{xdelay}_{wdelay}_{leg+1}.csv').open('w',newline='') as f:
                wr=csv.writer(f)
                wr.writerow('t x y yaw ux uy uw vx vy w'.split())
                wr.writerows(samples)
    return result

if __name__=='__main__':
    directory=Path(__file__).resolve().parents[3]/'sim'/sys.argv[1]
    lib=C.CDLL(str(directory/'route.dll'))
    rows=[]
    for dx,dw in [(200,40),(60,40),(200,200)]:
        for d in [0.,.085,-.085,.12,-.12]:
            for s in [1,-1]:
                seq=profile(lib,d,s,dx,dw)
                rows+=seq
                if s==1 and d>0:
                    print(dx,dw,d,[(q[6],q[7],q[8],q[9]) for q in seq])
    with (directory/'yaw.csv').open('w',newline='',encoding='utf-8-sig') as f:
        wr=csv.writer(f)
        wr.writerow('disturbance dx_ms dw_ms first_sign leg direction launch_deg cruise_deg brake_deg end_deg overshoot_mm err_mm cmd_per_m plateau_deg after400_deg'.split())
        wr.writerows(rows)
