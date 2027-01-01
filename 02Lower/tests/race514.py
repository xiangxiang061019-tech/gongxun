"""Offline schema-514 race fixture. The original RK exports remain immutable.

All eight station poses, map, scale, sensor transform and obstacles come from
the archived competition exports. Generate C2 rolling replacements for the
departure, both 180-degree ROUGH traversals and the return. SI units.
"""
from pathlib import Path
import math, struct, json, ctypes as C
from wire514 import transcode,packet,crc
PI=math.pi
BASE=Path(__file__).resolve().parent/'rk'
SEG='<BBBBI18f4H'
HDR='<BBHII11f'
FOOT=8
ROLL=16

def unpack_leg(buf):
    parts=[]
    while buf:
        seq,n=struct.unpack_from('<HH',buf,4)
        body=buf[8:8+n]
        assert buf[:10+n]==packet(seq,body)
        parts.append(body)
        buf=buf[10+n:]
    h=struct.unpack(HDR,parts[0])
    assert len(parts)==h[1]+2 and parts[-1]==struct.pack('<BBHI',2,0,crc(b''.join(parts[:-1])),h[3])
    return h,[struct.unpack(SEG,s) for s in parts[1:-1]]

def spline(points):
    """Uniform cubic B-spline knots (value and first derivative w.r.t. u)."""
    return [tuple((a+4*b+c)/6 for a,b,c in zip(p,q,r))+
            tuple((c-a)*.5 for a,c in zip(p,r)) for p,q,r in zip(points,points[1:],points[2:])]

def knot(x,y,yaw,dx=0.,dy=0.,dyaw=0.):
    return x,y,yaw,dx,dy,dyaw

def evaluate(a,b,t):
    d2=[3*(b[i]-a[i])-2*a[i+3]-b[i+3] for i in range(3)]
    d3=[a[i+3]+b[i+3]-2*(b[i]-a[i]) for i in range(3)]
    return tuple(a[i]+t*(a[i+3]+t*(d2[i]+t*d3[i])) for i in range(3))+tuple(
        a[i+3]+t*(2*d2[i]+3*t*d3[i]) for i in range(3))

def cell(a,b,params,straight=False):
    v0,vmax,v1,acc,L,R,margin,gamma,zone=params
    if straight:
        xy=(b[0]-a[0],b[1]-a[1])
        a,b=a[:3]+xy+(0.,),b[:3]+xy+(0.,)
    length=sum(math.hypot(*evaluate(a,b,(i+.5)/128)[3:5]) for i in range(128))/128
    return (1,0,FOOT+(ROLL if v1 else 0)+zone,0,0,*a[:3],*a[3:5],*b[:3],*b[3:5],
            b[2]-a[2],length,v0,vmax,v1,acc,a[5],b[5],L,R,margin,gamma)

def mirror(zone,points):
    return [(2.4-x,y,a,-dx,dy,h) if zone==1 else (x,y,a,dx,dy,h) for x,y,a,dx,dy,h in points]

def depart(zone):
    a=PI/2
    pts=spline([(.150,.150,a),(.235,.235,a),(.320,.320,a),
                (.50,.316,0),(.70,.316+.054*2/7,0),(.90,.316+.054*4/7,0)])
    points=mirror(zone,[knot(.15,.15,a),*pts,knot(1.20,.37,0)])
    va,vb,acc=(.24,.20,.30) if zone==1 else (.26,.24,.25)
    laws=[(0,.95,va,1.,21210,21210,160,1800,2),
          (va,va,vb,.085,23000,23000,360,1800,2),
          (vb,.28,.28,.13,22600,22600,400,1800,0),
          (.28,.4,.4,acc,21200,21200,400,1800,0),
          (.4,.95,0,1.40,18000,18000,400,1800,0)]
    return [cell(p,q,l,i in (0,4)) for i,(p,q,l) in enumerate(zip(points,points[1:],laws))]

def rough(start,end):
    # Start from rest with constant yaw per metre. The initial S-curve
    # sets both accelerations. Ease h to zero using two quadratic halves,
    # then accelerate laterally. Integrals are 5/6 and 1/6 of h*w.
    # Dyadic widths keep the two arc derivatives reproducible in FP32.
    distance,w=.09375,.03125
    x,y,a=start
    l=distance-w
    h=PI/distance
    k=h*w
    v=.082
    p=knot(x,y,a,-l,0,-h*l)
    q=knot(x-l,y,a-h*l,-l,0,-h*l)
    first=knot(x-l,y,a-h*l,-w,0,-k)
    mid=knot(x-distance,y,a-PI+k/6,-w,0,-k/2)
    last=knot(x-distance-w,y,a-PI,-w,0,0)
    turn=(v,v,v,.161,21726,21726,400,1800,0)
    return [cell(p,q,(0,*turn[1:])),cell(first,mid,turn),cell(mid,last,turn),
            cell(last,knot(*end),(v,.65,0,1.20,20000,20000,400,1800,0),True)]

def home(zone):
    a=PI/2
    bend=spline([(.91,2.09,PI),(.67,2.09,PI),(.43,2.09,PI),
                 (.32,1.98,a),(.32,1.75,a),(.32,1.52,a)])
    dock=spline([(.32,.58,a),(.32,.45,a),(.32,.32,a),(.235,.235,a),(.15,.15,a)])
    pts=mirror(zone,[knot(1.2,2.09,PI),*bend,*dock,knot(.15,.15,a)])
    # Distances measured to the side wall and rectangular obstacles.
    v,b,c,d,up,mid,dn=(.38,.30,.30,.38,.38,.6,.30) if zone==1 else (.36,.20,.22,.34,.30,.06,.19)
    laws=[(0,.95,v,1.5,16000,22000,400,1800,0),
          (v,v,b,up,24500,21700,400,1800,0),
          (b,c,c,mid,23500,22500,400,1800,0),
          (c,d,d,dn,23500,21300,400,1800,0),
          (d,.86,.30,1.35,17000,23000,400,1800,0),
          (.30,.30,.30,.6,22800,23500,360,1800,0),
          (.30,.30,.30,.6,22000,23000,300,1800,4),
          (.30,.95,0,1.0,21210,21210,160,480,4)]
    if zone==2:
        laws=[l[:4]+(l[5],l[4])+l[6:] for l in laws]
    return [cell(p,q,l,i in (0,4,7)) for i,(p,q,l) in enumerate(zip(pts,pts[1:],laws))]

def route(zone,mode='mixed'):
    assert mode in ('mixed','strict','fast') and zone in (1,2)
    stem=BASE/f'z{zone}_s100_a0'
    meta=json.loads(stem.with_suffix('.json').read_bytes())
    buf,sizes=transcode(stem.with_suffix('.wire').read_bytes(),meta['sizes'])
    lengths=[]
    out=bytearray()
    for leg,size in enumerate(sizes,1):
        seq=500*leg   # Leave room for START and all in-leg heartbeat sequences.
        (h,orig),buf=unpack_leg(buf[:size]),buf[size:]
        start,end=orig[0][5:8],orig[-1][10:13]
        fast=int(mode=='fast' or (mode=='mixed' and leg in (1,2,5,8)))
        segs=depart(zone) if leg==1 else rough(start,end) if leg in (3,6) else home(zone) if leg==8 else orig
        assert max(abs(u-v) for u,v in zip(start+end,segs[0][5:8]+segs[-1][10:13]))<1e-6
        if leg==2:
            # Keep the exported planar cubics. Retime each rolling chain
            # against the 100 Hz wheel-acceleration and yaw envelope.
            a,b,c,d=(.42,.36,.38,.48)
            laws=[(0,.95,a,1.5),(a,a,b,1.4),(b,.95,c,d),(c,.42,.42,1.4),(.42,.95,0,1.5)]
            segs=[s[:17]+vel+s[21:] for s,vel in zip(segs,laws)]
        head=struct.pack(HDR,0,len(segs),fast,*h[3:])
        parts=[head]
        for j,s in enumerate(segs):
            assert (s[2]&FOOT) and bool(s[2]&ROLL)==bool(s[19])==(j+1<len(segs))
            assert (s[17]>0)==(j!=0)
            parts.append(struct.pack(SEG,1,j,s[2],0,h[3],*s[5:]))
        parts.append(struct.pack('<BBHI',2,0,crc(b''.join(parts)),h[3]))
        pos=len(out)
        for part in parts:
            seq+=1
            out.extend(packet(seq,part))
        lengths.append(len(out)-pos)
    assert not buf
    return bytes(out),dict(meta,sizes=lengths,mode=mode,schema=514)

def arguments(zone,mode='mixed'):
    buf,meta=route(zone,mode)
    obs=meta['obs']
    return buf,(C.c_int*8)(*meta['sizes']),8,(C.c_double*len(obs))(*obs),len(obs)//5
