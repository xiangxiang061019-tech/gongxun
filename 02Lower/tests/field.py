"""Prepare deterministic route and obstacle data for the production C loop."""
import json, math, struct
from pathlib import Path
ROOT=Path(__file__).resolve().parent
PI=math.pi
def routes(zone, home=.150):
    s=1 if zone==1 else -1
    out=[]
    q=(1.2+1.05*s, home, PI/2)
    def go(x,y,angle,v=.63,acc=1.35,*,width=.166,m=.004,flags=0,curve=None,entry=0,exit=0):
        nonlocal q
        a,b=q,(x,y,angle)
        dx=x-a[0]
        dy=y-a[1]
        sweep=angle-a[2]
        if abs(sweep)>PI+1.e-7:
            sweep=math.remainder(sweep,2*PI)
        tx,ty,ux,uy=curve or (dx,dy,dx,dy)
        if not (dx or dy):
            flags|=1
            width=.221
            v,acc=2.30,4.50
            length=abs(sweep)
        else:
            def at(u):
                k=u*u*(3-2*u)
                return (dx*k+tx*u*(1-u)**2-ux*u*u*(1-u),
                        dy*k+ty*u*(1-u)**2-uy*u*u*(1-u))
            length=sum(math.dist(at(i/256),at((i+1)/256)) for i in range(256))
        out.append((flags|8|(16 if exit else 0),*a,tx,ty,*b,ux,uy,sweep,length,entry,v,exit,acc,0,0,
                    round(width*1e5),round(width*1e5),round(m*1e5),500))
        q=b
    for leg in range(1,9):
        out=[]
        if leg==1:
            go(1.2+.94*s,.270,PI/2,.19,.75,flags=2,width=.218,curve=(0,.16,-s*.14,0))
            go(1.2,.270,0,.49,1.1,width=.226)
            go(1.2,.37,0,.25,.95,width=.158)
        elif leg==2:
            go(1.64,.37,0,exit=.42)
            go(2.08,.37,0,entry=.42)
            go(2.08,.37,PI/2)
            go(2.08,1.2,PI/2,.72)
        elif leg in (3,6):
            go(2.08,1.2,PI)
            go(.31,1.2,PI,.84,1.43,width=.158)
            go(.31,1.2,-PI/2)
        elif leg in (4,7):
            go(.31,1.2,0)
            go(1.2,1.2,0,.78,width=.158)
            go(1.2,1.2,PI/2)
            go(1.2,2.09,PI/2,.75,width=.158)
            go(1.2,2.09,PI)
        elif leg==5:
            go(1.2,2.09,-PI/2)
            go(1.2,1.2,-PI/2,.75,width=.158)
            go(1.2,1.2,0)
            go(2.08,1.2,0,.79,width=.158)
            go(2.08,1.2,PI/2)
        else:
            go(1.2,2.09,-PI/2)
            go(1.2,.270,-PI/2,.83,width=.158)
            go(1.2+.94*s,.270,-PI/2+s*PI,.42,1.1,width=.228)
            go(1.2+1.05*s,.150,PI/2,.115,.46,width=.215,flags=4,m=.002,
               curve=(s*.14,0,0,-.17))
        yield out

def generate(dst):
    geo=json.loads((ROOT/'field.json').read_bytes())
    assert (geo['half_x'],geo['half_y'])==(.145,.14)
    with (dst/'field_data.h').open('w',encoding='ascii') as f:
        def row(vals):
            return '{'+','.join(map(str,vals))+'}'
        print('static const float boxes[][4]={',file=f)
        for box in geo['boxes']: print(row(box)+',',file=f)
        print('};',file=f)
        print('static const traj_seg_t legs[2][8][8]={',file=f)
        for z in (1,2):
            print('{',file=f)
            for i,leg in enumerate(routes(z)):
                print('{',file=f)
                for j,(flags,*params) in enumerate(leg):
                    print(row([1,j,flags,0,100*z+i+1,*params])+',',file=f)
                print('},',file=f)
            print('},',file=f)
        print('};',file=f)

if __name__=='__main__':
    import sys
    generate(Path(sys.argv[1]))
