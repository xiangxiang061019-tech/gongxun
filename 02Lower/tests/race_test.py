"""Eight rolling race legs, 1:1 POSE, staggered four-wheel RPM, 5 ms mechanical steps."""
import argparse, concurrent.futures, ctypes as C, csv, itertools, math
from pathlib import Path
from peer_test import NAMES
import race514
FIELDS=NAMES+['done_xy_mm','done_yaw_deg','knots','join_mms','interior_mms']
MODES=('mixed','fast','strict')
def inputs():
    fixtures={}
    for z,mode in itertools.product((1,2),MODES):
        args=race514.arguments(z,mode)
        b=args[0]
        specs=[]
        for n in args[1]:
            (h,s),b=race514.unpack_leg(b[:n]),b[n:]
            specs.append((h[2],len(s)-1))
        assert not b
        fixtures[z,mode]=args,specs
    return fixtures

def valid(row,fast,knots):
    return (all(map(math.isfinite,row)) and row[1]>3 and row[12]>3 and row[7]==4 and
            not (row[8] or row[9] or row[13] or row[5]) and row[16]==knots and min(row[17],row[18])>10 and
            max(row[2],row[14])<(3.5 if fast else 1.25) and max(row[3],row[15])<(.35 if fast else .10))

def run(library,out,quick,jobs):
    lib=C.CDLL(str(library.resolve()))
    lib.replay.argtypes=[C.c_char_p,C.c_void_p,C.c_int,C.c_void_p,C.c_int,C.c_int,
                         C.c_double,C.c_double,C.c_int,C.c_int,C.c_void_p,C.c_void_p,C.c_int]
    lib.replay.restype=C.c_int
    tests=inputs()
    keys=[(z,m,t) for z,m in tests for t in ((20,40,65) if quick else range(20,66))]
    def play(key):
        z,mode,lag=key
        args,specs=tests[z,mode]
        data=[]
        for eff,slip in itertools.product((90,105) if quick else range(90,106),(0,1)):
            rows=((C.c_double*len(FIELDS))*8)()
            rc=lib.replay(*args,lag,eff*.01,0.,slip,0,rows,None,0)
            data.append(((*key,eff,slip),rc,rows,specs))
        return data
    gap=est=rolling=interior=1e9
    errors=[[0.,0.],[0.,0.]]
    ticks=total=failed=relax=legs=knots=0
    worst=0.
    with out.open('w',newline='') as f,concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        w=csv.writer(f)
        w.writerow(['zone','mode','lag_ms','eff_pct','slip','leg','fast',*FIELDS,'rc'])
        for group in pool.map(play,keys):
            for key,rc,rows,specs in group:
                total+=1
                worst=max(worst,sum(row[0] for row in rows))
                bad=bool(rc)
                for i,(row,(fast,n)) in enumerate(zip(rows,specs),1):
                    if not row[0] and rc:break
                    if not valid(row,fast,n):
                        if failed<5:print('FAIL',key,i,rc,list(row),flush=True)
                        bad=True
                    w.writerow([*key,i,fast,*[f'{x:.7f}' for x in row],rc])
                    legs+=1
                    gap=min(gap,row[1]); est=min(est,row[12]);rolling=min(rolling,row[17]);interior=min(interior,row[18])
                    ticks+=int(row[6]);relax+=int(row[5]);knots+=int(row[16])
                    for j in (0,1):errors[fast][j]=max(errors[fast][j],row[2+j],row[14+j])
                failed+=bad
    print(f'RACE514 circuits={total} legs={legs} failed={failed} gap_mm={gap:.6f} estimated_mm={est:.6f} '
          f'knots={knots} join_min_mms={rolling:.5f} interior_mms={interior:.5f} strict_mm={errors[0][0]:.6f} strict_deg={errors[0][1]:.6f} '
          f'fast_mm={errors[1][0]:.6f} fast_deg={errors[1][1]:.6f} ticks={ticks} slew_relax={relax} max_s={worst:.2f}',flush=True)
    assert total==(72 if quick else 8832) and legs==total*8 and not failed
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('library',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--quick',action='store_true')
    p.add_argument('--jobs',type=int,default=4)
    args=p.parse_args()
    run(args.library,args.output,args.quick,args.jobs)
