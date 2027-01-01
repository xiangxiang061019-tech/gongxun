"""Replay two frozen sets of real UART4 uploads with the F429 parser and drive loop."""
from wire514 import transcode
import argparse, concurrent.futures, csv, ctypes as C, itertools, json, math, struct
from pathlib import Path
HERE=Path(__file__).resolve().parent / 'rk'
NAMES="seconds gap_mm xy_mm yaw_deg cbf relax ticks state error hard segment slip_ticks estimated_mm false_stops".split()

def load(stem):
    meta=json.loads(stem.with_suffix('.json').read_bytes())
    obs=meta['obs']
    sizes=meta['sizes']
    buf,sizes=transcode(stem.read_bytes(),sizes)
    assert len(sizes)==8 and len(obs)%5==0 and sum(sizes)==len(buf)
    assert struct.unpack_from('<BB',buf,2)==(2,0x11)
    return meta, (buf,(C.c_int*8)(*sizes),8,(C.c_double*len(obs))(*obs),len(obs)//5)

def replay(lib,here,out,quick,workers,prior):
    bad=total=legs=tick=cbf=relax=slips=false=hard=0
    worst_x=worst_y=0.
    dist=estimated=1.e9
    def work():
        for wire in sorted(here.glob('z*.wire')):
            meta,args=load(wire)
            modes=[0]
            if meta['scale']==1 and not meta['alpha']:
                modes+=list(range(1,9))+([11,15] if meta['zone']==1 else [12,16])+[17,18]
                if not prior: modes+=[19,20]
            for lag in range(20,66,45 if quick else 5 if prior else 1):
                yield wire.stem,args,lag,modes
    def batch(info):
        # replay() has a thread-local drive and no writable shared state.
        stem,args,lag,modes=info
        result=[]
        for eff,slip,offset in itertools.product(range(90,106,15 if quick else 1),range(2),modes):
            rows=((C.c_double*len(NAMES))*8)()
            rc=lib.replay(*args,lag,eff*.01,0.,slip,offset,rows,None,0)
            result.append(((stem,lag,eff,slip,offset),rc,rows))
        return result
    with out.open('w',newline='') as f, concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        writer=csv.writer(f)
        writer.writerow(['route','lag_ms','eff_pct','slip','start','leg',*NAMES,'return_code'])
        for batch_rows in pool.map(batch,work()):
            for key,rc,rows in batch_rows:
                total+=1
                for leg,row in enumerate(rows,1):
                    if not row[0] and rc: break
                    writer.writerow([*key,leg,*[f'{v:.7f}' for v in row],rc])
                    if (not all(map(math.isfinite,row)) or row[1]<=0 or row[2]>3 or row[3]>.25
                            or row[7]!=4 or row[8] or row[12]<=0 or row[13]):
                        rc=rc or 90+leg
                    legs+=1
                    dist=min(dist,row[1]); estimated=min(estimated,row[12])
                    worst_x=max(worst_x,row[2]); worst_y=max(worst_y,row[3])
                    cbf+=int(row[4]);relax+=int(row[5]);tick+=int(row[6]);slips+=int(row[11])
                    false+=int(row[13]);hard+=int(row[9])
                if rc:
                    bad+=1
                    if bad<=10: print('FAIL',key,rc,list(rows[max(0,min(7,rc-50))]),flush=True)
    print(('previous' if prior else 'current')+f' circuits={total} legs={legs} failed={bad} gap_mm={dist:.6f} '
          f'estimated_mm={estimated:.6f} false_stops={false} xy_mm={worst_x:.6f} yaw_deg={worst_y:.6f} '
          f'ticks={tick} cbf={cbf} slip={slips} slew_relax={relax} hard={hard}',flush=True)
    expected=(288 if prior else 320) if quick else (11520 if prior else 58880)
    if bad or total!=expected or legs!=total*8 or false or relax or hard:
        raise SystemExit(1)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('library',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--quick',action='store_true')
    p.add_argument('--jobs',type=int,default=4)
    args=p.parse_args()
    lib=C.CDLL(str(args.library.resolve()))
    lib.replay.argtypes=[C.c_char_p,C.c_void_p,C.c_int,C.c_void_p,C.c_int,C.c_int,
                         C.c_double,C.c_double,C.c_int,C.c_int,C.c_void_p,C.c_void_p,C.c_int]
    lib.replay.restype=C.c_int
    replay(lib,HERE/'previous',args.output.with_name('previous.csv'),args.quick,args.jobs,True)
    replay(lib,HERE,args.output,args.quick,args.jobs,False)
