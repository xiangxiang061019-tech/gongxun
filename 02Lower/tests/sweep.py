"""Parallelize independent parameter sweeps. Keep every row, including failures."""
import concurrent.futures as futures
import csv, json, os, subprocess, sys
from pathlib import Path

def run(exe,root,jobs=4,quick=False):
    exe=Path(exe).resolve()
    root=Path(root).resolve()
    root.mkdir(parents=True,exist_ok=True)
    if quick:
        return subprocess.run([str(exe)],check=True)
    jobs=max(1,min(jobs,46))
    def part(i):
        lo=20+i*46//jobs
        hi=19+(i+1)*46//jobs
        base=root/f'field_{lo}_{hi}'
        steps=[str(exe),base.name+'.csv',base.name+'.path',str(lo),str(hi)]
        with base.with_suffix('.log').open('w') as log:
            result=subprocess.run(steps,cwd=root,stdout=log,stderr=subprocess.STDOUT)
        if result.returncode:
            print(base.with_suffix('.log').read_text()[:2500],flush=True)
        return base,result.returncode
    with futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        parts=list(pool.map(part,range(jobs)))
    for suffix,name in [('.csv','field.csv'),('.path','path.csv')]:
        with (root/name).open('w',newline='') as out:
            for i,(base,rc) in enumerate(parts):
                with base.with_suffix(suffix).open(newline='') as src:
                    head=next(src)
                    if not i: out.write(head)
                    out.writelines(src)
    stats=dict(runs=0,failed=0,collisions=0,stops=0,gap_mm=1e6,xy_mm=0,yaw_deg=0,cbf=0,slip=0,slew_relax=0,hard=0)
    with (root/'field.csv').open(newline='') as src:
        rows=csv.reader(src)
        next(rows)
        for row in rows:
            _,_,_,_,_,_,_,st,_,h,x,w,cbf,slip,relax,hard,ok=row
            stats['runs']+=1
            stats['failed']+=int(ok)!=1
            stats['stops']+=int(st)!=4
            stats['collisions']+=float(h)<=0
            stats['gap_mm']=min(stats['gap_mm'],float(h))
            stats['xy_mm']=max(stats['xy_mm'],float(x))
            stats['yaw_deg']=max(stats['yaw_deg'],float(w))
            stats['cbf']+=int(cbf)
            stats['slip']+=int(slip)
            stats['slew_relax']+=int(relax)
            stats['hard']+=int(hard)
    (root/'field.json').write_text(json.dumps(stats,indent=2)+'\n',encoding='ascii')
    print(' '.join(f'{k}={v}' for k,v in stats.items()))
    if (any(rc for _,rc in parts) or stats['failed'] or stats['runs']!=46*16*2*(11*2*8+4)
            or stats['stops'] or stats['collisions'] or stats['xy_mm']>3 or stats['yaw_deg']>.25
            or stats['gap_mm']<=0 or not stats['cbf'] or not stats['slip']):
        raise RuntimeError('field acceptance failed')
    return stats

if __name__=='__main__':
    run(sys.argv[1],sys.argv[2],int(sys.argv[3]))
