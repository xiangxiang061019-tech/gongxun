"""Offline host test. Use R1-Brake/tests as workspace, with its src/ and fixtures/.
No ROS installation, serial device or real drive. Build baseline and trim separately.
"""
from pathlib import Path
import sys, math, json, os, csv, subprocess
from concurrent.futures import ProcessPoolExecutor
from types import SimpleNamespace as NS
from collections import deque

root=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(root),str(root/'fixtures')]
import run_rig as rr
it=rr.it
from r1_mission import fast_route as fr
from r1_mission.ops_arc import stopping_clearance

def set_seed(phase):
    for k in ('RIG_SEED','GROUP_PHASE_MS'):
        os.environ.pop(k,None)
    if phase==15:
        os.environ.update(RIG_SEED='1215',GROUP_PHASE_MS='15')

def original(job):
    group,z,d,s=job
    set_seed(15 if group=='repeat' else 5)
    rr.folder=root/'sim'/version
    res=rr.task(s/100,z,d,1)
    file=root/'sim'/group/f'{z},{d},{s},1.json'
    file.parent.mkdir(exist_ok=True)
    file.write_text(json.dumps(res,ensure_ascii=False,indent=1),encoding='utf8')
    return [group,z,d,s,res['completed'],res['time'],res['home'],res['steady_yaw'],res['line'],res['error']]

class Floor:
    def __init__(self,gain,side_ms=200,asym=0.):
        self.gain=gain
        self.q=deque()
        self.delay=max(0.,(side_ms-35)*.001)
        self.asym=asym

    def response(self,sim,vx,vy,w):
        if self.gain:
            # body() already inverts the -1.45 wire conversion. The group
            # hold + transport in Rig contributes 15 + 20 ms on average.
            self.q.append((sim.now,it.body(sim.wheels)[1]))
            while len(self.q)>1 and self.q[1][0]<=sim.now-self.delay+1e-9:
                self.q.popleft()
            k=self.gain if self.gain>0 else 2+.5*math.sin(8*sim.now)
            vy=k*self.q[0][1]
        return vx,vy,w+self.asym*vx

    def measure(self,sim,p):
        return p

def zone(job):
    z,s,g,side_ms,phase=job
    set_seed(phase)
    t=it.t
    stops=t.mission.checkpoint_sequence(z)
    leg=fr.plan_fast(t.mission.corridors,t.field,t.route.pose_of(stops[-2]),t.route.pose_of(stops[-1]),
                     stops[-1].stage,.90,f429=True,speed_scale=s/100)
    part=leg.parts[-1]
    start=part.points[0]
    target=part.points[-1]
    single=fr.FastLeg(leg.stage,start,leg.goal,(part,),True)
    t.route.load_mission_definition=lambda _:NS(start_zones={z:NS(x=start.x,y=start.y,yaw_deg=math.degrees(start.yaw))},
             corridors=t.mission.corridors,checkpoint_sequence=lambda zone:stops[-1:])
    t.plan_fast=lambda *a,**kw:single
    it.HOME_TEST=Floor(g,side_ms)
    it.STRESS=1
    it.JITTER=True
    it.TIMING=1
    it.RPM_NOISE=.45
    it.UPDATE_MS=30
    os.environ['SCALE']=str(s/100)
    data=it.run([root/'sim'/version,'stock',30,z,200,phase,0,0,-1,0,0,0,.65,0,0,'sample'])
    sim=t.Plant.instance
    frames=[f for f in sim.frames[leg.stage] if 'predicted_mm' in f]
    path=root/'sim'/version/f'zone_{z}_{s}_{g}_{side_ms}_{phase}.csv'
    series=[]
    for f in frames:
        p=fr.Pose(*f['pose'])
        m=[1000*stopping_clearance(t.field,fr.Pose(*f[pose]),f[v],f429=True)
           for pose,v in [('pose','ops'),('board_pose','board_velocity'),('board_pose','command')]]
        series.append([f['tick_ms'],*(round(1000*(u-v),3) for u,v in zip(p[:2],target[:2])),
            round(math.degrees(p.yaw-target.yaw),3),round(1000*t.field.clearance(p),3),
            *[round(x,3) for x in m],
            *[round(x*1000,2) for k in ('ops','board_velocity','command') for x in f[k][:2]]])
    writecsv(path,'ms ex ey yaw clearance rk board cmd vx vy bx by ux uy',series)
    low=min((min(r[5:8]) for r in series),default=-1)
    return [*job,not data['error'] and len(data['stations'])==1,data['time'],data['home'],low,
            round(data['station'],3) if data['stations'] else '',round(data['yaw'],3) if data['stations'] else '',data['error']]

def perturb(job):
    z,d,s=job
    set_seed(5)
    it.HOME_TEST=Floor(0,asym=d)
    rr.folder=root/'sim'/version
    res=rr.task(s/100,z,200,1)
    sim=it.t.Plant.instance
    segments=[]
    for stage,leg in sim.plans.items():
        for i,part in enumerate(leg.parts):
            if part.kind not in ('line','reverse'):continue
            ticks=[q for q in sim.ticks if q[1:4]==(stage,3,i)]
            if not ticks:continue
            err=lambda q:abs(math.degrees(it.t.route.wrap(q[4][2]-part.points[0].yaw)))
            groups=[[],[],[]]
            for q in ticks:
                dist=math.hypot(q[4][0]-part.points[0].x,q[4][1]-part.points[0].y)
                if dist<=.10:groups[0].append(err(q))
                if .10<dist<part.length-.10:groups[1].append(err(q))
                if dist>=part.length-.10:groups[2].append(err(q))
            segments.append([z,d,s,stage,i,part.kind,*(round(max(x,default=0.),4) for x in groups),
                             round(err(ticks[-1]),4)])
    return [z,d,s,res['completed'],res['time'],res['home'],res['steady_yaw'],res['line'],res['station'],res['yaw'],res['error']],segments

def writecsv(path,fields,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.writer(f)
        wr.writerow(fields.split())
        wr.writerows(rows)

version=sys.argv[1] if __name__ in ('__main__','__mp_main__') else ''
def main():
    action=sys.argv[2]
    folder=root/'sim'/version
    folder.mkdir(parents=True,exist_ok=True)
    if action=='build':
        if len(sys.argv)>3: it.LOWER=Path(sys.argv[3]).resolve()
        it.build(folder)
        return
    if action=='asym':
        jobs=[(z,d,s) for s in (75,100) for d in (.085,-.085,.12,-.12) for z in (1,2)]
        with ProcessPoolExecutor(6) as pool:
            results=list(pool.map(perturb,jobs))
        rows=[q[0] for q in results]
        writecsv(folder/'asym.csv','zone disturbance speed done sec home_mm middle_peak_deg cte_mm station_mm yaw_deg error',rows)
        writecsv(folder/'segments.csv','zone disturbance speed stage part kind launch_deg middle_deg tail_deg exit_deg',
                 [line for q in results for line in q[1]])
        for row in rows: print(*row)
        return
    if action=='matrix':
        jobs=[('final',z,d,s) for d in (180,210,240) for s in (75,85,90,100) for z in (1,2)]
        jobs += [('repeat',z,d,100) for d in range(180,241,10) for z in (1,2)]
        with ProcessPoolExecutor(6) as pool:
            for row in pool.map(original,jobs): print(*row,flush=True)
        subprocess.run([sys.executable,'-B',str(root/'stats.py')],cwd=root,check=True)
        return
    if action=='extra':
        jobs=[(z,s,g,200,p) for g in (3.,3.5) for z in (1,2) for s in (75,100) for p in (5,15)]
        rows=[zone(j) for j in jobs]
        writecsv(folder/'extra.csv','zone speed gain side_ms phase done sec rk_min_mm exact_mm official_mm yaw_deg error',rows)
        print(len(rows),sum(r[5] for r in rows),min(r[8] for r in rows))
        return
    if action in ('zone','zoneall'):
        jobs=[(z,s,g,ms,p) for ms in ([200] if action!='zoneall' else [35,200])
              for g in ([1.5,2.,2.5,-1] if action=='zone' else [1.5,1.75,2.,2.25,2.5,-1])
              for z in (1,2) for s in ((75,100) if action=='zone' else (75,85,90,100))
              for p in ([5] if action=='zone' else [5,15])]
        if action=='zone':
            rows=[zone(j) for j in jobs]
        else:
            with ProcessPoolExecutor(6) as pool:
                rows=list(pool.map(zone,jobs))
        writecsv(folder/(action+'.csv'),'zone speed gain side_ms phase done sec rk_min_mm exact_mm official_mm yaw_deg error',rows)
        for r in rows:
            if action=='zone' or not r[5] or r[8]<6.5: print(*r)
        print('total',len(rows),'passed',sum(r[5] and r[8]>=6.5 for r in rows),'min',min(r[8] for r in rows))
        return
    raise ValueError(action)

if __name__=='__main__': main()
