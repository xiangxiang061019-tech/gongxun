"""Quarter-turn F429 street network. All poses in metres, map +Y upwards."""
import heapq
import itertools
import math
from dataclasses import replace
from functools import lru_cache

from .drive_plan import Pose, SWEEP_MARGIN, distance, in_body, projected_extents, wrap
from .fast_route import mounted_access
from .fast_route import FastLeg, HALF_PI as H, motion, _home_reference, route_margin, RAW_PIVOT_MARGIN
from .field_layout import locations, shapes, template, MATERIAL
from .ops_arc import stopping_clearance
from .rounded_track import CORNER_CLEARANCE

SLIDE_CAP = .160
SLIDE_BUDGET = .540  # includes both station portals, per uploaded leg
LIMITS = dict(line=(1.,1.95), slide=(.20,1.30), turn=(3.18,5.95), reverse=(.9,1.85))
ANGLES = (0.,H,math.pi,-H)


class Blocked(ValueError):
    def __init__(self, stage, detail, part=None, obstacle=None):
        self.detail = dict(stage=stage, reason=detail, part=part, obstacle=obstacle)
        super().__init__(f"{stage} · {detail}" + (f" · {obstacle}" if obstacle else ""))


def closest(field, pose):
    items = list(shapes(field.layout))
    geo = template()
    items += [(f"禁行区 {j+1}",rect,0) for j,rect in enumerate(geo["no_drive"])]
    items += [(k,MATERIAL[k],0) for k in ("rough","storage")]
    x,y,a = pose
    ex, ey = (v*1000 for v in projected_extents(field, a))
    x,y = x*1000,y*1000
    near = [(min(x-ex,2400-x-ex,y-ey,2400-y-ey),"外墙")]
    for name,(l,b,r,t),radius in items:
        dx = abs((l+r)/2-x)-ex
        dy = abs((b+t)/2-y)-ey
        if radius:
            gap=math.hypot(max(0,dx),max(0,dy))-radius
        else:
            gap=max(dx-(r-l)/2,dy-(t-b)/2)
        near.append((gap,name))
    gap,name=min(near)
    return name if gap<35 else "实时占据栅格"


def narrowest(field,p):
    n=max(1,math.ceil((p.length*field.radius if p.kind=="turn" else p.length)/.005))
    samples=(p.point_at(j*p.length/n) for j in range(n+1))
    return min((field.clearance(pt),pt) for pt in samples)


def segment(a,b,kind,scale,reverse=.90):
    if kind=="zone":
        limit,accel=(.121,.464) if b.y<.2 else (.24,.95)
    else:
        limit,accel=LIMITS[kind]
    if kind=="slide" and b.x>2.05 and b.x>a.x:
        limit,accel=.106,.52
    if kind=="reverse":
        limit=reverse
    return motion(kind,(a,b),limit*scale,accel*scale**2)


def shift(a,b):
    x,y=in_body(b.x-a.x,b.y-a.y,a.yaw)
    if abs(wrap(b.yaw-a.yaw))>1e-6:
        if distance(a,b)>1e-7 or abs(abs(wrap(b.yaw-a.yaw))-H)>1e-6:
            raise ValueError("仅支持定心直角转向")
        return "turn"
    if abs(x)<1e-7 and abs(y)<=SLIDE_CAP+1e-8:
        return "slide"
    if abs(y)<1e-7 and x>0:
        return "line"
    if abs(y)<1e-7 and x<0 and max(a.y,b.y)<=.39:
        return "reverse"
    raise ValueError("无法用短横移或正交直线连接")


def steps(points,scale,reverse):
    return [segment(a,b,shift(a,b),scale,reverse) for a,b in itertools.pairwise(points)
            if distance(a,b)>1e-7 or abs(wrap(a.yaw-b.yaw))>1e-7]


class BrakingMonitor:
    """Check the approach envelope before upload. Actual RK vetoes stay independent."""
    def __init__(self,field):
        self.field=field

    def _access_pivot(self, leg, i, part):
        # Only the exact mounted entry/exit pivot may depart from 90°.
        alpha = getattr(self.field, "ops_mount_yaw_deg", 0.)
        home = leg.stage == "RETURN_TO_START"
        if (not alpha or part.kind != "turn" or (not home and leg.stage != "QR_SCAN")
                or i != (len(leg.parts)-3 if home else 2)):
            return False
        right = (leg.goal if home else leg.start).x > 1.2
        bottom = self.field.layout["docks"]["bottom_y_mm"]*.001
        _, _, lane, gate = mounted_access(right, bottom, alpha, home=home)
        return part.points == ((gate, lane) if home else (lane, gate))

    def check(self,leg):
        if (not 1<=len(leg.parts)<=24 or leg.parts[-1].final or
                sum(p.length for p in leg.parts if p.kind=="slide")>SLIDE_BUDGET+1e-8):
            raise Blocked(leg.stage,"段数或累计横移超限")
        for i,p in enumerate(leg.parts):
            a,b=p.points
            if p.kind=="zone":
                if p.length>.20 or (i!=0 and i!=len(leg.parts)-1):
                    raise Blocked(leg.stage,"启停区连接超过协议限制",i)
            elif not self._access_pivot(leg, i, p) and p.kind!=shift(a,b):
                raise Blocked(leg.stage,"段方向不符合 F429 限制",i)
            if p.kind=="turn":
                if (getattr(self.field,"ops_mount_yaw_deg",0.) and a.y<=.30
                        and (a.x<=.30 or a.x>=2.10)):
                    raise Blocked(leg.stage,"禁止在启停框内原地转向",i)
                direction=(0,0,math.copysign(1,wrap(b.yaw-a.yaw)))
            else:
                dx,dy=in_body(b.x-a.x,b.y-a.y,a.yaw)
                direction=(dx/p.length,dy/p.length,0)
            # Calculate the allowable speed while approaching a stop, with
            # the same 150 ms command queue and three decelerations as RK.
            decel=min(acc/abs(v) for v,acc in zip(direction,(1.60,.95,5.0)) if abs(v)>1e-8)
            n=max(4,math.ceil(p.length/(.12 if p.kind=="turn" else .040)))
            for j in range(n+1):
                s=p.length*j/n
                v=min(p.speed_at(s), math.sqrt((decel*.15)**2+2*decel*(p.length-s))-decel*.15)
                q=p.point_at(s)
                if stopping_clearance(self.field,q,tuple(v*d for d in direction),f429=True)<SWEEP_MARGIN:
                    raise Blocked(leg.stage,"刹停预测净空不足",i,closest(self.field,q))


def _direct(stage, a, b):
    # The long axes always pass through the centre of the 400 mm lanes.
    if stage=="QR_SCAN":
        return [a,a._replace(y=b.y),Pose(a.x,b.y,0.),b]
    if stage=="RAW_PICK_1":
        return [a,Pose(b.x,a.y,0.),Pose(b.x,a.y,H),b]
    if stage.startswith("ROUGH"):
        mid=a._replace(y=1.2)
        if a.y>1.200001:
            return [a,a._replace(yaw=math.pi),a._replace(yaw=-H),mid._replace(yaw=-H),
                    mid._replace(yaw=math.pi),b._replace(yaw=math.pi),b]
        return [a,mid,mid._replace(yaw=math.pi),b._replace(yaw=math.pi),b]
    if stage.startswith("STORAGE"):
        return [a,a._replace(yaw=0.),Pose(1.2,1.2,0.),Pose(1.2,1.2,H),b._replace(yaw=H),b]
    if stage=="RAW_PICK_2":
        q=Pose(b.x,1.2,0.)
        return [a,a._replace(yaw=-H),Pose(1.2,1.2,-H),Pose(1.2,1.2,0.),q,
                q._replace(yaw=-H),b._replace(yaw=-H),b._replace(yaw=0.),b] if b.y<1.2 else [
                a,a._replace(yaw=-H),Pose(1.2,1.2,-H),Pose(1.2,1.2,0.),q,q._replace(yaw=H),b]
    raise ValueError(stage)


def _portals(field, actual, goal, stage, scale, reverse=.90):
    loc=locations(field.layout)
    scan,raw,rough,store=(loc[k] for k in ("QR_SCAN","RAW_PICK","ROUGH","STORAGE"))
    right=(actual if stage=="QR_SCAN" else goal).x>1.2
    zone=Pose(2.25 if right else .15,.15,H)
    inner=Pose(2.16 if right else .24,.30,H)
    alpha = getattr(field, "ops_mount_yaw_deg", 0.)
    mounted = alpha and stage in ("QR_SCAN", "RETURN_TO_START")
    if mounted:
        zone,inner,lane,gate = mounted_access(right,scan.y,alpha,home=stage=="RETURN_TO_START")
    rg=raw if all(field.permits(raw,raw._replace(yaw=h),RAW_PIVOT_MARGIN)
                  for h in (0., math.pi)) else raw._replace(x=2.05)
    fg,sg=rough,store
    if stage=="QR_SCAN":
        start,end,a,b=zone,scan,inner,scan
    elif stage=="RAW_PICK_1":
        start,end,a,b=scan,raw,scan,rg
    elif stage.startswith("ROUGH"):
        start,end,a,b=raw,rough,rg,fg
    elif stage.startswith("STORAGE"):
        start,end,a,b=rough,store,fg,sg
    elif stage=="RAW_PICK_2":
        start,end,a,b=store,raw,sg,rg
    elif stage=="RETURN_TO_START":
        start,end,a,b=store,zone,sg,inner
    else:
        raise ValueError("未知工位")
    if distance(end,goal)>1e-6 or abs(wrap(end.yaw-goal.yaw))>1e-6:
        raise Blocked(stage,"工位与当前场地版本不符")
    first=([segment(start,a,"zone",scale)] if start==zone else steps([start,a],scale,.9))
    last=([segment(b,_home_reference(zone),"zone",scale)] if end==zone else steps([b,end],scale,.9))
    if mounted and stage=="QR_SCAN":
        first += [segment(inner,lane,"line",scale), segment(lane,gate,"turn",scale)]
        a = gate
    elif mounted:
        last = [segment(gate,lane,"turn",scale), segment(lane,inner,"reverse",scale,reverse)] + last
        b = gate
    return start,a,b,first,last


def plan(field,actual,goal,stage,reverse,scale):
    start,a,b,pre,post=_portals(field,actual,goal,stage,scale,reverse)
    if distance(start,actual)>.015 or abs(wrap(start.yaw-actual.yaw))>math.radians(2):
        raise Blocked(stage,"实际起点不在连接窗口")
    def checked(parts,detour):
        leg=FastLeg(stage,start,goal,tuple(pre+parts+post),True,detour)
        leg.validate(field,actual)
        BrakingMonitor(field).check(leg)
        return leg
    y=field.layout["docks"]["bottom_y_mm"]*.001
    if stage=="RETURN_TO_START":
        if getattr(field,"ops_mount_yaw_deg",0.):
            y=b.y
        angle=0. if b.x>1.2 else math.pi
        route=[a,a._replace(yaw=-H),Pose(1.2,y,-H),Pose(1.2,y,angle),Pose(b.x,y,angle)]
        if not getattr(field, "ops_mount_yaw_deg", 0.):
            route += [Pose(b.x,y,H),b]
    elif stage=="QR_SCAN" and getattr(field,"ops_mount_yaw_deg",0.):
        route=[a,b._replace(y=a.y),b]
    else:
        route=_direct(stage,a,b)
    direct=[]
    try:
        direct=steps(route,scale,reverse)
        return checked(direct,False)
    except ValueError as e:
        reason=str(e)
    # Do not route around the fixed wall connectors.
    for j,p in enumerate(pre+direct+post):
        margin=route_margin(field,stage,p)
        if not field.permits(*p.points,margin):
            _,q=narrowest(field,p)
            failure=Blocked(stage, f"第 {j+1} 段 {p.kind} 受阻", j,closest(field,q))
            if p in pre+post:
                raise failure
            break
    else:
        failure=Blocked(stage,reason)
    for name,pt in (("入口",a),("终点",b)):
        if field.clearance(pt)<CORNER_CLEARANCE:
            # With no outgoing portal (e.g. QR) the blocked goal belongs
            # to the final approach, not to a fictitious extra segment.
            parts = pre + direct + post
            j = 0 if pt == a else max(0, min(len(pre+direct), len(parts)-1))
            kind = parts[j].kind if parts else "access"
            raise Blocked(stage, f"第 {j+1} 段 {kind} {name}被封锁", j, closest(field,pt))
    remaining=SLIDE_BUDGET-sum(p.length for p in pre+post if p.kind=="slide")
    path=search(field,a,b,scale,reverse,remaining,24-len(pre+post))
    if path is None:
        raise Blocked(stage,"无可行绕行 · "+failure.detail["reason"],failure.detail["part"],failure.detail["obstacle"])
    return checked(path,True)


def search(field,start,end,scale,reverse,budget,capacity):
    """A* on oriented junctions. Only pivots and axial moves are road edges.

    Keep non-dominated labels so a fast path cannot consume a resource
    needed to finish. Axis-aligned hull tests are exact for translations.
    """
    d=field.layout
    bottom=.001*d["docks"]["bottom_y_mm"]
    loc=locations(d)
    xs=sorted({.24,.35,loc["ROUGH"].x,1.2,loc["RAW_PICK"].x,2.16,start.x,end.x,loc["QR_SCAN"].x})
    ys={.30,bottom,1.2,loc["STORAGE"].y,2.05,start.y,end.y}
    mounted = getattr(field, "ops_mount_yaw_deg", 0.)
    if mounted:
        # At large offsets the rotated shell can spend the 25 mm street
        # reserve at y=370. Keep a second open-lane option for the search.
        ys.add(.34)
    ys=sorted(ys)
    @lru_cache(None)
    def clear(a,b):
        if a.yaw!=b.yaw:
            if mounted and a.y <= .30 and (a.x <= .30 or a.x >= 2.10):
                return False
            return field.permits(a,b,route_margin(field,"",segment(a,b,"turn",scale)))
        x,y=(a.x+b.x)/2,(a.y+b.y)/2
        hx,hy=field.half_x,field.half_y
        if getattr(field, "ops_mount_yaw_deg", 0.):
            # The swept AABB is conservative for the rotated shell. All
            # accepted edges also undergo the oriented final sweep.
            hx,hy=projected_extents(field,a.yaw)
        elif abs(a.yaw)==H:
            hx,hy=hy,hx
        hx+=.5*abs(a.x-b.x)
        hy+=.5*abs(a.y-b.y)
        if min(x-hx-field.x0,field.x1-x-hx,y-hy-field.y0,field.y1-y-hy)<CORNER_CLEARANCE:
            return False
        for ox,oy,rx,ry in field.boxes:
            dx=abs(x-ox)-hx-rx
            dy=abs(y-oy)-hy-ry
            if dx<CORNER_CLEARANCE and dy<CORNER_CLEARANCE and math.hypot(
                    max(dx,0),max(dy,0))<CORNER_CLEARANCE:
                return False
        return True

    @lru_cache(None)
    def links(p):
        h=ANGLES.index(p.yaw)
        vertical=h%2
        def along(k):
            return p._replace(y=k) if vertical else p._replace(x=k)
        out=[]
        for turn in (-1,1):
            q=p._replace(yaw=ANGLES[(h+turn)%4])
            if clear(p,q):
                out.append((q,(segment(p,q,"turn",scale),)))
        for x in (ys if vertical else xs):
            q=along(x)
            if distance(p,q)<.028:
                continue
            direction=in_body(q.x-p.x,q.y-p.y,p.yaw)[0]
            if direction<0 and max(p.y,q.y)>.39:
                continue
            if not clear(q,q):
                continue
            if clear(p,q):
                out.append((q,tuple(steps([p,q],scale,reverse))))
                continue
        return out

    serial=itertools.count()
    queue=[]
    labels={}
    def push(p,cost,used,route):
        if used>budget+1e-8 or len(route)>capacity:
            return
        key=(p,route[-1].kind if route else "")
        row=(cost,round(used,8),len(route))
        best=labels.setdefault(key,[])
        if any(t<=cost and s<=row[1] and k<=len(route) for t,s,k in best):
            return
        best[:]=[v for v in best if not all(x<=y for x,y in zip(row,v))]
        best.append(row)
        floor=(abs(p.x-end.x)+abs(p.y-end.y))/scale+abs(wrap(p.yaw-end.yaw))/(3.18*scale)
        heapq.heappush(queue,(cost+floor,next(serial),key,row,route))
    push(start,0.,0.,())
    while queue:
        _,_,key,row,route=heapq.heappop(queue)
        if row not in labels[key]:
            continue
        p,prior=key
        if p==end:
            return list(route)
        for q,actions in links(p):
            if prior and prior==actions[0].kind and prior!="turn":
                continue
            cost=sum(a.duration+.08+(.20 if a.kind=="turn" else 0) for a in actions)
            used=sum(a.length for a in actions if a.kind=="slide")
            push(q,row[0]+cost,row[1]+used,route+actions)
    return None
