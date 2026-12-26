"""Read-only preview and compare-and-swap layout commits on the mission node."""
import json
import math
import time
from .field_layout import (bind_mission, default_layout, revision, save_layout,
                           validate_layout)
from .drive_plan import Pose, distance
from .detour_route import Blocked, narrowest
from .fast_route import plan_fast
from .mission_definition import ops_start, ops_sequence
from .ops_startup import refresh_geometry

SERVICE = "/r1/mission/field_layout"
SCALES = (.75,.85,.90,.95,1.)


# Per-primitive time above the ideal trapezoid in the 200 ms trim rig.
# Display only. Nothing from the ETA is fed back into the retimer or the board.
_OVERHEAD = {
    "turn": (-.018,.004,.014,.028), "line": (.297,.341,.385,.498),
    "reverse": (.332,.389,.423,.627), "slide": (.042,.073,.086,.104),
    "zone": (.494,.578,.617,.677),
}


def estimate(leg,scale):
    index=SCALES.index(scale)
    # Interpolate the 95% display estimate between the two measured columns.
    def overhead(kind):
        vals = _OVERHEAD[kind]
        return (vals[2]+vals[3])*.5 if scale == .95 else vals[min(3,index)]
    return leg.duration + .136 + sum(overhead(p.kind) for p in leg.parts)


def checkpoint_pose(item):
    return Pose(item.x,item.y,math.radians(item.yaw_deg))


def mm(p):
    return [round(p.x*1000,3),round(p.y*1000,3),round(math.degrees(p.yaw),3)]


def preview(field,mission,zone,scale,reverse=.90):
    if type(zone)!=int or zone not in (1,2) or type(scale) not in (int,float) or scale not in SCALES:
        raise ValueError("启停区或预览速度无效")
    details,legs=[],[]
    total=seconds=0.
    minimum=math.inf
    worst=None
    alpha = getattr(field, "ops_mount_yaw_deg", 0.)
    start=checkpoint_pose(ops_start(mission.start_zones[zone], alpha))
    for stop in ops_sequence(mission.checkpoint_sequence(zone), alpha):
        goal=checkpoint_pose(stop)
        try:
            leg=plan_fast(mission.corridors,field,start,goal,stop.stage,reverse,
                          f429=True,speed_scale=scale)
        except ValueError as exc:
            why=exc.detail if isinstance(exc,Blocked) else dict(stage=stop.stage,reason=str(exc))
            return dict(ok=False,feasible=False,error=str(exc),conflict=why,legs=[],
                        zone=zone,scale=scale),[]
        parts=[]
        for idx,p in enumerate(leg.parts):
            gap,pt=narrowest(field,p)
            if gap<minimum:
                minimum=gap
                worst=dict(stage=leg.stage,part=idx,pose=mm(pt),mm=round(gap*1000,3))
            parts.append(dict(kind=p.kind,start=mm(p.points[0]),end=mm(p.points[-1]),
                              min_mm=round(gap*1000,3),peak=round(p.peak,5),
                              accel=round(p.acceleration,6),final=p.final))
        length=sum(distance(*p.points) for p in leg.parts)
        total+=length
        eta=estimate(leg,scale)
        seconds+=eta
        details.append(dict(stage=stop.stage,name=stop.name,goal=mm(goal),parts=parts,
                            detour=leg.detour,length_mm=round(length*1000),seconds=round(eta,2),
                            min_mm=min(p["min_mm"] for p in parts)))
        legs.append(leg)
        start=goal
    if len(legs)!=8:
        raise ValueError("配置必须包含完整八站")
    return dict(ok=True,feasible=True,zone=zone,scale=scale,legs=details,ops_mount_yaw_deg=alpha,
                length_mm=round(total*1000),seconds=round(seconds,2),minimum=worst),legs


def transaction(node, request):
    """Serialize with both goal acceptance and the alignment bench, never enable motion."""
    from .mission_node import STATE_RUNNING, STATE_WAITING_QR, STATE_SELECTED
    with node._mission_lock:
        if (node._selection_busy or node._mission_start_pending or node._bench_busy or
                node.state in (STATE_RUNNING,STATE_WAITING_QR) or node.drive.segment_client._token):
            return dict(ok=False,status=409,error="任务、工位操作或规划正在执行")
        node._selection_busy=True
    try:
        mode=request["action"]
        if mode not in ("save","reset","replan"):
            raise ValueError("未知地图操作")
        write=mode!="replan"
        if write and request.get("revision")!=revision(node.drive.layout):
            return dict(ok=False,status=409,error="场地已变更，请重新读取")
        data=validate_layout(default_layout() if mode=="reset" else request["layout"])
        zone=request["zone"]
        scale=node.drive.f429_speed_scale if write else request.get("scale",node.drive.f429_speed_scale)
        if node._static_map is None:
            raise ValueError("等待标准地图")
        refresh_geometry(node)
        field=node.drive.nominal_field(node._static_map,layout=data)
        mission=bind_mission(node.mission,data)
        result,legs=preview(field,mission,zone,scale,node.drive.ops_qr_reverse_speed)
        result.update(layout=data,active_scale=node.drive.f429_speed_scale,saved=False)
        if write and legs:
            if time.monotonic()>request["expires"]:
                return dict(ok=False,status=409,error="本次规划已超时，未写入")
            save_layout(data)
            node.mission=mission
            node.drive.layout=data
            node.drive.field=field
            node.drive._sweep_cache={}
            node._bench.invalidate()
            node.selected_zone=zone
            node.state=STATE_SELECTED
            node.stage="PLANNED"
            node.current_index=0
            node.total=len(legs)
            node.target=None
            node._distance_remaining=math.nan
            node._store_route(legs)
            result.update(saved=True,revision=revision(data))
        return result
    finally:
        with node._mission_lock:
            node._selection_busy=False


def field_request(node, req, response):
    # Dedicated parameter transaction endpoint, no global ROS parameters changed.
    try:
        (p,)=req.parameters
        if p.name!="field_layout" or p.value.type!=4:
            raise ValueError("场地请求缺少 JSON 字符串")
        doc=json.loads(p.value.string_value)
        if not isinstance(doc,dict):
            raise ValueError("场地请求格式无效")
        result=transaction(node,doc)
    except Exception as exc:
        node.get_logger().error(f"场地规划失败 {exc}")
        result=dict(ok=False,status=400,error=str(exc))
    response.result.successful=result["ok"]
    response.result.reason=json.dumps(result,ensure_ascii=False,allow_nan=False)
    return response
