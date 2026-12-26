"""No publishers or motion clients. The mission service is the sole writer."""
from copy import deepcopy
import json
import math
import time
from r1_mission.field_layout import load_layout, revision, locations, template, validate_layout
from r1_mission.field_planning import SERVICE, SCALES


def connect(bridge):
    from rcl_interfaces.srv import SetParametersAtomically
    bridge.layout_client=bridge.create_client(SetParametersAtomically, SERVICE, callback_group=bridge.group)
    sync(bridge,load_layout())


def sync(bridge,d):
    field=deepcopy(template())
    x=d["qr"]["center_x_mm"]
    t=d["turntable"]
    field["stations"]["qr"].update(rect=[x-150,0,x+150,25],blocked_rect=[x-150,0,x+150,25])
    field["stations"]["turntable"].update(center=[t["center_x_mm"],t["center_y_mm"]],
                                         diameter_mm=t["diameter_mm"])
    field.update(obstacles=d["obstacles"],revision=revision(d))
    points=locations(d)
    with bridge._lock:
        for cp in bridge.mission_document.get("checkpoints",[]):
            p=points.get(cp["stage"].rstrip("_12"))
            if p:
                cp.update(x=p.x,y=p.y,yaw_deg=math.degrees(p.yaw))
        bridge.field_document=field
        bridge.layout=d
        # Publish a second revision after the service response. The ROS path
        # callback may have run before the new drawable geometry was available.
        bridge.plan_revision=getattr(bridge,"plan_revision",0)+1
        bridge.layout_plan=None


def read(bridge):
    with bridge._lock:
        cached=getattr(bridge,"layout_plan",None)
        if cached and cached["zone"]!=bridge.selected_zone:
            cached=None
        return dict(ok=True,layout=bridge.layout,revision=revision(bridge.layout),plan=cached,
                    geometry=template(),zone=bridge.selected_zone or 1)


def rpc(bridge,doc):
    from rcl_interfaces.srv import SetParametersAtomically
    from rcl_interfaces.msg import Parameter, ParameterValue
    payload=Parameter(name="field_layout",value=ParameterValue(
        type=4,string_value=json.dumps(doc,ensure_ascii=False,allow_nan=False)))
    res=bridge._call_service(bridge.layout_client,SetParametersAtomically.Request(parameters=[payload]),16.)
    return json.loads(res.result.reason)


def post(bridge,action,body):
    with bridge._lock:
        if getattr(bridge.mission_status,"running",False) or bridge._arm_segment_token:
            return dict(ok=False,status=409,error="任务执行中，禁止更改场地")
        version=revision(bridge.layout)
    if action not in ("save","replan","reset"):
        raise ValueError("未知场地请求")
    if action!="replan" and body.get("revision",version)!=version:
        return dict(ok=False,status=409,error="另一终端更新了场地，请重新读取")
    zone=body.get("zone",bridge.selected_zone or 1)
    if type(zone)!=int or zone not in (1,2):
        raise ValueError("启停区只能为 1 或 2")
    doc=dict(action=action,zone=zone,revision=version,expires=time.monotonic()+14.)
    if action!="reset":
        doc["layout"]=validate_layout(body.get("layout",bridge.layout if action=="replan" else None))
    if action=="replan" and "scale" in body:
        if type(body["scale"]) not in (int,float) or body["scale"] not in SCALES:
            raise ValueError("速度档位无效")
        doc["scale"]=body["scale"]
    result=rpc(bridge,doc)
    if result.get("saved"):
        sync(bridge,result["layout"])
        with bridge._lock:
            bridge.layout_plan={k:v for k,v in result.items() if k!="layout"}
    return result
