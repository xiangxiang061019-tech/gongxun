"""Exercise the HTTP handler through the mission service without a ROS graph or motion client."""
from types import SimpleNamespace as NS
import threading
import json
import io
import pytest
from r1_ui.bridge_node import Handler
from r1_ui import field_api as api
from r1_mission import field_layout as fl
from r1_mission import field_planning as fp
from r1_mission.mission_node import STATE_RUNNING, STATE_WAITING_QR


@pytest.fixture()
def route(tmp_path,monkeypatch):
    path=tmp_path/"r1_mission"/"field_layout.json"
    monkeypatch.setattr(fl,"config_path",lambda:path)
    bridge=NS(_lock=threading.RLock(),mission_status=NS(running=False),
              selected_zone=1,_arm_segment_token=None,station_controls=NS(http=threading.Lock(),active=False),
              mission_document=dict(checkpoints=[dict(stage="QR_SCAN"),dict(stage="RAW_PICK_2")]))
    drive=NS(layout=fl.load_layout(),segment_client=NS(_token=0),f429_speed_scale=.75,
             ops_qr_reverse_speed=.90,nominal_field=lambda _,layout:fl.dynamic_field(layout))
    api.sync(bridge,drive.layout)
    saved=[]
    node=NS(_mission_lock=threading.Lock(),state=0,_bench_busy=False,_selection_busy=False,
            _mission_start_pending=False,_bench=NS(anchor=None,invalidate=lambda:None),_static_map=True,
            drive=drive,mission=fl.standard_mission(),_store_route=saved.append,get_logger=lambda:NS(error=lambda *_:None))

    def transport(b,body):
        p=NS(name="field_layout",value=NS(type=4,string_value=json.dumps(body)))
        return json.loads(fp.field_request(node,NS(parameters=[p]),NS(result=NS())).result.reason)
    monkeypatch.setattr(api,"rpc",transport)
    def call(endpoint,body=None):
        h=object.__new__(Handler)
        h.path="/api/field/"+endpoint
        h.bridge=bridge
        replies=[]
        h._send_json=lambda data,status=200:replies.append((status,json.loads(json.dumps(data,allow_nan=False))))
        if body is None:
            h.do_GET()
        else:
            raw=json.dumps(body).encode()
            h.headers={"Content-Length":len(raw)}
            h.rfile=io.BytesIO(raw)
            h.do_POST()
        assert len(replies)==1
        return replies[0]
    return call,bridge,node,path,saved


def test_edit_preview_commit_reset(route):
    call,b,n,path,saved=route
    status,r=call("layout")
    assert status==200 and not path.exists()
    d=r['layout']
    d['obstacles']=[dict(id="P1",x_mm=1640,y_mm=1200)]
    d["qr"]["center_x_mm"]=1300
    d["turntable"]["center_y_mm"]=1100
    body=dict(layout=d,zone=2,scale=1.,revision=r['revision'])
    status,preview=call("replan",body)
    assert status==200 and preview["feasible"] and preview["scale"]==1.
    assert len(preview["legs"])==8 and any(l["detour"] for l in preview["legs"])
    assert not saved and not path.exists()
    status,commit=call("layout",body)
    assert status==200 and commit["saved"] and len(saved)==1 and len(saved[0])==8
    assert commit['scale']==.75 and n.selected_zone==2
    assert b.layout==n.drive.layout==fl.load_layout()
    assert b.mission_document["checkpoints"][0]['x']==1.3
    assert n.mission.checkpoint_sequence(2)[1].y==1.1
    assert call("layout",body)[0]==409
    d["obstacles"].clear()
    assert call("layout",dict(layout=d))[1]["saved"] and not fl.load_layout()["obstacles"]
    assert call("reset",{})[1]["saved"] and fl.load_layout()==fl.default_layout()


@pytest.mark.parametrize("x,y,stage",[(2050,1200,"RAW_PICK_1"),(1200,1982,"STORAGE_1"),(1200,370,"QR_SCAN")])
def test_sealed_portal_returns_no_path(route,x,y,stage):
    call,b,n,path,saved=route
    d=fl.default_layout()
    d['obstacles']=[dict(id="closed",x_mm=x,y_mm=y)]
    for op in ("layout","replan"):
        status,r=call(op,dict(layout=d))
        assert status==200 and not r['feasible'] and r['legs']==[]
        assert r['conflict']['obstacle']=='closed' and r['conflict']['stage']==stage
        assert '第 ' in r['error'] and r['conflict']['part'] is not None
        if stage=='QR_SCAN':
            assert r['conflict']['part']==3
    assert not path.exists() and not saved


def test_running_and_concurrent_guards(route):
    call,b,n,path,saved=route
    for obj,k,v in [(b.mission_status,'running',True),(n,'state',STATE_RUNNING),
                    (n,'state',STATE_WAITING_QR),(n,'_bench_busy',True),(n,'_mission_start_pending',True),
                    (n,'_selection_busy',True),(n.drive.segment_client,'_token',5),(b.station_controls,'active',True)]:
        prior=getattr(obj,k)
        setattr(obj,k,v)
        for action in ('replan','layout','reset'):
            assert call(action,dict(layout=fl.default_layout()))[0]==409
        assert call('layout')[0]==200
        setattr(obj,k,prior)
    assert call('layout',dict(layout={}))[0]==400
    assert call('replan',dict(scale=True))[0]==400
    assert not path.exists() and not saved
