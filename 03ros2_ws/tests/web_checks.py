"""Exercise the shipping DOM, styles and client logic in a real offline Chromium renderer."""

from __future__ import annotations
import base64
import html
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import uuid

from r1_base.protocol import Frame, pack
from r1_mission.route import preview
from r1_mission.field_layout import default_layout
from r1_mission.commission import ACTIONS
from match_replay import config

ROOT = Path(__file__).resolve().parents[1]
STATIC = ROOT / "03ros2_ws/src/r1_ui/r1_ui/static"
VIEWPORTS = ((1440, 960), (1024, 600), (768, 1024), (390, 844), (360, 800))


def fixture():
    cfg = config(40.0, gate=75.0).display()
    cfg.update(tray_slot=1, hand_eye=True, extrinsic=True)
    route = preview(default_layout(), 1, 1.0).document
    m = dict(
        run_id=7,
        zone=1,
        speed_scale=1.0,
        phase="待机",
        elapsed_s=0.0,
        running=False,
        pose_valid=False,
        stage="",
        route_revision=route["route_revision"],
        detail="已生成路线，等待发车",
    )
    state = Frame(
        "ROBOT_STATE",
        2,
        pack(
            "ROBOT_STATE",
            tick_ms=110,
            z_stat=82,
            x_stat=82,
            r_stat=82,
            z_cmm=13400,
            x_cmm=0,
            r_cdeg=9000,
            ops_epoch_id=3,
            ops_age_ms=10,
            grip_flags=11,
            tray_flags=11,
            wheel_fault_mask=240,
            scale_x_x10000=10000,
            scale_y_x10000=10000,
        ),
    ).fields()
    state.update(received_ns=1200000000)
    labels = [
        "01OPS-V3.1",
        "F429-V6.2",
        "电机与双舵机",
        "限位与旋转门槛",
        "相机与零拷贝",
        "光学与手眼",
    ]
    rows = [
        dict(ok=True, label=k, detail=v)
        for k, v in zip(
            labels,
            (
                "100.0 Hz · ZUPT · 零偏 (12, 23) mdps",
                "50.0 Hz · EKF 17 µs · RLS 1/1/1",
                "四轮在线静止 · 机械臂已回零",
                "Z 144.7 · X 77.4 · 旋转 Z ≥ 75 mm",
                "主相机已锁定 · 扫码相机按需启用",
                "内参、三环外参、手眼、工作 Z 与示教完整",
            ),
        )
    ]
    return dict(
        actions=sorted(ACTIONS),
        config=dict(
            config=cfg,
            session=dict(boards=12, fixes=4),
            cameras={},
            preflight=dict(ok=True, stamp_ns=100, checks=rows),
        ),
        route=dict(route=route),
        live=dict(
            mission=m,
            connected=True,
            state=state,
            now_ns=1200200000,
            diag=dict(r_safe_z_cmm=7500, r_backlash_cdeg=0, x_backlash_cmm=0),
            progress=dict(run_id=7, completed=0),
        ),
    )


INIT = r"""
const faults=[],requests=[],drafts=[];let releaseDraft;
window.onerror=(msg,src,line)=>faults.push(String(msg)+' line '+line);
window.onunhandledrejection=e=>faults.push(String(e.reason));
window.EventSource=class{
 constructor(path){if(path!=='/api/live')throw Error(path);window.events=this}
 emit(){this.onmessage({data:JSON.stringify(fixture.live)})}
};
window.fetch=async(path,opts)=>{
 const body=JSON.parse(opts.body||'{}');
 const response=key=>({ok:true,json:async()=>JSON.parse(JSON.stringify({ok:true,...key}))});
 if(opts.method==='POST'){
  if(opts.headers['X-R1-Client']!=='web')throw Error('client missing');
  if(path==='/api/route/preview'){
    drafts.push(body);
    if(drafts.length===1)await new Promise(r=>releaseDraft=r);
    return response({preview:fixture.route.route,plan_ms:37});
  }
  requests.push({path,...body});
   if(body.op==='measure_release')return response({data:{token:'one',ring:body.ring,offset_mm:.65,
        dx_mm:.6,dy_mm:-.25,delta_x_mm:.15,delta_r_deg:.22,suggested:{dx_mm:.15,dr_deg:.22}}});
   if(body.op==='measure_backlash'||body.op==='backlash'){
     const auto=body.op==='measure_backlash';
     const r=auto ? .35 : body.r_backlash_deg,x=auto ? .21 : body.x_backlash_mm;
     Object.assign(fixture.config.config,{r_backlash_deg:r,x_backlash_mm:x});
     const feedback={r_backlash_cdeg:Math.round(r*100),x_backlash_cmm:Math.round(x*100)};
     Object.assign(fixture.live.diag,feedback);
     return response({data:feedback});
   }
   return response({data:{ok:true}});
 }
 if(path==='/api/runs')return response({runs:[{id:'17768912',run_id:27,status:'aborted',jpeg:true,
    started_utc:'2026-01-02T03:04:05Z',slowest:'RAW_PICK_1',detail:'离线界面示例',totals:{total_s:38.42,overlap_s:2,other_s:.8},
    stages:fixture.route.route.legs.map((l,i)=>({stage:l.stage,drive_s:.25,axes_s:2.5,wait_s:i===1?10.64:.54,grip_s:.4,
       total_s:i===1?13.64:3.54,overlap_s:.25,other_s:.1,windows:2,onsets:1,
       vision:[{rms_px:.23,std_px:.055,max_mm:.13,reference:i===2?'before_drop':'paper',ring_offset_mm:[i===2?null:.32,.56,.27]}],ops:[{dx_mm:.31,dy_mm:.3,dyaw_deg:.05}]}))}]});
 if(path==='/api/route')return response(fixture.route);
 if(path==='/api/config')return response(fixture.config);
 throw Error('unexpected '+path);
};
"""
TEST = r"""
async function browserCheck(){
 const must=(expr,why)=>{if(!expr)throw Error(why)};
 const later=()=>new Promise(r=>setTimeout(r,8));
 const output=$('test-result');
 try{
  window.events.emit();await later();
  const ids=all('[id]').map(b=>b.id);
  must(new Set(ids).size===ids.length,'duplicate DOM identifier');
  must($('legs').children.length===8 && $('checks').children.length===6,'circuit');
   must($('flySwitch').getAttribute('aria-pressed')==='true'&&$('flyNote').textContent.includes('备用停靠点'),'flyby');
   must($('runRows').children.length===8&&$('runRows').textContent.includes('2 环偏心 0.56')&&
        $('runRows').textContent.includes('加工回观 · 1 环遮挡，未实测') &&
        $('runImage').href.endsWith('/api/runs/17768912/last.jpg'),'run review');
  const box=el=>el.getBoundingClientRect();
  const fit=()=>{
   must(document.documentElement.scrollWidth<=innerWidth+1,'width '+view);
   for(const el of all('button,input,select,nav a,canvas')){
    const r=box(el);if(r.width===0||!r.height)continue;
    must(r.left>=-1&&r.right<=innerWidth+1,view+' overflow '+(el.id||el.textContent));
    must(r.height>=23,view+' tiny '+(el.id||el.textContent));
    if(el.tagName==='BUTTON')must(el.scrollWidth<=el.clientWidth+2,view+' cropped '+el.textContent);
   }
  };
  const change=name=>{location.hash=name;changeView();fit()};
  const start=$('start');
  must(!start.disabled&&start.textContent.includes('开始比赛'),'start button');
  must($('stop').getBoundingClientRect().y>=0,'stop hidden');
  const post=async(el,name)=>{
   const before=requests.length;
   must(!el.disabled&&box(el).height>0,'hidden/disabled '+name);
   el.click();
   if($('ask').open){fit();$('yes').click()}
   await later();
   must(!busy&&!$('ask').open,'stuck '+name);
   must(requests.length===before+1,'not dispatched '+name+' '+$('toast').textContent);
   const sent=requests.at(-1);
   if(name==='start')must(sent.path==='/api/mission/start'&&sent.route_revision===route.route_revision&&sent.zone===1,'route binding');
   else if(name==='qr_scan')must(sent.path==='/api/qr/scan','qr');
   else must(sent.path==='/api/command'&&sent.op===name,'wrong op '+name);
   return sent;
  };
  fit();
  await post(start,'start');
  $('stop').click();await later();must(requests.at(-1).path==='/api/stop','stop');
  document.querySelector('[data-zone="2"]').click();await later();
  must(requests.at(-1).zone===2,'zone 2');
  set('speed',95);$('speed').dispatchEvent(new Event('change'));await later();
  must(requests.at(-1).speed_scale===.95,'speed');
  const qr={text:'156+231+615+132',run_id:6,confirmed:true,revision:1};
  fixture.live.qr=qr;window.events.emit();must(!lastQR,'old QR');
  qr.run_id=7;qr.confirmed=false;window.events.emit();must(!lastQR,'partial QR');
  qr.confirmed=true;window.events.emit();
  must(lastQR===qr.text&&all('#digits b').length===12&&all('#batches .batch').length===2,'task display');
  $('digits').click();fit();must($('full').open,'expand');$('close-code').click();
  fixture.live.mission.run_id=8;window.events.emit();must(!lastQR,'old latch');
  qr.run_id=8;window.events.emit();
  const seen=new Set();
  for(const name of Object.keys(tabs)){
    change(name);
    if(name==='field'){
     // A full drag with a deliberately held first reply. No stale render or POST backlog.
     const editor=$('editor'), rect=box(editor), captured=editor.setPointerCapture;
     editor.setPointerCapture=()=>{};
     const pointerAt=x=>({clientX:rect.left+(34+.38*x)*rect.width/980,
                          clientY:rect.top+(946-.38*700)*rect.height/980,pointerId:1});
     const delay=ms=>new Promise(r=>setTimeout(r,ms));
     editor.onpointerdown(pointerAt(670));
     await delay(65);
     must(drafts.length===1 && drafts[0].layout.obstacles[0].x_mm===670 && start.disabled,'first draft');
     for(let i=1;i<=90;i++)editor.onpointermove(pointerAt(670+i));
     editor.onlostpointercapture();editor.setPointerCapture=captured;
     await delay(65);
     must(drafts.length===1 && !draftRoute && draftPending,'one active draft');
     releaseDraft();await later();must(!draftRoute,'late draft');
     await delay(75);
     must(drafts.length===2 && drafts[1].layout.obstacles[0].x_mm===760 && draftRoute?.legs.length===8 &&
          $('draftHint').textContent.includes('37 ms') && $('draftHint').textContent.includes('未保存') &&
          draftRoute!==route && start.disabled && !$('stop').disabled,'newest draft');fit();
     $('revert').click();await later();
     must(!changed && !draftRoute && !draft.obstacles.length && !start.disabled,'revert draft');
     $('new').click();$('apply').click();
     must(draft.obstacles.length===1,'add circle');
     set('shape','rect');shapeFields();$('apply').click();
     must(draft.obstacles[0].shape==='rect','edit rectangle');
     $('remove').click();must(!draft.obstacles.length,'remove');
    }
    if(name==='arm'){
     for(const p of ['qr_view','travel','turntable_view','place_view']){
       set('view',p);poseFields();must(val('poseR')!=='','teach '+p);
     }
    }
    if(name==='vision'){
     for(const cam of ['main','qr','']){
      document.querySelector('[data-cam="'+cam+'"]').click();
      must(stream===cam,'switch '+cam);
     }
    }
    for(const button of all('#'+name+' [data-op]')){
     for(const key of ['move-x','move-z','move-r','releaseX','releaseR','gripTarget','trayTarget']){
       set(key,key.endsWith('Target')?1610:21);
     }
     const op=button.dataset.op;
     const item=await post(button,op);
     if(op==='apply_release')must(item.token==='one','release token');
     if(op==='flyby_qr')must(item.enabled===false&&item.route_revision===route.route_revision,'QR toggle');
     if(op==='measure_backlash'){
       must(typeof item.unidirectional_approach==='boolean','positive approach');
       window.events.emit();
       must($('takeupRead').textContent.includes('0.35')&&$('takeupRead').textContent.includes('0.21'),'readback');
     }
     if(op==='rotate')must(item.z===75,'gate');
     if(op==='limits')must(item.limits.z.max_limit===144.7&&item.limits.z.safe===75,'limits');
     if(op==='field')must(item.layout.version===1,'field');
     if(op==='work_z')must(item.key in zkeys,'work Z');
     if(op==='test_pick')must(item.slot===1&&item.color===1,'table controls');
     if(op==='calib_rect')must(item.rect.join(',')==='760,420,400,240','ROI');
     seen.add(op);
    }
    fit();window.events.emit();
  }
  must(fixture.actions.every(name=>seen.has(name))&&seen.size===fixture.actions.length,'coverage');
  change('race');fixture.live.mission.running=true;window.events.emit();must(start.disabled,'running start');
  must(!$('stop').disabled,'locked stop');
  fixture.live.mission.running=false;window.events.emit();
  must(faults.length===0,'asynchronous errors '+faults.join(', '));
  setInterval(()=>window.events.emit(),250);
  $('toast').hidden=true;scrollTo(0,0);
  output.textContent='PASS '+innerWidth+' '+seen.size+' '+requests.length;
 }catch(e){output.textContent='FAIL '+e.message+' '+faults.join(' / ')}
}
setTimeout(browserCheck,40);
"""


def page(width, height, scene, focus=None):
    script = TEST
    if focus:
        tab, target = focus
        action = (
            "await post(document.querySelector('[data-op=measure_release]'),'measure_release');"
            if target == "applyRelease"
            else ""
        )
        script = TEST.replace(
            "scrollTo(0,0);",
            f"""
          change('{tab}');
          await later();
          {action}
          $('toast').hidden=true;
          const feature=$('{target}');
          const card=feature.closest('article');
          document.documentElement.style.scrollBehavior='auto';
          scrollTo(0,Math.max(0,box(card).top+scrollY-92));
          await later();fit();
          must(box(feature).height>0 && box(feature).top>0 && box(feature).bottom<innerHeight,'feature {target}');
        """,
        )
    js = (STATIC / "app.js").read_text("utf8")
    css = (STATIC / "app.css").read_text("utf8")
    data = (
        "data:image/svg+xml;base64," + base64.b64encode((STATIC / "mark.svg").read_bytes()).decode()
    )
    text = (STATIC / "index.html").read_text("utf8").replace("/mark.svg", data)
    text = text.replace('<link rel="stylesheet" href="/app.css">', "<style>" + css + "</style>")
    text = text.replace('<script defer src="/app.js"></script>', "")
    init = (
        '<pre hidden id="test-result">PENDING</pre><script>const fixture='
        + json.dumps(scene)
        + ";\n"
    )
    text = text.replace(
        "</body>",
        init + INIT + "</script><script>" + js + "</script><script>" + script + "</script></body>",
    )
    return (
        """<!doctype html><meta charset="utf-8"><meta http-equiv="Content-Security-Policy"
             content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:; frame-src 'self'">
             <style>*{margin:0;border:0}iframe{display:block}body{background:#f0f4f4}</style>
             <pre hidden id="status">PENDING</pre>"""
        + f'<iframe width="{width}" height="{height}" srcdoc="'
        + html.escape(text, quote=True)
        + '"></iframe>'
        + """<script>setInterval(()=>{const result=document.querySelector('iframe').contentDocument?.
              getElementById("test-result");if(result)document.getElementById('status').textContent=result.textContent},25)</script>"""
    )


def run(folder, views=VIEWPORTS):
    chrome = (
        os.getenv("CHROME")
        or shutil.which("chromium")
        or shutil.which("google-chrome")
        or (r"C:\Program Files\Google\Chrome\Application\chrome.exe")
    )
    if not Path(chrome).is_file():
        raise RuntimeError("请设置 CHROME 为本机 Chromium 可执行文件")
    base = Path(folder).resolve()
    root = base / ("web-" + uuid.uuid4().hex[:8])
    root.mkdir(parents=True, exist_ok=False)
    from draft32 import check

    http_check = check()
    scene = fixture()
    results = []
    features = [
        ("race", "runRows"),
        ("race", "flySwitch"),
        ("arm", "takeupRead"),
        ("hand", "applyRelease"),
    ]
    jobs = [(w, h, None) for w, h in views] + [(1280, 1024, feature) for feature in features]
    for width, height, focus in jobs:
        code = str(width) if focus is None else focus[1]
        file = root / f"check-{code}.html"
        file.write_text(page(width, height, scene, focus), "utf8")
        shot = base / f"web-{code}.png"
        cmd = [
            chrome,
            "--headless=new",
            "--no-first-run",
            "--disable-background-networking",
            "--disable-component-update",
            "--disable-extensions",
            "--disable-sync",
            "--disable-gpu",
            "--host-resolver-rules=MAP * ~NOTFOUND",
            "--virtual-time-budget=6500",
            "--user-data-dir=" + str(root / "profile"),
            "--hide-scrollbars",
            "--force-device-scale-factor=1",
            "--window-size=" + str(width) + "," + str(height),
            "--dump-dom",
            "--screenshot=" + str(shot),
            file.as_uri(),
        ]
        proc = subprocess.run(
            cmd,
            capture_output=True,
            timeout=55,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        result = re.search(
            '<pre hidden="" id="status">([^<]+)</pre>', proc.stdout.decode("utf8", "replace")
        )
        note = html.unescape(result[1]) if result else proc.stderr.decode("utf8", "replace")[-550:]
        print(note, flush=True)
        if not note.startswith(f"PASS {width} {len(ACTIONS)} "):
            raise RuntimeError("Chromium " + str(width) + " · " + note)
        if focus:
            continue
        results.append(
            dict(
                width=width,
                height=height,
                operations=len(ACTIONS),
                posts=int(note.split()[-1]),
                preview=http_check,
                drag_events=91,
                drag_requests=2,
            )
        )
    return results
