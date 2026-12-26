(() => {
  "use strict";
  const el=id=>document.getElementById("mp-"+id), svg=el("svg");
  if(!svg) return;
  const replay=window.R1_REPLAY;
  const esc=v=>String(v).replace(/[&<>"']/g,c=>"&#"+c.charCodeAt(0)+";");
  const names={line:"直行",reverse:"倒车",turn:"转向",slide:"短移",zone:"出入框"};
  let doc,geo,rev,plan,active=-1,selected=-1,busy=false,placing=false,drag,dirty=false,vehicle,live=false;
  let mount=0;
  const shell=(yaw,angle)=>angle ? ((yaw-angle+540)%360)-180 : yaw;
  function status(msg,bad=false){el("status").textContent=msg;el("status").classList.toggle("bad",bad);}
  function showPose(pt){
    vehicle=pt;
    const g=el("car");
    if(!g)return;
    g.style.display=pt?"":"none";
    if(pt) g.setAttribute("transform",`translate(${pt[0]} ${pt[1]}) rotate(${shell(pt[2],mount)})`);
    el("live").textContent=pt?`${replay?"回放":"实时"}  ${Math.round(pt[0])}, ${Math.round(pt[1])} mm · 外壳 ${shell(pt[2],mount).toFixed(1)}° · OPS ${pt[2].toFixed(1)}°`:"等待地图定位";
  }
  function draw(){
    if(!geo)return;
    const tx=(x,y,v,sz=40,color="#29465f",weight=600)=>`<text transform="translate(${x} ${y}) scale(1 -1)" text-anchor="middle" dominant-baseline="central" font-size="${sz}" font-weight="${weight}" fill="${color}" pointer-events="none">${esc(v)}</text>`;
    const rect=([x,y,r,t],fill,extra="")=>`<rect x="${x}" y="${y}" width="${r-x}" height="${t-y}" fill="${fill}" ${extra}/>`;
    const circ=(x,y,r,fill,extra="")=>`<circle cx="${x}" cy="${y}" r="${r}" fill="${fill}" ${extra}/>`;
    let a=`<defs><pattern id="mp-grid" width="100" height="100" patternUnits="userSpaceOnUse"><path d="M100 0H0V100" stroke="#dae3ee" stroke-width="2" fill="none"/></pattern></defs><g transform="translate(0 2400) scale(1 -1)">`;
    a+=rect([0,0,2400,2400],"white")+rect([0,0,2400,2400],"url(#mp-grid)",'stroke="#41546b" stroke-width="14"');
    for(let j=0;j<=2400;j+=400) a+=tx(j,-74,j,41)+tx(-75,j,j,41);
    a+=tx(2520,-74,"X / mm",38)+tx(0,2480,"Y ↑",40);
    for(const b of geo.no_drive) a+=rect(b,"#ffe399",'stroke="#eeaf30" stroke-width="5"')+tx(b[0]+225,b[1]+225,"禁行",45,"#a17117");
    for (const z of geo.start_zones) a+=rect(z.rect,"#d3f1e9",'stroke="#3a9e8a" stroke-width="5"')+tx(z.rect[0]+150,86,"0"+z.zone,63,"#136d5d");
    for(const k of ["rough","storage"]){
      const st=geo.stations[k]; a+=rect(st.rect,"#d9e3ef");
      for(const [x,y] of st.rings) for(const r of [62,48,33,22])a+=circ(x,y,r,"none",'stroke="#344860" stroke-width="5"');
    }
    a+=tx(1170,2480,"暂存",44)+tx(106,1550,"粗加工",42);
    const dash='stroke="#8e9bae" stroke-width="6" stroke-dasharray="20 13"';
    a+=rect([950,0,1450,45],"none",dash)+rect([2320,950,2620,1450],"none",'rx="150" '+dash);
    const q=doc.qr.center_x_mm,t=doc.turntable, x=t.center_x_mm,y=t.center_y_mm;
    a+=`<g data-piece="qr">`+rect([q-150,0,q+150,25],"#41329d")+rect([q-150,-20,q+150,116],"transparent")+tx(q,69,"QR "+q,43,"#5036a6")+"</g>";
    a+=`<g data-piece="table">`+circ(x,y,t.diameter_mm/2,"#d5ccff",'stroke="#6454b7" stroke-width="8"')+tx(x,y+31,"转盘",44,"#4b359b")+tx(x,y-33,y,44,"#4b359b")+"</g>";
    const legs=plan?.legs||[];
    for(const [j,l] of legs.entries()){
      const [x,y,heading]=l.goal;
      const h=shell(heading,plan.ops_mount_yaw_deg??mount);
      a+=`<g opacity="${active<0||active===j?1:.09}" pointer-events="none"><g transform="translate(${x} ${y}) rotate(${h})"><rect x="-145" y="-140" width="290" height="280" rx="12" fill="#4675c009" stroke="#40618b" stroke-dasharray="13 9" stroke-width="5"/><path d="M112 -42L145 0L112 42" fill="none" stroke="#40618b" stroke-width="9"/></g>`;
      for(const p of l.parts){
        const [u,v]=p.start,[r,s]=p.end,sl=p.kind==="slide";
        if(p.kind==="turn") a+=circ(u,v,27,"#5e43ac",'stroke="white" stroke-width="6"');
        else a+=`<path d="M${u} ${v}L${r} ${s}" stroke="${sl?"#028678":l.detour?"#db6509":"#2366d8"}" stroke-width="${sl?22:14}" stroke-linecap="round" fill="none" opacity=".84" ${p.kind==="reverse"?'stroke-dasharray="34 20"':""}/>`;
      }
      a+="</g>";
    }
    if(plan?.trace?.length){
      a+='<polyline fill="none" stroke="#2366d8" stroke-width="13" pointer-events="none" points="'+
        plan.trace.map(p=>[Number(p.x),Number(p.y)].join(",")).join(" ")+'"/>';
    }
    if(replay)a+='<polyline id="mp-trail" fill="none" stroke="#122f4b" stroke-width="6" stroke-linecap="round" stroke-dasharray="11 10" pointer-events="none"/>';
    const low=plan?.minimum;
    for(const [j,o] of doc.obstacles.entries()){
      const x=o.x_mm,y=o.y_mm,c=o.shape==="circle",w=c?o.diameter_mm:o.width_mm,h=c?w:o.height_mm;
      const marked=selected===j||plan?.conflict?.obstacle===o.id;
      a+=`<g data-piece="${j}" opacity="${o.enabled?1:.42}">`+circ(x,y,Math.max(70,w/2),"transparent");
      if(marked)a+=circ(x,y,Math.max(55,Math.max(w,h)/2+18),"none",'stroke="#e8263c" stroke-width="8"');
      const edge='stroke="#ec414e" stroke-width="8"';
      a+=c?circ(x,y,w/2,"#222739",edge):rect([x-w/2,y-h/2,x+w/2,y+h/2],"#222739",edge);
      a+=tx(Math.max(200,Math.min(x,2200)),y+(y>2100?-1:1)*(h/2+59),`${o.label}  ${x},${y}  ${c?"Ø"+w:w+"×"+h}`,37,"#ac253f",750)+"</g>";
    }
    svg.innerHTML=a+'<g id="mp-car" pointer-events="none"><rect x="-145" y="-140" width="290" height="280" rx="28" fill="#15344f" stroke="#fff" stroke-width="12"/><path d="M100 0L-66 -81L-36 0L-66 81Z" fill="#6ffff0"/></g>'+(
      low?circ(low.pose[0],low.pose[1],40,"none",'stroke="#e03254" stroke-width="12" pointer-events="none"'):"")+'</g>';
    showPose(vehicle);
  }
  function stats(){
    const ok=plan?.feasible,legs=plan?.legs||[],low=plan?.minimum;
    const cards=[["全程可行",ok?"8 / 8":plan?.trace?"执行中":plan?"受阻":"待规划"],["规划里程",ok?(plan.length_mm/1000).toFixed(2)+" m":"—"],["预计行驶",ok?plan.seconds.toFixed(1)+" s":"—"],["最窄净空",ok?low.mm.toFixed(2)+" mm":"—"]];
    el("metrics").innerHTML=cards.map(([k,v])=>`<div><small>${k}</small><strong>${v}</strong></div>`).join("");
    el("error").hidden=!plan?.error;
    el("error").textContent=plan?.error||"";
    el("legs").innerHTML=legs.map((l,j)=>`<details ${j===active?"open":""}>
      <summary>${j+1}　${esc(l.name)}${l.detour?"<em>绕障</em>":""}<span>${l.parts.length} 段 · ${l.seconds.toFixed(1)} s</span></summary>
      <p>${esc(l.stage)}　${l.length_mm} mm　净空 ≥ ${l.min_mm.toFixed(2)} mm</p>
      ${l.parts.map((p,k)=>`<p>${k+1}　${names[p.kind]} → ${p.end.map(Math.round).join(" / ")}°　·　${p.min_mm.toFixed(1)} mm</p>`).join("")}</details>`).join("");
    el("legs").querySelectorAll("summary").forEach((b,j)=>b.onclick=e=>{
      e.preventDefault(); active=active===j?-1:j; stats();draw();
    });
    el("explain").textContent=ok?`${Math.round(100*plan.scale)}% 档 · ${legs.filter(l=>l.detour).length} 站绕障 · 最窄处在 ${low.stage} 第 ${low.part+1} 段。点开分站明细可单独查看。`:plan?.trace?"当前比赛规划路线 · 运行中禁止改图":plan?.error||"可拖动转盘、二维码和障碍物。预览不发车，保存按当前运行档重算。";
    draw();
  }
  el("all").onclick=()=>{active=-1;stats();};
  if(replay){
    el("align-only")?.closest(".mp-align")?.remove();
    geo=replay.geometry;
    let ticks,timer;
    const slider=el("range"),pick=el("sample"),button=el("play");
    function stop(){clearInterval(timer);timer=null;button.textContent="播放 ×2";}
    function frame(){
      const p=ticks[+slider.value];
      showPose(p?p.slice(1,4):null);
      el("trail").setAttribute("points",ticks.slice(0,+slider.value+1).map(t=>t[1]+","+t[2]).join(" "));
      el("clock").textContent=p?`${p[0].toFixed(1)} s · ${p[4]}`:"无可行路线";
    }
    function choose(){
      stop();active=-1;
      const c=replay.cases[+pick.value];
      doc=c.layout;plan=c.plan;ticks=c.ticks;vehicle=null;
      slider.max=Math.max(0,ticks.length-1);slider.value=0;button.disabled=slider.disabled=!ticks.length;
      status(c.summary||plan.error,!plan.feasible);
      stats();frame();
    }
    pick.innerHTML=replay.cases.map((c,j)=>`<option value="${j}">${esc(c.title)}</option>`).join("");
    el("legs").addEventListener("click",()=>{if(!timer)frame();});
    el("all").addEventListener("click",()=>{if(!timer)frame();});
    pick.onchange=choose;slider.oninput=()=>{stop();frame();};
    button.onclick=()=>{
      if(timer)return stop();
      if(+slider.value>=+slider.max)slider.value=0;
      timer=setInterval(()=>{slider.value=+slider.value+1;frame();if(+slider.value>=+slider.max)stop();},50);
      button.textContent="暂停";
    };
    choose();return;
  }
  const adjust=[["qr","center_x_mm","二维码 X",600,1800],["turntable","center_y_mm","转盘 Y",650,1750]];
  const docks=[["docks","bottom_y_mm","QR Y",260,385],["docks","raw_x_mm","转盘 X",2050,2210],["docks","rough_x_mm","粗加工 X",310,418],["docks","storage_y_mm","暂存 Y",1982,2090],["turntable","center_x_mm","盘心 X",2400,2600],["turntable","diameter_mm","盘直径",100,500]];
  const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
  function field([g,k,n,a,b]){
    return `<label>${n}<input type="number" min="${a}" max="${b}" step="any" data-group="${g}" data-key="${k}" value="${doc[g][k]}"></label>`;
  }
  function forms(){
    el("elements").innerHTML=adjust.map((p,j)=>`<div class="mp-quick">${field(p)}<div><button data-quick="${j}" data-mm="-10">−10</button><button data-quick="${j}" data-mm="10">+10</button></div>${[1100,1200,1300].map(v=>`<button data-quick="${j}" data-mm="${v}">${v}</button>`).join("")}</div>`).join("");
    el("docks").innerHTML=docks.map(field).join("");
    el("count").textContent=doc.obstacles.filter(o=>o.enabled).length+" / "+doc.obstacles.length;
    el("obstacles").innerHTML=doc.obstacles.map((o,j)=>{
      const items=[["x_mm","X"],["y_mm","Y"],...(o.shape==="rect"?[["width_mm","宽"],["height_mm","高"]]:[["diameter_mm","直径"]])];
      return `<div data-j="${j}" class="mp-obj ${j===selected?"selected":""}">
      <div class="mp-objhead"><strong>${esc(o.id)}</strong><select aria-label="形状" data-prop="shape"><option value="circle">圆柱</option><option value="rect" ${o.shape==="rect"?"selected":""}>矩形</option></select>
      <label><input data-prop="enabled" type="checkbox" ${o.enabled?"checked":""}>启用</label><button data-remove="${j}">删除</button></div>
      <div class="mp-pair">${items.map(([k,n])=>`<label>${n}<input data-prop="${k}" type="number" step="any" value="${o[k]}"></label>`).join("")}
      <label>名称<input style="width:100%" data-prop="label" maxlength="80" value="${esc(o.label)}"></label></div></div>`;
    }).join("");
    el("warning").hidden=docks.every(([g,k],j)=>doc[g][k]===[370,2080,310,2090,2470,300][j]);
  }
  function change(){
    dirty=true;plan=null;active=-1;status("草稿未保存 · 请重新预览");forms();stats();
  }
  function mode(on){placing=on;svg.classList.toggle("adding",on);el("add").setAttribute("aria-pressed",String(on));}
  function add(x,y,d=50){
    if(![x,y,d].every(Number.isFinite)||Math.min(x,y)<0||Math.max(x,y,d)>2400||d<1)return status("请检查坐标和直径",true);
    let j=1;while(doc.obstacles.some(o=>o.id==="P"+j))j++;
    doc.obstacles.push({id:"P"+j,label:"P"+j,shape:"circle",x_mm:x,y_mm:y,diameter_mm:d,width_mm:d,height_mm:d,enabled:true});
    mode(false);selected=doc.obstacles.length-1;change();
  }
  el("config").addEventListener("click",e=>{
    const b=e.target.dataset;
    if("quick" in b){
      const [g,k,,a,h]=adjust[+b.quick],v=+b.mm;
      doc[g][k]=clamp(Math.abs(v)===10?doc[g][k]+v:v,a,h);change();
    }
    if("remove" in b){doc.obstacles.splice(+b.remove,1);selected=-1;change();}
  });
  el("config").addEventListener("change",e=>{
    const t=e.target,{prop,group,key}=t.dataset;
    if((prop||group)&&t.type==="number"&&!Number.isFinite(t.valueAsNumber)){forms();return status("请输入有效数字",true);}
    if(group){doc[group][key]=t.valueAsNumber;change();}
    if(prop){
      selected=+t.closest("[data-j]").dataset.j;
      doc.obstacles[selected][prop]=t.type==="checkbox"?t.checked:t.type==="number"?t.valueAsNumber:t.value;change();
    }
  });
  el("clear").onclick=()=>{doc.obstacles=[];selected=-1;change();};
  el("add").onclick=()=>mode(!placing);
  el("new").onclick=()=>{el("new-values").hidden=!el("new-values").hidden;};
  el("create").onclick=()=>add(...["nx","ny","nd"].map(id=>el(id).valueAsNumber));
  function coords(e){
    const p=new DOMPoint(e.clientX,e.clientY).matrixTransform(svg.getScreenCTM().inverse());
    return [Math.round(p.x),Math.round(2400-p.y)];
  }
  svg.onpointerdown=e=>{
    if(!doc||busy||live||drag||!e.isPrimary)return;
    const [x,y]=coords(e);
    if(placing)return add(x,y);
    const id=e.target.closest("[data-piece]")?.dataset.piece;
    if(id==null)return;
    selected=Number.isInteger(+id)?+id:-1;
    const o=doc.obstacles[selected];
    drag={id,p:e.pointerId,x:x-(o?.x_mm??doc.qr.center_x_mm),y:y-(o?.y_mm??doc.turntable.center_y_mm)};
    svg.setPointerCapture(e.pointerId);forms();draw();
  };
  svg.onpointermove=e=>{
    if(drag?.p!==e.pointerId||live||busy)return;
    const [a,b]=coords(e),x=a-drag.x,y=b-drag.y;
    if(drag.id==="qr")doc.qr.center_x_mm=clamp(x,600,1800);
    else if(drag.id==="table")doc.turntable.center_y_mm=clamp(y,650,1750);
    else Object.assign(doc.obstacles[+drag.id],{x_mm:clamp(x,0,2400),y_mm:clamp(y,0,2400)});
    change();
  };
  svg.onlostpointercapture=svg.onpointerup=svg.onpointercancel=()=>{drag=null;};
  const align=el("align-only"), hint=el("align-hint");
  let options=null, writing=false, optionRev=0, optionError="";
  function showOptions(){
    const stations=options?.enable_station_ops===true;
    const known=typeof options?.station_align_only==="boolean" && typeof options?.enable_station_ops==="boolean";
    const on=known && !stations && options.station_align_only;
    align.disabled=writing||!known||stations||live;
    align.checked=!!on;
    align.closest(".mp-align").dataset.mode=optionError?"error":on?"on":"off";
    hint.textContent=writing?"正在同步任务参数…":optionError||(stations?"当前为比赛档，含全流程抓放":
      !known?"未获取任务参数，请重读":on?"已开启 · 六站纠偏，四次更新 OPS，不抓放":"已关闭 · 仅按规划路线跑图");
  }
  async function syncOptions(enabled){
    if(writing)return;
    const post=typeof enabled==="boolean", rev=++optionRev;
    writing=post;optionError="";showOptions();
    try{
      const res=await fetch("/api/mission/align_only",post?{method:"POST",headers:{"Content-Type":"application/json"},
        body:JSON.stringify({enabled})}:{cache:"no-store"});
      const r=await res.json();
      if(rev!==optionRev)return;
      if(!res.ok||!r.ok)throw Error(r.error||"任务参数读取失败");
      options=r;
    }catch(e){
      if(rev!==optionRev)return;
      if(!post)options=null;
      optionError=e.message;
    }finally{
      if(rev===optionRev){writing=false;showOptions();}
    }
  }
  align.onchange=()=>syncOptions(align.checked);
  function lock(){
    el("config").inert=!doc||live||busy;
    for(const id of ["replan","save","zone","scale"])el(id).disabled=busy||live||(!doc&&id!=="replan");
  }
  async function request(action){
    if(busy||live&&action!=="read")return;
    busy=true;mode(false);lock();status("正在核验场地与路线…");
    try{
      if(!doc||action==="read"){
        const res=await fetch("/api/field/layout",{cache:"no-store"}),r=await res.json();
        if(!res.ok||!r.ok)throw Error(r.error||"无法读取场地");
        doc=r.layout;geo=r.geometry;rev=r.revision;dirty=false;selected=-1;plan=null;
        el("zone").value=r.zone;forms();stats();
        if(live){
          plan=r.plan;
          if(!plan){
            const current=(await (await fetch("/api/plan",{cache:"no-store"})).json()).plan;
            plan={trace:current?.points||[]};
          }
          stats();status("任务进行中 · 只读");return;
        }
        action="replan";
      }
      const body={zone:+el("zone").value,layout:doc,revision:rev};
      if(el("scale").value)body.scale=+el("scale").value;
      const res=await fetch("/api/field/"+action,{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body)});
      const r=await res.json();
      if(!res.ok)throw Error(r.error||"场地规划服务异常");
      plan=r;active=-1;
      if(r.saved){rev=r.revision;doc=r.layout;dirty=false;selected=-1;forms();el("scale").value="";}
      stats();status(r.error||(r.saved?"已同步到比赛预览 · 未发车":dirty?"草稿预览 · 未保存":"已读取场地 · 仅预览"),!r.feasible);
    }catch(e){plan=null;stats();status(e.message,true);}
    finally{busy=false;lock();}
  }
  el("save").onclick=()=>request("layout");
  el("reset").onclick=()=>{if(confirm("恢复方案 A 默认场地、清空障碍物并同步到比赛预览？"))request("reset");};
  el("reload").onclick=()=>{syncOptions();if(!dirty||confirm("放弃草稿并重新读取？"))request("read");};
  el("zone").onchange=el("scale").onchange=el("replan").onclick=()=>request("replan");
  window.addEventListener("r1-ops-saved",e=>{
    mount=e.detail.ops_mount_yaw_deg;
    plan=null;
    if(doc){stats();request("replan");}
  });
  document.querySelector('[data-tab="map"]').addEventListener("click",()=>{syncOptions();if(!doc||!dirty||live)request("read");});
  window.addEventListener("r1-map-state",e=>{
    const s=e.detail?.status;if(!s)return;
    const alpha=e.detail.ops_calibration?.ops_mount_yaw_deg;
    if(Number.isFinite(alpha) && mount!==alpha){
      mount=alpha;
      if(plan && plan.ops_mount_yaw_deg!==alpha && !live){
        plan=null;stats();
        if(document.getElementById("page-map").classList.contains("active"))request("replan");
      }
    }
    const current=e.detail.mission_options;
    if(!writing && current && "station_align_only" in current){
      if(current.enable_station_ops!==options?.enable_station_ops || current.station_align_only!==options?.station_align_only)
        optionError="";
      options=current;
    }
    const running=!!(s.flags&2);
    if(running!==live){live=running;drag=null;
      if(live&&doc&&document.getElementById("page-map").classList.contains("active"))request("read");
      mode(false);status(live?"任务进行中 · 只读":"任务结束 · 可编辑");lock();}
    showOptions();
    showPose(s.map_pose_valid&&[s.x,s.y,s.ros_yaw].every(Number.isFinite)?[s.x,s.y,s.ros_yaw]:null);
  });
  lock();
})();
