import {sceneName,targetName,sideName,legacySurvey,startRequest,paintObservation,observationState} from './observe.js';
import {abortInfo} from './abort.js';
import {displacement} from './field_motion.js';
import {planner,movingPlan,tmfProfile} from './planning.js';
import {legYaw,landing,obstacleCenter,movingPreview,activeSpline,homeFor} from './plan_map.js';
import {createSensors} from './sensors.js';
import {createArmorPractice} from './armor.js';
const $ = id => document.getElementById(id);
const set = (id, txt, cls) => {
  const el=$(id);
  if(el.textContent!==String(txt)) el.textContent=txt;
  if(cls!==undefined) el.className=cls;
};
const fmt=(v,n=2)=>Number.isFinite(v)?v.toFixed(n):'—';
const names={boot:'起飞前准备',takeoff:'起飞爬升',entry:'飞向入口',out:'东向飞行',brake:'光流制动',settle:'测距定高',probe:'双视角重定位',back_entry:'返回入口',home:'回库',align:'P01 对准',descend:'垂直下降',touch:'准备接地',cut:'等待上锁',complete:'任务完成',abort:'中止'};
const liveState=s=>['starting','running','scoring'].includes(s);
const url=new URLSearchParams(location.search);
const offline=url.get('mode')==='offline';
const runs=$('runs'), plan=$('plan'), scrub=$('time');
let token, items=[], active, arena, flight={}, rows=[], stamps={}, pick=0, playing=false, live=false, begin=0, end=0;
const sensors=createSensors();
const armor=createArmorPractice(()=>{
  if(!live)play(false);
  return {flight,rows,pick,live};
});
let signal='speed',cursor=0, current='',version=0, prev=0, tick=0,waiting=false;
let group='all', jumps=[], lastChart=0, lastRender=-1, demo=true;
for(const type of ['pointerdown','keydown'])document.addEventListener(type,()=>demo=false,{once:true});
const rec=(id=current)=>items.find(i=>i.id===id);
const info=()=>flight.summary||{};
const stats={speed:r=>Math.hypot(r.tvx,r.tvy),height:r=>r.tz-1.8418814352,error:r=>100*Math.hypot(r.tx-r.x,r.ty-r.y)};
stats.angle=r=>stats.speed(r)>=.35?Math.abs(((Math.atan2(r.tvy,r.tvx)-r.tyaw)*180/Math.PI+540)%360-180):NaN;
const runProfile=r=>tmfProfile(r.summary?.tmf_size??r.mission?.tmf_size);
const liveID=r=>r.source===r.id?r.id:(r.mission?.name||r.source)+(r.mission?' · '+sideName(r.mission.team)+(r.mission.name?.includes(runProfile(r).label)?'':' '+runProfile(r).label):'')+' · '+r.id.slice(9,11)+'/'+r.id.slice(11,13)+' '+r.id.slice(14,16)+':'+r.id.slice(16,18)+':'+r.id.slice(18,20);
const describe=r=>r.mission?liveID(r)+'　'+r.mission.points.length+' 点':liveID(r)+'　'+fmt(r.speed,2)+' m/s　断流 '+fmt(r.gap,1)+' s';
function dl(id,pairs){
  $(id).replaceChildren(...pairs.flatMap(([k,v])=>{
    const dt=document.createElement('dt'),dd=document.createElement('dd');
    dt.textContent=k;dd.textContent=v;return [dt,dd];
  }));
}
const replayLabel=m=>legacySurvey(m)?'重选观测任务':m.observe?'观测复飞':'编辑复飞';
let pendingMission=null,connected=false,lastWP='';
const post=(path,payload)=>api(path,{method:'POST',headers:{'Content-Type':'application/json','X-BB-Token':token},body:JSON.stringify(payload)});
const editor=planner({
  current:()=>flight.mission,
  check:mission=>post('validate',{mission}),
  offline,canStart:()=>connected&&(offline||!active),
  start:(mission,length,closed,warning)=>{
    if(offline)return globalThis.routeMode.exportPlan(mission,token);
    pendingMission=startRequest(mission);
    dialogMode(true);
    if(mission.observe){
      set('runHeadline',sideName(mission.team)+' P01 → '+targetName(mission.observe,mission.team)+(mission.attack?'装甲板攻击':'观测'));
      set('runText',(mission.manual?'沿途 '+mission.crossing.length+' 个箱体，TMF8829 含噪声和延迟。':'')+(mission.attack?'前视单目抵近识别装甲板。停留 5.1 s 后沿视线后退留出加速段，再直冲所选装甲板；撞击速度须至少 3 m/s。':'前视单目在飞行中识别装甲板。识别框仅供监看，飞机沿航线前往观测点，停留结束自动回 P01 降落。'));
    }else set('runText',mission.manual?'自定义航线，'+mission.crossing.length+' 个箱体。TMF8829 含噪声和延迟。'+(closed?'按航点回库。':'到末点后沿原航线返航。'):mission.moving?(mission.crossing?'EGO-Planner · 三箱场景，TMF8829 含噪声和传输延迟。':'EGO-Planner · 旧版移动箱体。')+'经过第 2 点后直飞 P01 并降落，解锁至自动上锁计时。':closed?'按标注航线飞回 P01，末点对准并降落。':'到达末点后沿原航线返回 P01 并降落。');
    if(mission.radar_board===true)$('runText').textContent+=' 前视单目将使用'+sideName(mission.team)+'雷达双板辅助定位。';
    if(warning){
      set('submitInfo',warning);
      $('submitInfo').classList.add('routeChanged');
    }
    const sensor=tmfProfile(mission.tmf_size);
    dl('config',[['任务名称',mission.name],['航点数',mission.points.length],['TMF8829',sensor.label+' · '+sensor.hz+' Hz'],[mission.moving?'标称航程':'预计全程',fmt(length)+' m'],['VIO 停更',mission.fault?(mission.crossing&&!mission.manual&&mission.fault===1?'首段绕行中':'第 '+mission.fault+' 段')+' · '+mission.gap+' s':'关闭'],['起降机位',sideName(mission.team)+' P01']]);
    $('runModal').showModal();
  }
});
const fixedText=$('runText').textContent;
function dialogMode(custom){
  $('submitInfo').classList.remove('routeChanged');
  plan.hidden=plan.disabled=$('planLabel').hidden=custom;
  set('runHeadline',custom?'执行航点任务':'启动一次东线仿真');
  set('runText',custom?'在本机 Gazebo + PX4 SITL 按序飞行，经原航线回到 P01 降落。':fixedText);
  set('submitInfo','关闭网页后任务继续，结果保留在架次对比中。');
}
async function planning(p){
  play(false);
  $('planner').hidden=false;$('monitor').hidden=$('compare').hidden=true;
  $('launch').hidden=true;
  for(const b of document.querySelectorAll('nav button'))b.classList.toggle('selected',b.id==='edit');
  try{await editor.open(p)}catch(e){set('feedback',e.message,'warn')}
}
$('edit').onclick=()=>planning();
$('editFlight').onclick=()=>planning(flight.mission);
let rtlPending='',rtlError='';
$('returnNow').onclick=async()=>{
  const id=current;
  if($('returnNow').disabled||!flight.mission||flight.state!=='running')return;
  rtlPending=id;rtlError='';returnStatus();
  try{
    await post('return',{id});
    if(id===current)flight.return_requested=true;
  }catch(e){if(id===current)rtlError=e.message}
  finally{if(id===rtlPending)rtlPending='';if(id===current)returnStatus()}
};
function returnStatus(){
  const btn=$('returnNow'),s=info();
  const sent=flight.return_requested||stamps.rtl_requested!=null;
  const blocked=flight.events?.some(e=>e[1]==='rtl_requested'&&e[2]==='tof_blocked');
  const returning=stamps.wp_return!=null||stamps.align!=null;
  const gap=stamps.vio_off!=null&&stamps.vio_map==null;
  btn.hidden=!flight.mission||!live||returning||sent;
  btn.disabled=rtlPending===current||flight.state!=='running'||stamps.takeoff==null;
  const label=blocked?(s.rtl_success?'受阻提前回库 · 未飞完全程':live?'航路受阻 · 提前回库':'受阻回库未通过复核'):
    s.rtl_success?'已提前回库 · 未飞完全程':
    !live?(sent?'回库请求未通过复核':''):
    returning?'正在回库':sent?(gap?'回库已请求 · 等待重定位':'回库已请求 · 正在制动'):
    rtlPending===current?'正在请求…':rtlError;
  set('returnMessage',label);
}
function routeAt(t){
  const m=flight.mission;
  if(!m)return;
  const logs=(flight.events||[]).filter(([stamp])=>stamp<=t+.00001);
  const visits=logs.filter(e=>e[1]==='wp_reached');
  const leg=logs.findLast(e=>e[1]==='out'||e[1]==='back_entry');
  const last=visits.at(-1);
  const index=Number(leg?.[2])-1;
  const p=m.points[index];
  const stage=rows[pick]?.stage;
  const stop=landing(m.points,index,m.team)?homeFor(m.team).yaw:p?.yaw;
  const info=stage==='out'&&p?'目标 '+(index+1)+' · '+fmt(p.h)+' m · '+p.speed+' m/s · 入段 '+legYaw(m.points,index,m.team)+'°'+
      (Number.isFinite(stop)?' · 停稳 '+stop+'°':''):stage==='back_entry'&&p&&(!m.moving||m.manual)?'返航经过 '+(index+1):'';
  const progress=visits.length+' / '+m.points.length+' 点';
  const max=flight.summary?.wp_max_xy_m;
  const key=[current,index,stage,progress,max,live,flight.state,flight.return_requested,!!flight.images?.plates].join('/');
  if(key===lastWP)return;
  lastWP=key;
  if(m.observe)paintObservation(flight,live,stage,visits.length===m.points.length);
  arena?.route?.(m.points,p&&(!m.moving||m.manual||stage==='out')?index:-1,m.obstacle,m.moving,m.crossing,m.manual,m.team);
  const parts=[m.name,m.manual?'手动布障 · '+m.crossing.length+' 箱':m.moving?'2 号点直返 P01':m.obstacle?'首段模拟障碍':'',info];
  if(!live||visits.length)parts.push('已到达 '+progress);
  if(last&&m.points[last[2]-1]){
    const dest=m.points[last[2]-1], r=rows[nearest(last[0])];
    parts.push('第 '+last[2]+' 点偏差 '+fmt(100*Math.hypot(r.tx-dest.x,r.ty-dest.y),1)+' cm');
  }
  if(max!=null)parts.push('全程到点最大 '+fmt(100*max,1)+' cm');
  if(flight.summary?.wp_max_yaw_deg!=null)parts.push('最大航向误差 '+fmt(flight.summary.wp_max_yaw_deg,1)+'°');
  set('wpProgress',parts.filter(Boolean).join('　·　'));
}
function online(ok){
  connected=ok;editor.buttons();
  $('connection').classList.toggle('off',!ok);
  set('network',ok?(offline?'仅离线校验':'本机已连接'):'连接中断');
  $('launch').disabled=!ok||!!active;
  $('launch').title=active?'已有仿真运行中':'仅本机 Gazebo 与 PX4 SITL';
}
async function api(path,options={}){
  const res=await fetch('/api/'+path,{...options,signal:AbortSignal.timeout(path==='start'||path==='validate'?25000:6000)});
  const val=await res.json();
  if(!res.ok) throw new Error(val.error||String(res.status));
  online(true);return val;
}
function compare(show){
  $('planner').hidden=true;editor.close();$('launch').hidden=false;$('edit').classList.remove('selected');
  $('launch').lastChild.textContent=!show&&flight.mission?replayLabel(flight.mission):'启动仿真';
  $('monitor').hidden=show;$('compare').hidden=!show;
  $('history').classList.toggle('selected',show);$('watch').classList.toggle('selected',!show);
  if(show) play(false);
  else requestAnimationFrame(()=>{arena?.resize();render(true)});
}
const continuity=s=>s.ego_continuous==null?'—':s.ego_continuous?'是':s.ego_brakes?'否 · 制动 '+s.ego_brakes+' 次':'否';
function syncResult(s){
  if(s.crossing_sync==null)return '—';
  if(s.crossing_version!==2)return '旧规 · '+(s.crossing_sync?'首段同步':'未同步');
  return (s.crossing_manual?'手动 · ':'')+(s.crossing_pass_count?'过箱时同步':s.crossing_sync?'仅区间外':'未同步');
}
function verdict(s){
  if(s.rtl_success)return '提前回库';
  if(s.crossing_manual)return s.success?'手动 · 完成':'手动 · 失败';
  return s.strict_30==null?'—':s.strict_30?'通过':'未通过';
}
function cutLabel(m,s){
  if(!m.fault&&s.fault_s==null)return '关闭';
  if(s.fault_in_ego!=null)return s.fault_in_ego?'首段绕行中':s.fault_s==null?'未触发':'绕行外';
  return s.fault_s==null?'未触发':m.fault?'第 '+m.fault+' 段':'已触发';
}
const accepted=s=>(s.ego_inflight??'—')+' / '+(s.ego_plans??'—');
const picked=new Set();
const sizeFilter=$('filterSize'),queryFilter=$('filterText');
sizeFilter.value=['16','32'].includes(url.get('tmf_size'))?url.get('tmf_size'):'';
let initialIds=url.get('compare'),onlyPicked=false,unmatched=0;
function selectionStatus(count){
  const toggle=$('showPicked'),link=$('compareLink');
  toggle.textContent=(onlyPicked?'显示全部':'只看已选')+' · '+picked.size;
  toggle.setAttribute('aria-pressed',String(onlyPicked));toggle.disabled=!onlyPicked&&!picked.size;
  link.hidden=!picked.size;
  link.href='?page=moving&compare='+[...picked].map(encodeURIComponent).join(',');
  set('filterCount',count+' 架'+(unmatched?' · '+unmatched+' 项未找到或 ID 重复':''));
}
function filteredFlights(runs){
  if(initialIds){
    onlyPicked=true;
    for(const key of new Set(initialIds.split(','))){
      const candidates=runs.filter(r=>r.id===key||r.id.slice(-8)===key);
      if(candidates.length===1)picked.add(candidates[0].id);
      else unmatched++;
    }
    initialIds=null;
  }
  const text=queryFilter.value?.trim().toLowerCase()||'';
  const pool=onlyPicked?[...picked].map(id=>runs.find(r=>r.id===id)).filter(Boolean):runs;
  const filtered=pool.filter(r=>(!sizeFilter.value||Number(sizeFilter.value)===(r.summary?.tmf_size??r.mission.tmf_size??32))&&
    (!text||(liveID(r)+' '+r.id).toLowerCase().includes(text)));
  selectionStatus(filtered.length);
  return filtered;
}
sizeFilter.onchange=queryFilter.oninput=()=>updateHistory();
$('showPicked').onclick=()=>{
  onlyPicked=!onlyPicked;sizeFilter.value=queryFilter.value='';updateHistory();
};
$('clearPicked').onclick=()=>{
  picked.clear();unmatched=0;onlyPicked=false;sizeFilter.value=queryFilter.value='';updateHistory();
};
function updateHistory(){
  const moving=group==='moving';
  $('caseColumns').hidden=$('caseRule').hidden=moving;
  $('movingColumns').hidden=$('movingRule').hidden=!moving;
  $('flightFilter').hidden=!moving;
  const data=moving?filteredFlights(items.filter(r=>r.mission?.moving)):
    items.filter(r=>group==='all'||group===(r.id===r.source?'official':r.source==='WP'?'wp':'replay'));
  if(!data.length){
    const tr=document.createElement('tr'),td=document.createElement('td');
    td.textContent=moving?'没有匹配的移动架次，请重置筛选。':'尚未从网页启动仿真';td.colSpan=$(moving?'movingColumns':'caseColumns').cells.length;tr.append(td);$('cases').replaceChildren(tr);return;
  }
  $('cases').replaceChildren(...data.map(r=>{
    const tr=document.createElement('tr'),s=r.summary||{};
    const legacy=legacySurvey(r.mission),survey=r.mission?.observe,attack=r.mission?.attack===true;
    const passed30=attack?s.attack_ok===1:survey?s.observation_wall30===1:s.success_30;
    const recovery=survey?s.survey_recovery_s??s.recovery_s:s.recovery_s;
    const completed=attack?(s.attack_ok===1?'攻击通过':s.attack_ok===0?'攻击未通过':'等待判读'):passed30?'通过':!s.success?'未通过':survey?'完成 · 30 s 未达标':'完成 · 超时';
    const fields=moving?[liveID(r),liveState(r.state)?'运行中':verdict(s),continuity(s),
      fmt(100*(s.moving_margin_m??NaN),1),fmt(s.tmf_detection_m),fmt(s.tmf_boxes,0),fmt(s.peak_speed),
      syncResult(s),fmt(s.course_p95_deg,1),fmt(s.turn_p95_deg,1),
      fmt(s.arm_to_disarm_s),fmt(s.wall_arm_to_disarm_s),fmt(s.recovery_s),fmt((s.xy_p95_m??NaN)*100,1),
      fmt(s.touch_xy_mm,1),fmt(s.ego_min_mps),accepted(s),fmt(s.ego_p95_ms,1),cutLabel(r.mission,s),fmt(s.fault_crossing_delta_s,3),fmt(s.return_time_pct,1)]:
      [liveID(r),fmt(r.speed,r.mission?3:2),fmt(s.fault_speed),fmt(recovery),fmt((s.xy_p95_m??NaN)*100,1),fmt(s.return_time_pct,1),fmt(s.touch_xy_mm,1),
      fmt(s.lift_to_disarm_s),fmt(s.arm_to_disarm_s),s.auto_disarm?'降落 · 6':'—',liveState(r.state)?'运行中':legacy?'旧版不计':s.rtl_success?'提前回库':completed];

    fields.forEach((v,i)=>{
      let td=document.createElement('td');
      if(i===0){
        if(moving){
          const choose=document.createElement('input');
          choose.type='checkbox';choose.checked=picked.has(r.id);
          choose.setAttribute('aria-label','选择 '+v);choose.title=r.id;
          tr.classList.toggle('picked',choose.checked);
          choose.onclick=e=>e.stopPropagation();
          choose.onchange=()=>{
            if(choose.checked)picked.add(r.id);
            else picked.delete(r.id);
            tr.classList.toggle('picked',choose.checked);
            if(onlyPicked)updateHistory();else selectionStatus(data.length);
          };
          td.append(choose);
        }
        const b=document.createElement('button');b.textContent=v;b.title=r.id;td.append(b);
        if(r.mission?.observe){
          const detail=observationState(r,liveState(r.state),null,false);
          if(detail){
            const label=document.createElement('small');
            label.className='observationVerdict'+(detail.passed===false?' warn':'');
            label.textContent=detail.label;
            td.append(label);
          }
        }
      }else td.textContent=v;
      if(moving){
        if(i===1&&!s.crossing_manual&&s.strict_30!=null)td.className=s.strict_30?'ok':'warn';
        if((i===18&&r.mission.fault&&s.fault_in_ego===0)||(i===2&&s.ego_continuous===0)||(i===3&&s.moving_ok===0)||(i===10&&s.arm_to_disarm_s>30)||
          (i===11&&s.wall_arm_to_disarm_s>30)||(i===13&&s.xy_p95_m>.10))td.className='warn';
      }else{
        if((i===4&&s.xy_p95_m>.10)||(i===7&&s.lift_to_disarm_s>30)||(i===8&&s.arm_to_disarm_s>30))td.className='warn';
        if(i===fields.length-1)td.className=!legacy&&(s.rtl_success||passed30)?'ok':'warn';
      }
      tr.append(td);
    });
    tr.onclick=()=>{compare(false);load(r.id)};
    return tr;
  }));
}
async function list(){
  const data=await api('runs');
  token=data.token;active=data.active;items=data.runs;
  online(true);
  const selected=plan.value;
  const choices=[...items.filter(r=>r.id!==r.source),...items.filter(r=>r.id===r.source)];
  if(items.map(r=>r.id).join()!==runs.dataset.ids){
    runs.replaceChildren(...choices.map(r=>new Option(describe(r),r.id)));
    runs.dataset.ids=items.map(r=>r.id).join();
    plan.replaceChildren(...items.filter(r=>r.id===r.source).map(r=>new Option(describe(r),r.id)));
    plan.value=selected||'F6';
  }
  if(current) runs.value=current;
  $('liveJump').hidden=!active||current===active;
  updateHistory();
}
function play(v){
  playing=!!v;prev=0;
  $('play').title=playing?'暂停':'播放';
  $('play').innerHTML='<svg viewBox="0 0 24 24"><path d="'+(playing?'M6 5h4v14H6zm8 0h4v14h-4z':'M7 4 20 12 7 20z')+'"/></svg>';
}
function nearest(t){
  let l=0,h=rows.length-1;
  while(l<h){const m=(l+h+1)>>1;if(rows[m].t<=t+.00001) l=m;else h=m-1}
  return l;
}
function seek(t){
  if(!rows.length)return;
  cursor=Math.max(begin,Math.min(t,end));pick=nearest(cursor);render(true);
}
function events(){
  stamps={};
  for(const [t,key] of flight.events||[])stamps[key]??=t;
  for(const r of rows) if(stamps[r.stage]==null) stamps[r.stage]=r.t;
  const s=info();
  begin=s.lift_s??stamps.takeoff??rows[0]?.t??0;
  end=s.disarm_s??rows.at(-1)?.t??begin;
  end=Math.max(begin,end);
  const surveyGap=flight.mission?.observe&&stamps.survey_gap_begin!=null;
  if(surveyGap){
    stamps.vio_off??=stamps.survey_gap_begin;
    stamps.new_epoch??=stamps.survey_gap_reset;
    stamps.vio_map??=stamps.survey_gap_relocked;
  }
  stamps.new_epoch??=rows.find(r=>r.epoch>0)?.t;
  stamps.vio_off??=s.fault_s; if(!flight.mission)stamps.vio_map??=stamps.back_entry;
  else if(stamps.brake!=null)stamps.vio_map??=stamps.wp_resume??stamps.rtl_start??rows.find(r=>r.stage==='out'&&r.t>stamps.brake)?.t;
  if(s.touch_s!=null)stamps.contact=s.touch_s;
  const approxContact=live&&rows.find(r=>r.stage==='cut'&&r.landed===1);
  if(approxContact&&stamps.contact==null)stamps.contact=approxContact.t;
  if(s.disarm_s!=null)stamps.disarm=s.disarm_s;
  scrub.max=end-begin;
  const jumpTimes=[['lift',s.lift_s==null?'起飞指令':'离地',s.lift_s??stamps.takeoff],['vio_off',surveyGap?'返航 VIO 注入断流':flight.mission?.fault?'VIO 注入断流':'VIO 失效'],['brake',flight.mission?.moving?'光流制动':'制动'],['new_epoch','VIO 重置'],
    ['vio_map',flight.mission?'恢复导航':'恢复返航'],['align','对准'],['contact',s.touch_s==null?'判落':'触地'],['disarm','上锁']];
  if(flight.mission){
    jumpTimes.push(['rtl_requested','请求回库'],['rtl_start','执行回库']);
    const plans=[];
    const egoEvents={ego_start:'开始绕行',ego_replan:'重规划',ego_brake:'避障制动',ego_resume:'回到航线'};
    const counts={};
    for(const [t,key,seq] of flight.events||[]){
      if(!Object.hasOwn(egoEvents,key))continue;
      const n=counts[key]=(counts[key]||0)+1;
      const id=n===1?key:key+'_'+n;
      stamps[id]=t;
      if(!live&&(key==='ego_start'||key==='ego_replan')){
        plans.push(new Option('#'+(seq||plans.length+1)+' · '+fmt(t-begin)+' s',id));
      }
      if(key!=='ego_replan'||n===1)jumpTimes.push([id,egoEvents[key]+(n>1?' '+n:''),t]);
    }
    $('egoPlans').hidden=!plans.length;
    if(plans.length)$('egoPlans').replaceChildren(new Option('EGO 轨迹 · '+plans.length,''),...plans);
    if(Number.isFinite(s.crossing_pass_s??s.crossing_s)){
      stamps.crossing=s.crossing_pass_s??s.crossing_s;
      jumpTimes.push(['crossing',s.crossing_pass_s!=null?'过箱时同步':'首段同步']);
    }
    if(Number.isFinite(s.ego_nearest_s)){
      stamps.ego_nearest=s.ego_nearest_s;
      jumpTimes.push(['ego_nearest','过首箱']);
    }
    if(!flight.mission.moving&&!rows[0]?.ego_state)for(const [state,name] of [['brake','测距制动'],['bypass','绕行'],['retrace','原路绕回'],['blocked','受阻'],['resume','回到航线']]){
      const key='tof_'+state;
      const hits=(flight.events||[]).filter(v=>v[1]===key).map(v=>v[0]);
      if(!hits.length){
        const sample=rows.find(r=>r.tof_state===state);
        if(sample)hits.push(sample.t);
      }
      hits.forEach((t,i)=>{
        const id=i?key+'_'+(i+1):key;
        stamps[id]=t;
        jumpTimes.push([id,i?name+' '+(i+1):name,t]);
      });
    }
    for(const [t,k,n] of flight.events||[])if(k==='wp_reached'){
      stamps['wp'+n]=t;jumpTimes.push(['wp'+n,'航点 '+n,t]);
    }
    if(!live&&flight.mission.observe&&s.observation_mode==='live'&&Number.isInteger(s.observation_frame)){
      const sample=rows.find(r=>r.frame===s.observation_frame);
      if(sample&&observationState(flight,false)?.evidence){
        stamps.observation=sample.t;
        jumpTimes.push(['observation','识别帧']);
      }
    }
    jumpTimes.push(['wp_return','返程']);
    jumpTimes.sort(([a,,t],[b,,u])=>(t??stamps[a]??Infinity)-(u??stamps[b]??Infinity));
  }
  if(Number.isFinite(stamps.abort))jumpTimes.push(['abort','中止']);
  jumps=[];
  for(let [k,name,t] of jumpTimes){
    t??=stamps[k];if(!Number.isFinite(t))continue;
    const b=document.createElement('button'),label=document.createElement('b'),val=document.createElement('span');
    label.textContent=name;val.textContent=fmt(t-begin)+'s';b.append(label,val);b.classList.toggle('loss',k==='abort'||k==='vio_off'||k.startsWith('ego_brake')||k.startsWith('tof_')&&!k.startsWith('tof_resume'));
    b.onclick=()=>{
      play(false);seek(t);
      if(k==='observation')$('frontOverlay').click();
    };
    b.disabled=live;
    jumps.push([b,t]);
  }
  $('jumps').replaceChildren(...jumps.map(j=>j[0]));
  const a=stamps.vio_off??stamps.brake,z=stamps.vio_map??end;
  $('gap').style.left=100*((a??begin)-begin)/(end-begin||1)+'%';
  $('gap').style.width=a==null?'0':100*(z-a)/(end-begin||1)+'%';
}
function status(){
  returnStatus();
  const s=info();
  $('egoScore').hidden=$('egoRule').hidden=!flight.mission?.moving||live;
  if(!$('egoScore').hidden){
    const degrees=x=>Number.isFinite(x)?fmt(x,1)+'°':'—';
    const mission=flight.mission;
    const crossing=mission.crossing?(mission.manual?'手动布障':'三箱 '+syncResult(s))+'，各箱净距下界 '+mission.crossing.map((_,i)=>fmt((s['moving_margin'+(i+1)+'_m']??NaN)*100,1)).join(' / ')+' cm。':'';
    const delta=s.fault_crossing_delta_s;
    const cut=s.fault_in_ego==null?'':'断流 · '+cutLabel(mission,s)+(Number.isFinite(delta)?'，比同步过线'+(delta<0?'早':'晚')+fmt(Math.abs(delta),3)+' s':'')+'。';
    const rule=s.crossing_manual?'手动布设不评定全项 30 s。':
      s.crossing_version===2?'全项通过要求飞机过箱时三箱同步越线，仿真和墙钟均在解锁后 30 s 内自动上锁。':
      flight.mission.crossing?'旧规只要求首段内同步越线。':'旧版仅考核首箱通过情况。';
    set('egoRule',cut+crossing+'机头与速度方向的夹角按水平速度 ≥ 0.35 m/s 统计。方向变化 ≥ 30°/s 计入转弯。'+rule+'详细口径见架次对比。');
    $('egoScore').classList.toggle('failed',s.crossing_manual?!s.success:s.strict_30===0);
    dl('egoScore',[[s.crossing_manual?'任务状态':'全项 30 s',verdict(s)],['上锁用时 · 墙钟',fmt(s.wall_arm_to_disarm_s)+' s'],
      ['航向差 P95',degrees(s.course_p95_deg)],['转弯 P95',degrees(s.turn_p95_deg)],
      ['连续绕行',continuity(s)],['净距下界',fmt(100*(s.moving_margin_m??NaN),1)+' cm'],
      ['绕行最低速',fmt(s.ego_min_mps)+' m/s'],['运动中 / 采纳',accepted(s)],['规划 P95',fmt(s.ego_p95_ms,1)+' ms'],
      ['VIO 恢复',fmt(s.recovery_s)+' s']]);
  }
  $('launch').lastChild.textContent=flight.mission&&!$('monitor').hidden?replayLabel(flight.mission):'启动仿真';
  set('mode',live?'实时':flight.state==='failed'?'中止记录':'回放',live?'badge live':'badge');
  for(const id of ['rate','time','play','rewind']) $(id).disabled=live||!rows.length;
  $('worst').disabled=live||!rows.length;
  const stop=abortInfo(flight,rows);
  $('outcome').classList.toggle('stopped',!!stop);
  if(stop||live||!s.lift_to_disarm_s){
    $('length').parentNode.querySelector('small').hidden=live;
    set('outcome',stop?'仿真中止 · '+stop.reason:flight.message||'仿真准备中');
    set('msg',stop?.detail||(flight.log||[]).slice(-2).join(' · ')||flight.message||'');
  }else{
    $('length').parentNode.querySelector('small').hidden=false;
    const headline=(legacySurvey(flight.mission)?'旧版 · 未区分阵营':s.rtl_success?'✓ 提前回库':s.success?'✓ 完成':'未通过')+'　离地至上锁 '+fmt(s.lift_to_disarm_s)+' s　·　';
    const armedTime=document.createElement('span');
    armedTime.className=s.arm_to_disarm_s>30?'over':'';
    armedTime.textContent='解锁至上锁 '+fmt(s.arm_to_disarm_s)+' s'+(s.arm_to_disarm_s>30?' 超时':'');
    $('outcome').replaceChildren(headline,armedTime,'　·　触地偏心 '+fmt(s.touch_xy_mm,1)+' mm');
    const clearance=s.cad_ok===0?'CAD 净空复核未通过。':'';
    set('msg',clearance+'空中水平误差 P95 '+fmt(100*s.xy_p95_m,1)+' cm，返航 VIO 可用率 '+fmt(s.return_time_pct,1)+'%。解锁至上锁 '+fmt(s.arm_to_disarm_s)+' s（墙钟 '+fmt(s.wall_arm_to_disarm_s,3)+' s），离地至上锁墙钟 '+fmt(s.wall_lift_to_disarm_s)+' s。实时因子 '+fmt(s.rtf,3)+'。');
  }
}
function detourAt(row,events=[]){
  if(row.ego_state||flight.mission?.moving||!Number.isFinite(row.tof_x)||!Number.isFinite(row.tof_y))return {targets:[],retrace:false};
  const target=[row.tof_x,row.tof_y];
  const event=events.findLast(([t,key])=>t<=row.t+.00001&&
    ['tof_bypass','tof_retrace','tof_resume','tof_brake','tof_blocked'].includes(key));
  const retrace=event?.[1]==='tof_retrace';
  const path=event?.[2],result={targets:[target],retrace};
  if(!retrace&&event?.[1]!=='tof_bypass')return result;
  if(!Array.isArray(path)||!path.every(p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite)))return result;
  // 日志坐标保留毫米。当前点不能唯一匹配时只画遥测目标，不沿用旧路线。
  const matches=path.flatMap(([x,y],i)=>Math.hypot(x-target[0],y-target[1])<.001?[i]:[]);
  if(matches.length===1)result.targets.push(...path.slice(matches[0]+1));
  return result;
}
const egoNames={cruise:'巡航',plan:'规划',track:'跟踪',brake:'制动',stale:'读数过期',hold:'悬停',relock:'重定位',return:'返航',idle:'待命'};
function showEgo(r){
  const enabled=flight.mission?.moving||r.ego_state;
  $('egoStatus').hidden=!enabled;
  $('moverLegend').hidden=!r.movers?.length;
  $('egoLegend').hidden=activeSpline(r).length<2;
  if(!enabled)return;
  const state=egoNames[r.ego_state]||r.ego_state||'等待规划';
  const report=['EGO',state];
  const tracking=r.ego_state==='track';
  if(r.ego_keep&&tracking)report.push('绕行中');
  if(r.ego_id>0)report.push((tracking?'#':'上次 #')+r.ego_id);
  if(Number.isFinite(r.ego_ms)&&r.ego_ms>0)report.push(fmt(r.ego_ms,1)+' ms');
  set('egoStatus',report.join(' · '),['brake','stale'].includes(r.ego_state)?'warn':'');
  if(r.movers?.length)set('moverLegend',(flight.mission?.crossing?.some(b=>!b.amp)?'场景箱体 ×':'移动障碍 ×')+r.movers.length);
}
function render(force=false){
  const r=rows[pick],s=info();if(!r||(!force&&lastRender===pick))return;
  lastRender=pick;
  const t=cursor, inGap=t>=(stamps.vio_off??stamps.brake)&&t<(stamps.vio_map??Infinity);
  const cut=t>=(stamps.vio_off??stamps.brake)&&t<(stamps.vio_on??stamps.new_epoch??stamps.vio_map??Infinity);
  const landed=t>=stamps.contact, disarmed=t>=stamps.disarm;
  const {targets,retrace}=detourAt(r,flight.events);
  showEgo(r);
  $('bypassLegend').hidden=!targets.length;
  if(targets.length)set('bypassLegend',(retrace?'原路绕回':'测距绕行')+' · '+targets.length+' 点');
  let phase=names[r.stage]||r.stage;
  if(flight.mission){
    if(r.stage==='out')phase='飞往航点';
    if(r.stage==='back_entry')phase='逆序返航';
    if(r.stage==='home'&&stamps.rtl_direct!=null)phase='直返 P01';
    if(inGap&&r.stage==='back_entry'&&stamps.survey_gap_begin!=null)phase=cut?'返航 VIO 注入断流':'返航重定位中';
    if(r.tof_state==='brake')phase='测距制动';
    if(r.tof_state==='bypass'&&!r.ego_state&&!flight.mission.moving)phase=retrace?'原路绕回':'测距绕行';
    if(r.tof_state==='blocked')phase='航路受阻';
    if(r.ego_state){
      if(['brake','stale'].includes(r.ego_state))phase='避障制动';
      else if(r.ego_keep&&r.ego_state==='track')phase='EGO 绕行';
    }
    routeAt(t);
  }
  if(inGap&&r.stage==='out')phase=flight.mission?.fault?'VIO 注入断流':'VIO 中断';
  if(landed)phase=disarmed?(s.auto_disarm?'已自动上锁':'已上锁'):'已接地';
  const stopped=pick===rows.length-1&&abortInfo(flight,rows);
  if(stopped)phase=stopped.reason;
  else if(flight.state==='failed'&&pick===rows.length-1)phase='任务未通过';
  set('phase',phase);$('phase').parentNode.classList.toggle('warn',!!stopped||inGap||['brake','bypass','blocked','stale'].includes(r.tof_state));
  set('speed',fmt(stats.speed(r)));set('height',fmt(stats.height(r)));
  set('error',landed?'—':fmt(stats.error(r),1),!landed&&stats.error(r)>10?'warn':'');
  set('flowQ',r.flow_q??'—');set('armed',disarmed?'已上锁':r.armed?'已解锁':'未解锁',r.armed&&!disarmed?'ok':'');
  const state=landed?'已接地':cut?'已中断':inGap&&!stopped?'重定位中':r.vio_ok?'可用':r.tag?'机位接管':r.stage==='boot'?'待起飞':'未融合';
  set('vio',state,cut?'bad':inGap&&!stopped?'warn':r.vio_ok&&!landed?'ok':'');
  set('coordinates','X '+fmt(r.tx)+'　 Y '+fmt(r.ty)+'　 Z '+fmt(r.tz)+' m');
  const yaw=r.tyaw*180/Math.PI,course=Math.atan2(r.tvy,r.tvx)*180/Math.PI;
  const angle=Math.abs((course-yaw+540)%360-180);
  set('direction','机头 '+fmt(yaw,1)+'°　'+(stats.speed(r)>=.35?'速度方向 '+fmt(course,1)+'°　夹角 '+fmt(angle,1)+'°':'低于 0.35 m/s · 夹角 —'));
  const preflight=live&&stamps.takeoff==null;
  set('now',preflight?'预检':fmt(Math.max(0,t-begin)));set('length',live?'实时':fmt(end-begin));scrub.value=t-begin;
  $('progress').style.width=100*Math.max(0,t-begin)/(end-begin||1)+'%';
  for(const [b,stamp] of jumps)b.classList.toggle('past',stamp<=t+.00001);
  set('epoch','VIO #'+r.epoch);
  const xyz=key=>['x','y','z'].map(k=>fmt(r[key+k])).join(' / ')+' m';
  dl('navData',[['真值 XYZ',xyz('t')],['估计 XYZ',landed?'—':xyz('')],['下视测距',Number.isFinite(r.distance)?fmt(r.distance,3)+' m':'超出量程'],
    ['可见 ID',r.visible_ids||'—'],['P01 采用',r.tag?r.tag_ids:'—']]);
  sensors.draw(flight.images,live,rows,pick);
  arena?.update(rows,pick,stamps.contact,targets,flight.field?.motion);
  showMechanism(r.t);
  if(force||performance.now()-lastChart>75) chart();
}
function chart(){
  const canvas=$('plot'),w=canvas.clientWidth,h=canvas.clientHeight,d=window.devicePixelRatio||1;
  if(!rows.length||!w||!h||begin>=end)return;
  lastChart=performance.now();
  canvas.width=w*d;canvas.height=h*d;
  const c=canvas.getContext('2d');c.scale(d,d);c.font='12px Consolas, monospace';
  const pts=rows.filter(r=>r.t>=begin&&r.t<=Math.min(end,stamps.contact??Infinity));
  const values=pts.map(stats[signal]).filter(Number.isFinite);
  const roof=Math.max(1,Math.ceil(Math.max(...values)));
  const floor=signal==='height'?Math.floor(Math.min(0,...values)):0;
  const x=t=>36+(w-47)*(t-begin)/(end-begin),y=v=>h-24-(h-40)*(v-floor)/(roof-floor);
  const off=stamps.vio_off??stamps.brake;
  if(off!=null){
    c.fillStyle='#fdb75a20';c.fillRect(x(off),10,x(stamps.vio_map??end)-x(off),h-34);
  }
  const divisions=floor<0?2*(roof-floor):4;
  for(let j=0;j<=divisions;j++){
    const v=floor+(roof-floor)*j/divisions;
    c.fillStyle='#9ab1c3';c.strokeStyle=floor<0&&v===0?'#587385':'#263844';
    c.fillText(String(v),1,y(v)+4);
    c.beginPath();c.moveTo(36,y(v));c.lineTo(w-10,y(v));c.stroke();
  }
  for(let i=0;i<end-begin;i+=5)c.fillText(i+'s',x(begin+i)-5,h-5);
  c.strokeStyle='#6ce9de';c.lineWidth=1.8;c.beginPath();
  let gap=true;
  for(const r of pts){
    const v=stats[signal](r);
    if(!Number.isFinite(v)){gap=true;continue}
    if(gap)c.moveTo(x(r.t),y(v));
    else c.lineTo(x(r.t),y(v));
    gap=false;
  }
  c.stroke();
  c.strokeStyle='#e9f5fc';c.lineWidth=1;c.beginPath();c.moveTo(x(cursor),10);c.lineTo(x(cursor),h-24);c.stroke();
}
async function load(id){
  const n=++version; current=id;runs.value=id;play(false);lastRender=-1;
  rows=[];flight={};stamps={};pick=0;waiting=true;lastWP='';rtlError='';
  $('wpInfo').hidden=$('observationStatus').hidden=true;set('wpProgress','');arena?.route?.([]);
  $('arena').style.visibility='hidden';
  $('plot').width=$('plot').width;
  $('progress').style.width=$('gap').style.width='0';
  set('phase','准备中');
  showMechanism();
  set('loading','正在读取飞行数据…');$('loading').hidden=false;
  $('worst').disabled=true;
  $('liveJump').hidden=!active||id===active;
  sensors.reset();armor.reset();
  for(const id of ['bypassLegend','egoStatus','egoLegend','moverLegend','egoPlans','egoScore','egoRule'])$(id).hidden=true;
  for(const name of ['speed','height','error','flowQ','vio','armed','coordinates','outcome','msg','epoch','direction','now','length'])set(name,'—');
  $('navData').replaceChildren();$('jumps').replaceChildren();
  const poll=async()=>{
    if(n!==version)return;
    try{
      const data=await api('run/'+encodeURIComponent(id)+'?after='+rows.length);
      if(n!==version)return;
      const first=!rows.length,wasLive=live;
      flight=data;live=liveState(data.state);
      sensors.setTmf(flight.mission?runProfile(flight).label:'');
      const legacy=legacySurvey(flight.mission);
      const observed=(legacy?sceneName:targetName)(flight.mission?.observe,flight.mission?.team);
      set('editFlight',legacy?'重选观测任务 ↗':observed?'编辑观测航线 ↗':'编辑此航线 ↗');
      if(observed&&first)paintObservation(flight,live,null,false);
      const dock=sideName(flight.mission?.team)+' P01';
      set('missionTitle',observed?(legacy?'旧版 · '+observed+'观测':dock+' → '+observed):flight.mission?.manual?'手动布障 · '+dock:flight.mission?.crossing?'三箱场景 '+flight.mission.moving+' · '+dock:flight.mission?.moving?'移动避障 '+flight.mission.moving+' · '+dock:flight.mission?'航点任务 · '+dock:'东线 · P01 回库');
      $('wpInfo').hidden=!flight.mission;
      $('monitor').classList.toggle('custom',!!flight.mission);
      if(flight.mission&&first)set('wpProgress',flight.mission.name+' · 共 '+flight.mission.points.length+' 点');
      if(!data.offset) rows=data.rows;else rows.push(...data.rows);
      events();status();waiting=false;
      $('loading').hidden=!!rows.length;
      if(rows.length)$('arena').style.visibility='visible';
      if(!rows.length){set('loading',data.message);set('phase',live?'启动中':'无记录');if(!live&&active===id)await list()}
      else if(live){demo=false;cursor=rows.at(-1).t;pick=rows.length-1;render(true)}
      else if(!first&&wasLive){seek(end);await list()}
      else{
        let key=n===1?url.get('event'):null;
        if(key==='bypass'||key==='retrace'||key==='blocked'||(key==='brake'&&stamps.brake==null))key='tof_'+key;
        if((key==='worst'||key==='heading')&&rows.length&&worst(key==='heading'?'angle':'error'))return;
        if(key&&Number.isFinite(stamps[key])){seek(stamps[key]);return}
        if(Number.isFinite(stamps.abort)){seek(end);return}
        const moment=stamps.ego_start??stamps.vio_off??begin;
        seek(moment-1.0);
        if(!$('monitor').hidden&&!matchMedia('(prefers-reduced-motion: reduce)').matches)play(true);
      }
      if(live)setTimeout(poll,135);
    }catch(e){
      if(n!==version)return;
      online(false);set('loading','连接中断，正在重连…');$('loading').hidden=false;set('msg',e.message);
      setTimeout(poll,1600);
    }
  };
  await poll();
}
function step(t){
  if(offline)return;
  if(playing&&!waiting&&!live&&rows.length&&!$('monitor').hidden){
    if(prev)cursor=Math.min(end,cursor+Math.min(300,t-prev)*.001*Number($('rate').value));
    prev=t;pick=nearest(cursor);render();
    if(cursor>=end){
      play(false);render(true);
      if(demo)setTimeout(()=>{if(demo&&!live&&!waiting){seek(begin);play(true)}},3000);
    }
  }
  requestAnimationFrame(step);
}
function toggle(){
  if(live||waiting||!rows.length)return;
  if(!playing&&cursor>=end)seek(begin);
  play(!playing);
}
function choose(wrapper,attr,fn){
  for(const b of $(wrapper).querySelectorAll('button'))b.onclick=()=>{
    for(const el of b.parentNode.children)el.classList.toggle('selected',el===b);
    fn(b.dataset[attr]);
  };
}
function worst(metric){
  if(live||waiting)return;
  const value=stats[metric],air=rows.filter(r=>r.t>=begin&&r.t<=(stamps.contact??end)&&Number.isFinite(value(r)));
  if(!air.length)return;
  play(false);
  document.querySelector('[data-signal='+metric+']').click();
  seek(air.reduce((a,b)=>value(a)>value(b)?a:b).t);
  return true;
}
$('worst').onclick=()=>worst(signal==='angle'?'angle':'error');
choose('filters','group',value=>{group=value;updateHistory()});
const fieldView=$('fieldView');
function showMechanism(t){
  const name=fieldView.value,config=flight.field?.motion;
  $('fieldStatus').hidden=!name;
  if(!name)return;
  if(!config||!Number.isFinite(t)){
    set('fieldStatus','无机构记录 · 静态');
    return;
  }
  const delta=displacement(name,config,t);
  const value=name.startsWith('dart_')?fmt(delta*100,1)+' cm':fmt(delta*180/Math.PI%360,1)+'°';
  set('fieldStatus','仿真 '+fmt(t)+' s · 推算 '+value);
}
fieldView.onchange=()=>{
  if(!fieldView.value)return document.querySelector('#views [data-view="iso"]').click();
  for(const b of $('views').children)b.classList.remove('selected');
  arena?.view(fieldView.value);
  showMechanism(rows[pick]?.t);
};
choose('views','view',v=>{
  fieldView.value='';showMechanism();
  arena?.view(v);
});
choose('curves','signal',v=>{
  signal=v;set('worst',v==='angle'?'定位最大航向差 ↗':'定位最大水平误差 ↗');chart();
});
$('egoPlans').onchange=({target})=>{
  const t=stamps[target.value];
  if(!live&&Number.isFinite(t)){play(false);seek(t)}
  target.value='';
};
$('rewind').onclick=()=>{play(false);seek(begin)};
$('play').onclick=toggle;
scrub.oninput=()=>{play(false);seek(begin+Number(scrub.value))};
$('plot').onclick=e=>{
  if(live)return;
  play(false);seek(begin+(end-begin)*(e.offsetX-36)/Math.max(1,$('plot').clientWidth-47));
};
$('full').onclick=async()=>{
  const box=$('arena').parentElement;
  if(document.fullscreenElement)await document.exitFullscreen();
  else if(box.requestFullscreen)await box.requestFullscreen();
  else box.classList.toggle('expanded');
};
for(const b of document.querySelectorAll('.close'))b.onclick=()=>b.closest('dialog').close();
runs.onchange=()=>load(runs.value);
$('watch').onclick=()=>compare(false);
$('history').onclick=()=>{compare(true);list().catch(()=>online(false))};
$('toLive').onclick=()=>{if(active)load(active)};
plan.onchange=()=>{
  const p=rec(plan.value);if(!p)return;
  dl('config',[['故障段速度',fmt(p.speed)+' m/s'],['从东线入口起算',fmt(p.trigger)+' m'],['VIO 停更',fmt(p.gap,1)+' s'],['起降机位','P01 · 100–107']]);
};
$('launch').onclick=()=>{
  play(false);
  if(flight.mission&&!$('monitor').hidden){planning(flight.mission);return}
  pendingMission=null;dialogMode(false);plan.value=rec()?.mission?'F6':rec()?.source||'F6';plan.onchange();
  set('submitInfo','只运行本机仿真。关闭页面后本次飞行会继续，结果保留在历史记录中。');
  $('runModal').showModal();
};
$('startForm').onsubmit=async e=>{
  e.preventDefault();if(offline||$('confirm').disabled)return;
  $('confirm').disabled=true;
  try{
    const data=await post('start',pendingMission?{mission:pendingMission}:{id:plan.value});
    active=data.id;online(true);$('runModal').close();compare(false);await list();await load(data.id);
  }catch(ex){set('submitInfo',ex.message);await list().catch(()=>online(false))}
  finally{$('confirm').disabled=false}
};
window.addEventListener('resize',()=>{arena?.resize();chart()});
document.addEventListener('keydown',e=>{
  if(live||e.target.closest('input,select,button,dialog')||$('monitor').hidden)return;
  if(e.code==='Space'){e.preventDefault();toggle()}
  if(['ArrowLeft','ArrowRight'].includes(e.key)){
    e.preventDefault();play(false);seek(rows[pick+(e.key==='ArrowRight'?1:-1)]?.t??cursor);
  }
});
function flatView(box){
  box.replaceChildren();const canvas=document.createElement('canvas');box.append(canvas);
  let mode='iso';
  function update(list,i){
    const r=list[i];if(!r)return;
    const d=window.devicePixelRatio||1,w=box.clientWidth,h=box.clientHeight;
    canvas.width=w*d;canvas.height=h*d;const c=canvas.getContext('2d');c.scale(d,d);
    const plan=flight.mission?.points||[];
    const limits=[...plan,...movingPreview(flight.mission?.moving,flight.mission?.crossing).flatMap(m=>[1,-1].map(d=>({x:m.x+d*m.dx,y:m.y+d*m.dy})))];
    const sign=flight.mission?.team==='red'?-1:1,home=homeFor(flight.mission?.team);
    const xs=[home.x,...limits.map(p=>p.x)],ys=[home.y,...limits.map(p=>p.y)];
    const spanX=Math.max(...xs)-Math.min(...xs),spanY=Math.max(...ys)-Math.min(...ys);
    const center=mode==='follow'?[r.tx,r.ty]:mode==='field'?[0,0]:plan.length?
      [Math.min(...xs)+spanX/2,Math.min(...ys)+spanY/2]:[.42,2.55];
    const k=mode==='field'?Math.min(w/29,h/17):mode==='follow'?Math.min(w,h)/2.2:Math.min(w/Math.max(6.6,1.25*spanX),h/Math.max(5.2,1.4*spanY));
    const x=a=>w/2+(a-center[0])*k,y=a=>h/2-(a-center[1])*k;
    c.strokeStyle='#20333f';c.beginPath();
    for(let m=-18;m<=18;m++){c.moveTo(x(m),0);c.lineTo(x(m),h);c.moveTo(0,y(m));c.lineTo(w,y(m))}
    c.stroke();c.fillStyle='#a9c4cf';c.font='13px monospace';c.fillText('2D · ENU',14,h-68);
    for(const [a,b] of [[.898,1.025],[1.025,.898],[1.039,1.167],[1.167,1.039]]){
      c.save();c.translate(x(sign*a),y(sign*b));c.rotate(-Math.PI/4);c.fillStyle=a===.898?(sign<0?'#ff7683':'#439bff'):'#798893';
      c.fillRect(-.094*k,-.083*k,.188*k,.166*k);c.restore();
    }
    c.fillStyle='#dcebf3';c.fillText('P01',x(home.x)-12,y(home.y)+17);c.fillText('东线入口',x(-1.4*sign)-28,y(4*sign)-18);
    if(plan.length){
      c.beginPath();c.moveTo(x(home.x),y(home.y));
      for(const p of plan)c.lineTo(x(p.x),y(p.y));
      if(flight.mission.moving&&!flight.mission.manual)c.closePath();
      c.strokeStyle='#b8e8ff';c.lineWidth=1;c.setLineDash([6,4]);c.stroke();
    }
    for(const prefix of ['t','']){
      c.strokeStyle=prefix?'#64eadc':'#ffb451';c.lineWidth=prefix?3:1.8;c.setLineDash(prefix?[]:[6,4]);c.beginPath();
      for(let j=0;j<=i;j++){
        const p=list[j];if(!prefix&&p.t>stamps.contact)break;
        c.lineTo(x(p[prefix+'x']),y(p[prefix+'y']));
      }c.stroke();
    }
    if(flight.mission?.obstacle){
      const p=obstacleCenter(flight.mission.points,flight.mission.team);
      if(p){c.fillStyle='#ff812a';c.fillRect(x(p.x-.19),y(p.y+.19),.38*k,.38*k)}
    }
    c.setLineDash([]);
    for(const [u,v,,sx,sy] of r.movers||[]){
      c.fillStyle='#ff5987c9';c.fillRect(x(u-sx/2),y(v+sy/2),sx*k,sy*k);
    }
    const spline=activeSpline(r);
    if(spline.length>1){
      c.strokeStyle='#bee765';c.lineWidth=3;c.beginPath();
      for(const [u,v] of spline)c.lineTo(x(u),y(v));
      c.stroke();
    }
    const {targets}=detourAt(r,flight.events);
    if(targets.length){
      c.strokeStyle='#ff8e35';c.lineWidth=3;c.setLineDash([8,5]);
      c.beginPath();c.moveTo(x(r.tx),y(r.ty));
      for(const [u,v] of targets)c.lineTo(x(u),y(v));
      c.stroke();c.setLineDash([]);
      for(const [u,v] of targets){
        c.beginPath();c.arc(x(u),y(v),5,0,Math.PI*2);c.stroke();
      }
    }
    c.translate(x(r.tx),y(r.ty));c.rotate(-r.tyaw);
    c.fillStyle='#c9fcff';c.beginPath();c.moveTo(15,0);c.lineTo(-10,10);c.lineTo(-6,0);c.lineTo(-10,-10);c.fill();
  }
  return {update,resize(){update(rows,pick)},view(v){mode=v;update(rows,pick)}};
}
async function scene(){
  if(offline)return;
  try{
    const {createArena}=await import('./arena.js');
    arena=createArena($('arena'));
    const view=[...document.querySelectorAll('#views button')].find(b=>b.dataset.view===url.get('view'));
    if(view)view.click();
    if(await arena.ready){
      $('fieldControl').hidden=false;
      $('fieldControl').title='按架次参数和 Gazebo 仿真时间推算关节位置，点击常规视角恢复航线显示';
      const name=url.get('view');
      if([...fieldView.options].some(o=>o.value&&o.value===name)){
        fieldView.value=name;
        fieldView.onchange();
      }
    }
  }catch(err){
    console.warn('3D 加载失败，使用平面图',err);
    arena?.dispose?.();arena=flatView($('arena'));
    const iso=document.querySelector('[data-view="iso"]');iso.hidden=true;
    document.querySelector('[data-view="top"]').click();
  }
  $('arena').setAttribute('aria-busy','false');
  lastWP='';render(true);
}
async function init(){
  try{await list()}catch(e){online(false);set('loading','等待本机仿真服务…');setTimeout(init,1800);return}
  if(offline)return planning();
  const target=rec(url.get('run'))?.id;
  await load(target||active||'F6');
  if(url.get('page')==='plan'){
    const template=movingPlan(Number(url.get('moving')),Number(url.get('tmf_size')),url.get('team'));
    planning(template??(target?flight.mission:null));
  }
  if(url.get('page')==='moving'){
    compare(true);
    document.querySelector('[data-group="moving"]').click();
  }
  setInterval(()=>{if(!live||$('monitor').hidden)list().catch(()=>online(false))},5000);
}
scene();init();requestAnimationFrame(step);
