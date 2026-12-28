const locations=new Map([['outpost','前哨站'],['base','基地']]);
export const sceneName=key=>locations.get(key);
export const sideName=team=>team==='red'?'红方':'蓝方';
export const opponent=team=>team==='red'?'blue':'red';
export const legacySurvey=mission=>!!mission?.observe&&mission.observe_side!==opponent(mission.team);
export const targetName=(key,team)=>sceneName(key)?sideName(opponent(team))+sceneName(key):null;

export function surveyRequest(kind,team,attack=false){
  const request={observe:kind};
  if(team)request.team=team;
  request.radar_board=true;
  if(attack===true)request.attack=true;
  return request;
}

export function startRequest(mission){
  if(!mission?.observe)return mission;
  if(!sceneName(mission.observe))throw new Error('未知观测场景');
  if(legacySurvey(mission))throw new Error('请重新选择对方观测任务。');
  if(mission.editable)return mission;
  return surveyRequest(mission.observe,mission.team,mission.attack===true);
}

export function fixedRoute(kind,reply,team='blue',attack=false){
  const m=reply?.mission;
  if(m?.radar_board!==true)throw new Error('校验未保留雷达双板设置，请检查仿真服务版本。');
  if(Boolean(m?.attack)!==Boolean(attack))throw new Error('校验未保留装甲板攻击设置，请检查仿真服务版本。');
  if(!sceneName(kind)||m?.observe!==kind||(m.team??'blue')!==team||legacySurvey(m)||!Array.isArray(m.points)||!m.points.length||
      m.moving||m.crossing||m.obstacle||m.manual||reply.inserted?.length||
      !m.points.every(p=>p&&[p.x,p.y,p.h,p.speed,p.hold].every(Number.isFinite)))
    throw new Error('未取得匹配的固定观测航线，请重新检查。');
  return m;
}

export function routeKey(m){
  return JSON.stringify([m.observe,m.observe_side,!!m.attack,m.fault,m.gap,m.points.map(p=>[p.x,p.y,p.h,p.speed,p.hold,p.yaw])]);
}

// 新架次只展示与当前原图同一架次、同一帧号的识别图。
export function plateImage(frame,raw,annotated){
  const kinds=annotated?.[2];
  if(!Number.isInteger(frame)||frame<=0||raw?.[0]!==frame||annotated?.[0]!==frame||
      !Array.isArray(kinds)||!kinds.every(k=>sceneName(k)))return null;
  const no=String(frame).padStart(4,'0')+'.jpg';
  if(typeof raw[1]!=='string'||!raw[1].endsWith('/front_'+no)||
      annotated[1]!==raw[1].replace('/front_'+no,'/plates_'+no))return null;
  return annotated;
}

export function plateCaption(kinds){
  const counts=[];
  for(const [key,name] of locations){
    const n=kinds.filter(k=>k===key).length;
    if(n)counts.push(name+' × '+n);
  }
  return counts.length?'装甲板 · '+counts.join(' · '):'本帧未检出装甲板';
}

export function observationState(flight,live,stage,finished){
  const legacy=legacySurvey(flight.mission);
  const name=(legacy?sceneName:targetName)(flight.mission?.observe,flight.mission?.team);
  if(!name)return null;
  const score={...flight.summary,...flight.score};
  if(flight.mission?.attack){
    const ok=score.attack_ok;
    let detail;
    if(live){
      detail=stage==='abort'?'任务中止':finished?'攻击结束':stage==='attack'?'跟踪撞击中':flight.state==='running'?'前往观测点':'准备攻击';
    }else{
      const passed=ok==null?null:ok===1&&score.success===1&&score.session_state==='COMPLETE';
      detail=passed==null?'等待判读':passed?'整架次通过':ok===1?'板面达标，飞行未确认通过':'攻击未通过';
      if(Number.isFinite(score.attack_speed_mps))detail+=' · 撞击 '+score.attack_speed_mps.toFixed(2)+' m/s';
      if(Number.isFinite(score.attack_impact_s))detail+=' @ '+score.attack_impact_s.toFixed(2)+' s';
      if(ok===0&&score.attack_note==='too_slow')detail+=' · 低于 3 m/s';
      return {label:name+'装甲板攻击 · '+detail,passed,evidence:null,plates:true,frame:null,stamp:score.attack_impact_s};
    }
    return {label:name+'装甲板攻击 · '+detail,passed:null,evidence:null,plates:true,frame:null,stamp:null};
  }
  const plates=score.observation_mode==='live'||Array.isArray(flight.images?.plates);
  let detail,passed;
  if(live){
    if(flight.state==='scoring')detail=plates?'复核识别与回库记录':'飞后判读中';
    else if(flight.return_requested&&!finished)detail='提前回库';
    else if(finished)detail=plates?'观测结束 · 自动回库':'采集结束 · 回库后判读';
    else if(stage==='out')detail=plates?'前视实时识别中':'按固定航线采集前视';
    else if(stage==='boot'||stage==='takeoff'||!stage)detail='准备采集前视';
    else detail='等待观测段完成';
  }else{
    const ok=score.observation_ok,count=score.observation_frames,total=score.observation_total;
    passed=ok===1?true:ok===0?false:null;
    detail=passed==null?'无判读结果':passed?'观测通过':'观测未通过';
    if(score.range_ok!=null){
      if(score.range_ok!==1||score.hold5_ok!==1){
        passed=false;
        detail='近距观测未通过';
      }
      if(score.hold5_ok!==1)detail+=' · 悬停不足 5 s';
      detail+=score.range_samples>0?' · 1 m 内 '+score.range_valid+'/'+score.range_samples+' 点':' · 无有效测距记录';
    }
    const reason={camera_log:'图像记录异常',incomplete_stop:'停留未完成',
      insufficient_frames:'采集帧不足',unconfirmed:plates?'检出不足':'场景匹配不足'}[score.observation_note];
    if(passed===false&&reason)detail+=' · '+reason;
    if(Number.isFinite(count))detail+=(plates?' · 检出 ':' · 匹配 ')+count+(Number.isFinite(total)?' / '+total:'')+' 帧';
    if(score.box50_ok!=null){
      if(score.box50_ok===0&&passed){
        passed=false;
        detail=detail.replace('观测通过','观测未通过');
      }
      detail+=' · 框准 '+score.box50_frames+'/'+total+' 帧';
    }
    if(score.survey_gap_s>0){
      detail+=score.survey_gap_ok===1&&Number.isFinite(score.survey_recovery_s)?
        ' · 重定位 '+score.survey_recovery_s.toFixed(2)+' s':' · 重定位未通过';
    }
    if(score.observation_return_ok!=null)detail+=score.observation_return_ok===1?' · 已回库上锁':' · 回库未通过';
    if(!legacy&&score.observation_wall30!=null)detail+=score.observation_wall30===1?' · 30 s 内通过':' · 30 s 未达标';
  }
  if(legacy){
    passed=false;
    detail='旧版未区分阵营，不计入对方观测验收 · '+detail.replace('观测通过','旧版判读完成');
  }
  const frame=score.observation_frame;
  const raw=!live&&Number.isInteger(frame)&&flight.images?.front?.find(entry=>entry[0]===frame);
  const photo=plates?plateImage(frame,raw,flight.images?.plates?.find(entry=>entry[0]===frame)):raw;
  const url=photo?.[1];
  const evidence=typeof url==='string'&&url.startsWith('/api/image/'+flight.id+'/')?url:null;
  const label=plates?name+'装甲板'+(live?'':' · 飞行中识别'):name+(live?'':' · 飞后整景');
  return {label:label+' · '+detail,passed,evidence,plates,frame,stamp:score.observation_stamp};
}

export function paintObservation(flight,live,stage,finished){
  const status=document.getElementById('observationStatus'),state=observationState(flight,live,stage,finished);
  status.hidden=!state;
  if(!state)return;
  status.classList.toggle('warn',state.passed===false);
  status.replaceChildren(state.label);
  if(state.evidence){
    const link=document.createElement('a');
    link.href=state.evidence;link.target='_blank';link.rel='noopener';
    link.textContent=(state.plates?'识别帧 #':'前视 #')+state.frame+(Number.isFinite(state.stamp)?' · '+state.stamp.toFixed(2)+' s':'')+' ↗';
    status.append(link);
  }
}

// 预览每段用时固定，停留取模板值，位置只在原航段内插值。
export function surveyPreview(points,home,elapsed){
  let from=home,t=Math.max(0,elapsed);
  const path=[...points,...points.slice(0,-1).reverse(),home];
  for(const [i,to] of path.entries()){
    const returning=i>=points.length;
    if(t<2.5){
      const k=t/2.5;
      return {phase:returning?'原路返航':'去程',returning,
        pos:{x:from.x+(to.x-from.x)*k,y:from.y+(to.y-from.y)*k}};
    }
    t-=2.5;
    if(!returning&&to.hold){
      if(t<to.hold)return {phase:i===points.length-1?'停留观测':'途经点停留',pos:to,hold:true};
      t-=to.hold;
    }
    from=to;
  }
  return {phase:'已回到 P01',pos:home,returning:true,done:true};
}
