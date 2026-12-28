import {sceneName,sideName,targetName,legacySurvey,fixedRoute,routeKey,surveyPreview,surveyRequest} from './observe.js';
import {createPlanMap,legYaw,landing,homeFor,turnTeam} from './plan_map.js';
import {preset,sameBoxes,boxDescription,createBoxEditor} from './crossing.js';
const $=id=>document.getElementById(id);
const clone=p=>structuredClone(p);
const example={"name":"东线双点","points":[{"x":-1.4,"y":4,"h":0.58,"speed":1.2,"hold":0},{"x":1.6,"y":4,"h":0.58,"speed":2.925,"hold":0.2}],"fault":2,"gap":2.2};
const fast={"name":"东线 · 快速回库","points":[{"x":-1.4,"y":4,"h":0.58,"speed":1.56,"hold":0},{"x":1.6,"y":4,"h":0.58,"speed":3.375,"hold":0}],"fault":2,"gap":2.2};
const single={"name":"单段 · 提速与重定位","points":[{"x":-3.6,"y":4,"h":0.58,"speed":3.375,"hold":0}],"fault":1,"gap":2.2};
const circuit={"name":"环线 · 自定返程","points":[{"x":-0.22,"y":2.42,"h":0.58,"speed":1.3,"hold":0.2},{"x":-1.38,"y":4,"h":0.58,"speed":1.3,"hold":0.2},{"x":-0.44,"y":2.55,"h":0.58,"speed":1.2,"hold":0.2},{"x":0.9,"y":1.03,"h":0.58,"speed":1.2,"hold":0}],"fault":0,"gap":2.2};
const movingName=n=>'东线三箱横穿 · '+n;
const defaultName=p=>p.name===movingName(p.moving)||p.name==='东线移动避障 · '+p.moving||p.name==='东线 EGO · 移动障碍 '+p.moving;
export function tmfProfile(size){
  const sparse=size===16;
  const range=sparse?5.0:2.3,planning=sparse?3:2.3;
  const limit=Math.sqrt(.9**2+7.2*(planning-.75))-.9;
  return {label:sparse?'16×16':'32×32',hz:sparse?30:15,range,planning,limit};
}
export function movingPlan(n,size,team){
  if(![1,2,3].includes(n))return null;
  const plan=clone(fast);plan.radar_board=true;
  if(size===16||size===32)plan.tmf_size=size;
  plan.name=movingName(n);plan.moving=n;plan.fault=1;plan.crossing=preset(n);plan.points[1].speed=2.5;
  return team==='red'?turnTeam(plan,'red'):plan;
}
function onMovingRoute(m){
  const route=m.team==='red'?turnTeam(clone(fast),'red'):fast;
  return (m.fault===2||m.fault===1&&m.crossing)&&m.points.length===2&&!m.obstacle&&m.points.every((p,i)=>
    p.yaw==null&&['x','y','h','hold'].every(k=>p[k]===route.points[i][k]));
}
const empty=()=>({radar_board:true,name:'新航线',points:[],fault:0,gap:2.2});
const keys=['x','y','h','speed','hold'];
const storage='bb.27uc.plans.v1';
function read(){
  try{
    const data=JSON.parse(localStorage.getItem(storage));
    return Array.isArray(data)?data.filter(r=>r&&Array.isArray(r.points)&&r.points.length<=12):[];
  }catch{return []}
}
export function planner({check,start,canStart,current,offline=false}){
  let mission=empty(),index=-1,view,undo=[],saved=read(),busy=false,revision=0;
  let via=new Set(),inspection=null,home=homeFor();
  const anchor=i=>!!mission.editable&&i===mission.points.length-1;
  const team=()=>inspection?.team??mission.team??'blue';
  function withRadar(plan){
    plan.radar_board=true;
    return plan;
  }
  const displayPoints=()=>inspection?inspection.plan?.points??[]:mission.points;
  const viaNumbers=()=>mission.points.flatMap((p,i)=>via.has(p)?[i+1]:[]);
  function fit(){ $('mapView').querySelector(displayPoints().length?'[data-view=route]':'[data-view=east]').click() }
  const menu=$('library'),leg=$('faultLeg'),map=$('planMap'),list=$('pointList');
  const say=(msg,warn=false)=>{$('feedback').textContent=msg;$('feedback').className=warn?'warn':''};
  const round=x=>Math.round(x*100)/100;
  function remember(repair=false){
    undo.push(clone([mission,index,via,repair,boxEditor.snapshot()]));if(undo.length>60)undo.shift();
    menu.value='';revision++;say('');
  }
  const boxEditor=createBoxEditor({
    current:()=>mission,refresh,fit,remember,say,display:t=>view?.preview(t),
    drag(){if(!dragging)remember();dragging=true;revision++}
  });
  function endsAtHome(){return landing(mission.points,mission.points.length-1,mission.team)}
  function minHeight(i){return (i===0||landing(mission.points,i,mission.team)) ? .20 : -1.64}
  function heightIssue(){
    const i=mission.points.findIndex((p,i)=>!Number.isFinite(p.h)||p.h<minHeight(i)||p.h>.85);
    return i<0?'':'航点 '+(i+1)+' 相对 P01 的高度须为 '+minHeight(i).toFixed(2)+' 至 0.85 m。';
  }
  function obstacleIssue(){
    if(!mission.obstacle)return '';
    if(mission.fault===1)return '首段已设 VIO 故障。请改选其他段或关闭注入。';
    const first=mission.points[0];
    return first?'':'请先添加首个航点。';
  }
  function buttons(){
    if(offline)$('runPlan').textContent='校验并导出 JSON';
    if(inspection){
      $('runPlan').disabled=inspection.busy||!canStart()||!inspection.plan;
      $('checkPlan').disabled=inspection.busy||inspection.legacy;
      $('previewSurvey').disabled=inspection.busy||!inspection.plan;
      $('editSurvey').disabled=$('appendSurvey').disabled=inspection.busy||!inspection.plan||inspection.attack;
      $('team').disabled=inspection.busy;
      $('attackMode').disabled=inspection.busy||inspection.legacy;
      $('appendSurvey').hidden=!!mission.observe||!mission.editable||inspection.attack||!mission.points.length||mission.points.length>=12||endsAtHome()||!!(mission.moving&&!mission.crossing);
      return;
    }
    const invalid=!mission.points.length||!!obstacleIssue()||!!heightIssue();
    $('runPlan').disabled=busy||!canStart()||invalid;
    $('checkPlan').disabled=busy||invalid;
    $('undoEdit').disabled=!undo.length;
    $('undoDetour').hidden=!undo.at(-1)?.[3];
    $('reuse').hidden=!current();
    $('addPoint').disabled=mission.points.length>=12;
    $('addHome').disabled=busy||!mission.points.length||endsAtHome()||mission.points.length>=12;
    $('pointUp').disabled=index<=0||anchor(index);
    $('pointDown').disabled=index<0||index>=mission.points.length-1||anchor(index+1);
    $('removePoint').disabled=anchor(index)||!!mission.editable&&mission.points.length<=2;
    $('savePlan').disabled=busy||invalid;
  }
  function distance(points=mission.points){
    let len=0,last=home;
    for(const p of points){len+=Math.hypot(p.x-last.x,p.y-last.y);last=p}
    return len;
  }
  function routeLength(){
    if(!mission.points.length||endsAtHome())return distance();
    const p=mission.points.at(-1);
    return distance()+Math.hypot(p.x-home.x,p.y-home.y);
  }
  $('tmfSize').onchange=()=>{
    remember();mission.tmf_size=Number($('tmfSize').value);refresh();
  };
  const scenarios=$('movingScenarios').querySelectorAll('button');
  for(const b of scenarios){
    const n=Number(b.dataset.moving);
    b.title=boxDescription(n,preset(n))+'。再次点击关闭移动场景。';
    b.onclick=()=>{
      if(!mission.moving||mission.manual)return load(withRadar(movingPlan(n,mission.tmf_size,mission.team)));
      remember();
      if(mission.moving===n&&mission.crossing)stopMoving();
      else{
        if(defaultName(mission))mission.name=movingName(n);
        mission.moving=n;mission.crossing=preset(n,team());boxEditor.setMode();
      }
      refresh();fit();
    };
  }
  function stopMoving(){
    if(defaultName(mission))mission.name=example.name;
    delete mission.moving;delete mission.crossing;delete mission.manual;boxEditor.setMode();
    say('已退出移动避障。保留航点，按普通航线返航。',true);
  }
  function manualMode(){
    if(defaultName(mission))mission.name='自定航线 · 布障';
    mission.manual=true;mission.moving??=2;
    mission.crossing??=[];
    for(const b of mission.crossing)b.z??=2.422;
    delete mission.obstacle;
  }
  function addBox(){
    if(mission.crossing?.length>=3)return;
    remember();
    const fixed=mission.obstacle&&mission.points[0];
    manualMode();
    if(fixed){
      mission.crossing.push({...preset(2)[0],amp:0,sx:.38,sy:.38,sz:.9,
        x:(home.x+fixed.x)/2,y:(home.y+fixed.y)/2,z:1.841881+fixed.h});
    }
    // 选中航段优先，避开已放置的箱体及航点。
    const points=[home,...mission.points],boxes=mission.crossing;
    let candidate;
    for(const i of [index,...mission.points.keys()]){
      if(i<0)continue;
      const a=points[i],b=points[i+1];
      for(const f of [.5,.29,.71,.18,.82]){
        const x=round(a.x+(b.x-a.x)*f),y=round(a.y+(b.y-a.y)*f);
        if(points.some((p,j)=>Math.hypot(x-p.x,y-p.y)<(j ? .405 : .64))||
            boxes.some(p=>Math.hypot(x-p.x,y-p.y)<.48+p.amp))continue;
        candidate={x,y,axis:round(Math.atan2(b.y-a.y,b.x-a.x)*180/Math.PI+90),
                   z:round(1.841881+(a.h??b.h)*(1-f)+b.h*f)};
        break;
      }
      if(candidate)break;
    }
    boxes.push({...preset(2,team())[boxes.length],amp:0,z:2.422,...candidate});
    boxEditor.setMode(boxes.length-1);refresh();fit();
    say((fixed?'已保留首段固定障碍为箱 A。':'')+'拖动箱体或点击地图设置中心。调大振幅可让它往复运动。'+(mission.points.length?'':'切到「航点及速度」添加航点。'));
  }
  $('addBox').onclick=$('addAnother').onclick=addBox;
  $('removeBox').onclick=()=>{
    const i=boxEditor.selectedIndex();
    if(i<0)return;
    remember();
    mission.crossing.splice(i,1);
    if(!mission.crossing.length)stopMoving();
    else{
      manualMode();boxEditor.setMode(Math.min(i,mission.crossing.length-1));
      say('已转为手动布障，按当前航线返航。');
    }
    refresh();fit();
  };
  // 固定模板不改动草稿；进入编辑后把末点作为不可移动的观测点。
  const taskButtons=$('taskKind').querySelectorAll('button');
  let playback=null;
  function stopPreview(){
    if(playback!==null)cancelAnimationFrame(playback);
    playback=null;
    view?.demo(null);
    $('previewPhase').textContent='';
    $('previewSurvey').textContent='预览航线';
    $('cancelSurvey').hidden=true;
  }
  $('cancelSurvey').onclick=stopPreview;
  $('previewSurvey').onclick=()=>{
    if(!inspection?.plan||inspection.busy||!view)return;
    const points=inspection.plan.points;
    stopPreview();fit();
    $('previewSurvey').textContent='重播';
    $('cancelSurvey').hidden=false;
    let begin;
    function play(now){
      begin??=now;
      const state=surveyPreview(points,home,(now-begin)/1000);
      view.demo(state);
      const label=$('previewPhase');
      if(label.textContent!==state.phase)label.textContent=state.phase;
      playback=state.done?null:requestAnimationFrame(play);
    }
    playback=requestAnimationFrame(play);
  };
  function chooseTask(kind,legacy=false,side=mission.team,attack=false){
    if(kind&&!sceneName(kind))return say('不支持此观测场景。',true);
    if(!kind&&!inspection){
      if(mission.editable){
        remember();
        mission.points.pop();index=Math.min(index,mission.points.length-1);
        delete mission.observe;delete mission.observe_side;delete mission.editable;
        mission.name='手动航线';refresh();fit();
      }
      return;
    }
    stopPreview();
    revision++;
    if(kind&&!inspection)boxEditor.pause();
    inspection=kind?{kind,legacy,team:side??'blue',attack:attack===true,plan:null,busy:false}:null;
    $('planner').classList.toggle('observing',!!inspection);
    $('inspection').hidden=$('inspectionHint').hidden=!inspection;
    $('checkPlan').textContent=inspection?'复核航线':'检查并绕障';

    say('');
    refresh();fit();
    if(legacy)return say('旧版航线未区分阵营，请在上方重新选择'+sideName(team()==='blue'?'red':'blue')+'观测任务。',true);
    if(inspection)return checkInspection(false);
  }
  async function changeKind(kind,attack=false){
    if(!kind||!mission.editable||inspection)return chooseTask(kind,false,team(),attack);
    if(kind===mission.observe||busy)return;
    const side=team(),version=++revision;
    busy=true;buttons();
    try{
      const reply=await check(surveyRequest(kind,side==='red'?side:null,attack));
      if(version!==revision||$('planner').hidden)return;
      const fixed=fixedRoute(kind,reply,side,attack);
      remember();
      if(mission.name===targetName(mission.observe,side)+' · 非接触观测')mission.name=fixed.name;
      mission.observe=kind;
      if(attack)mission.attack=true;else delete mission.attack;
      mission.points[mission.points.length-1]=clone(fixed.points.at(-1));
      refresh();fit();
      say('已换为'+targetName(kind,side)+'观测点。保留途经点和障碍物，请重新检查航线。');
    }catch(e){if(version===revision)say(e.message,true)}
    finally{busy=false;buttons()}
  }
  for(const b of taskButtons)b.onclick=()=>changeKind(b.dataset.observe,inspection?.attack===true);
  $('team').onchange=()=>{
    const next=$('team').value;
    if(next===team())return;
    if(inspection)return chooseTask(inspection.kind,false,next,inspection.attack);
    if(mission.moving&&!mission.crossing){
      $('team').value=team();
      return say('旧版单箱仅支持蓝方。请改选三箱或手动布障。',true);
    }
    remember();boxEditor.pause();turnTeam(mission,next);refresh();fit();
    say('已切到'+sideName(next)+' P01，航点和箱体绕场地中心旋转 180°。执行前会重新检查净空。');
  };
  function editSurvey(append){
    if(!inspection?.plan||inspection.busy||inspection.attack)return;
    const task=clone(inspection.plan);
    task.editable=true;
    if(mission.tmf_size)task.tmf_size=mission.tmf_size;
    if(append){
      const draft=turnTeam(clone(mission),inspection.team);
      task.points=[...draft.points,task.points.at(-1)];
      if(draft.obstacle)task.obstacle=true;
      if(draft.crossing){
        task.manual=true;task.moving=draft.moving;task.crossing=draft.crossing;
        for(const box of task.crossing)box.z??=2.422;
      }
      task._inserted=viaNumbers();
    }
    load(task);
    say('末点固定，点击地图可在观测点之前增加航点。'+(append?'已沿用草稿航点及障碍，停用原航段的 VIO 故障注入。':''));
  }
  $('editSurvey').onclick=()=>editSurvey(false);
  $('appendSurvey').onclick=()=>editSurvey(true);
  $('restoreDraft').onclick=()=>chooseTask('');
  function drawInspection(){
    const {kind,plan,legacy}=inspection,points=plan?.points??[];
    $('inspectionLabel').textContent=legacy?'请重新选择观测任务':targetName(kind,team())+(inspection.attack?'装甲板攻击':'观测');
    $('runPlan').textContent=inspection.attack?'执行装甲板攻击':'执行观测并回库';
    $('planSum').textContent=legacy?'旧版航线':plan?points.length+' 点 · 往返约 '+(2*distance(points)).toFixed(2)+' m':'等待预检';
    const path=$('inspectionPath');
    path.replaceChildren();
    function step(key,title,detail){
      const item=document.createElement('li'),n=document.createElement('b'),text=document.createElement('span');
      n.textContent=key;text.textContent=title;
      const note=document.createElement('small');note.textContent=detail;
      item.append(n,text,note);path.append(item);
    }
    if(plan){
      step('P01',sideName(team())+'起飞',plan.name);
      points.forEach((p,i)=>{
        const end=i===points.length-1;
        step(String(i+1).padStart(2,'0'),end?'观测点 · '+targetName(kind,team()):'途经点',
             '相对高度 '+p.h+' m　'+p.speed+' m/s'+(Number.isFinite(p.yaw)?'　停稳 '+p.yaw+'°':'')+
             (p.hold?'　停留 '+p.hold+' s':''));
      });
      step('P01','返回'+sideName(team())+'机库','对准机位 · 降落 · 自动上锁');
    }
    view?.update(points);
    buttons();
  }
  async function checkInspection(run){
    const task=inspection;
    if(!task||task.legacy||task.busy||(run&&!task.plan))return;
    stopPreview();
    const {kind,plan}=task;
    task.busy=true;buttons();say('正在复核固定航线…');
    try{
      const reply=await check(surveyRequest(kind,task.team==='red'?task.team:null,task.attack));
      if(task!==inspection)return;
      task.plan=fixedRoute(kind,reply,task.team,task.attack);
      drawInspection();fit();
      if(plan&&routeKey(plan)!==routeKey(task.plan)){
        say('服务端模板已更新，请核对新航线后再执行。',true);
        return;
      }
      const warning=(reply.warnings||[]).join(' ');
      say(warning||(task.attack?'航线检查通过。接近时持续检测装甲板，定位有效且导航就绪才进入跟踪。':'航线检查通过。观测结果不影响返航。'),!!warning);
      if(run&&!$('planner').hidden){
        if(!canStart())return say('当前无法启动，请稍后重试。',true);
        const exported=await start(task.plan,2*distance(task.plan.points),false,warning);
        if(offline)say(exported?'已导出离线任务。未连接飞机。':'已取消导出。');
      }
    }catch(e){
      if(task!==inspection)return;
      task.plan=null;drawInspection();say(e.message,true);
    }finally{
      task.busy=false;
      if(task===inspection)buttons();
    }
  }
  function refresh(keep=false){
    $('attackMode').checked=inspection?.attack===true;
    $('attackHelp').hidden=!inspection?.attack;
    const side=team();
    home=homeFor(side);
    $('radarSide').textContent=sideName(side)+' · 前视单目';
    $('team').value=side;$('team').classList.toggle('red',side==='red');
    $('team').disabled=!!inspection?.busy;
    $('attackMode').disabled=!!inspection&&(inspection.busy||inspection.legacy);
    const kind=inspection?inspection.kind:mission.observe||'';
    for(const b of taskButtons){
      const selected=!inspection?.legacy&&b.dataset.observe===kind;
      if(b.dataset.observe)b.textContent=targetName(b.dataset.observe,side);
      b.classList.toggle('selected',selected);
      b.setAttribute('aria-pressed',String(selected));
    }
    if(inspection)return drawInspection();
    $('planner').classList.toggle('editingSurvey',!!mission.editable);
    $('surveyNote').hidden=!mission.editable;
    if(mission.editable)$('surveyNote').textContent=targetName(kind,side)+' · 末点固定悬停 5.1 s，随后自动回库。可以编辑途经点、添加障碍物。';
    if(mission.moving&&!mission.manual&&!onMovingRoute(mission)){
      if(mission.crossing){
        manualMode();say('已保留箱体，切换至自定义航线。',true);
      }else stopMoving();
    }
    const moving=mission.moving;
    scenarios.forEach(b=>{
      const active=!mission.manual&&!!mission.crossing&&moving===Number(b.dataset.moving);
      b.classList.toggle('selected',active);
      b.setAttribute('aria-pressed',active);
    });
    const sensor=tmfProfile(mission.tmf_size);
    $('tmfSize').value=String(mission.tmf_size??32);
    $('avoidLimit').textContent='避障限 '+(mission.manual?'2.295':sensor.limit.toFixed(2))+' m/s';
    $('staticHint').textContent='TMF8829 仿真斜距上限 '+sensor.range.toFixed(2)+' m，限速按 '+sensor.planning.toFixed(2)+
      ' m 计算，预留 0.75 m，响应 0.25 s，制动 3.6 m/s²。'+(mission.manual?'手动布障另限 2.295 m/s。':'');
    $('movingKey').hidden=!moving;
    const ps=mission.points,p=ps[index],added=viaNumbers();
    $('bypass').hidden=!added.length;
    $('detourNote').textContent=added.length?'自动绕行 · 航点 '+added.join('、'):'';
    $('runPlan').textContent=mission.editable?'执行观测并回库':added.length?'执行绕行航线':'执行任务';
    $('planSum').textContent=ps.length+' / 12 点　预计最短 '+routeLength().toFixed(2)+' m';
    $('routeMode').textContent=mission.manual?'手动布障 · '+mission.crossing.length+' 箱 · '+(endsAtHome()?'按航点返回 P01。':'优先直返，受阻绕行。')+'TMF8829 含噪声和延迟。':
      mission.crossing?'东线双点直返 P01 · '+(mission.fault===1?'首段 EGO 绕行中断流。':'第二段运动中断流。')+'修改航点会保留箱体并转为手动布障。':moving?'EGO-Planner · 2 号点直返 P01，停稳后转至 '+home.yaw+'° 降落。':endsAtHome()?'按标点回 P01，停稳后转至 '+home.yaw+'° 降落。':'优先直返，受阻绕行，返航机头随航段。P01 停稳后转至 '+home.yaw+'° 降落。';
    $('cruise').hidden=!p||anchor(index)||(moving&&!mission.manual)||boxEditor.selectedIndex()>=0;
    boxEditor.render();
    $('editFields').hidden=!p||boxEditor.selectedIndex()>=0;
    $('planName').value=mission.name;
    $('planGap').disabled=!mission.fault;
    $('planGap').value=mission.gap;
    const issue=obstacleIssue();
    $('firstObstacle').checked=!!mission.obstacle;
    $('firstObstacle').disabled=!!moving||(!mission.obstacle&&mission.fault===1);
    $('obstacleHelp').textContent=moving?boxDescription(moving,mission.crossing,mission.team):issue||(mission.obstacle?'首段中点放置 0.38 m 方柱，全程存在。避障只用测距。':
      mission.fault===1?'请先关闭首段 VIO 故障或改选其他段。':'固定在首段中点。自定义位置请点「＋ 障碍物」。');
    $('obstacleHelp').classList.toggle('warn',!!issue);
    if(p){
      const dock=landing(ps,index,side),flight=legYaw(ps,index,side),follow=!Number.isFinite(p.yaw);
      $('selectedPoint').textContent=anchor(index)?'观测点 · 固定':'航点 '+(index+1)+(via.has(p)?' · 自动绕行':'');
      $('ph').min=minHeight(index).toFixed(2);
      $('heightHelp').textContent=dock&&ps[index-1]?.h<.20?
        '回 P01 前需先升高。请检查返航段，服务端将复核地面和结构净空。':
        '相对 P01 '+$('ph').min+' 至 0.85 m。巡航离地至少 20 cm。';
      $('pyaw').value=dock?home.yaw:p.yaw??'';
      for(const k of keys)$('p'+k).disabled=anchor(index);
      $('phold').max=anchor(index)?'5.1':'5';
      $('pyaw').placeholder='随入段 '+flight+'°';
      $('pyaw').disabled=$('legYaw').disabled=dock||anchor(index);
      $('legHeading').textContent='飞行 '+flight+'°'+(dock?' · 停稳 '+home.yaw+'°':'');
      $('legYaw').setAttribute('aria-pressed',!dock&&follow);
      $('homeYaw').disabled=dock||anchor(index)||Math.hypot(home.x-p.x,home.y-p.y)<.01;
      if(!keep)for(const k of keys){
        const input=$('p'+k);
        if(k==='x'||k==='y'||k==='h'){
          // 绕行坐标由几何求解器计算，展示到 0.1 mm。未编辑时保留原坐标参与复核。
          const exact=p[k],shown=Number(exact.toFixed(4));
          input.value=shown;
          input.step=round(shown)===shown?'.01':'any';
          input.title=shown===exact?'':'原坐标 '+exact+' m';
        }else input.value=p[k]??'';
      }
    }
    const badHeight=heightIssue();
    if(badHeight)say(badHeight,true);
    const scroll=list.scrollTop;
    list.replaceChildren();
    leg.replaceChildren(new Option('关闭 · 正常飞行','0'));
    if(!ps.length)list.textContent='点击地图，设置第一个航点';
    ps.forEach((point,i)=>{
      const num=i+1, b=document.createElement('button');
      const n=document.createElement('b'),coords=document.createElement('span'),params=document.createElement('i');
      n.textContent=String(num).padStart(2,'0');
      coords.textContent=point.x.toFixed(2)+' / '+point.y.toFixed(2);
      if(i===ps.length-1&&endsAtHome())coords.textContent='P01 · 回库';
      if(anchor(i))coords.textContent='观测 · '+coords.textContent;
      const bearing=legYaw(ps,i,side),dock=landing(ps,i,side);
      const stop=dock?home.yaw:point.yaw;
      const flight=document.createElement('span');
      flight.textContent=(mission.fault===num?'VIO · ':'')+'飞 '+bearing+'°';
      params.append(flight);
      if(Number.isFinite(stop)){
        const end=document.createElement('em');
        end.textContent='停 '+stop+'°';params.append(end);
      }
      params.append(point.speed+' m/s');
      b.classList.toggle('selected',i===index);
      b.classList.toggle('bypassed',via.has(point));
      if(via.has(point))coords.textContent='绕行 '+coords.textContent;
      b.append(n,coords,params);b.onclick=()=>select(i);list.append(b);
      leg.add(new Option('第 '+num+' 段 · '+(i===0?'P01':i)+' → '+num+(via.has(point)?' (绕行)':''),String(num)));
    });
    list.scrollTop=scroll;
    if(leg.options[1])leg.options[1].disabled=!!mission.obstacle;
    if(mission.crossing&&!mission.manual&&leg.options[1])leg.options[1].text='第 1 段 · EGO 绕行中';
    leg.value=String(mission.fault);
    buttons();view?.update(ps,index,added,mission.obstacle,moving,mission.crossing,boxEditor.selectedIndex(),boxEditor.preview(),mission.manual);
  }
  function select(i){
    index=i;refresh();
    const b=list.children[i];if(!b)return;
    const y=b.getBoundingClientRect().top-list.getBoundingClientRect().top;
    if(y<0)list.scrollTop+=y;
    else if(y+b.offsetHeight>list.clientHeight)list.scrollTop+=y+b.offsetHeight-list.clientHeight;
  }
  function add(x,y){
    if(mission.points.length>=12){say('已达到 12 个航点。',true);return}
    remember();
    const insert=mission.points.length-(mission.editable?1:0);
    const prev=mission.points[insert-1]||{h:.58,speed:1.2};
    const point={x:round(x),y:round(y),h:prev.h,speed:prev.speed,hold:0};
    mission.points.splice(insert,0,point);
    if(endsAtHome()){
      if(point.h<.20)point.h=Math.max(.20,mission.points[0].h);
      point.speed=Math.min(prev.speed,1.2);
    }
    select(insert);
  }
  function move(i,x,y){
    const p=mission.points[i];if(!p||anchor(i))return;
    x=round(x);y=round(y);
    if(p.x===x&&p.y===y)return;
    if(!dragging)remember();
    dragging=true;
    revision++;
    via.delete(p);Object.assign(p,{x,y});index=i;refresh();
  }
  function heading(i,yaw){
    const point=mission.points[i];
    if(!point||anchor(i)||landing(mission.points,i,mission.team)||point.yaw===yaw)return;
    if(!dragging)remember();
    dragging=true;revision++;index=i;
    point.yaw=yaw;refresh();
  }
  function pointAtHome(){
    const p=mission.points[index];
    if(!p)return;
    dragging=false;
    heading(index,Math.round(Math.atan2(home.y-p.y,home.x-p.x)*1800/Math.PI)/10);
    dragging=false;
  }
  $('attackMode').onchange=()=>{
    if(!inspection||inspection.legacy||inspection.busy)return;
    chooseTask(inspection.kind,false,inspection.team,$('attackMode').checked);
  };
  for(const b of $('cruise').querySelectorAll('button'))b.onclick=()=>{
    remember();mission.points[index].speed=Number(b.dataset.speed);refresh();
  };
  $('legYaw').onclick=()=>{
    const p=mission.points[index];if(!p||p.yaw==null)return;
    remember();delete p.yaw;refresh();
  };
  $('homeYaw').onclick=pointAtHome;
  $('pyaw').onchange=({target})=>{
    const p=mission.points[index];if(!p)return;
    if(!target.validity.valid){target.value=p.yaw??'';say('方向超出 ±360°，已恢复原值。',true);return}
    remember();
    if(target.value==='')delete p.yaw;
    else p.yaw=round(((target.valueAsNumber+540)%360)-180);
    refresh();
  };
  let dragging=false;
  map.addEventListener('pointerdown',()=>dragging=false,true);
  function swap(to){
    const ps=mission.points;
    if(!ps[to]||anchor(index)||anchor(to))return;
    remember();const f=ps[mission.fault-1];
    [ps[to],ps[index]]=[ps[index],ps[to]];
    mission.fault=f?ps.indexOf(f)+1:0;select(to);
  }
  function options(){
    menu.replaceChildren(new Option('载入已保存的航线…',''),new Option('示例 · 东线快速回库','fast'),new Option('示例 · 东线双点断流','demo'),new Option('示例 · 自定返程','circuit'),new Option('示例 · 单段提速','single'));
    saved.forEach((p,i)=>menu.add(new Option(p.name,String(i))));
  }
  function load(p){
    if(p.observe&&(!p.editable||legacySurvey(p)))return chooseTask(p.observe,legacySurvey(p),p.team??'blue',p.attack===true);
    if(inspection)chooseTask('');
    remember();
    const {_inserted=[],...plan}=clone(p);
    boxEditor.setMode();mission=withRadar(plan);via=new Set(mission.points.filter((_,i)=>_inserted.includes(i+1)));
    index=mission.points.length?0:-1;refresh();fit();
  }
  $('addPoint').onclick=()=>{
    const last=mission.points.at(mission.editable?-2:-1)||home,stop=mission.points.at(-1);
    const sign=team()==='red'?-1:1;
    if(mission.editable)add((last.x+stop.x)/2,(last.y+stop.y)/2);
    else add(last.x-.70*sign,last.y+.85*sign);
    fit();
  };
  $('addHome').onclick=()=>{
    if(mission.editable||!mission.points.length||endsAtHome()||mission.points.length>=12)return;
    const moving=!!mission.moving;
    add(home.x,home.y);fit();if(!moving)act('check');
  };
  $('pointUp').onclick=()=>swap(index-1);
  $('pointDown').onclick=()=>swap(index+1);
  $('removePoint').onclick=()=>{
    if(anchor(index)||mission.editable&&mission.points.length<=2)return;
    remember();if(mission.fault===index+1)mission.fault=0;
    else if(mission.fault>index+1)mission.fault--;
    mission.points.splice(index,1);select(Math.min(index,mission.points.length-1));
  };
  $('undoEdit').onclick=()=>{
    if(!undo.length)return;
    const previous=undo.pop();
    [mission,index,via]=previous;boxEditor.setMode(...previous[4]);revision++;menu.value='';
    say(previous[3]?'已撤销自动绕行。恢复原航线，执行前将重新检查。':'已撤销上一步');
    refresh();fit();
  };
  $('undoDetour').onclick=()=>$('undoEdit').click();
  $('blankPlan').onclick=()=>load(turnTeam(empty(),team()));
  $('reuse').onclick=()=>{if(current())load(current())};
  menu.onchange=()=>{
    const value=menu.value;if(value==='')return;
    const sample=({demo:example,fast,circuit,single})[value];
    load(sample?withRadar(turnTeam(clone(sample),team())):saved[Number(value)]);
    menu.value=value;
  };
  $('firstObstacle').onchange=()=>{
    remember();
    if($('firstObstacle').checked)mission.obstacle=true;
    else delete mission.obstacle;
    refresh();fit();
  };
  leg.onchange=()=>{remember();mission.fault=Number(leg.value);refresh()};
  $('planName').oninput=e=>{mission.name=e.target.value;revision++;say('')};
  function bind(input,target,key){
    input.required=true;
    input.onchange=()=>{
      if(!target())return;
      if(input.value===''||!Number.isFinite(input.valueAsNumber)){
        input.value=target()[key];say('该项需要数字，已恢复原值。',true);return;
      }
      remember();
      if(['x','y','h'].includes(key))via.delete(target());
      target()[key]=input.valueAsNumber;refresh();
      if(['x','y'].includes(key))fit();
    };
  }
  for(const key of keys)bind($('p'+key),()=>mission.points[index],key);
  bind($('planGap'),()=>mission,'gap');
  for(const b of $('mapView').children)b.onclick=()=>{
    for(const btn of $('mapView').children)btn.classList.toggle('selected',btn===b);
    view?.view(b.dataset.view);
  };
  async function act(action){
    if(inspection)return action==='save'?undefined:checkInspection(action==='run');
    if(busy)return;
    if(heightIssue())return say(heightIssue(),true);
    if(obstacleIssue())return say(obstacleIssue(),true);
    busy=true;buttons();let version=revision;
    try{
      say('正在核对航段与静态结构…');
      const request=clone(mission);
      if(endsAtHome()&&request.points.at(-1).yaw!=null)request.points.at(-1).yaw=home.yaw;
      const data=await check(request);
      if(revision!==version||$('planner').hidden)return;
      const p=data.mission,added=new Set(data.inserted||[]);
      if((request.team??'blue')!==(p.team??'blue')||p.observe!==request.observe||
          request.observe&&(p.observe_side!==request.observe_side||!p.editable))
        return say('校验未保留阵营或观测任务，已取消操作。',true);
      if(p.radar_board!==true)
        return say('校验未保留雷达双板设置，已取消操作。请检查仿真服务版本。',true);
      if((request.tmf_size??32)!==(p.tmf_size??32))
        return say('校验未保留 TMF8829 分区模式，已取消操作。请检查仿真服务版本。',true);
      if(request.moving&&(p.moving!==request.moving||!sameBoxes(request.crossing,p.crossing)||!!p.manual!==!!request.manual||(!p.manual&&(!onMovingRoute(p)||added.size))))
        return say('校验未保留移动场景，已取消操作。请检查仿真服务版本。',true);
      if(added.size){
        const previous=mission.points,oldVia=via;
        remember(true);version=revision;
        mission=clone(p);via=new Set();
        let j=0;
        mission.points.forEach((point,i)=>{
          if(added.has(i+1))via.add(point);
          else{
            if(oldVia.has(previous[j]))via.add(point);
            j++;
          }
        });
        select(Math.min(...added)-1);fit();
      }
      const numbers=viaNumbers();
      const fault=p.fault?'VIO 故障在第 '+p.fault+' 段。':'';
      const note=numbers.length?'自动绕行点 '+numbers.join('、')+'，共 '+p.points.length+' 点。'+fault:'';
      const warning=[note,p.moving?(p.manual?'':'移动场景 '+p.moving+' · ')+boxDescription(p.moving,p.crossing,p.team)+'。飞行中按传感器数据规划绕行。':'',p.obstacle?'首段中点有模拟障碍，全程存在。':'',...(data.warnings||[])].filter(Boolean).join(' ');
      const notify=msg=>say(warning?msg+' '+warning:msg,!!warning);
      if(action==='save'){
        const older=saved.findIndex(a=>a.name===p.name);
        if(older!==-1&&!confirm('更新本机已保存的同名航线“'+p.name+'”？'))return say('未更改已保存的航线。');
        const next=[{...p,_inserted:numbers},...saved.filter(r=>r.name!==p.name)];
        localStorage.setItem(storage,JSON.stringify(next));saved=next;
        options();menu.value='0';notify('已保存到此浏览器。可在上方菜单再次载入。');
      }else if(action==='run'){
        notify('静态结构检查通过。');
        if(!canStart())return say('当前无法启动，请稍后重试。',true);
        const exported=await start(p,routeLength(),endsAtHome(),note?'请核对绕行后的航线。'+warning+' 取消后可返回规划页修改。':warning);
        if(offline)say(exported?'已导出离线任务。未连接飞机。':'已取消导出。');
      }else notify('静态结构检查通过。'+(p.moving&&!p.manual?'末点直返 P01。':endsAtHome()?'末点 P01 降落。':'优先直返 P01，净空不足则沿航点返回。'));
    }catch(e){if(revision===version)say(e.message,true)}
    finally{busy=false;buttons()}
  }
  $('checkPlan').onclick=()=>act('check');
  $('savePlan').onclick=()=>act('save');
  $('runPlan').onclick=()=>act('run');
  options();
  globalThis.routeMode?.bindImport({
    ready:()=>!busy&&!inspection?.busy&&!$('planner').hidden,
    status:say,
    apply:async p=>{
      await load(p);
      if(!inspection)say('已导入「'+p.name+'」。未启动飞行。');
    }
  });
  return {buttons,close(){
    if(inspection)chooseTask('');
  },async open(plan){
    if(plan)load(plan);
    refresh();
    view??=await createPlanMap(map,{readOnly:()=>!!inspection,team,fixed:anchor,add,select,move,heading,moveBox:boxEditor.move,chooseBox:boxEditor.select});
    view.resize();refresh();fit();
  }};
}
