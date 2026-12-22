const $=id=>document.getElementById(id);
const offline=new URLSearchParams(location.search).get('mode')==='offline';
const canvas=$('field'),ctx=canvas.getContext('2d');
const DEG=Math.PI/180;
const defaultTarget={kind:'base',x:4,y:0,z:1,yaw:180};
const defaultRadar={x:6,y:2.5,z:1.3,yaw:180};
const ACTIVE='boom-birds.flat.active';
const STORAGE='boom-birds.flat.v1';
const stages={takeoff:'起飞',out:'出航',observe:'观测',home:'回库',land:'降落',complete:'完成'};
let mission={terrain:'flat',name:'空地测试 01',team:'blue',start:{x:-4,y:0,yaw:0},
  target:{...defaultTarget},radar:{...defaultRadar},points:[{x:-1,y:0,h:1,speed:1.2,hold:0}]};
let target=mission.target,radar=mission.radar,index=0,mode='points',drag=null;
let run=null,time=0,playing=false,animation=0,revision=0,pending=false;
const round=v=>Math.round(100*v)/100;
const limit=(v,a,b)=>Math.max(a,Math.min(v,b));

function status(text,bad=false){
  $('message').textContent=text;
  $('message').classList.toggle('bad',bad);
}
function stop(){
  playing=false;
  cancelAnimationFrame(animation);
  $('play').textContent='播放';
}
function changed(){
  revision++;
  preview=false;returned=false;$('modeText').textContent=offline?'机载离线':'空地';$('camera').hidden=true;
  stop();
  run=null;
  time=0;
  $('sdf').hidden=true;
  $('play').disabled=$('seek').disabled=true;
  $('seek').value=0;
  status(offline?'仅校验、导出任务，不连接飞机。':'运动学预演 · 仅估算几何可见性，未接入 PX4');
  redraw();
}
function editNumber(parent,item,key,title,min,max){
  const label=document.createElement('label');
  label.textContent=title;
  const input=document.createElement('input');
  input.type='number';
  input.min=min;
  input.max=max;
  input.step='any';
  input.value=item[key]??'';
  input.required=key!=='yaw'||parent!=='waypoint';
  if(!input.required)input.placeholder='沿航段';
  input.oninput=()=>{
    if(!input.required&&!input.value&&!input.validity.badInput) delete item[key];
    else if(input.validity.valid)item[key]=input.valueAsNumber;
    changed();
    if(parent==='waypoint')renderList();
  };
  label.append(input);
  $(parent).append(label);
}
function fields(id,item){
  $(id).replaceChildren();
  $(id).hidden=!item;
  if(!item)return;
  const point=id==='waypoint',panel=id==='target'||id==='radar';
  const add=(...args)=>editNumber(id,item,...args);
  add('x','东 X / m',-13.8,13.8);
  add('y','北 Y / m',-7.3,7.3);
  if(panel)add('z','板高 / m',.2,4);
  if(point){
    add('h','离地 / m',.2,4);
    add('speed','速度 / m/s',.5,3);
    add('hold','停留 / s',0,10);
  }
  add('yaw',panel?'法向 / °':point?'停点 / °':'机头 / °',-360,360);
}
function renderList(){
  $('count').textContent='航点 · '+mission.points.length+' / 12';
  $('add').disabled=mission.points.length>=12;
  $('list').replaceChildren();
  mission.points.forEach((p,i)=>{
    const el=document.createElement('button');
    for(const value of [String(i+1).padStart(2,'0'),p.x.toFixed(2)+' / '+p.y.toFixed(2),p.h+' m',p.speed+' m/s']){
      const text=document.createElement('span');
      text.textContent=value;
      el.append(text);
    }
    el.classList.toggle('active',i===index);
    el.onclick=()=>{index=i;chooseMode('points');updateWaypoint()};
    $('list').append(el);
  });
}
function updateWaypoint(){
  renderList();
  fields('waypoint',mission.points[index]);
  $('actions').hidden=!mission.points.length;
  $('selected').textContent='航点 '+(index+1);
  $('up').disabled=index<=0;
  $('down').disabled=index>=mission.points.length-1;
  $('list').children[index]?.scrollIntoView({block:'nearest',container:'nearest'});
  draw();
}
function chooseMode(key){
  mode=key;
  for(const button of document.querySelectorAll('[data-mode]')){
    button.classList.toggle('active',button.dataset.mode===key);
    button.setAttribute('aria-pressed',button.dataset.mode===key);
    button.disabled=(button.dataset.mode==='target'&&!mission.target)||(button.dataset.mode==='radar'&&!mission.radar);
  }
  $('hint').dataset.edit=$('hint').textContent=({start:'点击放置起飞点',target:'点击放置观测板',radar:'点击放置双板中点',points:'点击空白加航点'})[key]+' · 拖动标记调整位置';
}
function render(){
  $('name').value=mission.name;
  $('team').value=mission.team;
  $('kind').value=mission.target?.kind||'';
  $('radarEnabled').checked=!!mission.radar;
  $('standoff').hidden=!mission.target;
  for(const key of ['start','target','radar'])fields(key,mission[key]);
  chooseMode(mode);
  updateWaypoint();
  changed();
}
for(const button of document.querySelectorAll('[data-mode]'))button.onclick=()=>chooseMode(button.dataset.mode);
$('team').onchange=()=>{mission.team=$('team').value;changed()};
$('name').oninput=()=>{mission.name=$('name').value;changed()};
$('kind').onchange=()=>{
  mission.target=$('kind').value?target:null;
  if(mission.target)target.kind=$('kind').value;
  mode=mission.target?'target':'points';render();
};
$('radarEnabled').onchange=()=>{
  mission.radar=$('radarEnabled').checked?radar:null;
  mode=mission.radar?'radar':'points';render();
};
function appendPoint(x,y){
  const points=mission.points;
  if(points.length>=12)return status('最多 12 个航点',true);
  points.push({x,y,h:points.at(-1)?.h??1,speed:points.at(-1)?.speed??1.2,hold:0});
  index=points.length-1;
  chooseMode('points');updateWaypoint();changed();
}
$('add').onclick=()=>{
  const prev=mission.points.at(-1)||mission.start;
  appendPoint(round(prev.x+(prev.x>12?-1:1)),prev.y);
};
function move(delta){
  const [p]=mission.points.splice(index,1);
  index+=delta;
  mission.points.splice(index,0,p);
  updateWaypoint();changed();
}
$('up').onclick=()=>move(-1);
$('down').onclick=()=>move(1);
$('del').onclick=()=>{
  mission.points.splice(index,1);
  index=Math.max(0,Math.min(index,mission.points.length-1));
  updateWaypoint();changed();
};

function presets(){
  try{return JSON.parse(localStorage.getItem(STORAGE)||'[]')}catch{return []}
}
function updateSaved(){
  const items=presets();
  $('saved').replaceChildren(...items.map((p,i)=>new Option(p.name,i)));
  if(!items.length)$('saved').add(new Option('本机方案',''));
  $('load').disabled=!items.length;
}
function valid(){
  if(!mission.name.trim())return status('请输入方案名称',true);
  for(const input of document.querySelectorAll('#panel input'))if(!input.reportValidity())return false;
  return true;
}
$('save').onclick=()=>{
  if(!valid())return;
  const items=presets();
  if(items.some(p=>p.name===mission.name)&&!confirm('覆盖本机同名方案？'))return;
  try{
    localStorage.setItem(STORAGE,JSON.stringify([mission,...items.filter(p=>p.name!==mission.name)]));
    updateSaved();status('方案已保存到本机浏览器');
  }catch{status('本机存储不可用',true)}
};
$('load').onclick=()=>{
  const p=presets()[$('saved').value];
  if(!p)return updateSaved();
  mission=p;target=p.target||{...defaultTarget};radar=p.radar||{...defaultRadar};
  index=0;mode='points';render();
};

function projection(){
  const w=canvas.clientWidth,h=canvas.clientHeight;
  const k=Math.min((w-22)/28,(h-20)/15);
  return {w,h,k,x:v=>w/2+v*k,y:v=>h/2-v*k};
}
function objects(){
  return [['start',mission.start],['target',mission.target],['radar',mission.radar],
          ...mission.points.map((p,i)=>['points',p,i])].filter(a=>a[1]);
}
function pointer(e){
  const {w,h,k}=projection(),r=canvas.getBoundingClientRect();
  const x=round(limit((e.clientX-r.left-w/2)/k,-13.8,13.8));
  const y=round(limit((h/2-e.clientY+r.top)/k,-7.3,7.3));
  $('cursor').textContent=x.toFixed(2)+' / '+y.toFixed(2)+' m';
  return {x,y};
}
canvas.onpointerdown=e=>{
  if(e.button!==0||drag)return;
  const p=pointer(e),{k}=projection();
  const distance=a=>Math.hypot(a[1].x-p.x,a[1].y-p.y)*k;
  const hit=objects().sort((a,b)=>distance(a)-distance(b)).find(a=>distance(a)<13);
  if(!hit&&mode==='points')return appendPoint(p.x,p.y);
  const [key,item,i]=hit||[mode,mission[mode]];
  chooseMode(key);
  if(key==='points'){index=i;updateWaypoint()}
  drag={id:e.pointerId,key,item};
  canvas.setPointerCapture(e.pointerId);
  if(!hit)moveDrag(p);
};
function moveDrag(p){
  Object.assign(drag.item,p);
  if(drag.key==='points'){fields('waypoint',drag.item);renderList()}
  else fields(drag.key,drag.item);
  changed();
}
canvas.onpointermove=e=>{
  const p=pointer(e);
  if(drag?.id===e.pointerId)moveDrag(p);
};
canvas.onlostpointercapture=()=>{drag=null};
canvas.onpointerleave=()=>{$('cursor').textContent='28 × 15 m'};

function frame(){
  if(!run?.frames.length)return null;
  const a=run.frames;
  let lo=0,hi=a.length-1;
  while(lo<hi){
    const mid=(lo+hi+1)>>1;
    if(a[mid].t<=time)lo=mid;else hi=mid-1;
  }
  return a[lo];
}
function draw(){
  const {w,h,k,x,y}=projection();
  if(k<=0)return;
  const ratio=window.devicePixelRatio||1;
  if(canvas.width!==Math.round(w*ratio)||canvas.height!==Math.round(h*ratio)){
    canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);
  }
  ctx.setTransform(ratio,0,0,ratio,0,0);
  ctx.clearRect(0,0,w,h);
  const line=(a,b,color,width=1)=>{
    ctx.beginPath();ctx.moveTo(x(a.x),y(a.y));ctx.lineTo(x(b.x),y(b.y));
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();
  };
  function label(text,u,v,color){
    ctx.fillStyle=color;ctx.textAlign='center';ctx.textBaseline='middle';
    ctx.font='bold 12px "Segoe UI",sans-serif';
    const half=ctx.measureText(text).width/2+4;
    ctx.fillText(text,limit(u,half,w-half),limit(v,9,h-9));
  }
  for(let i=-14;i<=14;i++){
    line({x:i,y:-7.5},{x:i,y:7.5},i?'#1b2b39':'#3a5365');
    if(i%4===0)label(i,x(i),y(-7.5)-8,'#7991a6');
  }
  for(let i=-7;i<=7;i++){
    line({x:-14,y:i},{x:14,y:i},i?'#1b2b39':'#3a5365');
    if(i%2===0)label(i,x(-14)+10,y(i),'#7991a6');
  }
  ctx.strokeStyle='#426076';ctx.strokeRect(x(-14),y(7.5),28*k,15*k);
  label('北 ↑',x(0),y(7.5)+13,'#98aebf');label('东 →',x(14)-22,y(0)-12,'#98aebf');
  const {start,target,radar,points}=mission;
  const cyan='#70ecde',gold='#ffbe68',purple='#e59bff';
  const dir=(p,d,angle=p.yaw)=>({x:p.x+Math.cos(angle*DEG)*d,y:p.y+Math.sin(angle*DEG)*d});
  const path=[start,...points];
  if(target)path.push(dir(target,.85));
  for(let i=1;i<path.length;i++)line(path[i-1],path[i],cyan,2);
  for(let i=1;i<path.length;i++){
    const a=path[i-1],b=path[i];
    const angle=Math.atan2(b.y-a.y,b.x-a.x)/DEG;
    const mid={x:(a.x+b.x)/2,y:(a.y+b.y)/2};
    for(const d of [-145,145])line(mid,dir(mid,8/k,angle+d),cyan,2);
  }
  if(preview&&run){
    const home=run.frames.filter(p=>p.stage==='home');
    ctx.beginPath();
    for(const p of home)ctx.lineTo(x(p.x),y(p.y));
    ctx.setLineDash([6,4]);
    ctx.strokeStyle=gold;ctx.lineWidth=1.6;ctx.stroke();
    ctx.setLineDash([]);
  }
  const f=frame();
  if(f){
    ctx.beginPath();ctx.moveTo(x(start.x),y(start.y));
    for(const p of run.frames){if(p.t>time)break;ctx.lineTo(x(p.x),y(p.y))}
    ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.stroke();
    if(f.estimate){
      ctx.beginPath();
      for(const p of run.frames){
        if(p.t>time)break;
        if(p.estimate)ctx.lineTo(x(p.estimate[0]),y(p.estimate[1]));
      }
      ctx.strokeStyle=gold;ctx.lineWidth=1.5;ctx.stroke();
    }
    if(f.radar&&radar)line(f,radar,purple);
    if(f.visible&&target)line(f,target,gold);
  }
  for(const [key,p,i] of objects()){
    const u=x(p.x),v=y(p.y);
    const panel=key==='target'||key==='radar';
    const color=key==='target'?gold:key==='radar'?purple:key==='start'?'#8fbaff':cyan;
    if(p.yaw!==undefined){
      const tip=dir(p,20/k);
      line(p,tip,color,2);
      for(const a of [-145,145])line(tip,dir(tip,6/k,p.yaw+a),color,2);
    }
    if(panel){
      const edge=d=>dir(p,d,p.yaw+90);
      if(key==='radar'){
        for(const s of [-1,1])line(edge(s*.44),edge(s*1.56),purple,5);
      }else line(edge(-.25),edge(.25),gold,5);
      if(key==='radar'){
        const left=Math.cos(p.yaw*DEG)>0;
        const distance=32+Math.abs(Math.sin(p.yaw*DEG))*1.56*k;
        const offset=left?-distance:distance;
        const fits=u+offset>27&&u+offset<w-27;
        label('R7 双板',u+(fits?offset:-offset),v<28?v+15:v-15,color);
      }else label(p.kind==='base'?'基地':'前哨站',u,v<28?v+21:v-21,color);
    }
    const selected=key==='points'&&i===index;
    ctx.beginPath();ctx.arc(u,v,panel?5:k<18?8:11,0,Math.PI*2);
    ctx.fillStyle=selected?color:'#0b151f';ctx.fill();ctx.strokeStyle=color;ctx.lineWidth=2;ctx.stroke();
    if(!panel)label(key==='start'?'H':i+1,u,v,selected?'#0b151f':color);
  }
  if(f){
    ctx.save();ctx.translate(x(f.x),y(f.y));ctx.rotate(-f.yaw*DEG);
    ctx.beginPath();ctx.moveTo(15,0);ctx.lineTo(-11,-9);ctx.lineTo(-7,0);ctx.lineTo(-11,9);ctx.closePath();
    ctx.fillStyle='white';ctx.strokeStyle='#091725';ctx.fill();ctx.stroke();ctx.restore();
  }
}

let live=false,preview=false,returned=false;
function redraw(){
  const f=frame();
  $('phaseText').textContent=f?(stages[f.stage]||f.stage):live?'启动中':'规划中';
  $('height').textContent=f?f.z.toFixed(2)+' m':'—';
  $('heading').textContent=f?f.yaw.toFixed(1)+'°':'—';
  const seen=f?.estimate?['检出','未检出']:['可见','不可见'];
  $('boardState').textContent=mission.radar&&f?seen[f.radar?0:1]:'—';
  $('viewState').textContent=mission.target&&f?seen[f.visible?0:1]:'—';
  $('hint').textContent=f?.estimate?'白线为仿真轨迹 · 橙线为位置估计':$('hint').dataset.edit;
  $('clock').textContent=time.toFixed(1)+' / '+(run?.duration??0).toFixed(1)+' s';
  $('seek').value=time;
  $('return').disabled=pending||returned||!(live||preview&&f&&time>0&&time<run.duration&&!['home','land','complete'].includes(f.stage));
  $('sitl').disabled=pending||!preview||!run||returned;
  draw();
}
function busy(value){
  pending=value;
  document.body.classList.toggle('running',live);
  $('launch').disabled=value||live;
  for(const id of ['panel','tools','store','field'])$(id).inert=live||value;
  $('play').disabled=$('seek').disabled=live||value||!run?.frames.length;
  redraw();
}
function play(){
  if(!run?.frames.length||live)return;
  stop();
  if(time>=run.duration)time=0;
  playing=true;
  $('play').textContent='暂停';
  const start=performance.now()-time*1000;
  function tick(now){
    time=limit((now-start)/1000,0,run.duration);
    redraw();
    if(time>=run.duration)stop();
    else animation=requestAnimationFrame(tick);
  }
  animation=requestAnimationFrame(tick);
}
$('play').onclick=()=>playing?stop():play();
$('seek').oninput=()=>{stop();time=$('seek').valueAsNumber;redraw()};
async function api(path,data){
  let options={cache:'no-store'};
  if(data){
    const auth=await fetch('/api/runs',options);
    if(!auth.ok)throw Error('上位机连接失败');
    options={...options,method:'POST',headers:{'Content-Type':'application/json','X-BB-Token':(await auth.json()).token},
      body:JSON.stringify(data)};
  }
  const res=await fetch('/api/flat'+path,options);
  const result=await res.json();
  if(!res.ok)throw Error(result.error||'请求失败');
  return result;
}
async function simulate(rtl=false){
  if(!valid()||live||pending)return;
  stop();busy(true);
  $('camera').hidden=true;
  status('正在校验航线…');
  const check=revision;
  try{
    const result=await api('',rtl?{mission,returnAt:time}:{mission});
    if(check!==revision)return;
    run=result;
    returned=rtl;
    preview=true;
    $('modeText').textContent='运动学预演';
    $('sdf').hidden=false;
    $('sdf').href='/api/flat/'+encodeURIComponent(run.id)+'/world.sdf';
    time=rtl?Math.min(time,run.duration):0;
    $('seek').max=run.duration;
    status('运动学预演 · 仅估算几何可见性，未接入 PX4'+(mission.target?' · 观测 '+run.observed_s.toFixed(1)+' s':''));
    play();
  }catch(e){status(e.message,true)}
  finally{busy(false)}
}
$('launch').onclick=async()=>{
  if(!offline)return simulate();
  if(!valid()||pending)return;
  busy(true);
  try{
    const auth=await fetch('/api/runs',{cache:'no-store'});
    if(!auth.ok)throw Error('上位机连接失败');
    const exported=await globalThis.routeMode.exportPlan(mission,(await auth.json()).token);
    status(exported?'已导出离线任务。未连接飞机。':'已取消导出。');
  }catch(e){status(e.message,true)}
  finally{busy(false)}
};
$('return').onclick=async()=>{
  if(!live)return simulate(true);
  returned=true;redraw();
  try{
    await api('/return',{id:run.id});
    if(live)status('已请求 PX4 仿真回库');
  }catch(e){returned=false;redraw();status(e.message,true)}
};
function poll(){
  if(!live)return;
  const base='/'+encodeURIComponent(run.id);
  api(base+'/live').then(data=>{
    const f=data.frames.at(-1);
    if(f){
      run.frames=data.frames;
      run.duration=time=f.t;
      $('seek').max=time;
    }
    if(data.front){
      $('camera').hidden=false;
      if(!$('front').src||$('front').complete)$('front').src='/api/flat'+base+'/front.jpg?t='+Date.now();
    }
    live=['running','starting'].includes(data.state);
    $('camera').querySelector('figcaption').textContent=live?'前视单目 · PX4 仿真':'前视单目 · 末帧静图';
    const names={starting:'启动中',running:'飞行中',complete:'完成',failed:'失败'};
    $('modeText').textContent=live?'PX4 实时':'PX4 记录';
    status('PX4 仿真 · '+names[data.state]+' '+(data.message||'')+
      (mission.target?' · 观测 '+(data.observed_s??0).toFixed(1)+' s':''),data.state==='failed');
    busy(false);
    if(live)setTimeout(poll,250);
    else try{sessionStorage.removeItem(ACTIVE)}catch{}
  }).catch(e=>{
    status('PX4 状态未知，正在重连 · '+e.message,true);
    setTimeout(poll,1000);
  });
}
$('sitl').onclick=async()=>{
  if(offline||!preview||!run||live||pending)return;
  if(!confirm('启动本机 PX4 仿真并执行当前空地航线？'))return;
  stop();busy(true);
  try{
    await api('/start',{id:run.id});
    try{sessionStorage.setItem(ACTIVE,JSON.stringify({id:run.id,mission}))}catch{}
    preview=false;live=true;returned=false;
    $('front').removeAttribute('src');
    run.frames=[];run.duration=time=0;
    $('modeText').textContent='PX4 实时';
    status('正在启动 PX4 仿真…');
    busy(false);poll();
  }catch(e){busy(false);status(e.message,true)}
};
globalThis.routeMode?.bindImport({
  ready:()=>!live&&!pending,
  status,
  apply:p=>{
    mission=p;target=p.target||{...defaultTarget};radar=p.radar||{...defaultRadar};
    index=0;mode='points';render();
    status('已导入「'+p.name+'」。未启动飞行。');
  }
});
new ResizeObserver(draw).observe(canvas);
updateSaved();
render();

function reconnect(){
  let saved;
  try{saved=JSON.parse(sessionStorage.getItem(ACTIVE))}catch{return}
  if(!saved?.mission||!/^[0-9a-f]{24}$/.test(saved.id))return;
  mission=saved.mission;
  target=mission.target||{...defaultTarget};radar=mission.radar||{...defaultRadar};
  render();
  run={id:saved.id,frames:[],duration:0};
  live=true;busy(false);
  status('正在重新连接本机 PX4 仿真…');
  poll();
}
if(offline){
  $('launch').textContent='校验并导出 JSON';
  changed();
}else reconnect();
