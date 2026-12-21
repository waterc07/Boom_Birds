import {practiceMotion,practiceTarget,replayContacts} from './armor_geometry.js';

export function practiceFrames(flight,rows,kind='outpost'){
  const motion=practiceMotion(flight);
  if(!motion)return [];
  const first=new Map(),frames=[];
  for(const row of rows)if(!first.has(row.frame))first.set(row.frame,row);
  for(const [no,url] of flight.images?.front||[]){
    const row=first.get(no);
    if(!row||!Number.isFinite(row.t)||!Number.isInteger(no)||
      url!=='/api/image/'+flight.id+'/front_'+String(no).padStart(4,'0')+'.jpg')continue;
    frames.push({no,url,t:row.t,target:practiceTarget(row,motion,kind)});
  }
  return frames;
}

export function practiceScore(){
  const hits=new Set();
  const key=frame=>frame.no+'/'+frame.target?.label;
  let shots=0;
  return {
    get hits(){return hits.size},
    get shots(){return shots},
    get points(){return hits.size*10},
    get accuracy(){return shots?Math.round(100*hits.size/shots)+'%':'—'},
    cleared:frame=>hits.has(key(frame)),
    record(frame,hit){
      if(!frame?.target||hits.has(key(frame)))return false;
      shots++;
      if(hit)hits.add(key(frame));
      return true;
    }
  };
}

export function nextTarget(frames,frame,score){
  const available=f=>f.target&&!score.cleared(f);
  return frames.find(f=>f.no>frame?.no&&available(f))||frames.find(available);
}

const $=id=>document.getElementById(id);

export function createArmorPractice(read){
  const dialog=$('armorDialog'),board=$('armorBoard'),target=$('armorTarget'),miss=$('armorMiss');
  const status=$('armorStatus'),next=$('armorNext');
  let photo=$('armorPhoto');
  let score=practiceScore(),frames=[],frame,ready=false,request=0;

  function feedback(text,state=''){
    status.textContent=text;
    status.dataset.state=state;
  }
  function paint(){
    $('armorPoints').textContent=score.points;
    $('armorHits').textContent=score.hits+' / '+score.shots;
    $('armorAccuracy').textContent=score.accuracy;
    $('armorReset').disabled=!score.shots;
    const zone=ready&&frame?.target;
    const hit=zone&&score.cleared(frame);
    target.hidden=!zone;
    if(zone){
      target.style.left=zone.u/640*100+'%';
      target.style.top=zone.v/480*100+'%';
      target.setAttribute('aria-label',zone.label+(hit?'，已命中':'，点击攻击'));
      target.classList.toggle('cleared',hit);
      target.disabled=hit;
    }
    board.classList.toggle('active',!!zone&&!hit);
    const later=nextTarget(frames,frame,score);
    next.disabled=!later||(ready&&later===frame);
    $('armorLabel').textContent=zone?zone.label:'';
  }
  function hint(){
    if(!frames.length)feedback('该架次暂无 27UC 仿真前视靶场数据');
    else if(frame&&!ready)feedback('正在读取前视抽帧…');
    else if(!frame?.target){
      if(!next.disabled)feedback('此帧无靶，请切换到下一靶帧');
      else feedback(frames.some(f=>f.target)?'本组完成 · 清零后可重新练习':'此类靶板没有可用靶帧');
    }
    else if(score.cleared(frame))feedback('此帧已命中','hit');
    else feedback('点击金色靶圈攻击装甲板');
  }
  function show(entry){
    const token=++request;
    frame=entry;
    ready=false;
    miss.hidden=photo.hidden=true;
    $('armorStamp').textContent=frame?'前视 #'+frame.no+' · '+frame.t.toFixed(2)+' s':'前视';
    paint();hint();
    if(!frame)return;
    // 图片和靶圈同时切换。快速换帧时，不让上一张的 onload 恢复旧靶圈。
    const image=new Image();
    image.onload=()=>{
      if(request!==token)return;
      if(image.naturalWidth!==640||image.naturalHeight!==480){feedback('此帧与仿真前视尺寸不符');return}
      image.id=photo.id;image.alt=photo.alt;image.draggable=false;
      photo.replaceWith(image);
      photo=image;
      ready=true;
      paint();hint();
    };
    image.onerror=()=>{if(request===token)feedback('抽帧载入失败，可重试或切换靶帧')};
    image.src=frame.url;
  }
  function contacts(flight,rows,live){
    const result=live?null:replayContacts(flight,rows);
    const label=$('armorContacts'),log=$('armorEvents');
    log.textContent='';
    if(!result){
      label.textContent=live?'仅回放可统计':'无可用仿真姿态';
      return;
    }
    label.textContent=result.events.length+' 次'+(result.incomplete?' · 记录有缺口':'');
    log.textContent=result.events.map(e=>e.t.toFixed(3)+' s   '+e.label).join('\n');
  }
  function snapshot(){
    const {flight,rows,pick,live}=read();
    frames=practiceFrames(flight,rows,$('armorKind').value);
    contacts(flight,rows,live);
    $('armorNow').textContent=live?'最新帧':'当前帧';
    show(frames.findLast(f=>f.no<=rows[pick]?.frame));
  }
  function record(e){
    const hit=target.contains(e.target);
    if(!ready||!score.record(frame,hit))return;
    miss.hidden=hit;
    if(!hit){
      const rect=board.getBoundingClientRect();
      miss.style.left=(e.clientX-rect.left)/rect.width*100+'%';
      miss.style.top=(e.clientY-rect.top)/rect.height*100+'%';
    }
    paint();
    feedback(hit?'命中 +10'+(next.disabled?' · 本组完成':''):'未命中 · 再试一次',hit?'hit':'miss');
  }
  $('armorOpen').onclick=()=>{dialog.showModal();snapshot()};
  $('armorNow').onclick=snapshot;
  $('armorKind').onchange=snapshot;
  next.onclick=()=>show(nextTarget(frames,frame,score));
  $('armorReset').onclick=()=>{score=practiceScore();miss.hidden=true;paint();hint()};
  board.onclick=record;
  dialog.addEventListener('close',()=>{
    if(dialog.open)return;
    ++request;
    frames=[];frame=null;ready=false;
    photo.removeAttribute('src');
  });
  return {reset(){
    if(dialog.open)dialog.close();
    score=practiceScore();
  }};
}
