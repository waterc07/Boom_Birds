import {plateImage,plateCaption} from './observe.js';

const $=id=>document.getElementById(id);
const names={front:'前视单目',plates:'前视单目 · 识别框',tracks:'前视单目 · VIO 与识别框',
  flow:'下视光流',vectors:'下视 · LK 光流',down:'下视 · 停机板',tags:'下视 · 机位标签',tof:'TMF8829 · 全视场'};
const legend={
  plates:'同帧识别框，仅供监看。',
  tracks:'青线为 VIO 轨迹，绿点为跟踪点，黄点为新特征。紫色 R7 圈为雷达双板圆心，是否纠偏见日志。装甲板框仅在同次曝光检出时显示。',
  vectors:'青线为相邻帧间的 LK 光流，绿点为本帧匹配位置。',
  tags:'绿色标签框为 PnP 采用，黄色为仅检出。蓝色点线为同帧投影到可见板内的 LK 光流，全视场请选「光流」。',
  tof:'近暖远冷，黑色无效。全视场分区图与前向航路内的障碍统计范围不同。'
};
const stateNames={clear:'监测中',brake:'制动',bypass:'绕行',blocked:'受阻',return:'返航',stale:'读数过期'};
const finite=Number.isFinite;
const text=(id,value)=>{if($(id).textContent!==value)$(id).textContent=value};

function sample(list,frame){
  let a=0,b=list?.length||0;
  while(a<b){const k=(a+b)>>1;if(list[k][0]<=frame)a=k+1;else b=k}
  return a?list[a-1]:null;
}

function boxes(ctx,photo){
  const kinds=photo[2];
  photo[3].forEach(([x,y,w,h,side],i)=>{
    const color=kinds[i]==='base'?'#ffcf57':'#55f6ab';
    const label=(side==='red'?'红方':side==='blue'?'蓝方':'')+(kinds[i]==='base'?'基地':'前哨站');
    ctx.lineWidth=5;ctx.strokeStyle='#04121a';ctx.strokeRect(x,y,w,h);
    ctx.lineWidth=2.5;ctx.strokeStyle=color;ctx.strokeRect(x,y,w,h);
    ctx.font='bold 17px system-ui, sans-serif';
    const width=ctx.measureText(label).width+16,left=Math.min(x,640-width);
    const top=y>=27?y-27:Math.min(y+h+2,455);
    ctx.fillStyle='#04121af0';ctx.fillRect(left,top,width,25);
    ctx.fillStyle=color;ctx.fillText(label,left+8,top+19);
  });
}

function deckPoints(ctx,data){
  ctx.lineCap='round';
  for(const [x,y,u,v] of data.pairs){
    ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(u,v);
    ctx.strokeStyle='#081421';ctx.lineWidth=5;ctx.stroke();
    ctx.strokeStyle='#61eaff';ctx.lineWidth=2.5;ctx.stroke();
    ctx.beginPath();ctx.arc(u,v,3.3,0,2*Math.PI);
    ctx.strokeStyle='#041927';ctx.lineWidth=3;ctx.stroke();
    ctx.fillStyle='#35dbff';ctx.fill();
  }
}

export function createSensors(){
  const layers={front:'detect',down:'detect'},stamps=new Map();
  const pending=new Map(),shown=new Map();
  let lens='',latest,indexed=0,source;
  function clear(id,message){
    pending.delete(id);shown.delete(id);
    const screen=$(id);
    screen.hidden=true;delete screen.dataset.frame;delete screen.dataset.channel;
    $(id+'Zoom').disabled=true;
    text(id+'No','');text(id+'Empty',message);
    if(id!=='tof')text(id+'Count','');
    if(lens===id){$('enlarged').hidden=true;text('lensInfo',message)}
  }
  function setTmf(label){
    text('tofMode',label);
    $('tof').setAttribute('aria-label','TMF8829 前向全视场 '+label+' 分区距离');
  }
  function reset(){
    setTmf('');
    latest=source=null;stamps.clear();indexed=0;
    for(const id of ['front','down','tof'])clear(id,'等待图像');
    for(const id of ['tofState','tofRange','tofAction'])text(id,'—');
    $('tofState').className='';$('tofDelay').hidden=true;
    $('armorOpen').hidden=false;
    if($('lens').open)$('lens').close();
    lens='';
  }
  for(const id of ['front','down']){
    const buttons=[...$(id+'Mode').querySelectorAll('button')];
    for(const b of buttons)b.onclick=()=>{
      layers[id]=b.dataset.layer;
      for(const el of buttons){
        el.classList.toggle('selected',el===b);
        el.setAttribute('aria-pressed',el===b);
      }
      if(latest)paint();
    };
  }
  function zoom(id){
    if(id!==lens||!$('lens').open)return;
    const src=$(id),big=$('enlarged'),view=shown.get(id);
    if(!view)return;
    big.width=src.width;big.height=src.height;
    big.getContext('2d').drawImage(src,0,0);
    big.dataset.frame=src.dataset.frame;big.dataset.channel=src.dataset.channel;
    big.hidden=false;big.className=id==='tof'?'pixels':'';
    text('lensLabel',names[view.channel]+(id==='tof'?' '+$('tofMode').textContent:''));
    text('lensInfo',[$(id+'No').textContent,view.note,legend[view.channel]].filter(Boolean).join(' · '));
  }
  for(const id of ['front','down','tof']){
    $(id+'Zoom').onclick=()=>{
      if($(id).hidden)return;
      lens=id;$('lens').showModal();zoom(id);
    };
  }
  $('lens').addEventListener('close',()=>lens='');
  function caption(id,view){
    const age=latest.r.t-stamps.get(view.frame[0])?.t;
    text(id+'No','#'+view.frame[0]+(age>.36?' · '+age.toFixed(1)+'s 前':''));
    if(id!=='tof'){
      const short=view.note.replace('装甲板 · ','').replace(/ · PnP [0-9]+/,'');
      text(id+'Count',short);
      $(id+'Count').title=view.note;
    }
    $(id+'Zoom').title=(legend[view.channel]||names[view.channel])+' 点击放大';
  }
  function commit(id,view,img){
    const screen=$(id);
    screen.width=img.naturalWidth;screen.height=img.naturalHeight;
    const ctx=screen.getContext('2d');
    ctx.drawImage(img,0,0);
    if(screen.width===640&&screen.height===480){
      if(view.photo)boxes(ctx,view.photo);
      if(view.deck)deckPoints(ctx,view.deck);
    }
    screen.dataset.frame=String(view.frame[0]);screen.dataset.channel=view.channel;
    screen.hidden=false;$(id+'Zoom').disabled=false;
    text(id+'Empty','');
    shown.set(id,{...view,img});
    caption(id,view);zoom(id);
  }
  // 两个视图共用一次解码。新帧准备好之前，保留旧图和它的帧号、标注。
  function show(id,channel,frame,empty,note,extra={}){
    if(!frame){clear(id,empty);return}
    const view={frame,channel,note,...extra},url=frame[1];
    const current=shown.get(id),request=pending.get(id);
    if(current?.frame[1]===url){
      pending.delete(id);
      if(current.photo!==view.photo||current.deck!==view.deck)commit(id,view,current.img);
      else{
        current.note=note;
        caption(id,current);
      }
      return;
    }
    if(request?.url===url){request.view=view;return}
    const job={url,view};
    pending.set(id,job);
    const img=new Image();
    img.src=url;
    img.decode().then(()=>{
      if(pending.get(id)!==job)return;
      pending.delete(id);
      commit(id,job.view,img);
    }).catch(()=>{
      if(pending.get(id)!==job)return;
      pending.delete(id);
      if(!current){clear(id,'此帧未能载入');return}
      text(id+'No','#'+current.frame[0]+' · 上帧');
      if(id!=='tof')text(id+'Count','载入失败，保留上帧');
      if(lens===id)text('lensInfo','载入失败，保留上帧 #'+current.frame[0]);
    });
  }
  function front(){
    const {images,r,live}=latest,raw=sample(images.front,r.frame);
    const empty=live?'等待前视图像':'此时无前视图像';
    const track=sample(images.tracks,r.frame);
    if(layers.front==='raw')return show('front','front',raw,empty,'原图');
    const source=raw||track;
    const old=source&&r.t-stamps.get(source[0])?.t>.36;
    const photo=raw&&!old&&plateImage(raw[0],raw,sample(images.plates,raw[0]));
    const same=track&&source&&track[0]===source[0]&&(!raw||track[1]===raw[1].replace('/front_','/tracks_'));
    const paired=photo&&Array.isArray(photo[3])&&photo[3].length===photo[2].length;
    // 缺时间戳的历史图不能和轨迹拼接，仍可显示录制时的识别图。
    const useTracks=same&&!old&&(!photo||paired);
    const channel=useTracks?'tracks':photo?'plates':'front';
    const note=[];
    if(useTracks&&finite(track[2]))note.push('VIO '+track[2]+' 点');
    if(old)note.push('识别已过期');
    else if(photo)note.push(plateCaption(photo[2]));
    else if(images.plates)note.push(live?'等待本帧识别':'本帧无识别记录');
    else if(latest.map)note.push(latest.map);
    if(!useTracks&&!photo&&!old&&!note.length)note.push('原图');
    show('front',channel,useTracks?track:photo||raw||track,empty,note.join(' · '),
         {photo:useTracks&&paired?photo:null});
  }
  function down(){
    const {images,r,live}=latest;
    const raw=sample(images.flow,r.frame),board=sample(images.down,r.frame);
    const lk=sample(images.vectors,r.frame),tag=sample(images.tags,r.frame);
    const mode=layers.down,empty=live?'等待下视图像':'此时无下视图像';
    const last=Math.max(raw?.[0]??0,lk?.[0]??0,tag?.[0]??0,board?.[0]??0);
    if(mode==='raw'){
      const useBoard=board?.[0]===last;
      return show('down',useBoard?'down':'flow',useBoard?board:raw||board,empty,'原图');
    }
    if(mode!=='flow'&&tag?.[0]===last){
      const prefix=tag[1].replace('/tags_','/vectors_').replace(/\.jpg$/,'.png');
      const deck=lk?.[0]===last&&lk[1]===prefix?tag[2]:null;
      const info=deck?'标签 '+deck.visible+' · PnP '+deck.used+' · 板内光流 '+deck.pairs.length+' 点':'标签图 · 无同帧配准';
      return show('down','tags',tag,empty,info,{deck});
    }
    if(mode!=='flow'&&board?.[0]===last&&!lk)return show('down','down',board,empty,'停机板原图');
    const vector=lk&&(!raw||lk[0]>=raw[0])?lk:null;
    const count=vector&&stamps.get(vector[0])?.lk_tracks;
    const info=vector?'LK 光流'+(finite(count)?' '+count+' 点':''):raw?'光流原图':'';
    show('down',vector?'vectors':'flow',vector||raw,empty,info);
  }
  function tof(){
    const {r,images,live}=latest;
    const frame=sample(images.tof,r.frame),waiting=live?'等待读数':'此架次无记录';
    const state=r.tof_state,recorded=!!state||finite(r.tof_count)||finite(r.tof_min);
    const status=stateNames[state]??(recorded?'已记录':live?'等待中':'未记录');
    const zones=finite(r.tof_count)?r.tof_count+' 区':'—';
    const distance=finite(r.tof_min)?r.tof_min.toFixed(2)+' m':'—';
    const range=!recorded?waiting:state!=='stale'&&!finite(r.tof_min)?'航路内无回波':'航路内 '+zones+' · 最近 '+distance;
    const goal=finite(r.tof_x)&&finite(r.tof_y)?'目标 ('+r.tof_x.toFixed(2)+', '+r.tof_y.toFixed(2)+')':'';
    const cap=finite(r.tof_cap)?'限速 '+r.tof_cap.toFixed(2)+' m/s':'未限速';
    const action=recorded?[cap,goal].filter(Boolean).join(' · '):'—';
    text('tofState',status);text('tofRange',range);text('tofAction',action);
    const delay=finite(r.tof_latency_ms)?'延迟 '+Math.round(r.tof_latency_ms)+' ms · σ '+(finite(r.tof_sigma_mm)?r.tof_sigma_mm.toFixed(1)+' mm':'—')+' · 丢 '+(r.tof_dropped??'—')+' 区':'';
    $('tofDelay').hidden=!delay;text('tofDelay',delay);
    $('tofState').className=state==='clear'?'ok':['blocked','stale'].includes(state)?'bad':state?'warn':'';
    show('tof','tof',frame,images.tof?.length?'尚无图像':live?'等待图像':'无分区图',[status,range,action,delay].filter(Boolean).join(' · '));
  }
  function paint(){
    front();down();tof();
  }
  function draw(images,live,rows,pick){
    if(rows!==source){source=rows;indexed=0;stamps.clear()}
    while(indexed<rows.length){
      const r=rows[indexed++];if(!stamps.has(r.frame))stamps.set(r.frame,r);
    }
    let map='';
    for(let i=pick;i>=0&&rows[pick].t-rows[i].t<=.45;i--){
      const f=rows[i];
      if(f.support>0&&finite(f.lines)&&finite(f.marks)){
        map='匹配 '+f.lines+' 线 · 标线 '+f.marks+' 点';
        break;
      }
    }
    $('armorOpen').hidden=Array.isArray(images?.plates);
    latest={images:images||{},live,r:rows[pick],map};paint();
  }
  return {reset,draw,setTmf};
}
