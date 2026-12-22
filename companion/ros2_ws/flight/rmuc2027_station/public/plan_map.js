export function homeFor(team){
  const sign=team==='red'?-1:1;
  return {x:sign*.8980256616,y:sign*1.0253048822,yaw:sign<0?-45:135};
}
export function turnTeam(plan,team){
  if((plan.team??'blue')===team)return plan;
  const flip=angle=>Number((((angle%360+360)%360)-180).toFixed(9));
  for(const point of plan.points){
    point.x=-point.x;point.y=-point.y;
    if(Number.isFinite(point.yaw))point.yaw=flip(point.yaw);
  }
  for(const box of plan.crossing||[]){
    box.x=-box.x;box.y=-box.y;box.axis=flip(box.axis);
  }
  if(plan.observe){
    plan.observe_side=team==='red'?'blue':'red';
    plan.name=plan.name.replace(/^(红方|蓝方)(?=前哨站|基地)/,team==='red'?'蓝方':'红方');
  }
  plan.team=team;
  return plan;
}
// 规划画布标出各箱中心的行程。飞行监控只用当前采样提供的箱体位姿。
export function movingPreview(variant,crossing){
  if(Array.isArray(crossing)&&variant)return crossing.map(b=>{
    const angle=b.axis*Math.PI/180;
    return {...b,dx:b.amp*Math.cos(angle),dy:b.amp*Math.sin(angle)};
  });
  const distance=[.12,.13,.14][variant-1];
  return distance?[
    {x:-.25,y:2.51,dx:.791*distance,dy:.611*distance},
    {x:.2,y:5.25,dx:.36,dy:0},
    {x:-2.6,y:3.25,dx:0,dy:.35}
  ]:[];
}
// 历史制动帧可能仍带上一轮的轨迹。仅显示控制器正在跟踪的样条。
export function activeSpline(row){
  return row?.ego_state==='track'&&Array.isArray(row.ego_path)?row.ego_path:[];
}
export function obstacleCenter(points,team){
  const home=homeFor(team);
  const p=points[0];
  return p?{x:(home.x+p.x)/2,y:(home.y+p.y)/2,h:p.h}:null;
}
export function legYaw(points,index,team){
  const home=homeFor(team);
  const a=points[index-1]??home,b=points[index];
  if(!b||Math.hypot(b.x-a.x,b.y-a.y)<1e-6)return home.yaw;
  return Math.round(Math.atan2(b.y-a.y,b.x-a.x)*1800/Math.PI)/10;
}
export function landing(points,i,team){
  const home=homeFor(team);
  const p=points[i];
  return !!p&&i===points.length-1&&Math.hypot(p.x-home.x,p.y-home.y)<=.01;
}
export function arrivalYaw(points,i,team){
  if(landing(points,i,team))return homeFor(team).yaw;
  return Number.isFinite(points[i]?.yaw)?points[i].yaw:legYaw(points,i,team);
}
const teal='#70f5e3',gold='#ffc569',ink='#071721';
const projections=new Map();
function projection(team){
  if(!projections.has(team))projections.set(team,import('./arena.js').then(module=>module.fieldImage(team)).catch(error=>{
    console.warn('无法加载 27UC 投影，显示坐标网格',error);
    return null;
  }));
  return projections.get(team);
}

export async function createPlanMap(container,callbacks={}){
  const canvas=document.createElement('canvas');
  canvas.style.cssText='display:block;width:100%;height:100%;touch-action:none;cursor:crosshair';
  canvas.setAttribute('aria-label','ENU 航线编辑。点击加点，拖动航点编号修改位置，机头沿航段飞行，拖动选中点的金色箭头设置停稳后的朝向，拖动空白区域平移，滚轮或双指缩放。');
  container.replaceChildren(canvas);
  const c=canvas.getContext('2d');
  let points=[],obstacle=false,movers=[],inserted=new Set(),selected=-1,width=0,height=0,ppm=1,cx=.5,cy=3;
  let team=callbacks.team?.()??'blue',home=homeFor(team);
  let boxIndex=-1,preview=null,direct=false,locked=false,demo=null;
  const pointHelp=canvas.getAttribute('aria-label');
  let active='east',manual=false,mouse=null,action=null,frame=0,image;
  const fingers=new Map();
  const screen=p=>({x:width/2+(p.x-cx)*ppm,y:height/2-(p.y-cy)*ppm});
  const enu=p=>({x:cx+(p.x-width/2)/ppm,y:cy-(p.y-height/2)/ppm});
  function measure(e){
    const rect=canvas.getBoundingClientRect();
    return {x:(e.clientX-rect.left)*width/rect.width,y:(e.clientY-rect.top)*height/rect.height};
  }
  // 密集航点只避让编号，几何路径与坐标不动。引线指向真实航点。
  let labels=[];
  const center=i=>labels[i]??screen(points[i]);
  function placeLabels(){
    labels=points.map(screen);
    const dragged=action?.drag? action.index:-1;
    if(labels[dragged]&&action.offset){
      labels[dragged].x-=action.offset.x;labels[dragged].y-=action.offset.y;
    }
    for(let round=0;round<10;round++){
      let updated=false;
      for(let i=0;i<labels.length;i++)for(let j=i+1;j<labels.length;j++){
        const a=labels[i],b=labels[j];
        const dx=b.x-a.x,dy=b.y-a.y,dist=Math.hypot(dx,dy);
        if(dist>=37.9)continue;
        const scale=(38-dist)/(dist||1),x=(dist?dx:1)*scale,y=dy*scale;
        const shift=i===dragged?0:j===dragged?1:.5;
        a.x-=x*shift;a.y-=y*shift;b.x+=x*(1-shift);b.y+=y*(1-shift);
        updated=true;
      }
      if(!updated)break;
    }
    labels.forEach((pt,i)=>{
      const actual=screen(points[i]);
      if(Math.hypot(pt.x-actual.x,pt.y-actual.y)<3)return;
      line(actual,pt,ink,4);line(actual,pt,'#e3f5ff',1.4);
      dot(actual,4,ink);dot(actual,2,'#fff');
    });
  }
  function hit(p){
    let index=-1,best=18;
    points.forEach((pt,i)=>{
      const q=center(i),dist=Math.hypot(p.x-q.x,p.y-q.y);
      if(dist<best){index=i;best=dist}
    });
    return index;
  }
  const yaw=i=>arrivalYaw(points,i,team);
  // 限制在屏幕像素，避免缩放后箭头落在编号的拖动区域内。
  function direction(i,deg=yaw(i),focus=i===selected){
    const angle=deg*Math.PI/180;
    const dx=Math.cos(angle),dy=-Math.sin(angle);
    const p=center(i);
    const at=d=>({x:p.x+d*dx,y:p.y+d*dy});
    let length=29;
    if(focus){
      length=[53,78,36].find(r=>{
        const q=at(r);
        return q.x>=9&&q.y>=9&&q.x<=width-9&&q.y<=height-9&&hit(q)===-1;
      })??53;
    }
    return {p,dx,dy,length,angle,tip:at(length)};
  }
  function handle(p){
    if(!callbacks.heading||!points[selected]||landing(points,selected,team)||callbacks.fixed?.(selected))return false;
    const a=direction(selected);
    const x=p.x-a.p.x,y=p.y-a.p.y;
    const along=x*a.dx+y*a.dy;
    return along>=21 && along<=a.length+11 && Math.abs(x*a.dy-y*a.dx)<=13;
  }
  function setHeading(action,p){
    const dx=p.x-action.origin.x,dy=action.origin.y-p.y;
    if(Math.hypot(dx,dy)<8)return;
    const deg=Math.round(Math.atan2(dy,dx)*1800/Math.PI)/10;
    if(action.lastYaw!==deg){
      action.lastYaw=deg;
      callbacks.heading(action.index,deg);
    }
  }
  function arrow(a,color,focus){
    c.save();
    c.translate(a.p.x,a.p.y);c.rotate(-a.angle);
    const tip=a.length,base=tip-(focus?15:10),half=focus?9:6;
    if(focus){
      c.beginPath();c.arc(0,0,tip,0,2*Math.PI);
      c.setLineDash([3,5]);c.lineWidth=1;c.strokeStyle='#ffc56978';c.stroke();c.setLineDash([]);
      line({x:14,y:0},{x:base+6,y:0},ink,7);
      line({x:14,y:0},{x:base+6,y:0},color,3);
    }
    c.beginPath();c.moveTo(tip,0);c.lineTo(base,-half);c.lineTo(base+2,0);
    c.lineTo(base,half);c.closePath();c.lineJoin='round';
    c.strokeStyle=ink;c.lineWidth=4;c.stroke();c.fillStyle=color;c.fill();
    c.restore();
  }
  function line(a,b,color,w=1){
    c.beginPath();c.moveTo(a.x,a.y);c.lineTo(b.x,b.y);
    c.strokeStyle=color;c.lineWidth=w;c.stroke();
  }
  function dot(p,r,color){
    c.fillStyle=color;c.beginPath();c.arc(p.x,p.y,r,0,2*Math.PI);c.fill();
  }
  function tag(p,label,color,below=false){
    const w=c.measureText(label).width+13;
    const x=Math.min(width-w-3,Math.max(3,p.x-w/2)),y=(below&&p.y<height-43)||p.y<40?p.y+19:p.y-39;
    c.fillStyle='#071721ed';c.beginPath();c.roundRect(x,y,w,20,4);c.fill();
    c.fillStyle=color;c.fillText(label,x+w/2,y+10);
  }
  function segment(a,b,closed,middle=.5){
    line(a,b,'#061923b0',locked?9:6);line(a,b,teal,locked?5:2.5);
    if(locked){
      c.save();c.setLineDash([9,8]);line(b,a,gold,2.5);c.restore();
    }
    const dx=b.x-a.x,dy=b.y-a.y;
    if(Math.hypot(dx,dy)<57)return;
    c.save();c.translate(a.x+middle*dx,a.y+middle*dy);c.rotate(Math.atan2(dy,dx));
    for(const sign of closed?[1]:[-1,1]){
      const color=sign===1?teal:locked?gold:'#a1c6cf';
      for(const side of [-1,1]){
        const a={x:sign*4,y:side*6},b={x:sign*12,y:0};
        line(a,b,ink,5.5);line(a,b,color,2.5);
      }
    }
    c.restore();
  }
  function marker(i){
    const a=direction(i),p=a.p,focus=i===selected;
    const via=inserted.has(i+1),fixed=landing(points,i,team),inbound=legYaw(points,i,team);
    const custom=fixed||Number.isFinite(points[i].yaw);
    const color=focus?gold:via?'#ffaf87':teal;
    if(focus)dot(p,19,'#ffbc493e');
    if(i===points.length-1){
      c.beginPath();c.arc(p.x,p.y,15,0,Math.PI*2);c.lineWidth=1.5;c.strokeStyle=color;c.stroke();
    }
    dot(p,13,ink);dot(p,11,color);
    c.font='bold 13px system-ui';c.fillStyle=ink;
    c.fillText(i+1,p.x,p.y);
    if(focus||via||fixed||(ppm>=54&&points.length<=10)){
      c.font='bold 11px system-ui';
      const angle=Math.round(yaw(i)*10)/10;
      const label=fixed?'P01':callbacks.fixed?.(i)?'观测点':via?'绕行 '+(i+1):points[i].h.toFixed(2)+' m';
      tag(p,label+(focus?(custom?'  停 ':'  飞 ')+angle+'°':''),color,fixed||a.dy<-.28);
    }
    if(locked)return;
    if(custom&&Math.abs((inbound-yaw(i)+540)%360-180)>5)arrow(direction(i,inbound,false),teal,false);
    arrow(a,focus||custom?gold:teal,focus&&!fixed&&!callbacks.fixed?.(i));
  }
  function moverPosition(m){
    const q=preview==null||!m.period?0:Math.cos(preview*2*Math.PI/m.period+m.phase*Math.PI/180);
    return screen({x:m.x+q*m.dx,y:m.y+q*m.dy});
  }
  function hitMover(p){
    let k=-1,best=Infinity;
    movers.forEach((m,i)=>{
      const q=moverPosition(m),dx=Math.abs(q.x-p.x),dy=Math.abs(q.y-p.y);
      if(dx>Math.max(19,m.sx*ppm/2+3)||dy>Math.max(19,m.sy*ppm/2+3))return;
      const d=Math.hypot(dx,dy);
      if(d<best){k=i;best=d}
    });
    return k;
  }
  function drawMover(m,i){
    const {x,y,dx,dy,sx=.32,sy=.32}=m,focus=i===boxIndex;
    const a=screen({x:x-dx,y:y-dy}),b=screen({x:x+dx,y:y+dy});
    const pos=moverPosition(m),w=sx*ppm,h=sy*ppm;
    line(a,b,'#45113c',5);line(a,b,'#ffd8e6',2);
    for(const q of [a,b]){dot(q,3.3,'#45113c');dot(q,2,'#ffd8e6')}
    if(preview!=null)dot(screen(m),3,'#ffaec8');
    const box=[pos.x-w/2,pos.y-h/2,w,h];
    c.fillStyle=focus?'#e2336de8':'#ad204ec9';c.fillRect(...box);
    c.strokeStyle=focus?'white':'#ffadbd';c.lineWidth=focus?2:1.5;c.strokeRect(...box);
    if(m.period){
      if(focus){
        c.setLineDash([4,3]);c.strokeStyle='#ffc2d8';
        c.strokeRect(box[0]-4,box[1]-4,w+8,h+8);c.setLineDash([]);
      }
      if(Math.min(w,h)<17)dot(pos,9,focus?'#c61f53':'#671738');
      c.font='bold 13px Consolas,monospace';c.fillStyle='#fff';c.fillText('ABC'[i],pos.x,pos.y);
    }
  }
  function draw(){
    frame=0;
    if(!width||!height)return;
    c.fillStyle='#0a141d';c.fillRect(0,0,width,height);
    const edge=screen({x:-14,y:8});
    if(image){
      c.globalAlpha=.84;c.drawImage(image,edge.x,edge.y,28*ppm,16*ppm);c.globalAlpha=1;
    }
    c.strokeStyle='#7ca2b8';c.lineWidth=1;c.strokeRect(edge.x,edge.y,28*ppm,16*ppm);
    c.textAlign='center';c.textBaseline='middle';
    c.font='11px Consolas,monospace';
    const step=ppm<25?5:1;
    for(let x=-14;x<=14;x++){
      const p=screen({x,y:8}),q=screen({x,y:-8});
      line(p,q,x?'#c0def82b':'#cbebff63');
      if(x%step===0&&p.x>25&&p.x<width-18){
        c.fillStyle='#dcebfa';c.fillText(x,p.x,height-12);
      }
    }
    for(let y=-8;y<=8;y++){
      const p=screen({x:-14,y}),q=screen({x:14,y});
      line(p,q,y?'#c0def82b':'#cbebff63');
      if(y%step===0&&p.y>15&&p.y<height-24){
        c.fillStyle='#dcebfa';c.fillText(y,14,p.y);
      }
    }
    if(mouse&&!action){
      c.setLineDash([3,5]);
      line({x:mouse.x,y:0},{x:mouse.x,y:height},'#cceeff48');
      line({x:0,y:mouse.y},{x:width,y:mouse.y},'#cceeff48');
      c.setLineDash([]);
    }
    const closed=landing(points,points.length-1,team);
    let old=screen(home);
    for(const item of points){
      const next=screen(item);
      segment(old,next,closed||direct,(obstacle||movers.length)&&item===points[0] ? .29 : .5);
      old=next;
    }
    if(direct){
      c.setLineDash([6,5]);
      segment(old,screen(home),true);
      c.setLineDash([]);
    }
    movers.forEach((m,i)=>{if(i!==boxIndex)drawMover(m,i)});
    if(obstacle&&points.length){
      const m=screen(obstacleCenter(points,team)),d=.38*ppm;
      c.fillStyle='#ff812a';c.strokeStyle='#41210f';c.lineWidth=2;
      c.fillRect(m.x-d/2,m.y-d/2,d,d);
      c.strokeRect(m.x-d/2,m.y-d/2,d,d);
      c.font='bold 11px system-ui';
      tag({x:m.x,y:m.y-d/2},'模拟障碍','#ffc28a');
    }
    const pad=screen(home);
    dot(pad,10,ink);dot(pad,7,'#fff');dot(pad,4,team==='red'?'#e34458':'#267efb');
    c.font='bold 12px system-ui';if(!closed)tag(pad,team==='red'?'红 P01':'蓝 P01','#fff');
    placeLabels();
    points.forEach((_,i)=>{if(i!==selected)marker(i)});
    if(points[selected])marker(selected);
    if(locked&&demo){
      const pos=screen(demo.pos),color=demo.hold?'#fff':demo.returning?gold:teal;
      c.beginPath();c.arc(pos.x,pos.y,demo.hold?19:14,0,Math.PI*2);
      c.lineWidth=6;c.strokeStyle=ink;c.stroke();
      c.lineWidth=3;c.strokeStyle=color;c.stroke();
      if(!demo.hold&&!demo.done){dot(pos,8,ink);dot(pos,6,color);dot(pos,3,'#fff')}
    }
    if(movers[boxIndex])drawMover(movers[boxIndex],boxIndex);
    const loc=mouse?enu(mouse):null;
    const coord=loc?'X '+loc.x.toFixed(2)+'   Y '+loc.y.toFixed(2)+' m':'X →    Y ↑   /   1 m';
    c.font='bold 12px Consolas,monospace';
    const badge=image?coord:'仅网格  '+coord;
    const w=c.measureText(badge).width+16;
    c.fillStyle='#071721e6';c.fillRect(width-w-8,height-48,w,23);
    c.fillStyle=image?'#e0f4ff':gold;c.fillText(badge,width-w/2-8,height-36);
  }
  function paint(){if(!frame)frame=requestAnimationFrame(draw)}
  function view(mode){
    active=mode;manual=false;
    if(mode==='route'&&points.length){
      const xs=[home.x,...points.map(p=>p.x),...movers.flatMap(p=>[1,-1].map(d=>p.x+d*(Math.abs(p.dx)+(p.sx??.32)/2)))];
      const ys=[home.y,...points.map(p=>p.y),...movers.flatMap(p=>[1,-1].map(d=>p.y+d*(Math.abs(p.dy)+(p.sy??.32)/2)))];
      const l=Math.min(...xs),r=Math.max(...xs),t=Math.max(...ys),b=Math.min(...ys);
      cx=(l+r)/2;cy=(t+b)/2;
      const margin=Math.min(76,width*.21,height*.21);
      ppm=Math.max(1,Math.min((width-margin*2)/Math.max(2.5,r-l),(height-margin*2)/Math.max(2.5,t-b)));
    }else{
      const field=mode==='field';
      const sign=team==='red'?-1:1;
      cx=field?0:sign*.5;cy=field?0:sign*3;
      ppm=Math.max(1,Math.min(width/(field?29:8),height/(field?17:7)));
    }
    paint();
  }
  function resize(){
    width=container.clientWidth;height=container.clientHeight;
    if(!width||!height)return;
    const ratio=Math.min(window.devicePixelRatio||1,2);
    canvas.width=Math.round(width*ratio);canvas.height=Math.round(height*ratio);
    c.setTransform(ratio,0,0,ratio,0,0);
    if(!manual)view(active);
    paint();
  }
  function update(list,index=-1,added=[],blocked=false,moving=0,crossing,edit=-1,time=null,custom=false){
    const next=callbacks.team?.()??'blue';
    if(next!==team){
      team=next;home=homeFor(team);image=null;
      fingers.clear();action=null;
      projection(team).then(result=>{if(team===next){image=result;paint()}});
    }
    const readOnly=!!callbacks.readOnly?.();
    if(locked!==readOnly){
      fingers.clear();action=null;locked=readOnly;
      canvas.style.cursor=locked?'grab':'crosshair';
      canvas.title='';
    }
    direct=!!list?.length&&!landing(list,list.length-1,team)&&!readOnly;
    obstacle=blocked;movers=movingPreview(moving,crossing);
    boxIndex=edit;preview=time;
    canvas.setAttribute('aria-label',locked?'固定观测航线，只读。拖动画布平移，滚轮或双指缩放。':edit<0?pointHelp:'障碍物布设。拖动 A、B、C 修改中心位置，点击空白处放置当前箱体，滚轮或双指缩放。');
    points=list??[];selected=edit>=0?-1:index;inserted=new Set(added);paint();
  }
  function report(p){
    mouse=p;
    const q=enu(p);callbacks.cursor?.(q.x,q.y);
    paint();
  }
  function panTo(p,anchor){
    manual=true;
    cx=anchor.x-(p.x-width/2)/ppm;cy=anchor.y+(p.y-height/2)/ppm;
  }
  function zoom(value,at,anchor){
    ppm=Math.max(Math.min(width/32,height/20),Math.min(600,value));
    panTo(at,anchor);
    report(at);
  }
  function pair(){
    const [a,b]=fingers.values();
    return {x:(a.x+b.x)/2,y:(a.y+b.y)/2,d:Math.max(1,Math.hypot(b.x-a.x,b.y-a.y))};
  }
  canvas.onwheel=e=>{
    e.preventDefault();
    const p=measure(e);
    zoom(ppm*Math.exp(-Math.sign(e.deltaY)*.17),p,enu(p));
  };
  canvas.oncontextmenu=e=>e.preventDefault();
  canvas.onpointerdown=e=>{
    const p=measure(e);
    canvas.setPointerCapture(e.pointerId);fingers.set(e.pointerId,p);
    if(fingers.size>1){
      const mid=pair();
      action={pinch:true,d:mid.d,scale:ppm,anchor:enu(mid)};
      return;
    }
    const add=!locked&&e.button===0&&!e.shiftKey;
    if(add&&boxIndex>=0){
      const i=hitMover(p);
      const actual=i<0?p:moverPosition(movers[i]);
      action={p,anchor:enu(p),box:i,drag:false,offset:{x:actual.x-p.x,y:actual.y-p.y}};
      callbacks.chooseBox(i<0?boxIndex:i);
      canvas.style.cursor='grabbing';report(p);return;
    }
    const index=add?hit(p):-1;
    if(add&&index<0&&handle(p)){
      action={p,index:selected,origin:center(selected),heading:true,drag:false};
    }else{
      action={p,anchor:enu(p),add,index,drag:false};
      if(index>=0){
        const actual=screen(points[index]);
        action.offset={x:actual.x-p.x,y:actual.y-p.y};
        callbacks.select?.(index);
      }
    }
    canvas.style.cursor='grabbing';
    report(p);
  };
  function movePoint(a,p){
    const q=enu({x:p.x+a.offset.x,y:p.y+a.offset.y});
    a.last=p;
    if(a.box==null&&callbacks.fixed?.(a.index))return;
    if(a.box>=0)callbacks.moveBox(a.box,q.x,q.y);
    else callbacks.move?.(a.index,q.x,q.y);
  }
  canvas.onpointermove=e=>{
    const p=measure(e);
    if(fingers.has(e.pointerId))fingers.set(e.pointerId,p);
    if(!action){
      if(locked){canvas.style.cursor='grab';report(p);return}
      if(boxIndex>=0){
        canvas.style.cursor=hitMover(p)>=0?'grab':'crosshair';
        canvas.title='拖动箱体，或点击地图设中心';
        report(p);return;
      }
      const onHandle=hit(p)<0&&handle(p);
      canvas.style.cursor=onHandle?'alias':hit(p)>=0?'grab':'crosshair';
      canvas.title=onHandle?'拖动金色箭头调整停稳后的到点朝向':'';
    }else if(action.pinch){
      if(fingers.size>=2){
        const mid=pair();zoom(action.scale*mid.d/action.d,mid,action.anchor);
      }
      return;
    }else{
      if(Math.hypot(p.x-action.p.x,p.y-action.p.y)>4)action.drag=true;
      if(action.drag){
        if(action.heading)setHeading(action,p);
        else if(action.box>=0||action.index>=0)movePoint(action,p);
        else panTo(p,action.anchor);
      }
    }
    report(p);
  };
  function release(e){
    if(!fingers.delete(e.pointerId))return;
    if(fingers.size)return;
    const a=action;action=null;canvas.style.cursor=locked?'grab':'crosshair';
    if(a&&!a.pinch&&e.type==='pointerup'){
      const p=measure(e),q=enu(p);
      if(a.box!=null){
        if(a.box<0&&!a.drag)callbacks.moveBox(boxIndex,q.x,q.y);
        else if(a.box>=0&&a.drag&&(a.last?.x!==p.x||a.last?.y!==p.y))movePoint(a,p);
      }else if(a.heading){
        if(a.drag||Math.hypot(p.x-a.p.x,p.y-a.p.y)>4)setHeading(a,p);
      }else if(!a.drag&&a.add&&a.index===-1)callbacks.add?.(q.x,q.y);
      else if(a.drag&&a.index>=0&&(a.last?.x!==p.x||a.last?.y!==p.y))movePoint(a,p);
    }
    if(e.pointerType==='touch')mouse=null;
    paint();
  }
  canvas.onpointerup=canvas.onpointercancel=canvas.onlostpointercapture=release;
  canvas.onpointerleave=()=>{if(!action){mouse=null;paint()}};
  const observer=new ResizeObserver(resize);
  observer.observe(container);resize();
  const initial=team,first=await projection(team);
  if(team===initial)image=first;
  paint();
  function dispose(){observer.disconnect();cancelAnimationFrame(frame);canvas.remove()}
  return {update,resize,view,dispose,demo(s){demo=s;paint()},preview(t){preview=t;paint()}};
}
