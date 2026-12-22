import {displacement} from './field_motion.js';

const {cos,sin,PI}=Math;
const slope=PI/120,tilt=PI/12;
const levels=[-.132,.072,-.030];

export function practiceMotion(flight){
  const motion=flight?.field?.motion;
  if(flight?.source!=='WP'||!/^live-\d{8}-\d{6}-WP-[a-f0-9]{8}$/.test(flight.id)||
    ![-1,1].includes(motion?.outpost)||!Array.isArray(motion.stops)||
    motion.stops.length!==2||!motion.stops.every(Number.isFinite))return null;
  return motion;
}

function dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]}
function delta(a,b){return [a[0]-b[0],a[1]-b[1],a[2]-b[2]]}
function cross(a,b){return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
function place(center,axes,[x,y,z]){
  return center.map((v,i)=>v+x*axes[0][i]+y*axes[1][i]+z*axes[2][i]);
}

function validPose(r){
  return [r.t,r.tx,r.ty,r.tz,r.tyaw,r.tpitch,r.troll].every(Number.isFinite);
}

function bodyAxes({tyaw:y,tpitch:p,troll:r}){
  const forward=[cos(y)*cos(p),sin(y)*cos(p),-sin(p)];
  const left=[cos(y)*sin(p)*sin(r)-sin(y)*cos(r),sin(y)*sin(p)*sin(r)+cos(y)*cos(r),cos(p)*sin(r)];
  return [forward,left,cross(forward,left)];
}

// 27UC V1.0.0 静态 visual_018.stl 中央斜板的局部包围盒，宽 141 mm。上方运动的飞镖靶不计入。
const baseAngle=27.5*PI/180;
const bases=[1,-1].map(side=>{
  const normal=[-side*sin(baseAngle),0,cos(baseAngle)];
  const across=[0,side,0];
  return {
    label:(side>0?'蓝':'红')+'方基地中央板 · 1 号板',
    center:side>0?[11.45864,0,1.07081]:[-11.46024,.00005,1.07081],
    axes:[normal,across,cross(normal,across)],half:[.00735,.0705,.0625]
  };
});

// 前哨姿态和尺寸对应 rmuc2027_field.addContacts 的三个 armor_*。
function plates(motion,t,kind){
  if(kind==='base')return bases;
  const result=kind==='outpost'?[]:[...bases];
  for(const side of [1,-1]){
    const phase=displacement(side>0?'outpost_blue':'outpost_red',motion,t);
    const up=[0,side*sin(slope),cos(slope)];
    for(const [i,level] of levels.entries()){
      const angle=phase+i*2*PI/3,s=sin(angle),c=cos(angle);
      const radial=[side*c,side*s*cos(slope),-s*sin(slope)];
      const normal=radial.map((v,k)=>cos(tilt)*v-sin(tilt)*up[k]);
      const across=cross(up,radial);
      const center=place([side*3.1,side*3.89414,1.49],[radial,across,up],[.268,0,level]);
      result.push({label:(side>0?'蓝':'红')+'方前哨 · '+(i+1)+' 号板',
        center,axes:[normal,across,cross(normal,across)],half:[.021,.07,.0615]});
    }
  }
  return result;
}

function obstructed(movers,from,to){
  return (movers||[]).some(box=>{
    let near=0,far=1;
    for(let i=0;i<3;i++){
      const d=to[i]-from[i], center=box[i]-from[i], half=box[i+3]/2;
      if(Math.abs(d)<1e-8){
        if(Math.abs(center)>half)return false;
      }else{
        const a=(center-half)/d,b=(center+half)/d;
        near=Math.max(near,Math.min(a,b));far=Math.min(far,Math.max(a,b));
      }
    }
    return near<=far;
  });
}

export function practiceTarget(row,motion,kind){
  if(!validPose(row))return null;
  // Gazebo 175g 左前视，640 × 480。抽帧只提供首条控制记录的仿真真值。
  const axes=bodyAxes(row);
  const eye=place([row.tx,row.ty,row.tz],axes,[.05608413,.03332871,.01911856]);
  let best=null;
  for(const plate of plates(motion,row.t,kind)){
    const d=delta(plate.center,eye),distance=Math.hypot(...d);
    if(distance>6.5)continue;
    const facing=-dot(d,plate.axes[0])/distance,depth=dot(d,axes[0]);
    if(depth<.3||facing<.32||best&&best.facing>=facing)continue;
    const u=325.498234-365.323744*dot(d,axes[1])/depth;
    const v=243.068563-365.323744*dot(d,axes[2])/depth;
    if(u<50||u>590||v<50||v>430||obstructed(row.movers,eye,plate.center))continue;
    best={u,v,facing,label:plate.label};
  }
  return best;
}

// 175 g 的 physics.sdf 碰撞体，中心和半尺寸均为机体系米。四个护圈包含于 body，脚垫用外接盒。
const parts=[
  [[-.001916,.001352,-.004881],[.060,.060523,.013]],
  [[.046414,.000829,.018119],[.01093,.059132,.010]],
  [[-.001916,-.039721,.015969],[.0197,.019696,.00745]],
  [[-.014094,.000829,.016619],[.029,.0095,.0085]],
  [[-.001933,.038165,.011261],[.016768,.017831,.003643]],
  [[-.001694,-.051171,-.021131],[.0108,.008,.00325]]
];
for(const x of [-.05205,.048218])for(const y of [-.049305,.050963]){
  parts.push([[x,y,-.023881],[.012892,.012892,.006]]);
}

function radius(axes,size,v){
  return size[0]*Math.abs(dot(axes[0],v))+size[1]*Math.abs(dot(axes[1],v))+size[2]*Math.abs(dot(axes[2],v));
}

function overlaps(center,axes,plate){
  const offset=delta(plate.center,center);
  if(dot(offset,offset)>.21**2)return false;
  // 方向包围盒的 15 个分离轴。机体各零件方向相同，复用板的投影半径。
  const tests=[...plate.axes,...axes,...axes.flatMap(a=>plate.axes.map(b=>cross(a,b)))];
  const widths=tests.map(v=>radius(plate.axes,plate.half,v));
  return parts.some(([p,half])=>{
    const d=delta(plate.center,place(center,axes,p));
    return tests.every((v,i)=>Math.abs(dot(d,v))<=widths[i]+radius(axes,half,v)+1e-9);
  });
}

function nearby(row){
  return Math.abs(row.tx)>10.5&&Math.abs(row.ty)<1&&Math.abs(row.tz-1.07)<1||
    Math.abs(Math.abs(row.tx)-3.1)<1.5&&Math.abs(Math.abs(row.ty)-3.89414)<1.5&&Math.abs(row.tz-1.49)<1.5;
}

function blend(a,b,u){
  const row={};
  for(const k of ['t','tx','ty','tz'])row[k]=a[k]+(b[k]-a[k])*u;
  for(const k of ['tyaw','tpitch','troll']){
    const d=b[k]-a[k];
    row[k]=a[k]+Math.atan2(sin(d),cos(d))*u;
  }
  return row;
}

export function replayContacts(flight,rows){
  const motion=practiceMotion(flight);
  if(!motion||!['complete','failed'].includes(flight.state))return null;
  const events=[];
  let previous=null,active=new Set(),incomplete=false,samples=0;
  function sample(row){
    const center=[row.tx,row.ty,row.tz],axes=bodyAxes(row),current=new Set();
    for(const plate of plates(motion,row.t,'all')){
      if(!overlaps(center,axes,plate))continue;
      current.add(plate.label);
      if(!active.has(plate.label))events.push({t:row.t,label:plate.label});
    }
    active=current;
  }
  for(const row of rows){
    if(!validPose(row)){incomplete=true;previous=null;continue}
    samples++;
    const dt=previous?row.t-previous.t:0;
    if(dt<0||dt>.12){incomplete=true;previous=null}
    if(nearby(row)||previous&&nearby(previous)){
      // 短时间间隔内补采样，避免穿过薄板却漏计。缺帧超过 120 ms 时不跨缺口推断。
      if(previous&&dt>0){
        const travel=Math.hypot(row.tx-previous.tx,row.ty-previous.ty,row.tz-previous.tz);
        const steps=Math.min(64,Math.ceil((travel+.8*dt)/.006));
        for(let i=1;i<steps;i++)sample(blend(previous,row,i/steps));
      }
      sample(row);
    }else active.clear();
    previous=row;
  }
  return samples?{events,incomplete}:null;
}
