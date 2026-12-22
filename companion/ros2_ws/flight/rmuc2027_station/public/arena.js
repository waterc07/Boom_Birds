import {displacement} from './field_motion.js';
import * as T from '/assets/three.module.js';
import {legYaw,landing,obstacleCenter,movingPreview,activeSpline,homeFor} from './plan_map.js';
import { OrbitControls } from '/assets/OrbitControls.js';

const blue = 0x47f4e7, amber = 0xffb95f;
const bodyColors = {
  frame: 0x26dbe5, motor: 0x193245, metal: 0xc9f3ff, feet: 0x5aaac1,
  camera: 0x163142, cell: 0xffb452, pcb: 0x078591
};
// SDF 按材质分组。沿用阵营色，提高结构之间的亮度差。
const palette = [
  0x202d3a, 0x267efb, 0x35dfb1, 0x65dce7, 0x111b25, 0x357cfd, 0x40f9ac, 0x30475b,
  0x435362, 0x507af2, 0x4096ff, 0xce553b, 0x526579, 0x3a96ff, 0x465668, 0x61b7b9,
  0x6f8393, 0x556171, 0x56697d, 0xa5becd, 0x6d8595, 0xd9a343, 0x6b7e92, 0x857fce,
  0x71899c, 0xfb6665, 0xcda351, 0x95a0b2, 0xe34458, 0xa8bdcf, 0x56f9ad, 0xb1c4d9,
  0xdd4f78, 0xb37554, 0xfb654c, 0xa8b7c2, 0xb0becd, 0xbec9ce, 0xd3af82, 0xd0dcef,
  0xe0ecff, 0xd9b178, 0xff4259, 0xff4659, 0xfff6bc, 0xe5f2ff
];

async function resource(name, type) {
  const res = await fetch('/assets/' + name);
  if (!res.ok) throw new Error('无法读取 ' + name);
  return res[type]();
}

let geometry;
async function loadGeometry(){
  const res=await fetch('/assets/field-v2.json');
  if(res.status===404)return Promise.all([resource('arena.json','json'),resource('arena.bin','arrayBuffer')]);
  if(!res.ok)throw new Error('场地机构数据不可用');
  return Promise.all([res.json(),resource('field-v2.bin','arrayBuffer')]);
}

async function build(scene, body) {
  const [meta, data] = await (geometry??=loadGeometry());
  const drives=new Map();
  for(const [name,{origin,axis}] of Object.entries(meta.drives||{})){
    const group=new T.Group();
    group.name=name;
    group.position.fromArray(origin);
    scene.add(group);
    drives.set(name,{group,origin:group.position.clone(),axis:new T.Vector3(...axis)});
  }
  const loader = new T.TextureLoader();
  const images = ['dark.jpg','pale.jpg',...meta.plates.map(d=>d.image)];
  const maps = new Map(await Promise.all(images.map(async name=>{
    const texture = await loader.loadAsync('/assets/'+name);
    texture.colorSpace=T.SRGBColorSpace;
    texture.anisotropy=4;
    return [name,texture];
  })));
  for (const part of meta.chunks) {
    if(part.body && !body)continue;
    const short = new Int16Array(data,part.start,part.count);
    const pos = new Float32Array(short.length);
    for (let j=0;j<short.length;j++) pos[j]=short[j]*part.scale;
    const geo = new T.BufferGeometry();
    geo.setAttribute('position',new T.BufferAttribute(pos,3));
    if(part.indices)geo.setIndex(new T.BufferAttribute(new Uint16Array(data,part.start+part.count*2,part.indices),1));
    geo.computeVertexNormals();
    const n=Number(part.name.slice(7)), floor=part.name.startsWith('pvc_');
    const mat = {flatShading:true,side:T.DoubleSide,specular:0x142332,shininess:18};
    if (floor) {
      const uv=new Float32Array(pos.length/3*2);
      for(let i=0,j=0;i<pos.length;i+=3) {
        uv[j++]=pos[i]/32+.5;
        uv[j++]=pos[i+1]/16+.5;
      }
      geo.setAttribute('uv',new T.BufferAttribute(uv,2));
      mat.map=maps.get(part.name.slice(4)+'.jpg');
      mat.color=0x9aafc4;
    } else {
      mat.color=part.body?bodyColors[part.name]:palette[n];
      if(part.body || [1,2,5,6,10,13,25,28,42,43].includes(n)){
        mat.emissive=mat.color;
        mat.emissiveIntensity=part.body ? .35 : .28;
      }
    }
    const mesh=new T.Mesh(geo,new T.MeshPhongMaterial(mat));
    mesh.name=part.name;
    // 缓存的阴影只包含固定件，机构运动时不在地面留下零位轮廓。
    mesh.castShadow=!part.body&&!floor&&!part.drive;
    mesh.receiveShadow=!part.body;
    (part.body?body:part.drive?drives.get(part.drive).group:scene).add(mesh);
  }
  const pads=new T.Group();
  scene.userData.pads=pads;
  scene.add(pads);
  for (const [i,plate] of meta.plates.entries()){
    const [x,y,z,,,yaw]=plate.pose,[w,h,d]=plate.size;
    const base=new T.Mesh(new T.BoxGeometry(w,h,d),new T.MeshPhongMaterial({color:0x587087}));
    base.position.set(x,y,z);base.rotation.z=yaw;
    const ink = new T.Mesh(new T.PlaneGeometry(w,h),new T.MeshBasicMaterial({map:maps.get(plate.image)}));
    ink.position.z=d/2+.0004;
    const outline=new T.LineSegments(new T.EdgesGeometry(base.geometry),
      new T.LineBasicMaterial({color:i===0?blue:0x809cb9}));
    base.add(ink,outline);pads.add(base);
  }
  return drives;
}

// 用屏幕像素设轨迹宽度。回放游标改变时只更新 drawRange。
function trail(scene, kind='truth') {
  const estimate=kind==='estimate',ego=kind==='ego',bypass=ego||kind==='bypass';
  const material = new T.ShaderMaterial({
    side:T.DoubleSide,transparent:true,depthWrite:false,depthTest:!bypass,forceSinglePass:true,
    uniforms:{
      viewport:{value:new T.Vector2(1,1)},width:{value:bypass?4.4:estimate?2.4:4},
      period:{value:0},
      tint:{value:new T.Color(ego?0xbee765:bypass?0xff8e35:estimate?amber:blue)}
    },
    vertexShader:`
      attribute vec3 other;
      attribute float side;
      attribute float meters;
      varying float lengthM;
      uniform vec2 viewport;
      uniform float width;
      void main(){
        lengthM=meters;
        vec4 a=projectionMatrix*modelViewMatrix*vec4(position,1.);
        vec4 b=projectionMatrix*modelViewMatrix*vec4(other,1.);
        vec2 d=(b.xy/max(b.w,.001)-a.xy/max(a.w,.001))*viewport;
        vec2 v=vec2(-d.y,d.x)/max(length(d),.0001);
        a.xy+=v*side*width*a.w/viewport;
        gl_Position=a;
      }`,
    fragmentShader:`
      uniform vec3 tint;
      varying float lengthM;
      uniform float period;
      void main(){
        if(period>0. && fract(lengthM/period)>.6) discard;
        gl_FragColor=vec4(tint,1.);
        #include <colorspace_fragment>
      }`
  });
  const line=new T.Mesh(new T.BufferGeometry(),material);
  line.frustumCulled=false;
  line.renderOrder=bypass?5:estimate?4:3;
  scene.add(line);
  let source, count=0, capacity=0, total=0, stop=Infinity, limit=Infinity;
  const names=ego?[0,1,2]:estimate?['x','y','z']:['tx','ty','tz'];
  function update(rows,i,contact) {
    line.visible=rows.length>1;
    if(!line.visible)return;
    if(source!==rows || rows.length<count || (estimate && stop!==contact)){
      count=0;source=rows;stop=contact;limit=Infinity;
    }
    if (capacity<rows.length) {
      capacity=Math.max(bypass?8:2048,2*rows.length);
      line.geometry.dispose();line.geometry=new T.BufferGeometry();
      for(const key of ['position','other','side','meters']){
        const k=key==='side'||key==='meters'?1:3;
        line.geometry.setAttribute(key,new T.BufferAttribute(new Float32Array(6*capacity*k),k)
          .setUsage(T.DynamicDrawUsage));
      }
      count=0;
    }
    if (count<rows.length){
      const {position,other,side,meters}=line.geometry.attributes;
      if(count===0) {
        total=0;
        position.array.fill(0);
        other.array.fill(0);
      }
      const [x,y,z]=names;
      for(let j=Math.max(1,count);j<rows.length;j++){
        const a=rows[j-1],b=rows[j];
        if(estimate&&Number.isFinite(stop)&&b.t>stop){
          limit=Math.min(limit,j-1);break;
        }
        if(!names.every(key=>Number.isFinite(a[key])&&Number.isFinite(b[key])))continue;
        const length=Math.hypot(a[x]-b[x],a[y]-b[y],a[z]-b[z]);
        for(let k=0;k<6;k++){
          const reverse=k===2||k===4||k===5;
          const p=reverse?b:a,q=reverse?a:b,m=(j-1)*6+k;
          position.setXYZ(m,p[x],p[y],p[z]);
          other.setXYZ(m,q[x],q[y],q[z]);
          meters.setX(m,total+(reverse?length:0));
          side.setX(m,[-1,1,1,1,1,-1][k]);
        }
        total+=length;
      }
      for(const attr of [position,other,side,meters])attr.needsUpdate=true;
      count=rows.length;
    }
    line.geometry.setDrawRange(0,6*Math.max(0,Math.min(i,rows.length-1,limit)));
  }
  return {update,dash:unit=>material.uniforms.period.value=bypass?unit*16:estimate?unit*14:0,resize:(w,h)=>material.uniforms.viewport.value.set(w,h)};
}

function locator() {
  const canvas=document.createElement('canvas');
  canvas.width=canvas.height=256;
  const c=canvas.getContext('2d');
  c.translate(128,128);
  const glow=c.createRadialGradient(0,0,18,0,0,117);
  glow.addColorStop(0,'#08cdf445');glow.addColorStop(1,'#09eefa00');
  c.fillStyle=glow;c.fillRect(-128,-128,256,256);
  for(let i=0;i<4;i++){
    c.rotate(Math.PI/2);c.beginPath();c.arc(0,0,77,.18,Math.PI/2-.18);
    c.strokeStyle='#022133cc';c.lineWidth=13;c.stroke();
    c.strokeStyle='#6cf5ff';c.lineWidth=7;c.stroke();
  }
  c.beginPath();c.moveTo(111,0);c.lineTo(78,15);c.lineTo(78,-15);c.closePath();
  c.fillStyle='#b4ffff';c.fill();c.lineWidth=3;c.strokeStyle='#073747';c.stroke();
  const map=new T.CanvasTexture(canvas);
  map.colorSpace=T.SRGBColorSpace;
  const mark=new T.Sprite(new T.SpriteMaterial({map,transparent:true,depthWrite:false,depthTest:false}));
  mark.renderOrder=7;
  return mark;
}

// 一次离屏正交投影，编辑时只需在 2D 画布上平移、缩放。
export async function fieldImage(team){
  const canvas=document.createElement('canvas');
  const context=canvas.getContext('webgl2',{antialias:true});
  if(!context)throw new Error('需要 WebGL 2');
  const renderer=new T.WebGLRenderer({canvas,context,antialias:true});
  const scene=new T.Scene();
  try{
    const camera=new T.OrthographicCamera(-14,14,8,-8,.1,30);
    camera.position.set(0,0,16);
    renderer.setSize(3360,1920,false);
    scene.background=new T.Color(0x0b141d);
    const light=new T.DirectionalLight(0xf5fafb,2.4);
    light.position.set(6,-5,10);
    scene.add(light,new T.HemisphereLight(0xe1efff,0x544963,1.1));
    await build(scene,null);
    if(team==='red')scene.userData.pads.rotation.z=Math.PI;
    renderer.render(scene,camera);
    const image=document.createElement('canvas');
    image.width=canvas.width;image.height=canvas.height;
    image.getContext('2d').drawImage(canvas,0,0);
    return image;
  }finally{
    scene.traverse(obj=>{
      obj.geometry?.dispose();obj.material?.map?.dispose();obj.material?.dispose();
    });
    renderer.dispose();renderer.forceContextLoss();
  }
}

function plannedRoute(scene,origin,paint){
  const group=new T.Group();
  scene.add(group);
  function line(points,stroke,opacity){
    const geometry=new T.BufferGeometry().setFromPoints(points);
    const material=new T.LineDashedMaterial({color:stroke,transparent:true,opacity,
      depthTest:false,depthWrite:false,dashSize:.105,gapSize:.045});
    const path=new T.Line(geometry,material);
    path.computeLineDistances();path.renderOrder=1;
    group.add(path);
  }
  function label(point,name,selected,terminal=false,yaw=null,stop=null,compact=false){
    const canvas=document.createElement('canvas');
    canvas.width=canvas.height=320;
    const c=canvas.getContext('2d');
    const ink=selected?'#ffd181':'#a4eaff';
    const map=new T.CanvasTexture(canvas);
    map.colorSpace=T.SRGBColorSpace;
    const sprite=new T.Sprite(new T.SpriteMaterial({map,transparent:true,depthTest:false,depthWrite:false}));
    sprite.position.copy(point);
    sprite.renderOrder=selected?6:5;
    const rad=yaw*Math.PI/180;
    const tip=point.clone().add(new T.Vector3(Math.cos(rad),Math.sin(rad),0).multiplyScalar(.10));
    let last;
    // 机头是水平 ENU 方向，先按相机投影，再固定屏幕上的箭头长度。
    sprite.userData.paintHeading=camera=>{
      const a=point.clone().project(camera),b=tip.clone().project(camera);
      const angle=yaw===null?0:Math.atan2(a.y-b.y,(b.x-a.x)*camera.aspect);
      if(last!==undefined&&Math.abs(last-angle)<.002)return;
      last=angle;
      const above=compact&&yaw===null?false:Math.sin(angle)>-.30;
      const box=Number.isFinite(stop)?103:68,y=above?112-box:208;
      c.clearRect(0,0,320,320);
      c.fillStyle=selected?'#452c0d':'#0c2434';
      c.strokeStyle=ink;c.lineWidth=4;
      const size=compact?(yaw===null?118:76):306;
      c.beginPath();c.roundRect(160-size/2,y,size,box,25);c.fill();c.stroke();
      c.fillStyle=ink;c.font='bold 34px sans-serif';c.textAlign='center';
      const text=compact&&yaw!==null?name[0]:yaw===null?name:name+' 飞 '+yaw+'°';
      c.fillText(text,160,y+46,286);
      if(Number.isFinite(stop)){
        c.fillStyle='#ffcb70';c.font='bold 31px sans-serif';
        c.fillText('停稳 '+stop+'°',160,y+85,286);c.fillStyle=ink;
      }
      c.beginPath();c.moveTo(160,above?y+box:y);c.lineTo(160,160);c.stroke();
      c.beginPath();c.arc(160,160,10,0,2*Math.PI);c.fill();
      if(terminal){
        c.beginPath();c.arc(160,160,16,0,Math.PI*2);c.lineWidth=2;c.stroke();
      }
      if(yaw!==null){
        c.save();c.translate(160,160);c.rotate(angle);
        c.beginPath();c.moveTo(15,-5);c.lineTo(67,-5);c.lineTo(60,-22);
        c.lineTo(100,0);c.lineTo(60,22);c.lineTo(67,5);c.lineTo(15,5);
        c.closePath();c.lineJoin='round';c.strokeStyle='#081a27';c.lineWidth=7;c.stroke();
        c.fillStyle=ink;c.fill();c.restore();
      }
      map.needsUpdate=true;
    };
    group.add(sprite);
  }
  let previous;
  function route(points,selected=-1,obstacle=false,moving=0,team){
    points=points??[];
    const key=JSON.stringify([selected,obstacle,moving,team,...points.map(p=>[p.x,p.y,p.h,p.yaw])]);
    if(key===previous)return;
    previous=key;
    for(const item of group.children){
      if(!item.isSprite)item.geometry.dispose();
      item.material.map?.dispose();item.material.dispose();
    }
    group.clear();
    if(points.length){
      const path=[origin,origin.clone().add(new T.Vector3(0,0,points[0].h))];
      label(origin,team==='red'?'红 P01':'蓝 P01',false,false,null,null,!!moving);
      points.forEach(({x,y,h,yaw},i)=>{
        const vertex=new T.Vector3(x,y,origin.z+h);
        path.push(vertex);
        line([vertex,new T.Vector3(x,y,origin.z)],i===selected?amber:blue,.48);
        label(vertex,(i+1)+' · '+h.toFixed(2)+'m',i===selected,i===points.length-1,
              legYaw(points,i,team),landing(points,i,team)?homeFor(team).yaw:yaw,!!moving);
      });
      if(moving)path.push(path[1],origin);
      line(path,0xb8e8ff,.94);
      if(obstacle){
        const p=obstacleCenter(points,team);
        const obstacleBox=new T.BoxGeometry(.38,.38,.90);
        const body=new T.Mesh(obstacleBox,new T.MeshBasicMaterial({color:0xff792c,transparent:true,opacity:.68,depthWrite:false}));
        const rim=new T.LineSegments(new T.EdgesGeometry(obstacleBox),new T.LineBasicMaterial({color:0xffbe82}));
        body.position.set(p.x,p.y,origin.z+p.h);rim.position.copy(body.position);
        group.add(body,rim);
      }
    }
    paint();
  }
  function resize(camera,height){
    const half=2*Math.tan(camera.fov*Math.PI/360)/height;
    for(const mark of group.children)if(mark.isSprite){
      const scale=Math.abs(mark.position.clone().applyMatrix4(camera.matrixWorldInverse).z)*half;
      mark.scale.set(107*scale,107*scale,1);
      mark.userData.paintHeading(camera);
    }
  }
  return {route,resize};
}

export function createArena(container){
  const canvas=document.createElement('canvas');
  const context=canvas.getContext('webgl2',{antialias:true,alpha:false,powerPreference:'high-performance'});
  if(!context)throw new Error('需要 WebGL 2');
  const renderer=new T.WebGLRenderer({canvas,context,antialias:true});
  renderer.setPixelRatio(Math.min(1.7,devicePixelRatio||1));
  renderer.shadowMap.enabled=true;
  renderer.shadowMap.type=T.PCFSoftShadowMap;
  renderer.shadowMap.autoUpdate=false;
  canvas.style.cssText='display:block;width:100%;height:100%;touch-action:none;cursor:grab';
  canvas.setAttribute('aria-label','27UC 三维场地，拖动旋转，滚轮或双指缩放，右键拖动平移');
  container.replaceChildren(canvas);
  const scene=new T.Scene();
  scene.background=new T.Color(0x0b141d);
  scene.fog=new T.Fog(0x0b141d,10,24);
  const camera=new T.PerspectiveCamera(40,1,.025,150);
  camera.up.set(0,0,1);
  const controls=new OrbitControls(camera,canvas);
  controls.maxPolarAngle=Math.PI*.485;
  controls.minDistance=.30;
  controls.maxDistance=90;
  controls.zoomSpeed=1.1;
  controls.screenSpacePanning=true;
  const key=new T.DirectionalLight(0xf5fafb,2.3);
  key.position.set(5,-5,12);
  key.castShadow=true;
  key.shadow.mapSize.set(2048,2048);
  Object.assign(key.shadow.camera,{left:-10,right:10,bottom:-10,top:10,near:.25,far:38});
  key.shadow.bias=-.00045;
  key.shadow.normalBias=.008;
  key.shadow.camera.updateProjectionMatrix();
  const edge=new T.DirectionalLight(0x7dcafa,1.1);
  edge.position.set(-5,4,5);
  scene.add(key,edge,new T.HemisphereLight(0xe1efff,0x34445b,1.05));
  const body=new T.Group(),mark=locator();
  const estimate=new T.Mesh(new T.SphereGeometry(.024,12,8),new T.MeshBasicMaterial({color:amber}));
  const overlays=new T.Group();
  scene.add(body,overlays);overlays.add(mark,estimate);
  const trails=[trail(overlays),trail(overlays,'estimate')];
  const origin = new T.Vector3(.89802566,1.02530488,1.84188144);
  body.position.copy(origin);body.rotation.z=3*Math.PI/4;
  estimate.visible=false;
  let active='iso',width=0,height=0,raf=0,loaded=false,disposed=false,manual=false;
  const plan=plannedRoute(overlays,origin,paint);
  const detour=trail(overlays,'bypass'),rings=[];
  const spline=trail(overlays,'ego'),movers=[];
  function drawEgo(row){
    const path=activeSpline(row),boxes=row?.movers||[];
    spline.update(path,path.length-1);
    while(movers.length<boxes.length){
      const geometry=new T.BoxGeometry();
      const box=new T.Mesh(geometry,new T.MeshBasicMaterial({
        color:0xf13268,transparent:true,opacity:.67,depthWrite:false}));
      const edge=new T.LineSegments(new T.EdgesGeometry(geometry),
        new T.LineBasicMaterial({color:0xffabc4,transparent:true,depthWrite:false}));
      edge.renderOrder=2;
      box.add(edge);scene.add(box);movers.push(box);
    }
    movers.forEach((box,i)=>{
      const data=boxes[i];
      box.visible=!!data&&data.length===6&&data.every(Number.isFinite);
      if(!box.visible)return;
      box.position.fromArray(data);
      box.scale.fromArray(data,3);
    });
  }
  function drawDetour(row,targets){
    const path=targets.length?[row,...targets.map(([tx,ty])=>({tx,ty,tz:row.tz}))]:[];
    detour.update(path,path.length-1);
    while(rings.length<targets.length){
      const ring=new T.Mesh(new T.RingGeometry(.082,.124,36),new T.MeshBasicMaterial({
        color:0xff8e35,side:T.DoubleSide,transparent:true,depthTest:false,depthWrite:false}));
      ring.renderOrder=6;rings.push(ring);overlays.add(ring);
    }
    rings.forEach((ring,i)=>{
      ring.visible=!!targets[i];
      if(ring.visible)ring.position.set(...targets[i],row.tz);
    });
  }
  let layoutKey='',limits=[],movingScene=false;
  function route(points=[],selected=-1,obstacle=false,moving=0,crossing,manual=false,team='blue'){
    const home=homeFor(team);
    origin.set(home.x,home.y,origin.z);
    if(scene.userData.pads)scene.userData.pads.rotation.z=team==='red'?Math.PI:0;
    plan.route(points,selected,obstacle,manual?0:moving,team);
    const key=JSON.stringify([moving,crossing,team,...points.map(p=>[p.x,p.y,p.h])]);
    if(key===layoutKey)return;
    layoutKey=key;movingScene=!!moving;
    limits=points.length?[origin,...points.map(p=>new T.Vector3(p.x,p.y,p.h+origin.z))]:[];
    for(const m of movingPreview(moving,crossing))for(const d of [-1,1])
      limits.push(new T.Vector3(m.x+d*m.dx,m.y+d*m.dy,m.z??2.43));
    if(active==='iso'||active==='top')view(active);
  }
  function draw(){
    raf=0;
    if(!loaded||disposed||!width||!height)return;
    const distance=camera.position.distanceTo(controls.target);
    scene.fog.near=distance+2.0;scene.fog.far=distance+(distance>17?34:11);
    const unit=camera.position.distanceTo(body.position)*2*Math.tan(camera.fov*Math.PI/360)/height;
    camera.updateMatrixWorld();
    plan.resize(camera,height);
    const tail=body.position.clone().project(camera);
    const nose=new T.Vector3(.09,0,0).applyQuaternion(body.quaternion)
      .add(body.position).project(camera);
    mark.material.rotation=Math.atan2((nose.y-tail.y)*height,(nose.x-tail.x)*width);
    for(const t of trails)t.dash(unit);
    detour.dash(unit);
    rings.forEach((ring,i)=>ring.scale.setScalar(Math.max(1,unit*(i?45:62))));
    mark.position.copy(body.position);
    mark.scale.setScalar(Math.max(.36,unit*61));
    mark.material.opacity=Math.min(1,unit*212);
    estimate.scale.setScalar(Math.min(1.8,Math.max(.38,unit*125)));
    renderer.render(scene,camera);
  }
  function paint(){if(!raf&&!disposed)raf=requestAnimationFrame(draw)}
  let drives=new Map();
  function setTime(config,t){
    for(const [name,{group,origin,axis}] of drives){
      const value=displacement(name,config,t);
      if(name.startsWith('dart_'))group.position.copy(origin).addScaledVector(axis,value);
      else group.quaternion.setFromAxisAngle(axis,value);
    }
  }
  function view(mode){
    active=mode;
    const mechanism=drives.get(mode);
    overlays.visible=!mechanism;
    manual=false;
    const target=controls.target;
    const narrow=Math.max(1,1.23/camera.aspect);
    const offset=new T.Vector3();
    camera.fov=40;
    if(mechanism){
      target.copy(mechanism.origin);
      const side=mode.endsWith('red')?-1:1;
      if(mode==='energy')offset.set(2.68,-2.58,1.13);
      else if(mode.startsWith('dart_'))offset.set(-1.87*side,.46*side,.45);
      else offset.set(-.99*side,-1.32*side,.71);
      offset.multiplyScalar(Math.max(1,1/camera.aspect));
    }else if(mode==='follow'){
      target.copy(body.position);
      offset.set(.67,-.56,.69).multiplyScalar(Math.max(1,.78/camera.aspect));
    }else if(mode==='field'){
      target.set(0,0,.58);
      offset.set(0,-.49,.872).multiplyScalar(Math.max(25,43/camera.aspect)+4);
    }else if(mode==='top'){
      target.set(.60,2.54,1.75);
      offset.set(0,-.001,7.5*narrow);
    }else{
      target.set(.56,2.48,1.58);
      if(movingScene)offset.set(-1.75,-5.2,6.8);
      else offset.set(2.34,-5.88,5.46);
      offset.multiplyScalar(narrow);
    }
    if(limits.length&&(mode==='iso'||mode==='top')){
      new T.Box3().setFromPoints(limits).getCenter(target);
      const toward=offset.normalize();
      const right=new T.Vector3().crossVectors(camera.up,toward).normalize();
      const up=new T.Vector3().crossVectors(toward,right);
      const span=Math.tan(camera.fov*Math.PI/360);
      let radius=5.1;
      for(const point of limits){
        const d=point.clone().sub(target);
        const vertical=movingScene&&width>640 ? .74 : .60;
        const projected=Math.max(Math.abs(d.dot(right))/(camera.aspect*.77),Math.abs(d.dot(up))/vertical);
        radius=Math.max(radius,(projected+(movingScene ? .40 : .6))/span+d.dot(toward));
      }
      offset.multiplyScalar(radius);
    }
    camera.position.copy(target).add(offset);
    camera.updateProjectionMatrix();
    controls.update();paint();
  }
  function resize(){
    width=container.clientWidth;
    height=container.clientHeight;
    if(!width||!height)return;
    renderer.setSize(width,height,false);
    camera.aspect=width/height;
    camera.updateProjectionMatrix();
    for(const t of trails)t.resize(width,height);
    detour.resize(width,height);spline.resize(width,height);
    if(!manual)view(active);
    paint();
  }
  function update(rows,i,contact,targets=[],motion){
    const row=rows[i];
    setTime(motion,row?.t);
    drawDetour(row,targets);drawEgo(row);
    if(row&&[row.tx,row.ty,row.tz].every(Number.isFinite)){
      const next=new T.Vector3(row.tx,row.ty,row.tz);
      if(active==='follow'){
        const step=next.clone().sub(body.position);
        camera.position.add(step);
        controls.target.add(step);
      }
      body.position.copy(next);
      body.rotation.set(row.troll||0,row.tpitch||0,row.tyaw||0,'ZYX');
      estimate.visible=(!Number.isFinite(contact)||row.t<=contact)&&[row.x,row.y,row.z].every(Number.isFinite);
      if(estimate.visible)estimate.position.set(row.x,row.y,row.z);
    }else{
      if(active==='follow'){camera.position.add(origin).sub(body.position);controls.target.copy(origin)}
      body.position.copy(origin);body.rotation.set(0,0,origin.x<0?-Math.PI/4:3*Math.PI/4,'ZYX');
      estimate.visible=false;
    }
    for(const t of trails)t.update(rows,i,contact);
    paint();
  }
  controls.addEventListener('change',paint);
  controls.addEventListener('start',()=>{manual=true;canvas.style.cursor='grabbing'});
  controls.addEventListener('end',()=>canvas.style.cursor='grab');
  const observer=new ResizeObserver(resize);
  observer.observe(container);resize();
  const ready=build(scene,body).then(result=>{
    drives=result;
    scene.userData.pads.rotation.z=origin.x<0?Math.PI:0;
    loaded=true;
    renderer.shadowMap.needsUpdate=true;
    paint();
    return drives.size;
  });
  function dispose(){
    disposed=true;observer.disconnect();cancelAnimationFrame(raf);controls.dispose();
    scene.traverse(obj=>{
      obj.geometry?.dispose();obj.material?.map?.dispose();obj.material?.dispose();
    });
    renderer.dispose();canvas.remove();
  }
  return {update,view,resize,ready,dispose,route};
}
