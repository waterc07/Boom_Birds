"""非接触场景观测。使用本地模块和内存中的界面控件，不连接仿真服务。"""
from pathlib import Path
import shutil
import subprocess

import pytest

PUBLIC = Path(__file__).resolve().parents[1]/'rmuc2027_station/public'


@pytest.fixture(scope='module')
def run(tmp_path_factory):
    node = shutil.which('node')
    if not node:
        pytest.skip('web mission checks require Node.js')
    path = tmp_path_factory.mktemp('observe-ui')
    (path/'package.json').write_text('{"type":"module"}')
    for name in ('planning.js','observe.js','sensors.js','crossing.js','plan_map.js','field_motion.js','abort.js'):
        shutil.copyfile(PUBLIC/name,path/name)
    (path/'arena.js').write_text('export const fieldImage=()=>null;')
    (path/'armor.js').write_text('export const createArmorPractice=()=>({});')
    # 使用真实列表与回放事件处理，跳过启动服务请求和渲染循环。
    app = (PUBLIC/'app.js').read_text().split('scene();init();requestAnimationFrame(step);')[0]
    (path/'app.js').write_text(app+"""
export function historyFor(runs){items=runs;updateHistory()}
export function stampsFor(run){flight=run;rows=run.rows;events();return stamps}
""")
    js = """
import assert from 'node:assert/strict';
import {planner} from './planning.js';
import {fixedRoute,startRequest,observationState} from './observe.js';
const route=kind=>({radar_board:true,name:'巡检',observe:kind,observe_side:'red',fault:0,gap:2.2,
    points:[{x:1,y:2,h:.5,speed:1,hold:.9,yaw:0}]});
const items=new Map();
function element(dataset={}){
  return {style:{},complete:true,naturalWidth:640,classList:{toggle(){},remove(){}},dataset,clientWidth:550,clientHeight:400,
    setAttribute(n,v){this[n]=v},getAttribute(n){return this[n]},addEventListener(){},
    removeAttribute(n){delete this[n]},showModal(){this.open=true},close(){this.open=false},
    querySelectorAll(){return this.children},querySelector(){return {click(){}}},
    setPointerCapture(){},getBoundingClientRect(){return {left:0,top:0,width:550,height:400}},
    getContext(){return {setTransform(){}}},children:[],options:[],
    append(...nodes){this.children.push(...nodes)},add(opt){this.options.push(opt)},
    replaceChildren(...nodes){this.children=nodes;this.options=[...nodes]}};
}
function get(id){
  if(!items.has(id))items.set(id,element());
  return items.get(id);
}
globalThis.location={search:''};
globalThis.document={getElementById:get,createElement:()=>element(),querySelectorAll:()=>[],addEventListener(){}};
globalThis.window={devicePixelRatio:1,addEventListener(){}};
globalThis.Option=class{constructor(label,value){this.text=label;this.value=value}};
globalThis.ResizeObserver=class{observe(){}};
globalThis.requestAnimationFrame=()=>1;
globalThis.localStorage={getItem(){return null},setItem(){throw Error('cannot write storage')}};
const [manual,post,base]=get('taskKind').children=['','outpost','base'].map(observe=>element({observe}));
const sent=[],checks=[];
let handler=async p=>({mission:p.observe?route(p.observe):p});
const edit=planner({
    check:p=>{checks.push(p);return handler(p)},
    start:(m,len)=>sent.push({m:startRequest(m),len}),
    current:()=>null,canStart:()=>true});
const click=name=>get(name).onclick();
"""
    return lambda test: subprocess.run([node,'--input-type=module'],input=js+test,cwd=path,check=True,text=True)


def test_draft_unchanged_and_map_read_only(run):
    run("""
const draft={radar_board:true,name:'手动草稿',points:[{x:2,y:2,h:.58,speed:1,hold:.2}],fault:0,gap:2.2};
await edit.open(draft);
await click('addPoint');
await post.onclick();
assert.deepEqual(checks,[{observe:'outpost',radar_board:true}]);
assert.equal(get('inspectionPath').children.length,3);
assert.match(get('inspectionLabel').textContent,/红方前哨站/);
assert.match(get('inspectionPath').children[0].children[1].textContent,/蓝方起飞/);
assert.match(get('inspectionPath').children[1].children[1].textContent,/红方前哨站/);
const canvas=get('planMap').children[0];
assert.match(canvas['aria-label'],/只读/);
const e={pointerId:1,button:0,clientX:16,clientY:18,type:'pointerup'};
canvas.onpointerdown(e);canvas.onpointerup(e);
await click('runPlan');
assert.deepEqual(sent[0].m,{observe:'outpost',radar_board:true});
assert.equal(sent[0].len,2*Math.hypot(1-.8980256616,2-1.0253048822));
await base.onclick();await click('runPlan');
assert.deepEqual(sent[1].m,{observe:'base',radar_board:true});
await click('restoreDraft');
assert.equal(get('planName').value,draft.name);
assert.equal(get('pointList').children.length,2);
assert.equal(manual['aria-pressed'],'true');
await click('undoEdit');await click('runPlan');
assert.deepEqual(sent[2].m,draft);
""")


def test_cancel_and_stale_checks(run):
    run("""
let release;
handler=()=>new Promise(resolve=>{release=resolve});
const slow=base.onclick();
handler=async()=>({mission:route('outpost')});
await post.onclick();
release({mission:route('base')});await slow;
await click('runPlan');
assert.deepEqual(sent[0].m,{observe:'outpost',radar_board:true});
handler=()=>new Promise(resolve=>{release=resolve});
const pending=click('runPlan');
edit.close();
release({mission:route('outpost')});await pending;
assert.equal(sent.length,1);
assert.equal(get('inspection').hidden,true);
""")


def test_invalid_template_and_route_change(run):
    run("""
assert.throws(()=>startRequest({observe:'other'}));
assert.throws(()=>fixedRoute('base',{mission:{...route('base'),moving:1}}));
handler=async()=>({mission:route('outpost')});
await base.onclick();
assert.equal(get('runPlan').disabled,true);
assert.equal(get('checkPlan').disabled,false);
handler=async()=>({mission:route('base')});
await click('checkPlan');
assert.equal(get('runPlan').disabled,false);
const changed=route('base');changed.points[0].hold=1.2;
handler=async()=>({mission:changed});
await click('runPlan');assert.equal(sent.length,0);
assert.match(get('feedback').textContent,/已更新/);
await click('runPlan');assert.deepEqual(sent[0].m,{observe:'base',radar_board:true});
""")


def test_old_survey_cannot_start_or_count_as_red(run):
    run("""
const mission=route('base');
delete mission.observe_side;
assert.throws(()=>startRequest(mission),/重新选择/);
assert.throws(()=>fixedRoute('base',{mission}));
assert.throws(()=>fixedRoute('base',{mission:{...mission,observe_side:'blue'}}));
await edit.open(mission);
assert.equal(get('runPlan').disabled,true);
assert.equal(get('checkPlan').disabled,true);
assert.match(get('feedback').textContent,/重新选择红方/);
await click('runPlan');
await click('checkPlan');
assert.deepEqual(checks,[]);assert.deepEqual(sent,[]);
const src='/api/image/demo/',photo=src+'plates_0015.jpg';
const result=observationState({id:'demo',mission,summary:{observation_ok:1,
    observation_frame:15,observation_total:20,observation_frames:20,observation_wall30:1},
    images:{front:[[15,src+'front_0015.jpg']],plates:[[15,photo,['base']]]}},false);
assert.equal(result.evidence,photo);
assert.equal(result.passed,false);
assert.match(result.label,/旧版未区分阵营/);
assert.doesNotMatch(result.label,/红方基地|观测通过|30 s 内通过/);
await base.onclick();
assert.match(get('inspectionLabel').textContent,/红方基地/);
assert.equal(get('runPlan').disabled,false);
assert.deepEqual(checks,[{observe:'base',radar_board:true}]);
""")

def test_live_and_recorded_outcomes(run):
    run(r"""
const flight={id:'demo',mission:route('base'),state:'running',
    summary:{observation_ok:1,observation_total:7,observation_frames:5,
             observation_frame:15,observation_stamp:11.2,observation_wall30:0},
    images:{front:[[15,'/api/image/demo/front.jpg']]}};
assert.match(observationState(flight,true,'out',false).label,/采集/);
assert.match(observationState(flight,true,'home',true).label,/回库后判读/);
assert.equal(observationState(flight,true,'home',true).evidence,null);
const done=observationState(flight,false);
assert.equal(done.passed,true);assert.equal(done.evidence,'/api/image/demo/front.jpg');
assert.match(done.label,/飞后整景/);
assert.match(done.label,/5 \/ 7 帧/);assert.match(done.label,/未达标/);
flight.score={observation_ok:0,observation_frames:0,observation_frame:22,
    observation_note:'insufficient_frames',observation_return_ok:1};
const failed=observationState(flight,false);
assert.equal(failed.passed,false);assert.equal(failed.evidence,null);
assert.match(failed.label,/观测未通过/);
assert.match(failed.label,/采集帧不足/);assert.match(failed.label,/已回库上锁/);
assert.equal(observationState({mission:{points:[]}},false),null);
""")


def test_live_plate_status_and_evidence(run):
    run(r"""
const src='/api/image/demo/',photo=src+'plates_0015.jpg';
const flight={id:'demo',mission:route('base'),state:'running',
    summary:{observation_mode:'live',observation_ok:1,observation_total:7,
             observation_frames:5,observation_frame:15,observation_stamp:11.2},
    images:{front:[[15,src+'front_0015.jpg']],plates:[[15,photo,['base']]]}};
assert.match(observationState(flight,true,'out',false).label,/基地装甲板.*实时识别/);
assert.match(observationState(flight,true,'home',true).label,/自动回库/);
assert.equal(observationState(flight,true,'home',true).evidence,null);
const result=observationState(flight,false);
assert.equal(result.evidence,photo);assert.equal(result.passed,true);
assert.match(result.label,/红方基地装甲板/);
assert.match(result.label,/飞行中识别.*检出 5 \/ 7 帧/);
for(const wrong of [[14,photo,[]],[15,src+'plates_0020.jpg',[]],[15,photo,['other']],
                    [15,photo.replace('demo','other'),[]],[15,photo]]){
  flight.images.plates=[wrong];
  assert.equal(observationState(flight,false).evidence,null);
}
delete flight.images.plates;
assert.equal(observationState(flight,false).evidence,null);
""")


def test_combined_sensor_decode_order_and_zoom(run):
    run("""
const {createSensors}=await import('./sensors.js');
const overlay=element({layer:'detect'}),raw=element({layer:'raw'}),flow=element({layer:'flow'});
get('frontMode').children=[overlay,raw];
get('downMode').children=[element({layer:'detect'}),flow,element({layer:'raw'})];
const requests=[],drawn=[],boxes=[],dots=[];
globalThis.Image=class {
  naturalWidth=640;naturalHeight=480;
  decode(){requests.push(this);return new Promise((ok,err)=>{this.ready=ok;this.fail=err})}
};
for(const id of ['front','down','tof','enlarged'])get(id).getContext=()=>({
  drawImage(img){drawn.push([id,img.src||img.dataset.frame])},
  strokeRect(...args){boxes.push(args)},fillRect(){},fillText(){},measureText(){return {width:55}},
  beginPath(){},lineTo(){},moveTo(){},arc(x,y){dots.push([x,y])},stroke(){},fill(){}
});
const sensors=createSensors();
const src='/api/image/demo/';
const frames=kind=>[15,20,25,30].map(n=>[n,src+kind+'_00'+n+(['vectors','flow'].includes(kind)?'.png':'.jpg')]);
const images={front:frames('front'),tracks:frames('tracks').map(a=>[...a,27]),
    plates:[[15,src+'plates_0015.jpg',['outpost'],[[65,146,23,20,'red']]]],
    tags:[[15,src+'tags_0015.jpg',{visible:2,used:1,pairs:[[10,12,22,29]]}]],
    flow:frames('flow'),vectors:frames('vectors')};
const rows=[{frame:10,t:1},{frame:15,t:1.2},{frame:20,t:1.4},{frame:25,t:1.6},{frame:30,t:1.8},{frame:42,t:2.3}];
const finish=async url=>{requests.findLast(r=>r.src===url).ready();await Promise.resolve()};
const front=get('front'),down=get('down');
sensors.draw(images,true,rows,0);
assert.equal(front.hidden,true);
sensors.draw(images,true,rows,1);
await finish(images.tracks[0][1]);await finish(images.tags[0][1]);
assert.equal(front.hidden,false);
assert.equal(get('armorOpen').hidden,true);
assert.deepEqual(boxes[0],[65,146,23,20]);
assert.deepEqual(dots,[[22,29]]);
assert.match(get('frontCount').textContent,/VIO 27 点.*前哨站/);
assert.match(get('downCount').textContent,/标签 2.*板内光流 1 点/);
await click('frontZoom');
assert.equal(get('enlarged').dataset.frame,'15');
assert.match(get('lensInfo').textContent,/前哨站/);
sensors.draw(images,true,rows,2);
assert.equal(front.hidden,false);
assert.equal(get('frontNo').textContent,'#15');
assert.equal(get('enlarged').dataset.frame,'15');
sensors.draw(images,true,rows,3);
await finish(images.tracks[2][1]);await finish(images.vectors[2][1]);
await finish(images.tracks[1][1]);await finish(images.vectors[1][1]);
assert.equal(front.dataset.frame,'25');assert.equal(down.dataset.frame,'25');
assert.equal(get('enlarged').dataset.frame,'25');
assert.equal(down.dataset.channel,'vectors');
assert.match(get('frontCount').textContent,/等待本帧识别/);
images.plates.push([25,src+'plates_0025.jpg',[],[]]);
sensors.draw(images,true,rows,3);
assert.match(get('frontCount').textContent,/未检出/);
assert.equal(boxes.length,2);
await raw.onclick();await finish(images.front[2][1]);
assert.equal(front.dataset.channel,'front');
await overlay.onclick();await finish(images.tracks[2][1]);
assert.equal(front.dataset.channel,'tracks');
sensors.draw(images,true,rows,4);
requests.findLast(r=>r.src===images.tracks[3][1]).fail();await Promise.resolve();await Promise.resolve();
assert.equal(front.hidden,false);
assert.equal(front.dataset.frame,'25');
assert.match(get('frontNo').textContent,/上帧/);
sensors.draw(images,true,rows,5);await finish(images.front[3][1]);
assert.match(get('frontCount').textContent,/过期/);
sensors.draw(images,false,rows,1);
sensors.reset();await finish(images.tracks[0][1]);
assert.equal(front.hidden,true);
assert.equal(get('lens').open,false);
sensors.draw({front:images.front,tracks:images.tracks},false,rows,1);
await finish(images.tracks[0][1]);
assert.equal(get('armorOpen').hidden,false);
assert.equal(front.dataset.channel,'tracks');
""")


def test_preview_exact_path(run):
    run("""
const {surveyPreview}=await import('./observe.js');
const home={x:0,y:0},points=route('base').points;
assert.deepEqual(surveyPreview(points,home,-2).pos,home);
assert.deepEqual(surveyPreview(points,home,1.25).pos,{x:.5,y:1});
assert.equal(surveyPreview(points,home,2.8).hold,true);
assert.equal(surveyPreview(points,home,2.8).pos,points[0]);
assert.equal(surveyPreview(points,home,4.65).returning,true);
assert.equal(surveyPreview(points,home,16).pos,home);
assert.equal(surveyPreview(points,home,16).done,true);
const multi=[{x:0,y:2,hold:0},...points];
const back=surveyPreview(multi,home,7.15).pos;
assert.ok(Math.abs(back.x-.5)<1e-10);assert.equal(back.y,2);
const last=surveyPreview(multi,home,9.65).pos;
assert.equal(last.x,0);assert.ok(Math.abs(last.y-1)<1e-10);
""")


def test_preview_local_only(run):
    run("""
await edit.open();await post.onclick();
const frames=new Map();let n=0;
globalThis.requestAnimationFrame=cb=>{frames.set(++n,cb);return n};
globalThis.cancelAnimationFrame=id=>frames.delete(id);
function tick(t){const cb=frames.get(n);frames.delete(n);cb(t)}
await click('previewSurvey');
tick(10);assert.equal(get('previewPhase').textContent,'去程');
tick(2810);assert.equal(get('previewPhase').textContent,'停留观测');
tick(4510);assert.equal(get('previewPhase').textContent,'原路返航');
tick(7010);assert.equal(get('previewPhase').textContent,'已回到 P01');
await click('previewSurvey');await click('cancelSurvey');
assert.equal(frames.size,0);
await click('previewSurvey');await click('previewSurvey');assert.equal(frames.size,1);
await manual.onclick();assert.equal(frames.size,0);
assert.equal(get('previewPhase').textContent,'');
assert.deepEqual(checks,[{observe:'outpost',radar_board:true}]);assert.deepEqual(sent,[]);
""")


def test_near_range_and_spatial_match_are_required(run):
    run(r"""
const score={observation_ok:1,observation_frames:20,observation_total:20,hold5_ok:1,
    range_ok:1,range_valid:550,range_samples:550,box50_ok:1,box50_frames:17,
    survey_gap_s:.50,survey_gap_ok:1,survey_recovery_s:1.125};
const getState=patch=>observationState({mission:route('outpost'),score:{...score,...patch}},false,'complete',true);
assert.equal(getState({}).passed,true);
assert.match(getState({}).label,/框准 17\/20 帧/);
assert.match(getState({}).label,/重定位 1.13 s/);
for(const key of ['hold5_ok','range_ok','box50_ok']){
  assert.equal(getState({[key]:0}).passed,false);
  assert.doesNotMatch(getState({[key]:0}).label,/观测通过/);
}
""")


def test_history_checks_both_clocks_and_excludes_old_surveys(run):
    run("""
const {historyFor}=await import('./app.js');
const mission=route('base'),summary={success:1,success_30:1,observation_wall30:0,survey_recovery_s:1.09};
const demo={id:'demo',source:'WP',mission,summary,state:'complete'};
historyFor([demo,{...demo,summary:{...summary,observation_wall30:1}},
    {...demo,mission:{...mission,observe_side:undefined},summary:{...summary,observation_wall30:1}},
    {...demo,mission:{points:[]},summary:{...summary,recovery_s:2.5}}]);
const [late,passed,legacy,ordinary]=get('cases').children.map(tr=>tr.children);
assert.equal(late[3].textContent,'1.09');
assert.equal(late.at(-1).textContent,'完成 · 30 s 未达标');
assert.equal(late.at(-1).className,'warn');
assert.equal(passed.at(-1).textContent,'通过');
assert.equal(passed.at(-1).className,'ok');
assert.equal(legacy.at(-1).textContent,'旧版不计');
assert.equal(legacy.at(-1).className,'warn');
assert.equal(ordinary[3].textContent,'2.50');
assert.equal(ordinary.at(-1).textContent,'通过');
""")


def test_return_gap_jump_times_use_actual_relock(run):
    run("""
const {stampsFor}=await import('./app.js');
const mission=route('outpost'),rows=[{t:1,stage:'takeoff'},{t:9,stage:'home',epoch:1}];
const events=[[4,'wp_return'],[4,'survey_gap_begin'],[4.55,'survey_gap_reset'],
    [4.93,'survey_gap_ready'],[5.12,'survey_gap_relocked']];
const marks=stampsFor({mission,rows,events});
assert.deepEqual([marks.vio_off,marks.new_epoch,marks.vio_map],[4,4.55,5.12]);
assert.ok(get('jumps').children.some(b=>b.children[0].textContent==='返航 VIO 注入断流'));
assert.ok(Math.abs(parseFloat(get('gap').style.width)-14)<1e-8);
assert.equal(stampsFor({mission,rows,events:events.slice(0,-1)}).vio_map,undefined);
const ordinary=stampsFor({mission:{points:[],fault:1},rows,events:[[2,'vio_off'],[5,'vio_map']]});
assert.deepEqual([ordinary.vio_off,ordinary.new_epoch,ordinary.vio_map],[2,9,5]);
assert.equal(stampsFor({mission,rows,events:[]}).vio_off,undefined);
""")
