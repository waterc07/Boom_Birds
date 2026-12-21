"""27UC 靶板练习与回放接触统计。只给前视 JPEG 和模拟轨迹，不启动浏览器或飞行台。"""

from pathlib import Path
import shutil
import subprocess

import pytest


PUBLIC = Path(__file__).resolve().parents[1]/'rmuc2027_station/public'


@pytest.fixture(scope='module')
def run():
    node = shutil.which('node')
    if not node:
        pytest.skip('armor practice requires Node.js')
    geometry = (PUBLIC/'armor_geometry.js').read_text().replace(
        "import {displacement} from './field_motion.js';", (PUBLIC/'field_motion.js').read_text())
    code = (PUBLIC/'armor.js').read_text().replace(
        "import {practiceMotion,practiceTarget,replayContacts} from './armor_geometry.js';", geometry)
    code += """
import assert from 'node:assert/strict';
const id='live-20261221-000000-WP-abcdef01';
const row={frame:5,t:0,tx:6,ty:3.89414,tz:1.49,tyaw:Math.PI,tpitch:0,troll:0};
const rows=[row,{...row,t:.01,tyaw:0},{...row,t:2,frame:10},
  {...row,frame:15,tx:-6,ty:-3.89414,tyaw:0},{...row,t:3,frame:20,tyaw:0}];
const front=[5,10,15,20].map(n=>[n,'/api/image/'+id+'/front_'+String(n).padStart(4,'0')+'.jpg']);
const field={motion:{outpost:1,stops:[180,180]}};
const flight={source:'WP',id,images:{front},field};
const frames=practiceFrames(flight,rows);
"""
    return lambda test: subprocess.run([node, '--input-type=module'], input=code+test, text=True, check=True)


def test_teams_motion_and_filtering(run):
    run("""
const [blue,moved,red,away]=frames;
assert.equal(blue.t,0); // 同一帧的首条记录
assert.equal(blue.target.label,'蓝方前哨 · 1 号板');
assert.equal(red.target.label,'红方前哨 · 1 号板');
assert.ok(Math.abs(blue.target.u-red.target.u)<1e-6);
assert.ok(Math.abs(blue.target.u-moved.target.u)>15);
assert.equal(away.target,null);
for(const variant of [{tx:null},{troll:NaN},{tx:11},{movers:[[4.5,3.9,1.45,.3,.3,.8]]}]){
  assert.equal(practiceFrames(flight,[{...row,...variant}])[0].target,null);
}
for(const variant of [{source:'F1'},{field:null},{id:'other'},{images:{front:[[5,'/other']]}}]){
  assert.deepEqual(practiceFrames({...flight,...variant},rows),[]);
}
""")


def test_points_deduplication_and_wraparound(run):
    run("""
const [one,two,three,away]=frames;
const score=practiceScore();
assert.equal(score.record(away,true),false);
assert.equal(score.shots,0);
assert.equal(score.record(one,false),true);
assert.equal(score.points,0);
assert.equal(score.record(one,true),true);
assert.equal(score.accuracy,'50%');
assert.equal(score.record(one,true),false);
assert.equal(score.record(one,false),false);
assert.equal(score.shots,2);
assert.equal(score.points,10);
assert.equal(nextTarget(frames,away,score),two);
score.record(two,true);
assert.equal(nextTarget(frames,null,score),three);
score.record(three,true);
assert.equal(nextTarget(frames,three,score),undefined);
assert.equal(score.points,30);
""")


def test_loading_stale_frames_and_reset(run):
    run("""
const elements=new Map(),requests=[];
globalThis.document={getElementById(key){
  if(!elements.has(key))elements.set(key,{
    id:key,style:{},dataset:{},classList:{toggle(){}},setAttribute(){},
    contains(node){return node===this},replaceWith(node){elements.set(this.id,node)},
    showModal(){this.open=true},addEventListener(key,fn){this[key+'Event']=fn},
    close(){this.open=false;this.closeEvent()}
  });
  return elements.get(key);
}};
globalThis.Image=class {
  constructor(){this.naturalWidth=640;this.naturalHeight=480;requests.push(this)}
  removeAttribute(){}
};
const original=JSON.stringify({flight,rows});
const sample={flight:{...flight,state:'complete'},rows,pick:0,live:false};
const practice=createArmorPractice(()=>sample);
const shoot=()=>$('armorBoard').onclick({target:$('armorTarget')});
$('armorOpen').onclick();
assert.equal($('armorTarget').hidden,true);
shoot();
assert.equal($('armorPoints').textContent,0);
$('armorNext').onclick();
assert.equal(requests.length,2);
requests[1].onload();requests[0].onload();
assert.equal($('armorPhoto').src,front[1][1]);
assert.equal($('armorTarget').hidden,false);
shoot();shoot();
assert.equal($('armorPoints').textContent,10);
$('armorReset').onclick();
assert.equal($('armorPoints').textContent,0);
assert.equal($('armorTarget').disabled,false);
shoot();
$('armorNext').onclick();
requests[2].onerror();
shoot();
assert.equal($('armorPoints').textContent,10);
assert.equal($('armorTarget').hidden,true);
practice.reset();
assert.equal($('armorDialog').open,false);
$('armorOpen').onclick();
assert.equal($('armorPoints').textContent,0);
assert.match($('armorContacts').textContent,/^0 次/);
const {center:[tx,ty,tz],label}=bases[1];
sample.rows=[{...row,t:4,tx,ty,tz}];
$('armorKind').value='base';
$('armorKind').onchange();
assert.equal($('armorContacts').textContent,'1 次');
assert.ok($('armorEvents').textContent.includes('4.000 s'));
assert.ok($('armorEvents').textContent.includes(label));
$('armorReset').onclick();
assert.equal($('armorContacts').textContent,'1 次');
sample.live=true;
$('armorNow').onclick();
assert.equal($('armorContacts').textContent,'仅回放可统计');
assert.equal($('armorEvents').textContent,'');
assert.equal(JSON.stringify({flight,rows}),original);
""")


def test_base_plate_separate_from_dart(run):
    run("""
const scene={...flight,state:'complete'};
const [blue,red]=bases;
const baseFront={...row,tx:9,ty:0,tz:2,tyaw:0};
const framesOfBase=practiceFrames(scene,[baseFront],'base');
assert.equal(framesOfBase[0].target.label,blue.label);
assert.equal(practiceFrames(scene,[baseFront])[0].target,null);
assert.equal(practiceFrames(scene,[{...baseFront,tx:-9,tyaw:Math.PI}],'base')[0].target.label,red.label);
const score=practiceScore();
score.record(frames[0],true);
assert.equal(score.record(framesOfBase[0],true),true);
assert.equal(score.record(framesOfBase[0],true),false);
assert.equal(score.points,20);
assert.deepEqual(replayContacts(scene,[{...row,tx:11.609,ty:0,tz:1.296}]).events,[]);
""")


def test_contact_edges_and_missing_pose(run):
    run("""
const scene={...flight,state:'complete'};
const {center:[tx,ty,tz],label}=bases[0];
const touch={...row,tx,ty,tz},away={...touch,tz:tz+.30};
assert.equal(replayContacts({...scene,state:'running'},[touch]),null);
assert.equal(replayContacts({...scene,source:'E1'},[touch]),null);
assert.equal(replayContacts(scene,[{...touch,troll:null}]),null);
assert.deepEqual(replayContacts(scene,[away]),{events:[],incomplete:false});
const held=[touch,{...touch,t:.01},{...touch,t:.02}];
assert.deepEqual(replayContacts(scene,held).events,[{label,t:0}]);
const separated=[...held,{...away,t:.09},{...touch,t:.18}];
const result=replayContacts(scene,separated);
assert.equal(result.events.length,2);
assert.equal(result.events[1].label,label);
assert.ok(result.events[1].t>.09&&result.events[1].t<=.18);
const otherSide={...away,t:.10,tz:tz-.3};
const crossing=replayContacts(scene,[away,otherSide]);
assert.equal(crossing.events.length,1);
assert.ok(crossing.events[0].t>0&&crossing.events[0].t<.10);
assert.deepEqual(replayContacts(scene,[away,{...otherSide,t:.4}]),{events:[],incomplete:true});
assert.deepEqual(replayContacts(scene,[away,{...otherSide,tx:null}]),{events:[],incomplete:true});
""")


def test_rotating_contacts_recorded_without_jpegs_or_clicks(run):
    run("""
const scene={...flight,state:'failed',images:{}};
const moving=plates(scene.field.motion,2.0,'outpost');
for(const p of moving){
  const [tx,ty,tz]=p.center;
  const simulated={...row,t:2.0,tx,ty,tz,tyaw:1.2,troll:.2,tpitch:-.2};
  const contact=replayContacts(scene,[simulated]);
  assert.deepEqual(contact.events,[{t:2.0,label:p.label}]);
  assert.deepEqual(replayContacts(scene,[{...simulated,t:0}]).events,[]);
}
""")
