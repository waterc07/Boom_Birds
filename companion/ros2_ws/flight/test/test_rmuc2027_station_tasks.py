"""复核网页任务往返、阵营坐标和观测末点保护。"""
from copy import deepcopy
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rmuc2027_station import mission_plan as plans
from rmuc2027_station.server import scalar
from test_rmuc2027_station_observe_ui import run


@pytest.mark.parametrize('team', ['red','blue'])
@pytest.mark.parametrize('kind', ['outpost','base'])
def test_edit_observation(team,kind,monkeypatch):
    monkeypatch.setattr(plans,'check_lines',lambda *args:None)
    fixed = plans.validate_plan(dict(team=team,observe=kind))
    sign = -1 if team=='red' else 1
    assert scalar('observation_side',fixed['observe_side'])!=team
    assert fixed['points'][0]['x']==-.7*sign
    assert fixed['points'][-1]['yaw']=={
        ('red','base'):-10.,('red','outpost'):53.,('blue','base'):170.,('blue','outpost'):-127.
    }[team,kind]
    task = dict(deepcopy(fixed),editable=True,tmf_size=16,moving=1,manual=True,
                crossing=[dict(plans.crossingFor(1,team)[0],amp=.1,z=2.12)])
    task['points'][0]['x']-=.12*sign
    task['points'].insert(1,dict(x=-1.5*sign,y=2.*sign,h=.2,hold=0.,speed=1.2))
    assert plans.validate_plan(task)==task
    for changed in [dict(task,observe_side=team),dict(task,team='other'),dict(task,editable=1)]:
        with pytest.raises(ValueError):
            plans.validate_plan(changed)
    for key in ('x','y','h','speed','yaw','hold'):
        changed=deepcopy(task)
        changed['points'][-1][key]-=.1
        with pytest.raises(ValueError):
            plans.validate_plan(changed)


@pytest.mark.parametrize('variant', [1,2,3])
def test_crossing_team_and_size(variant):
    points=[dict(x=x,y=-4.,h=.58,hold=0,speed=2.2) for x in (1.4,-1.6)]
    plan=dict(team='red',name='红方航线',points=points,fault=1,gap=2.2,moving=variant,
              crossing=plans.crossingFor(variant,'red'))
    assert plans._normalize(plan)==plan
    for size in (16,32):
        assert plans._normalize(dict(plan,tmf_size=size))['tmf_size']==size
    for size in ('16',16.,0,24,True,None):
        with pytest.raises(ValueError):
            plans._normalize(dict(plan,tmf_size=size))
    for blue,red in zip(plans.crossingFor(variant),plan['crossing']):
        assert red==dict(blue,x=-blue['x'],y=-blue['y'],axis=blue['axis']-180.)
    assert plans.homeFor(plan)==(-plans.HOME[0],-plans.HOME[1],plans.HOME[2])
    blue=plans._plates()
    red=plans._redPlates()
    assert red.ORIGIN==pytest.approx(blue.ORIGIN*[-1,-1,1])
    assert red.BASIS==pytest.approx(blue.BASIS*[[-1],[-1],[1]])
    assert blue.TEAM=='blue'


def test_red_crossing_mission_and_editor(run):
    run("""
const {movingPlan,tmfProfile}=await import('./planning.js');
const {homeFor,turnTeam,legYaw,arrivalYaw}=await import('./plan_map.js');
const {preset}=await import('./crossing.js');
const test=movingPlan(2,16,'red');
assert.deepEqual(test.crossing,preset(2,'red'));
assert.equal(test.points[0].x,1.4);
assert.equal(legYaw(test.points,0,'red'),-52.3);
assert.equal(arrivalYaw([homeFor('red')],0,'red'),-45);
assert.equal(tmfProfile(16).limit.toFixed(2),'3.22');
assert.equal(tmfProfile(32).limit.toFixed(2),'2.56');
await edit.open(test);
assert.equal(get('tmfSize').value,'16');
assert.equal(get('team').value,'red');
assert.match(get('avoidLimit').textContent,/3.22/);
await click('runPlan');
assert.deepEqual(sent[0].m,test);
get('team').value='blue';get('team').onchange();
get('tmfSize').value='32';get('tmfSize').onchange();
await click('runPlan');
assert.deepEqual(sent[1].m,{...movingPlan(2,32),team:'blue'});
assert.deepEqual(turnTeam({...structuredClone(test)},'blue').crossing,preset(2));
""")


def test_edit_survey_route_and_boxes(run):
    run("""
const {turnTeam}=await import('./plan_map.js');
const template={...route('outpost'),points:[
  {x:-.7,y:2.65,h:.32,speed:1.6,hold:0},
  {x:-2.46,y:-3.1,h:-.26,yaw:-127,speed:1.6,hold:5.1}
]};
handler=async p=>({mission:p.points?p:turnTeam(structuredClone(template),p.team??'blue')});
await edit.open();await post.onclick();
await click('editSurvey');await click('addPoint');
assert.equal(get('pointList').children.length,3);
get('pointList').children[2].onclick();
assert.ok(get('removePoint').disabled&&get('px').disabled&&get('pyaw').disabled);
await click('addBox');
get('tmfSize').value='16';get('tmfSize').onchange();
get('team').value='red';get('team').onchange();
assert.match(get('avoidLimit').textContent,/2.295/);
await click('runPlan');
const plan=sent[0].m;
assert.equal(plan.observe_side,'blue');
assert.equal(plan.team,'red');assert.equal(plan.tmf_size,16);
assert.equal(plan.points.length,3);
assert.equal(plan.crossing.length,1);assert.ok(plan.manual);
assert.deepEqual(plan.points.at(-1),{x:2.46,y:3.1,h:-.26,yaw:53,speed:1.6,hold:5.1});
assert.match(observationState({mission:plan},true).label,/蓝方前哨站/);
await click('undoEdit');await click('runPlan');
assert.equal(sent[1].m.observe_side,'red');
assert.equal(sent[1].m.crossing[0].x,-plan.crossing[0].x);
""")


def test_append_survey_to_draft_and_reject_stale_mode(run):
    run("""
const draft={name:'原航线',tmf_size:16,points:[{x:2,y:2,h:.58,speed:1,hold:.2}],fault:0,gap:2.2};
await edit.open(draft);await click('addBox');await base.onclick();
await click('appendSurvey');
handler=async p=>({mission:p});
await click('runPlan');
assert.equal(sent[0].m.observe,'base');
assert.deepEqual(sent[0].m.points[0],draft.points[0]);
assert.equal(sent[0].m.crossing.length,1);
assert.equal(sent[0].m.tmf_size,16);
handler=async p=>({mission:{...p,tmf_size:32}});
await click('runPlan');
assert.equal(sent.length,1);
assert.match(get('feedback').textContent,/未保留 TMF8829/);
""")


def test_switch_observation_retains_waypoints_and_boxes(run):
    run("""
handler=async p=>({mission:p.points?p:{...route(p.observe),points:[
  {x:-.7,y:2.65,h:.32,speed:1.6,hold:0},
  {x:p.observe==='base'?-10.56:-2.46,y:-.15,h:-.45,yaw:170,speed:2.3,hold:5.1}
]}});
await edit.open();await post.onclick();await click('editSurvey');
await click('addPoint');await click('addBox');
await click('runPlan');await base.onclick();await click('runPlan');
const before=sent[0].m,after=sent[1].m;
assert.equal(after.observe,'base');assert.equal(after.points.at(-1).x,-10.56);
assert.deepEqual(after.points.slice(0,-1),before.points.slice(0,-1));
assert.deepEqual(after.crossing,before.crossing);
await manual.onclick();await click('runPlan');
assert.equal(sent[2].m.observe,undefined);
assert.deepEqual(sent[2].m.points,before.points.slice(0,-1));
assert.deepEqual(sent[2].m.crossing,before.crossing);
""")


def test_history_direct_link_preserves_order_and_filters(run):
    run("""
location.search='?page=moving&compare=bbbbbbbb,aaaaaaaa';
const moving=element({group:'moving'});
get('filters').children=[moving];moving.parentNode=get('filters');
const {historyFor}=await import('./app.js');
const rows=['aaaaaaaa','bbbbbbbb','cccccccc'].map((id,i)=>({
    id:'live-20261221-175240-WP-'+id,source:'WP',state:'complete',
    mission:{moving:1,name:'任务 '+i,tmf_size:i?32:16,points:[]},
    summary:{tmf_boxes:i,tmf_detection_m:1.05,peak_speed:2.14}
}));
historyFor(rows);moving.onclick();
const cases=()=>get('cases').children.map(tr=>tr.children);
assert.equal(cases().length,2);
assert.match(cases()[0][0].children[1].textContent,/任务 1.*32×32/);
assert.equal(cases()[0][4].textContent,'1.05');
assert.equal(cases()[0][5].textContent,'1');
assert.equal(cases()[0][6].textContent,'2.14');
assert.match(get('compareLink').href,/bbbbbbbb,.*aaaaaaaa$/);
get('filterSize').value='16';get('filterSize').onchange();
assert.equal(cases().length,1);
assert.match(cases()[0][0].children[1].textContent,/16×16/);
await click('clearPicked');
assert.equal(cases().length,3);
get('filterText').value='cccccccc';get('filterText').oninput();
assert.equal(cases().length,1);
const box=cases()[0][0].children[0];
box.checked=true;box.onchange();
assert.match(get('compareLink').href,/cccccccc$/);
""")


@pytest.mark.parametrize('team', ['blue', 'red'])
def test_radar_board_plan_roundtrip(team, monkeypatch):
    from types import SimpleNamespace
    from rmuc2027_station.server import normalize_mission

    field = SimpleNamespace(cache={}, margin=lambda *args: .25)
    monkeypatch.setattr(plans, 'terrainFor', lambda p: field)
    plan = dict(name='测试', points=[dict(x=1., y=4., h=.5, speed=1., hold=0.)],
                fault=0, gap=2.2, team=team)
    for original in [plan, dict(team=team, observe='base')]:
        old = normalize_mission(original)
        assert 'radar_board' not in old
        for on in [True, False]:
            checked, inserted = plans.resolve_plan(dict(original, radar_board=on))
            assert not inserted and checked == dict(old, radar_board=on)
            assert normalize_mission(checked) == checked
            if original.get('observe'):
                editable = dict(checked, editable=True)
                assert normalize_mission(editable) == editable
        for value in [0, 1, 1., 'false', 'true', None, [], {'path':'config.json'}]:
            with pytest.raises(ValueError, match='雷达双板'):
                normalize_mission(dict(original, radar_board=value))
        with pytest.raises(ValueError):
            normalize_mission(dict(original, radar_board=True, radar_board_path='config.json'))


def test_radar_board_save_reopen_switch_side_and_stale_validation(run):
    run("""
let saved;
localStorage.setItem=(key,data)=>{saved=JSON.parse(data)};
const {movingPlan}=await import('./planning.js');
const original=movingPlan(2,16);
await edit.open(original);
const radar=get('radarBoard');
assert.equal(radar.checked,false);
radar.checked=true;radar.onchange();
await click('undoEdit');
assert.equal(radar.checked,false);
radar.checked=true;radar.onchange();
get('team').value='red';get('team').onchange();
assert.match(get('radarSide').textContent,/红方/);
await click('savePlan');
const expected={...movingPlan(2,16,'red'),radar_board:true};
assert.deepEqual(saved,[{...expected,_inserted:[]}]);
await click('blankPlan');assert.equal(radar.checked,false);
get('library').value='0';get('library').onchange();
assert.equal(radar.checked,true);
await click('runPlan');
assert.deepEqual(sent[0].m,expected);
await edit.open(original);
await click('runPlan');
assert.deepEqual(sent[1].m,original);
await edit.open(expected);assert.equal(radar.checked,true);
handler=async ({radar_board,...p})=>({mission:p});
await click('runPlan');
assert.equal(sent.length,2);
assert.match(get('feedback').textContent,/雷达双板/);
radar.checked=false;radar.onchange();
await click('runPlan');
assert.deepEqual(sent[2].m,movingPlan(2,16,'red'));
""")


def test_radar_board_observation_templates(run):
    run("""
const {turnTeam}=await import('./plan_map.js');
handler=async p=>({mission:p.points?p:turnTeam({...route(p.observe),radar_board:p.radar_board},p.team??'blue')});
await edit.open();
await base.onclick();
const radar=get('radarBoard');
radar.checked=true;await radar.onchange();
get('team').value='red';await get('team').onchange();
await click('runPlan');
assert.deepEqual(sent[0].m,{team:'red',observe:'base',radar_board:true});
await click('editSurvey');await click('runPlan');
assert.equal(sent[1].m.radar_board,true);
assert.equal(sent[1].m.editable,true);
await edit.open({...route('base'),radar_board:true});
assert.equal(radar.checked,true);
await click('runPlan');
assert.deepEqual(sent[2].m,{observe:'base',radar_board:true});
handler=async p=>({mission:route(p.observe)});
await click('runPlan');
assert.equal(sent.length,3);
assert.match(get('feedback').textContent,/雷达双板/);
""")


def test_radar_board_detour_history_and_replay(monkeypatch, tmp_path):
    import json
    import math
    from types import SimpleNamespace
    from rmuc2027_station.server import Station, normalize_mission

    def margin(p, guard, supported):
        return math.hypot(p[0]-4., p[1]-3.) - .35 - guard

    field = SimpleNamespace(cache={}, margin=margin)
    monkeypatch.setattr(plans, 'terrainFor', lambda p: field)
    plan = dict(name='绕行', fault=3, gap=2.2, radar_board=True, points=[
        dict(x=x, y=y, h=.58, speed=1.2, hold=0.) for x, y in [(1.,3.), (7.,3.), (7.,6.1)]])
    checked, inserted = plans.resolve_plan(plan)
    assert inserted == [2] and checked['fault'] == 4 and checked['radar_board'] is True
    station = Station(tmp_path)
    runId = 'live-20261221-192100-WP-a1b2c3d4'
    (station.jobs/(runId+'.json')).write_text(json.dumps(checked))
    (station.jobs/(runId+'.log')).touch()
    item, _ = station.info(runId, None)
    assert normalize_mission(item['mission']) == checked
