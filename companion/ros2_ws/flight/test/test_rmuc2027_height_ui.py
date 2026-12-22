"""P01 相对高度。用内存控件检查传给服务端的航点。"""
from test_rmuc2027_station_observe_ui import run


def test_relative_height_by_waypoint_and_home(run):
    run("""
const point=(x,h)=>({x,y:2,h,speed:1,hold:0});
await edit.open({name:'地面起伏',points:[point(2,.58),point(3,.25)],fault:0,gap:2.2});
const field=get('ph');
assert.equal(Number(field.min),.20);
get('pointList').children[1].onclick();
assert.equal(Number(field.min),-1.64);
field.valueAsNumber=-1.64;
field.onchange();
await click('addHome');
assert.equal(Number(field.min),.20);
assert.match(get('heightHelp').textContent,/先升高/);
assert.match(get('heightHelp').textContent,/服务端/);
assert.deepEqual(checks.at(-1).points.map(p=>p.h),[.58,-1.64,.58]);
handler=async p=>{throw Error('航段净空不足')};
await click('runPlan');
assert.equal(sent.length,0);
assert.equal(get('feedback').textContent,'航段净空不足');
""")


def test_reordering_low_point_to_first_blocks_request(run):
    run("""
const points=[.2,-.5].map((h,i)=>({x:i+2,y:2,h,speed:1,hold:0}));
await edit.open({name:'低空',points,fault:0,gap:2.2});
await click('pointDown');
assert.ok(get('runPlan').disabled);
await click('runPlan');
assert.equal(sent.length,0);
assert.equal(checks.length,0);
assert.match(get('feedback').textContent,/航点 1/);
await click('undoEdit');
assert.equal(get('runPlan').disabled,false);
get('pointList').children[1].onclick();
get('ph').valueAsNumber=-1.65;
get('ph').onchange();
assert.ok(get('checkPlan').disabled);
assert.match(get('feedback').textContent,/-1.64/);
""")
