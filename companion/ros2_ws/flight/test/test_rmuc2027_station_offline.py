"""离线航线包仅含任务，不包含启动仿真的入口或故障配置。"""
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rmuc2027_station import server


def test_uc_package(monkeypatch):
    monkeypatch.setattr(server.mission_plan,'check_lines',lambda *args:None)
    monkeypatch.setattr(server.mission_plan,'terrain_warnings',lambda p:['高度辅助'])
    plan=dict(name='UC',points=[dict(x=-3.,y=4.,h=.58,speed=1.2,hold=0,yaw=20.)],
              fault=1,gap=2.2,radar_board=True,team='red')
    data=server.offline_route(dict(terrain='27uc',mission=plan))
    assert data['schema']=='boom-birds.route.v1'
    assert data['mission']==dict(name='UC',points=plan['points'],radar_board=True,team='red',tmf_size=32)
    assert '高度辅助' in data['requirements']
    assert any('排除' in line for line in data['requirements'])


def test_flat_package_does_not_generate_world(monkeypatch):
    monkeypatch.setattr(server.flat_plan,'generate',lambda *args:pytest.fail('unexpected world'))
    plan=dict(terrain='flat',name='test',team='blue',start=dict(x=0,y=0,yaw=45),target=None,radar=dict(x=6.,y=2.5,z=1.3,yaw=180.),
              points=[dict(x=1,y=1,h=.9,speed=.9,hold=0)])
    assert server.offline_route(dict(terrain='flat',mission=plan))['mission']==plan
    for obj in [dict(terrain='27uc',mission=plan),dict(terrain='flat',mission=plan,id='WP'),
                dict(terrain='flat',mission=dict(plan,fault=1)),dict(terrain='live',mission=plan)]:
        with pytest.raises(ValueError):
            server.offline_route(obj)


def test_import_editor_roundtrip(monkeypatch):
    import json
    import shutil
    import subprocess

    node=shutil.which('node')
    if node is None:
        pytest.skip('Node.js required')
    monkeypatch.setattr(server.mission_plan,'check_lines',lambda *args:None)
    monkeypatch.setattr(server.mission_plan,'terrain_warnings',lambda p:[])
    cases=[
        ('flat',dict(name='test',terrain='flat',team='red',start=dict(x=0,y=0,yaw=90),
                     target=dict(kind='base',x=4,y=0,z=1,yaw=180),radar=dict(x=6.,y=2.5,z=1.3,yaw=180.),points=[])),
        ('27uc',dict(name='test',points=[dict(x=2.,y=4.,h=.7,speed=2.,hold=0,yaw=-30.)],
                     team='blue',tmf_size=16,fault=1,gap=2.2)),
        ('27uc',dict(team='red',observe='outpost',radar_board=True)),
    ]
    script=(Path(server.__file__).parent/'public/route_mode.js').read_text()
    for terrain,plan in cases:
        package=server.offline_route(dict(terrain=terrain,mission=plan))
        setup='const pkg='+json.dumps(package)+';'+"""
const assert=require('node:assert/strict');
const file={},button={},select={dataset:{terrain:pkg.terrain},add(){}};
const elements={routeModeSelect:select,routeFile:file,importRoute:button};
globalThis.document={getElementById:id=>elements[id]};
globalThis.Option=class{};
globalThis.location={search:''};
let confirmation='';
globalThis.confirm=message=>{confirmation=message;return true};
const requests=[];
globalThis.fetch=async(url,opts)=>{
  if(url==='/api/runs')return {ok:true,json:async()=>({token:'test'})};
  assert.equal(url,'/api/offline');
  requests.push(JSON.parse(opts.body));
  return {ok:true,json:async()=>pkg};
};
"""
        verify="""
(async()=>{
  let applied=0,errors=0;
  routeMode.bindImport({ready:()=>true,status:()=>errors++,apply:()=>applied++});
  const valid=pkg.terrain==='27uc'?{...pkg,guidance:'crossing'}:pkg;
  for(const data of [{...pkg,terrain:'other'},{...pkg,schema:'bad'},{...pkg,guidance:'bad'},valid]){
    file.files=[{size:128,text:async()=>JSON.stringify(data)}];
    await file.onchange();
  }
  if(pkg.terrain==='27uc')assert.match(confirmation,/三箱横穿.*普通航点/);
  assert.equal(errors,3);assert.equal(applied,1);assert.equal(requests.length,1);
  console.log(JSON.stringify(requests[0]));
})().catch(e=>{console.error(e);process.exitCode=1});
"""
        result=subprocess.run([node],input=setup+script+verify,text=True,stdout=subprocess.PIPE,check=True)
        restored=server.offline_route(json.loads(result.stdout))
        assert restored['mission']==package['mission']
