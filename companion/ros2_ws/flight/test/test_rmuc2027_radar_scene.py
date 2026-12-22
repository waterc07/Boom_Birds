"""雷达板在 Gazebo 场景和 CPU 前视中的朝向、遮挡与开关。"""
from hashlib import sha256
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_front_render as front
from simulation.rmuc2027_gz_front import prepare
from perception.rmuc2027_radar_board import CORNER, DESIGN, DOTS, RADIUS, SIZE, UP, loadBoard
from simulation.rmuc2027_radar_scene import addRadar
from perception.rmuc2027_scene_vision import loadScene
from test_rmuc2027_scene_vision import libraries, world

CONFIG = Path(__file__).resolve().parents[1]/'assets/rmuc2027_radar_sim.json'
VENUE = '<model name="rmuc2027_venue"><static>true</static><link name="hall"/></model>'


def area(tris):
    return .5*np.linalg.norm(np.cross(tris[:,1]-tris[:,0],tris[:,2]-tris[:,0]),axis=1).sum()


@pytest.mark.parametrize('team',['blue','red'])
def test_panel_geometry(tmp_path,team):
    board = loadBoard(CONFIG,team)
    venue = ET.fromstring(VENUE)
    details = addRadar(venue,board,tmp_path)
    assert not venue.findall('link/collision')
    layers = {}
    for visual in venue.findall('link/visual'):
        path = Path(visual.findtext('geometry/mesh/uri'))
        assert sha256(path.read_bytes()).hexdigest()==details['meshes_sha256'][path.name]
        assert visual.find('material/emissive') is None
        layers[visual.get('name')] = np.fromfile(path,front.STL,offset=84)
    paper,ink = layers['radar_paper'],layers['radar_ink']
    assert np.all(ink['normal']@board.normal > .999)
    depth = (paper['tri']-board.center)@board.normal
    np.testing.assert_allclose([depth.min(),depth.max()],[-.003,0.],atol=1.e-6)
    np.testing.assert_allclose((ink['tri']-board.center)@board.normal,0.,atol=1.e-6)
    faces = paper['tri'][paper['normal']@board.normal > .999]
    assert area(ink['tri'])==pytest.approx(7*np.pi*RADIUS**2,rel=.012)
    assert area(faces)+area(ink['tri'])==pytest.approx(2*(np.prod(SIZE)-(4-np.pi)*CORNER**2),abs=.0001)
    frame = layers['radar_frame']['tri'].reshape(-1,3)
    rail = frame[(frame-board.center)@board.normal>0.]
    assert rail[:,2].max()==pytest.approx(board.deckZ+1.10)
    assert rail[:,2].max()<board.center[2]-SIZE[1]/2
    with pytest.raises(ValueError,match='duplicate'):
        addRadar(venue,board,tmp_path)
    assert addRadar(ET.fromstring(VENUE),board,tmp_path)==details


@pytest.mark.parametrize('team',['red','blue'])
def test_front_occlusion_and_unchanged_map(world,libraries,team):
    board = loadBoard(CONFIG,team)
    opts = {'radarOut':world} if team=='blue' else {}
    mesh, eye = loadScene(*libraries,world,radar=board,**opts)
    assert (mesh.count,mesh.pvcCount)==(2,2)
    assert (world/'radar-visuals').exists()==('radarOut' in opts)
    rot = np.stack([-board.normal,-board.right,UP],axis=1)
    pos = board.center+board.normal*5.-rot@front.LEVER
    image = eye.render(pos,rot)
    uv = [325.498234,243.068563]+DOTS*[365.323744/5.,-365.323744/5.]
    u,v = np.floor(uv).astype(int).T
    assert (u<325).sum()==4
    assert image[v,u].max()<30
    assert image[243,[252,409]].min()>100
    eye.setMovers([board.center+board.normal*2.5],[[.3,2.,.5]])
    blocked = eye.render(pos,rot)[v,u].astype(int)
    assert np.all(blocked[:,0]>blocked[:,1]+50)


@pytest.mark.parametrize('mode',['default','relative','blue','red'])
def test_prepare_only_with_explicit_config(tmp_path,monkeypatch,mode):
    monkeypatch.setattr('simulation.gazebo_render.configurePacing',lambda world: None)
    monkeypatch.setattr('simulation.rmuc2027_scene_upgrade.upgrade',lambda *args:{})
    monkeypatch.delenv('BB_RADAR_BOARD',raising=False)
    spec = ET.fromstring('<world>'+VENUE+"""
        <model name="aircraft_175g"><link><sensor name="left"><update_rate/>
        <camera><image><format/></image></camera></sensor></link></model>
        <plugin name="gz::sim::systems::Sensors"><render_engine/></plugin></world>""")
    plan = {'points':[{'h':.55}]}
    if mode=='red':
        plan['team'] = 'red'
    (tmp_path/'mission.json').write_text(json.dumps(plan))
    if mode=='relative':
        monkeypatch.setenv('BB_RADAR_BOARD',CONFIG.name)
        with pytest.raises(ValueError,match='absolute'):
            prepare(spec,None,tmp_path)
        return
    if mode!='default':
        monkeypatch.setenv('BB_RADAR_BOARD',str(CONFIG))
    prepare(spec,None,tmp_path)
    details = json.loads((tmp_path/'scene.json').read_text())
    if mode=='default':
        assert 'radar' not in details and not spec.findall('.//visual')
    else:
        assert len(spec.findall('.//visual'))==3
        assert details['radar']['team']==mode and details['radar']['design']==DESIGN
        assert details['radar']['config']==str(CONFIG)
        assert details['radar']['center_m']==loadBoard(CONFIG,mode).center.tolist()
