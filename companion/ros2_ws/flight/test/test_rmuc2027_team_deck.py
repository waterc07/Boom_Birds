"""同场景切换四板机位。不启动 PX4 或 Gazebo。"""
from pathlib import Path
import sys
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts import rmuc2027_braking as braking
from navigation import rmuc2027_deck_anchor as anchor
from perception import rmuc2027_downward as down
from simulation import rmuc2027_gz_hover as gz
from perception import rmuc2027_plates as plates
from navigation import rmuc2027_recovery as recovery
from simulation import rmuc2027_sih as sih
from mission import rmuc2027_waypoints as waypoints
from rmuc2027_station import deck_audit
from perception.rmuc2027_tmf8829 import Sensor


@pytest.fixture
def red():
    previous = plates.TEAM
    try:
        yield plates.setTeam('red')
    finally:
        plates.setTeam(previous)


def test_rotates_all_four_plates_and_preserves_imported_basis(red):
    assert red==pytest.approx(-np.pi/4)
    np.testing.assert_allclose(plates.ORIGIN,[-1.03237595,-1.03237595,1.812])
    np.testing.assert_allclose(anchor._BASIS,-plates.BLUE_BASIS[:2,:2])
    assert np.linalg.det(plates.BASIS)==pytest.approx(1.)
    tof = Sensor(None,zones=16)
    for (i,xyz,yaw),(j,blue,heading) in zip(plates.layout(),plates.layout('blue')):
        assert i==j and abs(yaw-heading)==pytest.approx(np.pi)
        assert xyz==pytest.approx(blue*[-1.,-1.,1.])
        assert tof.plateCenters[i-1]+[0.,0.,plates.DEPTH/2]==pytest.approx(xyz)
        assert xyz==pytest.approx(plates.ORIGIN+plates.BASIS[:,:2]@plates.OFFSETS[i-1])
    plates.setTeam('red')
    assert plates.layout()[0][1]==pytest.approx([-.8980256616,-1.0253048822,1.812])
    with pytest.raises(ValueError):
        plates.setTeam('green')
    assert plates.TEAM=='red'


def test_red_tag_projection_uses_correct_pad(red):
    class Plane:
        def trace(self, origins, directions):
            return (1.76-origins[:,2])/directions[:,2],np.zeros(len(origins),bool)
    for station,xyz,yaw in plates.layout():
        sensor = down.Downward(mesh=Plane(),station=station)
        sample = sensor.sample(0.,xyz+[0.,0.,.25],Rotation.from_euler('z',yaw).as_matrix())
        assert sample['tag']==pytest.approx([0.,0.,-.25],abs=.002)
        assert set(sample['tag_ids'])<=set(plates.boardIds(station))


def test_change_team_and_restore_on_failure(monkeypatch):
    original = plates.BLACK_CORNERS.copy()
    def verify(args,plan):
        assert plan==dict(team='red')
        for module in (sih,braking,recovery,waypoints):
            assert module.YAW0==pytest.approx(-np.pi/4)
        np.testing.assert_allclose(plates.BLACK_CORNERS,original*[-1.,-1.,1.])
        assert sih.WORLD==pytest.approx(Rotation.from_euler('z',-np.pi/4).as_matrix()@sih.FLIP)
        raise RuntimeError('stop before flight')
    monkeypatch.setattr(waypoints,'loadPlan',lambda path:dict(team='red'))
    monkeypatch.setattr(braking,'runFlight',verify)
    with pytest.raises(RuntimeError,match='stop before flight'):
        braking.run(SimpleNamespace(mission='x'))
    np.testing.assert_array_equal(plates.BLACK_CORNERS,original)
    assert plates.TEAM=='blue'
    for module in (sih,braking,recovery,waypoints):
        assert module.YAW0==pytest.approx(3*np.pi/4)


def test_gazebo_spawn_and_scoring_reject_wrong_side(red,tmp_path,monkeypatch):
    monkeypatch.delenv('BB_GPU_SCENE', raising=False)
    source = ET.fromstring("""<sdf><world name="check">
      <physics><real_time_factor>1</real_time_factor></physics>
      <model name="aircraft_175g"><pose>.89802566 1.02530488 1.84388 0 0 2.35619449</pose>
        <link><inertial><mass>.175</mass></inertial></link></model>
      <model name="rmuc_outpost_blue"><pose>3.1 3.89414 1.49 0 0 0</pose></model>
    </world></sdf>""")
    for i,xyz,yaw in plates.layout('blue'):
        name = 'aircraft_landing_deck'+(f'_P{i:02}' if i>1 else '')
        deck = ET.SubElement(source.find('world'),'model',name=name)
        pose = np.r_[xyz-[0.,0.,.006],0.,0.,yaw-np.pi/2]
        ET.SubElement(deck,'pose').text=' '.join(map(str,pose))
    ET.ElementTree(source).write(tmp_path/'world.sdf')
    assert gz.physicsWorld(tmp_path,tmp_path)==('check',red)
    world = ET.parse(tmp_path/'physics.sdf').find('world')
    plates.checkTeam(world,'red')
    plates.checkTeam(ET.parse(tmp_path/'world.sdf').find('world'),'blue')
    assert world.findtext("model[@name='rmuc_outpost_blue']/pose")=='3.1 3.89414 1.49 0 0 0'
    assert float(world.findtext("model[@name='aircraft_175g']/pose").split()[2])==1.84388
    monkeypatch.setattr(deck_audit,'_gradeDeck',lambda *args:{})
    assert deck_audit.gradeDeck(None,tmp_path,None,dict(team='red'))['team_spawn_ok']==1
    mismatch = deck_audit.gradeDeck(None,tmp_path,None,dict(team='blue'))
    assert not mismatch['team_spawn_ok'] and 'pose mismatch' in mismatch['grade_error']
