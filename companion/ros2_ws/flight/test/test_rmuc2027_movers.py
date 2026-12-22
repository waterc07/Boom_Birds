"""移动箱体只参与物理和传感器仿真，控制器不读取该模块。"""
import csv
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_movers as moving
from simulation.rmuc2027_gz_hover import GazeboVehicle, FRAME
from simulation.rmuc2027_front_render import boxFaces


@pytest.mark.parametrize('variant', [1,2,3])
def test_movers_have_physical_joints_and_match_logged_geometry(tmp_path, variant):
    world = ET.Element('world')
    moving.addMovers(world, tmp_path, variant)
    m = json.loads((tmp_path/'movers.json').read_text())
    assert m['variant'] == variant
    assert [v.get('name') for v in world] == list(moving.NAMES)
    for i,v in enumerate(world):
        def vec(path):
            return np.fromstring(v.findtext(path),sep=' ')
        p = vec('pose')
        np.testing.assert_equal(p[3:], np.zeros(3))
        for kind in ('visual','collision'):
            np.testing.assert_equal(vec(f'link/{kind}/geometry/box/size'),m['sizes'][i])
        assert v.findtext('static') is None
        assert v.find('joint').get('type') == 'prismatic'
        assert v.findtext('joint/parent') == 'world'
        assert v.findtext('joint/child') == v.find('link').get('name')
        axis = vec('joint/axis/xyz')
        assert np.linalg.norm(axis) == pytest.approx(1.)
        amp = float(v.findtext('joint/axis/dynamics/spring_reference'))
        freq2 = float(v.findtext('joint/axis/dynamics/spring_stiffness'))/moving.MASS
        np.testing.assert_allclose(p[:3]+amp*axis,m['centers'][i])
        assert 2*np.pi/np.sqrt(freq2) == pytest.approx(m['periods'][i])
        assert float(v.findtext('joint/axis/limit/lower')) < min(0.,2*amp)
        assert float(v.findtext('joint/axis/limit/upper')) > max(0.,2*amp)


@pytest.mark.parametrize('variant', [True,False,-1,0,4,'1',1.])
def test_invalid_movers(variant):
    with pytest.raises(ValueError):
        moving.parameters(variant)


def test_pose_packets_do_not_mix_incomplete_samples(tmp_path):
    v = GazeboVehicle.__new__(GazeboVehicle)
    v.moverSizes = moving.SIZES
    v.records = []
    v.moverRecords = []
    def msg(sec,count):
        p = []
        for i,name in enumerate([FRAME,*moving.NAMES[:count]]):
            p.append(SimpleNamespace(name=name,position=SimpleNamespace(x=sec,y=i,z=2.43),
                                     orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)))
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec,nsec=0)),
                               pose=p[::-1])
    v.onPose(msg(1,3))
    v.onPose(msg(2,2))
    assert v.records == [(1.,1.,0.,2.43,0.,0.,0.,1.)]
    assert v.pose == (v.records[-1],(1.,1.,2.43,1.,2.,2.43,1.,3.,2.43),{})
    v.frontStream = object()
    v.fieldRecords = []
    packet = msg(3,3)
    packet.pose.append(SimpleNamespace(name='rmuc_energy',position=SimpleNamespace(x=0.,y=0.,z=2.599),
                                       orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)))
    v.onPose(packet)
    assert v.pose[2] == {'rmuc_energy':((0.,0.,2.599),(0.,0.,0.,1.))}
    assert v.fieldRecords==[(3.,v.pose[2])]
    assert v.pose[0][0] == 3.
    assert v.pose[1][::3] == (3.,3.,3.)
    moving.saveMovers(tmp_path,v.moverRecords)
    with (tmp_path/'movers.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert [float(r['t']) for r in rows] == [1.,3.]
    assert [float(rows[1][f'y{i}']) for i in range(1,4)] == [1.,2.,3.]


def test_box_render_bounds_match_physics():
    c,s = moving.CENTERS,moving.SIZES
    xyz = boxFaces(c,s,True)[:,:9].reshape(3,-1,3)
    np.testing.assert_allclose(xyz.min(1), c-.5*s)
    np.testing.assert_allclose(xyz.max(1), c+.5*s)
    with pytest.raises(ValueError):
        boxFaces(c,np.zeros_like(s),True)
    with pytest.raises(ValueError):
        boxFaces(c[:1],s,False)

