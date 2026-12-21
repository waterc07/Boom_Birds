"""已结束的观测记录。测试不启动仿真。"""
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rmuc2027_station.inspection_audit import auditRange, _faces, _range, _ticks


def test_range_includes_both_endpoints():
    stamps = np.arange(0.,6.,.01)
    ticks = _ticks(stamps,5.635)
    assert ticks[0]==pytest.approx(.635)
    assert ticks[-1]==5.635
    assert len(ticks)==502
    with pytest.raises(ValueError,match='pose_gap'):
        _ticks(stamps[(stamps<1.)|(stamps>1.06)],5.635)
    with pytest.raises(ValueError,match='short_history'):
        _ticks(stamps,4.5)


def test_missing_log_is_not_a_pass(tmp_path):
    result = auditRange(tmp_path,'base')
    assert result['range_ok']==result['range_strict_ok']==0
    assert result['range_valid']==0 and result['range_min_m'] is None


@pytest.mark.parametrize('side',['blue',None])
def test_range_rejects_non_red_mission_before_reading_scene(tmp_path,side):
    for simulator in ('gazebo','px4'):
        (tmp_path/(simulator+'.exit')).write_text('0')
    mission = dict(observe='base',points=[dict(hold=5.)])
    if side is not None:
        mission['observe_side'] = side
    (tmp_path/'mission.json').write_text(json.dumps(mission))
    result = auditRange(tmp_path,'base')
    assert result['range_reason']=='wrong_side'
    assert result['range_ok']==result['range_samples']==0


def test_scene_faces_match_opposite_side():
    world = ET.Element('world')
    for side in ('blue','red'):
        model = ET.SubElement(world,'model',name='rmuc_outpost_'+side)
        link = ET.SubElement(model,'link')
        for i in range(3):
            node = ET.SubElement(link,'collision',name=f'armor_{i}')
            ET.SubElement(node,'pose').text = '0 0 0 0 0 0'
            box = ET.SubElement(ET.SubElement(node,'geometry'),'box')
            ET.SubElement(box,'size').text = '1 1 1'
    assert [f[0] for f in _faces(world,'outpost')]==['rmuc_outpost_red']*3
    (base,) = _faces(world,'base')
    assert base[1][0]<0 and base[2][0,0]>0
    assert [f[0] for f in _faces(world,'outpost','blue')]==['rmuc_outpost_blue']*3
    (blue,) = _faces(world,'base','blue')
    assert np.allclose(blue[1],[11.45864,0.,1.07081])
    assert np.allclose(blue[2],np.diag([-1.,-1.,1.])@base[2])
    with pytest.raises(ValueError,match='wrong_side'):
        list(_faces(world,'base','unknown'))


def disk(x=.79, *, back=False, edge=False):
    class Plane:
        def trace(self, origins, directions):
            d = x/directions[:,0]
            if edge:
                d[(np.abs(d*directions[:,1])<.058)] = .25
            return d, None
    axes = np.eye(3) if back else np.diag([-1.,-1.,1.])
    faces = [(None,np.array([.80,0.,0.]),axes,np.array([.02,.06,.06]))]
    camera = np.array([365.,365.]),np.array([320.,240.]),np.array([640,480]),.05
    return _range(Plane(),np.zeros(3),np.eye(3),camera,{},faces)


def test_require_first_hit_on_front_interior():
    distance,strict,pixels = disk()
    assert distance==pytest.approx(.79,abs=1.e-5) and strict<=1. and pixels>4
    assert np.isinf(disk(.30)[0])
    assert np.isinf(disk(.81)[0])
    assert np.isinf(disk(back=True)[0])
    assert np.isinf(disk(edge=True)[0])


def test_visible_front_at_oblique_angle_is_not_strictly_readable():
    normal = np.array([-.18,np.sqrt(1.-.18**2),0.])
    a = np.array([0.,0.,1.])
    r = np.column_stack([normal,a,np.cross(normal,a)])
    p = np.array([.74,0.,0.])

    class Plane:
        def trace(self, origins, directions):
            denom = directions@normal
            return (normal@p+.01)/denom,None

    camera = np.array([365.,365.]),np.array([320.,240.]),np.array([640,480]),.05
    faces = [(None,p,r,np.array([.02,.06,.06]))]
    distance,strict,pixels = _range(Plane(),np.zeros(3),np.eye(3),camera,{},faces)
    assert distance<=1. and pixels>=4
    assert np.isinf(strict)
