"""空地单文件导出的坐标、模型和资源边界。"""
from math import pi
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rmuc2027_station import flat_world as flat
from perception.rmuc2027_radar_board import DOTS


def numbers(node,key='pose'):
    return [float(x) for x in node.findtext(key).split()]


@pytest.mark.skipif(not flat.TEMPLATE.is_file(),reason='175 g simulator template not installed')
@pytest.mark.parametrize('kind',[None,'base','outpost'])
def test_flat_export(tmp_path,kind):
    plan = dict(terrain='flat',name='test',team='red',start=dict(x=1.,y=-1.,yaw=45.),
                target=dict(kind=kind,x=-3.,y=.25,z=1.4,yaw=-90.) if kind else None,
                radar=dict(x=3.,y=2.,z=.85,yaw=90.) if kind else None,
                points=[dict(x=0.,y=1.,h=.4,speed=1.,hold=0.)])
    path = flat.buildWorld(plan,tmp_path)
    assert path==tmp_path/'world.sdf'
    w = ET.parse(path).find('world')
    assert w.get('name')=='flat_test'
    assert not w.findall('.//uri')
    assert all(p.get('filename').startswith('gz-sim-') for p in w.findall('.//plugin'))
    models = {m.get('name'):m for m in w.findall('model')}
    assert models.keys()==({'aircraft_175g','ground'}|
                           ({kind+'_plate','radar_panels'} if kind else set()))
    m = models['aircraft_175g']
    assert sum(float(x.text) for x in m.findall('link/inertial/mass'))==pytest.approx(.175)
    assert numbers(m)==pytest.approx([1.,-1.,.0298814352246,0.,0.,pi/4])
    assert m.findtext("link/sensor[@name='left']/camera/image/format")=='R8G8B8'
    feet = [n for n in m.findall('link/collision') if n.get('name').startswith('foot_')]
    assert len(feet)==4
    for foot in feet:
        bottom = numbers(m)[2]+numbers(foot)[2]-.5*float(foot.findtext('geometry/cylinder/length'))
        assert abs(bottom)<1.e-10
    with pytest.raises(FileExistsError):
        flat.buildWorld(plan,tmp_path)
    if not kind:
        return
    target = models[kind+'_plate']
    assert numbers(target)==pytest.approx([-3.,.25,1.4,0.,0.,-pi/2])
    size = numbers(target.find("link/collision[@name='plate_collision']"),'geometry/box/size')
    assert tuple(size)==flat.PLATES[kind]
    radar = models['radar_panels']
    assert numbers(radar)==pytest.approx([3.,2.,.85,0.,0.,pi/2])
    marks = [n for n in radar.findall('link/visual') if n.get('name').startswith('dot_')]
    assert len(marks)==7
    for item,(u,v) in zip(marks,DOTS):
        assert numbers(item)==pytest.approx([.00025,u,v,0.,pi/2,0.])
        assert float(item.findtext('geometry/cylinder/radius'))==.09


def test_uc_rejected(tmp_path):
    with pytest.raises(ValueError,match='terrain'):
        flat.buildWorld(dict(terrain='uc'),tmp_path)
    assert not list(tmp_path.iterdir())
