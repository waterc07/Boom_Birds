"""观测复核按曝光时刻排除静止、横穿箱遮挡。"""
import xml.etree.ElementTree as ET
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rmuc2027_station.inspection_audit import _occluders, _range


TIMES = np.array([2.,2.04])
TICKS = np.array([2.,2.02,2.04])


def world(name):
    return ET.fromstring(f"""<world><model name="{name}">
      <pose>.40 0 0 0 0 0</pose>
      <link><visual><geometry><box><size>.12 .12 .20</size></box></geometry></visual></link>
    </model></world>""")


def exposure(blockers,tick):
    class Plane:
        def trace(self, origins, directions):
            return .79/directions[:,0],None
    camera = np.array([365.,365.]),np.array([320.,240.]),np.array([640,480]),.05
    faces = [(None,np.array([.80,0.,0.]),np.diag([-1.,-1.,1.]),np.array([.02,.06,.06]))]
    boxes = []
    distance,_,pixels = _range(Plane(),np.zeros(3),np.eye(3),camera,{},faces,boxes,
                               occluders=[(xyz[tick],half) for xyz,half in blockers])
    return distance,pixels,len(boxes)


def test_static_and_legacy(tmp_path):
    sdf = world('tof_test_0')
    assert not list(_occluders(tmp_path,ET.Element('world'),{},TIMES,TICKS))
    fixed = list(_occluders(tmp_path,sdf,dict(obstacle=True),TIMES,TICKS))
    assert exposure(fixed,0)==(np.inf,0,0)
    assert exposure([],0)[0]==pytest.approx(.79,abs=1.e-5)
    sdf.find('model/pose').text='1 0 0 0 0 0'
    behind = list(_occluders(tmp_path,sdf,dict(obstacle=True),TIMES,TICKS))
    assert exposure(behind,0)==exposure([],0)


def test_measured_motion_at_image_time(tmp_path):
    mission = dict(moving=1,crossing=[{}])
    sdf = world('bb_mover_1')
    trace = tmp_path/'movers.csv'
    trace.write_text('t,x1,y1,z1\n2.0,.4,-.11,0\n2.04,.4,.11,0\n')
    moving = list(_occluders(tmp_path,sdf,mission,TIMES,TICKS))
    assert exposure(moving,0)==exposure(moving,2)==exposure([],0)
    assert exposure(moving,1)==(np.inf,0,0)
    trace.write_text('t,x1,y1,z1\n2.0,.4,-.11,0\n2.05,.4,.11,0\n')
    with pytest.raises(ValueError,match='mover_clock'):
        list(_occluders(tmp_path,sdf,mission,TIMES,TICKS))


def test_partial_occlusion_excludes_near_surface_of_box():
    half = np.array([.060,.06,.10])
    partial = [(np.array([[.848,.067,0.]]),half)]
    dist,pixels,boxes = exposure(partial,0)
    assert dist==pytest.approx(.79,abs=1.e-5) and boxes==1
    assert 0<pixels<exposure([],0)[1]
