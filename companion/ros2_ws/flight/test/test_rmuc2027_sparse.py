"""TMF8829 稀疏回波与近障制动。"""
from contextlib import ExitStack, nullcontext
import csv
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation import rmuc2027_dynamic as ego
from navigation.rmuc2027_avoid import modeLimit, project
from perception.rmuc2027_tmf8829 import Sensor
from mission.rmuc2027_waypoints import WaypointMission


def test_confirmation_and_long_range_grid():
    a = ego.EchoMap(np.array([[0.,-1.]]), resolution=16)
    cloud = np.array([[5.67,0.],[-5.6,.07],[0.,-1.]])
    p = np.zeros(2)
    a.update(0.,p,cloud)
    assert len(a.tracks)==2 and not a.predict(.06).size
    a.update(.034,p,cloud)
    predicted = a.predict(.094)
    assert predicted[:,0].max()>5.67 and predicted[:,0].min()<-5.6
    assert all(c['n']==2 and c['confirmed'] for c in a.tracks)
    a.update(1.7,p,np.empty((0,2)))
    assert not a.predict(1.7).size


@pytest.mark.parametrize('dt, offset', [(0.,0.),(.14,0.),(.03,.35)])
def test_no_single_frame_or_unrelated_confirmation(dt,offset):
    a = ego.EchoMap(np.empty((0,2)),resolution=16)
    p = np.zeros(2)
    cloud = np.array([[2.,0.],[2.,0.01]])
    a.update(0.,p,cloud)
    a.update(dt,p,cloud+[0.,offset])
    assert not a.predict(dt).size


def test_sparse_motion_and_default_singletons():
    p = np.zeros(2)
    sparse = ego.EchoMap(np.empty((0,2)),resolution=16)
    legacy = ego.EchoMap(np.empty((0,2)))
    for i in range(30):
        t = i/30
        cloud = np.array([[2.,.42*t]])
        sparse.update(t,p,cloud)
        legacy.update(t,p,cloud)
    assert not legacy.tracks
    track, = sparse.tracks
    assert len(track['history'])<=14 and track['n']==30
    assert track['vel'][1]==pytest.approx(.42,abs=.08)
    assert sparse.predict(t)[:,1].max()>.70


def test_mode_limit_and_manual_override():
    assert modeLimit()==modeLimit(32)==ego.cruise_limit()
    assert modeLimit(16)==ego.cruise_limit(3.)
    m = SimpleNamespace(tmfSize=16)
    assert ego.obstacleSpeed(m)==modeLimit(16)
    m.customBoxes=True
    assert ego.obstacleSpeed(m)==2.295
    with pytest.raises(ValueError):
        modeLimit(8)


def test_first_frame_can_brake_without_a_confirmed_track(monkeypatch,tmp_path):
    m = WaypointMission(dict(name='东线',moving=2,fault=2,gap=2.2,points=[
        dict(x=x,y=4.,h=.58,hold=0.,speed=1.56) for x in (-1.4,1.6)]))
    m.tmfSize=16
    m.leg(0.,0)
    m.goal=np.array([3.,0.])
    n=SimpleNamespace(pos=np.array([0.,0.,m.targetZ]),vel=np.array([1.,0.,0.]),yaw=0.)
    monkeypatch.setattr(ego.field,'terrain',lambda:SimpleNamespace())
    monkeypatch.setattr(ego,'crossSection',lambda *_:np.empty((0,2)))
    monkeypatch.setattr(ego,'Planner',lambda **kwargs:nullcontext())
    depth = np.full((16,16),np.inf)
    depth[7,7] = .34
    hit = project(Sensor(None,zones=16),depth,n.pos,np.eye(3),0.,n.vel[:2],m.goal,edges=True)
    with ExitStack() as stack:
        planner=ego.OnlinePlanner(tmp_path,tmp_path,stack,m.targetZ,resolution=16)
        planner.tick(.08,m,n,(*hit,.02))
        assert m.tofBrake and not planner.dynamic.size
        planner.tick(.11,m,n,(np.empty((0,2)),np.empty(0),np.empty(0,bool),.05))
    with (tmp_path/'tof_tracks.csv').open() as stream:
        row, = csv.DictReader(stream)
    assert row['confirmed']=='0' and row['cells']=='1'
    assert float(row['stamp_s'])==.02 and float(row['arrival_s'])==.08
