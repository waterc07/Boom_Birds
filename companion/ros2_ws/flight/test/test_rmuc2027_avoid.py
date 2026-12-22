"""175 g 机型在已有回波、丢帧、断流与回库交界处的控制约束。"""
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_avoid import Avoidance, project
from rmuc2027_station.mission_plan import _normalize, sim_boxes
from perception.rmuc2027_tmf8829 import Sensor
from mission.rmuc2027_waypoints import WaypointMission


CLEAR = (np.empty((0,2)), np.empty(0))
HIT = (np.array([[1.2, 0.]]), np.array([1.2]))


class Immediate:
    def submit(self, fn, *args):
        job = Future()
        job.set_result(fn(*args))
        return job


def setup_case():
    plan = dict(name='避障', fault=0, gap=2.2, points=[dict(x=6., y=0., h=.60, speed=1.2, hold=0.)])
    m = WaypointMission(plan)
    m.leg(0., 0)
    n = SimpleNamespace(pos=np.array([0.,0.,m.targetZ]), vel=np.zeros(3), yaw=0.)
    m.turning = False
    a = Avoidance(SimpleNamespace(route=lambda *_:[np.array([1.,.64]),np.array([2.,.64])]), Immediate())
    return a,m,n


def test_validate_sim_obstacle():
    a,m,n = setup_case()
    spec = dict(m.plan, obstacle=True)
    assert sim_boxes(_normalize(spec))[0][1] == (.38,.38,.90)
    with pytest.raises(ValueError):
        _normalize(dict(spec, fault=1))
    with pytest.raises(ValueError):
        _normalize(dict(spec, obstacle='false'))
    short = _normalize(dict(spec, points=[dict(spec['points'][0], x=3.)]))
    assert short['obstacle']
    with pytest.raises(ValueError, match='重叠'):
        _normalize(dict(spec, points=[dict(spec['points'][0], x=1.3, y=1.)]))


def test_stop_before_planning_and_reverse_only_reached_points():
    a,m,n = setup_case()
    n.vel[0] = 1.2
    a.tick(.1,m,n,HIT)
    assert a.status=='brake' and m.tofBrake and m.speedGuard==0.
    assert a.pending is None
    n.vel[0] = 0.
    a.tick(.2,m,n,CLEAR)
    assert a.status=='bypass' and m.turning
    assert m.reference(.2)[1]==0.
    assert np.allclose(m.bypass,[1.,.64]) and np.allclose(m.goal,[6.,0.])
    n.pos[:2] = m.bypass
    a.tick(.3,m,n,CLEAR)
    assert np.allclose(m.bypass,[2.,.64])
    n.pos[:2] = [1.3,.64]
    m.startReturn(.4,-1)
    a.tick(.41,m,n,CLEAR)
    assert len(a.path)==1 and np.allclose(m.bypass,[1.,.64])
    n.pos[:2] = m.bypass
    a.tick(.5,m,n,CLEAR)
    assert m.bypass is None and a.status=='clear'


def test_no_path_returns_then_blocks_during_rtl():
    a,m,n = setup_case()
    a.planner.route = lambda *_:[]
    for t in (.1, 1.12):
        a.tick(t,m,n,HIT)
        assert a.status=='retry' and m.rtlAt is None and m.tofBrake
    a.tick(2.14,m,n,HIT)
    assert a.status=='return' and m.rtlAt==2.14 and m.tofBrake
    m.startReturn(2.2,-1)
    m.turning = False
    m.approach = np.array([3.,0.])
    for t in (2.3,3.31,4.32,4.4):
        a.tick(t,m,n,HIT)
    assert a.status=='blocked' and m.speedGuard==0. and m.tofBrake
    assert sum(k=='rtl_requested' for _,k,_ in m.status)==1


def test_vio_outage_retains_collision_brake_and_requires_fresh_depth():
    a,m,n = setup_case()
    n.vel[0] = 1.2
    m.fault = .1
    a.tick(.1,m,n,HIT)
    assert m.tofBrake and m.speedGuard==0. and a.pending is None
    m.restored = .2
    a.tick(.21,m,n)
    assert a.status=='stale' and m.tofBrake
    a.tick(.22,m,n,CLEAR)
    assert not m.tofBrake
    a.tick(.43,m,n)
    assert a.status=='stale' and m.tofBrake


def test_brake_does_not_latch_past_end_of_leg():
    a,m,n = setup_case()
    m.goal[:] = [.6,0.]
    a.tick(.1,m,n,HIT)
    assert a.status=='clear'
    a.tick(.2,m,n,(np.array([[.6,.3]]),np.array([.6])))
    assert not m.tofBrake


def test_approach_blocked_by_unfinished_bypass():
    a,m,n = setup_case()
    m.startReturn(1.,-1)
    n.pos[:2] = m.approach
    n.lastFlow = n.lastAlt = n.lastTag = n.lastCoupled = 1.05
    m.bypass = np.array([1.,.4])
    m.step(1.05,n,True,True,.6)
    assert m.stage=='home' and not m.finalLeg
    m.bypass = None
    m.tofBrake = True
    m.step(1.1,n,True,True,.6)
    assert not m.finalLeg
    m.tofBrake = False
    m.step(1.15,n,True,True,.6)
    assert m.finalLeg


def test_project_lane_uses_estimated_attitude():
    sensor = Sensor(None)
    depth = np.full((32,32), np.inf)
    depth[16,16]=1.
    depth[1,16]=1.
    depth[16,1]=1.
    cloud,lane = project(sensor,depth,np.array([2.,4.,1.]),np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]]),np.pi/2)
    assert len(lane)==1 and len(cloud)==2
    assert lane[0]==pytest.approx(1.+sensor.offset[0])
    assert np.allclose(cloud[:,1],lane[0]+4.)


def test_closing_direction_off_camera_axis_and_speed_guard():
    from navigation.rmuc2027_avoid import cruise_limit
    sensor = Sensor(None)
    depth = np.full((32,32), np.inf)
    depth[16,22] = 2.
    pos = np.array([0.,0.,2.5])
    assert not len(project(sensor,depth,pos,np.eye(3),0.)[1])
    cloud, lane = project(sensor,depth,pos,np.eye(3),0.,np.array([2.,-.55]),np.array([6.,-1.65]))
    assert len(lane)==1 and np.linalg.norm(cloud[0])==pytest.approx(lane[0])
    a,m,n = setup_case()
    m.speed = 3.375
    a.tick(.1,m,n,CLEAR)
    v = m.speedGuard
    assert v == cruise_limit() and .25*v + v*v/7.2 <= 1.5500001
    assert m.reference(.1)[1] == v
    assert cruise_limit(.7) == pytest.approx(0.)
