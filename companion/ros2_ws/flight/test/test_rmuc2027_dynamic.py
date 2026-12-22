"""27UC 旋翼闭环的规划边界。测试用预置样条，实际 EGO 进程另见 ego_full/test_bridge.py。"""
from concurrent.futures import Future
from contextlib import ExitStack, nullcontext
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation import rmuc2027_dynamic as ego
from rmuc2027_station.mission_plan import _normalize
from mission.rmuc2027_waypoints import WaypointMission


def preset():
    return dict(name='东线', moving=2, fault=2, gap=2.2, points=[
        dict(x=x, y=4., h=.58, hold=0., speed=1.56) for x in (-1.4,1.6)])


@pytest.mark.parametrize('value',[True,0,4,1.,'2',None])
def test_validate_scene(value):
    with pytest.raises(ValueError):
        _normalize(dict(preset(),moving=value))


def test_interlocks():
    assert _normalize(preset()) == preset()
    for spec in [dict(preset(),obstacle=True), dict(preset(),fault=0),
                 dict(preset(),points=[dict(p,y=3.9) for p in preset()['points']])]:
        with pytest.raises(ValueError):
            _normalize(spec)


def test_track_and_expiry():
    tracker = ego.EchoMap(np.array([[1.,1.]]))
    p = np.zeros(2)
    tracker.update(0.,p,np.array([[.99,1.],[1.,1.01]]))
    assert tracker.predict(0.).size==0
    for i in range(6):
        t = .1*i
        tracker.update(t,p,np.array([[1.,.04*i],[1.,.14+.04*i]]))
    assert len(tracker.tracks)==1
    assert tracker.tracks[0]['vel'][1]>0.
    assert tracker.predict(t)[:,1].max()>.55
    tracker.update(t+2.,p,np.empty((0,2)))
    assert len(tracker.predict(t+2.))==0


@pytest.fixture
def scene(monkeypatch, tmp_path):
    m=WaypointMission(preset())
    m.leg(0.,0)
    m.goal=np.array([3.,0.])
    n=SimpleNamespace(pos=np.array([0.,0.,m.targetZ]),vel=np.array([.9,0.,0.]),yaw=0.)
    monkeypatch.setattr(ego.field,'terrain',lambda:SimpleNamespace())
    monkeypatch.setattr(ego,'crossSection',lambda *_:np.array([[5.,6.]]))
    monkeypatch.setattr(ego,'Planner',lambda **kwargs:nullcontext())
    with ExitStack() as s:
        a=ego.OnlinePlanner(tmp_path,tmp_path,s,m.targetZ)
        a.tick(0.,m,n,(np.empty((0,2)),np.empty(0)))
        yield a,m,n


def candidate():
    job=Future()
    job.set_result((dict(p=np.array([[0.,0.,2.4],[3.,0.,2.4]]),
                         t=np.array([0.,3.]),v=np.array([[1.,0.,0.],[0.,0.,0.]]),
                         a=np.zeros((2,3))),'ok',2.))
    return job


def test_replan_in_flight_and_vio_cut(scene):
    a,m,n=scene
    a.pending=candidate()
    a.sent=.01
    a.tick(.04,m,n)
    assert m.egoRef is not None and not m.tofBrake
    assert a.seq==1 and a.active
    m.fault=.05
    a.tick(.06,m,n)
    assert m.egoRef is None and a.state=='relock'


def test_stale_sample_brakes(scene):
    a,m,n=scene
    a.tick(.25,m,n)
    assert m.tofBrake and m.speedGuard==0 and m.egoRef is None
    assert m.status[-1][1]=='ego_brake'


def test_late_solution_rejected(scene):
    a,m,n=scene
    a.pending=candidate()
    a.sent=-.25
    a.tick(.04,m,n)
    assert a.seq==0 and m.egoRef is None


def test_old_result_does_not_follow_new_leg(scene):
    a,m,n=scene
    a.pending=candidate()
    a.sent=0.
    m.leg(.03,1)
    a.tick(.05,m,n)
    assert a.seq==0 and m.egoRef is None
    m.startReturn(.09,0)
    assert m.stage=='home' and m.finalLeg
    assert np.allclose(m.goal,m.home)


def test_immediate_box_and_unfinished_search(scene):
    a,m,n=scene
    a.pending=Future()
    a.sent=0.
    a.dynamic=np.array([[.45,0.]])
    a.tick(.04,m,n)
    assert m.tofBrake and m.speedGuard==0 and m.egoRef is None


def test_sample_time_clamped():
    path=candidate().result()[0]
    for stamp,x in [(-2.,0.),(1.5,1.5),(10.,3.)]:
        assert np.allclose(ego.samplePath(path,stamp,'p'),[x,0.])


def test_clipped_face_does_not_accelerate_track():
    a=ego.EchoMap(np.array([[4.,1.]]))
    raw=np.array([[1.,0.],[1.,.14],[1.,.21]])
    for i in range(6):
        a.update(i*.08,np.zeros(2),raw)
    partial=raw[:2]-np.array([0.,.16])
    a.update(.48,np.zeros(2),partial,np.array([True,False]))
    c,=a.tracks
    assert np.allclose(c['vel'],0.)
    assert np.allclose(c['samples'][-1][1].min(0),[.98,-.14])


def test_projection_identifies_cut_face():
    from perception.rmuc2027_tmf8829 import Sensor
    from navigation.rmuc2027_avoid import project
    dep=np.zeros((32,32))
    dep[16,[0,12,31]]=1.
    cloud,_,edge=project(Sensor(None),dep,np.zeros(3),np.eye(3),0.,edges=True)
    assert len(cloud)==3 and edge.tolist()==[True,False,True]


def test_first_view_after_stop_is_only_a_proposal():
    from scripts.rmuc2027_braking import MovingMap, TimedNavigator
    m=WaypointMission(preset())
    m.stage,m.since,m.stop='settle',5.,5.
    m.fault,m.scanAt,m.firstFrame=4.,4.25,4.3
    n=TimedNavigator(None,None)
    n.reset()
    n.lastFlow=n.lastAlt=5.1
    w=MovingMap(SimpleNamespace(submit=lambda *args:Future()),None,[])
    c=n.snapshot(5.1,np.eye(3))
    w.send(5.13,c,None,m,n)
    w.job[0].set_result(dict(ok=True,reason='ok',support=440,residual=.58,
                             pose=c[1]+[.34,0.,0.,0.,0.,0.]))
    w.poll(5.2,m,n)
    assert w.events[-1]['proposal_only'] and not m.crossChecked
    assert np.allclose(n.pos,c[1][:3])
    n.yawOffset+=.65
    n.lastFlow=n.lastAlt=5.8
    c=n.snapshot(5.8,np.eye(3))
    w.send(5.84,c,None,m,n)
    assert w.job[3]
    w.job[0].set_result(dict(ok=True,reason='ok',support=500,residual=.4,
                             pose=c[1]+[.27,0.,0.,0.,0.,0.]))
    w.poll(5.9,m,n)
    assert w.events[-1]['reason']=='flow_disagreement' and not m.crossChecked
    assert np.allclose(n.pos,c[1][:3])



@pytest.mark.parametrize('reason,manual,lane,point,cap',[
    ('goal',True,1.,1.,.44), ('goal',True,.48,1.,.18),
    ('goal',True,1.,.26,0.), ('goal',False,1.,1.,.18), ('start',True,1.,1.,.18)])
def test_only_distant_goal_on_manual_final_approach_can_creep_faster(scene,reason,manual,lane,point,cap):
    a,m,n=scene
    m.stage,m.finalLeg,m.returning,m.customBoxes='home',True,True,manual
    n.vel[:]=0.
    a.tick(.01,m,n,(np.empty((0,2)),np.array([lane])))
    a.pending=Future()
    a.pending.set_result((None,reason,4.))
    a.sent=.02
    a.dynamic=np.array([[point,0.]])
    a.tick(.04,m,n)
    assert m.speedGuard==pytest.approx(cap)
    assert bool(m.tofBrake)==(cap==0.)


@pytest.mark.parametrize('side',[-1,1])
def test_replan_widens_far_shadow_only_on_chosen_side(side):
    origin = np.array([.9,1.])
    unit = np.array([-.6,.8])
    normal = np.array([.8,.6])
    cloud = origin+np.array([[.72,0.],[1.,.04],[1.28,-.04]])@np.stack([unit,normal])
    previous = dict(p=np.array([origin,origin+unit+side*normal]))
    base = ego.shadowVolume(cloud,origin,unit,3.76,previous)
    padded = ego.shadowVolume(cloud,origin,unit,3.76,previous,ego.energySweep(2.42))
    np.testing.assert_allclose(padded[:len(base)],base)
    extra = padded[len(base):]-origin
    assert (extra@unit).min()==pytest.approx(.72+.56)
    assert (extra@(side*normal)).min()>.5
    assert (extra@(side*normal)).max()==pytest.approx(((base-origin)@(side*normal)).max()+.14)

@pytest.mark.parametrize('pos,slow', [((.3,0.),True), ((1.,.4),False), ((1.1,0.),False)])
def test_manual_lag_only_retimes_along_path(pos,slow):
    path = candidate().result()[0]
    path['v'][:] = [1.,0.,0.]
    age = ego.legClock(path,1.,.04,np.array(pos))
    assert age==pytest.approx(.964 if slow else 1.)


@pytest.mark.parametrize('last,dock,near,cap',[
    (True,True,False,.44),(False,True,False,.18),(True,False,False,.18),(True,True,True,0.)])
def test_explicit_dock_keeps_close_range_brake(scene,last,dock,near,cap):
    a,m,n=scene
    n.vel[:]=0.
    m.customBoxes=True
    m.home=m.goal.copy() if dock else m.goal+[.1,0.]
    m.index=len(m.points)-1 if last else len(m.points)-2
    a.tick(.01,m,n,(np.empty((0,2)),np.array([1.])))
    a.pending=Future()
    a.pending.set_result((None,'goal',4.))
    a.sent=.02
    a.dynamic=np.array([[.26 if near else 1.,0.]])
    a.tick(.04,m,n)
    assert m.speedGuard==pytest.approx(cap)
    assert bool(m.tofBrake)==near


@pytest.mark.parametrize('manual',[True,False])
def test_manual_boxes_share_stopping_margin_with_planner(scene,manual):
    a,m,n=scene
    m.customBoxes=manual
    a.tick(.01,m,n,(np.empty((0,2)),np.empty(0)))
    vmax=2.295 if manual else ego.cruise_limit()
    assert m.speedGuard==pytest.approx(vmax)
    assert .25*vmax+vmax**2/7.2<=1.55+1e-9
    m.speed=3.375
    a.pool=SimpleNamespace(submit=lambda *args: args[-1])
    a.request(.03,m,n,m.goal)
    assert a.pending==pytest.approx(vmax)
    a.pending=None


def test_long_bypass_keeps_join_and_speed_limit():
    t = np.arange(0.,6.01,.04)
    p = np.column_stack((t*.6,np.zeros((len(t),2))))
    path = dict(t=t,p=p,v=np.tile([.6,0.,0.],(len(t),1)),a=np.zeros_like(p))
    cruise = ego.cruiseMiddle(path,1.1)
    assert cruise['t'][-1]<t[-1] and np.all(np.diff(cruise['t'])>0.)
    assert cruise['p'] is p
    assert cruise['v'][:,0].max()<=1.1
    for key in ('v','a'):
        np.testing.assert_allclose(cruise[key][[0,-1]],path[key][[0,-1]],atol=1e-8)
    assert ego.cruiseMiddle(path,.64) is path


@pytest.mark.parametrize('block',[None,'cad','echo','range','bend'])
def test_nonzero_terminal_speed_needs_clear_approach(scene,block):
    planner,m,n = scene
    m.customBoxes,m.speed = True,3.375
    planner.pending=candidate()
    planner.pending.result()[0]['v'][-1,0]=.93
    planner.sent=.01
    planner.tick(.04,m,n)
    assert planner.path is not None
    planner.block=np.array([.75,0.])
    planner.last=2.2
    planner.clear=lambda p,g: block!='cad'
    n.pos[0]=2.18
    if block=='echo':
        planner.dynamic=np.array([[2.50,.34]])
    if block=='range':
        planner.nearest=.70
    if block=='bend':
        n.vel[:2]=[0.,.9]
    planner.tick(2.21,m,n)
    assert (m.egoRef is None)==(block is None)
    assert (planner.path is None)==(block is None)


def test_retime_turn_keeps_geometry_and_accounts_for_drag():
    path = dict(t=np.array([0.,.5,1.]),p=np.eye(3),
                v=np.array([[.75,0.,0.],[2.,0.,0.],[0.,0.,0.]]),
                a=np.array([[1.,.5,0.],[2.,2.6,0.],[0.,0.,0.]]))
    adjusted = ego.retimeTurn(path)
    assert adjusted['p'] is path['p']
    scale = 1./adjusted['t'][-1]
    assert .6<scale<1.
    assert np.linalg.norm(.94*adjusted['a']+1.2*adjusted['v'],axis=1).max()<=3.50
    np.testing.assert_allclose(adjusted['v'],path['v']*scale)
    np.testing.assert_allclose(adjusted['a'],path['a']*scale**2)
    assert ego.retimeTurn(adjusted) is adjusted


def test_custom_lateral_padding_is_local_to_midcourse():
    a=np.array([1.,-1.])
    b=np.array([1.,2.])
    cloud=np.array([[1.,-.85],[1.,0.],[1.,1.8],[1.8,.6]])
    enlarged=ego.lateralClearance(cloud,a,b)
    np.testing.assert_equal(enlarged[:len(cloud)],cloud)
    np.testing.assert_allclose(np.sort(enlarged[len(cloud):,0]),[.79,.86,.93,1.07,1.14,1.21])
    np.testing.assert_allclose(enlarged[len(cloud):,1],0.)
    assert ego.lateralClearance(cloud,a,a) is cloud


@pytest.mark.parametrize('offset,lane,final,expect', [
    (.5,False,True,False), (.34,False,True,True), (.5,True,True,True), (.5,False,False,True)])
def test_survey_dock_sweep_keeps_brake_and_unmatched_echoes(scene,offset,lane,final,expect):
    a,m,n=scene
    m.stage='home'
    m.finalLeg=final
    m.surveyDirect=True
    m.goal=m.approach=np.array([3.,0.])
    a.sweep=ego.cKDTree(np.array([[1.,offset],[1.1,offset]]))
    cloud=np.array([[1.,offset],[1.1,offset],[2.,-.6],[2.,-.7]])
    raw=np.array([.16]) if lane else np.empty(0)
    a.tick(.02,m,n,(cloud,raw,np.array([False,True,False,False]),.02))
    assert bool((a.dynamic[:,1]>0).any())==expect
    assert (a.dynamic[:,1]<0).any()
    assert m.tofBrake==lane
