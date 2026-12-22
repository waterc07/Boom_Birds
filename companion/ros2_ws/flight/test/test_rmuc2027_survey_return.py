"""固定观测返航与常规航线的前视速度融合。"""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts.rmuc2027_realtime import TimedNavigator
from rmuc2027_station.mission_plan import survey_plan
from mission.rmuc2027_waypoints import WaypointMission


@pytest.mark.parametrize("scene", ["base","outpost"])
def test_survey_return_keeps_tag_position_and_uses_new_camera_updates(scene):
    mission=WaypointMission(dict(survey_plan(scene),observe=scene))
    nav=TimedNavigator(None,None)
    origin=nav.pos.copy()
    mission.stage='out'
    mission.updateVioPolicy(nav)
    assert not nav.returnVio and not nav.recoveredVio
    mission.startReturn(5.,-1)
    mission.updateVioPolicy(nav)
    assert nav.returnVio and nav.recoveredVio
    for i in range(5):
        t=5.+i*.05
        nav.lastTag=t
        snapshot=nav.snapshot(t,np.eye(3))
        state=dict(t=t,current=True,initialized=True,fresh=i<4,epoch=0,zupt=False,
                   x=i*.004,y=0.,z=0.,qx=0.,qy=0.,qz=0.,qw=1.,vx=.08,vy=0.,vz=0.,updates=i+1)
        assert nav.accept(t+.04,snapshot,state)
        assert nav.vioReady==(i==3)
    assert nav.tagVelocityUpdates==3 and 0.<nav.vel[0]<.08
    np.testing.assert_array_equal(nav.pos,origin)
    mission.stage='align'
    mission.updateVioPolicy(nav)
    assert not nav.returnVio and not nav.recoveredVio


def test_ordinary_flight_does_not_inherit_observation_policy():
    mission=WaypointMission(survey_plan("base"))
    nav=TimedNavigator(None,None)
    mission.startReturn(5.,-1)
    mission.updateVioPolicy(nav)
    assert not nav.returnVio and not nav.recoveredVio


@pytest.mark.parametrize('survey,guarded,features',[(True,True,285),(False,True,50),(True,False,50)])
def test_only_seeded_survey_changes_tracker_budget(tmp_path,monkeypatch,survey,guarded,features):
    from types import SimpleNamespace
    from scripts import rmuc2027_realtime as realtime
    source=tmp_path/'estimator_config.yaml'
    raw=('try_zupt: 1\nfi_max_dist: 10.\nnum_pts: 170\nmin_px_dist: 15\n'
         'fast_threshold: 12\ninit_max_features: 50\nmax_clones: 11\n')
    source.write_text(raw)
    monkeypatch.setattr(realtime,'sihConfig',lambda folder:source)
    monkeypatch.setattr(realtime,'SeedVio',lambda exe,path,logs:SimpleNamespace(initial=path))
    vio=realtime.configure(tmp_path,'sim',guarded,survey=survey)
    assert f'init_max_features: {features}\n' in vio.initial.read_text()
    initial=vio.initial.read_text()
    if survey and guarded:
        assert 'num_pts: 285\nmin_px_dist: 10\n' in initial and 'max_clones: 11\n' in initial
    else:
        assert 'max_clones: 11\n' in initial
    assert source.read_text()==raw


@pytest.mark.parametrize('survey,stage,holding,rate',[
    (True,'home',True,1.25),(True,'home',False,1.85),
    (True,'out',True,1.85),(False,'home',True,1.85)])
def test_slew_after_turn_to_dock(survey,stage,holding,rate):
    plan=survey_plan("base")
    if survey:
        plan['observe']='base'
    mission=WaypointMission(plan)
    mission.stage,mission.holdAngle=stage,holding
    target=mission.commandYaw+2.
    for i in range(1,11):
        mission.slewYaw(i*.05,target)
    assert mission.turnRate==pytest.approx(rate)


@pytest.mark.parametrize('final,rtl,rate',[(False,None,1.85),(True,None,1.85),(False,1.,1.85)])
def test_survey_ordinary_slew_before_dock_hold(final,rtl,rate):
    mission=WaypointMission(dict(survey_plan('outpost'),observe='outpost'))
    mission.finalLeg,mission.rtlAt=final,rtl
    mission.startReturn(0.,-1)
    target=mission.commandYaw+2.
    for i in range(1,11):
        mission.slewYaw(i*.05,target)
    assert mission.turnRate==pytest.approx(rate)


def slipCase():
    mission=WaypointMission(dict(survey_plan('outpost'),observe='outpost'))
    mission.stage='out'
    mission.holdAngle=True
    mission.inside=4.6
    nav=TimedNavigator(None,None)
    return mission,nav


def slipped(m,n,i,*,speed=.22,flow=.03,age=0.,vz=.01,fresh=True,duplicate=False):
    t=5+i*.04
    n.lastAlt=n.lastFlow=n.lastFix=t-age
    obs=dict(velocity_flu=[flow,0.],quality=150)
    state=dict(current=True,fresh=fresh,updates=1 if duplicate else i+1,epoch=n.epoch,vx=speed,vy=0.)
    return m.surveyRestart(t,n,state,obs,np.eye(3),vz)


@pytest.mark.parametrize("bad",[dict(speed=.13),dict(flow=.2),dict(speed=np.nan),
                               dict(age=.1),dict(vz=None),dict(fresh=False),dict(duplicate=True)])
def test_restart_requires_consistent_stationary_evidence(bad):
    m,n=slipCase()
    for i in range(10):
        assert not slipped(m,n,i,**bad)
    assert m.surveySlip is None


def test_late_slip_only_waits_for_the_original_evidence():
    m,n=slipCase()
    assert not m.waitSurveyReset(4.99)
    assert not slipped(m,n,0)
    assert not m.waitSurveyReset(5.)
    for i in range(1,5):
        assert not slipped(m,n,i)
        assert m.waitSurveyReset(5+i*.04)
    assert slipped(m,n,5)
    m.resetSurveyVio(5.24,n)
    assert not m.waitSurveyReset(5.24)
    assert [s[1] for s in m.status]==['survey_vio_wait','survey_vio_slip','survey_vio_reset']


def test_late_slip_clears_on_recovery_and_never_extends_twice():
    m,n=slipCase()
    for i in range(2):
        slipped(m,n,i)
    assert m.waitSurveyReset(5.04)
    slipped(m,n,2,speed=.05)
    assert not m.waitSurveyReset(5.08)
    for i in range(3,9):
        slipped(m,n,i)
    assert not m.waitSurveyReset(5.32)
    assert not m.waitSurveyReset(5.5)


def test_survey_slip_resets_once_without_erasing_world_anchor():
    m,n=slipCase()
    for i in range(5):
        assert not slipped(m,n,i)
    assert slipped(m,n,5)
    n.prev=n.ref=n.local=object()
    n.vioReady=True
    n.lastCoupled=5.1
    n.streak=9
    n.motionWindow.append((5.1,None,None,None))
    anchor=n.pos.copy()
    m.resetSurveyVio(5.24,n)
    assert n.epoch==1 and n.locked and not n.vioReady and n.lastCoupled<0 and not n.motionWindow
    assert n.prev is n.ref is n.local is None
    np.testing.assert_array_equal(n.pos,anchor)
    assert n.lastFlow==n.lastAlt==n.lastFix==5.2
    assert m.resetAt is None
    for i in range(7,14):
        assert not slipped(m,n,i)
    assert m.surveyReady is None
    n.vioReady=True
    n.lastCoupled=5.53
    assert not slipped(m,n,14)
    assert [x[1] for x in m.status]==['survey_vio_slip','survey_vio_reset','survey_vio_ready']


@pytest.mark.parametrize('hover,ready,first_good',[(True,True,0),(False,True,1),(True,False,1)])
def test_reject_only_one_isolated_hover_jump(hover,ready,first_good):
    n=TimedNavigator(None,None)
    n.surveyHover,n.vioReady,n.locked=hover,ready,True
    n.lastDown=n.lastFlow=n.lastAlt=n.lastCoupled=n.lastFix=1.
    obs=dict(velocity_flu=np.array([.55,0]),quality=200,distance=np.nan,tag=None)
    n.processDown(1.04,obs,np.eye(3),[0.,0.,9.80665])
    assert n.goodFlow==first_good
    if not first_good:
        assert n.lastFlow==1. and n.flowRejectedAt==1.04
        assert np.linalg.norm(n.vel)==0
    n.processDown(1.08,obs,np.eye(3),[0.,0.,9.80665])
    assert n.goodFlow==first_good+1 and n.lastFlow==1.08
    assert n.vel[0]>.16
