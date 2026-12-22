"""受阻时只能用后一批回波重试，滚动换轨失败不能反复刹停。"""
from concurrent.futures import Future
from contextlib import ExitStack, nullcontext
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_avoid import Avoidance
from navigation import rmuc2027_dynamic as ego
from mission.rmuc2027_waypoints import WaypointMission


def echo(x):
    return np.array([[x,0.],[x,.09]]),np.array([x])


CLEAR = np.empty((0,2)),np.empty(0)


class Immediate:
    def submit(self, f, *args):
        job = Future()
        job.set_result(f(*args))
        return job


def route():
    plan = dict(name='避障重试', fault=0, gap=2.2, manual=True, moving=2,
                points=[dict(x=x,y=0.,h=.58,hold=0.,speed=1.2) for x in (4.,6.)])
    m = WaypointMission(plan)
    m.leg(0.,0)
    m.turning = False
    nav = SimpleNamespace(pos=np.array([0.,0.,m.targetZ]),vel=np.zeros(3),yaw=0.)
    return m, nav


def events(m,key):
    return [x for _,k,x in m.status if k==key]


def curve():
    return dict(p=np.array([[0.,0.,2.4],[.6,1.,2.4],[4.,0.,2.4]]),t=np.array([0.,1.,3.]),
                v=np.array([[0.,1.,0.],[1.,0.,0.],[0.,0.,0.]]),a=np.zeros((3,3)))


@pytest.fixture
def planner(tmp_path,monkeypatch):
    m,n = route()
    monkeypatch.setattr(ego,'Planner',lambda **_:nullcontext())
    monkeypatch.setattr(ego,'crossSection',lambda *_:np.empty((0,2)))
    with ExitStack() as stack:
        a=ego.OnlinePlanner(tmp_path,tmp_path,stack,m.targetZ,arena=object(),includeSweep=False)
        a.pool=Immediate()
        a.calls=[]
        def solve(start,velocity,goal,cloud,vmax):
            a.calls.append((start,cloud))
            ok=len(a.calls)==getattr(a,'accept',None)
            return (curve() if ok else None,'ok' if ok else 'rejected',8.)
        a.solve=solve
        yield a,m,n


def test_local_retry_uses_new_echo_and_holds_until_stopped():
    m,n = route()
    clouds=[]
    def solve(start,goal,z,cloud):
        clouds.append(cloud.copy())
        return [] if len(clouds)==1 else [np.array([.7,.65])]
    a=Avoidance(SimpleNamespace(route=solve), Immediate())
    a.tick(.1,m,n,echo(1.))
    assert m.rtlAt is None and m.tofBrake
    a.tick(.16,m,n,echo(1.4))
    assert len(clouds)==1
    a.tick(1.2,m,n)
    assert a.status=='stale'
    n.vel[0]=.25
    a.tick(1.24,m,n,echo(1.4))
    assert m.tofBrake and len(clouds)==1
    n.vel[0]=0.
    a.tick(1.3,m,n,echo(1.4))
    assert len(clouds)==2 and np.all(clouds[1][:,0]==1.4)
    assert m.rtlAt is None and m.bypass is not None
    assert events(m,'tof_retry')==['2/3'] and events(m,'tof_resumed')==['path']


@pytest.mark.parametrize('attempt',[2,3,None])
def test_ego_stopped_retry_and_limit(planner,attempt):
    a,m,n = planner
    a.accept=attempt
    for i in range(attempt or 3):
        t=.1+i*1.2
        a.tick(t,m,n,echo(1.5+.15*i))
        assert len(a.calls)==i+1
        a.tick(t+.05,m,n,echo(1.5+.15*i))
        if i+1==attempt:
            assert not m.tofBrake and m.egoRef is not None and m.rtlAt is None
            assert events(m,'ego_resumed')==['path']
            break
        assert m.tofBrake and m.speedGuard==0. and m.egoRef is None
        if i<2:
            assert m.rtlAt is None
        for j in range(10):
            a.tick(t+.11+.09*j,m,n,echo(1.5+.15*i))
        assert len(a.calls)==i+1
    assert events(m,'ego_retry')==['2/3','3/3'][:(attempt or 3)-1]
    assert not np.array_equal(a.calls[0][1],a.calls[1][1])
    if attempt is None:
        assert events(m,'rtl_requested')==['ego_blocked'] and m.rtlAt is not None


def test_ego_sensor_loss_cannot_consume_retries(planner):
    a,m,n=planner
    a.tick(.1,m,n,echo(1.4))
    a.tick(.15,m,n,echo(1.4))
    a.tick(1.25,m,n)
    assert m.tofBrake and len(a.calls)==1 and not events(m,'ego_retry')
    a.tick(2.20,m,n)
    assert m.tofBrake and events(m,'rtl_requested')==['ego_blocked']


def test_ego_rejected_replacement_keeps_safe_path(planner):
    a,m,n=planner
    a.accept=1
    a.tick(.10,m,n,echo(1.5))
    a.tick(.16,m,n,echo(1.5))
    keep=a.path
    assert keep is not None
    a.request(.20,m,n,m.goal)
    a.tick(.25,m,n,echo(1.5))
    assert a.path is keep and not m.tofBrake and m.egoRef is not None
    assert not events(m,'ego_attempt_failed') and not events(m,'ego_retry')


def test_ego_clear_and_separate_encounter(planner):
    a,m,n=planner
    a.tick(.1,m,n,echo(1.5))
    a.tick(.15,m,n,echo(1.5))
    # 只要旧轨迹仍占道，空图不准放行。
    for t in [.22,.29,.36,.43]:
        a.tick(t,m,n,CLEAR)
        assert m.tofBrake
    for t in [1.8,1.86,1.92]:
        a.tick(t,m,n,CLEAR)
        assert m.tofBrake
    a.tick(1.98,m,n,CLEAR)
    assert not m.tofBrake and a.retry.failures==1
    a.tick(2.02,m,n,echo(1.5))
    a.tick(2.08,m,n,echo(1.5))
    assert a.retry.failures==2
    for t in [3.8,3.86,3.92,3.98]:
        a.tick(t,m,n,CLEAR)
    n.pos[0]=1.0
    a.tick(4.04,m,n,CLEAR)
    a.tick(4.10,m,n,echo(2.5))
    a.tick(4.16,m,n,echo(2.5))
    assert a.retry.failures==1 and m.rtlAt is None


def test_ego_retry_survives_brief_vio_loss_and_new_leg(planner):
    a,m,n=planner
    a.tick(.1,m,n,echo(1.5))
    a.tick(.15,m,n,echo(1.5))
    m.fault,m.stage=.2,'brake'
    a.tick(.2,m,n,echo(.35))
    assert m.tofBrake and not m.egoActive
    m.restored,m.stage=.5,'out'
    a.tick(.5,m,n,echo(1.5))
    assert a.retry.failures==1 and len(a.calls)==1
    m.leg(.6,1)
    a.tick(.6,m,n,echo(1.5))
    assert a.retry.failures==0 and len(a.calls)==2


def test_ego_discards_pending_job_on_pose_clear(planner):
    a,m,n=planner
    job=Future()
    a.pool=SimpleNamespace(submit=lambda *_:job)
    a.tick(.1,m,n,echo(1.5))
    assert a.pending is job and a.map.tracks
    a.clearHistory()
    assert job.cancelled() and a.pending is None and not a.map.tracks and not a.dynamic.size
    a.tick(.14,m,n)
    assert m.tofBrake and a.status=='stale' and m.egoRef is None


def test_ego_expired_job_and_early_operator_return(planner):
    a,m,n=planner
    job=Future()
    a.pool=SimpleNamespace(submit=lambda *_:job)
    a.tick(.1,m,n,echo(1.5))
    a.tick(.35,m,n,echo(1.5))
    assert job.cancelled() and a.pending is None and m.tofBrake
    assert events(m,'ego_attempt_failed')==['1/3 expired']
    m.rtlAt=.36
    a.tick(1.4,m,n,echo(1.5))
    assert not events(m,'ego_retry') and m.rtlAt==.36


def test_ego_retry_discards_old_pose_but_keeps_budget(planner):
    a,m,n=planner
    a.tick(.1,m,n,echo(1.5))
    a.tick(.15,m,n,echo(1.5))
    a.clearHistory()
    assert a.retry.failures==1 and a.retry.remaining is None
    a.tick(.2,m,n,echo(1.5))
    assert m.tofBrake and len(a.calls)==1
    a.tick(1.23,m,n,echo(1.6))
    a.tick(1.29,m,n,echo(1.6))
    assert a.retry.failures==2 and events(m,'ego_retry')==['2/3']


def test_ego_unconfirmed_echo_stops_without_planning_into_empty_cloud(planner):
    a,m,n=planner
    near=np.array([[.2,0.]]),np.array([.2])
    for i in range(27):
        a.tick(.1*i,m,n,near)
        if m.rtlAt is not None:
            break
        assert m.tofBrake and m.egoRef is None
    assert m.rtlAt is not None and len(a.calls)==0
    assert events(m,'ego_retry')==['2/3','3/3']
    assert events(m,'rtl_requested')==['ego_blocked']


@pytest.mark.parametrize('direct,locked,offset,near,keep', [
    (True,True,.55,False,False), (False,True,.55,False,True),
    (True,False,.55,False,True), (True,True,.33,False,True), (True,True,.55,True,True)])
def test_direct_return_sweep_requires_clear_lane_and_map_lock(planner,direct,locked,offset,near,keep):
    a,m,n=planner
    m.stage,m.finalLeg,m.returning,m.directReturn='home',True,True,direct
    m.goal=np.array([3.,0.])
    n.locked=locked
    sweep=np.array([[1.,offset],[1.1,offset]])
    a.sweep=ego.cKDTree(sweep)
    a.surface=sweep.copy()
    cloud=np.vstack((sweep,[[2.,-.65],[2.,-.72]]))
    lane=np.array([.16]) if near else np.empty(0)
    a.tick(.1,m,n,(cloud,lane,np.array([False,True,False,False]),.1))
    assert bool((a.dynamic[:,1]>0).any())==keep
    assert (a.dynamic[:,1]<0).any() and np.array_equal(a.surface,sweep)
    assert m.tofBrake==near


def test_direct_return_keeps_previous_obstacle_and_new_near_echo(planner):
    a,m,n=planner
    m.stage,m.finalLeg,m.returning,m.directReturn='home',True,True,True
    m.goal=np.array([3.,0.])
    n.locked=True
    sweep=np.array([[1.,.55],[1.1,.55]])
    a.sweep=ego.cKDTree(sweep)
    a.surface=sweep.copy()
    # 同一位置附近已有跟踪记录，不能因本次扫掠体去重抹掉。
    a.map.update(.01,n.pos[:2],sweep)
    a.tick(.08,m,n,(sweep,np.empty(0)))
    assert len(a.map.tracks)==1 and a.map.tracks[0]['t']==.01
    a.tick(.10,m,n,echo(.2))
    assert m.tofBrake and m.egoRef is None and a.nearest==.2


@pytest.mark.parametrize('case,keep',[
    ('clear',False),('final',False),('near',True),('active',True),
    ('future',True),('unlocked',True),('rtl',True),('blocked_dock',True)])
def test_two_leg_sweep_requires_clear_approach_and_dock(planner,case,keep):
    a,m,n=planner
    m.stage,m.returning,m.finalLeg,m.directReturn='home',True,case=='final',False
    m.home=m.goal=np.array([3.,0.])
    m.approach=np.array([.2,.6 if case=='blocked_dock' else 0.])
    n.locked=case!='unlocked'
    if case=='rtl':
        m.rtlAt=.01
    a.tick(.02,m,n,CLEAR)
    if not m.finalLeg:
        a.active=case=='active'
        a.path=curve()
        a.path['p'][:,:2]=[[0.,0.],[1.,.55] if case=='future' else [.1,0.],[.2,0.]]
        a.begin=a.sentAtStart=a.lastTrack=.02
        a.lagReported=False
    side=np.array([[1.,.55],[1.1,.55]])
    a.sweep=ego.cKDTree(side)
    a.surface=side.copy()
    lane=np.array([.16]) if case=='near' else np.empty(0)
    a.tick(.08,m,n,(side,lane))
    assert bool(a.map.tracks)==keep


@pytest.mark.parametrize('case,keep',[
    ('final',False),('waiting',True),('transit',True),('unlocked',True),
    ('blocked',True),('near',True),('active',True)])
def test_rtl_sweep_only_after_confirmed_final_approach(planner,case,keep):
    a,m,n=planner
    m.stage,m.returning,m.finalLeg='home',True,case!='transit'
    m.rtlAt,m.rtlBrake=.01,None if case=='waiting' else .02
    m.home=m.goal=m.approach=np.array([3.,0.])
    n.locked=case!='unlocked'
    a.tick(.04,m,n,CLEAR)
    a.active=case=='active'
    d=.3 if case=='blocked' else .55
    side=np.array([[1.,d],[1.1,d]])
    a.sweep=ego.cKDTree(side)
    a.surface=side.copy()
    lane=np.array([.14]) if case=='near' else np.empty(0)
    a.tick(.08,m,n,(side,lane))
    assert bool(a.map.tracks)==keep
    if case=='near':
        assert m.tofBrake


def dock_approach():
    plan=dict(name='fixed',fault=0,gap=2.2,points=[dict(x=3.,y=0.,h=.65,speed=1.6,hold=0.)])
    m=WaypointMission(plan)
    m.startReturn(0.,-1)
    n=SimpleNamespace(pos=np.r_[m.home+[.06,0.],m.cruise],vel=np.zeros(3),
            yaw=m.homeYaw-2.5,locked=True,lastTag=14.8,lastFlow=14.8,lastAlt=14.8,lastCoupled=14.8)
    m.egoActive,m.egoRef=True,object()
    m.dockTurn(10.,n)
    m.egoActive,m.egoRef=False,None
    m.holdAngle=m.finalLeg=True
    return m,n


def test_dock_rotation_after_detour():
    m,n=dock_approach()
    m.step(14.8,n,True,True,.65)
    end=m.dockTurnUntil
    assert 15.<end<=18. and m.homeTimeout==15.
    for t in np.arange(14.84,end-.2,.06):
        n.lastTag=n.lastFlow=n.lastAlt=t
        m.step(t,n,True,True,.65)
        assert m.dockTurnUntil==end and m.stage=='home'
    n.yaw=m.homeYaw
    m.step(t+.02,n,True,True,.65)
    assert m.stage=='align' and len(events(m,'dock_turn_until'))==1


@pytest.mark.parametrize('case',['timeout','no_ego','moving','unlocked','late','tag','alt','flow',
                                 'offset','motion','brake','not_turning','control'])
def test_dock_turn_cannot_extend_search(case):
    m,n=dock_approach()
    if case=='no_ego':
        m.dockDetour=False
    if case=='moving':
        m.moving=True
    if case=='not_turning':
        m.holdAngle=False
    if case!='late':
        m.step(14.8,n,True,True,.65)
    t=18.01 if case=='timeout' else 15.04
    n.lastTag=n.lastFlow=n.lastAlt=t
    if case in ('tag','alt','flow'):
        setattr(n,'last'+case.title(),t-.30)
    if case=='offset':
        n.pos[0]+=.05
    if case=='motion':
        n.vel[0]=.2
    m.tofBrake=case=='brake'
    n.locked=case!='unlocked'
    m.step(t,n,True,case!='control',.65)
    assert m.stage=='abort'
    if case in ('no_ego','moving','not_turning','late'):
        assert m.dockTurnUntil is None


@pytest.mark.parametrize('again',[True,False])
def test_side_echo_does_not_refresh_obscured_blocker(planner,again):
    a,m,n=planner
    a.tick(.10,m,n,echo(1.5))
    a.tick(.15,m,n,echo(1.5))
    side=np.array([[1.1,1.4],[1.1,1.55]]),np.empty(0)
    for t in np.arange(.20,1.60,.05):
        a.tick(t,m,n,side)
        assert m.tofBrake and a.retry.failures==1 and len(a.calls)==1
    if again:
        a.tick(1.61,m,n,echo(1.5))
        assert events(m,'ego_retry')==['2/3'] and len(a.calls)==2
    else:
        for t in [1.80,1.85,1.90,1.95]:
            a.tick(t,m,n,side)
        assert not m.tofBrake and not events(m,'ego_retry') and len(a.calls)==1
