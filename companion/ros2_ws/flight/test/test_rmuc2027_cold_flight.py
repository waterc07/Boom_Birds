"""无位姿盲检索、局部制动与重新对齐。"""
from concurrent.futures import Future
from io import StringIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_cold_flight import ColdFlight
from mission.rmuc2027_guidance import MovingMap, TimedNavigator
from navigation.rmuc2027_navigation import NavigationRuntime, FrontInput, Telemetry
from navigation.rmuc2027_recovery import DockAnchor
from mission.rmuc2027_waypoints import WaypointMission


class Inline:
    def submit(self, fn, *args, **kwargs):
        task = Future()
        task.set_result(fn(*args, **kwargs))
        return task


class Retriever:
    def __init__(self):
        self.calls = []
        self.response = dict(ok=True,reason='ok',score=.92,pose=[2.,-3.,1.9,.5,.01,-.02],
                             support=212,residual=.60)

    def locate(self, rgb, pitch, roll, distance):
        self.calls.append((rgb,pitch,roll,distance))
        return self.response


def fixture(tmp_path, dock=5.):
    anchor=DockAnchor([dock,.8,1.2],1.7,[dock,.8,1.23],[0.,0.,-.02])
    m=WaypointMission(dict(points=[dict(x=9.,y=3.,h=.5,speed=1.56,hold=0.)],
                           moving=True,crossing=True,gap=2.2,fault=1),anchor=anchor)
    n=TimedNavigator(None,None,anchor=anchor)
    pool=Inline()
    mapper=MovingMap(pool,None,[])
    mapper.scanDirection=lambda m,p,**kw: 1.
    log=StringIO()
    cold=ColdFlight(Retriever(),tmp_path,log)
    v=SimpleNamespace(close=lambda:None,pending='old')
    r=NavigationRuntime(mission=m,nav=n,airframe=SimpleNamespace(name='340g',hover=.48),pool=pool,
                        front=FrontInput(),vio=v,mapper=mapper,cold=cold,depth=None)
    m.coldStart=True
    m.started=0.
    m.leg(1.,0)
    m.egoRef=m.egoAim='old'
    n.pos=np.array([dock,4.,2.])
    n.vel=np.array([-.3,.2,.02])
    n.lastAlt=n.lastFlow=n.lastDown=n.lastVio=n.lastTag=n.lastFix=2.
    n.shift[:]=1.
    n.streak=25
    n.vioReady=n.locked=True
    n.local=n.ref=n.tag=n.prev=n.fix='old'
    n.yawOffset=.23
    r.launchPending=False
    r.front.history.append(n.snapshot(2.,np.eye(3)))
    m.beginLoss(2.,n,injected=True)
    return r


def telemetry(t):
    return Telemetry(t,np.eye(3),[[t,0,0,0,0,0,9.80665]],True,True)


def clear(r):
    r.cold.clear(r,telemetry(2.),dict(distance=2.))


@pytest.mark.parametrize('bad', [None,'gap','spike','flow','expired'])
def test_blind_step_needs_consistent_fresh_returns(tmp_path,bad):
    r = fixture(tmp_path)
    clear(r)
    n,c = r.nav,r.cold
    n.vel[:] = 0.
    for i,t in enumerate([2.04,2.08,2.20 if bad=='gap' else 2.12]):
        n.lastFlow = t-(.2 if bad=='flow' else 0.)
        if bad=='expired':
            n.lastAlt = 1.
        distance = 2.55 if i==1 and bad=='spike' else 2.4
        floor = c.relativeFloor(t,n,np.eye(3),np.array([0.,0.,9.80665]),distance)
        assert np.isfinite(floor) == (i==2 and bad is None)
        n.processDown(t,dict(distance=distance,velocity_flu=None,tag=None),np.eye(3),
                      np.array([0.,0.,9.80665]),relativeFloor=floor)
    assert n.vel[2]==pytest.approx(0.)
    assert (n.lastAlt==t)==(bad is None)


def test_cold_clears_history_and_keeps_only_velocity(tmp_path):
    r=fixture(tmp_path)
    old=Future()
    pendingRadar=[1.]
    r.radar=SimpleNamespace(reset=pendingRadar.clear)
    r.mapper.job=(old,)
    r.pending=Future()
    depth=[1.]
    plans=['path']
    r.depth=SimpleNamespace(input=SimpleNamespace(history=depth,controller=SimpleNamespace(
                            clearHistory=plans.clear)))
    velocity=r.nav.vel.copy()
    clear(r)
    n,m=r.nav,r.mission
    assert not pendingRadar
    assert old.cancelled() and r.mapper.job is None and r.pending is None
    assert r.vio.pending is None and n.prev is n.local is n.ref is n.tag is n.fix is None
    assert not n.vioReady and not n.locked and n.streak==0
    assert not depth and not plans and m.egoRef is m.egoAim is None
    assert len(r.front.history)==1 and m.stage=='brake' and not m.flowBypass
    assert n.yawOffset==0. and n.yaw==0. and m.targetZ==0.
    np.testing.assert_allclose(n.pos,0.)
    np.testing.assert_allclose(r.front.history[0][1],0.)
    np.testing.assert_allclose(n.shift,0.)
    np.testing.assert_allclose(n.vel,Rotation.from_euler('z',-.23).apply(velocity))
    event=json.loads(r.cold.stream.getvalue())
    assert event['kind']=='clear' and event['history']==0


def test_blind_flight_does_not_query_map_or_tag_or_start_probe(tmp_path):
    r=fixture(tmp_path)
    clear(r)
    n,m=r.nav,r.mission
    n.vel[:]=0.
    # 空地形对象无 ground()。相对系期间即使标签返回板心附近的位置也不能融合。
    for t in np.arange(2.04,4.60,.04):
        obs=dict(image_t=t,velocity_flu=np.array([0.,0.]),quality=120,distance=2.,
                 tag=np.array([5.05,.8,1.2]))
        now=telemetry(t)
        r.advance(now,obs,outage=m.outageAt(t))
        r.finish(now)
        if t>4.2:
            m.online=True
        assert n.lastTag<0. and n.lastFix<0. and n.lastFlow==n.lastAlt==t
        assert not n.locked and n.tag is None and n.epoch==0
        np.testing.assert_allclose(n.pos,0.,atol=1.e-9)
    assert m.stage=='settle' and not m.crossChecked
    assert not r.cold.retriever.calls


def test_blind_local_motion_at_exposure_is_compensated(tmp_path):
    r=fixture(tmp_path)
    clear(r)
    n,c,m=r.nav,r.cold,r.mission
    c.poll(r,2.04,2.1)
    local=np.array([.3,.4,-.05,.5-np.pi/2,.01,-.02])
    image=np.full((480,640,3),[41,2,87],np.uint8)
    c.send(r,2.04,(2.02,local),image)
    n.pos=local[:3]+[.36,.1,.05]
    n.yaw=local[3]+.10
    n.vel=np.array([1.,0.,0.])
    n.lastAlt=n.lastFlow=2.5
    c.poll(r,2.5,2.12)
    assert len(c.retriever.calls)==1
    rgb,*values=c.retriever.calls[0]
    np.testing.assert_allclose(values,[.01,-.02,2.05])
    np.testing.assert_array_equal(np.load(tmp_path/'global_001.npy'),rgb)
    np.testing.assert_array_equal(rgb,image)
    np.testing.assert_allclose(n.pos,[1.9,-2.64,1.95])
    np.testing.assert_allclose(n.vel,[0.,1.,0.],atol=1.e-9)
    assert n.yawOffset==pytest.approx(np.pi/2) and n.yaw==pytest.approx(.6)
    assert not n.locked and not m.crossChecked and m.restored is None and m.confirm==0
    assert r.mapper.matched and r.mapper.firstYaw==.5 and not r.front.history
    assert r.mapper.events[-1]['source']=='global'
    row=json.loads(c.stream.getvalue().splitlines()[-1])
    assert row['accepted'] and row['stamp']==2.02 and row['sent']==2.04 and row['t']==2.5
    assert [2.5,'global_fix','2.02'] in m.status


@pytest.mark.parametrize('reason,delay,age',[('ambiguous',.3,.01),('expired',2.,.0),
                                            ('expired',.2,.2),('invalid_pose',.1,.0)])
def test_rejection_never_unblocks_local_search_or_anchor(tmp_path,reason,delay,age):
    r=fixture(tmp_path)
    clear(r)
    c=r.cold
    c.poll(r,2.04,2.)
    if reason=='ambiguous':
        c.retriever.response=dict(ok=False,reason=reason,pose=None)
    if reason=='invalid_pose':
        c.retriever.response['pose'][1]=float('nan')
    c.send(r,2.04,(2.02,np.zeros(6)),np.zeros((480,640,3),'u1'))
    r.nav.lastFlow=r.nav.lastAlt=2.04+delay-age
    c.poll(r,2.04+delay,2.)
    assert c.blind and not r.mapper.matched and not r.nav.locked
    np.testing.assert_allclose(r.nav.pos,0.)
    assert r.mapper.events[-1]['reason']==reason
    assert not json.loads(c.stream.getvalue().splitlines()[-1])['accepted']


def test_expired_or_cross_plane_range_ignored(tmp_path):
    r=fixture(tmp_path)
    clear(r)
    c=r.cold
    rgb=np.zeros((480,640,3),'u1')
    c.poll(r,2.03,1.2)
    for stamp in [1.99,2.,2.01,2.05]:
        c.send(r,2.05,(stamp,np.zeros(6)),rgb)
    assert not c.retriever.calls and c.blind


def test_same_observation_different_fields_have_identical_blind_result(tmp_path):
    results=[]
    for dock in [12.,-17.]:
        r=fixture(tmp_path,dock)
        clear(r)
        r.cold.poll(r,2.03,2.)
        r.cold.send(r,2.03,(2.02,np.zeros(6)),np.zeros((480,640,3),'u1'))
        r.cold.poll(r,2.07,2.)
        results.append(r.nav.pos.copy())
    np.testing.assert_array_equal(*results)


@pytest.mark.parametrize("dx,yaw,accepted",[(.01,1.2,True),(.30,1.2,False),(.01,1.4,False),
                                         (.01,.8,False)])
def test_second_view_is_an_independent_search_with_motion_check(tmp_path,dx,yaw,accepted):
    r=fixture(tmp_path)
    clear(r)
    c,m,n=r.cold,r.mission,r.nav
    c.poll(r,2.04,2.)
    rgb=np.zeros((480,640,3),'u1')
    c.send(r,2.04,(2.02,np.zeros(6)),rgb)
    c.poll(r,2.06,2.)
    assert c.checking and not c.blind
    n.lastFlow=n.lastAlt=2.09
    c.poll(r,2.09,2.)
    c.send(r,2.09,(2.07,np.r_[n.pos,.75,0.,0.]),rgb)
    assert len(c.retriever.calls)==1
    c.retriever.response['pose']=[2.+dx,-3.,1.9,yaw,0.,0.]
    c.send(r,2.09,(2.08,np.r_[n.pos,1.2,0.,0.]),rgb)
    n.yaw=1.2
    c.poll(r,2.12,2.)
    assert len(c.retriever.calls)==2
    assert c.checking != accepted
    result=json.loads(c.stream.getvalue().splitlines()[-1])
    assert result['kind']=='verify' and result['accepted']==accepted
    assert m.crossChecked==accepted and not n.locked and not m.confirm
    assert n.pos[0]==pytest.approx(2.+dx if accepted else 2.)
    assert r.mapper.events[-1]['reason']==('ok' if accepted else 'flow_disagreement')


def test_only_continue_forward_probe_on_fresh_locked_navigation(tmp_path):
    r=fixture(tmp_path)
    m,n=r.mission,r.nav
    m.restored=3.
    m.leg(3.,0)
    m.egoRef=m.egoAim=None
    m.course=m.commandYaw=0.
    m.yawRate=0.
    m.arrivalYaw=False
    n.pos=np.array([8.,3.,1.7])
    n.vel=np.array([.29,0.,0.])
    n.yaw=.30
    n.lastFlow=n.lastAlt=n.lastCoupled=3.
    m.continueProbe=m.canContinueProbe(3.05,n)
    assert m.continueProbe and m.reference(3.05)[1]==.36
    m.speedGuard=.12
    assert m.reference(3.05)[1]==.12
    for obj,k,v in [(n,'yaw',.36),(n,'locked',False),(m,'backtrack',True),(m,'coldStart',False),
                    (m,'tofBrake',True),(m,'stage','brake'),(n,'lastFlow',2.85),
                    (n,'lastAlt',2.8),(n,'lastCoupled',2.4),(m,'restored',None),
                    (n,'vel',np.array([-.2,0.,0.])),(m,'rtlAt',3.)]:
        old=getattr(obj,k)
        setattr(obj,k,v)
        assert not m.canContinueProbe(3.05,n),k
        setattr(obj,k,old)


@pytest.mark.parametrize('cold,consistent,narrow',[(True,True,True),(False,True,False),(True,False,False)])
def test_expired_wide_frame_is_discarded_before_one_narrow_retry(tmp_path,cold,consistent,narrow):
    r=fixture(tmp_path)
    clear(r)
    m,n,mapper=r.mission,r.nav,r.mapper
    m.crossChecked=mapper.matched=True
    m.coldStart=cold
    mapper.consistentViews=consistent
    mapper.edges=SimpleNamespace(register=lambda *args,**kw: None)
    for t,wide in [(3.,True),(3.3,not narrow),(3.6,True)]:
        n.lastAlt=n.lastFlow=t
        mapper.send(t,n.snapshot(t,np.eye(3)),None,m,n)
        assert mapper.job[4]==wide
        n.lastAlt=n.lastFlow=t+.25
        mapper.poll(t+.25,m,n)
        assert mapper.events[-1]['reason']=='expired' and not m.confirm and not n.locked


def test_probe_heading_adjustment_stays_inside_relock_gate(tmp_path):
    r=fixture(tmp_path)
    clear(r)
    m,n=r.mission,r.nav
    m.stage='probe'
    m.resetAt=m.mapReadyAt=m.lastTurn=3.
    m.crossChecked=True
    m.confirm=3
    m.scanYaw=3.25-m.sweep
    m.firstFrame=1.
    m.goal=.42*np.array([np.cos(2.89),np.sin(2.89)])
    for key,value in [('crossChecked',False),('mapReadyAt',None),('resetAt',None),
                      ('tofBrake',True),('backtrack',True),('rtlAt',3.),
                      ('scanRetry',(3.,.8)),('confirm',2)]:
        orig=getattr(m,key)
        setattr(m,key,value)
        n.lastFlow=n.lastAlt=n.lastFix=3.
        m.trimProbe(3.03,n)
        assert m.probeTrim==0.,key
        setattr(m,key,orig)
    for key in ['lastFlow','lastAlt','lastFix']:
        n.lastFlow=n.lastAlt=n.lastFix=3.
        setattr(n,key,2.6)
        m.trimProbe(3.03,n)
        assert m.probeTrim==0.
    for t in np.arange(3.03,3.80,.03):
        n.lastFlow=n.lastAlt=n.lastFix=t
        old=m.probeTrim
        m.trimProbe(t,n)
        goal,cap,heading=m.reference(t)
        assert abs(m.probeTrim-old)<.005401 and abs(heading-3.25)<.061
        assert cap<=.285 and np.array_equal(m.goal,goal)
    assert heading==pytest.approx(3.19)
    assert m.scanYaw+m.sweep==pytest.approx(3.25)
    assert not n.locked and not m.restored


def test_dock_measurement_cannot_assist_pending_second_view(tmp_path):
    r=fixture(tmp_path)
    clear(r)
    r.cold.fixedAt=2.03
    n,m=r.nav,r.mission
    n.vel[:]=0.
    measured=np.array([5.05,.8,1.2])
    obs=dict(image_t=2.04,velocity_flu=np.zeros(2),quality=120,distance=2.,tag=measured)
    captured=[]
    n.processDown=lambda t,obs,*a:captured.append(obs['tag'])
    r.advance(telemetry(2.04),obs,outage=m.outageAt(2.04))
    assert captured==[None] and obs['tag'] is measured


@pytest.mark.parametrize('block',[None,'disabled','lock','map','view','restore','flow','range','obstacle','yaw','position'])
def test_depart_after_recovery_only_with_fresh_aids(block):
    m=WaypointMission(dict(moving=2,crossing=True,fault=1,gap=2.2,
                            points=[dict(x=x,y=0.,speed=3.,h=.58,hold=0.) for x in (0.,4.)]))
    m.leg(5.,1)
    m.coldStart=block!='disabled'
    m.crossChecked=block!='view'
    m.fault,m.restored=1.,None if block=='restore' else 4.5
    m.turning,m.course=False,0.
    m.tofBrake=block=='obstacle'
    n=TimedNavigator(None,None)
    n.locked=block!='lock'
    n.pos[:2]=m.origin+[.5 if block=='position' else .08,0.]
    n.vel[:]=0.
    n.yaw=.2 if block=='yaw' else 0.
    n.lastFlow=5.8 if block=='flow' else 5.98
    n.lastAlt=5.86 if block=='range' else 5.98
    n.lastFix=5.74 if block=='map' else 5.87
    n.lastVio=n.lastCoupled=5.4
    assert bool(m.canProbeDeparture(6.,n))==(block is None)


@pytest.mark.parametrize('dx,reason', [(.04,'ok'),(.12,'view_disagreement')])
def test_static_braking_view_conflict_never_shifts_prior_or_unlocks(tmp_path, dx, reason):
    r = fixture(tmp_path)
    m,n,mapper = r.mission,r.nav,r.mapper
    m.stage,m.fault,m.scanYaw = 'settle',1.,0.
    m.waitForMap,m.crossChecked,m.confirm = True,False,0
    mapper.matched = mapper.movingCandidate = True
    mapper.firstCorrection = np.array([-.13,.09,0.,0.])
    mapper.pool = SimpleNamespace(submit=lambda *args: Future())
    n.locked = False
    prior = np.r_[n.pos,.8,0.,0.]
    future = Future()
    future.set_result(dict(ok=True,reason='ok',support=210,residual=.5,
                           pose=prior+np.array([dx,0.,0.,0.,0.,0.])))
    mapper.job = future,(2.,prior,None,n.shift.copy(),None),True,True,True,True
    mapper.poll(2.05,m,n)
    assert mapper.events[-1]['reason']==reason
    np.testing.assert_array_equal(n.pos,prior[:3])
    assert not n.locked and not m.confirm and n.verifiedPoseAt<0.
    assert m.crossChecked == (reason=='ok')
    if m.crossChecked:
        assert mapper.events[-1]['proposal_only']
        assert mapper.events[-1]['verification']=='flow_prior'


@pytest.mark.parametrize('rms,applied', [(.86,False),(.54,True)])
def test_static_resumed_leg_rejects_repeated_weak_edges(tmp_path,rms,applied):
    r = fixture(tmp_path)
    m,n,mapper = r.mission,r.nav,r.mapper
    m.stage,m.waitForMap,m.fault,m.restored = 'out',True,1.,1.9
    n.prev = n.ref = None
    n.recoveredVio = n.locked = True
    n.lastTag = 0.
    start = n.pos.copy()
    for t in (2.,2.1):
        future = Future()
        future.set_result(SimpleNamespace(ok=True,count=550,lines=23,markings=150,structure=400,
                                          reason='ok',sigma=.02,residual=rms,update=np.array([0.,-.03,0.,0.])))
        capture = (t,np.r_[n.pos,0.,0.,0.],None,n.shift.copy(),None)
        mapper.job = future,capture,False,False,False,False
        mapper.poll(t+.02,m,n)
        assert mapper.events[-1]['valid']==applied
    assert n.pos[1]-start[1]==pytest.approx(-.0276 if applied else 0.)


@pytest.mark.parametrize('tagAtCapture,tagNow,anchored', [
    (2.,2.04,True),(1.7,2.04,False),(2.,1.7,False),(2.1,2.04,False)])
def test_tag_anchor_keeps_hover_position_during_registration(tmp_path,tagAtCapture,tagNow,anchored):
    r = fixture(tmp_path)
    m,n,mapper = r.mission,r.nav,r.mapper
    m.stage,m.waitForMap,m.crossChecked,m.fault = 'settle',True,True,1.
    m.confirm,m.activeHeading = 0,None
    n.lastTag,n.prev,n.ref = tagNow,None,None
    mapper.matched = mapper.movingCandidate = True
    before = n.pos.copy()
    capture = (2.,np.r_[before,0.,0.,0.],None,n.shift.copy(),tagAtCapture)
    future = Future()
    future.set_result(SimpleNamespace(ok=True,count=512,lines=20,markings=156,structure=356,
                      reason='ok',sigma=.018,residual=.57,update=np.array([.03,0.,0.,.004])))
    mapper.job = future,capture,False,False,True,True
    mapper.poll(2.05,m,n)
    assert m.confirm==1
    assert n.pos[0]-before[0] == pytest.approx(0. if anchored else .018)
    assert n.yawOffset == pytest.approx(.23+.60*.004)


def test_static_scan_uses_remaining_turn_without_repeating_first_direction(tmp_path):
    m = fixture(tmp_path).mission
    m.waitForMap,m.crossChecked,m.scanSign = True,False,-1.
    m.extraSweep = 2.8
    m.retryScan(5.)
    assert m.sweep == pytest.approx(-3.29)
    for i in range(12):
        m.retryScan(6.+i)
    assert abs(m.sweep)==pytest.approx(2*np.pi-.45)
    assert not m.crossChecked


def test_expired_third_frame_breaks_confirmation_streak(tmp_path):
    r=fixture(tmp_path)
    m,n,mapper=r.mission,r.nav,r.mapper
    m.stage,m.waitForMap,m.fault='settle',True,1.
    m.pendingFix,m.confirm,m.crossChecked=30.494,2,True
    n.lastAlt=n.lastFlow=30.75
    n.locked=False
    future=Future()
    future.set_result(None)
    mapper.job=future,(30.494,None,None,None,None),False,False,True,True
    mapper.poll(30.75,m,n)
    assert m.pendingFix is None and m.confirm==0
    assert mapper.events[-1]['reason']=='expired' and not n.locked
