"""制动接管和双视角复核。构造测量只给导航量，不启动 PX4。"""
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts.rmuc2027_braking import (BrakingMission, MovingMap, TimedNavigator, YAW0,
                               seedAfterLoss, wrap)


@pytest.mark.parametrize('rms,weight',[(.56,1.),(.60,1.),(.66,.54),(.72,.08),(.77,.08),(.92,.08)])
def test_edge_delta_tapers_only_horizontal_correction(rms,weight):
    fix = SimpleNamespace(residual=rms,structure=190,markings=75,
                          update=np.array([.042,-.02,.004,.003]))
    shift = np.array([.012,-.01,.002,.001])
    gain = .46 if rms<.8 else .21
    expected = gain*np.array([.03,-.01,.002,.002])
    np.testing.assert_allclose(MovingMap.edgeDelta(fix,shift,False),expected)
    expected[:2] *= weight
    np.testing.assert_allclose(MovingMap.edgeDelta(fix,shift,True),expected)
    np.testing.assert_allclose(fix.update,[.042,-.02,.004,.003])


@pytest.mark.parametrize('marks,limit',[(40,.014),(140,.025)])
def test_edge_delta_caps_accumulation_during_repeated_weak_matches(marks,limit):
    fix = SimpleNamespace(residual=.75,structure=200,markings=marks,
                          update=np.array([-.15,.05,0.,-2*np.pi+.003]))
    delta = MovingMap.edgeDelta(fix,np.zeros(4),True)
    assert np.linalg.norm(delta[:2])==pytest.approx(.08*limit)
    assert 0.<delta[3]<.003


def test_deck_requires_repeat_and_subtracts_intervening_shift():
    worker = MovingMap.__new__(MovingMap)
    zero = np.zeros(4)
    shift = np.array([.08,0.,0.,0.])
    assert worker.deckDelta(1.,(np.array([.18,0.]),.8),zero,zero) is None
    result = worker.deckDelta(1.2,(np.array([.10,0.]),.8),shift,shift)
    np.testing.assert_allclose(result,[.068,0.,0.,0.])
    assert worker.deckDelta(1.4,(np.array([.032,0.]),.8),shift+result,shift+result) is None
    assert worker.deckStamp==1.4


@pytest.mark.parametrize('x,quality,age',[(.2,.66,.15),(.2,.9,.5),(-.02,.9,.15),(np.nan,.9,.15),(.2,np.nan,.15),(.2,.8,0.)])
def test_deck_rejects_low_quality_stale_and_inconsistent_matches(x,quality,age):
    worker = MovingMap.__new__(MovingMap)
    z = np.zeros(4)
    assert worker.deckDelta(1.,(np.array([.20,0.]),.9),z,z) is None
    assert worker.deckDelta(1.+age,(np.array([x,0.]),quality),z,z) is None
    assert worker.deckDelta(1.6,None,z,z) is None
    assert worker.deckPrior is None


@pytest.mark.parametrize("blocked",[None,'tag','alt','moving','aligned','low','normal','phase'])
def test_trim_requires_persistent_offset_and_fresh_tag(blocked):
    from scripts.rmuc2027_braking import GazeboMission
    m=GazeboMission('east',1.,1.5,2.)
    m.stage='align' if blocked=='phase' else 'descend'
    m.crossing=blocked!='normal'
    m.since=5.
    n=TimedNavigator(None,None)
    n.pos[:2]=m.home+[.018,-.026]
    n.vel[:]=0.
    for t in (5.5,5.6,5.7):
        n.lastTag=t-(.15 if blocked=='tag' and t==5.6 else .01)
        n.lastAlt=t-(.2 if blocked=='alt' else .01)
        if blocked=='moving':
            n.vel[1]=.095
        if blocked=='aligned':
            n.pos[:2]=m.home+[0.,.01]
        a=m.centerCorrection(t,n,.10 if blocked=='low' else .37)
        if blocked or t<5.7:
            np.testing.assert_array_equal(a,np.zeros(2))
        else:
            assert a[0]<0<a[1] and np.linalg.norm(a)==pytest.approx(.16)
            assert m.status[-1][1]=='dock_trim'
    np.testing.assert_array_equal(m.centerCorrection(5.95,n,.08),np.zeros(2))


def setup(mode='camera'):
    m = BrakingMission('east',1.,1.5,2.,mode)
    m.started,m.fault,m.scanAt = 1.,5.,5.24
    m.stage,m.since = 'brake',5.24
    n = TimedNavigator(None,None)
    n.reset()
    n.vel[0] = 1.
    n.lastFlow = n.lastAlt = 5.24
    return m,n


@pytest.mark.parametrize('mode,dark', [('camera',True),('vio',False)])
def test_fault_has_same_duration(mode,dark):
    mission,_ = setup(mode)
    assert mission.outageAt(6.999)==(True,dark)
    assert mission.outageAt(7.)==(False,False)


def test_moving_capture_before_stop():
    m,n = setup('vio')
    pool = SimpleNamespace(submit=lambda *args,**kwargs:Future())
    w = MovingMap(pool,None,[])
    # 上一拍即使很新，也早于接管。
    w.send(5.28,n.snapshot(5.20,np.eye(3)),None,m,n)
    assert w.job is None
    c = n.snapshot(5.24,np.eye(3))
    w.send(5.28,c,None,m,n)
    assert w.job[2:4]==(True,False)
    assert m.firstFrame==5.24 and m.status[-1][1]=='search_sent'
    assert np.linalg.norm(n.vel[:2])>.9 and not n.locked
    n.pos[0] += .36
    n.applyDelta(np.array([.03,0.,0.,0.]))
    n.lastFlow = n.lastAlt = 5.84
    solution = c[1]+[.05,.01,.08,.002,0,0]
    w.job[0].set_result(dict(ok=True,reason='ok',support=510,residual=.5,pose=solution))
    w.poll(5.84,m,n)
    assert np.allclose(n.pos,c[1][:3]+[.39,0.,0.])
    assert w.movingCandidate and w.events[-1]['proposal_only']
    assert w.matched and not m.crossChecked and not n.locked
    n.yawOffset += .65
    m.stop,m.stage = 5.9,'settle'
    n.lastFlow = n.lastAlt = 6.1
    c2 = n.snapshot(6.1,np.eye(3))
    w.send(6.14,c2,None,m,n)
    assert w.job[3]
    n.pos[0] += .04
    n.lastFlow = n.lastAlt = 6.84
    solution = c2[1]+[.02,.01,.07,-.002,0.,0.]
    w.job[0].set_result(dict(ok=True,reason='ok',support=500,residual=.4,pose=solution))
    w.poll(6.84,m,n)
    assert np.allclose(n.pos,c2[1][:3]+[.06,.01,0.])
    assert m.crossChecked and not n.locked


@pytest.mark.parametrize('age,loss', [(1.86,False),(.8,True)])
def test_stale_search_or_missing_bridge(age,loss):
    m,n = setup('vio')
    w = MovingMap(SimpleNamespace(submit=lambda *args:Future()),None,[])
    w.send(5.28,n.snapshot(5.24,np.eye(3)),None,m,n)
    if not loss:
        n.lastFlow = n.lastAlt = 5.24+age
    w.job[0].set_result(dict(ok=True))
    w.poll(5.24+age,m,n)
    assert not w.matched and not m.crossChecked and w.events[-1]['reason']=='expired'


def test_second_view_requires_angle_even_across_pi():
    m,n = setup('vio')
    edge = SimpleNamespace(register=lambda *a:None)
    w = MovingMap(SimpleNamespace(submit=lambda *a,**k:Future()),edge,[])
    w.firstYaw,w.matched = 3.,True
    for offset,full in ((.37,False),(.45,True)):
        n.yawOffset = wrap(w.firstYaw+offset)
        w.send(5.28,n.snapshot(5.24,np.eye(3)),None,m,n)
        assert w.job[2:4]==(full,full)
        w.job=None


def test_seed_from_estimate_while_registration_pending():
    m,n = setup()
    m.stage = 'settle'
    n.vel[:] = [.02,.04,0.]
    n.altitudes.extend((7.-k*.04,1.-k*.002) for k in reversed(range(12)))
    n.lastFlow,n.lastAlt = 6.91,7.
    assert seedAfterLoss(7.,m,n,np.eye(3)) is None
    n.lastFlow = 7.
    _,v = seedAfterLoss(7.,m,n,np.eye(3))
    assert n.epoch==1 and m.resetAt==7. and np.allclose(v,[.02,.04,.05])
    assert not n.locked and not m.crossChecked


@pytest.mark.parametrize('bad', ['crossChecked','confirm','lastFix','lastFlow','lastAlt',
                                  'lastCoupled','vioReady','yaw','resetAt',None])
def test_no_map_only_or_stale_epoch_handoff(bad):
    m,n = setup()
    m.stage,m.since,m.resetAt = 'probe',8.,7.04
    m.confirm,m.crossChecked = 3,True
    n.yaw,n.vioReady = wrap(YAW0+m.sweep),True
    n.lastFix = n.lastFlow = n.lastAlt = n.lastCoupled = 9.98
    if bad in ('confirm','crossChecked','resetAt'):
        setattr(m,bad,None if bad=='resetAt' else 0)
    elif bad:
        setattr(n,bad,False if bad=='vioReady' else 9.7)
    m.step(10.,n,True,True,2.)
    assert n.locked==(bad is None)
    assert m.stage==('probe' if bad else 'back_entry')
    assert not any(x[1]=='map_only' for x in m.status)


def test_abort_when_flow_is_lost():
    m,n = setup()
    m.stage = 'probe'
    n.lastAlt = 6.
    m.step(6.,n,True,True,2.)
    assert m.stage=='abort' and m.reason=='flow_or_range_lost'


def test_level_approach_preserves_descent_thrust():
    from simulation.rmuc2027_sih import DOCK
    from navigation.rmuc2027_recovery import Mission
    m,n = setup()
    m.stage,m.since = 'descend',8.
    n.vel[:] = [.04,.01,-.17]
    n.pos[:] = DOCK
    for h,gain in ((.19,1.),(.14,.5),(.09,0.)):
        n.pos[2] = DOCK[2]+h
        before = np.asarray(Mission.control(m,10.,n))
        after = np.asarray(m.control(10.,n))
        assert np.allclose(after[:2],gain*before[:2])
        assert np.array_equal(after[2:],before[2:])


@pytest.mark.parametrize('speed,limit', [(3.,3.37),(3.375,3.84625)])
def test_speed_sweep_only_changes_acceleration_before_braking(speed, limit):
    from scripts.rmuc2027_braking import GazeboMission
    m = GazeboMission('east',speed,2.45,2.3,'vio')
    nav = TimedNavigator(None,None)
    nav.lastVio, nav.yaw = 10., 0.
    nav.vel[:] = [2.81,0.,0.]
    m.stage = 'out'
    m.goal = nav.pos[:2]+[6.,0.]
    up = np.array([0.,0.,1.])
    pitch = m.control(10., nav, up=up)[1]
    assert 9.80665*np.tan(pitch) == pytest.approx(limit)
    nav.lastVio = 9.86
    pitch = m.control(10., nav, up=up)[1]
    assert 9.80665*np.tan(pitch) == pytest.approx(-5.2)

@pytest.mark.parametrize('consistent,gain', [(False,.60),(True,.12)])
def test_confirmation_applies_only_remaining_correction(consistent,gain):
    worker = MovingMap(None,None,[])
    worker.consistentViews = consistent
    at_exposure = np.array([.04,-.06,.01,np.pi-.01])
    applied = np.array([.04,-.02,.01,-np.pi+.01])
    assert worker.confirmationDelta(at_exposure,applied)==pytest.approx(gain*np.array([0.,-.04,0.,-.02]))
    assert at_exposure[1]==-.06
    assert worker.confirmationDelta(at_exposure,at_exposure)==pytest.approx(np.zeros(4))

@pytest.mark.parametrize('last,age,action',[
    (None,-.4,'stall'),(5.,-.4,'drop'),(5.,.413,'drop'),(5.,.008,'use'),
    (4.8,.003,'stall'),(4.8,-.4,'stall'),(4.8,.413,'stall')])
def test_packet_age_after_clock_step(last,age,action):
    from scripts.rmuc2027_braking import packetAction
    assert packetAction(5.04,last,age)==action

@pytest.mark.parametrize('sign',[-1.,1.])
def test_ambiguous_second_view_requires_new_angle(sign):
    m,n=setup('vio')
    m.overlap=m.moving=True
    m.stage='probe'
    m.scanSign=sign
    m.firstFrame=5.24
    m.scanYaw=n.yaw
    m.stop=5.8
    w=MovingMap(SimpleNamespace(submit=lambda *args:Future()),None,[])
    w.firstYaw=m.scanYaw
    w.matched=True
    w.job=Future(),n.snapshot(6.4,np.eye(3)),True,True,True,True
    w.job[0].set_result(dict(ok=False,reason='ambiguous',support=1000,residual=.5))
    n.lastFlow=n.lastAlt=7.2
    before=m.scanHeading(7.2)
    w.poll(7.2,m,n)
    assert not m.crossChecked and m.confirm==0 and not n.locked
    assert m.status[-1][1]=='scan_retry'
    assert m.scanHeading(7.2)==pytest.approx(before)
    assert m.scanHeading(7.3)==pytest.approx(before+.12*sign)
    assert m.scanHeading(8.)==pytest.approx(before+.32*sign)
    for i in range(8):m.retryScan(8.+i)
    assert abs(m.sweep)<=1.56

@pytest.mark.parametrize('dense',[False,True])
def test_restart_does_not_change_takeoff_or_calibration(tmp_path,monkeypatch,dense):
    from scripts import rmuc2027_realtime as realtime
    config=tmp_path/'start.yaml'
    config.write_text('try_zupt: 1\nfi_max_dist: 10.\nnum_pts: 200\nmin_px_dist: 12\nfast_threshold: 10\ncamera: unchanged\n')
    monkeypatch.setattr(realtime,'sihConfig',lambda root:config)
    monkeypatch.setattr(realtime,'SeedVio',lambda binary,file,log:SimpleNamespace(initial=file))
    vio=realtime.configure(tmp_path,'test',True,denseRestart=dense)
    initial=vio.initial.read_text()
    assert 'num_pts: 285\nmin_px_dist: 10\n' in initial
    restart=Path(vio.config).read_text()
    assert ('num_pts: 400\nmin_px_dist: 8\n' if dense else 'num_pts: 285\nmin_px_dist: 10\n') in restart
    assert restart.endswith('camera: unchanged\n') and 'num_pts: 200\n' in config.read_text()

@pytest.mark.parametrize('enabled',[False,True])
def test_collection_scope_restores_process_on_abort(tmp_path,enabled):
    import gc,json
    from scripts.rmuc2027_braking import flightCollections
    original=gc.isenabled()
    callbacks=list(gc.callbacks)
    try:
        (gc.enable if enabled else gc.disable)()
        with pytest.raises(RuntimeError,match='abort'):
            with flightCollections(tmp_path):
                assert not gc.isenabled()
                raise RuntimeError('abort')
        assert gc.isenabled()==enabled and gc.callbacks==callbacks
        report=json.loads((tmp_path/'collections.json').read_text())
        assert not [e for e in report['events'] if report['start_ns']<=e[0]<=report['end_ns']]
        assert bool(report['events'])==enabled
    finally:
        (gc.enable if original else gc.disable)()

@pytest.mark.parametrize('n,count',[(16,4),(19,4),(20,6),(24,6)])
def test_wsl_px4_group_uses_separate_allowed_cores(n,count):
    from simulation.rmuc2027_sim_runtime import cpuGroups
    allowed=list(range(1,2*n,2))
    sets=cpuGroups(allowed)
    assert sets['px4']==allowed[8:8+count]
    assert not set(sets['px4']) & (set(sets['gazebo']) | set(sets['pilot']))
    assert set().union(*sets.values())==set(allowed)
