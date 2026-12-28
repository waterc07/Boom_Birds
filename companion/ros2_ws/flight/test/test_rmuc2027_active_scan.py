"""无场地朝向的旋转搜索，以及双视角确认前后的坐标切换。"""
from io import StringIO
import json

import numpy as np
import pytest

from test_rmuc2027_cold_flight import fixture, clear, Retriever
from navigation.rmuc2027_active_scan import selectPair
from navigation.rmuc2027_cold_flight import ScanningFlight
from navigation.rmuc2027_track import wrap


def frame(x=0., y=0., z=1., yaw=0.):
    return dict(ok=True, pose=[x, y, z, yaw, 0., 0.])


@pytest.mark.parametrize('x,z,yaw,ok', [
    (.10, .08, .049, True), (.111, 0., 0., False), (0., .091, 0., False),
    (0., 0., -.051, False), (0., np.nan, 0., False), (0., 0., np.pi, False)])
def test_pair_crosses_pi_and_checks_motion(x,z,yaw,ok):
    step = np.pi/4
    poses = [frame(yaw=np.pi), frame(x=x-.4,z=1.+z,yaw=-np.pi+step+yaw)]
    result = selectPair(poses,lambda i,j: step,lambda i,j: [.4,0.,0.])
    assert result == ((0,1) if ok else None)


def test_bad_sensors_and_small_baseline():
    poses = [frame(), frame(yaw=.6)]
    assert selectPair(poses,lambda i,j: np.nan) is None
    assert selectPair(poses,lambda i,j: .6,lambda i,j: [np.inf,0.,0.]) is None
    assert selectPair([frame(),frame(yaw=.4)],lambda i,j: .4) is None
    assert selectPair([frame(),dict(ok=False,pose=None)],lambda i,j: .6) is None


def reset(tmp_path):
    runtime = fixture(tmp_path)
    runtime.cold = ScanningFlight(Retriever(),tmp_path,StringIO())
    m = runtime.mission
    m.moving = m.crossing = m.overlap = False
    m.speed = 2.25
    clear(runtime)
    runtime.nav.vel[:] = 0.
    return runtime


def sample(r,k,result):
    c,m,n = r.cold,r.mission,r.nav
    t = 2.04+k*.42
    n.lastAlt=n.lastFlow=t
    c.poll(r,t-.035,2.)
    c.poll(r,t,2.)
    motion = [.1*k,0.,0.,wrap(m.scanYaw+k*c.step),0.,0.]
    c.retriever.response = dict(result, reason='ok' if result['ok'] else 'weak')
    local = np.array(motion)
    c.send(r,t,(t,local),np.zeros((4,4,3),'u1'))
    assert c.job is not None
    n.pos = local[:3]+[.02,0.,0.]
    n.yaw = local[3]
    n.lastAlt=n.lastFlow=t+.2
    c.poll(r,t+.2,2.)


def test_first_match_does_not_move_local_frame_and_can_be_replaced(tmp_path):
    r = reset(tmp_path)
    c,m,n = r.cold,r.mission,r.nav
    m.stage = 'settle'
    sample(r,0,frame(x=5.,y=1.,yaw=-np.pi/2))
    assert c.blind and c.fixedAt and not r.mapper.matched
    assert n.yawOffset==0. and not m.crossChecked and n.epoch==0
    np.testing.assert_allclose(n.pos,[.02,0.,0.])
    sample(r,1,frame(x=-5.,y=-.9,yaw=3*np.pi/4))
    assert c.blind and not m.crossChecked
    sample(r,2,frame(x=-5.,y=-.8,yaw=-np.pi))
    assert not c.blind and m.crossChecked and m.confirm==0 and not n.locked
    assert n.yawOffset==pytest.approx(np.pi/2)
    np.testing.assert_allclose(n.pos,[-5.,-.78,1.])
    assert not r.front.history and n.epoch==0
    row = json.loads(c.stream.getvalue().splitlines()[-1])
    assert row['pair_source']=='global_002.npy'


def test_reject_then_turn_and_freeze_on_stale_flow_or_range(tmp_path):
    r = reset(tmp_path)
    c,m,n = r.cold,r.mission,r.nav
    m.stage = 'settle'
    sample(r,0,dict(ok=False))
    assert c.blind and m.activeHeading > m.scanYaw
    heading = m.activeHeading
    n.lastAlt = 2.4
    c.poll(r,2.4,2.)
    assert m.scanHeading(2.4)==heading
    n.lastFlow = 2.6
    c.poll(r,2.6,2.)
    assert m.scanHeading(2.6)==heading
    n.lastFlow = n.lastAlt = 2.64
    c.poll(r,2.64,2.)
    assert m.scanHeading(2.64)>heading
    m.step(3.3,n,True,True,2.)
    assert m.stage=='abort'


def test_full_turn_without_consensus_never_releases_position(tmp_path):
    r = reset(tmp_path)
    r.mission.stage = 'settle'
    for k in range(8):
        sample(r,k,dict(ok=False))
    assert r.cold.blind and r.mission.stage=='abort' and r.nav.epoch==0
    assert r.mission.status[-1][-1]=='global_no_consensus'


def test_old_confirmation_does_not_release_probe(tmp_path):
    r = reset(tmp_path)
    m,n = r.mission,r.nav
    m.stage='settle'
    m.online=m.crossChecked=True
    m.mapReadyAt=m.resetAt=m.quietSince=2.1
    n.lastFix=n.lastAlt=n.lastFlow=2.6
    m.confirm=0
    m.step(2.63,n,True,True,2.)
    assert m.stage=='settle'
    m.confirm=3
    m.step(2.65,n,True,True,2.)
    assert m.stage=='probe'


@pytest.mark.parametrize('direction',[-1.,1.])
def test_no_previous_leg_or_home_applied_during_blind_hold(tmp_path,direction):
    r = reset(tmp_path)
    m,n = r.mission,r.nav
    m.segment = np.array([1.,0.])*direction
    m.length = 1.
    n.pos = np.array([.3,.4,0.])
    n.lastAlt=n.lastFlow=2.5
    m.step(2.5,n,True,True,2.)
    assert m.stage=='settle'
    np.testing.assert_allclose(m.goal,[.3,.4])
    np.testing.assert_allclose(m.hold,m.goal)


def test_change_view_if_local_precision_stays_poor(tmp_path):
    r=reset(tmp_path)
    m,n=r.mission,r.nav
    m.stage='settle'
    m.crossChecked=True
    m.scanSign=1.
    n.yaw=m.activeHeading=m.scanYaw+m.sweep
    before=m.activeHeading
    n.lastFlow=n.lastAlt=2.8
    m.refineHeading(2.8,n)
    assert before < m.activeHeading <= before+1.55*.06+1e-9
    assert m.status[-1][1]=='map_turn'
    assert m.confirm==0 and not n.locked
    heading=m.activeHeading
    m.refineHeading(3.,n)
    assert m.activeHeading==heading


@pytest.mark.parametrize('blocked',[True,False])
def test_direct_return_requires_free_corridor(tmp_path,blocked):
    r=reset(tmp_path)
    class Field:
        def margin(self,p,guard,obstruction):
            return -1. if blocked else 1.
    r.mission.planApproach(Field())
    assert r.mission.directReturn is (not blocked)


@pytest.mark.parametrize('flow,tag,brake,permit',[
    (.01,.01,False,True),(.14,.01,False,False),(.01,.25,False,False),(.01,.01,True,False)])
def test_departure_at_tag_needs_fresh_aids(tmp_path,flow,tag,brake,permit):
    r=reset(tmp_path)
    m,n=r.mission,r.nav
    m.stage='out'
    m.fault=None
    m.since=2.
    m.turning=False
    m.course=n.yaw
    m.tofBrake=brake
    n.locked=True
    n.pos[:2]=m.origin
    n.lastFlow=2.8-flow
    n.lastAlt=2.8
    n.lastTag=2.8-tag
    assert bool(m.canProbeDeparture(2.8,n)) is permit


def test_blind_scan_feature_budget(tmp_path,monkeypatch):
    from types import SimpleNamespace
    from scripts import rmuc2027_realtime as realtime
    source=tmp_path/'estimator_config.yaml'
    raw=('try_zupt: 1\nfi_max_dist: 10.\nnum_pts: 170\nmin_px_dist: 15\n'
         'fast_threshold: 12\ninit_max_features: 50\n')
    source.write_text(raw)
    monkeypatch.setattr(realtime,'sihConfig',lambda _:source)
    monkeypatch.setattr(realtime,'SeedVio',lambda exe,path,logs:SimpleNamespace(initial=path))
    vio=realtime.configure(tmp_path,'sim',True,blindScan=True,denseRestart=True)
    assert 'init_max_features: 285' in vio.initial.read_text()
    assert 'init_max_features: 285' in (tmp_path/'relocalized.yaml').read_text()
    assert source.read_text()==raw


def test_choose_well_constrained_reverse_view_without_confirming_it(tmp_path):
    from concurrent.futures import Future
    r=reset(tmp_path)
    m,n=r.mission,r.nav
    m.stage='settle'
    m.crossChecked=True
    m.scanSign=1.
    m.extraSweep=np.pi/4
    n.yaw=m.activeHeading=m.scanYaw+m.sweep
    m.viewJob=Future()
    n.lastFlow=n.lastAlt=2.8
    m.refineHeading(2.8,n)
    assert m.activeHeading==n.yaw
    m.viewJob.set_result([(.105,.52),(.016,-1.04),(.012,2.09)])
    m.refineHeading(2.84,n)
    assert m.activeHeading<n.yaw and m.viewOffset==pytest.approx(-1.04)
    assert not n.locked and m.confirm==0 and m.mapReadyAt is None
    assert m.stage=='settle'


def test_no_view_prediction_from_empty_edges():
    from types import SimpleNamespace
    from navigation.rmuc2027_cold_flight import rankViews
    edges=SimpleNamespace(visible=lambda pose: np.array([],dtype=int))
    assert rankViews(edges,np.zeros(3),0.)==[]


@pytest.mark.parametrize('yaw,sign',[(-.8,-1.),(-2.6,1.)])
def test_shock_near_boundary_turns_inward_before_blind_verification(tmp_path,yaw,sign):
    runtime = fixture(tmp_path)
    runtime.cold = ScanningFlight(Retriever(),tmp_path,StringIO())
    m = runtime.mission
    m.shockActive = True
    runtime.nav.pos[:2] = [1.,6.8]
    runtime.nav.yaw = yaw
    clear(runtime)
    assert runtime.cold.direction == sign
    np.testing.assert_array_equal(runtime.nav.pos, np.zeros(3))
    m.stage = 'settle'
    runtime.cold.attempts = 1
    local = np.array([0.,0.,0.,m.scanYaw+sign*np.pi/4,0.,0.])
    assert runtime.cold.eligible(runtime,2.1,local,True)
    local[3] -= sign*np.pi/2
    assert not runtime.cold.eligible(runtime,2.1,local,True)


@pytest.mark.parametrize('static,shock,advance',[(True,False,True),(False,False,False),(True,True,False)])
def test_turn_during_pending_verification_preserves_position(tmp_path,static,shock,advance):
    from concurrent.futures import Future
    r = reset(tmp_path)
    c,m,n = r.cold,r.mission,r.nav
    m.stage,m.waitForMap,m.shockActive = 'settle',static,shock
    c.attempts,c.fixedAt,c.travel = 2,2.,c.step
    c.job = Future(),{},None,True
    n.lastAlt=n.lastFlow=2.1
    before = n.pos.copy()
    c.poll(r,2.1,2.)
    assert (c.travel>c.step)==advance
    assert not m.crossChecked and not n.locked
    np.testing.assert_array_equal(n.pos,before)


def test_one_extra_confirmation_window_after_paired_correction(tmp_path):
    r = reset(tmp_path)
    m,n = r.mission,r.nav
    m.stage,m.waitForMap,m.coldStart = 'settle',True,False
    m.crossChecked = True
    m.viewSince = m.scanAt = m.pairedScan = 2.
    m.confirm = 0
    n.yaw = m.activeHeading = m.scanYaw+m.sweep
    for t in (2.8,3.07):
        n.lastFlow = n.lastAlt = t
        m.refineHeading(t,n)
        assert not n.locked and not m.confirm
        if t==2.8:
            assert m.scanAt==2.
    assert m.scanAt==3.07 and m.status[-1][1]=='map_turn'
    assert m.viewDwell()==.51


@pytest.mark.parametrize('confirm,age,stay', [(2,.126,True),(1,.14,True),(0,.14,False),
                                             (2,.25,False),(2,-.01,False),(2,.30,False)])
def test_pending_confirmation_expires_at_exposure_not_at_poll(tmp_path,confirm,age,stay):
    r=reset(tmp_path)
    m,n=r.mission,r.nav
    m.stage,m.waitForMap,m.crossChecked='settle',True,True
    m.viewSince=m.scanAt=m.pairedScan=29.56
    m.confirm=confirm
    n.yaw=m.activeHeading=m.scanYaw+m.sweep
    n.lastFlow=n.lastAlt=30.62
    n.lastFix=30.328
    m.pendingFix=30.62-age
    m.refineHeading(30.62,n)
    assert (m.scanAt==29.56)==stay
    assert m.confirm==(confirm if stay else 0)
    n.lastFlow=n.lastAlt=30.88
    m.refineHeading(30.88,n)
    assert m.scanAt!=29.56 and m.confirm==0 and not n.locked
