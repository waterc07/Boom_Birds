"""标签锚定下，返航前视只修正水平速度。"""
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts.rmuc2027_realtime import TimedNavigator


def sample(n, i, delay=.04, **overrides):
    t = 5.+i*.05
    n.lastTag = t
    capture = n.snapshot(t, Rotation.from_euler('z', np.pi/2).as_matrix())
    state = dict(t=t, current=True, fresh=True, initialized=True, zupt=False, epoch=0, updates=i+1,
                 x=.008*i, y=0., z=0., qx=0., qy=0., qz=0., qw=1., vx=.16, vy=0., vz=.03)
    state.update(overrides)
    return n.accept(t+delay, capture, state)


def test_tag_anchor_uses_rotated_velocity_after_three_new_updates():
    n = TimedNavigator(None,None)
    n.returnVio = True
    origin = n.pos.copy()
    for i in range(4):
        assert sample(n,i)
        assert n.vioReady == (i==3)
        assert n.coupled == n.tagVelocityUpdates == i
    np.testing.assert_array_equal(n.pos,origin)
    np.testing.assert_allclose(n.vel,[0.,.16*(1.-.9**3),0.],atol=1e-12)
    assert n.lastCoupled == 5.15


@pytest.mark.parametrize('change',[
    dict(fresh=False), dict(initialized=False), dict(current=False), dict(vx=2.),
    dict(vz=-.40), dict(vy=np.nan), dict(x=.02), dict(x=-1.),
    dict(updates=1), dict(epoch=1), dict(delay=.161)])
def test_tag_rejects_stale_or_inconsistent_velocity(change):
    n = TimedNavigator(None,None)
    n.returnVio = True
    sample(n,0)
    sample(n,1,**change)
    assert n.lastCoupled < 0 and n.coupled == n.tagVelocityUpdates == 0
    assert not n.vioReady
    np.testing.assert_array_equal(n.vel,np.zeros(3))


@pytest.mark.parametrize('enabled,locked',[(True,False),(False,True)])
def test_tag_anchor_without_return_or_lock(enabled,locked):
    n = TimedNavigator(None,None)
    n.returnVio,n.locked = enabled,locked
    for i in range(5):
        sample(n,i)
    assert n.coupled == n.tagVelocityUpdates == 0 and not n.vioReady
    np.testing.assert_array_equal(n.vel,np.zeros(3))


def test_capture_ignores_future_flow_and_stale_flow():
    n = TimedNavigator(None,None)
    n.flowHistory.extend([(1.,230.),(1.15,115.),(1.20,230.)])
    assert n.flowWeight(.99) == 0.
    assert n.flowWeight(1.05) == 1.
    assert n.flowWeight(1.10) == 0.
    assert n.flowWeight(1.18) == .5


def increment(quality, speed, recovered=True):
    n = TimedNavigator(None,None)
    origin = n.pos.copy()
    n.recoveredVio = recovered
    for i in range(2):
        t=5.+.05*i
        n.flowHistory.append((t,quality))
        snap=n.snapshot(t,np.eye(3))
        assert n.accept(t+.04,snap,dict(t=t,current=True,initialized=True,fresh=True,
            updates=i+1,epoch=0,zupt=False,x=.008*i,y=0.,z=0.,
            qx=0.,qy=0.,qz=0.,qw=1.,vx=speed,vy=0.,vz=0.))
    return n.coupled,n.pos[0]-origin[0],n.vel[0]


def test_recent_good_flow_limits_scale_drift_without_suppressing_velocity():
    baseline=increment(230.,.16,False)
    good=increment(230.,.16)
    poor=increment(70.,.16)
    assert baseline[0]==good[0]==poor[0]==1
    assert 0.<good[1]<poor[1]<baseline[1]
    assert 0.<good[2]<poor[2]<baseline[2]
    assert increment(230.,.35)[1]<good[1]
    assert increment(230.,.40)==(0,0.,0.)


def test_tag_window_rejects_persistent_drift_and_accepts_short_correction():
    n = TimedNavigator(None,None)
    n.returnVio = True
    for i in range(3):
        sample(n,i)
    # 单帧移动 32 mm / 50 ms，前 150 ms 共移动 48 mm。
    sample(n,3,x=.048)
    assert n.coupled == 3 and n.vioReady
    # 单帧移动 26 mm，前 150 ms 共移动 66 mm。计入已积分的速度后仍超限。
    sample(n,4,x=.074)
    assert n.coupled == 3 and not n.vioReady
    n.reset()
    assert not n.motionWindow


def test_tag_motion_uses_capture_velocities_and_respects_rotation():
    n = TimedNavigator(None,None)
    n.returnVio = True
    for i in range(4):
        n.vel[1] = .4
        sample(n,i,x=.02*i, vx=.4)
    assert n.tagVelocityUpdates == 3 and n.vioReady
    sample(n,4,x=.08,vx=.8)
    assert n.coupled == 3 and not n.vioReady


def test_tag_window_rejects_drift_even_when_last_increment_matches():
    n = TimedNavigator(None,None)
    n.returnVio = True
    # 末帧速度 0.28 m/s，整段 0.427 m/s。
    for i,x in enumerate([0.,.025,.05,.064]):
        sample(n,i,x=x)
    assert n.tagVelocityUpdates == 0
    # 新帧已距上次曝光 200 ms，不再混入旧窗口。
    sample(n,7,x=.084)
    assert n.tagVelocityUpdates == 1 and len(n.motionWindow) == 1


def home_update(n,i,x,quality=220.,**extra):
    stamp = 5.+.05*i
    if quality:
        n.flowHistory.append((stamp,quality))
    capture = n.snapshot(stamp,np.eye(3))
    state = dict(t=stamp,epoch=0,updates=i+1,fresh=True,initialized=True,current=True,
                 x=x,y=0.,z=0.,qx=0.,qy=0.,qz=0.,qw=1.,vx=.1,vy=0.,vz=0.,zupt=False)
    return n.accept(stamp+.06,capture,dict(state,**extra))


@pytest.mark.parametrize('condition',['ok','out','flow','locked','fresh','velocity','drift','epoch','updates'])
def test_return_velocity_needs_consistent_flow_window(condition):
    n = TimedNavigator(None,None)
    n.returnVio = condition!='out'
    n.recoveredVio = True
    n.locked = condition!='locked'
    for i in range(3):
        assert home_update(n,i,0.)
    if condition=='flow':
        n.flowHistory.clear()
    changes = dict(fresh=dict(fresh=False),velocity=dict(vx=.8),epoch=dict(epoch=1),updates=dict(updates=3))
    p,v,before = n.pos.copy(),n.vel.copy(),n.coupled
    home_update(n,3,.08 if condition=='drift' else .033,quality=0 if condition=='flow' else 210.,
                **changes.get(condition,{}))
    assert n.coupled-before==int(condition=='ok')
    assert n.vioReady==(condition=='ok') and n.tagVelocityUpdates==0
    np.testing.assert_array_equal(n.pos,p)
    if condition=='ok':
        assert n.vel[0]>v[0]
    else:
        np.testing.assert_array_equal(n.vel,v)


def test_return_rejects_slow_drift_across_flow_window():
    n = TimedNavigator(None,None)
    n.returnVio = n.recoveredVio = True
    for i,x in enumerate([0.,.025,.05,.064]):
        home_update(n,i,x)
    assert not n.coupled and not n.vioReady
