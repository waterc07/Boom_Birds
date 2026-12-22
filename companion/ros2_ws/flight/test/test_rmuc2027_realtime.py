"""实时 SIH 导航的时间、重启及投影约束。"""
import sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from perception.rmuc2027_edge_fit import project, tiltJacobian
from scripts.rmuc2027_realtime import TimedNavigator, RealtimeMission, slope, trySeed
from simulation.rmuc2027_sih import YAW0, ALIGN


def test_tilt_derivatives():
    world = np.array([[3.,2.,0.],[6.,1.,4.],[8.,-3.,.5]])
    direction = np.eye(3)
    pose = np.array([.15,.1,.5,.3,-.13,.09])
    uv,normal,jac,*_ = project(world,direction,pose)
    full = tiltJacobian(world,jac,pose)
    for i in range(6):
        step = np.eye(6)[i]*1e-7
        changed = project(world,direction,pose+step)[0]
        expected = ((changed-uv)*normal).sum(1)/1e-7
        np.testing.assert_allclose(full[:,i],expected,rtol=1e-5,atol=1e-4)


def test_slope_rejects_step_stale_and_future():
    a = [(t,2.-.08*t) for t in np.arange(0,1.02,.04)]
    assert slope(a+[(1.01,8.)],1.) == pytest.approx(-.08)
    assert slope(a,1.25) is None
    assert slope(a[-6:],1.) is None
    assert slope(a+[(.99,2.5)],1.) is None


def test_capture_time_not_dispatch_or_reused_epoch():
    n = TimedNavigator(None,None)
    snap = n.snapshot(2.,ALIGN)
    state = dict(t=2.,epoch=0,initialized=False,current=False,updates=0,fresh=False)
    assert not n.accept(2.2,snap,state)
    assert not n.accept(2.05,snap,dict(state,epoch=1))
    assert not n.accept(2.05,snap,dict(state,t=2.01))
    assert n.accept(2.05,snap,state)
    assert not n.vioReady and n.lastCoupled<0


def test_pose_correction_during_processing():
    n = TimedNavigator(None,None)
    snap = n.snapshot(2.,ALIGN)
    n.applyDelta(np.array([.05,.02,0.,.01]))
    n.pos[0] += .02
    before = n.pos.copy()
    n.accept(2.06,snap,dict(t=2.,epoch=0,initialized=True,current=True,updates=0,
                            fresh=False,zupt=True,x=0.,y=0.,z=0.,qx=0.,qy=0.,qz=0.,qw=1.))
    np.testing.assert_allclose(n.pos,before)
    np.testing.assert_allclose(n.ref[:3],snap[1][:3]+[.05,.02,0.])
    assert n.ref[3] == pytest.approx(YAW0+.01)
    assert n.accepted==0


def test_reset_requires_recent_map_and_altitude():
    n = TimedNavigator(None,None)
    m = RealtimeMission('east',1.,1.5,2.)
    m.stage='probe'
    m.confirm=3
    m.crossChecked=True
    m.hold=n.pos[:2].copy()
    n.vel[:]=[.02,.03,-.15]
    assert trySeed(10.,m,n,ALIGN) is None
    n.lastFix=9.95
    assert trySeed(10.,m,n,ALIGN) is None
    n.altitudes.extend((t,1.+.02*t) for t in np.arange(9.5,10.,.04))
    _,v = trySeed(10.,m,n,ALIGN)
    np.testing.assert_allclose(v,[.02,.03,.02])
    assert m.resetAt==10. and not n.vioReady and n.epoch==1


@pytest.mark.parametrize('blocked',[None,'moving','turn','far','fresh','map','custom','early','fast','lost','brake','still'])
def test_retry_on_last_approach(blocked):
    from scripts.rmuc2027_realtime import retryVelocity
    n=TimedNavigator(None,None)
    m=RealtimeMission('east',1.,1.5,2.)
    m.stage='out'
    m.overlap=blocked!='custom'
    m.index=int(blocked!='early')
    m.points=[{},{}]
    m.rtlAt=m.bypass=None
    m.restored=5.
    m.turning=blocked=='turn'
    m.tofBrake=blocked=='brake'
    m.egoRef=object() if blocked=='moving' else None
    m.goal=n.pos[:2]+[.6 if blocked=='far' else .33,0.]
    m.crossChecked=True
    m.resetAt=1.
    n.epoch=1
    n.locked=blocked!='lost'
    n.altitudes.extend((t,1.) for t in np.arange(9.5,10.,.04))
    n.lastFlow=n.lastAlt=9.96
    n.lastFix=9.6 if blocked=='map' else 9.9
    n.lastCoupled=9.8 if blocked=='fresh' else 8.
    n.vel[0]=1.1 if blocked=='fast' else .01 if blocked=='still' else .61
    assert (retryVelocity(10.,n,m) is not None)==(blocked is None)


def test_retry_only_with_recent_independent_aiding():
    from scripts.rmuc2027_realtime import retrySeed, retryVelocity
    n = TimedNavigator(None,None)
    m = RealtimeMission('west',1.,1.5,2.)
    m.stage='back_entry'
    m.crossChecked=True
    m.resetAt=1.
    n.epoch=1
    n.altitudes.extend((t,1.) for t in np.arange(9.5,10.,.04))
    n.lastFlow=n.lastAlt=9.96
    assert retryVelocity(10.,n,m) is None
    n.lastFix=9.90
    n.lastCoupled=9.8
    assert retryVelocity(10.,n,m) is None
    n.lastCoupled=8.
    n.lastTag=9.7
    assert retryVelocity(10.,n,m) is None
    n.lastTag=8.
    n.vel[0]=.71
    n.vioReady=True
    n.lastVio=9.96
    p=n.pos.copy()
    epoch=retrySeed(10.,n,m,ALIGN,retryVelocity(10.,n,m))
    np.testing.assert_allclose(epoch[1],[.71,0.,0.])
    np.testing.assert_allclose(n.pos,p)
    assert n.epoch==2 and n.locked and not n.vioReady and n.streak==0 and n.lastVio<0.
    assert m.status[-1][1]=='retry_epoch'
    m.resetAt=1.
    n.epoch=3
    assert retryVelocity(10.,n,m) is None


def test_loopback_backlog_clock():
    import select
    import socket
    import time
    from scripts.rmuc2027_realtime import PacketClock
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as stream:
        stream.settimeout(1.)
        stream.bind(('127.0.0.1',0))
        clock = PacketClock(stream)
        stream.sendto(b'test',stream.getsockname())
        # 发送完成不保证回环包已经入接收队列。只测实际排队的时长。
        assert select.select([stream],[],[],1.)[0]==[stream]
        time.sleep(.013)
        assert clock.recvfrom(64)[0]==b'test'
        assert clock.age()>.010


def test_turn_keeps_baseline_and_rate_limit():
    m = RealtimeMission('east',1.,1.5,2.)
    n = TimedNavigator(None,None)
    m.stage='back_entry'
    m.aided=True
    m.restored=22.
    m.pivot=n.pos[:2].copy()
    m.goal=m.entry.copy()
    r,p,h,_=m.control(22.,n)
    assert np.hypot(r,p)>.04
    assert h-m.control(22.1,n)[2]==pytest.approx(.05)
    assert m.control(25.2,n)[2]==pytest.approx(YAW0)



@pytest.mark.parametrize("route,sweep",[("east",np.pi/4),("west",1.55)])
def test_second_view_heading_handoff(route,sweep):
    m = RealtimeMission(route,1.,1.5,2.)
    n = TimedNavigator(None,None)
    m.aided=True
    m.stage='probe'
    m.since=10.
    assert m.control(16.,n)[2] == pytest.approx(YAW0+sweep)
    m.restored=16.
    m.stage='back_entry'
    m.pivot=n.pos[:2].copy()
    assert m.control(16.,n)[2] == pytest.approx(YAW0+sweep)
