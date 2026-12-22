"""机位、航段与 VIO 丢失测试，不读取 Gazebo 真值或启动飞控。"""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_dynamic import crossSection
from mission.rmuc2027_guidance import TimedNavigator
from navigation.rmuc2027_recovery import DockAnchor
from mission.rmuc2027_waypoints import WaypointMission


def flying(yaw, length, *, fault=1):
    anchor = DockAnchor((3.,-1.,2.2),yaw,(3.,-1.,2.23),(0.,0.,-.03))
    direction = np.array([np.cos(yaw),np.sin(yaw)])
    end = anchor.dock[:2]+length*direction
    plan = dict(name='转向',gap=2.2,fault=fault, moving=2,
                crossing=[dict(x=4.,y=3.9,amp=.56,phase=90.)],
                points=[dict(x=end[0],y=end[1],speed=1.56,hold=0.,h=.58)])
    mission = WaypointMission(plan,anchor=anchor)
    nav = TimedNavigator(None,None,anchor=anchor)
    mission.leg(3.,0)
    nav.pos[:] = [*(mission.home+.3*mission.segment),mission.cruise]
    nav.vel[:2] = direction
    nav.vioReady = nav.locked = mission.egoActive = True
    nav.lastCoupled = nav.lastVio = nav.lastFlow = nav.lastAlt = 4.
    mission.egoRef = object()
    return mission, nav, direction


@pytest.mark.parametrize('yaw,length',[(.0,6.),(np.pi/2,4.2),(-1.81,3.),(np.pi,8.)])
def test_rotated_anchor_and_relative_trigger(yaw, length):
    m, n, direction = flying(yaw,length)
    assert m.route == 'waypoints'
    assert not {'crossing','moving','obstacle'} & m.plan.keys()
    assert m.homeYaw == m.commandYaw == n.yaw == yaw
    assert m.cruise == pytest.approx(2.81)
    assert m.length == pytest.approx(length)
    assert m.entry == pytest.approx(m.home+direction*length)
    samples = []
    def room(p,*_):
        samples.append(p.copy())
        return .15
    m.planApproach(SimpleNamespace(margin=room))
    assert m.approach == pytest.approx(m.home+1.25*direction)
    assert all(point[2] == pytest.approx(m.cruise) for point in samples)
    assert not np.any(m.turnOffset)
    n.pos[:2] = m.home+.21*m.segment
    m.advance(4.,n)
    assert m.fault is None
    n.pos[:2] = m.home+.23*m.segment
    m.advance(4.02,n)
    assert m.injected and m.flowBypass and m.outageAt(4.03) == (True,False)
    n.lastFlow = n.lastAlt = 4.3
    n.pos[:2] = m.goal-.76*direction
    m.advance(4.30,n)
    assert m.flowBypass
    n.pos[:2] = m.goal-.74*direction
    m.advance(4.32,n)
    assert not m.flowBypass and m.stage == 'brake'


def test_high_speed_reserves_longer_braking_distance():
    m,n,direction = flying(-.66,7.)
    m.advance(4.,n)
    n.pos[:2] = m.goal-1.35*direction
    n.vel[:2] = direction*2.8
    n.lastFlow = n.lastAlt = 4.3
    m.advance(4.3,n)
    assert not m.flowBypass and m.stage == 'brake'


@pytest.mark.parametrize('fault',[0,1])
def test_loss_without_injection_brakes_immediately(fault):
    m,n,_ = flying(1.8,5.,fault=fault)
    n.lastVio = n.lastCoupled = 3.7
    m.online = True
    m.step(4.,n,True,True,.58)
    assert m.fault == 4. and not m.injected
    assert not m.flowBypass and not m.online
    assert m.outage == 0. and m.outageAt(4.) == (False,False)
    assert m.stage == 'brake' and m.scanAt == 4. and not n.locked
    np.testing.assert_allclose(m.hold,n.pos[:2]+.32*n.vel[:2])
    events = [event for _,event,_ in m.status]
    assert 'vio_lost' in events and 'relock_start' in events
    assert 'vio_off' not in events and 'flow_bypass' not in events


@pytest.mark.parametrize('state',['never_updated','recent','hover','old_flow','old_range','probe'])
def test_no_false_loss_on_launch_or_missing_aids(state):
    m,n,_ = flying(1.8,5.,fault=0)
    n.lastVio = n.lastCoupled = 3.7
    if state=='never_updated':
        n.lastVio=-100.
    elif state=='recent':
        n.lastVio=3.76
    elif state=='hover':
        n.vel[:]=0.
    elif state=='old_flow':
        n.lastFlow=3.7
    elif state=='old_range':
        n.lastAlt=3.7
    else:
        m.departProbe=True
    m.step(4.,n,True,True,.58)
    assert m.stage=='out' and m.fault is None


def test_direct_return_rechecked_from_current_dock():
    m,_,_ = flying(np.pi/2,5.)
    def room(p,*_):
        return -.1 if 2.3<p[1]<2.5 else .12
    m.planApproach(SimpleNamespace(margin=room))
    assert not m.directReturn


def test_cross_section_tracks_shifted_map_and_empty_band():
    arena = SimpleNamespace(
        small=np.array([[[91.,-32.,1.],[91.16,-32.,1.],[91.,-31.88,1.]]]),
        large=np.empty((0,3,3)))
    occupied = crossSection(arena,1.)
    np.testing.assert_allclose(occupied.min(axis=0),[91.,-32.])
    np.testing.assert_allclose(occupied.max(axis=0),[91.16,-31.88])
    assert crossSection(arena,2.).shape == (0,2)
