"""共用导航入口的坐标、时间和重定位门限。"""
from concurrent.futures import Future
from dataclasses import fields
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from mission.rmuc2027_guidance import MovingMap, TimedNavigator
from navigation.rmuc2027_navigation import NavigationRuntime, Telemetry, FrontInput
from onboard.rmuc2027_onboard import checkedRoute
from navigation.rmuc2027_recovery import DockAnchor
from mission.rmuc2027_waypoints import WaypointMission


def mission():
    anchor=DockAnchor([4.,-3.,1.2],-.57,[4.,-3.,1.23],[0.,0.,-.02])
    m=WaypointMission(dict(points=[dict(x=4.6,y=-2.,h=.45,speed=1.,hold=0.)],
                           gap=2.2,fault=0),anchor=anchor)
    n=TimedNavigator(None,None,anchor=anchor)
    return m,n


def runtime(m,n):
    return NavigationRuntime(mission=m,nav=n,mapper=MovingMap(None,None,[]),pool=None,
            airframe=SimpleNamespace(hover=.28),front=FrontInput(),vio=None,depth=None)


def test_sensor_contract():
    assert {f.name for f in fields(Telemetry)}=={'stamp','attitude','imu','armed','offboard','landed'}
    m,n=mission()
    m.dockZ+=.03
    with pytest.raises(ValueError,match='dock'):
        runtime(m,n)


def test_front_never_uses_pose_before_start_or_stale_image():
    q=FrontInput()
    _,n=mission()
    q.history.append(n.snapshot(1.,np.eye(3)))
    pic=np.zeros((480,640),np.uint8)
    assert q.push(.999,pic) and q.pick(1.,1) is None
    assert q.push(1.,pic)
    pic[:]=255
    assert q.pick(1.,1)[1].max()==0 and q.pick(1.,1) is None
    assert q.push(1.02,pic) and q.pick(1.01,2) is None
    assert q.pick(1.14,2) is None


def test_cannot_leave_dock_on_imu_only():
    m,n=mission()
    runtime(m,n)
    n.pos[2]=m.cruise
    m.step(1.,n,True,True,.01)
    assert m.stage=='takeoff'
    n.lastVio=4.
    m.step(4.,n,True,True,.46)
    assert m.stage=='takeoff'
    n.lastVio=6.1
    m.step(6.1,n,True,True,.46)
    assert m.stage=='abort' and m.reason=='dock_anchor_missing'


def test_discard_duplicate_downward_sample():
    m,n=mission()
    r=runtime(m,n)
    pkt=Telemetry(1.,np.eye(3),[[1.,0.,0.,0.,0.,0.,9.81]],False,False)
    with pytest.raises(ValueError,match='downward'):
        r.advance(pkt,dict(image_t=.99))
    assert r.lastTick is None


@pytest.mark.parametrize('sign',[-1.,1.])
def test_ambiguous_first_view_moves_on_without_accepting(sign):
    m,n=mission()
    m.stage,m.fault,m.stop='probe',1.,1.8
    m.firstFrame,m.scanYaw,m.scanSign=1.3,0.,sign
    a=Rotation.from_euler('z',m.sweep).as_matrix()
    mapper=MovingMap(None,None,[])
    job=Future()
    mapper.job=job,n.snapshot(3.1,a),True,False,True,True
    job.set_result(dict(ok=False,reason='ambiguous',support=1200,residual=.4))
    n.lastAlt=n.lastFlow=3.5
    before=m.sweep
    mapper.poll(3.5,m,n)
    assert m.sweep*sign>before*sign and m.scanRetry is not None
    assert m.confirm==0 and not mapper.matched and not m.crossChecked
    np.testing.assert_allclose(n.pos,n.anchor.dock)


@pytest.mark.parametrize('stage',['align','descend','touch','cut'])
def test_landing_ignores_delayed_map_result(stage):
    m,n=mission()
    m.stage=stage
    mapper=MovingMap(None,None,[])
    job=Future()
    mapper.job=job,n.snapshot(1.,np.eye(3)),False,False,False,False
    job.set_result(None)
    mapper.poll(1.04,m,n)
    assert mapper.events[0]['reason']=='expired'


@pytest.mark.parametrize('bad',[[],[{}],[dict(x=np.nan,y=0,h=.45,speed=1.)],
                                [dict(x=4.,y=0.,h=.45,speed=50.)]])
def test_reject_malformed_task(bad):
    m,n=mission()
    with pytest.raises(ValueError):
        checkedRoute(dict(points=bad),n.anchor,None)


def test_aircraft_task_snapshot():
    m,n=mission()
    route=checkedRoute(m.plan,n.anchor,SimpleNamespace(margin=lambda *a:1.))
    m.plan['points'][0]['x']=-3.
    assert route['points'][0]['x']==4.6
    assert route['fault']==0 and route['manual'] is False


@pytest.mark.parametrize('sign', [-1., 1.])
def test_ambiguous_second_view_rechecks_new_heading_only_once(sign):
    m, n = mission()
    m.stage, m.fault, m.stop, m.waitForMap = 'settle', 1., 1.8, True
    m.firstFrame, m.scanYaw, m.scanSign = 1.3, 0., sign
    mapper = MovingMap(None, None, [])
    mapper.firstYaw, mapper.matched = 0., True
    n.locked = False
    before = m.sweep
    for t in (3., 4.):
        pending = Future()
        capture = (t-.8, np.array([0., 0., 0., .46*sign, 0., 0.]), None, n.shift.copy(), None)
        mapper.job = pending, capture, True, True, True, True
        pending.set_result(dict(ok=False, reason='ambiguous', support=900, residual=.62))
        n.lastAlt = n.lastFlow = t
        n.yaw = before
        mapper.poll(t, m, n)
        assert not m.crossChecked and not n.locked and m.confirm == 0
        if t == 3.:
            assert m.status[-1][1] == 'scan_recheck' and m.sweep == before
    assert m.status[-1][1] == 'scan_retry' and abs(m.sweep) > abs(before)


@pytest.mark.parametrize('outage', [(False, False), (True, False), (True, True)])
def test_async_observation_stays_with_exposure_or_is_discarded(outage):
    from unittest.mock import Mock
    m, n = mission()
    r = runtime(m, n)
    r.airframe.name = '340g'
    r.pool = Mock()
    r.observer = Mock()
    r.radar = Mock()
    r.mapper = Mock()
    r.shock = None
    n.processDown = Mock()
    m.step = Mock()
    m.stage = 'out'
    capture = n.snapshot(1., np.eye(3))
    r.pending = Future()
    r.pending.set_result((capture, None, None, 'radar', ['observation']))
    r.front.push(1.08, np.zeros((480, 640), np.uint8))
    r.advance(Telemetry(1.08, np.eye(3), [[1.08, 0., 0., 0., 0., 0., 9.81]], True, True),
              dict(image_t=1.08, distance=.8), outage=outage)
    if outage[0]:
        r.observer.receive.assert_not_called()
    else:
        r.observer.receive.assert_called_once_with(1.08, capture, ['observation'])
        r.radar.fuse.assert_called_once_with(1.08, capture, 'radar', n, 'out')
        assert r.pool.submit.call_args.args[3][0] == 1.08
