"""空地回放只提交测量，不创建 Gazebo 或 PX4。"""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_flat_navigation import FlatNavigation
from control.rmuc2027_flight_core import FlightCore


@pytest.fixture
def flight():
    plan=dict(terrain='flat',name='simple',team='blue',start=dict(x=1,y=2,yaw=0),
              points=[dict(x=3,y=2,h=.9,speed=1.2,hold=0)],target=None,radar=dict(x=6.,y=2.5,z=1.3,yaw=180.))
    return FlatNavigation(plan,.4,.03)


def test_flow_and_control_are_paired(flight,monkeypatch):
    assert isinstance(flight.core, FlightCore)
    att=np.eye(3)
    with pytest.raises(ValueError):
        flight.step(0.,.02,att)
    with pytest.raises(ValueError):
        flight.measure(0.,.02,att,[0.,np.nan],.03)
    flight.measure(1.,.02,att,[1.,0.],.03)
    np.testing.assert_allclose(flight.nav.pos,[1.0006,2.,.03])
    with pytest.raises(ValueError):
        flight.measure(1.,.02,att,[0.,0.],.03)
    command=(.1,.2,.3,.4)
    def track(t,nav,attitude,goal,heading,feed,stage,ground):
        assert t==1. and stage=='takeoff' and ground==.03 and nav is flight.nav
        np.testing.assert_allclose(goal,[1.,2.,0.])
        assert feed[2]>0.
        return command
    monkeypatch.setattr(flight.core,'track',track)
    assert flight.step(1.,.02,att)==command
    with pytest.raises(ValueError):
        flight.step(1.,.02,att)


def test_early_return_and_touch(flight):
    att=np.eye(3)
    flight.index=15.
    flight.nav.pos[:]=[1.3,2.,.9]
    flight.measure(2.,.02,att,[0.,0.],.9)
    assert np.isfinite(flight.step(2.,.02,att,returning=True)).all()
    assert flight.returning
    assert not any(p['stage']=='out' for p in flight.frames[16:])
    flight.index=len(flight.frames)-1
    for t,thrust in [(4.,.4*.94),(4.3,0.)]:
        flight.measure(t,.02,att,[0.,0.],.03)
        assert flight.step(t,.02,att)[3]==pytest.approx(thrust)
    assert flight.touch==4.


def test_same_feedback_for_zero_feed_and_point_reference():
    from types import SimpleNamespace
    from mission.rmuc2027_guidance import AttitudeMission
    from control.rmuc2027_flight_core import REFERENCE_HOVER
    nav=SimpleNamespace(pos=np.array([.11,.09,.81]),vel=np.array([.14,-.18,.03]),yaw=0.)
    goal=np.array([.3,.02,.84])
    uc=AttitudeMission.__new__(AttitudeMission)
    uc.stage,uc.speed,uc.targetZ,uc.dockZ='out',1.,goal[2],.03
    uc.reference=lambda t:(goal[:2],1.,0.)
    point=uc.control(1.,nav,up=np.array([0.,0.,1.]))
    trajectory=FlightCore(REFERENCE_HOVER).track(1.,nav,np.eye(3),goal,0.,np.zeros(3),'out',.03)
    np.testing.assert_allclose(point,trajectory,atol=1.e-12)
