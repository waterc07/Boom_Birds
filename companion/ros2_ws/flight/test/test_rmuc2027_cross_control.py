"""三箱横穿的控制接口。用已有测距和估计值构造，测试不启动 PX4。"""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulation.rmuc2027_gz_hover import GazeboVehicle
from navigation.rmuc2027_dynamic import abruptTurn, shadowVolume
from rmuc2027_station.mission_plan import HOME
from mission.rmuc2027_waypoints import WaypointMission


@pytest.mark.parametrize('rate,mask,sent',[(None,7,0.),(.6,3,-.6),(-.5,3,.5),(0.,3,0.)])
def test_enu_yaw_rate_to_ned(rate,mask,sent):
    rows=[]
    v=SimpleNamespace(offset=0.,sim=5.,target=8,link=SimpleNamespace(
        set_attitude_target_send=lambda *args:rows.append(args)))
    GazeboVehicle.setAttitude(v,0.,0.,np.pi/2,.25,yawFeed=rate)
    packet,=rows
    assert packet[3]==mask
    assert np.allclose(packet[4],[2**-.5,0.,0.,-2**-.5])
    assert packet[7]==sent and packet[8]==.25


def line(v):
    return dict(t=np.array([0.,1.]),v=np.tile(v,(2,1)))


@pytest.mark.parametrize('candidate,reject',[([.8,.1],False),([.02,.01],False),
                                             ([.1,.8],True),([-1.,0.],True)])
def test_change_of_direction(candidate,reject):
    assert abruptTurn(line(candidate),line([1.,0.]),0.,0.)==reject


def test_shadow_does_not_discard_real_returns():
    axis=np.array([1.,0.])
    cloud=np.array([[1.,.08],[1.1,.01],[1.2,.11],[3.,1.5]])
    volume=shadowVolume(cloud,np.zeros(2),axis,4.,None)
    assert np.allclose(volume[:4],cloud)
    assert len(volume)>4 and volume[4:,0].min()>=1.
    assert volume[4:,0].max()<3.2
    assert np.array_equal(shadowVolume(cloud+1,np.zeros(2),axis,4.,None),cloud+1)


def test_no_feed_during_vio_reset():
    plan=dict(name='east',moving=1,crossing=[{}],gap=2.2,fault=2,
              points=[dict(x=x,y=4.,speed=1.56,h=.58,hold=0.) for x in (-1.4,1.6)])
    m=WaypointMission(plan)
    m.stage='brake'
    m.yawFeed=.8
    m.goal=np.array(HOME[:2])
    n=SimpleNamespace(pos=np.array(HOME),vel=np.zeros(3),yaw=1.,lastVio=0.)
    m.control(1.,n,up=np.array([0.,0.,1.]))
    assert m.yawFeed is None
