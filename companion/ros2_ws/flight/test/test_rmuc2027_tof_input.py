"""实测分区帧接入格式与时序。无需 Gazebo、地图或模拟测距器。"""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from onboard.rmuc2027_tof_input import TofFrame, TofInput


def makeInput(zones=16):
    observations = []
    controller = SimpleNamespace(needsEdges=True, tick=lambda t,m,n,o: observations.append(o))
    rays = np.zeros((zones, zones, 3))
    rays[:,:,0] = 1.
    rays[:,0,1] = .75
    stream = TofInput(controller, rays=rays, offset=[.05,0.,0.])
    mission = SimpleNamespace(stage='out', home=np.zeros(2), goal=np.array([7.,3.]), bypass=None)
    nav = SimpleNamespace(pos=np.array([2.,3.,1.]), vel=np.zeros(3), yaw=0., yawOffset=0., epoch=1)
    return stream, mission, nav, observations


@pytest.mark.parametrize('zones', [16,32])
@pytest.mark.parametrize('encoding,value', [('slant_mm',1250), ('axial_mm',1000), ('axial_m',1.)])
def test_measurement_with_calibration_and_status_mask(zones,encoding,value):
    stream,mission,nav,observations = makeInput(zones)
    values = np.zeros((zones,zones), dtype=np.uint16 if encoding.endswith('_mm') else float)
    values[7,0] = value
    values[7,2] = value
    values[8,8] = 65535 if encoding.endswith('_mm') else np.nan
    mask = np.ones_like(values,dtype=bool)
    mask[7,2] = False
    sample = TofFrame(1., values, encoding, valid=mask)
    assert stream.consume(1., mission, nav, np.eye(3), 0, sample)
    cloud,lane,edge = observations[0]
    np.testing.assert_allclose(cloud, [[3.05,3.75]])
    assert len(lane)==0 and edge.tolist()==[True]


def test_delayed_measurement_between_control_ticks():
    stream,mission,nav,observations = makeInput()
    stream.consume(1., mission, nav, np.eye(3), 0, None)
    nav.pos[0] += .16
    nav.yaw = nav.yawOffset = np.pi/2
    stream.consume(1.08, mission, nav, np.eye(3), 1, None)
    nav.pos[0] += .1
    values = np.zeros((16,16),dtype=np.uint16)
    values[8,8] = 1000
    assert stream.consume(1.12, mission, nav, np.eye(3), 2, TofFrame(1.04,values))
    cloud,_,_,stamp = observations[-1]
    np.testing.assert_allclose(cloud, [[2.08,3.]]+np.sqrt(.5)*1.05)
    assert stamp==1.04 and observations[:2]==[None,None]


@pytest.mark.parametrize('sample', [
    TofFrame(.8, np.ones((16,16))),      # 第一条估计之前
    TofFrame(1.2, np.ones((16,16))),     # 未采集
    TofFrame(np.nan, np.ones((16,16))),
    TofFrame(1., np.ones((32,32))),
    TofFrame(1., np.ones((16,16)), 'unknown'),
    TofFrame(1., np.ones((16,16)), valid=np.zeros((16,16),bool)),
    TofFrame(1., np.full((16,16),np.nan)),
    TofFrame(1., np.zeros((16,16))),
])
def test_invalid_frame_does_not_refresh_controller(sample):
    stream,mission,nav,observations = makeInput()
    assert not stream.consume(1., mission, nav, np.eye(3), 0, sample)
    assert observations == [None] and stream.reason


def test_reject_duplicate_late_and_cross_reset_interpolation():
    stream,mission,nav,observations = makeInput()
    empty = TofFrame(1., np.zeros((16,16)), noReturn=True)
    assert stream.consume(1., mission, nav, np.eye(3), 0, empty)
    assert not stream.consume(1.04, mission, nav, np.eye(3), 1, empty)
    nav.epoch += 1
    assert not stream.consume(1.08, mission, nav, np.eye(3), 2, TofFrame(1.06,np.ones((16,16))))
    assert not stream.consume(1.29, mission, nav, np.eye(3), 3, TofFrame(1.08,np.ones((16,16))))
    assert observations[1:]==[None,None,None] and stream.lastStamp == 1.
