"""27UC Gazebo 东线。只构造导航输入和四板几何，不启动仿真。"""
from pathlib import Path
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulation.rmuc2027_airframe175 import Airframe
from scripts.rmuc2027_braking import GazeboMission, arguments, gazeboAirframe, geometry
from perception.rmuc2027_plates import layout
from perception import rmuc2027_downward as down
from navigation import rmuc2027_recovery as recovery
from simulation import rmuc2027_sih as sih


def test_only_175_defaults_to_v1():
    args = '--build b --vio binary --out a --instance 6 --sim-only --retry --guarded'.split()
    assert arguments(args).deck == 'v1'
    assert arguments(args+['--airframe','340g']).deck == 'single'
    with pytest.raises(SystemExit):
        arguments(args+['--gazebo-scene','a','--deck','single'])


def test_brake_uses_age_not_outage_switch():
    mission = GazeboMission('east',3.,1.9,2.2,'vio')
    mission.stage = 'out'
    mission.goal = np.array([4.,4.])
    n = SimpleNamespace(vel=np.array([2.72,0.,0.]), pos=np.array([.5,4.,mission.cruise]),
                        yaw=0.,lastVio=1.)
    mission.targetZ = mission.cruise
    def pitch(t):
        return mission.control(t,n,up=np.array([0.,0.,1.]))[1]
    assert pitch(1.08)>0
    mission.fault = 1.
    assert pitch(1.08)>0
    mission.fault = None
    assert pitch(1.14)<0
    assert mission.stage=='out'


def test_braking_setpoint_stays_clear_of_east_step():
    m = GazeboMission('east',3.,2.45,2.3,'vio')
    m.stage,m.since,m.started,m.fault = 'brake',3.,1.,2.76
    n = SimpleNamespace(pos=np.array([2.79,4.19,m.cruise]),vel=np.zeros(3),
                        lastFlow=3.5,lastAlt=3.5)
    m.step(3.5,n,True,True,1.)
    assert m.stage=='settle' and m.goal[0]<=2.38
    m.online = True
    m.quietSince = 3.5
    m.step(3.8,n,True,True,1.)
    assert m.stage=='probe' and m.goal[0]<m.hold[0]
    m.step(4.3,n,True,True,1.)
    assert (m.stage,m.reason)==('abort','flow_or_range_lost')


def test_no_sih_clearance_or_stale_plate_transform(tmp_path):
    world=ET.Element('world')
    _,center,yaw=layout()[0]
    model=ET.SubElement(world,'model',name='aircraft_175g')
    ET.SubElement(model,'pose').text=f'{center[0]} {center[1]} 1.844 0 0 {yaw}'
    for i,xyz,yaw in layout():
        board=ET.SubElement(world,'model',name='aircraft_landing_deck'+('' if i==1 else f'_P{i:02}'))
        ET.SubElement(board,'pose').text=f'{xyz[0]} {xyz[1]} 1.806 0 0 {yaw-np.pi/2}'
        node=board
        for k in ('link','collision','geometry','box','size'):
            node=ET.SubElement(node,k)
        node.text='.188 .166 .012'
    sdf=ET.Element('sdf')
    sdf.append(world)
    ET.ElementTree(sdf).write(tmp_path/'world.sdf')
    (tmp_path/'px4-params.json').write_text('{"MPC_THR_HOVER":0.275}')
    (tmp_path/'aircraft-config.yaml').write_text('aircraft_name: aircraft_175g')
    sensors={k:np.zeros(3) for k in ('flow','range','down')}
    original=Airframe('175g',{},np.zeros(3),sensors,-.030,{})
    vehicle=gazeboAirframe(original,tmp_path,center)
    prior=down.CENTER.copy()
    with geometry(vehicle,center):
        np.testing.assert_allclose(sih.DOCK,center+[0.,0.,.030])
        np.testing.assert_allclose(recovery.CENTER,center)
        assert vehicle.hover==.275
    np.testing.assert_allclose(down.CENTER,prior)
    np.testing.assert_allclose(original.dock(center),center+[0.,0.,.032])
    world.remove(board)
    ET.ElementTree(sdf).write(tmp_path/'world.sdf')
    with pytest.raises(ValueError,match='plate 4'):
        gazeboAirframe(original,tmp_path,center)
