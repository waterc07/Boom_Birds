"""仅用内存中的 IMU 和 MAVLink 消息测试飞行台时间记录。"""
import csv
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_gz_hover as gz


def test_callbacks_and_workers_have_disjoint_cpu_sets():
    from simulation.rmuc2027_sim_runtime import cpuGroups
    available=set(range(1,49,2))
    groups=cpuGroups(available)
    assert set(groups)=={'pilot','vision','px4','gazebo','transport'}
    assert set().union(*groups.values())==available
    assert sum(map(len,groups.values()))==len(available)
    assert 'transport' not in cpuGroups(set(range(16)))


def test_queued_imu_preserves_pose_for_next_fresh_packet():
    from scripts.rmuc2027_braking import packetAction
    stamp=10.060
    last=10.
    statuses=[]
    for imu,age in [(10.01,.020),(10.04,.024),(10.048,.001),(10.052,.002)]:
        reason=gz.pairStatus(imu,stamp,last,age)
        statuses.append(reason)
        if not reason:
            last=stamp
    assert statuses==['skew','queue','','repeat']
    assert gz.pairStatus(10.080,10.090,last,-.002)=='queue'
    assert packetAction(10.212,last,.001)=='stall'
    assert packetAction(10.212,last,.025)=='stall'


def test_pose_probe_stamps_receipt_without_replacing_stamp(tmp_path):
    v = gz.GazeboVehicle.__new__(gz.GazeboVehicle)
    v.moverSizes,v.records,v.poseTiming=[],[],[]
    v.probe=gz._FlightProbe(tmp_path/'root','field')
    stamp=SimpleNamespace(sec=23,nsec=250000000)
    q=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)
    p=SimpleNamespace(name=gz.FRAME,position=q,orientation=q)
    v.onPose(SimpleNamespace(header=SimpleNamespace(stamp=stamp),pose=[p]))
    t,begin,end,cpu,cpuEnd=v.poseTiming[0]
    assert begin<=end and cpu<=cpuEnd and t==v.records[0][0]==23.25


def test_logger_rates_use_private_storage(tmp_path):
    root = tmp_path/'root'
    root.mkdir()
    shared = tmp_path/'shared'
    shared.mkdir()
    (root/'etc').symlink_to(shared, target_is_directory=True)
    probe = gz._FlightProbe(root, 'field')
    assert not list(shared.iterdir())
    config = root/'fs/etc/logging/logger_topics.txt'
    lines = config.read_text().splitlines()
    assert 'vehicle_attitude_setpoint 0 0' in lines
    assert 'sensor_accel 0 0' in lines
    assert len(lines)==len(probe.topics)
    assert probe.topic=='/world/field/model/aircraft_175g/link/base_link/sensor/imu_sensor/imu'
    with pytest.raises(FileExistsError):
        gz._FlightProbe(root, 'other')


def test_imu_does_not_share_vehicle_time_or_navigation_state(tmp_path):
    probe = gz._FlightProbe(tmp_path/'root','field')
    stamp = SimpleNamespace(sec=18, nsec=123)
    msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp),
                          linear_acceleration=SimpleNamespace(x=1.,y=2.,z=3.),
                          angular_velocity=SimpleNamespace(x=.4,y=.5,z=.6))
    before = gz.time.monotonic_ns()
    probe.receive(msg)
    after = gz.time.monotonic_ns()
    stamp.nsec += 1
    assert not (tmp_path/'gz_imu.csv').exists()
    probe.save(tmp_path)
    with (tmp_path/'gz_imu.csv').open() as stream:
        row, = csv.DictReader(stream)
    assert int(row['stamp_ns'])==18_000_000_123
    assert before<=int(row['callback_ns'])<=after
    assert [float(row[k]) for k in 'ax ay az gx gy gz'.split()]==[1.,2.,3.,.4,.5,.6]


@pytest.mark.parametrize('feed', [None, .5])
def test_successful_setpoint_matches_wire_values(tmp_path,feed):
    v = gz.GazeboVehicle.__new__(gz.GazeboVehicle)
    v.link = Mock()
    v.offset, v.sim, v.target = 1.4, 2.346, 8
    v.probe = gz._FlightProbe(tmp_path/'root','field')
    before = gz.time.monotonic_ns()
    v.setAttitude(-.14, .23, 2.97, .85, yawFeed=feed)
    after = gz.time.monotonic_ns()
    args = v.link.set_attitude_target_send.call_args.args
    v.link.set_attitude_target_send.side_effect = OSError()
    with pytest.raises(OSError):
        v.setAttitude(0.,0.,0.,0.)
    v.probe.save(tmp_path)
    with (tmp_path/'setpoints.csv').open() as stream:
        row, = csv.DictReader(stream)
    assert float(row['pose_s'])==v.sim
    assert before<=int(row['begin_ns'])<=int(row['sent_ns'])<=after
    assert int(row['mask'])==args[3]
    np.testing.assert_allclose([float(row[k]) for k in 'qw qx qy qz'.split()],args[4])
    assert float(row['yaw_rate'])==args[7]
    assert float(row['thrust'])==args[8]==.78

