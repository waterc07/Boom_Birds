"""27UC Gazebo/PX4 姿态换算与悬停控制。不启动模拟器。"""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock
from xml.etree import ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_gz_hover as gz


@pytest.fixture
def scene(tmp_path):
    folder = tmp_path/'scene'
    folder.mkdir()
    (folder/'world.sdf').write_text("""<sdf version="1.9"><world name="check">
<physics><real_time_factor>1</real_time_factor></physics>
<plugin name="gz::sim::systems::SceneBroadcaster"/>
<plugin name="gz::sim::systems::Magnetometer"/>
<plugin name="gz::sim::systems::Sensors"/>
<model name="aircraft_175g"><pose>.91 1.03 1.84 0 0 2.356</pose>
<link name="base_link"><inertial><mass>.1746</mass></inertial>
<sensor name="left" type="camera"/><sensor name="mag" type="magnetometer"/>
<sensor name="flow" type="custom"/><sensor name="range" type="gpu_lidar"/>
<sensor name="gps" type="navsat"/><sensor name="imu" type="imu"/>
<sensor name="baro" type="air_pressure"/><collision name="foot"/></link>
<link name="motors"><inertial><mass>.0004</mass></inertial></link>
</model></world></sdf>""")
    return folder


def test_external_images_keep_physics_and_imu(scene, tmp_path):
    saved = (scene/'world.sdf').read_bytes()
    assert gz.physicsWorld(scene, tmp_path) == ('check', 2.356)
    assert (scene/'world.sdf').read_bytes() == saved
    world = ET.parse(tmp_path/'physics.sdf').find('world')
    assert world.find("model/link/collision[@name='foot']") is not None
    assert len(world.findall('model/link/inertial')) == 2
    assert {s.get('name') for s in world.findall('model/link/sensor')} == {'mag', 'imu', 'baro'}
    assert world.findtext('plugin/use_units_gauss') == 'false'
    assert world.findtext('plugin/use_earth_frame_ned') == 'false'
    assert world.findtext('plugin/dynamic_pose_hertz') == '125'


@pytest.mark.parametrize('old,new', [('.1746', '.3396'),
                                    ('>1</real_time_factor>', '>2</real_time_factor>'),
                                    ('aircraft_175g', 'aircraft_340g')])
def test_reject_wrong_vehicle_or_factor(scene, tmp_path, old, new):
    world = scene/'world.sdf'
    world.write_text(world.read_text().replace(old, new))
    with pytest.raises(ValueError):
        gz.physicsWorld(scene, tmp_path)


def quaternion(r):
    x, y, z, w = r.as_quat()
    return SimpleNamespace(q1=w, q2=x, q3=y, q4=z)


def test_align_only_before_arm_and_invert_command():
    vehicle = gz.GazeboVehicle.__new__(gz.GazeboVehicle)
    vehicle.attached = False
    vehicle.yaw0 = np.deg2rad(135.)
    vehicle.attitude(quaternion(Rotation.from_euler('z', -.73)))
    np.testing.assert_allclose(vehicle.att, Rotation.from_euler('z', vehicle.yaw0).as_matrix(),
                               atol=1.e-12)
    vehicle.attached = True
    vehicle.target = 4
    vehicle.sim = 10.
    vehicle.link = Mock()
    vehicle.setAttitude(-.14, .23, 2.97, .28)
    args = vehicle.link.set_attitude_target_send.call_args.args
    assert args[:4] == (10000, 4, 1, 7)
    assert args[-1] == pytest.approx(.28)
    vehicle.attitude(quaternion(Rotation.from_quat(np.roll(args[4], -1))))
    np.testing.assert_allclose(vehicle.att, Rotation.from_euler('ZYX', [2.97, .23, -.14]).as_matrix(),
                               atol=1.e-12)
    assert vehicle.offset == pytest.approx(vehicle.yaw0-.73)


def test_hover_controller():
    level = np.zeros(3)
    yaw = np.pi/2
    assert gz.hoverCommand(level, level, yaw, level, .275) == pytest.approx((0., 0., yaw, .275))
    roll, pitch, _, high = gz.hoverCommand(level, level, yaw, np.ones(3), .275)
    assert roll > 0 and pitch > 0 and high > .275
    roll, pitch, _, low = gz.hoverCommand(level, np.array([.1, .1, .1]), yaw, level, .275)
    assert roll < 0 and pitch < 0 and low < .275


def test_renderer_shutdown_stays_in_vehicle_partition(tmp_path):
    pytest.importorskip("gz.msgs10.server_control_pb2")
    server = Mock()
    server.poll.side_effect = [None, 0]
    node = Mock()
    node.request.return_value = True, SimpleNamespace(data=True)
    gz.GazeboVehicle.stopRenderer(SimpleNamespace(folder=tmp_path, server=server, node=node))
    service, request, *_ = node.request.call_args.args
    assert service == '/server_control' and request.stop
    server.wait.assert_called_once_with(timeout=5.)
    assert not (tmp_path/'gazebo.exit').exists()


def test_renderer_crash_no_restart_or_clean_exit(tmp_path):
    vehicle = SimpleNamespace(folder=tmp_path, server=Mock(), node=Mock())
    vehicle.server.poll.return_value = -9
    gz.GazeboVehicle.stopRenderer(vehicle)
    vehicle.node.request.assert_not_called()
    assert not (tmp_path/'gazebo.exit').exists()
