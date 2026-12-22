"""27UC SIH 参数、传感器和机脚几何。无需启动 PX4 或加载本机 CAD。"""
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_airframe175 as air
from simulation import rmuc2027_airframe340 as legacy
from scripts import rmuc2027_braking as sim
from scripts import rmuc2027_realtime as rt


@pytest.fixture
def model(tmp_path):
    folder = tmp_path/'models'/'aircraft_175g_collision'
    folder.mkdir(parents=True)
    # 使用带非零交叉项的测试张量，避免零值掩盖 FLU 到 FRD 的符号错误。
    (folder/'model.sdf').write_text('''<sdf version="1.9"><model name="example">
<link name="base_link"><inertial><mass>0.175</mass><pose>0 0 0 0 0 0</pose>
<inertia><ixx>0.00014</ixx><iyy>0.00018</iyy><izz>0.00023</izz>
<ixy>0.000002</ixy><ixz>-0.000003</ixz><iyz>0.000004</iyz></inertia>
</inertial></link></model></sdf>''')
    dyn = dict(rotors_flu_m=[[.038,-.032,-.004],[-.042,.036,-.004],
                             [.038,.036,-.004],[-.042,-.032,-.004]],
               sensors_flu_m=dict(front_left=[.049,.024,.012],front_right=[.049,-.024,.012],
                                  down=[.005,.003,-.027],flow=[-.010,.002,-.022],range=[-.012,.002,-.024]),
               foot_z_m=-.035,max_thrust_n=.85,moment_constant_m=.013,
               tau_up_s=.011,tau_down_s=.018)
    (tmp_path/'dynamics.json').write_text(json.dumps(dyn))
    return folder


def test_sih_motor_allocation_and_inertia(model):
    body = air.load(model)
    p = body.params
    assert 4*p['SIH_T_MAX']*body.hover == pytest.approx(.175*9.80665)
    assert p['SIH_T_TAU'] == pytest.approx(.0145)
    assert [p['SIH_I'+k] for k in ('XX','YY','ZZ','XY','XZ','YZ')] == pytest.approx(
        [.00014,.00018,.00023,-.000002,.000003,.000004])
    pos = np.array([[p[f'CA_ROTOR{i}_P{k}'] for k in 'XYZ'] for i in range(4)])
    torque = np.cross(pos,[0.,0.,-1.])
    torque[:,2] = [p[f'CA_ROTOR{i}_KM'] for i in range(4)]
    np.testing.assert_allclose(torque.T,[[-.034,.034,.034,-.034],
                                         [.040,-.040,.040,-.040],
                                         [.013,.013,-.013,-.013]])
    np.testing.assert_allclose(pos[:,2],.004)
    assert p['SIH_L_ROLL'] == pytest.approx(.034)
    assert p['SIH_L_PITCH'] == pytest.approx(.040)
    gains = np.array([p['MC_'+k+'RATE_K'] for k in ('ROLL','PITCH','YAW')])
    np.testing.assert_allclose(gains*np.abs(torque[0])*.85/[.00014,.00018,.00023],
                               [40.,40.,.1/.03])
    assert all(type(v) in (float,int) and np.isfinite(v) for v in p.values())


@pytest.mark.parametrize('key,value', [('max_thrust_n',.3),('tau_down_s',0.),
                                       ('rotors_flu_m',[[.02,.02,0.]]*4),
                                       ('foot_z_m',.01)])
def test_invalid_parameters(model,key,value):
    path = model.parents[1]/'dynamics.json'
    data = json.loads(path.read_text())
    data[key] = value
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        air.load(model)


@pytest.mark.parametrize('old,new', [('0.175','0.340'),('0.00023','0.0023'),
                                     ('0 0 0 0 0 0','0.1 0 0 0 0 0')])
def test_invalid_inertia(model,old,new):
    path = model/'model.sdf'
    path.write_text(path.read_text().replace(old,new))
    with pytest.raises(ValueError):
        air.load(model)


def test_geometry_and_legacy_restoration(model, tmp_path):
    body = air.load(model)
    original = air.select('340g')
    with pytest.raises(RuntimeError,match='test cleanup'):
        with sim.geometry(body):
            expected = [1.03237595,1.03237595,1.849]
            np.testing.assert_allclose(sim.sih.DOCK,expected)
            nav = sim.TimedNavigator(None,None)
            np.testing.assert_allclose(nav.pos,expected)
            m = sim.BrakingMission('east',1.,1.5,1.9)
            assert m.cruise == pytest.approx(1.849+.58)
            for module in [rt.front_render,rt.edge_fit,rt.map_relock]:
                np.testing.assert_allclose(module.LEVER,[.049,.024,.012])
            np.testing.assert_allclose(sim.downward.CAMERA,[.005,.003,-.027])
            for module in (sim.downward,rt.down_lk):
                np.testing.assert_allclose(module.FLOW,[-.010,.002,-.022])
            for module in (sim.downward,rt.recovery):
                np.testing.assert_allclose(module.RANGE,[-.012,.002,-.024])
            point = body.front + [3.,0.,0.]
            xy = rt.edge_fit.project(point[None,:],np.array([[0.,1.,0.]]),np.zeros(6))[0]
            np.testing.assert_allclose(xy[0],rt.edge_fit.CENTER)
            body.write(tmp_path,sim.downward.CENTER)
            record = json.loads((tmp_path/'airframe.json').read_text())
            np.testing.assert_allclose(record['dock_world_m'],expected)
            assert record['params']==body.params
            assert record['foot_z_m']==-.035 and record['clearance_m']==.002
            raise RuntimeError('test cleanup')
    np.testing.assert_array_equal(sim.sih.DOCK,original.dock(sim.downward.CENTER))
    for module in (rt.front_render,rt.edge_fit,rt.map_relock):
        np.testing.assert_array_equal(module.LEVER,original.front)
    np.testing.assert_array_equal(sim.downward.CAMERA,original.sensors['down'])


def test_openvins_and_front_agree_before_launch(model,tmp_path,monkeypatch):
    config=tmp_path/'templates/vio/config'
    config.mkdir(parents=True)
    (config/'kalibr_imucam_chain.yaml').write_text(
        '%YAML:1.0\ncam0:\n  T_imu_cam: [[0,0,1,0],[-1,0,0,0],[0,-1,0,0],[0,0,0,1]]\n')
    (config/'kalibr_imu_chain.yaml').write_text(
        'accelerometer_noise_density: 1\ngyroscope_noise_density: 1\n')
    (config/'estimator_config.yaml').write_text(
        'zupt_chi2_multipler: 1\nzupt_max_disparity: 1\ntry_zupt: 1\nfi_max_dist: 1\n'
        'num_pts: 1\nmin_px_dist: 1\nfast_threshold: 1\n')
    monkeypatch.setattr('scripts.rmuc2027_closed_loop.TRACK',config.parents[1])
    body=air.load(model)
    observed=[]
    def capture(binary, file, logs):
        path = file.with_name('kalibr_imucam_chain.yaml')
        matrix = np.array(json.loads(path.read_text().split('T_imu_cam: ')[1]))
        observed.append(matrix)
        return type('Stub',(),{})()
    with sim.geometry(body), patch.object(rt,'SeedVio',side_effect=capture):
        sim.configure(tmp_path/'run','unused',True,body)
    assert len(observed)==1
    np.testing.assert_allclose(observed[0][:3,3],body.front)
    np.testing.assert_array_equal(observed[0][:3,:3],[[0,0,1],[-1,0,0],[0,-1,0]])
    assert '0.049' not in (config/'kalibr_imucam_chain.yaml').read_text()


def test_lever_compensation_and_clearance(model):
    body=air.load(model)
    att=Rotation.from_euler('xyz',[.02,-.05,.85]).as_matrix()
    z=.600
    zrange=(z+att[2]@body.sensors['range'])/att[2,2]
    zflow=(z+att[2]@body.sensors['flow'])/att[2,2]
    omega=np.array([.3,.1,-.6])
    gyro=omega*[1.,-1.,-1.]
    v=np.array([.4,-.2])
    flow=(v+np.cross(omega,body.sensors['flow'])[:2])[::-1]/zflow+gyro[:2]
    obs=dict(distance=zrange,flow=flow,gyro=gyro,velocity_flu=np.zeros(2))
    with sim.geometry(body):
        altitude,touch=sim.rangeGeometry(body,obs,att)
    np.testing.assert_allclose(obs['velocity_flu'],v)
    assert altitude==pytest.approx(z)
    assert touch==pytest.approx(z-.035-.002+.0023983)
    assert obs['distance']==zrange


def test_defaults_and_old_replay(model):
    argv='--build . --out test --instance 7 --vio example --sim-only --retry --guarded'.split()
    assert sim.arguments(argv).airframe==rt.arguments(argv).airframe=='175g'
    assert rt.arguments(argv+['--airframe','340g']).airframe=='340g'
    assert sim.geometry is rt.geometry and sim.rangeGeometry is rt.rangeGeometry
    options=sim.arguments(argv+['--airframe','340g'])
    body=air.select(options.airframe)
    assert body.params==legacy.params()
    with sim.geometry(body):
        assert sim.sih.DOCK[2]==1.8448983
        assert sim.rangeGeometry(body,dict(distance=.9),np.eye(3))==(.9,.9)
    with pytest.raises(ValueError):
        air.select('340g',model)
