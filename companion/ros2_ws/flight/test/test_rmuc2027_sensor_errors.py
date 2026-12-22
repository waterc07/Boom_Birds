"""Gazebo IMU 误差与去旋光流。"""
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulation.rmuc2027_sensor_errors import SensorErrors
from perception.rmuc2027_downward import measureVelocity


def test_seed_and_profile():
    a,b = SensorErrors(),SensorErrors('stress')
    for _ in range(5):
        np.testing.assert_allclose(3*a.rates(np.zeros(2)),b.rates(np.zeros(2)))
    assert not np.array_equal(a.bias,SensorErrors(seed=28).bias)
    np.testing.assert_array_equal(a.bias,SensorErrors().bias)


def test_lk_flow_consistent():
    raw = np.array([.12,-.27])
    gyro = np.array([.1,.2,-.05])
    obs = dict(quality=160,gyro=gyro,flow=raw,distance=1.5,
               velocity_flu=measureVelocity(raw,gyro,1.5))
    errors = SensorErrors()
    errors.perturb(obs)
    assert not np.array_equal(obs['flow'],raw)
    np.testing.assert_allclose(obs['velocity_flu'],measureVelocity(obs['flow'],gyro,1.5))
    assert obs['quality']==160
    errors.perturb(dict(velocity_flu=None))
    obs['quality']=0
    before=obs['flow'].copy()
    errors.perturb(obs)
    np.testing.assert_array_equal(obs['flow'],before)


@pytest.mark.parametrize('profile',['baseline','nominal','stress'])
def test_sensor_sdf(tmp_path,profile):
    axes=''.join(f'<{k}><noise type="gaussian"><mean>0</mean><stddev>.001</stddev></noise></{k}>' for k in 'xyz')
    imu=''.join(f'<{k}>{axes}</{k}>' for k in ('angular_velocity','linear_acceleration'))
    model=ET.fromstring(f'<model><link><sensor type="imu"><imu>{imu}</imu></sensor></link></model>')
    before=ET.tostring(model)
    errors=SensorErrors(profile)
    errors.applyImu(model,tmp_path)
    saved=json.loads((tmp_path/'sensor-errors.json').read_text())
    assert saved['profile']==profile
    assert all(n.text=='.001' for n in model.iter('stddev'))
    if profile=='baseline':
        assert ET.tostring(model)==before
        np.testing.assert_array_equal(errors.rates(np.ones(2)),np.ones(2))
    else:
        np.testing.assert_allclose([float(n.text) for n in model.iter('mean')],errors.bias.ravel())
        assert len(list(model.iter('dynamic_bias_stddev')))==6
