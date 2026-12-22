"""340 g SIH 参数、力矩方向与惯量，无 PX4 进程。"""
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_airframe340 as model


def test_inertia_from_source_principal_axes():
    # USD manifest 的四元数顺序为 wxyz，独立于 SDF 欧拉角解析。
    wxyz = [.003210357390344143, .9987491369247437, -.001401343266479671, .04987871274352074]
    rot = Rotation.from_quat(np.roll(wxyz, -1)).as_matrix()
    frd = np.diag([1., -1., -1.]) @ rot
    principal = [.0005014530615881085, .0006617815815843642, .0009460773435421288]
    expected = frd @ np.diag(principal) @ frd.T
    values = model.params()
    actual = np.array([[values['SIH_I'+''.join(sorted(a+b))] for a in 'XYZ'] for b in 'XYZ'])
    np.testing.assert_allclose(actual, expected, rtol=0., atol=1.e-11)
    assert np.linalg.det(actual.astype('f4') * 100.) > np.finfo('f4').eps
    assert np.all(np.linalg.eigvalsh(actual) > 0.)


def test_hover_balances_gravity_at_linear_sih_input():
    p = model.params()
    assert p["SIH_MASS"] == .340
    assert p["SIH_T_MAX"] == 1.495514125
    assert p["CA_ROTOR_COUNT"] == 4
    assert p["THR_MDL_FAC"] == 0.
    assert 0. < model.hover() == p["MPC_THR_HOVER"] < 1.
    assert 4*p["SIH_T_MAX"]*model.hover() == pytest.approx(.340*9.80665)
    assert model.hover() == pytest.approx(.55737704918)


def test_px4_x_motor_order_and_sihtorque():
    p = model.params()
    # 对 FRD 竖直向上推力，r×F 的滚转项为 −y·T，俯仰项为 x·T。
    xyz = np.array([[p[f"CA_ROTOR{i}_P{axis}"] for axis in 'XYZ'] for i in range(4)])
    torque = np.cross(xyz, [0., 0., -1.])
    torque[:, 2] = [p[f"CA_ROTOR{i}_KM"] for i in range(4)]
    torque *= p["SIH_T_MAX"]
    expected = np.array([[-1., 1., 1., -1.], [1., -1., 1., -1.], [1., 1., -1., -1.]])
    expected *= np.array([p["SIH_L_ROLL"]*p["SIH_T_MAX"], p["SIH_L_PITCH"]*p["SIH_T_MAX"],
                          p["SIH_Q_MAX"]])[:, None]
    np.testing.assert_allclose(torque.T, expected)
    np.testing.assert_allclose(torque.sum(axis=0), 0., atol=1.e-12)
    assert np.linalg.matrix_rank(np.c_[torque, np.ones(4)]) == 4
    assert p["SIH_L_ROLL"] == pytest.approx((.0394801+.0395744)/2)
    assert p["SIH_L_PITCH"] == pytest.approx((.0313183+.0477362)/2)


def test_rate_scaling_and_motor_time():
    p = model.params()
    assert p["SIH_T_TAU"] == pytest.approx(.01875)
    assert p["SIH_KDV"] > 0 and p["SIH_KDW"] > 0
    gains = np.array([p["MC_"+axis+"RATE_K"] for axis in ("ROLL", "PITCH", "YAW")])
    maximum = np.array([p["SIH_T_MAX"]*p["SIH_L_ROLL"], p["SIH_T_MAX"]*p["SIH_L_PITCH"],
                        p["SIH_Q_MAX"]])
    np.testing.assert_allclose(gains*maximum/np.diag(model.inertia()), [40., 40., .1/.03])
    assert np.all((gains > .01) & (gains <= 5.))


def test_params_does_not_mutate_global_state():
    p = model.params()
    assert all(type(v) in (float, int) and np.isfinite(v) for v in p.values())
    assert all(not name.startswith("PX4_PARAM_") for name in p)
    p["SIH_MASS"] = 9.
    assert model.params()["SIH_MASS"] == .34
