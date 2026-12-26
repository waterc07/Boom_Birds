"""仅供 PX4 10040_sihsim_quadx。340 g USD 惯量、等效对称机臂和线性 SIH 电机。

参数源为 aircraft-340g-gazebo-20261120/models/aircraft_340g_collision/ 下的
model.sdf 和 motor_thrust.yaml，机臂坐标来自 collision-geometry.json。
旋向、扭矩系数与时间常数沿用 run_aircraft_motor_sitl.py。参数均不用于实机。
"""
import numpy as np
from scipy.spatial.transform import Rotation

from config.runtime import profile


_FRAME = profile('airframes/340g')
MASS = _FRAME['mass_kg']
GRAVITY = 9.80665
THRUST_N = _FRAME['thrust_n']
TORQUE_RATIO = _FRAME['torque_ratio']
TAU = (.0125 + .025) / 2
ROLL_ARM = (.0394801 + .0395744) / 2
PITCH_ARM = (.0313183 + .0477362) / 2
ROTOR_Z = .0008983
# 依次为右前、左后、左前、右后。SIH 只支持轴对称力臂。
ROTORS = ((1, 1, 1), (-1, -1, 1), (1, -1, -1), (-1, 1, -1))


def inertia():
    principal = np.diag([.0005014530616, .0006617815816, .0009460773435])
    local = Rotation.from_euler('xyz', [3.13528835, -.0998072631, -.0024913247])
    frd = np.diag([1., -1., -1.]) @ local.as_matrix()
    return frd @ principal @ frd.T


def hover():
    """SIH 为零点到满推力的直线。实际分段曲线在油门 0.55 处给出 340 gf。"""
    return MASS * GRAVITY / (4*THRUST_N)


def params():
    """无 PX4_PARAM_ 前缀。返回一份新的参数字典，不访问设备或更改安装树。"""
    tensor = inertia()
    # 按原机型的平动和平均转动阻尼时间常数缩放。无风洞或滑行实测数据。
    damping = np.mean(np.diag(tensor) / [.025, .025, .030])
    values = {
        'SIH_MASS': MASS, 'SIH_T_MAX': THRUST_N, 'SIH_Q_MAX': THRUST_N*TORQUE_RATIO,
        'SIH_L_ROLL': ROLL_ARM, 'SIH_L_PITCH': PITCH_ARM, 'SIH_T_TAU': TAU,
        'SIH_KDV': MASS*1., 'SIH_KDW': float(.025*damping),
        'CA_ROTOR_COUNT': 4, 'THR_MDL_FAC': 0., 'MPC_THR_HOVER': hover(),
    }
    for i, name in enumerate('XYZ'):
        for j in range(i, 3):
            values[f'SIH_I{name}{"XYZ"[j]}'] = float(tensor[i, j])
    for i, (sx, sy, sq) in enumerate(ROTORS):
        for key, value in (('PX', sx*PITCH_ARM), ('PY', sy*ROLL_ARM),
                           ('PZ', ROTOR_Z), ('KM', sq*TORQUE_RATIO)):
            values[f'CA_ROTOR{i}_{key}'] = value
    # PX4 归一化分配下，按单位控制输入对应角加速度的倒数缩放旧机型 rate PID。
    # 维持小信号增益初值，不等同于飞行调参。
    nominal = np.array([.2*5., .2*5., .1]) / [.025, .025, .03]
    actual = THRUST_N*np.array([ROLL_ARM, PITCH_ARM, TORQUE_RATIO]) / np.diag(tensor)
    for axis, ratio in zip(('ROLL', 'PITCH', 'YAW'), nominal/actual):
        values[f'MC_{axis}RATE_K'] = float(ratio)
    return values
