"""27UC SIH 四旋翼。机体原点在质心，几何用 FLU，PX4 参数用 FRD。"""
from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path
import re
from xml.etree import ElementTree as ET

import numpy as np

from config.runtime import profile, resource


_FRAME = profile('airframes/175g')
MODEL = resource('175g') / 'models' / _FRAME['model']
GRAVITY = 9.80665
# SIH 的水平接触面高于 CAD 库面 2 mm，机脚位置不变。
CLEARANCE_M = _FRAME['sih_clearance_m']
FLU_TO_FRD = np.diag([1., -1., -1.])
# PX4 sihsim_quadx 顺序为右前、左后、左前、右后。
XY_SIGNS = np.array([[1., 1.], [-1., -1.], [1., -1.], [-1., 1.]])
SPIN = np.array([1., 1., -1., -1.])


def _array(value, shape, name):
    a = np.asarray(value, dtype=float)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f'invalid {name}')
    return a


def _inertial(sdf):
    body = ET.fromstring(sdf).find('./model/link[@name="base_link"]/inertial')
    if body is None:
        raise ValueError('missing base_link/inertial')
    mass = float(body.findtext('mass'))
    if not np.isclose(mass, .175, rtol=0., atol=1.e-6):
        raise ValueError('expected full 175 g mass in static SDF')
    pose = body.findtext('pose', '0 0 0 0 0 0')
    if np.any(_array(pose.split(), (6,), 'inertial pose')):
        raise ValueError('expected a full FLU tensor about the base_link origin')
    tensor = np.array([[float(body.findtext('inertia/i'+''.join(sorted(a+b))))
                        for a in 'xyz'] for b in 'xyz'])
    _array(tensor, (3,3), 'inertia')
    principal = np.linalg.eigvalsh(tensor)
    if principal[0] <= 0 or principal[2] > sum(principal[:2]) + 1.e-12:
        raise ValueError('nonphysical inertia')
    # 当前 PX4 SIH 求逆前乘以 100，矩阵库把行列式小于 FLT_EPSILON 的矩阵判为奇异。
    if np.linalg.det(100.*tensor.astype('f4')) <= np.finfo('f4').eps:
        raise ValueError('inertia too small for PX4 SIH matrix inversion')
    return mass, FLU_TO_FRD @ tensor @ FLU_TO_FRD


def _parameters(mass, tensor, dynamics):
    thrust, km, up, down = _array([dynamics[k] for k in (
        'max_thrust_n','moment_constant_m','tau_up_s','tau_down_s')], (4,), 'motor')
    if min(thrust, km, up, down) <= 0.:
        raise ValueError('nonpositive motor parameters')
    hover = mass*GRAVITY/(4.*thrust)
    if hover >= .78:
        raise ValueError('SIH attitude setpoint limit would prevent takeoff')
    rotors = _array(dynamics['rotors_flu_m'], (4,3), 'rotors_flu_m') @ FLU_TO_FRD
    if np.any(rotors[:,:2]*XY_SIGNS <= 0.):
        raise ValueError('expected front-right, rear-left, front-left, rear-right in FLU')
    # SIH 只接受左右、前后各一个力臂。分配矩阵用同一等效几何，原始坐标另存。
    pitch, roll = np.mean(np.abs(rotors[:,:2]), axis=0)
    damping = np.mean(np.diag(tensor)/[.025, .025, .030])
    values = dict(SIH_MASS=mass, SIH_T_MAX=thrust, SIH_Q_MAX=thrust*km,
                  SIH_L_ROLL=roll, SIH_L_PITCH=pitch, SIH_T_TAU=(up+down)*.5,
                  SIH_KDV=mass, SIH_KDW=.025*damping, CA_ROTOR_COUNT=4,
                  THR_MDL_FAC=0., MPC_THR_HOVER=hover)
    for i, a in enumerate('XYZ'):
        for j in range(i,3):
            values['SIH_I'+a+'XYZ'[j]] = tensor[i,j]
    for i,(sx,sy) in enumerate(XY_SIGNS):
        values[f'CA_ROTOR{i}_PX'] = sx*pitch
        values[f'CA_ROTOR{i}_PY'] = sy*roll
        values[f'CA_ROTOR{i}_PZ'] = rotors[i,2]
        values[f'CA_ROTOR{i}_KM'] = SPIN[i]*km
    # 沿用 SIH 默认机型的小信号角加速度，对应 rate K 只是仿真初值。
    nominal = np.array([.2*5.,.2*5.,.1])/[.025,.025,.03]
    actual = thrust*np.array([roll,pitch,km])/np.diag(tensor)
    for axis, gain in zip(('ROLL','PITCH','YAW'),nominal/actual):
        values['MC_'+axis+'RATE_K'] = gain
    return {k:float(v) if isinstance(v,np.floating) else v for k,v in values.items()}


@dataclass(frozen=True)
class Airframe:
    name: str
    params: dict
    front: np.ndarray
    sensors: dict
    foot_z: float
    sources: dict
    clearance: float = CLEARANCE_M

    @property
    def hover(self):
        return self.params['MPC_THR_HOVER']

    def dock(self, deck):
        return np.asarray(deck, dtype=float) + [0.,0.,self.clearance-self.foot_z]

    def write(self, folder, deck):
        result = dict(airframe=self.name, dock_world_m=self.dock(deck).tolist(),
                      foot_z_m=self.foot_z, clearance_m=self.clearance, front_flu_m=self.front.tolist(),
                      sensors_flu_m={k:v.tolist() for k,v in self.sensors.items()},
                      params=self.params, sources=self.sources)
        with (folder/'airframe.json').open('x') as f:
            json.dump(result, f, indent=2, allow_nan=False)

    def calibrate(self, path):
        """仅改本次运行目录内的 OpenVINS 单目平移，保留相机旋转和内参。"""
        text = path.read_text()
        def update(match):
            matrix = _array(json.loads(match[2]), (4,4), 'T_imu_cam')
            expected = [[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]]
            if not np.allclose(matrix[:3,:3],expected) or not np.allclose(matrix[3],[0.,0.,0.,1.]):
                raise ValueError('unexpected optical frame')
            matrix[:3,3] = self.front
            return match[1]+json.dumps(matrix.tolist())
        text,count = re.subn(r'(?m)^([ \t]*T_imu_cam:[ \t]*)(\[\[.*\]\])[ \t]*$',update,text)
        if count != 1:
            raise ValueError('expected exactly one T_imu_cam')
        path.write_text(text)


def load(model_dir=MODEL):
    model = Path(model_dir).resolve()
    sdf_path, dyn_path = model/'model.sdf', model.parent.parent/'dynamics.json'
    sdf, data = sdf_path.read_bytes(), dyn_path.read_bytes()
    mass,tensor = _inertial(sdf)
    dyn = json.loads(data)
    sensors = {k:_array(dyn['sensors_flu_m'][k],(3,),k)
               for k in ('front_left','front_right','flow','down','range')}
    foot_z = float(dyn['foot_z_m'])
    if not np.isfinite(foot_z) or foot_z>=0.:
        raise ValueError('expected foot_z_m below mass centre')
    sources = {str(path):sha256(raw).hexdigest() for path,raw in ((sdf_path,sdf),(dyn_path,data))}
    return Airframe('175g',_parameters(mass,tensor,dyn),sensors['front_left'],sensors,foot_z,sources)


def select(name, model_dir=None):
    if name=='175g':
        return load(MODEL if model_dir is None else model_dir)
    if name!='340g' or model_dir is not None:
        raise ValueError('a custom model directory is supported only with --airframe 175g')
    from simulation.airframes import rmuc2027_airframe340 as legacy
    from simulation.sensors.rmuc2027_front_render import LEVER
    from simulation.sih.rmuc2027_sih import DOCK
    from perception.rmuc2027_downward import CAMERA, FLOW, RANGE, CENTER
    legacy_path = Path(legacy.__file__).resolve()
    return Airframe(name,legacy.params(),LEVER.copy(),
                    dict(down=CAMERA.copy(),flow=FLOW.copy(),range=RANGE.copy()),
                    float(CENTER[2]+CLEARANCE_M-DOCK[2]),{str(legacy_path):sha256(legacy_path.read_bytes()).hexdigest()})
