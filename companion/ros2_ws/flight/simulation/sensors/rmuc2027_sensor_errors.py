"""175 g Gazebo 误差试验。仅在仿真输入端修改观测。"""
import json
import os
from xml.etree import ElementTree as ET

import numpy as np

from config.runtime import profile


_NOISE = profile('sensors/simulation')


class SensorErrors:
    def __init__(self, profile=_NOISE['profile'], seed=_NOISE['seed']):
        self.profile = profile
        self.seed = seed
        self.factor = _NOISE['factors'][profile]
        imu, flow = np.random.SeedSequence(seed).spawn(2)
        self.rng = np.random.default_rng(flow)
        self.scale = self.rng.normal(0., _NOISE['scale_sigma']*self.factor, 2)
        self.offset = self.rng.normal(0., _NOISE['flow_bias_rad_s']*self.factor, 2)
        self.sigma = _NOISE['flow_sigma_rad_s']*self.factor
        self.bias = np.random.default_rng(imu).normal(size=(2,3))*np.array(_NOISE['imu_bias'])[:,None]*self.factor
        self.drift = np.array(_NOISE['imu_drift'])*self.factor
        self.tau = _NOISE['correlation_s']

    @classmethod
    def configured(cls):
        profile = os.getenv('BB_SENSOR_PROFILE',_NOISE['profile'])
        if profile not in ('baseline','nominal','stress'):
            raise ValueError('BB_SENSOR_PROFILE must be baseline, nominal or stress')
        return cls(profile,int(os.getenv('BB_SENSOR_SEED',_NOISE['seed'])))

    def applyImu(self, model, out):
        # 保留原 SDF 的每轴白噪声，偏置在 PX4 和伴随端分流前产生。
        imu = model.find("./link/sensor[@type='imu']/imu")
        if imu is None:
            raise ValueError('missing aircraft IMU')
        white = []
        for k,kind in enumerate(('angular_velocity','linear_acceleration')):
            values = []
            for i,axis in enumerate('xyz'):
                noise = imu.find(f'{kind}/{axis}/noise')
                if noise is None or noise.get('type')!='gaussian':
                    raise ValueError(f'missing Gaussian noise for {kind}/{axis}')
                values.append(float(noise.findtext('stddev')))
                if self.factor:
                    for tag,value in (('mean',float(noise.findtext('mean','0'))+self.bias[k,i]),
                                      ('dynamic_bias_stddev',self.drift[k]),
                                      ('dynamic_bias_correlation_time',self.tau)):
                        node = noise.find(tag)
                        if node is None:
                            node = ET.SubElement(noise,tag)
                        node.text = str(float(value))
            white.append(values)
        info = dict(profile=self.profile,seed=self.seed,flow_scale_error=self.scale.tolist(),
                    flow_bias_rad_s=self.offset.tolist(),flow_std_rad_s=self.sigma,
                    imu_units=['rad/s','m/s^2'],imu_white_std=white,imu_added_bias=self.bias.tolist(),
                    imu_dynamic_bias_stddev=self.drift.tolist(),imu_correlation_s=self.tau)
        (out/'sensor-errors.json').write_text(json.dumps(info,indent=2))

    def rates(self, rate):
        if not self.factor:
            return rate
        return rate*(1.+self.scale)+self.offset+self.rng.normal(0.,self.sigma,2)

    def perturb(self, obs):
        if not self.factor or obs['velocity_flu'] is None or not obs['quality']:
            return
        # LK 用 FRD 轴序保存角流，速度是 FLU 前、左。只改去旋分量，保留杆臂补偿。
        rate = (obs['flow']-obs['gyro'][:2])[::-1]
        delta = self.rates(rate)-rate
        obs['flow'] = obs['flow']+delta[::-1]
        obs['velocity_flu'] = obs['velocity_flu']+delta*obs['distance']
