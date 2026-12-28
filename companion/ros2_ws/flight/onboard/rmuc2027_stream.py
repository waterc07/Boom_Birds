"""同一批测量可来自 ROS 订阅或回放。只记录候选设定值，不切模式、不解锁。"""
from dataclasses import asdict
import json

import numpy as np

from onboard.rmuc2027_onboard import px4Telemetry
from perception.rmuc2027_downward import leverArm, measureVelocity
from perception.rmuc2027_tof_input import TofFrame


class FlightStream:
    def __init__(self, port, profile, root, log):
        self.port, self.log = port, log
        self.flat = profile['terrain'] == 'flat'
        self.request = root/'return.request'
        self.count = 0
        self.range = leverArm(profile['sensors_flu_m']['range'])
        self.flow = leverArm(profile['sensors_flu_m']['flow'])

    def accept(self, sample, *, front=None, tag=None, tof=None):
        try:
            return self._accept(sample, front, tag, tof)
        except Exception as exc:
            self.port.fail(str(exc) or type(exc).__name__)
            raise

    def _accept(self, sample, front, tag, tof):
        t = sample['stamp']
        # 在帧进入下视积分和前视队列之前拒绝断流。
        self.port.checkStamp(t)
        if self.port.stopped:
            return None
        data = px4Telemetry(t, sample['attitude_wxyz'], sample['imu_frd'],
                            armed=sample['armed'], offboard=sample['offboard'], landed=sample.get('landed'))
        self.telemetry = data
        flow = np.asarray(sample['flow_frd'], float)
        gyro = np.asarray(sample['gyro_frd'], float)
        dt, distance, quality = sample['dt'], sample['distance'], sample['quality']
        if (not .005 <= dt <= .15 or not 0. < distance <= 6. or type(quality) is not int
                or not 0 <= quality <= 255 or gyro.shape != (3,) or flow.shape != (2,)
                or not np.isfinite(gyro).all() or not np.isfinite(flow).all()):
            raise ValueError('invalid flow or range')
        if self.flat:
            up = data.attitude[2]
            if up[2] < .65:
                raise ValueError('invalid attitude')
            slant = distance-up@self.range/up[2]
            depth = slant+up@self.flow/up[2]
            if depth <= 0.:
                raise ValueError('invalid flow camera height')
            rate = measureVelocity(flow, gyro, depth, self.flow)/slant
            down = dict(dt=dt, image_t=t, distance=slant, quality=quality, rate_flu=rate)
            target = self.port.cycle(data, down, returning=self.request.is_file(), front=front)
            stage = self.port.runtime.stage
        else:
            if front is not None and not self.port.runtime.front.push(*front):
                raise ValueError('invalid front frame')
            down = self.port.downward.updateRates(t, flow, distance, gyro, quality, dt, tag)
            target = self.port.cycle(data, down, tof)
            stage = self.port.runtime.mission.stage
        self.count += 1
        row = dict(stamp=t, stage=stage, stopped=self.port.stopped,
                   state=self.port.state, phase=self.port.phase, reason=self.port.reason,
                   position_enu_m=self.port.runtime.nav.pos.tolist(),
                   candidate=None if target is None else asdict(target))
        print(json.dumps(row, allow_nan=False), file=self.log, flush=True)
        return target


def replayFrames(stream, source):
    with source.open(encoding='utf-8') as rows:
        for line in rows:
            row = json.loads(line)
            front = tag = tof = None
            if 'images' in row:
                with np.load(source.parent/row['images'], allow_pickle=False) as images:
                    if 'front' in images:
                        front = row['front_stamp'], images['front']
                    if 'tag' in images:
                        tag = images['tag']
                    if 'tof' in images:
                        tof = TofFrame(row['tof_stamp'], images['tof'])
            stream.accept(row, front=front, tag=tag, tof=tof)
            if stream.port.stopped:
                break
    if not stream.count:
        raise ValueError('empty replay')
