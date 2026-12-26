"""仿真和机载共用的飞行周期。输入只含传感器量测和 PX4 状态。"""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from control.rmuc2027_flight_core import px4Target
from navigation.rmuc2027_flat_navigation import FlatNavigation


def recoveryScan(index, edges, rangeOffset, board, root, stack):
    from navigation.rmuc2027_global import GlobalRetriever
    from navigation.rmuc2027_cold_flight import ScanningFlight
    if root is None:
        raise ValueError('recovery scan needs a log directory')
    retriever = GlobalRetriever(Path(index), edges, rangeOffset, radar=board, refineTilt=True)
    log = stack.enter_context((Path(root)/'global.jsonl').open('x', buffering=1))
    return ScanningFlight(retriever, root, log)


class WaypointFlight:
    def __init__(self, runtime):
        self.runtime = runtime
        self.stopped = self.active = False
        self.control = None

    def cycle(self, telemetry, down, tof=None, *, outage=None, sampleDepth=None):
        r = self.runtime
        m = r.mission
        if self.stopped:
            return None
        if outage is None:
            r.advance(telemetry, down)
        else:
            r.advance(telemetry, down, outage=outage)
        if sampleDepth is not None:
            tof = sampleDepth()
        self.control = r.finish(telemetry, tof)
        if m.stage in ('abort', 'complete') or not (telemetry.armed and telemetry.offboard):
            self.stopped = self.active or m.stage in ('abort', 'complete')
            return None
        self.active = True
        return px4Target(telemetry.stamp, self.control, m.yawFeed)


class FlatFlight:
    """下视角流为去旋后的 FLU 分量，斜距从质心起算。"""
    def __init__(self, plan, *, hover, ground, vision=None):
        if not np.isfinite(ground) or not 0. < ground < .2:
            raise ValueError('expected measured resting height')
        self.runtime = FlatNavigation(plan, hover, ground)
        self.vision = vision
        self.offset = None
        self.stopped = False

    def cycle(self, telemetry, down, *, returning=False, observed=0., front=None):
        if self.stopped:
            return None
        flight = self.runtime
        if flight.armed is not None and not (telemetry.armed and telemetry.offboard):
            self.stopped = True
            return None
        t = telemetry.stamp
        if down.get('image_t') != t or not 55 <= down.get('quality', 0) <= 255:
            raise ValueError('invalid or stale flat flow')
        if not np.isfinite(observed) or observed < 0.:
            raise ValueError('invalid observation time')
        # PX4 在地面完成航向初始化时局部系会跳变。离地后不再重对齐。
        if self.offset is None or not telemetry.armed:
            a = telemetry.attitude
            self.offset = np.deg2rad(flight.plan['start']['yaw']) - np.arctan2(a[1,0], a[0,0])
        attitude = Rotation.from_euler('z', self.offset).as_matrix() @ telemetry.attitude
        self.attitude = attitude
        dt = down['dt']
        flight.measure(t, dt, attitude, down['rate_flu'], down['distance'])
        if not telemetry.armed or not telemetry.offboard:
            return None
        if self.vision is not None:
            observed = self.vision.update(t, flight, attitude, front)
        cmd = flight.step(t, dt, attitude, returning, observed)
        return px4Target(t, cmd, offset=self.offset)
