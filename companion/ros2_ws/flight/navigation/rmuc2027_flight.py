"""仿真和机载共用的飞行周期。输入只含传感器量测和 PX4 状态。"""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from control.rmuc2027_flight_core import px4Target
from navigation.rmuc2027_flat_navigation import FlatNavigation
from navigation.rmuc2027_session import FlightSession


def recoveryScan(index, edges, rangeOffset, board, root, stack):
    from navigation.rmuc2027_global import GlobalRetriever
    from navigation.rmuc2027_cold_flight import ScanningFlight
    if root is None:
        raise ValueError('recovery scan needs a log directory')
    retriever = GlobalRetriever(Path(index), edges, rangeOffset, radar=board, refineTilt=True)
    log = stack.enter_context((Path(root)/'global.jsonl').open('x', buffering=1))
    return ScanningFlight(retriever, root, log)


class WaypointFlight(FlightSession):
    def __init__(self, runtime):
        super().__init__()
        self.runtime = runtime
        self.control = None

    def _step(self, telemetry, down, tof=None, *, outage=None, sampleDepth=None):
        r = self.runtime
        m = r.mission
        if outage is None:
            r.advance(telemetry, down)
        else:
            r.advance(telemetry, down, outage=outage)
        if sampleDepth is not None:
            tof = sampleDepth()
        self.control = r.finish(telemetry, tof)
        if m.stage == 'abort':
            self.fail(getattr(m, 'reason', '') or 'mission_abort')
            return None
        if m.stage == 'complete':
            self.fail('unexpected_completion')
            return None
        if not self.active:
            return None
        reason = ''
        if getattr(m, 'shockActive', False):
            reason = 'shock'
        elif getattr(m, 'fault', None) is not None:
            reason = 'vio_off' if m.injected else 'vio_lost'
        self.trackPhase(m.stage, reason)
        return px4Target(telemetry.stamp, self.control, m.yawFeed)


class FlatFlight(FlightSession):
    """下视角流为去旋后的 FLU 分量，斜距从质心起算。"""
    def __init__(self, plan, *, hover, ground, vision=None):
        if not np.isfinite(ground) or not 0. < ground < .2:
            raise ValueError('expected measured resting height')
        super().__init__()
        self.runtime = FlatNavigation(plan, hover, ground)
        self.vision = vision
        self.offset = None

    def _step(self, telemetry, down, *, returning=False, observed=0., front=None):
        flight = self.runtime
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
        if not self.active:
            return None
        if self.vision is not None:
            observed = self.vision.update(t, flight, attitude, front)
        cmd = flight.step(t, dt, attitude, returning, observed)
        # 预演轨迹的末帧 complete 仍在降落。接地后再等飞控回读。
        phase = 'land' if flight.stage == 'complete' else flight.stage
        self.trackPhase('cut' if flight.touch is not None else phase)
        return px4Target(t, cmd, offset=self.offset)
