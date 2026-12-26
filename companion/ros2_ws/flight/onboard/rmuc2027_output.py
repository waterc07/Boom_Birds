"""航点姿态出口。模式和解锁由外部操作，禁止空中接管。"""
import numpy as np
from scipy.spatial.transform import Rotation

from control.rmuc2027_flight_core import groundTarget

NED_TO_ENU = np.array([[0.,1.,0.],[1.,0.,0.],[0.,0.,-1.]])
FRD_TO_FLU = np.diag([1.,-1.,-1.])


def mavrosTarget(target):
    from boom_birds_control.attitude_control import AttitudeSetpoint
    ned = Rotation.from_quat(np.roll(target.quaternionWxyz,-1)).as_matrix()
    q = Rotation.from_matrix(NED_TO_ENU @ ned @ FRD_TO_FLU).as_quat()
    rate = None if target.yawRate is None else -target.yawRate
    return AttitudeSetpoint(tuple(q),target.thrust,(0.,0.,0.)), rate


def openOutput(node, url, hardware):
    from boom_birds_control.mavros_backend import MavrosPx4Backend
    backend = MavrosPx4Backend(node, fcu_url=url, control_mode='companion_attitude',
        dry_run=False, verify_only=True, allow_non_loopback=hardware,
        allow_arming=False, accept_any_component=False, heartbeat_timeout_s=1.5)
    if not backend.connect():
        raise RuntimeError('MAVROS endpoint refused')
    return backend


class OutputGate:
    def __init__(self, backend, flat):
        self.backend = backend
        self.required = ('front',) if flat else ('front','tag','tof')
        self.seen = {}
        self.start = self.last = self.epoch = None
        self.active = self.stopped = False

    def send(self, data, target, now):
        if self.stopped:
            raise RuntimeError('output already stopped')
        try:
            return self._send(data, target, now)
        except Exception:
            self.stopped = True
            raise

    def _send(self, data, target, now):
        t = data.stamp
        state = self.backend.readVehicleState()
        ready = self.backend.attitudeReady()
        epoch = (state.restart_epoch, state.frame_reset_epoch)
        if not 0. <= now-t <= .15 or (self.last is not None and not 0. < t-self.last <= .15):
            raise RuntimeError('stale output')
        if self.epoch is not None and epoch != self.epoch:
            raise RuntimeError('PX4 reference changed')
        images = all(0. <= t-self.seen.get(key,-np.inf) <= .35 for key in self.required)
        if not data.armed and not state.armed and not self.active:
            grounded = (state.landed_state == 1 and state.landed_age_s is not None
                        and 0. <= state.landed_age_s <= 1.5)
            if not (ready and images and grounded):
                if self.start is None:
                    return 'waiting'
                raise RuntimeError(f'lost prestream prerequisites {ready=} {grounded=} {images=} {t=} {self.seen=}')
            if self.start is None:
                self.start, self.epoch = t, epoch
            target = groundTarget(t,data.attitude)
            phase = 'prestream'
        else:
            if (not ready or self.start is None or t-self.start < 2. or not images
                    or not (data.armed and state.armed and data.offboard and state.is_offboard)
                    or target is None or target.stamp != t):
                raise RuntimeError('invalid Offboard handover or lost control')
            self.active = True
            phase = 'active'
        command, rate = mavrosTarget(target)
        if not self.backend.sendAttitudeSetpoint(command, yawRateFlu=rate):
            raise RuntimeError('MAVROS rejected attitude')
        self.last = t
        return phase
