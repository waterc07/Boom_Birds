"""空地、27UC 航点与基础 Tag 共用的会话边界。每个实例只运行一个架次。"""
from contextlib import contextmanager
import json
import math


class FlightSession:
    def __init__(self):
        self.state = 'WAITING'
        self.phase = 'boot'
        self.reason = ''
        self.lastStamp = None
        self.sessionLog = None

    @property
    def stopped(self):
        return self.state in ('COMPLETE', 'FAULT_LATCHED')

    @property
    def active(self):
        return not self.stopped and self.state != 'WAITING'

    @contextmanager
    def record(self, root):
        with (root/'session.jsonl').open('x') as log:
            self.sessionLog = log
            try:
                yield
            except Exception as exc:
                self.fail(str(exc) or type(exc).__name__)
                raise
            finally:
                self.sessionLog = None

    def _transition(self, state, phase, reason=''):
        if self.stopped or (state, phase, reason) == (self.state, self.phase, self.reason):
            return
        self.state, self.phase, self.reason = state, phase, reason
        if self.sessionLog is not None:
            event = dict(stamp=self.lastStamp, state=state, phase=phase, reason=reason)
            print(json.dumps(event, allow_nan=False), file=self.sessionLog, flush=True)

    def fail(self, reason):
        self._transition('FAULT_LATCHED', self.phase, reason)

    def checkStamp(self, t):
        previous = self.lastStamp
        if not math.isfinite(t) or (previous is not None and t <= previous):
            self.fail('clock_reset')
            raise ValueError('stale or interrupted sensor stream')
        if previous is not None and t - previous > .15:
            self.fail('telemetry_stall')
            raise ValueError('stale or interrupted sensor stream')

    def _begin(self, data):
        self.checkStamp(data.stamp)
        self.lastStamp = data.stamp
        self.observeControl(data.armed, data.offboard, data.landed)

    def observeControl(self, armed, offboard, landed, *, nativeLand=False):
        if self.stopped:
            return
        if not self.active:
            if armed and offboard:
                self._transition('EXECUTING', 'takeoff')
            return
        if not armed:
            if self.state != 'WAIT_DISARM':
                self.fail('unexpected_disarm')
            elif landed is not True:
                self.fail('landing_unconfirmed')
            else:
                self._transition('COMPLETE', 'complete', 'landed_disarmed')
        elif not offboard and not (nativeLand and self.state in ('LANDING','WAIT_DISARM')):
            self.fail('offboard_lost')

    def taskPhase(self, phase, *, landing=False, waitingDisarm=False):
        if waitingDisarm:
            self._transition('WAIT_DISARM', phase)
        elif self.state != 'WAIT_DISARM':
            self._transition('LANDING' if landing else 'EXECUTING', phase)

    def trackPhase(self, phase, reason=''):
        from control.rmuc2027_flight_core import BRIDGING
        if self.state == 'WAIT_DISARM' and phase != 'cut':
            self.fail('unexpected_phase_after_touch')
        elif phase == 'cut':
            self.taskPhase(phase, waitingDisarm=True)
        elif phase in BRIDGING or phase == 'stabilize':
            self._transition('RECOVERING', phase, reason)
        else:
            self.taskPhase(phase, landing=phase in ('align', 'descend', 'touch', 'land'))

    def cycle(self, telemetry, down, *args, **kwargs):
        if self.stopped:
            return None
        try:
            self._begin(telemetry)
            if self.stopped:
                return None
            target = self._step(telemetry, down, *args, **kwargs)
        except Exception as exc:
            self.fail(str(exc) or type(exc).__name__)
            raise
        return target if self.active else None
