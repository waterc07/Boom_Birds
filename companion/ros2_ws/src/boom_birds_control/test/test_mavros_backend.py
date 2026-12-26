# ******************************************************************************
# @file           : test_mavros_backend.py
# @brief          : 验证 MAVROS 后端的坐标、设定点掩码、状态解析及发送门控。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

import math
import struct
from types import SimpleNamespace as NS
import pytest
from boom_birds_control.mavros_backend import MavrosPx4Backend, nedToEnu
from boom_birds_control.mavros_observation import decodeObservation
from boom_birds_control.px4_backend import ManualClock, assertNoActuatorSurface
from boom_birds_control.px4_frames import Px4LocalSetpoint, TypeMask


def raw(mid, payload, *, sysid=1, compid=1, framing=1):
    padded = payload + bytes((-len(payload)) % 8)
    return NS(msgid=mid, framing_status=framing, len=len(payload),
        payload64=list(struct.unpack("<" + "Q"*(len(padded)//8), padded)), sysid=sysid, compid=compid, seq=3)


def test_coordinate_and_partial_axis_masks():
    assert nedToEnu((1., 2., -3.)) == (2., 1., 3.)


def test_raw_mode_boot_reset_and_framing():
    b = MavrosPx4Backend(NS(), clock=ManualClock())
    b._conn = NS()
    for mid, payload in [(0, struct.pack("<IBBBBB", 6<<16, 2, 12, 128, 4, 3)),
        (30, struct.pack("<Iffffff", 10000, .1, .2, .3, 0., 0., .4)),
        (32, struct.pack("<Iffffff", 10000, 1., 2., -3., 4., 5., -6.)),
        (436, struct.pack("<IIB", (6<<24)|(4<<16), (5<<24)|(4<<16), 0))]:
        b._handleMessage(decodeObservation(raw(mid, payload)))
    s = b.readVehicleState()
    assert s.position_ned_m == (1., 2., -3.)
    assert s.current_mode_detail == "auto:land" and s.intended_mode_detail == "auto:rtl"
    payload = bytearray(233); payload[230] = 2
    b._handleMessage(decodeObservation(raw(331, bytes(payload))))
    payload[230] = 3
    b._handleMessage(decodeObservation(raw(331, bytes(payload))))
    assert b.readVehicleState().frame_reset_epoch == 1
    b._handleMessage(decodeObservation(raw(32, struct.pack("<Iffffff", 100, 0., 0., 0., 0., 0., 0.))))
    assert b.readVehicleState().restart_epoch == 1
    assert not b.isConnected()
    assert decodeObservation(raw(0, b"x", framing=2)) is None
    assertNoActuatorSurface(MavrosPx4Backend)


def test_dryrun_and_endpoint_guards():
    b = MavrosPx4Backend(NS())
    p = Px4LocalSetpoint((1., 2., -3.), (.1, .2, .3), (.4, .5, .6), .7)
    assert b.sendSetpoint(p, int(TypeMask.forMode("position_velocity")))
    assert not b.arm() and not b.set_mode("offboard")
    b.dry_run = False
    assert not b.sendSetpoint(p, int(TypeMask.forMode("position_velocity")))
    assert not MavrosPx4Backend(NS(), fcu_url="udp://0.0.0.0:14540@192.168.1.2:14580").connect()
    assert not b.sendSetpoint(p, None)


def test_runtime_nodes_start_without_pymavlink():
    import subprocess
    import sys
    script = """
import builtins
original = builtins.__import__
def guarded(name, *args, **kwargs):
    if name == 'pymavlink' or name.startswith('pymavlink.'):
        raise ImportError('production must use MAVROS')
    return original(name, *args, **kwargs)
builtins.__import__ = guarded
import rclpy
from rclpy.node import Node
from boom_birds_control.mavros_backend import MavrosPx4Backend
from boom_birds_sensing.mavros_imu_node import MavrosImuNode
rclpy.init()
node = Node('mavros_dependency_probe')
backend = MavrosPx4Backend(node)
assert backend.connect()
imu = MavrosImuNode()
backend.close()
imu.destroy_node()
node.destroy_node()
rclpy.shutdown()
"""
    result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=20)
    assert result.returncode == 0, result.stderr



@pytest.mark.parametrize("mode,expected", [
    ("companion_attitude", {30:50000.,32:500000.,245:1000000.,436:1000000.,331:1000000.}),
    ("px4_position", {30:20000.,32:20000.,245:1000000.,436:100000.,331:100000.}),
    ("px4_velocity", {30:20000.,32:50000.,245:200000.,436:100000.,331:100000.,230:50000.}),
])
def test_observation_rates_preserve_mode_and_reset_observations(mode, expected):
    backend=MavrosPx4Backend(NS(),clock=ManualClock(),control_mode=mode)
    backend.isConnected=lambda:True
    requests=[]
    class Client:
        def service_is_ready(self):return True
        def call_async(self,request):
            requests.append(request)
            return NS(add_done_callback=lambda cb:cb(NS(result=lambda:NS(success=True))))
    backend._commandClient=Client();backend._commandType=NS(Request=NS)
    backend.requestObservationStreams()
    assert {int(r.param1):r.param2 for r in requests} == expected
    assert all(r.command==511 for r in requests)
    assert backend._observationStreamsRequested
    backend.requestObservationStreams()
    assert len(requests)==len(expected)
    assert backend._timeGate.hold_last_sync_on_rtt == (mode in ("companion_attitude","px4_velocity"))
    assert backend._timeGate.max_rtt_s==.05
    assert backend._timeGate.sync_timeout_s==1.5
    assert backend._timeGate.converge_samples==5


@pytest.mark.parametrize("verified,loopback,interval", [
    (True, True, 20000.), (False, True, 500000.), (True, False, 500000.),
])
def test_sih_truth_position_rate_requires_verified_local_peer(monkeypatch, verified, loopback, interval):
    monkeypatch.setattr("boom_birds_control.sih_guard.verifySihProcess", lambda pid: verified)
    url = "udp://127.0.0.1:14540@127.0.0.1:14580" if loopback else "udp://0.0.0.0:14540@192.0.2.1:14580"
    backend = MavrosPx4Backend(NS(), clock=ManualClock(), control_mode="companion_attitude",
        sih_pid=123, fcu_url=url, allow_non_loopback=not loopback)
    backend.isConnected = lambda: True
    requests = []
    class Client:
        def service_is_ready(self): return True
        def call_async(self, request):
            requests.append(request)
            return NS(add_done_callback=lambda cb: cb(NS(result=lambda: NS(success=True))))
    backend._commandClient = Client()
    backend._commandType = NS(Request=NS)
    backend.requestObservationStreams()
    assert {int(r.param1): r.param2 for r in requests} == {
        30: 20000. if verified and loopback else 50000., 32: interval, 245: 1000000., 436: 1000000., 331: 1000000.}


class PendingTimer:
    def __init__(self): self.canceled=True
    def is_canceled(self): return self.canceled
    def reset(self): self.canceled=False
    def cancel(self): self.canceled=True


def observationProbe(bootMs=100005):
    clock=ManualClock(100.)
    node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=round((clock()+900.)*1e9))))
    backend=MavrosPx4Backend(node,clock=clock,control_mode="companion_attitude")
    backend._endpointVerified=True
    backend._observationTimer=PendingTimer()
    gate=backend._timeGate;gate.count=5;gate.lastSync=100.;gate.offsetNs=900_000_000_000
    data=struct.pack("<Iffffff",bootMs,.1,.2,.3,0.,0.,0.)
    padded=data+bytes((-len(data))%8)
    message=NS(msgid=30,framing_status=1,len=len(data),payload64=list(struct.unpack("<"+"Q"*(len(padded)//8),padded)),sysid=1,compid=1,seq=1,header=NS(stamp=NS(sec=1000,nanosec=0)))
    return backend,clock,message

def test_future_attitude_waits_without_changing_timestamp():
    b,clock,m=observationProbe();b._onRaw(m)
    assert not b._attitudeHistory and len(b._pendingObservations)==1
    assert not b._observationTimer.is_canceled()
    b._drainPendingObservations();assert not b._attitudeHistory
    clock.advance(.006);b._drainPendingObservations()
    assert len(b._attitudeHistory)==1 and not b._pendingObservations
    assert b._observationTimer.is_canceled()
    assert b._attitudeHistory[0][0]==pytest.approx(100.005)
    assert m.header.stamp.sec==1000 and m.header.stamp.nanosec==0
    assert b.attitudeAt(100.005,.001) is not None

@pytest.mark.parametrize("kind", ["too_far_future","expired_mapping","mapping_reset","future_after_wait"])
def test_future_buffer_preserves_rejections(kind):
    b,clock,m=observationProbe(100025 if kind=="too_far_future" else 100005)
    b._onRaw(m)
    if kind=="too_far_future":assert not b._pendingObservations
    elif kind=="expired_mapping":clock.advance(1.01)
    elif kind=="mapping_reset":b._timeGate.reset("timesync_stale")
    else:
        b._timeGate.offsetNs+=100_000_000
        clock.advance(.021)
    b._drainPendingObservations()
    assert not b._attitudeHistory and not b._pendingObservations
    assert b._observationTimer.is_canceled()


def test_platform_feedback_keeps_sih_attitude_and_position_sample_rates():
    from types import SimpleNamespace as NS
    from boom_birds_control.mavros_backend import MavrosPx4Backend
    b=MavrosPx4Backend(NS(),control_mode="companion_attitude",dry_run=True)
    b._clock=lambda:10.
    b.isConnected=lambda:True
    b._sihReceiptTime=True;b._linkIsLoopback=True
    b.platform_feedback_required=True
    requests={}
    class Future:
        def result(self):return NS(success=True)
        def add_done_callback(self,cb):cb(self)
    def request(req):
        requests[int(req.param1)]=req.param2
        return Future()
    b._commandType=NS(Request=lambda **kwargs:NS(**kwargs))
    b._commandClient=NS(service_is_ready=lambda:True,call_async=request)
    b.requestObservationStreams()
    assert requests[30]==requests[32]==20000.
    assert requests[85]==50000. and requests[230]==100000.


def test_ekf_observation_requests_odometry_and_estimator_at_twenty_hz():
    b = MavrosPx4Backend(NS(), control_mode="companion_attitude", dry_run=True)
    b._clock = lambda:10.
    b.isConnected = lambda:True
    b.ekf_reference_required = True
    requests = {}
    class Future:
        def result(self): return NS(success=True)
        def add_done_callback(self, callback): callback(self)
    def request(req):
        requests[int(req.param1)] = req.param2
        return Future()
    b._commandType = NS(Request=lambda **kwargs:NS(**kwargs))
    b._commandClient = NS(service_is_ready=lambda:True, call_async=request)
    b.requestObservationStreams()
    assert requests[331] == 50000.
    assert requests[230] == 50000.
    assert requests[30] == 50000.
    assert requests[32] == 500000.
    assert 85 not in requests


def test_velocity_estimator_replay_and_restart_after_invalid_gap():
    b,clock,_=observationProbe()
    b.control_mode="px4_velocity"
    state=NS(restart_epoch=0,frame_reset_epoch=0)
    b.readVehicleState=lambda:state
    def estimate(boot):
        message=raw(230,struct.pack("<Q8fH",boot,*([0.]*8),7))
        message.header=NS(stamp=NS(sec=1000,nanosec=0))
        return message
    b._onRaw(estimate(99990000))
    assert b._velocityEstimate[0]==pytest.approx(99.99)
    clock.advance(.01)
    b._onRaw(estimate(99990000))
    assert b._velocityEstimate[0]==pytest.approx(99.99)
    # 失同步已清掉样本时，重启仍须清除旧 boot 单调界限。
    b._timeGate.count=0;b._onRaw(estimate(99995000))
    assert b._velocityEstimate is None
    state.restart_epoch=1
    b._timeGate.count=5;b._timeGate.offsetNs=999_000_000_000
    b._onRaw(estimate(990000))
    assert b._velocityEstimate[3]==(1,0)
    assert b._velocityBoot==pytest.approx(.99)


def velocityStatusProbe(offsetUs=5000):
    backend,clock,_=observationProbe()
    backend.control_mode="px4_velocity"
    backend.readVehicleState=lambda:NS(restart_epoch=0,frame_reset_epoch=0)
    message=raw(230,struct.pack("<Q8fH",100000000+offsetUs,*([0.]*8),7))
    message.header=NS(stamp=NS(sec=1000,nanosec=0))
    return backend,clock,message


def test_future_velocity_status_waits_for_original_sample_time():
    b,clock,message=velocityStatusProbe()
    b._onRaw(message)
    assert b._velocityEstimate is None and len(b._pendingObservations)==1
    clock.advance(.006);b._drainPendingObservations()
    assert b._velocityEstimate[0]==pytest.approx(100.005)
    assert b._velocityEstimate[1:]==(7,0.,(0,0))
    assert not b._pendingObservations and b._observationTimer.is_canceled()
    assert message.header.stamp.sec==1000 and message.header.stamp.nanosec==0


@pytest.mark.parametrize("kind",["too_far_future","expired_mapping","mapping_reset","future_after_wait"])
def test_future_velocity_status_retains_rejection_rules(kind):
    b,clock,message=velocityStatusProbe(25000 if kind=="too_far_future" else 5000)
    b._onRaw(message)
    if kind=="expired_mapping":clock.advance(1.01)
    elif kind=="mapping_reset":b._timeGate.reset("timesync_stale")
    elif kind=="future_after_wait":
        b._timeGate.offsetNs+=100_000_000
        clock.advance(.021)
    b._drainPendingObservations()
    assert b._velocityEstimate is None and not b._pendingObservations
    assert b._observationTimer.is_canceled()


def test_waypoint_only_verifies_scaling():
    clock = ManualClock(20.)
    b = MavrosPx4Backend(NS(),clock=clock,control_mode="companion_attitude",verify_only=True)
    future = NS(result=lambda:NS(values=[NS(double_value=.5)]),add_done_callback=lambda cb:cb(future))
    b._scalingParameters = NS(services_are_ready=lambda:True,get_parameters=lambda keys:future,
                              set_parameters=lambda *a:pytest.fail("unexpected parameter write"))
    b._checkAttitudeScaling()
    assert not b._attitudeScalingReady


def test_waypoint_attitude_mask_and_endpoint_expiry():
    from boom_birds_control.attitude_control import AttitudeSetpoint
    clock = ManualClock(20.)
    sent = []
    node = NS(count_publishers=lambda name:int(name.endswith('/attitude')),
              get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:0)))
    b = MavrosPx4Backend(node,clock=clock,control_mode="companion_attitude",verify_only=True,dry_run=False)
    b._txPathReady = lambda:(True,'')
    b._attitudeScalingReady = True
    b._endpointAt = b._scalingAt = clock()
    b._foreignPosition = False
    b._attitudePub = NS(get_subscription_count=lambda:1,publish=sent.append)
    b._attitudeType = lambda:NS(header=NS(),orientation=NS(),body_rate=NS())
    cmd = AttitudeSetpoint((0.,0.,0.,1.),.35,(0.,0.,0.))
    assert b.sendAttitudeSetpoint(cmd) and sent[-1].type_mask == 7
    assert b.sendAttitudeSetpoint(cmd,yawRateFlu=.25)
    assert sent[-1].type_mask == 3 and sent[-1].body_rate.z == .25
    assert not b.sendAttitudeSetpoint(cmd,yawRateFlu=math.nan)
    node.count_publishers = lambda name:1
    assert not b.sendAttitudeSetpoint(cmd)
    node.count_publishers = lambda name:int(name.endswith('/attitude'))
    clock.advance(3.1)
    assert not b.sendAttitudeSetpoint(cmd) and len(sent) == 2
