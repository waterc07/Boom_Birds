"""同一任务和传感器输入在仿真、机载入口与回放间的约束。"""
from io import StringIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mission.rmuc2027_route import readRoute, routePackage, waypointOptions
from navigation.rmuc2027_cold_flight import ColdFlight
from navigation.rmuc2027_flight import FlatFlight, WaypointFlight
from navigation.rmuc2027_navigation import Telemetry
from onboard.rmuc2027_profile import configuredFlight
from onboard.rmuc2027_ros import Measurements, px4Attitude
from onboard.rmuc2027_stream import FlightStream
from perception.rmuc2027_flat_vision import FlatVision
from rmuc2027_station import server


def flat():
    return dict(name='flat', terrain='flat', team='blue', start=dict(x=0,y=0,yaw=30),
                points=[dict(x=1,y=1,h=.8,speed=1.,hold=0)], target=None, radar=dict(x=6.,y=2.5,z=1.3,yaw=180.))


def profile():
    return dict(terrain='flat', source='replay', radar=dict(team='blue',face_center_m=[6.,2.5,1.3],inward_deg=180.,source='surveyed'), ground_m=.03, hover=.28, front_flu_m=[.05,0.,0.],
                sensors_flu_m=dict(flow=[0.,0.,0.],range=[0.,0.,0.]))


def measurement(t, armed=True):
    return dict(stamp=t, armed=armed, offboard=True, attitude_wxyz=[1.,0.,0.,0.],
                imu_frd=[[t-i*.004,0.,0.,0.,0.,0.,-9.8] for i in reversed(range(16))],
                flow_frd=[.4,.2], gyro_frd=[.1,.1,0.], quality=200, distance=.3, dt=.02)


@pytest.mark.parametrize('mode', ['waypoints','moving','crossing','manual'])
def test_task_parity(mode):
    plan = dict(name='uc', team='red', tmf_size=16, radar_board=True, fault=1, gap=2.,
                points=[dict(x=1,y=2,h=.5,speed=1.,hold=0)])
    if mode != 'waypoints':
        plan['moving'] = 1
    if mode in ('crossing','manual'):
        plan['crossing'] = [dict(x=1,y=3)]
    if mode == 'manual':
        plan['manual'] = True
    terrain, task = readRoute(routePackage('27uc',plan))
    assert terrain == '27uc' and task['guidance'] == mode
    assert not task.keys() & {'moving','crossing','manual','fault','gap'}
    experiment = waypointOptions(task, experiment=plan)
    assert dict(experiment, fault=0, gap=0.) == waypointOptions(task)


def test_unsupported_options_are_not_dropped(monkeypatch):
    plan = dict(team='blue', tmf_size=32, observe='base', attack=True)
    monkeypatch.setattr(server,'normalize_mission',lambda p: p)
    with pytest.raises(ValueError, match='仿真'):
        server.offline_route(dict(terrain='27uc',mission=plan))
    with pytest.raises(ValueError, match='attack'):
        waypointOptions(plan)
    with pytest.raises(ValueError, match='observation'):
        waypointOptions(dict(plan, attack=False, observe_side='blue'))


def test_ground_yaw_reset_and_freeze():
    port = FlatFlight(flat(), hover=.28, ground=.03)
    for i, (local, armed, expected) in enumerate([(0,False,30),(-75,False,30),(-75,True,30),(-65,True,40)]):
        t = 1.+.02*i
        attitude = Rotation.from_euler('z',local,degrees=True).as_matrix()
        data = Telemetry(t,attitude,[],armed,True)
        port.cycle(data,dict(image_t=t,quality=200,dt=.02,rate_flu=[0.,0.],distance=.03))
        assert Rotation.from_matrix(port.attitude).as_euler('ZYX',degrees=True)[0] == pytest.approx(expected)


def test_measured_rates_and_simulated_rates_agree(tmp_path):
    args = profile()
    simulated = FlatFlight(flat(), hover=.28, ground=.03)
    with configuredFlight(routePackage('flat',flat()), args, tmp_path, replay=True) as port:
        log = StringIO()
        stream = FlightStream(port,args,tmp_path,log)
        for i in range(8):
            t = 1.+.02*i
            armed = i not in (0,6)
            data = Telemetry(t,np.eye(3),[],armed,True)
            expected = simulated.cycle(data,dict(image_t=t,dt=.02,rate_flu=[.1,.3],distance=.3,quality=200))
            output = stream.accept(measurement(t,armed))
            if expected is None:
                assert output is None
            else:
                assert output.quaternionWxyz == pytest.approx(expected.quaternionWxyz)
                assert output.thrust == pytest.approx(expected.thrust)
        assert json.loads(log.getvalue().splitlines()[-1])['stopped']
        with pytest.raises(ValueError, match='interrupted'):
            stream.accept(measurement(2.))


@pytest.mark.parametrize('key,value', [('armed','false'),('quality',0),('dt',0.),('distance',float('nan'))])
def test_bad_input(tmp_path,key,value):
    with configuredFlight(routePackage('flat',flat()),profile(),tmp_path,replay=True) as port:
        log = StringIO()
        stream = FlightStream(port,profile(),tmp_path,log)
        with pytest.raises(ValueError):
            stream.accept(dict(measurement(1.),**{key:value}))
        assert not log.getvalue()


def test_ros_rejects_replay_profile(tmp_path):
    with pytest.raises(ValueError,match='source'):
        with configuredFlight(routePackage('flat',flat()),profile(),tmp_path):
            pytest.fail('unmeasured calibration')


def test_mavros_orientation_and_expired_flow():
    q = SimpleNamespace(x=0.,y=0.,z=2**-.5,w=2**-.5)
    assert px4Attitude(q) == pytest.approx([1.,0.,0.,0.])
    q.z = q.w = 0.
    with pytest.raises(ValueError):
        px4Attitude(q)
    inputs = Measurements(None)
    header = SimpleNamespace(frame_id='flow_frd',stamp=SimpleNamespace(sec=1,nanosec=0))
    inputs.tick(SimpleNamespace(header=header),2.)
    assert 'timestamp' in inputs.reason


def test_calibration_does_not_default_to_simulation():
    task = dict(flat(),radar=dict(x=1.,y=2.,z=1.,yaw=0.))
    with pytest.raises(ValueError,match='survey'):
        FlatVision(task,np.zeros(3),None)


def test_depth_reset_on_both_adapters():
    calls = []
    source = SimpleNamespace(history=[1], controller=SimpleNamespace(clearHistory=lambda: calls.append(1)))
    for adapter in (source,SimpleNamespace(input=source)):
        source.history.append(2)
        ColdFlight.clearDepth(adapter)
        assert not source.history
    assert len(calls) == 2


def test_no_resume_after_control_loss():
    mission = SimpleNamespace(stage='out',yawFeed=None)
    port = WaypointFlight(SimpleNamespace(advance=lambda *_: None,mission=mission,
                                          finish=lambda *_:(0.,0.,0.,.25)))
    for i, active in enumerate((True,False,True)):
        data = Telemetry(2.+.02*i,np.eye(3),[],True,active)
        assert (port.cycle(data,{}) is not None) == (i==0)


@pytest.fixture(params=['flat', '27uc'])
def session(request):
    if request.param == 'flat':
        return FlatFlight(flat(), hover=.28, ground=.03)
    mission = SimpleNamespace(stage='out', yawFeed=None)
    return WaypointFlight(SimpleNamespace(mission=mission, advance=lambda *_: None,
                                          finish=lambda *_: (0., 0., 0., .25)))


def sampleCycle(port, t, *, armed=True, offboard=True, landed=None):
    data = Telemetry(t, np.eye(3), [], armed, offboard, landed)
    down = dict(image_t=t, quality=200, dt=.02, rate_flu=[0., 0.], distance=.03)
    return port.cycle(data, down)


@pytest.mark.parametrize('fault', ['telemetry_stall', 'clock_reset', 'offboard_lost', 'unexpected_disarm'])
def test_session_fault_latches(session, fault):
    assert sampleCycle(session, 1., armed=False, offboard=False) is None
    assert session.state == 'WAITING'
    assert sampleCycle(session, 1.04) is not None
    assert session.state == 'EXECUTING'
    if fault in ('telemetry_stall', 'clock_reset'):
        with pytest.raises(ValueError, match='interrupted'):
            sampleCycle(session, 1.20 if fault == 'telemetry_stall' else 1.04)
    else:
        assert sampleCycle(session, 1.06, offboard=False, armed=fault == 'offboard_lost') is None
    assert sampleCycle(session, 1.22) is None
    assert (session.state, session.reason) == ('FAULT_LATCHED', fault)


@pytest.mark.parametrize('landed', [True, False, None])
def test_session_end_requires_ground_and_disarm(session, landed):
    session.sessionLog = StringIO()
    assert sampleCycle(session, 2.) is not None
    if isinstance(session, FlatFlight):
        session.runtime.index = len(session.runtime.frames)-1
    else:
        session.runtime.mission.stage = 'cut'
    assert sampleCycle(session, 2.04, landed=True) is not None
    assert session.state == 'WAIT_DISARM'
    assert sampleCycle(session, 2.08, armed=False, offboard=False, landed=landed) is None
    expected = ('COMPLETE', 'landed_disarmed') if landed else ('FAULT_LATCHED', 'landing_unconfirmed')
    assert (session.state, session.reason) == expected
    assert sampleCycle(session, 2.12) is None
    events = [json.loads(row) for row in session.sessionLog.getvalue().splitlines()]
    assert (events[-1]['state'], events[-1]['reason']) == expected


def test_session_rejects_offboard_loss_while_armed_at_touch(session):
    sampleCycle(session, 2.)
    if isinstance(session, FlatFlight):
        session.runtime.index = len(session.runtime.frames)-1
    else:
        session.runtime.mission.stage = 'cut'
    sampleCycle(session, 2.04, landed=True)
    assert sampleCycle(session, 2.08, offboard=False, landed=True) is None
    assert sampleCycle(session, 2.12, armed=False, landed=True) is None
    assert (session.state, session.reason) == ('FAULT_LATCHED', 'offboard_lost')


def test_replay_interruption_is_terminal(tmp_path):
    from onboard.rmuc2027_stream import replayFrames
    source = tmp_path/'frames.jsonl'
    source.write_text(''.join(json.dumps(measurement(t))+'\n' for t in (1., 1.04, 1.20)))
    port = FlatFlight(flat(), hover=.28, ground=.03)
    stream = FlightStream(port, profile(), tmp_path, StringIO())
    with pytest.raises(ValueError, match='interrupted'), port.record(tmp_path):
        replayFrames(stream, source)
    assert stream.count == 2
    assert stream.accept(measurement(1.08)) is None
    assert json.loads((tmp_path/'session.jsonl').read_text().splitlines()[-1])['reason'] == 'telemetry_stall'


def test_recovery_keeps_control_guard():
    mission = SimpleNamespace(stage='brake', yawFeed=None)
    port = WaypointFlight(SimpleNamespace(mission=mission, advance=lambda *_: None,
                                          finish=lambda *_: (0., 0., 0., .25)))
    for i, phase in enumerate(('brake', 'settle', 'probe', 'out')):
        mission.stage = phase
        assert sampleCycle(port, 1.+i*.04) is not None
        assert port.state == ('EXECUTING' if phase == 'out' else 'RECOVERING')
    mission.stage = 'brake'
    sampleCycle(port, 1.16)
    assert sampleCycle(port, 1.20, offboard=False) is None
    assert sampleCycle(port, 1.24) is None
    assert port.reason == 'offboard_lost'


def outputProbe(flat=True):
    from onboard.rmuc2027_output import OutputGate
    controlPath = str(Path(__file__).resolve().parents[2]/"src/boom_birds_control")
    if controlPath not in sys.path:
        sys.path.insert(0,controlPath)
    state = SimpleNamespace(armed=False, is_offboard=False, landed_state=1, landed_age_s=.2,
                            restart_epoch=0, frame_reset_epoch=0)
    messages = []
    def send(value, *, yawRateFlu):
        messages.append((value, yawRateFlu))
        return True
    port = SimpleNamespace(readVehicleState=lambda:state, attitudeReady=lambda:True,
                           sendAttitudeSetpoint=send)
    return OutputGate(port,flat),state,messages


def prepare(gate, duration=2.1):
    for i in range(round(duration*50)+1):
        t = i/50
        gate.seen.update(front=t,tag=t,tof=t)
        assert gate.send(Telemetry(t,np.eye(3),[],False,False),None,t) == 'prestream'


def test_mavros_roundtrip_and_ground_handover():
    from control.rmuc2027_flight_core import px4Target
    gate,state,commands = outputProbe(False)
    data = Telemetry(0.,np.eye(3),[],False,False)
    gate.seen.update(front=0.,tag=0.)
    assert gate.send(data,None,0.) == 'waiting' and not commands
    prepare(gate)
    assert all(x.thrust == 0. and rate is None for x,rate in commands)
    state.armed = state.is_offboard = True
    target = px4Target(2.12,(.21,-.06,.87,.32),yawFeed=.5)
    assert gate.send(Telemetry(2.12,np.eye(3),[],True,True),target,2.13) == 'active'
    cmd,rate = commands[-1]
    q = SimpleNamespace(**dict(zip('xyzw',cmd.orientation_xyzw)))
    assert abs(np.dot(px4Attitude(q),target.quaternionWxyz)) == pytest.approx(1.)
    assert rate == .5 and cmd.thrust == .32


@pytest.mark.parametrize('fault',['late','armed','early','mode','lost','reset','camera','refused','ground'])
def test_mavros_output_latches(fault):
    from control.rmuc2027_flight_core import px4Target
    gate,state,commands = outputProbe()
    if fault != 'armed':
        prepare(gate, .5 if fault == 'early' else 2.1)
    t = .52 if fault == 'early' else 2.12
    state.armed = fault != 'ground'
    state.is_offboard = fault != 'mode'
    if fault == 'lost':
        gate.backend.attitudeReady = lambda:False
    if fault == 'reset':
        state.frame_reset_epoch += 1
    if fault == 'ground':
        state.landed_state = 2
    if fault == 'refused':
        gate.backend.sendAttitudeSetpoint = lambda *a,**kw:False
    gate.seen['front'] = t-.4 if fault == 'camera' else t
    target = px4Target(t,(0.,0.,0.,.3))
    data = Telemetry(t,np.eye(3),[],state.armed,True)
    count = len(commands)
    with pytest.raises(RuntimeError):
        gate.send(data,target,t+.16 if fault=='late' else t)
    with pytest.raises(RuntimeError,match='stopped'):
        gate.send(data,target,t)
    assert len(commands) == count


@pytest.mark.parametrize('args', [
    ['--replay','input','--publish-to','local'],
    ['--ros','--publish-to','local','--frames','5'],
    ['--ros','--publish-to','local','--ros-args','-r','x:=y'],
    ['--ros','--allow-hardware'],
    ['--ros','--pub','local'],
])
def test_output_requires_explicit_unbounded_ros(tmp_path,args):
    import subprocess
    exe = Path(__file__).resolve().parents[1]/'scripts/waypoint_flight'
    out = tmp_path/'out'
    result = subprocess.run([sys.executable,'-Bs',str(exe),'--route','missing','--profile','missing',
                             '--out',str(out),*args],capture_output=True)
    assert result.returncode == 2 and not out.exists()
