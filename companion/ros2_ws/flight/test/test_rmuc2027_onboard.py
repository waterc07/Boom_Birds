"""机载入口脱机检查。前视 VIO 和 EGO 的边界用记录器代替，不连接飞控。"""
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
from onboard import rmuc2027_onboard as onboard
from perception.rmuc2027_downward import K, BODY_TO_CV
from onboard.rmuc2027_tof_input import TofFrame


def test_no_simulator_import():
    code = """
import sys
from onboard import rmuc2027_onboard
from perception.rmuc2027_flat_vision import FlatVision
from perception.rmuc2027_radar_board import Board
from navigation.rmuc2027_flat_navigation import FlatNavigation
from navigation.rmuc2027_navigation import FrontInput, processImage
from mission.rmuc2027_route import readRoute
import numpy as np

processImage(FrontInput(), np.zeros((480, 640), np.uint8), None, None, None, None)
flat = dict(name='portable', terrain='flat', team='blue', start=dict(x=0,y=0,yaw=0),
            points=[dict(x=1,y=0,h=.8,speed=1,hold=0)], target=None, radar=dict(x=6.,y=2.5,z=1.3,yaw=180.))
with rmuc2027_onboard.offlineNavigation(dict(schema='boom-birds.route.v1', terrain='flat',
                                              mission=flat), hover=.28, ground=.03,
    vision=FlatVision(flat,np.zeros(3),None,surveyedBoard=Board('blue',np.array([6.,2.5,1.3]),np.array([0.,-1.,0.]),np.array([-1.,0.,0.]),0.,'surveyed'))) as port:
    assert isinstance(port.runtime, FlatNavigation)
readRoute(dict(schema='boom-birds.route.v1', terrain='27uc',
               mission=dict(team='blue', tmf_size=16)))
forbidden = ('rmuc2027_station', 'mission_plan', 'flat_plan', 'evaluation', 'simulation.', 'scripts.rmuc2027_', 'gz.', 'rmuc2027_gz_', 'rmuc2027_sih', 'rmuc2027_sim_',
             'rmuc2027_braking', 'rmuc2027_realtime', 'raymap', 'pymavlink')
unexpected = [name for name in sys.modules if name.startswith(forbidden)]
assert not unexpected, unexpected
"""
    subprocess.run([sys.executable, '-Bs', '-c', code], cwd=TOOLS, check=True)


def imu(stamp, count=16):
    raw = np.zeros((count, 7))
    raw[:, 0] = stamp + np.arange(1-count, 1)*.004
    raw[:, 6] = -9.80665
    return raw


def telemetry(t, *, armed=True, offboard=True):
    q = np.roll(Rotation.from_euler('z', .37).as_quat(), 1)
    return onboard.px4Telemetry(t, q, imu(t), armed=armed, offboard=offboard)


def test_frd_to_flu():
    samples = imu(8., 240)
    samples[:, 1:] = [.1, .2, -.3, 1., -2., -9.]
    raw = samples.copy()
    q = np.roll(Rotation.from_euler('ZYX', [.74, -.23, .11]).as_quat(), 1)
    data = onboard.px4Telemetry(8., q, raw, armed=False, offboard=True)
    np.testing.assert_array_equal(raw, samples)
    assert len(data.imu) == 200 and data.stamp == 8.
    np.testing.assert_array_equal(data.imu[:, 0], samples[-200:, 0])
    assert data.imu[-1, 1:] == pytest.approx([.1, -.2, .3, 1., 2., 9.])
    assert Rotation.from_matrix(data.attitude).as_euler('ZYX') == pytest.approx([-.74, .23, .11])


@pytest.mark.parametrize('attitude', [(1., 0., 0.), (.2, 0., 0., 0.), (1., np.nan, 0., 0.)])
def test_invalid_attitude(attitude):
    with pytest.raises(ValueError):
        onboard.px4Telemetry(1., attitude, imu(1.), armed=True, offboard=True)


def test_imu_clock():
    duplicate = imu(1.)
    duplicate[-2] = duplicate[-1]
    hole = imu(1.)
    hole[:5, 0] -= .1
    invalid = imu(1.)
    invalid[7, 2] = np.nan
    for bad in (imu(.96), imu(1.01), imu(1., 3), duplicate, hole, invalid):
        with pytest.raises(ValueError):
            onboard.px4Telemetry(1., (1., 0., 0., 0.), bad, armed=True, offboard=True)


class Field:
    def trace(self, origins, rays):
        return np.full(len(rays), np.inf), np.zeros(len(rays), bool)

    def margin(self, p, radius, moving):
        return 1.


class Planner:
    def __init__(self):
        self.field = Field()
        self.calls = []

    def tick(self, t, mission, nav, observation):
        self.calls.append((t, observation))


class Vio:
    def __init__(self):
        self.samples = []

    def feed(self, stamp, gray, inertial):
        self.samples.append((stamp, gray, inertial))


@pytest.fixture
def rig(tmp_path):
    segments = tmp_path/'lines.npz'
    np.savez(segments, a=[[2., 0., 1.]], b=[[2., 1., 1.]], kind=[0])
    sensors = dict(range=np.array([.01, -.01, -.006]), flow=np.array([0., -.04, -.02]),
                   down=np.array([0., .001, -.017]))
    aircraft = SimpleNamespace(name='175g', hover=.275, front=np.array([.056, .033, .019]),
                               sensors=sensors, foot_z=-.03, clearance=0.,
                               dock=lambda center: np.asarray(center)+[0., 0., .03])
    # 自定义测绘原点、板向和板号，不等于场地模板中的红或蓝方 P01。
    center = (1.72, -.38, 1.81)
    yaw = .69
    anchor = onboard.DockAnchor(center, yaw, aircraft.dock(center), sensors['range'])
    planner = Planner()
    points = [dict(x=2.55, y=.27, h=.48, speed=1., hold=0.)]
    plan = dict(name='measured', points=points, fault=0, tmf_size=16)
    u, v = np.meshgrid(np.linspace(.45, -.45, 16), np.linspace(.3, -.3, 16))
    rays = np.stack([np.ones_like(u), u, v], axis=-1)
    import json
    config=json.loads((TOOLS/'assets/rmuc2027_radar_sim.json').read_text())
    config['blue']['source']='surveyed'
    survey=tmp_path/'test-survey.json'
    survey.write_text(json.dumps(config))
    plan.update(team='blue',radar_board=True)
    return dict(plan=plan, radarSurvey=survey, anchor=anchor, station=3, airframe=aircraft, intrinsic=K,
                bodyToCamera=BODY_TO_CV, staticMesh=planner.field, segments=segments,
                planner=planner, vio=Vio(), rays=rays, tofOffset=[.056, 0., .018])


def test_sensor_cycle(rig):
    t = 8.
    with onboard.onboardNavigation(**rig) as port:
        runtime = port.runtime
        assert runtime.nav.pos == pytest.approx(rig['anchor'].dock)
        assert runtime.mission.home == pytest.approx(rig['anchor'].center[:2])
        down = port.downward
        flowImage = np.zeros((100, 100), np.uint8)
        sample = down.update(t, flowImage, 0., np.zeros(3))
        assert port.cycle(telemetry(t, armed=False), sample) is None
        t += .04
        sample = down.update(t, flowImage, .03, np.zeros(3))
        assert port.cycle(telemetry(t, offboard=False), sample) is None
        t += .04
        sample = down.update(t, flowImage, .03, np.zeros(3))
        target = port.cycle(telemetry(t), sample)
        assert runtime.mission.stage == 'takeoff'
        assert target.quaternionWxyz == pytest.approx([np.cos(.37/2), 0., 0., np.sin(.37/2)])
        t += .04
        assert not runtime.front.push(t, np.zeros((240, 320), np.uint8))
        rgb = np.zeros((480, 640, 3), np.uint8)
        rgb[:, :, 0] = 255
        assert runtime.front.push(t, rgb)
        rgb.fill(0)
        sample = down.updateRates(t, [0., 0.], .11, np.zeros(3), 200, .04)
        zones = np.zeros((16, 16), np.uint16)
        zones[7, 8] = 1200
        target = port.cycle(telemetry(t), sample, TofFrame(t, zones, 'axial_mm'))
        assert target.stamp == t and 0. < target.thrust <= .78
        assert np.linalg.norm(target.quaternionWxyz) == pytest.approx(1.)
        assert runtime.nav.lastFlow == t and runtime.nav.lastAlt == t
        assert runtime.front.used == 1 and runtime.depth.lastStamp == t
        stamp, obs = rig['planner'].calls[-1]
        assert stamp == t and obs[0].shape == (1, 2)
        local = rig['rays'][7, 8]*1.2 + rig['tofOffset']
        world = Rotation.from_euler('z', rig['anchor'].yaw).apply(local)
        assert obs[0][0] == pytest.approx(runtime.nav.pos[:2]+world[:2])
        with pytest.raises(ValueError):
            port.cycle(telemetry(t+.04), sample)
    [(stamp, gray, inertial)] = rig['vio'].samples
    assert stamp == t and gray.shape == (480, 640) and gray[0, 0] == 76
    assert inertial[-1] == pytest.approx([t, 0., 0., 0., 0., 0., 9.80665])


@pytest.mark.parametrize('key,value', [('fault', 1), ('gap_injection', True)])
def test_reject_fault_injection(rig, key, value):
    rig['plan'][key] = value
    with pytest.raises(ValueError, match='injection'):
        with onboard.onboardNavigation(**rig):
            pytest.fail('accepted injection')


def test_calibration_restored_after_error(rig):
    original = [m.copy() for m in (onboard.camera.LEVER, onboard.relock.LEVER,
                                    onboard.plates.ORIGIN, onboard.plates.BASIS)]
    rig['plan']['tmf_size'] = 32
    with pytest.raises(ValueError):
        with onboard.onboardNavigation(**rig):
            pytest.fail('mismatched TMF resolution')
    rig['plan']['tmf_size'] = 16
    with onboard.onboardNavigation(**rig):
        with pytest.raises(RuntimeError):
            with onboard.onboardNavigation(**rig):
                pytest.fail('accepted simultaneous camera calibration')
    for before, after in zip(original, (onboard.camera.LEVER, onboard.relock.LEVER,
                                        onboard.plates.ORIGIN, onboard.plates.BASIS)):
        np.testing.assert_array_equal(before, after)


def test_rate_and_attitude_target():
    runtime = SimpleNamespace(advance=lambda *_: None, finish=lambda *_: (.1, -.2, .3, .4),
                              gap=None, mission=SimpleNamespace(stage='out', inject=0, yawFeed=.5))
    port = onboard.OnboardInput(runtime, None)
    sample = port.cycle(telemetry(2.), {})
    r = Rotation.from_quat(np.roll(sample.quaternionWxyz, -1))
    assert r.as_euler('ZYX') == pytest.approx([-.3, .2, .1])
    assert sample.yawRate == pytest.approx(-.5) and sample.thrust == .4
    runtime.mission.yawFeed = np.nan
    with pytest.raises(ValueError):
        port.cycle(telemetry(2.04), {})
    runtime.mission.stage = 'abort'
    assert port.cycle(telemetry(2.08), {}) is None


def test_three_frames_correct_heading(rig):
    import cv2

    def board(station):
        # 印刷图以每毫米两像素放到校正后图像中心，再顺时针转 4°。
        image = np.full((480, 640), 79, np.uint8)
        image[74:406, 132:508] = cv2.resize(onboard.plates.texture(station), (376, 332),
                                            interpolation=cv2.INTER_AREA)
        affine = cv2.getRotationMatrix2D((320, 240), -4., 1.)
        return cv2.warpAffine(image, affine, (640, 480))

    correct = board(rig['station'])
    other = board(1)
    with onboard.onboardNavigation(**rig) as port:
        nav = port.runtime.nav
        for i, tagImage in enumerate([None, correct, other, correct, correct, correct]):
            t = 8.+i*.04
            sample = port.downward.updateRates(t, [0., 0.], .21, np.zeros(3), 200, .04, tagImage)
            port.cycle(telemetry(t), sample)
            assert nav.anchorReady == (i == 5)
        assert nav.yaw == pytest.approx(rig['anchor'].yaw+np.deg2rad(4.), abs=np.deg2rad(.25))


@pytest.mark.parametrize('inject,gap', [(1, None), (0, object())])
def test_reject_runtime_injection(inject, gap):
    runtime = SimpleNamespace(gap=gap, mission=SimpleNamespace(inject=inject))
    with pytest.raises(ValueError, match='injection'):
        onboard.OnboardInput(runtime, None)


def test_radar_survey_required(rig,tmp_path):
    import json
    cfg = TOOLS/'assets/rmuc2027_radar_sim.json'
    rig.pop('radarSurvey')
    rig['plan'].pop('team')
    rig['plan']['radar_board']=True
    with pytest.raises(ValueError,match='explicit team'):
        with onboard.onboardNavigation(**rig,radarSurvey=cfg):
            pytest.fail('missing team')
    rig['plan']['team']='red'
    with pytest.raises(ValueError,match='survey'):
        with onboard.onboardNavigation(**rig,radarSurvey=cfg):
            pytest.fail('accepted simulator board')
    rows=json.loads(cfg.read_text())
    rows['red']['source']='surveyed'
    rows['red']['face_center_m'][0]= -14.61
    path=tmp_path/'survey.json'
    path.write_text(json.dumps(rows))
    with onboard.onboardNavigation(**rig,radarSurvey=path) as port:
        radar=port.runtime.radar
        assert radar.board.team=='red' and radar.board.center[0]==-14.61
        np.testing.assert_allclose(radar.lever,rig['airframe'].front)


def test_exported_uc_guidance(rig,monkeypatch):
    from rmuc2027_station import server
    from control.rmuc2027_flight_core import FlightCore
    monkeypatch.setattr(server.mission_plan,'check_lines',lambda *args:None)
    monkeypatch.setattr(server.mission_plan,'terrain_warnings',lambda p:[])
    package=server.offline_route(dict(terrain='27uc',mission=dict(rig.pop('plan'),gap=2.2)))
    with onboard.offlineNavigation(package,**rig) as port:
        m=port.runtime.mission
        assert isinstance(m.controller,FlightCore)
        assert not m.moving and not m.crossing and not m.customBoxes
        assert m.points==package['mission']['points']
    package['mission']['fault']=1
    with pytest.raises(ValueError):
        with onboard.offlineNavigation(package,**rig):
            pytest.fail('simulation injection in offline task')


def test_exported_flat_cycle(monkeypatch):
    from rmuc2027_station import server
    from control.rmuc2027_flight_core import FlightCore,px4Target
    from navigation.rmuc2027_flat_navigation import FlatNavigation
    plan=dict(name='flat',terrain='flat',team='blue',start=dict(x=1,y=0,yaw=90),
              points=[dict(x=1,y=1,h=.8,speed=1.,hold=0)],target=None,radar=dict(x=6.,y=2.5,z=1.3,yaw=180.))
    package=server.offline_route(dict(terrain='flat',mission=plan))
    args=dict(hover=.28,ground=.03)
    sim=FlatNavigation(plan,**args)
    from perception.rmuc2027_flat_vision import FlatVision
    from perception.rmuc2027_radar_board import Board
    board=Board('blue',np.array([6.,2.5,1.3]),np.array([0.,-1.,0.]),np.array([-1.,0.,0.]),0.,'surveyed')
    vision=FlatVision(plan,np.zeros(3),None,surveyedBoard=board)
    with onboard.offlineNavigation(package,vision=vision,**args) as port:
        assert type(port.runtime.core) is FlightCore
        frame=Rotation.from_euler('z',np.pi/2).as_matrix()
        for i in range(12):
            t=4.+i*.04
            down=dict(image_t=t,dt=.04,rate_flu=np.zeros(2),quality=150,distance=.03+.01*i)
            sim.measure(t,.04,frame,down['rate_flu'],down['distance'])
            out=port.cycle(telemetry(t,armed=i>0),down)
            if not i:
                assert out is None
                continue
            expected=px4Target(t,sim.step(t,.04,frame),offset=np.pi/2+.37)
            assert out.quaternionWxyz==pytest.approx(expected.quaternionWxyz)
            assert out.thrust==pytest.approx(expected.thrust)
        with pytest.raises(ValueError):
            port.cycle(telemetry(t+.04),down)
        assert port.cycle(telemetry(t+.04,offboard=False),down) is None
        assert port.cycle(telemetry(t+.08),down) is None
