from pathlib import Path
import sys
import csv
import io
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_navigation import FrontInput, Telemetry
from navigation.rmuc2027_shock import ShockRecovery
from simulation.rmuc2027_vibration import Vibration
from mission.rmuc2027_waypoints import WaypointMission
from mission.rmuc2027_guidance import TimedNavigator


def telemetry(t):
    imu = np.zeros((31,7))
    imu[:,0] = t + np.arange(-30,1)/300
    imu[:,6] = 9.81
    return Telemetry(t,np.eye(3),imu,True,True)


def test_sensor_only_impact_and_old_samples():
    d = telemetry(1.)
    d.imu[-4,4] = -96
    detector = ShockRecovery()
    assert detector.detect(1.,d.imu) == 'impact'
    assert detector.detect(1.01,d.imu) is None
    assert ShockRecovery().detect(1.,telemetry(1.).imu) is None


def test_vibration_is_measured_not_signalled():
    src = FrontInput()
    sim = Vibration(csv.writer(io.StringIO()))
    sim.apply(telemetry(1.),'out',src)
    d = telemetry(3.9)
    src.push(3.9,np.zeros((480,640),np.uint8))
    noisy = sim.apply(d,'out',src)
    assert not src.queue and not d.imu[:,4].any()
    assert ShockRecovery().detect(3.9,noisy.imu) == 'vibration'
    assert sim.apply(telemetry(5.),'out',src).imu[:,4].max() == 0


def scenario():
    m = WaypointMission(dict(name='test',points=[dict(x=1.,y=3.,h=.3,speed=1.,hold=0.)],gap=2.,fault=0))
    m.stage = 'out'
    n = TimedNavigator(None,None)
    n.vel[0] = 1.7
    n.vioReady = n.locked = True
    mapper = SimpleNamespace(job=None,matched=True)
    return SimpleNamespace(nav=n,mission=m,mapper=mapper,front=FrontInput())


def test_rebound_replaces_inconsistent_prior_and_times_out_without_range():
    r = scenario()
    sensor = ShockRecovery()
    d = telemetry(1.)
    d.imu[-1,4] = 120
    sensor.observe(r,d,{})
    assert not r.nav.locked and not r.nav.vioReady and not r.mapper.matched
    assert r.mission.stage == 'stabilize' and r.mission.rtlAt == 1.
    for t in [1.04,1.08,1.12]:
        sensor.observe(r,telemetry(t),dict(velocity_flu=np.array([-.3,0.]),quality=210,distance=2.))
    assert sensor.velocityKnown and r.nav.vel[0] == -.3
    r.mission.stabilizeStep(3.01,r.nav)
    assert r.mission.reason == 'shock_aiding_timeout'


def test_divergence_requires_repeated_flow_disagreement():
    r = scenario()
    sensor = ShockRecovery()
    for t in (1.,1.04,1.08):
        r.nav.diff, r.nav.lastFlow = 3., t
        sensor.observe(r,telemetry(t),{})
        assert (r.mission.stage == 'stabilize') == (t == 1.08)
    assert r.mission.rtlAt is None


def test_impact_while_already_braking_returns_instead_of_replaying_segment():
    r = scenario()
    r.mission.stage = 'brake'
    r.mission.fault = .8
    d = telemetry(1.)
    d.imu[-1,4] = -23.
    d.imu[-1,2] = 4.
    ShockRecovery().observe(r,d,{})
    assert r.mission.stage == 'stabilize' and r.mission.rtlAt == 1.


def test_no_vertical_update_across_step_or_without_motion_estimate():
    r = scenario()
    detector = ShockRecovery()
    detector.quiet = detector.rangeStable = True
    detector.velocityKnown = False
    for i in range(6):
        detector.rangeRate(telemetry(1.+.035*i),2.-.01*i,r.nav)
    assert r.nav.vel[2] == 0.
    detector.velocityKnown = True
    detector.rangeRate(telemetry(1.21),1.6,r.nav)
    assert r.nav.vel[2] == 0. and len(detector.heights) == 1


def test_probe_after_contact_must_brake_before_return():
    r = scenario()
    m,n = r.mission,r.nav
    m.leg(1.,0)
    m.beginShock(2.,n,'impact')
    m.stage, m.headingAtSwitch, m._returnNav = 'probe',0.,n
    m.restored, n.locked = 5.,True
    m.change(5.,'back_entry')
    assert not m.returning and m.rtlAt == 2. and m.reference(5.)[1] == 0.
    n.lastAlt = n.lastFlow = n.lastCoupled = n.lastVio = 5.02
    m.advance(5.02,n)
    assert m.rtlBrake == 5.02 and not m.returning
    n.vel[:] = 0.
    m.advance(5.06,n)
    assert m.returning and m.stage == 'home'
    assert all(e[1] != 'wp_resume' for e in m.status)


def test_missed_short_impulse_requires_two_quality_flow_stops_and_recent_spin():
    r = scenario()
    d = telemetry(1.)
    d.imu[-1,1] = 3.4
    r.nav.lastFlow = .97
    detector = ShockRecovery()
    obs = dict(velocity_flu=np.array([-.1,.03]), quality=210)
    detector.observe(r,d,obs)
    assert r.mission.stage == 'out'
    detector.observe(r,telemetry(1.04),obs)
    assert r.mission.stage == 'stabilize' and r.mission.rtlAt == 1.04


def test_agreeing_small_bias_can_be_corrected_but_cannot_confirm_vio():
    from mission.rmuc2027_guidance import MovingMap
    from navigation.rmuc2027_track import relockEvidence
    mapper = MovingMap(None,None,[])
    fix = SimpleNamespace(ok=True, count=500, lines=30, sigma=.022, residual=.4,
                          markings=90, structure=410, update=np.array([.01,.04,0.,-.011]))
    assert not mapper.shockCorrection(1.,fix,np.zeros(4))
    assert mapper.shockCorrection(1.05,fix,np.zeros(4))
    assert not relockEvidence(fix)
    fix.update[3] = .012
    assert not mapper.shockCorrection(1.10,fix,np.zeros(4))
    assert not mapper.shockCorrection(2.,fix,np.zeros(4))


def test_retreat_keeps_heading_until_clear_and_slews_toward_arena():
    r = scenario()
    m = r.mission
    m.stage, m.shockActive, m.retreating = 'settle', True, True
    m.activeHeading = None
    m.scanYaw, m.commandYaw, m.lastTurn = -1.6,1.6,3.
    m.goal = np.array([1.,6.6])
    assert m.reference(3.04)[2] == 1.6
    m.retreating = False
    assert abs(m.reference(3.08)[2]-1.6) < .041


def test_verified_pose_allows_two_flat_range_samples_but_not_a_map_confirmation():
    from perception.rmuc2027_downward import GroundMap
    terrain = object.__new__(GroundMap)
    terrain.cast = lambda xyz,axes: np.full(len(xyz),2.35)
    nav = TimedNavigator(terrain,None)
    nav.pos[:] = [0.,0.,2.4]
    nav.slopeCheck = True
    nav.verifiedPoseAt = nav.lastAlt = nav.lastDown = 1.
    for t in (1.04,1.08):
        nav.lastFlow = t
        nav.processDown(t,dict(velocity_flu=None,tag=None,distance=2.29),
                        np.eye(3),np.array([0.,0.,9.80665]))
        assert nav.lastAlt == (1. if t == 1.04 else t)
    assert nav.flatUpdates == 1 and nav.lastFix < 0
    nav.reset()
    assert nav.verifiedPoseAt < 0


def test_low_spin_contact_uses_speed_before_first_rebound_frame():
    r = scenario()
    detector = ShockRecovery()
    for i, speed in enumerate([1.62,.59,-.02,-.16]):
        t = 1.+i*.035
        r.nav.lastFlow = t-.035
        r.nav.vel[0] = [1.68,1.19,.63,.29][i]
        detector.observe(r, telemetry(t), dict(quality=230,velocity_flu=np.array([speed,0.])))
    assert r.mission.stage == 'stabilize' and r.mission.rtlAt == t

def test_yaw_scan_can_use_continuous_range_but_cannot_end_stabilization():
    detector = ShockRecovery()
    d = telemetry(1.)
    d.imu[:,3] = 1.4
    detector.detect(1.,d.imu)
    assert detector.rangeStable and not detector.quiet
    d = telemetry(1.04)
    d.imu[:,1] = 1.4
    detector.detect(1.04,d.imu)
    assert not detector.rangeStable and not detector.quiet
