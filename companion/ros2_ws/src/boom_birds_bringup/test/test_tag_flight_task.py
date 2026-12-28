# ******************************************************************************
# @file           : test_tag_flight_task.py
# @brief          : 验证独立 Tag 飞行任务的航段执行和状态迁移。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

from copy import deepcopy
from dataclasses import replace
import math
from pathlib import Path
import numpy as np
import pytest
import yaml
from boom_birds_bringup.attitude_lifecycle import AttitudeMissionConfig
from boom_birds_bringup.lifecycle import Observation, State
from boom_birds_bringup.tag_flight_task import TagFlightTask, LandingFix, loadTask
from boom_birds_bringup.tag_landing_fix import TagLandingFix
from boom_birds_control.attitude_control import wrap
from boom_birds_control.platform_model import BoardObservation
from boom_birds_control.runtime_config import DEFAULTS

ROOT = Path(__file__).resolve().parents[1]
TASKS = ROOT/"config/flight_tasks"
TAG = ROOT.parent/"boom_birds_sim/config/platform_landing_test.yaml"


def tickClear(f, now, observation):
    from boom_birds_bringup.task_depth_guard import ObstacleReport
    f.obstacle = ObstacleReport(now,"CLEAR","TEST_ONLY")
    return f.tick(now,observation)


def makeTask(name="tag_takeoff_land"):
    return TagFlightTask(DEFAULTS, AttitudeMissionConfig(), loadTask(TASKS/(name+".yaml")))


def runTask(name, yaw=0., *, partialDepth=False, depthPeriodTicks=1, useForwardDepth=True):
    f = makeTask(name)
    f.relaxTrialDepthCoverage = partialDepth
    f.useForwardDepth = useForwardDepth
    f.currentYaw = yaw
    assert f.start("test", (99.,99.,99.), 0.)
    origin = (2., -3., .4)
    tag = (origin if name != "tag_forward_land" else
           (origin[0]+math.cos(yaw), origin[1]+math.sin(yaw), origin[2]))
    offboard = armed = nativeLand = False
    landed = 1
    position, velocity = origin, (0.,)*3
    phases, points, actionsSeen = [], [], []
    for index in range(2500):
        now = index*.02
        if f.hold is not None and not nativeLand:
            position, velocity, _ = f.holdSetpoint(now)
            f.currentYaw = wrap(f.yawSetpoint)
        if nativeLand:
            position = (*position[:2], max(origin[2], position[2]-.2*.02))
            velocity = (0.,0.,-.2) if position[2] > origin[2] else (0.,)*3
        if f.state == State.LANDING and position[2] <= origin[2]+.025:
            landed, velocity = 1, (0.,)*3
        height = position[2]-origin[2]
        visible = math.dist(position[:2], tag[:2]) < .3 and height > 0.
        f.fix = LandingFix(now, tag, height) if visible else None
        o = Observation(session="test", connected=True, armed=armed, landed=landed,
            status_age=0., pose_age=0., position=tuple(position), velocity=tuple(velocity),
            mode_detail="auto:land" if nativeLand else ("offboard" if offboard else "manual"), alignment=True,
            sensors_ready=True, sending=True)
        if not useForwardDepth:
            actions = f.tick(now, o)
        elif partialDepth:
            from boom_birds_bringup.task_depth_guard import ObstacleReport
            if index % depthPeriodTicks == 0:
                f.obstacle = ObstacleReport(now, "UNKNOWN", "corridor_depth_unknown", valid_coverage=.30)
            actions = f.tick(now, o)
        else:
            actions = tickClear(f, now, o)
        assert "enable_planner" not in actions
        actionsSeen += actions
        if "offboard" in actions: offboard = True
        if "land" in actions: nativeLand = True
        if "arm" in actions: armed, landed = True, 2
        if "disarm" in actions: armed = False
        if not phases or phases[-1] != (f.phase, f.stageIndex):
            phases.append((f.phase, f.stageIndex))
        points.append((now, position, f.currentYaw, f.state))
        if f.state in (State.COMPLETE, State.FAULT_LATCHED):
            break
    assert f.state == State.COMPLETE, (f.state, f.reason, phases, now)
    assert (f.flightSession.state, f.flightSession.reason) == ("COMPLETE", "landed_disarmed")
    assert f.tick(now+.02, o) == []
    assert f.goal_reached and actionsSeen.count("land") == 1
    assert now < f.mission.flight_budget_s
    assert math.dist(position[:2], tag[:2]) < .05
    return f, points, phases


@pytest.mark.parametrize("name", ["tag_takeoff_land", "tag_return_turn", "tag_forward_land"])
@pytest.mark.parametrize("yaw", [0., math.pi/2, 2.8])
def test_complete_routes_in_takeoff_frame(name, yaw):
    f, points, phases = runTask(name, yaw)
    assert max(sample[1][2] for sample in points) == pytest.approx(.4+.8, abs=.01)
    if name == "tag_return_turn":
        assert [phase for phase,index in phases if phase in ("MOVE","TURN")] == ["MOVE","TURN","MOVE"]
        assert abs(wrap(f.yawSetpoint-yaw-math.pi)) < .001
        far = max(points, key=lambda sample: math.dist(sample[1][:2], (2.,-3.)))
        assert far[1][0] == pytest.approx(2+math.cos(yaw), abs=.01)
        assert far[1][1] == pytest.approx(-3+math.sin(yaw), abs=.01)
    elif name == "tag_forward_land":
        assert not any(phase == "TURN" for phase,index in phases)


def airborneTask():
    f = makeTask()
    f.currentYaw = .3
    f.start("test", (0.,0.,0.), 0.)
    o = Observation(session="test", connected=True, armed=True, landed=2, status_age=0.,
        pose_age=0., position=(0.,0.,.6), velocity=(0.,)*3, mode_detail="offboard",
        alignment=True, sensors_ready=True, sending=True)
    f.initialYaw = f.yawSetpoint = .3
    f.takeoffOrigin = (0.,0.,0.)
    f.groundZ = 0.
    f.hold = (0.,0.,.6)
    f.flightStarted = 0.
    f.armRequested = True
    f.armed_seen = True
    f.state = State.EXECUTING
    f.beginStage(1.)
    f.beginStage(1.1)
    return f, o


@pytest.mark.parametrize("fault,reason", [("status", "telemetry_stall"), ("mode", "offboard_lost"),
                                          ("disarm", "unexpected_disarm")])
def test_tag_session_fault_latches_until_restart(fault, reason):
    f,o = airborneTask()
    tickClear(f,1.2,o)
    assert f.flightSession.active
    bad = {"status": replace(o,status_age=2.), "mode": replace(o,mode_detail="position"),
           "disarm": replace(o,armed=False)}[fault]
    actions = tickClear(f,1.24,bad)
    assert "hold_setpoint" not in actions and "disarm" not in actions
    assert ("land" in actions) == (fault != "mode")
    assert (f.flightSession.state, f.flightSession.reason) == ("FAULT_LATCHED", reason)
    assert not tickClear(f,1.28,o)
    assert not f.start("next",(0.,0.,0.),2.)


@pytest.mark.parametrize("bad,reason", [
    (dict(session="stale"), "session_changed"),
    (dict(fcu_epoch=2<<32), "flight_controller_restart"),
    (dict(fcu_epoch=None), "flight_controller_restart"),
])
def test_tag_platform_rejects_stale_completion(bad, reason):
    f,o = airborneTask()
    tickClear(f,1.2,o)
    f.boot_epoch = 1
    status = dict(session=f.session,fcu_epoch=1<<32,landed_disarmed=True)
    assert f.platformComplete(1.3,{**status,**bad},"")
    assert f.platformComplete(1.4,status,"")
    assert (f.flightSession.state, f.flightSession.reason) == ("FAULT_LATCHED", reason)


def test_tag_platform_completion_needs_fresh_ground_and_disarm():
    f,o = airborneTask()
    tickClear(f,1.2,o)
    f.boot_epoch = 1
    status = dict(session=f.session,fcu_epoch=1<<32)
    assert not f.platformComplete(1.3,status,"")
    assert not f.platformComplete(1.4,dict(status,landed_disarmed=False),"")
    assert f.flightSession.state == "WAIT_DISARM"
    assert f.platformComplete(1.5,dict(status,landed_disarmed=True),"")
    assert f.flightSession.state == "COMPLETE"


def test_tag_loss_stops_descent_and_falls_back_without_disarming():
    f,o = airborneTask()
    f.fix = LandingFix(1.1, (0.,0.,0.), .6)
    tickClear(f,1.1,o)
    f.fix=LandingFix(1.2,(0.,0.,0.),.6)
    tickClear(f,1.2,o)
    f.fix=LandingFix(1.3,(0.,0.,0.),.6)
    tickClear(f,1.3,o)
    f.fix=LandingFix(1.4,(0.,0.,0.),.6)
    tickClear(f,1.4,o)
    f.fix=LandingFix(1.5,(0.,0.,0.),.6)
    tickClear(f,1.5,o)
    f.fix=LandingFix(1.6,(0.,0.,0.),.6)
    tickClear(f,1.6,o)
    f.fix = LandingFix(1.7, (0.,0.,0.), .6)
    tickClear(f,1.7,o)
    assert f.state == State.LANDING
    f.fix = LandingFix(1.8, (0.,0.,0.), .6)
    tickClear(f,1.8,o)
    assert f.landingSetpoint[2] < .6
    f.fix = None
    tickClear(f,1.82,o)
    assert f.landingSetpoint[2] == .6
    actions = tickClear(f,2.4,o)
    assert f.state == State.FAULT_LATCHED and f.reason == "task_tag_lost"
    assert "land" in actions and "disarm" not in actions


@pytest.mark.parametrize("fault", ["manual", "pose", "boundary", "wrong_landing_area"])
def test_faults_do_not_continue_the_route(fault):
    f,o = airborneTask()
    if fault == "manual":
        o = replace(o, mode_detail="manual")
    elif fault == "pose":
        o = replace(o, alignment=False)
    elif fault == "boundary":
        o = replace(o, position=(2.,0.,.6))
    else:
        f.fix = LandingFix(1.2, (.8,0.,0.), .6)
    actions = tickClear(f,1.2,o)
    assert f.state == State.FAULT_LATCHED
    assert "disarm" not in actions
    assert ("land" in actions) == (fault != "manual")


def test_budget_uses_native_land_instead_of_untagged_descent():
    f,o = airborneTask()
    f.phase = "MOVE"
    actions = tickClear(f,31.,o)
    assert f.state == State.FAULT_LATCHED
    assert "land" in actions and "hold_setpoint" not in actions


def test_tag_required_before_departure_but_not_for_task_three():
    f = makeTask("tag_return_turn")
    f.currentYaw = f.initialYaw = f.yawSetpoint = 0.
    f.start("s", (0.,0.,0.), 0.)
    f.currentYaw = f.initialYaw = f.yawSetpoint = 0.
    f.hold = (0.,0.,.6)
    f.takeoffOrigin = (0.,0.,0.)
    f.groundZ = 0.
    f.state = State.EXECUTING
    f.beginStage(1.)
    o = Observation(position=f.hold, velocity=(0.,)*3)
    for t in [1.,2.,3.]:
        f._executingActions(t,o)
    assert f.stageIndex == 0


@pytest.mark.parametrize("bad", ["nan", "no_land", "unknown_step", "radius"])
def test_task_validation(tmp_path,bad):
    t = loadTask(TASKS/"tag_return_turn.yaml")
    if bad == "nan": t["max_speed_m_s"] = float("nan")
    if bad == "no_land": t["steps"].pop()
    if bad == "unknown_step": t["steps"][0]["action"] = "planner"
    if bad == "radius": t["steps"][1]["forward_m"] = 5.
    path = tmp_path/"task.yaml"
    path.write_text(yaml.safe_dump(t))
    with pytest.raises(ValueError):
        loadTask(path)


def trackerInput(stamp=10., yaw=math.pi/2):
    profile = yaml.safe_load(TAG.read_text())
    tracker = TagLandingFix(profile, testOnly=True)
    q = (0.,0.,math.sin(yaw/2),math.cos(yaw/2))
    tracker.addPose(stamp, (2.,3.,.6), q)
    tracker.addRange(stamp, .58, .04, 5., "range_sensor")
    pose = np.eye(4)
    # Board +z is up in body FLU; board point is forward .1 m and below .6 m.
    pose[:3,3] = [.1,0.,-.6]
    observation = BoardObservation(stamp, profile["board"]["name"], True, "ok",
        tuple(map(tuple,pose)), (7,), .1, 5., 100.)
    tracker.submit(observation)
    return tracker, observation


def test_tag_geometry_uses_sampled_body_rotation():
    tracker,o = trackerInput()
    fix = tracker.evaluate(10.01)
    assert fix.target == pytest.approx((2.,3.1,0.))
    assert fix.height == pytest.approx(.6)
    assert fix.stamp == 10.


@pytest.mark.parametrize("bad", ["stale","future","wrong_id","frame","ambiguous","reprojection",
                                  "no_range","range_jump","pair","tilt","reordered"])
def test_tag_bad_inputs_revoke_fix(bad):
    tracker,o = trackerInput()
    assert tracker.evaluate(10.01)
    if bad == "stale":
        assert tracker.evaluate(10.2) is None
        return
    if bad == "future": o = replace(o,stamp=11.)
    if bad == "wrong_id": o = replace(o,tag_ids=(8,))
    if bad == "frame": o = replace(o,frame="optical")
    if bad == "ambiguous": o = replace(o,ambiguity_ratio=1.)
    if bad == "reprojection": o = replace(o,reprojection_px=20.)
    if bad == "no_range": tracker.ranges.clear()
    if bad == "range_jump":
        tracker.ranges.clear()
        tracker.addRange(10.,1.,.04,5.,"range_sensor")
    if bad == "pair": o = replace(o,stamp=10.08)
    if bad == "tilt":
        pose = np.asarray(o.T_body_platform).copy()
        pose[:3,:3] = np.diag([1.,-1.,-1.])
        o = replace(o,T_body_platform=tuple(map(tuple,pose)))
    if bad == "reordered": o = replace(o,stamp=9.99)
    tracker.submit(o)
    assert tracker.evaluate(10.1) is None


def test_tag_only_approach_survives_range_disagreement_without_a_descent_fix():
    tracker, observation = trackerInput()
    tracker.ranges.clear()
    tracker.addRange(10., 1., .04, 5., "range_sensor")
    assert tracker.evaluate(10.01, allowApproach=True) is None
    assert tracker.reason == "tag_range_pose_disagreement"
    assert tracker.approach.target == pytest.approx((2., 3.1, 0.))
    assert tracker.approach.source == "tag_approach"
    tracker.submit(replace(observation, tag_ids=(8,)))
    assert tracker.evaluate(10.01, allowApproach=True) is None
    assert tracker.approach is None


def test_repeated_tag_does_not_refresh_sample_age():
    tracker,o = trackerInput()
    assert tracker.evaluate(10.01)
    tracker.submit(o)
    assert tracker.evaluate(10.14).stamp == 10.
    assert tracker.evaluate(10.16) is None


def test_range_invalid_clears_old_sample():
    tracker,o = trackerInput()
    assert tracker.evaluate(10.01)
    tracker.addRange(10.02, float("nan"), .04,5.,"range_sensor")
    assert tracker.evaluate(10.03) is None


def test_tag_target_jump_is_rejected():
    tracker,o = trackerInput()
    assert tracker.evaluate(10.01)
    pose = np.asarray(o.T_body_platform).copy()
    pose[0,3] = 1.
    tracker.addPose(10.02, (2.,3.,.6), (0.,0.,math.sin(math.pi/4),math.cos(math.pi/4)))
    tracker.addRange(10.02,.58,.04,5.,"range_sensor")
    tracker.submit(replace(o,stamp=10.02,T_body_platform=tuple(map(tuple,pose))))
    assert tracker.evaluate(10.03) is None
    assert tracker.reason == "tag_target_jump"


def test_reacquire_after_180_degree_turn_uses_new_rotation_baseline():
    tracker,o = trackerInput()
    first = tracker.evaluate(10.01)
    tracker.addPose(11., (2.,3.,.6), (0.,0.,math.sin(3*math.pi/4),math.cos(3*math.pi/4)))
    tracker.addRange(11.,.58,.04,5.,"range_sensor")
    pose = np.eye(4)
    pose[:3,:3] = np.diag([-1.,-1.,1.])
    pose[:3,3] = [-.1,0.,-.6]
    tracker.submit(replace(o,stamp=11.,T_body_platform=tuple(map(tuple,pose))))
    fix = tracker.evaluate(11.01)
    assert fix is not None,tracker.reason
    assert fix.target == pytest.approx(first.target)


def test_impossible_route_budget_is_rejected_before_start():
    task = loadTask(TASKS/"tag_return_turn.yaml")
    task["max_speed_m_s"] = .01
    with pytest.raises(ValueError,match="duration_exceeds"):
        TagFlightTask(DEFAULTS, AttitudeMissionConfig(), task)


def test_offline_feature_loss_ekf_projection_drives_landing_state_machine():
    from boom_birds_control.landing_ekf_reference import EkfReferenceSample, LandingEkfReference
    from boom_birds_control.landing_ekf_projection import EkfLandingProjection, FeatureWorldSample
    f, obs = airborneTask()
    for i in range(7):
        t = 1.1+i*.1
        f.fix = LandingFix(t,(0.,0.,0.),.6,source="resolved_tag")
        tickClear(f,t,obs)
    assert f.state == State.LANDING
    ref = EkfLandingProjection(LandingEkfReference(max_age_s=.2,max_pair_skew_s=.05,
        max_accuracy_m=.2,max_duration_s=12.,max_displacement_m=.5,max_speed_m_s=1.))
    def sample(t):
        return EkfReferenceSample(t,(10.,20.),True,False,.05,0,0)
    start = 1.8
    feature = FeatureWorldSample(start,start,(0.,0.),(0.,0.),0.)
    assert ref.step(start,feature,sample(start),(0.,0.)).source == "visual"
    # Synthetic EKF and range remain valid after the feature stream disappears.
    height=.6
    native=False
    for i in range(250):
        t=start+i*.05
        xy=ref.step(t,None,sample(t),(0.,0.))
        assert xy is not None and xy.source=="ekf", (t,ref.reason)
        z=max(0.,height-f.obstacleConfig.ground_clearance_m)
        obs=replace(obs,position=(*xy.position_world_xy,z),velocity=(0.,0.,0.))
        f.fix=LandingFix(t,(*xy.target_world_xy,0.),height,source="ekf")
        actions=tickClear(f,t,obs)
        if "land" in actions:
            native=True
            break
        assert f.state==State.LANDING, (f.state,f.reason,t)
        height=max(.01,height-.08*.05)
    assert native and f.phase=="PX4_FINAL_LAND"


@pytest.mark.parametrize("fault", ["budget", "velocity", "descent", "braking"])
def test_task_profile_rejects_incompatible_limits_before_launch(fault):
    from boom_birds_bringup.tag_flight_task import taskFromProfile
    from boom_birds_bringup.task_depth_guard import loadObstacleConfig
    profile = yaml.safe_load((ROOT.parent/"boom_birds_control/config/attitude_hardware.yaml").read_text())
    task = loadTask(TASKS/"tag_return_turn.yaml")
    obstacle = loadObstacleConfig(ROOT/"config/tag_obstacle_guard.yaml")
    if fault == "budget":
        profile["mission"]["flight_budget_s"] = 40.
        reason = "tag_task_nominal_duration_exceeds_flight_budget"
    elif fault == "velocity":
        profile["controller"]["max_velocity"] = .2
        reason = "tag_task_exceeds_controller_limits"
    elif fault == "descent":
        profile["mission"]["landing_speed"] = .1
        reason = "tag_task_landing_speed_exceeds_profile"
    else:
        obstacle = replace(obstacle, braking_accel_m_s2=4.)
        reason = "obstacle_braking_exceeds_controller"
    with pytest.raises(ValueError, match=reason):
        taskFromProfile(DEFAULTS, profile, task, obstacle)


def test_capture_and_descent_share_one_landing_reserve():
    f, o = airborneTask()
    assert f.state == State.LANDING and f.phase == "TAG_ACQUIRE"
    entered = f.entered
    initialHeight = f.landingSetpoint[2]
    for now in (1.1, 1.2, 1.3):
        f.fix = LandingFix(now, (0., 0., 0.), .6)
        tickClear(f, now, o)
        assert f.landingSetpoint[2] == initialHeight
        assert f.phase == "TAG_ACQUIRE"
    for now in (1.4, 1.5, 1.6, 1.7):
        f.fix = LandingFix(now, (0., 0., 0.), .6)
        tickClear(f, now, o)
    assert f.phase == "TAG_DESCEND"
    assert f.entered == entered
    f.fix = LandingFix(entered+14.01, (0., 0., 0.), .6)
    actions = tickClear(f, entered+14.01, o)
    assert f.reason == "landing_timeout" and "land" in actions
    assert "disarm" not in actions


def test_capture_may_cross_route_deadline_without_early_descent():
    f, o = airborneTask()
    f.flightStarted = -29.
    f.fix = LandingFix(2.1, (0., 0., 0.), .6)
    height = f.landingSetpoint[2]
    tickClear(f, 2.1, o)
    assert f.state == State.LANDING and f.phase == "TAG_ACQUIRE"
    assert f.landingSetpoint[2] == height


def test_legacy_handover_still_rejects_an_insufficient_budget():
    with pytest.raises(ValueError, match="tag_task_nominal_duration_exceeds_flight_budget"):
        TagFlightTask(DEFAULTS, AttitudeMissionConfig(),
                      loadTask(TASKS/"tag_return_turn.yaml"), handover=True)


def test_landed_during_capture_is_not_task_completion():
    f, o = airborneTask()
    actions = tickClear(f, 1.2, replace(o, armed=False, landed=1))
    assert f.state == State.FAULT_LATCHED
    assert f.reason == "landing_before_px4_land"
    assert not f.goal_reached and "disarm" not in actions


@pytest.mark.parametrize("enforceDeadlines, now", [(True, 12.), (False, 70.)])
def test_native_land_waits_for_disarm_heartbeat_after_own_request(enforceDeadlines, now):
    from types import SimpleNamespace
    from boom_birds_bringup.tag_flight_task import TagFlightTask
    from boom_birds_bringup.lifecycle import State
    from boom_birds_bringup.attitude_lifecycle import AttitudeMissionConfig
    from boom_birds_control.runtime_config import DEFAULTS
    task=object.__new__(TagFlightTask)
    task.nativeLandStarted=10.;task.entered=-3.;task.flightStarted=0.
    task.session='test';task.boot_epoch=0;task.nativeLandConfirmed=True;task.disarmRequested=True
    task.mission=AttitudeMissionConfig();task.config=DEFAULTS;task.task={'final_land_timeout_s':8.}
    task.state=State.LANDING
    task.enforceTaskDeadlines=enforceDeadlines
    observation=SimpleNamespace(connected=True,session='test',status_age=.1,boot_epoch=0,
        landed=1,armed=True,mode_detail='auto:loiter')
    assert task.nativeFinalTick(now,observation)==[]
    assert task.state==State.LANDING
    observation.armed=False
    task.transition=lambda state,now,reason:setattr(task,'state',state)
    assert task.nativeFinalTick(now+.1,observation)==['cancel']
    assert task.state==State.COMPLETE


@pytest.mark.parametrize('distance', (.01,.8,1.,3.141592653589793))
def test_velocity_motion_profile_reaches_target_with_original_kinematic_limits(distance):
    from boom_birds_bringup.tag_flight_task import trapezoidSegment, trapezoidDuration
    import numpy as np
    vmax,amax=.3,.3
    duration=trapezoidDuration(distance,vmax,amax)
    rows=[trapezoidSegment(t,distance,vmax,amax) for t in np.linspace(0,duration,1001)]
    assert rows[0][0]==0 and rows[-1]==(1.,0.,0.)
    assert all(0<=p<=1 and abs(v*distance)<=vmax+1e-9 and abs(a*distance)<=amax+1e-9 for p,v,a in rows)
    assert all(b[0]>=a[0] for a,b in zip(rows,rows[1:]))


def test_identical_pose_and_range_duplicates_preserve_landing_inputs():
    from types import SimpleNamespace
    tracker=TagLandingFix(yaml.safe_load(TAG.read_text()),testOnly=True)
    tracker.addPose(10.,(0.,0.,0.),(0.,0.,0.,1.))
    tracker.addRange(10.,.8,.1,5.,"range_sensor")
    pending=SimpleNamespace(stamp=10.,valid=False)
    tracker.pending=pending;generation=tracker.generation
    for _ in range(5):
        tracker.addPose(10.,(0.,0.,0.),(0.,0.,0.,1.))
        tracker.addRange(10.,.8,.1,5.,"range_sensor")
    assert tracker.pending is pending and tracker.generation==generation
    assert len(tracker.poses)==len(tracker.ranges)==1
    assert tracker.poses[0][0]==tracker.ranges[0][0]==10.
    with pytest.raises(ValueError,match="clock_reset"):
        tracker.addPose(10.,(.01,0.,0.),(0.,0.,0.,1.))
    assert tracker.pending is None and not tracker.poses and not tracker.ranges


def test_backward_pose_and_changed_range_at_same_stamp_remain_invalid():
    tracker=TagLandingFix(yaml.safe_load(TAG.read_text()),testOnly=True)
    tracker.addPose(10.,(0.,0.,0.),(0.,0.,0.,1.))
    with pytest.raises(ValueError,match="clock_reset"):
        tracker.addPose(9.99,(0.,0.,0.),(0.,0.,0.,1.))
    tracker.addRange(10.,.8,.1,5.,"range_sensor")
    tracker.addRange(10.,.9,.1,5.,"range_sensor")
    assert not tracker.ranges and tracker.reason=="tag_range_invalid"



def test_trial_depth_coverage_keeps_stale_and_blocked_checks():
    from boom_birds_bringup.task_depth_guard import ObstacleReport
    task = makeTask()
    grounded = Observation(landed=1, armed=False)
    task.obstacle = ObstacleReport(1., "UNKNOWN", "corridor_depth_unknown", valid_coverage=.30)
    assert not task.obstacleClear(1.)
    task.relaxTrialDepthCoverage = True
    assert task.obstacleClear(1.)
    assert not task.obstacleClear(2.)
    task.obstacle = replace(task.obstacle, valid_coverage=.29)
    assert not task.obstacleClear(1.)
    task.obstacle = replace(task.obstacle, reason="depth_geometry", valid_coverage=.80)
    assert not task.obstacleClear(1.)
    task.obstacle = ObstacleReport(1., "BLOCKED", "obstacle_in_corridor", nearest_m=.48)
    task.tick(1., grounded)
    assert not task.obstacleClear(1.)
    task.obstacle = ObstacleReport(1.1, "UNKNOWN", "corridor_depth_unknown", valid_coverage=.80)
    assert not task.obstacleClear(1.1)
    task.obstacle = ObstacleReport(1.2, "CLEAR", "corridor_clear")
    task.tick(1.2, grounded)
    task.obstacle = ObstacleReport(1.3, "UNKNOWN", "corridor_depth_unknown", valid_coverage=.30)
    assert task.obstacleClear(1.3)


def test_trial_takeoff_hold_and_landing_accept_30_percent_depth():
    runTask("tag_takeoff_land", partialDepth=True)



def test_trial_depth_grace_is_bounded_and_blocked_or_invalid_reports_preempt_it():
    from boom_birds_bringup.task_depth_guard import ObstacleReport

    task = makeTask()
    task.relaxTrialDepthCoverage = True
    task.state = State.TAKEOFF
    task._lastTrialClearStamp = 1.
    task.obstacle = ObstacleReport(1., "UNKNOWN", "depth_stale")
    assert task.obstacleReport(1.45).reason == "trial_depth_grace"
    assert task.obstacleClear(1.45)
    assert not task.obstacleClear(1.61)
    task.obstacle = ObstacleReport(1.4, "UNKNOWN", "corridor_depth_unknown", valid_coverage=.10)
    assert task.obstacleClear(1.45)
    task.obstacle = ObstacleReport(1.4, "BLOCKED", "obstacle_in_corridor", .22, True)
    assert not task.obstacleClear(1.45)
    task.obstacle = ObstacleReport(-math.inf, "UNKNOWN", "depth_geometry")
    assert not task.obstacleClear(1.45)
    task.obstacle = ObstacleReport(1., "UNKNOWN", "depth_stale")
    task.state, task.phase = State.EXECUTING, "MOVE"
    assert not task.obstacleClear(1.45)



def test_trial_completes_with_400_ms_between_valid_depth_reports():
    runTask("tag_takeoff_land", partialDepth=True, depthPeriodTicks=20)


def test_task1_completes_without_forward_depth():
    task, points, phases = runTask("tag_takeoff_land", useForwardDepth=False)
    assert max(p[1][2] for p in points) == pytest.approx(1.2, abs=.01)
    assert any(phase == "PX4_FINAL_LAND" for phase, _ in phases)
    assert task.obstacleReport(points[-1][0]).reason == "forward_depth_disabled"


def test_airborne_landing_waits_for_pilot_and_never_requests_arming():
    task = makeTask()
    task.airborneLanding = True
    task.useForwardDepth = False
    task.currentYaw = 0.
    assert task.start("air", (0.,)*3, 1.)
    o = Observation(session="air", connected=True, armed=True, landed=2,
        status_age=0., pose_age=0., position=(1., 2., .8), velocity=(0.,)*3,
        mode_detail="altctl", alignment=True, sensors_ready=True, sending=True)
    task.fix = LandingFix(1., (1.05,2.,0.), .8)
    assert task.tick(1., o) == ["hold_setpoint"]
    assert task.state == State.HOLD_READY and task.phase == "AIRBORNE_PRESTREAM"
    assert task.tick(1.1, o) == ["hold_setpoint"]
    readyAt = 1.2 + max(1., task.mission.prestream_s)
    task.fix = replace(task.fix, stamp=readyAt)
    assert task.tick(readyAt, o) == ["hold_setpoint"]
    assert task.phase == "WAIT_OFFBOARD" and task.flightStarted is None
    assert task.tick(readyAt+.1, replace(o, mode_detail="offboard")) == ["hold_setpoint"]
    assert task.state == State.LANDING and task.phase == "TAG_ACQUIRE"
    assert task.groundZ == 0. and task.flightStarted == readyAt+.1


@pytest.mark.parametrize(("fault", "mode", "reason"), (
    ("early", "offboard", "airborne_offboard_before_ready"),
    ("tag_lost", "offboard", "airborne_offboard_before_ready"),
    ("frame_reset", "offboard", "vio_or_attitude_invalid"),
    ("mode_change", "auto:loiter", "airborne_manual_mode_lost"),
))
def test_airborne_handoff_aborts_on_lost_evidence(fault, mode, reason):
    task = makeTask()
    task.airborneLanding = True
    task.useForwardDepth = False
    task.currentYaw = 0.
    assert task.start("air", (0.,)*3, 1.)
    o = Observation(session="air", connected=True, armed=True, landed=2,
        status_age=0., pose_age=0., position=(1., 2., .8), velocity=(0.,)*3,
        mode_detail="altctl", alignment=True, sensors_ready=True, sending=True)
    task.fix = LandingFix(1., (1.05,2.,0.), .8)
    assert task.tick(1., o) == ["hold_setpoint"]
    now = 1.01
    if fault in ("tag_lost", "frame_reset"):
        task.phase = "WAIT_OFFBOARD"
    if fault == "tag_lost":
        task.fix = None
    if fault == "frame_reset":
        # Finish a valid handoff, then lose the reference in the Tag landing phase.
        assert task.tick(now, replace(o, mode_detail=mode)) == ["hold_setpoint"]
        now += .01
        o = replace(o, alignment=False, sensors_ready=False)
    actions = task.tick(now, replace(o, mode_detail=mode))
    assert task.state == State.FAULT_LATCHED and task.reason == reason
    assert "hold_setpoint" not in actions and "arm" not in actions
    assert ("land" in actions) == (mode == "offboard")


def test_continuous_final_descent_hands_off_while_following_tag_features():
    task, observation = airborneTask()
    task.task.update(continuous_final_descent=True, final_land_height_m=.16)
    task.state, task.phase = State.LANDING, "TAG_DESCEND"
    task.groundZ = 0.
    task.segmentGoal = (0., 0., 0.)
    task.entered, task.lastLandingTick, task.alignSince = 1., 1., .5
    task.landingSetpoint = np.array((0., 0., .30))
    for now, height in ((1.1, .30), (1.3, .24), (1.5, .18)):
        task.fix = LandingFix(now, task.segmentGoal, height, source="features")
        observation = replace(observation, position=(0., 0., height - task.obstacleConfig.ground_clearance_m),
                              velocity=(0., 0., -.08))
        actions = task.landingActions(now, observation, acquiring=False)
        assert actions == ["hold_setpoint"]
        assert task.landingVelocity[2] == pytest.approx(-.08)
        assert task.finalCaptureZ is None
    task.fix = LandingFix(1.64, task.segmentGoal, .16, source="features")
    observation = replace(observation, position=(0., 0., .16 - task.obstacleConfig.ground_clearance_m))
    assert task.landingActions(1.64, observation, acquiring=False) == ["cancel", "disable_planner", "land"]
    assert task.phase == "PX4_FINAL_LAND"


def test_landing_setpoint_advances_using_simulation_clock():
    task, observation = airborneTask()
    task.task.update(continuous_final_descent=True, final_land_height_m=.16)
    task.enforceTaskDeadlines = False
    task.motionClock = lambda: 1.01
    task.state, task.phase = State.LANDING, "TAG_DESCEND"
    task.groundZ = 0.
    task.segmentGoal = (0., 0., 0.)
    task.entered, task.lastLandingTick, task.alignSince = 1., 1., .5
    task.landingSetpoint = np.array((0., 0., .30))
    task.fix = LandingFix(40., task.segmentGoal, .30)
    observation = replace(observation, position=(0., 0., .30 - task.obstacleConfig.ground_clearance_m))
    assert task.landingActions(40., observation, acquiring=False) == ["hold_setpoint"]
    assert task.landingSetpoint[2] == pytest.approx(.30 - .01 * task.task["flare_speed_m_s"])


def test_simulated_airborne_round_trip_starts_with_the_first_route_step():
    task = makeTask("tag_return_turn")
    task.airborneLanding = True
    task.airborneRouteGroundZ = 0.
    task.useForwardDepth = False
    task.currentYaw = 0.
    assert task.start("air", (0.,)*3, 1.)
    observation = Observation(session="air", connected=True, armed=True, landed=2,
        status_age=0., pose_age=0., position=(1., 2., .8), velocity=(0.,)*3,
        mode_detail="posctl", alignment=True, sensors_ready=True, sending=True)
    task.fix = LandingFix(1., (1., 2., 0.), .8)
    assert task.tick(1., observation) == ["hold_setpoint"]
    assert task.tick(1.1, observation) == ["hold_setpoint"]
    readyAt = 1.2 + max(1., task.mission.prestream_s)
    task.fix = replace(task.fix, stamp=readyAt)
    assert task.tick(readyAt, observation) == ["hold_setpoint"]
    assert task.phase == "WAIT_OFFBOARD"
    assert task.tick(readyAt+.1, replace(observation, mode_detail="offboard")) == ["hold_setpoint"]
    assert task.state == State.EXECUTING and task.phase == "HOLD" and task.stageIndex == 0


def test_simulated_return_hands_off_to_tag_before_odometry_goal_without_descending():
    task = makeTask("tag_return_turn")
    task.airborneRouteGroundZ = 0.
    task.useForwardDepth = False
    task.state = State.EXECUTING
    task.landingInputsReady = True
    task.takeoffOrigin = (0., 0., .8)
    task.groundZ = 0.
    task.initialYaw = 0.
    task.currentYaw = task.yawSetpoint = math.pi
    task.stageIndex = 2
    task.hold = (1., 0., .8)
    task.beginStage(1.)
    assert task.phase == "RETURN_LANDING"
    observation = Observation(position=(.25, .03, .83), velocity=(-.2, 0., 0.), pose_age=0., landed=2)
    for index in range(4):
        now = 2. + .04 * index
        task.approachFix = LandingFix(now, (.02, 0., 0.), .8, source="tag_approach", tag_ids=(7,))
        assert task._executingActions(now, observation) == ["hold_setpoint"]
        if index < 3:
            assert task.phase == "RETURN_LANDING"
    assert task.phase == "TAG_ACQUIRE"
    assert task.approachTakeover
    assert task.landingSetpoint == list(observation.position)

    assert task.landingActions(now + .04, observation, acquiring=True) == ["hold_setpoint"]
    assert task.landingSetpoint[0] < observation.position[0]
    assert task.landingSetpoint[2] == observation.position[2]
    assert task.phase == "TAG_ACQUIRE"
    task.approachFix = None
    assert task.landingActions(now + .08, observation, acquiring=True) == ["hold_setpoint"]
    assert task.landingSetpoint == list(observation.position)


def test_inertial_hold_resumes_remaining_move_without_restoring_blind_yaw():
    task = makeTask("tag_return_turn")
    task.velocityMode = True
    task.state = State.EXECUTING
    task.phase = "MOVE"
    task.stageIndex = 1
    task.segmentGoal = (2., 0., .3)
    task.segmentYawGoal = math.pi
    task.inertialTurnHold = (1., .1, .3)
    task.inertialTurnYaw = 2.4

    position, velocity, _ = task.holdSetpoint(12.)
    assert position == (1., .1, .3)
    assert velocity == (0., 0., 0.)
    assert task.yawSetpoint == 2.4

    task.resumeInertialHold(13., 2.4)
    assert task.stageIndex == 1
    assert task.segmentGoal == (2., 0., .3)
    assert task.segmentYawGoal == 2.4
    assert task.holdSetpoint(13.)[0] == position
    assert task.holdSetpoint(13. + task.segmentDuration)[0] == pytest.approx(task.segmentGoal)


def test_missing_return_tag_uses_recent_location_as_search_hint_and_stays_airborne():
    task = makeTask("tag_return_turn")
    task.airborneTagSearchHeight = .52
    task.airborneRouteGroundZ = task.groundZ = 0.
    task.takeoffOrigin = task.segmentGoal = (0., 0., 0.)
    task.state = State.LANDING
    task.phase = "TAG_ACQUIRE"
    task.stageMotionSince = 1.
    task.landingSetpoint = [0., 0., .30]
    task.lastLandingTick = 2.19
    fix = LandingFix(2., (.16, .05, 0.), .3)
    aircraft = (.04, .03, .3)
    task.rememberTagSearch(2., fix, aircraft)
    assert task.lastTagSearch[:3] == (2., fix.target, aircraft)

    observation = Observation(armed=True, landed=2, position=(0., 0., .3), velocity=(0.,)*3)
    for now in np.arange(2.22, 5., .03):
        assert task.landingActions(float(now), observation, acquiring=True) == ["hold_setpoint"]
    assert task.phase == "TAG_ACQUIRE"
    assert task.landingSetpoint[:2] == pytest.approx(fix.target[:2])
    assert task.landingSetpoint[2] == pytest.approx(.52)


def test_slow_simulation_counts_consecutive_tag_frames_by_capture_time():
    task = makeTask("tag_return_turn")
    task.useForwardDepth = False
    task.state = State.EXECUTING
    task.takeoffOrigin = (0., 0., 0.)
    task.groundZ = 0.
    task.initialYaw = task.currentYaw = task.yawSetpoint = 0.
    task.hold = (0., 0., .4)
    simTime = [0.]
    task.motionClock = lambda: simTime[0]
    task.beginStage(0.)
    observation = Observation(armed=True, landed=2, position=task.hold, velocity=(0.,)*3, pose_age=0.)
    for index in range(1, 5):
        simTime[0] = index * .07
        task.fix = LandingFix(float(index), task.takeoffOrigin, .4)
        task.tagCaptureStamp = simTime[0]
        task._executingActions(float(index), observation)
    assert task.tagSamples == 4
    assert task.tagCaptured
    assert task.phase == "MOVE"


@pytest.mark.parametrize("legacy", [
    {"name": "front_standoff_hold"},
    {"ram_speed_m_s": 0},
])
def test_reject_retired_task(tmp_path, legacy):
    task = loadTask(TASKS / "tag_takeoff_land.yaml")
    path = tmp_path / "legacy.yaml"
    path.write_text(yaml.safe_dump({**task, **legacy}))
    with pytest.raises(ValueError, match="retired_flight_task"):
        loadTask(path)
