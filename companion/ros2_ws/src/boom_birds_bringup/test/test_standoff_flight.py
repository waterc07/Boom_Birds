from pathlib import Path
import math

import pytest
import yaml

from boom_birds_bringup.attitude_lifecycle import AttitudeMissionConfig
from boom_birds_bringup.lifecycle import Observation, State
from boom_birds_bringup.standoff_flight import FrontFix, StandoffFlightTask
from boom_birds_bringup.tag_flight_task import loadTask, validateTaskConfig
from boom_birds_bringup.task_depth_guard import ObstacleConfig, ObstacleReport
from boom_birds_control.runtime_config import DEFAULTS


CONFIG = Path(__file__).resolve().parents[1] / "config/flight_tasks/front_standoff_hold.yaml"


def makeTask():
    task = StandoffFlightTask(DEFAULTS, AttitudeMissionConfig(), loadTask(CONFIG), velocityMode=True)
    task.start("test", (0., 0., 0.), 0.)
    task.takeoffOrigin = (2., -3., .4)
    task.groundZ = .4
    task.initialYaw = task.yawSetpoint = task.currentYaw = 0.
    task.hold = (2., -3., 1.2)
    task.flightStarted = 0.
    task.state = State.EXECUTING
    task.beginStage(2.)
    task.frontReady = True
    return task


def step(task, now, fix=None, *, position=None, obstacle="CLEAR", velocity=(0.,)*3):
    task.frontFix = fix
    task.obstacle = ObstacleReport(now, obstacle, "test")
    observation = Observation(position=position or task.segmentGoal, pose_age=0., velocity=velocity)
    return task._executingActions(now, observation)


def fixAt(now, x=4.2, y=-3.):
    return FrontFix(int(now*1e9), now, (x, y))


def test_standoff_requires_distinct_associated_samples_and_stable_hover():
    task = makeTask()
    assert task.segmentGoal == pytest.approx((3., -3., 1.2))
    step(task, 2.1, fixAt(2.1, x=3.))
    step(task, 2.2, fixAt(2.2))
    step(task, 2.3, fixAt(2.2))
    assert task.frontSamples == 1 and task.phase == "STANDOFF_TRANSIT"
    step(task, 2.4, fixAt(2.4))
    step(task, 2.5, fixAt(2.5))
    assert task.phase == "STANDOFF_ALIGN"
    for i in range(1, 91):
        now = 2.5+i*.1
        step(task, now, fixAt(now, x=4.25), velocity=(.10, 0., 0.))
        assert task.holdSetpoint(now)[0][0] <= task.segmentGoal[0] + 1e-10
    assert not task.hoverReached
    for i in range(1, 13):
        now = 11.5+i*.1
        step(task, now, fixAt(now))
    assert task.phase == "STANDOFF_HOVER" and task.hoverReached
    assert task.holdSetpoint(now)[1] == (0.,)*3


def test_standoff_loss_freezes_hold_and_prevents_resuming():
    task = makeTask()
    for now in (2.1, 2.2, 2.3):
        step(task, now, fixAt(now))
    assert task.phase == "STANDOFF_ALIGN"
    position = (2.1, -3., 1.2)
    step(task, 2.4, position=position)
    assert task.phase == "STANDOFF_HOLD"
    hold, velocity, acceleration = task.holdSetpoint(2.4)
    assert hold == pytest.approx(position)
    assert velocity == acceleration == (0.,)*3
    step(task, 2.5, fixAt(2.5), position=position)
    assert task.phase == "STANDOFF_HOLD" and not task.hoverReached


def test_standoff_missing_depth_invokes_existing_brake_without_detour():
    task = makeTask()
    step(task, 2.1, obstacle="UNKNOWN", position=(2.1, -3., 1.2))
    assert task.phase == "OBSTACLE_BRAKE"
    assert task.avoidance.active and task.avoidance.intent != "DETOUR"


def test_standoff_config_rejects_unsafe_clearance_and_live(tmp_path):
    task = loadTask(CONFIG)
    with pytest.raises(ValueError, match="standoff_requires_dry_run"):
        validateTaskConfig(DEFAULTS, {}, task, {}, {}, ObstacleConfig(), False,
                           controlMode="px4_velocity", handover=False, dryRun=False, testOnly=False)
    bad = yaml.safe_load(CONFIG.read_text())
    bad["standoff_m"] = .5
    path = tmp_path / "task.yaml"
    path.write_text(yaml.safe_dump(bad))
    with pytest.raises(ValueError, match="standoff_geometry_or_limits"):
        loadTask(path)


def test_simulated_standoff_keeps_spawn_yaw_until_turn_stage(tmp_path):
    raw = yaml.safe_load(CONFIG.read_text())
    raw.update(plate_xy_m=[-8.19, -6.73], standoff_m=2., max_radius_m=9.5, steps=[
        {"action": "turn", "yaw_deg": -140.6}, {"action": "land"}])
    path = tmp_path / "task4.yaml"
    path.write_text(yaml.safe_dump(raw))
    task = loadTask(path)
    assert [step["action"] for step in task["steps"]] == ["turn", "waypoint", "land"]
    profilePath = CONFIG.parents[2].parent/"boom_birds_control/config/velocity_hardware.yaml"
    profile = yaml.safe_load(profilePath.read_text())
    with pytest.raises(ValueError, match="standoff_requires_dry_run"):
        validateTaskConfig(DEFAULTS, profile, task, {}, {}, ObstacleConfig(), False,
                           controlMode="px4_velocity", handover=False, dryRun=True, testOnly=False)
    fsm = validateTaskConfig(DEFAULTS, profile, task, {}, {}, ObstacleConfig(), True,
                            controlMode="px4_velocity", handover=False, dryRun=False, testOnly=True,
                            simulation=True, airborneLanding=True, px4LocalFeedback=True)
    fsm.groundZ = 0.
    fsm.takeoffOrigin = (1., 2., 0.)
    fsm.initialYaw = fsm.yawSetpoint = .4
    fsm.hold = (1., 2., .8)
    fsm.beginStage(0.)
    assert fsm.phase == "TURN" and fsm.segmentGoal == fsm.takeoffOrigin[:2]+(.8,)
    assert fsm.plateXY is None
    fsm.yawSetpoint = fsm.segmentYawGoal
    fsm.beginStage(7.)
    assert fsm.phase == "STANDOFF_TRANSIT"
    assert math.dist(fsm.takeoffOrigin[:2], fsm.segmentGoal[:2]) == pytest.approx(math.hypot(-8.19, -6.73)-2.)
    assert math.dist(fsm.plateXY, fsm.segmentGoal[:2]) == pytest.approx(2.)
