from pathlib import Path
import math

import pytest
import yaml

from boom_birds_bringup.attitude_lifecycle import AttitudeMissionConfig
from boom_birds_bringup.lifecycle import Observation, State
from boom_birds_bringup.standoff_flight import CARROT_M, FrontFix, StandoffFlightTask
from boom_birds_bringup.tag_flight_task import loadTask, validateTaskConfig
from boom_birds_bringup.task_depth_guard import ObstacleConfig, ObstacleReport
from boom_birds_control.runtime_config import DEFAULTS


CONFIG = Path(__file__).resolve().parents[1] / "config/flight_tasks/front_standoff_hold.yaml"
PLATE_DOWN_M = .4


def makeTask(**updates):
    task = loadTask(CONFIG)
    task.update(plate_down_m=PLATE_DOWN_M, max_radius_m=6., impact_radius_m=.15,
                ram_timeout_s=6., ram_speed_m_s=3., max_speed_m_s=3., max_accel_m_s2=2.)
    task.update(updates)
    fsm = StandoffFlightTask(DEFAULTS, AttitudeMissionConfig(), task, velocityMode=True)
    fsm.start("test", (0., 0., 0.), 0.)
    fsm.takeoffOrigin = (2., -3., .4)
    fsm.groundZ = .4
    fsm.initialYaw = fsm.yawSetpoint = fsm.currentYaw = 0.
    fsm.hold = (2., -3., 1.2)
    fsm.flightStarted = 0.
    fsm.state = State.EXECUTING
    fsm.beginStage(2.)
    fsm.frontReady = True
    return fsm


def step(task, now, fix=None, *, position=None, obstacle="CLEAR", velocity=(0.,)*3):
    task.frontFix = fix
    task.obstacle = ObstacleReport(now, obstacle, "test")
    observation = Observation(position=position or task.segmentGoal, pose_age=0., velocity=velocity)
    return task._executingActions(now, observation)


def fixAt(now, point=(4.2, -3., .8)):
    return FrontFix(int(now*1e9), now, point)


def test_ram_stage_aims_at_plate_centre_in_three_dimensions():
    task = makeTask()
    assert task.phase == "RAM_TRANSIT"
    assert task.plateXY == pytest.approx((4.2, -3.))
    # 悬停高度 = groundZ + height_m = 1.2 m；板心在其下 0.4 m。
    assert task.plateXYZ == pytest.approx((4.2, -3., .8))
    delta = (2.2, 0., -.4)
    scale = math.hypot(*delta)
    assert task.ramDirection == pytest.approx(tuple(v/scale for v in delta))
    assert task.ramTarget == pytest.approx(task.plateXYZ)
    assert task.ramGoal is None


def test_first_observation_commits_visual_guidance_at_ram_speed():
    task = makeTask()
    step(task, 2.1, fixAt(2.1, (4.0, -3., .85)), position=(2.4, -3., 1.15))
    assert task.ramCommitted and task.phase == "RAM_COMMIT"
    hold, velocity, acceleration = task.holdSetpoint(2.1)
    assert math.hypot(*velocity) == pytest.approx(3.)
    assert acceleration == (0.,)*3
    assert math.dist(hold, (2.4, -3., 1.15)) == pytest.approx(CARROT_M)
    # 视觉目标取代标称板心，方向随观测更新。
    assert task.ramTarget == pytest.approx((4.0, -3., .85))
    assert task.ramRange == pytest.approx(math.dist((4.0, -3., .85), (2.4, -3., 1.15)))


def test_observation_loss_keeps_last_direction_and_speed():
    task = makeTask()
    step(task, 2.1, fixAt(2.1), position=(2.4, -3., 1.15))
    direction = task.ramDirection
    step(task, 2.2, None, position=(2.8, -3., 1.08))
    assert task.ramDirection == pytest.approx(direction)
    assert task.frontSamples == 0
    hold, velocity, acceleration = task.holdSetpoint(2.2)
    assert math.hypot(*velocity) == pytest.approx(3.)
    assert acceleration == (0.,)*3
    assert task.phase == "RAM_COMMIT"


def test_impact_stops_setpoints_without_requesting_land():
    task = makeTask()
    actions = step(task, 2.2, fixAt(2.2), position=(4.16, -3., .81))
    assert task.ramImpacted and task.state == State.COMPLETE
    assert task.reason == "ram_impact"
    assert actions == []
    # COMPLETE 之后主循环不再产生动作，等于停止下发 setpoint。
    assert task.tick(2.3, Observation(position=(4.16, -3., .81), pose_age=0.)) == []


def test_ram_timeout_latches_instead_of_coasting_forever():
    task = makeTask()
    step(task, 2.1, fixAt(2.1), position=(2.4, -3., 1.15))
    step(task, 8.2, None, position=(3.0, -3., 1.05))
    assert task.state == State.FAULT_LATCHED and task.reason == "ram_timeout"


def test_transit_timeout_latches_when_plate_is_never_seen():
    task = makeTask()
    step(task, 13., None, position=(3.0, -3., 1.05))
    assert task.state == State.FAULT_LATCHED and task.reason == "ram_transit_timeout"


def test_ram_phase_ignores_forward_corridor_brake():
    task = makeTask()
    actions = step(task, 2.1, fixAt(2.1), position=(2.4, -3., 1.15), obstacle="BLOCKED")
    assert actions == ["hold_setpoint"]
    assert task.phase == "RAM_COMMIT" and not task.avoidance.active
    assert math.hypot(*task.holdSetpoint(2.1)[1]) == pytest.approx(3.)


def test_turn_stage_keeps_forward_corridor_brake():
    task = loadTask(CONFIG)
    task.update(plate_xy_m=[2.2, 0.], plate_down_m=PLATE_DOWN_M, max_radius_m=6.,
                ram_speed_m_s=3., max_speed_m_s=3., max_accel_m_s2=2.,
                steps=[{"action": "turn", "yaw_deg": 90.}, {"action": "land"}])
    fsm = StandoffFlightTask(DEFAULTS, AttitudeMissionConfig(), task, velocityMode=True)
    fsm.start("test", (0., 0., 0.), 0.)
    fsm.takeoffOrigin = (2., -3., .4)
    fsm.groundZ = .4
    fsm.initialYaw = fsm.yawSetpoint = fsm.currentYaw = 0.
    fsm.hold = (2., -3., 1.2)
    fsm.flightStarted = 0.
    fsm.state = State.EXECUTING
    fsm.beginStage(2.)
    assert fsm.phase == "TURN"
    step(fsm, 2.1, None, obstacle="UNKNOWN", position=(2., -3., 1.2))
    assert fsm.phase == "OBSTACLE_BRAKE"
    assert fsm.avoidance.active and fsm.avoidance.intent != "DETOUR"


def test_config_rejects_unsafe_ram_parameters(tmp_path):
    task = loadTask(CONFIG)
    with pytest.raises(ValueError, match="standoff_requires_dry_run"):
        validateTaskConfig(DEFAULTS, {}, task, {}, {}, ObstacleConfig(), False,
                           controlMode="px4_velocity", handover=False, dryRun=False, testOnly=False)
    for bad in (dict(ram_speed_m_s=6.), dict(plate_down_m=.1), dict(impact_radius_m=.6)):
        raw = yaml.safe_load(CONFIG.read_text())
        raw.update(bad)
        path = tmp_path / "task.yaml"
        path.write_text(yaml.safe_dump(raw))
        with pytest.raises(ValueError, match="ram_geometry_or_limits"):
            loadTask(path)
    raw = yaml.safe_load(CONFIG.read_text())
    raw.pop("ram_timeout_s")
    path = tmp_path / "task.yaml"
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match="ram_geometry_or_limits"):
        loadTask(path)


def test_simulated_task_turns_then_rams_the_plate(tmp_path):
    raw = yaml.safe_load(CONFIG.read_text())
    raw.update(plate_xy_m=[-8.19, -6.73], plate_down_m=1.0749, ram_speed_m_s=3.,
               max_speed_m_s=3., max_accel_m_s2=2., impact_radius_m=.15, ram_timeout_s=6.,
               max_radius_m=11.5,
               steps=[{"action": "turn", "yaw_deg": -140.6}, {"action": "land"}])
    path = tmp_path / "task4.yaml"
    path.write_text(yaml.safe_dump(raw))
    task = loadTask(path)
    assert [item["action"] for item in task["steps"]] == ["turn", "waypoint", "land"]
    profilePath = CONFIG.parents[2].parent/"boom_birds_control/config/velocity_hardware.yaml"
    profile = yaml.safe_load(profilePath.read_text())
    with pytest.raises(ValueError, match="standoff_requires_dry_run"):
        validateTaskConfig(DEFAULTS, profile, task, {}, {}, ObstacleConfig(), False,
                           controlMode="px4_velocity", handover=False, dryRun=True, testOnly=False)
    # 与 run_task1_gazebo.py 的 Task 4 覆盖层一致：撞击速度需要更高的控制器上限。
    profile["controller"].update(max_velocity=4., max_command_velocity=3., max_acceleration=2.4)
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
    assert fsm.phase == "RAM_TRANSIT"
    c, s = math.cos(.4), math.sin(.4)
    forward, left = -8.19, -6.73
    expected = (1.+forward*c-left*s, 2.+forward*s+left*c)
    assert fsm.plateXYZ[:2] == pytest.approx(expected)
    assert fsm.plateXYZ[2] == pytest.approx(.8-1.0749)
    assert math.dist(fsm.takeoffOrigin[:2], fsm.segmentGoal[:2]) == pytest.approx(math.hypot(forward, left))
