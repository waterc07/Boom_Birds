# ******************************************************************************
# @file           : test_tag_flight_node.py
# @brief          : 验证 Tag 任务 ROS 节点的启动、交接、输入检查和设定点发布。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

from dataclasses import asdict
import json
import math
from pathlib import Path
import time
from unittest.mock import patch
import pytest
import rclpy
from rclpy.context import Context
from rclpy.parameter import Parameter
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.utilities import perform_substitutions
from boom_birds_bringup.lifecycle import State
from boom_birds_bringup.tag_flight_node import TagFlightNode
from boom_birds_bringup import tag_task_launch
from boom_birds_interfaces.msg import ExecutionStatus, ControlCommand
from boom_birds_interfaces.srv import Mission

ROOT = Path(__file__).resolve().parents[1]
TAG = ROOT.parent/"boom_birds_sim/config/platform_landing_test.yaml"
ATTITUDE = ROOT.parent/"boom_birds_control/config/attitude_hardware.yaml"


@pytest.fixture
def taskNode():
    context = Context()
    rclpy.init(context=context)
    node = TagFlightNode(context=context, parameter_overrides=[
        Parameter("control_mode", value="companion_attitude"),
        Parameter("attitude_config_file", value=str(ATTITUDE)),
        Parameter("flight_task_file", value=str(ROOT/"config/flight_tasks/tag_return_turn.yaml")),
        Parameter("tag_config_file", value=str(TAG)),
        Parameter("tag_test_only", value=True),
        Parameter("feature_tracking_enabled",value=False),
        Parameter("require_landing_inputs",value=False),
        Parameter("obstacle_config_file",value=str(ROOT/"config/tag_obstacle_guard.yaml"))])
    from boom_birds_bringup.task_depth_guard import ObstacleReport
    node.depthBridge.evaluate = lambda: ObstacleReport(time.monotonic(),"CLEAR","TEST_ONLY")
    try:
        yield node
    finally:
        node.destroy_node()
        context.shutdown()


def setAirborne(node):
    now = time.monotonic()
    f = node.fsm
    f.currentYaw = 0.
    f.start("test",(0.,0.,0.),now-2.)
    f.initialYaw = f.yawSetpoint = 0.
    f.takeoffOrigin = (0.,0.,0.)
    f.groundZ = 0.
    f.hold = (0.,0.,.6)
    f.flightStarted = now-2.
    f.armRequested = f.armed_seen = True
    f.transition(State.EXECUTING,now)
    f.beginStage(now-1.)
    node.ingress.session = f.session
    msg = ExecutionStatus(session_id=f.session, connected=True, armed=True,
        landed_known=True, landed_state=2, sending=True, sensors_ready=True,
        alignment_valid=True, control_mode="companion_attitude", control_pose_known=True,
        control_pose_age_s=0., control_yaw_world_rad=0., mode_detail="offboard")
    msg.control_position_world.z = .6
    msg.header.stamp = node.get_clock().now().to_msg()
    node._controlStatus(msg)
    return now


def test_airborne_start_preserves_alignment_from_first_new_session_status(taskNode):
    from concurrent.futures import Future
    from boom_birds_interfaces.srv import VehicleAction

    node = taskNode
    node.fsm.airborneLanding = True
    node.pendingGoal = (0., 0., 0.)
    node.startFuture = Future()
    status = ExecutionStatus(session_id="new", connected=True, armed=True,
        landed_known=True, landed_state=2, sensors_ready=True, alignment_valid=True,
        control_mode="companion_attitude", control_pose_known=True, control_pose_age_s=0.,
        control_yaw_world_rad=0., mode_detail="posctl")
    status.header.stamp = node.get_clock().now().to_msg()
    node._controlStatus(status)
    node.startFuture.set_result(VehicleAction.Response(accepted=True, session_id="new"))

    node._tick()

    assert node.fsm.state == State.PRECHECK
    assert node.alignmentDataValid


def test_tick_streams_hold_without_planner_or_map(taskNode):
    node = taskNode
    setAirborne(node)
    with patch.object(node, "_request") as planner, patch.object(node, "_publishCommand") as publish:
        node._tick()
    assert not planner.called
    assert publish.called
    command = publish.call_args[0][0]
    assert command.command_type == ControlCommand.HOLD
    assert command.position.z == .6
    assert node.fsm.state == State.EXECUTING


def test_hold_uses_interpolated_task_yaw(taskNode):
    node = taskNode
    now = setAirborne(node)
    node.fsm.beginStage(now-10.)
    node.fsm.beginStage(now-5.)
    with patch.object(node, "_publishCommand") as publish:
        node._hold()
    command = publish.call_args[0][0]
    assert 0. < command.yaw < math.pi
    assert command.position.x == pytest.approx(1.)


def test_landing_flag_does_not_leak_into_cruise(taskNode):
    node = taskNode
    now = setAirborne(node)
    with patch.object(node, "_publishCommand") as publish:
        node._hold()
    assert not publish.call_args[0][0].landing
    node.fsm.state = State.LANDING
    node.fsm.landingSetpoint = [0.,0.,.4]
    with patch.object(node, "_publishCommand") as publish:
        node._hold()
    assert publish.call_args[0][0].landing


def test_duplicate_start_does_not_erase_flying_observations(taskNode):
    node = taskNode
    setAirborne(node)
    sentinel = object()
    node.tracker.pending = sentinel
    response = node._mission(Mission.Request(action=Mission.Request.START), Mission.Response())
    assert not response.accepted
    assert node.tracker.pending is sentinel


def test_invalid_tag_json_replaces_previous_sample(taskNode):
    taskNode.tracker.pending = object()
    from std_msgs.msg import String
    taskNode.onTag(String(data='{"valid":"true","stamp":"nan"}'))
    assert taskNode.tracker.pending is None


def test_task_three_launch_has_depth_without_ego_or_platform_velocity(tmp_path,monkeypatch):
    from test_hardware_profile import bundle
    args = bundle(tmp_path)
    context = LaunchContext()
    context.launch_configurations.update(args)
    context.launch_configurations.update(flight_task_file=str(ROOT/"config/flight_tasks/tag_forward_land.yaml"),
        tag_config_file=str(TAG),obstacle_config_file=str(ROOT/"config/tag_obstacle_guard.yaml"), tag_test_only="true", dry_run="true", allow_arming="false",
        allow_non_loopback="true", allow_hardware_actions="false", hardware_validation_note="",
        downward_image_topic="/test/downward", downward_input="external",range_input="mavros",
        downward_camera_config_file="",downward_native_config_file="",
        downward_media_device="",downward_sensor_entity="",downward_raw10_native_library="",range_sensor_id="-1",range_target_system="1",range_target_component="1",downward_frame_id="downward_optical",camera_device="/dev/test", capture_width="1280",
        capture_height="480", capture_fps="60", start="false", start_sensing="true",
        handover="true", tag_compute_profile="configured", feature_tracking_diagnostics="false",
        platform_status_timeout_s="0.5", compute_log_directory="",
        platform_trace_directory="")
    executable = lambda node: (node.node_executable if isinstance(node.node_executable, str)
                               else perform_substitutions(context,node.node_executable))
    nodes = [action for action in tag_task_launch.taskNodes(context) if isinstance(action,Node)]
    # 交接入口由任务自有的 compute_supervisor 持有 VIO/适配器子进程，不再直接
    # 作为 launch Node 启动 ov_msckf/pose_adapter。
    assert {executable(node) for node in nodes} == {
        "px4_interface_node","tag_flight_task","platform_observation_node",
        "mavros_range_node","mavros_imu_node","shared_stereo_depth","compute_supervisor"}
    context.launch_configurations["handover"] = "false"
    nodes = [action for action in tag_task_launch.taskNodes(context) if isinstance(action,Node)]
    assert {executable(node) for node in nodes} == {
        "px4_interface_node","tag_flight_task","platform_observation_node",
        "mavros_range_node","mavros_imu_node","shared_stereo_depth",
        "run_subscribe_msckf","pose_adapter"}
    context.launch_configurations["tag_compute_profile"] = "basic"
    nodes = [a for a in tag_task_launch.taskNodes(context) if isinstance(a, Node)]
    assert {"run_subscribe_msckf", "pose_adapter"} <= {executable(a) for a in nodes}
    vioPath = Path(args["vio_config_file"])
    original = vioPath.read_text()
    vioPath.write_text(original+"\nuse_klt: false\n")
    with pytest.raises(ValueError, match="tag_basic_requires_stereo_klt"):
        tag_task_launch.taskNodes(context)
    vioPath.write_text(original)
    context.launch_configurations["tag_compute_profile"] = "configured"
    context.launch_configurations["start_sensing"] = "false"
    assert len([a for a in tag_task_launch.taskNodes(context) if isinstance(a,Node)]) == 4
    # 交接必须持有自有 VIO 进程，且真实控制入口在速度确认适配器核验前拒绝。
    context.launch_configurations["handover"] = "true"
    with pytest.raises(ValueError, match="tag_handover_requires_owned_vio_processes"):
        tag_task_launch.taskNodes(context)
    context.launch_configurations["start_sensing"] = "true"
    context.launch_configurations["dry_run"] = "false"
    with pytest.raises(ValueError, match="tag_test_only_requires_dry_run"):
        tag_task_launch.taskNodes(context)
    context.launch_configurations["tag_test_only"] = "false"
    with pytest.raises(ValueError, match="tag_handover_requires_dry_run_until_hardware_verified"):
        tag_task_launch.taskNodes(context)



def test_reprocessing_same_tag_keeps_original_monotonic_sample_time():
    from boom_birds_bringup.tag_flight_task import LandingFix
    from types import SimpleNamespace
    clock=SimpleNamespace(tagClockStamp=None,tagMonoStamp=None,rosNow=lambda:100.)
    fix=LandingFix(99.95,(0.,0.,0.),.5)
    first=TagFlightNode.monotonicFix(clock,fix,10.)
    clock.rosNow=lambda:100.019
    second=TagFlightNode.monotonicFix(clock,fix,10.02)
    assert first.stamp==second.stamp
    assert second.stamp==pytest.approx(9.95)


@pytest.mark.parametrize("failure",["publishers","old_image","old_range","old_feature"])
def test_live_ingress_gate_rejects_missing_or_stale_sources(taskNode,failure):
    from types import SimpleNamespace as NS
    node=taskNode;node.requireLandingInputs=True;node.useFeatureTracking=True
    now=time.monotonic();ros=node.rosNow()
    node.inputGraphAt=now;node.inputPublishersReady=failure!="publishers"
    node.tracker.pending=NS(stamp=ros-(.3 if failure=="old_image" else .01))
    node.featureFix.pending=NS(stamp=ros-(.3 if failure=="old_feature" else .01))
    node.tracker.ranges.append((ros-(.3 if failure=="old_range" else .01),.6,.04,5.,"range_sensor"))
    assert not node.landingInputs(now)
    response=node._mission(Mission.Request(action=Mission.Request.START),Mission.Response())
    assert not response.accepted and not node.fsm.armRequested


def test_input_heartbeat_allows_no_tag_on_ground_but_requires_fresh_measurements(taskNode):
    from types import SimpleNamespace as NS
    node=taskNode;node.requireLandingInputs=True;node.useFeatureTracking=True
    now=time.monotonic();ros=node.rosNow()
    node.inputGraphAt=now;node.inputPublishersReady=True
    node.lastDownwardImageStamp=ros-.01
    node.tracker.pending=NS(stamp=ros-.01,valid=False)
    node.featureFix.pending=NS(stamp=ros-.01,valid=False)
    node.tracker.ranges.append((ros-.01,.05,.04,5.,"range_sensor"))
    assert node.landingInputs(now)


@pytest.mark.parametrize("handover",[False,True])
def test_feature_diagnostics_do_not_gate_full_tag_handover(taskNode,monkeypatch,handover):
    from types import SimpleNamespace as NS
    node=taskNode;node.requireLandingInputs=True;node.useFeatureTracking=True;node.handover=handover
    now=time.monotonic();ros=node.rosNow()
    node.inputGraphAt=-math.inf
    monkeypatch.setattr(node,"count_publishers",lambda t:0 if t.endswith("feature_observation") else 1)
    node.lastDownwardImageStamp=ros-.01
    node.tracker.pending=NS(stamp=ros-.01)
    node.featureFix.pending=None
    node.tracker.ranges.append((ros-.01,.6,.04,5.,"range_sensor"))
    assert node.landingInputs(now) is handover
    # 完整解码和测距的时效仍是交接必需条件。
    node.lastDownwardImageStamp=ros-1.
    node.tracker.pending=NS(stamp=ros-1.)
    assert not node.landingInputs(now)


def test_balanced_profile_keeps_geometry_and_configured_profile_unmodified():
    chosen=tag_task_launch.tagComputeProfile("balanced")
    assert "max_cameras" not in chosen["vio"] and "use_stereo" not in chosen["vio"]
    assert chosen["vio"]["multi_threading_subs"] is False
    assert max(chosen["stereo"]["rate_hz"],chosen["downward"]["publish_rate_hz"])==10.
    assert chosen["depth"]["max_processing_rate_hz"]==8.
    assert all(not x for x in tag_task_launch.tagComputeProfile("configured").values())
    with pytest.raises(ValueError,match="tag_compute_profile"):
        tag_task_launch.tagComputeProfile("unknown")


@pytest.mark.parametrize("task", ["tag_takeoff_land", "tag_return_turn", "tag_forward_land"])
@pytest.mark.parametrize("fastStart", ["false", "true"])
def test_basic_launch_keeps_web_vio_parameters(task, fastStart, tmp_path, monkeypatch):
    from test_hardware_profile import bundle
    context = LaunchContext()
    for action in tag_task_launch.taskLaunch(task).entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    args = bundle(tmp_path)
    args.update(attitude_config_file=str(ATTITUDE.with_name("velocity_hardware.yaml")),
                tag_config_file=str(TAG), tag_test_only="true", fast_start=fastStart)
    context.launch_configurations.update(args)
    parameters = {}

    class CaptureNode(Node):
        def __init__(self, **kwargs):
            parameters[kwargs["executable"]] = kwargs.get("parameters")
            super().__init__(**kwargs)

    monkeypatch.setattr(tag_task_launch, "Node", CaptureNode)
    tag_task_launch.taskNodes(context)
    vio = parameters["run_subscribe_msckf"][0]
    assert vio["multi_threading_subs"] is True and vio["multi_threading_pubs"] is False
    assert vio["graceful_shutdown"] is True
    assert vio["init_window_time"] == 6.0 and vio["track_frequency"] == 0.0
    assert parameters["shared_stereo_depth"][-1]["rate_hz"] == 20.0


def test_basic_profile_enables_geometry_without_changing_balanced():
    basic = tag_task_launch.tagComputeProfile("basic")
    assert basic["vio"]["stereo_geometry_check"] is True
    assert basic["vio"]["max_slam"] == 20
    assert basic["vio"]["try_zupt"] is False
    assert basic["vio"]["init_wait_for_motion"] is False
    assert basic["vio"]["init_window_time"] == 6.0
    assert basic["downward"]["publish_rate_hz"] == 20.
    assert basic["stereo"]["rate_hz"] == 20.
    assert basic["vio"]["multi_threading_subs"] is True
    assert basic["vio"]["visual_update_timeout_s"] == 0.5
    assert basic["vio"]["num_pts"] == 80
    assert basic["vio"]["max_clones"] == 4
    assert basic["vio"]["max_msckf_in_update"] == 10
    assert basic["depth"]["max_processing_rate_hz"] == 6.
    assert tag_task_launch.tagComputeProfile("balanced")["downward"]["publish_rate_hz"] == 10.
    assert "init_wait_for_motion" not in tag_task_launch.tagComputeProfile("balanced")["vio"]
    assert "stereo_geometry_check" not in tag_task_launch.tagComputeProfile("balanced")["vio"]
    # 三个入口共用 taskLaunch；保留显式交接参数供旧诊断使用。
    defaults = {item.name: "".join(part.text for part in item.default_value)
                for item in tag_task_launch.taskLaunch("tag_takeoff_land").entities
                if hasattr(item, "default_value")}
    assert defaults["handover"] == "false"
    assert defaults["tag_compute_profile"] == "basic"
    assert defaults["dry_run"] == "true" and defaults["start"] == "false"


def test_trial_ground_can_have_no_tag_or_range_but_air_still_requires_range(taskNode):
    from types import SimpleNamespace
    import numpy as np
    node=taskNode
    node.flightTrial=True;node.requireLandingInputs=True;node.useFeatureTracking=False
    node.count_publishers=lambda topic:1
    node.lastDownwardImageStamp=node.rosNow()
    node.tracker.pending=SimpleNamespace(stamp=node.rosNow(),valid=False)
    node.tracker.ranges.clear()
    assert node.landingInputs(time.monotonic())
    setAirborne(node)
    node.fsm.state=State.TAKEOFF
    node.fsm.groundZ=np.float64(0.)
    node.lastDownwardImageStamp=node.rosNow()
    node.tracker.pending=SimpleNamespace(stamp=node.rosNow(),valid=False)
    node.control.control_position_world.z=.2
    assert node.landingInputs(time.monotonic())
    assert node.inputDetail["range_optional_near_ground"] is True
    node.control.control_position_world.z=.6
    assert not node.landingInputs(time.monotonic())
    assert node.inputDetail["range_optional_near_ground"] is False
    node.tracker.ranges.append((node.rosNow(),.6))
    assert node.landingInputs(time.monotonic())
    node.lastDownwardImageStamp-=1.
    node.tracker.pending.stamp-=1.
    node.control.control_position_world.z=.2
    assert not node.landingInputs(time.monotonic())


def test_gazebo_transit_can_lose_range_but_landing_still_requires_it(taskNode):
    node = taskNode
    node.requireLandingInputs = True
    node.useFeatureTracking = False
    node.count_publishers = lambda topic: 1
    node.tracker.ranges.clear()
    node.fsm.state = State.EXECUTING
    node.fsm.phase = "TURN"
    node.lastDownwardImageStamp = node.rosNow()
    assert not node.landingInputs(time.monotonic())

    node.rangeOptionalInTransit = True
    for phase in ("MOVE", "TURN", "RETURN_LANDING"):
        node.fsm.phase = phase
        assert node.landingInputs(time.monotonic())
        assert node.inputDetail["range_optional_in_transit"]
    node.fsm.state = State.LANDING
    node.fsm.phase = "TAG_ACQUIRE"
    assert node.landingInputs(time.monotonic())
    node.fsm.phase = "TAG_DESCEND"
    assert not node.landingInputs(time.monotonic())
    node.tracker.ranges.append((node.rosNow(), .4))
    assert node.landingInputs(time.monotonic())

    node.fsm.phase = "TURN"
    node.lastDownwardImageStamp = None
    assert not node.landingInputs(time.monotonic())


def test_image_link_uses_actual_image_stamp_not_detection_completion(taskNode):
    from sensor_msgs.msg import Image
    from types import SimpleNamespace
    node=taskNode;node.requireLandingInputs=True;node.useFeatureTracking=False
    node.flightTrial=True;node.count_publishers=lambda topic:1
    width,height=node.tracker.profile["camera"]["image_size"]
    msg=Image(height=height,width=width,step=width,encoding="mono8",data=bytes(width*height))
    msg.header.stamp=node.get_clock().now().to_msg()
    node.onDownwardImage(msg)
    node.tracker.pending=SimpleNamespace(stamp=node.rosNow()-1.,valid=False)
    assert node.landingInputs(time.monotonic())
    assert node.tracker.evaluate(node.rosNow()) is None
    node.lastDownwardImageStamp-=1.
    node.tracker.pending.stamp=node.rosNow()
    assert not node.landingInputs(time.monotonic())
    msg.data=[];node.onDownwardImage(msg)
    assert node.lastDownwardImageStamp is None


def test_task_diagnostics_limit_repetition_but_publish_input_gate_changes_immediately(taskNode):
    from types import SimpleNamespace
    node=taskNode;messages=[]
    node.pubTask=SimpleNamespace(publish=messages.append)
    node._taskDiagnosticThrottle.period=60.
    node.landingInputs=lambda now:False
    node._tick();node._tick()
    assert len(messages)==1
    node.landingInputs=lambda now:True
    node._tick()
    assert len(messages)==2
    import json
    assert json.loads(messages[-1].data)['landing_inputs_ready'] is True


def test_trial_camera_heartbeat_is_independent_of_landing_observation_freshness(taskNode):
    from types import SimpleNamespace as NS
    node=taskNode;node.flightTrial=True;node.requireLandingInputs=True;node.useFeatureTracking=False
    node.count_publishers=lambda topic:1
    node.lastDownwardImageStamp=node.rosNow()-.4
    node.tracker.pending=NS(stamp=node.rosNow()-.4,valid=False)
    assert node.landingInputs(time.monotonic())
    assert node.inputDetail["image_heartbeat_timeout_s"]==1.
    assert node.tracker.evaluate(node.rosNow()) is None
    node.flightTrial=False
    assert not node.landingInputs(time.monotonic())
    node.flightTrial=True;node.lastDownwardImageStamp=node.rosNow()-1.1
    assert not node.landingInputs(time.monotonic())


@pytest.mark.parametrize("clockReset", [False, True])
def test_airborne_reference_epoch_rebuilds_tag_pair_with_new_samples(taskNode, clockReset):
    from boom_birds_control.runtime_config import DEFAULTS
    from rclpy.time import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Range
    from std_msgs.msg import String
    from test_tag_flight_task import trackerInput
    from dataclasses import replace

    node = taskNode
    node.fsm.airborneLanding = True
    now = 100.
    node.rosNow = lambda: now
    node.tracker, tag = trackerInput(now)
    node.featureFix.pending = object()
    node.fsm.fix = node.tracker.evaluate(now)

    def stamp(value):
        return Time(nanoseconds=round(value*1e9)).to_msg()

    before = ExecutionStatus()
    before.header.stamp = stamp(now)
    node._controlStatus(before)
    now += -1. if clockReset else .1
    after = ExecutionStatus(restart_epoch=int(clockReset), frame_reset_epoch=int(not clockReset))
    after.header.stamp = stamp(now)
    node._controlStatus(after)
    assert node.control is after
    assert not node.tracker.poses and not node.tracker.ranges
    assert node.fsm.fix is node.tracker.pending is node.featureFix.pending is None
    node._controlStatus(before)
    assert node.control is after

    def inputs(sample):
        pose = Odometry()
        pose.header.stamp = stamp(sample)
        pose.header.frame_id = node.config.world_frame
        pose.child_frame_id = DEFAULTS.body_frame
        pose.pose.pose.position.x, pose.pose.pose.position.y, pose.pose.pose.position.z = (5., 6., .6)
        pose.pose.pose.orientation.w = 1.
        node.onPose(pose)
        ranging = Range(range=.58, min_range=.04, max_range=5.)
        ranging.header.stamp = stamp(sample)
        ranging.header.frame_id = "range_sensor"
        node.onRange(ranging)
        node.onTag(String(data=json.dumps(asdict(replace(tag, stamp=sample)))))

    inputs(100.)
    assert not node.tracker.poses and not node.tracker.ranges and node.tracker.pending is None
    now += .1
    inputs(now-.01)
    fix = node.tracker.evaluate(now)
    assert fix is not None, node.tracker.reason
    assert fix.target == pytest.approx((5.1, 6., 0.))


def test_airborne_tag_above_ceiling_publishes_false_readiness(taskNode):
    from unittest.mock import Mock
    import numpy as np
    from boom_birds_bringup.lifecycle_node import LifecycleNode
    from boom_birds_bringup.tag_flight_task import LandingFix

    node = taskNode
    setAirborne(node)
    node.fsm.airborneLanding = True
    fix = LandingFix(node.rosNow(), tuple(np.array([0., 0., -.6])), .8)
    node.tracker.evaluate = lambda _: fix
    node.pubTask = Mock()
    with patch.object(LifecycleNode, "_tick"):
        node._tick()
    report = json.loads(node.pubTask.publish.call_args.args[0].data)
    assert report["airborne_tag_ready"] is False
