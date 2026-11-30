# ******************************************************************************
# @file           : tag_task_launch.py
# @brief          : 按任务配置组装 VIO、Tag 观测和控制节点的启动入口。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

"""Launch the selected task with stereo VIO, Tag observation and one controller."""
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from boom_birds_control.runtime_config import DEFAULTS
from boom_birds_control.platform_model import validateProfile as validateTag
from .hardware_profile import validateProfile, readYaml
from .compute_profile import rawGeometry, openvinsParameters
from .tag_flight_task import loadTask, validateTaskConfig


def parameterValue(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, float)):
        return repr(value)
    return str(value)


def commandSpec(parameterList):
    return json.dumps([str(item) for item in parameterList])


def tagComputeProfile(name):
    if name == "configured":
        return dict(vio={},stereo={},depth={},downward={})
    if name not in ("balanced", "basic"):
        raise ValueError("tag_compute_profile")
    profile = dict(vio=dict(max_clones=4,num_pts=80,max_slam=20,max_msckf_in_update=10,
                         multi_threading_subs=False),
                stereo=dict(rate_hz=10.),depth=dict(max_processing_rate_hz=8.),
                downward=dict(publish_rate_hz=10.))
    if name == "basic":
        profile["stereo"]["rate_hz"] = 8.
        profile["depth"]["max_processing_rate_hz"] = 6.
        profile["downward"]["publish_rate_hz"] = 20.
        profile["vio"].update(stereo_geometry_check=True, try_zupt=False,
                              init_wait_for_motion=False, init_window_time=6.0)
    return profile


def taskNodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    def boolean(name):
        value = get(name).lower()
        if value not in ("true", "false"):
            raise ValueError(name+" must be true/false")
        return value == "true"
    dryRun, testOnly = boolean("dry_run"), boolean("tag_test_only")
    handover, startSensing = boolean("handover"), boolean("start_sensing")
    compute = tagComputeProfile(get("tag_compute_profile"))
    fastValue=LaunchConfiguration("fast_start",default="false").perform(context).lower()
    if fastValue not in ("true","false"):raise ValueError("fast_start_boolean")
    fastStart=fastValue=="true"
    localFeedback = LaunchConfiguration("px4_local_feedback", default="false").perform(context)
    if localFeedback not in ("true", "false"):
        raise ValueError("px4_local_feedback_boolean")
    localFeedback = localFeedback == "true"
    airborneLanding = LaunchConfiguration("airborne_landing", default="false").perform(context)
    if airborneLanding not in ("true", "false"):
        raise ValueError("airborne_landing_boolean")
    airborneLanding = airborneLanding == "true"
    if airborneLanding and (boolean("allow_arming") or boolean("start")):
        raise ValueError("airborne_landing_requires_local_feedback_and_explicit_start")
    if fastStart:
        if get("tag_compute_profile")!="basic":raise ValueError("fast_start_requires_basic")
        compute["vio"]["init_window_time"]=2.0
    depthRoi = LaunchConfiguration("depth_roi", default="false").perform(context).lower()
    if depthRoi not in ("true", "false"):
        raise ValueError("depth_roi must be true/false")
    depthRoi = depthRoi == "true"
    if depthRoi and (not dryRun or not startSensing):
        raise ValueError("depth_roi_candidate_requires_dry_run_and_owned_sensing")
    featureTracking = not handover or boolean("feature_tracking_diagnostics")
    if get("tag_compute_profile") in ("balanced", "basic") and not startSensing:
        raise ValueError("tag_compute_profile_requires_owned_sensing")
    if testOnly and not dryRun:
        raise ValueError("tag_test_only_requires_dry_run")
    if handover and not startSensing:
        raise ValueError("tag_handover_requires_owned_vio_processes")
    controlMode = LaunchConfiguration("control_mode", default="companion_attitude").perform(context)
    if fastStart and (controlMode!="px4_velocity" or handover):raise ValueError("fast_start_requires_velocity_basic")
    if controlMode not in ("companion_attitude", "px4_velocity"):
        raise ValueError("tag_control_mode")
    if controlMode == "px4_velocity":
        featureTracking = localFeedback
    if controlMode == "px4_velocity" and handover:
        raise ValueError("velocity_task_has_no_output_handover")
    args = {k: get(k) for k in ("fcu_url", "calibration_file", "extrinsics_file",
                                "vio_config_file", "attitude_config_file")}
    attitudeProfile = readYaml(args["attitude_config_file"])
    from boom_birds_control.flight_trial import flightTrialApproved
    flightTrial = controlMode == "px4_velocity" and flightTrialApproved(attitudeProfile)
    # 2026-11-10 松绑：硬件核验或试飞授权后允许真实 handover；否则仍需 dry-run。
    liveHandover = dryRun or attitudeProfile.get("hardware_verified") is True or flightTrial
    if handover and not liveHandover:
        raise ValueError("tag_handover_requires_dry_run_until_hardware_verified")
    validateProfile(**args, live=not dryRun, control_mode=controlMode)
    vio = readYaml(args["vio_config_file"])
    if vio.get("max_cameras") != 2 or vio.get("use_stereo") is not True:
        raise ValueError("tag_tasks_require_stereo_vio")
    downwardInput,rangeInput=get("downward_input"),get("range_input")
    if downwardInput not in ("external","v4l2") or rangeInput not in ("external","mavros"):
        raise ValueError("tag_sensor_input_mode")
    if downwardInput=="v4l2":
        device=get("downward_device")
        if not device or Path(device).resolve()==Path(get("camera_device")).resolve():
            raise ValueError("downward_requires_distinct_explicit_device")
    task = loadTask(get("flight_task_file"))
    standoff = task["name"] == "front_standoff_hold"
    weights = LaunchConfiguration("armor_weights_file", default="").perform(context)
    if standoff:
        if (not dryRun or boolean("allow_arming") or boolean("allow_hardware_actions")
                or not startSensing or depthRoi):
            raise ValueError("standoff_requires_owned_full_depth_and_dry_run")
        if Path(weights).suffix != ".pt" or not Path(weights).is_file():
            raise ValueError("standoff_armor_weights_file_required")
    tagProfile = readYaml(get("tag_config_file"))
    obstacleProfile = readYaml(get("obstacle_config_file"))
    from .task_depth_guard import loadObstacleConfig
    obstacleConfig = loadObstacleConfig(get("obstacle_config_file"),live=not dryRun)
    # 在创建任何采集/控制动作之前检查任务时间预算、控制限值与准入条件。
    validateTaskConfig(DEFAULTS, attitudeProfile, task, tagProfile, obstacleProfile, obstacleConfig,
                       flightTrial, controlMode=controlMode, handover=handover, dryRun=dryRun,
                       testOnly=testOnly, px4LocalFeedback=localFeedback, airborneLanding=airborneLanding,
                       airborneMessage="airborne_landing_requires_local_feedback_and_explicit_start")
    if localFeedback and (not startSensing or depthRoi):
        raise ValueError("px4_local_feedback_requires_task1_trial")
    if get("tag_compute_profile") == "basic" and vio.get("use_klt", True) is not True:
        raise ValueError("tag_basic_requires_stereo_klt")
    validateTag(tagProfile, test_only=testOnly)
    bringup = Path(get_package_share_directory("boom_birds_bringup"))
    sensing = Path(get_package_share_directory("boom_birds_sensing"))
    controller = Node(package="boom_birds_control", executable="px4_interface_node", output="screen",
        parameters=[{"control_mode": controlMode, "attitude_config_file": args["attitude_config_file"],
            "backend": "mavros", "fcu_url": args["fcu_url"], "require_session": True,
            "odom_topic":DEFAULTS.odom_body_topic, "external_vision":controlMode=="px4_velocity" and not localFeedback,
            "px4_local_feedback":localFeedback, "airborne_landing":airborneLanding,
            "dry_run": dryRun, "allow_arming": boolean("allow_arming"),
            "allow_non_loopback": boolean("allow_non_loopback"),
            "allow_hardware_actions": boolean("allow_hardware_actions"),
            "hardware_validation_note": get("hardware_validation_note"),
            "external_vision_feedback_startup":fastStart,
            "camera_health_topic": DEFAULTS.camera_info_topic if fastStart else DEFAULTS.stereo_left_topic,
            # 交接/平台速度引导只用下视板几何 + 测距 + PX4 反馈，不依赖 VIO 世界系。
            "platform_config_file": get("tag_config_file") if handover else "",
            "platform_test_only": True,
            "platform_trace_directory": get("platform_trace_directory")}])
    mission = Node(package="boom_birds_bringup", executable="tag_flight_task", output="screen",
        parameters=[{"control_mode": controlMode, "attitude_config_file": args["attitude_config_file"],
            "flight_task_file": get("flight_task_file"), "tag_config_file": get("tag_config_file"),
            "obstacle_config_file":get("obstacle_config_file"),
            "depth_roi": depthRoi, "depth_roi_speed_limit_m_s": 1.0,
            "tag_test_only": testOnly, "dry_run": dryRun, "start": boolean("start"),
            "feature_tracking_enabled":featureTracking,"require_landing_inputs":True,
            "px4_local_feedback":localFeedback, "airborne_landing":airborneLanding,
            "downward_image_topic":get("downward_image_topic"),
            "recovery_enabled": False,
            "platform_landing_enabled": handover, "handover_enabled": handover,
            "platform_status_timeout_s": float(get("platform_status_timeout_s"))}])
    detector = Node(package="boom_birds_sensing", executable="platform_observation_node", output="screen",
        parameters=[{"config_file": get("tag_config_file"), "test_only": testOnly,
                     "image_topic": get("downward_image_topic"),"image_frame_id":get("downward_frame_id"),"feature_tracking_enabled":featureTracking,
                     "max_processing_rate_hz":10. if get("tag_compute_profile")=="basic" else 0.}])
    result = [controller, mission, detector]
    if standoff:
        result.append(Node(package="boom_birds_sensing", executable="front_standoff_detector",
            output="screen", parameters=[{"weights_file": str(Path(weights).resolve())}]))
    if fastStart:
        result.append(Node(package="boom_birds_sensing",executable="mavros_observation_relay",output="screen"))
    if downwardInput=="v4l2":
        result.append(Node(package="boom_birds_sensing",executable="downward_source",output="screen",
            parameters=[{"device":get("downward_device"),"config_file":get("downward_camera_config_file") or get("tag_config_file"),
                "native_config_file":get("downward_native_config_file"),
                "raw10_native_library":get("downward_raw10_native_library"),
                "media_device":get("downward_media_device"),"sensor_entity":get("downward_sensor_entity"),
                "pixel_format":get("downward_pixel_format"),"capture_fps":int(get("downward_capture_fps")),
                "image_topic":get("downward_image_topic"),"frame_id":get("downward_frame_id"),
                "recover_ros_clock":airborneLanding,**compute["downward"]}]))
    if rangeInput=="mavros":
        result.append(Node(package="boom_birds_sensing",executable="mavros_range_node",output="screen",
            parameters=[{"raw_topic":"/boom_birds/mavros/control_observations/sensor_132" if fastStart else "/uas1/mavlink_source",
                         "sensor_id":int(get("range_sensor_id")),"target_system":int(get("range_target_system")),
                "target_component":int(get("range_target_component"))}]))
    if startSensing:
        result.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup/"launch/mavros.launch.py")),
            launch_arguments={"fcu_url": args["fcu_url"],
                "config_file": str(bringup/"config"/("mavros_velocity.yaml" if controlMode=="px4_velocity" else "mavros.yaml")),
                "timesync_rate_hz":"20.0" if fastStart else "10.0",
                "convergence_samples":"50" if fastStart else "500"}.items()))
    if startSensing and not localFeedback:
        geometry = rawGeometry(args["vio_config_file"], int(get("capture_width")), int(get("capture_height")))
        sourceParameters = {"mode": "v4l2", "device": get("camera_device"),
            "capture_width": int(get("capture_width")), "capture_height": int(get("capture_height")),
            "capture_fps": int(get("capture_fps")), "calibration_file": args["calibration_file"],
            "publish_stitched": False, "publish_mjpeg": False, **geometry, **compute["stereo"]}
        depthParameters = {"calibration_file": args["calibration_file"], "input_transport": "raw",
            "process_latest_only": True, "max_processing_rate_hz": 15.,
            "opencv_threads": 2, "image_queue_depth": 2, "sync_queue_depth": 2,
            "publish_xyz": False, "publish_compact_xyz": False, "publish_depth_compat": False, **compute["depth"]}
        if standoff:
            depthParameters["publish_rectified_left"] = True
        if depthRoi:
            depthParameters.update(roi_demand_topic=DEFAULTS.depth_topic + "/execution_envelope",
                roi_margin_fraction=0.5, roi_timeout_s=0.1)
        sharedDecode = LaunchConfiguration("shared_decode", default="true").perform(context).lower()
        if sharedDecode not in ("true", "false"):
            raise ValueError("shared_decode must be true/false")
        sourceDefaults = str(sensing/"config/stereo_camera.yaml")
        if sharedDecode == "true":
            sensingNodes = [Node(package="boom_birds_sensing", executable="shared_stereo_depth", output="screen",
                parameters=[sourceDefaults, {**sourceParameters, **depthParameters}])]
        else:
            sensingNodes = [Node(package="boom_birds_sensing", executable="stereo_source", output="screen",
                parameters=[sourceDefaults, sourceParameters]),
                Node(package="boom_birds_sensing", executable="depth_node", output="screen", parameters=[depthParameters])]
        result += [
            Node(package="boom_birds_sensing", executable="mavros_imu_node", output="screen",
                parameters=[str(sensing/"config/mavros_imu.yaml"), {"converge_samples":50 if fastStart else 500, "raw_topic":"/boom_birds/mavros/control_observations/sensor_105" if fastStart else "/uas1/mavlink_source"}]),
            *sensingNodes,
        ]
        # 两条路线共用同一份 VIO/pose_adapter 参数；handover 只额外把参数编码成子进程命令行。
        vioParameters = {**openvinsParameters(args["vio_config_file"], budget=False, sourceRateLimited=True), **compute["vio"]}
        adapterParameters = {"extrinsics_file": args["extrinsics_file"],
                             "calibration_file": args["calibration_file"], "rate_hz": 50.}
        if handover:
            # VIO 与姿态适配器由任务自有的监管节点启动并持有句柄；交接确认后
            # 只有该节点能停止它们，退出回读与 CPU 释放写入 /boom_birds/compute/status。
            vioCommand = ["ros2", "run", "ov_msckf", "run_subscribe_msckf", "--ros-args",
                          "-r", "__ns:=/ov_msckf",
                          "-r", "/ov_msckf/odomimu:="+DEFAULTS.odom_imu_topic]
            for key, value in vioParameters.items():
                vioCommand += ["-p", key+":="+parameterValue(value)]
            adapterCommand = ["ros2", "run", "boom_birds_sensing", "pose_adapter", "--ros-args"]
            for key, value in adapterParameters.items():
                adapterCommand += ["-p", key+":="+parameterValue(value)]
            commands = [commandSpec(vioCommand), commandSpec(adapterCommand)]
            result.append(Node(package="boom_birds_bringup", executable="compute_supervisor", output="screen",
                parameters=[{"commands": commands,
                             "log_directory": get("compute_log_directory"),
                             "test_only": True, "dry_run": dryRun,
                             "status_rate_hz": 2.}]))
        else:
            result += [
                Node(package="ov_msckf", executable="run_subscribe_msckf", namespace="ov_msckf",
                    output="screen", parameters=[vioParameters],
                    remappings=[("/ov_msckf/odomimu", DEFAULTS.odom_imu_topic)]),
                Node(package="boom_birds_sensing", executable="pose_adapter", output="screen",
                    parameters=[adapterParameters]),
            ]
    # A dead critical process must terminate the stack; stale setpoints still expire in PX4.
    for process in [item for item in result if isinstance(item, Node)]:
        result.append(RegisterEventHandler(OnProcessExit(target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason="tag task process exited"))])))
    return result


def taskLaunch(name):
    share = Path(get_package_share_directory("boom_birds_bringup"))
    defaults = {"flight_task_file": str(share/"config/flight_tasks"/(name+".yaml")),
        "fcu_url": "", "calibration_file": "", "extrinsics_file": "", "vio_config_file": "",
        "attitude_config_file": "", "tag_config_file": "", "tag_test_only": "false",
        "obstacle_config_file":str(share/"config/tag_obstacle_guard.yaml"),
        "camera_device": "/dev/video0", "capture_width": "2560", "capture_height": "960",
        "capture_fps": "60", "downward_image_topic": "/boom_birds/downward/image",
        "downward_input":"external","downward_device":"","downward_pixel_format":"MJPG",
        "downward_capture_fps":"30","downward_frame_id":"downward_optical",
        "downward_camera_config_file":"","downward_native_config_file":"",
        "downward_media_device":"","downward_sensor_entity":"","downward_raw10_native_library":"",
        "range_input":"mavros","range_sensor_id":"-1","range_target_system":"1","range_target_component":"1",
        "control_mode": "px4_velocity", "start_sensing": "true", "start": "false", "dry_run": "true", "allow_arming": "false",
        "allow_non_loopback": "false", "allow_hardware_actions": "false", "hardware_validation_note": "",
        "handover": "false", "platform_status_timeout_s": "0.5",
        "depth_roi": "false", "shared_decode": "true", "tag_compute_profile": "basic", "fast_start":"false", "px4_local_feedback":"false", "airborne_landing":"false", "feature_tracking_diagnostics": "false",
        "compute_log_directory": "", "platform_trace_directory": ""}
    required = []
    if name == "front_standoff_hold":
        defaults.pop("flight_task_file")
        required = [DeclareLaunchArgument("flight_task_file"), DeclareLaunchArgument("armor_weights_file")]
    return LaunchDescription(required + [DeclareLaunchArgument(k, default_value=v) for k,v in defaults.items()]
                             + [OpaqueFunction(function=taskNodes)])
