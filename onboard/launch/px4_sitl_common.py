# ******************************************************************************
# @file           : px4_sitl_common.py
# @brief          : C1 PX4 SITL/SIH 启动入口的纯策略/解析与 launch 组装（不启动真实设备）。
# ******************************************************************************
#
# 写入范围：本文件与 px4_sitl.launch.py / px4_sih.launch.py / px4_sih_wrapper.sh 属于 C1；只负责离线校验、
# 解析二进制/参数与构造 launch actions。环境策略的权威实现是 C++ hal/sitl/SitlEnvironment；
# 这里的白名单/实例/回环/端口约束与 C++ 保持一致，供 launch 早期 fail-closed。
#
# bb_onboard 由本 launch 显式传入 --environment sitl|sih（test-only 本地 MAVROS sink）：
#   - test-only 授权只由 CLI 显式选择开启，本 launch 不传 --allow-real-output，也不设置任何用于授权的环境变量；
#   - SIH 由 px4_sih_wrapper.sh 在 exec PX4 前原子写入真实 PID，bb_onboard 通过 --sih-pid-file 读取并经 /proc 校验；
#   - 外部已运行的 PX4 SIH 可传 sih_pid=<pid>（或 sih_pid_file=<path>），二者互斥；start_px4=false 且
#     start_onboard=true 时必须显式提供其一（不猜测、不读陈旧 PID 文件）。
# 不修改 PX4 参数、不解锁、不发送 setpoint；不连接真实设备。
from __future__ import annotations

import json
import os
import re
import shutil
import sys
import tempfile
from pathlib import Path

LAUNCH_DIR = Path(__file__).resolve().parent
ONBOARD_DIR = LAUNCH_DIR.parent
REPO_ROOT = ONBOARD_DIR.parent
BATCH_ROOT = REPO_ROOT.parent / "Boom_Birds-local" / "refactor-20261229-01"
DEFAULT_PX4_SOURCE = str(Path.home() / "workspace" / "PX4-Autopilot")
COMPONENT_WORLDS = ONBOARD_DIR / "simulation" / "gazebo" / "worlds"
DEFAULT_PX4_WORLD_SUFFIX = Path("Tools") / "simulation" / "gz" / "worlds" / "default.sdf"
DEFAULT_CONFIG = ONBOARD_DIR / "config" / "runtime" / "onboard.yaml"
SIH_WRAPPER = LAUNCH_DIR / "px4_sih_wrapper.sh"
SITL_ONBOARD_DELAY_S = 0.0
SIH_ONBOARD_DELAY_S = 2.0

SIH_MODEL_ENV = {
    "PX4_SIM_MODEL": "sihsim_quadx",
    "PX4_SIMULATOR": "sihsim",
    "PX4_SYS_AUTOSTART": "10040",
}
# Gazebo Harmonic x500：与 PX4 的 4001_gz_x500 airframe 对应；需要外部/本 launch 启动 gz sim。
SITL_MODEL_ENV = {
    "PX4_SYS_AUTOSTART": "4001",
    "PX4_SIM_MODEL": "gz_x500",
}

ALLOWED_PROFILES = {
    "real_hardware": {"config", "output_dir"},
    "replay": {"config", "output_dir", "replay_file"},
    "simulation": {"config", "output_dir", "scenario", "duration_s"},
    "sitl": {
        "config", "output_dir", "mission", "exit_after_session", "px4_source", "px4_build", "px4_instance",
        "px4_speed_factor", "start_px4", "start_mavros", "start_onboard",
        "fcu_url", "ros_domain_id", "bb_onboard_bin", "gazebo_world",
        "headless", "start_gazebo",
    },
    "sih": {
        "config", "output_dir", "mission", "exit_after_session", "px4_source", "px4_build", "px4_instance",
        "px4_speed_factor", "start_px4", "start_mavros", "start_onboard",
        "fcu_url", "ros_domain_id", "bb_onboard_bin", "sih_pid", "sih_pid_file",
    },
}
SIH_ALLOWED_INSTANCES = {0, 3, 4, 5, 6, 7, 8}
SITL_ALLOWED_INSTANCES = {0}
SPEED_MIN, SPEED_MAX = 0.2, 4.0
ROS_DOMAIN_MIN, ROS_DOMAIN_MAX = 0, 232
LOOPBACK_HOSTS = {"127.0.0.1", "localhost", "::1"}


def _parseBool(text: str, name: str) -> bool:
    lowered = str(text).strip().lower()
    if lowered in ("true", "1", "yes", "on"):
        return True
    if lowered in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"{name}_must_be_bool:got={text!r}")


def _parseInt(text: str, name: str, minimum: int, maximum: int) -> int:
    try:
        value = int(str(text).strip())
    except ValueError as error:
        raise ValueError(f"{name}_must_be_integer:got={text!r}") from error
    if value < minimum or value > maximum:
        raise ValueError(f"{name}_out_of_range:allowed=[{minimum},{maximum}]:got={value}")
    return value


def _parseFloat(text: str, name: str) -> float:
    try:
        value = float(str(text).strip())
    except ValueError as error:
        raise ValueError(f"{name}_must_be_number:got={text!r}") from error
    if not (value == value) or value in (float("inf"), float("-inf")):
        raise ValueError(f"{name}_must_be_finite:got={text!r}")
    return value


def _formatDouble(value: float) -> str:
    text = format(value, ".9g")
    if "." not in text and "e" not in text and "E" not in text:
        text += ".0"
    return text


def _resolveFcuUrl(instance: int, override: str) -> str:
    expectedLocal = 14540 + instance
    expectedRemote = 14580 + instance
    defaultUrl = f"udp://127.0.0.1:{expectedLocal}@127.0.0.1:{expectedRemote}"
    if not str(override).strip():
        return defaultUrl
    text = str(override).strip()
    match = re.fullmatch(r"udp://([^:@/\s]+):(\d+)@([^:@/\s]+):(\d+)", text)
    if match is None:
        raise ValueError("fcu_url_must_be_loopback_udp:expected=udp://<loopback>:port@<loopback>:port")
    localHost, localPort, remoteHost, remotePort = match.group(1), int(match.group(2)), match.group(3), int(match.group(4))
    if localHost not in LOOPBACK_HOSTS or remoteHost not in LOOPBACK_HOSTS:
        raise ValueError("fcu_url_must_be_loopback_udp:expected=udp://<loopback>:port@<loopback>:port")
    if not (1 <= localPort <= 65535 and 1 <= remotePort <= 65535):
        raise ValueError("fcu_url_must_be_loopback_udp:expected=udp://<loopback>:port@<loopback>:port")
    if localPort != expectedLocal or remotePort != expectedRemote:
        raise ValueError(f"fcu_url_port_mismatch:expected_local={expectedLocal}:expected_remote={expectedRemote}")
    return text


def _resolvePx4(px4Source: str, px4Build: str) -> tuple[Path, Path, Path]:
    source = Path(px4Source).expanduser()
    if not source.is_absolute():
        source = (Path.cwd() / source).resolve()
    build = Path(px4Build).expanduser() if str(px4Build).strip() else source / "build" / "px4_sitl_default"
    if not build.is_absolute():
        build = (Path.cwd() / build).resolve()
    return source, build, build / "bin" / "px4"


def resolveMavrosConfig() -> Path:
    candidates: list[Path] = []
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("mavros")) / "launch" / "px4_config.yaml")
    except Exception:  # noqa: BLE001 - 未 source ROS 时回退到本机 Jazzy 安装路径
        pass
    candidates.append(Path("/opt/ros/jazzy/share/mavros/launch/px4_config.yaml"))
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise ValueError("mavros_config_missing:source /opt/ros/jazzy/setup.bash or install mavros")


def resolveDefaultOnboardBinary() -> Path:
    # 只接受 ROS 构建（build-ros 或 PATH 中的 bb_onboard）；非 ROS 构建的 bb_onboard 运行会直接退出 2。
    for candidate in (ONBOARD_DIR.parent.parent / "bin" / "bb_onboard", BATCH_ROOT / "build-ros" / "bb_onboard"):
        if candidate.is_file():
            return candidate
    which = shutil.which("bb_onboard")
    if which:
        return Path(which)
    raise ValueError("bb_onboard_binary_missing:set bb_onboard_bin/BB_ONBOARD_BIN or build-ros with -DBB_BUILD_ROS2=ON")


def resolveOnboardBinary(override: str) -> Path:
    selected = str(override).strip() or os.environ.get("BB_ONBOARD_BIN", "").strip()
    if selected:
        path = Path(selected).expanduser()
        if not path.is_absolute():
            path = (Path.cwd() / path).resolve()
        if not path.is_file():
            raise ValueError(f"bb_onboard_binary_missing:{path}")
        return path
    return resolveDefaultOnboardBinary()


def resolveGazeboWorld(px4Source: Path, override: str) -> Path:
    if str(override).strip():
        world = Path(str(override).strip()).expanduser()
        if not world.is_absolute():
            world = (Path.cwd() / world).resolve()
        if not world.is_file():
            raise ValueError(f"gazebo_world_missing:{world}")
        return world
    defaultWorld = px4Source / DEFAULT_PX4_WORLD_SUFFIX
    if defaultWorld.is_file():
        return defaultWorld
    raise ValueError(f"gazebo_world_missing:{defaultWorld}")


def launchArgumentSpecs(environment: str) -> list[tuple[str, str, str]]:
    """返回 (name, default, description) 列表；launch 入口据此声明参数。"""
    if environment not in ("sitl", "sih"):
        raise ValueError(f"unsupported_environment:{environment}")
    commonSpecs = [
        ("config", str(DEFAULT_CONFIG), "bb_onboard YAML（默认 onboard.yaml 为 dry_run；launch 显式传 --environment 开启 test-only）"),
        ("output_dir", "", "bb_onboard 输出目录（日志/视觉产物；空则用默认布局）"),
        ("mission", "", "本次仿真覆盖任务路径，空则使用配置指定的任务"),
        ("exit_after_session", "false", "任务终止后退出 bb_onboard"),
        ("px4_source", DEFAULT_PX4_SOURCE, "PX4-Autopilot 源码根（默认 ~/workspace/PX4-Autopilot）"),
        ("px4_build", "", "PX4 SITL 构建目录（空则 <px4_source>/build/px4_sitl_default）"),
        ("px4_instance", "0", "PX4 实例号：SIH 允许 0 或 3..8；SITL 仅 0"),
        ("px4_speed_factor", "1.0", "PX4_SIM_SPEED_FACTOR，允许 [0.2, 4.0]"),
        ("fcu_url", "", "MAVROS fcu_url（空则按实例推导；必须是本机回环 udp 且端口匹配实例）"),
        ("ros_domain_id", "194", "ROS_DOMAIN_ID（0..232；独立于真机 DDS domain）"),
        ("bb_onboard_bin", "", "ROS 构建的 bb_onboard 可执行文件（空则从 BB_ONBOARD_BIN/PATH/批次 build-ros 解析）"),
        ("start_px4", "true", "是否启动本地 PX4 二进制"),
        ("start_mavros", "true", "是否启动 MAVROS 节点"),
        ("start_onboard", "true", "是否启动 bb_onboard（ROS 构建；launch 显式传 --environment，不传 --allow-real-output）"),
    ]
    if environment == "sih":
        commonSpecs.extend([
            ("sih_pid", "", "外部已运行的 PX4 SIH 进程 PID（与 sih_pid_file 互斥；start_px4=false 时至少给其一）"),
            ("sih_pid_file", "", "SIH PID 文件（空则使用本次 PX4 工作目录；与 sih_pid 互斥）"),
        ])
    if environment == "sitl":
        commonSpecs.extend([
            ("gazebo_world", "", "Gazebo world（空则 <px4_source>/Tools/simulation/gz/worlds/default.sdf；C2 场地可显式传入）"),
            ("headless", "true", "Gazebo 仅服务端（gz sim -s）；false 时启动 GUI"),
            ("start_gazebo", "true", "是否启动本地 gz sim（false 时要求外部 Gazebo）"),
        ])
    return commonSpecs


def defaultArgumentValues(environment: str) -> dict[str, str]:
    return {name: default for name, default, _ in launchArgumentSpecs(environment)}


def _gazeboResourcePath(px4Source: Path) -> str:
    parts = []
    existing = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if existing:
        parts.append(existing)
    for path in (px4Source / "Tools" / "simulation" / "gz" / "models",
                 px4Source / "Tools" / "simulation" / "gz" / "worlds",
                 ONBOARD_DIR / "simulation" / "gazebo",
                 ONBOARD_DIR / "simulation" / "gazebo" / "models"):
        parts.append(str(path))
    return os.pathsep.join(parts)


def buildPlan(environment: str, values: dict[str, str]) -> dict:
    """校验并解析为纯数据结构；不启动进程、不写 PX4 参数。失败抛 ValueError（fail-closed）。"""
    if environment not in ("sitl", "sih"):
        raise ValueError(f"unsupported_environment:{environment}")
    specs = launchArgumentSpecs(environment)
    allowed = ALLOWED_PROFILES[environment]
    unknown = sorted(set(values) - allowed)
    if unknown:
        raise ValueError(f"launch_argument_not_allowed:profile=px4_{environment}:argument={unknown[0]}")
    resolved = {name: str(values.get(name, default)) for name, default, _ in specs}

    # 这里先做宽范围整数解析；具体允许实例由下方环境规则给出稳定原因码。
    instance = _parseInt(resolved["px4_instance"], "px4_instance", -1000, 1000)
    if environment == "sih":
        if instance not in SIH_ALLOWED_INSTANCES:
            raise ValueError("sih_instance_out_of_range:allowed=0,3..8")
    elif instance not in SITL_ALLOWED_INSTANCES:
        raise ValueError("sitl_instance_out_of_range:only_instance=0_supported")
    speed = _parseFloat(resolved["px4_speed_factor"], "px4_speed_factor")
    if speed < SPEED_MIN or speed > SPEED_MAX:
        raise ValueError("sim_speed_factor_out_of_range:allowed=[0.2,4.0]")
    domainId = _parseInt(resolved["ros_domain_id"], "ros_domain_id", ROS_DOMAIN_MIN, ROS_DOMAIN_MAX)
    exitAfterSession = _parseBool(resolved["exit_after_session"], "exit_after_session")
    mission = resolved["mission"].strip()
    if mission:
        mission = str(Path(mission).expanduser().resolve())
        if not Path(mission).is_file():
            raise ValueError(f"mission_missing:{mission}")
    startPx4 = _parseBool(resolved["start_px4"], "start_px4")
    startMavros = _parseBool(resolved["start_mavros"], "start_mavros")
    startOnboard = _parseBool(resolved["start_onboard"], "start_onboard")
    headless = _parseBool(resolved["headless"], "headless") if environment == "sitl" else True
    startGazebo = _parseBool(resolved["start_gazebo"], "start_gazebo") if environment == "sitl" else False

    config = Path(resolved["config"]).expanduser()
    if not config.is_absolute():
        config = (Path.cwd() / config).resolve()
    if not config.is_file():
        raise ValueError(f"config_missing:{config}")
    outputDir = str(resolved["output_dir"]).strip()
    if outputDir:
        outputPath = Path(outputDir).expanduser()
        if not outputPath.is_absolute():
            outputPath = (Path.cwd() / outputPath).resolve()
        outputDir = str(outputPath)
    px4Source, px4Build, px4Binary = _resolvePx4(resolved["px4_source"], resolved["px4_build"])
    fcuUrl = _resolveFcuUrl(instance, resolved["fcu_url"])

    # SIH PID 传递：start_px4=true 由 wrapper 在 exec PX4 前原子写入真实 PID；外部 SIH 则显式 sih_pid/sih_pid_file。
    sihPid: int | None = None
    sihPidFile: str | None = None
    sihPidFileExplicit = False
    if environment == "sih":
        sihPidRaw = str(resolved["sih_pid"]).strip()
        sihPidFileRaw = str(resolved["sih_pid_file"]).strip()
        if sihPidRaw and sihPidFileRaw:
            raise ValueError("sih_pid_and_sih_pid_file_are_mutually_exclusive")
        if sihPidRaw:
            sihPid = _parseInt(sihPidRaw, "sih_pid", 1, 2**31 - 1)
        if sihPidFileRaw:
            pidPath = Path(sihPidFileRaw).expanduser()
            if not pidPath.is_absolute():
                pidPath = (Path.cwd() / pidPath).resolve()
            sihPidFile = str(pidPath)
            sihPidFileExplicit = True
        elif startPx4:
            # 构造计划时不建目录，实际启动前解析到本次实例的独立目录。
            sihPidFile = "{px4_run_dir}/sih.pid"
        if sihPid is not None and startPx4:
            raise ValueError("sih_pid_only_valid_for_external_sih:set start_px4=false or use sih_pid_file")
        if startOnboard and not startPx4 and sihPid is None and sihPidFile is None:
            raise ValueError("sih_pid_required_when_not_starting_px4:pass sih_pid=<pid> or sih_pid_file=<path>")

    # 授权只来自 CLI --environment；这里不设置任何用于开启 test-only 的环境变量（也不设置 BB_SIH_PID）。
    childEnv = {
        "ROS_DOMAIN_ID": str(domainId),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "MAVLINK20": "1",
        "GZ_IP": "127.0.0.1",
        "PX4_ROS2_MIDDLEWARE": "none",
        "BB_MAVROS_FCU_URL": fcuUrl,
        "BB_PX4_INSTANCE": str(instance),
    }
    plan: dict = {
        "environment": environment,
        "childEnv": childEnv,
        "config": str(config),
        "outputDir": outputDir,
        "fcuUrl": fcuUrl,
        "px4Source": str(px4Source),
        "px4Binary": str(px4Binary),
        "px4": None,
        "gazebo": None,
        "mavros": None,
        "onboard": None,
        "sihPid": sihPid,
        "sihPidFile": sihPidFile,
        "privatePidFile": environment == "sih" and startPx4 and not sihPidFileExplicit,
        "onboardDelayS": SIH_ONBOARD_DELAY_S if environment == "sih" else SITL_ONBOARD_DELAY_S,
    }

    if startPx4:
        if not px4Binary.is_file() or not os.access(px4Binary, os.X_OK):
            raise ValueError(f"px4_binary_missing:{px4Binary}")
        modelEnv = dict(SIH_MODEL_ENV if environment == "sih" else SITL_MODEL_ENV)
        modelEnv["PX4_SIM_SPEED_FACTOR"] = _formatDouble(speed)
        etc = px4Build / "etc"
        if not etc.is_dir():
            raise ValueError(f"px4_startup_scripts_missing:{etc}")
        if environment == "sih":
            if not SIH_WRAPPER.is_file() or not os.access(SIH_WRAPPER, os.X_OK):
                raise ValueError(f"sih_wrapper_missing_or_not_executable:{SIH_WRAPPER}")
            if sihPidFile is None:
                raise ValueError("sih_pid_file_required_for_wrapper")
            # wrapper 写 $$ 后 exec PX4：PID 即 wrapper shell 的 PID（exec 不换 PID）。
            px4Cmd = [str(SIH_WRAPPER), sihPidFile, str(px4Binary), str(etc), str(instance),
                      _formatDouble(speed)]
        else:
            modelEnv["PX4_GZ_STANDALONE"] = "1"
            modelEnv["PX4_GZ_WORLD"] = resolveGazeboWorld(px4Source, resolved["gazebo_world"]).stem
            px4Cmd = [str(px4Binary), "-d", "-i", str(instance), str(etc)]
        plan["px4"] = {
            "cmd": px4Cmd,
            "cwd": outputDir or None,
            "env": modelEnv,
        }

    if environment == "sitl" and startGazebo:
        gzBinary = shutil.which("gz")
        if not gzBinary:
            raise ValueError("gz_binary_missing:install gz-harmonic / gz sim")
        world = resolveGazeboWorld(px4Source, resolved["gazebo_world"])
        cmd = [gzBinary, "sim", "-r"] + (["-s"] if headless else []) + [str(world)]
        plan["gazebo"] = {"cmd": cmd, "env": {"GZ_SIM_RESOURCE_PATH": _gazeboResourcePath(px4Source)}}
        plan["gazeboWorld"] = str(world)

    if startMavros:
        mavrosConfig = resolveMavrosConfig()
        plan["mavros"] = {"config": str(mavrosConfig), "fcuUrl": fcuUrl}

    if startOnboard:
        onboardBinary = resolveOnboardBinary(resolved["bb_onboard_bin"])
        if not os.access(onboardBinary, os.X_OK):
            raise ValueError(f"bb_onboard_not_executable:{onboardBinary}")
        # 显式 --environment 开启 test-only 本地 MAVROS sink；绝不传 --allow-real-output。
        cmd = [str(onboardBinary), "--config", str(config), "--environment", environment]
        if outputDir:
            cmd.extend(["--output-dir", outputDir])
        if mission:
            cmd.extend(["--mission", mission])
        if exitAfterSession:
            cmd.append("--exit-after-session")
        if environment == "sih":
            if sihPid is not None:
                cmd.extend(["--sih-pid", str(sihPid)])
            elif sihPidFile is not None:
                cmd.extend(["--sih-pid-file", sihPidFile])
        plan["onboard"] = {"cmd": cmd, "cwd": outputDir or str(REPO_ROOT)}
    return plan


def generateLaunchDescription(environment: str):
    """构造 LaunchDescription；--show-args 只执行声明部分，不启动任何进程。"""
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    def _launch(context):
        values = {name: LaunchConfiguration(name).perform(context) for name, _, _ in launchArgumentSpecs(environment)}
        try:
            plan = buildPlan(environment, values)
        except (ValueError, OSError) as error:
            raise RuntimeError(f"px4_{environment} launch rejected: {error}") from error
        actions = []
        if plan["outputDir"]:
            Path(plan["outputDir"]).mkdir(parents=True, exist_ok=True)
        if plan["px4"] is not None:
            # 每次实例独享参数、日志和 PID 文件。不能写到 PX4 工作树或复用上一次的参数。
            work = tempfile.mkdtemp(prefix="px4-", dir=plan["px4"]["cwd"])
            plan["px4"]["cwd"] = work
            if plan["privatePidFile"]:
                pidFile = str(Path(work) / "sih.pid")
                plan["px4"]["cmd"][1] = pidFile
                if plan["onboard"]:
                    command = plan["onboard"]["cmd"]
                    command[command.index("--sih-pid-file") + 1] = pidFile
        for key, value in plan["childEnv"].items():
            actions.append(SetEnvironmentVariable(key, value))
        if plan["gazebo"] is not None:
            actions.append(ExecuteProcess(
                cmd=plan["gazebo"]["cmd"],
                additional_env=plan["gazebo"]["env"],
                output="screen",
                name="gazebo",
            ))
        if plan["px4"] is not None:
            px4Action = ExecuteProcess(
                cmd=plan["px4"]["cmd"],
                cwd=plan["px4"]["cwd"],
                additional_env=plan["px4"]["env"],
                output="screen",
                name=f"px4_{environment}",
            )
            if plan["gazebo"] is not None:
                # 给 gz sim 启动时间，避免 PX4 在 Gazebo 传输就绪前退出；SIH 无 Gazebo 无需延迟。
                actions.append(TimerAction(period=2.0, actions=[px4Action]))
            else:
                actions.append(px4Action)
        if plan["mavros"] is not None:
            actions.append(Node(
                package="mavros",
                executable="mavros_node",
                output="screen",
                parameters=[
                    plan["mavros"]["config"],
                    str(LAUNCH_DIR / "mavros_sim_plugins.yaml"),
                    {
                        "fcu_url": plan["mavros"]["fcuUrl"],
                        "gcs_url": "",
                        "tgt_system": 1,
                        "tgt_component": 1,
                        "fcu_protocol": "v2.0",
                    },
                ],
            ))
        if plan["onboard"] is not None:
            onboardAction = ExecuteProcess(
                cmd=plan["onboard"]["cmd"],
                cwd=plan["onboard"]["cwd"],
                output="screen",
                name="bb_onboard",
            )
            if plan["onboardDelayS"] > 0:
                # SIH：等待 wrapper 写入真实 PID 且 PX4 启动后再启动 bb_onboard（/proc 校验需要进程已就绪）。
                actions.append(TimerAction(period=plan["onboardDelayS"], actions=[onboardAction]))
            else:
                actions.append(onboardAction)
        return actions

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, default, description in launchArgumentSpecs(environment)],
        OpaqueFunction(function=_launch),
    ])


def checkEnvironmentFacts() -> dict:
    """离线核对 SITL/SIH 启动依赖；不启动 PX4/Gazebo/ROS 节点。"""
    px4Source = Path(DEFAULT_PX4_SOURCE).expanduser()
    px4Binary = px4Source / "build" / "px4_sitl_default" / "bin" / "px4"
    facts = {
        "px4_source": str(px4Source),
        "px4_binary": str(px4Binary),
        "px4_binary_exists": px4Binary.is_file() and os.access(px4Binary, os.X_OK),
        "gz_binary": shutil.which("gz"),
        "sih_airframe_exists": (px4Source / "ROMFS" / "px4fmu_common" / "init.d-posix" / "airframes" / "10040_sihsim_quadx").is_file(),
        "sih_wrapper": str(SIH_WRAPPER),
        "sih_wrapper_exists": SIH_WRAPPER.is_file() and os.access(SIH_WRAPPER, os.X_OK),
        "sitl_default_world": str(px4Source / DEFAULT_PX4_WORLD_SUFFIX),
        "sitl_default_world_exists": (px4Source / DEFAULT_PX4_WORLD_SUFFIX).is_file(),
        "component_world": str(COMPONENT_WORLDS / "rmuc2027.sdf"),
        "component_world_exists": (COMPONENT_WORLDS / "rmuc2027.sdf").is_file(),
    }
    try:
        facts["mavros_config"] = str(resolveMavrosConfig())
    except ValueError as error:
        facts["mavros_config_error"] = str(error)
    try:
        facts["bb_onboard_bin"] = str(resolveDefaultOnboardBinary())
    except ValueError as error:
        facts["bb_onboard_error"] = str(error)
    for environment in ("sitl", "sih"):
        try:
            plan = buildPlan(environment, defaultArgumentValues(environment))
            facts[f"{environment}_default_plan_ok"] = True
            facts[f"{environment}_default_plan"] = {
                "px4": plan["px4"],
                "gazebo": plan["gazebo"],
                "mavros": plan["mavros"],
                "onboard": plan["onboard"],
                "childEnv": plan["childEnv"],
                "sihPid": plan["sihPid"],
                "sihPidFile": plan["sihPidFile"],
                "onboardDelayS": plan["onboardDelayS"],
            }
        except (ValueError, OSError) as error:
            facts[f"{environment}_default_plan_ok"] = False
            facts[f"{environment}_default_plan_error"] = str(error)
    return facts


def main(argv: list[str] | None = None) -> int:
    arguments = list(sys.argv[1:] if argv is None else argv)
    if arguments and arguments != ["--check"]:
        print("usage: px4_sitl_common.py [--check]", file=sys.stderr)
        return 2
    facts = checkEnvironmentFacts()
    print(json.dumps(facts, ensure_ascii=False, indent=2))
    return 0 if facts.get("sitl_default_plan_ok") and facts.get("sih_default_plan_ok") else 1


if __name__ == "__main__":
    sys.exit(main())
