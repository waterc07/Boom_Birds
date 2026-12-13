# ******************************************************************************
# @file           : check_offline.py
# @brief          : 运行脱机测试并记录退出状态。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

"""运行脱机测试并记录退出状态；未运行项目不计 PASS。"""
import argparse
import signal
import hashlib
import importlib.metadata
import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.evidence import fileDigest, gitSnapshot
from tools.offline_results import junitResult


def runGroup(command, stream, cwd, timeout):
    process = subprocess.Popen(command, cwd=cwd, stdout=stream, stderr=subprocess.STDOUT,
                               start_new_session=True)
    try:
        process.wait(timeout=timeout)
        return process
    finally:
        # 清理本次创建的进程组，包含测试超时后遗留的 ROS 子进程。
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            pass
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


def runCheck(name, command, directory, cwd, requiresJUnit):
    start = time.monotonic()
    wallStart = time.time()
    log = directory / (name + ".log")
    try:
        with log.open("x") as stream:
            result = runGroup(command, stream, cwd, 600)
        status = "PASS" if result.returncode == 0 else "FAIL"
        detail = dict(returncode=result.returncode)
        if requiresJUnit:
            xml = directory / (name + ".xml")
            status, detail = junitResult(xml, wallStart, result.returncode)
    except (OSError, subprocess.TimeoutExpired) as exc:
        status = "NOT RUN" if isinstance(exc, OSError) else "FAIL"
        detail = dict(error=str(exc))
    return dict(name=name, status=status, command=command, log=str(log),
                seconds=round(time.monotonic() - start, 2), **detail)


ws = Path(__file__).resolve().parents[1]
root = ws.parents[1]
parser = argparse.ArgumentParser()
parser.add_argument("--out", type=Path, default=Path.home() / "workspace/Boom_Birds-local/bb_build/checks" / datetime.datetime.now().strftime("%Y%m%d_%H%M%S") / "report.json")
#: CI/受限环境可以显式排除需要 EGO fork C++ 产物的组；排除项会写进报告，
#: 既不算 PASS 也不静默消失（"跳过当通过"是本仓库明令禁止的）。
parser.add_argument("--exclude-groups", default="",
                    help="逗号分隔的组名；被排除的组不会运行，但会记入 report.json 的 excluded_groups")
args = parser.parse_args()
excluded = [n for n in (x.strip() for x in args.exclude_groups.split(",")) if n]
args.out = args.out.resolve()
if args.out.suffix != ".json":
    parser.error("--out 必须指向独立证据目录中的 report.json 文件")
if args.out.exists() or any(args.out.parent.glob("*.log")) or any(args.out.parent.glob("*.xml")):
    parser.error("证据目录已有报告或测试日志，拒绝覆盖；请指定新的 --out 路径")
args.out.parent.mkdir(parents=True, exist_ok=True)
build = Path(os.environ.get("BUILD_BASE", str(ws.parents[1] / ".build/ros2/build")))
# 安装前缀的前置判定由唯一入口 check_offline.sh 在 source 之前完成（D-037：退出码 2），
# 本文件只消费已加载的前缀，不再重复同一检查。
navTests = ws / "src/boom_birds_nav/test"
pytestGroups = {
    "portable_behavior": [
        ws / "tools/test/test_maintenance.py",
        ws / "tools/test/test_gazebo_task_options.py",
        navTests / "test_lifecycle.py",
        navTests / "test_control_protocol.py",
        navTests / "test_runtime_config.py",
        navTests / "test_px4_frames.py",
        navTests / "test_depth_contract.py",
    ],
    "navigation": [navTests],
    "config_single_source": [navTests / "test_config_single_source.py"],
    "bringup_layout": [ws / "src/boom_birds_bringup/test"],
    "nav_forwarder": [navTests / "test_nav_is_forwarder.py"],
    "sensing_layout": [ws / "src/boom_birds_sensing/test"],
    "sim_layout": [ws / "src/boom_birds_sim/test"],
    "control_layout": [ws / "src/boom_birds_control/test"],
    "stereo_calibration": [ws / "src/stereo_depth/test", ws / "tools/camera_calibration/test"],
    "sensor_tools": [ws / "tools/vio_calibration/test", ws / "tools/sensor_replay/test"],
}
checks = [
    (name, [sys.executable, "-m", "pytest", "-q", *map(str, paths),
            f"--junitxml={args.out.parent / name}.xml"])
    for name, paths in pytestGroups.items()
]
checks.extend([
    # 消息包必须真的装好（缺包/未装会直接失败，不做静默跳过）。
    ("interfaces_import", [sys.executable, "-c",
                           "from boom_birds_interfaces.msg import ControlCommand, ExecutionStatus, PlannerRequest, PlannerStatus; "
                           "from boom_birds_interfaces.srv import Mission, VehicleAction; "
                           "print('boom_birds_interfaces ok')"]),
    # launch 引用的入口点必须真的能被 ros2 发现（构建成功 != 入口点装好）。
    ("launch_executables", [sys.executable, str(ws / "tools/check_launch_executables.py")]),
    ("map_behavior", [str(build / "plan_env/bb_grid_map_test")]),
    ("trajectory_validation", ["ctest", "--test-dir", str(build / "ego_planner"), "-R", "^trajectory_validation$", "--no-tests=error", "--output-on-failure"]),
])
if all(name in excluded for name, _ in checks):
    parser.error("不能排除全部检查组")


def repositorySnapshots():
    snapshots = {"root": gitSnapshot(root)}
    for name in ("ego-planner-swarm", "open_vins"):
        snapshots[name] = gitSnapshot(ws / "src" / name)
    return snapshots


repositories = repositorySnapshots()
submodules = subprocess.check_output(["git", "submodule", "status", "--recursive"], cwd=root, text=True)
versions = {name: importlib.metadata.version(name) for name in ("numpy", "pymavlink", "pyserial", "pytest")}
# 配置指纹必须覆盖**所有** boom_birds_* 包的 config：runtime.yaml 的所有者是
# boom_birds_control，只扫 nav 会让报告"看起来"记录了配置，实际上唯一真值不在里面
# （拆包第五批实测）。
configs = {str(p.relative_to(root)): fileDigest(p)
           for pkg in sorted((ws / "src").glob("boom_birds_*")) if pkg.is_dir()
           for p in sorted((pkg / "config").glob("*.yaml"))}
patch = subprocess.check_output(["git", "diff", "--binary", "HEAD"], cwd=root)
import rclpy
rmwImplementation = rclpy.get_rmw_implementation_identifier()
rmwSettings = {name: os.environ[name] for name in (
    "RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY", "ROS_AUTOMATIC_DISCOVERY_RANGE",
    "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS")
    if name in os.environ}
rmwProfileHashes = {}
for name in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE"):
    value = rmwSettings.get(name, "")
    if value.startswith("file://"):
        from urllib.parse import unquote, urlparse
        path = Path(unquote(urlparse(value).path))
    elif value and not value.startswith("<") and name == "FASTRTPS_DEFAULT_PROFILES_FILE":
        path = Path(value)
    else:
        continue
    if path.is_file():
        rmwProfileHashes[str(path.resolve())] = fileDigest(path)

report = dict(repositories=repositories, submodules=submodules, python=sys.executable, versions=versions, config_sha256=configs,
              diff_sha256=hashlib.sha256(patch).hexdigest(), timestamp=datetime.datetime.now(datetime.timezone.utc).isoformat(),
              commit=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip(),
              git_status=subprocess.check_output(["git", "status", "--short"], cwd=root, text=True),
              ros_domain_id=os.environ.get("ROS_DOMAIN_ID"), ov_install=os.environ.get("OV_INSTALL"), ego_install=os.environ.get("EGO_INSTALL"),
              rmw_implementation=rmwImplementation, rmw_settings=rmwSettings, rmw_profile_sha256=rmwProfileHashes,
              excluded_groups=excluded, checks=[])
try:
    for name, command in checks:
        if name in excluded:
            print(f"{name}: EXCLUDED (--exclude-groups)", flush=True)
            continue
        result = runCheck(name, command, args.out.parent, root, name in pytestGroups)
        report["checks"].append(result)
        print(f"{name}: {result['status']} ({result['log']})", flush=True)
finally:
    after = repositorySnapshots()
    report["repositories_after"] = after
    report["source_unchanged"] = repositories == after
    report["changed_files_during_checks"] = {
        name: sorted(path for path in set(before["files"]) | set(after[name]["files"])
                     if before["files"].get(path) != after[name]["files"].get(path))
        for name, before in repositories.items()
    }
    if not report["source_unchanged"]:
        print("source_integrity: FAIL (源码在验收期间发生变化)", flush=True)
    with args.out.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(args.out, flush=True)
sys.exit(0 if report["source_unchanged"] and all(c["status"] == "PASS" for c in report["checks"]) else 1)
