"""Run the installed SIH or x500 launch with a local simulator pilot. No serial or remote endpoints."""
import argparse
import contextlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

root = Path(__file__).resolve().parents[1]
px4 = root.parent / "PX4-Autopilot"
build = px4 / "build/px4_sitl_default"
lock = root.parent / "Boom_Birds-local/.locks/px4-sim"


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


@contextlib.contextmanager
def exclusiveSimulation(out):
    lock.mkdir()
    owner = lock / "owner"
    identity = f"verify_px4_loopback {os.getpid()} {out} {time.strftime('%FT%T%z')}"
    try:
        with owner.open("x") as file:
            file.write(identity)
        for name in ("px4", "mavros_node", "bb_onboard"):
            require(subprocess.run(["pgrep", "-x", name], stdout=subprocess.DEVNULL).returncode == 1,
                    f"another {name} may be running")
        for port in (14540, 14580, 14550, 18570, 14030, 14280, 13030, 13280):
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.bind(("127.0.0.1", port))
        yield
    finally:
        if owner.is_file() and owner.read_text() == identity:
            owner.unlink()
            lock.rmdir()


def localCommand(out, model, command):
    # PX4 的本机实例命令只允许发给本次进程。MAVROS 不负责模式、解锁或上锁。
    pids = subprocess.check_output(["pgrep", "-x", "px4"], text=True).split()
    require(len(pids) == 1 and command in (["mode", "offboard"], ["arm"], ["disarm"]), "unexpected PX4 instance")
    proc = Path("/proc") / pids[0]
    work = (proc / "cwd").resolve(strict=True)
    require(work.is_relative_to(out) and (proc / "exe").resolve(strict=True) == build / "bin/px4",
            "not the local test process")
    env = (proc / "environ").read_bytes().split(b"\0")
    require(b"PX4_SIM_MODEL=" + model.encode() in env and b"PX4_ROS2_MIDDLEWARE=none" in env,
            "simulator model mismatch")
    subprocess.run([build / "bin/px4-commander", "--instance", "0", *command],
                   cwd=work, timeout=4, check=True)
    print("simulator", command, flush=True)


def runTrial(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import State, PositionTarget, ExtendedState
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from pymavlink import mavutil

    rclpy.init()
    probe = rclpy.create_node("bb_domain_probe")
    try:
        rclpy.spin_once(probe, timeout_sec=1)
        require(not probe.get_publishers_info_by_topic("/mavros/state"), "domain already has MAVROS")
    finally:
        probe.destroy_node()
        rclpy.shutdown()
    share = args.prefix / "share/boom_birds_onboard"
    model = "sihsim_quadx" if args.environment == "sih" else "gz_x500"
    mission = "px4_sim_contact" if args.contact else "hover"
    missionPath = (root / "onboard/tests/fixtures/missions/px4_sim_contact.yaml" if args.contact
                   else share / "config/missions/hover.yaml")
    command = ["ros2", "launch", share / f"launch/px4_{args.environment}.launch.py",
               "output_dir:=" + str(args.out), "px4_source:=" + str(px4),
               "ros_domain_id:=" + os.environ["ROS_DOMAIN_ID"], "exit_after_session:=true",
               "bb_onboard_bin:=" + str(args.prefix / "bin/bb_onboard"),
               "mission:=" + str(missionPath)]
    gcs = mavutil.mavlink_connection("udpout:127.0.0.1:18570", source_system=251)
    runtimeLog = args.out / "logs/onboard.jsonl"
    start = time.monotonic()
    phase, lastSecond = "waiting", -1
    flew, peak = False, 0.0
    inspected = False
    disarmRequested = False
    descent = []
    with (args.out / "launch.log").open("x") as output:
        launch = subprocess.Popen(command, cwd=args.out, start_new_session=True,
                                  stdout=output, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        node = None
        try:
            time.sleep(4)
            rclpy.init()
            node = rclpy.create_node("bb_loopback_check")
            odom = node.create_publisher(Odometry, "/boom_birds/vio/odom_ego", qos)
            tmf = node.create_publisher(Image, "/boom_birds/tmf_slant_mm", qos)
            image = Image(width=32, height=32, encoding="16UC1", step=64, data=b"\xd0\x07" * 1024)
            data, counts = {}, {}

            def receive(name, msg):
                data[name] = msg
                counts[name] = counts.get(name, 0) + 1
                if name == "state" and msg.connected and msg.mode == "AUTO.LOITER":
                    data.setdefault("readySince", time.monotonic())
                if name == "pose" and "vel" in data and "readySince" in data:
                    # x500 在启动时重置一次航向。在导航源初始化完成后再开始发布测试里程计。
                    if time.monotonic() - data["readySince"] < 3:
                        return
                    counts["odom"] = counts.get("odom", 0) + 1
                    sample = Odometry()
                    sample.header = msg.header
                    sample.pose.pose = msg.pose
                    sample.twist.twist = data["vel"].twist
                    odom.publish(sample)
                    if counts[name] % 2 == 0 and "previous" in data:
                        image.header = data["previous"].header
                        tmf.publish(image)
                    data["previous"] = msg

            for key, typ, topic in [("pose", PoseStamped, "local_position/pose"),
                                    ("vel", TwistStamped, "local_position/velocity_local"),
                                    ("state", State, "state"), ("ext", ExtendedState, "extended_state")]:
                node.create_subscription(typ, "/mavros/" + topic, lambda msg, key=key: receive(key, msg), qos)
            setpointMonitor = None
            setpointTopic = "/mavros/setpoint_raw/local"
            while time.monotonic() - start < 85 and launch.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.04)
                elapsed = int(time.monotonic() - start)
                # 先确认 MAVROS 已经订阅，避免监视器本身掩盖缺少接收端的故障。
                if setpointMonitor is None and node.get_subscriptions_info_by_topic(setpointTopic):
                    setpointMonitor = node.create_subscription(
                        PositionTarget, setpointTopic, lambda msg: receive("sp", msg), qos)
                if not inspected and elapsed >= 7 and not counts:
                    # 保存 DDS 发现诊断；不用后台 ros2 daemon，沿用本轮隔离域。
                    with (args.out / "topics.log").open("x") as topics:
                        subprocess.run(["ros2", "topic", "list", "--no-daemon", "--spin-time", "1"],
                                       stdout=topics, stderr=subprocess.STDOUT, timeout=6, check=True)
                    inspected = True
                state = data.get("state")
                z = data["pose"].pose.position.z if "pose" in data else None
                landed = data["ext"].landed_state if "ext" in data else None
                if z is not None:
                    peak = max(peak, z)
                if lastSecond != elapsed:
                    gcs.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                           mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 4)
                    lastSecond = elapsed
                    print(elapsed, phase, counts, state and (state.mode, state.armed), z, landed, flush=True)
                if not state or not state.connected or z is None:
                    continue
                entries = runtimeLog.read_text() if runtimeLog.exists() else ""
                if ("state=LANDING" in entries and "state=WAIT_DISARM" not in entries
                        and "sp" in data and "vel" in data):
                    sample = data["sp"]
                    stamp = sample.header.stamp.sec * 1_000_000_000 + sample.header.stamp.nanosec
                    if not descent or stamp != descent[-1][0]:
                        descent.append((stamp, z, data["vel"].twist.linear.z, sample.velocity.z, landed))
                if "state=FAULT_LATCHED" in entries:
                    raise RuntimeError("session fault")
                if "state=COMPLETE" in entries and not state.armed:
                    launchText = (args.out / "launch.log").read_text(errors="replace")
                    if "bb_core exit code 0" not in launchText:
                        continue
                    require("outputFaults=0 signal=0 exitReason=session_complete" in launchText,
                            "core did not terminate normally")
                    require(flew and not state.armed and landed == 1 and "landed_disarmed" in entries,
                            "incomplete telemetry at exit")
                    break
                if (phase == "waiting" and elapsed >= 14 and counts.get("sp", 0) >= 155
                        and counts.get("odom", 0) >= 90):
                    require("alignment latched" not in entries, "startup heading changed")
                    require(len(node.get_publishers_info_by_topic("/mavros/state")) == 1, "ambiguous state")
                    localCommand(args.out, model, ["mode", "offboard"])
                    phase = "offboard"
                elif phase == "offboard" and not state.armed and state.mode == "OFFBOARD":
                    localCommand(args.out, model, ["arm"])
                    phase = "air"
                elif phase == "air" and state.armed and state.mode == "OFFBOARD":
                    if landed == 2 and z > 0.5:
                        flew = True
                    if flew and landed == 1 and "state=WAIT_DISARM" in entries and not args.autoDisarm:
                        localCommand(args.out, model, ["disarm"])
                        disarmRequested = True
                        phase = "landing"
            else:
                raise RuntimeError("launch ended or timed out without completion")
            summary = dict(environment=args.environment, mission=mission, peakM=peak, messages=counts,
                           navigation="local_position", tmf="synthetic 2000 mm", terminal="landed_disarmed",
                           simulatorDisarmRequested=disarmRequested)
            (args.out / "result.json").write_text(json.dumps(summary, indent=2))
        finally:
            with (args.out / "descent.csv").open("x") as trace:
                trace.write("stamp_ns,z_enu_m,vz_enu_mps,sp_z_mps,landed_state\n")
                for row in descent:
                    trace.write(",".join(map(str, row)) + "\n")
            gcs.close()
            if node is not None:
                node.destroy_node()
                rclpy.shutdown()
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=16)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGTERM)
                    launch.wait(timeout=6)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("environment", choices=["sih", "sitl"])
    parser.add_argument("prefix", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--contact", action="store_true", help="use the PX4-specific contact test mission")
    parser.add_argument("--auto-disarm", dest="autoDisarm", action="store_true", help="wait for PX4, never issue simulator disarm")
    args = parser.parse_args()
    args.out = args.out.resolve()
    args.prefix = args.prefix.resolve()
    require(not os.getenv("PX4_NET_INTERFACE"), "remove PX4_NET_INTERFACE before local simulation")
    args.out.mkdir(parents=True)
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="184", ROS_STATIC_PEERS="127.0.0.1",
                      GZ_IP="127.0.0.1", GZ_PARTITION=f"bb-{os.getpid()}", PX4_ROS2_MIDDLEWARE="none",
                      ROS_LOG_DIR=str(args.out / "roslog"))
    with exclusiveSimulation(args.out):
        runTrial(args)


if __name__ == "__main__":
    main()
