"""Check the generated aircraft world and bb_vision with optional read-only PX4 SITL telemetry."""
import argparse
import contextlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from verify_px4_loopback import exclusiveSimulation, require


@contextlib.contextmanager
def startLocal(command, logfile):
    with logfile.open("x") as output:
        child = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                 start_new_session=True, cwd=logfile.parent, stdin=subprocess.DEVNULL)
        try:
            yield child
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=18)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=6)


def collect(launch, vision, withPx4):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from sensor_msgs.msg import Image, Imu, LaserScan
    from rosgraph_msgs.msg import Clock

    rclpy.init()
    node = rclpy.create_node("bb_gazebo_sensors_check")
    topics = {
        "clock": (Clock, "/clock"),
        "front": (Image, "/boom_birds/front_rect"),
        "right": (Image, "/boom_birds/stereo/right_raw"),
        "down": (Image, "/boom_birds/down_rect"),
        "imu": (Imu, "/boom_birds/sim/imu_flu"),
        "scan": (LaserScan, "/boom_birds/sim/down_range_grid"),
    }
    if withPx4:
        from mavros_msgs.msg import State
        from geometry_msgs.msg import PoseStamped
        topics.update(state=(State, "/mavros/state"), pose=(PoseStamped, "/mavros/local_position/pose"))
    counts = dict.fromkeys(topics, 0)
    last = {}
    sizes = {}
    joined = None

    def receive(key, msg):
        if key == "state":
            require(not msg.armed, "unexpected armed simulator")
            if not msg.connected:
                return
        stamp = msg.clock if key == "clock" else msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if ns <= 0 or ns == last.get(key):
            return
        require(ns > last.get(key, 0), f"{key} time reversed")
        if isinstance(msg, Image):
            require(msg.width > 0 and msg.height > 0 and msg.step >= msg.width and
                    len(msg.data) == msg.step * msg.height, "invalid image")
            sizes[key] = [msg.width, msg.height, msg.encoding]
        if isinstance(msg, LaserScan):
            require(len(msg.ranges) > 0, "empty scan")
            sizes[key] = len(msg.ranges)
        if isinstance(msg, Imu):
            for vector in (msg.angular_velocity, msg.linear_acceleration):
                require(all(map(math.isfinite, (vector.x, vector.y, vector.z))), "nonfinite IMU")
        last[key] = ns
        counts[key] += 1

    try:
        for key, (msgType, name) in topics.items():
            node.create_subscription(msgType, name, lambda msg, k=key: receive(k, msg), qos)
        start = time.monotonic()
        while time.monotonic() - start < 42:
            require(launch.poll() is None and vision.poll() is None, "early process exit")
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if joined is None and "bb_vision" in node.get_node_names():
                if all(any(peer.node_name == "bb_vision" for peer in
                           node.get_subscriptions_info_by_topic(topics[key][1])) for key in ("front", "down")):
                    print("bb_vision subscriptions", round(now - start, 2), flush=True)
                    joined = now
            if (joined is not None and now - joined >= 15 and
                    all(n >= (4 if key == "state" else 25) for key, n in counts.items())):
                break
        print(counts, sizes, flush=True)
        require(joined is not None, "missing vision node")
        for key, n in counts.items():
            require(n >= (4 if key == "state" else 25), f"missing simulated {key} samples")
        return dict(messages=counts, samples=sizes, lastTimeNs=last)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prefix", type=Path)
    parser.add_argument("world", type=Path, help="generated aircraft_175g world with down_range_grid")
    parser.add_argument("out", type=Path)
    parser.add_argument("--px4", action="store_true", help="also require connected, disarmed PX4 SITL telemetry")
    args = parser.parse_args()
    require(not os.getenv("PX4_NET_INTERFACE"), "remove PX4_NET_INTERFACE before local simulation")
    out = args.out.resolve()
    prefix = args.prefix.resolve()
    share = prefix / "share/boom_birds_onboard"
    world = args.world.resolve(strict=True)
    require("/aircraft_175g/down_range_grid" in world.read_text(), "expected a 175 g grid-range world")
    out.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID="185", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                      ROS_STATIC_PEERS="127.0.0.1", GZ_IP="127.0.0.1", ROS_LOG_DIR=str(out / "roslog"),
                      LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="3", GALLIUM_DRIVER="llvmpipe")
    enabled = "true" if args.px4 else "false"
    bench = ["ros2", "launch", share / "launch/gazebo_sitl_mission.launch.py",
             "world:=" + str(world), "output_dir:=" + str(out), "keep_boost_thread:=true",
             "launch_px4:=" + enabled, "launch_mavros:=" + enabled, "launch_onboard:=false"]
    detector = [prefix / "bin/bb_vision", "--config", share / "config/runtime/onboard.yaml",
                "--output-dir", out, "--ros-args", "-p", "use_sim_time:=true"]
    with exclusiveSimulation(out), startLocal(bench, out / "launch.log") as launch:
        with startLocal(detector, out / "vision.log") as vision:
            results = collect(launch, vision, args.px4)
    launchText = (out / "launch.log").read_text(errors="replace")
    require(launch.returncode == 0 and "process has died" not in launchText and
            "process has finished cleanly" in launchText, "sensor launch failed on shutdown")
    require(vision.returncode == 0, "vision process failed")
    summary = json.loads((out / "vision_summary.json").read_text())
    results["processed"] = {key: entry["framesProcessed"] for key, entry in summary["sources"].items()}
    require(min(results["processed"].values()) >= 5, "not enough frames processed by bb_vision")
    require(not summary["processingErrors"] and not summary["writeErrors"], "vision errors")
    (out / "result.json").write_text(json.dumps(results, indent=2) + "\n")
    print(results["processed"])


if __name__ == "__main__":
    main()
