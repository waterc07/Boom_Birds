"""统计运行中 175 g 仿真机的 Gazebo 传感器输出，不发布控制消息。"""

import argparse
import csv
import json
import os
from pathlib import Path
from threading import Lock
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np


def summary(rows, begin, end):
    count = len(rows)
    times = np.array([row[0] for row in rows])
    stamps = np.array([row[1] for row in rows])
    result = {"count": count, "wallHz": count / (end - begin)}
    if count > 1:
        result["p99GapMs"] = np.percentile(np.diff(times), 99)*1000
        if stamps[0] is not None and stamps[-1] > stamps[0]:
            result["simHz"] = (count-1)/(stamps[-1]-stamps[0])
            result["maxSimGapMs"] = float(np.diff(stamps).max())*1000
    return result


def measure(run, out, seconds, warmup):
    os.environ.update(GZ_IP="127.0.0.1", GZ_PARTITION=(run/"gazebo-partition.txt").read_text().strip())
    from gz.transport13 import Node, SubscribeOptions
    from gz.msgs10.camera_info_pb2 import CameraInfo
    from gz.msgs10.fluid_pressure_pb2 import FluidPressure
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.magnetometer_pb2 import Magnetometer
    from gz.msgs10.navsat_pb2 import NavSat
    from gz.msgs10.world_stats_pb2 import WorldStatistics

    world = ET.parse(run/"world.sdf").find("world").get("name")
    aircraft = "aircraft_175g"
    link = f"/world/{world}/model/{aircraft}/link"
    cameras = ("left", "right", "downward")
    topics = {"stats": (WorldStatistics, f"/world/{world}/stats"),
              "flowCamera": (Image, f"{link}/flow_link/sensor/flow_camera/image"),
              "rangeRaw": (LaserScan, f"/{aircraft}/down_range_raw"),
              "range": (LaserScan, f"/{aircraft}/down_range")}
    for name in cameras:
        topics[name] = (Image, f"/{aircraft}/{name}/image")
        topics[name+"Info"] = (CameraInfo, f"/{aircraft}/{name}/camera_info")
    for name, kind in (("imu", IMU), ("air_pressure", FluidPressure),
                       ("magnetometer", Magnetometer), ("navsat", NavSat)):
        topics[name] = (kind, f"{link}/base_link/sensor/{name}_sensor/{name}")

    out.mkdir(parents=True, exist_ok=False)
    node = Node()
    records = {name: [] for name in [*topics, "opticalFlow"]}
    examples = {}
    lock = Lock()

    def receive(name):
        def collect(msg):
            stamp = msg.sim_time if name == "stats" else msg.header.stamp
            value = msg.ranges[0] if name in ("range", "rangeRaw") and msg.ranges else None
            with lock:
                records[name].append((time.monotonic(), stamp.sec+stamp.nsec*1.e-9, value))
                if name not in examples or msg.DESCRIPTOR.name == "Image":
                    examples[name] = msg
        return collect

    def flow(data, info):
        with lock:
            records["opticalFlow"].append((time.monotonic(), None, len(data)))

    callbacks = {key: receive(key) for key in topics}
    for key, (kind, topic) in topics.items():
        if not node.subscribe(kind, topic, callbacks[key]):
            raise RuntimeError(topic)
    flowTopic = f"{link}/flow_link/sensor/optical_flow/optical_flow"
    if not node.subscribe_raw(flowTopic, flow, "px4.msgs.OpticalFlow", SubscribeOptions()):
        raise RuntimeError(flowTopic)
    deadline = time.monotonic()+70
    while not all(records[key] for key in ("stats", *cameras)):
        if time.monotonic()>deadline:
            raise TimeoutError("No Gazebo clock or camera images")
        time.sleep(.05)
    time.sleep(warmup)
    with lock:
        examples.clear()
        begin = time.monotonic()
    time.sleep(seconds)
    with lock:
        end = time.monotonic()
        rows = {k: [r for r in rr if begin <= r[0] < end] for k, rr in records.items()}
        saved = examples.copy()
    with (out/"samples.csv").open("w") as log:
        writer = csv.writer(log)
        writer.writerow(["topic", "monotonic", "simulation", "distance_m_or_flow_bytes"])
        for name, values in rows.items():
            writer.writerows((name, *r) for r in values)
    report = {k: summary(rr, begin, end) for k, rr in rows.items()}
    stats = rows["stats"]
    if len(stats) < 2:
        raise RuntimeError("No clock progress")
    report["rtf"] = (stats[-1][1]-stats[0][1])/(stats[-1][0]-stats[0][0])
    report["wallSeconds"] = end-begin
    report["simulationInterval"] = [stats[0][1], stats[-1][1]]
    # 固定墙钟窗口可能截断首尾帧，另核对三路都有覆盖的仿真时间区间。
    stamps = [[r[1] for r in rows[name]] for name in cameras]
    report["sameCameraStamps"] = bool(stamps[0]) and stamps[0] == stamps[1] == stamps[2]
    if all(stamps):
        first = max(s[0] for s in stamps)
        last = min(s[-1] for s in stamps)
        common = [[t for t in s if first <= t <= last] for s in stamps]
        report["alignedInOverlap"] = bool(common[0]) and common[0] == common[1] == common[2]
        report["overlapFrames"] = len(common[0])
    for key, msg in saved.items():
        if isinstance(msg, Image):
            shape = (msg.height, msg.width, msg.step//msg.width)
            pixels = np.frombuffer(msg.data, dtype=np.uint8).reshape(shape)
            report[key]["shape"] = shape
            report[key]["std"] = float(pixels.std())
            cv2.imwrite(str(out/f"{key}.png"), pixels if shape[-1]==1 else pixels[:,:,::-1])
        elif isinstance(msg, (CameraInfo, LaserScan)):
            (out/f"{key}.txt").write_text(str(msg))
    payload = json.dumps(report, indent=2)
    (out/"result.json").write_text(payload+"\n")
    print(payload, flush=True)
    if any(not rr for rr in rows.values()):
        raise RuntimeError("Missing stream: "+", ".join(k for k, rr in rows.items() if not rr))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--seconds", type=float, default=30.)
    parser.add_argument("--warmup", type=float, default=3.)
    args = parser.parse_args()
    if args.seconds <= 0 or args.warmup < 0:
        parser.error("expected --seconds > 0 and --warmup >= 0")
    measure(args.run, args.out, args.seconds, args.warmup)
