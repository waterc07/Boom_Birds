#!/usr/bin/env python3
"""Offline OpenVINS replay of a 640x480 front mono and FLU IMU; no ground truth input."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shlex
import subprocess

IMU_KEYS = ("wx", "wy", "wz", "ax", "ay", "az")
POSE_KEYS = ("t", "x", "y", "z", "qx", "qy", "qz", "qw", "yaw")
SYNC_TOLERANCE = 1e-8


def buildRunner(tree, exe):
    """Use the same ROS2 and ArUco defines as the local OpenVINS build."""
    directory = tree / "build/ov_msckf/CMakeFiles/run_subscribe_msckf.dir"
    flags = {}
    for line in (directory / "flags.make").read_text().splitlines():
        key, _, value = line.partition(" = ")
        if key in {"CXX_DEFINES", "CXX_INCLUDES"}:
            flags[key] = shlex.split(value)
    if "-DROS_AVAILABLE=2" not in flags["CXX_DEFINES"]:
        raise ValueError("expected a ROS 2 OpenVINS runtime build")
    modules = ["ov_core", "ov_init", "ov_msckf"]
    libs = ["ov_msckf_lib", "ov_init_lib", "ov_core_lib", "rclcpp", "opencv_imgcodecs",
            "opencv_core", "boost_filesystem", "boost_system", "boost_thread",
            "opencv_imgproc", "opencv_calib3d", "opencv_features2d", "opencv_video",
            "opencv_aruco", "glog", "pthread"]
    command = ["clang++", "-std=c++17", "-O1", "-g0", *flags["CXX_DEFINES"],
               *flags["CXX_INCLUDES"], str((Path(__file__).resolve().parents[1]/"native"/Path(__file__).with_suffix(".cpp").name)), "-o", str(exe),
               *(f"-L{tree}/install/{name}/lib" for name in modules),
               "-L/opt/ros/jazzy/lib", *(f"-l{name}" for name in libs)]
    if exe.exists() or exe.is_symlink():
        raise FileExistsError(exe)
    print(shlex.join(command), flush=True)
    subprocess.run(command, check=True)


def timedRows(file):
    previous = -1.
    with file.open(newline="") as stream:
        for row in csv.DictReader(stream):
            stamp = float(row["t"])
            if not math.isfinite(stamp) or stamp < 0 or stamp <= previous:
                raise ValueError(f"{file}: unordered timestamp {stamp}")
            previous = stamp
            yield stamp, row


def prepareEvents(folder):
    # 15 Hz and 300 Hz use the same clock; CSVs have different decimal precision.
    images = list(timedRows(folder / "frames.csv"))
    samples = list(timedRows(folder / "imu.csv"))
    if not images or not samples:
        raise ValueError("missing camera or IMU observations")
    events = []
    i = 0
    for t, row in images:
        path = (folder / row["file"]).resolve()
        if not path.is_relative_to(folder.resolve()) or not path.is_file() or "\n" in str(path):
            raise ValueError(f"invalid image path {path}")
        aligned = False
        while i < len(samples) and samples[i][0] <= t + SYNC_TOLERANCE:
            stamp, sample = samples[i]
            i += 1
            if abs(stamp - t) <= SYNC_TOLERANCE:
                stamp = t
                aligned = True
            values = [float(sample[k]) for k in IMU_KEYS]
            if not all(map(math.isfinite, values)):
                raise ValueError(f"invalid IMU at {t}")
            events.append((stamp, "I", " ".join(map(str, values))))
        if not aligned:
            raise ValueError(f"no synchronous IMU at {t}")
        events.append((t, "C", str(path)))
    return events


def splitEvents(events, gap=None):
    """Inject the requested outage, then detect resets from the observed stream only."""
    if gap:
        start, stop = gap
        if not events[0][0] < start < stop <= events[-1][0]:
            raise ValueError("outage requires observations before and after the interval")
        events = [row for row in events if not start <= row[0] < stop]
    segments = [[]]
    for row in events:
        current = segments[-1]
        if current and row[0] - current[-1][0] > 0.5:
            segments.append([])
        segments[-1].append(row)
    return segments


def replay(exe, config, folder, output, gap=None, resetOnStale=False):
    segments = splitEvents(prepareEvents(folder), gap)
    output.mkdir()
    poses, report = [], []
    while segments:
        events = segments.pop(0)
        epoch = len(report)
        base = output / str(epoch)
        base.mkdir()
        payload = "".join(f"{kind} {t} {data}\n" for t, kind, data in events)
        command = [str(exe.resolve()), str(config.resolve()), str(base / "states.csv"),
                   str(base / "diagnostics.jsonl")]
        if resetOnStale:
            command.append("--reset-on-stale")
        with (base / "openvins.log").open("x") as log:
            subprocess.run(command, input=payload, text=True, check=True,
                           stdout=log, stderr=subprocess.STDOUT)
        with (base / "states.csv").open() as stream:
            states = list(csv.DictReader(stream))
        expected = [t for t, kind, _ in events if kind == "C"]
        observed = [float(r["t"]) for r in states]
        if not observed or observed != expected[:len(observed)]:
            raise RuntimeError("unexpected OpenVINS output timestamps")
        trigger = None
        if len(observed) < len(expected):
            if not (resetOnStale and states[-1]["fresh"] == "0"
                    and float(states[-1]["age"]) > 0.5
                    and any(row["fresh"] == "1" for row in states)):
                raise RuntimeError("OpenVINS did not process all camera frames")
            trigger = observed[-1]
            segments.insert(0, [e for e in events if e[0] > trigger])
            events = [e for e in events if e[0] <= trigger]
        valid = [r for r in states if r["fresh"] == "1"]
        poses.extend({**{k: row[k] for k in POSE_KEYS}, "epoch": epoch} for row in valid)
        report.append(dict(epoch=epoch, begin=observed[0], end=observed[-1], frames=len(states),
                           stale_restart=trigger,
                           imu=len(events)-len(states), valid=len(valid),
                           first_state=next((float(r["t"]) for r in states if r["initialized"] == "1"), None),
                           first_pose=float(valid[0]["t"]) if valid else None,
                           last_pose=float(valid[-1]["t"]) if valid else None,
                           updates=int(states[-1]["updates"])))
    with (output / "poses.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=(*POSE_KEYS, "epoch"))
        writer.writeheader()
        writer.writerows(poses)
    summary = dict(input=str(folder), config=str(config), outage=gap, reset_on_stale=resetOnStale,
                   epochs=report,
                   executable_sha256=hashlib.sha256(exe.read_bytes()).hexdigest())
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(report))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, required=True)
    parser.add_argument("--build-from", type=Path, help="Build only, using bb_build/runtime")
    parser.add_argument("--config", type=Path)
    parser.add_argument("--input", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--outage", type=float, nargs=2, metavar=("START", "STOP"),
                        help="Drop both sensors in [START, STOP). Restart after >0.5 s without any input")
    parser.add_argument("--reset-on-stale", action="store_true",
                        help="Restart after a previously valid pose loses visual updates for >0.5 s")
    args = parser.parse_args()
    if args.build_from:
        if any([args.config, args.input, args.output, args.outage, args.reset_on_stale]):
            parser.error("--build-from accepts only --exe")
        buildRunner(args.build_from, args.exe)
        return
    if not all([args.input, args.output, args.config]):
        parser.error("expected --input, --output and --config for replay")
    replay(args.exe, args.config, args.input, args.output, args.outage, args.reset_on_stale)


if __name__ == "__main__":
    main()
