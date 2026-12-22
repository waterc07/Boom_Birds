#!/usr/bin/env python3
"""WSL pipe for the 27UC mono OpenVINS runtime. No ROS node or PX4 connection."""

import argparse
import json
import math
from pathlib import Path
import select
import shlex
import struct
import subprocess

import numpy as np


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



STATE_FIELDS = ("x", "y", "z", "qx", "qy", "qz", "qw", "yaw", "vx", "vy", "vz")


def encodePacket(t, gray, imu, lastTime):
    """t in s, FLU angular rate in rad/s, accelerometer specific force in m/s²."""
    if not math.isfinite(t) or t < 0 or t <= lastTime:
        raise ValueError("non-monotonic camera timestamp")
    rows = np.asarray(imu, dtype="<f8", order="C")
    if rows.ndim != 2 or rows.shape[1] != 7 or not 0 < len(rows) <= 30000:
        raise ValueError("expected N x 7 IMU")
    if not np.isfinite(rows).all() or rows[0, 0] <= lastTime or (np.diff(rows[:, 0]) <= 0).any():
        raise ValueError("invalid or duplicate IMU")
    if abs(rows[-1, 0] - t) > 1e-8 or (len(rows) > 1 and rows[-2, 0] >= t):
        raise ValueError("IMU batch must end at the camera timestamp")
    if rows[-1, 0] != t:
        rows = rows.copy()
        rows[-1, 0] = t
    if gray is None:
        pixels = b""
    elif gray.dtype == np.uint8 and gray.shape == (480, 640):
        pixels = gray.tobytes(order="C")
    else:
        raise ValueError("expected mono8 image (480, 640)")
    return struct.pack("<dII", t, len(rows), len(pixels)) + rows.tobytes() + pixels


def decodeState(line, t, epoch):
    tokens = line.split()
    if len(tokens) < 8 or float(tokens[0]) != t:
        raise RuntimeError("invalid OpenVINS time")
    initialized, current, fresh, zupt, updates, features = map(int, tokens[1:7])
    values = [float(v) for v in tokens[8:]]
    if len(values) != (len(STATE_FIELDS) if current else 0) or (fresh and not current):
        raise RuntimeError("invalid OpenVINS data")
    status = dict(t=t, initialized=bool(initialized), current=bool(current),
                  fresh=bool(fresh), zupt=bool(zupt), age=float(tokens[7]),
                  updates=updates, features=features, epoch=epoch)
    status.update(dict(zip(STATE_FIELDS, values)) if current else dict.fromkeys(STATE_FIELDS))
    return status


class LiveVio:
    """One estimator per epoch. None skips the camera; a black frame still runs KLT."""

    def __init__(self, exe, config, logs):
        self.exe = str(Path(exe).resolve())
        self.config = str(Path(config).resolve())
        self.logs = Path(logs)
        self.logs.mkdir(parents=True, exist_ok=True)
        self.epoch = -1
        self.process = self.stream = None
        self.reset()

    def _reply(self):
        pipe = self.process.stdout
        if not select.select([pipe], [], [], 30)[0]:
            raise TimeoutError(f"OpenVINS timed out, check {self.logs}")
        line = pipe.readline()
        if not line:
            raise RuntimeError(f"OpenVINS closed output, check {self.logs}")
        return line

    def reset(self):
        self.close()
        self.epoch += 1
        self.lastTime = -1.
        folder = self.logs / f"epoch-{self.epoch:03d}"
        folder.mkdir()
        try:
            with (folder / "openvins.log").open("xb") as log:
                self.process = subprocess.Popen([self.exe, self.config], stdin=subprocess.PIPE,
                                                stdout=subprocess.PIPE, stderr=log)
            if self._reply() != b"ready\n":
                raise RuntimeError(f"OpenVINS handshake failed, check {folder}")
            self.stream = (folder / "states.jsonl").open("x", buffering=1)
        except BaseException:
            self.close()
            raise

    def feed(self, t, gray, imu):
        if self.process is None:
            raise RuntimeError("OpenVINS is closed")
        t = float(t)
        packet = encodePacket(t, gray, imu, self.lastTime)
        try:
            self.process.stdin.write(packet)
            self.process.stdin.flush()
            state = decodeState(self._reply(), t, self.epoch)
            self.lastTime = t
            self.stream.write(json.dumps(dict(state, image=gray is not None, imu=len(imu)),
                                         allow_nan=False) + "\n")
            return state
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.stream:
            self.stream.close()
            self.stream = None
        process, self.process = self.process, None
        if process is None:
            return
        try:
            process.stdin.close()
        except BrokenPipeError:
            pass
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        finally:
            process.stdout.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-from", type=Path, required=True)
    parser.add_argument("--exe", type=Path, required=True)
    args = parser.parse_args()
    buildRunner(args.build_from, args.exe)


if __name__ == "__main__":
    main()
