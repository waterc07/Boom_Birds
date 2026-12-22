#!/usr/bin/env python3
"""27UC mono OpenVINS restart from a navigator estimate."""

import argparse
import json
from pathlib import Path
import shlex
import struct
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

from perception.rmuc2027_live_vio import LiveVio, encodePacket


def buildRunner(tree, exe, realtime_tracks=False):
    """Use the same ROS2 and ArUco defines as the local OpenVINS build."""
    directory = tree / "build/ov_msckf/CMakeFiles/run_subscribe_msckf.dir"
    flags = {}
    for line in (directory / "flags.make").read_text().splitlines():
        key, _, value = line.partition(" = ")
        if key in {"CXX_DEFINES", "CXX_INCLUDES"}:
            flags[key] = shlex.split(value)
    if "-DROS_AVAILABLE=2" not in flags["CXX_DEFINES"]:
        raise ValueError("expected a ROS 2 OpenVINS runtime build")
    if realtime_tracks:
        flags["CXX_DEFINES"].append("-DBB_REALTIME_TRACKS")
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


def estimateVector(R_flu_to_world, vel_world):
    matrix = np.array(R_flu_to_world, dtype=float)
    velocity = np.array(vel_world, dtype=float)
    if (matrix.shape != (3, 3) or velocity.shape != (3,) or
            not np.isfinite(matrix).all() or not np.isfinite(velocity).all() or
            not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6) or
            not np.isclose(np.linalg.det(matrix), 1., atol=1e-6)):
        raise ValueError("expected a proper FLU-to-world rotation and a 3D velocity")
    return np.r_[Rotation.from_matrix(matrix).as_quat(), velocity]


def decodeTracks(raw, previous):
    """The tracker IDs are local to one process. Only pair adjacent camera frames."""
    tokens = raw.split()
    if len(tokens) % 3:
        raise RuntimeError("incomplete OpenVINS observations")
    points, tracks = {}, []
    for i in range(0, len(tokens), 3):
        key, u, v = int(tokens[i]), float(tokens[i+1]), float(tokens[i+2])
        if key < 0 or key in points or not (0 <= u < 640 and 0 <= v < 480):
            raise RuntimeError("invalid OpenVINS observation")
        points[key] = (u, v)
        tracks.append([key, u, v, *previous.get(key, ())])
    status = "tracking" if any(len(row) == 5 for row in tracks) else "initial" if tracks else "lost"
    return points, dict(tracks=tracks, lost_tracks=sorted(previous.keys()-points.keys()), track_status=status)


class SeedVio(LiveVio):
    """Cold-start normally. After a navigator reset only a new visual update is fresh."""

    def reset(self):
        self.pending = None
        self._previous = {}
        self._observations = {}
        super().reset()

    def _reply(self):
        line, marker, raw = super()._reply().partition(b"\ttracks")
        if marker:
            self._previous, self._observations = decodeTracks(raw, self._previous)
        else:
            self._previous = {}
            self._observations = dict(tracks=[], lost_tracks=[], track_status="legacy")
        return line

    def _feed(self, t, gray, imu, seeded=False):
        state = super().feed(t, gray, imu)
        if seeded or gray is None:
            self._previous = {}
            state.update(tracks=[], lost_tracks=[], track_status="seed" if seeded else "imu_only")
        else:
            state.update(self._observations)
        return state

    def resetFromEstimate(self, R_flu_to_world, vel_world):
        """The caller must supply its estimate at the next feed timestamp."""
        values = estimateVector(R_flu_to_world, vel_world)
        self.reset()
        self.pending = values

    def feed(self, t, gray, imu):
        if self.pending is None:
            return self._feed(t, gray, imu)
        if self.process is None:
            raise RuntimeError("OpenVINS is closed")
        t = float(t)
        boundary = np.asarray(imu, dtype=float)[-1:]
        encodePacket(t, None, boundary, self.lastTime)
        seed = self.pending
        folder = self.logs / f"epoch-{self.epoch:03d}"
        with (folder / "navigator.json").open("x") as file:
            json.dump(dict(t=t, q_xyzw=seed[:4].tolist(), velocity_world=seed[4:].tolist(),
                           position=[0., 0., 0.], gyro_bias=[0.]*3, accel_bias=[0.]*3), file)
        self.pending = None
        try:
            self.process.stdin.write(struct.pack("<dII7d", t, 0, 0, *seed))
            # The state already covers this time. Do not integrate the preceding
            # interval again or treat this image as evidence for its own pose.
            result = self._feed(t, None, boundary, seeded=True)
            if not result["current"] or result["fresh"] or result["updates"]:
                raise RuntimeError("invalid initialization reply")
            return result
        except BaseException:
            self.close()
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-from", type=Path, required=True)
    parser.add_argument("--exe", type=Path, required=True)
    parser.add_argument("--realtime-tracks", action="store_true",
                        help="match realtime seed covariance and export tracked pixels")
    args = parser.parse_args()
    buildRunner(args.build_from, args.exe, args.realtime_tracks)


if __name__ == "__main__":
    main()
