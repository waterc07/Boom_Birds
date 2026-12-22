"""27UC 离线回库。只读融合轨迹，检查重定位门槛、估计坐标系下的返程和静态地形。

python3 rmuc2027_return.py BATCH --case reset --out DIRECTORY
输入 BATCH/fused/reset/track.csv 中的 t,x,y,z,yaw,epoch,valid,anchor。
t 为秒，yaw 为度，位置为场地系 m，anchor 仅标记当前帧的地图观测。
BATCH/C/poses.csv 仅用于评分。无 PX4 接口，不生成起降指令。
"""
import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from mission.rmuc2027_flight_samples import HOME, ROUTES


MESHES = (Path(__file__).resolve().parents[2] /
          "src/boom_birds_sim/assets/rmuc2027/models/rmuc2027_terrain/meshes")
MAX_AGE = .20
HOME_XYZ = np.array(HOME[:3])
RADIUS = .17
HALF_HEIGHT = .10
OUTAGES = {
    "reset": ("C", 14., 15.), "moving_reset": ("C", 6., 7.),
    "E_reset": ("E", 14., 15.),
    "black": ("C", 14.4, 15.), "black_reset": ("C", 14.4, 15.),
}


def wrap(degrees):
    return (degrees + 180.) % 360. - 180.


@dataclass
class Fix:
    t: float
    xyz: np.ndarray
    yaw: float
    epoch: str
    valid: bool
    anchor: bool


class ReturnGate:
    """换代或断流后废止旧授权。仅支持原地等待重定位，不外推失效期间的位姿。"""

    def __init__(self):
        self.lastTime = None
        self.latestEpoch = 0
        self.lastGood = None
        self.ready = False
        self.pending = []
        self.trail = [HOME_XYZ]

    def _hold(self, reason):
        self.ready = False
        self.pending.clear()
        return reason

    def update(self, fix, now):
        if (not np.isfinite([fix.t, now]).all() or
                (self.lastTime is not None and fix.t <= self.lastTime)):
            return self._hold("clock")
        gap = self.lastTime is not None and fix.t - self.lastTime > MAX_AGE + 1.e-6
        self.lastTime = fix.t
        if not 0 <= now - fix.t <= MAX_AGE:
            return self._hold("stale")
        if not fix.epoch.isdecimal():
            return self._hold("invalid")
        epoch = int(fix.epoch)
        if epoch < self.latestEpoch:
            return self._hold("old_epoch")
        self.latestEpoch = epoch
        if not fix.valid or not np.isfinite([*fix.xyz, fix.yaw]).all():
            return self._hold("invalid")
        prev = self.pending[-1] if self.pending else self.lastGood
        if gap or (prev and fix.epoch != prev.epoch):
            self._hold("discontinuity")
        if self.ready or self.pending:
            dt = fix.t - prev.t
            if (np.linalg.norm(fix.xyz - prev.xyz) > .20 + 3.5 * dt or
                    abs(wrap(fix.yaw - prev.yaw)) > 10. + 150. * dt):
                return self._hold("jump")
        if not self.ready:
            if self.lastGood is not None and fix.t - self.lastGood.t > 8.:
                return self._hold("hold_expired")
            if not self.pending:
                # 本组从已知停机板上空启动。失效后只接受同一区域的新地图约束。
                if self.lastGood is None:
                    if (epoch != 0 or np.linalg.norm(fix.xyz - HOME_XYZ) > .50 or
                            abs(wrap(fix.yaw-HOME[3])) > 20.):
                        return "no_origin"
                else:
                    if not fix.anchor:
                        return "no_anchor"
                    if (np.linalg.norm(fix.xyz - self.lastGood.xyz) > 1. or
                            abs(wrap(fix.yaw - self.lastGood.yaw)) > 25.):
                        return "outside_hold"
            self.pending.append(fix)
            if len(self.pending) < 3 or fix.t - self.pending[0].t < .12:
                return "confirming"
            self.pending.clear()
            self.ready = True
        self.lastGood = fix
        if np.linalg.norm(fix.xyz - self.trail[-1]) >= .25:
            self.trail.append(fix.xyz.copy())
        return "ready"

    def route(self, now):
        if not self.ready or not 0 <= now - self.lastGood.t <= MAX_AGE:
            return None
        return np.vstack([self.lastGood.xyz, *self.trail[::-1]])


class Terrain:
    """沿折线每 4 cm 检查一只圆柱。半径、上下边界均增加半个采样间距。"""

    def __init__(self, triangles):
        tri = np.asarray(triangles, dtype=float)
        if tri.ndim != 3 or tri.shape[1:] != (3, 3) or not np.isfinite(tri).all():
            raise ValueError("invalid collision mesh")
        # 超出包围球半径 0.5 m 的大面另查，不能用最近顶点代替面内检查。
        centers = tri.mean(1)
        small = np.max(np.sum((tri - centers[:, None])**2, axis=2), axis=1) <= .25
        self.index = cKDTree(centers[small])
        self.small = tri[small]
        self.large = tri[~small]
        self.largeLo = self.large.min(1)
        self.largeHi = self.large.max(1)

    @classmethod
    def arena(cls):
        files = sorted(MESHES.glob("collision_*.stl"))
        if len(files) != 34:
            raise ValueError("expected 34 terrain collision meshes")
        fmt = [("normal", "<3f4"), ("vertices", "<f4", (3, 3)), ("mask", "<u2")]
        groups = []
        for file in files:
            n = int(np.fromfile(file, offset=80, count=1, dtype="<u4")[0])
            group = np.fromfile(file, offset=84, dtype=fmt)["vertices"]
            if len(group) != n:
                raise ValueError(file)
            groups.append(group)
        return cls(np.concatenate(groups))

    def firstBlocked(self, path):
        path = np.asarray(path, dtype=float)
        if path.ndim != 2 or path.shape[1] != 3 or not len(path) or not np.isfinite(path).all():
            raise ValueError("invalid path")
        if len(path) == 1:
            path = np.repeat(path, 2, axis=0)
        for i, (start, end) in enumerate(zip(path, path[1:])):
            length = np.linalg.norm(end-start)
            n = max(1, math.ceil(length / .04))
            radius, h = RADIUS + length/(2*n), HALF_HEIGHT + length/(2*n)
            near = self.index.query_ball_point(.5*(start + end), .5*length + .5 + math.hypot(radius, h))
            pad = np.array([radius, radius, h])
            big = np.all((self.largeLo <= np.maximum(start, end)+pad) &
                         (self.largeHi >= np.minimum(start, end)-pad), axis=1)
            faces = np.concatenate((self.small[near], self.large[big]))
            lo, hi = faces.min(1), faces.max(1)
            for p in np.linspace(start, end, n+1):
                # 额外跨格板 300×300×12 mm，包围圆检查。
                if abs(p[2]-1.806) <= h+.0065 and np.linalg.norm(p[:2]-HOME_XYZ[:2]) <= .213+radius:
                    return i
                q = faces[np.all((lo <= p+pad) & (hi >= p-pad), axis=1), :, :2] - p[:2]
                if not len(q):
                    continue
                edge = np.roll(q, -1, axis=1) - q
                u = np.clip(-(q*edge).sum(2) / np.maximum(1.e-16, (edge*edge).sum(2)), 0., 1.)
                d2 = ((q + u[:, :, None]*edge)**2).sum(2)
                cross = q[:, :, 0]*edge[:, :, 1] - q[:, :, 1]*edge[:, :, 0]
                if d2.min() <= radius**2 or (cross.min(1) > 0.).any() or (cross.max(1) < 0.).any():
                    return i
        return None


def homeScore(pose):
    xy = float(np.linalg.norm(pose[:2] - HOME_XYZ[:2]))
    z = float(abs(pose[2] - HOME_XYZ[2]))
    yaw = float(abs(wrap(pose[3] - HOME[3])))
    return dict(xy_m=xy, z_m=z, yaw_deg=yaw, in_window=xy <= .10 and z <= .08 and yaw <= 8.)


def follow(route, yaw):
    """估计系下 20 Hz 速度反馈，理想速度响应，末点只尝试交接到下视。"""
    p = route[0].copy()
    dt = .05
    out = [[*p, yaw]]
    target = 1
    for _ in range(1200):
        if target < len(route)-1 and np.linalg.norm(route[target] - p) < .08:
            target += 1
        delta = route[target] - p
        v = delta * min(3., 1./max(1.e-8, np.linalg.norm(delta)))
        v[2] = np.clip(v[2], -.35, .35)
        p += v*dt
        yaw += np.clip(2.*wrap(HOME[3]-yaw), -60., 60.)*dt
        out.append([*p, yaw])
        if (target == len(route)-1 and np.linalg.norm(HOME_XYZ-p) < .025
                and abs(wrap(HOME[3]-yaw)) < 2.):
            return np.array(out)
    return None


def frozenFrame(estimate, startTruth):
    """运行结束后评分。锁定启动时场地系平移和航向残差，保留其对后续位移的影响。"""
    angle = startTruth[3] - estimate[0, 3]
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    actual = estimate.copy()
    actual[:, :3] = startTruth[:3] + (estimate[:, :3]-estimate[0, :3]) @ np.array(
        [[c, s, 0.], [-s, c, 0.], [0., 0., 1.]])
    actual[:, 3] += angle
    return actual


def parseFix(row):
    valid = row["valid"] == "1"
    xyz = np.array([float(row[k]) for k in "xyz"]) if valid else np.full(3, np.nan)
    return Fix(float(row["t"]), xyz, float(row["yaw"]) if valid else np.nan,
               row["epoch"], valid, row["anchor"] == "1")


def replay(track, case, out):
    gate = ReturnGate()
    if case in OUTAGES:
        _, request, resume = OUTAGES[case]
    else:
        request = ROUTES[case][{"A": 2, "D": 4}.get(case, 3)][0]
    result = dict(case=case, request_s=request, decision="inhibited")
    route = None
    fix = None
    priorEpoch = None
    interrupted = False
    with (out/"gate.csv").open("x") as f:
        log = csv.writer(f)
        log.writerow("t epoch valid anchor gate".split())
        for fix in track:
            status = gate.update(fix, fix.t)
            log.writerow([fix.t, fix.epoch, int(fix.valid), int(fix.anchor), status])
            if fix.t < result["request_s"]:
                if gate.ready:
                    priorEpoch = fix.epoch
                continue
            if case in OUTAGES:
                interrupted |= not gate.ready
                if fix.t < resume or priorEpoch is None:
                    continue
                if fix.epoch == priorEpoch and (case != "black" or not interrupted):
                    continue
            elif fix.t - result["request_s"] > 1.e-5:
                continue
            if route is None and gate.ready:
                route = gate.route(fix.t)
                result.update(decision="candidate", release_s=fix.t,
                              epoch=fix.epoch, start_yaw_deg=fix.yaw)
    if fix is None:
        raise ValueError("empty track")
    result["endpoint_est"] = homeScore(np.r_[fix.xyz, fix.yaw]) if gate.ready else None
    result["endpoint_t"] = fix.t
    return result, route


def evaluate(root, case, terrain, out, method="fused"):
    out.mkdir()
    with (root/method/case/"track.csv").open() as f:
        report, route = replay(map(parseFix, csv.DictReader(f)), case, out)
    report["method"] = method
    flown = None
    if route is not None:
        np.savetxt(out/"route.csv", route, delimiter=",", header="x,y,z", comments="")
        report["route_block"] = terrain.firstBlocked(route)
        if report["route_block"] is not None:
            report["decision"] = "blocked"
        else:
            flown = follow(route, report["start_yaw_deg"])
            if flown is not None and terrain.firstBlocked(flown[:, :3]) is None:
                report.update(decision="tag_acquire", duration_s=.05*(len(flown)-1),
                              estimated=homeScore(flown[-1]))
            else:
                report["decision"] = "timeout" if flown is None else "corner_block"
    # 以下仅评分，不参与决策、路径生成或反馈。
    source = OUTAGES[case][0] if case in OUTAGES else case
    with (root/source/"poses.csv").open() as f:
        truth = {round(float(r["t"]), 6): np.array([float(r[k]) for k in ("x", "y", "z", "yaw")])
                 for r in csv.DictReader(f)}
    report["endpoint_truth"] = homeScore(truth[round(report["endpoint_t"], 6)])
    if report["decision"] == "tag_acquire":
        actual = frozenFrame(flown, truth[round(report["release_s"], 6)])
        block = terrain.firstBlocked(actual[:, :3])
        report.update(frozen=homeScore(actual[-1]), frozen_block=block,
                      reached=(block is None and homeScore(actual[-1])["in_window"]))
        np.savetxt(out/"feedback.csv", np.column_stack((np.arange(len(flown))*.05, flown, actual)),
                   delimiter=",", header="dt,x,y,z,yaw,actual_x,actual_y,actual_z,actual_yaw", comments="")
    with (out/"summary.json").open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    parser.add_argument("--case", choices=[*ROUTES, *OUTAGES], nargs="+", required=True)
    parser.add_argument("--method", choices=["fused", "pure"], default="fused")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    arena = Terrain.arena()
    args.out.mkdir(parents=True, exist_ok=True)
    for name in args.case:
        print(json.dumps(evaluate(args.batch, name, arena, args.out/name, args.method), allow_nan=False))
