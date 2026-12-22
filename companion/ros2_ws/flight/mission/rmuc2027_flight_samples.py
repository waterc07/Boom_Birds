"""Generate timed FLU specific force and camera poses for the 27UC mono replay."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HOME = (1.03237595, 1.03237595, 2.1448983, 135.)
ENTRY = (-1.4, 4., 2.34, 170.)
WEST = (-8., 4., 1.72, 246.)
# 旧 SIH 制动回归用的任务输入。网页任务直接读取计划中的航点。
BRAKE_POINTS = {"west": (-7.8, 4.), "east": (4., 4.), "short": ENTRY[:2]}
IMU_HZ = 300
VIDEO_HZ = 15
ROUTES = {
    'A': [(0, HOME), (4, HOME), (8, ENTRY), (12, HOME), (13, HOME)],
    'B': [(0, HOME), (4, HOME), (8, ENTRY), (14, (5.6, 4., 2.66, 219.)),
          (20, ENTRY), (24, HOME), (25, HOME)],
    'C': [(0, HOME), (4, HOME), (8, ENTRY), (14, WEST), (19, WEST),
          (25, ENTRY), (29, HOME), (30, HOME)],
    'D': [(0, HOME), (4, HOME), (8, (-1.4, 4., 2.34, 177.)),
          (14, (-8., 4., 1.85, 221.)), (19, (-8., -.8, 1.75, 295.)),
          (24, (-8., 4., 2.24, 355.)), (30, (-1.4, 4., 2.14, 331.)),
          (34, (*HOME[:3], 318.)), (40, HOME), (41, HOME)],
    'E': [(0, HOME), (4, HOME), (8, ENTRY), (14, WEST), (19, WEST),
          (25, ENTRY), (29, HOME), (30, HOME)],
}


def flight(knots, seed):
    t = np.arange(knots[-1][0] * IMU_HZ + 1) / IMU_HZ
    state = np.empty((len(t), 4))
    accel = np.empty((len(t), 3))
    for (start, left), (end, right) in zip(knots, knots[1:]):
        sel = (t >= start) & (t <= end)
        u = (t[sel, None] - start) / (end - start)
        d = np.subtract(right, left)
        # Zero velocity, acceleration and jerk at every dwell.
        state[sel] = left + u**4 * (35 - 84*u + 70*u**2 - 20*u**3) * d
        accel[sel] = 420 * u**2 * (1-u)**2 * (1-2*u) * d[:3] / (end - start)**2
    specific = accel + [0, 0, 9.8]
    yaw = np.deg2rad(state[:, 3])
    local = Rotation.from_euler('z', yaw).inv().apply(specific)
    pitch = np.arctan2(local[:, 0], local[:, 2])
    roll = -np.arctan2(local[:, 1], np.hypot(local[:, 0], local[:, 2]))
    angles = np.stack((yaw, pitch, roll), axis=1)
    rot = Rotation.from_euler('ZYX', angles)
    delta = (rot[:-1].inv() * rot[1:]).as_rotvec() * IMU_HZ
    rates = np.vstack((delta[0], (delta[:-1] + delta[1:]) * .5, delta[-1]))
    raw = np.column_stack((rates, rot.inv().apply(specific)))
    rng = np.random.default_rng(seed)
    drift = np.cumsum(rng.standard_normal(raw.shape), axis=0)
    raw += drift * ([.00001]*3 + [.0002]*3) / np.sqrt(IMU_HZ)
    raw += rng.standard_normal(raw.shape) * ([3.90267e-5]*3 + [.000306789]*3) * np.sqrt(IMU_HZ)
    return t, np.column_stack((state[:, :3], np.rad2deg(angles))), raw


def generate(root, routes):
    for i, (route, knots) in enumerate(ROUTES.items()):
        if route not in routes:
            continue
        out = root / route
        out.mkdir()
        t, pose, imu = flight(knots, 20261220 + (2 if route == 'E' else i))
        np.savetxt(out/'imu.csv', np.column_stack((t, imu)), fmt='%.10f', delimiter=',',
                   header='t,wx,wy,wz,ax,ay,az', comments='')
        with (out/'frames.csv').open('x') as frames, (out/'poses.csv').open('x') as truth:
            fc, pc = csv.writer(frames), csv.writer(truth)
            fc.writerow(['t', 'file'])
            pc.writerow(['id', 't', 'x', 'y', 'z', 'yaw', 'pitch', 'roll'])
            render = {}
            for j in range(0, len(t), IMU_HZ // VIDEO_HZ):
                key = tuple(pose[j].round(9))
                name = render.setdefault(key, f'{route}{len(render):04d}')
                fc.writerow([f'{t[j]:.9f}', f'rgb/{name}.png'])
                pc.writerow([name, f'{t[j]:.9f}', *pose[j]])
        (out/'reference.csv').write_text('id\n')
        (out/'render.txt').write_text('\n'.join(render.values())+'\n')
        print(route, len(t), len(render), np.linalg.norm(np.diff(pose[:, :3], axis=0), axis=1).sum())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--routes', nargs='+', choices=ROUTES, default=list(ROUTES))
    args = parser.parse_args()
    generate(args.root, args.routes)
