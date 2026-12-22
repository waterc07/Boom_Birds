"""Replay OpenVINS and a local CAD correction. No route pose or reference images."""
import argparse
import csv
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from perception.rmuc2027_edge_fit import EdgeMap
from mission.rmuc2027_flight_samples import HOME

NAN = float('nan')


def readRows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def radiansPose(row):
    q = [float(row[k]) for k in ('qx', 'qy', 'qz', 'qw')]
    angles = Rotation.from_quat(q).as_euler('ZYX')
    return np.r_[[float(row[k]) for k in 'xyz'], angles]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def poseDelta(local, reference):
    yaw = reference[3] - local[3]
    rot = Rotation.from_euler('z', yaw)
    return rot, reference[:3] - rot.apply(local[:3])


def fromLocal(local, transform):
    rot, shift = transform
    return np.r_[rot.apply(local[:3]) + shift,
                 wrap(local[3] + rot.as_rotvec()[2]), local[4:]]


def plausible(old, new, dt, speed=5.5, spin=2.25):
    return (0 < dt <= .34 and np.linalg.norm(new[:3]-old[:3]) <= .03+speed*dt
            and abs(wrap(new[3]-old[3])) <= .02+spin*dt)


def canRelock(last, before, age, anchorAge):
    # A previous pose may only seed a local search after a low-speed stop.
    if before is None or not (0 < age <= 8) or anchorAge > .75:
        return False
    dt = last[0]-before[0]
    return (.08 <= dt <= .35 and np.linalg.norm(last[1][:3]-before[1][:3]) < .35*dt
            and abs(wrap(last[1][3]-before[1][3])) < .25*dt)


def firstState(folder, epoch):
    return radiansPose(next(r for r in readRows(folder/str(epoch)/'states.csv')
                            if r['initialized']=='1' and r['x']))


def overlay(path, gray, fix):
    result = cv2.cvtColor(cv2.convertScaleAbs(gray, alpha=3), cv2.COLOR_GRAY2BGR)
    for pt, category in zip(*fix.matches):
        color = (35, 202, 249) if category else (223, 235, 22)
        cv2.circle(result, tuple(pt.astype(int)), 2, color, -1, cv2.LINE_AA)
    if not cv2.imwrite(str(path), result):
        raise OSError(path)


def validFix(fix):
    return (fix.ok and fix.count >= 60 and fix.lines >= 9 and fix.sigma < .065
            and fix.residual < 1.05 and np.isfinite(fix.update).all())


def relockEvidence(fix):
    """Confirm a reset only on tight registration of both classes of edge."""
    return (validFix(fix) and fix.residual < .65 and fix.sigma < .03
            and min(fix.markings, fix.structure) >= 45
            and np.linalg.norm(fix.update[:3]) < .05 and abs(fix.update[3]) < .008)


def competingYaw(edgeMap, gray, pose):
    # 0.3 deg at 10 m accounts for about half of a 10 cm handoff window.
    for offset in np.deg2rad([-1., 1.]):
        hypothesis = pose.copy()
        hypothesis[3] += offset
        for _ in range(2):
            other = edgeMap.register(gray, hypothesis, wide=True)
            if not validFix(other):
                break
            hypothesis[:4] += other.update
        if relockEvidence(other) and (abs(wrap(hypothesis[3]-pose[3])) > np.deg2rad(.3)
                                      or np.linalg.norm(hypothesis[:3]-pose[:3]) > .06):
            return True
    return False


def replay(frames, vio, out, edgeMap, seed, interval=5):
    times = readRows(frames/'frames.csv')
    samples = readRows(vio/'poses.csv')
    stamps = [round(float(row['t']), 6) for row in samples]
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError('nonmonotonic VIO')
    byTime = dict(zip(stamps, samples))
    out.mkdir(parents=True)
    lastAnchor = -np.inf
    nextFix = 0
    epoch, history, previous = -1, [], None
    transform, reference = None, None
    confirmations, needsLock = 0, False
    blocked = False
    with (out/'track.csv').open('x') as stream:
        writer = csv.writer(stream)
        writer.writerow('t x y z yaw pitch roll epoch valid anchor state support segments structure markings residual sigma dx dy dz dyaw'.split())
        for i, frame in enumerate(times):
            t = float(frame['t'])
            row = byTime.get(round(t, 6))
            empty = [t] + [NAN]*6
            if row is None:
                writer.writerow(empty+[epoch, 0, 0, 'wait_vio']+[0]*4+[NAN]*6)
                if needsLock:
                    confirmations = 0
                continue
            local = radiansPose(row)
            newEpoch = int(row['epoch'])
            if newEpoch != epoch:
                if epoch < 0 and newEpoch == 0:
                    reference = seed
                    startup = t
                elif (newEpoch == epoch+1 and edgeMap is not None and len(history) >= 4
                      and canRelock(history[-1], history[-4], t-history[-1][0],
                                    history[-1][0]-lastAnchor)):
                    reference = history[-1][1]
                    needsLock = True
                    expires = t + .8
                    restartTransform = None
                    confirmations = 0
                    history.clear()
                else:
                    blocked = True
                epoch = newEpoch
                previous = None
                if not blocked:
                    transform = poseDelta(firstState(vio, epoch), reference)
                    nextFix = i
                    restartTransform = transform
            if needsLock and t > expires:
                blocked = True
            if previous and not plausible(previous[1], local, t-previous[0]):
                # A camera outage can end without a process restart. Preserve the local frame
                # only for a recent stationary hold, and still require a new map lock.
                gap = t-previous[0]
                if (not blocked and not needsLock and .34 < gap <= 8 and edgeMap is not None
                        and len(history) >= 4 and canRelock(history[-1], history[-4], gap,
                                                          history[-1][0]-lastAnchor)
                        and np.linalg.norm(local[:3]-previous[1][:3]) < .35
                        and abs(wrap(local[3]-previous[1][3])) < .14):
                    needsLock = True
                    expires = t + .8
                    confirmations = 0
                    nextFix = i
                    restartTransform = transform
                    history.clear()
                else:
                    blocked = True
            previous = (t, local)
            if not np.isfinite(local).all():
                blocked = True
            if blocked:
                writer.writerow(empty+[epoch, 0, 0, 'no_reliable_prior']+[0]*4+[NAN]*6)
                continue
            prior = fromLocal(local, transform)
            fixStats = [0]*4+[NAN]*6
            anchor = 0
            state = 'vio'
            if edgeMap is not None and i >= nextFix:
                nextFix = i + (1 if needsLock else interval)
                gray = cv2.imread(str(frames/frame['file']), cv2.IMREAD_GRAYSCALE)
                if gray is None:
                    raise ValueError(frame['file'])
                fix = edgeMap.register(gray, prior, wide=needsLock or not history)
                delta = fix.update if fix.update is not None else np.full(4, NAN)
                fixStats = [fix.count, fix.lines, fix.structure, fix.markings, fix.residual,
                            fix.sigma, *delta[:3], np.rad2deg(delta[3])]
                if validFix(fix):
                    gain = .68 if needsLock else .52
                    prior[:4] += gain*delta
                    transform = poseDelta(local, prior)
                    if needsLock:
                        # Keep a tentative fit private until the same epoch has three strong matches.
                        uncorrected = fromLocal(local, restartTransform)
                        if (np.linalg.norm(prior[:3]-uncorrected[:3]) > .25
                                or abs(wrap(prior[3]-uncorrected[3])) > .05236):
                            blocked = True
                        confirmations = confirmations+1 if relockEvidence(fix) and not blocked else 0
                    if needsLock and confirmations >= 3 and competingYaw(edgeMap, gray, prior):
                        blocked = True
                        confirmations = 0
                    if not needsLock or confirmations >= 3:
                        lastAnchor = t
                        anchor = 1
                    state = 'fix'
                    if i % 15 < 5 or needsLock:
                        overlay(out/f'fit_{i:04d}.jpg', gray, fix)
                else:
                    confirmations = 0
                    state = 'weak' if fix.ok else fix.reason
            if needsLock and confirmations < 3:
                writer.writerow(empty+[epoch, 0, 0, 'confirm']+fixStats)
                continue
            if needsLock:
                state = 'relocked'
                needsLock = False
                nextFix = i+interval
            if edgeMap is not None and t-max(lastAnchor, startup) > 2.:
                writer.writerow(empty+[epoch, 0, 0, 'map_timeout']+fixStats)
                continue
            history.append((t, prior.copy()))
            writer.writerow([t, *prior[:3], np.rad2deg(wrap(prior[3])), *np.rad2deg(prior[4:]),
                             epoch, 1, anchor, state]+fixStats)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', required=True, type=Path)
    parser.add_argument('--vio', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--segments', type=Path)
    parser.add_argument('--ray-path', type=Path)
    parser.add_argument('--subset', choices=['both','structure','markings'], default='both')
    parser.add_argument('--home', nargs=4, type=float, default=HOME, metavar=('X','Y','Z','YAW_DEG'))
    args = parser.parse_args()
    cv2.setNumThreads(1)
    edgeMap = None
    if args.segments:
        if not args.ray_path:
            parser.error('--segments needs --ray-path')
        sys.path.insert(0, str(args.ray_path.resolve()))
        from raymap import Mesh
        edgeMap = EdgeMap(args.segments, Mesh(), args.subset)
    seed = np.array([*args.home[:3], np.deg2rad(args.home[3])])
    if not np.isfinite(seed).all():
        parser.error('nonfinite home')
    replay(args.frames, args.vio, args.output, edgeMap, seed)


if __name__ == '__main__':
    main()
