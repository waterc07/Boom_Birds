"""Compare the accepted output against the generator only after replay."""
import argparse
import csv
from pathlib import Path

import numpy as np


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def compare(frames, result):
    truth = rows(frames/'poses.csv')
    track = rows(result/'track.csv')
    if len(truth) != len(track):
        raise ValueError(f'incomplete {result}')
    values = []
    for expected, actual in zip(truth, track):
        t = float(actual['t'])
        assert abs(float(expected['t'])-t) < 1e-6
        pos = np.array([float(expected[k]) for k in 'xyz'])
        val = np.array([float(actual[k]) for k in 'xyz'])
        yaw = abs((float(actual['yaw'])-float(expected['yaw'])+180) % 360 - 180)
        valid = int(actual['valid'])
        assert bool(valid) == (np.isfinite(val).all() and np.isfinite(yaw))
        error = np.linalg.norm((pos-val)[:2])
        values.append([t, *pos, float(expected['yaw']), *val, float(actual['yaw']),
                       valid, int(actual['anchor']), error, abs(pos[2]-val[2]), yaw,
                       int(valid and error <= .5 and yaw <= 5)])
    return np.array(values)


def stat(arr):
    # Missing samples also count against coverage. Endpoints are frame instants.
    usable = arr[arr[:, 9] == 1]
    gaps = np.flatnonzero(np.r_[True, arr[:, 9] == 1, True])
    err, height, yaw = usable[:, 11:14].T
    def quant(a, q):
        return float(np.percentile(a, q)) if len(a) else None
    n = len(arr)
    return dict(n=n, valid=len(usable), good=int(arr[:, 14].sum()),
                bad=int(len(usable)-arr[:, 14].sum()), fixes=int(arr[:, 10].sum()),
                coverage=len(usable)/n, pass_rate=arr[:, 14].mean(),
                xy50=quant(err, 50), xy95=quant(err, 95), xymax=quant(err, 100),
                z95=quant(height, 95), yaw95=quant(yaw, 95), yawmax=quant(yaw, 100),
                rmse=float(np.sqrt(np.mean(err**2))) if len(err) else None,
                first=float(usable[0, 0]) if len(err) else None,
                gap=(np.diff(gaps).max()-1)/15,
                final_xy=arr[-1, 11] if arr[-1, 9] else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('groups', nargs='+', help='frames:VIO experiment')
    parser.add_argument('--methods', nargs='+', default=['pure', 'fused'])
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    result = []
    args.out.mkdir(parents=True)
    for group in args.groups:
        route, key = (group.split(':') if ':' in group else [group, group])
        for name in args.methods:
            path = args.batch/name/key
            arr = compare(args.batch/route, path)
            np.savetxt(args.out/f'{name}_{key}.csv', arr, delimiter=',', fmt='%.8f', comments='',
                       header='t,x,y,z,yaw,ex,ey,ez,eyaw,valid,anchor,xy_error,z_error,yaw_error,good')
            for label, part in [('all', arr), ('mission', arr[arr[:, 0]>=4])]:
                data = stat(part)
                result.append(dict(test=key, method=name, portion=label, **data))
                if label=='mission':
                    print(key, name, *(round(data[k], 4) if data[k] is not None else '-'
                                       for k in ['valid','n','good','fixes','xy95','xymax','yaw95','gap','final_xy']))
    with (args.out/'summary.csv').open('x') as stream:
        writer = csv.DictWriter(stream, list(result[0]))
        writer.writeheader()
        writer.writerows(result)


if __name__ == '__main__':
    main()
