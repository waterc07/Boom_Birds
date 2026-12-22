"""离线按曝光顺序回放盲解，封存选择后再用真值评分。"""
import argparse
from collections import Counter, defaultdict
import csv
from itertools import combinations, product
import json
import math
from pathlib import Path
import numpy as np

from navigation.rmuc2027_global import mirror, wrap
from evaluation.rmuc2027_global_eval import classify

ORDERS = {'baseline': (0, 1, 7), 'tight': (0, 1, 7),
          'three': (0, 1, 2), 'active': tuple(range(8))}
TURN_KEYS = [f'{i}{j}' for i, j in combinations(range(8), 2)]


def readUnique(records):
    indexed = {}
    for row in records:
        key = row['id']
        if key in indexed:
            raise ValueError(f'duplicate record {key}')
        indexed[key] = row
    return indexed


def jsonRows(paths):
    for path in paths:
        with path.open() as stream:
            for line in stream:
                yield json.loads(line)


def angleBetween(turns, a, b):
    if a == b:
        return 0.
    if b < a:
        return -angleBetween(turns, b, a)
    return float(wrap(float(turns[f'{a}{b}'])))


def previousPair(views, angle):
    # 固定原 0°、+45°、−45° 的 (0,1) → (0,2) → (1,2) 顺序与门限。
    j = len(views)-1
    if not views[j]['ok']:
        return None
    for i in range(j):
        if views[i]['ok']:
            d = np.subtract(views[j]['pose'], views[i]['pose'])
            if (np.linalg.norm(d[:2]) <= .18 and abs(d[2]) <= .18 and
                    abs(wrap(d[3]-angle(i, j))) <= .126):
                return i, j
    return None


def choose(frames, turns, order, policy):
    seen = []
    pair = None
    for k in order:
        view = frames[k]
        # 与 locate 一致。被拒坐标和样本编号不进入控制策略。
        seen.append({**view, 'pose': view['pose'] if view['ok'] else None})
        seen[-1].pop('id', None)
        if len(seen) < 2:
            continue
        def angle(i, j):
            if not (0 <= i < len(seen) and 0 <= j < len(seen)):
                raise IndexError('unobserved turn')
            return angleBetween(turns, order[i], order[j])
        match = policy(seen, angle)
        if match is not None:
            a, b = match
            if not (0 <= a < b == len(seen)-1 and seen[a]['ok'] and seen[b]['ok']):
                raise ValueError('pair must use accepted frames including latest')
            pair = f'{order[a]}{order[b]}'
            break
    used = order[:len(seen)]
    # 按策略实际消费的帧累计 inspectFrame 时间。未计入转向、读盘、初始化。
    turnDeg = 45*sum(min(abs(b-a), 8-abs(b-a)) for a, b in zip(used, used[1:]))
    return dict(views=pair, pose=seen[-1]['pose'] if pair else None, last=used[-1],
                count=len(seen), turnDeg=turnDeg, reason=[v['reason'] for v in seen],
                elapsedMs=sum(v['elapsedMs'] for v in seen))


def vote(args):
    from navigation.rmuc2027_active_scan import selectPair
    with args.turns.open() as stream:
        rows = csv.DictReader(stream)
        if rows.fieldnames != ['id', *TURN_KEYS]:
            raise ValueError('expected relative angles only')
        turns = readUnique(rows)
    observed = readUnique(jsonRows(args.inputs))
    expected = {f'{k}{i}' for k in turns for i in range(8)}
    if not turns or expected != observed.keys():
        raise ValueError('incomplete views')
    for v in observed.values():
        if (v['ok'] != (v['reason']=='ok') or not math.isfinite(v['elapsedMs'])
                or v['elapsedMs'] < 0 or v['ok'] and v['pose'] is None):
            raise ValueError('malformed blind result')
    with args.out.open('x') as stream:
        for key, measured in turns.items():
            if not all(math.isfinite(float(measured[k])) for k in TURN_KEYS):
                raise ValueError('invalid relative turn')
            frames = [observed[f'{key}{i}'] for i in range(8)]
            result = {'id': key}
            for method, order in ORDERS.items():
                result[method] = choose(frames, measured, order, previousPair if method=='baseline' else selectPair)
            print(json.dumps(result, allow_nan=False), file=stream)


def checkTruth(samples):
    pairs = defaultdict(list)
    for row in samples.values():
        pose = np.asarray([row[k] for k in ('x','y','z','yaw','pitch','roll')], float)
        band = int(row['band'])
        if not (0 <= band <= 3 and .45+.625*band <= pose[2] < .45+.625*(band+1)):
            raise ValueError('height band mismatch')
        pairs[row['pair']].append(pose)
    for pair in pairs.values():
        if len(pair) != 2 or not np.allclose(pair[0], mirror(pair[1]), rtol=0., atol=1.e-9):
            raise ValueError('invalid symmetric pair')


def evaluate(truth, item, method):
    x, y, z, yaw, pitch, roll = [float(truth[c]) for c in ('x','y','z','yaw','pitch','roll')]
    dot = -math.cos(pitch)*(x*math.cos(yaw)+y*math.sin(yaw))
    target = np.array([x, y, z, wrap(yaw+math.pi/4*item['last']), pitch, roll])
    result, xyz, xy, rotation = classify(target, item['pose'])
    opposite = item['pose'] is not None and item['pose'][0]*x < 0
    return dict(id=truth['id'], pair=truth['pair'], method=method, band=int(truth['band']),
                side='X+' if x>0 else 'X-', direction='in' if dot>0 else 'out',
                result=result if result != 'none' else 'reject', opposite=opposite,
                views=item['views'] or 'none', count=item['count'], turnDeg=item['turnDeg'],
                pureTurnS=math.radians(item['turnDeg'])/1.55, elapsedMs=item['elapsedMs'],
                xyz_m=xyz, xy_m=xy, yaw_deg=rotation,
                reasons=','.join(item['reason']))


def stats(rows, field):
    values = [r[field] for r in rows]
    if not values:
        return None
    return dict(zip(('mean','median','p95','max'),
                    np.r_[np.mean(values),np.percentile(values,[50,95,100])].round(6).tolist()))


def summarize(rows):
    n = len(rows)
    results = Counter(r['result'] for r in rows)
    groups = defaultdict(list)
    for r in rows:
        groups[r['pair']].append(r['result'])
    accepted = [r for r in rows if r['result'] != 'reject']
    wrong = results['other']+results['mirror']
    return dict(n=n, correct=results['correct'], reject=results['reject'], wrong=wrong,
                mirror=results['mirror'], opposite=sum(r['opposite'] for r in rows),
                wrongPct=100*wrong/n, wrongPerAcceptedPct=100*wrong/len(accepted) if accepted else None,
                correctPct=100*results['correct']/n, rejectPct=100*results['reject']/n,
                correctPerPair=Counter(g.count('correct') for g in groups.values() if len(g)==2),
                ms=stats(rows,'elapsedMs'), acceptedMs=stats(accepted,'elapsedMs'),
                xyz=stats(accepted,'xyz_m'), xy=stats(accepted,'xy_m'), yaw=stats(accepted,'yaw_deg'),
                frames=stats(rows,'count'), turnDeg=stats(rows,'turnDeg'), pureTurnS=stats(rows,'pureTurnS'),
                byFrame=Counter(r['count'] for r in accepted),
                reasons=Counter(c for r in rows for c in r['reasons'].split(',')))


def writeCsv(path, rows):
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def score(args):
    votes = readUnique(jsonRows([args.votes]))
    with args.truth.open() as source:
        samples = readUnique(csv.DictReader(source))
    if not samples or samples.keys() != votes.keys():
        raise ValueError('incomplete votes')
    checkTruth(samples)
    details, coverage, summary = [], [], {}
    for method in ORDERS:
        trial = [evaluate(t, votes[k][method], method) for k, t in samples.items()]
        details.extend(trial)
        for side, direction, band in product(('all','X+','X-'), ('all','in','out'), ('all',0,1,2,3)):
            group = [r for r in trial if side in ('all',r['side']) and direction in ('all',r['direction'])
                     and band in ('all',r['band'])]
            if not group:
                continue
            statsByGroup = summarize(group)
            if side == 'all' and band == 'all':
                summary.setdefault(method, {})[direction] = statsByGroup
            entry = dict(method=method, side=side, direction=direction, band=band)
            for name in ('n','correct','reject','wrong','mirror','opposite','correctPct','rejectPct',
                         'wrongPct','wrongPerAcceptedPct'):
                entry[name] = statsByGroup[name]
            for name in ('ms','frames','turnDeg','pureTurnS','xyz','xy','yaw'):
                for metric in ('mean','median','p95','max'):
                    entry[name+'_'+metric] = (statsByGroup[name] or {}).get(metric)
            coverage.append(entry)
    results = {(r['id'],r['method']): r['result'] for r in details}
    summary['transitions'] = {m:Counter(results[k,'baseline']+'->'+results[k,m] for k in samples)
                              for m in ('tight','three','active')}
    args.out.mkdir()
    writeCsv(args.out/'summary.csv', details)
    writeCsv(args.out/'coverage.csv', coverage)
    with (args.out/'summary.json').open('x') as stream:
        json.dump(summary, stream, allow_nan=False, indent=2)
    for method in ORDERS:
        for direction, v in summary[method].items():
            print(method,direction,v['n'],v['correct'],v['reject'],v['wrong'],v['mirror'],v['ms'],v['xyz'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(required=True)
    replay = sub.add_parser('vote')
    replay.add_argument('--turns', required=True, type=Path)
    replay.add_argument('--out', required=True, type=Path)
    replay.add_argument('inputs', type=Path, nargs='+')
    replay.set_defaults(run=vote)
    audit = sub.add_parser('score')
    audit.add_argument('--votes', required=True, type=Path)
    audit.add_argument('--truth', required=True, type=Path)
    audit.add_argument('--out', required=True, type=Path)
    audit.set_defaults(run=score)
    args = parser.parse_args()
    args.run(args)
