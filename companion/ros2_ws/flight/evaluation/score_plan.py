"""按飞行时的任务和 PX4/Gazebo 记录复核航点。只在仿真进程退出后运行。"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from evaluation.rmuc2027_visits import audit_points, return_window, window_stats, course_and_clearance
from evaluation.rmuc2027_moving import crossingTimes, detectionStats, moving_stats
from evaluation.rmuc2027_verdict import classify, recorded_screens, screen_result, assess_attack, assess_observation, survey_gate


def main(batch, root, out=None):
    # 旧批次 audit_gz 仍以顶层模块名导入 rmuc2027_sih_audit。
    sys.path.append(str(Path(__file__).resolve().parents[1]/"evaluation"))
    sys.path.insert(0, str(batch))
    import grade
    path = root/'WP'
    out = out if out is not None else root/'score'
    plan = grade.load(root/'plan.json')
    out.mkdir(parents=True, exist_ok=False)
    from evaluation.deck_audit import gradeDeck
    row = gradeDeck(grade,path,out,plan)
    row["tmf_size"] = plan.get("tmf_size",32)
    ok, visits, phase, events = False, [], {}, []
    try:
        events = grade.load(path/'events.json', [])
        track = grade.read(path/'track.csv')
        phase = {name:t for t, name, _ in events}
        ok, visits = audit_points(plan['points'], events, track)
        frames = {float(r['vio_stamp']) for r in grade.read(path/'inputs.csv')}
        window_stats(row, phase, track, frames)
        course_and_clearance(row, plan, track, events)
        if plan.get('moving'):
            moving_stats(row, path, plan, events)
        start, _ = return_window(phase)
        if start is not None:
            grade.tag_score(track, np.array([float(r['t']) for r in track]),
                            dict(phase, back_entry=start), row)
    except (OSError, TypeError, KeyError, ValueError, OverflowError) as exc:
        row['grade_error'] = ' | '.join(filter(None, [row.get('grade_error'), f'waypoints {exc}']))
    (out/'visits.json').write_text(json.dumps(visits, indent=2, allow_nan=False))
    classify(row, plan, phase, ok, visits)
    if plan.get('attack'):
        assess_attack(row, plan, phase, track, path, out)
    else:
        photos = assess_observation(row, plan, phase, visits, path, out)
        if plan.get('observe'):
            survey_gate(row, path, events, visits, plan['observe'], photos)
    for key, value in row.items():
        if isinstance(value, (bool, np.bool_, np.integer)):
            row[key] = int(value)
        elif isinstance(value, (float, np.floating)):
            row[key] = round(float(value), 8) if math.isfinite(value) else None
    csv_file = out/'summary.csv'
    tmp = csv_file.with_suffix('.tmp')
    with tmp.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=row)
        writer.writeheader()
        writer.writerow(row)
    tmp.rename(csv_file)
    print('WP', *(f'{k}={row.get(k)}' for k in
          'wp_reached wp_ok wp_max_xy_m cad px4_ok tag_ok relocked vio_ok success lift_to_disarm_s error grade_error'.split()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('root', type=Path)
    parser.add_argument('--out', type=Path, help='新评分目录，默认使用架次根目录下的 score')
    args = parser.parse_args()
    main(args.batch, args.root, args.out)
