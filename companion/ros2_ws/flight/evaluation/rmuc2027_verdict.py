"""航次判定和观察记录复核。"""
import csv
import json
import math
import numpy as np
from mission.rmuc2027_plan import _normalize


def classify(row, plan, phase, ok, visits):
    requested, start = phase.get('rtl_requested'), phase.get('rtl_start')
    returning, contact = phase.get('wp_return'), row.get('touch_s')
    early = start is not None
    landed = bool(not row.get('grade_error') and
                  all(row.get(k) for k in ('cad_ok','px4_ok','tag_ok','land_ok')))
    # 操作员提前回库时，尚未飞到的故障段未被触发。保留实际注入和恢复证据。
    if 'vio_off' in phase:
        fault_ok = bool(plan['fault'] and row.get('relocked') and row.get('vio_ok'))
    else:
        fault_ok = not plan['fault'] and bool(row.get('ok_n'))
        if early or not plan['fault']:
            row.update(restored_s=None, mode='none', vio_ok=int(bool(row.get('ok_n'))), relocked=None)
    rtl_ok = (landed and row.get('auto_disarm') and requested is not None
              and returning is not None and contact is not None
              and requested <= start <= returning <= contact) if early else None
    row.update(rtl_requested=int(requested is not None), rtl_requested_s=requested,
               rtl_started=int(early), rtl_start_s=start,
               rtl_success=int(bool(rtl_ok)) if early else None,
               wp_count=len(plan['points']), wp_reached=len(visits), wp_ok=int(ok and not early),
               wp_max_xy_m=max((p['xy_m'] for p in visits), default=None),
               wp_max_z_m=max((p['z_m'] for p in visits), default=None),
               wp_max_yaw_deg=max((p['max_yaw_deg'] for p in visits if 'max_yaw_deg' in p), default=None),
               speed_cmd=max(p['speed'] for p in plan['points']), gap_s=plan['gap'] if plan['fault'] else 0,
               route='waypoints', trigger_m=None)
    row['success'] = int(bool(row['wp_ok'] and fault_ok and landed and row.get('return_time_pct')
                              and (not plan.get('obstacle') or row.get('obstacle_ok'))))
    if plan.get('moving'):
        overlap = plan.get('crossing') and not plan.get('manual') and plan.get('fault')==1
        if overlap:
            row['success'] = int(row['success'] and bool(row.get('fault_in_ego')))
        # 手动箱体可布置在路线外，不将未触发规划当作任务失败。
        challenged = row.get('ego_plans') and row.get('ego_first_plans')
        row['success'] = int(bool(row['success'] and row.get('moving_ok')
                                  and (row.get('crossing_manual') or challenged)
                                  and row.get('auto_disarm')
                                  and (not plan.get('fault') or (row.get('vio_cut') and 'vio_off' in phase))
                                  and (returning is not None or (plan.get('manual') and 'wp_dock' in phase))))
    for key in ('', 'wall_'):
        within = row.get(key+'pass_30')
        if plan.get('moving'):
            duration = row.get(key+'arm_to_disarm_s')
            within = duration is not None and 0 < duration <= 30.
        row[key+'success_30'] = int(bool(row['success'] and within))
    if plan.get('moving'):
        row['strict_30'] = int(bool(row['success_30'] and row['wall_success_30']
                                    and row.get('ego_unforced_ok' if overlap else 'ego_continuous') and row.get('ego_inflight')))
        if plan.get('crossing'):
            row['strict_30'] = int(bool(row['strict_30'] and row.get('crossing_sync')
                                        and row.get('ego_first_inflight')))
            if plan.get('manual') or row.get('crossing_manual'):
                row['strict_30'] = None
            elif row.get('crossing_preset') and row.get('crossing_version')==2:
                row['strict_30'] = int(bool(row['strict_30'] and row.get('crossing_pass_count')))


def recorded_screens(folder, returned):
    records = {}
    with (folder/'loop.csv').open() as f:
        # 用控制周期的单调时钟验证发布时间。飞后重跑识别不能补计。
        cycles = {round(float(q['t']),6):int(q['start_ns']) for q in csv.DictReader(f)}
    cutoff = cycles[round(returned,6)]
    with (folder/'plates.jsonl').open() as f:
        for line in f:
            if not line.endswith('\n'):
                continue
            entry = json.loads(line)
            frame = entry['frame']
            if type(frame) is not int or frame in records:
                raise ValueError('invalid screen frame')
            records[frame] = entry
    return records,cycles,cutoff


def screen_result(screen, sample, folder, kind, side='red'):
    from hashlib import sha256
    records,cycles,cutoff = screen
    frame = int(sample['frame'])
    item = records.get(frame)
    if not item or item['stamp']!=float(sample['stamp']):
        return None
    control = cycles[round(float(sample['control']),6)]
    ready = item['ready_ns']
    if not control<=item['submit_ns']<=ready<=cutoff or ready-control>150_000_000:
        return None
    for name,key in [('front','photo'),('plates','overlay')]:
        p = folder/f'{name}_{frame:04d}.jpg'
        if p.is_symlink() or not p.is_file() or sha256(p.read_bytes()).hexdigest()!=item[key]:
            return None
    best = 0.
    for obj in item['detections']:
        x,y,w,h = obj['box']
        if (obj['kind']==kind and obj.get('side')==side and 0<=x<x+w<=640 and 0<=y<y+h<=480
                and 0.<obj['score']<=1.):
            best = max(best,obj['score'])
    return dict(scene=kind if best else 'unknown',similarity=best,delay_ms=round((ready-control)/1e6,3))


def assess_attack(row, plan, phase, track, folder, out):
    """真值板心 0.15 m 内为命中；撞击速度取进入前最后一个真值样本。"""
    from mission.rmuc2027_armor import enemySide, plates
    kind = plan.get('observe')
    note, speed, impact, plate, best = 'invalid_plan', None, None, None, None
    try:
        if kind not in ('base', 'outpost') or not plan.get('attack'):
            raise ValueError
        start = phase.get('attack_runup') or phase.get('attack_start')
        if start is None:
            note = 'not_started'
        else:
            motion = json.loads((folder/'field.json').read_text()).get('motion')
            side = enemySide(plan.get('team', 'blue'))
            prev = None
            for r in track:
                t = float(r['t'])
                if t < start:
                    prev = r
                    continue
                pos = np.array([float(r['tx']), float(r['ty']), float(r['tz'])])
                for option in plates(kind, side, motion, t):
                    d = float(np.linalg.norm(pos - option['center']))
                    if best is None or d < best[0]:
                        best = (d, t, option['label'])
                    if d <= .15 and speed is None:
                        if prev is not None:
                            speed = float(np.linalg.norm([float(prev['tvx']), float(prev['tvy']), float(prev['tvz'])]))
                        else:
                            speed = 0.
                        impact, plate = t, option['label']
                        break
                prev = r
                if speed is not None:
                    break
            note = 'no_impact' if speed is None else 'too_slow' if speed < 3. else 'ok'
    except (KeyError, TypeError, ValueError, OSError, json.JSONDecodeError):
        note = 'invalid_plan'
    ok = note == 'ok'
    row.update(attack_ok=int(ok), attack_speed_mps=None if speed is None else round(speed, 3),
               attack_impact_s=impact, attack_plate=plate, attack_note=note,
               attack_min_m=None if best is None else round(best[0], 4))
    # 板面评分独立保留。会话闭锁或记录不全时不能把整架次改判为成功。
    session = folder/'session.jsonl'
    terminal = {}
    if session.exists():
        try:
            for line in session.read_text().splitlines():
                terminal = json.loads(line)
                if not isinstance(terminal, dict):
                    raise ValueError
                if terminal.get('state') in ('FAULT_LATCHED', 'COMPLETE'):
                    break
        except (OSError, ValueError):
            terminal = {}
    row['session_state'] = terminal.get('state', 'unverified')
    row['session_reason'] = terminal.get('reason', '')
    row['success'] = int(ok and row['session_state'] == 'COMPLETE'
                         and row['session_reason'] == 'landed_disarmed')
    for prefix in ('', 'wall_'):
        row[prefix+'success_30'] = int(bool(row['success'] and row.get(prefix+'pass_30')))
    (out/'attack.json').write_text(json.dumps(dict(ok=ok, note=note, speed_mps=speed,
        impact_s=impact, plate=plate, min_distance=best), ensure_ascii=False, indent=2, allow_nan=False))


def assess_observation(row, plan, phase, visits, folder, out):
    """复核到点前连续停留的相机曝光。返航不依赖图像是否可读。"""
    if 'observe' not in plan:
        return
    import cv2
    live = (folder.parent/'screen.mode').is_file() or (folder/'plates.jsonl').is_file()
    if live:
        row['observation_mode'] = 'live'
    else:
        from evaluation.scene_review import classify as classify_scene
    kind = plan['observe']
    try:
        valid_plan = kind in ('outpost','base') and plan==_normalize(plan)
    except (TypeError,ValueError,KeyError):
        valid_plan = False
    stop = visits[-1] if valid_plan and visits and visits[-1]['index']==len(plan['points']) else None
    returned = phase.get('wp_return')
    ordered = (isinstance(returned,(float,int)) and row.get('touch_s') is not None
               and 0 < returned <= row['touch_s'] and (not stop or stop['t'] <= returned))
    photos = []
    note = 'incomplete_stop' if valid_plan else 'invalid_plan'
    if stop and stop['ok'] and ordered:
        end = stop['t']
        begin = end-plan['points'][-1]['hold']
        try:
            screen = recorded_screens(folder, returned) if live else None
            with (folder/'rgb.csv').open() as f:
                last, stamp = 0, -math.inf
                for sample in csv.DictReader(f):
                    frame, exposed = int(sample['frame']),float(sample['stamp'])
                    if frame%5 or not begin<=exposed<=end or frame<=last or exposed<=stamp:
                        continue
                    last,stamp = frame,exposed
                    if live:
                        result = screen_result(screen,sample,folder,kind,plan['observe_side'])
                        photos.append(dict(frame=frame,stamp=exposed,**(result or dict(scene='unknown',similarity=0.))))
                        continue
                    path = folder/f'front_{frame:04d}.jpg'
                    label,similarity = 'unknown',0.
                    if path.is_file() and not path.is_symlink():
                        image = cv2.imread(str(path),cv2.IMREAD_GRAYSCALE)
                        if image is not None and image.shape==(480,640):
                            label,similarity = classify_scene(image)
                    photos.append(dict(frame=frame,stamp=exposed,scene=label,similarity=round(similarity,5)))
            note = 'insufficient_frames' if len(photos)<3 else 'unconfirmed'
        except (ValueError, TypeError, KeyError, OSError, csv.Error, cv2.error):
            photos = []
            note = 'camera_log'
    matched = [p for p in photos if p['scene']==kind]
    confirmed = (len(matched)>=3 and 5*len(matched)>=3*len(photos)
                 and matched[-1]['stamp']-matched[0]['stamp']>=.30)
    if live:
        row['observation_ready'] = sum('delay_ms' in p for p in photos)
    if confirmed:
        note = 'confirmed'
    best = max(matched or photos,key=lambda p:p['similarity'],default={})
    row.update(observation_side=plan.get('observe_side'),observation_scene=kind,observation_ok=int(confirmed),observation_note=note,
               observation_total=len(photos),observation_frames=len(matched),
               observation_frame=best.get('frame'),observation_stamp=best.get('stamp'))
    row['observation_return_ok'] = int(ordered and not row.get('grade_error') and all(row.get(k) for k in
                                       ('cad_ok','px4_ok','tag_ok','land_ok','auto_disarm')))
    row['flight_success'] = row['success']
    row['success'] = int(bool(row['flight_success'] and row['observation_return_ok'] and confirmed))
    for prefix in ('','wall_'):
        duration = row.get(prefix+'arm_to_disarm_s')
        row[prefix+'success_30'] = int(bool(row['success'] and duration and 0<duration<=30.))
    row['observation_wall30'] = int(bool(row['wall_success_30'] and row['success_30'] and row.get('clock_ok')))
    (out/'observation.json').write_text(json.dumps(dict(expected=kind,reason=note,
        confirmed=confirmed,frames=photos),indent=2,allow_nan=False))
    return photos if live else []


def survey_gate(row, path, events, visits, kind, photos):
    from evaluation.inspection_audit import auditRange
    row.update(box50_frames=0, box50_ok=0)
    row.update(auditRange(path, kind, photos))
    row['hold5_ok'] = int(bool(visits and visits[-1]['ok'] and visits[-1]['window_s'] >= 5.))
    stamps = {name:t for t,name,_ in events}
    details = {name:v for _,name,v in events}
    row['hold_wall_s'] = visits[-1].get('hold_wall_s',0.) if visits else 0.
    row['hold5_ok'] &= int(row['hold_wall_s']>=5.)
    row['survey_gap_ok'] = 0
    try:
        gap = float(json.loads((path/'case.json').read_text()).get('survey_gap_s',0.))
        row['survey_gap_s'] = gap
        if gap == 0 and not any(name.startswith('survey_gap_') for name in stamps):
            row['survey_gap_ok'] = 1
        elif gap > 0:
            start,reset,first,ready,fix = (stamps['survey_gap_'+k] for k in
                                          ('begin','reset','first','ready','relocked'))
            delay,old = details['survey_gap_begin']
            epoch,exposed = details['survey_gap_reset']
            new,streak,last = details['survey_gap_ready']
            _,anchor = details['survey_gap_relocked']
            row.update(survey_ready_s=ready-start, survey_recovery_s=fix-start)
            row['survey_gap_ok'] = int(delay == gap and old+1 == epoch == new and streak >= 3
                and stamps['wp_return'] == start and start+gap-1.e-8 <= exposed <= reset
                and reset < first <= ready <= fix < stamps['align']
                and reset < last <= ready and ready-last <= .25
                and start < anchor <= fix and fix-anchor < .35)
    except (KeyError, ValueError, OSError, TypeError, AttributeError):
        pass
    passed = row['range_ok'] and row['hold5_ok'] and row['survey_gap_ok'] and row['box50_ok']
    for k in ('success','success_30','wall_success_30','observation_wall30'):
        row[k] = int(bool(passed and row.get(k)))
