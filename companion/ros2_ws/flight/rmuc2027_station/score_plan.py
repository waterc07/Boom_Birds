"""按飞行时的任务和 PX4/Gazebo 记录复核航点。只在仿真进程退出后运行。"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from mission_plan import HOME, sim_boxes, homeFor, crossingFor, _normalize


def audit_points(points, events, track):
    """连续保持期间复核估计位置、速度及 Gazebo 真值。事件取最近控制样本。"""
    verified = []
    try:
        times = np.array([float(r['t']) for r in track])
        if not points or not times.size or not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
            return False, []
        previous = -math.inf
        for stamp, kind, index in events:
            if kind != 'wp_reached':
                continue
            t, n = float(stamp), int(index)
            if (not math.isfinite(t) or t <= previous or not 1 <= n <= len(points)
                    or str(index) != str(n)):
                return False, verified
            p = points[n-1]
            last = int(np.argmin(abs(times-t)))
            first = int(np.searchsorted(times, times[last]-p['hold']+1.e-9, side='right'))-1
            start = max(first, 0)
            window = track[start:last+1]
            def col(key):
                values = np.array([float(r[key]) for r in window])
                if not np.isfinite(values).all():
                    raise ValueError(key)
                return values
            xy = np.hypot(col('tx')-p['x'], col('ty')-p['y'])
            dz = np.abs(col('tz')-HOME[2]-p['h'])
            # 与 WaypointMission.advance 的到点门槛一致。跨控制中断不计连续保持。
            estimate = np.hypot(col('x')-p['x'], col('y')-p['y'])
            vxy = np.hypot(col('vx'), col('vy'))
            good = ((estimate <= .10) & (np.abs(col('z')-HOME[2]-p['h']) <= .06)
                    & (vxy <= .16) & (np.abs(col('vz')) <= .12) & (xy <= .20) & (dz <= .12))
            angles = {}
            if p.get('yaw') is not None:
                target = float(p['yaw'])
                if not math.isfinite(target):
                    return False, verified
                # 航点用 ENU 度，遥测用弧度。跨越 ±180° 时取最短圆周差。
                yaw = np.degrees(col('tyaw'))
                estimate_yaw = np.degrees(col('yaw'))
                err = np.abs((yaw-target+180.) % 360.-180.)
                est_err = np.abs((estimate_yaw-target+180.) % 360.-180.)
                good &= (err <= 8.+1.e-9) & (est_err <= 8.+1.e-9)
                angles.update(target_yaw_deg=target, yaw_deg=float(yaw[-1]),
                              estimate_yaw_deg=float(estimate_yaw[-1]), yaw_error_deg=float(err[-1]),
                              estimate_yaw_error_deg=float(est_err[-1]), max_yaw_deg=float(err.max()),
                              max_estimate_yaw_deg=float(est_err.max()))
            held = (first >= 0 and times[start] > previous and abs(times[last]-t) < .05
                    and np.all(np.diff(times[start:last+1]) <= .150001) and good.all())
            if 'wall' in window[0]:
                wall = col('wall')
                angles['hold_wall_s'] = float(wall[-1]-wall[0]) if np.all(np.diff(wall)>0.) else 0.
            verified.append(dict(index=n, t=t, x=float(window[-1]['tx']), y=float(window[-1]['ty']),
                                 xy_m=float(xy[-1]), z_m=float(dz[-1]), estimate_xy_m=float(estimate[-1]),
                                 vxy_mps=float(vxy[-1]), window_s=float(times[last]-times[start]),
                                 ok=bool(held), **angles))
            previous = t
    except (KeyError, ValueError, TypeError, OverflowError):
        return False, verified
    ordered = [v['index'] for v in verified] == list(range(1, len(points)+1))
    return ordered and all(p['ok'] for p in verified), verified


def return_window(phase):
    if 'wp_dock' in phase:
        # 末点就是 P01 时，返航发生在抵达末点之前，落区对准不计作 VIO 返航。
        start = phase.get('out')
        if start is not None:
            start = max(start, phase.get('vio_map', start))
        return start, phase.get('wp_reached')
    return phase.get('wp_return'), phase.get('align')


def window_stats(row, phase, track, frames):
    """用 vio_map 截止制动接管，单独计算返航段的可用率。"""
    def col(k):
        return np.array([float(r[k]) for r in track])
    t = col('t')
    if not len(t) or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError('bad control time')
    gate = col('vio_ok') == 1
    error = np.hypot(col('x')-col('tx'), col('y')-col('ty'))
    def weights(a, b):
        return np.maximum(0., np.minimum(np.r_[t[1:], t[-1]], b)-np.maximum(t, a))

    start, end = return_window(phase)
    # 三点及以上任务有多个 back_entry，旧评分会取到最后一个。
    row.update(dict.fromkeys('return_s ok_s return_n ok_n return_strict_pct return_time_pct '
                             'return_bad_s return_max_bad_s return_xy_p95_m return_vio_hz'.split()))
    if start is not None and end is not None and t[0] <= start < end <= t[-1]:
        mask = (t >= start) & (t < end)
        dt = weights(start, end)
        total, ok = dt.sum(), dt[gate].sum()
        if mask.any() and total > 0:
            segments = np.split(np.where(gate, 0., dt), np.flatnonzero(np.diff(gate))+1)
            row.update(return_s=total, ok_s=ok, return_n=mask.sum(), ok_n=gate[mask].sum(),
                       return_strict_pct=100.*gate[mask].mean(), return_time_pct=100.*ok/total,
                       return_bad_s=total-ok, return_max_bad_s=max(s.sum() for s in segments),
                       return_xy_p95_m=np.percentile(error[mask], 95),
                       return_vio_hz=sum(start <= stamp < end for stamp in frames)/total)

    fault, restored = phase.get('vio_off'), phase.get('vio_map')
    row.update(restored_s=restored, wall_recovery_s=None)
    if fault is None:
        return
    row.update(dict.fromkeys('recovery_s recovery_xy_m recovery_z_m recovery_yaw_deg updates_at_return '
                             'flow_age_s coupled_age_s bridge_p95_m bridge_max_m flow_pct range_pct '
                             'flow_time_pct range_time_pct'.split()))
    row.update(relocked=0, vio_ok=0)
    stop = restored if restored is not None else (row.get('touch_s') or t[-1])
    bridge = (t >= fault) & (t < stop)
    if bridge.any() and fault < t[-1]:
        dt = weights(fault, stop)
        flow, alt = col('last_flow') < .001, col('last_alt') < .001
        row.update(bridge_p95_m=np.percentile(error[bridge], 95), bridge_max_m=error[bridge].max(),
                   flow_pct=100.*flow[bridge].mean(), range_pct=100.*alt[bridge].mean(),
                   flow_time_pct=100.*np.average(flow, weights=dt), range_time_pct=100.*np.average(alt, weights=dt))
    if restored is None or not t[0] <= fault < restored <= t[-1]:
        return
    wall = np.array([float(r['wall'])-float(r.get('queue_s') or 0.) for r in track])
    if np.all(np.diff(wall) > 0):
        row['wall_recovery_s'] = np.interp(restored, t, wall)-np.interp(fault, t, wall)
    i = int(np.argmin(abs(t-restored)))
    r = track[i]
    yaw = abs(math.degrees(math.remainder(float(r['yaw'])-float(r['tyaw']), 2*math.pi)))
    f = track[int(np.argmin(abs(t-fault)))]
    updates = int(r['coupled'])-int(f['coupled'])
    locked = bool(row.get('fault_vio') and (row.get('fault_speed') or 0) > .45 and row.get('stopped_s')
                  and phase.get('second_view') and phase.get('map_ready') and row.get('search_hits', 0) >= 2
                  and error[i] <= .10 and yaw <= 3 and int(r['locked']))
    vio = bool(row.get('vio_cut') and gate[i] and updates >= 3 and not row.get('vio_gate_errors'))
    row.update(recovery_s=restored-fault, recovery_xy_m=error[i], recovery_yaw_deg=yaw,
               recovery_z_m=abs(float(r['z'])-float(r['tz'])), relocked=int(locked), vio_ok=int(vio),
               updates_at_return=updates, flow_age_s=float(r['last_flow']), coupled_age_s=float(r['last_coupled']))


def course_and_clearance(row, plan, track, events):
    def vector(*keys):
        return np.array([[float(r[key]) for key in keys] for r in track])
    v = vector('tvx', 'tvy')
    moving = np.linalg.norm(v, axis=1) >= .35
    angle = vector('tyaw').ravel()-np.arctan2(v[:,1],v[:,0])
    delta = np.abs((np.rad2deg(angle[moving])+180.)%360.-180.)
    if delta.size:
        row.update(course_p95_deg=np.percentile(delta, 95), course_max_deg=delta.max(),
                   course_backward_n=int((delta>90.).sum()), course_samples=len(delta))
    row.update(turn_samples=0,turn_p95_deg=None,turn_max_deg=None)
    if track and 't' in track[0]:
        # 速度向量按真实时间插值，跨 ±180° 取有符号最短夹角。
        t = vector('t').ravel()
        def delayed(offset):
            return np.column_stack([np.interp(t+offset,t,u,left=np.nan,right=np.nan) for u in v.T])
        past,future = delayed(-.10),delayed(.10)
        cross = past[:,0]*future[:,1]-past[:,1]*future[:,0]
        rate = np.abs(np.degrees(np.arctan2(cross,np.sum(past*future,axis=1))))/.20
        turn = (moving & (np.linalg.norm(past,axis=1)>=.35) & (np.linalg.norm(future,axis=1)>=.35)
                & (rate>=30.-1.e-9))
        sample = delta[turn[moving]]
        if sample.size:
            row.update(turn_samples=len(sample),turn_p95_deg=np.percentile(sample,95),turn_max_deg=sample.max())
    row['bypasses'] = sum(name == 'tof_bypass' or (name == 'ego_start' and bool(seq))
                          for _, name, seq in events)
    row['brakes'] = sum(name in ('tof_brake','ego_brake') for _, name, _ in events)
    if plan.get('obstacle'):
        # 航迹段上从采样点到盒体距离减半段位移，另扣除 110 mm 整机包络。
        xyz = vector('tx','ty','tz')
        step = np.linalg.norm(np.diff(xyz, axis=0), axis=1)/2
        center, size = sim_boxes(plan)[0]
        d = np.linalg.norm(np.maximum(np.abs(xyz-center)-np.array(size)*.5, 0.), axis=1)
        margin = float(np.min(np.minimum(d[:-1],d[1:])-step))-.11
        row.update(obstacle_margin_m=margin, obstacle_ok=int(margin > 0 and row['bypasses'] and
                   not any(name == 'tof_blocked' for _,name,_ in events)))


def crossingTimes(t,xyz,unit,length,start,end,home=HOME):
    # 只认首段飞行期间在 P01 到 W1 线段上真实发生的穿越。按相邻真值线性插值。
    offset = xyz[:,:,:2]-home[:2]
    lateral = offset @ np.array([unit[1],-unit[0]])
    along = offset @ unit
    groups = []
    for n in range(3):
        y = lateral[:,n]
        ix = np.flatnonzero(np.diff(np.signbit(y)))
        f = y[ix]/(y[ix]-y[ix+1])
        u = t[ix]+f*(t[ix+1]-t[ix])
        x = along[ix,n]+f*(along[ix+1,n]-along[ix,n])
        groups.append(u[(u>=start)&(u<=end)&(x>=0.)&(x<=length)])
    if any(not len(g) for g in groups):
        return []
    matches = []
    for stamp in groups[0]:
        triplet = [g[np.argmin(np.abs(g-stamp))] for g in groups]
        if np.ptp(triplet)<=.050001:
            matches.append(triplet)
    return matches


def detectionStats(row, path, pose, xyz, sizes, deadline):
    """飞后关联。连续两张已送达帧命中同一箱，取确认时传感器到箱面的最短距离。"""
    from scipy.spatial.transform import Rotation
    meta = json.loads((path/'tmf8829.json').read_text())
    row['tmf_size'] = meta.get('zones', 32)
    if not (path/'tof_tracks.csv').exists() or not (path/'tof_timing.csv').exists():
        return
    with (path/'tof_timing.csv').open() as f:
        used = {float(r['stamp_s']): float(r['arrival_s']) for r in csv.DictReader(f) if r['used']=='1'}
    byStamp = {}
    with (path/'tof_tracks.csv').open() as f:
        for r in csv.DictReader(f):
            stamp = float(r['stamp_s'])
            if used.get(stamp) != float(r['arrival_s']):
                raise ValueError('track without a delivered depth frame')
            byStamp.setdefault(stamp, []).append(r)
    t = pose[:,0]
    def interp(a, stamp):
        return np.array([np.interp(stamp, t, axis) for axis in a.T])
    previous, first = {}, {}
    for stamp, arrival in used.items():
        if not t[0] <= stamp <= arrival <= min(t[-1],deadline):
            previous = {}
            continue
        current = {}
        if stamp in byStamp:
            centers = np.array([interp(obstacle,stamp) for obstacle in xyz.transpose(1,0,2)])
            for r in byStamp[stamp]:
                error = np.linalg.norm(centers[:,:2]-[float(r['x']),float(r['y'])],axis=1)
                j = int(error.argmin())
                if error[j] > .25:
                    continue
                key = (j, r['track_id'])
                current[key] = arrival
                if (j in first or key not in previous or r['confirmed']!='1'
                        or not 0 < arrival-previous[key] <= .16):
                    continue
                p = interp(pose[:,1:],arrival)
                eye = p[:3] + Rotation.from_quat(p[3:]).apply(meta['offset_flu_m'])
                delta = np.abs(eye-interp(xyz[:,j],arrival))-sizes[j]/2
                distance = float(np.linalg.norm(np.maximum(0.,delta)))
                first[j] = arrival,distance
                row[f'tmf_box{j+1}_m'] = distance
                row[f'tmf_box{j+1}_s'] = arrival
        previous = current
    row['tmf_boxes'] = len(first)
    row['tmf_detection_s'],row['tmf_detection_m'] = min(first.values(),default=(None,None))


def moving_stats(row, path, plan, events):
    from simulation.rmuc2027_movers import parameters,crossingPreset
    crossing = plan.get('crossing')
    team = plan.get('team','blue')
    home = homeFor(plan)
    if crossing is not None:
        preset = not plan.get('manual') and crossing==crossingFor(plan['moving'],team)
        row.update(crossing_preset=int(preset),crossing_manual=int(not preset))
    overlap = bool(crossing and not plan.get('manual') and plan.get('fault')==1)
    if overlap:
        row.update(fault_in_ego=0, ego_unforced_ok=0, fault_crossing_delta_s=None)
    row.update(moving=plan['moving'], moving_ok=0, ego_plans=0, ego_inflight=0, ego_first_plans=0,
               ego_brakes=sum(name == 'ego_brake' for _,name,_ in events),
               ego_continuous=0, ego_min_mps=None, ego_p95_ms=None)
    with (path/'ego.jsonl').open() as stream:
        replies = [json.loads(line) for line in stream]
    used = [r for r in replies if r['used'] is True]
    delays = np.array([float(r['ms']) for r in replies])
    times = np.array([float(r['t']) for r in used])
    speeds = np.array([float(r['speed']) for r in used])
    if (not np.isfinite(delays).all() or np.any(delays < 0)
            or not np.isfinite(speeds).all() or not np.isfinite(times).all()):
        raise ValueError('invalid EGO timing or speed')
    row.update(ego_plans=len(used), ego_requests=len(replies), ego_inflight=np.sum(speeds>=.35),
               ego_p95_ms=np.percentile(delays,95) if len(delays) else None)
    pose, boxes = (np.loadtxt(path/file,delimiter=',',skiprows=1,ndmin=2)
                   for file in ('pose.csv','movers.csv'))
    count = len(crossing) if crossing else 3
    if (pose.shape[1] != 8 or len(pose) < 2 or boxes.shape != (len(pose),1+count*3)
            or not np.isfinite(pose).all() or not np.isfinite(boxes).all()
            or not np.array_equal(pose[:,0],boxes[:,0]) or np.any(np.diff(pose[:,0]) <= 0)):
        raise ValueError('missing or unsynchronised aircraft and mover poses')
    data = json.loads((path/'movers.json').read_text())
    expected = parameters(plan['moving'],crossing)
    if any(data[k] != expected[k] for k in ('variant','sizes','axes','centers','amplitudes','periods')):
        raise ValueError('invalid mover geometry')
    axes, sizes, amp = (np.asarray(data[k],float) for k in ('axes','sizes','amplitudes'))
    t = pose[:,0]
    dt = np.diff(t)
    xyz = boxes[:,1:].reshape(-1,count,3)
    # 记录需覆盖解锁至上锁。正常 8–12 ms 一个样本，连续缺失超过 50 ms 判证据不足。
    covered = ((row.get('arm_s') is None or t[0] <= row['arm_s'])
               and (row.get('disarm_s') is None or t[-1] >= row['disarm_s']))
    offset = xyz-data['centers']
    projection = np.sum(offset*axes,axis=2)
    span = np.ptp(projection,axis=0)
    drift = np.linalg.norm(offset-projection[:,:,None]*axes,axis=2).max()
    for n, value in enumerate(span,1):
        row[f'moving_span{n}_m'] = value
    # 每段按相对位移的一半扣除采样误差。到 AABB 的距离对相对位移为 1-Lipschitz。
    relative = pose[:,None,1:4]-xyz
    dist = np.linalg.norm(np.maximum(np.abs(relative)-sizes*.5,0.),axis=2)
    guard = .5*np.linalg.norm(np.diff(relative,axis=0),axis=2)
    lower = np.minimum(dist[:-1],dist[1:])-guard-.110
    i,j = np.unravel_index(lower.argmin(),lower.shape)
    row.update(moving_margin_m=lower[i,j], moving_guard_m=guard[i,j], moving_gap_s=dt.max(),
               moving_box=j+1, moving_nearest_s=t[i+int(dist[i+1,j]<dist[i,j])],
               moving_samples=len(t), moving_trace_ok=int(covered and dt.max()<=.050001),
               moving_motion_ok=int(drift < .01 and np.all(span >= 1.6*np.abs(amp))
                                    and np.all(np.abs(projection)<=np.abs(amp)+.02)))
    row['moving_ok'] = int(lower[i,j]>0 and row['moving_motion_ok'] and row['moving_trace_ok'])
    if plan.get('manual'):
        for n in range(count):
            row[f'moving_margin{n+1}_m'] = lower[:,n].min()
        # 自定义箱体可以不在第一段，不能套东线通过窗口。
        row.update(ego_continuous=None, moving_count=count)
        return
    first = plan['points'][0]
    direction = np.array([first['x'],first['y']])-home[:2]
    length = np.linalg.norm(direction)
    unit = direction/length
    endEvents = ('wp_reached','rtl_start','wp_return','abort')
    deadline = next((stamp for stamp,name,_ in events if name in endEvents), t[-1])
    start = next((stamp for stamp,name,_ in events if name=='out'), t[0])
    if crossing is not None and (path/'tmf8829.json').is_file():
        detectionStats(row, path, pose, xyz, sizes, deadline)
    # 旧记录只看首箱。新三箱从进入最前箱前 0.5 m 到离开最后箱后 0.5 m。
    along = relative[:,:,:2] @ unit
    before = after = along[:,0]
    if crossing is not None:
        before,after = along.max(axis=1),along.min(axis=1)
        matches = crossingTimes(t,xyz,unit,length,start,deadline,home)
        version = data.get('rules',1)
        if type(version) is not int or version not in (1,2):
            raise ValueError('unknown crossing rules')
        preset = crossing==(crossingFor(plan['moving'],team) if version==2 else crossingPreset(plan['moving'],version=version))
        row.update(crossing_preset=int(preset),crossing_manual=int(not preset),crossing_version=version,
                   crossing_sync=int(bool(matches)),crossing_count=len(matches),crossing_pass_count=0,
                   crossing_s=np.mean(matches[0]) if matches else None,
                   crossing_spread_ms=1000*np.ptp(matches[0]) if matches else None)
        for n in range(3):
            row[f'moving_margin{n+1}_m'] = lower[:,n].min()
    entry = np.flatnonzero((before[:-1]<-.5) & (before[1:]>=-.5) & (t[1:]<=deadline) & (t[1:]>=start))
    if not entry.size:
        return
    a = entry[0]
    leave = np.flatnonzero((t>t[a]) & (t<=deadline) & (after>=.5))
    if not leave.size:
        return
    b = leave[0]
    speed = np.linalg.norm(np.diff(pose[a:b+1,1:3],axis=0),axis=1)/dt[a:b]
    near = a + dist[a:b+1,0].argmin()
    if crossing is not None:
        inside = [g for g in matches if t[a]<=min(g) and max(g)<=t[b]]
        row.update(crossing_pass_count=len(inside),
                   crossing_pass_s=np.mean(inside[0]) if inside else None,
                   crossing_pass_spread_ms=1000*np.ptp(inside[0]) if inside else None)
        row['ego_first_inflight'] = np.sum((times>=start)&(times<=t[b])&(speeds>=.35))
    if overlap:
        # 用事件顺序、已采纳样条和 Gazebo 速度交叉核对，不按任务配置推断已在绕行。
        active = False
        for stamp, name, detail in events:
            if name=='vio_off':
                break
            if name=='ego_start':
                active = start<=stamp<deadline
            elif name in ('ego_resume','ego_brake','wp_reached','rtl_start'):
                active = False
        cuts = [stamp for stamp,name,_ in events if name=='vio_off']
        if len(cuts)==1 and t[a]<=cuts[0]<=t[b]:
            cut = cuts[0]
            actual = np.interp(cut,t[a+1:b+1],speed)
            planned = np.any((times>=start)&(times<=cut))
            row.update(fault_in_ego=int(active and planned and actual>=.45),
                       fault_ego_speed=actual, fault_ego_x=np.interp(cut,t,pose[:,1]),
                       fault_ego_y=np.interp(cut,t,pose[:,2]))
            if inside:
                row['fault_crossing_delta_s'] = cut-min((np.mean(g) for g in inside),key=lambda s:abs(cut-s))
            phase = {name:stamp for stamp,name,_ in events}
            brake, restored = phase.get('brake'),phase.get('vio_map')
            if brake is not None and restored is not None and cut<=brake<restored:
                free = speed[(t[a+1:b+1]<=brake)|(t[a:b]>=restored)]
                if free.size:
                    row.update(ego_unforced_min_mps=free.min(),
                               ego_unforced_ok=int(free.min()>=.25 and not row['ego_brakes']))
    row.update(ego_entry_s=t[a], ego_exit_s=t[b], ego_nearest_s=t[near],
               ego_first_plans=np.sum((times>=start) & (times<=t[b])),
               ego_min_mps=speed.min(), ego_continuous=int(speed.min()>=.25 and not row['ego_brakes']))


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


def assess_observation(row, plan, phase, visits, folder, out):
    """复核到点前连续停留的相机曝光。返航不依赖图像是否可读。"""
    if 'observe' not in plan:
        return
    import cv2
    live = (folder.parent/'screen.mode').is_file() or (folder/'plates.jsonl').is_file()
    if live:
        row['observation_mode'] = 'live'
    else:
        from scene_review import classify as classify_scene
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
    if __package__:
        from .inspection_audit import auditRange
    else:
        from inspection_audit import auditRange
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


def main(batch, root, out=None):
    # 旧批次 audit_gz 仍以顶层模块名导入 rmuc2027_sih_audit。
    sys.path.append(str(Path(__file__).resolve().parents[1]/"evaluation"))
    sys.path.insert(0, str(batch))
    import grade
    path = root/'WP'
    out = out if out is not None else root/'score'
    plan = grade.load(root/'plan.json')
    out.mkdir(parents=True, exist_ok=False)
    if __package__:
        from .deck_audit import gradeDeck
    else:
        from deck_audit import gradeDeck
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
