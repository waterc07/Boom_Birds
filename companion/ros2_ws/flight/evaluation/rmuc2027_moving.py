"""移动障碍与回波统计。"""
import csv
import json
import numpy as np
from mission.rmuc2027_plan import HOME, homeFor, crossingFor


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
    from simulation.worlds.rmuc2027_movers import parameters,crossingPreset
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
