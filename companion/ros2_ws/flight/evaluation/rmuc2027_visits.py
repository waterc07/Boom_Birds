"""航点到达、返程窗口和航迹净空。"""
import math
import numpy as np
from mission.rmuc2027_plan import HOME, sim_boxes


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
