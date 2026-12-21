"""Score a local SIH experiment against HIL and independently decoded PX4 ULog."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def score(root, cad):
    def read(p):
        return json.loads(p.read_text())

    case = read(root/'case.json')
    audit = read(root/'audit.json')
    clearance = read(cad/(root.name+'.json'))
    events = read(root/'events.json')
    phases = {name:t for t,name,_ in events}
    with (root/'track.csv').open() as stream:
        rows = list(csv.DictReader(stream))

    def col(k):
        return np.array([float(r[k]) for r in rows])

    def xy(x, y):
        return np.column_stack([col(x), col(y)])

    def norm(d):
        return np.linalg.norm(d, axis=1)

    t = col('t')
    if not np.all(np.diff(t)>0):
        raise ValueError('clock regression')
    truth = xy('tx','ty')
    error = norm(xy('x','y')-truth)
    heading = col('yaw')-col('tyaw')
    yaw = np.abs(np.degrees(np.arctan2(np.sin(heading), np.cos(heading))))
    speed = norm(xy('tvx','tvy'))
    contact = (audit['groundtruth'].get('contact') or {}).get('before')
    tof = audit['events_s']['takeoff']
    last = contact['t_s'] if contact else t[-1]
    air = (t >= (tof if tof is not None else np.inf)) & (t <= last)
    fault = phases.get('camera_off')
    returned = phases.get('back_entry', phases.get('home'))
    stop = phases.get('settle')
    probed = phases.get('probe')
    tag = phases.get('align')
    out = dict(run=root.name, route=case['route'], flow=case['flow'], seed=case['seed'],
               speed_cmd=case['speed'], trigger_m=case['trigger'], gap_s=case['gap'],
               end=events[-1][1], reason=events[-1][2], fault_s=fault, brake_s=phases.get('brake'),
               hold_s=stop, epoch_s=phases.get('new_epoch'), probe_s=probed, restored_s=returned, tag_s=tag,
               takeoff_s=tof, contact_s=last if contact else None,
               disarm_s=audit['events_s']['disarmed'], cad=clearance['verdict'],
               margin_m=clearance['static_margin_m'], feet_m=clearance['foot_min_m'],
               rim_m=clearance['support_margin_m'], max_imu_age_s=np.max(abs(col('imu_age'))),
               auto=audit['auto_disarmed'], gps_off=audit['gps_fusion_off'], failsafe=audit['failsafe'],
               offboard=audit['offboard_while_armed'], dropouts=audit['dropouts'])
    out.update(air_n=int(air.sum()), within_10_n=int((error[air]<=.10).sum()),
               within_30_n=int((error[air]<=.30).sum()))
    if air.any():
        out.update(xy_p50_m=np.median(error[air]), xy_p95_m=np.percentile(error[air],95),
                   xy_max_m=max(error[air]), z_p95_m=np.percentile(abs(col('z')-col('tz'))[air],95),
                   yaw_p95_deg=np.percentile(yaw[air],95), within_30_pct=100*np.mean(error[air]<=.3),
                   within_10_pct=100*np.mean(error[air]<=.1))
    if fault is not None:
        f = np.argmin(abs(t-fault))
        out.update(fault_vio=bool(col('vio_ok')[f]), fault_age_s=col('last_coupled')[f],
                   camera_on_s=phases.get('camera_on'), view2_s=phases.get('second_view'),
                   fault_speed=speed[f], fault_x=truth[f,0], fault_y=truth[f,1])
        if 'brake' in phases:
            out['latency_s'] = phases['brake']-fault
        window = (t>=fault) & (t<(returned or last+.001))
        out.update(bridge_p95_m=np.percentile(error[window],95),
                   bridge_max_m=max(error[window]), flow_pct=100*np.mean(col('last_flow')[window]<.001),
                   range_pct=100*np.mean(col('last_alt')[window]<.001))
        # First sustained slowdown by truth velocity, independent of the phase flag.
        for j in np.where((t>=phases.get('brake',np.inf)) & (t<=(probed or last)))[0]:
            end = np.searchsorted(t, t[j]+.20-1e-6)
            if end < len(t) and np.all(speed[j:end+1] <= .15):
                out.update(stopped_s=t[j]-fault,
                           excursion_m=max(norm(truth[f:j+1]-truth[f])))
                break
        if stop is not None:
            hover = (t>=stop)&(t<(probed or last+.001))
            out.update(hold_drift_m=max(norm(truth[hover]-truth[hover][0])),
                       hold_dz_m=np.ptp(col('tz')[hover]))
        if returned:
            j=np.argmin(abs(t-returned))
            out.update(recovery_s=returned-fault, recovery_xy_m=error[j],
                       recovery_z_m=abs(col('z')[j]-col('tz')[j]), recovery_yaw_deg=yaw[j],
                       updates_at_return=int(col('coupled')[j]-col('coupled')[f]),
                       flow_age_s=col('last_flow')[j], coupled_age_s=col('last_coupled')[j])
            back=(t>=returned)&(t<(tag or last+.001))
            out['return_vio_pct']=100*np.mean(col('last_coupled')[back]<.25)
    if contact:
        out.update(land_m=contact['error_xy_m'], land_down=contact['down_m_s'],
                   land_horizontal=contact['horizontal_m_s'])
    out['vio_start']=bool('vio_map' in phases)
    out['map_only']=bool('map_only' in phases)
    out['vio_return']=False
    if returned and 'vio_ok' in rows[0]:
        out['vio_return']=bool(np.any(col('vio_ok')[back]))
        out['return_strict_pct']=100*np.mean(col('vio_ok')[back])
        out['vio_confirm_s']=next((u-fault for u in t[(t>fault)&(col('vio_ok')==1)
                                         &(t>=(phases.get('new_epoch') or last))&(t<(tag or last))]),None)
        out['search_s']=next((s['t']-fault for s in read(root/'fixes.json')
                              if s['stage']=='search' and s['reason']=='ok'),None)
        out['three_map_s']=next((u-fault for u in t[(t>=probed)&(col('confirm')>=3)]),None)
    out['braked']=bool(stop and 'stopped_s' in out)
    out['relocked']=bool(out['braked'] and returned and out['fault_vio'] and out['fault_speed']>.45
                         and out['view2_s'] and out['recovery_xy_m']<=.10 and
                         out['recovery_yaw_deg']<=3)
    out['px4_ok']=bool(out['end']=='complete' and tag and audit['gps_fusion_off']
                       and audit['offboard_while_armed'] and audit['landed']
                       and audit['auto_disarmed'] and not audit['failsafe']
                       and not audit['file_corruption'] and not audit['dropouts'] and contact)
    out['success']=bool(out['px4_ok'] and out['relocked'] and out['land_m']<=.10
                        and 0<=out['land_down']<=.3 and out['cad']=='CLEAR')
    out['full_vio']=bool(out['success'] and out['vio_start'])
    return {k:round(float(v),6) if isinstance(v,(float,np.floating)) else v for k,v in out.items()}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('runs',type=Path,nargs='+')
    args=parser.parse_args()
    data=[score(d,args.cad) for d in args.runs]
    fields=list(dict.fromkeys(k for row in data for k in row))
    with args.out.open('x', newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields)
        writer.writeheader()
        writer.writerows(data)
    for row in data:
        print(*(row.get(k,'-') for k in 'run end reason fault_speed stopped_s recovery_s recovery_xy_m land_m land_down cad success'.split()))


if __name__=='__main__':
    main()
