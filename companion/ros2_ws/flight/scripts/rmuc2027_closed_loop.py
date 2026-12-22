"""Simulated moving VIO failure, optical flow braking, map alignment and Tag return."""
from contextlib import contextmanager
from pathlib import Path
import argparse
import csv
import json
import os
import signal
import shutil
import re
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from navigation.rmuc2027_navigation import sampleImu as simImu
from simulation.rmuc2027_sih import Vehicle, DOCK
from perception.rmuc2027_downward import Downward
from perception.rmuc2027_live_vio import LiveVio
from simulation.rmuc2027_front_render import FrontRenderer
from perception.rmuc2027_edge_fit import EdgeMap
from navigation.rmuc2027_relock import relock
from navigation.rmuc2027_recovery import Mission, Navigator, angles
from navigation.rmuc2027_track import relockEvidence, competingYaw

LOCAL = Path.home()/'workspace/Boom_Birds-local'
TRACK = LOCAL/'bb_data/rmuc2027-track-20261220-01'
OLD = LOCAL/'bb_data/rmuc2027-landmark-20261220-01'


@contextmanager
def sensorStep(vehicle):
    # Only pause our isolated SIH instance while generating a measurement.
    vehicle.guard()
    os.kill(vehicle.process.pid, signal.SIGSTOP)
    try:
        yield
    finally:
        os.kill(vehicle.process.pid, signal.SIGCONT)


def save(path, image):
    if image is not None and not cv2.imwrite(str(path),image):
        raise OSError(path)


def vision(t, image, inertial, vio, mission, nav, attitude):
    down = mission.fault is not None and mission.resetAt is None
    if down:
        if image is None:
            return None
        if not mission.online:
            mission.online=True
            mission.status.append([t,'camera_on',''])
        if mission.scanAt is None and not mission.quiet:
            return None
        if mission.scanAt is None:
            mission.scanAt=t
        if mission.aided:
            # Get a landmark fix after the yaw sweep before starting a new local frame.
            if (mission.stage!='probe' or not mission.crossChecked or
                    mission.confirm<3 or t-mission.since<5. or np.linalg.norm(nav.vel)>.18):
                return None
            mission.goal=mission.hold.copy()
            mission.confirm=0
            estimate=Rotation.from_euler('z', nav.yawOffset).as_matrix() @ attitude
            vio.resetFromEstimate(estimate,nav.vel.copy())
        else:
            vio.reset()
        mission.resetAt=t
        mission.status.append([t,'new_epoch',''])
    state = vio.feed(t,image,inertial)
    nav.processVio(t,state)
    return state


def sihConfig(root):
    # Noise densities for the SIH HIGHRES_IMU stream. Keep the flight profile intact.
    folder=root/'config'
    shutil.copytree(TRACK/'vio/config',folder)
    def patch(name, entries):
        path=folder/name
        text=path.read_text()
        for key,value in entries.items():
            text,n=re.subn(r'(?m)^( *'+key+':).+$',rf'\g<1> {value}',text)
            if n!=1:
                raise ValueError(key)
        path.write_text(text)
    patch('kalibr_imu_chain.yaml', dict(accelerometer_noise_density=.0045,
                                       gyroscope_noise_density=.00045))
    patch('estimator_config.yaml',dict(zupt_chi2_multipler=1,zupt_max_disparity=1.25))
    return folder/'estimator_config.yaml'


def run(args):
    if not (.25<=args.gap<=6 and .1<=args.trigger<=6 and .5<=args.speed<=1.8):
        raise ValueError('invalid outage, trigger distance or simulated speed')
    root = args.out.resolve()
    root.mkdir(parents=True)
    cv2.setNumThreads(1)
    sys.path.insert(0,str(OLD/'ray'))
    from raymap import Mesh
    mesh = Mesh()
    edgeMap = EdgeMap(TRACK/'map/segments.npz',mesh)
    if args.flow=='geometry':
        sensor=Downward(seed=args.seed,mesh=mesh)
    else:
        from perception.rmuc2027_down_lk import DownwardLK
        sensor=DownwardLK(seed=args.seed,mesh=mesh)
    front = FrontRenderer(library=args.build/'front/select.so')
    nav = Navigator(sensor,edgeMap)
    mission = Mission(args.route,args.speed,args.trigger,args.gap)
    if args.restart_from_estimate:
        from perception.rmuc2027_seed_vio import SeedVio
        mission.aided=True
        start=sihConfig(root)
        vio=SeedVio(args.build/'vio/seed_vio',start,root/'vio')
        # After launch a near-still camera may still be accelerating or rotating.
        restart=start.with_name('airborne.yaml')
        text=start.read_text()
        if text.count('try_zupt: 1')!=1:
            raise ValueError('expected stationary launch profile')
        restart.write_text(text.replace('try_zupt: 1','try_zupt: 0'))
        vio.config=str(restart)
    else:
        vio=LiveVio(args.build/'vio/live_vio',sihConfig(root),root/'vio')
    params = vars(args).copy()
    (root/'case.json').write_text(json.dumps(params,default=str,indent=2))
    prev = nextDown = nextImg = lastImg = first = lastCmd = 0.
    smooth = None
    rows = []
    events = []
    frame = 0
    globalDone = False
    names = 't stage tx ty tz tvx tvy tvz tyaw x y z vx vy vz yaw raw_yaw distance flow_q tag epoch fresh imu_age support lines marks residual sigma confirm locked roll pitch thrust armed offboard landed last_flow last_alt last_vio last_fix frame tpitch troll flow_vf flow_vl lk_count updates coupled last_coupled streak vio_ok accepted lk_reason'.split()
    try:
        with Vehicle(root,args.instance,args.factor) as vehicle, (root/'track.csv').open('x',buffering=1) as stream:
            writer=csv.writer(stream)
            writer.writerow(names)
            for t,truth,rot,speed in vehicle.states(220.):
                if vehicle.att is None or len(vehicle.imu)<4 or t<=prev:
                    continue
                # Interpolate quantized HIL coordinates for simulated cameras only.
                if smooth is None:
                    smooth=truth.copy()
                    first=t
                    lastImg=t-.01
                else:
                    smooth+=speed*(t-prev)
                    smooth+=.09*(truth-smooth)
                prev=t
                if t-first>85:
                    mission.change(t,'abort','timeout')
                    break
                if t<nextDown:
                    continue
                nextDown=t+.030
                with sensorStep(vehicle):
                    if abs(t-vehicle.imu[-1][0])>.032:
                        mission.change(t,'abort','imu_age')
                        break
                    samples=simImu(vehicle.imu,nav.lastDown or t-.01,t)
                    if args.flow=='geometry':
                        obs=sensor.sample(t,smooth,rot)
                    else:
                        gyro=samples[:,1:4].mean(0)*[1.,-1.,-1.]
                        sensor.blank=args.flow=='blank' and mission.fault is not None
                        obs=sensor.sample(t,smooth,rot,gyro_frd=gyro)
                    nav.processDown(t,obs,vehicle.att,samples[:,4:7].mean(0),mission.stage=='boot')
                    state=None
                    nav.fix=None
                    if t>=nextImg:
                        frame+=1
                        nextImg=(nextImg+.10 if nextImg else t+.1)
                        inertial=simImu(vehicle.imu,lastImg,t)
                        lastImg=t
                        lost=mission.fault is not None and t<mission.fault+mission.outage
                        image=None if lost else front.render(smooth,rot)
                        state=vision(t,image,inertial,vio,mission,nav,vehicle.att)
                        active=mission.stage in ('takeoff','entry','out','back_entry','home')
                        check=mission.stage in ('settle','probe') and mission.scanAt is not None
                        if (active and image is not None and frame%4==0) or (check and (mission.stage=='probe' or frame%5==0)):
                            before=nav.pos[:2].copy()
                            second=(mission.stage=='probe' and t-mission.since>=4.35
                                    and not mission.crossChecked)
                            if (check and (not globalDone or t-nav.lastFix>1. or second)
                                    and np.linalg.norm(nav.vel[:2])<.25):
                                prior=nav.pose(vehicle.att)
                                result=relock(edgeMap,image,prior)
                                events.append(dict(t=t,stage='search',reason=result['reason'],
                                    support=int(result['support']),residual=result['residual']))
                                globalDone=False
                                mission.confirm=0
                                mission.crossChecked=False
                                if result['ok']:
                                    nav.applyDelta(result['pose'][:4]-prior[:4])
                                    globalDone=True
                                    if second:
                                        mission.crossChecked=True
                                        mission.status.append([t,'second_view',''])
                            approach=(mission.aided and mission.stage=='home' and t-nav.lastFix>.70
                                      and t-nav.lastTag>.25 and np.linalg.norm(nav.vel[:2])<.8)
                            valid=nav.align(t,image,vehicle.att,check or approach)
                            if check:
                                # A change of map reference must not command a jump while holding.
                                mission.goal+=nav.pos[:2]-before
                                ok=globalDone and valid and relockEvidence(nav.fix)
                                mission.confirm=mission.confirm+1 if ok else 0
                                if mission.confirm>=3 and competingYaw(edgeMap,image,nav.pose(vehicle.att)):
                                    mission.confirm=0
                            if nav.fix is not None:
                                events.append(dict(t=t,stage=mission.stage,reason=nav.fix.reason,
                                    valid=bool(valid),n=int(nav.fix.count),marks=int(nav.fix.markings),
                                    rms=float(nav.fix.residual),sigma=float(nav.fix.sigma),
                                    delta=None if nav.fix.update is None else nav.fix.update.tolist()))
                        if frame%5==0 or check:
                            save(root/f'front_{frame:04d}.jpg',image)
                        if 'flow_image' in obs and frame%5==0:
                            save(root/f'flow_{frame:04d}.png',obs['flow_image'])
                    stage=mission.stage
                    mission.step(t,nav,vehicle.armed,vehicle.offboard,obs['distance'])
                    if stage!=mission.stage or (nav.tag is not None and frame%6==0):
                        save(root/f'down_{frame:04d}.jpg',obs['tag_image'])
                    if mission.stage=='boot' and t-first>3 and t-lastCmd>1:
                        if not vehicle.offboard:
                            vehicle.command(176,1,6)
                        elif t-first>6:
                            vehicle.command(400,1)
                        lastCmd=t
                        if t-first>18:
                            mission.change(t,'abort','no_arm')
                    control=mission.control(t,nav)
                    if mission.stage!='abort':
                        vehicle.setAttitude(*control)
                    fix=nav.fix
                    row=[t,mission.stage,*truth,*speed,angles(rot)[0],*nav.pos,*nav.vel,nav.yaw,
                         angles(vehicle.att)[0],obs['distance'],obs['quality'],int(nav.tag is not None),
                         vio.epoch,int(state is not None and state['fresh']),t-vehicle.imu[-1][0],
                         fix.count if fix else 0,fix.lines if fix else 0,fix.markings if fix else 0,
                         fix.residual if fix else None,fix.sigma if fix else None,mission.confirm,
                         int(nav.locked),control[0],control[1],control[3],int(vehicle.armed),
                         int(vehicle.offboard),vehicle.landed,t-nav.lastFlow,t-nav.lastAlt,
                         t-nav.lastVio,t-nav.lastFix,frame,*angles(rot)[1:],
                         *(obs['velocity_flu'] if obs['velocity_flu'] is not None else (None,None)),obs.get('lk_count',0),
                         state['updates'] if state else None,nav.coupled,t-nav.lastCoupled,nav.streak,
                         int(nav.vioReady and t-nav.lastCoupled<=.25),nav.accepted,obs.get('lk_reason','')]
                    assert len(row)==len(names)
                    writer.writerow(row)
                    rows.append(row)
                    if mission.stage in ('abort','complete'):
                        break
    finally:
        vio.close()
        (root/'events.json').write_text(json.dumps(mission.status,indent=2))
        (root/'fixes.json').write_text(json.dumps(events))
    print('samples',len(rows),mission.stage,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--instance',type=int,required=True)
    parser.add_argument('--route',choices=['short','west','east'],default='short')
    parser.add_argument('--speed',type=float,default=1.)
    parser.add_argument('--trigger',type=float,default=1.8)
    parser.add_argument('--gap',type=float,default=1.5)
    parser.add_argument('--seed',type=int,default=20261220)
    parser.add_argument('--factor',type=float,default=2.)
    parser.add_argument('--flow',choices=['geometry','lk','blank'],default='lk')
    parser.add_argument('--sim-only',action='store_true',required=True)
    parser.add_argument('--restart-from-estimate',action='store_true',
                        help='Use estimated attitude and velocity on reset, with a staged dock approach')
    run(parser.parse_args())
