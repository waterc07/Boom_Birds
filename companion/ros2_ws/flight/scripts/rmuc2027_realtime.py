"""27UC 单目断流回库。仅使用本机 PX4 SIH，仿真倍率固定为 1。"""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
import csv
import json
import os
from pathlib import Path
import re
import sys
import socket
import struct
import time
from threading import Lock
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from simulation.airframes.rmuc2027_airframe175 import select
from navigation.rmuc2027_fusion import (TimedNavigator, rangeGeometry, retrySeed, retryVelocity, search, slope)
from perception import rmuc2027_down_lk as down_lk
from perception import rmuc2027_downward as downward
from perception import rmuc2027_edge_fit as edge_fit
from simulation.sensors import rmuc2027_front_render as front_render
from navigation import rmuc2027_recovery as recovery
from navigation import rmuc2027_relock as map_relock
from simulation.sih import rmuc2027_sih as sih
from scripts.rmuc2027_closed_loop import simImu, save, sihConfig, OLD, TRACK
from perception.rmuc2027_down_lk import DownwardLK
from perception.rmuc2027_edge_fit import EdgeMap
from simulation.sensors.rmuc2027_fast_front import FastFront
from navigation.rmuc2027_recovery import Mission, Navigator, angles, limit
from navigation.rmuc2027_relock import relock
from perception.rmuc2027_seed_vio import SeedVio, estimateVector
from simulation.sih.rmuc2027_sih import Vehicle, YAW0
from navigation.rmuc2027_track import competingYaw, validFix, relockEvidence, wrap, radiansPose


class PacketClock:
    """WSL x86_64 的 SO_TIMESTAMPNS。用内核接收时间区分积压和计算耗时。"""
    option = getattr(socket,'SO_TIMESTAMPNS',35)

    def __init__(self, sock):
        self.sock = sock
        sock.setsockopt(socket.SOL_SOCKET,self.option,1)
        self.arrival = None

    def __getattr__(self, name):
        return getattr(self.sock,name)

    def recvfrom(self, size):
        data,control,_,addr = self.sock.recvmsg(size,socket.CMSG_SPACE(16))
        for level,kind,stamp in control:
            if level==socket.SOL_SOCKET and kind==self.option:
                sec,nsec = struct.unpack('@ll',stamp)
                self.arrival = sec*10**9+nsec
                return data,addr
        raise RuntimeError('missing SO_TIMESTAMPNS')

    def age(self):
        return (time.time_ns()-self.arrival)*1e-9


class RealtimeMission(Mission):
    def control(self, t, nav):
        roll,pitch,heading,thrust = super().control(t,nav)
        sweep = np.pi/4 if self.route=='east' else 1.55
        if self.stage=='probe':
            heading = min(heading,YAW0+sweep)
        if self.stage in ('home','back_entry') and t-self.restored<3.4:
            # 转向时沿已确认的返航段缓行，保留三角化需要的视差。
            age = t-self.restored
            heading = YAW0+max(0.,sweep-.50*age)
            target = self.entry if self.stage=='back_entry' else self.approach
            desired = limit(target-nav.pos[:2],min(.48,.20+.27*age))
            accel = limit(desired+2.3*(desired-nav.vel[:2]),1.65)
            fwd,left = Rotation.from_euler('z',-heading).apply(np.r_[accel,0.])[:2]
            roll,pitch = -left/9.81,fwd/9.81
            vz = np.clip((self.targetZ-nav.pos[2])*1.7,-.26,.43)
            az = vz+3.1*(vz-nav.vel[2])
            thrust = np.clip(np.hypot(9.80665+az,np.linalg.norm(accel))/20.,.36,.62)
        return roll,pitch,heading,thrust


def configure(root, binary, guarded, airframe=None, *, denseRestart=False, survey=False, blindScan=False, waypoint=False):
    start = sihConfig(root)
    if airframe is not None and airframe.name=='175g':
        airframe.calibrate(start.with_name('kalibr_imucam_chain.yaml'))
    restart = start.with_name('airborne.yaml')
    text = start.read_text()
    options = dict(try_zupt=0, fi_max_dist=20., num_pts=285, min_px_dist=10, fast_threshold=8)
    if (survey or blindScan or waypoint) and guarded:
        # 导航估计直接初始化时跳过 OpenVINS 常规初始化后的 set_num_features。
        # 大角度转向前需显式设置跟踪点预算，否则沿用初始化的 50 点。
        options['init_max_features'] = options['num_pts']
    for key,value in options.items():
        text,n = re.subn(r'(?m)^'+key+':.+$', key+': '+str(value), text)
        if n!=1:
            raise ValueError(key)
    restart.write_text(text)
    vio = SeedVio(binary,restart if guarded else start,root/'vio')
    if denseRestart:
        # 仅重定位后提高单目特征预算，起飞和首段沿用原配置。
        restart = start.with_name('relocalized.yaml')
        restart.write_text(text.replace('num_pts: 285','num_pts: 400')
                               .replace('min_px_dist: 10','min_px_dist: 8'))
    vio.config = str(restart)
    return vio


def camera(front, xyz, rot, capture, vio, imu, seed, writer, path, rgb=None):
    from navigation.rmuc2027_navigation import processImage
    image = front.render(xyz,rot) if rgb is None else rgb
    return processImage(front,image,capture,vio,imu,seed,writer,path)


class MapWorker:
    def __init__(self, pool, edges, events):
        self.pool, self.edges, self.events = pool,edges,events
        self.job = None
        self.firstYaw = None
        self.matched = False
        self.begin = -10.

    def send(self, t, capture, gray, mission, nav):
        stamp,prior,_,shift,_ = capture
        if self.job or t-stamp>.16:
            return
        check = mission.stage in ('settle','probe') and mission.scanAt is not None
        active = mission.stage in ('takeoff','entry','out','back_entry','home')
        if not check and not active:
            return
        second = (check and self.matched and mission.stage=='probe' and t-mission.since>=4.35
                  and not mission.crossChecked and abs(wrap(prior[3]-self.firstYaw))>=.44)
        full = check and (not self.matched or second) and np.linalg.norm(nav.vel[:2])<.25
        wide = check or (mission.stage=='home' and t-nav.lastFix>.70
                         and t-nav.lastTag>.25 and np.linalg.norm(nav.vel[:2])<.8)
        if not check and stamp-self.begin<.16:
            return
        self.begin = stamp
        if full:
            future = self.pool.submit(search,self.edges,gray,prior)
        else:
            future = self.pool.submit(self.edges.register,gray,prior,wide,rangeAided=t-nav.lastAlt<.12)
        self.job = future,capture,full,second,wide,check

    def poll(self, t, mission, nav):
        if self.job is None or not self.job[0].done():
            return
        future,capture,full,second,wide,check = self.job
        self.job = None
        stamp,prior,_,shift,_ = capture
        age = t-stamp
        result = future.result()
        if age>(1.85 if full else .24) or (check and mission.stage not in ('probe','settle')):
            self.events.append(dict(t=t,stamp=stamp,stage='late',reason='expired'))
            return
        before = nav.pos[:2].copy()
        if full:
            self.events.append(dict(t=t,stamp=stamp,stage='search',reason=result['reason'],
                               support=int(result['support']),residual=result['residual']))
            mission.confirm = 0
            if result['ok']:
                delta = result['pose'][:4]-prior[:4]-(nav.shift-shift)
                delta[3] = wrap(delta[3])
                if t-nav.lastAlt<.12:
                    delta[2] = 0.
                nav.applyDelta(delta)
                if not self.matched:
                    self.firstYaw = wrap(prior[3]+delta[3])
                self.matched = True
                if second:
                    mission.crossChecked=True
                    mission.status.append([t,'second_view',''])
        else:
            nav.fix = fix = result
            valid = validFix(fix)
            # 靠近机库时，拒绝只有单类边缘支持的修正。
            if (check and not mission.crossChecked) or mission.stage=='home':
                valid = valid and relockEvidence(fix)
            if valid:
                delta = fix.update*(.60 if wide else .46)
                if t-nav.lastAlt<.12:
                    delta[2] = 0.
                nav.applyDelta(delta)
                nav.lastFix = stamp
                nav.goodFix += 1
            if check:
                ok = self.matched and valid and relockEvidence(fix)
                mission.confirm = mission.confirm+1 if ok else 0
            self.events.append(dict(t=t,stamp=stamp,stage=mission.stage,reason=fix.reason,
                              valid=bool(valid),n=int(fix.count),marks=int(fix.markings),
                              rms=float(fix.residual),sigma=float(fix.sigma),
                              delta=None if fix.update is None else fix.update.tolist()))
        if check:
            mission.goal += nav.pos[:2]-before


def trySeed(t, mission, nav, attitude):
    if not (mission.stage=='probe' and mission.crossChecked and mission.confirm>=3
            and t-mission.since>=5 and np.linalg.norm(nav.vel)<.18 and t-nav.lastFix<.21):
        return None
    vz = slope(nav.altitudes,t)
    if vz is None or abs(vz)>.16:
        return None
    mission.goal = mission.hold.copy()
    mission.confirm = 0
    mission.resetAt = t
    mission.status.append([t,'new_epoch',''])
    nav.epoch += 1
    velocity = nav.vel.copy()
    velocity[2] = vz
    return Rotation.from_euler('z',nav.yawOffset).as_matrix() @ attitude, velocity


# 旧模块在导入时各自保存了安装向量。整个仿真进程一次只跑一个机型，线程退出后恢复。
_GEOMETRY_LOCK = Lock()


@contextmanager
def geometry(airframe, center=None):
    with _GEOMETRY_LOCK, ExitStack() as stack:
        if airframe.name == '175g':
            if center is not None:
                stack.enter_context(patch.object(downward, 'CENTER', center))
                stack.enter_context(patch.object(recovery, 'CENTER', center))
            dock = airframe.dock(downward.CENTER)
            sensors = airframe.sensors
            for module, attributes in (
                    (sih, dict(DOCK=dock)),
                    (recovery, dict(DOCK=dock, RANGE=sensors['range'])),
                    (downward, dict(CAMERA=sensors['down'], FLOW=sensors['flow'], RANGE=sensors['range'])),
                    (down_lk, dict(FLOW=sensors['flow'])),
                    (front_render, dict(LEVER=airframe.front)),
                    (edge_fit, dict(LEVER=airframe.front)),
                    (map_relock, dict(LEVER=airframe.front))):
                stack.enter_context(patch.multiple(module, **attributes))
        yield


def run(args):
    airframe = select(args.airframe, args.model_dir)
    with geometry(airframe):
        _run(args, airframe)


def _run(args, airframe):
    if not (.25<=args.gap<=6 and .1<=args.trigger<=6 and .5<=args.speed<=1.8):
        raise ValueError('invalid outage, trigger distance or simulated speed')
    root = args.out.resolve()
    root.mkdir(parents=True)
    airframe.write(root, downward.CENTER)
    cv2.setNumThreads(1)
    sys.path.insert(0,str(OLD/'ray'))
    from raymap import Mesh
    mesh = Mesh()
    edges = EdgeMap(TRACK/'map/segments.npz',mesh)
    sensor = DownwardLK(seed=args.seed,mesh=mesh)
    front = FastFront(library=args.build/'front/fast.so')
    nav = TimedNavigator(sensor,edges)
    mission = RealtimeMission(args.route,args.speed,args.trigger,args.gap)
    mission.aided = True
    vio = configure(root,args.vio,args.guarded,airframe)
    launchPending = args.guarded
    drained = 0
    settings = vars(args).copy()
    settings.update(factor=1.,restart_from_estimate=True, dock_world_m=sih.DOCK.tolist())
    (root/'case.json').write_text(json.dumps(settings,default=str,indent=2))
    prev = nextDown = nextImg = lastImg = first = lastCmd = 0.
    smooth = None
    rows = []
    events = []
    frame = 0
    pending = None
    names = 't stage tx ty tz tvx tvy tvz tyaw x y z vx vy vz yaw raw_yaw distance flow_q tag epoch fresh imu_age support lines marks residual sigma confirm locked roll pitch thrust armed offboard landed last_flow last_alt last_vio last_fix frame tpitch troll flow_vf flow_vl lk_count updates coupled last_coupled streak vio_ok accepted lk_reason vio_stamp vel_diff wall dispatch skipped queue_s drained'.split()
    skipped = 0
    try:
        with ExitStack() as stack:
            imuFile = stack.enter_context((root/'inputs.csv').open('x'))
            pool = stack.enter_context(ThreadPoolExecutor(max_workers=2))
            mapper = MapWorker(pool,edges,events)
            recorded = csv.writer(imuFile)
            recorded.writerow('epoch vio_stamp nimu t wx wy wz ax ay az'.split())
            stream = stack.enter_context((root/'track.csv').open('x',buffering=1))
            env = {'PX4_PARAM_'+k:str(value) for k,value in airframe.params.items()}
            with patch.dict(os.environ,env):
                vehicle = stack.enter_context(Vehicle(root,args.instance,1.))
            vehicle.socket.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,2**20)
            vehicle.socket = PacketClock(vehicle.socket)
            wall0 = time.monotonic()
            writer=csv.writer(stream)
            writer.writerow(names)
            for t,truth,rot,speed in vehicle.states(120.):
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
                queueAge = vehicle.socket.age()
                if queueAge < -.001 or (nav.lastDown is not None and t-nav.lastDown>.15):
                    mission.change(t,'abort','telemetry_stall')
                    break
                if queueAge>.010:
                    drained += 1
                    continue
                if round(abs(t-vehicle.imu[-1][0])*1e6)>32000:
                    if nav.lastDown is not None and t-nav.lastDown<.065:
                        continue
                    mission.change(t,'abort','imu_age')
                    break
                nextDown=t+.030
                wall = time.monotonic()-wall0
                samples=simImu(vehicle.imu,nav.lastDown or t-.01,t)
                gyro=samples[:,1:4].mean(0)*[1.,-1.,-1.]
                sensor.blank=args.flow=='blank' and mission.fault is not None
                obs=sensor.sample(t,smooth,rot,gyro_frd=gyro)
                height,touch_range = rangeGeometry(airframe,obs,vehicle.att)
                nav.processDown(t,obs,vehicle.att,samples[:,4:7].mean(0),mission.stage=='boot')
                if mission.stage=='boot':
                    # 同已知库位一样，起飞前机头对准停机板的约定方向。
                    nav.yawOffset = wrap(YAW0-angles(vehicle.att)[0])
                if nav.lastAlt==t:
                    nav.altitudes.append((t,height))
                state = nav.fix = nav.diff = None
                mapper.poll(t,mission,nav)
                lost = mission.fault is not None and t<mission.fault+mission.outage
                if pending and pending.done():
                    capture,gray,reply = pending.result()
                    pending = None
                    if not lost and (mission.fault is None or capture[0]>=mission.fault+mission.outage):
                        if reply and nav.accept(t,capture,reply):
                            state = reply
                        mapper.send(t,capture,gray,mission,nav)
                velocity = retryVelocity(t,nav,mission) if args.retry else None
                # 本控制周期已经消费了上一代结果，下一周期再切代。
                if velocity is not None and state is not None:
                    nextImg = t+.025
                if t>=nextImg and not lost:
                    if pending is not None:
                        skipped += 1
                    else:
                        nextImg = t+.030
                        frame += 1
                        seed = None
                        if mission.fault is not None and mission.resetAt is None:
                            if not mission.online:
                                mission.online=True
                                mission.status.append([t,'camera_on',''])
                            if mission.quiet and mission.scanAt is None:
                                mission.scanAt=t
                            seed = trySeed(t,mission,nav,vehicle.att)
                        elif velocity is not None:
                            seed = retrySeed(t,nav,mission,vehicle.att,velocity)
                        inertial = None
                        if launchPending and mission.stage=='takeoff':
                            # 在库顶开始上升时，以已估计的姿态与速度建立局部系。
                            orient = Rotation.from_euler('z',nav.yawOffset).as_matrix() @ vehicle.att
                            vio.pending = estimateVector(orient,nav.vel)
                            mission.status.append([t,'launch_seed',''])
                            launchPending = False
                            lastImg = t-.01
                        if not launchPending and (mission.fault is None or mission.resetAt is not None):
                            inertial = simImu(vehicle.imu,t-.01 if seed else lastImg,t)
                            lastImg=t
                        path = root/f'front_{frame:04d}.jpg' if frame%5==0 else None
                        pending = pool.submit(camera,front,smooth.copy(),rot,nav.snapshot(t,vehicle.att),
                                              vio,inertial,seed,recorded,path)
                        if frame%5==0:
                            save(root/f'flow_{frame:04d}.png',obs.get('flow_image'))
                stage=mission.stage
                mission.step(t,nav,vehicle.armed,vehicle.offboard,touch_range)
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
                roll,pitch,heading,thrust=mission.control(t,nav)
                control=(roll,pitch,heading,thrust*airframe.hover/(9.80665/20.))
                if mission.stage!='abort':
                    vehicle.setAttitude(*control)
                fix=nav.fix
                row=[t,mission.stage,*truth,*speed,angles(rot)[0],*nav.pos,*nav.vel,nav.yaw,
                     angles(vehicle.att)[0],obs['distance'],obs['quality'],int(nav.tag is not None),
                     nav.epoch,int(state is not None and state['fresh']),t-vehicle.imu[-1][0],
                     fix.count if fix else 0,fix.lines if fix else 0,fix.markings if fix else 0,
                     fix.residual if fix else None,fix.sigma if fix else None,mission.confirm,
                     int(nav.locked),control[0],control[1],control[3],int(vehicle.armed),
                     int(vehicle.offboard),vehicle.landed,t-nav.lastFlow,t-nav.lastAlt,
                     t-nav.lastVio,t-nav.lastFix,frame,*angles(rot)[1:],
                     *(obs['velocity_flu'] if obs['velocity_flu'] is not None else (None,None)),obs.get('lk_count',0),
                     state['updates'] if state else None,nav.coupled,t-nav.lastCoupled,nav.streak,
                     int(nav.vioReady and t-nav.lastCoupled<=.25),nav.accepted,obs.get('lk_reason',''),
                     state['t'] if state else None,nav.diff,wall,time.monotonic()-wall0,skipped,queueAge,drained]
                assert len(row)==len(names)
                writer.writerow(row)
                rows.append(row)
                if mission.stage in ('abort','complete'):
                    break
            if pending:
                pending.result()
            if mapper.job:
                mapper.job[0].result()
    finally:
        vio.close()
        (root/'events.json').write_text(json.dumps(mission.status,indent=2))
        (root/'fixes.json').write_text(json.dumps(events))
    print('samples',len(rows),mission.stage,flush=True)


def arguments(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--airframe', choices=('175g','340g'), default='175g',
                        help='默认 175g CAD 左前单目，340g 复跑用中线单目')
    parser.add_argument('--model-dir', type=Path, help='175g model.sdf 所在目录，其上两级含 dynamics.json')
    parser.add_argument('--build',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--instance',type=int,required=True)
    parser.add_argument('--route',choices=['short','west','east'],default='short')
    parser.add_argument('--speed',type=float,default=1.)
    parser.add_argument('--trigger',type=float,default=1.8)
    parser.add_argument('--gap',type=float,default=1.5)
    parser.add_argument('--seed',type=int,default=20261220)
    parser.add_argument('--vio',type=Path,required=True)
    parser.add_argument('--flow',choices=['lk','blank'],default='lk')
    parser.add_argument('--sim-only',action='store_true',required=True)
    parser.add_argument('--retry',action='store_true')
    parser.add_argument('--guarded',action='store_true')
    return parser.parse_args(argv)


if __name__=='__main__':
    run(arguments())
