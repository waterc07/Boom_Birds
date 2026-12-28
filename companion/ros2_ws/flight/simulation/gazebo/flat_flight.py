"""仅运行本机实例 7 的 175 g 空地 SITL。使用带误差的合成角流、测距及 Gazebo 前视 RGB。"""
from contextlib import ExitStack
from pathlib import Path
import json
import math
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from maps.rmuc2027_flat import world
from simulation.airframes.flat_vehicle import vehicle
from functools import partial
from mission.rmuc2027_route import readRoute, routePackage
from perception.rmuc2027_flat_vision import FlatVision
from navigation.rmuc2027_flight import FlatFlight
from navigation.rmuc2027_navigation import Telemetry
from control.rmuc2027_flight_core import groundTarget
from simulation.airframes.rmuc2027_airframe175 import select


def status(root,state,message,observed=0.):
    tmp=root/'live.tmp'
    tmp.write_text(json.dumps(dict(state=state,message=message,observed_s=round(observed,3))))
    tmp.replace(root/'live.json')


def record(root, bgr, obs, found):
    cv2.imwrite(str(root/'new.jpg'),bgr)
    (root/'new.jpg').replace(root/'front.jpg')
    if obs and not (root/'R7.jpg').exists():
        cv2.imwrite(str(root/'R7.jpg'),bgr)
    if found and not (root/'detected.jpg').exists():
        cv2.imwrite(str(root/'detected.jpg'),bgr)


def fly(root,plan,v,stream,pool,stack):
    start=plan['start']
    target=plan['target']
    vision=FlatVision(plan,select('175g').front,pool,log=stream,
                      record=partial(record,root),simulation=True)
    prev=first=armed=None
    nextCmd=nextWrite=0.
    wall=time.monotonic()
    log=stack.enter_context((root/'frames.jsonl').open('x',buffering=1))
    for t,pos,r,vel in v.states(1800.):
        if prev is not None and t-prev<.019:
            continue
        if first is None:
            first=t
            previous=pos
        dt=t-prev if prev is not None else .02
        prev=t
        if r[2,2]<.65:
            raise RuntimeError('姿态超限')
        slant=pos[2]/r[2,2]
        rate=(r.T@(pos-previous))[:2]/(dt*slant)
        previous=pos
        measured=v.errors.rates(rate)
        if t==first:
            port=FlatFlight(plan,hover=v.hover,ground=slant*v.att[2,2],vision=vision)
            stack.enter_context(port.record(root))
            flight=port.runtime
            nav=flight.nav
        i,stage=int(flight.index),flight.stage
        front=None
        if v.frontStream.queue:
            stamp,raw=v.frontStream.queue[-1]
            front=stamp,np.frombuffer(raw,'u1').reshape(480,640,3)
        data=Telemetry(t,v.att,v.imu,v.armed,v.offboard,v.grounded(t))
        down=dict(image_t=t,dt=dt,rate_flu=measured,distance=slant,quality=255)
        candidate=port.cycle(data,down,returning=(root/'return.request').exists(),front=front)
        longest=vision.longest
        if port.state == 'FAULT_LATCHED':
            raise RuntimeError(port.reason)
        if not v.armed:
            if port.state == 'COMPLETE':
                err=math.dist(pos[:2],world(start)[:2])
                row.update(stage='complete',t=round(t-armed,3),x=float(pos[0]),y=float(pos[1]),z=0.)
                print(json.dumps(row),file=log)
                ok=err<.2 and (not target or longest>=5 or flight.returning)
                msg=f'已自动上锁，回库偏差 {err*100:.1f} cm，飞行 {t-armed:.2f} s'
                if flight.returning:msg+='，手动回库'
                elif target and longest<5:msg+='，连续观测不足 5 s'
                status(root,'complete' if ok else 'failed',msg,longest)
                return
            if (root/'return.request').exists():
                raise RuntimeError('起飞前取消')
            if t-first>20:raise RuntimeError('解锁超时')
            if t-first>3 and t>=nextCmd:
                if not v.offboard:v.command(176,1,6)
                elif t-first>6:v.command(400,1)
                nextCmd=t+1
            v.sendTarget(groundTarget(t,data.attitude))
            continue
        if not v.offboard:raise RuntimeError('Offboard 已退出')
        if armed is None:
            armed=t
            wall=time.monotonic()
        if vision.duration>1 and not (root/'observation.jpg').exists():
            (root/'observation.jpg').write_bytes((root/'front.jpg').read_bytes())
        v.sendTarget(candidate)
        yaw=Rotation.from_matrix(port.attitude).as_euler('ZYX')[0]
        if t>=nextWrite:
            nextWrite=t+.09
            row=dict(t=round(t-armed,3),stage='land' if stage=='complete' else stage,
                     x=float(pos[0]),y=float(pos[1]),z=float(pos[2]),yaw=math.degrees(yaw),
                     visible=vision.visible,radar=vision.seen,estimate=nav.pos.tolist(),
                     flow_rad_s=measured.tolist(),flow_error=(measured-rate).tolist(),
                     imu_flu=v.imu[-1][1:7],ref=i,wall=time.monotonic()-wall)
            print(json.dumps(row),file=log)
            status(root,'running','PX4 SITL · Gazebo 175 g',longest)
    raise TimeoutError('仿真超时')


def run(root):
    lock=Path.home()/'workspace/Boom_Birds-local/.locks/px4-gazebo-7'
    lock.mkdir()
    try:
        (lock/'owner').write_text('flat '+str(root))
        cv2.setNumThreads(1)
        _,plan=readRoute(routePackage('flat',json.loads((root/'plan.json').read_text())['mission']))
        path=root/'sitl'
        path.mkdir()
        status(root,'starting','等待 PX4 与 Gazebo 就绪')
        with vehicle(path,plan) as v,(root/'radar.jsonl').open('x') as stream,ThreadPoolExecutor(1) as pool:
            with ExitStack() as stack:
                fly(root,plan,v,stream,pool,stack)
    finally:
        (lock/'owner').unlink(missing_ok=True)
        lock.rmdir()


if __name__=='__main__':
    root=Path(sys.argv[1])
    try:
        run(root)
    except Exception as e:
        status(root,'failed',str(e))
        raise
