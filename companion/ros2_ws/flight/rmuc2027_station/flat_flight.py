"""仅运行本机实例 7 的 175 g 空地 SITL。使用带误差的合成角流、测距及 Gazebo 前视 RGB。"""
from pathlib import Path
import json
import math
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from rmuc2027_station.flat_plan import world
from flat_vehicle import vehicle
from perception.rmuc2027_radar import detect, RadarAid
from perception.rmuc2027_radar_board import Board
from simulation.rmuc2027_airframe175 import select
from navigation.rmuc2027_flat_navigation import FlatNavigation


def status(root,state,message,observed=0.):
    tmp=root/'live.tmp'
    tmp.write_text(json.dumps(dict(state=state,message=message,observed_s=round(observed,3))))
    tmp.replace(root/'live.json')


def image(root,raw,pose,team,radar,target):
    rgb=np.frombuffer(raw,'u1').reshape(480,640,3)
    bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
    obs=detect(cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY),*pose[4:]) if radar else None
    if obs:
        for uv in obs.pixels:
            cv2.circle(bgr,tuple(np.rint(uv).astype(int)),5,(255,75,255),1)
    found=False
    if target:
        # 训练板两侧为同色竖条。两类板尺寸接近，类别由场景指定。
        c=0 if team=='blue' else 2
        a=rgb[:,:,c].astype('i2')
        mask=((a>42)&(a>rgb[:,:,1]*1.6)&(a>rgb[:,:,2-c]*1.6)).astype('u1')
        boxes=[cv2.boundingRect(cnt) for cnt in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]]
        bars=sorted((x,y,w,h) for x,y,w,h in boxes if h>6 and h>2*w)
        for x,y,w,h in bars:
            for u,v,s,k in bars:
                if .65*h<u-x<1.8*h and abs(y-v)<.28*h and abs(h-k)<.3*h:
                    cv2.rectangle(bgr,(x-3,y-5),(u+s+3,v+k+5),(70,235,180),2)
                    found=True
    cv2.imwrite(str(root/'new.jpg'),bgr)
    (root/'new.jpg').replace(root/'front.jpg')
    if obs and not (root/'R7.jpg').exists():
        cv2.imwrite(str(root/'R7.jpg'),bgr)
    if found and not (root/'detected.jpg').exists():
        cv2.imwrite(str(root/'detected.jpg'),bgr)
    return obs,found


def fly(root,plan,v,stream,pool):
    start=plan['start']
    board=plan['radar']
    target=plan['target']
    lever=select('175g').front
    if board:
        yaw=math.radians(board['yaw'])
        normal=np.array([math.cos(yaw),math.sin(yaw),0.])
        model=Board(plan['team'],np.array(world(board)),np.cross([0,0,1],normal),normal,0.,'simulation')
        aid=RadarAid(model,lever,stream,simulation=True)
    prev=first=armed=pending=None
    nextCmd=nextImage=nextWrite=0.
    longest=duration=0.
    lastVisit=None
    stamp=-1.
    visible=seen=False
    wall=time.monotonic()
    log=(root/'frames.jsonl').open('x',buffering=1)
    for t,pos,r,vel in v.states(1800.):
        if prev is not None and t-prev<.019:
            continue
        if first is None:
            first=t
            previous=pos
        dt=t-prev if prev is not None else .02
        prev=t
        if dt>.25:
            raise RuntimeError('遥测超过 250 ms 未更新')
        if r[2,2]<.65:
            raise RuntimeError('姿态超限')
        yaw,pitch,roll=Rotation.from_matrix(v.att).as_euler('ZYX')
        slant=pos[2]/r[2,2]
        rate=(r.T@(pos-previous))[:2]/(dt*slant)
        previous=pos
        measured=v.errors.rates(rate)
        if t==first:
            flight=FlatNavigation(plan,v.hover,slant*v.att[2,2])
            nav=flight.nav
        flight.measure(t,dt,v.att,measured,slant)
        if not v.armed:
            if armed is not None:
                if flight.touch is None:
                    raise RuntimeError('提前上锁')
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
            flight.core.send(v,(0.,0.,math.radians(start['yaw']),0.))
            continue
        if not v.offboard:raise RuntimeError('Offboard 已退出')
        if armed is None:
            armed=t
            wall=time.monotonic()
        i=int(flight.index)
        stage=flight.stage
        if pending is not None and pending.done():
            obs,found=pending.result()
            pending=None
            seen=obs is not None
            visible=found
            if board:
                aid.fuse(t,capture,obs,nav,stage)
            if stage=='observe':
                if found and distance<=1. and stable and t-capture[0]<.25:
                    if lastVisit is None or capture[0]-lastVisit>.35:
                        duration=0.
                    else:
                        duration+=capture[0]-lastVisit
                    longest=max(longest,duration)
                    lastVisit=capture[0]
                    if duration>1 and not (root/'observation.jpg').exists():
                        (root/'observation.jpg').write_bytes((root/'front.jpg').read_bytes())
                else:
                    lastVisit=None
        if pending is None and t>=nextImage and v.frontStream.queue:
            st,raw=v.frontStream.queue[-1]
            if stamp<st<=t+.02 and t-st<.14:
                stamp=st
                pose=np.r_[nav.pos,yaw,pitch,roll]
                capture=(stamp,pose,None,nav.shift.copy(),-100.)
                distance=math.dist(nav.pos+v.att@lever,world(target)) if target else math.inf
                stable=np.linalg.norm(nav.vel)<.15
                pending=pool.submit(image,root,raw,pose,plan['team'],board,target)
                nextImage=t+.08
        if t-stamp>.35:
            visible=seen=False
        cmd=flight.step(t,dt,v.att,returning=(root/'return.request').exists(),observed=longest)
        flight.core.send(v,cmd)
        if t>=nextWrite:
            nextWrite=t+.09
            row=dict(t=round(t-armed,3),stage='land' if stage=='complete' else stage,
                     x=float(pos[0]),y=float(pos[1]),z=float(pos[2]),yaw=math.degrees(yaw),
                     visible=visible,radar=seen,estimate=nav.pos.tolist(),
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
        plan=json.loads((root/'plan.json').read_text())['mission']
        path=root/'sitl'
        path.mkdir()
        status(root,'starting','等待 PX4 与 Gazebo 就绪')
        with vehicle(path,plan) as v,(root/'radar.jsonl').open('x') as stream,ThreadPoolExecutor(1) as pool:
            fly(root,plan,v,stream,pool)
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
