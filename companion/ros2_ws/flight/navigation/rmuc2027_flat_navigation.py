"""空地航迹推进。输入 ENU 姿态、机体系去旋角流、斜距和已确认的连续观测时长。"""
import math

import numpy as np
from control.rmuc2027_flight_core import FlightCore
from mission.rmuc2027_flat_plan import preview
from maps.rmuc2027_flat import world


class Flow:
    def __init__(self,origin):
        self.pos=np.array(origin,float)
        self.vel=np.zeros(3)
        self.shift=np.zeros(4)
        self.lastTag=self.lastFix=-100.
        self.locked=True

    def applyDelta(self,d):
        self.pos+=d[:3]
        self.shift+=d

    def measure(self,t,dt,att,rate,slant):
        # 输入为机体系去旋角流。高度由沿机身下轴的斜距换算。
        height=slant*att[2,2]
        planar=att[:,:2]@(rate*slant)
        vertical=(height-self.pos[2])/dt
        vel=planar+att[:,2]*((vertical-planar[2])/att[2,2])
        self.pos[:2]+=vel[:2]*dt
        self.pos[2]=height
        self.vel+=min(1.,dt/.065)*(vel-self.vel)
        self.lastFlow=self.lastAlt=t


class FlatNavigation:
    def __init__(self,plan,hover,ground):
        self.core=FlightCore(hover)
        self.hover=hover
        self.ground=ground
        self.plan=plan
        self.nav=Flow(world(plan['start']))
        self.nav.pos[2]=ground
        self.frames=preview(plan)['frames']
        self.index=0.
        self.armed=self.touch=None
        self.returning=False

    @property
    def stage(self):
        return self.frames[int(self.index)]['stage']

    def measure(self,t,dt,attitude,rate,slant):
        if not 0.<dt<=.25 or not math.isfinite(t):
            raise ValueError('invalid flow interval')
        if not np.isfinite(attitude).all() or attitude[2,2]<.65:
            raise ValueError('invalid attitude')
        rate=np.asarray(rate,dtype=float)
        if rate.shape!=(2,) or not np.isfinite(rate).all() or not 0.<slant<math.inf:
            raise ValueError('invalid flow or range')
        if hasattr(self.nav,'lastFlow') and t<=self.nav.lastFlow:
            raise ValueError('stale flow')
        self.nav.measure(t,dt,attitude,rate,slant)

    def step(self,t,dt,attitude,returning=False,observed=0.):
        """仅由已解锁且处于 Offboard 的调用方推进，返回姿态和推力候选值。"""
        if getattr(self.nav,'lastFlow',None)!=t or getattr(self,'lastStep',None)==t:
            raise ValueError('expected a new flow sample')
        if self.armed is None:
            self.armed=t
        self.lastStep=t
        nav=self.nav
        yaw=math.atan2(attitude[1,0],attitude[0,0])
        if returning and not self.returning and self.stage in ('takeoff','out','observe'):
            self.frames=preview(self.plan,self.index/10,(*nav.pos,math.degrees(yaw)))['frames']
            self.returning=True
        frames=self.frames
        i=min(int(self.index),len(frames)-1)
        f=frames[i]
        stage=f['stage']
        if t-self.armed>len(frames)*.3+40:
            raise RuntimeError('任务超时')
        if stage=='observe' and observed<5.1 and i+1<len(frames) and frames[i+1]['stage']!='observe':
            if not self.returning and t-self.armed<self.index/10+12:
                dt=0.
        goal=np.array(world(f))
        if stage in ('land','complete'):
            goal[2]=max(self.ground-.05,goal[2]-.035)
        delta=goal-nav.pos
        heading=math.radians(f['yaw'])
        err=math.remainder(heading-yaw,math.tau)
        settling=stage=='home' and frames[min(i+1,len(frames)-1)]['stage']=='land'
        if np.linalg.norm(delta)<(.065 if settling else .36) and abs(err)<.32 and (not settling or np.linalg.norm(nav.vel)<.14):
            self.index=min(len(frames)-1,self.index+10*dt)
        ahead=frames[min(i+2,len(frames)-1)]
        feed=(np.array(world(ahead))-np.array(world(f)))*5
        if stage=='home' and ahead['stage']=='land':
            feed*=0.
        if np.linalg.norm(delta)>.35 or abs(err)>.3:feed*=.3
        cmd=self.core.track(t,nav,attitude,goal,heading,feed,stage,self.ground)
        if stage in ('land','complete') and nav.pos[2]<self.ground+.028 and goal[2]<.065:
            if self.touch is None: self.touch=t
        if self.touch is not None:
            cmd=(0.,0.,heading,self.hover*.94 if t-self.touch<.25 else 0.)
            if t-self.touch>9:raise RuntimeError('接地后未自动上锁')
        return cmd
