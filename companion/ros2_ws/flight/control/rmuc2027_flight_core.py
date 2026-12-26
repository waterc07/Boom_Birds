"""共用飞行控制。场地 ENU、机体 FLU，输入仅为估计状态和导航参考。"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

REFERENCE_HOVER = 9.80665/20.
BRIDGING = ('brake','settle','probe')


def limit(value, maximum):
    return value * min(1., maximum / max(1e-8, np.linalg.norm(value)))


@dataclass(frozen=True)
class AttitudeTarget:
    stamp: float
    quaternionWxyz: tuple
    thrust: float
    yawRate: float | None


def px4Target(stamp, control, yawFeed=None, *, offset=0.):
    """输出 PX4 本地 NED/FRD。offset 为场地航向与 PX4 局部系的差。"""
    roll,pitch,heading,thrust = control
    rate = -float(yawFeed) if yawFeed is not None else None
    if (not np.isfinite([stamp,offset,roll,pitch,heading,thrust]).all()
            or not 0. <= thrust <= .78 or (rate is not None and not np.isfinite(rate))):
        raise ValueError('invalid attitude target')
    q = Rotation.from_euler('ZYX',[offset-heading,-pitch,roll]).as_quat()
    return AttitudeTarget(stamp,tuple(np.roll(q,1)),float(thrust),rate)


def groundTarget(stamp, attitude):
    """解锁前保持当前局部航向，推力为零。输入为 PX4 局部 FLU 姿态。"""
    yaw = np.arctan2(attitude[1,0], attitude[0,0])
    return px4Target(stamp, (0., 0., yaw, 0.))


class FlightCore:
    def __init__(self,hover=REFERENCE_HOVER):
        if not 0.<hover<.78:
            raise ValueError('invalid hover thrust')
        self.hover = hover

    @staticmethod
    def send(vehicle,control,yawFeed=None):
        if yawFeed is None:
            vehicle.setAttitude(*control)
        else:
            vehicle.setAttitude(*control,yawFeed=yawFeed)

    def track(self,t,nav,attitude,goal,heading,feed,stage,ground,*,mission=None,cap=np.inf,up=None):
        """点目标传 feed=None。时间参数化轨迹传 ENU 速度前馈。"""
        if up is None:
            up = attitude[:,2]
        target = goal[:2]
        vel = nav.vel[:2]
        gain = (1.78 if getattr(mission,'customBoxes',False) and stage=='out'
                and mission.speed>1.8 and getattr(mission,'bypass',None) is None else 1.57)
        desired = gain*(target-nav.pos[:2]-.19*vel)
        if feed is not None:
            desired += feed[:2]
        desired = limit(desired,cap)
        braking = False
        accelerationLimit = 2.65
        if mission is not None:
            highSpeed = mission.speed>1.8 and stage in ('out','brake')
            # 高速段先按最近一次有效里程计的年龄制动，状态机仍按 250 ms 确认断流。
            slowAided = (getattr(mission,'moving',False) and mission.restored is not None and
                         np.linalg.norm(target-nav.pos[:2])<.55 and np.linalg.norm(vel)<.45 and
                         t-nav.lastFlow<.12 and t-nav.lastAlt<.12 and t-nav.lastFix<.25)
            if highSpeed and stage=='out' and getattr(mission,'departProbe',False):
                slowAided = True
            if slowAided:
                desired = limit(desired,.32)
            if highSpeed and stage=='out' and getattr(mission,'shortBridge',False):
                # 仅沿重定位后剩余的短直线低速取视差。避障制动的优先级更高。
                desired = limit(desired,.60)
                slowAided = True
            braking = stage=='brake' or (highSpeed and not slowAided and t-nav.lastVio>.125) or getattr(mission, 'tofBrake', False)
            if braking:
                desired = np.zeros(2)
            accelerationLimit = (5.2 if braking else 4.20) if highSpeed else 2.65
            if highSpeed and not braking:
                if mission.speed > 3.:
                    # 超过 3 m/s 的东线仿真保留制动限幅，放宽加速段的阻力补偿。
                    accelerationLimit = min(5.2, 4.45 + 1.2*(mission.speed-3.),
                                            3.37 + 1.27*(mission.speed-3.) + max(0.,2.8-np.linalg.norm(vel)))
                else:
                    accelerationLimit = min(accelerationLimit,3.37+max(0.,2.80-np.linalg.norm(vel)))
            if highSpeed and not braking and getattr(mission, 'speedGuard', None) is not None:
                # 限制前冲俯角，在 53° 垂直视场里保留水平航路。
                accelerationLimit = min(accelerationLimit, 3.45)
        accel = limit(1.20*desired+2.40*(desired-vel),accelerationLimit)
        if mission is not None:
            # 末段样条的终速为零，机体仍可能越过板心。标签锁住后由位置环收尾。
            if not braking and getattr(mission,'egoRef',None) is not None and not getattr(mission,'dockCapture',False):
                p,v,a = mission.egoRef
                # 175 g 机型从姿态指令到倾角响应约 0.2 s。误差与样条在同一时刻比较。
                delay = .22
                nowAccel = 9.81*up[:2]-1.2*vel
                predicted = nav.pos[:2]+delay*(vel+.5*delay*nowAccel)
                dv = v-vel-delay*nowAccel
                accel = limit(.94*a+1.2*v+4.1*(p-predicted)+2.15*dv,3.55)
            if stage=='settle' and not getattr(mission,'moving',False):
                if mission.speed>1.8:
                    mission.hoverAccel += .35*(limit(accel,.85)-mission.hoverAccel)
                else:
                    mission.hoverAccel += .20*(limit(accel,.40)-mission.hoverAccel)
                accel = mission.hoverAccel
            if stage=='descend':
                clearance = nav.pos[2]-mission.dockZ
                if not braking:
                    accel += mission.centerCorrection(t,nav,clearance)
                accel *= np.clip((clearance-.08)/.10,0.,1.)
        # 转弯时按目标航向分解加速度。
        turn = getattr(mission,'coldRoute',False) or (stage in BRIDGING and getattr(mission,'activeHeading',None) is not None)
        moving = getattr(mission,'moving',False)
        spline = getattr(mission,'egoRef',None) is not None
        enuYaw = heading if turn or moving or spline else nav.yaw if feed is None else np.arctan2(attitude[1,0],attitude[0,0])
        fwd,left = Rotation.from_euler('z',-enuYaw).apply(np.r_[accel,0.])[:2]
        fast = moving or getattr(mission,'coldRoute',False)
        descent = .34 if fast and nav.pos[2]-ground>.18 else .235
        vz = (goal[2]-nav.pos[2])*1.90
        if feed is not None:
            vz += feed[2]
            descent = .65
        vz = np.clip(vz,-descent,1. if feed is not None else .45)
        az = 3.7*(vz-nav.vel[2])
        force = np.hypot(9.80665+az,np.linalg.norm(accel))
        roll,pitch = -left/9.81,fwd/9.81
        if ((mission is not None and mission.speed>1.8 and stage in ('out','brake','settle'))
                or (stage in ('out','home') and moving) or spline):
            # 大倾角时桨盘阻力带有竖直分量，按最近的估计姿态补偿。
            force = (9.80665+az+1.20*nav.vel[2])/max(.75,up[2])-1.20*(up@nav.vel)
            pitch = np.arctan2(fwd,9.80665+az)
            roll = np.arctan2(-left,np.hypot(9.80665+az,fwd))
        thrust = np.clip(force/20.,.36,.62)*self.hover/REFERENCE_HOVER
        return roll,pitch,heading,thrust
