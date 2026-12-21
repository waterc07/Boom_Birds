"""机载数据适配。驱动和 PX4 链路在调用方，输出候选姿态设定值，不发解锁命令。"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import dataclass
from threading import Lock

import numpy as np
from scipy.spatial.transform import Rotation

import rmuc2027_edge_fit as camera
import rmuc2027_plates as plates
import rmuc2027_relock as relock
from rmuc2027_down_lk import DownInput
from rmuc2027_downward import GroundMap, leverArm
from rmuc2027_guidance import MovingMap, TimedNavigator
from rmuc2027_navigation import FrontInput, NavigationRuntime, Telemetry
from rmuc2027_recovery import DockAnchor
from rmuc2027_tof_input import TofInput
from rmuc2027_waypoints import WaypointMission, MAX_WP_SPEED, number

_FLIP = np.diag([1.,-1.,-1.])
_calibration = Lock()


def px4Telemetry(stamp, attitudeWxyz, imuFrd, *, armed, offboard):
    """PX4 ATTITUDE_QUATERNION 和 HIGHRES_IMU。时间统一到曝光时钟，保留最近 200 条。"""
    q = np.asarray(attitudeWxyz,dtype=float)
    raw = np.array(imuFrd[-200:],dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1.)>.01:
        raise ValueError('invalid PX4 attitude')
    if (raw.ndim!=2 or raw.shape[1]!=7 or len(raw)<4 or not np.isfinite(raw).all()
            or not np.isfinite(stamp) or not 0 <= stamp-raw[-1,0] <= .032
            or np.any(np.diff(raw[:,0])<=0) or np.max(np.diff(raw[:,0]))>.032):
        raise ValueError('invalid PX4 IMU history')
    raw[:,[2,3,5,6]] *= -1
    attitude = _FLIP @ Rotation.from_quat(np.roll(q,-1)).as_matrix() @ _FLIP
    return Telemetry(stamp,attitude,raw,armed,offboard)


@dataclass(frozen=True)
class AttitudeTarget:
    stamp: float
    quaternionWxyz: tuple
    thrust: float
    yawRate: float | None


class OnboardInput:
    def __init__(self, runtime, downward):
        self.runtime = runtime
        self.downward = downward
        if runtime.mission.inject or runtime.gap is not None:
            raise ValueError('fault injection requires the simulator')

    def cycle(self, telemetry, down, tof=None):
        """down 由 downward.update 或 updateRates 生成。前视独立调用 runtime.front.push。"""
        r = self.runtime
        r.advance(telemetry,down)
        roll,pitch,heading,thrust = r.finish(telemetry,tof)
        m = r.mission
        if m.stage in ('abort','complete') or not telemetry.armed or not telemetry.offboard:
            return None
        if not np.isfinite([roll,pitch,heading,thrust]).all() or not 0. <= thrust <= .78:
            raise ValueError('invalid attitude target')
        q = Rotation.from_euler('ZYX',[-heading,-pitch,roll]).as_quat()
        rate = -float(m.yawFeed) if m.yawFeed is not None else None
        if rate is not None and not np.isfinite(rate):
            raise ValueError('invalid yaw rate')
        return AttitudeTarget(telemetry.stamp,tuple(np.roll(q,1)),float(thrust),rate)


def checkedRoute(plan, anchor, field):
    from rmuc2027_station.mission_plan import _obstruction, HOME, MIN_AGL
    points = plan.get('points')
    if not isinstance(points,list) or not 1<=len(points)<=12:
        raise ValueError('expected 1 to 12 waypoints')
    route = {k:plan[k] for k in ('name','team','tmf_size','observe') if k in plan}
    route.update(points=[],fault=0,gap=0.,moving=True,crossing=True,manual=True)
    base = anchor.dock[2]-HOME[2]
    for i,p in enumerate(points):
        if not isinstance(p,dict):
            raise ValueError('expected a waypoint')
        wp = dict(x=number(p.get('x'),-1.e3,1.e3),y=number(p.get('y'),-1.e3,1.e3),
                  h=number(p.get('h'),MIN_AGL if not i else MIN_AGL-anchor.dock[2],.85),
                  speed=number(p.get('speed'),.5,MAX_WP_SPEED),hold=number(p.get('hold'),0.,5.))
        if p.get('yaw') is not None:
            wp['yaw'] = number(p['yaw'],-360.,360.)
        if not i:
            start = (*anchor.dock[:2],base+wp['h'])
        end = (wp['x'],wp['y'],base+wp['h'])
        if _obstruction(field,start,end) is not None:
            raise ValueError(f'no static clearance on leg {i+1}')
        route['points'].append(wp)
        start = end
    return route


@contextmanager
def onboardNavigation(plan, *, anchor, station, airframe, intrinsic, bodyToCamera,
                      staticMesh, segments, planner, vio, rays, tofOffset, events=None,
                      radarSurvey=None, radarLog=None):
    """单进程单机。传入校准后的机体、测绘地图、运行中的 EGO 和 OpenVINS 实例。"""
    if plan.get('fault',0) or plan.get('gap_injection'):
        raise ValueError('fault injection requires the simulator')
    if not isinstance(anchor,DockAnchor):
        raise ValueError('a surveyed dock is required')
    if not 0.<airframe.hover<.78 or not np.allclose(airframe.dock(anchor.center),anchor.dock,
                                                     atol=.001,rtol=0.):
        raise ValueError('check landing gear geometry and hover thrust')
    if not np.allclose(anchor.rangeOffset,airframe.sensors['range'],atol=1.e-6):
        raise ValueError('inconsistent range extrinsics')
    radar = None
    if type(plan.get('radar_board',False)) is not bool:
        raise ValueError('radar_board must be a boolean')
    if plan.get('radar_board'):
        from rmuc2027_radar_board import loadBoard
        from rmuc2027_radar import RadarAid
        if radarSurvey is None or plan.get('team') not in ('blue','red'):
            raise ValueError('radar_board requires an explicit team and an installation survey')
        board = loadBoard(radarSurvey,plan['team'],requireSurvey=True)
        radar = RadarAid(board,leverArm(airframe.front),radarLog)
    plates.boardIds(station)
    if not _calibration.acquire(blocking=False):
        raise RuntimeError('another camera calibration is active')
    previous = camera.LEVER,relock.LEVER,plates.ORIGIN.copy(),plates.BASIS.copy()
    try:
        # 匹配器和投影使用同一份校正后前视模型。已测板心和板向确定整个阵列。
        camera.LEVER = relock.LEVER = leverArm(airframe.front)
        _,_,yaw = plates.layout()[station-1]
        basis = Rotation.from_euler('z',anchor.yaw-yaw).as_matrix() @ plates.BASIS
        center = np.asarray(anchor.center)-basis[:,:2]@plates.OFFSETS[station-1]
        plates.ORIGIN[:] = center
        plates.BASIS[:] = basis
        ground = GroundMap(staticMesh,station,center=center,basis=basis,rangeOffset=anchor.rangeOffset,
                           flowOffset=airframe.sensors['flow'])
        down = DownInput(station,intrinsic=intrinsic,cameraOffset=airframe.sensors['down'],
                         bodyToCamera=bodyToCamera,flowOffset=airframe.sensors['flow'])
        edges = camera.EdgeMap(segments,staticMesh)
        nav = TimedNavigator(ground,edges,anchor=anchor)
        route = checkedRoute(plan,anchor,planner.field)
        mission = WaypointMission(route,anchor=anchor)
        mission.planApproach(planner.field)
        depth = TofInput(planner,rays=rays,offset=tofOffset)
        if depth.rays.shape[0]!=mission.tmfSize:
            raise ValueError('TMF resolution differs from mission')
        with ThreadPoolExecutor(max_workers=2) as pool:
            mapper = MovingMap(pool,edges,[] if events is None else events)
            runtime = NavigationRuntime(mission=mission,nav=nav,mapper=mapper,pool=pool,airframe=airframe,
                                        front=FrontInput(),vio=vio,depth=depth,radar=radar)
            try:
                yield OnboardInput(runtime,down)
            finally:
                runtime.close()
    finally:
        camera.LEVER,relock.LEVER,plates.ORIGIN[:],plates.BASIS[:] = previous
        _calibration.release()
