"""机载数据适配。驱动和 PX4 链路在调用方，输出候选姿态设定值，不发解锁命令。"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, ExitStack
from control.rmuc2027_flight_core import AttitudeTarget, px4Target
from navigation.rmuc2027_flight import FlatFlight as FlatInput, WaypointFlight
from mission.rmuc2027_route import waypointOptions
from threading import Lock

import numpy as np
from scipy.spatial.transform import Rotation

from perception import rmuc2027_edge_fit as camera
from perception import rmuc2027_plates as plates
from navigation import rmuc2027_relock as relock
from perception.rmuc2027_down_lk import DownInput
from perception.rmuc2027_downward import GroundMap, leverArm
from navigation.rmuc2027_fusion import MovingMap, TimedNavigator
from navigation.rmuc2027_navigation import FrontInput, NavigationRuntime, Telemetry
from navigation.rmuc2027_recovery import DockAnchor
from perception.rmuc2027_tof_input import TofInput
from mission.rmuc2027_waypoints import WaypointMission

_FLIP = np.diag([1.,-1.,-1.])
_calibration = Lock()


def px4Telemetry(stamp, attitudeWxyz, imuFrd, *, armed, offboard, landed=None):
    """PX4 ATTITUDE_QUATERNION 和 HIGHRES_IMU。时间统一到曝光时钟，保留最近 200 条。"""
    if type(armed) is not bool or type(offboard) is not bool:
        raise ValueError('expected boolean PX4 state')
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
    if landed is not None and type(landed) is not bool:
        raise ValueError('expected boolean landed readback')
    return Telemetry(stamp,attitude,raw,armed,offboard,landed)


def checkedRoute(plan, anchor, field):
    from mission.rmuc2027_plan import _obstruction, HOME, MIN_AGL, SURVEY_HOLD, normalizedWaypoint
    points = plan.get('points')
    if not isinstance(points,list) or not 1<=len(points)<=12:
        raise ValueError('expected 1 to 12 waypoints')
    route = waypointOptions(plan)
    route['points'] = []
    base = anchor.dock[2]-HOME[2]
    prev = anchor.dock[:2]
    for i,p in enumerate(points):
        maxHold = SURVEY_HOLD if plan.get('observe') and i==len(points)-1 else 5.
        wp = normalizedWaypoint(p,i+1,prev,MIN_AGL-anchor.dock[2],maxHold)
        prev = wp['x'],wp['y']
        if not i:
            start = (*anchor.dock[:2],base+wp['h'])
        end = (wp['x'],wp['y'],base+wp['h'])
        if _obstruction(field,start,end) is not None:
            raise ValueError(f'no static clearance on leg {i+1}')
        route['points'].append(wp)
        start = end
    if route['moving'] and not route['manual']:
        home = (*anchor.dock[:2], base+route['points'][0]['h'])
        if _obstruction(field, start, home) is not None:
            raise ValueError('no static clearance on return leg')
    return route


@contextmanager
def onboardNavigation(plan, *, anchor, station, airframe, intrinsic, bodyToCamera,
                      staticMesh, segments, planner, vio, rays, tofOffset, events=None,
                      radarSurvey=None, radarLog=None, shockIndex=None, logDir=None, returnFile=None):
    """单进程单机。传入校准后的机体、测绘地图、运行中的 EGO 和 OpenVINS 实例。"""
    if plan.get('fault',0) or plan.get('gap_injection') or plan.get('gap',0):
        raise ValueError('fault injection requires the simulator')
    if not isinstance(anchor,DockAnchor):
        raise ValueError('a surveyed dock is required')
    if not 0.<airframe.hover<.78 or not np.allclose(airframe.dock(anchor.center),anchor.dock,
                                                     atol=.001,rtol=0.):
        raise ValueError('check landing gear geometry and hover thrust')
    if not np.allclose(anchor.rangeOffset,airframe.sensors['range'],atol=1.e-6):
        raise ValueError('inconsistent range extrinsics')
    from perception.rmuc2027_radar_board import loadBoard
    from perception.rmuc2027_radar import RadarAid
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
        mission = WaypointMission(route,returnFile,anchor=anchor)
        mission.planApproach(planner.field)
        depth = TofInput(planner,rays=rays,offset=tofOffset)
        if depth.rays.shape[0]!=mission.tmfSize:
            raise ValueError('TMF resolution differs from mission')
        with ExitStack() as stack:
            pool = stack.enter_context(ThreadPoolExecutor(max_workers=2))
            cold = None
            if shockIndex is not None:
                from navigation.rmuc2027_flight import recoveryScan
                board = radar.board if radar else None
                cold = recoveryScan(shockIndex,edges,anchor.rangeOffset,board,logDir,stack)
            mapper = MovingMap(pool,edges,[] if events is None else events)
            runtime = NavigationRuntime(mission=mission,nav=nav,mapper=mapper,pool=pool,airframe=airframe,
                                        front=FrontInput(),vio=vio,depth=depth,radar=radar,cold=cold)
            try:
                yield OnboardInput(runtime,down)
            finally:
                runtime.close()
    finally:
        camera.LEVER,relock.LEVER,plates.ORIGIN[:],plates.BASIS[:] = previous
        _calibration.release()


class OnboardInput(WaypointFlight):
    def __init__(self, runtime, downward):
        if runtime.mission.inject or runtime.gap is not None or getattr(runtime.mission,'attack',False):
            raise ValueError('fault injection or attack requires the simulator')
        super().__init__(runtime)
        self.downward = downward

    def cycle(self, telemetry, down, tof=None):
        return super().cycle(telemetry, down, tof)


@contextmanager
def flightSession(package, **inputs):
    """消费上位机导出的 JSON 对象。调用方提供测量和标定，只返回候选指令。"""
    from mission.rmuc2027_route import readRoute
    terrain,plan = readRoute(package)
    if terrain=='flat':
        if getattr(inputs.get('vision'),'radar',None) is None:
            raise ValueError('flat flight requires surveyed radar panels')
        yield FlatInput(plan,**inputs)
    else:
        with onboardNavigation(plan,**inputs) as port:
            yield port


offlineNavigation = flightSession
