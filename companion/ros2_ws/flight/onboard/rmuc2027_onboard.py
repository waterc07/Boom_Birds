"""机载数据适配。驱动和 PX4 链路在调用方，输出候选姿态设定值，不发解锁命令。"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from control.rmuc2027_flight_core import AttitudeTarget, px4Target
from threading import Lock

import numpy as np
from scipy.spatial.transform import Rotation

from perception import rmuc2027_edge_fit as camera
from perception import rmuc2027_plates as plates
from navigation import rmuc2027_relock as relock
from perception.rmuc2027_down_lk import DownInput
from perception.rmuc2027_downward import GroundMap, leverArm
from mission.rmuc2027_guidance import MovingMap, TimedNavigator
from navigation.rmuc2027_navigation import FrontInput, NavigationRuntime, Telemetry
from navigation.rmuc2027_recovery import DockAnchor
from onboard.rmuc2027_tof_input import TofInput
from mission.rmuc2027_waypoints import WaypointMission, MAX_WP_SPEED, number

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
        return px4Target(telemetry.stamp,(roll,pitch,heading,thrust),m.yawFeed)


def checkedRoute(plan, anchor, field):
    from rmuc2027_station.mission_plan import _obstruction, HOME, MIN_AGL, SURVEY_HOLD
    points = plan.get('points')
    if not isinstance(points,list) or not 1<=len(points)<=12:
        raise ValueError('expected 1 to 12 waypoints')
    route = {k:plan[k] for k in ('name','team','tmf_size','observe') if k in plan}
    mode = plan.get('guidance','manual')
    route.update(points=[],fault=0,gap=0.,moving=mode!='waypoints',
                 crossing=mode in ('crossing','manual'),manual=mode=='manual')
    base = anchor.dock[2]-HOME[2]
    for i,p in enumerate(points):
        if not isinstance(p,dict):
            raise ValueError('expected a waypoint')
        maxHold = SURVEY_HOLD if plan.get('observe') and i==len(points)-1 else 5.
        wp = dict(x=number(p.get('x'),-1.e3,1.e3),y=number(p.get('y'),-1.e3,1.e3),
                  h=number(p.get('h'),MIN_AGL if not i else MIN_AGL-anchor.dock[2],.85),
                  speed=number(p.get('speed'),.5,MAX_WP_SPEED),hold=number(p.get('hold'),0.,maxHold))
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


class FlatInput:
    """空地测量输入。姿态来自 PX4 局部系，角流已去旋，斜距从质心起算。"""
    def __init__(self,plan,*,hover,ground):
        from navigation.rmuc2027_flat_navigation import FlatNavigation
        if not np.isfinite(ground) or not 0.<ground<.2:
            raise ValueError('expected measured resting height')
        self.runtime = FlatNavigation(plan,hover,ground)
        self.offset = None
        self.stopped = False

    def cycle(self, telemetry, down, *, returning=False, observed=0.):
        if self.stopped:
            return None
        flight = self.runtime
        if flight.armed is not None and not (telemetry.armed and telemetry.offboard):
            self.stopped = True
            return None
        t = telemetry.stamp
        if down.get('image_t')!=t or down.get('quality',0)<55:
            raise ValueError('invalid or stale flat flow')
        if not np.isfinite(observed) or observed<0.:
            raise ValueError('invalid observation time')
        if self.offset is None:
            a = telemetry.attitude
            self.offset = np.deg2rad(flight.plan['start']['yaw'])-np.arctan2(a[1,0],a[0,0])
        attitude = Rotation.from_euler('z',self.offset).as_matrix() @ telemetry.attitude
        dt = down['dt']
        flight.measure(t,dt,attitude,down['rate_flu'],down['distance'])
        if not telemetry.armed or not telemetry.offboard:
            return None
        cmd = flight.step(t,dt,attitude,returning,observed)
        return px4Target(t,cmd,offset=self.offset)


@contextmanager
def offlineNavigation(package, **inputs):
    """消费上位机导出的 JSON 对象。调用方提供测量和标定，只返回候选指令。"""
    from mission.rmuc2027_route import readRoute
    terrain,plan = readRoute(package)
    if terrain=='flat':
        yield FlatInput(plan,**inputs)
    else:
        with onboardNavigation(plan,**inputs) as port:
            yield port
