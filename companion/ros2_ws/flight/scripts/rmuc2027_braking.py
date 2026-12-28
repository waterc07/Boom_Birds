"""27UC Gazebo / SIH 二代 175 g，--airframe 340g 复跑旧机型。光流制动、异步地图检索和局部里程计重启。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from copy import deepcopy
import csv
import json
import os
from pathlib import Path
import sys
import socket
import time
from unittest.mock import patch

import cv2
import numpy as np

from simulation.airframes.rmuc2027_airframe175 import select
from mission.rmuc2027_guidance import (BRIDGING, BrakingMission, AttitudeMission as GazeboMission,
                               MovingMap, seedAfterLoss)
from perception import rmuc2027_downward as downward
from simulation.sih import rmuc2027_sih as sih
from scripts.rmuc2027_closed_loop import simImu, save, OLD, TRACK
from perception.rmuc2027_down_lk import DownwardLK
from perception.rmuc2027_edge_fit import EdgeMap
from simulation.sensors.rmuc2027_fast_front import FastFront
from scripts.rmuc2027_realtime import TimedNavigator, PacketClock, configure, geometry, rangeGeometry
from navigation.rmuc2027_recovery import DockAnchor, angles
from control.rmuc2027_flight_core import FlightCore, groundTarget
from navigation.rmuc2027_flight import WaypointFlight, recoveryScan
from mission.rmuc2027_route import readRoute, routePackage, waypointOptions
from navigation.rmuc2027_navigation import NavigationRuntime, Telemetry, FrontInput
from simulation.sih.rmuc2027_sih import Vehicle, YAW0
from navigation.rmuc2027_track import wrap


@contextmanager
def flightCollections(root):
    """独立仿真进程只飞一架。循环引用在开飞前和关闭仿真后回收。"""
    import gc
    import resource
    enabled = gc.isenabled()
    report = {'original_enabled': enabled, 'events': []}

    def onCollect(phase, info):
        report['events'].append([time.monotonic_ns(),phase,info.get('generation'),info.get('collected')])

    gc.callbacks.append(onCollect)
    try:
        if enabled:
            gc.disable()
            gc.collect()
        report['start_ns'] = time.monotonic_ns()
        report['peak_before_kib'] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        yield
    finally:
        try:
            report['end_ns'] = time.monotonic_ns()
            report['peak_after_kib'] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
            if enabled:
                gc.collect()
        finally:
            gc.callbacks.remove(onCollect)
            if enabled:
                gc.enable()
        (root/'collections.json').write_text(json.dumps(report,indent=2))


def packetAction(t, lastDown, queueAge):
    if lastDown is not None and t-lastDown>.15:
        return 'stall'
    # SO_TIMESTAMPNS 跟随实时时钟。校时跨过的包丢弃，失联仍按仿真时钟判断。
    if queueAge<-.001:
        return 'drop' if lastDown is not None else 'stall'
    return 'drop' if queueAge>.010 else 'use'


def gazeboAirframe(airframe, scene, center):
    from dataclasses import replace
    from hashlib import sha256
    from xml.etree import ElementTree as ET
    from perception.rmuc2027_plates import layout, DEPTH, SIZE, orientWorld
    scene = scene.resolve()
    sources = dict(airframe.sources)
    for name in ('world.sdf','px4-params.json','aircraft-config.yaml'):
        sources[str(scene/name)] = sha256((scene/name).read_bytes()).hexdigest()
    params = json.loads((scene/'px4-params.json').read_text())
    world = ET.parse(scene/'world.sdf').find('world')
    orientWorld(world)
    model = world.find("model[@name='aircraft_175g']")
    if model is None or center is None or not 0 < params['MPC_THR_HOVER'] < .78:
        raise ValueError('expected 175g Gazebo V1 scene')
    pose = np.array(model.findtext('pose').split(),float)
    if (np.linalg.norm(pose[:2]-center[:2])>.0001 or abs(wrap(pose[5]-YAW0))>.001
            or not -.0001<=pose[2]+airframe.foot_z-center[2]<.02):
        raise ValueError('Gazebo spawn must match P01')
    for station,xyz,yaw in layout():
        name = 'aircraft_landing_deck' + (f'_P{station:02}' if station!=1 else '')
        board = world.find(f"model[@name='{name}']")
        if board is None:
            raise ValueError(f'missing Gazebo plate {station}')
        pose = np.array(board.findtext('pose','').split(),float)
        size = np.array(board.findtext('link/collision/geometry/box/size','').split(),float)
        expected = np.r_[xyz-[0.,0.,DEPTH/2],0.,0.,yaw-np.pi/2]
        if (pose.shape!=(6,) or not np.allclose(pose,expected,rtol=0.,atol=1.e-6)
                or size.shape!=(3,) or not np.allclose(size,np.r_[SIZE,DEPTH])):
            raise ValueError(f'unexpected Gazebo geometry for plate {station}')
    return replace(airframe,params=params,sources=sources,clearance=0.)


class DownReplay:
    """下视回放独占写线程。队列满时跳过展示帧，控制、传感器日志不丢。"""
    def __init__(self, root, stack, workers=None):
        self.root = root
        self.pool = stack.enter_context(ThreadPoolExecutor(max_workers=1, thread_name_prefix='replay',
                                                          initializer=workers))
        self.jobs = []
        self.drops = 0
        self.depthJobs = []
        self.depthDrops = 0
        stack.callback(self.finish)

    def record(self, frame, obs):
        while self.jobs and self.jobs[0].done():
            self.jobs.pop(0).result()
        if len(self.jobs) >= 4:
            self.drops += 1
            return
        fields = ('flow_image','image_t','lk_reason','lk_inliers','dt','quality',
                  'tag_image','tag_corners','visible_ids','tag_ids')
        snapshot = deepcopy({k:obs[k] for k in fields if k in obs})
        self.jobs.append(self.pool.submit(self.write, frame, snapshot))

    def write(self, frame, obs):
        from evaluation.rmuc2027_overlays import save_vectors, save_tags
        flow = obs.get('flow_image')
        save(self.root/f'flow_{frame:04d}.png',flow)
        save_vectors(self.root, frame, flow, obs)
        save(self.root/f'down_{frame:04d}.jpg',obs['tag_image'])
        save_tags(self.root, frame, obs)

    def depth(self, write, frame, mm):
        while self.depthJobs and self.depthJobs[0].done():
            self.depthJobs.pop(0).result()
        if len(self.depthJobs) >= 4:
            self.depthDrops += 1
            return
        self.depthJobs.append(self.pool.submit(write, frame, mm.copy()))

    def finish(self):
        for job in self.jobs+self.depthJobs:
            job.result()
        (self.root/'replay.json').write_text(json.dumps(dict(dropped_down_frames=self.drops,
                                                            dropped_tof_frames=self.depthDrops)))


def run(args):
    if not getattr(args,'mission',None):
        return runFlight(args)
    from perception import rmuc2027_plates as plates
    from navigation import rmuc2027_recovery as recovery
    from mission import rmuc2027_waypoints as waypoints
    # 航线在选出生点前校验一次，飞行和场景共用这份配置。
    plan = waypoints.loadPlan(args.mission)
    team = plan.get('team','blue')
    previous = plates.TEAM
    try:
        yaw = plates.setTeam(team)
        sih.setTeam(team)
        with ExitStack() as ctx:
            for module in {sys.modules[__name__], recovery, waypoints}:
                ctx.enter_context(patch.object(module,'YAW0',yaw))
            return runFlight(args, plan)
    finally:
        plates.setTeam(previous)
        sih.setTeam(previous)


def runFlight(args, plan=None):
    airframe = select(args.airframe, args.model_dir)
    center = None
    if args.deck=='v1':
        from perception.rmuc2027_plates import layout
        _,center,_ = layout()[0]
    if args.gazebo_scene:
        airframe = gazeboAirframe(airframe,args.gazebo_scene,center)
    with geometry(airframe,center):
        if args.gazebo_scene and getattr(args,'mission',None):
            from simulation.rmuc2027_sim_runtime import cpuGroups, setGroup
            allowed = os.sched_getaffinity(0)
            args.cpuGroups = cpuGroups(allowed)
            original = sys.getswitchinterval()
            try:
                setGroup(args.cpuGroups,'vision' if 'vision' in args.cpuGroups else 'pilot')
                sys.setswitchinterval(min(.001,original))
                _run(args, airframe, plan)
            finally:
                sys.setswitchinterval(original)
                os.sched_setaffinity(0,allowed)
        else:
            _run(args, airframe)


class ArmorObserver:
    """仿真前视适配器。异步结果只使用本帧曝光时的位姿。"""
    def __init__(self, mission, lever):
        self.mission = mission
        self.lever = lever

    def detector(self):
        m = self.mission
        if m.stage in ('out', 'attack') and not m.returning and m.rtlAt is None and m.fault is None:
            return self.detect

    def detect(self, image):
        from evaluation.panel_view import detect
        bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR if image.ndim == 3 else cv2.COLOR_GRAY2BGR)
        return detect(bgr, self.mission.armor.side)

    def receive(self, t, capture, detections):
        from mission.rmuc2027_armor import ARMOR_FRESH
        stamp, pose = capture[:2]
        m = self.mission
        if self.detector() is None or not 0 <= t-stamp <= ARMOR_FRESH:
            return
        m.observeArmor(stamp, detections, pose, self.lever)


def _run(args, airframe, plan=None):
    speedLimit = 3. if args.gazebo_scene else 1.8
    if getattr(args,'mission',None) is not None:
        from mission.rmuc2027_waypoints import MAX_WP_SPEED, loadPlan, WaypointMission
        speedLimit = MAX_WP_SPEED
        if plan is None:
            plan = loadPlan(args.mission)
    if not (.25<=args.gap<=6 and .1<=args.trigger<=6 and .5<=args.speed<=speedLimit):
        raise ValueError('invalid outage, trigger distance or simulated speed')
    root = args.out.resolve()
    root.mkdir(parents=True)
    crossing = plan.get('crossing') if plan else None
    if crossing:
        from dataclasses import replace
        from simulation.gazebo.rmuc2027_gz_hover import TURN_PARAMS
        airframe = replace(airframe,params={**airframe.params, **TURN_PARAMS})
    airframe.write(root, downward.CENTER)
    cv2.setNumThreads(1)
    sys.path.insert(0,str(OLD/'ray'))
    from raymap import Mesh
    gpu = Path(os.environ['BB_GPU_SCENE']) if plan and os.environ.get('BB_GPU_SCENE') else None
    if gpu:
        from simulation.worlds.rmuc2027_scene_vision import loadScene
        mesh,_ = loadScene(os.environ['BB_RAY_LIBRARY'],None,gpu)
    elif plan and os.environ.get('BB_RAY_LIBRARY'):
        from simulation.rmuc2027_sim_runtime import SceneMesh
        mesh = SceneMesh(os.environ['BB_RAY_LIBRARY'])
    else:
        mesh = Mesh()
    edges = EdgeMap(TRACK/'map/segments.npz',mesh.static if gpu else mesh)
    sensor = DownwardLK(seed=args.seed,mesh=mesh,station=1 if args.deck=="v1" else None,
                        texture_dir=gpu/'terrain-visuals' if gpu else None)
    boxes = []
    moving = plan.get('moving', 0) if plan else 0
    if plan:
        from mission.rmuc2027_plan import sim_boxes
        from navigation.rmuc2027_avoid import DepthStream
        boxes = sim_boxes(plan)
    front = None if gpu else FastFront(library=args.build/'front/fast.so', color=bool(plan), boxes=boxes)
    station = 1 if args.deck=="v1" else None
    ground = downward.GroundMap(mesh.static if gpu else mesh,station=station,
                                 rangeOffset=airframe.sensors['range'],flowOffset=airframe.sensors['flow'])
    anchor = None
    if station:
        from perception.rmuc2027_plates import layout
        _, center, yaw = layout()[station-1]
        anchor = DockAnchor(center,yaw,airframe.dock(center),airframe.sensors['range'])
    nav = TimedNavigator(ground,edges,anchor=anchor)
    controller = GazeboMission if args.gazebo_scene else BrakingMission
    gap = None
    if plan is not None:
        plan['radar_board'] = True
        _, task = readRoute(routePackage('27uc', plan))
        route = waypointOptions(task, experiment=plan)
        mission = WaypointMission(route, root/'return.request', anchor=anchor)
        if gpu and 'observe' in plan and os.environ.get('BB_SURVEY_GAP_S'):
            from mission.rmuc2027_survey_gap import SurveyGap
            gap = mission.surveyGap = SurveyGap(os.environ['BB_SURVEY_GAP_S'], mission.record)
        (root/'mission.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2))
    else:
        mission = controller(args.route,args.speed,args.trigger,args.gap,args.fault_mode,anchor=anchor)
    radarBoard = None
    boardPath = os.environ.get('BB_RADAR_BOARD')
    if plan and args.gazebo_scene and gpu and not boardPath:
        boardPath = str(Path(__file__).resolve().parents[1]/'assets/rmuc2027_radar_sim.json')
    if boardPath is not None:
        if not (args.sim_only and args.gazebo_scene and gpu and Path(boardPath).is_absolute()):
            raise ValueError('BB_RADAR_BOARD requires a Gazebo waypoint run and absolute survey path')
        from perception.rmuc2027_radar_board import loadBoard
        snapshot = root/'radar_board.json'
        snapshot.write_bytes(Path(boardPath).read_bytes())
        radarBoard = loadBoard(snapshot,plan.get('team','blue'))
    index = os.environ.get('BB_GLOBAL_INDEX')
    trigger = os.environ.get('BB_GLOBAL_TRIGGER_FRACTION')
    if trigger is not None:
        if not index or not plan or mission.overlap or not .30 <= float(trigger) <= .68:
            raise ValueError('BB_GLOBAL_TRIGGER_FRACTION requires a non-overlap blind run and 30% to 68%')
        mission.triggerFraction = float(trigger)
    retriever = None
    fallback = os.environ.get('BB_SHOCK_INDEX') if plan and gpu and not index and not gap else None
    if index:
        if (not args.sim_only or not args.gazebo_scene or not plan or not mission.inject
                or gap or 'observe' in plan or not Path(index).is_absolute()):
            raise ValueError('BB_GLOBAL_INDEX requires a Gazebo waypoint VIO injection and absolute index path')
        from navigation.rmuc2027_global import GlobalRetriever
        retriever = GlobalRetriever(Path(index),edges,airframe.sensors['range'],radar=radarBoard)
        mission.coldStart = True
    vio = configure(root,args.vio,args.guarded,airframe,
                    denseRestart=bool(gpu and (crossing or index) and not mission.customBoxes),
                    survey=bool(plan and 'observe' in plan), blindScan=bool(index),
                    waypoint=bool(gpu and plan and not mission.moving and 'attack' not in plan))
    drained = 0
    settings = vars(args).copy()
    if fallback:
        settings.update(shock_index=fallback)
    if radarBoard:
        settings.update(radar_board=boardPath,radar_team=radarBoard.team,radar_source=radarBoard.source)
    if index:
        settings.update(global_index=index,clear_pose=True,active_scan=True,
                        global_trigger_fraction=getattr(mission,'triggerFraction',None),
                        blind_inputs=['rgb','pitch','roll','range_m'])
    if plan is not None:
        settings.update(gap=plan['gap'], waypoints=plan)
        if gap:
            settings['survey_gap_s'] = gap.duration
    else:
        settings.pop('mission',None)
    # 三箱由 Gazebo 从 t=0 驱动。配对试验只允许延后解锁，场景运行中不读取箱体相位。
    armAfter = 0.
    if crossing and not mission.customBoxes and os.environ.get('BB_TMF_ARM_AFTER_S'):
        armAfter = float(os.environ['BB_TMF_ARM_AFTER_S'])
        if not 0. < armAfter <= 18.:
            raise ValueError('BB_TMF_ARM_AFTER_S must be in (0,18]')
        settings['arm_after_s'] = armAfter
    settings.update(factor=1.,restart_from_estimate=True, dock_world_m=list(nav.anchor.dock),
                    navigation='shared',heading_source='px4_local' if args.gazebo_scene else 'sih',
                    require_launch_tag=bool(plan and station))
    (root/'case.json').write_text(json.dumps(settings,default=str,indent=2))
    prev = nextDown = first = lastCmd = 0.
    smooth = None
    rows = []
    events = []
    names = 't stage tx ty tz tvx tvy tvz tyaw x y z vx vy vz yaw raw_yaw distance flow_q tag epoch fresh imu_age support lines marks residual sigma confirm locked roll pitch thrust armed offboard landed last_flow last_alt last_vio last_fix frame tpitch troll flow_vf flow_vl lk_count updates coupled last_coupled streak vio_ok accepted lk_reason vio_stamp vel_diff wall dispatch skipped queue_s drained tag_ids visible_ids'.split()
    try:
        with ExitStack() as stack:
            if plan and gpu:
                stack.enter_context(flightCollections(root))
            imuFile = stack.enter_context((root/'inputs.csv').open('x'))
            vision = getattr(args,'cpuGroups',{}).get('vision')
            def workers():
                if vision:
                    os.sched_setaffinity(0,vision)
            pool = stack.enter_context(ThreadPoolExecutor(max_workers=2,initializer=workers))
            mapper = MovingMap(pool,edges,events)
            radar = None
            if radarBoard:
                from perception.rmuc2027_radar import RadarAid
                log = stack.enter_context((root/'radar.jsonl').open('x',buffering=1))
                radar = RadarAid(radarBoard,airframe.front,log,simulation=True)
            cold = None
            if fallback:
                cold = recoveryScan(fallback,edges,airframe.sensors['range'],radarBoard,root,stack)
            if retriever is not None:
                from navigation.rmuc2027_cold_flight import ScanningFlight
                cold = ScanningFlight(retriever,root,stack.enter_context((root/'global.jsonl').open('x',buffering=1)))
            if plan:
                sensor.enableProfile(root,stack,workers)
                replay = DownReplay(root,stack,workers)
                from mission.rmuc2027_plan import terrainFor
                online = None
                if (args.build/'ego_full/ready').is_file():
                    from navigation.rmuc2027_dynamic import OnlinePlanner
                    online = OnlinePlanner(root, args.build, stack, mission.cruise, workers=workers,
                                           resolution=mission.tmfSize, arena=terrainFor(route),
                                           includeSweep=bool(gpu))
                elif moving:
                    raise RuntimeError('moving scene needs ego_full')
                # 成对试验可固定噪声种子，普通复飞仍逐架抽取。
                seedNoise = None
                if crossing:
                    seedText = os.environ.get('BB_TMF_NOISE_SEED')
                    seedNoise = int(seedText) if seedText is not None else int.from_bytes(os.urandom(4), 'little')
                    if not 0 <= seedNoise < 2**32:
                        raise ValueError('BB_TMF_NOISE_SEED must be a uint32')
                depth = DepthStream(root, args.build, mesh, airframe.sensors, pool, boxes, stack,
                                    controller=online, noisy=seedNoise, resolution=mission.tmfSize,
                                    preview=replay.depth if 'observe' in plan or mission.tmfSize == 16 else None)
                planner = online if online else depth.avoid.planner
                if not online and plan.get('team')=='red':
                    planner.field = terrainFor(route)
                mission.planApproach(planner.field)
                names += depth.columns
                names += 'movers ego_path ego_state ego_ms ego_id ego_keep yaw_cmd yaw_ff tag_velocity_updates edge_updates slope_updates short_bridge scaled_tracks depart_probe flat_updates'.split()
            recorded = csv.writer(imuFile)
            recorded.writerow('epoch vio_stamp nimu t wx wy wz ax ay az'.split())
            stream = stack.enter_context((root/'track.csv').open('x',buffering=1))
            if args.gazebo_scene:
                from simulation.gazebo.rmuc2027_gz_hover import GazeboVehicle
                vehicle = stack.enter_context(GazeboVehicle(root,args.instance,scene=args.gazebo_scene,boxes=boxes,movers=moving,crossing=crossing,localFrame=True,groups=getattr(args,'cpuGroups',None)))
            else:
                env = {'PX4_PARAM_'+k:str(value) for k,value in airframe.params.items()}
                with patch.dict(os.environ,env):
                    vehicle = stack.enter_context(Vehicle(root,args.instance,1.))
            if gpu:
                front = vehicle.frontStream
            source = front if gpu else FrontInput()
            runtime = NavigationRuntime(mission=mission,nav=nav,mapper=mapper,pool=pool,front=source,
                    airframe=airframe,vio=vio,depth=depth if plan else None,
                    retry=args.retry,guarded=args.guarded,checkAnchor=bool(plan and station),
                    slopeMap=bool(gpu),root=root,recorded=recorded,gap=gap,cold=cold,radar=radar,
                    observer=ArmorObserver(mission,airframe.front) if getattr(mission,'attack',False) else None)
            flight = WaypointFlight(runtime) if plan else None
            if flight:
                stack.enter_context(flight.record(root))
            vehicle.socket.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,2**20)
            vehicle.socket = PacketClock(vehicle.socket)
            profile = csv.writer(stack.enter_context((root/'loop.csv').open('x'))) if plan else None
            if profile:
                profile.writerow('t stage start_ns cpu_ns down_ns map_ns front_ns depth_ns dispatch_ns cpu_end_ns imu_end_ns scene_end_ns sensor_end_ns step_ns sample_ns project_ns preview_ns'.split())
            wall0 = time.monotonic()
            writer=csv.writer(stream)
            writer.writerow(names)
            vibration = None
            if getattr(args, 'vibration', False):
                from simulation.sensors.rmuc2027_vibration import Vibration
                vibration = Vibration(csv.writer(stack.enter_context((root/'vibration.csv').open('x'))))
            for t,truth,rot,speed in vehicle.states(340. if plan else 120.):
                if vehicle.att is None or len(vehicle.imu)<4 or t<=prev:
                    continue
                # 仅渲染传感器时平滑 HIL 整数量化误差。
                if smooth is None:
                    smooth=truth.copy()
                    first=t
                elif args.gazebo_scene:
                    smooth = truth.copy()
                else:
                    smooth+=speed*(t-prev)
                    smooth+=.09*(truth-smooth)
                prev=t
                if t-first>(265. if plan else 85.):
                    mission.change(t,'abort','timeout')
                    break
                if t<nextDown:
                    continue
                queueAge = vehicle.socket.age()
                action = packetAction(t,nav.lastDown,queueAge)
                if action=='stall':
                    mission.change(t,'abort','telemetry_stall')
                    break
                if action=='drop':
                    drained += 1
                    continue
                if round(abs(t-vehicle.imu[-1][0])*1e6)>32000:
                    if nav.lastDown is not None and t-nav.lastDown<.065:
                        continue
                    mission.change(t,'abort','imu_age')
                    break
                vehicle.lastControlPose = t
                nextDown=t+.030
                wall = time.monotonic()-wall0
                startNs,cpuNs = time.monotonic_ns(),time.thread_time_ns()
                samples=simImu(vehicle.imu,nav.lastDown or t-.01,t)
                gyro=samples[:,1:4].mean(0)*[1.,-1.,-1.]
                imuEndNs = time.monotonic_ns()
                sensor.blank=args.flow=='blank' and mission.fault is not None
                if moving:
                    centers = vehicle.moverCenters.copy()
                    depth.sensor.boxes = [(c, s*.5) for c,s in zip(centers,vehicle.moverSizes)]
                if gpu:
                    mesh.setPoses(vehicle.fields)
                sceneEndNs = time.monotonic_ns()
                obs=sensor.sample(t,smooth,rot,gyro_frd=gyro)
                if args.gazebo_scene:
                    vehicle.errors.perturb(obs)
                sensorEndNs = time.monotonic_ns()
                data = Telemetry(t,vehicle.att,vehicle.imu,vehicle.armed,vehicle.offboard,vehicle.grounded(t))
                if vibration:
                    data = vibration.apply(data, mission.stage, source)
                outage = mission.outageAt(t)
                if not gpu and runtime.pending is None and t>=runtime.nextImg and not outage[1]:
                    if moving:
                        front.setMovers(centers,vehicle.moverSizes)
                    source.push(t,front.render(smooth,rot))
                stage, previous = mission.stage, runtime.frame
                if flight:
                    target = flight.cycle(data, obs, outage=outage, sampleDepth=lambda: depth.sample(t,truth,rot))
                    if flight.stopped and mission.stage not in ('abort', 'complete'):
                        if flight.state == 'COMPLETE':
                            mission.change(t, 'complete')
                        else:
                            mission.change(t, 'abort', flight.reason)
                    control = (0., 0., 0., 0.) if flight.stopped else flight.control
                    frame = runtime.frame
                else:
                    frame = runtime.advance(data,obs,outage=outage)
                    control = runtime.finish(data)
                if frame != previous and frame%5==0:
                    if plan:
                        replay.record(frame,obs)
                    else:
                        save(root/f'flow_{frame:04d}.png',obs.get('flow_image'))
                heading = runtime.heading
                state,lost = runtime.state,runtime.lost
                skipped,track_count = runtime.skipped,runtime.trackCount
                if not plan and (stage!=mission.stage or (nav.tag is not None and frame%6==0)):
                    save(root/f'down_{frame:04d}.jpg',obs['tag_image'])
                if mission.stage=='boot' and t-first>3 and t-lastCmd>1:
                    if not vehicle.offboard:
                        vehicle.command(176,1,6)
                    elif t-first>6 and t>=armAfter:
                        vehicle.command(400,1)
                    if not vehicle.offboard or t>=armAfter:
                        lastCmd=t
                    if t-first>18:
                        mission.change(t,'abort','no_arm')
                if mission.stage!='abort' and not (flight and flight.stopped):
                    if flight and args.gazebo_scene and target is not None:
                        vehicle.sendTarget(target)
                    elif flight and args.gazebo_scene and mission.stage=='boot' and not data.armed:
                        vehicle.sendTarget(groundTarget(t,data.attitude))
                    elif not flight or not args.gazebo_scene:
                        FlightCore.send(vehicle,control,mission.yawFeed if crossing else None)
                if profile:
                    profile.writerow((t,mission.stage,startNs,cpuNs,runtime.downNs,runtime.mapNs,runtime.frontNs,runtime.depthNs,
                                      time.monotonic_ns(),time.thread_time_ns(),imuEndNs,sceneEndNs,sensorEndNs,
                                      runtime.stepNs,*depth.times))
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
                     state['t'] if state else None,nav.diff,wall,time.monotonic()-wall0,skipped,queueAge,drained+getattr(vehicle,'queueDrops',0),
                     ' '.join(map(str,obs.get('tag_ids',()))),' '.join(map(str,obs.get('visible_ids',())))]
                if plan:
                    row.extend(depth.row(t, mission, obs, 0 if lost else track_count))
                    row.append(json.dumps(np.column_stack((centers,vehicle.moverSizes)).round(5).tolist()) if moving else '[]')
                    row.extend([json.dumps(online.trace),online.state,online.ms,online.seq,int(online.active)]
                               if online else ['[]','',None,0,0])
                    row.extend([heading,mission.yawFeed,nav.tagVelocityUpdates,nav.edgeUpdates,nav.slopeUpdates,int(mission.shortBridge),nav.scaledTracks,int(mission.departProbe),nav.flatUpdates])
                assert len(row)==len(names)
                writer.writerow(row)
                rows.append(row)
                # 冲击回退也会预加载扫描器。只有显式盲检索试验才在注入时清空先验。
                if index and mission.fault==t and mission.injected:
                    cold.clear(runtime,data,obs)
                if mission.stage in ('abort','complete'):
                    break
            if flight and mission.stage == 'abort':
                flight.fail(mission.reason)
            runtime.close()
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
    parser.add_argument('--speed',type=float,default=1.,help='故障航段目标 m/s，固定 Gazebo 东线上限 3，--mission 取航点速度')
    parser.add_argument('--trigger',type=float,default=1.8)
    parser.add_argument('--gap',type=float,default=1.5)
    parser.add_argument('--seed',type=int,default=20261220)
    parser.add_argument('--vio',type=Path,required=True)
    parser.add_argument('--flow',choices=['lk','blank'],default='lk')
    parser.add_argument('--sim-only',action='store_true',required=True)
    parser.add_argument('--fault-mode',choices=['camera','vio'],default='camera')
    parser.add_argument('--retry',action='store_true',required=True)
    parser.add_argument('--guarded',action='store_true',required=True)
    parser.add_argument('--gazebo-scene',type=Path,help='175g 四板场景目录，未指定时使用 SIH')
    parser.add_argument('--deck',choices=('single','v1'),help='175g 默认四板 P01，single 复跑 ID7')
    parser.add_argument('--mission',type=Path,help='本机 Gazebo 175g P01 航点 JSON 绝对路径')
    parser.add_argument('--vibration',action='store_true',help='航点出航后注入 60 Hz 加速度振动及前视丢帧')
    args=parser.parse_args(argv)
    if args.vibration and not args.mission:
        parser.error('--vibration requires --mission')
    if args.mission is not None and (not args.gazebo_scene or args.fault_mode!='vio'
                                     or args.flow!='lk'):
        parser.error('--mission requires --gazebo-scene --fault-mode vio --flow lk')
    if args.deck is None:
        args.deck = 'v1' if args.airframe=='175g' else 'single'
    if (args.deck=='v1' and args.airframe!='175g') or (args.gazebo_scene and args.deck!='v1'):
        parser.error('Gazebo requires V1 and V1 requires the 175g airframe')
    return args


if __name__=='__main__':
    run(arguments())
