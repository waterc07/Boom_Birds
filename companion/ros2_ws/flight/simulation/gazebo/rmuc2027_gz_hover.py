"""隔离 PX4/Gazebo SITL。Gazebo 解动力学，外部视觉仿真按 pose.csv 同源真值合成观测。"""
import argparse
import csv
import json
import math
import os
from contextlib import ExitStack
from pathlib import Path
import socket
import subprocess
import time
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np
from control.rmuc2027_flight_core import px4Target
from scipy.spatial.transform import Rotation
from pymavlink.dialects.v20 import common as mav

from simulation import run_aircraft_motor_sitl as sim
from simulation.airframes.rmuc2027_airframe175 import MODEL
from simulation.sih.rmuc2027_sih import BUILD, FLIP, Vehicle
from simulation.worlds import rmuc2027_movers as moving

PX4 = BUILD.parents[1]
FRAME = 'aircraft_175g'


def physicsWorld(scene, out, boxes=(), movers=0, crossing=None, errors=None):
    tree = ET.parse(scene/'world.sdf')
    world = tree.find('world')
    model = world.find(f"model[@name='{FRAME}']")
    if model is None or not math.isclose(
            sum(float(n.text) for n in model.findall('link/inertial/mass')), .175, abs_tol=1.e-8):
        raise ValueError('expected a generated 175g Gazebo scene')
    if float(world.findtext('physics/real_time_factor')) != 1.:
        raise ValueError('1x required')
    gpu = os.environ.get('BB_GPU_SCENE')
    if gpu:
        from simulation.gazebo.rmuc2027_gz_front import prepare
        model = prepare(world,Path(gpu),out)
    from perception.rmuc2027_plates import orientWorld
    orientWorld(world)
    if errors is not None:
        errors.applyImu(model,out)
    # 机载左目由 Gazebo 渲染；下视与分区测距使用同版场地。
    for link in model.findall('link'):
        for sensor in link.findall('sensor'):
            if gpu and sensor.get('name')=='left':
                continue
            if sensor.get('type') in ('camera', 'gpu_lidar', 'custom', 'navsat'):
                link.remove(sensor)
    for p in world.findall('plugin'):
        if gpu and p.get('name')=='gz::sim::systems::Sensors':
            continue
        if p.get('name') in ('gz::sim::systems::Sensors', 'custom::OpticalFlowSystem'):
            world.remove(p)
        elif p.get('name') == 'gz::sim::systems::SceneBroadcaster':
            ET.SubElement(p, 'dynamic_pose_hertz').text = '125'
        elif p.get('name') == 'gz::sim::systems::Magnetometer':
            for tag in ('use_units_gauss', 'use_earth_frame_ned'):
                if p.find(tag) is None:
                    ET.SubElement(p, tag).text = 'false'
    if world.find('magnetic_field') is None:
        ET.SubElement(world, 'magnetic_field').text = '6e-06 2.3e-05 -4.2e-05'
    for i, (center, size) in enumerate(boxes):
        block = ET.SubElement(world, 'model', name=f'tof_test_{i}')
        ET.SubElement(block, 'static').text = 'true'
        ET.SubElement(block, 'pose').text = ' '.join(map(str, center))+' 0 0 0'
        link = ET.SubElement(block, 'link', name='body')
        for kind in ('visual', 'collision'):
            part = ET.SubElement(link, kind, name=kind)
            box = ET.SubElement(ET.SubElement(part, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = ' '.join(map(str, size))
            if kind == 'visual':
                ET.SubElement(ET.SubElement(part, 'material'), 'diffuse').text = '1 .25 .02 1'
    if movers:
        moving.addMovers(world, out, movers, crossing)
    tree.write(out/'physics.sdf', encoding='utf-8', xml_declaration=True)
    return world.get('name'), float(model.findtext('pose').split()[5])


class _MotorRelay(sim.ThrustRelay):
    # 在 Gazebo 接收线程发布，图像处理阻塞主线程时仍跟随 PX4 的电机命令。
    def receive(self, message):
        super().receive(message)
        self.tick()


# 仅 SITL 横穿场景，保持 175 g 机体、电机和推力曲线不变。
TURN_PARAMS = dict(MC_YAWRATE_K=.225, MC_YAW_TQ_CUTOFF=7., MC_YAW_P=4.8)


class _FlightProbe:
    """独立记录 Gazebo 传感器回调与 MAVLink 出站。飞行中不写 CSV。"""
    topics = ('vehicle_attitude_setpoint', 'offboard_control_mode', 'sensor_accel',
              'sensor_gyro', 'vehicle_imu', 'vehicle_rates_setpoint')

    def __init__(self, root, world):
        self.imu = []
        self.commands = []
        self.topic = f'/world/{world}/model/{FRAME}/link/base_link/sensor/imu_sensor/imu'
        # PX4 SITL 读 ./fs/etc/logging，./etc 是共享构建目录的链接。
        path = root/'fs/etc/logging/logger_topics.txt'
        path.parent.mkdir(parents=True)
        with path.open('x') as out:
            for name in self.topics:
                print(name, 0, 0, file=out)

    def receive(self, msg):
        now = time.monotonic_ns()
        stamp = msg.header.stamp
        a, w = msg.linear_acceleration, msg.angular_velocity
        self.imu.append((stamp.sec*1_000_000_000+stamp.nsec, now, a.x, a.y, a.z, w.x, w.y, w.z))

    def save(self, folder):
        for name, fields, rows in (
                ('gz_imu.csv', 'stamp_ns callback_ns ax ay az gx gy gz', self.imu),
                ('setpoints.csv', 'pose_s begin_ns sent_ns mask qw qx qy qz yaw_rate thrust', self.commands)):
            with (folder/name).open('x') as out:
                writer = csv.writer(out)
                writer.writerow(fields.split())
                writer.writerows(rows)


def pairStatus(imu, pose, last, age):
    if abs(pose-imu)>.03:
        return 'skew'
    if last is not None and pose<=last:
        return 'repeat'
    # 积压包只能补 IMU 历史。不能提前占用这张位姿，下一包可能仍与它同步。
    return 'queue' if age>.010 or age<-.001 else ''


class GazeboVehicle(Vehicle):
    def __init__(self, folder, instance, speed=1., *, scene, boxes=(), movers=0, crossing=None, groups=None, localFrame=False):
        self.groups = groups or {}
        if speed != 1.:
            raise ValueError('1x only')
        self.scene = Path(scene).resolve()
        self.records = []
        self.stack = ExitStack()
        self.localFrame = localFrame
        self.offset = None
        self.attached = False
        self.pose = None
        from simulation.sensors.rmuc2027_sensor_errors import SensorErrors
        self.errors = SensorErrors.configured()
        self.world, self.yaw0 = physicsWorld(self.scene, Path(folder), boxes, movers, crossing,self.errors)
        self.frontStream = None
        self.fields = {}
        self.fieldRecords = []
        self.moverRecords = []
        self.ingress = []
        self.poseTiming = []
        self.queueDrops = 0
        self.lastControlPose = None
        self.probe = None
        self.moverCenters = np.empty((0,3))
        self.moverSizes = np.array(moving.parameters(movers,crossing)['sizes']) if movers else np.empty((0,3))
        self.params = json.loads((self.scene/'px4-params.json').read_text())
        self.params.update(EKF2_GPS_CTRL=0, EKF2_RNG_CTRL=0, COM_DISARM_LAND=1.5)
        if crossing:
            self.params.update(TURN_PARAMS)
        self.curve = sim.ThrustCurve(MODEL/'motor_thrust.yaml')
        self.hover = self.params['MPC_THR_HOVER']
        super().__init__(folder, instance, speed)

    def onPose(self, msg):
        wall, cpu = time.monotonic_ns(), time.thread_time_ns()
        # 一次发布中的动态模型共用时间戳。缺少任一箱体时不混用上一帧。
        xyz = ()
        fields = {}
        if getattr(self,'frontStream',None) is not None:
            from simulation.worlds.rmuc2027_scene_vision import FIELD_MODELS
            for p in msg.pose:
                if p.name in FIELD_MODELS:
                    q,v = p.orientation,p.position
                    fields[p.name] = ((v.x,v.y,v.z),(q.x,q.y,q.z,q.w))
        if len(self.moverSizes):
            centers = {p.name: (p.position.x,p.position.y,p.position.z)
                       for p in msg.pose if p.name in moving.NAMES[:len(self.moverSizes)]}
            if len(centers) != len(self.moverSizes):
                return
            xyz = tuple(v for key in moving.NAMES[:len(self.moverSizes)] for v in centers[key])
        for p in msg.pose:
            if p.name == FRAME:
                t = msg.header.stamp.sec + msg.header.stamp.nsec * 1.e-9
                q, v = p.orientation, p.position
                row = (t, v.x, v.y, v.z, q.x, q.y, q.z, q.w)
                self.pose = row, xyz, fields
                if getattr(self,'probe',None) is not None:
                    self.poseTiming.append((t,wall,time.monotonic_ns(),cpu,time.thread_time_ns()))
                if fields:
                    self.fieldRecords.append((t,fields))
                self.records.append(row)
                if xyz:
                    self.moverRecords.append((t,*xyz))
                break

    def __enter__(self):
        try:
            return self.launch()
        except BaseException:
            self.__exit__()
            raise

    def launch(self):
        for port in [self.port, 18570+self.index, 14280+self.index, 13030+self.index]:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as check:
                check.bind(('0.0.0.0', port))
        root = self.folder/'root'
        root.mkdir()
        env = {k: v for k, v in os.environ.items() if not k.startswith(('PX4_', 'GZ_'))}
        env.update(
            GZ_PARTITION=f'bb_gz_{os.getpid()}_{self.index}', GZ_IP='127.0.0.1',
            GZ_HOMEDIR=str(self.folder), HEADLESS='1',
            GZ_SIM_RESOURCE_PATH=':'.join(map(str, (
                MODEL.parent, PX4/'Tools/simulation/gz/models',
                sim.SIM/'assets/rmuc2027/models', self.scene))),
            GZ_SIM_SERVER_CONFIG_PATH=str(PX4/'src/modules/simulation/gz_bridge/server.config'),
            GZ_SIM_SYSTEM_PLUGIN_PATH=str(BUILD/'src/modules/simulation/gz_plugins'),
            PX4_NET_INTERFACE='lo', PX4_GZ_STANDALONE='1', PX4_GZ_WORLD=self.world,
            PX4_GZ_MODEL_NAME=FRAME, PX4_SYS_AUTOSTART='4001', PX4_SIM_MODEL='gz_x500',
            **{'PX4_PARAM_'+k: str(v) for k, v in self.params.items()})
        if self.groups:
            env.update(GZ_DISCOVERY_MSG_PORT=str(21300+2*self.index),
                       GZ_DISCOVERY_SRV_PORT=str(21301+2*self.index))
        settings = dict(cpu_groups=self.groups, discovery=env.get('GZ_DISCOVERY_MSG_PORT'), parameters={k: v for k, v in env.items() if k.startswith('PX4_PARAM_')},
                        instance=self.index, speed=1., model='gz_x500', frame=FRAME,
                        scene=str(self.scene), partition=env['GZ_PARTITION'])
        (self.folder/'settings.json').write_text(json.dumps(settings, indent=2))
        self.stack.enter_context(patch.dict(os.environ, env, clear=True))
        from gz.transport13 import Node
        from gz.msgs10.pose_v_pb2 import Pose_V
        # 在创建 Gazebo Transport 线程前绑定，继承到订阅回调。
        if 'transport' in self.groups:
            from simulation.rmuc2027_sim_runtime import setGroup
            setGroup(self.groups,'transport')
        self.node = Node()
        if os.environ.get('BB_GPU_SCENE'):
            from gz.msgs10.imu_pb2 import IMU
            from simulation.gazebo.rmuc2027_gz_front import FrontStream
            self.probe = _FlightProbe(root, self.world)
            if not self.node.subscribe(IMU, self.probe.topic, self.probe.receive):
                raise RuntimeError('Gazebo IMU subscription')
            self.frontStream = FrontStream(self.node,self.stack,self.folder)
        self.relay = _MotorRelay(self.node, self.curve, FRAME)
        if not self.node.subscribe(Pose_V, f'/world/{self.world}/dynamic_pose/info', self.onPose):
            raise RuntimeError('Gazebo pose subscription')
        self.server = self.startGroup('gazebo', ['gz', 'sim', '-s', '-r', str(self.folder/'physics.sdf')],
                                self.folder/'gazebo.log', self.folder)
        deadline = time.monotonic()+20
        while len(self.records) < 10:
            if self.server.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('Gazebo not ready')
            time.sleep(.02)
        if os.environ.get('BB_GPU_SCENE'):
            # ExitStack 先关 PX4，再请求当前隔离分区的渲染服务器退出，最后由 sim.start 收进程。
            self.stack.callback(self.stopRenderer)
        self.process = self.startGroup('px4', [str(self.binary), '-d', '-i', str(self.index),
                                 '-w', str(root), str(BUILD/'etc')], self.folder/'px4.log', root)
        return self

    def stopRenderer(self):
        if self.server.poll() is not None:
            return
        start = time.monotonic()
        try:
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.server_control_pb2 import ServerControl
            sent, reply = self.node.request('/server_control', ServerControl(stop=True),
                                            ServerControl, Boolean, 1000)
            note = 'accepted' if sent and reply.data else 'unconfirmed'
            try:
                self.server.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                if self.server.poll() is None:
                    # 仍在运行时只重试本次仿真的控制服务。退出码由子进程实际返回。
                    sent, reply = self.node.request('/server_control', ServerControl(stop=True),
                                                    ServerControl, Boolean, 1000)
                    note = 'retry_accepted' if sent and reply.data else 'retry_unconfirmed'
                    self.server.wait(timeout=5.)
        except (ImportError, RuntimeError, TypeError, ValueError, subprocess.TimeoutExpired) as exc:
            note = type(exc).__name__
        # 实际返回码仍由 sim.start 单独写入 gazebo.exit，异常退出不计通过。
        (self.folder/'renderer-stop.json').write_text(json.dumps(dict(
            request=note, elapsed=time.monotonic()-start, exit=self.server.poll())))

    def startGroup(self, name, command, logfile, cwd):
        env = None
        if name=='gazebo' and os.environ.get('BB_GPU_SCENE'):
            from simulation.gazebo_render import gazeboEnv
            env = gazeboEnv(os.environ,'wsl-nvidia')
        if not self.groups:
            return sim.start(self.stack, command, logfile, cwd, env=env)
        from simulation.rmuc2027_sim_runtime import setGroup
        try:
            setGroup(self.groups,name)
            return sim.start(self.stack, command, logfile, cwd, env=env)
        finally:
            setGroup(self.groups,'pilot')

    def __exit__(self, *args):
        self.stack.close()
        if self.probe is not None:
            self.probe.save(self.folder)
        if self.fieldRecords:
            with (self.folder/'mechanisms.jsonl').open('x') as log:
                for record in self.fieldRecords:
                    print(json.dumps(record,separators=(',',':')),file=log)
        with (self.folder/'pose.csv').open('x') as stream:
            w = csv.writer(stream)
            w.writerow('t x y z qx qy qz qw'.split())
            w.writerows(self.records)
        if self.poseTiming:
            with (self.folder/'pose_timing.csv').open('x') as out:
                writer = csv.writer(out)
                writer.writerow('pose_s callback_ns done_ns cpu_ns cpu_done_ns'.split())
                writer.writerows(self.poseTiming)
        if self.ingress:
            with (self.folder/'ingress.csv').open('x') as out:
                writer = csv.writer(out)
                writer.writerow('imu_s pose_s rx_ns read_ns queue_s sync'.split())
                writer.writerows(self.ingress)
        if len(self.moverSizes):
            moving.saveMovers(self.folder, self.moverRecords)
        self.process = None
        super().__exit__(*args)

    def setAttitude(self, roll, pitch, heading, thrust, *, yawFeed=None):
        target = px4Target(self.sim,(roll,pitch,heading,float(np.clip(thrust,0.,.78))),yawFeed,offset=self.offset)
        GazeboVehicle.sendTarget(self, target)

    def sendTarget(self, target):
        mask = 7 if target.yawRate is None else 3
        q,rate,thrust = target.quaternionWxyz,target.yawRate or 0.,target.thrust
        probe = getattr(self, 'probe', None)
        if probe is not None:
            begin = time.monotonic_ns()
        self.link.set_attitude_target_send(int(self.sim*1000), self.target, 1, mask,
                                           q, 0., 0., rate, thrust)
        if probe is not None:
            probe.commands.append((self.sim, begin, time.monotonic_ns(), mask, *q, rate, thrust))

    def attitude(self, msg):
        r = Rotation.from_quat([msg.q2, msg.q3, msg.q4, msg.q1])
        if not self.attached:
            self.offset = 0. if getattr(self,'localFrame',False) else self.yaw0+r.as_euler('ZYX')[0]
        self.att = Rotation.from_euler('z', self.offset).as_matrix() @ FLIP @ r.as_matrix() @ FLIP

    def states(self, limit=120.):
        deadline = time.monotonic()+limit
        nextRequest = nextBeat = prevTick = 0.
        last = None
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now-prevTick >= .02:
                self.guard()
                if self.server.poll() is not None:
                    raise RuntimeError('lost Gazebo')
                self.relay.tick()
                prevTick = now
            try:
                payload, address = self.socket.recvfrom(65535)
            except socket.timeout:
                continue
            if address != self.remote:
                continue
            for msg in self.link.parse_buffer(payload) or []:
                if msg.get_srcComponent() != 1 or msg.get_srcSystem() != self.index+1:
                    continue
                kind = msg.get_type()
                self.types[kind] += 1
                if kind == 'HEARTBEAT' and msg.autopilot == mav.MAV_AUTOPILOT_PX4:
                    self.target = msg.get_srcSystem()
                    self.armed = bool(msg.base_mode & 128)
                    self.attached |= self.armed
                    self.offboard = (msg.custom_mode >> 16) & 255 == 6
                if not self.target:
                    continue
                if kind in ('HEARTBEAT', 'COMMAND_ACK', 'STATUSTEXT', 'EXTENDED_SYS_STATE'):
                    print(round(self.sim, 4), msg, file=self.log)
                if (kind == 'COMMAND_ACK' and msg.command==400 and msg.result==0
                        and not self.armed and len(self.moverSizes)):
                    # 只用 HEARTBEAT 的 armed 位确认解锁，不按命令接受时间起飞。
                    self.command(512, 0)
                if kind == 'EXTENDED_SYS_STATE':
                    self.landed = msg.landed_state
                    self.landedAt = self.sim
                if kind == 'ATTITUDE_QUATERNION':
                    self.attitude(msg)
                if now >= nextRequest and not (self.att is not None and self.imu and self.landed):
                    for mid, period in [(31,10000), (105,4000), (245,100000), (0,200000)]:
                        self.command(511, mid, period)
                    nextRequest = now+1.
                if now >= nextBeat:
                    self.link.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 4)
                    nextBeat = now+.35
                if kind != 'HIGHRES_IMU':
                    continue
                t = msg.time_usec*1.e-6
                self.imu.append([t, msg.xgyro, -msg.ygyro, -msg.zgyro,
                                 msg.xacc, -msg.yacc, -msg.zacc, msg.abs_pressure])
                snapshot = self.pose
                if self.att is None or len(self.imu)<4 or snapshot is None:
                    continue
                p, xyz, fields = snapshot
                self.fields = fields
                stamped = hasattr(self.socket,'arrival')
                age = self.socket.age() if stamped else 0.
                skip = pairStatus(t,p[0],last[0] if last is not None else None,age)
                if stamped:
                    self.ingress.append((t,p[0],self.socket.arrival,time.monotonic_ns(),age,skip))
                if skip=='queue':
                    self.queueDrops += 1
                    # 保护仍从上次实际处理的下视帧起算。
                    if self.lastControlPose is not None and p[0]-self.lastControlPose<=.15:
                        continue
                elif skip:
                    continue
                if xyz:
                    self.moverCenters = np.asarray(xyz).reshape(-1,3)
                self.sim = p[0]
                pos = np.array(p[1:4])
                velocity = (pos-last[1:4])/(self.sim-last[0]) if last is not None else np.zeros(3)
                last = p
                yield self.sim, pos, Rotation.from_quat(p[4:]).as_matrix(), velocity
        raise TimeoutError('Gazebo wall timeout')


def hoverCommand(pos, vel, yaw, goal, hover):
    # 位置环仅使用 Navigator 估计。Gazebo 旋翼模型没有 SIH 的机身线性阻尼项。
    desired = np.clip(1.65*(goal-pos), [-.26, -.26, -.24], [.26, .26, .40])
    accel = np.clip([2.45, 2.45, 3.7]*(desired-vel), -1.8, 1.8)
    forward, left, az = Rotation.from_euler('z', -yaw).apply(accel)
    thrust = np.hypot(9.80665+az, np.linalg.norm(accel[:2]))/9.80665
    return -left/9.81, forward/9.81, yaw, hover*thrust


def hover(scene, out, instance):
    import sys
    import cv2
    from simulation.airframes.rmuc2027_airframe175 import select
    from scripts.rmuc2027_braking import gazeboAirframe
    from perception.rmuc2027_plates import layout
    from scripts.rmuc2027_realtime import (DownwardLK, Navigator, OLD, geometry, rangeGeometry, simImu)

    sys.path.insert(0, str(OLD/'ray'))
    from raymap import Mesh
    out.mkdir(parents=True)
    cv2.setNumThreads(1)
    _, center, heading = layout()[0]
    frame = gazeboAirframe(select('175g'), scene, center)
    frame.write(out, center)
    dock = frame.dock(center)
    height = .8
    dt_cmd = prev = 0.
    start = armed = touchdown = None
    with geometry(frame, center), (out/'track.csv').open('x', buffering=1) as stream:
        sensor = DownwardLK(seed=603, mesh=Mesh(), station=1)
        nav = Navigator(sensor, None)
        writer = csv.writer(stream)
        writer.writerow('t stage tx ty tz x y z vx vy vz distance tag_ids lk_count armed offboard landed roll pitch yaw thrust wall'.split())
        with GazeboVehicle(out, instance, scene=scene) as v:
            wall0 = time.monotonic()
            for t, p, r, _ in v.states(80.):
                if prev and t-prev<.030:
                    continue
                if start is None:
                    start = t
                if t-start>45:
                    raise TimeoutError('hover timeout')
                samples = simImu(v.imu, prev or t-.01, t)
                prev = t
                gyro = samples[:, 1:4].mean(0)*[1., -1., -1.]
                obs = sensor.sample(t, p, r, gyro_frd=gyro)
                clearance, _ = rangeGeometry(frame, obs, v.att)
                if touchdown is None:
                    nav.processDown(t, obs, v.att, samples[:, 4:7].mean(0), not v.armed)
                cmd = (0., 0., heading, 0.)
                stage = 'boot'
                if armed is None and not v.armed:
                    if t-start>18:
                        raise RuntimeError('no arm')
                    if t-start>3 and t>=dt_cmd:
                        if not v.offboard:
                            v.command(176, 1, 6)
                        elif t-start>6:
                            v.command(400, 1)
                        dt_cmd = t+1.
                elif not v.armed:
                    if touchdown is None:
                        raise RuntimeError('premature disarm')
                    break
                else:
                    if not v.offboard:
                        raise RuntimeError('lost offboard')
                    if armed is None:
                        armed = t
                    age = t-armed
                    stage = 'climb' if age<4 else 'hold' if age<9 else 'descend'
                    goal = dock.copy()
                    goal[2] += max(-.075, height-.19*max(0., age-9))
                    cmd = hoverCommand(nav.pos, nav.vel, heading, goal, v.hover)
                    if stage == 'descend' and np.isfinite(clearance) and clearance+frame.foot_z<.04:
                        touchdown = touchdown or t
                    if touchdown is not None:
                        stage = 'touch' if t-touchdown<.31 else 'cut'
                        cmd = (0., 0., heading, v.hover*.96 if stage=='touch' else 0.)
                v.setAttitude(*cmd)
                writer.writerow([t, stage, *p, *nav.pos, *nav.vel, obs['distance'],
                                 ' '.join(map(str, obs['tag_ids'])), obs['lk_count'], int(v.armed),
                                 int(v.offboard), v.landed, *cmd, time.monotonic()-wall0])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sim-only', action='store_true', required=True)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--instance', type=int, choices=range(3,9), required=True)
    args = parser.parse_args()
    hover(args.scene.resolve(), args.out.resolve(), args.instance)
