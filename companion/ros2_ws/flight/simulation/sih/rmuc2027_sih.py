"""Local isolated PX4 SIH vehicle for the 27UC closed loop. Never opens a device."""
from collections import Counter
import json
import os
from pathlib import Path
import socket
import subprocess
import time

import numpy as np
from scipy.spatial.transform import Rotation
from pymavlink.dialects.v20 import common as mav

from simulation.sih_env import sihSimulationEnv, terminateProcessGroup

from config.runtime import resource


BUILD = resource('px4')
FLIP = np.diag([1., -1., -1.])
YAW0 = np.deg2rad(135.)
ALIGN = Rotation.from_euler('z', YAW0).as_matrix()
WORLD = ALIGN @ FLIP
DOCK = np.array([1.03237595, 1.03237595, 1.8448983])


def setTeam(team):
    """与航点进程的 P01 初始机头对齐，DOCK 由 geometry 按实际机体设置。"""
    from perception.rmuc2027_plates import layout
    global YAW0
    YAW0 = layout(team)[0][2]
    ALIGN[:] = Rotation.from_euler('z', YAW0).as_matrix()
    WORLD[:] = ALIGN @ FLIP
    return YAW0


class Vehicle:
    def __init__(self, folder, instance, speed):
        if not 3 <= instance <= 8 or not .2 <= speed <= 4:
            raise ValueError('Use an isolated SIH instance 3..8')
        self.folder = Path(folder)
        self.index = instance
        self.speed = speed
        self.binary = BUILD/'bin/px4'
        self.process = None
        self.port = 14580 + instance
        self.remote = ('127.0.0.1', self.port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(('127.0.0.1', 14540+instance))
        self.socket.settimeout(.2)
        self.link = mav.MAVLink(self, srcSystem=241, srcComponent=191)
        self.log = (self.folder/'telemetry.log').open('x', buffering=1)
        self.target = None
        self.armed = self.offboard = False
        self.landed = self.landedAt = None
        self.att = None
        self.truth0 = None
        self.sim = 0.
        self.types = Counter()
        self.heartbeat = -10.
        self.imu = []

    def __enter__(self):
        # Only own the new per-instance files and process. Refuse existing UDP endpoints.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as check:
            check.bind(('0.0.0.0', self.port))
        env = sihSimulationEnv()
        env.pop('PX4_NET_INTERFACE', None)
        env.update(PX4_SIM_SPEED_FACTOR=str(self.speed), PX4_PARAM_EKF2_GPS_CTRL='0',
                   PX4_PARAM_SENS_EN_GPSSIM='0', PX4_PARAM_EKF2_RNG_CTRL='0',
                   PX4_PARAM_SIH_DISTSNSR_EN='0', PX4_PARAM_COM_DISARM_LAND='1.5')
        root = self.folder/'root'
        root.mkdir()
        params = {k:v for k,v in env.items() if k.startswith('PX4_PARAM_')}
        (self.folder/'settings.json').write_text(json.dumps(dict(parameters=params,
                 instance=self.index, speed=self.speed, model=env['PX4_SIM_MODEL']), indent=2))
        with (self.folder/'px4.log').open('x') as console:
            self.process = subprocess.Popen(
                [str(self.binary), '-d', '-i', str(self.index), '-w', str(root), str(BUILD/'etc')],
                env=env, cwd=root, start_new_session=True, stdout=console, stderr=subprocess.STDOUT)
        return self

    def __exit__(self, *args):
        if self.process:
            terminateProcessGroup(self.process)
        print(dict(self.types), file=self.log)
        self.log.close()
        self.socket.close()

    def guard(self):
        if (self.process is None or self.process.poll() is not None
                or Path(f'/proc/{self.process.pid}/exe').resolve() != self.binary.resolve()):
            raise RuntimeError('lost local PX4 SIH instance')

    def write(self, data):
        self.guard()
        return self.socket.sendto(data, self.remote)

    def command(self, command, *params):
        self.link.command_long_send(self.target, 1, command, 0, *(list(params)+[0.]*(7-len(params))))

    def setAttitude(self, roll, pitch, heading, thrust):
        # World FLU target to local NED/FRD. PX4 closes attitude and rate loops.
        r = Rotation.from_euler('ZYX', [YAW0-heading, -pitch, roll])
        q = np.roll(r.as_quat(), 1)
        self.link.set_attitude_target_send(int(self.sim*1000), self.target, 1, 7,
                                           q, 0., 0., 0., float(np.clip(thrust, 0., .78)))

    def grounded(self, t):
        if self.landedAt is None or not 0. <= t-self.landedAt <= 1.5:
            return None
        return self.landed == 1

    def states(self, limit=120.):
        started = time.monotonic()
        nextRequest = 0.
        while time.monotonic()-started < limit:
            self.guard()
            try:
                data, address = self.socket.recvfrom(65535)
            except socket.timeout:
                continue
            if address != self.remote:
                continue
            for msg in self.link.parse_buffer(data) or []:
                if msg.get_srcComponent() != 1:
                    continue
                kind = msg.get_type()
                self.types[kind] += 1
                if kind == 'HEARTBEAT' and msg.autopilot == mav.MAV_AUTOPILOT_PX4:
                    self.target = msg.get_srcSystem()
                    self.armed = bool(msg.base_mode & 128)
                    self.offboard = (msg.custom_mode >> 16) & 255 == 6
                if not self.target or msg.get_srcSystem() != self.target:
                    continue
                if kind in ('HEARTBEAT','COMMAND_ACK','STATUSTEXT','EXTENDED_SYS_STATE'):
                    print(round(self.sim,4), msg, file=self.log)
                if kind == 'EXTENDED_SYS_STATE':
                    self.landed = msg.landed_state
                    self.landedAt = self.sim
                if kind == 'ATTITUDE_QUATERNION':
                    self.att = WORLD @ Rotation.from_quat([msg.q2,msg.q3,msg.q4,msg.q1]).as_matrix() @ FLIP
                if kind == 'HIGHRES_IMU':
                    self.imu.append([msg.time_usec*1e-6, msg.xgyro, -msg.ygyro, -msg.zgyro,
                                     msg.xacc, -msg.yacc, -msg.zacc, msg.abs_pressure])
                if time.monotonic() > nextRequest and (not self.types['HIL_STATE_QUATERNION'] or self.truth0 is None):
                    for mid,period in [(115,10000),(31,10000),(105,4000),(245,100000),(0,200000)]:
                        self.command(511, mid, period)
                    nextRequest = time.monotonic()+1.
                if kind != 'HIL_STATE_QUATERNION':
                    continue
                self.sim = msg.time_usec*1e-6
                if self.sim-self.heartbeat >= .45:
                    self.heartbeat = self.sim
                    self.link.heartbeat_send(18, 8, 0, 0, 4)
                if self.truth0 is None:
                    self.truth0 = (msg.lat, msg.lon, msg.alt)
                lat, lon, alt = self.truth0
                north = np.deg2rad((msg.lat-lat)*1e-7)*6371000.
                east = np.deg2rad((msg.lon-lon)*1e-7)*6371000.*np.cos(np.deg2rad(lat*1e-7))
                position = DOCK + WORLD @ [north,east,(alt-msg.alt)*.001]
                rotation = WORLD @ Rotation.from_quat(np.roll(msg.attitude_quaternion,-1)).as_matrix() @ FLIP
                velocity = WORLD @ (np.array([msg.vx,msg.vy,msg.vz])*.01)
                yield self.sim,position,rotation,velocity
        raise TimeoutError('SIH wall timeout')
