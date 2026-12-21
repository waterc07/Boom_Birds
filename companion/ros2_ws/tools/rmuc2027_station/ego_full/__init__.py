"""27UC EGO 本机进程接口。独立 ROS 2 上下文，不订阅飞行数据或发控制指令。

plan 的 obstacles 输入为能挡住当前航段的 ENU 点，不要把地面点直接传入。
计算结果按 t/p/v/a 返回，位置、速度和加速度来自同一条三次 B 样条。
"""
from pathlib import Path
import os
import socket
import subprocess
import threading
import time

import numpy as np

BASE = Path.home()/'workspace/Boom_Birds-local/bb_build'
DEFAULT_BUILD = BASE/'rmuc2027-ego-moving-20261220-01/ego_full'


class Planner:
    def __init__(self, build=DEFAULT_BUILD, *, log=None, radius=.21, timeout=.15):
        self.build = Path(build)
        if not .11 <= radius <= .8 or not .01 <= timeout <= 1.:
            raise ValueError('invalid radius or timeout')
        self.radius, self.log, self.timeout = radius, log, timeout
        self.lock = threading.RLock()
        self.process = self.sock = self.stream = None
        self.reason = 'cold'

    def warmup(self):
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                return self
            self.close()
            # 消息定义依赖 AMENT 路径，禁止节点在局域网发现或接入外部 DDS。
            roots = [BASE/'runtime/install'/name for name in
                     ('ego_planner','plan_env','quadrotor_msgs','traj_utils','path_searching','boom_birds_interfaces')]
            roots.append(Path('/opt/ros/jazzy'))
            env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='OFF', ROS_DOMAIN_ID='127',
                       AMENT_PREFIX_PATH=':'.join(map(str, roots)), OMP_NUM_THREADS='1',
                       LD_LIBRARY_PATH=':'.join(str(p/'lib') for p in roots),
                       OPENBLAS_NUM_THREADS='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
            for name in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                         'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER'):
                env.pop(name, None)
            self.sock, child = socket.socketpair()
            try:
                with child, open(self.log or os.devnull,'ab') as log:
                    self.process = subprocess.Popen([str(self.build/'ego_bridge')], env=env,
                                                    stdin=child, stdout=child, stderr=log)
                self.sock.settimeout(6.)
                self.stream = self.sock.makefile('rb')
                if self.stream.readline(64) != b'READY\n':
                    raise RuntimeError('EGO initialization failed')
                self.sock.settimeout(self.timeout)
            except BaseException:
                self.close()
                raise
            self.reason = 'ready'
            return self

    def plan(self, start, velocity, goal, obstacles, vmax, amax):
        state = np.asarray((start, velocity, goal), dtype=float)
        points = np.ascontiguousarray(obstacles,dtype='<f8')
        if not points.size:
            points = points.reshape(0,3)
        if (state.shape != (3,3) or points.ndim != 2 or points.shape[1] != 3 or len(points)>65536
                or not np.isfinite(state).all() or not np.isfinite(points).all()
                or np.abs(points).max(initial=0.)>100. or np.abs(state).max()>100.
                or not .2 <= vmax <= 5. or not .2 <= amax <= 12.):
            raise ValueError('invalid EGO input')
        request = ' '.join(map(str,(len(points), *state.ravel().tolist(), float(vmax), float(amax),
                                    float(self.radius))))+'\n'
        with self.lock:
            self.warmup()
            begin = time.monotonic()
            try:
                self.sock.sendall(request.encode()+points.tobytes())
                count, code, solve = self.stream.readline(96).decode().split()
                count = int(count)
                if not count:
                    self.reason = code
                    return None
                if not 1 < count <= 1501:
                    raise ValueError('bad sample count')
                result = np.frombuffer(self.stream.read(count*80),dtype='<f8').reshape(count,10)
                if not np.isfinite(result).all() or result[0,0]!=0. or np.any(np.diff(result[:,0])<=0.):
                    raise ValueError('invalid EGO trajectory')
                self.reason = 'ok'
                return dict(t=result[:,0], p=result[:,1:4], v=result[:,4:7], a=result[:,7:10],
                            id=int(code), solve_s=float(solve), wall_s=time.monotonic()-begin)
            except (OSError, ValueError) as exc:
                self.close()
                self.reason = 'timeout' if isinstance(exc, TimeoutError) else 'protocol'
                return None

    def close(self):
        with self.lock:
            if self.stream:
                self.stream.close()
                self.stream = None
            if self.sock:
                self.sock.close()
                self.sock = None
            if self.process:
                try:
                    self.process.wait(timeout=.25)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
                self.process = None

    def __enter__(self):
        return self.warmup()

    def __exit__(self, *args):
        self.close()
