"""空地单架 SITL 子进程。调用方持 px4-gazebo-7 锁，退出进程前关闭订阅。"""
from contextlib import contextmanager
import os
from pathlib import Path
import shutil
from unittest.mock import patch

from simulation.gazebo import rmuc2027_gz_front as front
from perception import rmuc2027_plates as plates
from simulation.gazebo.rmuc2027_gz_hover import GazeboVehicle
from simulation.rmuc2027_sim_runtime import cpuGroups
from simulation.worlds.flat_world import buildWorld

from config.runtime import resource


PARAMS = resource('vision') / 'final-scene/px4-params.json'


def _flatFront(world,scene,out):
    if world.get('name')!='flat_test':
        raise ValueError('expected flat world')
    model = world.find("model[@name='aircraft_175g']")
    model.find("./link/sensor[@name='left']/update_rate").text = '30'
    return model


@contextmanager
def vehicle(root,plan):
    """保留 PX4 局部姿态，由 FlatFlight 按起飞点对正 ENU。"""
    root = Path(root).resolve()
    buildWorld(plan,root)
    with (root/'px4-params.json').open('xb') as out:
        with PARAMS.open('rb') as source:
            shutil.copyfileobj(source,out)
    cpus = os.sched_getaffinity(0)
    try:
        with patch.dict(os.environ,BB_GPU_SCENE=str(root)):
            # 公共构造函数只在初始化时加入 UC 地形和四块 P01，空地直接使用任务位姿。
            with patch.object(front,'prepare',_flatFront),patch.object(plates,'orientWorld',lambda world:None):
                simulator = GazeboVehicle(root,7,scene=root,groups=cpuGroups(cpus),localFrame=True)
            with simulator as active:
                yield active
    finally:
        os.sched_setaffinity(0,cpus)
