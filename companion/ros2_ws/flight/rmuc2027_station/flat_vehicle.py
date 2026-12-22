"""空地单架 SITL 子进程。调用方持 px4-gazebo-7 锁，退出进程前关闭订阅。"""
from contextlib import contextmanager
import os
from pathlib import Path
import shutil
from unittest.mock import patch

from simulation import rmuc2027_gz_front as front
from perception import rmuc2027_plates as plates
from simulation.rmuc2027_gz_hover import GazeboVehicle
from simulation.rmuc2027_sim_runtime import cpuGroups
from rmuc2027_station.flat_world import buildWorld

PARAMS = Path.home()/'workspace/Boom_Birds-local/bb_data/rmuc2027-vision-v1-20261220-01/final-scene/px4-params.json'


def _flatFront(world,scene,out):
    if world.get('name')!='flat_test':
        raise ValueError('expected flat world')
    model = world.find("model[@name='aircraft_175g']")
    model.find("./link/sensor[@name='left']/update_rate").text = '30'
    return model


@contextmanager
def vehicle(root,plan):
    """姿态按起飞点对正 ENU。v.att 与 setAttitude 的偏航从 +X 逆时针为正。"""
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
                simulator = GazeboVehicle(root,7,scene=root,groups=cpuGroups(cpus),localFrame=False)
            with simulator as active:
                yield active
    finally:
        os.sched_setaffinity(0,cpus)
