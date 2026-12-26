"""加载场地 CAD 和独立停机板阵列，避免修改飞行进程的标定。"""
from functools import lru_cache
from types import SimpleNamespace
import importlib.util
from pathlib import Path

from config.runtime import resource


CHECK = resource('clearance') / 'down/audit_clearance.py'


@lru_cache(maxsize=1)
def terrain():
    spec = importlib.util.spec_from_file_location('station_clearance', CHECK)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    field = module.Clearance.arena()
    # CAD 场地不含后加四块停机板。
    plates = _plates()
    field.plates = plates
    return field


@lru_cache(maxsize=1)
def _plates():
    path = Path(__file__).resolve().parents[1]/'perception/rmuc2027_plates.py'
    spec = importlib.util.spec_from_file_location('station_plates', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@lru_cache(maxsize=1)
def _redPlates():
    # 预检与仿真进程可分别调用。只读蓝方板阵，避免改变并发任务的坐标。
    p = _plates()
    return SimpleNamespace(ORIGIN=p.BLUE_ORIGIN*[-1.,-1.,1.],BASIS=p.BLUE_BASIS*[[-1.],[-1.],[1.]],
                           HALF=p.HALF,DEPTH=p.DEPTH,covers=p.covers)
