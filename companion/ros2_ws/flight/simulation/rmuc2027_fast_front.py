"""旧导入路径，实际实现见 simulation.sensors.rmuc2027_fast_front。"""
import sys
from simulation.sensors import rmuc2027_fast_front as _impl
sys.modules[__name__] = _impl
