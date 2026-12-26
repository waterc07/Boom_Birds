"""旧导入路径，实际实现见 simulation.worlds.rmuc2027_field。"""
import sys
from simulation.worlds import rmuc2027_field as _impl
sys.modules[__name__] = _impl
