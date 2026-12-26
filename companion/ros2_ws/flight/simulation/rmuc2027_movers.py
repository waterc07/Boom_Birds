"""旧导入路径，实际实现见 simulation.worlds.rmuc2027_movers。"""
import sys
from simulation.worlds import rmuc2027_movers as _impl
sys.modules[__name__] = _impl
