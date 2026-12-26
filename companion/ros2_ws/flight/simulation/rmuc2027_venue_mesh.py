"""旧导入路径，实际实现见 simulation.worlds.rmuc2027_venue_mesh。"""
import sys
from simulation.worlds import rmuc2027_venue_mesh as _impl
sys.modules[__name__] = _impl
