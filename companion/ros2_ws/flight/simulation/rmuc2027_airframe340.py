"""旧导入路径，实际实现见 simulation.airframes.rmuc2027_airframe340。"""
import sys
from simulation.airframes import rmuc2027_airframe340 as _impl
sys.modules[__name__] = _impl
