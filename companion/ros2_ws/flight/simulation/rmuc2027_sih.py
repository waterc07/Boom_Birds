"""旧导入路径，实际实现见 simulation.sih.rmuc2027_sih。"""
import sys
from simulation.sih import rmuc2027_sih as _impl
sys.modules[__name__] = _impl
