"""旧导入路径，实际实现见 simulation.gazebo.rmuc2027_gz_front。"""
import sys
from simulation.gazebo import rmuc2027_gz_front as _impl
sys.modules[__name__] = _impl
