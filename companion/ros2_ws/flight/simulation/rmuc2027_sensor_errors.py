"""旧导入路径，实际实现见 simulation.sensors.rmuc2027_sensor_errors。"""
import sys
from simulation.sensors import rmuc2027_sensor_errors as _impl
sys.modules[__name__] = _impl
