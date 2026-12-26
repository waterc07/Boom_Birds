"""旧导入路径，实际实现见 perception.rmuc2027_tof_input。"""
import sys
from perception import rmuc2027_tof_input as _impl
sys.modules[__name__] = _impl
