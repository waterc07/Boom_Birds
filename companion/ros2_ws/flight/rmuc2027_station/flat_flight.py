"""旧导入路径，实际实现见 simulation.gazebo.flat_flight。"""
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

if __name__ == '__main__':
    import runpy
    runpy.run_module('simulation.gazebo.flat_flight', run_name='__main__')
else:
    from simulation.gazebo import flat_flight as _impl
    sys.modules[__name__] = _impl
