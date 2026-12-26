"""旧导入路径，实际实现见 simulation.gazebo.rmuc2027_gz_hover。"""
import sys

if __name__ == '__main__':
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import runpy
    runpy.run_module('simulation.gazebo.rmuc2027_gz_hover', run_name='__main__')
else:
    from simulation.gazebo import rmuc2027_gz_hover as _impl
    sys.modules[__name__] = _impl
