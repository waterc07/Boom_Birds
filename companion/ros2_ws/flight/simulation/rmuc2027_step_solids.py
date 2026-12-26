"""旧导入路径，实际实现见 simulation.worlds.rmuc2027_step_solids。"""
import sys

if __name__ == '__main__':
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import runpy
    runpy.run_module('simulation.worlds.rmuc2027_step_solids', run_name='__main__')
else:
    from simulation.worlds import rmuc2027_step_solids as _impl
    sys.modules[__name__] = _impl
