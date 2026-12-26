"""旧导入路径，实际实现见 simulation.worlds.rmuc2027_scene_vision。"""
import sys

if __name__ == '__main__':
    import runpy
    runpy.run_module('simulation.worlds.rmuc2027_scene_vision', run_name='__main__')
else:
    from simulation.worlds import rmuc2027_scene_vision as _impl
    sys.modules[__name__] = _impl
