"""旧导入路径，实际实现见 scripts.rmuc2027_global_index。"""
import sys

if __name__ == '__main__':
    import runpy
    runpy.run_module('scripts.rmuc2027_global_index', run_name='__main__')
else:
    from scripts import rmuc2027_global_index as _impl
    sys.modules[__name__] = _impl
