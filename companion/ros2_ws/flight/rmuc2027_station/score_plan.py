"""旧导入路径，实际实现见 evaluation.score_plan。"""
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

if __name__ == '__main__':
    import runpy
    runpy.run_module('evaluation.score_plan', run_name='__main__')
else:
    from evaluation import score_plan as _impl
    sys.modules[__name__] = _impl
