"""旧导入路径，实际实现见 evaluation.scene_review。"""
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import scene_review as _impl
sys.modules[__name__] = _impl
