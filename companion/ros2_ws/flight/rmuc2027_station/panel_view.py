"""旧导入路径，实际实现见 evaluation.panel_view。"""
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import panel_view as _impl
sys.modules[__name__] = _impl
