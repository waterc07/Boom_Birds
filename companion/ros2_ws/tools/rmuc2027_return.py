"""供历史 audit_clearance.py 使用的地形查询入口。"""
from pathlib import Path
import sys

sys.path.append(str(Path(__file__).resolve().parents[1]/'flight'))
from evaluation.rmuc2027_return import MESHES, Terrain

__all__ = ["MESHES", "Terrain"]
