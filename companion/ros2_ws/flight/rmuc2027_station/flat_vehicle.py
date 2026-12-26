"""旧导入路径，实际实现见 simulation.airframes.flat_vehicle。"""
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation.airframes import flat_vehicle as _impl
sys.modules[__name__] = _impl
