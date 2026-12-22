"""CPU 分块前视渲染。使用 27UC 静态网格、固定材质与 2×2 超采样。

g++ -O3 -march=native -std=c++17 -pthread -fPIC -shared rmuc2027_fast_front.cpp -o fast.so
"""
import ctypes as ct
from simulation.rmuc2027_front_render import FrontRenderer, LOCAL, MODELS, SDF, boxFaces

LIBRARY = LOCAL / "bb_build/rmuc2027-realtime-20261220-01/front/fast.so"
COLOR_LIBRARY = LOCAL / "bb_build/rmuc2027-autopath-20261220-01/front/fast.so"


class FastFront(FrontRenderer):
    """每实例一个本地工作线程池。初始化、渲染和析构在同一进程内完成。"""

    def __init__(self, library=None, sdf=SDF, *, models=MODELS, venue=True, scale=2, color=False, boxes=()):
        if library is None:
            library = COLOR_LIBRARY if color else LIBRARY
        super().__init__(library, sdf, models=models, venue=venue, scale=scale, color=color, boxes=boxes)

    def setMovers(self, centers, sizes):
        """在提交下一帧之前更新，输入为同一 Gazebo 时刻的 ENU 中心和全尺寸。"""
        if not self.color or not hasattr(self._lib, 'setMoversRGB'):
            raise RuntimeError("moving obstacles require RGB fast.so with setMoversRGB")
        faces = boxFaces(centers, sizes, True)
        if len(faces) > 36:
            raise ValueError("at most three moving boxes")
        update = self._lib.setMoversRGB
        update.argtypes = (ct.c_void_p, ct.c_void_p, ct.c_int)
        update.restype = ct.c_int
        with self._lock:
            if update(self._scene, faces.ctypes.data, len(faces)):
                raise RuntimeError("cannot update moving boxes")

