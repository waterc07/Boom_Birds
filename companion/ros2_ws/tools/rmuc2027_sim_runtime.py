"""Gazebo 航点仿真专用的场地射线与 CPU 分配。"""
import ctypes as ct
import os
import weakref

import numpy as np


class SceneMesh:
    def __init__(self, library):
        from raymap import loadData

        self.lib = lib = ct.CDLL(str(library))
        ptr = ct.c_void_p
        lib.buildMesh.argtypes = (ptr,ptr,ct.c_int)
        lib.buildMesh.restype = ptr
        lib.freeMesh.argtypes = (ptr,)
        lib.freeMesh.restype = None
        lib.traceMesh.argtypes = (ptr,ptr,ptr,ct.c_int,ptr,ptr)
        lib.traceMesh.restype = None
        triangles,pvc = loadData()
        self.count = len(triangles)
        self.pvcCount = int(pvc.sum())
        self.handle = lib.buildMesh(triangles.ctypes.data,pvc.ctypes.data,self.count)
        self.release = weakref.finalize(self,lib.freeMesh,self.handle)

    def trace(self,origins,directions):
        o,d = (np.ascontiguousarray(a,dtype=np.float64) for a in (origins,directions))
        if d.ndim!=2 or d.shape[1]!=3 or o.shape!=d.shape:
            raise ValueError('expected matching (N,3) rays')
        if not np.isfinite(o).all() or not np.isfinite(d).all():
            raise ValueError('nonfinite rays')
        dist = np.empty(len(d),np.float64)
        pvc = np.empty(len(d),np.bool_)
        self.lib.traceMesh(self.handle,o.ctypes.data,d.ctypes.data,len(d),dist.ctypes.data,pvc.ctypes.data)
        return dist,pvc

def cpuGroups(available):
    # WSL 上 INS0 与 logger 在 CPU 2 曾同时长时间待调度。将 PX4 与前 8 核分开。
    cpus = sorted(available)
    if len(cpus)<16:
        return {}
    n = 6 if len(cpus)>=20 else 4
    groups = {'px4':cpus[8:8+n],'gazebo':cpus[4:8],'pilot':cpus[:4]+cpus[8+n:]}
    if len(cpus)>=22:
        # 不让 EGO、VIO 和回放编码把控制循环或 Gazebo 订阅回调挤出调度。
        groups.update(pilot=cpus[2:4]+cpus[14:16],transport=cpus[16:18],
                      vision=cpus[:2]+cpus[18:])
    return groups


def setGroup(groups, name):
    if groups:
        os.sched_setaffinity(0, groups[name])

