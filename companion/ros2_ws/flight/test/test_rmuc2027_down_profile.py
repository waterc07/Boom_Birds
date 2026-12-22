"""仿真独立下视标签相机与 LK 组合回传同帧结果。"""
from contextlib import ExitStack
import csv
from pathlib import Path
import sys
import threading

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from perception.rmuc2027_down_lk import DownwardLK, LK
from perception.rmuc2027_downward import Downward


class EmptyMesh:
    def trace(self, origin, rays):
        return np.ones(len(rays)),np.zeros(len(rays),bool)


def sampleSensor():
    sensor = DownwardLK.__new__(DownwardLK)
    Downward.__init__(sensor,mesh=EmptyMesh(),station=1)
    sensor.tracker = LK()
    sensor.renderFlow = lambda p,r: np.full((100,100),100,np.uint8)
    return sensor


def test_parallel_tag_has_no_stale_pixels(tmp_path):
    parallel,serial = sampleSensor(),sampleSensor()
    called = []
    with ExitStack() as stack:
        parallel.enableProfile(tmp_path,stack,lambda: called.append(threading.get_ident()))
        for i,p in enumerate(([.9,1.02,2.22],[4.,1.,2.22],[.9,1.02,2.23])):
            state = parallel.sample(i*.04,p,np.eye(3))
            expected = serial.sample(i*.04,p,np.eye(3))
            assert (state['tag_image'] is None)==(i==1)
            for k in expected:
                assert np.array_equal(state[k],expected[k]),k
    assert len(called)==1 and called[0]!=threading.get_ident()
    assert parallel._tagPool is None
    with (tmp_path/'down_profile.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows)==3
    for row in rows:
        for phases in ('start range trace flow lk join','start tag render decode join'):
            stamps = [int(row[f'{k}_ns']) for k in phases.split()]
            assert stamps==sorted(stamps)
        assert int(row['decode_cpu_ns'])>=int(row['tag_cpu_ns'])


def test_failed_tag_is_not_replaced_with_old_frame(tmp_path):
    sensor = sampleSensor()
    def fail(*args):
        raise RuntimeError("tag failure")
    sensor.tagView = fail
    with ExitStack() as stack:
        sensor.enableProfile(tmp_path,stack)
        with pytest.raises(RuntimeError,match="tag failure"):
            sensor.sample(.04,[.9,1.02,2.22],np.eye(3))
