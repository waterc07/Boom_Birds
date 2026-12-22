"""本机 EGO 管理器端到端检查。测试通过 socketpair 启动独立进程，不启动仿真。"""
from pathlib import Path
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from rmuc2027_station.ego_full import DEFAULT_BUILD, Planner

START = np.array([.898, 1.025, 2.422])
GOAL = np.array([-1.4, 4., 2.422])
CENTER = (START+GOAL)/2
UNIT = (GOAL-START)/np.linalg.norm(GOAL-START)
CLOUD = CENTER + np.array([(u,v,0.) for u in np.linspace(-.16,.16,11)
                           for v in np.linspace(-.16,.16,11)])


@pytest.fixture(scope='module')
def planner(tmp_path_factory):
    folder = Path(os.getenv('BB_EGO_BUILD', DEFAULT_BUILD))
    if not (folder/'ego_bridge').is_file():
        pytest.skip('run ego_full/build.sh and set BB_EGO_BUILD')
    with Planner(folder, log=tmp_path_factory.mktemp('bridge')/'run.log') as p:
        yield p
    assert p.process is None


@pytest.mark.parametrize('speed',[0.,.6,1.,1.5])
def test_in_motion_replan(planner, speed):
    v = speed*UNIT
    result = planner.plan(START,v,GOAL,CLOUD,2.,3.5)
    assert result is not None, planner.reason
    t = result['t']
    assert np.all(np.diff(t)>0.) and np.max(np.diff(t)) <= .040001
    assert np.allclose(result['p'][0],START)
    assert np.linalg.norm(result['p'][-1]-GOAL) <= .08
    assert np.linalg.norm(result['v'][0]-v) <= .200001
    assert np.linalg.norm(result['v'], axis=1).max() <= 2.00001
    assert np.linalg.norm(result['a'], axis=1).max() <= 3.50001
    d = np.linalg.norm(np.maximum(np.abs(result['p']-CENTER)-[.16,.16,.37],0.),axis=1)
    assert d.min() > .2


def test_frame_replacement_and_occupied_endpoints(planner):
    v = np.zeros(3)
    pid = planner.process.pid
    for p,reason in [(GOAL,'goal'),(START,'start')]:
        assert planner.plan(START,v,GOAL,[p],1.8,3.6) is None
        assert planner.reason == reason
    assert planner.plan(START,v,START,[],1.8,3.6) is None
    assert planner.reason=='near'
    free = planner.plan(START,v,GOAL,[],1.8,3.6)
    assert np.linalg.norm(np.cross(free['p']-START,UNIT),axis=1).max() < 1.e-6
    assert planner.warmup().process.pid == pid


@pytest.mark.parametrize('cloud',[[1.,2.], [[np.inf,1.,1.]], [[np.nan,1.,1.]], np.zeros((65537,3))])
def test_bad_input_rejected_before_launch(cloud):
    p = Planner()
    with pytest.raises(ValueError):
        p.plan(START,UNIT,GOAL,cloud,1.8,3.6)
    assert p.process is None


def test_process_exit_recovery(planner):
    old = planner.process
    old.terminate()
    old.wait(timeout=3.)
    assert planner.plan(START,UNIT,GOAL,[],1.8,3.6) is not None
    assert planner.process is not old


@pytest.mark.parametrize('response,reason', [
    ('sys.stdin.buffer.read(1)', 'timeout'),
    ('print("corrupt", flush=True)', 'protocol'),
])
def test_failed_worker_discards_response(tmp_path, response, reason):
    worker = tmp_path/'ego_bridge'
    worker.write_text('#!/usr/bin/python3\nimport sys\nprint("READY", flush=True)\n'
                      'sys.stdin.buffer.readline()\n' + response + '\n')
    worker.chmod(0o700)
    log = tmp_path/'failure.log'
    with Planner(tmp_path, log=log, timeout=.03) as p:
        assert p.plan(START, UNIT, GOAL, [], 2., 3.5) is None
        assert p.reason == reason
        assert p.process is None and p.sock is None and p.stream is None
    assert log.is_file()
