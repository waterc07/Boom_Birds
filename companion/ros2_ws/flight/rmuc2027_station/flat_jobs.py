"""空地 SITL 与 UC 复飞共用进程锁。每个预演 ID 最多执行一次。"""
import fcntl
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import threading

from config.runtime import resource


def directory(api,key):
    if not isinstance(key,str) or not re.fullmatch('[0-9a-f]{24}',key):
        raise ValueError('空地任务编号无效')
    root=api.batch/'flat-runs'/key
    if not (root/'plan.json').is_file():
        raise FileNotFoundError
    return root


def start(api,key):
    root=directory(api,key)
    with api.lock,(api.jobs/'active').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if (root/'flight.log').exists():
            raise ValueError('该任务已执行，请重新预演')
        if 'returnAt' in json.loads((root/'plan.json').read_text()):
            raise ValueError('提前回库预演不能执行，请重新预演完整任务')
        lock.truncate(0)
        lock.write('flat-'+key)
        lock.flush()
        env=dict(os.environ,PYTHONPATH=':'.join(map(str,[Path(__file__).resolve().parents[1], Path(__file__).resolve().parents[2]/'.venv/lib/python3.12/site-packages', resource('landmark', dataRoot=api.batch.parent)/'ray'])),
                 OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
        with (root/'flight.log').open('xb') as out:
            proc=subprocess.Popen([sys.executable,'-Bs','-m','simulation.gazebo.flat_flight',str(root)],
                    env=env,stdin=subprocess.DEVNULL,stdout=out,stderr=subprocess.STDOUT,
                    pass_fds=(lock.fileno(),),start_new_session=True)
        def wait():
            (root/'exit').write_text(str(proc.wait()))
        threading.Thread(target=wait,daemon=True).start()
    return dict(id=key)


def live(root):
    path=root/'live.json'
    result=dict(state='starting',frames=[],message='准备启动仿真',observed_s=0)
    if path.exists():
        result.update(json.loads(path.read_text()))
    if (root/'exit').exists() and result['state'] not in ('complete','failed'):
        result.update(state='failed',message='仿真进程退出，请检查 flight.log')
    if (root/'frames.jsonl').exists():
        with (root/'frames.jsonl').open() as f:
            result['frames']=[json.loads(row) for row in f if row.endswith('\n')]
    result['front']=(root/'front.jpg').is_file()
    return result
