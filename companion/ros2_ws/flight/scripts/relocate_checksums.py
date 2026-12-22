"""按原哈希核对迁移目标，再更新本机旧批次的依赖路径。默认只检查。"""
import argparse
from hashlib import sha256
from pathlib import Path
from tempfile import NamedTemporaryFile


def relocate(path, replacements, apply=False):
    original = path.read_bytes()
    data = original
    for old, new in replacements.items():
        digest = sha256(new.read_bytes()).hexdigest()
        after = f'{digest}  {new}\n'.encode()
        if after in data:
            continue
        before = f'{digest}  {old}\n'.encode()
        if data.count(before)!=1:
            raise ValueError(f'checksum or source path mismatch: {path} -> {new}')
        data = data.replace(before,after)
    if original==data:
        return
    print(path)
    if apply:
        backup = path.with_name(path.name+'.pre-flight-'+sha256(original).hexdigest()[:12])
        if not backup.exists():
            with backup.open('xb') as f:
                f.write(original)
        if backup.read_bytes()!=original or path.read_bytes()!=original:
            raise ValueError(f'manifest changed: {path}')
        with NamedTemporaryFile(dir=path.parent,delete=False) as f:
            f.write(data)
        tmp = Path(f.name)
        tmp.chmod(path.stat().st_mode & 0o777)
        tmp.replace(path)
        if path.read_bytes()!=data:
            raise ValueError(f'verification failed: {path}')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply',action='store_true')
    args = parser.parse_args()
    flight = Path(__file__).resolve().parents[1]
    tools = flight.parent/'tools'
    base = flight.parents[3]/'Boom_Birds-local'
    batch = base/'bb_data/rmuc2027-vision-v1-20261220-01'
    snapshot = batch/'fast_source/companion/ros2_ws/tools'
    relocate(batch/'dependencies.sha256',
             {tools/name:snapshot/name for name in ('rmuc2027_sih_audit.py','rmuc2027_return.py')},args.apply)
    ray = base/'bb_build/rmuc2027-overlap-20261220-01/ready'
    if ray.exists():
        relocate(ray,{tools/'rmuc2027_raymap.cpp':flight/'native/rmuc2027_raymap.cpp'},args.apply)
