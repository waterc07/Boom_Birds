"""仿真路径。版本默认值随仓库保存，BB_FLIGHT_PATHS 指向本机覆盖文件。"""
import json
import os
from pathlib import Path

CONFIG = Path(__file__).resolve().parent
LOCAL = Path.home() / 'workspace/Boom_Birds-local'


def profile(name):
    return json.loads((CONFIG / (name + '.json')).read_text(encoding='utf-8'))


def loadPaths():
    paths = profile('runtime')
    for name in ('175g', '340g'):
        paths[name] = profile('airframes/' + name)['assets']
    override = os.environ.get('BB_FLIGHT_PATHS')
    if override:
        file = Path(override)
        if not file.is_absolute():
            raise ValueError('BB_FLIGHT_PATHS must be an absolute path')
        local = json.loads(file.read_text(encoding='utf-8'))
        if not isinstance(local, dict) or local.keys() - paths.keys():
            raise ValueError('invalid flight path keys')
        for key, value in local.items():
            if not isinstance(value, str) or not Path(value).is_absolute() or any(c in value for c in '\n\r\0'):
                raise ValueError(f'expected absolute path for {key}')
        paths.update(local)
    return paths


_PATHS = loadPaths()


def resource(name, *, dataRoot=None):
    path = Path(_PATHS[name]).expanduser()
    if path.is_absolute():
        return path
    if path.parts[0] == 'bb_data' and dataRoot is not None:
        return Path(dataRoot).joinpath(*path.parts[1:])
    if path.parts[0] == 'bb_build' and os.environ.get('BB_BUILD_ROOT'):
        build = Path(os.environ['BB_BUILD_ROOT'])
        if not build.is_absolute():
            raise ValueError('BB_BUILD_ROOT must be an absolute path')
        return build.joinpath(*path.parts[1:])
    return LOCAL / path


if __name__ == '__main__':
    import sys
    for key in sys.argv[1:]:
        if key in ('profile', 'seed'):
            print(profile('sensors/simulation')[key])
        else:
            print(resource(key))
