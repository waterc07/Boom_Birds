# ******************************************************************************
# @file           : evidence.py
# @brief          : 证据指纹：Git 快照与文件 SHA256，供 check_offline 与 sih_manifest 共用。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

"""证据指纹：Git 快照与文件 SHA256，供 check_offline 与 sih_manifest 共用。"""
import hashlib
import os
from pathlib import Path
import subprocess


def git(directory, *args):
    return subprocess.check_output(["git", *args], cwd=directory)


def fileDigest(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def gitSnapshot(directory):
    """源码树快照：HEAD、工作树状态、二进制 diff 哈希与逐文件 SHA256。"""
    directory = Path(directory)
    names = git(directory, "ls-files", "--cached", "--others", "--exclude-standard", "-z")
    paths = (directory / os.fsdecode(name) for name in names.split(b"\0") if name)
    manifest = {
        str(path.relative_to(directory)): fileDigest(path)
        for path in paths if path.is_file()
    }
    return dict(sha=git(directory, "rev-parse", "HEAD").decode().strip(),
                status=git(directory, "status", "--short").decode(),
                diff_sha256=hashlib.sha256(git(directory, "diff", "--binary", "HEAD")).hexdigest(),
                files=manifest)


def fingerprintFiles(paths):
    """{str(path): sha256}；调用方保留自己的文件清单，字段名与顺序不变。"""
    return {str(path): fileDigest(path) for path in paths}
