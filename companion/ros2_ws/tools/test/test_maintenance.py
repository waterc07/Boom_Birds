"""离线报告、安装检查和源码指纹回归。"""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools import check_launch_executables as launch
from tools import check_runtime_install as runtime
from tools import evidence
from tools.offline_results import junitResult


@pytest.mark.parametrize("xml, code, expected", [
    ('<testsuite tests="1"/>', 0, "PASS"),
    ('<testsuite tests="1"/>', 1, "FAIL"),
    ('<testsuite tests="1" failures="1"/>', 0, "FAIL"),
    ('<testsuite tests="1" errors="1"/>', 0, "FAIL"),
    ('<testsuite tests="1" skipped="1"/>', 0, "PARTIAL"),
    ('<testsuite tests="0"/>', 0, "PARTIAL"),
    ('<testsuite tests="-1"/>', 0, "FAIL"),
    ('<testsuite tests="bad"/>', 0, "FAIL"),
    ('<testsuites/>', 0, "FAIL"),
    ('<testsuite', 0, "FAIL"),
])
def test_junit_status(tmp_path, xml, code, expected):
    path = tmp_path / "test.xml"
    path.write_text(xml)
    status, detail = junitResult(path, 0, code)
    assert status == expected
    assert detail["returncode"] == code


def test_junit_requires_current_report(tmp_path):
    path = tmp_path / "test.xml"
    assert junitResult(path, 0, 0)[0] == "FAIL"
    path.write_text('<testsuites><testsuite tests="2"/><testsuite tests="3"/></testsuites>')
    assert junitResult(path, 0, 0)[1]["tests"] == 5
    assert junitResult(path, path.stat().st_mtime + 1, 0)[0] == "FAIL"


def test_console_scripts_only(tmp_path, monkeypatch):
    pkg = tmp_path / "boom_birds_demo"
    (pkg / "launch").mkdir(parents=True)
    (pkg / "setup.py").write_text("""
# "obsolete = boom_birds_demo.test:main"
setup(entry_points={
    'console_scripts': ['one = boom_birds_demo.a:main', 'two=boom_birds_demo.b:main'],
    'other': ["hidden = boom_birds_demo.a:main"],
})
raise RuntimeError("must not execute")
""")
    assert launch.declaredEntryPoints(pkg) == {"one", "two"}
    (pkg / "launch/demo.py").write_text("""
Node(package="boom_birds_demo", executable="one")
actions.Node(package="boom_birds_demo", executable="two")
""")
    monkeypatch.setattr(launch, "SRC_DIR", tmp_path)
    installed = Mock(return_value={"one", "two"})
    monkeypatch.setattr(launch, "installedExecutables", installed)
    assert launch.main() == 0
    installed.assert_called_once_with(pkg.name)
    installed.return_value = {"one"}
    assert launch.main() == 1


def test_development_files(tmp_path):
    folder = tmp_path / "lib/demo"
    folder.mkdir(parents=True)
    for name in ("node", "test_node", "profile_test.yaml", "production.yaml"):
        (folder / name).touch()
    errors = []
    runtime.checkDevelopmentFiles(tmp_path, errors)
    assert set(errors) == {
        f"残留开发可执行文件：{folder}/test_node",
        f"残留测试配置：{folder}/profile_test.yaml",
    }


def test_snapshot_paths_and_streaming(tmp_path):
    subprocess.run(["git", "init", "-q"], cwd=tmp_path, check=True)
    subprocess.run(["git", "-c", "user.name=test", "-c", "user.email=test@example.org",
                    "commit", "-qm", "fixture", "--allow-empty"], cwd=tmp_path, check=True)
    path = tmp_path / "数据 file.bin"
    payload = b"x" * (1024 * 1024 + 1)
    path.write_bytes(payload)
    digest = hashlib.sha256(payload).hexdigest()
    assert evidence.gitSnapshot(tmp_path)["files"] == {path.name: digest}
    assert evidence.fingerprintFiles([path]) == {str(path): digest}


def test_probe_handles_timeout(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "path", list(sys.path))
    from tools import sih_feedback_probe as probe

    out = tmp_path / "unused.json"
    monkeypatch.setattr(sys, "argv", ["probe", "--pid", str(os.getpid()), "--out", str(out)])
    monkeypatch.setattr(probe, "verifySihProcess", Mock(side_effect=[True, True, False]))
    monkeypatch.setattr(probe, "listenerTopic", Mock(side_effect=subprocess.TimeoutExpired("mock", 0)))
    assert probe.main() == 2
    assert not out.exists()


@pytest.mark.parametrize("module", ["boom_birds_bringup/tag_task_launch.py",
                                    "boom_birds_bringup/compute_profile.py",
                                    "boom_birds_sensing/stereo_source.py"])
def test_activation_rejects_stale_vio_before_sourcing_install(tmp_path, module):
    tools = Path(__file__).resolve().parents[1]
    package = module.split("/")[0]
    installed = tmp_path / package / "lib/python3.12/site-packages" / module
    installed.parent.mkdir(parents=True)
    installed.write_text("# stale")
    (tmp_path / "setup.bash").write_text("echo loaded")
    result = subprocess.run(["bash", "-c", 'source "$1"', "bash", str(tools / "activate_development_env.sh")],
                            env=dict(os.environ, INSTALL_BASE=str(tmp_path)), capture_output=True, text=True)
    assert result.returncode != 0
    assert str(installed) in result.stderr
    assert "loaded" not in result.stdout
