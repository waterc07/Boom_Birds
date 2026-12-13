"""离线检查的 pytest JUnit 结果判定。"""
from pathlib import Path
import xml.etree.ElementTree as ET


def _counts(path: Path) -> dict[str, int]:
    counts = dict.fromkeys(("tests", "failures", "errors", "skipped"), 0)
    suites = list(ET.parse(path).iter("testsuite"))
    if not suites:
        raise ValueError("缺少 testsuite")
    for suite in suites:
        for key in counts:
            value = int(suite.get(key, "0"))
            if value < 0:
                raise ValueError(f"{key} 为负数")
            counts[key] += value
    return counts


def junitResult(path: Path, started: float, returncode: int) -> tuple[str, dict]:
    detail = {"returncode": returncode}
    try:
        if not path.is_file() or path.stat().st_mtime < started:
            return "FAIL", {**detail, "error": "未生成本次 JUnit 报告"}
        detail.update(_counts(path))
    except (ET.ParseError, ValueError, OSError, LookupError) as exc:
        return "FAIL", {**detail, "error": f"JUnit 报告无效：{exc}"}
    if returncode or detail["failures"] or detail["errors"]:
        return "FAIL", detail
    if detail["skipped"] or not detail["tests"]:
        return "PARTIAL", detail
    return "PASS", detail
