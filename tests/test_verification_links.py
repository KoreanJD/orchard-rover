"""J1: S1~S24와 B5 안전 기능이 모두 시험에 연결되는지 검사한다."""

from __future__ import annotations

import csv
import importlib.util
import shutil
import sys
from pathlib import Path

import pytest

from orchard_rover import verification_links as vl

LINT = vl.REPO / ".claude/skills/orchard-fmea/scripts/fmea_lint.py"
COPIED = (vl.QA_DOC, vl.WBS_DOC, vl.FUNCTION_DOC, vl.PLAN_DOC, *vl.RISK_FILES)


def test_all_links_present() -> None:
    assert vl.check_links() == []


def test_every_target_has_test_and_criterion() -> None:
    rows = {r["대상"]: r for r in vl.plan_rows()}
    assert vl.system_targets() == [f"S{i}" for i in range(1, 25)]
    for sid in vl.system_targets():
        assert rows[sid]["합격 기준"], sid


def test_functions_link_one_to_one_with_j7() -> None:
    functions = vl.safety_functions()
    tests = [f["시험 ID"] for f in functions.values()]
    assert len(tests) == len(set(tests))
    assert all(t.startswith("J7-") for t in tests)


@pytest.mark.parametrize("name, fragment", [
    ("비상정지", "0.5 s"),
    ("조작기 신호 끊김", "200 ms"),
    ("내부 통신 끊김", "100 ms"),
])
def test_qa_reaction_times_carried_over(name: str, fragment: str) -> None:
    """QA 문서의 시간 값이 명세와 합격 기준에 그대로 있어야 한다."""
    function = next(f for f in vl.safety_functions().values() if name in f["기능"])
    row = next(r for r in vl.plan_rows() if r["대상"] == function["ID"])
    assert fragment in function["반응 시간"]
    assert fragment in row["합격 기준"]


def test_required_functions_and_obstacle_phase() -> None:
    functions = vl.safety_functions().values()
    for name in ("비상정지", "신호 끊김", "장애물", "작업 영역", "기울기", "충전"):
        assert any(name in f["기능"] for f in functions), name
    assert next(f for f in functions if "장애물" in f["기능"])["단계"] == "2차"


@pytest.mark.parametrize("name", vl.RISK_FILES)
def test_every_risk_row_has_mitigation(name: str) -> None:
    """B4 QA: 위험마다 저감 대책과 담당 작업을 지정한다."""
    with (vl.REPO / name).open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            assert row["action"] and row["owner_wbs"] and row["test"], row["id"]


@pytest.mark.parametrize("name", vl.RISK_FILES)
def test_risk_files_pass_fmea_lint(name: str) -> None:
    if not LINT.exists():
        pytest.skip("orchard-fmea 스킬이 없는 체크아웃")
    spec = importlib.util.spec_from_file_location("fmea_lint", LINT)
    lint = importlib.util.module_from_spec(spec)
    sys.modules["fmea_lint"] = lint
    spec.loader.exec_module(lint)
    rows = lint.load(vl.REPO / name)
    seen: set[str] = set()
    assert [e for r in rows for e in lint.check_row(r, seen)] + lint.coverage(rows) == []


@pytest.fixture
def copy_root(tmp_path: Path) -> Path:
    for name in COPIED:
        target = tmp_path / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(vl.REPO / name, target)
    return tmp_path


def _drop_row(root: Path, name: str, prefix: str) -> None:
    path = root / name
    lines = path.read_text(encoding="utf-8").splitlines()
    kept = [l for l in lines if not l.startswith(prefix)]
    assert len(kept) < len(lines)
    path.write_text("\n".join(kept) + "\n", encoding="utf-8")


def test_missing_target_link_is_reported(copy_root: Path) -> None:
    """S7 시험 행을 지우면 검사가 잡아야 한다."""
    _drop_row(copy_root, vl.PLAN_DOC, "| S7 |")
    assert "시험 연결 없음: S7" in vl.check_links(copy_root)


def test_missing_function_link_is_reported(copy_root: Path) -> None:
    _drop_row(copy_root, vl.PLAN_DOC, "| SF-05 |")
    assert "시험 연결 없음: SF-05" in vl.check_links(copy_root)


def test_new_function_without_test_is_reported(copy_root: Path) -> None:
    """명세에 새 기능이 추가되면 시험도 있어야 한다."""
    path = copy_root / vl.FUNCTION_DOC
    text = path.read_text(encoding="utf-8")
    row = "| SF-99 | 신규 | 1차 | 조건 | 1 s | 정지 | 측정 | J7-99 | E5 | 없음 |\n"
    path.write_text(text.replace("\n\n## 2.", "\n" + row + "\n## 2.", 1), encoding="utf-8")
    assert "시험 연결 없음: SF-99" in vl.check_links(copy_root)


def test_target_removed_from_qa_is_reported(copy_root: Path) -> None:
    _drop_row(copy_root, vl.QA_DOC, "| S21 |")
    assert any("S1~S24" in e for e in vl.check_links(copy_root))
