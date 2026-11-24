"""목표(S1~S24), 안전 기능(SF), 시험(J1) 사이의 연결을 문서에서 읽어 검사한다.

    python -m orchard_rover.verification_links

오류가 있으면 종료 코드 1이다. 연결이 있는지만 보며 합격 기준의 충분성은 보지 않는다.
"""

from __future__ import annotations

import csv
import re
import sys
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
QA_DOC = "docs/design-targets-qa.md"
WBS_DOC = "docs/productization-wbs.md"
FUNCTION_DOC = "docs/safety-functions.md"
PLAN_DOC = "docs/verification-plan.md"
RISK_FILES = ("docs/risk-assessment.csv", "docs/fmea.csv")

EXPECTED_TARGETS = [f"S{i}" for i in range(1, 25)]     # S22~S24 1차 제초·운반·순찰 (2026-11-19)
FUNCTION_FIELDS = ("감지 조건", "반응 시간", "안전 상태", "시험 방법", "시험 ID", "담당 WBS")
PLAN_FIELDS = ("시험 ID", "방법", "시험 내용", "합격 기준", "담당 WBS", "단계")
METHODS = {"자동", "검토", "측정", "현장"}
EMPTY = {"", "-", "미정", "tbd"}
REVIEW_LABEL = "제안"


@dataclass(frozen=True)
class Table:
    heading: str
    header: list[str]
    rows: list[dict[str, str]]


def _cells(line: str) -> list[str]:
    return [c.strip() for c in line.strip().strip("|").split("|")]


def parse_tables(text: str) -> list[Table]:
    """Markdown 표를 바로 앞 제목과 함께 읽는다."""
    tables: list[Table] = []
    heading = ""
    lines = text.splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].strip()
        if line.startswith("#"):
            heading = line.lstrip("#").strip()
        is_table = (line.startswith("|") and i + 1 < len(lines)
                    and re.fullmatch(r"\|[\s:|-]+\|", lines[i + 1].strip()))
        if not is_table:
            i += 1
            continue
        header = _cells(line)
        i += 2
        rows = []
        while i < len(lines) and lines[i].strip().startswith("|"):
            rows.append(dict(zip(header, _cells(lines[i]))))
            i += 1
        tables.append(Table(heading, header, rows))
    return tables


def _read(root: Path, name: str) -> str:
    return (root / name).read_text(encoding="utf-8")


def _split_ids(value: str) -> list[str]:
    return [t.strip() for t in value.split(";") if t.strip()]


def system_targets(root: Path = REPO) -> list[str]:
    """QA 문서 '시스템 목표' 표의 ID를 순서대로 돌려준다."""
    return [row["ID"] for t in parse_tables(_read(root, QA_DOC))
            if "시스템 목표" in t.heading and "ID" in t.header
            for row in t.rows if re.fullmatch(r"S\d+", row["ID"])]


def wbs_tasks(root: Path = REPO) -> set[str]:
    """WBS 문서의 작업 ID 집합."""
    return {row["ID"] for t in parse_tables(_read(root, WBS_DOC)) if "ID" in t.header
            for row in t.rows if re.fullmatch(r"[A-L]\d+", row["ID"])}


def safety_functions(root: Path = REPO) -> dict[str, dict[str, str]]:
    """B5 표의 기능을 ID별로 돌려준다."""
    return {row["ID"]: row for t in parse_tables(_read(root, FUNCTION_DOC))
            if {"ID", *FUNCTION_FIELDS} <= set(t.header) for row in t.rows}


def plan_rows(root: Path = REPO) -> list[dict[str, str]]:
    """검증 계획의 연결 행 전체."""
    return [row for t in parse_tables(_read(root, PLAN_DOC))
            if {"대상", *PLAN_FIELDS} <= set(t.header) for row in t.rows]


def _check_targets(root: Path, by_target: dict[str, list[dict]]) -> list[str]:
    errors = []
    targets = system_targets(root)
    if targets != EXPECTED_TARGETS:
        errors.append(f"QA 문서의 시스템 목표가 S1~S24와 다름: {targets}")
    errors += [f"시험 연결 없음: {s}" for s in targets if s not in by_target]
    return errors


def _check_functions(root: Path, by_target: dict[str, list[dict]]) -> list[str]:
    errors = []
    functions = safety_functions(root)
    if not functions:
        errors.append("안전 기능 표를 찾지 못함")
    j7_seen: dict[str, str] = {}
    for sid, row in functions.items():
        errors += [f"{sid}: {f} 비어 있음" for f in FUNCTION_FIELDS
                   if row.get(f, "").lower() in EMPTY]
        test = row.get("시험 ID", "")
        if not re.fullmatch(r"J7-\d+", test):
            errors.append(f"{sid}: 시험 ID '{test}'가 J7 시험이 아님")
        if test in j7_seen:
            errors.append(f"{test}: {j7_seen[test]}, {sid}에 중복 연결")
        j7_seen[test] = sid
        linked = by_target.get(sid, [])
        if not linked:
            errors.append(f"시험 연결 없음: {sid}")
        elif [r["시험 ID"] for r in linked] != [test]:
            errors.append(f"{sid}: 명세의 시험 {test}와 계획의 시험이 다름")
    return errors


def _check_plan(root: Path, rows: list[dict[str, str]], tasks: set[str]) -> list[str]:
    errors = []
    known = set(system_targets(root)) | set(safety_functions(root))
    seen: set[str] = set()
    for row in rows:
        target, test = row.get("대상", ""), row.get("시험 ID", "")
        if target not in known:
            errors.append(f"계획의 대상 '{target}'이 목표나 안전 기능에 없음")
        if test in seen:
            errors.append(f"시험 ID 중복: {test}")
        seen.add(test)
        errors += [f"{target}: {f} 비어 있음" for f in PLAN_FIELDS
                   if row.get(f, "").lower() in EMPTY]
        bad = set(row.get("방법", "").split("+")) - METHODS
        if bad:
            errors.append(f"{target}: 알 수 없는 방법 {sorted(bad)}")
        errors += [f"{target}: WBS에 없는 작업 {t}" for t in _split_ids(row.get("담당 WBS", ""))
                   if t not in tasks]
    return errors


def _check_risk_files(root: Path, tests: set[str], tasks: set[str]) -> list[str]:
    errors = []
    for name in RISK_FILES:
        with (root / name).open(encoding="utf-8-sig", newline="") as f:
            for row in csv.DictReader(f):
                rid = row["id"]
                errors += [f"{rid}: WBS에 없는 작업 {t}" for t in _split_ids(row["owner_wbs"])
                           if t not in tasks]
                errors += [f"{rid}: 없는 시험 {t}" for t in _split_ids(row["test"])
                           if t not in tests and t not in tasks]
                if REVIEW_LABEL not in row.get("review", ""):
                    errors.append(f"{rid}: 제안값 표시 없음")
                if row["status"] == "완료":
                    errors.append(f"{rid}: 초안에 status 완료를 쓸 수 없음")
    return errors


def check_links(root: Path = REPO) -> list[str]:
    """모든 연결 오류를 돌려준다. 비어 있으면 통과."""
    rows = plan_rows(root)
    by_target: dict[str, list[dict]] = {}
    for row in rows:
        by_target.setdefault(row.get("대상", ""), []).append(row)
    tasks = wbs_tasks(root)
    tests = {row.get("시험 ID", "") for row in rows}
    return (_check_targets(root, by_target) + _check_functions(root, by_target)
            + _check_plan(root, rows, tasks) + _check_risk_files(root, tests, tasks))


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    errors = check_links()
    for e in errors:
        print(e)
    print(f"목표 {len(system_targets())}개, 안전 기능 {len(safety_functions())}개, "
          f"시험 {len(plan_rows())}개, 오류 {len(errors)}건")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
