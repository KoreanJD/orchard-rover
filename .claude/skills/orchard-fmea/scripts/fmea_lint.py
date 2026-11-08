"""FMEA 표(.csv, .xlsx)의 형식, 조치 규칙, 위험 범위를 검사한다."""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

COLUMNS = ["id", "area", "item", "hazard_type", "failure_mode", "effect", "cause",
           "current_control", "S", "O", "D", "RPN", "action", "owner_wbs", "test", "status"]
AREAS = {"기구", "전장", "SW", "툴", "운용"}
STATUSES = {"미착수", "진행", "완료"}
HAZARDS = {"끼임", "절단", "전도", "충돌", "감전", "화재", "오작동"}          # B4 QA
FAILURE_TOPICS = {"전원", "통신", "엔코더", "브레이크"}                     # B6 QA
RPN_ACTION = 100
SEVERE = 9


def load(path: Path) -> list[dict]:
    """헤더가 있는 행 목록을 문자열 사전으로 읽는다."""
    if path.suffix.lower() == ".xlsx":
        from openpyxl import load_workbook
        rows = list(load_workbook(path, read_only=True, data_only=True).active.iter_rows(values_only=True))
        header = [str(c).strip() if c is not None else "" for c in rows[0]]
        return [{h: ("" if v is None else str(v).strip()) for h, v in zip(header, r)}
                for r in rows[1:] if any(v is not None for v in r)]
    with path.open(encoding="utf-8-sig", newline="") as f:
        return [{k: (v or "").strip() for k, v in r.items()} for r in csv.DictReader(f)]


def check_row(row: dict, seen: set[str]) -> list[str]:
    """행 하나의 오류 목록."""
    errors = []
    rid = row.get("id") or "(id 없음)"
    if rid in seen:
        errors.append(f"{rid}: id 중복")
    seen.add(rid)
    if row.get("area") not in AREAS:
        errors.append(f"{rid}: area '{row.get('area')}'는 {sorted(AREAS)} 중 하나여야 함")
    if row.get("status") not in STATUSES:
        errors.append(f"{rid}: status '{row.get('status')}'는 {sorted(STATUSES)} 중 하나여야 함")
    for col in ("item", "failure_mode", "effect", "cause"):
        if not row.get(col):
            errors.append(f"{rid}: {col} 비어 있음")

    scores = {}
    for key in "SOD":
        try:
            scores[key] = int(float(row.get(key, "")))
        except ValueError:
            errors.append(f"{rid}: {key} 값이 숫자가 아님 ('{row.get(key)}')")
            continue
        if not 1 <= scores[key] <= 10:
            errors.append(f"{rid}: {key}={scores[key]} 범위(1~10) 밖")
    if len(scores) < 3:
        return errors

    rpn = scores["S"] * scores["O"] * scores["D"]
    written = row.get("RPN", "")
    if written and written.replace(".0", "") != str(rpn):
        errors.append(f"{rid}: RPN {written} ≠ S×O×D = {rpn}")
    if scores["S"] >= SEVERE or rpn >= RPN_ACTION:
        why = f"S={scores['S']}" if scores["S"] >= SEVERE else f"RPN={rpn}"
        for col in ("action", "owner_wbs", "test"):
            if not row.get(col):
                errors.append(f"{rid}: {why}인데 {col} 비어 있음")
    return errors


def coverage(rows: list[dict]) -> list[str]:
    """B4·B6 QA가 요구하는 항목이 표에 나타나는지 본다."""
    hazards = {r.get("hazard_type", "") for r in rows}
    text = " ".join(f"{r.get('item', '')} {r.get('failure_mode', '')} {r.get('cause', '')}" for r in rows)
    out = [f"위험 유형 없음: {h}" for h in sorted(HAZARDS - hazards)]
    out += [f"고장 주제 없음: {t}" for t in sorted(FAILURE_TOPICS) if t not in text]
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path", type=Path)
    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")

    rows = load(args.path)
    missing = [c for c in COLUMNS if rows and c not in rows[0]]
    if missing:
        print(f"열 없음: {missing}")
        return 1
    if not rows:
        print("행이 없다.")
        return 1

    seen: set[str] = set()
    errors = [e for r in rows for e in check_row(r, seen)] + coverage(rows)
    for e in errors:
        print(e)
    print(f"{len(rows)}행, 오류 {len(errors)}건")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
