"""코드·문서의 MISUMI 품번을 찾아 docs/misumi-ledger.csv의 확인 기록과 대조한다."""

from __future__ import annotations

import argparse
import csv
import re
import sys
from collections import defaultdict
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
LEDGER = ROOT / "docs" / "misumi-ledger.csv"
STALE_DAYS = 180
PATTERNS = re.compile(
    r"\b("
    r"BGRBB\d+[A-Z]*(?:-\d+)?"   # 베어링 홀더 세트
    r"|PSCS\d+(?:-\d+)?"         # 세트 칼라
    r"|SHF\d+"                   # 플랜지형 샤프트 홀더
    r"|SFJ\d+"                   # 직선축
    r"|STWN\d+"                  # 축용 스냅링
    r"|JO-\d+"                   # 홀용 C형 멈춤링 (이와타 JIS, MISUMI 판매)
    r"|HFS\d-\d{4}"              # 알루미늄 프로파일
    r"|FGSS\d+[A-Z]?"            # 가스 스프링
    r"|UWRF\d+"                  # 우레탄 휠
    r")\b"
)
SOURCES = [("orchard_rover", "*.py"), ("docs", "*.md"), ("tests", "*.py")]


def scan() -> dict[str, set[str]]:
    """품번 -> 나타난 파일 목록."""
    found: dict[str, set[str]] = defaultdict(set)
    for folder, pattern in SOURCES:
        for path in (ROOT / folder).glob(pattern):
            if path.name == "productization-wbs.md":
                continue                      # 계획 문서는 설계 근거가 아님
            for part in PATTERNS.findall(path.read_text(encoding="utf-8")):
                found[part].add(path.relative_to(ROOT).as_posix())
    # BGRBB6001처럼 줄여 쓴 이름은 전체 품번(BGRBB6001DD-25)에 합친다.
    for part in sorted(found, key=len):
        longer = [other for other in found if other != part and other.startswith(part)]
        if longer:
            found[max(longer, key=len)] |= found.pop(part)
    return found


def load_ledger() -> dict[str, dict]:
    """기록에서 품번별 최신 행."""
    if not LEDGER.exists():
        return {}
    with LEDGER.open(encoding="utf-8-sig", newline="") as f:
        rows = sorted(csv.DictReader(f), key=lambda r: r["checked_on"])
    return {r["part"]: r for r in rows}


def status_of(entry: dict | None) -> str:
    """기록 한 행의 상태."""
    if entry is None:
        return "미확인"
    if entry["matches_code"] == "no":
        return "불일치"
    if entry["matches_code"] == "unverifiable":
        return "확인 불가"
    age = (date.today() - date.fromisoformat(entry["checked_on"])).days
    return "오래됨" if age > STALE_DAYS else "확인됨"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--part", default="", help="품번 앞부분으로 거르기 (예: BGRBB)")
    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")

    ledger = load_ledger()
    found = scan()
    rows = [(part, status_of(ledger.get(part)), ledger.get(part), sorted(files))
            for part, files in sorted(found.items()) if part.startswith(args.part)]

    print("| 품번 | 상태 | 확인일 | 쓰는 곳 |")
    print("|---|---|---|---|")
    for part, status, entry, files in rows:
        print(f"| {part} | {status} | {entry['checked_on'] if entry else '-'} | {', '.join(files)} |")
    unused = sorted(set(ledger) - set(found))
    if unused:
        print(f"\n기록에는 있지만 코드·문서에 없는 품번: {', '.join(unused)}")
    open_items = sum(r[1] != "확인됨" for r in rows)
    print(f"\n{len(rows)}종 중 확인 필요 {open_items}종")
    return 0


if __name__ == "__main__":
    sys.exit(main())
