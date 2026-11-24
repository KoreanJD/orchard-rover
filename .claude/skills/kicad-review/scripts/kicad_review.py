"""kicad-cli로 ERC, DRC, BOM 정격 여유를 검사해 요약한다."""

from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

MARGIN = 1.25
RATINGS = [("Vrated", "Vmax", "V"), ("Irated", "Imax", "A")]
FIELDS = ["Reference", "Value", "Footprint", "Vrated", "Vmax", "Irated", "Imax", "MPN"]
RATED_REFS = re.compile(r"^(C|D|Q|U|F|K|J|L)\d")    # 정격을 따져야 하는 부품 종류
SI = {"m": 1e-3, "u": 1e-6, "µ": 1e-6, "k": 1e3}


def find_cli() -> str:
    """kicad-cli 경로. 없으면 예외."""
    found = shutil.which("kicad-cli")
    if found:
        return found
    for pattern in (r"%LOCALAPPDATA%\Programs\KiCad\*\bin\kicad-cli.exe",
                    r"C:\Program Files\KiCad\*\bin\kicad-cli.exe"):
        hits = sorted(glob.glob(os.path.expandvars(pattern)))
        if hits:
            return hits[-1]
    raise SystemExit("kicad-cli를 찾지 못했다. KiCad 설치를 확인할 것")


def resolve(target: Path) -> Path:
    """폴더나 파일에서 .kicad_pro를 찾는다."""
    if target.suffix == ".kicad_pro":
        return target
    pros = list(target.glob("*.kicad_pro"))
    if len(pros) != 1:
        raise SystemExit(f"{target}에서 .kicad_pro를 하나로 특정하지 못했다: {pros}")
    return pros[0]


def run(cmd: list[str]) -> subprocess.CompletedProcess:
    """kicad-cli 실행."""
    return subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")


def collect(report: dict) -> list[dict]:
    """ERC·DRC JSON에서 위반 목록을 모은다."""
    items = list(report.get("violations", [])) + list(report.get("unconnected_items", []))
    items += list(report.get("schematic_parity", []))
    for sheet in report.get("sheets", []):
        items += sheet.get("violations", [])
    return [i for i in items if not i.get("excluded")]


def check(cli: str, kind: str, source: Path, out: Path) -> tuple[int, int, list[str]] | None:
    """(오류, 경고, 대표 메시지). 원본 파일이 없으면 None."""
    if not source.exists():
        return None
    cmd = [cli, kind, "erc" if kind == "sch" else "drc", "--format", "json", "--severity-all",
           "--output", str(out)]
    if kind == "pcb":
        cmd.append("--schematic-parity")
    proc = run(cmd + [str(source)])
    if not out.exists():
        raise SystemExit(f"{kind} 검사 실패 ({proc.returncode}): {proc.stderr or proc.stdout}")
    items = collect(json.loads(out.read_text(encoding="utf-8")))
    errors = [i for i in items if i.get("severity") == "error"]
    warns = [i for i in items if i.get("severity") == "warning"]
    summary = [f"[{i.get('severity')}] {i.get('type')}: {i.get('description')}" for i in errors + warns]
    return len(errors), len(warns), summary


def parse_value(text: str, unit: str) -> float | None:
    """'50V', '500mA' 같은 값을 수로. 못 읽으면 None."""
    match = re.fullmatch(rf"\s*([\d.]+)\s*([mukµ]?){unit}?\s*", text or "", re.I)
    if not match:
        return None
    return float(match.group(1)) * SI.get(match.group(2).replace("U", "u").lower() if match.group(2) != "µ" else "µ", 1.0)


def ratings(cli: str, sch: Path, out: Path) -> tuple[list[str], list[str]]:
    """BOM에서 (정격 미달, 정격 미기재)."""
    proc = run([cli, "sch", "export", "bom", "--fields", ",".join(FIELDS),
                "--labels", ",".join(FIELDS), "--group-by", "", "--output", str(out), str(sch)])
    if not out.exists():
        raise SystemExit(f"BOM 추출 실패: {proc.stderr or proc.stdout}")
    with out.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    bad, missing = [], []
    for row in rows:
        refs = [r.strip() for r in row.get("Reference", "").split(",") if r.strip()]
        for rated_key, max_key, unit in RATINGS:
            rated, peak = parse_value(row.get(rated_key, ""), unit), parse_value(row.get(max_key, ""), unit)
            if rated is not None and peak is not None and rated < MARGIN * peak:
                bad.append(f"{','.join(refs)}: {rated_key} {rated:g}{unit} < {MARGIN} × {max_key} {peak:g}{unit}")
        needs = [r for r in refs if RATED_REFS.match(r)]
        if needs and not row.get("Vrated") and not row.get("Irated"):
            missing += needs
    return bad, missing


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("target", type=Path, help="프로젝트 폴더 또는 .kicad_pro")
    ap.add_argument("--show", type=int, default=15, help="위반을 몇 건까지 보일지")
    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")

    cli = find_cli()
    pro = resolve(args.target)
    review = pro.parent / "review"
    review.mkdir(exist_ok=True)
    sch, pcb = pro.with_suffix(".kicad_sch"), pro.with_suffix(".kicad_pcb")
    version = run([cli, "version"]).stdout.strip()
    print(f"{pro.name} (kicad-cli {version})\n")

    fail = False
    for kind, label, source, name in (("sch", "ERC", sch, "erc.json"), ("pcb", "DRC", pcb, "drc.json")):
        result = check(cli, kind, source, review / name)
        if result is None:
            print(f"{label}: {source.name} 없음, 건너뜀")
            continue
        errors, warns, summary = result
        fail |= errors > 0
        print(f"{label}: 오류 {errors}, 경고 {warns}  ({review / name})")
        for line in summary[:args.show]:
            print(f"  {line}")
        if len(summary) > args.show:
            print(f"  ... 외 {len(summary) - args.show}건")

    if sch.exists():
        bad, missing = ratings(cli, sch, review / "bom.csv")
        fail |= bool(bad)
        print(f"\n정격: 미달 {len(bad)}, 미기재 {len(missing)}")
        for line in bad:
            print(f"  {line}")
        if missing:
            shown = ", ".join(missing[:30]) + (" ..." if len(missing) > 30 else "")
            print(f"  미기재: {shown}")
    return 1 if fail else 0


if __name__ == "__main__":
    sys.exit(main())
