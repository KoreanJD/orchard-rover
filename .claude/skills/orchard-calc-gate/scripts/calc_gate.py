"""gates.toml의 항목을 현재 코드로 계산해 합격표를 만든다."""

from __future__ import annotations

import argparse
import dataclasses
import math
import sys
import tomllib
from pathlib import Path

SKILL = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))

from orchard_rover import arm_check as arm  # noqa: E402
from orchard_rover import tip_speed as tip  # noqa: E402
from orchard_rover import can_bus as can  # noqa: E402
from orchard_rover import cycloid_check as cyc  # noqa: E402
from orchard_rover import power_budget as pb  # noqa: E402
from orchard_rover import traction_check as tc  # noqa: E402
from orchard_rover import weeder as wd  # noqa: E402
from orchard_rover.rocker_bogie_params import SuspensionParams  # noqa: E402

PASS, FAIL, TODO = "통과(계산)", "미달", "미구현"


def evaluate(gate: dict, names: dict) -> tuple[float | None, str]:
    """(값, 판정). expr이 없으면 미구현, 계산 오류는 숨기지 않고 그대로 올린다."""
    expr = gate.get("expr")
    if not expr:
        return None, TODO
    value = float(eval(expr, {"math": math}, names))  # noqa: S307 - 저장소 안의 고정 식
    ok = value >= gate["limit"] if gate["op"] == ">=" else value <= gate["limit"]
    return value, PASS if ok else FAIL


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--case", default="phase1-weed-carry",
                    help="gates.toml의 [cases] 이름 (기본 1차 phase1-weed-carry, 2026-11-19 범위 변경)")
    ap.add_argument("--out", type=Path, default=ROOT / "output" / "calc_gate.md")
    args = ap.parse_args()

    cfg = tomllib.loads((SKILL / "assets" / "gates.toml").read_text(encoding="utf-8"))
    case = cfg["cases"].get(args.case)
    if case is None:
        ap.error(f"없는 케이스: {args.case} (가능: {', '.join(cfg['cases'])})")

    phase = case.get("phase", 2)
    overrides = {k: v for k, v in case.items() if k not in ("note", "phase")}
    p = dataclasses.replace(SuspensionParams(), **overrides)
    names = {"p": p, "sf": p.safety_factors(), "arm": arm, "tip": tip, "tc": tc, "pb": pb, "cyc": cyc, "can": can,
             "wd": wd, "phase": phase}

    rows, skipped = [], []
    for gate in cfg["gate"]:
        if gate.get("phase", phase) != phase:
            skipped.append(gate["id"])
            continue
        value, verdict = evaluate(gate, names)
        rows.append((gate, value, verdict))

    count = {v: sum(r[2] == v for r in rows) for v in (PASS, FAIL, TODO)}
    lines = [
        f"# 계산 게이트 ({args.case})",
        "",
        f"{case['note']}",
        "",
        f"통과(계산) {count[PASS]} · 미달 {count[FAIL]} · 미구현 {count[TODO]}",
        "",
        *([f"{phase}차 케이스라 판정하지 않은 다른 단계 항목: {', '.join(skipped)}", ""] if skipped else []),
        "| ID | 항목 | 값 | 기준 | 판정 | WBS |",
        "|---|---|---:|---|---|---|",
    ]
    for gate, value, verdict in rows:
        shown = "-" if value is None else f"{value:.2f}"
        lines.append(
            f"| {gate['id']} | {gate['name']} | {shown} | {gate['op']} {gate['limit']:g} "
            f"| {verdict} | {gate['wbs']} |"
        )
    text = "\n".join(lines) + "\n"
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text, encoding="utf-8")
    sys.stdout.reconfigure(encoding="utf-8")
    print(text)
    print(f"-> {args.out}")
    return 0 if count[FAIL] == 0 and count[TODO] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
