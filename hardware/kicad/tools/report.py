"""정격 여유표와 IPC-2221 선폭표를 마크다운으로 뽑는다 (docs/board-design.md에 옮긴다).

사용: .venv/Scripts/python.exe hardware/kicad/tools/report.py
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SI = {"m": 1e-3, "u": 1e-6, "k": 1e3, "": 1.0}


def val(s: str | None):
    if not s:
        return None
    m = re.fullmatch(r"\s*([\d.]+)\s*([mukM]?)[VAW]?\s*", s)
    return float(m.group(1)) * SI.get(m.group(2), 1.0) if m else None


def ipc2221_width_mm(i_a: float, dt: float = 20.0, oz: float = 2.0, external: bool = True) -> float:
    """IPC-2221: I = k ΔT^0.44 A^0.725, A [mil²], k 외층 0.048 / 내층 0.024."""
    k = 0.048 if external else 0.024
    area = (i_a / (k * dt ** 0.44)) ** (1 / 0.725)
    thick_mil = 1.378 * oz
    return area / thick_mil * 0.0254


def rating_rows(board: str):
    meta = json.loads((ROOT / board / f"{board}.meta.json").read_text(encoding="utf-8"))
    rows = []
    for ref, p in meta["parts"].items():
        f = p["fields"]
        vr, vm, ir, im = val(f.get("Vrated")), val(f.get("Vmax")), val(f.get("Irated")), val(f.get("Imax"))
        if vr is None and ir is None and "Vnote" not in f:
            continue
        rv = f"{vr / vm:.2f}" if vr and vm else "-"
        ri = f"{ir / im:.2f}" if ir and im else "-"
        ok = all(x == "-" or float(x) >= 1.25 for x in (rv, ri))
        rows.append((ref, p["value"], f.get("MPN", ""), f.get("Vrated", "-"), f.get("Vmax", "-"), rv,
                     f.get("Irated", "-"), f.get("Imax", "-"), ri,
                     "예외" if "Vnote" in f else ("통과" if ok else "미달"), f.get("Vnote", f.get("Note", ""))))
    return rows


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    for board in ("power_safety", "mcu_can"):
        print(f"\n### {board}\n")
        print("| 참조 | 값 | 품번 (잠정) | V 정격 | V 최대 | 비 | I 정격 | I 최대 | 비 | 판정 | 비고 |")
        print("|---|---|---|---|---|---:|---|---|---:|---|---|")
        groups = {}
        for r in rating_rows(board):
            key = (r[1], r[2], r[3], r[4], r[6], r[7], r[9])
            groups.setdefault(key, [r, []])[1].append(r[0])
        for (key, (r, refs)) in groups.items():
            refs_s = ", ".join(refs) if len(refs) <= 4 else f"{refs[0]} 외 {len(refs) - 1}개"
            print(f"| {refs_s} | {r[1]} | {r[2]} | {r[3]} | {r[4]} | {r[5]} | {r[6]} | {r[7]} | {r[8]} | {r[9]} | {r[10][:60]} |")
    print("\n### IPC-2221 선폭 (외층 2 oz, ΔT 20 °C, 설계 전류 = 퓨즈 정격)\n")
    print("| 넷 | 보드 | 설계 전류 A | 필요 폭 mm | 사용 폭 mm | 판정 |")
    print("|---|---|---:|---:|---:|---|")
    for board, oz in (("power_safety", 2.0), ("mcu_can", 1.0)):
        meta = json.loads((ROOT / board / f"{board}.meta.json").read_text(encoding="utf-8"))
        for n, v in meta["nets"].items():
            if not v.get("current"):
                continue
            need = ipc2221_width_mm(v["current"], oz=oz)
            used = v.get("width") or 0
            how = f"{used:.1f}" if used else "존 (아래)"
            ok = "통과" if (used and used >= need) else ("존" if not used else "미달")
            print(f"| {n} | {board} | {v['current']:g} | {need:.2f} | {how} | {ok} |")


if __name__ == "__main__":
    main()
