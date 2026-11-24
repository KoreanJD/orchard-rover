"""회로도 정의의 실장 변형 (DNP, Variant 필드) 을 이미 배치·배선된 PCB 에 옮긴다. 배치와 배선은 그대로 둔다.

사용 (KiCad 동봉 파이썬):  "$LOCALAPPDATA/Programs/KiCad/10.0/bin/python.exe" hardware/kicad/tools/variant.py power_safety
build.py 가 만든 <보드>.meta.json 의 parts[ref].dnp, fields.Variant 를 읽는다. 변형을 바꾸면 (ORC_BOARD_PHASE)
build.py 를 먼저 돌린 뒤 이것을 돌린다. pcbgen.py 로 새로 만들 때도 같은 값을 넣는다.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pcbnew

ROOT = Path(__file__).resolve().parent.parent


def apply(name: str) -> tuple[int, int]:
    meta = json.loads((ROOT / name / f"{name}.meta.json").read_text(encoding="utf-8"))
    path = ROOT / name / f"{name}.kicad_pcb"
    board = pcbnew.LoadBoard(str(path))
    dnp = changed = 0
    for fp in board.GetFootprints():
        part = meta["parts"].get(fp.GetReference())
        if part is None:
            continue
        want = bool(part.get("dnp", False))
        variant = part.get("fields", {}).get("Variant")
        if fp.IsDNP() != want:
            fp.SetDNP(want)
            changed += 1
        if variant is not None and (not fp.HasField("Variant") or fp.GetFieldText("Variant") != variant):
            fp.SetField("Variant", variant)
            fld = fp.GetField("Variant")
            fld.SetVisible(False)
            fld.SetLayer(pcbnew.F_Fab)
            changed += 1
        dnp += want
    board.Save(str(path))
    return dnp, changed


if __name__ == "__main__":
    for n in sys.argv[1:] or ["power_safety"]:
        d, c = apply(n)
        print(f"{n}: DNP {d}, 바뀐 항목 {c}")
