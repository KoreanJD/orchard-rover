"""보드 회로도와 프로젝트 파일을 만들고 ERC를 돌린다.

사용:  .venv/Scripts/python.exe hardware/kicad/tools/build.py [power_safety|mcu_can ...]
PCB는 KiCad 동봉 파이썬으로 pcbgen.py를 돌린다 (README 참고).
"""

from __future__ import annotations

import importlib
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

from schgen import export_meta, write_schematic  # noqa: E402
from kicli import find_cli  # noqa: E402

BOARDS = ["power_safety", "mcu_can"]


def project_json(name: str, rules: dict) -> dict:
    return {
        "meta": {"filename": f"{name}.kicad_pro", "version": 3},
        "board": {"design_settings": rules.get("design_settings", {})},
        "net_settings": rules.get("net_settings", {"classes": [], "meta": {"version": 4}}),
        "erc": {"erc_exclusions": [], "meta": {"version": 0}},
        "schematic": {"meta": {"version": 1}},
        "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
        "pcbnew": {"page_layout_descr_file": ""},
        "sheets": [],
        "text_variables": {},
    }


def build(name: str) -> int:
    mod = importlib.import_module(f"boards.{name}")
    board = mod.build()
    out = ROOT / name
    out.mkdir(exist_ok=True)
    sch = out / f"{name}.kicad_sch"
    flags = write_schematic(board, sch)
    export_meta(board, out / f"{name}.meta.json")
    pro = out / f"{name}.kicad_pro"
    rules = getattr(mod, "RULES", {})
    if pro.exists():
        data = json.loads(pro.read_text(encoding="utf-8"))
        data.setdefault("board", {})["design_settings"] = rules.get("design_settings", data.get("board", {}).get("design_settings", {}))
        if "net_settings" in rules:
            data["net_settings"] = rules["net_settings"]
    else:
        data = project_json(name, rules)
    pro.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    cli = find_cli()
    rep = out / "review"
    rep.mkdir(exist_ok=True)
    subprocess.run([cli, "sch", "erc", "--format", "json", "--severity-all", "--output",
                    str(rep / "erc.json"), str(sch)], capture_output=True)
    data = json.loads((rep / "erc.json").read_text(encoding="utf-8"))
    items = [v for s in data.get("sheets", []) for v in s.get("violations", [])]
    errs = [v for v in items if v["severity"] == "error"]
    warns = [v for v in items if v["severity"] == "warning"]
    print(f"{name}: 부품 {len(board.parts)}, 넷 {len(board.connectivity())}, PWR_FLAG {len(flags)}, "
          f"ERC 오류 {len(errs)} 경고 {len(warns)}")
    for v in (errs + warns)[:40]:
        its = "; ".join(i.get("description", "") for i in v.get("items", []))
        print(f"  [{v['severity']}] {v['type']}: {v['description']} | {its}")
    return len(errs)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    names = sys.argv[1:] or BOARDS
    bad = sum(build(n) for n in names)
    sys.exit(1 if bad else 0)
