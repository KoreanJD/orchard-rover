"""F7·F8 전장 보드: ERC·DRC 오류 0, 하네스 커넥터 존재, 부품 정격 여유 1.25배.

kicad-cli가 없으면 ERC·DRC 테스트는 건너뛴다. 정격·하네스 검사는 파일만 읽어 항상 돈다.
보드 재생성: docs/board-design.md 1절
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
KICAD = ROOT / "hardware" / "kicad"
sys.path.insert(0, str(KICAD / "tools"))

from kicli import find_cli  # noqa: E402
from sexp import find, find_all, parse  # noqa: E402

BOARDS = ["power_safety", "mcu_can"]
CLI = find_cli()
needs_cli = pytest.mark.skipif(CLI is None, reason="kicad-cli 없음")

# 하네스 목록(docs/harness-list.md)에서 이 두 보드에 끝나는 선: (보드, 최소 커넥터 수, 최소 핀 수)
HARNESS = {
    "H-A1": ("power_safety", 1, 1),    # 24V_A 트렁크 (M5 러그)
    "H-A3": ("power_safety", 1, 3),    # 24V_BRK±, DRV_EN
    "H-A5": ("power_safety", 1, 4),    # TOOL_EN
    "H-A10": ("power_safety", 1, 2),   # J2 주 버스 직결
    "H-C4": ("power_safety", 1, 12),   # 휠 브레이크 2C ×6
    "H-C5": ("power_safety", 2, 1),    # 제어함→팔 베이스 전원 (24V_A, J2 버스)
    "H-C6": ("power_safety", 1, 5),    # 제어함→팔 베이스 신호 (3C×0.5 + TOOL_EN)
    "H-A2": ("mcu_can", 1, 3),         # 팔 CAN
    "H-C9": ("mcu_can", 2, 4),         # 차체 비상정지 버튼 좌, 우 (4C)
    "H-C10": ("mcu_can", 1, 3),        # 경고등·부저
    "H-C13": ("mcu_can", 1, 6),        # 충전구 덮개 S-CH 2채널 + CHG_DET (E6, 2026-11-13)
}


def _run(kind: str, board: str, out: Path) -> dict:
    src = KICAD / board / f"{board}.{'kicad_sch' if kind == 'sch' else 'kicad_pcb'}"
    cmd = [CLI, kind, "erc" if kind == "sch" else "drc", "--format", "json", "--severity-all", "--output", str(out)]
    if kind == "pcb":
        cmd.append("--schematic-parity")
    subprocess.run(cmd + [str(src)], capture_output=True, text=True, timeout=600)
    return json.loads(out.read_text(encoding="utf-8"))


def _errors(report: dict) -> list[dict]:
    items = list(report.get("violations", [])) + list(report.get("unconnected_items", []))
    items += list(report.get("schematic_parity", []))
    for sheet in report.get("sheets", []):
        items += sheet.get("violations", [])
    return [i for i in items if i.get("severity") == "error" and not i.get("excluded")]


@needs_cli
@pytest.mark.parametrize("board", BOARDS)
def test_erc_zero_errors(board, tmp_path):
    errs = _errors(_run("sch", board, tmp_path / "erc.json"))
    assert errs == [], "\n".join(f"{e['type']}: {e['description']}" for e in errs[:20])


@needs_cli
@pytest.mark.parametrize("board", BOARDS)
def test_drc_zero_errors(board, tmp_path):
    rep = _run("pcb", board, tmp_path / "drc.json")
    errs = _errors(rep)
    assert errs == [], "\n".join(f"{e['type']}: {e['description']}" for e in errs[:20])
    assert rep.get("unconnected_items", []) == [], "미배선 연결이 남아 있다"


def _connectors(board: str):
    """(참조, Harness 필드, 핀 수) 목록."""
    t = parse((KICAD / board / f"{board}.kicad_sch").read_text(encoding="utf-8"))
    out = []
    for s in find_all(t, "symbol"):
        if not find(s, "lib_id"):
            continue
        props = {str(p[1]): str(p[2]) for p in find_all(s, "property")}
        ref = props.get("Reference", "")
        if not ref.startswith("J"):
            continue
        out.append((ref, props.get("Harness", ""), len(find_all(s, "pin"))))
    return out


def test_harness_ids_exist_in_harness_list():
    text = (ROOT / "docs" / "harness-list.md").read_text(encoding="utf-8")
    for hid in HARNESS:
        assert re.search(rf"\|\s*{re.escape(hid)}\s*\|", text), f"{hid}가 harness-list.md 표에 없다"


@pytest.mark.parametrize("hid", sorted(HARNESS))
def test_harness_connector_on_board(hid):
    board, n_min, pins_min = HARNESS[hid]
    hits = [c for c in _connectors(board) if re.search(rf"{re.escape(hid)}(?![0-9])", c[1])]
    assert len(hits) >= n_min, f"{hid}: {board}에 커넥터 {len(hits)}개 (필요 {n_min})"
    assert all(c[2] >= pins_min for c in hits), f"{hid}: 핀 수 부족 {hits}"


def _val(s):
    m = re.fullmatch(r"\s*([\d.]+)\s*([mkM]?)[VA]?\s*", s or "")
    if not m:
        return None
    return float(m.group(1)) * {"m": 1e-3, "k": 1e3, "M": 1e6, "": 1.0}[m.group(2)]


@pytest.mark.parametrize("board", BOARDS)
def test_ratings_have_25pct_margin(board):
    meta = json.loads((KICAD / board / f"{board}.meta.json").read_text(encoding="utf-8"))
    bad, missing = [], []
    for ref, p in meta["parts"].items():
        f = p["fields"]
        for rk, mk in (("Vrated", "Vmax"), ("Irated", "Imax")):
            r, m = _val(f.get(rk)), _val(f.get(mk))
            if r is not None and m is not None and r < 1.25 * m:
                bad.append(f"{ref} {rk} {r} < 1.25 × {m}")
        if re.match(r"^(C|D|Q|U|F|K|J|L)\d", ref) and not (f.get("Vrated") or f.get("Irated") or f.get("Vnote")):
            missing.append(ref)
    assert bad == [], bad
    assert missing == [], f"정격 미기재(예외 메모도 없음): {missing}"


def test_unrouted_report_matches_claim():
    """배선기 보고의 미배선 목록과 DRC 결과가 따로 놀지 않게, 보고 파일이 있으면 비어 있어야 한다."""
    for board in BOARDS:
        rep = KICAD / board / "review" / "route.json"
        if rep.exists():
            data = json.loads(rep.read_text(encoding="utf-8"))
            assert data["unrouted"] == [], f"{board} 미배선: {data['unrouted'][:5]}"
