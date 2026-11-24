"""BOM (K4) 와 S21 예산 묶음 (A5) 검증."""

from __future__ import annotations

import re

import pytest

from orchard_rover import bom
from orchard_rover import mass_budget as mb
from orchard_rover import power_budget as pb

PLAN = bom.ROOT / "docs" / "budget-plan.md"


def test_rows_well_formed() -> None:
    ids = [r.id for r in bom.ROWS]
    assert len(ids) == len(set(ids))
    for r in bom.ROWS:
        assert r.group in bom.GROUPS, r.id
        assert r.stage in bom.STAGES, r.id
        assert r.make_buy in (bom.MAKE, bom.BUY), r.id
        assert r.price_status in (bom.CONFIRMED, bom.PROVISIONAL), r.id
        assert r.qty > 0 and r.unit_krw > 0, r.id
        assert r.item.strip() and r.part.strip() and r.source.strip(), r.id
        for p, n in r.cad:
            re.compile(p)
            assert n >= 0, r.id


def test_totals_compute() -> None:
    by_group = bom.totals_by_group()
    by_stage = bom.totals_by_stage()
    total = bom.grand_total()
    assert sum(by_group.values()) == total == sum(by_stage.values())
    assert total == sum(r.qty * r.unit_krw for r in bom.ROWS if bom.phase(r) == 1)
    assert bom.grand_total(None) == sum(r.qty * r.unit_krw for r in bom.ROWS) == total + bom.grand_total(2)


def test_phase_split_2026_11_19() -> None:
    """범위 변경 (제초·운반·순찰): 팔·가위·팔 전장·팔 시험대는 2차 보관, 예초 장치·적재대는 1차."""
    p = {r.id: bom.phase(r) for r in bom.ROWS}
    assert all(p[r.id] == 2 for r in bom.ROWS if r.group in (bom.ARM_DRIVE, bom.ARM_MACH))
    assert p["TL-01"] == p["EL-01"] == p["TS-01"] == 2
    assert p["WD-01"] == p["DK-01"] == p["DR-02"] == p["EL-16"] == 1
    assert bom.totals_by_group()[bom.ARM_DRIVE] == 0
    r = next(r for r in bom.ROWS if r.id == "CH-05")       # HNTT5-5 ×60, 확정 가격
    assert r.total_krw == 60 * 449
    assert 0.0 < bom.confirmed_ratio() < 1.0


def test_csv_matches_generator() -> None:
    """docs/bom.csv 는 bom.py 출력과 같아야 한다 (손으로 고치지 않는다)."""
    assert bom.CSV_PATH.read_text(encoding="utf-8") == bom.render_csv()


def test_s21_allocation_parsed() -> None:
    alloc = bom.s21_allocation()
    assert sum(alloc.values()) == 2070                       # S21 한도 (2026-11-09, 10S6P 반영)
    assert set(bom.GROUPS) | {bom.RESERVE} == set(alloc)
    assert alloc[bom.RESERVE] >= 0.15 * 2070


def test_mass_sheet_purchased_items_in_bom() -> None:
    """질량 시트의 구매품 (사양 할당 제외) 은 모두 BOM 줄의 refs 에 있다."""
    names = {i.name for i in mb.items()}
    referenced = {n for r in bom.ROWS for n in r.refs}
    assert referenced <= names, referenced - names
    need = {i.name for i in mb.items() if i.purchased and i.status != mb.SPEC}
    assert need <= referenced, sorted(need - referenced)
    for r in bom.ROWS:
        m = bom.unit_mass(r)
        assert m is None or m > 0, r.id


def test_battery_within_power_budget_range() -> None:
    lo, hi = pb.BATTERIES[pb.SELECTED_BATTERY].price_krw
    pack = sum(r.total_krw for r in bom.ROWS if r.group == bom.BATTERY)
    assert lo <= pack <= hi
    cells = next(r for r in bom.ROWS if r.id == "BT-01")
    bat = pb.BATTERIES[pb.SELECTED_BATTERY]
    assert cells.qty == bat.series * bat.parallel


def test_budget_plan_bom_column_matches() -> None:
    """budget-plan.md 배분표의 BOM 칸 (만 원) 이 생성기 합계와 같다."""
    text = PLAN.read_text(encoding="utf-8")
    tg = bom.totals_by_group()
    seen = set()
    for line in text.splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if line.startswith("|") and cells[0] in bom.GROUPS and len(cells) >= 4 and cells[2].isdigit():
            assert int(cells[2]) == round(tg[cells[0]] / 1e4), cells[0]
            seen.add(cells[0])
    assert seen == set(bom.GROUPS)


@pytest.mark.slow
@pytest.mark.parametrize("phase, min_leaves", [(1, 150), (2, 200)])
def test_every_cad_part_maps_to_bom_row(phase, min_leaves) -> None:
    """K4 누락 0: 전체 조립의 모든 잎 부품이 BOM 줄 하나에 붙고, CAD 개수 × 개당 수량 = BOM 수량.

    1차 (기본) 조립 (구동체 + 적재대 + 예초 장치) ↔ 1차 줄, 2차 (구동체 + J1 + 팔) ↔ 예초 장치·적재대를 뺀 줄."""
    keys = bom.cad_leaf_keys(phase)
    cov = bom.cad_coverage(keys, phase=phase)
    assert cov["leaves"] > min_leaves
    assert cov["missing"] == []
    assert cov["multi"] == []
    assert cov["qty_mismatch"] == {}
    assert cov["unused"] == []
    tops = {k.split("/")[0] for k in keys}
    if phase == 1:
        assert tops == {"rover", "deck", "weeder"}
    else:
        assert {"J1", "arm", "gas_spring"} <= tops and not {"deck", "weeder"} & tops


def test_cad_rows_split_by_phase() -> None:
    """1차 대조 줄 = 1차 줄 (팔·가위 줄 없음), 2차 대조 줄 = 예초 장치·적재대를 뺀 줄 (팔 줄 그대로)."""
    one = {r.id for r in bom.cad_rows(1)}
    two = {r.id for r in bom.cad_rows(2)}
    assert {"WD-01", "WD-06", "DK-01", "CH-02"} <= one and not {"WD-01", "DK-01"} & two
    assert all(bom.phase(r) == 1 for r in bom.cad_rows(1))
    assert {r.id for r in bom.ROWS if r.group == bom.ARM_DRIVE} <= two
