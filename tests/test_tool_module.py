"""툴 모듈 (H4·H5): 형상, S3 질량, 퀵체인저 반복 정밀도, 운반 자세 간격, D8 what-if 가 기본값을 건드리지 않음."""

from __future__ import annotations

from itertools import combinations

import pytest

cq = pytest.importorskip("cadquery")

from orchard_rover import tool_module as tm  # noqa: E402


@pytest.fixture(scope="module")
def tool():
    return {n: o.val() for n, (o, _) in tm.build_tool().items()}


def test_names_prefixed_for_stage_5(tool) -> None:
    assert tool and all(n.startswith("tool_") for n in tool)


def test_tool_parts_do_not_overlap(tool) -> None:
    hits = [(a, b) for a, b in combinations(tool, 2) if tool[a].intersect(tool[b]).Volume() > 1.0]
    assert hits == []


@pytest.mark.slow
def test_tool_clears_wrist_and_seats_on_flange(tool) -> None:
    """홈 자세에서 손목 부품과 겹치지 않고, 로봇측 판은 ISO 플랜지 면에 닿는다 (스피곳은 리세스 안)."""
    from orchard_rover.wrist_joint import WristParams, build_wrist
    wrist = {n: o.val() for n, (o, _) in build_wrist(WristParams(x_j3=500.0, x_flange=1050.0)).items()}
    hits = [(a, b) for a in wrist for b in tool if wrist[a].intersect(tool[b]).Volume() > 1.0]
    assert hits == []
    assert wrist["iso_flange"].distance(tool["tool_qc_robot"]) < 0.1


def test_stack_positions() -> None:
    p = tm.ToolParams()
    assert p.x_qc_tool == p.x_flange + p.plate_t
    assert p.x_tip - p.x_flange == pytest.approx(2 * p.plate_t + p.bracket_t + p.gap + p.shear.length)


def test_s3_mass_within_limit() -> None:
    r = tm.s3_check()
    assert r["ok"] and 1.0 < r["mass_kg"] <= tm.S3_TOOL_KG


def test_s3_payload_curve_and_cg_limit() -> None:
    """S3 가반 곡선 (2026-11-08): CG 가 멀수록 최대 질량이 줄고, 3 kg 은 CG 한계 안에서만 D8 통과.
    실제 툴은 자기 CG 의 한계 아래 (곡선 아래) 다."""
    curve = tm.s3_payload_curve((60.0, 80.0, 120.0, 160.0))
    ms = [m for _, m in curve]
    assert all(a > b for a, b in zip(ms, ms[1:]))
    lim = tm.s3_cg_limit_mm()
    assert 80.0 <= lim < 120.0
    ok = tm.d8_what_if(tm.S3_TOOL_KG, lim - 1.0, 30.0)
    bad = tm.d8_what_if(tm.S3_TOOL_KG, lim + 2.0, 30.0)
    assert all(r["ratio"] >= 1.0 for r in ok.values())
    assert any(r["ratio"] < 1.0 for r in bad.values())
    r = tm.s3_check()
    assert r["ok"] and r["ok_d8"] and r["mass_kg"] < r["payload_max_at_tool_cg_kg"] < tm.S3_TOOL_KG
    assert r["cg_offset_mm"] > lim                # 실제 툴 CG 는 3 kg 한계 밖 → 질량 조건부 통과


def test_mass_properties_reasonable() -> None:
    mp = tm.mass_properties()
    assert 60.0 < mp["cg_offset_mm"] < 250.0
    assert mp["roll_offset_mm"] < 30.0          # 시트 가정 (TOOL_ROLL_OFFSET 30) 이하
    assert mp["tip_offset_mm"] > 150.0          # 실제 가위는 시트 TIP_OFFSET 150 보다 길다 (보고 항목)


def test_qc_repeatability_within_h4() -> None:
    r = tm.qc_repeatability()
    assert r["ok"] and r["tip_total"] <= tm.H4_REPEAT_MM


def test_what_if_reproduces_baseline_and_restores_defaults() -> None:
    from orchard_rover import mass_budget as mb
    from orchard_rover.arm_check import joint_margins
    base = joint_margins()
    x_tool, roll, demand = mb.X_TOOL, mb.TOOL_ROLL_OFFSET, mb.j2_demand()["sweep"]
    same = tm.d8_what_if(tm.S3_TOOL_KG, mb.TOOL_CG_OFFSET, mb.TOOL_ROLL_OFFSET)
    for j in base:
        assert same[j]["ratio"] == pytest.approx(base[j]["ratio"], rel=1e-9)
    tm.d8_what_if(1.0, 300.0, 50.0)
    assert (mb.X_TOOL, mb.TOOL_ROLL_OFFSET) == (x_tool, roll)
    assert mb.j2_demand()["sweep"] == pytest.approx(demand)
    after = joint_margins()
    for j in base:
        assert after[j]["ratio"] == pytest.approx(base[j]["ratio"], rel=1e-12)


def test_d8_passes_with_cad_tool() -> None:
    mp = tm.mass_properties()
    m = tm.d8_what_if(mp["mass_kg"], mp["cg_offset_mm"], mp["roll_offset_mm"])
    assert all(m[j]["ratio"] >= 1.0 for j in m)


def test_d8_heavier_moment_is_worse() -> None:
    """같은 질량에서 CG 가 멀어지면 J2~J5 여유비가 줄어든다 (what-if 방향 확인)."""
    a = tm.d8_what_if(2.0, 100.0, 5.0)
    b = tm.d8_what_if(2.0, 160.0, 5.0)
    for j in ("J2", "J3", "J4", "J5"):
        assert b[j]["ratio"] < a[j]["ratio"]


@pytest.mark.slow
def test_transport_pose_clearance_with_tool() -> None:
    """D11 기준 (≥ 15 mm) 을 툴을 단 현재 운반 자세 T1 에서 확인."""
    from orchard_rover.transport_check import CANDIDATES, MIN_CLEAR
    r = tm.transport_with_tool(CANDIDATES["T1_fold_fwd"])
    assert r["tool_min"] >= MIN_CLEAR and r["ok"]


@pytest.mark.slow
def test_attach_keeps_arm_default() -> None:
    from orchard_rover.arm_assembly import build_arm
    names = [c.name for c in build_arm().children]
    asm = tm.build_arm_with_tool()
    assert [c.name for c in build_arm().children] == names
    assert [c.name for c in asm.children] == names + list(tm.build_tool())
