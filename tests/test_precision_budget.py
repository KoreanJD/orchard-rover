"""D12: 위치 정밀도 예산 (precision_budget.py) — 백래시 + 처짐 합을 S15 와 비교."""

from __future__ import annotations

import math

import numpy as np
import pytest

from orchard_rover import precision_budget as pb
from orchard_rover.arm_check import JOINT_DRIVES, tip_deflection
from orchard_rover.motion_check import TOOL_LEN


def test_inputs_follow_shared_sources():
    assert pb.TOOL_TIP_MM == TOOL_LEN                  # 가위 툴 끝 (motion_check, tool_module)
    assert pb.S15_MM == 5.0
    b = pb.backlash_arcmin()
    for j in ("J4", "J5", "J6"):
        assert b[j] == pytest.approx(JOINT_DRIVES[j].backlash_deg * 60)
    # 사이클로이드는 미확인 (0) 이라 D7 검수 상한 (4') 을 쓰고, J2 는 유성 전단 몫을 더한다
    assert b["J1"] == b["J3"] == pb.D7_BACKLASH_ARCMIN
    assert b["J2"] == pytest.approx(pb.D7_BACKLASH_ARCMIN + pb.J2_PRESTAGE_ARCMIN / 50)
    assert pb.backlash_arcmin("design")["J1"] == pb.CYCLOID_DESIGN_ARCMIN


def test_levers_at_full_extension():
    lev = pb.tip_levers_mm(np.zeros(6))
    reach = 500 + 422 + 128 + pb.TOOL_TIP_MM
    assert lev["J1"] == pytest.approx(reach, abs=1e-6)
    assert lev["J2"] == pytest.approx(reach, abs=1e-6)
    assert lev["J3"] == pytest.approx(reach - 500, abs=1e-6)
    assert lev["J5"] == pytest.approx(128 + pb.TOOL_TIP_MM, abs=1e-6)
    assert lev["J4"] == pytest.approx(0, abs=1e-6) and lev["J6"] == pytest.approx(0, abs=1e-6)
    # J5 를 90° 굽히면 J4 롤이 툴 끝을 손목 길이만큼 돌린다
    assert pb.tip_levers_mm([0, 0, 0, 0, 90, 0])["J4"] == pytest.approx(128 + pb.TOOL_TIP_MM, abs=1e-6)


def test_deflection_extends_arm_check_to_tool_tip():
    d = pb.link_deflection_mm()
    assert d["arm_check_tip_total_mm"] == pytest.approx(tip_deflection()["tip_total"])
    assert d["links_mm"] > d["arm_check_tip_total_mm"]          # 툴 337 mm 가 레버를 늘림
    assert pb.link_deflection_mm(150.0)["links_mm"] < d["links_mm"]
    assert d["total_mm"] == pytest.approx(d["links_mm"] + d["j1_bracket_mm"])


def test_backlash_term_is_half_band():
    q = np.zeros(6)
    r = pb.budget(q, backlash={"J2": 10.0})
    assert r["terms"]["backlash_J2"] == pytest.approx(pb.tip_levers_mm(q)["J2"] * math.radians(10 / 60) / 2)
    assert r["linear_mm"] == pytest.approx(sum(r["terms"].values()))
    assert r["rss_mm"] <= r["linear_mm"]


def test_preload_removes_gravity_joints_only():
    q = np.zeros(6)
    r = pb.budget(q, preload=pb.GRAVITY_PRELOADED)
    for j in pb.JOINTS:
        assert (r["terms"][f"backlash_{j}"] == 0.0) == (j in pb.GRAVITY_PRELOADED or j in ("J4", "J6"))


def test_previous_spec_fails_s15_on_record():
    """이전 사양 (J1~J3 D7 상한 10', J4·J5 1°) 은 최악 선형 합으로 S15 미달 (2026-11-09 기록, 약 13.5 mm)."""
    r = pb.s15_check(backlash=pb.PREVIOUS_SPEC_ARCMIN)
    assert not r["ok"] and r["linear_mm"] > 2 * pb.S15_MM
    assert r["terms"]["backlash_J5"] > 4.0               # J5 1° 가 혼자 4 mm 를 넘게 먹는다


def test_current_spec_meets_s15():
    """2026-11-18 사용자 결정: 배분을 구매·검수 사양으로 넣음. 코드 기본값 (arm_check + D7 4') 이 곧 배분과 같다."""
    r = pb.s15_check()
    assert r["ok"] and r["linear_mm"] <= 0.95 * pb.S15_MM
    assert pb.backlash_arcmin() == pytest.approx(pb.SPEC_ALLOCATION_ARCMIN)
    assert pb.D7_BACKLASH_ARCMIN < pb.PREVIOUS_D7_ARCMIN
    # 배분 경계: 같은 조건에서 J4·J5 허용값은 배분값보다 크고, 이전 D7 상한 10' 의 J1~J3 로는 S15 를 못 맞춘다
    fixed = {k: v for k, v in pb.SPEC_ALLOCATION_ARCMIN.items() if k not in ("J4", "J5")}
    assert pb.max_uniform_backlash_arcmin(("J4", "J5"), fixed=fixed) > pb.SPEC_ALLOCATION_ARCMIN["J4"]
    assert pb.max_uniform_backlash_arcmin(("J1", "J2", "J3"), fixed={"J4": 10.0, "J5": 10.0}) < pb.PREVIOUS_D7_ARCMIN


def test_same_direction_repeatability_is_small():
    r = pb.s15_check(with_backlash=False, with_deflection=False)
    assert r["linear_mm"] < 1.0


def test_homing_offset_effect():
    h = pb.homing_offset_mm(0.2)
    assert h["J1"] == pytest.approx(pb.tip_levers_mm(np.zeros(6))["J1"] * math.radians(0.2))
