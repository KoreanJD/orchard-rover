"""C7 FEA (orchard_rover/fea_core.py, fea_cases.py).

FEA 실행은 FreeCAD 1.1 의 gmsh·ccx 가 있어야 하고 느리다 → slow 마커, 도구가 없으면 건너뜀.
하중 추출 (손계산과 같은 하중) 은 빠른 시험.
"""

import math

import pytest

from orchard_rover import fea_cases as fcs
from orchard_rover import fea_core as fc

needs_tools = pytest.mark.skipif(not fc.available(), reason="gmsh/ccx 없음 (FreeCAD 1.1)")


def test_real_params_match_calc_gate_case():
    p = fcs.real_params()
    assert p.drive_config == "6WD"
    import tomllib

    case = tomllib.loads(fcs.GATES.read_text(encoding="utf-8"))["cases"][fcs.REAL_CASE]
    assert p.robot_mass_kg == pytest.approx(case["robot_mass_kg"]) and p.arm_mass_kg == pytest.approx(case["arm_mass_kg"])
    assert p.total_mass_kg == pytest.approx(case["robot_mass_kg"] + case["arm_mass_kg"] + 3.0)


def test_loads_reproduce_hand_calc():
    """FEA 하중을 만든 식이 손계산 안전율을 그대로 재현해야 같은 하중을 건 것이다."""
    p = fcs.real_params()
    sf = p.safety_factors()
    ro = fcs.rocker_out_load(p)
    width = p.arm_w + (p.box_w if p.box_active else 0.0)          # M1 두 판 상자: 두 판 폭 합 (짝힘 뺀 하한)
    sigma = ro["f_lat"] * p.link_lengths()["rocker_front"] * (p.plate_t / 2) / (width * p.plate_t ** 3 / 12)
    assert p.yield_mpa / sigma == pytest.approx(sf["rocker_bending_outplane"], rel=1e-9)
    assert fcs.rocker_brake_load(p)["hand"] == pytest.approx(p.brake_strength()["rocker_bending_inplane"], rel=1e-9)
    d = fcs.diff_load(p)
    assert d["f"] == pytest.approx(p.diff_link_force()["f_link"])
    fl = fcs.flange_load()
    t = sum(pin["f"] / 1.0 * 34.0 * abs(math.sin(pin["theta"])) for pin in fl["pins"])
    from orchard_rover import cycloid_check as cc
    assert t == pytest.approx(fl["t_out"] * cc.K_LOAD, rel=1e-6)


@pytest.mark.slow
@needs_tools
def test_cantilever_second_order_matches_beam_theory():
    """2차 사면체는 보 이론 2 % 안, 1차 사면체는 10 % 넘게 뻣뻣함 (WBS 메시 주의)."""
    q = fc.cantilever_check(order=2)
    assert q["tip_ratio"] == pytest.approx(1.0, abs=0.02)
    assert q["sigma_ratio"] == pytest.approx(1.0, abs=0.03)
    lin = fc.cantilever_check(order=1)
    assert lin["tip_ratio"] < 0.9


@pytest.mark.slow
@needs_tools
@pytest.mark.parametrize("key", ["rocker_upright", "diff_bar", "diff_post", "wheel_shaft", "front_fork",
                                 "upper_plate_j2", "upper_plate_j3", "rocker_out", "rocker_brake", "rocker_rear",
                                 "pivot_clamp", "bogie_out", "bogie_brake", "diff_pin", "j2_flange"])
def test_part_fea_meets_c7(key):
    r = fcs.run_case(fcs.cases()[key])
    assert r["fea_sf"] >= fcs.C7_SF, r


@pytest.mark.slow
@needs_tools
@pytest.mark.parametrize("key", ["rocker_out", "rocker_brake", "rocker_upright", "rocker_rear", "pivot_clamp", "bogie_out",
                                 "bogie_brake", "diff_pin", "diff_bar", "diff_post", "wheel_shaft", "front_fork"])
def test_suspension_fea_at_limit_mass(key):
    """질량에 민감한 서스펜션 부품은 S11 한도 140 kg (구동체만 늘림) 에서도 C7 2.5 이상 (2026-11-08)."""
    r = fcs.run_case(fcs.cases(fcs.limit_params())[key])
    assert r["fea_sf"] >= fcs.C7_SF, r


def test_limit_params_total_mass():
    p = fcs.limit_params()
    assert p.total_mass_kg == pytest.approx(fcs.LIMIT_MASS_KG)
    assert p.arm_mass_kg == fcs.real_params().arm_mass_kg


def test_pivot_clamp_load_matches_hand_calc():
    """피벗 클램프 FEA 하중 = pivot_check 의 축 뿌리 최대 굽힘 (같은 하중 집합, 좌측 기준)."""
    p = fcs.limit_params()
    ld = fcs.pivot_clamp_load(p)
    assert math.hypot(ld["m"][0], ld["m"][2]) / 1000.0 == pytest.approx(p.pivot_check()["m_root_nm"], rel=1e-9)
    assert ld["kind"] == "turn"


def test_wheel_shaft_fea_shape_is_hollow():
    """휠축 FEA 형상은 손계산 (R6 중공 Ø10) 과 같은 중공 축."""
    p = fcs.real_params()
    shape = fcs._shaft_shape(p).val()
    y0, length = __import__("orchard_rover.rocker_bogie_cad", fromlist=["_"]).wheel_shaft_span(p, "M")
    solid = math.pi * (p.wheel_shaft_d / 2) ** 2 * length
    bore = math.pi * (p.wheel_shaft_bore / 2) ** 2 * length
    assert shape.Volume() < solid - 0.9 * bore


@pytest.mark.slow
@needs_tools
def test_mesh_convergence_rocker():
    """로커 판 면외 케이스: 판정 노드 둘레 국부 요소를 줄여도 마지막 두 값 차이 5 % 이내 (특이 아님)."""
    conv = fcs.convergence(sizes=(6.0, 3.0, 2.0))
    a, b = conv[-2]["fea_sf"], conv[-1]["fea_sf"]
    assert abs(a - b) / b < 0.05
