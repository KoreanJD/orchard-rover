"""주행 성능 계산 (WBS C2, C9) — QA 문서 손계산 재현, 경계값, 판정 기준 대조."""

from __future__ import annotations

import math
import re
import tomllib
from pathlib import Path

import pytest

from orchard_rover import arm_check as arm
from orchard_rover import traction_check as tc
from orchard_rover.rocker_bogie_params import SuspensionParams

ROOT = Path(__file__).resolve().parents[1]
P78 = SuspensionParams()                        # 60 + 15 + 3 = 78 kg
P94 = SuspensionParams(drive_config="6WD", robot_mass_kg=76.0)      # 76 + 15 + 3 = 94 kg


# --- design-targets-qa.md 1절 표 ---
@pytest.mark.parametrize("p,n,deg", [(P78, 2, 6.8), (P78, 4, 15.5), (P94, 6, 27.5)])
def test_climb_matches_qa_table(p, n, deg) -> None:
    assert tc.climb_angle_deg(p, n_driven=n) == pytest.approx(deg, abs=0.06)


@pytest.mark.parametrize("n,mm", [(2, 18), (4, 80)])
def test_step_matches_qa_table(n, mm) -> None:
    assert round(tc.step_climb_mm(P78, n_driven=n)) == mm


def test_6wd_step_is_upper_bound_at_wheel_radius() -> None:
    d = tc.step_climb_detail(P94, n_driven=6)
    assert d["capped"] == 1.0
    assert d["height_mm"] == pytest.approx(P94.derived["wheel_r"])
    assert d["height_mm"] >= tc.S7_STEP_MM


def test_2wd_cannot_stop_on_15deg_downhill() -> None:
    assert math.isinf(tc.stopping_distance_m(P78, n_driven=2, downhill_deg=15))
    assert math.isinf(tc.stopping_distance_m(P78, n_driven=2, downhill_deg=15, load_share=0.44))


def test_6wd_stop_matches_qa_table() -> None:
    assert tc.stopping_distance_m(P94, n_driven=6, downhill_deg=15) == pytest.approx(0.60, abs=0.005)


def test_4wd_stop_283_needs_the_rounded_load_share() -> None:
    """QA 표의 2.83 m는 하중 비율을 0.72로 반올림한 값이다. 실제 비율 0.718이면 2.94 m."""
    assert tc.stopping_distance_m(P78, n_driven=4, downhill_deg=15, load_share=0.72) == pytest.approx(2.83, abs=0.005)
    assert tc.stopping_distance_m(P78, n_driven=4, downhill_deg=15) == pytest.approx(2.94, abs=0.005)


def test_2wd_turn_182_is_the_undriven_scrub_rule() -> None:
    """QA S9의 1.82는 구동 휠 끌림을 뺀 값. 전부 넣으면 0.71."""
    assert tc.turn_margin(P78, n_driven=2, count_driven_scrub=False) == pytest.approx(1.82, abs=0.005)
    assert tc.turn_margin(P78, n_driven=2) == pytest.approx(0.714, abs=0.001)


def test_section4_driving_demand() -> None:
    """QA 4절: 15° 등판에 휠당 약 52 N, 6.5 N·m (94 kg, 6WD, c 0.08)."""
    th = math.radians(15)
    force = 94 * tc.G * (math.sin(th) + 0.08 * math.cos(th)) / 6
    assert force == pytest.approx(52, abs=0.5)
    assert force * 0.125 == pytest.approx(6.5, abs=0.1)


# --- 현재 설계에서 나오는 값 ---
def test_6wd_turn_and_flat_stop() -> None:
    assert tc.turn_margin(P94, n_driven=6) == pytest.approx(1.658, abs=0.001)
    assert tc.stopping_distance_m(P94, n_driven=6) == pytest.approx(0.327, abs=0.001)


def test_6wd_step_both_front_wheels_is_below_target() -> None:
    """차폭 전체 턱에 앞바퀴 둘이 동시에 닿으면 6WD도 100 mm에 못 미친다. 첫 진입 단일 휠 값과 구분할 것."""
    d = tc.step_climb_detail(P94, n_driven=6, both_front=True)
    assert d["capped"] == 0.0
    assert d["height_mm"] == pytest.approx(83.9, abs=0.1)
    assert d["height_mm"] < tc.S7_STEP_MM


def test_4wd_fails_turn_for_any_cg() -> None:
    """앞·뒤 구동이면 하중이 약분되어 여유비는 y_w / 450 뿐이다."""
    for x in (-40.0, 0.0, 69.0, 180.0):
        assert tc.turn_margin(P78, n_driven=4, cg_x=x) == pytest.approx(529.0 / 450.0)


def test_reaction_time_budget() -> None:
    """S19의 0.5초를 제동까지 다 쓰면 평지 S12를 넘는다."""
    assert tc.max_reaction_s(tc.S12_STOP_FLAT_M, P94, n_driven=6) == pytest.approx(0.373, abs=0.001)
    assert tc.max_reaction_s(tc.S12_STOP_SLOPE_M, P94, n_driven=6, downhill_deg=15) == pytest.approx(0.600, abs=0.001)
    assert tc.stopping_distance_m(P94, n_driven=6, reaction_s=0.5) > tc.S12_STOP_FLAT_M
    assert math.isinf(tc.max_reaction_s(1.0, P78, n_driven=2, downhill_deg=15)) is True


def test_load_transfer_only_helps_front_driven_downhill() -> None:
    assert tc.stopping_distance_m(P78, n_driven=4, downhill_deg=15, load_transfer=True) == pytest.approx(0.989, abs=0.001)
    assert tc.stopping_distance_m(P94, n_driven=6, downhill_deg=15, load_transfer=True) == pytest.approx(
        tc.stopping_distance_m(P94, n_driven=6, downhill_deg=15))


def test_required_torques_94kg() -> None:
    assert tc.holding_torque_nm(P94, n_braked=6) == pytest.approx(4.97, abs=0.01)
    assert tc.holding_torque_nm(P94, n_braked=4) == pytest.approx(7.46, abs=0.01)
    assert tc.holding_torque_nm(P94, n_braked=2) == pytest.approx(14.92, abs=0.01)
    assert tc.service_brake_torque_nm(P94, n_braked=6) == pytest.approx(3.26, abs=0.01)
    assert tc.service_brake_torque_nm(P94, n_braked=6, limit_m=1.0, downhill_deg=15) == pytest.approx(6.20, abs=0.01)


def test_service_torque_gives_target_distance() -> None:
    t = tc.service_brake_torque_nm(P94, n_braked=6, limit_m=1.0, downhill_deg=15)
    assert tc.stopping_distance_m(P94, n_driven=6, downhill_deg=15, brake_torque_nm=t) == pytest.approx(1.0)
    assert tc.stopping_distance_m(P94, n_driven=6, downhill_deg=15, brake_torque_nm=0.99 * t) > 1.0


def test_fixed_torque_brake_downhill_with_load_transfer() -> None:
    """토크가 고정인 브레이크는 하중이 앞으로 쏠리면 뒤쪽 휠이 먼저 미끄러져 고른 분담값으로는 모자란다."""
    even = tc.service_brake_torque_nm(P94, n_braked=6, limit_m=1.0, downhill_deg=15)
    kw = dict(n_driven=6, downhill_deg=15, load_transfer=True)
    assert tc.stopping_distance_m(P94, brake_torque_nm=even, **kw) > 1.0
    assert tc.stopping_distance_m(P94, brake_torque_nm=11.0, **kw) <= 1.0
    assert tc.stopping_distance_m(P94, brake_torque_nm=10.5, **kw) > 1.0
    assert tc.stopping_distance_m(P94, brake_torque_nm=100.0, **kw) == pytest.approx(0.60, abs=0.005)


def test_parking_required_torque_includes_slipping_wheels() -> None:
    """앞이 내리막이면 중간·뒷바퀴가 먼저 미끄러져 앞바퀴가 고른 분담값보다 더 받아야 한다."""
    down = tc.parking_torque_required_nm(P94, n_braked=6, nose="down")
    up = tc.parking_torque_required_nm(P94, n_braked=6, nose="up")
    even = tc.holding_torque_nm(P94, n_braked=6)
    assert down > up > even
    assert tc.parking_torque_required_nm(P94, n_braked=6) == pytest.approx(down)
    assert tc.parking_margin(P94, n_braked=6, brake_torque_nm=down) == pytest.approx(1.0, abs=1e-6)


def test_parking_with_too_few_brakes_cannot_hold_at_mu04() -> None:
    assert math.isinf(tc.parking_torque_required_nm(P94, n_braked=4))
    assert math.isinf(tc.parking_torque_required_nm(P94, n_braked=2))
    assert tc.parking_torque_required_nm(P94, n_braked=4, mu=0.6) < math.inf


def test_no_parking_brake_means_zero_margin() -> None:
    """토크 0 (전원 없이 체결되는 브레이크 없음) 이면 S13은 미달로 나와야 한다."""
    assert tc.parking_margin(P94, n_braked=6, brake_torque_nm=0.0) == 0.0
    assert tc.parking_margin(P78, brake_torque_nm=0.0) == 0.0


def test_parking_brake_is_window_lower_bound() -> None:
    """2026-11-08 (R7·R14): 모터축 브레이크 최소 0.56 N·m × 32 = 휠 17.9 N·m (하한, 정지·주차용). 구조 하중은 상한
    0.62 × 32 / 0.85 = 23.3 (이전 0.66 × 30 / 0.85 와 거의 같음)."""
    assert tc.PARKING_BRAKE_TORQUE_NM == pytest.approx(0.56 * 32)
    assert tc.PARKING_BRAKE_TORQUE_NM == SuspensionParams().brake_torque_nm
    assert SuspensionParams().brake_torque_max_nm == pytest.approx(0.62 * 32 / 0.85)
    assert tc.SIX_WD_ROBOT_MASS_KG == pytest.approx(SuspensionParams.for_drive("6WD").robot_mass_kg)
    # parking_margin 기본 토크는 p 의 하한
    p = SuspensionParams(brake_torque_nm=10.0)
    assert tc.parking_margin(p) == pytest.approx(tc.parking_margin(p, brake_torque_nm=10.0))


def test_design_basis_parking_and_brake_only_stop() -> None:
    """설계 기준 120.52 kg (구동체 85.52): 하한 17.9 N·m (2026-11-08, 이전 16.2 에서 1.29) 주차 여유 1.38,
    브레이크만으로 15° 내리막 정지 ≤ 1.0 m."""
    pb = SuspensionParams.for_drive("6WD", robot_mass_kg=85.52, arm_mass_kg=32.0, arm_cg_reach=224.0)  # 옛 기준 고정
    assert tc.parking_margin(pb) == pytest.approx(1.38, abs=0.01)
    d = tc.stopping_distance_m(pb, downhill_deg=15, brake_torque_nm=tc.PARKING_BRAKE_TORQUE_NM, load_transfer=True)
    assert d == pytest.approx(pb.brake_only_stop_m()) and d < 1.0
    assert tc.stopping_distance_m(pb, downhill_deg=15, brake_torque_nm=15.0, load_transfer=True) > 1.0


# --- 경계값 ---
def test_climb_zero_friction_and_exact_rolling_limit() -> None:
    assert tc.climb_angle_deg(P94, n_driven=6, mu=0.0, crr=0.0) == pytest.approx(0.0)
    assert tc.climb_angle_deg(P94, n_driven=6, mu=0.08, crr=0.08) == pytest.approx(0.0, abs=1e-6)
    assert tc.climb_angle_deg(P94, n_driven=6, mu=0.05, crr=0.08) == 0.0


def test_climb_at_target_boundary() -> None:
    """정확히 15°를 오르는 μ에서 15°가 나온다 (6WD: tan 15° = μ − c)."""
    mu = math.tan(math.radians(tc.S6_CLIMB_DEG)) + 0.08
    assert tc.climb_angle_deg(P94, n_driven=6, mu=mu, crr=0.08) == pytest.approx(tc.S6_CLIMB_DEG, abs=1e-6)


def test_climb_rises_with_driven_wheels_and_mu() -> None:
    a = [tc.climb_angle_deg(P78, n_driven=n) for n in (2, 4, 6)]
    assert a == sorted(a) and a[0] < a[2]
    assert tc.climb_angle_deg(P78, n_driven=6, mu=0.4) < tc.climb_angle_deg(P78, n_driven=6, mu=0.6)


def test_step_limits() -> None:
    assert tc.step_climb_mm(P78, n_driven=2, mu=0.0) == pytest.approx(0.0)
    # 미는 휠이 없을 때 φ = atan μ: 질량과 무관
    assert tc.step_climb_mm(P94, n_driven=2) == pytest.approx(tc.step_climb_mm(P78, n_driven=2))
    assert tc.step_climb_mm(P78, n_driven=2, both_front=True) == pytest.approx(tc.step_climb_mm(P78, n_driven=2))
    assert tc.step_climb_mm(P94, n_driven=6, mu=5.0) == pytest.approx(P94.derived["wheel_r"])


def test_stop_limits() -> None:
    assert tc.stopping_distance_m(P94, n_driven=6, speed_m_s=0.0) == 0.0
    assert tc.stopping_distance_m(P94, n_driven=6, mu=0.0) == math.inf
    # 15°에서 a = 0이 되는 μ = tan 15° (6WD)
    edge = math.tan(math.radians(15))
    assert math.isinf(tc.stopping_distance_m(P94, n_driven=6, mu=edge * 0.999, downhill_deg=15))
    assert tc.stopping_distance_m(P94, n_driven=6, mu=edge * 1.01, downhill_deg=15) > 10
    assert tc.stopping_distance_m(P94, n_driven=6, reaction_s=0.0) == pytest.approx(1 / (2 * 0.4 * tc.G))
    assert tc.stopping_distance_m(P94, n_driven=6, downhill_deg=15, brake_torque_nm=0.0) == math.inf


def test_stop_rolling_resistance_is_optional_and_shortens() -> None:
    assert tc.stopping_distance_m(P94, n_driven=6, downhill_deg=15, crr=0.10) == pytest.approx(0.427, abs=0.001)


def test_parking_grip_boundary() -> None:
    """6WD는 μ = tanθ에서 여유비가 정확히 1이다."""
    edge = math.tan(math.radians(15))
    assert tc.parking_grip_margin(P94, n_braked=6, mu=edge) == pytest.approx(1.0)
    assert tc.parking_grip_margin(P94, n_braked=6) == pytest.approx(1.493, abs=0.001)
    assert tc.parking_margin(P94, n_braked=6, mu=edge, brake_torque_nm=1000.0) == pytest.approx(1.0)
    assert tc.parking_margin(P94, n_braked=6, mu=edge * 0.999, brake_torque_nm=1000.0) < 1.0
    assert tc.parking_margin(P94, n_braked=6, brake_torque_nm=1000.0) == pytest.approx(1.493, abs=0.001)
    assert math.isinf(tc.parking_grip_margin(P94, n_braked=6, slope_deg=0.0))


def test_front_wheel_lift_is_clipped() -> None:
    s = tc.wheel_shares(P94, 57.4, nose_up_deg=40.0)
    assert s["front"] == 0.0
    assert s["mid"] + s["rear"] == pytest.approx(1.0)
    s = tc.wheel_shares(P94, 57.4, nose_up_deg=-60.0)
    assert s == pytest.approx({"front": 1.0, "mid": 0.0, "rear": 0.0})


def test_shares_match_wheel_loads() -> None:
    m, x, _ = P78.load_cases()["transport"]
    wl = P78.wheel_loads(m, x, 0.0)["left"]
    s = tc.wheel_shares(P78, x)
    for k in ("front", "mid", "rear"):
        assert s[k] == pytest.approx(wl[k] / wl["per_side"])


@pytest.mark.parametrize("fn", [tc.climb_angle_deg, tc.step_climb_mm, tc.turn_margin, tc.stopping_distance_m])
def test_invalid_inputs(fn) -> None:
    with pytest.raises(ValueError):
        fn(P78, n_driven=3)
    with pytest.raises(ValueError):
        fn(P78, n_driven=2, mass_kg=0.0)


def test_invalid_mu_and_missing_rolling_assumption() -> None:
    with pytest.raises(ValueError):
        tc.climb_angle_deg(P78, n_driven=2, mu=0.5)      # 0.5의 구름 저항 가정 없음
    with pytest.raises(ValueError):
        tc.climb_angle_deg(P78, n_driven=2, mu=-0.1, crr=0.0)
    with pytest.raises(ValueError):
        tc.stopping_distance_m(P78, n_driven=2, reaction_s=-1.0)
    with pytest.raises(ValueError):
        tc.parking_margin(P78, brake_torque_nm=-1.0)


def test_mass_overrides_default_from_params() -> None:
    assert tc.step_climb_detail(mass_kg=94.0, n_driven=6)["front_n"] == pytest.approx(
        tc.step_climb_detail(P94, n_driven=6)["front_n"])


def test_gate_case_selects_drive() -> None:
    assert tc.gate_n_driven(P78) == 2
    assert tc.gate_n_driven(P94) == 6
    assert tc.climb_angle_deg(P78) == tc.climb_angle_deg(P78, n_driven=2)


# --- 판정 기준이 문서와 같은지 ---
def _target(sid: str) -> str:
    text = (ROOT / "docs" / "design-targets-qa.md").read_text(encoding="utf-8")
    row = re.search(rf"^\| {sid} \|[^|]*\|([^|]*)\|", text, re.M)
    assert row, sid
    return row.group(1)


def _numbers(s: str) -> list[float]:
    return [float(x) for x in re.findall(r"\d+(?:\.\d+)?", s)]


def test_limits_match_qa_doc() -> None:
    assert _target("S6").strip().startswith(f"{tc.S6_CLIMB_DEG:g}°")
    assert f"μ {tc.MU_CLIMB}" in _target("S6")
    assert _target("S7").strip().startswith(f"{tc.S7_STEP_MM:g} mm")
    assert f"여유비 {tc.S9_TURN_MARGIN}" in _target("S9")
    s12 = _target("S12")
    assert _numbers(s12)[:4] == [tc.S12_SPEED_M_S, tc.S12_STOP_FLAT_M, tc.S12_SLOPE_DEG, tc.S12_STOP_SLOPE_M]
    assert f"μ {tc.MU_BRAKE}" in s12
    assert _target("S13").strip().startswith(f"{tc.S13_SLOPE_DEG:g}°")


GATES = {
    "S6-climb": ("climb_angle_deg(p)", tc.S6_CLIMB_DEG),
    "S7-step": ("step_climb_mm(p)", tc.S7_STEP_MM),
    "S9-turn": ("turn_margin(p)", tc.S9_TURN_MARGIN),
    "S12-stop-flat": ("stopping_distance_m(p)", tc.S12_STOP_FLAT_M),
    "S12-stop-slope": ("stopping_distance_m(p, downhill_deg=15)", tc.S12_STOP_SLOPE_M),
    "S13-parking": ("parking_margin(p)", tc.S13_MARGIN),
}
PREFIX = "__import__('orchard_rover.traction_check', fromlist=['_'])."


def _eval_gate(call: str, p: SuspensionParams) -> float:
    """calc_gate.evaluate와 같은 이름 공간으로 식을 평가한다."""
    return float(eval(PREFIX + call, {"math": math}, {"p": p, "sf": p.safety_factors(), "arm": arm}))


@pytest.mark.parametrize("gid", GATES)
def test_gate_limit_matches_gates_toml(gid) -> None:
    cfg = tomllib.loads((ROOT / ".claude/skills/orchard-calc-gate/assets/gates.toml").read_text(encoding="utf-8"))
    gate = next(g for g in cfg["gate"] if g["id"] == gid)
    assert gate["limit"] == GATES[gid][1]


@pytest.mark.parametrize("gid,default,case94", [
    ("S6-climb", 6.75, 27.47),
    ("S7-step", 17.8, 125.0),
    ("S9-turn", 0.714, 1.658),
    ("S12-stop-flat", 0.492, 0.327),
    ("S12-stop-slope", math.inf, 0.600),
    ("S13-parking", 0.295, 1.493),       # 2WD 78 kg 는 브레이크 2개 기준, 6WD 94 kg 는 6개
])
def test_gate_expressions_evaluate(gid, default, case94) -> None:
    call = GATES[gid][0]
    assert _eval_gate(call, P78) == pytest.approx(default, abs=0.02)
    assert _eval_gate(call, P94) == pytest.approx(case94, abs=0.02)
