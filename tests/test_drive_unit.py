"""분리형 구동 유닛 계산 (WBS C3, C4, C9) — 요구값 재현, 능력 비, 브레이크 창, 축·베어링 크기, 프레임 간격."""

from __future__ import annotations

import dataclasses
import math

import pytest

from orchard_rover import drive_unit as du
from orchard_rover import traction_check as tc
from orchard_rover.rocker_bogie_params import (DRIVE_EFF_BACK, DRIVE_RATIO, MOTOR_BRAKE_MAX_NM, MOTOR_BRAKE_MIN_NM,
                                               SuspensionParams)

P = du.gate_params()
D = du.DriveUnitParams()
# 2026-11-07 결정 당시 기준 (구동체 85.52 가정값, 팔 34.69 kg·CG 223.3, 구동체 CG (0, 0)): 그때 근거 재현용
P_HIST = dataclasses.replace(P, robot_mass_kg=85.52, arm_mass_kg=34.69, arm_cg_reach=223.3, body_cg_x=0.0,
                             body_cg_y=0.0)


def test_gate_case_matches_toml_and_for_drive() -> None:
    """게이트 케이스 구동체 질량 = for_drive("6WD") (CAD 롤업 76.13 + 6 × 3.82, 2026-11-14 배터리 6.3·R15 로커 포켓), 팔은 질량 시트."""
    assert P.drive_config == "6WD"
    six = SuspensionParams.for_drive("6WD").robot_mass_kg
    assert six == pytest.approx(76.13 + 6 * 3.82)
    assert P.robot_mass_kg == pytest.approx(six)
    assert P.total_mass_kg == pytest.approx(six + P.arm_mass_kg + 3.0)
    assert P.arm_mass_kg == pytest.approx(31.70, abs=0.01)   # 2026-11-19 J4 멈춤링 (+0.043)


def test_unit_mass_after_reduction_package() -> None:
    """2026-11-08 경감 묶음 (K1, R4~R7): 4.92 → 3.82 kg. for_drive 가정도 3.82 (통합)."""
    assert D.mass_kg == pytest.approx(3.82, abs=0.01)
    assert D.mass_kg <= SuspensionParams.drive_unit_mass_kg + 0.005


def test_wheel_speed_at_1_m_s() -> None:
    assert du.wheel_rpm(1.0, P) == pytest.approx(76.39, abs=0.01)


def test_climb_requirement_hand_calc() -> None:
    # 15° 정속 등판: m g (sin15 + 0.08 cos15) × 가장 무거운 휠 비율
    row = du.requirements(P)["S6 15° 정속 등판 1 m/s"]
    m, x = du._transport(P)
    share = max(tc.wheel_shares(P, x, 15.0).values()) / 2.0
    th = math.radians(15.0)
    force = m * 9.81 * (math.sin(th) + 0.08 * math.cos(th)) * share
    assert row["torque_nm"] == pytest.approx(force * 0.125)
    assert 9.0 < row["torque_nm"] < 12.0          # 2026-11-08 구동체 CAD 롤업 103.97 kg: 11.3


def test_step_torque_is_between_100mm_and_full_push() -> None:
    t100 = du.step_front_torque_nm(P, tc.S7_STEP_MM)
    tmax = du.step_front_torque_nm(P)
    assert 0 < t100 < tmax
    assert tc.step_climb_mm(P) > tc.S7_STEP_MM


def test_summary_peak_and_continuous() -> None:
    s = du.requirement_summary(P)
    assert s["peak_nm"] == pytest.approx(du.step_front_torque_nm(P))
    assert s["cont_nm"] < s["peak_nm"]
    assert s["rpm"] == pytest.approx(du.wheel_rpm(du.SPEED_MAX_M_S, P))


def test_default_unit_meets_requirements() -> None:
    cap = du.capability_ratios(D, P)
    assert min(cap.values()) >= 1.0
    assert P.drive_capability() == pytest.approx(cap)


def test_brake_spec_window_constants() -> None:
    """구매 사양 0.56~0.62 (R14, 감속비 32) → 휠 하한 17.9 (효율 1), 상한 23.3 N·m (역구동 0.85). params 와 같은 값."""
    assert (MOTOR_BRAKE_MIN_NM, MOTOR_BRAKE_MAX_NM) == (0.56, 0.62)
    assert D.ratio == DRIVE_RATIO == 32.0 and D.eff_back == DRIVE_EFF_BACK
    assert D.brake_wheel_min_nm == pytest.approx(0.56 * 32)
    assert D.brake_wheel_max_nm == pytest.approx(0.62 * 32 / 0.85)
    assert P.brake_torque_nm == pytest.approx(D.brake_wheel_min_nm)
    assert P.brake_torque_max_nm == pytest.approx(D.brake_wheel_max_nm)


def test_brake_window_satisfied() -> None:
    """하한: 브레이크만 15° 정지 ≤ 1.0 m, S13 ≥ 1.0. 상한: 차동 경로 ≥ 2.5 (제동만 케이스 포함)."""
    b = du.brake_checks(D, P)
    assert b["stop_slope_m"] <= tc.S12_STOP_SLOPE_M
    assert b["s13_margin"] >= tc.S13_MARGIN
    assert b["diff_path_at_max"] >= du.SF_YIELD and b["diff_path_brake_only"] >= du.SF_YIELD
    w = du.brake_window_nm(P)
    assert w["lower_nm"] <= D.brake_wheel_min_nm and D.brake_wheel_max_nm <= w["upper_nm"]
    assert tc.stopping_distance_m(P, downhill_deg=15, brake_torque_nm=w["stop_lower_nm"],
                                  load_transfer=True) <= tc.S12_STOP_SLOPE_M + 1e-6
    q = dataclasses.replace(P, brake_torque_max_nm=w["upper_nm"] - 0.01)
    assert q.diff_strength()["diff_path"] >= du.SF_YIELD


def test_old_tolerance_band_would_fail_diff() -> None:
    """공칭 0.6 에 +30 % 편차 (휠 27.5 N·m) 를 두면 차동 경로가 2.5 아래 (사양 범위를 묶은 이유)."""
    wide = dataclasses.replace(D, motor_brake_max_nm=0.6 * 1.3)
    assert du.brake_checks(wide, P_HIST)["diff_path_at_max"] < du.SF_YIELD


def test_diff_raise_is_needed_at_upper_bound() -> None:
    """차동 바 782 → 770 으로 되돌리면 상한 23.3 N·m · 팔 34.69 kg 에서 차동 경로 미달 (2.49, 보강량 약 2.6 %)."""
    assert dataclasses.replace(P_HIST, z_diff_bar=770.0).diff_strength()["diff_path"] < du.SF_YIELD
    assert P.diff_strength()["diff_path"] >= 1.02 * du.SF_YIELD


def test_gearbox_emergency_ratio_formula_and_unselected() -> None:
    with pytest.raises(ValueError):
        du.gearbox_emergency_ratio(dataclasses.replace(D, gearbox_emergency_nm=None), P)
    assert du.gearbox_emergency_ratio(dataclasses.replace(D, gearbox_emergency_nm=80.0), P) == pytest.approx(
        80.0 / (3 * P.brake_torque_max_nm))


def test_selected_gearbox_passes_emergency_gate() -> None:
    """잠정 선정 PLE060-032 (R7): 비상 T2Stop 88 N·m / (3 × 23.3) ≈ 1.26."""
    assert D.gearbox_emergency_nm == pytest.approx(du.GEARBOX_EMERGENCY_NM) == pytest.approx(88.0)
    assert 3 * P.brake_torque_max_nm == pytest.approx(70.0, abs=0.1)        # 구매 요구 70 N·m
    r = du.gearbox_emergency_ratio(D, P)
    assert r == pytest.approx(88.0 / (3 * P.brake_torque_max_nm))
    assert r >= 1.0
    g = du.gearbox_checks(D, P)
    assert g["emergency"] == pytest.approx(r)
    assert g["emergency_floor"] >= 1.0
    # 흔한 중국산 PLF60 (비상 = 2 × 정격 33 N·m = 66 N·m) 는 미달이다
    assert du.gearbox_emergency_ratio(dataclasses.replace(D, gearbox_emergency_nm=66.0), P) < 1.0


def test_selected_gearbox_rating_covers_drive() -> None:
    """T2D 37 이 연속 요구, T2max 44 가 피크 요구를 넘는다. 모터 피크 1.91 × 32 = 61 N·m 은 T2max 를 넘으므로
    전류 제한 (44 / 32 = 1.375 N·m) 이 꼭 필요하고, 제한 뒤 감속기 출력은 T2max 이하다."""
    g = du.gearbox_checks(D, P)
    assert g["nominal_vs_cont"] > 2.0
    assert g["max_vs_peak_req"] > 1.0
    assert g["max_vs_limited_peak"] >= 1.0 - 1e-9
    assert g["max_vs_unlimited_peak"] < 1.0
    assert D.wheel_peak_nm == pytest.approx(44.0 * 0.9)


def test_limit_mass_140_passes_drive_and_brake_gates() -> None:
    """S11 한도 140 kg (2026-11-08): C3·C4·C9·S12·S13 이 질량 한도에서도 통과 (R7 감속비 32, R14 브레이크 0.56~0.62)."""
    r = du.limit_mass_checks(D)
    assert r["mass_kg"] == pytest.approx(140.0)
    assert min(r["c3_cont"], r["c3_peak"], r["c3_speed"]) >= 1.0
    assert r["c4_shaft"] >= du.SF_YIELD and r["c4_key"] >= du.SF_YIELD and r["c4_bearing"] >= du.SF_YIELD
    assert r["c4_fatigue"] >= du.SF_FATIGUE and r["c4_l10_h"] >= du.L10_TARGET_H
    assert r["c9_stop_m"] <= tc.S12_STOP_SLOPE_M and r["c9_structure"] >= du.SF_YIELD and r["c9_gearbox"] >= 1.0
    assert r["s13"] >= tc.S13_MARGIN and r["gear_max_vs_peak_req"] >= 1.0
    w = du.brake_window_nm(du.limit_params())
    assert w["lower_nm"] <= D.brake_wheel_min_nm and D.brake_wheel_max_nm <= w["upper_nm"]
    # 이전 사양 하한 (0.54 × 32 = 17.3): R14 결정 때 (구동체 CG 0 가정) 140 kg 에서 1.0 m 를 넘었다. 구동체 CG −18
    # (2026-11-08) 반영 뒤에는 0.99 m 로 경계 → 하한 0.56 이 여유를 준다
    old = dataclasses.replace(D, motor_brake_min_nm=0.54)
    d_old = du.brake_checks(old, du.limit_params())["stop_slope_m"]
    assert r["c9_stop_m"] < d_old and d_old > 0.97 * tc.S12_STOP_SLOPE_M


def test_hollow_shaft_reduces_yield_slightly() -> None:
    """R6 중공 Ø10: 키홈 단면 Z × (1 − (10/21)⁴) = 0.949."""
    solid = dataclasses.replace(P, wheel_shaft_bore=0.0).wheel_shaft_check()["wheel_shaft"]
    assert du.shaft_check(D, P)["wheel_shaft"] == pytest.approx(solid * (1 - (10 / 21) ** 4), rel=1e-3)


def test_gate_expr_matches_function() -> None:
    """gates.toml 의 C9-gearbox-emergency 식이 이 함수를 같은 케이스 p 로 부른다."""
    import tomllib
    gates = {g["id"]: g for g in tomllib.loads(du.GATES_TOML.read_text(encoding="utf-8"))["gate"]}
    expr = gates["C9-gearbox-emergency"]["expr"]
    assert "gearbox_emergency_ratio" in expr
    value = float(eval(expr, {"math": math}, {"p": P}))  # noqa: S307 - 저장소 안의 고정 식
    assert value == pytest.approx(du.gearbox_emergency_ratio(D, P))


def test_shaft_25_passes_and_20_fails_yield() -> None:
    sc = du.shaft_check(D, P)
    assert sc["wheel_shaft"] >= du.SF_YIELD and sc["wheel_shaft_fatigue"] >= du.SF_FATIGUE
    small = dataclasses.replace(P, wheel_shaft_d=20.0, wheel_key_t1=3.5, wheel_key_b=6.0, wheel_key_t2=2.8)
    assert small.wheel_shaft_check()["yield_bogie"] < du.SF_YIELD


def test_bearing_key_and_ring_bolts() -> None:
    sc = du.shaft_check(D, P)
    assert sc["wheel_bearing"] >= du.SF_YIELD
    assert sc["wheel_bearing_l10_h"] >= du.L10_TARGET_H
    assert sc["key"] >= du.SF_YIELD and sc["drive_ring_bolt"] >= du.SF_YIELD
    sf = P.safety_factors()
    for k in ("wheel_shaft", "wheel_shaft_fatigue", "wheel_bearing", "wheel_key", "drive_ring_bolt"):
        assert sf[k] == pytest.approx(sc[k])


def test_design_torque_uses_brake_upper_bound() -> None:
    t = du.shaft_design_torque_nm(D, P)
    assert t == pytest.approx(du.shaft_check(D, P)["t_design_nm"])
    assert t >= P.dynamic_factor * P.brake_torque_max_nm


def test_cantilever_tilt_includes_lateral() -> None:
    cl = du.cantilever_output_load(D, P)
    assert cl["tilt_nm"] > cl["radial_n"] * cl["overhang_mm"] / 1000.0


def test_envelope_passes_with_stops_and_fails_without() -> None:
    """스윙 멈춤 범위 (로커 ±14°, 보기 ±15°, 후방 범프) 에서 ≥ 10 mm. 멈춤 없이 ±15°/±15° 이면 후방이 레일에 닿는다."""
    env = du.envelope_clearance(P)
    assert env["min_mm"] >= 10.0
    assert P.drive_envelope_mm() == pytest.approx(env["min_mm"])
    free = du.envelope_clearance(P, 15.0, 15.0, 15.0, bump=False)
    assert free["R_mm"] < 0 and free["F_mm"] < 10.0
    assert du.envelope_clearance(P, bump=False)["R_mm"] < 0          # 범프 멈춤이 꼭 필요
    assert 14.0 <= du.max_rocker_deg_for_clearance(10.0, P) < 15.0


def test_bump_engages_above_s7_step() -> None:
    """범프 멈춤은 후방 휠이 차체 대비 S7 턱 100 mm 보다 많이 올라야 닿는다."""
    assert du.rear_rise_at_bump_mm(P) > tc.S7_STEP_MM


def test_rocker_stop_pin_touches_block_at_stop_angle() -> None:
    """앞 핀을 로커 멈춤 각만큼 돌리면 핀 윗면이 스토퍼 블록 아랫면 (P 아래 9) 에 닿는다."""
    (fx, fz), (bx, bz) = P.rocker_stop_pin_points()
    px, pz = P.side_points()["P"]
    c = du._rot2(__import__("numpy").array([(fx, fz)]), P.rocker_stop_deg, (px, pz))[0]
    assert c[1] + P.swing_pin_d / 2 == pytest.approx(pz + P.stop_z_low)
    assert bx == pytest.approx(2 * px - fx) and bz == pytest.approx(fz)


def test_report_runs() -> None:
    assert "휠축" in du.report(D, P)


def test_envelope_model_matches_cad() -> None:
    """해석 간격 (경계 점 부호 거리, 레일은 상자) 이 CAD 유닛 ↔ HFS5-4040 프로파일 거리와 1 mm 안에서 같다."""
    pytest.importorskip("cadquery")
    frame = [o for o in du.frame_obstacles(P) if o[1] in ("rail_low", "cross_low_F", "cross_low_B")]
    for key, th, be in (("F", 14.0, 0.0), ("R", -12.0, -5.0), ("M", 10.0, 15.0)):
        ana = du._unit_clearance(P, key, th, be, frame, [])[0]
        cad = du.unit_clearance_cad(P, key, th, be)
        assert cad == pytest.approx(ana, abs=1.0), (key, th, be)
