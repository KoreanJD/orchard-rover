"""사이클로이드 감속기 강도·수명 판정 (D5) 테스트."""

from __future__ import annotations

import math

import pytest

from orchard_rover import cycloid_check as cc
from orchard_rover.shoulder_joint import BRG_6002, J1_SPEED_DEG_S, ShoulderParams, elbow_params, j1_params

JOINTS = {"J1": j1_params, "J2": ShoulderParams, "J3": elbow_params}


@pytest.fixture(params=["J1", "J2", "J3"])
def p(request) -> ShoulderParams:
    return JOINTS[request.param]()


def _speed(p: ShoulderParams) -> float:
    """관절별 수명 계산 속도 (cycloid_check.joint_params 와 같음)."""
    return {q.name: v for q, v in cc.joint_params().values()}[p.name]


def test_hertz_matches_hand_value() -> None:
    """강-강 Ø10 대 평면 F=1000 N, L=10: p0 = √(100·113187/(π·5)) ≈ 848 MPa (Johnson 식 손계산)."""
    m = cc.Material("강", 206000.0, 0.3, 1000.0, 1000.0, "시험", "시험")
    es = cc.e_star(m, m)
    assert es == pytest.approx(113187, rel=1e-3)
    assert cc.hertz_line_p0(1000.0, 10.0, 5.0, es) == pytest.approx(848.9, abs=1.0)


def test_l10_formula() -> None:
    """ISO 281: C/P=2 → 8×10⁶ rev, 100 rpm 이면 1,333 h."""
    assert cc.l10_hours(2000.0, 1000.0, 100.0) == pytest.approx(8e6 / 6000.0)


def test_rated_values_from_spec() -> None:
    """정격 토크·속도가 사양서 액추에이터 표와 같음: J2 112.8 N·m (1.2 × 5 × 0.94 × 0.5 × 50 × 0.8), J3 54 N·m,
    30°/s (캠 입력 250, 225 rpm). J2 정격 = D8 용량 (arm_check), 첨두 = 정격 × 2."""
    from orchard_rover.arm_check import JOINT_DRIVES

    p2 = ShoulderParams()
    assert cc.rated_torque_nm(p2) == pytest.approx(112.8)
    assert cc.rated_torque_nm(p2) == pytest.approx(JOINT_DRIVES["J2"].capacity())     # J2 는 주 버스 36 V 직결, D8 용량 112.8 = 정격
    assert cc.peak_torque_nm(p2) == pytest.approx(2 * cc.rated_torque_nm(p2))
    assert cc.rated_torque_nm(elbow_params()) == pytest.approx(54.0)
    assert cc.input_rpm(p2) == pytest.approx(250.0)
    assert cc.input_rpm(elbow_params()) == pytest.approx(225.0)
    # J1 (2026-11-06 결정 3A): J3 와 같은 감속부, 정격 54 N·m = D8 용량, 수명은 45°/s (캠 입력 337.5 rpm)
    p1 = j1_params()
    assert cc.rated_torque_nm(p1) == pytest.approx(54.0) and cc.rated_torque_nm(p1) >= JOINT_DRIVES["J1"].capacity()
    assert cc.input_rpm(p1, J1_SPEED_DEG_S) == pytest.approx(337.5)


def test_j2_prestage_current_limit_and_parts() -> None:
    """J2 전단: 전류 제한 = 27°/s 에서 모터 가용 토크 (제한이 용량을 깎지 않음), 기어 허용 토크 안,
    슬리브 키·몸통, 홀딩 전부가 나오면 첨두가 2.5 배라 제한이 필요함을 고정."""
    from orchard_rover.arm_check import JOINT_DRIVES, stepper_torque_at_rpm

    p2 = ShoulderParams()
    d = JOINT_DRIVES["J2"]
    assert d.ratio == p2.cyc.ratio * p2.prestage.ratio and d.pre_eta == p2.prestage.eta
    # 전류 제한은 정격 속도 가용 토크 이상 (용량을 깎지 않음). 24 V 레일에서 가용 0.8, 제한 1.2 (36 V 기준값 유지)
    assert d.torque_limit == p2.motor_torque_limit >= stepper_torque_at_rpm(p2.motor_holding, 27.0 / 6.0 * d.ratio)
    c = cc.prestage_checks(p2)
    assert c["SF_gear_limited"] >= 2.0 and c["SF_gear_brake"] >= 2.0
    assert c["SF_key"] >= 2.0 and c["SF_sleeve"] >= 2.0
    assert c["out_peak_full_holding"] / cc.peak_torque_nm(p2) == pytest.approx(3.0 / 1.2)
    assert cc.prestage_checks(elbow_params()) == {}


def test_ring_forces_balance_torque_and_input(p: ShoulderParams) -> None:
    """링 핀 힘: 디스크 중심 모멘트 = T_disc, 접선 합 × e = T_disc/비 (입력 토크 — 에너지 보존)."""
    c = p.cyc
    t = 40000.0
    for psi in (0.0, 0.01, 0.03):
        rf = cc.ring_pin_forces(p, t, psi)
        m = sum((c.r_pin_circle * math.cos(a) - c.ecc) * fy - c.r_pin_circle * math.sin(a) * fx for a, _, fx, fy in rf)
        assert abs(m) == pytest.approx(t, rel=1e-6)
        assert abs(sum(f[3] for f in rf)) * c.ecc == pytest.approx(t / c.ratio, rel=1e-3)


def test_output_pin_forces_balance(p: ShoulderParams) -> None:
    c = p.cyc
    of = cc.output_pin_forces(p, 40000.0, 0.1)
    assert sum(F * c.r_out_pcd * math.sin(a) for a, F in of) == pytest.approx(40000.0)
    # 등간격 8 핀: 이상적 최대 힘 ≈ T/(2r) (공식 4T/(n·r))
    assert max(F for _, F in cc.output_pin_forces(p, 40000.0, math.pi / 8)) == pytest.approx(
        40000.0 / (2 * c.r_out_pcd), rel=0.1)


def test_profile_radius_matches_numeric_curve(p: ShoulderParams) -> None:
    """닫힌 식 곡률 = 코드 프로파일 기준 곡선의 수치 곡률 (오프셋 포함)."""
    c = p.cyc
    R, e, N = c.r_pin_circle, c.ecc, c.pins
    for phi in (0.4, 1.0, 2.0, 3.0):
        t = phi / (N - 1)
        x1, y1 = -R * math.sin(t) + e * N * math.sin(N * t), R * math.cos(t) - e * N * math.cos(N * t)
        x2, y2 = -R * math.cos(t) + e * N * N * math.cos(N * t), -R * math.sin(t) + e * N * N * math.sin(N * t)
        rho = (x1 * x1 + y1 * y1) ** 1.5 / (x1 * y2 - y1 * x2)
        assert cc.profile_radius(p, phi) == pytest.approx(rho - c.r_pin, rel=1e-6)


def test_no_undercut(p: ShoulderParams) -> None:
    """볼록부 최소 곡률 반경 > 0 (치형 언더컷 없음), K1 < 1."""
    assert cc.min_convex_radius(p) > 1.0
    assert p.cyc.ecc * p.cyc.pins / p.cyc.r_pin_circle < 1.0


def test_d5_safety_factors(p: ShoulderParams) -> None:
    """D5 합격 기준: 접촉 응력, 핀 굽힘, 입력축 응력 SF ≥ 2.0 (정격)."""
    r = cc.evaluate(p)
    for k in ("ring_contact_static", "ring_contact_fatigue", "output_hole_contact", "output_pin_bending",
              "ring_pin_bending", "input_shaft", "motor_shaft", "shaft_bond", "disc_web",
              "flange_pin_bearing", "flange_pin_fit", "flange_thread", "collar_thread"):
        assert r[f"SF_{k}"] >= cc.GATE_SF, k


def test_disc_rim_stiff_enough_and_counted(p: ShoulderParams) -> None:
    """경량 구멍 위 림 처짐 ≤ 접촉 접근량 × RIM_RATIO_MAX, 그리고 그 비만큼 링 핀 힘을 키워 판정함."""
    import dataclasses

    r = cc.evaluate(p)
    assert 0.0 < r["web_rim_ratio"] <= cc.RIM_RATIO_MAX
    solid = dataclasses.replace(p, cyc=dataclasses.replace(p.cyc, n_light_holes=0))
    r0 = cc.evaluate(solid)
    assert r0["web_rim_ratio"] == 0.0
    assert r["p0_ring"] / r0["p0_ring"] == pytest.approx(math.sqrt(1 + r["web_rim_ratio"]), rel=1e-6)
    assert r["P_cam"] == pytest.approx(r0["P_cam"])            # 디스크 평형은 그대로


def test_rim_beam_matches_uniform_beam() -> None:
    """두께가 거의 일정 (h ≫ r) 하면 양단 고정 등분포 보 손계산 (굽힘 + 전단) 과 같음."""
    w, t, h, r = 10.0, 9.0, 200.0, 5.0          # h ≫ r: 두께 변화 무시 가능
    E, G = cc.SUJ2.E, cc.SUJ2.E / 2.6
    L = 2 * r
    hand = w * L ** 4 / (384 * E * t * h ** 3 / 12) + w * L ** 2 / (8 * 5 / 6 * G * t * h)
    assert cc._rim_beam(w, t, h, r)[0] == pytest.approx(hand, rel=0.02)


def test_thread_strip_area_hand_value() -> None:
    """M6×1, L 6: π·1·6·5.794·(0.5 + 0.57735·0.294) ≈ 73.1 mm² (Machinery's Handbook 식)."""
    assert cc.thread_strip_area(cc.THREAD_M6, 6.0) == pytest.approx(73.1, abs=0.2)


def test_flange_pin_bearing_hand_value() -> None:
    """출력 80 N·m 에서 F 841 N, d 8. J3: 박힘 12.1, 팔 18. J2 (6202, 박힘 13.1): 팔 21 (공간 +4 의 절반 + 디스크 +1).
    p = F/(d·l)·(4 + 6a/l) → J2 841/(8·13.1)·(4 + 6·21/13.1) ≈ 109 MPa, 박힘 12.1 이었으면 124 MPa."""
    import dataclasses

    r = cc.evaluate(dataclasses.replace(ShoulderParams(), pin_bush_od=0.0), 80.0)     # 부시 없는 J2 (기록용)
    assert r["F_out"] == pytest.approx(841.0, abs=1.0)
    assert r["flange_p_pin_bear"] == pytest.approx(r["F_out"] / (8 * 13.1) * (4 + 6 * 21 / 13.1), rel=1e-9)
    assert r["flange_p_pin_bear"] == pytest.approx(109.3, abs=0.5)
    # M3 (2026-11-08): 강 부시 Ø10 → Al 지압 면이 Ø10 (같은 식, d = 부시 바깥지름), 핀 지압은 부시가 받는다
    rb = cc.evaluate(ShoulderParams(), 80.0)
    assert rb["flange_p_pin_bear"] == pytest.approx(r["flange_p_pin_bear"] * 8.0 / 10.0, rel=1e-9)
    assert rb["flange_bush_p_bear"] == pytest.approx(r["flange_p_pin_bear"], rel=1e-9)
    r3 = cc.evaluate(elbow_params(), 80.0)
    assert r3["flange_p_pin_bear"] == pytest.approx(r3["F_out"] / (8 * 12.1) * (4 + 6 * 18 / 12.1), rel=1e-9)


def test_flange_6061_fails_on_record(p: ShoulderParams) -> None:
    """플랜지를 6061-T6 로 하면 핀 지압 SF < 2 — 7075 를 쓰는 이유 고정."""
    import dataclasses

    p = dataclasses.replace(p, pin_bush_od=0.0)                       # 부시 없는 경우 (J2 부시는 아래 시험)
    r = cc.evaluate(p)
    fl = cc.flange_checks(p, r["F_out"], 18.0, cc.AL6061_T6, 207.0)      # 6061-T6 전단 207 MPa (ASM)
    assert fl["SF_flange_pin_bearing"] < cc.GATE_SF


def test_j2_flange_bush_meets_c7() -> None:
    """M3 (2026-11-08 잠정): J2 핀 구멍 SUJ2 부시 Ø10/Ø8. 손계산 Al 지압 SF ≥ 2.5 (C7), 부시·끼워맞춤도 D5 2.0 이상.
    FEA 보정 (fea-report: 부시 없음 FEA vM 132 / 손계산 지압 154 = 0.857) 으로 본 Al 도 2.5 이상. J1·J3 은 부시 없음."""
    from orchard_rover.shoulder_joint import PIN_BUSH_FIT_MAX, PIN_IN_BUSH_FIT_MAX

    r = cc.rated_results()
    j2 = r["J2"]
    assert ShoulderParams().pin_bush_od == 10.0 and elbow_params().pin_bush_od == 0.0 and j1_params().pin_bush_od == 0.0
    assert PIN_BUSH_FIT_MAX == 0.010 and PIN_IN_BUSH_FIT_MAX == 0.010
    assert j2["flange_journal_wall"] == pytest.approx(1.0)
    assert j2["SF_flange_pin_bearing"] >= 2.5
    assert j2["SF_flange_pin_fit"] >= 2.5
    assert j2["SF_bush"] >= cc.GATE_SF
    k_fea = 132.0 / 154.1
    assert cc.FLANGE_MATERIAL.Sy / (k_fea * j2["flange_p_pin_bear"] + j2["flange_p_pin_fit"]) >= 2.5
    assert "SF_bush" not in r["J3"] and "SF_bush" not in r["J1"]
    assert j2["SF_min"] == pytest.approx(cc.rated_results()["J2"]["SF_flange_thread"])   # D5 최소는 그대로 M6 탭


def test_bush_fit_pressures_reduce_to_single_fit() -> None:
    """3 겹 원통 면압: 핀 죔새를 빼면 Al 면압이 줄고 (부시 죔새만 남음) 양수다."""
    p1, p2 = cc._bush_fit_pressures(8.0, 10.0, 12.0, cc.AL7075_T651)
    assert p1 > p2 > 0
    orig = cc.PIN_IN_BUSH_FIT_MAX
    try:
        cc.PIN_IN_BUSH_FIT_MAX = 0.0
        _, a2 = cc._bush_fit_pressures(8.0, 10.0, 12.0, cc.AL7075_T651)
        assert 0 < a2 < p2
    finally:
        cc.PIN_IN_BUSH_FIT_MAX = orig


def test_spoke_holes_keep_rim_ratio(p: ShoulderParams) -> None:
    """R13 스포크 구멍 (2026-11-08): 림 강성 비·h_min 은 구멍이 없을 때와 같고 (D5 핀 힘 증가 그대로),
    구멍 위 림 살 ≥ h_min, 다리·리가먼트 ≥ 4 mm, 웨브 SF 는 D5 기준 위."""
    import dataclasses

    t = cc.rated_torque_nm(p) * 1000 * cc.DISC_SHARE
    f = 1000.0
    a = cc.disc_web(p, t, f)
    b = cc.disc_web(dataclasses.replace(p, cyc=dataclasses.replace(p.cyc, n_spoke_holes=0)), t, f)
    assert a["rim_ratio"] == pytest.approx(b["rim_ratio"]) and a["rim_h_min"] == pytest.approx(b["rim_h_min"])
    assert a["spoke_rim"] >= a["rim_h_min"] - 1e-9
    assert a["spoke_leg"] >= 4.0 and a["spoke_lig"] >= 4.0
    assert cc.DISC_BEND_FAT / a["sig_max"] >= cc.GATE_SF


def test_d5_cam_bearing_l10(p: ShoulderParams) -> None:
    """D5 합격 기준: 캠 베어링 L10 ≥ 2,000 h. J3 6002 는 유통사 최저 Cr 5.6 kN, J2 6202 는 SKF 8.06 kN
    (다른 브랜드 미확인)."""
    from orchard_rover.shoulder_joint import BRG_6202

    assert BRG_6002.Cr == 5600.0 and BRG_6202.Cr == 8060.0
    assert p.cyc.cam_brg in (BRG_6002, BRG_6202)
    assert cc.evaluate(p, speed_deg_s=_speed(p))["L10_cam_h"] >= cc.GATE_L10_H


def test_j1_same_stress_as_j3_life_scaled_by_speed() -> None:
    """J1 은 J3 와 감속부·정격 토크가 같아 SF 가 같고, L10 은 속도 비 (30/45) 만큼 짧다."""
    r = cc.rated_results()
    assert r["J1"]["SF_min"] == pytest.approx(r["J3"]["SF_min"])
    assert r["J1"]["L10_cam_h"] == pytest.approx(r["J3"]["L10_cam_h"] * cc.SPEED_DEG_S / J1_SPEED_DEG_S)


def test_gate_expressions() -> None:
    """calc_gate 가 쓰는 함수가 세 관절 (J1·J2·J3) 의 나쁜 값을 돌려줌."""
    r = cc.rated_results()
    assert set(r) == {"J1", "J2", "J3"}
    assert cc.min_sf() == pytest.approx(min(v["SF_min"] for v in r.values()))
    assert cc.min_cam_l10_h() == pytest.approx(min(v["L10_cam_h"] for v in r.values()))
    assert cc.min_sf() >= cc.GATE_SF and cc.min_cam_l10_h() >= cc.GATE_L10_H


def test_results_scale_with_torque() -> None:
    """P ∝ T, L10 ∝ T⁻³ (모델 일관성)."""
    p2 = ShoulderParams()
    a, b = cc.evaluate(p2, 40.0), cc.evaluate(p2, 80.0)
    assert b["P_cam"] == pytest.approx(2 * a["P_cam"], rel=1e-6)
    assert a["L10_cam_h"] == pytest.approx(8 * b["L10_cam_h"], rel=1e-6)


def test_aluminum_disc_fails_fatigue_on_record() -> None:
    """사양서의 Al 디스크로 되돌리면 접촉 피로 SF < 2 — 강재 디스크가 필요한 이유 고정."""
    import dataclasses

    p2 = ShoulderParams()
    saved = cc.DISC_MATERIAL
    try:
        cc.DISC_MATERIAL = dataclasses.replace(cc.AL7075_T6)
        assert cc.evaluate(p2)["SF_ring_contact_fatigue"] < cc.GATE_SF
    finally:
        cc.DISC_MATERIAL = saved


@pytest.mark.slow
def test_j2_flange_bush_fea_meets_c7() -> None:
    """M3 FEA (orchard_rover.flange_bush_fea, gmsh·ccx 약 1 분): 부시 넣은 J2 플랜지 Al SF ≥ 2.5 (경계 노드 보수값 포함)."""
    from orchard_rover import fea_core as fc
    from orchard_rover import flange_bush_fea as fb

    if not fc.available():
        pytest.skip("gmsh·ccx 없음")
    r = fb.run()
    assert r["ok"] and r["sf_al"] >= 2.5 and r["sf_al_interface"] >= 2.5
    assert r["sf_bush"] >= cc.GATE_SF

