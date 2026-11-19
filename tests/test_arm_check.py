"""팔 정적 토크·부품 강도 검증."""

from __future__ import annotations

import pytest

from orchard_rover.arm_check import joint_static_torques, plate_strength, torque_about


def test_torque_about_matches_joint_torques() -> None:
    t = joint_static_torques()
    assert torque_about(0.0) == pytest.approx(t["J2_shoulder"])
    assert torque_about(500.0) == pytest.approx(t["J3_elbow"])


@pytest.fixture(scope="module")
def strength():
    return plate_strength()


def test_changed_parts_safety_factor(strength) -> None:
    """형상 변경 부품 (J1 브라켓 10t·전완판 10t·J4 하우징 시트·J5 축) 항복 안전율 ≥ 3 (동적 ×1.5 포함)."""
    for part, r in strength.items():
        assert r["SF"] >= 3.0, part


def test_bracket_tip_contribution_small(strength) -> None:
    """J1 브라켓 면외 휨이 팔 끝에 주는 변위가 팔 자체 처짐의 10% 이하."""
    from orchard_rover.arm_check import tip_deflection

    assert strength["J1_bracket"]["tip_mm"] <= 0.1 * tip_deflection()["tip_total"]


# --- 실질량 판정 (D8), J1 경사·정전 유지 (D9) ---
def test_existing_torque_model_unchanged() -> None:
    """S8·Q4 게이트와 가스 스프링 계산이 쓰는 기존 값은 그대로다."""
    from orchard_rover.arm_check import joint_static_torques, tipover

    assert joint_static_torques()["J2_shoulder"] == pytest.approx(79.7, abs=0.1)
    assert tipover(base_mass=60.0, arm_mass=15.0, tool=3.0)["margin_slope"] == pytest.approx(1.87, abs=0.01)


def test_tipover_moment_override_changes_only_arm_term() -> None:
    from orchard_rover.arm_check import tipover

    base = tipover()
    t = tipover(arm_moment_nm=100.0)
    assert t["overturning_arm"] == 100.0
    assert t["restoring"] == base["restoring"]
    assert t["margin_slope"] == pytest.approx(t["restoring"] / (100.0 + t["slope_moment"]))


def test_doc_j1_number_reproduced() -> None:
    """문서 30.9 / 24: 1.5 × 79.7 × sin15°, 2.0 × 15 × 0.8 (실사용 50 % 없음). 교체 전 J1 은 같은 규칙이면 12."""
    import math

    from orchard_rover.arm_check import J1_PLANETARY_OLD

    assert 1.5 * 79.7 * math.sin(math.radians(15.0)) == pytest.approx(30.9, abs=0.1)
    assert J1_PLANETARY_OLD.capacity() == pytest.approx(2.0 * 15 * 0.8 * 0.5)


def test_capacity_rule_matches_spec_table() -> None:
    """출력 = 속도 토크 × 50 % × 감속비 × 0.8 (× 전단 효율), 팔 드라이버 24 V 레일 (결정 4A, 코너 300 rpm).
    J1 1:45 45°/s 는 모터 337.5 rpm → 2.67 N·m → 48. J2 는 주 버스 36 V 직결 (2026-11-06 결정) 이라
    1,125 rpm 에서 1.2 N·m (전류 제한) → 112.8.
    J3·J6 은 코너 아래라 홀딩 그대로 (54 / 3.6). J4·J5 (결정 1: 0.65 N·m, 1:45) 는 337.5 rpm 으로 코너 위라
    0.65 × 300/337.5 × 50 % × 45 × 0.8 = 10.4."""
    from orchard_rover.arm_check import ARM_BUS_V, JOINT_DRIVES

    assert ARM_BUS_V == 24.0
    expected = {"J1": 48.0, "J2": 112.8, "J3": 54.0, "J4": 10.4, "J5": 10.4, "J6": 3.6}
    for j, cap in expected.items():
        assert JOINT_DRIVES[j].capacity() == pytest.approx(cap)


def test_j1_drive_matches_cycloid_params() -> None:
    """J1 구동 사양 = shoulder_joint.j1_params (1:45, 3.0 N·m). cycloid_check 정격 (홀딩 기준 54) 은 D8 용량 (24 V 48) 이상."""
    from orchard_rover import cycloid_check as cc
    from orchard_rover.arm_check import JOINT_DRIVES
    from orchard_rover.shoulder_joint import J1_SPEED_DEG_S, j1_params

    d, p1 = JOINT_DRIVES["J1"], j1_params()
    assert d.ratio == p1.cyc.ratio and d.holding == p1.motor_holding and d.speed_deg_s == J1_SPEED_DEG_S
    assert cc.rated_torque_nm(p1) >= d.capacity()


def test_gear_limit_caps_capacity() -> None:
    from orchard_rover.arm_check import JointDrive

    assert JointDrive(3.0, 47, 10, gear_limit=30.0).capacity() == 30.0


def test_j1_slope_definition() -> None:
    import math

    from orchard_rover import mass_budget
    from orchard_rover.arm_check import JOINT_DRIVES, SEAL_FRICTION, j1_slope_check

    r = j1_slope_check(15.0)
    need = 1.5 * mass_budget.moment_full() * math.sin(math.radians(15.0))
    assert r["required"] == pytest.approx(need)
    # 2026-11-07: 용량에서 J1 출력 씰 기동 마찰을 뺀다 (sealing-design.md 5절)
    assert r["ratio"] == pytest.approx((JOINT_DRIVES["J1"].capacity() - SEAL_FRICTION["J1"].start_nm) / need)
    assert j1_slope_check(0.0)["ratio"] == math.inf
    # 허용 경사에서는 여유비가 정확히 1
    assert j1_slope_check(r["max_slope_deg"])["ratio"] == pytest.approx(1.0)


def test_j1_meets_slope_torque_old_planetary_did_not() -> None:
    """D9: J1 사이클로이드는 15° 를 넘고, 교체 전 유성 1:15 는 미달 (교체 이유 고정)."""
    from orchard_rover.arm_check import J1_PLANETARY_OLD, j1_slope_check

    assert j1_slope_check(15.0)["ratio"] >= 1.0
    assert j1_slope_check(15.0)["max_slope_deg"] > 15.0
    assert j1_slope_check(15.0, drive=J1_PLANETARY_OLD)["ratio"] < 1.0


def test_j1_restriction_brings_ratio_to_one() -> None:
    from orchard_rover.arm_check import j1_restricted_ratio

    assert j1_restricted_ratio(15.0) >= 1.0


def test_joint_margins_ratio_and_holding_override() -> None:
    from orchard_rover.arm_check import LISTED_HOLDING, joint_margins

    m = joint_margins()
    assert set(m) == {"J1", "J2", "J3", "J4", "J5", "J6"}
    for r in m.values():   # 2026-11-07: 판정 ratio 는 출력축 씰 기동 마찰을 뺀 용량 기준
        assert r["ratio"] == pytest.approx((r["capacity"] - r["seal_friction"]) / r["required"])
        assert r["ratio_no_seal"] == pytest.approx(r["capacity"] / r["required"])
        assert r["seal_friction"] > 0.0
    # 결정 1·2 (2026-11-06) 뒤에는 전 관절 사양 모터가 시판 품번 값이라 같은 용량
    for j in m:
        assert joint_margins(holdings=LISTED_HOLDING)[j]["capacity"] == pytest.approx(m[j]["capacity"])
    assert joint_margins(holdings={**LISTED_HOLDING, "J3": 1.89})["J3"]["capacity"] == pytest.approx(1.89 * 0.5 * 45 * 0.8)


def test_d8_joints_except_j2_meet_required() -> None:
    from orchard_rover.arm_check import joint_margins

    for j, r in joint_margins().items():
        if j != "J2":
            assert r["ratio"] >= 1.0, j


def test_j2_meets_d8_on_main_bus() -> None:
    """J2 만 주 버스 36 V 드라이버 (2026-11-06 결정): 112.8 / 104.3 = 1.08. 24 V 였으면 0.72."""
    from orchard_rover.arm_check import ARM_BUS_V, JOINT_DRIVES, MAIN_BUS_V, joint_margins

    d = JOINT_DRIVES["J2"]
    assert d.v_bus == MAIN_BUS_V == 36.0
    assert joint_margins()["J2"]["ratio"] >= 1.0
    assert d.capacity(v_bus=ARM_BUS_V) < d.capacity()
    for j in ("J1", "J3", "J4", "J5", "J6"):
        assert JOINT_DRIVES[j].v_bus == ARM_BUS_V


def test_j2_low_bus_needs_speed_limit() -> None:
    """버스가 33.8 V 아래로 내려가면 J2 사양 속도에서 D8 미달 → 펌웨어 속도 제한 필요 (BMS 차단 30 V).
    2026-11-06 J4 하우징 +50 (브레이크·드라이버 CAD) 으로 33.3 → 33.8 V, 결정 1·2 (J3 57×113, J4·J5 60 mm 모터) 로
    → 35.4 V, 2026-11-07 출력 씰 기동 마찰 (2RZ 0.59 N·m) 포함 → 35.5 V (공칭 36 V 바로 아래, 방전 구간의 대부분에서 J2 속도 제한). 2026-11-19 J4 멈춤링 (팔 +0.043, CG 246.5) → 35.8 V."""
    from orchard_rover.arm_check import MAIN_BUS_MIN_V, MAIN_BUS_V, j2_full_speed_min_bus_v, joint_margins

    v = j2_full_speed_min_bus_v()
    assert MAIN_BUS_MIN_V < v < MAIN_BUS_V
    assert 35.5 < v < 35.95


def test_j2_capacity_is_power_limited_on_24v() -> None:
    """24 V 였다면 J2 는 코너 위 일정 출력 구간: 감속비를 바꿔도 용량 75.2 그대로, 36 V 면 112.8 (전류 제한).
    필요 110.8 (결정 1·2 뒤) 을 넘으려면 홀딩 × 코너 (24 V) ≥ 약 1,330 N·m·rpm (지금 3.0 × 300 = 900) 이 필요하다."""
    import dataclasses

    from orchard_rover import mass_budget as mb
    from orchard_rover.arm_check import JOINT_DRIVES

    d = dataclasses.replace(JOINT_DRIVES["J2"], v_bus=24.0)
    assert d.capacity() == pytest.approx(75.2)
    for n in (200, 300):
        assert dataclasses.replace(d, ratio=n).capacity() == pytest.approx(d.capacity())
    assert dataclasses.replace(d, torque_limit=None).capacity() == pytest.approx(d.capacity())
    need = mb.required_torques()["J2"]
    corner = need / d.capacity() * d.corner_rpm_24v
    assert dataclasses.replace(d, corner_rpm_24v=corner).capacity() == pytest.approx(need)
    assert 1300 < d.holding * corner < 1360


def test_power_off_unbraked_joints_would_not_hold() -> None:
    """브레이크를 빼면 J1(15°)·J4~J6 은 저항이 부하보다 작아 유지 불가 (브레이크 추가 이유). 어림 비율의 1.9 배여도 마찬가지."""
    import dataclasses
    import math

    from orchard_rover.arm_check import BACKDRIVE_FRACTION, JOINT_DRIVES, power_off_hold

    bare = {j: dataclasses.replace(d, brake_nm=0.0) for j, d in JOINT_DRIVES.items()}
    r = power_off_hold(bare)
    for j in ("J1", "J4", "J5", "J6"):
        assert not r[j]["has_brake"] and not r[j]["holds_unbraked"], j
        assert r[j]["drift_mm"] == math.inf, j
        assert r[j]["required_backdrive_fraction"] > 1.9 * BACKDRIVE_FRACTION, j


def test_power_off_brakes_hold_load() -> None:
    """D9: 전 관절 브레이크 (J1·J3 2 N·m, J2 0.55 N·m, J4·J5 0.25 N·m, J6 0.24 N·m) 가 수평 전개·15° 부하를 잡는다."""
    from orchard_rover.arm_check import power_off_hold

    for j, v in power_off_hold().items():
        assert v["has_brake"], j
        assert v["brake_margin"] >= 1.0, j


def test_j2_brake_holds_all_poses_and_spring_loss() -> None:
    """J2 0.55 N·m × 1:250: 전 자세·차체 경사 ±15° 에서 여유 ≥ 1.5, 가스 스프링 상실 (F-027) 에서도 ≥ 1.0.
    0.5 를 고를 때 일반 여유는 1.54 였고, 결정 1·2 (J3 57×113, J4·J5 60 mm, 2026-11-06) 의 질량 증가로 1.48 이 돼
    목표를 낮추지 않고 0.55 N·m 급으로 올렸다 (2026-11-07, 품번 미선정 잠정): 일반 1.63, 상실 1.26.
    0.5 N·m 면 1.5 미달 (0.55 를 고른 이유 고정), 0.4 N·m 이면 스프링 상실 때 미달.
    브레이크로 감속기가 받는 토크 (역구동 효율 포함 183 N·m) 는 첨두 225.6 이하."""
    from orchard_rover import cycloid_check as cc
    from orchard_rover import mass_budget as mb
    from orchard_rover.arm_check import J2_BRAKE_NM, JOINT_DRIVES, j2_brake_check
    from orchard_rover.shoulder_joint import ShoulderParams

    r = j2_brake_check()
    assert JOINT_DRIVES["J2"].brake_nm == J2_BRAKE_NM == cc.J2_BRAKE_NM
    assert r["margin_normal"] >= 1.5 and r["margin_spring_lost"] >= 1.0
    flat = abs(mb.moment_full() - mb.spring_torque(0.0))
    assert r["load_normal"] >= flat - 1e-6                     # 경사·자세 탐색이 평지 수평 전개보다 작지 않음
    assert j2_brake_check(0.5)["margin_normal"] < 1.5
    assert j2_brake_check(0.4)["margin_spring_lost"] < 1.0
    p2 = ShoulderParams()
    assert cc.brake_torque_nm(p2, J2_BRAKE_NM) < cc.peak_torque_nm(p2)


def test_power_off_drift_scales_with_delay() -> None:
    from orchard_rover.arm_check import power_off_drift_total

    a = power_off_drift_total(brake_delay_s=0.02)["straight_mm"]
    b = power_off_drift_total(brake_delay_s=0.04)["straight_mm"]
    assert b == pytest.approx(4 * a)


def test_drift_free_fall_limit_and_driver_hold() -> None:
    """이동은 (체결 지연 − 드라이버 유지 시간)² 에 비례. max_free_fall_s 에서 정확히 5 mm, 유지 시간 = 지연이면 0."""
    from orchard_rover.arm_check import BRAKE_DELAY_S, DRIFT_LIMIT_MM, max_free_fall_s, power_off_drift_total

    t = max_free_fall_s()
    assert power_off_drift_total(brake_delay_s=t)["straight_mm"] == pytest.approx(DRIFT_LIMIT_MM)
    hold = BRAKE_DELAY_S - t
    assert power_off_drift_total(driver_hold_s=hold)["straight_mm"] == pytest.approx(DRIFT_LIMIT_MM)
    assert power_off_drift_total(driver_hold_s=BRAKE_DELAY_S)["worst_mm"] == 0.0


def test_wrist_motor_decision_1() -> None:
    """결정 1 (2026-11-06): J4·J5 = 17HS24-2104D-B025 0.65 N·m + 1:45, 브레이크 0.25 N·m. D8 ≥ 1.0."""
    from orchard_rover.arm_check import J45_BRAKE_NM, JOINT_DRIVES, joint_margins

    for j in ("J4", "J5"):
        d = JOINT_DRIVES[j]
        assert (d.holding, d.ratio, d.brake_nm) == (0.65, 45, J45_BRAKE_NM) and J45_BRAKE_NM == 0.25
        assert joint_margins()[j]["ratio"] >= 1.0


def test_all_d8_ratios_at_least_one() -> None:
    from orchard_rover.arm_check import joint_margins

    for j, r in joint_margins().items():
        assert r["ratio"] >= 1.0, j


def test_holdup_meets_d9_drift() -> None:
    """결정 3: 홀드업으로 드라이버가 브레이크 최악 체결 시각 (보조 20 + 체결 50 ms) 너머까지 버틴다.
    필요 시간 = 체결 시각 − 허용 자유 낙하, 설계 = 필요 × 2. 선정 콘덴서는 설계 시간 이상, 이동 ≤ 5 mm (0)."""
    from orchard_rover.arm_check import (BRAKE_GRIP_WORST_S, DRIFT_LIMIT_MM, HOLDUP_MARGIN, HOLDUP_RAILS,
                                         hold_power_w, holdup_design, max_free_fall_s, required_driver_hold_s)

    assert required_driver_hold_s() == pytest.approx(BRAKE_GRIP_WORST_S - max_free_fall_s())
    h = holdup_design()
    s = h["summary"]
    assert s["t_design_s"] == pytest.approx(HOLDUP_MARGIN * s["t_required_s"])
    assert s["drift_no_holdup_mm"] > DRIFT_LIMIT_MM >= s["drift_mm"]
    assert s["t_achieved_s"] >= s["t_design_s"]
    for r in HOLDUP_RAILS:
        v = h[r.name]
        assert v["ok"] and v["c_f"] >= v["c_min_f"], r.name
        assert v["power_w"] == pytest.approx(sum(hold_power_w(j) for j in r.joints))
        assert v["usable_j"] >= v["energy_j"]
    assert h["24V_A"]["v_rating"] >= 27.0 * 1.25 and h["J2_bus"]["v_rating"] >= 44.0 * 1.25
    assert {j for r in HOLDUP_RAILS for j in r.joints} == {"J1", "J2", "J3", "J4", "J5", "J6"}


def test_seal_friction_term_in_d8_d9() -> None:
    """sealing-design.md 5절 씰 마찰 (잠정): 접촉 2RS1 식은 J2 2.35, J3 1.35 N·m (문서 값). J2·J3 은 비접촉 2RZ 로 그 25 %,
    D8 ratio 와 J1 경사 (D9) 는 용량에서 기동 마찰을 뺀다. 2RS1 이었다면 J2·J3 D8 미달 (0.997, 0.991)."""
    from orchard_rover.arm_check import (CONTACT_2RS1_START_NM, JOINT_DRIVES, NONCONTACT_FRACTION, SEAL_FRICTION,
                                         j1_slope_check, joint_margins)

    assert CONTACT_2RS1_START_NM["J2"] == pytest.approx(2.35, abs=0.005)
    assert CONTACT_2RS1_START_NM["J3"] == pytest.approx(1.35, abs=0.005)
    assert SEAL_FRICTION["J1"].start_nm == pytest.approx(1.35, abs=0.005)
    # J4: TC 립 (0.59) 이면 D8 미달 → 6810-2RZ + 래버린스 (2RS 양면 0.88 의 25 %)
    from orchard_rover.arm_check import J4_TC_LIP_START_NM
    assert J4_TC_LIP_START_NM == pytest.approx(0.59, abs=0.005)
    assert SEAL_FRICTION["J4"].start_nm == pytest.approx(0.25 * 0.88, abs=0.005)
    assert "2RZ" in SEAL_FRICTION["J4"].parts
    m4 = joint_margins()["J4"]
    assert (m4["capacity"] - J4_TC_LIP_START_NM) / m4["required"] < 1.0
    for j in ("J2", "J3"):
        assert SEAL_FRICTION[j].start_nm == pytest.approx(NONCONTACT_FRACTION * CONTACT_2RS1_START_NM[j])
        assert "2RZ" in SEAL_FRICTION[j].parts
    # 2026-11-08 경량화·커버 뒤: J3 는 2RS1 이면 여전히 미달, J2 는 2RS1 이어도 1.00 근처 (여유 없음 → 2RZ 유지)
    m = joint_margins()["J3"]
    assert (m["capacity"] - CONTACT_2RS1_START_NM["J3"]) / m["required"] < 1.0
    m = joint_margins()["J2"]
    assert (m["capacity"] - CONTACT_2RS1_START_NM["J2"]) / m["required"] < 1.01
    for s in SEAL_FRICTION.values():
        assert s.start_nm >= s.run_nm > 0.0 and s.status == "잠정"
    r = j1_slope_check(15.0)
    assert r["capacity"] == pytest.approx(JOINT_DRIVES["J1"].capacity() - SEAL_FRICTION["J1"].start_nm)
