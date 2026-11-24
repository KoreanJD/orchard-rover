"""1단계 J2·J3 시험대 고정구 (orchard_rover.stage1_bench, docs/stage1-test-bench.md)."""

from __future__ import annotations

import pytest

from orchard_rover import stage1_bench as sb


@pytest.fixture(scope="module")
def arm_parts():
    return sb.stage1_arm_parts()


@pytest.mark.slow
def test_bench_builds_with_stage1_parts_only(arm_parts) -> None:
    """1단계 부품만: J2·J3 감속기, 상완, 전완판. 3단계 (J4~, 전완 연결 브라켓) 와 J2 어댑터는 없다."""
    names = set(arm_parts)
    for must in ("J2_ring", "J2_motor", "J2_output_flange", "upper_plate_J2", "upper_plate_J3",
                 "J3_ring", "J3_motor", "fore_plate_J3", "gs_anchor_arm"):
        assert must in names, must
    assert not any(n.startswith(("j4_", "j5_", "j6_", "fore_offset", "iso_flange")) for n in names)
    assert "J2_adapter" not in names
    asm = sb.build_bench()
    assert {"base_plate", "upright", "torque_arm", "gas_spring", "catch_post"} <= {c.name for c in asm.children}
    for ch in asm.children:
        assert ch.obj.val().isValid(), ch.name


@pytest.mark.slow
@pytest.mark.parametrize("pose", list(sb.TEST_POSES))
def test_no_interference_at_test_poses(arm_parts, pose: str) -> None:
    assert sb.interferences(sb.TEST_POSES[pose]) == []


@pytest.mark.slow
def test_catch_post_stops_j2_below_limit(arm_parts) -> None:
    """−20° 는 닿지 않고 (위 시험), −25° 에서는 받침 기둥이 상완을 받는다."""
    hits = sb.interferences((-25.0, 0.0))
    assert hits and all(f == "catch_post" for f, _, _ in hits)


def test_test_poses_outside_keep_out() -> None:
    """시험 자세는 motion_check KF (J2 + J3 ≤ −90) 밖이고 관절 한계 안이다."""
    for j2, j3 in sb.TEST_POSES.values():
        assert j2 + j3 > -90.0
        assert -20.0 <= j2 <= 90.0 and -120.0 <= j3 <= 120.0


def test_torque_arm_bolts_on_forearm_plate() -> None:
    b = sb.BenchParams()
    assert b.ta_x[0] + 70 + 4.5 < sb.forearm_plate_end_x()     # 안쪽 볼트 열이 전완판 위
    assert b.ta_x[0] > 541.0                                    # J3 모터 커넥터 (+X 40.5) 밖
    assert b.ta_x[0] < b.hang_x < b.ta_x[1]


def test_dummy_load_plan_reproduces_full_arm() -> None:
    """걸이·보상 추로 J3 정적과 J2 수평 모멘트가 툴 3 kg 팔과 같아진다. 추는 모두 양수."""
    from orchard_rover import mass_budget as mb
    b = sb.BenchParams()
    plan = sb.dummy_load_plan(b)
    for k in ("hang_kg", "comp_kg", "hang_req_kg", "comp_req_nospring_kg", "comp_brake_1p5_kg"):
        assert plan[k] > 0, k
    items = [i for i in mb.items() if i.joint in ("J2", "J3") and i.body in ("j2", "j3")]
    m_ta, x_ta = sb.torque_arm_mass(b)
    j3 = (sum(i.total * (i.x - 500.0) for i in items if i.body == "j3") + m_ta * (x_ta - 500.0)
          + plan["hang_kg"] * (b.hang_x - 500.0)) * sb.G / 1000.0
    j2 = (sum(i.total * i.x for i in items) + m_ta * x_ta + plan["hang_kg"] * b.hang_x
          + plan["comp_kg"] * b.comp_x) * sb.G / 1000.0
    assert j3 == pytest.approx(mb.static_torques()["J3"], rel=1e-9)
    assert j2 == pytest.approx(mb.moment_full(), rel=1e-9)
    assert plan["hang_req_kg"] > plan["hang_kg"]
    assert plan["comp_brake_1p5_kg"] > plan["comp_req_nospring_kg"] > plan["comp_nospring_kg"] > plan["comp_kg"]


def test_pass_criteria_never_below_targets() -> None:
    """합격 기준은 기존 목표 그대로다: D8 1.0, D9 5 mm, D7 10 arcmin·η 0.8, J2 브레이크 1.5 / 1.0."""
    from orchard_rover import arm_check as ac
    c = sb.pass_criteria()
    assert c["d8_min_ratio"] == 1.0
    assert c["d9_drift_limit_mm"] == ac.DRIFT_LIMIT_MM == 5.0
    assert c["backlash_max_arcmin"] == 10.0 and c["eta_min"] == 0.8
    br = ac.j2_brake_check()
    assert c["j2_brake_out_min_normal_nm"] == pytest.approx(1.5 * br["load_normal"])
    assert c["j2_brake_out_min_spring_lost_nm"] == pytest.approx(br["load_spring_lost"])
    assert c["j2_brake_motor_min_nm"] * ac.JOINT_DRIVES["J2"].ratio >= c["j2_brake_out_min_normal_nm"] - 1e-9
    assert c["holdup_design_s"] >= c["holdup_required_s"]
    assert c["j2_speed_at_min_bus_deg_s"] < c["j2_speed_deg_s"]
    assert c["q10_tolerance"] == 0.15


def test_seal_friction_baseline() -> None:
    """2026-11-07: J2·J3 출력 베어링 2RZ (비접촉). 씰 없음·2RZ 기본안은 1.0 이상, 이전 접촉 2RS1 이면 여유 없음
    (2026-11-08 팔 32.52 kg 이후 1.0 경계, 1 % 안). 판정값은 arm_check.joint_margins 와 같고, T1-01 실측 기동 마찰 상한 = 용량 − 필요. 실측이 판정한다."""
    from orchard_rover.arm_check import joint_margins
    s = sb.seal_adjusted_margins()
    m = joint_margins()
    for j in ("J2", "J3"):
        assert s[j]["ratio_no_seal"] >= s[j]["ratio_with_seal"] >= 1.0
        assert s[j]["ratio_with_seal"] == pytest.approx(m[j]["ratio"])
        assert s[j]["ratio_contact_2rs1"] < 1.01 and s[j]["ratio_contact_2rs1"] < s[j]["ratio_with_seal"]
        assert 0.0 < s[j]["seal_start_nm"] < s[j]["max_seal_start_nm"]
        assert s[j]["seal_start_nm"] < s[j]["contact_2rs1_start_nm"]
