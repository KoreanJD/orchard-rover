"""I4: 꼬임 구간 수명 근거 (cable_twist.py) — 비틀림률, 출구 굽힘, 시험 횟수 환산."""

from __future__ import annotations

import math

import pytest

from orchard_rover import cable_twist as ct


@pytest.fixture(scope="module")
def secs():
    return ct.sections()


def test_installed_lengths_match_harness_list(secs):
    # harness-list.md 2절 설치 길이 (J1 345, J4 240, J6 220 mm)
    assert {j: s["installed_mm"] for j, s in secs.items()} == {"J1": 345, "J4": 240, "J6": 220}
    assert all(s["range_deg"] == 180 for s in secs.values())


def test_twist_rate_exceeds_robot_cable_rating(secs):
    for s in secs.values():
        assert s["twist_deg_per_m"] == pytest.approx(180.0 / (s["installed_mm"] / 1000))
        assert s["twist_ratio"] > 2.5                 # 정격 ±180°/1 m 보다 엄하다 → 시험으로 판정해야 하는 이유
        assert s["gamma"] == pytest.approx(s["gamma_rated"] * s["twist_ratio"])
    assert max(secs, key=lambda j: secs[j]["twist_ratio"]) == "J6"


def test_rated_life_factor_uses_strain_exponents(secs):
    s = secs["J4"]
    lo, hi = s["rated_life_factor"]
    assert lo == pytest.approx(s["twist_ratio"] ** (1 / 0.6))
    assert hi == pytest.approx(s["twist_ratio"] ** 2)


def test_exit_guides_needed_where_taut_s_bend_too_tight(secs):
    """팽팽한 S자 어림이 가닥 굽힘 사양보다 작은 구간 (J1, J6) 은 클램프 출구 가이드가 필요하다 (2026-11-09 기록)."""
    need = {j: s["taut_s_radius_mm"] < s["guide_radius_mm"] for j, s in secs.items()}
    assert need == {"J1": True, "J4": False, "J6": True}
    assert secs["J1"]["guide_radius_mm"] == pytest.approx(48.0)     # 24V_A 6 mm² 7.5×6.4 (2026-11-18, 이전 CAN STP 45)
    assert secs["J6"]["guide_radius_mm"] == pytest.approx(40.0)     # GMSL2 10×d
    for s in secs.values():
        assert s["exit_angle_deg"] == pytest.approx(math.degrees(math.atan2(s["lateral_mm"], s["axial_mm"])))


def test_required_cycles_cover_duty_estimate():
    for j in ct.TWIST:
        assert ct.hours_covered(j) > 1000.0             # S18 정비 주기 1,000 h 보다 길게 덮는다
    assert ct.equivalent_cycles_per_h("J1") == pytest.approx(
        120 * (60 / 360) ** 2 + 4 * (180 / 360) ** 2 + 1.0)


def test_jig_duration():
    assert ct.jig_test_hours() == pytest.approx(100_000 * (4.0 + 0.6) / 3600)
    assert ct.jig_test_hours(speed_deg_s=45.0) > 4 * ct.jig_test_hours() * 0.9
