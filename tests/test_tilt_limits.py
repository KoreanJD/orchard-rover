"""경사별 리치 제한 로직 검증."""

from __future__ import annotations

import math

import pytest

from orchard_rover import arm_check, mass_budget
from orchard_rover.tilt_limits import (MIN_REACH_MM, STATE_LIMIT, STATE_OK, STATE_STOP, TILT_STOP_DEG, TIPOVER_LIMIT,
                                       ArmPose, check_tilt)

CAP_NOW = arm_check.JOINT_DRIVES["J1"].capacity()
# 리치 제한 로직 시험용: 교체 전 J1 (유성 1:15, 12 N·m). 지금 J1 (54 N·m) 은 15° 까지 제한이 걸리지 않는다
CAP_LOW = arm_check.J1_PLANETARY_OLD.capacity()


def test_flat_allows_full_reach() -> None:
    r = check_tilt(0.0, 0.0, imu_error_deg=0.0)
    assert r.state == STATE_OK
    assert r.allowed_reach_mm == r.full_reach_mm == mass_budget.reach_full()
    assert r.binding == "none"


@pytest.mark.parametrize("roll", [2.0, 5.0, 8.0, 10.0, 12.0, 15.0])
def test_low_capacity_reach_matches_j1_torque_per_roll(roll: float) -> None:
    """J1 용량이 작으면 경사별 허용 리치 = 용량 / (1.5 sinθ), 전 리치 상한."""
    r = check_tilt(roll, 0.0, imu_error_deg=0.0, j1_capacity_nm=CAP_LOW)
    limit = CAP_LOW / (1.5 * math.sin(math.radians(roll))) / mass_budget.moment_full()
    assert r.allowed_reach_mm == pytest.approx(min(1.0, limit) * r.full_reach_mm)


def test_reach_decreases_with_tilt() -> None:
    reach = [check_tilt(a, 0.0, imu_error_deg=0.0, j1_capacity_nm=CAP_LOW).allowed_reach_mm
             for a in (0, 5, 8, 10, 12, 15)]
    assert all(b <= a for a, b in zip(reach, reach[1:]))
    assert reach[-1] < reach[0]


def test_roll_sign_symmetric() -> None:
    a, b = check_tilt(10.0, 0.0, j1_capacity_nm=CAP_LOW), check_tilt(-10.0, 0.0, j1_capacity_nm=CAP_LOW)
    assert a.allowed_reach_mm == pytest.approx(b.allowed_reach_mm)


def test_nose_down_worse_than_nose_up() -> None:
    """J1 축이 X +300 이라 앞이 내려가는 쪽이 전도에 불리하다."""
    assert check_tilt(0.0, 10.0).tipover_moment_nm < check_tilt(0.0, -10.0).tipover_moment_nm


@pytest.mark.parametrize("roll, pitch", [(TILT_STOP_DEG + 0.1, 0.0), (0.0, -20.0), (12.0, 12.0)])
def test_above_design_tilt_stops(roll: float, pitch: float) -> None:
    r = check_tilt(roll, pitch)
    assert r.state == STATE_STOP and r.allowed_reach_mm == 0.0 and r.binding == "tilt"


@pytest.mark.parametrize("roll, pitch", [(math.nan, 0.0), (0.0, math.inf)])
def test_invalid_imu_stops(roll: float, pitch: float) -> None:
    r = check_tilt(roll, pitch)
    assert r.state == STATE_STOP and r.binding == "input"


def test_imu_error_is_conservative() -> None:
    kw = {"j1_capacity_nm": CAP_LOW}
    assert check_tilt(10.0, 0.0, **kw).allowed_reach_mm < check_tilt(10.0, 0.0, imu_error_deg=0.0, **kw).allowed_reach_mm


def test_lateral_tipover_margin_held_at_allowed_moment() -> None:
    """전도가 지배하는 경우 허용 모멘트에서 arm_check.tipover 마진 = 기준."""
    t = mass_budget.totals()
    r = check_tilt(15.0, 0.0, imu_error_deg=0.0, j1_capacity_nm=1e6, half_track=300.0)   # 측면 변이 지배하도록 좁힘
    assert r.binding == "tipover"
    from orchard_rover.tilt_limits import arm_base_z

    z = arm_base_z(t["arm_kg"], t["tool_kg"], mass_budget.fixed_kg())
    m = arm_check.tipover(base_mass=60.0, arm_mass=t["arm_kg"], tool=t["tool_kg"], half_track=300.0, slope_deg=15.0,
                          arm_base_z=z, arm_moment_nm=r.tipover_moment_nm)
    assert m["margin_slope"] == pytest.approx(TIPOVER_LIMIT)


def test_stop_when_allowed_reach_below_minimum() -> None:
    r = check_tilt(0.0, 15.0)      # 앞 내림 15° + IMU 1°: 전도 허용 모멘트가 작다
    assert r.state == STATE_STOP and r.binding == "tipover"
    assert r.tipover_moment_nm / mass_budget.moment_full() * r.full_reach_mm < MIN_REACH_MM


def test_stowed_robot_has_margin_at_stop_tilt() -> None:
    """정지 판정이 나도 팔 모멘트 0 에서 전도 마진은 기준 이상 (허용 모멘트 양수)."""
    assert check_tilt(0.0, 15.0).tipover_moment_nm > 0.0


def test_limit_state_with_low_j1_capacity() -> None:
    r = check_tilt(10.0, 0.0, j1_capacity_nm=CAP_LOW)
    assert r.state == STATE_LIMIT and r.binding == "j1"
    assert MIN_REACH_MM <= r.allowed_reach_mm < r.full_reach_mm


def test_current_j1_allows_full_lateral_reach_at_15deg() -> None:
    """J1 사이클로이드 1:45 (24 V 레일 48 N·m, 2026-11-06): 횡경사 15° (IMU 오차 포함) 까지 전 리치, J1 이 묶지 않는다."""
    r = check_tilt(15.0, 0.0)
    assert CAP_NOW == pytest.approx(48.0)
    assert r.state == STATE_OK
    assert r.j1_moment_nm >= mass_budget.moment_full()


def test_j1_slope_ratio_is_one_at_allowed_reach() -> None:
    r = check_tilt(15.0, 0.0, imu_error_deg=0.0, j1_capacity_nm=CAP_LOW)
    frac = r.allowed_reach_mm / r.full_reach_mm
    # j1_capacity_nm 는 순용량으로 쓰이므로 j1_slope_check 도 씰 마찰 0 으로 맞춘다 (2026-11-07 씰 항)
    assert arm_check.j1_slope_check(15.0, drive=arm_check.J1_PLANETARY_OLD,
                                    reach_frac=frac, seal_nm=0.0)["ratio"] == pytest.approx(1.0)


def test_pose_check_uses_actual_moment() -> None:
    """접은 자세는 툴 리치가 작아도 상완 모멘트가 남는다 → 실제 모멘트로 판정."""
    r = check_tilt(10.0, 0.0, pose=ArmPose(j2_deg=0.0, j3_deg=-120.0))
    assert r.pose_moment_nm == pytest.approx(abs(mass_budget.pose_moment(0.0, -120.0, 0.0)))
    assert r.pose_allowed == (r.pose_moment_nm <= r.allowed_moment_nm)
    assert check_tilt(10.0, 0.0, pose=ArmPose(), j1_capacity_nm=CAP_LOW).pose_allowed is False
    assert check_tilt(0.0, 0.0, pose=ArmPose()).pose_allowed is True
    assert check_tilt(30.0, 0.0, pose=ArmPose()).pose_allowed is False


def test_fixed_j1_mass_lowers_cg_only() -> None:
    """J1 고정부를 낮은 높이에 두면 전도 허용 모멘트가 늘고 (경사 모멘트 감소), 고정부 0 이면 기존 식과 같다."""
    from orchard_rover.tilt_limits import _tipover_moment

    t = mass_budget.totals()
    args = (1.0, 16.0, 60.0, t["arm_kg"], 3.0, 529.0)
    assert _tipover_moment(*args, fixed_kg=mass_budget.fixed_kg()) > _tipover_moment(*args)
    assert 0.0 < mass_budget.fixed_kg() < t["arm_kg"]


def test_module_has_no_ros_import() -> None:
    import orchard_rover.tilt_limits as tl

    with open(tl.__file__, encoding="utf-8") as f:
        src = f.read()
    assert "rclpy" not in src
