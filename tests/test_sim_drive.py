"""G6: 주행 기본 시나리오가 하드웨어 없이 돌고 통과한다 (sim_drive.py)."""

from __future__ import annotations

import math

import pytest

from orchard_rover import sim_drive as sd
from orchard_rover import traction_check as tc


@pytest.mark.parametrize("scenario", sd.SCENARIOS, ids=lambda f: f.__name__)
def test_drive_scenario_passes(scenario) -> None:
    r = scenario()
    assert r.ok, {k: v for k, v in r.checks.items() if not v}


def test_stop_distance_matches_hand_calculation() -> None:
    """시뮬레이션 정지 거리 = traction_check.stopping_distance_m (같은 가정: 6WD, 구름 0, 접지 한계)."""
    from orchard_rover.drive_unit import gate_params

    p = gate_params()
    flat = sd.scenario_flat().stats["stop_m"]
    slope = sd.scenario_downhill_stop().stats["stop_m"]
    assert flat == pytest.approx(tc.stopping_distance_m(p), abs=0.02)
    assert slope == pytest.approx(tc.stopping_distance_m(p, downhill_deg=tc.S12_SLOPE_DEG), abs=0.02)


def test_attitude_on_slope() -> None:
    s = sd.DriveSim(sd.Ground(15.0, 0.0))
    assert s.attitude_deg() == pytest.approx((15.0, 0.0))
    s.yaw = math.radians(90.0)
    pitch, roll = s.attitude_deg()
    assert pitch == pytest.approx(0.0, abs=1e-9) and abs(roll) == pytest.approx(15.0)
    s = sd.DriveSim(sd.Ground(18.0, 0.0))
    assert not s.tilt_ok()          # 18° + IMU 1° 는 운반 자세 주행 한계 초과 (SF-05 제안)


def test_command_gate_blocks_without_drive_state() -> None:
    s = sd.DriveSim(sd.Ground(0.0))
    s.cmd = (1.0, 0.0)
    s.run(1.0)                       # IDLE: 주행 허가 없음
    assert s.sm.state.value == "IDLE" and s.x == 0.0
