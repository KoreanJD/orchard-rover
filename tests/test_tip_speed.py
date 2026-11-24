"""팔 끝 속도 제한 (S4): 기구학 검증과 제한 동작."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from orchard_rover.arm_check import JOINT_DRIVES
from orchard_rover.tip_speed import (JOINTS, STATE_LIMIT, STATE_OK, STATE_STOP, TIP_SPEED_LIMIT_M_S,
                                     limit_joint_speeds, peak_speed, point_positions, point_speeds, worst_case)

URDF = Path(__file__).resolve().parents[1] / "output" / "urdf" / "orchard_rover_description" / "urdf" / "orchard_rover.urdf"
EXTENDED = (0.0,) * 6
T3 = (180.0, 60.0, -120.0, 0.0, 60.0, 0.0)
RNG_POSES = [(35.0, 40.0, -70.0, 50.0, 80.0, 20.0), (-120.0, 10.0, 95.0, -140.0, -60.0, 0.0),
             (170.0, 75.0, -110.0, 90.0, 100.0, -90.0)]


def _rotation(axis, deg):
    a = math.radians(deg)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k


def _urdf_flange(q):
    """URDF 관절 원점과 축으로 플랜지 위치 (m)."""
    root = ET.parse(URDF).getroot()
    joints = {j.get("name"): j for j in root.findall("joint")}
    rot, pos = np.eye(3), np.zeros(3)
    for name, angle in zip(JOINTS, q):
        joint = joints[name]
        pos = pos + rot @ np.array([float(v) for v in joint.find("origin").get("xyz").split()])
        rot = rot @ _rotation([float(v) for v in joint.find("axis").get("xyz").split()], angle)
    return pos


@pytest.mark.parametrize("q", [EXTENDED, T3, *RNG_POSES])
def test_kinematics_match_urdf(q) -> None:
    """이 모듈의 기구학 = URDF (J1·J2 원점이 같으므로 첫 원점만 빼면 된다)."""
    origin = _urdf_flange((0.0,) * 6) - np.array([1.05, 0.0, 0.0])
    assert point_positions(q)["flange"] == pytest.approx(_urdf_flange(q) - origin, abs=1e-6)


@pytest.mark.parametrize("q", RNG_POSES)
def test_speed_matches_numeric_derivative(q) -> None:
    """야코비안 속도 = 위치의 수치 미분. 관절 축 부호 오류를 잡는다."""
    qdot = np.array([12.0, -9.0, 15.0, -30.0, 20.0, 25.0])
    dt = 1e-5
    ahead = point_positions(np.array(q) + qdot * dt)
    back = point_positions(np.array(q) - qdot * dt)
    speeds = point_speeds(q, qdot)
    for name in speeds:
        assert speeds[name] == pytest.approx(np.linalg.norm((ahead[name] - back[name]) / (2 * dt)), rel=1e-5)


def test_single_joint_hand_values() -> None:
    """손계산: 전개 자세 플랜지 반경 1.05 m, 툴 끝 1.20 m, 팔꿈치 0.5 m."""
    j2 = [0.0, 27.0, 0.0, 0.0, 0.0, 0.0]
    speeds = point_speeds(EXTENDED, j2)
    assert speeds["flange"] == pytest.approx(math.radians(27) * 1.05)
    assert speeds["tip"] == pytest.approx(math.radians(27) * 1.20)
    assert speeds["elbow"] == pytest.approx(math.radians(27) * 0.50)


def test_rolls_do_not_move_tip_on_axis() -> None:
    """J6 은 툴 끝이 축 위라 움직이지 않고, J4 는 J5 를 꺾었을 때만 툴 끝을 움직인다."""
    assert point_speeds(EXTENDED, [0, 0, 0, 0, 0, 60.0])["tip"] == pytest.approx(0.0)
    assert point_speeds(EXTENDED, [0, 0, 0, 45.0, 0, 0])["tip"] == pytest.approx(0.0)
    bent = (0.0, 0.0, 0.0, 0.0, 90.0, 0.0)
    assert point_speeds(bent, [0, 0, 0, 45.0, 0, 0])["tip"] == pytest.approx(math.radians(45) * 0.278)


def test_j1_extended_slows_to_s4() -> None:
    """J1 45°/s 를 그대로 쓰면 0.94 m/s. 제한 후 약 23.9°/s 로 S4 이내."""
    result = limit_joint_speeds(EXTENDED, [45.0, 0, 0, 0, 0, 0])
    assert result.state == STATE_LIMIT and result.binding == "tip"
    assert result.requested_peak_m_s == pytest.approx(math.radians(45) * 1.2)
    assert result.joint_deg_s[0] == pytest.approx(23.873, abs=0.01)
    assert result.peak_m_s <= TIP_SPEED_LIMIT_M_S


def test_folded_j1_speed() -> None:
    """운반 자세 T3: 플랜지 반경 약 0.59 m. 툴 없이는 J1 45°/s 유지, 툴을 달면 약 39°/s."""
    no_tool = limit_joint_speeds(T3, [45.0, 0, 0, 0, 0, 0], tool_mm=0.0)
    assert no_tool.state == STATE_OK and no_tool.joint_deg_s[0] == 45.0
    with_tool = limit_joint_speeds(T3, [45.0, 0, 0, 0, 0, 0])
    assert with_tool.state == STATE_LIMIT
    assert with_tool.joint_deg_s[0] == pytest.approx(38.8, abs=0.2)


def test_scaling_keeps_direction() -> None:
    """같은 비율로 줄이므로 관절 지령 비가 유지된다."""
    cmd = [45.0, 25.0, -30.0, 40.0, 40.0, 5.0]
    result = limit_joint_speeds(RNG_POSES[0], cmd)
    assert result.binding == "tip" and result.scale < 1.0
    assert np.array(result.joint_deg_s) / np.array(cmd) == pytest.approx(result.scale)


def test_joint_limit_applied_first() -> None:
    """J2 최고 속도 초과 지령은 끝 속도가 낮아도 줄인다."""
    bent_low = (0.0, 90.0, -120.0, 0.0, 0.0, 0.0)
    result = limit_joint_speeds(bent_low, [0.0, 54.0, 0.0, 0.0, 0.0, 0.0], tool_mm=0.0)
    assert abs(result.joint_deg_s[1]) <= JOINT_DRIVES["J2"].speed_deg_s
    assert result.scale < 1.0


def test_slow_command_passes_unchanged() -> None:
    cmd = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
    result = limit_joint_speeds(EXTENDED, cmd)
    assert result.state == STATE_OK and result.binding == "none"
    assert result.joint_deg_s == tuple(cmd)


def test_zero_command_is_ok() -> None:
    result = limit_joint_speeds(EXTENDED, [0.0] * 6)
    assert result.state == STATE_OK and result.peak_m_s == 0.0


@pytest.mark.parametrize("q, qdot, limit", [
    ((math.nan, 0, 0, 0, 0, 0), [1.0] * 6, 0.5),
    (EXTENDED, [math.inf, 0, 0, 0, 0, 0], 0.5),
    (EXTENDED, [1.0] * 5, 0.5),
    (EXTENDED, [1.0] * 6, 0.0),
    (EXTENDED, [1.0] * 6, math.nan),
])
def test_bad_input_stops(q, qdot, limit) -> None:
    """입력을 믿을 수 없으면 지령을 내보내지 않는다."""
    result = limit_joint_speeds(q, qdot, limit_m_s=limit)
    assert result.state == STATE_STOP and result.binding == "input"
    assert result.joint_deg_s == (0.0,) * 6


def test_worst_case_within_s4() -> None:
    """가동 범위 격자의 모든 최고 속도 조합이 제한 후 S4 이내."""
    worst = worst_case()
    assert worst["unlimited_m_s"] > TIP_SPEED_LIMIT_M_S
    assert worst["limited_m_s"] <= TIP_SPEED_LIMIT_M_S


def test_peak_is_never_below_tip() -> None:
    assert peak_speed(RNG_POSES[1], [5.0] * 6) >= point_speeds(RNG_POSES[1], [5.0] * 6)["tip"]
