"""경사·전도 기반 팔 동작 제한 (WBS G10). ROS 의존 없는 순수 로직.

입력: IMU roll·pitch (REP-103: X 전방, Y 좌측, Z 상방, 오른손 회전. roll > 0 이면 +Y 쪽이 올라감,
pitch > 0 이면 앞이 내려감), 선택적으로 팔 자세.
출력: 허용 리치 또는 정지.

판정 (J1 방향은 언제든 바뀔 수 있으므로 모든 J1 방향의 최악으로 계산):
  전도   arm_check.tipover 식을 지지 사각형 네 변에 적용, 마진 TIPOVER_LIMIT (S8) 이상.
         구동체 CG 는 X=0, Z=450 가정 (tipover 기본값, F11 배치 후 교체). 팔 질량 중 J1 고정부는 J1_FIXED_Z_MM
  J1 토크  arm_check.j1_slope_check 와 같은 ×1.5 × M × sinθ 가 용량 이내 (D9)
  정지   측정 경사가 TILT_STOP_DEG 초과, 입력 이상(NaN), 또는 허용 리치가 MIN_REACH_MM 미만

허용 리치는 모멘트가 리치에 비례한다고 본 환산값이다. 팔을 접은 자세는 상완 모멘트가 남아 비례보다 클 수 있으므로
자세를 함께 주면 그 자세의 실제 모멘트로 pose_allowed 를 판정한다. 제어는 pose_allowed 를 따라야 한다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from orchard_rover import arm_check, mass_budget

TIPOVER_LIMIT = 1.5     # S8 (design-targets-qa.md, 잠정)
TILT_STOP_DEG = 15.0    # S6·S8 설계 경사 (확정/잠정, 초과 구간은 계산 근거 없음)
IMU_ERROR_DEG = 1.0     # G10 측정 기준 ±1° (잠정)
MIN_REACH_MM = 300.0    # 잠정: 툴 CG 300 mm 미만이면 작업 불가로 보고 정지 (운반 자세 T3 수준, 작업 정의 후 교체)
BASE_MASS_KG = 60.0     # 구동체 질량 가정 (SuspensionParams.robot_mass_kg 기본값, 94 kg 안은 76)
MOUNT_X_MM = 300.0      # J1 축 X (SuspensionParams.arm_mount_x)
ARM_BASE_Z_MM = 950.0   # 팔 질량 높이 (arm_check.tipover 기본값)
# J1 고정부 (질량 시트 body "rover": 베이스판·크로스롤러·사이클로이드·모터·마운트판) 의 CG 높이. 2026-11-06 J1 구동부를
# 크로스멤버 아래에 매달아 이 묶음이 10 kg 이 되었고, 950 에 두면 경사 모멘트를 과대평가한다. 값은 build_j1 부품 중심 ×
# 시트 질량 (구매품은 판매처 질량, 모터는 몸체 중심) 의 가중 평균 662 (잠정, 구매품 실측 J4 후 교체)
J1_FIXED_Z_MM = 662.0
HALF_LENGTH_MM = 450.0  # 전후 휠 접지 X (SuspensionParams.x_front)

STATE_OK, STATE_LIMIT, STATE_STOP = "OK", "LIMIT", "STOP"


@dataclass(frozen=True)
class ArmPose:
    j2_deg: float = 0.0
    j3_deg: float = 0.0
    j5_deg: float = 0.0


@dataclass(frozen=True)
class TiltLimit:
    state: str                      # OK 전 리치 허용 / LIMIT 리치 제한 / STOP 정지
    allowed_reach_mm: float         # J1 축 → 툴 CG 수평 거리, STOP 이면 0
    full_reach_mm: float
    allowed_moment_nm: float        # 팔 수평 모멘트 허용값, STOP 이면 0
    binding: str                    # none / tipover / j1 / tilt / input
    tilt_deg: float                 # 총 경사 (IMU 오차 포함)
    tipover_moment_nm: float
    j1_moment_nm: float
    pose_moment_nm: Optional[float] = None
    pose_allowed: Optional[bool] = None


def _adverse(angle: float, err: float) -> float:
    """측정값을 경사가 커지는 쪽으로 IMU 오차만큼 옮긴다."""
    return angle + math.copysign(err, angle) if angle != 0.0 else err


def arm_base_z(arm_mass: float, tool: float, fixed_kg: float) -> float:
    """팔 + 툴 질량의 등가 높이 mm (arm_check.tipover 의 arm_base_z): J1 고정부만 J1_FIXED_Z_MM."""
    return ((arm_mass - fixed_kg + tool) * ARM_BASE_Z_MM + fixed_kg * J1_FIXED_Z_MM) / (arm_mass + tool)


def _tipover_moment(roll_deg: float, pitch_deg: float, base_mass: float, arm_mass: float,
                    tool: float, half_track: float, fixed_kg: float = 0.0) -> float:
    """지지 사각형 네 변 중 팔 모멘트 허용값이 가장 작은 변의 값 N·m. 음수면 팔을 접어도 마진 미달.

    fixed_kg: arm_mass 중 J1 고정부 질량 (높이 J1_FIXED_Z_MM, 나머지 팔·툴은 ARM_BASE_Z_MM).
    """
    z_arm = arm_base_z(arm_mass, tool, fixed_kg)
    gx = math.sin(math.radians(pitch_deg))
    gy = -math.sin(math.radians(roll_deg)) * math.cos(math.radians(pitch_deg))
    gz = math.cos(math.radians(roll_deg)) * math.cos(math.radians(pitch_deg))
    mount_moment = (arm_mass + tool) * mass_budget.G * MOUNT_X_MM / 1000.0
    edges: List[Tuple[float, float, float]] = [     # (경사 성분, 변까지 거리, J1 축 오프셋 모멘트)
        (gy, half_track, 0.0), (-gy, half_track, 0.0),
        (gx, HALF_LENGTH_MM, mount_moment), (-gx, HALF_LENGTH_MM, -mount_moment),
    ]
    worst = math.inf
    for g, dist, offset in edges:
        alpha = math.degrees(math.atan2(g, gz))
        t = arm_check.tipover(base_mass=base_mass, arm_mass=arm_mass, tool=tool, half_track=dist,
                              arm_base_z=z_arm, slope_deg=alpha, arm_moment_nm=0.0)
        worst = min(worst, t["restoring"] / TIPOVER_LIMIT - t["slope_moment"] - offset)
    return worst


def check_tilt(roll_deg: float, pitch_deg: float, pose: Optional[ArmPose] = None,
               imu_error_deg: float = IMU_ERROR_DEG, j1_capacity_nm: Optional[float] = None,
               base_mass: float = BASE_MASS_KG, tool_kg: Optional[float] = None,
               half_track: Optional[float] = None) -> TiltLimit:
    """경사와 자세에서 허용 리치 또는 정지. j1_capacity_nm 기본값은 현재 사양 용량."""
    full_reach = mass_budget.reach_full()

    def stop(binding: str, tilt: float) -> TiltLimit:
        return TiltLimit(STATE_STOP, 0.0, full_reach, 0.0, binding, tilt, 0.0, 0.0,
                         None, False if pose is not None else None)

    if not (math.isfinite(roll_deg) and math.isfinite(pitch_deg)):
        return stop("input", math.nan)
    measured = math.degrees(math.acos(math.cos(math.radians(roll_deg)) * math.cos(math.radians(pitch_deg))))
    r, p = _adverse(roll_deg, imu_error_deg), _adverse(pitch_deg, imu_error_deg)
    tilt = math.degrees(math.acos(math.cos(math.radians(r)) * math.cos(math.radians(p))))
    if measured > TILT_STOP_DEG:
        return stop("tilt", tilt)

    if half_track is None:
        from orchard_rover.rocker_bogie_params import SuspensionParams
        half_track = SuspensionParams().derived["y_wheel_c"]
    totals = mass_budget.totals()
    tool = totals["tool_kg"] if tool_kg is None else tool_kg
    m_full = mass_budget.moment_full(tool)

    m_tip = _tipover_moment(r, p, base_mass, totals["arm_kg"], tool, half_track, mass_budget.fixed_kg())
    # 기본값은 씰 기동 마찰을 뺀 J1 용량 (arm_check.j1_slope_check 와 같음)
    cap = (arm_check.JOINT_DRIVES["J1"].capacity() - arm_check.seal_start_nm("J1")) if j1_capacity_nm is None \
        else j1_capacity_nm
    s = math.sin(math.radians(tilt))
    m_j1 = cap / (arm_check.DYN * s) if s > 0 else math.inf

    allowed = min(m_tip, m_j1)
    pose_moment = None if pose is None else abs(
        mass_budget.pose_moment(pose.j2_deg, pose.j3_deg, pose.j5_deg, tool))
    if allowed >= m_full:
        return TiltLimit(STATE_OK, full_reach, full_reach, allowed, "none", tilt, m_tip, m_j1,
                         pose_moment, None if pose is None else True)
    binding = "tipover" if m_tip <= m_j1 else "j1"
    reach = max(0.0, allowed) / m_full * full_reach
    if reach < MIN_REACH_MM:
        return TiltLimit(STATE_STOP, 0.0, full_reach, 0.0, binding, tilt, m_tip, m_j1,
                         pose_moment, False if pose is not None else None)
    return TiltLimit(STATE_LIMIT, reach, full_reach, allowed, binding, tilt, m_tip, m_j1, pose_moment,
                     None if pose is None else pose_moment <= allowed)
