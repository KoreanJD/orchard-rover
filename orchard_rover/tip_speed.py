"""팔 끝 속도 제한 (S4, WBS G4·G5). ROS 의존 없는 순수 로직.

입력: 관절 각도와 관절 속도 지령 (J1~J6, deg, deg/s).
출력: 팔에서 가장 빠른 점이 S4 이내가 되도록 줄인 관절 속도 지령.

관절 지령 전체를 같은 비율로 줄인다. 관절별로 자르면 툴이 움직이는 방향이 바뀌어
조작자가 의도하지 않은 경로로 간다. 먼저 관절별 최고 속도(arm_check.JOINT_DRIVES),
그다음 끝 속도를 적용한다.

J1 처럼 관절 최고 속도만으로는 S4 를 지킬 수 없는 관절도 이 제한을 통과하면 자세에 맞춰
자동으로 느려진다 (완전 전개 + 툴에서 J1 약 24°/s).

이 제한은 동작 목표(S4)를 위한 것이고 안전 기능이 아니다. SBC 의 일반 프로세스에서 돌기 때문에
소프트웨어 고장 시 속도를 보장하지 못한다. 위험 감소를 이 제한에 의존하지 않는다.

한계:
- 툴 끝은 J6 축 위로 가정한다. 축에서 벗어난 툴이면 J6 회전도 끝 속도를 만든다 (H5 에서 재확인).
- 차체 주행 속도는 더하지 않는다. S9 에 따라 팔 전개 중 주행은 금지다.
- 속도만 제한한다. 가속도와 추종 오차로 인한 순간 초과는 J6 측정에서 확인한다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import product
from typing import Dict, List, Sequence, Tuple

import numpy as np

from orchard_rover.arm_check import JOINT_DRIVES
from orchard_rover.arm_workspace import L_FORE, L_UPPER, L_WRIST, TOOL_LEN

TIP_SPEED_LIMIT_M_S = 0.5   # S4 (design-targets-qa.md, 확정)
ROUNDING_GUARD = 1.0 - 1e-9
JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6")
STATE_OK, STATE_LIMIT, STATE_STOP = "OK", "LIMIT", "STOP"

_X, _Y, _Z = np.eye(3)
# 관절 축은 urdf_export 와 같다: J1 +Z, J2·J3·J5 −Y (양수 = 들어 올림), J4·J6 +X
_AXES = (_Z, -_Y, -_Y, _X, -_Y, _X)


@dataclass(frozen=True)
class SpeedLimit:
    state: str                      # OK 그대로 / LIMIT 줄임 / STOP 입력 이상으로 0
    joint_deg_s: Tuple[float, ...]  # 내보낼 관절 속도
    scale: float                    # 지령 대비 비율
    peak_m_s: float                 # 제한 후 가장 빠른 점의 속도
    requested_peak_m_s: float       # 지령 그대로일 때 가장 빠른 점의 속도, 입력 이상이면 inf
    binding: str                    # none / joint / tip / input


def _rotation(axis: np.ndarray, deg: float) -> np.ndarray:
    """축 둘레 회전 행렬 (Rodrigues)."""
    a = math.radians(deg)
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + math.sin(a) * k + (1.0 - math.cos(a)) * k @ k


def _chain(q_deg: Sequence[float], tool_mm: float) -> Tuple[List[np.ndarray], List[np.ndarray], Dict[str, Tuple[np.ndarray, int]]]:
    """J2 축 원점 기준 (m). 관절 축(세계), 축 위 점, 감시점 {이름: (위치, 영향 주는 관절 수)}."""
    rot = np.eye(3)
    pos = np.zeros(3)
    axes: List[np.ndarray] = []
    origins: List[np.ndarray] = []

    def joint(index: int) -> None:
        nonlocal rot
        axes.append(rot @ _AXES[index])
        origins.append(pos.copy())
        rot = rot @ _rotation(_AXES[index], q_deg[index])

    joint(0)
    joint(1)
    pos = pos + rot @ (_X * L_UPPER / 1000.0)
    elbow = pos.copy()
    joint(2)
    joint(3)
    pos = pos + rot @ (_X * L_FORE / 1000.0)
    wrist = pos.copy()
    joint(4)
    joint(5)
    pos = pos + rot @ (_X * L_WRIST / 1000.0)
    flange = pos.copy()
    tip = flange + rot @ (_X * tool_mm / 1000.0)
    return axes, origins, {"elbow": (elbow, 2), "wrist": (wrist, 4), "flange": (flange, 6), "tip": (tip, 6)}


def point_positions(q_deg: Sequence[float], tool_mm: float = TOOL_LEN) -> Dict[str, np.ndarray]:
    """감시점 위치 (m, J2 축 원점 기준)."""
    return {name: p for name, (p, _) in _chain(q_deg, tool_mm)[2].items()}


def point_speeds(q_deg: Sequence[float], qdot_deg_s: Sequence[float], tool_mm: float = TOOL_LEN) -> Dict[str, float]:
    """감시점 속도 크기 (m/s)."""
    axes, origins, points = _chain(q_deg, tool_mm)
    rates = np.radians(np.asarray(qdot_deg_s, dtype=float))
    out: Dict[str, float] = {}
    for name, (p, n_joints) in points.items():
        v = sum((rates[i] * np.cross(axes[i], p - origins[i]) for i in range(n_joints)), np.zeros(3))
        out[name] = float(np.linalg.norm(v))
    return out


def peak_speed(q_deg: Sequence[float], qdot_deg_s: Sequence[float], tool_mm: float = TOOL_LEN) -> float:
    """가장 빠른 감시점의 속도 (m/s)."""
    return max(point_speeds(q_deg, qdot_deg_s, tool_mm).values())


def _valid(values: Sequence[float]) -> bool:
    return len(values) == len(JOINTS) and all(math.isfinite(v) for v in values)


def limit_joint_speeds(q_deg: Sequence[float], qdot_deg_s: Sequence[float],
                       limit_m_s: float = TIP_SPEED_LIMIT_M_S, tool_mm: float = TOOL_LEN) -> SpeedLimit:
    """관절 속도 지령을 관절 최고 속도와 끝 속도 안으로 줄인다. 입력 이상이면 정지."""
    if not (_valid(q_deg) and _valid(qdot_deg_s)
            and math.isfinite(limit_m_s) and limit_m_s > 0 and math.isfinite(tool_mm) and tool_mm >= 0):
        return SpeedLimit(STATE_STOP, (0.0,) * len(JOINTS), 0.0, 0.0, math.inf, "input")

    requested = peak_speed(q_deg, qdot_deg_s, tool_mm)
    joint_scale = min(1.0, *(JOINT_DRIVES[j].speed_deg_s / abs(v) for j, v in zip(JOINTS, qdot_deg_s) if v != 0.0)) \
        if any(v != 0.0 for v in qdot_deg_s) else 1.0
    after_joint = requested * joint_scale
    tip_scale = 1.0 if after_joint <= limit_m_s else limit_m_s / after_joint * ROUNDING_GUARD
    scale = joint_scale * tip_scale
    binding = "tip" if tip_scale < 1.0 else "joint" if joint_scale < 1.0 else "none"
    limited = tuple(float(v) * scale for v in qdot_deg_s)
    return SpeedLimit(STATE_OK if scale == 1.0 else STATE_LIMIT, limited, scale,
                      requested * scale, requested, binding)


def worst_case(tool_mm: float = TOOL_LEN) -> Dict[str, float]:
    """가동 범위 격자와 관절 최고 속도의 부호 조합에서 제한 전후 최대 속도 (게이트용)."""
    # J1·J6 각도는 속도 크기에 영향이 없어 0 으로 둔다.
    grid = product(np.linspace(-20, 90, 5), np.linspace(-120, 120, 5), (-90.0, 0.0, 90.0), np.linspace(-110, 110, 5))
    top = [JOINT_DRIVES[j].speed_deg_s for j in JOINTS[:5]]
    before = after = 0.0
    for j2, j3, j4, j5 in grid:
        q = (0.0, j2, j3, j4, j5, 0.0)
        for signs in product((1.0, -1.0), repeat=5):
            result = limit_joint_speeds(q, [s * t for s, t in zip(signs, top)] + [0.0], tool_mm=tool_mm)
            before = max(before, result.requested_peak_m_s)
            after = max(after, result.peak_m_s)
    return {"unlimited_m_s": before, "limited_m_s": after}
