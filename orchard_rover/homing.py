"""팔 원점 복귀 (WBS D10) — 센서, 순서, 복귀 동작이 충돌 없이 성립하는지 판정.

D10 QA: `검토` 원점 복귀 절차가 충돌 없이 성립, `측정` 반복 원점 오차 ±0.2° 이내.
관련: SF-10 위치 신뢰 상실 정지 (safety-functions.md), FMEA F-018·F-019·F-020, firmware `position_trust_ok`.
절차 문서: docs/arm-precision-homing.md.

센서 (제안, `잠정`, 품번 미선정 F4·D10):
- 모터단: 폐루프 드라이버 엔코더 (MKS 16384 /rev, J2 는 DMA882-CAN 외부 엔코더 여부 미확인). 상대값으로 본다.
- 출력단: 관절마다 단회전 절대 자기 엔코더 (14 bit, 0.022°). 링 자석을 출력 플랜지에, 센서를 고정부에 둔다.
  전원을 켜는 순간 출력각을 알므로 **찾기 동작 없이** 위치가 정해진다. 그래서 복귀 경로를 움직이기 전에 계획하고
  충돌 검사를 할 수 있다 (리밋 스위치를 찾아가는 방식은 위치를 모르는 채 움직여야 해서 검사할 수 없다).
- J1·J4·J6 (±180°, 꼬임 구간): 단회전 값만으로는 ±180° 를 넘은 과회전 (케이블 과꼬임) 을 구별 못 한다.
  반쪽 표시 홀 센서 (q > 0 에서 켜짐) 를 더해 후보 q = θ, θ ± 360 중 표시와 맞는 것을 고른다.

순서 (H0~H6, 문서 표와 같음):
  H0 전원 투입: 브레이크 체결 유지, DRV_EN 끔.
  H1 절대 각 읽기: resolve_angle (J1·J4·J6 반쪽 표시 포함). 한계 + 과회전 허용 밖 또는 표시 불일치면 수동 복구.
  H2 모터단 위치를 출력각으로 맞춤 (드라이버 위치 레지스터 = 출력각 × 감속비). 이때부터 SF-10 비교 시작.
  H3 부호·비 확인 조그: 관절마다 ±NUDGE_DEG 를 저속으로 (가능한 쪽만, nudge_plan). sign_ratio_check 로 판정 (F-020).
  H4 복귀 경로: plan_homing (정해진 순서 후보 → RRT-Connect → 수동). 경로 전 자세를 plan_arm.violations (margin 0) 로
     VERIFY_STEP_DEG 간격 검사. 걸리면 그 후보는 버린다.
  H5 저속 이동: 관절 속도 HOMING_SPEED_FRAC × 사양, 감시점 HOMING_TIP_M_S 이하 (homing_time_s).
  H6 도착 확인: 출력각이 목표 ±ARRIVE_TOL_DEG 안이면 원점 확인 (homed) → 정상 속도 허가 (SF-10).

목표 자세는 펌웨어 운반 자세 ORC_STOW_POSE_CDEG = T3 (사양서 기본 운반 자세, SRDF transport, 2026-11-13 T1 에서
바꿈) 다. T1_fold_fwd 는 비교용 후보로 남긴다 (T1 → T3 고정 경로도 검사함).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from orchard_rover import plan_arm as pa
from orchard_rover.arm_check import JOINT_DRIVES
from orchard_rover.tip_speed import JOINTS, peak_speed

# ---------------------------------------------------------------------------
# 센서와 판정 상수 (잠정)
# ---------------------------------------------------------------------------
OUTPUT_ENC_BITS = 14
OUTPUT_ENC_COUNT_DEG = 360.0 / 2 ** OUTPUT_ENC_BITS          # 0.022°
MOTOR_COUNTS_PER_REV = 16384                                # MKS (firmware-design.md 팔 지령 식)
TWIST_JOINTS = ("J1", "J4", "J6")                           # ±180°, 반쪽 표시 홀 센서
SECTOR_DEADBAND_DEG = 5.0                                   # 반쪽 표시 경계 (0°) 근처는 표시를 믿지 않는다
OVERRUN_DEG = 10.0                                          # 한계 밖 과회전 허용 (기계 정지 없음, 케이블 여유 안)
NUDGE_DEG = 2.0                                             # H3 부호 확인 조그
SIGN_RATIO_TOL = 0.15                                       # 모터단 환산각 / 출력각 허용 편차 (백래시·탄성 포함)
TRUST_DIFF_DEG = 1.0                                        # SF-10 모터단 ↔ 출력단 허용 차 (safety-functions.md 제안)
ARRIVE_TOL_DEG = 1.0                                        # firmware ORC_STOW_TOL_CDEG
VERIFY_STEP_DEG = 0.5                                       # 복귀 경로 검사 간격
HOMING_SPEED_FRAC = 0.2                                     # 사양 관절 속도의 20 %
HOMING_TIP_M_S = 0.25                                       # 감시점 속도 상한 (S4 의 절반, 잠정)
REPEAT_LIMIT_DEG = 0.2                                      # D10 측정 기준

# 원점 반복 오차 항 (출력단 절대 엔코더, ± deg, 잠정: 센서 품번 선정 뒤 데이터시트로 교체)
REPEAT_TERMS_DEG: Dict[str, Tuple[float, str]] = {
    "resolution": (OUTPUT_ENC_COUNT_DEG, "14 bit ±1 카운트"),
    "noise_hysteresis": (0.02, "자기 센서 잡음·히스테리시스 어림"),
    "temperature": (0.05, "−5~40 °C 자석·센서 온도 드리프트 어림 (오프셋은 교정)"),
    "mount_play": (0.02, "자석 링·센서 브라켓 체결 미끄럼 (접착 + 핀, 재조립 없을 때)"),
}

STOW_T1 = pa.as_vec({"J1": 0.0, "J2": 80.0, "J3": -120.0, "J4": 0.0, "J5": 60.0, "J6": 0.0})   # 예전 펌웨어 운반 자세
STOW_T3 = pa.as_vec(pa.TRANSPORT)                                                               # = ORC_STOW_POSE_CDEG
STOW_FW = STOW_T3                                                                               # 펌웨어 SF-08 기준
TARGETS = {"T1_fold_fwd": STOW_T1, "T3_transport": STOW_T3}
_IDX = {j: i for i, j in enumerate(JOINTS)}


@dataclass(frozen=True)
class JointSensors:
    joint: str
    motor_side: str
    output_side: str
    sector: str
    status: str = "잠정"


SENSORS: Tuple[JointSensors, ...] = tuple(
    JointSensors(j,
                 "DMA882-CAN 외부 엔코더 입력 (미확인)" if j == "J2" else "폐루프 드라이버 엔코더 16384 /rev (MKS)",
                 "단회전 절대 자기 엔코더 14 bit, 출력 플랜지 링 자석 (품번 미선정)",
                 "반쪽 표시 홀 센서 (q > 0)" if j in TWIST_JOINTS else "없음 (범위 < 360°)")
    for j in JOINTS)


# ---------------------------------------------------------------------------
# H1·H3 판정
# ---------------------------------------------------------------------------
def _wrap(deg: float) -> float:
    """(−180, 180] 로."""
    a = math.fmod(deg + 180.0, 360.0)
    a = a + 360.0 if a <= 0.0 else a
    return a - 180.0


def resolve_angle(joint: str, raw_deg: float, sector_positive: Optional[bool] = None) -> Tuple[Optional[float], str]:
    """출력단 단회전 값 → 관절각. 반환 (각, 사유). 각이 None 이면 수동 복구.

    후보 q = θ, θ ± 360 가운데 [하한 − OVERRUN, 상한 + OVERRUN] 안의 것. J1·J4·J6 은 반쪽 표시와 맞는 것을 고른다
    (|q| ≤ SECTOR_DEADBAND 면 표시를 보지 않는다). 후보가 한계 밖 (과회전) 이면 각은 돌려주되 사유 'overrun'.
    """
    lo, hi = pa.LIMITS[joint]
    th = _wrap(raw_deg)
    cands = [c for c in (th, th - 360.0, th + 360.0) if lo - OVERRUN_DEG - 1e-9 <= c <= hi + OVERRUN_DEG + 1e-9]
    if joint in TWIST_JOINTS:
        if sector_positive is None:
            return None, "sector_missing"
        ok = [c for c in cands if abs(c) <= SECTOR_DEADBAND_DEG or (c > 0.0) == sector_positive]
        if len(ok) != 1:
            return None, "sector_mismatch" if not ok else "ambiguous"
        q = ok[0]
    else:
        if len(cands) != 1:
            return None, "out_of_range" if not cands else "ambiguous"
        q = cands[0]
    if q < lo - 1e-9 or q > hi + 1e-9:
        return q, "overrun"
    return q, "ok"


def motor_counts_to_deg(joint: str, counts: float) -> float:
    """모터단 카운트 변화 → 출력각 deg (부호는 설정 그대로, firmware 식의 역)."""
    return counts * 360.0 / MOTOR_COUNTS_PER_REV / JOINT_DRIVES[joint].ratio


def sign_ratio_check(joint: str, motor_counts_delta: float, output_delta_deg: float) -> Tuple[bool, str]:
    """H3: 조그 동안 모터단 환산각과 출력단 변화가 같은 부호, 비 편차 SIGN_RATIO_TOL 이하, 차 TRUST_DIFF_DEG 이하."""
    m = motor_counts_to_deg(joint, motor_counts_delta)
    if abs(output_delta_deg) < 0.25 * NUDGE_DEG:
        return False, "no_output_motion"                    # 출력이 안 움직임: 커플링 풀림·브레이크 미해제
    if m * output_delta_deg <= 0.0:
        return False, "sign"                                # F-020 부호 반전
    if abs(m / output_delta_deg - 1.0) > SIGN_RATIO_TOL:
        return False, "ratio"                               # 감속비 설정 오류·미끄럼
    if abs(m - output_delta_deg) > TRUST_DIFF_DEG:
        return False, "trust"
    return True, "ok"


def repeatability_budget() -> Dict[str, float]:
    """D10 반복 원점 오차 어림 (출력단 절대 엔코더). 선형 합과 RSS, 기준 ±0.2°."""
    vals = [v for v, _ in REPEAT_TERMS_DEG.values()]
    lin, rss = sum(vals), math.sqrt(sum(v * v for v in vals))
    return {"linear_deg": lin, "rss_deg": rss, "limit_deg": REPEAT_LIMIT_DEG, "ok": lin <= REPEAT_LIMIT_DEG}


# ---------------------------------------------------------------------------
# H3·H4 동작 계획과 충돌 검사
# ---------------------------------------------------------------------------
def pose_ok(q: Sequence[float]) -> bool:
    """복귀 중 허용 자세: plan_arm.violations 와 같은 제약 (한계, 금지 구역 KF·KR + 툴, 지면, 차체 상자), 여유 0."""
    return not pa.violations(np.asarray(q, float), margin=0.0)


def segment_ok(a: np.ndarray, b: np.ndarray, step: float = VERIFY_STEP_DEG) -> bool:
    n = max(1, int(math.ceil(float(np.max(np.abs(b - a))) / step)))
    return all(pose_ok(a + (b - a) * k / n) for k in range(1, n + 1))


def nudge_plan(q0: Sequence[float]) -> Dict[str, List[float]]:
    """H3 조그 방향: 관절마다 ±NUDGE_DEG 중 경로 전체가 허용인 쪽 (둘 다면 둘 다, 없으면 빈 목록)."""
    q0 = np.asarray(q0, float)
    out: Dict[str, List[float]] = {}
    for j, i in _IDX.items():
        dirs = []
        for s in (+1.0, -1.0):
            q = q0.copy()
            q[i] += s * NUDGE_DEG
            if segment_ok(q0, q):
                dirs.append(s * NUDGE_DEG)
        out[j] = dirs
    return out


def _set(q: np.ndarray, joints: Sequence[str], goal: np.ndarray) -> np.ndarray:
    w = q.copy()
    for j in joints:
        w[_IDX[j]] = goal[_IDX[j]]
    return w


def candidate_orders(q0: np.ndarray, goal: np.ndarray) -> Dict[str, List[np.ndarray]]:
    """정해진 순서 후보 (앞에서부터 시도). 각 후보는 관절 공간 직선 경유점 목록.

    direct           전 관절 동시 직선 보간
    lift_fold        J2 를 max(현재, 목표) 로 올림 → J3 접기 → 손목 (J4·J6·J5) → J1 → J2
    wrist_first      손목 롤 J4·J6 → J5 → J2 올림 → J3 → J1 → J2
    lift_wrist_fold  J2 올림 → 손목 → J3 → J1 → J2
    wrist_then_direct 손목 롤 → J5 → 나머지 동시
    """
    lift = q0.copy()
    lift[_IDX["J2"]] = max(q0[_IDX["J2"]], goal[_IDX["J2"]])
    out: Dict[str, List[np.ndarray]] = {"direct": [goal]}
    w1 = _set(lift, ["J3"], goal)
    w2 = _set(w1, ["J4", "J6", "J5"], goal)
    out["lift_fold"] = [lift, w1, w2, _set(w2, ["J1"], goal), goal]
    v1 = _set(q0, ["J4", "J6"], goal)
    v2 = _set(v1, ["J5"], goal)
    v3 = v2.copy()
    v3[_IDX["J2"]] = max(v2[_IDX["J2"]], goal[_IDX["J2"]])
    v4 = _set(v3, ["J3"], goal)
    out["wrist_first"] = [v1, v2, v3, v4, _set(v4, ["J1"], goal), goal]
    u2 = _set(lift, ["J4", "J6", "J5"], goal)
    u3 = _set(u2, ["J3"], goal)
    out["lift_wrist_fold"] = [lift, u2, u3, _set(u3, ["J1"], goal), goal]
    out["wrist_then_direct"] = [v1, v2, goal]
    return out


@dataclass
class HomingPlan:
    start: np.ndarray
    goal: np.ndarray
    method: str                         # 후보 이름 | rrt | manual
    path: List[np.ndarray] = field(default_factory=list)
    reason: str = ""

    @property
    def ok(self) -> bool:
        return self.method != "manual"


def _dedupe(path: List[np.ndarray]) -> List[np.ndarray]:
    out = [path[0]]
    for p in path[1:]:
        if np.max(np.abs(p - out[-1])) > 1e-9:
            out.append(p)
    return out


def plan_homing(q0: Sequence[float], goal: Sequence[float] = STOW_FW, seed: int = 0) -> HomingPlan:
    """H4: 시작 자세에서 목표까지 충돌 없는 저속 경로. 정해진 순서 → RRT-Connect (plan_arm, 씨앗 고정) → 수동.

    시작 자세가 허용이 아니면 (금지 구역 안, 지면·차체 상자 안, 한계 밖) 자동 복귀하지 않는다 (manual).
    """
    q0, goal = np.asarray(q0, float), np.asarray(goal, float)
    v = pa.violations(q0, margin=0.0)
    if v:
        return HomingPlan(q0, goal, "manual", [q0], "start:" + ",".join(v))
    if not pose_ok(goal):
        return HomingPlan(q0, goal, "manual", [q0], "goal_invalid")
    for name, wps in candidate_orders(q0, goal).items():
        path = _dedupe([q0] + wps)
        if all(segment_ok(a, b) for a, b in zip(path[:-1], path[1:])):
            return HomingPlan(q0, goal, name, path)
    rrt = pa.rrt_connect(q0, goal, seed=seed)
    if rrt is not None:
        path = _dedupe(pa.shortcut(rrt, seed))
        if all(segment_ok(a, b) for a, b in zip(path[:-1], path[1:])):
            return HomingPlan(q0, goal, "rrt", path)
    return HomingPlan(q0, goal, "manual", [q0], "no_path")


def verify(plan: HomingPlan, step: float = VERIFY_STEP_DEG) -> Dict[str, float]:
    """경로를 step 간격으로 다시 검사: 금지 자세 수 (0 이어야 함), 금지 구역 경계 여유 최솟값, 끝점 오차."""
    if not plan.ok:
        return {"poses": 0, "violations": 0, "min_kf_deg": math.nan, "min_kr_mm": math.nan, "end_err_deg": math.nan}
    dense = pa.densify(plan.path, step)
    bad = sum(1 for q in dense if not pose_ok(q))
    kf, kr = math.inf, math.inf
    for q in dense:
        zone, c = pa.keep_out_clearance(q)
        if zone == "KF":
            kf = min(kf, c)
        else:
            kr = min(kr, c)
    return {"poses": len(dense), "violations": bad, "min_kf_deg": kf, "min_kr_mm": kr,
            "end_err_deg": float(np.max(np.abs(dense[-1] - plan.goal)))}


def homing_time_s(plan: HomingPlan, samples: int = 8) -> float:
    """H5 저속 이동 시간: 관절 속도 HOMING_SPEED_FRAC × 사양, 감시점 HOMING_TIP_M_S."""
    vmax = HOMING_SPEED_FRAC * np.array([JOINT_DRIVES[j].speed_deg_s for j in JOINTS])
    t = 0.0
    for a, b in zip(plan.path[:-1], plan.path[1:]):
        d = b - a
        t_joint = float(np.max(np.abs(d) / vmax))
        t_tip = max(peak_speed(list(a + d * s), list(d)) for s in np.linspace(0.0, 1.0, samples)) / HOMING_TIP_M_S
        t += max(t_joint, t_tip)
    return t


def arrived(q_meas: Sequence[float], goal: Sequence[float] = STOW_FW) -> bool:
    """H6: 출력단 각이 목표 ±ARRIVE_TOL_DEG 안."""
    return bool(np.all(np.abs(np.asarray(q_meas, float) - np.asarray(goal, float)) <= ARRIVE_TOL_DEG + 1e-9))


# ---------------------------------------------------------------------------
# 시작 자세 표본과 집계
# ---------------------------------------------------------------------------
def start_poses(n_random: int = 120, seed: int = 2026) -> Dict[str, np.ndarray]:
    """복귀 시작 자세 표본: 이름 있는 자세, 대표 작업 목표와 접근점, 운반 자세 후보, 씨앗 고정 무작위 허용 자세."""
    from orchard_rover.transport_check import CANDIDATES
    out: Dict[str, np.ndarray] = {k: v.copy() for k, v in pa.NAMED_POSES.items()}
    for k, v in CANDIDATES.items():
        out[f"transport:{k}"] = pa.as_vec(v)
    for t in pa.TARGETS:
        q = t.q()
        if q is not None:
            out[f"target:{t.name}"] = q
        qa = t.q(t.approach_mm())
        if qa is not None:
            out[f"approach:{t.name}"] = qa
    rng = np.random.default_rng(seed)
    k = 0
    while k < n_random:
        q = rng.uniform(pa.LO, pa.HI)
        if pose_ok(q):
            out[f"random:{k:03d}"] = q
            k += 1
    return {n: q for n, q in out.items() if pose_ok(q)}


def coverage(goal: Sequence[float] = STOW_FW, n_random: int = 120, seed: int = 2026) -> Dict[str, object]:
    """표본 시작 자세 전부에서 복귀 계획·검사. ok 비율, 방법별 수, 금지 자세 진입 합, 최장 시간."""
    starts = start_poses(n_random, seed)
    methods: Dict[str, int] = {}
    fails: List[str] = []
    viol, t_max = 0, 0.0
    for name, q in starts.items():
        p = plan_homing(q, goal)
        methods[p.method] = methods.get(p.method, 0) + 1
        if not p.ok:
            fails.append(name)
            continue
        viol += verify(p)["violations"]
        t_max = max(t_max, homing_time_s(p))
    n = len(starts)
    return {"starts": n, "planned": n - len(fails), "rate": (n - len(fails)) / n if n else 0.0,
            "methods": methods, "failures": fails, "violations": viol, "max_time_s": t_max}


def report(n_random: int = 120) -> str:
    lines = ["D10 원점 복귀 판정"]
    r = repeatability_budget()
    lines.append(f"반복 원점 오차 어림: 선형 ±{r['linear_deg']:.3f}°, RSS ±{r['rss_deg']:.3f}° (기준 ±{r['limit_deg']}°)")
    for name, goal in TARGETS.items():
        c = coverage(goal, n_random)
        lines.append(f"{name}: 시작 {c['starts']} 자세, 계획 {c['planned']} ({100 * c['rate']:.1f} %), 방법 {c['methods']}, "
                     f"금지 자세 진입 {c['violations']}, 최장 {c['max_time_s']:.0f} s")
    p = plan_homing(STOW_T1, STOW_T3)
    lines.append(f"T1 → T3 고정 경로: {p.method}, 금지 자세 {verify(p)['violations']}, {homing_time_s(p):.0f} s")
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
