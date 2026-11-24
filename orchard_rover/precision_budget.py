"""팔 끝 위치 정밀도 예산 (WBS D12, S15) — 백래시 + 처짐 + 나머지 항을 툴 끝 오차로 합한다.

S15: 툴 끝 위치, 비전 보정 전 반복 ±5 mm (`잠정`, design-targets-qa.md 1절).
D12 QA `자동`: 처짐과 백래시 합이 S15 이내. `측정`: J6 에서 반복 정밀도 확인 (V-S15, J6).

모델 (모두 작은 각 근사, 단위 mm·arcmin):
- 관절 i 의 각 오차 δ_i 가 툴 끝에 만드는 변위 = |축_i × (툴 끝 − 축 위 점)| · δ_i = 레버_i · δ_i.
  축과 점은 tip_speed._chain (urdf_export 와 같은 축·부호) 에서 얻는다.
- 백래시 b 는 하중이 뒤집힐 때 출력이 b 만큼 오간다. 같은 자세를 양방향에서 다시 찾으면 끝 위치가
  레버 · b 만큼 퍼지므로 반폭 (±) 은 레버 · b / 2 다.
- 처짐: arm_check.tip_deflection (링크 캔틸레버, 툴 3 kg, 수평 전개) 을 툴 끝 레버까지 기울기로 연장하고,
  J1 브라켓 면외 휨 (arm_check.plate_strength J1_bracket tip_mm) 을 더한다. 같은 자세·같은 하중이면 반복되는
  값이지만 비전 보정 전 오차로 그대로 넣는다 (보수). 자세와 무관하게 수평 전개 값을 쓴다 (최악).
- 모터단 위치 유지: 폐루프 드라이버 ±POSITION_HOLD_COUNTS 카운트 (16384 /rev) ÷ 감속비.
- 열: Al 링크 길이 (J2 축 → 툴 끝) × α × ΔT.

합: 판정은 선형 합 (최악, 모든 관절이 동시에 같은 쪽). 참고로 RSS 도 낸다.
경우:
- "budget": 백래시 값은 arm_check.JOINT_DRIVES[j].backlash_deg. 0 (미확인) 인 사이클로이드 J1~J3 은
  D7 합격 상한 10 arcmin 을 넣는다. J2 는 유성 전단 백래시 / 50 을 더한다.
- "design": J1~J3 을 reducer-design 3절 치형 수정 0.03 의 어림 2 arcmin 으로.
- preload: 중력이 늘 한쪽 치면을 누르는 관절 (J2·J3·J5) 의 백래시를 뺀 참고값. 중력 토크가 0 을 지나는 자세
  (J2 가스 스프링 과보상 구간, 툴이 수직인 J5) 에서는 성립하지 않는다.
- iso9283: 같은 방향 접근 반복 (ISO 9283 방식) 이면 백래시·처짐은 반복되는 성분이라 빠지고 위치 유지·열만 남는다.

빠진 항 (미확인, 문서 docs/arm-precision-homing.md 에 적음): 감속기 비틀림 강성 (하중 변화가 있을 때만),
출력 베어링·크로스롤러 틸팅 강성, 차체 서스펜션 자세 변화 (비전 보정 대상), 원점 오차 (전원 재투입 사이, D10).
"""

from __future__ import annotations

import math
from typing import Dict, Iterable, Mapping, Optional, Sequence, Tuple

import numpy as np

from orchard_rover import tip_speed as ts
from orchard_rover.arm_check import JOINT_DRIVES, plate_strength, tip_deflection
from orchard_rover.arm_workspace import L_FORE, L_UPPER, L_WRIST

JOINTS = ts.JOINTS
S15_MM = 5.0                      # S15 반복 ±5 mm (design-targets-qa.md, 잠정 목표값)
TOOL_TIP_MM = 337.0               # ISO 플랜지 면 → 가위 날 끝 (motion_check.TOOL_LEN = tool_module 값)
TIP_RADIAL_MM = 0.0               # 날 끝의 J6 축 편심. tip_speed 와 같이 축 위로 가정 (H5 툴 실측 후 교체, 잠정)

CYCLOID = ("J1", "J2", "J3")
D7_BACKLASH_ARCMIN = 4.0          # D7·T1-07 검수 상한 (사이클로이드 J1~J3). 2026-11-18 사용자 결정: D12 배분을 구매·검수 사양으로
PREVIOUS_D7_ARCMIN = 10.0         # 2026-11-18 이전 D7 상한 (기록용 비교)
CYCLOID_DESIGN_ARCMIN = 2.0       # reducer-design.md 3절: 치형 등거리 수정 0.03 → 약 2 arcmin (잠정)
J2_PRESTAGE_ARCMIN = 20.0         # TQEG23-G5-D10 백래시 미기재 → 일반 1단 유성 어림 (잠정). 출력에서 ÷ 50
J2_CYCLOID_RATIO = 50.0
GRAVITY_PRELOADED = ("J2", "J3", "J5")

MOTOR_COUNTS_PER_REV = 16384      # MKS 폐루프 드라이버 엔코더 (firmware-design.md 팔 지령 식)
POSITION_HOLD_COUNTS = 2          # 정지 위치 유지 오차 ± 카운트 (잠정, F4 드라이버 시험으로 교체)
AL_ALPHA_PER_K = 23.1e-6          # Al 6061 선팽창 계수
SESSION_DELTA_T_K = 10.0          # 한 작업 중 링크 온도 변화 (잠정, S17 범위 안 일교차 일부)

PRELOAD_CASES = {"none": (), "gravity": GRAVITY_PRELOADED}


def _arcmin_to_rad(a: float) -> float:
    return math.radians(a / 60.0)


def backlash_arcmin(case: str = "budget", override: Optional[Mapping[str, float]] = None) -> Dict[str, float]:
    """관절별 출력 백래시 arcmin.

    budget: JointDrive.backlash_deg (T1-07 실측값이 들어가면 그 값). 0 인 사이클로이드는 D7 검수 상한 4 arcmin.
    design: 사이클로이드 J1~J3 을 설계 어림 2 arcmin 으로 (나머지는 budget 과 같음).
    J2 는 두 경우 모두 유성 전단 백래시 / 50 을 더한다. override 는 마지막에 덮어쓴다 (전단 몫 포함한 출력 값).
    """
    if case not in ("budget", "design"):
        raise ValueError(case)
    out: Dict[str, float] = {}
    for j in JOINTS:
        b = JOINT_DRIVES[j].backlash_deg * 60.0
        if j in CYCLOID and (b == 0.0 or case == "design"):
            b = D7_BACKLASH_ARCMIN if case == "budget" else CYCLOID_DESIGN_ARCMIN
        if j == "J2":
            b += J2_PRESTAGE_ARCMIN / J2_CYCLOID_RATIO
        out[j] = b
    if override:
        out.update(override)
    return out


def tip_levers_mm(q_deg: Sequence[float], tool_mm: float = TOOL_TIP_MM,
                  tip_radial_mm: float = TIP_RADIAL_MM) -> Dict[str, float]:
    """관절별 툴 끝 레버 mm: 관절 1 rad 회전이 툴 끝을 옮기는 거리 |축 × (끝 − 축 위 점)|.

    tip_radial_mm 은 J6 축에서 벗어난 날 끝 편심으로 J6 레버의 하한을 준다 (축 위면 0)."""
    axes, origins, pts = ts._chain(list(q_deg), tool_mm)
    tip = pts["tip"][0]
    out = {j: float(np.linalg.norm(np.cross(axes[i], tip - origins[i]))) * 1000.0 for i, j in enumerate(JOINTS)}
    out["J6"] = max(out["J6"], tip_radial_mm)
    return out


def link_deflection_mm(tool_mm: float = TOOL_TIP_MM) -> Dict[str, float]:
    """링크 처짐을 툴 끝까지 (arm_check.tip_deflection 연장) + J1 브라켓 면외 휨. 수평 전개, 툴 3 kg.

    tip_deflection 의 tip_total 은 팔꿈치에서 l_f + 100 = 550 mm 레버까지다. 실제 툴 끝 레버는
    L_FORE + L_WRIST + tool_mm 이므로 상완 끝 기울기와 전완 끝 기울기 (끝 하중 캔틸레버 1.5 δ/L) 로 연장한다.
    """
    d = tip_deflection()
    l_f_model, lever_model = 450.0, 550.0
    slope_upper = (d["tip_total"] - d["forearm_self"] - d["upper_arm_end"]) / lever_model
    slope_fore = 1.5 * d["forearm_self"] / l_f_model
    lever_tip = L_FORE + L_WRIST + tool_mm
    extra = slope_upper * (lever_tip - lever_model) + slope_fore * (lever_tip - l_f_model)
    links = d["tip_total"] + max(0.0, extra)
    bracket = plate_strength()["J1_bracket"]["tip_mm"]
    return {"links_mm": links, "j1_bracket_mm": bracket, "total_mm": links + bracket,
            "arm_check_tip_total_mm": d["tip_total"]}


def hold_error_deg(joint: str) -> float:
    """모터단 정지 위치 유지 오차의 출력각 deg (± 반폭)."""
    return POSITION_HOLD_COUNTS * 360.0 / MOTOR_COUNTS_PER_REV / JOINT_DRIVES[joint].ratio


def thermal_mm(q_deg: Sequence[float], tool_mm: float = TOOL_TIP_MM, delta_t_k: float = SESSION_DELTA_T_K) -> float:
    """링크 열팽창 툴 끝 이동 상한 = J2 축 → 툴 끝 링크 길이 × α × ΔT (자세 무관 상한)."""
    return (L_UPPER + L_FORE + L_WRIST + tool_mm) * AL_ALPHA_PER_K * delta_t_k


def budget(q_deg: Sequence[float], case: str = "budget", preload: Iterable[str] = (),
           backlash: Optional[Mapping[str, float]] = None, tool_mm: float = TOOL_TIP_MM,
           with_backlash: bool = True, with_deflection: bool = True) -> Dict[str, object]:
    """자세 q 의 툴 끝 오차 반폭 mm. terms: {항 이름: mm}, linear_mm (판정), rss_mm (참고)."""
    lev = tip_levers_mm(q_deg, tool_mm)
    bl = backlash_arcmin(case, backlash)
    pre = set(preload)
    terms: Dict[str, float] = {}
    if with_backlash:
        for j in JOINTS:
            terms[f"backlash_{j}"] = 0.0 if j in pre else lev[j] * _arcmin_to_rad(bl[j]) / 2.0
    for j in JOINTS:
        terms[f"hold_{j}"] = lev[j] * math.radians(hold_error_deg(j))
    if with_deflection:
        d = link_deflection_mm(tool_mm)
        terms["deflection_links"] = d["links_mm"]
        terms["deflection_j1_bracket"] = d["j1_bracket_mm"]
    terms["thermal"] = thermal_mm(q_deg, tool_mm)
    vals = list(terms.values())
    return {"terms": terms, "levers_mm": lev, "backlash_arcmin": bl,
            "linear_mm": float(sum(vals)), "rss_mm": float(math.sqrt(sum(v * v for v in vals)))}


def representative_poses() -> Dict[str, np.ndarray]:
    """판정 자세: plan_arm 대표 작업 목표 12 곳 (IK, J4 = J6 = 0) + 완전 수평 전개 + 손목 굽힘 2 자세.

    V-S15 의 대표 자세 5 곳은 이 가운데서 고른다 (docs/arm-precision-homing.md)."""
    from orchard_rover import plan_arm as pa
    out: Dict[str, np.ndarray] = {}
    for t in pa.TARGETS:
        q = t.q()
        if q is not None:
            out[t.name] = q
    out["full_extension"] = np.zeros(6)
    out["wrist_up_90"] = np.array([0.0, 0.0, 0.0, 0.0, 90.0, 0.0])
    out["wrist_rolled_bent"] = np.array([0.0, 30.0, -60.0, 90.0, 90.0, 0.0])
    return out


def s15_check(case: str = "budget", preload: str = "none", backlash: Optional[Mapping[str, float]] = None,
              tool_mm: float = TOOL_TIP_MM, with_backlash: bool = True, with_deflection: bool = True,
              poses: Optional[Mapping[str, Sequence[float]]] = None) -> Dict[str, object]:
    """대표 자세 전부에서 선형 합 최댓값을 S15 와 비교. ok = 최악 ≤ S15."""
    poses = representative_poses() if poses is None else poses
    rows = {n: budget(q, case, PRELOAD_CASES[preload], backlash, tool_mm, with_backlash, with_deflection)
            for n, q in poses.items()}
    worst = max(rows, key=lambda n: rows[n]["linear_mm"])
    w = rows[worst]
    return {"limit_mm": S15_MM, "worst_pose": worst, "linear_mm": w["linear_mm"], "rss_mm": w["rss_mm"],
            "rss_max_mm": max(r["rss_mm"] for r in rows.values()), "terms": w["terms"],
            "ok": w["linear_mm"] <= S15_MM, "rows": rows}


def max_uniform_backlash_arcmin(joints: Sequence[str], case: str = "budget",
                                fixed: Optional[Mapping[str, float]] = None, preload: str = "none",
                                hi: float = 120.0, tol: float = 0.01) -> float:
    """joints 의 백래시를 같은 값 x 로 둘 때 최악 선형 합이 S15 가 되는 x (arcmin). 나머지는 case + fixed.

    x = 0 에서도 넘으면 0 을 돌려준다 (다른 항만으로 미달)."""
    def worst(x: float) -> float:
        ov = dict(fixed or {})
        ov.update({j: x for j in joints})
        return s15_check(case, preload, ov)["linear_mm"]

    if worst(0.0) > S15_MM:
        return 0.0
    lo = 0.0
    if worst(hi) <= S15_MM:
        return hi
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if worst(mid) <= S15_MM else (lo, mid)
    return lo


# 구매·검수 사양 배분 (2026-11-09 제안, 2026-11-18 사용자 결정으로 사양 반영). D12 를 선형 최악 합으로 통과시킨다.
# J1~J3 사이클로이드는 4 arcmin 이하 (D7·T1-07 검수, 설계 어림 2 arcmin 의 2 배), J2 는 전단 ≤ 20' 의 몫 0.4 를
# 더한 출력값. J4·J5 유성은 10 arcmin 이하 (BOM AD-06 구매 사양, arm_check backlash_deg), J6 은 20 arcmin (AD-07).
# 최악 선형 합 약 4.5 mm (여유 약 9 %). 5 arcmin / 15 arcmin 이면 5.56 mm 로 미달이다.
SPEC_ALLOCATION_ARCMIN: Dict[str, float] = {
    "J1": D7_BACKLASH_ARCMIN, "J2": D7_BACKLASH_ARCMIN + J2_PRESTAGE_ARCMIN / J2_CYCLOID_RATIO,
    "J3": D7_BACKLASH_ARCMIN, "J4": 10.0, "J5": 10.0, "J6": 20.0,
}
PROPOSED_ALLOCATION_ARCMIN = SPEC_ALLOCATION_ARCMIN   # 옛 이름 (2026-11-09 문서)

# 2026-11-18 이전 사양 (기록용): J1~J3 D7 상한 10', J4·J5 일반 유성 1° (arm_check 옛 가정), J6 20'.
PREVIOUS_SPEC_ARCMIN: Dict[str, float] = {
    "J1": PREVIOUS_D7_ARCMIN, "J2": PREVIOUS_D7_ARCMIN + J2_PRESTAGE_ARCMIN / J2_CYCLOID_RATIO,
    "J3": PREVIOUS_D7_ARCMIN, "J4": 60.0, "J5": 60.0, "J6": 20.0,
}


def homing_offset_mm(offset_deg: float = 0.2, q_deg: Optional[Sequence[float]] = None) -> Dict[str, float]:
    """원점 오차 (D10 ±0.2°) 가 그대로 남을 때 관절별 툴 끝 이동 mm (전원 재투입 사이 반복, 참고)."""
    lev = tip_levers_mm(np.zeros(6) if q_deg is None else q_deg)
    return {j: lev[j] * math.radians(offset_deg) for j in JOINTS}


def report() -> str:
    lines = ["D12 정밀도 예산 (S15 반복 ±%.1f mm, 툴 끝 %.0f mm)" % (S15_MM, TOOL_TIP_MM)]
    d = link_deflection_mm()
    lines.append("처짐: 링크 %.2f mm (arm_check 550 mm 레버 %.2f), J1 브라켓 %.3f mm"
                 % (d["links_mm"], d["arm_check_tip_total_mm"], d["j1_bracket_mm"]))
    cases = (("budget", "none", None, "현재 사양 (J1~J3 4', J4·J5 10', J6 20')"),
             ("design", "none", None, "J1~J3 설계 어림 2', J4·J5 10'"),
             ("budget", "gravity", None, "현재 사양, 중력 예압 J2·J3·J5 제외"),
             ("budget", "none", PREVIOUS_SPEC_ARCMIN, "이전 사양 (J1~J3 10', J4·J5 1°)"))
    for case, pre, ov, label in cases:
        r = s15_check(case, pre, ov)
        lines.append(f"  {label:34s} 최악 {r['linear_mm']:5.2f} mm ({r['worst_pose']}), RSS 최대 {r['rss_max_mm']:4.2f}"
                     f" → {'통과' if r['ok'] else '미달'}")
    iso = s15_check(with_backlash=False, with_deflection=False)
    lines.append(f"  같은 방향 반복 (ISO 9283 방식)     최악 {iso['linear_mm']:5.2f} mm")
    lines.append("  J4·J5 허용 (J1~J3 = 4'): %.1f arcmin" % max_uniform_backlash_arcmin(
        ("J4", "J5"), fixed={k: v for k, v in SPEC_ALLOCATION_ARCMIN.items() if k in ("J1", "J2", "J3", "J6")}))
    lines.append("  J1~J3 허용 (J4·J5 = 10'): %.1f arcmin" % max_uniform_backlash_arcmin(
        ("J1", "J2", "J3"), fixed={"J4": 10.0, "J5": 10.0, "J6": 20.0}))
    h = homing_offset_mm()
    lines.append("  원점 오차 0.2° 의 툴 끝 이동 (수평 전개): " + ", ".join(f"{j} {v:.1f}" for j, v in h.items()))
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
