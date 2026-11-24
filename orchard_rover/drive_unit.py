"""분리형 주행 구동 유닛 (모터 + 감속기 + 휠축) 요구값, 브레이크 창, 휠축 크기, 프레임 간격 계산 (WBS C3, C4, C9).

2026-11-06 사용자 결정: 허브 모터 6 개를 "구동 유닛 + 휠" 로 바꾼다 (안 (a): 동축 기어드 모터 + 양쪽 지지 휠축).
브레이크는 모터축 정적 토크 범위를 구매 사양으로 묶고, 휠 환산 상한에서 차동 경로를 보강한다
(docs/drive-unit-design.md, docs/braking-decision.md). 2026-11-08 (R14, 잠정): 감속비 32 와 140 kg 에 맞춰 0.56~0.62 N·m
(휠 17.9~23.3 N·m, 이전 0.54~0.66 × 30 = 16.2~23.3).

- 요구값: traction_check 의 하중 분배·턱 모델을 그대로 쓴다. 휠 토크는 "가장 무거운 휠" 기준이다.
  구동력은 휠 하중에 비례해 나눈다고 본다 (가벼운 휠이 먼저 미끄러지지 않게 하는 제어, 잠정).
- 축·베어링·키: SuspensionParams.wheel_shaft_check (치수는 SuspensionParams, 이 모듈은 모터·감속기·브레이크).
- 프레임 간격: 유닛 외형 (rocker_bogie_params 의 drive_* 치수, CAD 와 같음) ↔ 하단 레일·크로스멤버·피벗 부품·로커 판,
  로커·보기 스윙 멈춤 범위와 후방 범프 멈춤 안 전체 (C4-drive-envelope).
- 부품 값 (모터, 베어링 정격) 은 일반 카탈로그 범위다. 감속기는 2026-11-08 경감 묶음 R7 로 Neugart PLE060-032 (감속비 32,
  카탈로그 값, docs/drive-unit-candidates.md 9절 C안, docs/mass-reduction.md) 로 바꿨다 (이전 Apex AB060-030).
  T2max 44 N·m 를 넘지 않게 모터 피크 전류를 제한한다 (motor_peak_limit_nm). 견적·실물 확인 전까지 모두 잠정이다.
- C 묶음 게이트는 S11 한도 질량 (LIMIT_MASS_KG 140 kg, 2026-11-08 사용자 결정) 에서도 본다 (limit_params).
단위: mm, N, N·m, rpm, W, kg (함수 이름에 표시하지 않으면 이 단위).
"""

from __future__ import annotations

import dataclasses
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

from orchard_rover import traction_check as tc
from orchard_rover.rocker_bogie_params import (DRIVE_EFF_BACK, DRIVE_RATIO, MOTOR_BRAKE_MAX_NM, MOTOR_BRAKE_MIN_NM,
                                               SuspensionParams)

G = 9.81
ROOT = Path(__file__).resolve().parents[1]
GATES_TOML = ROOT / ".claude" / "skills" / "orchard-calc-gate" / "assets" / "gates.toml"

# ---- 운전 조건 (출처 표시) ----
SPEED_MAX_M_S = 1.0        # S5 최고 속도 (잠정)
ACCEL_M_S2 = 0.5           # power_budget.ACCEL (잠정)
CRAWL_M_S = 0.2            # 턱 넘기 접근 속도 (잠정, 이 문서 가정)
TURN_WHEEL_M_S = 0.3       # 제자리 선회 휠 접지 속도: 요 약 30°/s × 트랙 반 0.53 m (잠정)
L10_TARGET_H = 2000.0      # C4-wheel-bearing-l10: 감속기 캠 베어링 게이트 (D5-l10) 와 같은 값
SF_YIELD = 2.5             # Q4 구조 안전율 관례
SF_FATIGUE = 2.0           # C4-wheel-shaft-fatigue (회전축 무한 수명, 수정 Goodman)
HUB_ASSUMED_KG = 5.0       # 허브 모터 시절 질량 가정: 휠당 허브 모터 4 + 브레이크 1 (비교용)

# S11 완성 질량 한도 (2026-11-08 사용자 결정 125 → 140 kg, design-targets-qa.md S11). 질량에 비례하는 C3·C4·C9 를
# 이 질량에서도 본다 (gates.toml 케이스 질량은 실 CAD 보다 가벼운 가정값이라)
LIMIT_MASS_KG = 140.0

# ---- 감속기 잠정 선정 (2026-11-08 R7, docs/drive-unit-candidates.md 9절 C안, docs/mass-reduction.md 3.2절) ----
# Neugart PLE 카탈로그 2025-11 (cdn.neugart.com PLE_2025_11_DE.pdf), PLE060 2 단 i=32:
#   연속 T2D 37 N·m, 사이클 최대 T2max 44 N·m, 비상 정지 T2Stop 88 N·m (1,000 회), 효율 97 %, 백래시 < 12 arcmin,
#   반경 700 N, 축 800 N, IP54 (→ 어댑터 링·커버로 보호), 1.0~1.1 kg, 출력축 Ø14 h7 키 A5×5×25. 모두 카탈로그 확정 값.
# 이전 선정 Apex AB060-030 (T2N 55, 비상 165 N·m, IP65, 1.5 kg) 은 비교용 (2026-11-06 ~ 11-08).
GEARBOX_MODEL = "Neugart PLE060-032"
GEARBOX_NOMINAL_NM = 37.0          # T2D 연속 (카탈로그)
GEARBOX_MAX_NM = 44.0              # T2max 사이클 최대 (카탈로그). 모터 피크 전류 제한의 기준
GEARBOX_EMERGENCY_NM = 88.0        # T2Stop 비상 정지 (카탈로그, 1,000 회)
GEARBOX_EMERGENCY_FLOOR_NM = GEARBOX_EMERGENCY_NM   # 카탈로그 확정 값이라 표 해석 하한이 따로 없음


def gate_params(case: str = "6wd-real-arm") -> SuspensionParams:
    """calc_gate 와 같은 방식으로 케이스 파라미터를 만든다 (gates.toml [cases])."""
    cfg = tomllib.loads(GATES_TOML.read_text(encoding="utf-8"))
    overrides = {k: v for k, v in cfg["cases"][case].items() if k not in ("note", "phase")}
    return dataclasses.replace(SuspensionParams(), **overrides)


def limit_params(mass_kg: float = LIMIT_MASS_KG, case: str = "6wd-real-arm") -> SuspensionParams:
    """게이트 케이스의 팔·툴은 그대로 두고 구동체 질량만 늘려 완성 질량을 mass_kg (S11 한도) 로 맞춘 파라미터."""
    p = gate_params(case)
    return dataclasses.replace(p, robot_mass_kg=mass_kg - p.arm_mass_kg - p.tool_mass_kg)


@dataclass
class DriveUnitParams:
    """구동 유닛 1 개 (휠 1 개) 의 모터·감속기·브레이크 사양. 전부 잠정 (품번 미선정)."""

    # 모터: 60 각 BLDC 200 W, 3,000 rpm, 브레이크 일체형 (60ASM200 계열, 판매처 값, 데이터시트 미확인)
    motor_rated_w: float = 200.0
    motor_rated_rpm: float = 3000.0
    motor_rated_nm: float = 0.64
    motor_peak_nm: float = 1.91           # 정격의 약 3 배 (모터 능력)
    # 드라이버 피크 상전류 제한 (모터축 토크 환산, 2026-11-08 R7, 잠정 설정값): 효율 1 로 봐도 감속기 출력이
    # T2max 44 N·m 를 넘지 않게 44 / 32 = 1.375 N·m. 회생 제동 토크도 같은 제한 안이다. None 이면 제한 없음
    motor_peak_limit_nm: Optional[float] = GEARBOX_MAX_NM / DRIVE_RATIO
    # 감속기: 60 각 2 단 유성, 역구동 가능 (프리휠·웜 아님)
    ratio: float = DRIVE_RATIO
    eff_fwd: float = 0.90                 # 정방향 효율. PLE060 카탈로그 97 % 보다 낮게 (모터 쪽 손실 여유, 보수적)
    eff_back: float = DRIVE_EFF_BACK      # 역구동 효율 (휠 → 모터). 브레이크 토크를 휠에서 키우는 쪽으로 작용
    # 모터축 스프링 체결 브레이크 정적 토크 구매 사양 (N·m): 0.56~0.62 (0.59 ±5 %, 2026-11-08 R14, 140 kg 창), 사용 온도·수명 전 범위
    motor_brake_min_nm: float = MOTOR_BRAKE_MIN_NM
    motor_brake_max_nm: float = MOTOR_BRAKE_MAX_NM
    # 감속기 정격·사이클 최대·비상 정지 허용 토크 (출력, N·m). 잠정 선정 GEARBOX_MODEL. None 이면 미선정으로 본다
    gearbox_nominal_nm: Optional[float] = GEARBOX_NOMINAL_NM
    gearbox_max_nm: Optional[float] = GEARBOX_MAX_NM
    gearbox_emergency_nm: Optional[float] = GEARBOX_EMERGENCY_NM
    # 질량 (kg, 잠정): 휠 1 개당 구동부 전체 (휠 제외). 2026-11-08 경감 묶음 (docs/mass-reduction.md 3절):
    #   K1 모터 60ASM200 1.0 (판매처) + 브레이크 0.26 (Ogura MCNB-5 체급), R7 PLE060-032 1.1 (카탈로그 1.0~1.1 의 위),
    #   R6 휠축 S45C Ø25 × 200 중공 Ø10 (0.77 × (1 − 0.4²)), R5 하우징 7075 (베어링 6005 0.08 ×2 는 그대로),
    #   R4 키 허브 어댑터 7075 (밀도비 2.81 / 7.85). 키 이름은 이전 품목과 같게 둔다 (mass_whatif 가 이름으로 읽음)
    mass: Dict[str, float] = field(default_factory=lambda: {
        "모터 200 W + 일체 브레이크": 1.0 + 0.26,
        "2 단 유성 감속기 60 각": 1.1,
        "커플링 + 어댑터 링": 0.35,
        "휠축 Ø25 × 200 (강)": 0.77 * (1.0 - (10.0 / 25.0) ** 2),
        "베어링 6005 ×2 + 하우징": 2 * 0.08 + (0.6 - 2 * 0.08) * 2.81 / 7.85,
        "키 허브 어댑터 (휠 볼트 체결)": 0.4 * 2.81 / 7.85,
    })

    # ---- 유도 값 ----
    @property
    def wheel_cont_nm(self) -> float:
        """연속 휠 토크 = 모터 정격 × 감속비 × 정방향 효율."""
        return self.motor_rated_nm * self.ratio * self.eff_fwd

    @property
    def motor_peak_used_nm(self) -> float:
        """드라이버 전류 제한 뒤 모터축 피크 토크."""
        if self.motor_peak_limit_nm is None:
            return self.motor_peak_nm
        return min(self.motor_peak_nm, self.motor_peak_limit_nm)

    @property
    def wheel_peak_nm(self) -> float:
        """피크 휠 토크 = 전류 제한 뒤 모터 피크 × 감속비 × 정방향 효율."""
        return self.motor_peak_used_nm * self.ratio * self.eff_fwd

    @property
    def gearbox_peak_out_nm(self) -> float:
        """감속기 출력이 받을 수 있는 최대 구동 토크 (효율 1, 보수적) = 전류 제한 모터 피크 × 감속비."""
        return self.motor_peak_used_nm * self.ratio

    @property
    def wheel_max_rpm(self) -> float:
        return self.motor_rated_rpm / self.ratio

    @property
    def brake_wheel_min_nm(self) -> float:
        """휠에서 본 브레이크 유지 토크 하한: 최소 × 감속비, 효율 1 (보수적. 역구동 손실은 유지를 돕는다)."""
        return self.motor_brake_min_nm * self.ratio

    @property
    def brake_wheel_max_nm(self) -> float:
        """휠에서 본 브레이크 토크 상한 (구조 하중용): 최대 × 감속비 / 역구동 효율."""
        return self.motor_brake_max_nm * self.ratio / self.eff_back

    @property
    def mass_kg(self) -> float:
        return sum(self.mass.values())


# ---------------------------------------------------------------------------
# 1. 휠당 요구값
# ---------------------------------------------------------------------------
def wheel_rpm(speed_m_s: float, p: SuspensionParams) -> float:
    return speed_m_s / (p.derived["wheel_r"] / 1000.0) * 60.0 / (2.0 * math.pi)


def _transport(p: SuspensionParams):
    m = p.total_mass_kg
    cg_x = p.arm_mount_x * (p.arm_mass_kg + p.tool_mass_kg) / m
    return m, cg_x


def _worst_wheel_share(p: SuspensionParams, cg_x: float, pitch_deg: float) -> float:
    """가장 무거운 휠의 하중 비율 (전체 = 1). 축 비율 / 2 (좌우)."""
    return max(tc.wheel_shares(p, cg_x, pitch_deg).values()) / 2.0


def _row(force_n: float, speed_m_s: float, p: SuspensionParams, note: str) -> Dict[str, float]:
    r = p.derived["wheel_r"] / 1000.0
    return {"force_n": force_n, "torque_nm": force_n * r, "rpm": wheel_rpm(speed_m_s, p),
            "power_w": force_n * speed_m_s, "note": note}


def step_front_torque_nm(p: SuspensionParams, height_mm: Optional[float] = None, mu: float = tc.MU_CLIMB) -> float:
    """S7 턱: 턱에 닿은 앞바퀴가 모서리에서 내야 하는 토크 (N·m).

    traction_check.step_climb_detail 과 같은 모델: 모서리 반력 R = √(W² + P²), 앞바퀴 마찰 = R·sin(atan μ).
    height_mm 를 주면 그 높이에 필요한 미는 힘 P = W tan(φ − atan μ) 로, 없으면 다른 휠이 다 미는 최대 P 로 계산한다.
    """
    d = tc.step_climb_detail(p, mu=mu)
    w, push = d["front_n"], d["push_n"]
    if height_mm is not None:
        r = p.derived["wheel_r"]
        phi = math.acos(1.0 - min(height_mm, r) / r)
        push = min(push, w * math.tan(max(phi - math.atan(mu), 0.0)))
    reaction = math.hypot(w, push)
    return reaction * math.sin(math.atan(mu)) * p.derived["wheel_r"] / 1000.0


def requirements(p: Optional[SuspensionParams] = None) -> Dict[str, Dict[str, float]]:
    """시나리오별 가장 무거운 휠 1 개의 힘·토크·속도·기계 출력 (구동 +, 제동은 크기)."""
    p = p if p is not None else gate_params()
    m, x = _transport(p)
    w = m * G
    th = math.radians(tc.S6_CLIMB_DEG)
    out: Dict[str, Dict[str, float]] = {}
    c_soft, c_dry = tc.ROLLING_RESISTANCE[0.4], tc.ROLLING_RESISTANCE[0.6]
    out["S5 평지 1 m/s (구름 0.10)"] = _row(w * c_soft * _worst_wheel_share(p, x, 0.0) * 1.0,
                                         SPEED_MAX_M_S, p, "연속")
    climb = w * (math.sin(th) + c_dry * math.cos(th))
    up = _worst_wheel_share(p, x, tc.S6_CLIMB_DEG)
    out["S6 15° 정속 등판 1 m/s"] = _row(climb * up, SPEED_MAX_M_S, p, "연속")
    out["S6 15° 등판 + 가속 0.5"] = _row((climb + m * ACCEL_M_S2) * up, SPEED_MAX_M_S, p, "피크")
    out["S6 15° 마찰 한계 (μ 0.6)"] = _row(tc.MU_CLIMB * up * w * math.cos(th), CRAWL_M_S, p, "참고")
    r = p.derived["wheel_r"] / 1000.0
    out["S7 턱 100 mm 앞바퀴"] = _row(step_front_torque_nm(p, tc.S7_STEP_MM) / r, CRAWL_M_S, p, "피크")
    out["S7 턱 최대 (다른 휠 전부 밂)"] = _row(step_front_torque_nm(p) / r, CRAWL_M_S, p, "피크")
    out["S9 제자리 선회 (μ 0.6 마찰 한계)"] = _row(tc.MU_CLIMB * _worst_wheel_share(p, x, 0.0) * w,
                                                TURN_WHEEL_M_S, p, "피크")
    down = _worst_wheel_share(p, x, -tc.S12_SLOPE_DEG)
    out["15° 정속 하강 1 m/s (구름 0, 회생)"] = _row(w * math.sin(th) * down, SPEED_MAX_M_S, p, "연속 제동")
    for name, limit, deg, share in (("S12 평지 0.5 m 정지", tc.S12_STOP_FLAT_M, 0.0, _worst_wheel_share(p, x, 0.0)),
                                    ("S12 15° 내리막 1.0 m 정지", tc.S12_STOP_SLOPE_M, tc.S12_SLOPE_DEG, down)):
        decel = SPEED_MAX_M_S ** 2 / (2.0 * (limit - SPEED_MAX_M_S * tc.REACTION_S))
        force = m * (decel + G * math.sin(math.radians(deg))) * share
        out[name] = _row(force, SPEED_MAX_M_S, p, "피크 제동")
    return out


def requirement_summary(p: Optional[SuspensionParams] = None) -> Dict[str, float]:
    """연속·피크 토크 (N·m), 최고 회전수 (rpm), 휠당 최대 기계 출력 (W)."""
    rows = requirements(p)
    cont = max(v["torque_nm"] for v in rows.values() if v["note"].startswith("연속"))
    peak = max(v["torque_nm"] for v in rows.values() if v["note"] != "참고")
    rpm = max(v["rpm"] for v in rows.values())
    power = max(v["power_w"] for v in rows.values() if v["note"] != "참고")
    return {"cont_nm": cont, "peak_nm": peak, "rpm": rpm, "power_w": power}


def capability_ratios(d: Optional[DriveUnitParams] = None, p: Optional[SuspensionParams] = None) -> Dict[str, float]:
    """구동 유닛 능력 / 요구 (≥ 1 이면 충족). C3-drive-cont, C3-drive-peak, C3-drive-speed."""
    d = d or DriveUnitParams()
    s = requirement_summary(p)
    return {"cont": d.wheel_cont_nm / s["cont_nm"], "peak": d.wheel_peak_nm / s["peak_nm"],
            "speed": d.wheel_max_rpm / s["rpm"]}


# ---------------------------------------------------------------------------
# 2. 모터축 브레이크 (C9)
# ---------------------------------------------------------------------------
def brake_checks(d: Optional[DriveUnitParams] = None, p: Optional[SuspensionParams] = None) -> Dict[str, float]:
    """모터축 브레이크의 휠 환산 토크 창으로 S13 주차, 브레이크만으로 정지, 제동 하중 (C5·C6) 을 본다.

    정지·주차는 하한 (최소 × i, 효율 1), 구조 하중은 상한 (최대 × i / 역구동 효율) 으로 본다.
    p 의 brake_torque_nm·brake_torque_max_nm 대신 d 의 사양에서 다시 계산한다 (사양 민감도용).
    """
    d = d or DriveUnitParams()
    p = p if p is not None else gate_params()
    lo, hi = d.brake_wheel_min_nm, d.brake_wheel_max_nm
    q = dataclasses.replace(p, brake_torque_nm=lo, brake_torque_max_nm=hi)
    sf = q.safety_factors()
    return {
        "wheel_min_nm": lo, "wheel_max_nm": hi,
        "s13_margin": tc.parking_margin(q),
        "stop_flat_m": tc.stopping_distance_m(q, brake_torque_nm=lo),
        "stop_slope_m": q.brake_only_stop_m(),
        "diff_path_at_max": sf["diff_path"],
        "diff_path_brake_only": q.diff_strength(slope=False)["diff_path"],
        "pivot_tnut_at_max": sf["pivot_tnut"],
        "rocker_inplane_at_max": sf["rocker_bending_inplane"],
        "gearbox_emergency_nm": p.dynamic_factor * hi,               # 브레이크 체결 충격을 감속기가 받음 (요구값)
    }


def gearbox_emergency_ratio(d: Optional[DriveUnitParams] = None, p: Optional[SuspensionParams] = None) -> float:
    """C9-gearbox-emergency: 감속기 비상 정지 허용 토크 / (동하중 × 브레이크 상한). 미선정 (None) 이면 ValueError.

    게이트는 p 를 넘겨 케이스의 brake_torque_max_nm 을 쓴다.
    """
    d = d or DriveUnitParams()
    p = p if p is not None else gate_params()
    if d.gearbox_emergency_nm is None:
        raise ValueError("감속기 미선정: gearbox_emergency_nm 없음")
    return d.gearbox_emergency_nm / (p.dynamic_factor * p.brake_torque_max_nm)


def gearbox_checks(d: Optional[DriveUnitParams] = None, p: Optional[SuspensionParams] = None) -> Dict[str, float]:
    """선정 감속기 정격의 여유: 연속 정격 / 연속 요구, 사이클 최대 / 피크 요구, 사이클 최대 / 전류 제한 모터 피크
    (효율 1 환산, 1 이상이어야 전류 제한이 감속기를 지킴), 전류 제한 없는 모터 피크 환산 비 (참고), 비상 정지 비."""
    d = d or DriveUnitParams()
    p = p if p is not None else gate_params()
    if d.gearbox_nominal_nm is None:
        raise ValueError("감속기 미선정: gearbox_nominal_nm 없음")
    s = requirement_summary(p)
    t_max = d.gearbox_max_nm if d.gearbox_max_nm is not None else d.gearbox_nominal_nm
    return {
        "nominal_vs_cont": d.gearbox_nominal_nm / s["cont_nm"],
        "max_vs_peak_req": t_max / s["peak_nm"],
        "max_vs_limited_peak": t_max / d.gearbox_peak_out_nm,
        "max_vs_unlimited_peak": t_max / (d.motor_peak_nm * d.ratio),
        "emergency": gearbox_emergency_ratio(d, p),
        "emergency_floor": GEARBOX_EMERGENCY_FLOOR_NM / (p.dynamic_factor * p.brake_torque_max_nm),
    }


def brake_window_nm(p: Optional[SuspensionParams] = None, stop_limit_m: float = tc.S12_STOP_SLOPE_M,
                    diff_limit: float = SF_YIELD) -> Dict[str, float]:
    """휠 환산 브레이크 토크 창: 브레이크만으로 15° 내리막 정지 ≤ stop_limit_m 의 하한, 차동 경로 ≥ diff_limit 의 상한."""
    p = p if p is not None else gate_params()

    def stop(t: float) -> float:
        return tc.stopping_distance_m(p, downhill_deg=tc.S12_SLOPE_DEG, brake_torque_nm=t, load_transfer=True)

    def diff(t: float) -> float:
        return dataclasses.replace(p, brake_torque_max_nm=t).diff_strength()["diff_path"]

    def bisect(fn, lo: float, hi: float) -> float:
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if fn(mid):
                hi = mid
            else:
                lo = mid
        return hi

    lower = bisect(lambda t: stop(t) <= stop_limit_m, 5.0, 60.0)
    parking = tc.parking_torque_required_nm(p)
    upper = bisect(lambda t: diff(t) < diff_limit, 5.0, 60.0) if diff(60.0) < diff_limit else math.inf
    return {"lower_nm": max(lower, parking), "stop_lower_nm": lower, "parking_lower_nm": parking,
            "upper_nm": upper, "diff_at_grip": diff(60.0)}


# ---------------------------------------------------------------------------
# 3. 휠축, 베어링, 키 (C4) — 계산은 SuspensionParams.wheel_shaft_check
# ---------------------------------------------------------------------------
def shaft_spans(p: SuspensionParams) -> Dict[str, tuple]:
    """휠 중심 → 안쪽 지지 a, → 바깥 지지 b (mm)."""
    return p.wheel_shaft_spans()


def shaft_design_torque_nm(d: DriveUnitParams, p: SuspensionParams) -> float:
    """축·키 설계 토크 = max(동하중 × max(브레이크 상한, 피크 요구), 모터 피크 휠 환산).

    brake_strength 관례대로 토크에도 ×3 을 건다. 모터 피크는 이미 최대값이라 ×3 을 걸지 않는다.
    """
    peak = requirement_summary(p)["peak_nm"]
    return max(p.dynamic_factor * max(p.brake_torque_max_nm, peak), d.wheel_peak_nm)


def shaft_check(d: Optional[DriveUnitParams] = None, p: Optional[SuspensionParams] = None) -> Dict[str, float]:
    """휠축 항복·피로, 베어링 s0·L10, 키, 어댑터 링 볼트 (SuspensionParams.wheel_shaft_check, 전 하중 케이스)."""
    p = p if p is not None else gate_params()
    return p.wheel_shaft_check()


def cantilever_output_load(d: Optional[DriveUnitParams] = None, p: Optional[SuspensionParams] = None) -> Dict[str, float]:
    """안 (b) (제외안): 감속기 출력축에 휠을 바로 단 경우 출력 베어링이 받는 하중 (동하중 포함).

    돌출 = 휠 중심 ↔ 안쪽 판 바깥 면 (감속기 플랜지가 판 안쪽 면에 붙는다고 보고 판 두께 포함).
    """
    p = p if p is not None else gate_params()
    k = p.dynamic_factor
    dv = p.derived
    names = tuple(p.load_cases())
    static = p._wheel_static_max_n(names)
    n_dyn = k * max(static, p._wheel_brake_resultant_max_n(names))
    f_lat = 0.5 * k * static
    over = max(dv["y_wheel_c"] - dv["y_rocker_in"], dv["y_wheel_c"] - dv["y_bogie_in"])
    return {"radial_n": n_dyn, "overhang_mm": over, "axial_n": f_lat,
            "tilt_nm": (n_dyn * over + f_lat * dv["wheel_r"]) / 1000.0}


# ---------------------------------------------------------------------------
# 4. 프레임 간격 (C4-drive-envelope): 유닛 외형 단면 경계 점의 부호 거리
# ---------------------------------------------------------------------------
def _rot2(pts: np.ndarray, deg: float, c: Tuple[float, float] = (0.0, 0.0)) -> np.ndarray:
    """XZ 점들을 c 둘레로 deg (전방 상승 + = X→Z 반시계) 회전."""
    t = math.radians(deg)
    m = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
    return (pts - c) @ m.T + c


def _circle_pts(r: float, n: int = 144) -> np.ndarray:
    a = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return np.stack([r * np.cos(a), r * np.sin(a)], axis=1)


def _rsquare_pts(half: float, rad: float, n_arc: int = 24, n_edge: int = 24) -> np.ndarray:
    """모서리 반지름 rad 인 정사각형 (반폭 half) 경계 점."""
    h = half - rad
    pts = []
    for cx, cz, a0 in ((h, h, 0.0), (-h, h, 90.0), (-h, -h, 180.0), (h, -h, 270.0)):
        for a in np.linspace(math.radians(a0), math.radians(a0 + 90.0), n_arc):
            pts.append((cx + rad * math.cos(a), cz + rad * math.sin(a)))
    for s in np.linspace(-h, h, n_edge):
        pts += [(half, s), (-half, s), (s, half), (s, -half)]
    return np.array(pts)


def unit_segments(p: SuspensionParams, y_mount: float) -> List[Tuple[str, np.ndarray, float, float]]:
    """유닛 외형 단면 (이름, 휠축 기준 XZ 경계 점, Y 시작, Y 끝). 장착면 y_mount 에서 차체 쪽 (−Y). CAD 와 같은 치수."""
    y1 = y_mount
    out = []
    for name, pts, length in (("ring", _circle_pts(p.drive_ring_d / 2), p.drive_ring_len),
                              ("gear_flange", _rsquare_pts(p.drive_box / 2, p.drive_box_r), p.drive_gear_flange_t),
                              ("gear", _circle_pts(p.drive_box / 2), p.drive_gear_len),
                              ("motor", _rsquare_pts(p.drive_box / 2, p.drive_box_r), p.drive_motor_len),
                              ("conn", _circle_pts(p.drive_conn_d / 2, 72), p.drive_conn_len)):
        out.append((name, pts, y1 - length, y1))
        y1 -= length
    return out


def _box(x0, x1, z0, z1, y0, y1, name):
    return ("box", name, (x0, x1, z0, z1), (y0, y1))


def _cap(a, b, r, y0, y1, name):
    return ("cap", name, (a, b, r), (y0, y1))


def frame_obstacles(p: SuspensionParams) -> List[tuple]:
    """차체 고정 장애물 (좌측, XZ 상자/캡슐 + Y 구간): 하단 레일·크로스멤버, SHF20, 피벗 스토퍼, 로커 축, 범프 브래킷."""
    pr, hw = p.frame_profile, p.frame_half_w
    zl, hl = p.z_frame_low_rail, p.frame_len / 2
    px, pz = p.side_points()["P"]
    x0s = p.shf_boss_d / 2 + 0.5
    obs = [
        _box(-hl, hl, zl - pr / 2, zl + pr / 2, hw - pr, hw, "rail_low"),
        _box(hl - pr, hl, zl - pr / 2, zl + pr / 2, -(hw - pr), hw - pr, "cross_low_F"),
        _box(-hl, -hl + pr, zl - pr / 2, zl + pr / 2, -(hw - pr), hw - pr, "cross_low_B"),
        _box(px - p.shf_flange_w / 2, px + p.shf_flange_w / 2, pz - p.shf_flange_h / 2, pz + p.shf_flange_h / 2,
             hw, hw + p.shf_flange_t, "shf20_flange"),
        _cap((px, pz), (px, pz), p.shf_boss_d / 2, hw, hw + p.pivot_block_t, "shf20_boss"),
        _cap((px, pz), (px, pz), p.rocker_shaft_d / 2, hw, hw + 100.0, "rocker_shaft"),
        _box(px + x0s, px + p.stop_len_x, pz + p.stop_z_low, zl + pr / 2, hw, hw + p.stop_t, "pivot_stop_F"),
        _box(px - p.stop_len_x, px - x0s, pz + p.stop_z_low, zl + pr / 2, hw, hw + p.stop_t, "pivot_stop_B"),
    ]
    b = bump_parts(p)
    obs += [_box(*v["x"], *v["z"], *v["y"], f"bump_{k}") for k, v in b.items()]
    return obs


def bump_parts(p: SuspensionParams) -> Dict[str, Dict[str, Tuple[float, float]]]:
    """후방 범프 멈춤 (좌측, 차체 고정) 의 X·Z·Y 구간 (SuspensionParams.bump_stop_boxes, CAD 와 같음)."""
    return p.bump_stop_boxes()


def rocker_obstacles(p: SuspensionParams) -> List[tuple]:
    """로커와 함께 도는 장애물 (로커 0° 기준, P 둘레로 돌려 쓴다): 로커 판 외곽 (막대·보스), 로커 홀더, 멈춤 핀."""
    from orchard_rover.rocker_bogie_params import BEARING_HOLDERS

    pts = p.side_points()
    d = p.derived
    y0, y1 = d["y_rocker_in"], d["y_rocker_in"] + p.plate_t
    hold = BEARING_HOLDERS[p.rocker_journal_d]
    obs = [
        _cap(pts["P"], pts["F"], p.arm_w / 2, y0, y1, "rocker_arm_F"),
        _cap(pts["P"], pts["B"], p.link_w / 2, y0, y1, "rocker_arm_B"),
        _cap(pts["P"], pts["U"], p.link_w / 2, y0, y1, "rocker_arm_U"),
        _cap(pts["P"], pts["P"], (hold["H"] + 6) / 2, y0, y1, "rocker_boss_P"),
        _cap(pts["P"], pts["P"], hold["H"] / 2, y0 - hold["T"], y0, "rocker_holder_flange"),
        _cap(pts["P"], pts["P"], hold["D"] / 2, y0, y0 - hold["T"] + hold["L"], "rocker_holder_body"),
        _cap(pts["B"], pts["B"], 15.0, y0, d["y_bogie_in"] + p.plate_t + 30.0, "bogie_shaft_parts"),
    ]
    for c in rocker_stop_pins(p):
        obs.append(_cap(c, c, p.swing_pin_d / 2, rocker_pin_y(p)[0], rocker_pin_y(p)[1], "rocker_stop_pin"))
    return obs


def rocker_stop_pins(p: SuspensionParams) -> List[Tuple[float, float]]:
    """로커 멈춤 핀 2 개 (XZ, 로커 0°). SuspensionParams.rocker_stop_pin_points."""
    return list(p.rocker_stop_pin_points())


def rocker_pin_y(p: SuspensionParams) -> Tuple[float, float]:
    return p.rocker_stop_pin_y()


def _sdf(pts: np.ndarray, ob: tuple) -> np.ndarray:
    kind, _, g, _ = ob
    if kind == "box":
        x0, x1, z0, z1 = g
        c = np.array([(x0 + x1) / 2, (z0 + z1) / 2])
        h = np.array([(x1 - x0) / 2, (z1 - z0) / 2])
        q = np.abs(pts - c) - h
        return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(np.max(q, axis=1), 0.0)
    a, b, r = g
    a, b = np.asarray(a, float), np.asarray(b, float)
    ab = b - a
    denom = float(ab @ ab)
    t = np.zeros(len(pts)) if denom == 0 else np.clip(((pts - a) @ ab) / denom, 0.0, 1.0)
    return np.linalg.norm(pts - (a + t[:, None] * ab), axis=1) - r


def _dist(pts: np.ndarray, seg_y: Tuple[float, float], ob: tuple) -> float:
    """3D 최소 거리 (Y 로 떨어져 있으면 √(gy² + d²)). 점은 볼록 단면의 경계라, 겹칠 때 음수의 크기는 장애물
    반두께에서 잘린다 (부호만 믿는다). 장애물이 단면 안에 통째로 들어가는 경우는 이 배치에서 없다."""
    y0, y1 = ob[3]
    gy = max(y0 - seg_y[1], seg_y[0] - y1, 0.0)
    d2 = float(np.min(_sdf(pts, ob)))
    if gy > 0:
        return math.hypot(gy, max(d2, 0.0))
    return d2


def unit_pose(p: SuspensionParams, key: str, rocker_deg: float, bogie_deg: float) -> Tuple[Tuple[float, float], float]:
    """휠 key (F, M, R) 축 중심 XZ 와 유닛 회전각 (차체 기준). 로커는 P, 보기는 B 둘레."""
    pts = p.side_points()
    if key == "F":
        c = _rot2(np.array([pts["F"]]), rocker_deg, pts["P"])[0]
        return (float(c[0]), float(c[1])), rocker_deg
    w = _rot2(np.array([pts[key]]), bogie_deg, pts["B"])
    c = _rot2(w, rocker_deg, pts["P"])[0]
    return (float(c[0]), float(c[1])), rocker_deg + bogie_deg


def _unit_clearance(p: SuspensionParams, key: str, th: float, be: float,
                    fixed: List[tuple], rocker: List[tuple]) -> Tuple[float, str]:
    """한 자세의 유닛 key ↔ 장애물 최소 거리와 장애물 이름. 범프 멈춤은 어댑터 링과의 접촉이 의도라 링은 뺀다."""
    c, ang = unit_pose(p, key, th, be)
    y_m = p.derived["y_rocker_in"] if key == "F" else p.derived["y_bogie_in"]
    px, pz = p.side_points()["P"]
    rot_obs = []
    if key != "F":                                       # 전방 유닛은 로커와 한 몸
        for kind, name, g, yr in rocker:
            if kind == "cap":
                a = tuple(_rot2(np.array([g[0]]), th, (px, pz))[0])
                b = tuple(_rot2(np.array([g[1]]), th, (px, pz))[0])
                rot_obs.append((kind, name, (a, b, g[2]), yr))
    # 하한 (단면 중심 ↔ 장애물 거리 − 단면 외접 반지름) 순으로 보고, 하한이 지금 최소보다 크면 건너뛴다
    center = np.array([c])
    cand = []
    for seg, local, y0, y1 in unit_segments(p, y_m):
        r_out = float(np.max(np.linalg.norm(local, axis=1)))
        for ob in fixed + rot_obs:
            if seg == "ring" and ob[1].startswith("bump_"):
                continue
            gy = max(ob[3][0] - y1, y0 - ob[3][1], 0.0)
            d2 = float(_sdf(center, ob)[0]) - r_out
            lb = math.hypot(gy, max(d2, 0.0)) if gy > 0 else d2
            cand.append((lb, seg, local, (y0, y1), ob))
    cand.sort(key=lambda t: t[0])
    best, who = math.inf, ""
    for lb, seg, local, yr, ob in cand:
        if lb >= best:
            break
        dd = _dist(_rot2(local, ang) + center[0], yr, ob)
        gy = max(ob[3][0] - yr[1], yr[0] - ob[3][1], 0.0)
        if gy == 0 and float(_sdf(center, ob)[0]) < 0:      # 장애물이 단면 중심을 덮으면 겹침 (경계 점만으로는 놓침)
            dd = min(dd, -1.0)
        if dd < best:
            best, who = dd, f"{seg}↔{ob[1]}"
    return best, who


def _bump_contact(p: SuspensionParams, th: float, be: float) -> float:
    """후방 유닛 어댑터 링 ↔ 범프 패드 2D 부호 거리 (음수면 패드를 뚫음 = 도달 불가 자세)."""
    c, _ = unit_pose(p, "R", th, be)
    pad = bump_parts(p)["pad"]
    # 원은 중심의 부호 거리 − 반지름이 정확하다 (패드가 원 안에 통째로 들어가도 음수)
    return float(_sdf(np.array([c]), _box(*pad["x"], *pad["z"], *pad["y"], "pad"))[0]) - p.drive_ring_d / 2


def envelope_clearance(p: Optional[SuspensionParams] = None, rocker_deg: Optional[float] = None,
                       bogie_up_deg: Optional[float] = None, bogie_down_deg: Optional[float] = None,
                       step: float = 1.0, bump: bool = True) -> Dict[str, object]:
    """구동 유닛 외형 ↔ 차체 최소 간격 (mm) 을 로커 ±rocker_deg × 보기 −down~+up 격자 (step) 에서 구한다.

    기본 범위는 스윙 멈춤 (rocker_stop_deg, bogie_stop_up/down_deg). bump=True 면 후방 범프 패드를 뚫는 자세는
    도달 불가로 빼고, 닿는 경계 자세 (이분법) 를 더해 본다. 반환: min_mm, 휠별 최소, 최악 자세와 장애물.
    """
    p = p if p is not None else gate_params()
    rd = p.rocker_stop_deg if rocker_deg is None else rocker_deg
    bu = p.bogie_stop_up_deg if bogie_up_deg is None else bogie_up_deg
    bd = p.bogie_stop_down_deg if bogie_down_deg is None else bogie_down_deg
    fixed = frame_obstacles(p) if bump else [o for o in frame_obstacles(p) if not o[1].startswith("bump_")]
    rocker = rocker_obstacles(p)
    ths = np.arange(-rd, rd + 1e-9, step)
    bes = np.arange(-bd, bu + 1e-9, step)
    out: Dict[str, object] = {}
    worst: Dict[str, tuple] = {}
    for key in ("F", "M", "R"):
        best = (math.inf, None, None, "")
        for th in ths:
            poses = [(float(th), 0.0)] if key == "F" else []
            if key != "F":
                prev = None
                for be in bes:
                    ok = (not bump) or key != "R" or _bump_contact(p, th, be) >= 0.0
                    if prev is not None and ok != prev[1]:          # 범프 접촉 경계
                        lo, hi = (prev[0], be) if prev[1] else (be, prev[0])
                        for _ in range(30):
                            mid = 0.5 * (lo + hi)
                            if _bump_contact(p, th, mid) >= 0.0:
                                lo = mid
                            else:
                                hi = mid
                        poses.append((float(th), float(lo)))
                    if ok:
                        poses.append((float(th), float(be)))
                    prev = (be, ok)
            for t, b in poses:
                dd, who = _unit_clearance(p, key, t, b, fixed, rocker)
                if dd < best[0]:
                    best = (dd, t, b, who)
        worst[key] = best
        out[f"{key}_mm"] = best[0]
    key = min(worst, key=lambda k: worst[k][0])
    out["min_mm"] = worst[key][0]
    out["worst"] = {"wheel": key, "rocker_deg": worst[key][1], "bogie_deg": worst[key][2], "pair": worst[key][3]}
    out["detail"] = worst
    return out


def unit_clearance_cad(p: SuspensionParams, key: str, rocker_deg: float, bogie_deg: float) -> float:
    """CAD 대조용: rocker_bogie_cad.make_drive_unit 을 자세에 놓고 하단 레일·크로스멤버 (HFS5-4040 실제 단면)
    과의 최소 거리 (mm). 해석 모델 (_unit_clearance, 프레임만) 과 같은 값이 나오는지 시험에서 본다."""
    import cadquery as cq

    from orchard_rover import rocker_bogie_cad as rc

    c, ang = unit_pose(p, key, rocker_deg, bogie_deg)
    y_m = p.derived["y_rocker_in"] if key == "F" else p.derived["y_bogie_in"]
    unit = rc.make_drive_unit(p).rotate((0, 0, 0), (0, 1, 0), -ang).translate((c[0], y_m, c[1])).val()
    frame = rc.make_frame(p)
    others = [frame[n].val() for n in ("frame_rail_low_L", "frame_cross_low_F", "frame_cross_low_B")]
    del cq
    return min(unit.distance(o) for o in others)


def rest_clearance_mm(p: Optional[SuspensionParams] = None) -> float:
    """평지 정지 자세의 유닛 ↔ 차체 최소 간격 (mm)."""
    p = p if p is not None else gate_params()
    fixed, rocker = frame_obstacles(p), rocker_obstacles(p)
    return min(_unit_clearance(p, k, 0.0, 0.0, fixed, rocker)[0] for k in ("F", "M", "R"))


def max_rocker_deg_for_clearance(clear_mm: float = 10.0, p: Optional[SuspensionParams] = None) -> float:
    """전방 유닛이 차체와 clear_mm 를 남기는 최대 로커 상대각 (deg, 전방 상승 쪽)."""
    p = p if p is not None else gate_params()
    fixed, rocker = frame_obstacles(p), rocker_obstacles(p)
    lo, hi = 0.0, 30.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if _unit_clearance(p, "F", mid, 0.0, fixed, rocker)[0] >= clear_mm:
            lo = mid
        else:
            hi = mid
    return lo


def rear_rise_at_bump_mm(p: Optional[SuspensionParams] = None) -> float:
    """후방 범프 멈춤이 닿을 때 후방 휠축의 차체 대비 상승량 (mm, 평지 정지 기준)."""
    p = p if p is not None else gate_params()
    return p.bump_z - p.drive_ring_d / 2 - p.derived["z_axle"]


# ---------------------------------------------------------------------------
# 보고
# ---------------------------------------------------------------------------
def report(d: Optional[DriveUnitParams] = None, p: Optional[SuspensionParams] = None) -> str:
    d = d or DriveUnitParams()
    p = p if p is not None else gate_params()
    lines = [f"구동 유닛 계산 (질량 {p.total_mass_kg:.2f} kg, 휠 반경 {p.derived['wheel_r']:.0f} mm)", "",
             "시나리오 | 힘 N | 토크 N·m | rpm | 출력 W | 구분"]
    for name, v in requirements(p).items():
        lines.append(f"{name} | {v['force_n']:.0f} | {v['torque_nm']:.1f} | {v['rpm']:.0f} | {v['power_w']:.0f} | {v['note']}")
    s = requirement_summary(p)
    cap = capability_ratios(d, p)
    lines += ["", f"요구: 연속 {s['cont_nm']:.1f} N·m, 피크 {s['peak_nm']:.1f} N·m, {s['rpm']:.1f} rpm, {s['power_w']:.0f} W",
              f"유닛: 연속 {d.wheel_cont_nm:.1f}, 피크 {d.wheel_peak_nm:.1f} N·m, 최고 {d.wheel_max_rpm:.0f} rpm "
              f"(비 {cap['cont']:.2f} / {cap['peak']:.2f} / {cap['speed']:.2f})"]
    b = brake_checks(d, p)
    w = brake_window_nm(p)
    lines += ["", f"브레이크: 모터축 {d.motor_brake_min_nm}~{d.motor_brake_max_nm} N·m → 휠 {b['wheel_min_nm']:.1f}~"
                  f"{b['wheel_max_nm']:.1f} N·m",
              f"  S13 {b['s13_margin']:.2f}, 브레이크만 정지 평지 {b['stop_flat_m']:.2f} m / 15° {b['stop_slope_m']:.2f} m",
              f"  상한에서 차동 경로 {b['diff_path_at_max']:.2f} (제동만 {b['diff_path_brake_only']:.2f}), "
              f"피벗 T너트 {b['pivot_tnut_at_max']:.2f}, 감속기 비상 토크 요구 {b['gearbox_emergency_nm']:.0f} N·m",
              f"  휠 환산 창: 하한 {w['lower_nm']:.1f} (내리막 1.0 m {w['stop_lower_nm']:.1f}, 주차 {w['parking_lower_nm']:.1f}),"
              f" 차동 2.5 상한 {w['upper_nm']:.1f} N·m (마찰 한계 시 차동 {w['diff_at_grip']:.2f})"]
    if d.gearbox_nominal_nm is not None and d.gearbox_emergency_nm is not None:
        g = gearbox_checks(d, p)
        lines += [f"감속기 {GEARBOX_MODEL} (잠정): T2D {d.gearbox_nominal_nm:.0f}, T2max {d.gearbox_max_nm:.0f}, 비상 "
                  f"{d.gearbox_emergency_nm:.0f} N·m → 연속/요구 {g['nominal_vs_cont']:.2f}, 최대/피크 요구 "
                  f"{g['max_vs_peak_req']:.2f}, 최대/전류 제한 피크 {g['max_vs_limited_peak']:.2f} (모터 피크 제한 "
                  f"{d.motor_peak_used_nm:.3f} N·m, 제한 없으면 {g['max_vs_unlimited_peak']:.2f}), 비상 {g['emergency']:.2f}"]
    sc = shaft_check(d, p)
    lines += ["", f"휠축 Ø{p.wheel_shaft_d:.0f} (N_dyn {sc['n_dyn']:.0f} N, T {sc['t_design_nm']:.0f} N·m): "
              f"항복 {sc['wheel_shaft']:.2f}, 피로 {sc['wheel_shaft_fatigue']:.2f}, 베어링 s0 {sc['wheel_bearing']:.2f}, "
              f"L10 {sc['wheel_bearing_l10_h']:.0f} h, 키 {sc['key']:.2f}, 어댑터 링 볼트 {sc['drive_ring_bolt']:.2f}"]
    cl = cantilever_output_load(d, p)
    lines += [f"안 (b) 출력축: 반경 {cl['radial_n']:.0f} N, 돌출 {cl['overhang_mm']:.0f} mm, 기울임 {cl['tilt_nm']:.0f} N·m"]
    env = envelope_clearance(p)
    free = envelope_clearance(p, 15.0, 15.0, 15.0, bump=False)
    lines += [f"차체 간격: 정지 {rest_clearance_mm(p):.0f} mm, 멈춤 범위 (로커 ±{p.rocker_stop_deg:g}°, 보기 "
              f"−{p.bogie_stop_down_deg:g}~+{p.bogie_stop_up_deg:g}°, 범프) 최소 {env['min_mm']:.1f} mm "
              f"(전방 {env['F_mm']:.1f}, 중간 {env['M_mm']:.1f}, 후방 {env['R_mm']:.1f}), 최악 {env['worst']}",
              f"  멈춤 없이 ±15°/±15°: 최소 {free['min_mm']:.1f} mm (전방 {free['F_mm']:.1f}, 중간 {free['M_mm']:.1f}, "
              f"후방 {free['R_mm']:.1f}), 10 mm 남기는 로커 각 {max_rocker_deg_for_clearance(10.0, p):.1f}°, "
              f"범프 접촉 시 후방 휠 상승 {rear_rise_at_bump_mm(p):.0f} mm",
              f"질량: 유닛 {d.mass_kg:.2f} kg/휠 (허브 모터 가정 {HUB_ASSUMED_KG:.1f}, for_drive 가정 "
              f"{SuspensionParams.drive_unit_mass_kg:.2f})"]
    return "\n".join(lines)


def limit_mass_checks(d: Optional[DriveUnitParams] = None, mass_kg: float = LIMIT_MASS_KG) -> Dict[str, float]:
    """S11 한도 질량에서 C3 (능력 비), C4 (축·베어링·키), C9 (브레이크만 정지, 구조, 감속기 비상), S12, S13."""
    d = d or DriveUnitParams()
    q = limit_params(mass_kg)
    s = requirement_summary(q)
    cap = capability_ratios(d, q)
    sc = q.wheel_shaft_check()
    g = gearbox_checks(d, q)
    return {
        "mass_kg": q.total_mass_kg, "cont_nm": s["cont_nm"], "peak_nm": s["peak_nm"],
        "c3_cont": cap["cont"], "c3_peak": cap["peak"], "c3_speed": cap["speed"],
        "c4_shaft": sc["wheel_shaft"], "c4_fatigue": sc["wheel_shaft_fatigue"], "c4_bearing": sc["wheel_bearing"],
        "c4_l10_h": sc["wheel_bearing_l10_h"], "c4_key": min(sc["wheel_key"], sc["drive_ring_bolt"]),
        "t_design_nm": sc["t_design_nm"],
        "c9_stop_m": q.brake_only_stop_m(), "c9_structure": q.diff_strength(slope=False)["diff_path"],
        "c9_gearbox": gearbox_emergency_ratio(d, q), "gear_max_vs_peak_req": g["max_vs_peak_req"],
        "s12_flat_m": tc.stopping_distance_m(q), "s12_slope_m": tc.stopping_distance_m(q, downhill_deg=tc.S12_SLOPE_DEG),
        "s13": tc.parking_margin(q),
    }


def limit_report(d: Optional[DriveUnitParams] = None, mass_kg: float = LIMIT_MASS_KG) -> str:
    r = limit_mass_checks(d, mass_kg)
    return (f"S11 한도 {r['mass_kg']:.1f} kg: 요구 연속 {r['cont_nm']:.1f} / 피크 {r['peak_nm']:.1f} N·m → C3 "
            f"{r['c3_cont']:.2f} / {r['c3_peak']:.2f} / {r['c3_speed']:.2f}, 감속기 최대/피크 요구 {r['gear_max_vs_peak_req']:.2f}\n"
            f"  C4 축 {r['c4_shaft']:.2f}, 피로 {r['c4_fatigue']:.2f}, 베어링 {r['c4_bearing']:.2f}, L10 {r['c4_l10_h']:.0f} h, "
            f"키·링 볼트 {r['c4_key']:.2f} (설계 토크 {r['t_design_nm']:.0f} N·m)\n"
            f"  C9 브레이크만 15° 정지 {r['c9_stop_m']:.2f} m, 구조 {r['c9_structure']:.2f}, 감속기 비상 {r['c9_gearbox']:.2f}; "
            f"S12 {r['s12_flat_m']:.2f} / {r['s12_slope_m']:.2f} m, S13 {r['s13']:.2f}")


if __name__ == "__main__":
    print(report())
    print()
    print(limit_report())
