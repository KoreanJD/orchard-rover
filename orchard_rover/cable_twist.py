"""케이블 꼬임 구간 수명 근거 (WBS I4) — J1·J4·J6 꼬임 구간의 비틀림률, 굽힘, 필요 내구 횟수.

I4 QA: `검토` 굽힘 반경 사양 충족, `측정` 꼬임 구간 100,000 회 시험 후 도통 이상 없음 (필요 횟수는 A3 후 조정).
문서: docs/cable-twist-life.md (시험 지그 설계 포함).

경로·가닥은 cable_routing (define_routes, SECTIONS), 설치 길이는 hardware/harness/harness_margin.installed_length 와
같은 규칙이다. 꼬임 구간은 두 클램프가 관절 축 둘레로 서로 ±180° 돈다. 가닥이 받는 것:
- 자기 축 비틀림: 양 끝이 ±180° 돈다. 비틀림률 = 180° / 설치 길이. 로봇 케이블 정격 (igus CFROBOT 계열 데이터시트,
  ±180°/1 m, harness-list 4절) 과 비교한다. 도체 바깥 전단 변형 γ = (OD/2) · π / L.
- 번들 나선: 번들이 함께 꼬이면 바깥 가닥이 나선이 되며 늘어난다. ε ≈ (R·π/L)² / 2, R = 번들 반경 − 가닥 반경.
- 클램프 횡 어긋남: 클램프가 축에서 떨어져 있어 회전하면 옆으로 d 만큼 어긋난다 (축 방향 간격 a).
  케이블이 클램프 출구에서 꺾이는 각 atan(d/a) 를 클램프 출구 가이드 (벨마우스) 가 받아야 한다. 가이드 반경은
  가닥 동적 굽힘 계수 × OD 이상. 참고로 클램프 사이를 팽팽한 코사인 S자로 보면 최소 반경 ≈ 2 a² / (π² d) 다
  (느슨하면 더 크다). 이 값이 필요 반경보다 작으면 출구 가이드 없이는 굽힘 사양을 못 지킨다.

수명 환산 (잠정): 구리 저사이클 피로 (Coffin–Manson, 소성 변형 지수 c ≈ −0.5 ~ −0.6) 로 수명 ∝ 변형^(−1/|c|).
정격 조건 대비 변형 비 k 이면 같은 수명을 얻으려면 정격 수명이 k^(1/|c|) 배 필요하다. 이 값은 순위용 어림이고
판정은 시험 지그 (100,000 회) 로 한다.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path
from typing import Dict, Tuple

import numpy as np

from orchard_rover.cable_routing import SECTIONS, JointRoute, bundle_od, define_routes

ROOT = Path(__file__).resolve().parents[1]
RATED_TWIST_DEG_PER_M = 180.0          # ±180°/1 m (igus 로봇 케이블 데이터시트, harness-list 4절)
REQUIRED_CYCLES = 100_000              # I4 QA (A3 뒤 조정)
LIFE_EXPONENTS = (1.0 / 0.6, 1.0 / 0.5)   # 수명 ∝ 변형^(−n), n = 1/|c|, c −0.6 ~ −0.5 (잠정)
TWIST: Dict[str, Tuple[str, str]] = {"J1": ("J1_yaw", "S2"), "J4": ("J4_roll", "S4"), "J6": ("J6_tool_roll", "S6")}

# 사용 부하 어림 (잠정, A1 작업 빈도 확정 뒤 교체). 시험 1 회 = 0 → +180 → −180 → 0 (범위 360°).
# 범위 Δ 의 사이클 손상은 (Δ/360)^n 로 환산한다.
CUTS_PER_H = 120.0                     # 절단 주기 약 30 s
CUT_RANGE_DEG = {"J1": 60.0, "J4": 90.0, "J6": 120.0}     # 절단마다 자세 맞춤 범위
STOW_PER_H = 4.0                       # 운반 ↔ 작업 전환
STOW_RANGE_DEG = {"J1": 180.0, "J4": 0.0, "J6": 0.0}      # T3 운반은 J1 180, J4·J6 0
RESET_PER_H = 1.0                      # 조작자가 롤을 한계까지 돌리는 경우
RESET_RANGE_DEG = {"J1": 360.0, "J4": 360.0, "J6": 360.0}


def _harness():
    name = "harness_margin"
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, ROOT / "hardware" / "harness" / "harness_margin.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
    return sys.modules[name]


def _route(name: str) -> JointRoute:
    return next(r for r in define_routes() if r.name == name)


def lateral_offset_mm(route: JointRoute, step: float = 2.0) -> Tuple[float, float]:
    """(축 방향 클램프 간격, 범위 안 최대 횡 어긋남) mm."""
    ax = np.asarray(route.axis_dir, float)
    ax /= np.linalg.norm(ax)
    f = np.asarray(route.clamp_fixed, float)
    lo, hi = route.range_deg
    axial, lat = 0.0, 0.0
    for a in np.arange(lo, hi + 1e-9, step):
        v = np.asarray(route.moving_point(float(a)), float) - f
        ax_c = abs(float(v @ ax))
        axial = max(axial, ax_c)
        lat = max(lat, float(np.linalg.norm(v - (v @ ax) * ax)))
    return axial, lat


def section(joint: str) -> Dict[str, object]:
    """꼬임 구간 하나의 값."""
    route_name, sec = TWIST[joint]
    r = _route(route_name)
    conds = SECTIONS[sec]
    cable_len = r.analyse()["cable_len"]
    installed = _harness().installed_length(cable_len)
    span = max(abs(r.range_deg[0]), abs(r.range_deg[1]))
    rate = span / (installed / 1000.0)                      # deg/m (한쪽 끝 기준)
    od_b = bundle_od(conds)
    od_max = max(c.od for c in conds)
    phi = math.radians(span)
    gamma = (od_max / 2.0) * phi / installed                 # 가닥 자기 축 비틀림, 바깥 도체 전단
    gamma_rated = (od_max / 2.0) * phi / (1000.0 * span / RATED_TWIST_DEG_PER_M)
    r_helix = od_b / 2.0 - od_max / 2.0
    eps_helix = 0.5 * (r_helix * phi / installed) ** 2
    axial, lat = lateral_offset_mm(r)
    r_s = 2.0 * axial ** 2 / (math.pi ** 2 * lat) if lat > 0 else math.inf     # 팽팽한 S자 (하한 어림)
    bends = {c.name: (c.bend_factor * c.od, r_s - c.bend_factor * c.od) for c in conds}
    guide = max(v[0] for v in bends.values())
    ratio = rate / RATED_TWIST_DEG_PER_M
    return {"joint": joint, "route": route_name, "section": sec, "range_deg": span, "cable_len_mm": cable_len,
            "installed_mm": installed, "twist_deg_per_m": rate, "twist_ratio": ratio,
            "bundle_od_mm": od_b, "gamma": gamma, "gamma_rated": gamma_rated, "helix_strain": eps_helix,
            "axial_mm": axial, "lateral_mm": lat, "exit_angle_deg": math.degrees(math.atan2(lat, axial)),
            "taut_s_radius_mm": r_s, "guide_radius_mm": guide,
            "bend_need_mm": {k: v[0] for k, v in bends.items()}, "bend_margin_mm": {k: v[1] for k, v in bends.items()},
            "taut_bend_margin_mm": min(v[1] for v in bends.values()),
            "rated_life_factor": tuple(ratio ** n for n in LIFE_EXPONENTS)}


def sections() -> Dict[str, Dict[str, object]]:
    return {j: section(j) for j in TWIST}


def equivalent_cycles_per_h(joint: str, n: float = LIFE_EXPONENTS[1]) -> float:
    """사용 부하 어림을 시험 사이클 (범위 360°) 당량으로. 손상 ∝ (범위/360)^n."""
    def eq(per_h: float, rng: float) -> float:
        return per_h * (rng / 360.0) ** n
    return (eq(CUTS_PER_H, CUT_RANGE_DEG[joint]) + eq(STOW_PER_H, STOW_RANGE_DEG[joint])
            + eq(RESET_PER_H, RESET_RANGE_DEG[joint]))


def hours_covered(joint: str, cycles: float = REQUIRED_CYCLES, n: float = LIFE_EXPONENTS[1]) -> float:
    """시험 횟수 cycles 가 덮는 운용 시간 h (사용 부하 어림 기준)."""
    return cycles / equivalent_cycles_per_h(joint, n)


def jig_test_hours(cycles: float = REQUIRED_CYCLES, speed_deg_s: float = 180.0, dwell_s: float = 0.2) -> float:
    """시험 지그 소요 시간 h: 1 회 = 720° 이동 + 반전 3 회 정지."""
    return cycles * (720.0 / speed_deg_s + 3 * dwell_s) / 3600.0


def report() -> str:
    lines = ["I4 꼬임 구간 (±180°)"]
    for j, s in sections().items():
        lines.append(f"{j} {s['section']}: 설치 {s['installed_mm']:.0f} mm, 비틀림 {s['twist_deg_per_m']:.0f}°/m "
                     f"(정격의 {s['twist_ratio']:.1f} 배), 번들 Ø{s['bundle_od_mm']:.1f}, γ {s['gamma']:.3f} "
                     f"(정격 {s['gamma_rated']:.4f}), 나선 {100 * s['helix_strain']:.2f} %, "
                     f"축 {s['axial_mm']:.0f} / 횡 {s['lateral_mm']:.0f} mm, 출구 꺾임 {s['exit_angle_deg']:.0f}°, "
                     f"팽팽한 S자 {s['taut_s_radius_mm']:.0f} mm (가이드 필요 R {s['guide_radius_mm']:.0f}), 정격 수명 필요 배수 "
                     f"{s['rated_life_factor'][0]:.0f}~{s['rated_life_factor'][1]:.0f}, "
                     f"100,000 회 = 약 {hours_covered(j):.0f} h")
    lines.append(f"지그 100,000 회 @180°/s: {jig_test_hours():.0f} h, @45°/s: {jig_test_hours(speed_deg_s=45.0):.0f} h")
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
