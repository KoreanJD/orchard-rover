"""사이클로이드 감속기 강도·수명 판정 (WBS D5). 단위: mm, N, N·mm, MPa, 시간.

`evaluate(p)` 가 한 관절의 판정 dict 를, `rated_results()` 가 J1·J2·J3 를, `min_sf()`·`min_cam_l10_h()` 가 그중 나쁜 값을
돌려준다. J1 (2026-11-06 사용자 결정 3A) 은 J3 와 같은 감속부라 응력은 J3 와 같고, 캠 L10 만 J1 속도 45°/s 로 따진다.

하중 모델 (출처)
- 링 핀 힘: 강체 디스크 + 선형 탄성 핀 → F_i ∝ 레버 h_i, 물린 핀은 φ ∈ (0, π) 절반.
  Blagojević et al., "Stress and strain state of cycloid speed reducer", 2011 계열과 Sensinger,
  ASME J. Mech. Des. 132(2), 2010 의 힘 분포. 힘 작용선은 피치점 (e·N, 0) 을 지난다.
- 곡률: ρ = R·S³ / (1 + N·K² − K(N+1)cosφ), S = √(1 + K² − 2K·cosφ), K = e·N/R (같은 문헌, 코드 프로파일의
  기준 곡선에서 유도). 디스크 표면은 이를 Rr 만큼 오프셋.
- 출력 핀: 핀·홀 중심선이 편심 방향이므로 힘은 편심 방향, 크기 ∝ r·|sinθ|. 물린 핀은 절반.
- 캠 베어링 하중: 디스크 평형 (링 핀 힘 + 출력 핀 힘 + 베어링 힘 = 0)의 수치 합. 위상 전 구간 최대.
- 선접촉 Hertz: p0 = √(F·E*/(π·L·R')) (Johnson, Contact Mechanics, 1985, 4장).
  항복 시작 p0 = 1.67·Sy (Tresca, Johnson 6장). 접촉 피로 한계는 재질별 값 (아래 Material).
- 수명: L10 = (C/P)³ [10⁶ rev] (ISO 281:2007), 정격 하중 계수 f_w = 1.
- 축: 굽힘·비틀림 von Mises, 양단 단순 지지 보.
- 디스크 림 강성 (경량 구멍): 구멍 위 림을 두께가 변하는 양단 고정 보 (Timoshenko, 굽힘 + 전단) 로 보고,
  최대 링 핀 힘을 핀 피치로 나눈 분포 하중을 건다. 처짐을 같은 힘의 선접촉 접근량 (Johnson 1985 의 2차원
  접근량 근사, ln(4R/b) − 1/2 꼴) 과 비교한 비 x 가 RIM_RATIO_MAX 이하이면 강체 디스크 가정을 쓰고,
  핀 힘에 (1 + x) 를 곱해 하중 분포 변화를 덮는다 (구멍 위 핀이 무르면 나머지 핀이 최대 x 만큼 더 받음).
  한계: 디스크 전체의 면내 변형 (보어 타원화), 핀·포켓 유연성, 열처리 변형은 보지 않는다. FEA 로 확인 전 잠정.
- 출력 플랜지 (Al): 핀 박힘부 지압 p = F/(d·l)·(4 + 6a/l) (강체 핀·선형 지압 분포, 말뚝·핀 소켓 식),
  압입 죔새 압력은 Lamé 두꺼운 원통 (외경 = 핀 + 2 × 저널 벽, 보수) 으로 더한다.
  탭 나사 전단 면적 A = π·n·L·Ds,min·[1/(2n) + 0.57735(Ds,min − En,max)] (Machinery's Handbook, FED-STD-H28).

정격 정의 (확정: 코드·사양서와 동일): 출력 토크 = 모터 토크 × 전단 비·효율 × 0.5 × 비 × η 0.8, 출력 속도 30°/s
(robot-arm-spec.md 액추에이터 표). 모터 토크 = 홀딩, 전류 제한이 있으면 그 값 (shoulder_joint.motor_torque_nm).
J1 은 정격 속도가 45°/s 라 수명 계산 속도를 45°/s 로 올린다 (30°/s 보다 보수). J1 은 중력 부하가 경사에서만 걸려
정격 토크 연속 가정이 매우 보수적이다.
J2 는 유성 전단 1:5 가 있어 정격 = 전류 제한 1.2 × 5 × 0.94 기준 112.8 N·m. 팔 드라이버 24 V 레일 (결정 4A) 에서 D8 용량
(arm_check.JOINT_DRIVES['J2'].capacity()) 은 주 버스 36 V 직결이라 112.8 로 정격과 같다. 첨두는 같은 식에서 0.5 를 뺀 값.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from orchard_rover.shoulder_joint import (MOTOR_SHAFT_L, CAM_LOW_Z, J1_SPEED_DEG_S, OUT_PIN_FIT_MAX, PIN_BUSH_FIT_MAX,
                                          PIN_IN_BUSH_FIT_MAX,
                                          ShoulderParams, cam_input_torque_nm, elbow_params, j1_params, reducer_stack)

ETA = 0.8                 # 감속기 효율: robot-arm-spec.md 가정값, D7 실측 전 잠정
SPEED_DEG_S = 30.0        # 정격 출력 속도: robot-arm-spec.md J3 (확정). J2 는 27°/s 라 수명 계산에서 보수적
DISC_SHARE = 0.55         # 디스크 2장 중 큰 쪽 토크 분담: 위상·가공 오차 가정 (55:45) 잠정
K_LOAD = 1.3              # 핀 하중 집중 계수: 피치·프로파일 오차로 이상 분포보다 몰리는 양, 경험값 잠정
GATE_SF = 2.0             # docs/design-targets-qa.md D5
GATE_L10_H = 2000.0       # docs/design-targets-qa.md D5


@dataclass(frozen=True)
class Material:
    """접촉·굽힘 재료값. sigma_h_fat: 접촉 피로 한계 p0 (수명 ≥ 2,000 h 사이클)."""

    name: str
    E: float
    nu: float
    Sy: float
    sigma_h_fat: float
    source: str
    status: str


# 디스크: 7075 는 접촉 피로가 부족해 강재로 변경 (사양서의 "Al" 대체 — rated_results 의 값 참조)
SUJ2 = Material("SUJ2 담금질 HRC58", 206000.0, 0.3, 1200.0, 1500.0,
                "Sy 보수 추정 (JIS G4805 재료, 항복 미표기), σH 1500 = ISO 6336-5 표면경화강 ML 등급 수준", "잠정")
SCM440_HRC50 = Material("SCM440 고주파 표면경화 HRC50", 206000.0, 0.3, 785.0, 1100.0,
                        "Sy JIS G4053 조질 (심부), σH 1100 = ISO 6336-5 고주파경화강 ML 등급 수준", "잠정")
AL7075_T6 = Material("Al 7075-T6", 71700.0, 0.33, 503.0, 345.0,
                     "Sy ASM 데이터, σH = Juvinall 경험식 0.4·HB − 10 ksi (HB 150, 강 대상식을 준용)", "잠정")
AL6061_T6 = Material("Al 6061-T6", 69000.0, 0.33, 276.0, 170.0,
                     "Sy arm_check.YIELD_AL, σH 위 경험식 (HB 95) 준용", "잠정")
DOWEL = Material("다월핀 SUJ2 담금질", 206000.0, 0.3, 1200.0, 1500.0, "SUJ2 와 동일 가정, 품번 미확정", "잠정")

# 출력 플랜지·칼라: 저널+캡 17 mm 라 20~25 mm 판재에서 가공. 두꺼운 판재는 항복이 대표값보다 낮아 보수값 사용
AL7075_T651 = Material("Al 7075-T651 판재 (≤ 25 mm)", 71700.0, 0.33, 460.0, 345.0,
                       "Sy: ASM 대표값 503 을 두꺼운 판재 최소값 수준으로 낮춘 보수 가정 (MMPDS 원표 미확인)", "잠정")
STEEL_PIN_E, STEEL_PIN_NU = 206000.0, 0.3
FLANGE_MATERIAL = AL7075_T651
BUSH_SY = SUJ2.Sy         # J2 핀 부시 SUJ2 담금질 (디스크와 같은 보수 추정 1200 MPa), 잠정
FLANGE_TAU_U = 290.0      # 7075-T651 전단 강도 MPa: ASM 331 → 판재 최소 인장 약 530 × 0.55 로 보수 (잠정)
THREAD_DERATE = 0.8       # 탭 나사 하중 분포·너트 팽창 감율 (VDI 2230 의 C1·C3 범위에서 보수), 잠정
FLANGE_MU = 0.15          # 플랜지 ↔ 상완 측판 Al/Al 건조 마찰 (VDI 2230 표 범위 하단 쪽), 잠정
FLANGE_SLIP_K = 1.2       # 체결력 여유: 첨두 토크 미끄럼 한계 위에 팔 전단·모멘트 몫 (잠정)
ALPHA_A = 1.6             # 체결 계수 (토크 렌치 조임, VDI 2230 표 A8), 잠정
M6_AS, M6_RM = 20.1, 800.0     # M6 8.8 유효 단면적 mm², 최소 인장 강도 MPa (ISO 898-1, 확정)
M3_AS = 5.03
COLLAR_FM_MAX = 1200.0    # 칼라 M3 최대 체결력 N (도면 조임 토크 약 0.6 N·m 로 제한), 잠정
# 나사 치수 (ISO 965-1/-2, 6H/6g, 확정): (P, 수나사 외경 최소, 암나사 유효경 최대)
THREAD_M6 = (1.0, 5.794, 5.500)
THREAD_M3 = (0.5, 2.874, 2.775)
RIM_RATIO_MAX = 0.25      # 림 처짐 / 접촉 접근량 상한 — 강체 디스크 가정을 쓰는 범위 (잠정)
DISC_BEND_FAT = 600.0     # SUJ2 웨브 굽힘 피로 한도 보수값 ≈ 0.5·Sy (경험식, 잠정)

DISC_MATERIAL = SUJ2                 # 치형 와이어 컷 후 경화 (Al 디스크는 접촉 피로 미달)
CAM_SY = 785.0                       # 입력축(캠) SCM440 조질, JIS G4053 (잠정)
# 캠에 들어가는 축: J3 는 모터 축 (재질 미공개 → S45C 조질 상당 보수 가정, 잠정), J2 는 입력 슬리브 스터브
# (S45C 불림 JIS G4051 Sy 345 이상 → 같은 350 을 써도 보수 쪽 차이 1 % 라 공통값 유지, 잠정)
MOTOR_SHAFT_SY = 350.0
MOTOR_D_CUT = 7.5                    # Ø8 D-컷 평면 치수: J3 모터는 일반값 (미확인), J2 스터브는 이 값으로 가공 (설계값)
BOND_TAU = 15.0                      # 혐기성 접착 전단 강도 MPa: Loctite 648 카탈로그 25 의 보수값 (잠정)
BOND_DERATE = 0.5                    # 접착 설계 감율 (잠정)


def rated_torque_nm(p: ShoulderParams) -> float:
    """정격 출력 토크 N·m = 캠 입력 토크 (모터 토크 × 전단) × 실사용 50 % × 비 × 효율. shoulder_joint.export 와 동일."""
    return cam_input_torque_nm(p) * 0.5 * p.cyc.ratio * ETA


def peak_torque_nm(p: ShoulderParams) -> float:
    """모터 토크 전부 (전류 제한이 있으면 그 값) 가 출력으로 나올 때 (구속·충돌)."""
    return cam_input_torque_nm(p) * p.cyc.ratio * ETA


def brake_torque_nm(p: ShoulderParams, brake_nm: float) -> float:
    """모터 축 브레이크가 미끄러지기 전까지 감속기가 받을 수 있는 출력 토크 N·m (외력으로 역구동할 때).

    역구동은 손실이 반대로 걸려 외력 쪽이 커지므로 효율을 나누어 보수적으로 잡는다 (참고값, 게이트 아님).
    """
    g = p.prestage
    return brake_nm * (g.ratio / g.eta if g else 1.0) * p.cyc.ratio / ETA


def input_rpm(p: ShoulderParams, speed_deg_s: float = SPEED_DEG_S) -> float:
    """정격 출력 속도에서 입력축 rpm."""
    return speed_deg_s / 6.0 * p.cyc.ratio


def e_star(a: Material, b: Material) -> float:
    return 1.0 / ((1 - a.nu ** 2) / a.E + (1 - b.nu ** 2) / b.E)


def hertz_line_p0(force: float, length: float, r_eq: float, estar: float) -> float:
    """선접촉 Hertz 최대 압력 p0 (MPa)."""
    return math.sqrt(force * estar / (math.pi * length * r_eq))


def profile_radius(p: ShoulderParams, phi: float) -> float:
    """디스크 표면 곡률 반경: 양수 = 볼록, 음수 = 오목. 기준 곡선 ρ 를 Rr 오프셋한 값."""
    c = p.cyc
    R, N, Rr = c.r_pin_circle, c.pins, c.r_pin
    K = c.ecc * N / R
    S = math.sqrt(1 + K * K - 2 * K * math.cos(phi))
    denom = 1 + N * K * K - K * (N + 1) * math.cos(phi)
    if abs(denom) < 1e-9:
        return math.inf
    rho_base = R * S ** 3 / denom
    return rho_base - Rr


def min_convex_radius(p: ShoulderParams, n: int = 3600) -> float:
    """볼록부 최소 곡률 반경 — 양수여야 치형 언더컷 없음."""
    rho = (profile_radius(p, 2 * math.pi * (i + 0.5) / n) + p.cyc.r_pin for i in range(n))
    return min(r for r in rho if r > 0) - p.cyc.r_pin


def ring_pin_forces(p: ShoulderParams, t_disc: float, psi: float = 0.0) -> List[Tuple[float, float, float, float]]:
    """디스크 하나의 링 핀 힘 목록 [(φ, F, fx, fy)], 편심 방향 = +x 프레임.

    핀 i 위치 R(cosφ, sinφ), 힘 방향 (핀 → 피치점 (eN, 0)). 디스크 중심 (e, 0) 둘레 레버 ∝ sinφ/S.
    F_i = C·h_i, Σ F_i·h_i = t_disc (N·mm).
    """
    c = p.cyc
    R, N, e = c.r_pin_circle, c.pins, c.ecc
    rp = e * N
    K = rp / R
    engaged = []
    for k in range(N):
        phi = (2 * math.pi * k / N + psi) % (2 * math.pi)
        if 1e-9 < phi < math.pi - 1e-9:
            S = math.sqrt(1 + K * K - 2 * K * math.cos(phi))
            h = (rp - e) * math.sin(phi) / S
            engaged.append((phi, h))
    cf = t_disc / sum(h * h for _, h in engaged)
    out = []
    for phi, h in engaged:
        x, y = R * math.cos(phi), R * math.sin(phi)
        dx, dy = rp - x, -y
        n = math.hypot(dx, dy)
        F = cf * h
        out.append((phi, F, F * dx / n, F * dy / n))
    return out


def output_pin_forces(p: ShoulderParams, t_disc: float, psi: float = 0.0) -> List[Tuple[float, float]]:
    """디스크 하나의 출력 핀 힘 [(θ, F)] (편심 방향 성분, 물린 핀 절반)."""
    c = p.cyc
    r = c.r_out_pcd
    th = [(2 * math.pi * k / c.n_out_pins + psi) % (2 * math.pi) for k in range(c.n_out_pins)]
    eng = [t for t in th if math.sin(t) > 1e-9]
    cf = t_disc / sum((r * math.sin(t)) ** 2 for t in eng)
    return [(t, cf * r * math.sin(t)) for t in eng]


def cam_bearing_load(p: ShoulderParams, t_disc: float, n_phase: int = 240) -> Tuple[float, float]:
    """캠 베어링 반경 하중 (최대, 3제곱 평균) — 디스크 평형, 위상 전 구간 (N).

    출력 핀은 디스크를 −x 로만 민다 (핀이 홀 중심의 −x 쪽). 접선 성분 fy·e = 입력 토크이므로 효율 손실은
    fy 에만 반영한다 (T_in = T_out/(비·η)).
    """
    c = p.cyc
    loads = []
    for i in range(n_phase):
        psi = 2 * math.pi * i / (n_phase * c.pins)
        rf = ring_pin_forces(p, t_disc, psi)
        fx = sum(f[2] for f in rf)
        fy = sum(f[3] for f in rf)
        # 출력 핀 위상은 편심 회전각 기준이 다르므로 1 피치(45°) 전 구간을 별도로 평균
        psi_o = 2 * math.pi * i / (n_phase * c.n_out_pins)
        of = output_pin_forces(p, t_disc, psi_o)
        fx_out = sum(F for _, F in of)
        loads.append(math.hypot(fx - fx_out, fy / ETA))
    return max(loads), (sum(v ** 3 for v in loads) / len(loads)) ** (1 / 3)


def l10_hours(C: float, P: float, rpm: float) -> float:
    """ISO 281 볼 베어링 L10 (h). 3승."""
    return (C / P) ** 3 * 1e6 / (60.0 * rpm)


def max_ring_pin_force(p: ShoulderParams, t_disc: float) -> Tuple[float, float]:
    """물림 전 구간에서 링 핀 하나의 최대 힘 (K_LOAD 포함, N) 과 그 위치 φ (rad)."""
    c = p.cyc
    best = (0.0, 0.0)
    for i in range(241):
        psi = 2 * math.pi * i / (240 * c.pins)
        for phi, F, _, _ in ring_pin_forces(p, t_disc, psi):
            if F * K_LOAD > best[0]:
                best = (F * K_LOAD, phi)
    return best


def line_contact_approach(force: float, length: float, r1: float, r2: float, a: Material, b: Material) -> float:
    """두 원통 선접촉의 접근량 (mm): δ = 2F/(πL)·Σ (1−ν²)/E·(ln(4R/b) − 1/2). 오목면은 |R| 로 근사."""
    r_eq = 1 / (1 / r1 + 1 / r2)
    half_b = math.sqrt(4 * force * abs(r_eq) / (math.pi * length * e_star(a, b)))
    return 2 * force / (math.pi * length) * sum((1 - m.nu ** 2) / m.E * (math.log(4 * abs(r) / half_b) - 0.5)
                                                for m, r in ((a, r1), (b, r2)))


def _rim_beam(w: float, t: float, h_min: float, r_hole: float, n: int = 400) -> Tuple[float, float]:
    """원형 구멍 위 림: 양단 고정 보, 두께 h(x) = h_min + r − √(r² − x²), 분포 하중 w (N/mm).

    대칭이므로 반쪽 (중앙 x=0 ~ 끝 x=r). 끝 기울기 0 조건으로 중앙 모멘트를 구하고 굽힘 처짐은 두 번 적분,
    전단 처짐은 ∫ V/(κGA). 반환 (중앙 처짐 mm, 최대 굽힘 응력 MPa).
    """
    E = DISC_MATERIAL.E
    G = E / (2 * (1 + DISC_MATERIAL.nu))
    dx = r_hole / n
    xs = [(i + 0.5) * dx for i in range(n)]
    hs = [h_min + r_hole - math.sqrt(r_hole * r_hole - x * x) for x in xs]
    eis = [E * t * h ** 3 / 12 for h in hs]
    m_c = (w / 2) * sum(x * x / ei for x, ei in zip(xs, eis)) / sum(1 / ei for ei in eis)
    ms = [m_c - w * x * x / 2 for x in xs]
    slope = defl = 0.0
    for m, ei in zip(ms, eis):
        slope += m / ei * dx
        defl += slope * dx
    shear = sum(w * x / (5 / 6 * G * t * h) * dx for x, h in zip(xs, hs))
    sig = max(abs(6 * m / (t * h * h)) for m, h in zip(ms, hs))
    return abs(defl) + shear, sig


def disc_web(p: ShoulderParams, t_disc: float, f_out: float) -> Dict[str, float]:
    """경량 구멍 디스크의 웨브: 림 강성 비, 림·출력 홀 리가먼트·스포크 응력 (MPa). 구멍이 없으면 비 0.

    - 림: 최대 링 핀 힘 / 핀 피치 를 분포 하중으로 (_rim_beam). 비 = 림 처짐 / 같은 힘의 접촉 접근량.
    - 리가먼트 (출력 홀 ↔ 경량 구멍): 출력 핀 최대 힘 (접선 방향, 경량 구멍 쪽) 을 중앙에 받는 양단 고정 보,
      스팬 = 출력 홀 지름, 두께 = 최소 리가먼트.
    - 스포크 (경량 구멍 사이): 디스크 토크 접선력의 가이드 보 굽힘 + 링 핀 합력 (캠 베어링 하중) 을 2 개가
      나눠 받는 압축.
    """
    c = p.cyc
    f_ring, phi = max_ring_pin_force(p, t_disc)
    rd = profile_radius(p, phi)
    d_contact = line_contact_approach(f_ring, c.disc_t, c.r_pin, rd, DISC_MATERIAL, DOWEL)
    out = {"F_ring_max": f_ring, "d_contact_um": d_contact * 1000, "rim_ratio": 0.0, "rim_h_min": 0.0,
           "lig_out": 0.0, "spoke": 0.0, "spoke_leg": 0.0, "spoke_rim": 0.0, "spoke_lig": 0.0,
           "sig_rim": 0.0, "sig_lig": 0.0, "sig_spoke": 0.0, "sig_max": 0.0}
    if not c.n_light_holes:
        return out
    rh, dh, n = c.r_light_pcd, c.d_light_hole, c.n_light_holes
    h_min = c.r_root - (rh + dh / 2)
    d_rim, sig_rim = _rim_beam(f_ring / c.pin_pitch, c.disc_t, h_min, dh / 2)
    half = math.radians(c.light_hole_phase)
    dist = math.sqrt(c.r_out_pcd ** 2 + rh ** 2 - 2 * c.r_out_pcd * rh * math.cos(half))
    lig = dist - dh / 2 - c.d_out_hole / 2
    spoke = 2 * rh * math.sin(math.pi / n) - dh
    # 스포크 구멍 (R13): 스포크를 두 다리로 나눈다 → 스포크 폭 = 다리 2 개 합 (보수: 다리를 따로 굽는 보로 봄).
    # 출력 홀과 지름 방향 리가먼트, 구멍 위 림 살 (경량 구멍 위 h_min 이상이어야 림 강성 비가 그대로) 도 본다
    leg = rim_spoke = lig_spoke = 0.0
    if c.n_spoke_holes:
        rs, ds = c.r_spoke_pcd, c.d_spoke_hole
        d_ls = math.sqrt(rs ** 2 + rh ** 2 - 2 * rs * rh * math.cos(half))
        leg = d_ls - dh / 2 - ds / 2
        spoke = min(spoke, 2 * leg)
        lig_spoke = rs - ds / 2 - (c.r_out_pcd + c.d_out_hole / 2)
        rim_spoke = c.r_root - (rs + ds / 2)
        lig = min(lig, lig_spoke)
    span = c.d_out_hole
    sig_lig = (f_out * span / 8) * 6 / (c.disc_t * lig * lig)
    f_t = t_disc * K_LOAD / (rh * n)
    p_max, _ = cam_bearing_load(p, t_disc)
    sig_spoke = (f_t * dh / 2) * 6 / (c.disc_t * spoke ** 2) + p_max / (2 * spoke * c.disc_t)
    out.update({"rim_ratio": d_rim / d_contact, "rim_h_min": h_min, "lig_out": lig, "spoke": spoke,
                "spoke_leg": leg, "spoke_rim": rim_spoke, "spoke_lig": lig_spoke,
                "sig_rim": sig_rim, "sig_lig": sig_lig, "sig_spoke": sig_spoke,
                "sig_max": max(sig_rim, sig_lig, sig_spoke)})
    return out


def thread_strip_area(thread: Tuple[float, float, float], length: float) -> float:
    """암나사 전단 면적 mm² (Machinery's Handbook): π·n·L·Ds·[1/(2n) + 0.57735(Ds − En)]."""
    pitch, ds_min, en_max = thread
    n = 1 / pitch
    return math.pi * n * length * ds_min * (1 / (2 * n) + 0.57735 * (ds_min - en_max))


def flange_checks(p: ShoulderParams, f_out: float, arm: float, mat: Material = FLANGE_MATERIAL,
                  tau_u: float = FLANGE_TAU_U) -> Dict[str, float]:
    """Al 출력 플랜지·칼라: 핀 박힘부 지압 + 압입, 상완 측판 M6 탭, 칼라 M3 탭.

    f_out: 출력 핀 최대 힘 (N), arm: 저널 면 ~ 먼 디스크 중심 (mm). 칼라 3 은 핀 지지로 보지 않음 (보수).
    """
    c = p.cyc
    d, l = c.d_out_pin, p.out_pin_seat
    bush = {}
    if p.pin_bush_od:
        # 강 부시 (M3): Al 이 받는 지압 면은 부시 바깥지름. 압입은 핀 | 부시 | Al 3 겹 원통 (Lamé) 로 Al 면압을 구한다
        db = p.pin_bush_od
        wall = p.output_bearing[0] / 2 - (c.r_out_pcd + db / 2)
        p_bear = f_out / (db * l) * (4 + 6 * arm / l)
        p_pin, p_fit = _bush_fit_pressures(d, db, db + 2 * wall, mat)
        k = ((db + 2 * wall) ** 2 + db ** 2) / ((db + 2 * wall) ** 2 - db ** 2)
        s_t, s_r = p_fit * k, -p_fit
        vm_fit = math.sqrt(s_t * s_t + s_r * s_r - s_t * s_r)
        a2, b2 = (d / 2) ** 2, (db / 2) ** 2
        sb_t, sb_r = (p_pin * (a2 + b2) - 2 * p_fit * b2) / (b2 - a2), -p_pin      # 부시 안쪽 면 (최대)
        vm_bush = math.sqrt(sb_t * sb_t + sb_r * sb_r - sb_t * sb_r)
        p_bear_pin = f_out / (d * l) * (4 + 6 * arm / l)
        bush = {"bush_od": db, "bush_p_pin": p_pin, "bush_vm_fit": vm_bush, "bush_p_bear": p_bear_pin,
                "SF_bush": BUSH_SY / (p_bear_pin + vm_bush)}
    else:
        p_bear = f_out / (d * l) * (4 + 6 * arm / l)
        wall = p.output_bearing[0] / 2 - (c.r_out_pcd + d / 2)
        D = d + 2 * wall
        k = (D * D + d * d) / (D * D - d * d)
        p_fit = OUT_PIN_FIT_MAX / (d * ((k + mat.nu) / mat.E + (1 - STEEL_PIN_NU) / STEEL_PIN_E))
        s_t, s_r = p_fit * k, -p_fit
        vm_fit = math.sqrt(s_t * s_t + s_r * s_r - s_t * s_r)
    # M6 × flange_bolt_n: 첨두 토크 (모터 토크 전부) 를 마찰로 전달하는 최소 체결력 → 최대 = × α_A
    r_b, n_b = p.flange_bolt_pcd / 2, p.flange_bolt_n
    f_min = peak_torque_nm(p) * 1000 / (FLANGE_MU * n_b * r_b) * FLANGE_SLIP_K
    f_max = f_min * ALPHA_A
    l_m6 = p.flange_cap_t - 0.5 - 0.5            # 캡 − 하면 릴리프 − 입구 모따기
    strip_m6 = tau_u * thread_strip_area(THREAD_M6, l_m6) * THREAD_DERATE
    l_m3 = p.out_lift - 0.5                       # 칼라 두께 − 입구 모따기
    strip_m3 = tau_u * thread_strip_area(THREAD_M3, l_m3) * THREAD_DERATE
    return {"p_pin_bear": p_bear, "p_pin_fit": p_fit, "vm_pin_fit": vm_fit, "journal_wall": wall,
            "m6_engage": l_m6, "m6_strip_N": strip_m6, "m6_FM_min_N": f_min, "m6_FM_max_N": f_max,
            "m6_tighten_Nm": 0.2 * math.sqrt(f_min * f_max) * 6 / 1000,
            "m6_strip_vs_bolt_break": strip_m6 / (M6_AS * M6_RM),
            "m3_strip_N": strip_m3, "m3_strip_vs_bolt_break": strip_m3 / (M3_AS * M6_RM),
            **bush,
            "SF_flange_pin_bearing": mat.Sy / (p_bear + p_fit), "SF_flange_pin_fit": mat.Sy / vm_fit,
            "SF_flange_thread": strip_m6 / f_max, "SF_collar_thread": strip_m3 / COLLAR_FM_MAX}


def _u_cyl(r: float, ri: float, ro: float, pi: float, po: float, E: float, nu: float) -> float:
    """두꺼운 원통 (평면 응력) 반경 변위 mm: 내압 pi, 외압 po. ri = 0 이면 속이 찬 원통."""
    if ri == 0.0:
        return -(1 - nu) * po * r / E
    d = ro * ro - ri * ri
    return ((1 - nu) * (pi * ri * ri - po * ro * ro) * r / d + (1 + nu) * ri * ri * ro * ro * (pi - po) / (d * r)) / E


def _bush_fit_pressures(d: float, db: float, dout: float, mat: Material) -> Tuple[float, float]:
    """핀 (강, Ø d) | 부시 (강, d~db) | Al 링 (db~dout) 의 접촉 면압 (핀↔부시, 부시↔Al) MPa.

    죔새는 최대값: 핀 PIN_IN_BUSH_FIT_MAX, 부시 PIN_BUSH_FIT_MAX (지름). Al 링 바깥지름은 저널 벽까지만 본다 (보수).
    """
    a, b, c = d / 2, db / 2, dout / 2
    Es, ns = STEEL_PIN_E, STEEL_PIN_NU

    def gaps(p1: float, p2: float) -> Tuple[float, float]:
        g1 = _u_cyl(a, a, b, p1, p2, Es, ns) - _u_cyl(a, 0.0, a, 0.0, p1, Es, ns)
        g2 = _u_cyl(b, b, c, p2, 0.0, mat.E, mat.nu) - _u_cyl(b, a, b, p1, p2, Es, ns)
        return g1, g2

    t1, t2 = PIN_IN_BUSH_FIT_MAX / 2, PIN_BUSH_FIT_MAX / 2
    g0 = gaps(0.0, 0.0)
    ga, gb = gaps(1.0, 0.0), gaps(0.0, 1.0)
    m11, m21 = ga[0] - g0[0], ga[1] - g0[1]
    m12, m22 = gb[0] - g0[0], gb[1] - g0[1]
    det = m11 * m22 - m12 * m21
    p1 = (t1 * m22 - m12 * t2) / det
    p2 = (m11 * t2 - m21 * t1) / det
    return p1, p2


def _contact_ring(p: ShoulderParams, t_disc: float, amp: float = 1.0) -> Dict[str, float]:
    """링 핀 ↔ 디스크 치면: 물림 전 구간의 최대 p0 와 그 위치. amp: 림 유연성에 의한 핀 힘 증가 (1 + x)."""
    c = p.cyc
    es = e_star(DISC_MATERIAL, DOWEL)
    worst = {"p0": 0.0, "F": 0.0, "phi_deg": 0.0, "r_eq": 0.0}
    for i in range(241):
        psi = 2 * math.pi * i / (240 * c.pins)
        for phi, F, _, _ in ring_pin_forces(p, t_disc, psi):
            Fk = F * K_LOAD * amp
            rd = profile_radius(p, phi)
            curv = 1 / c.r_pin + (1 / rd if rd > 0 else -1 / abs(rd))
            if curv <= 0:
                continue
            p0 = hertz_line_p0(Fk, c.disc_t, 1 / curv, es)
            if p0 > worst["p0"]:
                worst = {"p0": p0, "F": Fk, "phi_deg": math.degrees(phi), "r_eq": 1 / curv}
    return worst


def _beam_reactions(p: ShoulderParams, F1: float, F2: float) -> Dict[str, float]:
    """입력축 양단 단순 지지: 디스크 중심 z1·z2 에 서로 반대 방향 F1·F2 (같은 평면 근사)."""
    st = reducer_stack(p)
    za = sum(st["support_a"]) / 2
    zb = sum(st["support_b"]) / 2
    z1 = sum(st["disc_1"]) / 2
    z2 = sum(st["disc_2"]) / 2
    span = zb - za
    Rb = (F1 * (z1 - za) - F2 * (z2 - za)) / span
    Ra = -(F1 - F2) - Rb
    return {"Ra": abs(Ra), "Rb": abs(Rb),
            "M1": abs(Ra * (z1 - za)), "M2": abs(Rb * (zb - z2)),
            "za": za, "zb": zb, "z1": z1, "z2": z2, "span": span}


def _vm(M: float, T: float, d_o: float, d_i: float = 0.0) -> float:
    """중공 원형 단면 von Mises (MPa)."""
    i4 = 1 - (d_i / d_o) ** 4
    sig = 32 * M / (math.pi * d_o ** 3 * i4)
    tau = 16 * T / (math.pi * d_o ** 3 * i4)
    return math.sqrt(sig * sig + 3 * tau * tau)


def evaluate(p: ShoulderParams, t_out_nm: Optional[float] = None,
             speed_deg_s: float = SPEED_DEG_S) -> Dict[str, float]:
    """주어진 출력 토크 (기본 정격) 와 출력 속도 (기본 30°/s) 에서 응력·안전율·수명."""
    c = p.cyc
    t_out = (rated_torque_nm(p) if t_out_nm is None else t_out_nm) * 1000.0
    t_big = DISC_SHARE * t_out
    t_small = (1 - DISC_SHARE) * t_out
    t_in = t_out / c.ratio / ETA                      # 모터 토크 N·mm

    # --- 출력 핀 최대 힘 (디스크 웨브·출력 홀·플랜지에서 공통)
    of_max = max(F for psi in (0.0, math.pi / c.n_out_pins)
                 for _, F in output_pin_forces(p, t_big, psi)) * K_LOAD

    # --- 디스크 웨브 (경량 구멍): 림 강성 비 x 만큼 링 핀 힘을 키워 아래 접촉·핀 판정에 반영
    web = disc_web(p, t_big, of_max)
    amp = 1.0 + web["rim_ratio"]
    sf_disc_web = DISC_BEND_FAT / web["sig_max"] if web["sig_max"] > 0 else math.inf

    # --- 링 핀 ↔ 치면
    cr = _contact_ring(p, t_big, amp)
    sf_ring_static = 1.67 * DISC_MATERIAL.Sy / cr["p0"]
    sf_ring_fatigue = DISC_MATERIAL.sigma_h_fat / cr["p0"]

    # --- 출력 핀 ↔ 디스크 홀 (오목-볼록)
    r_pin, r_hole = c.d_out_pin / 2, c.d_out_hole / 2
    r_eq_out = 1 / (1 / r_pin - 1 / r_hole)
    p0_out = hertz_line_p0(of_max, c.disc_t, r_eq_out, e_star(DISC_MATERIAL, DOWEL))
    sf_out_contact = min(1.67 * DISC_MATERIAL.Sy, DISC_MATERIAL.sigma_h_fat) / p0_out

    # --- 출력 핀 굽힘 (저널 면 외팔보, 먼 디스크 중심까지). 칼라 3 은 물림 길이로 보지 않음
    st = reducer_stack(p)
    arm_far = st["output_bearing"][0] - (st["disc_1"][0] + st["disc_1"][1]) / 2
    m_pin = of_max * arm_far
    sig_pin = 32 * m_pin / (math.pi * c.d_out_pin ** 3)
    sf_out_pin = DOWEL.Sy / sig_pin

    # --- 링 핀 굽힘: 포켓 등받이가 있어 실제 작음. 보수적으로 양단 단순 지지 (스팬 L, 디스크 중심 하중)
    F_ring = cr["F"]
    L = c.cavity_len
    a = c.end_gap + c.disc_t / 2
    m_ring = F_ring * a * (L - a) / L
    sig_ring = 32 * m_ring / (math.pi * (2 * c.r_pin) ** 3)
    sf_ring_pin = DOWEL.Sy / sig_ring

    # --- 캠 베어링
    p_max, p_eq = cam_bearing_load(p, t_big)
    n_rel = input_rpm(p, speed_deg_s) * (1 + 1 / c.ratio)   # 내·외륜 상대 회전
    l10_cam = l10_hours(c.cam_brg.Cr, p_eq, n_rel)     # 위상에 따른 변동 → 3제곱 평균 하중 (ISO 281)
    s0_cam = c.cam_brg.C0 / p_max

    # --- 입력축 (양단 지지)
    p_small_max, _ = cam_bearing_load(p, t_small)
    # 어느 디스크가 큰 몫을 받을지 모르므로 두 경우 중 큰 값
    b12, b21 = _beam_reactions(p, p_max, p_small_max), _beam_reactions(p, p_small_max, p_max)
    beam = {k: max(b12[k], b21[k]) for k in ("Ra", "Rb", "M1", "M2")}
    beam.update({k: b12[k] for k in ("za", "zb")})
    # 로브 단면: 저널 Ø15 편심 e, 보어 Ø8 → 얇은 쪽 기준 등가 Ø(15−2e). 보어 끝(모터 축) 위까지는 비틀림 전부
    d_lobe = c.d_cam_journal - 2 * c.ecc
    vm_lobe = _vm(max(beam["M1"], beam["M2"]), t_in, d_lobe, p.motor_shaft_d)
    z_lobe = st["cam_bearing_1"][0]
    m_hub = beam["Ra"] * (z_lobe - beam["za"])
    vm_hub = _vm(m_hub, t_in, p.support_bearing.d, p.motor_shaft_d)
    vm_journal_b = _vm(beam["Rb"] * (beam["zb"] - st["cam_bearing_2"][1]), 0.0, p.support_bearing.d)
    sf_shaft = CAM_SY / max(vm_lobe, vm_hub, vm_journal_b)
    # 캠 입력 축 (J3 모터 축 / J2 슬리브 스터브): 비틀림만 (굽힘은 양단 지지 베어링이 받음). D-컷 등가 Ø7.5
    tau_motor = 16 * t_in / (math.pi * MOTOR_D_CUT ** 3)
    sf_motor_shaft = MOTOR_SHAFT_SY / (math.sqrt(3) * tau_motor)
    # 모터 축 ↔ 캠 체결 (D3): 혐기성 접착 + D-컷 형상 고정. 접착만으로 판정, 형상 고정은 여유
    engage = MOTOR_SHAFT_L - CAM_LOW_Z
    t_bond = BOND_TAU * BOND_DERATE * math.pi * p.motor_shaft_d * engage * p.motor_shaft_d / 2
    sf_bond = t_bond / t_in

    # --- 입력 지지 베어링 L10
    s = p.support_bearing
    l10_a = l10_hours(s.Cr, max(beam["Ra"], 1.0), n_rel)
    l10_b = l10_hours(s.Cr, max(beam["Rb"], 1.0), n_rel)

    # --- Al 출력 플랜지·칼라
    fl = flange_checks(p, of_max, arm_far)

    sf_all = {"ring_contact_static": sf_ring_static, "ring_contact_fatigue": sf_ring_fatigue,
              "output_hole_contact": sf_out_contact, "output_pin_bending": sf_out_pin,
              "ring_pin_bending": sf_ring_pin, "input_shaft": sf_shaft, "motor_shaft": sf_motor_shaft,
              "shaft_bond": sf_bond, "disc_web": sf_disc_web,
              **{k[3:]: v for k, v in fl.items() if k.startswith("SF_")}}
    return {
        "t_out_nm": t_out / 1000.0, "t_in_nm": t_in / 1000.0, "rpm_in": input_rpm(p, speed_deg_s),
        "K1": c.ecc * c.pins / c.r_pin_circle,
        "p0_ring": cr["p0"], "F_ring": cr["F"], "phi_ring_deg": cr["phi_deg"], "r_eq_ring": cr["r_eq"],
        "p0_out": p0_out, "F_out": of_max, "sig_out_pin": sig_pin, "sig_ring_pin": sig_ring,
        "P_cam": p_max, "P_cam_eq": p_eq, "L10_cam_h": l10_cam, "s0_cam": s0_cam,
        "vm_lobe": vm_lobe, "vm_hub": vm_hub, "vm_journal_b": vm_journal_b, "R_a": beam["Ra"], "R_b": beam["Rb"],
        "L10_support_a_h": l10_a, "L10_support_b_h": l10_b,
        "bond_capacity_nm": t_bond / 1000.0, "shaft_engage_mm": engage,
        **{f"web_{k}": v for k, v in web.items()},
        **{f"flange_{k}": v for k, v in fl.items() if not k.startswith("SF_")},
        **{f"SF_{k}": v for k, v in sf_all.items()},
        "SF_min": min(sf_all.values()),
    }


SLEEVE_SY = 345.0          # 입력 슬리브 S45C 불림 최소 항복 (JIS G4051), 잠정
KEY_L = 25.0               # 기어 출력축 키 유효 길이: 판매처 미기재 → 60 프레임 유성 일반값 (DIN 6885 A 5×5×25), 잠정
KEY_H, KEY_T1 = 5.0, 3.0   # DIN 6885 A 5×5: 높이, 축 키홈 깊이 (확정 규격값)


J2_BRAKE_NM = 0.55        # J2 모터축 브레이크 (arm_check.JOINT_DRIVES['J2'].brake_nm 와 같은 값, 잠정 품번 미선정)


def prestage_checks(p: ShoulderParams, brake_nm: float = J2_BRAKE_NM) -> Dict[str, float]:
    """J2 유성 전단·입력 슬리브 점검 (D5 게이트 밖, 보고용). 토크 N·m, 응력 MPa.

    - 기어 출력 토크: 전류 제한 시 / 제한이 풀린 홀딩 전부 / 브레이크 역구동, 판매처 허용 토크와 비교
    - 슬리브 키 측면 지압 p = 2T/(d·(h − t1)·l) (허브 쪽), S45C 항복 대비
    - 슬리브 몸통 비틀림 (Ø26 중공 Ø14, 키홈 무시)
    """
    g = p.prestage
    if g is None:
        return {}
    t_lim = cam_input_torque_nm(p)
    t_full = p.motor_holding * g.ratio * g.eta
    t_brake = brake_nm * g.ratio / g.eta
    worst = max(t_lim, t_brake)
    p_key = 2 * worst * 1000 / (g.out_shaft_d * (KEY_H - KEY_T1) * KEY_L)
    from orchard_rover.shoulder_joint import SLEEVE_OD
    tau = 16 * worst * 1000 * SLEEVE_OD / (math.pi * (SLEEVE_OD ** 4 - g.out_shaft_d ** 4))
    return {"gear_out_limited": t_lim, "gear_out_full_holding": t_full, "gear_out_brake": t_brake,
            "gear_max": g.max_torque, "SF_gear_limited": g.max_torque / t_lim,
            "SF_gear_full_holding": g.max_torque / t_full, "SF_gear_brake": g.max_torque / t_brake,
            "key_pressure": p_key, "SF_key": SLEEVE_SY / p_key,
            "sleeve_tau": tau, "SF_sleeve": SLEEVE_SY / (math.sqrt(3) * tau),
            "motor_rpm": input_rpm(p, 27.0) * g.ratio,
            "out_peak_full_holding": p.motor_holding * g.ratio * g.eta * p.cyc.ratio * ETA,
            "out_brake": brake_torque_nm(p, brake_nm)}


def joint_params() -> Dict[str, Tuple[ShoulderParams, float]]:
    """사이클로이드 관절별 (파라미터, 수명 계산 출력 속도 °/s)."""
    return {"J1": (j1_params(), J1_SPEED_DEG_S), "J2": (ShoulderParams(), SPEED_DEG_S),
            "J3": (elbow_params(), SPEED_DEG_S)}


def rated_results() -> Dict[str, Dict[str, float]]:
    """J1·J2·J3 정격 판정."""
    return {j: evaluate(p, speed_deg_s=v) for j, (p, v) in joint_params().items()}


def peak_results() -> Dict[str, Dict[str, float]]:
    """모터 홀딩 토크 전부가 전달될 때 (참고: 구속·충돌, 게이트 아님)."""
    return {j: evaluate(p, peak_torque_nm(p), v) for j, (p, v) in joint_params().items()}


def min_sf() -> float:
    """게이트 D5-contact: J1·J2·J3 전 항목의 최소 안전율 (접촉·핀 굽힘·입력축)."""
    return min(r["SF_min"] for r in rated_results().values())


def min_cam_l10_h() -> float:
    """게이트 D5-l10: J1·J2·J3 캠 베어링 L10 최소 (h)."""
    return min(r["L10_cam_h"] for r in rated_results().values())
