"""1차 밑동 제초 장치 (S22) 와 적재대 (S23) 설계 계산 — 2026-11-19 범위 변경 B 단계.

구성 (docs/weeder-design.md, 모두 `잠정`):
- 차체 옆 (기본 오른쪽, 앞쪽 절반) 에 붙인 가로 붐 + 좌우 슬라이드 1축 (벨트 구동, 브레이크 모터).
- 슬라이드 끝에 줄날 예초 헤드 (BLDC, 지름 350 mm, 헤드 0.79 kg 이하 — weeding-reach 와 같은 한도).
- 헤드 앞에 촉수 (feeler) 가 나무를 먼저 만나면 슬라이드가 헤드를 당겨 나무를 비켜 가고, 지나면 다시 민다 (능동).
- 슬라이드가 늦거나 멈춰도 헤드는 스프링 복귀 스윙 암에 달려 나무에 닿으면 뒤로 돈다 (수동 보호, 접촉력 한도).

이 모듈은 치수·속도·전력·전도·질량 어림과 판정만 한다. 값은 측정 전 제안값이다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Tuple

G = 9.81

# 과수원 (usage-definition 6절 항공사진 판독, weed_reach 와 같은 가정)
ROW_SPACING = 4000.0          # 열 간 mm
CANOPY_HALF = 800.0           # 수관 반폭 mm (가정)
TREE_SPACING = 1500.0         # 주 간 mm (가정)
TRUNK_R = 80.0                # 밑동 반경 mm (가정)
AREA_M2 = 26_400.0            # 8천 평 (사용자 답)

# 차체 (weed_reach.BODY_BOX, rocker_bogie_params 휠 중심 Y 529)
BODY_HALF_W = 591.0           # 앞 포크 바깥 면 (차체에서 가장 바깥, 서스펜션 가동 범위 포함)
WHEEL_Y = 529.0
FRAME_HALF_W = 400.0          # 프레임 레일 바깥 면 (SuspensionParams.frame_half_w, 시험이 대조)
Z_LOW_RAIL = (290.0, 330.0)   # 하단 레일 (z_frame_low_rail 310 ± 20)
Z_TOP_RAIL_TOP = 720.0        # 상단 레일 윗면 (z_frame_top_rail 700 + 20) = 적재대 받침 윗면
# 앞 바퀴·포크·로커 판이 서스펜션 가동 범위 (로커 ±14° × 보기 ±15°) 에서 X 250~450, Y 400~660 에 올라오는 최고 높이
# (2026-11-19 C 단계 CAD 측정: 바퀴 윗면 364, 로커 판 322, 포크 315). 붐·레일은 이 위로 F11 간격 15 이상 띄운다
SUSPENSION_TOP_Z = 364.0


@dataclass(frozen=True)
class Part:
    name: str
    kg: float
    y: float          # 차체 중심에서 옆으로 mm (장착 쪽 +, 실제 Y = side × y)
    z: float          # 지면 위 mm
    status: str       # listing / estimate
    note: str = ""
    x: float = 0.0    # 차체 앞뒤 mm (구동체 좌표 X)
    moves: bool = False   # 슬라이드와 함께 움직임 (URDF weeder_head 링크)


@dataclass(frozen=True)
class WeederParams:
    # 주행 위치: 차체 옆면이 나무 열 선에서 이만큼 떨어져 달린다 (수관 끝 + 여유, 차체가 수관 밑에 들어가지 않음)
    canopy_clear: float = 100.0
    # 헤드
    head_d: float = 350.0             # 줄날 절단 지름 (어림, 시판 36 V 예초기 300~400)
    head_kg: float = 0.79             # weeding-reach 한도와 같음
    head_avg_w: float = 350.0         # 제초 중 평균 (어림, 시판 36 V 예초기 300~500 W)
    head_peak_w: float = 500.0
    cut_z: float = 60.0               # 절단 높이 (S22 30~100)
    # 슬라이드 (헤드 중심 위치를 차체 옆면에서 잰 거리)
    slide_min: float = 450.0
    slide_max: float = 950.0
    slide_speed: float = 0.8          # m/s (벨트 구동 어림)
    slide_accel: float = 3.0          # m/s²
    slide_avg_w: float = 30.0
    # 촉수
    feeler_lead: float = 550.0        # 헤드 중심보다 진행 방향 앞 mm (450 이면 비킴 비 0.82 미달, 2026-11-19)
    trunk_margin: float = 50.0        # 헤드 끝과 밑동 사이 여유 mm
    # 수동 스윙 암
    swing_arm: float = 300.0          # 축 → 헤드 중심 mm
    contact_force_max: float = 30.0   # 나무 껍질 보호 한도 N (잠정, 측정 필요)
    # 주행
    weed_speed: float = 0.25          # m/s
    grade_deg: float = 3.0            # 평균 경사 (power_budget 전정 작업과 같음)
    mount_x: float = 350.0            # 붐 장착 X (차체 앞쪽 절반)
    # 장착 (2026-11-19 C 단계, 전체 CAD 통합). side −1 = 오른쪽 (구동체 −Y). 장착판은 오른쪽 상·하단 레일 바깥 면에
    # T너트로 붙고, 붐과 레일은 앞 바퀴·포크·로커 판 위로 지난다 (B 단계 Z 350 은 포크 바깥 면에 붙고 바퀴 가동 범위와 겹침)
    side: float = -1.0
    z_rail: float = 420.0             # 슬라이드 레일 중심 높이 (아래 면 400 = 서스펜션 최고 364 + 36)
    rail_len: float = 800.0           # WD-03 레일 800
    rail_y0: float = 600.0            # 레일 안쪽 끝 (포크 바깥 면 591 + 9). 붐이 장착판 → 여기까지
    plate_t: float = 8.0              # 장착판 (레일 바깥 면 Y 400 에 붙음)
    carriage_len: float = 100.0


P = WeederParams()


# ---------------------------------------------------------------------------
# 기하
# ---------------------------------------------------------------------------
def edge_to_trunk_line(p: WeederParams = P) -> float:
    """주행 중 차체 옆면 → 나무 열 선 거리 mm."""
    return CANOPY_HALF + p.canopy_clear


def head_r(p: WeederParams = P) -> float:
    return p.head_d / 2.0


def retract_clear(p: WeederParams = P) -> float:
    """밑동을 비켜 갈 때 헤드 중심이 열 선에서 떨어져야 하는 거리 mm."""
    return TRUNK_R + head_r(p) + p.trunk_margin


def geometry(p: WeederParams = P) -> Dict[str, float]:
    e = edge_to_trunk_line(p)
    need_out = e                          # 헤드 중심을 열 선 위에
    need_in = e - retract_clear(p)        # 밑동 비킴
    band_b = e - (head_r(p) + head_r(p))  # 두 번째 통과: 열 선에서 헤드 지름만큼 바깥 띠
    return {"edge_to_line": e, "need_out": need_out, "need_in": need_in, "band_b_center": band_b,
            "stroke": p.slide_max - p.slide_min, "ok_out": p.slide_max >= need_out,
            "ok_in": p.slide_min <= need_in, "ok_band_b": p.slide_min <= band_b <= p.slide_max,
            "head_center_from_body_c": BODY_HALF_W + p.slide_max}


def coverage(p: WeederParams = P) -> Dict[str, float]:
    """한 열을 한쪽 통로에서 지날 때 깎이는 띠 (열 선 기준 mm). A = 열 선 통과, B = 바깥 띠."""
    r = head_r(p)
    g = geometry(p)
    a = (-r, r)
    b_c = g["edge_to_line"] - g["band_b_center"]
    b = (b_c - r, b_c + r)
    return {"pass_a_from": a[0], "pass_a_to": a[1], "pass_b_from": b[0], "pass_b_to": b[1],
            "under_canopy_covered_to": b[1], "canopy_half": CANOPY_HALF,
            "gap_to_canopy_edge": max(0.0, CANOPY_HALF - b[1])}


def mount_layout(p: WeederParams = P, slide: float = None) -> Dict[str, float]:
    """장착 치수 (장착 쪽 +Y 로 잰 값, mm). slide = 헤드 중심의 차체 옆면 거리 (기본 slide_max, CAD 자세)."""
    s = p.slide_max if slide is None else slide
    e = BODY_HALF_W
    head_y = e + s
    pivot_y = head_y - p.swing_arm
    return {"plate_y0": FRAME_HALF_W, "plate_y1": FRAME_HALF_W + p.plate_t, "boom_y1": p.rail_y0,
            "rail_y0": p.rail_y0, "rail_y1": p.rail_y0 + p.rail_len, "rail_z0": p.z_rail - 20.0,
            "rail_z1": p.z_rail + 20.0, "pivot_y": pivot_y, "head_y": head_y,
            "carriage_z0": p.z_rail - 20.0 - 30.0, "arm_z": 200.0, "plate_z0": Z_LOW_RAIL[0] + 4.0,
            "plate_z1": Z_TOP_RAIL_TOP}


def slide_fits(p: WeederParams = P) -> Dict[str, float]:
    """캐리지 (스윙 축) 가 슬라이드 끝에서 끝까지 레일 안에 있고, 붐·레일이 서스펜션 위로 15 mm 이상 뜨는가."""
    lo, hi = mount_layout(p, p.slide_min), mount_layout(p, p.slide_max)
    c = 0.5 * p.carriage_len
    return {"carriage_in": lo["pivot_y"] - c - lo["rail_y0"], "carriage_out": hi["rail_y1"] - hi["pivot_y"] - c,
            "over_suspension": lo["rail_z0"] - SUSPENSION_TOP_Z}


def trunk_shadow_mm(p: WeederParams = P) -> float:
    """밑동 둘레에서 헤드가 못 들어가는 반경 (어림) = 밑동 반경 + 여유. 줄날이 헤드 밖 몇 cm 를 더 치지만 넣지 않았다."""
    return TRUNK_R + p.trunk_margin


# ---------------------------------------------------------------------------
# 촉수 → 슬라이드 비킴 시간
# ---------------------------------------------------------------------------
def _move_time(dist_m: float, v: float, a: float) -> float:
    """사다리꼴 속도 이동 시간 (s)."""
    d_acc = v * v / a
    if dist_m <= d_acc:
        return 2.0 * math.sqrt(dist_m / a)
    return dist_m / v + v / a


def dodge_check(p: WeederParams = P, detect_s: float = 0.05) -> Dict[str, float]:
    """촉수가 밑동에 닿은 뒤 헤드가 밑동 앞에 이르기 전에 비킴을 끝내는가.

    여유 시간 = (촉수 앞섬 − 밑동 반경 − 헤드 반경 − 여유) / 주행 속도 − 감지 지연.
    """
    avail = (p.feeler_lead - TRUNK_R - head_r(p) - p.trunk_margin) / 1000.0 / p.weed_speed - detect_s
    need = _move_time(retract_clear(p) / 1000.0, p.slide_speed, p.slide_accel)
    return {"available_s": avail, "needed_s": need, "margin": avail / need if need else math.inf,
            "max_speed_mps": (p.feeler_lead - TRUNK_R - head_r(p) - p.trunk_margin) / 1000.0 / (need + detect_s)}


# SF-16 슬라이드 힘 제한 (2026-11-24). 드라이버 전류 제한 (SDO 0x6073) 과 firmware orc_config.h 의 값과 같게 둔다.
SLIDE_LEAD_MM = 70.0          # igus ZLW-1040 70 mm/rev (ORC_SLIDE_MM_PER_REV)
SLIDE_MOTOR_NM = 2.3          # Leadshine CS-M22323B 정지 토크, 정격 5 A (leadshine.com)
SLIDE_CURRENT_FRAC = 0.45     # ORC_SLIDE_CURRENT_PERMILLE 450
SLIDE_FORCE_MAX_N = 100.0     # SF-16 추력 한도
SLIDE_CARRIAGE_KG = 0.5       # ZLW-1040 캐리지 어림 (슬라이드 3.35 kg 에 포함)
SLIDE_ROTOR_KGM2 = 4.6e-5     # NEMA23 2.3 N·m 회전자 관성 어림 (460 g·cm²)


def slide_force(p: WeederParams = P, mu: float = 0.25, load_factor: float = 3.0, eff: float = 0.9) -> Dict[str, float]:
    """SF-16: 전류 제한 추력이 100 N 아래이면서 0.8 m/s·3 m/s² 이동에 필요한 힘을 넉넉히 넘는가.

    한도 쪽은 벨트 효율 1 (가장 큰 힘), 필요 쪽은 효율 eff 로 셈. 마찰은 drylin 미끄럼 μ 와 외팔 모멘트로
    늘어난 수직 하중 (load_factor) 어림. 고속 토크 저하는 J7-16 에서 측정.
    """
    moving = sum(q.kg for q in parts(p) if q.moves) + SLIDE_CARRIAGE_KG
    t_lim = SLIDE_CURRENT_FRAC * SLIDE_MOTOR_NM
    k = 2.0 * math.pi / (SLIDE_LEAD_MM / 1000.0)              # N per N·m
    f_lim = t_lim * k
    rotor_n = SLIDE_ROTOR_KGM2 * p.slide_accel * k * k        # 회전자 관성을 직선 힘으로
    f_need = moving * p.slide_accel + mu * moving * 9.81 * load_factor + rotor_n
    return {"moving_kg": moving, "torque_limit_nm": t_lim, "force_limit_n": f_lim,
            "force_need_n": f_need, "drive_ratio": f_lim * eff / f_need,
            "ok": f_lim <= SLIDE_FORCE_MAX_N and f_lim * eff >= 1.5 * f_need}


def swing_spring(p: WeederParams = P, drag_n: float = 5.0) -> Dict[str, float]:
    """수동 스윙 암 스프링 예압: 절단 끌림 (drag) 에는 버티고, 나무 접촉력은 한도 아래.

    헤드가 열 선에서 밑동을 정면으로 만나면 접촉점이 헤드 둘레라 레버는 스윙 암 + 헤드 반경 근처다.
    """
    lever = (p.swing_arm + head_r(p)) / 1000.0
    hold = drag_n * p.swing_arm / 1000.0 * 2.0          # 끌림 × 2 배
    trip = p.contact_force_max * lever
    return {"preload_min_nm": hold, "preload_max_nm": trip, "preload_nm": 0.5 * (hold + trip),
            "ok": hold < trip}


# ---------------------------------------------------------------------------
# 질량과 전도
# ---------------------------------------------------------------------------
def parts(p: WeederParams = P) -> List[Part]:
    """예초 장치 질량 항목. 위치는 CAD (build_cad, 슬라이드 끝 slide_max 자세) 와 같은 자리."""
    L = mount_layout(p)
    yh, x = L["head_y"], p.mount_x
    return [
        Part("예초 헤드 (BLDC + 줄날 + 헤드 덮개)", p.head_kg, yh, p.cut_z + 65.0, "estimate", "weeding-reach 한도", x, True),
        # 2026-11-23 품번 후보 (parts-candidates 11절): FSESC 6.7 Pro 0.13 kg, igus ZLW-1040 약 1.7 + CS-M22323B 1.65 kg
        Part("헤드 드라이버", 0.13, p.rail_y0 + 100.0, L["rail_z1"] + 20.0, "listing", "WD-02 FSESC 6.7 Pro", x),
        Part("슬라이드 (레일 800 + 캐리지 + 벨트 + 브레이크 모터)", 3.35, 0.5 * (L["rail_y0"] + L["rail_y1"]), p.z_rail,
             "estimate", "", x),
        Part("붐·장착 브라켓", 1.50, 0.5 * (L["plate_y0"] + L["boom_y1"]), 450.0, "estimate", "", x),
        Part("스윙 암·스프링·각도 센서", 0.60, yh - 0.5 * p.swing_arm, L["arm_z"], "estimate", "", x, True),
        Part("비산 덮개", 0.60, yh, p.cut_z + 30.0, "estimate", "", x, True),
        Part("촉수·근접 센서", 0.30, yh, 150.0, "estimate", "", x + 0.5 * p.feeler_lead, True),
        Part("슬라이드 드라이버 (CiA 402)", 0.25, p.rail_y0 + 100.0, L["rail_z1"] + 20.0, "estimate", "WD-07", x),
        Part("헤드 전원 스위치 KHD·홈 스위치", 0.13, p.rail_y0 + 100.0, L["rail_z1"] + 20.0, "estimate", "WD-08·09", x),
        # 2026-11-23: 하네스 H-W1~W5 계산 0.455 kg (hardware/harness/chassis_harness.weeder_harness_kg, 이전 어림 0.40)
        Part("툴 버스 하네스", 0.46, 0.5 * (FRAME_HALF_W + L["rail_y1"]), p.z_rail, "estimate", "WD-10", x),
        # 케이블 체인 (H-W4·W5, 고정점 = 스윙 축 행정 가운데 레일 위). 반은 캐리지와 움직이지만 고정으로 셈 (어림)
        Part("케이블 체인 + 브라켓", 0.25, 0.5 * (mount_layout(p, p.slide_min)["pivot_y"] + L["pivot_y"]),
             L["rail_z1"] + 10.0, "estimate", "WD-11", x),
    ]


# 적재대 (S23, DK-01): 팔 베이스 자리 (상단 레일 위, 앞쪽 절반). Al 판 X 500 × Y 600 × 3 을 크로스멤버 2 본
# (2차 J1 크로스멤버와 같은 HFS5-4040-720, 자리만 옮김) 과 앞 상단 가로대 (X 480) 위에 얹는다. 받침 간격 210
DECK_X = (0.0, 500.0)
DECK_HALF_Y = 300.0
DECK_T = 3.0
DECK_RIM_H = 20.0             # 테: Al L 앵글 20×20×2 (어림)
DECK_SUPPORT_X = (60.0, 270.0)   # 받침 크로스멤버 중심 X (앞 상단 가로대 X 480 과 함께 210 간격)
DECK_PARTS = [
    Part("적재대 판 Al 600×500×3", (DECK_X[1] - DECK_X[0]) * 2 * DECK_HALF_Y * DECK_T * 2.7e-6, 0.0,
         Z_TOP_RAIL_TOP + 0.5 * DECK_T, "estimate", "체적 × 밀도", 0.5 * (DECK_X[0] + DECK_X[1])),
    Part("적재대 테·고정 고리", 0.6, 0.0, Z_TOP_RAIL_TOP + DECK_T + 0.5 * DECK_RIM_H, "estimate", "",
         0.5 * (DECK_X[0] + DECK_X[1])),
]


def weeder_kg(p: WeederParams = P) -> float:
    return sum(x.kg for x in parts(p))


def deck_kg() -> float:
    return sum(x.kg for x in DECK_PARTS)


def _chassis_kg() -> float:
    """빈 차에서 예초 장치·적재대를 뺀 구동체 (1차): rocker_bogie_params.PHASE1_BASE_CHASSIS_KG + 구동 유닛 6.

    PHASE1_BASE_CHASSIS_KG 는 enclosure.mass_items(phase=1) CAD 롤업 (팔 DC-DC·홀드업·팔 베이스 하네스·J1 커버를 뺀 것)
    이고, tests/test_enclosure.py (slow) 가 대조한다.
    """
    from orchard_rover.rocker_bogie_params import PHASE1_BASE_CHASSIS_KG, SuspensionParams
    return PHASE1_BASE_CHASSIS_KG + 6 * SuspensionParams.drive_unit_mass_kg


CHASSIS_KG = _chassis_kg()
CHASSIS_CG_Z = 450.0          # rocker_bogie_params.body_cg_z (보수)
PAYLOAD_KG = 30.0             # S23
PAYLOAD_CG_Z = 1000.0         # 적재대 위 상자 중심 (어림)
MASS_LIMIT = 140.0            # S11


def mass_summary(p: WeederParams = P) -> Dict[str, float]:
    empty = CHASSIS_KG + weeder_kg(p) + deck_kg()
    return {"chassis": CHASSIS_KG, "weeder": weeder_kg(p), "deck": deck_kg(), "empty": empty,
            "loaded": empty + PAYLOAD_KG, "limit": MASS_LIMIT, "margin": MASS_LIMIT - empty - PAYLOAD_KG}


def side_tilt(p: WeederParams = P, slope_deg: float = 15.0, loaded: bool = True) -> Dict[str, float]:
    """횡경사에서 예초 장치 쪽이 내리막일 때 아래쪽 휠 선 (Y 529) 둘레 모멘트 비 (S8 1.5 이상).

    안정 = 차체 (+ 적재) 의 복원 모멘트, 전도 = 예초 장치 질량 (휠 선 밖) 의 모멘트.
    """
    th = math.radians(slope_deg)
    a = WHEEL_Y / 1000.0
    m_body = CHASSIS_KG + deck_kg() + (PAYLOAD_KG if loaded else 0.0)
    z_body = (CHASSIS_KG * CHASSIS_CG_Z + sum(d.kg * d.z for d in DECK_PARTS)
              + (PAYLOAD_KG * PAYLOAD_CG_Z if loaded else 0.0)) / m_body / 1000.0
    stab = m_body * G * (a * math.cos(th) - z_body * math.sin(th))
    over = sum(x.kg * G * ((x.y / 1000.0 - a) * math.cos(th) + x.z / 1000.0 * math.sin(th)) for x in parts(p))
    return {"stabilizing_nm": stab, "overturning_nm": over, "ratio": stab / over if over > 0 else math.inf,
            "body_cg_z_m": z_body}


# ---------------------------------------------------------------------------
# 전력·작업 시간·작업량 (S14, S22)
# ---------------------------------------------------------------------------
def power(p: WeederParams = P) -> Dict[str, float]:
    from orchard_rover import power_budget as pb

    m = mass_summary(p)["loaded"]
    drive = pb.drive_power_w(m, p.weed_speed, p.grade_deg, pb.CRR_SOFT, wheels=6)
    aux = (pb.SBC_W + pb.MCU_W + pb.SENSOR_W + pb.COIL_W) / pb.DCDC_EFF + pb.wheel_brake_w() / pb.DCDC_EFF
    weed = drive + aux + p.head_avg_w + p.slide_avg_w
    patrol = pb.drive_power_w(m, pb.SPEED_WORK, p.grade_deg, pb.CRR_SOFT, wheels=6) + aux
    e = pb.BATTERIES[pb.SELECTED_BATTERY].energy_wh
    return {"drive_w": drive, "aux_w": aux, "weeding_w": weed, "patrol_w": patrol, "battery_wh": e,
            "weeding_h": e / weed, "weeding_h_80": 0.8 * e / weed, "patrol_h": e / patrol,
            "patrol_h_80": 0.8 * e / patrol}


def workload(p: WeederParams = P) -> Dict[str, float]:
    """한 번 전체를 도는 시간. 나무 열 길이 합 = 면적 / 열 간. 열마다 A (열 선, 한쪽에서 1 번) + B (바깥 띠, 양쪽) = 3 통과."""
    row_len_m = AREA_M2 / (ROW_SPACING / 1000.0)
    dist = row_len_m * 3
    hours = dist / p.weed_speed / 3600.0
    pw = power(p)
    return {"tree_row_length_m": row_len_m, "distance_m": dist, "hours": hours,
            "packs": hours / pw["weeding_h_80"]}


# ---------------------------------------------------------------------------
# CAD (단순 외형, 위치 확인용)
# ---------------------------------------------------------------------------
# 슬라이드와 함께 움직이는 부품 (URDF weeder_slide 관절의 자식 링크, 간격 검사의 가동 부품)
MOVING = ("weeder_carriage", "weeder_post", "weeder_height_clamp", "weeder_swing_arm", "weeder_head", "weeder_line",
          "weeder_guard", "weeder_feeler")


def _bx(x0, x1, y0, y1, z0, z1):
    import cadquery as cq
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def _zcyl(r: float, z0: float, z1: float, x: float, y: float, r_in: float = 0.0):
    import cadquery as cq
    wp = cq.Workplane("XY").circle(r)
    if r_in:
        wp = wp.circle(r_in)
    return wp.extrude(z1 - z0).translate((x, y, z0))


def build_cad(p: WeederParams = P, slide: float = None) -> Dict[str, "object"]:
    """예초 장치 단순 외형 {잎 이름: Workplane} (구동체 좌표, p.side 쪽). slide = 헤드 중심의 차체 옆면 거리.

    장착판 (WD-06): 레일 바깥 면 (Y 400) 에 붙는 세로 판, 하단 레일 (Z 290~330) 과 상단 레일 (Z 680~720) 에 T너트 체결.
    붐 (WD-06): 장착판 → 레일 안쪽 끝, 60×40 각관 (Z rail_z0~rail_z1). 바퀴·포크·로커 판 가동 범위 위.
    레일 (WD-03) 800 + 캐리지 + 브레이크 모터, 헤드 드라이버 (WD-02) 는 레일 위. 캐리지 아래 스윙 축 기둥 (WD-04) +
    높이 조절 클램프 (WD-05), 스윙 암 (WD-04) 끝에 헤드 (WD-01)·줄날·비산 덮개 (WD-06), 헤드 앞 촉수 (WD-04).
    """
    L = mount_layout(p, slide)
    x, w = p.mount_x, 60.0
    z0r, z1r = L["rail_z0"], L["rail_z1"]
    yp, yh = L["pivot_y"], L["head_y"]
    c = 0.5 * p.carriage_len
    out = {
        "weeder_bracket": _bx(x - w, x + w, L["plate_y0"], L["plate_y1"], L["plate_z0"], L["plate_z1"]),
        "weeder_boom": _bx(x - 0.5 * w, x + 0.5 * w, L["plate_y1"], L["boom_y1"], z0r, z1r),
        "weeder_rail": _bx(x - 0.5 * w, x + 0.5 * w, L["rail_y0"], L["rail_y1"], z0r, z1r),
        "weeder_slide_motor": _bx(x - 35.0, x + 35.0, L["rail_y1"] - 90.0, L["rail_y1"], z1r, z1r + 70.0),
        "weeder_head_driver": _bx(x - 40.0, x + 40.0, p.rail_y0 + 50.0, p.rail_y0 + 150.0, z1r, z1r + 40.0),
        "weeder_carriage": _bx(x - 40.0, x + 40.0, yp - c, yp + c, L["carriage_z0"], z0r),
        "weeder_post": _zcyl(15.0, L["arm_z"] + 10.0, L["carriage_z0"], x, yp),
        "weeder_height_clamp": _zcyl(25.0, L["carriage_z0"] - 60.0, L["carriage_z0"] - 20.0, x, yp, r_in=15.0),
        "weeder_swing_arm": _bx(x - 15.0, x + 15.0, yp - 15.0, yh + 15.0, L["arm_z"] - 10.0, L["arm_z"] + 10.0),
        "weeder_head": _zcyl(60.0, p.cut_z + 20.0, L["arm_z"] - 10.0, x, yh),
        "weeder_line": _zcyl(head_r(p), p.cut_z, p.cut_z + 2.0, x, yh),
        "weeder_guard": _zcyl(head_r(p) + 20.0, p.cut_z, p.cut_z + 60.0, x, yh, r_in=head_r(p) + 18.0),
        "weeder_feeler": _bx(x + 60.0, x + p.feeler_lead, yh - 5.0, yh + 5.0, 145.0, 155.0),
    }
    if p.side < 0:
        out = {n: s.mirror("XZ") for n, s in out.items()}
    return out


def build_deck_cad() -> Dict[str, "object"]:
    """적재대 판·테·고정 고리 (구동체 좌표). 받침 크로스멤버는 base_joint.deck_crossmembers (HFS5-4040)."""
    x0, x1 = DECK_X
    hy, t, z = DECK_HALF_Y, DECK_T, Z_TOP_RAIL_TOP
    plate = _bx(x0, x1, -hy, hy, z, z + t)
    outer = _bx(x0, x1, -hy, hy, z + t, z + t + DECK_RIM_H)
    rim = outer.cut(_bx(x0 + 2.0, x1 - 2.0, -hy + 2.0, hy - 2.0, z + t, z + t + DECK_RIM_H))
    rim = rim.union(outer.cut(_bx(x0 + 20.0, x1 - 20.0, -hy + 20.0, hy - 20.0, z + t, z + t + DECK_RIM_H))
                    .intersect(_bx(x0, x1, -hy, hy, z + t, z + t + 2.0)))
    rings = None
    for cx in (x0 + 40.0, x1 - 40.0):
        for cy in (-hy + 30.0, hy - 30.0):
            r = _bx(cx - 15.0, cx + 15.0, cy - 3.0, cy + 3.0, z + t, z + t + 15.0).cut(
                _bx(cx - 9.0, cx + 9.0, cy - 4.0, cy + 4.0, z + t + 3.0, z + t + 11.0))
            rings = r if rings is None else rings.union(r)
    return {"deck_plate": plate, "deck_rim": rim, "deck_tie_rings": rings}


def export(out: Path) -> Path:
    import cadquery as cq

    out.mkdir(parents=True, exist_ok=True)
    asm = cq.Assembly(name="weeder_deck")
    for name, wp in {**build_cad(), **build_deck_cad()}.items():
        asm.add(wp, name=name)
    path = out / "weeder_deck.step"
    asm.save(str(path))
    (out / "weeder_report.txt").write_text(report() + "\n", encoding="utf-8")
    return path


def report(p: WeederParams = P) -> str:
    g, c, d, s, f = geometry(p), coverage(p), dodge_check(p), swing_spring(p), slide_fits(p)
    m, t, pw, w = mass_summary(p), side_tilt(p), power(p), workload(p)
    t_empty = side_tilt(p, loaded=False)
    L = ["밑동 제초 장치·적재대 (S22, S23) 설계 계산 — 2026-11-19, 모두 잠정", "",
         f"주행: 차체 옆면 → 열 선 {g['edge_to_line']:.0f} mm (수관 반폭 {CANOPY_HALF:.0f} + 여유 {p.canopy_clear:.0f})",
         f"슬라이드 (헤드 중심, 차체 옆면에서): {p.slide_min:.0f}~{p.slide_max:.0f} mm, 행정 {g['stroke']:.0f}. "
         f"필요 바깥 {g['need_out']:.0f} ({'통과' if g['ok_out'] else '미달'}), 비킴 {g['need_in']:.0f} "
         f"({'통과' if g['ok_in'] else '미달'}), 바깥 띠 {g['band_b_center']:.0f} ({'통과' if g['ok_band_b'] else '미달'})",
         f"덮는 띠 (열 선 기준): A {c['pass_a_from']:.0f}~{c['pass_a_to']:.0f}, B {c['pass_b_from']:.0f}~{c['pass_b_to']:.0f} mm, "
         f"수관 끝까지 남는 띠 {c['gap_to_canopy_edge']:.0f} mm (통로 예초기 몫), 밑동 그늘 반경 {trunk_shadow_mm(p):.0f} mm",
         f"촉수 비킴: 여유 {d['available_s']:.2f} s / 필요 {d['needed_s']:.2f} s → 비 {d['margin']:.2f} "
         f"(주행 상한 {d['max_speed_mps']:.2f} m/s, 지금 {p.weed_speed:.2f})",
         f"스윙 스프링 예압: {s['preload_min_nm']:.2f}~{s['preload_max_nm']:.2f} N·m, 설정 {s['preload_nm']:.2f} "
         f"(접촉력 한도 {p.contact_force_max:.0f} N)",
         f"장착 ({'오른쪽' if p.side < 0 else '왼쪽'}, X {p.mount_x:.0f}): 장착판 레일 바깥 면 Y {FRAME_HALF_W:.0f}, 붐·레일 "
         f"Z {p.z_rail - 20:.0f}~{p.z_rail + 20:.0f} (서스펜션 최고 {SUSPENSION_TOP_Z:.0f} 위 {f['over_suspension']:.0f}), "
         f"레일 Y {p.rail_y0:.0f}~{p.rail_y0 + p.rail_len:.0f}, 캐리지 여유 안 {f['carriage_in']:.0f} / 밖 {f['carriage_out']:.0f}",
         f"적재대: Al {DECK_X[1] - DECK_X[0]:.0f}×{2 * DECK_HALF_Y:.0f}×{DECK_T:g}, X {DECK_X[0]:.0f}~{DECK_X[1]:.0f}, "
         f"윗면 Z {Z_TOP_RAIL_TOP + DECK_T:.0f}, 받침 크로스멤버 X {DECK_SUPPORT_X[0]:.0f}·{DECK_SUPPORT_X[1]:.0f} + 앞 가로대",
         "",
         f"질량: 빈 차 {m['empty']:.1f} kg (차체 {m['chassis']:.2f} + 예초 {m['weeder']:.2f} + 적재대 {m['deck']:.2f}), "
         f"적재 {PAYLOAD_KG:.0f} 포함 {m['loaded']:.1f} kg / 한도 {m['limit']:.0f} (여유 {m['margin']:.1f})",
         f"15° 횡경사 (예초 쪽 내리막): 적재 {t['ratio']:.1f}, 빈 차 {t_empty['ratio']:.1f} (S8 기준 1.5)",
         "",
         f"전력: 제초 {pw['weeding_w']:.0f} W (주행 {pw['drive_w']:.0f} + 보조 {pw['aux_w']:.0f} + 헤드 {p.head_avg_w:.0f} "
         f"+ 슬라이드 {p.slide_avg_w:.0f}), 순찰 0.5 m/s {pw['patrol_w']:.0f} W",
         f"작업 시간 ({pw['battery_wh']:.0f} Wh): 제초 {pw['weeding_h']:.2f} h (80 % {pw['weeding_h_80']:.2f}), "
         f"순찰 {pw['patrol_h']:.2f} h (80 % {pw['patrol_h_80']:.2f})",
         f"작업량: 나무 열 길이 합 {w['tree_row_length_m']:.0f} m, A 1 + B 2 통과 {w['distance_m'] / 1000:.1f} km, "
         f"{w['hours']:.1f} h, 팩 {w['packs']:.1f} 개 분"]
    return "\n".join(L)


if __name__ == "__main__":
    print(export(Path(__file__).resolve().parents[1] / "output" / "weeder"))
    print(report())
