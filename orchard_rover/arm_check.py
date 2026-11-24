"""로봇팔 권장 사양 점검 — 토크, 스테퍼 속도-토크, 처짐, 전도, 질량.

단위: mm, kg, N, N·m. 팔은 수평 완전 전개(최악 자세), 툴 3 kg.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

G = 9.81
E_AL = 69_000.0        # MPa (6061-T6)
YIELD_AL = 276.0       # MPa (6061-T6)
I_HFS6_3030 = 28_300.0  # mm^4, MISUMI HFS6-3030 단면 2차 모멘트 (카탈로그 2.83×10⁴)
A_HFS6_3030 = 333.0     # mm², 단면적 (0.9 kg/m)
I_FORE_TUBE = math.pi / 64 * (50.0 ** 4 - 46.0 ** 4)   # mm^4, 전완 Al 튜브 Ø50×2t
DYN = 1.5              # 동적 계수 (관절 액추에이터 선정과 동일)


@dataclass
class Segment:
    """팔을 어깨에서 팁까지 직렬 질점으로 모델링한 요소."""
    name: str
    length: float   # 이 요소의 길이 (mm), 질점은 중앙
    mass: float     # kg (링크 + 그 끝에 달린 액추에이터 포함 시 별도 요소로 분리)


# 어깨 축 기준 직렬 질량 분포 (수평 전개)
SEGMENTS: List[Segment] = [
    Segment("upper_arm_link", 500, 1.6),    # HFS6-3030×2 (0.9 kg/m × 0.33 m ×2 = 0.59) + 측판 2장
    Segment("elbow_actuator", 0, 2.4),       # NEMA23 1.3 + 사이클로이드 1:45 1.0 + 하우징
    Segment("j4_roll_actuator", 40, 0.9),    # 6축: 전완 롤 NEMA17 + 1:36 유성 (팔꿈치 직후, 질량 안쪽)
    Segment("forearm_link", 410, 1.0),       # Al 튜브 Ø50×2t (롤 회전부)
    Segment("wrist_j5_j6", 0, 1.6),          # NEMA17×2 + 유성 ×2 + 블록 + ISO 플랜지
    Segment("wrist_links", 100, 0.4),
    Segment("tool", 0, 3.0),                 # 가반하중 (툴 CG는 플랜지 +80 로 가정)
]
TOOL_CG_OFFSET = 80.0


def _point_masses() -> List[Tuple[float, float]]:
    """SEGMENTS 를 어깨 축 기준 (x_cg, mass) 질점 목록으로."""
    x = 0.0
    masses: List[Tuple[float, float]] = []
    for s in SEGMENTS:
        if s.name == "tool":
            masses.append((x + TOOL_CG_OFFSET, s.mass))
        else:
            masses.append((x + s.length / 2, s.mass))
        x += s.length
    return masses


def torque_about(x0: float) -> float:
    """수평 전개 자세에서 x0 (어깨 축 기준, mm) 보다 바깥 질량의 중력 모멘트 (N·m)."""
    return sum(max(0.0, xc - x0) * m * G for xc, m in _point_masses()) / 1000.0


def weight_beyond(x0: float) -> float:
    """x0 보다 바깥 질량의 무게 (N)."""
    return sum(m * G for xc, m in _point_masses() if xc > x0)


def joint_static_torques() -> Dict[str, float]:
    """어깨(J2)·팔꿈치(J3)·손목 피치(J4) 축의 정적 중력 토크(N·m)."""
    reach = sum(s.length for s in SEGMENTS) + TOOL_CG_OFFSET
    x_elbow = 500.0
    x_wrist = 950.0

    return {
        "reach_to_tool_cg": reach,
        "J2_shoulder": torque_about(0.0),
        "J3_elbow": torque_about(x_elbow),
        "J4_wrist": torque_about(x_wrist),
        "arm_mass_excl_tool": sum(s.mass for s in SEGMENTS if s.name != "tool"),
    }


# 팔 드라이버 전원 (2026-11-06 결정 4A, power_budget.py): 36 V 버스가 아니라 절연 24 V 레일. 레일 전압은 확정,
# 아래 속도-토크 곡선 (코너 300 rpm @24 V, 이상은 반비례 = 일정 출력) 은 모터별 곡선 미확인이라 잠정
ARM_BUS_V = 24.0
CORNER_RPM_24V = 300.0      # 잠정: NEMA23·17 일반값, 제조사 곡선 확인 전
# J2 만 주 버스 직결 60 V급 드라이버 (2026-11-06 사용자 결정). 판정은 공칭 36 V. 버스는 30 V (BMS 차단) 까지
# 내려가므로 j2_full_speed_min_bus_v() 아래에서는 J2 속도를 낮춰야 한다 (G1 펌웨어 요구, 잠정)
MAIN_BUS_V = 36.0
MAIN_BUS_MIN_V = 30.0


def stepper_torque_at_rpm(holding: float, rpm: float, v_bus: float = ARM_BUS_V,
                          corner_rpm_24v: float = CORNER_RPM_24V) -> float:
    """스테퍼 속도-토크 근사: 코너 rpm 이하 일정, 이상은 반비례 (일정 출력).

    코너 속도는 버스 전압에 비례 (24 V 기준 ~300 rpm). 코너 위에서는 출력 토크 × 속도가 holding × 코너로
    일정하므로 감속비를 바꿔도 관절 용량은 늘지 않는다.
    """
    corner = corner_rpm_24v * v_bus / 24.0
    return holding if rpm <= corner else holding * corner / rpm


def joint_capacity(holding: float, ratio: float, joint_deg_s: float,
                   eta: float = 0.8) -> Tuple[float, float]:
    """관절 속도에서의 출력 토크와 그때 모터 rpm."""
    motor_rpm = joint_deg_s / 360.0 * 60.0 * ratio
    return stepper_torque_at_rpm(holding, motor_rpm) * ratio * eta, motor_rpm


def tip_deflection() -> Dict[str, float]:
    """상완(HFS6-3030 사다리 2본, 간격 60)과 전완(Al 튜브 Ø50×2t) 캔틸레버 처짐, 툴 3 kg + 자중."""
    p_tip = 3.0 * G + 1.8 * G           # 툴 + 손목부
    # 상완: 2본 평행, 간격 d=60 → I = 2(I0 + A·(d/2)^2), A≈ 3.2 cm^2 = 320 mm^2
    i_upper = 2 * (I_HFS6_3030 + A_HFS6_3030 * 30.0 ** 2)
    i_fore = I_FORE_TUBE
    l_u, l_f = 500.0, 450.0
    # 전완 자체 처짐 (끝 하중) + 상완 처짐이 전완 끝까지 기울기로 전파
    m_fore_end = p_tip
    d_fore = m_fore_end * l_f ** 3 / (3 * E_AL * i_fore)
    load_at_elbow = p_tip + 2.2 * G + 1.1 * G
    moment_at_elbow = p_tip * l_f / 1.0      # N·mm
    d_upper_end = load_at_elbow * l_u ** 3 / (3 * E_AL * i_upper) \
        + moment_at_elbow * l_u ** 2 / (2 * E_AL * i_upper)
    slope_upper = load_at_elbow * l_u ** 2 / (2 * E_AL * i_upper) \
        + moment_at_elbow * l_u / (E_AL * i_upper)
    return {
        "forearm_self": d_fore,
        "upper_arm_end": d_upper_end,
        "tip_total": d_fore + d_upper_end + slope_upper * (l_f + 100),
        "I_upper": i_upper, "I_fore": i_fore,
    }


def plate_strength() -> Dict[str, Dict[str, float]]:
    """2026-10-29 형상 변경 부품의 응력·안전율 (수평 완전 전개, 툴 3 kg, 동적 ×1.5, 항복 기준).

    - J1 브라켓 (10t, J2 어댑터 겸용): J2 축 하중을 하단 단면에서 면내(J2 토크 + 수평력×높이)
      + 면외(수직력 × 상완 하중면 Y 오프셋) 굽힘으로 합산. J2 토크는 액추에이터 최대 출력.
    - 전완판 (10t, J3 어댑터 겸용): J4 모터 창 단면(상하 띠 2개)의 굽힘.
    - J4 하우징: 롤 베어링 시트 (가장 얇은 벽) 단면의 굽힘 + J4 출력 토크 비틀림 (von Mises).
    - J5 축 Ø12: 손목 이후 하중의 절반, 블록 면 → 지지 베어링 중심 캔틸레버.
    """
    from orchard_rover.arm_assembly import PLATE_T, UPPER_LEN, upper_plate_y
    from orchard_rover.base_joint import BaseJointParams
    from orchard_rover.shoulder_joint import ADAPTER_T, ShoulderParams, gas_spring_arm_anchor, gas_spring_state
    from orchard_rover.wrist_joint import J4_BRG_U, NEMA17, WristParams, j4_window_x

    out: Dict[str, Dict[str, float]] = {}
    b, p2, w = BaseJointParams(), ShoulderParams(), WristParams()

    # --- J1 브라켓 ---
    weight = weight_beyond(-1.0)
    (bx, bz), (ax, az) = p2.gs_base, gas_spring_arm_anchor(p2, 0.0)
    L, f0, _ = gas_spring_state(p2, 0.0)
    f_spring = (f0 * (ax - bx) / L, f0 * (az - bz) / L)                    # 상완 앵커에 작용 (x, z)
    cases = [(f_spring[0], f_spring[1] - weight), (0.0, -weight)]          # 스프링 작동 / 상실
    fx, fz = max(cases, key=lambda f: math.hypot(*f))
    fx, fz = DYN * abs(fx), DYN * abs(fz)
    from orchard_rover.cycloid_check import rated_torque_nm
    t_j2 = rated_torque_nm(p2) * 1000.0                                    # N·mm, 액추에이터 실사용 최대 (D8 용량)
    y_off = abs(upper_plate_y(p2) + PLATE_T / 2) - b.bracket_t / 2         # 상완 하중면 ↔ 브라켓 중면
    m_in = t_j2 + fx * b.shoulder_rise
    m_out = fz * y_off
    # 면내 단면 계수: 경량화 창 높이의 순단면 (창 양옆 띠). 모멘트는 하단 값을 그대로 써서 보수적
    ww = b.bracket_window_w
    z_in = b.bracket_t * (b.bracket_w ** 3 - ww ** 3) / (6 * b.bracket_w)

    from orchard_rover.base_joint import gusset_hole
    hole = gusset_hole(b)

    def gusset_strips(z: float, depth: float) -> List[Tuple[float, float]]:
        """높이 z 의 거셋 단면 (Y 구간들). 경량화 삼각 구멍 (2026-11-08) 이 있으면 판 쪽 띠와 빗변 쪽 띠 2 개."""
        if not hole or depth <= 0:
            return [(0.0, depth)] if depth > 0 else []
        (s, s0), (y_far, _), (_, z_top) = hole
        if not s0 <= z <= z_top:
            return [(0.0, depth)]
        y_h = s + (y_far - s) * (z_top - z) / (z_top - s0)                     # 구멍 빗변 Y (선형)
        return [(0.0, s), (y_h, depth)] if y_h < depth else [(0.0, s)]

    def out_of_plane(depth: float, width: float = b.bracket_w, z: float = None) -> Tuple[float, float]:
        """판 (Y −t..0, 폭 width) + 수직 거셋 2장 (Y 0..depth) T 단면의 X 축 굽힘 (I, 최외단 거리)."""
        strips = [(-b.bracket_t, 0.0, width)] + [(y0, y1, 2 * b.gusset_t)
                                                  for y0, y1 in (gusset_strips(z, depth) if z is not None
                                                                 else [(0.0, depth)]) if y1 > y0]
        a = sum((y1 - y0) * w for y0, y1, w in strips)
        yc = sum((y1 - y0) * w * (y0 + y1) / 2 for y0, y1, w in strips) / a
        i = sum(w * (y1 - y0) ** 3 / 12 + (y1 - y0) * w * ((y0 + y1) / 2 - yc) ** 2 for y0, y1, w in strips)
        return i, max(yc + b.bracket_t, depth - yc)

    def plate_width(z: float) -> float:
        z0, z1 = b.bracket_window_z
        return b.bracket_w - ww if z0 <= z <= z1 else b.bracket_w

    z_w = b.bracket_window_z[0]
    depth_w = max(0.0, b.gusset_depth * (1 - z_w / b.gusset_h))
    i0, c0 = out_of_plane(depth_w, b.bracket_w - ww, z_w)
    sig = m_in / z_in + m_out * c0 / i0
    # 면외 굽힘 (터릿 상면 → J2 축 캔틸레버, 끝 모멘트, 거셋 깊이는 높이에 따라 선형 감소):
    # 판 상단이 Y 로 휘고 X 축 둘레로 기운다. X 축(팔 방향) 둘레 회전이라 팔 끝 변위는
    # 리치가 아니라 J2 축 높이·Y 오프셋 거리에 비례.
    n, h = 400, b.shoulder_rise
    tilt = tip_y = 0.0
    for k in range(n):
        z = (k + 0.5) * h / n
        depth = max(0.0, b.gusset_depth * (1 - z / b.gusset_h))
        tilt += m_out / (E_AL * out_of_plane(depth, plate_width(z), z)[0]) * h / n
        tip_y += tilt * h / n
    tip = tip_y + tilt * math.hypot(h, y_off)
    out["J1_bracket"] = {"sigma_MPa": sig, "SF": YIELD_AL / sig, "M_inplane_Nm": m_in / 1000,
                         "M_outplane_Nm": m_out / 1000, "tilt_mrad": tilt * 1000, "tip_mm": tip}

    # --- 상완 J2 측판, 레일 시작 단면 (2026-11-07 레일 J2 쪽 끝 85 → 105) ---
    # 레일 시작 X 까지는 측판 혼자 팔 모멘트를 받는다. 이 X 는 경량화 창 (Z ±WINDOW_HALF_Z) 안이라 창을 뺀
    # 판 단면 (높이 RAIL_GAP + 2·RAIL + 20) 으로 본다. 모멘트는 J2 액추에이터 실사용 최대 (J1 브라켓과 같음, 보수)
    from orchard_rover.arm_assembly import RAIL, RAIL_END_J2, RAIL_GAP, WINDOW_HALF_Z
    h_pl, w_win = RAIL_GAP + 2 * RAIL + 20, 2 * WINDOW_HALF_Z
    z_pl = PLATE_T * (h_pl ** 3 - w_win ** 3) / (6 * h_pl)
    sig = t_j2 / z_pl
    out["upper_plate_J2_rail_end"] = {"sigma_MPa": sig, "SF": YIELD_AL / sig, "M_Nm": t_j2 / 1000, "x_mm": RAIL_END_J2}
    # 레일 없는 구간의 큰 창 (2026-11-08 R12): 위·아래 띠 (Z ±TALL_WINDOW_HALF_Z ~ ±h/2) 만 남는 단면, 같은 모멘트
    from orchard_rover.arm_assembly import J2_TALL_WINDOW_X, TALL_WINDOW_HALF_Z
    w_t = 2 * TALL_WINDOW_HALF_Z
    z_t = PLATE_T * (h_pl ** 3 - w_t ** 3) / (6 * h_pl)
    sig = t_j2 / z_t
    out["upper_plate_J2_tall_window"] = {"sigma_MPa": sig, "SF": YIELD_AL / sig, "M_Nm": t_j2 / 1000,
                                         "x_mm": J2_TALL_WINDOW_X[0]}

    # --- 전완판 J4 모터 창 단면 ---
    x_h = UPPER_LEN + w.j4_offset
    x_win = j4_window_x(w)
    m = DYN * torque_about(x_win) * 1000.0
    win, h_out = NEMA17 / 2 + 2, 45.0
    h = h_out - win
    d = (h_out + win) / 2
    i_sec = 2 * (ADAPTER_T * h ** 3 / 12 + ADAPTER_T * h * d ** 2)
    sig = m / (i_sec / h_out)
    out["fore_plate_window"] = {"sigma_MPa": sig, "SF": YIELD_AL / sig, "M_Nm": m / 1000}

    # --- J4 하우징 베어링 시트 단면 ---
    x_seat = x_h + J4_BRG_U       # 6810 시트 시작 (2026-11-19 하우징 86 연장 뒤에도 u 71, wrist_joint.J4_BRG_U)
    m = DYN * torque_about(x_seat) * 1000.0
    t = 11.5e3      # J4 출력 토크 N·mm. 결정 1 뒤 용량은 10.4 라 이전 값 11.5 를 그대로 둠 (보수)
    D, d_in = w.j4_housing_d, 65.0
    z_b = math.pi * (D ** 4 - d_in ** 4) / (32 * D)
    sig_b, tau = m / z_b, t / (2 * z_b)
    sig = math.sqrt(sig_b ** 2 + 3 * tau ** 2)
    out["j4_housing_seat"] = {"sigma_MPa": sig, "SF": YIELD_AL / sig, "M_Nm": m / 1000, "wall_mm": (D - d_in) / 2}

    # --- J5 축 Ø12 --- (손목 질점 x=950 부터 바깥: 손목 액추에이터·링크·툴, 두 축이 반씩)
    f = DYN * weight_beyond(949.0) / 2
    lever = 2.0 + 4.0                                                      # 블록 면 → 6001 폭 중앙
    sig = f * lever / (math.pi * 12.0 ** 3 / 32)
    out["J5_stub_shaft"] = {"sigma_MPa": sig, "SF": 205.0 / sig, "F_N": f}   # SUS304 σy 205
    return out


def tipover(base_mass: float = 60.0, arm_mass: float = 12.0, tool: float = 3.0,
            half_track: float = None, base_cg_z: float = 450.0,
            arm_base_z: float = 950.0, slope_deg: float = 15.0,
            arm_moment_nm: float = None) -> Dict[str, float]:
    """측면 완전 전개 + 횡경사에서 전복 마진. half_track 기본값 = 서스펜션 휠 중심 Y.

    arm_moment_nm: 팔이 전복 축 쪽으로 만드는 모멘트 (mass_budget 값이나 리치 제한 자세). 없으면 기존 어림.
    """
    if half_track is None:
        from orchard_rover.rocker_bogie_params import SuspensionParams
        half_track = SuspensionParams().derived["y_wheel_c"]
    reach = 1050.0
    # 팔 CG 는 전개 시 어깨에서 ~0.45 m, 툴은 1.05 m (모두 측방)
    m_over = (tool * reach + arm_mass * 450.0) * G / 1000.0 if arm_moment_nm is None else arm_moment_nm
    total = base_mass + arm_mass + tool
    # 경사: 차체 CG 높이 위에서 횡 분력 모멘트
    z_cg = (base_mass * base_cg_z + (arm_mass + tool) * arm_base_z) / total
    m_slope = total * G * math.sin(math.radians(slope_deg)) * z_cg / 1000.0
    m_restore = total * G * math.cos(math.radians(slope_deg)) * half_track / 1000.0
    return {"overturning_arm": m_over, "slope_moment": m_slope,
            "restoring": m_restore,
            "margin_flat": m_restore / m_over if m_over > 0 else math.inf,
            "margin_slope": m_restore / (m_over + m_slope) if m_over + m_slope > 0 else math.inf}


# ---------------------------------------------------------------------------
# 실질량 기준 관절 판정 (D8), J1 경사·정전 유지 (D9) — 질량은 mass_budget
# ---------------------------------------------------------------------------
DERATE = 0.5           # 스테퍼 실사용 = 홀딩 50 % (robot-arm-spec.md 액추에이터 표)
ETA = 0.8              # 감속기 효율 (같은 표)
DRIFT_LIMIT_MM = 5.0   # D9 전원 차단 시 툴 끝 이동
BRAKE_DELAY_S = 0.03   # 잠정: 무여자 브레이크 체결 지연 어림 20~50 ms, 데이터시트 미확인. E5 회로 방식에 따라 변함
BACKDRIVE_FRACTION = 0.05   # 잠정: 디텐트 + 기어 마찰의 입력축 환산 = 홀딩의 5 % (어림, D9 측정으로 확정)


@dataclass(frozen=True)
class JointDrive:
    """관절 구동부. holding·ratio 는 사양값이고 J2 외에는 구매품 품번이 아직 없다 (F4, D1).

    ratio 는 모터 ~ 출력 전체 감속비. 주 감속기 효율은 ETA, 그 앞에 전단이 있으면 pre_eta 를 곱한다.
    torque_limit: 드라이버 전류 제한으로 묶은 모터 토크 상한 N·m (None = 홀딩 그대로).
    """
    holding: float             # N·m, 모터 홀딩
    ratio: float
    speed_deg_s: float
    brake_nm: float = 0.0      # 모터축 브레이크 정마찰 토크, 0 이면 없음
    gear_limit: float = None   # 감속기 출력 허용 N·m (값을 찾은 경우만)
    rotor_kgm2: float = 0.0    # 잠정: 회전자 관성 어림 (제조사 값 미확인)
    backlash_deg: float = 0.0  # 하중 반전 시 무부하 백래시, 0 = 미확인
    pre_eta: float = 1.0       # 전단 (유성 등) 효율, 1 = 전단 없음
    torque_limit: float = None
    corner_rpm_24v: float = CORNER_RPM_24V   # 모터별 코너 속도 @24 V (권선·인덕턴스로 다름, 기본은 일반값 잠정)
    v_bus: float = ARM_BUS_V   # 드라이버 입력 전압. 기본은 팔 24 V 레일, J2 는 주 버스

    def capacity(self, holding: float = None, v_bus: float = None) -> float:
        """스테퍼 속도-토크·전류 제한·실사용 50 %·효율 적용 출력 N·m, 감속기 허용값으로 상한."""
        h = self.holding if holding is None else holding
        rpm = self.speed_deg_s / 360.0 * 60.0 * self.ratio
        t = stepper_torque_at_rpm(h, rpm, v_bus=self.v_bus if v_bus is None else v_bus,
                                  corner_rpm_24v=self.corner_rpm_24v)
        if self.torque_limit is not None:
            t = min(t, self.torque_limit)
        out = t * DERATE * self.ratio * ETA * self.pre_eta
        return out if self.gear_limit is None else min(out, self.gear_limit)


# 현재 사양 (robot-arm-spec.md 액추에이터 표, 2026-11-06 사용자 결정 3A·D9 반영).
# J1: J3 형 사이클로이드 1:45 + NEMA23 3.0 N·m (57×113) + 브레이크 2 N·m (shoulder_joint.j1_params). 이전 NEMA23 L76
#     2.0 N·m + 1:15 유성 (판매처 허용 30 N·m, oyostepper goods-310) 은 용량 12 N·m 로 D8·D9 미달이라 교체.
# J2 (2026-11-06): 23HS45-4204S 3.0 N·m + TQEG23-G5-D10 1:5 (η 0.94) + 사이클로이드 1:50 = 1:250, 전류 제한 1.2 N·m
#     (shoulder_joint.ShoulderParams 와 같은 값). 27°/s: S4 팁 속도 0.5 m/s (리치 1.05 m) → 모터 1,125 rpm.
#     rotor_kgm2 는 회전자 어림 그대로 (유성 입력 관성은 판매처 미기재라 빠짐, 잠정).
#     브레이크 2 → 0.5 → 0.55 N·m (D9, 출력 137.5 N·m. 결정 1·2 질량 증가로 0.5 는 일반 여유 1.48 < 1.5 라
#     2026-11-07 0.55 로 올림 (일반 1.63, 스프링 상실 1.26). j2_brake_check 로 판정, 품번 미선정 잠정)
# J3 (2026-11-06 결정 2, 잠정): J1 과 같은 23HS45-4204D-B200 (3.0 N·m, 57×113, 일체형 브레이크 2 N·m). 57×76 은
#     시판 1.89 N·m 라 교체. 구동 값 (3.0, 1:45, 2 N·m) 은 그대로, 길이·질량만 바뀐다 (shoulder_joint.elbow_params).
# J4·J5 (2026-11-06 결정 1, 잠정): 브레이크 달린 0.8 N·m NEMA17 은 없다 → 17HS24-2104D-B025 (0.65 N·m, 일체형
#     브레이크 0.25 N·m, oyostepper goods-753) + 감속비 1:36 → 1:45. 45°/s 에서 모터 337.5 rpm (코너 300 위).
#     백래시 1° (일반 유성 가정) → 10 arcmin: 2026-11-18 사용자 결정, D12 배분을 구매 사양 (BOM AD-06) 으로.
# J6: NEMA17 무여자 브레이크 0.24 N·m (oyostepper goods-392, 판매처 값 잠정)
J2_BRAKE_NM = 0.55
NEMA17_BRAKE_NM = 0.24
J45_BRAKE_NM = 0.25
JOINT_DRIVES: Dict[str, JointDrive] = {
    "J1": JointDrive(3.0, 45, 45, brake_nm=2.0, rotor_kgm2=4.4e-5),
    "J2": JointDrive(3.0, 250, 27, brake_nm=J2_BRAKE_NM, rotor_kgm2=8.0e-5, pre_eta=0.94, torque_limit=1.2,
                     v_bus=MAIN_BUS_V),
    "J3": JointDrive(3.0, 45, 30, brake_nm=2.0, rotor_kgm2=4.4e-5),
    "J4": JointDrive(0.65, 45, 45, brake_nm=J45_BRAKE_NM, rotor_kgm2=8.2e-6, backlash_deg=10.0 / 60.0),
    "J5": JointDrive(0.65, 45, 45, brake_nm=J45_BRAKE_NM, rotor_kgm2=8.2e-6, backlash_deg=10.0 / 60.0),
    "J6": JointDrive(0.45, 20, 60, brake_nm=NEMA17_BRAKE_NM, rotor_kgm2=5.4e-6, backlash_deg=20.0 / 60.0),
}
# 교체 전 J1 (비교용). 판매처 허용 30 N·m 가 15° 필요 토크보다 작아 감속비만 올려서는 해결되지 않았다
J1_PLANETARY_OLD = JointDrive(2.0, 15, 45, gear_limit=30.0, rotor_kgm2=4.4e-5, backlash_deg=1.5)

# ---------------------------------------------------------------------------
# 출력축 씰·베어링 기동 마찰 (docs/sealing-design.md 5절). D8·D9 용량에서 뺀다
# ---------------------------------------------------------------------------
# 경험식 어림이고 실측 (stage1-test-bench T1-01, sealing-design 14절 0번) 으로 바꾼다. 전부 `잠정`.
# η 0.8 (ETA) 은 감속기 묶음 효율이다. 씰의 일정 마찰은 거기 들어 있지 않다고 보고 용량에서 뺀다 (안전 쪽).
# 판정에는 기동 값 (−5 °C, 그리스 마름, f 2.5 배) 을 쓴다. 운전 값은 참고.
CONTACT_SEAL_F_START = 0.10    # N/mm, 베어링 접촉 씰 (2RS1) 원주 1 mm 당 기동 마찰 (sealing-design 5.1)
CONTACT_SEAL_F_RUN = 0.04      # N/mm, 운전
LIP_SEAL_F_START = 0.15        # N/mm, 오일 씰 립 (TC) 기동
LIP_SEAL_F_RUN = 0.06
# 2026-11-07 결정 (잠정): J2·J3 출력 베어링 2RS1 (접촉) → 2RZ (비접촉, 같은 치수, SKF 61816-2RZ·61812-2RZ 유통 확인).
# 2RZ 는 립이 내륜에 닿지 않아 립 마찰이 없다 (SKF 설명). 남는 것은 씰 틈과 래버린스에 채운 그리스의 전단 저항이다.
# 카탈로그 값 (SKF 마찰 모델의 RZ 상수) 을 찾아 확인하지 못해, 같은 자리 접촉 씰 기동 값의 25 % 로 둔다 (보수 어림).
# 근거: 비접촉 씰 드래그는 접촉 씰보다 훨씬 작다는 것만 확인됨. 25 % 는 저온 그리스 + 래버린스 그리스까지 덮는 상한
# 쪽 판단값이다. J3 가 1.0 을 지키는 손익분기 비율은 약 65 %, J2 는 약 85 % (j23_noncontact_breakeven).
NONCONTACT_FRACTION = 0.25
# 출력 베어링 내륜 어깨 지름 ds mm (씰 접촉 지름 근사). 61816 은 데이터시트를 못 찾아 61813 차이로 추정 (shoulder_joint)
SEAL_DS_61816 = 86.5
SEAL_DS_61812 = 65.5
# 6810 (50×65×7) 내륜 어깨 근사 53. 2RS 양면 기동 0.88 N·m (sealing-design 5.3 표와 같음)
SEAL_DS_6810 = 53.0


def contact_seal_nm(ds_mm: float, f_n_per_mm: float, faces: int = 2) -> float:
    """베어링 접촉 씰 마찰 N·m: 1 면 T = f × π × ds² / 2 (sealing-design 5.1), faces 면."""
    return faces * f_n_per_mm * math.pi * ds_mm ** 2 / 2.0 / 1000.0


def lip_seal_nm(d_mm: float, f_n_per_mm: float) -> float:
    """오일 씰 립 마찰 N·m: T = f × π × d² / 2."""
    return f_n_per_mm * math.pi * d_mm ** 2 / 2.0 / 1000.0


@dataclass(frozen=True)
class SealFriction:
    """관절 출력축 기준 씰·베어링 씰 마찰 N·m. start 를 D8·D9 용량에서 뺀다."""
    start_nm: float
    run_nm: float
    parts: str
    basis: str
    status: str = "잠정"


SEAL_FRICTION: Dict[str, SealFriction] = {
    # J1: 61812-2RS1 양면 (sealing-design 4.1·5.2 그대로) + 크로스롤러는 씰 없음, 터릿 래버린스 (비접촉)
    "J1": SealFriction(contact_seal_nm(SEAL_DS_61812, CONTACT_SEAL_F_START), contact_seal_nm(SEAL_DS_61812, CONTACT_SEAL_F_RUN),
                       "61812-2RS1 양면, 래버린스", "sealing-design 5.1 접촉 씰 식 f 0.10/0.04"),
    "J2": SealFriction(NONCONTACT_FRACTION * contact_seal_nm(SEAL_DS_61816, CONTACT_SEAL_F_START),
                       NONCONTACT_FRACTION * contact_seal_nm(SEAL_DS_61816, CONTACT_SEAL_F_RUN),
                       "61816-2RZ 양면 (비접촉), 래버린스 그리스", "2RS1 값 × 0.25 (비접촉 보수 어림)"),
    "J3": SealFriction(NONCONTACT_FRACTION * contact_seal_nm(SEAL_DS_61812, CONTACT_SEAL_F_START),
                       NONCONTACT_FRACTION * contact_seal_nm(SEAL_DS_61812, CONTACT_SEAL_F_RUN),
                       "61812-2RZ 양면 (비접촉), 래버린스 그리스", "2RS1 값 × 0.25 (비접촉 보수 어림)"),
    # J4 (2026-11-07 수정, 잠정): TC 50×65×8 립 (기동 0.59 > 여유 0.50, D8 0.991 미달) 을 빼고
    # 6810-2RZ (비접촉) + 하우징 앞끝 래버린스 스커트. J2·J3 과 같은 방식·같은 0.25 어림.
    "J4": SealFriction(NONCONTACT_FRACTION * contact_seal_nm(SEAL_DS_6810, CONTACT_SEAL_F_START),
                       NONCONTACT_FRACTION * contact_seal_nm(SEAL_DS_6810, CONTACT_SEAL_F_RUN),
                       "6810-2RZ 양면 (비접촉), 래버린스 스커트", "2RS 값 × 0.25 (비접촉 보수 어림)"),
    # J5·J6: sealing-design 5.2 표 값 그대로 (감속기 축 씰은 출력 환산 배율 포함)
    "J5": SealFriction(0.10, 0.04, "6001-2RS 양면, 감속기 씰 Ø12", "sealing-design 5.2 표"),
    "J6": SealFriction(0.04, 0.02, "VA-8, 감속기 씰 Ø8", "sealing-design 5.2 표"),
}
# 비교용: 바꾸기 전 J2·J3 접촉 씰 (2RS1) 기동 마찰. 이 값이면 D8 미달 (J2 0.997, J3 0.991)
CONTACT_2RS1_START_NM: Dict[str, float] = {
    "J2": contact_seal_nm(SEAL_DS_61816, CONTACT_SEAL_F_START),
    "J3": contact_seal_nm(SEAL_DS_61812, CONTACT_SEAL_F_START),
}
# 비교용: 바꾸기 전 J4 TC 50×65×8 립 기동 마찰 (0.59 N·m). 이 값이면 D8 0.991 미달
J4_TC_LIP_START_NM = lip_seal_nm(50.0, LIP_SEAL_F_START)


def seal_start_nm(joint: str) -> float:
    """관절 출력축 기준 씰 기동 마찰 N·m (없으면 0)."""
    s = SEAL_FRICTION.get(joint)
    return 0.0 if s is None else s.start_nm


# 사양의 모터 체급에서 실제로 찾은 홀딩 값 (mass_budget 출처와 같음): 민감도 확인용
LISTED_HOLDING: Dict[str, float] = {"J1": 3.0, "J2": 3.0, "J3": 3.0, "J4": 0.65, "J5": 0.65, "J6": 0.45}


def budget_totals() -> Dict[str, float]:
    """질량 시트 합계 (게이트 식에서 arm 으로 접근)."""
    from orchard_rover import mass_budget
    return mass_budget.totals()


def j2_full_speed_min_bus_v() -> float:
    """J2 가 사양 속도 27°/s 에서 D8 필요 토크를 내는 최저 버스 전압. 이 아래에서는 J2 속도 제한이 필요하다."""
    from orchard_rover import mass_budget
    d = JOINT_DRIVES["J2"]
    need = mass_budget.required_torques()["J2"] + seal_start_nm("J2")   # 씰 기동 마찰까지 내야 한다
    rpm = d.speed_deg_s / 360.0 * 60.0 * d.ratio
    t_need = need / (DERATE * d.ratio * ETA * d.pre_eta)   # 필요한 모터 토크 (전류 제한 이하여야 함)
    return 24.0 * t_need * rpm / (d.holding * d.corner_rpm_24v)


def joint_margins(drives: Dict[str, JointDrive] = None, holdings: Dict[str, float] = None,
                  seal: Dict[str, float] = None) -> Dict[str, Dict[str, float]]:
    """D8: 실질량 기준 필요 토크 대비 용량. holdings 로 모터 홀딩만 바꿔 볼 수 있다.

    capacity 는 구동부 용량 (씰 빼기 전), seal_friction 은 출력축 씰 기동 마찰 (SEAL_FRICTION, seal 로 바꿔 볼 수 있다),
    net_capacity = capacity − seal_friction. 판정값 ratio = net_capacity / required, ratio_no_seal 은 씰 없을 때.
    """
    from orchard_rover import mass_budget
    drives = JOINT_DRIVES if drives is None else drives
    need = mass_budget.required_torques()
    out = {}
    for j, d in drives.items():
        cap = d.capacity(None if holdings is None else holdings[j])
        f = seal_start_nm(j) if seal is None else seal.get(j, seal_start_nm(j))
        out[j] = {"required": need[j], "capacity": cap, "seal_friction": f, "net_capacity": cap - f,
                  "ratio": (cap - f) / need[j], "ratio_no_seal": cap / need[j]}
    return out


def j23_noncontact_breakeven() -> Dict[str, float]:
    """J2·J3 비접촉 씰 마찰이 접촉 씰 (2RS1) 의 몇 배까지면 D8 1.0 을 지키는가 (NONCONTACT_FRACTION 민감도)."""
    m = joint_margins()
    return {j: (m[j]["capacity"] - m[j]["required"]) / CONTACT_2RS1_START_NM[j] for j in ("J2", "J3")}


def j1_slope_check(slope_deg: float = 15.0, drive: JointDrive = None,
                   reach_frac: float = 1.0, seal_nm: float = None) -> Dict[str, float]:
    """D9: 경사에서 J1 토크. 팔이 경사 방향과 직각으로 수평 전개일 때 g·sinθ 성분이 최대.

    required = 동적 ×1.5 × 정적 (문서 30.9 와 같은 계산, 79.7 → 시트 값).
    with_accel 은 정적 + 관성 가속 (J1_RAMP_S 잠정) 으로 참고값이다.
    max_slope_deg: 완전 전개에서 용량이 버티는 경사, reach_limit: slope_deg 에서 허용 모멘트 / 완전 전개 모멘트.
    capacity 는 구동부 용량에서 출력 씰 기동 마찰 (seal_nm, 기본 SEAL_FRICTION["J1"]) 을 뺀 값.
    """
    from orchard_rover import mass_budget
    d = JOINT_DRIVES["J1"] if drive is None else drive
    full = mass_budget.moment_full()
    moment = full * reach_frac
    s = math.sin(math.radians(slope_deg))
    static = moment * s
    required = DYN * static
    f = seal_start_nm("J1") if seal_nm is None else seal_nm
    cap = d.capacity() - f                          # 씰 기동 마찰을 뺀 용량 (joint_margins 와 같은 규칙)
    limit = cap / (DYN * full)
    return {"moment_full": full, "static": static, "required": required, "capacity": cap,
            "seal_friction": f,
            "ratio": cap / required if required > 0 else math.inf,
            "with_accel": static + mass_budget.j1_inertia_torque(),
            "max_slope_deg": math.degrees(math.asin(min(1.0, limit))),
            "reach_limit": min(1.0, cap / (DYN * full * s)) if s > 0 else 1.0}


def j1_restricted_ratio(slope_deg: float = 15.0) -> float:
    """운용 제한(tilt_limits 의 허용 리치)을 적용한 J1 여유비. 제한이 동작하면 1.0 이상이어야 한다."""
    from orchard_rover import tilt_limits
    r = tilt_limits.check_tilt(slope_deg, 0.0, imu_error_deg=0.0)
    frac = r.allowed_reach_mm / r.full_reach_mm
    # 제한이 정확히 용량에 걸리면 1.0 이므로 부동소수 오차를 지운다
    return round(j1_slope_check(slope_deg, reach_frac=frac)["ratio"], 6) if frac > 0 else math.inf


def power_off_hold(drives: Dict[str, JointDrive] = None, slope_deg: float = 15.0,
                   brake_delay_s: float = BRAKE_DELAY_S, driver_hold_s: float = 0.0) -> Dict[str, Dict[str, float]]:
    """D9: 전원 차단 시 관절별 유지 판정과 툴 끝 이동 계산.

    load: 정지 유지에 필요한 최대 정적 토크 (J1 은 slope_deg 경사, J2 는 수평 전개에서 스프링 뺀 값).
    backdrive: 브레이크 없을 때의 저항 = 입력축 저항(BACKDRIVE_FRACTION × 홀딩) × 감속비. 유성·사이클로이드는 역구동된다.
    holds_unbraked: 브레이크 없이 유지되는가. brake_margin: 브레이크 × 감속비 / load (J2 의 전 자세·경사·스프링
                    상실 판정은 j2_brake_check).
    drift_mm: 브레이크 있는 관절이 체결 지연 동안 자유 낙하해 생기는 툴 끝 이동. 치합은 이미 하중 쪽이라 백래시 미포함.
              driver_hold_s 는 전원 차단 뒤 드라이버가 토크를 유지하는 시간 (홀드업, holdup_design. 기본 0 = 없음). 낙하 시간은
              brake_delay_s − driver_hold_s. 브레이크도 저항도 부족하면 inf (유지 불가).
    backlash_mm: 하중 방향이 바뀔 때 추가될 수 있는 값 (참고).
    씰 마찰 (SEAL_FRICTION) 은 유지 쪽으로 작용하므로 넣지 않는다 (보수, j2_brake_check 와 같은 규칙).
    """
    from orchard_rover import mass_budget as mb
    drives = JOINT_DRIVES if drives is None else drives
    st = mb.static_torques()
    loads = dict(st)
    loads["J1"] = mb.moment_full() * math.sin(math.radians(slope_deg))
    loads["J2"] = abs(st["J2"] - mb.j2_demand()["spring_horizontal"])
    tip = mb.X_FLANGE + mb.TIP_OFFSET
    levers = {"J1": tip, "J2": tip, "J3": tip - mb.X_J3, "J4": tip - mb.X_J5, "J5": tip - mb.X_J5,
              "J6": mb.TOOL_ROLL_OFFSET}
    t_free = max(0.0, brake_delay_s - driver_hold_s)
    out: Dict[str, Dict[str, float]] = {}
    for j, d in drives.items():
        load, lever = loads[j], levers[j]
        resist = BACKDRIVE_FRACTION * d.holding * d.ratio
        holds = resist >= load
        brake = d.brake_nm * d.ratio
        i_eff = mb.link_inertia(j) + d.rotor_kgm2 * d.ratio ** 2
        if holds:
            theta = 0.0
        elif brake >= load:
            theta = 0.5 * (load - resist) / i_eff * t_free ** 2
        else:
            theta = math.inf
        out[j] = {"load": load, "backdrive": resist, "holds_unbraked": holds, "has_brake": d.brake_nm > 0,
                  "brake_margin": brake / load if load > 0 else math.inf,
                  "required_backdrive_fraction": load / (d.holding * d.ratio),
                  "lever_mm": lever, "drift_mm": theta * lever,
                  "backlash_mm": math.radians(d.backlash_deg) * lever}
    return out


def power_off_drift_total(drives: Dict[str, JointDrive] = None, slope_deg: float = 15.0,
                          brake_delay_s: float = BRAKE_DELAY_S, driver_hold_s: float = 0.0) -> Dict[str, float]:
    """관절별 이동의 합. straight: 수평 전개 (J4 부하 없음), worst: 관절별 최악을 단순 합산 (상한).

    D9 판정값은 straight (수평 전개 자세의 합, robot-arm-spec.md 와 같은 정의).
    """
    r = power_off_hold(drives, slope_deg, brake_delay_s, driver_hold_s)
    straight = sum(r[j]["drift_mm"] for j in ("J1", "J2", "J3", "J5"))
    worst = sum(v["drift_mm"] for v in r.values())
    return {"straight_mm": straight, "worst_mm": worst, "limit_mm": DRIFT_LIMIT_MM}


def max_free_fall_s(limit_mm: float = DRIFT_LIMIT_MM, key: str = "straight_mm",
                    drives: Dict[str, JointDrive] = None, slope_deg: float = 15.0) -> float:
    """툴 끝 이동이 limit_mm 이 되는 자유 낙하 시간 s (= 브레이크 체결 지연 − 드라이버 유지 시간 의 허용값).

    이동은 낙하 시간의 제곱에 비례한다 (power_off_hold).
    """
    ref = 0.01
    d = power_off_drift_total(drives, slope_deg, brake_delay_s=ref)[key]
    return ref * math.sqrt(limit_mm / d) if d > 0 else math.inf


# ---------------------------------------------------------------------------
# D9 정전 홀드업 (2026-11-06 결정 3, 잠정): 갑작스러운 전원 상실에서 브레이크가 잡을 때까지 드라이버가 토크를 유지
# ---------------------------------------------------------------------------
# 비상정지는 팔 범주 1 (제어 정지 뒤 브레이크, docs/safety-circuit.md 9절) 이라 낙하가 없다. 남는 경우는 팩 분리·
# BMS 차단·퓨즈 같은 갑작스러운 전원 상실이다. 그때 브레이크가 잡는 시각 (최악) = 보조 24 V 유지 약 20 ms
# (SF-04) + 팔 브레이크 체결 50 ms (safety-circuit.md 5절 추정). BRAKE_DELAY_S 30 ms 보다 보수적인 값이다.
AUX_HOLD_S = 0.02
ARM_BRAKE_ENGAGE_S = 0.05
BRAKE_GRIP_WORST_S = AUX_HOLD_S + ARM_BRAKE_ENGAGE_S
HOLDUP_MARGIN = 2.0          # 설계 유지 시간 = 필요 시간 × 2 (브레이크 시간 미측정)
DRIVER_LOGIC_W = 2.0         # 드라이버 손실·로직 (power_budget.ARM_DRIVER_LOSS_W 와 같음)
CAP_TOL = 0.20               # 전해 콘덴서 용량 공차·노화 (−20 %)
# 정지 유지 전력: 두 상 모두 정격 (또는 설정) 전류라고 본 동손 2·I²·R (보수, 마이크로스텝 정지는 I²·R).
# (상 전류 A, 상 저항 Ω): J1·J3 23HS45-4204D-B200 4.2 A 0.9 Ω (goods-88 같은 권선), J4·J5 17HS24-2104D-B025 2.1 A
# 1.6 Ω (goods-753), J6 17HS16-2004D-B025 2.0 A, 저항 미확인 1.4 Ω 어림. J2 는 전류 제한 1.2/3.0 × 4.2 A.
HOLD_PHASE: Dict[str, Tuple[float, float]] = {
    "J1": (4.2, 0.9), "J3": (4.2, 0.9), "J4": (2.1, 1.6), "J5": (2.1, 1.6), "J6": (2.0, 1.4),
    "J2": (4.2 * 1.2 / 3.0, 0.9),
}


@dataclass(frozen=True)
class HoldupRail:
    """홀드업 콘덴서를 다는 드라이버 전원. 콘덴서는 이상적 다이오드 뒤에 두어 드라이버에만 에너지를 준다."""
    name: str
    joints: Tuple[str, ...]
    v0: float            # 전원 상실 순간 콘덴서 전압 (최저 공급 − 다이오드 강하)
    v_min: float         # 드라이버가 정지 토크를 유지하는 최저 입력 (저전압 차단 위, 잠정)
    v_rating: float      # 콘덴서 정격 전압
    cap_each_f: float    # 선정 콘덴서 1 개 용량 F
    n_caps: int


HOLDUP_RAILS: Tuple[HoldupRail, ...] = (
    # 24V_A: 팔 DC-DC 24 V (조정 −2 %) − 이상적 다이오드 0.0 → 23.5 V. MKS 드라이버 12~24 V 동작이나 저전압 차단값
    # 미확인 → 18 V 로 둔다. 정격 35 V ≥ 클램프 27 V × 1.25. 47,000 µF 35 V ×3 (Ø50×105 급 나사 단자)
    HoldupRail("24V_A", ("J1", "J3", "J4", "J5", "J6"), 23.5, 18.0, 35.0, 0.047, 3),
    # J2 버스: 주 버스 최저 30 V − 다이오드 0.5 → 29.5 V. 60 V급 드라이버 최저 입력 24 V 어림.
    # 정격 63 V ≥ 초퍼 44 V × 1.25. 3,300 µF 63 V ×2
    HoldupRail("J2_bus", ("J2",), 29.5, 24.0, 63.0, 0.0033, 2),
)


def hold_power_w(joint: str) -> float:
    """관절 드라이버 정지 유지 전력 W (동손 2·I²·R + 드라이버 손실)."""
    i, r = HOLD_PHASE[joint]
    return 2.0 * i * i * r + DRIVER_LOGIC_W


def required_driver_hold_s(brake_grip_s: float = BRAKE_GRIP_WORST_S) -> float:
    """D9 를 만족하는 최소 드라이버 유지 시간 s = 브레이크가 잡는 시각 − 허용 자유 낙하 시간 (max_free_fall_s)."""
    return max(0.0, brake_grip_s - max_free_fall_s())


def holdup_design(t_hold: float = None, brake_grip_s: float = BRAKE_GRIP_WORST_S) -> Dict[str, Dict[str, float]]:
    """홀드업 콘덴서 크기. t_hold 기본 = required_driver_hold_s × HOLDUP_MARGIN.

    레일별: power_w (정지 유지), energy_j = P × t_hold, c_min_f = 2E / (v0² − v_min²) / (1 − CAP_TOL),
    c_f (선정 합계), usable_j (공차 뺀 사용 가능 에너지), hold_s (선정 용량으로 버티는 시간), ok (hold_s ≥ t_hold).
    "summary": 필요·설계 시간과 설계 시간에서 D9 이동 (brake_grip_s 기준).
    """
    t_req = required_driver_hold_s(brake_grip_s)
    t = HOLDUP_MARGIN * t_req if t_hold is None else t_hold
    out: Dict[str, Dict[str, float]] = {}
    for r in HOLDUP_RAILS:
        p = sum(hold_power_w(j) for j in r.joints)
        dv2 = r.v0 ** 2 - r.v_min ** 2
        c = r.cap_each_f * r.n_caps
        usable = 0.5 * c * (1.0 - CAP_TOL) * dv2
        out[r.name] = {"power_w": p, "energy_j": p * t, "c_min_f": 2.0 * p * t / dv2 / (1.0 - CAP_TOL),
                       "c_f": c, "v_rating": r.v_rating, "v0": r.v0, "v_min": r.v_min,
                       "stored_j": 0.5 * c * r.v0 ** 2, "usable_j": usable, "hold_s": usable / p,
                       "ok": usable / p >= t}
    t_min = min(v["hold_s"] for v in out.values())
    out["summary"] = {"brake_grip_s": brake_grip_s, "max_free_fall_s": max_free_fall_s(), "t_required_s": t_req,
                      "t_design_s": t, "t_achieved_s": t_min,
                      "drift_mm": power_off_drift_total(brake_delay_s=brake_grip_s, driver_hold_s=t_min)["straight_mm"],
                      "drift_no_holdup_mm": power_off_drift_total(brake_delay_s=brake_grip_s)["straight_mm"]}
    return out


J2_PITCH_RANGE_DEG = 15.0   # J2 유지 판정의 차체 앞뒤 경사 범위 (S6·S8 설계 경사)


def j2_brake_check(brake_nm: float = None, pitch_deg: float = J2_PITCH_RANGE_DEG) -> Dict[str, float]:
    """D9: J2 모터축 브레이크가 모든 자세·경사에서 팔을 잡는가.

    정상: 차체 앞뒤 경사 ±pitch_deg, J2 −20~90°, J3 ±120°, J5 ±110°, 툴 0 / 사양값 전부에서
          |중력 모멘트 (세계 수평 기준) − 가스 스프링 토크 (차체 기준 J2 각)| 의 최대.
    스프링 상실 (F-027): 가스 스프링 없이 중력만, 최대는 세계 수평 완전 전개 = mass_budget.moment_full().
    margin = 브레이크 × 1:250 / 부하. 역구동 손실은 유지 쪽으로 작용하므로 넣지 않는다 (보수).
    sweep 정의는 mass_budget.j2_demand 와 같고 동적 계수는 넣지 않는다 (정지 유지).
    """
    from orchard_rover import mass_budget as mb
    d = JOINT_DRIVES["J2"]
    b = d.brake_nm if brake_nm is None else brake_nm
    tool = mb.totals()["tool_kg"]
    worst, pose = 0.0, (0.0, 0.0, 0.0, 0.0, 0.0)
    pitches = [-pitch_deg + 5.0 * k for k in range(int(round(2 * pitch_deg / 5.0)) + 1)]
    for phi in range(-20, 91, 5):
        tau = mb.spring_torque(float(phi))
        for a in pitches:
            for j3 in range(-120, 121, 10):
                for j5 in range(-110, 111, 10):
                    for t in (0.0, tool):
                        load = abs(mb.pose_moment(phi + a, j3, j5, t) - tau)
                        if load > worst:
                            worst, pose = load, (float(phi), a, float(j3), float(j5), t)
    no_spring = mb.moment_full()
    out_nm = b * d.ratio
    return {"brake_nm": b, "brake_out_nm": out_nm, "load_normal": worst, "margin_normal": out_nm / worst,
            "pose_j2": pose[0], "pose_pitch": pose[1], "pose_j3": pose[2], "pose_j5": pose[3], "pose_tool": pose[4],
            "load_spring_lost": no_spring, "margin_spring_lost": out_nm / no_spring,
            "min_brake_nm_spring_lost": no_spring / d.ratio}


if __name__ == "__main__":
    t = joint_static_torques()
    print("=== 정적 토크 (수평 전개, 툴 3 kg) ===")
    for k, v in t.items():
        print(f"  {k:22s}: {v:8.1f}")

    print(f"\n=== 스테퍼 속도-토크 ({ARM_BUS_V:.0f} V) ===")
    joints = {
        "J2 NEMA23 3.0N·m 1:50": (3.0, 50, t["J2_shoulder"]),
        "J3 NEMA23 2.0N·m 1:30": (2.0, 30, t["J3_elbow"]),
        "J4 NEMA17 0.65N·m 1:20": (0.65, 20, t["J4_wrist"]),
    }
    for name, (hold, ratio, need) in joints.items():
        for spd in (10, 20, 30, 45):
            cap, rpm = joint_capacity(hold, ratio, spd)
            ok = "OK " if cap >= need * 1.5 else "부족"
            print(f"  {name:24s} {spd:2d}°/s  motor {rpm:5.0f} rpm  "
                  f"출력 {cap:6.1f} N·m  필요×1.5 {need*1.5:6.1f}  {ok}")

    d = tip_deflection()
    print("\n=== 처짐 ===")
    for k, v in d.items():
        print(f"  {k:16s}: {v:10.1f}")

    print("\n=== 전도 ===")
    for k, v in tipover().items():
        print(f"  {k:16s}: {v:8.2f}")

    print("\n=== 부품 강도 (동적 ×1.5, 항복 기준) ===")
    for part, r in plate_strength().items():
        print(f"  {part:18s} " + "  ".join(f"{k} {v:7.1f}" for k, v in r.items()))
