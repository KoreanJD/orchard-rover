"""하네스 길이와 관절 한계 여유 계산, 팔 하네스 WireViz YAML 생성 (WBS F10).

관절 경로는 orchard_rover/cable_routing.py의 define_routes()와 JointRoute.analyse()를 그대로 쓴다.
cable_routing의 cable_len은 최악 각도의 필요 길이와 같아서 그 각도에서 여유가 0이다. 그래서 여기서
설치 길이 = cable_len + 추가 여유로 정하고, 양쪽 관절 한계에서 여유를 다시 계산한다.

실행:
    .venv/Scripts/python.exe hardware/harness/harness_margin.py          표 출력, YAML 갱신
    wireviz hardware/harness/arm_harness.yml                             도면 생성 (Graphviz 필요)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

from orchard_rover import cable_routing as _cr
from orchard_rover.cable_routing import (SECTIONS, TAP_MAX_MM, Conductor, JointRoute, bundle_od, define_routes, drum_for,
                                         straight_runs, tap_lengths)

HERE = Path(__file__).resolve().parent
ARM_YAML = HERE / "arm_harness.yml"

# 잠정: 추가 여유. 클램프 편차와 재단 오차를 덮는 값. I4 시험으로 재검토
ALLOWANCE_RATIO = 0.10
ALLOWANCE_MIN_MM = 20.0
LENGTH_STEP_MM = 5.0

# cable_routing.report()의 직선 구간과 베이스 여유와 같은 값
BASE_ALLOWANCE_MM = 300.0
WRAP_TANGENT_MM = 2 * 40.0     # cable_routing JointRoute.analyse()의 wrap 접선 길이

# 차체 (전부 잠정). 피벗 좌표는 rocker-bogie-suspension.md. 제어함 글랜드는 F11 배치 (enclosure.py, 2026-11-07):
# 프레임 안 가운데 제어함 바닥 판 뒤 줄 좌측 끝 (X −60, Y 165, Z 342). 이전 가정은 프레임 중앙 하단 (0, 150, 400)
ROCKER_RANGE_DEG = (-25.0, 25.0)   # 잠정: 차동 해석 ±15°(문서), test_shoulder_joint의 스윙 25°를 상한으로 사용. 스토퍼 미정
BOGIE_RANGE_DEG = (-30.0, 30.0)    # 잠정: 100 mm 턱에서 보기 기울기 약 13°에 여유. 스토퍼 미정
HUB_BUNDLE: List[Conductor] = [
    Conductor("상선 3C", 3, 2.5, 8.5, "잠정, 구동 유닛 200 W 모터 상선 (2026-11-06)"),
    Conductor("홀·온도 6C", 6, 0.25, 5.5, "잠정, 차폐"),
    Conductor("휠 브레이크 2C", 2, 0.5, 4.2, "잠정, 모터 일체 브레이크 0.6 N·m, 24 V 10 W = 0.42 A"),
]
BOX_GLAND = (-60.0, 165.0, 342.0)
FRAME_CLAMP = (-60.0, 400.0, 340.0)
ROCKER_CLAMP = (60.0, 445.0, 270.0)
ROCKER_PIVOT = (0.0, 439.0, 300.0)
BOGIE_PIVOT = (-225.0, 459.0, 200.0)
BOGIE_ROCKER_CLAMP = (-225.0, 445.0, 260.0)
BOGIE_MID_CLAMP = (-165.0, 470.0, 170.0)
BOGIE_REAR_CLAMP = (-285.0, 470.0, 170.0)
FRONT_END = (370.0, 445.0, 165.0)
MID_END = (-80.0, 470.0, 130.0)
REAR_END = (-370.0, 470.0, 130.0)
ROUTING_FACTOR = 1.10              # 잠정: 직선 구간 굴곡


@dataclass(frozen=True)
class Margin:
    name: str
    kind: str
    range_deg: Tuple[float, float]
    cable_len: float        # cable_routing이 계산한 길이
    installed: float        # 설치 길이
    required_lo: float      # 하한 각도의 필요 길이
    required_hi: float      # 상한 각도의 필요 길이
    required_max: float     # 범위 전체 최대 필요 길이

    @property
    def margin_lo(self) -> float:
        return self.installed - self.required_lo

    @property
    def margin_hi(self) -> float:
        return self.installed - self.required_hi

    @property
    def margin_min(self) -> float:
        return self.installed - self.required_max


def required_length(route: JointRoute, deg: float) -> float:
    """각도 deg에서 필요한 케이블 길이. JointRoute.analyse()와 같은 모델을 각도별로 계산한다."""
    distance = math.dist(route.clamp_fixed, route.moving_point(deg))
    if route.kind == "wrap":
        return route.r_wrap * math.radians(route.wrap_deg(deg)) + WRAP_TANGENT_MM
    if route.kind == "pitch":
        return distance + math.pi * 7.5 * route.bundle * 0.5
    return max(distance, 200.0 * abs(deg) / 180.0)


def installed_length(cable_len: float) -> float:
    extra = max(cable_len * ALLOWANCE_RATIO, ALLOWANCE_MIN_MM)
    return math.ceil((cable_len + extra) / LENGTH_STEP_MM) * LENGTH_STEP_MM


def _margin(route: JointRoute) -> Margin:
    lo, hi = route.range_deg
    cable_len = route.analyse()["cable_len"]
    count = int(hi - lo) + 1
    worst = max(required_length(route, lo + (hi - lo) * i / (count - 1)) for i in range(count))
    return Margin(route.name, route.kind, route.range_deg, cable_len, installed_length(cable_len),
                  required_length(route, lo), required_length(route, hi), worst)


def arm_margins() -> List[Margin]:
    return [_margin(route) for route in define_routes()]


def _rocker_route(tag: str) -> JointRoute:
    return JointRoute(f"{tag}_rocker", ROCKER_PIVOT, (0, 1, 0), FRAME_CLAMP, ROCKER_CLAMP,
                      ROCKER_RANGE_DEG, "pitch", bundle_od(HUB_BUNDLE))


def _bogie_route(tag: str, moving: Tuple[float, float, float]) -> JointRoute:
    return JointRoute(f"{tag}_bogie", BOGIE_PIVOT, (0, 1, 0), BOGIE_ROCKER_CLAMP, moving,
                      BOGIE_RANGE_DEG, "pitch", bundle_od(HUB_BUNDLE))


def chassis_margins() -> List[Margin]:
    """한쪽 면의 피벗 통과 구간. 좌우 대칭이므로 3개 휠 로커 + 2개 휠 보기, 총 5개."""
    routes = [_rocker_route("front"), _rocker_route("mid"), _rocker_route("rear"),
              _bogie_route("mid", BOGIE_MID_CLAMP), _bogie_route("rear", BOGIE_REAR_CLAMP)]
    return [_margin(route) for route in routes]


def _straight(a, b) -> float:
    return math.dist(a, b) * ROUTING_FACTOR


def wheel_lengths() -> Dict[str, float]:
    """휠별 제어함→휠 커넥터 설치 길이 mm. 좌우 같다. 허브 모터 쪽 순정 피그테일은 C3 후 뺀다."""
    pivots = {m.name: m.installed for m in chassis_margins()}
    box = _straight(BOX_GLAND, FRAME_CLAMP)
    to_bogie = _straight(ROCKER_CLAMP, BOGIE_ROCKER_CLAMP)
    lengths = {
        "front": box + pivots["front_rocker"] + _straight(ROCKER_CLAMP, FRONT_END),
        "mid": box + pivots["mid_rocker"] + to_bogie + pivots["mid_bogie"] + _straight(BOGIE_MID_CLAMP, MID_END),
        "rear": box + pivots["rear_rocker"] + to_bogie + pivots["rear_bogie"] + _straight(BOGIE_REAR_CLAMP, REAR_END),
    }
    return {k: math.ceil(v / 50.0) * 50.0 for k, v in lengths.items()}


def routing_total_mm() -> float:
    """구간별 합을 cable_len 기준으로 다시 더한 값. 설치 길이 아님."""
    return BASE_ALLOWANCE_MM + sum(m.cable_len for m in arm_margins()) + sum(straight_runs().values())


def routing_report_total_mm() -> float:
    """cable_routing.report() 문자열의 트렁크 총장."""
    from orchard_rover.cable_routing import report

    text = report(define_routes())
    return float(text.split("트렁크 총장 ≈")[1].split()[0])


def arm_sections() -> Dict[str, float]:
    """팔 하네스 구간별 설치 길이 mm. 구간은 드라이버 분기점 사이다."""
    m = {row.name: row.installed for row in arm_margins()}
    s = straight_runs()
    return {
        "S1 베이스→JB1": BASE_ALLOWANCE_MM,
        "S2 JB1→JB2 (J1 꼬임)": m["J1_yaw"],
        "S3 JB2→JB3 (J2 드럼, 상완, J3 드럼)": m["J2_shoulder"] + s["upper"] + m["J3_elbow"],
        "S4 JB3→JB5 (J4 꼬임, 전완)": m["J4_roll"] + s["forearm"],
        "S5 JB5→JB6 (요크 건넘, J5 드럼)": s["yoke"] + m["J5_pitch"] + s["wrist"],
        "S6 JB6→툴 (J6 꼬임)": s["tool"] + m["J6_tool_roll"],
    }


def tap_installed_mm() -> Dict[str, float]:
    """드라이버 분기 설치 길이 mm. J3~J6 는 cable_routing.tap_lengths() 를 10 mm 올림, J1·J2 는 상한 150 (접속함
    위치 미정, 잠정). 모두 TAP_MAX_MM 이하여야 한다."""
    out = {j: TAP_MAX_MM for j in ("J1", "J2")}
    out.update({j: math.ceil(v / 10.0) * 10.0 for j, v in tap_lengths().items()})
    return out


def min_margin_mm() -> float:
    """팔과 차체의 모든 관절 한계에서 가장 작은 케이블 여유 mm. F10 게이트용."""
    return min(m.margin_min for m in arm_margins() + chassis_margins())


def min_margin_outer_layer_mm() -> float:
    """드럼에서 가닥이 두 층으로 감길 때 바깥 층이 남는 길이 mm. 가장 작은 값을 낸다.

    cable_routing은 감김 반경을 드럼 면 + 번들/2로 본다. 드럼 폭(Drum.width)이 가닥을 나란히 다 눕히기에 좁아
    두 층이 되면 바깥 층 중심은 드럼 면 + 1.5 × 최대 가닥 OD에 놓인다. 설치 길이가 그 경우도 덮는지 본다.
    """
    current = {m.name: m.installed for m in arm_margins()}
    margins = []
    for route in define_routes():
        if route.kind != "wrap":
            continue
        drum = drum_for(route.name)
        od_max = max(c.od for c in SECTIONS[drum.section])
        wrapped = max(route.wrap_deg(a) for a in route.range_deg)
        need = (drum.radius + 1.5 * od_max) * math.radians(wrapped) + WRAP_TANGENT_MM
        margins.append(current[route.name] - need)
    return min(margins)


def drum_flat_width_mm(route_name: str) -> float:
    """드럼 구간 가닥을 한 층으로 나란히 눕혔을 때 폭 mm. Drum.width보다 크면 두 층이다."""
    return sum(c.qty * c.od for c in SECTIONS[drum_for(route_name).section])


def drum_bend_check() -> List[Dict[str, object]]:
    """드럼 관절에서 가닥별 굽힘 반경을 가닥의 동적 굽힘 계수 × OD와 비교한다.

    안쪽 층(드럼 면에 닿는 가닥)으로 본다. 바깥 층은 반경이 더 커서 이 판정이 덮는다. 계수와 근거는
    cable_routing.Conductor.bend_factor, source (기본 7.5×d 잠정, CAN 10×d).
    """
    rows: List[Dict[str, object]] = []
    for route in define_routes():
        if route.kind != "wrap":
            continue
        drum = drum_for(route.name)
        for conductor in SECTIONS[drum.section]:
            actual = drum.radius + conductor.od / 2
            needed = conductor.bend_factor * conductor.od
            rows.append({"joint": route.name, "cable": conductor.name, "od": conductor.od,
                         "factor": conductor.bend_factor, "source": conductor.source,
                         "radius": actual, "needed": needed, "ok": actual >= needed,
                         "margin": actual - needed,
                         "drum_d_needed": 2 * (needed - conductor.od / 2)})
    return rows


# ---------------------------------------------------------------------------
# WireViz YAML
# ---------------------------------------------------------------------------
# 2026-11-06 결정 4A: J1, J3~J6 드라이버는 절연 DC-DC의 24V_A 레일, 툴은 주 버스 36V_T.
# 2026-11-06 사용자 결정: J2 드라이버만 60 V급으로 주 버스에 직결한다 (제어함 FU 7.5 A, 1.5 mm²).
# J2 버스선(+BUS_J2, 0V_BUS_J2)은 S1, S2만 지나 JB2에서 끝난다. 드럼 구간에는 들어가지 않는다.
# 24V_A와 BRK24는 JB6까지 간다 (J1~J6 모두 브레이크). JB3 뒤 24V_A는 J5, J6 몫이라 0.75 mm²로 줄인다 (잠정).
# BRK24는 보조 24 V에서 안전 회로 KB1(+극), KB2(−극)를 거친다. 전원이 끊기면 브레이크가 체결된다 (safety-circuit.md).
_PRE_J4 = ["+24V_A", "0V_A", "CAN_H", "CAN_L", "BRK24+", "BRK24-", "DRV_EN", "+36V_T", "0V_T",
           "TOOL_EN", "IO_GND", "SPARE1", "SPARE2", "SPARE3", "GMSL2"]
_J2_BUS = ["+BUS_J2", "0V_BUS_J2"]
# 2026-11-13 (W3-b, F12): 팔 본딩선 BOND 1.5 mm² 녹황 1가닥을 X_BASE(베이스 판 스터드)부터 JB6까지 넣고 접속함마다 모터
# 플랜지로 분기한다 (docs/grounding-shielding.md 2, 6절). 기존 핀 번호를 지키려고 맨 뒤에 붙인다
_BOND = ["BOND"]
_BOND_WIRE = ["1.5 GNYE"]
_PRE_J2 = _PRE_J4 + _J2_BUS + _BOND  # S1, S2, JB1, JB2. 핀 16, 17(J2 버스), 18(BOND)을 뒤에 붙여 기존 핀 번호를 지킨다
_PRE_J4B = _PRE_J4 + _BOND           # S3, JB3. BOND는 핀 16
_J2_BUS_WIRE = ["1.5 PK", "1.5 BK"]  # 60 V 이상 절연, 고유연 (잠정)
_S4 = ["+24V_A", "0V_A", "+36V_T", "0V_T", "CAN_H", "CAN_L", "BRK24+", "BRK24-", "DRV_EN", "TOOL_EN",
       "IO_GND", "GMSL2"]
_TOOL = ["+36V_T", "0V_T", "CAN_H", "CAN_L", "DRV_EN", "TOOL_EN", "IO_GND", "GMSL2"]
_S5_WIRE = ["0.75 RD", "0.75 BK", "4.0 OG", "4.0 BK", "0.25 WH", "0.25 BU", "0.5 VT", "0.5 GY", "0.25 GN",
            "0.25 YE", "0.25 BN", "GMSL2 COAX"]
_S6_WIRE = ["2.5 OG", "2.5 BK", "0.25 WH", "0.25 BU", "0.25 GN", "0.25 YE", "0.25 BN", "GMSL2 COAX"]
_PRE_WIRE = ["6.0 RD", "6.0 BK", "0.25 WH STP", "0.25 BU STP", "0.5 VT", "0.5 GY", "0.5 GN",
             "4.0 OG", "4.0 BK", "0.25 YE", "0.25 BN", "0.25 NC", "0.25 NC", "0.25 NC", "GMSL2 COAX"]
_S4_WIRE = ["0.75 RD", "0.75 BK", "4.0 OG", "4.0 BK", "0.25 WH STP", "0.25 BU STP", "0.5 VT", "0.5 GY",
            "0.5 GN", "0.25 YE", "0.25 BN", "GMSL2 COAX"]
_TAP_WIRE = ["1.0 RD", "1.0 BK", "0.25 WH", "0.25 BU", "0.25 GN"]
_TAP_WIRE_J2 = ["1.5 PK", "1.5 BK", "0.25 WH", "0.25 BU", "0.25 GN"]
_BRAKE_JOINTS = (("J1", "JB1"), ("J2", "JB2"), ("J3", "JB3"), ("J4", "JB3"), ("J5", "JB5"), ("J6", "JB6"))
_BOND_PIN = {"JB1": 18, "JB2": 18, "JB3": 16, "JB5": 13, "JB6": 13}

# ---------------------------------------------------------------------------
# 퓨즈와 허용 전류 (E3 규칙: 허용 ≥ 1.25 × 전류, 전류 ≤ 퓨즈 ≤ 허용)
# ---------------------------------------------------------------------------
# power_budget.AMPACITY_A는 1.5 mm² 이상만 있다. 그 아래는 유연 코드 2심 값(내 지식, 원문 미대조)을 쓴다.
# 같은 온도 보정을 곱한다. 잠정. 고유연 케이블을 고르면 제조사 값으로 바꾼다.
SMALL_AMPACITY_A = {0.5: 3.0, 0.75: 6.0, 1.0: 10.0}
SINGLE_CIRCUIT = 1.0   # 분기 150 mm는 전원 회로 1개라 묶음 보정 없음
# 24V_A 분기함 퓨즈. 1.25배 규칙의 최소 표준값 (잠정). 드라이버 입력 콘덴서 돌입을 견디는 지연형으로 고른다
# 2026-11-07: J4·J5 피크가 1.28 → 1.62 A (power_budget) 라 1.25배 2.03 A → 3 A
TAP_FUSE_A = {"J1": 7.5, "J3": 5.0, "J4": 3.0, "J5": 3.0, "J6": 2.0}


def wire_allowable_a(mm2: float, grouping: float) -> float:
    from orchard_rover import power_budget as pb

    if mm2 in SMALL_AMPACITY_A:
        return SMALL_AMPACITY_A[mm2] * pb.TEMP_FACTOR * grouping
    return pb.allowable_a(mm2, grouping)


@dataclass(frozen=True)
class FuseRow:
    name: str
    rail: str
    current_a: float
    mm2: float
    fuse_a: float
    allowable_a: float
    fuse_at: str

    @property
    def ok(self) -> bool:
        return self.allowable_a >= 1.25 * self.current_a and self.current_a <= self.fuse_a <= self.allowable_a

    @property
    def rule_fuse_a(self) -> float:
        from orchard_rover import power_budget as pb

        return pb.select_fuse(self.current_a)


def fuse_checks() -> List[FuseRow]:
    """팔 하네스의 분기·구간별 퓨즈와 전선. 전류는 power_budget의 관절 피크와 브레이크 코일 값이다."""
    from orchard_rover import power_budget as pb

    rail = pb.ARM_RAIL_V
    per = {j: pb._joint_peak_w(*v) / rail for j, v in pb.ARM_JOINTS.items()}
    j2 = pb.j2_peak_w() / pb.V_LOW
    brake = pb.arm_brake_w() / 24.0
    wheel = pb.WHEEL_BRAKE_W * pb.BRAKE_HOLD_FRACTION / 24.0
    g = pb.BUNDLE_FACTOR
    rows = [
        # 2026-11-13: SD-500L-24 정격 21 A → 규칙 퓨즈 30 A. 4 mm²(허용 27.8 A)는 30 A 퓨즈를 못 받아 6 mm²
        FuseRow("24V_A 트렁크 S1~S3", "24V_A", pb.ARM_DCDC_RATED_A, ARM_TRUNK_MM2, 30.0,
                wire_allowable_a(ARM_TRUNK_MM2, g), "제어함 DC-DC 출력"),
        FuseRow("24V_A JB3→JB6 (J5+J6)", "24V_A", per["J5"] + per["J6"], 0.75, 3.0, wire_allowable_a(0.75, g), "JB3"),
        FuseRow("J2 버스 S1~S2 + 분기", "주 버스", j2, 1.5, 7.5, wire_allowable_a(1.5, g), "제어함 FU-J2"),
        FuseRow("툴 36V_T S1~S5", "주 버스", pb.TOOL_PEAK_W / pb.V_LOW, 4.0, 15.0, wire_allowable_a(4.0, g), "제어함"),
        FuseRow("툴 피그테일 S6", "주 버스", pb.TOOL_PEAK_W / pb.V_LOW, 2.5, 15.0, wire_allowable_a(2.5, g), "제어함"),
        FuseRow("팔 브레이크 BRK24 트렁크", "24 V 보조", brake, 0.5, 2.0, wire_allowable_a(0.5, g), "제어함 FU-BA"),
        FuseRow("휠 브레이크 분기 (휠당)", "24 V 보조", wheel, 0.5, 2.0, wire_allowable_a(0.5, g), "제어함 FU-BW1~6"),
        # H-C8: 초퍼 저항 2.0 Ω, 44 V 에서 22 A. 30 A 퓨즈 (2026-11-08, 2.5 mm²/25 A 에서 변경). 2026-11-23 4 → 6 mm²:
    # 커넥터를 DTHD 사이즈 8 단극 (8~10 AWG, 60 A) 으로 바꾸며 전선 범위에 맞춤 (DTP 사이즈 12 는 25 A 라 퓨즈보다 약함)
        FuseRow("초퍼 저항선 H-C8", "주 버스", pb.CHOPPER_ON_V / pb.CHOPPER_R, 6.0, 30.0, wire_allowable_a(6.0, 1.0), "제어함 초퍼 분기"),
    ]
    for joint, current in per.items():
        rows.append(FuseRow(f"{joint} 분기 T_{joint}", "24V_A", current, 1.0, TAP_FUSE_A[joint],
                            wire_allowable_a(1.0, SINGLE_CIRCUIT), "분기함"))
    rows.append(FuseRow("J2 분기 T_J2", "주 버스", j2, 1.5, 7.5, wire_allowable_a(1.5, SINGLE_CIRCUIT),
                        "제어함 FU-J2 (분기함 퓨즈 없음)"))
    # 1차 예초 분기 H-W1 (2026-11-23): 헤드 평균 + 슬라이드 평균 / 저전압 = 12.7 A, FU 20 A (KT 뒤, safety-circuit 12.1절).
    # 전선은 12 AWG (3.31 mm²) 지만 허용 전류표에 없는 단면이라 한 단계 아래 2.5 mm² 값으로 보수 판정 (회로 1개)
    from orchard_rover import weeder as wd

    rows.append(FuseRow("예초 분기 36V_T H-W1 (1차)", "주 버스", (wd.P.head_avg_w + wd.P.slide_avg_w) / pb.V_LOW, 2.5,
                        20.0, wire_allowable_a(2.5, SINGLE_CIRCUIT), "제어함 FU 20 A (KT 뒤)"))
    return rows


# ---------------------------------------------------------------------------
# 24V_A 6 mm²와 본딩선을 넣은 트렁크 점검 (W3-b, 2026-11-13)
# ---------------------------------------------------------------------------
# 2026-11-18: cable_routing.SECTIONS에 6 mm²와 본딩선을 반영했다. 그래서 대체 표 대신 SECTIONS를 그대로 보고,
# 비교용 이전 구성(4 mm², 본딩선 없음)은 cable_routing.sections_before_2026_11_13()으로 본다.
ARM_TRUNK_MM2 = 6.0
P24_6 = _cr.P24_6
BOND_COND = _cr.BOND
# IEC 60364-5-52 B.52.17 묶음 보정 (원문 미대조, 잠정): 2회로 0.80, 3회로 0.70. 본딩선은 부하 회로가 아니라 세지 않는다.
# S1·S2와 H-C5에는 24V_A, 36V_T, J2 버스 3회로가 함께 지난다
GROUPING_BY_CIRCUITS = {1: 1.0, 2: 0.80, 3: 0.70}
SECTION_POWER_CIRCUITS = {"S1": 3, "S2": 3, "S3": 2, "S4": 2, "S5": 2, "S6": 1}
COPPER_K_PVC = 115.0       # 단열 단락 계수 A·√s/mm² (구리, PVC 70→160 °C). IEC 60364-5-54 표 A.54.2, 원문 미대조
FAULT_PROXY = (5.0, 1.0)   # 퓨즈 차단 I²t 대용: 정격 5배 전류 1 s (보수 가정, 퓨즈 데이터시트 미대조)
BOND_LIMIT_OHM = 0.1       # grounding-shielding.md 2절 기준 (잠정)
BOND_TERMINATION_MOHM = 1.0  # 접속함 단자·링 단자·톱니 와셔 하나당 (잠정, 측정 전)
BOND_UPSTREAM_OHM = 0.005    # GS → 프레임 → 팔 베이스 판 브레이드 (chassis_harness.bonding_plan, 잠정)


def proposed_sections() -> Dict[str, List[Conductor]]:
    """현재 구간 표 (2026-11-18부터 cable_routing.SECTIONS 그대로: 24V_A 6 mm², S1~S5 본딩선)."""
    return {sec: list(conds) for sec, conds in SECTIONS.items()}


def bond_min_mm2(fuse_a: float) -> float:
    """S ≥ √(I²t) / k, I²t = (5 × 퓨즈)² × 1 s."""
    mult, t = FAULT_PROXY
    return math.sqrt((mult * fuse_a) ** 2 * t) / COPPER_K_PVC


def bond_resistance_ohm(length_mm: float, mm2: float = 1.5, terminations: int = 8, temp_c: float = 70.0) -> float:
    from orchard_rover import power_budget as pb

    return pb.wire_ohm_per_m(mm2, temp_c) * length_mm / 1000.0 + terminations * BOND_TERMINATION_MOHM * 1e-3


def trunk_bonding_check() -> Dict[str, object]:
    """24V_A 6 mm² + 본딩선 1.5 mm²를 넣은 팔 트렁크 점검 결과."""
    from orchard_rover import power_budget as pb
    from orchard_rover.cable_routing import CAMERA, DRUMS, POWER, TOOL, TRUNK

    new = proposed_sections()
    old = _cr.sections_before_2026_11_13()
    od = {sec: (bundle_od(old[sec]), bundle_od(new[sec])) for sec in SECTIONS}
    power_tube = bundle_od(POWER)
    signal_tube = bundle_od(TRUNK + TOOL + CAMERA)          # TRUNK에 본딩선 포함
    bends = []
    for joint, drum in DRUMS.items():
        for c in new[drum.section]:
            actual, needed = drum.radius + c.od / 2, c.bend_factor * c.od
            bends.append({"joint": joint, "cable": c.name, "radius": actual, "needed": needed, "ok": actual >= needed})
    widths = {joint: (sum(c.qty * c.od for c in new[d.section]), d.width) for joint, d in DRUMS.items()}
    # 두 층 감김 바깥 층 여유: min_margin_outer_layer_mm()와 같은 식, 최대 가닥 OD만 바꿈
    current = {m.name: m.installed for m in arm_margins()}
    outer = []
    for route in define_routes():
        if route.kind != "wrap":
            continue
        drum = drum_for(route.name)
        od_max = max(c.od for c in new[drum.section])
        wrapped = max(route.wrap_deg(a) for a in route.range_deg)
        outer.append(current[route.name] - ((drum.radius + 1.5 * od_max) * math.radians(wrapped) + WRAP_TANGENT_MM))
    ampacity = []
    for sec in ("S1", "S2", "S3"):
        g = GROUPING_BY_CIRCUITS[SECTION_POWER_CIRCUITS[sec]]
        for name, i, mm2, fuse in (("24V_A", pb.ARM_DCDC_RATED_A, ARM_TRUNK_MM2, 30.0),
                                   ("24V_A 4 mm² (이전)", pb.ARM_DCDC_RATED_A, 4.0, 30.0),
                                   ("36V_T", pb.TOOL_PEAK_W / pb.V_LOW, 4.0, 15.0)):
            allow = wire_allowable_a(mm2, g)
            ampacity.append({"section": sec, "circuit": name, "grouping": g, "current_a": i, "mm2": mm2,
                             "fuse_a": fuse, "allowable_a": allow,
                             "ok": allow >= 1.25 * i and i <= fuse <= allow})
    bond_len = sum(list(arm_sections().values())[:5])
    r_bond = bond_resistance_ohm(bond_len) + BOND_UPSTREAM_OHM
    return {"od": od, "power_tube": power_tube, "signal_tube": signal_tube, "tube_limit": 20.0 * 0.7,
            "bends": bends, "drum_width": widths, "outer_layer_min": min(outer), "ampacity": ampacity,
            "bond_len_mm": bond_len, "bond_r_ohm": r_bond, "bond_r_ok": r_bond <= BOND_LIMIT_OHM,
            "bond_r_075_ohm": bond_resistance_ohm(bond_len, 0.75) + BOND_UPSTREAM_OHM,
            "bond_min_mm2": {f: bond_min_mm2(f) for f in (7.5, 15.0, 30.0)}}


def _tap_note(joint: str) -> str:
    if joint == "J2":
        return "J2 main bus 30-44 V, 60 V insulation. Fused 7.5 A in control box (FU-J2), no fuse at JB2 (tentative)"
    return f"24V_A tap with {TAP_FUSE_A[joint]:g} A slow-blow driver fuse at junction (tentative)"


def _cable(label: str, length_mm: float, wires: List[str], note: str) -> List[str]:
    return [f"  {label}:", "    category: bundle", f"    length: {length_mm / 1000.0:.3f}",
            f"    wirecount: {len(wires)}", "    wirelabels: [" + ", ".join(f'"{w}"' for w in wires) + "]",
            f'    notes: "{note}"', ""]


def _junction(name: str, pins: List[str], note: str) -> List[str]:
    labels = ", ".join(f'"{p}"' for p in pins)
    return [f"  {name}:", '    type: "inline junction IP65 (tentative)"', f"    pinlabels: [{labels}]",
            f'    notes: "{note}"', ""]


def _plug(name: str, kind: str, pins: List[str], note: str) -> List[str]:
    labels = ", ".join(f'"{p}"' for p in pins)
    return [f"  {name}:", f'    type: "{kind}"', f"    pinlabels: [{labels}]", f'    notes: "{note}"', ""]


def _link(a: str, a_pins, cable: str, c_pins, b: str, b_pins) -> List[str]:
    fmt = lambda v: "[" + ", ".join(str(x) for x in v) + "]"
    return [f"  - - {a}: {fmt(a_pins)}", f"    - {cable}: {fmt(c_pins)}", f"    - {b}: {fmt(b_pins)}"]


# 베이스 격벽 커넥터 (2026-11-18). 24V_A 6 mm² 21 A·30 A 퓨즈는 DTP 사이즈 12 접점(12~14 AWG, 2.08~3.31 mm², 25 A)에
# 들어가지 않는다. 24V_A +/0V를 Deutsch DTHD 단극 사이즈 8 (DTHD04-1-8P / DTHD06-1-8S, 접점 0460-204-08141 /
# 0462-203-08141: 8~10 AWG, 5~8 mm², 60 A, 실 절연 외경 4.83~6.09 mm. TE 제품 쪽 확인) 2쌍으로 뺀다.
# 36V_T 4 mm²도 사이즈 12 범위 밖이라 같은 문제가 남는다 (docs/harness-list.md H-A4, 미결)
X_BASE_TYPE = ("Base plate bulkhead: 2x Deutsch DTHD 1P size 8 (24V_A, 0V_A, 6 mm2, 60 A contacts) + DTP 2P (36V_T, "
               "4 mm2 open) + DT 2P (J2 bus) + M12 A 5P + M12 A 8P + GMSL2 coax + bond stud (tentative)")


def render_arm_yaml() -> str:
    sections = list(arm_sections().values())
    pre16 = list(range(1, 17))
    pre18 = list(range(1, 19))
    n8 = list(range(1, 9))
    n13 = list(range(1, 14))
    y: List[str] = [
        "# 생성 파일. hardware/harness/harness_margin.py로 다시 만든다. 직접 고치지 않는다.",
        "# 길이는 cable_routing.py + 추가 여유. 커넥터와 드라이버는 잠정(F4, H4 미결).",
        "metadata:", '  title: "Orchard rover arm harness (first draft, tentative)"', "",
        "connectors:",
    ]
    y += _plug("X_BASE", X_BASE_TYPE, _PRE_J2, "From control box H-C5, H-C6. CAN term 120R at MCU end. BRK24 switched both poles by KB1, KB2")
    y += _junction("JB1", _PRE_J2, "Tap J1 driver and brake, under base plate. J2 bus passes through")
    y += _junction("JB2", _PRE_J2, "Tap J2 driver (main bus) and brake, J1 bracket. J2 bus ends here")
    y += _junction("JB3", _PRE_J4B, "Tap J3 and J4 drivers and brakes, forearm plate. 24V_A drops to 0.75 mm2")
    y += _junction("JB5", _S4 + _BOND, "Tap J5 driver and brake, yoke. CAN moves from STP to tool 5C pair")
    y += _junction("JB6", _S4 + _BOND, "Tap J6 driver and brake, wrist block. 24V_A, BRK24 and BOND end here")
    y += _plug("X_TOOL", "M12 L 5P + M12 A 5P (tentative) on wrist block", _TOOL, "Tool node on 36V_T. CAN term 120R here")
    drv = ["+24V_A", "0V_A", "CAN_H", "CAN_L", "EN"]
    for joint in ("J1", "J2", "J3", "J4", "J5", "J6"):
        if joint == "J2":
            y += _plug("D_J2", "Driver input, 60 V class on main bus 30-44 V (F4, not selected)",
                       ["+BUS_J2", "0V_BUS_J2", "CAN_H", "CAN_L", "EN"],
                       "J2 driver. Stub 150 mm max. Not isolated: CAN and EN ground reference open (safety-circuit.md)")
            continue
        y += _plug(f"D_{joint}", "Driver input, MKS 12-24 V on isolated 24V_A rail (F4)", drv,
                   f"{joint} driver. Stub 150 mm max")
    brk = ["BRK24+", "BRK24-"]
    for joint, _ in _BRAKE_JOINTS:
        y += _plug(f"B_{joint}", "Brake leads, power-off engage", brk, f"{joint} brake. Released only while safety chain closed")
    for joint, _ in _BRAKE_JOINTS:
        y += _plug(f"G_{joint}", "Ring lug M4 + serrated washer on motor flange (bond)", _BOND,
                   f"{joint} motor flange bond. Bearings do not conduct (grounding-shielding.md 2)")
    y.append("cables:")
    y += _cable("S1", sections[0], _PRE_WIRE + _J2_BUS_WIRE + _BOND_WIRE, "Base run. J2 bus 1.5 mm2 60 V. 24V_A 6 mm2")
    y += _cable("S2", sections[1], _PRE_WIRE + _J2_BUS_WIRE + _BOND_WIRE, "J1 twist loop. J2 bus 1.5 mm2 60 V. 24V_A 6 mm2")
    y += _cable("S3", sections[2], _PRE_WIRE + _BOND_WIRE,
                "J2 housing wrap D168, upper arm channel (2 tubes D20), J3 ring drum D100. 24V_A 6 mm2")
    y += _cable("S4", sections[3], _S4_WIRE + _BOND_WIRE, "J4 twist, forearm")
    y += _cable("S5", sections[4], _S5_WIRE + _BOND_WIRE, "J5 drum D90")
    y += _cable("S6", sections[5], _S6_WIRE, "J6 pigtail, 2.5 mm2 to fit M12 L")
    taps = tap_installed_mm()
    for joint in ("J1", "J2", "J3", "J4", "J5", "J6"):
        y += _cable(f"T_{joint}", taps[joint], _TAP_WIRE_J2 if joint == "J2" else _TAP_WIRE, _tap_note(joint))
    for joint, _ in _BRAKE_JOINTS:
        y += ["  TB_" + joint + ":", "    wirecount: 2", "    length: 0.15", "    gauge: 0.5 mm2", "    colors: [VT, GY]", ""]
    for joint, _ in _BRAKE_JOINTS:
        y += ["  TG_" + joint + ":", "    wirecount: 1", "    length: 0.15", "    gauge: 1.5 mm2", "    colors: [GNYE]", ""]
    y.append("connections:")
    y += _link("X_BASE", pre18, "S1", pre18, "JB1", pre18)
    y += _link("JB1", pre18, "S2", pre18, "JB2", pre18)
    y += _link("JB2", list(range(1, 16)) + [18], "S3", pre16, "JB3", pre16)
    # 24V_A, BRK24, BOND는 JB6까지, 36V_T는 툴까지. S4, S5 핀 순서는 _S4 + BOND, S6과 툴은 _TOOL
    jb3_to_s4 = [1, 2, 8, 9, 3, 4, 5, 6, 7, 10, 11, 15, 16]
    y += _link("JB3", jb3_to_s4, "S4", n13, "JB5", n13)
    y += _link("JB5", n13, "S5", n13, "JB6", n13)
    jb6_to_tool = [3, 4, 5, 6, 9, 10, 11, 12]
    y += _link("JB6", jb6_to_tool, "S6", n8, "X_TOOL", n8)
    tap_pre = [1, 2, 3, 4, 7]
    tap_post = [1, 2, 5, 6, 9]
    t5 = [1, 2, 3, 4, 5]
    for joint, jb in (("J1", "JB1"), ("J3", "JB3"), ("J4", "JB3")):
        y += _link(jb, tap_pre, f"T_{joint}", t5, f"D_{joint}", t5)
    y += _link("JB2", [16, 17, 3, 4, 7], "T_J2", t5, "D_J2", t5)   # J2는 24V_A가 아니라 주 버스
    for joint, jb in (("J5", "JB5"), ("J6", "JB6")):
        y += _link(jb, tap_post, f"T_{joint}", t5, f"D_{joint}", t5)
    for joint, jb in _BRAKE_JOINTS:
        brk_pins = [5, 6] if jb in ("JB1", "JB2", "JB3") else [7, 8]
        y += _link(jb, brk_pins, f"TB_{joint}", [1, 2], f"B_{joint}", [1, 2])
    for joint, jb in _BRAKE_JOINTS:
        y += _link(jb, [_BOND_PIN[jb]], f"TG_{joint}", [1], f"G_{joint}", [1])
    return "\n".join(y) + "\n"


def main() -> None:
    print("=== 팔 관절 ===")
    for m in arm_margins():
        print(f"{m.name:14s} {m.kind:5s} {m.range_deg[0]:+5.0f}~{m.range_deg[1]:+4.0f}  cable_len {m.cable_len:6.1f}  "
              f"설치 {m.installed:5.0f}  하한여유 {m.margin_lo:6.1f}  상한여유 {m.margin_hi:6.1f}  최소 {m.margin_min:6.1f}")
    print("=== 차체 피벗 ===")
    for m in chassis_margins():
        print(f"{m.name:14s} {m.range_deg[0]:+5.0f}~{m.range_deg[1]:+4.0f}  cable_len {m.cable_len:6.1f}  "
              f"설치 {m.installed:5.0f}  하한여유 {m.margin_lo:6.1f}  상한여유 {m.margin_hi:6.1f}  최소 {m.margin_min:6.1f}")
    print("휠 번들 OD", round(bundle_od(HUB_BUNDLE), 1), "휠 하네스", wheel_lengths())
    print("=== 팔 구간 ===")
    for name, length in arm_sections().items():
        print(f"{name}: {length:.0f}")
    print("합계", sum(arm_sections().values()), "cable_routing 합", routing_total_mm(), routing_report_total_mm())
    print("드라이버 분기 (필요 / 설치, 상한 %.0f):" % TAP_MAX_MM,
          ", ".join(f"{j} {tap_lengths().get(j, float('nan')):.0f} / {v:.0f}" for j, v in tap_installed_mm().items()))
    print("=== 드럼 굽힘 ===")
    for r in drum_bend_check():
        print(f"{r['joint']:12s} {r['cable']:44s} OD {r['od']}  {r['factor']:g}×d  R {r['radius']:.1f} / 필요 {r['needed']:.1f}  "
              f"{'통과' if r['ok'] else '미달'}  여유 {r['margin']:.1f}  필요 드럼 Ø{r['drum_d_needed']:.0f}")
    for route in define_routes():
        if route.kind == "wrap":
            d = drum_for(route.name)
            print(f"{route.name}: 드럼 Ø{2 * d.radius:.0f}, 폭 {d.width:.0f}, 한 층 폭 {drum_flat_width_mm(route.name):.1f}, "
                  f"풀림 {route.analyse()['slack_at_min']:.0f}")
    print("최소 여유", min_margin_mm(), " 두 층 감김 바깥 층 최소 여유", round(min_margin_outer_layer_mm(), 1))
    print("=== 퓨즈·허용 전류 (1.25배) ===")
    for r in fuse_checks():
        print(f"{r.name:24s} {r.rail:8s} {r.current_a:5.2f} A  {r.mm2:4g} mm²  1.25배 {1.25 * r.current_a:5.2f}  "
              f"퓨즈 {r.fuse_a:4g} (규칙 최소 {r.rule_fuse_a:g})  허용 {r.allowable_a:5.1f}  {'통과' if r.ok else '미달'}  {r.fuse_at}")
    t = trunk_bonding_check()
    print("=== 24V_A 6 mm² + 본딩선 1.5 mm² 트렁크 (2026-11-18 cable_routing 반영) ===")
    print("묶음 OD (이전 4 mm² → 현재):", ", ".join(f"{k} {a:.1f}→{b:.1f}" for k, (a, b) in t["od"].items()))
    print(f"상완 주름관 Ø20 70% {t['tube_limit']:.1f}: 전원관 {t['power_tube']:.2f}, 신호관(+본딩) {t['signal_tube']:.2f}")
    for r in t["bends"]:
        if "6 mm²" in r["cable"] or "본딩" in r["cable"]:
            print(f"  드럼 {r['joint']} {r['cable']}: R {r['radius']:.1f} / 필요 {r['needed']:.1f} {'통과' if r['ok'] else '미달'}")
    print("드럼 한 층 폭 / 드럼 폭:", ", ".join(f"{k} {a:.1f}/{b:.0f}" for k, (a, b) in t["drum_width"].items()),
          f" 두 층 바깥 층 최소 여유 {t['outer_layer_min']:.1f}")
    for r in t["ampacity"]:
        print(f"  {r['section']} {r['circuit']:16s} 보정 {r['grouping']:.2f} {r['current_a']:5.1f} A {r['mm2']:g} mm² "
              f"퓨즈 {r['fuse_a']:g} 허용 {r['allowable_a']:.1f} {'통과' if r['ok'] else '미달'}")
    print(f"본딩선 {t['bond_len_mm']:.0f} mm: GS→JB6 1.5 mm² {1000 * t['bond_r_ohm']:.1f} mΩ, 0.75 mm²면 "
          f"{1000 * t['bond_r_075_ohm']:.1f} mΩ (70 °C, 단자 8개, 위쪽 브레이드 5 mΩ), 최소 단면 "
          + ", ".join(f"{f:g} A 퓨즈 {v:.2f} mm²" for f, v in t["bond_min_mm2"].items()))
    ARM_YAML.write_text(render_arm_yaml(), encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
