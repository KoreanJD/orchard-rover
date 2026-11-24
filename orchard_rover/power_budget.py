"""전력 예산과 전원 계산 (WBS E1, E3, E4, E7).

주행 구동 유닛(C3), 배터리(E2), 드라이버(F4, F5)가 아직 미선정이다. 그 값은 모두 `잠정` 파라미터이며
`ASSUMPTIONS`에 출처·상태와 함께 등록한다. 선정 후 이 파일의 값만 바꾸면 판정이 다시 계산된다.

2026-11-06 결정 반영:
- 4A: 팔 드라이버(MKS, 12~24 V)는 절연 DC-DC의 전용 24 V 레일에서 받는다. 주 버스 부품은 60 V 이상.
- 5C: 배터리는 전용 Li-ion 10S6P 팩(1,080 Wh, BMS 내장)으로 바꾼다. M18 2S2P는 비교용으로만 남긴다.
- 휠 6개, 팔 J1~J6에 무여자(스프링) 브레이크. 해제 코일 전력을 보조 부하에 넣었다.
- 허브 모터(350 W) 대신 휠마다 구동 유닛: 200 W BLDC + 2단 유성 30:1 + 모터축 브레이크 0.6 N·m
  (docs/drive-unit-design.md). 컨트롤러는 VESC형(Flipsky 75100 후보) 그대로. 주행 전력은 모터 손실 모델로 계산한다.

2026-11-08 반영 (S11 한도 125 → 140 kg 사용자 결정, 경감 묶음 docs/mass-reduction.md, 모두 잠정):
- 질량에 비례하는 계산(회생, 초퍼, 내리막, 제동 에너지)은 MASS_LIMIT 140 kg으로 다시 셈. 초퍼 저항 2.2 → 2.0 Ω.
- 감속기 Neugart PLE060-032 (감속비 32, T2max 44 N·m → 모터 피크 전류 제한 1.375 N·m).
- 배터리 S1: 10S6P → 10S5P Molicel P50B (900 Wh, 6.17 kg). S14 2.25 h.
- 2026-11-09 사용자 결정: 이동 위주 1.48 h 미달로 10S6P P50B (1,080 Wh, 7.0 kg) 로 되돌림.
- 방열판 R9: 0.25 → 0.33 K/W, 차양 필수 (enclosure.make_sun_shade).

표 전체 보기:  .venv/Scripts/python.exe -m orchard_rover.power_budget
문서: docs/power-architecture.md
"""

from __future__ import annotations

import math
import re
import subprocess
import tomllib
from dataclasses import dataclass, replace
from pathlib import Path

CONFIRMED, PROVISIONAL = "확정", "잠정"
ASSUMPTIONS: list[dict] = []


def _a(name: str, value: float, unit: str, source: str, status: str) -> float:
    """가정값을 등록하고 값을 그대로 돌려준다 (Q5 가정값 관리)."""
    ASSUMPTIONS.append(dict(name=name, value=value, unit=unit, source=source, status=status))
    return value


Q = "design-targets-qa.md"

# ---------------------------------------------------------------------------
# 버스와 목표
# ---------------------------------------------------------------------------
V_NOMINAL = _a("공칭 전압", 36.0, "V", "전용 팩 10S × 3.6 V (결정 5C)", CONFIRMED)
V_LOW = _a("저전압", 30.0, "V", f"{Q} 4절, E2. 10S × 3.0 V BMS 차단과 같음", CONFIRMED)
V_FULL = _a("만충 전압 (목표 문서 값)", 40.0, "V", f"{Q} E4. 새 팩 만충은 V_FULL_PACK", CONFIRMED)
V_FULL_PACK = _a("만충 전압 (전용 팩 10S × 4.2 V)", 42.0, "V",
                 "결정 5C. 셀 4.20 V 충전 기준, 팩 미측정", PROVISIONAL)
S14_HOURS = _a("S14 작업 시간", 2.0, "h", f"{Q} S14", CONFIRMED)
S14_AVG_W = _a("S14 평균 전력", 400.0, "W", f"{Q} S14 (가정 평균)", CONFIRMED)
DROP_LIMIT_PCT = _a("전압 강하 한도", 3.0, "%", f"{Q} E3", CONFIRMED)
WIRE_MARGIN = _a("전선 허용 전류 배수", 1.25, "배", f"{Q} E3", CONFIRMED)
BUS_RATIO_LIMIT = _a("버스/부품 정격 한도", 0.80, "", f"{Q} E4", CONFIRMED)
RATING_F4_V = _a("드라이버 정격 입력 하한 (옛 F4)", 50.0, "V",
                 f"{Q} F4. 팔 드라이버가 24 V 레일로 옮겨 E4 판정에는 쓰지 않음, 비교용", CONFIRMED)
RATING_BUS_V = _a("주 버스 부품 정격 하한", 60.0, "V",
                  "결정 4A: 허브 컨트롤러, 버스 콘덴서, 주 버스 부품. 부품 미선정", CONFIRMED)
AMBIENT_C = _a("주변 온도 상한", 40.0, "°C", f"{Q} S17, E7", PROVISIONAL)

# ---------------------------------------------------------------------------
# E1 부하
# ---------------------------------------------------------------------------
# 주행 구동 유닛 (휠당 1개). 모터·감속기 값은 drive_unit.DriveUnitParams와 같게 둔다 (테스트가 대조).
DU = "drive_unit.DriveUnitParams, drive-unit-design.md 3절"
MOTOR_RATED_W = _a("주행 모터 정격 출력 (축, 대당)", 200.0, "W", f"{DU}. 60 각 BLDC, 품번 미선정", PROVISIONAL)
MOTOR_RATED_RPM = _a("주행 모터 정격 회전수", 3000.0, "rpm", DU, PROVISIONAL)
MOTOR_RATED_NM = _a("주행 모터 정격 토크", 0.64, "N·m", DU, PROVISIONAL)
MOTOR_PEAK_NM = _a("주행 모터 피크 토크", 1.91, "N·m", f"{DU}. 정격의 약 3배", PROVISIONAL)
GEAR_RATIO = _a("주행 감속비 (2단 유성)", 32.0, "", f"{DU}. Neugart PLE060-032 (2026-11-08 R7)", PROVISIONAL)
MOTOR_PEAK_LIMIT_NM = _a("주행 모터 피크 전류 제한 (토크 환산)", 44.0 / 32.0, "N·m",
                         "PLE060 T2max 44 N·m ÷ 32 (효율 1). VESC 상전류 제한 설정값, 회생 제동에도 적용", PROVISIONAL)
GEAR_EFF = _a("감속기 정방향 효율", 0.90, "", f"{DU}. 카탈로그 97 %보다 낮게 둠 (보수적)", PROVISIONAL)
MOTOR_CU_RATED_W = _a("주행 모터 동손 (정격 토크에서)", 22.0, "W",
                      "추정. 200 W급 정격 효율 약 0.87이 되게 잡음. 토크 제곱에 비례", PROVISIONAL)
MOTOR_SPEED_LOSS_W = _a("주행 모터 철손·마찰 (정격 회전수에서)", 8.0, "W", "추정. 회전수에 비례", PROVISIONAL)
WHEEL_R_M = _a("휠 반경", 0.125, "m", "drive-unit-design.md, 250 mm 휠", PROVISIONAL)
HUB_CTRL_EFF = _a("주행 컨트롤러 효율 (VESC형)", 0.95, "", "F5 미선정 (Flipsky 75100 후보), 추정", PROVISIONAL)


def drive_input_w(wheel_nm: float, wheel_rpm: float) -> float:
    """구동 유닛 1개가 버스에서 끌어가는 전력. 휠 토크·회전수 → 감속기 → 모터 손실 → 컨트롤러.

    동손은 토크 제곱, 철손·마찰은 회전수에 비례한다. 휠 토크가 음수(제동)면 0으로 본다 (회생 이득을 넣지 않음).
    """
    t_m = max(wheel_nm, 0.0) / (GEAR_RATIO * GEAR_EFF)
    rpm_m = wheel_rpm * GEAR_RATIO
    shaft = t_m * rpm_m * 2.0 * math.pi / 60.0
    loss = MOTOR_CU_RATED_W * (t_m / MOTOR_RATED_NM) ** 2 + MOTOR_SPEED_LOSS_W * rpm_m / MOTOR_RATED_RPM
    return (shaft + loss) / HUB_CTRL_EFF


def _motor_input_w(t_m: float, rpm_m: float) -> float:
    """모터축 기준 버스 전력 (정격점 계산용)."""
    return drive_input_w(t_m * GEAR_RATIO * GEAR_EFF, rpm_m / GEAR_RATIO)


# 휠당 정격 = 모터 정격점(0.64 N·m, 3,000 rpm)의 버스 입력. VESC 배터리 전류 제한을 이 값 / 30 V ≈ 8 A로 둔다(잠정).
# 그러면 모터 피크 토크(1.91 N·m)는 저속에서만, 이 전력 안에서 쓴다. E1 정격 합산과 E3 허브 분기가 이 값을 쓴다.
DRIVE_RATED_W = _motor_input_w(MOTOR_RATED_NM, MOTOR_RATED_RPM)
ASSUMPTIONS.append(dict(name="주행 구동 유닛 정격 (버스 쪽, 대당)", value=DRIVE_RATED_W, unit="W",
                        source="모터 200 W + 동손 22 + 철손 8, ÷ 컨트롤러 0.95. VESC 배터리 전류 제한 약 8 A 전제 (설정값)",
                        status=PROVISIONAL))
HUB_RATED_W = DRIVE_RATED_W   # 옛 이름 (허브 모터 350 W). 새 코드는 DRIVE_RATED_W를 쓴다

# 휠당 피크 요구점 (가장 무거운 휠, S11 한도 140 kg, 2026-11-08). drive_unit.requirements(drive_unit.limit_params())
# (이전 게이트 122.82 kg: 11.2 / 30.7 / 21.1 N·m)
DRIVE_PEAK_POINTS = {
    # 이름: (휠 토크 N·m, 휠 rpm)
    "S6 15° 등판 + 가속 0.5": (13.0, 76.4),
    "S7 턱 최대": (35.2, 15.3),
    "S9 제자리 선회": (23.3, 22.9),
}
ASSUMPTIONS.append(dict(name="휠당 피크 요구점", value=35.2, unit="N·m (S7 턱)",
                        source="drive_unit.requirements(limit_params()) 2026-11-08 출력 (140 kg). 질량이 바뀌면 다시 옮김",
                        status=PROVISIONAL))


def drive_peak_need_w() -> dict[str, float]:
    """휠당 피크 요구점의 버스 전력. 모두 DRIVE_RATED_W 이하여야 정격 합산이 상한이 된다."""
    return {k: drive_input_w(t, rpm) for k, (t, rpm) in DRIVE_PEAK_POINTS.items()}


TOOL_PEAK_W = _a("툴 피크", 360.0, "W", "cable_routing.TOOL 10 A × 36 V (예초기 기준, 가위 미정)", PROVISIONAL)
SBC_W = _a("SBC", 30.0, "W", "F2 미선정, 추정", PROVISIONAL)
MCU_W = _a("MCU·CAN", 5.0, "W", "F3 미선정, 추정", PROVISIONAL)
SENSOR_W = _a("카메라·IMU·통신", 15.0, "W", "추정", PROVISIONAL)
COIL_W = _a("주 접촉기 코일 (유지)", 6.0, "W", "절약 회로 포함 추정", PROVISIONAL)
DCDC_EFF = _a("보조 DC-DC 효율", 0.90, "", "추정", PROVISIONAL)

# 브레이크 해제 코일 (24 V, 보조 DC-DC에서 안전 회로를 거쳐 공급). 전원이 끊기면 체결된다.
# 절약 회로(유지 전압 낮춤)는 넣지 않았다. 넣으면 BRAKE_HOLD_FRACTION을 낮춘다.
WHEEL_BRAKE_W = _a("휠 브레이크 해제 코일 (대당, 모터축 0.6 N·m)", 10.0, "W",
                   "구동 유닛 모터 일체 브레이크. 카탈로그 기준점: Teknic MPC023 0.5 N·m 24 V 0.31 A = 7.4 W, "
                   "ATO 1.3 N·m 7.2 W (drive-unit-candidates.md 3절). 60 각 일체형 통상 8~12 W라 10 W로 보수적. C9 미선정",
                   PROVISIONAL)
WHEEL_BRAKES = 6
ARM_BRAKE_W = {
    "J1": _a("J1 브레이크 코일", 6.0, "W", "0.4~0.5 N·m 모터축 브레이크 추정, 미선정", PROVISIONAL),
    "J2": _a("J2 브레이크 코일", 6.0, "W", "0.4~0.5 N·m 모터축 브레이크 추정, 미선정", PROVISIONAL),
    "J3": _a("J3 브레이크 코일", 10.0, "W", "arm_check J3 brake_nm 2.0 체급, 기존 추정 10 W 유지", PROVISIONAL),
    "J4": _a("J4 브레이크 코일", 5.0, "W", "NEMA17 0.24 N·m 무여자 브레이크 추정", PROVISIONAL),
    "J5": _a("J5 브레이크 코일", 5.0, "W", "NEMA17 0.24 N·m 무여자 브레이크 추정", PROVISIONAL),
    "J6": _a("J6 브레이크 코일", 5.0, "W", "NEMA17 0.24 N·m 무여자 브레이크 추정", PROVISIONAL),
}
BRAKE_HOLD_FRACTION = _a("브레이크 유지 전력 / 해제 전력", 1.0, "",
                         "절약 회로 없음 가정 (보수적). 절약 회로면 약 0.25", PROVISIONAL)


def wheel_brake_w() -> float:
    """휠 브레이크 6개를 모두 풀었을 때의 코일 전력 (주행 중에만)."""
    return WHEEL_BRAKES * WHEEL_BRAKE_W * BRAKE_HOLD_FRACTION


def arm_brake_w() -> float:
    """팔 브레이크 6개 코일 합 (팔 드라이버가 켜져 있는 동안)."""
    return sum(ARM_BRAKE_W.values()) * BRAKE_HOLD_FRACTION


# 팔 전용 24 V 레일 (결정 4A). 관절별 피크: 모터 토크 × 모터 각속도 + 동손 + 드라이버 손실.
# 토크와 rpm은 arm_check.JOINT_DRIVES의 사양 속도 값이다. J2는 24 V에서 토크가 모자라 드라이버만 주 버스에
# 직결한다 (2026-11-06 사용자 결정, 60 V급 드라이버). 그래서 J2는 ARM_JOINTS가 아니라 J2_DIRECT로 따로 센다.
ARM_RAIL_V = _a("팔 레일 전압", 24.0, "V", "결정 4A, MKS 동작 12~24 V", CONFIRMED)
ARM_JOINTS = {
    # 관절: (모터 토크 N·m, 모터 rpm, 동손 W)
    "J1": (2.67, 337.5, 16.0),   # 2026-11-06 결정 3A: 3.0 N·m 모터 + 1:45, 45°/s 에서 24 V 곡선 2.67 N·m
    "J3": (3.0, 225.0, 16.0),
    "J4": (0.65, 337.5, 14.0),   # 2026-11-07: 17HS24-2104D-B025 0.65 N·m, 1:45 at 45°/s, 동손 2 × 2.1² × 1.6
    "J5": (0.65, 337.5, 14.0),
    "J6": (0.45, 200.0, 4.5),
}
ASSUMPTIONS.append(dict(name="팔 관절 토크·속도·동손 표", value=16.0, unit="W 동손 (J2)",
                        source="arm_check.JOINT_DRIVES 사양 속도, 동손은 정격 전류 I²R 추정", status=PROVISIONAL))
ARM_DRIVER_LOSS_W = _a("팔 드라이버 손실 (대당)", 2.0, "W", "추정", PROVISIONAL)
ARM_DCDC_REQ_W = _a("팔 DC-DC 요구 출력", 400.0, "W",
                    "J2 포함 6축 피크 363 W로 정한 표준 체급. J2를 주 버스로 뺀 뒤 J1 사이클로이드 반영 피크는 278 W라 여유",
                    PROVISIONAL)
# 2026-11-13 (W3-b): 선정품 Mean Well SD-500L-24 (EL-01)는 24 V 21 A (504 W)다. 전류 제한이 상한이므로 트렁크 전선·퓨즈와
# DC-DC 입력 분기, 정격 합산을 요구값 400 W가 아니라 이 정격으로 잡는다. 과부하 보호 동작점(정격의 105~125 % 정도로 알려짐)은
# 데이터시트 미대조라 넣지 않았다.
ARM_DCDC_RATED_W = _a("팔 DC-DC 정격 출력 (SD-500L-24)", 504.0, "W",
                      "Mean Well SD-500L-24 24 V 21 A, electrical-architecture 9절. 데이터시트 원문 미대조", PROVISIONAL)
ARM_DCDC_EFF = _a("팔 DC-DC 효율 (절연형)", 0.90, "", "추정", PROVISIONAL)
ARM_DCDC_RATED_A = ARM_DCDC_RATED_W / ARM_RAIL_V   # 21 A


J2_DIRECT = (1.2, 1125.0, 16.0)   # (전류 제한 토크 N·m, 모터 rpm, 동손 W), 주 버스 직결
ASSUMPTIONS.append(dict(name="J2 주 버스 직결 드라이버", value=36.0, unit="V 공칭",
                        source="2026-11-06 사용자 결정. 24 V에서 J2 D8 0.72라 J2만 60 V급 드라이버로 버스에 연결",
                        status=CONFIRMED))


def _joint_peak_w(t: float, rpm: float, cu: float) -> float:
    return t * rpm * 2.0 * math.pi / 60.0 + cu + ARM_DRIVER_LOSS_W


def arm_peak_out_w() -> float:
    """J1, J3~J6 이 사양 속도에서 동시에 최대 토크를 낼 때 24 V 레일 전력. 실제보다 크다 (보수적)."""
    return sum(_joint_peak_w(*v) for v in ARM_JOINTS.values())


def j2_peak_w() -> float:
    """J2 드라이버가 주 버스에서 끌어가는 피크 (전류 제한 1.2 N·m × 1,125 rpm + 동손 + 드라이버 손실)."""
    return _joint_peak_w(*J2_DIRECT)


# 주 버스 쪽 팔 피크는 DC-DC 정격 출력 ÷ 효율이다. DC-DC 전류 제한이 상한이므로 전선·퓨즈도 이 값으로 잡는다.
ARM_PEAK_W = ARM_DCDC_RATED_W / ARM_DCDC_EFF
ASSUMPTIONS.append(dict(name="팔 피크 (주 버스 쪽)", value=ARM_PEAK_W, unit="W",
                        source="팔 DC-DC 정격 504 W(SD-500L-24) ÷ 0.90 (2026-11-13). 이전 400 W ÷ 0.90 = 444 W",
                        status=PROVISIONAL))
CRR_DRY = _a("구름 저항 (μ 0.6)", 0.08, "", f"{Q} 5절", CONFIRMED)
CRR_SOFT = _a("구름 저항 (μ 0.4)", 0.10, "", f"{Q} 5절", CONFIRMED)
ACCEL = _a("주행 가속도", 0.5, "m/s²", "추정", PROVISIONAL)
SPEED_MAX = _a("최고 속도", 1.0, "m/s", f"{Q} S5", PROVISIONAL)
SPEED_WORK = _a("작업 속도", 0.5, "m/s", f"{Q} S5", PROVISIONAL)
MASS_2WD_4WD = _a("2WD, 4WD 질량", 78.0, "kg", f"{Q} 1절, 가정값", PROVISIONAL)
GATES_TOML = Path(__file__).resolve().parents[1] / ".claude" / "skills" / "orchard-calc-gate" / "assets" / "gates.toml"
TOOL_MASS_KG = _a("툴 질량", 3.0, "kg", "rocker_bogie_params.tool_mass_kg 기본값", PROVISIONAL)
MASS_6WD_FALLBACK = 122.82   # gates.toml을 읽지 못할 때 (2026-11-06 값: 85.7 + 34.12 + 3)


def gate_case_mass_kg(case: str = "6wd-real-arm") -> float:
    """gates.toml 케이스의 완성 질량 (구동체 + 팔 + 툴). 서스펜션 쪽이 질량을 바꾸면 여기도 따라간다."""
    try:
        c = tomllib.loads(GATES_TOML.read_text(encoding="utf-8"))["cases"][case]
        return float(c["robot_mass_kg"]) + float(c["arm_mass_kg"]) + TOOL_MASS_KG
    except (OSError, KeyError, ValueError, tomllib.TOMLDecodeError):
        return MASS_6WD_FALLBACK


MASS_6WD = _a("6WD 질량", gate_case_mass_kg(), "kg",
              "게이트 6wd-real-arm (gates.toml)의 구동체 + 팔 + 툴 3. 구동 유닛 4.92 kg/휠은 옛 가정 5.0과 거의 같아 "
              "따로 빼지 않음 (6휠 −0.48 kg, 구동체 값 갱신 때 반영)", PROVISIONAL)
MASS_LIMIT = _a("완성 질량 상한", 140.0, "kg", f"{Q} S11, 2026-11-08 사용자 결정 (125 → 140)", PROVISIONAL)

DRIVEN_WHEELS = {"2WD": 2, "4WD": 4, "6WD": 6}
MASS_BY_CONFIG = {"2WD": MASS_2WD_4WD, "4WD": MASS_2WD_4WD, "6WD": MASS_6WD}


def aux_fixed_w() -> float:
    """늘 켜져 있는 보조 부하 (DC-DC 2차측): 제어, 센서, 접촉기 코일, 팔 브레이크."""
    return SBC_W + MCU_W + SENSOR_W + COIL_W + arm_brake_w()


def aux_load_w() -> float:
    """보조 부하 피크 (DC-DC 2차측). 휠 브레이크를 모두 푼 상태. 옛 문서의 2,856 W에는 보조 부하가 없다."""
    return aux_fixed_w() + wheel_brake_w()


def aux_bus_w() -> float:
    """보조 부하가 버스에서 끌어가는 전력 (DC-DC 손실 포함)."""
    return aux_load_w() / DCDC_EFF


def rated_peak_w(config: str = "6WD", include_aux: bool = False) -> float:
    """정격 합산 피크. 모든 모터가 동시에 정격을 쓰는 상한. 팔은 DC-DC 입력 상한으로 넣는다."""
    peak = DRIVEN_WHEELS[config] * DRIVE_RATED_W + ARM_PEAK_W + j2_peak_w() + TOOL_PEAK_W
    return peak + aux_bus_w() if include_aux else peak


def peak_current_a(config: str = "6WD", voltage: float = V_LOW, include_aux: bool = False) -> float:
    """정전력 부하로 본 버스 전류. 전용 팩은 1개라 팩 전류와 같다."""
    return rated_peak_w(config, include_aux) / voltage


def drive_power_w(mass_kg: float, speed: float, grade_deg: float = 0.0, crr: float = CRR_DRY,
                  accel: float = 0.0, efficiency: float | None = None, wheels: int = 6) -> float:
    """주행에 실제로 필요한 배터리 측 전력.

    efficiency=None이면 구동 유닛 손실 모델(drive_input_w)로 계산한다. 구동력은 wheels개가 똑같이 나눈다고 본다.
    efficiency를 주면 힘 × 속도 ÷ 효율 (손계산 대조용).
    """
    th = math.radians(grade_deg)
    force = mass_kg * (9.81 * (math.sin(th) + crr * math.cos(th)) + accel)
    if efficiency is not None:
        return force * speed / efficiency
    wheel_rpm = speed / WHEEL_R_M * 60.0 / (2.0 * math.pi)
    return wheels * drive_input_w(force / wheels * WHEEL_R_M, wheel_rpm)


def drive_eff(mass_kg: float | None = None, speed: float = SPEED_MAX, grade_deg: float = 15.0,
              crr: float = CRR_DRY) -> float:
    """손실 모델의 실효 주행 효율 (지면 출력 / 버스 입력). 보고용."""
    m = MASS_6WD if mass_kg is None else mass_kg
    return drive_power_w(m, speed, grade_deg, crr, efficiency=1.0) / drive_power_w(m, speed, grade_deg, crr)


def physical_peak_w(config: str = "6WD") -> float:
    """15° 등판 + 1 m/s + 가속의 실제 주행 부하에 팔, 툴, 보조를 더한 값 (정격 상한과 비교용).

    S9가 팔 전개 중 주행을 금지하므로 주행과 팔 피크가 겹치는 것도 보수적이다.
    """
    drive = drive_power_w(MASS_BY_CONFIG[config], SPEED_MAX, 15.0, CRR_DRY, ACCEL, wheels=DRIVEN_WHEELS[config])
    return drive + arm_peak_out_w() / ARM_DCDC_EFF + j2_peak_w() + TOOL_PEAK_W + aux_bus_w()


# 작업 모드별 시간 비율 (전부 잠정, J5·J6 측정으로 교체)
ARM_WORK_W = _a("팔 작업 중 평균 (24 V 레일)", 150.0, "W", "추정, 스테퍼 유지 전류 포함", PROVISIONAL)
ARM_HOLD_W = _a("팔 운반 자세 평균 (24 V 레일)", 60.0, "W", "추정, 전류 절감 상태", PROVISIONAL)
TOOL_DUTY = _a("툴 작동 비율 (팔 작업 중)", 0.10, "", "추정, 가위 간헐 작동", PROVISIONAL)
DUTY_SCENARIOS = {
    # 이름: (주행 비율, 팔 작업 비율, 정지 비율, 주행 속도, 평균 경사°)
    "전정 작업": (0.30, 0.50, 0.20, SPEED_WORK, 3.0),
    "이동 위주": (0.70, 0.30, 0.00, SPEED_MAX, 10.0),
}


def average_power_w(config: str = "6WD", scenario: str = "전정 작업") -> float:
    """시간 비율로 쌓은 평균 전력. S14의 400 W 가정이 어느 정도인지 보는 용도이며 측정값이 아니다.

    휠 브레이크는 주행 중에만 푼다 (팔 작업과 정지 중에는 체결, S9). 팔 브레이크는 늘 푼다고 본다.
    팔 부하는 24 V 레일 값이라 팔 DC-DC 효율로 나눈다.
    """
    drive_frac, arm_frac, idle_frac, speed, grade = DUTY_SCENARIOS[scenario]
    drive = drive_power_w(MASS_BY_CONFIG[config], speed, grade, CRR_SOFT, wheels=DRIVEN_WHEELS[config])
    hold, work = ARM_HOLD_W / ARM_DCDC_EFF, ARM_WORK_W / ARM_DCDC_EFF
    return (aux_fixed_w() / DCDC_EFF
            + drive_frac * (drive + hold + wheel_brake_w() / DCDC_EFF)
            + arm_frac * (work + TOOL_DUTY * TOOL_PEAK_W)
            + idle_frac * hold)


# ---------------------------------------------------------------------------
# E1 배터리와 S14
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class BatteryConfig:
    """E2 후보 구성. pack_ah·pack_v는 직렬·병렬 단위 하나(공구 팩 또는 셀)의 값이다.

    v_full, v_min은 팩 전체 전압. mass_kg, r_int_ohm은 BMS·외함 포함 팩 전체 추정값 (None = 미정).
    """
    name: str
    pack_ah: float
    pack_v: float = 18.0
    series: int = 2
    parallel: int = 2
    chemistry: str = "Li-ion"
    v_full: float = 42.0
    v_min: float = 30.0
    mass_kg: float | None = None
    r_int_ohm: float | None = None
    price_krw: tuple[float, float] | None = None   # 가격대 (하한, 상한), 견적 전 어림

    @property
    def energy_wh(self) -> float:
        return self.pack_ah * self.pack_v * self.series * self.parallel

    @property
    def capacity_ah(self) -> float:
        return self.pack_ah * self.parallel

    @property
    def wh_per_kg(self) -> float:
        return self.energy_wh / self.mass_kg if self.mass_kg else math.nan


BATTERIES = {
    # 옛 계획 (결정 5C로 폐기, 비교용). M18은 5S 공구 팩, 만충 21 V × 2
    "m18_5ah_2s2p": BatteryConfig("M18 5 Ah 2S2P (옛 기록)", 5.0),
    "m18_12ah_2s2p": BatteryConfig("M18 12 Ah 2S2P (옛 후보)", 12.0),
    # 결정 5C 선정안 (2026-11-06 ~ 11-08): 21700 고방전 5.0 Ah 셀(연속 25 A급) 10S6P, BMS(CAN, 100 A급 차단) 내장, IP65 외함
    "liion_10s6p": BatteryConfig("전용 Li-ion 10S6P 21700 5 Ah (이전 선정)", 5.0, pack_v=3.6, series=10, parallel=6,
                                 chemistry="Li-ion NMC/NCA", v_full=42.0, v_min=30.0, mass_kg=7.0,
                                 r_int_ohm=0.035, price_krw=(800_000, 1_500_000)),
    # 2026-11-08 경감 S1 (잠정): Molicel INR-21700-P50B (5.0 Ah, 연속 60 A, 최대 71 g, TDS) 10S5P 900 Wh.
    # 질량 = 셀 50 × 71 g = 3.55 kg + BMS·니켈·외함 (6P 의 2.9 kg 에서 셀 1 열 몫을 뺌) ≈ 6.17 kg (mass_whatif S1 과 같음)
    # 내부 저항 = 셀 DCIR 약 15 mΩ × 10/5 + 연결·BMS 약 12 mΩ ≈ 42 mΩ (추정)
    "liion_10s5p_p50b": BatteryConfig("전용 Li-ion 10S5P Molicel P50B (2026-11-08 S1, 비교)", 5.0, pack_v=3.6, series=10, parallel=5,
                                      chemistry="Li-ion NCA (P50B)", v_full=42.0, v_min=30.0, mass_kg=6.17,
                                      r_int_ohm=0.042, price_krw=(740_000, 1_440_000)),
    # 2026-11-09 사용자 결정: 이동 위주 1.48 h 미달을 메우려 10S6P 로 되돌림 (셀은 P50B 유지, 60 개 1,080 Wh).
    # 질량 = 5P 6.17 + 셀 10 × 71 g + 니켈·외함 약 0.12 = 7.0 kg (mass-reduction S1 −0.83 을 되돌림)
    # 내부 저항 = 셀 DCIR 약 15 mΩ × 10/6 + 연결·BMS 약 12 mΩ ≈ 37 mΩ (추정)
    "liion_10s6p_p50b": BatteryConfig("전용 Li-ion 10S6P Molicel P50B (선정)", 5.0, pack_v=3.6, series=10, parallel=6,
                                      chemistry="Li-ion NCA (P50B)", v_full=42.0, v_min=30.0, mass_kg=6.3,
                                      r_int_ohm=0.037, price_krw=(800_000, 1_540_000)),
    # 비교안: LFP 12S 26 Ah (각형 셀 또는 원통 병렬). 만충 12 × 3.65 = 43.8 V
    "lfp_12s_26ah": BatteryConfig("전용 LFP 12S 26 Ah (비교)", 26.0, pack_v=3.2, series=12, parallel=1,
                                  chemistry="LFP", v_full=43.8, v_min=30.0, mass_kg=10.5,
                                  r_int_ohm=0.030, price_krw=(700_000, 1_300_000)),
}
SELECTED_BATTERY = "liion_10s6p_p50b"  # 결정 5C 10S6P → 11-08 S1 5P → 2026-11-09 사용자 결정으로 6P (P50B)
CELL_CONT_A = _a("선정 셀 연속 방전 전류", 60.0, "A", "Molicel P50B TDS (fsaeonline.com, 판매처 게시본)", PROVISIONAL)
ASSUMPTIONS += [
    dict(name="선정 배터리 에너지", value=BATTERIES[SELECTED_BATTERY].energy_wh, unit="Wh",
         source="결정 5C + 2026-11-09 사용자 결정, 10S6P × 5 Ah × 3.6 V, Molicel P50B", status=PROVISIONAL),
    dict(name="선정 배터리 질량", value=BATTERIES[SELECTED_BATTERY].mass_kg, unit="kg",
         source="2026-11-14 항목 합 (이전 어림 7.0): 셀 60 × 71 g 4.26 + 니켈 0.20 + 셀 홀더 0.30 + BMS 0.25 + 내부 버스바·선 0.20 "
                "+ 절연·완충 0.15 + 외함 몸통 Al 2 t 0.86 (CAD 290×190×108) + 개스킷·벤트 0.05 = 6.27 → 6.3. "
                "뚜껑 (battery_cover)·팩 커넥터는 enclosure 에서 따로 센다", status=PROVISIONAL),
    dict(name="선정 배터리 가격대", value=800_000, unit="~1,540,000 원",
         source="셀 + BMS + 조립·외함 맞춤 팩 어림, 견적 전. 5P 대비 셀 10개 (약 6~12만 원) 추가", status=PROVISIONAL),
    dict(name="LFP 비교안 질량", value=10.5, unit="kg", source="1 kWh급 LFP 팩 통상 95~110 Wh/kg 추정", status=PROVISIONAL),
]


def s14_required_wh() -> float:
    return S14_AVG_W * S14_HOURS


def runtime_h(battery: str | BatteryConfig | None = None, avg_w: float = S14_AVG_W,
              usable_fraction: float = 1.0) -> float:
    """작업 시간. usable_fraction 1.0이 문서의 정의(공칭 Wh ÷ 평균 W)이고, 실사용 여유는 낮춰서 본다."""
    if battery is None:
        battery = SELECTED_BATTERY
    cfg = BATTERIES[battery] if isinstance(battery, str) else battery
    return cfg.energy_wh * usable_fraction / avg_w


def scenario_runtime_h(scenario: str = "이동 위주", config: str = "6WD", usable_fraction: float = 1.0) -> float:
    """시간 비율 평균(average_power_w)으로 본 작업 시간. S14 판정(400 W)이 아니라 위험 확인용."""
    return runtime_h(avg_w=average_power_w(config, scenario), usable_fraction=usable_fraction)


# ---------------------------------------------------------------------------
# E3 전선·퓨즈·전압 강하
# ---------------------------------------------------------------------------
COPPER_RHO_20 = _a("구리 비저항 20 °C", 0.0172, "Ω·mm²/m", "표준값", CONFIRMED)
COPPER_ALPHA = 0.00393
WIRE_TEMP_C = _a("전선 최악 온도", 70.0, "°C", "PVC 허용 온도", PROVISIONAL)
# IEC 60364-5-52 표 B.52.4 방법 E, PVC 2도체, 30 °C 기준. 원문 미대조 값이라 잠정.
AMPACITY_A = {1.5: 22, 2.5: 30, 4: 40, 6: 51, 10: 70, 16: 94, 25: 119, 35: 148, 50: 180, 70: 232, 95: 282}
ASSUMPTIONS.append(dict(name="전선 허용 전류표", value=30.0, unit="A @ 2.5 mm²",
                        source="IEC 60364-5-52 B.52.4 방법 E, 원문 미대조. 고유연 케이블은 제조사 값으로 교체",
                        status=PROVISIONAL))
TEMP_FACTOR = _a("온도 보정 (PVC, 40 °C)", 0.87, "", "IEC 60364-5-52 B.52.14, 원문 미대조", PROVISIONAL)
BUNDLE_FACTOR = _a("묶음 보정 (2회로)", 0.80, "", "IEC 60364-5-52 B.52.17, 원문 미대조", PROVISIONAL)
FUSES_A = (2, 3, 5, 7.5, 10, 15, 20, 25, 30, 40, 50, 60, 70, 80, 100, 125, 150, 175, 200, 250, 300)
PACK_CONTACT_MOHM = _a("팩 출력 접촉 저항 (175 A급 커넥터 + 링 단자 왕복)", 1.5, "mΩ",
                       "추정, 팩 커넥터 선정 후 측정. BMS FET은 팩 내부 저항에 포함", PROVISIONAL)
MAIN_CONTACT_MOHM = _a("주 경로 접촉 저항 (퓨즈, 접촉기, 션트, 단자)", 1.1, "mΩ", "추정", PROVISIONAL)
BRANCH_CONTACT_MOHM = _a("분기 접촉 저항 (퓨즈 + 커넥터 왕복)", 3.0, "mΩ", "추정", PROVISIONAL)
LEN_MAIN = _a("팩→제어함 편도", 0.5, "m", "배치 미정 (F11), 추정", PROVISIONAL)
LEN_HUB = _a("제어함→휠 편도", 1.5, "m", "휠 X ±450, 트랙 + 여유, 추정", PROVISIONAL)
LEN_ARM = _a("팔 DC-DC→팔 끝 편도", 2.95, "m", "cable_routing 트렁크 총장 2,913 mm (드럼 확대·JB 재배치 2026-11-07)", PROVISIONAL)
LEN_TOOL = _a("제어함→툴 편도", 3.10, "m", "트렁크 + 피그테일, 드럼 확대·JB 재배치 반영 (2026-11-07)", PROVISIONAL)
LEN_DCDC = _a("버스→DC-DC 편도", 0.3, "m", "제어함 안, 추정", PROVISIONAL)
ARM_CODE_MM2 = 2.5  # cable_routing.TRUNK, TOOL의 현재 값
MAIN_MM2 = 50.0     # 팩 출력선·주 버스. 구동 유닛 전환 후 규칙상 35 mm²도 되지만, 팩 커넥터 175 A급과 질량·피크 변동 여유로 유지
# 팔 24V_A 트렁크 S1~S3. DC-DC 21 A → 1.25배 26.3 A → 퓨즈 30 A. 4 mm²는 허용 27.8 A < 30 A라 퓨즈 협조 미달,
# 6 mm²는 35.5 A (2026-11-13, W3-b). JB3부터 J5·J6 몫은 0.75 mm² 그대로 (harness_margin.fuse_checks)
ARM_TRUNK_MM2 = 6.0
TOOL_MM2 = 4.0      # 툴 36 V. F10 결정 (harness_margin 툴 S1~S5도 4 mm²). 2.5 mm²는 강하 여유가 거의 없다
HUB_MM2 = 2.5       # 주행 컨트롤러 입력. 구동 유닛 8.1 A면 1.5 mm²도 규칙은 맞지만, 상선·커넥터 공용과 허브 시절 배선을 유지


def wire_ohm_per_m(mm2: float, temp_c: float = WIRE_TEMP_C) -> float:
    return COPPER_RHO_20 * (1.0 + COPPER_ALPHA * (temp_c - 20.0)) / mm2


def allowable_a(mm2: float, grouping: float = 1.0) -> float:
    return AMPACITY_A[mm2] * TEMP_FACTOR * grouping


def select_fuse(current_a: float) -> float:
    """연속 전류의 1.25배 이상인 가장 작은 표준 퓨즈."""
    return next(f for f in FUSES_A if f >= WIRE_MARGIN * current_a)


@dataclass(frozen=True)
class Branch:
    name: str
    current_a: float
    one_way_m: float
    grouping: float = BUNDLE_FACTOR
    contact_mohm: float = BRANCH_CONTACT_MOHM
    mm2: float | None = None   # None이면 자동 선정
    upstream: tuple[str, ...] = ("pack", "main")
    v_ref: float = V_LOW       # 강하 % 기준 전압. 팔 24 V 레일은 ARM_RAIL_V


@dataclass(frozen=True)
class BranchResult:
    branch: Branch
    mm2: float
    fuse_a: float
    allowable_a: float
    drop_v: float
    path_drop_pct: float

    @property
    def wire_ok(self) -> bool:
        return (self.allowable_a >= WIRE_MARGIN * self.branch.current_a
                and self.allowable_a >= self.fuse_a)

    @property
    def drop_ok(self) -> bool:
        return self.path_drop_pct <= DROP_LIMIT_PCT


def _drop_v(b: Branch, mm2: float) -> float:
    return b.current_a * (wire_ohm_per_m(mm2) * 2.0 * b.one_way_m + b.contact_mohm * 1e-3)


def size_branch(b: Branch, upstream_drop_v: float = 0.0) -> BranchResult:
    """허용 전류, 퓨즈 협조, 경로 전압 강하를 모두 만족하는 가장 작은 전선. mm2를 지정하면 그 값으로 판정."""
    fuse = select_fuse(b.current_a)
    sizes = [b.mm2] if b.mm2 is not None else sorted(AMPACITY_A)
    result = None
    for mm2 in sizes:
        drop = _drop_v(b, mm2)
        result = BranchResult(b, mm2, fuse, allowable_a(mm2, b.grouping), drop,
                              100.0 * (upstream_drop_v + drop) / b.v_ref)
        if result.wire_ok and result.drop_ok:
            return result
    return result


def distribution(config: str = "6WD", arm_mm2: float | None = None) -> dict[str, BranchResult]:
    """분기별 선정. 주 버스 전류는 저전압 30 V, 정격 합산 피크 + 보조. arm_mm2로 팔·툴 전선을 고정해 볼 수 있다.

    팔 트렁크는 팔 DC-DC 2차측(24 V 레일)이다. 전류는 DC-DC 정격 출력 전류, 강하는 24 V 대비이고
    DC-DC가 출력을 조정하므로 주 버스 강하는 더하지 않는다.
    """
    pack = size_branch(Branch("팩 출력선", peak_current_a(config, include_aux=True), LEN_MAIN, grouping=1.0,
                              contact_mohm=PACK_CONTACT_MOHM, mm2=MAIN_MM2, upstream=()))
    main = size_branch(Branch("주 버스", peak_current_a(config, include_aux=True), LEN_MAIN, grouping=1.0,
                              contact_mohm=MAIN_CONTACT_MOHM, mm2=MAIN_MM2, upstream=("pack",)))
    up = pack.drop_v + main.drop_v
    # 팩 출력선과 주 버스도 그 자리까지의 경로 강하로 보고한다
    main = replace(main, path_drop_pct=100.0 * up / V_LOW)
    results = {"pack": pack, "main": main}
    for key, branch in (
        ("hub", Branch("주행 컨트롤러 (휠당)", DRIVE_RATED_W / V_LOW, LEN_HUB, mm2=HUB_MM2)),
        ("arm_dcdc", Branch("팔 DC-DC 입력", ARM_PEAK_W / V_LOW, LEN_DCDC)),
        ("j2", Branch("J2 드라이버 (주 버스 직결)", j2_peak_w() / V_LOW, LEN_ARM)),
        ("tool", Branch("툴 36 V", TOOL_PEAK_W / V_LOW, LEN_TOOL, mm2=arm_mm2 if arm_mm2 is not None else TOOL_MM2)),
        ("dcdc", Branch("보조 DC-DC 입력", aux_bus_w() / V_LOW, LEN_DCDC)),
    ):
        results[key] = size_branch(branch, up)
    results["arm"] = size_branch(Branch("팔 트렁크 24 V", ARM_DCDC_RATED_A, LEN_ARM,
                                        mm2=arm_mm2 if arm_mm2 is not None else ARM_TRUNK_MM2,
                                        upstream=("arm_dcdc",), v_ref=ARM_RAIL_V))
    # 프리차지는 접촉기 우회 경로, 초퍼는 회생 때만 흐른다. 부하 전압 강하 판정 대상이 아니므로 위쪽 강하를 넣지 않는다.
    results["precharge"] = size_branch(Branch("프리차지 경로", precharge()["peak_a"], LEN_DCDC))
    # 2026-11-23: 4 → 6 mm² 지정. 4 mm² 는 DTP 사이즈 12 접점 (12~14 AWG, 25 A) 에 들어가지 않고 30 A 퓨즈보다 커넥터가
    # 약하다. 24V_A 와 같은 DTHD 사이즈 8 단극 (8~10 AWG, 60 A, TE 확정) 에 맞춰 6 mm² 로 (harness-list H-C8)
    results["chopper"] = size_branch(Branch("초퍼 저항", CHOPPER_ON_V / CHOPPER_R, LEN_MAIN, grouping=1.0, mm2=6.0))
    return results


def arm_trunk_compare(sizes=(4.0, 6.0), current_a: float | None = None) -> dict[float, dict[str, float]]:
    """팔 24V_A 트렁크를 전선 굵기별로 판정한다 (W3-b, 21 A 재계산용). current_a 기본은 DC-DC 정격 전류."""
    i = ARM_DCDC_RATED_A if current_a is None else current_a
    out = {}
    for mm2 in sizes:
        r = size_branch(Branch("팔 트렁크 24 V", i, LEN_ARM, mm2=mm2, upstream=("arm_dcdc",), v_ref=ARM_RAIL_V))
        out[mm2] = {"current_a": i, "fuse_a": r.fuse_a, "allowable_a": r.allowable_a, "wire_ok": r.wire_ok,
                    "drop_v": r.drop_v, "drop_pct": r.path_drop_pct, "drop_ok": r.drop_ok}
    return out


def e3_max_drop_pct(config: str = "6WD", arm_mm2: float | None = None) -> float:
    """가장 먼 경로의 전압 강하 %. E3-drop 게이트. 팩 내부 저항은 전선 강하가 아니므로 빼고 본다."""
    return max(r.path_drop_pct for r in distribution(config, arm_mm2).values())


# 프리차지
C_BUS_MAX = _a("버스 용량 상한 (프리차지)", 10e-3, "F", "F4, F5 미선정, 추정", PROVISIONAL)
R_PRECHARGE = _a("프리차지 저항", 22.0, "Ω", "이 계산으로 정한 값", PROVISIONAL)
R_PACK = _a("팩 내부 저항 (선정 팩, BMS FET 포함)", BATTERIES[SELECTED_BATTERY].r_int_ohm, "Ω",
            "10S6P: 셀 DCIR 약 15 mΩ × 10/6 + 연결·BMS 약 12 mΩ 추정, E2에서 측정", PROVISIONAL)


def precharge(v_pack: float = V_FULL_PACK, c_bus: float = C_BUS_MAX, r: float = R_PRECHARGE,
              close_ratio: float = 0.95) -> dict[str, float]:
    """프리차지 계산. 접촉기는 버스가 팩의 close_ratio에 도달한 뒤 닫는다."""
    tau = r * c_bus
    return {
        "peak_a": v_pack / r,
        "peak_w": v_pack ** 2 / r,
        "tau_s": tau,
        "t_close_s": -tau * math.log(1.0 - close_ratio),
        "energy_j": 0.5 * c_bus * v_pack ** 2,
        "no_precharge_a": v_pack / (R_PACK + 3e-3),
        "contactor_close_a": v_pack * (1.0 - close_ratio) / (R_PACK + 3e-3),
    }


# ---------------------------------------------------------------------------
# E4 회생 과전압
# ---------------------------------------------------------------------------
GRADE_DEG = _a("내리막 각도", 15.0, "°", f"{Q} S12", CONFIRMED)
MU_MAX = _a("제동 최대 마찰", 0.6, "", f"{Q} S6 (제동 전력의 최악값)", CONFIRMED)
REGEN_EFF = _a("회생 효율 (지면→버스)", 0.85, "",
               "높게 잡을수록 보수적. 구동 유닛은 감속기 역구동 0.85 × 모터 약 0.87 × 컨트롤러 0.95 ≈ 0.70이라 "
               "0.85는 여전히 위쪽 값", PROVISIONAL)
ARM_REGEN_W = _a("팔 하강 회생", 60.0, "W",
                 "18 kg × 9.81 × 0.5 m/s × 0.7. 결정 4A로 팔 회생은 24 V 레일에 머물지만(절연 DC-DC는 역송 불가) "
                 "주 버스 계산에도 보수적으로 남김", PROVISIONAL)
C_BUS_MIN = _a("버스 용량 하한 (과전압)", 3e-3, "F", "F4, F5 미선정, 추정", PROVISIONAL)
CHOPPER_ON_V = _a("초퍼 켜짐", 44.0, "V", "42 V 만충 + 팩 충전 강하 + 여유. 이 계산으로 정한 값", PROVISIONAL)
CHOPPER_OFF_V = _a("초퍼 꺼짐", 43.0, "V", "이 계산으로 정한 값", PROVISIONAL)
CHOPPER_R = _a("초퍼 저항", 2.0, "Ω",
               "44 V에서 968 W, 피크 회생(140 kg) 737 W의 1.3배 이상. 2026-11-08 한도 140 kg으로 2.2 → 2.0 (2.2면 1.19)",
               PROVISIONAL)
CHOPPER_MARGIN = _a("초퍼 저항 / 피크 회생 최소 배수", 1.3, "배", "이 계산으로 정한 설계 여유 (낮추지 않음)", PROVISIONAL)
CHOPPER_DELAY_S = _a("초퍼 감지 지연", 10e-6, "s", "RC 필터 + 비교기, 추정", PROVISIONAL)
T_DISCONNECT_S = 0.05  # BMS 차단 시각 (시뮬레이션 시나리오)
T_BRAKE_S = 0.10       # 제동 시작 시각
SIM_FILE = Path(__file__).resolve().parents[1] / "sim" / "regen_overvoltage.cir"
WSL_DISTRO = "Ubuntu-24.04"


@dataclass(frozen=True)
class RegenCase:
    """회생 최악 조건. 질량은 S11 상한으로 잡는다."""
    mass_kg: float = MASS_LIMIT
    speed: float = SPEED_MAX
    grade_deg: float = GRADE_DEG
    mu: float = MU_MAX
    crr: float = CRR_DRY
    eta: float = REGEN_EFF
    arm_w: float = ARM_REGEN_W

    @property
    def steady_w(self) -> float:
        """정속 내리막에서 버스로 들어오는 전력."""
        th = math.radians(self.grade_deg)
        f = self.mass_kg * 9.81 * (math.sin(th) - self.crr * math.cos(th))
        return max(f, 0.0) * self.speed * self.eta + self.arm_w

    @property
    def peak_w(self) -> float:
        """접지 한계까지 제동하는 순간의 버스 전력. 모터 정격이 아니라 마찰이 상한이다."""
        f = self.mu * self.mass_kg * 9.81 * math.cos(math.radians(self.grade_deg))
        return f * self.speed * self.eta + self.arm_w

    @property
    def stop_s(self) -> float:
        th = math.radians(self.grade_deg)
        decel = 9.81 * (self.mu * math.cos(th) - math.sin(th))
        return self.speed / decel


GEAR_BACK_EFF = _a("감속기 역구동 효율", 0.85, "", "drive_unit.DriveUnitParams.eff_back", PROVISIONAL)


def regen_motor_torque_ratio(case: RegenCase = RegenCase(), wheels: int = 6) -> float:
    """마찰 한계 제동에 필요한 모터 토크 / 전류 제한 모터 피크 (휠 고르게 분담). 1 미만이면 '마찰이 상한' 가정이 맞다.

    감속기를 거꾸로 지나므로 모터 토크 = 휠 토크 × 역구동 효율 ÷ 감속비. 피크는 감속기 보호 전류 제한
    (MOTOR_PEAK_LIMIT_NM) 뒤의 값이다.
    """
    f_wheel = case.mu * case.mass_kg * 9.81 * math.cos(math.radians(case.grade_deg)) / wheels
    return f_wheel * WHEEL_R_M * GEAR_BACK_EFF / GEAR_RATIO / min(MOTOR_PEAK_NM, MOTOR_PEAK_LIMIT_NM)


def overvolt_analytic(chopper: bool = True, v0: float = V_FULL_PACK, case: RegenCase = RegenCase(),
                      c_bus: float = C_BUS_MIN, von: float = CHOPPER_ON_V,
                      rating: float = RATING_BUS_V) -> dict[str, float]:
    """BMS 차단 후 버스 최고 전압의 손계산.

    초퍼 없음: 차단부터 정지까지의 회생 에너지 E가 C에 쌓인다. V = sqrt(V0² + 2E/C).
    이 전압까지 실제로 오른다는 뜻은 아니다 (그 전에 드라이버 보호가 동작하거나 파손). 정격 도달 시간이 핵심 값이다.
    초퍼 있음: 켜짐 전압 + 감지 지연 동안의 상승.
    """
    if chopper:
        i = case.peak_w / von
        vmax = von + i * CHOPPER_DELAY_S / c_bus
        return {"vmax": vmax, "ratio": vmax / rating, "t_rating_ms": math.inf,
                "chopper_margin": von ** 2 / CHOPPER_R / case.peak_w}
    energy = case.steady_w * (T_BRAKE_S - T_DISCONNECT_S) + 0.5 * case.peak_w * case.stop_s
    vmax = math.sqrt(v0 ** 2 + 2.0 * energy / c_bus)
    t = 0.5 * c_bus * (rating ** 2 - v0 ** 2) / case.steady_w if rating > v0 else 0.0
    return {"vmax": vmax, "ratio": vmax / rating, "t_rating_ms": t * 1e3}


def e4_overvolt_ratio(rating_v: float = RATING_BUS_V, v0: float = V_FULL_PACK, chopper: bool = True) -> float:
    """E4-overvolt 게이트. 주 버스 최고 전압 / 주 버스 부품 정격 (결정 4A: 60 V). 팔 드라이버는 24 V 레일이라 대상 아님."""
    return overvolt_analytic(chopper, v0, rating=rating_v)["ratio"]


# 팔 24 V 레일의 회생 (결정 4A의 남은 과제). 절연 DC-DC는 역송을 받지 못하므로 팔 하강 회생이 레일 콘덴서에 쌓인다.
C_ARM_RAIL = _a("팔 레일 용량 (드라이버 입력 합)", 2e-3, "F", "MKS 6대 + DC-DC 출력, 추정", PROVISIONAL)
ARM_CLAMP_V = _a("팔 레일 클램프 켜짐", 27.0, "V", "24 V + 조정 공차 + 여유. 이 계산으로 정한 값", PROVISIONAL)
MKS_57D_FET_V = _a("MKS 57D 전력 MOSFET 정격", 30.0, "V", "MKS CAN 매뉴얼 V1.0.9 (electrical-architecture.md)", PROVISIONAL)
MKS_42D_FET_V = _a("MKS 42D 전력 MOSFET 정격", 40.0, "V", "MKS CAN 매뉴얼 V1.0.9 (electrical-architecture.md)", PROVISIONAL)


# 정전 유지 콘덴서 (2026-11-07, arm_check.holdup_design). 이상 다이오드 뒤에서 드라이버만 먹인다.
# 브레이크 코일에는 유지 전원을 주지 않는다 (체결이 늦어짐). 충전은 저항으로 돌입 전류를 제한한다.
HOLDUP_CHARGE_S = _a("유지 콘덴서 충전 목표 시간 (5τ)", 5.0, "s", "시동 점검 시간 안, 이 계산으로 정한 값", PROVISIONAL)


def holdup_banks() -> dict[str, dict[str, float]]:
    """유지 콘덴서별 충전 저항과 돌입 전류. 콘덴서 용량은 arm_check.holdup_design 값을 쓴다."""
    from orchard_rover.arm_check import holdup_design
    d = holdup_design()
    out = {}
    for rail, v_src in (("24V_A", ARM_RAIL_V), ("J2_bus", V_LOW)):
        c = d[rail]["c_f"]
        r = HOLDUP_CHARGE_S / 5.0 / c
        out[rail] = {"c_f": c, "v_rating": d[rail]["v_rating"], "charge_r_ohm": r,
                     "inrush_a": v_src / r, "stored_j": d[rail]["stored_j"], "hold_s": d[rail]["hold_s"]}
    return out


def arm_rail_overvolt(regen_w: float = ARM_REGEN_W, c: float = C_ARM_RAIL) -> dict[str, float]:
    """팔 레일 과전압. 클램프가 없으면 57D 소자 정격까지 몇 ms인지, 클램프가 있으면 소자 정격 대비 비율.

    팔 자신의 동손·유지 전류가 회생 일부를 쓰지만 넣지 않았다 (보수적).
    """
    t_57d = 0.5 * c * (MKS_57D_FET_V ** 2 - ARM_RAIL_V ** 2) / regen_w
    return {"t_57d_ms_no_clamp": t_57d * 1e3, "ratio_57d": ARM_CLAMP_V / MKS_57D_FET_V,
            "ratio_42d": ARM_CLAMP_V / MKS_42D_FET_V, "clamp_w": regen_w,
            "clamp_a": regen_w / ARM_CLAMP_V}


def min_rating_for_limit(vmax: float | None = None) -> float:
    """80% 이내에 들어가는 최소 부품 정격."""
    return (vmax if vmax is not None else overvolt_analytic()["vmax"]) / BUS_RATIO_LIMIT


def chopper_sizing(case: RegenCase = RegenCase()) -> dict[str, float]:
    """초퍼 부품 요구값. 만충으로 긴 내리막을 내려가면 정속 전력이 계속 저항으로 간다."""
    return {
        "peak_a": CHOPPER_ON_V / CHOPPER_R,
        "peak_w": CHOPPER_ON_V ** 2 / CHOPPER_R,
        "continuous_w": case.steady_w,
        "stop_energy_j": 0.5 * case.peak_w * case.stop_s,
    }


def _wsl_ngspice(netlist: str, timeout: float = 120.0) -> str:
    """netlist를 표준 입력으로 넘겨 임시 파일 없이 실행한다."""
    run = subprocess.run(["wsl", "-d", WSL_DISTRO, "--", "ngspice", "-b", "/dev/stdin"], input=netlist.encode("utf-8"),
                         capture_output=True, timeout=timeout)
    return (run.stdout + run.stderr).decode("utf-8", errors="replace")


def ngspice_available() -> bool:
    try:
        run = subprocess.run(["wsl", "-d", WSL_DISTRO, "--", "ngspice", "--version"],
                             capture_output=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        return False
    return run.returncode == 0


def _set_params(netlist: str, params: dict[str, float]) -> str:
    for key, value in params.items():
        netlist, n = re.subn(rf"^\.param {key}=.*$", f".param {key}={value:.9g}", netlist, flags=re.M)
        if n != 1:
            raise ValueError(f"netlist에 .param {key}가 없음")
    return netlist


def run_regen_sim(chopper: bool = True, v0: float = V_FULL_PACK, case: RegenCase = RegenCase(),
                  c_bus: float = C_BUS_MIN, rating: float = RATING_BUS_V, end_s: float = 0.6) -> dict[str, float]:
    """ngspice로 회생 시나리오를 돌린다. WSL이나 ngspice가 없으면 RuntimeError."""
    params = dict(V0=v0, RPACK=R_PACK, CBUS=c_bus, PSTEADY=case.steady_w, PPEAK=case.peak_w,
                  TSTOP=case.stop_s, TEND=end_s, TDISC=T_DISCONNECT_S, TBRAKE=T_BRAKE_S, RCHOP=CHOPPER_R, TSENSE=CHOPPER_DELAY_S, RATING=rating,
                  VON=CHOPPER_ON_V if chopper else 1000.0, VOFF=CHOPPER_OFF_V if chopper else 999.0)
    netlist = _set_params(SIM_FILE.read_text(encoding="utf-8"), params)
    try:
        out = _wsl_ngspice(netlist)
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError(f"ngspice 실행 실패: {exc}") from exc

    def meas(name: str) -> float:
        m = re.search(rf"^{name}\s*=\s*([-+0-9.eE]+)", out, flags=re.M)
        return float(m.group(1)) if m else math.nan

    vmax = meas("vmax")
    if math.isnan(vmax):
        raise RuntimeError(f"ngspice 결과를 읽지 못함:\n{out[-800:]}")
    t_cross = meas("t_rating")
    return {"vmax": vmax, "ratio": vmax / rating, "v_before_disconnect": meas("vbefore"),
            "t_rating_after_disconnect_ms": (t_cross - T_DISCONNECT_S) * 1e3, "chopper_energy_j": meas("e_chop")}


# ---------------------------------------------------------------------------
# E7 제어함 발열 (IP65 밀폐)
# ---------------------------------------------------------------------------
BOX_MM = (400.0, 300.0, 150.0)  # F11 미정. 가로, 세로, 높이
ASSUMPTIONS.append(dict(name="제어함 크기", value=400.0, unit="×300×150 mm", source="F11 미정, 추정", status=PROVISIONAL))
BOX_K = _a("밀폐함 외벽 열전달", 5.5, "W/m²K", "도장 금속 외함의 통상 설계값, 미측정", PROVISIONAL)
AIR_LIMIT_C = _a("제어함 내부 공기 한계", 60.0, "°C", "커넥터·전해 콘덴서·MCU 수명 기준 제안값", PROVISIONAL)
SOLAR_W_M2 = _a("일사", 900.0, "W/m²", "여름 맑은 날 추정", PROVISIONAL)
SOLAR_ABS = _a("밝은 도장 흡수율", 0.30, "", "추정", PROVISIONAL)
SHADE_FACTOR = _a("차양 적용 시 일사 비율", 0.20, "", "추정", PROVISIONAL)
MOSFET_RDS = _a("초퍼 스위치 온저항", 0.01, "Ω", "추정", PROVISIONAL)


def box_area_m2(box_mm: tuple[float, float, float] = BOX_MM) -> float:
    """방열 면적. 바닥은 프레임에 붙으므로 뺀다."""
    a, b, c = (x / 1000.0 for x in box_mm)
    return a * b + 2.0 * c * (a + b)


def solar_w(box_mm: tuple[float, float, float] = BOX_MM, shaded: bool = False) -> float:
    a, b, _ = (x / 1000.0 for x in box_mm)
    return a * b * SOLAR_W_M2 * SOLAR_ABS * (SHADE_FACTOR if shaded else 1.0)


def allowable_dissipation_w(ambient_c: float = AMBIENT_C, air_limit_c: float = AIR_LIMIT_C,
                            box_mm: tuple[float, float, float] = BOX_MM, shaded: bool = False) -> float:
    """외벽만으로 내보낼 수 있는 내부 발열 W."""
    return BOX_K * box_area_m2(box_mm) * (air_limit_c - ambient_c) - solar_w(box_mm, shaded)


@dataclass(frozen=True)
class Part:
    name: str
    loss_w: float            # 정상 상태 발열 (제어함 안)
    limit_c: float           # 부품 한계
    rth_k_w: float           # 기준 노드(공기 또는 방열판)까지 열저항
    on_sink: bool            # True면 외부 방열판에 전도


def box_parts() -> list[Part]:
    """제어함 부품 (전부 잠정). 팔 드라이버는 모터 후면 일체형이라 제외, 초퍼 저항과 브레이크 코일은 함 밖.

    계속 주행 기준이다. 보조 DC-DC는 휠 브레이크를 모두 푼 부하, 팔 DC-DC는 운반 자세 평균(S9: 주행 중 팔 작업 금지).
    """
    hub_each = S14_AVG_W * (1.0 - HUB_CTRL_EFF) / 6.0
    dcdc = aux_load_w() * (1.0 / DCDC_EFF - 1.0)
    arm_dcdc = ARM_HOLD_W * (1.0 / ARM_DCDC_EFF - 1.0)
    chop = chopper_sizing()
    mosfet = chop["peak_a"] ** 2 * MOSFET_RDS * chop["continuous_w"] / chop["peak_w"]
    main_i = S14_AVG_W / V_NOMINAL
    return [
        Part("주행 컨트롤러 6대 (대당)", hub_each, 85.0, 2.0, True),
        Part("보조 DC-DC", dcdc, 85.0, 1.0, True),
        Part("팔 DC-DC 24 V", arm_dcdc, 85.0, 1.0, True),
        Part("SBC", SBC_W, 90.0, 0.5, True),
        Part("초퍼 스위치", mosfet, 100.0, 2.0, True),
        Part("MCU·CAN", MCU_W, 85.0, 5.0, False),
        Part("접촉기 코일", COIL_W, 85.0, 3.0, False),
        Part("퓨즈·션트·버스바", main_i ** 2 * MAIN_CONTACT_MOHM * 1e-3 + 1.0, 85.0, 5.0, False),
    ]


def _part_total(p: Part) -> float:
    return p.loss_w * (6 if p.name.startswith("주행 컨트롤러") else 1)


def box_thermal(sink_k_w: float | None = None, shaded: bool = False, ambient_c: float = AMBIENT_C,
                box_mm: tuple[float, float, float] = BOX_MM) -> dict:
    """제어함 열 계산. sink_k_w=None이면 방열판 없이 전부 내부 공기로 낸다.

    공기 노드: 외벽 kA로 방열 (일사 포함). 방열판 노드: 외기로 sink_k_w (벽 일사는 무시).
    """
    parts = box_parts()
    if sink_k_w is None:
        air_w = sum(_part_total(p) for p in parts)
        sink_w = 0.0
    else:
        air_w = sum(_part_total(p) for p in parts if not p.on_sink)
        sink_w = sum(_part_total(p) for p in parts if p.on_sink)
    t_air = ambient_c + (air_w + solar_w(box_mm, shaded)) / (BOX_K * box_area_m2(box_mm))
    t_sink = ambient_c + sink_w * sink_k_w if sink_k_w is not None else None
    rows = []
    for p in parts:
        ref = t_sink if (p.on_sink and t_sink is not None) else t_air
        t = ref + p.loss_w * p.rth_k_w
        rows.append(dict(name=p.name, loss_w=p.loss_w, t_c=t, limit_c=p.limit_c, margin_c=p.limit_c - t))
    return dict(air_w=air_w, sink_w=sink_w, total_w=air_w + sink_w, t_air_c=t_air, t_sink_c=t_sink, parts=rows,
                air_margin_c=AIR_LIMIT_C - t_air, min_margin_c=min(AIR_LIMIT_C - t_air, *(r["margin_c"] for r in rows)))


SINK_REQUIRED_K_W = _a("권장 외부 방열판 열저항", 0.33, "K/W",
                       "box_thermal 조건안 (차양 필수), 자연 대류. 한계값 약 0.374 K/W. 2026-11-08 경감 R9로 0.25 → 0.33 "
                       "(방열판 핀 50 → 35 mm, enclosure.EnclosureParams). 차양 없으면 E7 미달 (sun_margin)",
                       PROVISIONAL)
SINK_PREVIOUS_K_W = 0.25   # 2026-11-08 전 권장값 (비교용)


def required_wall_area_m2(shaded: bool = True, ambient_c: float = AMBIENT_C) -> float:
    """방열판 없이 외벽만으로 공기 한계를 지키는 데 필요한 면적 (참고용)."""
    total = sum(_part_total(p) for p in box_parts())
    return (total + solar_w(shaded=shaded)) / (BOX_K * (AIR_LIMIT_C - ambient_c))


def required_sink_k_w(ambient_c: float = AMBIENT_C) -> float:
    """모든 방열판 부품이 한계 안에 들어가는 최대 방열판 열저항."""
    parts = box_parts()
    sink_w = sum(_part_total(p) for p in parts if p.on_sink)
    t_sink_max = min(p.limit_c - p.loss_w * p.rth_k_w for p in parts if p.on_sink)
    return (t_sink_max - ambient_c) / sink_w


def e7_margin_c(sink_k_w: float | None = SINK_REQUIRED_K_W, shaded: bool = True) -> float:
    """가장 빠듯한 부품의 온도 여유 °C. 양수면 통과. 기본값은 조건안 (방열판 0.33 K/W + 차양)."""
    return box_thermal(sink_k_w, shaded)["min_margin_c"]


# ---------------------------------------------------------------------------
# S11 한도 질량 (140 kg) 에서 다시 본 값
# ---------------------------------------------------------------------------
def limit_mass_summary(mass_kg: float = MASS_LIMIT) -> dict[str, float]:
    """질량에 비례하는 전원 값: 회생 정속·피크, 초퍼 여유, 내리막 연속 초퍼 전력, 정지 1회 에너지, 마찰 한계 제동의
    모터 토크 비, 등판 실부하. RegenCase 기본값이 MASS_LIMIT 이다."""
    case = RegenCase(mass_kg=mass_kg)
    ch = chopper_sizing(case)
    return {
        "mass_kg": mass_kg, "regen_steady_w": case.steady_w, "regen_peak_w": case.peak_w, "stop_s": case.stop_s,
        "chopper_peak_w": ch["peak_w"], "chopper_margin": ch["peak_w"] / case.peak_w,
        "chopper_continuous_w": ch["continuous_w"], "stop_energy_j": ch["stop_energy_j"],
        "regen_motor_ratio": regen_motor_torque_ratio(case),
        "e4_ratio": overvolt_analytic(case=case)["ratio"],
        "climb_drive_w": drive_power_w(mass_kg, SPEED_MAX, 15.0, CRR_DRY, ACCEL),
        "transit_w_at_mass": _avg_at_mass(mass_kg, "이동 위주"),
    }


def _avg_at_mass(mass_kg: float, scenario: str) -> float:
    """average_power_w 를 질량만 바꿔 계산 (MASS_BY_CONFIG 는 게이트 케이스 질량)."""
    saved = MASS_BY_CONFIG["6WD"]
    try:
        MASS_BY_CONFIG["6WD"] = mass_kg
        return average_power_w("6WD", scenario)
    finally:
        MASS_BY_CONFIG["6WD"] = saved


# ---------------------------------------------------------------------------
# 보고
# ---------------------------------------------------------------------------
def report(run_sim: bool = False) -> str:
    out = ["## E1 구동 구성별 전력", "",
           "| 구성 | 정격 합산 W | 30 V 전류 A | 보조 포함 W | 보조 포함 A | 실부하 피크 W | 실부하 A | 평균 전정 W | 평균 이동 W |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for c in DRIVEN_WHEELS:
        out.append(f"| {c} | {rated_peak_w(c):,.0f} | {peak_current_a(c):.1f} "
                   f"| {rated_peak_w(c, True):,.0f} | {peak_current_a(c, include_aux=True):.1f} "
                   f"| {physical_peak_w(c):,.0f} | {physical_peak_w(c) / V_LOW:.1f} "
                   f"| {average_power_w(c):.0f} | {average_power_w(c, '이동 위주'):.0f} |")
    need = drive_peak_need_w()
    out += ["", f"구동 유닛: 정격(버스 쪽) {DRIVE_RATED_W:.1f} W/휠 ({DRIVE_RATED_W / V_LOW:.2f} A @30 V), 피크 요구점 "
                + ", ".join(f"{k} {v:.0f} W" for k, v in need.items())
                + f", 실효 효율 15° 등판 {drive_eff():.3f} / 평지 1 m/s {drive_eff(grade_deg=0.0, crr=CRR_SOFT):.3f}"]
    out += ["", f"보조 부하: 고정 {aux_fixed_w():.0f} W (팔 브레이크 {arm_brake_w():.0f} W 포함) + 휠 브레이크 "
                f"{wheel_brake_w():.0f} W = 피크 {aux_load_w():.0f} W, 버스 {aux_bus_w():.0f} W",
            f"팔 24 V 레일: 피크 {arm_peak_out_w():.0f} W, DC-DC 정격 {ARM_DCDC_RATED_W:.0f} W "
            f"({ARM_DCDC_RATED_A:.1f} A, 요구 {ARM_DCDC_REQ_W:.0f} W), 버스 쪽 {ARM_PEAK_W:.0f} W",
            f"팔 레일 회생: {arm_rail_overvolt()}"]
    out += ["", "## S14 작업 시간 (400 W)", "",
            "| 구성 | Wh | kg | Wh/kg | 만충 V | 100% | 90% | 80% |", "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for k, b in BATTERIES.items():
        kg = f"{b.mass_kg:.1f}" if b.mass_kg else "-"
        whkg = f"{b.wh_per_kg:.0f}" if b.mass_kg else "-"
        out.append(f"| {b.name} | {b.energy_wh:.0f} | {kg} | {whkg} | {b.v_full:.1f} | {runtime_h(k):.2f} "
                   f"| {runtime_h(k, usable_fraction=.9):.2f} | {runtime_h(k, usable_fraction=.8):.2f} |")
    out += ["", "선정 팩, 시간 비율 평균 기준: " + ", ".join(
        f"{s} {average_power_w('6WD', s):.0f} W → {scenario_runtime_h(s):.2f} h (90% {scenario_runtime_h(s, usable_fraction=.9):.2f} h)"
        for s in DUTY_SCENARIOS)]
    out += ["", "## E3 분기 (6WD)", "",
            "| 분기 | 전류 A | 전선 mm² | 허용 A | 1.25배 A | 퓨즈 A | 강하 V | 경로 강하 % |",
            "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in distribution().values():
        out.append(f"| {r.branch.name} | {r.branch.current_a:.1f} | {r.mm2:g} | {r.allowable_a:.1f} "
                   f"| {WIRE_MARGIN * r.branch.current_a:.1f} | {r.fuse_a:g} | {r.drop_v:.3f} | {r.path_drop_pct:.2f} |")
    fixed = distribution(arm_mm2=ARM_CODE_MM2)
    a4 = arm_trunk_compare()
    out += ["", "팔 트렁크 " + ", ".join(
        f"{k} mm² {r['current_a']:.1f} A: 퓨즈 {r['fuse_a']:g} A, 허용 {r['allowable_a']:.1f} A "
        f"({'통과' if r['wire_ok'] else '미달'}), 강하 {r['drop_pct']:.2f}%" for k, r in a4.items())]
    out += ["", f"최대 경로 강하 {e3_max_drop_pct():.2f}%, 팔·툴을 현재 코드 {ARM_CODE_MM2} mm²로 두면 "
                f"{e3_max_drop_pct(arm_mm2=ARM_CODE_MM2):.2f}% (팔 전선·퓨즈 {'통과' if fixed['arm'].wire_ok else '미달'}, "
                f"툴 경로 강하 {'통과' if fixed['tool'].drop_ok else '미달'})", "", f"프리차지: {precharge()}", ""]
    case = RegenCase()
    out += ["## E4", "", f"정속 {case.steady_w:.0f} W, 피크 {case.peak_w:.0f} W, 정지 {case.stop_s:.3f} s",
            f"초퍼: {chopper_sizing()}",
            f"마찰 한계 제동의 모터 토크 / 전류 제한 모터 피크 ({min(MOTOR_PEAK_NM, MOTOR_PEAK_LIMIT_NM):.3f} N·m): "
            f"{regen_motor_torque_ratio():.3f}"]
    for label, kw in (("초퍼 없음 40 V", dict(chopper=False, v0=V_FULL)), ("초퍼 40 V", dict(v0=V_FULL)),
                      ("초퍼 없음 42 V", dict(chopper=False)), ("초퍼 42 V", dict())):
        a = overvolt_analytic(**kw)
        line = f"{label}: 손계산 {a['vmax']:.2f} V (50 V 비 {a['vmax'] / 50:.3f}, 60 V 비 {a['vmax'] / 60:.3f})"
        if run_sim:
            s = run_regen_sim(**kw)
            line += (f" / ngspice {s['vmax']:.2f} V, 차단 전 {s['v_before_disconnect']:.2f} V, "
                     f"차단 후 정격 도달 {s['t_rating_after_disconnect_ms']:.1f} ms, 초퍼 에너지 {s['chopper_energy_j']:.0f} J")
        out.append(line)
    lm = limit_mass_summary()
    out += [f"80% 이내 최소 정격 {min_rating_for_limit():.1f} V", "",
            f"## S11 한도 {lm['mass_kg']:.0f} kg 값", "",
            f"회생 정속 {lm['regen_steady_w']:.0f} W, 피크 {lm['regen_peak_w']:.0f} W, 정지 {lm['stop_s']:.3f} s, "
            f"초퍼 {CHOPPER_R:g} Ω {lm['chopper_peak_w']:.0f} W (피크의 {lm['chopper_margin']:.2f}배, 기준 {CHOPPER_MARGIN:g}), "
            f"연속 {lm['chopper_continuous_w']:.0f} W, 정지 1회 {lm['stop_energy_j']:.0f} J, "
            f"마찰 한계 제동 모터 토크 / 전류 제한 {lm['regen_motor_ratio']:.3f}, E4 {lm['e4_ratio']:.3f}",
            f"15° 등판 + 가속 주행 {lm['climb_drive_w']:.0f} W, 이동 위주 평균 {lm['transit_w_at_mass']:.0f} W → "
            f"{runtime_h(avg_w=lm['transit_w_at_mass']):.2f} h (90% {runtime_h(avg_w=lm['transit_w_at_mass'], usable_fraction=.9):.2f} h)",
            "", "## E7", "",
            f"외벽 허용 발열: 차양 없음 {allowable_dissipation_w():.1f} W, 차양 {allowable_dissipation_w(shaded=True):.1f} W, "
            f"면적 {box_area_m2():.3f} m², 일사 {solar_w():.1f} W",
            f"필요 방열판 {required_sink_k_w():.3f} K/W, 외벽만일 때 필요 면적 {required_wall_area_m2():.2f} m²"]
    for label, kw in (("방열판 없음, 차양 없음", dict(sink_k_w=None, shaded=False)),
                      (f"조건안 (방열판 {SINK_REQUIRED_K_W:g} K/W + 차양)", dict(sink_k_w=SINK_REQUIRED_K_W, shaded=True)),
                      (f"방열판 {SINK_REQUIRED_K_W:g} K/W, 차양 없음 (차양 파손·누락)",
                       dict(sink_k_w=SINK_REQUIRED_K_W, shaded=False))):
        t = box_thermal(**kw)
        sink = "-" if t["t_sink_c"] is None else f"{t['t_sink_c']:.1f}"
        out += [f"", f"{label}: 총 {t['total_w']:.1f} W, 공기 {t['t_air_c']:.1f} °C, 방열판 {sink} °C, 최소 여유 {t['min_margin_c']:.1f} °C",
                "| 부품 | W | °C | 한계 | 여유 |", "|---|---:|---:|---:|---:|"]
        out += [f"| {r['name']} | {r['loss_w']:.1f} | {r['t_c']:.1f} | {r['limit_c']:.0f} | {r['margin_c']:.1f} |" for r in t["parts"]]
    return "\n".join(out)


if __name__ == "__main__":
    import sys
    sys.stdout.reconfigure(encoding="utf-8")
    print(report(run_sim=ngspice_available()))
