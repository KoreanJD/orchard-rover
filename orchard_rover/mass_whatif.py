"""완성 질량 (S11) 경감 what-if — 기존 모듈·게이트는 고치지 않고 덮어쓴 값으로만 다시 계산한다.

2026-11-08 통합: 권장 묶음이 실제 모듈 (drive_unit, power_budget, enclosure, mass_budget, rocker_bogie_params) 에 들어갔다.
이 연구는 기록으로 남긴다. 출발점 (구동 유닛 내부, 팔 시트, 배터리, 브레이크·축 사양, 감속기) 은 2026-11-07 값으로
고정했다 (BASELINE_*). 그래서 연구 표는 실제 모듈이 바뀌어도 같은 질량을 낸다. 실제 통합 상태는 integrated_state().

출발점 (2026-11-08):
    구동체 CAD 롤업 enclosure.mass_items() 110.16 kg (구조 52.10, 구동 유닛 29.52, 전장·배터리 28.55)
    + 팔 시트 34.86 kg (BASELINE_ARM_SHEET, 포켓·디스크 구멍 전 체적) + 툴 시트 3.0 kg = 148.02 kg.
    연구 당시 S11 한도 125 kg (S11_LIMIT_KG). 지금 한도 140 kg 은 integrated_state 가 gates.toml 에서 읽는다.
    팔 배율 (R11·R12·R13·S4) 은 BASELINE_ARM_SHEET 에만 곱한다. 실제 시트 (mass_budget, 이미 반영) 에 다시 곱하지 않는다.
    판 안전율 (Q4-arm-parts) 은 arm_check 지금 형상 값이다 (ARM_PLATE_SF 주석).

방법:
    1. 구동체 질량 = 부품군 질량 (CHASSIS_PART_KG, CAD 롤업 값) × 선택안의 배율 + 고정 증감.
       구동 유닛 내부는 BASELINE_DRIVE_UNIT_KG (2026-11-07 의 drive_unit.DriveUnitParams.mass) 에서 시작한다.
    2. 팔은 mass_budget._SHEET 의 품목 질량에 배율을 곱한 시트로 잠시 바꾼다 (tool_module.tool_load 와 같은 방식).
    3. gates.toml 의 식을 그대로 eval 한다 (calc_gate 와 같은 이름). SuspensionParams 는 케이스 값에
       robot_mass_kg = 구동체, arm_mass_kg = 팔 시트, arm_cg_reach = 팔 시트 모멘트 / 질량 만 덮어쓴다.
    파일은 쓰지 않는다. 모든 선택안은 `잠정` (CAD·FEA·견적 전).

python -m orchard_rover.mass_whatif 로 표를 출력한다.
"""

from __future__ import annotations

import contextlib
import dataclasses
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, Iterator, List, Optional, Tuple
from unittest import mock

from orchard_rover import mass_budget as mb
from orchard_rover.rocker_bogie_params import SuspensionParams

G = 9.81
ROOT = Path(__file__).resolve().parents[1]
GATES_TOML = ROOT / ".claude" / "skills" / "orchard-calc-gate" / "assets" / "gates.toml"
CASE = "6wd-real-arm"
S11_LIMIT_KG = 125.0          # 연구 당시 S11 한도 (2026-11-08 사용자 결정으로 140 kg. 연구 표는 125 기준 기록으로 둔다)
S11_AIM_KG = 122.0            # 이 연구의 목표 (여유 3 kg)

RHO_AL6061, RHO_AL7075, RHO_ST = 2.70, 2.81, 7.85       # g/cm³ (비율로만 씀)
HFS5_4040_KG_M = 1.28         # MISUMI HFS5-4040 카탈로그
AL_TUBE_40X2_KG_M = (40.0 ** 2 - 36.0 ** 2) * RHO_AL6061 / 1000.0   # 40×40×2 각관 6063/6061, 0.821 kg/m (계산)

# ---------------------------------------------------------------------------
# 출발점: enclosure.mass_items() 부품군 합 (2026-11-08 실행값). tests/test_mass_whatif.py (slow) 가 CAD 와 대조한다
# ---------------------------------------------------------------------------
CHASSIS_PART_KG: Dict[str, float] = {
    "frame_rail": 5.1200,          # HFS5-4040 1,000 ×4
    "frame_cross_low": 1.8432,     # 720 ×2
    "frame_cross_top": 1.8432,
    "frame_cross_diff": 0.9216,
    "J1_crossmember": 1.8432,
    "frame_post": 1.7920,          # 350 ×4
    "rocker_plate": 6.6841,        # 12 t 6061 ×2
    "bogie_plate": 2.2938,
    "bogie_outer_plate": 1.7009,
    "fork": 2.4308,                # 전방 외측·내측 포크 ×4
    "diff_bar": 1.4925,
    "wheel": 18.0000,              # Tente 250×50 3.0 kg 어림 ×6
    "drive_unit": 29.5200,         # 4.92 ×6
    "other_structure": 6.1307,     # 축·베어링·홀더·스탠드오프·멈춤·체결류 1.0 등
    "battery_pack": 7.0000,
    "ctrl_box_contents": 7.4700,
    "ctrl_heatsink": 2.8577,
    "tray": 2.6651,
    "ctrl_box_body": 2.1387,
    "ctrl_box_lid": 0.9720,
    "chassis_harness": 2.5000,
    "other_electrics": 2.9431,     # 브라켓·커버·버튼·경광등·초퍼·글랜드·J1 커버
}
CHASSIS_BASELINE_KG = sum(CHASSIS_PART_KG.values())     # 110.16

# 구동 유닛 1 개 내부 질량 (2026-11-07, 경감 전 drive_unit.DriveUnitParams.mass). 묶음 통합 (2026-11-08) 뒤 실제 모듈은 3.82 kg
BASELINE_DRIVE_UNIT_KG: Dict[str, float] = {
    "모터 200 W + 일체 브레이크": 1.6,
    "2 단 유성 감속기 60 각": 1.2,
    "커플링 + 어댑터 링": 0.35,
    "휠축 Ø25 × 200 (강)": 0.77,
    "베어링 6005 ×2 + 하우징": 0.6,
    "키 허브 어댑터 (휠 볼트 체결)": 0.4,
}
# 경감 전 구동 유닛·브레이크 사양 (2026-11-07): Apex AB060-030, 감속비 30, 브레이크 0.54~0.66 N·m, 허브 SS400, 속찬 축
BASELINE_DRIVE: Dict[str, object] = dict(ratio=30.0, motor_peak_limit_nm=None, motor_brake_min_nm=0.54,
                                         motor_brake_max_nm=0.66, gearbox_nominal_nm=55.0, gearbox_max_nm=None,
                                         gearbox_emergency_nm=165.0)
BASELINE_PARAMS: Dict[str, float] = dict(brake_torque_nm=0.54 * 30.0, brake_torque_max_nm=0.66 * 30.0 / 0.85,
                                         wheel_hub_yield=245.0, wheel_shaft_bore=0.0)
BASELINE_BATTERY_KEY = "liion_10s6p"     # 경감 전 선정 팩 (1,080 Wh, 7.0 kg)

# 경감 전 팔 질량 시트 (2026-11-07, 34.86 kg). 2026-11-08 팔 담당이 묶음 (R11·R12·R13·S4·M3) 과 커버를 실제 시트에
# 넣었으므로, 그 전 값 (mass_budget 주석의 "이전" 체적) 으로 되돌린 사본을 고정해 둔다. 출처 문자열은 줄였다.
BASELINE_ARM_SHEET: Tuple[mb.Item, ...] = tuple(mb.Item(*r) for r in (
    ('J1_motor', 'J1', 'rover', 1.6, 0.0, 'listing', '23HS45-4204D-B200 (브레이크 일체형) 모터부 1.6 kg, 3.0 N·m, 57×113, …', True, 1, 0.0),
    ('J1_brake', 'J1', 'rover', 0.4, 0.0, 'listing', '23HS45-4204D-B200 일체형 브레이크 2 N·m 24 V, 0.4 kg (oyostepper …', True, 1, 0.0),
    ('J1_cross_roller', 'J1', 'rover', 0.7, 0.0, 'listing', 'THK RB8016 80×120×16, 0.7 kg 는 제3자 사이트의 카탈로그 표. THK 원본 미확인', True, 1, 0.0),
    ('J1_driver_encoder', 'J1', 'rover', 0.12, 0.0, 'estimate', '폐루프 드라이버·엔코더 어림, F4 선정 후 교체', True, 1, 0.0),
    ('J1_ring_housing', 'J1', 'rover', 0.4534461, 0.0, 'cad', 'CAD 167,943 mm³ × Al', False, 1, 0.0),
    ('J1_ring_pins', 'J1', 'rover', 0.1418024, 0.0, 'cad', 'CAD 18,064 mm³ × 강', False, 1, 0.0),
    ('J1_input_carrier', 'J1', 'rover', 0.0185517, 0.0, 'cad', 'CAD 6,871 mm³ × Al', False, 1, 0.0),
    ('J1_discs', 'J1', 'rover', 0.5670054999999999, 0.0, 'cad', 'CAD 72,230 mm³ × 강', False, 2, 0.0),
    ('J1_cam_spacers', 'J1', 'rover', 0.03875545, 0.0, 'cad', 'CAD 4,937 mm³ × 강', False, 1, 0.0),
    ('J1_cam_bearings', 'J1', 'rover', 0.08860295, 0.0, 'cad', 'CAD 11,287 mm³ × 강', True, 1, 0.0),
    ('J1_cam_supports', 'J1', 'rover', 0.01595905, 0.0, 'cad', 'CAD 2,033 mm³ × 강', True, 2, 0.0),
    ('J1_output_bearing', 'J1', 'rover', 0.15305144999999998, 0.0, 'cad', 'CAD 19,497 mm³ × 강', True, 1, 0.0),
    ('J1_reducer_mount', 'J1', 'rover', 0.6827624999999999, 0.0, 'cad', 'CAD 252,875 mm³ × Al', False, 1, 0.0),
    ('J1_standoffs', 'J1', 'rover', 0.0938304, 0.0, 'cad', 'CAD 34,752 mm³ × Al', False, 1, 0.0),
    ('J1_output_flange', 'J1', 'j1', 0.21810658000000002, 0.0, 'cad', 'CAD 77,618 mm³ × Al 7075', False, 1, 0.0),
    ('J1_output_pins', 'J1', 'j1', 0.11048089999999999, 0.0, 'cad', 'CAD 14,074 mm³ × 강', False, 1, 0.0),
    ('J1_output_shaft', 'J1', 'j1', 0.31183109999999997, 0.0, 'cad', 'CAD 115,493 mm³ × Al', False, 1, 0.0),
    ('J1_base_plate', 'J1', 'rover', 4.2507585, 0.0, 'cad', 'CAD 1,574,355 mm³ × Al', False, 1, 0.0),
    ('J1_turret', 'J1', 'j1', 1.3707494999999998, 0.0, 'cad', 'CAD 507,685 mm³ × Al', False, 1, 0.0),
    ('J1_bracket_gussets', 'J1', 'j1', 1.8043587, 0.0, 'cad', 'CAD 668,281 mm³ × Al', False, 1, 0.0),
    ('J1_gs_clevis', 'J1', 'j1', 0.059575499999999997, -35.0, 'cad', 'CAD 22,065 mm³ × Al', False, 1, 0.0),
    ('J2_motor', 'J2', 'j1', 1.8, 0.0, 'listing', '23HS45-4204S 57×113, 3.0 N·m, Ø10×24 D-컷 축, 표기 1.8 kg / 표 …', True, 1, 0.0),
    ('J2_gearbox', 'J2', 'j1', 0.841, 0.0, 'listing', 'TQEG23-G5-D10 1:5 유성 (입력 Ø10), 841 g, oyostepper goods-959…', True, 1, 0.0),
    ('J2_prestage_adapter', 'J2', 'j1', 0.3292245, 0.0, 'cad', 'CAD 121,935 mm³ × Al', False, 1, 0.0),
    ('J2_input_sleeve', 'J2', 'j1', 0.10820439999999999, 0.0, 'cad', 'CAD 13,784 mm³ × 강', False, 1, 0.0),
    ('J2_brake', 'J2', 'j1', 0.25, 0.0, 'estimate', 'D9 (2026-11-06): 2 N·m → 0.5 N·m 급 무여자, NEMA23 후면. 품번 미선정,…', True, 1, 0.0),
    ('J2_driver_encoder', 'J2', 'j1', 0.12, 0.0, 'estimate', '폐루프 드라이버·엔코더 어림, F4 선정 후 교체', True, 1, 0.0),
    ('J2_ring_housing', 'J2', 'j1', 0.5631201, 0.0, 'cad', 'CAD 208,563 mm³ × Al', False, 1, 0.0),
    ('J2_ring_pins', 'J2', 'j1', 0.18865905, 0.0, 'cad', 'CAD 24,033 mm³ × 강', False, 1, 0.0),
    ('J2_input_carrier', 'J2', 'j1', 0.0185517, 0.0, 'cad', 'CAD 6,871 mm³ × Al', False, 1, 0.0),
    ('J2_discs', 'J2', 'j1', 0.92241425, 0.0, 'cad', 'CAD 117,505 mm³ × 강', False, 2, 0.0),
    ('J2_cam_spacers', 'J2', 'j1', 0.044305399999999995, 0.0, 'cad', 'CAD 5,644 mm³ × 강', False, 1, 0.0),
    ('J2_cam_bearings', 'J2', 'j1', 0.048, 0.0, 'listing', '6202 (6002 에서 교체, 2026-11-06), SKF 6202-2RS 48 g, 123beari…', True, 2, 0.0),
    ('J2_cam_supports', 'J2', 'j1', 0.01595905, 0.0, 'cad', 'CAD 2,033 mm³ × 강', True, 2, 0.0),
    ('J2_output_bearing', 'J2', 'j1', 0.22183314999999998, 0.0, 'cad', 'CAD 28,259 mm³ × 강', True, 1, 0.0),
    ('J2_output_flange', 'J2', 'j2', 0.39993044000000005, 0.0, 'cad', 'CAD 142,324 mm³ × Al 7075', False, 1, 0.0),
    ('J2_output_pins', 'J2', 'j2', 0.12626725, 0.0, 'cad', 'CAD 16,085 mm³ × 강', False, 1, 0.0),
    ('gas_spring_FGSS22120C', 'J2', 'j2', 0.43, 140.0, 'estimate', '카탈로그 질량 미확인. Ø22 강관 2t ×290 + Ø10 로드 ×150 + 아이 어림. 실린더는 베이…', True, 1, 0.0),
    ('upper_rail_HFS6_3030', 'J2', 'j2', 0.279, 260.0, 'datasheet', 'MISUMI HFS6-3030 0.9 kg/m (arm_check 주석의 카탈로그 값, 이번에 재확인하지…', True, 2, 0.0),
    ('upper_plate_J2', 'J2', 'j2', 1.1879082, 120.5, 'cad', 'CAD 439,966 mm³ × Al', False, 1, 0.0),
    ('upper_plate_J3', 'J2', 'j2', 0.9533916, 419.0, 'cad', 'CAD 353,108 mm³ × Al', False, 1, 0.0),
    ('gs_anchor_stud', 'J2', 'j2', 0.018149199999999997, 275.7, 'cad', 'CAD 2,312 mm³ × 강', False, 1, 0.0),
    ('J3_output_flange', 'J3', 'j2', 0.21810658000000002, 500.0, 'cad', 'CAD 77,618 mm³ × Al 7075', False, 1, 0.0),
    ('J3_output_pins', 'J3', 'j2', 0.11048089999999999, 500.0, 'cad', 'CAD 14,074 mm³ × 강', False, 1, 0.0),
    ('J3_motor', 'J3', 'j3', 1.6, 500.0, 'listing', '2026-11-06 결정 2 (잠정): J1 과 같은 23HS45-4204D-B200 모터부 1.6 kg…', True, 1, 0.0),
    ('J3_brake', 'J3', 'j3', 0.4, 500.0, 'listing', '23HS45-4204D-B200 일체형 브레이크 2 N·m 24 V, 0.4 kg (oyostepper …', True, 1, 0.0),
    ('J3_driver_encoder', 'J3', 'j3', 0.12, 500.0, 'estimate', '폐루프 드라이버·엔코더 어림, F4 선정 후 교체', True, 1, 0.0),
    ('J3_ring_housing', 'J3', 'j3', 0.4534461, 500.0, 'cad', 'CAD 167,943 mm³ × Al', False, 1, 0.0),
    ('J3_ring_pins', 'J3', 'j3', 0.1418024, 500.0, 'cad', 'CAD 18,064 mm³ × 강', False, 1, 0.0),
    ('J3_input_carrier', 'J3', 'j3', 0.0185517, 500.0, 'cad', 'CAD 6,871 mm³ × Al', False, 1, 0.0),
    ('J3_discs', 'J3', 'j3', 0.5670054999999999, 500.0, 'cad', 'CAD 72,230 mm³ × 강', False, 2, 0.0),
    ('J3_cam_spacers', 'J3', 'j3', 0.03875545, 500.0, 'cad', 'CAD 4,937 mm³ × 강', False, 1, 0.0),
    ('J3_cam_bearings', 'J3', 'j3', 0.08860295, 500.0, 'cad', 'CAD 11,287 mm³ × 강', True, 1, 0.0),
    ('J3_cam_supports', 'J3', 'j3', 0.01595905, 500.0, 'cad', 'CAD 2,033 mm³ × 강', True, 2, 0.0),
    ('J3_output_bearing', 'J3', 'j3', 0.15305144999999998, 500.0, 'cad', 'CAD 19,497 mm³ × 강', True, 1, 0.0),
    ('fore_plate_J3', 'J3', 'j3', 0.5708151, 526.2, 'cad', 'CAD 211,413 mm³ × Al', False, 1, 0.0),
    ('fore_offset_bracket', 'J3', 'j3', 0.1177308, 676.0, 'cad', 'CAD 43,604 mm³ × Al', False, 1, 0.0),
    ('j4_housing', 'J4', 'j3', 0.6605118, 717.1, 'cad', 'CAD 244,634 mm³ × Al', False, 1, 0.0),
    ('J4_motor', 'J4', 'j3', 0.5, 662.0, 'estimate', '2026-11-06 결정 1 (잠정): 17HS24-2104D-B025 (0.65 N·m, 60 mm, …', True, 1, 0.0),
    ('J4_gearbox', 'J4', 'j3', 0.18, 717.3, 'listing', 'NEMA17 L48 + 27:1 합계 570 g − 모터 0.39 kg (oyostepper goods-…', True, 1, 0.0),
    ('J4_driver_encoder', 'J4', 'j3', 0.06, 592.0, 'estimate', '폐루프 드라이버·엔코더 어림, F4 선정 후 교체', True, 1, 0.0),
    ('J4_brake', 'J4', 'j3', 0.2, 617.0, 'listing', '17HS24-2104D-B025 일체형 브레이크 0.25 N·m 24 V, 0.2 kg (oyostepp…', True, 1, 0.0),
    ('j4_bearing_6810', 'J4', 'j3', 0.0744494, 756.5, 'cad', 'CAD 9,484 mm³ × 강', True, 1, 0.0),
    ('forearm_tube_hub', 'J4', 'j4', 0.1771443, 774.8, 'cad', 'CAD 65,609 mm³ × Al', False, 1, 0.0),
    ('j5_yoke', 'J5', 'j4', 0.45951299999999995, 895.9, 'cad', 'CAD 170,190 mm³ × Al', False, 1, 0.0),
    ('J5_motor', 'J5', 'j4', 0.5, 922.0, 'estimate', '17HS24-2104D-B025 모터부 0.5 kg 어림, J4 와 같음', True, 1, 124.0),
    ('J5_gearbox', 'J5', 'j4', 0.18, 922.0, 'listing', 'J4 와 같음 (oyostepper goods-301 에서 차감)', True, 1, 69.0),
    ('J5_driver_encoder', 'J5', 'j4', 0.06, 922.0, 'estimate', '폐루프 드라이버·엔코더 어림, F4 선정 후 교체', True, 1, 194.0),
    ('J5_brake', 'J5', 'j4', 0.2, 922.0, 'listing', '17HS24-2104D-B025 일체형 브레이크 0.25 N·m, 0.2 kg (oyostepper go…', True, 1, 169.0),
    ('j5_bearing_6001', 'J5', 'j4', 0.03156485, 922.0, 'cad', 'CAD 4,021 mm³ × 강', True, 1, -36.0),
    ('wrist_block_stubs', 'J5', 'j5', 0.253098, 934.0, 'cad', 'CAD 93,740 mm³ × Al', False, 1, 0.0),
    ('J6_motor', 'J6', 'j5', 0.31, 932.0, 'listing', '17HS16-2004S 40 mm, 0.45 N·m, 순중량 310 g (판매처 매뉴얼)', True, 1, 0.0),
    ('J6_gearbox', 'J6', 'j5', 0.43, 992.3, 'listing', 'EG17-G20 1:20, 총중량 0.43 kg (포장 포함, 큰 쪽 값)', True, 1, 0.0),
    ('J6_driver_encoder', 'J6', 'j5', 0.06, 872.0, 'estimate', '폐루프 드라이버·엔코더 어림, F4 선정 후 교체', True, 1, 0.0),
    ('J6_brake', 'J6', 'j5', 0.2, 897.0, 'listing', 'NEMA17 무여자 0.24 N·m, 0.2 kg, oyostepper goods-392. CAD 30 …', True, 1, 0.0),
    ('wrist_camera', 'J6', 'j5', 0.1, 932.0, 'estimate', '손목 카메라 어림 (CAD 는 30×30×20 더미), 품번 선정 후 교체', True, 1, 0.0),
    ('iso_flange', 'J6', 'j6', 0.0588654, 1045.7, 'cad', 'CAD 21,802 mm³ × Al', False, 1, 0.0),
    ('harness_upper', 'misc', 'j2', 0.25, 250.0, 'estimate', '동력·CAN 케이블 + 드럼 어림', True, 1, 0.0),
    ('harness_forearm', 'misc', 'j3', 0.2, 650.0, 'estimate', '동력·CAN 케이블 어림', True, 1, 0.0),
    ('harness_wrist', 'misc', 'j4', 0.1, 900.0, 'estimate', '동력·CAN 케이블 어림', True, 1, 0.0),
    ('fasteners_j1', 'misc', 'j1', 0.15, 0.0, 'estimate', '볼트·너트 어림', True, 1, 0.0),
    ('fasteners_upper', 'misc', 'j2', 0.15, 250.0, 'estimate', '볼트·너트 어림', True, 1, 0.0),
    ('fasteners_forearm', 'misc', 'j3', 0.15, 600.0, 'estimate', '볼트·너트 어림', True, 1, 0.0),
    ('fasteners_wrist', 'misc', 'j5', 0.05, 950.0, 'estimate', '볼트·너트 어림', True, 1, 0.0),
    ('tool_shear', 'tool', 'j6', 0.8, 1130.0, 'listing', '마끼다 DUP361 후보, 가위 본체 0.8 kg (판매처 표기). 모델 미확정, 스위치 박스·배터리는 …', True, 1, 0.0),
    ('tool_changer_mount', 'tool', 'j6', 0.7, 1130.0, 'estimate', '수동 퀵체인저 + 툴 브라켓 + 접촉 센서 어림', True, 1, 0.0),
    ('tool_payload_reserve', 'tool', 'j6', 1.5, 1130.0, 'spec', '가반 3 kg 잔여 할당 (실물 아님)', False, 1, 0.0),
))
FRAME_PARTS = ("frame_rail", "frame_cross_low", "frame_cross_top", "frame_cross_diff", "J1_crossmember", "frame_post")
PLATE_12T = ("rocker_plate", "bogie_plate", "bogie_outer_plate", "fork")
N_DRIVE = 6
TOOL_MEASURED_KG = 1.793
# M1 두 판 상자 (rocker_bogie_params 기하: 전방 암 P→F 482.8, 포크 185 → 연장 298, 포크 폭 75, 판 12, 판 사이 22)
BOX_EXT_MM = 482.8 - 185.0
_BOX_SIDE_KG = (BOX_EXT_MM * 75.0 * 12.0 * RHO_AL6061 * 1e-6                       # 포크 연장
                + 3 * (math.pi / 4 * (30.0 ** 2 - 10.2 ** 2) * 22.0 * RHO_AL6061 * 1e-6)   # 스탠드오프 Ø30 × 22
                + 3 * 0.035                                                       # M10 × 60 볼트·너트
                + 0.05)                                                           # P 끝 보스·와셔
BOX_ADD_KG = 2 * _BOX_SIDE_KG      # tool_module.mass_properties() (CAD + 판매처 값, 잠정)


# ---------------------------------------------------------------------------
# 선택안
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Option:
    """경감 선택안 하나. 질량은 배율 (부품군·팔 품목·구동 유닛 내부) 과 고정 증감으로 준다.

    tier: correction (데이터 보정, 설계 변경 아님), recommended, stretch (위험 큼), fallback (사용자 결정 필요),
    rejected (조사했지만 줄지 않음). cost_manwon: (하한, 상한) 만 원, 음수는 절감.
    """
    key: str
    name: str
    tier: str
    basis: str
    risk: str
    cost_manwon: Tuple[float, float] = (0.0, 0.0)
    part_factor: Dict[str, float] = field(default_factory=dict)       # CHASSIS_PART_KG 배율
    drive_kg: Dict[str, float] = field(default_factory=dict)          # 구동 유닛 1 개 내부 품목 새 질량 (kg)
    chassis_delta_kg: float = 0.0                                     # 고정 증감 (구동체)
    arm_factor: Dict[str, float] = field(default_factory=dict)        # mass_budget 품목 배율
    arm_add: Tuple[Tuple[str, str, str, float, float], ...] = ()    # (이름, 관절, body, kg, X) 팔 시트에 더함
    battery: Optional[Tuple[int, float, float]] = None                # (병렬 수, 팩 kg, 내부 저항 Ω)
    s11_tool_kg: Optional[float] = None                               # S11 에만 쓰는 툴 질량 (게이트 식 변경 필요)
    overrides: Dict[str, object] = field(default_factory=dict)        # SuspensionParams 덮어쓰기
    sources: Tuple[str, ...] = ()
    excludes: Tuple[str, ...] = ()
    requires: Tuple[str, ...] = ()
    gate_note: str = ""


_DU = BASELINE_DRIVE_UNIT_KG          # 구동 유닛 내부 질량 출발점 (2026-11-07 고정)
K_MOTOR, K_GEAR, K_SHAFT, K_BRG, K_HUB = ("모터 200 W + 일체 브레이크", "2 단 유성 감속기 60 각", "휠축 Ø25 × 200 (강)",
                                          "베어링 6005 ×2 + 하우징", "키 허브 어댑터 (휠 볼트 체결)")
BRG_6005_KG = 0.080                   # 6005-2RS 1 개 (일반 카탈로그 값, 잠정)

OPTIONS: Tuple[Option, ...] = (
    # --- 데이터 보정 (설계 변경 아님, 질량만 바로잡음) ---
    Option("K1", "구동 유닛 구매품 질량 보정: AB060 1.5 kg, 60ASM200 1.0 + 브레이크 0.26", "correction",
           "drive-unit-candidates.md 9.1 (AB060 1.5 kg 확정), 9.2 (60ASM200 1.0 kg 잠정), 9.3 (Ogura MCNB-5 0.26 kg 확정, "
           "0.60 N·m 맞춤품을 같은 체급으로 봄)", "모터·브레이크 질량은 판매처 값. 실측 전",
           drive_kg={K_GEAR: 1.5, K_MOTOR: 1.26},
           sources=("http://apexdynamicsusa.com/pub/media/sebwite/productdownloads//a/b/ababr-catalog.pdf",
                    "https://ogura-clutch.com/files/pdf/MCNB_New_data.pdf")),
    Option("K2", "팔 DC-DC SD-500L-24 질량 보정 1.4 → 1.15 kg", "correction",
           "RS 0491251 표기 1.15 kg (Bravo Electro 2.54 lb 와 같음)", "없음 (같은 품목)",
           chassis_delta_kg=1.15 - 1.4,
           sources=("https://no.rs-online.com/web/p/dc-dc-converters/0491251", "https://bravoelectro.com/sd-500l-24.html")),
    # --- FEA 수정 (필수, 질량 증가. docs/fea-report.md 5절) ---
    Option("M1", "로커 전방 암 두 판 상자: 내측 포크를 P 까지 늘리고 로커 판과 스탠드오프 3 개로 묶음", "required",
           "FEA rocker_out 0.92 (t12). 두 12 t 판 중심 간격 34 → 면외 단면계수 판 하나의 약 13 배 (보 이론, 결합 50 % 로 봐도 6 배). "
           f"추가: 포크 연장 {BOX_EXT_MM:.0f} × 75 × 12 Al + Ø30 스탠드오프 3 + M10 3 + P 끝 보스 = 좌우 {BOX_ADD_KG:.2f} kg",
           "두 판 상자 FEA 미실시 (잠정). 스탠드오프가 보기 판 층 (Y 453~465) 을 지나므로 보기 스윙 ±15° 간섭 CAD 확인. "
           "대안 덧판 (t 21 상당) 은 더 가볍지만 최대 응력 자리 (홀더 플랜지 Ø77 끝) 와 겹쳐 붙일 수 없음",
           cost_manwon=(4.0, 10.0), chassis_delta_kg=BOX_ADD_KG,
           gate_note="게이트 Q4-rocker-out 은 손계산 (판 하나) 이라 상자 효과가 안 들어감. 판정은 rocker_fix 의 FEA 환산"),
    Option("M2", "차동 핀 S45C → SCM440 조질 (FEA 2.00 → 약 3.0)", "required",
           "docs/fea-report.md 5절. 같은 치수", "없음 (질량 같음)", cost_manwon=(0.5, 1.0)),
    Option("M3", "J2 출력 플랜지 핀 구멍 강 부시 (FEA 2.48 → C7 2.5 이상)", "required",
           "docs/fea-report.md 5절. 부시 질량 어림 0.05 kg (잠정)", "부시 압입 면압 재확인",
           cost_manwon=(1.0, 3.0), arm_add=(("J2_flange_bushes", "J2", "j2", 0.05, 0.0),)),
    # --- 권장 (위험 낮음~보통) ---
    Option("R1", "로커 판 후방·상방 암 경량화 포켓 (판 면적 15 %)", "recommended",
           "면외 굽힘 판정 단면은 전방 암 (이미 구멍 2 개). 후방·상방 암은 면내 5.93, 차동 상방 암 경로만 확인",
           "상방 암 (diff_rocker_upright) 과 보기 피벗 주변 FEA 필요. 포켓은 전방 암 밖에만",
           cost_manwon=(2.0, 5.0), part_factor={"rocker_plate": 0.85}),
    Option("R2", "보기 판·보기 외측 판 경량화 포켓 (15 %). 포크는 제외 (FEA 내측 포크 2.63, 여유 5 %)", "recommended",
           "판정 항목은 베어링·스탠드오프 (4.4 이상). 판 굽힘은 게이트 밖이라 FEA 로 확인", "FEA 전 잠정",
           cost_manwon=(2.0, 5.0), part_factor={"bogie_plate": 0.85, "bogie_outer_plate": 0.85}),
    Option("R3", "보기 판·보기 외측 판 6061 12 t → 7075-T651 10 t (Y 적층은 2 mm 스페이서로 유지)", "recommended",
           "보기 휠은 보기 판 ↔ 외측 판 양쪽 지지 (스탠드오프 짝힘). 판 굽힘 SF ∝ σy t²: 503/276 × (10/12)² = 1.27 배. "
           "질량 × (10/12)(2.81/2.70) = 0.867. 로커 판·포크는 FEA (전방 암 0.92, 내측 포크 2.63) 때문에 제외",
           "보기 판 FEA 없음 (다음 FEA 대상). 7075 응력 부식 → 아노다이징",
           cost_manwon=(5.0, 12.0), part_factor={k: (10.0 / 12.0) * RHO_AL7075 / RHO_AL6061
                                                 for k in ("bogie_plate", "bogie_outer_plate")},
           chassis_delta_kg=0.02,
           sources=("https://www.makeitfrom.com/material-properties/7075-T651-Aluminum",)),
    Option("R4", "키 허브 어댑터 SS400 → 7075-T6 (경질 아노다이징)", "recommended",
           "C4-wheel-key 는 wheel_hub_yield 245 (SS400) 로 판정. 7075 σy 약 435 라 같은 형상이면 여유가 커진다",
           "키 홈 면압·볼트 자리 마모. 주기 점검", cost_manwon=(0.0, 6.0),
           drive_kg={K_HUB: _DU[K_HUB] * RHO_AL7075 / RHO_ST}),
    Option("R5", "휠축 베어링 하우징 강 → 7075 (베어링 6005 ×2 는 그대로)", "recommended",
           "하우징 몸통이 Al 판 구멍을 누르는 면압 (wheel_seat) 은 판 쪽 판정이라 변화 없음",
           "Al 하우징과 강 외륜의 열팽창 차 → 끼워맞춤 여유 (−10~50 °C) 확인, 크리프 방지 O링 또는 강 부시",
           cost_manwon=(0.0, 6.0),
           drive_kg={K_BRG: 2 * BRG_6005_KG + (_DU[K_BRG] - 2 * BRG_6005_KG) * RHO_AL7075 / RHO_ST}),
    Option("R6", "휠축 Ø25 중공 (Ø10 건드릴)", "recommended",
           "키홈 단면 d 21 의 Z × (1 − (10/21)⁴) = 0.949 → 항복 4.58 → 4.35, 피로 6.20 → 약 5.9 (손계산)",
           "가공비. 축 끝 커플링 보어·키 깊이와 간섭 없는지 도면 확인", cost_manwon=(3.0, 9.0),
           drive_kg={K_SHAFT: _DU[K_SHAFT] * (1.0 - (10.0 / 25.0) ** 2)}),
    Option("R7", "감속기 Apex AB060-030 → Neugart PLE060-032 (1.0~1.1 kg, 감속비 32)", "recommended",
           "drive-unit-candidates.md 9.1 C안: T2D 37, T2max 44, T2Stop 88 N·m, 1.0~1.1 kg (확정 카탈로그)",
           "IP54 (커버 필요), 감속비 32 → 브레이크 구매 사양 0.506~0.619 N·m 로 다시 정함 (휠 창 유지), "
           "모터 피크 환산 59 N·m > T2max 44 → 드라이버 전류 제한 필수. C9-gearbox-emergency 88/69.9 = 1.26",
           cost_manwon=(-450.0, -280.0), drive_kg={K_GEAR: 1.1},
           sources=("https://cdn.neugart.com/fileadmin/user_upload/Downloads/Catalog_Chapters/11_2025/PLE/PLE_2025_11_DE.pdf",
                    "https://www.ebay.de/p/6062895553"),
           gate_note="게이트 C9-gearbox-emergency 식은 DriveUnitParams 기본 (AB060 165 N·m) 을 읽어 2.36 그대로 나온다. "
                     "PLE060 실제 값은 88 / (3 × 23.3) = 1.26 (통과)"),
    Option("R8", "제어함 몸통·뚜껑 3 → 2 mm 판금", "recommended",
           "IP65 판금함은 2 mm Al 이 흔함. 방열판·글랜드 하중 작음", "뚜껑 개스킷 면 평면도 (리브 1~2 줄)",
           part_factor={"ctrl_box_body": 2.0 / 3.0, "ctrl_box_lid": 2.0 / 3.0}),
    Option("R9", "방열판 0.25 → 0.33 K/W (한계 0.37, power_budget.required_sink_k_w)", "recommended",
           "자연 대류 방열판 질량 ∝ 1/R 로 어림 (핀 50 → 약 35 mm)", "E7 여유가 줄어듦 (sink_margin 참고)",
           part_factor={"ctrl_heatsink": 0.25 / 0.33}),
    Option("R10", "받침 판금 3 → 2 mm (리브 유지)", "recommended",
           "받침은 배터리 7 kg·제어함 약 13 kg 을 레일 사이 355 mm 에 걸쳐 받음 (리브 30 이 강성 담당)",
           "처짐 확인 (판 2 mm + 리브 3 개)", part_factor={"tray": 2.0 / 3.0}, excludes=("S2",)),
    Option("R11", "J1 베이스판 폭 200 → 170 (크로스멤버 바깥 면까지)", "recommended",
           "하중은 크로스롤러 → 바로 아래 크로스멤버 (base_joint 주석). 바깥 띠 X ±85~100 은 하중 경로 아님",
           "크로스멤버 체결 구멍 X ±70 의 가장자리 거리 15 → 가장자리 살 확인", arm_factor={"J1_base_plate": 0.85}),
    Option("R12", "팔 판 경량화 포켓: J1 브라켓·거셋 25 %, 터릿 20 %, 상완 판 25 %, 감속기 마운트 20 %", "recommended",
           "연구 당시 (포켓 전) arm_check.plate_strength 최소 SF 46 (J1 브라켓), 상완 판 94. 포켓 뒤에도 10 이상 (잠정, FEA 확인). "
           "반영 뒤 실제 (2026-11-19 재계산, ARM_PLATE_SF): 브라켓 36.7, 상완 J2 판 레일 끝 92.0·큰 창 61.0",
           "상완이 가벼워지면 가스 스프링이 과보상 → D8 J2 는 스윕 (j2_demand) 으로 다시 봄. 필요 시 스프링 힘 재선정",
           cost_manwon=(2.0, 6.0),
           arm_factor={"J1_bracket_gussets": 0.75, "J1_turret": 0.80, "upper_plate_J2": 0.75, "upper_plate_J3": 0.75,
                       "J1_reducer_mount": 0.80}),
    Option("R13", "사이클로이드 디스크 경량화 구멍 (J1·J2·J3, 15 %)", "recommended",
           "디스크는 강 2 장. 핀 구멍 사이에 원형 구멍 (시판 사이클로이드 감속기에서 흔함)",
           "D5 접촉 응력은 치형 기준이라 그대로. 디스크 굽힘·캠 베어링 자리 변형은 cycloid_check 밖 → FEA",
           cost_manwon=(1.0, 3.0), arm_factor={"J1_discs": 0.85, "J2_discs": 0.85, "J3_discs": 0.85}),
    Option("R14", "R7 (감속비 32) 에 맞춘 모터 브레이크 구매 사양 0.54~0.62 N·m (휠 17.3~23.3 N·m)", "recommended",
           "하한 0.54 × 32 = 17.3 N·m 로 브레이크만 정지 (C9) 가 좋아지고, 상한 0.62 × 32 / 0.85 = 23.3 N·m 은 지금 구조 하중과 같다. "
           "질량 0. 판정 목표는 그대로",
           "공차 ±10 % → 약 ±7 % (0.58 중심). 입고 선별 (8~10 개 중 6 개) 비율이 낮아질 수 있음. 견적 때 확인",
           cost_manwon=(0.0, 5.0), overrides={"brake_torque_nm": 0.54 * 32.0}, requires=("R7",),
           gate_note="C9-brake-only-stop, S13 은 하한 17.3, C9-brake-structure·C5·C6·C4 는 상한 23.3 (변화 없음)"),
    # --- 무리한 안 (위험 큼) ---
    Option("S1", "배터리 10S6P → 10S5P (Molicel P50B, 900 Wh)", "stretch",
           "S14 = 900 / 400 = 2.25 h (≥ 2). 셀 71 g 최대, 피크 86 A / 5P = 17 A/셀 (P50B 연속 60 A)",
           "S14 판정 (400 W 가정) 은 통과하지만 '이동 위주' 시나리오는 1.90 → 1.58 h, 실사용 80 % 면 1.8 h",
           cost_manwon=(-12.0, -6.0), battery=(5, 6.17, 0.042),
           sources=("https://www.fsaeonline.com/content/Molicel-TDS--INR-21700-P50B-80122.pdf",)),
    Option("S2", "하단 크로스멤버 2 본 삭제, 받침 3 mm 판을 바닥 구조로 (레일에 M5 다수 체결)", "stretch",
           "받침 리브 3 개가 레일 사이를 잇는다. 상단 크로스 3 본 + J1 2 본 + 기둥 4 본이 상자 강성을 유지",
           "하단 비틀림 강성 저하, 피벗 하중이 레일 굽힘으로 감 (C6·FEA 필요). R10 과 함께 못 씀",
           cost_manwon=(-3.0, 0.0), part_factor={"frame_cross_low": 0.0}, chassis_delta_kg=0.15, excludes=("R10",)),
    Option("S3", "HFS5-4040 프레임 → 40×40×2 Al 각관 용접 프레임 (+ 체결 인서트)", "stretch",
           f"각관 {AL_TUBE_40X2_KG_M:.2f} kg/m vs HFS5-4040 {HFS5_4040_KG_M} kg/m. I 7.3 만 vs 8.9 만 mm⁴ (82 %)",
           "T 홈이 없어져 C6 (T 너트) 체결을 리벳 너트·용접 보스로 다시 설계. 조정성 상실, 용접 변형·T6 열영향. 큰 재설계",
           cost_manwon=(20.0, 50.0), part_factor={k: AL_TUBE_40X2_KG_M / HFS5_4040_KG_M for k in FRAME_PARTS},
           chassis_delta_kg=0.4, sources=("https://vn.misumi-ec.com/vona2/detail/110302684530/",)),
    Option("S4", "J1 베이스판 12 → 10 t (베어링 자리 턱 4 는 유지)", "stretch",
           "베이스판은 고정부 (D8 무관). 하중은 크로스롤러 → 크로스멤버로 바로 간다",
           "크로스롤러 외륜 자리 평면도·강성 (RB8016 장착면 요구) 확인, FEA 필요", arm_factor={"J1_base_plate": 10.0 / 12.0}),
    # --- 사용자 결정이 필요한 안 ---
    Option("F1", "S11 에 실측 툴 1.79 kg 을 씀 (D8·S8·Q4 는 S3 가반 3 kg 그대로)", "fallback",
           "tool_module.mass_properties() 1.79 kg. S3 가반 목표는 낮추지 않는다",
           "게이트 S11 식 변경 (툴 시트 3 kg → 실측) 은 사용자 결정. 툴을 바꾸면 다시 셈",
           s11_tool_kg=TOOL_MEASURED_KG),
    Option("F2", "4WD: 중간 휠을 아이들러 + 휠 브레이크로 (2026-11-05 6WD 결정을 되돌림)", "fallback",
           "for_drive 의 비구동 휠 = brake_mass_kg 1.0 + SFJ20·SHF20·6004 ×2 아이들러 장착 약 0.4 (잠정)",
           "6WD 확정 결정 번복. 진흙 견인·S7 여유 감소, 트랙션 계산은 브레이크도 구동 휠만 셈 → C9 악화",
           cost_manwon=(-180.0, -110.0), part_factor={"drive_unit": 4.0 / 6.0}, chassis_delta_kg=2 * (1.0 + 0.4),
           overrides={"drive_config": "4WD"}),
    # --- 조사했지만 줄지 않는 안 ---
    Option("X1", "휠 Tente 250×50 → 다른 250 mm Al 허브 휠", "rejected",
           "Hamilton 10×2 고무·Al 코어 (730 lb) 배송 질량 8 lb (3.6 kg). 250 mm Al 허브 휠은 3 kg 안팎이라 줄지 않는다. "
           "플라스틱 허브는 키 토크·볼트를 못 받음 (drive-unit-candidates.md 1절). 지름을 줄이면 S7 (113 mm) 미달",
           "Tente 실측 질량이 먼저 (RS Korea 미게재)",
           sources=("https://casterhq.com/products/hamilton-moldon-rubber-wheel-10-x-2-aluminum-core-730-lbs-load-capacity",
                    "https://www.blickle.co.uk/product/ALTH-250-25K-AS-564914")),
)
OPTION_BY_KEY = {o.key: o for o in OPTIONS}

CORRECTIONS = tuple(o.key for o in OPTIONS if o.tier == "correction")
REQUIRED = tuple(o.key for o in OPTIONS if o.tier == "required")
RECOMMENDED = CORRECTIONS + REQUIRED + tuple(o.key for o in OPTIONS if o.tier == "recommended")
STRETCH = RECOMMENDED + ("S1", "S2", "S3", "S4")
# S2 는 R10 과 같이 못 쓴다 → 무리한 묶음에서는 R10 을 뺀다
STRETCH = tuple(k for k in STRETCH if k != "R10")
# 권장 묶음: 권장 안만으로는 Q4-rocker-shaft 2.48 (총 135.9 kg) 이라, 위험이 작은 S4 (고정부 판) 와 S1 (배터리 5P) 을 더해
# 총 134.5 kg 에서 S11 외 전 게이트 통과
PACKAGE = RECOMMENDED + ("S1", "S4")


def options(keys: Iterable[str]) -> List[Option]:
    sel = [OPTION_BY_KEY[k] for k in keys]
    names = {o.key for o in sel}
    for o in sel:
        clash = names.intersection(o.excludes)
        if clash:
            raise ValueError(f"{o.key} 는 {sorted(clash)} 와 같이 못 씀")
        missing = set(o.requires) - names
        if missing:
            raise ValueError(f"{o.key} 는 {sorted(missing)} 가 있어야 함")
    return sel


# ---------------------------------------------------------------------------
# 질량
# ---------------------------------------------------------------------------
def drive_unit_kg(keys: Iterable[str] = ()) -> Dict[str, float]:
    """구동 유닛 1 개 내부 질량 (뒤 선택안이 앞 값을 덮어씀: 보정 K1 뒤 R7 이면 감속기 1.1)."""
    m = dict(_DU)
    for o in options(keys):
        m.update(o.drive_kg)
    return m


def chassis_kg(keys: Iterable[str] = ()) -> float:
    """구동체 질량 kg (CHASSIS_PART_KG × 배율 + 구동 유닛 내부 교체 + 고정 증감)."""
    keys = tuple(keys)
    factor = {k: 1.0 for k in CHASSIS_PART_KG}
    delta = 0.0
    for o in options(keys):
        for k, f in o.part_factor.items():
            factor[k] *= f
        delta += o.chassis_delta_kg
    parts = {k: v * factor[k] for k, v in CHASSIS_PART_KG.items()}
    unit = sum(drive_unit_kg(keys).values())
    parts["drive_unit"] = CHASSIS_PART_KG["drive_unit"] * factor["drive_unit"] * unit / sum(_DU.values())
    bat = [o.battery for o in options(keys) if o.battery]
    if bat:
        parts["battery_pack"] = bat[-1][1]
    return sum(parts.values()) + delta


def arm_sheet(keys: Iterable[str] = ()) -> Tuple[mb.Item, ...]:
    """팔 시트에 선택안 배율을 곱한 품목 (툴 행 포함, 그대로)."""
    factor: Dict[str, float] = {}
    for o in options(keys):
        for k, f in o.arm_factor.items():
            factor[k] = factor.get(k, 1.0) * f
    unknown = set(factor) - {i.name for i in BASELINE_ARM_SHEET}
    if unknown:
        raise KeyError(f"팔 시트에 없는 품목: {sorted(unknown)}")
    out = tuple(dataclasses.replace(i, mass=i.mass * factor.get(i.name, 1.0)) for i in BASELINE_ARM_SHEET)
    for o in options(keys):
        out += tuple(mb.Item(n, j, b, kg, x, mb.ESTIMATE, f"mass_whatif {o.key}", True) for n, j, b, kg, x in o.arm_add)
    return out


@contextlib.contextmanager
def patched(keys: Iterable[str] = ()) -> Iterator[None]:
    """연구 출발점 (2026-11-07 고정값) 으로 잠시 바꾼다: mass_budget 시트 (팔 배율), power_budget 선정 배터리 (10S6P,
    S1 이면 5P), drive_unit 기본 유닛 (AB060-030 감속비 30, 브레이크 0.54~0.66 — 연구는 게이트를 이 유닛으로 셈).
    나올 때 캐시를 비우고 되돌린다."""
    from orchard_rover import drive_unit as du
    from orchard_rover import power_budget as pb
    keys = tuple(keys)
    sheet = arm_sheet(keys)
    patches = [mock.patch.object(mb, "_SHEET", sheet)]
    cfg = pb.BATTERIES[BASELINE_BATTERY_KEY]
    bat = [o.battery for o in options(keys) if o.battery]
    if bat:
        n_par, kg, r_int = bat[-1]
        cfg = dataclasses.replace(cfg, parallel=n_par, mass_kg=kg, r_int_ohm=r_int, name=f"10S{n_par}P what-if")
    patches.append(mock.patch.dict(pb.BATTERIES, {pb.SELECTED_BATTERY: cfg}))
    live_unit = du.DriveUnitParams

    def baseline_unit(**kw):
        return live_unit(**{**BASELINE_DRIVE, "mass": dict(_DU), **kw})

    patches.append(mock.patch.object(du, "DriveUnitParams", baseline_unit))

    def clear() -> None:
        mb.j2_demand.cache_clear()
        mb._lump.cache_clear()

    with contextlib.ExitStack() as st:
        clear()
        for pt in patches:
            st.enter_context(pt)
        try:
            yield
        finally:
            clear()
    clear()


def arm_kg(keys: Iterable[str] = ()) -> Dict[str, float]:
    """팔 시트 합계와 게이트 케이스용 arm_cg_reach (완전 전개 모멘트 / 팔 질량, 툴 제외)."""
    with patched(keys):
        t = mb.totals()
        reach = mb.moment_full(0.0) * 1000.0 / G / t["arm_kg"]
    return {"arm_kg": t["arm_kg"], "tool_kg": t["tool_kg"], "arm_cg_reach": reach}


def s11_total_kg(keys: Iterable[str] = ()) -> float:
    """완성 질량 = 구동체 + 팔 시트 + 툴 (F1 이면 실측 툴, 아니면 시트 3 kg)."""
    keys = tuple(keys)
    a = arm_kg(keys)
    tool = [o.s11_tool_kg for o in options(keys) if o.s11_tool_kg is not None]
    return chassis_kg(keys) + a["arm_kg"] + (tool[-1] if tool else a["tool_kg"])


# ---------------------------------------------------------------------------
# 게이트
# ---------------------------------------------------------------------------
def _cfg() -> dict:
    return tomllib.loads(GATES_TOML.read_text(encoding="utf-8"))


def _phase2_gates(cfg: dict) -> List[dict]:
    """이 연구는 2차 (팔·툴) 구성이다: 1차 전용 항목 (gates.toml phase = 1, 2026-11-19 범위 변경) 은 뺀다."""
    return [g for g in cfg["gate"] if g.get("phase", 2) == 2]


def _gate_names(p: SuspensionParams) -> Dict[str, object]:
    """calc_gate 와 같은 eval 이름 (phase 2)."""
    from orchard_rover import arm_check as arm, can_bus as can, cycloid_check as cyc, power_budget as pb
    from orchard_rover import tip_speed as tip, traction_check as tc, weeder as wd
    return {"p": p, "sf": p.safety_factors(), "arm": arm, "tip": tip, "tc": tc, "pb": pb, "cyc": cyc, "can": can,
            "wd": wd, "phase": 2}


def params(keys: Iterable[str] = (), chassis: Optional[float] = None, **extra) -> SuspensionParams:
    """게이트 케이스 값 + 이 what-if 의 구동체·팔 질량 (+ 선택안 overrides, extra)."""
    keys = tuple(keys)
    case = {k: v for k, v in _cfg()["cases"][CASE].items() if k not in ("note", "phase")}
    case.update(BASELINE_PARAMS)
    a = arm_kg(keys)
    case.update(robot_mass_kg=chassis_kg(keys) if chassis is None else chassis,
                arm_mass_kg=a["arm_kg"], arm_cg_reach=a["arm_cg_reach"])
    for o in options(keys):
        case.update(o.overrides)
    case.update(extra)
    return dataclasses.replace(SuspensionParams(), **case)


def gate_values(keys: Iterable[str] = (), chassis: Optional[float] = None, **extra) -> Dict[str, Dict[str, object]]:
    """gates.toml 의 모든 식을 what-if 값으로 eval. {id: {value, limit, op, ok}}. S11 은 F1 이면 실측 툴로 바꿔 씀.
    S11 한도는 연구 당시 값 S11_LIMIT_KG (125) 로 판정한다 (기록 재현. 지금 한도 140 은 integrated_state)."""
    from orchard_rover import arm_check as arm, can_bus as can, cycloid_check as cyc, power_budget as pb
    from orchard_rover import tip_speed as tip, traction_check as tc
    keys = tuple(keys)
    cfg = _cfg()
    out: Dict[str, Dict[str, object]] = {}
    with patched(keys):
        p = params(keys, chassis, **extra)
        names = _gate_names(p)
        for g in _phase2_gates(cfg):
            v = float(eval(g["expr"], {"math": math}, names))  # noqa: S307 - 저장소 안의 고정 식 (calc_gate 와 같음)
            out[g["id"]] = {"value": v, "limit": g["limit"], "op": g["op"]}
    out["S11-mass"]["limit"] = S11_LIMIT_KG
    tool = [o.s11_tool_kg for o in options(keys) if o.s11_tool_kg is not None]
    if tool:
        out["S11-mass"]["value"] = s11_total_kg(keys)
        out["S11-mass"]["note"] = "실측 툴 (F1, 게이트 식 변경 필요)"
    for v in out.values():
        v["ok"] = v["value"] >= v["limit"] if v["op"] == ">=" else v["value"] <= v["limit"]
    return out


def failing(values: Dict[str, Dict[str, object]]) -> List[str]:
    return [k for k, v in values.items() if not v["ok"]]


# 연구 당시 (2026-11-08 오전, 묶음 통합 전 코드) 의 게이트 값 기록. 지금 gate_values() 는 질량은 같게 재현하지만
# 서스펜션 보강 등 뒤 바뀐 식·형상으로 다시 계산하므로 로커 Q4 등이 다르다. docs/mass-reduction.md 1.1·4절과 같은 값
STUDY_RECORD: Dict[str, Dict[str, float]] = {
    "base": {"S11-mass": 148.02, "Q4-rocker-out": 2.30, "Q4-rocker-shaft": 2.26, "C5-diff": 2.47, "C6-tnut": 1.97,
             "C9-brake-only-stop": 1.43, "C9-brake-structure": 2.47},
    "rec": {"S11-mass": 135.88, "Q4-rocker-shaft": 2.48, "C9-brake-only-stop": 0.88},
    "pack": {"S11-mass": 134.45, "Q4-rocker-out": 2.56, "Q4-rocker-shaft": 2.50, "C5-diff": 2.71,
             "C9-brake-only-stop": 0.85, "C9-brake-structure": 2.71, "S14-runtime": 2.25},
    "best": {"S11-mass": 129.91},
    "rocker_fix": {"base_fea_out_t12": 0.83, "base_t_req": 22.2, "rec_t_req": 21.05},
    # R12 근거로 쓴 판 안전율 (arm_check.plate_strength, 포켓 전 형상). Q4-arm-parts 는 이 최솟값 46
    "arm_plates": {"J1_bracket": 46.0, "upper_plate_J2": 94.0},
}

# 판 안전율은 질량 시트가 아니라 arm_check 의 지금 형상 (R12 창·거셋 구멍, 상완 J2 판 큰 창 반영 뒤) 으로 계산된다.
# 그래서 gate_values() 의 Q4-arm-parts 는 출발점·선택안과 상관없이 아래 값을 낸다 (연구 출발점 46 이 아님).
# 2026-11-19 재계산 값. arm_check 판 형상을 바꾸면 tests/test_mass_whatif.py 가 알려 준다
ARM_PLATE_SF: Dict[str, float] = {"J1_bracket": 36.7, "upper_plate_J2_rail_end": 92.0,
                                  "upper_plate_J2_tall_window": 61.0}


# FEA 판 두께 what-if (output/fea/fea_whatif.json, docs/fea-report.md, 2026-11-08): 6061 단일 판 t → FEA SF.
# 하중은 gates.toml 6wd-real-arm (구동체 85.52, 팔 34.69, 툴 3) 의 동하중 ×3
FEA_ROCKER_OUT = {12.0: 0.923, 16.0: 1.565, 20.0: 2.315, 24.0: 3.181}
FEA_ROCKER_BRAKE = {12.0: 1.82, 16.0: 2.894, 20.0: 4.061}
C7_SF = 2.5


def _t_for_sf(table: Dict[float, float], sf: float) -> float:
    """표 (t → SF) 를 로그-로그 구간 보간해 sf 를 내는 두께 mm (표 밖은 끝 구간 연장)."""
    ts = sorted(table)
    for a, b in zip(ts, ts[1:] + [None]):
        if b is None or table[b] >= sf:
            a, b = (a, b) if b is not None else (ts[-2], ts[-1])
            n = math.log(table[b] / table[a]) / math.log(b / a)
            return a * (sf / table[a]) ** (1.0 / n)
    return math.nan


def rocker_fix(keys: Iterable[str] = ()) -> Dict[str, float]:
    """로커 전방 암 FEA 미달 (면외 0.92, 제동 1.82) 을 what-if 질량으로 환산하고 필요한 보강을 낸다.

    하중 배율 = (게이트 케이스 손계산 SF) / (what-if 손계산 SF): 면외는 rocker_bending_outplane, 제동은 brake_strength 의
    rocker_bending_inplane (손계산 모델이 하중에 선형). FEA SF / 배율 = what-if 질량의 FEA SF.
    단일 판 6061 로 2.5 에 필요한 두께, 덧판 질량 (P → 포크 S 끝, 폭 arm_w), 두 판 상자 (M1) 질량을 낸다.
    """
    keys = tuple(keys)
    case = {k: v for k, v in _cfg()["cases"][CASE].items() if k not in ("note", "phase")}
    case.update(BASELINE_PARAMS)
    p0 = dataclasses.replace(SuspensionParams(), **case)
    sf0 = p0.safety_factors()
    with patched(keys):
        p = params(keys)
        sf = p.safety_factors()
    lam_out = sf0["rocker_bending_outplane"] / sf["rocker_bending_outplane"]
    lam_brk = sf0["rocker_bending_inplane"] / sf["rocker_bending_inplane"]
    t_out = _t_for_sf(FEA_ROCKER_OUT, C7_SF * lam_out)
    t_brk = _t_for_sf(FEA_ROCKER_BRAKE, C7_SF * lam_brk)
    t_req = max(t_out, t_brk)
    ext = p.link_lengths()["rocker_front"] - p.fork_len
    doubler = 2 * ext * p.arm_w * (t_req - p.plate_t) * RHO_AL6061 * 1e-6
    return {"load_ratio_out": lam_out, "load_ratio_brake": lam_brk,
            "fea_out_t12": FEA_ROCKER_OUT[12.0] / lam_out, "fea_brake_t12": FEA_ROCKER_BRAKE[12.0] / lam_brk,
            "t_req_out": t_out, "t_req_brake": t_brk, "t_req": t_req,
            "doubler_kg": doubler, "solid_plate_kg": CHASSIS_PART_KG["rocker_plate"] * (t_req / 12.0 - 1.0),
            "box_kg": BOX_ADD_KG}


def sink_margin_c(k_w: float = 0.33) -> Dict[str, float]:
    """R9: 방열판 열저항별 E7 온도 여유 (°C, 차양 있음/없음)."""
    from orchard_rover import power_budget as pb
    return {"required_k_w": pb.required_sink_k_w(), "margin_shaded": pb.e7_margin_c(k_w, True),
            "margin_sun": pb.e7_margin_c(k_w, False), "margin_shaded_baseline": pb.e7_margin_c(0.25, True)}


def battery_runtime(keys: Iterable[str] = ()) -> Dict[str, float]:
    """S14 (400 W) 와 참고 시나리오 작업 시간 h."""
    from orchard_rover import power_budget as pb
    with patched(keys):
        return {"s14_h": pb.runtime_h(), "scenario_move_h": pb.scenario_runtime_h("이동 위주"),
                "scenario_prune_h": pb.scenario_runtime_h("전정 작업"), "usable80_h": pb.runtime_h(usable_fraction=0.8)}


# ---------------------------------------------------------------------------
# 통합 뒤 실제 상태 (2026-11-08): 묶음을 실제 모듈에 넣은 뒤의 값. 위의 연구 함수와 달리 고정값을 쓰지 않는다
# ---------------------------------------------------------------------------
def integrated_state(chassis: Optional[float] = None, gates: bool = True) -> Dict[str, object]:
    """실제 모듈 값: 구동 유닛 (drive_unit), 구동체 (enclosure.mass_summary, CAD — chassis 를 주면 그 값),
    팔 시트 (mass_budget, 커버 포함), 툴 시트, S11 한도 (gates.toml). gates=True 면 gates.toml 식을 게이트 케이스에
    robot_mass_kg = 구동체, arm_mass_kg·arm_cg_reach = 팔 시트만 덮어써 실제 모듈로 eval 한다 (파일은 쓰지 않음)."""
    from orchard_rover import drive_unit as du
    cfg = _cfg()
    if chassis is None:
        from orchard_rover import enclosure as en
        chassis = en.mass_summary(phase=2)["total_kg"]
    t = mb.totals()
    reach = mb.moment_full(0.0) * 1000.0 / G / t["arm_kg"]
    limit = next(g["limit"] for g in cfg["gate"] if g["id"] == "S11-mass")
    out: Dict[str, object] = {"drive_unit_kg": du.DriveUnitParams().mass_kg, "chassis_kg": chassis,
                              "arm_kg": t["arm_kg"], "tool_kg": t["tool_kg"], "arm_cg_reach": reach,
                              "s11_kg": chassis + t["arm_kg"] + t["tool_kg"], "s11_limit_kg": limit}
    if gates:
        from orchard_rover import arm_check as arm, can_bus as can, cycloid_check as cyc, power_budget as pb
        from orchard_rover import tip_speed as tip, traction_check as tc
        case = {k: v for k, v in cfg["cases"][CASE].items() if k not in ("note", "phase")}
        case.update(robot_mass_kg=chassis, arm_mass_kg=t["arm_kg"], arm_cg_reach=reach)
        p = dataclasses.replace(SuspensionParams(), **case)
        names = _gate_names(p)
        vals: Dict[str, Dict[str, object]] = {}
        for g in _phase2_gates(cfg):
            v = float(eval(g["expr"], {"math": math}, names))  # noqa: S307 - 저장소 안의 고정 식
            ok = v >= g["limit"] if g["op"] == ">=" else v <= g["limit"]
            vals[g["id"]] = {"value": v, "limit": g["limit"], "op": g["op"], "ok": ok}
        out["gates"] = vals
    return out


def integrated_report(chassis: Optional[float] = None) -> str:
    s = integrated_state(chassis)
    g = s["gates"]
    return (f"[통합 뒤 실제 (2026-11-08)] 구동 유닛 {s['drive_unit_kg']:.2f} kg, 구동체 {s['chassis_kg']:.2f} + 팔 "
            f"{s['arm_kg']:.2f} + 툴 {s['tool_kg']:.1f} → S11 {s['s11_kg']:.2f} kg (한도 {s['s11_limit_kg']:.0f}), "
            f"미달 {failing(g) or '없음'}\n  " + ", ".join(f"{k} {g[k]['value']:.2f}" for k in KEY_GATES if k in g))


def mass_needed_for(gate_id: str, keys: Iterable[str] = (), lo: float = 60.0, hi: float = 140.0) -> float:
    """선택안 keys 의 팔·툴에서 gate_id 를 통과하는 구동체 질량 한계 kg (이분법, 질량이 늘면 나빠지는 항목)."""
    keys = tuple(keys)

    def ok(m: float) -> bool:
        return gate_values(keys, chassis=m)[gate_id]["ok"]

    if not ok(lo):
        return math.nan
    if ok(hi):
        return math.inf
    for _ in range(18):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return lo


# ---------------------------------------------------------------------------
# 표
# ---------------------------------------------------------------------------
KEY_GATES = ("S11-mass", "Q4-rocker-out", "Q4-rocker-shaft", "C5-diff", "C9-brake-only-stop", "C9-brake-structure",
             "C3-drive-cont", "C3-drive-peak", "S6-climb", "S7-step", "S8-tipover", "S9-turn", "S12-stop-slope",
             "S13-parking", "S14-runtime", "D8-joints", "D9-j1", "Q4-arm-parts")


def option_rows() -> List[Dict[str, object]]:
    """선택안별 Δ질량 (단독 적용, 출발점 대비) 과 비용."""
    base_c, base_a = chassis_kg(), arm_kg()["arm_kg"]
    rows = []
    for o in OPTIONS:
        if o.tier == "rejected":
            rows.append({"key": o.key, "d_chassis": 0.0, "d_arm": 0.0, "d_s11": 0.0, "cost": o.cost_manwon})
            continue
        ref: Tuple[str, ...] = ("K1",) if o.key == "R7" else ("K1", "R7") if o.key == "R14" else ()
        keys = ref + (o.key,)        # R7 은 보정된 AB060 1.5 kg 대비, R14 는 R7 위에서
        dc = chassis_kg(keys) - chassis_kg(ref)
        da = arm_kg(keys)["arm_kg"] - base_a
        ds = s11_total_kg(keys) - s11_total_kg(ref)
        rows.append({"key": o.key, "d_chassis": dc, "d_arm": da, "d_s11": ds, "cost": o.cost_manwon})
    return rows


def package_summary(keys: Iterable[str]) -> Dict[str, object]:
    keys = tuple(keys)
    sel = options(keys)
    return {"keys": keys, "chassis_kg": chassis_kg(keys), "arm_kg": arm_kg(keys)["arm_kg"],
            "s11_kg": s11_total_kg(keys),
            "cost_manwon": (sum(o.cost_manwon[0] for o in sel), sum(o.cost_manwon[1] for o in sel)),
            "gates": gate_values(keys)}


def joint_margins(keys: Iterable[str] = ()) -> Dict[str, float]:
    from orchard_rover import arm_check as arm
    with patched(keys):
        return {j: v["ratio"] for j, v in arm.joint_margins().items()}


def report() -> str:
    lines = [f"질량 what-if ({CASE}, 출발점 구동체 {CHASSIS_BASELINE_KG:.2f} + 팔 {arm_kg()['arm_kg']:.2f} + 툴 3.0 kg)", ""]
    lines.append("선택안 (단독, kg / 만 원):")
    for r in option_rows():
        o = OPTION_BY_KEY[r["key"]]
        lines.append(f"  {o.key:4s} {o.tier:11s} 구동체 {r['d_chassis']:+6.2f} 팔 {r['d_arm']:+6.2f} S11 {r['d_s11']:+6.2f} "
                     f"비용 {r['cost'][0]:+.0f}~{r['cost'][1]:+.0f}  {o.name}")
    packs = {"현재 (실 CAD)": (), "보정만": CORRECTIONS, "권장 안만": RECOMMENDED, "권장 묶음": PACKAGE,
             "권장 묶음 + F1": PACKAGE + ("F1",),
             "무리한 안": STRETCH, "무리한 안 + F1": STRETCH + ("F1",), "무리한 안 + F1 + F2": STRETCH + ("F1", "F2")}
    for name, keys in packs.items():
        s = package_summary(keys)
        g = s["gates"]
        lines += ["", f"[{name}] 구동체 {s['chassis_kg']:.2f} + 팔 {s['arm_kg']:.2f} → S11 {s['s11_kg']:.2f} kg, "
                      f"비용 {s['cost_manwon'][0]:+.0f}~{s['cost_manwon'][1]:+.0f} 만 원, 미달 {failing(g) or '없음'}"]
        lines.append("  " + ", ".join(f"{k} {g[k]['value']:.2f}" for k in KEY_GATES))
    return "\n".join(lines)


if __name__ == "__main__":
    import sys
    sys.stdout.reconfigure(encoding="utf-8")
    print(report())
    print()
    print(integrated_report())
