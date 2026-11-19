"""팔 질량 시트 (WBS D8) — 줄 단위 질량·출처·상태와 그 값으로 다시 계산한 관절 토크.

단위: mm, kg, N·m. X 는 팔 수평 전개 자세의 J2 축 기준 거리 (CAD 팔 좌표계).

상태 구분 (추정값을 데이터시트로 표기하지 않는다):
    datasheet  이 품번 자체의 제조사 카탈로그 값
    listing    같은 등급 품목의 판매처 사양 값 (품번 미선정, 또는 제조사 원본 미확인)
    cad        CAD 체적 × 밀도 (체적은 arm_assembly·base_joint, tests/test_mass_budget.py 가 대조)
    estimate   어림값, 근거는 source 에 기록
    spec       사양으로 정한 할당값 (가반 하중 잔여분)

확인일 2026-11-06. omc-stepperonline 은 접근 차단으로 같은 제품을 파는 oyostepper 페이지와 검색 요약으로
확인했다. 페이지 안에서 값이 어긋나면 큰 값을 썼다. 구매품 실측(J4)으로 모두 교체해야 하는 값이다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from typing import Dict, List, Tuple

G = 9.81
RHO_AL = 2.70e-6       # kg/mm³, 6061-T6
RHO_ST = 7.85e-6       # kg/mm³, 강
RHO_AL7075 = 2.81e-6   # kg/mm³, 7075-T651 (출력 플랜지·칼라)
RHO_ASA = 1.07e-6      # kg/mm³, ASA (관절 커버, enclosure.RHO_ASA 와 같음)

X_J3 = 500.0           # J3 축 X (arm_assembly.UPPER_LEN)
X_J5 = 922.0           # J5 축 X (wrist_joint.wrist_axes). arm_check 의 x_wrist 950 은 어림값
X_FLANGE = 1050.0      # ISO 플랜지 면
TOOL_CG_OFFSET = 80.0  # 플랜지 → 툴 CG (잠정: arm_check.TOOL_CG_OFFSET 과 같음)
X_TOOL = X_FLANGE + TOOL_CG_OFFSET
TIP_OFFSET = 150.0     # 플랜지 → 툴 끝 (robot-arm-spec.md 작업 영역 절)
TOOL_ROLL_OFFSET = 30.0  # 툴 CG 의 J6 축 편심 (잠정: 문서 J6 정적 0.9 N·m 의 역산, H5 툴 CAD 후 교체)
DYN = 1.5              # 동적 계수 (robot-arm-spec.md 액추에이터 표)
J1_RAMP_S = 0.5        # J1 45°/s 도달 시간 (잠정: 가정값, 경로 계획 G4 에서 확정)

DATASHEET, LISTING, CAD, ESTIMATE, SPEC = "datasheet", "listing", "cad", "estimate", "spec"
# 회전 체인: rover(J1 고정부) → j1 → j2(상완) → j3(전완 루트) → j4(전완 롤) → j5(손목 블록) → j6(플랜지)
BODIES = ("rover", "j1", "j2", "j3", "j4", "j5", "j6")


@dataclass(frozen=True)
class Item:
    name: str
    joint: str          # 시트 묶음: J1…J6, tool, misc
    body: str           # 어느 관절 뒤에서 움직이는가 (BODIES)
    mass: float         # kg, 1 개
    x: float            # mm, 수평 전개 CG X (rover·J2 고정부는 0 에 가까움)
    status: str
    source: str
    purchased: bool
    qty: int = 1
    y: float = 0.0      # mm, 관절 축에서의 Y 편심 (J4 롤 토크 계산에만 씀)

    @property
    def total(self) -> float:
        return self.mass * self.qty


def _cad(name: str, joint: str, body: str, volume: float, x: float, rho: float = RHO_AL,
         y: float = 0.0, purchased: bool = False, qty: int = 1) -> Item:
    mat = {RHO_AL: "Al", RHO_AL7075: "Al 7075", RHO_ASA: "ASA"}.get(rho, "강")
    return Item(name, joint, body, volume * rho, x, CAD, f"CAD {volume:,.0f} mm³ × {mat}", purchased, qty, y)


# 체적·CG: build_arm(j2_adapter=False) 와 base_joint 부품에서 구한 값 (2026-11-06, J4~J6 브레이크·드라이버 CAD 반영:
# J4 하우징 +50, 요크 85 → 96, 구매품 X 는 CAD 외형 중심). J1 감속부는 J3 와 같은 부품
# (shoulder_joint.j1_params) 이라 체적이 같고, 마운트판·스탠드오프·출력축은 base_joint.build_j1 값
# 디스크는 강 (SUJ2 가정, Al 7075 는 접촉 피로 미달), 출력 플랜지·칼라는 Al 7075-T651 (docs/reducer-design.md 8절)
_SHEET: Tuple[Item, ...] = (
    # --- J1 (2026-11-06 사용자 결정 3A: J3 형 사이클로이드 1:45, base_joint 의 크로스멤버 아래 매달림) ---
    Item("J1_motor", "J1", "rover", 1.6, 0.0, LISTING,
         "23HS45-4204D-B200 (브레이크 일체형) 모터부 1.6 kg, 3.0 N·m, 57×113, 축 Ø8×21 D-컷 15 → 캠 보어 Ø8 에 바로 "
         "들어감 (oyostepper goods-397, docs/parts-candidates.md 7절, 2026-11-06)", True),
    Item("J1_brake", "J1", "rover", 0.4, 0.0, LISTING,
         "23HS45-4204D-B200 일체형 브레이크 2 N·m 24 V, 0.4 kg (oyostepper goods-397). 길이는 미확인 → CAD 30 잠정", True),
    Item("J1_cross_roller", "J1", "rover", 0.7, 0.0, LISTING,
         "THK RB8016 80×120×16, 0.7 kg 는 제3자 사이트의 카탈로그 표. THK 원본 미확인", True),
    Item("J1_driver_encoder", "J1", "rover", 0.12, 0.0, ESTIMATE, "폐루프 드라이버·엔코더 어림, F4 선정 후 교체", True),
    _cad("J1_ring_housing", "J1", "rover", 167_943, 0.0),
    _cad("J1_ring_pins", "J1", "rover", 18_064, 0.0, RHO_ST),
    _cad("J1_input_carrier", "J1", "rover", 6_871, 0.0),
    _cad("J1_discs", "J1", "rover", 68_611, 0.0, RHO_ST, qty=2),    # R13 스포크 구멍 (2026-11-08, 이전 72,230)
    _cad("J1_cam_spacers", "J1", "rover", 4_937, 0.0, RHO_ST),       # 입력축(캠) 4,463 + 스페이서 474
    _cad("J1_cam_bearings", "J1", "rover", 11_287, 0.0, RHO_ST, purchased=True),
    _cad("J1_cam_supports", "J1", "rover", 2_033, 0.0, RHO_ST, purchased=True, qty=2),
    _cad("J1_output_bearing", "J1", "rover", 19_497, 0.0, RHO_ST, purchased=True),
    _cad("J1_reducer_mount", "J1", "rover", 228_875, 0.0),   # R12 164×150 (2026-11-08, 이전 252,875)
    _cad("J1_standoffs", "J1", "rover", 34_752, 0.0),
    _cad("J1_output_flange", "J1", "j1", 77_618, 0.0, RHO_AL7075),   # 캡 스커트 (2026-11-07, 이전 72,243)
    _cad("J1_output_pins", "J1", "j1", 14_074, 0.0, RHO_ST),
    _cad("J1_output_shaft", "J1", "j1", 119_263, 0.0),   # 위끝 인로 +3 (2026-11-13 W3-c, 이전 115,493)
    _cad("J1_base_plate", "J1", "rover", 719_803, 0.0),   # R14 보스 밖 6 t (2026-11-13, 이전 1,092,704). R11 폭 170·S4 (11-08)
    _cad("J1_turret", "J1", "j1", 406_779, 0.0),   # R12 포켓 (2026-11-08), 허브 인로 Ø50 × 3 (2026-11-13, 이전 411,589)
    _cad("J1_bracket_gussets", "J1", "j1", 532_568, 0.0),   # R12 창·거셋 구멍·바닥 창 (2026-11-08, 이전 668,281)
    _cad("J1_gs_clevis", "J1", "j1", 22_065, -35.0),
    # --- J2 ---
    Item("J2_motor", "J2", "j1", 1.8, 0.0, LISTING,
         "23HS45-4204S 57×113, 3.0 N·m, Ø10×24 D-컷 축, 표기 1.8 kg / 표 1.6 kg, oyostepper goods-88 (2026-11-06). "
         "사양 4.0 N·m 57×112 와 같은 품목은 찾지 못해 이 모터 + 유성 전단으로 변경", True),
    Item("J2_gearbox", "J2", "j1", 0.841, 0.0, LISTING,
         "TQEG23-G5-D10 1:5 유성 (입력 Ø10), 841 g, oyostepper goods-959 (2026-11-06). 제조사 원본 미확인", True),
    _cad("J2_prestage_adapter", "J2", "j1", 121_935, 0.0),
    _cad("J2_input_sleeve", "J2", "j1", 13_784, 0.0, RHO_ST),
    Item("J2_brake", "J2", "j1", 0.25, 0.0, ESTIMATE,
         "D9 (2026-11-06): 2 N·m → 0.5 N·m 급 무여자, NEMA23 후면. 품번 미선정, 질량은 SWB-03 0.4 kg (2 N·m) 와 "
         "NEMA17 0.24 N·m 0.2 kg 사이 어림", True),
    Item("J2_driver_encoder", "J2", "j1", 0.12, 0.0, ESTIMATE, "폐루프 드라이버·엔코더 어림, F4 선정 후 교체", True),
    _cad("J2_ring_housing", "J2", "j1", 208_563, 0.0),
    _cad("J2_ring_pins", "J2", "j1", 24_033, 0.0, RHO_ST),
    _cad("J2_input_carrier", "J2", "j1", 6_871, 0.0),
    _cad("J2_discs", "J2", "j1", 111_907, 0.0, RHO_ST, qty=2),   # R13 스포크 구멍 (2026-11-08, 이전 117,505)
    _cad("J2_cam_spacers", "J2", "j1", 5_644, 0.0, RHO_ST),   # 입력축(캠) 5,170 + 스페이서 474 (6202 로 캠 +4)
    Item("J2_cam_bearings", "J2", "j1", 0.048, 0.0, LISTING,
         "6202 (6002 에서 교체, 2026-11-06), SKF 6202-2RS 48 g, 123bearing.co.uk (2026-11-06). 다른 브랜드 미확인", True, qty=2),
    _cad("J2_cam_supports", "J2", "j1", 2_033, 0.0, RHO_ST, purchased=True, qty=2),
    _cad("J2_output_bearing", "J2", "j1", 28_259, 0.0, RHO_ST, purchased=True),
    _cad("J2_output_flange", "J2", "j2", 139_270, 0.0, RHO_AL7075),   # 핀 구멍 Ø10 (부시, 2026-11-08, 이전 142,324)
    _cad("J2_flange_bushes", "J2", "j2", 3_054, 0.0, RHO_ST),   # M3 SUJ2 Ø10/Ø8 ×8 연삭 가공품 (2026-11-08)
    _cad("J2_output_pins", "J2", "j2", 16_085, 0.0, RHO_ST),
    Item("gas_spring_FGSS22120C", "J2", "j2", 0.43, 140.0, ESTIMATE,
         "카탈로그 질량 미확인. Ø22 강관 2t ×290 + Ø10 로드 ×150 + 아이 어림. "
         "실린더는 베이스 앵커가 절반을 받아 팔 쪽 등가 X = 280/2", True),
    # --- 상완 ---
    Item("upper_rail_HFS6_3030", "J2", "j2", 0.9 * 0.31, 260.0, DATASHEET,
         "MISUMI HFS6-3030 0.9 kg/m (arm_check 주석의 카탈로그 값, 이번에 재확인하지 않음) × 310 "
         "(2026-11-07 J2 쪽 끝 85 → 105, 케이블 드럼 회피)", True, qty=2),
    _cad("upper_plate_J2", "J2", "j2", 358_339, 112.4),   # R12 창·띠 (2026-11-08, 이전 439,966 @120.5)
    _cad("upper_plate_J3", "J2", "j2", 294_227, 437.6),   # R12 창·띠 (2026-11-08, 이전 353,108 @419.0)
    _cad("gs_anchor_stud", "J2", "j2", 2_312, 275.7, RHO_ST),
    # --- J3 (링·모터가 전완 쪽) ---
    _cad("J3_output_flange", "J3", "j2", 77_618, 500.0, RHO_AL7075),   # 캡 스커트 (2026-11-07, 이전 72,243)
    _cad("J3_output_pins", "J3", "j2", 14_074, 500.0, RHO_ST),
    Item("J3_motor", "J3", "j3", 1.6, 500.0, LISTING,
         "2026-11-06 결정 2 (잠정): J1 과 같은 23HS45-4204D-B200 모터부 1.6 kg, 3.0 N·m, 57×113, 축 Ø8×21 D-컷 "
         "(oyostepper goods-397). 57×76 시판품은 1.89 N·m 라 교체", True),
    Item("J3_brake", "J3", "j3", 0.4, 500.0, LISTING,
         "23HS45-4204D-B200 일체형 브레이크 2 N·m 24 V, 0.4 kg (oyostepper goods-397). 길이 미확인 → CAD 30 잠정", True),
    Item("J3_driver_encoder", "J3", "j3", 0.12, 500.0, ESTIMATE, "폐루프 드라이버·엔코더 어림, F4 선정 후 교체", True),
    _cad("J3_ring_housing", "J3", "j3", 167_943, 500.0),
    _cad("J3_ring_pins", "J3", "j3", 18_064, 500.0, RHO_ST),
    _cad("J3_input_carrier", "J3", "j3", 6_871, 500.0),
    _cad("J3_discs", "J3", "j3", 68_611, 500.0, RHO_ST, qty=2),   # R13 (2026-11-08)
    _cad("J3_cam_spacers", "J3", "j3", 4_937, 500.0, RHO_ST),
    _cad("J3_cam_bearings", "J3", "j3", 11_287, 500.0, RHO_ST, purchased=True),
    _cad("J3_cam_supports", "J3", "j3", 2_033, 500.0, RHO_ST, purchased=True, qty=2),
    _cad("J3_output_bearing", "J3", "j3", 19_497, 500.0, RHO_ST, purchased=True),
    _cad("fore_plate_J3", "J3", "j3", 211_413, 526.2),
    # J4 하우징 +50 (브레이크·드라이버) +12 (모터 60, 2026-11-06). 2026-11-13 W3-c: J4 플랜지 M6 ×4 용 −Y 귀 2 + 탭 (이전 43,604)
    _cad("fore_offset_bracket", "J3", "j3", 55_621, 676.0),
    # --- J4 ---
    # 감속기 받침 벽 + M4·M6 구멍 (2026-11-13 W3-c, 이전 244,634 @717.1). 2026-11-19: 길이 80 → 86 + 멈춤링 홈 (이전 247,469 @717.7)
    _cad("j4_housing", "J4", "j3", 253_932, 718.9),
    Item("J4_motor", "J4", "j3", 0.5, 662.0, ESTIMATE,
         "2026-11-06 결정 1 (잠정): 17HS24-2104D-B025 (0.65 N·m, 60 mm, oyostepper goods-753). 판매처에 모터 질량 "
         "없음 → 브레이크 없는 60 mm 체급 일반값 0.5 kg 어림", True),
    Item("J4_gearbox", "J4", "j3", 0.18, 717.3, LISTING,
         "NEMA17 L48 + 27:1 합계 570 g − 모터 0.39 kg (oyostepper goods-301). 1:45 는 해당 계열에 없음, 단수·질량 미확인", True),
    Item("J4_driver_encoder", "J4", "j3", 0.06, 592.0, ESTIMATE, "폐루프 드라이버·엔코더 어림, F4 선정 후 교체", True),
    Item("J4_brake", "J4", "j3", 0.2, 617.0, LISTING,
         "17HS24-2104D-B025 일체형 브레이크 0.25 N·m 24 V, 0.2 kg (oyostepper goods-753). 길이 미확인 → CAD 30 외형 (잠정)", True),
    _cad("j4_bearing_6810", "J4", "j3", 9_484, 756.5, RHO_ST, purchased=True),
    # 6810 외륜 멈춤 (2026-11-19, wrist_joint.J4_RING 주석): SUS304 스페이서 (AM-10 부속, CAD) + JIS 홀용 C형 멈춤링 65
    _cad("j4_bearing_spacer", "J4", "j3", 584, 760.5, RHO_ST),
    Item("j4_bearing_ring", "J4", "j3", 0.021, 762.3, ESTIMATE,
         "이와타 JO-65 (JIS B 2804 홀용 C형 65, t 2.5, SK85M). 판매처 질량 미기재 → CAD 단순 원환 Ø68×Ø57×2.5 강 어림", True),
    # 허브 목·D-보어, 요크 M4 구멍 (2026-11-13 W3-c, 이전 65,609 @774.8). 2026-11-19 스커트 +6 (J4 하우징 86, 이전 @774.4)
    _cad("forearm_tube_hub", "J4", "j4", 66_256, 775.3),
    # --- J5 ---
    _cad("j5_yoke", "J5", "j4", 145_890, 894.9),   # 뒷판·인로 한 몸, 창 −72, 감속기 M4 (2026-11-13 W3-c, 이전 139,828 @899.4)
    Item("J5_motor", "J5", "j4", 0.5, 922.0, ESTIMATE, "17HS24-2104D-B025 모터부 0.5 kg 어림, J4 와 같음", True, y=124.0),
    Item("J5_gearbox", "J5", "j4", 0.18, 922.0, LISTING, "J4 와 같음 (oyostepper goods-301 에서 차감)", True, y=69.0),
    Item("J5_driver_encoder", "J5", "j4", 0.06, 922.0, ESTIMATE, "폐루프 드라이버·엔코더 어림, F4 선정 후 교체", True, y=194.0),
    Item("J5_brake", "J5", "j4", 0.2, 922.0, LISTING,
         "17HS24-2104D-B025 일체형 브레이크 0.25 N·m, 0.2 kg (oyostepper goods-753). CAD 30 mm 외형 (잠정)", True, y=169.0),
    _cad("j5_bearing_6001", "J5", "j4", 4_021, 922.0, RHO_ST, y=-36.0, purchased=True),
    _cad("wrist_block_stubs", "J5", "j5", 91_070, 933.6),   # D-보어, 앞벽 Ø22·M3 (2026-11-13 W3-c, 이전 93,740 @934.0)
    # --- J6 ---
    Item("J6_motor", "J6", "j5", 0.31, 932.0, LISTING, "17HS16-2004S 40 mm, 0.45 N·m, 순중량 310 g (판매처 매뉴얼)", True),
    Item("J6_gearbox", "J6", "j5", 0.43, 992.3, LISTING, "EG17-G20 1:20, 총중량 0.43 kg (포장 포함, 큰 쪽 값)", True),
    Item("J6_driver_encoder", "J6", "j5", 0.06, 872.0, ESTIMATE, "폐루프 드라이버·엔코더 어림, F4 선정 후 교체", True),
    Item("J6_brake", "J6", "j5", 0.2, 897.0, LISTING, "NEMA17 무여자 0.24 N·m, 0.2 kg, oyostepper goods-392. CAD 30 mm 외형 (잠정)", True),
    Item("wrist_camera", "J6", "j5", 0.10, 932.0, ESTIMATE, "손목 카메라 어림 (CAD 는 30×30×20 더미), 품번 선정 후 교체", True),
    _cad("iso_flange", "J6", "j6", 21_318, 1045.7),   # D-보어·세트 스크루 (2026-11-13 W3-c, 이전 21,802)
    # --- 관절 커버 (I2, ASA, enclosure.ARM_COVERS CAD 체적·무게중심, 2026-11-08 시트 편입). body 는 덮는 모터와 같음.
    # J1 커버는 구동체 롤업 (enclosure.mass_items) 에 있어 여기 넣지 않는다 (중복 방지) ---
    _cad("J2_motor_cover", "J2", "j1", 110_382, 6.4, RHO_ASA),
    _cad("J3_motor_cover", "J3", "j3", 91_922, 506.4, RHO_ASA),
    _cad("j4_motor_cover", "J4", "j3", 31_789, 621.3, RHO_ASA),
    _cad("j5_motor_cover", "J5", "j4", 39_608, 915.6, RHO_ASA, y=154.2),
    _cad("j6_motor_cover", "J6", "j5", 10_442, 883.8, RHO_ASA),
    # --- 케이블·체결 (길이 방향 배분은 어림) ---
    Item("harness_upper", "misc", "j2", 0.32, 250.0, ESTIMATE, "동력·CAN 케이블 + 드럼 어림. 2026-11-13 24V_A 6 mm² (S3) +0.05, 본딩선 1.5 mm² +0.02", True),
    Item("harness_forearm", "misc", "j3", 0.22, 650.0, ESTIMATE, "동력·CAN 케이블 어림. 2026-11-13 본딩선 +0.02", True),
    Item("harness_wrist", "misc", "j4", 0.11, 900.0, ESTIMATE, "동력·CAN 케이블 어림. 2026-11-13 본딩 분기 +0.01", True),
    Item("fasteners_j1", "misc", "j1", 0.15, 0.0, ESTIMATE, "볼트·너트 어림", True),
    Item("fasteners_upper", "misc", "j2", 0.15, 250.0, ESTIMATE, "볼트·너트 어림", True),
    Item("fasteners_forearm", "misc", "j3", 0.15, 600.0, ESTIMATE, "볼트·너트 어림", True),
    Item("fasteners_wrist", "misc", "j5", 0.05, 950.0, ESTIMATE, "볼트·너트 어림", True),
    # --- 툴: 합계는 가반 사양 3 kg 으로 고정 ---
    Item("tool_shear", "tool", "j6", 0.8, X_TOOL, LISTING,
         "마끼다 DUP361 후보, 가위 본체 0.8 kg (판매처 표기). 모델 미확정, 스위치 박스·배터리는 차체 탑재 전제", True),
    Item("tool_changer_mount", "tool", "j6", 0.7, X_TOOL, ESTIMATE, "수동 퀵체인저 + 툴 브라켓 + 접촉 센서 어림", True),
    Item("tool_payload_reserve", "tool", "j6", 1.5, X_TOOL, SPEC, "가반 3 kg 잔여 할당 (실물 아님)", False),
)

def items() -> List[Item]:
    """질량 시트 (2026-11-06 J1 사이클로이드·D9 브레이크, 결정 1·2 J3~J5 모터 교체 반영)."""
    return list(_SHEET)


def totals() -> Dict[str, float]:
    """합계와 구매품 입력 비율.

    datasheet_ratio: 구매품 질량 중 이 품번의 제조사 값인 비율 (D8 `측정` 90% 판정용).
    documented_ratio: listing 까지 포함한 비율. 품번 미선정 값이 섞여 있어 합격 판정에 쓰지 않는다.
    """
    sheet = items()
    tool = sum(i.total for i in sheet if i.joint == "tool")
    arm = sum(i.total for i in sheet if i.joint != "tool")
    purchased = [i for i in sheet if i.purchased]
    bought = sum(i.total for i in purchased)
    ds = sum(i.total for i in purchased if i.status == DATASHEET)
    listed = sum(i.total for i in purchased if i.status == LISTING)
    out = {"arm_kg": arm, "tool_kg": tool, "total_kg": arm + tool, "purchased_kg": bought,
           "datasheet_ratio": ds / bought, "documented_ratio": (ds + listed) / bought,
           "estimate_ratio_of_purchased": sum(i.total for i in purchased if i.status == ESTIMATE) / bought}
    for s in (DATASHEET, LISTING, CAD, ESTIMATE, SPEC):
        out[f"{s}_kg"] = sum(i.total for i in sheet if i.status == s)
    return out


def fixed_kg() -> float:
    """팔 시트 중 J1 고정부 (body "rover", 차체에 붙어 움직이지 않음) 질량 kg, 툴 제외."""
    return sum(i.total for i in items() if i.body == "rover" and i.joint != "tool")


def by_joint() -> Dict[str, float]:
    out: Dict[str, float] = {}
    for i in items():
        out[i.joint] = out.get(i.joint, 0.0) + i.total
    return out


# ---------------------------------------------------------------------------
# 질점 집계
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class _Lump:
    m_u: float      # 상완 질량 모멘트 Σm·x (kg·mm)
    m_f: float      # J3~J5 사이 질량 (kg)
    mx_f: float     # 그 질량의 J3 기준 모멘트
    m_w: float      # J5 뒤 질량, 툴 제외
    mx_w: float     # 그 질량의 J5 기준 모멘트


@lru_cache(maxsize=1)
def _lump() -> _Lump:
    m_u = m_f = mx_f = m_w = mx_w = 0.0
    for i in items():
        if i.joint == "tool":
            continue
        if i.body == "j2":
            m_u += i.total * i.x
        elif i.body in ("j3", "j4"):
            m_f += i.total
            mx_f += i.total * (i.x - X_J3)
        elif i.body in ("j5", "j6"):
            m_w += i.total
            mx_w += i.total * (i.x - X_J5)
    return _Lump(m_u, m_f, mx_f, m_w, mx_w)


def _tool_kg(tool_kg) -> float:
    return totals()["tool_kg"] if tool_kg is None else tool_kg


def pose_moment(j2_deg: float = 0.0, j3_deg: float = 0.0, j5_deg: float = 0.0,
                tool_kg: float = None) -> float:
    """J2 축 (J1 축과 교차) 기준 수평 중력 모멘트 N·m. 부호 있음, 앞쪽이 양수.

    각도는 URDF 와 같은 부호 (양수 = 들어 올림). J2 토크이자 수평면 J1 레버 합이다.
    """
    k = _lump()
    t = _tool_kg(tool_kg)
    c2 = math.cos(math.radians(j2_deg))
    c23 = math.cos(math.radians(j2_deg + j3_deg))
    c235 = math.cos(math.radians(j2_deg + j3_deg + j5_deg))
    x5 = X_J3 * c2 + (X_J5 - X_J3) * c23                 # J5 축 수평 위치
    mm = k.m_u * c2 + k.m_f * X_J3 * c2 + k.mx_f * c23 \
        + (k.m_w + t) * x5 + (k.mx_w + t * (X_TOOL - X_J5)) * c235
    return mm * G / 1000.0


def pose_reach(j2_deg: float = 0.0, j3_deg: float = 0.0, j5_deg: float = 0.0) -> float:
    """J1 축 → 툴 CG 수평 거리 mm (절댓값)."""
    c2 = math.cos(math.radians(j2_deg))
    c23 = math.cos(math.radians(j2_deg + j3_deg))
    c235 = math.cos(math.radians(j2_deg + j3_deg + j5_deg))
    return abs(X_J3 * c2 + (X_J5 - X_J3) * c23 + (X_TOOL - X_J5) * c235)


def reach_full() -> float:
    return X_TOOL


def moment_full(tool_kg: float = None) -> float:
    """완전 전개 수평 모멘트 N·m."""
    return pose_moment(0.0, 0.0, 0.0, tool_kg)


def inertia_about_j1(tool_kg: float = None) -> float:
    """완전 전개에서 J1 축 회전 관성 kg·m² (질점 근사, 자체 관성 제외)."""
    s = sum(i.total * i.x ** 2 for i in items()
            if i.joint != "tool" and i.body != "rover")
    return (s + _tool_kg(tool_kg) * X_TOOL ** 2) * 1e-6


def link_inertia(joint: str, tool_kg: float = None) -> float:
    """관절 뒤 링크의 축 회전 관성 kg·m² (정전 낙하 계산용, 질점 근사)."""
    t = _tool_kg(tool_kg)
    moving = {"J1": ("j1", "j2", "j3", "j4", "j5", "j6"), "J2": ("j2", "j3", "j4", "j5", "j6"),
              "J3": ("j3", "j4", "j5", "j6"), "J4": ("j4", "j5", "j6"),
              "J5": ("j5", "j6"), "J6": ("j6",)}[joint]
    ref = {"J1": 0.0, "J2": 0.0, "J3": X_J3, "J4": X_J5, "J5": X_J5}.get(joint)
    sheet = [i for i in items() if i.joint != "tool" and i.body in moving]
    if joint == "J6":
        return (sum(i.total * 0.03 ** 2 for i in sheet) + t * (TOOL_ROLL_OFFSET / 1000.0) ** 2)
    s = sum(i.total * ((i.x - ref) ** 2 + (i.y ** 2 if joint == "J4" else 0.0)) for i in sheet)
    return (s + t * (X_TOOL - ref) ** 2) * 1e-6


# ---------------------------------------------------------------------------
# 관절 토크
# ---------------------------------------------------------------------------
def static_torques(tool_kg: float = None) -> Dict[str, float]:
    """관절별 최대 정적 중력 토크 N·m (J1 은 평지 0, 경사는 arm_check.j1_slope_check)."""
    k = _lump()
    t = _tool_kg(tool_kg)
    j5_arm = k.mx_w + t * (X_TOOL - X_J5)
    j3 = (k.mx_f + (k.m_w + t) * (X_J5 - X_J3) + j5_arm) * G / 1000.0
    j5 = j5_arm * G / 1000.0
    # J4: J5 를 90° 꺾어 손목을 옆으로 뻗은 자세. 손목 모멘트와 J5 모터 Y 편심은 직교
    sheet = items()
    y_arm = sum(i.total * i.y for i in sheet if i.body == "j4") * G / 1000.0
    j4 = math.hypot(j5, y_arm)
    j6 = t * G * TOOL_ROLL_OFFSET / 1000.0
    return {"J1": 0.0, "J2": pose_moment(0.0, 0.0, 0.0, t), "J3": j3, "J4": j4, "J5": j5, "J6": j6}


def spring_torque(phi: float) -> float:
    """J2 각 phi (차체 기준) 에서 가스 스프링이 팔을 들어 올리는 토크 N·m."""
    from orchard_rover.shoulder_joint import ShoulderParams, gas_spring_state
    return gas_spring_state(ShoulderParams(), phi)[2]


@lru_cache(maxsize=1)
def j2_demand() -> Dict[str, float]:
    """J2 액추에이터 부담 N·m (가스 스프링 포함, ×1.5).

    doc_method: 기존 계산 (gas_spring_balance, 전개·접힘 팔을 강체로 놓고 cosφ).
    sweep: J2·J3·J5 가동 범위 전체 (전완을 수평으로 유지하는 자세 포함), 툴 0 / 사양값.
    판정에는 큰 쪽(sweep)을 쓴다.
    """
    import dataclasses

    from orchard_rover.shoulder_joint import ShoulderParams, gas_spring_balance

    tool = _tool_kg(None)
    fold = pose_moment(0.0, -180.0, 0.0, 0.0)      # 기존 정의: 전완 완전 접힘·툴 없음 (torque_static_min)
    p = dataclasses.replace(ShoulderParams(), torque_static=moment_full(None), torque_static_min=fold)
    doc = gas_spring_balance(p)

    best, best_pose = 0.0, (0.0, 0.0, 0.0, 0.0)
    for phi in range(-20, 91, 5):
        tau = spring_torque(float(phi))
        for j3 in range(-120, 121, 10):
            for j5 in range(-110, 111, 10):
                for t in (0.0, tool):
                    d = DYN * abs(pose_moment(phi, j3, j5, t) - tau)
                    if d > best:
                        best, best_pose = d, (float(phi), float(j3), float(j5), t)
    return {"doc_method": doc["worst_actuator_demand"], "doc_method_angle": doc["worst_demand_angle"],
            "sweep": best, "sweep_j2": best_pose[0], "sweep_j3": best_pose[1], "sweep_j5": best_pose[2],
            "sweep_tool": best_pose[3], "gravity_full": moment_full(None), "gravity_fold": fold,
            "spring_horizontal": spring_torque(0.0), "no_spring": DYN * moment_full(None),
            "balance_ratio": spring_torque(0.0) / moment_full(None)}


def j1_inertia_torque(tool_kg: float = None, speed_deg_s: float = 45.0) -> float:
    """완전 전개에서 J1_RAMP_S 안에 speed_deg_s 도달하는 데 필요한 토크 N·m."""
    return inertia_about_j1(tool_kg) * math.radians(speed_deg_s) / J1_RAMP_S


def required_torques() -> Dict[str, float]:
    """D8 판정용 관절별 필요 토크 N·m (실질량, 동적 ×1.5 는 J2~J6). J1 은 평지 가속 토크."""
    s = static_torques()
    return {"J1": j1_inertia_torque(), "J2": j2_demand()["sweep"],
            "J3": DYN * s["J3"], "J4": DYN * s["J4"], "J5": DYN * s["J5"], "J6": DYN * s["J6"]}


if __name__ == "__main__":
    from orchard_rover.arm_check import joint_margins

    print(f"{'품목':26s} {'관절':5s} {'kg':>7s} {'수량':>3s} {'X':>7s} {'상태':10s} 출처")
    for i in items():
        print(f"{i.name:26s} {i.joint:5s} {i.total:7.3f} {i.qty:3d} {i.x:7.1f} {i.status:10s} {i.source}")
    print("\n관절별 kg:", {k: round(v, 2) for k, v in by_joint().items()})
    print("합계:", {k: round(v, 3) for k, v in totals().items()})
    print("\n관절   필요   용량   여유비")
    for j, r in joint_margins().items():
        print(f"{j:4s} {r['required']:6.1f} {r['capacity']:6.1f} {r['ratio']:7.2f}")
