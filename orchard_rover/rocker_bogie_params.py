"""Rocker-Bogie 서스펜션 설계 파라미터 및 정역학/기구학 계산 모듈.

좌표계 (CadQuery 표준, 단위 mm):
    X : 전방(+)
    Y : 좌측(+)  — 우측 서스펜션은 Y 부호 반전(미러)
    Z : 상방(+), 지면 Z = 0

구조 (NASA MER/MSL 방식, 한쪽 측면 기준):
    차체 측면 피벗 P ─ 로커(Rocker)
        ├─ 전방 끝   : 전방 휠 F
        ├─ 후방 끝   : 보기 피벗 B
        └─ 상방 끝   : 차동 링크 연결점 U
    보기 피벗 B ─ 보기(Bogie)
        ├─ 전방 끝   : 중간 휠 M
        └─ 후방 끝   : 후방 휠 R
    차체 상부 중앙 ─ 차동 바(Differential Bar, Z축 회전)
        └─ 양단 ─ 링크 로드 ─ 좌/우 로커 U점

차체에 연결되는 지점은 좌/우 로커 피벗 2개 + 차동 바 피벗 1개 = 총 3개.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

Point2 = Tuple[float, float]


# ---------------------------------------------------------------------------
# MISUMI 표준 부품 테이블 (misumi_parts.md 기준)
# ---------------------------------------------------------------------------
BEARINGS: Dict[int, Dict[str, float]] = {
    # 내경 : {OD, 폭, 정격 하중(N)}
    10: {"od": 26.0, "width": 8.0, "load": 2360.0, "name": "6000ZZ"},
    12: {"od": 28.0, "width": 8.0, "load": 2800.0, "name": "6001ZZ"},
    17: {"od": 35.0, "width": 10.0, "load": 4750.0, "name": "6003ZZ"},
    20: {"od": 42.0, "width": 12.0, "load": 6120.0, "name": "6004ZZ"},
}

BEARING_HOLDERS: Dict[int, Dict[str, float]] = {
    # 베어링 내경 : MISUMI BGRBB 베어링 홀더 세트 (라운드 플랜지, 더블 베어링, 스냅링 고정, S45C 사삼산화철)
    # 카탈로그 기호: L 전체 길이 / T 플랜지 두께 / H 플랜지 외경 / D 몸통 외경(g6, 판 구멍에 끼움)
    #   / pcd 볼트 원 (4 홀: 관통 d2 = hole, 카운터보어 d1 = cb × 깊이 H1 = cb_h)
    #   / l 끝면→베어링 거리 — kr.misumi-ec.com 2026-10-31 확인
    # 과수원 분진 → DD (접촉 고무 씰). 판 쪽은 볼트 탭 (tap = 탭 드릴경)
    20: {"name": "BGRBB6004DD-40", "L": 40.0, "T": 11.0, "H": 77.0, "D": 50.0, "pcd": 64.0,
         "bolt": "M6", "hole": 6.6, "cb": 11.0, "cb_h": 6.1, "tap": 5.0, "l": 3.95, "price": 43920.0},
    12: {"name": "BGRBB6001DD-25", "L": 25.0, "T": 8.0, "H": 52.0, "D": 34.0, "pcd": 42.0,
         "bolt": "M4", "hole": 4.5, "cb": 8.0, "cb_h": 4.1, "tap": 3.3, "l": 2.85,
         "price": 25050.0},   # ZZ 22,770 × DD 1.1
}

WHEELS: Dict[int, Dict[str, float]] = {
    # 직경 : {폭, 보어(액슬), 허용 하중(N), 종류}
    # UWRF 우레탄 (MISUMI) — 실내/평지용, 과수원에는 소형
    100: {"width": 30.0, "bore": 12.0, "load": 500.0, "type": "UWRF100"},
    125: {"width": 35.0, "bore": 16.0, "load": 700.0, "type": "UWRF125"},
    150: {"width": 40.0, "bore": 16.0, "load": 900.0, "type": "UWRF150"},
    # 250: Tente 250×50 가황 고무, Al 허브 (RS 787-2032, docs/drive-unit-candidates.md, 정격 1,000 kg 잠정).
    #   2026-11-06 사용자 결정: 허브 모터 대신 구동 유닛 + 휠. 구동 휠은 Ø25 키 보어 (또는 볼트 체결 키 허브
    #   어댑터, 구매 사양 drive_bore). 아이들러 (2WD 계산·cad_bogie_hub=False) 는 기본 볼베어링 보어 20
    #   (모델 6004ZZ ×2) + SFJ20 축 + SHF20 홀더 + PSCS20-12 칼라
    #   330: 13인치 4.10/3.50-6 — 더 큰 장애물, 프레임 높이 상향 필요
    # 2026-11-13: Tente 데이터시트 IEP250x50-Ø20 동하중 500 kg / 정하중 1,000 kg, 질량 2.37 kg (잠정, 조사 판독).
    #   이전 9,810 N 은 정하중이었다 → 구르는 휠 판정은 동하중 4,905 N 을 쓴다
    250: {"width": 50.0, "bore": 20.0, "drive_bore": 25.0, "load": 4905.0,
          "type": "Tente 250×50 rubber, Al hub (drive: keyed Ø25)"},
    330: {"width": 90.0, "bore": 20.0, "load": 2000.0, "type": "13in 4.10/3.50-6"},
}
# 피벗 재설계 P2 (2026-11-08, 잠정): 정격은 일반 카탈로그 기억값 (데이터시트·MISUMI 미확인, orchard-misumi-check 필요).
# 정하중 판정은 기본 정정격 C0 (동하중 ×3 의 정적 첨두이므로 s0 = C0 / P0, wheel_shaft_check 와 같은 방식)
ROCKER_TRB: Dict[str, float] = {"name": "32005X", "d": 25.0, "od": 47.0, "width": 15.0, "cr": 27000.0,
                                "c0": 34000.0, "y0": 0.8}       # 테이퍼 롤러 25×47×15, 정적 Y0 0.8
BOGIE_BEARING: Dict[str, float] = {"name": "6004ZZ", "d": 20.0, "od": 42.0, "width": 12.0, "cr": 9360.0,
                                   "c0": 5000.0}                # 깊은홈 볼, P0 = max(Fr, 0.6 Fr + 0.5 Fa)

# 구동 휠 정격 감액 (2026-11-07, 잠정): 캐스터 휠 정격 (4 km/h 평지, 비구동) 에서 구동·제동 접선력과 험지 횡력 몫으로 30 % 뺀다
WHEEL_DRIVE_DERATE = 0.30

# 휠축 베어링 (구동 유닛, 지지점마다 1 개): 6005-2RS 25×47×12. 정격은 일반 카탈로그 기억값 (잠정, 데이터시트 미확인)
WHEEL_BEARING: Dict[str, float] = {"name": "6005-2RS", "d": 25.0, "od": 47.0, "width": 12.0,
                                   "cr": 10100.0, "c0": 5850.0}

# 모터축 스프링 체결 브레이크 구매 사양 (C9, 2026-11-06 사용자 결정 2): 정적 토크 0.60 N·m ±10 %.
# 2026-11-08 (R14, 잠정): 감속비 32 (R7) 와 S11 한도 140 kg 에 맞춰 0.56~0.62 N·m (0.59 ±5 %) 로 다시 정함
# → 휠 17.9~23.3 N·m. 140 kg 창 17.4~23.6 N·m (drive_unit.brake_window_nm(limit_params())) 안.
# 사용 온도 전 범위, 길들이기 후, 수명 동안 이 범위 (입고 전수 측정, 정기 점검. 잠정: 품번 미선정)
MOTOR_BRAKE_MIN_NM = 0.56
MOTOR_BRAKE_MAX_NM = 0.62
DRIVE_RATIO = 32.0          # 2 단 유성 32:1 Neugart PLE060-032 (2026-11-08 R7, 잠정). drive_unit.DriveUnitParams.ratio 와 같음
DRIVE_EFF_BACK = 0.85       # 역구동 효율 (휠 → 모터). 브레이크 토크를 휠에서 키우는 쪽


# 구동 구성 (WBS C1): 구동 유닛이 달린 휠 위치. 2026-11-05 사용자 결정 6WD (design-targets-qa.md 4절).
# 코드 기본값은 기존 호환을 위해 전방 2WD 로 남기고, 6WD 는 for_drive("6WD") 또는 게이트 [cases.94kg] 로 평가한다.
DRIVE_CONFIGS: Dict[str, Tuple[str, ...]] = {
    "2WD": ("front",),
    "4WD": ("front", "rear"),
    "6WD": ("front", "mid", "rear"),
}
BASE_ROBOT_MASS_2WD_KG = 60.0     # 구동체 전방 2WD (허브 모터 시절 가정값, 잠정: 질량 시트 D8 전). 코드 기본값
# 구동부를 뺀 구동체 (6 휠 아이들러 기준): 2WD 60 − 전방 허브 모터 휠 2 × 4 kg (아이들러 대비 증가분 가정) = 52 kg (잠정)
BASE_CHASSIS_KG = 52.0
# 2026-11-08 통합 (잠정): enclosure.mass_summary() CAD 롤업 구동체 103.97 kg (구조 54.60 + 전장·배터리 26.46 (2026-11-09 10S6P) + 구동
# 유닛 6 × 3.82). 구동 유닛 뺀 몫 81.05 이 보강·주행부·전장을 모두 품으므로 reinforce_added_kg 는 0 으로 둔다.
# 2026-11-13 (잠정): 롤업 104.10 kg (구조 54.38 + 전장·배터리 26.81 + 구동 유닛 22.90) − 6 × 3.82 = 81.18. 11-08 이후 바뀐 것:
# 보기 축 머리 Ø25·안쪽 STW20 (CH-20), 하네스 2.6 kg, 접지 브레이드 0.25 kg, R2 확대 (보기 판·외측 판 포켓 −0.24 kg, 롤업은
# 판을 Al 2.70 으로 셈: 7075 2.81 로 보면 −0.25)
# 같은 날 롤업 밀도 보정: 보기 판·외측 판·피벗 클램프를 7075 2.81 로 셈 (enclosure.RHO_7075, +0.15) → 104.24 − 22.92 = 81.32
# 2026-11-13 휠 질량 Tente 데이터시트 2.37 kg (이전 어림 3.0, 6 × −0.63 = −3.78) → 롤업 100.46 − 22.92 = 77.54
# 2026-11-14 배터리 팩 항목 합 7.0 → 6.3, R15 로커 전방 암·상자 판 포켓 −0.72 → 롤업 99.05 − 22.92 = 76.13
BASE_CHASSIS_KG = 76.13
# 1차 (2026-11-19 범위 변경: 제초·운반·순찰, 팔은 2차 보관) 구동체에서 예초 장치·적재대·구동 유닛을 뺀 몫 (잠정):
# enclosure.mass_items(phase=1) CAD 롤업 96.33 (예초 장치·적재대 뺌) = 2차 구동체 99.05 − 팔 DC-DC (EL-01) 1.15 − 홀드업
# (EL-31) 1.10 − 팔 베이스 하네스 (H-C5·C6) 0.35 − J1 커버 0.115. J1 크로스멤버 2 본은 적재대 받침으로 자리만 옮겨 남는다.
# 96.33 − 6 × 3.82 = 73.41. for_drive(..., phase=1) 은 여기에 구동 유닛과 예초 장치·적재대 (weeder.weeder_kg + deck_kg) 를 더한다
PHASE1_BASE_CHASSIS_KG = 73.41
BRAKED_WHEELS = 6                # 스프링 체결 브레이크는 구동 구성과 무관하게 6 휠 모두 (C9 결정 6A, 확정)


@dataclass
class SuspensionParams:
    """Rocker-Bogie 서스펜션의 모든 설계 치수(mm) 및 하중 조건.

    기본값은 1000×800 프레임(HFS5-4040) 과수원 제초 로봇 기준.

    Attributes:
        robot_mass_kg: 서스펜션이 지지하는 전체 질량(kg).
        dynamic_factor: 충격/동하중 계수(정하중 대비 배율).
        wheel_d: 휠 직경(UWRF 시리즈: 100/125/150).
        x_front, x_mid, x_rear: 휠 접지점 X 좌표.
        z_rocker_pivot: 차체 측 로커 피벗 높이.
        z_bogie_pivot: 보기 피벗 높이(휠 축보다 높게).
        z_diff_bar: 차동 바 높이(프레임 상단 위).
        frame_half_w: 프레임 외측면까지의 Y 거리.
        plate_t: 로커/보기 플레이트 두께(Al 6061-T6).
        arm_w: 로커 전방 암 폭(측면도 상 높이). 면외 굽힘 판정 단면.
        link_w: 로커 후방·상방 암, 보기 암, 전방 포크 폭.
        diff_bar_half_len: 차동 바 중심→링크 연결점 거리(Y).
        rocker_shaft_d: 로커 피벗 축경 (SHF20 클램프·PSCS20 칼라 구간).
        rocker_journal_d: 로커 피벗 축 베어링 저널경 (6004ZZ 내경, 축경과 같음).
        bogie_shaft_d: 보기 피벗 축경.
        axle_d: 아이들러 스터브 액슬 축경 (SFJ20, 보기 판 바깥면 SHF20 홀더로 클램프).
    """

    # ---- 하중 조건 ----
    robot_mass_kg: float = 60.0   # 구동체 (CG 는 로커 피벗 중앙 X=0, Y=0 가정)
    dynamic_factor: float = 3.0
    # 팔 + 툴 (load_cases): J1 축 X=arm_mount_x, 팔 15 kg (J1 포함) CG 는 J1 축에서 arm_cg_reach,
    # 툴 3 kg 은 tool_reach (완전 전개, arm_check.tipover 와 같은 질량 분포)
    arm_mass_kg: float = 15.0
    tool_mass_kg: float = 3.0
    arm_mount_x: float = 300.0
    arm_cg_reach: float = 360.0
    tool_reach: float = 1050.0

    # ---- 휠 ----
    wheel_d: int = 250

    # ---- 측면도 좌표 (XZ) ----
    x_front: float = 450.0
    x_mid: float = 0.0
    x_rear: float = -450.0
    z_rocker_pivot: float = 300.0
    z_bogie_pivot: float = 200.0
    # 750 → 770 (C5·C9, 2026-11-06): 브레이크 상한 23.3 N·m 의 비상정지에서 차동 경로 2.43 (6001 베어링·핀) 미달.
    # 링크 힘 = 차체 모멘트 / (2 × 상방 암) 이라 상방 암 450 → 470 (+4.4 %) 으로 바·링크·핀·베어링·크로스멤버 하중이 같이 준다.
    # BGRBB6001 보다 큰 홀더는 카탈로그 치수를 확인하지 못했고, BGRBB6004 + Ø20 핀은 홀더 몸통이 포스트 베이스 판과 겹친다
    # 770 → 782 (C5·C9, 2026-11-07, 잠정): 팔 34.69 kg · CG 223.3 에서 차동 경로 2.495 (6001 베어링), 크로스멤버 2.52,
    # 핀 2.51 로 다시 경계. 상방 암 470 → 482 (+2.6 %) 로 링크 힘이 같은 비율로 줄어 세 항목이 함께 2.55 이상.
    # 큰 베어링 홀더 (6201 급) 는 MISUMI 치수 미확인, 핀 재질 상향은 핀만 고치고 베어링·크로스멤버는 못 고친다.
    # 질량 +0.03 kg (포스트 기둥), 상방 암 판 +12. 홀더 윗면 782.5 → 794.5 (팔 KR 금지 구역 쪽은 arm 담당)
    z_diff_bar: float = 782.0

    # ---- 프레임 / 횡방향 (Y) ----
    frame_half_w: float = 400.0   # 프레임 외측면
    frame_len: float = 1000.0
    frame_profile: float = 40.0   # HFS5-4040
    # 하단 레일 중심 310: HFS5-4040 은 한 면에 홈 2줄(중심 ±10) → 아래 홈(Z 300)이 로커 피벗 높이
    z_frame_low_rail: float = 310.0
    z_frame_top_rail: float = 700.0
    hfs5_slot_offset: float = 10.0   # HFS5-4040 홈 2줄: 면 중심 ±10, T너트 M3~M5 (HNTT5)
    # 로커 피벗 지지: MISUMI SHF20 플랜지형 샤프트 홀더 (주조품 AC7A)
    # 카탈로그 L60 / T20(축방향 전체) / t8(플랜지) / H37 / A34 / L1 48 / d Ø7 / 클램프 M5
    # 홀 Ø7 은 M6 용이지만 시리즈 5 홈에는 M5 까지라 M5 + 와셔 + HNTT5-5 로 체결
    shf_flange_t: float = 8.0     # 플랜지 두께 t
    shf_boss_len: float = 12.0    # 보스 = T − t (T 20 이 축방향 전체 길이)
    shf_flange_w: float = 60.0    # L
    shf_hole_pitch: float = 48.0  # L1
    shf_hole_d: float = 7.0       # d
    shf_boss_d: float = 34.0      # A
    shf_flange_h: float = 34.0    # A (플랜지 높이, 단순화: 사각+필렛)
    collar_od: float = 40.0       # PSCS20-12 세트 칼라 (슬릿, 내경 20 / 외경 40 / 폭 12)
    collar_w: float = 12.0
    bogie_collar_od: float = 30.0  # PSCS12-10 세트 칼라 (보기 축 바깥 끝 빠짐 방지, 내경 12 / 외경 30 / 폭 10)
    bogie_collar_w: float = 10.0
    # STWN12 축용 C형 스냅링 (차동 핀 위, JIS B 2804): 두께 1, 홈 지름 11.5 · 폭 1.15, 홈-핀 끝 최소 1.5, 링 폭 약 2.1
    diff_ring_t: float = 1.0
    diff_ring_groove_d: float = 11.5
    diff_ring_groove_w: float = 1.15
    diff_ring_b: float = 2.1
    block_gap: float = 2.0        # SHF20 보스 끝 - 로커 베어링 홀더 플랜지 간극 (내륜 스페이서)
    # 로커-보기 플레이트 간격: 보기 홀더(BGRBB6001, 판 바깥면 플랜지) 몸통이 판 안쪽으로 5 돌출 + 간극 3
    plate_gap: float = 8.0
    # 보기 플레이트-휠 내측면 간격. 휠 폭 80 → 50 (Tente 250×50, 2026-11-06) 에서 휠 중심 Y 529 (트랙 1,058) 와
    # 외측 판 Y 579~591 (전폭 1,182) 을 그대로 두려고 24 → 39, 포크 간격 10 → 25. 구동 유닛 구성에서는 이 틈에
    # 휠축 베어링 하우징 플랜지 (6) 와 축 스페이서가 들어간다. 아이들러 구성은 SHF20 홀더 T20 + 내륜 스페이서 19
    wheel_gap: float = 39.0
    idler_washer_t: float = 2.0   # 아이들러 휠 외측 와셔 (Ø20/Ø28, 칼라가 베어링 외륜에 닿지 않게)
    fork_gap: float = 25.0        # 휠 측면 ↔ 내측·외측 포크 (보기 외측 판) 간격

    # ---- 단면 ----
    plate_t: float = 12.0
    # 면외 굽힘 안전율 확보. 70→75 (C1): 6WD 94 kg 에서 2.47 미달.
    # 75→100 (C5, 2026-11-06): 실질량 (팔 32 kg, 구동체 83.4 kg) 에서 1.96 미달. 면외 단면계수는 폭에 비례하고,
    # 판 두께를 키우면 Y 적층이 바뀌어 전폭 1,182 를 넘는다
    # 100→103 (C5, 2026-11-07, 잠정): 팔 34.69 kg · 구동체 85.32 에서 2.49 미달 → 2.55 이상 (+2 %). 판 2 장 +0.15 kg
    arm_w: float = 103.0
    # 로커 후방·상방 암, 보기, 포크는 75 유지: 전방 암만 넓혀 질량 증가를 줄인다 (상방 암은 차동 경로 diff_rocker_upright 로 판정)
    link_w: float = 75.0
    # 전방 내측·외측 포크: 휠축 베어링을 휠 양쪽에서 지지 (로커 전방 암과 평행한 짧은 암)
    fork_len: float = 185.0       # 축(F) → 스탠드오프(로커 피벗 방향), 타이어 반경 125 밖·경량화 홀 사이
    # 포크 스탠드오프 (Al 6061, M10 관통): 길이 100 기둥이 포크 F→S 지렛대 짝힘을 굽힘으로 받는다.
    # Ø20 · ±20 은 기둥 굽힘 0.88 로 미달이었다 (C4, 2026-11-06) → Ø30 · ±30, 포크 S 끝 보스 Ø100 (스탠드오프가 판 안에)
    standoff_d: float = 30.0
    # 스탠드오프 2 개 (포크 암 수직 ±30): 볼트 1 개면 포크가 그 둘레로 돌아 축을 받치지 못한다 (C1)
    fork_standoff_dy: float = 30.0
    fork_s_boss_d: float = 100.0  # 포크 S 끝 보스 지름 (로커 전방 암 폭 100 과 같음)
    # 로커 전방 암 경량화 홀 위치 (P→F 비율, 지름 0.45·arm_w). 0.3 은 순단면 면외 안전율 미달로 뺌 (C1).
    # 0.5 는 두 판 상자 스탠드오프 (P 에서 240) 자리라 뺌 (M1, 2026-11-08)
    # 2026-11-14 R15 (잠정): 0.7 (Ø46) 은 전방 암 포켓 (rocker_front_pocket) 이 덮으므로 뺌 (포켓 시작 쪽에 2 mm 조각이 남음)
    rocker_lighten_s: Tuple[float, ...] = ()
    # ---- 로커 전방 암 두 판 상자 (M1, 2026-11-08, 잠정; docs/mass-reduction.md 2절, docs/fea-report.md 5절) ----
    # 내측 포크를 P 까지 늘린 상자 판 (Al 6061-T6 12t, 폭 box_w, Y = 내측 포크 467~479) 을 로커 판 (433~445) 과
    # Ø30 스탠드오프 + M10 으로 묶는다 (P 에서 암 중심선을 따라 box_standoff_s). 판 중심 간격 34.
    # 면외 굽힘은 두 판의 축력 짝힘, 비틀림 (휠 중심이 판에서 Y 90 바깥) 은 두 판의 면내 전단 짝힘으로 받는다.
    # P 끝: 상자 판에 6004ZZ 를 압입해 연장한 로커 축에 얹는다 (box_p_bearing). 상자 판이 P 에서 지지되지 않으면
    # 상자 짝힘이 마지막 스탠드오프에서 로커 판 하나로 돌아와 홀더 플랜지 끝 (FEA 최대 자리) 응력이 줄지 않는다
    rocker_box: bool = True
    box_w: float = 75.0
    box_standoff_s: Tuple[float, ...] = (90.0, 165.0, 240.0)
    box_p_boss_d: float = 90.0
    box_p_bearing: bool = True
    box_bearing_d: int = 20               # 상자 판 P 베어링 6004ZZ (내경 = 로커 축경)

    # ---- 차동 ----
    # 링크 로드는 X(전후) 방향으로 배치: 바 끝단의 원호 운동에서 Y 변위는
    # 2차 미소량이 되어 로드엔드(볼조인트)로 흡수된다.
    # 바 반길이 = 로커 플레이트 중심 Y (유도), 바 피벗 X = 로커 피벗 X - 링크 길이
    diff_link_len: float = 150.0
    diff_bar_w: float = 30.0      # 바 끝단 폭 (스윙 간격 기준, 기존 값 유지)
    diff_bar_t: float = 12.0
    diff_bar_root_w: float = 80.0  # 바 중앙 폭: 끝단 30 → 중앙 80 테이퍼 (C5, 굽힘 모멘트가 중앙 최대, 패드 Ø80 안. 52 에서 변경)
    # 중앙 패드 지름. 58 (홀더 H52 + 6) → 80: 홀더 구멍 Ø34 옆 살이 12 → 23 (제동 케이스 C5, 2026-11-06)
    diff_pad_d: float = 80.0
    # 홀더 플랜지 자리파기 깊이 (바 윗면, Ø53). 1.5 면 베어링 쌍 중심이 바 중면과 같은 높이 → 두 베어링이 반씩 받음 (C5)
    diff_holder_recess: float = 1.5
    link_rod_d: float = 8.0
    link_rod_yield: float = 345.0     # 링크 로드 재질 미정 → S45C 상당 σy 345 가정 (잠정)
    # 로드엔드 M8 볼트 10.9 급 (σy 940). 8.8 급은 제동 케이스에서 2.35 로 미달 (C5, 2026-11-06, 잠정: Q7 체결 지정 전)
    rod_bolt_yield: float = 940.0
    # 링크 양 끝 (C5, 2026-11-06, 잠정: 품번 미확정).
    # 로커 쪽: 로드엔드 PHS8 상당을 로커 판 안쪽 면에 M8 볼트 + 와셔 1 로 단다. 볼이 판 밖에 있어 볼트는 외팔 굽힘.
    #   볼 중심이 판 중면에서 Y 로 13 떨어져 상방 암에 비틀림 F × 13 이 걸린다 (작음, diff_rocker_upright 에 포함).
    # 바 쪽: 바 끝 구멍에 구면 베어링 GE8E (d8 D16 B8 C5) 를 넣고 링크 끝 클레비스 (귀 t5) 가 바를 위아래로 낀다.
    #   볼 중심이 바 중면이라 링크 힘이 바·핀에 모멘트를 만들지 않는다. 로드엔드를 바 위에 얹으면
    #   핀·베어링 하중 높이가 13 올라가 diff_pin, diff_bearing 이 2.5 아래로 떨어진다.
    rod_end_arm: float = 7.0          # 로커 쪽 로드엔드 볼 중심 → 로커 판 안쪽 면 (볼 폭 12/2 + 와셔 1)
    rod_end_ball_d: float = 15.875    # PHS8 상당 볼 지름 (잠정)
    rod_end_ball_w: float = 12.0      # 볼 폭
    rod_end_house_d: float = 24.0     # 하우징 외경
    rod_end_house_w: float = 9.0      # 하우징 폭
    diff_eye_d: float = 16.0          # GE8E 외경 = 바 끝 구멍 (H7)
    diff_eye_c: float = 5.0           # GE8E 외륜 폭
    diff_eye_b: float = 8.0           # GE8E 내륜 폭
    diff_eye_dk: float = 13.0         # GE8E 내륜 구면 지름
    clevis_ear_t: float = 5.0         # 클레비스 귀 두께 (S45C 가공, 잠정)
    clevis_gap: float = 2.5           # 바 면 → 귀 간극 (링크 기울기 ±6° 에서 귀 끝 1.3 이동)
    clevis_reach: float = 24.0        # 핀 → 클레비스 요크 (바 끝 반지름 15 + 간극)
    clevis_pin_yield: float = 940.0   # 클레비스 핀 M8 볼트 10.9 급 (잠정)
    diff_post_yield: float = 276.0    # 포스트 Al 6061-T6 가정 (잠정)
    # 핀 Ø12: 포스트에 압입하는 강 핀. Al 일체 핀은 1.71 로 미달 (C5, 2026-11-06, 잠정).
    # S45C 조질 (σy 490) → SCM440 조질 (σy 785, JIS G 4053 조질 하한 835 보다 낮게 잡음) (M2, 2026-11-08, 잠정):
    # FEA 기둥 끝 접합 모서리 응력 집중으로 S45C 는 1.89 (C7 미달)
    diff_pin_yield: float = 785.0
    # 포스트 베이스 판: Y 폭 120, 볼트 Y ±50 (60, ±22 에서 넓힘) → 크로스멤버 하중점이 지지점 쪽으로 (C5, 2026-11-06)
    diff_base_w: float = 120.0
    diff_base_bolt_y: float = 50.0
    # 안쪽 볼트 쌍 Y ±25 (2026-11-06, 차동 바 770 으로 올리며 포스트 T너트 지렛대가 30 → 50 으로 늘어 M5 ×4 → ×8). 0 이면 없음
    diff_base_bolt_y_inner: float = 25.0
    diff_slope_deg: float = 15.0      # 경사 하중 (S6, S8 15°)
    diff_travel_deg: float = 15.0     # 로커 스윙: 링크 기울기 계산 (test_differential 범위와 같음)
    # 하중 높이: 구동체 CG 는 arm_check.tipover 의 base_cg_z 450 (어림, 보수). F11 배치 (enclosure.mass_summary,
    # 2026-11-07, 잠정) 의 CAD 값은 전장 포함 약 297, 전장 없이 244 로 이보다 낮다. 전장·배터리 질량 (약 28 kg) 이
    # 구동체 가정 85.52 kg 에 없었다. 2026-11-08 통합으로 게이트 구동체가 CAD 롤업 103.97 kg (전장 포함, CG Z 291) 이
    # 됐지만, 횡경사·제동 하중 이동에 보수적인 450 을 그대로 둔다 (잠정).
    # 팔·툴 CG 는 J2 축 높이 958 (transport_check.J2_ORIGIN, 수평 전개 기준)
    body_cg_z: float = 450.0
    arm_cg_z: float = 958.0
    # 구동체 CG X·Y (2026-11-08, 잠정): enclosure 롤업 (−18, 1, 292) 의 X·Y. Z 는 위 body_cg_z 450 (보수) 그대로.
    # 2026-11-09 10S6P 로 롤업 X 는 −23.8 로 뒤로 갔다 (권장 −30 쪽). −18 은 그보다 보수 쪽이라 그대로 둔다.
    # 이전 가정은 (0, 0). 질량에 따라 바뀌므로 F11 배치·실측으로 확정 (docs/drive-sim.md 는 −30 을 권장)
    body_cg_x: float = -18.0
    body_cg_y: float = 1.0
    # 운반 자세 T3 (뒤로 접기, 주행은 T3 만 허용, docs/drive-sim.md): 팔 + 툴 CG (X, Y, Z). load_cases "transport".
    # 이전 운반 케이스 (팔·툴 CG 를 J1 축 X arm_mount_x, Z arm_cg_z 에 둔 가정, 구동체 CG 0) 는 "transport_j1" 로 남겨
    # 두 케이스 중 나쁜 쪽으로 판정한다 (보수 포락)
    transport_arm_cg: Tuple[float, float, float] = (106.0, -17.0, 1073.0)

    # ---- 축 ----
    rocker_shaft_d: int = 20      # SHF20·PSCS20 + 6004ZZ. 직선축 Ø20 (아래 재질)
    # 로커 피벗 축 재질 항복 (MPa). SFJ20 (SUJ2) 를 SUS304 σy 205 로 보수적으로 보던 것을 → 가공 축 SCM440 조질
    # σy 785 (M2 차동 핀과 같은 값, JIS 조질 하한 835 보다 낮게) 로 (2026-11-08, 잠정): 상자 판 P 베어링 (M1) 으로
    # 축이 94 로 길어져 어차피 가공 축이고, S11 한도 140 kg 에서 게이트 식 2.37 < 2.5. 롤 모멘트는 pivot_overhang 참고
    rocker_shaft_yield: float = 785.0
    rocker_journal_d: int = 20    # 이전 구조 (BGRBB6004) 값. drive_unit.rocker_obstacles 가 아직 홀더 외형으로 씀 (P2 부품은 그 안)
    # ---- 피벗 재설계 P2 (2026-11-08, 잠정; docs/rocker-bogie-suspension.md "피벗 재설계 P2") ----
    # 로커 피벗: 레일을 아래에서 감싸는 피벗 클램프 (7075-T651, 바깥 면 웹 + 레일 아랫면 받침 + 안쪽 면 립) 에
    #   단붙이 고정 축 (SCM440 조질: 머리 Ø36 × 8 | 뿌리 Ø32 | 저널 Ø25) 을 압입. 로커는 테이퍼 롤러 베어링 32005X 한 쌍
    #   (배면 조합, 컵은 로커 판·바깥 판 구멍에 압입) 으로 축에 얹고 축 끝 KM5 너트로 예압.
    #   수직력·롤 모멘트·요 모멘트·횡력은 클램프 ↔ 레일 접촉으로 넘기고 T너트는 현가 매달림만 받는다
    pivot_web_t: float = 28.0             # 클램프 웹 (Y 400 → 428): 안쪽 층 8 (바닥 받침과 한 몸) + 바깥 층 20 (멈춤 면·보스)
    pivot_web_in_t: float = 8.0
    pivot_clamp_x: float = 60.0           # 클램프 X 반길이
    pivot_clamp_z_bot: float = -22.0      # 받침 아랫면 (P 기준, Z 278)
    pivot_seat_t: float = 12.0            # 레일 아랫면 받침 두께 (Z 278 → 290)
    pivot_lip_y: float = 8.0              # 안쪽 립 두께 (Y 352 → 360)
    pivot_lip_h: float = 8.0              # 립 높이 (레일 아랫면 위 Z 290 → 298)
    pivot_boss_d: float = 64.0            # 바깥 층 축 보스
    pivot_clamp_yield: float = 460.0      # 7075-T651 보수 값 (fea_core.AL7075_T651)
    pivot_tnut_x: Tuple[float, ...] = (25.0, 52.0)   # 웹 M5 + HNTT5-5: X ±25·±52, 홈 2 줄 (Z 300·320) → 피벗당 8
    spindle_d: float = 25.0               # 저널 (32005X 내경)
    spindle_root_d: float = 32.0          # 클램프 안 뿌리 (Y 408 → 430)
    spindle_head_d: float = 36.0          # 머리 (안쪽 층 Y 400 → 408, 빠짐 방지)
    spindle_bore: float = 10.0            # 중공 Ø10 (건드릴, 잠정)
    spindle_yield: float = 785.0          # SCM440 조질 (rocker_shaft_yield 와 같은 값)
    spindle_nut_w: float = 8.0            # KM5 (M25×1.5) 7 + MB5 와셔 1
    # 현가 한쪽 질량 (매달림 케이스, T너트): 구동 유닛 3 × 4.92 + 휠 3 + 판·축·베어링 (어림, 잠정). 무게중심은
    # 로커 판 중면에 둔다 (구동 유닛 모터가 차체 쪽으로 들어와 실제 Y 는 약 421, 보수)
    susp_side_kg: float = 31.0
    # 보기 피벗: 축 Ø20 (SCM440 조질, 중공 Ø10) 을 로커 판과 바깥 판 (상자 판을 B 까지 늘린 것) 에 압입 (양쪽 고정),
    #   보기는 보기 판 (안쪽) 과 보기 외측 판 (바깥) 의 6004ZZ 두 개 (간격 124) 로 축에 얹는다
    bogie_shaft_d: int = 20
    bogie_shaft_bore: float = 10.0
    bogie_shaft_yield: float = 785.0
    # 보기 축 축방향 고정 (2026-11-13 W3-c, `잠정`): 바깥 끝 STW20 홈은 축 끝까지 살이 1 mm 미만이라 (전폭 끝 Y 591 에 묶임)
    # 바깥 끝을 머리 (Ø25 × 2, 6004 내륜 어깨 da 23.2~27.2 안) 로 바꾸고, 홈은 로커 판 안쪽 면 (Y 433) 으로 옮긴다.
    # 축을 바깥에서 끼워 머리가 바깥 6004 내륜 → 스페이서 관 → 바깥 판을 누르고, 안쪽 STW20 이 로커 판 안쪽 면을 받는다
    # (머리 ↔ 멈춤링 사이에 적층 전체가 갇힘). 홈 (JIS B 2804 d20: 홈 Ø19.0 × 1.35, 축 끝까지 n ≥ 1.5, MISUMI 확인 전) 바깥
    # 살 2.15. 축은 안쪽으로 3.5 길어진다 (Y 429.5, 차체 측면 Y 400 과 29.5)
    bogie_shaft_head_d: float = 25.0
    bogie_shaft_head_t: float = 2.0
    bogie_ring_groove_d: float = 19.0
    bogie_ring_groove_w: float = 1.35
    bogie_ring_land: float = 2.15
    bogie_ring_t: float = 1.2
    bogie_bearing_d: int = 20             # 6004ZZ
    bogie_outer_boss_d: float = 70.0      # 보기 외측 판 B 보스
    # 바깥 판 후방 암 (상자 판을 P → B 로 늘림, M1 의 거울): 폭, B 보스, 스탠드오프 (P 에서 P→B 를 따라)
    box_rear_w: float = 44.0
    box_b_boss_d: float = 80.0
    box_rear_standoff_s: Tuple[float, ...] = (42.0, 116.0)
    # 선회 하중 (S9 제자리 선회, 운반 자세): 중간 축 기준 스키드, 앞·뒤 휠 횡 마찰 μ (traction_check 와 같은 μ 0.6)
    turn_mu: float = 0.6
    pivot_slope_deg: float = 15.0         # 횡경사 정지·주행 (S6·S8 15°)
    axle_d: int = 20              # 아이들러 스터브 액슬 SFJ20 (SHF20·PSCS20-12 는 로커 피벗과 공용)
    # ---- 휠축 (구동 유닛 안 (a), 2026-11-06 사용자 결정, docs/drive-unit-design.md 5·6절) ----
    # 휠마다 회전 휠축: 바깥 지지 (외측 포크·보기 외측 판) 와 안쪽 지지 (내측 포크·보기 판) 의 6005-2RS 에서 돈다.
    # 휠은 평행 키로 축에 물리고, 기어드 모터 (어댑터 링) 는 안쪽 판 (로커 판·보기 판) 안쪽 면에 볼트 체결, 조 커플링으로 축 끝에.
    # 안쪽 베어링이 고정 측 (축방향 하중 전부), 바깥은 자유 측 (잠정)
    wheel_shaft_d: float = 25.0           # S45C 조질. Ø20 (키홈 단면 16.5) 은 항복 2.19 로 미달 (drive_unit 6절)
    wheel_shaft_yield: float = 490.0      # diff_pin_yield 와 같은 S45C 조질 가정 (잠정)
    wheel_shaft_uts: float = 690.0
    wheel_key_b: float = 8.0              # 평행 키 8×7 (JIS B 1301: 축 홈 t1 4.0, 허브 홈 t2 3.3)
    wheel_key_t1: float = 4.0
    wheel_key_t2: float = 3.3
    wheel_key_len: float = 30.0
    wheel_key_yield: float = 345.0        # 키 재 S45C 생재
    wheel_hub_yield: float = 435.0        # 휠 키 허브 어댑터 7075-T6 (2026-11-08 R4, SS400 245 → 7075 보수값 435, 잠정)
    wheel_shaft_bore: float = 10.0        # 휠축 중공 Ø10 건드릴 (2026-11-08 R6, 잠정). 0 이면 속찬 축
    wheel_shaft_kf: float = 2.0           # 엔드밀 키홈 굽힘 피로 노치 계수 (일반값)
    wheel_life_fw: float = 1.5            # 베어링 수명·축 피로 하중 계수 (험지 충격, 일반 범위 1.2~2)
    # 베어링 하우징 (강, 잠정): 몸통 Ø60 이 판 구멍 (H7) 에 끼고, 휠 쪽 면에 플랜지 Ø80 × 6, M5 ×4 @ P.C.D. 70.
    # 베어링 자리 Ø47, 립 (구멍 Ø38, 두께 3) 이 외륜을 한쪽에서 받는다. 바깥 하우징은 립이 바깥 (축 끝 Y ≤ 591),
    # 안쪽 하우징은 립이 차체 쪽 + 휠 쪽 구멍용 C형 멈춤링 (고정 측)
    wb_body_d: float = 60.0
    wb_flange_d: float = 80.0
    wb_flange_t: float = 6.0
    wb_lip_d: float = 38.0
    wb_lip_t: float = 3.0
    wb_bolt_pcd: float = 70.0             # M5 ×4: 판 탭 (Ø4.2) 또는 관통 (Ø5.5, 보기 판은 어댑터 링까지 관통 볼트)
    wheel_spacer_d: float = 32.0          # 축 스페이서 (베어링 내륜 ↔ 휠 허브), 내경 25
    # 휠축 축 끝 (어댑터 링 안 커플링에 들어가는 길이), 커플링 외형
    wheel_shaft_in: float = 18.0
    coupling_d: float = 50.0              # 조 커플링 외형 (잠정, 품번 미선정: 링 안지름 58 안)
    # ---- 구동 유닛 외형 (잠정: 품번 미선정, 60 각 BLDC 200 W + 2 단 유성 30:1 + 일체 브레이크) ----
    # 안쪽 판 안쪽 면 (장착면) 에서 차체 쪽으로: 어댑터 링 Ø80 × 40 (커플링 내장, M5 ×4 @ P.C.D. 70) |
    # 감속기 플랜지 60 각 × 10 | 감속기 몸통 Ø60 × 65 | 모터 + 브레이크 60 각 (모서리 R5) × 150 | 커넥터 Ø20 × 15
    drive_ring_d: float = 80.0
    drive_ring_bore: float = 58.0
    drive_ring_len: float = 40.0
    drive_box: float = 60.0
    drive_box_r: float = 5.0
    drive_gear_flange_t: float = 10.0
    drive_gear_len: float = 65.0
    drive_motor_len: float = 150.0
    drive_conn_d: float = 20.0
    drive_conn_len: float = 15.0
    drive_out_d: float = 14.0             # 감속기 출력축 Ø14 키 (일반값)
    # 휠축 베어링 자리 보스 (포크·보기 판·보기 외측 판의 휠 자리): 하우징 탭 P.C.D. 70 + 살 (잠정)
    wheel_seat_boss_d: float = 90.0
    # CAD 의 보기 휠: True 면 구동 유닛 + 보기 외측 판 (6WD, 2026-11-05 결정), False 면 SFJ20 아이들러.
    # 계산의 drive_config 기본값 (2WD) 과는 별개다. 계산은 6WD 를 for_drive("6WD") 로 본다
    cad_drive_unit: bool = True
    # ---- 스윙 멈춤 (C4-drive-envelope, 2026-11-06) ----
    # 구동 유닛이 하단 레일·하단 크로스멤버 밑을 지난다. 로커 ±15° 에서 전방 유닛과 레일 간격이 10 mm 미만이고,
    # 로커 + 보기 동시 회전에서 후방 유닛이 레일·크로스멤버에 닿는다. 그래서:
    #   로커 멈춤 ±14°: 로커 판에 압입한 핀 Ø10 (P 에서 60) 이 피벗 스토퍼 블록 아랫면에 닿는다 (전방 유닛 ≥ 10 mm)
    #   보기 멈춤 −15°~+15°: 보기 판에 압입한 핀 Ø10 (B 에서 50) 이 로커 판의 원호 홈 끝에 닿는다
    #     (+는 중간 휠 위로. +15° 에서 중간 유닛 어댑터 링 ↔ 로커 판 아랫변 약 12 mm)
    #   후방 범프 멈춤: 하단 레일 바깥 면 (X −500~−440) 의 브래킷 + 우레탄 패드가 후방 유닛 어댑터 링 윗면을 받는다.
    #     로커와 보기가 같은 쪽으로 돌아 후방 휠이 차체 대비 약 113 mm 넘게 오르면 닿는다 (S7 100 mm 턱은 그 아래)
    rocker_stop_deg: float = 14.0
    bogie_stop_up_deg: float = 15.0       # 중간 휠 위 (보기 + 방향)
    bogie_stop_down_deg: float = 15.0     # 후방 휠 위 (보기 − 방향)
    stop_pin_r_rocker: float = 60.0
    # 보기 멈춤 핀 r 50 · 12° → 40 · 18° (P2, 2026-11-08): 로커 판 원호 홈 끝이 후방 암 아래 모서리에 가까워 (살 9)
    # FEA rocker_rear 의 최대 자리였다 (140 kg 2.31). 홈을 암 중심선 쪽으로 옮겨 살 18 → 2.96. 보기 판 핀 구멍 살은 9
    stop_pin_r_bogie: float = 40.0
    stop_pin_ang_bogie: float = 18.0      # B 에서 본 보기 핀 방위 (deg, X 기준 반시계, 평지 자세)
    swing_pin_d: float = 10.0
    bump_x: Tuple[float, float] = (-500.0, -440.0)
    bump_z: float = 278.0                 # 패드 아랫면 Z (어댑터 링 윗면이 닿는 높이)
    bump_pad_t: float = 6.0
    bump_y: Tuple[float, float] = (423.0, 450.0)   # 패드·다리 Y (감속기 플랜지 Y 413 과 10, 보기 판 453 과 3)
    # 보기 외측 판 (보기 판과 같은 V 외형, 외측 포크 자리 y_fork_in): 스탠드오프 2 개를 B 에서 양 팔 위로 60 에 둔다.
    # M·R 하중의 B 둘레 모멘트가 거의 상쇄되어 스탠드오프는 주로 전단을 받는다 (전방 포크는 지렛대 짝힘)
    # (중간 쪽, 후방 쪽) B 에서 거리. 중간 쪽 60 → 90 (P2, 2026-11-08): 바깥 판 후방 암 (Y 467~479) 이 B→P 방향으로
    # 지나가므로 보기 +15° 에서 스탠드오프가 그 암을 피하게 (암 폭 44 에서 약 7). 더 멀면 중간 휠 (반지름 125) 과 닿는다
    bogie_standoff_s: Tuple[float, float] = (90.0, 60.0)
    # Al 6061 (길이 116 = R3 스페이서 층 포함, 양단 고정 굽힘). 보기 판 FEA (7075 10t, 140 kg, 2026-11-08): 접합 원 둘레
    # (붙인 모델의 특이, fea_cases.standoff_junction_zone) 를 빼면 Ø25 로 3.35 → 그대로 둔다
    bogie_standoff_d: float = 25.0
    # 보기 외측 판 팔 폭: 면내 굽힘 σ 약 10 MPa, 횡력 0.5 N 을 혼자 받아도 면외 σ 약 80 MPa (참고, 판정 항목 아님).
    # 75 → 50 으로 판 하나 1.25 → 0.90 kg
    bogie_outer_w: float = 50.0
    # 보기 판·보기 외측 판 6061 12t → 7075-T651 10t (R3, 2026-11-08, 잠정). Y 적층 (층 두께 plate_t 12) 과 전폭
    # 1,182 는 그대로: 판은 층의 바깥쪽 10 (보기 판 455~465, 외측 판 581~591), 안쪽 2 는 휠 자리 Al 스페이서
    # (Ø80/Ø60, M5 ×4 관통: 보기 판은 어댑터 링 ↔ 판, 외측 판은 하우징 플랜지 ↔ 판). 하우징 몸통 12 는 스페이서 + 판을 지난다.
    # σy 460 은 fea_core.AL7075_T651 과 같은 보수 값 (makeitfrom 503). 7075 는 응력 부식 → 아노다이징
    bogie_plate_t: float = 10.0
    bogie_plate_spacer_t: float = 2.0
    bogie_yield_mpa: float = 460.0
    bogie_density_g_cm3: float = 2.81
    # ---- 경량화 포켓 (R1 로커 판 상방·후방 암, R2 보기 판·외측 판, 2026-11-08, R2 확대 2026-11-13, 잠정) ----
    # 암 중심선 위 관통 슬롯 (끝 반원), 양쪽 살 pocket_web, 포켓 사이 리브 pocket_rib. 구간은 암 시작점에서 거리 (mm).
    # 전방 암 (면외 FEA 판정 단면) 과 포크·상자 판은 제외. 구간 끝은 멈춤 핀·원호 홈·스탠드오프·보스에서 10 이상
    pocket_web: float = 20.0              # 75 폭 암 → 포켓 폭 35
    pocket_rib: float = 15.0
    # 상방 암: 굽힘 모멘트가 P 에서 최대라 뿌리 쪽은 남긴다. (62, 430) ×3 은 FEA rocker_upright 2.17 (140 kg) 로 미달
    rocker_up_pocket: Tuple[float, float] = (170.0, 432.0)   # P → U (상방 암 482, U 보스 Ø75)
    rocker_up_pocket_n: int = 2
    # 후방 암: 포켓 없음 (n 0). FEA rocker_rear (2026-11-08) 에서 후방 암 뿌리가 포켓과 무관하게 0.59~0.77 (보기 하중의 휠 선
    # 편심·횡력 모멘트, docs/fea-report.md) 라 더 깎지 않는다
    rocker_rear_pocket: Tuple[float, float] = (76.0, 180.0)  # P → B (후방 암 246: P 멈춤 핀 r 60, B 원호 홈 r 56)
    rocker_rear_pocket_n: int = 0
    # 2026-11-14 R15 (잠정): 전방 암 (P → F) 포켓. P2 (두 판 상자 P 베어링·후방 암 상자) 뒤 rocker_out 5.44, rocker_brake 6.65
    # (140 kg) 로 여유가 생겨 R1 에서 뺐던 전방 암에도 판다. 구간마다 포켓 1 개 (끝 반원, 폭 arm_w − 2 × 살), 구간 끝은
    # 상자 스탠드오프 Ø30 (P 에서 90·165·240)·포크 스탠드오프 Ø30 (S ± 30)·F 어댑터 링 Ø80 에서 10 이상. 빈 튜플이면 없음
    # (317, 433): 시작은 포크 스탠드오프 면과 11, 끝은 어댑터 링 Ø80 과 10. 이전 경량화 홀 0.7 (Ø46) 자리를 덮는다.
    # FEA (140 kg): rocker_out 은 P 쪽 최대 (5.46) 그대로 — 로커 판 포켓만으로는 바뀌지 않음
    rocker_front_pocket: Tuple[Tuple[float, float], ...] = ((317.0, 433.0),)
    rocker_front_pocket_web: float = 10.0     # 103 폭 전방 암 → 포켓 폭 83 (보기 외측 판 R2 살 9~10 과 같은 급)
    # 2026-11-14 R15 (잠정): 바깥 판 (상자 판, fork_in) 전방 암 포켓. 같은 규칙 (F 하우징 플랜지 Ø80, S 스탠드오프에서 10 이상)
    # (338, 433): S 보스 Ø100 과 바 가장자리가 만나는 오목 모서리 (P 에서 약 331, 필렛 없음) 를 피해서 시작. 312 에서 시작하면
    # 그 모서리가 특이점 (살 12: 6 / 3 / 2 mm 메시 3.52 / 3.20 / 2.90, 살 15: 4.09 / 3.58 / 3.26) 이라 버림.
    # (338, 433) 살 10: rocker_out 3.86 / 3.85 / 3.82 (수렴, 최대는 포켓 시작 반원 끝 바깥 면)
    box_pocket: Tuple[Tuple[float, float], ...] = ((338.0, 433.0),)
    box_pocket_web: float = 10.0              # 75 폭 → 포켓 폭 55
    # R2 확대 (2026-11-13 W3-d, 잠정): S11 140 kg 여유를 되찾으려고 보기 판·외측 판 포켓을 키움 (포크·로커 판 제외).
    # 보기 판 포켓은 테이퍼: 굽힘이 큰 B 쪽 끝은 반원 (살 16), 휠 쪽 끝은 살 10·모서리 r 10 사각 끝, 끝 186 → 192
    # (휠 자리 플랜지 Ø80 원과 약 12, 하우징 M5 구멍 중심과 13.7 ≥ 2 × 5.5). 외측 판은 살 12 → 9 (B 쪽) / 10 (휠 쪽),
    # 끝 186 그대로 (외측 판 휠 쪽 끝이 제동 FEA 최대 자리). B→M 암 B ~ 스탠드오프 r 90 사이에 Ø22 구멍 (B 에서 56: 6004 구멍
    # 가장자리와 24, 스탠드오프 면과 10.5, 스탠드오프 구멍 중심과 23, 멈춤 핀 중심과 22.6 ≥ 2 × 10).
    # FEA (140 kg): bogie_out 4.30 → 3.05, bogie_brake 5.66 → 4.20. B 쪽 살 12 는 2.51 (경계) 이라 16 으로 둠
    bogie_pocket: Tuple[float, float] = (84.0, 192.0)       # B → R (보기 암 237: 스탠드오프 r 60 Ø25, 휠 자리 보스 Ø90)
    bogie_pocket_m: Tuple[float, float] = (113.0, 192.0)    # B → M: 스탠드오프 r 90 (P2) 뒤로
    bogie_pocket_web: float = 16.0        # 보기 판 75 폭, B 쪽 끝 살 → 포켓 폭 43 (로커 판 pocket_web 과 따로)
    bogie_pocket_web_end: float = 10.0    # 휠 쪽 끝 살 → 폭 55 (B 쪽과 같으면 일자 슬롯)
    bogie_pocket_end_r: float = 10.0      # > 0 이면 휠 쪽 끝을 모서리 r 사각 끝으로 (0 = 반원)
    bogie_outer_pocket_web: float = 9.0   # 외측 판 50 폭, B 쪽 끝 살 → 포켓 폭 32
    bogie_outer_pocket_web_end: float = 10.0
    bogie_outer_pocket_end_r: float = 0.0
    bogie_outer_pocket_end: float = 186.0  # > 0 이면 외측 판 포켓 끝 (B 에서) 을 여기서 자름
    bogie_m_hole: Tuple[float, float] = (56.0, 22.0)   # B→M 암 경량화 구멍 (B 에서 거리, 지름). 지름 0 이면 없음

    # ---- 재료 (Al 6061-T6) ----
    yield_mpa: float = 276.0
    density_g_cm3: float = 2.70

    # ---- 구동 구성 (C1) ----
    drive_config: str = "2WD"
    # 구동 유닛 1 개 (모터 + 일체 브레이크 + 감속기 + 커플링·어댑터 링 + 휠축 + 베어링 ×2·하우징 + 키 허브), 휠 제외.
    # drive_unit.DriveUnitParams.mass 합 4.92 kg (구매품 어림 + 축 CAD 체적, 잠정: 데이터시트 미확인)
    # 2026-11-08 경감 묶음 (K1, R4~R7) 뒤 3.82 kg (drive_unit.DriveUnitParams().mass_kg)
    drive_unit_mass_kg: float = 3.82

    # ---- 차체 피벗 체결 (C6): HNTT5-5 + 스토퍼 블록 ×2 ----
    # HNTT5-5 카탈로그 (kr.misumi-ec.com 2026-11-06 확인): 선입 너트, S10C 상당, 10×10, E3.3 T4.1, 참고 토크 6.8 N·m,
    # 허용 하중은 게재 없음 → 홈 립 굽힘 손계산을 허용치로 쓴다 (tnut_allow_n, 잠정: J 단계 인발 시험으로 교체)
    tnut_lip_t: float = 1.8           # 홈 립 두께, hfs5_4040_section 근사값 (잠정: 도면에서 치수 판독 불가)
    tnut_lip_arm: float = 2.0         # 너트 접촉 중심(±4) → 홈 벽(T홈 폭 12 의 ±6), 카탈로그 치수로 계산
    tnut_len: float = 10.0            # 카탈로그
    frame_yield_mpa: float = 205.0    # A6N01S-T5 σ0.2 가정 (잠정: 카탈로그 재질 표기로 재확인 필요)
    stop_t: float = 20.0              # 스토퍼 블록 두께: 보스 끝면과 같은 면 (Y 적층 변화 없음)
    stop_bolts_x: Tuple[float, ...] = (24.0, 42.0, 60.0, 78.0)  # 피벗 중심 → 볼트 (X 24 는 SHF20 볼트 공용), 한쪽
    stop_len_x: float = 88.0          # 블록 바깥 끝 X
    stop_z_low: float = -9.0          # 피벗 기준 블록 아래 끝 (SHF20 플랜지 직선부와 맞닿는 범위, 클램프 스크류 자리 밖)
    stop_pin_d: float = 5.0           # 평행 핀 Ø5, 레일 측면 가운데 리브 (Z 310) 드릴 구멍 — 전후력을 형상으로 받음
    stop_pin_x: float = 51.0
    rail_rib_t: float = 4.0           # 가운데 리브 벽 두께, 도면 판독 약 4~5 → 낮은 쪽 (잠정)
    # 볼트 하중 분담: 블록을 보, 너트를 스프링 (k 20 kN/mm 잠정, t20) 으로 푼 최대 분담 / 한쪽 → 0.328 (전체 기준 0.164)
    stop_bolt_share: float = 0.164

    # ---- 휠 정격 (C3 구매 사양) ----
    # 휠 1 개 허용 수직 하중 요구값 (N). 1,500 은 근거 없는 가정이었고 실질량에서 Q4 휠 1.48 로 미달 (2026-11-06).
    # 수직 하중은 무게중심과 휠 위치로만 정해져 (차동 구조) 단면 보강으로는 줄지 않는다 → 구매 사양으로 올린다.
    # 2,200 N (224 kg) 근거: 10" 공압 캐스터 480 lb (2,135 N, 100 psi) 급이 시판. Tente 250×50 정격 1,000 kg (잠정) 은 충분
    # 2026-11-07 (잠정): 허브 모터용 요구값 2,200 N 대신 선정 휠 Tente 250×50 정격 9,810 N 에 구동 휠 감액 30 %
    # (WHEEL_DRIVE_DERATE: 캐스터 정격은 4 km/h 평지 기준 → 구동 토크·제동력·험지 횡력 몫) 를 적용한 6,867 N 을 쓴다.
    # 동하중 ×3 과 기준 2.0 은 그대로. 정격은 검색 요약값이라 데이터시트로 확인 필요 (drive-unit-candidates.md 1절)
    wheel_load_n: float = WHEELS[250]["load"] * (1.0 - WHEEL_DRIVE_DERATE)

    # ---- 제동 (C9 결정 6A, 2026-11-06): 전기 제동 + 6 휠 모두 스프링 체결형 전자 브레이크 ----
    # 구동 휠은 모터축 브레이크 (구동 유닛 일체). 휠 환산 토크 창 (2026-11-06 사용자 결정 2):
    #   하한 = 모터축 최소 0.56 × 32 × 효율 1 = 17.9 N·m → 정지·주차 (S12 브레이크만 15° 정지, S13) 에 쓴다 (보수적)
    #   상한 = 모터축 최대 0.62 × 32 / 역구동 효율 0.85 = 23.3 N·m → 구조 하중 (제동 케이스 C4·C5·C6) 에 쓴다
    #   (2026-11-08 R7·R14: 감속비 30 → 32, 최소 0.54 → 0.56, 최대 0.66 → 0.62. 이전 16.2~23.3)
    brake_torque_nm: float = MOTOR_BRAKE_MIN_NM * DRIVE_RATIO
    brake_torque_max_nm: float = MOTOR_BRAKE_MAX_NM * DRIVE_RATIO / DRIVE_EFF_BACK
    # 구동 유닛이 없는 휠 (2WD·4WD 계산의 아이들러) 의 휠 브레이크 + 브래킷 질량, 15 N·m 급 일반 범위 0.8~1.5 kg 의 중간 (잠정)
    brake_mass_kg: float = 1.0
    # 제동 하중 케이스 지면 μ 상한: 요구 조건 중 가장 큰 μ (S6 0.6). μ 0.4 지면이면 하중은 더 작다 (잠정)
    brake_load_mu: float = 0.6
    # C4·C5 보강 질량 증가분: CAD 체적 차이 (로커 전방 암 75 → 100 ×2 +0.77, 차동 바 패드 Ø80·중앙 폭 80 +0.39,
    # 포스트 베이스 판 +0.13) + 강 핀 +0.02 = 1.3 kg. 허브 모터 축 Ø16 은 모터 질량 가정 (휠당 4 kg) 안 (잠정)
    # + 6WD 주행부 (C4·C5, 2026-11-06, CAD 체적): 보기 외측 판·스탠드오프·허브 스페이서·토크 와셔·링크 끝,
    #   아이들러 장착품 제거 → +1.6 kg. 전방 포크 스탠드오프 Ø20 → Ø30 ·포크 S 보스 Ø100 → +0.8 kg. 소계 3.7 kg
    # + 구동 유닛 전환 (2026-11-06, CAD 체적): 토크 와셔 −0.29·허브 스페이서 −0.34 제거, 판 (드롭아웃 → 하우징 자리 Ø60,
    #   보스 Ø90, 멈춤 핀 구멍·원호 홈, 상방 암 +20) −0.29, Al 축 스페이서 +0.27, 멈춤 핀 +0.12, 후방 범프 멈춤 ×2 +0.58,
    #   차동 포스트 +0.04 → +0.1. 합계 3.8 kg (잠정). 휠축·베어링·하우징·커플링은 drive_unit_mass_kg 에 있음
    # + 팔 34.69 kg 대응 (2026-11-07, CAD 체적): 로커 전방 암 100 → 103 ×2 +0.155, 차동 바 770 → 782 (상방 암·포스트)
    #   +0.026 → +0.18, 올림 0.2. 합계 4.0 kg (잠정)
    # 2026-11-08: 위 보강분은 이제 CAD 롤업 (BASE_CHASSIS_KG, 11-08 81.05 · 11-13 81.32 → 77.54 휠 질량) 안에 있다
    reinforce_added_kg: float = 0.0

    derived: Dict[str, float] = field(default_factory=dict, init=False)

    # ------------------------------------------------------------------
    def __post_init__(self) -> None:
        """유도 치수를 계산한다."""
        if self.drive_config not in DRIVE_CONFIGS:
            raise ValueError(f"구동 구성 {self.drive_config!r}: {tuple(DRIVE_CONFIGS)} 중 하나")
        self.derived = {}
        self.derived["x_bogie_pivot"] = 0.5 * (self.x_mid + self.x_rear)
        # 3륜 등하중 조건: x_p = (x_f + 2·x_b) / 3
        self.derived["x_rocker_pivot_equal_load"] = (
            self.x_front + 2.0 * self.derived["x_bogie_pivot"]
        ) / 3.0
        self.derived["wheel_r"] = self.wheel_d / 2.0
        self.derived["z_axle"] = self.wheel_d / 2.0

        # Y 적층 (좌측, 안쪽→바깥쪽)
        y0 = self.frame_half_w
        y_block_out = y0 + self.pivot_block_t
        # 로커 베어링 홀더 플랜지는 로커 판 안쪽 면 (몸통이 판을 관통해 바깥으로)
        y_rocker_in = y_block_out + self.block_gap + BEARING_HOLDERS[self.rocker_journal_d]["T"]
        y_rocker_out = y_rocker_in + self.plate_t
        y_bogie_in = y_rocker_out + self.plate_gap
        y_bogie_out = y_bogie_in + self.plate_t
        y_wheel_in = y_bogie_out + self.wheel_gap
        y_wheel_c = y_wheel_in + WHEELS[self.wheel_d]["width"] / 2.0
        y_fork_in = y_wheel_in + WHEELS[self.wheel_d]["width"] + self.fork_gap
        # 내측 포크: 휠 안쪽에 같은 간격으로 (외측 포크와 같은 부품), 전방 축 지지 간격을 줄인다 (C1)
        y_inner_fork_in = y_wheel_in - self.fork_gap - self.plate_t
        self.derived.update(
            y_fork_in=y_fork_in,
            y_fork_c=y_fork_in + self.plate_t / 2.0,
            y_inner_fork_in=y_inner_fork_in,
            y_inner_fork_c=y_inner_fork_in + self.plate_t / 2.0,
            y_rocker_c=0.5 * (y_rocker_in + y_rocker_out),
            y_bogie_c=0.5 * (y_bogie_in + y_bogie_out),
            y_wheel_c=y_wheel_c,
            y_rocker_in=y_rocker_in,
            y_bogie_in=y_bogie_in,
            y_wheel_in=y_wheel_in,
            track_width=2.0 * y_wheel_c,
        )
        # 링크는 X 방향 직선: 바 끝 GE8E 중심 Y = 로커 쪽 로드엔드 볼 중심 Y (로커 판 안쪽 면 − rod_end_arm)
        self.derived["y_diff_link"] = y_rocker_in - self.rod_end_arm
        self.derived["diff_bar_half_len"] = self.derived["y_diff_link"]
        self.derived["x_diff_pivot"] = (
            self.derived["x_rocker_pivot_equal_load"] - self.diff_link_len
        )

    # ------------------------------------------------------------------
    # 구동 구성 (C1)
    # ------------------------------------------------------------------
    @classmethod
    def for_drive(cls, drive_config: str, phase: int = 2, **overrides) -> "SuspensionParams":
        """구동 구성별 파라미터. 구동체 질량 = 구동부 뺀 구동체 BASE_CHASSIS_KG + 구동 휠 수 × drive_unit_mass_kg
        (브레이크 포함) + 구동 유닛 없는 휠 수 × brake_mass_kg + 보강·주행부 reinforce_added_kg.

        for_drive("6WD") 은 76.13 + 6 × 3.82 + 0 + 0 = 99.05 kg (2026-11-14 배터리 6.3·R15, 11-13 100.46 CAD 롤업, 휠 2.37 kg, 잠정. 11-08 은 81.05 → 103.97).

        phase=1 (2026-11-19 범위 변경, 1차 제초·운반·순찰): 구동부 뺀 구동체는 PHASE1_BASE_CHASSIS_KG (팔 전용 전장 뺌) 에
        예초 장치·적재대를 더하고, 팔 자리 (arm_mass_kg, CG reach 0) 에 적재 30 kg (S23) 을 두며 툴은 0 이다.
        phase=2 (기본) 는 팔 시트를 쓰는 2차 (전정) 구성이다.
        """
        unit = overrides.get("drive_unit_mass_kg", cls.drive_unit_mass_kg)
        brake = overrides.get("brake_mass_kg", cls.brake_mass_kg)
        reinforce = overrides.get("reinforce_added_kg", cls.reinforce_added_kg)
        wheels_driven = 2 * len(DRIVE_CONFIGS[drive_config])
        base = BASE_CHASSIS_KG
        if phase == 1:
            from orchard_rover import weeder
            base = PHASE1_BASE_CHASSIS_KG + weeder.weeder_kg() + weeder.deck_kg()
            overrides.setdefault("arm_mass_kg", weeder.PAYLOAD_KG)
            overrides.setdefault("arm_cg_reach", 0.0)
            overrides.setdefault("tool_mass_kg", 0.0)
        elif phase != 2:
            raise ValueError(f"phase 는 1 또는 2: {phase}")
        overrides.setdefault("robot_mass_kg", base + unit * wheels_driven
                             + brake * (BRAKED_WHEELS - wheels_driven) + reinforce)
        return cls(drive_config=drive_config, **overrides)

    @property
    def driven_wheels(self) -> Tuple[str, ...]:
        """구동 유닛이 달린 휠 위치 (한쪽): front / mid / rear."""
        return DRIVE_CONFIGS[self.drive_config]

    @property
    def total_mass_kg(self) -> float:
        """구동체 + 팔 + 툴 (kg)."""
        return self.robot_mass_kg + self.arm_mass_kg + self.tool_mass_kg

    # ------------------------------------------------------------------
    # 기하
    # ------------------------------------------------------------------
    @property
    def pivot_block_t(self) -> float:
        """피벗 서포트(SHF20)가 레일 면에서 돌출하는 길이 = 플랜지 + 보스."""
        return self.shf_flange_t + self.shf_boss_len

    @property
    def diff_holder_top_z(self) -> float:
        """차동 바 홀더 플랜지 윗면 Z: 바 윗면에서 자리파기 깊이만큼 내려 앉음."""
        return self.z_diff_bar + self.diff_bar_t / 2 - self.diff_holder_recess + BEARING_HOLDERS[12]["T"]

    @property
    def x_rocker_pivot(self) -> float:
        """로커 차체 피벗 X — 등하중 위치를 채택."""
        return self.derived["x_rocker_pivot_equal_load"]

    @property
    def x_bogie_pivot(self) -> float:
        """보기 피벗 X — 중간/후방 휠 중점."""
        return self.derived["x_bogie_pivot"]

    def side_points(self) -> Dict[str, Point2]:
        """측면도(XZ) 상의 주요 조인트 좌표를 반환한다."""
        z_axle = self.derived["z_axle"]
        return {
            "P": (self.x_rocker_pivot, self.z_rocker_pivot),
            "F": (self.x_front, z_axle),
            "M": (self.x_mid, z_axle),
            "R": (self.x_rear, z_axle),
            "B": (self.x_bogie_pivot, self.z_bogie_pivot),
            "U": (self.x_rocker_pivot, self.z_diff_bar),
        }

    def rocker_stop_pin_points(self) -> Tuple[Point2, Point2]:
        """로커 멈춤 핀 2 개 (XZ, 로커 0°): P 에서 stop_pin_r_rocker, 로커가 ±rocker_stop_deg 돌면 피벗 스토퍼 블록
        아랫면 (P 기준 stop_z_low) 에 닿는 방위. 앞 핀은 앞 블록 (+X, 전방 상승), 뒤 핀은 뒤 블록 (−X, 전방 하강)."""
        px, pz = self.side_points()["P"]
        r = self.stop_pin_r_rocker
        a0 = math.degrees(math.asin((self.stop_z_low - self.swing_pin_d / 2) / r)) - self.rocker_stop_deg
        front = (px + r * math.cos(math.radians(a0)), pz + r * math.sin(math.radians(a0)))
        return front, (2 * px - front[0], front[1])

    def rocker_stop_pin_y(self) -> Tuple[float, float]:
        """로커 멈춤 핀 Y 구간: 스토퍼 블록 안 10 (블록 Y frame_half_w ~ + stop_t) → 로커 판 바깥 면."""
        return (self.frame_half_w + self.stop_t - 10.0, self.derived["y_rocker_in"] + self.plate_t)

    def bump_stop_boxes(self) -> Dict[str, Dict[str, Tuple[float, float]]]:
        """후방 범프 멈춤 (좌측, 차체 고정) X·Z·Y 구간: 레일 바깥 면 위쪽 홈 (Z 320) 에 볼트 체결한 위 다리
        (레일 중심 ~ 윗면), 내려온 다리, 우레탄 패드 (아랫면 bump_z). 패드에 후방 유닛 어댑터 링 윗면이 닿는다."""
        hw, top = self.frame_half_w, self.z_frame_low_rail + self.frame_profile / 2
        z_mid = self.z_frame_low_rail
        zb = self.bump_z + self.bump_pad_t
        return {
            "bridge": {"x": self.bump_x, "z": (z_mid, top), "y": (hw, self.bump_y[1])},
            "leg": {"x": self.bump_x, "z": (zb, z_mid), "y": self.bump_y},
            "pad": {"x": self.bump_x, "z": (self.bump_z, zb), "y": self.bump_y},
        }

    def bogie_stop_pin_y(self) -> Tuple[float, float]:
        """보기 멈춤 핀 Y 구간: 로커 판 홈 안 9 (판 바깥 면 − 9) → 보기 판 바깥 면."""
        return (self.derived["y_rocker_in"] + self.plate_t - 9.0, self.derived["y_bogie_in"] + self.plate_t)

    def link_lengths(self) -> Dict[str, float]:
        """각 링크의 중심간 길이를 반환한다."""
        p = self.side_points()

        def dist(a: Point2, b: Point2) -> float:
            return math.hypot(a[0] - b[0], a[1] - b[1])

        return {
            "rocker_front": dist(p["P"], p["F"]),
            "rocker_rear": dist(p["P"], p["B"]),
            "rocker_upright": dist(p["P"], p["U"]),
            "bogie_front": dist(p["B"], p["M"]),
            "bogie_rear": dist(p["B"], p["R"]),
            "diff_link": self.diff_link_len,
            "diff_bar": 2.0 * self.derived["diff_bar_half_len"],
            "wheelbase": self.x_front - self.x_rear,
        }

    # ------------------------------------------------------------------
    # 정역학
    # ------------------------------------------------------------------
    def static_wheel_loads(self) -> Dict[str, float]:
        """평지 정지 상태의 휠별 수직 하중(N)을 계산한다.

        가정: 마찰 없는 핀 조인트, 수평력 0 → 피벗 높이는 결과에 무관.
        좌우 대칭이므로 차동 바에는 하중이 걸리지 않는다.

        Returns:
            {"front", "mid", "rear", "per_side"} 하중(N).
        """
        w_side = self.robot_mass_kg * 9.81 / 2.0
        x_f, x_m, x_r = self.x_front, self.x_mid, self.x_rear
        x_b, x_p = self.x_bogie_pivot, self.x_rocker_pivot

        # 보기: N_m (x_m - x_b) = N_r (x_b - x_r)
        k = (x_b - x_r) / (x_m - x_b)           # N_m / N_r
        # 로커: N_f (x_f - x_p) = (N_m + N_r)(x_p - x_b)
        # N_f + N_m + N_r = w_side
        n_r = w_side / (1.0 + k + (1.0 + k) * (x_p - x_b) / (x_f - x_p))
        n_m = k * n_r
        n_f = w_side - n_m - n_r
        return {"front": n_f, "mid": n_m, "rear": n_r, "per_side": w_side}

    def load_cases(self) -> Dict[str, Tuple[float, float, float]]:
        """하중 케이스 {이름: (총 질량 kg, CG X, CG Y)} — 구동체 + 팔·툴 자세별.

        vehicle_only 는 원래 설계 조건(구동체만), 나머지는 팔을 단 실제 운용.
        reach_* 는 팔 수평 완전 전개 (J1 요 각: 전방 0°, 측방 90°, 대각 45°, 후방 180°).
        """
        mb, bx, by = self.robot_mass_kg, self.body_cg_x, self.body_cg_y
        cases: Dict[str, Tuple[float, float, float]] = {"vehicle_only": (mb, bx, by)}
        m_pay = self.arm_mass_kg + self.tool_mass_kg
        total = mb + m_pay
        # 운반 T3 (실제 주행 자세) + 구동체 실 CG
        ax, ay, _ = self.transport_arm_cg
        cases["transport"] = (total, (mb * bx + m_pay * ax) / total, (mb * by + m_pay * ay) / total)
        # 이전 운반 가정 (J1 축 위, 구동체 CG 0): 보수 포락으로 함께 판정
        cases["transport_j1"] = (total, self.arm_mount_x * m_pay / total, 0.0)
        for name, yaw in (("reach_front", 0.0), ("reach_diag", 45.0), ("reach_side", 90.0),
                          ("reach_rear", 180.0)):
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            mx = self.arm_mass_kg * (self.arm_mount_x + self.arm_cg_reach * c) \
                + self.tool_mass_kg * (self.arm_mount_x + self.tool_reach * c) + mb * bx
            my = (self.arm_mass_kg * self.arm_cg_reach + self.tool_mass_kg * self.tool_reach) * s + mb * by
            cases[name] = (total, mx / total, my / total)
        return cases

    TRANSPORT_CASES = ("transport", "transport_j1")     # 주행 자세 (선회 케이스는 이 둘만, S9 팔 전개 중 주행 금지)

    def wheel_loads(self, mass_kg: float, cg_x: float, cg_y: float) -> Dict[str, Dict[str, float]]:
        """CG 가 (cg_x, cg_y) 인 하중의 좌·우 휠 하중 (N).

        좌우: 차체 하중은 두 로커 피벗(Y=±y_rocker_c)으로 나뉜다.
        전후: 차체 피치 모멘트 W·cg_x 는 차동 바가 공통 회전을 막으므로 링크를 통해 두 로커에
        반씩 들어가, 로커 피벗 둘레 평형에서 전방 휠 하중을 바꾼다 (보기 안쪽 분배는 고정비).
        """
        w = mass_kg * 9.81
        y_p = self.derived["y_rocker_c"]
        x_f, x_m, x_r = self.x_front, self.x_mid, self.x_rear
        x_b, x_p = self.x_bogie_pivot, self.x_rocker_pivot
        k = (x_b - x_r) / (x_m - x_b)                    # N_m / N_r
        m_side = w * cg_x / 2.0                          # N·mm, 앞 숙임 +
        out: Dict[str, Dict[str, float]] = {}
        for side, sgn in (("left", 1.0), ("right", -1.0)):
            w_s = w / 2.0 + sgn * w * cg_y / (2.0 * y_p)
            n_f = (m_side + w_s * (x_p - x_b)) / (x_f - x_b)
            n_r = (w_s - n_f) / (1.0 + k)
            out[side] = {"front": n_f, "mid": k * n_r, "rear": n_r, "per_side": w_s}
        return out

    def safety_factors(self, cases: Tuple[str, ...] = None) -> Dict[str, float]:
        """하중 케이스 전체(또는 지정 케이스)·좌우에서 가장 낮은 안전율 (동하중 계수 적용)."""
        names = cases or tuple(self.load_cases())
        worst: Dict[str, float] = {}
        for name in names:
            for loads in self.wheel_loads(*self.load_cases()[name]).values():
                for k, v in self._sf_for(loads).items():
                    worst[k] = min(v, worst.get(k, math.inf))
        for k, v in self.brake_strength(names).items():     # 제동 케이스 (C9): 같은 항목에 최저값으로 합침
            worst[k] = min(v, worst.get(k, math.inf))
        ws = self.wheel_shaft_check(names)                  # 휠축·베어링·키·어댑터 링 볼트 (구동 유닛)
        for k in ("wheel_shaft", "wheel_shaft_fatigue", "wheel_bearing", "wheel_key", "drive_ring_bolt"):
            worst[k] = ws[k]
        worst.update(self.diff_strength(names))
        pc = self.pivot_check(names)
        for k in ("rocker_bearing", "bogie_bearing", "rocker_shaft_at_support", "bogie_shaft", "bogie_shaft_seat",
                  "pivot_clamp_seat"):
            worst[k] = pc[k]
        fix = self.pivot_fixing(names)
        worst["pivot_tnut"] = fix["margin"]
        worst["pivot_stop_pin"] = fix["stop_pin_sf"]
        return worst

    def _sf_for(self, loads: Dict[str, float]) -> Dict[str, float]:
        """한쪽 휠 하중으로 베어링·휠·플레이트·축 안전율을 계산한다."""
        n_max = max(loads["front"], loads["mid"], loads["rear"])
        n_dyn = n_max * self.dynamic_factor

        sf: Dict[str, float] = {}
        # 로커·보기 베어링과 로커 축은 휠 선 편심·횡력·선회를 넣어 pivot_check 에서 (safety_factors 가 합침)
        sf["wheel"] = self.wheel_load_n / n_dyn

        # 로커 전방 암: 캔틸레버 굽힘 (면내)
        lens = self.link_lengths()
        m_in = n_dyn * lens["rocker_front"]                # N·mm
        i_in = self.plate_t * self.arm_w ** 3 / 12.0
        sigma_in = m_in * (self.arm_w / 2) / i_in
        sf["rocker_bending_inplane"] = self.yield_mpa / sigma_in

        # 면외(횡력 0.5·N) 굽힘 — 플레이트 두께 방향이 약축
        f_lat = 0.5 * n_dyn
        m_out = f_lat * lens["rocker_front"]
        i_out = self._outplane_width() * self.plate_t ** 3 / 12.0
        sigma_out = m_out * (self.plate_t / 2) / i_out
        sf["rocker_bending_outplane"] = self.yield_mpa / sigma_out

        # 같은 면외 하중, 전방 암 구멍 단면 (경량화 홀 + 포크·상자 스탠드오프 M10) — 모멘트는 F 까지 거리에 비례
        sf["rocker_bending_outplane_net"] = min(
            self.yield_mpa / (m_out * (1.0 - s) * (self.plate_t / 2) / (width * self.plate_t ** 3 / 12.0))
            for s, width in self._rocker_arm_sections())

        # 전방 휠축은 내측 ↔ 외측 포크 베어링 단순지지 (wheel_shaft_check). 포크는 지지점 반력을 받는다.
        n_front = loads["front"] * self.dynamic_factor
        a, b = self.wheel_shaft_spans()["front"]

        # 포크 스탠드오프: 포크 하나당 휠 하중 반, F→S 모멘트를 M10 ×2 전단 쌍으로 받음 (8.8, As 58)
        r_fork = n_front / 2.0
        v_bolt = r_fork / 2.0 + r_fork * self.fork_len / (2.0 * self.fork_standoff_dy)
        sf["fork_standoff"] = 0.577 * 640.0 / (v_bolt / 58.0)
        sf["fork_standoff_column"] = self._front_standoff_sf(n_front, 0.0, 0.5 * n_front)
        # 베어링 하우징 몸통 Ø60 이 Al 판 구멍을 누르는 면압 (투영 d × t), 큰 쪽 지지 반력
        sf["wheel_seat"] = self._seat_sf(n_front * max(a, b) / (a + b))

        # 6WD: 보기 휠도 구동 유닛 → 보기 판 ↔ 보기 외측 판 베어링 지지, 외측 판 스탠드오프
        if "mid" in self.driven_wheels or "rear" in self.driven_wheels:
            n_b = max(loads["mid"], loads["rear"]) * self.dynamic_factor
            a_b, b_b = self.wheel_shaft_spans()["bogie"]
            k = self.dynamic_factor
            sf["bogie_fork_standoff"] = self._bogie_standoff_sf(loads["mid"] * k, loads["rear"] * k, 0.0, 0.0, 0.0,
                                                                0.5 * n_b)
            sf["wheel_seat"] = min(sf["wheel_seat"], self._seat_sf(n_b * max(a_b, b_b) / (a_b + b_b)))

        # 아이들러 축: 보기 판 바깥면 SHF20 홀더에서 외팔보, 휠 중앙 하중 → 홀더 보스 끝 단면
        n_idler = max(loads["mid"], loads["rear"]) * self.dynamic_factor
        y_bogie_out = self.derived["y_bogie_in"] + self.plate_t
        arm_axle = self.derived["y_wheel_c"] - (y_bogie_out + self.pivot_block_t)
        z_idler = math.pi * self.axle_d ** 3 / 32.0
        sf["idler_axle"] = 205.0 / (n_idler * arm_axle / z_idler)
        # 홀더 볼트: 볼트 줄을 세로(Z ±L1/2)로 돌려 달아 휠 하중 모멘트를 볼트 인장으로 받음 (M6 8.8, As 20.1)
        m_flange = n_idler * (self.derived["y_wheel_c"] - y_bogie_out)
        sf["idler_holder_bolt"] = 640.0 / (m_flange / self.shf_hole_pitch / 20.1)
        return sf

    @property
    def box_active(self) -> bool:
        """두 판 상자가 P 에서 지지되어 전방 암 전 길이 (P ~ F) 에서 두 판이 함께 받는가 (M1)."""
        return self.rocker_box and self.box_p_bearing

    def _outplane_width(self) -> float:
        """면외 굽힘 손계산의 판 폭 합 (두께는 plate_t). 상자면 로커 판 + 상자 판 (각자 중립축 굽힘, 짝힘 효과는 뺀
        하한: 두 판은 P 와 스탠드오프·포크에서 함께 처지므로 하중을 강성 비로 나눈다). 짝힘 효과는 FEA (C7) 로 본다."""
        return self.arm_w + (self.box_w if self.box_active else 0.0)

    def _rocker_arm_sections(self) -> Tuple[Tuple[float, float], ...]:
        """로커 전방 암 구멍 단면 (P→F 비율 s, 남는 판 폭 합)."""
        len_front = self.link_lengths()["rocker_front"]
        full = self._outplane_width()
        out = [(s, full - 0.45 * self.arm_w) for s in self.rocker_lighten_s]
        n_plates = 2 if self.box_active else 1
        out.append((1.0 - self.fork_len / len_front, full - n_plates * 2 * 10.2))
        if self.rocker_box:
            out += [(s / len_front, full - n_plates * 10.2) for s in self.box_standoff_s]
        # 전방 암 포켓 (R15, 2026-11-14): 포켓이 제 폭이 되는 곳 (시작 + 반폭), 그 자리에 걸친 다른 판 포켓 폭도 뺀다 (보수)
        pockets = [(sp, self.arm_w - 2 * self.rocker_front_pocket_web) for sp in self.rocker_front_pocket]
        if self.rocker_box:
            pockets += [(sp, self.box_w - 2 * self.box_pocket_web) for sp in self.box_pocket]
        for (s0, _), wid in pockets:
            at = s0 + wid / 2
            cut = sum(w2 for (a, b), w2 in pockets if a <= at <= b)
            out.append((at / len_front, full - cut))
        return tuple(out)

    # ------------------------------------------------------------------
    # 제동 하중 (C9 → C4, C5)
    # ------------------------------------------------------------------
    def brake_wheel_loads(self, mass_kg: float, cg_x: float, cg_y: float, cg_z: float,
                          direction: float = 1.0) -> Dict[str, Dict[str, float]]:
        """평지 비상정지 (6 휠 스프링 브레이크 체결) 의 휠별 수직 하중 N 과 제동력 b (N, 정하중).

        direction +1: 전진 중 정지 (지면 제동력 −X), −1: 후진 중 정지. b 는 진행 반대쪽 힘의 크기에 direction 부호.
        브레이크가 물리면 휠은 링크와 한 몸이라 제동력은 접지점에서 링크에 걸린다 (토크 반력 포함).
        휠당 |b| = min(T/r, μ·N), μ = brake_load_mu, T = brake_torque_max_nm (구조 하중용 상한).
        차체 관성력 = 제동력 합 (링크·휠 질량은 차체에 포함, 안전 쪽).
        로커 (피벗 P 둘레): N_f (x_f − x_b) = M_b/2 + w_s (x_p − x_b) + z_p b_f + (z_p − z_b) b_보기,
        M_b = W (cg_x − x_p) + F_b (cg_z − z_p) 는 차동 바가 양쪽 로커에 반씩 넘긴다.
        보기 (B 둘레): N_m (x_m − x_b) − N_r (x_b − x_r) = z_b b_보기. 감속은 정적 평형으로 본다.
        휠 들림: 식이 음의 하중을 주면 그 휠을 0 으로 자르고 같은 링크의 나머지 휠이 다 받는다 (큰 제동 토크의
        후진 정지에서 앞바퀴가 뜨는 경우. 들린 뒤의 차체 자세 변화는 보지 않는다).
        """
        w = mass_kg * 9.81
        y_p = self.derived["y_rocker_c"]
        x_f, x_m, x_r = self.x_front, self.x_mid, self.x_rear
        x_b, x_p = self.x_bogie_pivot, self.x_rocker_pivot
        z_p, z_b = self.z_rocker_pivot, self.z_bogie_pivot
        cap = self.brake_torque_max_nm * 1000.0 / self.derived["wheel_r"]     # N
        sides = (("left", 1.0), ("right", -1.0))
        b = {s: {k: cap * direction for k in ("front", "mid", "rear")} for s, _ in sides}
        out: Dict[str, Dict[str, float]] = {}
        for _ in range(200):
            f_b = sum(sum(v.values()) for v in b.values())
            m_half = (w * (cg_x - x_p) + f_b * (cg_z - z_p)) / 2.0
            out, change = {}, 0.0
            for s, sgn in sides:
                w_s = w / 2.0 + sgn * w * cg_y / (2.0 * y_p)
                bs = b[s]
                b_bog = bs["mid"] + bs["rear"]
                n_f = (m_half + w_s * (x_p - x_b) + z_p * bs["front"] + (z_p - z_b) * b_bog) / (x_f - x_b)
                n_f = min(max(n_f, 0.0), w_s)                     # 휠 들림 → 0 (나머지가 다 받음)
                n_bog = w_s - n_f
                n_r = (n_bog * (x_m - x_b) - z_b * b_bog) / (x_m - x_r)
                n_r = min(max(n_r, 0.0), n_bog)
                loads = {"front": n_f, "mid": n_bog - n_r, "rear": n_r}
                for k, n in loads.items():
                    new = direction * min(cap, self.brake_load_mu * max(n, 0.0))
                    change = max(change, abs(new - bs[k]))
                    bs[k] = 0.5 * (bs[k] + new)
                out[s] = {**loads, "per_side": w_s, **{f"b_{k}": v for k, v in bs.items()}}
            if change < 1e-6:
                break
        for s in out:
            out[s]["f_brake"] = f_b
            out[s]["m_body"] = 2.0 * m_half
        return out

    # ------------------------------------------------------------------
    # 휠축·베어링·키 (구동 유닛, C4) — drive_unit.shaft_check 가 이 값을 쓴다
    # ------------------------------------------------------------------
    def wheel_shaft_spans(self) -> Dict[str, Tuple[float, float]]:
        """휠 중심 → 안쪽 지지 a, → 바깥 지지 b (mm, 판 중면). 전방: 내측 ↔ 외측 포크, 보기: 보기 판 ↔ 보기 외측 판."""
        d = self.derived
        b = d["y_fork_c"] - d["y_wheel_c"]
        return {"front": (d["y_wheel_c"] - d["y_inner_fork_c"], b), "bogie": (d["y_wheel_c"] - d["y_bogie_c"], b)}

    def _wheel_static_max_n(self, cases: Tuple[str, ...]) -> float:
        return max(v for c in cases for side in self.wheel_loads(*self.load_cases()[c]).values()
                   for k, v in side.items() if k in ("front", "mid", "rear"))

    def _wheel_brake_resultant_max_n(self, cases: Tuple[str, ...]) -> float:
        """비상정지 휠 합력 √(N² + b²) 최대 (정하중, 전 케이스·전후진, 브레이크 상한)."""
        worst = 0.0
        for name in cases:
            m, x, y = self.load_cases()[name]
            for direction in (1.0, -1.0):
                for ld in self.brake_wheel_loads(m, x, y, self._case_cg_z(name), direction).values():
                    for k in ("front", "mid", "rear"):
                        worst = max(worst, math.hypot(ld[k], ld[f"b_{k}"]))
        return worst

    def wheel_shaft_check(self, cases: Tuple[str, ...] = None) -> Dict[str, float]:
        """휠축 Ø25 항복 (키홈 단면, von Mises)·피로 (수정 Goodman), 베어링 s0·L10, 키, 어댑터 링 볼트.

        하중: 휠 중심 집중 하중, 단순지지. 수직 + 제동력 합력 ×3 과 설계 토크를 같은 단면 (휠 키홈) 에 겹친다.
        키홈 단면은 지름 − t1 원 (안전 쪽). 설계 토크 = max(×3 × max(브레이크 상한, 피크 요구), 모터 피크 휠 환산)
        (drive_unit.shaft_design_torque_nm). 피로는 주행 최대 정하중 (운반 자세) × fw 의 회전 굽힘 + 연속 토크.
        베어링 정적: 큰 쪽 지지 반력 + 횡력 0.5 N 의 접지점 모멘트 짝힘, 축방향은 고정 측이 다 받음.
        수명: 주행 최대 정하중 × fw, 1 m/s 연속 (보수적). 어댑터 링 볼트: 설계 토크 반력, M5 ×4 @ P.C.D. 70 전단.
        """
        from orchard_rover import drive_unit as du      # 순환 import 를 피해 여기서 (drive_unit 이 이 모듈을 씀)

        names = cases or tuple(self.load_cases())
        k = self.dynamic_factor
        dv = du.DriveUnitParams()
        static = self._wheel_static_max_n(names)
        n_dyn = k * max(static, self._wheel_brake_resultant_max_n(names))
        drive_n = max(v for side in self.wheel_loads(*self.load_cases()["transport"]).values()
                      for kk, v in side.items() if kk in ("front", "mid", "rear"))
        req = du.requirement_summary(self)
        t_nmm = max(k * max(self.brake_torque_max_nm, req["peak_nm"]), dv.wheel_peak_nm) * 1000.0
        d_root = self.wheel_shaft_d - self.wheel_key_t1
        z = math.pi * (d_root ** 4 - self.wheel_shaft_bore ** 4) / (32.0 * d_root)    # 중공 (R6), 극 단면계수 2z
        se = 0.5 * self.wheel_shaft_uts * 0.75 * 0.88 * 0.9     # 가공면 ka, 크기 kb (Ø25), 신뢰도 kc (일반값)
        tau_m = req["cont_nm"] * 1000.0 / (2.0 * z)
        wr = self.derived["wheel_r"]
        rpm = du.wheel_rpm(du.SPEED_MAX_M_S, self)
        out: Dict[str, float] = {"n_dyn": n_dyn, "t_design_nm": t_nmm / 1000.0}
        spans = self.wheel_shaft_spans()
        if not ("mid" in self.driven_wheels or "rear" in self.driven_wheels):
            spans = {"front": spans["front"]}
        for name, (a, b) in spans.items():
            moment = n_dyn * a * b / (a + b)
            sigma, tau = moment / z, t_nmm / (2.0 * z)
            out[f"yield_{name}"] = self.wheel_shaft_yield / math.hypot(sigma, math.sqrt(3.0) * tau)
            sig_a = self.wheel_shaft_kf * self.wheel_life_fw * drive_n * a * b / (a + b) / z
            out[f"fatigue_{name}"] = 1.0 / (sig_a / se + math.sqrt(3.0) * tau_m / self.wheel_shaft_uts)
            f_lat = 0.5 * k * static
            fr = n_dyn * max(a, b) / (a + b) + f_lat * wr / (a + b)
            p0 = max(fr, 0.6 * fr + 0.5 * f_lat)
            out[f"bearing_s0_{name}"] = WHEEL_BEARING["c0"] / p0
            p_life = self.wheel_life_fw * drive_n * max(a, b) / (a + b)
            out[f"bearing_l10_h_{name}"] = (WHEEL_BEARING["cr"] / p_life) ** 3 * 1e6 / (60.0 * rpm)
        f_key = 2.0 * t_nmm / self.wheel_shaft_d
        out["key"] = min(0.577 * self.wheel_key_yield / (f_key / (self.wheel_key_b * self.wheel_key_len)),
                         self.wheel_hub_yield / (f_key / (self.wheel_key_t2 * self.wheel_key_len)))
        # 어댑터 링 M5 8.8 ×4 (As 14.2) 전단 + Al 판 구멍 면압 (볼트 Ø5 × 판 12)
        v_bolt = t_nmm / (4.0 * self.wb_bolt_pcd / 2.0)
        out["drive_ring_bolt"] = min(0.577 * 640.0 / (v_bolt / 14.2), self.yield_mpa / (v_bolt / (5.0 * self.plate_t)))
        out["wheel_shaft"] = min(v for kk, v in out.items() if kk.startswith("yield_"))
        out["wheel_shaft_fatigue"] = min(v for kk, v in out.items() if kk.startswith("fatigue_"))
        out["wheel_bearing"] = min(v for kk, v in out.items() if kk.startswith("bearing_s0_"))
        out["wheel_bearing_l10_h"] = min(v for kk, v in out.items() if kk.startswith("bearing_l10_h_"))
        out["wheel_key"] = out["key"]
        return out

    def _seat_sf(self, r_support: float) -> float:
        """베어링 하우징 몸통 (Ø wb_body_d) 이 Al 판 구멍을 누르는 면압 안전율 (투영 d × t)."""
        return self.yield_mpa / (r_support / (self.wb_body_d * self.plate_t))

    def drive_capability(self) -> Dict[str, float]:
        """구동 유닛 능력 / 요구 (C3, ≥ 1 이면 충족): cont, peak, speed. drive_unit.capability_ratios."""
        from orchard_rover import drive_unit as du
        return du.capability_ratios(None, self)

    def drive_envelope_mm(self) -> float:
        """구동 유닛 외형 ↔ 차체 (프레임·피벗 부품·로커 판) 최소 간격 mm, 스윙 멈춤 범위 전체 (C4-drive-envelope)."""
        from orchard_rover import drive_unit as du
        return du.envelope_clearance(self)["min_mm"]

    def brake_only_stop_m(self) -> float:
        """브레이크만으로 15° 내리막 1 m/s 정지 거리 (m), 휠 환산 하한 brake_torque_nm, 경사 하중 이동 포함."""
        from orchard_rover import traction_check as tc
        return tc.stopping_distance_m(self, downhill_deg=tc.S12_SLOPE_DEG, brake_torque_nm=self.brake_torque_nm,
                                      load_transfer=True)

    def bogie_standoff_points(self) -> Tuple[Point2, Point2]:
        """보기 외측 판 스탠드오프 2 개 (XZ): B 에서 B→M, B→R 팔 위로 bogie_standoff_s."""
        pts = self.side_points()
        bx, bz = pts["B"]
        out = []
        for key, s in zip(("M", "R"), self.bogie_standoff_s):
            x, z = pts[key]
            length = math.hypot(x - bx, z - bz)
            out.append((bx + (x - bx) * s / length, bz + (z - bz) * s / length))
        return out[0], out[1]

    def _column_sf(self, v: float, axial: float, length: float, od: float) -> float:
        """스탠드오프 기둥 (Al, 구멍 10.2): 양단 고정 굽힘 M = V L / 2 + 축력. 관통 볼트 분담은 뺀다 (안전 쪽)."""
        di = 10.2
        z = math.pi * (od ** 4 - di ** 4) / (32.0 * od)
        area = math.pi * (od ** 2 - di ** 2) / 4.0
        return self.yield_mpa / (v * length / 2.0 / z + axial / area)

    def _front_standoff_sf(self, n: float, torque_nmm: float, f_lat: float = 0.0) -> float:
        """전방 포크 스탠드오프 기둥 (fork_standoff_column): 포크 하나당 휠 힘 n/2, F→S 지렛대 짝힘 (+ 토크 인자 T/2 짝힘,
        구동 유닛 구성은 토크 반력이 로커 판 어댑터 링에서 닫혀 0).

        외측 포크 ↔ 내측 포크 (길이 100) 는 외측 포크 몫 V, 내측 포크 ↔ 로커 판 (길이 22) 은 두 포크 몫 2V.
        횡력 f_lat (0.5 N) 은 스탠드오프 2 개 축력.
        """
        d = self.derived
        r = n / 2.0
        v = (r / 2.0 + r * self.fork_len / (2.0 * self.fork_standoff_dy)
             + torque_nmm / 2.0 / (2.0 * self.fork_standoff_dy))
        l_out = d["y_fork_in"] - (d["y_inner_fork_in"] + self.plate_t)
        l_in = d["y_inner_fork_in"] - (d["y_rocker_in"] + self.plate_t)
        return min(self._column_sf(v, f_lat / 2.0, l_out, self.standoff_d),
                   self._column_sf(2.0 * v, f_lat / 2.0, l_in, self.standoff_d))

    def _bogie_standoff_sf(self, n_m: float, n_r: float, b_m: float, b_r: float, torque_nmm: float,
                           f_lat: float = 0.0) -> float:
        """보기 외측 판 스탠드오프 (6WD): 휠 힘 (수직 n, 제동 b, 동하중 포함) 의 외측 판 분담 a_b/(a_b+b_b).

        두 스탠드오프 중심 둘레 모멘트 (수직력 × X 거리, 제동력 × 높이 차, 토크 인자) 는 짝힘으로 받는다.
        구동 유닛 구성에서 브레이크 토크는 어댑터 링 → 보기 판에서 닫혀 외측 판으로 오지 않으므로 토크 인자는 0.
        스탠드오프는 양단 고정 기둥 M = V L / 2, 관통 볼트 M10 의 분담은 뺀다 (안전 쪽).
        """
        d = self.derived
        a_b, b_b = d["y_wheel_c"] - d["y_bogie_c"], d["y_fork_c"] - d["y_wheel_c"]
        k = a_b / (a_b + b_b)
        (x1, z1), (x2, z2) = self.bogie_standoff_points()
        xc, zc = 0.5 * (x1 + x2), 0.5 * (z1 + z2)
        couple = (k * abs(n_m * (self.x_mid - xc) + n_r * (self.x_rear - xc))
                  + k * (abs(b_m) + abs(b_r)) * abs(zc - d["z_axle"]) + torque_nmm)
        v = math.hypot(k * (abs(b_m) + abs(b_r)) / 2.0, k * (n_m + n_r) / 2.0 + couple / abs(x1 - x2))
        return self._column_sf(v, k * f_lat / 2.0, self.bogie_standoff_len, self.bogie_standoff_d)

    @property
    def bogie_standoff_len(self) -> float:
        """보기 외측 판 스탠드오프 길이: 보기 판 바깥 면 → 외측 판 안쪽 면 (R3 스페이서 층 2 를 지나 판까지)."""
        d = self.derived
        return d["y_fork_in"] + self.bogie_plate_spacer_t - (d["y_bogie_in"] + self.plate_t)

    def brake_strength(self, cases: Tuple[str, ...] = None) -> Dict[str, float]:
        """제동 케이스 안전율 (동하중 ×3, 전진·후진 정지, 전 자세·좌우 최저, 브레이크 상한). safety_factors 와 같은 키.

        포크 스탠드오프·외측 판 스탠드오프: 수직 + 제동력 합력. 브레이크 토크 반력은 구동 유닛 어댑터 링 →
        안쪽 판 (로커 판·보기 판) 에서 닫혀 포크·외측 판으로 가지 않는다 (휠축은 베어링 안에서 돈다).
        로커 면내: 접지점 힘의 P 둘레 모멘트 (수직 × 전방 암 길이 + 제동력 × 피벗 높이).
        면외 굽힘 (횡력 0.5 N) 과 타이어는 brake_detail 에 참고값으로만 낸다. 휠축·키는 wheel_shaft_check.
        """
        names = cases or tuple(self.load_cases())
        k = self.dynamic_factor
        lens = self.link_lengths()
        a, b = self.wheel_shaft_spans()["front"]
        a_b, b_b = self.wheel_shaft_spans()["bogie"]
        hub_6wd = "mid" in self.driven_wheels or "rear" in self.driven_wheels
        sf: Dict[str, float] = {}

        def put(key: str, v: float) -> None:
            sf[key] = min(v, sf.get(key, math.inf))

        for name in names:
            m, cg_x, cg_y = self.load_cases()[name]
            for direction in (1.0, -1.0):
                for ld in self.brake_wheel_loads(m, cg_x, cg_y, self._case_cg_z(name), direction).values():
                    n_f = k * math.hypot(ld["front"], ld["b_front"])
                    put("wheel_seat", self._seat_sf(n_f * max(a, b) / (a + b)))
                    r_fork = n_f / 2.0
                    v_bolt = r_fork / 2.0 + r_fork * self.fork_len / (2.0 * self.fork_standoff_dy)
                    put("fork_standoff", 0.577 * 640.0 / (v_bolt / 58.0))
                    put("fork_standoff_column", self._front_standoff_sf(n_f, 0.0))
                    m_in = k * (ld["front"] * lens["rocker_front"] + abs(ld["b_front"]) * self.z_rocker_pivot)
                    put("rocker_bending_inplane",
                        self.yield_mpa / (m_in * (self.arm_w / 2) / (self.plate_t * self.arm_w ** 3 / 12.0)))
                    if hub_6wd:
                        n_b = k * max(math.hypot(ld["mid"], ld["b_mid"]), math.hypot(ld["rear"], ld["b_rear"]))
                        put("wheel_seat", self._seat_sf(n_b * max(a_b, b_b) / (a_b + b_b)))
                        put("bogie_fork_standoff", self._bogie_standoff_sf(
                            k * ld["mid"], k * ld["rear"], k * ld["b_mid"], k * ld["b_rear"], 0.0))
        return sf

    def brake_detail(self, cases: Tuple[str, ...] = None) -> Dict[str, float]:
        """제동 케이스 참고값: 최대 휠 하중·제동력 합·차체 모멘트, 판정에 넣지 않은 타이어·면외 굽힘 안전율."""
        names = cases or tuple(self.load_cases())
        k = self.dynamic_factor
        n_max = f_b = m_body = 0.0
        for name in names:
            m, cg_x, cg_y = self.load_cases()[name]
            for direction in (1.0, -1.0):
                for ld in self.brake_wheel_loads(m, cg_x, cg_y, self._case_cg_z(name), direction).values():
                    n_max = max(n_max, ld["front"], ld["mid"], ld["rear"])
                    f_b = max(f_b, abs(ld["f_brake"]))
                    m_body = max(m_body, abs(ld["m_body"]))
        f_lat = 0.5 * n_max * k
        sigma_out = f_lat * self.link_lengths()["rocker_front"] * (self.plate_t / 2) \
            / (self._outplane_width() * self.plate_t ** 3 / 12.0)
        return {"n_max": n_max, "f_brake": f_b, "m_body": m_body,
                "wheel": self.wheel_load_n / (n_max * k),
                "rocker_bending_outplane": self.yield_mpa / sigma_out}

    # ------------------------------------------------------------------
    # 차동 경로 (C5)
    # ------------------------------------------------------------------
    def _case_cg_z(self, name: str) -> float:
        """하중 케이스 CG 높이 (mm). 구동체 body_cg_z, 팔·툴 arm_cg_z."""
        if name == "vehicle_only":
            return self.body_cg_z
        m_pay = self.arm_mass_kg + self.tool_mass_kg
        z_pay = self.transport_arm_cg[2] if name == "transport" else self.arm_cg_z
        return (self.robot_mass_kg * self.body_cg_z + m_pay * z_pay) / (self.robot_mass_kg + m_pay)

    def diff_link_force(self, cases: Tuple[str, ...] = None, slope: bool = True) -> Dict[str, float]:
        """링크 1 개 축력 (N, 동하중 포함), 전 케이스·오르막/내리막 최악.

        차체 자유물체도: 로커 피벗 힘은 피벗 축을 지나므로, 피벗 축 둘레 차체 모멘트는 차동 바 → 링크 2 개
        (상방 암 높이) 로만 받는다 → F = M / (2 × 상방 암). 구동 유닛은 로커·보기 판에 달려 있어 구동·제동 토크
        반력은 차체로 오지 않고 구동 구성과 무관하다. 평지 팔 모멘트 + 경사 분력 × 피벗 위 CG 높이.
        평지 비상정지 (brake_wheel_loads, 전진·후진, 브레이크 상한) 의 팔 모멘트 + 제동력 합 × 피벗 위 CG 높이도 본다 (C9).
        slope=False 는 비상정지 케이스만 (C9-brake-structure).
        """
        names = cases or tuple(self.load_cases())
        th = math.radians(self.diff_slope_deg)
        worst = 0.0
        for name in names:
            m, cg_x, _ = self.load_cases()[name]
            h = self._case_cg_z(name) - self.z_rocker_pivot
            for sgn in (1.0, -1.0):
                if slope:
                    worst = max(worst, abs(m * 9.81 * (math.cos(th) * cg_x + sgn * math.sin(th) * h)))
                # 평지 비상정지 (C9): 제동력 합이 피벗 위 CG 높이에서 차체를 숙인다 (전진·후진)
                ld = self.brake_wheel_loads(m, cg_x, self.load_cases()[name][2], self._case_cg_z(name), sgn)
                worst = max(worst, abs(ld["left"]["m_body"]))
        up = self.link_lengths()["rocker_upright"]
        return {"m_body": worst, "f_static": worst / (2.0 * up),
                "f_link": worst / (2.0 * up) * self.dynamic_factor}

    def _diff_link_tilt(self) -> Tuple[float, float]:
        """로커 스윙 끝에서 링크 기울기의 (수직, 횡) 분력비 — 바 면외 굽힘·축력을 만든다."""
        th = math.radians(self.diff_travel_deg)
        phi, _ = self.differential_response(th)
        half = self.derived["diff_bar_half_len"]
        dz = self.z_diff_bar - self.upright_top(th)[1]
        dy = half * (1.0 - math.cos(phi))
        return dz / self.diff_link_len, dy / self.diff_link_len

    def diff_bar_stress(self, f_link: float) -> float:
        """차동 바 최대 응력 (MPa): 면내 + 면외 굽힘 + 축력, 패드 끝·볼트 줄·패드 중심 단면.

        양 끝 링크 힘은 평형상 항상 같고 중앙 핀이 2F 를 받는 3 점 굽힘. 홀더 플랜지의 보강은 빼서 안전 쪽.
        """
        half, t = self.derived["diff_bar_half_len"], self.diff_bar_t
        tilt_v, tilt_h = self._diff_link_tilt()
        hold = BEARING_HOLDERS[12]
        r_pad, r_seat, r_tap = self.diff_pad_d / 2, hold["D"] / 2, hold["tap"] / 2
        by = hold["pcd"] / 2 * math.sin(math.radians(45))   # 볼트 줄 (45° 배치)
        bx = hold["pcd"] / 2 * math.cos(math.radians(45))

        def half_w(y: float) -> float:
            taper = self.diff_bar_root_w - (self.diff_bar_root_w - self.diff_bar_w) * y / half
            chord = math.sqrt(max(r_pad ** 2 - y ** 2, 0.0))
            return max(taper / 2, chord)

        def stress(y: float, voids: Tuple[Tuple[float, float], ...], t: float = t) -> float:
            """y 단면, voids: X 양쪽 대칭 구멍 구간 (x0, x1). t: 단면 두께 (자리파기 구간은 얇게)."""
            c = half_w(y)
            i_in = 2 * t * c ** 3 / 3 - sum(2 * t * (x1 ** 3 - x0 ** 3) / 3 for x0, x1 in voids)
            width = 2 * c - sum(2 * (x1 - x0) for x0, x1 in voids)
            m = f_link * (half - y)
            return (m * c / i_in                                   # 면내
                    + m * tilt_v * (t / 2) / (width * t ** 3 / 12)  # 면외
                    + f_link * tilt_h / (width * t))                # 축력

        seat_at_bolt = math.sqrt(r_seat ** 2 - by ** 2)
        t_seat = t - self.diff_holder_recess           # 플랜지 자리파기 아래 (구멍 단면 전체를 얇게 보아 안전 쪽)
        taper = (r_pad + (half - r_pad) * i / 20.0 for i in range(20))          # 패드 끝 → 끝단 테이퍼 구간
        return max(
            stress(0.0, ((0.0, r_seat),), t_seat),                               # 패드 중심 (홀더 구멍)
            stress(by, ((0.0, seat_at_bolt), (bx - r_tap, bx + r_tap)), t_seat), # 볼트 줄
            *(stress(y, ()) for y in taper),                                     # 패드 끝·테이퍼 전 단면
        )

    def diff_strength(self, cases: Tuple[str, ...] = None, slope: bool = True) -> Dict[str, float]:
        """차동 경로 안전율 (항복 기준, 동하중 포함, 15° 경사·비상정지). diff_path = 바·링크·볼트·포스트·핀·베어링 최저.

        slope=False 면 비상정지 케이스만 (브레이크 상한의 구조 판정 C9-brake-structure).
        """
        f = self.diff_link_force(cases, slope)["f_link"]
        _, tilt_h = self._diff_link_tilt()
        f2 = 2.0 * f                                 # 중앙 핀·포스트 수평력
        hold = BEARING_HOLDERS[12]
        sf: Dict[str, float] = {}
        sf["diff_bar"] = self.yield_mpa / self.diff_bar_stress(f)

        # 링크: M8 나사부 인장 (As 36.6) 과 Ø8 좌굴 (양단 핀, 중심간 길이, 강재 E 205 GPa)
        i_rod = math.pi * self.link_rod_d ** 4 / 64.0
        p_cr = math.pi ** 2 * 205000.0 * i_rod / self.diff_link_len ** 2
        sf["diff_link"] = min(self.link_rod_yield * 36.6 / f, p_cr / f)
        # 로커 쪽 로드엔드 M8 볼트: 로커 판 안쪽 면에서 외팔 굽힘 (골지름 6.47)
        sf["diff_rod_bolt"] = self.rod_bolt_yield / (f * self.rod_end_arm / (math.pi * 6.47 ** 3 / 32.0))
        # 바 쪽 클레비스 핀 M8 (골지름 6.47): 귀 중심 간 단순지지, 내륜 폭에 고른 하중 굽힘 + 양쪽 전단.
        # 바 끝 Al 구멍: GE8E 외륜 (D × C) 면압
        span = self.diff_bar_t + 2 * self.clevis_gap + self.clevis_ear_t
        m_pin = f / 2.0 * (span / 2.0 - self.diff_eye_b / 4.0)
        z_pin = math.pi * 6.47 ** 3 / 32.0
        tau_pin = f / (2.0 * math.pi * 6.47 ** 2 / 4.0)
        sf["diff_bar_eye"] = min(self.clevis_pin_yield / math.hypot(m_pin / z_pin, math.sqrt(3.0) * tau_pin),
                                 self.yield_mpa / (f / (self.diff_eye_d * self.diff_eye_c)))

        # 핀 Ø12: 기둥 끝 단면, 하중은 바 중면 높이 (굽힘 + 전단 von Mises)
        z_bottom = self.diff_holder_top_z - hold["L"]
        z_col = z_bottom - 2.0
        sigma = f2 * (self.z_diff_bar - z_col) / (math.pi * 12.0 ** 3 / 32.0)
        tau = f2 / (math.pi * 12.0 ** 2 / 4.0)
        sf["diff_pin"] = self.diff_pin_yield / math.hypot(sigma, math.sqrt(3.0) * tau)
        # 기둥 Ø32: 베이스 판 윗면 (높이 10) 단면
        z_top = self.z_frame_top_rail + self.frame_profile / 2
        sf["diff_post"] = self.diff_post_yield / (f2 * (self.z_diff_bar - (z_top + 10.0))
                                                  / (math.pi * 32.0 ** 3 / 32.0))
        # 6001 베어링: 바 중면 위치로 두 베어링 분담 (쪽당 큰 쪽, 바 중면이 위·아래 어느 쪽으로 치우쳐도)
        z_low = z_bottom + hold["l"] + BEARINGS[12]["width"] / 2
        z_high = z_bottom + hold["L"] - hold["l"] - BEARINGS[12]["width"] / 2
        share = max(z_high - self.z_diff_bar, self.z_diff_bar - z_low) / (z_high - z_low)
        sf["diff_bearing"] = BEARINGS[12]["load"] / (f2 * share)
        # 상방 암: 링크 힘 면내 + 링크 횡분력 면외 (플레이트 두께) + 로드엔드 Y 오프셋 비틀림 (von Mises)
        up = self.link_lengths()["rocker_upright"]
        sigma_up = (f * up / (self.plate_t * self.link_w ** 2 / 6.0)
                    + f * tilt_h * up / (self.link_w * self.plate_t ** 2 / 6.0))
        beta = (1.0 - 0.63 * self.plate_t / self.link_w) / 3.0          # 직사각 단면 비틀림 계수
        tau_up = f * (self.rod_end_arm + self.plate_t / 2) / (beta * self.link_w * self.plate_t ** 2)
        sf["diff_rocker_upright"] = self.yield_mpa / math.hypot(sigma_up, math.sqrt(3.0) * tau_up)
        # 크로스멤버: 양단 단순지지 수평 굽힘, HFS5-4040 I 8.89e4 (rocker_bogie_cad.HFS5_4040 카탈로그 값).
        # 하중은 베이스 판 볼트 줄 (Y ±diff_base_bolt_y, 안쪽 쌍이 있으면 ±diff_base_bolt_y_inner 와 고르게) 에 반씩
        # → M = f2/2 × (span/2 − 볼트 Y 평균) (안쪽 쌍은 하중점을 경간 중앙 쪽으로 옮겨 보수적)
        span = 2 * (self.frame_half_w - self.frame_profile)
        y_bolts = [self.diff_base_bolt_y] + ([self.diff_base_bolt_y_inner] if self.diff_base_bolt_y_inner > 0 else [])
        m_cross = f2 / 2.0 * (span / 2.0 - sum(y_bolts) / len(y_bolts))
        sf["diff_crossmember"] = self.frame_yield_mpa / (m_cross / (8.89e4 / 20.0))
        sf["diff_path"] = min(sf.values())

        # 포스트 T너트 (M5 ×4, 안쪽 쌍이 있으면 ×8, 홈 X ±10): 바 높이 수평력 모멘트, 베이스 판 끝 (X ±40) 지렛점 → 판정 기준 2.0
        lever_far, lever_near = 40.0 + self.hfs5_slot_offset, 40.0 - self.hfs5_slot_offset
        m_base = f2 * (self.z_diff_bar - z_top)
        t_nut = m_base * lever_far / (2.0 * len(y_bolts) * (lever_far ** 2 + lever_near ** 2))   # 줄마다 너트 2 × 쌍 수
        sf["diff_post_tnut"] = self.tnut_allow_n / t_nut
        return sf

    # ------------------------------------------------------------------
    # 차체 피벗 체결 (C6) · 피벗 재설계 P2 (Q4·C5·C6, 2026-11-08, 잠정)
    # ------------------------------------------------------------------
    @property
    def tnut_allow_n(self) -> float:
        """T너트 1 개 허용 인장 (N) — 홈 립 굽힘 항복 손계산 (잠정).

        립 양쪽, 하중 P/2 × 팔 tnut_lip_arm, 유효 길이 = 너트 길이 + 2 × 팔 (45° 퍼짐).
        카탈로그는 허용 하중을 게재하지 않는다. 참고 토크 6.8 N·m 의 축력 약 6.8 kN (K 0.2) 보다 훨씬 보수적이다.
        """
        length = self.tnut_len + 2.0 * self.tnut_lip_arm
        return self.frame_yield_mpa * length * self.tnut_lip_t ** 2 / 6.0 * 2.0 / self.tnut_lip_arm

    def pivot_geometry(self) -> Dict[str, float]:
        """P2 피벗의 Y 위치 (좌측, mm): 축 뿌리 단면 (클램프 바깥 면), 테이퍼 롤러 베어링 중심 (로커 판·바깥 판 구멍,
        컵이 판 안쪽으로 3 돌출), 보기 6004 중심 (보기 판·보기 외측 판), 보기 축 고정점 (로커 판·바깥 판 중면)."""
        d = self.derived
        t, bw = ROCKER_TRB["width"], BOGIE_BEARING["width"]
        y_r_out = d["y_rocker_in"] + self.plate_t
        y_o_out = d["y_inner_fork_in"] + self.plate_t
        return {"y_clamp_out": self.frame_half_w + self.pivot_web_t,
                "y_trb_in": y_r_out - t / 2, "y_trb_out": y_o_out - t / 2,
                "y_bb_in": d["y_bogie_in"] + bw / 2, "y_bb_out": d["y_fork_in"] - 2.0 + bw / 2,
                "y_bc_in": d["y_rocker_c"], "y_bc_out": d["y_inner_fork_c"],
                "spindle_end": y_o_out + self.spindle_nut_w + 2.0}

    def _side_split(self, w_s: float, m_side: float) -> Dict[str, float]:
        """한쪽 수직 하중 w_s 와 차동 링크로 들어오는 피치 모멘트 m_side 로 세 휠 하중 (wheel_loads 와 같은 식)."""
        x_f, x_m, x_r = self.x_front, self.x_mid, self.x_rear
        x_b, x_p = self.x_bogie_pivot, self.x_rocker_pivot
        k = (x_b - x_r) / (x_m - x_b)
        n_f = (m_side + w_s * (x_p - x_b)) / (x_f - x_b)
        n_r = (w_s - n_f) / (1.0 + k)
        return {"front": n_f, "mid": k * n_r, "rear": n_r}

    def pivot_load_sets(self, cases: Tuple[str, ...] = None) -> List[Dict[str, object]]:
        """한쪽 현가 (로커 + 보기) 외력 집합, 차량 좌표, 동하중 × dynamic_factor.

        kind:
          vertical  평지 수직 하중 (wheel_loads), 전 케이스.
          slope     횡경사 pivot_slope_deg (S6·S8 15°) 정지·주행, 전 케이스·양 방향. 수직은 cos, 좌우 하중 이동
                    W sinθ h / (2 y_wheel) (지면 기준, h = 케이스 CG 높이), 횡력은 휠마다 tanθ × N (마찰이 하중에 비례),
                    방향은 오르막 쪽 (아래쪽 현가는 안쪽, 위쪽 현가는 바깥쪽).
          turn      S9 제자리 선회 (운반 자세 TRANSPORT_CASES 만, 팔 전개 중 주행 금지), 양 방향. 중간 축 기준 스키드
                    (traction_check.turn_margin 과 같은 모델): 앞·뒤 휠은 횡으로 μ N 끌림 (반대 방향), 중간 휠 0.
                    요 평형의 종방향 힘 X = Σ x F_y / (2 y_wheel) 를 좌우 반대로, 휠마다 N 비례.
          brake     평지 비상정지 (brake_wheel_loads, 브레이크 상한), 전 케이스·전후진.
        링크 힘은 로커 피치 평형 (P 축 둘레) 에서. wheels: {key: (x, y, z, Fx, Fy, Fz)}, link: (x, y, z, Fx).
        """
        names = cases or tuple(self.load_cases())
        k = self.dynamic_factor
        yw = self.derived["y_wheel_c"]
        y_p = self.derived["y_rocker_c"]
        xs = {"front": self.x_front, "mid": self.x_mid, "rear": self.x_rear}
        z_u, z_p = self.z_diff_bar, self.z_rocker_pivot
        out: List[Dict[str, object]] = []

        def emit(kind: str, name: str, side: str, n: Dict[str, float], fy: Dict[str, float],
                 fx: Dict[str, float]) -> None:
            sg = 1.0 if side == "left" else -1.0
            wheels = {w: (xs[w], sg * yw, 0.0, k * fx[w], k * fy[w], k * n[w]) for w in xs}
            m_y = sum((0.0 - z_p) * f[3] - (f[0] - self.x_rocker_pivot) * f[5] for f in wheels.values())
            link = (self.x_rocker_pivot, sg * self.derived["y_diff_link"], z_u, -m_y / (z_u - z_p))
            out.append({"kind": kind, "case": name, "side": side, "sg": sg, "wheels": wheels, "link": link})

        zero = {w: 0.0 for w in xs}
        th = math.radians(self.pivot_slope_deg)
        for name in names:
            m, cg_x, cg_y = self.load_cases()[name]
            w = m * 9.81
            for side, ld in self.wheel_loads(m, cg_x, cg_y).items():
                emit("vertical", name, side, {q: ld[q] for q in xs}, zero, zero)
            h = self._case_cg_z(name)
            wc = w * math.cos(th)
            for s in (1.0, -1.0):                         # s = +1: 좌측이 내리막 (+Y 아래쪽)
                for side, sg in (("left", 1.0), ("right", -1.0)):
                    w_s = wc / 2.0 + sg * wc * cg_y / (2.0 * y_p) + s * sg * w * math.sin(th) * h / (2.0 * yw)
                    n = self._side_split(w_s, wc * cg_x / 2.0)
                    emit("slope", name, side, n, {q: -s * math.tan(th) * n[q] for q in xs}, zero)
            for d in (1.0, -1.0):
                ld = self.brake_wheel_loads(m, cg_x, cg_y, h, d)
                for side in ("left", "right"):
                    emit("brake", name, side, {q: ld[side][q] for q in xs}, zero,
                         {q: -ld[side][f"b_{q}"] for q in xs})
            if name in self.TRANSPORT_CASES:
                wl = self.wheel_loads(m, cg_x, cg_y)
                mu = self.turn_mu
                for d in (1.0, -1.0):
                    fy = {side: {"front": -d * mu * wl[side]["front"], "mid": 0.0, "rear": d * mu * wl[side]["rear"]}
                          for side in wl}
                    x_tot = sum(xs[q] * fy[side][q] for side in wl for q in xs) / (2.0 * yw)
                    for side, sg in (("left", 1.0), ("right", -1.0)):
                        n = {q: wl[side][q] for q in xs}
                        tot = sum(n.values())
                        emit("turn", name, side, n, fy[side], {q: sg * x_tot * n[q] / tot for q in xs})
        return out

    @staticmethod
    def _resultant(forces, point) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        """힘 목록 [(x, y, z, Fx, Fy, Fz)] 의 합력과 point 둘레 모멘트."""
        fx = fy = fz = mx = my = mz = 0.0
        for x, y, z, ax, ay, az in forces:
            rx, ry, rz = x - point[0], y - point[1], z - point[2]
            fx, fy, fz = fx + ax, fy + ay, fz + az
            mx += ry * az - rz * ay
            my += rz * ax - rx * az
            mz += rx * ay - ry * ax
        return (fx, fy, fz), (mx, my, mz)

    def _two_supports(self, forces, axis_xz: Point2, y1: float, y2: float):
        """Y 축 위 두 지지 (y1, y2) 의 반경 반력 (X, Z 성분) 과 축방향 합력. 반력은 지지가 몸체에 주는 힘."""
        (fx, fy, fz), (mx, _, mz) = self._resultant(forces, (axis_xz[0], y1, axis_xz[1]))
        span = y2 - y1
        r2 = (mz / span, -mx / span)          # (X, Z): 지지 2 반력이 y1 둘레 모멘트를 지운다
        r1 = (-fx - r2[0], -fz - r2[1])
        return r1, r2, abs(fy)

    def pivot_check(self, cases: Tuple[str, ...] = None) -> Dict[str, object]:
        """P2 피벗 판정 (휠 선 편심 · 횡력 · 선회 · 제동 포함, 전 케이스·좌우 최악).

        rocker_shaft_at_support : 고정 축 Ø25 (중공 spindle_bore) 클램프 바깥 면 단면, 굽힘 √(Mx² + Mz²), σy 785
        rocker_bearing          : 32005X 한 쌍 (로커 판·바깥 판), 정적 s0 = C0 / max(Fr, 0.5 Fr + Y0 Fa), Fa 는 한쪽이 다 받음
        bogie_bearing           : 6004ZZ 두 개 (보기 판·보기 외측 판), s0 = C0 / max(Fr, 0.6 Fr + 0.5 Fa)
        bogie_shaft             : 보기 축 Ø20 (중공 bogie_shaft_bore, σy 785), 로커 판·바깥 판 양쪽 고정, 바깥 6004 는 내밀이
        bogie_shaft_seat        : 보기 축 고정 구멍 (Al 6061 판 12t) 면압
        pivot_clamp_seat        : 축 뿌리 (Ø32, 클램프 28 길이) 의 7075 구멍 면압, p = 6M/(d L²) + 4V/(d L)
        """
        names = cases or tuple(self.load_cases())
        g = self.pivot_geometry()
        px, pz = self.x_rocker_pivot, self.z_rocker_pivot
        bx, bz = self.x_bogie_pivot, self.z_bogie_pivot
        d_o, d_i = self.spindle_d, self.spindle_bore
        z_sp = math.pi * (d_o ** 4 - d_i ** 4) / (32.0 * d_o)
        bo, bi = self.bogie_shaft_d, self.bogie_shaft_bore
        z_bs = math.pi * (bo ** 4 - bi ** 4) / (32.0 * bo)
        l_root = self.pivot_web_t
        a1, a2 = g["y_bc_in"], g["y_bc_out"]
        q1, q2 = g["y_bb_in"], g["y_bb_out"]
        res: Dict[str, object] = {}
        by_kind: Dict[str, Dict[str, float]] = {}

        def put(kind: str, key: str, v: float, low: bool = True) -> None:
            dk = by_kind.setdefault(kind, {})
            if key not in dk or (v < dk[key] if low else v > dk[key]):
                dk[key] = v

        for st in self.pivot_load_sets(names):
            kind, sg = st["kind"], st["sg"]
            wheels = list(st["wheels"].values())
            lx, ly, lz, lf = st["link"]
            rocker = wheels + [(lx, ly, lz, lf, 0.0, 0.0)]
            # 고정 축 뿌리 단면 (클램프 바깥 면)
            f_root, m_root = self._resultant(rocker, (px, sg * g["y_clamp_out"], pz))
            m_b = math.hypot(m_root[0], m_root[2])
            put(kind, "m_root_nm", m_b / 1000.0, low=False)
            put(kind, "rocker_shaft_at_support", self.spindle_yield / (m_b / z_sp))
            v_sh = math.hypot(f_root[0], f_root[2])
            p_seat = 6.0 * m_b / (self.spindle_root_d * l_root ** 2) + 4.0 * v_sh / (self.spindle_root_d * l_root)
            put(kind, "pivot_clamp_seat", self.pivot_clamp_yield / p_seat)
            # 테이퍼 롤러 베어링 (로커 판·바깥 판)
            r1, r2, fa = self._two_supports(rocker, (px, pz), sg * g["y_trb_in"], sg * g["y_trb_out"])
            fr = max(math.hypot(*r1), math.hypot(*r2))
            p0 = max(fr, 0.5 * fr + ROCKER_TRB["y0"] * fa)
            put(kind, "rocker_brg_n", fr, low=False)
            put(kind, "rocker_bearing", ROCKER_TRB["c0"] / p0)
            # 레일 쪽: 바깥 면 (Y 400) 둘레 롤 모멘트 (> 0 이면 받침·웹 위·립 접촉으로 받음), 전후력 (평행 핀)
            f_r, m_r = self._resultant(rocker, (px, sg * self.frame_half_w, pz))
            put(kind, "mx_rail_nm", sg * m_r[0] / 1000.0, low=False)
            put(kind, "mx_rail_min_nm", sg * m_r[0] / 1000.0)
            put(kind, "mz_rail_nm", abs(m_r[2]) / 1000.0, low=False)
            put(kind, "v_pivot_n", f_r[2], low=False)
            put(kind, "v_pivot_min_n", f_r[2])
            put(kind, "fx_pivot_n", abs(f_r[0]), low=False)
            put(kind, "fy_pivot_n", abs(f_r[1]), low=False)
            # 보기: 6004 두 개 → 축 (양쪽 고정, 바깥 베어링 내밀이)
            bogie = [st["wheels"]["mid"], st["wheels"]["rear"]]
            b1, b2, fab = self._two_supports(bogie, (bx, bz), sg * q1, sg * q2)
            frb = max(math.hypot(*b1), math.hypot(*b2))
            put(kind, "bogie_brg_n", frb, low=False)
            put(kind, "bogie_bearing", BOGIE_BEARING["c0"] / max(frb, 0.6 * frb + 0.5 * fab))
            # 축이 받는 힘 Q = −반력, 고정점 a1·a2 단순지지 + 바깥 베어링 내밀이 (|Y| 좌표)
            qa, qb = (-b1[0], -b1[1]), (-b2[0], -b2[1])
            s1 = tuple(((q2 - a2) * qb[i] + (q1 - a2) * qa[i]) / (a2 - a1) for i in (0, 1))
            s2 = tuple(-(qa[i] + qb[i]) - s1[i] for i in (0, 1))
            m_out = math.hypot(*qb) * (q2 - a2)
            m_mid = math.hypot(*s1) * (q1 - a1)
            m_bs = max(m_out, m_mid)
            put(kind, "bogie_shaft_m_nm", m_bs / 1000.0, low=False)
            put(kind, "bogie_shaft", self.bogie_shaft_yield / (m_bs / z_bs))
            seat = max(math.hypot(*s1), math.hypot(*s2)) / (bo * self.plate_t)
            put(kind, "bogie_shaft_seat", self.yield_mpa / seat)

        keys_low = ("rocker_shaft_at_support", "pivot_clamp_seat", "rocker_bearing", "bogie_bearing", "bogie_shaft",
                    "bogie_shaft_seat")
        for key in keys_low + ("mx_rail_min_nm", "v_pivot_min_n"):
            res[key] = min(v[key] for v in by_kind.values())
        for key in ("m_root_nm", "rocker_brg_n", "mx_rail_nm", "mz_rail_nm", "v_pivot_n", "fx_pivot_n", "fy_pivot_n",
                    "bogie_brg_n", "bogie_shaft_m_nm"):
            res[key] = max(v[key] for v in by_kind.values())
        res["governing"] = {key: min(by_kind, key=lambda kk: by_kind[kk][key]) for key in keys_low}
        res["by_kind"] = by_kind
        # 레일 접촉 (잠정 손계산, C7 확인): 롤 모멘트는 웹 위 접촉 (레일 바깥 면 윗 랜드 Z 약 326) 과 립 접촉 (안쪽 면
        # 아랫 랜드 Z 약 294) 의 짝힘, 요 모멘트는 웹·립의 X 양 끝 짝힘 (팔 2/3 × 길이)
        lever = self.frame_profile - 7.5
        res["rail_couple_n"] = res["mx_rail_nm"] * 1000.0 / lever
        res["rail_line_n_mm"] = res["rail_couple_n"] / (2.0 * self.pivot_clamp_x)
        res["yaw_contact_n"] = res["mz_rail_nm"] * 1000.0 / (2.0 * self.pivot_clamp_x * 2.0 / 3.0)
        res["contact_holds"] = res["mx_rail_min_nm"] > 0.0 and res["v_pivot_min_n"] > 0.0
        return res

    def pivot_fixing(self, cases: Tuple[str, ...] = None) -> Dict[str, float]:
        """로커 피벗 체결 (C6), P2 클램프.

        주행·정지 하중 (수직·롤·요·횡력) 은 클램프 ↔ 레일 접촉 (받침이 레일 아랫면, 웹 위가 바깥 면, 립이 안쪽 면) 이
        받는다 (pivot_check 의 롤 모멘트가 모든 케이스에서 바깥쪽 들림 방향이고 수직력이 위 방향일 때, contact_holds).
        T너트 (웹 M5 + HNTT5-5, 홈 Z 300·320 × X ±pivot_tnut_x) 는 현가 매달림만 받는다: 차체를 들거나 휠이 빠질 때
        한쪽 현가 질량 susp_side_kg × 동하중, 하중점 로커 판 중면 (보수) → 바깥 면 둘레 모멘트를 레일 바깥 면 아랫 랜드
        (Z 약 292) 지렛점의 볼트 두 줄이 선형 분담. 아래로 당기는 힘은 볼트 전단·마찰.
        전후력은 평행 핀 Ø5 ×2 (레일 가운데 리브) 가 받는다.
        """
        names = cases or tuple(self.load_cases())
        pc = self.pivot_check(names)
        w_h = self.susp_side_kg * 9.81 * self.dynamic_factor
        m_h = w_h * (self.derived["y_rocker_c"] - self.frame_half_w)
        z_f = (self.z_frame_low_rail - self.frame_profile / 2 + 2.0) - self.z_rocker_pivot      # 지렛점 (P 기준)
        rows = (0.0, 2.0 * self.hfs5_slot_offset)                                              # Z 300, 320
        levers = [r - z_f for r in rows]
        n_row = 2 * len(self.pivot_tnut_x)
        t_bolt = m_h * max(levers) / (n_row * sum(lv * lv for lv in levers))
        f_x = pc["fx_pivot_n"]
        pin_area = math.pi * self.stop_pin_d ** 2 / 4.0
        tau_pin = f_x / 2.0 / pin_area
        bearing = f_x / 2.0 / (self.stop_pin_d * self.rail_rib_t)
        v = pc["v_pivot_n"]
        return {
            "v_max": v, "f_x": f_x, "f_y": pc["fy_pivot_n"], "mx_rail_nm": pc["mx_rail_nm"], "mz_rail_nm": pc["mz_rail_nm"],
            "contact_holds": pc["contact_holds"], "w_hang": w_h, "m_hang_nm": m_h / 1000.0,
            "t_bolt": t_bolt, "allow": self.tnut_allow_n, "margin": self.tnut_allow_n / t_bolt,
            "stop_pin_sf": min(0.577 * 235.0 / tau_pin, self.frame_yield_mpa / bearing),   # 핀 SS400 상당 σy 235 가정 (잠정)
            "rail_couple_n": pc["rail_couple_n"], "rail_line_n_mm": pc["rail_line_n_mm"],
            "yaw_contact_n": pc["yaw_contact_n"],
            # C7 인계: 레일 자체 굽힘 (기둥 사이 단순지지 960, 판정 항목 아님)
            "rail_bending_sf": self.frame_yield_mpa / (v * 960.0 / 4.0 / (8.89e4 / 20.0)),
        }

    def rocker_bearing_y(self) -> Tuple[float, ...]:
        """로커 피벗 베어링 중심 Y (P2): 로커 판·바깥 판의 32005X."""
        g = self.pivot_geometry()
        return g["y_trb_in"], g["y_trb_out"]

    def pivot_overhang(self, cases: Tuple[str, ...] = None) -> Dict[str, object]:
        """휠 선 편심 판정 (2026-11-08 게이트 Q4-pivot-*-overhang, C6-pivot-tnut-overhang 의 키).

        P2 뒤로는 게이트 식 (safety_factors 의 rocker_shaft_at_support·rocker_bearing·bogie_bearing·pivot_tnut) 이
        휠 선 편심 (휠 3 개 접지 Y = y_wheel_c), 지면 높이 횡력 (15° 횡경사), 선회 요 모멘트, 제동력을 직접 넣으므로
        여기 값과 같다. 키는 게이트가 참조하므로 그대로 둔다. lateral: 하중 종류별 (vertical·slope·turn·brake) 최저값.
        """
        names = cases or tuple(self.load_cases())
        pc = self.pivot_check(names)
        fix = self.pivot_fixing(names)
        g = self.pivot_geometry()
        return {"shaft_sf": pc["rocker_shaft_at_support"], "shaft_sf_gate": pc["rocker_shaft_at_support"],
                "m_clamp_nm": pc["m_root_nm"], "y_clamp": g["y_clamp_out"],
                "bearing_y": self.rocker_bearing_y(), "bearing_max_n": pc["rocker_brg_n"],
                "bearing_sf": pc["rocker_bearing"],
                "tnut_bolt_n": fix["t_bolt"], "tnut_margin": fix["margin"],
                "bogie_shaft_m_nm": pc["bogie_shaft_m_nm"], "bogie_shaft_sf_785": pc["bogie_shaft"],
                "bogie_bearing_sf": pc["bogie_bearing"], "bogie_bearing_max_n": pc["bogie_brg_n"],
                "clamp_seat_sf": pc["pivot_clamp_seat"], "bogie_shaft_seat_sf": pc["bogie_shaft_seat"],
                "governing": pc["governing"], "lateral": pc["by_kind"]}

    # ------------------------------------------------------------------
    # 기구학: 차동 바 연동
    # ------------------------------------------------------------------
    def upright_top(self, theta: float) -> Tuple[float, float]:
        """로커가 피벗 기준 theta(rad, 전방 상승 +) 회전했을 때 U점 (X, Z)."""
        length = self.link_lengths()["rocker_upright"]
        # 로커 전방이 올라가면(θ>0) 상방 암 끝은 후방(-X)으로 이동
        return (
            self.x_rocker_pivot - length * math.sin(theta),
            self.z_rocker_pivot + length * math.cos(theta),
        )

    def _link_residual(self, theta: float, phi: float, side: float) -> float:
        """링크 길이 구속 잔차. side=+1 좌측, -1 우측."""
        ux, uz = self.upright_top(theta)
        uy = side * self.derived["y_diff_link"]     # 로커 쪽 로드엔드 볼 중심 (판 안쪽)
        half = self.derived["diff_bar_half_len"]
        # 차동 바: Z축 회전 phi (위에서 봤을 때 반시계 +). 좌측 끝(+Y)은 -X 로 이동.
        bx = self.derived["x_diff_pivot"] - side * half * math.sin(phi)
        by = side * half * math.cos(phi)
        bz = self.z_diff_bar
        return math.dist((ux, uy, uz), (bx, by, bz)) - self.diff_link_len

    def differential_response(self, theta_left: float) -> Tuple[float, float]:
        """좌측 로커 각도가 주어졌을 때 차동 바 회전각과 우측 로커 각도를 푼다.

        Args:
            theta_left: 좌측 로커 회전각(rad).

        Returns:
            (phi_bar, theta_right) — 차동 바 Z축 회전각, 우측 로커 각도(rad).
        """
        up_len = self.link_lengths()["rocker_upright"]
        half = self.derived["diff_bar_half_len"]
        # 1차 근사 초기값: 바 끝단 X 변위 ≈ 상방 암 끝 X 변위
        ratio = max(-1.0, min(1.0, up_len * math.sin(theta_left) / half))
        phi0 = math.asin(ratio)
        phi = _bisect(lambda p: self._link_residual(theta_left, p, +1.0),
                      -math.pi / 2, math.pi / 2, x0=phi0)
        theta_r = _bisect(lambda t: self._link_residual(t, phi, -1.0),
                          -math.pi / 2, math.pi / 2, x0=-theta_left)
        return phi, theta_r

    def body_pitch(self, theta_left: float, theta_right: float) -> float:
        """차체 피치 = 좌우 로커 각도의 평균 (차동 특성)."""
        return 0.5 * (theta_left + theta_right)


def _bisect(fn, lo: float, hi: float, tol: float = 1e-9,
            x0: float = 0.0) -> float:
    """fn(x)=0 의 근을 찾는다. x0 에서 바깥쪽으로 부호 변화를 탐색한 뒤 이분한다.

    링크 길이 잔차는 V자형(비단조, 근 2개)이므로 초기 추정값 x0 에
    가장 가까운 근(물리적으로 연속인 분기)을 선택한다.
    """
    step = (hi - lo) / 720.0
    if abs(fn(x0)) < tol:
        return x0
    bracket = None
    for i in range(1, 361):
        for sgn in (+1.0, -1.0):
            x_in, x_out = x0 + sgn * (i - 1) * step, x0 + sgn * i * step
            if x_out < lo or x_out > hi:
                continue
            if (fn(x_in) < 0) != (fn(x_out) < 0):
                bracket = (min(x_in, x_out), max(x_in, x_out))
                break
        if bracket:
            break
    if bracket is None:
        raise ValueError("링크 길이 구속을 만족하는 해가 없음")
    a, b = bracket
    f_a = fn(a)
    for _ in range(100):
        m = 0.5 * (a + b)
        f_m = fn(m)
        if abs(f_m) < tol:
            return m
        if (f_a < 0) == (f_m < 0):
            a, f_a = m, f_m
        else:
            b = m
    return 0.5 * (a + b)


def report(p: SuspensionParams) -> str:
    """설계 요약 문자열을 생성한다."""
    pts = p.side_points()
    lens = p.link_lengths()
    loads = p.static_wheel_loads()
    sf = p.safety_factors()
    lines = ["=== Rocker-Bogie 설계 요약 (단위 mm, N) ===", "", "[조인트 좌표 XZ, 좌측 Y]"]
    y_map = {"P": p.derived["y_rocker_c"], "U": p.derived["y_diff_link"],
             "B": p.derived["y_bogie_c"], "F": p.derived["y_wheel_c"],
             "M": p.derived["y_wheel_c"], "R": p.derived["y_wheel_c"]}
    for k, (x, z) in pts.items():
        lines.append(f"  {k}: X={x:7.1f}  Y={y_map[k]:6.1f}  Z={z:6.1f}")
    lines.append(f"  D: X={p.derived['x_diff_pivot']:7.1f}  Y=   0.0  "
                 f"Z={p.z_diff_bar:6.1f}   (차동 바 피벗, Z축 회전)")
    lines += ["", "[링크 길이]"]
    lines += [f"  {k:15s}: {v:7.1f}" for k, v in lens.items()]
    lines += [f"  track_width    : {p.derived['track_width']:7.1f}", "", "[정하중 (한쪽, 구동체만)]"]
    lines += [f"  {k:9s}: {v:7.1f} N" for k, v in loads.items()]
    lines += ["", "[하중 케이스 — 휠 하중 N (좌 F/M/R | 우 F/M/R), 최저 안전율]"]
    for name, (m, x, y) in p.load_cases().items():
        wl = p.wheel_loads(m, x, y)
        sf_c = p.safety_factors((name,))
        sf_c = {k: v for k, v in sf_c.items() if not k.startswith(("diff_", "pivot_"))}   # 휠 하중 항목끼리 비교
        worst = min(sf_c, key=sf_c.get)
        lines.append(f"  {name:13s} {m:5.1f} kg CG({x:6.1f},{y:6.1f})  "
                     + " | ".join("/".join(f"{wl[s][k]:4.0f}" for k in ("front", "mid", "rear")) for s in wl)
                     + f"   {worst} {sf_c[worst]:.2f}")
    lines += ["", f"[안전율 (전 케이스 최저, 동하중 ×{p.dynamic_factor:.0f})]"]
    lines += [f"  {k:24s}: {v:5.2f}" for k, v in sf.items()]
    fix = p.pivot_fixing()
    pc = p.pivot_check()
    lines += ["", "[피벗 P2 (동하중 포함, 수직·15° 횡경사·선회·제동 최악)]",
              f"  로커 축 뿌리 굽힘       : {pc['m_root_nm']:7.0f} N·m  (축 {pc['rocker_shaft_at_support']:.2f})",
              f"  32005X 최대 반경 하중   : {pc['rocker_brg_n']:7.0f} N    (s0 {pc['rocker_bearing']:.2f})",
              f"  보기 6004 최대 반경 하중: {pc['bogie_brg_n']:7.0f} N    (s0 {pc['bogie_bearing']:.2f})",
              f"  보기 축 굽힘            : {pc['bogie_shaft_m_nm']:7.0f} N·m  (축 {pc['bogie_shaft']:.2f})",
              f"  지배 하중               : " + ", ".join(f"{k} {v}" for k, v in pc["governing"].items()),
              "", "[차체 피벗 체결 (P2 클램프 접촉, N)]",
              f"  수직력 V 최대            : {fix['v_max']:7.0f}",
              f"  레일 바깥 면 롤 / 요 모멘트: {fix['mx_rail_nm']:5.0f} / {fix['mz_rail_nm']:5.0f} N·m  "
              f"(접촉 유지 {'예' if fix['contact_holds'] else '아니오'})",
              f"  레일 접촉 짝힘 (선하중)  : {fix['rail_couple_n']:7.0f}  ({fix['rail_line_n_mm']:.0f} N/mm)",
              f"  T너트 (현가 매달림)      : {fix['t_bolt']:7.0f}  (허용 {fix['allow']:.0f}, 여유 {fix['margin']:.2f})",
              f"  전후력 (핀 2 개가 받음)  : {fix['f_x']:7.0f}"]
    return "\n".join(lines)


if __name__ == "__main__":
    print(report(SuspensionParams()))
