"""J2 어깨 조인트 — NEMA23 + 1:5 유성 전단 + 1:50 사이클로이드 감속기 + 전자 브레이크 + 가스 스프링 밸런서.

좌표계: 조인트 회전축 = Y축 (팔 피치). 모터는 -Y 쪽, 출력 플랜지(상완 연결)는 +Y 쪽.
단위 mm.

J2 입력 열 (2026-11-06, docs/reducer-design.md 10절): 모터 23HS45-4204S (Ø10 축) → 유성 TQEG23-G5-D10 (1:5,
출력 Ø14 키) → 입력 슬리브 (Ø14 키 보어 + Ø8 스터브, 강) → 캠 보어 Ø8. 슬리브 스터브가 예전 모터 축 자리
(Z 0~21) 를 그대로 차지하므로 감속기 안쪽 적층은 바뀌지 않는다. 유성은 전단 어댑터판으로 J1 브라켓에 붙는다.
J3 는 전단 없이 모터 축이 캠에 바로 들어간다 (변경 없음). J1 (2026-11-06) 은 J3 와 같은 감속부에 57×113 모터 (`j1_params`).

출력: output/shoulder/ — parts/*.step, shoulder_assembly.step, *.png, cycloid_disc.dxf,
      design_summary.txt (감속기 파라미터, 가스 스프링 기하)
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cadquery as cq

# 어댑터 플레이트 두께 — 모터 전면과 링 하우징 사이. 조립에 따라 J1 브라켓(J2)이나
# 전완판(J3)이 이 자리를 대신한다.
ADAPTER_T = 10.0
# 캠 보어에 들어가는 축의 돌출 길이 (Z=0 기준). J3: 모터 축, NEMA23 일반값 → 잠정 (D2 선정 후 교체).
# J2: 입력 슬리브 스터브 (자체 가공품, 치수 = 설계값). 두 관절이 같은 캠·보어를 쓰도록 같은 값으로 둔다
MOTOR_SHAFT_L = 21.0
MOTOR_BOSS_D = 38.1             # NEMA23 표준 파일럿
MOTOR_BOSS_H = 1.6
ADAPTER_BORE_D = 40.0           # J1 브라켓·전완판·어댑터 공통 보어 (base_joint, arm_assembly)
# 출력 핀 길이·박힘 (저널 면 ~ 핀 끝, 막힘 구멍 깊이 = 박힘 + 0.4) 은 관절별 ShoulderParams.out_pin_l / out_pin_seat
OUT_PIN_FIT = "H7/n6"           # 출력 핀 ↔ Al 저널 끼워맞춤 + 혐기성 고정제 (Loctite 638 상당), 잠정 (Q7)
OUT_PIN_FIT_MAX = 0.019         # 위 끼워맞춤 최대 죔새 mm: Ø8 H7 0/+15, n6 +10/+19 µm (JIS B 0401)
# J2 핀 부시 (M3, 2026-11-08 `잠정`): SUJ2 담금질 연삭 부시 Ø10 k6 / Ø8 H7, 길이 = 핀 막힘 구멍 깊이. 순서: Al 구멍
# Ø10 H7 보링 → 부시 압입 + 혐기성 고정제 → 핀 Ø8 m6 (ISO 8734 표준 다월) 끼움 + 고정제 → 저널 마무리.
# 부시 벽이 1 mm 라 핀 죔새를 n6 (19 µm) 에서 10 µm 이하로 줄인다: 부시 안지름 Ø8 +0.005/+0.015 (연삭 지정) ↔ m6
# (+6/+15) → 죔새 최대 10 µm, 틈새 최대 9 µm 는 Loctite 638 이 채운다 (부시 원주 응력, cycloid_check.flange_checks)
PIN_BUSH_FIT = "H7/k6"
PIN_BUSH_FIT_MAX = 0.010        # Ø10 H7 0/+15, k6 +1/+10 µm → 최대 죔새 10 µm (JIS B 0401)
PIN_IN_BUSH_FIT = "Ø8 +0.005/+0.015 / m6"
PIN_IN_BUSH_FIT_MAX = 0.010     # 부시 안지름 +5/+15, m6 +6/+15 µm → 최대 죔새 10 µm
PIN_BUSH_MATERIAL = "SUJ2 담금질 (연삭 완성)"
RING_CEIL_T = 3.0               # 링 핀 포켓 위 천장 최소 두께 — 이 위로 링 하우징 외경을 줄인다 (경량화)
# 출력 플랜지·칼라 재질. 강재(S45C)에서 Al 7075-T651 로 변경: 판정은 cycloid_check.flange_checks
OUTPUT_FLANGE_MATERIAL = "Al 7075-T651"


@dataclass(frozen=True)
class BearingSpec:
    """구매 베어링 치수·정격. 치수 d·D·B 는 ISO 15 계열, 정격은 표기한 출처 값 (mm, N)."""

    name: str
    d: float
    D: float
    B: float
    Cr: float
    C0: float
    da_min: float       # 내륜 어깨 최소 지름
    da_max: float       # 내륜 어깨 최대 지름 (실드·시일 간섭 한계)
    Da_max: float       # 외륜 어깨 최대 지름
    D2: float           # 외륜 안쪽 리세스 지름 (외륜 어깨는 이보다 커야 함)
    source: str
    status: str


# 정격은 브랜드마다 달라 가장 보수적인 값을 쓴다. 조달 브랜드 확정 전까지 잠정.
BRG_6002 = BearingSpec("6002", 15.0, 32.0, 9.0, 5600.0, 2850.0, 17.0, 18.5, 30.0, 28.2,
                       "치수·어깨: SKF 6002-2RSH (coolenbearings.com, 2026-11-06). "
                       "Cr: 유통사 5.6 kN (SKF 5.85, FAG 6.3 중 최저)", "잠정")
# 6202 (J2 캠 베어링, 2026-11-06 사용자 결정으로 6002 에서 교체): SKF 6202-2RS Cr 8.06 kN, C0 3.75 kN, 48 g
# (123bearing.co.uk, 2026-11-06 확인). 다른 브랜드 정격은 확인하지 않음 (미확인). 어깨값 da·Da·D2 는 페이지에 없어
# 6002 와 같은 내륜 어깨 (내경 같음, 6202 내륜이 더 두꺼워 보수) 와 6002 의 외경 차이 (D−2, D−3.8) 로 추정 → 미확인
BRG_6202 = BearingSpec("6202", 15.0, 35.0, 11.0, 8060.0, 3750.0, 17.0, 18.5, 33.0, 31.2,
                       "SKF 6202-2RS 123bearing.co.uk (2026-11-06). 다른 브랜드 미확인, 어깨값 추정", "잠정(어깨값 미확인)")
BRG_6202_MASS = 0.048            # kg, 같은 출처
BRG_6901 = BearingSpec("6901", 12.0, 24.0, 6.0, 2910.0, 1460.0, 14.0, 15.8, 22.0, 21.4,
                       "SKF 61901-2Z (coolenbearings.com, 2026-11-06). NSK·NTN 은 3.2 kN", "잠정")
# 61816: d·D·B·C·C0 는 유통사 표기 (motion.com 등, 2026-11-06). 어깨값 da·Da·D2 는 데이터시트를 찾지 못해
# 61813 의 차이 (d+3.2, d+6.5, D−3.2, D−4.7) 로 추정 → 미확인. 가공 전 SKF 표로 확인 필요
BRG_61816 = BearingSpec("61816", 80.0, 100.0, 10.0, 12700.0, 11200.0, 83.2, 86.5, 96.8, 95.3,
                        "유통사 표기, 어깨값은 61813 차이로 추정", "잠정(어깨값 미확인)")
BRG_61812 = BearingSpec("61812", 60.0, 78.0, 10.0, 11400.0, 8800.0, 62.0, 65.5, 76.0, 74.1,
                        "SKF 61812-2RS1 (coolenbearings.com, 2026-11-06)", "잠정")


# ---------------------------------------------------------------------------
# 파라미터
# ---------------------------------------------------------------------------
@dataclass
class CycloidParams:
    """단단 사이클로이드 감속기 파라미터. 감속비 = 로브 수 = pins - 1."""

    pins: int = 51            # 링 핀 수 → 50:1
    r_pin_circle: float = 70  # 핀 원 반경 R  (핀 피치 2πR/N = 8.6)
    r_pin: float = 2.5        # 핀 반경 Rr → Ø5 다월핀 (핀 간격 3.6 확보)
    ecc: float = 1.0          # 편심 e  (e·N/R = 0.73) — 캠 베어링 L10 2,000 h 를 위해 0.6 에서 상향 (D5)
    disc_t: float = 11.0      # 디스크 두께 = 캠 베어링 폭 (2장, 180° 위상). J2 6202 11, J3 6002 9
    disc_gap: float = 1.0     # 디스크 사이 (캠 중앙 리브 두께)
    end_gap: float = 0.5      # 디스크 ↔ 어댑터 면, 디스크 ↔ 출력 칼라·립
    n_out_pins: int = 8       # 출력 핀 수
    r_out_pcd: float = 34.0   # 출력 핀 PCD 반경 — 핀이 출력 베어링 내경 안의 저널에 박힌다
    d_out_pin: float = 8.0    # 출력 핀 지름
    cam_brg: BearingSpec = BRG_6202       # 편심 캠 베어링 (J2 6202 15×35×11, J3 6002 15×32×9)
    d_cam_bearing: float = BRG_6202.D     # 캠 베어링 OD
    d_cam_journal: float = BRG_6202.d     # 캠 저널 = 캠 베어링 내경 (두 관절 모두 Ø15)
    w_cam_bearing: float = BRG_6202.B     # 캠 베어링 폭
    housing_t: float = 10.0
    ring_bore_offset: float = 0.2         # 링 보어 반경 = R − 이 값 (핀 포켓 물림 > 180°, 디스크 최외곽 R−Rr+2e 와 간극)
    profile_clearance: float = 0.03       # 치형 등거리 수정 (백래시·조립 여유, 잠정 — D7 실측 후 조정)
    # 디스크 경량 구멍: 출력 홀 사이 (180/n 위상), 출력 홀 원과 치형 뿌리 사이 웨브. 크기는 림 강성 판정
    # (cycloid_check.disc_web) 으로 정함. 0 개면 구멍 없음
    n_light_holes: int = 8
    d_light_hole: float = 18.0
    r_light_pcd: float = 47.0             # 경량 구멍 PCD 반경
    # 스포크 구멍 (R13, 2026-11-08 `잠정`): 출력 홀 바깥 (출력 홀과 같은 위상), 경량 구멍 사이 스포크 가운데.
    # 경량 구멍·림은 그대로라 림 강성 비 (D5 의 핀 힘 증가) 는 바뀌지 않는다. 스포크는 두 다리로 나뉜다
    # (cycloid_check.disc_web 가 다리 폭으로 판정). 0 개면 없음
    n_spoke_holes: int = 8
    d_spoke_hole: float = 9.0
    r_spoke_pcd: float = 51.0            # 스포크 구멍 PCD 반경 (림 위 살 ≥ 경량 구멍 위 살 h_min)

    @property
    def spoke_hole_phase(self) -> float:
        """스포크 구멍 위상 (deg) — 출력 홀과 같은 각 (2번 디스크를 돌려 끼워도 같은 자리)."""
        return 0.0

    @property
    def ratio(self) -> int:
        return self.pins - 1

    @property
    def pin_pitch(self) -> float:
        return 2 * math.pi * self.r_pin_circle / self.pins

    @property
    def pin_gap(self) -> float:
        """인접 핀 사이 간격 — 양수여야 하며 ≥ Rr 권장."""
        return self.pin_pitch - 2 * self.r_pin

    @property
    def disc_od(self) -> float:
        return 2 * (self.r_pin_circle - self.r_pin + self.ecc)

    @property
    def d_out_hole(self) -> float:
        """디스크 출력 홀 지름 = 핀 지름 + 2e."""
        return self.d_out_pin + 2 * self.ecc

    @property
    def ring_pin_l(self) -> float:
        """링 핀 길이 = 공간 길이 (어댑터 면 ~ 포켓 바닥 천장). J2 Ø5×24, J3 Ø5×20 (ISO 8734 표준 길이, 품번 미확정 → 잠정)."""
        return self.cavity_len

    @property
    def cavity_len(self) -> float:
        """어댑터 면 ~ 링 천장 사이 공간 = 링 핀 길이."""
        return 2 * self.disc_t + self.disc_gap + 2 * self.end_gap

    @property
    def r_root(self) -> float:
        """치형 뿌리 반경 (디스크 최소 반경) = R − Rr − e − 등거리 수정."""
        return self.r_pin_circle - self.r_pin - self.ecc - self.profile_clearance

    @property
    def light_hole_phase(self) -> float:
        """경량 구멍 위상 (deg) — 출력 홀 사이 중앙."""
        return 180.0 / self.n_out_pins

    @property
    def r_ring_bore(self) -> float:
        return self.r_pin_circle - self.ring_bore_offset

    @property
    def disc2_phase(self) -> float:
        """2번 디스크 회전각(deg) — 로브 반 피치 위상과 출력 홀 정렬을 동시에 만족.

        180° 편심 위치의 디스크는 로브가 반 피치(180/비) 어긋나야 링 핀과 맞물린다.
        출력 홀 피치의 배수 중 로브 피치로 나눈 나머지가 반 피치인 각을 쓰면
        같은 부품을 돌려 끼우는 것만으로 홀이 출력 핀에 정렬된다.
        """
        lobe = 360.0 / self.ratio
        for k in range(self.n_out_pins):
            a = k * 360.0 / self.n_out_pins
            if abs(math.remainder(a - lobe / 2, lobe)) < 1e-6:
                return a
        raise ValueError(f"출력 핀 {self.n_out_pins}개·로브 {self.ratio}개 조합은 동일 디스크 2장으로 "
                         "위상과 홀 정렬을 동시에 만족할 수 없음")


@dataclass(frozen=True)
class GasSpringSpec:
    """가스 스프링 카탈로그 사양 (아이 중심 간 길이)."""

    name: str
    stroke: float
    force: float            # 반력 N (20 ℃, 최대 길이 − 10 mm 일 때)
    l_min: float
    l_max: float
    d_cyl: float
    d_rod: float
    progression: float = 0.3    # 최소 길이에서 반력 증가율 (카탈로그 미기재 → 일반값 가정)

    def force_at(self, length: float) -> float:
        return self.force * (1 + self.progression * (self.l_max - 10 - length) / self.stroke)


# MISUMI 가스스프링 장착방향자유형 (kr.misumi-ec.com, 2026-10-30 확인)
FGSS22120C = GasSpringSpec("FGSS22120C", stroke=120, force=392, l_min=320, l_max=440, d_cyl=22, d_rod=10)


@dataclass(frozen=True)
class GearheadSpec:
    """모터와 사이클로이드 사이 유성 전단 (구매품). 길이 mm, 토크 N·m, 질량 kg.

    out_*·pilot_*·bolt_pcd 는 출력면 체결 치수. 판매처 페이지에 없는 값은 status 에 미확인으로 적는다.
    """

    name: str
    ratio: float
    eta: float              # 효율 (정격 부하)
    length: float           # 몸체 길이: 출력 체결면 ~ 모터 체결면
    frame: float            # 사각 프레임
    out_shaft_d: float
    out_shaft_l: float      # 출력 체결면에서 축 끝까지
    pilot_d: float          # 출력면 인로 지름
    pilot_h: float
    bolt_pcd: float         # 출력면 M5 ×4 탭 PCD (축 방향 0/90/180/270°)
    motor_shaft: Tuple[float, float]   # 받는 모터 축 (지름, 길이)
    mass: float
    max_torque: float       # 출력 최대 허용 토크
    source: str
    status: str


# oyostepper goods-959 (2026-11-06 확인): 비 5, 효율 96 %, 허용 28 N·m (순간 56), 출력 Ø14 키 ×35, 입력 Ø10 축
# 21~24 (내장 커플링), 길이 73.5, 프레임 60×60, 841 g, IP54. 같은 계열 D8 페이지 (goods-894) 는 효율 94 % 라
# 낮은 값을 쓴다. 출력면 인로·볼트 PCD 는 페이지에 없음 (도면 TQEG23-G5-D10.pdf 미확인) → 60 프레임
# 유성 일반값 Ø40×3, M5 PCD 52 로 둔 잠정값. 구매 전 도면으로 확인
TQEG23_G5_D10 = GearheadSpec("TQEG23-G5-D10", ratio=5.0, eta=0.94, length=73.5, frame=60.0,
                             out_shaft_d=14.0, out_shaft_l=35.0, pilot_d=40.0, pilot_h=3.0, bolt_pcd=52.0,
                             motor_shaft=(10.0, 24.0), mass=0.841, max_torque=28.0,
                             source="oyostepper goods-959 (2026-11-06), 효율은 goods-894 의 94 %",
                             status="잠정 (출력면 인로·PCD 미확인)")
# 입력 슬리브 (강, S45C): Ø14 H7 보어 + 키홈 5 (DIN 6885 A 5×5, 허브 깊이 2.3), 끝판 2.5, Ø8 스터브 D-컷.
SLEEVE_OD = 26.0                 # 키홈 위 벽 (26−14)/2 − 2.3 = 3.7
SLEEVE_END_T = 2.5               # 기어 축 끝 ~ 스터브 시작 사이 끝판
SLEEVE_TOP_Z = 1.5               # 슬리브 몸통 상면 (캐리어 립 Z 1.8 아래, 캠 하단 2.0 아래)
SLEEVE_KEY_W, SLEEVE_KEY_T2 = 5.0, 2.3
PRESTAGE_ADAPTER_SIDE = 64.0     # 전단 어댑터판 사각 (기어 프레임 60 + M5 카운터보어 벽)


@dataclass
class ShoulderParams:
    """조인트 전체 치수 및 하중."""

    cyc: CycloidParams = field(default_factory=CycloidParams)
    motor_frame: float = 57.0
    motor_len: float = 113.0        # 23HS45-4204S 57×113 (oyostepper goods-88, 2026-11-06. 제목은 114) 잠정
    motor_shaft_d: float = 8.0      # 캠 보어에 들어가는 축 지름 (J2 는 슬리브 스터브, J3 는 모터 축)
    brake_len: float = 30.0         # 후면 전자 브레이크 모듈
    output_bearing: Tuple[float, float, float] = (BRG_61816.d, BRG_61816.D, BRG_61816.B)  # ID, OD, W
    out_bearing_spec: BearingSpec = BRG_61816
    support_bearing: BearingSpec = BRG_6901     # 입력축 양단 지지 베어링
    flange_bolt_pcd: float = 90.0   # 출력 플랜지 → 상완 측판 M6
    # M6 개수. J2 는 전단으로 첨두 토크가 160 → 226 N·m 이 되어 6개면 탭 SF 1.6 (cycloid_check.flange_checks) → 8개
    flange_bolt_n: int = 8
    flange_cap_t: float = 7.0       # 플랜지 캡 두께. M6 탭 유효 물림 = 캡 − 릴리프 0.5 − 모따기 0.5 (Al 7075, 체결력 제한)
    out_lift: float = 3.0           # 링 천장 ~ 출력 베어링 하면 (외륜 립 + 내륜 칼라 두께)
    # 출력 핀 Ø8 (ISO 8734 표준 길이, 품번 미확정 → 잠정). J2: 6202 로 공간 +4 → 하단은 1번 디스크 아래 유지,
    # 박힘을 12.1 → 13.1 로 1 늘려 Al 플랜지 핀 지압 SF 를 회복 (디스크까지 팔이 3 길어짐) → 길이 40.
    # 막힘 구멍 위 캡 17 − 13.5 = 3.5 남음. J3: Ø8×35, 박힘 12.1 (변경 없음)
    out_pin_l: float = 40.0
    out_pin_seat: float = 13.1
    # 출력 핀 강 부시 바깥지름 (M3, 2026-11-08 `잠정`): 0 이면 부시 없음 (핀이 Al 에 바로 박힘). J2 는 FEA 2.48 < C7 2.5
    # 라 핀 구멍에 S45C 부시 Ø10/Ø8 를 넣어 Al 지압 면을 넓힌다 (cycloid_check.flange_checks). J1·J3 은 없음
    pin_bush_od: float = 10.0
    arm_plate_t: float = 12.0
    arm_plate_gap: float = 60.0     # 상완 플레이트 간 간격 (HFS6-3030 2본 사이)
    name: str = "J2_shoulder"
    has_gas_spring: bool = True
    motor_holding: float = 3.0      # N·m, 23HS45-4204S (oyostepper goods-88, 2026-11-06) — 사양 4.0 은 시판 품목 없음
    # 드라이버 전류 제한으로 묶는 모터 토크 상한 (N·m). J2 정격 속도 27°/s 에서 모터 1,125 rpm 의 가용 토크
    # (arm_check.stepper_torque_at_rpm = 1.2) 와 같게 잡아, 정지·저속에서 홀딩 3.0 전부가 감속기로 가지 않게 한다.
    # 홀딩 40 % (4.2 A → 약 1.7 A). 설정값이라 확정 가능하나 속도-토크 곡선이 미확인이라 잠정. None = 제한 없음
    motor_torque_limit: Optional[float] = 1.2
    prestage: Optional[GearheadSpec] = TQEG23_G5_D10   # 모터 ↔ 사이클로이드 유성 전단, None = 없음 (J3)
    prestage_adapter_t: float = 36.0   # 전단 어댑터판 두께 = 기어 출력축 35 + 축 끝 간극 1 (축 끝이 Z −1)
    # 하중 (arm_check.joint_static_torques: 수평 완전 전개 + 툴 3 kg / 전완 접힘·툴 없음)
    torque_static: float = 79.7     # N·m (수평 전개)
    torque_static_min: float = 23.2
    # 가스 스프링 (팔 좌표계 XZ, J2 축 원점, 팔 수평): 베이스 앵커 (x, z) 는 J1 터릿 클레비스,
    # 상완 앵커는 측판 바깥면 스터드 — 팔 방향에서 δ 만큼 위, 반경 r
    gs_spec: GasSpringSpec = FGSS22120C
    gs_base: Tuple[float, float] = (-35.0, -150.0)
    gs_arm_r: float = 280.0
    gs_arm_deg: float = 10.0
    arm_angle_min: float = -20.0    # deg, 수평 기준 (J2 가동 범위)
    arm_angle_max: float = 90.0


# ---------------------------------------------------------------------------
# 사이클로이드 프로파일
# ---------------------------------------------------------------------------
def cycloid_profile(c: CycloidParams, n_pts: int = 1200) -> List[Tuple[float, float]]:
    """사이클로이드 디스크 외형 점열 (표준 에피트로코이드 등가 곡선).

    x(t) = R cos t − Rr cos(t+ψ) − e cos(N t)
    y(t) = −R sin t + Rr sin(t+ψ) + e sin(N t)
    ψ = −atan2( sin((1−N)t), R/(eN) − cos((1−N)t) )
    """
    R, e, N = c.r_pin_circle, c.ecc, c.pins
    Rr = c.r_pin + c.profile_clearance

    # 기준 에피트로코이드 (핀 중심 궤적의 등가 곡선, N-1 로브) 와 그 도함수
    def base(t: float) -> Tuple[float, float]:
        return (R * math.cos(t) - e * math.cos(N * t),
                R * math.sin(t) - e * math.sin(N * t))

    def deriv(t: float) -> Tuple[float, float]:
        return (-R * math.sin(t) + e * N * math.sin(N * t),
                R * math.cos(t) - e * N * math.cos(N * t))

    # 실제 디스크 윤곽 = 기준 곡선을 핀 반경 Rr 만큼 안쪽(중심 방향)으로 법선 오프셋
    dense = []
    n_dense = 20 * n_pts
    for i in range(n_dense):
        t = 2 * math.pi * i / n_dense
        bx, by = base(t)
        dx, dy = deriv(t)
        norm = math.hypot(dx, dy)
        nx, ny = dy / norm, -dx / norm          # 반시계 진행 곡선의 오른쪽 법선 = 외향
        dense.append((bx - Rr * nx, by - Rr * ny))
    # 호 길이 등간격 재표본 — 등 t 간격은 오목부 오프셋에서 점이 벌어져 폴리라인이 핀을 파고듦
    arc = [0.0]
    for a, b in zip(dense, dense[1:] + dense[:1]):
        arc.append(arc[-1] + math.dist(a, b))
    step, j, pts = arc[-1] / n_pts, 0, []
    for i in range(n_pts):
        while arc[j + 1] < i * step:
            j += 1
        pts.append(dense[j])
    return pts


def make_cycloid_disc(c: CycloidParams) -> cq.Workplane:
    """사이클로이드 디스크 (XY 평면에 생성, 두께 Z). 중앙 캠 베어링 홀 + 출력 핀 홀 + 경량 구멍.

    경량 구멍은 출력 홀 사이 (위상 180/n) 에 있어 2번 디스크를 disc2_phase 만큼 돌려도 같은 자리에 온다.
    캠 베어링 보어 ~ 출력 홀 사이 웨브는 건드리지 않는다 (보어 변형 → 캠 베어링 하중 분포).
    """
    pts = cycloid_profile(c)
    # 주기 스플라인 + close() 는 퇴화 면을 만들므로 고해상도 폴리라인 사용 (가공 DXF 와 동일)
    disc = cq.Workplane("XY").polyline(pts).close().extrude(c.disc_t)
    disc = disc.faces(">Z").workplane().circle(c.d_cam_bearing / 2 - 0.005).cutThruAll()
    out_pts = [(c.r_out_pcd * math.cos(2 * math.pi * k / c.n_out_pins),
                c.r_out_pcd * math.sin(2 * math.pi * k / c.n_out_pins))
               for k in range(c.n_out_pins)]
    disc = disc.faces(">Z").workplane().pushPoints(out_pts).circle(c.d_out_hole / 2).cutThruAll()
    if c.n_light_holes:
        disc = disc.cut(_cyls(_polar(c.r_light_pcd, c.n_light_holes, c.light_hole_phase), c.d_light_hole / 2,
                              0.0, c.disc_t))
    if c.n_spoke_holes:
        disc = disc.cut(_cyls(_polar(c.r_spoke_pcd, c.n_spoke_holes, c.spoke_hole_phase), c.d_spoke_hole / 2,
                              0.0, c.disc_t))
    return disc


def _cyl(r: float, z0: float, z1: float, cx: float = 0.0, cy: float = 0.0) -> cq.Workplane:
    """Z 방향 원기둥 [z0, z1], 중심 (cx, cy)."""
    return cq.Workplane("XY").center(cx, cy).circle(r).extrude(z1 - z0).translate((0, 0, z0))


def _polar(r: float, n: int, start_deg: float = 0.0) -> List[Tuple[float, float]]:
    return [(r * math.cos(math.radians(start_deg) + 2 * math.pi * k / n),
             r * math.sin(math.radians(start_deg) + 2 * math.pi * k / n)) for k in range(n)]


def _cyls(pts: List[Tuple[float, float]], r: float, z0: float, z1: float) -> cq.Workplane:
    """같은 크기 원기둥 여러 개 (서로 떨어진 솔리드의 Compound)."""
    solids = [cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(x, y, z0)) for x, y in pts]
    return cq.Workplane("XY").newObject([cq.Compound.makeCompound(solids)])


def ring_bolt_pcd(c: CycloidParams) -> float:
    """링 하우징 ↔ 어댑터(J1 브라켓·전완판) M5 ×8 볼트 PCD — 핀 포켓과 외벽 사이 벽 중앙."""
    return 2 * (c.r_pin_circle + c.r_pin + c.housing_t / 2)


RING_BOLT_N = 8
SUPPORT_Z_A = 3.0                # 지지 베어링 A 하면 (모터 전면 기준)
SUPPORT_LOC_FLOAT = 0.2          # 지지 베어링 B 외륜 ↔ 포켓 바닥 축방향 유격
CAM_LOW_Z = 2.0                  # 입력축 허브 하단 (모터 보스 1.6 + 0.4)
CARRIER_Z0 = 0.2                 # 입력 캐리어 하단 ↔ 모터 전면 간극
RIB_D = 18.0                     # 리브·스페이서의 캠 베어링 쪽 지름 (6002·6202 da 17~18.5, 6202 는 추정)
SPACER_D_SUPPORT = 15.0          # 스페이서의 지지 베어링 쪽 지름 (da 14~15.8)


def collar_radius(p: "ShoulderParams") -> float:
    """출력 칼라 외경 반경 — 내륜 어깨 da 범위 안 (외륜·시일에 닿지 않음)."""
    return p.out_bearing_spec.da_max / 2 - 0.25


def lip_radius(p: "ShoulderParams") -> float:
    """링 하우징 립 내경 반경 — D2 ~ Da_max 사이 (외륜 면만 받음)."""
    s = p.out_bearing_spec
    return (s.D2 + s.Da_max) / 4


def make_ring_housing(c: CycloidParams, p: "ShoulderParams") -> cq.Workplane:
    """링 하우징 — Z=0 은 어댑터 상면. 핀 포켓·보어 + 외륜 립 + 출력 베어링 시트.

    Z 0..L  : 보어 R−1, 핀 포켓 Ø2Rr (핀 원 R, 깊이 L+0.2 막힘) — 핀은 어댑터 쪽에서 넣고 어댑터 면이 막는다
    Z L..L+lift : 립 — 출력 베어링 외륜 하면을 받음 (내륜·칼라와 간극)
    Z L+lift..  : 베어링 시트 (보어 = OD), 베어링 폭 −0.5 까지 — 회전하는 플랜지 캡과 0.5 간극

    외경: 핀 포켓 위 천장 RING_CEIL_T 까지는 adapter_radius, 그 위 (베어링 시트 구간) 는 시트 벽 housing_t 만
    남긴다 (OD/2 + housing_t). 시트 위는 볼트·포켓이 없고 반경 방향 하중은 어댑터 면이 받는다.
    """
    L, lift = c.cavity_len, p.out_lift
    ib, ob, wb = p.output_bearing
    r_out = c.r_pin_circle + c.r_pin + c.housing_t
    top = L + lift + wb - 0.5
    z_step = L + 0.2 + RING_CEIL_T
    r_seat_wall = ob / 2 + c.housing_t
    ring = (_cyl(r_out, 0, z_step).union(_cyl(r_seat_wall, z_step, top))
            .cut(_cyl(c.r_ring_bore, 0, L)).cut(_cyl(lip_radius(p), L, L + lift))
            .cut(_cyl(ob / 2, L + lift, top)))
    ring = ring.cut(_cyls(_polar(c.r_pin_circle, c.pins), c.r_pin, 0, L + 0.2))
    return ring.cut(_cyls(_polar(ring_bolt_pcd(c) / 2, RING_BOLT_N, 11.25), 2.1, 0, 9.0))  # M5 탭 하지 Ø4.2


def make_ring_pins(c: CycloidParams) -> cq.Workplane:
    """링 핀 Ø2Rr × L, N개 — 하우징 포켓에 삽입. Z=0 은 어댑터 상면."""
    return _cyls(_polar(c.r_pin_circle, c.pins), c.r_pin, 0, c.ring_pin_l)


def make_cam_bearings(c: CycloidParams) -> cq.Workplane:
    """편심 캠 베어링 ×2 (c.cam_brg: J2 6202 15×35×11, J3 6002 15×32×9) — 캠 로브와 디스크 보어 사이. Z=0 은 1번 로브 하면."""
    r_o, r_i = c.d_cam_bearing / 2 - 0.005, c.d_cam_journal / 2
    pitch = c.disc_t + c.disc_gap
    b1 = _cyl(r_o, 0, c.w_cam_bearing, c.ecc).cut(_cyl(r_i, 0, c.w_cam_bearing, c.ecc))
    b2 = _cyl(r_o, pitch, pitch + c.w_cam_bearing, -c.ecc).cut(_cyl(r_i, pitch, pitch + c.w_cam_bearing, -c.ecc))
    return cq.Workplane("XY").newObject([cq.Compound.makeCompound([b1.val(), b2.val()])])


def make_eccentric_cam(c: CycloidParams, shaft_d: float, support: BearingSpec = BRG_6901,
                       out_lift: float = 3.0) -> cq.Workplane:
    """입력축 겸 이중 편심 캠 (180° 위상). Z=0 은 1번 로브 하면.

    허브 Ø12 (지지 베어링 A) | 로브 Ø15 +e | 리브 | 로브 Ø15 −e | 저널 Ø12 (지지 베어링 B).
    허브·저널 반경 + e ≤ 7.5 → 6002 가 양쪽 끝에서 로브까지 지나간다. 리브는 각 로브와 동심인 Ø18
    2단 (6002 내륜 면만 누름). 모터 축 보어는 축 끝 + 0.5 까지 막힘.
    """
    z_d1 = ADAPTER_T + c.end_gap
    z_low = CAM_LOW_Z - z_d1
    pitch = c.disc_t + c.disc_gap
    z_high = pitch + c.w_cam_bearing + c.end_gap + out_lift + support.B - 0.2   # 베어링 B 상면 − 0.2
    r_j, r_rib, e = c.d_cam_journal / 2, RIB_D / 2, c.ecc
    r_h = support.d / 2
    if r_h + e > r_j:
        raise ValueError("허브가 6002 내경을 통과하지 못함")
    cam = (_cyl(r_h, z_low, 0)
           .union(_cyl(r_j, 0, c.disc_t, e))
           .union(_cyl(r_rib, c.disc_t, c.disc_t + c.disc_gap / 2, e))
           .union(_cyl(r_rib, c.disc_t + c.disc_gap / 2, pitch, -e))
           .union(_cyl(r_j, pitch, pitch + c.disc_t, -e))
           .union(_cyl(r_h, pitch + c.disc_t, z_high)))
    z_bore_top = MOTOR_SHAFT_L + 0.5 - z_d1
    return cam.cut(_cyl(shaft_d / 2 + 0.01, z_low, z_bore_top))


def make_cam_spacers(c: CycloidParams, p: "ShoulderParams") -> cq.Workplane:
    """입력축 스페이서 2개 — 6002 내륜과 지지 베어링 내륜 사이. Z=0 은 1번 로브 하면.

    6002 쪽은 로브와 동심 Ø18, 지지 베어링 쪽은 축 동심 Ø15. 내경은 Ø12 동심이라
    위상이 고정돼야 하므로 허브에 혐기성 접착으로 고정한다 (docs/reducer-design.md 조립 순서).
    """
    s = p.support_bearing
    r_h, e, pitch = s.d / 2, c.ecc, c.disc_t + c.disc_gap
    r_big, r_small = RIB_D / 2, SPACER_D_SUPPORT / 2
    z_d1 = ADAPTER_T + c.end_gap
    a0 = SUPPORT_Z_A + s.B - z_d1                  # 베어링 A 상면
    a_step = a0 + (0.0 - a0) / 3
    sa = _cyl(r_small, a0, a_step).union(_cyl(r_big, a_step, 0, e)).cut(_cyl(r_h, a0, 0))
    b0, b1 = pitch + c.w_cam_bearing, pitch + c.w_cam_bearing + c.end_gap + p.out_lift
    sb = _cyl(r_big, b0, b0 + 1.0, -e).union(_cyl(r_small, b0 + 1.0, b1)).cut(_cyl(r_h, b0, b1))
    return cq.Workplane("XY").newObject([cq.Compound.makeCompound([sa.val(), sb.val()])])


def make_input_carrier(p: "ShoulderParams") -> cq.Workplane:
    """입력 베어링 캐리어 — 어댑터 보어 Ø40 에 끼워 지지 베어링 A 를 받는다. Z=0 은 모터 전면.

    하단 리세스 = 모터 보스 Ø38.1 (모터·링 동심 맞춤), 립은 베어링 A 외륜 하면을 받음.
    """
    s = p.support_bearing
    z_lip = MOTOR_BOSS_H + CARRIER_Z0
    return (_cyl(ADAPTER_BORE_D / 2, CARRIER_Z0, ADAPTER_T)
            .cut(_cyl(MOTOR_BOSS_D / 2 + 0.05, CARRIER_Z0, z_lip))
            .cut(_cyl((s.D2 + s.Da_max) / 4, z_lip, SUPPORT_Z_A))
            .cut(_cyl(s.D / 2, SUPPORT_Z_A, ADAPTER_T)))


def _out_pin_pts(c: CycloidParams) -> List[Tuple[float, float]]:
    return _polar(c.r_out_pcd, c.n_out_pins)


def make_output_pins(c: CycloidParams, p: "ShoulderParams") -> cq.Workplane:
    """출력 핀 N개 — Z=0 은 칼라 하면. 플랜지 막힘 구멍 (저널 + 캡 일부) 에 끼움, 칼라·디스크 2장 관통."""
    z_top = p.out_lift + p.out_pin_seat
    return _cyls(_out_pin_pts(c), c.d_out_pin / 2, z_top - p.out_pin_l, z_top)


def make_pin_bushes(c: CycloidParams, p: "ShoulderParams") -> Optional[cq.Workplane]:
    """출력 핀 강 부시 N개 (pin_bush_od > 0 일 때) — 플랜지 막힘 구멍 전체 길이. Z=0 은 칼라 하면 (플랜지와 같음)."""
    if not p.pin_bush_od:
        return None
    z0 = p.out_lift
    z1 = z0 + p.out_pin_seat + 0.4
    solids = [_cyl(p.pin_bush_od / 2, z0, z1, x, y).cut(_cyl(c.d_out_pin / 2, z0, z1, x, y)).val()
              for x, y in _out_pin_pts(c)]
    return cq.Workplane("XY").newObject([cq.Compound.makeCompound(solids)])


def make_output_collar(c: CycloidParams, p: "ShoulderParams") -> cq.Workplane:
    """내륜 칼라 (Al 7075-T651) — 출력 베어링 내륜 하면을 받음. 출력 핀 구멍 + M3 탭 4개 (캡 위에서 체결)."""
    col = _cyl(collar_radius(p), 0, p.out_lift).cut(_cyl(p.support_bearing.D / 2 + 0.5, 0, p.out_lift))
    col = col.cut(_cyls(_out_pin_pts(c), c.d_out_pin / 2, 0, p.out_lift))
    return col.cut(_cyls(_polar(c.r_out_pcd, 4, 22.5), 1.25, 0, p.out_lift))


CAP_SKIRT_LEN = 5.0       # 출력 캡 래버린스 스커트 길이 (캡 릴리프 면에서 아래로, sealing-design 4.1·13절 1번, 잠정)
CAP_SKIRT_GAP = 0.75      # 스커트 안지름 ↔ 링 하우징 시트 벽 바깥 반경 간극 (0.5~1.0 의 가운데)
CAP_SKIRT_T = 2.25        # 스커트 벽 두께 → 캡 외경 = 시트 벽 + 간극 + 벽 (J2 124 → 126, J1·J3 102 → 104)


def cap_skirt_radii(p: "ShoulderParams") -> Tuple[float, float]:
    """출력 캡 래버린스 스커트 (안 반경, 바깥 반경 = 캡 반경). 시트 벽 바깥 = OD/2 + housing_t."""
    r_in = p.output_bearing[1] / 2 + p.cyc.housing_t + CAP_SKIRT_GAP
    return r_in, r_in + CAP_SKIRT_T


def cap_radius(p: "ShoulderParams") -> float:
    """출력 캡 반경 (스커트 바깥 반경과 같음)."""
    return cap_skirt_radii(p)[1]


def make_output_flange(c: CycloidParams, p: "ShoulderParams") -> cq.Workplane:
    """출력 플랜지 (Al 7075-T651) — 저널 + 캡 + 래버린스 스커트. Z=0 은 칼라 하면, 저널은 Z=lift 부터.

    저널: 출력 베어링 내경, 출력 핀 막힘 구멍 (저널을 지나 캡 안까지, 깊이 out_pin_seat + 0.4),
    지지 베어링 B 포켓. 캡: 하면 릴리프 0.5 로 내륜만 접촉, 상완 측판 M6 ×6 탭 (캡 두께만, 물림은
    릴리프·모따기를 뺀 길이 — cycloid_check.flange_checks), 칼라 M3 체결 구멍.
    스커트 (2026-11-07, sealing-design 13절 1번): 캡 바깥 테두리에서 CAP_SKIRT_LEN 내려와 링 하우징 시트 벽
    바깥을 반경 간극 CAP_SKIRT_GAP 로 덮는 비접촉 래버린스. 링 외경 단차 (Z 3.2) 위에서 끝난다.
    """
    ib, ob, wb = p.output_bearing
    z0, t = p.out_lift, p.flange_cap_t
    z_cap = z0 + wb
    s = p.support_bearing
    r_sk, r_cap = cap_skirt_radii(p)
    # 릴리프: 내륜 어깨 바깥쪽 캡 하면을 0.5 파내 외륜·링 시트와 간극
    relief = _cyl(r_cap, z_cap, z_cap + 0.5).cut(_cyl(collar_radius(p), z_cap, z_cap + 0.5))
    z_sk = z_cap + 0.5 - CAP_SKIRT_LEN
    assert z_sk > RING_CEIL_T + 0.2 + 1.0, "스커트가 링 하우징 외경 단차에 닿음"
    skirt = _cyl(r_cap, z_sk, z_cap + 0.5).cut(_cyl(r_sk, z_sk, z_cap + 0.5))
    fl = _cyl(ib / 2, z0, z_cap).union(_cyl(r_cap, z_cap, z_cap + t).cut(relief)).union(skirt)
    fl = fl.cut(_cyl(s.D / 2, z0, z0 + s.B + SUPPORT_LOC_FLOAT))             # 지지 베어링 B 포켓
    hole_d = p.pin_bush_od if p.pin_bush_od else c.d_out_pin       # 부시가 있으면 부시 바깥지름
    fl = fl.cut(_cyls(_out_pin_pts(c), hole_d / 2, z0, z0 + p.out_pin_seat + 0.4))   # 출력 핀 (부시) 막힘 구멍
    m3 = _polar(c.r_out_pcd, 4, 22.5)
    fl = fl.cut(_cyls(m3, 1.7, z0, z_cap + t)).cut(_cyls(m3, 3.25, z_cap + t - 3.2, z_cap + t))
    # 상완 플레이트 체결 M6 × flange_bolt_n — 캡 두께만
    return fl.cut(_cyls(_polar(p.flange_bolt_pcd / 2, p.flange_bolt_n), 3.3, z_cap, z_cap + t))


NEMA23_HOLES = [(23.57, 23.57), (-23.57, 23.57), (23.57, -23.57), (-23.57, -23.57)]
# 모터 후면 폐루프 드라이버·엔코더 캡 + 측면 커넥터 외형 (WBS D11, 2026-11-06). 품번 미선정 (F4) → 잠정 외형
NEMA23_DRIVER_LEN = 25.0
DRIVER_CONN = (16.0, 20.0, 12.0)   # 커넥터 + 케이블 굽힘 시작부 (축 방향, 폭, 돌출), wrist_joint.CONN_BOX 와 같음


def motor_shaft_dims(p: ShoulderParams) -> Tuple[float, float]:
    """모터 축 (지름, 돌출). 전단이 있으면 전단이 받는 모터 축, 없으면 캠 보어에 바로 들어가는 축."""
    return p.prestage.motor_shaft if p.prestage else (p.motor_shaft_d, MOTOR_SHAFT_L)


def make_nema23(p: ShoulderParams) -> cq.Workplane:
    """NEMA23 57×L 더미 + 후면 브레이크 모듈. Z=0 은 브레이크 후면, 모터 전면 = motor_len."""
    f = p.motor_frame
    d, l = motor_shaft_dims(p)
    body = cq.Workplane("XY").rect(f, f).extrude(p.motor_len).edges("|Z").chamfer(5)
    boss = cq.Workplane("XY").circle(MOTOR_BOSS_D / 2).extrude(MOTOR_BOSS_H).translate((0, 0, p.motor_len))
    shaft = cq.Workplane("XY").circle(d / 2).extrude(l).translate((0, 0, p.motor_len))
    brake = cq.Workplane("XY").rect(f, f).extrude(p.brake_len).translate((0, 0, -p.brake_len))
    body = body.faces(">Z").workplane().pushPoints(NEMA23_HOLES).circle(2.6).cutBlind(-6)
    return body.union(boss).union(shaft).union(brake)


def make_motor_driver(p: ShoulderParams) -> cq.Workplane:
    """브레이크 뒤 드라이버 캡 (모터 사각 × NEMA23_DRIVER_LEN) + +X 측면 커넥터. Z 좌표는 make_nema23 과 같다
    (Z=0 = 브레이크 후면, 드라이버는 그 아래)."""
    f = p.motor_frame
    z0 = -p.brake_len - NEMA23_DRIVER_LEN
    cap = cq.Workplane("XY").rect(f, f).extrude(NEMA23_DRIVER_LEN).edges("|Z").chamfer(5).translate((0, 0, z0))
    ca, cw, ch = DRIVER_CONN
    con = cq.Workplane("XY").box(ch, cw, ca).translate((f / 2 + ch / 2, 0, z0 + NEMA23_DRIVER_LEN / 2))
    return cap.union(con)


# ---------------------------------------------------------------------------
# J2 유성 전단 (모터 → 유성 → 입력 슬리브 → 캠). Z 는 조인트 좌표 (Z=0 = 어댑터·J1 브라켓 모터 측 면)
# ---------------------------------------------------------------------------
def motor_face_z(p: ShoulderParams) -> float:
    """모터 전면 Z. 전단이 없으면 0 (어댑터 면), 있으면 어댑터판 + 유성 몸체만큼 뒤."""
    return -(p.prestage_adapter_t + p.prestage.length) if p.prestage else 0.0


def make_prestage_gearbox(g: GearheadSpec) -> cq.Workplane:
    """유성 전단 더미. Z=0 은 출력 체결면: 몸체 Z −L..0, 인로·출력축은 +Z, 모터 보스·축 자리는 하면에서 판다."""
    body = (cq.Workplane("XY").rect(g.frame, g.frame).extrude(g.length).edges("|Z").chamfer(4)
            .translate((0, 0, -g.length)))
    pilot = _cyl(g.pilot_d / 2, 0, g.pilot_h)
    shaft = _cyl(g.out_shaft_d / 2, 0, g.out_shaft_l)
    d, l = g.motor_shaft
    body = (body.cut(_cyl(MOTOR_BOSS_D / 2 + 0.05, -g.length, -g.length + MOTOR_BOSS_H))
            .cut(_cyl(d / 2 + 0.025, -g.length, -g.length + l + 0.5)))
    return body.union(pilot).union(shaft)


def make_prestage_adapter(p: ShoulderParams) -> cq.Workplane:
    """전단 어댑터판 (Al 6061): Z −t..0 + 상면 보스 Ø38.1×1.6 (입력 캐리어 리세스에 들어가 동심 맞춤).

    - 상면 M5 탭 ×4 (NEMA23 47.14 사각, 깊이 10): 감속기 조립 전, J1 브라켓 링 측 카운터보어에서 넣은 M5 저두
      볼트 (ISO 7984) 를 받는다 (base_joint.make_shoulder_bracket).
    - 하면 인로 리세스 + M5 탭 ×4 (기어 출력면 PCD, 0/90/180/270°, 깊이 10): 기어는 마지막에 뒤에서 체결.
    - 중앙 Ø(슬리브 + 2) 관통.
    """
    g, t = p.prestage, p.prestage_adapter_t
    s = PRESTAGE_ADAPTER_SIDE
    body = cq.Workplane("XY").rect(s, s).extrude(t).edges("|Z").chamfer(4).translate((0, 0, -t))
    body = body.union(_cyl(MOTOR_BOSS_D / 2, 0, MOTOR_BOSS_H))
    body = body.cut(_cyl(SLEEVE_OD / 2 + 1.0, -t, MOTOR_BOSS_H))
    body = body.cut(_cyl(g.pilot_d / 2 + 0.025, -t, -t + g.pilot_h))
    body = body.cut(_cyls(NEMA23_HOLES, 2.1, -10.0, 0.0))
    return body.cut(_cyls(_polar(g.bolt_pcd / 2, 4), 2.1, -t, -t + 10.0))


def sleeve_bottom_z(p: ShoulderParams) -> float:
    """슬리브 하면 Z — 기어 인로 위 0.5 (인로 면이 출력축 칼라를 겸한다고 본다)."""
    return -p.prestage_adapter_t + p.prestage.pilot_h + 0.5


def make_input_sleeve(p: ShoulderParams) -> cq.Workplane:
    """입력 슬리브 (S45C): 기어 출력축 Ø14 키 위에 끼우고, Ø8 스터브가 예전 모터 축 자리 (Z ~21) 로 캠 보어에 들어간다.

    몸통 Ø26 은 Z sleeve_bottom_z .. SLEEVE_TOP_Z, 보어는 기어 축 끝 (−t + 축 길이) 까지 + 키홈. 끝판 SLEEVE_END_T.
    축 방향 고정: 키 위 M4 세트 스크루 + 혐기성 고정제 (기어 체결 전 조립).
    """
    g, t = p.prestage, p.prestage_adapter_t
    z0 = sleeve_bottom_z(p)
    z_end = -t + g.out_shaft_l
    if SLEEVE_TOP_Z - z_end < SLEEVE_END_T - 1e-9:
        raise ValueError("기어 축 끝과 스터브 사이 끝판이 부족함 — prestage_adapter_t 를 늘려야 함")
    body = _cyl(SLEEVE_OD / 2, z0, SLEEVE_TOP_Z).cut(_cyl(g.out_shaft_d / 2 + 0.01, z0, z_end))
    key = (cq.Workplane("XY").center(g.out_shaft_d / 2 + SLEEVE_KEY_T2 / 2, 0)
           .rect(SLEEVE_KEY_T2 + 1.0, SLEEVE_KEY_W).extrude(z_end - z0).translate((-0.5, 0, z0)))
    body = body.cut(key)
    return body.union(_cyl(p.motor_shaft_d / 2, SLEEVE_TOP_Z, MOTOR_SHAFT_L))


def make_gas_spring(length: float, spec: GasSpringSpec = FGSS22120C, neck: float = 22.0) -> cq.Workplane:
    """가스 스프링 더미 (실린더 Ø d_cyl + 로드 Ø d_rod), X축 방향, 원점=실린더 끝 아이.

    아이: Ø16 × 폭 12, M8 핀 구멍 Ø8.2 (Y 축). 실린더는 아이에서 neck 만큼 떨어져 시작
    (클레비스 치크와 겹치지 않도록). 실린더 끝 = 최소 길이 − 30 (최소 길이에서도 로드 노출 24).
    """
    cyl_len = spec.l_min - 30
    neck_rod = cq.Workplane("YZ").circle(spec.d_rod / 2).extrude(neck - 6).translate((6, 0, 0))
    cyl = cq.Workplane("YZ").circle(spec.d_cyl / 2).extrude(cyl_len - neck).translate((neck, 0, 0))
    rod = (cq.Workplane("YZ").circle(spec.d_rod / 2).extrude(length - 6 - cyl_len)
           .translate((cyl_len, 0, 0)))
    eyes = None
    for x in (0.0, length):
        eye = (cq.Workplane("XZ").circle(8).circle(4.1).extrude(6, both=True)
               .translate((x, 0, 0)))
        eyes = eye if eyes is None else eyes.union(eye)
    return neck_rod.union(cyl).union(rod).union(eyes)


# ---------------------------------------------------------------------------
# 가스 스프링 밸런서 계산
# ---------------------------------------------------------------------------
def gas_spring_arm_anchor(p: ShoulderParams, phi_deg: float = 0.0) -> Tuple[float, float]:
    """팔 각도 φ 에서 상완 앵커 (x, z) — 팔 좌표계, J2 축 원점."""
    a = math.radians(phi_deg + p.gs_arm_deg)
    return p.gs_arm_r * math.cos(a), p.gs_arm_r * math.sin(a)


def gas_spring_state(p: ShoulderParams, phi_deg: float) -> Tuple[float, float, float]:
    """(스프링 길이 mm, 반력 N, 팔을 들어 올리는 토크 N·m) — 압축 스프링이 앵커를 밀어냄."""
    ax, az = gas_spring_arm_anchor(p, phi_deg)
    bx, bz = p.gs_base
    vx, vz = ax - bx, az - bz
    L = math.hypot(vx, vz)
    F = p.gs_spec.force_at(L)
    return L, F, (ax * vz - az * vx) / L * F / 1000.0


def gas_spring_balance(p: ShoulderParams, step: float = 1.0) -> Dict[str, float]:
    """J2 가동 범위 전체에서 스프링 길이·토크와 J2 액추에이터 부담.

    부담 = max(|중력(전개+툴) − 스프링|, |중력(접힘·툴 없음) − 스프링|) × 동적 1.5
    (가스 스프링 반력은 거의 일정이라 cosφ 형 중력을 정확히 따라가지 못함 → 각도별로 확인)
    """
    n = int(round((p.arm_angle_max - p.arm_angle_min) / step))
    lengths, worst, worst_phi = [], 0.0, 0.0
    for k in range(n + 1):
        phi = p.arm_angle_min + k * step
        L, _, tau = gas_spring_state(p, phi)
        g = math.cos(math.radians(phi))
        demand = 1.5 * max(abs(p.torque_static * g - tau), abs(p.torque_static_min * g - tau))
        lengths.append(L)
        if demand > worst:
            worst, worst_phi = demand, phi
    L0, F0, t0 = gas_spring_state(p, 0.0)
    s = p.gs_spec
    return {
        "L_horizontal": L0,
        "L_min": min(lengths), "L_max": max(lengths), "stroke": max(lengths) - min(lengths),
        "margin_compressed": min(lengths) - s.l_min, "margin_extended": s.l_max - max(lengths),
        "force_horizontal": F0,
        "balance_torque_horizontal": t0,
        "gravity_torque_horizontal": p.torque_static,
        "balance_ratio": t0 / p.torque_static,
        "worst_actuator_demand": worst, "worst_demand_angle": worst_phi,
    }


# ---------------------------------------------------------------------------
# 조립 & 내보내기
# ---------------------------------------------------------------------------
def reducer_stack(p: ShoulderParams) -> Dict[str, Tuple[float, float]]:
    """축방향 적층표 (모터 전면 Z=0 기준 구간). docs/reducer-design.md 와 테스트의 기준."""
    c, s = p.cyc, p.support_bearing
    wb = p.output_bearing[2]
    z_d1 = ADAPTER_T + c.end_gap
    z_d2 = z_d1 + c.disc_t + c.disc_gap
    z_ceil = ADAPTER_T + c.cavity_len
    z_b = z_ceil + p.out_lift
    pre = {}
    if p.prestage:
        t = p.prestage_adapter_t
        pre = {"gearbox": (-t - p.prestage.length, -t), "prestage_adapter": (-t, 0.0),
               "gear_shaft": (-t, -t + p.prestage.out_shaft_l), "sleeve": (sleeve_bottom_z(p), SLEEVE_TOP_Z)}
    return {
        **pre,
        "adapter": (0.0, ADAPTER_T),
        "motor_shaft": (0.0, MOTOR_SHAFT_L),       # J2: 슬리브 스터브 (Z SLEEVE_TOP_Z 부터 실체)
        "cam": (CAM_LOW_Z, z_b + s.B - 0.2),
        "input_carrier": (CARRIER_Z0, ADAPTER_T),
        "support_a": (SUPPORT_Z_A, SUPPORT_Z_A + s.B),
        "spacer_a": (SUPPORT_Z_A + s.B, z_d1),
        "cam_bearing_1": (z_d1, z_d1 + c.w_cam_bearing),
        "rib": (z_d1 + c.w_cam_bearing, z_d2),
        "cam_bearing_2": (z_d2, z_d2 + c.w_cam_bearing),
        "disc_1": (z_d1, z_d1 + c.disc_t),
        "disc_2": (z_d2, z_d2 + c.disc_t),
        "spacer_b": (z_d2 + c.w_cam_bearing, z_b),
        "support_b": (z_b, z_b + s.B),
        "pocket_float": (z_b + s.B, z_b + s.B + SUPPORT_LOC_FLOAT),
        "ring_pin": (ADAPTER_T, ADAPTER_T + c.ring_pin_l),
        "ring_lip": (z_ceil, z_b),
        "collar": (z_ceil, z_b),
        "output_bearing": (z_b, z_b + wb),
        "flange_cap": (z_b + wb, z_b + wb + p.flange_cap_t),
    }


def build(p: ShoulderParams) -> Tuple[cq.Assembly, Dict[str, cq.Workplane]]:
    """조인트 조립체. 축 방향 적층(Z 로 생성 후 Y 축으로 회전).

    Z 적층 (모터→출력): 브레이크 | 모터 | 어댑터 10 (입력 캐리어·베어링 A) | 공간 20 (디스크 9×2 + 리브 1 +
    양끝 0.5) | 립·칼라 3 | 출력 베어링 W | 플랜지 캡. 합계 = joint_stack_length.
    """
    c = p.cyc
    parts = {
        "cycloid_disc": make_cycloid_disc(c),
        "ring_housing": make_ring_housing(c, p),
        "ring_pins": make_ring_pins(c),
        "eccentric_cam": make_eccentric_cam(c, p.motor_shaft_d, p.support_bearing, p.out_lift),
        "cam_spacers": make_cam_spacers(c, p),
        "input_carrier": make_input_carrier(p),
        "output_flange": make_output_flange(c, p),
        "output_collar": make_output_collar(c, p),
        "output_pins": make_output_pins(c, p),
        "nema23_brake": make_nema23(p),
    }
    if p.pin_bush_od:
        parts["pin_bushes"] = make_pin_bushes(c, p)
    if p.prestage:
        parts["prestage_gearbox"] = make_prestage_gearbox(p.prestage)
        parts["prestage_adapter"] = make_prestage_adapter(p)
        parts["input_sleeve"] = make_input_sleeve(p)
    st = reducer_stack(p)
    s = p.support_bearing
    z_disc0 = st["disc_1"][0]              # 어댑터 + 간극
    z_fl = st["collar"][0]                 # 칼라 하면 = 플랜지 기준
    pitch = c.disc_t + c.disc_gap
    asm = cq.Assembly(name=p.name)
    asm.add(parts["nema23_brake"].translate((0, 0, motor_face_z(p) - p.motor_len)), name="motor",
            color=cq.Color(0.2, 0.2, 0.25))
    asm.add(make_motor_driver(p).translate((0, 0, motor_face_z(p) - p.motor_len)), name="motor_driver",
            color=cq.Color(0.1, 0.35, 0.2))
    if p.prestage:
        asm.add(parts["prestage_gearbox"].translate((0, 0, -p.prestage_adapter_t)), name="prestage_gearbox",
                color=cq.Color(0.3, 0.3, 0.35))
        asm.add(parts["prestage_adapter"], name="prestage_adapter", color=cq.Color(0.6, 0.6, 0.62))
        asm.add(parts["input_sleeve"], name="input_sleeve", color=cq.Color(0.85, 0.7, 0.1))
    adapter = (_cyl(adapter_radius(p), 0, ADAPTER_T).cut(_cyl(ADAPTER_BORE_D / 2, 0, ADAPTER_T))
               .cut(_cyls(_polar(ring_bolt_pcd(c) / 2, RING_BOLT_N, 11.25), 2.75, 0, ADAPTER_T)))
    asm.add(adapter, name="adapter", color=cq.Color(0.6, 0.6, 0.62))
    asm.add(parts["ring_housing"].translate((0, 0, ADAPTER_T)), name="ring", color=cq.Color(0.55, 0.55, 0.6))
    asm.add(parts["ring_pins"].translate((0, 0, ADAPTER_T)), name="ring_pins", color=cq.Color(0.75, 0.75, 0.8))
    asm.add(parts["input_carrier"], name="ring_input_carrier", color=cq.Color(0.5, 0.5, 0.55))
    asm.add(parts["eccentric_cam"].translate((0, 0, z_disc0)), name="cam", color=cq.Color(0.85, 0.7, 0.1))
    asm.add(parts["cam_spacers"].translate((0, 0, z_disc0)), name="cam_spacers", color=cq.Color(0.9, 0.8, 0.3))
    asm.add(make_cam_bearings(c).translate((0, 0, z_disc0)), name="cam_bearing", color=cq.Color(0.8, 0.8, 0.8))
    for nm, seg in (("cam_support_a", st["support_a"]), ("cam_support_b", st["support_b"])):
        asm.add(_cyl(s.D / 2 - 0.005, *seg).cut(_cyl(s.d / 2, *seg)), name=nm, color=cq.Color(0.8, 0.8, 0.8))
    d1 = parts["cycloid_disc"].translate((c.ecc, 0, z_disc0))
    d2 = parts["cycloid_disc"].rotate((0, 0, 0), (0, 0, 1), c.disc2_phase).translate((-c.ecc, 0, z_disc0 + pitch))
    asm.add(d1, name="disc1", color=cq.Color(0.85, 0.3, 0.3))
    asm.add(d2, name="disc2", color=cq.Color(0.95, 0.5, 0.2))
    asm.add(parts["output_flange"].translate((0, 0, z_fl)), name="output_flange", color=cq.Color(0.2, 0.5, 0.85))
    asm.add(parts["output_collar"].translate((0, 0, z_fl)), name="output_flange_collar", color=cq.Color(0.25, 0.55, 0.9))
    asm.add(parts["output_pins"].translate((0, 0, z_fl)), name="output_flange_pins", color=cq.Color(0.7, 0.75, 0.9))
    if "pin_bushes" in parts:
        asm.add(parts["pin_bushes"].translate((0, 0, z_fl)), name="output_flange_bushes",
                color=cq.Color(0.45, 0.45, 0.5))
    ib, ob, wb = p.output_bearing
    z_b0, z_b1 = st["output_bearing"]
    brg = _cyl(ob / 2 - 0.005, z_b0, z_b1).cut(_cyl(ib / 2, z_b0, z_b1))
    asm.add(brg, name="output_bearing", color=cq.Color(0.8, 0.8, 0.8))
    # 상완 플레이트 (출력 플랜지에 체결, 팔 방향 +X)
    z_top = joint_stack_length(p)
    arm_plate = (cq.Workplane("XY").center(100, 0).slot2D(260, 70, 0).extrude(p.arm_plate_t)
                 .translate((0, 0, z_top)))
    asm.add(arm_plate, name="upper_arm_plate", color=cq.Color(0.85, 0.3, 0.3))
    # 가스 스프링: 베이스 앵커 → 상완 앵커, 수평 자세 (조인트 프레임에서 팔 피치 평면 = XY)
    if p.has_gas_spring:
        (bx, bz), (ax, az) = p.gs_base, gas_spring_arm_anchor(p, 0.0)
        L = math.hypot(ax - bx, az - bz)
        ang = math.degrees(math.atan2(az - bz, ax - bx))
        spring = (make_gas_spring(L, p.gs_spec).rotate((0, 0, 0), (0, 0, 1), ang)
                  .translate((bx, bz, z_top + p.arm_plate_t + 15)))
        asm.add(spring, name="gas_spring", color=cq.Color(0.2, 0.7, 0.3))
    return asm, parts


def joint_stack_length(p: ShoulderParams) -> float:
    """모터 전면(Z=0)에서 출력 플랜지 상면까지의 축방향 길이."""
    return ADAPTER_T + p.cyc.cavity_len + p.out_lift + p.output_bearing[2] + p.flange_cap_t


def adapter_radius(p: ShoulderParams) -> float:
    """어댑터 플레이트·링 하우징 외경 반경."""
    c = p.cyc
    return c.r_pin_circle + c.r_pin + c.housing_t


def elbow_params() -> ShoulderParams:
    """J3 팔꿈치: 1:45 (핀 46), NEMA23 3.0 N·m 57×113 브레이크 일체형, 가스 스프링 없음.

    모터 (2026-11-06 결정 2, `잠정`): 57×76 시판품은 1.89 N·m 라 3.0 N·m 를 못 낸다. 그래서 J1 과 같은
    23HS45-4204D-B200 (3.0 N·m, 57×113, 브레이크 2 N·m, 축 Ø8×21 D-컷, oyostepper goods-397) 로 바꿨다.
    76 → 113 으로 모터가 전완 +Y 쪽으로 37 길어진다. 브레이크 길이는 미확인이라 brake_len 30 외형을 그대로 둔다.
    출력 베어링 61812 (61811 저널 Ø55 에는 Ø8 핀이 들어갈 PCD 가 없음), 캡 6 으로 적층 길이 49 유지.
    """
    # J3 캠 베어링은 6002 유지: L10 3,425 h 로 통과, 6202 로 바꾸면 전완 쪽 질량 (J2 중력 토크) 과 J3 적층이 늘어남
    cyc = CycloidParams(pins=46, r_pin_circle=63.0, r_pin=2.5, r_out_pcd=24.5, r_light_pcd=41.0,
                        d_spoke_hole=8.0, r_spoke_pcd=45.0,
                        cam_brg=BRG_6002, d_cam_bearing=BRG_6002.D, d_cam_journal=BRG_6002.d,
                        w_cam_bearing=BRG_6002.B, disc_t=9.0)
    return ShoulderParams(cyc=cyc, motor_len=113.0, name="J3_elbow", has_gas_spring=False,
                          motor_holding=3.0, torque_static=30.1,
                          output_bearing=(BRG_61812.d, BRG_61812.D, BRG_61812.B),
                          out_bearing_spec=BRG_61812, flange_cap_t=6.0, flange_bolt_pcd=76.0, flange_bolt_n=6,
                          out_pin_l=35.0, out_pin_seat=12.1, pin_bush_od=0.0,
                          motor_torque_limit=None, prestage=None)


J1_SPEED_DEG_S = 45.0           # J1 정격 속도 (arm_check.JOINT_DRIVES['J1'], 확정). 캠 L10 은 이 속도로 판정


def j1_params() -> ShoulderParams:
    """J1 요 (2026-11-06 사용자 결정 3A): J3 형 1:45 사이클로이드 + NEMA23 3.0 N·m (57×113) + 브레이크 2 N·m.

    감속부 (디스크·링·캠·베어링·출력 플랜지) 와 모터 (2026-11-06 결정 2 부터) 가 J3 와 같다.
    모터는 브레이크 일체형 23HS45-4204D-B200 (3.0 N·m, 57×113, 브레이크 2 N·m 24 V): 축 Ø8×21, D-컷 15 라
    캠 보어 Ø8 에 슬리브 없이 바로 들어간다 (oyostepper goods-397, docs/parts-candidates.md 7절, 2026-11-06 `확정`).
    Ø10 축은 브레이크 없는 23HS45-4204S (J2) 이다. 브레이크 길이는 미확인이라 brake_len 30 은 잠정.
    출력 플랜지는 base_joint 의 J1 출력축으로 터릿을 돌린다. 팔 모멘트는 크로스롤러가 받는다.
    """
    p3 = elbow_params()
    return dataclasses.replace(p3, cyc=dataclasses.replace(p3.cyc), motor_len=113.0, name="J1_base",
                               torque_static=0.0, torque_static_min=0.0)


def motor_torque_nm(p: ShoulderParams) -> float:
    """정지·저속에서 모터가 낼 수 있는 토크 N·m = 홀딩, 전류 제한이 있으면 그 값."""
    return p.motor_holding if p.motor_torque_limit is None else min(p.motor_holding, p.motor_torque_limit)


def cam_input_torque_nm(p: ShoulderParams) -> float:
    """캠(사이클로이드 입력)에 들어오는 최대 토크 N·m = 모터 토크 × 전단 비 × 전단 효율."""
    g = p.prestage
    return motor_torque_nm(p) * (g.ratio * g.eta if g else 1.0)


def total_ratio(p: ShoulderParams) -> float:
    """모터 ~ 출력 전체 감속비."""
    return p.cyc.ratio * (p.prestage.ratio if p.prestage else 1.0)


def export(p: ShoulderParams, out: Path) -> str:
    out.mkdir(parents=True, exist_ok=True)
    (out / "parts").mkdir(exist_ok=True)
    asm, parts = build(p)
    for n, obj in parts.items():
        cq.exporters.export(obj, str(out / "parts" / f"{n}.step"))
    asm.save(str(out / "shoulder_assembly.step"))
    cq.exporters.exportDXF(cq.Workplane("XY").add(parts["cycloid_disc"].val()).section(p.cyc.disc_t / 2),
                           str(out / "cycloid_disc.dxf"))
    comp = cq.Workplane().add(asm.toCompound())
    for name, d in {"iso": (1, -1.2, 0.8), "top": (0, 0, 1)}.items():
        cq.exporters.export(comp, str(out / f"shoulder_{name}.svg"),
                            opt={"width": 1200, "height": 900, "projectionDir": d, "showHidden": False,
                                 "strokeWidth": 0.5})
    try:
        import cairosvg
        from PIL import Image, ImageOps
        for name in ("iso", "top"):
            svg, png = out / f"shoulder_{name}.svg", out / f"shoulder_{name}.png"
            cairosvg.svg2png(url=str(svg), write_to=str(png), output_width=1200, background_color="white")
            if name != "top":
                ImageOps.flip(Image.open(png)).save(png)
    except ImportError:
        pass

    c = p.cyc
    gs = gas_spring_balance(p)
    lines = [f"=== {p.name} 조인트 설계 요약 ===", "",
             f"[사이클로이드 감속기] 비 {c.ratio}:1, 핀 {c.pins}개, R={c.r_pin_circle}, Rr={c.r_pin}, e={c.ecc}",
             f"  e·N/R = {c.ecc * c.pins / c.r_pin_circle:.2f}, 핀 피치 {c.pin_pitch:.1f}, 핀 간격 {c.pin_gap:.1f}",
             f"  디스크 OD {c.disc_od:.1f}, 두께 {c.disc_t}×2, 출력 핀 Ø{c.d_out_pin}×{c.n_out_pins} @PCD {2 * c.r_out_pcd}, 디스크 홀 Ø{c.d_out_hole:.1f}",
             f"  디스크 경량 구멍 Ø{c.d_light_hole}×{c.n_light_holes} @PCD {2 * c.r_light_pcd}, "
             f"스포크 구멍 Ø{c.d_spoke_hole}×{c.n_spoke_holes} @PCD {2 * c.r_spoke_pcd}, "
             f"출력 플랜지·칼라 {OUTPUT_FLANGE_MATERIAL}, 출력 핀 Ø{c.d_out_pin}×{p.out_pin_l:.0f}"
             + (f" (강 부시 Ø{p.pin_bush_od:g}/Ø{c.d_out_pin:g} {PIN_BUSH_MATERIAL})" if p.pin_bush_od else "")
             + f", 캠 베어링 {c.cam_brg.name}",
             f"  하우징 OD {2 * (c.r_pin_circle + c.r_pin + c.housing_t):.0f}, 출력 베어링 {p.output_bearing}",
             f"  모터 NEMA23 {p.motor_holding} N·m"
             + (f" (전류 제한 {p.motor_torque_limit} N·m)" if p.motor_torque_limit is not None else "")
             + (f" + 유성 {p.prestage.name} 1:{p.prestage.ratio:g} (η {p.prestage.eta}, 어댑터판 {p.prestage_adapter_t:g})"
                if p.prestage else "")
             + f", 실사용 출력 {cam_input_torque_nm(p) * 0.5 * c.ratio * 0.8:.1f} N·m, "
               f"축방향 길이 {joint_stack_length(p) - motor_face_z(p) + p.motor_len + p.brake_len:.1f}"]
    if p.has_gas_spring:
        s = p.gs_spec
        lines += ["", f"[가스 스프링 밸런서]  {s.name} (스트로크 {s.stroke:.0f}, {s.l_min:.0f}~{s.l_max:.0f}, "
                      f"{s.force:.0f} N), 베이스 앵커 {p.gs_base}, 상완 앵커 r {p.gs_arm_r:.0f} / δ {p.gs_arm_deg:+.0f}°"]
        lines += [f"  {k:28s}: {v:8.1f}" for k, v in gs.items()]
    txt = "\n".join(lines)
    (out / "design_summary.txt").write_text(txt, encoding="utf-8")
    return txt


if __name__ == "__main__":
    print(export(ShoulderParams(), Path(__file__).resolve().parents[1] / "output" / "shoulder"))
    print()
    print(export(elbow_params(), Path(__file__).resolve().parents[1] / "output" / "elbow"))
