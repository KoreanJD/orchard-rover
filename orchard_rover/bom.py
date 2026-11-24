"""부품표 BOM (WBS K4) 과 S21 예산 묶음 합계 (A5).

CAD 조립 (`base_joint.build_full_robot`: 구동체 + J1 + 팔 + 가스 스프링) 의 부품 이름과,
CAD 에 없는 구매품 (전장, 배터리, 하네스, 씰, 원격 조작, 툴, 시험) 을 한 표로 묶는다.

- 줄마다 S21 묶음 (`group`), 단계 (`stage`: 1 팔 J2·J3 시험대, 2 구동부와 전원, 3 통합) 을 단다.
- 가격 상태: `확정` = 판매 페이지나 견적에서 직접 본 값, `잠정` = 추정·검색 요약·기억값.
  해외 가격은 1 USD = 1,400원 (`잠정`) 으로 바꿨고 배송·관세는 `TS-03` 한 줄로 따로 잡는다.
- 질량은 `mass_budget.py` 시트 이름 (`refs`) 으로 가져온다. 시트에 없는 부품은 비워 둔다.
- `cad` 는 CAD 잎 이름 정규식과 CAD 1 개당 수량이다. 0 은 "이 줄 안에 포함" (예: 홀더 세트 안 베어링).
  `cad_coverage()` 가 CAD 를 한 번 만들어 모든 잎이 줄에 붙는지 (K4 누락 0), 수량이 맞는지 본다.

출처 문서: docs/parts-candidates.md, docs/drive-unit-candidates.md, docs/drive-unit-design.md,
docs/misumi-ledger.csv, docs/rocker-bogie-suspension.md (BOM 원가), docs/sealing-design.md,
docs/safety-circuit.md 8절, docs/harness-list.md, orchard_rover/power_budget.py, orchard_rover/mass_budget.py.
2026-11-08 통합 변경 (모두 `잠정`, 가격은 추정·어림): docs/mass-reduction.md (R4~R14, S1, K2), drive-unit-design.md 14절,
braking-decision.md 11절, enclosure-layout.md 8절, reducer-design.md 13절, board-design.md, mcu-board.md,
sbc-selection.md, tool-design.md. 서스펜션 피벗 재설계 줄 (로커 박스 판·스탠드오프 등) 은 아직 넣지 않았다.

실행: PYTHONUTF8=1 .venv/Scripts/python.exe -m orchard_rover.bom          (요약 출력)
      PYTHONUTF8=1 .venv/Scripts/python.exe -m orchard_rover.bom --write  (docs/bom.csv 갱신)
"""

from __future__ import annotations

import csv
import io
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

ROOT = Path(__file__).resolve().parent.parent
CSV_PATH = ROOT / "docs" / "bom.csv"
QA_DOC = ROOT / "docs" / "design-targets-qa.md"

USD = 1400.0
CONFIRMED, PROVISIONAL = "확정", "잠정"
MAKE, BUY = "make", "buy"

# S21 묶음 (design-targets-qa.md "S21 예산 배분" 표의 이름과 같게)
ARM_DRIVE, ARM_MACH, DRIVE, PARK_BRAKE = "팔 구동", "팔 가공", "구동", "주차 브레이크"
BATTERY, BODY, ELEC, REMOTE, TOOL, TEST = "배터리", "차체", "전장", "원격 조작", "툴", "시험·소모품"
RESERVE = "예비비"
GROUPS = (ARM_DRIVE, ARM_MACH, DRIVE, PARK_BRAKE, BATTERY, BODY, ELEC, REMOTE, TOOL, TEST)

STAGES = {1: "1단계 팔 J2·J3 시험대", 2: "2단계 구동부와 전원", 3: "3단계 통합"}

PC, DUC, DUD = "parts-candidates.md", "drive-unit-candidates.md", "drive-unit-design.md"
SEAL, SAFE, HARN, RBS = "sealing-design.md", "safety-circuit.md 8절", "harness-list.md", "rocker-bogie-suspension.md"
EST = "추정 (견적 없음)"


@dataclass(frozen=True)
class Row:
    id: str
    group: str
    item: str
    qty: int
    make_buy: str
    part: str          # 재질 또는 품번
    source: str
    unit_krw: int
    price_status: str
    stage: int
    note: str = ""
    cad: Tuple[Tuple[str, int], ...] = ()   # (CAD 잎 이름 정규식, CAD 1 개당 수량)
    refs: Tuple[str, ...] = ()              # mass_budget 품목 이름 (질량 출처)
    mass_kg: Optional[float] = None         # refs 가 없을 때 직접 적는 1 개 질량

    @property
    def total_krw(self) -> int:
        return self.qty * self.unit_krw


def _usd(v: float) -> int:
    return int(round(v * USD))


def _r(id, group, item, qty, mb, part, source, unit, status, stage, note="", cad=(), refs=(), mass=None) -> Row:
    if isinstance(cad, str):
        cad = ((cad, 1),)
    return Row(id, group, item, qty, mb, part, source, int(unit), status, stage, note, tuple(cad), tuple(refs), mass)


# ---------------------------------------------------------------------------
# 사이클로이드 관절 한 세트 (J1·J3 는 같은 부품, J2 는 큰 판)
# ---------------------------------------------------------------------------
def _cycloid_rows(j: str, cad_prefix: str, stage: int, big: bool) -> List[Row]:
    """j: "J1"/"J2"/"J3", cad_prefix: CAD 잎 이름 앞부분 (예 "J1/j1_", "arm/J2_")."""
    p = re.escape(cad_prefix)
    n_pins = 51 if big else 46
    k = j.lower()
    # 출력 베어링: J2·J3 은 비접촉 2RZ (D8 씰 마찰, sealing-design.md 4.1·5절, 2026-11-07 잠정), J1 은 접촉 2RS1 그대로
    if j == "J1":
        out_brg, out_seal, out_note = "61812-2RS1", "접촉 씰", "sealing-design.md 4.1 기본안: J1 은 2RS1"
    else:
        out_brg = "61816-2RZ" if big else "61812-2RZ"
        out_seal = "비접촉 씰"
        out_note = ("sealing-design.md 4.1·5절: 2RS1 이면 D8 미달 → 2RZ (SKF 품번 유통 확인, RS "
                    + ("2076989" if big else "0461962") + "). 2RS1 로 바꿔 끼우지 말 것")
    rows = [
        _r(f"AM-{k}-01", ARM_MACH, f"{j} 링 하우징", 1, MAKE, "Al 6061-T6 CNC, 황산 아노다이징", EST,
           85_000 if big else 70_000, PROVISIONAL, stage, "온라인 CNC 기준. 견적 차이가 가장 큰 항목",
           cad=f"{p}ring", refs=(f"{j}_ring_housing",)),
        _r(f"AM-{k}-02", ARM_MACH, f"{j} 링 핀 Ø5 다월", n_pins, BUY, "Ø5 h6 다월 핀 (SUJ2)", EST,
           300, PROVISIONAL, stage, f"핀 {n_pins} 개 (감속비 {n_pins - 1})",
           cad=((f"{p}ring_pins", n_pins),), refs=(f"{j}_ring_pins",)),
        _r(f"AM-{k}-03", ARM_MACH, f"{j} 입력 캐리어", 1, MAKE, "Al 6061-T6 CNC", EST, 15_000, PROVISIONAL, stage,
           cad=f"{p}ring_input_carrier", refs=(f"{j}_input_carrier",)),
        _r(f"AM-{k}-04", ARM_MACH, f"{j} 편심 캠 (입력축)", 1, MAKE, "강 선반 + 연삭", EST, 40_000, PROVISIONAL, stage,
           "저널 연삭 공차가 필요해 국내 가공 가정", cad=f"{p}cam"),
        _r(f"AM-{k}-05", ARM_MACH, f"{j} 캠 스페이서", 1, MAKE, "강 선반", EST, 6_000, PROVISIONAL, stage,
           cad=f"{p}cam_spacers", refs=(f"{j}_cam_spacers",)),
        # 2026-11-08 R13 (잠정): 스포크 구멍 8 개 추가 (reducer-design 13.2, 개정 B). 와이어 컷 구멍 몫 +3,000 어림
        _r(f"AM-{k}-06", ARM_MACH, f"{j} 사이클로이드 디스크", 2, MAKE,
           "SUJ2 와이어 컷 + 열처리 + 연삭, 스포크 구멍 8× " + ("Ø9 @PCD 102" if big else "Ø8 @PCD 90"), EST,
           73_000 if big else 63_000, PROVISIONAL, stage,
           "치형 정밀도 때문에 국내 와이어 컷 가정. 2026-11-08 스포크 구멍 (R13, 디스크 −5 %)",
           cad=((f"{p}disc[12]", 1),), refs=(f"{j}_discs",)),
        _r(f"AM-{k}-07", ARM_MACH, f"{j} 출력 플랜지", 1, MAKE, "Al 7075-T651 CNC", EST,
           60_000 if big else 50_000, PROVISIONAL, stage, cad=f"{p}output_flange", refs=(f"{j}_output_flange",)),
        _r(f"AM-{k}-08", ARM_MACH, f"{j} 출력 칼라", 1, MAKE, "Al 7075-T651 CNC", EST,
           20_000 if big else 18_000, PROVISIONAL, stage, cad=f"{p}output_flange_collar"),
        _r(f"AM-{k}-09", ARM_MACH, f"{j} 출력 핀 Ø8", 8, BUY,
           "Ø8 m6 다월 핀 (ISO 8734)" if big else "Ø8 h6 다월 핀", EST, 1_500, PROVISIONAL, stage,
           "2026-11-08 M3: 강 부시 안에 고정제 끼움, 죔새 10 µm 이하 (reducer-design 13.1)" if big else "",
           cad=((f"{p}output_flange_pins", 8),), refs=(f"{j}_output_pins",)),
        _r(f"AM-{k}-10", ARM_MACH, f"{j} 캠 베어링", 2, BUY, "6202-2Z 또는 개방형 (2RS 금지, D6)" if big else "6002-2Z 또는 개방형 (2RS 금지, D6)", EST, 4_000,
           PROVISIONAL, stage, cad=((f"{p}cam_bearing", 2),), refs=(f"{j}_cam_bearings",)),
        _r(f"AM-{k}-11", ARM_MACH, f"{j} 캠 지지 베어링", 2, BUY, "6901 (61901-2Z)", EST, 4_000, PROVISIONAL, stage,
           cad=((f"{p}cam_support_[ab]", 1),), refs=(f"{j}_cam_supports",)),
        _r(f"AM-{k}-12", ARM_MACH, f"{j} 출력 베어링 ({out_seal})", 1, BUY, out_brg, EST,
           40_000 if big else 25_000, PROVISIONAL, stage, out_note,
           cad=f"{p}output_bearing", refs=(f"{j}_output_bearing",)),
    ]
    if big:
        # 2026-11-08 M3 (잠정): J2 출력 플랜지 핀 구멍 C7 2.48 → 3.19 (reducer-design 13.1, fea-report). J2 만
        rows.append(_r(f"AM-{k}-13", ARM_MACH, f"{j} 출력 핀 부시", 8, MAKE,
                       "SUJ2 담금질·연삭, 바깥 Ø10 k6 / 안 Ø8 +0.005/+0.015 × 13.5", EST, 3_000, PROVISIONAL, stage,
                       "Al 구멍 Ø10 H7 깊이 13.5 에 Loctite 638 압입 뒤 저널 마무리. 단가 어림",
                       cad=((f"{p}output_flange_bushes", 8),), refs=(f"{j}_flange_bushes",)))
    return rows


def _rows() -> List[Row]:
    rows: List[Row] = []
    a = rows.append

    # =====================================================================
    # 팔 구동: 모터, 드라이버, J2 유성 전단, 팔 브레이크
    # =====================================================================
    a(_r("AD-01", ARM_DRIVE, "J3 모터 (브레이크 일체)", 1, BUY, "23HS45-4204D-B200 (3.0 N·m, 브레이크 2 N·m, 축 Ø8)",
         f"oyostepper goods-397 US$101.72 ({PC} 7절)", _usd(101.72), CONFIRMED, 1,
         "판매 페이지 값. J3 모터 길이 57×76 / 57×113 결정 전 (parts-candidates 10절 5번)",
         cad="arm/J3_motor", refs=("J3_motor", "J3_brake")))
    a(_r("AD-02", ARM_DRIVE, "J1 모터 (브레이크 일체)", 1, BUY, "23HS45-4204D-B200",
         f"oyostepper goods-397 US$101.72 ({PC} 7절)", _usd(101.72), CONFIRMED, 3,
         cad="J1/j1_motor", refs=("J1_motor", "J1_brake")))
    a(_r("AD-03", ARM_DRIVE, "J2 모터", 1, BUY, "23HS45-4204S (3.0 N·m, 축 Ø10)",
         f"oyostepper goods-88 US$37.76 ({PC} 7절)", _usd(37.76), CONFIRMED, 1, cad="arm/J2_motor", refs=("J2_motor",)))
    a(_r("AD-04", ARM_DRIVE, "J2 유성 전단 1:5", 1, BUY, "TQEG23-G5-D10", "oyostepper goods-959, 가격 미확인",
         98_000, PROVISIONAL, 1, "US$70 어림. 백래시 ≤ 20 arcmin (D12 배분, 판매처 미기재 → 확인)", cad="arm/J2_prestage_gearbox", refs=("J2_gearbox",)))
    a(_r("AD-05", ARM_DRIVE, "J2 브레이크 0.55 N·m 무여자 (NEMA23 후면)", 1, BUY, "품번 미선정 (D9)",
         f"범용 NEMA23 24 V 브레이크 eBay US$49.74 ({DUC} 3절 C)", _usd(49.74), PROVISIONAL, 1,
         "토크·체결 시간 미게재품. 50 ms 이하 체결 확인 필요 (safety-circuit 9절)", refs=("J2_brake",)))
    a(_r("AD-06", ARM_DRIVE, "J4·J5 구동 (브레이크 일체 모터 + 정밀 유성 1:45, 백래시 ≤ 10 arcmin)", 2, BUY,
         "17HS24-2104D-B025 (oyostepper goods-753) + NEMA17 입력 2단 정밀 유성 1:45 (45~50 허용), 출력 백래시 ≤ 10 arcmin, "
         "허용 출력 ≥ 10.4 N·m, 효율 ≥ 0.9. 감속기 품번 미선정 (후보 Anaheim GBPN-1202 계열 ≤ 9')",
         "모터 US$64.40 확정 (goods-753) + 정밀 유성 US$250 어림 (일반 NEMA17 1:50 은 20~50' 뿐, 2026-11-18 검색)",
         _usd(64.40 + 250), PROVISIONAL, 3,
         "2026-11-18 사용자 결정: D12 배분 (arm-precision-homing 2.3절) 을 구매 사양으로. 이전 품목 17HS19 + 27:1 (goods-301, "
         "결정 1 이전) 대체. 브레이크는 모터 일체라 AD-08 에서 뺌. 감속기 가격은 견적 대상",
         cad=(("arm/j[45]_motor", 1), ("arm/j[45]_gear", 0), ("arm/j[45]_motor_brake", 0)),
         refs=("J4_motor", "J4_gearbox", "J4_brake", "J5_motor", "J5_gearbox", "J5_brake")))
    a(_r("AD-07", ARM_DRIVE, "J6 기어드 스테퍼 (모터 + 1:20, 백래시 ≤ 20 arcmin)", 1, BUY, "17HS16-2004S + EG17-G20",
         EST, 70_000, PROVISIONAL, 3, "US$50 어림. 백래시 ≤ 20 arcmin 은 D12 배분 (2026-11-18), 판매처 값 확인",
         cad=(("arm/j6_motor", 1), ("arm/j6_gear", 0)), refs=("J6_motor", "J6_gearbox")))
    a(_r("AD-08", ARM_DRIVE, "J6 브레이크 0.24 N·m 무여자", 1, BUY, "NEMA17 브레이크 (oyostepper goods-392)",
         "가격 미확인", 42_000, PROVISIONAL, 3, "US$30 어림. J4·J5 는 모터 일체 브레이크 (AD-06, 2026-11-18)",
         cad="arm/j6_motor_brake", refs=("J6_brake",)))
    a(_r("AD-09", ARM_DRIVE, "J3 폐루프 드라이버 (모터 후면, CAN)", 1, BUY, "MKS SERVO57D (12~24 V, 24V_A 레일)",
         "기억값 US$45, 미확인", 63_000, PROVISIONAL, 1,
         "브레이크 일체 모터 후면에 엔코더 자석을 달 수 있는지 미확인", cad="arm/J3_motor_driver",
         refs=("J3_driver_encoder",)))
    a(_r("AD-10", ARM_DRIVE, "J1 폐루프 드라이버 (모터 후면, CAN)", 1, BUY, "MKS SERVO57D", "기억값 US$45, 미확인",
         63_000, PROVISIONAL, 3, cad="J1/j1_motor_driver", refs=("J1_driver_encoder",)))
    a(_r("AD-11", ARM_DRIVE, "J2 드라이버 (주 버스, CANopen)", 1, BUY, "Leadshine DMA882-CAN (30~100 V, 8.2 A)",
         f"Leadshine US$199 ({PC} 4절)", _usd(199), CONFIRMED, 1, "입력 하한 30 V = BMS 차단, 여유 0",
         cad="arm/J2_motor_driver", refs=("J2_driver_encoder",)))
    a(_r("AD-12", ARM_DRIVE, "J4~J6 폐루프 드라이버 (모터 후면, CAN)", 3, BUY, "MKS SERVO42D", "기억값 US$30, 미확인",
         42_000, PROVISIONAL, 3, cad="arm/j[456]_motor_driver",
         refs=("J4_driver_encoder", "J5_driver_encoder", "J6_driver_encoder")))

    # =====================================================================
    # 팔 가공: 감속기·링크 가공품 + 기구 구매품 (베어링, 핀, 가스 스프링, 레일) + 팔 씰
    # =====================================================================
    rows += _cycloid_rows("J2", "arm/J2_", 1, big=True)
    rows += _cycloid_rows("J3", "arm/J3_", 1, big=False)
    rows += _cycloid_rows("J1", "J1/j1_", 3, big=False)
    a(_r("AM-01", ARM_MACH, "J2 유성 전단 어댑터", 1, MAKE, "Al 6061-T6 CNC", EST, 28_000, PROVISIONAL, 1,
         cad="arm/J2_prestage_adapter", refs=("J2_prestage_adapter",)))
    a(_r("AM-02", ARM_MACH, "J2 입력 슬리브", 1, MAKE, "강 선반", EST, 18_000, PROVISIONAL, 1,
         cad="arm/J2_input_sleeve", refs=("J2_input_sleeve",)))
    a(_r("AM-03", ARM_MACH, "상완 레일 310", 2, BUY, "MISUMI HFS6-3030-310", EST, 6_000, PROVISIONAL, 1,
         cad="arm/upper_rail_[01]", refs=("upper_rail_HFS6_3030",)))
    # 2026-11-08 R12 (잠정): 팔 판 경량화 창·포켓 (mass-reduction 9절). 포켓 가공 몫 +3,000~5,000 어림
    a(_r("AM-04", ARM_MACH, "상완 측판 J2", 1, MAKE, "Al 6061-T6 12t 워터젯 + 가공, 경량화 창 (−19 %)", EST, 45_000, PROVISIONAL, 1,
         cad="arm/upper_plate_J2", refs=("upper_plate_J2",)))
    a(_r("AM-05", ARM_MACH, "상완 측판 J3", 1, MAKE, "Al 6061-T6 12t 워터젯 + 가공, 경량화 창 (−17 %)", EST, 40_000, PROVISIONAL, 1,
         cad="arm/upper_plate_J3", refs=("upper_plate_J3",)))
    a(_r("AM-06", ARM_MACH, "가스 스프링 상완 앵커", 1, MAKE, "강 선반", EST, 10_000, PROVISIONAL, 1,
         cad="arm/gs_anchor_arm", refs=("gs_anchor_stud",)))
    a(_r("AM-07", ARM_MACH, "가스 스프링", 1, BUY, "MISUMI FGSS22120C", "가격 미확인", 45_000, PROVISIONAL, 1,
         "로드 녹: 스테인리스형 유무 확인 (sealing 6절)", cad="gas_spring", refs=("gas_spring_FGSS22120C",)))
    a(_r("AM-08", ARM_MACH, "전완판 (J3 어댑터 겸용)", 1, MAKE, "Al 6061-T6 10t 워터젯 + 가공", EST, 32_000, PROVISIONAL, 1,
         cad="arm/fore_plate_J3", refs=("fore_plate_J3",)))
    a(_r("AM-09", ARM_MACH, "전완 연결 브라켓", 1, MAKE, "Al 6061-T6 12t, −Y 귀 2 + J4 플랜지 M6 탭 ×4 (2026-11-13)", EST, 10_000, PROVISIONAL, 3,
         cad="arm/fore_offset_bracket", refs=("fore_offset_bracket",)))
    a(_r("AM-10", ARM_MACH, "J4 하우징", 1, MAKE, "Al 6061-T6 CNC, 감속기 받침 벽 4t (Ø28, M4 ×4 PCD 36) + 플랜지 M6 ×4 관통 (2026-11-13)", EST, 40_000, PROVISIONAL, 3,
         cad="arm/j4_housing", refs=("j4_housing",)))
    a(_r("AM-11", ARM_MACH, "전완 관·허브", 1, MAKE, "Al 6061-T6 CNC, 씰 궤도 경질 아노다이징, 허브 Ø8 D-보어 + 앞끝 M4 ×4 관통 (요크 인로)", EST, 25_000,
         PROVISIONAL, 3, cad="arm/forearm_tube", refs=("forearm_tube_hub",)))
    a(_r("AM-12", ARM_MACH, "J4 롤 베어링", 1, BUY, "6810-2RZ (비접촉 씰 양면, sealing 4.3·5.3, 2026-11-07)", EST, 20_000, PROVISIONAL, 3,
         cad="arm/j4_bearing", refs=("j4_bearing_6810",)))
    a(_r("AM-35", ARM_MACH, "J4 6810 외륜 멈춤링 (홀용 C형 JIS 65)", 1, BUY, "이와타 JO-65 (MISUMI 221000767588, 홈 Ø68 × 2.7)",
         "MISUMI 페이지 4,614원 (2026-11-19 확인, misumi-ledger)", 4_614, CONFIRMED, 3,
         "2026-11-19 AM-10 하우징 80 → 86, 허브보다 먼저 끼움 (joint-reassembly J4)", cad="arm/j4_bearing_ring",
         refs=("j4_bearing_ring",)))
    a(_r("AM-36", ARM_MACH, "J4 6810 멈춤링 스페이서", 1, MAKE, "SUS304 Ø65 h9 × Ø59 × 1 t (1.1·1.2 선택 끼움, AM-10 도면)", EST, 5_000,
         PROVISIONAL, 3, "링 러그가 내륜에 닿지 않게 외륜만 누름 (2026-11-19)", cad="arm/j4_bearing_spacer",
         refs=("j4_bearing_spacer",)))
    a(_r("AM-13", ARM_MACH, "J5 요크", 1, MAKE, "Al 6061-T6 CNC 일체 (뒷판 6t + 치크 12t ×2 + 인로 Ø46 g6), 치크 창, 감속기 M4 자리파기 (2026-11-13)", EST, 48_000, PROVISIONAL, 3,
         cad="arm/j5_yoke", refs=("j5_yoke",)))
    a(_r("AM-14", ARM_MACH, "J5 지지 베어링", 1, BUY, "6001-2RS", EST, 3_000, PROVISIONAL, 3,
         cad="arm/j5_bearing", refs=("j5_bearing_6001",)))
    a(_r("AM-15", ARM_MACH, "손목 블록", 1, MAKE, "Al 6061-T6 CNC, +Y 축 Ø8 D-보어, 앞벽 Ø22 H7 + M3 ×4", EST, 35_000, PROVISIONAL, 3,
         cad="arm/wrist_block", refs=("wrist_block_stubs",)))
    a(_r("AM-16", ARM_MACH, "ISO 플랜지", 1, MAKE, "Al 6061-T6 CNC, Ø8 D-보어 + M4 세트 스크루", EST, 15_000, PROVISIONAL, 3,
         cad="arm/iso_flange", refs=("iso_flange",)))
    # J1 고정부·터릿
    a(_r("AM-17", ARM_MACH, "J1 베이스 판", 1, MAKE, "Al 6061-T6 170×820, 12 t, 바깥 6 t 면삭 (워터젯 + 가공)", EST, 60_000,
         PROVISIONAL, 3, "2026-11-08 R11·S4: 폭 200 → 170, 크로스롤러 장착면 보스 r 80 만 12 t. 2026-11-13 R14 보스 밖 10 → 6 t (−1.01 kg, 면삭량 증가분 가격 보류)",
         cad="J1/base_plate", refs=("J1_base_plate",)))
    a(_r("AM-18", ARM_MACH, "J1 크로스롤러 베어링", 1, BUY, "RB8016 80×120×16 (호환품)", EST, 70_000, PROVISIONAL, 3,
         "THK 정품은 약 20만 원대 (기억값). 호환품 정격 확인 필요", cad="J1/cross_roller", refs=("J1_cross_roller",)))
    a(_r("AM-19", ARM_MACH, "J1 터릿", 1, MAKE, "Al 6061-T6 블록 30t 일체 (판 12 + 허브 18 + 래버린스 링), 모서리 포켓 (−19 %), 허브 하면 인로 Ø50 H7 × 3", EST, 55_000, PROVISIONAL, 3,
         cad="J1/turret", refs=("J1_turret",)))
    a(_r("AM-20", ARM_MACH, "어깨 브라켓 + 거셋 ×2", 1, MAKE,
         "Al 6061-T6 10t·12t 워터젯, 브라켓 창 126×85 + 바닥 창, 거셋 삼각 구멍", EST, 50_000, PROVISIONAL, 3,
         cad="J1/shoulder_bracket", refs=("J1_bracket_gussets",)))
    a(_r("AM-21", ARM_MACH, "가스 스프링 베이스 클레비스", 1, MAKE, "Al 가공", EST, 15_000, PROVISIONAL, 3,
         cad="J1/gs_clevis", refs=("J1_gs_clevis",)))
    a(_r("AM-22", ARM_MACH, "J1 감속기 마운트판", 1, MAKE, "Al 6061-T6 10t 164×150 (2026-11-08, 이전 180×150)", EST, 35_000, PROVISIONAL, 3,
         cad="J1/j1_mount", refs=("J1_reducer_mount",)))
    a(_r("AM-23", ARM_MACH, "J1 스탠드오프 세트", 1, MAKE, "Al 선반", EST, 18_000, PROVISIONAL, 3,
         cad="J1/j1_standoffs", refs=("J1_standoffs",)))
    a(_r("AM-24", ARM_MACH, "J1 출력축 관", 1, MAKE, "Al 6061-T6 선반, 위끝 인로 Ø50 h6 × 3 (2026-11-13)", EST, 35_000, PROVISIONAL, 3,
         cad="J1/j1_output_shaft", refs=("J1_output_shaft",)))
    # 표면처리·씰 (sealing-design.md)
    a(_r("AM-25", ARM_MACH, "팔 Al 부품 황산 아노다이징 + 봉공", 1, BUY, "로트", SEAL + " 12절", 150_000, PROVISIONAL, 3,
         "J2·J3 시험대 부품 포함 한 번에"))
    a(_r("AM-26", ARM_MACH, "팔 모터·브레이크·드라이버 커버 J1~J6", 6, MAKE, "ASA 1~2 mm (3D 프린트 또는 사출) + EPDM 개스킷",
         SEAL + " 6절, enclosure-layout 4절", 20_000, PROVISIONAL, 3,
         "2026-11-08: J2~J6 합 304 g (mass_budget *_motor_cover), J1 은 enclosure/J1_motor_cover"))
    a(_r("AM-27", ARM_MACH, "ePTFE 벤트 M12 (팔 커버)", 6, BUY, "압력 평형 벤트", SEAL + " 6절", 8_000, PROVISIONAL, 3))
    a(_r("AM-28", ARM_MACH, "IP68 케이블 글랜드 M16", 10, BUY, "PUR 외경 인서트", SEAL + " 7절", 2_500, PROVISIONAL, 3))
    # AM-29 (J4 앞끝 TC 50×65×8 립 씰) 은 2026-11-07 삭제: 기동 마찰로 D8 미달. 6810-2RZ + 하우징 래버린스 스커트로 대체
    a(_r("AM-30", ARM_MACH, "J6 출력 V링", 1, BUY, "VA-8", SEAL + " 4.5", 2_000, PROVISIONAL, 3))
    a(_r("AM-31", ARM_MACH, "O링 세트 (J4·J6 뒤판)", 1, BUY, "단면 1.5~2.0 NBR", SEAL + " 4.3, 4.5", 10_000, PROVISIONAL, 3))
    a(_r("AM-32", ARM_MACH, "J4·J6 뒤판, J5 베어링 캡, J1 래버린스 링", 4, MAKE, "Al 3t / 선반", SEAL + " 4.2~4.5",
         10_000, PROVISIONAL, 3))
    a(_r("AM-33", ARM_MACH, "액상 개스킷·나사 고정제·실 와셔", 1, BUY, "Loctite 518, 243 상당, 본디드 실 와셔 M5·M6",
         SEAL + " 4.1", 60_000, PROVISIONAL, 1))
    a(_r("AM-34", ARM_MACH, "팔 체결류", 1, BUY, "A4-70, 강도 볼트 10.9 아연 플레이크", SEAL + " 12절", 50_000,
         PROVISIONAL, 1, refs=("fasteners_j1", "fasteners_upper", "fasteners_forearm", "fasteners_wrist")))

    # =====================================================================
    # 구동: 휠마다 구동 유닛 (drive-unit-design.md 배치 (a)). 브레이크는 모터 일체 → 주차 브레이크 묶음 0
    # =====================================================================
    a(_r("DR-01", DRIVE, "휠 250×50 가황 고무, Al 허브", 6, BUY, "Tente IEP250x50-Ø20 (RS Korea 787-2032)", f"{DUC} 1절 검색 요약",
         106_190, PROVISIONAL, 2, "데이터시트 동하중 500 kg · 정하중 1,000 kg, 질량 2.37 kg (2026-11-13, 잠정: RS 품번 ↔ Tente 품번 대응은 검색 요약). 판정은 동하중 × 감액 0.7 = 3,434 N",
         cad="rover/wheel_[FMR]", mass=2.37))
    a(_r("DR-02", DRIVE, "주행 모터 60각 BLDC 200 W + 일체 스프링 브레이크 (IP65)", 6, BUY,
         "Keya KY60ACS0402-30 계열 (0.64 N·m, 3,000 rpm, 브레이크 0.56~0.62 N·m = 0.59 ±5 % 사양, 입고 100 % 검사)",
         f"ozrobotics US$140 + 배송 ({DUC} 2절 C)", _usd(140), PROVISIONAL, 2,
         "48 V 권선 표기. 36 V 권선·체결 80 ms 이하 견적 필요. 2026-11-08 R14: 브레이크 전수 측정·선별 (0.62 초과 불용, "
         "braking-decision 11절), 선별 수율 견적. 질량 K1 1.0 + 브레이크 0.26. CAD 외형은 모터+감속기+어댑터 링",
         cad="rover/drive_unit_[FMR]", mass=1.26))
    a(_r("DR-03", DRIVE, "주행 감속기 60각 2단 유성 1:32 (역구동, IP54)", 6, BUY,
         "Neugart PLE060-032 (T2D 37, T2max 44, T2Stop 88 N·m, 출력축 Ø14 h7)",
         f"eBay 신품 €99 한 건 → 약 16만 원 ({DUC} 9절 C, mass-reduction.md R7). 정가 미확인", 160_000, PROVISIONAL, 2,
         "2026-11-08 R7 (drive-unit-design 14절). 이전 줄 PLF60 1:30 12.6만. 드라이버 상전류 제한 1.375 N·m 전제. "
         "길이 (CAD 65 + 플랜지 10) 도면 확인", mass=1.1))
    a(_r("DR-04", DRIVE, "조 커플링", 6, BUY, "조 커플링 Ø14 키 A5 (PLE060 출력축) ↔ Ø25 상당", EST, 15_000, PROVISIONAL, 2,
         cad="rover/coupling_[FMR]", mass=0.15))
    a(_r("DR-05", DRIVE, "어댑터 링 (감속기 ↔ 로커·보기 판)", 6, MAKE, "Al 6061-T6 CNC", EST, 25_000, PROVISIONAL, 2,
         "CAD 는 구동 유닛 외형에 포함", mass=0.2))
    a(_r("DR-06", DRIVE, "휠축 Ø25 중공 Ø10, 키홈·스냅링 홈", 6, MAKE, "S45C 조질, 건드릴 Ø10, 무전해 니켈", EST, 40_000,
         PROVISIONAL, 2, "2026-11-08 R6: 속찬 0.77 → 중공 0.65 kg. 중공 가공 몫 +1만 어림",
         cad="rover/wheel_shaft_[FMR]", mass=0.65))
    a(_r("DR-07", DRIVE, "휠축 베어링", 12, BUY, "6005-2RS", EST, 5_000, PROVISIONAL, 2,
         cad="rover/wheel_bearing_[FMR](_in)?", mass=0.08))
    a(_r("DR-08", DRIVE, "휠축 베어링 하우징", 12, MAKE, "Al 7075-T6 CNC, 경질 아노다이징", EST, 23_000, PROVISIONAL, 2,
         "2026-11-08 R5: 유닛당 하우징 2 + 6005 ×2 가 0.60 → 0.32 kg. 끼워맞춤 (−10~50 °C) 확인",
         cad="rover/bearing_housing_[FMR](_in)?", mass=0.08))
    a(_r("DR-09", DRIVE, "휠축 스페이서", 12, MAKE, "Al 선반", EST, 3_000, PROVISIONAL, 2,
         cad="rover/shaft_spacer_[FMR](_in)?"))
    a(_r("DR-10", DRIVE, "키 허브 어댑터 (휠 볼트 체결)", 6, MAKE, "Al 7075-T6 CNC, 경질 아노다이징", EST, 35_000, PROVISIONAL, 2,
         "CAD 는 휠 형상에 포함. 2026-11-08 R4: SS400 0.40 → 7075 0.14 kg, 키 홈 면압 시험", mass=0.14))
    a(_r("DR-11", DRIVE, "평행 키 8×7×30 + 스냅링", 6, BUY, "S45C 키, 축용 C형 멈춤링 25", EST, 2_000, PROVISIONAL, 2))
    a(_r("DR-12", DRIVE, "휠축 V링", 12, BUY, "VA-25", f"{DUD} 4절 (a) 밀봉", 1_500, PROVISIONAL, 2))
    a(_r("DR-13", DRIVE, "주행 컨트롤러 (VESC형, CAN)", 6, BUY, "Flipsky 75100", f"공식 몰 $65~85 ({DUC} 6절)",
         105_000, PROVISIONAL, 2, "하드웨어 enable 없으면 EL-05 KH 필요. 상전류 제한 모터 1.375 N·m (PLE060 보호, F5)"))
    a(_r("DR-14", DRIVE, "감속기 IP54 보강 커버 (어댑터 링 안쪽·감속기 둘레)", 6, MAKE, "Al 1 t 판금 또는 ASA + 개스킷",
         EST, 15_000, PROVISIONAL, 2, "2026-11-08 R7: PLE060 IP54 → sealing-design Z8. 형상 CAD 미반영"))

    # =====================================================================
    # 배터리 (결정 5C, parts-candidates 3절 A안)
    # =====================================================================
    a(_r("BT-01", BATTERY, "셀 21700 5 Ah 고방전 (10S6P)", 60, BUY, "Molicel INR-21700-P50B (연속 60 A)",
         f"{PC} 3절 (US$7 어림, P50B 단가 미확인), mass-reduction.md S1", _usd(7), PROVISIONAL, 2,
         "2026-11-08 S1 10S5P ×50 → 2026-11-09 사용자 결정 10S6P P50B ×60, 1,080 Wh. 국내 유통 구매 전제 (항공 위험물)", mass=0.071))
    a(_r("BT-02", BATTERY, "BMS 10S 150 A급 CAN", 1, BUY, "Daly 또는 JK 10S 150 A CAN", f"{PC} 3절", 120_000,
         PROVISIONAL, 2, "150 A CAN 품번 미확인 (40 A 품번만 확인)"))
    a(_r("BT-03", BATTERY, "팩 조립 + IP65 외함 + ePTFE 벤트", 1, BUY, "국내 팩 업체 의뢰", f"{PC} 3절", 150_000,
         PROVISIONAL, 2, "sealing-design 9절. 10S6P 팩 6.3 kg (power_budget 항목 합, 2026-11-14. 이전 어림 7.0)"))
    a(_r("BT-04", BATTERY, "충전기 42 V 5 A", 1, BUY, "10S Li-ion 충전기", EST, 50_000, PROVISIONAL, 2))
    a(_r("BT-05", BATTERY, "충전구 IP67 + 캡", 1, BUY, "IP67 2P 소켓", SEAL + " 9절", 15_000, PROVISIONAL, 2))

    # =====================================================================
    # 차체: 프레임, 판재, 피벗, 차동, 체결류
    # =====================================================================
    a(_r("CH-01", BODY, "프레임 프로파일 1000", 4, BUY, "MISUMI HFS5-4040-1000", "output/robot/frame_cut_list.txt",
         17_000, PROVISIONAL, 2, cad="rover/frame_rail_(low|top)", mass=1.28))
    a(_r("CH-02", BODY, "프레임 프로파일 720", 7, BUY, "MISUMI HFS5-4040-720", "output/robot/frame_cut_list.txt",
         13_000, PROVISIONAL, 2, cad=(("rover/frame_cross_(low|top)_[FB]", 1), ("rover/frame_cross_diff", 1),
                                      ("J1/crossmember_[rf]", 1)), mass=0.92))
    a(_r("CH-03", BODY, "프레임 프로파일 350", 4, BUY, "MISUMI HFS5-4040-350", "output/robot/frame_cut_list.txt",
         8_000, PROVISIONAL, 2, cad="rover/frame_post_(FL|FR|BL|BR)", mass=0.45))
    a(_r("CH-04", BODY, "프로파일 추가 가공 (끝단 M5 탭 + 렌치 홀)", 22, BUY, "MISUMI 가공 옵션",
         "frame_cut_list.txt 맞대기 22 곳", 1_000, PROVISIONAL, 2))
    a(_r("CH-05", BODY, "선입 T너트 M5", 60, BUY, "MISUMI HNTT5-5", "misumi-ledger.csv 2026-11-06", 449, CONFIRMED, 2))
    a(_r("CH-06", BODY, "차체 체결류", 1, BUY, "M5·M6·M8 A4-70 / 10.9 아연 플레이크", EST, 60_000, PROVISIONAL, 2))
    a(_r("CH-07", BODY, "로커 판", 2, MAKE, "Al 6061-T6 12t 워터젯 + 탭", f"{RBS} BOM 원가 (판 ×4 23만)", 60_000,
         PROVISIONAL, 2, cad="rover/rocker_plate"))
    a(_r("CH-08", BODY, "보기 판", 2, MAKE, "Al 7075-T651 10t 워터젯 + 탭, 테이퍼 포켓 (B 쪽 살 16 → 휠 쪽 살 10, r10) + B→M 암 Ø22, 0.73 kg (R2 확대 2026-11-13)", f"{RBS} BOM 원가 (7075 상향 어림)", 55_000,
         PROVISIONAL, 2, cad="rover/bogie_plate"))
    a(_r("CH-09", BODY, "보기 외측 판 (B 보스 Ø70)", 2, MAKE, "Al 7075-T651 10t 워터젯 + 보스 가공, 포켓 살 9~10 + Ø22, 0.57 kg (R2 확대 2026-11-13)", EST, 50_000,
         PROVISIONAL, 2, "P2: 6004ZZ 바깥 베어링 압입 보스", cad="rover/bogie_outer_plate"))
    a(_r("CH-10", BODY, "전방 포크 (외측)", 2, MAKE, "Al 6061-T6 12t 워터젯", f"{RBS} BOM 원가 (포크+스탠드오프 8만)",
         17_000, PROVISIONAL, 2, cad="rover/fork_F"))
    a(_r("CH-11", BODY, "포크 스탠드오프", 8, MAKE, "Al 선반, M10 관통", f"{RBS} BOM 원가", 4_000, PROVISIONAL, 2,
         cad="rover/standoff_F[01](_in)?"))
    a(_r("CH-12", BODY, "보기 스탠드오프", 4, MAKE, "Al 선반 + 탭", EST, 4_000, PROVISIONAL, 2,
         cad="rover/bogie_standoff[01]"))
    a(_r("CH-13", BODY, "스윙 멈춤 핀 Ø10", 6, BUY, "평행 핀 Ø10 (MISUMI 상당)", EST, 2_000, PROVISIONAL, 2,
         cad=(("rover/rocker_stop_pin[01]", 1), ("rover/bogie_stop_pin", 1))))
    a(_r("CH-14", BODY, "피벗 클램프 (레일 아래 감쌈)", 2, MAKE, "Al 7075-T651 밀링, 약 0.57 kg", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08)", 60_000,
         PROVISIONAL, 2, "SHF20·스토퍼 블록 대체. 레일 접촉 강도 시험 필요 (C6)", cad="rover/pivot_clamp"))
    a(_r("CH-15", BODY, "로커 고정 축 (단붙이, 중공)", 2, MAKE, "SCM440 조질 선반 (Ø36/Ø32/Ø25, 구멍 Ø10)", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08)",
         20_000, PROVISIONAL, 2, "sealing 11절: 저널 경질 크롬 검토", cad="rover/rocker_shaft"))
    a(_r("CH-16", BODY, "피벗 클램프 앞뒤 평행 핀 Ø5", 4, BUY, "평행 핀 Ø5 (MISUMI 상당)", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08)", 1_000,
         PROVISIONAL, 2, "CAD 생략"))
    a(_r("CH-17", BODY, "로커 테이퍼 롤러 베어링", 4, BUY, "32005X (배면 조합 ×2 쌍)", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08) (카탈로그 미확인)", 12_000,
         PROVISIONAL, 2, "C0 34 kN 기억값, orchard-misumi-check 필요",
         cad=(("rover/rocker_bearing", 1), ("rover/rocker_bearing_out", 1))))
    a(_r("CH-18", BODY, "차동 베어링 홀더 세트 (6001 ×2 포함)", 1, BUY, "MISUMI BGRBB6001DD-25",
         "ZZ 22,770원 × DD 1.1 추정 (rocker_bogie_params)", 25_050, PROVISIONAL, 2,
         cad=(("rover/diff_holder", 1), ("rover/diff_bearing", 0))))
    a(_r("CH-19", BODY, "로커 축 예압 너트 + 와셔", 2, BUY, "KM5 + MB5", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08) (카탈로그 미확인)", 3_000, PROVISIONAL, 2,
         cad="rover/spindle_nut"))
    a(_r("CH-20", BODY, "보기 축 (로커 판·바깥 판 압입, 중공)", 2, MAKE, "SCM440 조질 Ø20 × 161.5 (머리 Ø25 × 2, 안쪽 STW20 홈 Ø19 × 1.35), 구멍 선반, 소재 Ø28", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08)",
         12_000, PROVISIONAL, 2, "압입 공차 미정", cad="rover/bogie_shaft"))
    a(_r("CH-21", BODY, "보기 베어링", 4, BUY, "6004ZZ", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08) (카탈로그 미확인)", 3_000, PROVISIONAL, 2,
         cad=(("rover/bogie_bearing", 1), ("rover/bogie_bearing_out", 1))))
    a(_r("CH-22", BODY, "피벗 스페이서 (로커·보기·차동)", 10, MAKE, "S45C/Al 선반", EST, 2_500, PROVISIONAL, 2,
         cad=(("rover/rocker_spacer", 1), ("rover/bogie_spacer(_mid|_out)?", 1),
              ("rover/diff_spacer(_top)?", 1))))
    a(_r("CH-23", BODY, "차동 포스트 (핀 Ø12 포함)", 1, MAKE, "Al + S45C 핀", f"{RBS} BOM 원가 (바·포스트 5만)", 25_000,
         PROVISIONAL, 2, cad="rover/diff_post"))
    a(_r("CH-24", BODY, "차동 바 770", 1, MAKE, "Al 판 워터젯 + 탭 (diff_bar.dxf)", f"{RBS} BOM 원가", 30_000, PROVISIONAL, 2,
         cad="rover/diff_bar"))
    a(_r("CH-25", BODY, "차동 핀 스냅링", 1, BUY, "MISUMI STWN12", f"{RBS} BOM 원가", 1_800, PROVISIONAL, 2,
         cad="rover/diff_ring"))
    a(_r("CH-26", BODY, "차동 바 끝 구면 베어링", 2, BUY, "GE8E 상당", EST, 6_000, PROVISIONAL, 2,
         "정격·치수 미확인 (rocker-bogie 미결)", cad="rover/diff_eye"))
    a(_r("CH-27", BODY, "차동 링크 (M8 나사봉 + 로드엔드)", 2, BUY, "PHS8 상당 ×2 + 나사봉", EST, 25_000, PROVISIONAL, 2,
         cad="rover/link"))
    a(_r("CH-28", BODY, "로커 쪽 링크 볼 + 와셔", 2, BUY, "로드엔드 볼 M8 상당", EST, 6_000, PROVISIONAL, 2,
         cad="rover/link_ball"))
    a(_r("CH-29", BODY, "후방 범프 멈춤 브라켓", 2, MAKE, "Al 판금/가공", EST, 10_000, PROVISIONAL, 2,
         cad="rover/bump_stop"))
    a(_r("CH-30", BODY, "범프 우레탄 패드", 2, BUY, "우레탄 패드", EST, 3_000, PROVISIONAL, 2, cad="rover/bump_pad"))
    a(_r("CH-31", BODY, "차체 Al 부품 아노다이징, 강 부품 무전해 니켈", 1, BUY, "로트", SEAL + " 12절", 100_000,
         PROVISIONAL, 2))
    a(_r("CH-32", BODY, "배터리·제어함 받침", 1, MAKE, "Al 2 t 판금 + 리브 3 t L 앵글 리벳", EST, 50_000, PROVISIONAL, 2,
         "2026-11-08 R10: 판 3 → 2 mm, 리브 3 mm 유지 (enclosure-layout 8절)", mass=2.05))
    a(_r("CH-33", BODY, "보기 축 멈춤링", 2, BUY, "STW20 (보기 축 안쪽 끝, 로커 판 안쪽 면)", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08) (카탈로그 미확인)", 300, PROVISIONAL, 2,
         cad="rover/bogie_ring"))
    a(_r("CH-34", BODY, "로커 상자 스탠드오프 Ø30 + M10 관통 볼트", 10, MAKE, "Al 선반 + M10 10.9", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08) (전방 3 + 후방 암 2, 좌우)",
         4_000, PROVISIONAL, 2, cad="rover/box_standoff[0-4]"))
    a(_r("CH-35", BODY, "휠 자리 스페이서 (보기 M·R)", 8, MAKE, "Al 선반", EST, 2_000, PROVISIONAL, 2,
         "R3 휠 자리 (보기 판 안쪽·외측 판 안쪽)", cad="rover/seat_spacer_[MR](_in)?"))
    a(_r("CH-36", BODY, "로커 상자 판 (내측 포크를 P~B 로 연장)", 2, MAKE, "Al 6061-T6 12t 워터젯 + 탭", "rocker-bogie-suspension.md 피벗 재설계 P2 (2026-11-08)", 45_000,
         PROVISIONAL, 2, "M1 상자 + P2 후방 암 44 폭", cad="rover/fork_F_in"))

    # =====================================================================
    # 전장: 전원, 안전 회로 (safety-circuit 8절), 제어, 하네스 (harness-list)
    # =====================================================================
    a(_r("EL-01", ELEC, "팔 DC-DC 절연 24 V 500 W (24V_A)", 1, BUY, "Mean Well SD-500L-24", f"{PC} 6절 (US$150~160)",
         220_000, PROVISIONAL, 1, "원격 on/off 필요 (safety 8절). 단종 표시 확인. 1단계 시험대 J3 전원. 정격 21 A (잠정, 2026-11-13): 트렁크 퓨즈 30 A, 입력 퓨즈 25 A. "
         "질량 1.15 kg (RS 0491251, mass-reduction K2)", mass=1.15))
    a(_r("EL-02", ELEC, "보조 DC-DC 18~75 V → 24 V 300 W 절연", 1, BUY, "중국 절연 모듈 (포팅형)", EST, 70_000,
         PROVISIONAL, 2, "RSD-300E-24 (18만, 입력 46.8 V 상한) 대신. 입력 18~75 V 데이터시트 확인"))
    a(_r("EL-03", ELEC, "주 접촉기 K1 (150 A, 미러 보조 접점)", 1, BUY, "TE/Kilovac EV200 계열", EST, 150_000,
         PROVISIONAL, 2, "safety 8절: 개방 50 ms 이하"))
    a(_r("EL-04", ELEC, "프리차지 K2 + 저항", 1, BUY, "릴레이 + 권선 저항", EST, 25_000, PROVISIONAL, 2))
    a(_r("EL-05", ELEC, "구동 분기 접촉기 KH (조건부)", 1, BUY, "DC 100 A 보조 접촉기", EST, 60_000, PROVISIONAL, 2,
         "컨트롤러 하드웨어 enable 이 확인되면 뺀다 (safety 9절 5번)"))
    a(_r("EL-06", ELEC, "안전 릴레이 SR (이중 채널, 안전 지연 출력 0.25 s)", 1, BUY, "Omron G9SE / Pilz PNOZ 지연형",
         EST, 250_000, PROVISIONAL, 2, "응답 30 ms 이하, 교차 단락·피드백·감시 리셋"))
    a(_r("EL-07", ELEC, "KT 릴레이 (36V_T, DC 60 V 20 A 이상, 미러 접점)", 1, BUY, "DC 보조 접촉기", EST, 45_000,
         PROVISIONAL, 2, "1차 툴 경로 = 예초 헤드 350 W + 슬라이드 30 W (12.7 A, 1.25 배 15.8 A) 라 15 → 20 A (2026-11-20)"))
    a(_r("EL-47", ELEC, "KJ2 릴레이 (J2 경로, DC 60 V 10 A, 미러 접점)", 1, BUY, "DC 보조 접촉기", EST, 40_000,
         PROVISIONAL, 2, "EL-07 에서 나눔 (2026-11-20). 2차 팔 전용"))
    a(_r("EL-08", ELEC, "KB1~KB4·KW 강제 안내 릴레이 (24 V 유도 부하)", 5, BUY, "Omron G7SA 상당 + 소켓", EST, 25_000,
         PROVISIONAL, 2, "KB3·KB4 6 A 부족하면 보조 접촉기. KW 는 MCB 워치독 구동 (board-design 2.1, mcu-board 1절)"))
    a(_r("EL-09", ELEC, "브레이크 소거 TVS/바리스터", 12, BUY, "양방향 TVS", SAFE, 1_000, PROVISIONAL, 2))
    a(_r("EL-10", ELEC, "차체 비상정지 버튼 IP65 (좌, 우)", 2, BUY, "버섯 버튼 2NC + 보호 링", SAFE, 35_000,
         PROVISIONAL, 2))
    a(_r("EL-11", ELEC, "리셋 버튼 + 키 스위치", 1, BUY, "IP65", SAFE, 30_000, PROVISIONAL, 2))
    a(_r("EL-12", ELEC, "퓨즈·홀더 (FU0 125 A, FU-J2, 툴 20 A, 24V_A 30 A, 팔 DC-DC 입력 25 A, FU-BA, FU-BW ×6, 분기함, 보드 미니 블레이드 12, ATO 10 A)",
         1, BUY, "로트 + 미니 블레이드 PSB 11 + MCB 1, 32 V ATO 10 A 1 (Littelfuse 0287010)",
         HARN + " 퓨즈 표, board-design 3절", 95_000, PROVISIONAL, 2,
         "보드 퓨즈 몫 +1.5만 어림 (예비 포함). 보드 위 홀더는 EL-16·EL-34 부품에 포함"))
    a(_r("EL-13", ELEC, "회생 초퍼 (스위치 + IP65 Al 저항 2.0 Ω)", 1, BUY,
         "자체 회로 + 알루미늄 저항 2.0 Ω, 첨두 968 W 이상 / 연속 300 W", "power-architecture.md 4절",
         60_000, PROVISIONAL, 2, "2026-11-08: 2.2 → 2.0 Ω (22 A). 저항선 H-C8 6 mm² (2026-11-23, DTHD 사이즈 8 EL-48)"))
    a(_r("EL-14", ELEC, "MCU 개발 보드 (FDCAN ×3, 1단계 시험대)", 1, BUY, "NUCLEO-G474RE", EST, 35_000, PROVISIONAL, 1,
         "1단계 시험대 CAN 제어부터 사용. 2단계부터는 EL-34 MCB (같은 칩, mcu-board 1절)"))
    a(_r("EL-15", ELEC, "SBC 모듈 (영상·원격·순찰 녹화)", 1, BUY, "NVIDIA Jetson Orin Nano 8GB 모듈",
         "sbc-selection.md 표 (모듈 약 35만 원, 기억값, 견적 필요)", 350_000, PROVISIONAL, 2,
         "2026-11-19 범위 변경 (제초·운반·순찰, 원격 조작): 1차 부하 61 % 통과. 2차 자율 인지 때 같은 260핀 Orin NX 16GB (약 90만) 로 모듈만 교체"))
    a(_r("EL-39", ELEC, "SBC 산업용 캐리어 (CAN 1 또는 USB-CAN, GMSL2 디시리얼라이저 입력, 9~36 V 입력)", 1, BUY, "품번 미선정",
         "sbc-selection.md 6절 (30~60만 원, 기억값)", 450_000, PROVISIONAL, 2, "범위 가운데 값"))
    a(_r("EL-40", ELEC, "SBC 방열 (열전달 패드 + 외부 방열판 연결 브래킷)", 1, MAKE, "Al 가공 + 열전달 패드",
         "sbc-selection.md 6절", 20_000, PROVISIONAL, 2, "가격 어림"))
    # 2026-11-08 (잠정): F7·F8 회로·PCB 초안 (board-design.md). 가격은 PCB 시제 5 장 + 부품 1 대분 + 시제 조립 어림
    a(_r("EL-16", ELEC, "PSB 전원·안전 분배 보드 (F7, 4층 외층 2 oz, 250×180, 부품 약 264)", 1, BUY,
         "자체 PCB + 부품 + 조립 (hardware/kicad/power_safety)", EST + ", 어림: PCB 12만 + 부품 35만 + 조립 13만",
         600_000, PROVISIONAL, 2, "LTC4359 ×3, INA228, ADS1115 ×2, 미니 블레이드 홀더 11. 24V_A 감지 U25, DC-DC 끄기 Q17·U24 (2026-11-18, 부품 +3천 원 안팎). 이전 EL-16 (F7+F8 2 장 16만) 을 나눔"))
    a(_r("EL-17", ELEC, "제어함 IP66 Al (몸통·뚜껑 2 mm) + 벽면 방열판 0.33 K/W + 개스킷 + ePTFE 벤트 + 글랜드 판", 1, BUY,
         "다이캐스트함", SEAL + " 8절", 130_000, PROVISIONAL, 2,
         "2026-11-08 R8·R9: 3 → 2 mm (2.09 kg), 방열판 0.25 → 0.33 K/W (2.29 kg). 차양 EL-33 전제"))
    a(_r("EL-18", ELEC, "경고등·부저", 1, BUY, "IP65 경광등 + 부저", HARN + " H-C10", 30_000, PROVISIONAL, 2))
    a(_r("EL-19", ELEC, "커넥터 Deutsch DTP 4P 쌍", 6, BUY, "DTP04-4P / DTP06-4S", HARN + " H-C1~3",
         15_000, PROVISIONAL, 2, "24V_A 는 DTHD 단극으로 분리 (EL-46, 2026-11-18). DTP 사이즈 12 접점은 12~14 AWG (최대 3.31 mm²)"))
    a(_r("EL-20", ELEC, "커넥터 Deutsch DT04-8P 쌍", 6, BUY, "DT04-8P / DT06-8S, 금도금", HARN + " H-C4", 15_000,
         PROVISIONAL, 2))
    a(_r("EL-21", ELEC, "커넥터 Deutsch DT·DTP 2P 쌍", 3, BUY, "DT 2P ×2, DTP 2P ×1", HARN + " H-A10, H-C5, 팔 베이스 36V_T",
         10_000, PROVISIONAL, 2, "2026-11-23 H-C8 초퍼를 DTHD 사이즈 8 (EL-48) 로 옮겨 4 → 3. 36V_T 4 mm² (2차) 는 DTP 사이즈 12 "
         "범위 밖 → 꼬리 2.5 mm² 안 (2차 개정 때)"))
    a(_r("EL-46", ELEC, "커넥터 Deutsch DTHD 단극 사이즈 8 쌍 (팔 베이스 24V_A +, 0V)", 2, BUY,
         "DTHD04-1-8P / DTHD06-1-8S + 0460-204-08141 / 0462-203-08141 (대안 Amphenol ATHD04-1-8P + AT60/AT62-..-08141)",
         "TE 페이지 (8~10 AWG, 60 A, 씰 절연 외경 4.83~6.09 mm 확정). DigiKey DTHD04-1-8P US$4.27, 접점 약 US$4, 나머지 어림",
         24_000, PROVISIONAL, 3, "접점 TE 공급 불가 표시, DigiKey 재고 0 (13주) → 견적에 ATHD 함께. 사이즈 8 압착 공구 미조사. "
         "꼬리·S1 은 외경 4.83~6.09 mm 6 mm² 단심 (harness-list)"))
    a(_r("EL-48", ELEC, "커넥터 Deutsch DTHD 단극 사이즈 8 쌍 (초퍼 저항선 H-C8 R+, R−)", 2, BUY,
         "EL-46 과 같은 품번 (DTHD04-1-8P / DTHD06-1-8S + 0460-204-08141 / 0462-203-08141, 대안 ATHD)",
         "TE 페이지 (8~10 AWG, 60 A 확정), 가격은 EL-46 어림", 24_000, PROVISIONAL, 2,
         "2026-11-23 새 줄 (1차). H-C8 4 → 6 mm². DTP 2P (EL-21) 는 접점 12~14 AWG·25 A 라 30 A 퓨즈보다 약했다"))
    a(_r("EL-22", ELEC, "커넥터 M12 A 4P·5P 쌍 (금도금)", 7, BUY, "M12 A 격벽 + 필드", HARN + " H-A2, H-A5, H-T2, H-C6, H-C9 ×2, H-C10",
         15_000, PROVISIONAL, 2))
    a(_r("EL-23", ELEC, "커넥터 M12 A 8P 쌍", 3, BUY, "M12 A 8P", HARN + " H-A3, H-A5, H-C6", 20_000, PROVISIONAL, 3))
    a(_r("EL-24", ELEC, "커넥터 M12 L 5P 쌍 (16 A)", 1, BUY, "M12 L 5P", HARN + " H-T1", 45_000, PROVISIONAL, 3))
    a(_r("EL-25", ELEC, "팔 분기함 JB1·2·3·5·6 (IP65 + 글랜드)", 5, BUY, "소형 IP65 함", HARN + " H-A9", 12_000,
         PROVISIONAL, 3))
    a(_r("EL-26", ELEC, "팩 커넥터 175 A급 (IP67 또는 덮개)", 1, BUY, "대전류 커넥터", HARN + " H-C7, " + SEAL + " 9절",
         40_000, PROVISIONAL, 2))
    a(_r("EL-27", ELEC, "차체 케이블 (휠 상선·신호, 팩 50 mm², 버튼·경고)", 1, BUY, "차폐 3C×2.5, 6C×0.25+2C×0.5 등",
         HARN + " 차체 표", 120_000, PROVISIONAL, 2))
    a(_r("EL-28", ELEC, "팔 고유연 PUR 케이블 (트렁크 2.5 m + 분기)", 1, BUY, "24V_A S1~S3 2×6 mm² (2026-11-13, 이전 4 mm², S1·커넥터 꼬리는 외경 4.83~6.09 mm 단심) + 2×4 mm², STP, 3C, 5C, 분기 2×1.0, 본딩선 1.5 mm² 녹황",
         HARN + " 팔 표. 6 mm²·본딩선 가격 차이 (어림 +2만 원 안팎) 는 견적 보류", 100_000, PROVISIONAL, 3,
         refs=("harness_upper", "harness_forearm", "harness_wrist")))
    a(_r("EL-29", ELEC, "단자·수축튜브·타이·주름관 Ø20 PA12", 1, BUY, "로트", HARN + ", " + SEAL + " 7절", 60_000,
         PROVISIONAL, 2))
    a(_r("EL-30", ELEC, "컨포멀 코팅 (드라이버·자체 기판·BMS)", 1, BUY, "AR/UR 스프레이", SEAL + " 6절, 8.3", 25_000,
         PROVISIONAL, 3))
    a(_r("EL-31", ELEC, "정전 홀드업 콘덴서 뱅크 (24V_A 47 mF 35 V ×3, J2 3.3 mF 63 V ×2, 이상적 다이오드 2, 블리드 2)",
         1, BUY, "전해 콘덴서 나사 단자형 + 이상적 다이오드 제어기", "arm_check.HOLDUP_RAILS, stage1-test-bench.md 7절",
         140_000, PROVISIONAL, 2, "D9 결정 3. 1단계 시험대는 일부 (J2 뱅크, 24V_A ×1) 를 먼저 산다"))
    a(_r("EL-32", ELEC, "경고 표지 세트 (1차 W4·W6 좌우, W7~W10, W12~W16 13 장, UV 내후 PET)", 1, BUY, "주문 인쇄 라벨",
         "enclosure-layout.md 5·7절, enclosure.labels()", 30_000, PROVISIONAL, 2,
         "CAD output/robot/warning_labels.step (전체 조립 밖). 가격 어림", mass=0.05))
    a(_r("EL-33", ELEC, "제어함 차양 (Al 1 t 흰 도장, Ø8 스탠드오프 ×4, 손나사)", 1, MAKE, "Al 1 t 판금 + 도장",
         "enclosure-layout.md 2·8절", 30_000, PROVISIONAL, 2,
         "E7 필수 (차양 없음 −4.5 °C). 뚜껑 위 25 mm, 뚜껑 열 때 손나사로 뗌", mass=0.47))
    a(_r("EL-34", ELEC, "MCB MCU·CAN 캐리어 (F7(b), 4층, 140×100, 부품 약 160, STM32G474RET6 실장)", 1, BUY,
         "자체 PCB + 부품 + 조립 (hardware/kicad/mcu_can)", EST + ", 어림: PCB 6만 + 부품 16만 + 조립 8만",
         300_000, PROVISIONAL, 2, "ADM3053 ×2 (절연 CAN), TPS3430 + 차지 펌프 KW 구동. 24V_A 감지 PB4·DC-DC 끄기 PC15 입력단 (2026-11-18). mcu-board.md"))
    a(_r("EL-35", ELEC, "SBC CAN 인터페이스", 1, BUY, "USB-CAN 2채널 (SocketCAN) 또는 CAN HAT",
         "sbc-selection.md 6절 (약 10만, 기억값)", 100_000, PROVISIONAL, 2,
         "FDCAN3 SBC 링크 (mcu-board 5절 2번). EL-39 캐리어에 CAN 이 있으면 뺀다"))
    a(_r("EL-36", ELEC, "보드 간 리본 J_IF (2×10 IDC 케이블 + 소켓 2)", 1, BUY, "2.54 mm 2×10 IDC", "board-design.md 3절",
         5_000, PROVISIONAL, 2))
    a(_r("EL-37", ELEC, "24V_A 경로 M5 볼트 + 링 단자 (PSB J14~J19)", 6, BUY, "M5 A4-70 + 와셔 + 링 단자 50 A급",
         "board-design.md 3절", 1_500, PROVISIONAL, 2))
    a(_r("EL-38", ELEC, "션트 켈빈 감지선 인라인 퓨즈", 2, BUY, "인라인 퓨즈 홀더 + 소전류 퓨즈", "board-design.md 7절",
         3_000, PROVISIONAL, 2, "INA228 켈빈 입력 보호"))

    # =====================================================================
    # 원격 조작
    # =====================================================================
    a(_r("RC-01", REMOTE, "무선 비상정지 (2채널 안전 출력, 끊김 60 ms 이하)", 1, BUY, "미선정 (G11)", EST, 300_000,
         PROVISIONAL, 2, "안전 등급 무선 정지기는 고가 가능. 최우선 견적"))
    a(_r("RC-02", REMOTE, "조작기 (게임패드형)", 1, BUY, "USB/무선 게임패드, 운용자 노트북 사용 가정", EST, 60_000,
         PROVISIONAL, 2, "운용자 노트북은 BOM 밖 (보유 가정)"))
    a(_r("RC-03", REMOTE, "무선 AP (조작·영상 링크)", 1, BUY, "옥외 Wi-Fi AP", EST, 60_000, PROVISIONAL, 2))
    a(_r("RC-04", REMOTE, "전방 카메라 IP65", 1, BUY, "USB 또는 IP 카메라", EST, 80_000, PROVISIONAL, 2))
    a(_r("RC-05", REMOTE, "손목 카메라 (GMSL2 동축 PoC, IP 등급) + 굴곡형 동축 케이블 (동적 10×d 이하)", 1, BUY, "미선정", EST, 100_000, PROVISIONAL, 3,
         "H-A6 길이 초과 미결", cad="arm/wrist_camera", refs=("wrist_camera",)))
    # 2차 자율 키트 (2026-11-24, docs/autonomy-plan.md 3절). 1차 차체에 붙는 부품이지만 S20 에 따라 2차 몫
    AUTO = "autonomy-plan.md 3절 (2026-11-24 웹 조사, 환율 USD 1,400·EUR 1,600)"
    a(_r("AU-01", REMOTE, "3D 라이다 (360°, 0.1~40 m, IP67, 6.5 W, 265 g)", 1, BUY, "Livox Mid-360",
         AUTO + ". livoxtech.com 정가 US$979 (관세 따라 바뀜)", 1_370_000, PROVISIONAL, 3,
         "열 따라가기·장애물 보호장 (SF-13). 0.27 kg", mass=0.265))
    a(_r("AU-02", REMOTE, "RTK GNSS 수신기 + L1/L2 안테나 (NTRIP 보정)", 1, BUY,
         "u-blox ZED-F9P 보드 (ArduSimple simpleRTK2B 급) + ANN-MB 안테나", AUTO + ". 보드 €172 + 안테나 어림 €70",
         390_000, PROVISIONAL, 3, "머리땅 회전·작업 구역 (SF-14). 보정은 국토지리정보원 VRS (무료, 가입 필요)", mass=0.20))
    a(_r("AU-03", REMOTE, "라이다·안테나 마운트 + 케이블 (M12, 이더넷)", 1, BUY, "기성 라이다 브래킷 + 기성 케이블", EST, 50_000,
         PROVISIONAL, 3, "적재대 앞 높이 0.9 m 마운트 (어림)", mass=0.25))

    # =====================================================================
    # 툴 (A6 전동 가위 1 종, H2 모델 미정)
    # =====================================================================
    # 1차 제초·적재 (2026-11-19 범위 변경, 모두 어림 `잠정`. 단순 외형 CAD 는 C 단계 1차 조립 weeder/·deck/)
    WEED = "weeder-design.md, weeder.py"
    WEB = "parts-candidates.md 11절 (2026-11-23 웹 조사, 환율 USD 1,400·EUR 1,600·GBP 1,850)"
    a(_r("WD-01", TOOL, "예초 헤드 (BLDC 모터 + 줄날 헤드 + 헤드 덮개)", 1, BUY,
         "1순위 Turnigy Aerodrive SK3 5065-236KV (0.53 kg, 14극 = 7극쌍 가정, 10S) + M10×1.25 LH 가공 허브 + 범용 줄날 헤드",
         WEB, 145_000, PROVISIONAL, 2, "지름 350 mm, 평균 350 W 어림. 제초 1.84 h (weeder.power). 모터 236KV 가격·극수 미확인 "
         "(275KV US$81 기준). 0.79 kg 넘으면 Flipsky 5065 270KV 0.45 kg (42 V 허용 확인 뒤)", mass=0.79,
         cad=(("weeder/weeder_head", 1), ("weeder/weeder_line", 0))))
    a(_r("WD-02", TOOL, "예초 헤드 모터 드라이버 (VESC, CAN id 21)", 1, BUY, "Flipsky Mini FSESC 6.7 Pro 70A (VESC 6.6, 14~60 V, 130 g)",
         WEB + ". flipsky.net US$74 할인가", 104_000, PROVISIONAL, 2, "2026-11-23 0.30 → 0.13 kg (방열판 포함 판매처 값)",
         mass=0.13, cad="weeder/weeder_head_driver"))
    a(_r("WD-03", TOOL, "좌우 슬라이드 (벨트 축 + 폐루프 브레이크 스테퍼)", 1, BUY,
         "igus drylin ZLW-1040 Standard 02 행정 500 (70 mm/rev, 무급유, 약 1.7 kg) + Leadshine CS-M22323B (NEMA23 2.3 N·m 5 A, "
         "24 V 브레이크, 1000선 엔코더, 1.65 kg)", WEB + ". ZLW 는 100·600 행정 정가 사이 어림 83만, 모터 약 150 EUR 어림",
         1_070_000, PROVISIONAL, 2, "촉수 비킴 비 1.44 (weeder.dodge_check). 2026-11-23 25만 어림 → 107만 (기성 덮개 벨트 축 중 "
         "풀·흙에 맞는 무급유 축). 줄이는 안: MISUMI 프레임 + MGN 레일 + GT 벨트 자작 약 25~35만 (−72~−82만, 먼지 대책 설계 필요). "
         "확인: ZLW 300 mm 외팔 모멘트 한계, 모터 브레이크 24 V", mass=3.35,
         cad=(("weeder/weeder_rail", 1), ("weeder/weeder_carriage", 0), ("weeder/weeder_slide_motor", 0))))
    a(_r("WD-04", TOOL, "비켜 돌기 스윙 암 (스프링 복귀)", 1, MAKE, "Al 판·축·스프링, 암 300 mm, 예압 8.6 N·m (접촉 30 N 이하)", WEED + ", " + EST,
         80_000, PROVISIONAL, 2, "질량은 스위치 (WD-12) 포함. 스위치 값은 2026-11-23 WD-12 로 나눔", mass=0.90,
         cad=(("weeder/weeder_swing_arm", 1), ("weeder/weeder_post", 0), ("weeder/weeder_feeler", 0))))
    a(_r("WD-05", TOOL, "높이 조절 (30~100 mm)", 1, MAKE, "수동 클램프 (1차)", WEED + ", " + EST, 50_000, PROVISIONAL, 2, "질량은 WD-03 슬라이드에 포함",
         cad="weeder/weeder_height_clamp"))
    a(_r("WD-06", TOOL, "예초 장치 장착 브라켓 + 비산 덮개", 1, MAKE, "Al 판금 붐·브라켓 + 비산 덮개", WEED + ", " + EST, 70_000, PROVISIONAL, 2, "케이블은 WD-10", mass=2.10,
         cad=(("weeder/weeder_bracket", 1), ("weeder/weeder_boom", 0), ("weeder/weeder_guard", 0))))
    a(_r("WD-07", TOOL, "슬라이드 드라이버 (CiA 402 CANopen 폐루프 스테퍼, 24~48 V, 브레이크 출력, DI 3)", 1, BUY,
         "Nanotec CL4-E-2-12 (12~58 V, 6 A rms, DI 4, CSP·0x60FD TX-PDO 매뉴얼 확인) + 브레이크 MOSFET (출력 100 mA 라 외부)",
         WEB + ". nanotec.com 143 EUR", 239_000, PROVISIONAL, 2,
         "툴 버스 노드 0x23, 36V_T 직접 급전. 질량 미공개 (어림 그대로). 일체형 PD4-E591L42 (IP65, 103만) 는 비싸서 뺌",
         mass=0.25))
    a(_r("WD-08", TOOL, "헤드 전원 스위치 KHD (반도체 안티 스파크, 60 V 30 A, 24 V enable)", 1, BUY,
         "Flipsky Anti Spark Switch Al PCB V1.0 200A (12~60 V) + 버튼 단자에 포토 MOSFET (TOOL_EN 24 V 구동)",
         WEB + ". US$32 할인가", 50_000, PROVISIONAL, 2,
         "TOOL_EN 구동, 기능 스위치 (안전 차단은 KT). enable 입력이 문서에 없어 버튼 단자 전압을 시험대에서 확인. "
         "안 되면 Crydom D1D40 (3.5~32 V 제어, 40 A, 약 15만, 돌입 제한 저항 필요)", mass=0.08))
    a(_r("WD-09", TOOL, "슬라이드 홈·보관 스위치 (유도형 근접 M8, NO, IP67, 케이블 포함)", 1, BUY,
         "Autonics PR08-2DP (M8, PNP NO, 10~30 V, 2 mm, IP67, 2 m 케이블)", WEB + ". Farnell UK £34.66 (국내 대리점 미확인, 더 쌀 수 있음)",
         64_000, PROVISIONAL, 2, "단선 = 보관 아님 → 순찰 거부", mass=0.05))
    a(_r("WD-10", TOOL, "예초 하네스 H-W1~W5 (36V_T 12 AWG 1.1 m, 툴 버스 STP + 4C 1.1 m, 슬라이드 모터 0.85 m, 헤드 상선·센서 고유연 1.45 m ×2)", 1, BUY,
         "DTP 2P, M12 A 8P, M8 3P ×2, MT30", "harness-list 1차 예초 장치, electrical-architecture 10절, " + EST, 60_000, PROVISIONAL, 2,
         "예초 장치 케이블 (WD-06 에서 옮김). 2026-11-23 질량 어림 0.40 → 계산 0.46 (chassis_harness.weeder_harness_kg)", mass=0.46))
    a(_r("WD-11", TOOL, "케이블 체인 (안 폭 약 25 mm, 굽힘 반경 75, 약 0.5 m + 고정·이동 브라켓)", 1, BUY,
         "품번 미선정. H-W4 헤드 상선 + H-W5 센서선, 고정점 = 행정 가운데", "harness-list 1차 예초 장치, " + EST, 30_000, PROVISIONAL, 2,
         "2026-11-23 새 줄. 헤드 VESC 를 캐리지에 달면 이 줄 대신 36V_T·CAN 이 체인에 들어간다. 같은 날 품번: igus 15.025.075.0 "
         "(안 25×17, R75) 0.55 m (18 링크) + 1025.34PZ 브라켓, TME US$41 + 6.25. 0.40 kg/m → 0.25 kg", mass=0.25))
    a(_r("WD-12", TOOL, "스윙·촉수 스위치 (안전 쪽 NC 배선)", 1, BUY,
         "스윙: Omron D4N-4162 (IP67, 1NO+1NC 강제 개로, 롤러 레버). 촉수: Omron WLNJ-S2G-N (코일 스프링 헤드, IP67, 550 mm 막대 연장)",
         WEB + ". TME US$31.90, RS UK £56.35", 149_000, PROVISIONAL, 2,
         "2026-11-23 WD-04 에서 나눔. 질량은 WD-04 (0.90 kg) 에 포함. 확인: WLNJ 에 550 mm 막대 하중. 단선 = 트립·나무 (안전 쪽)"))
    a(_r("DK-01", TOOL, "적재대 (30 kg, 고정 고리)", 1, MAKE, "Al 판 600×500×3 + 테·고정 고리, 팔 베이스 자리", WEED + ", " + EST, 100_000,
         PROVISIONAL, 2, mass=3.03, cad=(("deck/deck_plate", 1), ("deck/deck_rim", 0), ("deck/deck_tie_rings", 0))))
    a(_r("TL-01", TOOL, "전동 가위 본체 (가위 + 스위치 박스 + 연결 코드, 배터리·충전기 없음)", 1, BUY,
         "마끼다 DUP361Z (36 V, 33 mm)", "tool-design.md 1절 (약 45만 원, 기억값, 국내가 미확인)", 450_000,
         PROVISIONAL, 3, "H2 1순위 (잠정). 1.1절 조건 1~6 실패면 2순위 중국산 32 mm (약 20만)", refs=("tool_shear",)))
    a(_r("TL-02", TOOL, "수동 퀵체인저 + 툴 브라켓", 1, MAKE,
         "Al 7075 판 2, Ø6 g6 핀 2, 경화 부시 2, M6 캡티브 손나사 2, O링 + 툴 브라켓", "tool-design.md 2절", 100_000,
         PROVISIONAL, 3, "CAD 0.97 kg (질량 시트 0.7 은 갱신 전)", refs=("tool_changer_mount",)))
    a(_r("TL-03", TOOL, "툴 노드 (CAN, TOOL_EN, 전원 스위칭)", 1, BUY, "자체 소형 기판", EST, 50_000, PROVISIONAL, 3))
    a(_r("TL-04", TOOL, "접촉 센서", 1, BUY, "리밋 스위치 IP67", EST, 20_000, PROVISIONAL, 3))
    # 2026-11-08 tool-design.md 5절 제안 (잠정, 가격 미확인 → 어림)
    a(_r("TL-05", TOOL, "DUP361 예비 연결 코드 (잘라서 손목까지 연장)", 1, BUY, "마끼다 순정 연결 코드", EST, 50_000,
         PROVISIONAL, 3, "가격 미확인, 어림"))
    a(_r("TL-06", TOOL, "LXT 18 V 더미 배터리 어댑터 (스위치 박스 36V_T 급전)", 2, BUY, "LXT 18 V 더미 배터리", EST,
         25_000, PROVISIONAL, 3, "가격 미확인, 어림. H2 조건 1 실패 시 불필요"))
    a(_r("TL-07", TOOL, "트리거 당김 솔레노이드 24 V (행정 10 mm) + 레버", 1, BUY, "품번 미선정", EST, 30_000,
         PROVISIONAL, 3, "힘은 H2 트리거 측정 후. 0.08 kg 어림"))
    a(_r("TL-08", TOOL, "퀵체인저 접점 (10핀 스프링 핀 블록 + 금도금 패드 블록 + M8 근접 센서)", 1, BUY, "품번 미선정",
         EST, 60_000, PROVISIONAL, 3, "착좌 감지 + 인터록 루프 (KT 코일 직렬)"))

    # =====================================================================
    # 시험·소모품
    # =====================================================================
    a(_r("TS-01", TEST, "J2·J3 시험대 (받침, J2 어댑터 대용, 토크 암, 추, 36 V 전원)", 1, BUY, "로트", EST, 320_000,
         PROVISIONAL, 1, "1단계 전용. stage1-test-bench.md 3절 1~9번 (36 V 실험 전원, 회생 클램프, 차단 릴레이 포함)"))
    a(_r("TS-05", TEST, "1단계 시험 계기 (로드셀·인디케이터, 다이얼 게이지, 열전대, 전류·전압 기록, 프로니 브레이크)", 1, BUY,
         "로트", "stage1-test-bench.md 3절 10~14번", 125_000, PROVISIONAL, 1, "TS-02 (그리스·소모품) 와 따로"))
    a(_r("TS-02", TEST, "그리스·세척·계측 소모품", 1, BUY, "내수성 그리스 (D6) 등", EST, 80_000, PROVISIONAL, 1))
    a(_r("TS-03", TEST, "해외 배송·관세·부가세", 1, BUY, "해외 구매분 약 625만 원 × 12 %", f"{PC} 읽는 법 (+10~20 %)",
         750_000, PROVISIONAL, 2, "단계별로 나뉘지만 2단계에 몰아 잡음. 2026-11-08 해외분 약 +225만 (PLE060, Jetson "
         "Orin NX + 캐리어, PSB·MCB 시제, USB-CAN) 반영 400 → 625만"))
    a(_r("TS-04", TEST, "3단계 통합 시험 소모품 (호스 시험, 경사판, 운송)", 1, BUY, "로트", EST, 100_000,
         PROVISIONAL, 3, "V-S16 호스 시험, S6 경사 시험 받침"))
    return rows


ROWS: Tuple[Row, ...] = tuple(_rows())

# ---------------------------------------------------------------------------
# 1차 / 2차 (2026-11-19 사용자 결정: 1차 작업을 전정 → 제초·운반·순찰로 바꿈)
# 팔·가위·팔 전장·1단계 팔 시험대는 지우지 않고 2차 보관으로 둔다. S21 (1차 예산) 합계는 1차 줄만 센다.
# ---------------------------------------------------------------------------
PHASE2_IDS = frozenset({
    "TL-01", "TL-02", "TL-03", "TL-04", "TL-05", "TL-06", "TL-07", "TL-08",   # 전동 가위·퀵체인저·툴 노드 (팔 끝)
    "EL-01", "EL-25", "EL-28", "EL-31", "EL-37", "EL-46", "EL-47",             # 팔 DC-DC·24V_A·팔 분기함·팔 케이블·홀드업
    "EL-23", "EL-24",                                                          # 팔·툴 M12 8P·L 5P (H-A3·A5, H-T1)
    "RC-05",                                                                   # 손목 카메라
    "EL-14", "TS-01", "TS-02", "TS-05",                                        # 1단계 팔 시험대
    "AU-01", "AU-02", "AU-03",                                                 # 2차 자율 키트 (autonomy-plan.md)
})


def phase(r: Row) -> int:
    """1 = 1차 제작 (제초·운반·순찰), 2 = 2차 보관 (팔·가위)."""
    return 2 if r.group in (ARM_DRIVE, ARM_MACH) or r.id in PHASE2_IDS else 1


PHASE1_ROWS: Tuple[Row, ...] = tuple(r for r in ROWS if phase(r) == 1)


def rows() -> List[Row]:
    return list(ROWS)


# ---------------------------------------------------------------------------
# 질량 (mass_budget 연결)
# ---------------------------------------------------------------------------
def unit_mass(r: Row) -> Optional[float]:
    if r.refs:
        from orchard_rover import mass_budget as mb
        by = {i.name: i for i in mb.items()}
        return sum(by[n].total for n in r.refs) / r.qty
    return r.mass_kg


# ---------------------------------------------------------------------------
# 합계
# ---------------------------------------------------------------------------
def _rows_of(which: Optional[int]) -> Tuple[Row, ...]:
    return ROWS if which is None else tuple(r for r in ROWS if phase(r) == which)


def totals_by_group(which: Optional[int] = 1) -> Dict[str, int]:
    """묶음별 합계. which=1 (기본) 은 1차 제작분 (S21), 2 는 2차 보관분, None 은 전부."""
    out = {g: 0 for g in GROUPS}
    for r in _rows_of(which):
        out[r.group] += r.total_krw
    return out


def totals_by_stage(which: Optional[int] = 1) -> Dict[int, int]:
    out = {s: 0 for s in STAGES}
    for r in _rows_of(which):
        out[r.stage] += r.total_krw
    return out


def grand_total(which: Optional[int] = 1) -> int:
    return sum(r.total_krw for r in _rows_of(which))


def confirmed_ratio() -> float:
    """금액 기준 `확정` 가격 비율."""
    return sum(r.total_krw for r in ROWS if r.price_status == CONFIRMED) / grand_total(None)


def s21_allocation(path: Path = QA_DOC) -> Dict[str, int]:
    """design-targets-qa.md "S21 예산 배분" 표 → {묶음: 만 원}. 합계 줄은 뺀다."""
    text = path.read_text(encoding="utf-8")
    i = text.index("**S21 예산 배분**")
    out: Dict[str, int] = {}
    started = False
    for line in text[i:].splitlines()[1:]:
        if not line.startswith("|"):
            if started:
                break
            continue
        started = True
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) < 2 or not re.fullmatch(r"\d[\d,]*", cells[1]):
            continue
        out[cells[0]] = int(cells[1].replace(",", ""))
    return out


# ---------------------------------------------------------------------------
# CAD 대조 (K4 누락 0) — CAD 를 한 번 만든다 (약 20 초)
# ---------------------------------------------------------------------------
def cad_leaf_keys(phase: int = 1) -> List[str]:
    """전체 조립의 잎 부품 키 목록 (중복 포함). 형식 "rover/wheel_F", "J1/j1_disc1", "arm/J2_ring", "gas_spring",
    1차는 "deck/deck_plate", "weeder/weeder_head".

    구동체 잎은 좌우 꼬리 _L/_R 를 뗀다 (같은 부품 두 개).
    """
    from orchard_rover.base_joint import build_full_robot

    full, _ = build_full_robot(0.0, phase=phase)
    keys: List[str] = []

    def walk(asm, top: Optional[str]) -> None:
        for ch in asm.children:
            t = top or ch.name
            if ch.children:
                walk(ch, t)
            else:
                leaf = re.sub(r"_[LR]$", "", ch.name) if t == "rover" else ch.name
                keys.append(leaf if top is None else f"{t}/{leaf}")

    walk(full, None)
    return keys


# 1차 조립에만 있는 줄 (2차 팔 조립 대조에서 뺀다)
PHASE1_ONLY_PREFIX = ("WD-", "DK-")
# 1차 조립에서 자리를 옮긴 같은 부품: CH-02 의 J1 크로스멤버 2 본이 적재대 받침 (base_joint.deck_crossmembers)
PHASE1_CAD_ALIAS = {r"J1/crossmember_[rf]": r"deck/crossmember_[rf]"}


def cad_rows(phase: int = 1) -> Tuple[Row, ...]:
    """phase 조립과 대조할 줄: 1차 = phase(r) == 1 인 줄, 2차 = 1차 전용 (예초 장치·적재대) 을 뺀 모든 줄."""
    if phase == 1:
        return PHASE1_ROWS
    return tuple(r for r in ROWS if not r.id.startswith(PHASE1_ONLY_PREFIX))


def cad_coverage(keys: Optional[List[str]] = None, phase: int = 1) -> Dict[str, object]:
    """CAD 잎마다 맞는 BOM 줄을 찾고, 줄마다 CAD 개수 × 개당 수량이 BOM 수량과 같은지 본다.

    phase 1 (기본): 1차 조립 (구동체 + 적재대 + 예초 장치) ↔ 1차 줄. phase 2: 2차 조립 (구동체 + J1 + 팔) ↔ 1차 전용
    줄을 뺀 줄. 1차에서는 PHASE1_CAD_ALIAS 로 옮긴 부품의 패턴을 바꿔 본다.
    반환: missing (줄이 없는 잎), multi (줄이 둘 이상인 잎), qty_mismatch {id: (bom, cad)}, unused (CAD 에 없는 패턴).
    """
    keys = cad_leaf_keys(phase) if keys is None else keys
    rows_ = cad_rows(phase)
    alias = PHASE1_CAD_ALIAS if phase == 1 else {}
    pats = [(r, re.compile(alias.get(p, p)), n, alias.get(p, p)) for r in rows_ for p, n in r.cad]
    missing, multi = [], []
    count: Dict[str, int] = {}
    hit = set()
    for k in keys:
        m = [(r, n, p) for r, rx, n, p in pats if rx.fullmatch(k)]
        if not m:
            missing.append(k)
        elif len({r.id for r, _, _ in m}) > 1:
            multi.append(k)
        for r, n, p in m:
            count[r.id] = count.get(r.id, 0) + n
            hit.add((r.id, p))
    mismatch = {r.id: (r.qty, count.get(r.id, 0)) for r in rows_ if r.cad and count.get(r.id, 0) != r.qty}
    unused = [f"{r.id}:{p}" for r, _, _, p in pats if (r.id, p) not in hit]
    return {"leaves": len(keys), "missing": missing, "multi": multi, "qty_mismatch": mismatch, "unused": unused}


# ---------------------------------------------------------------------------
# CSV
# ---------------------------------------------------------------------------
COLUMNS = ("id", "group", "item", "qty", "make_buy", "part", "source", "unit_krw", "total_krw", "price_status",
           "mass_kg", "stage", "cad", "note", "phase")


def render_csv() -> str:
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(COLUMNS)
    for r in ROWS:
        m = unit_mass(r)
        w.writerow([r.id, r.group, r.item, r.qty, r.make_buy, r.part, r.source, r.unit_krw, r.total_krw,
                    r.price_status, "" if m is None else f"{m:.3f}", r.stage,
                    "; ".join(p if n == 1 else f"{p} x{n}" for p, n in r.cad), r.note, phase(r)])
    return buf.getvalue()


def write_csv(path: Path = CSV_PATH) -> None:
    path.write_text(render_csv(), encoding="utf-8")


def summary_lines() -> List[str]:
    alloc = s21_allocation()
    tg = totals_by_group()
    lines = [f"BOM {len(ROWS)} 줄, 합계 {grand_total() / 1e4:,.0f} 만 원, 확정 가격 비율 {confirmed_ratio():.1%}", "",
             f"{'묶음':12s} {'배분':>6s} {'BOM':>6s} {'차이':>6s}  (만 원)"]
    for g in GROUPS:
        a = alloc.get(g, 0)
        b = tg[g] / 1e4
        lines.append(f"{g:12s} {a:6d} {b:6.0f} {b - a:+6.0f}")
    lines.append(f"{RESERVE:12s} {alloc.get(RESERVE, 0):6d}")
    lines.append("")
    for s, name in STAGES.items():
        lines.append(f"{name}: {totals_by_stage()[s] / 1e4:,.0f} 만 원")
    return lines


if __name__ == "__main__":
    if "--write" in sys.argv:
        write_csv()
        print(f"썼음: {CSV_PATH}")
    print("\n".join(summary_lines()))
    if "--cad" in sys.argv:
        cov = cad_coverage()
        print("\nCAD 대조:", {k: v for k, v in cov.items()})
