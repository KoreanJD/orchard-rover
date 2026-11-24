"""F7(a) 전원·안전 분배 보드 (PSB).

근거: docs/safety-circuit.md (2, 3, 8, 9절), docs/power-architecture.md (3절), docs/harness-list.md.
큰 전류 소자(FU0, 션트, K1, K2, KJ2, KT, KH, KB1~KB4, 홀드업 콘덴서, 블리드 저항)는 보드 밖
DIN·샤시 부품이다(BOM EL-03~08, EL-31). 이 보드는 그 사이의 퓨즈, 코일 구동, 브레이크 양극 차단 배선,
이상적 다이오드와 블리드, 전압·전류 측정, 상태 입력을 맡는다.

도메인 (접지 셋, 서로 절연):
  AUX : 보조 DC-DC 24 V, 0 V = GND. 안전 릴레이, 코일, 브레이크, 논리.
  BUS : 주 버스 음극 0V_BUS (넷 이름 GND_BUS). J2 홀드업, 버스 전압·전류 측정 (절연 I2C로 읽음).
  A   : 팔 절연 레일 0V_A (넷 이름 GND_A). 24V_A 홀드업 (절연 I2C로 읽음).
  EXT : 팔 DC-DC 원격 on/off 단자 (포토커플러 출력, 어느 접지에도 묶지 않음).

정격 판정에 쓰는 최대 전압 (Vmax 필드):
  +24V 계열 정상 25.2 V (24 V +5 %), 과도 53.3 V (SMCJ33CA 클램프). 반도체·콘덴서는 과도값, 퓨즈는 정상값.
  코일·브레이크 스위치 FET 드레인: 정상 25.2 + TVS 클램프 53.3 = 78.5 V.
  주 버스: 44.05 V (E4, 초퍼 동작). 주 버스 쪽에는 TVS를 두지 않는다 (초퍼가 맡음, 4절).
  24V_A: 27 V (레일 클램프), 과도 58.1 V (SMCJ36CA).
"""

import os

from schgen import Board

# 실장 변형 (2026-11-19 범위 변경). 1차 (예초·운반·순찰) 에는 팔이 없어 팔 전용 회로를 실장하지 않는다 (DNP).
# 지우지 않고 2차 실장 선택으로 둔다: ORC_BOARD_PHASE=2 로 생성하면 전부 실장. 기판 (패턴·배치) 은 두 변형이 같다.
#   J2   J2 버스 홀드업 (LTC4359 U17, Q10·Q11, 블리드 지연, J_J2)
#   A    24V_A 홀드업 (LTC4359 U18, Q13~Q16, 블리드 지연, SMCJ36CA, M5 러그 J14~J19)
#   DCEN 팔 DC-DC 원격 끄기 Q17·U24 (2026-11-18)
#   ASNS 24V_A 붕괴 감지 U25 (2026-11-18)
#   U10 + 4.7k + J9  팔 DC-DC 원격 on/off 포토커플러와 단자
# 그대로 두는 것: A·BUS 도메인 절연 측정 (U19~U21, U13~U16). 펌웨어가 ADS1115 0x4A 를 계속 읽고 (값 0 V), 없으면
# I2C 읽기 실패로 ADC 작업 감시가 멈춘다. DRV_EN·TOOL_EN 출력 (1차 TOOL_EN = 헤드 릴레이 KHD 코일).
BOARD_PHASE = int(os.environ.get("ORC_BOARD_PHASE", "1"))
PHASE2_GROUPS = ("J2", "A", "DCEN", "ASNS")
PHASE2_REFS = ("U10", "J9")
VARIANT = "2차 전용 (1차 DNP)"

FP = {
    "R0603": "Resistor_SMD:R_0603_1608Metric",
    "R1206": "Resistor_SMD:R_1206_3216Metric",
    "C0603": "Capacitor_SMD:C_0603_1608Metric",
    "C0805": "Capacitor_SMD:C_0805_2012Metric",
    "C1210": "Capacitor_SMD:C_1210_3225Metric",
    "SMA": "Diode_SMD:D_SMA",
    "SMC": "Diode_SMD:D_SMC",
    "SOT23": "Package_TO_SOT_SMD:SOT-23",
    "SOT235": "Package_TO_SOT_SMD:SOT-23-5",
    "TDSON": "Package_TO_SOT_SMD:TDSON-8-1",
    "MSOP8": "Package_SO:MSOP-8_3x3mm_P0.65mm",
    "MINI": "Fuse:Fuseholder_Blade_Mini_Keystone_3568",
    "ATO": "Fuse:Fuseholder_Blade_ATO_Littelfuse_Pudenz_2_Pin",
    "RPACK": "Resistor_SMD:R_Array_Convex_4x0603",
    "TP": "TestPoint:TestPoint_Pad_D1.5mm",
    "LUG": "MountingHole:MountingHole_5.3mm_M5_DIN965_Pad",
    "HOLE": "MountingHole:MountingHole_3.2mm_M3",
}


def mstb(n: int) -> str:
    return f"Connector_Phoenix_MSTB:PhoenixContact_MSTBA_2,5_{n}-G-5,08_1x{n:02d}_P5.08mm_Horizontal"


# 정격 메모 (전부 잠정, 데이터시트 대조 전)
MSTB = dict(Vrated="250V", Irated="12A", MPN="Phoenix MSTBA 2,5/x-G-5,08 + MSTB 2,5/x-ST", Rating="잠정")
V24 = "25.2V"       # +24V 정상 최대
V24T = "53.3V"      # +24V 과도 (SMCJ33CA 클램프)
VSW = "78.5V"       # 코일·브레이크 스위치 드레인 최대
VBUS = "44.05V"
VA = "27V"
VAT = "58.1V"

RULES = {}


def build() -> Board:
    b = Board("power_safety", "F7(a) 전원·안전 분배 보드 PSB")
    net = b.net
    # 넷 속성: 도메인, 선폭 근거 전류(퓨즈 정격), 선폭
    for n, cur, w in [("AUX_RAW", 10, 2.5), ("AUX_F", 10, 2.5), ("+24V", 10, 2.5), ("24V_SR", 5, 1.0),
                      ("SR_A", 5, 1.0), ("SR_B", 5, 1.0), ("SR_AD", 5, 1.0), ("SR_BD", 5, 1.0),
                      ("K1_N", 5, 1.0), ("K2_N", 5, 1.0), ("BRKA_FEED", 2, 0.6), ("BRKA_P", 2, 0.6),
                      ("BRKA_N", 2, 0.6), ("BRKA_SW", 2, 0.6), ("BRKW_FEED", 5, 1.0), ("WBRK_P", 5, 1.0),
                      ("WBRK_N", 5, 1.0), ("BRKW_SW", 5, 1.0), ("24V_MCU", 1, 0.5), ("24V_FB", 1, 0.5)]:
        net(n, "AUX", w, cur)
    for k in range(1, 7):
        net(f"WBRK{k}_P", "AUX", 0.6, 2)
    for n, cur, w in [("J2_IN", 7.5, 2.0), ("J2_BANK", 7.5, 2.0), ("J2_BLEED", 2.5, 1.0)]:
        net(n, "BUS", w, cur)
    for n in ["GND_BUS", "B3V3", "B_ISO", "B_SDA", "B_SCL", "SH_P", "SH_N", "SH_PF", "SH_NF", "BUS_K1", "J2_G", "J2_BG",
              "J2_INH", "J2_INHD", "J2_SHDN", "ADC_BK1", "ADC_J2PRE", "ADC_J2BANK", "ADC_PACK"]:
        net(n, "BUS")
    for n, cur, w in [("A_IN", 30, 0), ("A_BANK", 30, 0), ("A_BLEED", 12, 0), ("GND_A", 30, 0)]:
        net(n, "A", w, cur)   # 선폭 0 = 존(copper pour)으로 연결
    for n in ["A3V3", "A_ISO", "A_SDA", "A_SCL", "A_G", "A_G1", "A_G2", "A_SHDN", "A_BG", "A_INH", "A_INHD",
              "ADC_APRE", "ADC_ABANK", "ADC_ABLEED"]:
        net(n, "A")
    for n in ["DCDC_RC_P", "DCDC_RC_N"]:
        net(n, "EXT")
    for n in ["A24_Z", "A24_LA"]:   # 24V_A 감지 LED 쪽 (2026-11-18)
        net(n, "A")

    # ------------------------------------------------------------ 입력 보호
    b.group("IN", "AUX 24 V 입력: 퓨즈 F1, TVS, 역전압 보호(이상적 다이오드 LTC4359)")
    b.add("J1", "Connector_Generic:Conn_01x02", "AUX_IN", mstb(2), {1: "AUX_RAW", 2: "GND"},
          Vmax=V24, Imax="6A", Harness="P10 보조 DC-DC 24 V", **MSTB)
    b.add("F1", "Device:Fuse", "10A", FP["ATO"], {1: "AUX_RAW", 2: "AUX_F"},
          Vrated="32V", Vmax=V24, Irated="10A", Imax="6A", MPN="Littelfuse 0287010 (ATO 32 V) + FKS 홀더", Rating="잠정")
    b.add("D1", "Device:D_TVS", "SMCJ33CA", FP["SMC"], {1: "AUX_F", 2: "GND"},
          Vrated="33V", Vmax=V24, MPN="SMCJ33CA (Vwm 33, Vc 53.3 V)", Rating="잠정")
    b.add("U1", "Power_Management:LTC4359-MS8", "LTC4359", FP["MSOP8"],
          {1: "U1_GATE", 2: "AUX_F", 4: "AUX_F", 5: "U1_SHDN", 6: "GND", 8: "+24V"},
          Vrated="100V", Vmax=V24T, MPN="LTC4359IMS8#PBF", Rating="잠정")
    b.R("100k", "AUX_F", "U1_SHDN")
    b.add("Q1", "Transistor_FET:BSC040N08NS5", "BSC040N08NS5", FP["TDSON"], {1: "AUX_F", 4: "U1_GATE", 5: "+24V"},
          Vrated="80V", Vmax=V24T, Irated="100A", Imax="10A", MPN="BSC040N08NS5", Rating="잠정")
    for _ in range(2):
        b.C("4.7u", "+24V", "GND", v="100V", vmax=V24T, fp=FP["C1210"])
    b.C("100n", "+24V", "GND", v="100V", vmax=V24T, fp=FP["C0603"])

    # ------------------------------------------------------------ 논리 전원
    b.group("LPWR", "논리 전원: +24V → +5V (LM5164, 100 V) → +3V3 (AMS1117)")
    b.add("U2", "Regulator_Switching:LM5164DDA", "LM5164", "Package_SO:HSOP-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.1mm_ThermalVias",
          {1: "GND", 2: "+24V", 3: "U2_EN", 4: "U2_RON", 5: "U2_FB", 6: None, 7: "U2_BST", 8: "U2_SW", 9: "GND"},
          Vrated="100V", Vmax=V24T, Irated="1A", Imax="0.25A", MPN="LM5164DDAR", Rating="잠정")
    b.R("100k", "+24V", "U2_EN")
    b.R("10k", "U2_EN", "GND")
    b.R("100k", "U2_RON", "GND", Note="RON: 스위칭 주파수, 데이터시트 식으로 재계산 (잠정)")
    b.C("2.2n", "U2_BST", "U2_SW", v="50V", vmax="5V")
    b.add("L1", "Device:L", "47u", "Inductor_SMD:L_Bourns_SRN6045TA", {1: "U2_SW", 2: "+5V"},
          Vrated="100V", Vmax=V24T, Irated="1.3A", Imax="0.3A", MPN="Bourns SRN6045TA-470M", Rating="잠정")
    b.R("31.6k", "+5V", "U2_FB")
    b.R("10k", "U2_FB", "GND")
    for _ in range(2):
        b.C("2.2u", "+24V", "GND", v="100V", vmax=V24T, fp=FP["C1210"])
    for _ in range(2):
        b.C("22u", "+5V", "GND", v="16V", vmax="5.5V", fp=FP["C0805"])
    b.add("U3", "Regulator_Linear:AMS1117-3.3", "AMS1117-3.3", "Package_TO_SOT_SMD:SOT-223-3_TabPin2",
          {1: "GND", 2: "+3V3", 3: "+5V"}, Vrated="15V", Vmax="5.5V", Irated="1A", Imax="0.1A",
          MPN="AMS1117-3.3", Rating="잠정")
    b.C("10u", "+3V3", "GND", v="16V", vmax="3.6V", fp=FP["C0805"])

    # ------------------------------------------------------------ 안전 릴레이 인터페이스
    b.group("SR", "안전 릴레이 SR 인터페이스 (SR 본체는 DIN, EL-06). 접점 출력 4개가 코일을 직접 먹인다")
    b.add("F2", "Device:Fuse", "5A", FP["MINI"], {1: "+24V", 2: "24V_SR"},
          Vrated="32V", Vmax=V24, Irated="5A", Imax="1.4A", MPN="Littelfuse 0297005 (MINI 32 V)", Rating="잠정")
    b.add("J2", "Connector_Generic:Conn_01x08", "J_SR", mstb(8),
          {1: "24V_SR", 2: "GND", 3: "24V_SR", 4: "SR_A", 5: "SR_B", 6: "SR_AD", 7: "SR_BD", 8: "SR_STAT"},
          Vmax=V24, Imax="1.4A", Harness="S4, S10, S11 (함 안 단자대)", **MSTB)
    b.note("J_SR: 1 SR A1 전원, 2 A2, 3 접점 공통 급전, 4 즉시 A, 5 즉시 B, 6 지연 A(0.25 s), 7 지연 B, 8 상태 출력")
    for rail in ["SR_A", "SR_B", "SR_AD", "SR_BD"]:
        b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: rail, 2: "GND"},
              Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정", Note="코일 소거 (빠른 개방)")

    # ------------------------------------------------------------ 코일 출력
    b.group("COIL", "접촉기·릴레이 코일 출력. K1, K2만 MCU 기능 스위치가 직렬 (더 끊을 수만 있음)")
    b.add("J3", "Connector_Generic:Conn_01x10", "J_COIL1", mstb(10),
          {1: "SR_AD", 2: "K1_N", 3: "SR_A", 4: "K2_N", 5: "SR_BD", 6: "GND", 7: "SR_B", 8: "GND", 9: "SR_B", 10: "GND"},
          Vmax=V24, Imax="1A", Harness="S4, S10 코일 (함 안)", **MSTB)
    b.note("J_COIL1: K1(지연 A, Q2), K2(즉시 A, Q3), KJ2(지연 B), KT(즉시 B), KH(즉시 B, 조건부)")
    b.add("J4", "Connector_Generic:Conn_01x08", "J_COIL2", mstb(8),
          {1: "SR_AD", 2: "GND", 3: "SR_BD", 4: "GND", 5: "SR_A", 6: "GND", 7: "SR_B", 8: "GND"},
          Vmax=V24, Imax="0.2A", Harness="KB1~KB4 코일 (함 안)", **MSTB)
    b.note("J_COIL2: KB1(지연 A), KB2(지연 B), KB3(즉시 A), KB4(즉시 B). 정지 범주 C (safety-circuit 6, 9절)")
    b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: "SR_AD", 2: "K1_N"},
          Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정")
    b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: "SR_A", 2: "K2_N"},
          Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정")
    for q, n, g in [("Q2", "K1_N", "K1_G"), ("Q3", "K2_N", "K2_G")]:
        b.add(q, "Transistor_FET:BSC082N10LSG", "BSC082N10LSG", FP["TDSON"], {1: "GND", 4: g, 5: n},
              Vrated="100V", Vmax=VSW, Irated="40A", Imax="4A", MPN="BSC082N10LSG", Rating="잠정")
        b.R("100k", g, "GND")

    # ------------------------------------------------------------ 브레이크
    b.group("BRK", "브레이크 공급: 양극 차단 (KB1 +극, KB2 -극 / KB3 +극, KB4 -극), 홀드업 없음, TVS 소거")
    b.add("F3", "Device:Fuse", "2A", FP["MINI"], {1: "+24V", 2: "BRKA_FEED"},
          Vrated="32V", Vmax=V24, Irated="2A", Imax="1.54A", MPN="Littelfuse 0297002 (FU-BA)", Rating="잠정")
    b.add("F4", "Device:Fuse", "5A", FP["MINI"], {1: "+24V", 2: "BRKW_FEED"},
          Vrated="32V", Vmax=V24, Irated="5A", Imax="2.52A", MPN="Littelfuse 0297005 (FU-WG, 추가)", Rating="잠정")
    b.add("J5", "Connector_Generic:Conn_01x08", "J_KB", mstb(8),
          {1: "BRKA_FEED", 2: "BRKA_P", 3: "BRKA_N", 4: "BRKA_SW", 5: "BRKW_FEED", 6: "WBRK_P", 7: "WBRK_N", 8: "BRKW_SW"},
          Vmax=V24, Imax="2.52A", Harness="KB1~KB4 접점 (함 안)", **MSTB)
    b.note("J_KB: 1-2 KB1 접점, 3-4 KB2, 5-6 KB3, 7-8 KB4 (강제 안내 릴레이 NO 접점)")
    for q, n, g, imax in [("Q4", "BRKA_SW", "BRKA_G", "1.54A"), ("Q5", "BRKW_SW", "BRKW_G", "2.52A")]:
        b.add(q, "Transistor_FET:BSC082N10LSG", "BSC082N10LSG", FP["TDSON"], {1: "GND", 4: g, 5: n},
              Vrated="100V", Vmax=VSW, Irated="40A", Imax=imax, MPN="BSC082N10LSG", Rating="잠정",
              Note="MCU 브레이크 해제 기능 스위치 (KB 접점과 직렬)")
        b.R("100k", g, "GND")
    b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: "BRKA_P", 2: "BRKA_N"},
          Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정", Note="팔 브레이크 트렁크 소거")
    b.add("J6", "Connector_Generic:Conn_01x05", "J_ARM", mstb(5),
          {1: "BRKA_P", 2: "BRKA_N", 3: "DRV_EN", 4: "TOOL_EN", 5: "GND"},
          Vmax=V24, Imax="1.54A", Harness="H-C6, H-A3, H-A5", **MSTB)
    b.note("J_ARM: 1 24V_BRK+, 2 24V_BRK-, 3 DRV_EN, 4 TOOL_EN, 5 공통. 팔 베이스 M12 A 8P로 간다")
    for k in range(1, 7):
        b.add(f"F{4 + k}", "Device:Fuse", "2A", FP["MINI"], {1: "WBRK_P", 2: f"WBRK{k}_P"},
              Vrated="32V", Vmax=V24, Irated="2A", Imax="0.42A", MPN=f"Littelfuse 0297002 (FU-BW{k})", Rating="잠정")
        b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: f"WBRK{k}_P", 2: "WBRK_N"},
              Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정", Note=f"휠 브레이크 {k} 소거")
    wb = {}
    for k in range(1, 7):
        wb[2 * k - 1] = f"WBRK{k}_P"
        wb[2 * k] = "WBRK_N"
    b.add("J7", "Connector_Generic:Conn_01x12", "J_WBRK", mstb(12), wb,
          Vmax=V24, Imax="0.42A", Harness="H-C4 (휠 브레이크 2C×0.5 ×6)", **MSTB)
    # 브레이크 전압 측정 분압 (1/11)
    for src, adc in [("BRKA_P", "ADC_BAP"), ("BRKA_N", "ADC_BAN"), ("WBRK_P", "ADC_BWP"), ("WBRK_N", "ADC_BWN")]:
        b.R("100k", src, adc)
        b.R("10k", adc, "GND")

    # ------------------------------------------------------------ 기능 스위치 구동
    b.group("GATE", "MCU 기능 스위치 게이트 구동 (3.3 V → 5 V 버퍼). MCU 리셋·무전원이면 풀다운으로 꺼짐")
    lines = [("K1_EN", "K1_G"), ("K2_EN", "K2_G"), ("BRKA_REL", "BRKA_G"), ("BRKW_REL", "BRKW_G"),
             ("DRV_EN_F", "DRVEN_G"), ("TOOL_EN_F", "TOOLEN_G")]
    for i, (inp, g) in enumerate(lines, start=4):
        u = f"U{i}"
        b.add(u, "74xGxx:74AHCT1G125", "74AHCT1G125", FP["SOT235"],
              {1: "GND", 2: inp, 3: "GND", 4: g, 5: "+5V"},
              Vrated="7V", Vmax="5.1V", MPN="SN74AHCT1G125DBVR", Rating="잠정")
        b.R("100k", inp, "GND")
        b.C("100n", "+5V", "GND", v="50V", vmax="5.5V")

    # ------------------------------------------------------------ DRV_EN, TOOL_EN, DRIVE_EN, DC-DC EN
    b.group("EN", "인에이블 출력: DRV_EN = 지연 B ∧ MCU, TOOL_EN = 즉시 B ∧ MCU, DRIVE_EN ×6 = 즉시 B, DC-DC EN = 지연 B ∧ MCU (포토커플러, Q17)")
    for (src, out, g, gs, qp, qn) in [("SR_BD", "DRV_EN", "DRVEN_G", "DRVEN_PG", "Q6", "Q7"),
                                      ("SR_B", "TOOL_EN", "TOOLEN_G", "TOOLEN_PG", "Q8", "Q9")]:
        b.add(qp, "Transistor_FET:SUD09P10-195", "SUD09P10-195", "Package_TO_SOT_SMD:TO-252-2",
              {1: gs, 2: out, 3: src}, Vrated="100V", Vmax=V24T, Irated="9A", Imax="0.2A",
              MPN="SUD09P10-195-E3", Rating="잠정")
        b.R("100k", src, gs)
        b.add("D?", "Diode:BZX84Cxx", "BZX84C15", FP["SOT23"], {1: gs, 3: src},
              Irated="0.02A", Imax="0.001A", MPN="BZX84C15", Rating="잠정",
              Note="P-FET VGS 클램프")
        b.R("47k", gs, f"{out}_PD")
        b.add(qn, "Transistor_FET:ZXMN10A07F", "ZXMN10A07F", FP["SOT23"], {1: g, 2: "GND", 3: f"{out}_PD"},
              Vrated="100V", Vmax=V24T, Irated="0.7A", Imax="0.001A", MPN="ZXMN10A07FTA", Rating="잠정")
        b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: out, 2: "GND"},
              Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정")
        b.R("10k", out, "GND")
    dr = {}
    for k in range(1, 7):
        b.R("4.7k", "SR_B", f"DRIVE_EN{k}", fp=FP["R1206"], Pmax="0.135W", Prated="0.25W")
        b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: f"DRIVE_EN{k}", 2: "GND"},
              Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정")
        dr[k] = f"DRIVE_EN{k}"
    dr[7] = "GND"
    b.add("J8", "Connector_Generic:Conn_01x07", "J_DRIVE_EN", mstb(7), dr,
          Vmax=V24, Imax="0.01A", Harness="S12 DRIVE_EN ×6 (함 안)", **MSTB)
    b.add("U10", "Isolator:PC817", "PC817", "Package_DIP:DIP-4_W7.62mm",
          {1: "DCDC_LED", 2: "DCDC_LK", 3: "DCDC_RC_N", 4: "DCDC_RC_P"},
          Vrated="35V", Vmax="15V", Irated="0.05A", Imax="0.005A", MPN="PC817X (절연 5 kV)", Rating="잠정",
          Note="팔 DC-DC 원격 on/off. 지연 B ∧ MCU(Q17): 어느 쪽이든 열리면 꺼짐 (정논리, 2026-11-18)")
    b.R("4.7k", "SR_BD", "DCDC_LED", fp=FP["R1206"], Pmax="0.135W", Prated="0.25W")
    b.add("J9", "Connector_Generic:Conn_01x02", "J_DCDC_EN", mstb(2), {1: "DCDC_RC_P", 2: "DCDC_RC_N"},
          Vmax="15V", Imax="0.01A", Harness="S11 팔 DC-DC EN", **MSTB)

    # ------------------------------------------------------------ 상태 입력
    b.group("STAT", "상태 입력 16점 → TCA9535 (I2C 0x20). 24 V 입력을 68k/10k로 나누고 BAT54S로 클램프")
    b.add("F11", "Device:Fuse", "1A", FP["MINI"], {1: "+24V", 2: "24V_FB"},
          Vrated="32V", Vmax=V24, Irated="1A", Imax="0.01A", MPN="Littelfuse 0297001", Rating="잠정")
    b.add("J10", "Connector_Generic:Conn_01x12", "J_AUXC", mstb(12),
          {1: "24V_FB", 2: "24V_FB", 3: "IN_K1", 4: "IN_KJ2", 5: "IN_KT", 6: "IN_KH", 7: "IN_KB1",
           8: "IN_KB2", 9: "IN_KB3", 10: "IN_KB4", 11: "IN_CHOP", 12: "GND"},
          Vmax=V24, Imax="0.01A", Harness="S9 보조 접점 읽기, 초퍼 고장", **MSTB)
    inputs = ["IN_K1", "IN_KJ2", "IN_KT", "IN_KH", "IN_KB1", "IN_KB2", "IN_KB3", "IN_KB4",
              "IN_CHOP", "SR_A", "SR_B", "SR_AD", "SR_BD", "DRV_EN", "TOOL_EN", "SR_STAT"]
    tc = [f"TC_{i:02d}" for i in range(16)]
    for k in range(4):
        top = {}
        bot = {}
        for j in range(4):
            i = 4 * k + j
            top[j + 1] = inputs[i]
            top[8 - j] = tc[i]
            bot[j + 1] = tc[i]
            bot[8 - j] = "GND"
        b.add("RN?", "Device:R_Pack04", "4x68k", FP["RPACK"], top)
        b.add("RN?", "Device:R_Pack04", "4x10k", FP["RPACK"], bot)
    for i in range(16):
        b.add("D?", "Diode:BAT54S", "BAT54S", FP["SOT23"], {1: "GND", 2: "+3V3", 3: tc[i]},
              Vrated="30V", Vmax="3.6V", Irated="0.2A", Imax="0.001A", MPN="BAT54S", Rating="잠정")
    pmap = {}
    ports = [4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17, 18, 19, 20]
    for i, pnum in enumerate(ports):
        pmap[pnum] = tc[i]
    pmap.update({1: "I2C_INT", 2: "GND", 3: "GND", 21: "GND", 12: "GND", 22: "SCL", 23: "SDA", 24: "+3V3"})
    b.add("U11", "Interface_Expansion:TCA9535DBR", "TCA9535", "Package_SO:SSOP-24_5.3x8.2mm_P0.65mm", pmap,
          Vrated="6V", Vmax="3.6V", MPN="TCA9535DBR", Rating="잠정")
    b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")

    # ------------------------------------------------------------ AUX ADC
    b.group("ADCA", "AUX ADC: 브레이크 양극 전압 (ADS1115 0x48)")
    b.add("U12", "Analog_ADC:ADS1115IDGS", "ADS1115", "Package_SO:TSSOP-10_3x3mm_P0.5mm",
          {1: "GND", 2: None, 3: "GND", 4: "ADC_BAP", 5: "ADC_BAN", 6: "ADC_BWP", 7: "ADC_BWN",
           8: "+3V3", 9: "SDA", 10: "SCL"},
          Vrated="7V", Vmax="3.6V", MPN="ADS1115IDGSR", Rating="잠정")
    b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")

    # ------------------------------------------------------------ MCU 보드 연결
    b.group("IF", "MCU 보드 연결 J_IF (2×10 IDC): 24 V 공급, I2C, 기능 스위치 7선, 24V_A 감지")
    b.add("F12", "Device:Fuse", "1A", FP["MINI"], {1: "+24V", 2: "24V_MCU"},
          Vrated="32V", Vmax=V24, Irated="1A", Imax="0.4A", MPN="Littelfuse 0297001", Rating="잠정")
    b.add("J11", "Connector_Generic:Conn_02x10_Odd_Even", "J_IF", "Connector_IDC:IDC-Header_2x10_P2.54mm_Vertical",
          {1: "24V_MCU", 2: "24V_MCU", 3: "GND", 4: "GND", 5: "SDA", 6: "SCL", 7: "GND", 8: "I2C_INT",
           9: "K1_EN", 10: "K2_EN", 11: "BRKA_REL", 12: "BRKW_REL", 13: "DRV_EN_F", 14: "TOOL_EN_F",
           15: "GND", 16: "DCDC_EN_F", 17: "A24_SNS", 18: None, 19: "GND", 20: "GND"},
          Vrated="250V", Vmax=V24, Irated="1A", Imax="0.2A", MPN="2×10 IDC 박스 헤더 2.54 mm",
          Harness="보드 사이 리본 (함 안, F11)", Rating="잠정")

    # ------------------------------------------------------------ BUS 절연 측정
    b.group("ISOB", "BUS 도메인 절연 측정: NXE1S0505 + ISO1540, INA228 (션트 전류·팩 전압), ADS1115 0x49")
    b.add("U13", "Converter_DCDC_Isolated:NXE1S0505MC", "NXE1S0505MC", "Converter_DCDC:Converter_DCDC_Murata_NXExSxxxxMC_SMD",
          {1: "GND", 3: "+5V", 7: "GND_BUS", 8: "B_ISO"}, Vrated="7V", Vmax="5.1V", Irated="0.2A", Imax="0.01A",
          MPN="Murata NXE1S0505MC (절연 3 kVDC)", Rating="잠정")
    b.C("1u", "+5V", "GND", v="16V", vmax="5.5V", fp=FP["C0805"])
    b.C("1u", "B_ISO", "GND_BUS", v="16V", vmax="6.5V", fp=FP["C0805"])
    b.add("U22", "Regulator_Linear:MCP1703Ax-330xxTT", "MCP1703A-3302", FP["SOT23"], {1: "GND_BUS", 2: "B3V3", 3: "B_ISO"},
          Vrated="16V", Vmax="6.5V", Irated="0.25A", Imax="0.01A", MPN="MCP1703AT-3302E/CB", Rating="잠정",
          Note="NXE1은 무조정이라 경부하에서 출력이 오른다. 3.3 V로 다시 조정")
    b.C("1u", "B3V3", "GND_BUS", v="16V", vmax="3.6V", fp=FP["C0805"])
    b.add("U14", "Isolator:ISO1540", "ISO1540", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
          {1: "+3V3", 2: "SDA", 3: "SCL", 4: "GND", 5: "GND_BUS", 6: "B_SCL", 7: "B_SDA", 8: "B3V3"},
          Vrated="6V", Vmax="3.6V", MPN="ISO1540DR (절연 2.5 kVrms)", Rating="잠정")
    b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")
    b.C("100n", "B3V3", "GND_BUS", v="16V", vmax="3.6V")
    b.R("4.7k", "B3V3", "B_SDA")
    b.R("4.7k", "B3V3", "B_SCL")
    b.add("J12", "Connector_Generic:Conn_01x04", "J_BSENSE", mstb(4),
          {1: "SH_P", 2: "SH_N", 3: "BUS_K1", 4: "GND_BUS"},
          Vmax=VBUS, Imax="0.01A", Harness="D7 션트 켈빈·K1 뒤 버스 (함 안, 션트 쪽 인라인 퓨즈)", **MSTB)
    b.R("10", "SH_P", "SH_PF")
    b.R("10", "SH_N", "SH_NF")
    b.C("100n", "SH_PF", "SH_NF", v="100V", vmax="0.1V")
    b.add("U15", "Sensor_Energy:INA228", "INA228", "Package_SO:TSSOP-10_3x3mm_P0.5mm",
          {1: "GND_BUS", 2: "GND_BUS", 3: None, 4: "B_SDA", 5: "B_SCL", 6: "B3V3", 7: "GND_BUS",
           8: "SH_N", 9: "SH_NF", 10: "SH_PF"},
          Vrated="85V", Vmax=VBUS, MPN="INA228AIDGSR (0x40)", Rating="잠정")
    b.C("100n", "B3V3", "GND_BUS", v="16V", vmax="3.6V")
    b.add("U16", "Analog_ADC:ADS1115IDGS", "ADS1115", "Package_SO:TSSOP-10_3x3mm_P0.5mm",
          {1: "B3V3", 2: None, 3: "GND_BUS", 4: "ADC_BK1", 5: "ADC_J2PRE", 6: "ADC_J2BANK", 7: "ADC_PACK",
           8: "B3V3", 9: "B_SDA", 10: "B_SCL"},
          Vrated="7V", Vmax="3.6V", MPN="ADS1115IDGSR (0x49)", Rating="잠정")
    b.C("100n", "B3V3", "GND_BUS", v="16V", vmax="3.6V")
    for src, adc in [("BUS_K1", "ADC_BK1"), ("J2_IN", "ADC_J2PRE"), ("J2_BANK", "ADC_J2BANK"), ("SH_N", "ADC_PACK")]:
        b.R("200k", src, adc)
        b.R("10k", adc, "GND_BUS")

    # ------------------------------------------------------------ J2 홀드업
    b.group("J2", "J2 버스 홀드업: KJ2 → 이상적 다이오드 (LTC4359) → 뱅크 6.6 mF (밖) → J2 드라이버. 블리드 0.2 s 지연")
    b.add("J13", "Connector_Generic:Conn_01x06", "J_J2", mstb(6),
          {1: "J2_IN", 2: "J2_BANK", 3: "J2_BANK", 4: "J2_BLEED", 5: "GND_BUS", 6: "GND_BUS"},
          Vmax=VBUS, Imax="5.3A", Harness="H-A10, H-C5 (J2 주 버스 직결 2×1.5 mm²), 뱅크·블리드 저항", **MSTB)
    b.note("J_J2: 1 KJ2 출력, 2 J2 드라이버로 (+BUS_J2), 3 뱅크 +, 4 블리드 저항 22 Ω 하단, 5-6 0V_BUS")
    b.add("U17", "Power_Management:LTC4359-MS8", "LTC4359", FP["MSOP8"],
          {1: "J2_G", 2: "J2_IN", 4: "J2_IN", 5: "J2_SHDN", 6: "GND_BUS", 8: "J2_BANK"},
          Vrated="100V", Vmax=VBUS, MPN="LTC4359IMS8#PBF", Rating="잠정")
    b.R("100k", "J2_IN", "J2_SHDN")
    b.add("Q10", "Transistor_FET:BSC035N10NS5", "BSC035N10NS5", FP["TDSON"], {1: "J2_IN", 4: "J2_G", 5: "J2_BANK"},
          Vrated="100V", Vmax=VBUS, Irated="100A", Imax="5.3A", MPN="BSC035N10NS5", Rating="잠정")
    b.add("Q11", "Transistor_FET:BSC035N10NS5", "BSC035N10NS5", FP["TDSON"], {1: "GND_BUS", 4: "J2_BG", 5: "J2_BLEED"},
          Vrated="100V", Vmax=VBUS, Irated="100A", Imax="2A", MPN="BSC035N10NS5", Rating="잠정",
          Note="블리드 스위치. 22 Ω 10 W (밖)")
    b.R("220k", "J2_BANK", "J2_BG")
    b.add("D?", "Diode:BZX84Cxx", "BZX84C12", FP["SOT23"], {1: "GND_BUS", 3: "J2_BG"},
          Irated="0.02A", Imax="0.0002A", MPN="BZX84C12", Rating="잠정")
    b.add("Q12", "Transistor_FET:ZXMN10A07F", "ZXMN10A07F", FP["SOT23"], {1: "J2_INH", 2: "GND_BUS", 3: "J2_BG"},
          Vrated="100V", Vmax="12V", Irated="0.7A", Imax="0.001A", MPN="ZXMN10A07FTA", Rating="잠정",
          Note="블리드 금지: 다이오드 앞 전압이 있으면 켜짐")
    b.R("33k", "J2_IN", "J2_INHD")
    b.add("D?", "Diode:BAS16W", "BAS16W", "Package_TO_SOT_SMD:SOT-323_SC-70", {1: "J2_INHD", 3: "J2_INH"},
          Vrated="75V", Vmax=VBUS, Irated="0.15A", Imax="0.001A", MPN="BAS16W", Rating="잠정")
    b.C("100n", "J2_INH", "GND_BUS", v="50V", vmax="12V")
    b.R("1.5M", "J2_INH", "GND_BUS", Note="지연 τ = 0.15 s → 블리드 0.21~0.37 s 뒤 켜짐 (Vth 1~3 V)")
    b.add("D?", "Diode:BZX84Cxx", "BZX84C12", FP["SOT23"], {1: "GND_BUS", 3: "J2_INH"},
          Irated="0.02A", Imax="0.001A", MPN="BZX84C12", Rating="잠정")
    b.C("1u", "J2_BANK", "GND_BUS", v="100V", vmax=VBUS, fp=FP["C1210"])

    # ------------------------------------------------------------ 24V_A 홀드업
    b.group("A", "24V_A 홀드업: 팔 DC-DC → 이상적 다이오드 (LTC4359 + FET 2병렬) → 뱅크 141 mF (밖) → 트렁크. M5 러그")
    for ref, n, h in [("J14", "A_IN", "팔 DC-DC 출력 +"), ("J15", "A_BANK", "뱅크 + (47 mF ×3)"),
                      ("J16", "A_BANK", "24V_A 트렁크 퓨즈 30 A로 (H-A1, H-C5, 6 mm²)"), ("J17", "A_BLEED", "블리드 2.2 Ω 50 W 하단"),
                      ("J18", "GND_A", "팔 DC-DC 출력 -"), ("J19", "GND_A", "뱅크 -, 트렁크 0V_A")]:
        b.add(ref, "Connector_Generic:Conn_01x01", n, FP["LUG"], {1: n},
              Vrated="100V", Vmax=VA, Irated="50A", Imax="21A", MPN="M5 링 단자 볼트 체결 (PCB 도금 패드)",
              Harness=h, Rating="잠정", in_bom=False)
    b.add("D?", "Device:D_TVS", "SMCJ36CA", FP["SMC"], {1: "A_IN", 2: "GND_A"},
          Vrated="36V", Vmax=VA, MPN="SMCJ36CA (Vc 58.1 V)", Rating="잠정")
    b.add("U18", "Power_Management:LTC4359-MS8", "LTC4359", FP["MSOP8"],
          {1: "A_G", 2: "A_IN", 4: "A_IN", 5: "A_SHDN", 6: "GND_A", 8: "A_BANK"},
          Vrated="100V", Vmax=VAT, MPN="LTC4359IMS8#PBF", Rating="잠정")
    b.R("100k", "A_IN", "A_SHDN")
    b.R("10", "A_G", "A_G1")
    b.R("10", "A_G", "A_G2")
    for q, g in [("Q13", "A_G1"), ("Q14", "A_G2")]:
        b.add(q, "Transistor_FET:BSC040N08NS5", "BSC040N08NS5", FP["TDSON"], {1: "A_IN", 4: g, 5: "A_BANK"},
              Vrated="80V", Vmax=VAT, Irated="100A", Imax="10.5A", MPN="BSC040N08NS5", Rating="잠정",
              Note="2병렬, 21 A (SD-500L-24 정격, 2026-11-13)")
    b.add("Q15", "Transistor_FET:BSC040N08NS5", "BSC040N08NS5", FP["TDSON"], {1: "GND_A", 4: "A_BG", 5: "A_BLEED"},
          Vrated="80V", Vmax=VAT, Irated="100A", Imax="10.7A", MPN="BSC040N08NS5", Rating="잠정",
          Note="블리드 스위치. 2.2 Ω 50 W (밖), 23.5 V에서 10.7 A")
    b.R("100k", "A_BANK", "A_BG")
    b.add("D?", "Diode:BZX84Cxx", "BZX84C12", FP["SOT23"], {1: "GND_A", 3: "A_BG"},
          Irated="0.02A", Imax="0.0003A", MPN="BZX84C12", Rating="잠정")
    b.add("Q16", "Transistor_FET:ZXMN10A07F", "ZXMN10A07F", FP["SOT23"], {1: "A_INH", 2: "GND_A", 3: "A_BG"},
          Vrated="100V", Vmax="12V", Irated="0.7A", Imax="0.001A", MPN="ZXMN10A07FTA", Rating="잠정")
    b.R("10k", "A_IN", "A_INHD")
    b.add("D?", "Diode:BAS16W", "BAS16W", "Package_TO_SOT_SMD:SOT-323_SC-70", {1: "A_INHD", 3: "A_INH"},
          Vrated="75V", Vmax=VAT, Irated="0.15A", Imax="0.002A", MPN="BAS16W", Rating="잠정")
    b.C("100n", "A_INH", "GND_A", v="50V", vmax="12V")
    b.R("1.5M", "A_INH", "GND_A", Note="지연 τ = 0.15 s")
    b.add("D?", "Diode:BZX84Cxx", "BZX84C12", FP["SOT23"], {1: "GND_A", 3: "A_INH"},
          Irated="0.02A", Imax="0.0015A", MPN="BZX84C12", Rating="잠정")
    b.C("1u", "A_BANK", "GND_A", v="100V", vmax=VAT, fp=FP["C1210"])

    b.group("ISOA", "A 도메인 절연 측정: NXE1S0505 + ISO1540, ADS1115 0x4A (다이오드 앞, 뱅크, 블리드 노드)")
    b.add("U19", "Converter_DCDC_Isolated:NXE1S0505MC", "NXE1S0505MC", "Converter_DCDC:Converter_DCDC_Murata_NXExSxxxxMC_SMD",
          {1: "GND", 3: "+5V", 7: "GND_A", 8: "A_ISO"}, Vrated="7V", Vmax="5.1V", Irated="0.2A", Imax="0.01A",
          MPN="Murata NXE1S0505MC", Rating="잠정")
    b.C("1u", "+5V", "GND", v="16V", vmax="5.5V", fp=FP["C0805"])
    b.C("1u", "A_ISO", "GND_A", v="16V", vmax="6.5V", fp=FP["C0805"])
    b.add("U23", "Regulator_Linear:MCP1703Ax-330xxTT", "MCP1703A-3302", FP["SOT23"], {1: "GND_A", 2: "A3V3", 3: "A_ISO"},
          Vrated="16V", Vmax="6.5V", Irated="0.25A", Imax="0.01A", MPN="MCP1703AT-3302E/CB", Rating="잠정")
    b.C("1u", "A3V3", "GND_A", v="16V", vmax="3.6V", fp=FP["C0805"])
    b.add("U20", "Isolator:ISO1540", "ISO1540", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
          {1: "+3V3", 2: "SDA", 3: "SCL", 4: "GND", 5: "GND_A", 6: "A_SCL", 7: "A_SDA", 8: "A3V3"},
          Vrated="6V", Vmax="3.6V", MPN="ISO1540DR", Rating="잠정")
    b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")
    b.C("100n", "A3V3", "GND_A", v="16V", vmax="3.6V")
    b.R("4.7k", "A3V3", "A_SDA")
    b.R("4.7k", "A3V3", "A_SCL")
    b.add("U21", "Analog_ADC:ADS1115IDGS", "ADS1115", "Package_SO:TSSOP-10_3x3mm_P0.5mm",
          {1: "A_SDA", 2: None, 3: "GND_A", 4: "ADC_APRE", 5: "ADC_ABANK", 6: "ADC_ABLEED", 7: "GND_A",
           8: "A3V3", 9: "A_SDA", 10: "A_SCL"},
          Vrated="7V", Vmax="3.6V", MPN="ADS1115IDGSR (0x4A)", Rating="잠정")
    b.C("100n", "A3V3", "GND_A", v="16V", vmax="3.6V")
    for src, adc in [("A_IN", "ADC_APRE"), ("A_BANK", "ADC_ABANK"), ("A_BLEED", "ADC_ABLEED")]:
        b.R("100k", src, adc)
        b.R("10k", adc, "GND_A")

    # ------------------------------------------------------------ 시험점, 고정 구멍
    b.group("TP", "시험점 (레일, 안전 출력, 브레이크, 홀드업) 과 고정 구멍")
    for n in ["+24V", "+5V", "+3V3", "GND", "24V_SR", "SR_A", "SR_B", "SR_AD", "SR_BD", "BRKA_P", "BRKA_N",
              "WBRK_P", "WBRK_N", "DRV_EN", "TOOL_EN", "J2_BANK", "GND_BUS", "B3V3", "A_BANK", "GND_A", "A3V3",
              "A_BG", "J2_BG"]:
        b.add("TP?", "Connector:TestPoint", n, FP["TP"], {1: n}, in_bom=False)
    for _ in range(4):
        b.add("H?", "Mechanical:MountingHole", "M3", FP["HOLE"], {}, in_bom=False)

    # ------------------------------------------------------------ 24V_A 붕괴 감지, DC-DC 원격 끄기 (2026-11-18)
    # 참조 번호를 기존 부품 뒤에 붙이려고 맨 끝에 둔다 (배치 좌표·PART_GROUP이 참조 번호를 쓴다).
    b.group("DCEN", "팔 DC-DC 원격 on/off의 MCU 직렬 스위치 Q17: U10 LED 귀로를 끊는다. LED 전류는 지연 B에서만 "
                    "오므로 MCU는 끌 수만 있다 (AND, 끔 우선). MCU 리셋·리본 빠짐 = 풀다운 = 꺼짐")
    b.add("U24", "74xGxx:74AHCT1G125", "74AHCT1G125", FP["SOT235"],
          {1: "GND", 2: "DCDC_EN_F", 3: "GND", 4: "DCDCEN_G", 5: "+5V"},
          Vrated="7V", Vmax="5.1V", MPN="SN74AHCT1G125DBVR", Rating="잠정")
    b.R("100k", "DCDC_EN_F", "GND")
    b.C("100n", "+5V", "GND", v="50V", vmax="5.5V")
    b.add("Q17", "Transistor_FET:ZXMN10A07F", "ZXMN10A07F", FP["SOT23"], {1: "DCDCEN_G", 2: "GND", 3: "DCDC_LK"},
          Vrated="100V", Vmax=V24T, Irated="0.7A", Imax="0.012A", MPN="ZXMN10A07FTA", Rating="잠정",
          Note="U10 LED 귀로 스위치. 53.3 V 과도에서 LED 전류 11 mA")
    b.R("100k", "DCDCEN_G", "GND")

    b.group("ASNS", "24V_A 감지 (다이오드 앞 A_IN, 잠정 문턱 약 18 V): 2.2k + BZX84C16 + PC817 U25. 있으면 A24_SNS 낮음, "
                    "없거나 리본 빠짐이면 MCB 풀업으로 높음 (MCU PB4)")
    b.R("2.2k", "A_IN", "A24_Z", fp=FP["R1206"], Pmax="0.045W", Prated="0.25W",
        Note="27 V에서 4.5 mA. 58.1 V 과도는 펄스")
    b.add("D?", "Diode:BZX84Cxx", "BZX84C16", FP["SOT23"], {1: "A24_LA", 3: "A24_Z"},
          Irated="0.02A", Imax="0.0045A", MPN="BZX84C16", Rating="잠정",
          Note="감지 문턱: 16 V + LED 1.05 V + 2.2k × 0.52 mA = 약 18.2 V (제너 ±5 %로 17.4~19.0 V)")
    b.R("4.7k", "A24_LA", "GND_A", Note="LED 병렬: 문턱 아래 누설로 켜지지 않게")
    b.add("U25", "Isolator:PC817", "PC817", "Package_DIP:DIP-4_W7.62mm",
          {1: "A24_LA", 2: "GND_A", 3: "GND", 4: "A24_SNS"},
          Vrated="35V", Vmax="3.6V", Irated="0.05A", Imax="0.0045A", MPN="PC817X (절연 5 kV)", Rating="잠정",
          Note="24V_A 감지. A ↔ AUX 절연. 24 V에서 LED 약 2.9 mA, 출력 MCB 10k 풀업")
    mark_variants(b)
    return b


def phase2_only(p) -> bool:
    """팔 전용 회로 (1차 DNP). U10 LED 직렬 저항은 DCDC_LED 넷으로 찾는다."""
    return p.group in PHASE2_GROUPS or p.ref in PHASE2_REFS or (p.group == "EN" and "DCDC_LED" in p.nets.values())


def mark_variants(b: Board) -> None:
    for p in b.parts:
        if phase2_only(p):
            p.fields["Variant"] = VARIANT
            p.dnp = BOARD_PHASE == 1
