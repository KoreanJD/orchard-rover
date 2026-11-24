"""F7(b) MCU·CAN 캐리어 보드 (MCB). F3 결정: STM32G474RET6 칩 실장 (docs/mcu-board.md).

- FDCAN1 팔 CAN (절연 ADM3053), FDCAN2 차체 CAN (절연 ADM3053), FDCAN3 SBC 링크 (MCP2562, 비절연)
- 비상정지 2채널 사슬이 보드를 지나간다: SR S11 → 차체 버튼 좌 → 우 → 충전구 덮개 S-CH → 수신기 RX → 워치독 KW
  → SR S12 (채널 2 동일). MCU는 각 마디를 분압 입력으로 읽기만 한다. 사슬을 닫을 수단은 MCU에 없다.
- 충전 인터록 (E6, SF-06, docs/charging-insulation.md): J_CHG로 덮개 스위치 두 채널 마디와 보조 NC 접점 CHG_DET를 받는다.
  CHG_DET는 열림·단선 = 충전 중 (PB7). 마디 읽기 T1_CH PB2, T2_CH PB9.
- 워치독 KW: 동적 펄스(1 kHz PWM, AC 결합 차지 펌프)와 창 워치독 TPS3430(소프트웨어 토글)이 둘 다 살아야 KW 코일이 켜진다.
  KW 본체는 강제 안내 릴레이(DIN, KB와 같은 품)이고 미러 NC가 SR 피드백 루프에 들어간다.
- IMU ISM330DHCX (SPI), 전원 24 V → 5 V (LM5164) → 3.3 V (AMS1117).
- PSB와 J_IF(2×10 IDC)로 연결: I2C, 기능 스위치 7선 (DC-DC 원격 끄기 PC15 포함), 24V_A 감지 (PB4), 24 V.

핀 배정은 STM32G474 데이터시트 AF 표로 확인 전이라 잠정 (특히 FDCAN3 PA8/PA15, I2C3 PC8/PC9).
"""

from schgen import Board
from boards.power_safety import FP, V24, V24T

MC = dict(Vrated="160V", Irated="8A", MPN="Phoenix MC 1,5/x-G-3,81 + MC 1,5/x-ST-3,81", Rating="잠정")


def mc(n: int) -> str:
    return f"Connector_Phoenix_MC:PhoenixContact_MC_1,5_{n}-G-3.81_1x{n:02d}_P3.81mm_Horizontal"


def build() -> Board:
    b = Board("mcu_can", "F7(b) MCU·CAN 캐리어 보드 MCB (STM32G474, FDCAN ×3)")
    net = b.net
    for n in ["GND_C1", "C1_H", "C1_L", "C1_TM", "C1_ISO5"]:
        net(n, "C1")
    for n in ["GND_C2", "C2_H", "C2_L", "C2_TM", "C2_ISO5"]:
        net(n, "C2")
    for n, w, cur in [("24V_IN", 0.8, 1), ("24V_P", 0.8, 1), ("24V_EXT", 0.8, 2), ("LAMP_N", 0.8, 2), ("BUZ_N", 0.8, 2)]:
        net(n, "AUX", w, cur)

    # ------------------------------------------------------------ 연결, 전원
    b.group("IF", "PSB 연결 J_IF (2×10 IDC, PSB와 같은 핀 배치)")
    b.add("J1", "Connector_Generic:Conn_02x10_Odd_Even", "J_IF", "Connector_IDC:IDC-Header_2x10_P2.54mm_Vertical",
          {1: "24V_IN", 2: "24V_IN", 3: "GND", 4: "GND", 5: "SDA", 6: "SCL", 7: "GND", 8: "I2C_INT",
           9: "K1_EN", 10: "K2_EN", 11: "BRKA_REL", 12: "BRKW_REL", 13: "DRV_EN_F", 14: "TOOL_EN_F",
           15: "GND", 16: "DCDC_EN_F", 17: "A24_SNS", 18: None, 19: "GND", 20: "GND"},
          Vrated="250V", Vmax=V24, Irated="1A", Imax="0.2A", MPN="2×10 IDC 박스 헤더", Harness="보드 사이 리본", Rating="잠정")
    for src, dst in [("K1_EN_M", "K1_EN"), ("K2_EN_M", "K2_EN"), ("BRKA_REL_M", "BRKA_REL"),
                     ("BRKW_REL_M", "BRKW_REL"), ("DRV_EN_F_M", "DRV_EN_F"), ("TOOL_EN_F_M", "TOOL_EN_F")]:
        b.R("100", src, dst)
    b.R("4.7k", "+3V3", "SDA")
    b.R("4.7k", "+3V3", "SCL")
    b.R("10k", "+3V3", "I2C_INT")
    b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: "24V_IN", 2: "GND"},
          Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정")
    b.add("D?", "Diode:SS34", "SS310", FP["SMA"], {1: "24V_P", 2: "24V_IN"},
          Vrated="100V", Vmax=V24T, Irated="3A", Imax="0.5A", MPN="SS310 (역류 방지)", Rating="잠정")

    b.group("PWR", "전원: 24 V → +5V (LM5164) → +3V3 (AMS1117), +3V3A (VDDA 필터)")
    b.add("U1", "Regulator_Switching:LM5164DDA", "LM5164", "Package_SO:HSOP-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.1mm_ThermalVias",
          {1: "GND", 2: "24V_P", 3: "U1_EN", 4: "U1_RON", 5: "U1_FB", 6: None, 7: "U1_BST", 8: "U1_SW", 9: "GND"},
          Vrated="100V", Vmax=V24T, Irated="1A", Imax="0.55A", MPN="LM5164DDAR", Rating="잠정")
    b.R("100k", "24V_P", "U1_EN")
    b.R("10k", "U1_EN", "GND")
    b.R("100k", "U1_RON", "GND", Note="RON 잠정")
    b.C("2.2n", "U1_BST", "U1_SW", v="50V", vmax="5V")
    b.add("L1", "Device:L", "47u", "Inductor_SMD:L_Bourns_SRN6045TA", {1: "U1_SW", 2: "+5V"},
          Vrated="100V", Vmax=V24T, Irated="1.3A", Imax="0.55A", MPN="Bourns SRN6045TA-470M", Rating="잠정")
    b.R("31.6k", "+5V", "U1_FB")
    b.R("10k", "U1_FB", "GND")
    for _ in range(2):
        b.C("2.2u", "24V_P", "GND", v="100V", vmax=V24T, fp=FP["C1210"])
    for _ in range(2):
        b.C("22u", "+5V", "GND", v="16V", vmax="5.5V", fp=FP["C0805"])
    b.add("U2", "Regulator_Linear:AMS1117-3.3", "AMS1117-3.3", "Package_TO_SOT_SMD:SOT-223-3_TabPin2",
          {1: "GND", 2: "+3V3", 3: "+5V"}, Vrated="15V", Vmax="5.5V", Irated="1A", Imax="0.2A",
          MPN="AMS1117-3.3", Rating="잠정")
    b.C("10u", "+5V", "GND", v="16V", vmax="5.5V", fp=FP["C0805"])
    b.C("10u", "+3V3", "GND", v="16V", vmax="3.6V", fp=FP["C0805"])
    b.add("FB1", "Device:FerriteBead", "600R@100MHz", "Inductor_SMD:L_0603_1608Metric", {1: "+3V3", 2: "+3V3A"},
          Irated="0.5A", Imax="0.02A", MPN="BLM18PG601SN1", Rating="잠정")
    b.R("100k", "24V_P", "V24_MON")
    b.R("10k", "V24_MON", "GND")
    b.R("10k", "+5V", "V5_MON")
    b.R("10k", "V5_MON", "GND")

    # ------------------------------------------------------------ MCU
    b.group("MCU", "MCU STM32G474RET6 (LQFP-64), HSE 8 MHz, SWD")
    pins = {
        1: "+3V3", 2: "LED_RUN", 3: "LED_FLT", 4: "DCDC_EN_F_M", 5: "XIN", 6: "XOUT", 7: "NRST",
        8: "T1_L", 9: "T1_R", 10: "T1_RX", 11: "T1_KW", 12: "T2_L", 13: "T2_R", 14: "T2_RX",
        15: "GND", 16: "+3V3", 17: "T2_KW", 18: "IMU_CS", 19: "IMU_SCK", 20: "IMU_MISO", 21: "IMU_MOSI",
        22: "IMU_INT1", 23: "IMU_INT2", 24: "V24_MON", 25: "V5_MON", 26: "T1_CH", 27: "GND", 28: "+3V3A",
        29: "+3V3A", 30: "LAMP_ON", 31: "GND", 32: "+3V3", 33: "BUZ_ON", 34: "CAN2_RX", 35: "CAN2_TX",
        36: "KW_MON", 37: "I2C_INT", 38: "KW_PUMP", 39: "WDI", 40: "SCL", 41: "SDA", 42: "CAN3_RX",
        43: "UART_TX", 44: "UART_RX", 45: "CAN1_RX", 46: "CAN1_TX", 47: "GND", 48: "+3V3", 49: "SWDIO",
        50: "SWCLK", 51: "CAN3_TX", 52: "K1_EN_M", 53: "K2_EN_M", 54: "BRKA_REL_M", 55: "BRKW_REL_M",
        56: "SWO", 57: "A24_SNS_M", 58: "DRV_EN_F_M", 59: "TOOL_EN_F_M", 60: "CHG_DET_M", 61: "BOOT0", 62: "T2_CH",
        63: "GND", 64: "+3V3",
    }
    b.add("U3", "MCU_ST_STM32G4:STM32G474RETx", "STM32G474RET6", "Package_QFP:LQFP-64_10x10mm_P0.5mm", pins,
          MPN="STM32G474RET6 (FDCAN ×3, 512 KB)", Rating="잠정",
          Vnote="25% 규칙 예외: 조정 레일 3.3 V ±2 % (최대 3.37 V), 동작 상한 3.6 V, 절대 최대 4.0 V",
          Note="AF: FDCAN1 PA11/PA12, FDCAN2 PB12/PB13, FDCAN3 PA8/PA15, I2C3 PC8/PC9, SPI1 PA4~7 (CubeMX 확인 필요)")
    for _ in range(4):
        b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")
    b.C("4.7u", "+3V3", "GND", v="16V", vmax="3.6V", fp=FP["C0805"])
    b.C("1u", "+3V3A", "GND", v="16V", vmax="3.6V")
    b.C("100n", "+3V3A", "GND", v="16V", vmax="3.6V")
    b.C("100n", "NRST", "GND", v="16V", vmax="3.6V")
    b.R("10k", "BOOT0", "GND")
    b.add("Y1", "Device:Crystal_GND24", "8MHz", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
          {1: "XIN", 2: "GND", 3: "XOUT", 4: "GND"}, MPN="ABM8-8.000MHZ-B2-T (CL 10 pF)", Rating="잠정")
    b.C("12p", "XIN", "GND", v="50V", vmax="3.6V")
    b.C("12p", "XOUT", "GND", v="50V", vmax="3.6V")
    b.add("J2", "Connector_Generic:Conn_02x05_Odd_Even", "SWD", "Connector_PinHeader_1.27mm:PinHeader_2x05_P1.27mm_Vertical",
          {1: "+3V3", 2: "SWDIO", 3: "GND", 4: "SWCLK", 5: "GND", 6: "SWO", 7: None, 8: None, 9: "GND", 10: "NRST"},
          Vrated="50V", Vmax="3.6V", Irated="1A", Imax="0.1A", MPN="Cortex Debug 10P 1.27 mm", Rating="잠정")
    b.add("J3", "Connector_Generic:Conn_01x03", "UART", "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
          {1: "GND", 2: "UART_TX", 3: "UART_RX"}, Vrated="50V", Vmax="3.6V", Irated="1A", Imax="0.01A",
          MPN="핀 헤더 1×3", Rating="잠정")
    for led, n in [("LED_RUN", "D?"), ("LED_FLT", "D?")]:
        b.R("1k", led, f"{led}_K")
        b.add(n, "Device:LED", "LED", "LED_SMD:LED_0603_1608Metric", {1: "GND", 2: f"{led}_K"},
              Vrated="5V", Vmax="3.3V", Irated="0.02A", Imax="0.002A", MPN="0603 LED", Rating="잠정")

    # ------------------------------------------------------------ CAN
    def iso_can(k: int, name: str, harness: str, ref_u: str, ref_j: str):
        g, h, l, tm, iso = f"GND_C{k}", f"C{k}_H", f"C{k}_L", f"C{k}_TM", f"C{k}_ISO5"
        b.add(ref_u, "Interface_CAN_LIN:ADM3053", "ADM3053", "Package_SO:SOIC-20W_7.5x12.8mm_P1.27mm",
              {1: "GND", 3: "GND", 4: f"CAN{k}_RX", 5: f"CAN{k}_TX", 6: "+3V3", 7: "GND", 8: "+5V", 9: "GND",
               10: "GND", 11: g, 12: iso, 13: g, 14: None, 15: l, 16: g, 17: h, 18: g, 19: iso, 20: g},
              MPN="ADM3053BRWZ (절연 2.5 kVrms, isoPower)", Rating="잠정",
              Vnote="25% 규칙 예외: VCC 4.5~5.5 V 동작, 공급 5.1 V 최대, 절대 최대 6 V",
              Note=f"{name}. CANH/CANL 버스 쪽 정격은 데이터시트 확인")
        b.C("10u", "+5V", "GND", v="16V", vmax="5.5V", fp=FP["C0805"])
        b.C("100n", "+5V", "GND", v="16V", vmax="5.5V")
        b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")
        b.C("10u", iso, g, v="16V", vmax="5.5V", fp=FP["C0805"])
        b.C("100n", iso, g, v="16V", vmax="5.5V")
        b.R("62", h, tm, fp=FP["R1206"])
        b.R("62", tm, l, fp=FP["R1206"])
        b.C("4.7n", tm, g, v="50V", vmax="5V")
        b.add("D?", "Power_Protection:NUP2105L", "NUP2105L", FP["SOT23"], {1: h, 2: l, 3: g},
              Vrated="24V", Vmax="5V", MPN="NUP2105LT1G", Rating="잠정")
        b.add(ref_j, "Connector_Generic:Conn_01x03", f"J_CAN{k}", mc(3), {1: h, 2: l, 3: g},
              Vmax="5V", Imax="0.1A", Harness=harness, **MC)

    b.group("CAN1", "CAN1 팔 버스 1 Mbit/s, 절연 (ADM3053). MCU 쪽 종단 분할 120 Ω")
    iso_can(1, "팔 CAN (J1~J6, 툴 노드)", "H-A2 팔 CAN (STP, 베이스 M12 A 5P), D1", "U4", "J4")
    b.group("CAN2", "CAN2 차체 버스 1 Mbit/s, 절연 (ADM3053). VESC ×6은 0V_BUS 기준")
    iso_can(2, "차체 CAN (VESC ×6)", "D2 차체 CAN (STP 0.25 mm²)", "U5", "J5")
    b.group("CAN3", "CAN3 SBC 링크 (MCP2562, 비절연, 함 안 두 노드)")
    b.add("U6", "Interface_CAN_LIN:MCP2562-E-SN", "MCP2562", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
          {1: "CAN3_TX", 2: "GND", 3: "+5V", 4: "CAN3_RX", 5: "+3V3", 6: "C3_L", 7: "C3_H", 8: "GND"},
          Vrated="7V", Vmax="5.1V", MPN="MCP2562T-E/SN", Rating="잠정")
    b.C("100n", "+5V", "GND", v="16V", vmax="5.5V")
    b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")
    b.R("62", "C3_H", "C3_TM", fp=FP["R1206"])
    b.R("62", "C3_TM", "C3_L", fp=FP["R1206"])
    b.C("4.7n", "C3_TM", "GND", v="50V", vmax="5V")
    b.add("D?", "Power_Protection:NUP2105L", "NUP2105L", FP["SOT23"], {1: "C3_H", 2: "C3_L", 3: "GND"},
          Vrated="24V", Vmax="5V", MPN="NUP2105LT1G", Rating="잠정")
    b.add("J6", "Connector_Generic:Conn_01x03", "J_CAN3", mc(3), {1: "C3_H", 2: "C3_L", 3: "GND"},
          Vmax="5V", Imax="0.1A", Harness="D3 SBC↔MCU (함 안)", **MC)

    # ------------------------------------------------------------ IMU
    b.group("IMU", "IMU ISM330DHCX (SPI1). 보드 중앙, 고정 구멍과 떨어진 곳")
    b.add("U7", "Sensor_Motion:ISM330DHCX", "ISM330DHCX", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y",
          {1: "IMU_MISO", 2: "IMU_AUXPD", 3: "IMU_AUXPD", 4: "IMU_INT1", 5: "+3V3", 6: "GND", 8: "+3V3", 9: "IMU_INT2",
           10: None, 11: None, 12: "IMU_CS", 13: "IMU_SCK", 14: "IMU_MOSI"},
          Vrated="4.8V", Vmax="3.6V", MPN="ISM330DHCXTR", Rating="잠정")
    b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")
    b.C("1u", "+3V3", "GND", v="16V", vmax="3.6V")
    b.R("10k", "IMU_AUXPD", "GND", Note="보조 SPI SDx/SCx 미사용, GND로")

    # ------------------------------------------------------------ 비상정지 사슬
    b.group("ESTOP", "비상정지 2채널 사슬 (24 V, SR 시험 펄스). 보드는 배선만 하고 MCU는 마디를 읽기만 한다")
    b.add("J7", "Connector_Generic:Conn_01x04", "J_SR_IN", mc(4), {1: "E1_SRC", 2: "E1_KW", 3: "E2_SRC", 4: "E2_KW"},
          Vmax=V24, Imax="0.1A", Harness="S1 → SR S11/S12/S21/S22 (함 안)", **MC)
    b.add("J8", "Connector_Generic:Conn_01x04", "J_ESTOP_L", mc(4), {1: "E1_SRC", 2: "E1_L", 3: "E2_SRC", 4: "E2_L"},
          Vmax=V24, Imax="0.1A", Harness="H-C9 차체 비상정지 버튼 좌 (4C×0.5, M12 A 5P)", **MC)
    b.add("J9", "Connector_Generic:Conn_01x04", "J_ESTOP_R", mc(4), {1: "E1_L", 2: "E1_R", 3: "E2_L", 4: "E2_R"},
          Vmax=V24, Imax="0.1A", Harness="H-C9 차체 비상정지 버튼 우 (4C×0.5, M12 A 5P)", **MC)
    b.add("J10", "Connector_Generic:Conn_01x06", "J_RX", mc(6),
          {1: "E1_CH", 2: "E1_RX", 3: "E2_CH", 4: "E2_RX", 5: "24V_EXT", 6: "GND"},
          Vmax=V24, Imax="0.3A", Harness="S2 무선 수신기 안전 출력 2채널 + 전원 (함 안)", **MC)
    b.add("J13", "Connector_Generic:Conn_01x06", "J_CHG", mc(6),
          {1: "E1_R", 2: "E1_CH", 3: "E2_R", 4: "E2_CH", 5: "CHG_DET", 6: "GND"},
          Vmax=V24, Imax="0.1A",
          Harness="H-C13 충전구 덮개 스위치 S-CH (2NC 사슬 2채널 + 보조 NC, 6C×0.5, M12 A 8P)", **MC)
    b.add("J11", "Connector_Generic:Conn_01x06", "J_KW", mc(6),
          {1: "24V_P", 2: "KW_COIL_N", 3: "E1_RX", 4: "E1_KW", 5: "E2_RX", 6: "E2_KW"},
          Vmax=V24, Imax="0.1A", Harness="S3 워치독 릴레이 KW (코일, 접점 2채널)", **MC)
    for n in ["E1_SRC", "E1_L", "E1_R", "E1_CH", "E2_SRC", "E2_L", "E2_R", "E2_CH", "CHG_DET"]:
        b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: n, 2: "GND"},
              Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정", Note="함 밖 케이블 서지")
    taps = [("E1_L", "T1_L"), ("E1_R", "T1_R"), ("E1_RX", "T1_RX"), ("E1_KW", "T1_KW"),
            ("E2_L", "T2_L"), ("E2_R", "T2_R"), ("E2_RX", "T2_RX"), ("E2_KW", "T2_KW")]
    for k in range(2):
        top, bot = {}, {}
        for j in range(4):
            src, t = taps[4 * k + j]
            top[j + 1] = src
            top[8 - j] = t
            bot[j + 1] = t
            bot[8 - j] = "GND"
        b.add("RN?", "Device:R_Pack04", "4x100k", FP["RPACK"], top)
        b.add("RN?", "Device:R_Pack04", "4x15k", FP["RPACK"], bot)
    for src, t in taps:
        b.add("D?", "Diode:BAT54S", "BAT54S", FP["SOT23"], {1: "GND", 2: "+3V3", 3: t},
              Vrated="30V", Vmax="3.6V", Irated="0.2A", Imax="0.0005A", MPN="BAT54S", Rating="잠정")
    # 충전구 덮개 마디 (S-CH 뒤, 수신기 앞): 같은 100k/15k 분압 + BAT54S. 저항 팩이 4개 단위라 낱개 저항
    for src, t in [("E1_CH", "T1_CH"), ("E2_CH", "T2_CH")]:
        b.R("100k", src, t)
        b.R("15k", t, "GND")
        b.add("D?", "Diode:BAT54S", "BAT54S", FP["SOT23"], {1: "GND", 2: "+3V3", 3: t},
              Vrated="30V", Vmax="3.6V", Irated="0.2A", Imax="0.0005A", MPN="BAT54S", Rating="잠정")
    # CHG_DET: 보조 NC 접점 → GND. 닫힘 = 충전 아님(낮음), 열림·단선 = 충전 중(높음).
    # 같은 6C 케이블에 24 V 사슬선이 있어 선간 단락을 견디게 풀업·직렬 저항을 1206으로 (24 V 단락 때 각 0.09 W 이하)
    b.R("10k", "+3V3", "CHG_DET", fp=FP["R1206"], Pmax="0.043W", Prated="0.25W", Note="24 V 선간 단락 때 소비")
    b.R("4.7k", "CHG_DET", "CHG_DET_M", fp=FP["R1206"], Pmax="0.088W", Prated="0.25W", Note="24 V 선간 단락 때 소비")
    b.add("D?", "Diode:BAT54S", "BAT54S", FP["SOT23"], {1: "GND", 2: "+3V3", 3: "CHG_DET_M"},
          Vrated="30V", Vmax="3.6V", Irated="0.2A", Imax="0.005A", MPN="BAT54S", Rating="잠정")
    b.C("100n", "CHG_DET_M", "GND", v="16V", vmax="3.6V")
    b.add("F1", "Device:Fuse", "2A", FP["MINI"], {1: "24V_P", 2: "24V_EXT"},
          Vrated="32V", Vmax=V24, Irated="2A", Imax="0.8A", MPN="Littelfuse 0297002", Rating="잠정")

    # ------------------------------------------------------------ 워치독
    b.group("KW", "워치독 KW 구동: PWM 차지 펌프 ∧ TPS3430 창 워치독. 어느 하나 멈추면 코일이 꺼진다")
    b.add("U8", "Power_Supervisor:TPS3430WDRC", "TPS3430", "Package_SON:VSON-10-1EP_3x3mm_P0.5mm_EP1.65x2.4mm",
          {1: "+3V3", 2: "WD_CWD", 3: "+3V3", 4: None, 5: "GND", 6: "GND", 7: "WDI", 8: "KW_X", 10: "+3V3", 11: "GND"},
          Vrated="6.5V", Vmax="3.6V", MPN="TPS3430WDRCR", Rating="잠정",
          Note="SET0=1, SET1=0, CWD 커패시터로 창 설정 (데이터시트 표로 확인, 잠정)")
    b.C("10n", "WD_CWD", "GND", v="16V", vmax="3.6V")
    b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")
    b.C("1u", "KW_PUMP", "KW_J", v="16V", vmax="3.6V")
    b.add("D?", "Diode:BAT54S", "BAT54S", FP["SOT23"], {1: "GND", 2: "KW_X", 3: "KW_J"},
          Vrated="30V", Vmax="3.6V", Irated="0.2A", Imax="0.005A", MPN="BAT54S (펌프 다이오드 2개)", Rating="잠정")
    b.C("1u", "KW_X", "GND", v="16V", vmax="3.6V")
    b.R("4.7k", "KW_X", "KW_B")
    b.R("47k", "KW_B", "GND")
    b.add("Q1", "Transistor_BJT:MMBTA06", "MMBTA06", FP["SOT23"], {1: "KW_B", 2: "GND", 3: "KW_COIL_N"},
          Vrated="80V", Vmax=V24T, Irated="0.5A", Imax="0.03A", MPN="MMBTA06", Rating="잠정")
    b.add("D?", "Diode:BAS16W", "BAS16W", "Package_TO_SOT_SMD:SOT-323_SC-70", {1: "KW_COIL_N", 3: "24V_P"},
          Vrated="75V", Vmax=V24T, Irated="0.15A", Imax="0.03A", MPN="BAS16W (코일 환류)", Rating="잠정")
    b.R("100k", "KW_COIL_N", "KW_MON")
    b.R("10k", "KW_MON", "GND")

    # ------------------------------------------------------------ 경고등, 부저
    b.group("LAMP", "경고등·부저 (SF-11, H-C10). 로우 사이드 스위치, 5 V 게이트 버퍼")
    for i, (src, g, n, q) in enumerate([("LAMP_ON", "LAMP_G", "LAMP_N", "Q2"), ("BUZ_ON", "BUZ_G", "BUZ_N", "Q3")]):
        b.add(f"U{9 + i}", "74xGxx:74AHCT1G125", "74AHCT1G125", FP["SOT235"], {1: "GND", 2: src, 3: "GND", 4: g, 5: "+5V"},
              Vrated="7V", Vmax="5.1V", MPN="SN74AHCT1G125DBVR", Rating="잠정")
        b.R("100k", src, "GND")
        b.C("100n", "+5V", "GND", v="16V", vmax="5.5V")
        b.add(q, "Transistor_FET:BSC082N10LSG", "BSC082N10LSG", FP["TDSON"], {1: "GND", 4: g, 5: n},
              Vrated="100V", Vmax="78.5V", Irated="40A", Imax="0.5A", MPN="BSC082N10LSG", Rating="잠정")
        b.R("100k", g, "GND")
        b.add("D?", "Device:D_TVS", "SMAJ33CA", FP["SMA"], {1: "24V_EXT", 2: n},
              Vrated="33V", Vmax=V24, MPN="SMAJ33CA", Rating="잠정")
    b.add("J12", "Connector_Generic:Conn_01x03", "J_LAMP", mc(3), {1: "24V_EXT", 2: "LAMP_N", 3: "BUZ_N"},
          Vmax=V24, Imax="0.6A", Harness="H-C10 경고등·부저 (M12 A 4P)", **MC)

    # ------------------------------------------------------------ 시험점
    b.group("TP", "시험점과 고정 구멍")
    for n in ["24V_P", "+5V", "+3V3", "GND", "C1_H", "C1_L", "GND_C1", "C2_H", "C2_L", "GND_C2", "C3_H", "C3_L",
              "E1_KW", "E2_KW", "KW_X", "KW_COIL_N", "WDI", "NRST", "CHG_DET"]:
        b.add("TP?", "Connector:TestPoint", n, FP["TP"], {1: n}, in_bom=False)
    for _ in range(4):
        b.add("H?", "Mechanical:MountingHole", "M3", FP["HOLE"], {}, in_bom=False)

    # ------------------------------------------------------------ 24V_A 감지, DC-DC 원격 끄기 (2026-11-18)
    # 참조 번호를 기존 부품 뒤에 붙이려고 맨 끝에 둔다.
    b.group("IF2", "J_IF 16 DCDC_EN_F (PC15 → PSB Q17, 끌 수만 있음), 17 A24_SNS (PSB U25 열린 컬렉터 → PB4, 낮음 = 24V_A 있음)")
    b.R("100", "DCDC_EN_F_M", "DCDC_EN_F")
    b.R("10k", "+3V3", "A24_SNS", Note="풀업: 리본 빠짐·PSB 무전원 = 높음 = 24V_A 없음")
    b.R("100", "A24_SNS", "A24_SNS_M")
    b.C("10n", "A24_SNS_M", "GND", v="16V", vmax="3.6V")

    # ------------------------------------------------------------ SF-11 경고등·부저 되읽기 (2026-11-23)
    # 남은 MCU 핀이 없어 I2C3 (PSB 와 같은 버스) 에 확장기를 더한다. FET 드레인을 100k/15k 로 나눠 읽는다.
    # 꺼짐: 부하가 드레인을 24 V 로 올림 (높음). 부하 끊김·FET 단락은 낮음. 켜짐: FET 가 낮춤, 안 켜지면 높음.
    # TCA9538 입력은 5.5 V 허용 (VCC 3.3 V): TVS 클램프 33 V 에서도 33 × 15/115 = 4.3 V 라 클램프 다이오드 없음.
    # 주소 0x70 (A1 A0 = 0): PSB TCA9535 0x20, INA228 0x40, ADS1115 0x48~0x4B 와 겹치지 않음. 남는 입력 6 개는 10k 하나로 풀다운.
    b.group("IND", "SF-11 경고등·부저 드레인 되읽기 → TCA9538 (I2C 0x70), 100k/15k 분압")
    b.add("U?", "Interface_Expansion:PCA9538PW", "TCA9538", "Package_SO:TSSOP-16_4.4x5mm_P0.65mm",
          {1: "GND", 2: "GND", 3: "IND_RST", 4: "LAMP_SNS", 5: "BUZ_SNS", 6: "IND_SPARE", 7: "IND_SPARE", 8: "GND",
           9: "IND_SPARE", 10: "IND_SPARE", 11: "IND_SPARE", 12: "IND_SPARE", 13: None, 14: "SCL", 15: "SDA", 16: "+3V3"},
          Vrated="6V", Vmax="3.6V", MPN="TCA9538PWR (PCA9538PW 핀 호환)", Rating="잠정",
          Note="입력 허용 5.5 V. INT 미사용 (앱이 20 ms 이하로 폴링)")
    b.R("10k", "+3V3", "IND_RST", Note="리셋 풀업 (전원 투입 리셋은 칩 내부 POR)")
    b.R("10k", "IND_SPARE", "GND", Note="남는 입력 P2~P7 풀다운 (나중에 입력으로 쓸 자리)")
    b.C("100n", "+3V3", "GND", v="16V", vmax="3.6V")
    for drain, sns in (("LAMP_N", "LAMP_SNS"), ("BUZ_N", "BUZ_SNS")):
        b.R("100k", drain, sns, Vmax=V24, Note="FET 드레인 되읽기 상단")
        b.R("15k", sns, "GND", Note="하단: 24 V → 3.1 V, 꺼짐·부하 끊김 때 0 V 로 끌어내림")
    return b
