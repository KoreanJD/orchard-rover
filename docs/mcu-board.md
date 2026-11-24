# MCU 보드 결정 (F3)

작성: 2026-11-08 · 상태: **결정 `잠정`**, 견적·재고 확인 없음 · 회로: `hardware/kicad/mcu_can/` (F7(b) MCB) · 관련: [보드 설계](board-design.md), [전장 아키텍처](electrical-architecture.md), [안전 회로](safety-circuit.md), BOM EL-14

## 1. 결론

| 항목 | 결정 | 상태 |
|---|---|---|
| MCU | STM32G474RET6 (Cortex-M4F 170 MHz, FDCAN 3개, LQFP-64) | `잠정` |
| 형태 | **자체 캐리어 보드(MCB)에 칩을 직접 실장**. 개발 보드를 꽂지 않는다 | `잠정` |
| 1단계 시험대 | NUCLEO-G474RE를 그대로 쓴다 (EL-14). 같은 칩이라 펌웨어를 옮겨 쓴다 | `잠정` |
| CAN | FDCAN1 팔 버스(절연), FDCAN2 차체 버스(절연), FDCAN3 SBC 링크(비절연). 모두 1 Mbit/s | `잠정` |
| 워치독 | 내부 IWDG + 외부 KW 구동 회로(동적 펄스 차지 펌프 ∧ TPS3430 창 워치독) | `잠정` |

**이유**

1. CAN이 3개 필요하다. 팔·차체 분할([전장 아키텍처](electrical-architecture.md) 4.4절)과 SBC 별도 링크(5절 3번)를 합치면 3개다. STM32G474는 FDCAN이 3개다. G0B1, F4, ESP32 계열은 2개 이하다.
2. 버스 두 개는 절연해야 한다. VESC 6대는 0V_BUS 기준, 팔 드라이버는 0V_A 기준이고 MCU는 보조 24 V 기준이다. 절연 트랜시버(ADM3053)는 어차피 캐리어에 올라간다.
3. 개발 보드를 꽂으면 진동(S16)에서 핀 헤더 접촉이 약점이 된다. 칩을 실장하고 컨포멀 코팅(EL-30)을 하는 쪽이 낫다.
4. 칩 실장의 비용은 수정 발진자, 디커플링, SWD, 리셋 정도다. 이 부품은 KiCad 라이브러리 심볼(STM32G474RETx) 그대로라 핀 번호 실수 위험이 낮다.

**택하지 않은 안**

| 안 | CAN | 장점 | 버린 이유 |
|---|---|---|---|
| NUCLEO-G474RE 단독 + 외부 트랜시버 배선 | 3 | 바로 산다, 디버거 포함 | 배선이 많고 진동에 약하다. 1단계 시험대에만 쓴다 |
| NUCLEO를 캐리어에 꽂기 (모르포 헤더) | 3 | 디버거 포함, 교체 쉬움 | 보드 크기 70×82 mm 추가, 헤더 진동, 모르포 핀 대응을 UM2505로 따로 확인해야 함 |
| STM32H5 / H7 칩 실장 | 2~3 | 성능 여유 | 이 일에 성능이 필요 없다. G474로 시험한 Zephyr 기반을 버린다 |
| Teensy 4.1 | 3 (FD 1) | 저렴, 성능 | 산업 공급 보장 약함, 모듈 꽂기 문제 같음 |

## 2. 입출력 배정 (`잠정`, CubeMX로 AF 확인 전)

| 기능 | 핀 | 비고 |
|---|---|---|
| FDCAN1 팔 CAN | PA11 RX, PA12 TX | USB를 쓰지 않으므로 충돌 없음 |
| FDCAN2 차체 CAN | PB12 RX, PB13 TX | |
| FDCAN3 SBC CAN | PA8 RX, PA15 TX | PA15는 JTDI. SWD만 쓴다 |
| SPI1 IMU | PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI, PC4 INT1, PC5 INT2 | ISM330DHCX |
| I2C3 → PSB | PC8 SCL, PC9 SDA, PB15 INT | PSB의 TCA9535, ADS1115 ×3, INA228 |
| PSB 기능 스위치 | PC10 K1_EN, PC11 K2_EN, PC12 BRKA_REL, PD2 BRKW_REL, PB5 DRV_EN_F, PB6 TOOL_EN_F | 직렬 100 Ω. PSB 쪽 풀다운으로 리셋 중 꺼짐 |
| 비상정지 마디 읽기 | PC0~PC3 (채널 1: 좌, 우, 수신기, KW 뒤), PA0~PA3 (채널 2) | 100k/15k 분압, BAT54S 클램프 |
| 충전 덮개 마디 읽기 (E6) | PB2 T1_CH (채널 1 덮개 S-CH 뒤), PB9 T2_CH (채널 2) | 100k/15k 분압, BAT54S. 높음 = 사슬이 덮개까지 닫힘. 디지털 입력으로 읽는다 (PB2는 ADC2 입력도 가능, PB9는 ADC 없음). 2026-11-13 |
| 충전 감지 CHG_DET (E6, SF-06) | PB7 | S-CH 보조 NC → GND. 외부 10 kΩ 풀업(+3V3, 1206) + 직렬 4.7 kΩ(1206) + BAT54S + 100 nF. **낮음 = 덮개 닫힘(충전 아님), 높음(열림·단선) = 충전 중**. 내부 풀업은 켜도 되고 꺼도 된다. 2026-11-13 |
| 워치독 | PC6 KW_PUMP (TIM3 PWM 1 kHz), PC7 WDI (TPS3430), PB14 KW_MON | |
| 전압 감시 | PB0 24 V (1/11), PB1 5 V (1/2) | |
| 경고등·부저 | PB10, PB11 | 5 V 버퍼 후 100 V FET. 드레인 되읽기는 TCA9538 P0·P1 (아래, 2026-11-23) |
| SF-11 되읽기 확장기 (2026-11-23) | I2C3 (PSB 와 같은 버스), TCA9538 0x70 | U? TCA9538PWR: P0 LAMP_SNS, P1 BUZ_SNS (FET 드레인 100k/15k), P2~P7 10k 풀다운 (예비 입력 6). INT 미사용 |
| 팔 DC-DC 원격 끄기 DCDC_EN_F (2026-11-18) | PC15 (LQFP64 4) | J_IF 16 → PSB U24 버퍼 → Q17 (U10 LED 귀로). SR 지연 B와 AND, 끔 우선. 직렬 100 Ω, PSB 100 kΩ 풀다운이라 리셋 중 꺼짐. PC15는 저속·약구동 핀이지만 CMOS 입력 하나만 몬다. LSE를 쓰지 않는다 |
| 24V_A 감지 A24_SNS (2026-11-18) | PB4 (LQFP64 57) | J_IF 17 ← PSB U25 열린 컬렉터. MCB 10 kΩ 풀업 + 100 Ω + 10 nF. **낮음 = 24V_A 있음**, 높음 = 없음·리본 빠짐. PB4는 리셋 뒤 NJTRST 풀업이라 입력으로 쓰기에 맞다(출력으로 쓰면 리셋 중 켜짐 쪽이라 피함) |
| 디버그 | PA13 SWDIO, PA14 SWCLK, PB3 SWO, PG10 NRST, PA9/PA10 UART | |
| 부트 | PB8-BOOT0 10k 풀다운 | PB8은 FDCAN1 대체 핀이지만 BOOT0와 겹쳐 쓰지 않음 |

남는 MCU 핀: 없음. PB2, PB7, PB9는 2026-11-13 충전 인터록(E6)에, PC15·PB4는 2026-11-18 24V_A 붕괴 감지에 썼다. 2026-11-23 MCB에 TCA9538 확장기를 더해 SF-11 되읽기를 넣었고 예비 입력 6점이 남는다.

**충전 인터록 핀 확인 (`잠정`, CubeMX 미대조)**: PB7(LQFP64 60번), PB2(26번), PB9(62번)는 이 보드에서 다른 대체 기능(FDCAN1 PA11/12, I2C3 PC8/9, SPI1 PA4~7, SWD)과 겹치지 않는다. PB9의 FDCAN1_TX·I2C1_SDA, PB7의 I2C1_SDA·USART1_RX는 이 보드가 쓰지 않는 대체 핀이다. PB2는 리셋 뒤 일반 입력이다(G4에는 BOOT1 겸용이 없다). 남긴 PC15(OSC32_OUT, 저속 구동 핀)와 PB4(리셋 뒤 NJTRST 풀업)는 입력용으로는 쓸 수 있으나 이번에는 피했다.

**펌웨어 보드 정의 (2026-11-18)**: `firmware/boards/orchard/orchard_mcb/` (Zephyr 보드), 앱 핀은 `firmware/app/boards/orchard_mcb.overlay`. `west build -b orchard_mcb firmware/app`. 내용과 시험대와의 차이는 [펌웨어 설계](firmware-design.md) 10절. 위 표가 바뀌면 오버레이도 고치고 `tests/test_firmware_core.py::test_mcb_overlay_matches_board_pins`로 대조한다.

**펌웨어 핀 매핑 (펌웨어 담당에 전달)**: `charger-gpios` = PB7, 입력, 활성 높음(열림 = 충전기 연결/덮개 열림, 기존 overlay의 "open = connected"와 같은 극성). 마디 읽기 T1_CH = PB2, T2_CH = PB9, 입력, 높음 = 정상(사슬 닫힘). 덮개만 열리면 T1_RX·T2_RX(수신기 뒤)와 함께 T1_CH·T2_CH가 낮아지고 T1_R·T2_R은 높게 남아 고장 위치를 덮개로 좁힐 수 있다.

## 3. 워치독

- **내부**: IWDG(독립 LSI)를 켠다. 펌웨어가 멈추면 MCU가 리셋된다. 리셋 중 모든 GPIO는 입력(고임피던스)이고 PSB 기능 스위치 게이트는 풀다운으로 꺼진다. 브레이크는 체결 쪽, K1·K2 코일은 끊긴 쪽이다.
- **외부 KW**: KW 코일 전류는 두 조건이 함께 있어야 흐른다. (1) PC6의 1 kHz PWM이 AC 결합 차지 펌프를 돌린다. 핀이 높음이나 낮음에 고착되면 펌프가 멈춘다. (2) TPS3430 창 워치독이 PC7 토글(10 ms 주기 제안)을 받는다. 늦거나 빠르면 WDO가 펌프 노드를 낮춘다. 어느 쪽이든 KW가 떨어져 비상정지 사슬 두 채널이 열린다.
- KW 본체는 강제 안내 릴레이(KB와 같은 품, DIN)이고 미러 NC가 SR 피드백 루프에 들어간다([안전 회로](safety-circuit.md) 7절 16번). 보드는 코일 구동만 한다.
- 만료 시간 20 ms 요구([안전 회로](safety-circuit.md) 5절)는 펌프 시정수(1 µF, 약 5~10 ms)와 TPS3430 창 설정(CWD 커패시터)에 달렸다. **TPS3430 SET0/SET1·CWD 값은 데이터시트 표로 확인하지 않았다.** J7-03 시험으로 KW 개방 시간을 잰다.

## 4. 공급 가능성

- STM32G474RET6는 ST의 장기 공급 대상 계열로 알고 있다. **재고·가격·단종 일정은 이번에 확인하지 않았다** (공급사 연락 금지). J2 발주 전에 확인한다.
- 대체: 같은 핀 배치의 STM32G474RCT6(플래시 256 KB)가 있다. 펌웨어 크기가 맞으면 그대로 쓴다.
- ADM3053(절연 CAN, isoPower)이 가장 비싸고 공급이 좁은 부품이다. 대체는 ISO1050 + 절연 DC-DC 모듈 조합이다. 이 경우 풋프린트가 바뀐다.

## 5. 남은 일

1. CubeMX로 AF 배정 확인 (FDCAN3 PA8/PA15, I2C3 PC8/PC9). 맞지 않으면 보드 정의 `boards/mcu_can.py`의 핀 표만 고친다.
2. SBC 쪽 CAN 인터페이스 (라즈베리 파이 5에는 CAN이 없다. CAN HAT 또는 USB-CAN 필요, BOM 추가 제안).
3. DBC의 `POWER`, `IMU` 노드는 이 MCU 펌웨어의 역할로 둔다. 전원 보드(PSB)에는 MCU가 없고 I2C로 읽힌다. `SAFETY_POWER_HB`가 MCU와 독립된 심장 박동이 아니게 되므로 SF-03 문서에 적어야 한다.
4. 25% 정격 규칙의 예외: MCU(절대 최대 4.0 V, 공급 최대 3.37 V)와 ADM3053(6 V, 5.1 V)은 조정 레일이라 1.25배를 만들 수 없다. [보드 설계](board-design.md) 4절.
5. ~~SF-11 경고등·부저 전류 피드백 입력이 MCB에 없다~~ → **2026-11-23 TCA9538 + 드레인 되읽기로 해결** (위 표, [펌웨어 설계](firmware-design.md) 15절 1(a)). 전류가 아니라 드레인 전압으로 본다: 꺼짐 때 부하 연결 (끊김·FET 단락 검출), 켜짐 때 FET 도통 (FET 열림 검출). 램프 필라멘트가 반쯤 타는 고장은 못 본다 (LED 경광등이면 해당 없음). 이전 기록: (2026-11-18 오버레이 작성 중 확인). 펌웨어는 입력이 없으면 표시 장치 고장으로 보고 ENABLE을 거부한다. 남은 MCU 핀이 없으므로 확장기 추가나 핀 재배정이 필요하다 (`잠정`, 사용자 결정 전).
