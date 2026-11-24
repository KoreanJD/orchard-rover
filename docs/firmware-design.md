# MCU 펌웨어 설계 (G3, G11, G12, F6)

작성: 2026-11-07 · 상태: **첫 구현, 호스트 시험 통과, 실물 시험 없음** · 코드: `firmware/` · DBC: `hardware/can/orchard.dbc`, `hardware/can/orchard_sbc.dbc` · 시험: `firmware/tests/test_core.c`, `tests/test_firmware_core.py` · 관련: [안전 기능 명세](safety-functions.md), [안전 회로 개념](safety-circuit.md), [전장 아키텍처](electrical-architecture.md), [검증 계획](verification-plan.md), [SW 구조](software-architecture.md)

MCU는 STM32G474(FDCAN 3개)로 가정했다(F3 미결정, `잠정`). 보드가 없어서 시간은 모두 시뮬레이션 시간이다. 하드웨어 항목(릴레이, 브레이크 체결)은 [안전 회로](safety-circuit.md) 5절의 추정값을 더했다. **이 문서의 어떤 값도 실측이 아니다.**

## 0. 요약

| 항목 | 결과 | 상태 |
|---|---|---|
| 구조 | 이식형 C 코어(`firmware/core`, Zephyr 의존 없음) + Zephyr 앱(`firmware/app`) | 구현 |
| 상태 | 작동불능(전원 투입 기본), 작동가능, 주행, 팔, 툴, 안전 정지 범주 0, 범주 1, 고장 | 구현, 호스트 시험 |
| SBC 게이트웨이 | SBC는 MCU 하고만 통신한다. SBC 지령 → 코어 → MKS·J2 CANopen·VESC 프레임, 드라이버 피드백 → SBC (`orc_gateway.c`, 8.1절) | 구현, 호스트 시험 (2026-11-08) |
| 호스트 시험 | 36개 시험, 검사 1,783개, 실패 0 (gcc 13.3, ASan·UBSan, WSL). 게이트웨이 시험 5개 포함 | 통과 |
| pytest | `tests/test_firmware_core.py` 46 통과, 1 건너뜀(west build, 선택) | 통과 |
| west build | Zephyr 4.5.0, SDK 1.0.1. `nucleo_g474re`: 성공, 경고 0, FLASH 63,524 B (12.12 %), RAM 21,412 B (16.34 %). **`orchard_mcb` (실보드, 2026-11-18)**: 성공, 경고 0, FLASH 84,232 B (16.07 %), RAM 30,500 B (23.27 %) | 빌드만, 보드 실행 없음 |
| 24V_A 붕괴 (2026-11-18) | 다이오드 앞 감지(PSB U25 → PB4) 10 ms 판정 → FAULT, MCU 쪽 DC-DC EN(PSB Q17) 같은 주기 끔. 정상 차단(SR 지연 B)은 붕괴로 세지 않음. 호스트 시험 3개, 검사 68개 추가: 전체 40개 시험, 검사 2,400개, 실패 0 | 호스트 통과, 실측 필요 |
| G11 링크 끊김 | 판정 60 ms. 전기 제동 지령 61 ms, 스프링 체결 추정 155 ms (기준 200 ms) | 호스트 통과, 실측 필요 |
| G3 내부 통신 끊김 | 수신원 16개 모두 50~90 ms에 안전 정지 진입 (기준 100 ms) | 호스트 통과, 실측 필요 |
| G12 기록 | 사건 128개 + 스냅숏 64개 링 버퍼, 항목마다 시각·전압·전류·온도·상태·원인·CRC | 호스트 통과, 저장 장치 없음 |
| F6 부하 | 단일 버스 38.95 % (변화 없음). 펌웨어는 3버스: 차체 21.09 %, 팔 18.34 %, SBC 14.11 % (게이트웨이 피드백 5개 100 Hz 포함) | 계산 통과 |
| 빌드 단계 (2026-11-19) | `CONFIG_ORC_PHASE` 1 = 측면 예초 장치·운반·순찰 (기본), 2 = 팔 + 가위. 1차: WEED 상태, 슬라이드·헤드 게이트웨이, 팔·J2·24V_A 감시 끔. 호스트 1차 13개 시험 검사 13,995개, 2차 2,400개 실패 0. west build 두 보드 경고 0 (13절) | 호스트 통과, 실측 필요 |
| SBC → 드라이버 추가 지연 | 지령 최악 약 11 ms (송신 일정 10 ms 칸 + 1 ms 주기), 피드백 최악 10 ms. G11·S19·G3 판정 경로에는 영향 없음 (8.1절) | 호스트 통과, 실측 필요 |

## 1. 구조

```mermaid
flowchart LR
    subgraph APP[Zephyr 앱 firmware/app]
        TMR[k_timer 1 ms] --> CTRL[제어 스레드<br/>협조형 우선순위 2]
        RXT[수신 스레드] --> LOCK((spinlock))
        CTRL --> LOCK
        CTRL --> GPIO[기능 스위치 K1 K2<br/>브레이크 해제, DRV_EN, TOOL_EN]
        CTRL --> KW[KW 동적 펄스 10 ms]
        CTRL --> IWDG[IWDG 50 ms]
        CTRL --> TX[송신 일정<br/>버스마다 1 ms에 1프레임]
    end
    subgraph CORE[이식형 코어 firmware/core]
        SAFE[orc_safety.c<br/>상태 머신, 정지, 워치독, 주행 제어]
        LOG[orc_log.c<br/>링 버퍼, CRC]
        CODEC[orc_codec.c<br/>프레임, E2E]
        GW[orc_gateway.c<br/>SBC 지령 수신, 드라이버 프레임,<br/>SBC 피드백, 송신 일정]
    end
    LOCK --> SAFE
    SAFE --> LOG
    RXT --> GW
    GW --> SAFE
    GW --> CODEC
    TX --> GW
    FD1[FDCAN1 차체<br/>VESC 6, 전원 보드, IMU] --> RXT
    FD2[FDCAN2 팔<br/>MKS 5, J2 CANopen, 툴 노드] --> RXT
    FD3[FDCAN3 SBC] --> RXT
    TX --> FD1
    TX --> FD2
    TX --> FD3
```

- **코어는 시간을 받기만 한다.** `orc_rx*()`에 수신 시각을, `orc_step()`에 현재 시각을 넘긴다. 그래서 호스트에서 1 ms 단위로 결정적으로 시험할 수 있다.
- **한 주기 순서**: 시간 확인 → 지속 타이머(전압, 전류, 온도, 기울기) → 고장 판정 → 정지 판정 → 조작자 요청 → 출력 → 잔류 전압·K1 감시 → 워치독·상태. 안전 판정이 요청보다 먼저이고, 한 주기에 전이는 한 번이다.
- **MCU는 더 끊을 수만 있다.** 기능 스위치는 안전 릴레이(SR) 접점과 직렬이다([안전 회로](safety-circuit.md) 2절). 비상정지와 무선 링크 끊김 하드웨어 경로는 펌웨어를 거치지 않는다.
- **SBC 링크는 세 번째 CAN(FDCAN3)이고, MCU가 유일한 게이트웨이다.** [전장 아키텍처](electrical-architecture.md) 5절 3번 미결 사항을 이렇게 정했다(`잠정`, 2026-11-08 SBC 쪽까지 맞춤). SBC는 드라이버 버스에 붙지 않는다. 이유: 안전 기능이 MCU에 있고, 보드의 SBC CAN이 하나이며, 8절 부하가 버스별로 40 % 안이다. USB보다 지연이 일정하고 MCU 쪽 코드가 한 종류다.
- **ADC로 레일 전압을 직접 읽는다.** 24V_BRK, 24V_WBRK, 24V_A 두 점, J2 버스 두 점, K1 뒤 버스 7개. CAN을 거치면 50 ms 판정에 주기 지연이 끼고 DBC 부하 계산도 바뀐다. F7 보드에 분압기 7개가 필요하다(제안, W1-a).
- [SW 구조](software-architecture.md)의 `state_machine.py`(G1)는 SBC 쪽 운용 상태다. MCU 코어는 그 아래 마지막 소프트웨어 감독이다. 둘의 상태 이름은 다르다(6절).

## 2. 상태 머신

| 값 | 상태 | 뜻 | 동력 | 브레이크 | 표시 (SF-11) |
|---|---|---|---|---|---|
| 0 | INOPERABLE 작동불능 | 전원 투입 기본. 시동 점검 | K1 열림 | 전부 체결 | 꺼짐 |
| 1 | READY 작동가능 | 프리차지 후 K1 닫힘. 움직임 없음 | K1 | 전부 체결, VESC 제동 | 녹색 |
| 2 | DRIVE 주행 | 원격 주행. 팔 운반 자세 필수 (S9) | K1 | 휠 해제 | 황색 점멸 + 소리 |
| 3 | ARM 팔 | 차체 정지, 팔 작업 | K1, DRV_EN | 휠 체결, 팔 해제(DRV_EN 100 ms 뒤) | 황색 점멸 + 소리 |
| 4 | TOOL 툴 | 팔 + 툴 전원, 누름 유지 | K1, DRV_EN, TOOL_EN | 팔과 같음 | 황색 빠른 점멸 |
| 5 | SAFE_STOP_CAT0 | 전 축 즉시 정지 | K1 유지 | 즉시 체결. DRV_EN은 60 ms 더 | 적색 |
| 6 | SAFE_STOP_CAT1 | 주행·툴 즉시, 팔은 190 ms 감속 후 체결 | K1 유지 | 휠 즉시, 팔 190 ms | 적색 |
| 7 | FAULT 고장 | 래치. K1 열림, KW 펄스 정지 → SR 차단 | 없음 | 전부 체결 | 적색 점멸 |

전이는 아래만 있다. 표에 없는 전이를 시도하면 코드 결함으로 보고 FAULT로 간다(`orc_transition_allowed`, 시험 `test_transition_table`).

```mermaid
stateDiagram-v2
    [*] --> INOPERABLE
    INOPERABLE --> READY: ENABLE
    INOPERABLE --> FAULT
    READY --> INOPERABLE: DISABLE, SBC 끊김, 충전기
    READY --> DRIVE: DRIVE
    READY --> ARM: ARM
    READY --> SAFE_STOP_CAT0
    READY --> SAFE_STOP_CAT1
    DRIVE --> READY: IDLE
    ARM --> READY: IDLE
    ARM --> TOOL: TOOL
    TOOL --> ARM: IDLE, 누름 해제
    DRIVE --> SAFE_STOP_CAT0
    DRIVE --> SAFE_STOP_CAT1
    ARM --> SAFE_STOP_CAT0
    ARM --> SAFE_STOP_CAT1
    TOOL --> SAFE_STOP_CAT0
    TOOL --> SAFE_STOP_CAT1
    SAFE_STOP_CAT1 --> SAFE_STOP_CAT0: 범주 0 원인 추가
    SAFE_STOP_CAT0 --> READY: RESUME
    SAFE_STOP_CAT1 --> READY: RESUME
    READY --> FAULT
    DRIVE --> FAULT
    ARM --> FAULT
    TOOL --> FAULT
    SAFE_STOP_CAT0 --> FAULT
    SAFE_STOP_CAT1 --> FAULT
    FAULT --> INOPERABLE: RESET
```

**정지 범주 배정** ([안전 회로](safety-circuit.md) 9절 C안을 펌웨어에 맞춤):

| 원인 | 상태 | 이유 |
|---|---|---|
| 조작기 링크 끊김, SBC·전원 보드·IMU·VESC·툴 통신 끊김, 비상정지 사슬 열림(읽기), 기울기, 충전기, 팔 운반 자세 이탈, 조작자 STOP | SAFE_STOP_CAT1 | 팔 버스와 엔코더가 살아 있어 제어 감속이 가능 |
| 팔 버스(MKS) 끊김, 위치 신뢰 상실(SF-10), 저전압(SF-04) | SAFE_STOP_CAT0 | 팔을 제어할 수 없거나 전원이 무너지는 중 |
| 과전압, 과전류, 과열, 드라이버·전원 보드 고장, 잔류 전압, K1 용착, 프리차지 실패, 워치독, 주기 초과, 시간 역행, 정지 시간 초과(3 s), 시동 점검 시간 초과(30 s), **24V_A 붕괴 (2026-11-18)** | FAULT | 래치. 원인이 사라진 뒤 RESET, 다시 ENABLE |

**조작자 요청 규칙**

- 요청은 `SBC_OP_DRIVE.request`의 0 → n 변화에만 반응한다. 값을 계속 보내도 한 번이다.
- 링크가 끊겼다 돌아오면 첫 요청은 무시하고 0을 먼저 받아야 한다. 정지나 고장에 들어갈 때도 같다. **그래서 재연결만으로 움직이지 않는다** (SF-02, 시험 `test_sf02_reconnect_does_not_resume`).
- RESUME은 READY로만 간다. 주행이나 팔로 바로 돌아가지 않는다.
- 다른 전이가 일어난 주기의 요청은 거부하고 기록한다.

**보호 조건 (요청 거부)**: ENABLE은 시동 점검, SR 닫힘, 표시 장치 정상(SF-11), 충전기 없음(SF-06), 조작기 링크, SBC 하트비트. DRIVE는 K1 닫힘, 휠·팔 정지, 운반 자세(SF-08), 툴 전원 없음, 주행에 필요한 통신 전부. ARM은 휠 정지, 24V_A 있음(보호 조건 상세 8, 2026-11-18), 위치 신뢰(SF-10). 기울기 15° 초과나 IMU 고장이면 **접기 전용**으로 들어가고, 운반 자세에서 멀어지는 목표와 툴 진입을 거부한다(SF-05).

## 3. 시간표 (SF 요구값 대비)

시뮬레이션 1 ms 주기. "펌웨어"는 코어가 판정하고 출력을 바꾸기까지다. "합계"는 [안전 회로](safety-circuit.md) 5절 추정(기능 스위치 15 ms, 휠 브레이크 80 ms, 팔 브레이크 50 ms, KW 만료 20 ms, SR 30 ms)을 더한 값이다. 값은 `TIMING` 줄에서 옮겼다.

| 기능 | 요구 | 펌웨어 판정·출력 | 합계 | 여유 | 판정 |
|---|---|---|---|---|---|
| SF-02 / G11 링크 끊김 → 제동 시작 (주행) | 200 ms | 61 ms (VESC 제동 지령) | 155 ms (스프링 체결) | 45 ms | 호스트 통과 |
| SF-02 SBC가 30 ms 늦게 전달 | 200 ms | 61 ms | 155 ms | 45 ms | 호스트 통과 |
| SF-02 오래된 조작 데이터(op_age ≥ 60) | 200 ms | 60 ms | - | - | 호스트 통과 |
| SF-02 팔 감속 시작 | 200 ms | 60 ms | - | - | 호스트 통과 |
| 범주 1 팔 브레이크 체결 (SR 지연 출력 전) | 250 ms | 190 ms 지령 | 240 ms | 10 ms | 호스트 통과 |
| SF-03 / G3 내부 통신 끊김 → 안전 정지 (최악: 툴 50 ms 주기) | 100 ms | 90 ms | - | 10 ms | 호스트 통과 |
| SF-03 SBC, 전원 보드, IMU (20 ms 주기) | 100 ms | 60 ms | - | 40 ms | 호스트 통과 |
| SF-03 VESC, MKS (10 ms 주기) | 100 ms | 50 ms | - | 50 ms | 호스트 통과 |
| SF-03 작업 정지(태스크 멈춤) → SR 열림 | 100 ms | 15 ms (KW 펄스 멈춤) | 65 ms | 35 ms | 호스트 통과 |
| SF-01 사슬 열림 → MCU 안전 정지 | 참고 | 1 ms | - | - | 호스트 통과 |
| S19 버튼 → 제동 시작 (하드웨어만) | 200 ms | - | 130 ms | 70 ms | 추정 |
| SF-04 저전압 30 V 100 ms → 브레이크 | 500 ms | 101 ms | 196 ms | 304 ms | 호스트 통과 |
| SF-05 15° 200 ms 지속 → 팔 정지 | 판정 후 100 ms | 201 ms (지속 200 + 1) | - | 99 ms | 호스트 통과 |
| SF-05 18° 주행 정지 | 판정 후 100 ms | 201 ms | - | 99 ms | 호스트 통과 |
| SF-05 IMU 끊김 → 정지 | 100 ms | 60 ms | - | 40 ms | 호스트 통과 |
| SF-06 충전기 → 구동 허가 차단 | 100 ms | 1 ms | - | 99 ms | 호스트 통과 |
| SF-07 한계 밖 지령 거부 | 10 ms | 같은 주기 | - | - | 호스트 통과 |
| SF-08 운반 자세 이탈 → 주행 지령 0 | 100 ms | 1 ms | - | 99 ms | 호스트 통과 |
| SF-09 누름 해제 → 툴 전원 차단 | 200 ms | 9 ms (다음 프레임) | - | 191 ms | 호스트 통과 |
| SF-09 링크 끊김 → 툴 전원 차단 | 200 ms | 60 ms | - | 140 ms | 호스트 통과 |
| SF-10 위치 신뢰 상실 → 관절 정지 | 100 ms | 1 ms | - | 99 ms | 호스트 통과 |
| SF-11 상태 표시 갱신 | 500 ms | 20 ms 주기 | - | - | 호스트 통과 |
| SF-12 과전압 48 V / 과전류 150 A / 과열 / 드라이버 고장 | 100 ms | 21 / 51 / 51 / 1 ms | - | 49 ms 이상 | 호스트 통과 |
| 잔류 전압: 브레이크 레일 | 50 ms 판정 | 51 ms | - | - | 호스트 통과 |
| 잔류 전압: 홀드업 뱅크 | 1.0 s 판정 | 1,002 ms. 정상 방전 0.78 s는 고장 아님 | - | - | 호스트 통과 |
| 24V_A 붕괴 → FAULT, DC-DC EN 끔 (2026-11-18) | 홀드업 114 ms 안 | 11 ms. 팔 브레이크 체결 61 ms, DRV_EN 끔 71 ms | 브레이크 50 ms | 43 ms | 호스트 통과 |
| 24V_A 안 올라옴 → FAULT | 기동 창 1.5 s (`잠정`) | 1,511 ms | - | - | 호스트 통과 |

**24V_A 붕괴 감지 (2026-11-18)**: 판정과 회로는 [안전 회로](safety-circuit.md) 2절 "24V_A 붕괴 감지와 MCU DC-DC 끄기". 입력 `orc_inputs_t.arm_rail_ok`(PSB U25 포토커플러, 다이오드 앞 약 18 V 문턱, MCB PB4, 낮음 = 있음), 출력 `orc_outputs_t.arm_dcdc_enable`(MCB PC15 → PSB Q17, SR 지연 B와 AND). "있어야 함"(SR 두 묶음 닫힘 ∧ K1 닫힘 ∧ 직전 주기 EN 켬 ∧ 버스 30 V 이상)이 1.5 s 이어진 뒤 10 ms "없음"이면 `ORC_C_ARM_RAIL_COLLAPSE`(35), 상세는 ADS1115 다이오드 앞 전압(V)이라 감지선 고장(상세 23 등)과 실제 붕괴(상세 0)를 가린다. 잔류 전압 판정 레일 2·3은 MCU가 EN을 끈 때도 시작한다(Q17 단락 진단). 시험 `test_arm_rail_dcdc_enable_sequence`, `test_arm_rail_collapse_while_closed`, `test_arm_rail_normal_shutdowns`.

**읽는 법**

- G11의 200 ms는 [안전 기능 명세](safety-functions.md) 2절 결정대로 **제동 시작**까지다. 기준 시각은 마지막 조작 패킷이 수신기에 도착한 때(`수신 시각 − op_age`)로 잡았다. 실제 끊김은 그 뒤이므로 보수적이다.
- 소프트웨어 경로는 G11의 보조 수단이다. 주 수단은 수신기의 60 ms 안전 출력(하드웨어 185 ms)이다. 두 경로 모두 200 ms 안이다.
- 링크 판정 60 ms와 프레임 주기 20 ms 때문에 **SBC 전달 지연(op_age)은 40 ms 미만이어야 한다.** 넘으면 프레임 사이에 링크가 끊긴 것으로 판정된다(안전 쪽). 요구값으로 [SW 구조](software-architecture.md)에 넘긴다.
- 툴 상태 프레임은 50 ms 주기라 판정 90 ms로 한 프레임 누락만 견딘다. 여유가 10 ms다. 툴 노드 주기를 20 ms로 올리면(부하 +0.35 %) 60 ms로 줄일 수 있다(제안).
- SF-05의 "판정"은 200 ms 지속이다. 판정 뒤 응답은 1 ms다.

## 4. 워치독 (SF-03)

| 층 | 동작 | 값 | 상태 |
|---|---|---|---|
| KW 외부 동적 펄스 | 정상일 때 5 ms마다 반전(10 ms 주기). 멈추면 KW가 20 ms 뒤 열리고 SR이 끊는다 | [안전 회로](safety-circuit.md) 2절 | 출력만 구현, 회로 없음 |
| 작업 확인 | 수신 스레드 20 ms, ADC 5 ms. 넘으면 KW 펄스와 IWDG 공급을 모두 멈추고 FAULT(WATCHDOG) 기록 | `잠정` | 호스트 통과 |
| 주기 감시 | 주기 간격 5 ms 초과 → FAULT(LOOP_OVERRUN), 시간 역행 → FAULT(BAD_TIME) | `잠정` | 호스트 통과 |
| IWDG | 50 ms. 소프트웨어 무결성 고장이면 공급을 멈춰 MCU를 재시작 | `잠정` | 빌드만 |
| FAULT 상태 | KW 펄스만 멈춘다(SR 차단). CPU는 정상이므로 IWDG는 계속 공급해 기록과 상태 표시를 유지 | - | 호스트 통과 |

제어 스레드 자체가 멈추면 KW 펄스가 멈춘다. 그래서 별도 확인이 필요 없다. 재시작 뒤 기록은 `.noinit` RAM에서 CRC로 확인해 살린다(7절).

## 5. 통신 감시 (G3, G11)

| 수신원 | DBC 주기 | 판정 시간 | 감시하는 상태 | 끊기면 |
|---|---:|---:|---|---|
| SBC_OP_DRIVE (조작기) | 20 ms | 60 ms (도착 기준 `rx − op_age`) | 주행, 팔, 툴 | CAT1 (OP_LINK_LOSS) |
| SBC_HEARTBEAT | 20 ms | 60 ms | 작동가능, 주행, 팔, 툴 | 동작 중 CAT1, 작동가능이면 작동불능 |
| SAFETY_POWER_HB (내부 읽기 신선도, 아래 참고) | 20 ms | 60 ms | 작동가능 이상 | CAT1 |
| IMU_ACCEL (내부 읽기 신선도, 아래 참고) | 20 ms | 60 ms | 주행, 팔, 툴 | CAT1, 팔 전개 금지 |
| VESC_x_STATUS ×6 | 10 ms | 50 ms | 주행, 팔, 툴 | CAT1 |
| MKS 31H ×5, J2 TPDO1 (CANopen) | 10 ms | 50 ms | 팔, 툴, CAT1 감속 중 | CAT0 |
| TOOL_STATUS | 50 ms | 90 ms | 툴 | CAT1 |
| POWER_BUS | 100 ms | 250 ms | 작동가능 이상 | CAT1 (자료 신선도, G3 대상 아님) |


**POWER·IMU는 독립 노드가 아니다**: 보드 설계(KiCad)에서 DBC의 `POWER`, `IMU` 노드가 메인 MCU 펌웨어의 역할이 됐다. 전원 보드(PSB)에는 MCU가 없고 I2C로, IMU는 SPI1로 MCU가 직접 읽는다([MCU 보드](mcu-board.md), [보드 설계](board-design.md)). 따라서 `SAFETY_POWER_HB`(0x011)와 `IMU_ACCEL`(0x300)은 외부 장치가 보내는 독립 심장 박동이 아니다. 같은 MCU가 만들어 같은 MCU가 받는 값이다.

- 위 표의 60 ms 판정은 CAN 도착이 아니라 **I2C·SPI 읽기 성공 시각의 신선도**를 본다. 코어(`orc_rx(ORC_SRC_POWER_HB / ORC_SRC_IMU)`)는 그대로 쓰고, 래퍼(`firmware/app/src/main.c`)가 읽기에 성공했을 때 호출한다. 버스 고장, 센서 응답 없음, 읽기 작업 정지는 잡는다.
- 잡지 못하는 것: MCU 소프트웨어 자체가 멈추거나 값이 틀린 채 도는 고장. 이전에는 전원 보드가 별도 MCU로 이를 교차 검증할 수 있었으나 이제는 그렇지 않다. 이 고장은 KW 외부 동적 펄스와 IWDG(4절)와 SR 하드와이어가 막는다. SF-03의 독립성은 **KW 릴레이와 SR**이 책임진다. 펌웨어 하트비트가 아니다.
- 비상정지 사슬 읽기(`estop_chain_ok`, `k1_closed` 등)도 MCU GPIO 읽기이므로 안전 입력이 아니라 보고용이다. 안전 회로를 닫거나 열지 않는다(DBC 주석과 같음).
- SBC 쪽 `SAFETY_POWER_HB` 수신은 MCU가 CAN에 내보낸 사본을 보는 것이다. MCU 생존 판정은 `SAFETY_HEARTBEAT`(0x010)와 `MCU_STATUS`로 한다. 두 프레임이 같은 송신원이므로 하나가 끊기면 다른 하나도 끊긴다고 본다.
- 앱 래퍼 변경 필요: 지금 `handle_chassis()`는 CAN에서 `SAFETY_POWER_HB`, `POWER_BUS`, `IMU_ACCEL`을 받아 `orc_rx`를 부른다. 로컬 읽기 경로로 옮기지 않으면 CAN에 이 프레임이 없어 READY에서 POWER_HB_TIMEOUT으로 정지한다(보드가 없는 지금은 호스트 시험만 있고 앱은 빌드만 한다). I2C 읽기 주기 20 ms와 SPI IMU 샘플 주기 20 ms는 하드웨어 확보 뒤 정한다.

- SBC 프레임과 MCU 상태 프레임은 E2E 보호를 쓴다. 0번 바이트 롤링 카운터, 마지막 바이트 CRC-8/SAE-J1850(다항식 0x1D, 초깃값 0xFF, 출력 XOR 0xFF). CRC에 11비트 ID를 넣어 다른 ID로 잘못 온 프레임을 걸러낸다. 카운터가 그대로면 멈춘 송신기로 보고 버린다. 버린 프레임은 신선도를 갱신하지 않는다.
- `SAFETY_HEARTBEAT`와 `TOOL_CMD`의 기존 `crc8`도 같은 규칙으로 정했다(DBC `CM_`에 적음).

## 6. 제어 루프

- **주행**: `v`, `w` → 좌우 바퀴 속도(트랙 1,058 mm) → erpm(바퀴 반지름 125 mm, 감속 32, 극쌍 4 `잠정`). 1 m/s 제한, 가속 1 m/s² 제한. 데드맨을 놓으면 0으로 감속하고 상태는 그대로다. 1 m/s = 9,778 erpm.
- **팔**: SBC가 관절 목표각(0.01°, ROS 부호)을 100 Hz로 보낸다. `motion_check.LIMITS` 밖이면 명령 전체를 거부하고 이전 목표를 유지한다(SF-07). 게이트웨이가 MKS F5 절대 위치 지령으로 바꾼다: 카운트 = sign × (각도 − offset) × 감속비 × 16384 / 36000(0.01° 단위). J2는 CANopen CSP 목표 위치(같은 식, 1회전 10000 카운트 `잠정`)이고 게이트웨이가 속도·가속을 제한해 10 ms마다 옮긴다([전장 아키텍처](electrical-architecture.md) 4.5절). 감속비 J1 45, J2 250, J3 45, J4 45, J5 45, J6 20, sign 모두 +1, offset 0 (`ORC_JOINT_*`, `잠정`, J 시험에서 확정), 모터 속도는 [팔 사양](robot-arm-spec.md) 관절 속도에서 계산(`잠정`, F4 미선정).
- **휠 부호**: 코어의 휠 ERPM은 전진 + (좌우 같음)이다. 게이트웨이가 오른쪽 3개에 −1을 곱해 VESC로 보낸다(`ORC_WHEEL_SIGN`, 거울 배치). 피드백은 거꾸로 바꿔 ROS 휠 속도로 보낸다.
- **팔 브레이크 순서 (D9)**: 켤 때는 DRV_EN 뒤 100 ms에 브레이크 해제. 끌 때는 브레이크 체결 뒤 60 ms 동안 DRV_EN 유지(체결 50 ms보다 길게).
- **송신 일정** (`orc_gw_schedule`): 10 ms를 10칸으로 나눠 드라이버 버스마다 1 ms에 1프레임만 보낸다. 0~5칸 VESC j와 MKS j(1칸은 J2 CANopen: NMT·SDO·RPDO1), SBC 버스에는 0칸 `MCU_JOINT_A`, 1칸 `MCU_JOINT_B`, 2칸 `MCU_WHEEL_A`, 3칸 `MCU_WHEEL_B`, 4칸 `MCU_DRIVER`. 6칸 하트비트와 MCU_STATUS(20 ms), 7칸 TOOL_CMD(20 ms), 8칸 스냅숏(100 ms)과 팔 버스 MCU CANopen 하트비트(20 ms), 9칸 팔 버스 SYNC(10 ms)와 기록(A+B). FDCAN 송신 버퍼 3개가 넘치지 않는다.
- **SBC 상태 머신과의 관계**: SBC `state_machine.py`의 BOOT·IDLE·DRIVE·ARM_WORK·SAFE_STOP·ESTOP·FAULT는 MCU의 INOPERABLE·READY·DRIVE·ARM·SAFE_STOP_CAT1·SAFE_STOP_CAT1(사슬 열림)·FAULT에 대응한다. ARM_STOW, TOOL_CHANGE, CHARGING은 SBC 쪽에만 있다. MCU에서는 각각 ARM, INOPERABLE, INOPERABLE이다.

## 7. 기록 (G12)

| 항목 | 내용 |
|---|---|
| 사건 링 | 128개. 전이, 고장, 거부된 요청, 워치독, 부팅 |
| 스냅숏 링 | 64개. 1 s마다. 스냅숏이 고장 기록을 밀어내지 않게 나눴다 |
| 항목 (16 B) | 부팅 뒤 ms, 순번, 종류, 부팅 번호, 상태, 원인, 세부(노드·레일·센서 번호), 최고 온도 °C, 버스 전압 0.01 V, 버스 전류 0.1 A, CRC-8 |
| 재시작 | `.noinit` RAM. 매직·버전·범위 확인 후 항목마다 CRC를 보고 깨진 항목만 버린다. 부팅 번호 +1 |
| SBC로 전송 | 새 사건마다 `MCU_LOG_A` + `MCU_LOG_B`. `SBC_LOG_REQ`로 순번부터 다시 받기. 10 Hz `MCU_SNAPSHOT` |
| 벽시계 시각 | MCU에는 없다. SBC가 받은 시각과 부팅 번호로 맞춰 디스크에 쓴다(G12 SBC 쪽 일) |

시험: `test_log_ring_and_restore`(덮어쓰기 순서, 깨진 항목 제거, 재시작 유지), `test_log_records_g12_fields`(링크 끊김 기록에 전압 37.00 V, 전류 23.4 A, 온도 61 °C, 시각이 들어감, 200 s 스냅숏 뒤에도 사건 유지).

## 8. CAN (F6)

**DBC 변경**

- `orchard.dbc`: 주기 프레임은 바꾸지 않았다. `SAFETY_HEARTBEAT.robot_state` 값 표를 MCU 상태 8개로 바꾸고, `fault_flags` 비트 뜻과 `crc8` 규칙을 `CM_`로 적었다. 기존 `test_can_bus.py` 43개는 그대로 통과한다.
- `orchard_sbc.dbc` (새 파일): SBC↔MCU 링크 9개 메시지. `SBC_HEARTBEAT`, `SBC_OP_DRIVE`, `SBC_OP_ARM_A`, `SBC_OP_ARM_B`, `SBC_LOG_REQ`(SBC → MCU), `MCU_STATUS`, `MCU_SNAPSHOT`, `MCU_LOG_A`, `MCU_LOG_B`(MCU → SBC). 별도 물리 버스라 별도 파일로 뒀다. 같은 파일에 넣으면 단일 버스 부하 합에 섞인다.
- `orchard_sbc.dbc` (2026-11-18): `MCU_STATUS`에 `arm_rail_ok`(bit 44, 24V_A 감지), `arm_dcdc_en`(bit 45, MCU 쪽 팔 DC-DC 켬)을 더하고 `cause` 값 표에 35 `ARM_RAIL_COLLAPSE`를 더했다. 바이트 5 위 4비트라 길이·주기·부하는 그대로다. `orchard.dbc`는 `SAFETY_HEARTBEAT.fault_flags` 설명만 고쳤다(bit3 전기에 24V_A 붕괴 포함). 펌웨어 `orc_enc_mcu_status`, `ros/orchard_hw` `McuStatus.flags2`, 기준 벡터(`make_golden.py`)를 같이 고쳤다. colcon test 23개 통과.
- `orchard_sbc.dbc` 0.2 (2026-11-08): MCU → SBC 피드백 5개를 더했다. `MCU_JOINT_A/B` (관절 위치 0.01°), `MCU_WHEEL_A/B` (휠 속도 0.001 rad/s), `MCU_DRIVER` (드라이버별 끊김·고장 비트, 최고 FET 온도와 번호, 팔 지령 거부 수). 모두 100 Hz, E2E. SBC 하드웨어 인터페이스(`ros/orchard_hw`)가 관절·휠 상태와 드라이버 오류를 받는 데 필요했다. 이제 14개 메시지다.
- 펌웨어 메시지 표(`orc_msg_table`, 57개)는 pytest가 두 DBC와 ID, 확장 여부, DLC, 송신 노드를 대조한다. 펌웨어가 인코딩한 프레임은 cantools로 풀어 값과 CRC를 확인하고, cantools가 인코딩한 프레임은 펌웨어 디코더로 풀어 확인한다(14종). MCU가 받는 DBC 메시지 중 처리하지 않는 것은 `IMU_GYRO`뿐이다(기울기는 가속도로 판정).

**부하** (1 Mbit/s, 최악 비트 스터핑, `orchard_rover.can_bus` 공식)

| 배치 | 부하 | 기준 40 % | 비고 |
|---|---:|---|---|
| 단일 버스 (게이트 값) | 39.53 % | 통과, 여유 0.47 % | 2026-11-13 J2 CANopen (이전 38.95 %) |
| 단일 버스 + SBC 링크 | 53.07 % | **초과** | SBC 링크를 같은 버스에 두면 안 되는 근거 (피드백 추가 전 46.31 %) |
| FDCAN1 차체 | 21.09 % | 통과 | VESC, 전원 보드, IMU, 하트비트 |
| FDCAN2 팔 | 18.92 % | 통과 | MKS 5, J2 CANopen, 툴, 하트비트 |
| FDCAN3 SBC | 14.11 % | 통과 | 기록 덤프 100 Hz 최악, 게이트웨이 피드백 5개 100 Hz(+6.75 %) 포함. `orchard_rover.can_bus.sbc_bus_load_percent()` |
| 단일 버스, MKS F5 응답이 남을 때 | 43.78 % | 초과 | 분할하면 팔 버스 23.2 % |
| 단일 버스, 출력단 엔코더 CAN 100 Hz | 47.63 % | 초과 | 분할하면 팔 버스 27.0 % |

### 8.1 SBC 게이트웨이 (`orc_gateway.c`)

SBC는 관절·휠 드라이버와 직접 통신하지 않는다(`잠정`, 2026-11-08 결정. [SW 구조](software-architecture.md) 6절, [SBC 선정](sbc-selection.md) 7절과 같음). 게이트웨이는 이식형 코어에 있어 호스트에서 시험한다. Zephyr 앱(`main.c`)은 프레임을 넘기고 받은 송신 목록을 FDCAN에 쓸 뿐이다.

| 방향 | 처리 | 시험 |
|---|---|---|
| SBC → 코어 | `SBC_HEARTBEAT`, `SBC_OP_DRIVE`, `SBC_OP_ARM_A/B`: E2E(CRC, 카운터 변화) 확인 → `orc_rx`, `orc_rx_operator`, `orc_rx_arm_cmd`. 팔은 A 다음 B가 와야 한 지령. `SBC_LOG_REQ`는 앱이 처리 | `test_gateway_arm_forwarding` (CRC 오류·B 단독 무시, SF-07 거부 시 이전 목표 유지) |
| 코어 → 드라이버 | 상태가 허가한 출력만 나간다. 팔 TRACK·RAMP는 MKS F5(사양 속도 × 감속 비율), HOLD는 F6 속도 0, OFF는 프레임 없음. J2는 CANopen: RPDO1 제어워드(CiA 402 enable 순서, OFF면 shutdown·고장 리셋) + CSP 목표(같은 속도 × 비율, 가속 제한, HOLD면 고정), SYNC 10 ms, MCU 하트비트 20 ms. 휠은 SET_RPM(오른쪽 부호 반전) 또는 제동 중 SET_CURRENT_BRAKE | `test_gateway_arm_forwarding` (부호 −1 관절 → 모터 카운트 −, STOP 뒤 F5 없음), `test_gateway_drive_forwarding` (전진: 왼쪽 +, 오른쪽 − ERPM, 데드맨 놓음 → 0, SBC 프레임 끊김 → 제동 프레임 56 ms) |
| 드라이버 → SBC | `MCU_JOINT_*` (코어 입력 관절각, ROS 부호), `MCU_WHEEL_*` (VESC ERPM → 휠 mrad/s, ROS 부호), `MCU_DRIVER` (수신원 신선도 = 코어 G3 판정과 같은 50 ms, 드라이버 고장 비트, 최고 FET 온도, `arm_cmd_rejects`) | `test_gateway_driver_status`, `test_gateway_conversions` |
| J2 CANopen | 부트업 → SDO 23개 → NMT start, TPDO1 → 관절 1 각도·신선도, EMCY·상태워드 고장·enable 시간 초과·SDO 실패 → `driver_fault_mask` 비트 1 | `test_gateway_j2_canopen` (모형 CiA 402 노드: 설정 순서, 1 ms 1프레임, enable 19 ms, 속도·가속 제한과 정확한 도착, 고장 → 정지 6 ms, TPDO 끊김 → CAT0 45 ms, 재부팅 → 재설정, SDO 중단·무응답 → 설정 고장) |

**추가 지연** (호스트, 도착 위상 10가지 중 최악): SBC 팔 지령 → MKS 프레임 10 ms, SBC 주행 지령 → 첫 VESC 프레임 5 ms(6휠 모두는 칸 구조상 11 ms 이하), 드라이버 피드백 → `MCU_JOINT` 10 ms. 한계는 100 Hz 한 주기 + 1 ms(11 ms, `[FW]`). 여기에 SBC 프레임 송신 약 0.3 ms가 더해진다.

**요구값 대조**: S19 비상정지와 G11 하드웨어 경로(수신기 안전 출력)는 SBC·MCU·CAN을 지나지 않아 영향이 없다. G11 소프트웨어 경로는 판정 기준이 `수신 시각 − op_age`라 SBC 전달 지연을 이미 포함한다(3절, SBC는 `op_age` 40 ms 미만을 지켜야 함). G3는 SBC 하트비트 60 ms 판정이 그대로다. 드라이버 끊김 때 MCU는 50 ms에 직접 정지하고, SBC 쪽 `read()` ERROR는 그 뒤 최악 약 20 ms다.

**제안**: 펌웨어는 처음부터 3버스(차체, 팔, SBC)로 쓴다. 단일 버스는 여유가 1 %라 F4(드라이버 응답 끄기 확인), D10(출력단 엔코더) 중 하나만 바뀌어도 넘는다. 분할하면 둘 다 들어간다. 게이트 값(F6-busload)은 더 불리한 단일 버스 값으로 그대로 둔다.

## 9. 호스트에서 확인한 것과 실물이 필요한 것

| 항목 | 호스트 (지금) | 실물 필요 (J7, P3) |
|---|---|---|
| 상태 전이, 요청 규칙, 보호 조건 | 전이 표 전수, 요청 엣지, 재연결 불가 | SBC·조작기 연동 |
| G11 링크 끊김 | 판정 60 ms, 전기 제동 지령 61 ms | 송신기 차단 10회, 수신기 안전 출력 시간, 브레이크 체결 시간 (J7-02) |
| G3 통신 끊김 | 수신원 16개 각각 50~90 ms | CAN 선 분리, SBC 프로세스 종료 (J7-03) |
| 워치독 | KW 펄스 정지, IWDG 중단, 기록 | KW 릴레이 개방 시간, 펌웨어 정지 주입, 펄스 고착 (J7-03) |
| 제어 주기 지터 1 ms 이하 (G3) | 측정 불가. 1 ms 주기 감시(5 ms 초과 시 FAULT)만 있음 | 로직 분석기로 KW 핀과 CAN 송신 지터 측정 |
| 잔류 전압, K1 용착 | 판정 시간과 정상 방전 구분 | 분압기 보정, 실제 방전 곡선 (J7-01) |
| SF-05 기울기 | 각도 계산, 지속, 접기 전용 | IMU 보정, 경사대 ±1° (J7-05) |
| SF-10 위치 신뢰 | 입력이 거짓이면 1 ms 정지 | **출력단 엔코더(D10) 미연결**. 지금은 "관절 드라이버 6개 보고 중"을 신뢰로 쓰고, 운반 자세는 모터 쪽 각도 T3 ±2°로 본다. J2 DMA882-CAN은 개루프라 보고 값이 스텝 수다 |
| G12 기록 | 링, CRC, 재시작 유지, 필드 | SBC 디스크 저장, 시각 맞춤, 원격 접속 인증(G12 `검토`) |
| CAN 코덱 | DBC 양방향 대조, MKS·VESC 예제 프레임, CANopen NMT·SDO·PDO 바이트 | 실제 MKS·VESC 펌웨어 버전 확인 (F4, F5), DMA882-CAN의 CSP·PDO 매핑·옵션 코드 지원 (EDS), 프레임 오류율 0.01 % (F6 `측정`) |
| Zephyr 앱 | `west build` 성공 | 보드 실행, FDCAN 3개 동시 1 Mbit/s, ADC 변환 시간, IWDG 리셋 |

## 10. 실행

```
# 호스트 시험 (WSL 또는 Linux)
make -C firmware/tests run
# pytest (Windows에서 WSL gcc를 자동 사용, 컴파일러가 없으면 건너뜀)
.venv/Scripts/python.exe -m pytest tests/test_firmware_core.py
# Zephyr 빌드 (WSL). 보드는 -b 로 고른다
source ~/zephyrproject/.venv/bin/activate && cd ~/zephyrproject
west build -p always -b nucleo_g474re -d ~/orchard_fw_build /mnt/d/orchard-rover/firmware/app   # 1단계 시험대
west build -p always -b orchard_mcb -d ~/orchard_mcb_build /mnt/d/orchard-rover/firmware/app     # 실보드 MCB
# pytest에서 west build까지 (두 보드 다): ORC_WEST_BUILD=1
```

**보드 선택 (2026-11-18)**: `firmware/app/CMakeLists.txt`가 `BOARD_ROOT`에 `firmware/`를 더해 저장소 안 보드 정의 `firmware/boards/orchard/orchard_mcb/`(board.yml, dts, Kconfig, defconfig)를 찾는다. Zephyr가 `app/boards/<보드>.overlay`, `.conf`를 자동으로 붙인다.

| 보드 | 하드웨어 정의 | 앱 핀 (`zephyr,user`) | 다른 점 |
|---|---|---|---|
| `nucleo_g474re` | Zephyr 기본 | `app/boards/nucleo_g474re.overlay` | 1단계 시험대. 레일 7개를 내부 ADC로, SR·K1을 GPIO로 매 주기 읽는다. 핀은 MCB와 다르다 |
| `orchard_mcb` | `firmware/boards/orchard/orchard_mcb/orchard_mcb.dts`: HSE 8 MHz → 170 MHz, FDCAN1 팔(PA11/12), FDCAN2 차체(PB12/13), FDCAN3 SBC(PA8/PA15), I2C3(PC8/9)의 PSB 장치(TCA9535 0x20, INA228 0x40, ADS1115 0x48·0x49·0x4A), TIM3 PWM(PC6), USART1(PA9/10), IWDG | `app/boards/orchard_mcb.overlay`, `orchard_mcb.conf`(I2C, PWM, SENSOR) | 버스 배정이 시험대와 반대라 `can-chassis/can-arm/can-sbc`로 고른다. SR·K1·레일·팩 전압·버스 전류는 PSB I2C라 별도 `psb` 스레드가 읽는다(1 ms 주기는 I2C를 기다리지 않음, ADC 감시 50 ms). 완전한 PSB 읽기가 `ORC_SRC_POWER_HB`, 팩 전압 읽기가 `ORC_SRC_POWER_BUS`. KW는 WDI(PC7) 토글 + 펄스가 도는 동안만 1 kHz 펌프(PC6). 24V_A 감지 PB4, DC-DC EN PC15 |

MCB 오버레이의 MCU 핀은 `tests/test_firmware_core.py::test_mcb_overlay_matches_board_pins`가 회로 정의(`boards/mcu_can.py` U3 핀 넷)와 대조한다.

```

```

## 11. 가정값

| 값 | 출처 | 상태 |
|---|---|---|
| G11 200 ms, G3 100 ms, S19 0.5 s / 0.2 s | `design-targets-qa.md`, 2026-11-06 결정 | `확정` |
| 범주 1 지연 0.25 s, 잔류 전압 판정 50 ms / 1.0 s, 5 V | [안전 회로](safety-circuit.md) 2, 5, 9절 | `잠정` |
| 링크 판정 60 ms | 수신기 요구값과 같게 (안전 회로 9절 2번) | `잠정` |
| 수신 판정 50~90 ms, 범주 1 감속 190 ms, DRV_EN 유지 60 ms, 브레이크 해제 지연 100 ms | 이 문서 | `잠정` |
| 저전압 30 V 100 ms, 과전압 48 V, 기울기 13/15/18° 200 ms | [안전 기능 명세](safety-functions.md) 제안값 | `잠정` |
| 과전류 150 A, 온도 FET 85 °C·모터 100 °C·배터리 55 °C·함 60 °C·툴 70 °C, 디바운스 20/50 ms | 내 선택 | `잠정` |
| 극쌍 4, VESC 제동 전류 20 A, 분압비 1:11·1:16, 핀 배치 | 미선정 부품. `nucleo_g474re` 시험 배치 | `잠정` |
| STM32G474 FDCAN 3개 | Zephyr `stm32g473.dtsi`에 fdcan1~3 있음, 빌드로 확인 | 빌드 확인, F3 미결정 |

## 12. 남은 일

1. F7 보드: 보드 정의 `orchard_mcb`와 오버레이를 만들었다(2026-11-18, 빌드만). 남은 것: (a) ~~SF-11 피드백 입력 없음~~ **2026-11-23 해결**: MCB에 TCA9538 (I2C3 0x70) 을 더해 경광등·부저 FET 드레인을 100k/15k로 되읽는다. 앱이 패턴을 내고 (`orc_indicator_drive`) 코어 모듈 `orc_indicator` 가 지령과 되읽기를 비교해 100 ms 어긋나면 표시 고장을 잠근다 (호스트 시험 `test_sf11_indicator`). (b) ~~앱 미사용 핀~~ **2026-11-23 연결**: 경광등·부저 PB10/PB11, LED PC13 (1 Hz 깜박임)·PC14 (고장), KW_MON PB14 (시동 점검 + 펌프와 어긋나면 기록, 펌프 꺼짐인데 코일 켜짐이면 재ENABLE 금지), V24_MON·V5_MON (voltage-divider 센서, 시동 점검 20~28 V·4.6~5.4 V), IMU ISM330DHCX SPI1 50 Hz 폴링 → `ORC_SRC_IMU` 신선도 (축 방향 `잠정`, M-W8). 네 빌드 (MCB·NUCLEO × 1·2차) 경고 0. (c) INA228 션트 값 250 µΩ, ADS1115 분압비, FDCAN 비트 타이밍은 보드에서 확인. (d) CubeMX AF 대조.
2. D10 출력단 엔코더 입력을 `position_trust_ok`, `arm_stowed`에 연결.
3. SBC 쪽: `orchard_sbc.dbc` 송수신은 `ros/orchard_hw`에 구현했다(2026-11-08). 남은 것: `teleop_bridge`가 조작 패킷 도착 후 10 ms 안에 GPIO에 써서 op_age 40 ms 미만 보장, 기록 디스크 저장과 시각 맞춤.
6. 게이트웨이: VESC 고장은 아직 휠별이 아니다(`driver_fault_mask` 비트 6 하나, `MCU_DRIVER.wheel_fault`는 6개 모두 표시). F5 선정 뒤 휠별로 나눈다.
4. 보드에서 J7-02, J7-03과 지터 측정.
5. F4, F5 선정 뒤 MKS·VESC 프레임과 감속비, 극쌍을 다시 확인.

## 13. 빌드 단계와 1차 예초 장치 (2026-11-19 범위 변경)

**단계 선택**: `firmware/app/Kconfig`의 `CONFIG_ORC_PHASE` (기본 1)가 `-DORC_PHASE`로 코어에 간다(`orc_config.h`). 호스트 시험은 같은 소스를 두 번 빌드한다(`firmware/tests/Makefile`: `test_core` = 2차, `test_core_p1` = 1차).

```
west build -p always -b orchard_mcb -d ~/orchard_mcb_build /mnt/d/orchard-rover/firmware/app                              # 1차 (기본)
west build -p always -b orchard_mcb -d ~/orchard_mcb_p2_build /mnt/d/orchard-rover/firmware/app -- -DCONFIG_ORC_PHASE=2  # 2차 팔
```

| 항목 | 1차 (`ORC_PHASE=1`) | 2차 |
|---|---|---|
| 상태 | 8 WEED 추가 (READY ↔ WEED, WEED → 정지·고장). ARM·TOOL 요청은 보호 조건 9로 거부 | 지금과 같음. WEED 요청 거부 |
| 팔 노드 (MKS, J2 CANopen, 툴 노드) | 수신원 감시 안 함, 프레임 안 보냄 (NMT 리셋도 없음), 위치 신뢰·운반 자세 판정 안 함 | 지금과 같음 |
| 24V_A 붕괴 감시, MCU 쪽 팔 DC-DC EN | 끔 (감지가 늘 "없음"이어도 고장 아님), EN 늘 꺼짐 | 지금과 같음 |
| 팔 포트 (FDCAN1 MCB) | 툴 버스: 1칸 슬라이드 CANopen, 0칸 헤드 VESC (KHD 닫힘 동안), 8칸 MCU CANopen 하트비트, 9칸 SYNC | 팔 버스 |
| SBC 링크 | `SBC_OP_WEED` 수신, `MCU_WEEDER` 20 ms (0칸), `MCU_JOINT_*` 안 보냄 | 지금과 같음 |
| 순찰 (DRIVE) | 슬라이드 홈 스위치(운반 자세) 필수, 헤드 전원·회전 없을 것, 1 m/s | 팔 운반 자세 필수 |
| 수신원 (G3) | SBC, 전원, IMU, VESC 6, 슬라이드(DRIVE·WEED), 헤드(WEED, KHD 닫고 1.5 s 뒤부터) | MKS 6, 툴 포함 16개 |

**예초 상태 머신** (`orc_safety.c` `weeder_outputs`, 모드 OFF / PATROL / WEED):

| WEED 안 조건 | 슬라이드 | 헤드 | TOOL_EN (KHD) |
|---|---|---|---|
| 원점 모름 | HOMING: 50 mm/s로 안쪽으로, 홈 스위치에서 게이트웨이가 450 mm로 영점. 15 s 넘으면 FAULT (WEEDER_FAULT 3) | 제동 | 닫음 (VESC 부팅) |
| 링크·누름 유지(`tool_hold`)·예초 지령·VESC 부팅 1.5 s·헤드 보고 중 하나라도 없음 | PARK: 450 mm (홈) | 제동 | 링크가 있고 스윙이 제자리면 닫음 |
| 위가 모두 있음 | TRACK: 조작자 목표 (열 선 900, 바깥 띠 550) | 지령 rpm (기본 4,000, 최대 5,000) | 닫음 |
| 촉수 열림 | DODGE: 목표 − 305 mm. 촉수가 풀린 뒤 775 mm(촉수 앞섬 550 − 밑동 80 + 305) 주행하면 TRACK | 계속 회전 | 닫음 |
| WEED 밖 (READY, DRIVE, 정지, 고장) | OFF (브레이크) | 제동 | 헤드가 도는 동안 최대 2 s 닫아 제동, 그 뒤 열림 |

- 제초 중 주행은 0.25 m/s 상한(빠른 쪽 바퀴 기준), 후진 금지(촉수가 앞만 본다). 스윙 트립 → SAFE_STOP_CAT1 (SWING_TRIP), 15° 초과·IMU 고장 → CAT1. 슬라이드 드라이버 고장 → FAULT (WEEDER_FAULT 1), 헤드 FET·모터 과열 → FAULT (OVERTEMP 15, 16).
- WEED → READY(IDLE)는 휠·슬라이드 정지, 홈 스위치, 헤드 정지일 때만 받는다(보호 조건 10). 순서: 헤드 스위치를 놓음 → 헤드 제동·슬라이드 주차 → IDLE. READY가 되면 KHD가 바로 열린다. WEED 안에서는 헤드가 서 있어도 KHD를 닫아 둔다(다시 누를 때 VESC 재부팅 1.5 s를 피함).
- 헤드 VESC가 조용하면(KHD 열림, 끊김) 게이트웨이는 마지막 회전수를 3 s 유지한 뒤 0으로 본다(관성 정지 가정). 그래서 안전 정지 시간 초과(3 s, FAULT)에는 헤드를 넣지 않고 슬라이드·휠만 본다. `stop_complete`에는 헤드 정지와 KHD 열림이 들어간다.

**호스트 시험 결과** (gcc 13.3, ASan·UBSan, WSL, 2026-11-20): 2차 40개 시험·검사 2,400개 실패 0 (지금까지와 같음). 1차 13개 시험·검사 13,995개 실패 0. 주요 시간:

| 항목 | 요구 | 결과 |
|---|---:|---:|
| 링크 끊김 → 전기 제동 지령 / 스프링 체결 (1차) | 200 ms | 61 / 155 ms |
| 내부 통신 끊김 최악 (1차 12개 수신원) | 100 ms | 60 ms |
| 누름 해제 → 헤드 제동 지령 / 헤드 정지 | 200 ms / 3 s | 16 ms / 0.52 s |
| 링크 끊김 → 헤드 제동 지령 / 헤드 정지 | 200 ms / 3 s | 61 ms / 0.72 s |
| 스윙 트립 → 슬라이드 유지 + 헤드 제동 / 헤드 정지 | 100 ms / 3 s | 1 ms / 0.66 s |
| 비상정지 (KT 개방) → 헤드 관성 정지 (감속 1,500 rpm/s 가정) | 3 s | 2.67 s |
| 촉수 → 비킴 305 mm 완료 (감지 50 ms 포함, 0.25 m/s) | 0.98 s | 0.64 s. 헤드-밑동 최소 거리 305 mm (접촉 255), 되돌림 778 mm 뒤 |
| 슬라이드 홈 이탈 → 주행 지령 0 (순찰) | 100 ms | 1 ms |
| 슬라이드 드라이버 고장 / 헤드 과열 → 정지 | 100 ms | 1 / 51 ms |

게이트웨이 시험(`test_p1_gateway_weeder`): 슬라이드 SDO 33개(TPDO2 0x60FD 매핑, SF-16 전류 제한·따라오기 오차 4개 포함), 툴 버스 1 ms 1프레임, CSP 세트포인트 최고 1,142 카운트/10 ms(0.8 m/s, ZLW 70 mm/rev. 2026-11-24 이전 60 mm/rev 1,333)와 가속 50 카운트/10 ms²(3 m/s²) 안, 홈 스위치에서 450 mm 영점, TPDO2 끊기면 촉수·스윙 트립·홈 아님, 드라이버 재부팅 → 재설정·재원점, `MCU_WEEDER` 50 Hz, 헤드 프레임 100 Hz(KHD 닫힘 동안만).

SF-16 슬라이드 힘 제한 (2026-11-24): SDO 0x6075 5000 mA·0x6073 450 ‰ (추력 92.9 N), 0x6065 20 mm·0x6066 20 ms. MCU 는 TPDO1 마다 실제 위치를 최근 세트포인트 3개 (TPDO 지연 0~2 주기) 와 비교해 20 mm 넘는 상태가 50 ms 이어지거나 원점 뒤 위치가 450~950 ± 10 mm 밖이면 `ORC_J2F_FOLLOW` 를 래치한다 → `slide_fault` → `ORC_C_WEEDER_FAULT` → SR → KT. 드라이버 재부팅 (KT 로 36V_T 를 다시 켬) 때만 풀린다. 시험: 캐리지를 붙잡고 300 mm 지령 → 100~200 ms 안 고장, 놓아도 유지, 재부팅 뒤 풀림.

**west build** (Zephyr 4.5.0, SDK 1.0.1, 경고 0): `nucleo_g474re` 1차 FLASH 64,388 B (12.28 %), RAM 21,668 B. `orchard_mcb` 1차 FLASH 85,088 B (16.23 %), RAM 30,628 B (23.37 %). `orchard_mcb` 2차 FLASH 84,624 B, RAM 30,756 B. 보드 실행은 없다.

**pytest**: `tests/test_firmware_core.py`가 두 빌드를 모두 돌린다(1차 시간 요구값 표 `REQUIRED_LIMITS_P1`). `ORC_WEST_BUILD=1`이면 위 세 빌드.
