# 구매품 후보 조사 (WBS C3, C9, E2, F4, F5, E3, D1)

**상태: 조사 초안 (2026-11-06).** 견적이 아니고 웹 판매 페이지 값이다. 주문, 계정 생성, 개인정보 입력은 하지 않았다.

## 읽는 법

- `확정`: 데이터시트나 판매 페이지에서 직접 본 값이다.
- `잠정`: 추정값이거나, 검색 요약에서만 봤거나, 판매처끼리 값이 다르다.
- 합격 표시: ○ 통과, × 미달, ? 확인 못 함.
- 환율은 1 USD = 1,400원, 1 GBP = 1,850원, 1 EUR = 1,600원으로 잡았다 (`잠정`).
- 가격은 제품가만 넣었다. 배송비, 관세, 부가세는 별도다. 해외 직구는 대략 +10~20 %로 본다 (`잠정`).
- 기준 사양은 `docs/rocker-bogie-suspension.md`, `docs/braking-decision.md`, `docs/robot-arm-spec.md`, `docs/design-targets-qa.md`에서 가져왔다.

## 1. 허브 모터 ×6 (C3)

기준: 10", 36 V, 약 350 W, 휠당 허용 하중 2,200 N 이상, 고정축 Ø16·플랫 14 이상, 프리휠 없음, 15° 등판 휠당 약 6.5 N·m, 1 m/s = 76 rpm, 휠당 질량 4 kg 가정, 브레이크 일체형이면 가점.

| 항목 | A. ZLTECH ZLLG10ASM800-R V2.0 | B. DMKE DSL100-36300 | C. ATO-105-10 |
|---|---|---|---|
| 출처 | [made-in-china (ZLTECH 공식 매장)](https://zltech-hubmotor.en.made-in-china.com/product/FOoAPVadEIcn/China-10inch-48V-800W-40n-M-300kg-Load-150rpm-Low-Speed-High-Precision-Single-Shaft-Zltech-Brushless-DC-Hub-Servo-Motor-with-Encoder-for-Robot-and-Agv.html) | [bestsuppliers](https://www.bestsuppliers.com/products/aijuocuq83ll/dmke-10-inch-380w-hub-motor-36v-30nm-4096-encoder-brushless-36v-electric-scooter-wheel-hub-motor-for) | [ATO](https://www.ato.com/10-inch-hub-motor) |
| 종류 | 로봇용 서보 허브, 4096 자기 엔코더 `확정` | 로봇용 서보 허브, 엔코더 내장 `확정` | 전기자전거용 기어리스 허브 `확정` |
| 전압·출력 | 48 V, 800 W `확정` | 표 48 V, 제목 36 V, 380 W `잠정` | 36/48 V, 350 W `확정` |
| 토크 | 정격 20 N·m (제목 40) `잠정` | 정격 30, 첨두 50 N·m `잠정` | 최대 30 N·m `확정` |
| 속도 | 정격 150 rpm @48 V `확정` (36 V면 약 112 rpm, `잠정`) | 최대 250 rpm `확정` | 25 km/h `확정` |
| 허용 하중 | 300 kg / 2 개 = 휠당 1,471 N `확정` | 게재 없음 | 게재 없음 |
| 축 | 단축, 지름 게재 없음 | 게재 없음 | 드롭아웃 119 mm `확정`, 지름 게재 없음 |
| 브레이크 | 이 품목엔 없음. 다른 ZLTECH 판매 글에 전기 브레이크 옵션 `잠정` | 게재 없음 | V/디스크 (기계식) `확정` |
| 질량 | 10 kg `확정` | 게재 없음 | 4 kg `확정` |
| 방수 | IP65 `확정` | IP65 `확정` | 게재 없음 |
| 단가 | US$235 → 약 33만 원 `확정` | US$350 (2 개 이상) → 약 49만 원 `확정` | US$438.54 → 약 61만 원 `확정` |
| 하중 2,200 N | × (1,471 N, 0.67배) | ? | ? |
| 축 Ø16·플랫 14 | ? | ? | ? |
| 프리휠 없음 | ○ (직결 서보) `잠정` | ○ (직결 서보) `잠정` | ? ("Drive and freewheel" 표기, 뜻 불명) |
| 15° 토크 6.5 N·m | ○ | ○ | ○ |
| 76 rpm | ○ | ○ | ○ |
| 질량 4 kg | × (10 kg) | ? | ○ |
| 브레이크 일체형 | ? | ? | × |

**판정: 기준을 모두 맞추는 후보가 없다.** 막는 사양은 두 가지다.

1. **휠 허용 하중 2,200 N.** 정격을 밝힌 10" 허브 모터는 ZLTECH 하나였고 휠당 1,471 N이다. 이 값으로 휠 안전율을 다시 내면 2.04 × 0.67 ≈ 1.37이다 (손계산, `잠정`). Q4 기준 2.0에 미달이다.
2. **축 치수.** 세 후보 모두 축 지름과 플랫 폭을 게재하지 않았다. 판매처에 도면을 받아야 한다.

그 밖의 문제:

- ZLTECH는 10 kg라 휠당 4 kg 가정보다 6 kg 무겁다. 6 휠이면 +36 kg이다. 94 kg 계산이 다시 바뀐다.
- 브레이크 일체형 10" 허브 모터는 찾지 못했다. 외장 브레이크(2절)를 전제로 한다.
- 일반 스쿠터용 10" 36 V 350 W 허브는 값이 싸지만 하중, 축, 프리휠을 적은 판매 글이 없었다.

**추천 (잠정):** 주문 전에 DMKE와 ZLTECH에 견적을 요청한다. 요청 항목은 36 V 권선, 휠당 정격 하중, 축 도면(지름·플랫·길이), 질량, 전기 브레이크 옵션과 토크다. 하중 기준을 못 맞추면 판단은 사용자 몫이다 (13절 질문 1).

## 2. 스프링 체결형 브레이크 ×6 (C9)

기준: 휠당 정적 15 N·m (11~15.5 논의), 코일 24 V, 질량 약 1 kg 가정, 체결 시간 약 0.17 s 이내, 허브 축이나 림에 장착.

| 항목 | A. Matrix SMB130-RS | B. ATO-FBD-1-015 | C. Tianji DC24V 무여자 브레이크 |
|---|---|---|---|
| 출처 | [RS UK 1946347](https://uk.rs-online.com/web/p/electromagnetic-brakes/1946347) | [ATO](https://www.ato.com/electromagnetic-brake-15nm) | [Alibaba (Dongguan Taiji)](https://dgtaiji.en.alibaba.com/product/62376177866-909451313/DC24V_spring_applied_Electromagnetic_failure_power_brake_electric_magnetic_power_off_brake.html) |
| 토크 | 16 N·m (정격, 정적/동적 구분 없음) `확정` | 정적 15, 동적 10 N·m `확정` | 5.5~350 N·m 계열, 16 N·m 품번 미확인 `잠정` |
| 코일 | 24 V DC `확정`, 전력 미확인 | 24 V, 15 W `확정` | 24 V, 11~60 W `확정` |
| 치수 | 외경 102, 내경 43 mm `확정` | 외경 약 100, 구멍 15 mm `잠정` (표 기호 해석) | 미확인 |
| 질량 | 미확인 | 0.58 (단위 없음, kg로 봄) `잠정` | 3 kg (대형 기준) `잠정` |
| 체결 시간 | 미확인 | 미게재 (판매처가 시험값 없다고 함) `확정` | 미확인 |
| 단가 | £205.18 (1~4 개) → 약 38만 원 `확정` | US$179.69 + 15 N·m 옵션 $56.61 → 약 25~33만 원 `잠정` | US$26~198 범위 → 약 4~28만 원 `잠정` |
| 15 N·m | ○ (16, 여유 1.07) | 정적 ○ (15, 여유 1.00), 동적 × (10 < 11) | ? |
| 24 V | ○ | ○ | ○ |
| 질량 ≤ 1 kg | ? | ○ | ? |
| 0.17 s 체결 | ? | ? | ? |
| 6 개 예산 80만 원 | × (약 228만) | × (약 150~200만) | ? (약 25~170만) |

**판정:** 토크와 전압은 A가 맞는다. 체결 시간은 세 후보 모두 확인하지 못했다. ATO는 동적 토크 10 N·m라 브레이크만으로 비상정지할 때 최소값 11 N·m에 못 미친다. A와 B는 6 개면 80만 원을 크게 넘는다.

- ATO 페이지는 "전원 차단 시 체결"과 "전원 인가 시 체결"을 둘 다 적었다. 체결 논리를 판매처에 확인해야 한다.
- Matrix 내경 43 mm는 Ø16 축 위로 지날 수 있다. 회전부를 휠 허브에 물리는 브래킷이 필요하다 (C4 CAD).

**추천 (잠정):** 성능 기준은 Matrix SMB130-RS다. 데이터시트(정적·동적 토크, 체결 시간, 질량)를 받은 뒤 정한다. 예산을 지키려면 Tianji 같은 중국 제조사 16 N·m 품번 견적이 필요하다. 아니면 `braking-decision.md` 4절 대안 (μ 0.6, 4 휠)으로 개수를 줄인다.

## 3. 배터리 (E2)

기준: 36 V 10S 약 1 kWh (10S6P 21700 5 Ah 고방전), CAN BMS, 연속 110 A / 첨두 150 A, IP65.

| 항목 | A. 직접 조립: Samsung 50S ×60 + Daly 스마트 BMS CAN | B. Dan-Tech 10S6P 36 V 30 Ah 소프트팩 | C. 직접 조립: Molicel P50B ×60 |
|---|---|---|---|
| 출처 | [Samsung 50S 데이터시트 (imrbatteries)](https://www.imrbatteries.com/content/samsung_50S.pdf), [NKON 50S](https://www.nkon.nl/samsung-inr21700-50s-5000mah-35a-stock.html), [Daly 10S CAN (Newegg)](https://www.neweggbusiness.com/p/9B-3C6-03VM-027T0) | [Dan-Tech](https://shop.danenergy.com/products/li-ion-battery-softpack-10s6p-36v-30ah-100a) | [Molicel P50B TDS](https://www.fsaeonline.com/content/Molicel-TDS--INR-21700-P50B-80122.pdf), [18650batterystore](https://www.18650batterystore.com/products/molicel-21700-p50b-5000mah-50a-battery) |
| 셀 | 5,000 mAh `확정`, 연속 25~45 A (판매처마다 다름) `잠정` | Samsung 50S, 10S6P `잠정` (검색 요약) | 5,000 mAh, 연속 60 A `잠정` |
| 에너지 | 10S6P, 약 1,080 Wh (공칭 3.6 V) `잠정` | 30 Ah, 약 1,080 Wh `잠정` | 약 1,080 Wh `잠정` |
| 셀당 전류 | 110 A / 6 = 18.3 A, 150 A / 6 = 25 A | 같음 | 같음 |
| BMS | Daly 10S CAN은 40 A 품번만 확인. 100 A·150 A 10S CAN 품번 미확인 `잠정` | 연속 100 A `잠정`, CAN 미확인 | A와 같음 |
| IP65 | 함체 따로 (미선정) | 소프트팩, 방수 없음 `잠정` | 함체 따로 |
| 단가 | 셀 60 × 약 US$7 = 약 59만 원, BMS 약 10만, 충전기·함체·조립 약 25만 → 합 약 94만 원 `잠정` | €696 → 약 111만 원 `잠정` | 셀 60 × US$9.99 = 약 84만 원 + 나머지 약 35만 → 약 119만 원 `잠정` |
| 1 kWh | ○ | ○ | ○ |
| 연속 110 A | 셀 ○ (25 A 기준 여유 1.36), BMS ? | × (100 A) | 셀 ○, BMS ? |
| 첨두 150 A | 셀 25 A 기준 여유 1.00, BMS ? | ? | 셀 ○ |
| CAN | ? (10S 100 A 이상 CAN 품번 미확인) | ? | ? |
| IP65 | 함체에 달림 | × | 함체에 달림 |
| 예산 80만 원 | × (약 94만) | × (약 111만 + 운송) | × |

**판정:** 기준을 다 맞춘 완제품은 찾지 못했다. 막는 사양은 CAN을 가진 10S 150 A급 BMS다.

- Samsung 50S 연속 전류는 판매처가 25 A, 35 A, 45 A로 다르게 적었다. 데이터시트 원문을 열지 못했다. 25 A가 맞으면 첨두 150 A에서 여유가 없다.
- 리튬 셀과 팩은 항공 위험물이다. 해외 직구 운송이 막히는 경우가 많다. 셀은 국내 유통처에서 사는 것을 전제로 한다 (`잠정`).
- Dan-Tech는 독일 업체다. 한국 운송 가능 여부를 확인하지 못했다.

**추천 (잠정):** A안. 셀은 국내에서 산다. BMS는 Daly 또는 JK의 10S 150 A CAN 품번을 따로 확인한다. 조립은 국내 팩 업체에 맡긴다. 견적을 받으면 80만 원 안에 드는지 다시 본다.

## 4. J2 드라이버 (F4)

기준: 57 mm NEMA23 3.0 N·m (23HS45-4204S, 4.2 A, 개루프 모터), 입력 정격 60 V 이상, 30~44 V에서 동작, CAN 우선, 4.2 A 이상.

| 항목 | A. Leadshine DMA882-CAN | B. StepperOnline CL86T V4.1 | C. Leadshine CL57 (oyostepper goods-344) |
|---|---|---|---|
| 출처 | [Leadshine](https://en.leadshine.com/network-detail/fieldbus/CANopen/DMA882-CAN.html) | [StepperOnline](https://www.omc-stepperonline.com/closed-loop-stepper-driver-v4-1-0-8-2a-24-80vdc-for-nema-34-stepper-motor-cl86t-v41) | [oyostepper](https://www.oyostepper.com/goods-344-Closed-Loop-Stepper-Driver-0-80A-24-48VDC-for-Nema-17-23-24-Stepper-Motor.html) |
| 입력 | 30~110 VDC (표), 본문 30~100 VDC `확정` | 24~110 VDC / 18~80 VAC `확정` | 24~48 VDC `확정` |
| 전류 | 0.5~8.2 A `확정` | 0~8.2 A `확정` | 0~8.0 A `확정` |
| 통신 | CANopen DS301, DSP402 `확정` | 펄스/방향 `확정` | 펄스/방향 `확정` |
| 폐루프 | 표기 없음 (개루프로 봄) `잠정` | 폐루프, 엔코더 모터 필요 `확정` | 폐루프, 엔코더 모터 필요 `확정` |
| 단가 | US$199 → 약 28만 원 `확정` | US$43.94 → 약 6만 원 `잠정` | US$72.86 → 약 10만 원 `잠정` |
| 정격 60 V 이상 | ○ | ○ | × |
| 30~44 V 동작 | ○ (하한 30 V가 BMS 차단 30 V와 같음, 여유 0) | ○ | ○ |
| 4.2 A 이상 | ○ | ○ | ○ |
| CAN | ○ | × | × |
| 지금 모터에 맞음 | ○ (개루프) | × (23HS45-4204S는 엔코더 없음) | × |

**추천:** DMA882-CAN. 남은 확인은 두 가지다. 입력 하한 30 V가 BMS 차단 전압과 겹친다. 펌웨어가 33 V 아래에서 J2 속도를 낮추는 계획(`robot-arm-spec.md`)과 함께 본다. NEMA23 대응은 Leadshine에 확인해야 한다 (페이지에 "NEMA 8~34, 모델별"이라고만 적힘).

## 5. 허브 컨트롤러 ×6 (F5)

기준: 36 V BLDC, 정격 60 V 이상 부품, 회생 제동, CAN 또는 아날로그 + 비상정지 입력, 저속 토크 유지.

| 항목 | A. Flipsky 75100 (VESC) | B. ZLTECH ZLAC8015D (2 채널) | C. 일반 36 V 사인파 스쿠터 컨트롤러 |
|---|---|---|---|
| 출처 | [Flipsky 75100](https://flipsky.net/products/flipsky-75100-foc-75v-100a-single-esc-base-on-vesc-for-electric-skateboard-scooter-ebike-speed-controller), [Flipsky 75100 계열 비교](https://flipsky.net/blogs/vesc-tool/the-differences-between-flipsky-75100-series-esc) | [ZLAC8015D 매뉴얼](https://manualshive.com/en/manual/zltech/zlac8015d/3900719?page=8), [ZLAC706-CAN 참고](https://firmware-docs.readthedocs.io/en/latest/pages/hub-motor-and-driver.html) | 판매처 다수, 특정 품번 미조사 |
| 입력 | 14~84 V (4~20S) `잠정`, MOSFET 100 V (포럼) `잠정` | 24~48 VDC `확정` | 36 V `잠정` |
| 전류 | 연속 100 A `잠정` | 첨두 15/30 A (표 머리 불명) `잠정` | 15~20 A `잠정` |
| 통신 | CAN, UART, PPM `확정` | CANopen, RS485 `확정` | 아날로그 스로틀, 브레이크 입력 `잠정` |
| 제어 | FOC, 홀·엔코더, 회생 `잠정` | 허브 서보 전용, 위치·속도 모드 `잠정` | 홀 사인파, 회생(EBS) 일부 `잠정` |
| 단가 | V2 Pro 약 US$156 → 약 22만 원 / 구형 US$65 표기 있음 `잠정` | 미확인 | 약 US$25~40 → 약 4~6만 원 `잠정` |
| 정격 60 V 이상 | ○ | × (최대 48 V 표기) | ? |
| 회생 | ○ | ? | ? |
| CAN 또는 비상정지 입력 | ○ | ○ | 아날로그 ○, CAN × |
| 저속 토크 유지 | ○ (엔코더가 있으면) `잠정` | ○ (ZLTECH 모터와 짝) `잠정` | × (홀 센서만, 정지 근처 약함) `잠정` |
| 6 개 비용 | 약 39~131만 원 | 3 개 필요, 미확인 | 약 24~36만 원 |

**추천 (잠정):** Flipsky 75100 계열 (VESC). 정격 전압과 CAN을 둘 다 맞춘 후보는 이것뿐이다. 허브 모터에 엔코더가 있으면 정지 근처 토크 유지가 쉬워진다. 판본마다 사양이 달라서 산 판본의 데이터시트로 다시 확인한다. 비상정지는 VESC 입력으로 토크를 끄고 2절 브레이크가 잡는 구성으로 본다.

## 6. DC-DC (E3)

기준: 팔 = 절연, 18~75 V 입력, 24 V 400 W 출력. 보조 = 18~75 V 입력, 24 V 300 W. 실제 버스는 10S 30~42 V다.

| 항목 | A. Mean Well SD-500L-24 | B. Mean Well RSD-300E-24 | C. CUI VFB400W-Q48-S24 |
|---|---|---|---|
| 출처 | [DigiKey](https://www.digikey.ca/en/products/detail/mean-well-usa-inc/SD-500L-24/7706540), [element14](https://nz.element14.com/mean-well/sd-500l-24/dc-dc-converter-24v-21a/dp/2816198) | [Bravo Electro](https://www.bravoelectro.com/rsd-300e-24.html), [Maritex](https://www.maritex.eu/en/product/mean-well-rsd-300e-24-dcdc-converters-ps-rsd-300e-24) | [DigiKey](https://www.digikey.fi/en/products/detail/cui-inc/VFB400W-Q48-S24/5040088) |
| 입력 | 19~72 VDC `확정` | 25.2~46.8 VDC `확정` | 18~75 VDC `확정` |
| 출력 | 24 V 21 A, 504 W `확정` | 24 V 12.5 A, 300 W `확정` | 24 V 16.7 A, 400 W `확정` |
| 절연 | 2 kV (element14) `잠정` | 절연형 `잠정` | 절연형 `확정` |
| 형태 | 함체형, 215×115×50 mm `잠정` | 함체형 (철도용) `잠정` | 풀브릭 모듈, 방열판 별도 `잠정` |
| 단가 | 약 US$150~160 → 약 22만 원 `잠정` | US$124~135 → 약 18만 원 `잠정` | 미확인, 납기 23주 `잠정` |
| 입력 18~75 V | 거의 ○ (30~42 V 버스는 덮음) | × 문구상, 30~42 V 버스는 덮음 (여유 아래 4.8 V, 위 4.8 V) | ○ |
| 팔 400 W | ○ (여유 1.26) | × | ○ (여유 1.00) |
| 보조 300 W | ○ | ○ (여유 1.00) | ○ |

**추천:** 팔은 SD-500L-24. 보조는 RSD-300E-24, 또는 같은 SD-500L-24 한 대 더 (부품 통일). element14 일본 페이지는 SD-500L-24를 단종으로 표시했다. 재고와 대체 품번을 확인해야 한다.

## 7. 팔 모터 (D1)

기준: J1·J3 = NEMA23 57×113 3.0 N·m + 브레이크 2 N·m (SWB-03 가정). J4~J6 = NEMA17 + 브레이크 0.24 N·m. J4·J5는 0.8 N·m, J6은 0.45 N·m가 표의 값이다. J1·J3 축 Ø8 / Ø10 문제를 본다.

| 관절 | 후보 | 출처 | 주요 값 | 단가 | 판정 |
|---|---|---|---|---|---|
| J1, J3 | 23HS45-4204D-B200 | [oyostepper goods-397](https://www.oyostepper.com/goods-397-Nema-23-Stepper-Motor-30Nm-425ozin-w-Brake-Friction-Torque-20Nm-283ozin-.html) | 3.0 N·m, 4.2 A, 57×113, **축 Ø8 D컷 (길이 21, 컷 15)**, 브레이크 정적 2 N·m, 24 V 11.5 W, 모터 1.6 + 브레이크 0.4 kg `확정` | US$101.72 → 약 14만 원 `확정` | 토크 ○, 브레이크 ○ (여유 1.00), 축 Ø8 |
| J2 (참고) | 23HS45-4204S | [oyostepper goods-88](https://oyostepper.com/goods-88-Nema-23-Stepper-Motor-Bipolar-3Nm-425ozin-42A-57x57x114mm-4-Wires-CNC-Stepper-Motor.html) | 3.0 N·m, 4.2 A, 축 **Ø10**, 브레이크 없음 `확정` | US$37.76 → 약 5만 원 `확정` | 지금 J2 사양과 같음 |
| J4, J5 | 17HS24-2104D-B025 | [oyostepper goods-753](https://www.oyostepper.com/goods-753-Nema-17-Stepper-Motor-065Nm-92ozin-with-Brake-Friction-Torque-025Nm-354ozin-.html) | 0.65 N·m, 2.1 A, 길이 60, 축 Ø5, 브레이크 0.25 N·m 24 V 5 W `확정` | US$64.40 → 약 9만 원 `확정` | 토크 × (0.65 < 0.8, 0.81배), 브레이크 ○ (여유 1.04) |
| J4, J5 대안 | 17HS19-2004D-B025 | [oyostepper goods-752](https://www.oyostepper.com/goods-752-Nema-17-Stepper-Motor-065Nm-92ozin-with-Brake-Friction-Torque-025Nm-354ozin-.html) | 0.59 N·m, 2.0 A, 길이 48, 축 Ø5, 브레이크 0.25 N·m `확정` | US$61.62 → 약 9만 원 `확정` | 토크 × (0.74배) |
| J6 | 17HS16-2004D-B025 | [oyostepper goods-751](https://oyostepper.com/goods-751-Nema-17-Stepper-Motor-065Nm-92ozin-with-Brake-Friction-Torque-025Nm-354ozin-.html) | 0.45 N·m, 2.0 A, 길이 40, 축 Ø5, 브레이크 0.25 N·m `확정` | US$60.24 → 약 8만 원 `확정` | 토크 ○ (여유 1.00), 브레이크 ○ |

**축 Ø8 / Ø10 결론 (`확정`):** 브레이크 달린 3.0 N·m 품번(23HS45-4204D-B200)은 축이 Ø8이다. 브레이크 없는 23HS45-4204S는 Ø10이다. 그래서 J1·J3는 Ø8 축 기준으로 커플링·캠 보어를 잡아야 한다. `robot-arm-spec.md`의 "J1 Ø8 축"과 맞는다.

그 밖의 문제:

- `robot-arm-spec.md` 표는 J3 모터를 57×76으로 적었다. 이번 조사 기준(57×113)과 다르다. 어느 쪽이 맞는지 확인이 필요하다.
- oyostepper 페이지 제목은 브레이크를 "20Nm"로 적었다. 본문 사양은 2 N·m (283.2 oz.in)다. 본문 값을 썼다.
- NEMA17에서 브레이크 달린 0.8 N·m 품번은 찾지 못했다. `robot-arm-spec.md`가 이미 미달로 적은 내용과 같다.
- NEMA17 브레이크 품번의 질량 0.2 kg는 브레이크 항목 아래 적혀 있다. 모터 포함인지 불명이다 (`잠정`).

## 8. 비용 합산 (S21 배분과 비교)

단위 만 원. 제품가만 넣었다. 배송, 관세, 부가세는 뺐다.

| 묶음 | 배분 | 추천안 어림 | 차이 | 내역 |
|---|---:|---:|---:|---|
| 구동 (허브 6 + 컨트롤러 6) | 110 | 약 230~330 | +120~220 | ZLTECH 6 × 33 = 198 (DMKE면 294) + Flipsky 6 × 6~22 = 39~131 |
| 주차 브레이크 6 | 80 | 약 150~228 | +70~148 | ATO 6 × 25~33, Matrix 6 × 38. 중국 견적이면 줄 수 있음 |
| 배터리·충전기 | 80 | 약 94 | +14 | 3절 A안 |
| 팔 구동 (확인된 부분만) | 90 | 약 87 + 미선정분 | 초과 예상 | J1·J3 28 + J2 모터 5 + J4~J6 26 + J2 드라이버 28. 나머지 드라이버 5 개, J2 유성, J2 브레이크 빠짐 |
| 전장 중 DC-DC | (60 중) | 약 40 | 나머지 20으로 접촉기·퓨즈·MCU·CAN·하네스 | SD-500L-24 22 + RSD-300E-24 18 |
| **이번 항목 합** | **420** (구동+브레이크+배터리+팔 구동+전장) | **약 600~780** | **+180~360** | 예비비 150을 다 써도 모자랄 수 있음 |

- 일반 스쿠터 허브 + 사인파 컨트롤러로 가면 구동은 약 80~100만 원이다 (`잠정`). 대신 하중, 축, CAN, 저속 토크 유지를 모두 확인하지 못한 상태로 간다.
- 브레이크를 4 개로 줄이면 브레이크 묶음이 3분의 1 줄어든다.

## 9. 확인하지 못한 것

- 10" 허브 모터의 휠당 정격 하중 (ZLTECH만 게재, 미달), 축 지름·플랫, 브레이크 옵션.
- 스프링 브레이크 체결 시간 (세 후보 모두 없음). 0.17 s 예산을 판정할 수 없다.
- Matrix SMB130 질량과 코일 전력, 정적/동적 토크 구분.
- 10S 150 A급 CAN BMS 품번과 가격.
- Samsung 50S 연속 방전 전류 (25 / 35 / 45 A가 섞여 있음).
- Flipsky 75100 판본별 전압과 가격, ZLAC8015D 가격.
- CUI VFB400W 가격, SD-500L-24 단종 여부.
- 한국 운송 가능 여부 (특히 배터리), 관세와 부가세.
- 일부 페이지(aifitlab, kitsguru, Flipsky 상품 페이지)는 접속 제한(429)으로 열지 못했다.

## 10. 사용자 질문

1. **허브 모터 하중:** 휠당 2,200 N을 게재한 10" 허브 모터를 찾지 못했다. (a) 판매처에 정격 하중을 문의해 기다린다. (b) ZLTECH 1,471 N을 받아들이고 휠 안전율 기준을 낮춘다. (c) 타이어·림을 따로 고르는 구조(구동부 + 별도 휠)로 바꾼다. 어느 쪽인가.
2. **허브 모터 질량:** 10 kg급 로봇 서보 허브를 쓰면 6 휠에서 +36 kg이다. 질량 상한을 다시 정할 것인가.
3. **브레이크 예산:** 6 개 × 25~38만 원이면 80만 원을 넘는다. 중국 제조사 견적, 4 휠 안, 배분 증액 중 어느 쪽인가.
4. **J4·J5:** 브레이크 달린 NEMA17은 0.65 N·m가 최대다. 감속비를 올릴 것인가, 0.65로 판정을 다시 할 것인가.
5. **J3 모터 길이:** 57×76인가 57×113인가.
6. **총액:** 이번 항목만 배분보다 약 180~360만 원 많다. S21 배분을 다시 짤 것인가.

## 11. 1차 예초 장치 (2026-11-23, 웹 조사, 모두 `잠정`)

웹 조사만 했다 (구매·견적 요청 없음). 환율 USD 1,400, EUR 1,600, GBP 1,850원으로 셈했고 배송·부가세는 뺐다. 일부 판매처 페이지 (flipsky.net, hobbyking, MISUMI) 는 자동 읽기를 막아 검색 요약 값을 썼다. "확인"은 판매처·데이터시트에서 본 값만이다. BOM `WD-01~12`에 1순위를 넣었다.

| BOM | 1순위 | 값 | 질량 | 요구 대비 | 대안 |
|---|---|---:|---:|---|---|
| WD-01 헤드 | Turnigy Aerodrive SK3 5065-236KV + M10×1.25 LH 가공 허브 + 범용 줄날 헤드 | 약 14.5만 | 모터 0.53 kg | 10S 통과, 36 V 무부하 약 8,500 rpm. 헤드·덮개 0.26 kg 남음 (빠듯). 극수 7극쌍은 SK3 계열 추정, 236KV 가격 미확인 | Flipsky 5065 270KV (0.45 kg, 7극쌍 확인, 최대 41.5 V 라 만충 42 V 의심) |
| WD-02 헤드 VESC | Flipsky Mini FSESC 6.7 Pro 70A (VESC 6.6, 14~60 V, CAN) | 10.4만 (US$74) | 0.13 kg | 통과 (60 V, 70 A, CAN id 설정, 제동 전류) | FSESC 6.8 100A, Flipsky 75100 |
| WD-03 슬라이드 | igus drylin ZLW-1040 Standard 02 행정 500 + Leadshine CS-M22323B (NEMA23 2.3 N·m, 5 A, 24 V 브레이크 (2026-11-24 leadshine.com 확인), 1000선 엔코더) | 약 107만 (ZLW 83 어림 + 모터 24 어림) | 1.7 + 1.65 kg | 0.8 m/s·3 m/s² 통과 (ZLW 5 m/s). 무급유, 풀·흙용. 덮개 띠·IP 없음. **외팔 모멘트 한계 미공개 (igus 문의)** | MISUMI 프레임 + MGN 레일 + GT 벨트 자작 25~35만 (먼지 대책 설계 필요), FUYU FBL80 밀폐 (견적 필요), MISUMI E-MTB5 (가격 미확인) |
| WD-07 슬라이드 드라이버 | Nanotec CL4-E-2-12 | 22.9만 (143 EUR) + 브레이크 MOSFET 1만 | 미공개 | **CSP 확인, 0x60FD TX-PDO 확인** (CL4E CANopen 매뉴얼), DI 4, 12~58 V. 브레이크 출력 100 mA 뿐 → 외부 MOSFET | Nanotec C5-E-2-09 (59.6만), 일체형 PD4-E591L42-EB (IP65, 103만, 최대 51.5 V 라 회생 여유 적음). Moons TSM23C 는 CSP 없음, Leadshine·Rtelligent 는 EtherCAT 뿐 |
| WD-08 KHD | Flipsky Anti Spark Switch V1.0 200A + 버튼 단자 포토 MOSFET | 약 5만 | 미확인 | 12~60 V 통과. **enable 입력이 문서에 없다** → 시험대에서 버튼 단자 전압 확인 | Crydom D1D40 (3.5~32 V 제어, 40 A, 약 15만, 돌입 제한 필요) |
| WD-09 홈 스위치 | Autonics PR08-2DP (M8 PNP NO, IP67) | 6.4만 (Farnell UK) | 약 0.04 kg | 통과. 국내 대리점 가격 미확인 (더 쌀 것) | Omron E2E-X1R5B1T8-M5 (RS Korea 9.8만) |
| WD-12 스윙 | Omron D4N-4162 (강제 개로 NC, IP67, 롤러 레버) | 4.5만 (US$31.90) | 약 0.1 kg | 통과. NC 배선이라 단선 = 트립 | PR08-2DP + 캠 (정상 때 켜짐, 꺼지면 트립) |
| WD-12 촉수 | Omron WLNJ-S2G-N (코일 스프링 헤드, 모든 방향) | 10.4만 (£56.35) | 약 0.2 kg | 통과 의심: 550 mm 막대 하중 확인 | Omron D4C-1250 (막대형, 15.2만) |
| WD-11 체인 | igus 15.025.075.0 (안 25×17, R75) 0.55 m + 1025.34PZ | 약 6.6만 | 약 0.25 kg | 통과 (R75 맞음) | 국내 범용 체인 (약 1.4만, 규격 불완전) |

- 합계: 1순위 묶음은 이전 어림보다 **+101만 원** (툴 묶음 120 → 221), 질량 −0.22 kg (헤드 VESC −0.17, 슬라이드 −0.15, 체인 +0.10).
- 가장 큰 몫은 슬라이드 (+82만) 다. 자작 축으로 바꾸면 −72~−82만이지만 풀·흙 대책을 따로 설계해야 한다. 기성 무급유 축을 1순위로 둔 이유는 과수원 먼지와 정비 부담이다.
- 주문 전 확인: ZLW-1040 외팔 모멘트, ~~CS-M22323B 브레이크 전압~~ (24 V 확인, 2026-11-24), SK3 236KV 극수·가격, 안티 스파크 스위치 버튼 단자, WLNJ 막대 하중, 국내 대리점 가격 (Autonics, igus 코리아).
