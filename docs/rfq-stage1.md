# 1단계 견적 요청 (예산 5절 4번, 7번)

작성: 2026-11-07 · 상태: 초안. **아직 아무 곳에도 보내지 않았다.** 보내기 전에 사용자가 받는 곳, 첨부, 연락처를 정한다.
연결: [예산](budget-plan.md) 5절, [1단계 시험대](stage1-test-bench.md) T1-09, BOM `AM-j2-*`, `AM-j3-*`, `AM-01`~`AM-08`, `AD-09`~`AD-12`

## 0. 보내기 전 확인

- 도면: `output/drawings/` (K2, `docs/machining-drawings.md`). 묶음 PDF `J2_J3_reducer_set.pdf`. 보낼 때 그 폴더의 PDF·STEP·DXF 목록을 1.3절 표에 맞춘다. 도면에 없는 부품은 보내지 않는다.
- 회사명, 담당자, 연락처, 배송지는 사용자가 채운다 (`[ ]` 자리).
- 금액은 부가세 별도와 포함을 나눠 받는다. 해외는 배송·관세 조건 (DDP 또는 DAP)을 같이 받는다.
- 받은 값은 4절 표에 적고 `bom.py` 단가와 `price_status`를 바꾼다 (사용자 확인 후).

## 1. 견적 4번: J2·J3 감속기 가공 세트

대상: 국내 정밀 가공 1곳, 온라인 CNC 1곳 (해외 가능), 디스크는 국내 와이어 컷 1곳. 디스크만 따로 보내도 된다.

### 1.1 국내용 (한국어)

```text
제목: [견적 요청] 사이클로이드 감속기 가공품 1세트 (알루미늄 CNC, 강 선반·연삭, SUJ2 와이어 컷·열처리)

안녕하세요. [회사/이름]입니다.
과수원 작업 로봇 팔의 관절 감속기 시제품 1세트를 가공하려고 견적을 요청드립니다.
첨부 도면(PDF)과 3D(STEP)를 기준으로 부품별 금액을 부탁드립니다.

1. 수량: 1세트. 비교를 위해 2세트 단가도 같이 부탁드립니다.
2. 부품 목록: 첨부 "부품표"(아래 표와 같음)
3. 도면에 없는 일반 공차: KS B ISO 2768-m
4. 표면 처리: 알루미늄 6061 부품은 황산 아노다이징(자연색). 베어링·핀 끼움면은 마스킹(도면 표시).
   7075 부품은 아노다이징 없음.
5. 열처리: 사이클로이드 디스크 SUJ2 담금질·뜨임 HRC 58 이상, 열처리 뒤 양면 연삭.
   구멍은 경화 전 가공, 치형은 경화 뒤 와이어 컷 또는 경화 전 와이어 컷 뒤 변형 보정 중 가능한 방법을 알려 주십시오.
6. 입력축(편심 캠): SCM440 조질, 베어링 저널 연삭.

회신 부탁드리는 내용:
- 부품별 단가 (1세트, 2세트), 셋업비·도면 검토비가 따로 있으면 그 금액
- 열처리, 아노다이징, 연삭 각각의 금액 (외주 포함 여부)
- 납기 (발주 후 영업일)
- 가공이 어렵거나 비싸지는 곳과 바꾸면 좋은 점 (공차, 모서리 R, 재질)
- 검사: 성적서 종류(치수 측정표, 3차원 측정), 디스크 치형 측정 가능 여부와 측정 방법
- 디스크 치형 윤곽 공차로 맞출 수 있는 값 (예: ±0.01, ±0.02)과 그 값의 금액 차
- 재질 성적서(밀시트) 제공 여부
- 부가세, 배송비, 견적 유효 기간

연락처: [이름, 전화, 이메일]
감사합니다.
```

### 1.2 해외 온라인 CNC용 (English)

```text
Subject: RFQ - cycloidal reducer machined parts, 1 set (Al CNC, steel turning/grinding)

Hello,

We request a quotation for one prototype set of machined parts for a cycloidal reducer
(two joints, J2 and J3) of an agricultural robot arm. PDF drawings and STEP files are attached.

1. Quantity: 1 set. Please also quote 2 sets for comparison.
2. Part list: see the attached table (same as below).
3. General tolerance where not specified: ISO 2768-m.
4. Finish: Al 6061-T6 parts clear sulfuric anodize (Type II), with masking on bearing and pin fits
   as marked. Al 7075-T651 parts: no anodize.
5. Eccentric cam: SCM440 (AISI 4140) quenched and tempered, bearing journals ground.
6. Cycloid discs (SUJ2 / AISI 52100, HRC 58+, ground faces) may be excluded if you cannot do
   wire EDM after hardening. Please state this clearly.

Please reply with:
- Unit price per part (1 set and 2 sets), and any setup / engineering fee
- Price of anodizing, heat treatment and grinding, if separate
- Lead time (working days after order) and shipping time to Korea
- Shipping cost and Incoterms (DDP or DAP to Korea)
- DFM comments: features that drive cost, suggested tolerance or radius changes
- Inspection report options (dimensional report, CMM) and their price
- Material certificate availability
- Quote validity period

Contact: [name, email]
Thank you.
```

### 1.3 부품표 (두 문안 공통 첨부)

수량은 1세트 기준. 재질과 공정은 BOM과 `reducer-design.md` 8~10절 값이다. 도면은 `output/drawings/` (묶음 `J2_J3_reducer_set.pdf`, 개정 B 2026-11-08: J2 플랜지 강 부시, 디스크 스포크 구멍, 상완 측판 경량화 창). AM-06은 CAD가 자리표시라 도면이 없어 이번 견적에서 뺀다.

| BOM | 부품 | 재질 | 공정 | 수량 | 도면 |
|---|---|---|---|---:|---|
| AM-j2-01 | J2 링 하우징 | Al 6061-T6 | CNC, 아노다이징 (끼움부 마스킹) | 1 | `AM-j2-01.pdf` `AM-j2-01.step` |
| AM-j2-03 | J2 입력 캐리어 | Al 6061-T6 | CNC | 1 | `AM-j2-03.pdf` `AM-j2-03.step` |
| AM-j2-04 | J2 편심 캠 | SCM440 조질 | 선반, 저널 연삭 | 1 | `AM-j2-04.pdf` `AM-j2-04.step` |
| AM-j2-05 | J2 캠 스페이서 | S45C | 선반 | 1 | `AM-j2-05.pdf` `AM-j2-05.step` |
| AM-j2-06 | J2 사이클로이드 디스크 (경량 구멍 Ø18 ×8 + 스포크 구멍 Ø9 ×8) | SUJ2 HRC 58 | 와이어 컷, 열처리, 양면 연삭 | 2 | `AM-j2-06.pdf` `AM-j2-06.step` `AM-j2-06.dxf` |
| AM-j2-07 | J2 출력 플랜지 + 핀 부시 8 (SUJ2 담금질·연삭 Ø10 k6 / Ø8 +0.005/+0.015 × 13.5, 같은 도면 2번 몸체) | Al 7075-T651 / SUJ2 | CNC, 부시 압입 → 핀 끼움 → 저널 마무리 | 1 (+ 부시 8) | `AM-j2-07.pdf` `AM-j2-07.step` |
| AM-j2-08 | J2 출력 칼라 | Al 7075-T651 | CNC | 1 | `AM-j2-08.pdf` `AM-j2-08.step` |
| AM-j3-01 | J3 링 하우징 | Al 6061-T6 | CNC, 아노다이징 (끼움부 마스킹) | 1 | `AM-j3-01.pdf` `AM-j3-01.step` |
| AM-j3-03 | J3 입력 캐리어 | Al 6061-T6 | CNC | 1 | `AM-j3-03.pdf` `AM-j3-03.step` |
| AM-j3-04 | J3 편심 캠 | SCM440 조질 | 선반, 저널 연삭 | 1 | `AM-j3-04.pdf` `AM-j3-04.step` |
| AM-j3-05 | J3 캠 스페이서 | S45C | 선반 | 1 | `AM-j3-05.pdf` `AM-j3-05.step` |
| AM-j3-06 | J3 사이클로이드 디스크 (경량 구멍 Ø18 ×8 + 스포크 구멍 Ø8 ×8) | SUJ2 HRC 58 | 와이어 컷, 열처리, 양면 연삭 | 2 | `AM-j3-06.pdf` `AM-j3-06.step` `AM-j3-06.dxf` |
| AM-j3-07 | J3 출력 플랜지 | Al 7075-T651 | CNC | 1 | `AM-j3-07.pdf` `AM-j3-07.step` |
| AM-j3-08 | J3 출력 칼라 | Al 7075-T651 | CNC | 1 | `AM-j3-08.pdf` `AM-j3-08.step` |
| AM-01 | J2 유성 전단 어댑터판 | Al 6061-T6 | CNC | 1 | `AM-01.pdf` `AM-01.step` |
| AM-02 | J2 입력 슬리브 | S45C | 선반, 키홈, 세트 스크루 탭 | 1 | `AM-02.pdf` `AM-02.step` |
| AM-04 | 상완 측판 J2 (경량화 창 2 + 위·아래 띠 깎음, 2026-11-08) | Al 6061-T6 12t | 워터젯 + 구멍 가공 | 1 | `output/dxf/upper_plate_J2.dxf` |
| AM-05 | 상완 측판 J3 (경량화 창 2 + 위·아래 띠 깎음, 2026-11-08) | Al 6061-T6 12t | 워터젯 + 구멍 가공 | 1 | `output/dxf/upper_plate_J3.dxf` |
| AM-06 | 가스 스프링 상완 앵커 | 강 | 선반 | 1 | 없음 (CAD 자리표시, 도면 전 견적 제외) |
| AM-08 | 전완판 (J3 어댑터 겸용) | Al 6061-T6 10t | 워터젯 + 구멍 가공 | 1 | `output/dxf/fore_plate_J3.dxf` |
| (선택) | 시험대 받침판·수직판·거셋 | Al 15t, 10t, 12t | 워터젯 + 구멍 | 1벌 | `output/stage1/bench.step` |

- 구매품 (링 핀 Ø5, 출력 핀 Ø8, 베어링)은 우리가 산다. 업체가 같이 사면 싸지는 경우만 따로 적어 달라고 한다.
- 디스크 끼움 형상, 출력 핀 압입 (J3 H7/n6, J2 은 부시 Ø10 H7/k6 + 핀 Ø8 m6) 공차는 도면 값을 따른다. 견적 단계에서 공차를 바꾸지 않는다.
- J2 핀 부시는 업체가 만들거나 사서 압입까지 맡을 수 있는지, 따로 값을 적어 달라고 한다 (BOM 줄 추가 전, `잠정`).

## 2. 견적 7번: 팔 드라이버

### 2.1 Leadshine DMA882-CAN 국내 대리점 (한국어)

```text
제목: [견적·기술 문의] Leadshine DMA882-CAN 1~2대

안녕하세요. [회사/이름]입니다.
Leadshine DMA882-CAN 견적과 몇 가지 기술 사항을 문의드립니다.

사용 조건: NEMA23 2상 스테퍼 23HS45-4204S (3.0 N·m, 4.2 A, 0.9 Ω), 유성 1:5 후 감속기 1:50.
버스 36 V 공칭, 30~42 V 범위 (리튬 10S 배터리). CANopen으로 위치 제어.

1. 수량 1대, 2대 단가와 납기. 재고 여부.
2. 입력 전압: 동작 하한(30 V로 알고 있음)과 저전압 차단 전압, 복귀 전압.
   전압이 떨어질 때 차단 직전까지 정지 토크(상 전류)를 유지하는지, 몇 V까지 유지하는지.
3. 과전압 차단 전압 (모터 감속 시 회생으로 버스가 오를 때).
4. 정지 시 전류 감소 기능: 기본값, 끌 수 있는지, 설정 범위.
5. 전류 설정 범위와 단계 (1.7 A 근처 설정 가능 여부).
6. 23HS45-4204S 또는 같은 급 모터의 36 V 속도-토크 곡선 자료 (특히 900~1,200 rpm).
7. 브레이크 출력 유무와 정격 (24 V 무여자 브레이크 코일 구동 가능 여부).
8. 엔코더 입력과 폐루프 기능 유무.
9. CANopen: CiA 402 프로파일 위치 모드, 지원 보레이트, 하트비트·노드 가드, EDS 파일 제공.
10. 외형 치수, 질량, 동작 온도 범위, 보호 등급, 방열 조건.

연락처: [이름, 전화, 이메일]
감사합니다.
```

### 2.2 MKS (Makerbase) SERVO57D / SERVO42D (English)

```text
Subject: RFQ and compatibility question - MKS SERVO57D (x2) and SERVO42D (x3) on motors with rear brakes

Hello,

We plan to use MKS SERVO57D (2 pcs) and SERVO42D (3 pcs) closed-loop drivers with CAN
on a robot arm. Our motors have an integrated power-off brake on the REAR end:
  - 23HS45-4204D-B200 (NEMA23, 3.0 N·m, 4.2 A, 24 V brake 2 N·m)  -> SERVO57D
  - 17HS24-2104D-B025 (NEMA17, 0.65 N·m, 2.1 A, 24 V brake)       -> SERVO42D
  - 17HS16-2004D-B025 (NEMA17, 0.45 N·m, 2.0 A, 24 V brake)       -> SERVO42D

Please answer:
1. Price for 2 x SERVO57D (CAN version) and 3 x SERVO42D (CAN version), shipping to Korea, lead time.
2. Mounting on brake motors: the brake covers the rear shaft. Can the driver board (with the encoder
   magnet) be mounted on a brake motor? What is required: rear shaft stub length/diameter through
   the brake, magnet holder, maximum magnet-to-sensor gap, mounting hole pattern?
   If not possible, do you offer a version for brake motors or an external encoder option?
3. Input voltage range, undervoltage shutdown and recovery voltage. Does the driver keep holding
   torque until shutdown when the supply drops slowly from 24 V?
4. Maximum phase current setting of SERVO57D (we need 4.2 A for the NEMA23) and of SERVO42D.
5. Holding current at standstill: default, adjustable range, can it be set to 100 %?
6. Brake control output: is there an output to drive a 24 V brake coil (current rating)?
   If not, which output can signal "enable / fault" to an external relay?
7. CAN protocol document, bit rates, maximum number of nodes, heartbeat or fault messages.
8. Encoder resolution, position following error alarm, behavior on stall.
9. Operating temperature range (we need -5 to 40 °C) and whether conformal coating is allowed.
10. Board outline drawing, mass, and added length behind the motor.

Contact: [name, email]
Thank you.
```

### 2.3 모터 판매처 (oyostepper) 확인 (English, 2.2와 짝)

```text
Subject: Question - rear shaft through the brake on 23HS45-4204D-B200 and 17HS24-2104D-B025

Hello,

We want to mount a closed-loop driver with a magnetic encoder on the rear of these brake motors:
23HS45-4204D-B200, 17HS24-2104D-B025, 17HS16-2004D-B025.

1. Is a version available with the motor shaft extended through the brake (rear shaft stub)?
   Stub diameter, length, price difference and lead time.
2. Brake data: static torque, engage (lock) time and release time at 24 V, coil power,
   whether the times include a suppression diode.
3. Brake length and total motor length, mass of motor and brake separately.
4. Front shaft seal: do these motors have a lip seal on the front shaft? (We need no seal.)

Contact: [name, email]
Thank you.
```

## 3. 받을 값 (빠짐없이)

| 견적 | 받을 값 | 쓰는 곳 | 지금 값 (상태) |
|---|---|---|---|
| 4 | 부품별 단가 1·2세트, 셋업비 | `bom.py` AM-* 단가, `budget-plan.md` 팔 가공 210 | 추정 (`잠정`) |
| 4 | 열처리·아노다이징·연삭 금액 | 같은 줄 | 단가에 포함 가정 |
| 4 | 납기, 배송 조건 | 1단계 일정, `TS-03` | 없음 |
| 4 | 디스크 치형 공차 가능 값, 검사 방법 | `reducer-design.md` 치형 수정 0.03, T1-07 | 0.03 수정 (`잠정`) |
| 4 | DFM 의견 | K3 제작성 검토 | 없음 |
| 7 | DMA882-CAN 국내가, 납기 | `AD-11` | US$199 (`확정`, 해외) |
| 7 | DMA882-CAN 저전압 차단·복귀, 토크 유지 하한 | `arm_check.HOLDUP_RAILS` J2 `v_min` | 24 V (`잠정`). 30 V 근처면 J2 홀드업 미달 |
| 7 | DMA882-CAN 과전압 차단 | 회생 초퍼 44 V (`EL-13`), 시험대 회생 클램프 | 없음 |
| 7 | 정지 전류 감소 설정 (두 드라이버) | `HOLD_PHASE`, 브레이크·정지 유지 | 100% 가정 |
| 7 | 36 V 속도-토크 곡선 | `CORNER_RPM_24V`, `j2_full_speed_min_bus_v` 35.5 V (씰 마찰 포함) | 300 rpm (`잠정`) |
| 7 | 브레이크 출력 유무·정격 | `safety-circuit.md` 브레이크 경로 (KB1~KB4) | 외부 릴레이 가정 |
| 7 | MKS 가격 57D ×2, 42D ×3 | `AD-09`, `AD-10`, `AD-12` | US$45, US$30 기억값 (`잠정`) |
| 7 | MKS 브레이크 모터 후면 장착 방법·가능 여부 | `AD-09` 주석, D11 외형 | 미확인 |
| 7 | MKS 최대 상 전류 (57D 4.2 A 가능 여부) | J1·J3 용량 (D8) | 미확인 |
| 7 | MKS 저전압 차단·복귀 | `HOLDUP_RAILS` 24V_A `v_min` | 18 V (`잠정`) |
| 7 | MKS 외형, 질량, 추가 길이 | `shoulder_joint.make_motor_driver`, `mass_budget` 0.12 kg | 추정 |
| 7 | 동작 온도, 코팅 가능 여부 | S17, `EL-30` | 미확인 |
| 7 (모터) | 브레이크 관통 후축 유무, 브레이크 체결·해제 시간 | `ARM_BRAKE_ENGAGE_S` 50 ms, T1-03 | 추정 |
| 7 (모터) | 앞 축 씰 유무 | `sealing-design.md` 5절 J2 ×188 | 없음 가정 |

## 4. 받은 견적 기록

| 날짜 | 견적 | 업체 | 금액 | 납기 | 메모 |
|---|---|---|---:|---|---|
| | | | | | |
