# 자가 사용 로봇 완성 작업 분할 (WBS)

작성: 2026-11-05 · 기준: `main` `6f60c1b` · 상태: 2026-11-05 주요 요구사항 확정 (6WD, 원격 조작, 전동 가위 1종), 2026-11-06 예산 1,000만 원, 2026-11-07 예산 1,600만 원, 2026-11-09 2,070만 원으로 상향 (10S6P 반영)

직접 사용할 과수원 로봇을 완성하는 데 필요한 작업을 작은 단위로 나누고, 각 작업에 쓸 Claude 스킬과 도구를 정리했다. 판매하지 않으므로 인증 취득, 양산, 판매·AS 작업은 범위에서 뺐다. 안전 설계와 시험은 직접 쓰더라도 필요해 유지했다. 작업별 목표와 합격 기준은 [설계 목표와 QA 기준](design-targets-qa.md)에 있다.

**주체 표기**
- `C`: Claude가 초안·계산·코드까지 주도, 사람은 검토
- `협업`: 사람의 판단·실측·구매가 필요, Claude는 보조
- `외부`: 시험기관·전문가·제조사 없이는 완료할 수 없음

**스킬 표기**: 이름 앞부분을 줄였다. `mech` = `anthropic-skills:mechanical-design`, `circuit` = `anthropic-skills:circuit-design`, `docs` = `anthropic-skills:engineering-docs`, `analysis` = `anthropic-skills:design-analysis`, `research` = `anthropic-skills:deep-research`, `xlsx` = `anthropic-skills:xlsx`, `pdf` = `anthropic-skills:pdf`. 나머지는 전체 이름이다. `(자작)`은 이 저장소의 프로젝트 스킬이다(4절).

## 1. 단계와 통과 기준

| 단계 | 끝나는 조건 | 포함 작업 |
|---|---|---|
| P0 사용 정의 | 요구사항 수치, 1차 구현 범위, 예산 확정 | A, B2 |
| P1 설계 동결 전 | 모든 안전율·토크가 코드로 판정, 도면·BOM으로 1대 발주 가능 | B4~B6, C, D, E, F, H, I1~I3, K1~K4 |
| P2 기능 시제품 | 1대가 벤치·주행·팔 동작 통과 | G, J1~J6, K6 |
| P3 과수원 검증 | 안전 기능과 현장 시험 통과 | I4, I5, J7~J10 |
| P4 실사용 | 운용·정비 절차를 갖추고 작업에 투입 | L |

## 2. 작업 목록

### A. 제품 정의

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| A1 | 사용할 과수원·수형·작업 정의 | 사용 정의서 1쪽 | `product-management:write-spec` | 본인 과수원 관찰 | 협업 |
| A2 | 기성품·대체 수단 조사 (직접 만들 이유 확인) | 비교표(가격·기능) | `research`, `brightdata-plugin:competitive-intel` | WebSearch | C |
| A3 | 정량 요구사항 확정 (경사, 장애물, 속도, 작업 시간, 통로 폭, 가반, 우천·온도) | `docs/requirements.md`, 판정값이 pytest에 연결 | `product-management:write-spec` | pytest | 협업 |
| A4 | 현장 실측 (경사, 지면 마찰, 수목 간격, 수관 높이) | 측정 기록, A3 값 보정 | `design:research-synthesis` | 경사계, 견인 저울, 줄자 | 협업 |
| A5 | 총 예산 한도와 단계별 지출 계획 | 예산 시트 | `xlsx` | Excel | 협업 |
| A6 | 1차 구현 범위 결정 (3개 툴 전부 vs 1개, 자율 vs 원격 조작) | 범위 결정 기록 | `product-management:product-brainstorming` | - | 협업 |

### B. 안전

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| B2 | 농업기계 검정기준에서 참고할 안전 요건 추출 | 안전 체크리스트 | `pdf` | 고시 원문 | C |
| B4 | 위험성 평가 (끼임, 절단, 전도, 충돌, 감전, 화재) | 위험원 목록, 저감 대책 | `operations:risk-assessment` | Excel | 협업 |
| B5 | 안전 기능 정의 (비상정지, 장애물 정지, 작업 구역, 통신 끊김) | 안전 기능 명세 | `operations:risk-assessment`, `engineering:system-design` | ISO 18497 개요 참고 | 협업 |
| B6 | 설계 FMEA (기구·전장·SW) | FMEA 시트, 조치 목록 | `xlsx`, `(자작) orchard-fmea` | Excel | 협업 |

### C. 구동·서스펜션

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| C1 | 구동 구성 결정 (2WD / 전·후 4WD / 6WD) | 결정 기록, 파라미터 반영 | `analysis` | Python | 협업 |
| C2 | 견인·등판·선회·턱 넘기 검증 모듈 | `traction_check.py`, 테스트 | `mech` | pytest | C |
| C3 | 허브 모터 선정 (저속 토크, 축 치수, 무게) | 후보표, 샘플 구매 | `research`, `brightdata-plugin:price-comparison` | 데이터시트, 온라인 판매처 | 협업 |
| C4 | 드롭아웃·포크·보기 축 CAD 변경 | STEP, DXF, 테스트 통과 | `mech` | CadQuery, FreeCAD | C |
| C5 | 차동 바·링크·포스트 강도 검증과 보강 | `safety_factors` 확장, 형상 수정 | `mech` | pytest | C |
| C6 | 레일 체결 검토 (SHF20 T너트 허용치, 전후력 스토퍼) | 계산, 필요 시 브라켓 | `mech`, `(자작) orchard-misumi-check` | MISUMI 카탈로그 | C |
| C7 | 프레임·로커 구조 해석 | FEA 보고서, 손계산 대조 | `mech` | FreeCAD + CalculiX, PrePoMax | 협업 |
| C8 | 경사·요철 주행 시뮬레이션 | 시나리오 결과 | `anthropic-skills:3d-visualization` | Gazebo Harmonic | 협업 |
| C9 | 일반 제동과 주차 브레이크 | 제동 방식 결정, 계산, CAD·회로 반영 | `mech`, `circuit`, `analysis` | 허브 모터 사양, Python | 협업 |

### D. 팔·감속기

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| D1 | 감속기 구매 vs 자체 제작 결정 | 비교표(비용, 수명, 제작 가능성) | `analysis`, `brightdata-plugin:price-comparison` | 공급사 견적 | 협업 |
| D2 | 액추에이터 전략 (폐루프 스테퍼 vs 서보 일체형) | 결정 기록 | `analysis`, `research` | 데이터시트 | 협업 |
| D3 | 캠 저널·베어링 폭·모터축 물림 수정 | `shoulder_joint.py` 수정, 치수 테스트 | `mech` | CadQuery, pytest | C |
| D4 | 입력축 지지 베어링·출력 핀·링 핀 고정 재설계 | 적층 CAD, 조립 가능성 테스트 | `mech` | CadQuery, FreeCAD 간섭 검사 | C |
| D5 | 감속기 강도·수명 검증 코드 (접촉 응력, L10, 핀 굽힘) | `cycloid_check.py`, 테스트 | `mech` | Python | C |
| D6 | 씰·윤활·디스크 재질·표면처리 | 사양, 공차 | `mech`, `research` | NOK/오일씰 카탈로그 | 협업 |
| D7 | 감속기 단품 시험 (백래시, 효율, 내구) | 시험 기록 | `engineering:testing-strategy` | 토크 렌치, 다이얼 게이지, 전류 로그 | 협업 |
| D8 | 구매품 실질량 BOM과 토크 재계산 | `mass_budget.py`, 질량 시트 | `xlsx`, `mech` | 저울, 데이터시트 | C |
| D9 | J1 경사 토크와 J1·J4~J6 정전 유지 | 사양 변경 또는 운용 제한 | `mech` | `arm_check.py` | C |
| D10 | 위치 측정 (모터단·출력단 엔코더, 원점) | 센서 사양, CAD 자리 | `analysis` | 엔코더 데이터시트 | 협업 |
| D11 | 드라이버·브레이크·엔코더 포함 모터 길이 반영 | CAD 수정, 간섭 재검토 | `mech` | `motion_check.py`, `transport_check.py` | C |
| D12 | 팔 강성·반복 정밀도 목표와 검증 | 목표값, 해석 결과 | `mech` | CalculiX | 협업 |

### E. 전원·안전 회로

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| E1 | 부하 목록·전력 예산 (구동 구성별) | 전력 시트, 작업 시간 계산 | `circuit`, `xlsx` | Python | C |
| E2 | 배터리 결정 (M18 팩 유지 vs 전용 팩+BMS) | 결정 기록 | `analysis` | 판매처 사양, 팩 보호 동작 확인 | 협업 |
| E3 | 전원 아키텍처 (퓨즈, 접촉기, 프리차지, DC-DC) | 단선도, 부품 정격표 | `circuit` | KiCad, LTspice | C |
| E4 | 회생 전력·과전압 대책 | 시뮬레이션, 부품 선정 | `circuit` | LTspice 또는 ngspice | C |
| E5 | E-stop·안전 릴레이·브레이크·구동 차단 회로 | 안전 회로도 | `circuit` | KiCad, 안전 릴레이 카탈로그 | 협업 |
| E6 | 충전·누전·오작동 방지 | 설계 사양 | `circuit` | 체크리스트(B2) | 협업 |
| E7 | 발열·방열 계산 | 열 계산, 제어함 조건 | `circuit` | Python, Elmer(필요 시) | C |

### F. 제어기·보드·배선

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| F1 | 전장 블록도와 인터페이스 표 | `docs/electrical-architecture.md` | `engineering:system-design`, `artifact-diagramming` | Mermaid | C |
| F2 | SBC 선정 (카메라 수, 인지 연산, 온도) | 비교표 | `analysis` | 데이터시트 | 협업 |
| F3 | MCU 보드 기성품 vs 자체 제작 | 결정 기록 | `analysis`, `circuit` | STM32 등 평가 보드 | 협업 |
| F4 | 스테퍼 드라이버 선정 (최대 전압, CAN, 브레이크 출력, 크기) | 후보 샘플 | `research` | MKS-SERVO42D-57D 등 매뉴얼 | 협업 |
| F5 | 허브 컨트롤러 선정 (저속 FOC, CAN) | 후보 샘플 | `research` | VESC 계열 | 협업 |
| F6 | CAN 구조·메시지 정의 | DBC 파일, 버스 부하 계산 | `engineering:architecture`, `circuit` | cantools, SavvyCAN | C |
| F7 | 전원·안전·CAN 보드 회로도 | KiCad 회로도, ERC 통과 | `circuit`, `(자작) kicad-review` | KiCad, `kicad-cli` | C |
| F8 | PCB 레이아웃 | DRC 통과, 제조 파일 | `(자작) kicad-review` | KiCad, KiBot | 협업 |
| F9 | PCB 제작·조립 | 시제품 보드 | - | JLCPCB, 국내 PCB 업체 | 협업 |
| F10 | 하네스 목록·커넥터 (차체·팔·툴) | 와이어 리스트, 길이 | `circuit`, `xlsx` | WireViz | C |
| F11 | 제어함·배터리 CAD와 CG 반영 | STEP, 하중 재계산 | `mech` | CadQuery | C |
| F12 | EMC 사전 대책 (접지, 차폐, 필터) | 설계 체크리스트 | `circuit` | 근접장 프로브 | 협업 |

### G. 소프트웨어

1차는 원격 조작이므로 G7, G8, G9는 2차로 미룬다.

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| G1 | SW 구조와 상태 머신 | 구조 문서 | `engineering:architecture` | Mermaid | C |
| G2 | 개발 환경 | 재현 가능한 컨테이너 | `engineering:documentation` | WSL Ubuntu 24.04, ROS 2 Jazzy, Docker | C |
| G3 | MCU 펌웨어 (CAN, 워치독, 입출력) | 펌웨어, 단위 시험 | `engineering:code-review`, `engineering:debug` | Zephyr 또는 STM32Cube | C |
| G4 | 관절·주행 하드웨어 인터페이스 | `ros2_control` 플러그인 | `engineering:code-review` | `ros2_control`, `canopen_ros2_control` 또는 자체 CAN | C |
| G5 | URDF 실질량 반영과 MoveIt2 구성 | MoveIt 설정, 경로 계획 시험 | `(자작) orchard-regen` | MoveIt 2, `urdf_export.py` | C |
| G6 | 시뮬레이션 환경 | 과수원 월드, 팔·주행 동작 | `anthropic-skills:3d-visualization` | Gazebo Harmonic, `gz_ros2_control` | C |
| G7 | 실외 측위와 주행 | Nav2 설정, 웨이포인트 주행 | `engineering:system-design` | Nav2, `robot_localization`, RTK GNSS | 협업 |
| G8 | 장애물 감지·경로 이탈 정지 | 인지 노드, 정지 시험 | `engineering:testing-strategy` | 라이다, 3D 카메라 | 협업 |
| G9 | 작업 대상 인식 (가지, 절단 위치) | 데이터셋, 모델, 평가표 | `engineering:testing-strategy` | YOLO 계열, 라벨링 도구 | 협업 |
| G10 | 경사·전도 기반 동작 제한 | 제한 로직, 시험 | `mech` | IMU, `arm_check.py` | C |
| G11 | 휴대용 조작기와 상태 표시 | 조작기 명세, 화면 | `design:ux-copy`, `design:design-critique` | 무선 비상정지 장치 | 협업 |
| G12 | 로그·원격 진단 | 로그 형식, 진단 절차 | `engineering:debug`, `security-review` | rosbag2, Foxglove | 협업 |
| G13 | CI와 시험 분리 (빠른 계산 / 느린 CAD) | GitHub Actions, 시험 전략 | `engineering:testing-strategy` | GitHub Actions, pytest 마커 | C |

### H. 툴

1차 툴은 전동 가위 1종이며 H6은 2차로 미룬다.

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| H1 | 1차 툴 확정 | 결정 기록 | `analysis` | 현장 인터뷰 | 협업 |
| H2 | 전동 가위 후보 조사와 제어 연결 방법 | 후보표, 샘플 분해 기록 | `research` | 제조사 자료 | 협업 |
| H3 | 절단 반력·진동·질량 측정 | 측정값을 하중 케이스에 반영 | `mech` | 로드셀, 가속도계 | 협업 |
| H4 | 퀵체인저와 전기 접점 | CAD, 커넥터 사양 | `mech`, `circuit` | CadQuery | C |
| H5 | 툴 모듈 CAD | STEP, 질량, 간섭 검토 | `mech` | CadQuery, `motion_check.py` | C |
| H6 | 제초 방식 결정 (팔 끝 예초기 vs 데크) | 결정 기록, 안전 대책 | `analysis`, `operations:risk-assessment` | 시험 절단 | 협업 |

### I. 외장·내환경

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| I1 | 보호 등급 목표와 부품별 씰 방식 | 부위별 IP 표 | `mech` | IEC 60529 | 협업 |
| I2 | 관절 커버·제어함 커버 CAD | STEP | `mech` | CadQuery, FreeCAD | C |
| I3 | 내식·농약 대응 재질 (S45C 사삼산화철, Al 아노다이징, 볼트) | 표면처리 사양 | `research` | 재료 자료 | 협업 |
| I4 | 케이블 보호와 내구 (꼬임 구간, 슬립링 판단) | 사양, 내구 시험 계획 | `circuit` | 케이블 제조사 자료 | 협업 |
| I5 | 경고 표시·비상정지 표시 | 라벨 도안 | `design:ux-copy` | 체크리스트(B2) | 협업 |

### J. 시제품·검증

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| J1 | 설계 검증 계획 (요건 → 시험 → 합격 기준) | 시험 계획서 | `engineering:testing-strategy`, `docs` | Excel | C |
| J2 | EVT 1대 부품 발주·가공 | 발주 목록, 납기표 | `operations:vendor-review`, `xlsx` | MISUMI, 가공 업체 | 협업 |
| J3 | 단품 벤치 시험 (관절, 전원, CAN) | 시험 기록 | `engineering:debug` | 전자부하, 오실로스코프, CAN 분석기 | 협업 |
| J4 | 조립과 질량·무게중심 실측 | 측정값으로 모델 보정 | `mech` | 저울 4점 | 협업 |
| J5 | 주행 시험 (경사, 턱, 선회, 전력) | 측정 대 계산 비교 | `dataviz` | 로거, RTK | 협업 |
| J6 | 팔 시험 (토크, 처짐, 정밀도, 브레이크) | 측정 대 계산 비교 | `dataviz` | 레이저 거리계, 전류 로그 | 협업 |
| J7 | 안전 기능 직접 검증 (정지 거리, 통신 끊김, 전원 차단) | 시험 기록 | `engineering:testing-strategy` | 체크리스트(B2), 줄자, 로그 | 협업 |
| J8 | 환경·내구 점검 (살수, 분진, 요철 주행, 볼트 풀림) | 점검 기록 | `engineering:testing-strategy` | 호스 살수, 토크 렌치 | 협업 |
| J9 | 본인 과수원 시험 (작업 시즌 고려) | 현장 기록, 개선 목록 | `design:research-synthesis` | 본인 과수원 | 협업 |
| J10 | DVT 수정과 재검증 | 변경 기록 | `operations:change-request` | Git, PR | 협업 |

### K. 제작 준비

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| K1 | 설계 동결과 변경 기록 | Git 태그, 변경 기록 | `engineering:documentation` | Git, GitHub | C |
| K2 | 가공품 공차 도면 (하우징, 플랜지, 캠, 블록, 축 등) | PDF, STEP, DXF 세트 | `mech`, `docs` | FreeCAD TechDraw | 협업 |
| K3 | 제작성 검토 (가공 업체 의견 반영) | 수정 목록, 견적 | `operations:vendor-review` | 가공 업체 | 외부 |
| K4 | 통합 BOM·비용 (품번, 구매처, 예비 부품) | BOM 시트 | `xlsx`, `(자작) orchard-misumi-check` | Excel, InvenTree(선택) | 협업 |
| K6 | 조립 순서와 체결 토크 기록 | 조립 노트, 토크표 | `operations:process-doc` | STEP 분해도 | 협업 |

### L. 운용·유지보수

| ID | 작업 | 완료 산출물 | 스킬 | 도구 | 주체 |
|---|---|---|---|---|---|
| L1 | 운용 절차와 안전 수칙 | 시동·정지·툴 교체 절차 | `operations:runbook` | Markdown | C |
| L2 | 정비 주기와 예비 부품 목록 | 정비표, 부품 목록 | `docs`, `operations:runbook` | BOM | C |
| L4 | 고장 대응 절차 | 증상별 점검표, 로그 확인 방법 | `operations:runbook`, `engineering:debug` | 로그 도구 | 협업 |

## 3. 도구 준비

2026-11-06 이 PC에 설치하고 확인한 상태다. 설치와 확인은 스크립트로 다시 할 수 있다.

```bash
powershell -ExecutionPolicy Bypass -File scripts/setup_windows.ps1
```

```bash
wsl -d Ubuntu-24.04 -- bash /mnt/d/orchard-rover/scripts/setup_wsl.sh
```

```bash
.venv/Scripts/python.exe scripts/check_toolchain.py
```

| 구분 | 도구 | 설치 상태 | 동작 확인 | 용도 |
|---|---|---|---|---|
| 기구 | CadQuery 2.8, `.venv` | 있음 | 재생성 스크립트 | 파라메트릭 CAD |
| 기구 | FreeCAD 1.1.4 + CalculiX + gmsh | 설치 | 외팔보 FEA를 보 이론과 비교 (아래), 겹침 부피를 아는 시험 모델로 간섭 검사 확인 | 간섭 확인, `.FCStd`, FEA, 도면 |
| 기구 | `neka-nat/freecad-mcp` 0.1.28 | 설치, `.mcp.json` 등록 | 애드온 RPC 핑·문서 생성·코드 실행. Claude 도구로는 다음 세션부터 | FreeCAD 제어 |
| 전장 | KiCad 10.0.7, `kicad-cli` | 설치 | 예제 보드 ERC/DRC, 거버 | 회로도, PCB |
| 전장 | ngspice 42 (WSL) | 설치 | 분압 회로 계산 일치 | 전원 회로 시뮬레이션 |
| 전장 | KiBot 1.9.1 | 설치 (별도 venv) | KiCad 10 예제 보드에서 거버·드릴 출력. Windows는 KiBot이 실험적이라고 경고 | 제조 파일 자동화 |
| 전장 | WireViz 0.4.1, Graphviz | 설치 | 예제 하네스 도면 | 하네스 |
| 통신 | cantools 45.1 | 설치 | DBC 인코딩·디코딩 왕복 | DBC 처리 |
| 통신 | SavvyCAN V220, `can-utils` (WSL) | 설치 | 실행 파일 확인만. CAN 어댑터 없음 | CAN 분석 |
| 임베디드 | Zephyr 4.5.0, SDK 1.0.1 (WSL) | 설치 | CAN 샘플을 `nucleo_g474re`로 빌드 | MCU 펌웨어 |
| 로봇 | WSL Ubuntu 24.04, Docker | 있음 | 버전 확인 | ROS 2 실행 기반 |
| 로봇 | ROS 2 Jazzy, Nav2, `robot_localization`, `ros_gz_sim`, rosbag2 | 있음 | 패키지 인덱스 확인 | 주행, 시뮬레이션 |
| 로봇 | MoveIt 2, `moveit_servo`, `ros2_control`, `ros2_controllers`, `gz_ros2_control`, `canopen_ros2_control`, `foxglove_bridge` | 설치 | 패키지 인덱스 확인. 실행은 G4~G6에서 | 팔 제어, 하드웨어 연동 |
| 운영 | GitHub CLI | 있음 | 버전 확인 | PR, CI |

**설치하지 않은 것**

| 도구 | 이유 |
|---|---|
| Autodesk Fusion | 2026-11-06 사용자 결정으로 FreeCAD로 통일. 간섭 확인, 모델 보관, 도면을 FreeCAD가 맡는다. 이전 `output/fusion/*.f3d`는 2026-11-06 삭제했다 (git 이력에 남음) |
| STM32Cube | ST 계정 로그인이 필요하고, Zephyr로 대체 가능. F3에서 STM32 전용 기능이 필요해지면 추가 |
| LTspice | ngspice로 대체. 명령줄로 돌릴 수 있어 C 주도 작업(E3, E4)에 맞음 |
| PrePoMax, Elmer | FreeCAD + CalculiX로 시작. 필요할 때 추가 |
| Foxglove 데스크톱 앱 | G12에서 필요할 때 추가. 브리지는 설치함 |
| InvenTree | 선택 항목. 부품 관리가 복잡해지면 추가 |
| `mixelpixx/KiCAD-MCP-Server` | 아래 KiCad 연동 권장대로 `kicad-cli`로 시작 |

**FEA 메시 주의 (C7, D12)**: 8,000×1,000×1,000 mm 외팔보, 끝단 9 MN을 FreeCAD + CalculiX로 풀어 보 이론(굽힘 87.77 + 전단 1.07 = 88.84 mm)과 비교했다. 1차 사면체는 51.01 mm(요소 392개)로 42% 낮게 나왔고, 2차 사면체는 87.77 mm(392개), 87.97 mm(2,923개)로 1% 이내였다. FreeCAD에 들어 있는 예제 메시도 1차라서 36.66 mm가 나온다. 1차 사면체는 굽힘에서 지나치게 뻣뻣해져 안전율을 높게 착각하게 하므로 **구조 해석에는 2차 요소만 쓰고**, 메시를 바꿔 수렴을 확인한다.

**이 앱에서 설치할 때 주의**: Claude 데스크톱 앱은 패키지 앱이라, 앱에서 실행한 프로세스가 `%APPDATA%`, `%LOCALAPPDATA%`에 새로 만든 폴더는 앱 전용 위치로 옮겨지고 앱 안에서만 그대로 보인다. 시작 메뉴로 켠 FreeCAD나 KiCad에서는 보이지 않는다. 그래서 `setup_windows.ps1`은 프로필 파일을 격리 밖인 WSL로 복사하고, `check_toolchain.py`도 WSL에서 확인한다.

**KiCad 연동 권장**: 처음에는 MCP 없이 Claude Code + KiCad + `kicad-cli`로 시작한다. `ProductOfAmerica/mcp-server-kicad`는 2026년 10월 유지보수 모드로 전환하면서, 자체 비교 시험에서 MCP 없이 쓴 쪽의 편집 성공률이 더 높았다고 밝혔다. 시험 규모가 작고 자료가 공개되지 않아 참고 수준이다. 필요해지면 `mixelpixx/KiCAD-MCP-Server`(MIT)를 추가한다. 후속작 Konnect는 AGPL이며 개인 사용은 무료라고 안내한다.

MCP 레지스트리와 플러그인 카탈로그를 검색했지만 이 작업에 맞는 하드웨어 전용 커넥터나 플러그인은 찾지 못했다.

## 4. 프로젝트 스킬

기존 스킬은 범용이라 이 저장소의 절차를 모른다. 아래 스킬을 `.claude/skills/`에 만들었다.

| 스킬 | 역할 | 쓰는 작업 | 현재 |
|---|---|---|---|
| `orchard-regen` | 형상 변경 후 STEP·DXF·URDF·보고서 재생성, 테스트, FreeCAD 간섭 확인과 `.FCStd` 갱신, 문서 수치 대조 | C4, D3, G5 등 모든 CAD 변경 | 스크립트 있음 |
| `orchard-misumi-check` | 품번·치수·가격을 카탈로그와 교차 확인, `docs/misumi-ledger.csv`에 기록 | C6, K4 | 스크립트 있음. 기록은 아직 비어 있음 |
| `orchard-calc-gate` | 모든 안전율·토크·전력 값을 요구사항과 비교해 합격표 생성 | P1 통과 판정 | 스크립트 있음. 29개 항목 모두 판정 코드 연결. 미달 항목은 `output/calc_gate.md` |
| `kicad-review` | `kicad-cli` ERC/DRC, 전압·전류 정격, 보호 회로 점검 | F7, F8 | 스크립트 있음. KiCad 예제로 시험 |
| `orchard-fmea` | 위험원·고장 모드 표 형식과 위험도 산정 규칙 | B4, B6 | 스크립트 있음. 위험도 기준은 제안값으로 사용자 검토 필요 |

## 5. 안전 참고 사항

판매하지 않으므로 검정·인증 절차는 작업에서 뺐다. 아래는 안전 설계의 체크리스트로만 참고한다. 개정 고시 원문과 표준 전문은 아직 읽지 못했다. 농림축산식품부 보도자료와 구판 고시(제2023-01호)까지 읽은 결과는 [안전 체크리스트](safety-checklist.md)에 있다.

- **농업기계 검정기준 개정(보도)**: 2026-11-06 시행. 자율주행 농기계는 장애물, 경로 이탈, 고장을 스스로 인식해 정지하고, 상태를 표시해야 한다. 원격 조작용 휴대 장치에도 안전 기준이 적용된다.
- **전기 농기계(보도)**: 고전압부 접촉 방지, 충전 중 누전과 의도치 않은 작동 방지, 리튬이온 배터리의 온도 변화·과충전·과방전 시험이 들어갔다. 시험 항목은 팩 보호 동작 확인의 참고로 쓴다.
- **ISO 18497**: 2024년판은 Part 1(설계 원칙), Part 2(장애물 보호), Part 3(자율 작업 구역), Part 4(검증)로 나뉜다. 구매는 필수가 아니며 공개된 범위 설명을 참고한다.
- **무선 장치**: 직접 만들기보다 국내 적합성평가를 받은 기성 모듈과 조작기를 쓰는 것을 권장한다.
- **범위가 바뀌는 경우**: 판매, 대여, 다른 사람이나 고용 작업자의 사용, 공공 도로 주행이 생기면 인증과 책임 문제를 다시 검토한다. 자가 사용에 대한 법적 의무 면제 여부는 확인하지 않았다.

## 6. 출처

안전 참고
- [이투데이: 자율주행 농기계 안전기준 (2026-11-05)](https://www.etoday.co.kr/news/view/2644489)
- [뉴스후플러스: 자율주행·전기·수소 농기계 안전기준](https://www.newswhoplus.com/news/articleView.html?idxno=73598)
- [한국사회복지저널: 농업기계 검정기준 고시 개정](https://www.ksw-news.com/news/articleView.html?idxno=3057296)
- [ISO 18497-1:2024](https://scc-ccn.ca/standardsdb/standards/8180534), [ISO 18497-3:2024](https://genorma.com/en/standards/iso-18497-3-2024), [ISO 18497-4:2024](https://genorma.com/en/standards/iso-fdis-18497-4)

도구 (GitHub 수치는 2026-11-05 `gh api` 조회)
- [mixelpixx/KiCAD-MCP-Server](https://github.com/mixelpixx/KiCAD-MCP-Server), [ProductOfAmerica/mcp-server-kicad](https://github.com/ProductOfAmerica/mcp-server-kicad)
- [neka-nat/freecad-mcp](https://github.com/neka-nat/freecad-mcp), [PrePoMax](https://prepomax.fs.um.si/)
- [KiBot](https://github.com/INTI-CMNB/KiBot), [InvenTree](https://github.com/inventree/InvenTree)
- [cantools](https://github.com/cantools/cantools), [SavvyCAN](https://github.com/collin80/SavvyCAN)
- [canopen_ros2_control (Jazzy)](https://docs.ros.org/en/jazzy/p/canopen_ros2_control), [gz_ros2_control](https://github.com/ros-controls/gz_ros2_control)
- [Nav2 문서](https://docs.nav2.org/), [Nav2 dual EKF + navsat 예제](https://api.nav2.org/nav2-jazzy/html/dual__ekf__navsat_8launch_8py_source.html)
- [MKS-SERVO42D-57D](https://github.com/makerbase-motor/MKS-SERVO42D-57D), [VESC bldc](https://github.com/vedderb/bldc)
- [Seeed reBot Arm: ROS 2 + SocketCAN + MoveIt 2 사례](https://wiki.seeedstudio.com/rebot_arm_b601_rs_ros2_integration/)

WireViz, Zephyr, STM32Cube, Elmer, Foxglove, rosbag2, YOLO는 내 지식으로 넣었고 이번 조사에서 최신 상태를 확인하지 않았다.
