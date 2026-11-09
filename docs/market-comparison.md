# 기성품 비교 (A2)

작성: 2026-11-09 · 상태: 공개 자료 비교, **견적·문의 없음** · 조회일: 모든 출처 2026-11-09 · 관련: [사용 정의](usage-definition.md) (A1), [예산](budget-plan.md), [설계 목표](design-targets-qa.md)

A2 합격 기준(`검토`)은 후보 3개 이상을 가격, 기능, 지형 대응으로 비교하는 것이다. 아래 5개 상용품과 대체 수단 1개를 같은 칸으로 비교했다. 판매처 게시가는 지역·세금·옵션에 따라 다르고, 기사 속 가격은 시점이 오래됐다. **가격은 모두 `잠정`이다.** 환율은 BOM과 같은 1 USD = 1,400 원, 그리고 어림 1 EUR = 1,500 원, 1 GBP = 1,850 원으로 바꿨다 (`잠정`).

## 1. 비교표

| 항목 | 이 로봇 (직접 제작) | Burro (Gen 8.x) | AgileX Bunker Pro | 대동 RT100 | Naïo TED | PeK Slopehelper |
|---|---|---|---|---|---|---|
| 종류 | 6WD 로커-보기 + 6축 팔 + 전동 가위 | 사람 따라가는 운반 플랫폼 | 궤도형 개발용 플랫폼 (팔 없음) | 과수원 운반 로봇 | 포도밭 걸침형 제초 로봇 | 포도밭·과수원 다목적 궤도 로봇 |
| 가격 | 예산 한도 2,070만 원 (BOM 1,855만 원, 예비비 포함) | US$23,900 (agtecher 지표가), US$24,500 (RobotShop 게시가) → 약 3,350~3,430만 원 | £13,757.75 (Bunker Pro, RoboSavvy 게시, 검색 요약) → 약 2,550만 원. Bunker Pro 2.0 €22,200 (세금 포함, MyBotShop) → 약 3,330만 원 | 공개가 없음 | €175,000 목표가 (2020 기사, 출시 때 30% 인하 제안) → 약 2.6억 원 | US$85,000~160,000 (2021 회사 발언, 기사 재인용) → 약 1.2~2.2억 원 |
| 가격 근거 | `budget-plan.md` | 판매처 게시, 날짜 없음 | 판매처 게시. RoboSavvy 쪽 페이지는 조회 시 404 | 기사에 가격 없음 | 업계지 기사 | 업계지 프로필 |
| 전정 (가지 자르기) | **함** (팔 끝 가위, 0~2.0 m) | 안 함 | 안 함 (팔은 따로 사서 통합) | 안 함 | 안 함 (제초·순 제거 작업기) | 작업기 장착형, 전정 팔 아님 |
| 운반 | 안 함 (팔 끝 3 kg) | 226 kg 적재 | 120 kg | 300 kg, 덤프 40°, 리프트 52 cm | 작업기 600 kg 들어올림 | 작업기 견인·장착 |
| 조작·자율 | 1차 원격 조작, 자율 2차 | 사람 추종, 경로 반복, 원격 | 원격·CAN 개발용 | 유선 추종 (TS), 3D 카메라·라이다·RTK 음성 모델 (TA), 장애물 정지 | GNSS RTK 자율, 지도 필요 | 자율 |
| 경사 | 15° 등판·15° 내리막 정지 (계산) | 게재 없음 | 30° (무부하), 2.0은 25° 만재 | 게재 없음 | 20% (약 11°, 공식), 30% (유통·기사) | 게재 확인 못 함 |
| 턱 | 100 mm (계산) | 게재 없음 | 180 mm (무부하) | 게재 없음 | 게재 없음 | 게재 없음 |
| 폭·질량 | 1,182 mm, 140 kg 한도 | 146 kg | 150 kg (2.0은 225 kg) | 게재 확인 못 함 | 2.1 t, 폭 142~190 cm | 게재 확인 못 함 |
| 전원·시간 | 36 V 1,080 Wh, 2 h (계산) | LFP 교체형, 최대 12 h | 48 V 60 Ah, 3 h (무부하) | 게재 확인 못 함 | 전기, 하루 작업 | 게재 확인 못 함 |
| 방수 | 외부 IP54, 제어함 IP65 목표 | IP65 | IP67 | 게재 확인 못 함 | 게재 확인 못 함 | 게재 확인 못 함 |
| 국내 구입·정비 | 직접 | 수입, 해외 판매처 | 수입 유통 | 국내 (대리점, 렌탈 계획 보도) | 수입 | 수입 |

**대체 수단 (사람 + 전동 가위)**: 같은 마끼다 DUP361Z를 사람이 쓰면 가위 값(약 45만 원, BOM TL-01, `잠정`)만 든다. 로봇이 이보다 나은 점은 작업자 팔 부담과 반복 작업이고, 속도가 나은지는 측정 전이다 (J10).

## 2. 판단

1. **같은 일을 하는 기성품을 찾지 못했다.** 5개 모두 운반·제초·작업기 견인용이다. 지면 주행과 팔 전정을 함께 하는 공개 판매품은 이번 조사에 없었다.
2. **운반만 필요하면 기성품이 낫다.** 대동 RT100(국내 정비)과 Burro는 300 kg, 226 kg을 싣는다. 이 로봇은 운반 기능이 없다. A1에서 운반이 주 작업이면 직접 제작 근거가 약해진다.
3. **플랫폼을 사서 팔을 얹는 안**은 Bunker Pro 게시가 약 2,550만 원만으로 이 로봇의 예산 한도 2,070만 원을 넘는다. 팔·가위·전장 통합은 그대로 남는다. 팔 가격은 조사하지 않았다 (견적 필요). 궤도형은 과수원 초생지를 더 상하게 할 수 있다 (판단, 측정 없음).
4. **자율 상용기(TED, Slopehelper)는 가격대가 한 자리 다르다** (1.2억 원 이상). 면적이 크고 제초가 주 작업이면 임대·작업 대행을 같이 검토한다.
5. **직접 제작의 위험**: 안전 인증이 없다 (B2), 실측이 하나도 없다, 정비를 스스로 해야 한다 (L2, L4). 비교표의 이 로봇 칸은 전부 계산값이다.

결론 (`잠정`): 전정이 주 작업이면 직접 제작이 유일한 안이고 가격도 기성 플랫폼 + 팔보다 낮다. 운반이 주 작업이면 RT100류 구매가 낫다. A1 답(작업 종류와 빈도)으로 확정한다.

## 3. 확인 못 한 것

- 대동 RT100 가격과 경사 사양. 판매처 문의가 필요하다 (사용자 일, 연락은 하지 않았다).
- Burro, Bunker Pro의 국내 공급가, 관세·배송.
- Slopehelper의 현재 판매 여부와 가격 (2021 발언 이후 확인 못 함).
- 국내 과수원 전정 로봇 시제품 (연구 단계 기사만 있고 판매품 확인 못 함).

## 4. 출처 (조회 2026-11-09)

- Burro: [RobotShop Burro Generation 8.2](https://robotshop.com/products/burro-burro-generation-82) (검색 결과의 게시가 US$24,500, 페이지 본문은 조회 제한으로 못 읽음), [agtecher Burro Gen 8.2](https://agtecher.com/robotics/burro-generation-8-2-cutting-edge-collaborative-robo) (US$23,900 지표가, 226 kg, 2.25 m/s, 12 h, IP65, 146 kg), [Future Farming Burro](https://futurefarming.com/burro) (US$25,000~85,000 범위)
- AgileX: [Trossen Robotics Bunker Pro 사양](https://docs.trossenrobotics.com/agilex_bunker_pro_docs/specifications.html) (120 kg, 150 kg, 1.5 m/s, 30°, 180 mm, 48 V 60 Ah, 3 h, IP67, CAN), [RoboSavvy Bunker Pro](https://robosavvy.co.uk/agilex-bunker-pro.html) (검색 요약 £13,757.75, 조회 시 404), [MyBotShop Bunker Pro 2.0](https://www.mybotshop.de/AgileX-Bunker-Pro-20_2) (검색 요약 €22,200 세금 포함), [AgileX Bunker Pro 2.0](https://global.agilex.ai/products/bunker-pro) (검색 요약 25° 만재, 225 kg)
- 대동 RT100: [아시아경제 영문 2025-06-13](https://www.asiae.co.kr/en/article/2025061307023375891), [머니투데이 2024-11-17](https://www.mt.co.kr/future/2024/11/17/2024111511212572004) (300 kg, 덤프·리프트), [다음 뉴스 2025-08-12](https://v.daum.net/v/20250812080216443) (RT100 TA: 3D 카메라, 라이다, RTK)
- Naïo TED: [Naïo 공식 TED](https://www.naio-technologies.com/en/ted-robot/) (6.5 ha/일, 600 kg 리프트, RTK), [Future Farming TED](https://futurefarming.com/naio-ted-mechanical-weeding-and-cultivation), [IWC Canopy 기사](https://www.internationalwinechallenge.com/Canopy-Articles/updated-robot-roams-french-vineyards.html) (€175,000 목표가, 2020)
- Slopehelper: [Future Farming PeK Slopehelper](https://futurefarming.com/pek-automotive-slopehelper-vineyard-and-orchard-robot) (US$85,000~160,000, 2021 발언)

검색 요약으로만 본 값(RoboSavvy, MyBotShop, AgileX 2.0, RobotShop 가격)은 원문 페이지를 직접 읽지 못했다. 견적 때 판매처에서 다시 확인한다.
