---
name: orchard-misumi-check
description: 코드와 문서에 쓴 MISUMI 품번의 치수·가격을 카탈로그와 교차 확인하고 확인 기록을 남긴다. 품번을 새로 넣거나 바꿀 때, 구매품 치수를 CAD에 반영할 때, 레일 체결(C6)을 검토할 때, BOM(K4)을 만들거나 발주(J2) 전에, "미스미 확인", "품번 맞아?", "가격 다시 봐줘"라고 할 때 반드시 사용한다. 기억이나 코드 주석의 치수를 믿지 말고 이 절차로 확인한다.
---

# orchard-misumi-check

구매품 치수가 틀리면 가공품까지 다시 만들어야 하므로(QA Q3), 코드의 값을 카탈로그와 대조하고 언제 무엇을 봤는지 기록한다.

## 절차

**1. 현황 뽑기**

```bash
.venv/Scripts/python.exe .claude/skills/orchard-misumi-check/scripts/scan_parts.py
```

코드와 문서에서 품번을 찾아 확인 기록 `docs/misumi-ledger.csv`와 비교한다. 상태는 `미확인`(기록 없음), `오래됨`(180일 넘음), `확인됨`이다.

인자 없이 전체를 돌리거나, `--part BGRBB` 처럼 일부만 볼 수 있다. 정규식에 없는 새 시리즈를 쓰면 `scan_parts.py`의 `PATTERNS`에 추가한다.

**2. 카탈로그 확인**

`kr.misumi-ec.com` 품번 페이지를 내장 브라우저로 연다(`mcp__Claude_Browser__*`). 사이트에 로그인하거나 장바구니에 담지 않는다. 카탈로그 값이 페이지에서 읽히지 않으면 `확인 불가`로 남기고 사용자에게 알린다. 추측으로 채우지 않는다.

**3. 코드 값과 대조**

코드가 실제로 쓰는 치수만 비교한다. 품번 페이지의 모든 값을 옮길 필요는 없다. 주로 볼 곳은 다음과 같다.

- `orchard_rover/rocker_bogie_params.py`: `BEARINGS`, `BEARING_HOLDERS`, `WHEELS`, 칼라·홀더 치수
- `orchard_rover/shoulder_joint.py`: 가스 스프링
- `orchard_rover/arm_check.py`: 프로파일 단면값
- `orchard_rover/base_joint.py`: 프레임 절단 목록

**4. 불일치 처리**

불일치는 임의로 코드를 고치지 않고 사용자에게 먼저 보고한다. 치수를 바꾸면 간섭과 안전율이 달라지므로, 수정 후 `orchard-regen`을 돌린다. Q3 기준에 따라 해당 치수를 고정하는 테스트도 추가한다.

**5. 기록**

`docs/misumi-ledger.csv`에 한 행씩 추가하거나 갱신한다.

```csv
part,checked_on,source_url,values_checked,matches_code,price_krw,note
BGRBB6004DD-40,2026-11-05,https://kr.misumi-ec.com/...,"L40 T11 H77 D50 pcd64 M6",yes,43920,
```

`matches_code`는 `yes`, `no`, `unverifiable` 중 하나다. 가격은 수량에 따라 달라지므로 1개 기준으로 적고 날짜를 남긴다. 추정 가격이면 `note`에 적는다(예: DD는 ZZ×1.1 추정).

## 주의

- 코드 주석이 언급하는 `misumi_parts.md`는 저장소에 없다. 근거로 삼지 말고 이 기록을 쓴다.
- MISUMI가 아닌 일반 규격(6002 베어링, 스냅링 JIS 규격 등)도 Q3 대상이다. 이런 값은 제조사 데이터시트로 확인하고 같은 기록에 적는다.
- 판매 중단, 품번 체계 변경, 납기가 긴 품목은 BOM과 발주에 영향을 주므로 `note`에 적어 보고한다.
