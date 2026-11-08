---
name: orchard-calc-gate
description: 과수원 로봇의 안전율·토크·전력·전도 계산값을 요구사항(S·Q 목표)과 비교해 합격표를 만든다. "P1 통과 판정", "게이트 돌려줘", "안전율 전부 확인", "지금 뭐가 미달이야", 파라미터나 질량을 바꾼 뒤 설계가 여전히 기준을 만족하는지 볼 때, 설계 동결 전, 또는 docs/design-targets-qa.md의 판정 값을 갱신할 때 반드시 사용한다. 값 하나만 궁금해 보여도 이 스킬로 표를 뽑아 확인한다.
---

# orchard-calc-gate

코드에서 계산한 값을 목표와 비교해 `output/calc_gate.md`에 합격표를 쓴다. P1 통과 조건인 "모든 안전율·토크가 코드로 판정"을 확인하는 도구다.

## 실행

```bash
.venv/Scripts/python.exe .claude/skills/orchard-calc-gate/scripts/calc_gate.py
```

- 판정 항목은 [assets/gates.toml](assets/gates.toml)에 있다.
- 종료 코드: 전부 통과 0, `미달` 또는 `미구현`이 하나라도 있으면 1.
- `--case`로 시나리오를 고른다(`gates.toml`의 `[cases]`). 현재 설계 판정은 `--case 6wd-real-arm`이다. `default`는 2WD 78 kg, `94kg`는 팔 15 kg 가정이다. 팔 질량 시트가 바뀌면 이 케이스의 `arm_mass_kg`도 고친다.

## 판정 읽는 법

| 판정 | 뜻 | 할 일 |
|---|---|---|
| `통과(계산)` | 현재 모델 계산으로 통과. 실물 확인은 아님 | 측정 항목은 J 단계에서 재확인 |
| `미달` | 계산이 기준에 못 미침 | 해당 WBS 작업(예: C5)으로 연결해 보고 |
| `미구현` | 판정 코드가 아직 없음 | 빠진 모듈을 담당 WBS 작업으로 연결해 보고 |

`미구현`을 `통과`로 뭉뚱그리지 않는다. P1은 이 항목까지 코드로 판정되어야 끝나므로, 남은 개수가 곧 P1까지의 남은 거리다.

## 항목을 추가하거나 바꿀 때

새 계산 함수가 생기면(`traction_check.py`, `cycloid_check.py`, `mass_budget.py` 등) `gates.toml`의 해당 항목에 `expr`을 채워 `미구현`을 없앤다.

- `limit`은 [docs/design-targets-qa.md](../../../docs/design-targets-qa.md)의 값과 같아야 한다. 목표를 바꾸려면 문서를 먼저 바꾸고 이유를 남긴다. 표를 통과시키려고 `limit`만 낮추면 게이트가 의미를 잃는다.
- `expr`은 `p`(SuspensionParams), `sf`(`p.safety_factors()`), `arm`(`orchard_rover.arm_check`), `tip`(`orchard_rover.tip_speed`)를 쓸 수 있는 파이썬 식이다.

## 보고

표 전체를 옮기지 말고 `미달` 항목과 담당 WBS 작업, `미구현` 개수를 요약한다. 값이 문서의 "현재" 칸과 다르면 어느 쪽이 맞는지 확인해 알린다.
