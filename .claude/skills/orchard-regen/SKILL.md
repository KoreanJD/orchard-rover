---
name: orchard-regen
description: 과수원 로봇의 형상이나 파라미터를 바꾼 뒤 STEP·DXF·URDF·보고서를 다시 만들고, 테스트와 문서 수치를 대조하고, FreeCAD로 간섭을 확인해 .FCStd를 갱신한다. orchard_rover/ 아래 CAD·파라미터 코드를 고쳤을 때, 커밋이나 PR 전에, "재생성", "output 갱신", "URDF 다시", "FCStd 갱신", "간섭 확인", 문서 수치가 코드와 맞는지 확인할 때 반드시 사용한다. 사용자가 재생성을 언급하지 않아도 형상 변경 작업을 마무리할 때 쓴다.
---

# orchard-regen

형상을 바꾸면 STEP, DXF, URDF, 보고서, 문서 수치, `.FCStd`가 함께 바뀌어야 한다(QA Q1, Q2, Q8). 하나라도 빠지면 다음 작업이 낡은 값을 믿게 된다.

## 1. 재생성과 테스트

```bash
.venv/Scripts/python.exe .claude/skills/orchard-regen/scripts/regen.py
```

전체가 오래 걸리므로 백그라운드로 실행한다. 주요 옵션은 다음과 같다.

| 옵션 | 용도 |
|---|---|
| `--only urdf_export plate_dxf` | 영향 범위가 확실할 때 일부만 실행 |
| `--skip-slow` | `motion_check`, `transport_check` 생략. 작업 중 빠른 확인용. 마무리 전에는 전체를 돌린다 |
| `--skip-tests` | 재생성만 |
| `--keep-noise` | 내용이 같은 파일을 되돌리지 않음 |

스크립트는 다음을 한다.

1. 모듈별 재생성 (`rocker_bogie_cad`, `shoulder_joint`, `arm_assembly`, `base_joint`, `urdf_export` 등 순서대로). 구동체는 커밋 기준인 좌측 로커 12° 자세로 만든다.
2. `output/design_summary.txt`를 `rocker_bogie_params` 보고서로 다시 씀
3. 전체 `pytest`
4. `git`과 비교해 실제 변경과 내용이 같은 파일을 구분하고, 후자는 되돌림. DXF는 도형이 있는 ENTITIES 구역만 비교하고, STEP은 개체 번호가 실행마다 바뀔 수 있어 솔리드 수, 솔리드별 부피, 범위로 비교한다. 형상이 같고 색이나 이름만 달라진 STEP은 내용이 같다고 판정한다.
5. 바뀐 보고서에서 사라진 수치가 README나 `docs/`에 남아 있는지, README의 테스트 개수가 맞는지 점검

종료 코드는 모듈 실패, 테스트 실패, 문서 점검 경고가 있을 때 1이다.

## 2. 결과 해석

**출력 차이는 모두 설명할 수 있어야 한다(Q1).** 고친 부품과 무관한 파일이 바뀌었다면 파라미터 파급이거나 버그이므로 원인을 찾는다. 설명하지 못한 차이는 숨기지 말고 보고한다.

**문서 점검 결과는 후보다.** 예를 들어 `12`가 사라졌다고 나와도 다른 뜻의 12일 수 있다. 해당 줄을 읽고 정말 같은 값일 때만 고친다. 수치를 고칠 때는 코드 출력이 기준이다.

**안전율이 바뀌면** `orchard-calc-gate`도 돌린다.

## 3. FreeCAD 간섭 확인과 `.FCStd` 갱신

STEP이 실제로 바뀐 경우에만 한다. 모델 원본은 CadQuery 코드이고, `.FCStd`는 STEP에서 만든 사본이다. FreeCAD 앱을 켜지 않아도 `freecadcmd`로 돈다.

```bash
.venv/Scripts/python.exe .claude/skills/orchard-regen/scripts/freecad_check.py
```

| `.FCStd` | 원본 STEP |
|---|---|
| `output/freecad/orchard_robot_full.FCStd` | `output/robot/orchard_robot_full.step` |
| `output/freecad/rocker_bogie_assembly.FCStd` | `output/rocker_bogie_assembly.step` |
| `output/freecad/shoulder_assembly.FCStd` | `output/shoulder/shoulder_assembly.step` |

종료 코드는 간섭 없음 0, 간섭 있음 1, 실행 실패 2다. `--step 경로`는 파일 하나만 저장 없이 검사하고, `--no-save`는 `.FCStd`를 쓰지 않는다. `FREECADCMD` 환경 변수로 실행 파일 위치를 바꿀 수 있다.

**간섭 결과는 모두 설명한다.** 1 mm³ 넘게 겹치면 쌍과 부피를 출력한다. 의도한 겹침(나사부, 압입 등)인지 부품별로 확인하고, 설명하지 못하면 형상 문제로 보고한다. 불리언 계산 실패는 간섭 없음으로 치지 않는다. 이 검사는 저장된 자세 하나만 본다. 가동 범위 간섭은 `motion_check`, `transport_check`가 맡는다.

FreeCAD에서 형상을 직접 고치지 않는다. 고친 내용은 재생성 때 사라지므로 CadQuery 코드를 고친다.

## 보고

- 재생성 모듈 수, 테스트 통과 수
- 실제로 바뀐 파일을 부품별로 묶고, 각 변경의 이유
- 고친 문서와, 후보였지만 고치지 않은 항목
- 간섭 확인 결과와 `.FCStd` 갱신 여부

사용자가 요청하지 않으면 커밋하지 않는다.
