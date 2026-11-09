# 제작 버전 태그와 산출물 매니페스트 (K1)

작성: 2026-11-09 · 코드: `orchard_rover/manifest.py` · 테스트: `tests/test_manifest.py` · 관련: [진척 계획](completion-plan.md), `orchard-regen` 스킬

K1 QA는 `자동` "제작 버전 태그와 산출물 일치"다. 발주·가공·조립에 쓴 도면과 STEP이 어느 커밋에서 나왔는지 태그로 고정하고, 매니페스트(파일 목록, 해시, 생성 코드)로 지금 `output/`이 그 태그와 같은지 자동으로 판정한다.

## 1. 태그 규칙

```
build/s<단계>-r<회차>        예: build/s1-r01, build/s2-r03
```

| 부분 | 뜻 |
|---|---|
| `s1`~`s3` | 제작 단계. 1 = 팔 J2·J3 시험대, 2 = 구동부·전원·차체, 3 = 통합 (budget-plan 6절과 같음) |
| `r01`~`r99` | 그 단계에서 밖으로 나간 산출물 묶음의 회차. 업체에 도면을 보내거나, 부품을 가공·주문하거나, 조립을 시작할 때마다 하나 올린다 |

- 태그는 주석 태그(`git tag -a`)로 만들고 메시지에 무엇을 위해 냈는지(업체, 부품 번호 범위)를 적는다.
- 같은 태그를 옮기지 않는다. 고치면 다음 회차를 만든다.
- 다음 회차 번호: `python -m orchard_rover.manifest next-tag 1`
- 형식 검사는 `manifest.parse_tag()`다. 대문자, 한 자리 회차, `r00`은 거부한다.

## 2. 매니페스트

`python -m orchard_rover.manifest write --tag <태그> --out builds/<태그의 / 를 - 로>.json`

| 필드 | 내용 |
|---|---|
| `tag`, `created` | 태그, 만든 시각 |
| `git.commit`, `git.branch`, `git.dirty` | 만든 순간의 HEAD, 커밋 안 된 변경 유무 |
| `files[].path` | `output/` 기준 상대 경로. `.gitignore`와 같은 제외 (`*.FCBak`, `*.tmp`, `arm/frames/`, `_*.png`) |
| `files[].sha256` | 파일 바이트 그대로 |
| `files[].content_sha256` | STEP의 FILE_NAME 헤더(시각)와 DXF의 ENTITIES 밖을 뺀 해시. 같은 코드로 다시 만들면 같다 (`orchard-regen` 비교 규칙과 같음) |
| `files[].generator` | 그 파일을 만드는 명령 (`manifest.RULES`). 규칙에 없으면 `미지정` |

생성 코드가 없는 이전 산출물 3개(`shoulder/preview.png`, `shoulder/cycloid_internals.png`, `arm/trajectory.gif`)는 "생성 코드 없음"으로 표시한다. 지금(2026-11-09) `output/` 232개 파일이 모두 규칙에 걸린다 (테스트 `test_every_repo_output_file_has_a_generator`).

## 3. 판정 (`자동`)

`python -m orchard_rover.manifest verify --manifest builds/build-s1-r01.json --tag build/s1-r01`

차이가 있으면 종료 코드 1이고 줄마다 원인이 나온다.

| 문제 | 뜻 |
|---|---|
| `changed: <경로>` | 내용 해시가 다르다. 태그 뒤 형상·문서가 바뀌었다 |
| `missing:`, `extra:` | 파일이 없어졌거나 새로 생겼다 |
| `unmapped:` | 생성 규칙이 없는 파일. `RULES`에 넣는다 |
| `manifest: 커밋되지 않은 변경…` | 더러운 작업 트리에서 만든 매니페스트. 태그와 일치를 보장 못 함 |
| `tag: …` | git 태그가 없거나, 매니페스트 커밋과 다른 커밋을 가리킨다 |

과거 회차를 확인할 때는 그 태그를 별도 작업 트리로 꺼내 `--root`로 준다 (지금 작업 트리를 바꾸지 않는다).

## 4. 절차 (발주·가공 전)

1. `orchard-regen` 스킬로 전체 재생성, pytest 통과, 문서 수치 대조.
2. 사용자 허락을 받아 커밋한다 (커밋은 사용자 요청 때만).
3. `next-tag`로 번호를 받고 `git tag -a build/sN-rNN -m "<업체>, <부품 범위>"`.
4. `manifest write --tag …`로 `builds/`에 매니페스트를 쓴다. 이때 작업 트리가 깨끗해야 `dirty: false`다.
5. `manifest verify --tag …`가 "일치"인지 본다.
6. 매니페스트 파일을 다음 커밋으로 남긴다 (사용자 허락). 태그 커밋에는 매니페스트가 없고, 매니페스트가 태그 커밋을 가리킨다.
7. 업체에 보내는 도면 묶음·의뢰서와 부품 라벨에 태그를 적는다 (예: `build/s1-r01 AM-j2-03`).

## 5. 한계

- 태그 생성, 커밋, 푸시는 하지 않았다 (사용자 허락 필요). 그래서 지금 실제 회차는 없다. K1 `자동` 판정은 첫 태그 뒤 `verify`가 통과해야 끝난다.
- FreeCAD `.FCStd`, PNG, PDF는 바이트 해시만 의미가 있다. 다시 만들면 내용이 같아도 `changed`가 될 수 있다. 그때는 그 파일을 다시 만든 이유를 커밋 메시지에 적고 다음 회차로 간다.
- CI 연결은 하지 않았다 (`gates.toml`, CI 설정은 통합 때).
