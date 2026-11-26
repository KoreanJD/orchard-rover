# Isaac Sim 점검 (자율 주행·제초, 2026-11-24)

`ros/orchard_autonomy` 실행기를 Isaac Sim 5.1 (PhysX) 물리 차체로 돌린다. 결과와 해석은 [docs/autonomy-plan.md](../../docs/autonomy-plan.md) 9절.

## 설치 (이 PC 기준)

- Isaac Sim 5.1 pip 패키지, Python 3.11 가상 환경: `D:\isaacsim\env` (약 11 GB). 6.x 는 VRAM 16 GB 가 필요해 RTX 4070 (12 GB) 에서 못 쓴다.
- 처음 실행 때 NVIDIA Omniverse 라이선스 동의: 환경 변수 `OMNI_KIT_ACCEPT_EULA=YES`.
- RTX 렌더러는 드라이버 610.88 에서 시작 중 죽는다 (`rtx.scenedb.plugin`). 화면이 필요 없으니 렌더러 없이 PhysX 만 올리는 `physics_only.kit` 를 쓴다.

## 실행

```powershell
$env:OMNI_KIT_ACCEPT_EULA = "YES"
D:\isaacsim\env\Scripts\python.exe sim\isaac\orchard_isaac.py --mount inv --slope 8 --bump 0.03 --out r.json
```

| 옵션 | 뜻 |
|---|---|
| `--rows`, `--length`, `--seed` | 과수원 (sim.make_world) |
| `--slope`, `--cross` | 열 방향·가로 경사 (°) |
| `--bump` | 지면 굴곡 진폭 (m) |
| `--mu` | 지면 마찰 (젖은 풀 0.4) |
| `--mount up\|inv\|tilt` | 라이다 바로 / 뒤집어 (기본 설계) / 앞 25° 숙임 |
| `--person` | 첫 열 동쪽 통로 가운데 사람 |
| `--out`, `--path` | 결과 JSON, 궤적 JSON |

- `calib_drive.py`: 지령 (v, ω) 대비 실제 속도·각속도, 정지 중 밀림.
- `calib_sweep.py`: 휠 감쇠·마찰·접지 모양·디퍼렌셜 미믹별 선회 응답.
- `park_check.py`: 정지 중 위치 유지 (평지, 8° 경사).
- `spawn_check.py`: 경사·가로 경사에 맞춰 놓고 5 s 직진 (뒤집힘·미끄러짐 없음 확인).

## 모형

- 차체: 6 휠 로커-보기, 디퍼렌셜 바는 미믹 조인트, 133.75 kg, CG 0.60 m, 휠 속도 구동 (80 N·m 한도), 지령 0 이면 휠 위치 유지.
- 지면: `lidar3d.Terrain` 을 0.25 m 삼각망으로. 줄기는 고정 원기둥 (부딪힘). 풀·사람은 라이다 점에만.
- 라이다: `lidar3d` (Mid-360 시야, 비반복 주사를 균일 난수 1만 점으로) 를 물리 자세에서 쏜다. RTX 라이다가 아니다.
- 한계: PhysX 마찰은 휠 앞뒤·옆을 따로 잘라 스키드 선회 저항을 크게 본다 (0.3 m/s 에서 지령 ω 의 13 %). 실차 값은 현장 시험 AU-T3 에서 잰다. 풀 밟힘·흙 침하·타이어 변형 없음.
