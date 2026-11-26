"""자율 주행·자율 제초 파라미터 (2026-11-24, docs/autonomy-plan.md). 모든 값 `잠정`, 측정 없음.

좌표: base_link (x 앞, y 왼쪽, 차체 가운데). 예초 장치는 오른쪽이라 제초할 열은 늘 로봇 오른쪽 (y < 0) 에 있다.
치수 출처는 orchard_rover/weeder.py (BODY_HALF_W 591, 열 선 900, mount_x 350, 슬라이드 450..950) 와
ros/orchard_bringup/config/controllers.yaml (가감속·각속도 한도). 시험 (tests/test_autonomy.py) 이 대조한다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Tuple


@dataclass(frozen=True)
class Robot:
    body_half_w: float = 0.591        # 앞 포크 바깥 면 (weeder.BODY_HALF_W)
    front_x: float = 0.65             # 차체 앞 끝 (휠·범퍼, 잠정)
    rear_x: float = -0.65
    head_x: float = 0.35              # 예초 헤드 중심 X (weeder.P.mount_x)
    head_r: float = 0.175             # 줄날 반경 (head_d 350)
    slide_min: float = 0.45           # 차체 옆면 → 헤드 중심 (슬라이드 행정)
    slide_max: float = 0.95
    row_gap: float = 0.90             # 차체 옆면 → 열 선 (weeder-design 2절)
    v_weed: float = 0.25              # 제초 주행 (SF-15 상한, weeder dodge_check)
    v_patrol: float = 0.50            # 순찰·빈 통과 (S5 작업 중 0.5)
    v_turn: float = 0.30              # 머리땅 회전 길
    w_max: float = 0.567              # controllers.yaml angular.z
    w_pivot: float = 0.40             # 제자리 회전 (잔디 상함 줄이려 낮춤)
    a_max: float = 0.5                # controllers.yaml linear.x
    a_brake: float = 1.0
    slide_rate: float = 0.30          # 헤드 서보 슬라이드 속도 한도 (m/s, 비킴 0.8 보다 낮게)
    lidar_x: float = 0.55             # 라이다 자리 (앞 적재대 앞, 높이 0.9 m 가정)
    lidar_z: float = 0.90
    # 2026-11-24 Isaac 점검: Mid-360 을 뒤집어 단다 (롤 180°, 시야 +7 ~ −52°). 바로 달면 아래 시야 −7° 라
    # 줄기 띠 (0.25~0.60 m) 를 3.9 m 안쪽에서 기둥으로 못 보고 열을 못 찾는다 (docs/autonomy-plan.md 9절)
    lidar_roll: float = 3.141592653589793
    lidar_pitch: float = 0.0
    # 자기 몸 점 거르기 (뒤집으면 휠·포크·예초 헤드가 보인다): 차체 상자 + 여유, 헤드 띠 (x head_x ± self_head_dx)
    self_margin: float = 0.08
    self_head_dx: float = 0.30
    self_front_margin: float = 0.04  # 앞 끝 (거리 잡음 2σ)

    @property
    def center_to_row(self) -> float:
        """차체 가운데 → 열 선 (1.491 m)."""
        return self.body_half_w + self.row_gap


@dataclass(frozen=True)
class RowDetect:
    slice_z: Tuple[float, float] = (0.25, 0.60)   # 줄기 높이 띠 (방추형 첫 가지 0.6~0.8 m 아래, 풀 위)
    # 뒤 3 m 까지 (뒤집어 단 Mid-360 은 360° 를 본다. 2026-11-24 Isaac: 앞 줄기 하나만 보일 때 뒤 줄기로 버틴다)
    x_window: Tuple[float, float] = (-3.0, 6.0)
    gate_init: float = 0.60           # 처음 찾기: 열 선 예상 ± 이 값
    gate_track: float = 0.30          # 추적 중: 예측 선 ± 이 값
    cell: float = 0.08                # 묶기 격자 (m)
    max_extent: float = 0.40          # 줄기·말뚝 한 덩이 크기 상한
    min_z_extent: float = 0.18        # 3D 점일 때 덩이 높이 폭 하한
    top_margin: float = 0.07          # 그리고 덩이 꼭대기가 띠 위 끝 (0.60) − 이 값보다 높아야 줄기 (풀은 대개 낮다)
    min_pts: int = 3
    inlier_tol: float = 0.10
    min_inliers: int = 3
    max_heading: float = 0.44         # 25°
    trunk_bias: float = 0.05          # 앞면 점 덩이 가운데 → 줄기 중심 (보이는 반원 가운데 ≈ 0.64 r, r 0.05~0.10)
    ransac_iter: int = 80
    max_heading_jump: float = 0.35    # 가설 기울기 − 예측 기울기 상한 (처음 찾기, 회전 뒤 방향 오차 20° 까지)
    heading_jump_track: float = 0.08  # 추적 중 (차체 방향은 한 주기에 이만큼 안 바뀐다)
    prior_weight: float = 1.5         # 예측에서 gate 만큼 벗어난 가설의 벌점 (안쪽 점 수 단위)
    ground_cell: float = 0.25         # 땅 분리 칸 (lidar3d.above_ground). 0.5 면 굴곡 (국부 기울기 0.3) 에 칸 안 땅이 15 cm 달라 섰다
    ground_clamp: float = 0.25        # 칸 땅 추정을 바퀴 접지면 ± 이 안으로


@dataclass(frozen=True)
class Follow:
    lookahead: float = 1.2
    k_quality_slow: float = 0.5       # 품질 낮으면 이 비율로
    lat_slow: float = 0.15            # 옆 오차가 이보다 크면 속도 반
    lat_stop: float = 0.40            # 이보다 크면 정지 (SF-14 경로 이탈 0.5 m 보다 안쪽)
    # 각속도 되먹임 (2026-11-24 Isaac: 6 휠 스키드 조향은 지령 ω 의 13~70 % 만 돈다). 자이로로 잰 ω 로 PI 보정,
    # 그래도 모자라면 전진 속도를 줄여 곡률을 지킨다
    yaw_kp: float = 0.8
    yaw_ki: float = 1.5
    yaw_i_max: float = 0.4            # 적분 몫 상한 (rad/s)
    yaw_tau: float = 0.3              # 실제 ω 거르기 (s)
    yaw_slow_min: float = 0.25        # 곡률 못 지킬 때 속도 하한 비율


@dataclass(frozen=True)
class Guard:
    t_sense: float = 0.20             # 라이다 10 Hz 두 바퀴 (persist 2)
    t_react: float = 0.20             # SBC 판단 + 링크 + 제동 시작 (SF 2절 0.2 s)
    decel: float = 1.0                # 보수적 감속 (μ 0.4 접지 한계 3.9 의 1/4)
    margin: float = 0.30
    side_margin: float = 0.10         # 몸체 옆 여유
    warn_factor: float = 2.0          # 경고장 = 정지장 × 2 → 0.10 m/s 로 줄임
    v_creep: float = 0.10
    obstacle_z: Tuple[float, float] = (0.15, 0.70)   # 땅 풀 위, 수관 아래 (guard.py 머리말)
    min_pts: int = 4                  # 한 덩이 점 수 (튀는 점 무시)
    persist: int = 2                  # 연속 몇 번 보여야 장애물
    row_lost_s: float = 1.0           # 열을 못 보면 정지 (0.25 m/s 에서 0.25 m)
    geofence_margin: float = 0.0
    path_dev_stop: float = 0.50       # SF-14 경로 이탈 0.5 m
    hdop_ok: float = 0.10             # RTK 수평 오차 (m) 이하일 때만 머리땅 회전
    fix_wait_s: float = 10.0          # 회전 앞에서 fix 를 기다리는 시간, 넘으면 정지 래치
    head_stop_s: float = 3.0          # SF-15 헤드 정지 3 s


@dataclass(frozen=True)
class Plan:
    exit_len: float = 1.5             # 열 끝 나무 → 회전 시작
    turn_r: float = 1.2               # 호 회전 최소 반경 (6WD 미끄럼 조향, 잠정). 옆 거리 d ≥ 2R 이면 반경 d/2 반원
    swap_s: float = 300.0             # 팩 교체 (조작자)
    pack_wh: float = 1080.0
    usable: float = 0.80
    p_weed: float = 587.0             # weeder-design 7절
    p_patrol: float = 277.0
    p_turn: float = 300.0
    edge_alleys: bool = True          # 첫 열 서쪽·끝 열 동쪽 바깥 통로를 다닐 수 있음
    weekly_h: float = 5.5             # 주 1회 작업 (weeder-design 1절)


@dataclass(frozen=True)
class AutoConfig:
    robot: Robot = field(default_factory=Robot)
    rows: RowDetect = field(default_factory=RowDetect)
    follow: Follow = field(default_factory=Follow)
    guard: Guard = field(default_factory=Guard)
    plan: Plan = field(default_factory=Plan)


DEFAULT = AutoConfig()
