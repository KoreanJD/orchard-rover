"""라이다로 오른쪽 나무 열 선 찾기와 추적 (2026-11-24).

입력은 base_link 평면 점 (N, 2) 이다. 3D 라이다 (Mid-360) 점 구름에서 줄기 높이 띠 (params.RowDetect.slice_z) 만
잘라 넘긴다. 순서:
1. 창: 앞뒤 x_window, 옆은 예상 열 선 ± gate (처음은 넓게, 추적 중은 좁게)
2. 격자 연결 성분으로 점을 덩이로 묶고, 줄기·말뚝 크기 (max_extent) 를 넘는 덩이 (덤불, 사람) 와 점이 적은 덩이를 뺀다.
   점에 높이가 있으면 (N, 3) 높이 폭이 min_z_extent 보다 작은 덩이 (키 작은 풀 덩이) 도 뺀다: 줄기는 띠 위아래로
   이어진 기둥이고 풀은 띠 아래쪽에만 있다. 평면 줄기 띠만으로는 열 밑 풀 덩이와 줄기를 못 가른다 (시뮬 7절)
3. 덩이 가운데를 라이다에서 멀어지는 쪽으로 trunk_bias 만큼 밀어 줄기 중심으로 (앞면만 보이므로)
4. RANSAC 직선 (y = a + b x) → 안쪽 점으로 최소 제곱 다시 맞춤. 가설 점수 = 안쪽 점 수 − 예측 선과의 차이 벌점
   (열 밑 키 큰 풀 덩이도 줄기 크기라 후보에 섞인다. 안쪽 점 수가 같으면 예측에 가까운 선을 고른다)
5. RowTracker: 주행 거리·회전으로 선을 예측하고 관측과 섞는다 (2 상태 칼만). 관측이 없으면 예측만 하고 나이를 센다

열 선이 직선이라는 가정은 창 길이 (7 m) 안에서만 쓴다. 휘어진 열은 추적이 따라간다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Dict, List, Optional, Tuple

import numpy as np

from .params import DEFAULT, AutoConfig


@dataclass(frozen=True)
class RowLine:
    """base_link 에서 열 선 y = a + b x."""
    a: float
    b: float

    def y_at(self, x: float) -> float:
        return self.a + self.b * x

    def dist(self, x: float, y: float) -> float:
        """점 (x, y) 에서 선까지 부호 있는 거리 (선 왼쪽 +)."""
        return (y - self.a - self.b * x) / math.sqrt(1.0 + self.b * self.b)

    @property
    def heading(self) -> float:
        return math.atan(self.b)

    def moved(self, dx: float, dyaw: float, dy: float = 0.0) -> "RowLine":
        """로봇이 (dx, dy) 옮기고 dyaw 돈 뒤 새 base_link 에서 본 같은 선."""
        p0 = np.array([0.0, self.a])
        d = np.array([1.0, self.b]) / math.hypot(1.0, self.b)
        c, s = math.cos(-dyaw), math.sin(-dyaw)
        R = np.array([[c, -s], [s, c]])
        p1 = R @ (p0 - np.array([dx, dy]))
        d1 = R @ d
        if abs(d1[0]) < 1e-6:
            d1[0] = 1e-6
        b = d1[1] / d1[0]
        return RowLine(float(p1[1] - b * p1[0]), float(b))


@dataclass
class RowObs:
    line: Optional[RowLine]
    trunks: np.ndarray              # (K, 2) 줄기 중심 (안쪽 점)
    n_inliers: int
    rms: float
    x_last: float                   # 가장 앞 줄기 x (없으면 -inf)
    rejected: int                   # 크기·점 수로 뺀 덩이

    @property
    def ok(self) -> bool:
        return self.line is not None


def _clusters(pts: np.ndarray, cell: float) -> List[np.ndarray]:
    """격자 8-이웃 연결 성분. 점 수가 수천 개 이하라 dict 로 충분하다."""
    if len(pts) == 0:
        return []
    keys = np.floor(pts[:, :2] / cell).astype(np.int64)
    cells: Dict[Tuple[int, int], List[int]] = {}
    for i, (kx, ky) in enumerate(keys):
        cells.setdefault((int(kx), int(ky)), []).append(i)
    seen = set()
    out = []
    for k in cells:
        if k in seen:
            continue
        stack, members = [k], []
        seen.add(k)
        while stack:
            c = stack.pop()
            members.extend(cells[c])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (c[0] + dx, c[1] + dy)
                    if n in cells and n not in seen:
                        seen.add(n)
                        stack.append(n)
        out.append(pts[members])
    return out


def trunk_candidates(pts: np.ndarray, cfg: AutoConfig = DEFAULT,
                     origin: Tuple[float, float] = (0.0, 0.0)) -> Tuple[np.ndarray, int]:
    """점 (N, 2) 또는 (N, 3) → 줄기 중심 후보 (K, 2) 와 뺀 덩이 수."""
    rd = cfg.rows
    cents, rejected = [], 0
    o = np.array(origin)
    has_z = pts.ndim == 2 and pts.shape[1] >= 3
    for c3 in _clusters(pts, rd.cell):
        c = c3[:, :2]
        ext = c.max(axis=0) - c.min(axis=0)
        if len(c) < rd.min_pts or max(ext) > rd.max_extent:
            rejected += 1
            continue
        if has_z and (np.ptp(c3[:, 2]) < rd.min_z_extent or c3[:, 2].max() < rd.slice_z[1] - rd.top_margin):
            rejected += 1
            continue
        m = c.mean(axis=0)
        ray = m - o
        n = np.linalg.norm(ray)
        if n > 1e-6:
            m = m + ray / n * rd.trunk_bias
        cents.append(m)
    return (np.array(cents) if cents else np.zeros((0, 2))), rejected


def _fit(p: np.ndarray) -> RowLine:
    A = np.c_[np.ones(len(p)), p[:, 0]]
    sol, *_ = np.linalg.lstsq(A, p[:, 1], rcond=None)
    return RowLine(float(sol[0]), float(sol[1]))


def detect_row(pts: np.ndarray, prior: Optional[RowLine] = None, cfg: AutoConfig = DEFAULT,
               seed: int = 0) -> RowObs:
    """오른쪽 열 선 하나를 찾는다. prior 가 없으면 설계 자리 (y = −center_to_row) 를 중심으로 넓게 본다."""
    rd = cfg.rows
    pts = np.asarray(pts, dtype=float)
    pts = pts.reshape(-1, pts.shape[-1] if pts.ndim == 2 and pts.shape[1] in (2, 3) else 2)
    exp = prior if prior is not None else RowLine(-cfg.robot.center_to_row, 0.0)
    gate = rd.gate_track if prior is not None else rd.gate_init
    x = pts[:, 0]
    sel = (x >= rd.x_window[0]) & (x <= rd.x_window[1])
    p = pts[sel]
    if len(p):
        d = (p[:, 1] - exp.a - exp.b * p[:, 0]) / math.hypot(1.0, exp.b)
        p = p[np.abs(d) <= gate]
    cents, rejected = trunk_candidates(p, cfg, origin=(cfg.robot.lidar_x, 0.0))
    empty = RowObs(None, np.zeros((0, 2)), 0, float("nan"), -math.inf, rejected)
    # 예측 선이 있으면 줄기 2 개로도 받는다 (열 끝에 앞 줄기가 줄어들 때). 가설은 예측 ± gate 안이어야 한다
    min_inl = rd.min_inliers if prior is None else 2
    if len(cents) < min_inl:
        return empty
    jump = rd.max_heading_jump if prior is None else rd.heading_jump_track
    rng = np.random.default_rng(seed)
    best_in = None
    n = len(cents)
    for _ in range(rd.ransac_iter):
        i, j = rng.choice(n, 2, replace=False)
        p1, p2 = cents[i], cents[j]
        if abs(p2[0] - p1[0]) < 0.5:
            continue
        b = (p2[1] - p1[1]) / (p2[0] - p1[0])
        if abs(b) > math.tan(rd.max_heading):
            continue
        a = p1[1] - b * p1[0]
        da, db = abs(a - exp.a), abs(b - exp.b)
        if da > gate or db > jump:
            continue
        r = np.abs(cents[:, 1] - a - b * cents[:, 0]) / math.hypot(1.0, b)
        inl = r <= rd.inlier_tol
        score = inl.sum() - rd.prior_weight * (da / gate + db / jump) \
            - 0.1 * r[inl].sum() / rd.inlier_tol
        if best_in is None or score > best_score:
            best_in, best_score = inl, score
    if best_in is None or best_in.sum() < min_inl:
        return empty
    line = _fit(cents[best_in])
    for _ in range(2):                                     # 다시 맞춘 선으로 안쪽 점을 한 번 더 고른다
        r = np.abs(cents[:, 1] - line.a - line.b * cents[:, 0]) / math.hypot(1.0, line.b)
        inl = r <= rd.inlier_tol
        if inl.sum() < min_inl:
            return empty
        line = _fit(cents[inl])
    res = cents[inl, 1] - line.a - line.b * cents[inl, 0]
    return RowObs(line, cents[inl], int(inl.sum()), float(np.sqrt(np.mean(res ** 2))),
                  float(cents[inl, 0].max()), rejected)


# 관측 없이 예측만으로 쓰는 한도. 2026-11-24 Isaac 점검: 시간 (1.2 s) 으로 재면 품질 낮아 0.12 m/s 로 줄였을 때
# 14 cm 만 버텨 결주 하나 + 풀 덩이 가림에 열을 놓쳤다 → 주행 거리로 잰다 (결주 1 그루 빈 3 m 의 절반 + 여유).
# 자이로 적분 방향 흐름은 1.6 m 에서 0.002 rad/s × 13 s ≈ 0.03 rad 라 옆 5 cm 안
FRESH_M = 1.6
FRESH_S = 8.0       # 서 있을 때 (정지·회전) 상한


@dataclass
class TrackState:
    line: Optional[RowLine]
    age_s: float                    # 마지막 관측 뒤 지난 시간
    x_last: float                   # 가장 앞 줄기 (base_link x, 주행으로 줄어든다)
    n_inliers: int
    rms: float
    age_m: float = 0.0              # 마지막 관측 뒤 간 거리

    @property
    def fresh(self) -> bool:
        return self.line is not None and self.age_m < FRESH_M and self.age_s < FRESH_S


class RowTracker:
    """열 선 (a, b) 2 상태 칼만. 예측은 주행 (dx, dyaw), 갱신은 detect_row 관측."""

    def __init__(self, cfg: AutoConfig = DEFAULT, q_a: float = 0.02, q_b: float = 0.01):
        self.cfg = cfg
        self.q = np.diag([q_a ** 2, q_b ** 2])
        self.reset()

    def reset(self) -> None:
        self.x: Optional[np.ndarray] = None
        self.P = np.diag([0.3 ** 2, 0.2 ** 2])
        self.age = math.inf
        self.age_m = math.inf
        self.x_last = -math.inf
        self.n_inliers, self.rms = 0, float("nan")

    @property
    def line(self) -> Optional[RowLine]:
        return None if self.x is None else RowLine(float(self.x[0]), float(self.x[1]))

    def predict(self, dx: float, dyaw: float, dt: float) -> None:
        self.age += dt
        self.age_m += abs(dx)
        self.x_last -= dx
        if self.x is None:
            return
        l2 = self.line.moved(dx, dyaw)
        self.x = np.array([l2.a, l2.b])
        self.P = self.P + self.q * max(abs(dx), 0.01)

    def update(self, obs: RowObs) -> None:
        if not obs.ok:
            return
        z = np.array([obs.line.a, obs.line.b])
        spread = max(float(np.ptp(obs.trunks[:, 0])) if len(obs.trunks) > 1 else 0.5, 0.5)
        sa = max(obs.rms, 0.02) / math.sqrt(obs.n_inliers)
        sb = sa / spread * 2.0
        if obs.n_inliers <= 2:            # 줄기 2 개 (열 끝, 결주): 풀 덩이 하나가 기울기를 크게 바꾼다
            sa, sb = sa * 2.0, max(sb * 3.0, 0.05)
        R = np.diag([sa ** 2, sb ** 2])
        if self.x is None:
            self.x, self.P = z, R.copy()
        else:
            S = self.P + R
            K = self.P @ np.linalg.inv(S)
            self.x = self.x + K @ (z - self.x)
            self.P = (np.eye(2) - K) @ self.P
        self.age = 0.0
        self.age_m = 0.0
        self.x_last = obs.x_last
        self.n_inliers, self.rms = obs.n_inliers, obs.rms

    def state(self) -> TrackState:
        return TrackState(self.line, self.age, self.x_last, self.n_inliers, self.rms, self.age_m)

    def step(self, pts: Optional[np.ndarray], dx: float, dyaw: float, dt: float, seed: int = 0) -> TrackState:
        self.predict(dx, dyaw, dt)
        if pts is not None:
            prior = self.line if self.state().fresh or self.age < 2.0 else None
            obs = detect_row(pts, prior, self.cfg, seed=seed)
            if obs.ok and prior is not None:
                # 추적 중 관측이 예측에서 크게 벗어나면 (옆 열을 잡음) 버린다
                if abs(obs.line.a - prior.a) > self.cfg.rows.gate_track:
                    obs = replace(obs, line=None)
            self.update(obs)
        return self.state()
