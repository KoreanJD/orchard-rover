"""하드웨어 없는 닫힌 고리 시뮬레이션 (2026-11-24): 과수원 + 라이다 + 6WD 미끄럼 + MCU 예초 모드 + 촉수 비킴.

측정이 아니다. 알고리즘이 설계 가정 (열 간 4 m, 주 간 1.5 m, 결주, 줄기 흔들림, 휜 열, 키 큰 풀, 사람) 에서
끝까지 도는지, 옆 오차·헤드 오차·덮은 비율·정지 거리가 얼마인지 본다. 값은 docs/autonomy-plan.md 7절.

- 라이다: Mid-360 을 높이 4 겹 (0.28, 0.38, 0.48, 0.58 m) 의 수평 광선 (0.4° 간격) 으로 줄인다. 물체는 원기둥
  (x, y, 반경, 높이) 이고 그 높이보다 낮은 겹에만 보인다. 줄기 3 m, 열 밑 풀 덩이 0.15~0.65 m, 사람 1.7 m.
  거리 잡음 σ 2 cm, 최대 12 m. 풀잎 헛점 (clutter) 을 섞는다
- 차체: 지령 v, ω 에 미끄럼 (v ×(1 ± 3 %), ω 치우침 5 %). 앞 거리는 휠 오도메트리 (1 % 길이 오차), 방향 변화는
  IMU 자이로 (참 ω + 0.002 rad/s 치우침 + 잡음). 미끄럼 조향이라 휠로 잰 ω 는 쓰지 않는다 (autonomy-plan 4절)
- RTK: 머리땅 σ 2 cm (err 0.03), 열 안 (수관 아래) σ 10 cm 와 err 0.3 (실시간 이동 측위 float 가정)
- MCU: WEED 요청 → WEED (0.25 m/s 상한), 헤드 4000 rpm 까지 2000 rpm/s 로 오르고 1500 rpm/s 로 섬 (3 s 안),
  DRIVE 요청은 슬라이드가 안쪽 끝이고 헤드가 섰을 때만 PATROL. 슬라이드는 지령을 0.3 m/s 로 따르고,
  촉수 (헤드 앞 0.55 m) 에 줄기가 걸리면 0.8 m/s 로 비킨다 (펌웨어 DODGE 흉내)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

from .mission import MODE_PATROL, MODE_WEED, REQ_DRIVE, REQ_WEED, Executive, Sensors
from .params import DEFAULT, AutoConfig
from .planner import Orchard, SectorPlan, plan_sector


@dataclass
class World:
    orchard: Orchard
    trunks: np.ndarray                     # (T, 4) x, y, r, 높이
    weeds: np.ndarray                      # (W, 4) 열 밑 풀 덩이 (키 큰 것은 줄기 띠에도 보임)
    persons: List[Tuple[float, float, float, float]] = field(default_factory=list)   # x, y, r, 나타나는 시각

    def objects(self, t: float) -> np.ndarray:
        ps = [(p[0], p[1], p[2], 1.7) for p in self.persons if t >= p[3]]
        parts = [self.trunks, self.weeds] + ([np.array(ps)] if ps else [])
        return np.vstack(parts)


def make_world(n_rows: int = 3, length: float = 20.0, spacing: float = 4.0, tree_gap: float = 1.5,
               jitter: float = 0.04, p_miss: float = 0.08, bend: float = 0.10, weeds_per_m: float = 0.6,
               seed: int = 1, missing: Tuple[Tuple[int, int], ...] = ()) -> World:
    """나무 열. bend = 열 가운데가 옆으로 휜 크기 (m). missing = 꼭 뺄 (열, 나무 번호)."""
    rng = np.random.default_rng(seed)
    orch = Orchard.grid(n_rows, length, spacing)
    tr, wd = [], []
    for i, row in enumerate(orch.rows):
        n = int(length / tree_gap) + 1
        for k in range(n):
            s = k * tree_gap
            if 0 < k < n - 1 and (rng.random() < p_miss or (i, k) in missing):
                continue
            lat = bend * math.sin(math.pi * s / length) + rng.normal(0, jitter)
            tr.append((row.south[0] + lat, row.south[1] + s + rng.normal(0, 0.05), rng.uniform(0.05, 0.10), 3.0))
        for _ in range(int(length * weeds_per_m)):
            s = rng.uniform(0.3, length - 0.3)
            lat = bend * math.sin(math.pi * s / length) + rng.uniform(-0.5, 0.5)
            wd.append((row.south[0] + lat, row.south[1] + s, rng.uniform(0.03, 0.08), rng.uniform(0.15, 0.65)))
    return World(orch, np.array(tr), np.array(wd) if wd else np.zeros((0, 4)))


LAYERS_Z = (0.28, 0.38, 0.48, 0.58)


def raycast(origin: Tuple[float, float], yaw: float, objs: np.ndarray, rng: np.random.Generator,
            res_deg: float = 0.4, rmax: float = 12.0, noise: float = 0.02,
            clutter: float = 0.005) -> np.ndarray:
    """월드 점 (N, 3): x, y, 높이."""
    ox, oy = origin
    rel_all = objs[:, :2] - np.array([ox, oy])
    near_all = np.hypot(rel_all[:, 0], rel_all[:, 1]) < rmax + 0.5
    pts = []
    for layer, z in enumerate(LAYERS_Z):
        m = near_all & (objs[:, 3] >= z)
        rel, rad = rel_all[m], objs[m, 2]
        ang = yaw + np.radians(np.arange(0.0, 360.0, res_deg) + layer * res_deg / len(LAYERS_Z))
        d = np.c_[np.cos(ang), np.sin(ang)]
        if len(rel):
            b = d @ rel.T                                      # (R, C)
            c = (rel ** 2).sum(1) - rad ** 2
            disc = b * b - c
            t = np.where(disc >= 0, b - np.sqrt(np.maximum(disc, 0)), np.inf)
            t = np.where(t > 0.1, t, np.inf)
            tmin = t.min(axis=1)
        else:
            tmin = np.full(len(ang), np.inf)
        hit = np.isfinite(tmin) & (tmin < rmax)
        r = tmin[hit] + rng.normal(0, noise, hit.sum())
        pts.append(np.c_[ox + d[hit, 0] * r, oy + d[hit, 1] * r, np.full(hit.sum(), z)])
        nc = rng.binomial(len(ang), clutter)
        if nc:
            ia = rng.integers(0, len(ang), nc)
            rr = rng.uniform(0.4, 5.0, nc)
            ok = rr < np.where(np.isfinite(tmin[ia]), tmin[ia], rmax)
            pts.append(np.c_[ox + d[ia[ok], 0] * rr[ok], oy + d[ia[ok], 1] * rr[ok], np.full(ok.sum(), z)])
    return np.vstack(pts) if pts else np.zeros((0, 3))


def to_body(pts: np.ndarray, pose: Tuple[float, float, float]) -> np.ndarray:
    x, y, yaw = pose
    c, s = math.cos(-yaw), math.sin(-yaw)
    d = pts[:, :2] - np.array([x, y])
    return np.c_[c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1], pts[:, 2:]]


@dataclass
class SimResult:
    done: bool
    time_s: float
    log: List[str]
    lat_err: List[float]                   # FOLLOW 중 차체 옆면 → 실제 열 선 − 0.9
    head_err: List[float]                  # B 통과 FOLLOW 중 헤드 중심 − 띠 가운데 (실제 줄기 열 선 기준)
    min_body_clear: float                  # 차체 사각형 ↔ 줄기
    min_head_clear: float                  # 헤드 원 ↔ 줄기 (음수 = 닿음, 스윙 암이 받음)
    coverage: Dict[str, float]             # A, B 띠 덮은 비율
    stops: List[Tuple[float, str, float]]  # (시각, 이유, 정지 때 사람까지 거리)
    min_person_gap: float
    holds: int
    path: List[Tuple[float, float, float, str]]

    @property
    def lat_rms(self) -> float:
        return float(np.sqrt(np.mean(np.square(self.lat_err)))) if self.lat_err else math.nan

    @property
    def head_rms(self) -> float:
        return float(np.sqrt(np.mean(np.square(self.head_err)))) if self.head_err else math.nan


class Sim:
    def __init__(self, world: World, plan: SectorPlan, cfg: AutoConfig = DEFAULT, seed: int = 0,
                 gnss_row_err: float = 0.30, resume_after: Optional[float] = 3.0, lidar_drop: Tuple[float, float] = (-1, -1)):
        self.w, self.cfg = world, cfg
        self.rng = np.random.default_rng(seed)
        s0 = plan.steps[0]
        yaw0 = math.atan2(s0.end[1] - s0.start[1], s0.end[0] - s0.start[0])
        self.pose = (s0.start[0], s0.start[1], yaw0)
        self.ex = Executive(plan.steps, self.pose, cfg, geofence=world.orchard.geofence())
        self.mode = MODE_PATROL
        self.head = 0.0
        self.slide = cfg.robot.slide_min
        self.v = 0.0
        self.w_ = 0.0
        self.gnss_row_err = gnss_row_err
        self.resume_after = resume_after
        self.lidar_drop = lidar_drop
        # 덮기 표본: 열 선 (A) 과 바깥 띠 가운데 (B, 열 선에서 양쪽 0.35 m), 5 cm 간격
        self.samples: Dict[str, np.ndarray] = {}
        self.cov: Dict[str, np.ndarray] = {}
        for key, off in (("A", 0.0), ("BW", -0.35), ("BE", 0.35)):
            pts = []
            for i, row in enumerate(world.orchard.rows):
                tr = world.trunks[np.abs(world.trunks[:, 0] - row.south[0]) < 0.6]
                for s in np.arange(0.0, row.length, 0.05):
                    y = row.south[1] + s
                    near = tr[np.abs(tr[:, 1] - y) < 1.0]
                    if len(near):
                        k = np.argmin(np.abs(near[:, 1] - y))
                        x = near[k, 0] + off
                        # 줄기 둘레 (줄기 반경 + 헤드 비킴 여유 50 mm) 는 처음부터 못 깎는 자리 (weeder-design 3절)
                        if off == 0.0 and min(np.hypot(near[:, 0] - x, near[:, 1] - y) - near[:, 2]) < 0.05:
                            continue
                    else:
                        x = row.south[0] + off
                    pts.append((x, y))
            self.samples[key] = np.array(pts)
            self.cov[key] = np.zeros(len(pts), dtype=bool)

    def _truth_row_lat(self, pose) -> Optional[float]:
        """차체 옆면 (오른쪽) → 가장 가까운 줄기 열 선 (가까운 줄기 4 개 맞춤) − 0.9."""
        x, y, yaw = pose
        sx = x + math.cos(yaw - math.pi / 2) * self.cfg.robot.body_half_w
        sy = y + math.sin(yaw - math.pi / 2) * self.cfg.robot.body_half_w
        tr = self.w.trunks
        side = math.cos(yaw - math.pi / 2), math.sin(yaw - math.pi / 2)
        rel = tr[:, :2] - np.array([sx, sy])
        lat = rel @ np.array(side)
        lon = rel @ np.array([math.cos(yaw), math.sin(yaw)])
        m = (lat > 0.3) & (lat < 1.6) & (np.abs(lon) < 3.0)
        if m.sum() < 2 or not (np.abs(lon[m]) < 1.0).any():
            return None
        A = np.c_[np.ones(m.sum()), lon[m]]
        sol, *_ = np.linalg.lstsq(A, lat[m], rcond=None)
        return float(sol[0] - self.cfg.robot.row_gap)

    def run(self, t_max: float = 4000.0, dt: float = 0.1) -> SimResult:
        cfg, r = self.cfg, self.cfg.robot
        t = 0.0
        lat_err, head_err, path, stops = [], [], [], []
        min_body, min_head, min_person = math.inf, math.inf, math.inf
        hold_since = None
        swap_since = None
        holds = 0
        last_gnss = -1.0
        while t < t_max and self.ex.state != "DONE":
            x, y, yaw = self.pose
            drop = self.lidar_drop[0] <= t < self.lidar_drop[1]
            bp = None if drop else self._scan(t)
            # 위치: 머리땅은 RTK fix, 열 안은 float
            in_rows = self._truth_row_lat(self.pose) is not None
            g_xy, g_err = None, None
            if t - last_gnss >= 0.2:
                last_gnss = t
                sig = 0.10 if in_rows else 0.02
                g_xy = (x + self.rng.normal(0, sig), y + self.rng.normal(0, sig))
                g_err = self.gnss_row_err if in_rows else 0.03
            odx, odyaw = self._odometry(dt)
            resume = hold_since is not None and self.resume_after is not None and t - hold_since >= self.resume_after
            swap_done = swap_since is not None and t - swap_since >= 5.0
            trunk_pts, obst_pts = self._split(bp)
            sn = Sensors(dt, odx, odyaw, trunk_pts, obst_pts, g_xy, g_err if g_xy is not None else (0.03 if not in_rows
                                                                                       else self.gnss_row_err),
                         enable=True, resume=resume, swap_done=swap_done, mcu_mode=self.mode,
                         slide_pos=self.slide, head_rpm=self.head)
            cmd = self.ex.tick(sn)
            if cmd.state == "HOLD":
                if hold_since is None:
                    hold_since = t
                    holds += 1
                    gap = math.inf
                    for p in self.w.persons:
                        if t >= p[3]:
                            gap = min(gap, self._body_gap(p[0], p[1], p[2]))
                    stops.append((t, self.ex.sup.latched or "", gap))
            else:
                hold_since = None
            swap_since = (swap_since if swap_since is not None else t) if cmd.state == "SWAP" else None
            # ---- MCU ----
            if cmd.request == REQ_WEED:
                self.mode = MODE_WEED
            elif cmd.request == REQ_DRIVE and self.slide <= r.slide_min + 0.005 and self.head < 100:
                self.mode = MODE_PATROL
            head_t = cmd.head_rpm if self.mode == MODE_WEED else 0.0
            self.head += max(-1500 * dt, min(2000 * dt, head_t - self.head))
            slide_t = cmd.slide_m if self.mode == MODE_WEED else r.slide_min
            dodge = self._dodge_limit()
            rate = 0.30
            if dodge is not None and dodge < slide_t:
                slide_t, rate = dodge, 0.8
            self.slide += max(-rate * dt, min(rate * dt, slide_t - self.slide))
            v_cmd = min(cmd.v, 0.25) if self.mode == MODE_WEED else cmd.v
            # ---- 차체 ----
            dv = r.a_max * dt if v_cmd > self.v else r.a_brake * dt
            self.v += max(-dv, min(dv, v_cmd - self.v))
            self.w_ = cmd.w
            self._plant(dt)
            t += dt
            # ---- 측정 ----
            if cmd.state == "FOLLOW":
                le = self._truth_row_lat(self.pose)
                if le is not None:
                    lat_err.append(le)
                step = self.ex._step()
                if self.head > 3000 and dodge is None and step is not None and step.job and step.job.mode == "B":
                    he = self._head_err(cmd)   # B 통과만: A 는 비킴·되돌림이 섞여 서보 오차가 아니다
                    if he is not None:
                        head_err.append(he)
            min_body = min(min_body, self._body_clear())
            hc = self._head_clear()
            if self.head > 0 or self.mode == MODE_WEED:
                min_head = min(min_head, hc)
            if self.head > 3000 and self.ex.state in ("ENTER", "FOLLOW", "EXIT"):
                self._mark_cov()
            for p in self.w.persons:
                if t >= p[3]:
                    min_person = min(min_person, self._body_gap(p[0], p[1], p[2]))
            path.append((self.pose[0], self.pose[1], self.pose[2], cmd.state))
        cov = {k: float(v.mean()) if len(v) else math.nan for k, v in self.cov.items()}
        return SimResult(self.ex.state == "DONE", t, self.ex.log, lat_err, head_err, min_body, min_head, cov,
                         stops, min_person, holds, path)

    # ---- 갈아 끼우는 자리 (Isaac Sim 다리 sim/isaac/ 가 덮어쓴다) ----
    def _scan(self, t: float) -> Optional[np.ndarray]:
        """라이다 한 바퀴 → base_link 점 (N, 3)."""
        x, y, yaw = self.pose
        r = self.cfg.robot
        lid = (x + math.cos(yaw) * r.lidar_x, y + math.sin(yaw) * r.lidar_x)
        return to_body(raycast(lid, yaw, self.w.objects(t), self.rng), self.pose)

    def _split(self, bp: Optional[np.ndarray]) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """스캔 → (줄기 띠 점 (N, 3), 장애물 띠 점 (M, 2)). 여기 점은 이미 띠 안 높이에만 있다."""
        return (None, None) if bp is None else (bp, bp[:, :2])

    def _odometry(self, dt: float) -> Tuple[float, float]:
        """휠 앞 거리 (1 % 길이 오차), 자이로 방향 변화 (참 ω = 1.05 지령 + 치우침 + 잡음)."""
        return self.v * dt * 1.01, (self.w_ * 1.05 + 0.002 + self.rng.normal(0, 0.003)) * dt

    def _plant(self, dt: float) -> None:
        """지령 self.v, self.w_ 로 참 자세를 dt 만큼 옮긴다 (미끄럼 모형)."""
        x, y, yaw = self.pose
        v_true = self.v * (1 + self.rng.normal(0, 0.03))
        w_true = self.w_ * 1.05
        self.pose = (x + v_true * dt * math.cos(yaw + w_true * dt / 2), y + v_true * dt * math.sin(yaw + w_true * dt / 2),
                     yaw + w_true * dt)

    # ---- 기하 ----
    def _head_xy(self) -> Tuple[float, float]:
        x, y, yaw = self.pose
        r = self.cfg.robot
        off = r.body_half_w + self.slide
        return (x + math.cos(yaw) * r.head_x + math.cos(yaw - math.pi / 2) * off,
                y + math.sin(yaw) * r.head_x + math.sin(yaw - math.pi / 2) * off)

    def _dodge_limit(self) -> Optional[float]:
        """촉수 (헤드 앞 0.55 m) ~ 헤드 뒤 줄기 반경까지에 줄기가 있고 헤드 원에 걸리면 비킨 슬라이드 위치."""
        if self.mode != MODE_WEED:
            return None
        x, y, yaw = self.pose
        r = self.cfg.robot
        hx, hy = self._head_xy()
        u = np.array([math.cos(yaw), math.sin(yaw)])
        side = np.array([math.cos(yaw - math.pi / 2), math.sin(yaw - math.pi / 2)])
        rel = self.w.trunks[:, :2] - np.array([hx, hy])
        lon = rel @ u
        lat = rel @ side
        rad = self.w.trunks[:, 2]
        m = (lon < 0.55) & (lon > -(rad + r.head_r + 0.05)) & (np.abs(lat) < rad + r.head_r + 0.05)
        if not m.any():
            return None
        # 줄기 안쪽 면 − (헤드 반경 + 여유) 까지 당김
        lim = self.slide + lat[m] - (rad[m] + r.head_r + 0.05)
        return float(max(r.slide_min, lim.min()))

    def _head_err(self, cmd) -> Optional[float]:
        """헤드 중심 ↔ 목표 띠 가운데 (실제 줄기 열 선 기준)."""
        mode = self.ex._step().job.mode if self.ex._step() and self.ex._step().job else "A"
        le = self._truth_row_lat(self.pose)
        if le is None:
            return None
        side_to_row = le + self.cfg.robot.row_gap
        want = side_to_row - (0.35 if mode == "B" else 0.0)
        return self.slide - want

    def _corners(self) -> np.ndarray:
        x, y, yaw = self.pose
        r = self.cfg.robot
        c = np.array([[r.front_x, r.body_half_w], [r.front_x, -r.body_half_w], [r.rear_x, -r.body_half_w],
                      [r.rear_x, r.body_half_w]])
        R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        return c @ R.T + np.array([x, y])

    def _rect_gap(self, px: float, py: float) -> float:
        x, y, yaw = self.pose
        r = self.cfg.robot
        c, s = math.cos(-yaw), math.sin(-yaw)
        bx = c * (px - x) - s * (py - y)
        by = s * (px - x) + c * (py - y)
        dx = max(r.rear_x - bx, 0.0, bx - r.front_x)
        dy = max(-r.body_half_w - by, 0.0, by - r.body_half_w)
        return math.hypot(dx, dy)

    def _body_gap(self, px, py, pr) -> float:
        return self._rect_gap(px, py) - pr

    def _body_clear(self) -> float:
        x, y, _ = self.pose
        tr = self.w.trunks
        near = tr[np.hypot(tr[:, 0] - x, tr[:, 1] - y) < 2.5]
        return min((self._rect_gap(a, b) - rr for a, b, rr, _h in near), default=math.inf)

    def _head_clear(self) -> float:
        hx, hy = self._head_xy()
        tr = self.w.trunks
        d = np.hypot(tr[:, 0] - hx, tr[:, 1] - hy) - tr[:, 2] - self.cfg.robot.head_r
        return float(d.min()) if len(d) else math.inf

    def _mark_cov(self) -> None:
        hx, hy = self._head_xy()
        for k, pts in self.samples.items():
            if len(pts):
                self.cov[k] |= np.hypot(pts[:, 0] - hx, pts[:, 1] - hy) <= self.cfg.robot.head_r - 0.02


def run_small(n_rows: int = 2, length: float = 15.0, seed: int = 1, **kw) -> Tuple[SimResult, SectorPlan, World]:
    """작은 과수원 (열 n, 길이 L) 을 다 깎는 시뮬레이션."""
    wkw = {k: kw.pop(k) for k in list(kw) if k in ("jitter", "p_miss", "bend", "weeds_per_m", "missing")}
    world = make_world(n_rows, length, seed=seed, **wkw)
    persons = kw.pop("persons", [])
    world.persons.extend(persons)
    plan = plan_sector(world.orchard, 0, n_rows)
    res = Sim(world, plan, seed=seed, **kw).run()
    return res, plan, world
