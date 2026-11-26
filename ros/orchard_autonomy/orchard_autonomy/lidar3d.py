"""3D 라이다 모형 (2026-11-24, Isaac Sim 점검): Mid-360 시야 (360° × −7~52°), 장착 자세, 지면 굴곡.

sim.py 의 수평 4 겹 광선은 "줄기 높이 띠가 어느 거리에서나 보인다" 고 가정했다. 실제 Mid-360 을 0.9 m 에 바로
세워 달면 아래 시야가 −7° 라 띠 위 끝 (0.60 m) 은 2.4 m, 기둥 판정 (높이 폭 0.18 m) 은 3.9 m 보다 가까이 못 본다.
여기서는 광선을 장착 자세 (높이, 롤 180° = 뒤집어 달기, 앞 숙임) 로 돌려 지면·줄기·풀·사람에 쏜다.
Isaac Sim 다리 (sim/isaac/) 와 순수 파이썬 3D 시뮬레이션 (sim3d.py) 이 같이 쓴다. 장면 기하는 둘이 같다.

- 점 분포: Mid-360 은 비반복 주사라 한 바퀴 (0.1 s, 2만 점) 안에서 시야 안 고르게 흩어진다. 여기서는 시야 안
  균일 난수 방향 n 개 (기본 1만, 계산 시간 때문에 절반) 로 흉내 낸다. 거리 잡음 σ 2 cm, 최소 0.1 m, 최대 12 m
- 지면: 높이 함수 h(x, y) (길이·가로 경사 + 굴곡). 광선은 0.15 m 걸음으로 지면 아래로 들어간 첫 자리를 찾는다
- 물체: 세로 원기둥 (x, y, 반경, 높이), 바닥은 h(x, y)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np

from .params import DEFAULT, AutoConfig


@dataclass
class Terrain:
    """h(x, y) = 길이 경사 (y 방향) + 가로 경사 (x 방향) + 사인 굴곡 합."""
    slope_y: float = 0.0          # 기울기 (tan), 열 방향
    slope_x: float = 0.0          # 기울기 (tan), 열 가로
    bump: float = 0.0             # 굴곡 진폭 (m, 한 성분)
    n_waves: int = 6
    seed: int = 0
    waves: np.ndarray = field(init=False)

    def __post_init__(self) -> None:
        rng = np.random.default_rng(self.seed + 1000)
        lam = rng.uniform(0.8, 4.0, self.n_waves)                  # 파장 (m)
        th = rng.uniform(0, 2 * math.pi, self.n_waves)
        ph = rng.uniform(0, 2 * math.pi, self.n_waves)
        amp = self.bump * (lam / 4.0) ** 0.5                       # 긴 파장일수록 크다
        self.waves = np.c_[2 * math.pi / lam * np.cos(th), 2 * math.pi / lam * np.sin(th), ph, amp]

    def h(self, x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        z = self.slope_x * x + self.slope_y * y
        for kx, ky, ph, a in self.waves:
            if a:
                z = z + a * np.sin(kx * x + ky * y + ph)
        return z

    def h_fast(self, x: np.ndarray, y: np.ndarray, res: float = 0.05) -> np.ndarray:
        """h 를 5 cm 격자 이선형 보간으로 (광선 걸음용, 오차 < 1 mm). 격자는 필요한 범위로 늘린다."""
        x0, x1, y0, y1 = float(np.min(x)), float(np.max(x)), float(np.min(y)), float(np.max(y))
        g = getattr(self, "_grid", None)
        if g is None or x0 < g[0] or x1 > g[1] or y0 < g[2] or y1 > g[3]:
            gx0, gx1 = math.floor(x0 - 10.0), math.ceil(x1 + 10.0)
            gy0, gy1 = math.floor(y0 - 10.0), math.ceil(y1 + 10.0)
            xs = np.arange(gx0, gx1 + res, res)
            ys = np.arange(gy0, gy1 + res, res)
            X, Y = np.meshgrid(xs, ys, indexing="ij")
            self._grid = g = (gx0, xs[-1], gy0, ys[-1], res, self.h(X, Y))
        gx0, _, gy0, _, r, H = g
        fx = (np.asarray(x) - gx0) / r
        fy = (np.asarray(y) - gy0) / r
        ix = np.clip(np.floor(fx).astype(np.int64), 0, H.shape[0] - 2)
        iy = np.clip(np.floor(fy).astype(np.int64), 0, H.shape[1] - 2)
        tx, ty = fx - ix, fy - iy
        return ((1 - tx) * (1 - ty) * H[ix, iy] + tx * (1 - ty) * H[ix + 1, iy] + (1 - tx) * ty * H[ix, iy + 1]
                + tx * ty * H[ix + 1, iy + 1])

    @property
    def flat(self) -> bool:
        return self.slope_x == 0 and self.slope_y == 0 and self.bump == 0


@dataclass(frozen=True)
class Mount:
    """base_link 에서 라이다 자리. roll = π 면 뒤집어 단다 (시야 +7 ~ −52°). pitch 양수 = 앞으로 숙임."""
    x: float = 0.55
    z: float = 0.90
    roll: float = 0.0
    pitch: float = 0.0
    fov_lo: float = -7.0          # 라이다 자기 좌표 기준 (도)
    fov_hi: float = 52.0

    def R(self) -> np.ndarray:
        """라이다 → base_link 회전."""
        cr, sr, cp, sp = math.cos(self.roll), math.sin(self.roll), math.cos(self.pitch), math.sin(self.pitch)
        Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        return Ry @ Rx


    @classmethod
    def from_cfg(cls, cfg: AutoConfig = DEFAULT) -> "Mount":
        r = cfg.robot
        return cls(x=r.lidar_x, z=r.lidar_z, roll=r.lidar_roll, pitch=r.lidar_pitch)


UPRIGHT = Mount()
INVERTED = Mount(roll=math.pi)


def rot_zyx(yaw: float, pitch: float, roll: float) -> np.ndarray:
    cy, sy, cp, sp, cr, sr = (math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll),
                              math.sin(roll))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def mid360_dirs(n: int, rng: np.random.Generator, mount: Mount) -> np.ndarray:
    """라이다 좌표 단위 방향 (n, 3). 고도 균일 (구면 넓이 비례)."""
    az = rng.uniform(-math.pi, math.pi, n)
    s0, s1 = math.sin(math.radians(mount.fov_lo)), math.sin(math.radians(mount.fov_hi))
    el = np.arcsin(rng.uniform(s0, s1, n))
    ce = np.cos(el)
    return np.c_[ce * np.cos(az), ce * np.sin(az), np.sin(el)]


def cast(o: np.ndarray, d: np.ndarray, terrain: Terrain, objs: np.ndarray, rmax: float = 12.0,
         step: float = 0.15) -> np.ndarray:
    """월드 광선 (원점 o (3,), 방향 d (n, 3)) → 첫 맞은 거리 (n,), 없으면 inf."""
    n = len(d)
    t_hit = np.full(n, np.inf)
    # 원기둥 (세로): 수평 성분으로 원과 만나는 t, 그 높이가 [바닥, 바닥 + 높이] 안
    if len(objs):
        rel = objs[:, :2] - o[:2]
        near = np.hypot(rel[:, 0], rel[:, 1]) < rmax + 0.5
        ob = objs[near]
        if len(ob):
            base = terrain.h(ob[:, 0], ob[:, 1])
            rel = ob[:, :2] - o[:2]
            dh = d[:, :2]
            a = (dh ** 2).sum(1)[:, None]                            # (n, 1)
            b = dh @ rel.T                                          # (n, C)
            c = (rel ** 2).sum(1) - ob[:, 2] ** 2                   # (C,)
            disc = b * b - a * c
            ok = (disc >= 0) & (a > 1e-9)
            sq = np.sqrt(np.maximum(disc, 0))
            t = np.where(ok, (b - sq) / np.maximum(a, 1e-9), np.inf)
            z = o[2] + t * d[:, 2:3]
            t = np.where((t > 0.1) & (z >= base) & (z <= base + ob[:, 3]), t, np.inf)
            t_hit = t.min(axis=1)
    # 지면: 평지는 바로 푼다. 경사·굴곡은 경사 평면 교차로 어림한 뒤 할선법 6 번 (굴곡 3~5 cm, 파장 0.8 m 이상이라
    # 첫 교차를 놓치는 일은 스치는 광선뿐이다. 2026-11-25: 걸음 행진 0.7 s/바퀴 → 이 방법으로 바꿈)
    if terrain.flat:
        idx = np.nonzero(d[:, 2] < -0.005)[0]
        tg = -o[2] / d[idx, 2]
        tg = np.where(tg > 0.1, tg, np.inf)
    else:
        h0 = float(terrain.h(o[0], o[1]))
        slope_rate = terrain.slope_x * d[:, 0] + terrain.slope_y * d[:, 1]   # 광선 따라 평면 지면 오름 (1/m)
        den = slope_rate - d[:, 2]
        idx = np.nonzero(den > 0.005)[0]
        dd = d[idx]
        g = lambda tt: o[2] + tt * dd[:, 2] - terrain.h_fast(o[0] + tt * dd[:, 0], o[1] + tt * dd[:, 1])
        ta = np.clip((o[2] - h0) / den[idx], 0.1, rmax * 1.5)
        tb = ta * 0.97
        ga, gb = g(ta), g(tb)
        for _ in range(6):
            dg = ga - gb
            tn = ta - ga * (ta - tb) / np.where(np.abs(dg) > 1e-9, dg, 1e-9)
            tn = np.clip(tn, 0.1, rmax * 1.5)
            tb, gb = ta, ga
            ta, ga = tn, g(tn)
        tg = np.where(np.abs(ga) < 0.01, ta, np.inf)
    if len(idx):
        t_hit[idx] = np.minimum(t_hit[idx], tg)
    t_hit[t_hit > rmax] = np.inf
    return t_hit


@dataclass
class Pose6:
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float

    @property
    def R(self) -> np.ndarray:
        return rot_zyx(self.yaw, self.pitch, self.roll)


def scan(pose: Pose6, mount: Mount, terrain: Terrain, objs: np.ndarray, rng: np.random.Generator, n: int = 10000,
         noise: float = 0.02, rmax: float = 12.0) -> np.ndarray:
    """라이다 한 바퀴 → 라이다 좌표 점 (M, 3). pose = base_link (지면 위 차체 가운데) 의 월드 자세."""
    Rb = pose.R
    Rl = Rb @ mount.R()
    o = np.array([pose.x, pose.y, pose.z]) + Rb @ np.array([mount.x, 0.0, mount.z])
    dl = mid360_dirs(n, rng, mount)
    t = cast(o, dl @ Rl.T, terrain, objs, rmax)
    hit = np.isfinite(t)
    r = t[hit] + rng.normal(0, noise, hit.sum())
    return dl[hit] * r[:, None]


def to_base(xyz_lidar: np.ndarray, mount: Mount) -> np.ndarray:
    """라이다 좌표 → base_link (N, 3)."""
    return xyz_lidar @ mount.R().T + np.array([mount.x, 0.0, mount.z])


def not_self(p: np.ndarray, cfg: AutoConfig = DEFAULT) -> np.ndarray:
    """base_link 점 가운데 자기 몸 (차체 상자 + 여유, 예초 헤드 슬라이드 띠) 이 아닌 것 표시."""
    r = cfg.robot
    m = r.self_margin
    # 앞 끝은 거리 잡음 (σ 2 cm) 의 두 배 (self_front_margin 4 cm) 만: 더 넓히면 범퍼 앞 사람 점까지 지운다.
    # 0 이면 앞 포크 점이 잡음으로 새어 보호장에 걸려 출발부터 선다 (2026-11-25 3D 시뮬레이션)
    body = ((p[:, 0] > r.rear_x - m) & (p[:, 0] < r.front_x + r.self_front_margin)
            & (np.abs(p[:, 1]) < r.body_half_w + m))
    y_out = -(r.body_half_w + r.slide_max + r.head_r + m)
    head = (np.abs(p[:, 0] - r.head_x) < r.self_head_dx) & (p[:, 1] < 0) & (p[:, 1] > y_out) & (p[:, 2] < 0.45)
    return ~(body | head)


def bands(xyz_lidar: np.ndarray, mount: Mount, cfg: AutoConfig = DEFAULT) -> Tuple[np.ndarray, np.ndarray]:
    """라이다 점 → (줄기 띠 (N, 3), 장애물 띠 (M, 2)), base_link. node.py 가 같은 함수를 쓴다."""
    if xyz_lidar.size == 0:
        return np.zeros((0, 3)), np.zeros((0, 2))
    p = to_base(xyz_lidar, mount)
    p = p[np.isfinite(p).all(axis=1)]
    p = p[not_self(p, cfg)]
    p = above_ground(p, cfg)
    zt, zo = cfg.rows.slice_z, cfg.guard.obstacle_z
    t = p[(p[:, 2] >= zt[0]) & (p[:, 2] <= zt[1])]
    ob = p[(p[:, 2] >= zo[0]) & (p[:, 2] <= zo[1])]
    return t, ob[:, :2]


def above_ground(p: np.ndarray, cfg: AutoConfig = DEFAULT) -> np.ndarray:
    """base_link 점 z → 땅 위 높이 (땅 분리, 2026-11-25). 바퀴 접지면 (z = 0) 기준으로 자르면 굴곡·경사 바뀜에서
    1 m 앞 땅이 0.15 m 높아 보여 장애물로 섰다 (3D 시뮬레이션, 가로 경사 8° + 굴곡).

    ground_cell (0.25 m) 칸마다 가장 낮은 점을 그 칸 땅으로 본다. 장애물이 칸을 덮어 땅이 안 보이면 가장 낮은 점이
    물체 몸이 되므로 땅 추정은 접지면 ± ground_clamp (0.25 m) 안으로 자른다 (그 위는 땅이 아닌 것으로 보고 0)."""
    r = cfg.rows
    if len(p) == 0:
        return p
    keys = np.floor(p[:, :2] / r.ground_cell).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    gmin = np.full(inv.max() + 1, np.inf)
    np.minimum.at(gmin, inv, p[:, 2])
    g = np.where(gmin > r.ground_clamp, 0.0, np.maximum(gmin, -r.ground_clamp))
    out = p.copy()
    out[:, 2] = p[:, 2] - g[inv]
    return out


def visible_band(mount: Mount, z: float, lateral: float) -> Optional[Tuple[float, float]]:
    """평지에서 옆 거리 lateral 의 높이 z 를 볼 수 있는 앞 거리 x 구간 (라이다 기준, 근사: 롤 0/π, 숙임 없음)."""
    lo, hi = math.radians(mount.fov_lo), math.radians(mount.fov_hi)
    if abs(mount.roll - math.pi) < 1e-6:
        lo, hi = -hi, -lo
    dz = z - mount.z
    xs = np.linspace(0.0, 12.0, 1201)
    el = np.arctan2(dz, np.hypot(xs, lateral))
    ok = (el >= lo) & (el <= hi)
    if not ok.any():
        return None
    return float(xs[ok].min()), float(xs[ok].max())
