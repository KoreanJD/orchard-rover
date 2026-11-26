"""3D 닫힌 고리 시뮬레이션 (2026-11-24): sim.Sim 에 지면 굴곡·경사와 Mid-360 시야·장착 자세를 넣는다.

차체 운동은 sim.Sim 과 같은 미끄럼 모형이고, 높이·롤·숙임만 6 휠 접지점 높이에 평면을 맞춰 얻는다 (로커-보기가
휠을 지면에 붙인다고 본다). 물리 (휠 미끄러짐, 서스펜션, 접촉) 는 Isaac Sim 다리 (sim/isaac/orchard_isaac.py) 가
같은 장면으로 대신한다. 라이다 점은 node.py 처럼 라이다 좌표 → base_link → 높이 띠로 자른다.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from . import lidar3d as L
from .params import DEFAULT, AutoConfig
from .planner import SectorPlan
from .sim import Sim, World

WHEELS_XY = np.array([[x, y] for x in (0.45, 0.0, -0.45) for y in (0.529, -0.529)])   # rocker_bogie_params


def ground_pose(terrain: L.Terrain, x: float, y: float, yaw: float) -> L.Pose6:
    """6 휠 접지점 높이에 평면 z = c + gx·bx + gy·by (차체 좌표) 을 맞춘 자세."""
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + c * WHEELS_XY[:, 0] - s * WHEELS_XY[:, 1]
    wy = y + s * WHEELS_XY[:, 0] + c * WHEELS_XY[:, 1]
    hz = terrain.h(wx, wy)
    A = np.c_[np.ones(6), WHEELS_XY]
    (z0, gx, gy), *_ = np.linalg.lstsq(A, hz, rcond=None)
    return L.Pose6(x, y, float(z0), roll=float(math.atan(gy)), pitch=float(-math.atan(gx)), yaw=yaw)


class Sim3D(Sim):
    def __init__(self, world: World, plan: SectorPlan, cfg: AutoConfig = DEFAULT, seed: int = 0,
                 terrain: Optional[L.Terrain] = None, mount: Optional[L.Mount] = None, n_rays: int = 10000,
                 tilt_noise: float = 0.0, **kw):
        super().__init__(world, plan, cfg, seed, **kw)
        self.terrain = terrain or L.Terrain()
        self.mount = mount or L.Mount.from_cfg(cfg)
        self.n_rays = n_rays
        self.tilt_noise = tilt_noise          # 차체 흔들림 (rad, σ): 휠 하나 돌·흙덩이 넘기
        self.band_counts = []                 # (줄기 띠 점 수, 그중 지면 가까운 점 수)

    def pose6(self) -> L.Pose6:
        x, y, yaw = self.pose
        p = ground_pose(self.terrain, x, y, yaw)
        if self.tilt_noise:
            p.roll += float(self.rng.normal(0, self.tilt_noise))
            p.pitch += float(self.rng.normal(0, self.tilt_noise))
        return p

    def _scan(self, t: float) -> Optional[np.ndarray]:
        p6 = self.pose6()
        xyz = L.scan(p6, self.mount, self.terrain, self.w.objects(t), self.rng, self.n_rays)
        xyz = np.vstack([xyz, self._self_points()])
        self._last_xyz = xyz
        return xyz

    def _self_cyl(self) -> np.ndarray:
        """뒤집어 단 라이다가 보는 자기 몸 (차체 좌표 세로 원기둥 x, y, 반경, 높이): 휠 6, 예초 헤드·덮개, 앞 포크 기둥."""
        r = self.cfg.robot
        loc = [(wx, wy, 0.13, 0.25) for wx, wy in WHEELS_XY]
        loc.append((r.head_x, -(r.body_half_w + self.slide), r.head_r + 0.03, 0.30))
        loc += [(r.front_x - 0.05, sy * (r.body_half_w - 0.05), 0.04, 0.70) for sy in (1, -1)]
        return np.array(loc)

    def _self_points(self, per_m2: float = 400.0) -> np.ndarray:
        """자기 몸 점 (라이다 좌표). 차체에 붙어 차체와 같이 기운다 (2026-11-25: 월드 세로 원기둥으로 두면 경사에서
        기둥 꼭대기가 차체 좌표로 6 cm 앞으로 나와 보호장에 걸렸다). 라이다 쪽 반면만, 가림 무시, 거리 잡음 2 cm."""
        m = self.mount
        lid = np.array([m.x, 0.0, m.z])
        out = []
        for cx, cy, rad, h in self._self_cyl():
            n = max(8, int(per_m2 * math.pi * rad * h))
            a0 = math.atan2(lid[1] - cy, lid[0] - cx)
            ang = a0 + self.rng.uniform(-math.pi / 2, math.pi / 2, n)
            z = self.rng.uniform(0.0, h, n)
            out.append(np.c_[cx + rad * np.cos(ang), cy + rad * np.sin(ang), z])
        P = np.vstack(out)
        d = P - lid
        rng_ = np.linalg.norm(d, axis=1, keepdims=True)
        P = lid + d * (1 + self.rng.normal(0, 0.02, (len(P), 1)) / rng_)
        return (P - lid) @ m.R()            # base_link → 라이다 좌표 (to_base 의 역)

    def _split(self, bp: Optional[np.ndarray]) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        if bp is None:
            return None, None
        trunk, obst = L.bands(bp, self.mount, self.cfg)
        self.band_counts.append(len(trunk))
        return trunk, obst
