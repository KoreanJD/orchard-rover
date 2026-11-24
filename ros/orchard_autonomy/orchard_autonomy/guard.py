"""자율 감독 (2026-11-24): 장애물 보호장 (SF-13), 작업 구역·경로 이탈 (SF-14), 열 놓침, 위치 품질.

SBC 일반 프로세스다. 안전 등급 기능이 아니고 (docs/autonomy-plan.md 5절), 2a 단계 (감독 자율) 에서는 조작자의
누름 유지 (데드맨) 와 MCU 링크 끊김 정지 (SF-02), 영상 신선도 (SF-17) 가 그대로 위에 있다.

보호장 (base_link, 차체 앞):
- 정지장 길이 = v (t_sense + t_react) + v² / (2 decel) + margin. 0.25 m/s 에서 0.41 m, 0.5 m/s 에서 0.58 m
- 폭 = 차체 ± side_margin. 높이 띠 obstacle_z (0.15~0.70 m): 땅 풀 위, 방추형 수관 (첫 가지 0.6~0.8 m) 아래.
  수관 끝이 차체 옆면에서 0.1 m 라 더 높이 보면 가지마다 선다 (autonomy-plan 5절)
- 예초 헤드 구역 (차체 오른쪽 옆, 열 선까지) 은 보지 않는다. 그 자리는 깎을 풀 (높이 0.5 m 넘음) 과 줄기가 늘 있어
  라이다 점으로 사람과 가를 수 없다. 헤드 쪽 사람은 15 m 규칙·조작자 감시·고정 덮개·스윙 암 트립 (SF-15) 몫이고,
  무인 (2b) 으로 가려면 따로 사람 인지 (카메라) 가 필요하다
- 점 하나하나가 아니라 덩이 (격자 0.07 m 연결, min_pts 점 이상) 가 연속 persist 번, 같은 자리 (주행 거리만큼 옮겨
  0.25 m 안) 에 보여야 장애물로 친다 (풀잎 헛점은 자리가 매번 다르다). 그래서 t_sense 는 라이다 두 바퀴 0.2 s
- 경고장 = 정지장 × warn_factor: v_creep 으로 줄임
- 정지는 래치. 장애물이 사라져도 조작자 재개 (resume) 전에는 움직이지 않는다 (SF-13 "사람 확인 후 재개")
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .params import DEFAULT, AutoConfig
from .rows import RowLine


def stop_distance(v: float, cfg: AutoConfig = DEFAULT) -> float:
    g = cfg.guard
    return v * (g.t_sense + g.t_react) + v * v / (2.0 * g.decel) + g.margin


def field_box(v: float, cfg: AutoConfig = DEFAULT, factor: float = 1.0) -> Tuple[float, float, float, float]:
    """보호장 사각형 (x0, x1, y0, y1)."""
    r, g = cfg.robot, cfg.guard
    d = stop_distance(v, cfg) * factor
    return (r.front_x, r.front_x + d, -r.body_half_w - g.side_margin, r.body_half_w + g.side_margin)


def in_field(pts: np.ndarray, v: float, cfg: AutoConfig = DEFAULT, factor: float = 1.0) -> np.ndarray:
    """보호장 안 점 표시."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    x0, x1, y0, y1 = field_box(v, cfg, factor)
    return (pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)


def blobs(pts: np.ndarray, mask: np.ndarray, min_pts: int, cell: float = 0.07) -> List[np.ndarray]:
    """표시된 점의 덩이 (격자 이웃 연결, min_pts 점 이상) 가운데들."""
    p = pts[mask]
    if len(p) < min_pts:
        return []
    from .rows import _clusters
    return [c.mean(axis=0) for c in _clusters(p, cell) if len(c) >= min_pts]


def has_blob(pts: np.ndarray, mask: np.ndarray, min_pts: int, cell: float = 0.07) -> bool:
    return bool(blobs(pts, mask, min_pts, cell))


def point_in_poly(p: Tuple[float, float], poly: Sequence[Tuple[float, float]]) -> bool:
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if xc > x:
                inside = not inside
    return inside


@dataclass
class GuardOut:
    scale: float            # 속도 비율 0..1
    stop: bool
    latched: bool
    reason: str


class Supervisor:
    """매 주기 step. 정지는 래치, resume() 은 조작자가 장애물이 없음을 확인하고 누른다."""

    def __init__(self, cfg: AutoConfig = DEFAULT, geofence: Optional[Sequence[Tuple[float, float]]] = None):
        self.cfg = cfg
        self.geofence = geofence
        self.latched: Optional[str] = None
        self.row_lost = 0.0
        self.stops = 0
        self.seen = 0
        self.prev_blobs: List[np.ndarray] = []

    def resume(self, pts_obstacle: Optional[np.ndarray] = None, v: float = 0.25) -> bool:
        """재개. 지금도 정지장 (v 기준) 에 무엇이 있으면 거부."""
        if pts_obstacle is not None:
            pts = np.asarray(pts_obstacle, dtype=float).reshape(-1, 2)
            if has_blob(pts, in_field(pts, v, self.cfg), self.cfg.guard.min_pts):
                return False
        self.seen = 0
        self.prev_blobs: List[np.ndarray] = []
        self.latched = None
        self.row_lost = 0.0
        return True

    def latch(self, why: str) -> GuardOut:
        if self.latched is None:
            self.latched = why
            self.stops += 1
        return GuardOut(0.0, True, True, self.latched)

    def step(self, dt: float, v: float, pts_obstacle: Optional[np.ndarray], line: Optional[RowLine],
             need_row: bool, pose_xy: Optional[Tuple[float, float]] = None,
             path_dev: Optional[float] = None, pos_err: Optional[float] = None,
             need_fix: bool = False, v_set: Optional[float] = None, dx: float = 0.0) -> GuardOut:
        g = self.cfg.guard
        if self.latched:
            return GuardOut(0.0, True, True, self.latched)
        if pts_obstacle is None:
            return self.latch("lidar_lost")
        pts = np.asarray(pts_obstacle, dtype=float).reshape(-1, 2)
        cur = blobs(pts, in_field(pts, v, self.cfg), g.min_pts)
        same = any(np.hypot(*(c - p + np.array([dx, 0.0]))) < 0.25 for c in cur for p in self.prev_blobs)
        self.seen = (self.seen + 1 if same else 1) if cur else 0
        self.prev_blobs = cur
        if self.seen >= g.persist:
            return self.latch("obstacle")
        if need_row:
            self.row_lost = 0.0 if line is not None else self.row_lost + dt
            if self.row_lost > g.row_lost_s:
                return self.latch("row_lost")
        else:
            self.row_lost = 0.0
        if self.geofence is not None and pose_xy is not None and not point_in_poly(pose_xy, self.geofence):
            return self.latch("geofence")
        if path_dev is not None and abs(path_dev) > g.path_dev_stop:
            return self.latch("path_dev")
        if need_fix and (pos_err is None or pos_err > g.hdop_ok):
            return self.latch("no_fix")
        vs = v if v_set is None else max(v, v_set)
        warn = has_blob(pts, in_field(pts, vs, self.cfg, factor=g.warn_factor), g.min_pts)
        if warn and vs > 0:
            return GuardOut(min(1.0, g.v_creep / max(vs, 1e-6)), False, False, "warn")
        return GuardOut(1.0, False, False, "ok")
