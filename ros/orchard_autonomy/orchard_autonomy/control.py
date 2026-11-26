"""열 따라가기 (pure pursuit) 와 헤드 서보 (2026-11-24).

- 주행: 열 선을 차체 가운데 → 열 선 거리 (center_to_row 1.491 m) 만큼 왼쪽으로 옮긴 선을 따라간다.
  앞보기 lookahead 점까지의 곡률 κ = 2 y_L / (x_L² + y_L²), ω = v κ. 미끄럼 조향 6WD 라 최소 반경 제한은 없고
  ω 한도 (controllers.yaml 0.567 rad/s) 만 둔다.
- 헤드 서보: 슬라이드 지령 = 헤드 X 에서 차체 옆면 → 열 선 거리 − 목표 (A 열 선 0, B 바깥 띠 0.35 m).
  차체가 몇 cm 흔들려도 헤드는 열 선에 붙는다. 촉수 비킴 (DODGE) 은 펌웨어가 따로 한다 (이 지령보다 앞선다).
- 속도: 통과 종류 (제초 0.25, 빈 통과 0.5) × 열 품질 × 옆 오차 × 보호장 비율. 가속 한도.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from .params import DEFAULT, AutoConfig
from .rows import RowLine, TrackState

HEAD_OFFSET = {"A": 0.0, "B": 0.35, "-": 0.0}   # 헤드 중심 ↔ 열 선 (weeder-design 3절)


@dataclass
class DriveCmd:
    v: float
    w: float
    lat_err: float          # 차체 옆면 → 열 선 거리 − 0.9 (+ 면 멀다)
    head_err: float         # 헤드 중심 − 목표 (슬라이드 한도에 걸릴 때만 0 이 아님)
    slide_m: float          # 차체 옆면 → 헤드 중심 지령
    reason: str


def side_to_row(line: RowLine, x: float, cfg: AutoConfig = DEFAULT) -> float:
    """차체 오른쪽 옆면 → 열 선 거리 (x 위치에서, 열 선에 수직)."""
    return line.dist(x, -cfg.robot.body_half_w)


def pursue(line: RowLine, v: float, cfg: AutoConfig = DEFAULT) -> float:
    """열 선을 center_to_row 만큼 왼쪽으로 옮긴 선을 따라가는 ω."""
    L = cfg.follow.lookahead
    off = cfg.robot.center_to_row * math.hypot(1.0, line.b)
    yL = line.a + off + line.b * L                 # 앞보기 점 (x = L) 의 옆 위치
    kappa = 2.0 * yL / (L * L + yL * yL)
    return max(-cfg.robot.w_max, min(cfg.robot.w_max, v * kappa))


def head_servo(line: Optional[RowLine], mode: str, prev_slide: float, dt: float,
               cfg: AutoConfig = DEFAULT) -> float:
    """슬라이드 지령 (차체 옆면 → 헤드 중심, m). 열이 없으면 이전 값 유지."""
    r = cfg.robot
    if line is None:
        return prev_slide
    want = side_to_row(line, r.head_x, cfg) - HEAD_OFFSET.get(mode, 0.0)
    want = min(max(want, r.slide_min), r.slide_max)
    step = r.slide_rate * dt
    return prev_slide + max(-step, min(step, want - prev_slide))


class RowFollower:
    def __init__(self, cfg: AutoConfig = DEFAULT):
        self.cfg = cfg
        self.v = 0.0
        self.slide = cfg.robot.slide_min

    def step(self, ts: TrackState, mode: str, v_set: float, scale: float, dt: float) -> DriveCmd:
        cfg, r, f = self.cfg, self.cfg.robot, self.cfg.follow
        if ts.line is None or not ts.fresh:
            v_t, w, lat, reason = 0.0, 0.0, math.nan, "no_row"
            head_err = math.nan
        else:
            lat = side_to_row(ts.line, 0.0, cfg) - r.row_gap
            q = 1.0 if ts.n_inliers >= 4 else f.k_quality_slow
            v_t = v_set * q * scale
            reason = "follow"
            if abs(lat) > f.lat_stop:
                v_t, reason = 0.0, "lat_stop"
            elif abs(lat) > f.lat_slow:
                v_t *= 0.5
                reason = "lat_slow"
            self.slide = head_servo(ts.line, mode, self.slide, dt, cfg)
            head_err = (side_to_row(ts.line, r.head_x, cfg) - HEAD_OFFSET.get(mode, 0.0)) - self.slide
        dv = r.a_max * dt if v_t > self.v else r.a_brake * dt
        self.v = self.v + max(-dv, min(dv, v_t - self.v))
        w = pursue(ts.line, self.v, cfg) if ts.line is not None and ts.fresh else 0.0
        return DriveCmd(self.v, w, lat, head_err, self.slide, reason)


class YawGovernor:
    """지령 ω 를 자이로로 잰 ω 에 맞춘다 (스키드 조향 덜 돎 보정, 2026-11-24 Isaac 점검).

    w_cmd = w_ref + kp·e + ki·∫e (e = w_ref − ω_잼, 적분은 ± yaw_i_max, w_ref 부호가 바뀌거나 0 근처면 줄인다).
    w_cmd 가 한도 (w_max) 에 걸렸는데도 실제 ω 가 w_ref 에 못 미치면, 곡률 (ω/v) 을 지키도록 v 를 그 비율만큼 줄인다.
    """

    def __init__(self, cfg: AutoConfig = DEFAULT):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self.i = 0.0
        self.w_f: Optional[float] = None     # 처음 잰 값에서 거르기 시작 (0 에서 시작하면 적분이 늦음 몫을 쌓는다)
        self.w_ref_prev = 0.0

    def step(self, v_ref: float, w_ref: float, w_meas: float, dt: float) -> tuple:
        f, r = self.cfg.follow, self.cfg.robot
        a = dt / (f.yaw_tau + dt)
        self.w_f = w_meas if self.w_f is None else self.w_f + a * (w_meas - self.w_f)
        if abs(v_ref) < 1e-3 and abs(w_ref) < 1e-3:
            self.reset()
            return 0.0, 0.0
        if w_ref * self.w_ref_prev < 0 or abs(w_ref) < 0.02:
            self.i *= 0.8
        self.w_ref_prev = w_ref
        e = w_ref - self.w_f
        self.i = max(-f.yaw_i_max, min(f.yaw_i_max, self.i + f.yaw_ki * e * dt))
        w_cmd = w_ref + f.yaw_kp * e + self.i
        w_cmd = max(-r.w_max, min(r.w_max, w_cmd))
        v_cmd = v_ref
        if abs(w_ref) > 0.05 and abs(w_cmd) >= r.w_max - 1e-6:
            ratio = abs(self.w_f) / abs(w_ref) if self.w_f * w_ref > 0 else 0.0
            v_cmd = v_ref * max(f.yaw_slow_min, min(1.0, ratio))
        return v_cmd, w_cmd
