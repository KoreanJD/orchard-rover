"""자율 제초 실행기 (2026-11-24): 계획 걸음 (pass / turn / swap) 을 차례로 돌리며 주행·예초 지령을 낸다.

상태:
- WAIT     조작자 허가 (2a 단계: 누름 유지 데드맨) 를 기다림. 지령 0
- SPINUP   통과 시작점에서 멈춰 WEED 요청, 헤드 회전 오를 때까지 기다림 (제초 통과만)
- ENTER    계획 길을 위치로 따라가며 열을 잡음 (라이다 열이 신선하고 옆 오차 0.3 m 안이면 FOLLOW)
- FOLLOW   열 따라가기 + 헤드 서보. 진행 거리와 라이다 열 끝 (마지막 줄기가 헤드 뒤로) 으로 끝을 안다
- EXIT     헤드 끔·슬라이드 안쪽 끝, 곧게 exit_len. 헤드가 서고 슬라이드가 들어오면 DRIVE 요청
- TURN     머리땅 회전 (선·반원·제자리 회전). RTK 위치 필요 (SF-14)
- SWAP     팩 교체: 멈춰 조작자 swap_done 을 기다림
- HOLD     감독 정지 (래치). 조작자 resume 뒤 이전 상태로 (제초 중이었으면 SPINUP 부터)
- DONE

위치: PoseFilter 가 휠 오도메트리를 적분하고 RTK 위치로 고친다. 열 안에서는 라이다 열이 기준이라 위치 오차가 주행
선에 들어가지 않는다. MCU 요청 번호는 hardware/can/orchard_sbc.dbc (3 DRIVE, 9 STOP, 10 WEED, 6 IDLE).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .control import RowFollower, YawGovernor
from .guard import Supervisor
from .params import DEFAULT, AutoConfig
from .planner import Step
from .rows import RowLine, RowTracker

REQ_NONE, REQ_DRIVE, REQ_IDLE, REQ_STOP, REQ_WEED = 0, 3, 6, 9, 10
MODE_OFF, MODE_PATROL, MODE_WEED = 0, 1, 2

Pose = Tuple[float, float, float]     # x, y, yaw (지역 좌표)


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Sensors:
    dt: float
    odom_dx: float                     # 이번 주기 차체 앞 방향 이동 (m)
    odom_dyaw: float
    trunk_pts: Optional[np.ndarray]    # 줄기 띠 점 (base_link 2D). None = 라이다 없음
    obstacle_pts: Optional[np.ndarray]
    gnss_xy: Optional[Tuple[float, float]] = None
    gnss_err: Optional[float] = None   # 수평 오차 어림 (m)
    enable: bool = True                # 조작자 누름 유지 (2a)
    resume: bool = False
    swap_done: bool = False
    mcu_mode: int = MODE_PATROL
    slide_pos: float = 0.45            # 차체 옆면 → 헤드 (m)
    head_rpm: float = 0.0


@dataclass
class Command:
    v: float = 0.0
    w: float = 0.0
    request: int = REQ_NONE
    slide_m: float = 0.45
    head_rpm: float = 0.0
    state: str = "WAIT"
    reason: str = ""
    step: int = 0


class PoseFilter:
    """오도메트리 적분 + RTK 위치 섞기 + 곧게 갈 때 RTK 궤적으로 방향 고치기."""

    def __init__(self, pose: Pose, k_pos: float = 0.3, k_yaw: float = 0.2):
        self.x, self.y, self.yaw = pose
        self.gyro_bias = 0.0          # rad/s, 멈춰 있을 때 배움 (learn_bias)
        self.bias_n = 0
        self.k_pos, self.k_yaw = k_pos, k_yaw
        self._anchor: Optional[Tuple[float, float, float, float, float]] = None   # gx, gy, ox, oy, dist

    @property
    def pose(self) -> Pose:
        return self.x, self.y, self.yaw

    def learn_bias(self, rate: float) -> None:
        """정지 중 자이로 각속도 = 치우침. 처음 50 표본은 평균, 그 뒤는 느린 지수 평균."""
        self.bias_n += 1
        k = 1.0 / self.bias_n if self.bias_n < 50 else 0.02
        self.gyro_bias += k * (rate - self.gyro_bias)

    def step(self, dx: float, dyaw: float, gnss: Optional[Tuple[float, float]], err: Optional[float],
             dt: float = 0.0) -> Pose:
        dyaw -= self.gyro_bias * dt
        self.yaw = wrap(self.yaw + dyaw * 0.5)
        self.x += dx * math.cos(self.yaw)
        self.y += dx * math.sin(self.yaw)
        self.yaw = wrap(self.yaw + dyaw * 0.5)
        if gnss is not None and err is not None and err < 0.5:
            k = self.k_pos * min(1.0, 0.05 / max(err, 0.01))
            self.x += k * (gnss[0] - self.x)
            self.y += k * (gnss[1] - self.y)
            if abs(dyaw) < 0.002 and dx > 0 and err <= 0.10:
                if self._anchor is None:
                    self._anchor = (gnss[0], gnss[1], self.x, self.y, 0.0)
                else:
                    gx, gy, ox, oy, dist = self._anchor
                    dist += dx
                    if dist > 2.0:
                        h_g = math.atan2(gnss[1] - gy, gnss[0] - gx)
                        h_o = math.atan2(self.y - oy, self.x - ox)
                        self.yaw = wrap(self.yaw + self.k_yaw * wrap(h_g - h_o))
                        self._anchor = None
                    else:
                        self._anchor = (gx, gy, ox, oy, dist)
            else:
                self._anchor = None
        return self.pose

    def correct_row(self, p0: Tuple[float, float], u: Tuple[float, float], d_left: float, yaw_meas: float,
                    k_lat: float = 0.2, k_yaw: float = 0.2) -> None:
        """열 선을 지표로: 지도의 열 선 (p0, 방향 u) 에서 왼쪽으로 d_left 떨어져 있고 방향이 yaw_meas 라는 라이다 측정.
        수관 아래 RTK 가 float 일 때 위치의 옆 성분과 방향을 여기서 고친다 (앞뒤 성분은 오도메트리)."""
        nx, ny = -u[1], u[0]                                  # 왼쪽 법선
        cur = (self.x - p0[0]) * nx + (self.y - p0[1]) * ny
        e = d_left - cur
        self.x += k_lat * e * nx
        self.y += k_lat * e * ny
        self.yaw = wrap(self.yaw + k_yaw * wrap(yaw_meas - self.yaw))


def pursue_points(pose: Pose, pts: np.ndarray, v: float, lookahead: float, w_max: float) -> Tuple[float, float]:
    """위치 기준 pure pursuit. (ω, 길에서 옆 거리)."""
    x, y, yaw = pose
    d = np.hypot(pts[:, 0] - x, pts[:, 1] - y)
    i0 = int(np.argmin(d))
    j = i0
    while j < len(pts) - 1 and math.hypot(pts[j, 0] - x, pts[j, 1] - y) < lookahead:
        j += 1
    tx, ty = pts[j]
    c, s = math.cos(-yaw), math.sin(-yaw)
    bx = c * (tx - x) - s * (ty - y)
    by = s * (tx - x) + c * (ty - y)
    L2 = bx * bx + by * by
    kappa = 2.0 * by / L2 if L2 > 1e-6 else 0.0
    # 길에서 옆 거리 (가장 가까운 선분)
    k = min(i0, len(pts) - 2)
    p0, p1 = pts[k], pts[k + 1]
    seg = p1 - p0
    n = np.linalg.norm(seg)
    dev = 0.0 if n < 1e-9 else float((seg[0] * (y - p0[1]) - seg[1] * (x - p0[0])) / n)
    return max(-w_max, min(w_max, v * kappa)), dev


def line_pts(a: Tuple[float, float], b: Tuple[float, float], ds: float = 0.1) -> np.ndarray:
    n = max(2, int(math.dist(a, b) / ds) + 1)
    return np.c_[np.linspace(a[0], b[0], n), np.linspace(a[1], b[1], n)]


@dataclass
class Prim:
    kind: str                          # "path" / "pivot"
    pts: Optional[np.ndarray] = None
    yaw: float = 0.0


def turn_prims(end: Tuple[float, float], yaw_end: float, start: Tuple[float, float], yaw_start: float,
               cfg: AutoConfig = DEFAULT) -> List[Prim]:
    """앞 통과 끝 → 다음 통과 시작. 곧게 나가 → (반원 | 제자리 회전 + 옆 이동 + 제자리 회전) → 곧게 들어감."""
    p = cfg.plan
    u0 = np.array([math.cos(yaw_end), math.sin(yaw_end)])
    u1 = np.array([math.cos(yaw_start), math.sin(yaw_start)])
    P0, P3 = np.array(end), np.array(start)
    P1 = P0 + u0 * p.exit_len
    P2 = P3 - u1 * p.exit_len
    d = float(np.linalg.norm(P2 - P1))
    prims = [Prim("path", line_pts(tuple(P0), tuple(P1)))]
    if d >= 2.0 * p.turn_r:
        c = (P1 + P2) / 2.0
        r = d / 2.0
        a0 = math.atan2(P1[1] - c[1], P1[0] - c[0])
        # 도는 방향: 나가는 방향 u0 쪽으로 볼록하게
        side = np.cross(np.r_[u0, 0.0], np.r_[P2 - P1, 0.0])[2]
        sweep = -math.pi if side < 0 else math.pi
        ang = a0 + np.linspace(0.0, sweep, max(8, int(abs(sweep) * r / 0.1)))
        prims.append(Prim("path", np.c_[c[0] + r * np.cos(ang), c[1] + r * np.sin(ang)]))
    else:
        h = math.atan2(P2[1] - P1[1], P2[0] - P1[0]) if d > 0.05 else yaw_start
        prims.append(Prim("pivot", yaw=h))
        if d > 0.05:
            prims.append(Prim("path", line_pts(tuple(P1), tuple(P2))))
        prims.append(Prim("pivot", yaw=yaw_start))
    prims.append(Prim("path", line_pts(tuple(P2), tuple(P3))))
    return prims


def recover_prims(pose: Pose, start: Tuple[float, float], yaw_start: float, cfg: AutoConfig = DEFAULT) -> List[Prim]:
    """회전 중 이탈 뒤 다시 짠 길: 지금 자리 → (제자리 회전) → 다음 통과 들어가는 점 → (제자리 회전) → 시작."""
    P3 = np.array(start)
    P2 = P3 - np.array([math.cos(yaw_start), math.sin(yaw_start)]) * cfg.plan.exit_len
    P0 = np.array(pose[:2])
    prims: List[Prim] = []
    if np.linalg.norm(P2 - P0) < 1.2:
        # 들어가는 점 가까이: 짧은 길 (앞보기 0.8~1.0 m 보다 짧다) 과 제자리 회전을 거듭하면 가로 경사에서 미끄러져
        # 다시 벗어난다 (2026-11-25 Isaac 가로 경사 8°: 마지막 회전에서 17 번). 통과 방향으로 돌고 지금 자리에서 곧게
        prims.append(Prim("pivot", yaw=yaw_start))
        prims.append(Prim("path", line_pts(tuple(P0), tuple(P3))))
        return prims
    prims.append(Prim("pivot", yaw=math.atan2(P2[1] - P0[1], P2[0] - P0[0])))
    prims.append(Prim("path", line_pts(tuple(P0), tuple(P2))))
    prims.append(Prim("pivot", yaw=yaw_start))
    prims.append(Prim("path", line_pts(tuple(P2), tuple(P3))))
    return prims


class Executive:
    def __init__(self, steps: Sequence[Step], pose0: Pose, cfg: AutoConfig = DEFAULT,
                 geofence: Optional[Sequence[Tuple[float, float]]] = None):
        self.cfg = cfg
        self.steps = list(steps)
        self.i = 0
        self.state = "WAIT"
        self.prev_state = "WAIT"
        self.pf = PoseFilter(pose0)
        self.tracker = RowTracker(cfg)
        self.follower = RowFollower(cfg)
        self.yaw_gov = YawGovernor(cfg)
        self.sup = Supervisor(cfg, geofence)
        self.prims: List[Prim] = []
        self.pi = 0
        self.v = 0.0
        self.t = 0.0
        self.s_along = 0.0
        self.exit_left = 0.0
        self.slide = cfg.robot.slide_min
        self.head = 0.0
        self.request = REQ_DRIVE
        self.log: List[str] = []
        self.t_state = 0.0
        self.fix_wait = 0.0
        self.blind = 0.0                  # 이번 통과에서 열 없이 ENTER 로 간 거리 (m)
        self.turn_target: Tuple[Tuple[float, float], float] = ((0.0, 0.0), 0.0)
        self._seed = 0

    # ---- 도움 ----
    def _step(self) -> Optional[Step]:
        return self.steps[self.i] if self.i < len(self.steps) else None

    def _weeding(self) -> bool:
        s = self._step()
        return s is not None and s.kind == "pass" and s.job is not None and s.job.mode in "AB"

    def _rowpass(self) -> bool:
        """오른쪽에 열이 있는 통과 (제초 또는 빈 통과). 이때는 라이다 열을 따라간다."""
        s = self._step()
        return s is not None and s.kind == "pass" and s.job is not None and s.job.row >= 0

    def _goto(self, st: str) -> None:
        if st != self.state:
            self.log.append(f"{self.t:8.1f} {self.state} -> {st} (step {self.i})")
            self.t_state = self.t
        self.state = st

    def _next(self) -> None:
        self.i += 1
        s = self._step()
        if s is None:
            self._goto("DONE")
            return
        if s.kind == "turn":
            nxt = self.steps[self.i + 1] if self.i + 1 < len(self.steps) else None
            prev = self.steps[self.i - 1]
            ye = math.atan2(prev.end[1] - prev.start[1], prev.end[0] - prev.start[0])
            target = nxt if nxt is not None and nxt.kind == "pass" else None
            if target is None:                       # 회전 뒤 교체면 그 다음 통과로
                target = self.steps[self.i + 2]
            ys = math.atan2(target.end[1] - target.start[1], target.end[0] - target.start[0])
            self.prims = turn_prims(prev.end, ye, target.start, ys, self.cfg)
            self.turn_target = (target.start, ys)
            self.pi = 0
            self._goto("TURN")
        elif s.kind == "swap":
            self._goto("SWAP")
        else:
            self._begin_pass()

    def _begin_pass(self) -> None:
        self.tracker.reset()
        self.s_along = 0.0
        self.blind = 0.0
        self._goto("SPINUP" if self._weeding() else "ENTER")

    def _pass_line(self) -> Tuple[np.ndarray, float]:
        s = self._step()
        return line_pts(s.start, s.end), math.atan2(s.end[1] - s.start[1], s.end[0] - s.start[0])

    def _progress(self) -> float:
        s = self._step()
        ux, uy = s.end[0] - s.start[0], s.end[1] - s.start[1]
        L = math.hypot(ux, uy)
        x, y, _ = self.pf.pose
        return ((x - s.start[0]) * ux + (y - s.start[1]) * uy) / L

    # ---- 한 주기 ----
    def tick(self, sn: Sensors) -> Command:
        cfg, r = self.cfg, self.cfg.robot
        dt = sn.dt
        self.t += dt
        if self.v == 0.0 and abs(sn.odom_dx) < 1e-6 and self.state in ("SPINUP", "SWAP", "WAIT", "EXIT", "HOLD"):
            self.pf.learn_bias(sn.odom_dyaw / dt)          # 멈춰 있음 (지령 0, 바퀴 0): 자이로 치우침 배움
        pose = self.pf.step(sn.odom_dx, sn.odom_dyaw, sn.gnss_xy, sn.gnss_err, dt)
        self._seed += 1
        ts = self.tracker.step(sn.trunk_pts, sn.odom_dx, sn.odom_dyaw, dt, seed=self._seed)
        line = ts.line if ts.fresh else None
        st = self.state
        if line is not None:
            self.blind = 0.0
        elif st == "ENTER":
            self.blind += abs(sn.odom_dx)
        v_t, w, reason = 0.0, 0.0, ""
        cmd = Command(state=st, step=self.i)

        if st == "DONE":
            self.head, self.slide = 0.0, r.slide_min
            return self._out(cmd, 0.0, 0.0, "done", sn)
        if not sn.enable:
            if st != "WAIT":
                self.prev_state = st if st != "HOLD" else self.prev_state
            self._goto("WAIT")
            self.v = 0.0
            self.head = 0.0
            return self._out(cmd, 0.0, 0.0, "no_enable", sn)
        if st == "WAIT":
            self.request = REQ_DRIVE
            if self.prev_state == "WAIT":
                if self._step() is None:
                    self._goto("DONE")
                elif self._step().kind == "pass":
                    self._begin_pass()
                else:
                    self.i -= 1
                    self._next()
            else:
                self._goto("SPINUP" if self.prev_state in ("FOLLOW", "ENTER", "SPINUP") and self._weeding()
                           else self.prev_state)
            return self._out(cmd, 0.0, 0.0, "enable", sn)

        # ---- 감독 ----
        in_row = st in ("FOLLOW",) and not self._near_end()
        # RTK 는 회전 (나가는 직선과 들어가는 직선 사이) 에만 요구. 없으면 멈춰 fix_wait_s 기다리고, 그래도 없으면 래치
        need_fix = st == "TURN" and 1 <= self.pi < len(self.prims) - 1
        fix_ok = sn.gnss_err is not None and sn.gnss_err <= self.cfg.guard.hdop_ok
        if need_fix and not fix_ok:
            self.fix_wait += dt
        else:
            self.fix_wait = 0.0
        path_dev = None
        if st == "TURN" and self.pi < len(self.prims) and self.prims[self.pi].kind == "path":
            _, path_dev = pursue_points(pose, self.prims[self.pi].pts, max(self.v, 0.1), 1.0, r.w_max)
        v_set = r.v_weed if self._weeding() else (r.v_turn if st == "TURN" else r.v_patrol)
        g = self.sup.step(dt, abs(self.v), sn.obstacle_pts, line, need_row=in_row and self._rowpass(),
                          pose_xy=pose[:2], path_dev=path_dev, pos_err=sn.gnss_err,
                          need_fix=need_fix and self.fix_wait > self.cfg.guard.fix_wait_s, v_set=v_set,
                          dx=sn.odom_dx)
        if g.stop and st not in ("HOLD", "SWAP"):
            self.prev_state = st
            self._goto("HOLD")
            self.log.append(f"{self.t:8.1f} HOLD {g.reason}")
            st = "HOLD"
        if st == "HOLD":
            self.head = 0.0
            why = self.sup.latched
            if sn.resume and self.sup.resume(sn.obstacle_pts, v_set):
                back = self.prev_state
                if back == "TURN" and why == "path_dev":
                    # 회전 길에서 벗어난 채 재개: 옛 길을 고집하면 곧바로 다시 선다 (2026-11-25 Isaac 8° 경사: 제자리
                    # 회전 중 내리막으로 1.7 m 밀려 690 번 정지). 지금 자리에서 다음 통과 시작까지 길을 다시 짠다
                    self.prims = recover_prims(pose, *self.turn_target, self.cfg)
                    self.pi = 0
                if back == "FOLLOW":
                    back = "ENTER"
                if back == "ENTER" and self._weeding():
                    back = "SPINUP"
                self._goto(back)
            return self._out(cmd, 0.0, 0.0, "hold:" + (self.sup.latched or ""), sn)

        # ---- 상태별 ----
        if st == "SWAP":
            self.request = REQ_DRIVE
            self.head, self.slide = 0.0, r.slide_min
            if sn.swap_done:
                self._next()
            return self._out(cmd, 0.0, 0.0, "swap", sn)

        if st == "SPINUP":
            self.request = REQ_WEED
            self.head = 4000.0
            if line is not None:
                self.slide = self.follower.slide = self.follower.step(ts, self._step().job.mode, 0.0, 0.0, dt).slide_m
            if sn.mcu_mode == MODE_WEED and sn.head_rpm >= 3200.0:
                self._goto("ENTER")
            return self._out(cmd, 0.0, 0.0, "spinup", sn)

        if st == "ENTER":
            pts, yaw = self._pass_line()
            self.s_along = self._progress()
            v_t = r.v_weed if self._weeding() else r.v_patrol
            # 들어가기 전 방향 맞추기: 회전 끝 방향 오차가 크면 (Isaac: 스키드 덜 돎으로 28°) 제자리에서 돌린다.
            # 그대로 따라가면 0.7 m 밖으로 돌아나가 열 예측 문 (gate_init 0.6 m) 밖이 된다
            yerr = wrap(yaw - pose[2])
            if abs(yerr) > 0.3 and self.s_along < 1.5 and line is None:
                return self._drive(cmd, 0.0, max(-r.w_pivot, min(r.w_pivot, 1.5 * yerr)), "align", sn)
            if self._rowpass():
                if line is not None:
                    dc = self.follower.step(ts, self._step().job.mode, v_t, g.scale, dt)
                    if self._weeding():
                        self.slide = dc.slide_m
                    if abs(dc.lat_err) < 0.3:
                        self._goto("FOLLOW")
                w, _ = pursue_points(pose, pts, max(self.v, 0.05), 1.0, r.w_max)
                # 열 없이 (이번 통과에서 열을 다시 잡기 전까지) 3 m 넘게 가면 정지. 재개해도 열이 없으면 곧바로
                # 다시 선다 (2026-11-24 Isaac: 재개마다 3 s 씩 더 들어가 줄기에 박혔다 → 조작자가 옮겨 놓아야 한다).
                # 열 가운데서 놓쳤다가 재개하면 그 자리부터 다시 3 m 를 준다 (blind 는 열을 잡으면 0)
                if line is None and self.blind > 3.0:
                    self.prev_state = "ENTER"
                    self.sup.latch("row_not_found")
                    self._goto("HOLD")
                    return self._out(cmd, 0.0, 0.0, "row_not_found", sn)
                v_t = min(v_t, 0.15)
            else:
                w, _ = pursue_points(pose, pts, max(self.v, 0.05), 1.5, r.w_max)
                if self.s_along >= math.dist(self._step().start, self._step().end) - 0.05:
                    self._next()
                    return self._out(cmd, 0.0, 0.0, "deadhead_end", sn)
            return self._drive(cmd, v_t * g.scale, w, "enter", sn)

        if st == "FOLLOW":
            mode = self._step().job.mode
            weed = self._weeding()
            v_pass = r.v_weed if weed else r.v_patrol
            dc = self.follower.step(ts, mode, v_pass, g.scale, dt)
            if line is not None and ts.n_inliers >= 4:
                self._row_fix(line)
            if weed:
                self.slide = dc.slide_m
            else:
                self.slide, self.head = r.slide_min, 0.0
                self.follower.slide = r.slide_min
            self.s_along = self._progress()
            L = math.dist(self._step().start, self._step().end)
            # 끝: 마지막 줄기가 헤드 뒤로 지났고 계획 길이의 끝 3 m 안, 또는 계획 길이를 넘음
            last_behind = ts.x_last < r.head_x - r.head_r - 0.15
            near_end = self.s_along > L - 2 * r.front_x - 3.0
            if (last_behind and near_end) or self.s_along > L + 1.0:
                self.exit_left = self.cfg.plan.exit_len
                self.exit_yaw = pose[2]
                self._goto("EXIT")
            elif near_end and (dc.reason == "no_row" or ts.n_inliers <= 3):
                # 열 끝: 앞에 줄기가 없어 선이 끊김 → 방향을 지키며 곧게 (헤드 서보는 마지막 값)
                if not hasattr(self, "hold_yaw") or self.hold_yaw is None:
                    self.hold_yaw = pose[2]
                w = max(-r.w_max, min(r.w_max, 1.5 * wrap(self.hold_yaw - pose[2])))
                return self._drive(cmd, v_pass * g.scale, w, "end_straight", sn)
            if dc.reason != "no_row":
                self.hold_yaw = None
            self.follower.v = dc.v
            self.v = dc.v
            return self._out(cmd, dc.v, dc.w, dc.reason, sn)

        if st == "EXIT":
            self.head = 0.0
            self.slide = r.slide_min
            if self.exit_left > 0:
                self.exit_left -= max(sn.odom_dx, 0.0)
                v_t = r.v_weed if sn.mcu_mode == MODE_WEED else r.v_patrol
                w = max(-r.w_max, min(r.w_max, 1.5 * wrap(self.exit_yaw - pose[2])))
                return self._drive(cmd, v_t * g.scale, w, "exit", sn)
            parked = sn.slide_pos <= r.slide_min + 0.005 and sn.head_rpm < 100.0
            self.request = REQ_DRIVE if parked else REQ_WEED
            if parked and sn.mcu_mode == MODE_PATROL:
                self._next()
            return self._out(cmd, 0.0, 0.0, "exit_wait", sn)

        if st == "TURN":
            self.request = REQ_DRIVE
            self.head, self.slide = 0.0, r.slide_min
            if self.pi >= len(self.prims):
                self._next()
                return self._out(cmd, 0.0, 0.0, "turn_end", sn)
            if need_fix and not fix_ok:
                return self._out(cmd, 0.0, 0.0, "fix_wait", sn)
            pr = self.prims[self.pi]
            if pr.kind == "pivot":
                e = wrap(pr.yaw - pose[2])
                if abs(e) < math.radians(2.0):
                    self.pi += 1
                    return self._out(cmd, 0.0, 0.0, "pivot_done", sn)
                self.v = 0.0
                w = max(-r.w_pivot, min(r.w_pivot, 2.0 * e))
                return self._out(cmd, 0.0, w, "pivot", sn)
            end = pr.pts[-1]
            if math.hypot(end[0] - pose[0], end[1] - pose[1]) < 0.15 or self._past_end(pose, pr.pts):
                self.pi += 1
                return self._drive(cmd, self.v, 0.0, "seg_done", sn)
            w, _ = pursue_points(pose, pr.pts, max(self.v, 0.05), 0.8, r.w_max)
            return self._drive(cmd, r.v_turn * g.scale, w, "turn", sn)
        return self._out(cmd, 0.0, 0.0, "?", sn)

    def _near_end(self) -> bool:
        s = self._step()
        if s is None or s.kind != "pass":
            return False
        r = self.cfg.robot
        return self.s_along > math.dist(s.start, s.end) - 2 * r.front_x - 3.0

    def _past_end(self, pose: Pose, pts: np.ndarray) -> bool:
        """가장 가까운 점이 끝 3 점 안이고, 끝 접선 방향으로 끝을 지남."""
        d = np.hypot(pts[:, 0] - pose[0], pts[:, 1] - pose[1])
        if int(np.argmin(d)) < len(pts) - 3:
            return False
        a, b = pts[-2], pts[-1]
        u = b - a
        return float((pose[0] - b[0]) * u[0] + (pose[1] - b[1]) * u[1]) > 0.0

    def _row_fix(self, line: RowLine) -> None:
        """지금 통과의 계획 길 = 열 선을 왼쪽으로 center_to_row 옮긴 선. 라이다 열 선으로 위치 옆 성분·방향 고침."""
        s = self._step()
        ux, uy = s.end[0] - s.start[0], s.end[1] - s.start[1]
        L = math.hypot(ux, uy)
        ux, uy = ux / L, uy / L
        c = self.cfg.robot.center_to_row
        p0 = (s.start[0] + uy * c, s.start[1] - ux * c)        # 오른쪽으로 c = 열 선
        d_left = -line.a / math.hypot(1.0, line.b)
        yaw_meas = math.atan2(uy, ux) - math.atan(line.b)
        self.pf.correct_row(p0, (ux, uy), d_left, yaw_meas)

    def _drive(self, cmd: Command, v_t: float, w: float, reason: str, sn: Sensors) -> Command:
        r = self.cfg.robot
        dv = r.a_max * sn.dt if v_t > self.v else r.a_brake * sn.dt
        self.v = self.v + max(-dv, min(dv, v_t - self.v))
        self.follower.v = self.v
        return self._out(cmd, self.v, w, reason, sn)

    def _out(self, cmd: Command, v: float, w: float, reason: str, sn: Sensors) -> Command:
        if sn.dt > 0 and self.state in ("ENTER", "FOLLOW", "EXIT", "TURN"):
            w_meas = sn.odom_dyaw / sn.dt - self.pf.gyro_bias
            v, w = self.yaw_gov.step(v, w, w_meas, sn.dt)
        else:
            self.yaw_gov.reset()
        self.v = v
        self.follower.v = v
        cmd.v, cmd.w, cmd.reason = v, w, reason
        cmd.request = self.request
        cmd.slide_m, cmd.head_rpm = self.slide, self.head
        cmd.state, cmd.step = self.state, self.i
        return cmd
