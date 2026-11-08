"""팔 기본 시나리오 시뮬레이션 (WBS G6) — 하드웨어 없이 스크립트·CI 로 도는 100 Hz 운동학 시뮬레이션.

구성 (docs/software-architecture.md 2절의 노드를 순수 Python 으로 묶음):
  조작기 신호 → state_machine.StateMachine (50 Hz) → command_gate (arm_enable 없으면 감속 정지)
  → 경로 추종 (plan_arm 경로, 경로 매개변수 s 의 사다리꼴 속도) → tip_speed.limit_joint_speeds (S4)
  → 관절 적분 (100 Hz, ros2_control 주기와 같음)

모델 한계: 관절은 지령을 그대로 따라간다고 본다 (추종 오차·백래시·처짐 없음). 동역학, 브레이크 체결 시간,
드라이버 지연은 없다. 경로 위에서만 감속하므로 정지 중에도 경로를 벗어나지 않는다고 가정한다
(실제로는 브레이크 체결 시 관절별로 멈춤 → J6 측정).

판정 (매 주기): 금지 구역 KF·KR 진입 0, 감시점 최고 속도 ≤ 0.5 m/s (S4), 관절 속도 ≤ 관절 최고 속도,
상태 머신 순서 (팔 작업 → 복귀 → IDLE → 주행 허가), S9 (팔 전개 중 주행 요청 거부), G11 (통신 끊김 200 ms 안
SAFE_STOP), 고장 시 정지.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence

import numpy as np

from orchard_rover import plan_arm as pa
from orchard_rover.motion_check import keep_out
from orchard_rover.state_machine import Event, Inputs, State, StateMachine
from orchard_rover.tip_speed import TIP_SPEED_LIMIT_M_S, limit_joint_speeds, peak_speed

DT = 0.01                 # 100 Hz (G4 제어 주기)
SM_EVERY = 2              # 상태 머신 50 Hz
PATH_ACC = 60.0           # 경로 가속도 (관절 최대 성분 기준 deg/s², 잠정)
STOP_ACC = 120.0          # 허가 해제 시 감속 (deg/s², 잠정)
STOW_TOL_DEG = 0.5        # 운반 자세 판정
CORNER_DEG = 10.0         # 경유점에서 이보다 크게 꺾이면 멈췄다 간다
SPEED_EPS = 1e-6


@dataclass
class Log:
    t: List[float] = field(default_factory=list)
    q: List[np.ndarray] = field(default_factory=list)
    peak_m_s: List[float] = field(default_factory=list)
    joint_ratio: List[float] = field(default_factory=list)   # 관절 속도 / 최고 속도 최대
    state: List[str] = field(default_factory=list)
    keep_out_hits: int = 0
    events: List[str] = field(default_factory=list)


class ArmSim:
    def __init__(self, q0: Sequence[float] = None) -> None:
        self.q = np.array(pa.NAMED_POSES["T3_transport"] if q0 is None else q0, float)
        self.qd = np.zeros(6)
        self.t = 0.0
        self.tick = 0
        self.sm = StateMachine()
        self.heartbeat = True
        self.fault = False
        self.log = Log()
        self._sdot = 0.0
        self._out = self.sm.outputs

    # ---- 입력 ----
    def stowed(self) -> bool:
        return float(np.max(np.abs(self.q - pa.NAMED_POSES["T3_transport"]))) <= STOW_TOL_DEG

    def inputs(self) -> Inputs:
        moving = float(np.max(np.abs(self.qd))) > SPEED_EPS
        return Inputs(estop_pressed=False, heartbeat_received=self.heartbeat, arm_stowed=self.stowed(),
                      wheels_stopped=True, arm_stopped=not moving, charger_connected=False, main_power_on=True,
                      tool_power_on=self._out.tool_power, tool_latched=True, tilt_ok=True,
                      fault_active=self.fault, self_test_ok=True)

    def request(self, event: Event) -> bool:
        """요청을 다음 상태 머신 주기에 넣는다. 수락 여부를 돌려준다."""
        while self.tick % SM_EVERY:
            self._step(None)
        before = self.sm.state
        self._out = self.sm.step(self.t, self.inputs(), event)
        ok = self.sm.last_rejection is None and (self.sm.state is not before or event is None)
        self.log.events.append(f"{self.t:7.2f}s {event.value}: {'수락 → ' + self.sm.state.value if ok else self.sm.last_rejection}")
        self._integrate(None)
        return ok

    # ---- 한 주기 ----
    def _step(self, motion: Optional[Callable[[], np.ndarray]]) -> None:
        if self.tick % SM_EVERY == 0:
            self._out = self.sm.step(self.t, self.inputs())
        self._integrate(motion)

    def _integrate(self, motion: Optional[Callable[[], np.ndarray]]) -> None:
        qd = motion() if (motion is not None and self._out.arm_enable) else self._brake()
        lim = limit_joint_speeds(list(self.q), list(qd))       # tip_speed_limiter 노드 (최종 보호)
        qd = np.array(lim.joint_deg_s)
        self._sdot *= lim.scale
        self.log.t.append(self.t)
        self.log.q.append(self.q.copy())
        self.log.peak_m_s.append(peak_speed(list(self.q), list(qd)))
        self.log.joint_ratio.append(float(np.max(np.abs(qd) / pa.VMAX)))
        self.log.state.append(self.sm.state.value)
        if keep_out(pa.as_dict(self.q)):
            self.log.keep_out_hits += 1
        self.qd = qd
        self.q = self.q + qd * DT
        self.t += DT
        self.tick += 1

    # ---- 경로 추종 ----
    _u = np.zeros(6)

    def _brake(self) -> np.ndarray:
        self._sdot = max(0.0, self._sdot - STOP_ACC * DT)
        return self._sdot * self._u

    def follow(self, path: Sequence[np.ndarray], until: Optional[Callable[["ArmSim"], bool]] = None,
               max_time: float = 120.0) -> bool:
        """경유점을 차례로 따라간다. 허가가 없으면 경로 위에서 감속 정지하고 기다린다. 완료면 True."""
        t_end = self.t + max_time
        pts = [np.asarray(p, float) for p in path]
        lens = [float(np.max(np.abs(b - a))) for a, b in zip(pts[:-1], pts[1:])]
        # 멈춰야 하는 경유점: 끝, 그리고 진행 방향이 CORNER_DEG 넘게 꺾이는 곳 (RRT 경유점 등)
        stop = {len(pts) - 1}
        for i in range(1, len(pts) - 1):
            a, b = pts[i] - pts[i - 1], pts[i + 1] - pts[i]
            na, nb = np.linalg.norm(a), np.linalg.norm(b)
            if na > 0 and nb > 0 and math.degrees(math.acos(min(1.0, float(a @ b) / (na * nb)))) > CORNER_DEG:
                stop.add(i)
        for i in range(1, len(pts)):
            b = pts[i]
            after = 0.0
            k = i
            while k not in stop:
                after += lens[k]
                k += 1
            while True:
                rem_vec = b - self.q
                rem = float(np.max(np.abs(rem_vec)))
                if rem < 1e-9:
                    break
                if until is not None and until(self):
                    return False
                if self.t > t_end:
                    return False
                u = rem_vec / rem
                self._u = u
                joint_cap = float(np.min(pa.VMAX / np.maximum(np.abs(u), 1e-12)))
                unit_peak = peak_speed(list(self.q), list(u))          # 경로 속도 1 deg/s 일 때 (m/s)
                tip_cap = TIP_SPEED_LIMIT_M_S / unit_peak * (1.0 - 1e-6) if unit_peak > 0 else math.inf
                sdot_cap = min(joint_cap, tip_cap, math.sqrt(2.0 * PATH_ACC * (rem + after)))

                def motion(u=u, sdot_cap=sdot_cap, rem=rem) -> np.ndarray:
                    self._sdot = min(sdot_cap, self._sdot + PATH_ACC * DT)
                    return min(self._sdot, rem / DT) * u
                self._step(motion)
        self._sdot = 0.0
        self.qd = np.zeros(6)
        return True

    def wait(self, seconds: float) -> None:
        for _ in range(int(round(seconds / DT))):
            self._step(None)


def _stats(log: Log) -> Dict[str, float]:
    return {"ticks": len(log.t), "peak_m_s": max(log.peak_m_s, default=0.0),
            "joint_ratio": max(log.joint_ratio, default=0.0), "keep_out_hits": log.keep_out_hits}


@dataclass
class ScenarioResult:
    name: str
    ok: bool
    checks: Dict[str, bool]
    stats: Dict[str, float]
    events: List[str]


def _result(name: str, sim: ArmSim, checks: Dict[str, bool]) -> ScenarioResult:
    st = _stats(sim.log)
    checks = {**checks, "금지 구역 진입 0": st["keep_out_hits"] == 0,
              "감시점 속도 ≤ 0.5 m/s": st["peak_m_s"] <= TIP_SPEED_LIMIT_M_S + 1e-9,
              "관절 속도 ≤ 최고 속도": st["joint_ratio"] <= 1.0 + 1e-9}
    return ScenarioResult(name, all(checks.values()), checks, st, sim.log.events)


def _task_path(t: pa.Target, start: np.ndarray) -> List[np.ndarray]:
    tr = pa.target_trajectory(t, seed=7, start=start)
    if not tr.ok:
        raise RuntimeError(f"계획 실패: {t.name}")
    segs = tr.segments[:3]                  # 펴기, 접근, 후퇴 (복귀는 다음 목표나 복귀 요청에서)
    out: List[np.ndarray] = []
    for s in segs:
        out += s.path if not out else s.path[1:]
    return out


def scenario_work_cycle(targets: Sequence[str] = ("front_mid", "left_mid", "top_2m")) -> ScenarioResult:
    """운반 자세 → 수관 목표 3 곳 작업 → S9 확인 → 운반 자세 복귀 → 주행 허가."""
    sim = ArmSim()
    sim.wait(0.1)
    checks = {"BOOT → IDLE": sim.sm.state is State.IDLE}
    checks["REQUEST_ARM 수락"] = sim.request(Event.REQUEST_ARM)
    by_name = {t.name: t for t in pa.TARGETS}
    for name in targets:
        path = _task_path(by_name[name], sim.q.copy())
        if not pa.edge_ok(sim.q, path[0], step=0.5):
            raise RuntimeError("경로 시작점 불일치")
        checks[f"{name} 도달"] = sim.follow(path) and float(np.max(np.abs(sim.q - path[-1]))) < 1e-6
    checks["팔 정지 후 REQUEST_IDLE 수락"] = (sim.wait(0.1) or True) and sim.request(Event.REQUEST_IDLE)
    checks["팔 전개 중 REQUEST_DRIVE 거부 (S9)"] = not sim.request(Event.REQUEST_DRIVE) \
        and "S9" in (sim.sm.last_rejection or "")
    checks["REQUEST_STOW 수락"] = sim.request(Event.REQUEST_STOW)
    stow = pa.plan_joint("stow", sim.q.copy(), pa.NAMED_POSES["T3_transport"], seed=77)
    checks["복귀 경로 계획"] = stow.ok
    sim.follow(stow.path)
    sim.wait(0.1)
    checks["복귀 후 자동 IDLE"] = sim.sm.state is State.IDLE
    checks["운반 자세 ±0.5°"] = sim.stowed()
    checks["REQUEST_DRIVE 수락"] = sim.request(Event.REQUEST_DRIVE)
    return _result("팔 작업 사이클", sim, checks)


def scenario_comms_loss() -> ScenarioResult:
    """펴는 도중 조작기 신호가 끊김 → 200 ms 안 SAFE_STOP, 경로 위 정지, 복구 후 복귀."""
    sim = ArmSim()
    sim.wait(0.1)
    sim.request(Event.REQUEST_ARM)
    path = _task_path(pa.TARGETS[0], sim.q.copy())
    t_cut = sim.t + 2.0
    sim.follow(path, until=lambda s: s.t >= t_cut)
    sim.heartbeat = False
    t0 = sim.t
    while sim.sm.state is not State.SAFE_STOP and sim.t < t0 + 1.0:
        sim._step(None)
    t_safe = sim.t - t0
    while float(np.max(np.abs(sim.qd))) > SPEED_EPS and sim.t < t0 + 5.0:
        sim._step(None)
    t_stop = sim.t - t0
    sim.heartbeat = True
    sim.wait(0.2)
    checks = {f"SAFE_STOP 진입 {t_safe * 1000:.0f} ms ≤ 200 ms": t_safe <= 0.200 + 1e-9,
              f"팔 정지 {t_stop:.2f} s ≤ 3 s": t_stop <= 3.0,
              "RESUME → IDLE": sim.request(Event.RESUME) and sim.sm.state is State.IDLE,
              "REQUEST_STOW 수락": sim.request(Event.REQUEST_STOW)}
    stow = pa.plan_joint("stow", sim.q.copy(), pa.NAMED_POSES["T3_transport"], seed=78)
    checks["정지 자세에서 복귀 계획"] = stow.ok
    sim.follow(stow.path)
    sim.wait(0.1)
    checks["복귀 후 IDLE"] = sim.sm.state is State.IDLE
    return _result("통신 끊김 (G11)", sim, checks)


def scenario_driver_fault() -> ScenarioResult:
    """접근 중 드라이버 고장 보고 → FAULT, 허가 해제, 정지. 고장 해소와 RESET 전에는 움직이지 않음."""
    sim = ArmSim()
    sim.wait(0.1)
    sim.request(Event.REQUEST_ARM)
    path = _task_path(pa.TARGETS[3], sim.q.copy())
    t_cut = sim.t + 1.5
    sim.follow(path, until=lambda s: s.t >= t_cut)
    sim.fault = True
    t0 = sim.t
    while sim.sm.state is not State.FAULT and sim.t < t0 + 1.0:
        sim._step(None)
    t_fault = sim.t - t0
    q_hold = None
    sim.wait(2.0)
    q_hold = sim.q.copy()
    rejected = not sim.request(Event.RESET)          # 고장이 남아 있으면 거부
    sim.wait(0.5)
    checks = {f"FAULT 진입 {t_fault * 1000:.0f} ms ≤ 40 ms": t_fault <= 0.04 + 1e-9,
              "FAULT 에서 팔 허가 없음": not sim.sm.outputs.arm_enable,
              "정지 유지": float(np.max(np.abs(sim.q - q_hold))) < 1e-9,
              "고장 남은 RESET 거부": rejected}
    sim.fault = False
    checks["고장 해소 후 RESET → BOOT → IDLE"] = sim.request(Event.RESET) and (sim.wait(0.1) or True) \
        and sim.sm.state is State.IDLE
    return _result("드라이버 고장", sim, checks)


SCENARIOS = (scenario_work_cycle, scenario_comms_loss, scenario_driver_fault)


def run_all() -> List[ScenarioResult]:
    return [f() for f in SCENARIOS]


def report(results: Optional[List[ScenarioResult]] = None) -> str:
    results = results if results is not None else run_all()
    lines = ["=== 팔 기본 시나리오 (G6, orchard_rover/sim_arm.py, 100 Hz 운동학) ==="]
    for r in results:
        lines.append(f"[{'통과' if r.ok else '실패'}] {r.name}: {r.stats['ticks']} 주기 "
                     f"({r.stats['ticks'] * DT:.1f} s), 최고 감시점 속도 {r.stats['peak_m_s']:.3f} m/s, "
                     f"관절 속도/최고 {r.stats['joint_ratio']:.2f}, 금지 구역 진입 {r.stats['keep_out_hits']}")
        lines += [f"   {'OK' if v else 'NG'} {k}" for k, v in r.checks.items()]
        lines += [f"   · {e}" for e in r.events]
    lines.append(f"시나리오 {len(results)}, 통과 {sum(r.ok for r in results)}")
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
