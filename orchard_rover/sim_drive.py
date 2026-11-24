"""주행 기본 시나리오 시뮬레이션 (WBS G6) — 6륜 스키드 조향 차체의 100 Hz 운동학·종방향 힘 모델.

평면 경사 위의 차체 (x, y, 요, 속도, 요 속도). 지령은 상태 머신 (50 Hz) 과 command_gate 를 거쳐 들어가고,
가속도 한계 (power_budget.ACCEL 0.5 m/s²) 와 휠 최고 회전수 (drive_unit.DriveUnitParams) 로 잘린다.
매 주기 구동력 요구를 접지 한계 (μ × 수직 하중, 축별 분배는 traction_check.wheel_shares, 좌우 이동은
CG 높이 × tan 롤) 와 휠 토크 능력 (DriveUnitParams 연속·피크) 에 비교한다.

질량·CG 는 calc_gate 케이스 6wd-real-arm (drive_unit.gate_params), 운반 자세. 파라미터 출처는 각 모듈 참고.
모델 한계: 휠 미끄럼·서스펜션 동작·지면 요철·모터 전류 동특성은 없다. 접지 한계를 넘으면 "미끄럼"으로 판정만 한다
(실제 미끄러짐을 모사하지 않는다). 측면 경사에서 미끄러져 내려가는 횡 운동도 판정만 한다.

시나리오: 평지 직진·비상 정지 (S5, S12), 제자리 90° 선회 (S9), 15° 등판 (S6), 15° 내리막 정지 (S12, μ 0.4),
15° 횡경사 주행 (S8 운반 자세 전도), 통신 끊김 (G11), 팔 전개 중 주행 요청 거부 (S9).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from orchard_rover import traction_check as tc
from orchard_rover.drive_unit import ACCEL_M_S2, SPEED_MAX_M_S, DriveUnitParams, gate_params
from orchard_rover.state_machine import Event, Inputs, State, StateMachine

G = 9.81
DT = 0.01
SM_EVERY = 2
SAFE_STOP_DECEL = 1.0      # SAFE_STOP 감속 (m/s², software-architecture.md G11 해석: S12 0.5 m 를 1.0 m/s² 로)
DRIVE_TILT_STOP_DEG = 18.0  # SF-05 제안: 운반 자세 18° 초과 시 주행 정지
IMU_ERROR_DEG = 1.0        # tilt_limits.IMU_ERROR_DEG
TURN_RATE = 0.567          # rad/s, drive_unit.TURN_WHEEL_M_S 0.3 / 반 트랙 0.529
TIP_MARGIN_MIN = 1.5       # S8 기준을 주행 운반 자세에도 적용


@dataclass
class Vehicle:
    mass: float
    cg_x: float          # 미들 휠 기준 m
    cg_z: float          # m
    half_track: float    # m (휠 접지 중심)
    x_front: float       # m
    x_rear: float        # m (음수)
    wheel_r: float       # m
    drive: DriveUnitParams

    @classmethod
    def default(cls) -> "Vehicle":
        p = gate_params()
        m = p.total_mass_kg
        cg_x = p.arm_mount_x * (p.arm_mass_kg + p.tool_mass_kg) / m / 1000.0
        return cls(m, cg_x, tc.CG_Z_MM / 1000.0, p.derived["y_wheel_c"] / 1000.0, p.x_front / 1000.0,
                   p.x_rear / 1000.0, p.derived["wheel_r"] / 1000.0, DriveUnitParams())

    @property
    def v_wheel_max(self) -> float:
        return self.drive.wheel_max_rpm * 2 * math.pi / 60.0 * self.wheel_r


@dataclass
class Ground:
    slope_deg: float = 0.0    # 경사각
    uphill_yaw_deg: float = 0.0   # 오르막 방향 (세계 요)
    mu: float = tc.MU_CLIMB
    crr: Optional[float] = None

    @property
    def rolling(self) -> float:
        return self.crr if self.crr is not None else tc.ROLLING_RESISTANCE[self.mu]


@dataclass
class Log:
    t: List[float] = field(default_factory=list)
    v: List[float] = field(default_factory=list)
    slip_ratio: List[float] = field(default_factory=list)       # 요구 / 접지 한계 (좌우 중 큰 쪽)
    torque_ratio: List[float] = field(default_factory=list)     # 최대 휠 토크 / 피크
    cont_ratio: List[float] = field(default_factory=list)       # 정속 구간 휠 토크 / 연속
    tip_margin: List[float] = field(default_factory=list)
    lateral_slip_ratio: List[float] = field(default_factory=list)
    wheel_speed_ratio: List[float] = field(default_factory=list)
    state: List[str] = field(default_factory=list)
    events: List[str] = field(default_factory=list)


class DriveSim:
    def __init__(self, ground: Ground = Ground(), vehicle: Optional[Vehicle] = None, yaw_deg: float = 0.0,
                 arm_stowed: bool = True) -> None:
        self.veh = vehicle or Vehicle.default()
        self.g = ground
        self.x = self.y = 0.0
        self.yaw = math.radians(yaw_deg)
        self.v = 0.0
        self.w = 0.0
        self.t = 0.0
        self.tick = 0
        self.sm = StateMachine()
        self.heartbeat = True
        self.arm_stowed = arm_stowed
        self.cmd = (0.0, 0.0)
        self.estop_decel: Optional[float] = None     # 비상 정지 지령 (최대 제동)
        self.log = Log()
        self._out = self.sm.outputs

    # ---- 경사 ----
    def attitude_deg(self) -> Tuple[float, float]:
        """(피치 앞 들림 +, 롤 왼쪽 들림 +)."""
        a = math.radians(self.g.slope_deg)
        rel = self.yaw - math.radians(self.g.uphill_yaw_deg)
        pitch = math.degrees(math.atan(math.tan(a) * math.cos(rel)))
        roll = math.degrees(math.asin(math.sin(a) * math.sin(rel)))
        return pitch, roll

    def gravity_body(self) -> Tuple[float, float, float]:
        """차체 좌표 중력 가속도 성분 (전방, 좌측, 법선) m/s²."""
        a = math.radians(self.g.slope_deg)
        rel = self.yaw - math.radians(self.g.uphill_yaw_deg)
        return -G * math.sin(a) * math.cos(rel), G * math.sin(a) * math.sin(rel), G * math.cos(a)

    def tilt_ok(self) -> bool:
        pitch, roll = self.attitude_deg()
        tilt = math.degrees(math.acos(math.cos(math.radians(pitch)) * math.cos(math.radians(roll))))
        return tilt + IMU_ERROR_DEG <= DRIVE_TILT_STOP_DEG

    def inputs(self) -> Inputs:
        stopped = abs(self.v) < 1e-6 and abs(self.w) < 1e-6
        return Inputs(estop_pressed=False, heartbeat_received=self.heartbeat, arm_stowed=self.arm_stowed,
                      wheels_stopped=stopped, arm_stopped=True, charger_connected=False, main_power_on=True,
                      tool_power_on=False, tool_latched=True, tilt_ok=self.tilt_ok(), fault_active=False,
                      self_test_ok=True)

    def request(self, event: Event) -> bool:
        while self.tick % SM_EVERY:
            self.step()
        before = self.sm.state
        self._out = self.sm.step(self.t, self.inputs(), event)
        ok = self.sm.last_rejection is None and self.sm.state is not before
        self.log.events.append(f"{self.t:7.2f}s {event.value}: "
                               f"{'수락 → ' + self.sm.state.value if ok else self.sm.last_rejection}")
        self._integrate()
        return ok

    # ---- 한 주기 ----
    def step(self) -> None:
        if self.tick % SM_EVERY == 0:
            self._out = self.sm.step(self.t, self.inputs())
        self._integrate()

    def _target(self) -> Tuple[float, float, float]:
        """(목표 속도, 목표 요 속도, 허용 감속). command_gate: 주행 허가가 없으면 0."""
        if self.estop_decel is not None:
            return 0.0, 0.0, self.estop_decel
        if self._out.stop_ramp:
            return 0.0, 0.0, SAFE_STOP_DECEL
        if not self._out.drive_enable:
            return 0.0, 0.0, SAFE_STOP_DECEL
        return self.cmd[0], self.cmd[1], ACCEL_M_S2

    def _integrate(self) -> None:
        veh = self.veh
        v_t, w_t, dec = self._target()
        v_t = max(-SPEED_MAX_M_S, min(SPEED_MAX_M_S, v_t))
        # 휠 속도 한계 안으로 (v ± w·b)
        lim = veh.v_wheel_max
        side = abs(v_t) + abs(w_t) * veh.half_track
        if side > lim:
            v_t, w_t = v_t * lim / side, w_t * lim / side
        acc_lim = dec if abs(v_t) < abs(self.v) or v_t * self.v < 0 else ACCEL_M_S2
        dv = max(-acc_lim * DT, min(acc_lim * DT, v_t - self.v))
        a_cmd = dv / DT
        ang_acc = ACCEL_M_S2 / veh.half_track
        dw = max(-ang_acc * DT, min(ang_acc * DT, w_t - self.w))
        self._check(a_cmd)
        self.v += dv
        self.w += dw
        self.yaw += self.w * DT
        self.x += self.v * math.cos(self.yaw) * DT
        self.y += self.v * math.sin(self.yaw) * DT
        self.t += DT
        self.tick += 1

    def _check(self, a_cmd: float) -> None:
        veh, g = self.veh, self.g
        gx, gy, gz = self.gravity_body()
        pitch, roll = self.attitude_deg()
        moving = abs(self.v) > 1e-6 or abs(a_cmd) > 1e-9
        roll_res = g.rolling * veh.mass * gz * (math.copysign(1.0, self.v) if abs(self.v) > 1e-6 else 0.0)
        f_need = veh.mass * (a_cmd - gx) + roll_res          # 구동 + / 제동 −
        n_total = veh.mass * gz
        side_share = 0.5 + veh.cg_z * math.tan(math.radians(roll)) / (2 * veh.half_track)
        n_low = n_total * min(side_share, 1 - side_share)     # 가벼운 쪽
        # 차체 회전이 있으면 좌우 휠 힘이 다르다. 선회 저항은 traction_check.turn_margin 으로 따로 본다
        f_side = abs(f_need) / 2.0
        self.log.slip_ratio.append(f_side / (g.mu * n_low) if n_low > 0 else math.inf)
        shares = tc.wheel_shares(_params(), veh.cg_x * 1000.0, pitch, veh.cg_z * 1000.0)
        heavy = max(shares.values()) / 2.0 * 2 * max(side_share, 1 - side_share)   # 가장 무거운 휠 하중 비율
        t_wheel = abs(f_need) * heavy * veh.wheel_r if moving else 0.0
        self.log.torque_ratio.append(t_wheel / veh.drive.wheel_peak_nm)
        self.log.cont_ratio.append(t_wheel / veh.drive.wheel_cont_nm if abs(a_cmd) < 1e-9 else 0.0)
        # 전도 여유 (운반 자세): 복원 / 전도 모멘트, 좌우·전후 중 작은 쪽
        lat = veh.half_track / (veh.cg_z * abs(math.tan(math.radians(roll)))) if abs(roll) > 1e-9 else math.inf
        arm = (veh.x_front - veh.cg_x) if pitch < 0 else (veh.cg_x - veh.x_rear)
        lon_tan = abs(math.tan(math.radians(pitch))) + abs(a_cmd) / G
        lon = arm / (veh.cg_z * lon_tan) if lon_tan > 1e-9 else math.inf
        self.log.tip_margin.append(min(lat, lon))
        self.log.lateral_slip_ratio.append(abs(gy) / (g.mu * gz))
        self.log.wheel_speed_ratio.append((abs(self.v) + abs(self.w) * veh.half_track) / veh.v_wheel_max)
        self.log.t.append(self.t)
        self.log.v.append(self.v)
        self.log.state.append(self.sm.state.value)

    def run(self, seconds: float, until: Optional[Callable[["DriveSim"], bool]] = None) -> float:
        t_end = self.t + seconds
        while self.t < t_end - 1e-9:
            if until is not None and until(self):
                break
            self.step()
        return self.t


_P = None


def _params():
    global _P
    if _P is None:
        _P = gate_params()
    return _P


# ---------------------------------------------------------------------------
# 시나리오
# ---------------------------------------------------------------------------
@dataclass
class ScenarioResult:
    name: str
    ok: bool
    checks: Dict[str, bool]
    stats: Dict[str, float]
    events: List[str]


def _result(name: str, sim: DriveSim, checks: Dict[str, bool], extra: Dict[str, float] = None) -> ScenarioResult:
    log = sim.log
    st = {"ticks": len(log.t), "max_slip": max(log.slip_ratio, default=0.0),
          "max_torque": max(log.torque_ratio, default=0.0), "max_cont": max(log.cont_ratio, default=0.0),
          "min_tip": min(log.tip_margin, default=math.inf), "max_lat_slip": max(log.lateral_slip_ratio, default=0.0),
          "max_wheel_speed": max(log.wheel_speed_ratio, default=0.0), **(extra or {})}
    checks = {**checks,
              f"접지 요구/한계 {st['max_slip']:.2f} ≤ 1": st["max_slip"] <= 1.0 + 1e-6,
              f"휠 토크/피크 {st['max_torque']:.2f} ≤ 1": st["max_torque"] <= 1.0,
              f"정속 휠 토크/연속 {st['max_cont']:.2f} ≤ 1": st["max_cont"] <= 1.0,
              f"전도 여유 {st['min_tip']:.2f} ≥ {TIP_MARGIN_MIN}": st["min_tip"] >= TIP_MARGIN_MIN,
              f"횡 미끄럼 요구/한계 {st['max_lat_slip']:.2f} ≤ 1": st["max_lat_slip"] <= 1.0,
              f"휠 속도/최고 {st['max_wheel_speed']:.2f} ≤ 1": st["max_wheel_speed"] <= 1.0 + 1e-9}
    return ScenarioResult(name, all(checks.values()), checks, st, log.events)


def _start(sim: DriveSim) -> bool:
    sim.run(0.1)
    return sim.request(Event.REQUEST_DRIVE)


def _drive_distance(sim: DriveSim, v: float, dist: float, w: float = 0.0, timeout: float = 60.0) -> None:
    x0, y0 = sim.x, sim.y
    sim.cmd = (v, w)
    sim.run(timeout, until=lambda s: math.hypot(s.x - x0, s.y - y0) >= dist)


def _emergency_stop(sim: DriveSim) -> Tuple[float, float]:
    """정지 지령: 반응 시간 (traction_check.REACTION_S) 동안 그대로, 이후 접지 한계 최대 제동. (거리 m, 시간 s)."""
    x0, y0, t0 = sim.x, sim.y, sim.t
    sim.run(tc.REACTION_S)
    gx, _, gz = sim.gravity_body()
    # 6 휠 모두 제동, 마찰 한계 μ·N. 진행 방향 중력 성분이 제동을 돕거나 (오르막) 줄인다 (내리막)
    decel = sim.g.mu * gz - math.copysign(1.0, sim.v) * gx
    sim.estop_decel = max(decel, 1e-3)
    sim.cmd = (0.0, 0.0)
    sim.run(30.0, until=lambda s: abs(s.v) < 1e-9)
    return math.hypot(sim.x - x0, sim.y - y0), sim.t - t0


def scenario_flat() -> ScenarioResult:
    sim = DriveSim(Ground(0.0, mu=tc.MU_BRAKE))
    checks = {"REQUEST_DRIVE 수락": _start(sim)}
    _drive_distance(sim, SPEED_MAX_M_S, 10.0)
    checks[f"최고 속도 {sim.v:.2f} m/s 도달 (S5 1.0)"] = abs(sim.v - SPEED_MAX_M_S) < 1e-6
    d, t = _emergency_stop(sim)
    checks[f"정지 거리 {d:.2f} m ≤ {tc.S12_STOP_FLAT_M} m (S12 평지, μ 0.4)"] = d <= tc.S12_STOP_FLAT_M
    return _result("평지 직진·정지", sim, checks, {"stop_m": d})


def scenario_turn() -> ScenarioResult:
    sim = DriveSim(Ground(0.0))
    checks = {"REQUEST_DRIVE 수락": _start(sim)}
    goal = sim.yaw + math.pi / 2

    def ctrl(s: DriveSim) -> bool:
        err = goal - s.yaw
        s.cmd = (0.0, max(-TURN_RATE, min(TURN_RATE, 2.0 * err)))
        return abs(err) < math.radians(0.5) and abs(s.w) < 1e-3
    sim.run(20.0, until=ctrl)
    sim.cmd = (0.0, 0.0)
    sim.run(1.0)
    err = math.degrees(abs(goal - sim.yaw))
    margin = tc.turn_margin(_params())
    checks[f"90° 선회 오차 {err:.2f}° ≤ 1°"] = err <= 1.0
    checks[f"제자리 선회 여유비 {margin:.2f} ≥ 1.5 (S9)"] = margin >= 1.5
    checks[f"위치 이동 {math.hypot(sim.x, sim.y) * 1000:.1f} mm ≤ 1 mm"] = math.hypot(sim.x, sim.y) <= 1e-3
    return _result("제자리 90° 선회", sim, checks, {"turn_margin": margin})


def scenario_climb() -> ScenarioResult:
    sim = DriveSim(Ground(tc.S6_CLIMB_DEG, 0.0, mu=tc.MU_CLIMB))
    checks = {"15° 경사에서 REQUEST_DRIVE 수락": _start(sim)}
    _drive_distance(sim, SPEED_MAX_M_S, 5.0)
    checks[f"15° 오르막 {sim.v:.2f} m/s 유지 (S6)"] = abs(sim.v - SPEED_MAX_M_S) < 1e-6
    sim.cmd = (0.0, 0.0)
    sim.run(5.0, until=lambda s: abs(s.v) < 1e-9)
    checks["오르막 정지"] = abs(sim.v) < 1e-9
    return _result("15° 등판 (μ 0.6)", sim, checks)


def scenario_downhill_stop() -> ScenarioResult:
    sim = DriveSim(Ground(tc.S12_SLOPE_DEG, 180.0, mu=tc.MU_BRAKE))   # 오르막 방향 180° = 진행 방향이 내리막
    checks = {"15° 내리막에서 REQUEST_DRIVE 수락": _start(sim)}
    _drive_distance(sim, SPEED_MAX_M_S, 5.0)
    d, t = _emergency_stop(sim)
    checks[f"정지 거리 {d:.2f} m ≤ {tc.S12_STOP_SLOPE_M} m (S12 15° 내리막, μ 0.4)"] = d <= tc.S12_STOP_SLOPE_M
    return _result("15° 내리막 정지 (μ 0.4)", sim, checks, {"stop_m": d})


def scenario_cross_slope() -> ScenarioResult:
    sim = DriveSim(Ground(15.0, 90.0, mu=tc.MU_CLIMB))     # 왼쪽이 오르막 → 차체 롤
    checks = {"횡경사 15° 에서 REQUEST_DRIVE 수락": _start(sim)}
    _drive_distance(sim, 0.5, 5.0)
    pitch, roll = sim.attitude_deg()
    checks[f"롤 {abs(roll):.1f}°, 경사 판정 정상 (18° 미만)"] = sim.tilt_ok()
    return _result("15° 횡경사 주행 0.5 m/s", sim, checks)


def scenario_comms_loss() -> ScenarioResult:
    sim = DriveSim(Ground(0.0))
    checks = {"REQUEST_DRIVE 수락": _start(sim)}
    _drive_distance(sim, SPEED_MAX_M_S, 5.0)
    sim.heartbeat = False
    x0, t0 = sim.x, sim.t
    sim.run(1.0, until=lambda s: s.sm.state is State.SAFE_STOP)
    t_safe = sim.t - t0
    sim.run(5.0, until=lambda s: abs(s.v) < 1e-9)
    checks[f"SAFE_STOP 진입 {t_safe * 1000:.0f} ms ≤ 200 ms (G11)"] = t_safe <= 0.2 + 1e-9
    checks[f"정지 {sim.t - t0:.2f} s ≤ 3 s (SAFE_STOP 시간 한계)"] = sim.t - t0 <= 3.0
    sim.heartbeat = True
    sim.run(0.2)
    checks["RESUME → IDLE"] = sim.request(Event.RESUME)
    return _result("주행 중 통신 끊김", sim, checks, {"stop_after_loss_m": sim.x - x0})


def scenario_s9_interlock() -> ScenarioResult:
    sim = DriveSim(Ground(0.0), arm_stowed=False)
    sim.run(0.1)
    rejected = not sim.request(Event.REQUEST_DRIVE)
    sim.cmd = (SPEED_MAX_M_S, 0.0)
    sim.run(2.0)
    checks = {"팔 전개 중 REQUEST_DRIVE 거부 (S9)": rejected and "S9" in (sim.sm.last_rejection or sim.log.events[-1]),
              "지령이 있어도 차체 정지 (command_gate)": abs(sim.x) < 1e-9 and abs(sim.v) < 1e-9}
    return _result("S9 인터록", sim, checks)


SCENARIOS = (scenario_flat, scenario_turn, scenario_climb, scenario_downhill_stop, scenario_cross_slope,
             scenario_comms_loss, scenario_s9_interlock)


def run_all() -> List[ScenarioResult]:
    return [f() for f in SCENARIOS]


def report(results: Optional[List[ScenarioResult]] = None) -> str:
    results = results if results is not None else run_all()
    veh = Vehicle.default()
    lines = ["=== 주행 기본 시나리오 (G6, orchard_rover/sim_drive.py, 100 Hz) ===",
             f"질량 {veh.mass:.1f} kg (6wd-real-arm), CG x {veh.cg_x * 1000:.0f} mm z {veh.cg_z * 1000:.0f} mm, "
             f"휠 최고 {veh.v_wheel_max:.2f} m/s, 휠 토크 연속 {veh.drive.wheel_cont_nm:.1f} / 피크 "
             f"{veh.drive.wheel_peak_nm:.1f} N·m"]
    for r in results:
        lines.append(f"[{'통과' if r.ok else '실패'}] {r.name}: {r.stats['ticks']} 주기 ({r.stats['ticks'] * DT:.1f} s)")
        lines += [f"   {'OK' if v else 'NG'} {k}" for k, v in r.checks.items()]
        lines += [f"   · {e}" for e in r.events]
    lines.append(f"시나리오 {len(results)}, 통과 {sum(r.ok for r in results)}")
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
