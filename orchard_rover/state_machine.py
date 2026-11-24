"""로봇 운용 상태 머신 (WBS G1). ROS에 의존하지 않는 순수 Python 이다.

ROS 노드는 센서와 조작기 값을 `Inputs` 로 모아 `step()` 을 주기마다 호출하고,
돌려받은 `Outputs` 를 하위 제어기로 넘기기만 한다. 시간은 호출자가 넘기므로 시험이
결정적이다.

이 모듈은 SW 감독 계층이다. 비상정지의 동력 차단(S19)은 배선 회로(E5)가, 통신 끊김의
마지막 방어는 MCU 워치독(G3)이 맡는다. 이 코드만으로 안전 기능이 성립하지 않는다.
구조와 근거는 docs/software-architecture.md 참고.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class State(str, Enum):
    BOOT = "BOOT"
    IDLE = "IDLE"
    DRIVE = "DRIVE"
    ARM_WORK = "ARM_WORK"
    ARM_STOW = "ARM_STOW"
    TOOL_CHANGE_PREP = "TOOL_CHANGE_PREP"
    TOOL_CHANGE = "TOOL_CHANGE"
    CHARGING = "CHARGING"
    SAFE_STOP = "SAFE_STOP"
    ESTOP = "ESTOP"
    FAULT = "FAULT"


class Event(str, Enum):
    """조작자 요청. 안전 쪽 전이는 요청 없이 `step()` 이 스스로 한다."""

    REQUEST_DRIVE = "REQUEST_DRIVE"
    REQUEST_ARM = "REQUEST_ARM"
    REQUEST_STOW = "REQUEST_STOW"
    REQUEST_IDLE = "REQUEST_IDLE"
    REQUEST_TOOL_CHANGE = "REQUEST_TOOL_CHANGE"
    TOOL_CHANGE_DONE = "TOOL_CHANGE_DONE"
    CHARGE_DONE = "CHARGE_DONE"
    RESUME = "RESUME"
    RESET = "RESET"


@dataclass(frozen=True, kw_only=True)
class Inputs:
    """한 주기의 입력. 빠뜨린 값이 안전한 값으로 채워지지 않도록 기본값을 두지 않는다."""

    estop_pressed: bool       # 비상정지 회로 상태 (유선·무선 합)
    heartbeat_received: bool  # 이번 주기에 조작기 신호를 받았는가
    arm_stowed: bool          # 팔이 운반 자세에 있는가
    wheels_stopped: bool      # 휠 속도 0
    arm_stopped: bool         # 전 관절 속도 0
    charger_connected: bool   # 충전기 연결 감지
    main_power_on: bool       # 동력 버스 전압 있음 (피드백)
    tool_power_on: bool       # 툴 커넥터 전압 있음 (피드백)
    tool_latched: bool        # 퀵체인저 잠김
    tilt_ok: bool             # 경사가 허용 범위 안 (G10)
    fault_active: bool        # 드라이버·BMS·브레이크 등 고장 보고
    self_test_ok: bool        # 시동 점검 통과


@dataclass(frozen=True, kw_only=True)
class Outputs:
    """하위 제어기에 내리는 허가. 안전 회로가 차단하면 이 값과 무관하게 동력은 끊긴다."""

    main_power: bool = False     # 동력 접촉기 투입 허가
    drive_enable: bool = False   # 주행 지령 허가
    arm_enable: bool = False     # 팔 지령 허가
    tool_power: bool = False     # 툴 전원 허가
    brake_release: bool = False  # 브레이크 해제 허가. False 는 체결
    stop_ramp: bool = False      # 감속 정지 수행 중


@dataclass(frozen=True)
class Timing:
    """시간 기준 [s]. 값은 잠정이며 J7 측정으로 조정한다."""

    tick_period_s: float = 0.020
    comms_timeout_s: float = 0.150
    comms_stop_budget_s: float = 0.200   # G11
    safe_stop_timeout_s: float = 3.0     # S12 15° 내리막 1 m 정지(약 2 s)에 여유를 둠
    stow_timeout_s: float = 30.0
    power_down_timeout_s: float = 1.0
    boot_timeout_s: float = 30.0

    def __post_init__(self) -> None:
        # 신호가 다음 주기에야 읽히는 지연과 판정이 다음 주기에야 나는 지연을 함께 본다.
        if self.comms_timeout_s + 2 * self.tick_period_s > self.comms_stop_budget_s:
            raise ValueError("통신 끊김 판정 + 주기 2회가 G11 의 200 ms 예산을 넘는다")


@dataclass(frozen=True)
class StateSpec:
    purpose: str
    entry: str       # 진입 조건
    exit: str        # 이탈 조건
    safe_state: State  # 이 상태에서 이상이 생길 때 가는 안전 상태
    outputs: Outputs


STOPPED = Outputs()

STATE_SPECS: dict[State, StateSpec] = {
    State.BOOT: StateSpec(
        "시동 점검",
        "전원 투입, 또는 RESET, TOOL_CHANGE_DONE, CHARGE_DONE",
        "점검 통과 시 IDLE, 충전기가 연결되어 있으면 CHARGING. 시간 초과나 고장은 FAULT",
        State.FAULT, STOPPED),
    State.IDLE: StateSpec(
        "대기. 동력은 있으나 지령 불가, 브레이크 체결",
        "BOOT 통과, 정지 후 REQUEST_IDLE, 복귀 완료, RESUME",
        "요청별 조건을 만족한 DRIVE, ARM_WORK, ARM_STOW, TOOL_CHANGE_PREP. 충전기 연결 시 CHARGING",
        State.FAULT, Outputs(main_power=True)),
    State.DRIVE: StateSpec(
        "원격 주행 (S20). 팔 운반 자세 필수 (S9)",
        "IDLE 에서 REQUEST_DRIVE. 팔 운반 자세, 휠과 팔 정지, 통신 정상, 경사 정상, 충전기 없음, 툴 전원 없음",
        "휠 정지 후 REQUEST_IDLE. 통신 끊김, 팔 이탈, 충전기 연결, 경사 초과는 SAFE_STOP",
        State.SAFE_STOP, Outputs(main_power=True, drive_enable=True, brake_release=True)),
    State.ARM_WORK: StateSpec(
        "차체 정지 상태의 원격 팔 작업과 전동 가위 사용",
        "IDLE 에서 REQUEST_ARM. 휠 정지, 통신 정상, 경사 정상, 충전기 없음, 툴 잠김",
        "REQUEST_STOW, 팔 정지 후 REQUEST_IDLE. 통신 끊김, 휠 움직임, 충전기 연결, 경사 초과는 SAFE_STOP",
        State.SAFE_STOP, Outputs(main_power=True, arm_enable=True, tool_power=True, brake_release=True)),
    State.ARM_STOW: StateSpec(
        "팔을 운반 자세로 복귀. 툴 전원 차단",
        "ARM_WORK 또는 IDLE 에서 REQUEST_STOW. 휠 정지, 통신 정상, 경사 정상, 충전기 없음",
        "운반 자세 도달과 팔 정지 시 IDLE. 통신 끊김, 휠 움직임, 충전기 연결, 경사 초과, 시간 초과는 SAFE_STOP",
        State.SAFE_STOP, Outputs(main_power=True, arm_enable=True, brake_release=True)),
    State.TOOL_CHANGE_PREP: StateSpec(
        "툴 교체 전 동력과 툴 전원 차단 확인 (H4)",
        "IDLE 에서 REQUEST_TOOL_CHANGE. 팔 운반 자세, 휠과 팔 정지, 충전기 없음",
        "동력과 툴 전원 피드백이 모두 꺼지면 TOOL_CHANGE. 시간 초과는 FAULT",
        State.FAULT, STOPPED),
    State.TOOL_CHANGE: StateSpec(
        "사람이 툴을 교체. 전원 없음 (H4)",
        "TOOL_CHANGE_PREP 에서 전원 차단 확인",
        "툴 잠김과 충전기 없음을 확인한 TOOL_CHANGE_DONE 은 BOOT. 전원이 다시 잡히면 FAULT",
        State.FAULT, STOPPED),
    State.CHARGING: StateSpec(
        "충전. 모든 동작 금지 (E6)",
        "IDLE 또는 BOOT 에서 충전기 연결 감지, 휠과 팔 정지",
        "충전기 분리 후 CHARGE_DONE 은 BOOT. 분리만으로는 나가지 않음. 차단 시간 뒤에도 전원이 있으면 FAULT",
        State.FAULT, STOPPED),
    State.SAFE_STOP: StateSpec(
        "감속 정지 후 정지 유지. 복구 가능",
        "동작 상태에서 통신 끊김, S9·E6 위반, 경사 초과, 복귀 시간 초과",
        "모두 정상이고 정지한 뒤 RESUME 은 IDLE. 정지 시간 초과는 FAULT",
        State.FAULT, Outputs(main_power=True, stop_ramp=True)),
    State.ESTOP: StateSpec(
        "비상정지 래치. 동력 차단, 브레이크 체결",
        "모든 상태에서 비상정지 작동",
        "비상정지 해제와 휠·팔 정지를 확인한 RESET 만 BOOT. 해제만으로는 나가지 않음",
        State.ESTOP, STOPPED),
    State.FAULT: StateSpec(
        "고장 래치. 동력 차단, 브레이크 체결",
        "ESTOP 을 뺀 모든 상태에서 고장 보고, 또는 안전 상태 진입 실패",
        "고장 해소, 비상정지 해제, 휠·팔 정지를 확인한 RESET 은 BOOT. 비상정지는 ESTOP",
        State.FAULT, STOPPED),
}

_S = State
_MOTION = (_S.DRIVE, _S.ARM_WORK, _S.ARM_STOW)

# 요청 없이 step() 이 일으키는 전이. ESTOP, FAULT 진입은 아래에서 전체 상태에 더한다.
_AUTO_EDGES = {
    (_S.BOOT, _S.IDLE),
    (_S.BOOT, _S.CHARGING),
    (_S.IDLE, _S.CHARGING),
    (_S.ARM_STOW, _S.IDLE),
    (_S.TOOL_CHANGE_PREP, _S.TOOL_CHANGE),
    *((m, _S.SAFE_STOP) for m in _MOTION),
}

# (현재 상태, 요청) -> 다음 상태. 표에 없는 조합은 전부 거부한다.
EVENT_TABLE: dict[tuple[State, Event], State] = {
    (_S.IDLE, Event.REQUEST_DRIVE): _S.DRIVE,
    (_S.IDLE, Event.REQUEST_ARM): _S.ARM_WORK,
    (_S.IDLE, Event.REQUEST_STOW): _S.ARM_STOW,
    (_S.IDLE, Event.REQUEST_TOOL_CHANGE): _S.TOOL_CHANGE_PREP,
    (_S.DRIVE, Event.REQUEST_IDLE): _S.IDLE,
    (_S.ARM_WORK, Event.REQUEST_IDLE): _S.IDLE,
    (_S.ARM_WORK, Event.REQUEST_STOW): _S.ARM_STOW,
    (_S.TOOL_CHANGE, Event.TOOL_CHANGE_DONE): _S.BOOT,
    (_S.CHARGING, Event.CHARGE_DONE): _S.BOOT,
    (_S.SAFE_STOP, Event.RESUME): _S.IDLE,
    (_S.ESTOP, Event.RESET): _S.BOOT,
    (_S.FAULT, Event.RESET): _S.BOOT,
}

ALLOWED_TRANSITIONS: frozenset[tuple[State, State]] = frozenset(
    _AUTO_EDGES
    | {(src, dst) for (src, _), dst in EVENT_TABLE.items()}
    | {(s, _S.ESTOP) for s in State if s is not _S.ESTOP}
    | {(s, _S.FAULT) for s in State if s not in (_S.ESTOP, _S.FAULT)}
)


def mermaid_state_diagram() -> str:
    """문서에 넣는 상태도. 시험이 문서 내용과 이 표를 대조한다."""
    edges = sorted((a.value, b.value) for a, b in ALLOWED_TRANSITIONS)
    return "\n".join(["stateDiagram-v2", "    [*] --> BOOT"]
                     + [f"    {a} --> {b}" for a, b in edges])


class StateMachine:
    def __init__(self, timing: Timing | None = None) -> None:
        self.timing = timing or Timing()
        self.state = State.BOOT
        self.reason = "전원 투입"     # 현재 상태로 들어온 이유
        self.last_rejection: str | None = None  # 최근 주기에 거부한 요청과 이유
        self._entered_at: float | None = None
        self._last_heartbeat: float | None = None
        self._last_step: float | None = None

    @property
    def outputs(self) -> Outputs:
        return STATE_SPECS[self.state].outputs

    def comms_ok(self, now: float) -> bool:
        return (self._last_heartbeat is not None
                and now - self._last_heartbeat < self.timing.comms_timeout_s)

    def step(self, now: float, inputs: Inputs, event: Event | None = None) -> Outputs:
        """한 주기를 처리한다. 안전 판정이 요청보다 먼저이고, 전이는 주기당 한 번이다."""
        if self._last_step is not None and now < self._last_step:
            raise ValueError("시간은 단조 증가해야 한다")
        if self._entered_at is None:
            self._entered_at = now
        # 주기가 지연되면 이번 수신을 믿지 않는다. 멈췄던 동안의 신호를 알 수 없기 때문이다.
        stalled = (self._last_step is not None
                   and now - self._last_step >= self.timing.comms_timeout_s)
        if inputs.heartbeat_received and not stalled:
            self._last_heartbeat = now
        self._last_step = now
        self.last_rejection = None

        before = self.state
        self._monitor(now, inputs)
        if event is not None:
            if self.state is not before:
                self.last_rejection = f"{event.value}: 같은 주기에 {self.state.value} 로 전이됨"
            else:
                self._handle_event(now, inputs, event)
        return self.outputs

    def _enter(self, now: float, target: State, reason: str) -> None:
        if (self.state, target) not in ALLOWED_TRANSITIONS:
            # 코드 결함 방어. 표에 없는 전이는 하지 않고 고장으로 멈춘다.
            reason = f"금지 전이 시도 {self.state.value}->{target.value}: {reason}"
            target = State.FAULT
        self.state = target
        self.reason = reason
        self._entered_at = now

    def _monitor(self, now: float, i: Inputs) -> None:
        s = self.state
        if i.estop_pressed:
            if s is not _S.ESTOP:
                self._enter(now, _S.ESTOP, "비상정지 작동")
            return
        if s is _S.ESTOP:
            return  # 해제되어도 RESET 전까지 유지
        if i.fault_active:
            if s is not _S.FAULT:
                self._enter(now, _S.FAULT, "고장 보고")
            return

        elapsed = now - self._entered_at
        t = self.timing
        if s in _MOTION:
            problem = self._motion_problem(now, i)
            if problem is None and s is _S.ARM_STOW and elapsed >= t.stow_timeout_s:
                problem = "운반 자세 복귀 시간 초과"
            if problem is not None:
                self._enter(now, _S.SAFE_STOP, problem)
            elif s is _S.ARM_STOW and i.arm_stowed and i.arm_stopped:
                self._enter(now, _S.IDLE, "운반 자세 복귀 완료")
        elif s is _S.BOOT:
            if i.charger_connected and i.wheels_stopped and i.arm_stopped:
                # IDLE 을 거치면 충전기가 연결된 채 동력 투입을 한 번 허가하게 된다.
                self._enter(now, _S.CHARGING, "충전기 연결")
            elif i.self_test_ok:
                self._enter(now, _S.IDLE, "시동 점검 통과")
            elif elapsed >= t.boot_timeout_s:
                self._enter(now, _S.FAULT, "시동 점검 시간 초과")
        elif s is _S.IDLE:
            if i.charger_connected and i.wheels_stopped and i.arm_stopped:
                self._enter(now, _S.CHARGING, "충전기 연결")
        elif s is _S.TOOL_CHANGE_PREP:
            if not i.main_power_on and not i.tool_power_on:
                self._enter(now, _S.TOOL_CHANGE, "전원 차단 확인")
            elif elapsed >= t.power_down_timeout_s:
                self._enter(now, _S.FAULT, "툴 교체 전 전원 차단 실패")
        elif s is _S.TOOL_CHANGE:
            if i.main_power_on or i.tool_power_on:
                self._enter(now, _S.FAULT, "툴 교체 중 전원 감지")
        elif s is _S.CHARGING:
            # 접촉기가 떨어질 시간을 준다. 그 뒤에도 전원이 있으면 차단 실패다.
            if (i.main_power_on or i.tool_power_on) and elapsed >= t.power_down_timeout_s:
                self._enter(now, _S.FAULT, "충전 중 전원 감지")
        elif s is _S.SAFE_STOP:
            if not (i.wheels_stopped and i.arm_stopped) and elapsed >= t.safe_stop_timeout_s:
                self._enter(now, _S.FAULT, "안전 정지 시간 초과")

    def _motion_problem(self, now: float, i: Inputs) -> str | None:
        if not self.comms_ok(now):
            return "조작기 통신 끊김"
        if i.charger_connected:
            return "동작 중 충전기 연결"
        if not i.tilt_ok:
            return "경사 한계 초과"
        if self.state is _S.DRIVE:
            if not i.arm_stowed:
                return "주행 중 팔이 운반 자세를 벗어남"
            if i.tool_power_on:
                return "주행 중 툴 전원 감지"
        elif not i.wheels_stopped:
            return "팔 동작 중 휠 움직임"
        return None

    def _handle_event(self, now: float, i: Inputs, event: Event) -> None:
        target = EVENT_TABLE.get((self.state, event))
        if target is None:
            self.last_rejection = f"{event.value}: {self.state.value} 에서 받지 않는 요청"
            return
        problem = self._guard(now, i, event)
        if problem is not None:
            self.last_rejection = f"{event.value}: {problem}"
            return
        self._enter(now, target, event.value)

    def _guard(self, now: float, i: Inputs, event: Event) -> str | None:
        """전이를 막는 첫 조건을 돌려준다. 없으면 None."""
        checks: list[tuple[bool, str]]
        stopped = [(i.wheels_stopped, "휠이 움직임"), (i.arm_stopped, "팔이 움직임")]
        operable = [(self.comms_ok(now), "조작기 통신 없음"),
                    (i.tilt_ok, "경사 한계 초과"),
                    (not i.charger_connected, "충전기 연결됨 (E6)")]
        if event is Event.REQUEST_DRIVE:
            checks = [(i.arm_stowed, "팔이 운반 자세가 아님 (S9)"),
                      (not i.tool_power_on, "툴 전원이 켜져 있음"),
                      *stopped, *operable]
        elif event is Event.REQUEST_ARM:
            checks = [(i.tool_latched, "툴이 잠기지 않음"),
                      (i.wheels_stopped, "휠이 움직임"), *operable]
        elif event is Event.REQUEST_STOW:
            checks = [(i.wheels_stopped, "휠이 움직임"), *operable]
        elif event is Event.REQUEST_IDLE:
            checks = stopped
        elif event is Event.REQUEST_TOOL_CHANGE:
            checks = [(i.arm_stowed, "팔이 운반 자세가 아님"),
                      (not i.charger_connected, "충전기 연결됨 (E6)"), *stopped]
        elif event is Event.TOOL_CHANGE_DONE:
            checks = [(i.tool_latched, "툴이 잠기지 않음"),
                      (not i.charger_connected, "충전기 연결됨 (E6)")]
        elif event is Event.CHARGE_DONE:
            checks = [(not i.charger_connected, "충전기가 아직 연결됨 (E6)")]
        elif event is Event.RESUME:
            checks = [*stopped, *operable]
        else:  # RESET
            checks = [(not i.estop_pressed, "비상정지가 해제되지 않음"),
                      (not i.fault_active, "고장이 해소되지 않음"), *stopped]
        return next((why for ok, why in checks if not ok), None)
