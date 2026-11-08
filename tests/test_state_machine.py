"""상태 머신(WBS G1): 금지 전이와 안전 동작 검증. ROS 없이 돈다."""

from __future__ import annotations

import ast
import dataclasses
import random
import re
from pathlib import Path

import pytest

import orchard_rover.state_machine as sm_module
from orchard_rover.state_machine import (ALLOWED_TRANSITIONS, EVENT_TABLE, STATE_SPECS, Event, Inputs,
                                         State, StateMachine, Timing, mermaid_state_diagram)

DT = 0.020
DOC = Path(__file__).resolve().parents[1] / "docs" / "software-architecture.md"


def healthy(**changes) -> Inputs:
    """운반 자세로 정지, 전원 정상, 신호 수신 중인 입력."""
    base = Inputs(estop_pressed=False, heartbeat_received=True, arm_stowed=True, wheels_stopped=True,
                  arm_stopped=True, charger_connected=False, main_power_on=True, tool_power_on=False,
                  tool_latched=True, tilt_ok=True, fault_active=False, self_test_ok=True)
    return dataclasses.replace(base, **changes)


class Rig:
    """시간을 한 주기씩 진행하는 시험 도구."""

    def __init__(self, timing: Timing | None = None) -> None:
        self.sm = StateMachine(timing)
        self.now = 0.0

    def step(self, inputs: Inputs | None = None, event: Event | None = None) -> State:
        self.now += DT
        self.sm.step(self.now, inputs or healthy(), event)
        return self.sm.state

    def run(self, seconds: float, inputs: Inputs | None = None) -> State:
        for _ in range(round(seconds / DT)):
            self.step(inputs)
        return self.sm.state

    def to(self, target: State) -> "Rig":
        """정상 경로로 target 까지 간다."""
        self.step()
        assert self.sm.state is State.IDLE
        if target is State.IDLE:
            return self
        if target is State.DRIVE:
            self.step(event=Event.REQUEST_DRIVE)
        elif target is State.ARM_WORK:
            self.step(event=Event.REQUEST_ARM)
        elif target is State.ARM_STOW:
            self.step(healthy(arm_stowed=False), Event.REQUEST_STOW)
        elif target is State.TOOL_CHANGE_PREP:
            self.step(event=Event.REQUEST_TOOL_CHANGE)
        elif target is State.TOOL_CHANGE:
            self.step(event=Event.REQUEST_TOOL_CHANGE)
            self.step(healthy(main_power_on=False))
        elif target is State.CHARGING:
            self.step(healthy(charger_connected=True))
        elif target is State.SAFE_STOP:
            self.step(event=Event.REQUEST_DRIVE)
            self.step(healthy(tilt_ok=False))
        elif target is State.ESTOP:
            self.step(healthy(estop_pressed=True))
        elif target is State.FAULT:
            self.step(healthy(fault_active=True))
        assert self.sm.state is target
        return self


@pytest.fixture
def rig() -> Rig:
    return Rig()


# ---- 모든 상태에 진입·이탈 조건과 안전 상태가 있다 (G1 검토 항목의 자동 확인) ----

def test_every_state_is_specified() -> None:
    assert set(STATE_SPECS) == set(State)
    for state, spec in STATE_SPECS.items():
        assert spec.purpose and spec.entry and spec.exit, state
        assert spec.safe_state in (State.SAFE_STOP, State.ESTOP, State.FAULT), state


def test_every_state_has_a_path_to_its_safe_state() -> None:
    for state, spec in STATE_SPECS.items():
        assert spec.safe_state is state or (state, spec.safe_state) in ALLOWED_TRANSITIONS, state


def test_every_state_is_reachable_and_can_be_left() -> None:
    reached = {State.BOOT}
    frontier = [State.BOOT]
    while frontier:
        current = frontier.pop()
        for src, dst in ALLOWED_TRANSITIONS:
            if src is current and dst not in reached:
                reached.add(dst)
                frontier.append(dst)
    assert reached == set(State)
    assert {src for src, _ in ALLOWED_TRANSITIONS} == set(State)


@pytest.mark.parametrize("state", list(State))
def test_stop_states_give_no_motion_permission(state: State) -> None:
    out = STATE_SPECS[state].outputs
    if state not in (State.DRIVE, State.ARM_WORK, State.ARM_STOW):
        assert not (out.drive_enable or out.arm_enable or out.tool_power or out.brake_release), state


def test_drive_and_arm_are_never_enabled_together() -> None:
    assert not any(s.outputs.drive_enable and s.outputs.arm_enable for s in STATE_SPECS.values())
    drive = STATE_SPECS[State.DRIVE].outputs
    assert drive.drive_enable and not drive.arm_enable and not drive.tool_power
    work = STATE_SPECS[State.ARM_WORK].outputs
    assert work.arm_enable and work.tool_power and not work.drive_enable


# ---- 표에 없는 조합은 전부 거부 ----

@pytest.mark.parametrize("state", list(State))
@pytest.mark.parametrize("event", list(Event))
def test_event_outside_the_table_is_rejected(state: State, event: Event) -> None:
    if (state, event) in EVENT_TABLE:
        return
    rig = Rig()
    if state is not State.BOOT:
        rig.to(state)
    else:
        rig.step(healthy(self_test_ok=False))
    before = rig.sm.state
    # 현재 상태를 유지하게 하는 입력으로 요청만 보낸다.
    keep = {State.BOOT: healthy(self_test_ok=False),
            State.TOOL_CHANGE: healthy(main_power_on=False),
            State.TOOL_CHANGE_PREP: healthy(),
            State.CHARGING: healthy(charger_connected=True, main_power_on=False),
            State.ARM_STOW: healthy(arm_stowed=False),
            State.ESTOP: healthy(estop_pressed=True),
            State.FAULT: healthy(fault_active=True)}.get(state, healthy())
    assert rig.step(keep, event) is before
    assert rig.sm.last_rejection is not None


@pytest.mark.parametrize("src,dst", [
    (State.DRIVE, State.ARM_WORK),
    (State.ARM_WORK, State.DRIVE),
    (State.ARM_STOW, State.DRIVE),
    (State.CHARGING, State.DRIVE),
    (State.CHARGING, State.ARM_WORK),
    (State.CHARGING, State.IDLE),
    (State.TOOL_CHANGE, State.IDLE),
    (State.TOOL_CHANGE, State.ARM_WORK),
    (State.ESTOP, State.IDLE),
    (State.ESTOP, State.DRIVE),
    (State.FAULT, State.IDLE),
    (State.SAFE_STOP, State.DRIVE),
    (State.SAFE_STOP, State.ARM_WORK),
    (State.DRIVE, State.TOOL_CHANGE),
    (State.ARM_WORK, State.TOOL_CHANGE_PREP),
    (State.IDLE, State.TOOL_CHANGE),
    (State.BOOT, State.DRIVE),
])
def test_forbidden_transition_is_not_in_the_table(src: State, dst: State) -> None:
    assert (src, dst) not in ALLOWED_TRANSITIONS


def test_attempted_forbidden_transition_ends_in_fault(rig: Rig) -> None:
    rig.to(State.DRIVE)
    rig.sm._enter(rig.now, State.TOOL_CHANGE, "코드 결함 흉내")
    assert rig.sm.state is State.FAULT
    assert "금지 전이" in rig.sm.reason


# ---- S9: 팔 전개 중 주행 금지 ----

def test_s9_cannot_start_driving_with_arm_deployed(rig: Rig) -> None:
    rig.to(State.IDLE)
    assert rig.step(healthy(arm_stowed=False), Event.REQUEST_DRIVE) is State.IDLE
    assert "S9" in rig.sm.last_rejection


def test_s9_arm_leaving_stow_while_driving_stops(rig: Rig) -> None:
    rig.to(State.DRIVE)
    assert rig.step(healthy(arm_stowed=False)) is State.SAFE_STOP
    assert not rig.sm.outputs.drive_enable


def test_s9_arm_work_gives_no_drive_permission_and_wheel_motion_stops(rig: Rig) -> None:
    rig.to(State.ARM_WORK)
    assert not rig.sm.outputs.drive_enable
    assert rig.step(healthy(arm_stowed=False, wheels_stopped=False)) is State.SAFE_STOP


def test_s9_cannot_deploy_arm_while_wheels_turn(rig: Rig) -> None:
    rig.to(State.IDLE)
    assert rig.step(healthy(wheels_stopped=False), Event.REQUEST_ARM) is State.IDLE


def test_s9_must_stow_to_drive_after_working(rig: Rig) -> None:
    rig.to(State.ARM_WORK)
    deployed = healthy(arm_stowed=False)
    assert rig.step(deployed, Event.REQUEST_IDLE) is State.IDLE
    assert rig.step(deployed, Event.REQUEST_DRIVE) is State.IDLE
    assert rig.step(deployed, Event.REQUEST_STOW) is State.ARM_STOW
    assert not rig.sm.outputs.tool_power
    assert rig.step(deployed) is State.ARM_STOW
    assert rig.step() is State.IDLE  # 운반 자세 도달
    assert rig.step(event=Event.REQUEST_DRIVE) is State.DRIVE


def test_stow_timeout_goes_to_safe_stop(rig: Rig) -> None:
    rig.to(State.ARM_STOW)
    stuck = healthy(arm_stowed=False)
    assert rig.run(29.9, stuck) is State.ARM_STOW
    assert rig.run(0.2, stuck) is State.SAFE_STOP


# ---- S19: 비상정지 래치 ----

@pytest.mark.parametrize("state", list(State))
def test_estop_wins_from_every_state(state: State) -> None:
    rig = Rig()
    if state is not State.BOOT:
        rig.to(state)
    assert rig.step(healthy(estop_pressed=True)) is State.ESTOP
    out = rig.sm.outputs
    assert not (out.main_power or out.drive_enable or out.arm_enable or out.tool_power or out.brake_release)


def test_estop_latches_after_release(rig: Rig) -> None:
    rig.to(State.ESTOP)
    assert rig.run(5.0, healthy()) is State.ESTOP


@pytest.mark.parametrize("event", [e for e in Event if e is not Event.RESET])
def test_only_reset_leaves_estop(rig: Rig, event: Event) -> None:
    rig.to(State.ESTOP)
    assert rig.step(event=event) is State.ESTOP


def test_reset_is_refused_while_estop_is_pressed(rig: Rig) -> None:
    rig.to(State.ESTOP)
    assert rig.step(healthy(estop_pressed=True), Event.RESET) is State.ESTOP
    assert "비상정지" in rig.sm.last_rejection


def test_reset_is_refused_while_moving(rig: Rig) -> None:
    rig.to(State.ESTOP)
    assert rig.step(healthy(wheels_stopped=False), Event.RESET) is State.ESTOP
    assert rig.step(healthy(arm_stopped=False), Event.RESET) is State.ESTOP


def test_reset_goes_through_boot_and_does_not_restart_motion(rig: Rig) -> None:
    rig.to(State.DRIVE)
    rig.step(healthy(estop_pressed=True))
    assert rig.step(event=Event.RESET) is State.BOOT
    assert rig.step() is State.IDLE
    assert rig.run(1.0) is State.IDLE
    assert not rig.sm.outputs.drive_enable


def test_estop_during_fault_needs_reset_and_returns_to_fault_if_not_fixed(rig: Rig) -> None:
    rig.to(State.FAULT)
    assert rig.step(healthy(estop_pressed=True, fault_active=True)) is State.ESTOP
    assert rig.step(healthy(fault_active=True), Event.RESET) is State.ESTOP
    assert rig.step(healthy(fault_active=False), Event.RESET) is State.BOOT


# ---- 고장 래치 ----

def test_fault_latches_until_reset_and_needs_cause_cleared(rig: Rig) -> None:
    rig.to(State.FAULT)
    assert rig.run(1.0) is State.FAULT
    assert rig.step(healthy(fault_active=True), Event.RESET) is State.FAULT
    assert rig.step(event=Event.RESET) is State.BOOT


def test_boot_timeout_is_fault(rig: Rig) -> None:
    assert rig.run(29.9, healthy(self_test_ok=False)) is State.BOOT
    assert rig.run(0.2, healthy(self_test_ok=False)) is State.FAULT


# ---- G11: 통신 끊김 200 ms ----

@pytest.mark.parametrize("state", [State.DRIVE, State.ARM_WORK, State.ARM_STOW])
def test_comms_loss_reaches_safe_stop_within_200ms(state: State) -> None:
    rig = Rig()
    rig.to(state)
    last_ok = rig.now
    lost = healthy(heartbeat_received=False, arm_stowed=state is not State.ARM_STOW)
    while rig.sm.state is state:
        rig.step(lost)
    assert rig.sm.state is State.SAFE_STOP
    assert rig.now - last_ok <= 0.200 + 1e-9
    assert "통신" in rig.sm.reason
    assert not (rig.sm.outputs.drive_enable or rig.sm.outputs.arm_enable or rig.sm.outputs.tool_power)


@pytest.mark.parametrize("arrival_before_tick", [0.0, 0.005, 0.010, 0.015, 0.0199])
def test_comms_loss_budget_holds_for_any_heartbeat_phase(arrival_before_tick: float) -> None:
    """신호가 주기 사이 어느 시점에 왔든, 실제 마지막 수신부터 재도 200 ms 안이다."""
    rig = Rig()
    rig.to(State.DRIVE)
    actual_arrival = rig.now - arrival_before_tick
    while rig.sm.state is State.DRIVE:
        rig.step(healthy(heartbeat_received=False))
    assert rig.now - actual_arrival <= 0.180 + 1e-9


def test_timing_that_breaks_the_budget_is_refused() -> None:
    Timing(comms_timeout_s=0.160, tick_period_s=0.020)
    with pytest.raises(ValueError):
        Timing(comms_timeout_s=0.170, tick_period_s=0.020)


def test_short_heartbeat_gap_does_not_stop(rig: Rig) -> None:
    rig.to(State.DRIVE)
    rig.run(0.100, healthy(heartbeat_received=False))
    assert rig.sm.state is State.DRIVE
    assert rig.step() is State.DRIVE


def test_comms_return_does_not_resume_by_itself(rig: Rig) -> None:
    rig.to(State.DRIVE)
    rig.run(0.2, healthy(heartbeat_received=False))
    assert rig.sm.state is State.SAFE_STOP
    assert rig.run(2.0) is State.SAFE_STOP


def test_resume_needs_comms_and_stop_then_goes_to_idle_only(rig: Rig) -> None:
    rig.to(State.DRIVE)
    rig.run(0.2, healthy(heartbeat_received=False))
    assert rig.step(healthy(heartbeat_received=False), Event.RESUME) is State.SAFE_STOP
    assert rig.step(healthy(wheels_stopped=False), Event.RESUME) is State.SAFE_STOP
    assert rig.step(event=Event.RESUME) is State.IDLE
    assert not rig.sm.outputs.drive_enable


def test_no_motion_request_is_accepted_without_comms(rig: Rig) -> None:
    rig.to(State.IDLE)
    silent = healthy(heartbeat_received=False)
    rig.run(0.2, silent)
    for event in (Event.REQUEST_DRIVE, Event.REQUEST_ARM, Event.REQUEST_STOW):
        assert rig.step(silent, event) is State.IDLE


def test_never_having_heard_the_pendant_blocks_motion(rig: Rig) -> None:
    silent = healthy(heartbeat_received=False)
    rig.step(silent)
    assert rig.step(silent, Event.REQUEST_DRIVE) is State.IDLE


def test_stalled_supervisor_does_not_trust_a_late_heartbeat(rig: Rig) -> None:
    rig.to(State.DRIVE)
    rig.now += 0.5  # 주기가 0.5 s 멈춘 뒤 신호가 들어온 것처럼 보이는 경우
    assert rig.step() is State.SAFE_STOP


def test_stop_failure_escalates_to_fault(rig: Rig) -> None:
    rig.to(State.DRIVE)
    rolling = healthy(wheels_stopped=False, heartbeat_received=False)
    rig.run(0.2, rolling)
    assert rig.sm.state is State.SAFE_STOP
    assert rig.run(2.5, rolling) is State.SAFE_STOP
    assert rig.run(1.0, rolling) is State.FAULT
    assert not rig.sm.outputs.main_power


def test_time_going_backwards_is_refused(rig: Rig) -> None:
    rig.step()
    with pytest.raises(ValueError):
        rig.sm.step(rig.now - 1.0, healthy())


# ---- E6: 충전 중 동작 금지 ----

def test_e6_charger_stops_all_motion_permission(rig: Rig) -> None:
    rig.to(State.CHARGING)
    out = rig.sm.outputs
    assert not (out.main_power or out.drive_enable or out.arm_enable or out.tool_power or out.brake_release)


@pytest.mark.parametrize("event", [Event.REQUEST_DRIVE, Event.REQUEST_ARM, Event.REQUEST_STOW,
                                   Event.REQUEST_TOOL_CHANGE, Event.RESUME, Event.REQUEST_IDLE])
def test_e6_no_motion_request_while_charging(rig: Rig, event: Event) -> None:
    rig.to(State.CHARGING)
    assert rig.step(healthy(charger_connected=True, main_power_on=False), event) is State.CHARGING


@pytest.mark.parametrize("state", [State.DRIVE, State.ARM_WORK, State.ARM_STOW])
def test_e6_charger_during_motion_stops(state: State) -> None:
    rig = Rig()
    rig.to(state)
    assert rig.step(healthy(charger_connected=True, arm_stowed=state is not State.ARM_STOW)) is State.SAFE_STOP


def test_e6_unplugging_alone_does_not_leave_charging(rig: Rig) -> None:
    rig.to(State.CHARGING)
    assert rig.run(2.0, healthy(main_power_on=False)) is State.CHARGING


def test_e6_charge_done_refused_while_plugged(rig: Rig) -> None:
    rig.to(State.CHARGING)
    plugged = healthy(charger_connected=True, main_power_on=False)
    assert rig.step(plugged, Event.CHARGE_DONE) is State.CHARGING
    assert rig.step(healthy(main_power_on=False), Event.CHARGE_DONE) is State.BOOT


def test_e6_boot_with_charger_never_permits_power(rig: Rig) -> None:
    assert rig.step(healthy(charger_connected=True, main_power_on=False)) is State.CHARGING
    assert not rig.sm.outputs.main_power


def test_e6_power_that_stays_on_during_charging_is_a_fault(rig: Rig) -> None:
    rig.to(State.CHARGING)
    plugged_on = healthy(charger_connected=True, main_power_on=True)
    assert rig.run(0.5, plugged_on) is State.CHARGING  # 접촉기 낙하 시간
    assert rig.run(0.6, plugged_on) is State.FAULT


# ---- H4: 전원이 켜진 채 툴 교체 금지 ----

def test_h4_request_cuts_power_before_tool_change(rig: Rig) -> None:
    rig.to(State.IDLE)
    assert rig.step(event=Event.REQUEST_TOOL_CHANGE) is State.TOOL_CHANGE_PREP
    assert not rig.sm.outputs.main_power and not rig.sm.outputs.tool_power


@pytest.mark.parametrize("feedback", [{"main_power_on": True}, {"main_power_on": False, "tool_power_on": True}])
def test_h4_no_tool_change_while_any_power_is_on(rig: Rig, feedback: dict) -> None:
    rig.to(State.TOOL_CHANGE_PREP)
    assert rig.step(healthy(**feedback)) is State.TOOL_CHANGE_PREP
    assert rig.run(1.1, healthy(**feedback)) is State.FAULT


def test_h4_power_returning_during_tool_change_is_a_fault(rig: Rig) -> None:
    rig.to(State.TOOL_CHANGE)
    assert rig.step(healthy(main_power_on=True)) is State.FAULT


def test_h4_tool_change_only_from_stowed_and_stopped(rig: Rig) -> None:
    rig.to(State.IDLE)
    assert rig.step(healthy(arm_stowed=False), Event.REQUEST_TOOL_CHANGE) is State.IDLE
    assert rig.step(healthy(wheels_stopped=False), Event.REQUEST_TOOL_CHANGE) is State.IDLE
    assert rig.step(healthy(arm_stopped=False), Event.REQUEST_TOOL_CHANGE) is State.IDLE


def test_h4_done_needs_latched_tool_and_restarts_through_boot(rig: Rig) -> None:
    rig.to(State.TOOL_CHANGE)
    off = healthy(main_power_on=False)
    assert rig.step(dataclasses.replace(off, tool_latched=False), Event.TOOL_CHANGE_DONE) is State.TOOL_CHANGE
    assert rig.step(off, Event.TOOL_CHANGE_DONE) is State.BOOT


def test_arm_work_needs_latched_tool(rig: Rig) -> None:
    rig.to(State.IDLE)
    assert rig.step(healthy(tool_latched=False), Event.REQUEST_ARM) is State.IDLE


def test_tool_power_while_driving_stops(rig: Rig) -> None:
    rig.to(State.DRIVE)
    assert rig.step(healthy(tool_power_on=True)) is State.SAFE_STOP


# ---- G10 입력 ----

@pytest.mark.parametrize("state", [State.DRIVE, State.ARM_WORK, State.ARM_STOW])
def test_tilt_limit_stops_motion(state: State) -> None:
    rig = Rig()
    rig.to(state)
    assert rig.step(healthy(tilt_ok=False, arm_stowed=state is not State.ARM_STOW)) is State.SAFE_STOP


def test_tilt_limit_blocks_start(rig: Rig) -> None:
    rig.to(State.IDLE)
    assert rig.step(healthy(tilt_ok=False), Event.REQUEST_ARM) is State.IDLE


# ---- 임의 입력에서도 불변 조건 유지 ----

def _random_inputs(rng: random.Random) -> Inputs:
    fields = {f.name: rng.random() < 0.8 for f in dataclasses.fields(Inputs)}
    for rare in ("estop_pressed", "fault_active", "charger_connected"):
        fields[rare] = rng.random() < 0.05
    return Inputs(**fields)


@pytest.mark.parametrize("seed", range(20))
def test_invariants_under_random_inputs(seed: int) -> None:
    rng = random.Random(seed)
    sm = StateMachine()
    now = 0.0
    previous = sm.state
    visited = set()
    events = [None, None, *Event]
    for _ in range(5000):
        now += DT * rng.choice([1, 1, 1, 1, 2, 10])
        i = _random_inputs(rng)
        event = rng.choice(events)
        out = sm.step(now, i, event)
        state = sm.state
        visited.add(state)
        if state is not previous:
            assert (previous, state) in ALLOWED_TRANSITIONS
        assert out is STATE_SPECS[state].outputs
        # 이 주기 입력이 금지 조건이면 동작 상태에 머물 수 없다.
        if i.estop_pressed:
            assert state is State.ESTOP
        if i.fault_active:
            assert state in (State.ESTOP, State.FAULT)
        if state is State.DRIVE:
            assert i.arm_stowed and not i.charger_connected and i.tilt_ok and not i.tool_power_on
            assert sm.comms_ok(now)
        if state in (State.ARM_WORK, State.ARM_STOW):
            assert i.wheels_stopped and not i.charger_connected and i.tilt_ok
            assert sm.comms_ok(now)
        # 래치 상태는 RESET 으로만 나간다. 안전 상태로 옮겨 가는 것은 허용한다.
        if previous is State.ESTOP and state is not State.ESTOP:
            assert event is Event.RESET
        if previous is State.FAULT and state not in (State.FAULT, State.ESTOP):
            assert event is Event.RESET
        previous = state
    assert {State.ESTOP, State.FAULT} <= visited


# ---- ROS 의존 없음, 문서 일치 ----

def test_module_uses_standard_library_only() -> None:
    tree = ast.parse(Path(sm_module.__file__).read_text(encoding="utf-8"))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            names.add((node.module or "").split(".")[0])
    assert names <= {"__future__", "dataclasses", "enum"}


def test_document_diagram_matches_transition_table() -> None:
    text = DOC.read_text(encoding="utf-8")
    assert mermaid_state_diagram() in text


def test_document_lists_every_state_and_condition() -> None:
    text = DOC.read_text(encoding="utf-8")
    for state, spec in STATE_SPECS.items():
        row = re.search(rf"^\| `{state.value}` \|.*$", text, re.MULTILINE)
        assert row, state
        for cell in (spec.entry, spec.exit, f"`{spec.safe_state.value}`"):
            assert cell in row.group(0), (state, cell)
