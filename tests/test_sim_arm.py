"""G6: 팔 기본 시나리오가 하드웨어 없이 돌고 통과한다 (sim_arm.py). 상태 머신·S4·금지 구역을 함께 본다."""

from __future__ import annotations

import numpy as np
import pytest

from orchard_rover import plan_arm as pa
from orchard_rover import sim_arm as sa


@pytest.mark.parametrize("scenario", [
    pytest.param(sa.scenario_work_cycle, marks=pytest.mark.slow, id="work_cycle"),   # 약 8 s
    pytest.param(sa.scenario_comms_loss, id="comms_loss"),
    pytest.param(sa.scenario_driver_fault, id="driver_fault"),
])
def test_arm_scenario_passes(scenario) -> None:
    r = scenario()
    assert r.ok, {k: v for k, v in r.checks.items() if not v}
    assert r.stats["keep_out_hits"] == 0


def test_follow_short_path_limits_and_arrives() -> None:
    """짧은 경로: 100 Hz 적분으로 정확히 도착, 감시점 속도 ≤ 0.5 m/s, 관절 속도 ≤ 최고."""
    sim = sa.ArmSim()
    sim.wait(0.1)
    from orchard_rover.state_machine import Event

    assert sim.request(Event.REQUEST_ARM)
    goal = pa.NAMED_POSES["T5_side"]
    assert sim.follow([sim.q.copy(), goal])
    assert np.allclose(sim.q, goal, atol=1e-9)
    assert max(sim.log.peak_m_s) <= 0.5 + 1e-9
    assert max(sim.log.joint_ratio) <= 1.0 + 1e-9


def test_arm_does_not_move_without_permission() -> None:
    sim = sa.ArmSim()
    sim.wait(0.1)                     # IDLE: 팔 허가 없음
    q0 = sim.q.copy()
    done = sim.follow([q0, pa.NAMED_POSES["home"]], max_time=1.0)
    assert not done and np.allclose(sim.q, q0)
