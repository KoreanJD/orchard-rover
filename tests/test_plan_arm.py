"""G5: 대표 작업 궤적 계획 100 % 성공, 금지 구역 KF·KR 진입 0 (plan_arm.py)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from orchard_rover import plan_arm as pa
from orchard_rover import plan_urdf_cad as puc
from orchard_rover.motion_check import keep_out


def _rot(axis, deg):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    t = math.radians(deg)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


def urdf_tip(q_deg, tool_mm=150.0):
    """URDF 파일의 순기구학으로 구한 툴 끝 (tool0 + X·tool_mm), 구동체 mm."""
    joints = puc.urdf_joints()
    chain = []
    link = "tool0"
    by_child = {j["child"]: (n, j) for n, j in joints.items()}
    while link in by_child:
        n, j = by_child[link]
        chain.append((n, j))
        link = j["parent"]
    r, p = np.eye(3), np.zeros(3)
    for n, j in reversed(chain):
        p = p + r @ j["xyz_mm"]
        if j["type"] == "revolute":
            r = r @ _rot(j["axis"], q_deg[int(n[1]) - 1])
    return p + r @ np.array([tool_mm, 0.0, 0.0])


@pytest.mark.parametrize("q", [
    [0, 0, 0, 0, 0, 0],
    [35, 50, -90, 60, -70, 120],
    [-150, -20, 110, -170, 100, -45],
    [180, 60, -120, 0, 60, 0],
])
def test_planner_fk_matches_urdf(q) -> None:
    assert np.allclose(pa.fk_points(q)["tip"], urdf_tip(q), atol=1e-6)


@pytest.mark.parametrize("t", pa.TARGETS, ids=lambda t: t.name)
def test_ik_reaches_target(t: pa.Target) -> None:
    q = t.q()
    assert q is not None
    assert np.allclose(pa.fk_points(q)["tip"], t.xyz_mm, atol=1e-6)
    assert pa.valid(q), pa.violations(q)


def test_named_poses_valid() -> None:
    for name, q in pa.NAMED_POSES.items():
        assert pa.valid(q), (name, pa.violations(q))


def test_constraints_reject_forbidden_and_body() -> None:
    kf = pa.as_vec({"J2": 0, "J3": -100})                       # 전완 앙각 −100° (KF)
    kr = pa.as_vec({"J1": 180, "J2": -10, "J3": 0})             # 뒤로 낮게 (KR)
    edge = pa.as_vec({"J2": 0, "J3": -89})                      # KF 경계 1° 바깥 → 여유 2° 에서 거부
    side_low = pa.as_vec({"J1": 90, "J2": -20, "J3": 20})       # 팔꿈치가 차체 위 상자 안
    assert "KF" in pa.violations(kf) and "KR" in pa.violations(kr)
    assert not keep_out(pa.as_dict(edge)) and "margin" in pa.violations(edge)
    assert any(v.startswith("body:") for v in pa.violations(side_low))
    assert pa.violations(pa.as_vec({"J2": -20, "J3": -60}), margin=0.0) == []


def test_single_task_trajectory() -> None:
    tr = pa.target_trajectory(pa.TARGETS[0], seed=0)
    assert tr.ok
    dense = pa.densify(tr.joint_path())
    assert not any(keep_out(pa.as_dict(q)) for q in dense)
    for s in tr.segments:
        pa.time_segment(s)
    st = pa.evaluate([tr])
    assert st.peak_tip_m_s <= 0.5 + 1e-6


def test_rrt_finds_path_when_direct_blocked() -> None:
    a, b = pa.blocked_pairs(1)[0]
    assert not pa.edge_ok(a, b)
    seg = pa.plan_joint("t", a, b, seed=3)
    assert seg.ok and seg.method == "rrt"
    assert all(pa.valid(q) for q in pa.densify(seg.path, 1.0))


@pytest.mark.slow
def test_all_representative_trajectories_planned_without_forbidden_poses() -> None:
    """G5 판정: 대표 궤적 100 % 계획, 0.25° 간격 재검사에서 금지 구역 진입 0, S4 이내."""
    trs = pa.all_trajectories()
    st = pa.evaluate(trs)
    assert st.trajectories == len(pa.TARGETS) * 2 - 1 + len(pa.FOLD_PAIRS)
    assert st.planned == st.trajectories, st.failures
    assert st.forbidden_entries == 0 and st.constraint_entries == 0
    assert st.min_kf_deg > 0 and st.min_kr_mm > 0
    assert st.peak_tip_m_s <= 0.5 + 1e-6


@pytest.mark.slow
def test_planner_on_blocked_random_pairs() -> None:
    trs = pa.stress_trajectories()
    st = pa.evaluate(trs)
    assert st.planned == st.trajectories == 12
    assert st.rrt_segments == 12 and st.forbidden_entries == 0 and st.constraint_entries == 0


@pytest.mark.slow
def test_planned_waypoints_collision_free_in_cad() -> None:
    """계획 경로 위 자세를 CAD 부품 간섭 검사 (motion_check, 툴 없음) 로 다시 본다. 충돌 0 이어야 함.

    금지 구역은 격자 자세에서 정한 것이라, 그 사이 자세 (J4·J5 조합 포함) 를 실제 형상으로 확인한다.
    """
    from orchard_rover import motion_check as mc

    trs = pa.all_trajectories()
    poses = []
    for tr in trs:
        for s in tr.segments:
            if s.kind == "cartesian":                 # 100 mm 직선: 양 끝과 가운데
                poses += [s.path[0], s.path[len(s.path) // 2], s.path[-1]]
            else:                                     # 관절 공간: 20° 간격 + 경유점
                poses += pa.densify(s.path, 20.0)
    uniq = {tuple(np.round(q, 1)) for q in poses}
    parts = mc.load_parts()
    mates = mc.mating_pairs(mc.posed(parts, {}))
    hits = [(q, mc.collisions(mc.posed(parts, pa.as_dict(q)), mates)) for q in sorted(uniq)]
    bad = [(q, h[:2]) for q, h in hits if h]
    assert not bad, bad[:5]
