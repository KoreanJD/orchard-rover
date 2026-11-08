"""C8 준정적 주행 시뮬레이션 (orchard_rover/drive_sim.py).

평지 하중은 손계산 (wheel_loads) 과 같아야 하고, 15° 경사는 μ 0.6 안에서 넘어야 한다.
100 mm 턱 한쪽 (S7): 이전 모델 (팔 CG 를 J1 축에 둠) 은 요 평형을 넣으면 첫 진입에서 미달 (연구 질량 μ 0.60 초과).
실제 운반 자세 T3 (뒤로 접기) CG 와 최적 구동 배분이면 134.5·140 kg 모두 통과 (docs/drive-sim.md 4절).
시나리오 시험은 수십 초라 slow 마커를 직접 붙였다.
"""

import math

import numpy as np
import pytest

from orchard_rover import drive_sim as ds
from orchard_rover import traction_check as tc


@pytest.fixture(scope="module")
def rv():
    return ds.Rover.transport()


def test_flat_matches_hand_wheel_loads(rv):
    ter = {"left": ds.flat(), "right": ds.flat()}
    q = rv.pose(0.0, ter)
    s = ds._summarize(rv, 0.0, q, rv.statics(0.0, q, ter, crr=0.0))
    # 앞뒤 분배는 손계산과 같다 (좌우 합은 cg_y 와 무관). 좌우 몫은 손계산이 피벗 간격 (보수), 시뮬레이션은 휠 접지
    # 간격으로 굴림 평형을 푼다 (T3 cg_y ≠ 0 이라 다름, 2026-11-08)
    hand = rv.p.wheel_loads(rv.mass, rv.cg[0], rv.cg[1])
    for w in ds.WHEELS:
        assert s.loads[f"left_{w}"] + s.loads[f"right_{w}"] == pytest.approx(
            hand["left"][w] + hand["right"][w], rel=1e-4)
    wt = rv.mass * 9.81
    left = sum(s.loads[f"left_{w}"] for w in ds.WHEELS)
    assert left == pytest.approx(wt / 2 + wt * rv.cg[1] / (2 * rv.y_w), rel=1e-4)
    assert s.mu_req < 1e-6


def test_max_slope_matches_hand(rv):
    assert ds.max_slope_deg(rv) == pytest.approx(tc.climb_angle_deg(rv.p), abs=0.05)


def test_uniform_slope_mu_matches_hand(rv):
    """6WD 균일 경사: 필요 μ = tan θ + c (traction_check 과 같은 식)."""
    ter = {"left": ds.ramp(-5000.0, 15.0), "right": ds.ramp(-5000.0, 15.0)}
    q = rv.pose(0.0, ter)
    st = rv.statics(0.0, q, ter)
    assert st["mu_req"] == pytest.approx(math.tan(math.radians(15.0)) + ds.CRR, abs=1e-4)
    assert math.degrees(q[1]) == pytest.approx(15.0, abs=0.05)


@pytest.mark.slow  # 수십 초 (자세 풀이 반복)
def test_slope15_scenario_passes(rv):
    xs = np.arange(-800.0, 2200.0 + 1e-9, 25.0)
    for deg in (15.0, -15.0):
        smp = ds.run(rv, {"left": ds.ramp(0.0, deg), "right": ds.ramp(0.0, deg)}, xs)
        assert ds.worst(smp).mu_req <= tc.MU_CLIMB


@pytest.fixture(scope="module")
def step_one(rv):
    xs = np.arange(-700.0, 1300.0 + 1e-9, 20.0)
    return ds.run(rv, {"left": ds.step(0.0, 100.0), "right": ds.flat()}, xs)


@pytest.fixture(scope="module")
def legacy_step_one():
    """연구 당시 질량 (구동체 85.52, 팔 34.69, 구동체 CG 0) 으로 고정. 지금 CAD 구동체 CG (X −20.5) 면 J1 축 모델도
    μ 0.58 로 통과하므로, 이 시험은 T3 를 묶은 근거 (이전 모델 미달) 만 기록한다 (2026-11-08)."""
    import dataclasses
    from orchard_rover.fea_cases import real_params
    p = dataclasses.replace(real_params(), robot_mass_kg=85.52, arm_mass_kg=34.69, arm_cg_reach=223.3,
                            body_cg_x=0.0, body_cg_y=0.0)
    xs = np.arange(-700.0, 1300.0 + 1e-9, 20.0)
    return ds.run(ds.Rover.transport(p), {"left": ds.step(0.0, 100.0), "right": ds.flat()}, xs)


@pytest.mark.slow
@pytest.mark.xfail(strict=True, reason="이전 모델 (팔 CG J1 축, 연구 질량): 첫 진입 요 평형 포함 μ 0.60 초과 → T3 자세 필요")
def test_step100_one_side_legacy_cg_fails(legacy_step_one):
    """팔·툴 CG 를 J1 축에 둔 load_cases 운반 CG 로는 S7 한쪽 미달 (운반 자세를 T3 로 묶어야 하는 근거)."""
    assert ds.worst(legacy_step_one).mu_req <= tc.MU_CLIMB


def test_arm_pose_cg_flange_matches_transport_check():
    """URDF 순기구학: 툴만 (팔 질량 ≈ 0) 이면 CG = 플랜지. T3 플랜지 X −289 (robot-arm-spec 외형), T1 은 앞 +830."""
    _, c3 = ds.arm_pose_cg(ds.ARM_POSE_T3, 1e-9, 3.0)
    _, c1 = ds.arm_pose_cg(ds.ARM_POSE_T1, 1e-9, 3.0)
    assert c3[0] == pytest.approx(-289.0, abs=3.0) and c3[1] == pytest.approx(0.0, abs=0.5)
    assert c1[0] == pytest.approx(830.0, abs=3.0)
    m, ca = ds.arm_pose_cg(ds.ARM_POSE_T3, 31.65, 3.0)
    assert m == pytest.approx(34.65)
    assert ca[0] < 150.0                     # load_cases 의 J1 축 가정 (300) 보다 뒤


def test_package_mass_and_cg():
    for key, (b, a, t) in ds.PACKAGES.items():
        rv = ds.default_rover(key)
        assert rv.mass == pytest.approx(b + a + t)
        assert 15.0 < rv.cg[0] < 35.0        # T3, 구동체 CG X 0 가정
    assert ds.default_rover("134.5").mass == pytest.approx(134.45)


@pytest.mark.slow  # 수십 초
@pytest.mark.parametrize("pkg", list(ds.PACKAGES))
def test_s7_one_side_passes_t3(pkg):
    """S7: 100 mm 턱 한쪽 (CG 쪽), 요 평형·구름 저항 포함, 운반 자세 T3 → 134.5·140 kg 모두 μ 0.6 안."""
    assert ds.step_one_worst(ds.default_rover(pkg)).mu_req <= tc.MU_CLIMB


@pytest.mark.slow  # 수십 초
def test_s7_t1_fold_forward_fails():
    """T1 (앞으로 접기) 은 CG X 약 112 → 첫 진입 μ 0.7 → 주행 운반 자세에서 빼야 한다 (SF-08 은 T3 만 허용)."""
    rv = ds.default_rover("134.5", arm_pose=ds.ARM_POSE_T1)
    assert ds.step_one_worst(rv).mu_req > tc.MU_CLIMB


@pytest.fixture(scope="module")
def t3_event():
    rv = ds.default_rover("134.5")
    side = ds.step_side(rv)
    other = "left" if side == "right" else "right"
    ter = {side: ds.step(0.0, 100.0), other: ds.flat()}
    smp = ds.run(rv, ter, np.arange(-700.0, -300.0, 20.0))
    return rv, ter, side, [s for s in smp if s.event == f"climb {side}_front"][0]


@pytest.mark.slow
def test_fixed_ratio_allocation_cannot_climb(t3_event):
    """첫 진입 순간: 최적 배분은 μ 0.6 안, 고정 비율 (같은 토크, 평지 하중 비례) 은 μ 3 까지도 못 넘는다 → 턱 모드 배분 필요."""
    rv, ter, side, ev = t3_event
    assert rv.statics(ev.x, ev.q, ter, climb=(side, "front"))["mu_req"] <= tc.MU_CLIMB
    for alloc in ds.fixed_allocations(rv).values():
        assert rv.statics(ev.x, ev.q, ter, climb=(side, "front"), alloc=alloc)["mu_req"] > tc.MU_CLIMB


@pytest.mark.slow
def test_event_starts_on_floor(t3_event):
    """첫 진입 자세는 휠이 아직 바닥 높이 (이전 버그: SLSQP 가 몇 mm 들린 자세를 돌려 μ 를 낮게 봄)."""
    rv, ter, side, ev = t3_event
    c = rv.geometry(ev.x, ev.q)[side]["F"]
    assert c[1] == pytest.approx(rv.r, abs=0.05)


@pytest.mark.slow
def test_both_side_event_is_simultaneous():
    """양쪽 턱: 두 앞바퀴가 같은 순간 모서리에만 닿는다 (한 휠만 모서리로 두면 반대 휠이 바닥을 짚어 μ 를 낮게 봄)."""
    rv = ds.default_rover("134.5")
    smp = ds.run(rv, {"left": ds.step(0.0, 100.0), "right": ds.step(0.0, 100.0)}, np.arange(-700.0, -300.0, 20.0))
    ev = [s for s in smp if s.event.startswith("climb")]
    assert any(s.event.startswith("climb") and "front+" in s.event for s in ev)


@pytest.mark.slow  # 수십 초 (자세 풀이 반복)
def test_step100_one_side_hand_assumption_passes(rv, step_one):
    """손계산 가정 (요 평형 없음, 구름 저항 0) 이면 첫 진입도 μ 0.6 안 → 손계산 113 mm 와 같은 결론."""
    ev = [s for s in step_one if s.event == "climb left_front"][0]
    ter = {"left": ds.step(0.0, 100.0), "right": ds.flat()}
    st = rv.statics(ev.x, ev.q, ter, crr=0.0, climb=("left", "front"), yaw=False)
    assert st["mu_req"] <= tc.MU_CLIMB
    # 첫 진입 외 구간은 요 평형·구름 저항을 넣어도 통과
    assert max(s.mu_req for s in step_one if s.event != "climb left_front") <= tc.MU_CLIMB


@pytest.mark.slow  # 수십 초 (자세 풀이 반복)
def test_step100_diff_tracks(rv, step_one):
    """차동: 우측 로커 ≈ −좌측 (0.6° 이내), 로커 멈춤 안, 보기 멈춤에 닿지 않음 (뒷바퀴 안 뜸)."""
    smp = step_one
    assert any(s.event == "climb left_front" for s in smp)
    assert all(not s.lifted for s in smp)
    assert max(abs(s.angles["bogie_L"]) for s in smp) < rv.p.bogie_stop_up_deg
    for s in smp:
        assert abs(s.angles["rocker_L"] + s.angles["rocker_R"]) < 0.6
        assert abs(s.angles["rocker_L"]) <= rv.p.rocker_stop_deg + 1e-6
    # 손계산 (drive-unit-design.md): 턱 100 mm 하나에 로커 상대각 약 4°
    rocker = max(abs(s.angles["rocker_L"]) for s in smp)
    assert 2.5 < rocker < 6.0


@pytest.mark.slow  # 수십 초 (자세 풀이 반복)
def test_climb_event_is_hand_calc_moment(rv):
    """첫 진입 순간은 모서리 접촉만: 법선이 수직에서 acos((r − h)/r) 기울어짐 (traction_check.step_climb 의 φ)."""
    ter = {"left": ds.step(0.0, 100.0), "right": ds.flat()}
    smp = ds.run(rv, ter, np.arange(-700.0, -200.0, 20.0))
    ev = [s for s in smp if s.event == "climb left_front"]
    assert ev
    q = ev[0].q
    cs = rv.contacts(ev[0].x, q, ter, climb=("left", "front"))
    n = [c["n"] for c in cs if c["side"] == "left" and c["wheel"] == "front"][0]
    phi = math.degrees(math.atan2(-n[0], n[1]))
    assert phi == pytest.approx(math.degrees(math.acos(25.0 / 125.0)), abs=1.0)
