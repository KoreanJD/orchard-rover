"""밑동 제초 도달 (orchard_rover.weed_reach, 2026-11-11)."""

from orchard_rover import arm_workspace as aw
from orchard_rover import weed_reach as wr

COARSE = dict(n=(56, 61, 23), az_step_deg=4.0)


def test_short_tool_matches_arm_spec_and_misses_trunk():
    s = wr.summary(aw.TOOL_LEN, **COARSE)
    # robot-arm-spec.md 작업 영역 표: 0.1 m 높이에서 차체 중심 앞 약 0.9 m (J1 축 +0.6)
    assert 700 < s["r_fwd"] < 800
    assert s["az_max_deg"] < 60          # 옆과 뒤는 차체에 막힘
    assert s["trunk_gap"] > 250          # 가위 길이로는 밑동에 못 닿음


def test_500mm_tool_reaches_trunk_and_alley_edge():
    s = wr.summary(500, **COARSE)
    assert s["trunk_gap"] < -100         # 밑동 중심을 100 mm 넘어 닿음
    assert s["uncut_to_canopy"] <= 50    # 통로 가운데 주행으로 수관 끝까지 깎음


def test_head_mass_limit_keeps_design_basis():
    assert wr.max_head_kg(500) > 0.7
    r = wr.tool_moment_ratio(500, 0.5)
    assert max(r["J5"], r["J3"], r["J2"]) < 1.0
    assert r["tool_kg"] < 3.0            # S3
    assert wr.tool_moment_ratio(500, 0.9)["J5"] > 1.0
