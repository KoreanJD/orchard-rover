"""전체 로봇 부품 연결(지지 경로)과 관절 가동 범위 간섭 검증."""

from __future__ import annotations

import pytest

cq = pytest.importorskip("cadquery")

from orchard_rover.motion_check import (LIMITS, _bb_overlap, collisions, load_parts,  # noqa: E402
                                        mating_pairs, posed)

FIT_TOL = 0.06   # 반경 끼워맞춤 여유 ≤ 0.05 (휠 보어 Ø16.1 / 축 Ø16 등) 는 접촉으로 본다


@pytest.fixture(scope="module")
def parts():
    return load_parts()


@pytest.fixture(scope="module")
def mates(parts):
    return mating_pairs(posed(parts, {}))


def test_every_part_supported_from_frame(parts) -> None:
    """홈 자세에서 모든 부품이 접촉(끼워맞춤 포함)으로 프레임까지 이어진다 — 떠 있는 부품 없음."""
    home = posed(parts, {})
    names = list(home)
    bbs = {n: home[n][1].BoundingBox() for n in names}
    adj = {n: set() for n in names}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if _bb_overlap(bbs[a], bbs[b], FIT_TOL) and home[a][1].distance(home[b][1]) <= FIT_TOL:
                adj[a].add(b)
                adj[b].add(a)
    seen, stack = {"rover:frame_rail_low_L"}, ["rover:frame_rail_low_L"]
    while stack:
        for m in adj[stack.pop()] - seen:
            seen.add(m)
            stack.append(m)
    assert sorted(set(names) - seen) == []


@pytest.mark.parametrize("joint", sorted(LIMITS))
def test_single_joint_limits_clear(parts, mates, joint) -> None:
    """각 관절 한계·중간 자세 (나머지 0) 에서 링크 간 간섭 없음."""
    lo, hi = LIMITS[joint]
    for a in (lo, (lo + hi) / 2, hi):
        assert collisions(posed(parts, {joint: a}), mates) == [], f"{joint}={a}"


ENVELOPES = {"J1:j1_motor_driver", "J2_motor_driver", "J3_motor_driver", "j4_motor_brake", "j4_motor_driver",
             "j5_motor_brake", "j5_motor_driver", "j6_motor_brake", "j6_motor_driver"}


def test_purchased_envelopes_in_model_and_clear_at_home(parts) -> None:
    """D11: 브레이크·드라이버 외형이 부품 목록에 있고, 홈 자세에서 다른 부품과 겹치지 않는다 (같은 그룹 포함)."""
    from orchard_rover.motion_check import COLLIDE_VOL

    home = posed(parts, {})
    assert ENVELOPES <= set(home)
    for n in ENVELOPES:
        s = home[n][1]
        bb = s.BoundingBox()
        for m, (_, t) in home.items():
            if m != n and _bb_overlap(bb, t.BoundingBox()):
                assert s.intersect(t).Volume() <= COLLIDE_VOL, (n, m)


def test_j1_output_rotates_with_turret(parts) -> None:
    """J1 출력 플랜지·출력축은 터릿과 같은 그룹 (0) 이라 URDF j1_link 에 묶인다."""
    groups = {n: g for n, g, _ in parts}
    for n in ("J1:j1_output_flange", "J1:j1_output_flange_collar", "J1:j1_output_flange_pins", "J1:j1_output_shaft"):
        assert groups[n] == groups["J1:turret"] == 0, n
    assert groups["J1:j1_ring"] == groups["J1:j1_motor"] == "fixed"


def test_keep_out_rule() -> None:
    from orchard_rover.motion_check import keep_out

    def arm_only(q):
        return keep_out(q, tool=False)

    assert arm_only({"J1": -135.0, "J2": -20.0, "J3": -120.0})      # 로커판 ↔ J3 모터 (2026-11-06 지적)
    assert arm_only({"J2": 0.0, "J3": -120.0})                       # 전완 아래 접음 (앞)
    assert arm_only({"J1": 180.0, "J2": -20.0})                      # 뒤에서 상완 내림
    assert not keep_out({})
    assert not keep_out({"J1": 90.0, "J2": -20.0, "J3": 0.0})        # 옆 낮은 가지 작업 허용 (툴 포함)
    from orchard_rover.transport_check import CANDIDATES

    for name, q in CANDIDATES.items():
        assert not keep_out(q), name                                 # 운반 자세 T1~T5 는 허용 쪽 (툴 포함)
    for j1 in (-90.0, 90.0):                                         # 옆 작업 자세 (KR 은 |J1| > 90 만)
        q = {"J1": j1, "J2": 0.0, "J3": -60.0, "J5": -110.0}
        assert not arm_only(q)
        assert keep_out(q) == ["KF"]                                 # 툴 (337) 이 뒤로 꺾여 차체 안으로 (2026-11-08)
    # 2026-11-07: J5 축은 −54 인데 ISO 플랜지가 차동 홀더에 닿던 자세 → 손목 끝 순기구학으로 KR 안
    assert keep_out({"J1": 180.0, "J2": 45.0, "J3": -120.0}) == ["KR"]
    assert not keep_out({"J1": 180.0, "J2": 0.0, "J3": 0.0})         # 뒤 수평 전개, 플랜지 수평은 허용
    assert keep_out({"J1": 180.0, "J2": 0.0, "J3": 0.0, "J5": -110.0})   # 같은 자세에서 플랜지를 아래로


# output/tool/motion_check_tool.txt (2026-11-07) C 절에서 팔만의 구역 밖인데 툴이 부딪힌 12 자세
TOOL_BOUNDARY_HITS = (
    {"J1": -90.0, "J2": -20.0, "J3": -65.0}, {"J1": -90.0, "J2": 0.0, "J3": -85.0},
    {"J1": 90.0, "J2": -20.0, "J3": -65.0}, {"J1": 90.0, "J2": 0.0, "J3": -85.0},
    {"J1": -135.0, "J2": 60.0, "J3": -120.0}, {"J1": 135.0, "J2": 60.0, "J3": -120.0},
    {"J1": 180.0, "J2": 45.0, "J3": -95.0, "J4": 0.0, "J5": -60.0},
    {"J1": 180.0, "J2": 45.0, "J3": -95.0, "J4": 180.0, "J5": 60.0},
    {"J2": 0.0, "J3": -85.0, "J4": 0.0, "J5": -110.0}, {"J2": 35.0, "J3": -120.0, "J4": 0.0, "J5": -110.0},
    {"J2": 0.0, "J3": -85.0, "J4": 180.0, "J5": 110.0}, {"J2": 35.0, "J3": -120.0, "J4": 180.0, "J5": 110.0},
)


def test_tool_keep_out_covers_tool_boundary_hits() -> None:
    """2026-11-08: 툴 끝까지 넣은 KF·KR 이 툴 충돌 12 자세를 모두 덮는다. 팔만 조건으로는 하나도 안 걸린다."""
    from orchard_rover.motion_check import keep_out

    for q in TOOL_BOUNDARY_HITS:
        assert not keep_out(q, tool=False), q
        assert keep_out(q) == (["KF"] if abs(q.get("J1", 0.0)) <= 90.0 else ["KR"]), q


def test_tool_axis_points_match_cad() -> None:
    """금지 구역의 툴 순기구학 = arm_pose_render.place (툴 단계 5) 로 옮긴 날 끝 점 (구동체 좌표, 0.01 mm)."""
    from orchard_rover.arm_pose_render import place
    from orchard_rover.motion_check import TOOL_LEN, tool_axis_points
    from orchard_rover.tool_module import STAGE, ToolParams
    from orchard_rover.transport_check import J2_ORIGIN

    p = ToolParams()
    assert TOOL_LEN == pytest.approx(p.x_tip - p.x_flange)
    for q in ({"J2": 45.0, "J3": -120.0}, {"J1": 135.0, "J2": 30.0, "J3": -65.0, "J4": 90.0, "J5": 60.0},
              {"J1": -60.0, "J2": 10.0, "J4": 40.0, "J5": -70.0, "J6": 33.0}):
        v = place(cq.Vertex.makeVertex(p.x_tip, 0, 0), STAGE, q).translate(cq.Vector(*J2_ORIGIN))
        assert tool_axis_points(q)[-1] == pytest.approx([v.X, v.Y, v.Z], abs=0.01), q


def test_tool_zone_boxes_cover_cad() -> None:
    """툴 구역 상자가 CAD 외곽을 덮는다: 차체 (J1 탑 제외 정적부) 와 J1 탑 (단계 0), 툴 반경 ≥ CAD 단면 반경."""
    import math

    from orchard_rover.motion_check import CHASSIS_BOX, TOOL_R, TOWER_BOX, J1_AXIS_XY, load_parts
    from orchard_rover.tool_module import build_tool

    r = max(math.hypot(v.Y, v.Z) for o, _ in build_tool().values() for v in o.vertices().vals())
    assert r <= TOOL_R
    x0, x1, yh, zt = CHASSIS_BOX
    tx0, tx1, ty0, ty1, tz = TOWER_BOX
    for n, g, s in load_parts():
        bb = s.BoundingBox()
        if g == "fixed" and not n.startswith("J1:"):
            assert bb.xmin >= x0 - 1 and bb.xmax <= x1 + 1 and max(abs(bb.ymin), abs(bb.ymax)) <= yh + 1, n
            assert bb.zmax <= zt + 1, n
        elif g == 0 or (n.startswith("J1:") and bb.zmax > zt):
            # 단계 0 (J1 회전부·J2 고정부) 은 팔 좌표, J1 부품은 구동체 좌표 → J1 축 기준으로 맞춤
            ox, oz = (J1_AXIS_XY[0], 0.0) if n.startswith("J1:") else (0.0, 958.0)
            assert bb.xmin - ox >= tx0 - 1 and bb.xmax - ox <= tx1 + 1, n
            assert bb.ymin >= ty0 - 1 and bb.ymax <= ty1 + 1, n
            assert bb.zmax + oz <= tz + 1, n


def test_wrist_tip_matches_cad_flange() -> None:
    """keep_out 의 손목 끝 순기구학 = arm_pose_render.place 로 옮긴 ISO 플랜지 최저점 (몇 자세, ±1 mm)."""
    from orchard_rover.arm_assembly import build_arm
    from orchard_rover.arm_pose_render import place, stage_of
    from orchard_rover.motion_check import wrist_tip_z

    ch = next(c for c in build_arm(j2_adapter=False).children if c.name == "iso_flange")
    shp = ch.obj.val() if hasattr(ch.obj, "val") else ch.obj
    shp = shp.moved(ch.loc) if ch.loc is not None else shp
    for q in ({"J2": 45.0, "J3": -120.0}, {"J2": 0.0, "J5": -110.0}, {"J2": 30.0, "J3": -65.0, "J4": 90.0, "J5": 60.0},
              {"J2": 60.0, "J3": -120.0, "J4": 180.0, "J5": 60.0}):
        z = place(shp, stage_of("iso_flange"), q).BoundingBox().zmin
        assert wrist_tip_z(q) == pytest.approx(z, abs=1.0), q


def test_keep_out_covers_collisions_and_boundary_is_clear(parts, mates) -> None:
    """금지 구역 표본: 안쪽 충돌 자세는 구역 안, 경계 바로 바깥 표본은 충돌 없음 (전체는 motion_check.main C 절)."""
    from orchard_rover.motion_check import keep_out

    inside = [{"J1": -135.0, "J2": -20.0, "J3": -120.0}, {"J2": -20.0, "J3": -105.0},
              {"J2": 0.0, "J3": -120.0, "J4": -90.0}, {"J1": 180.0, "J2": 30.0, "J3": -120.0},
              {"J1": 180.0, "J2": 45.0, "J3": -120.0}]
    for q in inside:
        assert keep_out(q, tool=False) and collisions(posed(parts, q), mates), q
    outside = [{"J1": 90.0, "J2": -20.0, "J3": -65.0}, {"J1": 45.0, "J2": 0.0, "J3": -85.0},
               {"J1": 180.0, "J2": 45.0, "J3": -95.0}, {"J1": 180.0, "J2": 60.0, "J3": -120.0, "J5": 60.0},
               {"J2": 35.0, "J3": -120.0, "J4": -90.0, "J5": 110.0}]
    for q in outside:
        assert not keep_out(q, tool=False) and collisions(posed(parts, q), mates) == [], q


def test_cable_driver_ports_on_cad_driver_faces(parts) -> None:
    """cable_routing.DRIVER_PORTS (분기 길이 기준점) 가 홈 자세 CAD 드라이버 외형의 면 위에 있다 (±1 mm).
    J3 모터·J4 하우징·J5 적층이 바뀌면 (2026-11-07) 이 시험이 분기 길이 재계산을 요구한다."""
    from orchard_rover.cable_routing import DRIVER_PART, DRIVER_PORTS

    home = {n: s for n, _, s in parts}
    for joint, (_, p) in DRIVER_PORTS.items():
        bb = home[DRIVER_PART[joint]].BoundingBox()
        lo, hi = (bb.xmin, bb.ymin, bb.zmin), (bb.xmax, bb.ymax, bb.zmax)
        assert all(a - 1.0 <= v <= b + 1.0 for v, a, b in zip(p, lo, hi)), joint
        assert any(min(abs(v - a), abs(v - b)) <= 1.0 for v, a, b in zip(p, lo, hi)), joint
