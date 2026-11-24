"""Rocker-Bogie 서스펜션 설계 검증 테스트.

실행: pytest test_rocker_bogie.py -v
"""

from __future__ import annotations

import math

import pytest

from orchard_rover.rocker_bogie_params import BEARINGS, WHEELS, SuspensionParams


@pytest.fixture(scope="module")
def params() -> SuspensionParams:
    """기본 설계 파라미터."""
    return SuspensionParams()


# ---------------------------------------------------------------------------
# 구조(토폴로지) 검증 — 이전 대화에서 틀렸던 항목들
# ---------------------------------------------------------------------------
def test_front_wheel_on_rocker_and_two_wheels_on_bogie(params: SuspensionParams) -> None:
    """MSL 방식: 전방 휠은 로커, 중간/후방 휠은 보기에 달린다."""
    pts = params.side_points()
    # 보기 피벗은 중간 휠과 후방 휠 사이에 있어야 한다
    assert pts["R"][0] < pts["B"][0] < pts["M"][0]
    # 전방 휠은 보기 피벗보다 전방, 로커 피벗보다 전방
    assert pts["F"][0] > pts["P"][0] > pts["B"][0]


def test_three_body_attachment_points(params: SuspensionParams) -> None:
    """차체 연결점 = 좌/우 로커 피벗 2개 + 차동 바 피벗 1개."""
    d = params.derived
    rocker_pivots = [(params.x_rocker_pivot, +d["y_rocker_c"]),
                     (params.x_rocker_pivot, -d["y_rocker_c"])]
    diff_pivot = (d["x_diff_pivot"], 0.0)
    assert len({*rocker_pivots, diff_pivot}) == 3
    assert diff_pivot[1] == 0.0                       # 차동 피벗은 중심선 상
    assert rocker_pivots[0][1] == -rocker_pivots[1][1]  # 좌우 대칭


def test_bogie_pivot_above_axles(params: SuspensionParams) -> None:
    """보기 피벗은 휠 축보다 높아야 (장애물 등반 시 모멘트 방향) 한다."""
    assert params.z_bogie_pivot > params.derived["z_axle"]
    assert params.z_rocker_pivot > params.z_bogie_pivot


# ---------------------------------------------------------------------------
# 정역학
# ---------------------------------------------------------------------------
def test_equal_static_wheel_loads(params: SuspensionParams) -> None:
    """등하중 피벗 위치에서 3개 휠 하중이 같아야 한다."""
    loads = params.static_wheel_loads()
    assert loads["front"] == pytest.approx(loads["mid"], rel=1e-9)
    assert loads["mid"] == pytest.approx(loads["rear"], rel=1e-9)
    assert loads["front"] + loads["mid"] + loads["rear"] == pytest.approx(loads["per_side"])


def test_total_load_equals_weight(params: SuspensionParams) -> None:
    """양측 하중 합 = 로봇 무게."""
    loads = params.static_wheel_loads()
    assert 2 * loads["per_side"] == pytest.approx(params.robot_mass_kg * 9.81)


@pytest.mark.parametrize("x_pivot_shift, expect_front_lighter", [(-60.0, True), (60.0, False)])
def test_pivot_shift_changes_front_load(x_pivot_shift: float, expect_front_lighter: bool) -> None:
    """로커 피벗을 뒤로 옮기면 전방 휠 하중이 줄어야 한다 (등반 유리)."""
    p = SuspensionParams()
    p.derived["x_rocker_pivot_equal_load"] += x_pivot_shift
    loads = p.static_wheel_loads()
    assert (loads["front"] < loads["mid"]) is expect_front_lighter


def test_safety_factors_above_minimum(params: SuspensionParams) -> None:
    """팔 장착 하중 케이스 전체·좌우의 최저 안전율 ≥ 2.5 (동하중 ×3).

    휠은 정격 하중에 동하중 ×3 을 건 보수적 값이라 ≥ 2.0 (정적 ≥ 6).
    """
    limits = {"wheel": 2.0, "pivot_tnut": 2.0, "diff_post_tnut": 2.0}   # T너트는 C6 여유 2.0 기준
    for name, sf in params.safety_factors().items():
        assert sf >= limits.get(name, 2.5), f"{name} 안전율 부족: {sf:.2f}"


def test_load_cases_conserve_weight(params: SuspensionParams) -> None:
    """각 케이스에서 네 바퀴(좌우 ×3) 하중 합 = 총 무게, 들림 없음."""
    for name, (m, x, y) in params.load_cases().items():
        wl = params.wheel_loads(m, x, y)
        total = sum(v[k] for v in wl.values() for k in ("front", "mid", "rear"))
        assert total == pytest.approx(m * 9.81), name
        assert min(v[k] for v in wl.values() for k in ("front", "mid", "rear")) > 0, name


def test_arm_reach_loads_front_wheel(params: SuspensionParams) -> None:
    """팔을 앞으로 뻗으면 차동 바를 통한 피치 모멘트로 전방 휠 하중이 커진다."""
    m, x, y = params.load_cases()["reach_front"]
    wl = params.wheel_loads(m, x, y)["left"]
    assert wl["front"] > wl["mid"] == pytest.approx(wl["rear"])
    # static_wheel_loads 는 구동체 CG X 0 가정 (원설계). 구동체 CG 를 0 으로 두면 vehicle_only 와 같다
    import dataclasses
    p0 = dataclasses.replace(params, body_cg_x=0.0, body_cg_y=0.0)
    assert p0.wheel_loads(*p0.load_cases()["vehicle_only"])["left"]["front"] == \
        pytest.approx(params.static_wheel_loads()["front"])


# ---------------------------------------------------------------------------
# 기구학: 차동 바
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("deg", [-15, -10, -5, 5, 10, 15])
def test_differential_gives_opposite_rotation(params: SuspensionParams, deg: float) -> None:
    """±15° 범위에서 우측 로커 ≈ -좌측 로커 (오차 < 0.6°), 차체 피치 ≈ 0.

    차동 바 750 → 770 (상방 암 470 / 바 반길이 426, 2026-11-06) 으로 비선형이 조금 커져 15° 에서 0.52°.
    """
    th_l = math.radians(deg)
    _, th_r = params.differential_response(th_l)
    assert math.degrees(th_r) == pytest.approx(-deg, abs=0.6)
    assert abs(math.degrees(params.body_pitch(th_l, th_r))) < 0.3


def test_differential_link_length_satisfied(params: SuspensionParams) -> None:
    """해에서 양쪽 링크 길이 구속이 만족되어야 한다."""
    th_l = math.radians(12)
    phi, th_r = params.differential_response(th_l)
    assert abs(params._link_residual(th_l, phi, +1.0)) < 1e-6
    assert abs(params._link_residual(th_r, phi, -1.0)) < 1e-6


def test_differential_at_rest_is_zero(params: SuspensionParams) -> None:
    """정지 자세에서 바 회전 0, 우측 0."""
    phi, th_r = params.differential_response(0.0)
    assert abs(phi) < 1e-9 and abs(th_r) < 1e-9


# ---------------------------------------------------------------------------
# 간섭 / 적층
# ---------------------------------------------------------------------------
def test_lateral_stackup_has_no_overlap(params: SuspensionParams) -> None:
    """Y 방향 적층: 브라켓 → 로커 → 보기 → 휠 순으로 겹침 없이 바깥으로."""
    d = params.derived
    t = params.plate_t
    assert params.frame_half_w + params.pivot_web_t < d["y_rocker_in"]
    assert d["y_rocker_in"] + t < d["y_bogie_in"]
    assert d["y_bogie_in"] + t < d["y_wheel_in"]
    assert d["y_wheel_in"] + WHEELS[params.wheel_d]["width"] < d["y_fork_in"]


def test_rocker_shaft_end_inside_wheel_plane(params: SuspensionParams) -> None:
    """로커 고정 축 끝 (KM5 너트 + 2) 이 중간 휠 내측면보다 안쪽 (보기 +15° 에서 휠이 축 높이까지 올라옴).
    보기 축 끝은 보기 외측 판 바깥 면 = 전폭 끝 (P2)."""
    from orchard_rover.rocker_bogie_cad import bogie_shaft_length, bogie_shaft_y0, spindle_length

    d = params.derived
    g = params.pivot_geometry()
    shaft_end = params.frame_half_w + spindle_length(params)
    assert shaft_end == pytest.approx(d["y_inner_fork_in"] + params.plate_t + params.spindle_nut_w + 2)
    assert shaft_end + 10 < d["y_wheel_in"]
    assert g["y_trb_out"] - g["y_trb_in"] == pytest.approx(34.0)
    assert bogie_shaft_y0(params) + bogie_shaft_length(params) == pytest.approx(d["y_fork_in"] + params.plate_t)
    assert 2 * (bogie_shaft_y0(params) + bogie_shaft_length(params)) == pytest.approx(1182.0)
    # W3-c (2026-11-13): 안쪽 STW20 홈 바깥 살 ≥ 1.5 (JIS B 2804 n), 홈 바깥 벽 = 로커 판 안쪽 면
    assert params.bogie_ring_land >= 1.5
    assert bogie_shaft_y0(params) + params.bogie_ring_land + params.bogie_ring_groove_w == pytest.approx(d["y_rocker_in"])


def test_diff_bar_clears_upright_through_travel(params: SuspensionParams) -> None:
    """±15° 전 구간에서 차동 바 끝단과 로커 상방 암 사이 X 간격 > 50 mm."""
    half = params.derived["diff_bar_half_len"]
    for deg in range(-15, 16):
        th = math.radians(deg)
        phi, _ = params.differential_response(th)
        ux, _ = params.upright_top(th)
        bar_end_x = params.derived["x_diff_pivot"] - half * math.sin(phi)
        clearance = abs(ux - bar_end_x) - params.diff_bar_w / 2 - params.link_w / 2
        assert clearance > 50.0, f"{deg}° 에서 간격 {clearance:.1f}"


def test_link_over_top_rail_clearance(params: SuspensionParams) -> None:
    """차동 링크/바 하면이 프레임 상단 레일 위에 있어야 한다."""
    rail_top = params.z_frame_top_rail + params.frame_profile / 2
    assert params.z_diff_bar - params.diff_bar_t / 2 > rail_top + 10


def test_wheels_touch_ground(params: SuspensionParams) -> None:
    """휠 접지점 Z = 0."""
    assert params.derived["z_axle"] - params.derived["wheel_r"] == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# MISUMI 호환
# ---------------------------------------------------------------------------
def test_misumi_standard_sizes(params: SuspensionParams) -> None:
    """축경/휠이 MISUMI 표준 사이즈여야 한다."""
    assert params.rocker_journal_d in BEARINGS          # 베어링 내경 = 축 저널경
    assert params.bogie_shaft_d in BEARINGS
    assert params.wheel_d in WHEELS
    assert WHEELS[params.wheel_d]["bore"] == params.axle_d


def test_idler_axle_uses_rocker_pivot_parts(params: SuspensionParams) -> None:
    """아이들러 축 = 휠 허브 베어링 내경 = SHF20·PSCS20-12 축경, 보기-휠 간격 = 홀더 T20 + 스페이서."""
    assert params.axle_d in BEARINGS
    assert params.axle_d == params.rocker_shaft_d
    assert params.wheel_gap - params.pivot_block_t >= 2.0


# ---------------------------------------------------------------------------
# CAD 생성 (cadquery 설치 시)
# ---------------------------------------------------------------------------
cq = pytest.importorskip("cadquery")


def test_plates_are_single_solids(params: SuspensionParams) -> None:
    """로커/보기 플레이트가 하나의 연결된 솔리드로 생성되어야 한다."""
    from orchard_rover.rocker_bogie_cad import make_bogie_plate, make_rocker_plate

    for maker in (make_rocker_plate, make_bogie_plate):
        shape = maker(params).val()
        assert shape.isValid()
        assert len(shape.Solids()) == 1


def test_assembly_builds_at_pose(params: SuspensionParams) -> None:
    """조립체가 0° 와 12° 자세 모두에서 생성되고 부품 수가 같아야 한다."""
    from orchard_rover.rocker_bogie_cad import build_assembly

    n0 = len(build_assembly(params, 0.0).toCompound().Solids())
    n1 = len(build_assembly(params, math.radians(12)).toCompound().Solids())
    assert n0 == n1 > 20


# ---------------------------------------------------------------------------
# MISUMI 표준품 체결 (HFS5-4040 홈 2줄: 면 중심 ±10, T너트 M5 까지)
# ---------------------------------------------------------------------------
def test_pivot_holder_bolts_on_rail_slot(params: SuspensionParams) -> None:
    """SHF20 볼트 줄(피벗 축 높이)이 하단 레일 측면의 홈 중심선 위."""
    assert params.z_rocker_pivot == pytest.approx(params.z_frame_low_rail - params.hfs5_slot_offset)


def test_shf20_catalog_length(params: SuspensionParams) -> None:
    """SHF20 축방향 전체 길이 T = 20 (플랜지 t8 포함)."""
    assert params.pivot_block_t == pytest.approx(20.0)
    assert params.shf_flange_t == pytest.approx(8.0)


def test_diff_post_bolts_on_crossmember_slots(params: SuspensionParams) -> None:
    """차동 포스트 볼트 홀이 크로스멤버(Y 방향) 상면 홈 X ±10 위, M5 (Ø5.5)."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface

    from orchard_rover.rocker_bogie_cad import make_diff_post

    holes = set()
    for f in make_diff_post(params).val().Faces():
        if f.geomType() == "CYLINDER":
            c = BRepAdaptor_Surface(f.wrapped).Cylinder()
            if abs(c.Radius() - 2.75) < 1e-6:
                holes.add((round(c.Location().X(), 3), round(c.Location().Y(), 3)))
    assert len(holes) == 8                                    # Y ±50, ±25 (2026-11-06 M5 ×4 → ×8)
    assert all(abs(abs(x) - params.hfs5_slot_offset) < 1e-6 for x, _ in holes)


def test_base_plate_bolts_on_slots(params: SuspensionParams) -> None:
    """J1 베이스 플레이트 볼트가 레일(Y ±380)·크로스멤버(X ±60) 홈 중심선(±10) 위."""
    from orchard_rover.base_joint import BaseJointParams, base_plate_bolts

    b, s = BaseJointParams(), params.hfs5_slot_offset
    rail_c = params.frame_half_w - params.frame_profile / 2
    for x, y in base_plate_bolts(b):
        if abs(y) > rail_c - params.frame_profile:
            assert abs(abs(y) - rail_c) == pytest.approx(s)
        else:
            assert abs(abs(x) - b.crossmember_dx) == pytest.approx(s)


# ---------------------------------------------------------------------------
# 프레임: HFS5-4040 부재 (맞대기 + 끝단 탭)
# ---------------------------------------------------------------------------
def test_frame_members_are_profiles_without_overlap(params: SuspensionParams) -> None:
    """부재별 단일 솔리드, 카탈로그 길이 범위, 서로 겹치지 않고 맞대기 부재는 관통 부재에 닿음."""
    from itertools import combinations

    from orchard_rover.rocker_bogie_cad import frame_members, make_frame

    members = {f"frame_{m.name}": m for m in frame_members(params)}
    shapes = {n: o.val() for n, o in make_frame(params).items()}
    assert len(shapes) == 13
    for n, s in shapes.items():
        assert s.isValid() and len(s.Solids()) == 1, n
        assert 50 <= members[n].length <= 4000
    for a, b in combinations(shapes, 2):
        assert shapes[a].intersect(shapes[b]).Volume() < 0.01, (a, b)
    for n, m in members.items():
        if m.butt_ends:
            touching = [o for o in shapes if o != n and shapes[n].distance(shapes[o]) < 1e-6]
            assert len(touching) >= 2, n


def test_frame_slots_under_pivot_holder_bolts(params: SuspensionParams) -> None:
    """하단 레일 바깥 측면에서 피벗 클램프 T너트 볼트 (X ±25·±52, Z 300·320) 가 홈 개구 (폭 6) 안."""
    from orchard_rover.rocker_bogie_cad import make_frame

    rail = make_frame(params)["frame_rail_low_L"].val()
    for x in params.pivot_tnut_x:
        for sx in (1, -1):
            for dz in (0.0, 2 * params.hfs5_slot_offset):
                probe = cq.Workplane("XZ").center(sx * x, params.z_rocker_pivot + dz).circle(2.5).extrude(-3).translate(
                    (0, params.frame_half_w - 1.5, 0)).val()                # 바깥 면 안쪽 1.5 (홈 립 깊이 이내)
                assert rail.intersect(probe).Volume() < 1e-6


# ---------------------------------------------------------------------------
# 아이들러 휠 축 고정 (SFJ20 + SHF20 홀더 + 스페이서 + 베어링 ×2 + 와셔 + PSCS20-12)
# ---------------------------------------------------------------------------
def test_idler_axle_stack_is_retained(params: SuspensionParams) -> None:
    """아이들러 구성 (cad_drive_unit=False): 보기 판 → 홀더 → 스페이서 → 휠 베어링 → 와셔 → 칼라가 빈틈없이 닿고 겹치지 않으며, 축이 칼라를 관통."""
    from orchard_rover.rocker_bogie_cad import build_assembly

    shapes = {}

    def walk(a, loc):
        for ch in a.children:
            l = loc * ch.loc if ch.loc is not None else loc
            if ch.obj is not None:
                shapes[ch.name] = ch.obj.val().moved(l)
            walk(ch, l)

    walk(build_assembly(SuspensionParams(cad_drive_unit=False), 0.0), cq.Location())
    for k in ("M", "R"):
        chain = ["bogie_plate_L", f"axle_holder_{k}_L", f"idler_spacer_{k}_L", f"wheel_bearing_{k}_L",
                 f"idler_washer_{k}_L", f"idler_collar_{k}_L"]
        for a, b in zip(chain, chain[1:]):
            assert shapes[a].distance(shapes[b]) < 1e-6, (a, b)
            assert shapes[a].intersect(shapes[b]).Volume() < 0.01, (a, b)
        axle = shapes[f"axle_{k}_L"].BoundingBox()
        collar = shapes[f"idler_collar_{k}_L"].BoundingBox()
        assert collar.ymax < axle.ymax <= collar.ymax + 2 + 1e-6
        assert shapes[f"wheel_{k}_L"].intersect(shapes[f"wheel_bearing_{k}_L"]).Volume() < 0.01


# ---------------------------------------------------------------------------
# 베어링 보스 → MISUMI BGRBB 베어링 홀더 볼트 체결 (판은 단일 두께 워터젯)
# ---------------------------------------------------------------------------
def _placed_shapes(params: SuspensionParams, deg: float = 0.0) -> dict:
    from orchard_rover.rocker_bogie_cad import build_assembly

    shapes = {}

    def walk(a, loc):
        for ch in a.children:
            l = loc * ch.loc if ch.loc is not None else loc
            if ch.obj is not None:
                shapes[ch.name] = ch.obj.val().moved(l)
            walk(ch, l)

    walk(build_assembly(params, math.radians(deg)), cq.Location())
    return shapes


def test_plates_have_no_bosses(params: SuspensionParams) -> None:
    """로커·보기 판과 차동 바가 단일 두께 (2D 가공만으로 제작)."""
    from orchard_rover.rocker_bogie_cad import make_bogie_plate, make_diff_bar, make_rocker_plate

    for maker, t in ((make_rocker_plate, params.plate_t), (make_bogie_plate, params.bogie_plate_t)):
        bb = maker(params).val().BoundingBox()
        assert bb.ylen == pytest.approx(t)
    assert make_diff_bar(params).val().BoundingBox().zlen == pytest.approx(params.diff_bar_t)


def test_bearing_holders_seat_and_stack(params: SuspensionParams) -> None:
    """베어링이 판 구멍에 앉고, 축 위 정지측 부품이 빈틈없이 닿으며 겹치지 않는다 (P2 피벗 + 차동 홀더)."""
    s = _placed_shapes(params)

    def touch(a, b):
        assert s[a].distance(s[b]) < 1e-6, (a, b)
        assert s[a].intersect(s[b]).Volume() < 0.01, (a, b)

    for a, b in (("rocker_bearing_L", "rocker_plate_L"), ("rocker_bearing_out_L", "fork_F_in_L"),
                 ("bogie_bearing_L", "bogie_plate_L"), ("bogie_bearing_out_L", "bogie_outer_plate_L"),
                 ("pivot_clamp_L", "rocker_shaft_L"), ("pivot_clamp_L", "frame_rail_low_L"),
                 ("diff_holder", "diff_bar"), ("diff_holder", "diff_bearing")):
        touch(a, b)
    # 축 방향 적층 (정지측): 축 뿌리 | 32005X | 스페이서 | 32005X | KM5,
    # STW20 (안쪽 홈) | 로커 판 | 스페이서 | 6004 | 스페이서 | 바깥 판 | 스페이서 관 | 6004 | 축 머리 (W3-c),
    # 차동 포스트 | ... | STWN12
    for chain in (["rocker_bearing_L", "rocker_spacer_L", "rocker_bearing_out_L", "spindle_nut_L"],
                  ["bogie_ring_L", "rocker_plate_L", "bogie_spacer_L", "bogie_bearing_L", "bogie_spacer_mid_L",
                   "fork_F_in_L", "bogie_spacer_out_L", "bogie_bearing_out_L", "bogie_shaft_L"],
                  ["diff_post", "diff_spacer", "diff_bearing", "diff_spacer_top", "diff_ring", "diff_post"]):
        for a, b in zip(chain, chain[1:]):
            touch(a, b)
    assert s["rocker_shaft_L"].distance(s["rocker_bearing_L"]) < 1e-6        # 뿌리 단차가 안쪽 내륜을 받침
    # 회전측 (로커 판·베어링 컵) 과 클램프 간극
    assert s["pivot_clamp_L"].distance(s["rocker_bearing_L"]) >= 1.9
    assert s["pivot_clamp_L"].distance(s["rocker_plate_L"]) >= 4.9
    assert s["diff_holder"].distance(s["diff_post"]) >= 2.0 - 1e-6
    # 차동 핀: 스냅링이 홀더와 간극, 핀 끝은 홀더 윗면 위 4 이내 (팔 접힘 자세 간섭 방지)
    assert s["diff_holder"].distance(s["diff_ring"]) >= 1.0 - 1e-6
    assert s["diff_post"].BoundingBox().zmax <= s["diff_holder"].BoundingBox().zmax + 4 + 1e-6
    # 보기 축 끝 = 전폭 끝, 로커 축·너트는 중간 휠 내측면보다 안쪽
    assert s["bogie_shaft_L"].BoundingBox().ymax == pytest.approx(params.derived["y_fork_in"] + params.plate_t)
    assert s["spindle_nut_L"].BoundingBox().ymax < s["wheel_M_L"].BoundingBox().ymin - 10


# ---------------------------------------------------------------------------
# C1: 구동 구성 (6WD, 94 kg)
# ---------------------------------------------------------------------------
P6 = SuspensionParams.for_drive("6WD")
# QA 4절 94 kg 재현: 구동체 76 kg 직접 지정, 타이어 정격 1,500 N 가정, 구동체 CG 0 (당시 가정)
P94 = SuspensionParams.for_drive("6WD", robot_mass_kg=76.0, wheel_load_n=1500.0, body_cg_x=0.0, body_cg_y=0.0)
# 설계 기준 (2026-11-06): 팔 32 kg (J1 변경 +1 kg 포함), CG 224, 구동체 52 + 구동 유닛 6 × 4.92 + 보강·주행부 4.0 = 85.52 kg
PB = SuspensionParams.for_drive("6WD", robot_mass_kg=85.52, arm_mass_kg=32.0, arm_cg_reach=224.0)  # 옛 기준 고정


def test_drive_config_mass_and_default() -> None:
    """기본값은 2WD 78 kg 유지. 6WD 는 CAD 롤업 구동부 뺀 76.13 + 구동 유닛 6 × 3.82 (브레이크 포함) = 99.05 kg (2026-11-14,
    이전 11-08 81.05 → 103.97, 11-13 81.18 → 81.32 → 77.54 휠 2.37 kg → 76.13 배터리·R15).
    2WD·4WD 는 구동 유닛 없는 휠에 휠 브레이크 1 kg."""
    d = SuspensionParams()
    assert d.drive_config == "2WD" and d.robot_mass_kg == pytest.approx(60.0) and d.total_mass_kg == pytest.approx(78.0)
    assert P6.driven_wheels == ("front", "mid", "rear")
    assert P94.robot_mass_kg == pytest.approx(76.0) and P94.total_mass_kg == pytest.approx(94.0)
    assert P6.robot_mass_kg == pytest.approx(76.13 + 6 * 3.82)
    assert SuspensionParams.for_drive("2WD").robot_mass_kg == pytest.approx(76.13 + 2 * 3.82 + 4 * 1.0)
    assert PB.robot_mass_kg == pytest.approx(85.52) and PB.total_mass_kg == pytest.approx(120.52)
    with pytest.raises(ValueError):
        SuspensionParams(drive_config="3WD")


def test_gate_case_override_works() -> None:
    """게이트 [cases] 는 dataclasses.replace 로 덮어쓴다: 파생값이 다시 계산되고 6WD 키가 생긴다."""
    import dataclasses

    p = dataclasses.replace(SuspensionParams(), drive_config="6WD", robot_mass_kg=76.0)
    assert "bogie_fork_standoff" in p.safety_factors() and "bogie_fork_standoff" not in SuspensionParams().safety_factors()
    assert p.derived["track_width"] == pytest.approx(SuspensionParams().derived["track_width"])


def test_6wd_94kg_values_reproduce_qa_table() -> None:
    """형상과 무관한 항목은 QA 4절과 일치 (94 kg, 타이어 1,500 N 가정)."""
    from orchard_rover import arm_check as arm

    sf = P94.safety_factors()
    assert sf["wheel"] == pytest.approx(1.93, abs=0.005)
    # 로커 축 3.44 (QA 4절) 는 휠 선 편심을 뺀 이전 식이라 재현하지 않는다 (P2 피벗, 2026-11-08). 지금 식은 4 이상
    assert sf["rocker_shaft_at_support"] > 4.0
    t = arm.tipover(base_mass=P94.robot_mass_kg, arm_mass=P94.arm_mass_kg, tool=P94.tool_mass_kg)
    assert t["margin_slope"] == pytest.approx(2.07, abs=0.005)
    # 형상 변경 전 값 재현: 암 폭 70 → 2.47
    old = SuspensionParams.for_drive("6WD", arm_w=70.0, robot_mass_kg=76.0, rocker_box=False, body_cg_x=0.0,
                                     body_cg_y=0.0)
    assert old.safety_factors()["rocker_bending_outplane"] == pytest.approx(2.47, abs=0.005)


def test_design_basis_all_targets_pass() -> None:
    """설계 기준 (팔 32 kg, 구동체 85.52 kg, 제동 케이스 브레이크 상한 23.3 N·m): Q4·C4·C5·C6 전 항목 기준 이상.

    휠은 Tente 250×50 동하중 4,905 N × (1 − 구동 감액 0.30) = 3,433.5 N 기준 (2026-11-13 데이터시트, 이전 정하중 9,810 N 으로 6,867)."""
    import dataclasses

    from orchard_rover.rocker_bogie_params import WHEEL_DRIVE_DERATE, WHEELS

    limits = {"wheel": 2.0, "pivot_tnut": 2.0, "diff_post_tnut": 2.0, "wheel_shaft_fatigue": 2.0}
    sf = PB.safety_factors()
    fails = {k: round(v, 2) for k, v in sf.items() if v < limits.get(k, 2.5)}
    assert fails == {}
    assert PB.wheel_load_n == pytest.approx(WHEELS[250]["load"] * (1 - WHEEL_DRIVE_DERATE)) == pytest.approx(3433.5)
    # 2026-11-08: 구동체 CG (−18, 1) (enclosure 롤업) 와 운반 T3 로 앞쪽 하중이 조금 준다 (이전 6.475, 2.665, 4.435, 2.68)
    assert sf["wheel"] == pytest.approx(3.34, abs=0.01)   # 2026-11-13 동하중 기준 (이전 정하중 6.68)
    # M1 두 판 상자 (2026-11-08): 손계산은 두 판 폭 합 103 + 75 (짝힘 뺀 하한). 판 하나면 2.749
    assert sf["rocker_bending_outplane"] == pytest.approx(2.749 * (103 + 75) / 103, abs=0.01)
    assert dataclasses.replace(PB, rocker_box=False).safety_factors()["rocker_bending_outplane"] ==         pytest.approx(2.749, abs=0.01)
    assert sf["wheel_shaft"] == pytest.approx(4.454, abs=0.01)     # R6 중공 Ø10 (2026-11-08, 구동 담당)
    assert sf["diff_path"] == pytest.approx(2.78, abs=0.01)


@pytest.mark.parametrize("change,key", [
    (dict(wheel_load_n=1500.0), "wheel"),                               # 타이어 정격 가정 1,500 N
    (dict(arm_w=75.0, rocker_box=False), "rocker_bending_outplane"),    # 전방 암 폭 75 (상자 없음)
    (dict(wheel_shaft_d=20.0, wheel_key_t1=3.5, wheel_key_b=6.0, wheel_key_t2=2.8), "wheel_shaft"),   # 휠축 Ø20
    # 아래 셋은 보강 당시 조건 (팔 34.69 kg, 구동체 CG 0) 에서 판별. 구동체 CG −18 이면 앞쪽 하중이 줄어 기준 근처 통과
    (dict(brake_torque_max_nm=0.78 * 30 / 0.85, arm_mass_kg=34.69, arm_cg_reach=223.3, body_cg_x=0.0, body_cg_y=0.0),
     "diff_path"),                                                                                   # 브레이크 +30 % 편차
    (dict(z_diff_bar=770.0, arm_mass_kg=34.69, arm_cg_reach=223.3, body_cg_x=0.0, body_cg_y=0.0), "diff_path"),  # 782 → 770
    (dict(arm_w=100.0, arm_mass_kg=34.69, arm_cg_reach=223.3, rocker_box=False, body_cg_x=0.0, body_cg_y=0.0),
     "rocker_bending_outplane"),                                                                     # 103 → 100
    (dict(diff_pad_d=58.0, diff_bar_root_w=52.0), "diff_bar"),          # 패드 Ø58, 중앙 폭 52
    (dict(diff_holder_recess=0.0), "diff_bearing"),                     # 홀더 자리파기 없음
    (dict(diff_pin_yield=276.0), "diff_pin"),                           # Al 일체 핀
    (dict(rod_bolt_yield=640.0), "diff_rod_bolt"),                      # 로드엔드 볼트 8.8 급
    (dict(rocker_lighten_s=(0.3, 0.5, 0.7), rocker_box=False), "rocker_bending_outplane_net"),   # P 쪽 경량화 홀
    (dict(standoff_d=20.0, fork_standoff_dy=20.0), "fork_standoff_column"),      # 포크 스탠드오프 Ø20 ±20
])
def test_each_reinforcement_is_needed(change, key) -> None:
    """보강을 하나씩 되돌리면 설계 기준에서 그 항목이 미달 (게이트가 실제로 판별함을 고정)."""
    import dataclasses

    limit = 2.0 if key == "wheel" else 2.5
    assert PB.safety_factors()[key] >= limit
    assert dataclasses.replace(PB, **change).safety_factors()[key] < limit


def test_crossmember_base_plate_bolt_spread() -> None:
    """베이스 판 볼트 줄 Y ±22 로 되돌리면 크로스멤버 여유가 줄어든다 (하중점이 경간 중앙 쪽)."""
    import dataclasses

    narrow = dataclasses.replace(PB, diff_base_bolt_y=22.0).diff_strength()["diff_crossmember"]
    assert narrow < PB.diff_strength()["diff_crossmember"]
    assert PB.diff_strength()["diff_crossmember"] >= 2.5


def test_holder_recess_centers_bearings_on_bar() -> None:
    """자리파기 1.5 면 베어링 쌍 중심 = 바 중면 → 두 6001 이 반씩 받는다."""
    from orchard_rover.rocker_bogie_params import BEARING_HOLDERS

    hold = BEARING_HOLDERS[12]
    z_bottom = PB.diff_holder_top_z - hold["L"]
    assert z_bottom + hold["L"] / 2 == pytest.approx(PB.z_diff_bar)


# ---------------------------------------------------------------------------
# C9 → C4, C5: 제동 하중
# ---------------------------------------------------------------------------
def test_brake_loads_satisfy_equilibrium() -> None:
    """비상정지 휠 하중: 수직 합 = 무게, 접지점 모멘트 합 = W·cg_x + 제동력 합 × CG 높이 (정적 평형)."""
    m, cx, cy = PB.load_cases()["reach_diag"]
    cz = PB._case_cg_z("reach_diag")
    xs = {"front": PB.x_front, "mid": PB.x_mid, "rear": PB.x_rear}
    w = m * 9.81
    for direction in (1.0, -1.0):
        ld = PB.brake_wheel_loads(m, cx, cy, cz, direction)
        assert sum(ld[s][k] for s in ld for k in xs) == pytest.approx(w, rel=1e-6)
        f_b = sum(ld[s][f"b_{k}"] for s in ld for k in xs)
        assert f_b == pytest.approx(ld["left"]["f_brake"], rel=1e-6)
        moment = sum(ld[s][k] * xs[k] for s in ld for k in xs)
        assert moment == pytest.approx(w * cx + f_b * cz, rel=1e-4)
        for s in ld:   # 휠당 제동력은 토크 한계와 μ·N 이하
            for k in xs:
                cap = min(PB.brake_torque_max_nm / 0.125, PB.brake_load_mu * ld[s][k])
                assert abs(ld[s][f"b_{k}"]) <= cap + 1e-3


def test_brake_shifts_load_to_front_wheel() -> None:
    """전진 정지는 앞바퀴를 누른다: 차체 관성 + 로커·보기 피벗 아래 제동력. 앞바퀴는 상한 23.3 N·m 토크 한계 (186 N)."""
    m, cx, cy = PB.load_cases()["reach_front"]
    ld = PB.brake_wheel_loads(m, cx, cy, PB._case_cg_z("reach_front"))["left"]
    plain = PB.wheel_loads(m, cx, cy)["left"]
    assert ld["front"] > 1.35 * plain["front"]
    assert ld["b_front"] == pytest.approx(PB.brake_torque_max_nm / 0.125)
    assert ld["mid"] > ld["rear"] > 0


def test_brake_case_governs_axles_and_diff() -> None:
    """제동 케이스 (상한) 가 포크·차동 경로·피벗 핀을 정한다 (토크 0 이면 더 높게 나옴)."""
    import dataclasses

    off = dataclasses.replace(PB, brake_torque_max_nm=0.0).safety_factors()
    on = PB.safety_factors()
    # pivot_stop_pin 은 P2 (2026-11-08) 부터 선회 종방향 힘이 더 커서 제동과 무관
    for key in ("fork_standoff", "diff_path", "wheel_seat"):
        assert on[key] < off[key], key
    assert on["fork_standoff"] == pytest.approx(PB.brake_strength()["fork_standoff"])


def test_brake_lift_off_is_clamped() -> None:
    """큰 브레이크 토크의 후진 정지에서 앞바퀴가 뜨면 하중 0 으로 자른다 (음수 없음, 수직 합 = 무게)."""
    import dataclasses

    big = dataclasses.replace(PB, brake_torque_max_nm=200.0, brake_load_mu=2.0)
    for name, (m, cx, cy) in big.load_cases().items():
        for direction in (1.0, -1.0):
            ld = big.brake_wheel_loads(m, cx, cy, big._case_cg_z(name), direction)
            assert min(ld[s][k] for s in ld for k in ("front", "mid", "rear")) >= 0.0, (name, direction)
            assert sum(ld[s][k] for s in ld for k in ("front", "mid", "rear")) == pytest.approx(m * 9.81)
    assert big.safety_factors()["rocker_bending_inplane"] > 0


def test_brake_detail_reports_unrated_combinations() -> None:
    """판정에 넣지 않은 조합 (제동 + 횡력 0.5 N) 은 참고값. 판 하나면 기준 미달, 두 판 상자 (M1) 면 2.5 이상.
    제동 시 타이어는 선정 휠 동하중 (3,433.5 N 감액 후, 2026-11-13) 으로 설계 기준 2.11 (허브 모터 요구값 2,200 N 이면 1.3)."""
    import dataclasses

    det = PB.brake_detail()
    assert det["rocker_bending_outplane"] >= 2.5 and det["wheel"] >= 2.0
    assert dataclasses.replace(PB, rocker_box=False).brake_detail()["rocker_bending_outplane"] < 2.5
    assert dataclasses.replace(PB, wheel_load_n=2200.0).brake_detail()["wheel"] < 2.0
    assert det["n_max"] == pytest.approx(541.4, abs=1.0)      # 구동체 CG −18 (2026-11-08, 이전 549)


def test_lightening_hole_section_would_fail_at_old_position() -> None:
    """P 쪽 경량화 홀 (s 0.3) 은 순단면이 총단면보다 약해 뺐다: 되돌리면 설계 기준에서 미달."""
    import dataclasses

    old = dataclasses.replace(PB, rocker_lighten_s=(0.3, 0.5, 0.7), rocker_box=False)
    assert old.safety_factors()["rocker_bending_outplane_net"] < 2.5


def test_inner_fork_position(params: SuspensionParams) -> None:
    """내측 포크: 휠 양쪽 같은 간격, 로커 판과 휠 사이, 트랙·전폭은 그대로."""
    d = params.derived
    assert d["y_wheel_in"] - (d["y_inner_fork_in"] + params.plate_t) == pytest.approx(params.fork_gap)
    assert d["y_inner_fork_in"] > d["y_rocker_in"] + params.plate_t
    assert d["track_width"] == pytest.approx(1058.0)
    assert d["y_wheel_c"] - d["y_inner_fork_c"] == pytest.approx(d["y_fork_c"] - d["y_wheel_c"])


def test_fork_standoffs_stay_inside_arm_and_clear_tire(params: SuspensionParams) -> None:
    """스탠드오프 2 개가 암 폭 안, 타이어 반경 밖, 경량화 홀과 겹치지 않음."""
    from orchard_rover.rocker_bogie_cad import fork_standoff_points

    pts = params.side_points()
    (fx, fz), (px, pz) = pts["F"], pts["P"]
    hole_r = 0.45 * params.arm_w / 2
    for sx, sz in fork_standoff_points(params):
        assert math.hypot(sx - fx, sz - fz) - params.standoff_d / 2 > params.derived["wheel_r"] + 10
        for s in params.rocker_lighten_s:
            c = (px + s * (fx - px), pz + s * (fz - pz))
            assert math.hypot(sx - c[0], sz - c[1]) > hole_r + params.standoff_d / 2
    assert params.fork_standoff_dy + 5.1 < min(params.arm_w, params.link_w) / 2
    # 스탠드오프 외경이 로커 전방 암과 포크 S 보스 안 (판 끝에 걸치지 않음)
    assert params.fork_standoff_dy + params.standoff_d / 2 < min(params.arm_w, params.fork_s_boss_d) / 2


def test_inner_fork_and_standoffs_in_assembly(params: SuspensionParams) -> None:
    """양쪽 포크·스탠드오프가 닿고 겹치지 않으며, 보기·휠과 간섭 없음."""
    s = _placed_shapes(params)
    for a, b in (("rocker_plate_L", "standoff_F0_in_L"), ("standoff_F0_in_L", "fork_F_in_L"),
                 ("fork_F_in_L", "standoff_F0_L"), ("standoff_F0_L", "fork_F_L")):
        assert s[a].distance(s[b]) < 1e-6, (a, b)
        assert s[a].intersect(s[b]).Volume() < 0.01, (a, b)
    assert s["fork_F_in_L"].distance(s["wheel_F_L"]) >= params.fork_gap - 1e-6
    for other in ("wheel_M_L", "shaft_spacer_M_in_L"):
        assert s["fork_F_in_L"].distance(s[other]) > 10.0, other
    # P2: 바깥 판 후방 암이 B 에서 보기 판 바로 바깥 (Y 간극 2, 평면끼리) — 겹침 없음
    assert s["fork_F_in_L"].distance(s["bogie_plate_L"]) >= 2.0 - 1e-6
    for deg in (-14.0, 14.0):
        posed = _placed_shapes(params, deg)
        for other in ("wheel_M_L", "shaft_spacer_M_in_L", "bogie_outer_plate_L"):
            assert posed["fork_F_in_L"].distance(posed[other]) > 10.0, (deg, other)
    _check_drive_wheel_stacks(s, params)
    _check_link_ends(_placed_shapes(params, 12.0))


def _check_drive_wheel_stacks(s: dict, params: SuspensionParams) -> None:
    """구동 유닛 휠 6 개: 하우징이 판에 앉고, 축 위 베어링 | 스페이서 | 휠 | 스페이서 | 베어링 이 빈틈없이 닿고 겹침 없음.

    휠축은 커플링·베어링·스페이서·휠·판 구멍과 겹치지 않고, 바깥 끝이 전폭 끝 (외측 판 바깥 면) 을 넘지 않는다.
    구동 유닛 (어댑터 링) 은 장착면 (로커 판·보기 판 안쪽 면) 에 닿는다.
    """
    d = params.derived
    sp = params.bogie_plate_spacer_t > 0       # R3: 보기 판 10t + 휠 자리 스페이서 2 (어댑터 링은 스페이서에 닿음)
    for key, inner, mount in (("F", "fork_F_in_L", "rocker_plate_L"),
                              ("M", "bogie_plate_L", "seat_spacer_M_in_L" if sp else "bogie_plate_L"),
                              ("R", "bogie_plate_L", "seat_spacer_R_in_L" if sp else "bogie_plate_L")):
        outer = "fork_F_L" if key == "F" else "bogie_outer_plate_L"
        pairs = [(f"bearing_housing_{key}_in_L", inner), (f"bearing_housing_{key}_L", outer),
                 (f"bearing_housing_{key}_in_L", f"wheel_bearing_{key}_in_L"),
                 (f"bearing_housing_{key}_L", f"wheel_bearing_{key}_L"),
                 (f"wheel_bearing_{key}_in_L", f"shaft_spacer_{key}_in_L"), (f"shaft_spacer_{key}_in_L", f"wheel_{key}_L"),
                 (f"wheel_{key}_L", f"shaft_spacer_{key}_L"), (f"shaft_spacer_{key}_L", f"wheel_bearing_{key}_L"),
                 (f"drive_unit_{key}_L", mount)]
        for a, b in pairs:
            assert s[a].distance(s[b]) < 1e-6, (key, a, b)
            assert s[a].intersect(s[b]).Volume() < 0.01, (key, a, b)
        shaft = s[f"wheel_shaft_{key}_L"]
        for part in (f"coupling_{key}_L", f"wheel_bearing_{key}_in_L", f"wheel_bearing_{key}_L", f"wheel_{key}_L",
                     f"shaft_spacer_{key}_in_L", f"shaft_spacer_{key}_L", inner, outer, mount,
                     f"bearing_housing_{key}_in_L", f"bearing_housing_{key}_L", f"drive_unit_{key}_L"):
            assert shaft.intersect(s[part]).Volume() < 0.01, (key, part)
        assert shaft.BoundingBox().ymax <= d["y_fork_in"] + params.plate_t + 1e-6       # 전폭 1,182 안
        assert s[f"bearing_housing_{key}_L"].BoundingBox().ymax <= d["y_fork_in"] + params.plate_t + 1e-6
    for k in (0, 1):
        assert s["bogie_plate_L"].distance(s[f"bogie_standoff{k}_L"]) < 1e-6
        assert s["bogie_outer_plate_L"].distance(s[f"bogie_standoff{k}_L"]) < 1e-6
        for w in ("wheel_M_L", "wheel_R_L"):
            assert s[f"bogie_standoff{k}_L"].distance(s[w]) > 5.0, (k, w)


def _check_link_ends(s: dict) -> None:
    """차동 링크 끝: 로드엔드 볼·와셔가 로커 판에, GE8E 외륜이 바에 닿고, 링크 (클레비스·내륜·하우징) 는 어디와도 겹치지 않음."""
    for side in ("L", "R"):
        assert s[f"link_ball_{side}"].distance(s[f"rocker_plate_{side}"]) < 1e-6
        assert s[f"link_ball_{side}"].intersect(s[f"rocker_plate_{side}"]).Volume() < 0.01
        assert s[f"diff_eye_{side}"].intersect(s["diff_bar"]).Volume() < 0.01
        for other in (f"rocker_plate_{side}", "diff_bar", f"link_ball_{side}", f"diff_eye_{side}"):
            assert s[f"link_{side}"].intersect(s[other]).Volume() < 0.01, (side, other)
        assert s[f"link_{side}"].distance(s["diff_bar"]) > 0.5, side


# ---------------------------------------------------------------------------
# C5: 차동 경로 강도
# ---------------------------------------------------------------------------
def test_diff_link_force_from_body_moment(params: SuspensionParams) -> None:
    """링크 힘 = 피벗 둘레 차체 모멘트 / (2 × 상방 암) × 동하중. 브레이크가 없으면 내리막 전방 전개가 최악 (손계산과 일치)."""
    import dataclasses

    th = math.radians(15.0)
    m_pay_x = (15.0 * 660.0 + 3.0 * 1350.0 + 60.0 * params.body_cg_x) * 9.81      # 구동체 CG X (2026-11-08)
    m_h = (60.0 * 150.0 + 18.0 * 658.0) * 9.81
    expect = (math.cos(th) * m_pay_x + math.sin(th) * m_h) / (2 * 482.0) * 3.0     # 상방 암 482 (바 782)
    no_brake = dataclasses.replace(params, brake_torque_max_nm=0.0)
    assert no_brake.diff_link_force()["f_link"] == pytest.approx(expect, rel=1e-6)


def test_diff_link_force_brake_case() -> None:
    """평지 비상정지: 모멘트 = W·cg_x + 제동력 합 × 피벗 위 CG 높이. 설계 기준에서는 경사 케이스보다 크다."""
    m, cx, cy = PB.load_cases()["reach_front"]
    cz = PB._case_cg_z("reach_front")
    ld = PB.brake_wheel_loads(m, cx, cy, cz)["left"]
    assert ld["m_body"] == pytest.approx(m * 9.81 * cx + ld["f_brake"] * (cz - PB.z_rocker_pivot), rel=1e-6)
    assert PB.diff_link_force()["m_body"] == pytest.approx(ld["m_body"], rel=1e-6)


def test_diff_strength_meets_target() -> None:
    """바·링크·볼트·핀·포스트·베어링 ≥ 2.5 (15° 경사·평지 비상정지, 동하중 ×3), 78 kg·6WD·설계 기준."""
    for p in (SuspensionParams(), P6, PB):
        sf = p.diff_strength()
        keys = ("diff_bar", "diff_link", "diff_rod_bolt", "diff_bar_eye", "diff_pin", "diff_post", "diff_bearing",
                "diff_rocker_upright", "diff_crossmember")
        assert all(sf[k] >= 2.5 for k in keys), sf
        assert sf["diff_path"] == pytest.approx(min(sf[k] for k in keys))
        assert sf["diff_post_tnut"] >= 2.0


def test_link_ball_on_bar_midplane() -> None:
    """바 쪽 링크 볼 (GE8E) 은 바 중면, 로커 쪽 로드엔드 볼은 로커 판 안쪽 rod_end_arm. 링크는 X 방향 직선."""
    p = SuspensionParams()
    d = p.derived
    assert d["diff_bar_half_len"] == pytest.approx(d["y_diff_link"])
    assert d["y_diff_link"] == pytest.approx(d["y_rocker_in"] - p.rod_end_arm)
    assert p.side_points()["U"][1] == pytest.approx(p.z_diff_bar)
    assert p.rod_end_arm >= p.rod_end_ball_w / 2 + 1.0          # 볼 면 ↔ 판 사이 와셔 1


def test_wheel_seat_and_bogie_outer_plate_strength() -> None:
    """6 휠 구동 유닛: 베어링 하우징 Al 판 면압과 보기 외측 판 스탠드오프 ≥ 2.5 (제동 ×3 포함)."""
    for p in (P6, PB):
        sf = p.safety_factors()
        assert sf["wheel_seat"] >= 2.5 and sf["bogie_fork_standoff"] >= 2.5, sf
    assert "bogie_fork_standoff" not in SuspensionParams().safety_factors()   # 2WD 계산은 아이들러


def test_old_diff_bar_fails() -> None:
    """폭 30 일자 바·패드 Ø58 은 기준 미달이었다 (게이트가 실제로 판별함을 고정)."""
    assert SuspensionParams(diff_bar_root_w=30.0, diff_pad_d=58.0).diff_strength()["diff_bar"] < 2.5


def test_link_tilt_small_but_counted(params: SuspensionParams) -> None:
    """±15° 스윙에서 링크 기울기 분력비 ≈ 0.11 (U 점 16 mm 하강 / 링크 150, 상방 암 482). 횡은 바 반길이 426 에서 0.12."""
    v, h = params._diff_link_tilt()
    assert v == pytest.approx(0.110, abs=0.002) and h == pytest.approx(0.120, abs=0.002)


def test_diff_bar_section_is_valid_taper(params: SuspensionParams) -> None:
    """테이퍼 바: 단일 솔리드, DXF 단면에 구멍 7 개 (홀더 1 + 탭 4 + 로드엔드 2), 끝단 폭·패드 유지."""
    from orchard_rover.rocker_bogie_cad import make_diff_bar

    bar = make_diff_bar(params)
    assert bar.val().isValid() and len(bar.val().Solids()) == 1
    bb = bar.val().BoundingBox()
    assert bb.xlen == pytest.approx(params.diff_pad_d)
    assert bb.ylen == pytest.approx(2 * params.derived["diff_bar_half_len"] + params.diff_bar_w)
    section = bar.section(0.0)
    assert sum(len(f.innerWires()) for f in section.faces().vals()) == 7
    assert params.diff_bar_root_w <= params.diff_pad_d


def test_diff_bar_sweep_clears_frame_top_parts(params: SuspensionParams) -> None:
    """바 중앙 폭을 늘려도 스윙 범위 (±15° φ) 가 J1 베이스 판 시작점 뒤."""
    from orchard_rover.base_joint import BaseJointParams

    b = BaseJointParams()
    half = params.derived["diff_bar_half_len"]
    phi, _ = params.differential_response(math.radians(15.0))
    swing = abs(half * math.sin(phi)) + params.diff_bar_w / 2
    assert params.derived["x_diff_pivot"] + swing < b.x_mount - b.plate_x / 2


# ---------------------------------------------------------------------------
# C6: 차체 피벗 체결
# ---------------------------------------------------------------------------
def test_pivot_contact_carries_running_loads() -> None:
    """P2 클램프: 모든 하중 집합에서 레일 바깥 면 둘레 롤 모멘트가 바깥 들림 방향, 수직력이 위 방향 → 받침·웹 위·립
    접촉이 받고 T너트는 매달림만 받는다 (pivot_fixing). 140 kg 에서도 같다."""
    import dataclasses

    for p in (SuspensionParams(), P6, PB, dataclasses.replace(PB, robot_mass_kg=140.0 - 35.0)):
        pc = p.pivot_check()
        assert pc["contact_holds"]
        assert pc["mx_rail_min_nm"] > 50.0
    fix = PB.pivot_fixing()
    m = PB.susp_side_kg * 9.81 * PB.dynamic_factor * (PB.derived["y_rocker_c"] - PB.frame_half_w)
    assert fix["t_bolt"] == pytest.approx(m * 28.0 / (4 * (8.0 ** 2 + 28.0 ** 2)))


def test_tnut_margin_meets_target() -> None:
    """T너트 여유 ≥ 2.0 (C6). P2 이전 구조 (SHF20 + 스토퍼, 휠 선 편심 포함) 는 140 kg 에서 0.77 이었다."""
    for p in (SuspensionParams(), P6, PB):
        fix = p.pivot_fixing()
        assert fix["margin"] >= 2.0
        assert p.pivot_overhang()["tnut_margin"] == pytest.approx(fix["margin"])


def test_tnut_allow_below_catalog_torque_preload(params: SuspensionParams) -> None:
    """허용치 (립 굽힘 손계산) 는 카탈로그 참고 토크 6.8 N·m 의 축력 약 6.8 kN 보다 충분히 낮다 (보수적)."""
    assert params.tnut_allow_n < 0.5 * 6800.0


def test_fore_aft_positive_stop(params: SuspensionParams) -> None:
    """전후력 (제동·선회 종방향·링크) 을 핀이 형상으로 받음 (핀 전단·리브 면압 ≥ 2.5). 핀은 볼트와 겹치지 않고 레일 리브 위."""
    fix = SuspensionParams.for_drive("6WD").pivot_fixing()
    assert fix["stop_pin_sf"] >= 2.5
    # 레일 가운데 리브: 두 홈 T부 (폭 12) 사이 = Z 310 ± 4
    assert params.stop_pin_d / 2 < 4.0
    z_pin = params.hfs5_slot_offset
    for x in params.pivot_tnut_x:
        for z in (0.0, 2 * params.hfs5_slot_offset):
            assert math.hypot(params.stop_pin_x - x, z_pin - z) > params.stop_pin_d / 2 + 2.75 + 2.0


def test_pivot_clamp_wraps_rail(params: SuspensionParams) -> None:
    """클램프: 레일 바깥 면·아랫면·안쪽 면에 닿고 (거리 0, 겹침 없음), 한 솔리드, 바깥 면 Y 428, 아랫면 Z 278."""
    s = _placed_shapes(params)
    clamp, rail = s["pivot_clamp_L"], s["frame_rail_low_L"]
    assert clamp.isValid() and len(clamp.Solids()) == 1
    assert clamp.distance(rail) < 1e-6 and clamp.intersect(rail).Volume() < 0.01
    bb = clamp.BoundingBox()
    assert bb.ymax == pytest.approx(params.frame_half_w + params.pivot_web_t)
    assert bb.ymin == pytest.approx(params.frame_half_w - params.frame_profile - params.pivot_lip_y)
    assert bb.zmin == pytest.approx(params.z_rocker_pivot + params.pivot_clamp_z_bot)
    assert bb.zmax == pytest.approx(params.z_frame_low_rail + params.frame_profile / 2)
    # 받침 윗면이 레일 아랫면, 립이 레일 안쪽 면에 닿음 (레일 단면 아래·안쪽 프로브)
    for probe in (cq.Workplane("XY").box(10, 30, 0.2).translate((0, params.frame_half_w - 20, params.z_frame_low_rail - 20.1)),
                  cq.Workplane("XY").box(10, 0.2, 6).translate((0, params.frame_half_w - 40.1, params.z_frame_low_rail - 16))):
        assert clamp.intersect(probe.val()).Volume() > 0.0


def test_stopper_clears_rocker_through_travel(params: SuspensionParams) -> None:
    """±15° 에서 클램프와 로커 판 간섭 없음. 로커 멈춤 핀은 ±14° 에서 클램프 바깥 층 아랫면에 닿고 (거리 0, 겹침 없음),
    0° 에서는 아랫면에서 떨어져 있다 (안쪽 층과는 Y 로 2 떨어져 지나감)."""
    for deg in (-15.0, 15.0):
        s = _placed_shapes(params, deg)
        assert s["pivot_clamp_L"].distance(s["rocker_plate_L"]) > 4.0
    s0 = _placed_shapes(params, 0.0)
    for pin in ("rocker_stop_pin0_L", "rocker_stop_pin1_L"):
        assert s0[pin].distance(s0["pivot_clamp_L"]) >= 1.9
        assert s0[pin].BoundingBox().zmax < params.z_rocker_pivot + params.stop_z_low - 10.0
    for deg, pin in ((params.rocker_stop_deg, "rocker_stop_pin0_L"), (-params.rocker_stop_deg, "rocker_stop_pin1_L")):
        s = _placed_shapes(params, deg)
        assert s[pin].distance(s["pivot_clamp_L"]) < 0.05, deg
        assert s[pin].intersect(s["pivot_clamp_L"]).Volume() < 0.01, deg


def test_bogie_stop_pin_in_slot_and_drive_units_clear(params: SuspensionParams) -> None:
    """보기 멈춤 핀은 로커 판 원호 홈 안 (12° 자세 겹침 없음), ±15° (평지 보정 자세) 에서 홈 끝에 닿는다.
    구동 유닛은 12° 자세에서 프레임·범프 멈춤과 ≥ 10 mm, 정지 자세에서 패드에 닿지 않는다."""
    for deg in (12.0, -12.0):
        s = _placed_shapes(params, deg)
        assert s["bogie_stop_pin_L"].intersect(s["rocker_plate_L"]).Volume() < 0.01, deg
        for k in ("F", "M", "R"):
            for other in ("frame_rail_low_L", "frame_cross_low_F", "frame_cross_low_B", "bump_stop_L", "bump_pad_L"):
                assert s[f"drive_unit_{k}_L"].distance(s[other]) >= 10.0, (deg, k, other)
    for deg in (15.0, -15.0):
        s = _placed_shapes(params, deg)
        assert s["bogie_stop_pin_L"].distance(s["rocker_plate_L"]) < 0.05, deg
        assert s["bogie_stop_pin_L"].intersect(s["rocker_plate_L"]).Volume() < 0.01, deg


def test_stopper_bolts_on_slot_row(params: SuspensionParams) -> None:
    """클램프 T너트 볼트 두 줄이 레일 바깥 면 홈 (Z 300·320) 위, 피벗 축 머리 구멍·서로와 겹치지 않음."""
    assert params.z_rocker_pivot == pytest.approx(params.z_frame_low_rail - params.hfs5_slot_offset)
    xs = sorted(params.pivot_tnut_x)
    assert xs[0] - 2.75 > params.spindle_head_d / 2 + 2.0
    assert min(b - a for a, b in zip(xs, xs[1:])) >= 12.0        # T너트 길이 10 + 여유
    assert xs[-1] + 4.75 < params.pivot_clamp_x


