"""J2 어깨 조인트(사이클로이드 감속기 + 가스 스프링) 검증 테스트."""

from __future__ import annotations

import math

import pytest

from orchard_rover.shoulder_joint import CycloidParams, ShoulderParams, gas_spring_balance


@pytest.fixture(scope="module")
def p() -> ShoulderParams:
    return ShoulderParams()


def test_cycloid_ratio_and_pin_spacing(p: ShoulderParams) -> None:
    """감속비 = 핀 − 1, e < R/N, 핀 간격 ≥ Rr (핀 겹침 방지 — 초기 설계 오류였음)."""
    c = p.cyc
    assert c.ratio == 50
    assert c.ecc < c.r_pin_circle / c.pins
    assert c.pin_gap >= c.r_pin


def test_profile_has_no_self_intersection(p: ShoulderParams) -> None:
    """프로파일 반경이 [R−e−Rr, R+e−Rr] 범위를 벗어나지 않아야 한다 (루프 없음)."""
    from orchard_rover.shoulder_joint import cycloid_profile

    c = p.cyc
    rads = [math.hypot(x, y) for x, y in cycloid_profile(c, 2040)]
    assert min(rads) == pytest.approx(c.r_pin_circle - c.ecc - c.r_pin, abs=0.05)
    assert max(rads) == pytest.approx(c.r_pin_circle + c.ecc - c.r_pin, abs=0.05)


def test_output_hole_equals_pin_plus_2e(p: ShoulderParams) -> None:
    c = p.cyc
    assert c.d_out_hole == pytest.approx(c.d_out_pin + 2 * c.ecc)


def test_output_pins_inside_disc_and_clear_of_cam(p: ShoulderParams) -> None:
    c = p.cyc
    assert c.r_out_pcd + c.d_out_hole / 2 < c.disc_od / 2 - 8
    assert c.r_out_pcd - c.d_out_hole / 2 > c.d_cam_bearing / 2 + 4


def test_gas_spring_within_catalog_length(p: ShoulderParams) -> None:
    """J2 −20~90° 전 구간에서 스프링 길이가 카탈로그 최소·최대 길이 안 (양끝 ≥ 5 mm 여유)."""
    g = gas_spring_balance(p)
    assert g["margin_compressed"] >= 5.0
    assert g["margin_extended"] >= 5.0


def test_actuator_demand_over_full_range(p: ShoulderParams) -> None:
    """전 각도에서 J2 부담 ×1.5 ≤ 정격 112.8 N·m (3.0 N·m 제한 1.2 × 1:5 × 0.94 × 50 % × 50 × 0.8)."""
    from orchard_rover.cycloid_check import rated_torque_nm

    g = gas_spring_balance(p)
    assert g["worst_actuator_demand"] <= rated_torque_nm(p)
    assert g["balance_torque_horizontal"] > 0               # 팔을 들어 올리는 방향


def test_gravity_torque_matches_arm_check(p: ShoulderParams) -> None:
    """밸런스 계산의 중력 토크 = arm_check 정적 토크 (수평 전개, 툴 3 kg)."""
    from orchard_rover.arm_check import joint_static_torques

    assert p.torque_static == pytest.approx(joint_static_torques()["J2_shoulder"], abs=0.1)


cq = pytest.importorskip("cadquery")


def test_disc_is_valid_solid(p: ShoulderParams) -> None:
    from orchard_rover.shoulder_joint import make_cycloid_disc

    c = p.cyc
    d = make_cycloid_disc(c).val()
    assert d.isValid()
    holes = (c.d_cam_bearing ** 2 + c.n_out_pins * c.d_out_hole ** 2 + c.n_light_holes * c.d_light_hole ** 2)
    expected = math.pi / 4 * (c.disc_od ** 2 - holes) * c.disc_t      # 원판 − 구멍 (치형 골만큼 CAD 가 작음)
    assert 0.9 * expected < d.Volume() < 1.0 * expected


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_disc_lightening_holes(name: str) -> None:
    """경량 구멍: 출력 홀 사이 위상이라 2번 디스크를 돌려도 같은 자리, 출력 홀·치형 뿌리·보어 웨브와 떨어짐,
    CAD 체적이 구멍 체적만큼 줄어듦."""
    import dataclasses

    from orchard_rover.shoulder_joint import make_cycloid_disc

    c = _params(name).cyc
    assert c.n_light_holes == c.n_out_pins
    assert math.remainder(c.disc2_phase, 360.0 / c.n_light_holes) == pytest.approx(0.0, abs=1e-9)
    assert c.r_root - (c.r_light_pcd + c.d_light_hole / 2) >= 8.0                 # 림 (뿌리 ~ 구멍)
    half = math.radians(c.light_hole_phase)
    dist = math.sqrt(c.r_out_pcd ** 2 + c.r_light_pcd ** 2 - 2 * c.r_out_pcd * c.r_light_pcd * math.cos(half))
    assert dist - c.d_light_hole / 2 - c.d_out_hole / 2 >= 6.0                    # 출력 홀 리가먼트
    assert c.r_light_pcd - c.d_light_hole / 2 > c.r_out_pcd                       # 보어 ~ 출력 홀 웨브는 그대로
    full = make_cycloid_disc(dataclasses.replace(c, n_light_holes=0)).val().Volume()
    lit = make_cycloid_disc(c).val().Volume()
    assert full - lit == pytest.approx(c.n_light_holes * math.pi / 4 * c.d_light_hole ** 2 * c.disc_t, rel=1e-3)


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_ring_housing_stepped_above_pockets(name: str) -> None:
    """링 하우징: 어댑터 면 외경 = adapter_radius 그대로, 포켓 위 천장 ≥ 3 이후는 시트 벽 housing_t 만 남김."""
    from orchard_rover.shoulder_joint import RING_CEIL_T, adapter_radius, make_ring_housing

    p = _params(name)
    c = p.cyc
    ring = make_ring_housing(c, p).val()
    assert ring.isValid()
    assert ring.BoundingBox().xmax == pytest.approx(adapter_radius(p), abs=1e-3)
    assert RING_CEIL_T >= 3.0
    z_step = c.cavity_len + 0.2 + RING_CEIL_T
    assert z_step >= c.cavity_len + p.out_lift                                    # 외륜 립은 전폭 구간 안
    top = ring.BoundingBox().zmax
    upper = ring.intersect(_cyl_solid(adapter_radius(p) + 1, z_step + 0.01, top))
    assert upper.BoundingBox().xmax == pytest.approx(p.output_bearing[1] / 2 + c.housing_t, abs=1e-3)


def _cyl_solid(r: float, z0: float, z1: float):
    return cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(0, 0, z0))


def test_disc2_phase_aligns_lobes_and_output_holes() -> None:
    """2번 디스크 회전각: 로브 반 피치 위상 + 출력 홀 피치 배수 (J2 90°, J3 180°)."""
    from orchard_rover.shoulder_joint import elbow_params

    for c, expected in ((ShoulderParams().cyc, 90.0), (elbow_params().cyc, 180.0)):
        a, lobe = c.disc2_phase, 360.0 / c.ratio
        assert a == pytest.approx(expected)
        assert math.remainder(a, 360.0 / c.n_out_pins) == pytest.approx(0.0, abs=1e-9)
        assert abs(math.remainder(a, lobe)) == pytest.approx(lobe / 2)


def test_cam_bore_on_motor_axis(p: ShoulderParams) -> None:
    """캠 보어 중심 = 모터 축(원점), 두 로브는 ±e."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface

    from orchard_rover.shoulder_joint import make_eccentric_cam

    cam = make_eccentric_cam(p.cyc, p.motor_shaft_d).val()
    cyls = []
    for f in cam.Faces():
        if f.geomType() == "CYLINDER":
            c = BRepAdaptor_Surface(f.wrapped).Cylinder()
            cyls.append((c.Radius(), c.Location().X(), c.Location().Y()))
    bore = [(x, y) for r, x, y in cyls if r < 5]
    lobes = sorted(x for r, x, y in cyls if r == pytest.approx(7.5))    # 저널 Ø15 (반경 7.5)
    assert bore and all(math.hypot(x, y) < 1e-6 for x, y in bore)
    assert lobes == pytest.approx([-p.cyc.ecc, p.cyc.ecc])


def test_elbow_params_valid() -> None:
    """J3: 1:45, 핀 간격 확보, 출력 홀이 디스크 안쪽."""
    from orchard_rover.shoulder_joint import elbow_params

    p3 = elbow_params()
    c = p3.cyc
    assert c.ratio == 45 and c.pin_gap >= c.r_pin
    assert c.r_out_pcd + c.d_out_hole / 2 < c.disc_od / 2 - 8
    # 실사용 출력 ≥ 필요 토크 ×1.5
    assert p3.motor_holding * 0.5 * c.ratio * 0.8 >= p3.torque_static * 1.5


def test_j1_reducer_is_j3_reducer_with_long_motor() -> None:
    """J1 (2026-11-06 결정 3A): 감속부·적층은 J3 와 같고 모터만 57×113, 전단·가스 스프링 없음."""
    from orchard_rover.shoulder_joint import elbow_params, j1_params, joint_stack_length, reducer_stack

    p1, p3 = j1_params(), elbow_params()
    assert p1.cyc == p3.cyc and p1.cyc.ratio == 45
    assert reducer_stack(p1) == reducer_stack(p3) and joint_stack_length(p1) == joint_stack_length(p3)
    assert p1.motor_len == 113.0 and p1.prestage is None and not p1.has_gas_spring and p1.motor_holding == 3.0


def test_j1_drive_hangs_below_crossmembers() -> None:
    """J1 구동부 높이: 링 하우징이 크로스멤버 사이를 못 지나므로 그 아래, 출력축은 크로스멤버 사이·베이스판 구멍 통과,
    회전하는 출력축 플랜지와 크로스멤버 간극, 스탠드오프는 링 하우징 밖, 모터 끝은 하단 레일 위. J2 축 높이 958 유지."""
    from orchard_rover.base_joint import BaseJointParams, j1_drive_z, z_rail_top
    from orchard_rover.rocker_bogie_params import SuspensionParams
    from orchard_rover.shoulder_joint import adapter_radius, j1_params

    b, p, p1 = BaseJointParams(), SuspensionParams(), j1_params()
    z = j1_drive_z(b, p, p1)
    gap_half = b.crossmember_dx - p.frame_profile / 2              # 크로스멤버 안쪽 면 X ±40
    assert adapter_radius(p1) > gap_half                           # 링 하우징 Ø151 은 사이를 못 지남
    assert z["shaft_flange_top"] < z["crossmember_bottom"]
    assert b.out_shaft_d / 2 < gap_half and b.out_shaft_d < b.plate_bore_d
    assert b.out_flange_d / 2 >= p1.flange_bolt_pcd / 2 + 6.0     # 캡 M6 + 카운터보어 자리
    assert math.hypot(*b.standoff_xy) - b.standoff_d / 2 > adapter_radius(p1)
    assert z["motor_bottom"] > p.z_frame_low_rail + p.frame_profile / 2
    assert z_rail_top(p) + b.plate_t - 4 + b.bearing[2] + 2 + b.turret_t + b.shoulder_rise == pytest.approx(958.0)


def test_arm_assembly_axes() -> None:
    """J2 축 원점, J3 축 X=500, 전완 끝 X≈950, 부품 수 > 20."""
    from orchard_rover.arm_assembly import UPPER_LEN, FORE_LEN, build_arm

    asm = build_arm()
    comp = asm.toCompound()
    assert len(comp.Solids()) > 20
    bb = comp.BoundingBox()
    assert bb.xmax == pytest.approx(UPPER_LEN + FORE_LEN + 100, abs=5)   # ISO 플랜지 면
    names = {ch.name for ch in asm.children}
    assert {"J2_output_flange", "J3_output_flange", "upper_plate_J2", "upper_plate_J3",
            "j4_housing", "forearm_tube", "j5_yoke", "wrist_block", "j6_gear", "iso_flange"} <= names


def test_arm_mating_faces_flush() -> None:
    """체결면 밀착: J2·J3 출력 플랜지↔상완 측판 +Y 면, 전완판 = J3 어댑터 자리 (Y 간격 0)."""
    from orchard_rover.arm_assembly import build_arm
    from orchard_rover.shoulder_joint import ADAPTER_T, elbow_params, joint_stack_length

    asm = build_arm()
    bb = {ch.name: ch.obj.val().BoundingBox() for ch in asm.children}
    assert bb["upper_plate_J2"].ymax == pytest.approx(bb["J2_output_flange"].ymin, abs=1e-6)
    assert bb["upper_plate_J3"].ymax == pytest.approx(bb["J3_output_flange"].ymin, abs=1e-6)
    y_j3_face = bb["upper_plate_J3"].ymax + joint_stack_length(elbow_params())
    assert bb["fore_plate_J3"].ymax == pytest.approx(y_j3_face, abs=1e-6)
    assert bb["fore_plate_J3"].ymin == pytest.approx(y_j3_face - ADAPTER_T, abs=1e-6)
    assert "J3_adapter" not in bb and "J2_adapter" in bb
    # 레일은 측판 +Y 면에 밀착
    assert bb["upper_rail_0"].ymin == pytest.approx(bb["upper_plate_J2"].ymax, abs=1e-6)


def test_rails_clear_ring_housings() -> None:
    """레일 안쪽 모서리가 J2·J3 링 하우징 외경 밖 (≥ 2 mm)."""
    from orchard_rover.arm_assembly import RAIL_GAP, UPPER_LEN, build_arm
    from orchard_rover.shoulder_joint import adapter_radius, elbow_params

    bb = {ch.name: ch.obj.val().BoundingBox() for ch in build_arm().children}
    rail = bb["upper_rail_0"]
    z_in = RAIL_GAP / 2
    assert math.hypot(rail.xmin, z_in) >= adapter_radius(ShoulderParams()) + 2
    assert math.hypot(UPPER_LEN - rail.xmax, z_in) >= adapter_radius(elbow_params()) + 2
    # J2 케이블 드럼 (번들 외곽 r≈100) 회피: 레일 J2 쪽 끝 X ≥ 105 (2026-11-07)
    for name in ("upper_rail_0", "upper_rail_1"):
        assert bb[name].xmin >= 105.0 - 1e-6, name


def test_bracket_replaces_j2_adapter_and_spring_anchors() -> None:
    """전체 로봇: J1 브라켓이 J2 어댑터 자리 (팔 Y −10..0), 가스 스프링 아이가 두 앵커 핀에 걸림."""
    from orchard_rover.base_joint import build_full_robot
    from orchard_rover.shoulder_joint import ADAPTER_T

    full, info = build_full_robot(0.0, phase=2)        # 팔은 2차 보관 (2026-11-19 범위 변경)
    shapes = {}

    def walk(a, loc):
        for ch in a.children:
            l = loc * ch.loc if ch.loc is not None else loc
            if ch.obj is not None:
                shp = ch.obj.val() if isinstance(ch.obj, cq.Workplane) else ch.obj
                shapes[ch.name] = shp.moved(l)
            walk(ch, l)

    walk(full, cq.Location())
    assert "J2_adapter" not in shapes
    br = shapes["shoulder_bracket"].BoundingBox()
    assert br.ymin == pytest.approx(-ADAPTER_T, abs=1e-6)
    assert shapes["shoulder_bracket"].intersect(shapes["J2_motor"]).Volume() < 1.0
    spring = shapes["gas_spring"]
    for anchor in ("gs_clevis", "gs_anchor_arm"):
        assert spring.intersect(shapes[anchor]).Volume() < 1.0
        assert spring.distance(shapes[anchor]) < 0.2            # 핀 Ø8 ↔ 아이 구멍 Ø8.2
    # 베이스 앵커는 J2 축 아래 (압축 스프링이 팔을 들어 올림)
    assert shapes["gs_clevis"].BoundingBox().zmax < info["z_j2_axis"] - 100


def test_arm_excludes_joint_placeholders() -> None:
    """조인트 단독 시각화용 임시 상완판·가스 스프링은 팔 조립에 들어가지 않는다."""
    from orchard_rover.arm_assembly import JOINT_PLACEHOLDERS, build_arm

    names = {ch.name for ch in build_arm().children}
    assert not {f"{j}_{n}" for j in ("J2", "J3") for n in JOINT_PLACEHOLDERS} & names


def test_full_robot_integration() -> None:
    """J1 위치가 차동 바 스윙 영역 밖, J2 축 높이 ≈ 950, 전체 조립 생성."""
    from orchard_rover.base_joint import BaseJointParams, build_full_robot
    from orchard_rover.rocker_bogie_params import SuspensionParams

    b, p = BaseJointParams(), SuspensionParams()
    swing_half = p.derived["diff_bar_half_len"] * math.sin(math.radians(25)) + 40
    assert b.x_mount - b.plate_x / 2 > p.derived["x_diff_pivot"] + swing_half
    full, info = build_full_robot(0.0, phase=2)
    assert 930 <= info["z_j2_axis"] <= 980
    assert len(full.toCompound().Solids()) > 60
    # 1차 (기본) 조립에는 J1·팔이 없다
    full1, info1 = build_full_robot(0.0)
    assert info1["phase"] == 1 and {c.name for c in full1.children} == {"rover", "deck", "weeder"}


def test_cable_routing_constraints() -> None:
    """감김 각도 15~330° 유지, 롤 구간 꼬임 길이 ≥ 200 mm/180°, 번들이 Ø20 주름관에 들어감, J3 한계 동기."""
    from orchard_rover.arm_workspace import LIMITS
    from orchard_rover.cable_routing import CAMERA, TOOL, TRUNK, bundle_od, define_routes

    routes = {r.name: r for r in define_routes()}
    for r in routes.values():
        a = r.analyse()                       # wrap 범위 벗어나면 ValueError
        if r.kind == "roll":
            assert a["cable_len"] >= 200.0 * max(abs(x) for x in r.range_deg) / 180.0
    assert bundle_od(TRUNK + TOOL + CAMERA) < 20.0 * 0.7     # 주름관 내경의 70% 충전율 이하
    assert routes["J3_elbow"].range_deg == LIMITS["J3"]


# ---------------------------------------------------------------------------
# D3: 캠·베어링 치수, 모터 축 체결
# ---------------------------------------------------------------------------
def _radii(shape) -> set:
    from OCP.BRepAdaptor import BRepAdaptor_Surface

    return {round(BRepAdaptor_Surface(f.wrapped).Cylinder().Radius(), 3)
            for f in shape.Faces() if f.geomType() == "CYLINDER"}


def _params(name: str) -> ShoulderParams:
    from orchard_rover.shoulder_joint import elbow_params

    return ShoulderParams() if name == "J2" else elbow_params()


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d3_cam_bearing_is_real_part(name: str) -> None:
    """저널 Ø15 (Q3, 이전 모델은 반경 15 = Ø30). J2 는 6202 15×35×11 (L10, 2026-11-06), J3 는 6002 15×32×9.
    디스크 두께 = 베어링 폭, CAD 치수 = 베어링 규격."""
    from orchard_rover.shoulder_joint import BRG_6002, BRG_6202, make_cam_bearings, make_eccentric_cam

    p = _params(name)
    c = p.cyc
    b = {"J2": BRG_6202, "J3": BRG_6002}[name]
    assert c.cam_brg is b
    assert (BRG_6002.d, BRG_6002.D, BRG_6002.B) == (15.0, 32.0, 9.0)
    assert (BRG_6202.d, BRG_6202.D, BRG_6202.B) == (15.0, 35.0, 11.0)
    assert (c.d_cam_journal, c.d_cam_bearing, c.w_cam_bearing) == (b.d, b.D, b.B)
    assert c.disc_t == c.w_cam_bearing
    assert 7.5 in _radii(make_eccentric_cam(c, p.motor_shaft_d).val())
    brg = make_cam_bearings(c).val()
    assert 7.5 in _radii(brg)
    assert brg.Solids()[0].BoundingBox().zlen == pytest.approx(b.B)
    assert brg.BoundingBox().zlen == pytest.approx(2 * b.B + c.disc_gap)


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d3_motor_shaft_fixing_valid(name: str) -> None:
    """모터 축은 캠 전 길이에 닿지 않음 → 대체 체결: 보어 물림 ≥ 2d, 접착 토크 ≥ 홀딩 토크 ×2."""
    from orchard_rover.cycloid_check import evaluate, peak_torque_nm
    from orchard_rover.shoulder_joint import CAM_LOW_Z, MOTOR_SHAFT_L, reducer_stack

    p = _params(name)
    st = reducer_stack(p)
    assert st["cam"][0] == CAM_LOW_Z < st["support_a"][0]
    assert MOTOR_SHAFT_L - CAM_LOW_Z >= 2 * p.motor_shaft_d
    assert st["cam_bearing_1"][0] < MOTOR_SHAFT_L           # 축 끝이 1번 로브 안까지
    assert evaluate(p, peak_torque_nm(p))["SF_shaft_bond"] >= 2.0


def test_j2_prestage_input_train() -> None:
    """J2 입력 열: 모터 Ø10 축 = 유성 입력, 기어 축 끝 ~ 스터브 사이 끝판, 스터브가 예전 모터 축 자리 (Z ~21) 를
    그대로 차지 (캠 보어·물림 불변), 슬리브가 캐리어 립·캠 하단 아래에서 끝남, 모터 ~ 어댑터판이 축 방향으로 이어짐."""
    from orchard_rover.shoulder_joint import (CAM_LOW_Z, CARRIER_Z0, MOTOR_BOSS_H, MOTOR_SHAFT_L, SLEEVE_END_T,
                                              SLEEVE_TOP_Z, motor_face_z, reducer_stack)

    p = ShoulderParams()
    g, st = p.prestage, reducer_stack(p)
    assert g.motor_shaft[0] == 10.0                         # 23HS45-4204S 축 Ø10 (oyostepper goods-88)
    assert SLEEVE_TOP_Z - st["gear_shaft"][1] >= SLEEVE_END_T - 1e-9
    assert st["sleeve"][1] == SLEEVE_TOP_Z < MOTOR_BOSS_H + CARRIER_Z0 and SLEEVE_TOP_Z < CAM_LOW_Z
    assert st["motor_shaft"] == (0.0, MOTOR_SHAFT_L)
    assert st["gearbox"][1] == st["prestage_adapter"][0] and st["prestage_adapter"][1] == 0.0
    assert motor_face_z(p) == pytest.approx(st["gearbox"][0])
    j = _joint("J2")
    assert j["motor"].BoundingBox().zmax == pytest.approx(motor_face_z(p) + g.motor_shaft[1], abs=1e-4)
    sl = j["input_sleeve"].BoundingBox()
    assert (sl.zmin, sl.zmax) == pytest.approx((st["sleeve"][0], MOTOR_SHAFT_L), abs=1e-4)
    assert j["prestage_gearbox"].distance(j["prestage_adapter"]) < 0.01
    assert j["prestage_adapter"].distance(j["adapter"]) < 0.01
    assert "prestage_gearbox" not in _joint("J3")


# ---------------------------------------------------------------------------
# D4: 적층·간섭·조립 가능성
# ---------------------------------------------------------------------------
_JOINTS = {}


def _joint(name: str) -> dict:
    """조인트 부품 형상 (조립 위치). 임시 부품 제외. 테스트 사이 재사용."""
    from orchard_rover.shoulder_joint import build

    if name not in _JOINTS:
        asm, _ = build(_params(name))
        _JOINTS[name] = {ch.name: (ch.obj.val() if isinstance(ch.obj, cq.Workplane) else ch.obj)
                         for ch in asm.children if ch.name not in ("upper_arm_plate", "gas_spring")}
    return _JOINTS[name]


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d4_zero_interference(name: str) -> None:
    """감속기 전 부품 쌍 간섭 0 (수치 오차 10⁻³ mm³ 이하)."""
    from itertools import combinations

    shapes = _joint(name)
    assert all(s.isValid() for s in shapes.values())
    hits = [(a, b, shapes[a].intersect(shapes[b]).Volume()) for a, b in combinations(shapes, 2)]
    assert [h for h in hits if h[2] > 1e-3] == []


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d4_stack_sums(name: str) -> None:
    """적층표가 빈틈없이 이어지고 합계 = joint_stack_length. J2 는 6202 (디스크 9 → 11 ×2) 로 50 → 54 (2026-11-06,
    사용자 결정), J3 는 49 그대로. 팔 Y 위치는 이 값에서 계산된다 (arm_assembly.upper_plate_y)."""
    from orchard_rover.shoulder_joint import ADAPTER_T, joint_stack_length, reducer_stack

    p = _params(name)
    c, st = p.cyc, reducer_stack(p)
    # 입력축 열 (캐리어 립 → 포켓 바닥)
    chain = ["support_a", "spacer_a", "cam_bearing_1", "rib", "cam_bearing_2", "spacer_b", "support_b", "pocket_float"]
    for a, b in zip(chain, chain[1:]):
        assert st[a][1] == pytest.approx(st[b][0])
    # 하우징 열 (모터 전면 → 플랜지 상면)
    outer = ["adapter", "ring_pin", "ring_lip", "output_bearing", "flange_cap"]
    for a, b in zip(outer, outer[1:]):
        assert st[a][1] == pytest.approx(st[b][0])
    assert st["flange_cap"][1] == pytest.approx(joint_stack_length(p))
    assert joint_stack_length(p) == {"J2": 54.0, "J3": 49.0}[name]
    assert ADAPTER_T + c.end_gap + 2 * c.disc_t + c.disc_gap + c.end_gap == pytest.approx(st["ring_pin"][1])
    # 표 ↔ CAD
    s = _joint(name)
    for part, seg in (("disc1", "disc_1"), ("disc2", "disc_2"), ("cam_support_a", "support_a"),
                      ("cam_support_b", "support_b"), ("output_bearing", "output_bearing"),
                      ("ring_input_carrier", "input_carrier"), ("cam", "cam")):
        bb = s[part].BoundingBox()
        assert (bb.zmin, bb.zmax) == pytest.approx(st[seg], abs=1e-4), part
    assert s["output_flange"].BoundingBox().zmax == pytest.approx(joint_stack_length(p), abs=1e-4)
    pins = s["ring_pins"].BoundingBox()
    assert (pins.zmin, pins.zmax) == pytest.approx(st["ring_pin"], abs=1e-4)


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d4_input_shaft_supported_both_ends(name: str) -> None:
    """입력축 양단이 베어링에 얹힘: A 는 캐리어, B 는 출력 플랜지 포켓, 스팬이 디스크 양쪽."""
    from orchard_rover.shoulder_joint import ADAPTER_BORE_D, CARRIER_Z0, SUPPORT_LOC_FLOAT, reducer_stack

    p = _params(name)
    st, s = reducer_stack(p), p.support_bearing
    assert (s.d, s.D, s.B) == (12.0, 24.0, 6.0)
    assert st["support_a"][1] <= st["disc_1"][0] and st["support_b"][0] >= st["disc_2"][1]
    cam = st["cam"]
    # A: 허브가 내륜 전폭, B: 저널 끝은 내륜 폭의 0.2 안쪽 (포켓 바닥과 간극)
    assert cam[0] <= st["support_a"][0]
    assert cam[1] == pytest.approx(st["support_b"][1] - 0.2)
    assert CARRIER_Z0 < st["support_a"][0] and st["support_a"][1] <= st["input_carrier"][1]
    assert s.D < ADAPTER_BORE_D
    # B 포켓 바닥이 외륜을 축방향으로 잡고 유격 0.2, 플랜지 캡을 뚫지 않음
    assert st["pocket_float"][1] - st["support_b"][1] == pytest.approx(SUPPORT_LOC_FLOAT)
    assert st["pocket_float"][1] < st["output_bearing"][1]
    j = _joint(name)
    assert j["cam_support_a"].distance(j["ring_input_carrier"]) < 0.01
    assert j["cam_support_b"].distance(j["output_flange"]) < 0.01
    assert j["cam_support_b"].distance(j["output_flange_collar"]) > 0.4    # 시트가 칼라에 걸치지 않음


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d4_ring_pin_retention(name: str) -> None:
    """링 핀: 포켓 깊이 > 핀 길이, 어댑터 면이 막음, 물림 > 180°, 힘 방향이 포켓 입구 안, 디스크와 간극."""
    from orchard_rover.shoulder_joint import ADAPTER_T, reducer_stack

    p = _params(name)
    c, st = p.cyc, reducer_stack(p)
    assert c.ring_pin_l == pytest.approx(c.cavity_len) == {"J2": 24.0, "J3": 20.0}[name]
    pins = _joint(name)["ring_pins"].BoundingBox()
    assert pins.zlen == pytest.approx(c.ring_pin_l)
    assert st["ring_pin"][0] == ADAPTER_T
    assert c.r_ring_bore < c.r_pin_circle                               # 포켓 중심이 보어 밖 → 180° 넘게 감쌈
    mouth = math.degrees(math.acos((c.r_pin_circle - c.r_ring_bore) / c.r_pin))
    assert mouth < 90.0
    K = c.ecc * c.pins / c.r_pin_circle
    assert math.degrees(math.asin(K)) < mouth                           # 최대 압력각 = asin K
    assert c.r_ring_bore - (c.r_pin_circle - c.r_pin + 2 * c.ecc) >= 0.25   # 디스크 최외곽 간극
    assert c.pin_gap > c.r_pin                                          # 핀 사이 벽


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d4_output_pins_seat_in_journal(name: str) -> None:
    """출력 핀: 베어링 내경 안 저널에 ≥ 1.5d 박힘 (Al 플랜지), 저널 벽 ≥ 1.5, 양 디스크 전폭 관통,
    어댑터에 안 닿음, 막힘 구멍 위 캡 ≥ 3 남음."""
    from orchard_rover.shoulder_joint import ADAPTER_T, reducer_stack

    p = _params(name)
    c, st = p.cyc, reducer_stack(p)
    assert c.r_out_pcd + c.d_out_pin / 2 + 1.5 <= p.output_bearing[0] / 2
    z_pin_top = st["collar"][0] + p.out_lift + p.out_pin_seat
    z_pin_low = z_pin_top - p.out_pin_l
    assert (p.out_pin_l, p.out_pin_seat) == {"J2": (40.0, 13.1), "J3": (35.0, 12.1)}[name]
    assert z_pin_top - st["output_bearing"][0] >= 1.5 * c.d_out_pin
    assert ADAPTER_T < z_pin_low <= st["disc_1"][0]
    assert c.r_out_pcd - c.d_out_hole / 2 >= c.d_cam_bearing / 2 + 3.0   # 캠 베어링 시트와 출력 홀 사이 벽
    assert st["flange_cap"][1] - (z_pin_top + 0.4) >= 3.0
    pins = _joint(name)["output_flange_pins"].BoundingBox()
    assert (pins.zmin, pins.zmax) == pytest.approx((z_pin_low, z_pin_top), abs=1e-4)


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d4_assembly_order_feasible(name: str) -> None:
    """docs/reducer-design.md 조립 순서의 기하 조건: 끼워 넣는 부품이 지나가는 길이 막히지 않음."""
    from orchard_rover.shoulder_joint import (ADAPTER_BORE_D, MOTOR_BOSS_D, RIB_D, SPACER_D_SUPPORT,
                                              collar_radius, lip_radius, ring_bolt_pcd)

    p = _params(name)
    c, s, o = p.cyc, p.support_bearing, p.out_bearing_spec
    # 1) 캠 베어링 (J2 6202, J3 6002) 이 허브·저널 쪽에서 로브까지 통과 (양 끝에서 하나씩)
    cb = c.cam_brg
    assert s.d / 2 + c.ecc <= cb.d / 2
    # 2) 리브·스페이서는 캠 베어링 내륜 면만, 지지 베어링 내륜 면만 누름 (6202 어깨값은 추정)
    assert cb.da_min <= RIB_D <= cb.da_max
    assert s.da_min <= SPACER_D_SUPPORT <= s.da_max
    # 3) 스페이서 B 가 칼라 구멍을 통과 (편심 포함)
    assert RIB_D / 2 + c.ecc < s.D / 2 + 0.5
    # 4) 출력 칼라는 내륜 어깨만, 링 립은 외륜 어깨만 받고 서로 간극
    assert o.da_min / 2 <= collar_radius(p) <= o.da_max / 2
    assert o.D2 / 2 <= lip_radius(p) <= o.Da_max / 2
    assert lip_radius(p) - collar_radius(p) >= 2.0
    # 5) 어댑터 보어로 캐리어·모터 보스가 들어감, 링 볼트가 핀 포켓과 외벽 사이
    assert MOTOR_BOSS_D < ADAPTER_BORE_D
    r_b = ring_bolt_pcd(c) / 2
    assert c.r_pin_circle + c.r_pin + 2.1 + 0.5 < r_b < c.r_pin_circle + c.r_pin + c.housing_t - 2.1 - 0.5


@pytest.mark.parametrize("name", ["J2", "J3"])
def test_d4_mesh_clear_over_rotation(name: str) -> None:
    """입력 회전 전 구간: 링 핀 ↔ 치형 간극 ≥ 0, 실제로 맞물림 (등거리 수정 안에서 떠 있지 않음)."""
    import numpy as np

    from orchard_rover.shoulder_joint import cycloid_profile

    c = _params(name).cyc
    prof = np.array(cycloid_profile(c, 2400))
    pins = np.array([[c.r_pin_circle * math.cos(2 * math.pi * k / c.pins),
                      c.r_pin_circle * math.sin(2 * math.pi * k / c.pins)] for k in range(c.pins)])
    gaps = []
    for psi in np.linspace(0, 2 * math.pi, 13)[:-1]:
        a = -psi / c.ratio                                     # 디스크 자전 (입력 반대 방향, 1/비)
        rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        pts = prof @ rot.T + np.array([c.ecc * math.cos(psi), c.ecc * math.sin(psi)])
        d = np.roll(pts, -1, axis=0) - pts
        for pc in pins:
            t = np.clip(((pc - pts) * d).sum(1) / (d * d).sum(1), 0, 1)
            gaps.append(np.linalg.norm(pts + t[:, None] * d - pc, axis=1).min() - c.r_pin)
    assert 0.0 <= min(gaps) <= c.profile_clearance + 0.005
