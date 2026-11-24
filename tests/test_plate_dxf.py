"""판재 DXF: 두께·구멍 수·구멍 위치가 조립 형상과 일치."""

from __future__ import annotations

import pytest

ezdxf = pytest.importorskip("ezdxf")
pytest.importorskip("cadquery")

from orchard_rover.plate_dxf import export  # noqa: E402


@pytest.fixture(scope="module")
def out(tmp_path_factory):
    d = tmp_path_factory.mktemp("dxf")
    export(d)
    return d


def _circles(path):
    msp = ezdxf.readfile(str(path)).modelspace()
    return {(round(e.dxf.center.x, 2), round(e.dxf.center.y, 2), round(2 * e.dxf.radius, 2))
            for e in msp.query("CIRCLE")}


def test_all_plates_exported(out) -> None:
    names = {p.stem for p in out.glob("*.dxf")}
    assert {"upper_plate_J2", "upper_plate_J3", "fore_plate_J3", "fore_offset_bracket", "shoulder_bracket",
            "shoulder_bracket_gusset", "j1_base_plate", "j1_turret", "j1_mount"} <= names


def test_flange_bolt_circles_on_joint_axes(out) -> None:
    """측판 플랜지 볼트가 관절 축 중심 PCD 위 (J2 Ø90 ×8 @0, J3 Ø76 ×6 @500)."""
    import math

    for name, cx, pcd, n in (("upper_plate_J2", 0.0, 90.0, 8), ("upper_plate_J3", 500.0, 76.0, 6)):
        bolts = [c for c in _circles(out / f"{name}.dxf") if c[2] == 6.6 and math.hypot(c[0] - cx, c[1]) < pcd / 2 + 1]
        assert len(bolts) == n
        assert all(math.hypot(x - cx, y) == pytest.approx(pcd / 2, abs=0.05) for x, y, _ in bolts)


def test_suspension_plate_dxf_holes(tmp_path) -> None:
    """서스펜션 판 DXF (export_all 과 같은 방식): C1 스탠드오프 Ø10.2 ×2, 차동 바 테이퍼 후 구멍 위치."""
    import cadquery as cq

    from orchard_rover.rocker_bogie_cad import (box_rear_standoff_points, box_standoff_points, fork_standoff_points,
                                                make_diff_bar, make_front_fork, make_rocker_box_plate, make_rocker_plate)
    from orchard_rover.rocker_bogie_params import SuspensionParams

    p = SuspensionParams()
    fork = list(fork_standoff_points(p))
    # M1 두 판 상자: 포크 2 + 전방 암 3, P2 (2026-11-08): 후방 암 2
    box = fork + list(box_standoff_points(p)) + list(box_rear_standoff_points(p))
    for name, maker, pts in (("rocker_plate", make_rocker_plate, box), ("front_fork", make_front_fork, fork),
                             ("rocker_box_plate", make_rocker_box_plate, box)):
        expect = {(round(x, 2), round(z, 2)) for x, z in pts}
        flat = maker(p).rotate((0, 0, 0), (1, 0, 0), -90)
        path = tmp_path / f"{name}.dxf"
        cq.exporters.exportDXF(cq.Workplane("XY").add(flat.val()).section(p.plate_t / 2), str(path))
        got = {(x, y) for x, y, d in _circles(path) if d == 10.2}
        assert len(got) == len(pts), name
        assert all(any(abs(a - c) < 0.02 and abs(b - e) < 0.02 for c, e in expect) for a, b in got)

    path = tmp_path / "diff_bar.dxf"
    cq.exporters.exportDXF(make_diff_bar(p).section(0.0), str(path))
    half = p.derived["diff_bar_half_len"]
    cs = _circles(path)
    assert (0.0, 0.0, 34.0) in cs
    assert {(0.0, half, p.diff_eye_d), (0.0, -half, p.diff_eye_d)} <= cs     # GE8E 자리
    assert sum(1 for c in cs if c[2] == 3.3) == 4


def test_bracket_motor_pattern_at_j2_axis(out) -> None:
    """J1 브라켓: 모터 보스 Ø40 + NEMA23 M5 ×4 가 J2 축 높이 200 중심."""
    cs = _circles(out / "shoulder_bracket.dxf")
    assert (0.0, 200.0, 40.0) in cs
    assert {(sx * 23.57, 200 + sz * 23.57, 5.2) for sx in (1, -1) for sz in (1, -1)} <= cs


def _hole_is_clear(shape, x: float, y: float, z: float, r: float) -> bool:
    """구멍 중심은 비어 있고, 구멍 둘레 바깥 1 mm는 전부 재료여야 한다 (판 가장자리·창에 물리지 않음)."""
    import math

    import cadquery as cq

    if shape.isInside(cq.Vector(x, y, z)):
        return False
    ring = [(x + (r + 1) * math.cos(math.radians(a)), z + (r + 1) * math.sin(math.radians(a))) for a in range(0, 360, 30)]
    return all(shape.isInside(cq.Vector(px, y, pz)) for px, pz in ring)


def test_ring_bolt_holes_in_adapter_plates() -> None:
    """J1 브라켓과 전완판에 링 하우징 M5 ×8 관통 구멍이 재료 안쪽에 온전히 있다."""
    from orchard_rover.arm_assembly import (RING_BOLT_CLEAR_D, UPPER_LEN, make_forearm, ring_bolt_points,
                                            upper_plate_y, PLATE_T)
    from orchard_rover.base_joint import BaseJointParams, make_shoulder_bracket
    from orchard_rover.shoulder_joint import ADAPTER_T, ShoulderParams, elbow_params, joint_stack_length

    p2, p3, b = ShoulderParams(), elbow_params(), BaseJointParams()
    r = RING_BOLT_CLEAR_D / 2
    bracket = make_shoulder_bracket(b, p2).val()
    points = ring_bolt_points(p2, 0.0, b.shoulder_rise)
    assert len(points) == 8
    for x, z in points:
        assert _hole_is_clear(bracket, x, -b.bracket_t / 2, z, r), (x, z)
    y_face = upper_plate_y(p2) + PLATE_T + joint_stack_length(p3)
    plate = make_forearm(p3, y_face)["fore_plate_J3"][0].val()
    for x, z in ring_bolt_points(p3, UPPER_LEN, 0.0):
        assert _hole_is_clear(plate, x, y_face - ADAPTER_T / 2, z, r), (x, z)


def test_j1_mount_plate_holes() -> None:
    """J1 감속기 마운트판 (XY 판, 2026-11-06): 링 하우징 M5 ×8·스탠드오프 M5 ×4 관통 구멍이 재료 안쪽, NEMA23 보어 Ø40."""
    import math

    import cadquery as cq

    from orchard_rover.arm_assembly import RING_BOLT_CLEAR_D
    from orchard_rover.base_joint import BaseJointParams, make_j1_mount, standoff_points
    from orchard_rover.shoulder_joint import ADAPTER_T, RING_BOLT_N, _polar, j1_params, ring_bolt_pcd

    b, p1 = BaseJointParams(), j1_params()
    plate = make_j1_mount(b, p1).val()
    zm = ADAPTER_T / 2
    holes = [(pt, RING_BOLT_CLEAR_D / 2) for pt in _polar(ring_bolt_pcd(p1.cyc) / 2, RING_BOLT_N, 11.25)]
    holes += [(pt, 2.75) for pt in standoff_points(b)]
    for (x, y), r in holes:
        assert not plate.isInside(cq.Vector(x, y, zm)), (x, y)
        ring = [(x + (r + 1) * math.cos(math.radians(a)), y + (r + 1) * math.sin(math.radians(a))) for a in range(0, 360, 30)]
        assert all(plate.isInside(cq.Vector(px, py, zm)) for px, py in ring), (x, y)
    assert not plate.isInside(cq.Vector(19.0, 0.0, zm))


def test_j1_mount_dxf_holes(out) -> None:
    """J1 마운트판 DXF (2026-11-06): 180×150, 보어 Ø40 + NEMA23 Ø5.2 ×4 + 링 M5 Ø5.5 ×8 @PCD + 스탠드오프 Ø5.5 ×4."""
    import math

    from orchard_rover.base_joint import BaseJointParams, standoff_points
    from orchard_rover.shoulder_joint import NEMA23_HOLES, RING_BOLT_N, j1_params, ring_bolt_pcd

    b = BaseJointParams()
    cs = _circles(out / "j1_mount.dxf")
    assert (0.0, 0.0, 40.0) in cs
    assert {(round(x, 2), round(y, 2), 5.2) for x, y in NEMA23_HOLES} <= cs
    assert {(round(x, 2), round(y, 2), 5.5) for x, y in standoff_points(b)} <= cs
    r_ring = ring_bolt_pcd(j1_params().cyc) / 2
    ring = [c for c in cs if c[2] == 5.5 and abs(math.hypot(c[0], c[1]) - r_ring) < 0.05]
    assert len(ring) == RING_BOLT_N
    assert len(cs) == 1 + 4 + RING_BOLT_N + 4
    import ezdxf as _e
    msp = _e.readfile(str(out / "j1_mount.dxf")).modelspace()
    xs = [p[0] for e in msp.query("LINE") for p in (e.dxf.start, e.dxf.end)]
    ys = [p[1] for e in msp.query("LINE") for p in (e.dxf.start, e.dxf.end)]
    assert max(xs) - min(xs) == pytest.approx(b.mount_x, abs=0.1)       # 외곽 직선 (모서리 R10 은 ARC)
    assert max(ys) - min(ys) == pytest.approx(b.mount_y, abs=0.1)
