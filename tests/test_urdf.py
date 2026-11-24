"""URDF/SRDF: 트리·관절 한계, 메시, 그리고 URDF 순기구학이 CAD 자세(place)와 일치."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

cq = pytest.importorskip("cadquery")

from orchard_rover.arm_pose_render import place, stage_of  # noqa: E402
from orchard_rover.motion_check import LIMITS, load_parts  # noqa: E402
from orchard_rover.transport_check import J2_ORIGIN  # noqa: E402
from orchard_rover.urdf_export import LINKS, PKG, VELOCITY, export, link_shapes  # noqa: E402
from orchard_rover.arm_check import JOINT_DRIVES  # noqa: E402


@pytest.fixture(scope="module")
def pkg(tmp_path_factory):
    out = tmp_path_factory.mktemp("urdf")
    export(out, visual_tol=2.0, collision_tol=4.0)
    return out / PKG


@pytest.fixture(scope="module")
def urdf(pkg):
    return ET.parse(pkg / "urdf" / "orchard_rover.urdf").getroot()


def _rot(axis, deg):
    a = np.asarray(axis, float)
    a /= np.linalg.norm(a)
    t = math.radians(deg)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


def fk(urdf, q):
    """링크별 (R, p[mm]) — base_link 기준, 관절각 q (deg)."""
    joints = {j.find("child").get("link"): j for j in urdf.findall("joint")}
    out = {"base_link": (np.eye(3), np.zeros(3))}

    def get(link):
        if link in out:
            return out[link]
        j = joints[link]
        R0, p0 = get(j.find("parent").get("link"))
        xyz = np.array([float(v) for v in j.find("origin").get("xyz").split()]) * 1000
        R = R0
        if j.get("type") == "revolute":
            axis = [float(v) for v in j.find("axis").get("xyz").split()]
            R = R0 @ _rot(axis, q.get(j.get("name"), 0.0))
        out[link] = (R, p0 + R0 @ xyz)
        return out[link]

    for link in joints:
        get(link)
    return out


def test_tree_and_limits(urdf) -> None:
    links = {e.get("name") for e in urdf.findall("link")}
    assert set(LINKS) | {"tool0"} == links
    rev = {j.get("name"): j for j in urdf.findall("joint") if j.get("type") == "revolute"}
    assert set(rev) == set(LIMITS)
    for name, (lo, hi) in LIMITS.items():
        lim = rev[name].find("limit")
        assert float(lim.get("lower")) == pytest.approx(math.radians(lo), abs=1e-6)
        assert float(lim.get("upper")) == pytest.approx(math.radians(hi), abs=1e-6)


def test_meshes_and_masses(pkg, urdf) -> None:
    for link in LINKS:
        for kind in ("visual", "collision"):
            f = pkg / "meshes" / kind / f"{link}.stl"
            assert f.stat().st_size > 1000, f
        mass = float(urdf.find(f"link[@name='{link}']/inertial/mass").get("value"))
        assert mass > 0.01
    assert (pkg / "meshes/collision/base_link.stl").stat().st_size < (pkg / "meshes/visual/base_link.stl").stat().st_size


@pytest.mark.parametrize("q", [
    {},
    {"J1": 35.0, "J2": 50.0, "J3": -90.0, "J4": 60.0, "J5": -70.0, "J6": 120.0},
    {"J1": -150.0, "J2": -20.0, "J3": 110.0, "J4": -170.0, "J5": 100.0, "J6": -45.0},
])
def test_fk_matches_cad_pose(urdf, q) -> None:
    """URDF 순기구학으로 옮긴 부품 질량중심 = CAD place() 자세의 질량중심 (0.01 mm)."""
    T = fk(urdf, q)
    org = np.array(J2_ORIGIN)
    by_link = {n: s for parts in link_shapes().values() for n, s in parts}
    link_of = {n: link for link, parts in link_shapes().items() for n, _ in parts}
    checked = 0
    for name, grp, shp in load_parts():
        if grp == "fixed" or name.startswith("J1:"):
            continue
        if name not in ("J2_output_flange", "J3_ring", "fore_plate_J3", "j4_housing", "forearm_tube",
                        "j5_motor", "wrist_block", "wrist_camera", "iso_flange"):
            continue
        expect = np.array(place(shp, stage_of(name), q).Center().toTuple()) + org
        R, p = T[link_of[name]]
        got = p + R @ np.array(by_link[name].Center().toTuple())
        assert np.allclose(got, expect, atol=0.01), (name, got, expect)
        checked += 1
    assert checked == 9


def test_velocity_limits_match_drives_and_s4() -> None:
    """URDF 속도 한계 = 구동부 사양, J2 단독 팁 속도 = S4 0.5 m/s 이내 (리치 1.05 m)."""
    assert VELOCITY == {j: float(d.speed_deg_s) for j, d in JOINT_DRIVES.items()}
    assert math.radians(VELOCITY["J2"]) * 1.05 <= 0.5


def test_srdf_group_and_poses(pkg) -> None:
    s = ET.parse(pkg / "srdf" / "orchard_rover.srdf").getroot()
    chain = s.find("group[@name='arm']/chain")
    assert (chain.get("base_link"), chain.get("tip_link")) == ("base_link", "tool0")
    poses = {g.get("name"): {j.get("name"): float(j.get("value")) for j in g} for g in s.findall("group_state")}
    assert set(poses) == {"home", "transport"}
    assert poses["transport"]["J3"] == pytest.approx(math.radians(-120))


def test_effort_matches_drive_capacity() -> None:
    """URDF effort = arm_check 용량 (24 V 레일, 소수 첫째 자리)."""
    from orchard_rover.urdf_export import EFFORT

    for j, d in JOINT_DRIVES.items():
        assert EFFORT[j] == pytest.approx(d.capacity(), abs=0.05), j


# --- 1차 (2026-11-19 범위 변경: 제초·운반·순찰, 팔 없음) ---
@pytest.fixture(scope="module")
def pkg1(tmp_path_factory):
    from orchard_rover.urdf_export import export_phase1

    out = tmp_path_factory.mktemp("urdf1")
    export_phase1(out, visual_tol=3.0, collision_tol=6.0)
    return out / PKG


@pytest.fixture(scope="module")
def urdf1(pkg1):
    return ET.parse(pkg1 / "urdf" / "orchard_rover.urdf").getroot()


def test_phase1_tree_is_rover_plus_weeder_slide(pkg1, urdf1) -> None:
    from orchard_rover import weeder as wd
    from orchard_rover.urdf_export import PHASE1_LINKS, SLIDE_JOINT

    assert {e.get("name") for e in urdf1.findall("link")} == set(PHASE1_LINKS)
    joints = urdf1.findall("joint")
    assert [(j.get("name"), j.get("type")) for j in joints] == [(SLIDE_JOINT, "prismatic")]
    j = joints[0]
    assert [float(v) for v in j.find("axis").get("xyz").split()] == [0.0, wd.P.side, 0.0]
    lim = j.find("limit")
    assert float(lim.get("lower")) == pytest.approx(wd.P.slide_min / 1000)
    assert float(lim.get("upper")) == pytest.approx(wd.P.slide_max / 1000)
    assert float(lim.get("velocity")) == pytest.approx(wd.P.slide_speed)
    for link in PHASE1_LINKS:
        for kind in ("visual", "collision"):
            assert (pkg1 / "meshes" / kind / f"{link}.stl").stat().st_size > 1000
    assert not (pkg1 / "srdf").exists()


@pytest.mark.parametrize("q_mm", [450.0, 700.0, 950.0])
def test_phase1_slide_fk_matches_cad(urdf1, q_mm) -> None:
    """관절 값 q (헤드 중심의 차체 옆면 거리) 에서 URDF 순기구학으로 옮긴 헤드 중심 = weeder.build_cad(slide=q) 의 헤드."""
    from orchard_rover import weeder as wd
    from orchard_rover.urdf_export import phase1_link_shapes

    j = urdf1.find("joint")
    o = np.array([float(v) for v in j.find("origin").get("xyz").split()]) * 1000
    axis = np.array([float(v) for v in j.find("axis").get("xyz").split()])
    head_local = dict(phase1_link_shapes()["weeder_head"])["weeder_head"].Center().toTuple()
    got = o + axis * q_mm + np.array(head_local)
    want = np.array(wd.build_cad(slide=q_mm)["weeder_head"].val().Center().toTuple())
    assert np.allclose(got, want, atol=0.01), (got, want)


def test_phase1_masses_follow_rollup(urdf1) -> None:
    from orchard_rover import enclosure as en
    from orchard_rover import weeder as wd

    m = {e.get("name"): float(e.find("inertial/mass").get("value")) for e in urdf1.findall("link")}
    moving = sum(pt.kg for pt in wd.parts() if pt.moves)
    assert m["weeder_head"] == pytest.approx(moving)
    assert m["base_link"] + m["weeder_head"] == pytest.approx(en.mass_summary(1)["total_kg"])
