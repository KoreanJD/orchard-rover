"""질량 시트 일관성과 시트 기반 토크 계산 검증."""

from __future__ import annotations

import math

import pytest

from orchard_rover import mass_budget as mb

STATUSES = {mb.DATASHEET, mb.LISTING, mb.CAD, mb.ESTIMATE, mb.SPEC}


def test_every_item_has_status_and_source() -> None:
    for i in mb.items():
        assert i.status in STATUSES, i.name
        assert i.source.strip(), i.name
        assert i.mass > 0 and i.qty >= 1, i.name
        assert i.body in mb.BODIES, i.name


def test_names_unique() -> None:
    names = [i.name for i in mb.items()]
    assert len(names) == len(set(names))


def test_unselected_drives_not_labelled_datasheet() -> None:
    """품번을 고르지 않은 구동품과 질량을 못 찾은 품목은 데이터시트로 표기하지 않는다."""
    for i in mb.items():
        if "motor" in i.name or "gearbox" in i.name or "brake" in i.name:
            assert i.status != mb.DATASHEET, i.name
    assert {i.status for i in mb.items() if i.name == "gas_spring_FGSS22120C"} == {mb.ESTIMATE}


def test_totals_consistent() -> None:
    t = mb.totals()
    assert t["total_kg"] == pytest.approx(sum(i.total for i in mb.items()))
    assert t["tool_kg"] == pytest.approx(3.0)
    assert sum(mb.by_joint().values()) == pytest.approx(t["total_kg"])
    assert sum(t[f"{s}_kg"] for s in STATUSES) == pytest.approx(t["total_kg"])
    assert 0 <= t["datasheet_ratio"] <= t["documented_ratio"] <= 1


def test_adopted_drive_items_present() -> None:
    """2026-11-06 결정 반영: J1 사이클로이드 부품과 J1~J6 브레이크가 시트에 있고, 이전 J1 유성·제안 차분 줄은 없다."""
    names = {i.name for i in mb.items()}
    assert {f"J{k}_brake" for k in range(1, 7)} <= names
    assert {"J1_ring_housing", "J1_discs", "J1_output_flange", "J1_reducer_mount", "J1_output_shaft"} <= names
    assert not {"J1_motor_gearbox", "J1_cycloid_delta"} & names


def test_j1_reducer_masses_equal_j3() -> None:
    """J1 감속부는 J3 와 같은 부품 (shoulder_joint.j1_params) 이라 질량도 같다. J3 쪽은 CAD 시험이 대조한다."""
    from orchard_rover.shoulder_joint import elbow_params, j1_params

    p1, p3 = j1_params(), elbow_params()
    assert p1.cyc == p3.cyc and p1.output_bearing == p3.output_bearing and p1.flange_cap_t == p3.flange_cap_t
    sheet = {i.name: i for i in mb.items()}
    for part in ("ring_housing", "ring_pins", "input_carrier", "discs", "cam_spacers", "cam_bearings",
                 "cam_supports", "output_bearing", "output_flange", "output_pins"):
        assert sheet[f"J1_{part}"].total == pytest.approx(sheet[f"J3_{part}"].total), part


def test_pose_moment_at_full_extension_is_item_sum() -> None:
    """전개 자세 모멘트 = J2 뒤 품목의 Σ m·g·x."""
    s = sum(i.total * i.x for i in mb.items() if i.body in ("j2", "j3", "j4", "j5", "j6"))
    assert mb.moment_full() == pytest.approx(s * mb.G / 1000.0)


def test_pose_moment_vertical_arm_is_zero() -> None:
    assert mb.pose_moment(90.0, 0.0, 0.0) == pytest.approx(0.0, abs=1e-9)


def test_pose_reach_full_and_folded() -> None:
    assert mb.pose_reach() == pytest.approx(mb.reach_full())
    assert mb.pose_reach(90.0, 0.0, 0.0) == pytest.approx(0.0, abs=1e-9)
    assert mb.pose_reach(90.0, -90.0, 0.0) == pytest.approx(mb.X_TOOL - mb.X_J3)


def test_static_torque_ordering_and_tool_effect() -> None:
    s = mb.static_torques()
    assert s["J2"] > s["J3"] > s["J5"] > s["J6"] > 0
    assert s["J4"] >= s["J5"]        # J5 모터 Y 편심이 더해짐
    empty = mb.static_torques(tool_kg=0.0)
    assert s["J2"] - empty["J2"] == pytest.approx(3.0 * mb.G * mb.X_TOOL / 1000.0)
    assert empty["J6"] == 0.0


def test_j2_sweep_not_lower_than_doc_method() -> None:
    d = mb.j2_demand()
    assert d["sweep"] >= d["doc_method"] - 1e-6
    assert d["no_spring"] == pytest.approx(1.5 * mb.moment_full())
    assert -20 <= d["sweep_j2"] <= 90 and -120 <= d["sweep_j3"] <= 120


def test_required_torques_keys_and_positive() -> None:
    r = mb.required_torques()
    assert set(r) == {"J1", "J2", "J3", "J4", "J5", "J6"}
    assert all(v > 0 for v in r.values())


def test_j1_inertia_torque_definition() -> None:
    assert mb.j1_inertia_torque() == pytest.approx(mb.inertia_about_j1() * math.radians(45.0) / mb.J1_RAMP_S)


def test_cad_masses_match_current_geometry() -> None:
    """시트의 CAD 체적 ↔ 현재 형상 (2 % 이내). 형상이 바뀌면 시트를 갱신하라는 신호."""
    import cadquery as cq

    from orchard_rover.arm_assembly import build_arm

    def volume(obj) -> float:
        if isinstance(obj, cq.Workplane):
            return sum(v.Volume() for v in obj.vals())
        return obj.Volume()

    cad = {c.name: volume(c.obj) for c in build_arm(j2_adapter=False).children}
    pairs = {"upper_plate_J2": "upper_plate_J2", "upper_plate_J3": "upper_plate_J3",
             "fore_plate_J3": "fore_plate_J3", "fore_offset_bracket": "fore_offset_bracket",
             "j4_housing": "j4_housing", "forearm_tube_hub": "forearm_tube", "j5_yoke": "j5_yoke",
             "wrist_block_stubs": "wrist_block", "iso_flange": "iso_flange", "J2_ring_housing": "J2_ring",
             "J3_ring_housing": "J3_ring"}
    sheet = {i.name: i for i in mb.items()}
    for name, part in pairs.items():
        assert sheet[name].mass == pytest.approx(cad[part] * mb.RHO_AL, rel=0.02), name
    for j in ("J2", "J3"):      # 출력 플랜지는 플랜지 + 칼라 합산, Al 7075
        flange = cad[f"{j}_output_flange"] + cad[f"{j}_output_flange_collar"]
        assert sheet[f"{j}_output_flange"].mass == pytest.approx(flange * mb.RHO_AL7075, rel=0.02), j


def test_base_part_masses_match_current_geometry() -> None:
    from orchard_rover.base_joint import (BaseJointParams, j1_drive_z, make_base_plate, make_j1_mount,
                                          make_j1_output_shaft, make_j1_standoffs, make_shoulder_bracket, make_turret)
    from orchard_rover.rocker_bogie_params import SuspensionParams
    from orchard_rover.shoulder_joint import ShoulderParams, j1_params

    b, p2, p1 = BaseJointParams(), ShoulderParams(), j1_params()
    z = j1_drive_z(b, SuspensionParams(), p1)
    sheet = {i.name: i for i in mb.items()}
    for name, wp in (("J1_base_plate", make_base_plate(b)), ("J1_turret", make_turret(b)),
                     ("J1_bracket_gussets", make_shoulder_bracket(b, p2)), ("J1_reducer_mount", make_j1_mount(b, p1)),
                     ("J1_standoffs", make_j1_standoffs(b, z["crossmember_bottom"] - z["mount_top"])),
                     ("J1_output_shaft", make_j1_output_shaft(b, p1, z["hub_bottom"] - z["cap_top"]))):
        vol = sum(v.Volume() for v in wp.vals())
        assert sheet[name].total == pytest.approx(vol * mb.RHO_AL, rel=0.02), name


def test_gate_case_matches_mass_sheet() -> None:
    """calc-gate 6wd-real-arm 케이스의 팔 질량·CG가 질량 시트와 2 % 이내. 시트를 바꾸면 케이스도 고친다."""
    import tomllib
    from pathlib import Path

    gates = Path(__file__).resolve().parents[1] / ".claude" / "skills" / "orchard-calc-gate" / "assets" / "gates.toml"
    if not gates.exists():
        pytest.skip("calc-gate 스킬 없음")
    case = tomllib.loads(gates.read_text(encoding="utf-8"))["cases"]["6wd-real-arm"]
    arm_kg = mb.totals()["arm_kg"]
    reach = mb.moment_full(tool_kg=0.0) * 1000.0 / mb.G / arm_kg
    assert case["arm_mass_kg"] == pytest.approx(arm_kg, rel=0.02)
    assert case["arm_cg_reach"] == pytest.approx(reach, rel=0.02)


@pytest.mark.slow
def test_arm_covers_in_sheet_match_cad() -> None:
    """2026-11-08: 팔 커버 J2~J6 (ASA) 이 시트에 있고 CAD 체적·무게중심 X 와 2 % / 1 mm 안. J1 커버는 구동체 롤업에만."""
    from orchard_rover import enclosure as en

    sheet = {i.name: i for i in mb.items()}
    assert "J1_motor_cover" not in sheet
    props = en.arm_cover_props()
    assert set(props) == {s.name for s in en.ARM_COVERS}
    for name, (vol, x, y) in props.items():
        it = sheet[name]
        assert it.mass == pytest.approx(vol * mb.RHO_ASA, rel=0.02), name
        assert it.x == pytest.approx(x, abs=1.0), name
        assert it.body == en.COVER_BODY[name], name
        if it.body == "j4":                       # J4 롤 토크에 들어가는 Y 편심
            assert it.y == pytest.approx(y, abs=1.0), name
    assert 0.25 < sum(sheet[n].total for n in props) < 0.35


def test_j2_flange_bushes_in_sheet() -> None:
    """M3 부시 SUJ2 Ø10/Ø8 ×8 (CAD 체적 × 강) 이 시트에 있다."""
    import cadquery as cq  # noqa: F401

    from orchard_rover.shoulder_joint import ShoulderParams, make_pin_bushes

    p = ShoulderParams()
    vol = sum(v.Volume() for v in make_pin_bushes(p.cyc, p).vals())
    sheet = {i.name: i for i in mb.items()}
    assert sheet["J2_flange_bushes"].total == pytest.approx(vol * mb.RHO_ST, rel=0.02)


def test_d8_with_covers_all_joints_pass() -> None:
    """D8 (커버 포함 시트, 씰 기동 마찰 뺀 용량) 이 모든 관절에서 1.0 이상."""
    from orchard_rover.arm_check import joint_margins

    assert all(r["ratio"] >= 1.0 for r in joint_margins().values())
