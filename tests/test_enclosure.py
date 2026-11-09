"""차체 배치·커버·경고 표시 (F11, I2, I5) 와 래버린스 CAD (I1) 검증."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

cq = pytest.importorskip("cadquery")

from orchard_rover import enclosure as en  # noqa: E402

REPO = Path(__file__).resolve().parents[1]


def _vol(a: cq.Shape, b: cq.Shape) -> float:
    return a.intersect(b).Volume()


# --- F11 ---
def test_box_matches_thermal_assumption() -> None:
    """제어함 외형은 E7 열 계산 (power_budget.BOX_MM) 과 같은 400×300×150 이다."""
    from orchard_rover import power_budget as pb

    e = en.EnclosureParams()
    dims = sorted((e.box_x[1] - e.box_x[0], 2 * e.box_half_y, e.box_z[1] - e.box_z[0]))
    assert dims == sorted(pb.BOX_MM)


def test_layout_inside_frame_and_above_ground_clearance() -> None:
    """배치 부품은 레일 사이, 하단 레일 아래로는 받침 리브만 (지상고 290 유지)."""
    p = en.SuspensionParams()
    for name, (s, _) in en.static_parts().items():
        bb = cq.Compound.makeCompound(s.vals()).BoundingBox()
        assert bb.zmin >= en.z_tray(p) - en.EnclosureParams().rib_h - 1e-6, name
        assert bb.zmin > p.z_frame_low_rail - p.frame_profile / 2, name
        if not name.startswith(("estop", "beacon", "charge_port", "key_switch", "tray")):
            assert abs(bb.ymin) < p.frame_half_w - p.frame_profile and bb.ymax < p.frame_half_w - p.frame_profile, name


def test_enclosure_parts_do_not_overlap_robot() -> None:
    """F11·I2 부품이 전체 로봇 홈 자세의 어떤 부품과도 1 mm³ 넘게 겹치지 않는다."""
    from orchard_rover.base_joint import build_full_robot

    full, _ = build_full_robot(0.0, with_enclosure=True)
    shapes = {}
    en._walk(full, cq.Location(), shapes)
    ours = set(en.static_parts()) | {"J1_motor_cover"} | {c.name for c in en.ARM_COVERS}
    assert ours <= set(shapes)
    for a in ours:
        for b, sb in shapes.items():
            if b == a:
                continue
            assert _vol(shapes[a], sb) < 1.0, (a, b)


def test_clearances_at_least_15mm() -> None:
    """F11 `자동`: 차동 바 스윙, J1, 팔 운반 자세, 서스펜션 가동 범위와 15 mm 이상."""
    rep = en.clearance_report()
    assert set(rep) == {"diff_bar_swing", "suspension_travel", "J1", "arm_transport"}
    for k, (d, a, b) in rep.items():
        assert d >= en.MIN_CLEAR, (k, d, a, b)


def test_mass_summary_electrics_now_budgeted() -> None:
    """F11 결과 (전장·배터리 미반영) 를 2026-11-08 통합에서 반영: 게이트 구동체 질량 = CAD 합계 (103.97 kg, 2026-11-09 10S6P),
    가정값 여분이 전장 질량과 같다 (반올림 0.01 kg 안)."""
    ms = en.mass_summary()
    assert ms["assumed_slack_kg"] > 0
    assert abs(ms["excess_kg"]) < 0.01
    assert ms["total_kg"] == pytest.approx(ms["structure_kg"] + ms["drive_kg"] + ms["electrics_kg"])
    assert 200.0 < ms["cg_z"] < en.SuspensionParams().body_cg_z      # 현재 계산 CG 450 은 보수 쪽


# --- I2 ---
def test_arm_covers_are_valid_and_staged_with_their_motor() -> None:
    from orchard_rover.arm_pose_render import stage_of

    covers = en.arm_covers()
    for spec in en.ARM_COVERS:
        s = covers[spec.name]
        assert len(s.vals()) >= 1 and all(v.isValid() for v in s.vals()), spec.name
        assert stage_of(spec.name) == stage_of(spec.parts[0]), spec.name


# --- I5 ---
def test_labels_cover_required_hazards() -> None:
    """I5 `검토` 대상: 끼임, 절단, 비상정지, 배터리 표시 위치가 모두 있다."""
    ls = en.labels()
    assert len({l.id for l in ls}) == len(ls)
    assert {"끼임", "절단", "비상정지", "배터리"} <= {l.hazard for l in ls}
    arm_parts = set(en._arm_home_shapes()) | {c.name for c in en.ARM_COVERS}
    for l in ls:
        assert l.frame == "rover" or l.frame in arm_parts, l.id


# --- I1 래버린스 ---
def test_cap_skirts_clear_ring_housing() -> None:
    """J1·J2·J3 출력 캡 스커트: 링 하우징과 비접촉, 반경 간극 CAP_SKIRT_GAP (sealing-design 4.1)."""
    from orchard_rover import shoulder_joint as sj

    for p in (sj.ShoulderParams(), sj.elbow_params(), sj.j1_params()):
        asm, _ = sj.build(p)
        sh = {c.name: (c.obj.val() if isinstance(c.obj, cq.Workplane) else c.obj).moved(c.loc) for c in asm.children}
        d = sh["output_flange"].distance(sh["ring"])
        assert sj.CAP_SKIRT_GAP - 0.01 <= d <= 1.0, (p.name, d)
        r_in, r_out = sj.cap_skirt_radii(p)
        assert r_in == pytest.approx(p.output_bearing[1] / 2 + p.cyc.housing_t + sj.CAP_SKIRT_GAP)


def test_turret_labyrinth_ring_in_groove_without_contact() -> None:
    from orchard_rover.base_joint import BaseJointParams, build_j1
    from orchard_rover.rocker_bogie_params import SuspensionParams
    from orchard_rover.shoulder_joint import ShoulderParams

    b = BaseJointParams()
    j1, _ = build_j1(b, SuspensionParams(), ShoulderParams())
    sh = {c.name: (c.obj.val() if isinstance(c.obj, cq.Workplane) else c.obj) for c in j1.children}
    # 터릿에서 링 구간 (r 63~72, 베이스판 상면 + 5 아래) 만 잘라 본다. 허브는 원래 베어링 쪽에 닿는다
    plate_top = sh["base_plate"].BoundingBox().zmax
    zone = (cq.Workplane("XY").circle(72.0).circle(63.0).extrude(10.0)
            .translate((b.x_mount, 0, plate_top - b.lab_groove_depth - 1)).val())
    ring = sh["turret"].intersect(zone)
    assert ring.Volume() > 100.0                                        # 링이 홈 안으로 내려온다
    assert ring.BoundingBox().zmin < plate_top
    assert 1.0 <= ring.distance(sh["base_plate"]) <= 2.5
    assert ring.distance(sh["cross_roller"]) >= 3.0


def test_j4_skirt_and_j5_blind_pocket() -> None:
    from orchard_rover import wrist_joint as wj

    w = wj.WristParams()
    s = wj.build_wrist(w)
    skirt = wj.j4_skirt(w, w.x_j3 + w.j4_offset).val()
    d = skirt.distance(s["j4_housing"][0].val())
    assert wj.J4_SKIRT_GAP - 0.01 <= d <= wj.J4_SKIRT_AXIAL_GAP + 0.01
    assert s["forearm_tube"][0].val().intersect(skirt).Volume() == pytest.approx(skirt.Volume(), rel=1e-3)  # 튜브와 한 몸
    assert s["forearm_tube"][0].val().intersect(s["j4_housing"][0].val()).Volume() < 1e-3
    yoke = s["j5_yoke"][0].val()
    xc5 = wj.wrist_axes(w)["J5_pitch_x"]
    y_out = -(w.wrist_block[1] / 2 + 2) - 12.0 + wj.J5_POCKET_WALL / 2      # −Y 치크 바깥 막힘 중간
    assert yoke.isInside(cq.Vector(xc5, y_out, 0.0))


# --- F10 ---
def _chassis_harness():
    path = REPO / "hardware" / "harness" / "chassis_harness.py"
    spec = importlib.util.spec_from_file_location("chassis_harness", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["chassis_harness"] = mod
    spec.loader.exec_module(mod)
    return mod


def test_chassis_harness_yaml_matches_generator() -> None:
    """chassis_harness.yml 은 생성기 출력과 같고, 모든 차체 하네스 번호에 길이가 있다."""
    ch = _chassis_harness()
    assert ch.CHASSIS_YAML.read_text(encoding="utf-8") == ch.render_chassis_yaml()
    lengths = ch.chassis_lengths()
    assert set(lengths) == set(ch.CHASSIS_TABLE)
    assert all(v >= 200.0 and v % ch.STEP_MM == 0 for v in lengths.values())


# --- 2026-11-08 경감 묶음 (R8·R9·R10·K2·S1) ---
def test_reduction_package_parameters() -> None:
    """함 몸통·뚜껑 2 mm (R8), 받침 판 2 mm + 리브 3 mm (R10), 핀 36 (R9), 팔 DC-DC 1.15 kg (K2). 배터리 S1 (5P) 은
    2026-11-09 사용자 결정으로 6P 로 되돌림."""
    from orchard_rover import power_budget as pb

    e = en.EnclosureParams()
    assert (e.box_wall, e.lid_t, e.tray_t, e.rib_t, e.fin_depth) == (2.0, 2.0, 2.0, 3.0, 36.0)
    assert any(v == pytest.approx(1.15) for k, v in en.BOX_CONTENTS_KG.items() if "팔 DC-DC" in k)
    assert pb.SINK_REQUIRED_K_W == pytest.approx(0.33)
    assert pb.BATTERIES[pb.SELECTED_BATTERY].parallel == 6


def test_tray_with_2mm_plate_passes_strength_and_deflection() -> None:
    """R10: 가운데 리브 (배터리·제어함 절반씩, ×3) 안전율 ≥ 2.5, 정하중 처짐 ≤ 2 mm. 리브를 판과 같은 2 mm 로 접으면 미달."""
    t = en.tray_check()
    assert t["sf"] >= en.TRAY_SF and t["defl_static_mm"] <= en.TRAY_DEFL_LIMIT_MM
    thin = en.tray_check(en.EnclosureParams(rib_t=2.0), ctrl_kg=t["ctrl_kg"])
    assert thin["sf"] < en.TRAY_SF


def test_sun_shade_modelled_and_needed() -> None:
    """차양은 E7 조건안의 전제다 (0.33 K/W 에서 차양 없으면 미달). CAD 체적 질량 = 손계산."""
    from orchard_rover import power_budget as pb

    e, p = en.EnclosureParams(), en.SuspensionParams()
    s = en.make_sun_shade(e, p)
    assert sum(v.Volume() for v in s.vals()) * en.RHO_AL == pytest.approx(en.shade_mass_kg(e), rel=1e-3)
    assert "ctrl_sun_shade" in en.static_parts(e, p)
    assert pb.e7_margin_c() >= 0.0 > pb.e7_margin_c(shaded=False)
