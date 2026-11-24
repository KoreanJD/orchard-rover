"""S22 밑동 제초 장치·S23 적재대 설계 계산 (orchard_rover/weeder.py, 2026-11-19 범위 변경)."""
import math

import pytest

from orchard_rover import weeder as w


def test_slide_covers_trunk_line_and_dodge_and_outer_band():
    g = w.geometry()
    assert g["ok_out"] and g["ok_in"] and g["ok_band_b"]
    assert g["need_out"] == pytest.approx(w.CANOPY_HALF + w.P.canopy_clear)


def test_passes_cover_continuous_band_from_trunk_line():
    c = w.coverage()
    assert c["pass_a_to"] == pytest.approx(c["pass_b_from"])     # A 와 B 사이 빈틈 없음
    assert c["pass_a_from"] < 0 < c["pass_a_to"]


def test_feeler_dodge_finishes_before_head_reaches_trunk():
    d = w.dodge_check()
    assert d["margin"] >= 1.2
    assert w.P.weed_speed < d["max_speed_mps"]
    slow = w.dodge_check(w.WeederParams(feeler_lead=450.0))
    assert slow["margin"] < 1.0                                 # 450 이면 미달 (기록)


def test_swing_spring_window_exists():
    s = w.swing_spring()
    assert s["ok"] and s["preload_min_nm"] < s["preload_nm"] < s["preload_max_nm"]


def test_sf16_slide_force_limit_matches_firmware():
    """SF-16: 전류 제한 추력 100 N 이하, 이동 힘 여유 1.5 이상, 펌웨어 상수와 같은 값 (2026-11-24)."""
    import re
    from pathlib import Path
    f = w.slide_force()
    assert f["ok"] and f["force_limit_n"] <= w.SLIDE_FORCE_MAX_N and f["drive_ratio"] >= 1.5
    cfg = (Path(__file__).resolve().parents[1] / "firmware/core/include/orc_config.h").read_text(encoding="utf-8")
    val = lambda n: int(re.search(rf"#define {n}\s+(\d+)", cfg).group(1))  # noqa: E731
    assert val("ORC_SLIDE_MM_PER_REV") == w.SLIDE_LEAD_MM
    assert val("ORC_SLIDE_CURRENT_PERMILLE") == round(w.SLIDE_CURRENT_FRAC * 1000)
    assert val("ORC_SLIDE_FOLLOW_MM") == 20


def test_mass_within_s11_with_payload():
    m = w.mass_summary()
    assert m["loaded"] <= w.MASS_LIMIT
    assert w.weeder_kg() < 10.0
    assert m["empty"] == pytest.approx(m["chassis"] + m["weeder"] + m["deck"])


def test_side_tilt_margin_s8():
    assert w.side_tilt()["ratio"] >= 1.5
    assert w.side_tilt(loaded=False)["ratio"] >= 1.5


def test_runtime_meets_split_s14():
    pw = w.power()
    assert pw["weeding_h_80"] >= 1.0          # S14 제초 1 h
    assert pw["patrol_h_80"] >= 2.0           # S14 순찰·운반 2 h
    assert pw["weeding_w"] > pw["patrol_w"]


def test_workload_is_multi_week():
    wl = w.workload()
    assert wl["distance_m"] == pytest.approx(3 * w.AREA_M2 / (w.ROW_SPACING / 1000.0))
    assert wl["hours"] > 10.0                 # 주 1 회 한 번에 다 못 함 → 구획 돌려 깎기
    assert not math.isnan(wl["packs"])


# --- C 단계 (2026-11-19): 전체 CAD 통합, 1차 질량 롤업 ---
def test_mount_constants_match_frame():
    from orchard_rover.rocker_bogie_params import SuspensionParams
    p = SuspensionParams()
    assert w.FRAME_HALF_W == p.frame_half_w
    assert w.Z_TOP_RAIL_TOP == p.z_frame_top_rail + p.frame_profile / 2
    assert w.Z_LOW_RAIL == (p.z_frame_low_rail - p.frame_profile / 2, p.z_frame_low_rail + p.frame_profile / 2)
    assert w.BODY_HALF_W == p.derived["y_fork_c"] + 6.0          # 앞 포크 바깥 면 (포크 두께 12)


def test_slide_carriage_stays_on_rail_and_boom_clears_suspension():
    f = w.slide_fits()
    assert f["carriage_in"] >= 0.0 and f["carriage_out"] >= 0.0
    assert f["over_suspension"] >= 15.0                          # F11 기준, CAD 검사는 enclosure.clearance_report(1)
    assert w.P.side == -1.0                                      # 오른쪽 장착


def test_chassis_kg_comes_from_phase1_rollup_constant():
    from orchard_rover.rocker_bogie_params import PHASE1_BASE_CHASSIS_KG, SuspensionParams
    assert w.CHASSIS_KG == pytest.approx(PHASE1_BASE_CHASSIS_KG + 6 * SuspensionParams.drive_unit_mass_kg)
    p1 = SuspensionParams.for_drive("6WD", phase=1)
    assert p1.robot_mass_kg == pytest.approx(w.mass_summary()["empty"])
    assert (p1.arm_mass_kg, p1.arm_cg_reach, p1.tool_mass_kg) == (w.PAYLOAD_KG, 0.0, 0.0)
    assert p1.total_mass_kg == pytest.approx(w.mass_summary()["loaded"])
    assert SuspensionParams.for_drive("6WD").robot_mass_kg == pytest.approx(76.13 + 6 * 3.82)   # 2차 그대로


def test_bom_rows_carry_weeder_and_deck_masses():
    from orchard_rover import bom
    rows = {r.id: r for r in bom.ROWS}
    wd_ids = [f"WD-{i:02d}" for i in range(1, 13)]          # WD-11 케이블 체인, WD-12 스위치 (질량 없음, 2026-11-23)
    assert sum(bom.unit_mass(rows[i]) or 0.0 for i in wd_ids) == pytest.approx(w.weeder_kg())
    assert bom.unit_mass(rows["DK-01"]) == pytest.approx(w.deck_kg(), abs=0.005)
    assert all(rows[i].cad for i in wd_ids[:6] + ["DK-01"])     # WD-07~12 (전장·하네스·체인·스위치) 은 CAD 없음
    assert sum(pt.kg for pt in w.parts() if pt.moves) == pytest.approx(0.79 + 0.60 + 0.60 + 0.30)


def test_cad_on_right_side_and_moving_parts_follow_slide():
    pytest.importorskip("cadquery")
    a, b = w.build_cad(), w.build_cad(slide=w.P.slide_min)
    assert set(w.MOVING) < set(a)
    for n, s in a.items():
        bb = s.val().BoundingBox()
        assert bb.ymax <= -w.FRAME_HALF_W + 1e-6, n             # 모두 오른쪽 레일 바깥
        assert bb.zmin >= w.P.cut_z - 1e-6, n
        dy = s.val().Center().y - b[n].val().Center().y
        expect = -(w.P.slide_max - w.P.slide_min) if n in w.MOVING else 0.0
        assert dy == pytest.approx(expect, abs=1e-6), n
    head = a["weeder_head"].val().Center()
    assert (head.x, head.y) == (pytest.approx(w.P.mount_x), pytest.approx(-(w.BODY_HALF_W + w.P.slide_max)))
    plate = a["weeder_bracket"].val().BoundingBox()
    assert plate.ymax == pytest.approx(-w.FRAME_HALF_W) and plate.zmax == pytest.approx(w.Z_TOP_RAIL_TOP)
    assert a["weeder_rail"].val().BoundingBox().zmin >= w.SUSPENSION_TOP_Z + 15.0
    deck = w.build_deck_cad()
    pl = deck["deck_plate"].val()
    assert pl.Volume() * 2.7e-6 == pytest.approx(w.DECK_PARTS[0].kg, rel=1e-6)
    assert pl.BoundingBox().zmin == pytest.approx(w.Z_TOP_RAIL_TOP)
