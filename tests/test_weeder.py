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
