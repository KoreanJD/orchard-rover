"""질량 경감 what-if (S11, docs/mass-reduction.md) 의 숫자를 재현한다. 기존 모듈·게이트는 바꾸지 않는다.

2026-11-08 묶음 통합 뒤: 연구 질량은 고정 출발점 (BASELINE_*) 으로 그대로 재현한다. 게이트 값은 지금 코드 (서스펜션
보강 등) 로 다시 계산되므로 결론 (어느 게이트가 미달인가) 만 본다. 연구 당시 숫자는 STUDY_RECORD 에 남긴다.
실제 통합 상태는 integrated_state 시험이 본다."""

from __future__ import annotations

import pytest

from orchard_rover import mass_budget as mb
from orchard_rover import mass_whatif as w


# --- 질량 (빠름) ---
def test_baseline_rollup_matches_report() -> None:
    """출발점: 구동체 110.16 + 팔 34.86 + 툴 3.0 = 148.02 kg (output/robot/enclosure_report.txt)."""
    assert w.chassis_kg() == pytest.approx(110.16, abs=0.01)
    assert w.arm_kg()["arm_kg"] == pytest.approx(34.86, abs=0.01)
    assert w.s11_total_kg() == pytest.approx(148.02, abs=0.02)


def test_option_deltas() -> None:
    base = w.chassis_kg()
    assert w.chassis_kg(("K1",)) - base == pytest.approx(6 * (0.3 - 0.34), abs=1e-6)
    assert w.chassis_kg(("K2",)) - base == pytest.approx(-0.25, abs=1e-6)
    assert w.chassis_kg(("R1",)) - base == pytest.approx(-0.15 * 6.6841, abs=1e-3)
    # R7 은 보정된 AB060 1.5 kg 대비 1.1 kg (휠당 −0.4)
    assert w.chassis_kg(("K1", "R7")) - w.chassis_kg(("K1",)) == pytest.approx(-2.4, abs=1e-6)
    assert w.s11_total_kg(("F1",)) - w.s11_total_kg() == pytest.approx(w.TOOL_MEASURED_KG - 3.0, abs=1e-6)


def test_packages_mass() -> None:
    """권장 안만 135.9, 권장 묶음 134.5, 최대 (무리한 안) 129.9, + 실측 툴 128.7 kg: 모두 125 kg 위 (정직한 결론)."""
    assert w.s11_total_kg(w.RECOMMENDED) == pytest.approx(135.88, abs=0.05)
    assert w.s11_total_kg(w.PACKAGE) == pytest.approx(134.45, abs=0.05)
    assert w.s11_total_kg(w.STRETCH) == pytest.approx(129.91, abs=0.05)
    best = w.s11_total_kg(w.STRETCH + ("F1",))
    assert best == pytest.approx(128.70, abs=0.05)
    assert best > w.S11_LIMIT_KG
    assert w.BOX_ADD_KG == pytest.approx(1.98, abs=0.01)


def test_exclusive_options_rejected() -> None:
    with pytest.raises(ValueError):
        w.options(("R10", "S2"))
    with pytest.raises(ValueError):
        w.options(("R14",))          # R14 는 R7 (감속비 32) 이 있어야 함
    assert "R10" not in w.STRETCH


def test_patch_restores_sheet() -> None:
    """what-if 는 고정 출발점 시트로 잠시 바꾸고, 나오면 실제 시트 (통합 뒤, 커버 포함) 로 되돌린다."""
    from orchard_rover import drive_unit as du
    from orchard_rover import power_budget as pb
    before, live_kg, unit = mb._SHEET, mb.totals()["arm_kg"], du.DriveUnitParams
    bat = pb.BATTERIES[pb.SELECTED_BATTERY]
    with w.patched(w.RECOMMENDED):
        assert mb._SHEET is not before
        assert mb.totals()["arm_kg"] < 34.0
        assert du.DriveUnitParams().ratio == 30.0 and du.DriveUnitParams().mass_kg == pytest.approx(4.92)
        assert pb.BATTERIES[pb.SELECTED_BATTERY].energy_wh == pytest.approx(1080.0)
    assert mb._SHEET is before and du.DriveUnitParams is unit and pb.BATTERIES[pb.SELECTED_BATTERY] is bat
    assert mb.totals()["arm_kg"] == pytest.approx(live_kg)


def test_baseline_is_pinned() -> None:
    """출발점 고정값: 구동체 110.16, 구동 유닛 4.92, 팔 시트 34.86 kg (2026-11-07). 실제 모듈은 통합 뒤 값이다."""
    assert w.CHASSIS_BASELINE_KG == pytest.approx(110.16, abs=0.01)
    assert sum(w.BASELINE_DRIVE_UNIT_KG.values()) == pytest.approx(4.92)
    assert sum(i.total for i in w.BASELINE_ARM_SHEET if i.joint != "tool") == pytest.approx(34.86, abs=0.01)


def test_arm_factors_apply_to_pinned_sheet_only() -> None:
    """R11·R12·R13·S4 배율은 고정 출발점 (포켓 전 체적) 에만 곱한다. 실제 시트 (이미 포켓) 값에 다시 곱하지 않는다.
    출발점 판·브라켓은 mass_budget 주석의 '이전' 체적과 같고, 연구 Δ (R11 −0.64, R12 −1.40, R13 −0.62, S4 −0.71) 가 나온다."""
    base = {i.name: i for i in w.BASELINE_ARM_SHEET}
    vol = {"J1_bracket_gussets": 668_281, "J1_turret": 507_685, "J1_reducer_mount": 252_875,
           "upper_plate_J2": 439_966, "upper_plate_J3": 353_108, "J1_base_plate": 1_574_355,
           "fore_offset_bracket": 43_604, "j4_housing": 244_634}
    for name, v in vol.items():
        assert base[name].mass == pytest.approx(v * mb.RHO_AL, rel=1e-6), name
    live = {i.name: i for i in mb.items()}
    assert live["J1_bracket_gussets"].mass < 0.85 * base["J1_bracket_gussets"].mass     # 실제 시트는 이미 포켓
    sheet = {i.name: i for i in w.arm_sheet(("R12",))}
    assert sheet["J1_bracket_gussets"].mass == pytest.approx(0.75 * base["J1_bracket_gussets"].mass)
    d = {k: r["d_arm"] for k, r in ((r["key"], r) for r in w.option_rows()) if k in ("R11", "R12", "R13", "S4")}
    assert d == pytest.approx({"R11": -0.638, "R12": -1.397, "R13": -0.617, "S4": -0.708}, abs=0.002)


def test_plate_safety_factors_are_live_geometry() -> None:
    """Q4-arm-parts 는 시트가 아니라 arm_check 지금 형상 (R12 포켓 뒤) 에서 나온다: 출발점·선택안과 같은 값.
    연구 근거 (포켓 전 브라켓 46, 상완 판 94) 는 STUDY_RECORD, 지금 값은 ARM_PLATE_SF."""
    from orchard_rover import arm_check as ac
    with w.patched(()):
        base = {k: v["SF"] for k, v in ac.plate_strength().items()}
    with w.patched(w.PACKAGE):
        pack = {k: v["SF"] for k, v in ac.plate_strength().items()}
    assert base == pytest.approx(pack)
    for k, sf in w.ARM_PLATE_SF.items():
        assert base[k] == pytest.approx(sf, abs=0.1), k
    assert min(base.values()) == pytest.approx(w.ARM_PLATE_SF["J1_bracket"], abs=0.1)
    assert w.ARM_PLATE_SF["J1_bracket"] < w.STUDY_RECORD["arm_plates"]["J1_bracket"] == 46.0
    assert min(w.ARM_PLATE_SF.values()) >= 10.0                    # R12 근거 '포켓 뒤에도 10 이상'


def test_drive_unit_recommended() -> None:
    """권장 구동 유닛: 4.92 → 3.82 kg (PLE060 1.1, 7075 허브·하우징, 중공축, 모터 보정)."""
    assert sum(w.drive_unit_kg(w.RECOMMENDED).values()) == pytest.approx(3.82, abs=0.01)


# --- 게이트 (느림: 관절 스윕·제동 반복) ---
@pytest.fixture(scope="module")
def gates() -> dict:
    return {"base": w.gate_values(()), "rec": w.gate_values(w.RECOMMENDED), "pack": w.gate_values(w.PACKAGE),
            "best": w.gate_values(w.STRETCH + ("F1",)), "4wd": w.gate_values(w.STRETCH + ("F1", "F2"))}


@pytest.mark.slow
def test_current_cad_mass_fails(gates) -> None:
    """실 CAD 148 kg (연구 당시): S11 과 C9 정지 1.43 은 연구와 같게 미달.
    C5·C6·C9 구조는 2026-11-08 피벗 P2 (클램프·스핀들·32005X) 이후 148 kg 에서도 통과, 로커 Q4 도 서스펜션
    보강으로 통과한다 (연구 값은 STUDY_RECORD)."""
    g = gates["base"]
    assert g["S11-mass"]["value"] == pytest.approx(148.02, abs=0.02)
    assert g["C9-brake-only-stop"]["value"] == pytest.approx(1.43, abs=0.01)
    assert {"S11-mass", "C9-brake-only-stop"} <= set(w.failing(g))
    assert not {"C5-diff", "C6-tnut", "C9-brake-structure"} & set(w.failing(g))
    assert w.STUDY_RECORD["base"]["Q4-rocker-out"] == 2.30 and w.STUDY_RECORD["base"]["Q4-rocker-shaft"] == 2.26


@pytest.mark.slow
def test_recommended_options_alone_leave_rocker_shaft(gates) -> None:
    """연구 당시는 Q4-rocker-shaft 2.48 미달 (STUDY_RECORD). 지금 서스펜션 코드로는 S11 (125 기준) 만 미달."""
    g = gates["rec"]
    assert w.failing(g) == ["S11-mass"]
    assert g["C9-brake-only-stop"]["value"] <= 1.0                               # R14 하한 17.3 N·m
    assert w.STUDY_RECORD["rec"]["Q4-rocker-shaft"] == 2.48


@pytest.mark.slow
def test_package_only_s11_fails(gates) -> None:
    g = gates["pack"]
    assert w.failing(g) == ["S11-mass"]
    assert g["S11-mass"]["limit"] == w.S11_LIMIT_KG == 125.0
    assert g["S14-runtime"]["value"] == pytest.approx(2.25)
    assert g["D8-joints"]["value"] >= 1.0


@pytest.mark.slow
def test_best_still_over_and_4wd_breaks_targets(gates) -> None:
    assert w.failing(gates["best"]) == ["S11-mass"]
    assert gates["best"]["S11-mass"]["value"] == pytest.approx(128.70, abs=0.05)
    bad = set(w.failing(gates["4wd"]))
    assert {"S7-step", "S9-turn", "S13-parking"} <= bad


def test_t_for_sf_reproduces_fea_points() -> None:
    assert w._t_for_sf(w.FEA_ROCKER_OUT, 2.315) == pytest.approx(20.0, abs=1e-6)
    assert w._t_for_sf(w.FEA_ROCKER_OUT, 0.923) == pytest.approx(12.0, abs=1e-6)


@pytest.mark.slow
def test_rocker_fix_scales_fea_with_mass() -> None:
    """연구 당시: 실 CAD 질량이면 FEA 면외 0.83, 필요 t 22.2, 권장 질량이면 t 21.1 (STUDY_RECORD). 손계산 하중 배율은
    지금 서스펜션 코드로 다시 나오므로 값이 조금 움직인다. 결론 (단일 12 t 판은 1 미만, 20 mm 넘게 필요 → 상자 M1) 만 본다."""
    base = w.rocker_fix(())
    assert base["fea_out_t12"] < 1.0 and base["t_req"] > 20.0
    rec = w.rocker_fix(w.RECOMMENDED)
    assert rec["fea_out_t12"] < 1.0 and 20.0 < rec["t_req"] < base["t_req"]
    assert rec["box_kg"] == pytest.approx(1.98, abs=0.01)
    assert w.STUDY_RECORD["rocker_fix"] == {"base_fea_out_t12": 0.83, "base_t_req": 22.2, "rec_t_req": 21.05}
    assert "M1" in w.RECOMMENDED and "M1" in w.STRETCH


def test_heatsink_and_battery_options() -> None:
    s = w.sink_margin_c(0.33)
    assert s["required_k_w"] > 0.33 and s["margin_shaded"] > 0.0
    assert w.battery_runtime(("S1",))["s14_h"] == pytest.approx(2.25)


def test_integrated_state_reads_live_modules() -> None:
    """통합 뒤 실제 값은 고정값이 아니라 실제 모듈을 읽는다 (구동 유닛 3.82, 팔 시트, S11 한도 140)."""
    from orchard_rover import drive_unit as du
    s = w.integrated_state(chassis=100.0, gates=False)
    assert s["drive_unit_kg"] == pytest.approx(du.DriveUnitParams().mass_kg)
    assert s["drive_unit_kg"] == pytest.approx(3.82, abs=0.01)
    assert s["arm_kg"] == pytest.approx(mb.totals()["arm_kg"])
    assert s["s11_kg"] == pytest.approx(100.0 + s["arm_kg"] + s["tool_kg"])
    assert s["s11_limit_kg"] == 140.0


@pytest.mark.slow
def test_integrated_state_cad_rollup_and_gates() -> None:
    """실제 CAD 롤업 (enclosure.mass_items, 실제 구동 유닛) 과, 실제 모듈 게이트에서 S11 140 kg 통과."""
    pytest.importorskip("cadquery")
    from orchard_rover import enclosure as en
    from orchard_rover import tool_module as tm
    items = en.mass_items(phase=2)          # 팔·툴 연구는 2차 구성 (2026-11-19 범위 변경)
    s = w.integrated_state()
    assert s["chassis_kg"] == pytest.approx(sum(i.mass for i in items))
    assert sum(i.mass for i in items if i.group == "drive") == pytest.approx(6 * s["drive_unit_kg"])
    assert s["s11_kg"] <= s["s11_limit_kg"]
    assert s["gates"]["S11-mass"]["ok"]
    assert tm.mass_properties()["mass_kg"] == pytest.approx(w.TOOL_MEASURED_KG, abs=0.002)
