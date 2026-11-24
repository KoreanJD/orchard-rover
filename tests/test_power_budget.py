"""E1, E3, E4, E7 전원 계산 테스트. ngspice가 없으면 시뮬레이션 비교만 건너뛴다."""

import math

import pytest

from orchard_rover import power_budget as pb

needs_ngspice = pytest.mark.skipif(not pb.ngspice_available(), reason="WSL ngspice 없음")


# --- E1 ---
def test_drive_rated_hand_calc():
    """구동 유닛 정격(버스 쪽) = (모터 200 W + 동손 22 + 철손 8) ÷ 컨트롤러 0.95 ≈ 243 W. 200 W 축 출력 기준."""
    shaft = 0.64 * 3000.0 * 2 * math.pi / 60.0
    assert pb.DRIVE_RATED_W == pytest.approx((shaft + 22.0 + 8.0) / 0.95)
    assert pb.DRIVE_RATED_W == pytest.approx(243.2, abs=0.1)
    assert pb.HUB_RATED_W == pb.DRIVE_RATED_W


def test_drive_peak_needs_within_rating():
    """S6 등판+가속, S7 턱, S9 선회의 휠당 버스 전력이 정격 안이라 정격 합산이 상한이다."""
    need = pb.drive_peak_need_w()
    assert max(need.values()) <= pb.DRIVE_RATED_W
    assert need["S7 턱 최대"] == pytest.approx(152.0, abs=1.0)    # 140 kg, 감속비 32 (2026-11-08)
    # S7 모터 토크는 감속기 보호 전류 제한 (44 / 32 = 1.375 N·m) 안
    assert 35.2 / (32.0 * 0.9) < pb.MOTOR_PEAK_LIMIT_NM < pb.MOTOR_PEAK_NM
    assert pb.MOTOR_PEAK_LIMIT_NM * pb.GEAR_RATIO == pytest.approx(44.0)


def test_drive_unit_constants_match_drive_unit_module():
    """power_budget가 복사한 모터·감속기·브레이크 값이 drive_unit과 같다."""
    du = pytest.importorskip("orchard_rover.drive_unit")
    d = du.DriveUnitParams()
    assert pb.MOTOR_RATED_W == d.motor_rated_w
    assert pb.MOTOR_RATED_RPM == d.motor_rated_rpm
    assert pb.MOTOR_RATED_NM == d.motor_rated_nm
    assert pb.MOTOR_PEAK_NM == d.motor_peak_nm
    assert pb.GEAR_RATIO == d.ratio
    assert pb.GEAR_EFF == d.eff_fwd
    assert pb.GEAR_BACK_EFF == d.eff_back
    assert pb.MOTOR_PEAK_LIMIT_NM == pytest.approx(d.motor_peak_limit_nm)


def test_mass_reads_gate_case():
    """6WD 질량은 gates.toml 6wd-real-arm의 구동체 + 팔 + 툴 3 kg."""
    import tomllib
    c = tomllib.loads(pb.GATES_TOML.read_text(encoding="utf-8"))["cases"]["6wd-real-arm"]
    assert pb.MASS_6WD == pytest.approx(c["robot_mass_kg"] + c["arm_mass_kg"] + 3.0)
    assert pb.MASS_6WD <= pb.MASS_LIMIT


def test_peak_figures():
    """구동 유닛 243 W × 6 + 팔 DC-DC 입력 560 W (SD-500L-24 504 W ÷ 0.9) + J2 주 버스 직결 159 W + 툴 360 W."""
    assert pb.ARM_PEAK_W == pytest.approx(504.0 / 0.90)
    assert pb.j2_peak_w() == pytest.approx(1.2 * 1125.0 * 2 * 3.141592653589793 / 60 + 16.0 + 2.0)
    assert pb.rated_peak_w("6WD") == pytest.approx(6 * pb.DRIVE_RATED_W + 504.0 / 0.9 + pb.j2_peak_w() + 360.0)
    assert pb.rated_peak_w("6WD") == pytest.approx(2539.0, abs=1.0)
    assert pb.peak_current_a("6WD") == pytest.approx(pb.rated_peak_w("6WD") / 30.0)


def test_peak_by_config():
    assert pb.rated_peak_w("2WD") == pytest.approx(pb.rated_peak_w("6WD") - 4 * pb.DRIVE_RATED_W)
    assert pb.rated_peak_w("4WD") == pytest.approx(pb.rated_peak_w("6WD") - 2 * pb.DRIVE_RATED_W)
    assert pb.rated_peak_w("6WD", include_aux=True) > pb.rated_peak_w("6WD")


def test_brake_coils_in_aux_budget():
    """휠 6 × 10 W (모터축 0.6 N·m) + 팔 J1~J6 37 W가 보조 부하에 들어 있다. 휠 브레이크는 주행 중에만 푼다."""
    assert pb.wheel_brake_w() == pytest.approx(60.0)
    assert pb.arm_brake_w() == pytest.approx(37.0)
    assert pb.aux_load_w() == pytest.approx(30 + 5 + 15 + 6 + 37 + 60)
    assert pb.aux_fixed_w() == pytest.approx(30 + 5 + 15 + 6 + 37)


def test_drive_loss_model_efficiency():
    """손실 모델의 실효 효율: 15° 등판 1 m/s 약 0.75, 평지 1 m/s(구름 0.10)는 고정 손실 때문에 약 0.67 (감속비 32, 139.5 kg)."""
    assert pb.drive_eff() == pytest.approx(0.746, abs=0.005)
    assert pb.drive_eff(grade_deg=0.0, crr=pb.CRR_SOFT) == pytest.approx(0.668, abs=0.005)
    assert pb.drive_input_w(-5.0, 76.4) == pytest.approx(pb.drive_input_w(0.0, 76.4))


def test_transit_average_runtime():
    """이동 위주 평균은 400 W를 넘는다 (남은 위험). 구동 유닛 전환으로 626 → 568 W, 게이트 질량을 CAD 롤업
    (139.5 kg, 2026-11-09) 으로 바꿔 608 W, 135.1 kg (2026-11-13 휠·베이스판) 에서 598 W, 약 1.81 h. 10S6P 1,080 Wh 로 약 1.78 h (10S5P 900 Wh 는 1.48 h), 140 kg 이면 약 610 W."""
    assert pb.average_power_w("6WD", "이동 위주") == pytest.approx(598.0, abs=10.0)   # 질량 갱신에 따라 조금 움직임
    assert pb.average_power_w("6WD", "전정 작업") < pb.S14_AVG_W
    assert pb.scenario_runtime_h() == pytest.approx(1.81, abs=0.04)
    assert pb.limit_mass_summary()["transit_w_at_mass"] == pytest.approx(610.0, abs=10.0)
    assert pb.scenario_runtime_h() < pb.S14_HOURS


def test_arm_dcdc_covers_arm_peak_and_average():
    """팔 DC-DC 정격은 24 V 레일 5축 (J2 제외) 동시 피크 295 W (J4·J5 0.65 N·m 1:45, 2026-11-07) 이상, 평균의 1.25배 이상."""
    assert pb.arm_peak_out_w() == pytest.approx(294.9, abs=1.0)
    assert pb.arm_peak_out_w() + pb.j2_peak_w() == pytest.approx(454.3, abs=1.0)
    assert pb.ARM_DCDC_RATED_W >= pb.arm_peak_out_w()
    assert pb.ARM_DCDC_RATED_W >= 1.25 * pb.ARM_WORK_W


def test_arm_rail_needs_clamp():
    """절연 DC-DC는 역송을 받지 못한다. 클램프가 없으면 팔 하강 회생으로 57D 소자 정격(30 V)에 수 ms 만에 닿는다."""
    r = pb.arm_rail_overvolt()
    assert r["t_57d_ms_no_clamp"] < 10.0
    assert r["ratio_42d"] <= pb.BUS_RATIO_LIMIT
    assert r["ratio_57d"] > pb.BUS_RATIO_LIMIT   # 남은 위험. 문서 4절


def test_drive_force_matches_doc():
    """문서: 15° 등판에 휠당 약 52 N (94 kg 기준, efficiency=1.0은 힘 × 속도)."""
    p = pb.drive_power_w(94.0, 1.0, 15.0, pb.CRR_DRY, efficiency=1.0)
    assert p / 6 == pytest.approx(52.0, abs=0.5)


def test_physical_peak_below_rated():
    assert pb.physical_peak_w("6WD") < pb.rated_peak_w("6WD")


def test_runtime_doc_figures():
    assert pb.s14_required_wh() == pytest.approx(800.0)
    assert pb.BATTERIES["m18_5ah_2s2p"].energy_wh == pytest.approx(360.0)
    assert pb.BATTERIES["m18_12ah_2s2p"].energy_wh == pytest.approx(864.0)
    assert pb.runtime_h("m18_12ah_2s2p") == pytest.approx(2.16)
    assert pb.runtime_h("m18_5ah_2s2p") == pytest.approx(0.90)


def test_runtime_usable_fraction_has_no_slack():
    """옛 후보 12 Ah는 90%만 써도 2시간에 못 미친다. 결정 5C의 이유."""
    assert pb.runtime_h("m18_12ah_2s2p", usable_fraction=0.9) < pb.S14_HOURS


def test_selected_pack_meets_s14_with_margin():
    """2026-11-09 사용자 결정: 10S6P Molicel P50B 1,080 Wh, 400 W에서 2.70 h (S14 ≥ 2). 80%여도 2.16 h. 팩 질량 6.3 kg (2026-11-14 항목 합, 이전 7.0).
    2026-11-08 S1 10S5P 900 Wh 는 2.25 h (80%면 1.80 h 로 미달)."""
    b = pb.BATTERIES[pb.SELECTED_BATTERY]
    assert pb.SELECTED_BATTERY == "liion_10s6p_p50b"
    assert b.energy_wh == pytest.approx(1080.0) and b.mass_kg == pytest.approx(6.3)
    assert b.series * 4.2 == pytest.approx(pb.V_FULL_PACK)
    assert b.series * 3.0 == pytest.approx(pb.V_LOW)
    assert pb.runtime_h() == pytest.approx(2.70)
    assert pb.runtime_h(usable_fraction=0.8) >= pb.S14_HOURS
    assert pb.runtime_h("liion_10s5p_p50b") == pytest.approx(2.25)
    assert pb.runtime_h("liion_10s5p_p50b", usable_fraction=0.8) < pb.S14_HOURS


def test_pack_cell_current_within_class():
    """보조 포함 피크를 6병렬이 나눈다. 셀당 약 14 A, P50B 연속 60 A (25 A급 기준으로도 안)."""
    b = pb.BATTERIES[pb.SELECTED_BATTERY]
    assert pb.peak_current_a(include_aux=True) / b.parallel < 25.0
    assert pb.peak_current_a(include_aux=True) / b.parallel < pb.CELL_CONT_A


def test_assumptions_tagged():
    assert len(pb.ASSUMPTIONS) > 30
    for a in pb.ASSUMPTIONS:
        assert a["status"] in (pb.CONFIRMED, pb.PROVISIONAL), a["name"]
        assert a["source"], a["name"]


# --- E3 ---
def test_every_branch_meets_wire_and_fuse_rule():
    for r in pb.distribution().values():
        assert r.allowable_a >= 1.25 * r.branch.current_a, r.branch.name
        assert r.branch.current_a <= r.fuse_a <= r.allowable_a, r.branch.name


def test_every_path_within_drop_limit():
    for r in pb.distribution().values():
        assert r.path_drop_pct <= 3.0, r.branch.name
    assert pb.e3_max_drop_pct() <= 3.0


def test_drop_hand_calc():
    """주행 컨트롤러 분기 손계산: 2.5 mm², 편도 1.5 m, 70 °C, 8.11 A, 접촉 3 mΩ."""
    r_wire = 0.0172 * (1 + 0.00393 * 50) * 3.0 / 2.5
    expected = pb.DRIVE_RATED_W / 30.0 * (r_wire + 0.003)
    assert pb.distribution()["hub"].drop_v == pytest.approx(expected)
    assert pb.distribution()["hub"].fuse_a == 15


def test_current_arm_cable_fails_fuse():
    """cable_routing의 현재 2.5 mm²: 팔 24 V 트렁크는 25 A 퓨즈 협조를 못 한다.
    툴 36 V도 케이블이 3.1 m로 길어져 (2026-11-07) 2.5 mm²면 3.15%로 3% 기준을 넘는다. 그래서 4 mm² 유지."""
    fixed = pb.distribution(arm_mm2=2.5)
    assert not fixed["arm"].wire_ok
    assert not fixed["tool"].drop_ok
    assert fixed["tool"].path_drop_pct > 3.0
    assert pb.distribution()["tool"].mm2 == 4


def test_arm_trunk_on_24v_rail():
    """SD-500L-24 정격 21 A (2026-11-13): 퓨즈 30 A, 6 mm² (허용 35.5 A), 경로 강하 약 2.0%."""
    r = pb.distribution()["arm"]
    assert r.branch.current_a == pytest.approx(21.0)
    assert r.path_drop_pct == pytest.approx(100.0 * r.drop_v / 24.0)
    assert r.mm2 == 6
    assert r.fuse_a == 30
    assert r.wire_ok and r.drop_ok


def test_arm_trunk_4mm2_fails_at_21a():
    """21 A면 4 mm²는 강하(약 2.9%)는 3% 안이지만 퓨즈 30 A > 허용 27.8 A라 E3 규칙 미달. 16.7 A 시절에는 통과."""
    c = pb.arm_trunk_compare()
    assert not c[4.0]["wire_ok"] and c[4.0]["drop_ok"]
    assert c[4.0]["drop_pct"] == pytest.approx(2.92, abs=0.01)
    assert c[6.0]["wire_ok"] and c[6.0]["drop_pct"] == pytest.approx(2.03, abs=0.01)
    old = pb.arm_trunk_compare(current_a=400.0 / 24.0)
    assert old[4.0]["wire_ok"] and old[4.0]["drop_pct"] == pytest.approx(2.32, abs=0.01)


def test_precharge():
    pc = pb.precharge()
    assert pc["peak_a"] < 2.0
    assert pc["no_precharge_a"] < 2000.0   # 퓨즈 차단 용량 2 kA 요구의 근거
    assert pc["t_close_s"] < 1.0
    assert pc["no_precharge_a"] > 100 * pc["peak_a"]
    assert pc["contactor_close_a"] < pb.distribution()["main"].fuse_a


# --- E4 ---
def test_regen_power_hand_calc():
    c = pb.RegenCase()
    th = math.radians(15)
    assert pb.MASS_LIMIT == 140.0                                   # S11 2026-11-08
    assert c.peak_w == pytest.approx(0.6 * 140 * 9.81 * math.cos(th) * 1.0 * 0.85 + 60)
    assert c.steady_w == pytest.approx(140 * 9.81 * (math.sin(th) - 0.08 * math.cos(th)) * 0.85 + 60)
    assert c.stop_s == pytest.approx(1.0 / (9.81 * (0.6 * math.cos(th) - math.sin(th))))


def test_regen_friction_limited_through_gearbox():
    """감속기를 거꾸로 지나도 마찰 한계 제동에 필요한 모터 토크는 전류 제한 피크 (1.375 N·m) 의 약 32%다 (140 kg,
    감속비 32). '마찰이 상한' 가정이 유지된다.
    회생 효율 0.85는 감속기 역구동 0.85 × 모터 × 컨트롤러(≈ 0.70)보다 높아 여전히 보수적이다."""
    assert pb.regen_motor_torque_ratio() == pytest.approx(0.320, abs=0.005)
    assert pb.REGEN_EFF >= pb.GEAR_BACK_EFF * 0.87 * pb.HUB_CTRL_EFF


def test_chopper_can_absorb_peak():
    """140 kg 피크 회생 737 W 의 1.3 배 이상 (2.0 Ω, 968 W). 옛 2.2 Ω 이면 1.19 로 미달이라 바꿨다."""
    assert pb.overvolt_analytic()["chopper_margin"] >= pb.CHOPPER_MARGIN
    assert pb.CHOPPER_ON_V ** 2 / 2.2 / pb.RegenCase().peak_w < pb.CHOPPER_MARGIN
    assert pb.chopper_sizing()["continuous_w"] < 300.0          # 초퍼 저항 연속 정격 300 W 요구 안


def test_no_chopper_crosses_rating_within_milliseconds():
    a = pb.overvolt_analytic(chopper=False)
    assert a["ratio"] > 1.0
    assert a["t_rating_ms"] < 20.0


def test_50v_rating_cannot_meet_80_percent():
    """50 V × 0.8 = 40 V로 만충 전압 이하다. 초퍼 켜짐 전압은 팩보다 높아야 하므로 원리상 불가능."""
    assert 40.0 / 50.0 >= pb.BUS_RATIO_LIMIT
    assert pb.e4_overvolt_ratio(rating_v=50.0) > pb.BUS_RATIO_LIMIT


def test_60v_rating_meets_80_percent_with_chopper():
    """결정 4A: 주 버스 부품 60 V. 게이트 기본값이 이 조건이다."""
    assert pb.RATING_BUS_V == 60.0
    assert pb.e4_overvolt_ratio() == pytest.approx(pb.e4_overvolt_ratio(rating_v=60.0))
    assert pb.e4_overvolt_ratio(rating_v=60.0) <= pb.BUS_RATIO_LIMIT
    assert pb.e4_overvolt_ratio(rating_v=60.0, v0=40.0) <= pb.BUS_RATIO_LIMIT
    assert pb.e4_overvolt_ratio(rating_v=60.0, chopper=False) > pb.BUS_RATIO_LIMIT


def test_chopper_threshold_above_full_pack():
    v_charge = pb.V_FULL_PACK + pb.RegenCase().peak_w / pb.V_FULL_PACK * pb.R_PACK
    assert pb.CHOPPER_OFF_V > v_charge


def test_lfp_alternative_needs_higher_chopper():
    """LFP 12S 만충 43.8 V는 지금 초퍼 꺼짐 43 V보다 높다. 선정안에서 뺀 이유 중 하나."""
    assert pb.BATTERIES["lfp_12s_26ah"].v_full > pb.CHOPPER_OFF_V


@needs_ngspice
@pytest.mark.parametrize("v0", [40.0, 42.0])
def test_sim_with_chopper_matches_analytic(v0):
    sim = pb.run_regen_sim(chopper=True, v0=v0)
    assert sim["vmax"] == pytest.approx(pb.overvolt_analytic(True, v0)["vmax"], rel=0.01)
    assert sim["v_before_disconnect"] < pb.CHOPPER_OFF_V
    energy = pb.RegenCase().steady_w * 0.05 + pb.chopper_sizing()["stop_energy_j"]
    assert sim["chopper_energy_j"] == pytest.approx(energy, rel=0.05)


@needs_ngspice
def test_sim_without_chopper_matches_analytic():
    sim = pb.run_regen_sim(chopper=False)
    a = pb.overvolt_analytic(chopper=False)
    assert sim["vmax"] == pytest.approx(a["vmax"], rel=0.02)
    assert sim["t_rating_after_disconnect_ms"] == pytest.approx(a["t_rating_ms"], rel=0.1)


def test_gate_exprs_evaluate_like_calc_gate():
    """calc_gate.py는 eval(expr, {"math": math}, names)로 부른다. 같은 방식으로 실행해 본다."""
    prefix = "__import__('orchard_rover.power_budget').power_budget."
    values = {e: float(eval(prefix + e, {"math": math}, {})) for e in  # noqa: S307
              ("runtime_h()", "runtime_h('m18_12ah_2s2p')", "e3_max_drop_pct()",
               "e4_overvolt_ratio()", "e4_overvolt_ratio(rating_v=50.0)", "e7_margin_c()")}
    assert values["runtime_h()"] == pytest.approx(2.70)                # 10S6P P50B (2026-11-09)
    assert values["runtime_h('m18_12ah_2s2p')"] == pytest.approx(2.16)
    assert values["e3_max_drop_pct()"] <= 3.0
    assert values["e4_overvolt_ratio()"] == pytest.approx(0.734, abs=0.002)
    assert values["e4_overvolt_ratio(rating_v=50.0)"] == pytest.approx(0.881, abs=0.002)
    assert values["e7_margin_c()"] > 0.0


# --- E7 ---
def test_allowable_dissipation_hand_calc():
    area = 0.4 * 0.3 + 2 * 0.15 * (0.4 + 0.3)
    assert pb.box_area_m2() == pytest.approx(area)
    solar = 0.12 * 900 * 0.3
    assert pb.allowable_dissipation_w() == pytest.approx(5.5 * area * 20 - solar)
    assert pb.allowable_dissipation_w(shaded=True) == pytest.approx(5.5 * area * 20 - solar * 0.2)


def test_plain_sealed_box_fails():
    t = pb.box_thermal(sink_k_w=None, shaded=False)
    assert t["t_air_c"] > pb.AIR_LIMIT_C
    assert t["min_margin_c"] < 0.0


def test_conditioned_box_passes():
    t = pb.box_thermal(sink_k_w=pb.SINK_REQUIRED_K_W, shaded=True)
    assert t["t_air_c"] <= pb.AIR_LIMIT_C
    assert all(r["margin_c"] >= 0.0 for r in t["parts"])
    assert pb.SINK_REQUIRED_K_W <= pb.required_sink_k_w()


def test_sink_limit_is_boundary():
    limit = pb.required_sink_k_w()
    parts = pb.box_thermal(sink_k_w=limit, shaded=True)["parts"]
    assert min(r["margin_c"] for r in parts) == pytest.approx(0.0, abs=1e-6)


def test_brake_coil_reduction_restores_e7_margin():
    """휠 브레이크 코일 20 → 10 W로 조건안 여유가 1.0 → 9.3 °C (0.25 K/W). 2026-11-08 R9 로 방열판 0.33 K/W:
    차양 있으면 약 3.2 °C (통과), 차양 없으면 약 −4.5 °C (미달) → 차양 필수."""
    assert pb.e7_margin_c(pb.SINK_PREVIOUS_K_W) == pytest.approx(9.3, abs=0.2)
    assert pb.e7_margin_c() == pytest.approx(3.2, abs=0.2)
    assert pb.e7_margin_c(shaded=False) < 0.0
    assert pb.required_sink_k_w() == pytest.approx(0.374, abs=0.005)


def test_report_runs_without_sim():
    text = pb.report(run_sim=False)
    assert "2,539" in text and "1080" in text


def test_holdup_banks_charge_inrush_is_limited():
    """정전 유지 콘덴서 (2026-11-07): 100 ms 이상 유지, 충전 돌입 전류는 저항으로 5 A 이하."""
    b = pb.holdup_banks()
    for rail in ("24V_A", "J2_bus"):
        assert b[rail]["hold_s"] >= 0.1
        assert b[rail]["inrush_a"] <= 5.0
    assert b["24V_A"]["v_rating"] >= 1.25 * pb.ARM_CLAMP_V


# --- W3-b (2026-11-13): 24V_A 6 mm² + 팔 본딩선, 본딩 브레이드 ---
def _harness_module(name: str):
    import importlib.util
    import sys
    from pathlib import Path

    path = Path(__file__).resolve().parents[1] / "hardware" / "harness" / f"{name}.py"
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def test_arm_trunk_with_bond_conductor_fits_and_carries_21a():
    """6 mm² 24V_A와 1.5 mm² 본딩선을 넣어도 주름관 70 %, 드럼 굽힘, 두 층 감김 여유, 3회로 묶음 보정 허용 전류를 지킨다."""
    hm = _harness_module("harness_margin")
    t = hm.trunk_bonding_check()
    assert t["power_tube"] < t["tube_limit"] and t["signal_tube"] < t["tube_limit"]
    assert all(r["ok"] for r in t["bends"])
    assert t["outer_layer_min"] > 0.0
    rows = {(r["section"], r["circuit"]): r for r in t["ampacity"]}
    assert all(rows[(s, "24V_A")]["ok"] and rows[(s, "36V_T")]["ok"] for s in ("S1", "S2", "S3"))
    assert not rows[("S1", "24V_A 4 mm² (이전)")]["ok"]
    assert t["bond_r_ok"] and t["bond_r_075_ohm"] > 0.08          # 0.75 mm²는 기준 0.1 Ω에 여유가 거의 없다
    assert t["bond_min_mm2"][30.0] <= hm.BOND_COND.mm2
    yaml = hm.render_arm_yaml()
    assert '"6.0 RD", "6.0 BK"' in yaml and "1.5 GNYE" in yaml and "TG_J6" in yaml


def test_bonding_braids_meet_resistance_and_fault_size():
    ch = _harness_module("chassis_harness")
    plan = ch.bonding_plan()
    assert sum(b["qty"] for b in plan) == 17
    assert all(b["mm2"] >= 6.0 and b["r_mohm"] < 10.0 for b in plan)
    hm = _harness_module("harness_margin")
    assert hm.bond_min_mm2(125.0) <= ch.BRAID_MM2                # FU0 125 A 대용 I²t
