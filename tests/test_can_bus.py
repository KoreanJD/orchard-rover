"""WBS F6 CAN DBC와 F10 하네스 여유 판정 테스트."""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

import pytest

pytest.importorskip("cantools")

from orchard_rover import can_bus  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
HARNESS_SCRIPT = REPO / "hardware" / "harness" / "harness_margin.py"


@pytest.fixture(scope="module")
def harness():
    spec = importlib.util.spec_from_file_location("harness_margin", HARNESS_SCRIPT)
    module = importlib.util.module_from_spec(spec)
    import sys
    sys.modules["harness_margin"] = module   # dataclass가 모듈을 찾을 수 있어야 한다
    spec.loader.exec_module(module)
    return module


# --- 프레임 비트 수 ---
@pytest.mark.parametrize("dlc, extended, bits", [(8, False, 135), (8, True, 160), (4, True, 120), (2, False, 75), (0, False, 55)])
def test_frame_bits_matches_davis_formula(dlc, extended, bits):
    assert can_bus.frame_bits(dlc, extended) == bits


def test_frame_bits_without_stuffing_is_lower_bound():
    assert can_bus.frame_bits(8, False, worst_case_stuffing=False) == 111
    assert can_bus.frame_bits(8, True, worst_case_stuffing=False) == 131


def test_frame_bits_rejects_bad_dlc():
    with pytest.raises(ValueError):
        can_bus.frame_bits(9)


# --- DBC 구성 ---
def test_dbc_loads_strict_and_validates():
    result = can_bus.validate()
    assert result["issues"] == []


def test_dbc_is_ascii():
    can_bus.DBC_PATH.read_bytes().decode("ascii")


def test_dbc_has_required_nodes_and_messages():
    db = can_bus.load_database()
    names = {m.name for m in db.messages}
    assert {f"MKS_J{i}" for i in can_bus.MKS_JOINTS} <= names
    assert "MKS_J2" not in names                                   # J2는 DMA882-CAN, CANopen
    assert {"CANOPEN_NMT", "CANOPEN_SYNC", "J2_RPDO1", "J2_TPDO1", "J2_EMCY", "J2_SDO_RX", "J2_SDO_TX",
            "J2_HEARTBEAT", "MCU_CO_HEARTBEAT"} <= names
    for wheel in ("FL", "ML", "RL", "FR", "MR", "RR"):
        assert f"VESC_{wheel}_SET_RPM" in names
        assert f"VESC_{wheel}_STATUS" in names
    assert {"TOOL_CMD", "TOOL_STATUS", "IMU_ACCEL", "IMU_GYRO", "POWER_BUS", "SAFETY_HEARTBEAT"} <= names


def test_joint_and_wheel_rates_meet_g4_100hz():
    rates = {t.name: t.rate_hz for t in can_bus.traffic()}
    for i in can_bus.MKS_JOINTS:
        assert rates[f"MKS_J{i}.F5"] == 100.0
        assert rates[f"MKS_J{i}.31"] == 100.0
    assert rates["J2_RPDO1"] == rates["J2_TPDO1"] == rates["CANOPEN_SYNC"] == 100.0
    for wheel in ("FL", "ML", "RL", "FR", "MR", "RR"):
        assert rates[f"VESC_{wheel}_SET_RPM"] == 100.0
        assert rates[f"VESC_{wheel}_STATUS"] == 100.0


def test_heartbeat_detects_loss_inside_g3_100ms():
    message = can_bus.load_database().get_message_by_name("SAFETY_HEARTBEAT")
    assert message.cycle_time * 3 <= 100


def test_heartbeat_outranks_joint_frames_but_not_vesc():
    """표준 프레임끼리는 하트비트가 이긴다. VESC 확장 ID는 기저 11비트가 0이라 하트비트보다 앞선다."""
    db = can_bus.load_database()
    heartbeat = db.get_message_by_name("SAFETY_HEARTBEAT").frame_id
    assert all(db.get_message_by_name(f"MKS_J{i}").frame_id > heartbeat for i in can_bus.MKS_JOINTS)
    for name in ("CANOPEN_SYNC", "J2_EMCY", "J2_RPDO1", "J2_TPDO1"):
        assert db.get_message_by_name(name).frame_id > heartbeat, name
    vesc = db.get_message_by_name("VESC_FL_STATUS").frame_id
    assert vesc >> 18 == 0 < heartbeat


# --- 왕복 ---
def test_round_trip_all_messages():
    assert can_bus.round_trip_failures() == []


def test_vesc_status_matches_comm_can_layout():
    """comm_can.c: int32 rpm, int16 current ×10, int16 duty ×1000, 빅 엔디언."""
    message = can_bus.load_database().get_message_by_name("VESC_FL_STATUS")
    assert message.is_extended_frame
    assert message.frame_id == (9 << 8) | 11
    data = bytes.fromhex("000003E8FF8501F4")
    decoded = message.decode(data)
    assert decoded["erpm"] == 1000
    assert decoded["current"] == pytest.approx(-12.3)
    assert decoded["duty"] == pytest.approx(0.5)
    assert message.encode(decoded) == data


def test_vesc_set_rpm_frame():
    message = can_bus.load_database().get_message_by_name("VESC_RR_SET_RPM")
    assert message.frame_id == (3 << 8) | 16
    assert message.encode({"erpm": -1000}) == bytes.fromhex("FFFFFC18")


def test_mks_f5_matches_manual_example():
    """매뉴얼 11.4: 01 F5 02 58 02 00 40 00 92 (속도 600, acc 2, 좌표 0x4000, ID 1)."""
    data = can_bus.encode_mks("MKS_J1", {"mks_code": 0xF5, "f5_speed": 600, "f5_acc": 2, "f5_abs_axis": 0x4000}, frame_id=1)
    assert data == bytes.fromhex("F5025802004000" + "92")
    decoded = can_bus.decode_mks("MKS_J1", data, frame_id=1)
    assert decoded["f5_speed"] == 600
    assert decoded["f5_abs_axis"] == 0x4000


def test_mks_f6_matches_manual_example():
    """매뉴얼 10.1: 01 F6 81 40 02 BA (역방향, 속도 320, acc 2, ID 1)."""
    data = can_bus.encode_mks("MKS_J1", {"mks_code": 0xF6, "f6_dir": 1, "f6_speed": 320, "f6_acc": 2}, frame_id=1)
    assert data == bytes.fromhex("F6814002BA")


def test_mks_f7_stop_matches_manual_example():
    """매뉴얼 11.3.3: 01 F7 F8."""
    assert can_bus.encode_mks("MKS_J1", {"mks_code": 0xF7}, frame_id=1) == bytes.fromhex("F7F8")


def test_mks_encoder_response_negative_value():
    """매뉴얼 5.1.2 형식: 31H, int48, 체크섬."""
    data = can_bus.encode_mks("MKS_J3", {"mks_code": 0x31, "r31_value": -16384})
    assert len(data) == 8
    assert can_bus.decode_mks("MKS_J3", data)["r31_value"] == -16384


def test_mks_checksum_rejected_when_wrong():
    data = bytearray(can_bus.encode_mks("MKS_J1", {"mks_code": 0xF7}))
    data[-1] ^= 0xFF
    with pytest.raises(ValueError):
        can_bus.decode_mks("MKS_J1", bytes(data))


# --- J2 CANopen (DMA882-CAN) ---
def test_j2_canopen_ids_follow_predefined_connection_set():
    """CiA 301 미리 정한 연결 세트: EMCY 0x80+n, TPDO1 0x180+n, RPDO1 0x200+n, SDO 0x580/0x600+n, 하트비트 0x700+n."""
    db = can_bus.load_database()
    n = can_bus.J2_NODE_ID
    assert 1 <= n <= 127
    expect = {"J2_EMCY": 0x80 + n, "J2_TPDO1": 0x180 + n, "J2_RPDO1": 0x200 + n, "J2_SDO_TX": 0x580 + n,
              "J2_SDO_RX": 0x600 + n, "J2_HEARTBEAT": 0x700 + n, "CANOPEN_NMT": 0x000, "CANOPEN_SYNC": 0x080,
              "MCU_CO_HEARTBEAT": 0x700 + can_bus.CANOPEN_MASTER_NODE_ID}
    for name, fid in expect.items():
        assert db.get_message_by_name(name).frame_id == fid, name
    assert can_bus.canopen_issues() == []


def test_j2_unused_pdo_ids_do_not_collide():
    """쓰지 않는 TPDO2~4, RPDO2~4 기본 ID도 기존 프레임(툴 0x210, IMU 0x300, 전원 0x400)과 겹치지 않는다."""
    others = {m.frame_id for m in can_bus.load_database().messages if not m.is_extended_frame}
    for f in ("TPDO2", "RPDO2", "TPDO3", "RPDO3", "TPDO4", "RPDO4"):
        assert can_bus.cob_id(f) not in others, f


def test_nmt_never_passes_mks_broadcast_checksum():
    """NMT는 ID 0이다. MKS는 ID 0을 브로드캐스트로 받지만 체크섬 (0 + 명령) & 0xFF ≠ 노드 0x22라 버린다."""
    for command in can_bus.NMT_COMMANDS:
        data = can_bus.nmt_frame(command)
        assert data[1] == can_bus.J2_NODE_ID
        assert not can_bus.mks_accepts_broadcast(data), command
    assert can_bus.mks_accepts_broadcast(bytes([0x01, 0x01]))   # 노드 1이면 통과해 버린다 (그래서 피함)


def test_canopen_frames_round_trip_with_cantools():
    db = can_bus.load_database()
    rpdo = db.get_message_by_name("J2_RPDO1")
    data = rpdo.encode({"controlword": 0x000F, "target_position": -123456})
    assert data == bytes.fromhex("0F00") + (-123456).to_bytes(4, "little", signed=True)
    tpdo = db.get_message_by_name("J2_TPDO1")
    d = tpdo.decode(bytes.fromhex("3716") + (987654).to_bytes(4, "little", signed=True) + bytes.fromhex("1023"))
    assert d["statusword"] == 0x1637 and d["position_actual"] == 987654 and d["error_code"] == 0x2310
    assert db.get_message_by_name("CANOPEN_SYNC").length == 0


def test_sdo_expedited_download_bytes():
    """CiA 301: 4바이트 0x23, 2바이트 0x2B, 1바이트 0x2F. 인덱스 리틀 엔디언."""
    assert can_bus.sdo_download(0x6060, 0, 8, 1) == bytes.fromhex("2F60600008000000")
    assert can_bus.sdo_download(0x1017, 0, 100, 2) == bytes.fromhex("2B17100064000000")
    assert can_bus.sdo_download(0x1016, 1, (0x01 << 16) | 100, 4) == bytes.fromhex("2316100164000100")
    m = can_bus.load_database().get_message_by_name("J2_SDO_RX")
    d = m.decode(can_bus.sdo_download(0x60C2, 2, -3, 1))
    assert (d["sdo_cmd"], d["sdo_index"], d["sdo_subindex"], d["sdo_data"]) == (0x2F, 0x60C2, 2, 0xFD)


def test_j2_canopen_load_vs_old_mks_frames():
    """J2 CANopen: RPDO1 DLC 6 + TPDO1 DLC 8 + SYNC 100 Hz, MCU 하트비트 50 Hz, J2 하트비트 10 Hz = 3.44 %.
    MKS로 적었던 J2 (2.86 %)보다 0.58 % 늘었다."""
    assert can_bus.j2_load_percent() == pytest.approx(100.0 * (115 * 100 + 135 * 100 + 55 * 100 + 65 * 50 + 65 * 10)
                                                      / 1e6)
    assert can_bus.j2_mks_baseline_percent() == pytest.approx(38.95, abs=0.005)


# --- 버스 부하 ---
def test_bus_load_hand_calculation():
    """DBC 없이 손으로 합산한 값과 일치해야 한다."""
    joints = (5 * (135 * 100 * 2 + 75 * 10 + 85 * 10)           # MKS J1, J3~J6
              + 115 * 100 + 135 * 100 + 55 * 100               # J2 RPDO1, TPDO1, SYNC
              + 65 * 50 + 65 * 10)                             # MCU, J2 CANopen 하트비트
    wheels = 6 * (120 * 100 + 160 * 100 + 160 * 10 + 160 * 10)
    own = (95 * 50 * 2      # 하트비트 2종
           + 95 * 50 + 115 * 20   # 툴
           + 115 * 50 * 2   # IMU
           + 135 * 10 * 2)  # 전원 2종
    assert can_bus.bus_load_percent() == pytest.approx(100.0 * (joints + wheels + own) / 1e6)


def test_bus_load_within_f6_limit():
    assert can_bus.bus_load_percent() <= can_bus.LOAD_LIMIT_PERCENT


def test_split_bus_each_under_half_of_limit_plus_margin():
    split = can_bus.split_bus_load()
    assert split["arm"] < 25.0
    assert split["chassis"] < 25.0
    heartbeat = can_bus.frame_bits(4) * 50 / 1e4
    assert split["arm"] + split["chassis"] == pytest.approx(can_bus.bus_load_percent() + heartbeat)


def test_every_periodic_frame_assigned_to_segment():
    assert {t.bus for t in can_bus.traffic()} == {"arm", "chassis", "both"}


def test_gate_expression_evaluates_like_calc_gate():
    """calc_gate.py의 eval 환경(globals는 math만)에서 동작해야 한다."""
    expr = "__import__('orchard_rover.can_bus', fromlist=['bus_load_percent']).bus_load_percent()"
    assert float(eval(expr, {"math": math}, {})) == pytest.approx(can_bus.bus_load_percent())


# --- F10 하네스 ---
def test_every_joint_limit_has_positive_margin(harness):
    rows = harness.arm_margins()
    assert {r.name for r in rows} == {"J1_yaw", "J2_shoulder", "J3_elbow", "J4_roll", "J5_pitch", "J6_tool_roll"}
    for row in rows:
        assert row.margin_lo > 0, row
        assert row.margin_hi > 0, row
        assert row.margin_min > 0, row


def test_cable_routing_length_alone_has_no_margin(harness):
    """cable_len은 최악 각도의 필요 길이와 같다. 이 사실이 바뀌면 여유 추가량을 다시 정한다."""
    for row in harness.arm_margins():
        assert row.required_max == pytest.approx(row.cable_len, abs=0.5)


def test_margin_stays_positive_when_drum_wraps_in_two_layers(harness):
    """드럼 폭이 가닥을 한 층으로 다 눕히지 못하면 두 층으로 감긴다. 바깥 층 길이도 설치 길이 안이어야 한다."""
    assert harness.min_margin_outer_layer_mm() > 0


def test_chassis_pivots_have_positive_margin(harness):
    rows = harness.chassis_margins()
    assert len(rows) == 3 + 2
    assert all(r.margin_min > 0 for r in rows)


def test_harness_sections_sum_back_to_cable_routing_total(harness):
    assert harness.routing_total_mm() == pytest.approx(harness.routing_report_total_mm(), abs=1.0)


def test_min_margin_function_is_parameterless_positive(harness):
    assert harness.min_margin_mm() > 0


def test_every_drum_conductor_meets_bend_radius(harness):
    """F-048: 드럼 위 가닥마다 굽힘 반경 ≥ 계수 × OD (2026-11-06 드럼 이전·확대 후 17개 전부 통과).
    2026-11-18: 24V_A 6 mm² Ø6.4와 본딩선(S1~S5)을 넣어 20개. 가장 빠듯한 것은 J3 6 mm² (R 53.2 / 48.0)."""
    rows = harness.drum_bend_check()
    assert {r["joint"] for r in rows} == {"J2_shoulder", "J3_elbow", "J5_pitch"}
    assert len(rows) == 7 + 7 + 6
    assert sum("본딩선" in r["cable"] for r in rows) == 3
    j3_6 = next(r for r in rows if r["joint"] == "J3_elbow" and "6 mm²" in r["cable"])
    assert j3_6["margin"] == pytest.approx(5.2, abs=0.05)
    for row in rows:
        assert row["ok"], row
        assert row["factor"] >= 7.5, row          # 5×d(CF9)는 꼬임 구간에 못 써서 쓰지 않는다
        assert row["source"], row


def test_drum_rows_follow_harness_sections(harness):
    """드럼 판정 가닥은 하네스 구간(S3: J2·J3, S5: J5)과 같아야 한다. J2 버스선은 JB2에서 끝나 드럼에 없다."""
    from orchard_rover.cable_routing import SECTIONS

    rows = harness.drum_bend_check()
    for joint, sec in (("J2_shoulder", "S3"), ("J3_elbow", "S3"), ("J5_pitch", "S5")):
        assert [r["cable"] for r in rows if r["joint"] == joint] == [c.name for c in SECTIONS[sec]]
    assert not any("J2 버스" in r["cable"] for r in rows)


def test_drums_sit_in_free_space_of_arm_cad():
    """드럼 슬랩이 CAD의 빈 자리에 있어야 한다 (2026-11-06 확인: 옛 J2는 가스 스프링 평면, 옛 J3는 감속기 안)."""
    from orchard_rover.arm_assembly import PLATE_T, gas_spring_y, upper_plate_y
    from orchard_rover.cable_routing import DRUMS
    from orchard_rover.shoulder_joint import (ADAPTER_T, ShoulderParams, adapter_radius, elbow_params,
                                              joint_stack_length)
    from orchard_rover.wrist_joint import WristParams

    p2, p3 = ShoulderParams(), elbow_params()
    lo = {k: d.y_center - d.width / 2 for k, d in DRUMS.items()}
    hi = {k: d.y_center + d.width / 2 for k, d in DRUMS.items()}
    # J2: J1 브라켓(Y −ADAPTER_T~0)과 상완 측판(+Y 면) 사이, 가스 스프링 실린더(r11) 평면에서 떨어져
    assert hi["J2"] <= -ADAPTER_T
    assert lo["J2"] >= upper_plate_y(p2) + PLATE_T
    assert lo["J2"] > gas_spring_y(p2) + p2.gs_spec.d_cyl / 2
    assert DRUMS["J2"].radius > adapter_radius(p2)          # 링 하우징 Ø165 위 라이너
    # J3: 전완판 +Y 면(J3 모터 전면) 바깥, J3 모터 57각 모서리 밖
    assert lo["J3"] >= upper_plate_y(p2) + PLATE_T + joint_stack_length(p3)
    assert DRUMS["J3"].radius - 6.0 > 57.0 / 2 * 2 ** 0.5
    # J5: 요크 −Y 치크 바깥
    w = WristParams()
    assert hi["J5"] <= -(w.wrist_block[1] / 2 + 2 + 12)


def test_channel_tubes_fill_below_70_percent():
    """상완 채널 주름관 Ø20 2본 (전원관, 신호관), 각각 70% 이하."""
    from orchard_rover.cable_routing import CAMERA, POWER, TOOL, TRUNK, bundle_od

    assert bundle_od(POWER) < 20.0 * 0.7
    assert bundle_od(TRUNK + TOOL + CAMERA) < 20.0 * 0.7


def test_sections_carry_6mm2_trunk_and_bond_wire():
    """2026-11-18: 24V_A S1~S3 2×6 mm², JB3부터 2×0.75 mm², 본딩선 1.5 mm²는 S1~S5 (H-A1, H-A11)."""
    from orchard_rover.cable_routing import BOND, P24_075, P24_6, SECTIONS, sections_before_2026_11_13

    for sec, conds in SECTIONS.items():
        assert (P24_6 in conds) == (sec in ("S1", "S2", "S3")), sec
        assert (P24_075 in conds) == (sec in ("S4", "S5")), sec
        assert (BOND in conds) == (sec != "S6"), sec
    assert P24_6.qty == 2 and P24_6.mm2 == 6.0 and BOND.qty == 1
    old = sections_before_2026_11_13()
    assert all(BOND not in c and P24_6 not in c for c in old.values())


def test_base_connector_takes_6mm2_24v_a(harness):
    """X_BASE 24V_A는 DTHD 사이즈 8 단극 (8~10 AWG, 60 A). DTP 사이즈 12 (12~14 AWG, 25 A)는 6 mm²·30 A 퓨즈를 못 받는다."""
    assert "DTHD 1P size 8" in harness.X_BASE_TYPE
    assert "DTP 4P" not in harness.X_BASE_TYPE
    assert harness.X_BASE_TYPE in harness.render_arm_yaml()
    assert (REPO / "hardware" / "harness" / "arm_harness.yml").read_text(encoding="utf-8") == harness.render_arm_yaml()


def test_doc_table_matches_computed_lengths(harness):
    text = (REPO / "docs" / "harness-list.md").read_text(encoding="utf-8")
    for row in harness.arm_margins():
        assert f"| {row.name} |" in text
        assert f"| {row.installed:.0f} |" in text
    for name, length in harness.arm_sections().items():
        assert f"| {name} |" in text
        assert f"{length:.0f}" in text


def test_wireviz_yaml_uses_computed_lengths(harness):
    assert harness.ARM_YAML.exists()
    assert harness.render_arm_yaml() == harness.ARM_YAML.read_text(encoding="utf-8")


def test_harness_fuses_meet_e3_rule(harness):
    """분기·구간마다 허용 전류 ≥ 1.25 × 전류, 전류 ≤ 퓨즈 ≤ 허용 (E3)."""
    rows = harness.fuse_checks()
    assert {f"T_J{i}" for i in range(1, 7)} <= {r.name.split()[-1] for r in rows}
    for row in rows:
        assert row.ok, row
        assert row.fuse_a >= row.rule_fuse_a, row


def test_j2_driver_fed_from_main_bus_not_24v_a(harness):
    """2026-11-06 결정: J2 드라이버만 주 버스 직결. J2 버스선은 JB2에서 끝나 드럼 구간에 들어가지 않는다."""
    text = harness.render_arm_yaml()
    assert "- JB2: [16, 17, 3, 4, 7]\n    - T_J2" in text
    assert "- JB2: [1, 2, 3, 4, 7]\n    - T_J2" not in text
    s3 = text.split("  S3:")[1].split("  S4:")[0]
    assert "1.5 PK" not in s3


def test_driver_taps_within_stub_limit(harness):
    """2026-11-07: J3 모터 +37 (+Y), J5 적층 +Y 204 에도 접속함 → 드라이버 분기가 150 mm 이하 (H-A7)."""
    from orchard_rover.cable_routing import TAP_MAX_MM, tap_lengths

    assert set(tap_lengths()) == {"J3", "J4", "J5", "J6"}
    for joint, length in harness.tap_installed_mm().items():
        assert length <= TAP_MAX_MM, joint
        assert length >= tap_lengths().get(joint, 0.0), joint
    assert "  T_J5:\n    category: bundle\n    length: 0.140" in harness.render_arm_yaml()


def test_j4_twist_clamps_fit_forearm_after_housing_move():
    """2026-11-07 J4 하우징 +12 (튜브 74 mm): 회전 클램프는 전완 튜브 위 (요크 앞), 꼬임 직선 200 mm 유지."""
    from orchard_rover.cable_routing import J4_TWIST_LEN, define_routes
    from orchard_rover.wrist_joint import WristParams

    w = WristParams()
    x_housing_end = w.x_j3 + w.j4_offset + 80.0                  # j4_housing X 682~762
    x_yoke = w.x_flange - w.flange_t - w.j6_len - w.wrist_block[0] - w.j5_yoke_len
    j4 = {r.name: r for r in define_routes()}["J4_roll"]
    assert x_housing_end < j4.clamp_moving[0] < x_yoke
    assert j4.clamp_moving[0] - j4.clamp_fixed[0] == pytest.approx(J4_TWIST_LEN)


def test_upper_rail_clamps_sit_on_rail():
    """상완 레일 위 클램프 (J2 회전, J3 고정) 는 레일 구간 X RAIL_END_J2 ~ UPPER_LEN − RAIL_END 안 (2026-11-07 105~415)."""
    from orchard_rover.arm_assembly import RAIL_END, RAIL_END_J2, UPPER_LEN
    from orchard_rover.cable_routing import define_routes

    r = {rt.name: rt for rt in define_routes()}
    for x in (r["J2_shoulder"].clamp_moving[0], r["J3_elbow"].clamp_fixed[0]):
        assert RAIL_END_J2 <= x <= UPPER_LEN - RAIL_END
