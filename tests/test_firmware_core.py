"""MCU 펌웨어 코어(WBS G3, G11, G12)와 CAN DBC(F6) 호스트 시험.

firmware/core 의 이식형 C 코드를 gcc로 빌드해 firmware/tests/test_core.c 를 돌린다.
네이티브 gcc/cc/clang이 없으면 WSL의 gcc를 쓰고, 둘 다 없으면 건너뛴다.
시간은 모두 시뮬레이션 시간이다. 하드웨어 항목(릴레이, 브레이크 체결)은 safety-circuit.md 5절 추정값이다.

west build(Zephyr, nucleo_g474re)는 오래 걸려 기본으로 건너뛴다. ORC_WEST_BUILD=1 이면 돌린다.

빌드 단계 (2026-11-19 범위 변경): 같은 소스를 -DORC_PHASE=2 (팔 + 가위, 기존 시험) 와 -DORC_PHASE=1
(측면 예초 장치·운반·순찰, SF-15 시험) 로 두 번 빌드한다. Zephyr 기본은 1차 (CONFIG_ORC_PHASE=1).
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent
FW = REPO / "firmware"
DBC_MAIN = REPO / "hardware" / "can" / "orchard.dbc"
DBC_SBC = REPO / "hardware" / "can" / "orchard_sbc.dbc"
CFLAGS = ["-std=c99", "-O1", "-Wall", "-Wextra", "-Wpedantic", "-Wshadow", "-Werror"]


# ---------------------------------------------------------------------------
# 빌드
# ---------------------------------------------------------------------------
def _wsl_path(p: Path) -> str:
    s = str(p.resolve())
    if re.match(r"^[A-Za-z]:\\", s):
        return "/mnt/" + s[0].lower() + s[2:].replace("\\", "/")
    return s.replace("\\", "/")


def _sources() -> list[Path]:
    return sorted((FW / "core" / "src").glob("*.c")) + [FW / "tests" / "test_core.c"]


class Runner:
    """빌드한 시험 프로그램을 실행한다 (네이티브 또는 WSL)."""

    def __init__(self, argv_prefix: list[str], exe: str, wsl: bool):
        self.prefix, self.exe, self.wsl = argv_prefix, exe, wsl

    def run(self, *args: str, timeout: float = 300) -> subprocess.CompletedProcess:
        if self.wsl:
            cmd = " ".join([self.exe, *[_sh(a) for a in args]])
            argv = [*self.prefix, cmd]
        else:
            argv = [self.exe, *args]
        return subprocess.run(argv, capture_output=True, text=True, timeout=timeout, encoding="utf-8", errors="replace")


def _sh(a: str) -> str:
    return "'" + a.replace("'", "'\\''") + "'"


def _native_compiler() -> str | None:
    for cc in ("gcc", "cc", "clang"):
        path = shutil.which(cc)
        if path:
            return path
    return None


def _wsl_has_gcc() -> bool:
    if sys.platform != "win32" or shutil.which("wsl") is None:
        return False
    try:
        r = subprocess.run(["wsl", "-e", "bash", "-lc", "command -v gcc"], capture_output=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return r.returncode == 0 and r.stdout.strip() != b""


def _build(tmp_path_factory, phase: int) -> Runner:
    cc = _native_compiler()
    inc = ["-I" + str(FW / "core" / "include"), "-I" + str(FW / "tests")]
    if cc:
        out = tmp_path_factory.mktemp("fw") / (f"test_core_p{phase}" + (".exe" if os.name == "nt" else ""))
        r = subprocess.run([cc, *CFLAGS, f"-DORC_PHASE={phase}", *inc, *map(str, _sources()), "-lm", "-o", str(out)],
                           capture_output=True, text=True)
        assert r.returncode == 0, r.stderr
        return Runner([], str(out), wsl=False)
    if _wsl_has_gcc():
        exe = f"/tmp/orchard_fw_test_core_p{phase}"
        src = " ".join(_sh(_wsl_path(p)) for p in _sources())
        incs = " ".join(_sh("-I" + _wsl_path(FW / d)) for d in ("core/include", "tests"))
        san = "-fsanitize=address,undefined -fno-omit-frame-pointer"
        cmd = f"gcc {' '.join(CFLAGS)} -DORC_PHASE={phase} {san} {incs} {src} -lm -o {exe}"
        r = subprocess.run(["wsl", "-e", "bash", "-lc", cmd], capture_output=True, text=True, timeout=300)
        assert r.returncode == 0, r.stderr
        return Runner(["wsl", "-e", "bash", "-lc"], exe, wsl=True)
    pytest.skip("C 컴파일러 없음 (네이티브 gcc/cc/clang, WSL gcc 모두 없음)")


@pytest.fixture(scope="module")
def runner(tmp_path_factory) -> Runner:
    """2차 구성 (팔 + 가위): 2026-11-19 전에 쓴 시험 전부."""
    return _build(tmp_path_factory, 2)


@pytest.fixture(scope="module")
def runner_p1(tmp_path_factory) -> Runner:
    """1차 구성 (측면 예초 장치, 운반, 순찰)."""
    return _build(tmp_path_factory, 1)


@pytest.fixture(scope="module")
def unit_run_p1(runner_p1):
    return runner_p1.run()


@pytest.fixture(scope="module")
def timings_p1(unit_run_p1) -> dict[str, tuple[int, int]]:
    out = {}
    for line in unit_run_p1.stdout.splitlines():
        if line.startswith("TIMING "):
            _, name, measured, limit = line.split()
            out[name] = (int(measured), int(limit))
    return out


@pytest.fixture(scope="module")
def unit_run(runner):
    r = runner.run()
    return r


@pytest.fixture(scope="module")
def timings(unit_run) -> dict[str, tuple[int, int]]:
    out = {}
    for line in unit_run.stdout.splitlines():
        if line.startswith("TIMING "):
            _, name, measured, limit = line.split()
            out[name] = (int(measured), int(limit))
    return out


@pytest.fixture(scope="module")
def dump(runner) -> list[dict]:
    r = runner.run("--dump")
    assert r.returncode == 0, r.stderr
    return [json.loads(line) for line in r.stdout.splitlines() if line.startswith("{")]


@pytest.fixture(scope="module")
def dbs():
    cantools = pytest.importorskip("cantools")
    return {
        "orchard.dbc": cantools.database.load_file(str(DBC_MAIN), strict=True, encoding="ascii"),
        "orchard_sbc.dbc": cantools.database.load_file(str(DBC_SBC), strict=True, encoding="ascii"),
    }


# ---------------------------------------------------------------------------
# 단위 시험 전체
# ---------------------------------------------------------------------------
def test_unit_tests_pass(unit_run):
    tail = "\n".join(unit_run.stdout.splitlines()[-40:])
    assert unit_run.returncode == 0, tail + unit_run.stderr
    assert "SUMMARY" in unit_run.stdout
    assert " failures=0" in unit_run.stdout
    assert not re.search(r"^FAIL ", unit_run.stdout, re.M)


def test_phase1_unit_tests_pass(unit_run_p1):
    tail = "\n".join(unit_run_p1.stdout.splitlines()[-40:])
    assert unit_run_p1.returncode == 0, tail + unit_run_p1.stderr
    assert " failures=0" in unit_run_p1.stdout
    assert not re.search(r"^FAIL ", unit_run_p1.stdout, re.M)


# 1차 (SF-15 등) 요구값. 낮추지 않는다. 헤드 정지 3 s 는 제안값, 관성 정지 감속은 시뮬레이션 가정 (J7-15 측정)
REQUIRED_LIMITS_P1 = {
    "P1_SF-02_link_loss_to_electric_brake_cmd": 200,
    "P1_SF-02_link_loss_to_spring_brake_engaged": 200,
    "P1_SF-03_comm_loss_worst_to_safe_stop": 100,
    "P1_SF-08_slide_off_stow_to_drive_cmd_zero": 100,
    "P1_SF-01_chain_open_to_MCU_stop_entry": 10,
    "P1_SF-12_slide_drive_fault_to_stop": 100,
    "P1_SF-12_head_overtemp_to_stop": 100,
    "SF-15_hold_release_to_head_brake_cmd": 200,
    "SF-15_link_loss_to_head_brake_cmd": 200,
    "SF-15_swing_to_slide_hold_and_head_brake": 100,
    "SF-15_head_standstill_after_release": 3000,
    "SF-15_head_standstill_after_link_loss": 3000,
    "SF-15_head_standstill_after_swing_trip": 3000,
    "SF-15_head_standstill_after_estop_coast": 3000,
    "SF-15_feeler_to_dodge_clear": 980,    # weeder.dodge_check: (550-80-175-50)/0.25 = 980 ms (감지 50 ms 포함)
}


@pytest.mark.parametrize("name, limit", sorted(REQUIRED_LIMITS_P1.items()))
def test_phase1_timing_limits(timings_p1, name, limit):
    assert name in timings_p1
    measured, used_limit = timings_p1[name]
    assert used_limit == limit
    assert measured <= limit


def test_phase1_comm_sources_within_g3(timings_p1):
    names = [k for k in timings_p1 if k.startswith("P1_SF-03_") and "worst" not in k]
    assert len(names) == 12   # 순찰 10 (SBC, 전원, IMU, VESC 6, 슬라이드) + 예초 중 슬라이드·헤드
    assert max(timings_p1[n][0] for n in names) <= 100


def test_every_timing_within_limit(timings):
    assert timings, "TIMING 줄이 없다"
    over = {k: v for k, v in timings.items() if v[0] > v[1]}
    assert over == {}


# 요구값은 낮추지 않는다: 시험 프로그램이 쓰는 한계가 문서 요구값과 같아야 한다.
REQUIRED_LIMITS = {
    "SF-02_link_loss_to_electric_brake_cmd_age0": 200,     # G11
    "SF-02_link_loss_to_spring_brake_engaged_age0": 200,   # G11, 하드웨어 추정 포함
    "SF-02_link_loss_to_spring_brake_engaged_age30": 200,
    "SF-03_comm_loss_worst_to_safe_stop": 100,             # G3
    "SF-03_task_stall_to_SR_open": 100,                    # G3 워치독
    "SF-01_cat1_arm_brake_engaged_before_SR_delay": 250,   # 범주 1 지연 0.25 s
    "S19_button_to_brake_start_hw_budget": 200,            # S19
    "SF-04_undervoltage_to_brake_engaged": 500,
    "SF-05_imu_loss_to_stop": 100,
    "SF-06_charger_to_drive_permit_off": 100,
    "SF-08_unstowed_to_drive_cmd_zero": 100,
    "SF-09_hold_release_to_tool_power_off": 200,
    "SF-09_link_loss_to_tool_power_off": 200,
    "SF-10_trust_loss_to_joint_stop": 100,
    "SF-11_status_frame_period": 500,
    "SF-12_overvoltage": 100,
    "SF-12_overcurrent": 100,
    "SF-12_overtemp_fet": 100,
    "SF-12_driver_fault": 100,
}


@pytest.mark.parametrize("name, limit", sorted(REQUIRED_LIMITS.items()))
def test_timing_limits_match_requirements(timings, name, limit):
    assert name in timings
    measured, used_limit = timings[name]
    assert used_limit == limit
    assert measured <= limit


def test_requirement_values_still_in_docs():
    """요구값이 문서에서 바뀌면 이 시험의 한계도 다시 본다."""
    sf = (REPO / "docs" / "safety-functions.md").read_text(encoding="utf-8")
    assert "끊긴 뒤 200 ms 안에 정지 동작 시작(G11" in sf
    assert "100 ms 안에 안전 정지 진입(G3)" in sf
    circuit = (REPO / "docs" / "safety-circuit.md").read_text(encoding="utf-8")
    assert "| 범주 1 지연 (팔, C안) | 250 |" in circuit


def test_link_loss_margin_report(timings):
    """G11 소프트웨어 경로: 스프링 체결까지 포함해도 200 ms 안. 여유를 기록용으로 확인."""
    sw, _ = timings["SF-02_link_loss_to_electric_brake_cmd_age0"]
    spring, _ = timings["SF-02_link_loss_to_spring_brake_engaged_age0"]
    assert sw <= 70
    assert spring <= 200 - 30


def test_all_comm_sources_within_g3(timings):
    names = [k for k in timings if re.match(r"SF-03_comm_loss_src\d+_to_safe_stop", k)]
    assert len(names) == 16  # POWER_BUS 제외 전 수신원
    assert max(timings[n][0] for n in names) <= 100


# ---------------------------------------------------------------------------
# F6: 펌웨어가 쓰는 메시지와 DBC 대조
# ---------------------------------------------------------------------------
def _crc8_j1850(data: bytes, crc: int = 0xFF) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def e2e_crc(frame_id: int, payload: bytes) -> int:
    """payload 는 CRC 바이트를 뺀 데이터."""
    return _crc8_j1850(bytes([frame_id & 0xFF, (frame_id >> 8) & 0xFF]) + payload) ^ 0xFF


def test_firmware_message_table_matches_dbc(dump, dbs):
    rows = [d for d in dump if "table" in d]
    assert len(rows) >= 50
    for row in rows:
        db = dbs[row["dbc"]]
        m = db.get_message_by_name(row["table"])
        assert m.frame_id == row["id"], row
        assert m.is_extended_frame == row["ext"], row
        assert m.length == row["dlc"], row
        sender = "MCU" if row["tx"] else None
        if sender:
            assert "MCU" in m.senders, row


def test_dbc_messages_on_mcu_buses_are_all_handled(dump, dbs):
    """MCU가 받는 쪽으로 적힌 주기 메시지 중 펌웨어 표에 없는 것을 찾는다 (자이로는 의도적으로 안 씀)."""
    handled = {d["table"] for d in dump if "table" in d}
    unused_ok = {"IMU_GYRO"}
    for name, db in dbs.items():
        for m in db.messages:
            to_mcu = any("MCU" in s.receivers for s in m.signals)
            if to_mcu and m.name not in handled:
                assert m.name in unused_ok, f"{name}:{m.name} 미처리"


@pytest.mark.parametrize("which", ["SAFETY_HEARTBEAT", "MCU_STATUS", "MCU_SNAPSHOT", "MCU_LOG_A", "MCU_LOG_B",
                                   "TOOL_CMD", "VESC_FL_SET_RPM", "VESC_MR_SET_CURRENT_BRAKE", "MKS_J1", "MKS_J3",
                                   "J2_RPDO1", "J2_SDO_RX", "CANOPEN_NMT", "CANOPEN_SYNC", "MCU_CO_HEARTBEAT",
                                   "MCU_JOINT_A", "MCU_WHEEL_B", "MCU_DRIVER", "MCU_WEEDER", "SLIDE_RPDO1",
                                   "SLIDE_SDO_RX", "VESC_HEAD_SET_RPM", "VESC_HEAD_SET_CURRENT_BRAKE"])
def test_firmware_encoded_frames_decode_with_cantools(dump, dbs, which):
    frames = {d["frame"]: d for d in dump if "frame" in d}
    f = frames[which]
    sbc_names = {m.name for m in dbs["orchard_sbc.dbc"].messages}
    db = dbs["orchard_sbc.dbc"] if which in sbc_names else dbs["orchard.dbc"]
    m = db.get_message_by_name(which)
    data = bytes.fromhex(f["data"])
    assert len(data) == f["dlc"]
    if which.startswith("MKS_"):
        decoded = m.decode(data, decode_choices=False, allow_truncated=True)
        assert data[-1] == (m.frame_id + sum(data[:-1])) & 0xFF
    else:
        decoded = m.decode(data, decode_choices=False)
    for key, value in f["expect"].items():
        assert decoded[key] == pytest.approx(value, abs=1e-6), (which, key, decoded)
    if which in ("SAFETY_HEARTBEAT", "MCU_STATUS", "MCU_SNAPSHOT", "TOOL_CMD", "MCU_JOINT_A", "MCU_WHEEL_B",
                 "MCU_DRIVER", "MCU_WEEDER"):
        assert data[-1] == e2e_crc(m.frame_id, data[:-1])


def _encode(db, name: str, values: dict, counter_crc: bool = True) -> bytes:
    m = db.get_message_by_name(name)
    sig = {s.name: 0 for s in m.signals}
    sig.update(values)
    data = bytearray(m.encode(sig, strict=True))
    if counter_crc:
        data[-1] = e2e_crc(m.frame_id, bytes(data[:-1]))
    return bytes(data)


def test_firmware_decoders_match_cantools_encoding(runner, dbs):
    sbc, main = dbs["orchard_sbc.dbc"], dbs["orchard.dbc"]
    cases = [
        ("SBC_OP_DRIVE", _encode(sbc, "SBC_OP_DRIVE", {"counter": 5, "request": 3, "deadman": 1, "tool_hold": 0,
                                                       "v": -0.731, "w": 0.25, "op_age": 12}),
         {"e2e": 1, "request": 3, "deadman": 1, "tool_hold": 0, "v": -731, "w": 250, "op_age": 12}),
        ("SBC_OP_ARM_A", _encode(sbc, "SBC_OP_ARM_A", {"counter": 1, "j1_target": -179.99, "j2_target": 89.5,
                                                       "j3_target": -120.0}),
         {"e2e": 1, "first": 0, "t0": -17999, "t1": 8950, "t2": -12000}),
        ("SBC_OP_ARM_B", _encode(sbc, "SBC_OP_ARM_B", {"counter": 2, "j4_target": 1.0, "j5_target": -110.0,
                                                       "j6_target": 180.0}),
         {"e2e": 1, "first": 3, "t0": 100, "t1": -11000, "t2": 18000}),
        ("SBC_HEARTBEAT", _encode(sbc, "SBC_HEARTBEAT", {"counter": 9, "sbc_state": 4}), {"e2e": 1, "sbc_state": 4}),
        ("SBC_LOG_REQ", _encode(sbc, "SBC_LOG_REQ", {"ring": 1, "from_seq": 4660, "count": 32}, counter_crc=False),
         {"ring": 1, "from_seq": 4660, "count": 32}),
        ("VESC_ML_STATUS", _encode(main, "VESC_ML_STATUS", {"erpm": -1234, "current": -12.3, "duty": 0.5}, False),
         {"wheel": 1, "erpm": -1234, "current": -123}),
        ("VESC_RR_STATUS_4", _encode(main, "VESC_RR_STATUS_4", {"temp_fet": 61.2, "temp_motor": -5.5}, False),
         {"wheel": 5, "temp_fet": 612, "temp_motor": -55}),
        ("VESC_FR_STATUS_5", _encode(main, "VESC_FR_STATUS_5", {"v_in": 37.4}, False), {"wheel": 3, "v_in": 374}),
        ("SAFETY_POWER_HB", _encode(main, "SAFETY_POWER_HB", {"hb_counter": 3, "estop_chain_ok": 1, "k1_closed": 0,
                                                             "fault_flags": 6}),
         {"estop_chain_ok": 1, "k1_closed": 0, "fault_flags": 6}),
        ("POWER_BUS", _encode(main, "POWER_BUS", {"v_bus": 37.12, "i_bus": -45.6, "soc": 80, "t_batt": -7,
                                                  "v_24": 24.0, "fault_flags": 2}, False),
         {"v_bus": 3712, "i_bus": -456, "t_batt": -70, "fault_flags": 2}),
        ("POWER_BRANCH", _encode(main, "POWER_BRANCH", {"t_box": 48}, False), {"t_box": 480}),
        ("IMU_ACCEL", _encode(main, "IMU_ACCEL", {"ax": 2.539, "ay": -0.5, "az": 9.476}, False),
         {"ax": 2539, "ay": -500, "az": 9476}),
        ("TOOL_STATUS", _encode(main, "TOOL_STATUS", {"tool_state": 2, "tool_current": 3.5, "tool_temp": 41,
                                                      "fault_flags": 1}),
         {"tool_state": 2, "tool_temp": 410, "fault_flags": 1}),
    ]
    # J2 CANopen (DMA882-CAN): cantools 인코딩 → 펌웨어 디코더
    cases += [
        ("J2_TPDO1", _encode(main, "J2_TPDO1", {"statusword": 0x1637, "position_actual": -416667,
                                                "error_code": 0x2310}, False),
         {"statusword": 0x1637, "position_actual": -416667, "error_code": 0x2310}),
        ("J2_EMCY", _encode(main, "J2_EMCY", {"emcy_error_code": 0x7500, "emcy_error_register": 0x11}, False),
         {"emcy_error_code": 0x7500, "emcy_error_register": 0x11}),
        ("J2_HEARTBEAT", _encode(main, "J2_HEARTBEAT", {"nmt_state": 0x7F}, False), {"nmt_state": 0x7F}),
        ("J2_SDO_TX", _encode(main, "J2_SDO_TX", {"sdo_cmd": 0x80, "sdo_index": 0x6060, "sdo_subindex": 0,
                                                  "sdo_data": 0x06090030}, False),
         {"sdo_cmd": 0x80, "sdo_index": 0x6060, "sdo_subindex": 0, "sdo_data": 0x06090030}),
    ]
    # 1차 예초 장치
    cases += [
        ("SBC_OP_WEED", _encode(sbc, "SBC_OP_WEED", {"counter": 4, "slide_target": 595, "head_rpm": 4000}),
         {"e2e": 1, "slide_target": 595, "head_rpm": 4000}),
        ("SLIDE_TPDO1", _encode(main, "SLIDE_TPDO1", {"statusword": 0x1637, "position_actual": -98765,
                                                      "error_code": 0}, False),
         {"statusword": 0x1637, "position_actual": -98765, "error_code": 0}),
        ("SLIDE_TPDO2", _encode(main, "SLIDE_TPDO2", {"digital_inputs": 0x00030004}, False), {"digital_inputs": 0x30004}),
        ("SLIDE_HEARTBEAT", _encode(main, "SLIDE_HEARTBEAT", {"nmt_state": 5}, False), {"nmt_state": 5}),
        ("VESC_HEAD_STATUS", _encode(main, "VESC_HEAD_STATUS", {"erpm": 28000, "current": 9.7, "duty": 0.6}, False),
         {"erpm": 28000, "current": 97}),
        ("VESC_HEAD_STATUS_4", _encode(main, "VESC_HEAD_STATUS_4", {"temp_fet": 55.5, "temp_motor": 71.2}, False),
         {"temp_fet": 555, "temp_motor": 712}),
    ]
    mks = bytearray([0x31, 0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00, 0])
    mks[7] = (0x104 + sum(mks[:7])) & 0xFF
    cases.append(("MKS_J4", bytes(mks), {"joint": 3, "r31_value": -16384}))
    args = []
    for name, data, _ in cases:
        args += [name, data.hex().upper()]
    r = runner.run("--decode", *args)
    assert r.returncode == 0, r.stderr
    lines = [json.loads(x) for x in r.stdout.splitlines() if x.startswith("{")]
    assert len(lines) == len(cases)
    for (name, _, expect), got in zip(cases, lines):
        assert "error" not in got, name
        for k, v in expect.items():
            assert got[k] == v, (name, k, got)


def test_e2e_crc_reference_vector():
    """CRC-8/SAE-J1850 확인값: '123456789' -> 0x4B."""
    assert _crc8_j1850(b"123456789") ^ 0xFF == 0x4B


# ---------------------------------------------------------------------------
# F6: 버스 부하 (cantools, 1 Mbit/s, 최악 비트 스터핑)
# ---------------------------------------------------------------------------
def _frame_bits(dlc: int, extended: bool) -> int:
    g = 54 if extended else 34
    return g + 8 * dlc + 13 + (g + 8 * dlc - 1) // 4


def _sbc_load_percent(db, phase: int = 2) -> float:
    bits = 0.0
    for m in db.messages:
        ph = m.dbc.attributes["Phase"].value if m.dbc and "Phase" in m.dbc.attributes else ""
        if m.cycle_time and ph in ("", str(phase)):
            bits += _frame_bits(m.length, m.is_extended_frame) * 1000.0 / m.cycle_time
    return 100.0 * bits / 1e6


def test_bus_load_three_bus_layout(dbs):
    pytest.importorskip("cantools")
    from orchard_rover import can_bus

    single = can_bus.bus_load_percent()
    split = can_bus.split_bus_load()
    sbc = _sbc_load_percent(dbs["orchard_sbc.dbc"])
    assert single == pytest.approx(39.535, abs=0.001)  # 2026-11-13 J2 CANopen (MKS 때 38.95, +0.58)
    assert single <= can_bus.LOAD_LIMIT_PERCENT
    assert split["arm"] <= 25.0 and split["chassis"] <= 25.0
    assert sbc == pytest.approx(can_bus.sbc_bus_load_percent(2), abs=1e-9)
    assert sbc == pytest.approx(14.11, abs=0.01)       # SBC 링크(FDCAN3): 게이트웨이 피드백 100 Hz 5개 포함
    # 펌웨어 배치: FDCAN1 차체, FDCAN2 팔, FDCAN3 SBC. 셋 다 40 % 이하
    for load in (split["arm"], split["chassis"], sbc):
        assert load <= can_bus.LOAD_LIMIT_PERCENT
    # 1차 (2026-11-19): 팔 프레임 빠지고 예초 장치 (슬라이드 CANopen, 헤드 VESC) 가 비워진 팔 버스 (툴 버스) 로
    p1 = can_bus.split_bus_load(1)
    assert can_bus.bus_load_percent(1) == pytest.approx(28.60, abs=0.01)
    assert p1["arm"] == pytest.approx(7.985, abs=0.01) and p1["chassis"] == pytest.approx(21.09, abs=0.01)
    assert _sbc_load_percent(dbs["orchard_sbc.dbc"], 1) == pytest.approx(10.06, abs=0.01)
    assert can_bus.bus_load_percent() == max(single, can_bus.bus_load_percent(1))


def test_sbc_link_on_shared_bus_would_exceed_limit(dbs):
    """SBC 링크를 단일 버스에 얹으면 40 %를 넘는다. 별도 버스(FDCAN3)가 필요한 근거."""
    from orchard_rover import can_bus

    assert can_bus.bus_load_percent() + _sbc_load_percent(dbs["orchard_sbc.dbc"]) > can_bus.LOAD_LIMIT_PERCENT


def test_firmware_timeouts_vs_dbc_cycle_times(dump, dbs):
    """수신 감시 시간은 주기보다 길고(한 프레임 지터 허용) G3 100 ms 안이어야 한다."""
    const = {d["const"]: d["value"] for d in dump if "const" in d}
    main, sbc = dbs["orchard.dbc"], dbs["orchard_sbc.dbc"]
    pairs = [
        ("ORC_TO_SBC_HB_MS", sbc.get_message_by_name("SBC_HEARTBEAT").cycle_time),
        ("ORC_OP_LINK_TIMEOUT_MS", sbc.get_message_by_name("SBC_OP_DRIVE").cycle_time),
        ("ORC_TO_POWER_HB_MS", main.get_message_by_name("SAFETY_POWER_HB").cycle_time),
        ("ORC_TO_IMU_MS", main.get_message_by_name("IMU_ACCEL").cycle_time),
        ("ORC_TO_VESC_MS", main.get_message_by_name("VESC_FL_STATUS").cycle_time),
        ("ORC_TO_TOOL_MS", main.get_message_by_name("TOOL_STATUS").cycle_time),
        ("ORC_TO_MKS_MS", 10),  # TrafficSpec 31:8:100
        ("ORC_TO_MKS_MS", main.get_message_by_name("J2_TPDO1").cycle_time),  # J2 = 관절 수신원 1
    ]
    for key, period in pairs:
        assert period and const[key] > period, key
        assert const[key] < 100, key
    assert const["ORC_OP_LINK_TIMEOUT_MS"] <= 60  # 수신기 요구값과 같은 60 ms


# ---------------------------------------------------------------------------
# Zephyr (선택)
# ---------------------------------------------------------------------------
@pytest.mark.skipif(os.environ.get("ORC_WEST_BUILD") != "1", reason="ORC_WEST_BUILD=1 일 때만 (수 분 걸림)")
@pytest.mark.parametrize("board, out, phase", [("nucleo_g474re", "orchard_fw_build", 1),
                                              ("orchard_mcb", "orchard_mcb_build", 1),
                                              ("orchard_mcb", "orchard_mcb_p2_build", 2)])
def test_west_build(board, out, phase):
    """1단계 시험대 (nucleo_g474re) 와 실보드 MCB 가 1차 기본 구성으로, MCB 는 2차 구성으로도 빌드된다."""
    app = _wsl_path(FW / "app")
    cmd = ("source ~/zephyrproject/.venv/bin/activate && cd ~/zephyrproject && "
           f"west build -p always -b {board} -d ~/{out} {app} -- -DCONFIG_ORC_PHASE={phase}")
    r = subprocess.run(["wsl", "-e", "bash", "-lc", cmd], capture_output=True, text=True, timeout=1800)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    assert "warning:" not in r.stdout + r.stderr


def test_mcb_overlay_matches_board_pins():
    """MCB 오버레이의 MCU 핀이 회로 정의 (hardware/kicad/tools/boards/mcu_can.py) 의 LQFP-64 핀 넷과 같다."""
    sys.path.insert(0, str(REPO / "hardware" / "kicad" / "tools"))
    from boards import mcu_can  # noqa: E402

    u3 = next(p for p in mcu_can.build().parts if p.ref == "U3")
    pin_net = {int(k): v for k, v in u3.nets.items()}
    # STM32G474RET6 LQFP-64 핀 번호 (데이터시트 핀 표, 회로 정의와 같은 번호)
    lqfp = {("c", 10): 52, ("c", 11): 53, ("c", 12): 54, ("d", 2): 55, ("b", 5): 58, ("b", 6): 59,
            ("c", 15): 4, ("c", 7): 39, ("b", 4): 57, ("b", 7): 60, ("b", 2): 26, ("b", 9): 62}
    expect = {"k1": "K1_EN_M", "k2": "K2_EN_M", "arm-brake": "BRKA_REL_M", "wheel-brake": "BRKW_REL_M",
              "drv-en": "DRV_EN_F_M", "tool-en": "TOOL_EN_F_M", "dcdc-en": "DCDC_EN_F_M", "kw": "WDI",
              "a24-ok": "A24_SNS_M", "charger": "CHG_DET_M", "t1-ch": "T1_CH", "t2-ch": "T2_CH"}
    text = (FW / "app" / "boards" / "orchard_mcb.overlay").read_text(encoding="utf-8")
    for prop, net in expect.items():
        m = re.search(rf"\b{prop}-gpios = <&gpio([a-d]) (\d+)", text)
        assert m, prop
        pin = lqfp[(m.group(1), int(m.group(2)))]
        assert pin_net.get(pin) == net, (prop, pin, pin_net.get(pin), net)


def test_gateway_latency_reported(timings):
    """SBC -> MCU -> 드라이버 경로에서 게이트웨이가 더하는 지연 (송신 일정 10 ms 칸 + 1 ms 주기)."""
    for name in ("GW_sbc_arm_cmd_to_mks_frame", "GW_sbc_drive_cmd_to_vesc_frame", "GW_driver_feedback_to_sbc_frame"):
        measured, limit = timings[name]
        assert measured <= limit == 11
    assert timings["GW_sbc_frames_stop_to_vesc_brake_frame"][0] <= 70   # G11 소프트웨어 경로와 같음


def test_gateway_config_matches_hardware_toml():
    """모터 부호·감속비·오프셋은 MCU(orc_config.h)에만 있다. hardware.toml 은 같은 값을 참고로 둔다."""
    import tomllib

    cfg = tomllib.loads((REPO / "ros" / "orchard_bringup" / "config" / "hardware.toml").read_text(encoding="utf-8"))
    hdr = (FW / "core" / "include" / "orc_config.h").read_text(encoding="utf-8")

    def arr(name):
        m = re.search(r"#define " + name + r"\s+\{([^}]*)\}", hdr)
        return [int(v) for v in m.group(1).split(",")]

    joints = [cfg["joints"][f"J{i}"] for i in range(1, 7)]
    assert arr("ORC_JOINT_RATIO") == [int(j["ratio"]) for j in joints]
    assert arr("ORC_JOINT_SIGN") == [int(j["sign"]) for j in joints]
    assert arr("ORC_JOINT_OFFSET_CDEG") == [round(j["offset_deg"] * 100) for j in joints]
    wheels = [cfg["wheels"][f"wheel_{p}"] for p in ("FL", "ML", "RL", "FR", "MR", "RR")]
    assert arr("ORC_WHEEL_SIGN") == [int(w["sign"]) for w in wheels]
    assert int(re.search(r"ORC_DRIVE_RATIO\s+(\d+)", hdr).group(1)) == int(wheels[0]["gear_ratio"])
    assert int(re.search(r"ORC_MOTOR_POLE_PAIRS\s+(\d+)", hdr).group(1)) == int(wheels[0]["pole_pairs"])
    assert int(re.search(r"ORC_WHEEL_RADIUS_MM\s+(\d+)", hdr).group(1)) == cfg["wheel_geometry"]["radius_mm"]
    assert int(re.search(r"ORC_TRACK_WIDTH_MM\s+(\d+)", hdr).group(1)) == cfg["wheel_geometry"]["track_mm"]
    # 모터 속도 = 관절 사양 속도 x 감속비 / 6 (rpm)
    for rpm, j in zip(arr("ORC_JOINT_SPEED_RPM"), joints):
        assert abs(rpm - j["max_vel_deg_s"] * j["ratio"] / 6.0) <= 0.5
