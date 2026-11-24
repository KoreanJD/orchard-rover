"""G4: robot_description 생성 (ros/orchard_bringup/description.py) 이 URDF·설정과 맞는지. ROS 없이 돈다."""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros" / "orchard_bringup"))

from orchard_bringup import description as desc  # noqa: E402

ARM_URDF = ROOT / "output" / "urdf" / "orchard_rover_description" / "urdf" / "orchard_rover.urdf"


@pytest.fixture(scope="module")
def robot():
    return ET.fromstring(desc.build(ARM_URDF.read_text(encoding="utf-8")))


@pytest.fixture(scope="module")
def cfg():
    return desc.load_config()


def _params(el):
    return {p.get("name"): p.text for p in el.findall("param")}


def test_ros2_control_has_all_joints_and_interfaces(robot) -> None:
    rc = robot.find("ros2_control")
    assert rc.find("hardware/plugin").text == "orchard_hw/OrchardSystem"
    joints = {j.get("name"): j for j in rc.findall("joint")}
    assert set(joints) == {"J1", "J2", "J3", "J4", "J5", "J6", "wheel_FL", "wheel_ML", "wheel_RL", "wheel_FR",
                           "wheel_MR", "wheel_RR"}
    for name, j in joints.items():
        cmd = {c.get("name") for c in j.findall("command_interface")}
        states = {s.get("name") for s in j.findall("state_interface")}
        assert cmd == ({"position"} if name.startswith("J") else {"velocity"})
        assert states == {"position", "velocity", "fault"}
    assert {s.get("name") for s in rc.find("gpio").findall("state_interface")} == set(desc.GPIO_STATES)
    assert {c.get("name") for c in rc.find("gpio").findall("command_interface")} == set(desc.GPIO_COMMANDS)
    hw = _params(rc.find("hardware"))
    assert "sbc_bus" in hw and "arm_bus" not in hw and "chassis_bus" not in hw   # SBC 는 MCU 하고만 통신
    assert float(hw["track_mm"]) == 1058.0 and float(hw["wheel_radius_mm"]) == 125.0


def test_command_limits_equal_urdf_limits(robot) -> None:
    from orchard_rover.motion_check import LIMITS

    rc = robot.find("ros2_control")
    for j in rc.findall("joint"):
        if not j.get("name").startswith("J"):
            continue
        p = _params(j.find("command_interface"))
        lo, hi = LIMITS[j.get("name")]
        assert float(p["min"]) == pytest.approx(math.radians(lo), abs=1e-8)
        assert float(p["max"]) == pytest.approx(math.radians(hi), abs=1e-8)


def test_drive_parameters_match_design(robot, cfg) -> None:
    """감속비 = arm_check.JOINT_DRIVES, 휠 감속비·반경·위치 = drive_unit·rocker_bogie_params, CAN ID = DBC."""
    from orchard_rover.arm_check import JOINT_DRIVES
    from orchard_rover.can_bus import MKS_JOINTS, MKS_NODE_BASE
    from orchard_rover.drive_unit import DriveUnitParams
    from orchard_rover.rocker_bogie_params import SuspensionParams

    for name, d in JOINT_DRIVES.items():
        assert cfg["joints"][name]["ratio"] == d.ratio
        assert cfg["joints"][name]["max_vel_deg_s"] == d.speed_deg_s
        assert cfg["joints"][name]["node"] == int(name[1])                  # SBC_OP_ARM / MCU_JOINT 순서
        if int(name[1]) in MKS_JOINTS:
            assert MKS_NODE_BASE + cfg["joints"][name]["node"] == 0x100 + int(name[1])
    p = SuspensionParams()
    du = DriveUnitParams()
    assert cfg["wheel_geometry"]["radius_mm"] == p.derived["wheel_r"]
    assert cfg["wheel_geometry"]["max_rpm"] == du.wheel_max_rpm
    assert cfg["wheel_geometry"]["track_mm"] == p.derived["track_width"]
    for name, w in cfg["wheels"].items():
        assert w["gear_ratio"] == du.ratio
        assert abs(w["y_mm"]) == p.derived["y_wheel_c"]
        assert w["x_mm"] in (p.x_front, p.x_mid, p.x_rear)
        assert (w["sign"] == 1) == (w["y_mm"] > 0), "왼쪽 +1, 오른쪽 −1 (거울 배치)"
    units = {w["unit"] for w in cfg["wheels"].values()}
    assert units == set(range(11, 17))


def test_dbc_ids_match_config(cfg) -> None:
    cantools = pytest.importorskip("cantools")
    del cantools
    from orchard_rover.can_bus import load_database

    db = load_database()
    for pos in ("FL", "ML", "RL", "FR", "MR", "RR"):
        m = db.get_message_by_name(f"VESC_{pos}_SET_RPM")
        assert m.frame_id & 0xFF == cfg["wheels"][f"wheel_{pos}"]["unit"]
        assert m.frame_id >> 8 == 3                       # CAN_PACKET_SET_RPM
    for n in (1, 3, 4, 5, 6):
        assert db.get_message_by_name(f"MKS_J{n}").frame_id == 0x100 + cfg["joints"][f"J{n}"]["node"]
    # J2 = DMA882-CAN CANopen 노드 (MCU 게이트웨이만 안다). hardware.toml 의 참고값이 DBC 와 같아야 한다
    from orchard_rover.can_bus import J2_NODE_ID

    assert cfg["joints"]["J2"]["canopen_node"] == J2_NODE_ID
    assert db.get_message_by_name("J2_RPDO1").frame_id == 0x200 + cfg["joints"]["J2"]["canopen_node"]


def test_wheels_added_to_kinematic_tree(robot) -> None:
    joints = {j.get("name"): j for j in robot.findall("joint")}
    for n in ("wheel_FL", "wheel_RR"):
        j = joints[n]
        assert j.get("type") == "continuous"
        assert j.find("axis").get("xyz") == "0 1 0"         # + 회전 = 전진
        assert j.find("parent").get("link") == "base_link"
    assert joints["wheel_FL"].find("origin").get("xyz").startswith("0.45 0.529")


def test_overrides_and_initial_pose(robot) -> None:
    root = ET.fromstring(desc.build(ARM_URDF.read_text(encoding="utf-8"),
                                    hardware_overrides={"sbc_bus": "can0", "mock_fault": "J4:20.0", "cycle_s": ""}))
    hw = _params(root.find("ros2_control/hardware"))
    assert hw["sbc_bus"] == "can0" and hw["mock_fault"] == "J4:20.0" and hw["cycle_s"] == "0.01"
    j1 = [j for j in robot.find("ros2_control").findall("joint") if j.get("name") == "J1"][0]
    init = [s for s in j1.findall("state_interface") if s.get("name") == "position"][0]
    assert float(_params(init)["initial_value"]) == pytest.approx(math.pi)   # 운반 자세 T3 J1 180°


# ---- 1차 (제초·운반·순찰, 팔 없음): output/urdf_phase1 + GPIO orchard_weeder ----
PHASE1_URDF = ROOT / "output" / "urdf_phase1" / "orchard_rover_description" / "urdf" / "orchard_rover.urdf"


@pytest.fixture(scope="module")
def robot1():
    if not PHASE1_URDF.exists():
        pytest.skip("1차 URDF 없음 (python -m orchard_rover.urdf_export)")
    return ET.fromstring(desc.build(PHASE1_URDF.read_text(encoding="utf-8")))


def test_phase1_has_wheels_and_weeder_gpio_but_no_arm(robot1) -> None:
    rc = robot1.find("ros2_control")
    joints = {j.get("name"): j for j in rc.findall("joint")}
    assert set(joints) == {"wheel_FL", "wheel_ML", "wheel_RL", "wheel_FR", "wheel_MR", "wheel_RR", "weeder_slide"}
    slide = joints["weeder_slide"]
    assert slide.find("command_interface") is None                       # 지령은 GPIO 로만
    assert [s.get("name") for s in slide.findall("state_interface")] == ["position", "velocity"]
    assert _params(slide)["role"] == "weeder_slide" and float(_params(slide)["stow_mm"]) == 450
    init = _params(slide.find("state_interface"))["initial_value"]
    assert float(init) == pytest.approx(0.45)
    gpios = {g.get("name"): g for g in rc.findall("gpio")}
    assert set(gpios) == {"orchard_link", "orchard_weeder"}
    w = gpios["orchard_weeder"]
    assert tuple(c.get("name") for c in w.findall("command_interface")) == desc.WEEDER_COMMANDS
    assert tuple(s.get("name") for s in w.findall("state_interface")) == desc.WEEDER_STATES
    assert desc.has_weeder(PHASE1_URDF.read_text(encoding="utf-8"))
    assert not desc.has_arm(PHASE1_URDF.read_text(encoding="utf-8"))


def test_phase1_weeder_limits_match_firmware_and_urdf(robot1) -> None:
    import re
    text = (ROOT / "firmware" / "core" / "include" / "orc_config.h").read_text(encoding="utf-8")
    fw = {k: int(re.search(rf"#define {k}\s+(\d+)", text).group(1))
          for k in ("ORC_SLIDE_MIN_MM", "ORC_SLIDE_MAX_MM", "ORC_HEAD_RPM_MAX")}
    w = [g for g in robot1.find("ros2_control").findall("gpio") if g.get("name") == "orchard_weeder"][0]
    cmd = {c.get("name"): _params(c) for c in w.findall("command_interface")}
    assert float(cmd["slide_target_mm"]["min"]) == fw["ORC_SLIDE_MIN_MM"]
    assert float(cmd["slide_target_mm"]["max"]) == fw["ORC_SLIDE_MAX_MM"]
    assert float(cmd["head_rpm"]["min"]) == 0 and float(cmd["head_rpm"]["max"]) == fw["ORC_HEAD_RPM_MAX"]
    slide = [j for j in robot1.findall("joint") if j.get("name") == desc.WEEDER_JOINT][0].find("limit")
    assert float(slide.get("lower")) * 1000 == pytest.approx(fw["ORC_SLIDE_MIN_MM"])
    assert float(slide.get("upper")) * 1000 == pytest.approx(fw["ORC_SLIDE_MAX_MM"])


def test_phase2_arm_urdf_has_no_weeder_gpio(robot) -> None:
    assert [g.get("name") for g in robot.find("ros2_control").findall("gpio")] == ["orchard_link"]
    forced = ET.fromstring(desc.build(ARM_URDF.read_text(encoding="utf-8"), weeder=True))
    assert "orchard_weeder" in [g.get("name") for g in forced.find("ros2_control").findall("gpio")]


def test_partial_arm_rejected() -> None:
    root = ET.fromstring(ARM_URDF.read_text(encoding="utf-8"))
    root.remove([j for j in root.findall("joint") if j.get("name") == "J6"][0])
    with pytest.raises(ValueError):
        desc.build(ET.tostring(root, encoding="unicode"))
