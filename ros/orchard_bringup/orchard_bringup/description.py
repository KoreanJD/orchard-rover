"""robot_description 만들기: urdf_export.py 가 만든 URDF + 휠 6 개 + <ros2_control> (WBS G4).

URDF 에 따라 구성이 정해진다.
  2차 (전정): output/urdf/ 팔 URDF (J1..J6) → 팔 관절 6 개 + GPIO orchard_link.
  1차 (제초·운반·순찰, 2026-11-19): output/urdf_phase1/ (팔 없음, 프리즘 관절 weeder_slide) → 팔 관절 없음 +
      GPIO orchard_link + GPIO orchard_weeder (SBC_OP_WEED / MCU_WEEDER, hardware/can/orchard_sbc.dbc).

ROS 없이 돈다 (표준 라이브러리만). pytest (tests/test_ros_bringup.py) 가 Windows 에서, 런치 파일이 WSL 에서 쓴다.

    python3 -m orchard_bringup.description <URDF> [hardware.toml] > robot.urdf
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, Optional

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover (Python 3.10)
    import tomli as tomllib

HERE = Path(__file__).resolve().parent
DEFAULT_CONFIG = HERE.parent / "config" / "hardware.toml"
ARM_JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6")
# GPIO orchard_link (SBC ↔ MCU 링크, hardware/can/orchard_sbc.dbc)
GPIO_STATES = ("ok", "fault_bits", "keep_out", "keep_out_count", "mcu_state", "mcu_cause", "mcu_cause_detail",
               "mcu_flags", "mcu_arm_rejects", "mcu_log_count", "v_bus", "video_state")
# 조작자 입력: teleop_bridge 가 GPIO 컨트롤러로 쓴다. SBC_OP_DRIVE·SBC_HEARTBEAT 로 MCU 에 간다.
# op_seq 는 조작 패킷마다 1 씩 늘리고, op_age_ms 는 그 패킷이 SBC 에 도착한 뒤 지난 시간이다.
# video_age_ms = 조작기 화면에 띄운 가장 새 프레임의 나이 (SBC 송출 시각 기준, SF-17). video_state 0 정상 1 경고 2 정지
GPIO_COMMANDS = ("request", "deadman", "tool_hold", "op_seq", "op_age_ms", "sbc_state", "video_age_ms")
# GPIO orchard_weeder (1차 예초 장치, orchard_hw/OrchardSystem 이 이름으로 찾는다). 명령은 SBC_OP_WEED 로 간다.
# slide_target_mm = 차체 옆면에서 헤드 중심 (450..950, 범위 밖이면 MCU 가 지령 전체를 거부), head_rpm 0 = MCU 기본 4000.
# 명령이 NaN (아무도 안 씀) 이면 SBC_OP_WEED 를 보내지 않는다.
WEEDER_GPIO = "orchard_weeder"
WEEDER_COMMANDS = ("slide_target_mm", "head_rpm")
# mode 0 OFF 1 PATROL 2 WEED, slide_state 0 OFF 1 HOMING 2 PARK 3 TRACK 4 DODGE, flags MCU_WEEDER 비트 (codec.hpp)
WEEDER_STATES = ("mode", "slide_state", "flags", "slide_pos_mm", "head_rpm")
WEEDER_JOINT = "weeder_slide"   # urdf_export.build_urdf_phase1 의 프리즘 관절 (m, 같은 450..950 mm). ros2_control 에
                                # 상태만 있는 관절 (role=weeder_slide) 로 넣어 joint_states 에 나오게 한다


def load_config(path: Optional[Path] = None) -> Dict:
    p = Path(path) if path else DEFAULT_CONFIG
    if not p.exists():                       # 설치된 패키지: share/orchard_bringup/config
        try:
            from ament_index_python.packages import get_package_share_directory
            p = Path(get_package_share_directory("orchard_bringup")) / "config" / "hardware.toml"
        except Exception:  # noqa: BLE001
            pass
    return tomllib.loads(p.read_text(encoding="utf-8"))


def _fmt(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    return str(v)


def _limits(root: ET.Element) -> Dict[str, tuple]:
    out = {}
    for j in root.findall("joint"):
        lim = j.find("limit")
        if lim is not None:
            out[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
    return out


def _joint_names(root: ET.Element) -> set:
    return {j.get("name") for j in root.findall("joint")}


def arm_joints(urdf: str) -> tuple:
    """URDF 에 있는 팔 관절. 6 개 모두 (2차) 또는 없음 (1차) 만 받는다."""
    names = _joint_names(ET.fromstring(urdf))
    present = tuple(n for n in ARM_JOINTS if n in names)
    if present and len(present) != len(ARM_JOINTS):
        raise ValueError(f"팔 관절은 J1..J6 모두 또는 없음이어야 한다: {present}")
    return present


def has_arm(urdf: str) -> bool:
    return bool(arm_joints(urdf))


def has_weeder(urdf: str) -> bool:
    return WEEDER_JOINT in _joint_names(ET.fromstring(urdf))


def build(arm_urdf: str, config: Optional[Dict] = None, hardware_plugin: str = "orchard_hw/OrchardSystem",
          hardware_overrides: Optional[Dict[str, str]] = None, weeder: Optional[bool] = None) -> str:
    """URDF 문자열 → 휠과 ros2_control 을 더한 URDF 문자열. hardware_overrides 는 [hardware] 값을 덮어쓴다.

    팔 관절은 URDF 에 J1..J6 이 있을 때만 넣는다. weeder 가 None 이면 URDF 에 weeder_slide 가 있을 때
    GPIO orchard_weeder 를 넣는다 (True/False 로 강제)."""
    cfg = dict(config if config is not None else load_config())
    cfg["hardware"] = {**cfg["hardware"], **{k: v for k, v in (hardware_overrides or {}).items() if v != ""}}
    arms = arm_joints(arm_urdf)
    with_weeder = has_weeder(arm_urdf) if weeder is None else weeder
    root = ET.fromstring(arm_urdf)
    limits = _limits(root)
    geo = cfg["wheel_geometry"]
    r = geo["radius_mm"] / 1000.0
    w_max = geo["max_rpm"] * 2 * math.pi / 60.0
    for name, w in cfg["wheels"].items():
        link = ET.SubElement(root, "link", name=f"{name}_link")
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "mass", value="2.0")
        ET.SubElement(inertial, "inertia", ixx="0.01", ixy="0", ixz="0", iyy="0.016", iyz="0", izz="0.01")
        vis = ET.SubElement(link, "visual")
        ET.SubElement(vis, "origin", xyz="0 0 0", rpy=f"{math.pi / 2} 0 0")
        geom = ET.SubElement(vis, "geometry")
        ET.SubElement(geom, "cylinder", radius=f"{r}", length="0.08")
        j = ET.SubElement(root, "joint", name=name, type="continuous")
        ET.SubElement(j, "parent", link="base_link")
        ET.SubElement(j, "child", link=f"{name}_link")
        ET.SubElement(j, "origin", xyz=f"{w['x_mm'] / 1000.0} {w['y_mm'] / 1000.0} {r}", rpy="0 0 0")
        ET.SubElement(j, "axis", xyz="0 1 0")          # + = 전진 방향으로 굴림
        ET.SubElement(j, "limit", effort="51.6", velocity=f"{w_max:.6f}")

    rc = ET.SubElement(root, "ros2_control", name="OrchardSystem", type="system")
    hw = ET.SubElement(rc, "hardware")
    ET.SubElement(hw, "plugin").text = hardware_plugin
    for k, v in cfg["hardware"].items():
        ET.SubElement(hw, "param", name=k).text = _fmt(v)
    ET.SubElement(hw, "param", name="wheel_radius_mm").text = _fmt(geo["radius_mm"])
    ET.SubElement(hw, "param", name="track_mm").text = _fmt(geo["track_mm"])
    for name in arms:
        jc = cfg["joints"][name]
        lo, hi = limits[name]
        j = ET.SubElement(rc, "joint", name=name)
        ci = ET.SubElement(j, "command_interface", name="position")
        ET.SubElement(ci, "param", name="min").text = f"{lo:.9g}"
        ET.SubElement(ci, "param", name="max").text = f"{hi:.9g}"
        si = ET.SubElement(j, "state_interface", name="position")
        ET.SubElement(si, "param", name="initial_value").text = f"{math.radians(jc['mock_initial_deg']):.9g}"
        ET.SubElement(j, "state_interface", name="velocity")
        ET.SubElement(j, "state_interface", name="fault")
        ET.SubElement(j, "param", name="role").text = "arm"
        for k, v in jc.items():
            ET.SubElement(j, "param", name=k).text = _fmt(v)
    for name, wc in cfg["wheels"].items():
        j = ET.SubElement(rc, "joint", name=name)
        ci = ET.SubElement(j, "command_interface", name="velocity")
        ET.SubElement(ci, "param", name="min").text = f"{-w_max:.6f}"
        ET.SubElement(ci, "param", name="max").text = f"{w_max:.6f}"
        ET.SubElement(j, "state_interface", name="position")
        ET.SubElement(j, "state_interface", name="velocity")
        ET.SubElement(j, "state_interface", name="fault")
        ET.SubElement(j, "param", name="role").text = "wheel"
        for k in ("unit", "gear_ratio", "pole_pairs", "sign"):
            ET.SubElement(j, "param", name=k).text = _fmt(wc[k])
    if with_weeder and WEEDER_JOINT in limits:
        # 상태만 있는 관절: OrchardSystem 이 MCU_WEEDER.slide_pos_mm 을 내보내 joint_state_broadcaster → TF (헤드)
        stow_mm = cfg["weeder"]["slide_min_mm"]
        j = ET.SubElement(rc, "joint", name=WEEDER_JOINT)
        si = ET.SubElement(j, "state_interface", name="position")
        ET.SubElement(si, "param", name="initial_value").text = f"{stow_mm / 1000.0:.9g}"
        ET.SubElement(j, "state_interface", name="velocity")
        ET.SubElement(j, "param", name="role").text = "weeder_slide"
        ET.SubElement(j, "param", name="stow_mm").text = _fmt(stow_mm)
    g = ET.SubElement(rc, "gpio", name="orchard_link")
    for c in GPIO_COMMANDS:
        ET.SubElement(g, "command_interface", name=c)
    for s in GPIO_STATES:
        ET.SubElement(g, "state_interface", name=s)
    if with_weeder:
        wc = cfg["weeder"]
        g = ET.SubElement(rc, "gpio", name=WEEDER_GPIO)
        bounds = {"slide_target_mm": (wc["slide_min_mm"], wc["slide_max_mm"]), "head_rpm": (0, wc["head_rpm_max"])}
        for c in WEEDER_COMMANDS:
            ci = ET.SubElement(g, "command_interface", name=c)
            lo, hi = bounds[c]
            ET.SubElement(ci, "param", name="min").text = _fmt(lo)
            ET.SubElement(ci, "param", name="max").text = _fmt(hi)
        for s in WEEDER_STATES:
            ET.SubElement(g, "state_interface", name=s)
    ET.indent(root, space="  ")
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def main(argv=None) -> int:
    """<URDF> [hardware.toml] [키=값 ...] — 키=값은 [hardware] 덮어쓰기 (예: mock_fault=J4:20.0)."""
    argv = sys.argv[1:] if argv is None else argv
    pos = [a for a in argv if "=" not in a]
    sets = dict(a.split("=", 1) for a in argv if "=" in a)
    if not pos:
        print(__doc__)
        return 2
    cfg = load_config(Path(pos[1])) if len(pos) > 1 else load_config()
    sys.stdout.write(build(Path(pos[0]).read_text(encoding="utf-8"), cfg, hardware_overrides=sets))
    return 0


if __name__ == "__main__":
    sys.exit(main())
