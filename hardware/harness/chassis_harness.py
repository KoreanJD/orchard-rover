"""차체 하네스 길이와 WireViz YAML (WBS F10, F11 배치 반영).

제어함·배터리·버튼·경광등 위치는 orchard_rover/enclosure.py (F11, 잠정) 에서 읽는다. 휠 하네스는
harness_margin.wheel_lengths() (피벗 통과 구간 = chassis_margins, 처짐 루프 포함) 를 그대로 쓴다.
나머지는 경유점 사이 직선 × ROUTING_FACTOR + 끝 처리 여유 TERMINATION_MM 를 50 mm 단위로 올린다.

실행:
    .venv/Scripts/python.exe hardware/harness/chassis_harness.py      표 출력, YAML 갱신
    wireviz hardware/harness/chassis_harness.yml                       도면 생성 (Graphviz 필요)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import harness_margin as hm  # noqa: E402

from orchard_rover.enclosure import EnclosureParams, battery_box, x_frame_rear, z_tray  # noqa: E402
from orchard_rover.rocker_bogie_params import SuspensionParams  # noqa: E402

CHASSIS_YAML = HERE / "chassis_harness.yml"
TERMINATION_MM = 100.0     # 잠정: 양 끝 커넥터·글랜드 처리와 함 안 정리 여유
STEP_MM = 50.0

Point = Tuple[float, float, float]


def _len(points: Sequence[Point]) -> float:
    run = sum(math.dist(a, b) for a, b in zip(points, points[1:])) * hm.ROUTING_FACTOR
    return math.ceil((run + TERMINATION_MM) / STEP_MM) * STEP_MM


def anchors() -> Dict[str, Point]:
    """경유점 (구동체 좌표, 좌측 기준). 제어함 글랜드는 바닥 판 (enclosure.EnclosureParams.gland_x/y)."""
    e, p = EnclosureParams(), SuspensionParams()
    zg = e.box_z[0] - e.gland_h                 # 글랜드 끝
    zu = z_tray(p) + e.tray_t + 10.0            # 받침 위 배선 높이
    xr = x_frame_rear(p)
    yc = p.frame_half_w - p.frame_profile / 2
    bx0, bx1, _, _, bz0, _ = battery_box(e, p)
    return {
        "gland_outer": (e.gland_x[0], e.gland_y[-1], zg),       # 뒤 줄, 좌측 끝 (우측은 Y 반전)
        "gland_mid": (e.gland_x[0], e.gland_y[-2], zg),
        "gland_front": (e.gland_x[1], e.gland_y[-2], zg),       # 앞 줄 (팔 베이스 쪽)
        "post_foot": (xr + 30.0, yc - 30.0, zu),
        "pack_conn": (bx1 + 25.0, 60.0, bz0 + 47.0),             # 팩 커넥터 (앞 면)
        "pack_charge": (bx0, -60.0, bz0 + 80.0),                # BMS 충전 입력 (뒤 면)
        "arm_base": (230.0, 120.0, 700.0),                      # 팔 베이스 격벽 (베이스판 아래, 잠정)
        "front_run": (e.box_x[1] + 20.0, 99.0, zu),
        "j1_riser": (e.box_x[1] + 20.0, 250.0, zu),
        "estop": (xr, yc, e.estop_z),
        "beacon": (xr - e.beacon_d / 2 - 5.0, yc, p.z_frame_top_rail - p.frame_profile / 2),
        "charge_port": (xr, -250.0, p.z_frame_top_rail),
        "key_switch": (xr, 250.0, p.z_frame_top_rail),
        "chopper": (e.box_x[0] - 14.0, -90.0, 440.0),            # 제어함 뒤 벽 바깥
    }


def chassis_lengths() -> Dict[str, float]:
    """하네스 번호 → 설치 길이 mm (좌우 같은 것은 한쪽 값)."""
    a = anchors()
    zu = a["front_run"][2]
    wheels = hm.wheel_lengths()
    out = {"H-C1": wheels["front"], "H-C2": wheels["mid"], "H-C3": wheels["rear"]}
    arm = _len([a["gland_front"], (a["gland_front"][0], a["gland_front"][1], zu), a["front_run"], a["j1_riser"],
                (230.0, 250.0, 660.0), a["arm_base"]])
    out["H-C5"] = arm
    out["H-C6"] = arm
    g = a["gland_mid"]
    out["H-C7"] = _len([a["pack_conn"], (a["pack_conn"][0], a["pack_conn"][1], zu), (g[0], g[1], zu), g])
    ch = a["chopper"]
    out["H-C8"] = _len([ch, (ch[0], ch[1], zu), (e_x := a["gland_outer"][0], -a["gland_outer"][1], zu),
                        (e_x, -a["gland_outer"][1], a["gland_outer"][2])])
    pf = a["post_foot"]
    out["H-C9"] = _len([a["gland_outer"], (a["gland_outer"][0], a["gland_outer"][1], zu), pf,
                        (pf[0], pf[1], a["estop"][2]), a["estop"]])
    out["H-C10"] = _len([a["gland_outer"], (a["gland_outer"][0], a["gland_outer"][1], zu), pf,
                         (pf[0], pf[1], a["beacon"][2]), a["beacon"]])
    cp = a["charge_port"]
    out["H-C11"] = _len([cp, (pf[0], cp[1], cp[2]), (pf[0], cp[1], zu), (a["pack_charge"][0] - 20.0, -60.0, zu),
                         a["pack_charge"]])
    ks = a["key_switch"]
    out["H-C12"] = _len([ks, (pf[0], ks[1], ks[2]), (pf[0], ks[1], zu),
                         (a["gland_mid"][0], a["gland_mid"][1], zu), a["gland_mid"]])
    # H-C13 충전구 덮개 스위치 S-CH → MCB J_CHG (2026-11-13, E6). 충전구(Y −250)에서 H-C12와 대칭 경로로 우측 글랜드
    gm = a["gland_mid"]
    out["H-C13"] = _len([cp, (pf[0], cp[1], cp[2]), (pf[0], cp[1], zu), (gm[0], -gm[1], zu), (gm[0], -gm[1], gm[2])])
    return out


# ---------------------------------------------------------------------------
# 본딩 브레이드 (F12, docs/grounding-shielding.md 2절, 2026-11-13). 아노다이징 Al은 볼트 체결로 통전한다고 보지 않는다.
# 단면: 6 mm² 주석 도금 구리 평편조. 근거 (모두 잠정, 원문 미대조):
#   (1) 단열 단락: S ≥ √(I²t)/k, k 115, I²t 대용 (5 × 퓨즈)² × 1 s. 가장 큰 퓨즈 FU0 125 A → 5.4 mm² → 6 mm²
#   (2) 기계 보호 없는 별도 본딩 도체 최소 4 mm² (IEC 60204-1 8.2.2로 알려진 값)
#   (3) 본딩 저항 0.1 Ω: 6 mm² 1 m 2.9 mΩ (20 °C)라 단자 저항이 지배한다
# 길이: 경유점 직선 × 1.10 + 양 끝 링 단자 50 mm, 10 mm 단위. 피벗 브레이드는 harness_margin 피벗 구간 설치 길이
# (스윙 루프 포함)를 쓴다. GS는 제어함 바닥 판 바깥, 글랜드 판 옆.
BRAID_MM2 = 6.0
BRAID_TERM_MM = 50.0
BOND_TERMINATION_MOHM = 1.0   # 링 단자 + 톱니 와셔 한 곳 (잠정, 측정 전)


def _braid_len(points: Sequence[Point]) -> float:
    run = sum(math.dist(a, b) for a, b in zip(points, points[1:])) * hm.ROUTING_FACTOR
    return math.ceil((run + BRAID_TERM_MM) / 10.0) * 10.0


def bonding_plan() -> List[Dict[str, object]]:
    """본딩 브레이드 목록: 이름, 수량, 단면 mm², 길이 mm, 저항 mΩ (70 °C, 양 끝 단자 포함)."""
    from orchard_rover import power_budget as pb

    e, p = EnclosureParams(), SuspensionParams()
    a = anchors()
    zl = p.z_frame_low_rail
    yc = p.frame_half_w - p.frame_profile / 2
    xf, xr = p.frame_len / 2 - p.frame_profile / 2, x_frame_rear(p) + p.frame_profile / 2
    gs = (e.gland_x[0] + 40.0, 0.0, e.box_z[0])
    bx0, bx1, _, _, bz0, _ = battery_box(e, p)
    rocker = next(m for m in hm.chassis_margins() if "rocker" in m.name)
    bogie = next(m for m in hm.chassis_margins() if "bogie" in m.name)
    rows = [
        ("GS → 프레임 좌·우 하단 레일", 2, _braid_len([gs, (gs[0], 0.0, zl), (gs[0], yc, zl)])),
        ("GS → 프레임 앞 가로대", 1, _braid_len([gs, (gs[0], 0.0, zl), (xf, 0.0, zl)])),
        ("GS → 프레임 뒤 가로대", 1, _braid_len([gs, (gs[0], 0.0, zl), (xr, 0.0, zl)])),
        ("프레임 ↔ 로커 판 (피벗 건너기, 스윙 루프)", 2, max(rocker.installed, 150.0)),
        ("로커 판 ↔ 보기 판 (피벗 건너기, 스윙 루프)", 2, max(bogie.installed, 150.0)),
        ("구동 유닛 하우징 → 보기·로커 판", 6, 150.0),
        ("배터리 받침·팩 외함 → 하단 레일", 1, _braid_len([(bx0, 0.0, bz0), (bx0, yc, zl)])),
        ("팔 베이스 판 → 프레임 위 가로대 (팔 본딩선 시작점)", 1, 200.0),
        ("제어함 뚜껑 ↔ 몸통 (경첩 건너기)", 1, 150.0),
    ]
    out = []
    for name, qty, length in rows:
        r = pb.wire_ohm_per_m(BRAID_MM2) * length / 1000.0 + 2 * BOND_TERMINATION_MOHM * 1e-3
        out.append({"name": name, "qty": qty, "mm2": BRAID_MM2, "length_mm": length, "r_mohm": 1000.0 * r})
    return out


# 하네스 번호 → (내용, 수량, 전선, 커넥터)  harness-list.md 3절 차체 표와 같은 뜻
CHASSIS_TABLE = {
    "H-C1": ("Front wheel motor phase + hall/temp/brake", 2, "3C x 2.5 shielded + 6C x 0.25 shielded + 2C x 0.5"),
    "H-C2": ("Mid wheel motor phase + hall/temp/brake", 2, "3C x 2.5 shielded + 6C x 0.25 shielded + 2C x 0.5"),
    "H-C3": ("Rear wheel motor phase + hall/temp/brake", 2, "3C x 2.5 shielded + 6C x 0.25 shielded + 2C x 0.5"),
    "H-C5": ("Box to arm base power", 1, "2 x 6 mm2 (24V_A) + 2 x 4 mm2 (36V_T) + 2 x 1.5 mm2 (J2 bus)"),
    "H-C6": ("Box to arm base signal", 1, "STP 1P + 3C x 0.5 + 5C x 0.25 + GMSL2 coax"),
    "H-C7": ("Pack to box main", 1, "50 mm2 x 2"),
    "H-C8": ("Chopper resistor", 1, "2 x 4 mm2 heat resistant"),
    "H-C9": ("Body E-stop (L, R), 2 channel", 2, "4C x 0.5"),
    "H-C10": ("Beacon and buzzer", 1, "2C x 0.5"),
    "H-C11": ("Charge port to BMS charge input", 1, "2 x 4 mm2"),
    "H-C12": ("Reset button and key switch", 1, "4C x 0.5"),
    "H-C13": ("Charge port cover switch S-CH to MCB J_CHG", 1, "6C x 0.5"),
}


def render_chassis_yaml() -> str:
    L = chassis_lengths()
    plug, cable, link = hm._plug, hm._cable, hm._link
    y: List[str] = [
        "# 생성 파일. hardware/harness/chassis_harness.py로 다시 만든다. 직접 고치지 않는다.",
        "# 길이는 enclosure.py (F11 배치, 잠정) 경유점 직선 x 1.10 + 끝 처리 100 mm, 휠은 harness_margin 피벗 루프 포함.",
        "metadata:", '  title: "Orchard rover chassis harness (first draft, tentative)"', "",
        "connectors:",
    ]
    whl = ["U", "V", "W", "SHLD", "H1", "H2", "H3", "+5V", "GND", "TEMP", "BRK+", "BRK-"]
    y += plug("PACK", "Pack connector 175 A class (IP67 or covered), battery rear face (E2)", ["B+", "B-"],
              "10S6P 30-42 V. FU0 125 A in box")
    y += plug("PACK_CHG", "BMS charge input 2P (tentative)", ["CHG+", "CHG-"], "Separate charge port of BMS")
    for side in ("L", "R"):
        for key, nm in (("F", "front"), ("M", "mid"), ("R", "rear")):
            y += plug(f"DU_{key}{side}", "Drive unit: DTP04-4P phase + DT04-8P hall/temp/brake (tentative, C3)", whl,
                      f"{nm} wheel {side}. Pivot slack loops per harness-list 2 and 6")
            y += plug(f"VESC_{key}{side}", "Wheel controller in box (DR-13, F5)", whl, "Brake via KB3/KB4 and FU-BW 2 A")
    y += plug("ARM_BASE", "Arm base bulkhead (arm_harness X_BASE)",
              ["+24V_A", "0V_A", "+36V_T", "0V_T", "+BUS_J2", "0V_BUS_J2", "CAN_H", "CAN_L", "BRK24+", "BRK24-",
               "DRV_EN", "TOOL_EN", "IO_GND", "GMSL2"], "Under base plate, crossmember_r. See arm_harness")
    y += plug("CHOP", "Chopper resistor IP65 Al, DTP 2P", ["R+", "R-"], "Outside box rear (-X) wall on thermal spacer")
    for side in ("L", "R"):
        y += plug(f"ESTOP_{side}", "E-stop mushroom 2NC IP65, M12 A 5P", ["CH1a", "CH1b", "CH2a", "CH2b"],
                  f"Rear post {side} rear face, Z 600")
    y += plug("BEACON", "Beacon + buzzer IP65, M12 A 4P", ["+24V", "0V"], "Left rear post top")
    y += plug("CHG_PORT", "Charge inlet IP67 2P with tethered cap", ["CHG+", "CHG-"], "Rear top cross, Y -250")
    y += plug("KEY", "Reset button + key switch IP65", ["RST_a", "RST_b", "KEY_a", "KEY_b"], "Rear top cross, Y +250")
    y += plug("S_CH", "Charge cover safety switch, positive opening 2NC + 1NC, IP67, M12 A 8P (tentative)",
              ["CH1a", "CH1b", "CH2a", "CH2b", "AUX_NC", "0V"], "In charge port cover, Y -250. Closed = cover shut")
    y += plug("MCB_CHG", "MCB J_CHG Phoenix MC 1,5/6 (E1_R, E1_CH, E2_R, E2_CH, CHG_DET, GND)",
              ["E1_R", "E1_CH", "E2_R", "E2_CH", "CHG_DET", "GND"],
              "Chain order: button R, cover, receiver. CHG_DET open = charging (PB7)")
    y += plug("SR", "Safety relay / MCU inputs in box", ["CH1a", "CH1b", "CH2a", "CH2b", "RST_a", "RST_b", "KEY_a",
                                                        "KEY_b", "+24V", "0V"], "safety-circuit.md")
    y += plug("BUS", "Main bus / power distribution in box", ["B+", "B-", "R+", "R-", "+24V_A", "0V_A", "+36V_T",
                                                              "0V_T", "+BUS_J2", "0V_BUS_J2"], "power-architecture.md")
    y += plug("MCU", "MCU / SBC signal side in box", ["CAN_H", "CAN_L", "BRK24+", "BRK24-", "DRV_EN", "TOOL_EN",
                                                      "IO_GND", "GMSL2"], "CAN term 120R at MCU end")
    y.append("cables:")
    wwire = ["2.5 BK", "2.5 BK", "2.5 BK", "SHLD", "0.25 WH", "0.25 GN", "0.25 BU", "0.25 RD", "0.25 BK", "0.25 YE",
             "0.5 VT", "0.5 GY"]
    for side in ("L", "R"):
        for key, hc in (("F", "H-C1"), ("M", "H-C2"), ("R", "H-C3")):
            y += cable(f"{hc}_{key}{side}", L[hc], wwire, f"{CHASSIS_TABLE[hc][0]} {side}")
    y += cable("H-C5", L["H-C5"], ["6.0 RD", "6.0 BK", "4.0 OG", "4.0 BK", "1.5 PK", "1.5 BK"], CHASSIS_TABLE["H-C5"][0])
    y += cable("H-C6", L["H-C6"], ["0.25 WH STP", "0.25 BU STP", "0.5 VT", "0.5 GY", "0.5 GN", "0.25 YE", "0.25 BN",
                                   "GMSL2 COAX"], CHASSIS_TABLE["H-C6"][0])
    y += cable("H-C7", L["H-C7"], ["50 RD", "50 BK"], CHASSIS_TABLE["H-C7"][0])
    y += cable("H-C8", L["H-C8"], ["4.0 BN", "4.0 BN"], CHASSIS_TABLE["H-C8"][0])
    for side in ("L", "R"):
        y += cable(f"H-C9_{side}", L["H-C9"], ["0.5 BN", "0.5 WH", "0.5 BU", "0.5 BK"], f"E-stop {side}")
    y += cable("H-C10", L["H-C10"], ["0.5 RD", "0.5 BK"], CHASSIS_TABLE["H-C10"][0])
    y += cable("H-C11", L["H-C11"], ["4.0 RD", "4.0 BK"], CHASSIS_TABLE["H-C11"][0])
    y += cable("H-C12", L["H-C12"], ["0.5 BN", "0.5 WH", "0.5 BU", "0.5 BK"], CHASSIS_TABLE["H-C12"][0])
    y += cable("H-C13", L["H-C13"], ["0.5 BN", "0.5 WH", "0.5 BU", "0.5 BK", "0.5 GY", "0.5 PK"], CHASSIS_TABLE["H-C13"][0])
    y.append("connections:")
    w12 = list(range(1, 13))
    for side in ("L", "R"):
        for key, hc in (("F", "H-C1"), ("M", "H-C2"), ("R", "H-C3")):
            y += link(f"VESC_{key}{side}", w12, f"{hc}_{key}{side}", w12, f"DU_{key}{side}", w12)
    y += link("BUS", [5, 6, 7, 8, 9, 10], "H-C5", [1, 2, 3, 4, 5, 6], "ARM_BASE", [1, 2, 3, 4, 5, 6])
    y += link("MCU", [1, 2, 3, 4, 5, 6, 7, 8], "H-C6", [1, 2, 3, 4, 5, 6, 7, 8], "ARM_BASE", [7, 8, 9, 10, 11, 12, 13, 14])
    y += link("PACK", [1, 2], "H-C7", [1, 2], "BUS", [1, 2])
    y += link("BUS", [3, 4], "H-C8", [1, 2], "CHOP", [1, 2])
    for side in ("L", "R"):
        y += link(f"ESTOP_{side}", [1, 2, 3, 4], f"H-C9_{side}", [1, 2, 3, 4], "SR", [1, 2, 3, 4])
    y += link("SR", [9, 10], "H-C10", [1, 2], "BEACON", [1, 2])
    y += link("CHG_PORT", [1, 2], "H-C11", [1, 2], "PACK_CHG", [1, 2])
    y += link("KEY", [1, 2, 3, 4], "H-C12", [1, 2, 3, 4], "SR", [5, 6, 7, 8])
    y += link("S_CH", [1, 2, 3, 4, 5, 6], "H-C13", [1, 2, 3, 4, 5, 6], "MCB_CHG", [1, 2, 3, 4, 5, 6])
    return "\n".join(y) + "\n"


def main() -> None:
    L = chassis_lengths()
    print("=== 차체 하네스 설치 길이 mm (F11 배치, 잠정) ===")
    for k, v in L.items():
        name, qty, wire = CHASSIS_TABLE[k]
        print(f"{k:6s} {v:6.0f}  x{qty}  {name}  [{wire}]")
    print("=== 본딩 브레이드 (F12, 잠정) ===")
    for b in bonding_plan():
        print(f"{b['name']:40s} x{b['qty']}  {b['mm2']:g} mm²  {b['length_mm']:5.0f} mm  {b['r_mohm']:.1f} mΩ")
    CHASSIS_YAML.write_text(render_chassis_yaml(), encoding="utf-8", newline="\n")
    print(f"-> {CHASSIS_YAML}")


if __name__ == "__main__":
    main()
