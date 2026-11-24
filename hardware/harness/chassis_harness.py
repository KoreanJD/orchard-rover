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
    out.update(weeder_lengths())
    return out


# ---------------------------------------------------------------------------
# 1차 예초 장치 하네스 H-W1~W5 (2026-11-23, electrical-architecture 10.2절 P6'·P15·S15·S16·D10·D11). 모두 잠정.
# 경로: 제어함 앞 줄 오른쪽 글랜드 (2차 팔 베이스 H-C5·C6 자리는 왼쪽, 1차에는 비어 있음) → 받침 위 → 오른쪽 레일 안쪽 →
# 장착판 구멍 (그로밋, 하단·상단 레일 사이 Z 470) → 붐 위 → 레일 안쪽 끝 위 드라이버 함 (헤드 VESC, 슬라이드 드라이버, KHD,
# weeder.build_cad 의 weeder_head_driver 자리). 헤드 VESC 는 고정 (CAD 그대로) 이라 헤드 상선과 캐리지 센서선은
# 케이블 체인으로 캐리지까지 간다. 체인 고정점 = 스윙 축 행정 가운데, 체인 안 선 길이 = 행정/2 + π × 굽힘 반경.
CHAIN_BEND_R_MM = 75.0      # 잠정: 3C×2.5 mm² 고유연 외경 약 10 mm × 7.5 (체인 품번 선정 때 확인)
WEEDER_GLAND_Y = -165.0     # 앞 줄 오른쪽 바깥 (전원), 신호는 옆 −99. 길이 차이는 무시


def weeder_anchors() -> Dict[str, Point]:
    from orchard_rover import weeder as wd

    e, p, w = EnclosureParams(), SuspensionParams(), wd.P
    s = w.side
    zg = e.box_z[0] - e.gland_h
    zu = z_tray(p) + e.tray_t + 10.0
    lo, hi = wd.mount_layout(w, w.slide_min), wd.mount_layout(w, w.slide_max)
    x = w.mount_x
    z_box = lo["rail_z1"] + 20.0                                 # 드라이버 함 가운데 (레일 윗면 + 20)
    y_rail_in = p.frame_half_w - p.frame_profile                 # 레일 안쪽 면
    return {
        "gland": (e.gland_x[1], WEEDER_GLAND_Y, zg),
        "tray_front": (e.box_x[1] + 20.0, WEEDER_GLAND_Y, zu),
        "rail_inside": (x, s * (y_rail_in - 20.0), zu),
        "plate_hole_in": (x, s * (y_rail_in - 20.0), 470.0),
        "plate_hole_out": (x, s * lo["plate_y1"], 470.0),
        "boom_end": (x, s * lo["boom_y1"], lo["rail_z1"] + 10.0),
        "driver_box": (x, s * (w.rail_y0 + 100.0), z_box),
        "slide_motor": (x, s * (lo["rail_y1"] - 45.0), lo["rail_z1"] + 35.0),
        "chain_fixed": (x, s * 0.5 * (lo["pivot_y"] + hi["pivot_y"]), lo["rail_z1"] + 10.0),
        "pivot_lo": (x, s * lo["pivot_y"], lo["carriage_z0"]),
        "arm_end": (x, s * lo["head_y"], lo["arm_z"]),           # 스윙 암 끝 = 헤드 (촉수·스윙 센서도 이 근처)
    }


def weeder_chain_cable_mm() -> float:
    """케이블 체인 안 선 길이 (행정/2 + 굽힘 반원)."""
    from orchard_rover import weeder as wd

    return 0.5 * (wd.P.slide_max - wd.P.slide_min) + math.pi * CHAIN_BEND_R_MM


def weeder_lengths() -> Dict[str, float]:
    """H-W1~W5 설치 길이 mm. 움직이는 선 (H-W4, H-W5) 은 고정 구간 + 체인 + 캐리지 → 암 끝."""
    a = weeder_anchors()
    feed = [a["gland"], (a["gland"][0], a["gland"][1], a["tray_front"][2]), a["tray_front"],
            (a["rail_inside"][0], a["tray_front"][1], a["tray_front"][2]), a["rail_inside"], a["plate_hole_in"],
            a["plate_hole_out"], a["boom_end"], a["driver_box"]]
    out = {"H-W1": _len(feed), "H-W2": _len(feed)}
    out["H-W3"] = _len([a["driver_box"], (a["driver_box"][0], a["slide_motor"][1], a["driver_box"][2]),
                        a["slide_motor"]])
    # 움직이는 선: 드라이버 함 → 체인 고정점 (레일 위) → 체인 (행정/2 + 반원) → 캐리지 → 스윙 축 기둥을 따라 내려가
    # 암을 따라 끝까지
    fixed = math.dist(a["driver_box"], a["chain_fixed"])
    carriage = (a["pivot_lo"][2] - a["arm_end"][2]) + abs(a["arm_end"][1] - a["pivot_lo"][1])
    run = (fixed + carriage) * hm.ROUTING_FACTOR + weeder_chain_cable_mm()
    out["H-W4"] = math.ceil((run + TERMINATION_MM) / STEP_MM) * STEP_MM
    out["H-W5"] = out["H-W4"]
    return out


# 예초 하네스 질량 어림 (BOM WD-10 0.46 kg, 2026-11-23 이 값으로 고침). 구리 8.96 g/cm³ × 단면 × 길이 × 피복·외피 배수
WIRE_JACKET_FACTOR = 1.8    # 잠정: 피복·외피·차폐가 구리 질량의 0.8 배 (유연 다심 케이블 어림)
WEEDER_CORES_MM2 = {        # 하네스 → 심선 단면 목록 (차폐·STP 는 0.25 로 셈)
    "H-W1": [3.31, 3.31],
    "H-W2": [0.25, 0.25, 0.25, 0.5, 0.5, 0.5, 0.5],
    "H-W3": [0.75, 0.75, 0.75, 0.75, 0.25, 0.25, 0.25, 0.25, 0.25, 0.5, 0.5],
    "H-W4": [2.5, 2.5, 2.5, 0.25],
    "H-W5": [0.25] * 6,
}


def weeder_harness_kg() -> Dict[str, float]:
    L = weeder_lengths()
    out = {k: sum(c) * 1e-6 * L[k] / 1000.0 * 8960.0 * WIRE_JACKET_FACTOR for k, c in WEEDER_CORES_MM2.items()}
    out["total"] = sum(out.values())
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
    "H-C8": ("Chopper resistor", 1, "2 x 6 mm2 heat resistant, DTHD size 8 single pole x2"),
    "H-C9": ("Body E-stop (L, R), 2 channel", 2, "4C x 0.5"),
    "H-C10": ("Beacon and buzzer", 1, "2C x 0.5"),
    "H-C11": ("Charge port to BMS charge input", 1, "2 x 4 mm2"),
    "H-C12": ("Reset button and key switch", 1, "4C x 0.5"),
    "H-C13": ("Charge port cover switch S-CH to MCB J_CHG", 1, "6C x 0.5"),
    "H-W1": ("Weeder 36V_T branch, box to weeder driver box (phase 1)", 1, "2 x 3.31 mm2 (12 AWG)"),
    "H-W2": ("Weeder tool bus CAN + TOOL_EN + 24 V aux (phase 1)", 1, "STP 1P + drain + 4C x 0.5"),
    "H-W3": ("Slide motor: stepper + encoder + brake, along rail (phase 1)", 1,
             "4C x 0.75 + 5C x 0.25 shielded + 2C x 0.5"),
    "H-W4": ("Head motor phase, VESC to head, in cable chain (phase 1)", 1, "3C x 2.5 high-flex shielded"),
    "H-W5": ("Swing + feeler switches to slide driver DI, in cable chain (phase 1)", 1, "2 x 3C x 0.25 high-flex"),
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
    y += plug("CHOP", "Chopper resistor IP65 Al, DTHD size 8 single pole x2", ["R+", "R-"],
              "Outside box rear (-X) wall on thermal spacer")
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
    y += plug("WD_BOX", "Weeder driver box on rail inner end (phase 1): KHD, head VESC (id 21), slide driver (0x23)",
              ["+36V_T", "0V_T", "CAN_H", "CAN_L", "CAN_SHLD", "TOOL_EN", "IO_GND", "+24V", "0V"],
              "Right side X 350, above rail. DTP 2P power, M12 A 8P signal (tentative)")
    y += plug("SLIDE_DRV_M", "Slide driver motor/encoder/brake side", ["A+", "A-", "B+", "B-", "EA", "EB", "EZ", "E5V",
                                                                      "E0V", "BRK+", "BRK-"], "Closed-loop stepper")
    y += plug("SLIDE_MOTOR", "NEMA23 brake motor at rail outer end", ["A+", "A-", "B+", "B-", "EA", "EB", "EZ", "E5V",
                                                                     "E0V", "BRK+", "BRK-"], "WD-03 (not chosen)")
    y += plug("HEAD_VESC_M", "Head VESC motor side", ["U", "V", "W", "SHLD"], "Fixed in weeder driver box")
    y += plug("HEAD_MOTOR", "Head BLDC on swing arm end (WD-01)", ["U", "V", "W", "SHLD"],
              "Via cable chain, MT30 or direct")
    y += plug("SLIDE_DRV_DI", "Slide driver DI (0x60FD): swing, feeler", ["SW+", "SW_S", "SW0", "FL+", "FL_S", "FL0"],
              "Home switch WD-09 plugs in directly (own M8 cable)")
    y += plug("ARM_SENS", "Swing angle + feeler switches, M8 3P x 2", ["SW+", "SW_S", "SW0", "FL+", "FL_S", "FL0"],
              "Broken wire = trip / tree (safe side)")
    y += plug("SR", "Safety relay / MCU inputs in box", ["CH1a", "CH1b", "CH2a", "CH2b", "RST_a", "RST_b", "KEY_a",
                                                        "KEY_b", "+24V", "0V"], "safety-circuit.md")
    y += plug("BUS", "Main bus / power distribution in box", ["B+", "B-", "R+", "R-", "+24V_A", "0V_A", "+36V_T",
                                                              "0V_T", "+BUS_J2", "0V_BUS_J2"], "power-architecture.md")
    y += plug("MCU", "MCU / SBC signal side in box", ["CAN_H", "CAN_L", "BRK24+", "BRK24-", "DRV_EN", "TOOL_EN",
                                                      "IO_GND", "GMSL2"], "CAN term 120R at MCU end")
    y += plug("BUS_T1", "Phase 1 tool feed in box: 36V_T after FU 20 A + KT", ["+36V_T", "0V_T"],
              "Same 36V_T rail as arm tool (phase 2)")
    y += plug("MCU_T1", "Phase 1 tool bus in box: MCB FDCAN1 arm port, TOOL_EN, aux 24 V",
              ["CAN_H", "CAN_L", "CAN_SHLD", "TOOL_EN", "IO_GND", "+24V", "0V"], "Term 120R at MCB and head VESC end")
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
    y += cable("H-C8", L["H-C8"], ["6.0 BN", "6.0 BN"], CHASSIS_TABLE["H-C8"][0])
    for side in ("L", "R"):
        y += cable(f"H-C9_{side}", L["H-C9"], ["0.5 BN", "0.5 WH", "0.5 BU", "0.5 BK"], f"E-stop {side}")
    y += cable("H-C10", L["H-C10"], ["0.5 RD", "0.5 BK"], CHASSIS_TABLE["H-C10"][0])
    y += cable("H-C11", L["H-C11"], ["4.0 RD", "4.0 BK"], CHASSIS_TABLE["H-C11"][0])
    y += cable("H-C12", L["H-C12"], ["0.5 BN", "0.5 WH", "0.5 BU", "0.5 BK"], CHASSIS_TABLE["H-C12"][0])
    y += cable("H-C13", L["H-C13"], ["0.5 BN", "0.5 WH", "0.5 BU", "0.5 BK", "0.5 GY", "0.5 PK"], CHASSIS_TABLE["H-C13"][0])
    y += cable("H-W1", L["H-W1"], ["3.31 RD", "3.31 BK"], CHASSIS_TABLE["H-W1"][0])
    y += cable("H-W2", L["H-W2"], ["0.25 WH STP", "0.25 BU STP", "DRAIN", "0.5 VT", "0.5 GY", "0.5 RD", "0.5 BK"],
               CHASSIS_TABLE["H-W2"][0])
    y += cable("H-W3", L["H-W3"], ["0.75 BK", "0.75 GN", "0.75 RD", "0.75 BU", "0.25 WH", "0.25 GY", "0.25 YE",
                                   "0.25 RD", "0.25 BK", "0.5 VT", "0.5 BN"], CHASSIS_TABLE["H-W3"][0])
    y += cable("H-W4", L["H-W4"], ["2.5 BK", "2.5 BN", "2.5 GY", "SHLD"], CHASSIS_TABLE["H-W4"][0])
    y += cable("H-W5", L["H-W5"], ["0.25 BN", "0.25 BK", "0.25 BU", "0.25 BN", "0.25 BK", "0.25 BU"],
               CHASSIS_TABLE["H-W5"][0])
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
    y += link("BUS_T1", [1, 2], "H-W1", [1, 2], "WD_BOX", [1, 2])
    y += link("MCU_T1", [1, 2, 3, 4, 5, 6, 7], "H-W2", [1, 2, 3, 4, 5, 6, 7], "WD_BOX", [3, 4, 5, 6, 7, 8, 9])
    w11 = list(range(1, 12))
    y += link("SLIDE_DRV_M", w11, "H-W3", w11, "SLIDE_MOTOR", w11)
    y += link("HEAD_VESC_M", [1, 2, 3, 4], "H-W4", [1, 2, 3, 4], "HEAD_MOTOR", [1, 2, 3, 4])
    y += link("SLIDE_DRV_DI", [1, 2, 3, 4, 5, 6], "H-W5", [1, 2, 3, 4, 5, 6], "ARM_SENS", [1, 2, 3, 4, 5, 6])
    return "\n".join(y) + "\n"


def main() -> None:
    L = chassis_lengths()
    print("=== 차체 하네스 설치 길이 mm (F11 배치, 잠정) ===")
    for k, v in L.items():
        name, qty, wire = CHASSIS_TABLE[k]
        print(f"{k:6s} {v:6.0f}  x{qty}  {name}  [{wire}]")
    kg = weeder_harness_kg()
    print(f"=== 예초 하네스 질량 어림: {kg['total']:.3f} kg (BOM WD-10 0.46), 체인 안 선 {weeder_chain_cable_mm():.0f} mm ===")
    print("=== 본딩 브레이드 (F12, 잠정) ===")
    for b in bonding_plan():
        print(f"{b['name']:40s} x{b['qty']}  {b['mm2']:g} mm²  {b['length_mm']:5.0f} mm  {b['r_mohm']:.1f} mΩ")
    CHASSIS_YAML.write_text(render_chassis_yaml(), encoding="utf-8", newline="\n")
    print(f"-> {CHASSIS_YAML}")


if __name__ == "__main__":
    main()
