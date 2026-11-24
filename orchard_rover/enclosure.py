"""차체 배치·커버 (WBS F11, I2, I5) — 제어함·배터리 팩 배치, 관절 커버, 경고 표시 위치, 질량·무게중심.

구동체 좌표 (X 전방, Y 좌측, Z 상방, 지면 Z 0). 팔 커버는 팔 좌표 (J2 축 원점, arm_assembly 와 같음).

배치 (2026-11-07, 잠정, docs/enclosure-layout.md). 프레임 안 (레일 사이, Z 330~680) 에 모두 넣는다. 팔이 이 공간에
들어가는 자세는 금지 구역 KF·KR 안뿐이고, 바닥 지상고 290 을 지킨다:
  - 받침 (CH-32): Al 3t 판금, 하단 레일 윗면 (Z 330) 에 걸침, 아래로 접은 리브 3 줄 (|Y| ≤ 355).
  - 제어함 400×300×150 (Z6, power_budget.BOX_MM): 가운데 눕힘 (X 300 × Y 400 × Z 150). 뚜껑은 위 (+Z):
    차동 크로스 (X −150) 와 J1 크로스멤버 (X 240) 사이 상단 창 (X −130~220) 으로 연다. 방열판 2 장은 ±Y 벽 창에
    개스킷으로 붙고 세로 핀이 레일 쪽 (밖) 을 향한다 (sealing-design 8.2). 글랜드는 바닥 판에만 (8.3),
    받침 창으로 케이블이 내려간다.
  - 배터리 팩 10S6P (Z7): 뒤쪽, 받침 위. 뒤 개구 (상·하 크로스 사이) 로 뒤로 밀어 뺀다. 팩 커넥터는 앞 (제어함 쪽).
  - 차체 비상정지 버튼 ×2: 뒤 기둥 뒷면. 경광등: 좌측 뒤 기둥 위. 충전구·키 스위치: 뒤 상단 크로스 뒷면.
  - 팔 커버 (I2): J1 (크로스멤버 아래 고정), J2 (J1 회전부), J3·J4 (전완), J5 (요크), J6 (손목 블록 뒤).

1차 (2026-11-19 범위 변경, phase=1 기본): J1 커버·팔 커버 없음, 적재대·예초 장치 (weeder) 를 더한다. 질량은
mass_items(phase) — 1차는 팔 DC-DC·홀드업·팔 베이스 하네스·J1 커버를 빼고 예초 장치·적재대 (group "attachment") 를 더한다.
간격은 clearance_report(phase) — 1차는 clearance_report_phase1 (적재대·예초 장치 포함), 2차는 아래 그대로.

검사 (F11 `자동` 15 mm, I2 `자동` 가동 범위 간섭 0):
  clearance_report() — 정적 배치 부품 ↔ 차동 바 스윙 (로커 ±14°), J1, 팔 운반 자세 (transport_check.CANDIDATES),
  서스펜션 가동 범위 (로커 ±14° × 보기 ±15°). 팔 커버의 가동 범위 간섭은 motion_check·transport_check 가 함께 본다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Dict, List, Tuple

import cadquery as cq

from orchard_rover.rocker_bogie_params import SuspensionParams

RHO_AL = 2.70e-6      # kg/mm³
RHO_7075 = 2.81e-6    # kg/mm³, 7075-T651 (보기 판·보기 외측 판·피벗 클램프, BOM CH-08·09·14). 2026-11-13 롤업 보정
RHO_ASA = 1.07e-6     # kg/mm³, ASA (UV 안정 수지, sealing-design 6절 커버 재질 후보)
MIN_CLEAR = 15.0      # F11 `자동` 기준 (mm)

COL = {
    "tray": cq.Color(0.7, 0.7, 0.72), "battery": cq.Color(0.15, 0.3, 0.6), "box": cq.Color(0.75, 0.75, 0.7),
    "lid": cq.Color(0.65, 0.65, 0.6), "sink": cq.Color(0.3, 0.3, 0.32), "gland": cq.Color(0.1, 0.1, 0.1),
    "estop": cq.Color(0.95, 0.8, 0.1), "button": cq.Color(0.85, 0.1, 0.1), "beacon": cq.Color(1.0, 0.55, 0.0),
    "cover": cq.Color(0.9, 0.9, 0.88), "label": cq.Color(1.0, 0.85, 0.0), "shade": cq.Color(0.95, 0.95, 0.95),
}


@dataclass(frozen=True)
class EnclosureParams:
    # --- 받침 (CH-32) ---
    # 2026-11-08 경감 R10 (잠정): 판 3 → 2 mm. 리브는 접지 않고 Al 5052 3 t L 앵글을 리벳 체결해 3 mm 를 유지
    # (tray_check: 리브 + 판 유효 폭 T 단면, 동하중 ×3)
    tray_x: Tuple[float, float] = (-455.0, 215.0)
    tray_half_y: float = 395.0            # 하단 레일 (중심 Y ±380, 폭 40) 윗면에 걸침
    tray_t: float = 2.0
    rib_t: float = 3.0
    rib_h: float = 30.0                   # 아래 리브 높이 (레일 안쪽, |Y| ≤ rib_half_y)
    rib_half_y: float = 355.0
    rib_x: Tuple[float, ...] = (-455.0, -150.0, 212.0)
    # --- 배터리 팩 (BT-01~03) ---
    # 2026-11-08 경감 S1: 10S6P → 10S5P (X 290 → 245), 2026-11-09 사용자 결정으로 10S6P P50B (셀 60) 로 되돌림.
    # 앞 면 (팩 커넥터, 50 mm² 팩 출력선) 은 그대로 두고 뒤 끝을 다시 늘림 (X 245 → 290)
    bat_x: Tuple[float, float] = (-445.0, -155.0)
    bat_half_y: float = 95.0
    bat_h: float = 108.0                  # 몸통 (셀 70 세움 + 바닥·BMS·버스바)
    bat_lid_t: float = 2.0
    # --- 제어함 (EL-17), power_budget.BOX_MM 400×300×150 을 눕힘: X 300, Y 400, Z 150 ---
    # 2026-11-08 경감 R8 (잠정): 몸통·뚜껑 Al 판금 3 → 2 mm (IP65 판금함 흔한 두께, 뚜껑 평면도는 개스킷 면 리브로)
    box_x: Tuple[float, float] = (-110.0, 190.0)
    box_half_y: float = 200.0
    box_z: Tuple[float, float] = (360.0, 510.0)
    box_wall: float = 2.0
    lid_t: float = 2.0
    sink_x: Tuple[float, float] = (-95.0, 175.0)   # 방열판 베이스 (±Y 벽 창에 개스킷 10)
    sink_z: Tuple[float, float] = (365.0, 505.0)
    sink_base_t: float = 4.0
    # 2026-11-08 경감 R9 (잠정): 방열판 0.25 → 0.33 K/W (power_budget.SINK_REQUIRED_K_W). 핀 50 → 36 mm:
    # 핀 + 베이스 면적 0.75 배 (짧은 핀 효율 상승 약 5 % 포함 약 0.32 K/W, 제품 자료로 확인). 차양 필수
    fin_depth: float = 36.0
    fin_t: float = 2.0
    fin_pitch: float = 10.0
    window_margin: float = 10.0
    gland_d: float = 20.0                 # M16 글랜드 외경 어림
    gland_h: float = 18.0
    gland_x: Tuple[float, ...] = (-60.0, 140.0)
    gland_y: Tuple[float, ...] = (-165.0, -99.0, -33.0, 33.0, 99.0, 165.0)
    bracket_t: float = 3.0
    bracket_top: float = 400.0
    # --- 차양 (E7 조건안, sealing-design 8.2 4번, 2026-11-08 모델링, 잠정) ---
    # Al 5052 1 t 흰 도장 판, 뚜껑 위 25 띄움 (Ø8 스탠드오프 4, 손나사로 떼어 뚜껑 열기). 뚜껑과 양쪽 방열판 핀 윗끝을
    # 덮고 X 양 끝은 아래로 10 접음 (강성). 위·아래 열린 핀 사이 공기는 차양 아래 25 틈으로 옆으로 빠진다
    shade_t: float = 1.0
    shade_gap: float = 25.0
    shade_margin: float = 10.0            # 함·핀 바깥으로 내민 길이
    shade_lip: float = 10.0
    shade_standoff_d: float = 8.0
    # --- 버튼·경광등·충전구 ---
    estop_box: Tuple[float, float, float] = (55.0, 60.0, 60.0)   # X 깊이, Y, Z
    estop_z: float = 600.0
    estop_button_d: float = 40.0
    estop_button_len: float = 25.0
    beacon_d: float = 50.0
    beacon_h: float = 70.0


def z_tray(p: SuspensionParams) -> float:
    """받침 아랫면 Z = 하단 레일 윗면."""
    return p.z_frame_low_rail + p.frame_profile / 2


def x_frame_rear(p: SuspensionParams) -> float:
    return -p.frame_len / 2


def _box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def _cyl_axis(axis: str, r: float, a0: float, a1: float, c1: float, c2: float) -> cq.Workplane:
    """축 axis 방향 원통. a0~a1 은 축 좌표, (c1, c2) 는 나머지 두 좌표 (X 축이면 (Y, Z), Y 축이면 (X, Z), Z 축이면 (X, Y))."""
    if axis == "X":
        return cq.Workplane("YZ").circle(r).extrude(a1 - a0).translate((a0, c1, c2))
    if axis == "Y":
        return cq.Workplane("XZ").circle(r).extrude(-(a1 - a0)).translate((c1, a0, c2))
    return cq.Workplane("XY").circle(r).extrude(a1 - a0).translate((c1, c2, a0))


# ---------------------------------------------------------------------------
# 정적 배치 부품 (구동체 좌표)
# ---------------------------------------------------------------------------
def make_tray(e: EnclosureParams, p: SuspensionParams) -> cq.Workplane:
    """받침 판금: 레일 윗면에 얹는 판 + 아래 리브. 창: 제어함 글랜드 아래 (케이블 통로), 방열판 아래, 경량화."""
    z0 = z_tray(p)
    x0, x1 = e.tray_x
    t = _box(x0, x1, -e.tray_half_y, e.tray_half_y, z0, z0 + e.tray_t)
    cuts = [(e.box_x[0] + 15.0, e.box_x[1] - 15.0, -190.0, 190.0),     # 글랜드 아래 케이블 통로
            (e.bat_x[0] + 10.0, e.bat_x[1] - 10.0, 120.0, 330.0),       # 배터리 옆 (좌)
            (e.bat_x[0] + 10.0, e.bat_x[1] - 10.0, -330.0, -120.0),     # 배터리 옆 (우)
            (e.box_x[0] + 15.0, e.box_x[1] - 15.0, 240.0, 330.0),       # 방열판 아래 (좌, 공기 유입)
            (e.box_x[0] + 15.0, e.box_x[1] - 15.0, -330.0, -240.0)]     # 방열판 아래 (우)
    for a0, a1, b0, b1 in cuts:
        t = t.cut(_box(a0, a1, b0, b1, z0 - 1, z0 + e.tray_t + 1).edges("|Z").fillet(10))
    for xr in e.rib_x:
        t = t.union(_box(xr, xr + e.rib_t, -e.rib_half_y, e.rib_half_y, z0 - e.rib_h, z0))
    return t


def make_sun_shade(e: EnclosureParams, p: SuspensionParams) -> cq.Workplane:
    """차양 (E7 조건안): 뚜껑 위 shade_gap 띄운 판 + X 양 끝 아래로 접은 립 + 스탠드오프 4. 뚜껑·방열판 핀 윗끝을 덮는다."""
    x0, x1 = e.box_x[0] - e.shade_margin, e.box_x[1] + e.shade_margin
    hy = e.box_half_y + e.sink_base_t + e.fin_depth + e.shade_margin
    z_lid = e.box_z[1] + e.lid_t
    z0 = z_lid + e.shade_gap
    sh = _box(x0, x1, -hy, hy, z0, z0 + e.shade_t)
    for xa in (x0, x1 - e.shade_t):
        sh = sh.union(_box(xa, xa + e.shade_t, -hy, hy, z0 - e.shade_lip, z0))
    r = e.shade_standoff_d / 2
    for sx in (e.box_x[0] + 20.0, e.box_x[1] - 20.0):
        for sy in (-e.box_half_y + 20.0, e.box_half_y - 20.0):
            sh = sh.union(_cyl_axis("Z", r, z_lid, z0, sx, sy))
    return sh


def shade_mass_kg(e: EnclosureParams = EnclosureParams()) -> float:
    """차양 질량 kg (손계산, CAD 체적과 같음을 시험이 본다): 판 + 립 2 + Ø8 스탠드오프 4, Al."""
    lx = e.box_x[1] - e.box_x[0] + 2 * e.shade_margin
    ly = 2 * (e.box_half_y + e.sink_base_t + e.fin_depth + e.shade_margin)
    v = lx * ly * e.shade_t + 2 * e.shade_t * ly * e.shade_lip + 4 * math.pi * (e.shade_standoff_d / 2) ** 2 * e.shade_gap
    return v * RHO_AL


# 받침 (R10) 굽힘·처짐 판정 (잠정): 리브 + 판 유효 폭 (30 t) 의 T 단면 단순보, 레일 중심 간격 경간, 동하중 ×3
TRAY_YIELD_MPA = 160.0        # Al 5052-H32 σ0.2 하한 (ASTM B209 23 ksi, 잠정)
TRAY_E_MPA = 70000.0
TRAY_SF = 2.5                 # Q4 구조 안전율 관례
TRAY_DEFL_LIMIT_MM = 2.0      # 정하중 처짐 (배터리 슬라이드·글랜드 케이블, 이 계산으로 정한 값)
TRAY_DYN = 3.0


def tray_section(e: EnclosureParams = EnclosureParams()) -> Dict[str, float]:
    """리브 1 줄 (rib_t × rib_h) + 판 (유효 폭 30 t × tray_t) T 단면: 중립축, I, 리브 끝까지의 단면계수."""
    b = 30.0 * e.tray_t
    a_r, y_r = e.rib_t * e.rib_h, -e.rib_h / 2
    a_p, y_p = b * e.tray_t, e.tray_t / 2
    yb = (a_r * y_r + a_p * y_p) / (a_r + a_p)
    i = (e.rib_t * e.rib_h ** 3 / 12 + a_r * (y_r - yb) ** 2 + b * e.tray_t ** 3 / 12 + a_p * (y_p - yb) ** 2)
    c = max(e.rib_h + yb, e.tray_t - yb)
    return {"i_mm4": i, "z_mm3": i / c, "yb_mm": yb}


def tray_check(e: EnclosureParams = EnclosureParams(), p: SuspensionParams = None,
               ctrl_kg: float = None, battery_kg: float = None) -> Dict[str, float]:
    """받침 가운데 리브 (X −150) 가 배터리 절반 + 제어함 (몸통·뚜껑·방열판·브라켓·차양·내용물) 절반을 받는 경우.

    배터리는 Y ±bat_half_y, 제어함은 브라켓 (Y ±(box_half_y − 20)) 에 고르게 실린 하중으로 본다.
    M = F/2 × (L/2 − b/4) (가운데 폭 b 의 등분포, 단순지지). 처짐은 같은 하중을 가운데 집중으로 본 값 (보수적).
    """
    from orchard_rover.power_budget import BATTERIES, SELECTED_BATTERY
    p = p or SuspensionParams()
    span = 2.0 * (p.frame_half_w - p.frame_profile / 2)          # 하단 레일 중심 간격 760
    if battery_kg is None:
        battery_kg = BATTERIES[SELECTED_BATTERY].mass_kg
    if ctrl_kg is None:
        sp = make_ctrl_box(e, p)
        al = sum(sum(v.Volume() for v in sp[n].vals()) for n in
                 ("ctrl_box_body", "ctrl_box_lid", "ctrl_heatsink", "ctrl_box_bracket", "ctrl_sun_shade")) * RHO_AL
        ctrl_kg = al + sum(BOX_CONTENTS_KG.values()) + PANEL_KG["ctrl_glands"] + PANEL_KG["ctrl_vent"]
    g = 9.81
    f_bat = battery_kg / 2 * g                                   # 가운데 리브 몫
    f_box = ctrl_kg / 2 * g
    m_static = (f_bat / 2 * (span / 2 - 2 * e.bat_half_y / 4)
                + f_box / 2 * (span / 2 - 2 * (e.box_half_y - 20.0) / 4))     # N·mm
    sec = tray_section(e)
    sigma = TRAY_DYN * m_static / sec["z_mm3"]
    defl = (f_bat + f_box) * span ** 3 / (48.0 * TRAY_E_MPA * sec["i_mm4"])
    return {"span_mm": span, "battery_kg": battery_kg, "ctrl_kg": ctrl_kg, "sigma_mpa": sigma,
            "sf": TRAY_YIELD_MPA / sigma, "defl_static_mm": defl, **sec}


def battery_box(e: EnclosureParams, p: SuspensionParams) -> Tuple[float, float, float, float, float, float]:
    z0 = z_tray(p) + e.tray_t
    return (e.bat_x[0], e.bat_x[1], -e.bat_half_y, e.bat_half_y, z0, z0 + e.bat_h)


def make_battery(e: EnclosureParams, p: SuspensionParams) -> Dict[str, cq.Workplane]:
    x0, x1, y0, y1, z0, z1 = battery_box(e, p)
    body = _box(x0, x1, y0, y1, z0, z1).edges("|Z").fillet(8)
    lid = _box(x0 + 2, x1 - 2, y0 + 2, y1 - 2, z1, z1 + e.bat_lid_t).edges("|Z").fillet(6)
    conn = _box(x1, x1 + 25.0, 30.0, 90.0, z0 + 27.0, z0 + 67.0)        # 팩 커넥터 175 A + 덮개 (앞 +X 면, 좌측)
    return {"battery_pack": body, "battery_cover": lid, "battery_connector": conn}


def make_ctrl_box(e: EnclosureParams, p: SuspensionParams) -> Dict[str, cq.Workplane]:
    """제어함: 몸통 (위 개방), 위 뚜껑, ±Y 벽 창 + 방열판 2 장, 바닥 글랜드, 뒤 벽 벤트, 받침 브라켓, 초퍼 저항."""
    x0, x1 = e.box_x
    hy, (z0, z1), w = e.box_half_y, e.box_z, e.box_wall
    body = _box(x0, x1, -hy, hy, z0, z1).cut(_box(x0 + w, x1 - w, -hy + w, hy - w, z0 + w, z1 + 1))
    m = e.window_margin
    sx0, sx1 = e.sink_x
    sz0, sz1 = e.sink_z
    sink = None
    n = int((sx1 - sx0 - e.fin_t) // e.fin_pitch) + 1
    x_start = (sx0 + sx1) / 2 - e.fin_pitch * (n - 1) / 2
    for s in (1.0, -1.0):
        body = body.cut(_box(sx0 + m, sx1 - m, *sorted((s * (hy - w - 1), s * (hy + 1))), sz0 + m, sz1 - m))
        base = _box(sx0, sx1, *sorted((s * hy, s * (hy + e.sink_base_t))), sz0, sz1)
        yb = s * (hy + e.sink_base_t)
        for k in range(n):
            x = x_start + k * e.fin_pitch
            base = base.union(_box(x - e.fin_t / 2, x + e.fin_t / 2, *sorted((yb - s * 0.01, yb + s * e.fin_depth)),
                                   sz0, sz1))
        sink = base if sink is None else sink.union(base)
    lid = _box(x0, x1, -hy, hy, z1, z1 + e.lid_t)
    glands = None
    for gx in e.gland_x:
        for gy in e.gland_y:
            g = _cyl_axis("Z", e.gland_d / 2, z0 - e.gland_h, z0, gx, gy)
            glands = g if glands is None else glands.union(g)
    vent = _cyl_axis("X", 8.0, x0 - 10.0, x0, 150.0, z0 + 100.0)         # ePTFE 벤트 M12, 뒤 (−X) 벽 (브라켓 위)
    zt = z_tray(p) + e.tray_t
    brackets = (_box(x0 - e.bracket_t, x0, -hy + 20.0, hy - 20.0, zt, e.bracket_top)
                .union(_box(x1, x1 + e.bracket_t, -hy + 20.0, hy - 20.0, zt, e.bracket_top)))
    chopper = _box(x0 - 28.0, x0, -150.0, -30.0, 420.0, 460.0)          # 초퍼 저항 IP65 Al (함 밖 뒤 벽, H-C8)
    return {"ctrl_box_body": body, "ctrl_box_lid": lid, "ctrl_heatsink": sink, "ctrl_glands": glands,
            "ctrl_vent": vent, "ctrl_box_bracket": brackets, "chopper_resistor": chopper,
            "ctrl_sun_shade": make_sun_shade(e, p)}


def make_panel_parts(e: EnclosureParams, p: SuspensionParams) -> Dict[str, cq.Workplane]:
    """비상정지 버튼 ×2 (뒤 기둥 뒷면), 경광등 (좌측 뒤 기둥 위 브라켓), 충전구·키 스위치 (뒤 상단 크로스 뒷면)."""
    xr = x_frame_rear(p)
    yc = p.frame_half_w - p.frame_profile / 2                   # 기둥 중심 Y 380
    z_top = p.z_frame_top_rail                                  # 상단 레일 중심 700
    dx, sy, sz = e.estop_box
    out: Dict[str, cq.Workplane] = {}
    for tag, s in (("L", 1.0), ("R", -1.0)):
        housing = _box(xr - dx, xr, s * yc - sy / 2, s * yc + sy / 2, e.estop_z - sz / 2, e.estop_z + sz / 2)
        button = _cyl_axis("X", e.estop_button_d / 2, xr - dx - e.estop_button_len, xr - dx, s * yc, e.estop_z)
        out[f"estop_{tag}"] = housing.union(button)
    zb = z_top - p.frame_profile / 2                            # 상단 레일 아랫면 680
    xb = xr - e.beacon_d / 2 - 5.0                                # 경광등 중심 (기둥 뒷면에서 5 띄움)
    bracket = _box(xb - e.beacon_d / 2, xr, yc - 25.0, yc + 25.0, zb, zb + 10.0)
    beacon = _cyl_axis("Z", e.beacon_d / 2, zb + 10.0, zb + 10.0 + e.beacon_h, xb, yc)
    out["beacon"] = bracket.union(beacon)
    out["charge_port"] = _cyl_axis("X", 16.0, xr - 30.0, xr, -250.0, z_top)
    out["key_switch"] = _box(xr - 40.0, xr, 230.0, 270.0, z_top - 15.0, z_top + 15.0)
    return out


def static_parts(e: EnclosureParams = EnclosureParams(),
                 p: SuspensionParams = None) -> Dict[str, Tuple[cq.Workplane, cq.Color]]:
    """차체에 고정되는 배치 부품 {이름: (형상, 색)} (구동체 좌표)."""
    p = p or SuspensionParams()
    out = {"tray": (make_tray(e, p), COL["tray"])}
    for n, s in make_battery(e, p).items():
        out[n] = (s, COL["lid"] if "cover" in n else COL["battery"])
    for n, s in make_ctrl_box(e, p).items():
        c = {"ctrl_box_lid": "lid", "ctrl_heatsink": "sink", "ctrl_glands": "gland", "ctrl_vent": "gland",
             "chopper_resistor": "sink", "ctrl_box_bracket": "tray", "ctrl_sun_shade": "shade"}.get(n, "box")
        out[n] = (s, COL[c])
    for n, s in make_panel_parts(e, p).items():
        out[n] = (s, COL["beacon"] if n == "beacon" else COL["estop"] if n.startswith("estop") else COL["box"])
    return out


# ---------------------------------------------------------------------------
# 관절 커버 (I2)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class CoverSpec:
    """모터 후면 적층 커버. 내부 = 대상 부품 범위 + gap, 벽 wall, open 쪽 면은 열림 (개스킷 면).

    open_at: 열린 면 좌표 (그 축의 커버 범위 끝을 이 값으로 둔다). seal_parts: 같은 단계 구조 부품 — 커버에서 빼서
    커버가 그 면에 개스킷으로 붙는다 (판이 커버 벽의 일부가 됨). chamfer: 열린 면 반대쪽 모서리 모따기.
    """
    name: str
    parts: Tuple[str, ...]
    open_face: str                 # "+X", "-Y" …
    open_at: float
    gap: float
    wall: float
    seal_parts: Tuple[str, ...] = ()
    chamfer: float = 0.0
    note: str = ""


ARM_COVERS: Tuple[CoverSpec, ...] = (
    CoverSpec("J2_motor_cover", ("J2_motor", "J2_motor_driver"), "-Y", 110.0, 3.0, 2.0,
              note="유성 전단 (IP54 판매처 표기) 뒷면에 개스킷. 전단은 커버 밖"),
    CoverSpec("J3_motor_cover", ("J3_motor", "J3_motor_driver"), "-Y", 28.0, 3.0, 2.0,
              note="J3 링 드럼 (Y −3~25) 바깥에서 시작, 모터 몸통에 O링 띠"),
    CoverSpec("j4_motor_cover", ("j4_motor", "j4_motor_brake", "j4_motor_driver"), "+X", 670.0, 1.0, 1.5,
              seal_parts=("fore_plate_J3", "fore_offset_bracket"),
              note="+Y·−Y 반쪽 2 장, 전완판과 연결 브라켓 뒷면에 개스킷"),
    CoverSpec("j5_motor_cover", ("j5_motor", "j5_motor_brake", "j5_motor_driver"), "-Y", 94.5, 1.0, 1.5,
              note="J5 감속기 (IP65 구매 사양) 뒷면 모터 플랜지에 O링"),
    CoverSpec("j6_motor_cover", ("j6_motor_brake", "j6_motor_driver"), "+X", 907.0, 0.5, 1.0, chamfer=6.0,
              note="손목 블록 뒷면 (O링 홈) 에 붙음. 요크 뒷판과 J5 회전 간극 때문에 얇게, 뒤 모서리 모따기"),
)


def _bbox_union(shapes: List[cq.Shape]) -> cq.BoundBox:
    bb = shapes[0].BoundingBox()
    for s in shapes[1:]:
        bb = bb.add(s.BoundingBox())
    return bb


def _shell(lo: Tuple[float, float, float], hi: Tuple[float, float, float], wall: float, open_face: str,
           chamfer: float = 0.0) -> cq.Workplane:
    i = "XYZ".index(open_face[1])
    olo, ohi = list(lo), list(hi)
    for k in range(3):
        if k != i:
            olo[k] -= wall
            ohi[k] += wall
    if open_face[0] == "+":
        olo[i] -= wall
    else:
        ohi[i] += wall
    outer = _box(olo[0], ohi[0], olo[1], ohi[1], olo[2], ohi[2])
    if chamfer:
        far = ("<" if open_face[0] == "+" else ">") + open_face[1]
        outer = outer.faces(far).edges().chamfer(chamfer)
    ilo, ihi = list(lo), list(hi)
    if open_face[0] == "+":
        ihi[i] += 1.0
    else:
        ilo[i] -= 1.0
    return outer.cut(_box(ilo[0], ihi[0], ilo[1], ihi[1], ilo[2], ihi[2]))


@lru_cache(maxsize=1)
def _arm_home_shapes() -> Dict[str, cq.Shape]:
    from orchard_rover.arm_assembly import build_arm
    out = {}
    for ch in build_arm(j2_adapter=False).children:
        shp = ch.obj.val() if isinstance(ch.obj, cq.Workplane) else ch.obj
        out[ch.name] = shp.moved(ch.loc) if ch.loc is not None else shp
    return out


def make_arm_cover(spec: CoverSpec, arm: Dict[str, cq.Shape] = None) -> cq.Workplane:
    """팔 좌표 커버 형상."""
    arm = arm or _arm_home_shapes()
    bb = _bbox_union([arm[n] for n in spec.parts])
    lo = [bb.xmin - spec.gap, bb.ymin - spec.gap, bb.zmin - spec.gap]
    hi = [bb.xmax + spec.gap, bb.ymax + spec.gap, bb.zmax + spec.gap]
    i = "XYZ".index(spec.open_face[1])
    if spec.open_face[0] == "+":
        hi[i] = spec.open_at
    else:
        lo[i] = spec.open_at
    sh = _shell(tuple(lo), tuple(hi), spec.wall, spec.open_face, spec.chamfer)
    # 열린 면 테두리 판 (두께 wall): 커버 안쪽에서 첫 부품 (모터 몸통) 외곽까지 막고, 모터에 개스킷·O링 띠로 붙는다
    m = arm[spec.parts[0]].BoundingBox()
    a0 = spec.open_at - spec.wall if spec.open_face[0] == "+" else spec.open_at
    rng = {"X": (m.xmin, m.xmax), "Y": (m.ymin, m.ymax), "Z": (m.zmin, m.zmax)}
    rng[spec.open_face[1]] = (a0 - 1.0, a0 + spec.wall + 1.0)
    plate_lo = [lo[k] if k != i else a0 for k in range(3)]
    plate_hi = [hi[k] if k != i else a0 + spec.wall for k in range(3)]
    lip = _box(plate_lo[0], plate_hi[0], plate_lo[1], plate_hi[1], plate_lo[2], plate_hi[2])
    lip = lip.cut(_box(rng["X"][0], rng["X"][1], rng["Y"][0], rng["Y"][1], rng["Z"][0], rng["Z"][1]))
    sh = sh.union(lip)
    for n in spec.parts + spec.seal_parts:
        sh = sh.cut(cq.Workplane().add(arm[n]))
    return sh


def arm_covers() -> Dict[str, cq.Workplane]:
    """팔 커버 {이름: 형상} (팔 좌표). 이름은 arm_pose_render.stage_of 가 커버를 덮는 모터와 같은 단계로 본다."""
    arm = _arm_home_shapes()
    return {s.name: make_arm_cover(s, arm) for s in ARM_COVERS}


def make_j1_cover(p: SuspensionParams = None) -> cq.Workplane:
    """J1 모터·브레이크·드라이버 커버 (구동체 좌표, 고정). 위는 감속기 마운트판 아랫면에 개스킷, 바닥에 벤트."""
    from orchard_rover.base_joint import BaseJointParams, j1_drive_z, build_j1
    from orchard_rover.shoulder_joint import ShoulderParams, j1_params
    p = p or SuspensionParams()
    b = BaseJointParams()
    j1, _ = build_j1(b, p, ShoulderParams())
    shp = {ch.name: (ch.obj.val() if isinstance(ch.obj, cq.Workplane) else ch.obj) for ch in j1.children}
    bb = _bbox_union([shp["j1_motor"], shp["j1_motor_driver"]])
    z = j1_drive_z(b, p, j1_params())
    gap, wall = 3.0, 2.0
    lo = (bb.xmin - gap, bb.ymin - gap, bb.zmin - gap)
    hi = (bb.xmax + gap, bb.ymax + gap, z["mount_bottom"])
    return _shell(lo, hi, wall, "+Z")


def cover_masses() -> Dict[str, float]:
    """커버 질량 kg (ASA 어림)."""
    out = {n: sum(v.Volume() for v in s.vals()) * RHO_ASA for n, s in arm_covers().items()}
    out["J1_motor_cover"] = sum(v.Volume() for v in make_j1_cover().vals()) * RHO_ASA
    return out


# 커버가 덮는 모터의 질량 시트 body (mass_budget.BODIES) 와 X
COVER_BODY = {"J2_motor_cover": "j1", "J3_motor_cover": "j3", "j4_motor_cover": "j3", "j5_motor_cover": "j4",
              "j6_motor_cover": "j5", "J1_motor_cover": "rover"}


def arm_cover_props() -> Dict[str, Tuple[float, float, float]]:
    """팔 커버 J2~J6 의 CAD (체적 mm³, 무게중심 X, Y) — 팔 좌표. mass_budget 커버 행과 대조 (tests/test_mass_budget.py)."""
    arm = _arm_home_shapes()
    out = {}
    for spec in ARM_COVERS:
        shp = make_arm_cover(spec, arm)
        c = cq.Shape.centerOfMass(shp.val())
        out[spec.name] = (sum(v.Volume() for v in shp.vals()), c.x, c.y)
    return out


def cover_d8_effect() -> Dict[str, Dict[str, float]]:
    """팔 커버의 D8 영향. 2026-11-08 부터 커버 J2~J6 은 질량 시트 (mass_budget) 에 들어 있다.

    {관절: {now, with_covers, no_covers}}: now = with_covers = 시트 그대로 (판정값), no_covers = 시트에서 커버 행을 뺀 값.
    """
    from orchard_rover import arm_check, mass_budget as mb
    withc = {j: r["ratio"] for j, r in arm_check.joint_margins().items()}
    names = {s.name for s in ARM_COVERS}
    saved = mb._SHEET
    try:
        mb._SHEET = tuple(i for i in saved if i.name not in names)
        mb._lump.cache_clear()
        mb.j2_demand.cache_clear()
        noc = {j: r["ratio"] for j, r in arm_check.joint_margins().items()}
    finally:
        mb._SHEET = saved
        mb._lump.cache_clear()
        mb.j2_demand.cache_clear()
    return {j: {"now": withc[j], "with_covers": withc[j], "no_covers": noc[j]} for j in withc}


# ---------------------------------------------------------------------------
# 경고 표시 위치 (I5)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Label:
    id: str
    hazard: str          # 끼임, 절단, 비상정지, 배터리, 전기, 고온, 접근
    text: str
    frame: str           # "rover" 또는 팔 부품 이름 (그 부품과 함께 움직임)
    pos: Tuple[float, float, float]   # 표시 중심 (frame 좌표, 표면 위)
    normal: str          # 표면 바깥 방향 "+X" …
    size: float = 50.0


# 2차 (팔·가위) 전용 표시. 1차에는 붙이지 않는다
ARM_ONLY_LABELS = frozenset({"W1", "W2", "W3", "W5", "W11"})


def labels(e: EnclosureParams = EnclosureParams(), p: SuspensionParams = None, phase: int = 1) -> List[Label]:
    """경고 표시 위치 표. 팔 쪽 위치는 팔 좌표 홈 자세.

    phase 1 (2026-11-23, 기본): 팔 표시 (W1·W2·W3·W5·W11) 를 빼고 예초 장치·적재대 표시 W12~W16 을 더한다.
    위치는 예초 장치의 고정 부품 (장착판, 레일 윗면) 과 적재대 테 (weeder.mount_layout, DECK_*)."""
    p = p or SuspensionParams()
    xr = x_frame_rear(p)
    yc = p.frame_half_w - p.frame_profile / 2
    zt = p.z_frame_top_rail
    _, _, _, _, _, zb1 = battery_box(e, p)
    out = [
        Label("W1", "끼임", "어깨 J2: 상완·가스 스프링과 J1 브라켓 사이 손 끼임", "upper_plate_J2", (150.0, -66.0, 0.0), "-Y"),
        Label("W2", "끼임", "팔꿈치 J3: 상완과 전완 사이 손 끼임", "upper_plate_J3", (430.0, -66.0, 0.0), "-Y"),
        Label("W3", "끼임", "J1 회전: 터릿과 베이스판 사이, 팔 회전 반경 접근 금지", "rover", (370.0, -250.0, 732.0), "+Z", 40.0),
        Label("W4L", "끼임", "서스펜션·차동 링크·바퀴 끼임 (좌)", "rover", (-150.0, p.frame_half_w, zt), "+Y", 36.0),
        Label("W4R", "끼임", "서스펜션·차동 링크·바퀴 끼임 (우)", "rover", (-150.0, -p.frame_half_w, zt), "-Y", 36.0),
        Label("W5", "절단", "툴 가위 날: 툴 교체·청소 전 TOOL_EN 차단과 전원 차단", "j5_motor_cover", (916.0, 210.5, 0.0), "+Y", 40.0),
        Label("W6L", "비상정지", "비상정지 (좌): 누르면 주 접촉기·브레이크 체결", "rover", (xr, yc, e.estop_z + 55.0), "-X", 40.0),
        Label("W6R", "비상정지", "비상정지 (우)", "rover", (xr, -yc, e.estop_z + 55.0), "-X", 40.0),
        Label("W7", "배터리", "Li-ion 36 V 0.9 kWh: 단락·충격·침수 금지, 충전 0~45 °C, 손상 시 격리", "rover",
              (e.bat_x[0], 0.0, zb1 - e.bat_h / 2), "-X", 60.0),
        Label("W8", "배터리", "충전구: 지정 충전기 42 V만, 충전 중 주행 금지", "rover", (xr, -180.0, zt), "-X", 36.0),
        Label("W9", "전기", "제어함: 주 버스 차단 후 열 것, 홀드업 콘덴서 방전 대기", "rover",
              ((e.box_x[0] + e.box_x[1]) / 2, 0.0, e.box_z[1] + e.lid_t), "+Z", 60.0),
        Label("W10", "고온", "방열판 (±Y 벽)·초퍼 저항 (뒤 벽) 고온", "rover",
              ((e.box_x[0] + e.box_x[1]) / 2, 140.0, e.box_z[1] + e.lid_t), "+Z", 40.0),
        Label("W11", "접근", "작업 중 팔 반경 (약 1.5 m) 접근 금지, 원격 조작 중", "rover", (xr + 20.0, 0.0, zt + 20.0), "+Z", 36.0),
    ]
    if phase == 2:
        return out
    from orchard_rover import weeder as wd

    w = wd.P
    s = w.side
    lo = wd.mount_layout(w, w.slide_min)
    x = w.mount_x
    z_top = lo["rail_z1"]
    out = [l for l in out if l.id not in ARM_ONLY_LABELS]
    out += [
        # 장착판 바깥 면 (고정, 차체 옆에서 보임)
        Label("W12", "비산", "예초 중 비산물: 헤드에서 15 m 안 접근 금지, 조작자는 뒤쪽 10 m·보안경 (SF-W, L1)", "rover",
              (x, s * lo["plate_y1"], 600.0), "-Y" if s < 0 else "+Y", 60.0),
        # 레일 윗면 바깥 끝 쪽 (헤드 위에서 보이는 자리)
        Label("W13", "절단", "회전 줄날: 정비 전 정비 플러그 (H-W1) 분리·잠금, 헤드 정지 확인 (SF-W6)", "rover",
              (x, s * (lo["rail_y1"] - 200.0), z_top), "+Z", 40.0),
        Label("W14", "끼임", "슬라이드 캐리지·벨트 끼임: 레일에 손 넣지 말 것 (최대 0.8 m/s)", "rover",
              (x, s * (lo["rail_y0"] + 250.0), z_top), "+Z", 36.0),
        # 적재대 판 윗면 앞 가장자리 (테 안쪽, 짐을 올릴 때 보이는 자리)
        Label("W15", "적재", "적재 30 kg 이하, 끈 2개 이상, 테 위 300 mm 이하 (S23)", "rover",
              (wd.DECK_X[1] - 60.0, 0.0, wd.Z_TOP_RAIL_TOP + wd.DECK_T), "+Z", 40.0),
        # 뒤 상단 가로대 (W11 자리)
        Label("W16", "접근", "제초 중 15 m, 운반·순찰 중 3 m 접근 금지, 원격 조작 중", "rover",
              (xr + 20.0, 0.0, zt + 20.0), "+Z", 36.0),
    ]
    return out


def label_marker(l: Label, offset: float = 0.5, t: float = 1.0) -> cq.Workplane:
    """표시 위치 표지 (판 1 mm, 표면에서 offset 띄움). frame 좌표."""
    sgn, ax = (1.0 if l.normal[0] == "+" else -1.0), l.normal[1]
    i = "XYZ".index(ax)
    c = list(l.pos)
    c[i] += sgn * (offset + t / 2)
    dims = [l.size, l.size, l.size]
    dims[i] = t
    return cq.Workplane("XY").box(*dims).translate(tuple(c))


# ---------------------------------------------------------------------------
# 전체 조립 (구동체 + 팔 + 배치 + 커버)
# ---------------------------------------------------------------------------
def add_to_assembly(full: cq.Assembly, x_mount: float, z_j2: float, phase: int = 2) -> None:
    """base_joint.build_full_robot 에서 부른다: 배치 부품 (구동체 좌표). phase 2 는 J1 커버, 팔 커버 (팔 좌표 → J2 축) 도."""
    enc = cq.Assembly(name="enclosure")
    for n, (s, c) in static_parts().items():
        enc.add(s, name=n, color=c)
    if phase == 1:
        full.add(enc, name="enclosure")
        return
    enc.add(make_j1_cover(), name="J1_motor_cover", color=COL["cover"])
    full.add(enc, name="enclosure")
    cov = cq.Assembly(name="covers")
    for n, s in arm_covers().items():
        cov.add(s, name=n, color=COL["cover"])
    full.add(cov, name="covers", loc=cq.Location(cq.Vector(x_mount, 0, z_j2)))


# ---------------------------------------------------------------------------
# F11 간격 검사
# ---------------------------------------------------------------------------
def _walk(asm: cq.Assembly, loc: cq.Location, out: Dict[str, cq.Shape], prefix: str = "") -> None:
    for ch in asm.children:
        l = loc * ch.loc if ch.loc is not None else loc
        if ch.obj is not None:
            shp = ch.obj.val() if isinstance(ch.obj, cq.Workplane) else ch.obj
            out[prefix + ch.name] = shp.moved(l)
        _walk(ch, l, out, prefix)


def _compound(shapes) -> cq.Compound:
    return cq.Compound.makeCompound(list(shapes))


def static_shapes() -> Dict[str, cq.Shape]:
    """배치 부품 형상 (구동체 좌표, 간격 검사 대상). 커버는 빼다 (관절에 붙은 부품)."""
    return {n: (s.val() if len(s.vals()) == 1 else _compound(s.vals())) for n, (s, _) in static_parts().items()}


def _min_dist(a: Dict[str, cq.Shape], b: Dict[str, cq.Shape]) -> Tuple[float, str, str]:
    best = (math.inf, "", "")
    for na, sa in a.items():
        bba = sa.BoundingBox()
        for nb, sb in b.items():
            bbb = sb.BoundingBox()
            # 경계 상자 간격이 이미 best 이상이면 건너뜀
            gap = max(bba.xmin - bbb.xmax, bbb.xmin - bba.xmax, bba.ymin - bbb.ymax, bbb.ymin - bba.ymax,
                      bba.zmin - bbb.zmax, bbb.zmin - bba.zmax, 0.0)
            if gap >= best[0]:
                continue
            d = sa.distance(sb)
            if d < best[0]:
                best = (d, na, nb)
    return best


# 서스펜션 중 프레임에 고정되어 자세와 무관한 부품 (레일 바깥 면 피벗 홀더·스토퍼, 로커 축, 후방 범프 멈춤)
FRAME_FIXED = ("pivot_", "rocker_shaft", "rocker_spacer_in", "bump_")
SUSPENSION_POSES = [(r, b) for r in (-14.0, 0.0, 14.0) for b in (-15.0, 0.0, 15.0)]


def phase1_attachment_shapes(slide: float = None) -> Tuple[Dict[str, cq.Shape], Dict[str, cq.Shape]]:
    """1차 부착물 형상 (구동체 좌표): ({적재대·받침 크로스멤버·예초 장치 고정부}, {예초 장치 가동부 (슬라이드 자세 slide)})."""
    from orchard_rover import weeder as wd
    from orchard_rover.base_joint import deck_crossmembers
    from orchard_rover.rocker_bogie_cad import make_profile

    p = SuspensionParams()
    fixed = {f"deck_{m.name}": make_profile(m.length, m.axis).translate(m.center).val() for m in deck_crossmembers(p)}
    fixed.update({n: s.val() for n, s in wd.build_deck_cad().items()})
    moving = {}
    for n, s in wd.build_cad(wd.P, slide).items():
        (moving if n in wd.MOVING else fixed)[n] = s.val()
    return fixed, moving


# 1차 간격 검사에서 프레임과 닿는 것이 정상인 부품 (레일에 볼트로 붙음)
FRAME_MOUNTED = ("deck_crossmember_", "weeder_bracket", "weeder_boom")


def clearance_report_phase1() -> Dict[str, Tuple[float, str, str]]:
    """F11 `자동` (1차): 배치 부품 + 적재대 ↔ 차동 바 스윙, 배치 부품 + 적재대 + 예초 장치 (슬라이드 양 끝) ↔ 서스펜션
    가동 범위 (로커 ±14° × 보기 ±15°), 예초 장치 ↔ 프레임 (장착판 제외), 예초 장치 ↔ 배치 부품. 기준 MIN_CLEAR 이상."""
    from orchard_rover import weeder as wd
    from orchard_rover.rocker_bogie_cad import build_assembly as build_rover

    p = SuspensionParams()
    enc = static_shapes()
    deck_fixed, mov_out = phase1_attachment_shapes(wd.P.slide_max)
    _, mov_in = phase1_attachment_shapes(wd.P.slide_min)
    weeder_all = {**{n: s for n, s in deck_fixed.items() if n.startswith("weeder_")},
                  **{f"{n}@out": s for n, s in mov_out.items()}, **{f"{n}@in": s for n, s in mov_in.items()}}
    deck = {n: s for n, s in deck_fixed.items() if not n.startswith("weeder_")}
    body = {**enc, **deck}
    out: Dict[str, Tuple[float, str, str]] = {}
    worst = worst_susp = worst_wd = (math.inf, "", "")
    frame: Dict[str, cq.Shape] = {}
    for r_deg, b_deg in SUSPENSION_POSES:
        rov: Dict[str, cq.Shape] = {}
        _walk(build_rover(p, math.radians(r_deg), math.radians(b_deg)), cq.Location(), rov)
        diff = {n: s for n, s in rov.items() if n.startswith(("diff_", "link_"))}
        susp = {n: s for n, s in rov.items() if not n.startswith(("frame_", "diff_", "link_") + FRAME_FIXED)}
        frame = {n: s for n, s in rov.items() if n.startswith("frame_")}
        worst = min(worst, _min_dist(body, diff))
        worst_susp = min(worst_susp, _min_dist(body, susp))
        worst_wd = min(worst_wd, _min_dist(weeder_all, {**susp, **diff}))
    out["diff_bar_swing"] = worst
    out["suspension_travel"] = worst_susp
    out["weeder_suspension"] = worst_wd
    free = {n: s for n, s in weeder_all.items() if not n.startswith(FRAME_MOUNTED)}
    out["weeder_frame"] = _min_dist(free, frame)
    out["weeder_body"] = _min_dist(weeder_all, body)
    return out


def clearance_report(phase: int = 1) -> Dict[str, Tuple[float, str, str]]:
    """F11 `자동`: 정적 배치 부품 ↔ 각 대상의 최소 거리 (mm, 부품 쌍). 기준 MIN_CLEAR 이상.

    phase 1 (기본) 은 clearance_report_phase1, phase 2 는 차동 바 스윙·서스펜션·J1·팔 운반 자세.
    """
    if phase == 1:
        return clearance_report_phase1()
    from orchard_rover.base_joint import BaseJointParams, build_j1
    from orchard_rover.rocker_bogie_cad import build_assembly as build_rover
    from orchard_rover.shoulder_joint import ShoulderParams
    from orchard_rover.transport_check import CANDIDATES, posed_arm_shapes

    p = SuspensionParams()
    enc = static_shapes()
    out: Dict[str, Tuple[float, str, str]] = {}
    # 1. 차동 바 스윙 (로커 ±14° 범위: 바·홀더·베어링·링크·구면 베어링)
    worst = (math.inf, "", "")
    worst_susp = (math.inf, "", "")
    for r_deg, b_deg in SUSPENSION_POSES:
        rov: Dict[str, cq.Shape] = {}
        _walk(build_rover(p, math.radians(r_deg), math.radians(b_deg)), cq.Location(), rov)
        diff = {n: s for n, s in rov.items() if n.startswith(("diff_", "link_"))}
        susp = {n: s for n, s in rov.items() if not n.startswith(("frame_", "diff_", "link_") + FRAME_FIXED)}
        worst = min(worst, _min_dist(enc, diff))
        worst_susp = min(worst_susp, _min_dist(enc, susp))
    out["diff_bar_swing"] = worst
    out["suspension_travel"] = worst_susp
    # 2. J1 (고정부 + 회전부, 회전부는 요 0~315°)
    j1: Dict[str, cq.Shape] = {}
    _walk(build_j1(BaseJointParams(), p, ShoulderParams())[0], cq.Location(), j1)
    j1["J1_motor_cover"] = make_j1_cover(p).val()
    rot = ("turret", "shoulder_bracket", "gs_clevis", "j1_output_flange", "j1_output_shaft")
    worst = (math.inf, "", "")
    for yaw in range(0, 360, 45):
        posed = {}
        for n, s in j1.items():
            posed[n] = s.rotate(cq.Vector(300, 0, 0), cq.Vector(300, 0, 1), yaw) if n.startswith(rot) else s
        worst = min(worst, _min_dist(enc, posed))
    out["J1"] = worst
    # 3. 팔 운반 자세 (transport_check 후보, 팔 커버 포함)
    worst = (math.inf, "", "")
    for name, q in CANDIDATES.items():
        arm = {f"arm[{k}]": s for k, s in posed_arm_shapes(q).items()}
        d = _min_dist(enc, arm)
        worst = min(worst, (d[0], d[1], f"{name}:{d[2]}"))
    out["arm_transport"] = worst
    return out


# ---------------------------------------------------------------------------
# 질량·무게중심 (F11 `자동` 하중 계산 반영)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class MassItem:
    name: str
    group: str            # structure, drive, electrics
    mass: float
    cg: Tuple[float, float, float]
    status: str           # cad, listing, estimate
    source: str


# 제어함 내용물 (모두 어림, 잠정: 품번 미선정 F4·F5·E5. 판매처 질량 미확인)
BOX_CONTENTS_KG = {
    "주행 컨트롤러 6대 (VESC형, DR-13)": 6 * 0.22,
    "팔 DC-DC 24 V 500 W (EL-01, SD-500L-24, RS 0491251 1.15 kg, 2026-11-08 K2)": 1.15,
    "보조 DC-DC 300 W 포팅 (EL-02)": 0.5,
    "주 접촉기 K1 (EL-03)": 0.45,
    "프리차지 K2, KH, KJ2, KT, KB1~4 (EL-04,05,07,08)": 0.85,
    "안전 릴레이 SR (EL-06)": 0.25,
    "MCU, SBC, 자체 기판 2 (EL-14~16)": 0.40,
    "퓨즈·션트·버스바 (EL-12)": 0.60,
    "홀드업 콘덴서 뱅크 (EL-31)": 1.10,
    "내부 배선·단자·DIN 레일": 0.60,
}
PANEL_KG = {"estop": 0.30, "beacon": 0.30, "charge_port": 0.10, "key_switch": 0.15, "chopper_resistor": 0.50,
            "ctrl_glands": 12 * 0.02, "ctrl_vent": 0.01, "battery_connector": 0.25}
CHASSIS_HARNESS_KG = 2.6     # H-C1~C10 (구리 어림: 휠 3C×2.5 차폐 약 7 m, 신호, 팩 50 mm² 1 m, 팔 베이스 2 본). 잠정
                             # 2026-11-13 W3-b: H-C5 24V_A 4→6 mm², H-C13 충전 덮개 6C×0.5 1.05 m 추가로 +0.1
# 위 하네스 중 팔 베이스 2 본 (H-C5 전원 2×6 + 2×4 + 2×1.5 mm², H-C6 신호 STP·3C·5C·동축, 각 0.85 m) 몫 어림. 1차에서 뺀다 (잠정)
ARM_BASE_HARNESS_KG = 0.35
# 제어함 내용물 중 팔 전용 (1차에서 뺌, bom.PHASE2_IDS 의 EL-01·EL-31)
PHASE2_BOX_ITEMS = ("EL-01", "EL-31")
BONDING_KG = 0.25            # 2026-11-13 W3-b F12: 본딩 브레이드 6 mm² ×17 (H-C14, 약 5.3 m, 단자 포함) 어림. 잠정
FASTENERS_KG = 1.0           # 차체 체결류·T너트 (CH-05, CH-06) 어림. 잠정
WHEEL_KG = 2.37              # bom DR-01 질량: Tente IEP250x50-Ø20 데이터시트 2.37 kg (2026-11-13, 이전 어림 3.0)
FRAME_KG_PER_M = 1.28        # HFS5-4040 카탈로그


def _centroid(s: cq.Shape) -> Tuple[float, float, float]:
    c = cq.Shape.centerOfMass(s)
    return (c.x, c.y, c.z)


def box_contents_kg(phase: int = 1) -> Dict[str, float]:
    """제어함 내용물 {이름: kg}. phase 1 은 팔 전용 (팔 DC-DC EL-01, 홀드업 EL-31) 을 뺀다."""
    if phase == 2:
        return dict(BOX_CONTENTS_KG)
    return {k: v for k, v in BOX_CONTENTS_KG.items() if not any(t in k for t in PHASE2_BOX_ITEMS)}


@lru_cache(maxsize=2)
def mass_items(phase: int = 1) -> Tuple[MassItem, ...]:
    """구동체 질량 항목 (CAD 구조 + 구동 유닛 + 전장·배터리). 팔 시트 (mass_budget) 의 품목은 넣지 않는다.

    phase 1 (기본, 2026-11-19 범위 변경): 크로스멤버 2 본은 적재대 받침 자리, 팔 전용 전장 (EL-01, EL-31)·팔 베이스 하네스·
    J1 커버를 빼고, 예초 장치 (weeder.parts, 오른쪽) 와 적재대 (weeder.DECK_PARTS) 를 group "attachment" 로 더한다.
    phase 2 (2차, 전정): 크로스멤버는 J1 자리, 팔 전장·J1 커버 포함 (2026-11-19 이전과 같음).
    """
    import re

    from orchard_rover.base_joint import BaseJointParams, deck_crossmembers, j1_crossmembers
    from orchard_rover.rocker_bogie_cad import build_assembly as build_rover, make_profile

    from orchard_rover.drive_unit import DriveUnitParams

    p = SuspensionParams()
    unit_kg = DriveUnitParams().mass_kg          # 2026-11-08 경감 묶음 3.82 kg (for_drive 가정 4.92 는 게이트 담당이 갱신)
    rov: Dict[str, cq.Shape] = {}
    _walk(build_rover(p, 0.0), cq.Location(), rov)
    items: List[MassItem] = []
    for n, s in rov.items():
        base = re.sub(r"_[LR]$", "", n)
        c = _centroid(s)
        if base.startswith("frame_"):
            bb = s.BoundingBox()
            length = max(bb.xlen, bb.ylen, bb.zlen)
            items.append(MassItem(n, "structure", FRAME_KG_PER_M * length / 1000, c, "listing", "HFS5-4040 1.28 kg/m"))
        elif base.startswith("drive_unit_"):
            items.append(MassItem(n, "drive", unit_kg, c, "estimate",
                                  "drive_unit.DriveUnitParams.mass (휠축·베어링·하우징·커플링 포함)"))
        elif re.match(r"(coupling|wheel_shaft|wheel_bearing|bearing_housing|shaft_spacer)_", base):
            continue                                  # 구동 유닛 질량에 포함
        elif re.match(r"wheel_[FMR]$", base):
            items.append(MassItem(n, "structure", WHEEL_KG, c, "listing", "bom DR-01 2.37 kg (Tente 데이터시트)"))
        elif re.search(r"shaft|bearing|collar|pin|spacer|link|ball|eye|ring", base):
            items.append(MassItem(n, "structure", s.Volume() * 7.85e-6, c, "cad", "CAD 체적 × 강"))
        elif "pad" in base:
            items.append(MassItem(n, "structure", s.Volume() * 1.2e-6, c, "cad", "CAD 체적 × 우레탄"))
        elif re.match(r"(bogie_plate|bogie_outer_plate|pivot_clamp)$", base):
            items.append(MassItem(n, "structure", s.Volume() * RHO_7075, c, "cad", "CAD 체적 × Al 7075"))
        else:
            items.append(MassItem(n, "structure", s.Volume() * RHO_AL, c, "cad", "CAD 체적 × Al"))
    if phase == 1:
        for m in deck_crossmembers(p):
            items.append(MassItem(f"deck_{m.name}", "structure", FRAME_KG_PER_M * m.length / 1000, m.center, "listing",
                                  "HFS5-4040 적재대 받침 (2차 J1 크로스멤버와 같은 부재)"))
    else:
        for m in j1_crossmembers(BaseJointParams(), p):
            items.append(MassItem(f"J1_{m.name}", "structure", FRAME_KG_PER_M * m.length / 1000, m.center, "listing",
                                  "HFS5-4040 (팔 시트에 없음)"))
    items.append(MassItem("fasteners", "structure", FASTENERS_KG, (0.0, 0.0, 500.0), "estimate", "체결류 어림, 프레임 높이"))
    # 전장·배터리
    from orchard_rover.power_budget import BATTERIES, SELECTED_BATTERY
    e = EnclosureParams()
    sp = static_parts(e, p)
    bat = sp["battery_pack"][0].val()
    items.append(MassItem("battery_pack", "electrics", BATTERIES[SELECTED_BATTERY].mass_kg, _centroid(bat), "estimate",
                          "power_budget 선정 배터리 (10S6P P50B 6.3 kg 항목 합, 뚜껑·커넥터 제외)"))
    box_c = _centroid(sp["ctrl_box_body"][0].val())
    for n in ("tray", "ctrl_box_body", "ctrl_box_lid", "ctrl_heatsink", "ctrl_box_bracket", "battery_cover",
              "ctrl_sun_shade"):
        s = sp[n][0].val()
        items.append(MassItem(n, "electrics", s.Volume() * RHO_AL, _centroid(s), "cad", "CAD 체적 × Al"))
    items.append(MassItem("ctrl_box_contents", "electrics", sum(box_contents_kg(phase).values()), box_c, "estimate",
                          "BOX_CONTENTS_KG 합 (품번 미선정)" + (", 팔 DC-DC·홀드업 뺌" if phase == 1 else "")))
    for n, kg in PANEL_KG.items():
        if n == "estop":
            for tag in ("L", "R"):
                items.append(MassItem(f"estop_{tag}", "electrics", kg, _centroid(sp[f"estop_{tag}"][0].val()),
                                      "estimate", "IP65 버섯 버튼 + 함 어림"))
            continue
        items.append(MassItem(n, "electrics", kg, _centroid(sp[n][0].val()), "estimate", "어림"))
    if phase == 2:
        items.append(MassItem("J1_motor_cover", "electrics",
                              sum(v.Volume() for v in make_j1_cover(p).vals()) * RHO_ASA,
                              _centroid(make_j1_cover(p).val()), "cad", "CAD 체적 × ASA"))
        items.append(MassItem("chassis_harness", "electrics", CHASSIS_HARNESS_KG, (-150.0, 0.0, 330.0), "estimate",
                              "H-C1~C10 어림, 받침 높이"))
    else:
        items.append(MassItem("chassis_harness", "electrics", CHASSIS_HARNESS_KG - ARM_BASE_HARNESS_KG,
                              (-150.0, 0.0, 330.0), "estimate", "H-C1~C10 어림, 팔 베이스 H-C5·C6 뺌, 받침 높이"))
    items.append(MassItem("bonding_braids", "electrics", BONDING_KG, (0.0, 0.0, 300.0), "estimate",
                          "H-C14 본딩 브레이드 어림 (grounding-shielding.md 2.1절)"))
    if phase == 1:
        from orchard_rover import weeder as wd
        for i, part in enumerate(wd.parts()):
            items.append(MassItem(f"weeder_{i}", "attachment", part.kg, (part.x, wd.P.side * part.y, part.z),
                                  part.status, f"weeder.parts: {part.name}"))
        for i, part in enumerate(wd.DECK_PARTS):
            items.append(MassItem(f"deck_{i}", "attachment", part.kg, (part.x, part.y, part.z), part.status,
                                  f"weeder.DECK_PARTS: {part.name}"))
    return tuple(items)


def mass_summary(phase: int = 1) -> Dict[str, float]:
    """구조·구동·전장 (·1차 부착물) 질량과 무게중심 (구동체 좌표). 현재 가정 for_drive("6WD", phase) 와 비교.

    phase 1 의 attachment_kg 는 예초 장치 + 적재대, base_kg 는 그것을 뺀 구동체 (weeder.CHASSIS_KG 와 같아야 함).
    """
    items = mass_items(phase)
    out: Dict[str, float] = {}
    groups = ("structure", "drive", "electrics") + (("attachment",) if phase == 1 else ())
    for g in groups:
        sel = [i for i in items if i.group == g]
        m = sum(i.mass for i in sel)
        out[f"{g}_kg"] = m
        out[f"{g}_z"] = sum(i.mass * i.cg[2] for i in sel) / m
    tot = sum(i.mass for i in items)
    out["total_kg"] = tot
    out["base_kg"] = tot - out.get("attachment_kg", 0.0)
    for k, ax in enumerate("xyz"):
        out[f"cg_{ax}"] = sum(i.mass * i.cg[k] for i in items) / tot
    nonel = [i for i in items if i.group != "electrics"]
    m0 = sum(i.mass for i in nonel)
    out["no_electrics_kg"] = m0
    out["no_electrics_cg_z"] = sum(i.mass * i.cg[2] for i in nonel) / m0
    out["assumed_kg"] = SuspensionParams.for_drive("6WD", phase=phase).robot_mass_kg
    out["assumed_slack_kg"] = out["assumed_kg"] - m0          # 가정값 안에서 전장에 쓸 수 있는 몫
    out["excess_kg"] = tot - out["assumed_kg"]
    return out


# ---------------------------------------------------------------------------
# 보고서·내보내기
# ---------------------------------------------------------------------------
def report() -> str:
    from orchard_rover import power_budget as pb

    e, p = EnclosureParams(), SuspensionParams()
    lines = ["=== 차체 배치·커버 (F11, I2, I5) — 잠정 ===", ""]
    bx = battery_box(e, p)
    lines.append(f"배터리 팩 X {bx[0]:.0f}~{bx[1]:.0f}, Y ±{e.bat_half_y:.0f}, Z {bx[4]:.0f}~{bx[5] + e.bat_lid_t:.0f}")
    lines.append(f"제어함 X {e.box_x[0]:.0f}~{e.box_x[1]:.0f}, Y ±{e.box_half_y:.0f}, Z {e.box_z[0]:.0f}~{e.box_z[1]:.0f} "
                 f"(power_budget.BOX_MM {pb.BOX_MM}, 눕힘), 뚜껑 위 (+Z), 방열판 ±Y 벽 2 장 세로 핀 {e.fin_depth:.0f}")
    lines.append("")
    for ph, title in ((1, "1차 (제초·운반·순찰: 구동체 + 적재대 + 예초 장치)"), (2, "2차 보관 (전정: 구동체 + J1 + 팔)")):
        lines.append(f"F11 간격 — {title} (기준 ≥ {MIN_CLEAR:.0f} mm):")
        for k, (d, a, b) in clearance_report(ph).items():
            lines.append(f"  {k:18s} {d:7.1f}  {a} ↔ {b}  {'통과' if d >= MIN_CLEAR else '미달'}")
        lines.append("")
    for ph in (1, 2):
        ms = mass_summary(ph)
        lines.append(f"질량·무게중심 — {ph}차 (구동체 좌표):")
        lines.append(f"  구조 (CAD) {ms['structure_kg']:.2f} kg, Z {ms['structure_z']:.0f} | 구동 유닛 {ms['drive_kg']:.2f} kg, "
                     f"Z {ms['drive_z']:.0f} | 전장·배터리 {ms['electrics_kg']:.2f} kg, Z {ms['electrics_z']:.0f}")
        if ph == 1:
            lines.append(f"  예초 장치·적재대 {ms['attachment_kg']:.2f} kg, Z {ms['attachment_z']:.0f} "
                         f"(빼면 {ms['base_kg']:.2f} kg = weeder.CHASSIS_KG). 팔 DC-DC·홀드업·팔 베이스 하네스 "
                         f"{ARM_BASE_HARNESS_KG:.2f}·J1 커버 뺌")
        lines.append(f"  합계 {ms['total_kg']:.2f} kg, CG ({ms['cg_x']:.0f}, {ms['cg_y']:.0f}, {ms['cg_z']:.0f})")
        lines.append(f"  가정 구동체 for_drive('6WD', phase={ph}) {ms['assumed_kg']:.2f} kg: 전장 없이 {ms['no_electrics_kg']:.2f} kg "
                     f"(여분 {ms['assumed_slack_kg']:.2f} kg) → 전장·배터리는 가정값에 들어 있지 않다. 초과 {ms['excess_kg']:+.2f} kg")
        lines.append("")
    tc_ = tray_check(e, p)
    lines.append(f"받침 (R10, 판 {e.tray_t:g} t + 리브 {e.rib_t:g}×{e.rib_h:g}): 가운데 리브 배터리 {tc_['battery_kg']:.2f} + "
                 f"제어함 {tc_['ctrl_kg']:.2f} kg 의 절반씩, 경간 {tc_['span_mm']:.0f}, ×{TRAY_DYN:g} σ {tc_['sigma_mpa']:.1f} MPa "
                 f"→ 안전율 {tc_['sf']:.2f} (기준 {TRAY_SF}), 정하중 처짐 {tc_['defl_static_mm']:.2f} mm (기준 {TRAY_DEFL_LIMIT_MM})")
    lines.append(f"차양 (E7 조건안): Al {e.shade_t:g} t, 뚜껑 위 {e.shade_gap:g}, {shade_mass_kg(e):.2f} kg. 방열판 "
                 f"{pb.SINK_REQUIRED_K_W:g} K/W (핀 {e.fin_depth:g}): E7 여유 차양 {pb.e7_margin_c():.1f} °C, "
                 f"차양 없음 {pb.e7_margin_c(shaded=False):.1f} °C (한계 열저항 {pb.required_sink_k_w():.3f} K/W)")
    lines.append("")
    lines.append("커버 질량 (ASA, 2차 팔 관절):")
    for n, m in cover_masses().items():
        lines.append(f"  {n:18s} {m * 1000:6.0f} g")
    lines.append("")
    lines.append("경고 표시 위치 (I5, 1차: 팔 W1·W2·W3·W5·W11 빼고 예초·적재 W12~W16, 2026-11-23):")
    for l in labels(e, p):
        lines.append(f"  {l.id:4s} {l.hazard:5s} {l.frame:16s} ({l.pos[0]:.0f}, {l.pos[1]:.0f}, {l.pos[2]:.0f}) {l.normal}  {l.text}")
    return "\n".join(lines)


def label_shapes_world(x_mount: float = 300.0, z_j2: float = 958.0, phase: int = 1) -> Dict[str, cq.Shape]:
    """표지 형상 (구동체 좌표, 팔 홈 자세)."""
    arm_frames = set()
    out = {}
    for l in labels(phase=phase):
        m = label_marker(l).val()
        if l.frame != "rover":
            arm_frames.add(l.frame)
            m = m.translate(cq.Vector(x_mount, 0, z_j2))
        out[l.id] = m
    return out


def render_labels(out_png: Path, phase: int = 1) -> None:
    """경고 표시 위치 그림 (matplotlib 3D, 회색 로봇 + 노란 표지 + 번호)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    from orchard_rover.base_joint import build_full_robot

    full, info = build_full_robot(0.0, with_enclosure=True, phase=phase)
    shapes: Dict[str, cq.Shape] = {}
    _walk(full, cq.Location(), shapes)
    fig = plt.figure(figsize=(16, 10), dpi=100)
    views = [((22, -130), "rear-right"), ((22, -50), "front-right")]   # azim −130·−50 = 오른쪽 (−Y, 예초 장치 쪽)
    lab = label_shapes_world(info.get("x_mount", 300.0), info.get("z_j2_axis", 958.0), phase=phase)
    # 축 범위: 모든 형상의 경계 상자 + 50 mm, 축 비율은 실제 길이 (1차 예초 헤드가 Y −1.5 m 밖까지 나간다, 2026-11-24)
    bbs = [s.BoundingBox() for s in list(shapes.values()) + list(lab.values())]
    lims = [(min(getattr(b, a + "min") for b in bbs) - 50.0, max(getattr(b, a + "max") for b in bbs) + 50.0)
            for a in "xyz"]
    lims[2] = (min(0.0, lims[2][0]), lims[2][1])
    for k, (view, title) in enumerate(views):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        polys = []
        for s in shapes.values():
            verts, faces = s.tessellate(6.0, 0.5)
            v = [(q.x, q.y, q.z) for q in verts]
            polys += [[v[i] for i in f] for f in faces]
        ax.add_collection3d(Poly3DCollection(polys, facecolor="#b8b8bc", edgecolor="none", alpha=0.35))
        lp = []
        for s in lab.values():
            verts, faces = s.tessellate(1.0, 0.5)
            v = [(q.x, q.y, q.z) for q in verts]
            lp += [[v[i] for i in f] for f in faces]
        ax.add_collection3d(Poly3DCollection(lp, facecolor="#ffd000", edgecolor="#d00000", linewidths=0.6))
        for lid, s in lab.items():
            c = s.Center()
            ax.text(c.x, c.y, c.z + 40, lid, color="#c00000", fontsize=9, weight="bold")
        ax.set_xlim(*lims[0]); ax.set_ylim(*lims[1]); ax.set_zlim(*lims[2])
        ax.set_box_aspect(tuple(h - l for l, h in lims))
        ax.view_init(elev=view[0], azim=view[1])
        ax.set_title(f"Warning label positions (I5, phase {phase}, tentative) — {title}")
        ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def export(out: Path) -> str:
    out.mkdir(parents=True, exist_ok=True)
    asm = cq.Assembly(name="warning_labels")
    for n, s in label_shapes_world().items():
        asm.add(cq.Workplane().add(s), name=n, color=COL["label"])
    asm.save(str(out / "warning_labels.step"))
    txt = report()
    (out / "enclosure_report.txt").write_text(txt + "\n", encoding="utf-8")
    try:
        render_labels(out / "warning_labels.png")
    except ImportError:
        pass
    return txt


if __name__ == "__main__":
    print(export(Path(__file__).resolve().parents[1] / "output" / "robot"))
