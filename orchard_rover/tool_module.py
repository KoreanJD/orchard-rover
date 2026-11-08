"""툴 모듈 (WBS H4, H5) — 전동 가위 외형 + 툴 브라켓 + 수동 퀵체인저 (ISO 9409-1-50-4-M6 플랜지에 체결).

팔 좌표계 (arm_assembly 와 같음): X 전개 방향, Y 관절 피치 축, Z 상방. ISO 플랜지 면 X = 1050 (wrist_joint).
홈 자세에서 J6 축 = X 축 (Y 0, Z 0). 모든 부품은 체인 단계 5 (J6 출력, iso_flange 와 함께 움직임).

적층 (X):
  1047 ~ 1050  로봇측 판 센터링 스피곳 Ø31.5 (플랜지 리세스 깊이 3)
  1050 ~ 1062  qc_robot: 로봇측 판 Ø90 × 12 (Al 7075), M6 ×4 (PCD 50, 45°) 플랜지 체결, Ø6 다웰 (플랜지 위치핀 구멍, Y 0 / Z +25)
               → 위치결정 핀 2 개 (Ø6 g6 경화, 둥근 핀 +Y 28, 다이아몬드 핀 −Y 28) 앞으로 8 돌출
               → 잠금 M6 탭 2 개 (Y ±30, Z +22), 툴 착좌 근접 센서 M8 (Y 0, Z +36), 스프링 접점 블록 (Z −28 ~ −40)
  1062 ~ 1074  qc_tool: 툴측 판 Ø90 × 12 (Al 7075), 핀 부시 구멍, 잠금 캡티브 손나사 M6 ×2 (머리 Ø16, 브라켓 밑판 구멍으로 T 렌치), 접점 패드 블록
  1074 ~ 1080  툴 브라켓 밑판 (Al 6061), 앞쪽으로 U 받침 + 클램프 띠 2 개가 가위 손잡이를 잡는다
  1082 ~ 1387  가위 외형 (마끼다 DUP361 305 × 43 × 106, 판매처 표기 치수. 형상은 상자 근사)

가위 손잡이 중심선은 J6 축 위 (Y 0, Z 0). 날은 +Z 쪽 (머리 상자 Z −25 ~ +81).
트리거는 손잡이 아래 (−Z) 머리 쪽. 트리거 작동기 (24 V 당김 솔레노이드, 품번 미선정) 가 받침 아래에 붙는다.

질량은 금속 부품 CAD 체적 × 밀도 + 구매품 판매처 값·어림. 전부 `잠정`이고 H3 실측으로 바꾼다.

팔 조립에 붙이는 방법 (기존 모듈 기본 출력은 바꾸지 않는다):
  attach(asm)                   이미 만든 cq.Assembly 에 툴 부품을 더한다 (build_arm() 결과 등)
  parts_for_motion_check()      motion_check.load_parts() + 툴 부품 (단계 5)
  transport_with_tool(q)        transport_check.check_pose 결과 + 툴 ↔ 정적부·팔 단계 0~3 거리
  d8_what_if(...)               mass_budget 의 툴 상수를 잠시 바꿔 arm_check.joint_margins 를 다시 계산 (끝나면 되돌림)
"""

from __future__ import annotations

import contextlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterator, List, Tuple
from unittest import mock

import cadquery as cq

X_FLANGE = 1050.0          # wrist_joint.WristParams x_flange (arm_assembly 에서 500 + 450 + 100)
FLANGE_PIN = (0.0, 25.0)   # iso9409_flange 위치핀 Ø6 (Y, Z), 깊이 6
FLANGE_RECESS_D = 31.5     # 센터링 리세스 Ø31.5 × 3
FLANGE_PCD = 50.0
STAGE = 5                  # arm_pose_render 체인 단계 (J6 출력)

RHO_AL = 2.70e-6           # kg/mm³ 6061
RHO_AL7075 = 2.81e-6
RHO_ST = 7.85e-6
RHO_POM = 1.41e-6          # 접점 블록 절연체

COL = {
    "qc": cq.Color(0.75, 0.75, 0.2), "bracket": cq.Color(0.55, 0.55, 0.6), "shear": cq.Color(0.1, 0.45, 0.55),
    "blade": cq.Color(0.8, 0.8, 0.82), "steel": cq.Color(0.3, 0.3, 0.3), "contact": cq.Color(0.9, 0.9, 0.9),
    "actuator": cq.Color(0.15, 0.15, 0.15), "sensor": cq.Color(0.9, 0.5, 0.1),
}


@dataclass(frozen=True)
class ShearSpec:
    """가위 외형·질량. 기본은 마끼다 DUP361 (H2 1순위, `잠정`)."""
    name: str = "Makita DUP361Z"
    length: float = 305.0         # 판매처·매뉴얼 표기 (makita.in DUP361, 매뉴얼 '305 mm')
    width: float = 43.0
    height: float = 106.0
    mass_kg: float = 0.82         # 가위부 (tools4trade 0.82 kg, EPTA 약 0.8 kg). 케이블·스위치 박스 제외
    cut_mm: float = 33.0
    handle_len: float = 190.0     # 손잡이 상자 길이 (어림, 사진 비례)
    handle_h: float = 50.0        # 손잡이 상자 높이 (어림)
    blade_len: float = 30.0       # 머리 앞 날 돌출 (어림)


@dataclass(frozen=True)
class ToolParams:
    x_flange: float = X_FLANGE
    plate_d: float = 90.0         # 퀵체인저 판 지름 (플랜지 Ø63 보다 크다: 잠금 나사·접점·센서 자리)
    plate_t: float = 12.0
    spigot_h: float = 3.0
    pin_d: float = 6.0            # 위치결정 핀 Ø6 g6 (경화 연삭), 툴측 경화 부시 H7 (QcFit)
    pin_y: float = 28.0           # 핀 ±Y (간격 56)
    pin_len: float = 8.0          # 로봇측 판 앞면에서 돌출
    lock_pts: Tuple[Tuple[float, float], ...] = ((30.0, 22.0), (-30.0, 22.0))   # 잠금 손나사 M6 (Y, Z)
    sensor_pt: Tuple[float, float] = (0.0, 36.0)                                 # 착좌 근접 센서 M8 (Y, Z)
    contact_box: Tuple[float, float, float, float] = (-12.0, 12.0, -40.0, -28.0)  # 접점 블록 Y0, Y1, Z0, Z1
    bracket_t: float = 6.0
    gap: float = 2.0              # 브라켓 밑판 → 가위 뒤끝
    wall: float = 4.0             # 받침 두께
    shear: ShearSpec = field(default_factory=ShearSpec)

    @property
    def x_qc_robot(self) -> float:
        return self.x_flange

    @property
    def x_qc_tool(self) -> float:
        return self.x_flange + self.plate_t

    @property
    def x_bracket(self) -> float:
        return self.x_flange + 2 * self.plate_t

    @property
    def x_shear(self) -> float:
        return self.x_bracket + self.bracket_t + self.gap

    @property
    def x_tip(self) -> float:
        return self.x_shear + self.shear.length


# 구매품·어림 질량 (CAD 로 부피를 만들지 않거나 밀도가 의미 없는 것), kg. 전부 `잠정`
PURCHASED_KG: Dict[str, Tuple[float, str]] = {
    "tool_trigger_actuator": (0.08, "24 V 당김 솔레노이드 행정 10 mm 급 + 레버, 품번 미선정 어림"),
    "tool_contact_sensor": (0.05, "TL-04 IP67 리밋 스위치 어림"),
    "tool_seat_sensor": (0.02, "M8 근접 센서 (착좌 감지) 어림"),
    "tool_pigtail": (0.06, "툴측 접점 → 가위 커넥터 피그테일 2×2.5 mm² + 신호 0.3 m 어림"),
    "tool_fasteners": (0.04, "M6 ×4, 손나사 ×2, 클램프 볼트 어림"),
}


def _box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def _cyl_x(x0: float, x1: float, d: float, y: float = 0.0, z: float = 0.0) -> cq.Workplane:
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, y, z))


def _qc_robot(p: ToolParams) -> cq.Workplane:
    x0, x1 = p.x_qc_robot, p.x_qc_robot + p.plate_t
    plate = _cyl_x(x0, x1, p.plate_d).union(_cyl_x(x0 - p.spigot_h, x0, FLANGE_RECESS_D - 0.05))
    r = FLANGE_PCD / 2
    for a in (45, 135, 225, 315):
        y, z = r * math.cos(math.radians(a)), r * math.sin(math.radians(a))
        plate = plate.cut(_cyl_x(x0 - 5, x1 + 1, 6.6, y, z)).cut(_cyl_x(x1 - 6.5, x1 + 1, 11.0, y, z))   # M6 머리 묻힘
    plate = plate.cut(_cyl_x(x0 - 1, x0 + 4, p.pin_d, *FLANGE_PIN))           # 플랜지 다웰 구멍 (판 쪽 4)
    for sy in (1, -1):
        plate = plate.cut(_cyl_x(x1 - 10, x1 + 1, p.pin_d, sy * p.pin_y, 0.0))  # 위치결정 핀 압입 구멍
    for y, z in p.lock_pts:
        plate = plate.cut(_cyl_x(x1 - 10, x1 + 1, 5.0, y, z))                 # M6 탭 하경
    plate = plate.cut(_cyl_x(x0 - 1, x1 + 1, 8.0, *p.sensor_pt))              # M8 센서 관통
    y0, y1, z0, z1 = p.contact_box
    plate = plate.cut(_box(x1 - 8, x1 + 1, y0, y1, z0, z1))                    # 스프링 접점 블록 포켓
    return plate


def _qc_tool(p: ToolParams) -> cq.Workplane:
    x0, x1 = p.x_qc_tool, p.x_qc_tool + p.plate_t
    plate = _cyl_x(x0, x1, p.plate_d)
    for sy in (1, -1):
        plate = plate.cut(_cyl_x(x0 - 1, x1 + 1, p.pin_d, sy * p.pin_y, 0.0))  # 부시 (H7, 경화 부시 압입 전제)
    for y, z in p.lock_pts:
        plate = plate.cut(_cyl_x(x0 - 1, x1 + 1, 6.6, y, z))                  # 손나사 관통
    plate = plate.cut(_cyl_x(x0 - 1, x0 + 2, 14.0, *p.sensor_pt))              # 센서 타깃 자리 (얕은 홈)
    y0, y1, z0, z1 = p.contact_box
    plate = plate.cut(_box(x0 - 1, x0 + 6, y0, y1, z0, z1))                    # 접점 패드 블록 포켓
    return plate


def _bracket(p: ToolParams) -> cq.Workplane:
    s, w = p.shear, p.wall
    xb0, xb1 = p.x_bracket, p.x_bracket + p.bracket_t
    base = _box(xb0, xb1, -35, 35, -35, 35).edges("|X").fillet(6)
    base = base.cut(_cyl_x(xb0 - 1, xb1 + 1, 18.0, 0.0, 0.0))                 # 가위 케이블 출구
    for y, z in p.lock_pts:
        base = base.cut(_cyl_x(xb0 - 1, xb1 + 1, 20.0, y, z))                 # 손나사 손잡이 자리
    # U 받침: 손잡이 아래 (Z −h/2 − w) 와 양옆, 밑판에서 손잡이 끝 −20 까지
    hy, hz = s.width / 2, s.handle_h / 2
    xu1 = p.x_shear + s.handle_len - 20
    u = (_box(xb1, xu1, -hy - w, hy + w, -hz - w, -hz)
         .union(_box(xb1, xu1, hy, hy + w, -hz, 0.0))
         .union(_box(xb1, xu1, -hy - w, -hy, -hz, 0.0)))
    # 클램프 띠 2 개 (손잡이 둘레, 폭 12, 두께 3)
    for xc in (p.x_shear + 30, p.x_shear + s.handle_len - 45):
        ring = _box(xc - 6, xc + 6, -hy - 3, hy + 3, -hz - w, hz + 3).cut(_box(xc - 7, xc + 7, -hy, hy, -hz, hz))
        u = u.union(ring)
    # 트리거 창: 받침 바닥을 트리거 구간 (손잡이 끝 −47 ~ −8) 에서 뚫어 작동기 레버가 트리거를 누른다
    x_h1 = p.x_shear + s.handle_len
    u = u.cut(_box(x_h1 - 47, x_h1 - 8, -8, 8, -hz - w - 1, -hz + 1))
    return base.union(u)


def _shear(p: ToolParams) -> Dict[str, cq.Workplane]:
    s = p.shear
    x0 = p.x_shear
    hy, hz = s.width / 2, s.handle_h / 2
    x_h1 = x0 + s.handle_len
    x_head1 = x0 + s.length - s.blade_len
    z_lo, z_hi = -hz, -hz + s.height                       # 머리 상자 높이 = 전체 높이 106
    handle = _box(x0, x_h1, -hy, hy, -hz, hz).edges("|X").fillet(8)
    head = _box(x_h1, x_head1, -hy, hy, z_lo, z_hi).edges("|X").fillet(6)
    blade = _box(x_head1, x0 + s.length, -4, 4, hz - 10, z_hi - 6)
    trigger = _box(x_h1 - 45, x_h1 - 10, -6, 6, -hz - 12, -hz)
    return {"body": handle.union(head).union(trigger), "blade": blade}


def build_tool(p: ToolParams = None) -> Dict[str, Tuple[cq.Workplane, cq.Color]]:
    """툴 모듈 형상 dict (팔 좌표계 홈 자세). 이름은 모두 tool_ 접두."""
    p = p or ToolParams()
    s = p.shear
    out: Dict[str, Tuple[cq.Workplane, cq.Color]] = {}
    out["tool_qc_robot"] = (_qc_robot(p), COL["qc"])
    out["tool_qc_tool"] = (_qc_tool(p), COL["qc"])
    x1 = p.x_qc_robot + p.plate_t
    out["tool_flange_dowel"] = (_cyl_x(p.x_flange - 6, p.x_flange + 4, 6.0, *FLANGE_PIN), COL["steel"])
    pins = None
    for sy in (1, -1):
        pin = _cyl_x(x1 - 10, x1 + p.pin_len, p.pin_d, sy * p.pin_y, 0.0)
        pins = pin if pins is None else pins.union(pin)
    out["tool_locating_pins"] = (pins, COL["steel"])
    knobs = None
    for y, z in p.lock_pts:   # 손나사: 축 M6 (판 관통 + 로봇측 탭 8) + 손잡이 Ø16 × 8 (브라켓 밑판 구멍 안)
        k = (_cyl_x(x1 - 8, x1, 5.0, y, z).union(_cyl_x(x1, p.x_bracket, 6.0, y, z))   # 탭 안은 골지름 근사
             .union(_cyl_x(p.x_bracket, p.x_bracket + 8, 16.0, y, z)))
        knobs = k if knobs is None else knobs.union(k)
    out["tool_lock_screws"] = (knobs, COL["steel"])
    y0, y1, z0, z1 = p.contact_box
    out["tool_contacts_robot"] = (_box(x1 - 8, x1, y0, y1, z0, z1), COL["contact"])         # 스프링 핀 블록
    xt0 = p.x_qc_tool
    out["tool_contacts_tool"] = (_box(xt0, xt0 + 6, y0, y1, z0, z1), COL["contact"])        # 패드 블록
    out["tool_seat_sensor"] = (_cyl_x(p.x_flange - 4, x1, 8.0, *p.sensor_pt), COL["sensor"])
    out["tool_bracket"] = (_bracket(p), COL["bracket"])
    sh = _shear(p)
    out["tool_shear_body"] = (sh["body"], COL["shear"])
    out["tool_shear_blade"] = (sh["blade"], COL["blade"])
    hz = s.handle_h / 2
    xa = p.x_shear + s.handle_len - 95                       # 트리거 작동기 (받침 아래, 트리거 뒤)
    out["tool_trigger_actuator"] = (_box(xa, xa + 36, -11, 11, -hz - p.wall - 22, -hz - p.wall), COL["actuator"])
    xc = p.x_shear + s.handle_len - 25                       # 접촉 센서 TL-04 (받침 +Y 옆)
    out["tool_contact_sensor"] = (_box(xc - 10, xc + 10, s.width / 2 + p.wall, s.width / 2 + p.wall + 12, -15, 5),
                                  COL["sensor"])
    return out


# ---------------------------------------------------------------------------
# 질량·무게중심
# ---------------------------------------------------------------------------
_DENSITY = {"tool_qc_robot": RHO_AL7075, "tool_qc_tool": RHO_AL7075, "tool_flange_dowel": RHO_ST,
            "tool_locating_pins": RHO_ST, "tool_lock_screws": RHO_ST, "tool_contacts_robot": RHO_POM,
            "tool_contacts_tool": RHO_POM, "tool_bracket": RHO_AL}


def mass_items(p: ToolParams = None) -> List[Tuple[str, float, Tuple[float, float, float], str]]:
    """(이름, kg, CG (x, y, z) 팔 좌표, 근거). 가위는 외형 상자에 판매처 질량을 고르게 나눈 근사 (`잠정`)."""
    p = p or ToolParams()
    shapes = build_tool(p)
    rows = []
    for n, (wp, _) in shapes.items():
        shp = wp.val()
        c = cq.Shape.centerOfMass(shp)
        if n in _DENSITY:
            rows.append((n, shp.Volume() * _DENSITY[n], (c.x, c.y, c.z), f"CAD {shp.Volume():,.0f} mm³"))
    body, blade = shapes["tool_shear_body"][0].val(), shapes["tool_shear_blade"][0].val()
    comp = cq.Compound.makeCompound([body, blade])
    c = cq.Shape.centerOfMass(comp)
    rows.append(("tool_shear", p.shear.mass_kg, (c.x, c.y, c.z), f"{p.shear.name} 판매처 질량, 외형 균일 분포 근사"))
    for n, (kg, src) in PURCHASED_KG.items():
        if n in shapes:
            cc = cq.Shape.centerOfMass(shapes[n][0].val())
            pt = (cc.x, cc.y, cc.z)
        elif n == "tool_pigtail":
            pt = (p.x_bracket, 0.0, -20.0)
        else:
            pt = (p.x_bracket, 0.0, 0.0)
        rows.append((n, kg, pt, src))
    return rows


def mass_properties(p: ToolParams = None) -> Dict[str, float]:
    """툴 모듈 합계 kg, CG (팔 좌표), 플랜지 → CG 축 거리, J6 축 편심, 플랜지 → 날 끝."""
    p = p or ToolParams()
    rows = mass_items(p)
    m = sum(r[1] for r in rows)
    cx, cy, cz = (sum(r[1] * r[2][i] for r in rows) / m for i in range(3))
    return {"mass_kg": m, "cg_x": cx, "cg_y": cy, "cg_z": cz, "cg_offset_mm": cx - p.x_flange,
            "roll_offset_mm": math.hypot(cy, cz), "tip_offset_mm": p.x_tip - p.x_flange,
            "moment_about_flange_kgmm": m * (cx - p.x_flange)}


S3_TOOL_KG = 3.0    # design-targets-qa S3 가반 (툴 포함)
H4_REPEAT_MM = 0.5  # design-targets-qa H4 위치 반복


@dataclass(frozen=True)
class QcFit:
    """위치결정 끼워맞춤 (잠정). 핀 Ø6 g6 (경화 연삭, 로봇측 판 압입 구멍은 별도 m6), 툴측 경화 부시 H7.

    Ø6 g6 = −0.004/−0.012, H7 = 0/+0.012 → 틈 0.004~0.024. 다이아몬드 핀은 Y 방향 피치 오차를 흡수하고 롤만 잡는다.
    면 오염: 착좌면 사이 이물 높이 (판 지름에 걸친 기울기)."""
    clearance_max: float = 0.024
    face_debris: float = 0.02


def qc_repeatability(p: ToolParams = None, fit: QcFit = QcFit()) -> Dict[str, float]:
    """교체 1 회의 날 끝 위치 최악 오차 mm (선형 합). 병진 = 둥근 핀 틈, 롤 = 다이아몬드 핀 틈 / 핀 간격 × 날 끝 반경,
    기울기 = 이물 / 판 지름 × 플랜지 → 날 끝 거리. 날 끝 반경은 날 상자 최상단 (Z) 을 쓴다."""
    p = p or ToolParams()
    s = p.shear
    r_tip = -s.handle_h / 2 + s.height - 6          # 날 상자 꼭대기 Z (_shear 와 같음)
    trans = fit.clearance_max
    roll = fit.clearance_max / (2 * p.pin_y) * r_tip
    tilt = fit.face_debris / p.plate_d * (p.x_tip - p.x_flange)
    total = trans + roll + tilt
    return {"translation": trans, "roll": roll, "tilt": tilt, "tip_total": total, "limit": H4_REPEAT_MM,
            "ok": total <= H4_REPEAT_MM}


S3_JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6")
TOOL_CG_DEFAULT = 80.0     # mass_budget.TOOL_CG_OFFSET (시트 가정, 플랜지 → 툴 CG)
S3_CURVE_OFFSETS = (40.0, 60.0, 80.0, 100.0, 120.0, 140.0, 160.0, 180.0, 200.0)


def s3_payload_curve(offsets=S3_CURVE_OFFSETS, roll_offset_mm: float = None, hi: float = 5.0) -> List[Tuple[float, float]]:
    """S3 가반 곡선 (2026-11-08): 플랜지 → 툴 CG 축 거리별로 D8 (J1~J6 모두 1.0 이상) 을 지키는 최대 툴 질량 kg.

    J6 롤 편심은 기본 시트 값 (mass_budget.TOOL_ROLL_OFFSET 30, 보수). 팔 시트 (커버 포함) 와 구동부는 그대로.
    """
    from orchard_rover import mass_budget as mb
    roll = mb.TOOL_ROLL_OFFSET if roll_offset_mm is None else roll_offset_mm
    return [(d, break_even_kg(d, roll, S3_JOINTS, hi)) for d in offsets]


def s3_cg_limit_mm(tool_kg: float = S3_TOOL_KG, roll_offset_mm: float = None) -> float:
    """tool_kg 툴이 D8 (J1~J6) 을 지키는 최대 CG 거리 mm (플랜지 → CG, 이분법 0~400)."""
    from orchard_rover import mass_budget as mb
    roll = mb.TOOL_ROLL_OFFSET if roll_offset_mm is None else roll_offset_mm
    lo, hi = 0.0, 400.0
    if not all(r["ratio"] >= 1.0 for r in d8_what_if(tool_kg, lo, roll).values()):
        return float("nan")
    for _ in range(22):
        mid = (lo + hi) / 2
        ok = all(d8_what_if(tool_kg, mid, roll)[j]["ratio"] >= 1.0 for j in S3_JOINTS)
        lo, hi = (mid, hi) if ok else (lo, mid)
    return lo


def s3_check(p: ToolParams = None) -> Dict[str, float]:
    """S3 판정 (2026-11-08 `잠정`): 가반 3 kg 은 CG 거리 cg_limit_3kg_mm 이하에서만 성립한다 (D8 조건부).

    실제 툴: 질량 ≤ 3 kg 이고, 자기 CG·롤 편심에서 D8 (J1~J6) ≥ 1.0 (= 가반 곡선 아래) 이어야 통과.
    """
    mp = mass_properties(p)
    m, off, roll = mp["mass_kg"], mp["cg_offset_mm"], mp["roll_offset_mm"]
    d8 = d8_what_if(m, off, roll)
    m_max = break_even_kg(off, roll, S3_JOINTS, hi=5.0)
    d8_min = min(r["ratio"] for r in d8.values())
    return {"mass_kg": m, "limit_kg": S3_TOOL_KG, "cg_offset_mm": off, "roll_offset_mm": roll,
            "d8_min_ratio": d8_min, "d8_min_joint": min(d8, key=lambda j: d8[j]["ratio"]),
            "payload_max_at_tool_cg_kg": m_max, "cg_limit_3kg_mm": s3_cg_limit_mm(),
            "ok_mass": m <= S3_TOOL_KG, "ok_d8": d8_min >= 1.0,
            "ok": m <= S3_TOOL_KG and d8_min >= 1.0}


# ---------------------------------------------------------------------------
# 팔 조립에 붙이기 (기존 모듈은 그대로)
# ---------------------------------------------------------------------------
def attach(asm: cq.Assembly, p: ToolParams = None) -> cq.Assembly:
    """이미 만든 팔 조립 (예: arm_assembly.build_arm()) 에 툴 부품을 더해 돌려준다. arm_assembly 기본 출력은 바뀌지 않는다."""
    for n, (o, c) in build_tool(p).items():
        asm.add(o, name=n, color=c)
    return asm


def build_arm_with_tool(p: ToolParams = None, j2_adapter: bool = True) -> cq.Assembly:
    from orchard_rover.arm_assembly import build_arm
    return attach(build_arm(j2_adapter=j2_adapter), p)


def parts_for_motion_check(p: ToolParams = None, base_parts=None):
    """motion_check.load_parts() 와 같은 형식에 툴 부품 (그룹 = 단계 5) 을 더한 목록."""
    from orchard_rover.motion_check import load_parts
    parts = list(base_parts) if base_parts is not None else load_parts(with_tool=False)
    return parts + [(n, STAGE, o.val()) for n, (o, _) in build_tool(p).items()]


def tool_compound(p: ToolParams = None) -> cq.Shape:
    return cq.Compound.makeCompound([o.val() for o, _ in build_tool(p).values()])


def posed_tool(q: Dict[str, float], p: ToolParams = None, comp: cq.Shape = None) -> cq.Shape:
    """자세 q 의 툴 (구동체 좌표). arm_pose_render.place 단계 5 + J2 원점 이동 (transport_check 와 같은 방식)."""
    from orchard_rover.arm_pose_render import place
    from orchard_rover.transport_check import J2_ORIGIN
    comp = comp if comp is not None else tool_compound(p)
    return place(comp, STAGE, q).translate(cq.Vector(*J2_ORIGIN))


def transport_with_tool(q: Dict[str, float], statics: Dict[str, cq.Shape] = None, p: ToolParams = None,
                        comp: cq.Shape = None) -> Dict[str, object]:
    """transport_check.check_pose (툴 없는 팔) + 툴 ↔ 정적부·가스 스프링·팔 단계 0~3 최소 거리.

    단계 4 (손목 블록·J6) 는 툴과 J6 축으로만 상대 회전하고 홈에서 붙어 있는 짝이라 뺀다 (transport_check 의 인접 단계 규칙).
    """
    from orchard_rover.transport_check import MIN_CLEAR, check_pose, gas_spring_posed, posed_arm_shapes, static_shapes
    statics = statics if statics is not None else static_shapes()
    base = check_pose(q, statics, tool=False)
    tool = posed_tool(q, p, comp)
    rows = [("tool", n, tool.distance(t)) for n, t in list(statics.items()) + [("gas_spring", gas_spring_posed(q))]]
    arm = posed_arm_shapes(q)
    rows += [("tool", f"arm[{st}]", tool.distance(arm[st])) for st in (0, 1, 2, 3) if st in arm]
    worst_tool = min(rows, key=lambda r: r[2])
    allr = list(base["results"]) + rows
    worst = min(allr, key=lambda r: r[2])
    bb = tool.BoundingBox()
    return {"q": q, "arm_min": base["min_clear"], "arm_worst": base["worst_pair"], "tool_rows": rows,
            "tool_min": worst_tool[2], "tool_worst": worst_tool[:2], "min_clear": worst[2], "worst_pair": worst[:2],
            "tool_x_max": bb.xmax, "tool_z_max": bb.zmax, "tool_z_min": bb.zmin, "ok": worst[2] >= MIN_CLEAR}


# ---------------------------------------------------------------------------
# D8 what-if (기본값은 건드리지 않는다)
# ---------------------------------------------------------------------------
@contextlib.contextmanager
def tool_load(tool_kg: float, cg_offset_mm: float, roll_offset_mm: float, tip_offset_mm: float = None) -> Iterator[None]:
    """mass_budget 의 툴 행·상수를 잠시 바꾼다. 나오면 원래 값과 캐시로 되돌린다.

    툴 시트 3 행 (가위 0.8 + 체인저 0.7 + 가반 잔여 1.5, CG 플랜지 +80) 을 한 행 (tool_kg, CG 플랜지 + cg_offset) 으로 바꾸고
    X_TOOL·TOOL_ROLL_OFFSET·TIP_OFFSET 을 바꾼다. lru_cache (j2_demand, _lump) 는 들어갈 때와 나올 때 비운다.
    """
    from orchard_rover import mass_budget as mb
    sheet = tuple(i for i in mb._SHEET if i.joint != "tool") + (
        mb.Item("tool_module_whatif", "tool", "j6", tool_kg, mb.X_FLANGE + cg_offset_mm, mb.ESTIMATE,
                "tool_module what-if", True),)
    patches = [mock.patch.object(mb, "_SHEET", sheet),
               mock.patch.object(mb, "X_TOOL", mb.X_FLANGE + cg_offset_mm),
               mock.patch.object(mb, "TOOL_CG_OFFSET", cg_offset_mm),
               mock.patch.object(mb, "TOOL_ROLL_OFFSET", roll_offset_mm)]
    if tip_offset_mm is not None:
        patches.append(mock.patch.object(mb, "TIP_OFFSET", tip_offset_mm))

    def clear():
        mb.j2_demand.cache_clear()
        mb._lump.cache_clear()

    with contextlib.ExitStack() as st:
        clear()
        for pt in patches:
            st.enter_context(pt)
        try:
            yield
        finally:
            clear()
    clear()


def d8_what_if(tool_kg: float, cg_offset_mm: float, roll_offset_mm: float) -> Dict[str, Dict[str, float]]:
    """arm_check.joint_margins 를 툴 질량·CG 만 바꿔 다시 계산한다 (구동부·씰 값은 기본 그대로)."""
    from orchard_rover.arm_check import joint_margins
    with tool_load(tool_kg, cg_offset_mm, roll_offset_mm):
        return joint_margins()


def d8_cases(p: ToolParams = None) -> Dict[str, Dict[str, Dict[str, float]]]:
    """기본 (시트 3 kg @ +80), 실제 툴 모듈 (CAD), S3 상한 3 kg 을 실제 CG 에 둔 경우, CG 민감도."""
    from orchard_rover import mass_budget as mb
    from orchard_rover.arm_check import joint_margins
    mp = mass_properties(p)
    m, off, roll = mp["mass_kg"], mp["cg_offset_mm"], mp["roll_offset_mm"]
    return {
        "baseline_sheet": joint_margins(),
        "tool_module_cad": d8_what_if(m, off, roll),
        "tool_cad_cg_plus30": d8_what_if(m, off + 30.0, roll),
        "s3_3kg_at_tool_cg": d8_what_if(S3_TOOL_KG, off, roll),
        "baseline_check": d8_what_if(S3_TOOL_KG, mb.TOOL_CG_OFFSET, mb.TOOL_ROLL_OFFSET),
    }


def break_even_kg(cg_offset_mm: float, roll_offset_mm: float, joints=("J2", "J3", "J4", "J5"),
                  hi: float = 3.0) -> float:
    """주어진 CG 에서 joints 모두 D8 1.0 이상인 최대 툴 질량 kg (이분법, 상한 hi)."""
    lo = 0.0
    for _ in range(25):
        mid = (lo + hi) / 2
        m = d8_what_if(mid, cg_offset_mm, roll_offset_mm)
        if all(m[j]["ratio"] >= 1.0 for j in joints):
            lo = mid
        else:
            hi = mid
    return lo


# ---------------------------------------------------------------------------
# 보고서
# ---------------------------------------------------------------------------
def main(out: Path) -> str:
    from orchard_rover.transport_check import CANDIDATES, static_shapes
    out.mkdir(parents=True, exist_ok=True)
    p = ToolParams()
    shapes = build_tool(p)
    asm = cq.Assembly(name="tool_module")
    for n, (o, c) in shapes.items():
        asm.add(o, name=n, color=c)
    asm.save(str(out / "tool_module.step"))

    mp = mass_properties(p)
    lines = ["=== 툴 모듈 (H4·H5, 잠정) ===", f"가위: {p.shear.name}, 외형 {p.shear.length:.0f}×{p.shear.width:.0f}×"
             f"{p.shear.height:.0f}, 절단 {p.shear.cut_mm:.0f} mm", "", "질량 (kg, CG 팔 좌표 mm):"]
    for n, kg, (x, y, z), src in mass_items(p):
        lines.append(f"  {n:24s} {kg:6.3f}  ({x:7.1f} {y:6.1f} {z:6.1f})  {src}")
    lines += [f"  합계 {mp['mass_kg']:.3f} kg, S3 한도 {S3_TOOL_KG:.1f} kg → {'통과' if mp['mass_kg'] <= S3_TOOL_KG else '미달'}",
              f"  플랜지 → CG {mp['cg_offset_mm']:.1f} mm (시트 가정 80), J6 축 편심 {mp['roll_offset_mm']:.1f} mm (시트 30), "
              f"플랜지 → 날 끝 {mp['tip_offset_mm']:.0f} mm (시트 TIP_OFFSET 150)",
              f"  플랜지 모멘트 {mp['moment_about_flange_kgmm']:.0f} kg·mm (시트 3 kg × 80 = 240)", ""]

    statics = static_shapes()
    comp = tool_compound(p)
    lines.append("운반 자세 (툴 장착, 합격 ≥ 15 mm):")
    lines.append(f"  {'자세':14s} {'팔만':>6s} {'툴 최소':>7s}  툴 최악 쌍{'':18s} {'전체':>6s}  판정")
    for name, q in CANDIDATES.items():
        r = transport_with_tool(q, statics, p, comp)
        lines.append(f"  {name:14s} {r['arm_min']:6.1f} {r['tool_min']:7.1f}  {r['tool_worst'][1]:26s} "
                     f"{r['min_clear']:6.1f}  {'OK' if r['ok'] else 'FAIL'}")
    lines.append("")
    cases = d8_cases(p)
    lines.append("D8 what-if (ratio = 씰 뺀 용량 / 필요, 1.0 이상 통과):")
    js = ("J1", "J2", "J3", "J4", "J5", "J6")
    lines.append(f"  {'경우':22s} " + " ".join(f"{j:>6s}" for j in js))
    for k, m in cases.items():
        lines.append(f"  {k:22s} " + " ".join(f"{m[j]['ratio']:6.3f}" for j in js))
    be = break_even_kg(mp["cg_offset_mm"], mp["roll_offset_mm"])
    lines.append(f"  실제 CG ({mp['cg_offset_mm']:.0f} mm) 에서 J2~J5 1.0 을 지키는 최대 툴 질량: {be:.2f} kg")
    lines.append("")
    s3 = s3_check(p)
    lines.append("S3 가반 곡선 (D8 J1~J6 ≥ 1.0 을 지키는 최대 툴 질량, J6 롤 편심 시트 30 mm, 팔 시트 커버 포함):")
    curve = s3_payload_curve()
    lines.append("  플랜지→CG mm  " + " ".join(f"{d:6.0f}" for d, _ in curve))
    lines.append("  최대 kg       " + " ".join(f"{m:6.2f}" for _, m in curve))
    lines.append(f"  3 kg 가반이 성립하는 CG 거리 상한: {s3['cg_limit_3kg_mm']:.1f} mm (시트 가정 {TOOL_CG_DEFAULT:.0f})")
    lines.append(f"  실제 툴 {s3['mass_kg']:.3f} kg @ {s3['cg_offset_mm']:.1f} mm: 그 CG 의 한계 {s3['payload_max_at_tool_cg_kg']:.2f} kg, "
                 f"D8 최소 {s3['d8_min_ratio']:.3f} ({s3['d8_min_joint']}) → {'통과' if s3['ok'] else '미달'}")
    txt = "\n".join(lines)
    (out / "tool_check.txt").write_text(txt, encoding="utf-8")
    print(txt)
    return txt


def motion_report(out: Path, p: ToolParams = None) -> str:
    """motion_check A·B·C 를 툴을 단 부품 목록으로 다시 돌린다. 툴이 낀 충돌만 따로 센다 (팔만의 결과는 motion_check.txt)."""
    from orchard_rover import motion_check as mc
    out.mkdir(parents=True, exist_ok=True)
    parts = parts_for_motion_check(p)
    mates = mc.mating_pairs(mc.posed(parts, {}))
    lines = ["=== 툴 장착 가동 범위 간섭 (motion_check 규칙, 간섭 > 1 mm³) ===",
             f"부품 {len(parts) + 1} (툴 {len(build_tool(p))}), 홈 접촉 제외 쌍 {len(mates)}", ""]
    for title, poses, rule in (("[A] 단일 관절 스윕", mc.single_sweeps(), "0 이어야 함"),
                               ("[B] 조합 자세", mc.combo_poses(), "툴 충돌은 금지 구역 안이어야 함"),
                               ("[C] 금지 구역 경계 바깥", mc.boundary_poses(), "0 이어야 함")):
        res = mc.run(poses, parts, mates)
        tool_hits = [(t, q, [h for h in hs if h[1].startswith("tool_") or h[2].startswith("tool_")])
                     for t, q, hs in res]
        tool_hits = [(t, q, h) for t, q, h in tool_hits if h]
        outside = [(t, q, h) for t, q, h in tool_hits if not mc.keep_out(q)]
        lines.append(f"{title}: {len(res)} 자세, 툴 충돌 자세 {len(tool_hits)}, 그중 금지 구역 밖 {len(outside)} ({rule})")
        for t, q, h in tool_hits:
            v, a, b = h[0]
            ko = ",".join(mc.keep_out(q)) or "구역 밖"
            lines.append(f"   {t:12s} {mc._fmt_q(q):34s} [{ko}] {a}↔{b} {v:.0f}" + (f" 외 {len(h) - 1}" if len(h) > 1 else ""))
        lines.append("")
    txt = "\n".join(lines)
    (out / "motion_check_tool.txt").write_text(txt, encoding="utf-8")
    print(txt)
    return txt


if __name__ == "__main__":
    import sys
    _out = Path(__file__).resolve().parents[1] / "output" / "tool"
    main(_out)
    if "--motion" in sys.argv:
        motion_report(_out)
