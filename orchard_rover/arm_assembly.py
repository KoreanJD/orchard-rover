"""로봇팔 J2–상완–J3–전완 조립.

팔 좌표계: X = 팔 전개 방향, Y = 관절 축, Z = 상방. J2 축 = 원점.
조인트 모듈(shoulder_joint)은 Z 축 적층으로 생성되므로 X 축 회전으로 Y 축에 정렬한다.
  J2, J3 모두 rotate +90° → 출력 플랜지가 −Y, 모터가 +Y.
  두 조인트 모두 출력 플랜지가 상완 측판 +Y 면에 체결된다 (같은 방향).
    J2: 링·어댑터·모터 = 베이스(J1 브라켓이 어댑터 겸용), 플랜지 = 상완
    J3: 플랜지 = 상완, 링·모터 = 전완 (전완판이 J3 어댑터 겸용)

상완: HFS6-3030 ×2 (Z 방향 60 간격 사다리, X 105~415: J2 케이블 드럼·J3 링 하우징 회피) + 양단 12t Al 측판, 500 (축간)
전완: 전완판(10t, J3 어댑터 자리) + J4 하우징 연결 브라켓 + 6축 손목 체인
가스 스프링 MISUMI FGSS22120C: J1 터릿 클레비스 (J2 축 −35, −150) → 상완 측판 바깥면 스터드 (r280, +10°)
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict

import cadquery as cq

from orchard_rover.shoulder_joint import (ADAPTER_T, RING_BOLT_N, ShoulderParams, _polar, adapter_radius, build,
                                          elbow_params, gas_spring_arm_anchor, joint_stack_length, ring_bolt_pcd)
from orchard_rover.wrist_joint import J4_FLANGE_BOLT, NEMA17, WristParams, build_wrist, j4_window_x

UPPER_LEN = 500.0
FORE_LEN = 450.0
RAIL = 30.0
RAIL_GAP = 60.0          # 두 레일 면 사이 간격 (Z)
RAIL_END = 85.0          # J3 축 → 레일 끝 (J3 링 하우징 + 여유)
# J2 축 → 레일 끝. 85 → 105 (2026-11-07, 잠정): J2 케이블 드럼 (링 하우징 Ø168 에 감긴 번들 외곽 r≈100,
# Y −38…−12) 이 레일 J2 쪽 끝과 겹쳐 옮겼다. 레일 안쪽 모서리 r = hypot(105, 30) = 109. 레일 330 → 310
RAIL_END_J2 = 105.0
RAIL_BOLT_X_J2 = (120.0, 150.0, 190.0)   # J2 측판 ↔ 레일 T-슬롯 볼트 X (레일 위, 끝에서 15)
RAIL_BOLT_X_J3 = (100.0, 150.0, 190.0)   # J3 측판, J3 축에서 잰 거리
PLATE_T = 12.0
J2_PLATE_END = 285.0    # J2 측판 끝 X (가스 스프링 스터드 r280 수용, J3 측판 X 290)
GS_PLANE_GAP = 14.0      # 상완 측판 바깥면 → 가스 스프링 중심 평면 (간극 3 + 실린더 r11)
COL = {
    "rail": cq.Color(0.6, 0.6, 0.63), "plate": cq.Color(0.85, 0.3, 0.3),
    "bracket": cq.Color(0.4, 0.4, 0.45), "base": cq.Color(0.3, 0.3, 0.35),
}


def _rot_x(obj: cq.Workplane, deg: float) -> cq.Workplane:
    return obj.rotate((0, 0, 0), (1, 0, 0), deg)


# 조인트 단독 조립(shoulder_assembly.step) 시각화용 임시 부품 — 팔 조립에서는
# 상완 측판·전완판·레일이 대신하므로 제외 (넣으면 정식 부품과 겹침)
JOINT_PLACEHOLDERS = ("upper_arm_plate", "gas_spring")


def _joint_shapes(p: ShoulderParams, rot_deg: float, origin: tuple) -> Dict[str, tuple]:
    """조인트 조립체를 형상 dict 로 평탄화하여 회전·이동 (임시 부품 제외)."""
    asm, _ = build(p)
    out = {}
    for ch in asm.children:
        if ch.name in JOINT_PLACEHOLDERS:
            continue
        obj = cq.Workplane().add(ch.obj) if not isinstance(ch.obj, cq.Workplane) else ch.obj
        if ch.loc is not None:
            obj = cq.Workplane().add(ch.obj.moved(ch.loc)) if hasattr(ch.obj, "moved") else obj
        out[ch.name] = (_rot_x(obj, rot_deg).translate(origin), ch.color)
    return out


def _cut_y(plate: cq.Workplane, pts, d: float) -> cq.Workplane:
    """XZ 좌표(X, Z) 점들에 Y 방향 관통 구멍(지름 d)을 뚫는다.

    faces(">Y").workplane() 은 .center() 로 옮긴 원점을 상속하고 로컬 x 가 −X 로 잡혀
    구멍이 판 밖으로 나갔었음 → XZ 평면 커터로 월드 좌표를 직접 지정한다.
    """
    cutter = cq.Workplane("XZ").pushPoints(pts).circle(d / 2).extrude(100, both=True)
    return plate.cut(cutter)


def _flange_bolts(cx: float, p: ShoulderParams):
    """출력 플랜지 M6 위치 (X, Z): PCD flange_bolt_pcd, flange_bolt_n 등분, 0° 시작 (shoulder_joint.make_output_flange)."""
    r, n = p.flange_bolt_pcd / 2, p.flange_bolt_n
    return [(cx + r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]


RING_BOLT_CLEAR_D = 5.5    # 링 하우징 M5 볼트 관통 구멍
# 상완 측판 경량화 창: 두 레일 사이 (Z ±WINDOW_HALF_Z, 레일 안쪽 면 Z ±30 까지 10 남김).
# X 범위는 출력 플랜지 볼트(J2 r 48.3, J3 r 41.3)와 가스 스프링 스터드(X 276, r 8)를 피한다.
# 2026-11-08 경량화 (docs/mass-reduction.md R12, `잠정`): 창 Z ±20 → ±24 (레일 안쪽 면 Z ±30 까지 6), J2 창 X 끝 228 → 258
# (스터드 X 276 r 8 까지 10). 레일이 없는 구간 (J2 X 66~99, J3 X 421~444) 은 창을 Z ±50 까지 키운다 (플랜지 캡 r 63·52
# 밖, 레일 끝에서 6). 레일 바깥 띠 (Z ±60~70) 는 레일 볼트 구간에서 깎는다 (판 가장자리 = 레일 바깥 면)
WINDOW_HALF_Z = 24.0
J2_PLATE_WINDOW_X = (62.0, 258.0)
J3_PLATE_WINDOW_X = (298.0, 440.0)
TALL_WINDOW_HALF_Z = 50.0
J2_TALL_WINDOW_X = (66.0, 99.0)
J3_TALL_WINDOW_X = (421.0, 444.0)
J2_EDGE_TRIM_X = (110.0, 232.0)        # 레일 바깥 띠를 깎는 X 구간 (가스 스프링 스터드·X 240 레일 볼트 앞에서 멈춤)
J3_EDGE_TRIM_X = (298.0, 408.0)


def _window(x0: float, x1: float, half_z: float = None) -> cq.Workplane:
    """측판 Y 관통 창 (XZ 좌표, 모서리 R8)."""
    hz = WINDOW_HALF_Z if half_z is None else half_z
    return (cq.Workplane("XZ").center((x0 + x1) / 2, 0).rect(x1 - x0, 2 * hz)
            .extrude(100, both=True).edges("|Y").fillet(8))


def _edge_trim(x0: float, x1: float, z_edge: float) -> cq.Workplane:
    """측판 위·아래 가장자리 띠 (|Z| > z_edge) 를 X 구간에서 깎는 커터 (끝 R9 로 둥글게)."""
    out = None
    for s in (1, -1):
        c = (cq.Workplane("XZ").center((x0 + x1) / 2, s * (z_edge + 10.0)).rect(x1 - x0, 20.0)
             .extrude(100, both=True).edges("|Y").fillet(9))
        out = c if out is None else out.union(c)
    return out


def ring_bolt_points(p: ShoulderParams, cx: float = 0.0, cz: float = 0.0):
    """링 하우징 볼트 위치 (X, Z). 관절 로컬 (x, y)는 X축 +90° 회전으로 (X, Z)에 그대로 대응한다."""
    return [(cx + x, cz + y) for x, y in _polar(ring_bolt_pcd(p.cyc) / 2, RING_BOLT_N, 11.25)]


def upper_plate_y(p2: ShoulderParams) -> float:
    """상완 측판 바깥면(−Y) Y — J2 출력 플랜지 상면에서 판 두께만큼 바깥."""
    return -joint_stack_length(p2) - PLATE_T


def gas_spring_y(p2: ShoulderParams) -> float:
    """가스 스프링 중심 평면 Y (팔 좌표계) — 상완 측판 바깥."""
    return upper_plate_y(p2) - GS_PLANE_GAP


def make_upper_arm(p2: ShoulderParams, p3: ShoulderParams, y_plate: float) -> Dict[str, tuple]:
    """상완 링크: 레일 2본 + J2 측판 + J3 측판 + 가스 스프링 상완 앵커 스터드.

    J2·J3 출력 플랜지가 각각 측판 +Y 면에 체결 (PCD 볼트 J2 ×8 / J3 ×6, 중앙 저널 여유 홀).
    """
    shapes: Dict[str, tuple] = {}
    z_rail = RAIL_GAP / 2 + RAIL / 2
    rail_len = UPPER_LEN - RAIL_END_J2 - RAIL_END   # 양단 링 하우징·J2 케이블 드럼 회피
    x_mid = (RAIL_END_J2 + UPPER_LEN - RAIL_END) / 2
    for i, z in enumerate((z_rail, -z_rail)):
        rail = (cq.Workplane("XY").box(rail_len, RAIL, RAIL)
                .translate((x_mid, y_plate + PLATE_T + RAIL / 2, z)))
        shapes[f"upper_rail_{i}"] = (rail, COL["rail"])
    # J2 측판: 플랜지 체결 (PCD 90) + 레일 T-슬롯 체결 홀, 가스 스프링 스터드 자리까지 X 285 로 연장
    # (J3 측판 시작 X 290 과 5 간격)
    plate_h = RAIL_GAP + 2 * RAIL + 20
    x0, x1 = -30.0, J2_PLATE_END
    p_j2 = (cq.Workplane("XZ").center((x0 + x1) / 2, 0).rect(x1 - x0, plate_h).extrude(-PLATE_T)
            .edges("|Y").fillet(10))
    p_j2 = p_j2.union(cq.Workplane("XZ").circle(plate_h / 2).extrude(-PLATE_T))
    p_j2 = _cut_y(p_j2, [(0, 0)], p2.output_bearing[0] - 10)
    p_j2 = _cut_y(p_j2, _flange_bolts(0.0, p2), 6.6)
    rail_bolts = [(x, z) for x in RAIL_BOLT_X_J2 for z in (z_rail, -z_rail)]
    p_j2 = _cut_y(p_j2, rail_bolts + [(240.0, z_rail), (240.0, -z_rail)], 6.6)
    p_j2 = p_j2.cut(_window(*J2_PLATE_WINDOW_X)).cut(_window(*J2_TALL_WINDOW_X, TALL_WINDOW_HALF_Z))
    p_j2 = p_j2.cut(_edge_trim(*J2_EDGE_TRIM_X, RAIL_GAP / 2 + RAIL))
    # XZ 압출(-PLATE_T)은 +Y 방향 → Y ∈ [y_plate, y_plate + PLATE_T]
    shapes["upper_plate_J2"] = (p_j2.translate((0, y_plate, 0)), COL["plate"])
    # J3 측판: J3 출력 플랜지 체결 (J2 측판과 같은 방식) + 레일 체결
    p_j3 = (cq.Workplane("XZ").center(UPPER_LEN - 90, 0).rect(240, plate_h).extrude(-PLATE_T)
            .edges("|Y").fillet(10))
    p_j3 = p_j3.union(cq.Workplane("XZ").center(UPPER_LEN, 0).circle(plate_h / 2).extrude(-PLATE_T))
    p_j3 = _cut_y(p_j3, [(UPPER_LEN, 0)], p3.output_bearing[0] - 10)
    p_j3 = _cut_y(p_j3, _flange_bolts(UPPER_LEN, p3), 6.6)
    p_j3 = _cut_y(p_j3, [(UPPER_LEN - x, z) for x in RAIL_BOLT_X_J3 for z in (z_rail, -z_rail)], 6.6)
    p_j3 = p_j3.cut(_window(*J3_PLATE_WINDOW_X)).cut(_window(*J3_TALL_WINDOW_X, TALL_WINDOW_HALF_Z))
    p_j3 = p_j3.cut(_edge_trim(*J3_EDGE_TRIM_X, RAIL_GAP / 2 + RAIL))
    shapes["upper_plate_J3"] = (p_j3.translate((0, y_plate, 0)), COL["plate"])
    # 가스 스프링 상완 앵커: 측판 바깥면 M8 스터드 (측판 탭, 스페이서 + 핀) — 팔 수평일 때 위치
    ax, az = gas_spring_arm_anchor(p2, 0.0)
    y_eye = y_plate - GS_PLANE_GAP
    spacer = (cq.Workplane("XZ").center(ax, az).circle(8).extrude(y_plate - (y_eye + 6))
              .translate((0, y_plate, 0)))                      # XZ 압출(+) = −Y 방향
    pin = (cq.Workplane("XZ").center(ax, az).circle(4).extrude(14)
           .translate((0, y_eye + 6, 0)))
    shapes["gs_anchor_arm"] = (spacer.union(pin), COL["bracket"])
    return shapes


def make_forearm(p3: ShoulderParams, y_face: float) -> Dict[str, tuple]:
    """전완: 전완판(J3 어댑터 겸용) → 연결 브라켓 → 6축 손목 체인 (J4 롤 / J5 피치 / J6 롤 / ISO).

    전완판은 J3 모터 전면(Y=y_face)과 링 하우징 사이 어댑터 자리 [y_face − ADAPTER_T, y_face].
    J4 하우징 플랜지는 YZ 평면 연결 브라켓에 체결되고, J4 모터·브레이크·드라이버는 브라켓·전완판 창으로 뒤로 빠진다.
    """
    shapes = {}
    w = WristParams(x_j3=UPPER_LEN, x_flange=UPPER_LEN + FORE_LEN + 100)
    x_h = UPPER_LEN + w.j4_offset          # J4 하우징 후단
    x_br = x_h - PLATE_T                   # 브라켓 후단 = 전완판 끝
    win = NEMA17 / 2 + 2                   # J4 모터 통과 창 반폭
    x_win = j4_window_x(w)                 # J4 후면 적층 (모터·브레이크·드라이버) 끝 − 여유
    r_ad = adapter_radius(p3)
    plate = (cq.Workplane("XZ").center(UPPER_LEN, 0).circle(r_ad).extrude(-ADAPTER_T)
             .union(cq.Workplane("XZ").center((UPPER_LEN + x_br) / 2, 0).rect(x_br - UPPER_LEN, 90)
                    .extrude(-ADAPTER_T)))
    plate = plate.intersect(cq.Workplane("XY").box(x_br - (UPPER_LEN - r_ad) + 2, 50, 2 * r_ad + 2)
                            .translate(((x_br + UPPER_LEN - r_ad - 2) / 2, ADAPTER_T / 2, 0)))
    plate = _cut_y(plate, [(UPPER_LEN, 0)], 40.0)                    # NEMA23 보스 Ø38.1
    plate = _cut_y(plate, [(UPPER_LEN + sx * 23.57, sz * 23.57) for sx in (1, -1) for sz in (1, -1)], 5.2)
    plate = _cut_y(plate, ring_bolt_points(p3, UPPER_LEN, 0.0), RING_BOLT_CLEAR_D)
    plate = plate.cut(cq.Workplane("XY").box(x_br - x_win + 2, 50, 2 * win)
                      .translate(((x_win + x_br + 2) / 2, ADAPTER_T / 2, 0)))
    shapes["fore_plate_J3"] = (plate.translate((0, y_face - ADAPTER_T, 0)), COL["plate"])
    # 연결 브라켓 (YZ 판): 전완판 바깥면 → J4 하우징 플랜지 (+Y 45 까지), J4 모터 창
    y0, y1 = y_face - ADAPTER_T, 45.0
    bracket = (cq.Workplane("XY").box(PLATE_T, y1 - y0, 90)
               .translate((x_br + PLATE_T / 2, (y0 + y1) / 2, 0))
               .cut(cq.Workplane("XY").box(PLATE_T + 2, 2 * win, 2 * win).translate((x_br + PLATE_T / 2, 0, 0))))
    # J4 하우징 플랜지 M6 ×4 탭 (하지 Ø5 관통, wrist_joint.J4_FLANGE_BOLT, 2026-11-13 W3-c). 볼트 머리가 하우징 몸통 (r 38)
    # 을 피하려면 플랜지 모서리 (±36, ±36) 뿐이라, 전완판 (Y −15) 밖 −Y 모서리 두 곳에 귀 (Y −45 ~ y0, |Z| 27~45) 를 붙인다
    fb = J4_FLANGE_BOLT[0]
    if y0 > -fb - 9.0:
        for sz in (1, -1):
            bracket = bracket.union(cq.Workplane("XY").box(PLATE_T, y0 + 45.0, 18.0)
                                    .translate((x_br + PLATE_T / 2, (y0 - 45.0) / 2, sz * 36.0)))
    for sy in (1, -1):
        for sz in (1, -1):
            bracket = bracket.cut(cq.Workplane().add(cq.Solid.makeCylinder(2.5, PLATE_T + 2, cq.Vector(x_br - 1, sy * fb, sz * fb),
                                                                            cq.Vector(1, 0, 0))))
    shapes["fore_offset_bracket"] = (bracket, COL["plate"])
    for n, (o, c) in build_wrist(w).items():
        shapes[n] = (o, c)
    return shapes


def build_arm(j2_adapter: bool = True) -> cq.Assembly:
    """팔 조립. j2_adapter=False 면 J2 어댑터를 빼고 (J1 브라켓이 대신) 조립한다."""
    p2, p3 = ShoulderParams(), elbow_params()
    asm = cq.Assembly(name="arm_J2_J3")

    # J2: 출력이 −Y. 모터 전면 Z=0 → 회전 후 Y=0 평면. 출력 플랜지 상면 Y = −stack
    for n, (o, c) in _joint_shapes(p2, +90.0, (0, 0, 0)).items():
        if n == "adapter" and not j2_adapter:
            continue
        asm.add(o, name=f"J2_{n}", color=c)
    # 상완 측판은 J2 플랜지 상면에 밀착 (−Y 쪽으로 두께)
    y_plate = upper_plate_y(p2)
    for n, (o, c) in make_upper_arm(p2, p3, y_plate).items():
        asm.add(o, name=n, color=c)
    # J3: J2 와 같은 방향 — 출력 플랜지 상면이 상완 J3 측판 +Y 면에 밀착
    y_j3_face = y_plate + PLATE_T + joint_stack_length(p3)     # J3 모터 전면
    for n, (o, c) in _joint_shapes(p3, +90.0, (UPPER_LEN, y_j3_face, 0)).items():
        if n == "adapter":                                      # 전완판이 대신
            continue
        asm.add(o, name=f"J3_{n}", color=c)
    for n, (o, c) in make_forearm(p3, y_j3_face).items():
        asm.add(o, name=n, color=c)
    return asm


def export(out: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    asm = build_arm()
    asm.save(str(out / "arm_J2_J3_assembly.step"))
    comp = cq.Workplane().add(asm.toCompound())
    cq.exporters.export(comp, str(out / "arm_iso.svg"),
                        opt={"width": 1400, "height": 900, "projectionDir": (1, -1.2, 0.8),
                             "showHidden": False, "strokeWidth": 0.5})
    cq.exporters.export(comp, str(out / "arm_side.svg"),
                        opt={"width": 1400, "height": 700, "projectionDir": (0, -1, 0),
                             "showHidden": False, "strokeWidth": 0.5})
    try:
        import cairosvg
        from PIL import Image, ImageOps
        for n in ("iso", "side"):
            svg, png = out / f"arm_{n}.svg", out / f"arm_{n}.png"
            cairosvg.svg2png(url=str(svg), write_to=str(png), output_width=1400, background_color="white")
            img = ImageOps.flip(Image.open(png))
            if n == "side":
                img = img.transpose(Image.Transpose.TRANSPOSE)
            img.save(png)
    except ImportError:
        pass


if __name__ == "__main__":
    export(Path(__file__).resolve().parents[1] / "output" / "arm")
