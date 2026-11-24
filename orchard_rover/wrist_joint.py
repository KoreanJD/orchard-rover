"""6축 손목 모듈 — J4 전완 롤(X) / J5 손목 피치(Y) / J6 툴 롤(X) + ISO 9409-1-50-4-M6 플랜지.

팔 좌표계 (X 전개 방향, Y 관절 피치 축, Z 상방). J3 축 X=500 기준으로 체인:
  J3 출력 측판 → J4 하우징(고정) | J4 출력 → 전완 튜브(회전) → J5 요크 → J5 출력 → 손목 블록
  → J6 모터 → ISO 플랜지 (X = 1050)
J4·J5 는 NEMA17 브레이크 일체형 17HS24-2104D-B025 (42×42×60, 2026-11-06 결정 1 `잠정`), J6 은 42×42×40.
플랜지형 유성감속기(Ø42) 구매품, 하우징/요크/블록은 Al 가공.

모터 후면 적층 (2026-11-06, WBS D11 구매품 외형): 모터 | 무여자 브레이크 | 폐루프 드라이버·엔코더 + 커넥터.
J4·J5 브레이크는 모터 일체형 0.25 N·m (goods-753), J6 은 NEMA17 0.24 N·m (oyostepper goods-392). 외형 치수는 판매처 페이지에서 확인하지 못해
NEMA17 사각 × BRAKE_LEN 으로 둔 잠정 외형이다. 드라이버·커넥터도 품번 미선정 (F4) 잠정 외형.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Tuple

import cadquery as cq

NEMA17 = 42.3
# J4·J5 모터 (2026-11-06 결정 1, `잠정`): 브레이크 달린 0.8 N·m NEMA17 은 시판품이 없다. 그래서
# 17HS24-2104D-B025 (0.65 N·m, 브레이크 0.25 N·m, 몸통 60, oyostepper goods-753) 로 바꾸고 감속비를 1:45 로 올렸다.
# 브레이크 길이는 판매처 미기재라 후면 적층의 NEMA17_BRAKE_LEN 30 외형을 그대로 둔다 (보수).
NEMA17_J45_LEN = 60.0
# 구매품 외형 (잠정, 치수 미확인 — 품번 확정 후 도면 값으로 교체)
NEMA17_BRAKE_LEN = 30.0          # NEMA17 무여자 브레이크 0.24 N·m (goods-392), 모터 후면 이중축 체결
NEMA17_DRIVER_LEN = 20.0         # 모터 후면 폐루프 드라이버·엔코더 캡
CONN_BOX = (16.0, 20.0, 12.0)    # 드라이버 측면 커넥터 + 케이블 굽힘 시작부 (축 방향, 폭, 돌출)
COL = {
    "motor": cq.Color(0.2, 0.2, 0.25), "gear": cq.Color(0.35, 0.35, 0.4),
    "housing": cq.Color(0.6, 0.6, 0.63), "tube": cq.Color(0.7, 0.7, 0.72),
    "rotor": cq.Color(0.85, 0.3, 0.3), "flange": cq.Color(0.2, 0.5, 0.85),
    "brake": cq.Color(0.15, 0.15, 0.15), "driver": cq.Color(0.1, 0.35, 0.2),
}


@dataclass
class WristParams:
    x_j3: float = 500.0
    x_flange: float = 1050.0
    # J3 축 → J4 하우징 후단. J4 후면 적층 (모터 후방 돌출 + 브레이크 30 + 드라이버 20) 이 J3 링 (r75.5) 밖에서
    # 끝나도록 120 → 170 (2026-11-06, 브레이크 CAD 반영) → 182 (모터 48 → 60, 결정 1). 적층 끝 X 582 는 그대로다.
    # 플랜지 X 는 그대로라 전완 튜브가 짧아진다
    j4_offset: float = 182.0
    # 전완 루트, 고정부 (NEMA17 + 유성 1:45 수납). 2026-11-19: 80 → 86, 6810 앞에 스페이서 + 멈춤링 홈 (J4_RING 주석).
    # 6810 자리는 후단에서 J4_BRG_U 그대로라 허브·튜브는 바뀌지 않고 스커트만 6 앞으로 간다
    j4_housing_len: float = 86.0
    j4_housing_d: float = 76.0       # 롤 베어링 6810 OD 65 시트 + 벽 5.5
    tube_d: float = 50.0
    tube_t: float = 2.0
    # 요크 뒷판 (J5 축에서 yoke_len − 24) 이 J5 회전부 반경 밖. J6 후면 적층 (브레이크·드라이버·커넥터) 끝 r≈67
    # 이라 85 (r 61) → 96 (r 72, 여유 5) (2026-11-06)
    j5_yoke_len: float = 96.0
    wrist_block: Tuple[float, float, float] = (50.0, 60.0, 60.0)   # X, Y, Z
    j6_len: float = 60.0             # NEMA17 + 1:20 유성 (블록 안쪽 일부 수납)
    flange_d: float = 63.0
    flange_t: float = 8.0
    gear_len: float = 50.0


def iso9409_flange(d: float = 63.0, t: float = 8.0) -> cq.Workplane:
    """ISO 9409-1-50-4-M6: PCD 50 × M6 ×4, Ø6 H7 위치핀 1, 중앙 Ø31.5 H7 보스 홈."""
    fl = cq.Workplane("YZ").circle(d / 2).extrude(t)
    pts = [(25 * math.cos(math.radians(a)), 25 * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]
    fl = fl.faces(">X").workplane().pushPoints(pts).circle(2.5).cutThruAll()        # M6 탭 (하경)
    fl = fl.faces(">X").workplane().center(0, 25).circle(3.0).cutBlind(-6)          # 위치핀 Ø6
    fl = fl.faces(">X").workplane(origin=(0, 0, 0)).circle(31.5 / 2).cutBlind(-3)   # 센터링 리세스 (축 중심)
    return fl


def _nema17_x(length: float) -> cq.Workplane:
    """NEMA17 더미, X 축 방향, 전면 X=0."""
    return cq.Workplane("YZ").rect(NEMA17, NEMA17).extrude(-length).edges("|X").chamfer(4)


def _planetary_x(length: float, d: float = 42.0, shaft: float = 15.0, flat: float = +1.0) -> cq.Workplane:
    """플랜지형 유성감속기 더미, 입력 X=0 → 출력 X=length, 출력축 Ø8 × shaft, D-컷 평면 ±Z (flat 부호, 잠정)."""
    g = cq.Workplane("YZ").circle(d / 2).extrude(length)
    return g.union(d_shaft("X", length, shaft, flat))


# 손목 감속기 출력축 체결 (2026-11-13 W3-c, `잠정`: 감속기 품번 미선정). J1~J3 모터축과 같은 Ø8 D-컷 (평면이 축에서 3.5,
# 맞변 7.5) 을 상대 보어에도 그대로 깎아 토크를 형상으로 받고, 혐기성 고정제 (Loctite 648) 를 바른다. 세트 스크루는 손이
# 닿는 J6 플랜지에만 둔다 (J4 허브는 6810 안, J5 스터브는 치크 구멍 안이라 조립 후 접근 불가 → 축방향은 베어링이 잡는다).
WRIST_SHAFT_D = 8.0
WRIST_FLAT = 3.5                 # D-컷 평면 ↔ 축 중심
J4_HUB_NECK = (16.0, 5.0)        # J4 허브 뒤쪽 목 (지름, 6810 자리 뒤 길이): 감속기 축 물림 4 → 9 (감속기 볼트 머리 안쪽)
J4_HUB_BORE = 15.0               # J4 허브 D-보어 깊이 (목 뒤끝에서)
J4_GEAR_WALL = (4.0, 28.0)       # J4 하우징 감속기 받침 벽 (두께, 가운데 구멍 지름): 감속기 출력면이 닿는다
GEAR_SCREW = (36.0, 4.5, 8.0, 4.4)   # 감속기 출력면 M4 ×4 (PCD, 관통, 자리파기 지름·깊이), 위상 45° — 품번 미선정 `잠정`
J4_FLANGE_BOLT = (36.0, 6.6)     # J4 하우징 플랜지 M6 ×4 (Y·Z 좌표 ±, 관통) → 연결 브라켓 AM-09 탭
J5_STUB_BORE = 12.0              # J5 +Y 축 D-보어 깊이 (감속기 출력면에서)
J6_FLANGE_ENGAGE = 5.0           # J6 출력축이 ISO 플랜지에 들어가는 깊이 (인로 바닥까지)
J6_SET_SCREW_X = 3.0             # J6 플랜지 M4 세트 스크루 (−Z, D-컷 평면에), 플랜지 뒷면에서
J6_PILOT_D = 22.0                # 손목 블록 앞벽 NEMA17 보스 인로 (H7) + 31 □ M3 관통 Ø3.4


def d_shaft(axis: str, a0: float, length: float, flat: float = +1.0, d: float = WRIST_SHAFT_D) -> cq.Workplane:
    """Ø d D-컷 원기둥 (축 원점 지남), 축 axis ("X"·"Y") 좌표 a0 → a0 + length (음수면 반대).
    평면은 ±Z 쪽 (flat 부호), 축에서 WRIST_FLAT."""
    lo, hi = min(a0, a0 + length), max(a0, a0 + length)
    if axis == "X":
        c = cq.Workplane("YZ").circle(d / 2).extrude(hi - lo).translate((lo, 0, 0))
        cut = cq.Workplane("XY").box(hi - lo + 2, d + 2, d).translate(((lo + hi) / 2, 0, flat * (WRIST_FLAT + d / 2)))
    else:
        c = cq.Workplane("XZ").circle(d / 2).extrude(-(hi - lo)).translate((0, lo, 0))
        cut = cq.Workplane("XY").box(d + 2, hi - lo + 2, d).translate((0, (lo + hi) / 2, flat * (WRIST_FLAT + d / 2)))
    return c.cut(cut)


def rear_stack(axis: str, sign: float, start: float, side: str, frame: float = NEMA17,
               brake_len: float = NEMA17_BRAKE_LEN, driver_len: float = NEMA17_DRIVER_LEN,
               conn: Tuple[float, float, float] = CONN_BOX) -> Tuple[cq.Workplane, cq.Workplane]:
    """모터 후면 적층 (브레이크, 드라이버 + 커넥터) 외형. 축 axis ("X"·"Y"), 후면 좌표 start 에서 sign 방향으로 쌓는다.

    두 축 외 좌표는 0 (모터 중심). 커넥터는 드라이버 측면 side ("+Y", "+Z", "-X" …) 에 붙는다.
    반환: (브레이크, 드라이버+커넥터), 모서리 모따기 4 (모터와 같음).
    """
    def block(a0: float, a1: float, sx: float, sy: float, sz: float, c=(0.0, 0.0, 0.0)) -> cq.Workplane:
        lo, hi = min(a0, a1), max(a0, a1)
        dims = {"X": (hi - lo, sy, sz), "Y": (sx, hi - lo, sz)}[axis]
        ctr = {"X": ((lo + hi) / 2, 0.0, 0.0), "Y": (0.0, (lo + hi) / 2, 0.0)}[axis]
        return cq.Workplane("XY").box(*dims).translate(tuple(a + b for a, b in zip(ctr, c)))

    a_b = start + sign * brake_len
    a_d = a_b + sign * driver_len
    brake = block(start, a_b, frame, frame, frame).edges(f"|{axis}").chamfer(4)
    drv = block(a_b, a_d, frame, frame, frame).edges(f"|{axis}").chamfer(4)
    ca, cw, ch = conn
    mid = (a_b + a_d) / 2
    sgn, ax_c = (1.0 if side[0] == "+" else -1.0), side[1]
    off = sgn * (frame / 2 + ch / 2)
    if ax_c == "Z":
        sizes, c = (cw, cw, ch), (0.0, 0.0, off)
    elif ax_c == "Y":          # 축 X 일 때만
        sizes, c = (cw, ch, cw), (0.0, off, 0.0)
    else:                      # "X", 축 Y 일 때만
        sizes, c = (ch, cw, cw), (off, 0.0, 0.0)
    ca_lo, ca_hi = mid - ca / 2, mid + ca / 2
    con = block(ca_lo, ca_hi, *sizes, c=c)
    return brake, drv.union(con)


def j4_window_x(w: WristParams) -> float:
    """전완판·연결 브라켓의 J4 후면 적층 통과 창 시작 X (적층 끝 − 여유 2)."""
    return w.x_j3 + w.j4_offset + 10 - NEMA17_J45_LEN - NEMA17_BRAKE_LEN - NEMA17_DRIVER_LEN - 2


# J4 앞끝 래버린스 스커트 (2026-11-07 채택: TC 립 씰 대신 6810-2RZ + 스커트, sealing-design 4.3·5.3·13절 13번, 잠정).
# 회전 튜브에 붙은 원판 (하우징 앞면에서 축방향 J4_SKIRT_AXIAL_GAP) + 하우징 외경을 덮는 립 (반경 간극 J4_SKIRT_GAP).
J4_SKIRT_GAP = 0.75          # 립 안지름 ↔ 하우징 외경 반경 간극 (J2·J3 캡 스커트와 같음)
J4_SKIRT_AXIAL_GAP = 1.0     # 원판 ↔ 하우징 앞면
J4_SKIRT_T = 2.0             # 원판·립 두께
J4_SKIRT_OVERLAP = 5.0       # 립이 하우징 외경을 덮는 길이
# J4 6810 외륜 축방향 멈춤 (2026-11-19, `잠정`). 어깨 (Ø46 단, u = J4_BRG_U) 는 뒤쪽만 막는다. 앞쪽 (전완을 당기는 하중,
# 분해 때 허브를 내륜에서 뺄 때) 은 홀용 C형 멈춤링 JIS B 2804 호칭 65 (이와타 JO-65, MISUMI 221000767588, 2026-11-19 확인)
# 가 받는다. 6810 은 단면이 얇아 (외륜 반경 두께 약 2) 링 귀 안쪽 (설치 상태 약 Ø53.6 = 삽입직경 50.6 + 홈 깊이 3, 추정)
# 이 내륜 앞면과 겹친다. 그래서 외륜만 닿는 스페이서 (SUS304 Ø65 × Ø59 × 1) 를 사이에 둔다. 누름판 (볼트 체결) 은
# 하우징 벽 5.5 에 M3 탭이 시트 옆으로 들어가 버렸다.
J4_BRG_U = 71.0                          # 6810 뒷면 (어깨) ↔ 하우징 후단
J4_SPACER = (65.0, 59.0, 1.0)            # 바깥지름 (h9), 안지름, 두께 — 외륜 면만 누른다
J4_RING_GROOVE = (68.0, 2.7)             # JO-65 홈 지름 (+0.3/0), 홈 폭 (+0.14/0)
J4_RING = (2.5, 57.0)                    # 링 두께 (±0.06), CAD 단순화 안지름 (홈 68 − 2 × 폭 b 5.5, 귀는 생략)
J4_RING_LAND = 4.3                       # 홈 앞 남는 살 (JIS n 최소 2.5)
J5_POCKET_WALL = 1.0         # J5 −Y 요크 6001 포켓 바깥 막힘 두께
# 요크 치크 창 (J5 축 기준 X 시작, 끝, Z 반높이), 2026-11-08 `잠정`. 2026-11-13: 뒷판을 넣으며 시작 −60 → −72 (뒷판 앞면 +8)
J5_CHEEK_WINDOW = (-72.0, -24.0, 18.0)
# J5 요크 뒷판 (2026-11-13 W3-c, `잠정`): 치크 둘과 전완 관을 한 몸으로 잇는다. 이전 CAD 는 허브 원판 Ø50 과 치크가 떨어진
# 세 조각이었다. 뒷판 YZ 88 × 50 (치크 바깥 면까지, Z ±25), 두께 6, 가운데 Ø36 관통 (경량·배선). 뒤로 인로 Ø46 g6 × 10 이
# 전완 관 (안지름 46) 에 들어가고 반경 M4 ×4 (관 Ø4.5 관통 → 인로 탭) + Loctite 638 로 체결한다. 뒷판 앞면이 J5 축에서
# j5_yoke_len − 16 (= 80) 이라 J5 회전부 (J6 후면 적층 끝 r ≈ 67) 와 반경으로 13 떨어진다 (±110° 전 구간, 실제로 360°).
YOKE_PLATE_T = 6.0
YOKE_PLATE_HZ = 25.0
YOKE_SPIGOT = (46.0, 36.0, 10.0)      # 인로 바깥지름 (공칭, CAD −0.02), 안지름 (= 뒷판 구멍), 길이
# 반경 M4 위치: 관 앞끝에서 뒤로 6 = J4 회전 케이블 클램프 자리 (cable_routing J4_roll, 튜브 끝 −6). +Z 볼트가 P-클립을 겸한다
YOKE_SCREW_X = 6.0
YOKE_SCREW_ANGLES = (0.0, 90.0, 180.0, 270.0)
YOKE_SCREW_TAP = 3.3
YOKE_SCREW_CLEAR = 4.5
SCREW_ANGLES = (45.0, 135.0, 225.0, 315.0)


def radial_holes(x: float, r0: float, r1: float, d: float, angles=SCREW_ANGLES) -> cq.Workplane:
    """X 축 둘레 반경 구멍 (YZ 평면에서 +Y 기준 각 angles°, 반경 r0 → r1), 위치 X."""
    out = None
    for a in angles:
        ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
        h = cq.Solid.makeCylinder(d / 2, r1 - r0, cq.Vector(x, r0 * ca, r0 * sa), cq.Vector(0, ca, sa))
        out = cq.Workplane().add(h) if out is None else out.union(cq.Workplane().add(h))
    return out


def _pcd_y(xc: float, y0: float, length: float, d: float, pcd: float = GEAR_SCREW[0], n: int = 4,
           phase: float = 45.0) -> cq.Workplane:
    """Y 방향 구멍 n 개 (XZ 평면 PCD, 중심 (xc, 0)), Y y0 → y0 + length (음수면 −Y)."""
    out = None
    for k in range(n):
        a = math.radians(phase + 360.0 * k / n)
        lo = min(y0, y0 + length)
        h = cq.Solid.makeCylinder(d / 2, abs(length), cq.Vector(xc + pcd / 2 * math.cos(a), lo, pcd / 2 * math.sin(a)),
                                  cq.Vector(0, 1, 0))
        out = cq.Workplane().add(h) if out is None else out.union(cq.Workplane().add(h))
    return out


def _pcd_x(x0: float, length: float, d: float, pts) -> cq.Workplane:
    """X 방향 구멍 (YZ 좌표 pts), X x0 → x0 + length."""
    out = None
    for y, z in pts:
        h = cq.Solid.makeCylinder(d / 2, length, cq.Vector(x0, y, z), cq.Vector(1, 0, 0))
        out = cq.Workplane().add(h) if out is None else out.union(cq.Workplane().add(h))
    return out


def gear_screw_pts(pcd: float = GEAR_SCREW[0]):
    return [(pcd / 2 * math.cos(math.radians(a)), pcd / 2 * math.sin(math.radians(a))) for a in SCREW_ANGLES]


def j4_skirt(w: WristParams, x_housing: float) -> cq.Workplane:
    """J4 회전부 (전완 튜브) 앞끝 래버린스 스커트. x_housing = J4 하우징 후단 X. 튜브와 한 몸 (일체 가공 또는 압입)."""
    r_lip_in = w.j4_housing_d / 2 + J4_SKIRT_GAP
    r_out = r_lip_in + J4_SKIRT_T
    x_face = x_housing + w.j4_housing_len            # 하우징 앞면
    x0 = x_face + J4_SKIRT_AXIAL_GAP
    disc = (cq.Workplane("YZ").circle(r_out).circle(w.tube_d / 2 - 0.01).extrude(J4_SKIRT_T).translate((x0, 0, 0)))
    lip = (cq.Workplane("YZ").circle(r_out).circle(r_lip_in)
           .extrude(J4_SKIRT_OVERLAP + J4_SKIRT_AXIAL_GAP).translate((x_face - J4_SKIRT_OVERLAP, 0, 0)))
    return disc.union(lip)


def build_wrist(w: WristParams) -> Dict[str, Tuple[cq.Workplane, cq.Color]]:
    """손목 체인 형상 dict (팔 좌표계)."""
    s: Dict[str, Tuple[cq.Workplane, cq.Color]] = {}
    x = w.x_j3 + w.j4_offset   # J4 하우징 후단 (전완 연결 브라켓 앞면)

    # ---- J4: 전완 롤 (고정 하우징 + 회전 튜브) ----
    # 하우징 보어 (후단 u=0 기준): 모터 여유 Ø58 | 감속기 파일럿 Ø42 | 축 여유 Ø46 | 롤 베어링 시트 Ø65
    L = w.j4_housing_len
    u_gear0, u_gear1, u_brg = 12.0, 10.0 + w.gear_len, J4_BRG_U
    u_groove = u_brg + 7.0 + J4_SPACER[2]          # 멈춤링 홈 뒤끝 (스페이서 앞면)
    hous = cq.Workplane("YZ").circle(w.j4_housing_d / 2).extrude(L)
    # J3 측판 연결 플랜지 (하우징 후단, 연결 브라켓 볼트 M6 ×4)
    hous = hous.union(cq.Workplane("YZ").rect(90, 90).extrude(8).edges("|X").fillet(8))
    # 2026-11-13 (W3-c): 감속기 출력면 받침 벽 (u_gear1 ~ +J4_GEAR_WALL[0], 구멍 Ø28) + M4 ×4 → 감속기가 축방향으로 고정된다
    wt, wd = J4_GEAR_WALL
    for d, u0, u1 in ((58.0, -1, u_gear0), (42.0, u_gear0, u_gear1), (wd, u_gear1 - 1, u_gear1 + wt),
                      (46.0, u_gear1 + wt, u_brg), (65.0, u_brg, L + 1)):
        hous = hous.cut(cq.Workplane("YZ").circle(d / 2).extrude(u1 - u0).translate((u0, 0, 0)))
    gd_, gw_ = J4_RING_GROOVE
    hous = hous.cut(cq.Workplane("YZ").circle(gd_ / 2).extrude(gw_).translate((u_groove, 0, 0)))
    hous = hous.cut(_pcd_x(u_gear1 - 1, wt + 2, GEAR_SCREW[1], gear_screw_pts()))
    # 플랜지 M6 ×4 관통 (연결 브라켓 AM-09 에 탭)
    fb = J4_FLANGE_BOLT[0]
    hous = hous.cut(_pcd_x(-1, 10, J4_FLANGE_BOLT[1], [(sy * fb, sz * fb) for sy in (1, -1) for sz in (1, -1)]))
    s["j4_housing"] = (hous.translate((x, 0, 0)), COL["housing"])
    s["j4_motor"] = (_nema17_x(NEMA17_J45_LEN).translate((x + 10, 0, 0)), COL["motor"])          # 감속기 후면 체결
    # 모터 후면 브레이크·드라이버: 커넥터는 +Y (전완판 −Y 쪽 창과 J3 링을 피함)
    b4, d4 = rear_stack("X", -1, x + 10 - NEMA17_J45_LEN, "+Y")
    s["j4_motor_brake"] = (b4, COL["brake"])
    s["j4_motor_driver"] = (d4, COL["driver"])
    s["j4_gear"] = (_planetary_x(w.gear_len).translate((x + 10, 0, 0)), COL["gear"])
    x_brg = x + u_brg
    x_tube0 = x_brg + 9.0       # 허브·관 경계 (6810 앞면 + 2, 2026-11-19 하우징 연장 전 앞면 자리 그대로)
    # 롤 출력 허브 (베어링 내륜 관통, 감속기 출력축 Ø8 보어) + 전완 튜브 (회전부)
    x_tube1 = w.x_flange - w.flange_t - w.j6_len - w.wrist_block[0] - w.j5_yoke_len
    tube = (cq.Workplane("YZ").circle(w.tube_d / 2).circle(w.tube_d / 2 - w.tube_t)
            .extrude(x_tube1 - x_tube0).translate((x_tube0, 0, 0)))
    # 허브 뒤 목 Ø16 (6810 자리 뒤, 감속기 볼트 머리 안쪽) + Ø8 D-보어 (감속기 출력축 D-컷, Loctite 648), 2026-11-13
    nd, nl = J4_HUB_NECK
    hub = (cq.Workplane("YZ").circle(w.tube_d / 2).extrude(x_tube0 + 10 - x_brg).translate((x_brg, 0, 0))
           .union(cq.Workplane("YZ").circle(nd / 2).extrude(nl).translate((x_brg - nl, 0, 0)))
           .cut(d_shaft("X", x_brg - nl, J4_HUB_BORE)))
    # 관 앞끝: 요크 인로 반경 M4 ×4 관통 Ø4.5
    tube = tube.cut(radial_holes(x_tube1 - YOKE_SCREW_X, w.tube_d / 2 - w.tube_t - 1, w.tube_d / 2 + 1,
                                 YOKE_SCREW_CLEAR, YOKE_SCREW_ANGLES))
    s["forearm_tube"] = (tube.union(hub).union(j4_skirt(w, x)), COL["tube"])
    # 롤 베어링 (6810 류, 50×65×7) 하우징 전단 시트
    s["j4_bearing"] = (cq.Workplane("YZ").circle(32.5).circle(25).extrude(7).translate((x_brg, 0, 0)),
                       cq.Color(0.8, 0.8, 0.8))
    # 6810 외륜 멈춤 (2026-11-19): 스페이서 (외륜 면만) + 홀용 C형 멈춤링 JO-65 (홈 안, 귀 생략 단순 원환)
    so_, si_, st_ = J4_SPACER
    s["j4_bearing_spacer"] = (cq.Workplane("YZ").circle(so_ / 2).circle(si_ / 2).extrude(st_)
                              .translate((x_brg + 7.0, 0, 0)), cq.Color(0.75, 0.75, 0.78))
    rt_, ri_ = J4_RING
    s["j4_bearing_ring"] = (cq.Workplane("YZ").circle(gd_ / 2).circle(ri_ / 2).extrude(rt_)
                            .translate((x + u_groove, 0, 0)), cq.Color(0.15, 0.15, 0.15))

    # ---- J5: 손목 피치 (요크 + 횡방향 NEMA17) ----
    yoke_x0 = x_tube1
    xc5 = yoke_x0 + w.j5_yoke_len - 10          # J5 축 X
    arm_w = 12.0
    y_cheek = w.wrist_block[1] / 2 + 2 + arm_w            # 치크 바깥 면 |Y|
    # 뒷판 + 인로 (2026-11-13 W3-c, YOKE_* 주석): 치크 둘을 잇고 전완 관에 끼운다
    yoke = (cq.Workplane("YZ").rect(2 * y_cheek, 2 * YOKE_PLATE_HZ).extrude(YOKE_PLATE_T).edges("|X").fillet(6)
            .translate((yoke_x0, 0, 0)))
    so, si, sl = YOKE_SPIGOT
    yoke = yoke.union(cq.Workplane("YZ").circle(so / 2 - 0.01).extrude(sl).translate((yoke_x0 - sl, 0, 0)))
    x_cheek1 = xc5 + 38.0                                 # 치크 앞끝 (이전과 같음)
    for sgn in (+1, -1):
        # XZ 압출(-arm_w)은 +Y 방향 → 치크 Y ∈ [y0, y0 + arm_w], 블록 측면에서 2 띄움. 뒤끝은 뒷판 뒷면까지
        y0 = w.wrist_block[1] / 2 + 2 if sgn > 0 else -y_cheek
        cheek = (cq.Workplane("XZ").center((yoke_x0 + x_cheek1) / 2, 0).rect(x_cheek1 - yoke_x0, 60).extrude(-arm_w)
                 .edges("|Y").fillet(8)
                 .translate((0, y0, 0)))
        yoke = yoke.union(cheek)
    yoke = yoke.cut(cq.Workplane("YZ").circle(si / 2).extrude(sl + YOKE_PLATE_T + 2).translate((yoke_x0 - sl - 1, 0, 0)))
    yoke = yoke.cut(radial_holes(yoke_x0 - YOKE_SCREW_X, si / 2 - 1, so / 2 + 1, YOKE_SCREW_TAP,
                                 YOKE_SCREW_ANGLES))   # M4 탭 하지
    # 반대편(−Y) 치크에 지지 베어링(6001, OD 28) 자리, +Y 치크에 감속기 출력축 Ø12 여유 홀.
    # 베어링 포켓은 바깥 면 1 mm 를 남긴 막힘 (sealing-design 4.4·13절 7번, 2026-11-07): 밖에서 베어링이 보이지 않는다
    yoke = yoke.cut(cq.Workplane("XZ").circle(14).extrude(arm_w + 2 - J5_POCKET_WALL - 1)
                    .translate((xc5, -(w.wrist_block[1] / 2 + 2) + 1, 0)))
    yoke = yoke.cut(cq.Workplane("XZ").circle(7).extrude(-(arm_w + 2))
                    .translate((xc5, w.wrist_block[1] / 2 + 1, 0)))
    # 치크 경량화 창 (2026-11-08 `잠정`, D8 J3 여유): 튜브 끝 ~ J5 베어링 포켓 (r 14) 앞 10, Z ±18 (위아래 띠 12).
    # 창 안은 J6 후면 적층 (j6 커버가 덮음). 치크 굽힘은 손목 하중 수 N·m 라 띠 2 개로 충분 (arm_check 범위 밖, 잠정)
    x0w, x1w, hzw = J5_CHEEK_WINDOW
    yoke = yoke.cut(cq.Workplane("XZ").center(xc5 + (x0w + x1w) / 2, 0).rect(x1w - x0w, 2 * hzw)
                    .extrude(100, both=True).edges("|Y").fillet(6))
    # +Y 치크: J5 감속기 출력면 M4 ×4 (안쪽 면에서 자리파기, 머리가 손목 블록 쪽 간극 2 안으로 나오지 않음)
    gp, gd, gcb, gch = GEAR_SCREW
    y_in = w.wrist_block[1] / 2 + 2
    yoke = yoke.cut(_pcd_y(xc5, y_in - 1, arm_w + 2, gd)).cut(_pcd_y(xc5, y_in - 1, gch + 1, gcb))
    s["j5_yoke"] = (yoke, COL["housing"])
    # J5 모터: 요크 한쪽 바깥에 Y 방향, 감속기 출력이 축 핀
    m5 = (cq.Workplane("XZ").rect(NEMA17, NEMA17).extrude(-NEMA17_J45_LEN)   # Y 0→+60
          .translate((xc5, w.wrist_block[1] / 2 + 2 + arm_w + w.gear_len, 0)))
    g5 = (cq.Workplane("XZ").circle(21).extrude(-w.gear_len)
          .translate((xc5, w.wrist_block[1] / 2 + 2 + arm_w, 0))
          .union(d_shaft("Y", y_cheek, -J5_STUB_BORE).translate((xc5, 0, 0))))     # 출력축 Ø8 D-컷 → +Y 축 보어
    s["j5_motor"] = (m5, COL["motor"])
    b5, d5 = rear_stack("Y", +1, w.wrist_block[1] / 2 + 2 + arm_w + w.gear_len + NEMA17_J45_LEN, "-X")
    s["j5_motor_brake"] = (b5.translate((xc5, 0, 0)), COL["brake"])
    s["j5_motor_driver"] = (d5.translate((xc5, 0, 0)), COL["driver"])
    s["j5_gear"] = (g5, COL["gear"])
    # 반대편 지지 베어링 (6001)
    s["j5_bearing"] = (cq.Workplane("XZ").circle(14).circle(6).extrude(8)
                       .translate((xc5, -(w.wrist_block[1] / 2 + 2), 0)), cq.Color(0.8, 0.8, 0.8))

    # ---- 손목 블록 (J5 회전부) + J6 롤 ----
    bx, by, bz = w.wrist_block
    x6 = xc5 + bx - 15                          # 블록 앞면 = J6 감속기 체결면
    wall = 5.0                                  # 블록 앞벽 (J6 모터 전면 체결)
    blk = (cq.Workplane("XY").box(bx, by, bz).edges("|Y").fillet(6)
           .translate((xc5 + bx / 2 - 15, 0, 0)))
    # J6 모터 포켓 (후면 개방, NEMA17 + 1.7 여유), 앞벽에 모터 전면 밀착
    pocket = NEMA17 + 1.7
    blk = blk.cut(cq.Workplane("YZ").rect(pocket, pocket).extrude(bx - wall + 1).translate((x6 - bx - 1, 0, 0)))
    # J5 축: +Y 는 감속기 출력면까지, −Y 는 지지 베어링 내륜 (Ø12)
    y_side = by / 2
    stub_p = cq.Workplane("XZ").center(xc5, 0).circle(6).extrude(-(2 + arm_w)).translate((0, y_side, 0))
    stub_n = cq.Workplane("XZ").center(xc5, 0).circle(6).extrude(10).translate((0, -y_side, 0))
    blk = blk.union(stub_p).union(stub_n)
    # 2026-11-13 (W3-c): +Y 축 Ø8 D-보어 (J5 감속기 출력축), 앞벽 NEMA17 보스 인로 Ø22 + 31 □ M3 관통 Ø3.4 (J6 모터·감속기)
    blk = blk.cut(d_shaft("Y", y_side + 2 + arm_w, -J5_STUB_BORE).translate((xc5, 0, 0)))
    blk = blk.cut(cq.Workplane("YZ").circle(J6_PILOT_D / 2).extrude(wall + 2).translate((x6 - wall - 1, 0, 0)))
    blk = blk.cut(_pcd_x(x6 - wall - 1, wall + 2, 3.4, [(a * 15.5, b * 15.5) for a in (1, -1) for b in (1, -1)]))
    s["wrist_block"] = (blk, COL["rotor"])
    s["j6_motor"] = (_nema17_x(40).translate((x6 - wall, 0, 0)), COL["motor"])   # 블록 포켓, 앞벽 체결
    # J6 후면 적층은 블록 뒤 (요크 안)로 나온다. 커넥터 +Z. J5 회전 반경 → j5_yoke_len
    b6, d6 = rear_stack("X", -1, x6 - wall - 40, "+Z")
    s["j6_motor_brake"] = (b6, COL["brake"])
    s["j6_motor_driver"] = (d6, COL["driver"])
    x_fl = w.x_flange - w.flange_t
    # 출력축 Ø8 D-컷 (평면 −Z) 이 플랜지 D-보어에 J6_FLANGE_ENGAGE 들어가고 −Z M4 세트 스크루가 평면을 누른다 (2026-11-13)
    s["j6_gear"] = (_planetary_x(x_fl - x6 - 15, 42, 15 + J6_FLANGE_ENGAGE, -1.0).translate((x6, 0, 0)), COL["gear"])
    fl = iso9409_flange(w.flange_d, w.flange_t).cut(d_shaft("X", -1, w.flange_t + 2, -1.0))
    fl = fl.cut(cq.Workplane().add(cq.Solid.makeCylinder(YOKE_SCREW_TAP / 2, w.flange_d / 2 + 1 - WRIST_FLAT,
                                                         cq.Vector(J6_SET_SCREW_X, 0, -WRIST_FLAT), cq.Vector(0, 0, -1))))
    s["iso_flange"] = (fl.translate((x_fl, 0, 0)), COL["flange"])
    # 손목 카메라 마운트 (블록 상단)
    s["wrist_camera"] = (cq.Workplane("XY").box(30, 30, 20).translate((xc5 + 10, 0, bz / 2 + 10)),
                         cq.Color(0.1, 0.1, 0.1))
    return s


def wrist_axes(w: WristParams) -> Dict[str, float]:
    x = w.x_j3 + w.j4_offset
    x_tube1 = w.x_flange - w.flange_t - w.j6_len - w.wrist_block[0] - w.j5_yoke_len
    return {"J4_roll_axis": "X (전완 중심)", "J5_pitch_x": x_tube1 + w.j5_yoke_len - 10,
            "J6_roll_axis": "X", "flange_x": w.x_flange,
            "forearm_len_j3_to_j5": x_tube1 + w.j5_yoke_len - 10 - w.x_j3}


if __name__ == "__main__":
    w = WristParams()
    print(wrist_axes(w))
    shapes = build_wrist(w)
    comp = cq.Compound.makeCompound([o.val() for o, _ in shapes.values()])
    print("solids", len(comp.Solids()))
