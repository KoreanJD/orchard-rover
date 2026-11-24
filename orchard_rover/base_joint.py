"""J1 베이스 요 조인트 + 구동체 마운트, 전체 로봇 조립.

전체 조립 build_full_robot(phase): 2026-11-19 범위 변경으로 기본은 1차 (구동체 + 적재대 + 오른쪽 예초 장치, build_phase1).
J1·팔·가스 스프링 조립은 phase=2 (2차 보관, 전정) 로 그대로 남는다. 내보내기는 1차 orchard_robot_full.step 과
2차 orchard_robot_phase2.step 둘 다.

구동체 좌표계 사용 (X 전방, Y 좌측, Z 상방, 지면 Z=0).
J1 축 = Z, 위치 X=+300 (차동 바 스윙 영역 X=−150±120 회피), 상단 레일 위.

적층 (아래→위):
  상단 레일 상면 (Z=720)
  ├─ 베이스 플레이트 12t (레일 2본 + 크로스멤버 2본에 M5 T-너트)
  ├─ 크로스롤러 베어링 (ID 80 / OD 120 / W 16), 외륜 고정. 팔 모멘트·하중은 여기서 받는다
  └─ 터릿 플레이트 12t (내륜 회전) ┬ J2 브라켓 (수직 10t, J2 어댑터 겸용) → J2 축 Z=958
                                     └ 가스 스프링 클레비스 (J2 축 아래 150, 상완 측판 바깥 평면)

J1 구동부 (2026-11-06 사용자 결정 3A): J3 형 사이클로이드 1:45 + NEMA23 3.0 N·m 57×113 + 브레이크 2 N·m
(shoulder_joint.j1_params). 링 하우징 Ø151 은 크로스멤버 사이 (X ±40) 를 지나지 못하므로 크로스멤버 아래 (Z 680 미만)
에 매단다:
  크로스멤버 하면 (Z 680) ─ 스탠드오프 Ø16 ×4 (하면 홈 M5) ─ J1 감속기 마운트판 10t (J1 어댑터 자리)
  마운트판 아래: 모터 + 브레이크 / 위: 링 하우징 · 디스크 · 출력 플랜지 (위쪽)
  출력 플랜지 ─ J1 출력축 (플랜지 Ø100 + 관 Ø50, 크로스멤버 사이·베이스판 구멍 통과) ─ 터릿 허브 하면 M6 ×6
위쪽 적층 (베이스판·크로스롤러·터릿·브라켓) 과 J2 축 높이는 바뀌지 않았다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import cadquery as cq

from orchard_rover.arm_assembly import RING_BOLT_CLEAR_D, _cut_y, build_arm, gas_spring_y, ring_bolt_points
from orchard_rover.rocker_bogie_cad import HFS5_4040, FrameMember, build_assembly as build_rover, frame_members, make_profile
from orchard_rover.rocker_bogie_params import SuspensionParams
from orchard_rover.shoulder_joint import (ADAPTER_BORE_D, ADAPTER_T, NEMA23_HOLES, RING_BOLT_N, ShoulderParams,
                                          _cyl, _cyls, _polar, adapter_radius, build as build_cycloid,
                                          gas_spring_arm_anchor, j1_params, joint_stack_length, make_gas_spring,
                                          ring_bolt_pcd)


@dataclass
class BaseJointParams:
    x_mount: float = 300.0
    # 베이스판 (2026-11-08 경량화 `잠정`, docs/mass-reduction.md R11·S4): 폭 200 → 170 (크로스멤버 체결 구멍 X ±70 의
    # 가장자리 살 15). 12 t 판재에서 크로스롤러 자리 보스 (r seat_boss_r) 밖을 2 mm 깎아 10 t (web_t). 보스 상면 =
    # plate_t 라 베어링 자리 턱 4·래버린스 홈·J2 축 높이 (958) 는 그대로다
    plate_t: float = 12.0           # 보스 (베어링 장착면) 높이 = 판재 두께
    web_t: float = 6.0              # 보스 밖 판 두께 (2026-11-13 R14 10 → 6 `잠정`: 하중은 보스 → 바로 아래 크로스멤버, 밖 판은 체결·덮개만)
    seat_boss_r: float = 80.0       # 장착면 보스 반경 (래버린스 홈 r 72.5 + 7.5, 크로스멤버 X ±40~80 위를 덮음)
    plate_x: float = 170.0
    plate_y: float = 820.0          # 좌우 상단 레일 (Y ±380 중심) 을 덮음
    crossmember_dx: float = 60.0    # 크로스멤버 중심 X 오프셋 (±)
    window_half_x: float = 28.0     # 베이스판 경량화 창 반폭 (크로스멤버 안쪽 면 X ±40 까지 12 남김)
    window_y: Tuple[float, float] = (110.0, 340.0)   # 창 Y 범위 (베어링 체결 PCD 밖 ~ 레일 체결 Y ±370 전)
    bearing: Tuple[float, float, float] = (80.0, 120.0, 16.0)   # 크로스롤러 ID/OD/W
    turret_size: float = 180.0
    turret_t: float = 12.0
    # 터릿 경량화 (2026-11-08 R12 `잠정`): 래버린스 링 (r 71) 밖 r turret_pocket_r 부터 모서리를 아래면에서 깊이
    # turret_pocket_depth 로 판다 (윗면 살 turret_t − 깊이). 브라켓·클레비스가 없는 −Y 쪽은 관통
    turret_pocket_r: float = 76.0
    turret_pocket_edge: float = 6.0
    turret_pocket_depth: float = 8.0
    bracket_t: float = ADAPTER_T    # J2 사이클로이드 어댑터 자리를 겸함
    bracket_w: float = 180.0        # J2 링 하우징 Ø165 체결
    bracket_window_w: float = 126.0  # 브라켓 경량화 창 폭 (거셋 안쪽 X ±78 까지 15 남김, 2026-11-08 110 → 126)
    bracket_window_z: Tuple[float, float] = (20.0, 105.0)   # 창 Z 범위 (링 볼트 Z 122.5 아래 15 남김, 바닥 2026-11-08 25 → 20)
    gusset_t: float = 12.0
    gusset_depth: float = 60.0      # 판 +Y 면에서의 깊이 (바닥)
    gusset_h: float = 240.0         # 높이 (터릿 상면에서) — J2 축(200) 위까지, 상단 R90 윤곽 안 (거셋 X ±78~90)
    # 거셋 경량화 삼각 구멍 (2026-11-08 R12 `잠정`): 변에서 gusset_hole_inset, 바닥은 바닥 플랜지 (12) 위 gusset_hole_bottom
    gusset_hole_inset: float = 8.0
    gusset_hole_bottom: float = 20.0
    # 바닥 플랜지 경량화 창 (볼트 X ±60 안쪽, Y foot_window_y)
    foot_window_half_x: float = 44.0
    foot_window_y: Tuple[float, float] = (8.0, 52.0)
    shoulder_rise: float = 200.0    # 터릿 상면 → J2 축
    plate_bore_d: float = 59.0      # 베이스판 중앙 구멍 (J1 출력축 Ø50 통과, 이전 유성 Ø57 + 2 그대로)
    clevis_gap: float = 12.5        # 가스 스프링 아이 폭 12 + 여유
    clevis_t: float = 6.0
    # --- J1 사이클로이드 구동부 (크로스멤버 아래 매달림) ---
    drive_gap: float = 2.0          # 크로스멤버 하면 ↔ 출력축 플랜지 상면 (회전부 간극)
    # 감속기 마운트판 (ADAPTER_T 두께, Al 6061). 2026-11-08 R12 `잠정`: 180×150 → 164×150 (X 는 스탠드오프 Ø16 바깥에 맞춤,
    # 구멍 가장자리 살 9.25. Y 는 링 볼트 (PCD 141, Y 69.1) 때문에 150 그대로). 링 하우징 (r 75.5) 안쪽 윗면은 링 핀·디스크
    # 끝면, 아랫면은 J1 커버 개스킷 면이라 포켓을 두지 않는다
    mount_x: float = 164.0
    mount_y: float = 150.0
    standoff_xy: Tuple[float, float] = (70.0, 60.0)   # 스탠드오프 위치 (±X, ±Y): X 는 크로스멤버 하면 바깥 홈
    standoff_d: float = 16.0        # Al 스페이서 Ø16, M5 관통 (잠정: 시판 규격 미선정)
    out_shaft_d: float = 50.0       # J1 출력축 관 (Al 6061): 크로스멤버 사이 X ±40, 베이스판 구멍 Ø59 통과
    out_shaft_bore: float = 30.0
    out_flange_d: float = 100.0     # 출력축 하단 플랜지: 출력 플랜지 캡 M6 PCD 76 ×6 체결 (캡 Ø102)
    out_flange_t: float = 8.0
    turret_bolt_pcd: float = 40.0   # 터릿 ↔ 출력축 상단 M6 ×6 (터릿 위에서 저두 볼트, 브라켓 조립 전)
    turret_bolt_n: int = 6
    # 출력축 인로 (2026-11-13 W3-c, `잠정`): 관 위끝 Ø50 h6 이 터릿 허브 하면 자리파기 Ø50 H7 에 out_register_h 들어간다.
    # 인로는 크로스롤러 (팔 하중을 받는 주 베어링) 쪽 한 곳만 둔다. 아래 플랜지는 볼트 구멍 Ø6.6 여유로 감속기 61812 와의
    # 동심 오차를 흡수한다 (양쪽 인로면 두 하우징 위치 오차가 그대로 베어링 하중이 된다, reducer-design 11절)
    out_register_h: float = 3.0
    # --- 크로스롤러 래버린스 (sealing-design 4.2·13절 5번, 2026-11-07, 잠정) ---
    # 터릿 하면 하향 링 (r 64~71) 이 베이스판 상면 홈 (r 62.5~72.5, 깊이 3) 에 1 mm 들어간다. 비접촉:
    # 반경 간극 1.5 (양쪽), 홈 바닥 간극 2, 크로스롤러 외경 r 60 과 4. 베이스판 외륜 볼트 (PCD 110, 머리 r ≤ 59.3) 밖
    lab_ring_r: Tuple[float, float] = (64.0, 71.0)
    lab_groove_r: Tuple[float, float] = (62.5, 72.5)
    lab_groove_depth: float = 3.0
    lab_ring_engage: float = 1.0


def z_rail_top(p: SuspensionParams) -> float:
    return p.z_frame_top_rail + p.frame_profile / 2


def base_plate_bolts(b: BaseJointParams):
    """베이스 플레이트 M5 체결점 (플레이트 중심 기준 XY).

    좌우 상단 레일(중심 Y ±380)은 안쪽 홈 Y ±370, 크로스멤버(중심 X ±60)는 바깥 홈 X ±70.
    """
    slot = SuspensionParams().hfs5_slot_offset
    rail_y = 380.0 - slot
    cm_x = b.crossmember_dx + slot
    pts = [(x, y) for x in (-70.0, 0.0, 70.0) for y in (rail_y, -rail_y)]
    pts += [(x, y) for x in (-cm_x, cm_x) for y in (-250.0, -120.0, 120.0, 250.0)]
    return pts


def make_base_plate(b: BaseJointParams) -> cq.Workplane:
    """베이스 플레이트: 중앙 감속기 출력 관통, 베어링 외륜 자리, 레일·크로스멤버 체결 홀.

    HFS5-4040 상면 홈 2줄(중심 ±10)에 맞춘 M5 (Ø5.5) — 시리즈 5 T너트(HNTT5)는 M5 까지.
    """
    pl = (cq.Workplane("XY").rect(b.plate_x, b.plate_y).extrude(b.plate_t).edges("|Z").fillet(10))
    pl = pl.faces(">Z").workplane().circle(b.plate_bore_d / 2).cutThruAll()
    # 베어링 외륜 받침 턱 (OD + 0.02 포켓, 깊이 4)
    pl = pl.faces(">Z").workplane().circle(b.bearing[1] / 2 + 0.01).cutBlind(-4)
    pl = pl.faces(">Z").workplane().pushPoints(base_plate_bolts(b)).circle(2.75).cutThruAll()
    # 베어링 외륜 체결 M5 ×8 @PCD (OD−10)
    pcd = (b.bearing[1] - 10) / 2
    pl = pl.faces(">Z").workplane().pushPoints(
        [(pcd * math.cos(a), pcd * math.sin(a)) for a in [k * math.pi / 4 for k in range(8)]]
    ).circle(2.2).cutThruAll()
    # 경량화 창: 크로스멤버 2본 사이 띠 (베어링 밖 ~ 레일 체결 전). 하중은 베어링 → 바로 아래
    # 크로스멤버로 가므로 이 띠는 하중 경로가 아니다. 크로스멤버 위 띠와 레일 체결부는 남긴다.
    for y0, y1 in ((b.window_y[0], b.window_y[1]), (-b.window_y[1], -b.window_y[0])):
        win = (cq.Workplane("XY").center(0, (y0 + y1) / 2).rect(2 * b.window_half_x, y1 - y0)
               .extrude(b.plate_t).edges("|Z").fillet(8))
        pl = pl.cut(win)
    # 래버린스 홈 (터릿 하향 링이 들어감). 바닥에 물이 고이지 않게 배수 구멍은 조립 때 홈 최저점에 Ø3 (도면 주석, CAD 생략)
    g0, g1 = b.lab_groove_r
    pl = pl.cut(_cyl(g1, b.plate_t - b.lab_groove_depth, b.plate_t).cut(
        _cyl(g0, b.plate_t - b.lab_groove_depth, b.plate_t)))
    # S4 (2026-11-08 `잠정`): 장착면 보스 밖 윗면을 web_t 까지 정면 가공. 하중은 크로스롤러 → 보스 → 바로 아래
    # 크로스멤버 (X ±40~80) 로 가고 보스는 12 t 그대로라 베어링 장착면 강성·평면도 조건은 바뀌지 않는다
    if b.web_t < b.plate_t:
        face = (cq.Workplane("XY").rect(b.plate_x + 2, b.plate_y + 2).extrude(b.plate_t - b.web_t)
                .translate((0, 0, b.web_t)).cut(_cyl(b.seat_boss_r, b.web_t, b.plate_t)))
        pl = pl.cut(face)
    return pl


def turret_ring_height(b: BaseJointParams) -> float:
    """터릿 하면 → 래버린스 링 아래 끝 길이: 터릿 하면 ~ 베이스판 상면 간격 + 홈 안 물림."""
    gap = (b.bearing[2] - 4 + 2)            # 터릿 하면 Z − 베이스판 상면 Z = (plate_t − 4 + W + 2) − plate_t
    return gap + b.lab_ring_engage


def turret_bolt_points(b: BaseJointParams) -> List[Tuple[float, float]]:
    """터릿 ↔ J1 출력축 M6 위치 (J1 축 기준 XY)."""
    return _polar(b.turret_bolt_pcd / 2, b.turret_bolt_n, 30.0)


def make_turret(b: BaseJointParams) -> cq.Workplane:
    """터릿 플레이트: 베어링 내륜 체결, 중앙 허브 (하면에 J1 출력축 M6 ×6), J2 브라켓 체결, 하면 래버린스 링.

    M6 저두 볼트 (ISO 7984, 머리 Ø10×3.5) 는 터릿 상면 카운터보어 Ø11×4 에 들어가 브라켓 바닥 플랜지와 닿지 않는다.
    """
    t = (cq.Workplane("XY").rect(b.turret_size, b.turret_size).extrude(b.turret_t)
         .edges("|Z").fillet(15))
    hub = cq.Workplane("XY").circle(b.bearing[0] / 2 - 0.01).extrude(b.bearing[2] + 2).translate((0, 0, -b.bearing[2] - 2))
    t = t.union(hub)
    t = t.faces(">Z").workplane().circle(7.05).cutThruAll()     # 중앙 구멍 (출력축 관 보어와 이어짐)
    z_hub = -b.bearing[2] - 2
    t = t.cut(_cyls(turret_bolt_points(b), 3.3, z_hub, b.turret_t))
    t = t.cut(_cyls(turret_bolt_points(b), 5.5, b.turret_t - 4.0, b.turret_t))
    t = t.cut(_cyl(b.out_shaft_d / 2 + 0.01, z_hub, z_hub + b.out_register_h))   # 출력축 인로 자리파기 Ø50 H7
    pcd = (b.bearing[0] + 10) / 2
    t = t.faces(">Z").workplane().pushPoints(
        [(pcd * math.cos(a), pcd * math.sin(a)) for a in [k * math.pi / 4 + math.pi / 8 for k in range(8)]]
    ).circle(2.2).cutThruAll()
    # 래버린스 하향 링 (일체 가공, sealing-design 4.2): 크로스롤러 바깥을 덮고 베이스판 홈에 들어간다
    r0, r1 = b.lab_ring_r
    h = turret_ring_height(b)
    t = t.union(_cyl(r1, -h, 0).cut(_cyl(r0, -h, 0)))
    return t.cut(turret_pockets(b))


def turret_pockets(b: BaseJointParams) -> cq.Workplane:
    """터릿 경량화 포켓 (R12, 2026-11-08 `잠정`): r turret_pocket_r 밖 모서리 4 곳.

    아래면에서 깊이 turret_pocket_depth (윗면 살 남김, 바닥 플랜지 M6 자리 위), 브라켓 판 (Y −bracket_t~0) 에서
    6 이상 떨어진 −Y 쪽은 관통. 가스 스프링 클레비스 받침 (X −55~−15, Y −92~−68) 아래는 관통하지 않는다.
    """
    e = b.turret_size / 2 - b.turret_pocket_edge
    zone = (cq.Workplane("XY").rect(2 * e, 2 * e).extrude(b.turret_t).edges("|Z").fillet(8)
            .cut(_cyl(b.turret_pocket_r, 0, b.turret_t)))
    blind = zone.intersect(cq.Workplane("XY").rect(2 * e, 2 * e).extrude(b.turret_pocket_depth))
    y_thru = -b.bracket_t - 6.0
    thru = zone.intersect(cq.Workplane("XY").center(0, (y_thru - e) / 2).rect(2 * e, y_thru + e).extrude(b.turret_t))
    p2 = ShoulderParams()
    half = b.clevis_gap / 2 + b.clevis_t
    clevis = (cq.Workplane("XY").center(p2.gs_base[0], gas_spring_y(p2)).rect(40.0 + 8.0, 2 * half + 8.0)
              .extrude(b.turret_t))
    thru = thru.cut(clevis)
    return blind.union(thru)


def make_bracket_gusset(b: BaseJointParams) -> cq.Workplane:
    """J2 브라켓 거셋 1장: YZ 평면 삼각 (깊이 Y gusset_depth × 높이 Z gusset_h), 두께 X 0→gusset_t."""
    g = (cq.Workplane("YZ").polyline([(0, 0), (b.gusset_depth, 0), (0, b.gusset_h)]).close()
         .extrude(b.gusset_t))                                                    # YZ 압출 = +X
    pts = gusset_hole(b)
    if pts:
        g = g.cut(cq.Workplane("YZ").polyline(pts).close().extrude(b.gusset_t + 2).translate((-1, 0, 0))
                  .edges("|X").fillet(3.0))
    return g


def gusset_hole(b: BaseJointParams) -> List[Tuple[float, float]]:
    """거셋 경량화 삼각 구멍 꼭짓점 (Y, Z) — 세 변에서 안쪽으로 띄운 닮은 삼각형 (R12, 2026-11-08 `잠정`).

    판 쪽 변 (Y 0) 과 빗변은 gusset_hole_inset, 바닥 (Z 0, 바닥 플랜지 위) 은 gusset_hole_bottom.
    """
    D, H, s, s0 = b.gusset_depth, b.gusset_h, b.gusset_hole_inset, b.gusset_hole_bottom
    k = math.hypot(1 / D, 1 / H)
    c = 1 - s * k                       # 안쪽 빗변: y/D + z/H = c
    y_far = D * (c - s0 / H)
    z_top = H * (c - s / D)
    if y_far <= s + 4 or z_top <= s0 + 4:
        return []
    return [(s, s0), (y_far, s0), (s, z_top)]


def make_shoulder_bracket(b: BaseJointParams, p2: ShoulderParams) -> cq.Workplane:
    """J2 브라켓 겸 사이클로이드 어댑터: 수직 판 (XZ 평면, Y ∈ [−bracket_t, 0]), 거셋, 바닥 플랜지.

    터릿 상면 Z=0 기준. J2 축은 (0, 0, shoulder_rise). 판이 J2 어댑터 자리를 차지하여
    +Y 면에 NEMA23 (보스 Ø38.1, M5 ×4), −Y 면에 링 하우징이 체결된다.
    """
    zc = b.shoulder_rise
    assert b.bracket_w / 2 >= adapter_radius(p2), "브라켓이 J2 링 하우징을 덮지 못함"
    pl = (cq.Workplane("XZ").center(0, zc / 2).rect(b.bracket_w, zc).extrude(-b.bracket_t)
          .union(cq.Workplane("XZ").center(0, zc).circle(b.bracket_w / 2).extrude(-b.bracket_t))
          .translate((0, -b.bracket_t, 0)))
    pl = _cut_y(pl, [(0, zc)], 40.0)                                           # 모터 보스 Ø38.1
    motor_pts = [(sx * 23.57, zc + sz * 23.57) for sx in (1, -1) for sz in (1, -1)]
    pl = _cut_y(pl, motor_pts, 5.2)
    # J2 유성 전단 어댑터판 체결 M5 ×4: 감속기 조립 전에 링 측(−Y)에서 저두 볼트 (ISO 7984, 머리 Ø8.5×3.5) 를
    # 넣는다. 머리가 링 측 면 아래로 들어가도록 카운터보어 Ø10 × 4 (판 중면 −5 까지는 닿지 않음)
    if p2.prestage:
        cb = cq.Workplane("XZ").pushPoints(motor_pts).circle(5.0).extrude(4.0).translate((0, -b.bracket_t + 4.0, 0))
        pl = pl.cut(cb)
    pl = _cut_y(pl, ring_bolt_points(p2, 0.0, zc), RING_BOLT_CLEAR_D)          # 링 하우징 M5 ×8
    # 경량화 창: 링 하우징 아래, 거셋 안쪽 (arm_check.plate_strength 가 창 단면으로 판정)
    z0, z1 = b.bracket_window_z
    pl = pl.cut(cq.Workplane("XZ").center(0, (z0 + z1) / 2).rect(b.bracket_window_w, z1 - z0)
                .extrude(50, both=True).edges("|Y").fillet(8))
    # 거셋 (양측, 수직 삼각) — 판 +Y 면(모터 측), 면외 강성 보강
    g = make_bracket_gusset(b)
    gL = g.translate((b.bracket_w / 2 - b.gusset_t, 0, 0))
    gR = g.translate((-b.bracket_w / 2, 0, 0))
    # 바닥 플랜지 (터릿 체결 M6 ×4), Y ∈ [0, 60]
    foot = cq.Workplane("XY").rect(b.bracket_w, 60).extrude(b.gusset_t).translate((0, 30, 0))
    foot = foot.faces(">Z").workplane().pushPoints([(-60, 10), (60, 10), (-60, -10), (60, -10)]).circle(3.3).cutThruAll()
    # 바닥 플랜지 경량화 창 (R12, 2026-11-08 `잠정`): M6 (X ±60) 안쪽 관통
    y0, y1 = b.foot_window_y
    foot = foot.cut(cq.Workplane("XY").center(0, (y0 + y1) / 2).rect(2 * b.foot_window_half_x, y1 - y0)
                    .extrude(b.gusset_t).edges("|Z").fillet(6))
    return pl.union(gL).union(gR).union(foot)


def make_gs_clevis(b: BaseJointParams, pin_z: float) -> cq.Workplane:
    """가스 스프링 베이스 클레비스: 받침판 6t + 치크 2장 (핀 Y 방향, M8) — 터릿 상면 Z=0, 핀 높이 pin_z."""
    half = b.clevis_gap / 2 + b.clevis_t
    base = cq.Workplane("XY").box(40, 2 * half, 6, centered=(True, True, False))
    cl = base
    for s in (1, -1):
        y_in = s * b.clevis_gap / 2
        cheek = (cq.Workplane("XZ").center(0, pin_z / 2).rect(24, pin_z).extrude(-b.clevis_t)
                 .union(cq.Workplane("XZ").center(0, pin_z).circle(12).extrude(-b.clevis_t)))
        cl = cl.union(cheek.translate((0, y_in if s > 0 else y_in - b.clevis_t, 0)))
    cl = _cut_y(cl, [(0, pin_z)], 8.2)
    pin = cq.Workplane("XZ").center(0, pin_z).circle(4).extrude(half + 2, both=True)
    return cl.union(pin)


def z_crossmember_bottom(p: SuspensionParams) -> float:
    """J1 크로스멤버 (HFS5-4040, 상단 레일과 같은 높이) 하면 Z."""
    return p.z_frame_top_rail - p.frame_profile / 2


def j1_drive_z(b: BaseJointParams, p: SuspensionParams, p1: ShoulderParams) -> Dict[str, float]:
    """J1 구동부 높이 (구동체 좌표 Z): 마운트판 하면 = 모터 전면 = 감속기 Z 0."""
    z_cm = z_crossmember_bottom(p)
    z_flange_top = z_cm - b.drive_gap
    z_cap = z_flange_top - b.out_flange_t
    z_mount = z_cap - joint_stack_length(p1)
    z_hub = z_rail_top(p) + b.plate_t - 4                  # 터릿 허브 하면 = 크로스롤러 하면
    return {"crossmember_bottom": z_cm, "shaft_flange_top": z_flange_top, "cap_top": z_cap,
            "mount_bottom": z_mount, "mount_top": z_mount + ADAPTER_T, "hub_bottom": z_hub,
            "motor_bottom": z_mount - p1.motor_len - p1.brake_len}


def make_j1_mount(b: BaseJointParams, p1: ShoulderParams) -> cq.Workplane:
    """J1 감속기 마운트판 (Al 6061, ADAPTER_T): J1 어댑터 자리. Z 0 = 하면 (모터 전면).

    아래면 NEMA23 (보스 Ø38.1 → 보어 Ø40, M5 ×4), 윗면 링 하우징 M5 ×8, 모서리 스탠드오프 M5 ×4 관통.
    """
    sx, sy = b.standoff_xy
    assert b.mount_x / 2 >= adapter_radius(p1) and math.hypot(sx, sy) - b.standoff_d / 2 > adapter_radius(p1), \
        "마운트판·스탠드오프가 J1 링 하우징과 겹침"
    pl = cq.Workplane("XY").rect(b.mount_x, b.mount_y).extrude(ADAPTER_T).edges("|Z").fillet(10)
    pl = pl.cut(_cyl(ADAPTER_BORE_D / 2, 0, ADAPTER_T))
    pl = pl.cut(_cyls(NEMA23_HOLES, 2.6, 0, ADAPTER_T))
    pl = pl.cut(_cyls(_polar(ring_bolt_pcd(p1.cyc) / 2, RING_BOLT_N, 11.25), RING_BOLT_CLEAR_D / 2, 0, ADAPTER_T))
    return pl.cut(_cyls(standoff_points(b), 2.75, 0, ADAPTER_T))


def standoff_points(b: BaseJointParams) -> List[Tuple[float, float]]:
    sx, sy = b.standoff_xy
    return [(x, y) for x in (sx, -sx) for y in (sy, -sy)]


def make_j1_standoffs(b: BaseJointParams, length: float) -> cq.Workplane:
    """스탠드오프 4개 (Al Ø16, M5 관통): Z 0 = 마운트판 상면, 위끝 = 크로스멤버 하면."""
    solids = [_cyl(b.standoff_d / 2, 0, length, x, y).cut(_cyl(2.75, 0, length, x, y)).val()
              for x, y in standoff_points(b)]
    return cq.Workplane("XY").newObject([cq.Compound.makeCompound(solids)])


def make_j1_output_shaft(b: BaseJointParams, p1: ShoulderParams, length: float) -> cq.Workplane:
    """J1 출력축 (Al 6061): 하단 플랜지 → 관 → 상단 (터릿 허브 하면). Z 0 = 출력 플랜지 캡 상면.

    하단 플랜지: 캡 M6 PCD ×n 관통 + 저두 볼트 카운터보어 Ø11×4 (머리가 플랜지 면 아래, 크로스멤버와 간극 유지).
    상단: 터릿 M6 ×6 탭 하지 Ø5 깊이 12. 길이 length = 캡 상면 ~ 허브 하면 (= 크로스롤러 하면), 그 위로 인로
    out_register_h 가 터릿 허브 자리파기에 들어가 전장은 length + out_register_h (윗면이 자리파기 바닥에 닿는다).
    """
    t = b.out_flange_t
    top = length + b.out_register_h
    shaft = _cyl(b.out_flange_d / 2, 0, t).union(_cyl(b.out_shaft_d / 2, t, top))
    shaft = shaft.cut(_cyl(b.out_shaft_bore / 2, 0, top))
    bolts = _polar(p1.flange_bolt_pcd / 2, p1.flange_bolt_n)
    shaft = shaft.cut(_cyls(bolts, 3.3, 0, t)).cut(_cyls(bolts, 5.5, t - 4.0, t))
    return shaft.cut(_cyls(turret_bolt_points(b), 2.5, top - 12.0, top))


def j1_crossmembers(b: BaseJointParams, p: SuspensionParams) -> List[FrameMember]:
    """J1 베이스 플레이트 받침 크로스멤버 2본 (HFS5-4040, Y 방향, 상단 레일 사이 맞대기)."""
    inner = 2 * (p.frame_half_w - p.frame_profile / 2) - p.frame_profile
    return [FrameMember(f"crossmember_{'f' if dx > 0 else 'r'}", "Y", (b.x_mount + dx, 0.0, p.z_frame_top_rail),
                        inner, 2) for dx in (-b.crossmember_dx, b.crossmember_dx)]


def deck_crossmembers(p: SuspensionParams) -> List[FrameMember]:
    """1차 적재대 받침 크로스멤버 2본: j1_crossmembers 와 같은 부재 (HFS5-4040, 같은 길이), X 만 weeder.DECK_SUPPORT_X.

    2026-11-19 C 단계 판단: J1 크로스멤버는 프레임 구조재가 아니다 (프레임은 앞뒤 상·하 가로대와 차동 크로스로 닫혀 있고,
    J1 크로스멤버는 J1 베이스판만 받친다). 1차에서는 같은 부재를 적재대 받침으로 옮겨 쓴다 (BOM CH-02 수량 그대로).
    """
    from orchard_rover.weeder import DECK_SUPPORT_X
    inner = 2 * (p.frame_half_w - p.frame_profile / 2) - p.frame_profile
    return [FrameMember(f"crossmember_{'f' if x > min(DECK_SUPPORT_X) else 'r'}", "Y", (x, 0.0, p.z_frame_top_rail),
                        inner, 2) for x in DECK_SUPPORT_X]


def frame_cut_list(b: BaseJointParams, p: SuspensionParams, phase: int = 1) -> str:
    """HFS5-4040 절단 목록: 길이별 수량, 끝단 M5 탭·렌치 홀, 총 길이·질량 (카탈로그 1.28 kg/m).

    phase 1 은 크로스멤버 2본이 적재대 받침 (deck_crossmembers), 2 는 J1 베이스판 받침 (j1_crossmembers). 부재는 같다.
    """
    extra = deck_crossmembers(p) if phase == 1 else j1_crossmembers(b, p)
    if phase == 1:
        extra = [FrameMember(f"deck_{m.name}", m.axis, m.center, m.length, m.butt_ends) for m in extra]
    members = frame_members(p) + extra
    by_len: Dict[float, List[FrameMember]] = {}
    for m in members:
        by_len.setdefault(m.length, []).append(m)
    lines = ["=== 구동체 프레임 절단 목록 — MISUMI HFS5-4040 (5시리즈 40×40, 홈 2열×4면, A6N01SS-T5) ===",
             f"{'형번':24s} {'수량':>4s}  부재", ]
    for length in sorted(by_len, reverse=True):
        ms = by_len[length]
        lines.append(f"HFS5-4040-{length:<13g} {len(ms):4d}  " + ", ".join(m.name for m in ms))
    total = sum(m.length for m in members)
    taps = sum(m.butt_ends for m in members)
    lines += ["",
              f"부재 {len(members)} 본, 총 길이 {total / 1000:.2f} m, 질량 {total / 1000 * HFS5_4040['kg_per_m']:.1f} kg",
              f"맞대기 체결 {taps} 곳: 맞대기 끝단 M5 탭 (코너 구멍 Ø4.2, 대각 2곳), 관통 부재에 렌치 홀 2 → M5 캡 스크류",
              "  (MISUMI 추가 가공 옵션: 끝단 M 탭 + 렌치 홀 — 위치는 상대 부재 중심선, 주문 시 옵션 코드로 지정)",
              "  브라켓 미사용: 레일 상면·측면은 베이스 플레이트·피벗 홀더·차동 포스트 체결면",
              "T너트: HNTT5-5 (M5) — 시리즈 5 홈은 M3~M5 까지. 선입 너트라 레일 끝을 닫기 전에 넣는다",
              "추가 가공: 피벗 스토퍼 위치핀 Ø5, 상단 레일 측면 가운데 리브 Z 310, 피벗 기준 X ±51 "
              "(rocker_bogie_cad.make_pivot_stopper, 3D 프레임에는 구멍 없음)"]
    return "\n".join(lines)


def build_j1(b: BaseJointParams, p: SuspensionParams, p2: ShoulderParams) -> Tuple[cq.Assembly, float]:
    """J1 조립체 (구동체 좌표). 반환: (조립체, J2 축 Z)."""
    z0 = z_rail_top(p)
    x = b.x_mount
    asm = cq.Assembly(name="J1_base")
    asm.add(make_base_plate(b).translate((x, 0, z0)), name="base_plate", color=cq.Color(0.85, 0.3, 0.3))
    # 크로스멤버 2본 (HFS5-4040, 상단 레일 안쪽 면에 맞대기)
    for m in j1_crossmembers(b, p):
        asm.add(make_profile(m.length, m.axis).translate(m.center), name=m.name,
                color=cq.Color(0.55, 0.55, 0.58))
    _add_j1_drive(asm, b, p)
    ib, ob, wb = b.bearing
    brg = cq.Workplane("XY").circle(ob / 2).circle(ib / 2).extrude(wb).translate((x, 0, z0 + b.plate_t - 4))
    asm.add(brg, name="cross_roller", color=cq.Color(0.8, 0.8, 0.8))
    z_turret = z0 + b.plate_t - 4 + wb + 2
    asm.add(make_turret(b).translate((x, 0, z_turret)), name="turret", color=cq.Color(0.85, 0.72, 0.1))
    z_top = z_turret + b.turret_t
    asm.add(make_shoulder_bracket(b, p2).translate((x, 0, z_top)), name="shoulder_bracket",
            color=cq.Color(0.85, 0.3, 0.3))
    # 가스 스프링 베이스 클레비스: 팔 좌표 gs_base (J2 축 기준), 팔 가스 스프링 평면
    bx, bz = p2.gs_base
    asm.add(make_gs_clevis(b, b.shoulder_rise + bz).translate((x + bx, gas_spring_y(p2), z_top)),
            name="gs_clevis", color=cq.Color(0.4, 0.4, 0.45))
    return asm, z_top + b.shoulder_rise


# 감속기 단독 조립의 임시 부품과, J1 에서 마운트판이 대신하는 어댑터 (arm_assembly.JOINT_PLACEHOLDERS 와 같은 뜻)
J1_DRIVE_SKIP = ("adapter", "upper_arm_plate", "gas_spring")


def _add_j1_drive(asm: cq.Assembly, b: BaseJointParams, p: SuspensionParams) -> None:
    """J1 사이클로이드 구동부: 감속기 (shoulder_joint.build, Z 그대로 = 출력 위) + 마운트판 + 스탠드오프 + 출력축."""
    p1 = j1_params()
    z = j1_drive_z(b, p, p1)
    x = b.x_mount
    red, _ = build_cycloid(p1)
    for ch in red.children:
        if ch.name in J1_DRIVE_SKIP:
            continue
        obj = ch.obj if isinstance(ch.obj, cq.Workplane) else cq.Workplane().add(ch.obj)
        asm.add(obj.translate((x, 0, z["mount_bottom"])), name=f"j1_{ch.name}", color=ch.color)
    asm.add(make_j1_mount(b, p1).translate((x, 0, z["mount_bottom"])), name="j1_mount",
            color=cq.Color(0.6, 0.6, 0.62))
    asm.add(make_j1_standoffs(b, z["crossmember_bottom"] - z["mount_top"]).translate((x, 0, z["mount_top"])),
            name="j1_standoffs", color=cq.Color(0.5, 0.5, 0.55))
    asm.add(make_j1_output_shaft(b, p1, z["hub_bottom"] - z["cap_top"]).translate((x, 0, z["cap_top"])),
            name="j1_output_shaft", color=cq.Color(0.2, 0.5, 0.85))


def gas_spring_home(p2: ShoulderParams, origin: Tuple[float, float, float]) -> cq.Workplane:
    """수평 자세 가스 스프링: 베이스 앵커 → 상완 앵커, 팔 좌표 origin(J2 축) 기준."""
    (bx, bz), (ax, az) = p2.gs_base, gas_spring_arm_anchor(p2, 0.0)
    L = math.hypot(ax - bx, az - bz)
    elev = math.degrees(math.atan2(az - bz, ax - bx))
    # +Y 축 회전은 +X 를 −Z 로 보내므로 들어 올리려면 음의 각
    ox, oy, oz = origin
    return (make_gas_spring(L, p2.gs_spec).rotate((0, 0, 0), (0, 1, 0), -elev)
            .translate((ox + bx, oy + gas_spring_y(p2), oz + bz)))


PHASES = (1, 2)


def build_phase1(theta_left: float = 0.0, with_enclosure: bool = False,
                 slide: float = None) -> Tuple[cq.Assembly, Dict[str, float]]:
    """1차 (2026-11-19 범위 변경: 제초·운반·순찰) 전체 조립: 구동체 + 적재대 (받침 크로스멤버 2 + 판·테·고리) + 예초 장치.

    J1·팔·가스 스프링·J1 커버·팔 커버는 없다 (2차 보관, build_full_robot(phase=2)). 예초 장치는 weeder.P (오른쪽, X 350),
    slide = 헤드 중심의 차체 옆면 거리 (기본 slide_max).
    """
    from orchard_rover import weeder as wd
    p = SuspensionParams()
    full = cq.Assembly(name="orchard_robot")
    full.add(build_rover(p, theta_left), name="rover")
    deck = cq.Assembly(name="deck")
    for m in deck_crossmembers(p):
        deck.add(make_profile(m.length, m.axis).translate(m.center), name=m.name, color=cq.Color(0.55, 0.55, 0.58))
    for n, s in wd.build_deck_cad().items():
        deck.add(s, name=n, color=cq.Color(0.75, 0.78, 0.8) if n != "deck_tie_rings" else cq.Color(0.9, 0.6, 0.1))
    full.add(deck, name="deck")
    wa = cq.Assembly(name="weeder")
    for n, s in wd.build_cad(wd.P, slide).items():
        col = (cq.Color(0.95, 0.45, 0.05) if n in ("weeder_head", "weeder_guard", "weeder_line")
               else cq.Color(0.3, 0.3, 0.32) if n in ("weeder_rail", "weeder_slide_motor", "weeder_head_driver")
               else cq.Color(0.6, 0.6, 0.62))
        wa.add(s, name=n, color=col)
    full.add(wa, name="weeder")
    if with_enclosure:
        from orchard_rover.enclosure import add_to_assembly
        add_to_assembly(full, 0.0, 0.0, phase=1)
    info = {"phase": 1, "z_rail_top": z_rail_top(p), "deck_top_z": wd.Z_TOP_RAIL_TOP + wd.DECK_T,
            "weeder_mount_x": wd.P.mount_x, "weeder_side": wd.P.side,
            "head_y": wd.P.side * wd.mount_layout(wd.P, slide)["head_y"]}
    return full, info


def build_full_robot(theta_left: float = 0.0, with_enclosure: bool = False,
                     phase: int = 1) -> Tuple[cq.Assembly, Dict[str, float]]:
    """전체 조립. phase 1 (기본, 2026-11-19 범위 변경) = 구동체 + 적재대 + 예초 장치 (build_phase1),
    phase 2 (2차 보관, 전정) = 구동체 + J1 + 팔 + 가스 스프링.

    with_enclosure: 제어함·배터리·받침·버튼·경광등 (F11) 과 (2차) 관절 커버 (I2) 를 더한다 (enclosure.add_to_assembly).
    내보내는 STEP (export) 은 True 다. 기본값 False 는 BOM CAD 대조 (bom.cad_leaf_keys, K4) 가 배치 부품 BOM 줄이
    생기기 전까지 쓰는 범위다 (2026-11-07, 통합 때 BOM 줄을 더하고 기본값을 True 로 바꾼다).
    """
    if phase == 1:
        return build_phase1(theta_left, with_enclosure)
    if phase != 2:
        raise ValueError(f"phase 는 1 또는 2: {phase}")
    p = SuspensionParams()
    b = BaseJointParams()
    p2 = ShoulderParams()
    rover = build_rover(p, theta_left)
    j1, z_j2 = build_j1(b, p, p2)
    arm = build_arm(j2_adapter=False)      # J1 브라켓이 J2 어댑터 자리를 대신
    full = cq.Assembly(name="orchard_robot")
    full.add(rover, name="rover")
    full.add(j1, name="J1")
    # 팔 좌표계 원점(J2 축) → 구동체 (x_mount, 0, z_j2)
    full.add(arm, name="arm", loc=cq.Location(cq.Vector(b.x_mount, 0, z_j2)))
    full.add(gas_spring_home(p2, (b.x_mount, 0.0, z_j2)), name="gas_spring", color=cq.Color(0.2, 0.7, 0.3))
    if with_enclosure:
        from orchard_rover.enclosure import add_to_assembly
        add_to_assembly(full, b.x_mount, z_j2, phase=2)
    info = {"phase": 2, "z_j2_axis": z_j2, "z_rail_top": z_rail_top(p), "x_mount": b.x_mount,
            "tip_x_home": b.x_mount + 950.0, "tip_z_home": z_j2}
    return full, info


def export(out: Path) -> Dict[str, float]:
    """1차 전체 조립 STEP·그림 (orchard_robot_full.*, robot_*.svg/png) 과 절단 목록, 2차 (팔) 조립 STEP
    (orchard_robot_phase2.step, 2차 보관본) 을 쓴다."""
    out.mkdir(parents=True, exist_ok=True)
    full2, _ = build_full_robot(0.0, with_enclosure=True, phase=2)
    full2.save(str(out / "orchard_robot_phase2.step"))
    full, info = build_full_robot(0.0, with_enclosure=True, phase=1)
    full.save(str(out / "orchard_robot_full.step"))
    (out / "frame_cut_list.txt").write_text(frame_cut_list(BaseJointParams(), SuspensionParams(), phase=1),
                                            encoding="utf-8")
    comp = cq.Workplane().add(full.toCompound())
    views = {"iso": (1, -1.2, 0.8), "side": (0, -1, 0), "front": (1, 0, 0)}
    for n, d in views.items():
        cq.exporters.export(comp, str(out / f"robot_{n}.svg"),
                            opt={"width": 1600, "height": 1000, "projectionDir": d,
                                 "showHidden": False, "strokeWidth": 0.5})
    try:
        import cairosvg
        from PIL import Image, ImageOps
        for n in views:
            svg, png = out / f"robot_{n}.svg", out / f"robot_{n}.png"
            cairosvg.svg2png(url=str(svg), write_to=str(png), output_width=1600, background_color="white")
            img = ImageOps.flip(Image.open(png))
            if n == "side":
                img = img.transpose(Image.Transpose.TRANSPOSE)
            elif n == "front":
                img = img.transpose(Image.Transpose.TRANSVERSE)
            img.save(png)
    except ImportError:
        pass
    return info


if __name__ == "__main__":
    for k, v in export(Path(__file__).resolve().parents[1] / "output" / "robot").items():
        print(f"{k:14s}: {v:8.1f}")
