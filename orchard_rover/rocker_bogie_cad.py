"""Rocker-Bogie 서스펜션 CadQuery 모델 생성기.

생성물 (output/ 디렉터리):
    parts/*.step        : 개별 부품 STEP
    rocker_bogie_assembly.step / .stl : 전체 조립체 (프레임 참조 포함)
    dxf/rocker_plate.dxf, dxf/bogie_plate.dxf, dxf/bogie_outer_plate.dxf, dxf/front_fork.dxf, dxf/rocker_box_plate.dxf,
    dxf/diff_bar.dxf :
        워터젯/레이저 가공용 2D 외형 (휠축 베어링 하우징 자리·어댑터 링 볼트·스윙 멈춤 핀 구멍·원호 홈 포함)
        (베어링 보스 없음 — MISUMI BGRBB 홀더를 판 구멍에 끼우고 볼트 체결)
    rocker_bogie_iso.svg / .png, _side.svg : 검토용 투영 뷰

좌표계: X 전방, Y 좌측, Z 상방 (지면 Z=0). 모든 치수 mm.

사용법:
    python rocker_bogie_cad.py [--pose THETA_LEFT_DEG]
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import cadquery as cq
import numpy as np

from orchard_rover.rocker_bogie_params import (BEARING_HOLDERS, BEARINGS, BOGIE_BEARING, ROCKER_TRB, WHEEL_BEARING, WHEELS,
                                               SuspensionParams)

Point2 = Tuple[float, float]

# 조립체 색상 (검토 편의)
COLORS: Dict[str, cq.Color] = {
    "frame": cq.Color(0.55, 0.55, 0.58),
    "rocker": cq.Color(0.85, 0.25, 0.25),
    "bogie": cq.Color(0.95, 0.55, 0.15),
    "wheel": cq.Color(0.15, 0.15, 0.15),
    "pivot": cq.Color(0.85, 0.72, 0.1),
    "diff": cq.Color(0.1, 0.5, 0.85),
    "link": cq.Color(0.2, 0.75, 0.3),
    "drive": cq.Color(0.3, 0.3, 0.38),
}


# ---------------------------------------------------------------------------
# 2D 플레이트 유틸리티 (XZ 평면 작업, 두께는 -Y 방향으로 압출)
# ---------------------------------------------------------------------------
def _bar(wp: cq.Workplane, a: Point2, b: Point2, w: float) -> cq.Workplane:
    """두 점 a→b 를 잇는 폭 w 의 둥근 막대(슬롯) 2D 스케치를 추가한다."""
    mx, mz = 0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    # slot2D 의 length 는 양 끝 반원을 포함한 전체 길이
    return wp.center(mx, mz).slot2D(length + w, w, ang).center(-mx, -mz)


def _plate_from_bars(segments, w: float, t: float, bosses) -> cq.Workplane:
    """여러 막대 세그먼트와 원형 보스를 합쳐 두께 t 의 플레이트를 만든다.

    Args:
        segments: [(a, b), ...] 측면도 좌표 쌍.
        w: 막대 폭.
        t: 플레이트 두께 (Y 방향, 0 → -t 로 압출).
        bosses: [(center, diameter), ...] 조인트 보강 원판.
    """
    solid = None
    for a, b in segments:
        part = _bar(cq.Workplane("XZ"), a, b, w).extrude(t)
        solid = part if solid is None else solid.union(part)
    for c, d in bosses:
        part = cq.Workplane("XZ").center(*c).circle(d / 2).extrude(t)
        solid = solid.union(part)
    return solid.clean()


def _hole(solid: cq.Workplane, c: Point2, d: float, depth: float = 500.0) -> cq.Workplane:
    """XZ 평면상 점 c 에 Y 방향 관통 구멍(지름 d)을 뚫는다."""
    cutter = (cq.Workplane("XZ").center(*c).circle(d / 2)
              .extrude(depth, both=True))
    return solid.cut(cutter)


def _place_y(solid: cq.Workplane, y_in: float, t: float) -> cq.Workplane:
    """XZ 에서 -Y 로 압출된 솔리드를 Y 구간 [y_in, y_in + t] 로 이동한다."""
    return solid.translate((0, y_in + t, 0))


def holder_bolt_points(hold: Dict[str, float]) -> List[Point2]:
    """BGRBB 플랜지 볼트 4 홀 (P.C.D., 45° 배치 — 막대 방향과 어긋나게) 의 홀더 중심 기준 좌표."""
    r = hold["pcd"] / 2
    return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]


def wheel_seat_bolt_points(p: SuspensionParams) -> List[Point2]:
    """휠축 베어링 하우징·어댑터 링 볼트 M5 ×4 (P.C.D. wb_bolt_pcd, 45° 배치) 의 휠축 기준 좌표."""
    return holder_bolt_points({"pcd": p.wb_bolt_pcd})


def _wheel_seat(plate: cq.Workplane, c: Point2, p: SuspensionParams, tapped: bool) -> cq.Workplane:
    """휠축 베어링 하우징 자리: 몸통 끼움 구멍 Ø wb_body_d (H7) + M5 ×4 (탭 Ø4.2 또는 관통 Ø5.5).

    포크·보기 외측 판은 탭 (하우징 볼트), 보기 판은 관통 (하우징 플랜지 → 판 → 어댑터 링 관통 볼트).
    """
    plate = _hole(plate, c, p.wb_body_d)
    for dx, dz in wheel_seat_bolt_points(p):
        plate = _hole(plate, (c[0] + dx, c[1] + dz), 4.2 if tapped else 5.5)
    return plate


def _ring_seat(plate: cq.Workplane, c: Point2, p: SuspensionParams) -> cq.Workplane:
    """로커 판 전방 휠 자리: 휠축 통과 구멍 Ø(축 + 2) + 어댑터 링 M5 ×4 관통 (Ø5.5, 판 바깥 면에서 링 탭으로)."""
    plate = _hole(plate, c, p.wheel_shaft_d + 2.0)
    for dx, dz in wheel_seat_bolt_points(p):
        plate = _hole(plate, (c[0] + dx, c[1] + dz), 5.5)
    return plate


def bogie_stop_pin_point(p: SuspensionParams) -> Point2:
    """보기 멈춤 핀 (보기 판 압입) 의 XZ, 평지 자세: B 에서 stop_pin_r_bogie, 방위 stop_pin_ang_bogie."""
    bx, bz = p.side_points()["B"]
    a = math.radians(p.stop_pin_ang_bogie)
    return (bx + p.stop_pin_r_bogie * math.cos(a), bz + p.stop_pin_r_bogie * math.sin(a))


def _bogie_stop_slot(plate: cq.Workplane, p: SuspensionParams, depth: float = 500.0) -> cq.Workplane:
    """로커 판의 보기 멈춤 원호 홈: B 중심 반지름 r, 폭 = 핀 + 1. 핀이 보기 −down ~ +up 에서 홈 끝에 닿는다.

    홈 끝 원의 중심은 접촉 각에서 간극 0.5 만큼 안쪽 (핀이 정확히 멈춤 각에서 닿음).
    """
    bx, bz = p.side_points()["B"]
    r, c = p.stop_pin_r_bogie, 0.5
    half_w = p.swing_pin_d / 2 + c
    da = math.degrees(c / r)
    a0 = p.stop_pin_ang_bogie - p.bogie_stop_down_deg + da
    a1 = p.stop_pin_ang_bogie + p.bogie_stop_up_deg - da
    ring = (cq.Workplane("XZ").center(bx, bz).circle(r + half_w).circle(r - half_w).extrude(depth, both=True))
    wedge_pts = [(bx, bz)] + [(bx + 2 * r * math.cos(math.radians(a)), bz + 2 * r * math.sin(math.radians(a)))
                              for a in np.linspace(a0, a1, 9)]
    wedge = cq.Workplane("XZ").polyline(wedge_pts).close().extrude(depth, both=True)
    slot = ring.intersect(wedge)
    for a in (a0, a1):
        slot = slot.union(cq.Workplane("XZ").center(bx + r * math.cos(math.radians(a)), bz + r * math.sin(math.radians(a)))
                          .circle(half_w).extrude(depth, both=True))
    return plate.cut(slot)


def _holder_seat(plate: cq.Workplane, c: Point2, hold: Dict[str, float]) -> cq.Workplane:
    """베어링 홀더 자리: 몸통 끼움 구멍 D (H7) + 플랜지 볼트 탭 4 (판 쪽 나사)."""
    plate = _hole(plate, c, hold["D"])
    for dx, dz in holder_bolt_points(hold):
        plate = _hole(plate, (c[0] + dx, c[1] + dz), hold["tap"])
    return plate


# ---------------------------------------------------------------------------
# 개별 부품
# ---------------------------------------------------------------------------
def make_rocker_plate(p: SuspensionParams) -> cq.Workplane:
    """로커 플레이트 (Al 6061-T6, 두께 plate_t).

    P(차체 피벗) 에서 F(전방 휠), B(보기 피벗), U(차동 링크) 로 뻗는 3-암 플레이트.
    P 에는 테이퍼 롤러 베어링 32005X 컵 압입 구멍 Ø47 (P2, 2026-11-08), F 에는 휠축 통과 구멍 + 구동 유닛 어댑터 링
    M5 ×4 (판 안쪽 면에 링), B 에는 보기 축 Ø20 압입 구멍 (모델은 축과 같은 지름: 겹침 없이 접촉, 가공은 N7 / h6 상당).
    스윙 멈춤: P 둘레 로커 멈춤 핀 Ø10 압입 구멍 ×2, B 둘레 보기 멈춤 원호 홈.
    두 판 상자 스탠드오프 M10: 전방 암 3 + 포크 2 + 후방 암 2 (P2). 단일 두께 판 (워터젯 + 구멍 가공).
    """
    pts = p.side_points()
    w, t, wl = p.arm_w, p.plate_t, p.link_w
    hold = BEARING_HOLDERS[p.rocker_journal_d]
    # 전방 암 폭 arm_w (면외 굽힘, C5), 후방·상방 암 link_w. P 보스는 이전 홀더 자리 크기 (Ø83) 그대로
    plate = _plate_from_bars([(pts["P"], pts["F"])], w, t, [(pts["P"], hold["H"] + 6), (pts["F"], w)])
    plate = plate.union(_plate_from_bars([(pts["P"], pts["B"]), (pts["P"], pts["U"])], wl, t,
                                         [(pts["B"], wl), (pts["U"], wl)])).clean()
    plate = _hole(plate, pts["P"], ROCKER_TRB["od"])     # 32005X 컵 (판 안쪽으로 3 돌출)
    plate = _ring_seat(plate, pts["F"], p)              # 휠축 통과 + 어댑터 링 볼트
    plate = _hole(plate, pts["B"], p.bogie_shaft_d)     # 보기 축 압입 (공칭 같은 지름)
    for sp in box_rear_standoff_points(p):              # 후방 암 상자 스탠드오프 M10 ×2 (P2)
        plate = _hole(plate, sp, 10.2)
    plate = _hole(plate, pts["U"], 8.2)                 # 로드엔드 M8 볼트
    for sp in fork_standoff_points(p):                  # 포크 스탠드오프 M10 ×2
        plate = _hole(plate, sp, 10.2)
    for sp in p.rocker_stop_pin_points():               # 로커 멈춤 핀 Ø10 압입 (모델은 핀과 같은 지름)
        plate = _hole(plate, sp, p.swing_pin_d)
    plate = _bogie_stop_slot(plate, p)
    # 경량화 홀 (전방 암)
    px, pz = pts["P"]
    fx, fz = pts["F"]
    for s in p.rocker_lighten_s:
        c = (px + s * (fx - px), pz + s * (fz - pz))
        plate = _hole(plate, c, w * 0.45)
    if p.rocker_box:                                    # 두 판 상자 스탠드오프 M10 ×3 (M1)
        for sp in box_standoff_points(p):
            plate = _hole(plate, sp, 10.2)
    # 경량화 포켓 (R1): 상방 암·후방 암만 (전방 암은 면외 FEA 판정 단면이라 제외)
    for a, b, span, n in ((pts["P"], pts["U"], p.rocker_up_pocket, p.rocker_up_pocket_n),
                          (pts["P"], pts["B"], p.rocker_rear_pocket, p.rocker_rear_pocket_n)):
        plate = _arm_pockets(plate, a, b, wl - 2 * p.pocket_web, span, n, p.pocket_rib)
    # 전방 암 포켓 (R15, 2026-11-14, 잠정): P2 뒤 rocker_out 여유로 구간마다 1 개
    for span in p.rocker_front_pocket:
        plate = _arm_pockets(plate, pts["P"], pts["F"], w - 2 * p.rocker_front_pocket_web, span, 1, p.pocket_rib)
    return plate


def _arm_pockets(plate: cq.Workplane, a: Point2, b: Point2, width: float, span: Tuple[float, float], n: int,
                 rib: float, width_end: float = None, end_r: float = 0.0) -> cq.Workplane:
    """암 a→b 중심선 위 관통 포켓 n 개 (폭 width, a 에서 span[0] ~ span[1] 구간을 리브 rib 로 나눔, 끝은 반원).

    width_end 를 주면 a 쪽 끝 폭 width → b 쪽 끝 폭 width_end 로 넓어지는 테이퍼 포켓, end_r > 0 이면 b 쪽 끝을 모서리
    r end_r 사각 끝으로 (R2 확대 2026-11-13: 굽힘 모멘트가 큰 a (피벗) 쪽은 반원 끝 그대로, 작은 휠 쪽만 넓게 판다).
    워터젯 단일 두께 판 그대로 (R1·R2, 2026-11-08, 잠정). width ≤ 0 이면 포켓 없음.
    """
    if width <= 0 or n <= 0:
        return plate
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    ux, uz = (b[0] - a[0]) / length, (b[1] - a[1]) / length
    seg = (span[1] - span[0] - (n - 1) * rib) / n
    for k in range(n):
        s0 = span[0] + k * (seg + rib)
        if (width_end and width_end != width) or end_r > 0:
            cutter = _tapered_slot(a, (ux, uz), s0, s0 + seg, width / 2, (width_end or width) / 2, end_r)
        else:
            p0 = (a[0] + ux * (s0 + width / 2), a[1] + uz * (s0 + width / 2))
            p1 = (a[0] + ux * (s0 + seg - width / 2), a[1] + uz * (s0 + seg - width / 2))
            cutter = _bar(cq.Workplane("XZ"), p0, p1, width).extrude(500.0, both=True)
        plate = plate.cut(cutter)
    return plate


def _tapered_slot(a: Point2, u: Point2, s0: float, s1: float, r0: float, r1: float, rc: float = 0.0) -> cq.Workplane:
    """a 에서 u 방향 s0 ~ s1 구간을 덮는 테이퍼 포켓 관통 절삭체.

    a 쪽 끝은 반지름 r0 반원, b 쪽 끝은 반폭 r1. rc (0 < rc < r1) 를 주면 b 쪽 끝이 모서리 r rc 인 사각 끝 (반폭 r1),
    아니면 반지름 r1 반원. 모양은 끝 원들의 볼록 껍질이라 오목 모서리가 없다.
    """
    ux, uz = u
    nx, nz = -uz, ux
    rc = rc if 0 < rc < r1 else r1
    c0 = (a[0] + ux * (s0 + r0), a[1] + uz * (s0 + r0))
    ends = [(a[0] + ux * (s1 - rc) + sg * nx * (r1 - rc), a[1] + uz * (s1 - rc) + sg * nz * (r1 - rc)) for sg in (1, -1)]

    def tangent(cb, sg):
        dx, dz = cb[0] - c0[0], cb[1] - c0[1]
        dist = math.hypot(dx, dz)
        dx, dz = dx / dist, dz / dist
        ct = (r0 - rc) / dist
        st = math.sqrt(1.0 - ct * ct)
        return dx * ct - sg * dz * st, dz * ct + sg * dx * st

    (ex, ez), (fx, fz) = tangent(ends[0], 1), tangent(ends[1], -1)
    quad = [(c0[0] + r0 * ex, c0[1] + r0 * ez), (ends[0][0] + rc * ex, ends[0][1] + rc * ez),
            (ends[0][0] + rc * ux, ends[0][1] + rc * uz), (ends[1][0] + rc * ux, ends[1][1] + rc * uz),
            (ends[1][0] + rc * fx, ends[1][1] + rc * fz), (c0[0] + r0 * fx, c0[1] + r0 * fz)]
    if rc >= r1:                              # 반원 끝: 두 끝 원이 같은 원
        quad, ends = quad[:2] + quad[4:], ends[:1]
    wp = cq.Workplane("XZ")
    cut = wp.polyline(quad).close().extrude(500.0, both=True)
    for c, r in [(c0, r0)] + [(e, rc) for e in ends]:
        cut = cut.union(wp.center(*c).circle(r).extrude(500.0, both=True))
    return cut


def box_standoff_points(p: SuspensionParams) -> List[Point2]:
    """두 판 상자 스탠드오프 (XZ): P 에서 P→F 중심선을 따라 box_standoff_s (M1)."""
    pts = p.side_points()
    (px, pz), (fx, fz) = pts["P"], pts["F"]
    length = math.hypot(fx - px, fz - pz)
    return [(px + (fx - px) * s / length, pz + (fz - pz) * s / length) for s in p.box_standoff_s]


def box_rear_standoff_points(p: SuspensionParams) -> List[Point2]:
    """후방 암 상자 스탠드오프 (XZ, P2): P 에서 P→B 중심선을 따라 box_rear_standoff_s. 보기 판 ±15° 스윙 영역 밖."""
    pts = p.side_points()
    (px, pz), (bx, bz) = pts["P"], pts["B"]
    length = math.hypot(bx - px, bz - pz)
    return [(px + (bx - px) * s / length, pz + (bz - pz) * s / length) for s in p.box_rear_standoff_s]


def make_rocker_box_plate(p: SuspensionParams) -> cq.Workplane:
    """두 판 상자의 바깥 판 (Al 6061-T6 12t, Y = 내측 포크 자리) — M1 (전방 암) + P2 (후방 암, 2026-11-08), 잠정.

    전방: P 까지 늘린 내측 포크 (폭 box_w), F 에 휠축 베어링 하우징 자리 (보스 Ø90, Ø60 + M5 탭 ×4), S 에 포크 스탠드오프
    M10 ×2 (보스 Ø100), P→F 중심선 위 상자 스탠드오프 M10 ×3.
    P: 보스 Ø box_p_boss_d, 32005X 컵 압입 Ø47 (판 안쪽으로 3 돌출).
    후방 (P2): P→B 암 (폭 box_rear_w), 후방 상자 스탠드오프 M10 ×2, B 보스 Ø box_b_boss_d 에 보기 축 Ø20 압입 (로커 판과
    양쪽 고정). XZ 압출(+plate_t)은 −Y 방향 (_place_y 로 y_inner_fork_in 에).
    """
    pts = p.side_points()
    s = fork_standoff_point(p)
    plate = _plate_from_bars([(pts["F"], pts["P"])], p.box_w, p.plate_t,
                             [(pts["F"], p.wheel_seat_boss_d), (s, p.fork_s_boss_d), (pts["P"], p.box_p_boss_d)])
    plate = plate.union(_plate_from_bars([(pts["P"], pts["B"])], p.box_rear_w, p.plate_t,
                                         [(pts["B"], p.box_b_boss_d)])).clean()
    plate = _wheel_seat(plate, pts["F"], p, tapped=True)
    for sp in fork_standoff_points(p) + box_standoff_points(p) + box_rear_standoff_points(p):
        plate = _hole(plate, sp, 10.2)
    plate = _hole(plate, pts["B"], p.bogie_shaft_d)
    for span in p.box_pocket:                           # 전방 암 포켓 (R15, 2026-11-14, 잠정)
        plate = _arm_pockets(plate, pts["P"], pts["F"], p.box_w - 2 * p.box_pocket_web, span, 1, p.pocket_rib)
    return _hole(plate, pts["P"], ROCKER_TRB["od"])


def make_bogie_plate(p: SuspensionParams) -> cq.Workplane:
    """보기 플레이트 — B(피벗) 에서 M(중간 휠), R(후방 휠) 로 뻗는 V자 플레이트.

    B 에는 보기 안쪽 베어링 6004ZZ 압입 구멍 Ø42 (P2, 2026-11-08: 판 안쪽으로 2 돌출, 바깥 베어링은 보기 외측 판).
    cad_drive_unit: M·R 에 휠축 베어링 하우징 자리 (Ø60 + 관통 M5 ×4, 어댑터 링까지 관통 볼트, 보스 Ø90),
    외측 판 스탠드오프 M10 구멍 ×2, 보기 멈춤 핀 Ø10 압입 구멍. 아니면 SFJ20 아이들러 축 구멍 + SHF20 홀더 M6 탭.
    """
    pts = p.side_points()
    w, t = p.link_w, p.bogie_plate_t
    segs = [(pts["B"], pts["M"]), (pts["B"], pts["R"])]
    seat = p.wheel_seat_boss_d if p.cad_drive_unit else w
    bosses = [(pts["B"], BEARING_HOLDERS[12]["H"] + 6), (pts["M"], seat), (pts["R"], seat)]
    plate = _plate_from_bars(segs, w, t, bosses)
    plate = _hole(plate, pts["B"], BOGIE_BEARING["od"])  # 6004ZZ
    for key in ("M", "R"):
        x, z = pts[key]
        if p.cad_drive_unit:
            plate = _wheel_seat(plate, (x, z), p, tapped=False)
            continue
        plate = _hole(plate, (x, z), p.axle_d + 0.05)              # SFJ20 (SHF20 홀더가 클램프)
        for dz in (-p.shf_hole_pitch / 2, p.shf_hole_pitch / 2):   # 홀더 볼트 M6 탭 (드릴 Ø5.0, 세로 줄)
            plate = _hole(plate, (x, z + dz), 5.0)
    if p.cad_drive_unit:
        for sp in p.bogie_standoff_points():
            plate = _hole(plate, sp, 10.2)
        plate = _hole(plate, bogie_stop_pin_point(p), p.swing_pin_d)   # 보기 멈춤 핀 압입
    for key in ("M", "R"):                               # 경량화 포켓 (R2, 11-13 확대), 중간 쪽은 스탠드오프 r 90 뒤로 (P2)
        plate = _arm_pockets(plate, pts["B"], pts[key], w - 2 * p.bogie_pocket_web, _bogie_pocket(p, key), 1,
                             p.pocket_rib, w - 2 * p.bogie_pocket_web_end, p.bogie_pocket_end_r)
    return _bogie_m_hole(plate, p)


def _bogie_pocket(p: SuspensionParams, key: str, outer: bool = False) -> Tuple[float, float]:
    s0, s1 = p.bogie_pocket_m if key == "M" else p.bogie_pocket
    return (s0, min(s1, p.bogie_outer_pocket_end)) if outer and p.bogie_outer_pocket_end > 0 else (s0, s1)


def _bogie_m_hole(plate: cq.Workplane, p: SuspensionParams) -> cq.Workplane:
    """B→M 암의 B ~ 중간 쪽 스탠드오프 사이 경량화 구멍 (R2 확대, 2026-11-13). bogie_m_hole = (B 에서 거리, 지름)."""
    s, dia = p.bogie_m_hole
    if dia <= 0:
        return plate
    pts = p.side_points()
    (bx, bz), (mx, mz) = pts["B"], pts["M"]
    length = math.hypot(mx - bx, mz - bz)
    return _hole(plate, (bx + (mx - bx) * s / length, bz + (mz - bz) * s / length), dia)


def make_bogie_outer_plate(p: SuspensionParams) -> cq.Workplane:
    """보기 외측 판 (6WD) — 보기 판과 같은 V 외형, 휠 바깥 (외측 포크 자리) 에서 휠축 바깥 베어링 M·R 을 받친다.

    B 에는 보스 Ø bogie_outer_boss_d + 보기 바깥 베어링 6004ZZ 압입 구멍 Ø42 (P2, 2026-11-08: 보기 축이 여기까지 와서
    보기가 두 베어링 간격 124 로 축에 얹힌다). 스탠드오프 M10 ×2 로 보기 판에 체결.
    팔 폭 bogie_outer_w (하중이 작아 보기 판보다 좁게), 휠 자리는 Ø wheel_seat_boss_d 보스에 하우징 Ø60 + M5 탭 ×4.
    """
    pts = p.side_points()
    plate = _plate_from_bars([(pts["B"], pts["M"]), (pts["B"], pts["R"])], p.bogie_outer_w, p.bogie_plate_t,
                             [(pts["M"], p.wheel_seat_boss_d), (pts["R"], p.wheel_seat_boss_d),
                              (pts["B"], p.bogie_outer_boss_d)])
    for key in ("M", "R"):
        plate = _wheel_seat(plate, pts[key], p, tapped=True)
    for sp in p.bogie_standoff_points():
        plate = _hole(plate, sp, 10.2)
    plate = _hole(plate, pts["B"], BOGIE_BEARING["od"])
    for key in ("M", "R"):                               # 경량화 포켓 (R2)
        plate = _arm_pockets(plate, pts["B"], pts[key], p.bogie_outer_w - 2 * p.bogie_outer_pocket_web,
                             _bogie_pocket(p, key, outer=True), 1, p.pocket_rib,
                             p.bogie_outer_w - 2 * p.bogie_outer_pocket_web_end, p.bogie_outer_pocket_end_r)
    return _bogie_m_hole(plate, p)


def make_seat_spacer(p: SuspensionParams) -> cq.Workplane:
    """보기 판·보기 외측 판 휠 자리 스페이서 (R3, Al, 두께 bogie_plate_spacer_t): 판 12 → 10 t 에서 Y 적층을 지킨다.

    Ø wb_flange_d / 구멍 Ø wb_body_d (하우징 몸통 통과) + M5 ×4 관통. +Y 방향 0 → 두께.
    """
    sp = cq.Workplane("XZ").circle(p.wb_flange_d / 2).circle(p.wb_body_d / 2).extrude(-p.bogie_plate_spacer_t)
    return sp.cut(cq.Workplane("XZ").pushPoints(wheel_seat_bolt_points(p)).circle(2.75)
                  .extrude(p.bogie_plate_spacer_t + 2, both=True))


def make_pivot_block(p: SuspensionParams, bore: float = None) -> cq.Workplane:
    """로커 피벗 서포트 — MISUMI SHF20 플랜지형 샤프트 홀더 (주조품, 단순화 형상).

    L60 × t8 플랜지 + 보스 (축방향 전체 T20), 볼트 홀 Ø7 ×2 (간격 48, X 방향, 축 중심 높이)
    → HFS5-4040 측면 하단 레일 외측면의 아래 홈(Z 300)에 M5 + 와셔 + HNTT5-5 ×2 로 체결.
    Ø20 축은 M5 클램프 스크류로 고정 (축 고정, 로커가 베어링으로 회전).
    """
    t, boss, w, pitch = p.shf_flange_t, p.shf_boss_len, p.shf_flange_w, p.shf_hole_pitch
    h, r_hub = p.shf_flange_h, p.shf_boss_d / 2
    flange = (cq.Workplane("XZ").rect(w, h).extrude(-t)       # Y 0→+t
              .edges("|Y").fillet(8))
    hub = cq.Workplane("XZ").circle(r_hub).extrude(-(t + boss))
    blk = flange.union(hub)
    bore = p.rocker_shaft_d if bore is None else bore
    blk = blk.cut(cq.Workplane("XZ").circle(bore / 2 + 0.01).extrude(t + boss + 2, both=True))
    blk = blk.cut(cq.Workplane("XZ").pushPoints([(-pitch / 2, 0), (pitch / 2, 0)])
                  .circle(p.shf_hole_d / 2).extrude(t + boss + 2, both=True))
    # 클램프 슬릿 (하단, 폭 2) — 축 구멍부터 보스 밖까지
    slit = (cq.Workplane("XZ").center(0, -(bore / 2 + r_hub) / 2)
            .rect(2, r_hub - bore / 2 + 2).extrude(-(t + boss)))
    return blk.cut(slit)


def make_pivot_clamp(p: SuspensionParams) -> cq.Workplane:
    """로커 피벗 클램프 (P2, 2026-11-08, 잠정) — 7075-T651 밀링. 좌표: P 원점, Y 0 = 하단 레일 바깥 면, +Y 바깥.

    레일을 아래에서 감싸는 J 단면 (X 길이 2 × pivot_clamp_x):
      웹 안쪽 층 Y 0 → pivot_web_in_t, Z pivot_clamp_z_bot → 레일 윗면 (레일 바깥 면에 닿음, 윗 랜드가 롤 모멘트 접촉)
      웹 바깥 층 Y pivot_web_in_t → pivot_web_t, Z stop_z_low → 레일 윗면 + 축 보스 Ø pivot_boss_d
        (아랫면 Z stop_z_low 가 로커 멈춤 핀 ±14° 의 멈춤 면, 이전 스토퍼 블록과 같은 높이)
      받침 Y −(레일 폭 + 립) → 0, Z 받침 아랫면 → 레일 아랫면 (레일이 얹힘: 수직력)
      립 Y −(레일 폭 + pivot_lip_y) → −레일 폭, 받침 위 pivot_lip_h (레일 안쪽 면 아랫 랜드: 롤 모멘트 짝힘·바깥 횡력)
    구멍: 축 머리 Ø spindle_head_d (안쪽 층) + 뿌리 Ø spindle_root_d (바깥 층) 압입, M5 ×8 (홈 Z 0·+20 × X ±pivot_tnut_x,
    바깥 면 카운터보어), 평행 핀 Ø5 ×2 (레일 가운데 리브 Z +10, X ±stop_pin_x).
    """
    hx = p.pivot_clamp_x
    rail = p.frame_profile
    z_top = p.z_frame_low_rail + rail / 2 - p.z_rocker_pivot          # 레일 윗면 (+30)
    z_rb = p.z_frame_low_rail - rail / 2 - p.z_rocker_pivot           # 레일 아랫면 (−10)
    t_in, t_w = p.pivot_web_in_t, p.pivot_web_t

    def box(x0, x1, y0, y1, z0, z1):
        return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

    body = box(-hx, hx, 0.0, t_in, p.pivot_clamp_z_bot, z_top)
    body = body.union(box(-hx, hx, t_in, t_w, p.stop_z_low, z_top))
    boss = cq.Workplane("XZ").circle(p.pivot_boss_d / 2).extrude(-(t_w - t_in)).translate((0, t_in, 0))
    body = body.union(boss.intersect(box(-hx, hx, t_in, t_w, p.pivot_clamp_z_bot, z_top)))
    body = body.union(box(-hx, hx, -(rail + p.pivot_lip_y), 0.0, p.pivot_clamp_z_bot, z_rb))
    body = body.union(box(-hx, hx, -(rail + p.pivot_lip_y), -rail, z_rb - 0.001, z_rb + p.pivot_lip_h)).clean()
    body = body.cut(cq.Workplane("XZ").circle(p.spindle_head_d / 2).extrude(-(t_in + 0.01)).translate((0, -0.01, 0)))
    body = body.cut(cq.Workplane("XZ").circle(p.spindle_root_d / 2).extrude(-(t_w + 1.0)))
    bolts = [(sx * x, z) for x in p.pivot_tnut_x for sx in (1, -1) for z in (0.0, 2 * p.hfs5_slot_offset)]
    body = body.cut(cq.Workplane("XZ").pushPoints(bolts).circle(2.75).extrude(-(t_w + 2)).translate((0, -1, 0)))
    body = body.cut(cq.Workplane("XZ").pushPoints(bolts).circle(4.75).extrude(-6.0).translate((0, t_w - 5.5, 0)))
    pins = [(sx * p.stop_pin_x, p.hfs5_slot_offset) for sx in (1, -1)]
    return body.cut(cq.Workplane("XZ").pushPoints(pins).circle(p.stop_pin_d / 2).extrude(-(t_w + 2)).translate((0, -1, 0)))


def spindle_length(p: SuspensionParams) -> float:
    """로커 고정 축 길이: 레일 바깥 면 → 바깥 판 바깥 면 + 너트 + 2 (P2)."""
    return p.pivot_geometry()["spindle_end"] - p.frame_half_w


def make_spindle(p: SuspensionParams) -> cq.Workplane:
    """로커 고정 축 (P2, SCM440 조질, 중공 Ø spindle_bore) — 레일 바깥 면 Y 0 → +Y: 머리 Ø36 × 안쪽 층 |
    뿌리 Ø32 (→ 안쪽 32005X 내륜 뒷면) | 저널 Ø25 (베어링 2 개 + 내륜 스페이서 + KM5 너트 나사)."""
    g = p.pivot_geometry()
    y_root_end = g["y_trb_in"] - ROCKER_TRB["width"] / 2 - p.frame_half_w
    length = spindle_length(p)
    head = cq.Workplane("XZ").circle(p.spindle_head_d / 2).extrude(-p.pivot_web_in_t)
    root = cq.Workplane("XZ").circle(p.spindle_root_d / 2).extrude(-(y_root_end - p.pivot_web_in_t)) \
        .translate((0, p.pivot_web_in_t, 0))
    journal = cq.Workplane("XZ").circle(p.spindle_d / 2).extrude(-(length - y_root_end)).translate((0, y_root_end, 0))
    s = head.union(root).union(journal)
    if p.spindle_bore > 0:
        s = s.cut(cq.Workplane("XZ").circle(p.spindle_bore / 2).extrude(-(length + 2)).translate((0, -1, 0)))
    return s


def make_ring(d_in: float, d_out: float, width: float) -> cq.Workplane:
    """링 (베어링·스페이서·너트 외형 단순화) — +Y 방향 0 → width."""
    return cq.Workplane("XZ").circle(d_out / 2).circle(d_in / 2).extrude(-width)


def make_axle_holder(p: SuspensionParams) -> cq.Workplane:
    """아이들러 축 홀더 — SHF20 을 Y축 기준 90° 돌려 볼트 줄을 세로(Z ±24)로.

    휠 하중 모멘트(X축 둘레)를 볼트 인장으로 받는다. 보기 판 바깥면에 M6 ×2 (판 12t 에 탭).
    클램프 슬릿은 ±X 쪽 → 판과 휠 사이 틈으로 육각 렌치 접근.
    """
    return make_pivot_block(p, p.axle_d).rotate((0, 0, 0), (0, 1, 0), 90)


def make_spacer(p: SuspensionParams, length: float, bore: float = None, od: float = 28.0) -> cq.Workplane:
    """축 스페이서/와셔 (기본 Ø20/Ø28) — 베어링 내륜만 받친다 (+Y 방향 0 → length)."""
    bore = p.axle_d if bore is None else bore
    return cq.Workplane("XZ").circle(od / 2).circle(bore / 2 + 0.01).extrude(-length)


def make_bearing_holder(bore: int) -> cq.Workplane:
    """MISUMI BGRBB 베어링 홀더 (라운드 플랜지) — 플랜지 Y 0→T, 몸통 T→L (+Y).

    베어링 자리(OD − 0.01) 관통, 플랜지 볼트 4 홀은 플랜지 바깥면(Y 0)에서 카운터보어.
    베어링은 make_bearing_pair 로 따로 (양 끝에서 l 안쪽).
    """
    hold = BEARING_HOLDERS[bore]
    flange = cq.Workplane("XZ").circle(hold["H"] / 2).extrude(-hold["T"])
    body = cq.Workplane("XZ").circle(hold["D"] / 2 - 0.02).extrude(-hold["L"])
    h = flange.union(body).cut(
        cq.Workplane("XZ").circle((BEARINGS[bore]["od"] - 0.01) / 2).extrude(hold["L"] + 2, both=True))
    pts = holder_bolt_points(hold)
    h = h.cut(cq.Workplane("XZ").pushPoints(pts).circle(hold["hole"] / 2).extrude(hold["T"] + 2, both=True))
    return h.cut(cq.Workplane("XZ").pushPoints(pts).circle(hold["cb"] / 2).extrude(-hold["cb_h"]))


def holder_bearing_gap(bore: int) -> float:
    """홀더 안 베어링 2개 사이 간격 (양 끝에서 l 안쪽에 하나씩)."""
    hold = BEARING_HOLDERS[bore]
    return hold["L"] - 2 * hold["l"] - 2 * BEARINGS[bore]["width"]


def make_shaft_collar(p: SuspensionParams, bore: float = None, od: float = None,
                      width: float = None) -> cq.Workplane:
    """세트 칼라 (슬릿, 축 빠짐 방지) — 기본 PSCS20-12, 보기 축은 PSCS12-10 (+Y 방향 0 → width)."""
    bore = p.rocker_shaft_d if bore is None else bore   # 아이들러 축(SFJ20)에도 같은 칼라
    od = p.collar_od if od is None else od
    width = p.collar_w if width is None else width
    return cq.Workplane("XZ").circle(od / 2).circle(bore / 2 + 0.01).extrude(-width)


def bogie_shaft_inner_ext(p: SuspensionParams) -> float:
    """보기 축이 로커 판 안쪽 면 (Y y_rocker_in) 보다 안쪽으로 나온 길이: STW20 홈 + 바깥 살 (2026-11-13 W3-c)."""
    return p.bogie_ring_groove_w + p.bogie_ring_land


def bogie_shaft_y0(p: SuspensionParams) -> float:
    """보기 축 안쪽 끝 Y."""
    return p.derived["y_rocker_in"] - bogie_shaft_inner_ext(p)


def bogie_shaft_length(p: SuspensionParams) -> float:
    """보기 축 전장 (P2): 안쪽 끝 (로커 판 안쪽 면 − 홈·살) → 머리 바깥 면 = 보기 외측 판 바깥 면 (전폭 끝, Y 591)."""
    return p.derived["y_fork_in"] + p.plate_t - bogie_shaft_y0(p)


def make_bogie_shaft(p: SuspensionParams) -> cq.Workplane:
    """보기 축 Ø20 (P2, SCM440 조질, 중공 Ø bogie_shaft_bore) — 로커 판·바깥 판 압입 (양쪽 고정), 보기 판·보기 외측 판의
    6004ZZ. 바깥 끝 머리 Ø25 × 2 가 바깥 6004 내륜을 누르고, 안쪽 끝 STW20 홈 (로커 판 안쪽 면에 홈 벽) 이 받는다
    (2026-11-13 W3-c, 이전 바깥 끝 STW20 은 살 1 mm 미만). +Y 방향 0 (안쪽 끝) → 길이."""
    L = bogie_shaft_length(p)
    r, ht = p.bogie_shaft_d / 2, p.bogie_shaft_head_t
    s = cq.Workplane("XZ").circle(r).extrude(-(L - ht))
    s = s.union(cq.Workplane("XZ").circle(p.bogie_shaft_head_d / 2).extrude(-ht).translate((0, L - ht, 0)))
    g0 = p.bogie_ring_land                                   # 홈: 안쪽 끝에서 살 다음, 바깥 벽 = 로커 판 안쪽 면
    s = s.cut(cq.Workplane("XZ").circle(r + 1).circle(p.bogie_ring_groove_d / 2).extrude(-p.bogie_ring_groove_w)
              .translate((0, g0, 0)))
    if p.bogie_shaft_bore > 0:
        s = s.cut(cq.Workplane("XZ").circle(p.bogie_shaft_bore / 2).extrude(-(L + 2)).translate((0, -1, 0)))
    return s


def make_bearing_pair(bore: float, gap: float, plane: str = "XZ") -> cq.Workplane:
    """깊은홈 볼베어링 2개 (내경 bore, 사이 간격 gap) — 축 방향 0 → 2W+gap.

    외경은 하우징 압입 포켓(OD − 0.01)과 같게 두어 모델상 접촉으로 표현한다.
    plane "XZ" 는 +Y 방향, "XY" 는 +Z 방향으로 쌓는다.
    """
    brg = BEARINGS[bore]
    out = None
    for k in range(2):
        ring = cq.Workplane(plane).circle((brg["od"] - 0.01) / 2).circle(bore / 2)
        ring = ring.extrude(-brg["width"] if plane == "XZ" else brg["width"])
        off = k * (brg["width"] + gap)
        ring = ring.translate((0, off, 0) if plane == "XZ" else (0, 0, off))
        out = ring if out is None else out.union(ring)
    return out


def make_single_bearing(bore: int) -> cq.Workplane:
    """깊은홈 볼베어링 1 개 (내경 bore) — +Y 방향 0 → 폭. 외경은 판 구멍과 같게 (모델상 접촉)."""
    brg = BEARINGS[bore]
    return cq.Workplane("XZ").circle(brg["od"] / 2).circle(bore / 2).extrude(-brg["width"])


def idler_axle_length(p: SuspensionParams) -> float:
    """SFJ20 아이들러 축 길이: 보기 판 내측면 → 판·홀더·스페이서·휠·와셔·PSCS20 칼라 + 2."""
    d = p.derived
    return (d["y_wheel_in"] - d["y_bogie_in"] + WHEELS[p.wheel_d]["width"]
            + p.idler_washer_t + p.collar_w + 2)


def make_axle(p: SuspensionParams) -> cq.Workplane:
    """아이들러 스터브 액슬 SFJ20 — 보기 판 내측면에서 칼라 바깥까지 (+Y)."""
    return cq.Workplane("XZ").circle(p.axle_d / 2).extrude(-idler_axle_length(p))


# ---------------------------------------------------------------------------
# 구동 유닛 휠 (안 (a), 2026-11-06): 휠축 + 베어링 6005 ×2 + 하우징 + 스페이서 + 키 휠 + 기어드 모터
# ---------------------------------------------------------------------------
def drive_mount_y(p: SuspensionParams, key: str) -> float:
    """구동 유닛 장착면 (안쪽 판의 안쪽 면) Y: 전방은 로커 판, 중간·후방은 보기 판."""
    return p.derived["y_rocker_in"] if key == "F" else p.derived["y_bogie_in"]


def inner_support_y(p: SuspensionParams, key: str) -> float:
    """휠축 안쪽 지지판 (안쪽 베어링 하우징) 의 안쪽 면 Y: 전방 내측 포크, 중간·후방 보기 판."""
    return p.derived["y_inner_fork_in"] if key == "F" else p.derived["y_bogie_in"]


def wheel_shaft_span(p: SuspensionParams, key: str) -> Tuple[float, float]:
    """휠축 Y 구간 (시작, 길이): 커플링 안 (장착면 − 2 − wheel_shaft_in) → 바깥 지지판 바깥 면 (전폭 끝)."""
    y0 = drive_mount_y(p, key) - 2.0 - p.wheel_shaft_in
    return y0, p.derived["y_fork_in"] + p.plate_t - y0


def make_wheel_shaft(p: SuspensionParams, length: float) -> cq.Workplane:
    """휠축 Ø25 (S45C 조질) — +Y 방향 0 → length. 휠 허브 구간 위쪽 (+Z) 에 평행 키 홈 b × t1 (키 길이).

    키 홈 중심은 휠 중심 (축 바깥 끝에서 휠 중심까지 거리로 배치). 멈춤링 홈은 모델 생략.
    wheel_shaft_bore > 0 이면 중공 건드릴 (R6, 2026-11-08, 손계산 wheel_shaft_check 와 같은 형상).
    """
    shaft = cq.Workplane("XZ").circle(p.wheel_shaft_d / 2).extrude(-length)
    if p.wheel_shaft_bore > 0:
        shaft = shaft.cut(cq.Workplane("XZ").circle(p.wheel_shaft_bore / 2).extrude(-(length + 2)).translate((0, -1, 0)))
    y_key = length - (p.derived["y_fork_in"] + p.plate_t - p.derived["y_wheel_c"])
    r = p.wheel_shaft_d / 2
    key = (cq.Workplane("XY").center(0, y_key).rect(p.wheel_key_b, p.wheel_key_len)
           .extrude(p.wheel_key_t1 + 1.0).translate((0, 0, r - p.wheel_key_t1)))
    return shaft.cut(key)


def make_wheel_bearing(p: SuspensionParams) -> cq.Workplane:
    """휠축 베어링 6005 (25×47×12) — +Y 방향 0 → 폭. 외경은 하우징 자리 (47 − 0.01) 와 접촉으로 표현."""
    b = WHEEL_BEARING
    return cq.Workplane("XZ").circle((b["od"] - 0.01) / 2).circle(b["d"] / 2).extrude(-b["width"])


def make_wheel_bearing_housing(p: SuspensionParams) -> cq.Workplane:
    """휠축 베어링 하우징 (강, 잠정) — 로컬 Y: 몸통 Ø60 0 → 12 (판 안), 플랜지 Ø80 12 → 18 (휠 쪽 면),
    립 (구멍 Ø38) 0 → 3, 베어링 자리 Ø47 3 → 18, 볼트 M5 관통 ×4 @ P.C.D. 70.

    안쪽 지지 (고정 측): 그대로, 립이 차체 쪽. 바깥 지지 (자유 측): Y 반전, 립이 바깥 (축 끝 Y ≤ 591).
    """
    t = p.plate_t
    body = cq.Workplane("XZ").circle(p.wb_body_d / 2).extrude(-t)
    flange = cq.Workplane("XZ").circle(p.wb_flange_d / 2).extrude(-p.wb_flange_t).translate((0, t, 0))
    h = body.union(flange)
    h = h.cut(cq.Workplane("XZ").circle(p.wb_lip_d / 2).extrude(-(t + p.wb_flange_t + 2)).translate((0, -1, 0)))
    h = h.cut(cq.Workplane("XZ").circle(WHEEL_BEARING["od"] / 2).extrude(-(t + p.wb_flange_t))
              .translate((0, p.wb_lip_t, 0)))
    pts = wheel_seat_bolt_points(p)
    return h.cut(cq.Workplane("XZ").pushPoints(pts).circle(2.75).extrude(-(t + p.wb_flange_t + 2))
                 .translate((0, -1, 0)))


def make_wheel_spacer(p: SuspensionParams, length: float) -> cq.Workplane:
    """휠축 스페이서 (Al, 베어링 내륜 ↔ 휠 허브, 축방향만 받음) Ø32/Ø25 — +Y 방향 0 → length."""
    return make_spacer(p, length, p.wheel_shaft_d, p.wheel_spacer_d)


def make_drive_wheel(p: SuspensionParams) -> cq.Workplane:
    """구동 휠 — Tente 250×50 고무 + Al 허브, 키 보어 Ø25 (허브 키 홈 b × t2, 위쪽). +Y 방향 0 → 폭."""
    wdt = WHEELS[p.wheel_d]["width"]
    r = p.wheel_shaft_d / 2
    wheel = _tire(p).cut(cq.Workplane("XZ").circle(r).extrude(wdt + 2, both=True))
    key = (cq.Workplane("XY").center(0, wdt / 2).rect(p.wheel_key_b, wdt + 2)
           .extrude(p.wheel_key_t2 + 1.0).translate((0, 0, r - 1.0)))
    return wheel.cut(key)


def make_drive_unit(p: SuspensionParams) -> cq.Workplane:
    """구동 유닛 외형 (잠정 치수) — 휠축 원점, 장착면 Y 0 에서 −Y (차체 쪽) 로:
    어댑터 링 Ø80/Ø58 × 40 | 감속기 플랜지 60 각 × 10 | 감속기 몸통 Ø60 × 65 | 모터 + 브레이크 60 각 R5 × 150 |
    커넥터 Ø20 × 15. 감속기 출력축 Ø14 가 플랜지에서 링 안으로 18 (커플링에 들어감).
    """
    ring = cq.Workplane("XZ").circle(p.drive_ring_d / 2).circle(p.drive_ring_bore / 2).extrude(p.drive_ring_len)
    y = -p.drive_ring_len
    box = p.drive_box

    def sq(length: float, y_top: float) -> cq.Workplane:
        s = cq.Workplane("XZ").rect(box, box).extrude(length).edges("|Y").fillet(p.drive_box_r)
        return s.translate((0, y_top, 0))

    unit = ring.union(sq(p.drive_gear_flange_t, y))
    y -= p.drive_gear_flange_t
    unit = unit.union(cq.Workplane("XZ").circle(box / 2).extrude(p.drive_gear_len).translate((0, y, 0)))
    y -= p.drive_gear_len
    unit = unit.union(sq(p.drive_motor_len, y))
    y -= p.drive_motor_len
    unit = unit.union(cq.Workplane("XZ").circle(p.drive_conn_d / 2).extrude(p.drive_conn_len).translate((0, y, 0)))
    out_shaft = (cq.Workplane("XZ").circle(p.drive_out_d / 2).extrude(-(p.wheel_shaft_in))
                 .translate((0, -p.drive_ring_len, 0)))
    return unit.union(out_shaft)


def make_coupling(p: SuspensionParams) -> cq.Workplane:
    """조 커플링 (외형 Ø50, 잠정) — 장착면 기준 Y −38 → −2: 휠축 쪽 보어 Ø25 (−2 → −2 − wheel_shaft_in),
    감속기 쪽 보어 Ø14 (나머지)."""
    y_mid = -2.0 - p.wheel_shaft_in
    body = cq.Workplane("XZ").circle(p.coupling_d / 2).extrude(36.0).translate((0, -2.0, 0))
    body = body.cut(cq.Workplane("XZ").circle(p.wheel_shaft_d / 2).extrude(p.wheel_shaft_in + 1).translate((0, -1.0, 0)))
    return body.cut(cq.Workplane("XZ").circle(p.drive_out_d / 2).extrude(40.0).translate((0, y_mid, 0)))


def make_bump_stop(p: SuspensionParams) -> Tuple[cq.Workplane, cq.Workplane]:
    """후방 범프 멈춤 (좌측 월드 좌표, 잠정): (Al 브래킷 = 위 다리 + 내려온 다리, 우레탄 패드).

    브래킷은 하단 레일 바깥 면 (Y frame_half_w) 위쪽 홈 (Z 320) 에 M5 + T너트 ×2 로 체결 (볼트 모델 생략).
    """
    boxes = p.bump_stop_boxes()

    def solid(b):
        (x0, x1), (y0, y1), (z0, z1) = b["x"], b["y"], b["z"]
        return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

    return solid(boxes["bridge"]).union(solid(boxes["leg"])), solid(boxes["pad"])


def make_front_fork(p: SuspensionParams) -> cq.Workplane:
    """전방 포크 (내측·외측 같은 부품) — 축 F 에서 로커 피벗 방향으로 fork_len 만큼, 로커 전방 암과 평행한 짧은 암.

    F 에 휠축 베어링 하우징 자리 (보스 Ø90, Ø60 + M5 탭 ×4), 끝(S)에 스탠드오프 볼트 M10 홀 ×2.
    XZ 압출(+plate_t)은 −Y 방향 (_place_y 로 배치).
    """
    pts = p.side_points()
    s = fork_standoff_point(p)
    w = p.link_w
    fork = _plate_from_bars([(pts["F"], s)], w, p.plate_t,
                            [(pts["F"], p.wheel_seat_boss_d), (s, p.fork_s_boss_d)])   # S 보스: 스탠드오프 Ø30 ±30
    fork = _wheel_seat(fork, pts["F"], p, tapped=True)
    for sp in fork_standoff_points(p):
        fork = _hole(fork, sp, 10.2)
    return fork


def fork_standoff_point(p: SuspensionParams) -> Point2:
    """외측 포크 ↔ 로커 플레이트 스탠드오프 위치 (XZ): F 에서 P 방향 fork_len."""
    pts = p.side_points()
    (fx, fz), (px, pz) = pts["F"], pts["P"]
    L = math.hypot(px - fx, pz - fz)
    return (fx + (px - fx) * p.fork_len / L, fz + (pz - fz) * p.fork_len / L)


def fork_standoff_points(p: SuspensionParams) -> List[Point2]:
    """포크 스탠드오프 2 개 (XZ): 중심 S 에서 포크 암에 수직으로 ±fork_standoff_dy."""
    pts = p.side_points()
    (fx, fz), (px, pz) = pts["F"], pts["P"]
    L = math.hypot(px - fx, pz - fz)
    nx, nz = -(pz - fz) / L, (px - fx) / L
    sx, sz = fork_standoff_point(p)
    return [(sx + sgn * p.fork_standoff_dy * nx, sz + sgn * p.fork_standoff_dy * nz) for sgn in (1.0, -1.0)]


def make_standoff(p: SuspensionParams, length: float = None, od: float = None) -> cq.Workplane:
    """포크 스탠드오프 Ø20 (M10 관통 볼트), +Y 방향. 기본 길이: 내측 포크 외측면 → 외측 포크 내측면.
    보기 외측 판 스탠드오프는 Ø25 (bogie_standoff_d)."""
    d = p.derived
    if length is None:
        length = d["y_fork_in"] - (d["y_inner_fork_in"] + p.plate_t)
    od = p.standoff_d if od is None else od
    return (cq.Workplane("XZ").circle(od / 2).circle(5.1).extrude(-length))


def _tire(p: SuspensionParams) -> cq.Workplane:
    """타이어 + 허브 (단순화: 원통 + 측면 리세스, 보어 없음) — +Y 방향 0 → 폭."""
    r, wdt = p.wheel_d / 2, WHEELS[p.wheel_d]["width"]
    wheel = (cq.Workplane("XZ").circle(r).extrude(-wdt)
             .faces(">Y").workplane().circle(r - 12).cutBlind(-5)
             .faces("<Y").workplane().circle(r - 12).cutBlind(-5))
    return wheel.union(cq.Workplane("XZ").circle(r - 25).extrude(-wdt))


def make_wheel(p: SuspensionParams) -> cq.Workplane:
    """아이들러 휠 — 허브 양끝 베어링 포켓 (내경 20 베어링 ×2, 외경 압입), 가운데 축 관통."""
    wdt = WHEELS[p.wheel_d]["width"]
    brg = BEARINGS[p.axle_d]
    wheel = _tire(p).cut(cq.Workplane("XZ").circle(p.axle_d / 2 + 1.0).extrude(wdt + 2, both=True))
    for y0 in (0.0, wdt - brg["width"]):
        pocket = cq.Workplane("XZ").circle((brg["od"] - 0.01) / 2).extrude(-brg["width"]).translate((0, y0, 0))
        wheel = wheel.cut(pocket)
    return wheel


def idler_bearing_gap(p: SuspensionParams) -> float:
    """아이들러 허브 베어링 2개 사이 간격 (허브 양끝에 하나씩)."""
    return WHEELS[p.wheel_d]["width"] - 2 * BEARINGS[p.axle_d]["width"]


def make_diff_bar(p: SuspensionParams) -> cq.Workplane:
    """차동 바 — 단일 두께 판 (워터젯 + 탭), 평면 테이퍼: 중앙 패드에 베어링 홀더(BGRBB6001DD) 자리,
    양단 구면 베어링 GE8E 구멍 Ø16 (링크 클레비스가 바를 위아래로 낌, 하중이 바 중면).

    홀더 플랜지는 바 윗면, 몸통이 바를 관통해 아래로 (L − T − t) 돌출.
    """
    half = p.derived["diff_bar_half_len"]
    hold = BEARING_HOLDERS[12]
    tip, root = p.diff_bar_w / 2, p.diff_bar_root_w / 2   # 끝단 → 중앙 테이퍼 (C5)
    bar = (cq.Workplane("XY").polyline([(-root, 0), (-tip, half), (tip, half), (root, 0), (tip, -half), (-tip, -half)])
           .close().extrude(p.diff_bar_t))
    bar = bar.union(cq.Workplane("XY").pushPoints([(0, half), (0, -half)]).circle(tip).extrude(p.diff_bar_t))
    bar = bar.union(cq.Workplane("XY").circle(p.diff_pad_d / 2).extrude(p.diff_bar_t)).clean()
    bar = bar.cut(cq.Workplane("XY").circle(hold["D"] / 2).extrude(p.diff_bar_t + 2, both=True))
    bar = bar.cut(cq.Workplane("XY").pushPoints(holder_bolt_points(hold)).circle(hold["tap"] / 2)
                  .extrude(p.diff_bar_t + 2, both=True))
    bar = bar.cut(cq.Workplane("XY").pushPoints([(0, half), (0, -half)]).circle(p.diff_eye_d / 2)   # GE8E 자리
                  .extrude(p.diff_bar_t + 2, both=True))
    if p.diff_holder_recess > 0:   # 홀더 플랜지 자리파기 (Ø H+1, 베어링 쌍 중심을 바 중면에 맞춤, C5)
        bar = bar.cut(cq.Workplane("XY").circle(hold["H"] / 2 + 0.5).extrude(p.diff_holder_recess + 1)
                      .translate((0, 0, p.diff_bar_t - p.diff_holder_recess)))
    return bar.translate((0, 0, -p.diff_bar_t / 2))


def diff_holder_bottom_z(p: SuspensionParams) -> float:
    """차동 바 홀더 몸통 아래 끝 Z (플랜지가 바 윗면에 앉음)."""
    return p.diff_holder_top_z - BEARING_HOLDERS[12]["L"]


def make_diff_post(p: SuspensionParams) -> cq.Workplane:
    """차동 바 피벗 포스트 — 상부 크로스멤버(HFS5-4040, Y 방향) 위 M5 ×4, Ø12 수직 핀.

    체결 홀은 크로스멤버 상면 홈 2줄(X ±10)에 Y ±diff_base_bolt_y, ±diff_base_bolt_y_inner (M5 ×8, 시리즈 5 T너트는 M5 까지).
    베이스 판 Y 폭 diff_base_w: 볼트 줄을 크로스멤버 지지점 쪽으로 벌려 굽힘을 줄인다 (C5).
    핀은 S45C 조질 강 핀 압입 (형상은 포스트와 한 몸으로 그림).
    기둥 끝은 홀더 몸통 아래 2 (내륜 스페이서 자리), 핀은 홀더 윗면 위 4: 위 1 에서 STWN12 스냅링 홈.
    (세트 칼라는 핀이 9 길어져 팔을 뒤로 접은 자세에서 J4 하우징과 닿아 스냅링을 쓴다)
    """
    base = p.z_frame_top_rail + p.frame_profile / 2
    col = diff_holder_bottom_z(p) - 2 - base
    post = (cq.Workplane("XY").rect(80, p.diff_base_w).extrude(10)   # 베이스 플레이트
            .faces(">Z").workplane().circle(16).extrude(col - 10))
    slot = p.hfs5_slot_offset
    ys = [p.diff_base_bolt_y] + ([p.diff_base_bolt_y_inner] if p.diff_base_bolt_y_inner > 0 else [])
    post = post.cut(cq.Workplane("XY").pushPoints([(sx * slot, sy * y) for y in ys
                                                   for sx in (1, -1) for sy in (1, -1)])
                    .circle(2.75).extrude(12).translate((0, 0, -1)))
    z_ht = p.diff_holder_top_z   # 홀더 윗면
    pin = cq.Workplane("XY").circle(6).extrude(z_ht + 4 - base)
    groove = (cq.Workplane("XY").circle(6.5).circle(p.diff_ring_groove_d / 2).extrude(p.diff_ring_groove_w)
              .translate((0, 0, z_ht + 1 - base)))
    return post.union(pin).cut(groove)


def make_link_rod(p: SuspensionParams) -> cq.Workplane:
    """차동 링크 (링크 좌표: 바 쪽 GE8E 중심 원점, +X 로 diff_link_len 에 로커 쪽 로드엔드 볼 중심).

    링크와 한 몸으로 움직이는 부분만 그린다:
      바 쪽: 클레비스 귀 2 장 (Z ±, 바 면과 간극 clevis_gap) + 요크 + GE8E 내륜 (구면 Ø dk, 폭 B) + 내륜 스페이서
             (내륜·스페이서·핀·귀는 볼트로 한 몸, 외륜은 바에 고정 → make_diff_eye_outer)
      로커 쪽: 로드엔드 하우징 (축 Y, 볼 구멍은 원통 Ø ball + 0.1 — 볼은 판에 고정, make_rod_end_ball)
    볼·내륜이 구면이라 링크가 기울어도 외륜·하우징과 겹치지 않는다.
    """
    length = p.diff_link_len
    z_in = p.diff_bar_t / 2 + p.clevis_gap                     # 귀 안쪽 면
    z_out = z_in + p.clevis_ear_t
    reach, yoke = p.clevis_reach, 8.0
    out = None
    for s in (1.0, -1.0):
        ear = (cq.Workplane("XY").circle(10).extrude(p.clevis_ear_t)
               .union(cq.Workplane("XY").center((reach + yoke) / 2, 0).rect(reach + yoke, 20).extrude(p.clevis_ear_t)))
        ear = ear.cut(cq.Workplane("XY").circle(4.1).extrude(p.clevis_ear_t))   # 핀 M8
        ear = ear.translate((0, 0, z_in if s > 0 else -z_out))
        out = ear if out is None else out.union(ear)
    out = out.union(cq.Workplane("XY").center(reach + yoke / 2, 0).rect(yoke, 20).extrude(2 * z_out)
                    .translate((0, 0, -z_out)))
    # GE8E 내륜 (구면 dk, 폭 B, 구멍 8) + 스페이서 Ø10 (내륜 끝 → 귀)
    inner = (cq.Workplane("XY").sphere(p.diff_eye_dk / 2)
             .intersect(cq.Workplane("XY").rect(20, 20).extrude(p.diff_eye_b).translate((0, 0, -p.diff_eye_b / 2))))
    for s in (1.0, -1.0):
        sp = cq.Workplane("XY").circle(5).extrude(z_in - p.diff_eye_b / 2)
        inner = inner.union(sp.translate((0, 0, p.diff_eye_b / 2 if s > 0 else -z_in)))
    out = out.union(inner.cut(cq.Workplane("XY").circle(4.1).extrude(2 * z_out + 2).translate((0, 0, -z_out - 1))))
    # 로커 쪽 로드엔드 하우징 (축 Y) + Ø8 로드 (요크 → 하우징)
    house = (cq.Workplane("XZ").center(length, 0).circle(p.rod_end_house_d / 2)
             .circle(p.rod_end_ball_d / 2 + 0.05).extrude(p.rod_end_house_w / 2, both=True))
    rod = cq.Workplane("YZ").circle(p.link_rod_d / 2).extrude(length - 10 - (reach + yoke)).translate((reach + yoke, 0, 0))
    return out.union(rod).union(house)


def make_rod_end_ball(p: SuspensionParams) -> cq.Workplane:
    """로커 쪽 로드엔드 볼 (구면 Ø ball, 폭 W, 구멍 8.2) + 와셔 1 — 볼 중심 원점, 축 Y. 와셔는 +Y 쪽 (볼 → 판)."""
    w = p.rod_end_ball_w
    ball = (cq.Workplane("XY").sphere(p.rod_end_ball_d / 2)
            .intersect(cq.Workplane("XZ").rect(20, 20).extrude(w / 2, both=True)))
    washer = cq.Workplane("XZ").circle(7).extrude(-(p.rod_end_arm - w / 2)).translate((0, w / 2, 0))
    return ball.union(washer).cut(cq.Workplane("XZ").circle(4.1).extrude(20, both=True))


def make_diff_eye_outer(p: SuspensionParams) -> cq.Workplane:
    """GE8E 외륜 (외경 16 − 0.01, 폭 C, 구면 안쪽 Ø dk + 0.1) — 바 끝 구멍 중심 원점, 축 Z."""
    ring = cq.Workplane("XY").circle(p.diff_eye_d / 2 - 0.005).extrude(p.diff_eye_c).translate((0, 0, -p.diff_eye_c / 2))
    return ring.cut(cq.Workplane("XY").sphere(p.diff_eye_dk / 2 + 0.05))


@dataclass(frozen=True)
class FrameMember:
    """HFS5-4040 부재 하나: 축 방향, 중심, 길이, 끝단 맞대기 수 (M5 탭 가공)."""

    name: str
    axis: str                                   # "X" | "Y" | "Z"
    center: Tuple[float, float, float]
    length: float
    butt_ends: int


HFS5_4040 = {"kg_per_m": 1.28, "area": 472.0, "I": 8.89e4}   # MISUMI 카탈로그


def hfs5_4040_section() -> cq.Workplane:
    """HFS5-4040 단면 (XY, 중심 원점) — 외곽 40, 면마다 홈 2줄 (중심 ±10, 개구 6), 코너 구멍 4-Ø4.2.

    외곽·홈 위치·개구·코너 구멍은 카탈로그 외형도, T홈 내부·중앙 공동은 근사.
    (모델 단면적 ≈ 570 mm², 카탈로그 472 — 질량은 카탈로그 값으로 계산)
    """
    slot = [(-3, 0), (3, 0), (3, 1.8), (5, 1.8), (5, 4.3), (2, 6.8), (-2, 6.8), (-5, 4.3), (-5, 1.8), (-3, 1.8)]
    sec = cq.Workplane("XY").rect(40, 40).extrude(1)
    cutters = []
    for k in range(4):                                       # 면 4개: 회전 0/90/180/270
        c, s = math.cos(k * math.pi / 2), math.sin(k * math.pi / 2)
        for off in (-10.0, 10.0):
            pts = []
            for u, v in slot:                                # 면 (y = 20) 기준 → 회전
                x, y = off + u, 20.0 - v
                pts.append((c * x - s * y, s * x + c * y))
            cutters.append(cq.Workplane("XY").polyline(pts).close().extrude(1))
    octagon = [(13, 5), (5, 13), (-5, 13), (-13, 5), (-13, -5), (-5, -13), (5, -13), (13, -5)]
    cutters.append(cq.Workplane("XY").polyline(octagon).close().extrude(1))
    cutters.append(cq.Workplane("XY").pushPoints([(sx * 10, sy * 10) for sx in (1, -1) for sy in (1, -1)])
                   .circle(2.1).extrude(1))
    for ct in cutters:
        sec = sec.cut(ct)
    return sec


def make_profile(length: float, axis: str) -> cq.Workplane:
    """길이 length 의 HFS5-4040 부재, 축 방향 axis, 중심 원점."""
    section = hfs5_4040_section().faces("<Z").val()
    bar = cq.Workplane("XY").add(cq.Solid.extrudeLinear(section, cq.Vector(0, 0, length)))
    bar = bar.translate((0, 0, -length / 2))
    if axis == "X":
        return bar.rotate((0, 0, 0), (0, 1, 0), 90)
    if axis == "Y":
        return bar.rotate((0, 0, 0), (1, 0, 0), 90)
    return bar


def frame_members(p: SuspensionParams) -> List[FrameMember]:
    """구동체 프레임 HFS5-4040 부재 목록.

    좌우 레일(X 1000)이 관통, 앞뒤 가로대·차동 크로스멤버(Y)는 레일 안쪽 면에 맞대기,
    기둥(Z)은 하단 레일 위·상단 레일 아래에 맞대기. 맞대기 끝단은 M5 탭 (코너 구멍 Ø4.2),
    상대 관통 부재에 렌치 홀 → 캡 스크류로 체결 (브라켓 없음: 레일 상·측면은 부품 체결면).
    """
    pr = p.frame_profile
    hw = p.frame_half_w - pr / 2            # 레일 중심 Y
    hl = p.frame_len / 2 - pr / 2           # 가로대·기둥 중심 X
    zl, zt = p.z_frame_low_rail, p.z_frame_top_rail
    inner = 2 * hw - pr                     # 레일 안쪽 면 사이
    out: List[FrameMember] = []
    for lvl, z in (("low", zl), ("top", zt)):
        for side, y in (("L", hw), ("R", -hw)):
            out.append(FrameMember(f"rail_{lvl}_{side}", "X", (0.0, y, z), p.frame_len, 0))
        for end, x in (("F", hl), ("B", -hl)):
            out.append(FrameMember(f"cross_{lvl}_{end}", "Y", (x, 0.0, z), inner, 2))
    for end, x in (("F", hl), ("B", -hl)):
        for side, y in (("L", hw), ("R", -hw)):
            out.append(FrameMember(f"post_{end}{side}", "Z", (x, y, 0.5 * (zl + zt)), zt - zl - pr, 2))
    out.append(FrameMember("cross_diff", "Y", (p.derived["x_diff_pivot"], 0.0, zt), inner, 2))
    return out


def make_frame(p: SuspensionParams) -> Dict[str, cq.Workplane]:
    """프레임 부재별 형상 (구동체 좌표)."""
    return {f"frame_{m.name}": make_profile(m.length, m.axis).translate(m.center) for m in frame_members(p)}


# ---------------------------------------------------------------------------
# 조립
# ---------------------------------------------------------------------------
def _rot_y(obj: cq.Workplane, cx: float, cz: float, theta: float) -> cq.Workplane:
    """점 (cx, *, cz) 를 지나는 Y축 기준으로 theta(rad, 전방 상승 +) 회전한다.

    우수 좌표계에서 +Y 축 회전은 전방(+X)을 아래로 내리므로 부호를 반전한다.
    """
    if abs(theta) < 1e-12:
        return obj
    return obj.rotate((cx, 0, cz), (cx, 1, cz), -math.degrees(theta))


def _drive_wheel_parts(p: SuspensionParams, key: str, parts: Dict[str, cq.Workplane]) -> Dict[str, cq.Workplane]:
    """휠 key (F, M, R) 의 구동 유닛 부품 (좌측 월드 좌표, 평지 자세).

    Y 적층 (바깥 → 안쪽): 바깥 하우징 (자유 측, 립 바깥) + 6005 | 스페이서 | 휠 | 스페이서 | 안쪽 하우징 (고정 측) + 6005 |
    (전방: 내측 포크 ↔ 로커 판 사이 축만) | 장착면 (로커 판·보기 판 안쪽 면) | 어댑터 링 + 커플링 | 감속기 | 모터.
    """
    d = p.derived
    x, z = p.side_points()[key]
    wdt = WHEELS[p.wheel_d]["width"]
    y_in, y_out = inner_support_y(p, key), d["y_fork_in"]
    y_m = drive_mount_y(p, key)
    bw = WHEEL_BEARING["width"]
    y_brg_in = y_in + p.wb_lip_t                          # 안쪽 베어링 [y, y + 12]
    y_brg_out = y_out + p.plate_t - p.wb_lip_t - bw       # 바깥 베어링
    y_wheel_out = d["y_wheel_in"] + wdt
    return {
        f"drive_unit_{key}": parts["drive_unit"].translate((x, y_m, z)),
        f"coupling_{key}": parts["coupling"].translate((x, y_m, z)),
        f"wheel_shaft_{key}": parts["wheel_shaft_F" if key == "F" else "wheel_shaft_B"].translate(
            (x, wheel_shaft_span(p, key)[0], z)),
        f"wheel_{key}": parts["wheel_drive"].translate((x, d["y_wheel_in"], z)),
        f"bearing_housing_{key}_in": parts["bearing_housing"].translate((x, y_in, z)),
        f"bearing_housing_{key}": parts["bearing_housing"].mirror("XZ").translate((x, y_out + p.plate_t, z)),
        f"wheel_bearing_{key}_in": parts["wheel_bearing"].translate((x, y_brg_in, z)),
        f"wheel_bearing_{key}": parts["wheel_bearing"].translate((x, y_brg_out, z)),
        f"shaft_spacer_{key}_in": make_wheel_spacer(p, d["y_wheel_in"] - (y_brg_in + bw)).translate(
            (x, y_brg_in + bw, z)),
        f"shaft_spacer_{key}": make_wheel_spacer(p, y_brg_out - y_wheel_out).translate((x, y_wheel_out, z)),
    }


def _part_color(name: str) -> cq.Color:
    if name.startswith("wheel_") and not name.startswith(("wheel_bearing", "wheel_shaft")):
        return COLORS["wheel"]
    return COLORS["drive"] if name.startswith("drive") else COLORS["pivot"]


def _side(p: SuspensionParams, side: float, theta: float,
          parts: Dict[str, cq.Workplane], theta_bogie: float = 0.0) -> cq.Assembly:
    """한쪽(side=+1 좌, -1 우) 서스펜션 서브어셈블리를 로커 각 theta 로 배치한다.

    좌측 기준으로 월드 좌표에 형상을 배치·회전한 뒤, 우측은 XZ 평면 미러.
    평지 자세를 가정하여 보기는 로커 회전을 상쇄(지면 수평 유지)한다. theta_bogie (rad) 는 그 위에 더하는
    보기의 차체 기준 추가 회전이다 (가동 범위 간섭 검토용, 기본 0 = 평지).
    """
    d = p.derived
    pts = p.side_points()
    px, pz = pts["P"]
    bx, bz = pts["B"]
    wdt = WHEELS[p.wheel_d]["width"]
    tag = "L" if side > 0 else "R"

    shapes: Dict[str, Tuple[cq.Workplane, cq.Color]] = {}

    # --- 로커 그룹 (P 기준 회전) ---
    fx, fz = pts["F"]
    y_wheel_out = d["y_wheel_in"] + wdt
    inner_fork = parts["rocker_box_plate"] if p.rocker_box else parts["front_fork"]
    rocker_grp: Dict[str, Tuple[cq.Workplane, cq.Color]] = {
        "rocker_plate": (_place_y(parts["rocker_plate"], d["y_rocker_in"], p.plate_t), COLORS["rocker"]),
        # 차동 링크 로커 쪽 로드엔드 볼 + 와셔 (M8 볼트로 로커 판 안쪽 면에 고정, 볼트 모델 생략)
        "link_ball": (parts["rod_end_ball"].translate((pts["U"][0], d["y_diff_link"], pts["U"][1])), COLORS["link"]),
        # 외측 포크 + 내측 포크 (M1: P 까지 늘린 상자 판) + 스탠드오프 ×2: 휠축을 휠 양쪽에서 지지
        "fork_F": (_place_y(parts["front_fork"], d["y_fork_in"], p.plate_t), COLORS["rocker"]),
        "fork_F_in": (_place_y(inner_fork, d["y_inner_fork_in"], p.plate_t), COLORS["rocker"]),
        "bogie_shaft": (parts["bogie_shaft"].translate((bx, bogie_shaft_y0(p), bz)), COLORS["pivot"]),
    }
    if p.rocker_box:
        # 상자 스탠드오프 Ø30 ×3 + 후방 암 ×2 (P2) (로커 판 바깥 면 ↔ 바깥 판 안쪽 면, M10 관통 볼트 모델 생략)
        for k, (sx, sz) in enumerate(box_standoff_points(p) + box_rear_standoff_points(p)):
            rocker_grp[f"box_standoff{k}"] = (
                parts["standoff_in"].translate((sx, d["y_rocker_in"] + p.plate_t, sz)), COLORS["pivot"])
    # 전방 구동 유닛 (휠축은 내측·외측 포크 베어링, 기어드 모터는 로커 판 안쪽 면)
    for name, obj in _drive_wheel_parts(p, "F", parts).items():
        rocker_grp[name] = (obj, _part_color(name))
    # 로커 멈춤 핀 Ø10 ×2 (로커 판 압입, 피벗 스토퍼 블록 아랫면에 닿음)
    y_pin = p.rocker_stop_pin_y()
    for k, (sx, sz) in enumerate(p.rocker_stop_pin_points()):
        rocker_grp[f"rocker_stop_pin{k}"] = (parts["stop_pin_rocker"].translate((sx, y_pin[0], sz)), COLORS["pivot"])
    for k, (sx, sz) in enumerate(fork_standoff_points(p)):
        rocker_grp[f"standoff_F{k}"] = (
            parts["standoff"].translate((sx, d["y_inner_fork_in"] + p.plate_t, sz)), COLORS["pivot"])
        rocker_grp[f"standoff_F{k}_in"] = (
            parts["standoff_in"].translate((sx, d["y_rocker_in"] + p.plate_t, sz)), COLORS["pivot"])
    # 보기 축 위 정지측 (로커와 함께, P2): STW20 멈춤링 (안쪽 홈) | 로커 판 | 스페이서 | 6004 (보기 판) | 스페이서 | 바깥 판 |
    # 스페이서 관 | 6004 (보기 외측 판) | 축 머리 (전폭 끝). 2026-11-13 W3-c: 멈춤링을 바깥 끝에서 안쪽으로
    y_bogie_out = d["y_bogie_in"] + p.plate_t
    bw = BOGIE_BEARING["width"]
    y_bb_out = d["y_fork_in"] - 2.0                          # 바깥 6004 안쪽 면
    y_box_out = d["y_inner_fork_in"] + p.plate_t
    for name, y0, y1 in (("bogie_spacer", d["y_rocker_in"] + p.plate_t, d["y_bogie_in"]),
                         ("bogie_spacer_mid", y_bogie_out, d["y_inner_fork_in"]),
                         ("bogie_spacer_out", y_box_out, y_bb_out)):
        rocker_grp[name] = (make_ring(p.bogie_shaft_d + 0.02, 24.0, y1 - y0).translate((bx, y0, bz)), COLORS["pivot"])
    rocker_grp["bogie_ring"] = (make_ring(p.bogie_ring_groove_d, 25.0, p.bogie_ring_t)
                                .translate((bx, d["y_rocker_in"] - p.bogie_ring_t, bz)), COLORS["pivot"])
    # --- 보기 그룹 (B 기준, 로커 회전 상쇄) ---
    sp_t = p.bogie_plate_spacer_t
    bogie_grp: Dict[str, Tuple[cq.Workplane, cq.Color]] = {
        "bogie_plate": (_place_y(parts["bogie_plate"], d["y_bogie_in"] + sp_t, p.bogie_plate_t), COLORS["bogie"]),
        # 6004ZZ ×2 (P2): 보기 판 (판 안쪽으로 2 돌출) · 보기 외측 판 (판 안쪽으로 4 돌출)
        "bogie_bearing": (parts["bogie_bearing"].translate((bx, d["y_bogie_in"], bz)), COLORS["pivot"]),
        "bogie_bearing_out": (parts["bogie_bearing"].translate((bx, y_bb_out, bz)), COLORS["pivot"]),
    }
    if p.cad_drive_unit:
        # 구동 유닛 M·R: 보기 판 (안쪽 지지, 장착면) ↔ 보기 외측 판 (바깥 지지), 스탠드오프 ×2, 보기 멈춤 핀
        bogie_grp["bogie_outer_plate"] = (_place_y(parts["bogie_outer_plate"], d["y_fork_in"] + sp_t, p.bogie_plate_t),
                                          COLORS["bogie"])
        if sp_t > 0:     # R3 휠 자리 스페이서: 보기 판 안쪽 (어댑터 링 쪽), 외측 판 안쪽 (하우징 플랜지 쪽)
            for key in ("M", "R"):
                x, z = pts[key]
                bogie_grp[f"seat_spacer_{key}_in"] = (parts["seat_spacer"].translate((x, d["y_bogie_in"], z)),
                                                      COLORS["pivot"])
                bogie_grp[f"seat_spacer_{key}"] = (parts["seat_spacer"].translate((x, d["y_fork_in"], z)),
                                                   COLORS["pivot"])
        for k, (sx, sz) in enumerate(p.bogie_standoff_points()):
            bogie_grp[f"bogie_standoff{k}"] = (parts["bogie_standoff"].translate((sx, y_bogie_out, sz)),
                                               COLORS["pivot"])
        sx, sz = bogie_stop_pin_point(p)
        bogie_grp["bogie_stop_pin"] = (parts["stop_pin_bogie"].translate((sx, p.bogie_stop_pin_y()[0], sz)),
                                       COLORS["pivot"])
        for key in ("M", "R"):
            for name, obj in _drive_wheel_parts(p, key, parts).items():
                bogie_grp[name] = (obj, _part_color(name))
    for key in (() if p.cad_drive_unit else ("M", "R")):
        x, z = pts[key]
        # SFJ20 축 | SHF20 홀더(판 바깥면) | 스페이서 | 휠(베어링 ×2) | 와셔 | PSCS20-12 칼라
        bogie_grp[f"axle_{key}"] = (parts["axle_mb"].translate((x, d["y_bogie_in"], z)), COLORS["pivot"])
        bogie_grp[f"axle_holder_{key}"] = (parts["axle_holder"].translate((x, y_bogie_out, z)), COLORS["frame"])
        bogie_grp[f"idler_spacer_{key}"] = (
            parts["idler_spacer"].translate((x, y_bogie_out + p.pivot_block_t, z)), COLORS["pivot"])
        bogie_grp[f"wheel_{key}"] = (parts["wheel"].translate((x, d["y_wheel_in"], z)), COLORS["wheel"])
        bogie_grp[f"wheel_bearing_{key}"] = (
            parts["idler_bearing"].translate((x, d["y_wheel_in"], z)), COLORS["pivot"])
        bogie_grp[f"idler_washer_{key}"] = (parts["idler_washer"].translate((x, y_wheel_out, z)), COLORS["pivot"])
        bogie_grp[f"idler_collar_{key}"] = (
            parts["shaft_collar"].translate((x, y_wheel_out + p.idler_washer_t, z)), COLORS["pivot"])

    for name, (obj, col) in bogie_grp.items():
        obj = _rot_y(obj, bx, bz, -theta + theta_bogie)   # 보기: 로커 회전 상쇄 (+ 추가 회전)
        rocker_grp[name] = (obj, col)
    for name, (obj, col) in rocker_grp.items():
        shapes[name] = (_rot_y(obj, px, pz, theta), col)

    # --- 프레임 고정부 (P2): 피벗 클램프 (레일을 아래에서 감쌈) | 고정 축 | 32005X (로커 판) | 내륜 스페이서 |
    # 32005X (바깥 판) | KM5 너트 + 와셔. 베어링은 회전 대칭이라 로커 각과 무관 (외형은 한 링으로)
    g = p.pivot_geometry()
    tw = ROCKER_TRB["width"]
    shapes["pivot_clamp"] = (parts["pivot_clamp"].translate((px, p.frame_half_w, pz)), COLORS["frame"])
    shapes["rocker_shaft"] = (parts["spindle"].translate((px, p.frame_half_w, pz)), COLORS["pivot"])
    y_t0, y_t1 = g["y_trb_in"] - tw / 2, g["y_trb_out"] - tw / 2
    shapes["rocker_bearing"] = (parts["trb"].translate((px, y_t0, pz)), COLORS["pivot"])
    shapes["rocker_bearing_out"] = (parts["trb"].translate((px, y_t1, pz)), COLORS["pivot"])
    shapes["rocker_spacer"] = (make_ring(p.spindle_d + 0.02, 30.0, y_t1 - (y_t0 + tw)).translate((px, y_t0 + tw, pz)),
                               COLORS["pivot"])
    shapes["spindle_nut"] = (make_ring(p.spindle_d + 0.02, 38.0, p.spindle_nut_w).translate((px, y_t1 + tw, pz)),
                             COLORS["pivot"])
    # 후방 범프 멈춤 (차체 고정): 레일 바깥 면 브래킷 + 우레탄 패드
    if p.cad_drive_unit:
        shapes["bump_stop"] = (parts["bump_stop"], COLORS["frame"])
        shapes["bump_pad"] = (parts["bump_pad"], COLORS["link"])

    sub = cq.Assembly(name=f"suspension_{tag}")
    for name, (obj, col) in shapes.items():
        if side < 0:
            obj = obj.mirror("XZ")
        sub.add(obj, name=f"{name}_{tag}", color=col)
    return sub


def build_assembly(p: SuspensionParams, theta_left: float = 0.0, theta_bogie: float = 0.0) -> cq.Assembly:
    """전체 서스펜션 조립체를 생성한다.

    Args:
        p: 설계 파라미터.
        theta_left: 좌측 로커 각도(rad). 우측 각도와 차동 바 각도는 기구학으로 결정.
        theta_bogie: 양쪽 보기의 로커 기준 추가 회전 (rad, 기본 0 = 평지 자세). 가동 범위 간섭 검토용.
    """
    phi, theta_right = (0.0, 0.0) if abs(theta_left) < 1e-9 else p.differential_response(theta_left)
    d = p.derived
    hb = BEARING_HOLDERS[12]

    parts: Dict[str, cq.Workplane] = {
        "rocker_plate": make_rocker_plate(p),
        "bogie_plate": make_bogie_plate(p),
        "pivot_clamp": make_pivot_clamp(p),
        "spindle": make_spindle(p),
        "trb": make_ring(ROCKER_TRB["d"], ROCKER_TRB["od"], ROCKER_TRB["width"]),
        "shaft_collar": make_shaft_collar(p),
        "wheel": make_wheel(p),
        "wheel_drive": make_drive_wheel(p),
        "diff_bar": make_diff_bar(p),
        "diff_post": make_diff_post(p),
        "link_rod": make_link_rod(p),
        "rocker_box_plate": make_rocker_box_plate(p),
        "seat_spacer": make_seat_spacer(p),
        "bogie_bearing": make_ring(BOGIE_BEARING["d"], BOGIE_BEARING["od"], BOGIE_BEARING["width"]),
        "front_fork": make_front_fork(p),
        "standoff": make_standoff(p),
        "standoff_in": make_standoff(p, d["y_inner_fork_in"] - (d["y_rocker_in"] + p.plate_t)),
        "axle_holder": make_axle_holder(p),
        "idler_spacer": make_spacer(p, p.wheel_gap - p.pivot_block_t),
        "idler_washer": make_spacer(p, p.idler_washer_t),
        "idler_bearing": make_bearing_pair(p.axle_d, idler_bearing_gap(p)),
    }
    parts["bogie_shaft"] = make_bogie_shaft(p)
    parts["bogie_shaft_len"] = bogie_shaft_length(p)
    parts["wheel_shaft_F"] = make_wheel_shaft(p, wheel_shaft_span(p, "F")[1])
    parts["wheel_shaft_B"] = make_wheel_shaft(p, wheel_shaft_span(p, "M")[1])
    parts["wheel_bearing"] = make_wheel_bearing(p)
    parts["bearing_housing"] = make_wheel_bearing_housing(p)
    parts["drive_unit"] = make_drive_unit(p)
    parts["coupling"] = make_coupling(p)
    y_r, y_b = p.rocker_stop_pin_y(), p.bogie_stop_pin_y()
    parts["stop_pin_rocker"] = cq.Workplane("XZ").circle(p.swing_pin_d / 2).extrude(-(y_r[1] - y_r[0]))
    parts["stop_pin_bogie"] = cq.Workplane("XZ").circle(p.swing_pin_d / 2).extrude(-(y_b[1] - y_b[0]))
    parts["bump_stop"], parts["bump_pad"] = make_bump_stop(p)
    parts["bogie_outer_plate"] = make_bogie_outer_plate(p)
    parts["bogie_standoff"] = make_standoff(p, p.bogie_standoff_len, p.bogie_standoff_d)
    parts["rod_end_ball"] = make_rod_end_ball(p)
    parts["diff_eye"] = make_diff_eye_outer(p)
    parts["axle_mb"] = make_axle(p)
    parts["axle_mb_len"] = idler_axle_length(p)

    asm = cq.Assembly(name="rocker_bogie_suspension")
    for name, obj in make_frame(p).items():
        asm.add(obj, name=name, color=COLORS["frame"])
    asm.add(_side(p, +1.0, theta_left, parts, theta_bogie), name="left")
    asm.add(_side(p, -1.0, theta_right, parts, theta_bogie), name="right")

    # 차동 바 + 포스트 + 링크
    xd = d["x_diff_pivot"]
    asm.add(parts["diff_post"].translate((xd, 0, p.z_frame_top_rail + p.frame_profile / 2)),
            name="diff_post", color=COLORS["frame"])
    bar_loc = cq.Location(cq.Vector(xd, 0, p.z_diff_bar), cq.Vector(0, 0, 1), math.degrees(phi))
    asm.add(parts["diff_bar"], name="diff_bar", color=COLORS["diff"], loc=bar_loc)
    # 차동 바 홀더 BGRBB6001DD: 플랜지가 바 윗면 (+Y 축 → −Z 로 돌려 몸통이 아래로)
    holder = (make_bearing_holder(12).rotate((0, 0, 0), (1, 0, 0), -90)
              .translate((0, 0, p.diff_holder_top_z - p.z_diff_bar)))
    asm.add(holder, name="diff_holder", color=COLORS["frame"], loc=bar_loc)
    # 홀더 안 6001 ×2 — 포스트 Ø12 핀 위, 기둥 끝 ↔ 아래 베어링 내륜 스페이서
    z_hb = diff_holder_bottom_z(p)
    asm.add(make_bearing_pair(12, holder_bearing_gap(12), "XY").translate((xd, 0, z_hb + hb["l"])),
            name="diff_bearing", color=COLORS["pivot"])
    asm.add(make_spacer(p, 2 + hb["l"], 12, 16.0).rotate((0, 0, 0), (1, 0, 0), 90)
            .translate((xd, 0, z_hb - 2)), name="diff_spacer", color=COLORS["pivot"])
    # 위 베어링 내륜 → 홀더 윗면 + 1 스페이서 | STWN12 스냅링: 차동 바가 핀에서 위로 빠지지 않게
    z_ht = z_hb + hb["L"]
    asm.add(make_spacer(p, hb["l"] + 1, 12, 16.0).rotate((0, 0, 0), (1, 0, 0), 90)
            .translate((xd, 0, z_ht - hb["l"])), name="diff_spacer_top", color=COLORS["pivot"])
    ring = (cq.Workplane("XY").circle(p.diff_ring_groove_d / 2 + p.diff_ring_b)
            .circle(p.diff_ring_groove_d / 2).extrude(p.diff_ring_t))
    asm.add(ring.translate((xd, 0, z_ht + 1)), name="diff_ring", color=COLORS["pivot"])
    half = d["diff_bar_half_len"]
    for side in (+1.0, -1.0):   # 바 끝 GE8E 외륜 (바와 함께 회전)
        asm.add(parts["diff_eye"].translate((0, side * half, 0)), name=f"diff_eye_{'L' if side > 0 else 'R'}",
                color=COLORS["pivot"], loc=bar_loc)
    for side, th in ((+1.0, theta_left), (-1.0, theta_right)):
        ux, uz = p.upright_top(th)
        uy = side * d["y_diff_link"]
        bx = xd - side * half * math.sin(phi)
        by = side * half * math.cos(phi)
        bz = p.z_diff_bar
        # 로드: 바 끝단 → 상방 암 끝 방향으로 정렬
        v = cq.Vector(ux - bx, uy - by, uz - bz)
        yaw = math.degrees(math.atan2(v.y, v.x))
        pitch = -math.degrees(math.atan2(v.z, math.hypot(v.x, v.y)))
        loc = (cq.Location(cq.Vector(bx, by, bz))
               * cq.Location(cq.Vector(), cq.Vector(0, 0, 1), yaw)
               * cq.Location(cq.Vector(), cq.Vector(0, 1, 0), pitch))
        asm.add(parts["link_rod"], name=f"link_{'L' if side > 0 else 'R'}",
                color=COLORS["link"], loc=loc)
    return asm


# ---------------------------------------------------------------------------
# 내보내기
# ---------------------------------------------------------------------------
def export_all(p: SuspensionParams, out: Path, theta_left_deg: float = 0.0) -> Dict[str, float]:
    """STEP/STL/DXF/SVG 를 out 디렉터리에 내보내고 부품 질량(kg)을 반환한다."""
    out.mkdir(parents=True, exist_ok=True)
    (out / "parts").mkdir(exist_ok=True)
    (out / "dxf").mkdir(exist_ok=True)

    singles = {
        "rocker_plate": make_rocker_plate(p),
        "bogie_plate": make_bogie_plate(p),
        "bogie_outer_plate": make_bogie_outer_plate(p),
        "pivot_clamp": make_pivot_clamp(p),
        "rocker_spindle": make_spindle(p),
        "bogie_shaft": make_bogie_shaft(p),
        "diff_bar": make_diff_bar(p),
        "diff_post": make_diff_post(p),
        "link_rod": make_link_rod(p),
        "front_fork": make_front_fork(p),
        "rocker_box_plate": make_rocker_box_plate(p),
        "seat_spacer": make_seat_spacer(p),
        "wheel_ref": make_wheel(p),
        "wheel_drive_ref": make_drive_wheel(p),
        "wheel_shaft": make_wheel_shaft(p, wheel_shaft_span(p, "F")[1]),
        "wheel_bearing_housing": make_wheel_bearing_housing(p),
        "drive_unit_ref": make_drive_unit(p),
        "bump_stop": make_bump_stop(p)[0],
    }
    masses: Dict[str, float] = {}
    for name, obj in singles.items():
        cq.exporters.export(obj, str(out / "parts" / f"{name}.step"))
        rho = (p.bogie_density_g_cm3 if name in ("bogie_plate", "bogie_outer_plate", "pivot_clamp")
               else 7.85 if name in ("rocker_spindle", "bogie_shaft", "wheel_shaft") else p.density_g_cm3)
        masses[name] = obj.val().Volume() / 1000.0 * rho / 1000.0

    # 2D 가공 도면: XZ 평면 플레이트 외형 → XY 로 회전 후 DXF
    for name in ("rocker_plate", "bogie_plate", "bogie_outer_plate", "front_fork", "rocker_box_plate"):
        t = p.bogie_plate_t if name.startswith("bogie") else p.plate_t
        # X축 기준 -90° 회전: (x, y, z) → (x, z, -y) — 높이 Z 가 도면 +Y 로, 두께가 +Z 로
        flat = singles[name].rotate((0, 0, 0), (1, 0, 0), -90)
        # section() 은 작업평면 법선 기준이므로 XY 작업평면에 다시 올린다
        section = cq.Workplane("XY").add(flat.val()).section(t / 2)   # 단일 두께 판, 홀 포함
        cq.exporters.exportDXF(section, str(out / "dxf" / f"{name}.dxf"))
    # 차동 바는 XY 평면 판 (두께 중심 Z 0)
    cq.exporters.exportDXF(singles["diff_bar"].section(0.0), str(out / "dxf" / "diff_bar.dxf"))

    asm = build_assembly(p, math.radians(theta_left_deg))
    asm.save(str(out / "rocker_bogie_assembly.step"))
    compound = asm.toCompound()
    cq.exporters.export(cq.Workplane().add(compound), str(out / "rocker_bogie_assembly.stl"),
                        tolerance=0.5, angularTolerance=0.3)

    # CadQuery SVG 투영은 화면 상하가 반전되어 출력됨 → render_png 에서 보정
    view_shape = cq.Workplane().add(compound)
    views = {
        "iso": (1.0, -1.2, 0.8),
        "side": (0.0, -1.0, 0.0),
        "front": (1.0, 0.0, 0.0),
        "top": (0.0, 0.0, 1.0),
    }
    for vname, direction in views.items():
        cq.exporters.export(
            view_shape, str(out / f"rocker_bogie_{vname}.svg"),
            opt={"width": 1400, "height": 900, "projectionDir": direction,
                 "showHidden": False, "strokeWidth": 0.6, "marginLeft": 40, "marginTop": 40})
    return masses


def render_png(out: Path) -> None:
    """SVG 뷰를 PNG 로 변환한다 (cairosvg 필요)."""
    import cairosvg  # 지연 import: 선택 의존성

    from PIL import Image, ImageOps

    # 기준 형상으로 검증한 보정 (exporter 출력은 상하 반전, 축 정렬 뷰는 축이 뒤바뀜)
    #   iso  : 상하 반전만
    #   side : 상하 반전 후 전치   → Z 상방, +X(전방) 우측
    #   front: 상하 반전 후 역전치 → Z 상방, +Y(좌측) 우측 (전방에서 본 모습)
    #   top  : 원본 유지           → +X 우측, +Y 상방
    for svg in out.glob("rocker_bogie_*.svg"):
        png = svg.with_suffix(".png")
        cairosvg.svg2png(url=str(svg), write_to=str(png),
                         output_width=1400, background_color="white")
        img = Image.open(png)
        if svg.stem.endswith("_top"):
            pass
        elif svg.stem.endswith("_side"):
            img = ImageOps.flip(img).transpose(Image.Transpose.TRANSPOSE)
        elif svg.stem.endswith("_front"):
            img = ImageOps.flip(img).transpose(Image.Transpose.TRANSVERSE)
        else:
            img = ImageOps.flip(img)
        img.save(png)


def main() -> None:
    """CLI 진입점."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pose", type=float, default=0.0, help="좌측 로커 각도(deg)")
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "output")
    args = ap.parse_args()
    p = SuspensionParams()
    masses = export_all(p, args.out, args.pose)
    for k, v in masses.items():
        print(f"{k:14s}: {v:6.3f} kg")
    try:
        render_png(args.out)
    except ImportError:
        print("cairosvg 미설치: PNG 변환 생략")


if __name__ == "__main__":
    main()
