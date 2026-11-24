"""1단계 팔 J2·J3 시험대 고정구 (docs/stage1-test-bench.md, BOM TS-01).

    python -m orchard_rover.stage1_bench      # output/stage1/bench.step, bench.png, bench_summary.txt

좌표는 팔 좌표계 그대로다 (arm_assembly): X = 팔 전개 방향, Y = 관절 축, Z = 위, J2 축 = 원점.
팔 부품은 arm_assembly.build_arm(j2_adapter=False) 에서 1단계에 사는 부품만 고른다 (J2, 상완, J3, 전완판).
J4 이후와 전완 연결 브라켓 (3단계) 대신 강 평철 토크 암 (더미 전완) 을 전완판 +Y 면에 단다.

고정구:
  base_plate   받침판. 작업대 위에 C 클램프 4개로 고정. 팔은 작업대 끝 (X 350) 밖으로 나간다
  upright      J2 어댑터 대용 수직판 (Y −10..0, J1 브라켓과 같은 체결: 보어 Ø40, 링 M5 ×8, 모터 M5 ×4)
  gusset_l/r   수직판 +Y 면 (모터 쪽) 삼각 보강
  gs_post      가스 스프링 베이스 기둥 + base_joint.make_gs_clevis (팔 좌표 gs_base, 가스 스프링 평면)
  catch_post   J2 −20° 아래 받침 (고무 패드 자리). J2 가 −20° 를 넘으면 상완이 닿는다
  floor_anchor 토크 암 걸이 아래 바닥 고정점 (S형 로드셀 + 와이어). 정지 토크·브레이크 시험용

질량·하중 계산 (dummy_load_plan) 은 mass_budget 의 질량 시트를 쓴다. 값은 시트와 같이 `잠정`이다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Dict, List, Tuple

import cadquery as cq

from orchard_rover.arm_assembly import (PLATE_T, RING_BOLT_CLEAR_D, UPPER_LEN, _cut_y, build_arm, gas_spring_y,
                                        ring_bolt_points, upper_plate_y)
from orchard_rover.arm_pose_render import place, stage_of
from orchard_rover.base_joint import BaseJointParams, make_gs_clevis
from orchard_rover.shoulder_joint import ADAPTER_BORE_D, ADAPTER_T, ShoulderParams, elbow_params, joint_stack_length
from orchard_rover.transport_check import J2_ORIGIN, gas_spring_posed
from orchard_rover.wrist_joint import WristParams

G = 9.81
RHO_ST = 7.85e-6          # kg/mm³
COLLIDE_VOL = 1.0         # mm³, motion_check 과 같은 간섭 판정
# 1단계에 있는 팔 부품 (이름 접두). fore_offset_bracket·j4_* 는 3단계라 뺀다
STAGE1_PREFIX = ("J2_", "J3_", "upper_", "gs_anchor_arm", "fore_plate_J3")
# 가스 스프링 원통은 두 앵커 중심 사이 모델이라 앵커와는 늘 겹친다 (motion_check.SPRING_ANCHORS 와 같은 처리)
SPRING_ANCHORS = ("gs_clevis", "gs_anchor_arm")


@dataclass(frozen=True)
class BenchParams:
    axis_h: float = 600.0             # 받침판 상면 → J2 축. J3 ±120° (J2 0°) 에서 토크 암이 받침판에 닿지 않는 높이
    base_t: float = 15.0
    base_x: Tuple[float, float] = (-250.0, 350.0)   # X 350 = 작업대 끝
    base_y: Tuple[float, float] = (-130.0, 230.0)
    upright_half_w: float = 110.0     # 링 하우징 반경 82.5 + 여유, 거셋 자리
    gusset_t: float = 12.0
    gusset_depth: float = 200.0       # +Y 방향 (J2 모터·전단 뒤로 약 250)
    gusset_top: float = -150.0        # 거셋 꼭짓점 Z (J2 축 아래)
    clevis_pin_z: float = 40.0        # make_gs_clevis 받침 하면 → 핀
    catch_x: Tuple[float, float] = (280.0, 320.0)
    catch_top: float = -205.0         # J2 −20° 에서 상완 최저 약 −191 (J3 측판). −25° 에서는 닿는다
    ta_x: Tuple[float, float] = (565.0, 1080.0)     # 토크 암 X (J3 모터·커넥터 X 541 밖, 전완판 끝 670 안쪽에서 체결)
    ta_h: float = 50.0                # 토크 암 높이 (Z)
    ta_t: float = 12.0                # 두께 (Y), 강 평철 50×12
    hang_x: float = 1050.0            # 추 걸이 = ISO 플랜지 위치 (mass_budget.X_FLANGE)
    comp_x: float = 400.0             # J2 보상 추 걸이 (상완 레일에 슬링)
    table_drop: float = 750.0         # 받침판 하면 → 바닥 (작업대 높이 어림)


# ---------------------------------------------------------------------------
# 팔 부품 (1단계)
# ---------------------------------------------------------------------------
def _walk(asm: cq.Assembly, loc: cq.Location, out: Dict[str, cq.Shape]) -> None:
    for ch in asm.children:
        l = loc * ch.loc if ch.loc is not None else loc
        if ch.obj is not None:
            shp = ch.obj.val() if isinstance(ch.obj, cq.Workplane) else ch.obj
            out[ch.name] = shp.moved(l)
        _walk(ch, l, out)


@lru_cache(maxsize=1)
def stage1_arm_parts() -> Dict[str, Tuple[int, cq.Shape]]:
    """1단계 팔 부품: 이름 → (체인 단계, 홈 자세 형상). J2 어댑터는 수직판이 대신한다."""
    shapes: Dict[str, cq.Shape] = {}
    _walk(build_arm(j2_adapter=False), cq.Location(), shapes)
    return {n: (stage_of(n), s) for n, s in shapes.items() if n.startswith(STAGE1_PREFIX)}


def forearm_face_y() -> float:
    """전완판 +Y 면 = J3 모터 전면 Y (arm_assembly.build_arm 의 y_j3_face)."""
    return upper_plate_y(ShoulderParams()) + PLATE_T + joint_stack_length(elbow_params())


def forearm_plate_end_x() -> float:
    """전완판 끝 X (arm_assembly.make_forearm 의 x_br)."""
    w = WristParams(x_j3=UPPER_LEN, x_flange=UPPER_LEN + 450 + 100)
    return UPPER_LEN + w.j4_offset - PLATE_T


# ---------------------------------------------------------------------------
# 고정구
# ---------------------------------------------------------------------------
def _box(x: Tuple[float, float], y: Tuple[float, float], z: Tuple[float, float]) -> cq.Workplane:
    return (cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0])
            .translate(((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, (z[0] + z[1]) / 2)))


def make_upright(b: BenchParams) -> cq.Workplane:
    """J2 어댑터 대용 수직판 (Al 6061 10t, Y −10..0). base_joint.make_shoulder_bracket 과 같은 체결 패턴."""
    p2 = ShoulderParams()
    w, h = b.upright_half_w, b.axis_h
    pl = (cq.Workplane("XZ").center(0, -h / 2).rect(2 * w, h).extrude(-ADAPTER_T)
          .union(cq.Workplane("XZ").circle(w).extrude(-ADAPTER_T))
          .translate((0, -ADAPTER_T, 0)))
    pl = _cut_y(pl, [(0, 0)], ADAPTER_BORE_D)
    pl = _cut_y(pl, [(sx * 23.57, sz * 23.57) for sx in (1, -1) for sz in (1, -1)], 5.2)
    pl = _cut_y(pl, ring_bolt_points(p2, 0.0, 0.0), RING_BOLT_CLEAR_D)
    # 바닥 체결 날개 (받침판 M8 ×4) 는 거셋 발이 겸한다
    return pl


def make_gusset(b: BenchParams, x0: float) -> cq.Workplane:
    """수직판 +Y 면 삼각 거셋 (YZ 평면, X x0..x0+t)."""
    z0 = -b.axis_h
    tri = (cq.Workplane("YZ").polyline([(0, z0), (b.gusset_depth, z0), (0, b.gusset_top)]).close()
           .extrude(b.gusset_t))
    return tri.translate((x0, 0, 0))


def make_gs_post(b: BenchParams) -> cq.Workplane:
    """가스 스프링 베이스: 기둥 (받침판 → 클레비스 받침) + base_joint.make_gs_clevis (J1 터릿 것과 같은 부품)."""
    bx, bz = ShoulderParams().gs_base
    y = gas_spring_y(ShoulderParams())
    jp = BaseJointParams()
    half = jp.clevis_gap / 2 + jp.clevis_t
    z_clevis = bz - b.clevis_pin_z
    post = _box((bx - 20, bx + 20), (y - half, y + half), (-b.axis_h, z_clevis))
    return post.union(make_gs_clevis(jp, b.clevis_pin_z).translate((bx, y, z_clevis)))


def make_catch_post(b: BenchParams) -> cq.Workplane:
    """J2 하한 받침 (40×40 기둥). Y 는 상완 측판·레일 폭 (측판 −Y 면 +1 ~ 레일 +Y 면)."""
    y0 = upper_plate_y(ShoulderParams())
    return _box(b.catch_x, (y0 + 1.0, y0 + PLATE_T + 30.0), (-b.axis_h, b.catch_top))


def make_torque_arm(b: BenchParams) -> cq.Workplane:
    """더미 전완 겸 토크 암: 강 평철 50×12, 전완판 +Y 면에 M8 ×4. 추 걸이 구멍 Ø13 (hang_x), 끝에서 30 간격 구멍 2개."""
    y = forearm_face_y()
    bar = _box(b.ta_x, (y, y + b.ta_t), (-b.ta_h / 2, b.ta_h / 2))
    bolts = [(x, z) for x in (b.ta_x[0] + 20, b.ta_x[0] + 70) for z in (-14.0, 14.0)]
    bar = _cut_y(bar, bolts, 9.0)
    return _cut_y(bar, [(b.hang_x, 0.0), (b.hang_x - 100.0, 0.0)], 13.0)


def make_floor_anchor(b: BenchParams) -> cq.Workplane:
    """바닥 고정점: 판 + 아이 (S형 로드셀 아래 고리). 걸이 바로 아래."""
    y = forearm_face_y() + b.ta_t / 2
    z_floor = -b.axis_h - b.base_t - b.table_drop
    plate = _box((b.hang_x - 50, b.hang_x + 50), (y - 50, y + 50), (z_floor, z_floor + 15))
    eye = (cq.Workplane("XZ").center(b.hang_x, z_floor + 45).circle(15).circle(7).extrude(6, both=True)
           .translate((0, y, 0)))
    web = _box((b.hang_x - 6, b.hang_x + 6), (y - 6, y + 6), (z_floor + 15, z_floor + 32))
    return plate.union(eye).union(web)


def fixture_parts(b: BenchParams = BenchParams()) -> Dict[str, cq.Shape]:
    """움직이지 않는 고정구 부품 (팔 좌표)."""
    w = b.upright_half_w
    parts = {
        "base_plate": _box(b.base_x, b.base_y, (-b.axis_h - b.base_t, -b.axis_h)),
        "upright": make_upright(b),
        "gusset_l": make_gusset(b, w - b.gusset_t),
        "gusset_r": make_gusset(b, -w),
        "gs_clevis": make_gs_post(b),
        "catch_post": make_catch_post(b),
        "floor_anchor": make_floor_anchor(b),
    }
    return {n: wp.val() for n, wp in parts.items()}


def moving_fixture(b: BenchParams = BenchParams()) -> Dict[str, Tuple[int, cq.Shape]]:
    """팔과 함께 움직이는 시험대 부품: 토크 암 (J3 와 함께, 단계 2)."""
    return {"torque_arm": (2, make_torque_arm(b).val())}


# ---------------------------------------------------------------------------
# 자세와 간섭
# ---------------------------------------------------------------------------
# 시험 자세 (J2, J3) deg. 모두 KF 금지 구역 (J2 + J3 ≤ −90) 밖. stage1-test-bench.md 3절 시험이 쓰는 자세
TEST_POSES: Dict[str, Tuple[float, float]] = {
    "P1_horizontal": (0.0, 0.0),        # J2·J3 최대 중력 (D8 정적, 브레이크, 정전 낙하)
    "P2_j2_low": (-20.0, 0.0),          # J2 하한
    "P3_d8_sweep": (35.0, -40.0),       # mass_budget.j2_demand sweep 최악 (스프링 포함 J2 부담 최대)
    "P4_brake_world30": (30.0, -30.0),  # j2_brake_check 최악 (J2 45°, 경사 −15° → 세계 30°) 의 중력 자세
    "P5_j2_up": (90.0, 0.0),
    "P6_j3_test": (90.0, -90.0),        # 상완 수직, 전완 수평: J3 단독 최대 중력 (J2 부담 거의 0)
    "P7_j3_down": (0.0, -85.0),
    "P8_j3_up": (0.0, 120.0),
    "P9_fold_up": (90.0, 120.0),
}


def posed(q: Tuple[float, float], b: BenchParams = BenchParams()) -> Dict[str, Tuple[str, cq.Shape]]:
    """자세 q 의 전체 형상: 이름 → (그룹, 형상). 그룹 fixture / arm / spring."""
    j = {"J2": q[0], "J3": q[1]}
    out: Dict[str, Tuple[str, cq.Shape]] = {n: ("fixture", s) for n, s in fixture_parts(b).items()}
    for n, (st, s) in {**stage1_arm_parts(), **moving_fixture(b)}.items():
        out[n] = ("arm", place(s, st, j))
    out["gas_spring"] = ("spring", gas_spring_posed(j).translate(-cq.Vector(*J2_ORIGIN)))
    return out


def _bb_overlap(a: cq.BoundBox, c: cq.BoundBox) -> bool:
    return not (a.xmin > c.xmax or c.xmin > a.xmax or a.ymin > c.ymax or
                c.ymin > a.ymax or a.zmin > c.zmax or c.zmin > a.zmax)


def _volume(a: cq.Shape, c: cq.Shape) -> float:
    if not _bb_overlap(a.BoundingBox(), c.BoundingBox()):
        return 0.0
    return a.intersect(c).Volume()


def interferences(q: Tuple[float, float], b: BenchParams = BenchParams()) -> List[Tuple[str, str, float]]:
    """자세 q 에서 간섭 (부피 > COLLIDE_VOL) 목록.

    검사 쌍: 고정구 ↔ 팔·토크 암·가스 스프링, 토크 암 ↔ 팔 부품. 가스 스프링 ↔ 앵커 (클레비스, 상완 스터드) 는 뺀다.
    고정구끼리, 팔끼리 (arm_check·motion_check 범위) 는 보지 않는다.
    """
    parts = posed(q, b)
    fixture = {n: s for n, (g, s) in parts.items() if g == "fixture"}
    moving = {n: s for n, (g, s) in parts.items() if g != "fixture"}
    hits = []
    for fn, fs in fixture.items():
        for mn, ms in moving.items():
            if mn == "gas_spring" and fn in SPRING_ANCHORS:
                continue
            v = _volume(fs, ms)
            if v > COLLIDE_VOL:
                hits.append((fn, mn, v))
    ta = moving["torque_arm"]
    for mn, ms in moving.items():
        if mn in ("torque_arm",):
            continue
        v = _volume(ta, ms)
        if v > COLLIDE_VOL:
            hits.append(("torque_arm", mn, v))
    return hits


# ---------------------------------------------------------------------------
# 추 계획과 합격 기준 수치 (stage1-test-bench.md 의 값은 여기서 나온다)
# ---------------------------------------------------------------------------
def torque_arm_mass(b: BenchParams = BenchParams()) -> Tuple[float, float]:
    """(토크 암 질량 kg, CG X mm). 구멍 무시."""
    m = (b.ta_x[1] - b.ta_x[0]) * b.ta_h * b.ta_t * RHO_ST
    return m, (b.ta_x[0] + b.ta_x[1]) / 2


def dummy_load_plan(b: BenchParams = BenchParams()) -> Dict[str, float]:
    """3단계 전체 팔 (툴 3 kg) 의 J2·J3 중력 토크를 1단계 시험대에서 재현하는 추 (kg).

    완전 팔의 J2 모멘트는 A·cosφ + M3·cos(φ+θ3) 꼴이다 (mass_budget.pose_moment, J5 = 0). 걸이 추로 M3 (J3 정적)를,
    상완 보상 추로 A 를 맞추면 J5 = 0 인 모든 (J2, J3) 자세에서 같은 토크가 된다. 가스 스프링은 실물을 단다.
    hang_kg: 걸이 (X hang_x) 추, comp_kg: 상완 슬링 (X comp_x) 추.
    *_req: D8 필요 토크 (동적 ×1.5) 를 정적으로 거는 추. J2 는 스프링을 뗀 수평 자세에서 중력 = 필요 토크.
    *_brake_*: J2 브레이크 시험 (스프링 뗌, 수평) 추.
    """
    from orchard_rover import arm_check as ac
    from orchard_rover import mass_budget as mb
    k = 1000.0 / G     # N·m → kg·mm
    items = [i for i in mb.items() if i.joint in ("J2", "J3") and i.body in ("j2", "j3")]
    j3_items = [i for i in items if i.body == "j3"]
    m_ta, x_ta = torque_arm_mass(b)
    m3_target = mb.static_torques()["J3"]
    m2_target = mb.moment_full()
    lever_h = b.hang_x - UPPER_LEN
    m3_bench = sum(i.total * (i.x - UPPER_LEN) for i in j3_items) + m_ta * (x_ta - UPPER_LEN)
    hang = (m3_target * k - m3_bench) / lever_h
    a_target = (m2_target - m3_target) * k
    a_bench = (sum(i.total * i.x for i in items if i.body == "j2")
               + (sum(i.total for i in j3_items) + m_ta + hang) * UPPER_LEN)
    comp = (a_target - a_bench) / b.comp_x
    req = mb.required_torques()
    hang_req = (req["J3"] * k - m3_bench) / lever_h
    brake = ac.j2_brake_check()
    brake_normal_1p5 = 1.5 * brake["load_normal"]
    # 스프링을 떼면 스프링 자체 무게 모멘트 (시트의 팔 쪽 등가) 도 빠지므로 보상 추에 더한다
    spring_kgmm = sum(i.total * i.x for i in items if i.name.startswith("gas_spring"))
    return {
        "j3_target_nm": m3_target, "j2_target_nm": m2_target, "torque_arm_kg": m_ta,
        "stage1_moving_kg": sum(i.total for i in items) + m_ta,
        "hang_kg": hang, "comp_kg": comp,
        "hang_req_kg": hang_req,                                  # J3 D8 필요 토크 53 N·m 시연 (P6)
        "comp_nospring_kg": comp + spring_kgmm / b.comp_x,     # 스프링 뗀 정격 (J2 브레이크 스프링 상실 109.3)
        "comp_req_nospring_kg": comp + ((req["J2"] - m2_target) * k + spring_kgmm) / b.comp_x,   # J2 110.8, P1
        "j2_brake_spring_lost_nm": brake["load_spring_lost"],
        "j2_brake_normal_1p5_nm": brake_normal_1p5,
        "comp_brake_1p5_kg": comp + ((brake_normal_1p5 - m2_target) * k + spring_kgmm) / b.comp_x,
    }


# 출력축 기준 기동 마찰 (경험식 어림, `잠정`). 값은 arm_check.SEAL_FRICTION 하나에 두고 실측 (T1-01) 으로 바꾼다.
# J2·J3 출력 베어링은 비접촉 2RZ (2026-11-07). 시험대는 2RZ 기본안과 비교용 접촉 2RS1 을 둘 다 잰다 (T1-01)
BENCH_JOINTS = ("J2", "J3")


def seal_adjusted_margins() -> Dict[str, Dict[str, float]]:
    """D8 여유비: 씰 없음 (ratio_no_seal), 2RZ 기본안 (ratio_with_seal, 판정), 비교용 접촉 2RS1 (ratio_contact_2rs1).

    sealing-design.md 5절 방식 (용량 − 기동 마찰) / 필요. 판정값은 arm_check.joint_margins 의 ratio 와 같다.
    """
    from orchard_rover.arm_check import CONTACT_2RS1_START_NM, joint_margins
    m = joint_margins()
    out = {}
    for j in BENCH_JOINTS:
        r = m[j]
        out[j] = {"capacity": r["capacity"], "required": r["required"], "ratio_no_seal": r["ratio_no_seal"],
                  "seal_start_nm": r["seal_friction"], "ratio_with_seal": r["ratio"],
                  "contact_2rs1_start_nm": CONTACT_2RS1_START_NM[j],
                  "ratio_contact_2rs1": (r["capacity"] - CONTACT_2RS1_START_NM[j]) / r["required"],
                  "max_seal_start_nm": r["capacity"] - r["required"]}   # T1-01 실측 기동 마찰 합격 상한
    return out


def pass_criteria(b: BenchParams = BenchParams()) -> Dict[str, float]:
    """시험 합격 기준과 비교값. 모두 기존 목표 (D7, D8, D9, S19) 와 arm_check 계산에서 나온다. 낮추지 않는다."""
    from orchard_rover import arm_check as ac
    from orchard_rover import mass_budget as mb
    br = ac.j2_brake_check()
    h = ac.holdup_design()
    d2, d3 = ac.JOINT_DRIVES["J2"], ac.JOINT_DRIVES["J3"]
    st = mb.static_torques()
    tip = mb.X_FLANGE + mb.TIP_OFFSET
    arcmin = math.radians(10.0 / 60.0)
    v_min = ac.j2_full_speed_min_bus_v()
    return {
        "d8_min_ratio": 1.0,
        "j2_required_nm": mb.required_torques()["J2"], "j3_required_nm": mb.required_torques()["J3"],
        "j2_capacity_calc_nm": d2.capacity(), "j3_capacity_calc_nm": d3.capacity(),
        # 브레이크: test_arm_check 와 같은 기준 (일반 1.5, 스프링 상실 1.0)
        "j2_brake_out_min_normal_nm": 1.5 * br["load_normal"],
        "j2_brake_out_min_spring_lost_nm": br["load_spring_lost"],
        "j2_brake_motor_min_nm": max(1.5 * br["load_normal"], br["load_spring_lost"]) / d2.ratio,
        "j2_brake_calc_out_nm": br["brake_out_nm"],
        "j3_brake_out_min_nm": 1.5 * st["J3"],                 # (제안) J2 와 같은 1.5 규칙
        "j3_brake_calc_out_nm": d3.brake_nm * d3.ratio,
        # 정전 (D9)
        "d9_drift_limit_mm": ac.DRIFT_LIMIT_MM,
        "tip_lever_mm": tip, "hang_lever_j2_mm": b.hang_x, "hang_lever_j3_mm": b.hang_x - UPPER_LEN,
        "brake_grip_assumed_s": ac.ARM_BRAKE_ENGAGE_S, "aux_hold_assumed_s": ac.AUX_HOLD_S,
        "holdup_required_s": h["summary"]["t_required_s"], "holdup_design_s": h["summary"]["t_design_s"],
        "holdup_calc_s": h["summary"]["t_achieved_s"], "max_free_fall_s": h["summary"]["max_free_fall_s"],
        "j2_hold_power_calc_w": ac.hold_power_w("J2"), "j3_hold_power_calc_w": ac.hold_power_w("J3"),
        "backdrive_fraction_calc": ac.BACKDRIVE_FRACTION,
        # 버스 전압
        "j2_min_bus_v_calc": v_min, "j2_bus_nominal_v": ac.MAIN_BUS_V, "j2_bus_min_v": ac.MAIN_BUS_MIN_V,
        "j2_speed_deg_s": d2.speed_deg_s,
        "j2_speed_at_min_bus_deg_s": d2.speed_deg_s * min(1.0, ac.MAIN_BUS_MIN_V / v_min),
        # D7
        "backlash_max_arcmin": 10.0,
        "backlash_max_mm_at_hang_j3": arcmin * (b.hang_x - UPPER_LEN),
        "backlash_max_mm_at_comp_j2": arcmin * b.comp_x,
        "eta_min": ac.ETA, "j2_prestage_eta_calc": d2.pre_eta,
        "q10_tolerance": 0.15,
    }


# ---------------------------------------------------------------------------
# 내보내기
# ---------------------------------------------------------------------------
COLORS = {"fixture": cq.Color(0.45, 0.45, 0.5), "arm": cq.Color(0.85, 0.3, 0.3), "spring": cq.Color(0.2, 0.7, 0.3)}


def build_bench(q: Tuple[float, float] = (0.0, 0.0), b: BenchParams = BenchParams()) -> cq.Assembly:
    asm = cq.Assembly(name="stage1_bench")
    for n, (g, s) in posed(q, b).items():
        color = cq.Color(0.95, 0.75, 0.1) if n == "torque_arm" else COLORS[g]
        asm.add(cq.Workplane().add(s), name=n, color=color)
    return asm


def summary_text(b: BenchParams = BenchParams()) -> str:
    plan, crit, seal = dummy_load_plan(b), pass_criteria(b), seal_adjusted_margins()
    lines = ["=== 1단계 J2·J3 시험대 (orchard_rover.stage1_bench) — 값은 질량 시트 기준 잠정 ===", "",
             "[추 계획] kg (mass_budget 툴 3 kg 팔을 재현)"]
    lines += [f"  {k:28s} {v:9.2f}" for k, v in plan.items()]
    lines += ["", "[D8 씰 기동 마찰 반영] (arm_check.SEAL_FRICTION, sealing-design.md 5절, 잠정)"]
    for j, r in seal.items():
        lines.append(f"  {j}: 용량 {r['capacity']:.1f} / 필요 {r['required']:.2f} = {r['ratio_no_seal']:.3f}"
                     f" → 2RZ 기동 마찰 {r['seal_start_nm']:.2f} 빼면 {r['ratio_with_seal']:.3f}"
                     f" (접촉 2RS1 {r['contact_2rs1_start_nm']:.2f} 이면 {r['ratio_contact_2rs1']:.3f}),"
                     f" 실측 기동 마찰 상한 {r['max_seal_start_nm']:.2f}")
    lines += ["", "[합격 기준·비교값]"]
    lines += [f"  {k:34s} {v:10.4g}" for k, v in crit.items()]
    return "\n".join(lines)


def export(out: Path, b: BenchParams = BenchParams()) -> None:
    out.mkdir(parents=True, exist_ok=True)
    asm = build_bench((0.0, 0.0), b)
    asm.save(str(out / "bench.step"))
    comp = cq.Workplane().add(asm.toCompound())
    svg = out / "bench.svg"
    cq.exporters.export(comp, str(svg), opt={"width": 1400, "height": 1000, "projectionDir": (1.0, -1.4, 0.7),
                                             "showHidden": False, "strokeWidth": 0.5})
    try:
        import cairosvg
        from PIL import Image, ImageOps
        png = out / "bench.png"
        cairosvg.svg2png(url=str(svg), write_to=str(png), output_width=1400, background_color="white")
        ImageOps.flip(Image.open(png)).save(png)
        svg.unlink()
    except ImportError:
        pass
    (out / "bench_summary.txt").write_text(summary_text(b) + "\n", encoding="utf-8")


if __name__ == "__main__":
    import sys
    sys.stdout.reconfigure(encoding="utf-8")
    export(Path(__file__).resolve().parents[1] / "output" / "stage1")
    print(summary_text())
