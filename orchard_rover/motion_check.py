"""관절 가동 범위 간섭 검토 — 부품 단위로 자세를 만들어 링크 간 간섭 부피를 구한다.

구동체 좌표계. 그룹:
  fixed  구동체 전체 + J1 고정부(베이스 플레이트·크로스멤버·모터·브레이크·드라이버·링·디스크·마운트판·크로스롤러)
  0~5    팔 체인 단계 (arm_pose_render.stage_of). 0 = J1 회전부(터릿·브라켓·클레비스·J1 출력 플랜지·출력축)
         + J2 고정부
  spring 가스 스프링 (J1·J2 자세에 따라 양 앵커 사이)
같은 그룹 쌍은 상대 운동이 없으므로 제외하고, 홈 자세에서 이미 맞닿은 쌍(관절 체결·끼워맞춤)도
관절을 따라 함께 도는 짝이므로 제외한다. 그 밖의 쌍은 간섭 부피 > 1 mm³ 이면 충돌.

판정:
  A. 단일 관절 스윕 (나머지 관절 0) — 한계 전 범위에서 충돌 0 이어야 함 (설계 결함)
  B. 조합 자세 — 충돌 자세는 모두 금지 구역 KEEP_OUT 안이어야 함 (경로 계획 G4 가 이 구역을 회피)
  C. 금지 구역 경계 바로 바깥 자세 — 구역 밖 충돌 0 이어야 함 (구역이 충분히 넓은지)
  D. 툴 구역 경계 바로 바깥 자세 (2026-11-08) — 충돌 0 이어야 함. main 은 툴 장착 (load_parts(with_tool=True))

구매품 외형 (WBS D11, 2026-11-06): 모터 후면 브레이크·드라이버·커넥터 (wrist_joint.rear_stack,
shoulder_joint.make_motor_driver) 가 부품으로 들어 있어 A·B·C 와 transport_check 에 함께 걸린다.
"""

from __future__ import annotations

import math
from itertools import combinations
from pathlib import Path
from typing import Dict, Iterable, List, Tuple

import cadquery as cq
import numpy as np

from orchard_rover.arm_assembly import build_arm
from orchard_rover.arm_pose_render import place, stage_of
from orchard_rover.base_joint import BaseJointParams, build_j1
from orchard_rover.rocker_bogie_cad import build_assembly as build_rover
from orchard_rover.rocker_bogie_params import SuspensionParams
from orchard_rover.shoulder_joint import ShoulderParams
from orchard_rover.transport_check import J2_ORIGIN, gas_spring_posed  # noqa: F401 (J2_ORIGIN 은 툴 순기구학에도 씀)

LIMITS = {"J1": (-180.0, 180.0), "J2": (-20.0, 90.0), "J3": (-120.0, 120.0),
          "J4": (-180.0, 180.0), "J5": (-110.0, 110.0), "J6": (-180.0, 180.0)}
# J1 회전부: 터릿 위 부품 + J1 감속기 출력 (출력 플랜지·칼라·핀·출력축, 2026-11-06). 디스크는 실제로 출력과 함께
# 돌지만 편심 공전이라 J1 축 회전으로 옮기면 링 핀과 거짓 간섭이 생긴다 → 고정부로 둔다 (출력 핀과는 홈 접촉 쌍)
J1_ROTATING = ("turret", "shoulder_bracket", "gs_clevis", "j1_output_flange", "j1_output_flange_collar",
               "j1_output_flange_pins", "j1_output_shaft")
SPRING_ANCHORS = ("gs_clevis", "gs_anchor_arm")
# 금지 구역 (2026-11-06, 잠정: G4 경로 계획·펌웨어 관절 감시 입력). 관절각 deg, 빠진 관절은 0.
# 조합·경계 자세 실측 (output/arm/motion_check.txt B·C) 으로 정했다. 둘 다 팔 ↔ 차체 (팔 자체 간섭 없음).
#   KF 앞·옆 (|J1| ≤ 90): 전완 앙각 J2 + J3 ≤ −90 → 프레임 기둥·로커판·베이스판·J1 구동부 드라이버.
#       −85 는 J1 −90~90 에서 충돌 없음, −95 부터 J1 ±45~90 에서 충돌.
#   KR 뒤 (|J1| > 90): 팔꿈치, J5 축 또는 손목 끝 (ISO 플랜지 테두리) 이 J2 축보다 120 mm 넘게 아래
#       → 차동 바·홀더·베어링·포스트·후방 크로스·링크.
#       2026-11-06: 팔꿈치·J5 축만 봤다. −96 (J2 30, J3 −85) 은 충돌 없음, −171 (J2 −20) 부터 충돌.
#       2026-11-07: J5 축은 −54 인데 플랜지가 차동 홀더에 닿는 자세 (J1 180, J2 45, J3 −120: 플랜지 끝 −186,
#       J2 40 은 J6 기어 ↔ 차동 바) 가 C 절에서 나와, 손목 끝을 J4·J5 까지 넣은 순기구학으로 더했다 (잠정).
KR_DROP = 120.0
X_J3_J5 = 422.0          # J3 축 → J5 축 (wrist_joint.wrist_axes forearm_len_j3_to_j5)
X_J5_FLANGE = 128.0      # J5 축 → ISO 플랜지 면 (flange_x 1050 − J5 922)
R_FLANGE = 31.5          # ISO 9409 플랜지 반경 (Ø63)


def wrist_tip_z(q: Dict[str, float]) -> float:
    """ISO 플랜지 테두리 최저점의 J2 축 기준 높이 mm. J2·J3·J4·J5 순기구학 (arm_pose_render.place 와 같은 부호:
    J2·J3·J5 + 는 올림, J4 는 전완축 롤). J1 은 높이에 영향 없음."""
    j2, j23 = math.radians(q.get("J2", 0.0)), math.radians(q.get("J2", 0.0) + q.get("J3", 0.0))
    j4, j5 = math.radians(q.get("J4", 0.0)), math.radians(q.get("J5", 0.0))
    z5 = 500.0 * math.sin(j2) + X_J3_J5 * math.sin(j23)
    dz = math.cos(j5) * math.sin(j23) + math.sin(j5) * math.cos(j4) * math.cos(j23)   # 플랜지 법선 Z 성분
    return z5 + X_J5_FLANGE * dz - R_FLANGE * math.sqrt(max(0.0, 1.0 - dz * dz))


def wrist_drop(q: Dict[str, float]) -> float:
    """팔꿈치·J5 축·손목 끝 (플랜지 테두리) 중 가장 낮은 점의 J2 축 기준 높이 mm (음수 = 아래)."""
    j2, j23 = math.radians(q.get("J2", 0.0)), math.radians(q.get("J2", 0.0) + q.get("J3", 0.0))
    z3 = 500.0 * math.sin(j2)
    return min(z3, z3 + X_J3_J5 * math.sin(j23), wrist_tip_z(q))


KEEP_OUT = (
    ("KF", "앞·옆 (|J1| ≤ 90) 에서 전완 앙각 J2 + J3 ≤ −90°",
     lambda q: abs(q.get("J1", 0.0)) <= 90.0 and q.get("J2", 0.0) + q.get("J3", 0.0) <= -90.0),
    ("KR", f"뒤 (|J1| > 90) 에서 팔꿈치, J5 축 또는 손목 끝 (ISO 플랜지 테두리) 이 J2 축 아래 {KR_DROP:.0f} mm 초과",
     lambda q: abs(q.get("J1", 0.0)) > 90.0 and wrist_drop(q) < -KR_DROP),
)

# ---------------------------------------------------------------------------
# 툴 끝까지 넣은 금지 구역 (2026-11-08 `잠정`, docs/tool-design.md). 팔만의 KF·KR 은 툴 (가위 337 mm) 이 차체·J1 탑에
# 닿는 자세를 놓친다 (output/tool/motion_check_tool.txt C 절 12 자세). 툴 축 위 점 (플랜지 ~ 날 끝) 을 반경 TOOL_R
# 원통으로 보고 아래 두 상자 중 하나에 들어가면 그 자세를 금지 구역에 넣는다. 이름은 J1 방향으로 KF (|J1| ≤ 90) / KR.
#   차체 상자 (구동체 좌표, J1 탑 제외 정적부 외곽): X −580~575, |Y| ≤ 591, Z ≤ 820 (로커판 상단)
#   J1 탑 상자 (J1 과 함께 도는 팔 좌표 X·Y, 구동체 Z): 터릿·브라켓·클레비스·J2 감속기·모터 커버
# 상자 값은 CAD 외곽 (tests/test_motion.py 가 대조), 여유 TOOL_ZONE_MARGIN
# ---------------------------------------------------------------------------
TOOL_LEN = 337.0                 # ISO 플랜지 면 → 날 끝 (tool_module.ToolParams x_tip − x_flange)
TOOL_R = 83.0                    # 툴 단면 최대 반경 (J6 축 기준, CAD 82.5. J6 롤 아무 각에서도 덮음)
TOOL_ZONE_MARGIN = 10.0
TOOL_SAMPLES = 8                 # 툴 축 위 점 수 (플랜지 ~ 날 끝)
CHASSIS_BOX = (-580.0, 575.0, 591.0, 820.0)          # X 최소, X 최대, |Y| 최대, Z 최대 (구동체 좌표)
TOWER_BOX = (-90.0, 90.0, -95.0, 285.0, 1050.0)     # 팔 좌표 X 최소·최대, Y 최소·최대, 구동체 Z 최대
J1_AXIS_XY = (300.0, 0.0)


def _rot(pts: np.ndarray, origin, axis: int, deg: float) -> np.ndarray:
    """점들을 origin 을 지나는 좌표축 (0 X, 1 Y, 2 Z) 둘레로 deg 회전 (오른손 법칙, arm_pose_render.place 와 같음)."""
    if abs(deg) < 1e-12:
        return pts
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    p = pts - np.asarray(origin, float)
    out = p.copy()
    out[:, i] = c * p[:, i] - s * p[:, j]
    out[:, j] = s * p[:, i] + c * p[:, j]
    return out + np.asarray(origin, float)


def tool_axis_points(q: Dict[str, float], n: int = TOOL_SAMPLES, j1: bool = True) -> np.ndarray:
    """툴 축 위 n 점 (ISO 플랜지 면 ~ 날 끝). j1=True 면 구동체 좌표, False 면 J1 요 전의 팔 좌표 (+ J2 원점 높이)."""
    x_fl = X_J5_FLANGE + 922.0
    pts = np.array([[x_fl + TOOL_LEN * k / (n - 1), 0.0, 0.0] for k in range(n)])
    x_j3, x_j5 = 500.0, 922.0
    pts = _rot(pts, (x_j5, 0, 0), 1, -q.get("J5", 0.0))
    pts = _rot(pts, (x_j3 + 100, 0, 0), 0, q.get("J4", 0.0))
    pts = _rot(pts, (x_j3, 0, 0), 1, -q.get("J3", 0.0))
    pts = _rot(pts, (0, 0, 0), 1, -q.get("J2", 0.0))
    if j1:
        pts = _rot(pts, (0, 0, 0), 2, q.get("J1", 0.0))
        return pts + np.asarray(J2_ORIGIN)
    return pts + np.array([0.0, 0.0, J2_ORIGIN[2]])


def tool_zone_hit(q: Dict[str, float], extra: float = 0.0) -> str:
    """툴 (반경 TOOL_R 원통) 이 차체 상자·J1 탑 상자에 들어가면 그 상자 이름 ('chassis' / 'tower'), 아니면 ''.
    extra: 여유를 더 넓혀 본다 (경계 바로 바깥 자세 고르기용)."""
    m = TOOL_R + TOOL_ZONE_MARGIN + extra
    w = tool_axis_points(q)
    x0, x1, yh, zt = CHASSIS_BOX
    if np.any((w[:, 0] >= x0 - m) & (w[:, 0] <= x1 + m) & (np.abs(w[:, 1]) <= yh + m) & (w[:, 2] <= zt + m)):
        return "chassis"
    a = tool_axis_points(q, j1=False)
    tx0, tx1, ty0, ty1, tz = TOWER_BOX
    if np.any((a[:, 0] >= tx0 - m) & (a[:, 0] <= tx1 + m) & (a[:, 1] >= ty0 - m) & (a[:, 1] <= ty1 + m)
              & (a[:, 2] <= tz + m)):
        return "tower"
    return ""


TOOL_KEEP_OUT = (
    ("KF", f"앞·옆 (|J1| ≤ 90) 에서 툴 (날 끝 {TOOL_LEN:.0f}, 반경 {TOOL_R:.0f} + {TOOL_ZONE_MARGIN:.0f}) 이 차체 상자 "
           f"(Z ≤ {CHASSIS_BOX[3]:.0f}) 또는 J1 탑 상자 안",
     lambda q: abs(q.get("J1", 0.0)) <= 90.0 and bool(tool_zone_hit(q))),
    ("KR", "뒤 (|J1| > 90) 에서 같은 툴 조건",
     lambda q: abs(q.get("J1", 0.0)) > 90.0 and bool(tool_zone_hit(q))),
)
WITH_TOOL = True                 # 운용은 툴 장착이 기본 → keep_out 기본값. 팔만 (툴 없음) 은 tool=False


def keep_out(q: Dict[str, float], tool: bool = None) -> List[str]:
    """자세 q 가 걸리는 금지 구역 이름 목록 (빈 목록 = 허용). tool (기본 WITH_TOOL): 툴 끝까지 넣은 조건도 본다."""
    tool = WITH_TOOL if tool is None else tool
    names = [k for k, _, f in KEEP_OUT if f(q)]
    if tool:
        names += [k for k, _, f in TOOL_KEEP_OUT if k not in names and f(q)]
    return names


MATE_TOL = 0.1          # 홈 자세 접촉 판정 (mm)
COLLIDE_VOL = 1.0       # 충돌 판정 간섭 부피 (mm³)

Part = Tuple[str, object, cq.Shape]   # (이름, 그룹, 홈 형상: 팔은 팔 좌표, 나머지는 구동체 좌표)


def _walk(asm: cq.Assembly, loc: cq.Location, out: Dict[str, cq.Shape]) -> None:
    for ch in asm.children:
        l = loc * ch.loc if ch.loc is not None else loc
        if ch.obj is not None:
            shp = ch.obj.val() if isinstance(ch.obj, cq.Workplane) else ch.obj
            out[ch.name] = shp.moved(l)
        _walk(ch, l, out)


def load_parts(with_enclosure: bool = True, with_tool: bool = False) -> List[Part]:
    """부품 목록. with_tool: 툴 모듈 (tool_module.build_tool, 단계 5) 을 더한다 (main 은 True, 시험 고정구는 팔만)."""
    p = SuspensionParams()
    rover: Dict[str, cq.Shape] = {}
    _walk(build_rover(p, 0.0), cq.Location(), rover)
    j1: Dict[str, cq.Shape] = {}
    _walk(build_j1(BaseJointParams(), p, ShoulderParams())[0], cq.Location(), j1)
    arm: Dict[str, cq.Shape] = {}
    _walk(build_arm(j2_adapter=False), cq.Location(), arm)
    parts: List[Part] = [(f"rover:{n}", "fixed", s) for n, s in rover.items()]
    parts += [(f"J1:{n}", 0 if n in J1_ROTATING else "fixed", s) for n, s in j1.items()]
    parts += [(n, stage_of(n), s) for n, s in arm.items()]
    if with_enclosure:
        # F11 배치 부품·J1 커버 (차체 고정) 와 팔 커버 (I2, 덮는 모터와 같은 단계). 2026-11-07
        from orchard_rover import enclosure as en
        parts += [(f"enc:{n}", "fixed", s) for n, s in en.static_shapes().items()]
        parts.append(("enc:J1_motor_cover", "fixed", en.make_j1_cover(p).val()))
        parts += [(n, stage_of(n), s.val()) for n, s in en.arm_covers().items()]
    if with_tool:
        from orchard_rover.tool_module import STAGE, build_tool
        parts += [(n, STAGE, o.val()) for n, (o, _) in build_tool().items()]
    return parts


def posed(parts: List[Part], q: Dict[str, float]) -> Dict[str, Tuple[object, cq.Shape]]:
    """자세 q 의 부품 형상 (구동체 좌표) + 가스 스프링."""
    org = cq.Vector(*J2_ORIGIN)
    out: Dict[str, Tuple[object, cq.Shape]] = {}
    for name, grp, shp in parts:
        if grp == "fixed":
            out[name] = (grp, shp)
        elif name.startswith("J1:"):           # 구동체 좌표 → J1 축 기준 요
            s = shp.translate(-org)
            out[name] = (grp, place(s, 0, {"J1": q.get("J1", 0)}).translate(org))
        else:
            out[name] = (grp, place(shp, grp, q).translate(org))
    out["gas_spring"] = ("spring", gas_spring_posed(q))
    return out


def _bb_overlap(a: cq.BoundBox, b: cq.BoundBox, tol: float = 0.0) -> bool:
    return not (a.xmin > b.xmax + tol or b.xmin > a.xmax + tol or a.ymin > b.ymax + tol or
                b.ymin > a.ymax + tol or a.zmin > b.zmax + tol or b.zmin > a.zmax + tol)


def mating_pairs(home: Dict[str, Tuple[object, cq.Shape]]) -> set:
    """홈 자세에서 서로 다른 그룹이면서 이미 맞닿은 쌍 (관절 체결부)."""
    bbs = {n: s.BoundingBox() for n, (_, s) in home.items()}
    mates = {frozenset((a, "gas_spring")) for a in home if a.split(":")[-1] in SPRING_ANCHORS}
    for a, b in combinations(home, 2):
        ga, gb = home[a][0], home[b][0]
        if ga == gb or not _bb_overlap(bbs[a], bbs[b], MATE_TOL):
            continue
        if home[a][1].distance(home[b][1]) < MATE_TOL:
            mates.add(frozenset((a, b)))
    return mates


def collisions(shapes: Dict[str, Tuple[object, cq.Shape]], mates: set) -> List[Tuple[float, str, str]]:
    bbs = {n: s.BoundingBox() for n, (_, s) in shapes.items()}
    hits = []
    for a, b in combinations(shapes, 2):
        ga, gb = shapes[a][0], shapes[b][0]
        if ga == gb or frozenset((a, b)) in mates or not _bb_overlap(bbs[a], bbs[b]):
            continue
        v = shapes[a][1].intersect(shapes[b][1]).Volume()
        if v > COLLIDE_VOL:
            hits.append((v, a, b))
    return sorted(hits, reverse=True)


def single_sweeps(step: float = 10.0) -> Iterable[Tuple[str, Dict[str, float]]]:
    for j, (lo, hi) in LIMITS.items():
        for a in np.arange(lo, hi + 1e-9, step):
            yield f"A:{j}", {j: float(a)}


def combo_poses() -> Iterable[Tuple[str, Dict[str, float]]]:
    for j2 in (-20.0, 0.0, 45.0, 90.0):
        for j3 in np.arange(-120.0, 121.0, 15.0):
            yield "B:J2xJ3", {"J2": j2, "J3": float(j3)}
    for j3 in (0.0, -120.0):
        for j4 in (0.0, 90.0, 180.0, -90.0):
            for j5 in np.arange(-110.0, 111.0, 22.0):
                yield "B:J3xJ4xJ5", {"J3": j3, "J4": j4, "J5": float(j5)}
    for j1 in np.arange(-180.0, 181.0, 45.0):
        for j2 in (-20.0, 0.0, 90.0):
            for j3 in (0.0, -120.0):
                yield "B:J1xJ2xJ3", {"J1": float(j1), "J2": j2, "J3": j3}


def boundary_poses() -> Iterable[Tuple[str, Dict[str, float]]]:
    """금지 구역 경계 바로 바깥 (허용 쪽) 자세. 모두 충돌이 없어야 구역이 충분하다."""
    for j1 in (-90.0, -45.0, 0.0, 45.0, 90.0):               # KF 경계: 앙각 −85, 그리고 J2 −20 의 위쪽 자세
        for j2, j3 in ((-20.0, -65.0), (0.0, -85.0), (35.0, -120.0), (-20.0, 0.0), (-20.0, 60.0), (-20.0, 120.0)):
            yield "C:KF", {"J1": j1, "J2": j2, "J3": j3}
    for j1 in (-135.0, 135.0, 180.0):                        # KR 경계: 손목 끝 −91 ~ −88, 그리고 위쪽 자세
        for j2, j3 in ((30.0, -65.0), (45.0, -95.0), (60.0, -120.0), (0.0, 0.0), (0.0, 60.0), (0.0, 120.0),
                       (-10.0, 30.0)):
            yield "C:KR", {"J1": j1, "J2": j2, "J3": j3}
    for j4, j5 in ((0.0, -60.0), (0.0, 60.0), (90.0, 110.0), (180.0, 60.0)):   # KR 경계에서 손목 (J1 180)
        for j2, j3 in ((0.0, 0.0), (45.0, -95.0), (60.0, -120.0)):
            q = {"J1": 180.0, "J2": j2, "J3": j3, "J4": j4, "J5": j5}
            if not keep_out(q):
                yield "C:KRxJ4xJ5", q
    for j4 in (0.0, 90.0, 180.0, -90.0):                     # KF 경계에서 손목 (J1 0)
        for j5 in (-110.0, 0.0, 110.0):
            for j2, j3 in ((-20.0, -65.0), (0.0, -85.0), (35.0, -120.0)):
                yield "C:KFxJ4xJ5", {"J2": j2, "J3": j3, "J4": j4, "J5": j5}


TOOL_BAND = 40.0     # 툴 구역 경계 바깥 띠 (mm): 이 안의 허용 자세를 D 절에서 CAD 로 확인


def tool_boundary_poses(band: float = TOOL_BAND) -> Iterable[Tuple[str, Dict[str, float]]]:
    """툴 구역 (TOOL_KEEP_OUT) 경계 바로 바깥 (허용 쪽, 툴 여유 band 안) 자세. 모두 충돌이 없어야 툴 구역이 충분하다."""
    for j1 in (0.0, 45.0, 90.0, 135.0, 180.0):
        for j2 in (-20.0, 0.0, 20.0, 40.0, 60.0, 90.0):
            for j3 in np.arange(-120.0, 1.0, 15.0):
                for j5 in (-110.0, -75.0, -40.0, 0.0, 40.0, 75.0, 110.0):
                    q = {"J1": j1, "J2": j2, "J3": float(j3), "J5": j5}
                    if not keep_out(q) and tool_zone_hit(q, band):
                        yield "D:tool", q


def run(poses: Iterable[Tuple[str, Dict[str, float]]], parts: List[Part] = None,
        mates: set = None) -> List[Tuple[str, Dict[str, float], List[Tuple[float, str, str]]]]:
    parts = parts if parts is not None else load_parts()
    mates = mates if mates is not None else mating_pairs(posed(parts, {}))
    return [(tag, q, collisions(posed(parts, q), mates)) for tag, q in poses]


def _fmt_q(q: Dict[str, float]) -> str:
    return " ".join(f"{k}={v:+.0f}" for k, v in q.items())


def main(out: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    parts = load_parts(with_tool=True)
    mates = mating_pairs(posed(parts, {}))
    n_tool = sum(1 for n, _, _ in parts if n.startswith("tool_"))
    lines = ["=== 관절 가동 범위 간섭 검토 (부품 단위, 간섭 > 1 mm³, 툴 장착) ===",
             f"부품 {len(parts) + 1} (툴 {n_tool}), 홈 접촉 제외 쌍 {len(mates)}", ""]
    single = run(single_sweeps(), parts, mates)
    bad = [(t, q, h) for t, q, h in single if h]
    lines.append(f"[A] 단일 관절 스윕 (10° 간격, 나머지 0): {len(single)} 자세, 충돌 {len(bad)}, "
                 f"금지 구역 밖 충돌 {sum(1 for _, q, _ in bad if not keep_out(q))} (0 이어야 함)")
    for t, q, h in bad:
        ko = ",".join(keep_out(q)) or "구역 밖!"
        lines.append(f"   {_fmt_q(q):28s} [{ko}] " + ", ".join(f"{a}↔{b} {v:.0f}" for v, a, b in h[:4]))
    combo = run(combo_poses(), parts, mates)
    lines.append("")
    lines.append(f"[B] 조합 자세: {len(combo)} 자세, 충돌 {sum(1 for _, _, h in combo if h)}, "
                 f"금지 구역 밖 충돌 {sum(1 for _, q, h in combo if h and not keep_out(q))} (0 이어야 함)")
    for tag in sorted({t for t, _, _ in combo}):
        rows = [(q, h) for t, q, h in combo if t == tag and h]
        lines.append(f" {tag}: 충돌 {len(rows)}/{sum(1 for t, _, _ in combo if t == tag)}")
        for q, h in rows:
            v, a, b = h[0]
            ko = ",".join(keep_out(q)) or "구역 밖!"
            lines.append(f"   {_fmt_q(q):28s} [{ko}] {a}↔{b} {v:.0f}" + (f" 외 {len(h) - 1}" if len(h) > 1 else ""))
    edge = run(boundary_poses(), parts, mates)
    lines.append("")
    lines.append(f"[C] 팔 금지 구역 경계 바깥: {len(edge)} 자세, 충돌 {sum(1 for _, _, h in edge if h)}, "
                 f"툴 구역까지 넣은 금지 구역 밖 충돌 {sum(1 for _, q, h in edge if h and not keep_out(q))} (0 이어야 함)")
    for t, q, h in edge:
        if h:
            v, a, b = h[0]
            ko = ",".join(keep_out(q)) or "구역 밖!"
            lines.append(f"   {t:12s} {_fmt_q(q):28s} [{ko}] {a}↔{b} {v:.0f}" + (f" 외 {len(h) - 1}" if len(h) > 1 else ""))
    tool_edge = run(tool_boundary_poses(), parts, mates)
    lines.append("")
    lines.append(f"[D] 툴 구역 경계 바깥 (툴 여유 {TOOL_BAND:.0f} mm 띠 안의 허용 자세): {len(tool_edge)} 자세, "
                 f"충돌 {sum(1 for _, _, h in tool_edge if h)} (0 이어야 함)")
    for t, q, h in tool_edge:
        if h:
            v, a, b = h[0]
            lines.append(f"   {t:12s} {_fmt_q(q):28s} {a}↔{b} {v:.0f}" + (f" 외 {len(h) - 1}" if len(h) > 1 else ""))
    lines.append("")
    lines.append("금지 구역 (경로 계획 G4 입력, 잠정):")
    lines += [f"  {k}: {d}" for k, d, _ in KEEP_OUT]
    lines += [f"  {k} (툴): {d}" for k, d, _ in TOOL_KEEP_OUT]
    txt = "\n".join(lines)
    (out / "motion_check.txt").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main(Path(__file__).resolve().parents[1] / "output" / "arm")
