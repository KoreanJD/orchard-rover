"""주요 하중 경로 부품 FEA (WBS C7) — 손계산과 같은 하중 케이스를 CalculiX 로 풀어 대조한다.

부품 (형상은 기존 CAD 모듈 함수를 그대로 부른다. 고치지 않는다):
  rocker_out      로커 판 + 두 판 상자 (M1), 전방 휠 수직 ×3 + 횡력 0.5 N (Q4 rocker_bending_outplane)
  rocker_brake    같음, 비상정지 수직 + 제동력 ×3 + 브레이크 토크 반력 (rocker_bending_inplane)
  rocker_upright  로커 판 상방 암 (R1 포켓), 차동 링크 힘 ×3 (diff_rocker_upright)
  rocker_rear     로커 판 + 바깥 판 후방 암 (P2 두 판 상자), 보기 휠 합력 ×3 + 횡력 0.5 N 을 B 보기 축에 (손계산 없음)
  pivot_clamp     피벗 클램프 7075 (P2), 축 뿌리 최대 굽힘 (수직·횡경사·선회·제동 중, pivot_clamp_seat)
  bogie_out/brake 보기 판·외측 판 7075 10t (R2·R3) + 스탠드오프, 보기 휠 하중 ×3 (손계산 없음)
  diff_bar        차동 바, 링크 힘 양 끝 (diff_bar)
  diff_post       차동 포스트 + 강 핀, 바 중면 높이 2F (diff_pin, diff_post)
  wheel_shaft     휠축 Ø25 보기 휠 (wheel_shaft): 수직·제동 합력 ×3 + 설계 토크, 키 홈
  front_fork      전방 내측 포크 (고정 측 베어링): 베어링 반력 + 축방향 횡력
  j2_flange       J2 출력 플랜지 (Al 7075): 정격 토크의 출력 핀 힘 (SF_flange_pin_bearing)
  upper_plate_j2  상완 J2 측판: J2 정격 토크 + 팔 무게 ×1.5 (upper_plate_J2_rail_end)
  upper_plate_j3  상완 J3 측판: J3 정격 토크 + 손목 쪽 무게 ×1.5 (손계산 없음)

하중은 손계산 함수 (rocker_bogie_params, cycloid_check, arm_check) 에서 직접 가져온다. 질량·CG 는
calc-gate 의 6wd-real-arm 케이스 (gates.toml) 를 읽는다. 판정: 항복 SF ≥ 2.5 (C7).
"""

from __future__ import annotations

import dataclasses
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from orchard_rover import fea_core as fc
from orchard_rover.rocker_bogie_params import BEARING_HOLDERS, BEARINGS, WHEELS, SuspensionParams

ROOT = Path(__file__).resolve().parents[1]
GATES = ROOT / ".claude" / "skills" / "orchard-calc-gate" / "assets" / "gates.toml"
OUT = ROOT / "output" / "fea"
C7_SF = 2.5
DIFF_LIMIT = 0.15        # 손계산과 15 % 넘게 다르면 원인 기록 (C7 검토)
REAL_CASE = "6wd-real-arm"
# gates.toml 을 못 읽을 때의 값 (2026-11-07 기준, 같은 케이스)
_REAL_FALLBACK = {"drive_config": "6WD", "robot_mass_kg": 99.05, "arm_mass_kg": 31.70, "arm_cg_reach": 246.5}


LIMIT_MASS_KG = 140.0    # S11 한도 (2026-11-08 사용자 결정). 질량에 민감한 서스펜션 FEA 는 이 질량에서도 판정


def real_params() -> SuspensionParams:
    """calc-gate 6wd-real-arm 케이스의 SuspensionParams (구동체 103.97 kg, 팔 32.52 kg, 6WD)."""
    try:
        case = tomllib.loads(GATES.read_text(encoding="utf-8"))["cases"][REAL_CASE]
        over = {k: v for k, v in case.items() if k not in ("note", "phase")}
    except (OSError, KeyError):
        over = dict(_REAL_FALLBACK)
    return dataclasses.replace(SuspensionParams(), **over)


def limit_params(mass_kg: float = LIMIT_MASS_KG) -> SuspensionParams:
    """S11 한도 질량: 게이트 케이스의 팔·툴 그대로, 구동체만 늘려 완성 질량 mass_kg (drive_unit.limit_params 와 같음).

    팔이 가벼워지면 (권장 묶음 31.65 kg, CG 238.7) 같은 140 kg 에서 휠 하중이 조금 작다 (2026-11-08 비교) →
    게이트 케이스 팔 (34.69 kg, CG 223.3) 이 보수적이다.
    """
    p = real_params()
    return dataclasses.replace(p, robot_mass_kg=mass_kg - p.arm_mass_kg - p.tool_mass_kg)


@dataclass
class Case:
    """FEA 케이스 정의: 형상 함수, 하중·경계 만들기, 손계산 값."""
    key: str
    part: str
    load: str
    size: float                                  # 기본 최대 요소 크기 (mm)
    shape: Callable[[], object]
    build: Callable[[fc.Mesh], Tuple[fc.Model, List[dict]]]     # (모델, 하중 변형 목록) — 변형은 rigid 하중 덮어쓰기
    hand_sf: float
    hand_ref: str
    exclude_mm: float = 4.0
    exclude_only: Optional[Tuple[str, ...]] = None
    refine: Tuple = ()
    region: Optional[Callable[[fc.Mesh], np.ndarray]] = None
    view: Tuple[int, int] = (0, 2)               # 그림 투영 축
    note: str = ""
    combine: Optional[Callable[[Dict[str, float]], Dict[str, float]]] = None


def _all(mesh: fc.Mesh) -> np.ndarray:
    return np.ones(len(mesh.tets), dtype=bool)


def _nonempty(name: str, nodes: np.ndarray) -> np.ndarray:
    if len(nodes) == 0:
        raise RuntimeError(f"경계 노드 없음: {name}")
    return nodes


def _cat(*arrs) -> np.ndarray:
    return np.unique(np.concatenate([np.asarray(a, dtype=int) for a in arrs]))


# ---------------------------------------------------------------------------
# 손계산에서 하중 꺼내기
# ---------------------------------------------------------------------------
def rocker_out_load(p: SuspensionParams) -> Dict[str, float]:
    """Q4 rocker_bending_outplane 과 같은 하중: 전 케이스·좌우·세 휠 중 최대 정하중 × 3, 횡력 0.5 배."""
    n_max = max(v for c in p.load_cases().values() for side in p.wheel_loads(*c).values()
                for k, v in side.items() if k in ("front", "mid", "rear"))
    n_dyn = n_max * p.dynamic_factor
    return {"n_dyn": n_dyn, "f_lat": 0.5 * n_dyn, "hand": p.safety_factors()["rocker_bending_outplane"]}


def rocker_brake_load(p: SuspensionParams) -> Dict[str, float]:
    """brake_strength 의 rocker_bending_inplane 최악 (전 케이스·전후진·좌우): 앞바퀴 N, b (×3)."""
    k = p.dynamic_factor
    lens = p.link_lengths()
    best = None
    for name, (m, x, y) in p.load_cases().items():
        for direction in (1.0, -1.0):
            for ld in p.brake_wheel_loads(m, x, y, p._case_cg_z(name), direction).values():
                m_in = k * (ld["front"] * lens["rocker_front"] + abs(ld["b_front"]) * p.z_rocker_pivot)
                if best is None or m_in > best["m_in"]:
                    best = {"m_in": m_in, "n": k * ld["front"], "b": k * ld["b_front"], "case": name,
                            "direction": direction}
    best["hand"] = p.yield_mpa / (best["m_in"] * (p.arm_w / 2) / (p.plate_t * p.arm_w ** 3 / 12.0))
    return best


def diff_load(p: SuspensionParams) -> Dict[str, float]:
    f = p.diff_link_force()["f_link"]
    tv, th = p._diff_link_tilt()
    return {"f": f, "tilt_v": tv, "tilt_h": th, "sf": p.diff_strength()}


# ---------------------------------------------------------------------------
# 로커 판
# ---------------------------------------------------------------------------
def _rocker_shape(p: SuspensionParams):
    """로커 판 (+ M1 두 판 상자: 상자 판 = P 까지 늘린 내측 포크 + 스탠드오프 Ø30 × 22 (S 2 개 + 상자 3 개), 한 솔리드로 결합).

    스탠드오프·볼트는 판과 붙인 것으로 본다 (M10 체결 미끄럼 없음, 볼트 구멍은 남김). 상자가 아니면 로커 판만.
    """
    from orchard_rover import rocker_bogie_cad as rc

    d = p.derived
    plate = rc.make_rocker_plate(p).translate((0, d["y_rocker_in"] + p.plate_t, 0))
    if not p.rocker_box:
        return plate
    y_out = d["y_rocker_in"] + p.plate_t
    box = rc.make_rocker_box_plate(p).translate((0, d["y_inner_fork_in"] + p.plate_t, 0))
    shape = plate.union(box)
    length = d["y_inner_fork_in"] - y_out
    for sx, sz in rc.fork_standoff_points(p) + rc.box_standoff_points(p) + rc.box_rear_standoff_points(p):
        shape = shape.union(rc.make_standoff(p, length).translate((sx, y_out, sz)))
    return shape.clean()


def _rocker_bc(p: SuspensionParams, mesh: fc.Mesh) -> Dict[str, np.ndarray]:
    """로커 경계 노드: P 는 32005X 컵 구멍 Ø47 (로커 판 = 3 방향, 바깥 판 = X·Z, P2), 휠 지지 (상자면 상자 판 F 하우징
    자리 = 안쪽 베어링, 외측 포크 스탠드오프 고리 = 바깥 베어링 몫, 아니면 로커 판 바깥 면 스탠드오프 고리), 어댑터 링
    (안쪽 면), U 로드엔드, B 보기 축 구멍 Ø20 (로커 판 + 바깥 판, 축은 두 판을 잇는 강체)."""
    from orchard_rover import rocker_bogie_cad as rc
    from orchard_rover.rocker_bogie_params import ROCKER_TRB

    pts = p.side_points()
    d = p.derived
    y_in = d["y_rocker_in"]
    y_out = y_in + p.plate_t
    ax = (0, 1, 0)
    px, pz = pts["P"]
    fx, fz = pts["F"]
    # 로커 판 두께 안 노드만 (바깥 판의 같은 축 구멍과 섞이지 않게)
    in_rocker = lambda ids: ids[(mesh.nodes[ids, 1] > y_in - 0.1) & (mesh.nodes[ids, 1] < y_out + 0.1)]
    out = {"P": _nonempty("P", in_rocker(fc.on_cylinder(mesh, (px, 0, pz), ax, ROCKER_TRB["od"] / 2)))}
    if p.rocker_box:
        yb_in = d["y_inner_fork_in"]
        yb_out = yb_in + p.plate_t
        seat = [fc.on_cylinder(mesh, (fx, 0, fz), ax, p.wb_body_d / 2),
                fc.annulus(mesh, 1, yb_out, (fx, fz), p.wb_body_d / 2, p.wb_flange_d / 2)]
        for dx, dz in rc.wheel_seat_bolt_points(p):
            seat.append(fc.on_cylinder(mesh, (fx + dx, 0, fz + dz), ax, 2.1))
        out["seat_in"] = _nonempty("seat_in", _cat(*seat))
        outer = []
        for sx, sz in rc.fork_standoff_points(p):
            outer.append(fc.annulus(mesh, 1, yb_out, (sx, sz), 5.1, p.standoff_d / 2))
        out["fork_out"] = _nonempty("fork_out", _cat(*outer))
        if p.box_p_bearing:
            brg = fc.on_cylinder(mesh, (px, 0, pz), ax, ROCKER_TRB["od"] / 2)
            out["P_box"] = _nonempty("P_box", brg[mesh.nodes[brg, 1] > yb_in - 0.1])
    else:
        stand = []
        for sx, sz in rc.fork_standoff_points(p):
            stand.append(fc.annulus(mesh, 1, y_out, (sx, sz), 5.1, p.standoff_d / 2))
            stand.append(fc.on_cylinder(mesh, (sx, 0, sz), ax, 5.1))
        out["standoff"] = _nonempty("standoff", _cat(*stand))
    ring = [fc.annulus(mesh, 1, y_in, (fx, fz), p.drive_ring_bore / 2, p.drive_ring_d / 2)]
    for dx, dz in rc.wheel_seat_bolt_points(p):
        ring.append(in_rocker(fc.on_cylinder(mesh, (fx + dx, 0, fz + dz), ax, 2.75)))
    out["ring"] = _nonempty("ring", _cat(*ring))
    ux, uz = pts["U"]
    out["rod"] = _nonempty("rod", _cat(fc.on_cylinder(mesh, (ux, 0, uz), ax, 4.1),
                                         fc.annulus(mesh, 1, y_in, (ux, uz), 4.1, 7.0)))
    bx, bz = pts["B"]
    out["B"] = _nonempty("B", fc.on_cylinder(mesh, (bx, 0, bz), ax, p.bogie_shaft_d / 2))
    return out


def _wheel_force_split(p: SuspensionParams, f: Tuple[float, float, float]):
    """접지점 힘 f 를 축 A 의 (힘, 모멘트) 로: 스탠드오프 몫 (힘 + 횡력 모멘트), 어댑터 링 몫 (Y 모멘트 = 제동·구동 토크)."""
    r = -p.derived["wheel_r"]                       # 접지점 - 축 (Z)
    m_stand = (-r * f[1], 0.0, 0.0)                 # (r × F)_x = r_y F_z − r_z F_y
    m_ring = (0.0, r * f[0], 0.0)                   # (r × F)_y = r_z F_x − r_x F_z
    return m_stand, m_ring


def wheel_support_split(p: SuspensionParams, f: Tuple[float, float, float], key: str = "front"):
    """접지점 힘 f 를 휠축 두 지지 (안쪽 고정 측, 바깥 자유 측) 의 힘으로: 휠축은 단순지지 보 (wheel_shaft_check 와 같은
    지지 간격 a, b). 횡력 f_y 는 고정 측이 다 받고, 그 지면 높이 모멘트 (휠 반경) 는 두 지지의 수직력 짝힘.
    제동·구동 토크 (Y 모멘트) 는 축 → 커플링 → 구동 유닛 → 어댑터 링으로 가므로 여기 없음 (_wheel_force_split 의 m_ring)."""
    a, b = p.wheel_shaft_spans()[key]
    span = a + b
    m_x = p.derived["wheel_r"] * f[1]               # 접지점 → 축 높이로 옮긴 횡력 모멘트
    fz_out = (m_x + a * f[2]) / span
    f_in = (f[0] * b / span, f[1], f[2] - fz_out)
    f_out = (f[0] * a / span, 0.0, fz_out)
    return f_in, f_out


def rocker_model(p: SuspensionParams, mesh: fc.Mesh, f_wheel=(0.0, 0.0, 0.0), f_rod=(0.0, 0.0, 0.0),
                 f_bogie=(0.0, 0.0, 0.0), box_p_support: Optional[bool] = None) -> fc.Model:
    """로커 (+ 상자) 모델. P: 로커 판 32005X 컵 구멍 고정, 바깥 판 컵 구멍은 X·Z 만 (축 방향·회전 자유). f_bogie: 보기 휠
    합력 (접지, 보기 피벗 X 의 휠 선 Y 529) 을 B 보기 축 구멍 (두 판) 에. box_p_support=False 는 바깥 판 P 지지 없음 (비교용)."""
    bc = _rocker_bc(p, mesh)
    pts = p.side_points()
    d = p.derived
    fx, fz = pts["F"]
    a = (fx, d["y_wheel_c"], fz)
    m_stand, m_ring = _wheel_force_split(p, f_wheel)
    u = (pts["U"][0], d["y_diff_link"], pts["U"][1])
    rigid = [fc.RigidLoad("ring", bc["ring"], a, (0.0, 0.0, 0.0), m_ring),
             fc.RigidLoad("rod", bc["rod"], u, f_rod)]
    if p.rocker_box:
        f_in, f_out = wheel_support_split(p, f_wheel)
        rigid += [fc.RigidLoad("seat_in", bc["seat_in"], (fx, d["y_inner_fork_c"], fz), f_in),
                  fc.RigidLoad("fork_out", bc["fork_out"], (fx, d["y_fork_c"], fz), f_out)]
        support = p.box_p_bearing if box_p_support is None else box_p_support
        if p.box_p_bearing and support:
            px, pz = pts["P"]
            rigid.append(fc.RigidLoad("P_box", bc["P_box"], (px, d["y_inner_fork_c"], pz), fix=(1, 3)))
    else:
        rigid.append(fc.RigidLoad("standoff", bc["standoff"], a, f_wheel, m_stand))
    # 보기 축 (P2): 로커 판·바깥 판 B 구멍을 잇는 강체. 보기 휠 합력 f_bogie 는 휠 선 (Y 529) 접지점에 (없으면 묶기만)
    bx, _ = pts["B"]
    rigid.append(fc.RigidLoad("B", bc["B"], (bx, d["y_wheel_c"], 0.0), f_bogie))
    # 잘게 나눈 메시에서 경계 집합이 노드를 나눠 가지면 ccx 가 거부한다 (한 노드가 두 강체/고정) → 앞 집합 우선
    used = np.zeros(mesh.n_nodes, dtype=bool)
    used[bc["P"]] = True
    for rb in rigid:
        rb.nodes = rb.nodes[~used[rb.nodes]]
        used[rb.nodes] = True
    return fc.Model(mesh, [(fc.AL6061_T6, _all(mesh))], fixed=[("P", bc["P"], (1, 2, 3))], rigid=rigid)


JUNCTION_MM = 5.0   # 스탠드오프 ↔ 판 접합 원 둘레 판정 제외 거리 (mm)


def standoff_junction_zone(p: SuspensionParams, mesh: fc.Mesh, group: str = "rocker") -> np.ndarray:
    """스탠드오프 끝이 판 면에 붙는 원 (반경 = 스탠드오프 반경) 에서 JUNCTION_MM 안의 노드.

    모델은 스탠드오프를 판에 붙였다 (M10 체결을 접착으로). 그 원은 재진입 모서리라 응력이 특이해 메시를 줄일수록
    끝없이 오른다 (rocker_out 판정 노드 둘레 6 → 3 → 2 mm 에서 3.25 → 2.51 → 1.84, 2026-11-08). 실제 체결은 볼트 축력·마찰로
    전단을 넘기므로 이 모서리 값은 판정에서 빼고 (경계 노드 제외와 같은 생브낭 논리), 볼트 미끄럼은 따로 본다.
    """
    from orchard_rover import rocker_bogie_cad as rc

    d = p.derived
    n = mesh.nodes
    if group == "rocker":
        pts = rc.fork_standoff_points(p) + (rc.box_standoff_points(p) + rc.box_rear_standoff_points(p)
                                            if p.rocker_box else [])
        planes = (d["y_rocker_in"] + p.plate_t, d["y_inner_fork_in"])
        r0 = p.standoff_d / 2
    else:
        pts = list(p.bogie_standoff_points())
        planes = (d["y_bogie_in"] + p.plate_t, d["y_fork_in"] + p.bogie_plate_spacer_t)
        r0 = p.bogie_standoff_d / 2
    zone = np.zeros(mesh.n_nodes, dtype=bool)
    for x, z in pts:
        rr = np.hypot(n[:, 0] - x, n[:, 2] - z)
        for y in planes:
            zone |= np.hypot(rr - r0, n[:, 1] - y) < JUNCTION_MM
    return zone


def rocker_rear_load(p: SuspensionParams) -> Dict[str, float]:
    """보기 휠 합력 (중간 + 후방, 전 케이스·좌우 최대 × 3), 횡력 0.5 배 (rocker_out 과 같은 관례). 손계산 없음."""
    n = max(side["mid"] + side["rear"] for c in p.load_cases().values() for side in p.wheel_loads(*c).values())
    n_dyn = n * p.dynamic_factor
    return {"n_dyn": n_dyn, "f_lat": 0.5 * n_dyn}


# ---------------------------------------------------------------------------
# 피벗 클램프 (P2)
# ---------------------------------------------------------------------------
def pivot_clamp_load(p: SuspensionParams) -> Dict[str, object]:
    """pivot_check 와 같은 하중 집합 (수직·15° 횡경사·선회·제동, ×3) 에서 축 뿌리 (클램프 바깥 면, Y 428) 굽힘이 가장 큰
    것의 합력·모멘트 (좌측 기준, 우측은 Y 거울). 클램프 좌표 (P 원점, Y 0 = 레일 바깥 면)."""
    px, pz = p.x_rocker_pivot, p.z_rocker_pivot
    y_root = p.pivot_geometry()["y_clamp_out"]
    best = None
    for st in p.pivot_load_sets():
        sg = st["sg"]
        forces = list(st["wheels"].values()) + [st["link"] + (0.0, 0.0)]
        f, m = p._resultant(forces, (px, sg * y_root, pz))
        if sg < 0:                                        # 우측 → 좌측 거울 (Y 반전: 힘 Y, 모멘트 X·Z 부호)
            f, m = (f[0], -f[1], f[2]), (-m[0], m[1], -m[2])
        bend = math.hypot(m[0], m[2])
        if best is None or bend > best["bend"]:
            best = {"bend": bend, "f": f, "m": (m[0], 0.0, m[2]), "kind": st["kind"], "case": st["case"]}
    best["hand"] = p.pivot_check()["pivot_clamp_seat"]
    return best


def pivot_clamp_model(p: SuspensionParams, mesh: fc.Mesh) -> fc.Model:
    """피벗 클램프 (7075-T651). 레일 접촉면 (받침 윗면 = 레일 아랫면, 웹 안쪽 면 = 레일 바깥 면, 립 바깥 면 = 레일 안쪽 면)
    고정 (붙인 경계: 실제는 한쪽 접촉. 모든 케이스에서 롤 모멘트가 바깥 들림 방향·수직력 위라 접촉이 유지된다,
    pivot_check contact_holds). 축 머리·뿌리 구멍을 강체로 묶고 뿌리 끝 (Y 28) 에 합력·모멘트 (모멘트의 Y 성분은
    베어링이 받지 않으므로 0)."""
    rail = p.frame_profile
    z_top = p.z_frame_low_rail + rail / 2 - p.z_rocker_pivot
    z_rb = p.z_frame_low_rail - rail / 2 - p.z_rocker_pivot
    seat = fc.on_plane(mesh, 2, z_rb, where=lambda n: (n[:, 1] > -rail - 0.1) & (n[:, 1] < 0.1))
    web = fc.on_plane(mesh, 1, 0.0, where=lambda n: (n[:, 2] > z_rb - 0.1) & (n[:, 2] < z_top + 0.1)
                      & (np.hypot(n[:, 0], n[:, 2]) > p.spindle_head_d / 2 + 0.2))
    lip = fc.on_plane(mesh, 1, -rail, where=lambda n: n[:, 2] > z_rb - 0.1)
    ax = (0, 1, 0)
    bore = _cat(fc.on_cylinder(mesh, (0, 0, 0), ax, p.spindle_head_d / 2, span=(0.0, p.pivot_web_in_t)),
                fc.on_cylinder(mesh, (0, 0, 0), ax, p.spindle_root_d / 2, span=(p.pivot_web_in_t, p.pivot_web_t)))
    ld = pivot_clamp_load(p)
    al7075 = dataclasses.replace(fc.AL7075_T651, Sy=p.pivot_clamp_yield)
    rail_n = np.setdiff1d(_cat(seat, web, lip), bore)          # 한 노드가 고정·강체 둘 다면 ccx 가 거부
    return fc.Model(mesh, [(al7075, _all(mesh))],
                    fixed=[("rail", _nonempty("rail", rail_n), (1, 2, 3))],
                    rigid=[fc.RigidLoad("spindle", _nonempty("spindle", bore), (0.0, p.pivot_web_t, 0.0), ld["f"], ld["m"])])


# ---------------------------------------------------------------------------
# 차동 바·포스트
# ---------------------------------------------------------------------------
def diff_bar_model(p: SuspensionParams, mesh: fc.Mesh, lateral_sign: float = 1.0) -> fc.Model:
    from orchard_rover import rocker_bogie_cad as rc

    d = diff_load(p)
    half = p.derived["diff_bar_half_len"]
    hold = BEARING_HOLDERS[12]
    ax = (0, 0, 1)
    fix = [fc.on_cylinder(mesh, (0, 0, 0), ax, hold["D"] / 2)]
    for bx, by in rc.holder_bolt_points(hold):
        fix.append(fc.on_cylinder(mesh, (bx, by, 0), ax, hold["tap"] / 2))
    rigid = []
    for s in (1.0, -1.0):
        eye = _nonempty("eye", fc.on_cylinder(mesh, (0, s * half, 0), ax, p.diff_eye_d / 2))
        f = (d["f"], -s * lateral_sign * d["f"] * d["tilt_h"], d["f"] * d["tilt_v"])
        rigid.append(fc.RigidLoad(f"eye{'L' if s > 0 else 'R'}", eye, (0.0, s * half, 0.0), f))
    return fc.Model(mesh, [(fc.AL6061_T6, _all(mesh))], fixed=[("pivot", _nonempty("pivot", _cat(*fix)), (1, 2, 3))],
                    rigid=rigid)


def _post_shape(p: SuspensionParams):
    """포스트 (Al) 와 핀 (강) 을 맞닿은 두 솔리드로: make_diff_post 를 r 6 원기둥으로 나눈다."""
    import cadquery as cq
    from orchard_rover import rocker_bogie_cad as rc

    post = rc.make_diff_post(p)
    h = post.val().BoundingBox().zmax + 1
    pin_zone = cq.Workplane("XY").circle(6.0).extrude(h)
    al = post.cut(pin_zone).val()
    steel = post.intersect(pin_zone).val()
    return cq.Compound.makeCompound([al, steel])


def _post_frame(p: SuspensionParams) -> Dict[str, float]:
    hold = BEARING_HOLDERS[12]
    base = p.z_frame_top_rail + p.frame_profile / 2
    z_bottom = p.diff_holder_top_z - hold["L"]
    w = 8.0                                            # 6001 폭
    return {"base": base, "z_bottom": z_bottom - base, "z_low": z_bottom + hold["l"] + w / 2 - base,
            "z_high": z_bottom + hold["L"] - hold["l"] - w / 2 - base, "z_bar": p.z_diff_bar - base,
            "z_col": z_bottom - 2.0 - base, "w": w}


def diff_post_model(p: SuspensionParams, mesh: fc.Mesh) -> fc.Model:
    d = diff_load(p)
    fr = _post_frame(p)
    c = mesh.centroids
    steel = np.hypot(c[:, 0], c[:, 1]) < 6.0
    band = _nonempty("pin_band", fc.on_cylinder(mesh, (0, 0, 0), (0, 0, 1), 6.0,
                                                span=(fr["z_low"] - fr["w"] / 2, fr["z_high"] + fr["w"] / 2)))
    bottom = _nonempty("base", fc.on_plane(mesh, 2, 0.0))
    f2 = 2.0 * d["f"]
    pin = dataclasses.replace(fc.SCM440_QT, Sy=p.diff_pin_yield)
    return fc.Model(mesh, [(fc.AL6061_T6, ~steel), (pin, steel)], fixed=[("base", bottom, (1, 2, 3))],
                    rigid=[fc.RigidLoad("bearings", band, (0.0, 0.0, fr["z_bar"]), (f2, 0.0, f2 * d["tilt_v"]))])


# ---------------------------------------------------------------------------
# 휠축
# ---------------------------------------------------------------------------
def _shaft_shape(p: SuspensionParams):
    from orchard_rover import rocker_bogie_cad as rc

    y0, length = rc.wheel_shaft_span(p, "M")
    return rc.make_wheel_shaft(p, length).translate((0, y0, 0))


def wheel_shaft_model(p: SuspensionParams, mesh: fc.Mesh) -> fc.Model:
    """보기 휠축 (a 70 / b 56, 손계산 최악). 지지: 베어링 폭 12 고리 (안쪽 고정 측 3 방향, 바깥 자유 측 반경 방향),
    회전 자유. 휠 하중·토크: 휠 중심 ±8 축 표면 고리 (허브 끼움, 키 포함) 에 수직·제동 합력 ×3 과 설계 토크.
    토크 반력: 커플링 끝 (Y 회전만 고정).

    처음에는 토크를 키 홈 옆벽 강체로 걸었으나 각진 키 홈 끝에서 vM 1,300 MPa 의 특이 응력이 나왔다
    (강체 벽 + 각진 끝 = 모델 산물). 키는 허브와 함께 축을 감싸 토크를 넘기므로 허브 고리로 바꿨다.
    """
    from orchard_rover import rocker_bogie_cad as rc

    ws = p.wheel_shaft_check()
    d = p.derived
    r = p.wheel_shaft_d / 2
    y0, _ = rc.wheel_shaft_span(p, "M")
    ax = (0, 1, 0)
    yc = d["y_wheel_c"]
    inner = _nonempty("brg_in", fc.on_cylinder(mesh, (0, d["y_bogie_c"], 0), ax, r, span=(-6, 6)))
    outer = _nonempty("brg_out", fc.on_cylinder(mesh, (0, d["y_fork_c"], 0), ax, r, span=(-6, 6)))
    hub = _nonempty("hub", fc.on_cylinder(mesh, (0, yc, 0), ax, r, span=(-8, 8)))
    coup = _nonempty("coupling", fc.on_cylinder(mesh, (0, y0, 0), ax, r, span=(0, p.wheel_shaft_in)))
    t = ws["t_design_nm"] * 1000.0
    return fc.Model(mesh, [(fc.S45C_QT, _all(mesh))],
                    rigid=[fc.RigidLoad("brg_in", inner, (0, d["y_bogie_c"], 0), fix=(1, 2, 3)),
                           fc.RigidLoad("brg_out", outer, (0, d["y_fork_c"], 0), fix=(1, 3)),
                           fc.RigidLoad("hub", hub, (0, yc, 0), (0.0, 0.0, ws["n_dyn"]), (0.0, t, 0.0)),
                           fc.RigidLoad("coupling", coup, (0, y0 + p.wheel_shaft_in / 2, 0), fix=(5,))])


def keyway_zone(p: SuspensionParams, mesh: fc.Mesh, pad: float = 1.5) -> np.ndarray:
    """키 홈 둘레 (각진 끝·바닥 모서리의 기하 특이 포함) 노드."""
    n, yc, r = mesh.nodes, p.derived["y_wheel_c"], p.wheel_shaft_d / 2
    return ((np.abs(n[:, 0]) < p.wheel_key_b / 2 + pad) & (n[:, 2] > r - p.wheel_key_t1 - pad)
            & (np.abs(n[:, 1] - yc) < p.wheel_key_len / 2 + pad))


# ---------------------------------------------------------------------------
# 전방 내측 포크
# ---------------------------------------------------------------------------
def fork_load(p: SuspensionParams) -> Dict[str, float]:
    """내측 포크 (고정 측 베어링) 반력: wheel_shaft_check 의 베어링 하중과 같은 식 (n_dyn·max(a,b)/(a+b) + 횡력 짝힘)."""
    ws = p.wheel_shaft_check()
    a, b = p.wheel_shaft_spans()["front"]
    static = p._wheel_static_max_n(tuple(p.load_cases()))
    f_lat = 0.5 * p.dynamic_factor * static
    fr = ws["n_dyn"] * max(a, b) / (a + b) + f_lat * p.derived["wheel_r"] / (a + b)
    # 손계산 (이 보고서에서 추가): S 보스 끝 단면 외팔보, 면내 (암에 수직 성분) + 면외 (축방향 횡력)
    (fx, fz), (px, pz) = p.side_points()["F"], p.side_points()["P"]
    ang = math.atan2(pz - fz, px - fx)
    lever = p.fork_len - p.fork_s_boss_d / 2
    w, t = p.link_w, p.plate_t
    sig = fr * abs(math.cos(ang)) * lever / (t * w * w / 6) + f_lat * lever / (w * t * t / 6)
    return {"fr": fr, "f_lat": f_lat, "hand": p.yield_mpa / sig}


def outer_fork_load(p: SuspensionParams) -> Dict[str, float]:
    """외측 포크 (자유 측 베어링, M1 뒤 내측 포크는 상자 판이라 rocker_out 이 본다): wheel_support_split 의 바깥 몫,
    수직 n_dyn (wheel_shaft_check, 제동 합력 포함) + 횡력 0.5·3·정하중 의 지면 모멘트 짝힘 (바깥 쪽이 커지는 부호)."""
    ws = p.wheel_shaft_check()
    static = p._wheel_static_max_n(tuple(p.load_cases()))
    f_lat = 0.5 * p.dynamic_factor * static
    _, f_out = wheel_support_split(p, (0.0, f_lat, ws["n_dyn"]))
    return {"fr": f_out[2], "f_lat": f_lat, "hand": fork_load(p)["hand"]}


def _fork_shape(p: SuspensionParams):
    """FEA 대상 포크: 상자면 외측 포크 (Y 579~591), 아니면 내측 포크."""
    from orchard_rover import rocker_bogie_cad as rc

    y = p.derived["y_fork_in"] if p.rocker_box else p.derived["y_inner_fork_in"]
    return rc.make_front_fork(p).translate((0, y + p.plate_t, 0))


def fork_model(p: SuspensionParams, mesh: fc.Mesh) -> fc.Model:
    """상자 (M1): 외측 포크. 스탠드오프 고리 (안쪽 면) 고정, 하우징 자리 (안쪽 면 플랜지) 에 바깥 지지 반력 (반경만).
    상자 아님: 내측 포크 (고정 측, 축방향 횡력 포함), 이전 모델."""
    from orchard_rover import rocker_bogie_cad as rc

    fx, fz = p.side_points()["F"]
    ax = (0, 1, 0)
    if p.rocker_box:
        fl = outer_fork_load(p)
        y_in = p.derived["y_fork_in"]
        y_face, force = y_in, (0.0, 0.0, fl["fr"])
    else:
        fl = fork_load(p)
        y_in = p.derived["y_inner_fork_in"]
        y_face, force = y_in + p.plate_t, (0.0, fl["f_lat"], fl["fr"])
    seat = [fc.on_cylinder(mesh, (fx, 0, fz), ax, p.wb_body_d / 2),
            fc.annulus(mesh, 1, y_face, (fx, fz), p.wb_body_d / 2, p.wb_flange_d / 2)]
    for dx, dz in rc.wheel_seat_bolt_points(p):
        seat.append(fc.on_cylinder(mesh, (fx + dx, 0, fz + dz), ax, 2.1))
    fix = []
    for sx, sz in rc.fork_standoff_points(p):
        fix += [fc.annulus(mesh, 1, y_in, (sx, sz), 5.1, p.standoff_d / 2), fc.on_cylinder(mesh, (sx, 0, sz), ax, 5.1)]
    return fc.Model(mesh, [(fc.AL6061_T6, _all(mesh))], fixed=[("standoff", _nonempty("fix", _cat(*fix)), (1, 2, 3))],
                    rigid=[fc.RigidLoad("seat", _nonempty("seat", _cat(*seat)), (fx, y_in + p.plate_t / 2, fz), force)])


# ---------------------------------------------------------------------------
# 보기 판 + 보기 외측 판 + 스탠드오프 (R2·R3, 7075-T651 10t)
# ---------------------------------------------------------------------------
def bogie_load(p: SuspensionParams) -> Dict[str, object]:
    """보기 휠 (M·R) 하중 (×3): out = 전 케이스·좌우에서 중간+후방 합 최대인 쪽의 (N_m, N_r), 횡력 0.5 N 각 휠.
    brake = brake_strength 와 같은 비상정지 (전 케이스·전후진, 브레이크 상한) 에서 보기 합력 최대인 쪽의 N, b, 토크 반력."""
    k = p.dynamic_factor
    best = None
    for c in p.load_cases().values():
        for side in p.wheel_loads(*c).values():
            if best is None or side["mid"] + side["rear"] > best[0] + best[1]:
                best = (side["mid"], side["rear"])
    brk = None
    for name, (m, x, y) in p.load_cases().items():
        for direction in (1.0, -1.0):
            for ld in p.brake_wheel_loads(m, x, y, p._case_cg_z(name), direction).values():
                tot = math.hypot(ld["mid"] + ld["rear"], ld["b_mid"] + ld["b_rear"])
                if brk is None or tot > brk["tot"]:
                    brk = {"tot": tot, "n": (ld["mid"], ld["rear"]), "b": (ld["b_mid"], ld["b_rear"])}
    return {"n": (k * best[0], k * best[1]), "brake_n": tuple(k * v for v in brk["n"]),
            "brake_b": tuple(k * v for v in brk["b"])}


def _bogie_shape(p: SuspensionParams):
    """보기 판 (455~465) + 외측 판 (581~591) + 스탠드오프 Ø25 ×2 (465~581) 를 맞닿은 솔리드 3 종으로 (재료 구분)."""
    import cadquery as cq
    from orchard_rover import rocker_bogie_cad as rc

    d = p.derived
    sp, t = p.bogie_plate_spacer_t, p.bogie_plate_t
    plate = rc.make_bogie_plate(p).translate((0, d["y_bogie_in"] + sp + t, 0)).val()
    outer = rc.make_bogie_outer_plate(p).translate((0, d["y_fork_in"] + sp + t, 0)).val()
    y0 = d["y_bogie_in"] + p.plate_t
    stands = [rc.make_standoff(p, p.bogie_standoff_len, p.bogie_standoff_d).translate((sx, y0, sz)).val()
              for sx, sz in p.bogie_standoff_points()]
    return cq.Compound.makeCompound([plate, outer] + stands)


def bogie_model(p: SuspensionParams, mesh: fc.Mesh, kind: str = "out", lat_sign: float = 1.0) -> fc.Model:
    """보기 그룹 판 모델. B: 보기 판·보기 외측 판의 6004 구멍 고정 (P2). 휠마다 안쪽 지지 (보기 판 하우징 자리
    + 어댑터 링 볼트, 토크 반력 포함) 와 바깥 지지 (외측 판 하우징 자리) 에 wheel_support_split 힘 (보기 지지 간격)."""
    from orchard_rover import rocker_bogie_cad as rc

    pts = p.side_points()
    d = p.derived
    ax = (0, 1, 0)
    sp, t = p.bogie_plate_spacer_t, p.bogie_plate_t
    yb_in, yb_out = d["y_bogie_in"] + sp, d["y_bogie_in"] + p.plate_t
    yo_in = d["y_fork_in"] + sp
    in_plate = lambda ids, lo, hi: ids[(mesh.nodes[ids, 1] > lo - 0.1) & (mesh.nodes[ids, 1] < hi + 0.1)]
    from orchard_rover.rocker_bogie_params import BOGIE_BEARING

    bx, bz = pts["B"]
    # P2: 보기 판 6004 구멍 Ø42 (3 방향) + 보기 외측 판 6004 구멍 (X·Z), 축은 강체로 본다
    fix_in = in_plate(fc.on_cylinder(mesh, (bx, 0, bz), ax, BOGIE_BEARING["od"] / 2), yb_in, yb_out)
    fix_out = in_plate(fc.on_cylinder(mesh, (bx, 0, bz), ax, BOGIE_BEARING["od"] / 2), yo_in, yo_in + t)
    ld = bogie_load(p)
    if kind == "out":
        forces = {key: (0.0, lat_sign * 0.5 * n, n) for key, n in zip(("M", "R"), ld["n"])}
    else:
        forces = {key: (-b, 0.0, n) for key, n, b in zip(("M", "R"), ld["brake_n"], ld["brake_b"])}
    rigid = []
    r_w = d["wheel_r"]
    for key, f in forces.items():
        x, z = pts[key]
        f_in, f_out = wheel_support_split(p, f, "bogie")
        seat_in = [in_plate(fc.on_cylinder(mesh, (x, 0, z), ax, p.wb_body_d / 2), yb_in, yb_out),
                   fc.annulus(mesh, 1, yb_out, (x, z), p.wb_body_d / 2, p.wb_flange_d / 2),
                   fc.annulus(mesh, 1, yb_in, (x, z), p.wb_body_d / 2, p.wb_flange_d / 2)]   # 어댑터 링 (스페이서 통해)
        for dx, dz in rc.wheel_seat_bolt_points(p):
            seat_in.append(in_plate(fc.on_cylinder(mesh, (x + dx, 0, z + dz), ax, 2.75), yb_in, yb_out))
        seat_out = [in_plate(fc.on_cylinder(mesh, (x, 0, z), ax, p.wb_body_d / 2), yo_in, yo_in + t),
                    fc.annulus(mesh, 1, yo_in, (x, z), p.wb_body_d / 2, p.wb_flange_d / 2)]
        for dx, dz in rc.wheel_seat_bolt_points(p):
            seat_out.append(in_plate(fc.on_cylinder(mesh, (x + dx, 0, z + dz), ax, 2.1), yo_in, yo_in + t))
        # 제동·구동 토크 반력 (−r × b, Y 모멘트) 은 어댑터 링 → 보기 판 (안쪽 지지)
        rigid += [fc.RigidLoad(f"{key}_in", _nonempty(f"{key}_in", _cat(*seat_in)), (x, d["y_bogie_c"], z), f_in,
                               (0.0, -r_w * f[0], 0.0)),
                  fc.RigidLoad(f"{key}_out", _nonempty(f"{key}_out", _cat(*seat_out)), (x, d["y_fork_c"], z), f_out)]
    c = mesh.centroids
    plates = (c[:, 1] < yb_out + 0.01) | (c[:, 1] > yo_in - 0.01)
    al7075 = dataclasses.replace(fc.AL7075_T651, Sy=p.bogie_yield_mpa)
    return fc.Model(mesh, [(al7075, plates), (fc.AL6061_T6, ~plates)],
                    fixed=[("B", _nonempty("B", fix_in), (1, 2, 3)), ("B_out", _nonempty("B_out", fix_out), (1, 3))],
                    rigid=rigid)


# ---------------------------------------------------------------------------
# J2 출력 플랜지
# ---------------------------------------------------------------------------
def flange_load() -> Dict[str, object]:
    """cycloid_check.evaluate (정격) 와 같은 출력 핀 힘: 디스크마다 output_pin_forces × K_LOAD, 디스크 중심 높이."""
    from orchard_rover import cycloid_check as cc
    from orchard_rover.shoulder_joint import ShoulderParams

    p = ShoulderParams()
    c = p.cyc
    t_out = cc.rated_torque_nm(p) * 1000.0
    st = cc.reducer_stack(p)
    z_ref = st["collar"][0]                              # 플랜지 로컬 Z 0 = 칼라 하면
    discs = [("disc_1", cc.DISC_SHARE * t_out, 1.0), ("disc_2", (1 - cc.DISC_SHARE) * t_out, -1.0)]
    pins = []
    for name, t_d, sgn in discs:
        z = sum(st[name]) / 2 - z_ref
        for th, f in cc.output_pin_forces(p, t_d, 0.0 if sgn > 0 else math.pi):
            # 편심 방향 (sgn·X) 성분, 토크 +Z 가 되게: T = x F_y − y F_x → F = −sgn·f X̂ (y = r sinθ > 0 쪽)
            # 2번 디스크는 편심이 반대 (psi π 로 푼 각 θ' = θ + π) → 실제 핀 위치는 θ' − π (아래 반쪽)
            pins.append({"theta": th if sgn > 0 else th - math.pi, "f": f * cc.K_LOAD, "dir": (-sgn, 0.0), "z": z})
    r = cc.rated_results()["J2"]
    return {"p": p, "pins": pins, "t_out": t_out, "hand": r["SF_flange_pin_bearing"], "p_fit": r["flange_p_pin_fit"],
            "p_bear": r["flange_p_pin_bear"], "f_out": r["F_out"]}


def _flange_shape():
    """플랜지 (Al 7075) + 출력 핀 강 부시 (M3, 팔 담당 2026-11-08: SUJ2 Ø10 k6 / Ø8 × 13.5 ×8, 있으면) — 맞닿은 솔리드
    (gmsh Coherence = 접착 가정, flange_bush_fea 와 같음)."""
    import cadquery as cq
    from orchard_rover.shoulder_joint import ShoulderParams, make_output_flange

    p = ShoulderParams()
    fl = make_output_flange(p.cyc, p)
    if not getattr(p, "pin_bush_od", 0.0):
        return fl
    from orchard_rover.shoulder_joint import make_pin_bushes

    return cq.Compound.makeCompound([fl.val(), *make_pin_bushes(p.cyc, p).val().Solids()])


def _bush_elems(mesh: fc.Mesh) -> np.ndarray:
    """부시 요소 (핀 중심 둘레 반경 pin_bush_od/2 안, 막힘 구멍 깊이 안). 부시가 없으면 모두 False."""
    from orchard_rover.shoulder_joint import ShoulderParams

    p = ShoulderParams()
    c = p.cyc
    steel = np.zeros(len(mesh.tets), dtype=bool)
    if not getattr(p, "pin_bush_od", 0.0):
        return steel
    cen = mesh.centroids
    z0, z1 = p.out_lift, p.out_lift + p.out_pin_seat + 0.4
    for k in range(c.n_out_pins):
        th = 2 * math.pi * k / c.n_out_pins
        r = np.hypot(cen[:, 0] - c.r_out_pcd * math.cos(th), cen[:, 1] - c.r_out_pcd * math.sin(th))
        steel |= (r < p.pin_bush_od / 2) & (cen[:, 2] > z0 - 1e-6) & (cen[:, 2] < z1 + 1e-6)
    return steel


def _flange_al_region(mesh: fc.Mesh) -> np.ndarray:
    """판정 노드: Al 요소에만 붙은 노드 (부시 ↔ Al 경계 노드는 두 재료 평균이라 뺀다, flange_bush_fea 와 같음)."""
    steel = _bush_elems(mesh)
    al = np.zeros(mesh.n_nodes, dtype=bool)
    al[np.unique(mesh.tets[~steel].ravel())] = True
    st = np.zeros(mesh.n_nodes, dtype=bool)
    if steel.any():
        st[np.unique(mesh.tets[steel].ravel())] = True
    return al & ~st


def flange_model(mesh: fc.Mesh) -> fc.Model:
    fl = flange_load()
    p = fl["p"]
    c = p.cyc
    ib, ob, wb = p.output_bearing
    z0 = p.out_lift
    z_top = z0 + wb + p.flange_cap_t
    rigid, used = [], np.zeros(mesh.n_nodes, dtype=bool)
    # 같은 핀에 두 디스크 힘이 오면 합친다
    by_pin: Dict[int, List[dict]] = {}
    for pin in fl["pins"]:
        k = int(round(pin["theta"] / (2 * math.pi / c.n_out_pins))) % c.n_out_pins
        by_pin.setdefault(k, []).append(pin)
    for k, loads in by_pin.items():
        th = 2 * math.pi * k / c.n_out_pins
        cx, cy = c.r_out_pcd * math.cos(th), c.r_out_pcd * math.sin(th)
        fx = sum(l["f"] * l["dir"][0] for l in loads)
        fy = sum(l["f"] * l["dir"][1] for l in loads)
        z = sum(l["f"] * l["z"] for l in loads) / sum(l["f"] for l in loads)
        mag = math.hypot(fx, fy)
        # 핀 (Ø8) 이 부시 안지름 (있으면) 또는 플랜지 구멍의 하중 쪽 반원을 누른다
        nodes = fc.on_cylinder(mesh, (cx, cy, 0), (0, 0, 1), c.d_out_pin / 2, span=(z0, z0 + p.out_pin_seat),
                               half=(fx / mag, fy / mag, 0.0))
        nodes = nodes[~used[nodes]]
        used[nodes] = True
        rigid.append(fc.RigidLoad(f"pin{k}", _nonempty(f"pin{k}", nodes), (cx, cy, z), (fx, fy, 0.0)))
    fix = []
    for k in range(p.flange_bolt_n):
        th = 2 * math.pi * k / p.flange_bolt_n
        bx, by = p.flange_bolt_pcd / 2 * math.cos(th), p.flange_bolt_pcd / 2 * math.sin(th)
        fix += [fc.on_cylinder(mesh, (bx, by, 0), (0, 0, 1), 3.3), fc.annulus(mesh, 2, z_top, (bx, by), 3.3, 5.5)]
    steel = _bush_elems(mesh)
    mats = [(fc.AL7075_T651, ~steel)]
    if steel.any():
        from orchard_rover import cycloid_check as cc
        mats.append((fc.Material("SUJ2 담금질", 206_000.0, 0.30, cc.BUSH_SY, "cycloid_check.BUSH_SY"), steel))
    return fc.Model(mesh, mats, fixed=[("m6", _nonempty("m6", _cat(*fix)), (1, 2, 3))], rigid=rigid)


def _flange_combine(w: Dict[str, float]) -> Dict[str, float]:
    """손계산과 같은 조합: (FEA von Mises + 압입 면압 p_fit 손계산) 으로 SF.

    핀 구멍 면은 강체 반원으로 눌러 입구 모서리가 특이 (강체 펀치 끝) 라 1 mm 안은 판정에서 뺀다.
    그 값 (peak_sf_all) 은 접촉 해석이 아니므로 참고로만 둔다. 핀 지압 자체는 손계산이 판정한다.
    """
    fl = flange_load()
    out = dict(w)
    out["sf"] = fc.AL7075_T651.Sy / (w["vm"] + fl["p_fit"])
    out["note_combine"] = f"vM {w['vm']:.0f} + 압입 {fl['p_fit']:.0f} MPa"
    return out


# ---------------------------------------------------------------------------
# 상완 측판
# ---------------------------------------------------------------------------
def _upper_shapes():
    from orchard_rover.arm_assembly import make_upper_arm, upper_plate_y
    from orchard_rover.shoulder_joint import ShoulderParams, elbow_params

    p2, p3 = ShoulderParams(), elbow_params()
    return make_upper_arm(p2, p3, upper_plate_y(p2)), p2, p3


def upper_plate_load(joint: str) -> Dict[str, float]:
    from orchard_rover import arm_check as ac
    from orchard_rover import cycloid_check as cc
    from orchard_rover.arm_assembly import UPPER_LEN
    from orchard_rover.shoulder_joint import ShoulderParams, elbow_params

    p = ShoulderParams() if joint == "J2" else elbow_params()
    x0 = -1.0 if joint == "J2" else UPPER_LEN - 1.0
    hand = ac.plate_strength()["upper_plate_J2_rail_end"]["SF"] if joint == "J2" else float("nan")
    return {"t": cc.rated_torque_nm(p) * 1000.0, "v": ac.DYN * ac.weight_beyond(x0), "hand": hand, "p": p}


def upper_plate_model(joint: str, mesh: fc.Mesh) -> fc.Model:
    from orchard_rover.arm_assembly import (PLATE_T, RAIL, RAIL_END, RAIL_END_J2, RAIL_GAP, UPPER_LEN, _flange_bolts,
                                            upper_plate_y)

    ld = upper_plate_load(joint)
    p = ld["p"]
    y_plate = upper_plate_y(p if joint == "J2" else upper_plate_load("J2")["p"])
    y_face = y_plate + PLATE_T                       # 레일·플랜지 면 (+Y)
    cx = 0.0 if joint == "J2" else UPPER_LEN
    ax = (0, 1, 0)
    flange = []
    for bx, bz in _flange_bolts(cx, p):
        flange += [fc.on_cylinder(mesh, (bx, 0, bz), ax, 3.3), fc.annulus(mesh, 1, y_face, (bx, bz), 3.3, 5.5)]
    x_lo, x_hi = (RAIL_END_J2, UPPER_LEN - RAIL_END)
    z_in, z_out = RAIL_GAP / 2, RAIL_GAP / 2 + RAIL

    def rail(n):
        return (n[:, 0] >= x_lo) & (n[:, 0] <= x_hi) & (np.abs(n[:, 2]) >= z_in) & (np.abs(n[:, 2]) <= z_out)

    fix = _nonempty("rail", fc.on_plane(mesh, 1, y_face, where=rail))
    sgn = 1.0 if joint == "J2" else -1.0             # J3 는 레일이 −X 쪽
    return fc.Model(mesh, [(fc.AL6061_T6, _all(mesh))], fixed=[("rail", fix, (1, 2, 3))],
                    rigid=[fc.RigidLoad("flange", _nonempty("flange", _cat(*flange)), (cx, y_face, 0.0),
                                        (0.0, 0.0, -sgn * ld["v"]), (0.0, sgn * ld["t"], 0.0))])


# ---------------------------------------------------------------------------
# 케이스 목록
# ---------------------------------------------------------------------------
def cases(p: Optional[SuspensionParams] = None) -> Dict[str, Case]:
    p = p or real_params()
    ro = rocker_out_load(p)
    rb = rocker_brake_load(p)
    dl = diff_load(p)
    fl = fork_load(p)
    fr = _post_frame(p)
    pts = p.side_points()

    rr = rocker_rear_load(p)
    pc_ld = pivot_clamp_load(p)

    def rocker_variants(kind: str):
        def build(mesh):
            if kind == "out":
                v = [{"f_wheel": (0.0, s * ro["f_lat"], ro["n_dyn"])} for s in (1.0, -1.0)]
            elif kind == "brake":
                v = [{"f_wheel": (-rb["b"], 0.0, rb["n"])}]
            elif kind == "rear":
                v = [{"f_bogie": (0.0, s * rr["f_lat"], rr["n_dyn"])} for s in (1.0, -1.0)]
            else:
                f, th, tv = dl["f"], dl["tilt_h"], dl["tilt_v"]
                v = [{"f_rod": (s * f, -f * th, s * f * tv)} for s in (1.0, -1.0)]
            return None, [lambda m, kw=kw: rocker_model(p, m, **kw) for kw in v]
        return build

    def single(fn):
        return lambda mesh: (None, [fn])

    ux, uz = pts["U"]
    px, pz = pts["P"]

    def upright_region(m: fc.Mesh) -> np.ndarray:
        # 상방 암: P 보스 위 ~ U 보스 아래 (손계산 단면 구간)
        return (m.nodes[:, 2] > pz + 60) & (m.nodes[:, 2] < uz - 40) & (np.abs(m.nodes[:, 0] - px) < 80)

    rocker_far = lambda m: ~standoff_junction_zone(p, m, "rocker")
    bogie_far = lambda m: ~standoff_junction_zone(p, m, "bogie")

    # 노드 응력은 맞닿은 요소끼리 평균되므로 강 핀·Al 포스트 경계 노드는 빼고 한 재료 노드만 본다
    def pin_region(m: fc.Mesh) -> np.ndarray:
        return (np.hypot(m.nodes[:, 0], m.nodes[:, 1]) < 6.0 + 1e-6) & (m.nodes[:, 2] > fr["z_col"] + 0.3)

    def post_region(m: fc.Mesh) -> np.ndarray:
        return np.hypot(m.nodes[:, 0], m.nodes[:, 1]) > 6.5

    sf_d = dl["sf"]
    rocker_part = "로커 판 + 상자 판" if p.rocker_box else "로커 판"
    bogie_variants = lambda mesh: (None, [lambda m, s=s: bogie_model(p, m, "out", s) for s in (1.0, -1.0)])
    out = {
        "rocker_out": Case("rocker_out", rocker_part, "전방 휠 수직 + 횡력 0.5 N (×3)", 6.0, lambda: _rocker_shape(p),
                           rocker_variants("out"), ro["hand"], "rocker_bending_outplane", exclude_mm=6.0,
                           region=rocker_far),
        "rocker_brake": Case("rocker_brake", rocker_part, f"비상정지 {rb['case']} 수직 + 제동력 + 토크 반력 (×3)", 6.0,
                             lambda: _rocker_shape(p), rocker_variants("brake"), rb["hand"], "rocker_bending_inplane",
                             exclude_mm=6.0, region=rocker_far),
        "rocker_rear": Case("rocker_rear", f"{rocker_part} (후방 암)", "보기 휠 합력 + 횡력 0.5 N (×3) 을 B 에", 6.0,
                            lambda: _rocker_shape(p), rocker_variants("rear"), float("nan"), "손계산 없음 (면외)",
                            exclude_mm=6.0, region=rocker_far),
        "pivot_clamp": Case("pivot_clamp", "피벗 클램프 (7075-T651, P2)",
                            f"축 뿌리 최대 굽힘 ({pc_ld['kind']} {pc_ld['case']}, ×3)", 3.0,
                            lambda: _pivot_clamp_shape(p), single(lambda m: pivot_clamp_model(p, m)), pc_ld["hand"],
                            "pivot_clamp_seat (축 뿌리 면압)", exclude_mm=3.0, view=(0, 2)),
        "bogie_out": Case("bogie_out", "보기 판·외측 판 (7075 10t)", "중간·후방 휠 수직 + 횡력 0.5 N (×3)", 5.0,
                          lambda: _bogie_shape(p), bogie_variants, float("nan"), "손계산 없음 (판 굽힘)", exclude_mm=5.0,
                          region=bogie_far),
        "bogie_brake": Case("bogie_brake", "보기 판·외측 판 (7075 10t)", "비상정지 수직 + 제동력 + 토크 반력 (×3)", 5.0,
                            lambda: _bogie_shape(p), lambda mesh: (None, [lambda m: bogie_model(p, m, "brake")]),
                            float("nan"), "손계산 없음 (판 굽힘)", exclude_mm=5.0, region=bogie_far),
        "rocker_upright": Case("rocker_upright", "로커 판 상방 암", "차동 링크 힘 (×3, 15° 경사·비상정지 최악)", 6.0,
                               lambda: _rocker_shape(p), rocker_variants("upright"), sf_d["diff_rocker_upright"],
                               "diff_rocker_upright", exclude_mm=6.0,
                               region=lambda m: upright_region(m) & rocker_far(m)),
        "diff_bar": Case("diff_bar", "차동 바", "링크 힘 양 끝 (×3, 기울기 분력 포함)", 4.0, lambda: _diff_bar_shape(p),
                         lambda mesh: (None, [lambda m, s=s: diff_bar_model(p, m, s) for s in (1.0, -1.0)]),
                         sf_d["diff_bar"], "diff_bar", exclude_mm=4.0, view=(1, 0)),
        "diff_pin": Case("diff_pin", "차동 핀 Ø12 (SCM440 조질)", "바 중면 높이 2F (×3)", 2.5, lambda: _post_shape(p),
                         single(lambda m: diff_post_model(p, m)), sf_d["diff_pin"], "diff_pin", exclude_mm=2.0,
                         region=pin_region, view=(0, 2), refine=(((0, 0, fr["z_col"]), 12.0, 1.0),)),
        "diff_post": Case("diff_post", "차동 포스트 (Al)", "바 중면 높이 2F (×3)", 2.5, lambda: _post_shape(p),
                          single(lambda m: diff_post_model(p, m)), sf_d["diff_post"], "diff_post", exclude_mm=3.0,
                          region=post_region, view=(0, 2), refine=(((0, 0, fr["z_col"]), 12.0, 1.0),)),
        "wheel_shaft": Case("wheel_shaft", "휠축 Ø25 (보기)", "수직·제동 합력 + 설계 토크 (×3), 키 홈 둘레 제외", 2.0,
                            lambda: _shaft_shape(p), single(lambda m: wheel_shaft_model(p, m)),
                            p.wheel_shaft_check()["yield_bogie"], "wheel_shaft (yield_bogie)", exclude_mm=2.0,
                            region=lambda m: ~keyway_zone(p, m), view=(1, 2),
                            refine=(((0, p.derived["y_wheel_c"], 10.0), 16.0, 1.2),)),
        "wheel_shaft_keyway": Case("wheel_shaft_keyway", "휠축 키 홈 (참고)", "같은 하중, 키 홈 둘레만 (각진 끝 특이)", 2.0,
                                   lambda: _shaft_shape(p), single(lambda m: wheel_shaft_model(p, m)),
                                   p.wheel_shaft_check()["yield_bogie"], "wheel_shaft (yield_bogie)", exclude_mm=2.0,
                                   region=lambda m: keyway_zone(p, m), view=(1, 2),
                                   refine=(((0, p.derived["y_wheel_c"], 10.0), 16.0, 1.2),)),
        "front_fork": Case("front_fork", "전방 외측 포크" if p.rocker_box else "전방 내측 포크",
                           "자유 측 베어링 반력 (횡력 짝힘 포함, ×3)" if p.rocker_box else "고정 측 베어링 반력 + 횡력 (×3)",
                           5.0, lambda: _fork_shape(p), single(lambda m: fork_model(p, m)), fl["hand"],
                           "외팔보 손계산 (이 보고서)", exclude_mm=5.0),
        "j2_flange": Case("j2_flange", "J2 출력 플랜지 (7075, 강 부시)", "정격 토크 112.8 N·m 출력 핀 힘 (K_LOAD)", 3.0, _flange_shape,
                          lambda mesh: (None, [flange_model]), flange_load()["hand"], "SF_flange_pin_bearing (D5)",
                          exclude_mm=1.0, view=(0, 1), region=_flange_al_region,
                          combine=_flange_combine,
                          refine=tuple(((34.0 * math.cos(2 * math.pi * k / 8), 34.0 * math.sin(2 * math.pi * k / 8), 3.0),
                                        6.0, 0.8) for k in range(8))),
        "upper_plate_j2": Case("upper_plate_j2", "상완 J2 측판", "J2 정격 토크 + 팔 무게 ×1.5", 5.0,
                               lambda: _upper_shapes()[0]["upper_plate_J2"][0], single(lambda m: upper_plate_model("J2", m)),
                               upper_plate_load("J2")["hand"], "upper_plate_J2_rail_end", exclude_mm=5.0),
        "upper_plate_j3": Case("upper_plate_j3", "상완 J3 측판", "J3 정격 토크 + 바깥 무게 ×1.5", 5.0,
                               lambda: _upper_shapes()[0]["upper_plate_J3"][0], single(lambda m: upper_plate_model("J3", m)),
                               float("nan"), "손계산 없음", exclude_mm=5.0),
    }
    return out


def _diff_bar_shape(p: SuspensionParams):
    from orchard_rover import rocker_bogie_cad as rc

    return rc.make_diff_bar(p)


def _pivot_clamp_shape(p: SuspensionParams):
    from orchard_rover import rocker_bogie_cad as rc

    return rc.make_pivot_clamp(p)


# ---------------------------------------------------------------------------
# 실행
# ---------------------------------------------------------------------------
def run_case(case: Case, size: Optional[float] = None, workdir: Optional[Path] = None,
             keep: bool = False) -> Dict[str, object]:
    """메시 → 하중 변형마다 풀이 → 최악 (SF 최소) 값. keep=True 면 최악 Result 를 함께 돌려준다."""
    import tempfile

    size = size or case.size
    with tempfile.TemporaryDirectory() as td:
        wd = Path(workdir) if workdir else Path(td)
        wd.mkdir(parents=True, exist_ok=True)
        step = fc.export_step(case.shape(), wd / f"{case.key}.step")
        mesh = fc.mesh_step(step, size, wd, refine=case.refine)
        _, variants = case.build(mesh)
        best, best_res = None, None
        for k, make in enumerate(variants):
            model = make(mesh)
            try:
                res = fc.solve(model, wd / f"v{k}")
            except RuntimeError as e:
                if "jacobian" not in str(e) or mesh.straight:
                    raise
                # 곡선 2차 요소가 작은 형상 (스냅링 홈 등) 에서 뒤집힘 → 곧은 변 2차 요소로 다시
                mesh = fc.mesh_step(step, size, wd, refine=case.refine, straight=True)
                mesh.straight = True
                _, variants = case.build(mesh)
                model = variants[k](mesh)
                res = fc.solve(model, wd / f"v{k}s")
            region = case.region(mesh) if case.region else None
            w = res.worst(case.exclude_mm, region, case.exclude_only)
            if case.combine:
                w = case.combine(w)
            w["variant"] = k
            if best is None or w["sf"] < best["sf"]:
                best, best_res = w, res
    hand = case.hand_sf
    diff = (best["sf"] - hand) / hand if hand == hand else float("nan")
    out = {"key": case.key, "part": case.part, "load": case.load, "size": size, "nodes": mesh.n_nodes,
           "elements": len(mesh.tets), "fea_sf": best["sf"], "fea_vm": best["vm"], "peak_sf_all": best["sf_peak_all"],
           "hand_sf": hand, "hand_ref": case.hand_ref, "diff": diff, "pass": best["sf"] >= C7_SF,
           "at": (best["x"], best["y"], best["z"]), "max_disp": best["max_disp"], "variant": best["variant"]}
    if keep:
        out["result"] = best_res
    return out


def plot_result(case: Case, res: fc.Result, path: Path, title: str) -> None:
    """표면 노드 von Mises 산점도 (case.view 투영)."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    m = res.mesh
    s = m.surface
    a, b = case.view
    names = "XYZ"
    order = np.argsort(res.vm[s])
    x, y, v = m.nodes[s, a][order], m.nodes[s, b][order], res.vm[s][order]
    fig, ax = plt.subplots(figsize=(7.5, 6.0), dpi=110)
    sc = ax.scatter(x, y, c=v, s=2.0, cmap="viridis", vmin=0, vmax=float(np.percentile(res.vm[s], 99.9)))
    k = int(np.argmax(np.where(res.far_mask(case.exclude_mm, case.exclude_only), res.vm / res.sy, -1)))
    ax.plot(m.nodes[k, a], m.nodes[k, b], "rx", ms=12, mew=2, label="판정 노드 (최소 SF)")
    bc = res.bc_nodes
    ax.scatter(m.nodes[bc, a], m.nodes[bc, b], s=0.5, c="#d0d0d0", alpha=0.3, label="경계·하중 노드")
    ax.set_aspect("equal")
    ax.set_xlabel(f"{names[a]} (mm)")
    ax.set_ylabel(f"{names[b]} (mm)")
    ax.set_title(title, fontsize=10)
    ax.legend(loc="best", fontsize=8)
    fig.colorbar(sc, ax=ax, label="von Mises (MPa)", shrink=0.8)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)


def convergence(key: str = "rocker_out", sizes=(6.0, 3.0, 2.0, 1.5), radius: float = 45.0) -> List[Dict[str, object]]:
    """메시 수렴: 전체 요소 크기는 기본값으로 두고, 기본 메시의 판정 노드 둘레 (반경 radius) 를 sizes 로 잘게.

    첫 값은 국부 세분 없음 (기본 메시). 판정 SF 가 수렴하면 실제 응력, 계속 내려가면 기하 특이 (각진 모서리).
    """
    case = cases()[key]
    base = run_case(case)
    out = [dict(base, local=case.size)]
    for h in sizes[1:]:
        c = dataclasses.replace(case, refine=tuple(case.refine) + ((base["at"], radius, h),))
        out.append(dict(run_case(c), local=h))
    return out


LIMIT_KEYS = ("rocker_out", "rocker_brake", "rocker_upright", "rocker_rear", "pivot_clamp", "bogie_out", "bogie_brake",
              "diff_bar", "diff_pin", "diff_post", "wheel_shaft", "front_fork")


def rocker_whatif(plate_t: float, keys=("rocker_out", "rocker_brake")) -> Dict[str, Dict[str, object]]:
    """수정안 검토용 (CAD 는 고치지 않음): 로커 판 두께만 바꾼 파라미터로 같은 케이스를 푼다."""
    p = dataclasses.replace(real_params(), plate_t=plate_t)
    cs = cases(p)
    return {k: run_case(cs[k]) for k in keys}


def _setup_font() -> None:
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import font_manager, rcParams

    for name in ("Malgun Gothic", "NanumGothic", "AppleGothic", "Noto Sans CJK KR"):
        if any(f.name == name for f in font_manager.fontManager.ttflist):
            rcParams["font.family"] = name
            break
    rcParams["axes.unicode_minus"] = False


def main() -> None:
    """전 케이스 + 수렴 + 외팔보 검증 → output/fea/ (그림, fea_results.txt)."""
    import json

    _setup_font()
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for key, case in cases().items():
        try:
            r = run_case(case, keep=True)
        except RuntimeError as e:          # 다른 모듈 형상이 바뀌어 경계 노드를 못 찾는 등: 기록하고 계속
            print(f"{key:15s} 실패: {e}")
            continue
        res = r.pop("result")
        plot_result(case, res, OUT / f"{key}.png",
                    f"{case.part}: {case.load}\nFEA SF {r['fea_sf']:.2f} (손계산 {r['hand_sf']:.2f}), 요소 {r['size']:g} mm")
        rows.append(r)
        print(f"{key:15s} FEA {r['fea_sf']:6.2f}  hand {r['hand_sf']:6.2f}  diff {r['diff']*100:+6.1f}%  "
              f"peak {r['peak_sf_all']:6.2f}  nodes {r['nodes']}")
    # S11 한도 140 kg (구동체만 늘림): 질량에 민감한 서스펜션 케이스
    lim = cases(limit_params())
    rows_lim = []
    for key in LIMIT_KEYS:
        r = run_case(lim[key], keep=True)
        res = r.pop("result")
        plot_result(lim[key], res, OUT / f"{key}_140kg.png",
                    f"{lim[key].part} (140 kg): {lim[key].load}\nFEA SF {r['fea_sf']:.2f}, 요소 {r['size']:g} mm")
        rows_lim.append(r)
        print(f"{key:15s} 140 kg FEA {r['fea_sf']:6.2f}")
    (OUT / "fea_results.json").write_text(json.dumps({"cases": rows, "limit_140kg": rows_lim}, ensure_ascii=False,
                                                     indent=1, default=float), encoding="utf-8")   # 수렴 실패 대비
    conv = convergence()
    conv_pin = convergence("diff_pin", sizes=(1.0, 0.6, 0.4), radius=6.0)
    cant = [fc.cantilever_check(order=o) for o in (2, 1)]
    (OUT / "fea_results.json").write_text(json.dumps({"cases": rows, "limit_140kg": rows_lim, "convergence": conv,
                                                      "convergence_pin": conv_pin, "cantilever": cant},
                                                     ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    _plot_convergence(conv, OUT / "convergence_rocker_out.png")
    lines = ["# C7 FEA 결과 (fea_cases.main)", "",
             "| 케이스 | 부품 | FEA SF | 손계산 SF | 차이 | 판정 (≥ 2.5) | 노드 |", "|---|---|---:|---:|---:|---|---:|"]
    for r in rows:
        lines.append(f"| {r['key']} | {r['part']} | {r['fea_sf']:.2f} | {r['hand_sf']:.2f} | {r['diff'] * 100:+.0f}% | "
                     f"{'통과' if r['pass'] else '미달'} | {r['nodes']} |")
    lines += ["", f"S11 한도 {LIMIT_MASS_KG:g} kg (구동체 {limit_params().robot_mass_kg:.2f} kg):", "",
              "| 케이스 | FEA SF | 판정 |", "|---|---:|---|"]
    lines += [f"| {r['key']} | {r['fea_sf']:.2f} | {'통과' if r['pass'] else '미달'} |" for r in rows_lim]
    lines += ["", "수렴 (rocker_out, 판정 노드 둘레 국부 요소): "
              + ", ".join(f"{c['local']:g} mm → {c['fea_sf']:.3f} ({c['nodes']} 노드)" for c in conv),
              "수렴 (diff_pin, 핀·기둥 끝 둘레): "
              + ", ".join(f"{c['local']:g} mm → {c['fea_sf']:.3f} ({c['nodes']} 노드)" for c in conv_pin),
              "외팔보: " + ", ".join(f"차수 {c['order']} 처짐비 {c['tip_ratio']:.3f} 응력비 {c['sigma_ratio']:.3f}" for c in cant)]
    (OUT / "fea_results.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def _plot_convergence(conv: List[Dict[str, object]], path: Path) -> None:
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(6, 4), dpi=110)
    n = [c["local"] for c in conv]
    ax.plot(n, [c["fea_sf"] for c in conv], "o-", label="판정 SF (경계 근처 제외)")
    ax.plot(n, [c["peak_sf_all"] for c in conv], "s--", label="전체 최소 SF (경계 포함)")
    ax.axhline(C7_SF, color="r", lw=1, label="기준 2.5")
    ax.axhline(conv[0]["hand_sf"], color="gray", lw=1, ls=":", label="손계산")
    for c in conv:
        ax.annotate(f"{c['nodes'] // 1000}k 노드", (c["local"], c["fea_sf"]), fontsize=8, xytext=(3, 3),
                    textcoords="offset points")
    ax.invert_xaxis()
    ax.set_xlabel("판정 노드 둘레 요소 크기 (mm)")
    ax.set_ylabel("항복 SF")
    ax.set_title("메시 수렴: 로커 판 면외 케이스")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


if __name__ == "__main__":
    main()
