"""Rocker-Bogie 준정적 주행 시뮬레이션 (WBS C8) — 15° 경사, 100 mm 턱.

모델 (순수 Python, numpy + scipy):
- 기구학: 차체 (X 위치는 주어짐) 의 높이 z, 피치 β, 롤 φ, 좌측 로커 상대각 θL, 보기 상대각 ψL·ψR.
  우측 로커 θR 은 차동 바 연동 (SuspensionParams.differential_response) 으로 정해진다.
  자세 = 중력 위치 에너지 최소 (마찰 없는 수동 기구의 준정적 평형), 조건: 휠이 지면 밑으로 들어가지 않음,
  로커 ±14°, 보기 ±15° 멈춤 (rocker_bogie_params). 휠 중심 경로는 지면을 휠 반경만큼 띄운 곡선 (턱 모서리는 원호).
- 정역학: 접지 접촉마다 수직 N, 접선 T (구동·제동). 식 9 개 = 차량 전체 Fx, Fz, 피치, 롤, 요 + 보기 2 + 로커 2
  (차동 바는 두 로커에 같은 힘 F_d, 멈춤에 닿은 관절은 멈춤 모멘트). 미지수가 더 많아 구동력 배분은 최적화로 정한다:
  가장 큰 마찰 이용률 max |T|/N 이 최소가 되는 배분 (선형 계획 + 이분법) = 필요 μ.
  구름 저항은 traction_check 와 같게 N × c 의 저항력으로 넣고, 마찰 수요 T 는 그것까지 포함한다 (6WD 경사 한계 atan(μ − c)).
- 턱 첫 진입: 휠이 바닥과 모서리에 동시에 닿는 순간 (바닥 접촉을 뗀 모서리 접촉) 을 따로 본다 (traction_check.step_climb 와 같은 순간).
  양쪽 턱에서 같은 순간 모서리에 오는 휠은 모두 모서리 접촉만.
- 질량·CG (S7 판정): Rover.package — 질량 묶음 + 팔 운반 자세 T3 순기구학 CG (URDF 링크 분포). 구동 배분은 최적 (하한),
  alloc 으로 고정 비율 배분과 비교 (docs/drive-sim.md 4절: 턱 모드 배분이 펌웨어에 필요).

한계: 강체·쿨롱 마찰·준정적 (관성, 타이어 변형, 미끄럼 동역학 없음). 횡방향 힘 없음 (종경사만). 차체 요 없음.
단위: mm, N, deg (입출력), 내부 rad.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import linprog, minimize

from orchard_rover import traction_check as tc
from orchard_rover.rocker_bogie_params import SuspensionParams

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output" / "drive_sim"
G = 9.81
MU = tc.MU_CLIMB                       # 0.6 (S6, S7)
CRR = tc.ROLLING_RESISTANCE[MU]        # 0.08 (잠정)
WHEELS = ("front", "mid", "rear")
SIDES = (("left", 1.0), ("right", -1.0))
LIFT_TOL = 1.0                         # mm, 이보다 뜨면 접촉 없음
FRICTION_FACES = 16                    # 마찰 원 근사 다각형 면 수
CONTACT_TOL = 0.3                      # mm, 두 지형 요소에 동시에 닿는 판정

Terrain = List[Tuple[float, float]]

# 질량 묶음 (docs/mass-reduction.md 권장 묶음 134.5 kg, S11 한계 140 kg 은 구동체 쪽 증가로 본다)
PACKAGES = {"134.5": (99.80, 31.65, 3.0), "140": (105.35, 31.65, 3.0)}     # (구동체, 팔, 툴) kg
BODY_CG_X = 0.0                        # 구동체 CG X (로커 피벗 기준, 게이트 가정). F11 배치로 확정
# 운반 자세 T3 (뒤로 접기, 기본): transport_check.CANDIDATES["T3_fold_back"], urdf_export SRDF "transport"
ARM_POSE_T3 = {"J1": 180.0, "J2": 60.0, "J3": -120.0, "J4": 0.0, "J5": 60.0, "J6": 0.0}
ARM_POSE_T1 = {"J1": 0.0, "J2": 80.0, "J3": -120.0, "J4": 0.0, "J5": 60.0, "J6": 0.0}
URDF = ROOT / "output" / "urdf" / "orchard_rover_description" / "urdf" / "orchard_rover.urdf"


def _rot_axis(axis: Sequence[float], a: float) -> np.ndarray:
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * kx + (1 - math.cos(a)) * kx @ kx


def arm_pose_cg(q_deg: Dict[str, float], arm_kg: float, tool_kg: float,
                urdf: Path = URDF) -> Tuple[float, Tuple[float, float, float]]:
    """팔 (J1 부터 플랜지까지) + 툴 CG (차체 좌표 mm, X 로커 피벗 기준, Z 지면 기준).

    URDF (urdf_export, CAD 밀도 질량) 의 링크 CoM 분포를 그대로 쓰고 총량만 arm_kg 로 늘린다 (`잠정`:
    구매품 모터·감속기가 링크마다 고르게 무겁다고 봄). 툴은 플랜지 원점 점질량 (load_cases tool_reach 와 같은 가정).
    """
    import xml.etree.ElementTree as ET

    root = ET.parse(urdf).getroot()
    links = {}
    for ln in root.findall("link"):
        it = ln.find("inertial")
        if it is not None:
            links[ln.get("name")] = (float(it.find("mass").get("value")),
                                     np.array([float(v) for v in it.find("origin").get("xyz").split()]))
    child_of = {j.find("parent").get("link"): j for j in root.findall("joint")}
    rot, pos = np.eye(3), np.zeros(3)
    name, pts = "base_link", []
    while name in child_of:
        j = child_of[name]
        pos = pos + rot @ np.array([float(v) for v in j.find("origin").get("xyz").split()])
        if j.get("type") == "revolute":
            ax = [float(v) for v in j.find("axis").get("xyz").split()]
            rot = rot @ _rot_axis(ax, math.radians(q_deg.get(j.get("name"), 0.0)))
        name = j.find("child").get("link")
        if name in links:
            m, c = links[name]
            pts.append((m, pos + rot @ c))
    m_cad = sum(m for m, _ in pts)
    k = arm_kg / m_cad
    tot = arm_kg + tool_kg
    c = (sum(k * m * v for m, v in pts) + tool_kg * pos) / tot * 1000.0
    return tot, (float(c[0]), float(c[1]), float(c[2]))


def flat() -> Terrain:
    return [(-1e5, 0.0), (1e5, 0.0)]


def step(x0: float, h: float) -> Terrain:
    return [(-1e5, 0.0), (x0, 0.0), (x0, h), (1e5, h)]


def ramp(x0: float, deg: float, length: float = 6000.0) -> Terrain:
    a = math.radians(deg)
    return [(-1e5, 0.0), (x0, 0.0), (x0 + length * math.cos(a), length * math.sin(a)),
            (x0 + length * math.cos(a) + 1e5, length * math.sin(a))]


# ---------------------------------------------------------------------------
# 지형 접촉 (휠 중심 높이 곡선)
# ---------------------------------------------------------------------------
def features(terrain: Terrain, x: float, r: float) -> List[Tuple[float, np.ndarray, str]]:
    """휠 중심 X 에서 닿을 수 있는 지형 요소: (중심 높이, 접촉 법선, 종류 seg/vertex)."""
    out = []
    for (ax, az), (bx, bz) in zip(terrain[:-1], terrain[1:]):
        dx, dz = bx - ax, bz - az
        length = math.hypot(dx, dz)
        if abs(dx) < 1e-9:
            continue
        n = np.array([-dz, dx]) / length
        if n[1] < 0:
            n = -n
        x0, x1 = ax + r * n[0], bx + r * n[0]
        if x0 - 1e-9 <= x <= x1 + 1e-9:
            z = az + r * n[1] + (x - x0) * dz / dx
            out.append((z, n, "seg"))
    for vx, vz in terrain[1:-1]:
        d = x - vx
        if abs(d) < r:
            z = vz + math.sqrt(r * r - d * d)
            out.append((z, np.array([d, z - vz]) / r, "vertex"))
    return out


def center_height(terrain: Terrain, x: float, r: float, vertex: bool = True) -> float:
    """휠 중심 높이 곡선. vertex=False: 모서리 원호를 뺀다 (턱 첫 진입 직전, 휠이 아직 바닥에 있는 자세)."""
    return max(f[0] for f in features(terrain, x, r) if vertex or f[2] == "seg")


ClimbSet = Tuple[Tuple[str, str], ...]


def _climb_set(climb) -> ClimbSet:
    """climb 인자 정규화: None, (side, wheel), 또는 그 목록 → ((side, wheel), ...)."""
    if not climb:
        return ()
    if isinstance(climb[0], str):
        return (tuple(climb),)
    return tuple(tuple(c) for c in climb)


# ---------------------------------------------------------------------------
# 기구
# ---------------------------------------------------------------------------
def _rot(a: float, v: np.ndarray) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def _tau(r: np.ndarray, f: np.ndarray) -> float:
    """XZ 평면 모멘트 (X 오른쪽, Z 위에서 반시계 +, 앞 들림 +)."""
    return float(r[0] * f[1] - r[1] * f[0])


@dataclass
class Rover:
    p: SuspensionParams
    mass: float
    cg: Tuple[float, float, float]           # (X, Y, Z) 정지 자세 기준, X 는 로커 피벗 기준
    rel: Dict[str, np.ndarray] = field(init=False)
    diff_table: Tuple[np.ndarray, np.ndarray, np.ndarray] = field(init=False)

    def __post_init__(self) -> None:
        pts = self.p.side_points()
        P = np.array(pts["P"])
        B = np.array(pts["B"])
        self.rel = {"F": np.array(pts["F"]) - P, "B": B - P, "U": np.array(pts["U"]) - P,
                    "M": np.array(pts["M"]) - B, "R": np.array(pts["R"]) - B}
        th = np.radians(np.linspace(-20.0, 20.0, 161))
        res = [self.p.differential_response(float(t)) for t in th]
        self.diff_table = (th, np.array([r[1] for r in res]), np.array([r[0] for r in res]))
        self.r = self.p.derived["wheel_r"]
        self.y_p = self.p.derived["y_rocker_c"]
        self.y_w = self.p.derived["y_wheel_c"]
        self.z_p0 = self.p.z_rocker_pivot

    @classmethod
    def transport(cls, p: Optional[SuspensionParams] = None) -> "Rover":
        """운반 자세 (팔 전개 중 주행 금지, S9): 완성 질량, CG = load_cases transport + _case_cg_z.
        load_cases 는 팔·툴 CG 를 J1 축 (X 300) 에 둔다 (단순화). 실제 운반 자세 T3 는 Rover.package."""
        from orchard_rover.fea_cases import real_params

        p = p or real_params()
        m, x, y = p.load_cases()["transport"]
        return cls(p, m, (x, y, p._case_cg_z("transport")))

    @classmethod
    def package(cls, body_kg: float, arm_kg: float, tool_kg: float = 3.0,
                arm_pose: Optional[Dict[str, float]] = None, body_cg_x: float = BODY_CG_X,
                p: Optional[SuspensionParams] = None) -> "Rover":
        """질량 묶음 (구동체·팔·툴) 과 팔 운반 자세로 CG 를 직접 계산.

        구동체 CG: X = body_cg_x (로커 피벗 기준, 게이트 가정 0), Y 0, Z = body_cg_z (게이트 가정 450).
        팔·툴 CG: URDF 링크 질량 분포를 팔 질량에 맞춰 늘리고 운반 자세 순기구학으로 (arm_pose_cg).
        """
        from orchard_rover.fea_cases import real_params

        p = p or real_params()
        pose = arm_pose if arm_pose is not None else ARM_POSE_T3
        m_a, c_a = arm_pose_cg(pose, arm_kg, tool_kg)
        m = body_kg + m_a
        cg = tuple((body_kg * b + m_a * a) / m for b, a in zip((body_cg_x, 0.0, p.body_cg_z), c_a))
        return cls(p, m, cg)

    def theta_right(self, th_l: float) -> float:
        th, tr, _ = self.diff_table
        return float(np.interp(th_l, th, tr))

    def bar_angle(self, th_l: float) -> float:
        th, _, ph = self.diff_table
        return float(np.interp(th_l, th, ph))

    def geometry(self, x_p: float, q: Sequence[float]) -> Dict[str, Dict[str, np.ndarray]]:
        """q = (z_P, β, φ, θL, ψL, ψR) → 측면별 점 (월드 XZ) 과 각."""
        z_p, beta, phi, th_l, psi_l, psi_r = q
        th = {"left": th_l, "right": self.theta_right(th_l)}
        psi = {"left": psi_l, "right": psi_r}
        out = {}
        for side, s in SIDES:
            P = np.array([x_p, z_p + s * self.y_p * math.sin(phi)])
            a = beta + th[side]
            B = P + _rot(a, self.rel["B"])
            out[side] = {"P": P, "F": P + _rot(a, self.rel["F"]), "B": B, "U": P + _rot(a, self.rel["U"]),
                         "M": B + _rot(a + psi[side], self.rel["M"]), "R": B + _rot(a + psi[side], self.rel["R"]),
                         "theta": th[side], "psi": psi[side]}
        return out

    def cg_y_world(self, q: Sequence[float]) -> float:
        """롤 φ 에서 CG 의 Y: 피벗 높이 위 CG 가 낮은 쪽으로 옮겨간다."""
        phi = q[2]
        return self.cg[1] * math.cos(phi) - (self.cg[2] - self.z_p0) * math.sin(phi)

    def cg_world(self, x_p: float, q: Sequence[float]) -> np.ndarray:
        z_p, beta, phi = q[0], q[1], q[2]
        v = _rot(beta, np.array([self.cg[0], self.cg[2] - self.z_p0]))
        return np.array([x_p + v[0], z_p + v[1] + self.cg[1] * math.sin(phi)])

    # -------------------------------------------------------------------
    def pose(self, x_p: float, terrain: Dict[str, Terrain], q0: Optional[Sequence[float]] = None,
             climb=None) -> np.ndarray:
        """위치 에너지 최소 자세. 지면 비침투 (휠 중심 ≥ 높이 곡선), 관절 멈춤.
        climb: 이 휠들은 모서리 원호를 무시 (첫 진입 순간을 바닥 위 자세로 정확히 잡기 위해)."""
        p = self.p
        q0 = np.array(q0 if q0 is not None else [self.z_p0, 0, 0, 0, 0, 0], dtype=float)
        cl = _climb_set(climb)

        def gaps(q):
            g = self.geometry(x_p, q)
            return np.array([g[side][k][1] - center_height(terrain[side], g[side][k][0], self.r,
                                                           vertex=(side, w) not in cl)
                             for side, _ in SIDES for w, k in zip(WHEELS, "FMR")])

        rs, bu, bd = math.radians(p.rocker_stop_deg), math.radians(p.bogie_stop_up_deg), math.radians(p.bogie_stop_down_deg)
        bounds = [(None, None), (-0.6, 0.6), (-0.4, 0.4), (-rs, rs), (-bd, bu), (-bd, bu)]
        cons = [{"type": "ineq", "fun": gaps},
                {"type": "ineq", "fun": lambda q: rs - abs(self.theta_right(q[3]))}]
        # 1) 여섯 휠 모두 접촉 (간격 = 0, 미지수 6 개) 을 먼저 푼다. 관절이 멈춤 안이면 그것이 평형 자세
        from scipy.optimize import least_squares

        lo = [-np.inf, -0.6, -0.4, -rs, -bd, -bd]
        hi = [np.inf, 0.6, 0.4, rs, bu, bu]
        qa = np.clip(q0, np.array(lo) + 1e-9, np.array(hi) - 1e-9)
        ls = least_squares(gaps, qa, bounds=(lo, hi), xtol=1e-12, ftol=1e-12, gtol=1e-12)
        inside = all(lo[i] + 1e-4 < ls.x[i] < hi[i] - 1e-4 for i in range(3, 6)) \
            and abs(self.theta_right(ls.x[3])) < rs - 1e-4
        if np.abs(ls.fun).max() < 0.01 and inside:
            return ls.x
        # 2) 멈춤에 닿거나 휠이 뜨는 경우: 위치 에너지 최소 (부등식), 여러 시작점 중 가장 낮은 것
        starts = [ls.x, q0, q0 + np.array([3.0, 0, 0, 0, 0, 0]), np.array([self.z_p0 + 60.0, 0, 0, 0, 0, 0])]
        best = None
        for qs in starts:
            qs = qs.copy()
            g0 = gaps(qs)                                  # 초기 자세를 지면 위로 (모든 간격 ≥ 0)
            if g0.min() < 0:
                qs[0] -= g0.min() - 1.0
            res = minimize(lambda q: self.cg_world(x_p, q)[1], qs, method="SLSQP", bounds=bounds, constraints=cons,
                           options={"ftol": 1e-10, "maxiter": 500})
            q = res.x
            ok = gaps(q).min() >= -0.05
            if ok and (best is None or self.cg_world(x_p, q)[1] < self.cg_world(x_p, best)[1] - 1e-6):
                best = q
        if best is None:
            raise RuntimeError(f"자세 풀이 실패 x={x_p}: {res.message}, 간격 {gaps(q).min():.3f}")
        return best

    # -------------------------------------------------------------------
    def contacts(self, x_p: float, q: Sequence[float], terrain: Dict[str, Terrain],
                 climb: Optional[Tuple[str, str]] = None) -> List[dict]:
        """접촉 목록 {side, wheel, point(3D), n, t}. climb=(side, wheel) 또는 그 목록: 그 휠은 모서리 (vertex)
        접촉만 (턱 첫 진입, 양쪽 동시 진입이면 두 휠 모두)."""
        g = self.geometry(x_p, q)
        cl = _climb_set(climb)
        out = []
        for side, s in SIDES:
            for w, key in zip(WHEELS, "FMR"):
                c = g[side][key]
                feats = features(terrain[side], c[0], self.r)
                top = max(f[0] for f in feats)
                if c[1] - top > LIFT_TOL:
                    continue
                act = [f for f in feats if f[0] >= top - CONTACT_TOL]
                if (side, w) in cl:
                    act = [f for f in feats if f[2] == "vertex" and abs(f[0] - c[1]) < 2.0] or act
                for _, n, kind in act:
                    pt = c - self.r * n
                    out.append({"side": side, "wheel": w, "y": s * self.y_w, "pt": pt, "n": n,
                                "t": np.array([n[1], -n[0]]), "kind": kind})
        return out

    def statics(self, x_p: float, q: Sequence[float], terrain: Dict[str, Terrain], mu_max: float = 3.0,
                crr: float = CRR, climb: Optional[Tuple[str, str]] = None,
                direction: float = 1.0, yaw: bool = True,
                alloc: Optional[Dict[str, float]] = None) -> Dict[str, object]:
        """필요 μ 와 그때의 접촉 힘. direction: +1 전진 (구름 저항 −t), −1 후진.

        alloc=None: 구동력 배분을 자유롭게 (최적 배분 = 어떤 토크 제어로도 이보다 낮출 수 없는 하한).
        alloc={"left_front": w, ...}: 휠 구동력 (접촉 T 합) = w × κ (κ 공통 미지수) 로 묶는다 — 고정 비율 제어 비교용
        (모두 1 = 같은 토크, 평지 하중 = 하중 비례 배분).

        yaw=False: 요·횡력 평형을 뺀다 (traction_check.step_climb 처럼 좌우 구동력이 자유롭게 한 휠을 민다고 보는 비교용).

        접촉마다 수직 N, 종방향 T, 횡방향 S (월드 Y). 마찰: √(T² + S²) ≤ μ N 을 내접 16 각형으로 (최대 2 % 보수적).
        S 는 한쪽 턱처럼 좌우 종방향 힘이 달라 생기는 요 모멘트를 타이어 횡력으로 받게 한다 (스키드 차량과 같음).
        """
        p = self.p
        g = self.geometry(x_p, q)
        cs = self.contacts(x_p, q, terrain, climb)
        nc = len(cs)
        # 변수: N (nc), T (nc), S (nc), F_d, 보기 멈춤 L/R, 로커 멈춤 L/R
        nv = 3 * nc + 5 + (1 if alloc else 0)
        ia, ib, isd = 0, nc, 2 * nc
        i_fd, i_stop = 3 * nc, 3 * nc + 1
        rows, rhs = [], []

        def force_cols(k: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
            """접촉 k 의 힘 (X, Y, Z) 계수: F_xz = N (n − crr·dir·t) + T t, F_y = S."""
            c = cs[k]
            fx, fy, fz = np.zeros(nv), np.zeros(nv), np.zeros(nv)
            fx[ia + k] = c["n"][0] - crr * direction * c["t"][0]
            fz[ia + k] = c["n"][1] - crr * direction * c["t"][1]
            fx[ib + k] = c["t"][0]
            fz[ib + k] = c["t"][1]
            fy[isd + k] = 1.0
            return fx, fy, fz

        fcols = [force_cols(k) for k in range(nc)]
        w = self.mass * G
        cg = self.cg_world(x_p, q)
        cg_y = self.cg_y_world(q)
        # 차량 전체: Fx, Fy, Fz, 피치 (XZ), 롤 (X 축), 요 (Z 축)
        rows.append(sum(f[0] for f in fcols)); rhs.append(0.0)
        rows.append(sum(f[1] for f in fcols)); rhs.append(0.0)
        rows.append(sum(f[2] for f in fcols)); rhs.append(w)
        rows.append(sum(cs[k]["pt"][0] * fcols[k][2] - cs[k]["pt"][1] * fcols[k][0] for k in range(nc)))
        rhs.append(-_tau(cg, np.array([0.0, -w])))
        rows.append(sum(cs[k]["y"] * fcols[k][2] - cs[k]["pt"][1] * fcols[k][1] for k in range(nc)))
        rhs.append(w * cg_y)
        if yaw:
            rows.append(sum(cs[k]["pt"][0] * fcols[k][1] - cs[k]["y"] * fcols[k][0] for k in range(nc)))
            rhs.append(0.0)
        else:
            del rows[1], rhs[1]                      # Fy 도 빼고 S = 0
        # 보기·로커 (피벗 축 Y 둘레, XZ 힘만)
        beta = q[1]
        ex = np.array([math.cos(beta), math.sin(beta)])
        for j, (side, _) in enumerate(SIDES):
            gs = g[side]
            row = np.zeros(nv)
            for k, c in enumerate(cs):
                if c["side"] == side and c["wheel"] in ("mid", "rear"):
                    r = c["pt"] - gs["B"]
                    row += r[0] * fcols[k][2] - r[1] * fcols[k][0]
            row[i_stop + j] = 1.0
            rows.append(row); rhs.append(0.0)
            row = np.zeros(nv)
            for k, c in enumerate(cs):
                if c["side"] != side:
                    continue
                r = c["pt"] - gs["P"] if c["wheel"] == "front" else gs["B"] - gs["P"]   # 보기는 B 에서 힘만
                row += r[0] * fcols[k][2] - r[1] * fcols[k][0]
            row[i_fd] = _tau(gs["U"] - gs["P"], ex)
            row[i_stop + j] = -1.0
            row[i_stop + 2 + j] = 1.0
            rows.append(row); rhs.append(0.0)
        if alloc:                                     # 휠 구동력 = w × κ (κ = 마지막 변수)
            for side, _ in SIDES:
                for w_ in WHEELS:
                    row = np.zeros(nv)
                    for k, c in enumerate(cs):
                        if c["side"] == side and c["wheel"] == w_:
                            row[ib + k] = 1.0
                    row[nv - 1] = -alloc[f"{side}_{w_}"]
                    rows.append(row); rhs.append(0.0)
        a_eq, b_eq = np.array(rows), np.array(rhs)
        # 멈춤 모멘트 부호: 멈춤에 닿았을 때만, 되돌리는 방향
        tol = math.radians(0.05)
        bounds = [(0, None)] * nc + [(None, None)] * nc + [(None, None) if yaw else (0.0, 0.0)] * nc + [(None, None)]
        for side, _ in SIDES:
            psi = g[side]["psi"]
            bounds.append((None, 0.0) if psi >= math.radians(p.bogie_stop_up_deg) - tol else
                          (0.0, None) if psi <= -math.radians(p.bogie_stop_down_deg) + tol else (0.0, 0.0))
        for side, _ in SIDES:
            th = g[side]["theta"]
            rs = math.radians(p.rocker_stop_deg)
            bounds.append((None, 0.0) if th >= rs - tol else (0.0, None) if th <= -rs + tol else (0.0, 0.0))
        if alloc:
            bounds.append((None, None))

        # 마찰 원 |(T, S)| ≤ μN 을 안에 접하는 정다각형으로 (면 FRICTION_FACES 개, 16 이면 원보다 최대 2 % 보수적)
        nf = FRICTION_FACES
        dirs = [(math.cos(math.pi / nf * (2 * m + 1)), math.sin(math.pi / nf * (2 * m + 1))) for m in range(nf)]
        kf = math.cos(math.pi / nf)

        def friction_rows(mu: float, n_extra: int) -> np.ndarray:
            a = np.zeros((nf * nc, nv + n_extra))
            for k in range(nc):
                for m, (ct, cs_) in enumerate(dirs):
                    a[nf * k + m, ib + k], a[nf * k + m, isd + k], a[nf * k + m, ia + k] = ct, cs_, -mu * kf
            return a

        def lp(mu: float, objective: bool = False):
            if not objective:
                return linprog(np.zeros(nv), A_ub=friction_rows(mu, 0), b_ub=np.zeros(nf * nc), A_eq=a_eq, b_eq=b_eq,
                               bounds=bounds, method="highs")
            # 같은 μ 안에서 마찰 이용 합 Σ |(T, S)| (팔각형 노름) 최소
            a_ub = friction_rows(mu, nc)
            extra = np.zeros((nf * nc, nv + nc))
            for k in range(nc):
                for m, (ct, cs_) in enumerate(dirs):
                    extra[nf * k + m, ib + k], extra[nf * k + m, isd + k], extra[nf * k + m, nv + k] = ct, cs_, -kf
            return linprog(np.concatenate([np.zeros(nv), np.ones(nc)]), A_ub=np.vstack([a_ub, extra]),
                           b_ub=np.zeros(2 * nf * nc), A_eq=np.hstack([a_eq, np.zeros((len(a_eq), nc))]), b_eq=b_eq,
                           bounds=bounds + [(0, None)] * nc, method="highs")

        if lp(mu_max).status != 0:
            return {"mu_req": math.inf, "contacts": cs, "x": None, "feasible": False}
        lo, hi = 0.0, mu_max
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if lp(mid).status == 0:
                hi = mid
            else:
                lo = mid
        sol = lp(hi * (1 + 1e-6) + 1e-9, objective=True)
        x = sol.x[:nv]
        return {"mu_req": hi, "contacts": cs, "x": x, "N": x[:nc], "T": x[nc:2 * nc], "S": x[2 * nc:3 * nc],
                "F_d": x[i_fd], "stops": x[i_stop:i_stop + 4], "feasible": True}


# ---------------------------------------------------------------------------
# 시나리오
# ---------------------------------------------------------------------------
@dataclass
class Sample:
    x: float
    q: np.ndarray
    mu_req: float
    loads: Dict[str, float]          # "left_front" → N 합 (휠별)
    demand: Dict[str, float]         # 휠별 |T| / (μ N), μ = 0.6
    torque: Dict[str, float]         # 휠별 |T| r (N·m)
    lifted: List[str]
    angles: Dict[str, float]         # deg
    event: str = ""


def _summarize(rv: Rover, x_p: float, q: np.ndarray, st: Dict[str, object], event: str = "") -> Sample:
    loads = {f"{s}_{w}": 0.0 for s, _ in SIDES for w in WHEELS}
    trac = dict.fromkeys(loads, 0.0)
    lat = dict.fromkeys(loads, 0.0)
    if st["feasible"]:
        for c, n, t, s in zip(st["contacts"], st["N"], st["T"], st["S"]):
            k = f"{c['side']}_{c['wheel']}"
            loads[k] += float(n)
            trac[k] += abs(float(t))
            lat[k] = math.hypot(lat[k], float(s))
    # 마찰 이용 = √(T² + S²) / (0.6 N): 1 이하면 가용 마찰 안
    demand = {k: (math.hypot(trac[k], lat[k]) / (MU * loads[k]) if loads[k] > 1e-6 else 0.0) for k in loads}
    torque = {k: trac[k] * rv.r / 1000.0 for k in loads}
    present = {f"{c['side']}_{c['wheel']}" for c in st["contacts"]}
    lifted = [k for k in loads if k not in present]
    th_l = float(q[3])
    angles = {"pitch": math.degrees(q[1]), "roll": math.degrees(q[2]), "rocker_L": math.degrees(th_l),
              "rocker_R": math.degrees(rv.theta_right(th_l)), "bogie_L": math.degrees(q[4]),
              "bogie_R": math.degrees(q[5]), "diff_bar": math.degrees(rv.bar_angle(th_l))}
    return Sample(x_p, q, float(st["mu_req"]), loads, demand, torque, lifted, angles, event)


def _wheel_x(rv: Rover, x_p: float, q: np.ndarray, side: str, key: str) -> float:
    return float(rv.geometry(x_p, q)[side][key][0])


def run(rv: Rover, terrain: Dict[str, Terrain], xs: Sequence[float], direction: float = 1.0,
        crr: float = CRR, climb_events: bool = True, yaw: bool = True) -> List[Sample]:
    """xs 를 따라 자세·정역학. climb_events: 상승 턱 모서리마다 휠 첫 진입 순간을 추가로 본다."""
    out: List[Sample] = []
    q = None
    poses = []
    for x in xs:
        q = rv.pose(x, terrain, q)
        poses.append((x, q.copy()))
        out.append(_summarize(rv, x, q, rv.statics(x, q, terrain, crr=crr, direction=direction, yaw=yaw)))
    if climb_events:
        out += _climb_events(rv, terrain, poses, crr, direction, yaw)
        out.sort(key=lambda s: s.x)
    return out


def _climb_events(rv: Rover, terrain: Dict[str, Terrain], poses, crr: float, direction: float,
                  yaw: bool = True) -> List[Sample]:
    """상승 턱 (수직 면 위 모서리) 마다: 휠 중심이 바닥 곡선과 모서리 원호가 만나는 X 에 올 때, 모서리 접촉만으로 정역학."""
    r = rv.r
    keys = dict(zip(WHEELS, "FMR"))

    def edges(side: str) -> List[float]:
        """상승 턱마다 바닥 위 휠 중심이 모서리 원호에 닿는 X (x_t)."""
        xt = []
        ter = terrain[side]
        for (ax, az), (bx, bz) in zip(ter[:-1], ter[1:]):
            if abs(bx - ax) < 1e-9 and 0 < bz - az < r:
                xt.append(bx - math.sqrt(r * r - (r - (bz - az)) ** 2))
        return xt

    x_ts = {side: edges(side) for side, _ in SIDES}
    out, seen = [], set()
    for side, _ in SIDES:
        for x_t in x_ts[side]:
            for w, key in keys.items():
                wx = [(_wheel_x(rv, x, q, side, key), x, q) for x, q in poses]
                for (w0, x0, q0), (w1, x1, q1) in zip(wx[:-1], wx[1:]):
                    if not (w0 <= x_t < w1):
                        continue
                    # 그 휠은 모서리 원호를 무시한 자세 (아직 바닥 위) 로 이분법 → 휠 중심이 정확히 x_t 에 오는 순간.
                    # 실제 지형으로 풀면 SLSQP 가 이미 몇 mm 들린 자세를 돌려줄 수 있어 첫 순간을 놓친다.
                    lo, hi, qq = x0, x1, q0
                    for _ in range(40):
                        mid = 0.5 * (lo + hi)
                        try:
                            qm = rv.pose(mid, terrain, qq, climb=(side, w))
                        except RuntimeError:
                            hi = mid
                            continue
                        if _wheel_x(rv, mid, qm, side, key) < x_t:
                            lo, qq = mid, qm
                        else:
                            hi = mid
                    qe = rv.pose(lo, terrain, qq, climb=(side, w))
                    # 같은 순간 모서리에 닿는 다른 휠 (양쪽 동시 진입) 도 모서리 접촉만
                    g = rv.geometry(lo, qe)
                    cl = tuple((s2, w2) for s2, _ in SIDES for w2, k2 in keys.items()
                               if any(abs(g[s2][k2][0] - xt2) < 1.0 for xt2 in x_ts[s2]))
                    cl = cl if (side, w) in cl else cl + ((side, w),)
                    tag = (frozenset(cl), round(lo))
                    if tag in seen:
                        break
                    seen.add(tag)
                    if len(cl) > 1:
                        qe = rv.pose(lo, terrain, qe, climb=cl)
                    st = rv.statics(lo, qe, terrain, crr=crr, direction=direction, climb=cl, yaw=yaw)
                    name = "+".join(f"{s2}_{w2}" for s2, w2 in cl)
                    out.append(_summarize(rv, lo, qe, st, event=f"climb {name}"))
                    break
    return out


def worst(samples: Sequence[Sample]) -> Sample:
    return max(samples, key=lambda s: s.mu_req)


def default_rover(pkg: str = "134.5", **kw) -> Rover:
    """S7 판정 차량: 질량 묶음 pkg, 운반 자세 T3 (뒤로 접기), 구동체 CG X = BODY_CG_X."""
    return Rover.package(*PACKAGES[pkg], **kw)


def step_side(rv: Rover) -> str:
    """한쪽 턱을 둘 쪽: CG Y 가 기운 쪽 (+Y 좌)."""
    return "right" if rv.cg[1] < 0 else "left"


def step_one_worst(rv: Rover, dx: float = 20.0, both: bool = False) -> Sample:
    """100 mm 턱 (한쪽은 CG 쪽, both 는 양쪽) 진입부터 뒷바퀴까지 최악 필요 μ."""
    side = step_side(rv)
    other = "left" if side == "right" else "right"
    ter = {side: step(0.0, 100.0), other: step(0.0, 100.0) if both else flat()}
    return worst(run(rv, ter, np.arange(-700.0, 1300.0 + 1e-9, dx)))


def fixed_allocations(rv: Rover) -> Dict[str, Dict[str, float]]:
    """고정 비율 구동 배분 (비교용): 같은 토크, 평지 휠 하중 비례 (drive-unit-design.md 가정)."""
    flat_l = rv.p.wheel_loads(rv.mass, rv.cg[0], rv.cg[1])
    return {"equal": {f"{s}_{w}": 1.0 for s, _ in SIDES for w in WHEELS},
            "flat_load": {f"{s}_{w}": flat_l[s][w] for s, _ in SIDES for w in WHEELS}}


def _s7_job(args) -> Tuple[str, Dict[str, object]]:
    key, pkg, kw, both = args
    if kw.get("legacy"):                       # 이전 모델: 팔·툴 CG 를 J1 축 (X 300, Z 958) 에 둠
        b, a, t = PACKAGES[pkg]
        p = Rover.transport().p
        m = b + a + t
        rv = Rover(p, m, ((a + t) * p.arm_mount_x / m, 0.0, (b * p.body_cg_z + (a + t) * p.arm_cg_z) / m))
    else:
        rv = default_rover(pkg, **kw)
    w = step_one_worst(rv, both=both)
    return key, {"mass": rv.mass, "cg": rv.cg, "both": both, "mu_req": w.mu_req, "event": w.event or f"x={w.x:.0f}"}


S7_CASES = {   # 키: (묶음, Rover.package 인자, 양쪽)
    "T3_body0": ({}, ), "T3_body-30": ({"body_cg_x": -30.0}, ), "T1_body0": ({"arm_pose": ARM_POSE_T1}, ),
    "legacy_J1axis": ({"legacy": True}, ),
}


def s7_table(processes: int = 8) -> Dict[str, Dict[str, object]]:
    """S7 판정표: 질량 묶음 134.5·140 × 운반 자세·구동체 CG × 한쪽/양쪽 (병렬)."""
    from multiprocessing import Pool

    jobs = []
    for pkg in PACKAGES:
        for name, (kw,) in S7_CASES.items():
            for both in (False, True):
                if both and name not in ("T3_body0", "T3_body-30", "legacy_J1axis"):
                    continue
                jobs.append((f"{pkg}/{name}/{'both' if both else 'one'}", pkg, kw, both))
    with Pool(min(processes, len(jobs))) as pool:
        return dict(pool.map(_s7_job, jobs))


def scenarios(rv: Optional[Rover] = None, dx: float = 10.0) -> Dict[str, Dict[str, object]]:
    """C8 시나리오: 15° 오르막·내리막 진입, 100 mm 턱 한쪽 (S7 기준), 양쪽 (참고), 평지 검증.
    기본 차량: 권장 묶음 134.5 kg, 운반 자세 T3. 한쪽 턱은 CG Y 가 기운 쪽 (조금 더 나쁨) 에 둔다."""
    rv = rv or default_rover()
    side = step_side(rv)
    other = "left" if side == "right" else "right"
    out = {}
    xs_ramp = np.arange(-800.0, 2200.0 + 1e-9, dx)
    out["flat"] = {"terrain": {"left": flat(), "right": flat()}, "xs": [0.0], "crr": 0.0, "dir": 1.0}
    out["slope15_up"] = {"terrain": {"left": ramp(0.0, 15.0), "right": ramp(0.0, 15.0)}, "xs": xs_ramp,
                         "crr": CRR, "dir": 1.0}
    out["slope15_down"] = {"terrain": {"left": ramp(0.0, -15.0), "right": ramp(0.0, -15.0)}, "xs": xs_ramp,
                           "crr": CRR, "dir": 1.0}
    xs_step = np.arange(-700.0, 1300.0 + 1e-9, dx)
    out["step100_one"] = {"terrain": {side: step(0.0, 100.0), other: flat()}, "xs": xs_step, "crr": CRR,
                          "dir": 1.0}
    out["step100_both"] = {"terrain": {"left": step(0.0, 100.0), "right": step(0.0, 100.0)}, "xs": xs_step,
                           "crr": CRR, "dir": 1.0}
    res = {}
    for name, sc in out.items():
        samples = run(rv, sc["terrain"], sc["xs"], sc["dir"], sc["crr"])
        res[name] = {"samples": samples, "worst": worst(samples), **sc}
    return res


def max_slope_deg(rv: Optional[Rover] = None, mu: float = MU) -> float:
    """균일 경사 위 (전 휠 경사면) 필요 μ = mu 가 되는 경사각."""
    rv = rv or Rover.transport()

    def need(deg):
        ter = {"left": ramp(-5000.0, deg, 50000.0), "right": ramp(-5000.0, deg, 50000.0)}
        q = rv.pose(0.0, ter)
        return rv.statics(0.0, q, ter)["mu_req"]

    lo, hi = 0.0, 45.0
    for _ in range(25):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if need(mid) <= mu else (lo, mid)
    return lo


def max_step_mm(rv: Optional[Rover] = None, both: bool = False, mu: float = MU, crr: float = 0.0,
                dx: float = 40.0, yaw: bool = True) -> float:
    """넘을 수 있는 턱 높이 (모든 휠이 넘는 동안 필요 μ ≤ mu). crr 0 = traction_check.step_climb 와 같은 가정.
    최악은 첫 진입 순간이라 진입 사건은 정확히 찾고, 나머지 구간은 dx 간격."""
    rv = rv or Rover.transport()
    xs = np.arange(-700.0, 1300.0 + 1e-9, dx)

    def ok(h):
        ter = {"left": step(0.0, h), "right": step(0.0, h) if both else flat()}
        return worst(run(rv, ter, xs, crr=crr, yaw=yaw)).mu_req <= mu

    lo, hi = 40.0, 124.0
    for _ in range(7):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return lo


def hand_comparison(rv: Optional[Rover] = None) -> Dict[str, float]:
    """손계산 대조 값."""
    rv = rv or Rover.transport()
    p = rv.p
    cg_x = rv.cg[0]
    return {"climb_deg": tc.climb_angle_deg(p), "step_one_mm": tc.step_climb_mm(p),
            "step_both_mm": tc.step_climb_mm(p, both_front=True),
            "slope_mu_6wd": math.tan(math.radians(15.0)) + CRR,
            "wheel_loads_flat": p.wheel_loads(rv.mass, cg_x, rv.cg[1]),
            "shares_15": tc.wheel_shares(p, cg_x, 15.0, rv.cg[2])}


# ---------------------------------------------------------------------------
# 그림·보고
# ---------------------------------------------------------------------------
def plot(name: str, data: Dict[str, object], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from orchard_rover.fea_cases import _setup_font

    _setup_font()
    s = [x for x in data["samples"] if not x.event]
    ev = [x for x in data["samples"] if x.event]
    xs = np.array([x.x for x in s])
    fig, axs = plt.subplots(3, 1, figsize=(8, 9), dpi=110, sharex=True)
    for k in s[0].loads:
        axs[0].plot(xs, [x.loads[k] for x in s], label=k.replace("_", " "))
    axs[0].set_ylabel("수직 하중 N")
    axs[0].legend(fontsize=7, ncol=3)
    axs[1].plot(xs, [x.mu_req for x in s], "k-", lw=2, label="필요 μ (전체 최소-최대)")
    for e in ev:
        axs[1].plot(e.x, e.mu_req, "rv", ms=7)
        axs[1].annotate(e.event.replace("climb ", ""), (e.x, e.mu_req), fontsize=7, xytext=(2, 4),
                        textcoords="offset points")
    axs[1].axhline(MU, color="r", lw=1, label="가용 μ 0.6")
    axs[1].set_ylabel("마찰 이용 μ")
    axs[1].set_ylim(0, max(1.0, min(2.0, max(x.mu_req for x in data["samples"]) * 1.1)))
    axs[1].legend(fontsize=7)
    for k in ("pitch", "rocker_L", "rocker_R", "bogie_L", "bogie_R", "diff_bar"):
        axs[2].plot(xs, [x.angles[k] for x in s], label=k)
    axs[2].set_ylabel("각도 deg")
    axs[2].set_xlabel("로커 피벗 X (mm)")
    axs[2].legend(fontsize=7, ncol=3)
    fig.suptitle(f"C8 {name}: 최악 필요 μ {data['worst'].mu_req:.3f} ({data['worst'].event or 'x=%.0f' % data['worst'].x})",
                 fontsize=10)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)


def main() -> None:
    import json

    rv = default_rover()
    s7 = s7_table()
    res = scenarios(rv)
    hand = hand_comparison(rv)
    lim = {"max_slope_deg": max_slope_deg(rv),
           "max_step_one_mm": max_step_mm(rv, crr=CRR),
           "max_step_one_mm_crr0": max_step_mm(rv, crr=0.0),
           "max_step_one_mm_hand_like": max_step_mm(rv, crr=0.0, yaw=False),
           "max_step_both_mm": max_step_mm(rv, both=True, crr=CRR)}
    # 턱 100 mm 한쪽 첫 진입 순간의 가정별 필요 μ (요 평형, 구름 저항) 와 구동 배분별 필요 μ
    sc = res["step100_one"]
    ter = sc["terrain"]
    side = step_side(rv)
    ev = [s for s in sc["samples"] if s.event == f"climb {side}_front"][0]
    lim["step100_event_mu"] = {f"crr{c:g}_yaw{int(y)}": rv.statics(ev.x, ev.q, ter, crr=c, climb=(side, "front"),
                                                                  yaw=y)["mu_req"]
                               for c in (CRR, 0.0) for y in (True, False)}
    st = rv.statics(ev.x, ev.q, ter, climb=(side, "front"))
    opt = {f"{s}_{w}": 0.0 for s, _ in SIDES for w in WHEELS}
    for c, t in zip(st["contacts"], st["T"]):
        opt[f"{c['side']}_{c['wheel']}"] += float(t) * rv.r / 1000.0
    lim["step100_event_alloc"] = {"optimal": st["mu_req"], "optimal_torque_nm": opt,
                                  **{k: rv.statics(ev.x, ev.q, ter, climb=(side, "front"), alloc=a)["mu_req"]
                                     for k, a in fixed_allocations(rv).items()}}
    OUT.mkdir(parents=True, exist_ok=True)
    summary = {"mass": rv.mass, "cg": rv.cg, "arm_pose": ARM_POSE_T3, "body_cg_x": BODY_CG_X, "s7": s7, "limits": lim,
               "hand": {k: v for k, v in hand.items() if isinstance(v, float)}, "scenarios": {}}
    for name, d in res.items():
        if name != "flat":
            plot(name, d, OUT / f"{name}.png")
        w = d["worst"]
        smp = d["samples"]
        summary["scenarios"][name] = {
            "mu_req": w.mu_req, "at_x": w.x, "event": w.event, "pass": w.mu_req <= MU,
            "max_torque_nm": max(max(s.torque.values()) for s in smp),
            "max_load_n": max(max(s.loads.values()) for s in smp),
            "max_angles": {k: max(abs(s.angles[k]) for s in smp) for k in smp[0].angles},
            "lifted": sorted({k for s in smp for k in s.lifted}),
            "diff_err_deg": max(abs(s.angles["rocker_L"] + s.angles["rocker_R"]) for s in smp),
            "worst_demand": w.demand, "worst_loads": w.loads}
    (OUT / "drive_sim_results.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1, default=float),
                                                encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1, default=float))


if __name__ == "__main__":
    main()
