"""팔 경로 계획 시험 (WBS G5) — 대표 작업 궤적을 관절 공간에서 계획하고 금지 구역 진입이 없는지 본다.

ROS·MoveIt 없이 pytest 로 도는 순수 Python 계획기다. 실제 운용 계획기(MoveIt 2, G5)가 지켜야 할
제약을 같은 함수로 정의해 두고, 그 제약 아래에서 대표 궤적이 모두 계획되는지를 확인한다.

제약 (자세 q 가 허용이려면 모두 만족):
  1. 관절 한계 motion_check.LIMITS
  2. 금지 구역 motion_check.keep_out(q) == [] (KF 앞·옆, KR 뒤. CAD 간섭 검토에서 정한 구역, 잠정)
  3. 계획 여유: J1·J2·J3·J5 를 MARGIN_DEG 만큼 흔든 자세도 금지 구역 밖 (경계에 붙은 경로 방지)
  4. 지면: 팔꿈치·J5 축·플랜지·툴 중간·툴 끝이 지면 위 GROUND_CLEAR_MM 이상
  5. 차체 위: 같은 점이 차체 외곽 상자(CAD 바운딩 박스 + BODY_CLEAR_MM) 안에 들어가지 않음.
     금지 구역은 툴 없이 CAD 로 정했으므로 툴(플랜지 + 150) 은 이 상자로 따로 막는다.

순기구학은 tip_speed.point_positions (urdf_export 와 같은 축·부호, 시험이 URDF 와 대조) 를 쓴다.
대표 궤적: 운반 자세 T3 → 수관 목표 앞 100 mm (관절 공간) → 목표까지 직선 접근 (툴 끝 직선, 5 mm 간격 IK)
→ 후퇴 → 운반 자세 복귀, 목표 간 이동, 운반 자세 사이 접기·펴기.
계획: 직선 보간이 되면 그대로, 막히면 RRT-Connect (씨앗 고정) + 지름길 다듬기. 최종 경로는 0.25° 간격으로
다시 검사해 금지 자세 진입 수를 센다 (0 이어야 함). 시간은 관절 최고 속도와 S4 끝 속도 0.5 m/s 로 정한다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from orchard_rover.arm_check import JOINT_DRIVES
from orchard_rover.arm_workspace import J2_ORIGIN, L_FORE, L_UPPER, L_WRIST, TOOL_LEN
from orchard_rover.motion_check import KR_DROP, LIMITS, keep_out, wrist_drop
from orchard_rover.tip_speed import JOINTS, TIP_SPEED_LIMIT_M_S, peak_speed, point_positions

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "sim" / "results"

MARGIN_DEG = 2.0            # 계획 여유 (잠정). 실제 추종 오차 (J6 측정) 로 다시 정한다
GROUND_CLEAR_MM = 30.0      # arm_workspace.GROUND_CLEAR 와 같음
BODY_CLEAR_MM = 50.0        # 차체 외곽 상자 여유 (잠정)
# 차체 외곽 (구동체 좌표 mm): rocker_bogie_cad 전체 바운딩 박스 (시험이 CAD 와 대조). J1 터릿 기둥은
# 팔꿈치·손목이 내려갈 수 없는 자리라 넣지 않았다 (KF·KR 이 담당)
BODY_BOX = ((-575.0, 575.0), (-591.0, 591.0), (0.0, 819.5))
STEP_DEG = 1.0              # 계획 중 선분 검사 간격
VERIFY_STEP_DEG = 0.25      # 최종 검사 간격
APPROACH_MM = 100.0         # 목표 앞 접근 거리
CART_STEP_MM = 5.0
TRANSPORT = {"J1": 180.0, "J2": 60.0, "J3": -120.0, "J4": 0.0, "J5": 60.0, "J6": 0.0}   # T3 (SRDF transport)
VMAX = np.array([JOINT_DRIVES[j].speed_deg_s for j in JOINTS])
LO = np.array([LIMITS[j][0] for j in JOINTS])
HI = np.array([LIMITS[j][1] for j in JOINTS])


def as_vec(q: Dict[str, float]) -> np.ndarray:
    return np.array([float(q.get(j, 0.0)) for j in JOINTS])


def as_dict(v: Sequence[float]) -> Dict[str, float]:
    return {j: float(x) for j, x in zip(JOINTS, v)}


# ---------------------------------------------------------------------------
# 순기구학·역기구학
# ---------------------------------------------------------------------------
def fk_points(q: Sequence[float], tool_mm: float = TOOL_LEN) -> Dict[str, np.ndarray]:
    """감시점 위치 (구동체 좌표 mm): elbow, wrist(J5 축), flange, tool_mid, tip."""
    pts = point_positions(list(q), tool_mm)
    org = np.array(J2_ORIGIN)
    out = {k: v * 1000.0 + org for k, v in pts.items()}
    out["tool_mid"] = 0.5 * (out["flange"] + out["tip"])
    return out


def ik(target_mm: Sequence[float], pitch_deg: float, elbow_up: bool = True,
       tool_mm: float = TOOL_LEN, j1_hint: Optional[float] = None) -> Optional[np.ndarray]:
    """툴 끝 위치 (구동체 mm) + 툴 피치 (수평 0, 위 +) → 관절각 (deg). J4 = J6 = 0. 한계 밖이면 None.

    J1 축은 (300, 0) 의 수직선이고 팔은 그 축을 지나는 수직 평면에 있다 (URDF 의 y 편심 0).
    j1_hint 를 주면 ±180° 경계에서 J1 을 그 값에 가까운 쪽 (j1 ± 360) 으로 고른다.
    """
    x, y, z = target_mm
    dx, dy, dz = x - J2_ORIGIN[0], y - J2_ORIGIN[1], z - J2_ORIGIN[2]
    j1 = math.degrees(math.atan2(dy, dx))
    if j1_hint is not None:
        cands = [a for a in (j1, j1 + 360.0, j1 - 360.0) if LO[0] - 1e-9 <= a <= HI[0] + 1e-9]
        j1 = min(cands, key=lambda a: abs(a - j1_hint))
    r = math.hypot(dx, dy)
    phi = math.radians(pitch_deg)
    reach = L_WRIST + tool_mm
    r5, z5 = r - reach * math.cos(phi), dz - reach * math.sin(phi)
    d = (r5 * r5 + z5 * z5 - L_UPPER ** 2 - L_FORE ** 2) / (2 * L_UPPER * L_FORE)
    if abs(d) > 1.0:
        return None
    j3 = -math.acos(d) if elbow_up else math.acos(d)
    j2 = math.atan2(z5, r5) - math.atan2(L_FORE * math.sin(j3), L_UPPER + L_FORE * math.cos(j3))
    j5 = phi - j2 - j3
    q = np.array([j1, math.degrees(j2), math.degrees(j3), 0.0, math.degrees(j5), 0.0])
    q[4] = (q[4] + 180.0) % 360.0 - 180.0
    if np.any(q < LO - 1e-9) or np.any(q > HI + 1e-9):
        return None
    return q


# ---------------------------------------------------------------------------
# 유효성
# ---------------------------------------------------------------------------
def _in_body(p: np.ndarray, clear: float = BODY_CLEAR_MM) -> bool:
    (x0, x1), (y0, y1), (_, z1) = BODY_BOX
    return x0 - clear <= p[0] <= x1 + clear and y0 - clear <= p[1] <= y1 + clear and p[2] <= z1 + clear


def violations(q: Sequence[float], margin: float = MARGIN_DEG) -> List[str]:
    """자세 q 가 어기는 제약 이름 (빈 목록 = 허용). margin 0 이면 계획 여유를 보지 않는다."""
    v = np.asarray(q, float)
    out: List[str] = []
    if np.any(v < LO - 1e-9) or np.any(v > HI + 1e-9):
        out.append("limit")
    ko = keep_out(as_dict(v))
    out += ko
    if margin > 0 and not ko:
        for i, d in ((0, margin), (0, -margin), (1, -margin), (2, -margin), (4, margin), (4, -margin)):
            w = v.copy()
            w[i] += d
            if keep_out(as_dict(w)):
                out.append("margin")
                break
    for name, p in fk_points(v).items():
        if p[2] < GROUND_CLEAR_MM:
            out.append(f"ground:{name}")
        if _in_body(p):
            out.append(f"body:{name}")
    return out


def valid(q: Sequence[float], margin: float = MARGIN_DEG) -> bool:
    return not violations(q, margin)


def edge_ok(a: np.ndarray, b: np.ndarray, step: float = STEP_DEG, margin: float = MARGIN_DEG) -> bool:
    n = max(1, int(math.ceil(np.max(np.abs(b - a)) / step)))
    return all(valid(a + (b - a) * k / n, margin) for k in range(1, n + 1))


def densify(path: Sequence[np.ndarray], step: float = VERIFY_STEP_DEG) -> List[np.ndarray]:
    out = [np.asarray(path[0], float)]
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(math.ceil(np.max(np.abs(b - a)) / step)))
        out += [a + (b - a) * k / n for k in range(1, n + 1)]
    return out


# ---------------------------------------------------------------------------
# 계획기
# ---------------------------------------------------------------------------
def _nearest(nodes: List[np.ndarray], q: np.ndarray) -> int:
    return int(np.argmin([np.max(np.abs(n - q)) for n in nodes]))


def _extend(tree: List[np.ndarray], parent: List[int], q: np.ndarray, step: float) -> Tuple[str, int]:
    i = _nearest(tree, q)
    d = q - tree[i]
    dist = np.max(np.abs(d))
    new = q if dist <= step else tree[i] + d * (step / dist)
    if not edge_ok(tree[i], new):
        return "trapped", i
    tree.append(new)
    parent.append(i)
    return ("reached" if dist <= step else "advanced"), len(tree) - 1


def _trace(tree: List[np.ndarray], parent: List[int], i: int) -> List[np.ndarray]:
    out = []
    while i >= 0:
        out.append(tree[i])
        i = parent[i]
    return out[::-1]


def rrt_connect(start: np.ndarray, goal: np.ndarray, seed: int = 0, step: float = 10.0,
                max_iter: int = 4000) -> Optional[List[np.ndarray]]:
    """RRT-Connect (Kuffner & LaValle 2000). 거리는 관절 최대 차 (deg)."""
    rng = np.random.default_rng(seed)
    ta, pa = [start.copy()], [-1]
    tb, pb = [goal.copy()], [-1]
    a_is_start = True
    for _ in range(max_iter):
        sample = rng.uniform(LO, HI)
        status, ia = _extend(ta, pa, sample, step)
        if status != "trapped":
            target = ta[ia]
            while True:
                status_b, ib = _extend(tb, pb, target, step)
                if status_b != "advanced":
                    break
            if status_b == "reached":
                path = _trace(ta, pa, ia) + _trace(tb, pb, ib)[::-1][1:]
                return path if a_is_start else path[::-1]
        ta, pa, tb, pb = tb, pb, ta, pa
        a_is_start = not a_is_start
    return None


def shortcut(path: List[np.ndarray], seed: int = 0, iters: int = 150) -> List[np.ndarray]:
    rng = np.random.default_rng(seed + 1)
    path = list(path)
    for _ in range(iters):
        if len(path) < 3:
            break
        i, j = sorted(rng.choice(len(path), 2, replace=False))
        if j - i < 2:
            continue
        if edge_ok(path[i], path[j]):
            path = path[:i + 1] + path[j:]
    return path


@dataclass
class Segment:
    name: str
    kind: str                       # joint | cartesian
    path: List[np.ndarray]          # 관절 경유점 (deg)
    method: str                     # direct | rrt | ik-line | fail
    ok: bool
    durations: List[float] = field(default_factory=list)

    @property
    def time_s(self) -> float:
        return sum(self.durations)


def plan_joint(name: str, start: np.ndarray, goal: np.ndarray, seed: int = 0) -> Segment:
    if not (valid(start) and valid(goal)):
        return Segment(name, "joint", [start, goal], "fail", False)
    if edge_ok(start, goal):
        return Segment(name, "joint", [start, goal], "direct", True)
    path = rrt_connect(start, goal, seed)
    if path is None:
        return Segment(name, "joint", [start, goal], "fail", False)
    return Segment(name, "joint", shortcut(path, seed), "rrt", True)


def plan_line(name: str, a_mm: Sequence[float], b_mm: Sequence[float], pitch_deg: float,
              elbow_up: bool = True, max_jump_deg: float = 5.0, j1_hint: Optional[float] = None) -> Segment:
    """툴 끝 직선 (Cartesian). 5 mm 간격 IK, 이웃 해의 관절 변화가 max_jump_deg 이하여야 연속으로 본다."""
    a, b = np.asarray(a_mm, float), np.asarray(b_mm, float)
    n = max(1, int(math.ceil(np.linalg.norm(b - a) / CART_STEP_MM)))
    qs: List[np.ndarray] = []
    for k in range(n + 1):
        q = ik(a + (b - a) * k / n, pitch_deg, elbow_up, j1_hint=qs[-1][0] if qs else j1_hint)
        if q is None or not valid(q) or (qs and np.max(np.abs(q - qs[-1])) > max_jump_deg) \
                or (qs and not edge_ok(qs[-1], q)):
            return Segment(name, "cartesian", qs or [np.zeros(6)], "fail", False)
        qs.append(q)
    return Segment(name, "cartesian", qs, "ik-line", True)


# ---------------------------------------------------------------------------
# 시간 (관절 최고 속도 + S4)
# ---------------------------------------------------------------------------
def time_segment(seg: Segment, samples: int = 12) -> None:
    """경유점 사이를 등속으로 본 구간 시간. 관절 최고 속도와 감시점 최고 속도 S4 를 모두 지킨다."""
    seg.durations = []
    for a, b in zip(seg.path[:-1], seg.path[1:]):
        d = b - a
        t_joint = float(np.max(np.abs(d) / VMAX))
        t_tip = max(peak_speed(list(a + d * s), list(d)) for s in np.linspace(0.0, 1.0, samples)) / TIP_SPEED_LIMIT_M_S
        seg.durations.append(max(t_joint, t_tip / (1.0 - 1e-3), 1e-3))


# ---------------------------------------------------------------------------
# 대표 작업 (수관 목표)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Target:
    name: str
    xyz_mm: Tuple[float, float, float]   # 툴 끝 (구동체 좌표)
    pitch_deg: float                     # 툴 방향: 수평 0, 위 +
    elbow_up: bool = True                # 팔꿈치 위 (J3 < 0). 2 m 높이 등 J2 90° 한계에 걸리면 아래 (J3 > 0)

    def q(self, point_mm: Optional[Sequence[float]] = None, j1_hint: Optional[float] = None) -> Optional[np.ndarray]:
        return ik(self.xyz_mm if point_mm is None else point_mm, self.pitch_deg, self.elbow_up, j1_hint=j1_hint)

    def approach_mm(self) -> np.ndarray:
        """목표에서 툴 축 반대로 APPROACH_MM 물러난 점."""
        x, y, z = self.xyz_mm
        yaw = math.atan2(y - J2_ORIGIN[1], x - J2_ORIGIN[0])
        p = math.radians(self.pitch_deg)
        u = np.array([math.cos(p) * math.cos(yaw), math.cos(p) * math.sin(yaw), math.sin(p)])
        return np.array(self.xyz_mm) - APPROACH_MM * u


# 작업 범위 0~2.0 m (robot-arm-spec.md 결정), 수관 하단~중단. 앞·옆·뒤, 툴 끝 높이 0.8~2.0 m
TARGETS: Tuple[Target, ...] = (
    Target("front_mid", (1300.0, 0.0, 1200.0), 0.0),
    Target("front_high", (1150.0, 0.0, 1700.0), 20.0),
    Target("top_2m", (800.0, 0.0, 2000.0), 45.0, elbow_up=False),
    Target("left_mid", (300.0, 900.0, 1400.0), 0.0),
    Target("right_low", (300.0, -900.0, 1000.0), 0.0),
    Target("left_front_high", (900.0, 700.0, 1600.0), 15.0),
    Target("right_front_low", (1000.0, -600.0, 800.0), -20.0),
    Target("left_high", (300.0, 700.0, 1900.0), 45.0),
    Target("rear_left", (-300.0, 700.0, 1500.0), 0.0),
    Target("rear_mid", (-500.0, 0.0, 1500.0), 0.0),
    Target("right_rear_mid", (-150.0, -800.0, 1250.0), 0.0),
    Target("front_down_cut", (1250.0, 250.0, 900.0), -30.0),
)

NAMED_POSES = {
    "T3_transport": as_vec(TRANSPORT),
    "T1_fold_fwd": as_vec({"J2": 80, "J3": -120, "J5": 60}),
    "T5_side": as_vec({"J1": 90, "J2": 80, "J3": -120, "J5": 40}),
    "home": np.zeros(6),
}


@dataclass
class Trajectory:
    name: str
    segments: List[Segment]

    @property
    def ok(self) -> bool:
        return all(s.ok for s in self.segments)

    def joint_path(self) -> List[np.ndarray]:
        out: List[np.ndarray] = []
        for s in self.segments:
            out += s.path if not out else s.path[1:]
        return out


def target_trajectory(t: Target, seed: int, start: Optional[np.ndarray] = None) -> Trajectory:
    """운반 자세 → 접근점 (관절) → 목표 (직선) → 접근점 (직선) → 운반 자세 (관절)."""
    start = NAMED_POSES["T3_transport"] if start is None else start
    pre_mm = t.approach_mm()
    q_pre = t.q(pre_mm, j1_hint=start[0])
    if q_pre is None:
        return Trajectory(f"task:{t.name}", [Segment("ik", "joint", [start], "fail", False)])
    segs = [plan_joint("unfold", start, q_pre, seed),
            plan_line("approach", pre_mm, t.xyz_mm, t.pitch_deg, t.elbow_up, j1_hint=q_pre[0]),
            plan_line("retreat", t.xyz_mm, pre_mm, t.pitch_deg, t.elbow_up, j1_hint=q_pre[0]),
            plan_joint("stow", q_pre, NAMED_POSES["T3_transport"], seed + 7)]
    return Trajectory(f"task:{t.name}", segs)


FOLD_PAIRS = (("T3_transport", "home"), ("home", "T3_transport"), ("T3_transport", "T1_fold_fwd"),
              ("T1_fold_fwd", "T3_transport"), ("T3_transport", "T5_side"), ("T5_side", "T1_fold_fwd"))


def all_trajectories() -> List[Trajectory]:
    out = [target_trajectory(t, seed=10 * i) for i, t in enumerate(TARGETS)]
    # 목표 간 이동 (수관을 따라 다음 가지로): 접근점 → 다음 접근점
    pres = [t.q(t.approach_mm(), j1_hint=0.0) for t in TARGETS]
    for i in range(len(TARGETS) - 1):
        name = f"move:{TARGETS[i].name}->{TARGETS[i + 1].name}"
        a, b = pres[i], pres[i + 1]
        if a is None or b is None:
            out.append(Trajectory(name, [Segment("ik", "joint", [np.zeros(6)], "fail", False)]))
        else:
            out.append(Trajectory(name, [plan_joint("move", a, b, seed=500 + i)]))
    # 접기·펴기 (운반 자세 사이, 홈 자세)
    for k, (a, b) in enumerate(FOLD_PAIRS):
        out.append(Trajectory(f"fold:{a}->{b}", [plan_joint("fold", NAMED_POSES[a], NAMED_POSES[b], seed=900 + k)]))
    for tr in out:
        for s in tr.segments:
            if s.ok:
                time_segment(s)
    return out


def blocked_pairs(n: int = 12, seed: int = 2026) -> List[Tuple[np.ndarray, np.ndarray]]:
    """계획기 시험용: 둘 다 허용인데 직선 보간이 막히는 임의 자세 쌍 (씨앗 고정). RRT 경로를 실제로 쓰게 한다."""
    rng = np.random.default_rng(seed)
    out: List[Tuple[np.ndarray, np.ndarray]] = []
    lo, hi = LO.copy(), HI.copy()
    lo[3], hi[3], lo[5], hi[5] = -30.0, 30.0, -30.0, 30.0       # 롤 관절은 좁게 (경로 길이만 늘림)
    while len(out) < n:
        a, b = rng.uniform(lo, hi), rng.uniform(lo, hi)
        if valid(a) and valid(b) and not edge_ok(a, b, step=2.0):
            out.append((a, b))
    return out


def stress_trajectories(n: int = 12) -> List[Trajectory]:
    out = []
    for k, (a, b) in enumerate(blocked_pairs(n)):
        seg = plan_joint("free", a, b, seed=1000 + k)
        if seg.ok:
            time_segment(seg)
        out.append(Trajectory(f"stress:{k:02d}", [seg]))
    return out


# ---------------------------------------------------------------------------
# 판정
# ---------------------------------------------------------------------------
def keep_out_clearance(q: Sequence[float]) -> Tuple[str, float]:
    """현재 적용되는 금지 구역과 그 경계까지의 여유 (KF: deg, KR: mm). 음수면 구역 안."""
    d = as_dict(q)
    if abs(d["J1"]) <= 90.0:
        return "KF", d["J2"] + d["J3"] + 90.0
    return "KR", wrist_drop(d) + KR_DROP


@dataclass
class Stats:
    trajectories: int
    planned: int
    direct_segments: int
    rrt_segments: int
    cartesian_segments: int
    dense_poses: int
    forbidden_entries: int
    constraint_entries: int
    min_kf_deg: float
    min_kr_mm: float
    peak_tip_m_s: float
    total_time_s: float
    failures: List[str]

    @property
    def success_rate(self) -> float:
        return self.planned / self.trajectories if self.trajectories else 0.0


def evaluate(trs: List[Trajectory]) -> Stats:
    dense_n = forb = cons = 0
    min_kf, min_kr, peak = math.inf, math.inf, 0.0
    segs = [s for tr in trs for s in tr.segments if s.ok]
    for tr in trs:
        if not tr.ok:
            continue
        for q in densify(tr.joint_path()):
            dense_n += 1
            if keep_out(as_dict(q)):
                forb += 1
            if violations(q, margin=0.0):
                cons += 1
            zone, c = keep_out_clearance(q)
            if zone == "KF":
                min_kf = min(min_kf, c)
            else:
                min_kr = min(min_kr, c)
    for s in segs:
        for a, b, t in zip(s.path[:-1], s.path[1:], s.durations):
            for u in np.linspace(0.0, 1.0, 6):
                peak = max(peak, peak_speed(list(a + (b - a) * u), list((b - a) / t)))
    return Stats(
        trajectories=len(trs), planned=sum(tr.ok for tr in trs),
        direct_segments=sum(s.method == "direct" for s in segs),
        rrt_segments=sum(s.method == "rrt" for s in segs),
        cartesian_segments=sum(s.method == "ik-line" for s in segs),
        dense_poses=dense_n, forbidden_entries=forb, constraint_entries=cons,
        min_kf_deg=min_kf, min_kr_mm=min_kr, peak_tip_m_s=peak,
        total_time_s=sum(s.time_s for s in segs),
        failures=[f"{tr.name}:{s.name}" for tr in trs for s in tr.segments if not s.ok])


def report(trs: Optional[List[Trajectory]] = None, stress: Optional[List[Trajectory]] = None) -> str:
    trs = trs if trs is not None else all_trajectories()
    stress = stress if stress is not None else stress_trajectories()
    st = evaluate(trs)
    ss = evaluate(stress)
    lines = ["=== 팔 대표 궤적 계획 시험 (G5, orchard_rover/plan_arm.py) ===",
             f"제약: 관절 한계, 금지 구역 KF·KR (motion_check.keep_out), 계획 여유 {MARGIN_DEG:.0f}°, "
             f"지면 {GROUND_CLEAR_MM:.0f} mm, 차체 상자 +{BODY_CLEAR_MM:.0f} mm, 끝 속도 {TIP_SPEED_LIMIT_M_S} m/s",
             f"궤적 {st.trajectories}, 계획 성공 {st.planned} ({100 * st.success_rate:.1f} %)",
             f"구간: 직선 보간 {st.direct_segments}, RRT-Connect {st.rrt_segments}, 툴 직선 {st.cartesian_segments}",
             f"검사 자세 {st.dense_poses} (0.25° 간격): 금지 구역 진입 {st.forbidden_entries}, "
             f"제약 위반 {st.constraint_entries}",
             f"최소 여유: KF {st.min_kf_deg:.1f}° (전완 앙각 −90° 경계까지), KR {st.min_kr_mm:.0f} mm",
             f"최고 감시점 속도 {st.peak_tip_m_s:.3f} m/s, 전체 계획 시간 {st.total_time_s:.1f} s", ""]
    for tr in trs:
        parts = ", ".join(f"{s.name} {s.method} {len(s.path) - 1}구간 {s.time_s:.1f}s" for s in tr.segments)
        lines.append(f"{'OK  ' if tr.ok else 'FAIL'} {tr.name:42s} {parts}")
    if st.failures:
        lines += ["", "실패: " + ", ".join(st.failures)]
    lines += ["", f"[계획기 시험] 직선 보간이 막힌 임의 자세 쌍 {ss.trajectories}: 성공 {ss.planned} "
                  f"({100 * ss.success_rate:.1f} %), RRT-Connect {ss.rrt_segments}, 검사 자세 {ss.dense_poses}, "
                  f"금지 구역 진입 {ss.forbidden_entries}, 제약 위반 {ss.constraint_entries}"]
    for tr in stress:
        s = tr.segments[0]
        lines.append(f"{'OK  ' if tr.ok else 'FAIL'} {tr.name:12s} {s.method} 경유점 {len(s.path)} {s.time_s:.1f}s")
    return "\n".join(lines)


def main() -> str:
    txt = report()
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "plan_arm.txt").write_text(txt + "\n", encoding="utf-8")
    return txt


if __name__ == "__main__":
    print(main())
