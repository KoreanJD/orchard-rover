"""구획 덮기 계획 (2026-11-24): 열마다 세 번 (A 열 선 1, B 바깥 띠 2) 지나는 순서, 머리땅 회전, 팩 교체, 주별 구획.

과수원 지도: 평행한 열 r = 0..N−1 (지역 좌표 x 동, y 북, 열은 대략 남북). 열 r 의 서쪽 통로 = 통로 r,
동쪽 통로 = 통로 r+1. 예초 장치가 오른쪽이라
- 통로 a 를 북쪽으로 (NB) 가면 오른쪽 = 동쪽 = 열 a 의 서쪽 면을 깎는다
- 통로 a 를 남쪽으로 (SB) 가면 오른쪽 = 서쪽 = 열 a−1 의 동쪽 면을 깎는다
열 r 에 필요한 일: B 서쪽 (통로 r, NB), B 동쪽 (통로 r+1, SB), A 열 선 (둘 중 한 통로). 차체 가운데는 언제나
열 선에서 center_to_row (1.491 m) 떨어진 선을 달린다 (weeder-design 3절: A·B 모두 옆면 → 열 선 900 mm).

순서: 통로를 서쪽에서 동쪽으로 차례로 지나고, 한 통로 안에서는 방향을 번갈아 (머리땅 U 회전) 할 일을 끝낸다.
각 열의 A 를 어느 통로에 둘지는 동적 계획으로 고른다 (상태 = 통로를 나온 끝, 다음 통로로 넘긴 A 가 있는지).
할 일이 없는 방향은 빈 통과 (0.5 m/s, 헤드 끔) 로 채운다.

머리땅 회전: 옆으로 옮길 거리 d 가 2R (R = turn_r) 이상이면 반경 d/2 반원, 작으면 제자리 회전 90° + 직선 d +
제자리 회전 90°. 앞뒤 직선 exit_len. 필요한 머리땅 깊이 = exit_len + max(가장 큰 반원 반경, 차체 대각 반) + 차체 앞.
제자리 회전은 잔디를 상하게 하므로 열 간 4 m 에서 옆 통로로 넘어가는 회전 (d 2.98 m) 은 반원이 되게 R 을 1.2 m 로 둔다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from .params import DEFAULT, AutoConfig

Vec = Tuple[float, float]


@dataclass(frozen=True)
class Row:
    south: Vec
    north: Vec

    @property
    def length(self) -> float:
        return math.dist(self.south, self.north)

    @property
    def u(self) -> Vec:
        L = self.length
        return ((self.north[0] - self.south[0]) / L, (self.north[1] - self.south[1]) / L)

    @property
    def east(self) -> Vec:
        ux, uy = self.u
        return (uy, -ux)


@dataclass(frozen=True)
class Orchard:
    rows: Tuple[Row, ...]
    headland: float = 5.0          # 열 끝 → 구획 경계 (머리땅 깊이)

    @staticmethod
    def grid(n_rows: int, length: float, spacing: float = 4.0, origin: Vec = (0.0, 0.0),
             headland: float = 5.0) -> "Orchard":
        x0, y0 = origin
        return Orchard(tuple(Row((x0 + i * spacing, y0), (x0 + i * spacing, y0 + length)) for i in range(n_rows)),
                       headland)

    def geofence(self, margin: float = 0.0) -> List[Vec]:
        """구획 경계 (볼록 사각형, 시계 반대). 첫 열 서쪽·끝 열 동쪽은 열 간 하나만큼, 남북은 머리땅만큼."""
        r0, r1 = self.rows[0], self.rows[-1]
        sp = self.spacing
        ux, uy = r0.u
        ex, ey = r0.east
        h = self.headland + margin
        w = sp + margin
        return [(r0.south[0] - ex * w - ux * h, r0.south[1] - ey * w - uy * h),
                (r1.south[0] + ex * w - ux * h, r1.south[1] + ey * w - uy * h),
                (r1.north[0] + ex * w + ux * h, r1.north[1] + ey * w + uy * h),
                (r0.north[0] - ex * w + ux * h, r0.north[1] - ey * w + uy * h)]

    @property
    def spacing(self) -> float:
        if len(self.rows) < 2:
            return 4.0
        a, b = self.rows[0], self.rows[1]
        ex, ey = a.east
        return (b.south[0] - a.south[0]) * ex + (b.south[1] - a.south[1]) * ey


@dataclass(frozen=True)
class Job:
    row: int
    side: str        # "W" (열의 서쪽 면, NB) / "E" (동쪽 면, SB)
    mode: str        # "A" 열 선, "B" 바깥 띠, "-" 빈 통과

    @property
    def direction(self) -> str:
        return "N" if self.side == "W" else "S"


@dataclass
class Step:
    kind: str                    # "pass" / "turn" / "swap"
    alley: int = -1
    job: Optional[Job] = None
    start: Vec = (0.0, 0.0)      # 차체 가운데 길 (pass: 열 들어가는 점 → 나오는 점)
    end: Vec = (0.0, 0.0)
    length: float = 0.0
    time_s: float = 0.0
    energy_wh: float = 0.0
    turn_d: float = 0.0          # 회전: 옆으로 옮긴 거리
    turn_kind: str = ""          # "arc" / "pivot"


@dataclass
class SectorPlan:
    rows: Tuple[int, int]        # [r0, r1)
    steps: List[Step] = field(default_factory=list)

    @property
    def time_h(self) -> float:
        return sum(s.time_s for s in self.steps) / 3600.0

    @property
    def weed_m(self) -> float:
        return sum(s.length for s in self.steps if s.kind == "pass" and s.job and s.job.mode in "AB")

    @property
    def swaps(self) -> int:
        return sum(1 for s in self.steps if s.kind == "swap")

    def passes(self) -> List[Step]:
        return [s for s in self.steps if s.kind == "pass"]


def turn_cost(d: float, cfg: AutoConfig = DEFAULT) -> Tuple[float, float, str]:
    """(시간 s, 길이 m, 종류). 앞뒤 직선 exit_len 포함."""
    r, p = cfg.robot, cfg.plan
    d = abs(d)
    straight = 2.0 * p.exit_len
    if d >= 2.0 * p.turn_r:
        L = math.pi * d / 2.0
        return (straight + L) / r.v_turn, straight + L, "arc"
    return (straight + d) / r.v_turn + math.pi / r.w_pivot, straight + d, "pivot"


def headland_needed(cfg: AutoConfig = DEFAULT, max_shift: float = 4.0) -> float:
    """머리땅 깊이 (열 끝 나무 → 경계). max_shift = 반원으로 옮기는 가장 큰 옆 거리 (열 간)."""
    r, p = cfg.robot, cfg.plan
    half_diag = math.hypot(r.front_x, r.body_half_w)
    return p.exit_len + max(max_shift / 2.0, half_diag) + r.front_x


def _path(orch: Orchard, job: Job, cfg: AutoConfig) -> Tuple[Vec, Vec, float]:
    """차체 가운데 길: 열 선을 옆으로 center_to_row 옮기고, 열 양 끝에서 approach 만큼 늘린다."""
    row = orch.rows[job.row]
    c = cfg.robot.center_to_row
    ex, ey = row.east
    s = -1.0 if job.side == "W" else 1.0
    ux, uy = row.u
    app = cfg.robot.front_x                       # 앞 끝이 열 끝에 닿는 자리에서 시작
    a = (row.south[0] + s * c * ex - ux * app, row.south[1] + s * c * ey - uy * app)
    b = (row.north[0] + s * c * ex + ux * app, row.north[1] + s * c * ey + uy * app)
    if job.direction == "S":
        a, b = b, a
    return a, b, row.length


def _path_lat(orch: Orchard, x_lat: float, direction: str, cfg: AutoConfig) -> Tuple[Vec, Vec, float]:
    """옆 좌표 x_lat (열 0 기준 동쪽) 의 길. 가장 가까운 열의 양 끝을 옆으로 옮겨 쓴다."""
    sp = orch.spacing
    i = min(max(int(round(x_lat / sp)), 0), len(orch.rows) - 1)
    row = orch.rows[i]
    off = x_lat - i * sp
    ex, ey = row.east
    ux, uy = row.u
    app = cfg.robot.front_x
    a = (row.south[0] + off * ex - ux * app, row.south[1] + off * ey - uy * app)
    b = (row.north[0] + off * ex + ux * app, row.north[1] + off * ey + uy * app)
    return (b, a, row.length) if direction == "S" else (a, b, row.length)


def _lateral(orch: Orchard, alley: int, direction: str, cfg: AutoConfig) -> float:
    """통로 a 의 그 방향 길의 동쪽 좌표 (열 0 기준)."""
    sp = orch.spacing
    c = cfg.robot.center_to_row
    return alley * sp - c if direction == "N" else (alley - 1) * sp + c


def _alley_jobs(r0: int, r1: int, n_rows: int, a: int, a_here: bool, a_pending: bool,
                cfg: AutoConfig) -> Tuple[List[Job], List[Job]]:
    nb: List[Job] = []
    sb: List[Job] = []
    edge_ok = cfg.plan.edge_alleys or (0 < a < n_rows)
    if not edge_ok:
        return nb, sb
    if r0 <= a < r1:
        if a_here:
            nb.append(Job(a, "W", "A"))
        nb.append(Job(a, "W", "B"))
    if r0 <= a - 1 < r1:
        if a_pending:
            sb.append(Job(a - 1, "E", "A"))
        sb.append(Job(a - 1, "E", "B"))
    return nb, sb


def _run_alley(start_end: str, nb: List[Job], sb: List[Job]) -> Tuple[List[Job], str]:
    """번갈아 지나는 순서. 빈 방향은 빈 통과 (mode "-")."""
    nb, sb = list(nb), list(sb)
    seq: List[Job] = []
    d = "N" if start_end == "S" else "S"
    end = start_end
    while nb or sb:
        q = nb if d == "N" else sb
        if q:
            seq.append(q.pop(0))
        else:
            seq.append(Job(-1, "W" if d == "N" else "E", "-"))
        end = "N" if d == "N" else "S"
        d = "S" if d == "N" else "N"
    return seq, end


def plan_sector(orch: Orchard, r0: int, r1: int, cfg: AutoConfig = DEFAULT, start_end: Optional[str] = None,
                soc_wh: Optional[float] = None) -> SectorPlan:
    """열 [r0, r1) 를 다 깎는 순서 (동적 계획) 와 걸음."""
    n = len(orch.rows)
    p, rb = cfg.plan, cfg.robot
    L_row = max(r.length for r in orch.rows[r0:r1])
    t_weed = (L_row + 2 * rb.front_x) / rb.v_weed
    t_dead = (L_row + 2 * rb.front_x) / rb.v_patrol

    def alley_cost(seq: List[Job], a: int, entry_x: Optional[float]) -> Tuple[float, float]:
        t, last = 0.0, entry_x
        for j in seq:
            x = _lateral(orch, a, j.direction, cfg)
            if last is not None:
                t += turn_cost(x - last, cfg)[0]
            t += t_dead if j.mode == "-" else t_weed
            last = x
        return t, last

    # 상태: (끝, A 넘김) → (비용, 마지막 옆 좌표, [(통로, 순서)])
    starts = [start_end] if start_end else ["S", "N"]
    best: Dict[Tuple[str, bool], Tuple[float, Optional[float], list]] = {(e, False): (0.0, None, []) for e in starts}
    for a in range(r0, r1 + 1):
        nxt: Dict[Tuple[str, bool], Tuple[float, Optional[float], list]] = {}
        choices = [True, False] if r0 <= a < r1 else [False]
        for (e, pend), (cost, lx, hist) in best.items():
            for here in choices:
                edge_next_ok = cfg.plan.edge_alleys or (0 < a + 1 < n)
                if not here and r0 <= a < r1 and not edge_next_ok:
                    continue                      # 다음 통로를 못 쓰면 A 를 여기서
                edge_here_ok = cfg.plan.edge_alleys or (0 < a < n)
                if here and not edge_here_ok:
                    continue
                if pend and not edge_here_ok:
                    continue
                nb, sb = _alley_jobs(r0, r1, n, a, here, pend, cfg)
                if not nb and not sb:
                    key = (e, (not here) and r0 <= a < r1)
                    cand = (cost, lx, hist)
                else:
                    seq, e2 = _run_alley(e, nb, sb)
                    c, last = alley_cost(seq, a, lx)
                    key = (e2, (not here) and r0 <= a < r1)
                    cand = (cost + c, last, hist + [(a, seq)])
                if key not in nxt or cand[0] < nxt[key][0]:
                    nxt[key] = cand
        best = nxt
    final = min((v for (e, pend), v in best.items() if not pend), key=lambda v: v[0])
    return _materialize(orch, r0, r1, final[2], cfg, soc_wh)


def _materialize(orch: Orchard, r0: int, r1: int, hist: list, cfg: AutoConfig,
                 soc_wh: Optional[float]) -> SectorPlan:
    p, rb = cfg.plan, cfg.robot
    cap = p.pack_wh * p.usable
    soc = cap if soc_wh is None else soc_wh
    out = SectorPlan((r0, r1))
    last_x: Optional[float] = None
    last_end: Optional[Vec] = None

    def spend(step: Step) -> None:
        nonlocal soc
        if step.energy_wh > soc:
            out.steps.append(Step("swap", time_s=p.swap_s))
            soc = cap
        soc -= step.energy_wh
        out.steps.append(step)

    for a, seq in hist:
        for j in seq:
            x = _lateral(orch, a, j.direction, cfg)
            jj = j
            if j.row < 0:                           # 빈 통과: 오른쪽에 열이 있으면 그 열을 따라간다
                rr = a if j.direction == "N" else a - 1
                if 0 <= rr < len(orch.rows):
                    jj = Job(rr, j.side, "-")
            s, e, L = _path(orch, jj, cfg) if jj.row >= 0 else _path_lat(orch, x, j.direction, cfg)
            if last_x is not None:
                t, Lt, kind = turn_cost(x - last_x, cfg)
                spend(Step("turn", alley=a, start=last_end, end=s, length=Lt, time_s=t,
                           energy_wh=t * p.p_turn / 3600.0, turn_d=abs(x - last_x), turn_kind=kind))
            v = rb.v_patrol if j.mode == "-" else rb.v_weed
            Lp = L + 2 * rb.front_x
            t = Lp / v
            pw = p.p_patrol if j.mode == "-" else p.p_weed
            spend(Step("pass", alley=a, job=jj, start=s, end=e, length=L if j.mode != "-" else 0.0,
                       time_s=t, energy_wh=t * pw / 3600.0))
            last_x, last_end = x, e
    return out


def split_weeks(orch: Orchard, weeks: int) -> List[Tuple[int, int]]:
    """열을 주 수만큼 앞에서부터 나눈다 (열 길이 합이 고르게)."""
    lens = [r.length for r in orch.rows]
    total = sum(lens)
    out, r0, acc = [], 0, 0.0
    for i, L in enumerate(lens):
        acc += L
        if len(out) < weeks - 1 and acc >= total * (len(out) + 1) / weeks and i + 1 < len(lens):
            out.append((r0, i + 1))
            r0 = i + 1
    out.append((r0, len(lens)))
    return out


def plan_block(orch: Orchard, weeks: int = 4, cfg: AutoConfig = DEFAULT) -> List[SectorPlan]:
    return [plan_sector(orch, a, b, cfg) for a, b in split_weeks(orch, weeks)]


def naive_sector_time(orch: Orchard, r0: int, r1: int, cfg: AutoConfig = DEFAULT) -> float:
    """비교용: 열마다 A 를 늘 서쪽 통로 (NB) 에 두는 고정 배정 (동적 계획 없음), 시간 h."""
    n = len(orch.rows)
    rb = cfg.robot
    L_row = max(r.length for r in orch.rows[r0:r1])
    t_weed = (L_row + 2 * rb.front_x) / rb.v_weed
    t_dead = (L_row + 2 * rb.front_x) / rb.v_patrol
    t, e, last = 0.0, "S", None
    for a in range(r0, r1 + 1):
        nb, sb = _alley_jobs(r0, r1, n, a, r0 <= a < r1, False, cfg)
        if not nb and not sb:
            continue
        seq, e = _run_alley(e, nb, sb)
        for j in seq:
            x = _lateral(orch, a, j.direction, cfg)
            if last is not None:
                t += turn_cost(x - last, cfg)[0]
            t += t_dead if j.mode == "-" else t_weed
            last = x
    return t / 3600.0


def coverage(plans: Sequence[SectorPlan], n_rows: int) -> Dict[int, List[str]]:
    """열마다 깎은 통과 (예: ['A', 'BW', 'BE'])."""
    out: Dict[int, List[str]] = {i: [] for i in range(n_rows)}
    for sp in plans:
        for s in sp.passes():
            if s.job.mode == "A":
                out[s.job.row].append("A")
            elif s.job.mode == "B":
                out[s.job.row].append("B" + s.job.side)
    return out


# ---------------------------------------------------------------------------
# 파일 (실행기 노드가 읽는 계획)
# ---------------------------------------------------------------------------
def plan_to_dict(sp: SectorPlan) -> Dict:
    return {"rows": list(sp.rows), "time_h": round(sp.time_h, 3), "swaps": sp.swaps,
            "steps": [{"kind": s.kind, "alley": s.alley,
                       "job": None if s.job is None else {"row": s.job.row, "side": s.job.side, "mode": s.job.mode},
                       "start": list(s.start), "end": list(s.end), "length": round(s.length, 3),
                       "time_s": round(s.time_s, 2), "energy_wh": round(s.energy_wh, 2),
                       "turn_d": round(s.turn_d, 3), "turn_kind": s.turn_kind} for s in sp.steps]}


def plan_from_dict(d: Dict) -> SectorPlan:
    sp = SectorPlan(tuple(d["rows"]))
    for s in d["steps"]:
        j = s.get("job")
        sp.steps.append(Step(s["kind"], s.get("alley", -1), None if j is None else Job(j["row"], j["side"], j["mode"]),
                             tuple(s["start"]), tuple(s["end"]), s.get("length", 0.0), s.get("time_s", 0.0),
                             s.get("energy_wh", 0.0), s.get("turn_d", 0.0), s.get("turn_kind", "")))
    return sp


def orchard_from_dict(d: Dict) -> Orchard:
    """{"rows": [[[x, y], [x, y]], ...] (남쪽 끝, 북쪽 끝, 지역 m), "headland": m}"""
    return Orchard(tuple(Row(tuple(r[0]), tuple(r[1])) for r in d["rows"]), d.get("headland", 5.0))


def main(argv: Optional[Sequence[str]] = None) -> None:
    """과수원 지도 JSON → 주별 계획 JSON. 예: plan_block orchard.json plan_dir --weeks 4"""
    import argparse
    import json
    from pathlib import Path
    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument("orchard")
    ap.add_argument("out_dir")
    ap.add_argument("--weeks", type=int, default=4)
    a = ap.parse_args(argv)
    orch = orchard_from_dict(json.loads(Path(a.orchard).read_text(encoding="utf-8")))
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for k, sp in enumerate(plan_block(orch, a.weeks)):
        (out / f"week{k + 1}.json").write_text(json.dumps(plan_to_dict(sp), indent=1), encoding="utf-8")
        print(f"week{k + 1}: 열 {sp.rows[0]}..{sp.rows[1] - 1}, {sp.time_h:.2f} h, 팩 교체 {sp.swaps}")


if __name__ == "__main__":
    main()
