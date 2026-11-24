"""격자 A* 배선기 + 뜯고 다시 배선 (외부 자동 배선기가 없어 직접 만든 단순 배선기).

- 격자 GRID mm, 배선 층 L.ROUTE_LAYERS, 관통 비아만 쓴다.
- 장애물은 선폭 등급마다 (간격 + 선폭/2 + 여유)만큼 부풀린 개수 지도로 둔다. 자기 넷 몫은 빼고 본다.
  고정 장애물(패드, 접지 팬아웃, 이음 비아)과 뜯을 수 있는 장애물(배선한 트랙·비아)을 따로 센다.
- 넷마다 도메인 영역(L.REGIONS) 안에서만 배선해 절연 경계를 지킨다.
- 접지면 넷(L.PLANE_NETS)은 SMD 패드 옆에 비아를 놓아 In1 존으로 잇는다.
- 실패한 연결은 다른 넷 트랙을 넘는 경로(벌점)를 찾고, 걸린 넷을 뜯은 뒤 다시 배선한다
  (PathFinder식 혼잡 이력). 예산 안에 못 풀면 미배선으로 보고한다.
DRC가 최종 판정이다.
"""

from __future__ import annotations

import heapq
import math
import time

import numpy as np

MARGIN = 0.08
GRID = 0.25


def snap(v: float, g: float = GRID) -> float:
    return round(round(v / g) * g, 4)


def _extent(shape):
    k = shape[0]
    if k == "circle":
        _, x, y, r = shape
        return x - r, y - r, x + r, y + r
    if k in ("rect", "oval"):
        _, x, y, hw, hh, a = shape
        if abs(a % 90) < 1e-6:
            if round(a / 90) % 2:
                hw, hh = hh, hw
            return x - hw, y - hh, x + hw, y + hh
        r = math.hypot(hw, hh)
        return x - r, y - r, x + r, y + r
    if k == "seg":
        _, x1, y1, x2, y2, r = shape
        return min(x1, x2) - r, min(y1, y2) - r, max(x1, x2) + r, max(y1, y2) + r
    raise ValueError(k)


def _segdist(X, Y, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return np.hypot(X - x1, Y - y1)
    t = np.clip(((X - x1) * dx + (Y - y1) * dy) / l2, 0, 1)
    return np.hypot(X - (x1 + t * dx), Y - (y1 + t * dy))


def _dist(shape, X, Y):
    k = shape[0]
    if k == "circle":
        _, x, y, r = shape
        return np.hypot(X - x, Y - y) - r
    if k == "seg":
        _, x1, y1, x2, y2, r = shape
        return _segdist(X, Y, x1, y1, x2, y2) - r
    _, x, y, hw, hh, a = shape
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    dx, dy = X - x, Y - y
    u = dx * ca - dy * sa
    v = dx * sa + dy * ca
    if k == "rect":
        return np.hypot(np.maximum(np.abs(u) - hw, 0), np.maximum(np.abs(v) - hh, 0))
    if hw >= hh:
        return np.hypot(np.maximum(np.abs(u) - (hw - hh), 0), v) - hh
    return np.hypot(u, np.maximum(np.abs(v) - (hh - hw), 0)) - hw


def _sign(v):
    return (v > 0) - (v < 0)


class Router:
    def __init__(self, L, pads, nets, nets_meta):
        self.L = L
        self.g = getattr(L, "GRID", GRID)
        W, H = L.SIZE
        self.nx = int(round(W / self.g)) + 1
        self.ny = int(round(H / self.g)) + 1
        self.layers = list(L.ROUTE_LAYERS)
        self.nl = len(self.layers)
        self.lidx = {n: i for i, n in enumerate(self.layers)}
        self.clear = L.CLEAR
        self.via_d, self.via_drill = L.VIA
        self.pads = pads
        self.nets = nets
        self.meta = nets_meta
        self.width = {n: (nets_meta.get(n, {}).get("width") or L.TRACK) for n in nets}
        self.fan_w = getattr(L, "FANOUT_W", 0.3)
        widths = sorted(set(self.width.values()) | {L.TRACK, self.fan_w})
        self.R = {w: self.clear + w / 2 + MARGIN for w in widths}
        self.Rv = self.clear + self.via_d / 2 + MARGIN
        shp = (self.nl, self.ny, self.nx)
        self.cnt = {"h": {w: np.zeros(shp, np.int16) for w in widths},
                    "s": {w: np.zeros(shp, np.int16) for w in widths}}
        self.cntv = {"h": np.zeros(shp, np.int16), "s": np.zeros(shp, np.int16)}
        self.items = {"h": {}, "s": {}}
        self.fixed_tracks, self.fixed_vias = [], []
        self.net_tracks, self.net_vias = {}, {}
        self.failed = {}                 # net -> [사유]
        self.hist = np.zeros((self.ny, self.nx), np.float32)
        self._ownpad = {}
        self.rounds = 0
        self.doms = sorted({d for d, _ in L.REGIONS if d})
        self.dom = np.full((self.ny, self.nx), -1, np.int8)
        for d, r in L.REGIONS:
            j0, j1, i0, i1 = self._win(r)
            self.dom[j0:j1, i0:i1] = -1 if d is None else self.doms.index(d)
        self.keep = [(rect, [self.lidx[x] for x in lys if x in self.lidx], net)
                     for rect, lys, net in getattr(L, "KEEPOUTS", [])]
        xs = np.arange(self.nx) * self.g
        ys = np.arange(self.ny) * self.g
        self.X, self.Y = np.meshgrid(xs, ys)
        edge = np.minimum(np.minimum(self.X, W - self.X), np.minimum(self.Y, H - self.Y))
        self.edge = {w: edge < (0.5 + w / 2 + MARGIN) for w in widths}
        self.edgev = edge < (0.5 + self.via_d / 2 + MARGIN)
        for p in pads:
            sh = p["shape"]
            if p["net"] is None and sh[0] == "circle":
                sh = ("circle", sh[1], sh[2], sh[3] + 0.1)
            self._add(p["net"], p["layers"], sh, "h")

    # ---------------------------------------------------------- 기본 도구
    def _win(self, rect, pad=0.0):
        x0, y0, x1, y1 = rect
        i0 = max(0, int(math.floor((x0 - pad) / self.g)))
        i1 = min(self.nx, int(math.ceil((x1 + pad) / self.g)) + 1)
        j0 = max(0, int(math.floor((y0 - pad) / self.g)))
        j1 = min(self.ny, int(math.ceil((y1 + pad) / self.g)) + 1)
        return j0, j1, i0, i1

    def _rast(self, shape, R, arr, lis, delta):
        j0, j1, i0, i1 = self._win(_extent(shape), R)
        if j0 >= j1 or i0 >= i1:
            return
        m = _dist(shape, self.X[j0:j1, i0:i1], self.Y[j0:j1, i0:i1]) < R
        for li in lis:
            arr[li, j0:j1, i0:i1][m] += delta

    def _add(self, net, layers, shape, kind, delta=1):
        lis = [self.lidx[x] for x in layers if x in self.lidx] if isinstance(layers[0] if layers else "", str) else layers
        if delta > 0:
            self.items[kind].setdefault(net, []).append((lis, shape))
        for w, arr in self.cnt[kind].items():
            self._rast(shape, self.R[w], arr, lis, delta)
        self._rast(shape, self.Rv, self.cntv[kind], lis, delta)

    def _own(self, net, w, kind):
        own = np.zeros((self.nl, self.ny, self.nx), np.int16)
        ownv = np.zeros_like(own)
        for lis, sh in self.items[kind].get(net, []):
            self._rast(sh, self.R[w], own, lis, 1)
            self._rast(sh, self.Rv, ownv, lis, 1)
        return own, ownv

    def _padcells(self, p):
        sh = p["shape"]
        j0, j1, i0, i1 = self._win(_extent(sh))
        d = _dist(sh, self.X[j0:j1, i0:i1], self.Y[j0:j1, i0:i1])
        jj, ii = np.nonzero(d <= 1e-9)
        out = []
        for ln in p["layers"]:
            if ln in self.lidx:
                li = self.lidx[ln]
                out += [(li, j0 + a, i0 + b) for a, b in zip(jj, ii)]
        return out

    def _padcells_ext(self, p, free):
        """패드 안 칸이 모두 막혔을 때: 긴 축 방향 패드 끝 바로 밖 칸 (패드 중심에서 곧게 나간다)."""
        cells = [c for c in self._padcells(p) if free[c]]
        if cells:
            return cells
        sh = p["shape"]
        if sh[0] not in ("rect", "oval"):
            return self._padcells(p)
        _, cx, cy, hw, hh, a = sh
        if round(a / 90) % 2:
            hw, hh = hh, hw
        out = []
        horiz = hw >= hh
        L_ = hw if horiz else hh
        j0, j1, i0, i1 = self._win((cx - L_ - 0.8, cy - L_ - 0.8, cx + L_ + 0.8, cy + L_ + 0.8))
        for j in range(j0, j1):
            for i in range(i0, i1):
                x, y = i * self.g, j * self.g
                along, across = (abs(x - cx), abs(y - cy)) if horiz else (abs(y - cy), abs(x - cx))
                if across <= 0.13 and L_ - 0.3 <= along <= L_ + 0.6:
                    for ln in p["layers"]:
                        if ln in self.lidx and free[self.lidx[ln], j, i]:
                            out.append((self.lidx[ln], j, i))
        return out or self._padcells(p)

    def _ownpads(self, net):
        if net not in self._ownpad:
            op = np.zeros((self.nl, self.ny, self.nx), bool)
            for p in self.pads:
                if p["net"] == net:
                    for (li, j, i) in self._padcells(p):
                        op[li, j, i] = True
            self._ownpad[net] = op
        return self._ownpad[net]

    def _free(self, net, w):
        """(고정 장애물 기준 자유 칸, 비아 가능 칸, 남의 트랙 점유, 남의 비아 점유)."""
        oh, ohv = self._own(net, w, "h")
        os_, osv = self._own(net, w, "s")
        free = (self.cnt["h"][w] - oh) == 0
        free &= ~self.edge[w][None]
        dname = self.meta.get(net, {}).get("domain", "AUX")
        di = self.doms.index(dname) if dname in self.doms else -2
        region = self.dom == di
        ownpad = self._ownpads(net)
        free &= (region[None] | ownpad)
        for rect, lis, knet in self.keep:
            if knet == net:
                continue
            j0, j1, i0, i1 = self._win(rect)
            for li in lis:
                free[li, j0:j1, i0:i1] &= ownpad[li, j0:j1, i0:i1]
        viaok = np.all((self.cntv["h"] - ohv) == 0, axis=0) & ~self.edgev & (region | ownpad.any(axis=0))
        for rect, lis, knet in self.keep:
            if knet == net:
                continue
            j0, j1, i0, i1 = self._win(rect)
            viaok[j0:j1, i0:i1] &= ownpad[0, j0:j1, i0:i1]
        occ = (self.cnt["s"][w] - os_) > 0
        occv = np.any((self.cntv["s"] - osv) > 0, axis=0)
        return free, viaok, occ, occv

    # ---------------------------------------------------------- A*
    def _astar(self, free, viaok, sources, targets, window=None, max_exp=300000, extra=None, extrav=None):
        nx, ny, nl = self.nx, self.ny, self.nl
        NN = nx * ny
        fr = free.reshape(-1).tobytes()
        vo = viaok.reshape(-1).tobytes()
        tset = {li * NN + j * nx + i for (li, j, i) in targets if fr[li * NN + j * nx + i]}
        if not tset:
            return None, "목표 패드 칸이 모두 막힘"
        tcells = list({(t % nx, (t // nx) % ny) for t in tset})[:24]
        wi0, wj0, wi1, wj1 = window if window else (0, 0, nx - 1, ny - 1)
        wi0, wj0 = max(wi0, 1), max(wj0, 1)
        wi1, wj1 = min(wi1, nx - 2), min(wj1, ny - 2)
        lc = [self.L.LAYER_COST.get(x, 1.0) for x in self.layers]
        vcost = self.L.VIA_COST
        D = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))

        def h(i, j):
            best = 1e18
            for (a, b) in tcells:
                dx, dy = abs(i - a), abs(j - b)
                v = (dx + dy) - 0.5858 * min(dx, dy)
                if v < best:
                    best = v
            return best

        g, par, pq = {}, {}, []
        for (li, j, i) in sources:
            k = li * NN + j * nx + i
            if fr[k] and k not in g:
                g[k] = 0.0
                par[k] = -1
                pq.append((h(i, j), 0.0, k))
        heapq.heapify(pq)
        if not pq:
            return None, "출발 칸이 모두 막힘"
        exp = 0
        while pq:
            f, gc, k = heapq.heappop(pq)
            if gc > g.get(k, 1e18) + 1e-9:
                continue
            if k in tset:
                path = []
                while k != -1:
                    path.append(k)
                    k = par[k]
                return path[::-1], None
            exp += 1
            if exp > max_exp:
                return None, f"탐색 한도 {max_exp}"
            li = k // NN
            rem = k - li * NN
            j, i = divmod(rem, nx)
            c = lc[li]
            for (di, dj, sc) in D:
                ii, jj = i + di, j + dj
                if ii < wi0 or ii > wi1 or jj < wj0 or jj > wj1:
                    continue
                kk = k + dj * nx + di
                if not fr[kk]:
                    continue
                if sc > 1.0 and not (fr[k + di] and fr[k + dj * nx]):
                    continue
                ng = gc + sc * c
                if extra is not None:
                    ng += extra[kk]
                if ng < g.get(kk, 1e18):
                    g[kk] = ng
                    par[kk] = k
                    heapq.heappush(pq, (ng + h(ii, jj), ng, kk))
            if vo[rem]:
                vc = vcost + (extrav[rem] if extrav is not None else 0.0)
                for l2 in range(nl):
                    if l2 == li:
                        continue
                    kk = l2 * NN + rem
                    if not fr[kk]:
                        continue
                    ng = gc + vc
                    if ng < g.get(kk, 1e18):
                        g[kk] = ng
                        par[kk] = k
                        heapq.heappush(pq, (ng + h(i, j), ng, kk))
        return None, "경로 없음"

    # ---------------------------------------------------------- 경로 → 트랙
    def _geom(self, path, pad_start=None, pad_end=None):
        nx, NN = self.nx, self.nx * self.ny
        pts = []
        for k in path:
            li = k // NN
            j, i = divmod(k - li * NN, nx)
            pts.append((li, i * self.g, j * self.g))
        runs, vias = [], []
        run = [pts[0]]
        for p in pts[1:]:
            if p[0] != run[-1][0]:
                vias.append((p[1], p[2]))
                runs.append(run)
                run = [p]
            else:
                run.append(p)
        runs.append(run)
        segs = []
        for run in runs:
            if len(run) < 2:
                continue
            simp = [run[0]]
            for a in range(1, len(run) - 1):
                p0, p1, p2 = simp[-1], run[a], run[a + 1]
                d1 = (_sign(round((p1[1] - p0[1]) / self.g)), _sign(round((p1[2] - p0[2]) / self.g)))
                d2 = (_sign(round((p2[1] - p1[1]) / self.g)), _sign(round((p2[2] - p1[2]) / self.g)))
                if d1 != d2:
                    simp.append(p1)
            simp.append(run[-1])
            for a in range(len(simp) - 1):
                segs.append((simp[a][0], simp[a][1], simp[a][2], simp[a + 1][1], simp[a + 1][2]))
        if pad_start is not None:
            li, x, y = pts[0]
            segs.append((li, pad_start["x"], pad_start["y"], x, y))
        if pad_end is not None:
            li, x, y = pts[-1]
            segs.append((li, x, y, pad_end["x"], pad_end["y"]))
        segs = [s for s in segs if abs(s[1] - s[3]) > 1e-9 or abs(s[2] - s[4]) > 1e-9]
        return segs, vias

    def _commit(self, net, path, w, pad_start=None, pad_end=None, kind="s"):
        segs, vias = self._geom(path, pad_start, pad_end)
        tl = self.net_tracks.setdefault(net, []) if kind == "s" else self.fixed_tracks
        vl = self.net_vias.setdefault(net, []) if kind == "s" else self.fixed_vias
        for (li, x1, y1, x2, y2) in segs:
            tl.append((net, self.layers[li], x1, y1, x2, y2, w))
            self._add(net, [li], ("seg", x1, y1, x2, y2, w / 2), kind)
        for (x, y) in vias:
            vl.append((net, x, y, self.via_d, self.via_drill))
            self._add(net, list(range(self.nl)), ("circle", x, y, self.via_d / 2), kind)
        nx, NN = self.nx, self.nx * self.ny
        cells = set(path)
        for (x, y) in vias:
            i, j = int(round(x / self.g)), int(round(y / self.g))
            for li in range(self.nl):
                cells.add(li * NN + j * nx + i)
        return cells

    def ripup(self, net):
        for lis, sh in self.items["s"].get(net, []):
            self._add(net, lis, sh, "s", delta=-1)
        self.items["s"][net] = []
        self.net_tracks[net] = []
        self.net_vias[net] = []
        self.failed.pop(net, None)

    def _victims(self, net, w, path):
        """경로 칸이 걸리는 남의 넷 (뜯을 수 있는 트랙 기준)."""
        nx, NN = self.nx, self.nx * self.ny
        pts = []
        for k in path:
            li = k // NN
            j, i = divmod(k - li * NN, nx)
            pts.append((li, i * self.g, j * self.g))
        segs, vias = self._geom(path)
        vxy = set(vias)
        out = set()
        P = {li: (np.array([p[1] for p in pts if p[0] == li]), np.array([p[2] for p in pts if p[0] == li]))
             for li in range(self.nl)}
        VX = np.array([v[0] for v in vxy]) if vxy else None
        VY = np.array([v[1] for v in vxy]) if vxy else None
        for other, its in self.items["s"].items():
            if other == net or not its:
                continue
            hit = False
            for lis, sh in its:
                for li in lis:
                    X, Y = P[li]
                    if len(X) and np.any(_dist(sh, X, Y) < self.R[w] - 1e-6):
                        hit = True
                        break
                if not hit and VX is not None and np.any(_dist(sh, VX, VY) < self.Rv - 1e-6):
                    hit = True
                if hit:
                    break
            if hit:
                out.add(other)
        return out

    # ---------------------------------------------------------- 넷 배선
    @staticmethod
    def _big(p):
        """큰 전류를 받는 패드 (THT 또는 짧은 변 1 mm 이상)."""
        if p["tht"]:
            return True
        sh = p["shape"]
        if sh[0] == "circle":
            return sh[3] >= 0.5
        return 2 * min(sh[3], sh[4]) >= 1.0

    def route_net(self, net, soft=False):
        """넷 하나를 트리로 잇는다. 큰 패드끼리는 넷 선폭, 작은 패드로 가는 가지는 기본 선폭.
        soft=True면 실패한 연결을 남의 트랙을 넘어 잇고, 걸린 넷 목록을 돌려준다."""
        wn = self.width[net]
        pads = [p for p in self.pads if p["net"] == net and any(x in self.lidx for x in p["layers"])]
        if len(pads) < 2:
            return set()
        nx, NN = self.nx, self.nx * self.ny

        def area(p):
            e = _extent(p["shape"])
            return (e[2] - e[0]) * (e[3] - e[1])

        first = max(pads, key=area) if wn > self.L.TRACK else None
        if first is None:
            cx = sum(p["x"] for p in pads) / len(pads)
            cy = sum(p["y"] for p in pads) / len(pads)
            first = min(pads, key=lambda p: (p["x"] - cx) ** 2 + (p["y"] - cy) ** 2)
        tree, wide, cell2pad = set(), set(), {}
        for (li, j, i) in self._padcells(first):
            k = li * NN + j * nx + i
            tree.add(k)
            wide.add(k)
            cell2pad[k] = first
        done = [first]
        rest = [p for p in pads if p is not first]
        victims = set()
        fails = []
        while rest:
            bigs = [p for p in rest if self._big(p)] if wn > self.L.TRACK else []
            pool = bigs or rest
            tgt = min(pool, key=lambda p: min((p["x"] - q["x"]) ** 2 + (p["y"] - q["y"]) ** 2 for q in done))
            rest.remove(tgt)
            w = wn if (bigs and tgt in bigs) else min(wn, self.L.TRACK)
            src_set = wide if w == wn and wn > self.L.TRACK else tree
            free, viaok, occ, occv = self._free(net, w)
            tcells = self._padcells_ext(tgt, free)
            if len(done) == 1 and not any(free[(k // NN, (k % NN) // nx, k % nx)] for k in src_set):
                for (li, j, i) in self._padcells_ext(first, free):
                    k = li * NN + j * nx + i
                    tree.add(k); wide.add(k); cell2pad[k] = first
                src_set = wide if w == wn and wn > self.L.TRACK else tree
            srcs = [(k // NN, (k % NN) // nx, k % nx) for k in src_set]
            pi = [s[2] for s in srcs] + [t[2] for t in tcells]
            pj = [s[1] for s in srcs] + [t[1] for t in tcells]
            path, why = None, None
            hard = free & ~occ
            hv = viaok & ~occv
            for pad_mm, lim in ((10.0, 120000), (30.0, 250000)):
                m = int(pad_mm / self.g)
                win = (min(pi) - m, min(pj) - m, max(pi) + m, max(pj) + m)
                path, why = self._astar(hard, hv, srcs, tcells, win, lim)
                if path:
                    break
            if not path and soft:
                pen = 25.0 + 0.5 * self.rounds
                extra = (occ * pen + self.hist[None] * 4.0).astype(np.float32).reshape(-1).tolist()
                extrav = (occv * pen * 2 + self.hist * 4.0).astype(np.float32).reshape(-1).tolist()
                m = int(30.0 / self.g)
                win = (min(pi) - m, min(pj) - m, max(pi) + m, max(pj) + m)
                path, why = self._astar(free, viaok, srcs, tcells, win, 900000, extra, extrav)
                if path:
                    vic = self._victims(net, w, path)
                    for k in path:
                        rem = k % NN
                        self.hist[rem // nx, rem % nx] += 1.0
                    for v in vic:
                        self.ripup(v)
                    victims |= vic
            if not path:
                fails.append(f"{net}: {tgt['ref']}.{tgt['num']} ({why})")
                continue
            cells = self._commit(net, path, w, pad_start=cell2pad.get(path[0]), pad_end=tgt)
            tree |= cells
            if w == wn:
                wide |= cells
            for (li, j, i) in tcells:
                k = li * NN + j * nx + i
                tree.add(k)
                if w == wn:
                    wide.add(k)
                cell2pad[k] = tgt
            done.append(tgt)
        if fails:
            self.failed[net] = fails
        else:
            self.failed.pop(net, None)
        return victims

    # ---------------------------------------------------------- 접지면 팬아웃, 이음 비아
    def fanout(self, net):
        w = self.fan_w
        nx, ny, NN = self.nx, self.ny, self.nx * self.ny
        free, viaok, occ, occv = self._free(net, w)
        viaok = viaok.copy()
        free0 = free.copy()
        free = free.copy()
        # 다른 넷 패드 중심을 지켜 팬아웃이 패드 진입을 막지 않게 한다
        rt = self.clear + w / 2 + self.L.TRACK / 2 + MARGIN
        rv = self.clear + self.via_d / 2 + self.L.TRACK / 2 + MARGIN
        for q in self.pads:
            if q["net"] in (None, net) or "F.Cu" not in q["layers"]:
                continue
            sh = q["shape"]
            if sh[0] in ("rect", "oval") and not q["tht"]:
                _, cx, cy, hw, hh, a = sh
                if round(a / 90) % 2:
                    hw, hh = hh, hw
                ext = 1.0
                lane = (cx - hw - ext, cy - rt, cx + hw + ext, cy + rt) if hw >= hh else (cx - rt, cy - hh - ext, cx + rt, cy + hh + ext)
                j0, j1, i0, i1 = self._win(lane)
                free[0, j0:j1, i0:i1] = False
                lv = (lane[0] - (rv - rt), lane[1] - (rv - rt), lane[2] + (rv - rt), lane[3] + (rv - rt))
                j0, j1, i0, i1 = self._win(lv)
                viaok[j0:j1, i0:i1] = False
            for R, arr in ((rt, None), (rv, viaok)):
                j0, j1, i0, i1 = self._win((q["x"], q["y"], q["x"], q["y"]), R)
                m = np.hypot(self.X[j0:j1, i0:i1] - q["x"], self.Y[j0:j1, i0:i1] - q["y"]) < R
                if arr is None:
                    free[0, j0:j1, i0:i1][m] = False
                else:
                    arr[j0:j1, i0:i1][m] = False
        gap = self.via_d + 0.3
        fails = []
        for p in [q for q in self.pads if q["net"] == net and not q["tht"]]:
            if "F.Cu" not in p["layers"]:
                continue
            cells = [c for c in self._padcells(p) if c[0] == 0]
            sh0 = p["shape"]
            ex = _extent(p["shape"])
            area = (ex[2] - ex[0]) * (ex[3] - ex[1])
            if area > 3.0 and any(q["tht"] and q["ref"] == p["ref"] and q["num"] == p["num"] for q in self.pads):
                continue   # 풋프린트 자체 열 비아(PTH 패드)가 이미 면으로 잇는다
            if area > 3.0:
                placed = []
                for (li, j, i) in cells:
                    if not viaok[j, i]:
                        continue
                    x, y = i * self.g, j * self.g
                    if all(math.hypot(x - a, y - b) >= 1.2 for a, b in placed):
                        placed.append((x, y))
                    if len(placed) >= min(6, int(area / 2) + 1):
                        break
                for (x, y) in placed:
                    self.fixed_vias.append((net, x, y, self.via_d, self.via_drill))
                    self._add(net, self.layers, ("circle", x, y, self.via_d / 2), "h")
                    a0, a1, b0, b1 = self._win((x, y, x, y), gap)
                    viaok[a0:a1, b0:b1] = False
                if placed:
                    continue
            fr = free[0].copy()
            # 자기 패드와 자기 탈출 축은 이웃 보호에서 다시 연다 (원래 자유였던 칸만)
            if sh0[0] in ("rect", "oval"):
                _, cx, cy, hw, hh, a = sh0
                if round(a / 90) % 2:
                    hw, hh = hh, hw
                lane = (cx - hw - 1.2, cy - 0.13, cx + hw + 1.2, cy + 0.13) if hw >= hh else (cx - 0.13, cy - hh - 1.2, cx + 0.13, cy + hh + 1.2)
                j0, j1, i0, i1 = self._win(lane)
                fr[j0:j1, i0:i1] |= free0[0, j0:j1, i0:i1]
            for (li, j, i) in cells:
                fr[j, i] |= free0[0, j, i]
            src = [(j, i) for (li, j, i) in cells if fr[j, i]]
            if not src and sh0[0] in ("rect", "oval"):
                # 미세 피치: 패드 긴 축 끝 바로 밖 칸에서 출발 (패드 중심에서 곧게 나간다)
                _, cx, cy, hw, hh, a = sh0
                if round(a / 90) % 2:
                    hw, hh = hh, hw
                horiz = hw >= hh
                L_ = hw if horiz else hh
                j0, j1, i0, i1 = self._win((cx - L_ - 0.8, cy - L_ - 0.8, cx + L_ + 0.8, cy + L_ + 0.8))
                for j in range(j0, j1):
                    for i in range(i0, i1):
                        x, y = i * self.g, j * self.g
                        along, across = (abs(x - cx), abs(y - cy)) if horiz else (abs(y - cy), abs(x - cx))
                        if across <= 0.13 and L_ - 0.3 <= along <= L_ + 0.6 and fr[j, i]:
                            src.append((j, i))
            if not src:
                # 바로 옆 같은 넷 패드(같은 부품, 1.3 mm 이내)와 패드 중심끼리 잇는다
                mate = [q for q in self.pads if q is not p and q["net"] == net and q["ref"] == p["ref"]
                        and math.hypot(q["x"] - p["x"], q["y"] - p["y"]) <= 1.3]
                if mate:
                    q = min(mate, key=lambda q: math.hypot(q["x"] - p["x"], q["y"] - p["y"]))
                    sh = p["shape"]
                    wl = min(self.fan_w, 2 * min(sh[3], sh[4])) if sh[0] != "circle" else self.fan_w
                    self.fixed_tracks.append((net, "F.Cu", p["x"], p["y"], q["x"], q["y"], wl))
                    self._add(net, ["F.Cu"], ("seg", p["x"], p["y"], q["x"], q["y"], wl / 2), "h")
                    continue
                fails.append(f"{net}: {p['ref']}.{p['num']} (팬아웃 출발 막힘)")
                continue
            # 패드에서 바깥쪽(부품 중심 반대)으로 가는 비아를 선호: 거리 + 미세 피치 이탈 비용
            dist = {s: 0.0 for s in src}
            par = {s: None for s in src}
            pq = [(0.0, s) for s in src]
            found = None
            while pq:
                d, (j, i) = heapq.heappop(pq)
                if d > dist.get((j, i), 1e9):
                    continue
                if viaok[j, i] and d * self.g >= 0.5:
                    found = (j, i)
                    break
                if d * self.g > 2.5:
                    continue
                for di, dj, sc in ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
                                   (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)):
                    ii, jj = i + di, j + dj
                    if not (0 <= ii < nx and 0 <= jj < ny) or not fr[jj, ii]:
                        continue
                    if sc > 1 and not (fr[j, ii] and fr[jj, i]):
                        continue
                    nd = d + sc
                    if nd < dist.get((jj, ii), 1e9):
                        dist[(jj, ii)] = nd
                        par[(jj, ii)] = (j, i)
                        heapq.heappush(pq, (nd, (jj, ii)))
            if not found:
                fails.append(f"{net}: {p['ref']}.{p['num']} (팬아웃 비아 자리 없음)")
                continue
            chain = []
            c = found
            while c is not None:
                chain.append(c)
                c = par[c]
            chain = chain[::-1]
            path = [j * nx + i for (j, i) in chain]
            j, i = chain[-1]
            x, y = i * self.g, j * self.g
            if len(path) >= 2:
                self._commit(net, path, w, pad_start=p, kind="h")
            elif math.hypot(x - p["x"], y - p["y"]) > 1e-6:
                self.fixed_tracks.append((net, "F.Cu", p["x"], p["y"], x, y, w))
                self._add(net, ["F.Cu"], ("seg", p["x"], p["y"], x, y, w / 2), "h")
            self.fixed_vias.append((net, x, y, self.via_d, self.via_drill))
            self._add(net, self.layers, ("circle", x, y, self.via_d / 2), "h")
            a0, a1, b0, b1 = self._win((x, y, x, y), gap)
            viaok[a0:a1, b0:b1] = False
            free[0] = free[0]  # 같은 넷이라 트랙 자유 칸은 그대로
        if fails:
            self.failed[net] = fails

    def stitch(self, net, rect, pitch):
        free, viaok, occ, occv = self._free(net, self.L.TRACK)
        viaok = viaok.copy()
        # THT 구멍(같은 넷 러그·커넥터 포함)과 구멍 간격을 지킨다
        for q in self.pads:
            if q["tht"]:
                e = _extent(q["shape"])
                r = max(e[2] - e[0], e[3] - e[1]) / 2 + self.via_d / 2 + 0.3
                j0, j1, i0, i1 = self._win((q["x"], q["y"], q["x"], q["y"]), r)
                m = np.hypot(self.X[j0:j1, i0:i1] - q["x"], self.Y[j0:j1, i0:i1] - q["y"]) < r
                viaok[j0:j1, i0:i1][m] = False
        x0, y0, x1, y1 = rect
        y = y0 + pitch / 2
        while y < y1:
            x = x0 + pitch / 2
            while x < x1:
                i, j = int(round(x / self.g)), int(round(y / self.g))
                if 0 <= i < self.nx and 0 <= j < self.ny and viaok[j, i]:
                    vx, vy = i * self.g, j * self.g
                    self.fixed_vias.append((net, vx, vy, self.via_d, self.via_drill))
                    self._add(net, self.layers, ("circle", vx, vy, self.via_d / 2), "h")
                    a0, a1, b0, b1 = self._win((vx, vy, vx, vy), self.via_d + 0.4)
                    viaok[a0:a1, b0:b1] = False
                x += pitch
            y += pitch


def route(L, pads, nets, nets_meta, origin=(0, 0)):
    r = Router(L, pads, nets, nets_meta)
    plane = set(L.PLANE_NETS)
    zone = set(getattr(L, "ZONE_NETS", []))
    for n in L.PLANE_NETS:
        if n in nets:
            r.fanout(n)
    for (n, rect, pitch) in getattr(L, "STITCH", []):
        r.stitch(n, rect, pitch)

    def hpwl(n):
        ps = [p for p in pads if p["net"] == n]
        if not ps:
            return 0
        return (max(p["x"] for p in ps) - min(p["x"] for p in ps)) + (max(p["y"] for p in ps) - min(p["y"] for p in ps))

    order = [n for n in nets if n not in plane and n not in zone and len(nets[n]) >= 2]
    order.sort(key=lambda n: (-r.width[n], hpwl(n)))
    t0 = time.time()
    for i, n in enumerate(order):
        r.route_net(n)
        if n in r.failed:
            print(f"  [{i + 1}/{len(order)}] {n} {time.time() - t0:.0f}s 실패", flush=True)
    print(f"  1차 배선 끝 {time.time() - t0:.0f}s, 실패 넷 {len([n for n in r.failed if n not in plane])}", flush=True)
    budget = getattr(L, "RIPUP_BUDGET", 600)
    reroutes = 0
    tries = {}
    queue = [n for n in order if n in r.failed]
    while queue and reroutes < budget:
        n = queue.pop(0)
        r.ripup(n)
        vic = r.route_net(n, soft=True)
        reroutes += 1
        r.rounds = reroutes
        for v in sorted(vic, key=hpwl):
            if v not in queue:
                queue.append(v)
        if n in r.failed:
            tries[n] = tries.get(n, 0) + 1
            print(f"    실패 유지 {n} ({tries[n]}회): {r.failed[n][:2]}", flush=True)
            if tries[n] < 4 and n not in queue:
                queue.append(n)
        if reroutes % 20 == 0:
            print(f"  재배선 {reroutes}, 대기 {len(queue)}, 실패 {len(r.failed)} {time.time() - t0:.0f}s", flush=True)
    # 큐에 남은(뜯긴 채) 넷은 마지막으로 한 번 더 일반 배선
    for n in queue:
        if not r.net_tracks.get(n):
            r.route_net(n)
    unrouted = [f for n in r.failed for f in r.failed[n]]
    tracks = r.fixed_tracks + [t for n in r.net_tracks for t in r.net_tracks[n]]
    vias = r.fixed_vias + [v for n in r.net_vias for v in r.net_vias[n]]
    stats = {"nets_routed": len(order), "tracks": len(tracks), "vias": len(vias), "grid_mm": r.g,
             "layers": r.layers, "reroutes": reroutes, "seconds": round(time.time() - t0)}
    return {"tracks": tracks, "vias": vias, "unrouted": unrouted, "stats": stats}
