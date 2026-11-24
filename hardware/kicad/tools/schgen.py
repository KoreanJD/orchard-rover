"""보드 정의(파이썬)에서 KiCad 회로도(.kicad_sch)를 만든다.

연결은 선 대신 핀 끝마다 같은 이름의 라벨을 붙여 만든다. 쓰지 않는 핀에는 no_connect를 붙인다.
모든 핀이 정의에 있어야 하며 빠지면 예외를 낸다(빠진 연결을 숨기지 않기 위해).
"""

from __future__ import annotations

import json
import math
import uuid as _uuid
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

from libsym import bbox, get_symbol, pins, units
from sexp import QStr, dumps, find, find_all

GRID = 1.27
NS = _uuid.UUID("6f1c2a52-6d1e-4a8e-9f55-0b7d6c1e0a11")


def uid(*key) -> str:
    """같은 입력이면 같은 UUID (재생성 시 diff를 줄인다)."""
    return str(_uuid.uuid5(NS, "/".join(str(k) for k in key)))


def snap(v: float, g: float = 2.54) -> float:
    return round(v / g) * g


@dataclass
class Part:
    ref: str
    lib: str
    value: str
    footprint: str
    nets: dict            # 핀 번호 -> 넷 이름 또는 None(무연결)
    group: str
    fields: dict = field(default_factory=dict)
    in_bom: bool = True
    on_board: bool = True
    dnp: bool = False      # 실장 안 함 (변형). 보드 정의가 단계별로 정한다 (power_safety.py PHASE2_ONLY)


@dataclass
class Net:
    name: str
    domain: str = "AUX"
    width: float = 0.0     # PCB 선폭 mm (0이면 넷클래스 기본)
    current: float = 0.0   # 설계 최대 전류 A (선폭 계산 근거)
    cls: str = ""


class Board:
    def __init__(self, name: str, title: str, rev: str = "0.1"):
        self.name = name
        self.title = title
        self.rev = rev
        self.parts: list[Part] = []
        self.netinfo: dict[str, Net] = {}
        self.groups: list[tuple[str, str]] = []   # (key, 제목)
        self.notes: list[tuple[str, str]] = []    # (group, 문장)
        self._count = defaultdict(int)
        self._flagno = 1

    # ---- 정의 도우미
    def group(self, key: str, title: str):
        self.groups.append((key, title))
        self._g = key

    def note(self, text: str):
        self.notes.append((self._g, text))

    def net(self, name: str, domain: str = "AUX", width: float = 0.0, current: float = 0.0, cls: str = ""):
        self.netinfo[name] = Net(name, domain, width, current, cls)
        return name

    def next_ref(self, prefix: str) -> str:
        self._count[prefix] += 1
        ref = f"{prefix}{self._count[prefix]}"
        while any(p.ref == ref for p in self.parts):
            self._count[prefix] += 1
            ref = f"{prefix}{self._count[prefix]}"
        return ref

    def add(self, ref, lib, value, footprint, nets, **fields) -> str:
        if ref.endswith("?"):
            ref = self.next_ref(ref[:-1])
        if any(p.ref == ref for p in self.parts):
            raise ValueError(f"중복 참조 {ref}")
        nets = {str(k): v for k, v in nets.items()}
        in_bom = fields.pop("in_bom", True)
        self.parts.append(Part(ref, lib, value, footprint, nets, self._g,
                               {k: str(v) for k, v in fields.items() if v is not None}, in_bom=in_bom))
        return ref

    # 자주 쓰는 2단자 부품
    def R(self, value, a, b, fp="Resistor_SMD:R_0603_1608Metric", ref="R?", **f):
        f.setdefault("Pmax", None)
        return self.add(ref, "Device:R", value, fp, {1: a, 2: b}, **f)

    def C(self, value, a, b, v="50V", vmax=None, fp="Capacitor_SMD:C_0603_1608Metric", ref="C?", **f):
        return self.add(ref, "Device:C", value, fp, {1: a, 2: b}, Vrated=v, Vmax=vmax, **f)

    def CP(self, value, pos, neg, v, vmax, fp, ref="C?", **f):
        return self.add(ref, "Device:C_Polarized", value, fp, {1: pos, 2: neg}, Vrated=v, Vmax=vmax, **f)

    # ---- 검사
    def connectivity(self):
        """넷 -> [(ref, pin, etype)]"""
        nets = defaultdict(list)
        for p in self.parts:
            sym = get_symbol(p.lib)
            for (u, num, name, et, x, y, a, ln, hidden) in pins(sym):
                n = p.nets.get(num)
                if n:
                    nets[n].append((p.ref, num, et))
        return nets

    def check(self):
        problems = []
        for p in self.parts:
            sym = get_symbol(p.lib)
            plist = pins(sym)
            nums = {q[1] for q in plist}
            for k in p.nets:
                if k not in nums:
                    problems.append(f"{p.ref}: 핀 {k} 없음 ({p.lib})")
            for (u, num, name, et, x, y, a, ln, hidden) in plist:
                if et == "no_connect":
                    continue
                if num not in p.nets and not _stacked(plist, num):
                    problems.append(f"{p.ref}: 핀 {num} ({name}) 정의 없음")
        for n, members in self.connectivity().items():
            refs = {m[0] for m in members}
            if len(members) < 2:
                problems.append(f"넷 {n}: 핀 하나뿐 ({members})")
        if problems:
            raise SystemExit("보드 정의 오류:\n  " + "\n  ".join(problems))


def _stacked(plist, num):
    """숨은 핀이 다른 보이는 핀과 같은 자리에 있으면 그 핀으로 연결된다."""
    me = [q for q in plist if q[1] == num][0]
    if not me[8]:
        return False
    return any(q[1] != num and not q[8] and (q[4], q[5]) == (me[4], me[5]) for q in plist)


# ---------------------------------------------------------------- 회로도 쓰기

def _prop(name, value, x, y, hide=False, size=1.27, angle=0):
    node = ["property", QStr(name), QStr(value), ["at", x, y, angle]]
    if hide:
        node.append(["hide", "yes"])
    node.append(["effects", ["font", ["size", size, size]]])
    return node


LABEL_ANGLE = {0.0: 180, 180.0: 0, 90.0: 270, 270.0: 90}
JUSTIFY = {0: ["justify", "left", "bottom"], 180: ["justify", "right", "bottom"],
           90: ["justify", "left", "bottom"], 270: ["justify", "right", "bottom"]}


def _label(text, x, y, angle):
    return ["label", QStr(text), ["at", x, y, angle],
            ["effects", ["font", ["size", 1.27, 1.27]], JUSTIFY[angle]],
            ["uuid", QStr(uid("label", text, x, y))]]


def _text(text, x, y, size=2.54):
    return ["text", QStr(text), ["exclude_from_sim", "no"], ["at", x, y, 0],
            ["effects", ["font", ["size", size, size], ["bold", "yes"]], ["justify", "left", "bottom"]],
            ["uuid", QStr(uid("text", text, x, y))]]


def write_schematic(board: Board, out: Path):
    board.check()
    root = uid(board.name, "root")
    lib_syms = {}
    nodes = []
    pin_types = defaultdict(list)       # net -> etypes
    net_anchor = {}

    # 배치 단위 목록 (부품, 단위)
    items = []
    for p in board.parts:
        sym = get_symbol(p.lib)
        lib_syms[p.lib] = sym
        for u in units(sym):
            items.append((p, u, sym))

    # 넷마다 전원 플래그 필요 여부를 미리 본다
    for p in board.parts:
        for (u, num, name, et, *_r) in pins(lib_syms[p.lib]):
            n = p.nets.get(num)
            if n:
                pin_types[n].append(et)
    flags = [n for n, ts in pin_types.items() if "power_in" in ts and "power_out" not in ts]
    flag_sym = get_symbol("power:PWR_FLAG")
    lib_syms["power:PWR_FLAG"] = flag_sym

    # 그룹별 배치
    group_titles = dict(board.groups)
    order = [g for g, _ in board.groups] + ["_flags"]
    group_titles["_flags"] = "PWR_FLAG (ERC 전원 구동 표시, 실물 없음)"
    by_group = defaultdict(list)
    for it in items:
        by_group[it[0].group].append(it)
    for n in flags:
        by_group["_flags"].append((None, n, flag_sym))

    GROUP_W = 330.0
    col_x, col_y, col_h_max = 20.0, 30.0, 0.0
    PAGE_H = 760.0
    max_x = 0.0
    max_y = 0.0
    for g in order:
        its = by_group.get(g, [])
        if not its:
            continue
        # 그룹 크기를 먼저 계산
        cells = []
        for it in its:
            p, u, sym = it
            x0, y0, x1, y1 = bbox(sym)
            if p is None:
                lab = len(u) * 1.0 + 4
            else:
                plist = [q for q in pins(sym) if q[0] in (0, u)]
                lab = max([len(str(p.nets.get(q[1]) or "")) for q in plist] + [2]) * 1.05 + 4
            w = (x1 - x0) + 2 * lab + 6
            h = (y1 - y0) + 2 * lab * 0 + 14
            cells.append((it, w, h, x0, y0, x1, y1, lab))
        # 줄 바꿈 배치
        rows, row, rw = [], [], 0.0
        for c in cells:
            if row and rw + c[1] > GROUP_W:
                rows.append(row); row, rw = [], 0.0
            row.append(c); rw += c[1]
        if row:
            rows.append(row)
        gh = 12 + sum(max(c[2] for c in r) for r in rows)
        if col_y + gh > PAGE_H and col_y > 30.0:
            col_x += GROUP_W + 20
            col_y = 30.0
        nodes.append(_text(group_titles.get(g, g), snap(col_x, GRID), snap(col_y, GRID), 3.0))
        for gn in [t for (gg, t) in board.notes if gg == g]:
            pass
        y = col_y + 12
        for r in rows:
            rh = max(c[2] for c in r)
            x = col_x
            for (it, w, h, x0, y0, x1, y1, lab) in r:
                ox = snap(x + lab - x0 + 3)
                oy = snap(y + y1 + 6)
                if it[0] is None:
                    nodes.append(_flag_instance(board, it[1], ox, oy, root))
                    nodes.append(_label(it[1], ox, oy, 270))
                else:
                    nodes += _instance(board, it[0], it[1], it[2], ox, oy, root, x0, y0, x1, y1)
                x += w
                max_x = max(max_x, x)
            y += rh
        # 메모
        notes = [t for (gg, t) in board.notes if gg == g]
        for i, t in enumerate(notes):
            nodes.append(["text", QStr(t), ["exclude_from_sim", "no"], ["at", snap(col_x, GRID), snap(y + 3 + 4 * i, GRID), 0],
                          ["effects", ["font", ["size", 1.6, 1.6]], ["justify", "left", "bottom"]],
                          ["uuid", QStr(uid("note", g, i))]])
        y += 4 * len(notes) + 4
        col_y = y + 10
        max_y = max(max_y, col_y)
    W = math.ceil((max(max_x, col_x + GROUP_W) + 30) / 10) * 10
    H = math.ceil((max(max_y, PAGE_H) + 30) / 10) * 10

    sch = ["kicad_sch", ["version", "20250610"], ["generator", QStr("orchard_schgen")],
           ["generator_version", QStr("10.0")], ["uuid", QStr(root)],
           ["paper", QStr("User"), W, H],
           ["title_block", ["title", QStr(board.title)], ["date", QStr("2026-11-07")],
            ["rev", QStr(board.rev)], ["company", QStr("orchard-rover")],
            ["comment", 1, QStr("자동 생성: hardware/kicad/tools/build.py. 직접 고치지 말고 정의를 고친다")],
            ["comment", 2, QStr("부품 정격과 품번은 잠정. 데이터시트 대조 전")]],
           ["lib_symbols"] + list(lib_syms.values())]
    sch += nodes
    sch.append(["sheet_instances", ["path", QStr("/"), ["page", QStr("1")]]])
    sch.append(["embedded_fonts", "no"])
    out.write_text(dumps(sch) + "\n", encoding="utf-8")
    return flags


def _instance(board, p: Part, u: int, sym, ox, oy, root, x0, y0, x1, y1):
    out = []
    node = ["symbol", ["lib_id", QStr(p.lib)], ["at", ox, oy, 0], ["unit", u],
            ["exclude_from_sim", "no"], ["in_bom", "yes" if p.in_bom else "no"],
            ["on_board", "yes" if p.on_board else "no"], ["dnp", "yes" if p.dnp else "no"],
            ["uuid", QStr(uid(board.name, p.ref, u))]]
    node.append(_prop("Reference", p.ref, ox, snap(oy - y1 - 2.54, GRID)))
    node.append(_prop("Value", p.value, ox, snap(oy - y0 + 2.54, GRID)))
    node.append(_prop("Footprint", p.footprint, ox, oy, hide=True))
    node.append(_prop("Datasheet", "", ox, oy, hide=True))
    node.append(_prop("Description", "", ox, oy, hide=True))
    for k, v in p.fields.items():
        node.append(_prop(k, v, ox, oy, hide=True))
    plist = [q for q in pins(sym) if q[0] in (0, u)]
    for q in plist:
        node.append(["pin", QStr(q[1]), ["uuid", QStr(uid(board.name, p.ref, "pin", q[1]))]])
    node.append(["instances", ["project", QStr(board.name),
                               ["path", QStr("/" + root), ["reference", QStr(p.ref)], ["unit", u]]]])
    out.append(node)
    for (pu, num, name, et, x, y, a, ln, hidden) in plist:
        if hidden and (et == "no_connect" or _stacked(plist, num)):
            continue
        X, Y = round(ox + x, 4), round(oy - y, 4)
        n = p.nets.get(num)
        if n:
            out.append(_label(n, X, Y, LABEL_ANGLE[a % 360]))
        else:
            out.append(["no_connect", ["at", X, Y], ["uuid", QStr(uid(board.name, p.ref, "nc", num))]])
    return out


def _flag_instance(board, net, ox, oy, root):
    ref = f"#FLG{board._flagno:03d}"
    board._flagno += 1
    node = ["symbol", ["lib_id", QStr("power:PWR_FLAG")], ["at", ox, oy, 0], ["unit", 1],
            ["exclude_from_sim", "no"], ["in_bom", "yes"], ["on_board", "yes"], ["dnp", "no"],
            ["uuid", QStr(uid(board.name, "flag", net))],
            _prop("Reference", ref, ox, snap(oy - 6.35, GRID), hide=True),
            _prop("Value", "PWR_FLAG", ox, snap(oy - 3.81, GRID)),
            _prop("Footprint", "", ox, oy, hide=True),
            _prop("Datasheet", "", ox, oy, hide=True),
            ["pin", QStr("1"), ["uuid", QStr(uid(board.name, "flag", net, "pin"))]],
            ["instances", ["project", QStr(board.name),
                           ["path", QStr("/" + root), ["reference", QStr(ref)], ["unit", 1]]]]]
    return node


def export_meta(board: Board, out: Path):
    """PCB 생성기가 쓰는 넷 속성(도메인, 선폭, 전류)과 부품 배치 그룹."""
    meta = {
        "nets": {n: vars(v) for n, v in board.netinfo.items()},
        "parts": {p.ref: {"group": p.group, "fields": p.fields, "value": p.value, "dnp": p.dnp} for p in board.parts},
    }
    out.write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
