"""KiCad 심볼 라이브러리에서 심볼을 꺼내 회로도에 넣을 수 있게 펼친다."""

from __future__ import annotations

import copy
import glob
import os
from functools import lru_cache
from pathlib import Path

from sexp import QStr, find, find_all, parse

HERE = Path(__file__).resolve().parent
PROJECT_LIB = HERE.parent / "lib" / "orchard.kicad_sym"


def kicad_share() -> Path:
    env = os.environ.get("KICAD_SHARE")
    if env:
        return Path(env)
    for pat in (r"%LOCALAPPDATA%\Programs\KiCad\*\share\kicad", r"C:\Program Files\KiCad\*\share\kicad"):
        hits = sorted(glob.glob(os.path.expandvars(pat)))
        if hits:
            return Path(hits[-1])
    raise SystemExit("KiCad share 폴더를 찾지 못했다")


@lru_cache(maxsize=None)
def load_lib(lib: str):
    if lib == "orchard":
        path = PROJECT_LIB
    else:
        path = kicad_share() / "symbols" / f"{lib}.kicad_sym"
    tree = parse(path.read_text(encoding="utf-8"))
    return {s[1]: s for s in find_all(tree, "symbol")}


def get_symbol(lib_id: str):
    """extends를 풀어 독립 심볼을 돌려준다. 이름은 lib_id 전체."""
    lib, name = lib_id.split(":", 1)
    syms = load_lib(lib)
    sym = copy.deepcopy(syms[name])
    ext = find(sym, "extends")
    if ext:
        parent = copy.deepcopy(syms[ext[1]])
        pname = parent[1]
        # 자식 속성으로 부모 속성을 덮는다
        child_props = {p[1]: p for p in find_all(sym, "property")}
        out = [x for x in parent if not (isinstance(x, list) and x and x[0] == "property")]
        props = [child_props.get(p[1], p) for p in find_all(parent, "property")]
        props += [p for k, p in child_props.items() if k not in {q[1] for q in props}]
        # 단위 이름 바꾸기
        fixed = []
        for x in out:
            if isinstance(x, list) and x and x[0] == "symbol" and isinstance(x[1], str) and x[1].startswith(pname + "_"):
                x = copy.deepcopy(x)
                x[1] = QStr(name + x[1][len(pname):])
            fixed.append(x)
        insert_at = 2
        sym = fixed[:insert_at] + props + fixed[insert_at:]
        sym = [x for x in sym if not (isinstance(x, list) and x and x[0] == "extends")]
    sym[1] = QStr(lib_id)
    return sym


def pins(sym):
    """[(unit, number, name, etype, x, y, angle, length, hidden)]"""
    out = []
    base = sym[1].split(":", 1)[1]
    for sub in find_all(sym, "symbol"):
        tag = str(sub[1])
        suffix = tag[len(tag.rsplit("_", 2)[0]):] if "_" in tag else ""
        try:
            unit = int(tag.rsplit("_", 2)[-2])
        except ValueError:
            unit = 0
        for p in find_all(sub, "pin"):
            at = find(p, "at")
            name = find(p, "name")[1]
            num = find(p, "number")[1]
            length = float(find(p, "length")[1])
            hidden = "hide" in p or any(isinstance(x, list) and x[:2] == ["hide", "yes"] for x in p)
            out.append((unit, str(num), str(name), p[1], float(at[1]), float(at[2]),
                        float(at[3]) if len(at) > 3 else 0.0, length, hidden))
    return out


def units(sym) -> list[int]:
    u = sorted({p[0] for p in pins(sym)} - {0})
    return u or [1]


def bbox(sym):
    """핀 끝과 사각형으로 대략의 외곽 (x0, y0, x1, y1), 심볼 좌표 (y 위)."""
    xs, ys = [0.0], [0.0]
    for p in pins(sym):
        xs.append(p[4]); ys.append(p[5])
    for sub in find_all(sym, "symbol"):
        for r in find_all(sub, "rectangle"):
            s, e = find(r, "start"), find(r, "end")
            xs += [float(s[1]), float(e[1])]; ys += [float(s[2]), float(e[2])]
    return min(xs), min(ys), max(xs), max(ys)


if __name__ == "__main__":
    import sys
    for lid in sys.argv[1:]:
        s = get_symbol(lid)
        fp = [p for p in find_all(s, "property") if p[1] == "Footprint"]
        print(lid, "units", units(s), "fp", fp[0][2] if fp else None)
        for p in sorted(pins(s), key=lambda t: (t[0], t[1].zfill(4))):
            print("  ", p[0], p[1], p[2], p[3], p[4], p[5], p[6], "hidden" if p[8] else "")
