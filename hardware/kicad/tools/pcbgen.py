"""회로도 넷리스트로 PCB를 만들고 배치·배선한다. KiCad 동봉 파이썬으로 돌린다.

  "%LOCALAPPDATA%/Programs/KiCad/10.0/bin/python.exe" hardware/kicad/tools/pcbgen.py power_safety
  (--info: 부품 외곽 크기만 출력)

흐름: kicad-cli 넷리스트 → 풋프린트 배치(boards/<보드>_layout.py) → 존(접지면, 대전류) →
격자 A* 배선(router.py) → 존 채우기 → 저장 → kicad-cli DRC(회로도 일치 포함).
"""

from __future__ import annotations

import importlib
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

from sexp import find, find_all, parse  # noqa: E402
from kicli import find_cli  # noqa: E402
import router  # noqa: E402

MM = pcbnew.FromMM
OX, OY = 50.0, 50.0          # 보드 원점 오프셋 (mm)
SHARE = Path(find_cli()).parent.parent / "share" / "kicad" / "footprints"
LAYERS = {"F.Cu": pcbnew.F_Cu, "In1.Cu": pcbnew.In1_Cu, "In2.Cu": pcbnew.In2_Cu, "B.Cu": pcbnew.B_Cu}


def V(x, y):
    return pcbnew.VECTOR2I(MM(float(OX + x)), MM(float(OY + y)))


def netlist(name: str):
    out = ROOT / name / f"{name}.net"
    sch = ROOT / name / f"{name}.kicad_sch"
    subprocess.run([find_cli(), "sch", "export", "netlist", "--format", "kicadsexpr", "-o", str(out), str(sch)],
                   check=True, capture_output=True)
    t = parse(out.read_text(encoding="utf-8"))
    comps = {}
    for c in find_all(find(t, "components"), "comp"):
        ref = str(find(c, "ref")[1])
        fp = find(c, "footprint")
        ts = find(c, "tstamps")
        flds = {}
        fl = find(c, "fields")
        if fl:
            for f in find_all(fl, "field"):
                nm = str(find(f, "name")[1])
                val = str(f[2]) if len(f) > 2 and not isinstance(f[2], list) else ""
                if nm not in ("Footprint", "Datasheet", "Description", "Reference", "Value"):
                    flds[nm] = val
        comps[ref] = {"value": str(find(c, "value")[1]), "footprint": str(fp[1]) if fp else "",
                      "uuid": str(ts[1]) if ts else "", "fields": flds}
    nets = {}
    for n in find_all(find(t, "nets"), "net"):
        name_ = str(find(n, "name")[1])
        nodes = [(str(find(x, "ref")[1]), str(find(x, "pin")[1])) for x in find_all(n, "node")]
        nets[name_] = nodes
    return comps, nets


def load_fp(spec: str):
    lib, name = spec.split(":", 1)
    fp = pcbnew.FootprintLoad(str(SHARE / f"{lib}.pretty"), name)
    if fp is None:
        raise SystemExit(f"풋프린트 없음: {spec}")
    return fp


def courtyard(fp):
    cy = fp.GetCourtyard(pcbnew.F_CrtYd)
    bb = cy.BBox() if cy.OutlineCount() else fp.GetBoundingBox(False)
    return (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()),
            pcbnew.ToMM(bb.GetX() + bb.GetWidth()), pcbnew.ToMM(bb.GetY() + bb.GetHeight()))


def write_rules(name: str, L, meta, nets=None):
    """.kicad_pro 설계 규칙과 .kicad_dru 사용자 규칙."""
    pro = ROOT / name / f"{name}.kicad_pro"
    data = json.loads(pro.read_text(encoding="utf-8"))
    ds = data.setdefault("board", {}).setdefault("design_settings", {})
    ds["rules"] = {
        "min_clearance": L.CLEAR, "min_track_width": L.TRACK, "min_via_diameter": 0.6,
        "min_via_annular_width": 0.13, "min_through_hole_diameter": 0.2, "min_copper_edge_clearance": 0.5,
        "min_hole_clearance": 0.25, "min_hole_to_hole": 0.25, "min_silk_clearance": 0.0,
        "solder_mask_to_copper_clearance": 0.0, "min_microvia_diameter": 0.2, "min_microvia_drill": 0.1,
        "min_text_height": 0.8, "min_text_thickness": 0.08, "use_height_for_length_calcs": True,
        "allow_blind_buried_vias": False, "allow_microvias": False, "max_error": 0.005,
        "min_resolved_spokes": 1, "min_groove_width": 0.0,
    }
    ds.setdefault("defaults", {})
    ds["track_widths"] = [0.0]
    ds["via_dimensions"] = [{"diameter": 0.0, "drill": 0.0}]
    classes = [{"name": "Default", "clearance": L.CLEAR, "track_width": L.TRACK, "via_diameter": 0.6,
                "via_drill": 0.3, "microvia_diameter": 0.3, "microvia_drill": 0.1, "diff_pair_gap": 0.25,
                "diff_pair_width": 0.2, "diff_pair_via_gap": 0.25, "wire_width": 6, "bus_width": 12,
                "line_style": 0, "schematic_color": "rgba(0, 0, 0, 0.000)", "pcb_color": "rgba(0, 0, 0, 0.000)",
                "priority": 2147483647}]
    doms = sorted({v["domain"] for v in meta["nets"].values() if v["domain"] != "AUX"})
    pats = [("/" + n, v["domain"]) for n, v in meta["nets"].items() if v["domain"] != "AUX"]
    pats += list(getattr(L, "NETCLASS_EXTRA", []))
    if nets:
        dom_of = {"/" + n: v["domain"] for n, v in meta["nets"].items()}
        part_doms = {}
        for n, nodes in nets.items():
            if n.startswith("unconnected"):
                continue
            for ref, _pin in nodes:
                part_doms.setdefault(ref, set()).add(dom_of.get(n, "AUX"))
        seen = set()
        for n, nodes in nets.items():
            if n.startswith("unconnected") and nodes:
                ref = nodes[0][0]
                ds = part_doms.get(ref, set())
                if len(ds) == 1 and next(iter(ds)) != "AUX" and ref not in seen:
                    seen.add(ref)
                    pats.append((f"unconnected-({ref}-*", next(iter(ds))))
    for i, dom in enumerate(doms):
        c = dict(classes[0])
        c["name"] = dom
        c["priority"] = i
        classes.append(c)
    data["net_settings"] = {"classes": classes, "meta": {"version": 4},
                            "net_colors": None, "netclass_assignments": None,
                            "netclass_patterns": [{"netclass": cls, "pattern": pat} for pat, cls in pats]}
    pro.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    dru = ["(version 1)"]
    for d in doms:
        dru.append(f'(rule "iso_{d}"\n  (condition "A.NetClass == \'{d}\' && B.NetClass != \'{d}\' && A.Type != \'Pad\'")\n'
                   f'  (constraint clearance (min {L.ISO}mm)))')
    dru.append(f'(rule "iso_default"\n  (condition "A.NetClass == \'Default\' && B.NetClass != \'Default\' && B.NetClass != \'\' && A.Type != \'Pad\'")\n'
               f'  (constraint clearance (min {L.ISO}mm)))')
    widths = {}   # 넷별 최소 선폭 규칙은 두지 않는다: 소신호 핀 가지는 기본 선폭이다 (board-design.md 5절)
    for net, w in widths.items():
        dru.append(f'(rule "w_{net.strip("/")}"\n  (condition "A.Type == \'Track\' && A.NetName == \'{net}\'")\n'
                   f'  (constraint track_width (min {w}mm)))')
    (ROOT / name / f"{name}.kicad_dru").write_text("\n".join(dru) + "\n", encoding="utf-8")


def build(name: str, info: bool = False):
    L = importlib.import_module(f"boards.{name}_layout")
    meta = json.loads((ROOT / name / f"{name}.meta.json").read_text(encoding="utf-8"))
    comps, nets = netlist(name)
    pcb_path = ROOT / name / f"{name}.kicad_pcb"
    if not info:
        write_rules(name, L, meta, nets)
    if pcb_path.exists():
        pcb_path.unlink()
    board = pcbnew.NewBoard(str(pcb_path))
    board.SetCopperLayerCount(4)
    ds = board.GetDesignSettings()
    ds.m_CopperEdgeClearance = MM(0.5)

    netitems = {}
    for n in nets:
        ni = pcbnew.NETINFO_ITEM(board, n)
        board.Add(ni)
        netitems[n] = ni
    padnet = {}
    for n, nodes in nets.items():
        for ref, pin in nodes:
            padnet[(ref, pin)] = n

    fps = {}
    for ref, c in comps.items():
        if not c["footprint"]:
            continue
        fp = load_fp(c["footprint"])
        lib, fname = c["footprint"].split(":", 1)
        fp.SetFPID(pcbnew.LIB_ID(lib, fname))
        fp.SetReference(ref)
        fp.SetValue(c["value"])
        fp.SetPath(pcbnew.KIID_PATH("/" + c["uuid"]))
        fp.Reference().SetTextSize(pcbnew.VECTOR2I(MM(0.8), MM(0.8)))
        fp.Reference().SetTextThickness(MM(0.12))
        fp.Value().SetVisible(False)
        for nm, val in c["fields"].items():
            fp.SetField(nm, val)
            fld = fp.GetField(nm)
            if fld is not None:
                fld.SetVisible(False)
                fld.SetLayer(pcbnew.F_Fab)
        if meta["parts"].get(ref, {}).get("dnp"):
            fp.SetDNP(True)   # 실장 변형 (power_safety.py PHASE2_ONLY, variant.py)
        for pad in fp.Pads():
            n = padnet.get((ref, pad.GetNumber()))
            if n:
                pad.SetNet(netitems[n])
        board.Add(fp)
        fps[ref] = fp

    if info:
        for ref, fp in sorted(fps.items()):
            x0, y0, x1, y1 = courtyard(fp)
            print(f"{ref:6s} {meta['parts'].get(ref, {}).get('group', ''):6s} {x1 - x0:6.2f} x {y1 - y0:6.2f}  "
                  f"org→cy ({x0:+.2f},{y0:+.2f})  {comps[ref]['footprint']}")
        return

    # ---------------- 배치
    placed = {}
    for ref, (x, y, rot) in L.FIXED.items():
        fp = fps[ref]
        fp.SetOrientationDegrees(rot)
        fp.SetPosition(V(x, y))
        placed[ref] = True
    by_group = {}
    override = getattr(L, "PART_GROUP", {})
    for ref, p in meta["parts"].items():
        if ref in fps and ref not in placed:
            by_group.setdefault(override.get(ref, p["group"]), []).append(ref)
    occupied = []
    for ref in placed:
        occupied.append(_cy_abs(fps[ref]))
    # 대전류 존 사각형(F/B 금지 영역)에는 자동 배치하지 않는다
    for rect, lys, _n in getattr(L, "KEEPOUTS", []):
        if "F.Cu" in lys:
            occupied.append(tuple(rect))
    for g, refs in by_group.items():
        if g not in L.GROUPS:
            raise SystemExit(f"그룹 {g} 배치 영역 없음: {refs}")
        rects = L.GROUPS[g] if isinstance(L.GROUPS[g], list) else [L.GROUPS[g]]
        _pack(fps, refs, rects, occupied, L.GAP, g)

    # ---------------- 외곽, 고정 구멍
    W, H = L.SIZE
    pts = [(0, 0), (W, 0), (W, H), (0, H)]
    for i in range(4):
        seg = pcbnew.PCB_SHAPE(board)
        seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
        seg.SetStart(V(*pts[i]))
        seg.SetEnd(V(*pts[(i + 1) % 4]))
        seg.SetLayer(pcbnew.Edge_Cuts)
        seg.SetWidth(MM(0.1))
        board.Add(seg)
    for item in L.SILK_TEXT:
        txt, (x, y), size = item[:3]
        back = len(item) > 3 and item[3] == "B"     # 뒷면 실크 (앞면에 자리가 없을 때, 2026-11-24)
        t = pcbnew.PCB_TEXT(board)
        t.SetText(txt)
        t.SetPosition(V(x, y))
        t.SetLayer(pcbnew.B_SilkS if back else pcbnew.F_SilkS)
        if back:
            t.SetMirrored(True)
        t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
        t.SetTextThickness(MM(size * 0.15))
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
        board.Add(t)

    if os.environ.get("PLACE_ONLY"):
        pcbnew.SaveBoard(str(pcb_path), board)
        print("배치만 완료")
        return
    # ---------------- 배선
    pads = []
    for ref, fp in fps.items():
        for pad in fp.Pads():
            pads.append(_pad_shape(ref, pad))
        for z in fp.Zones():
            if not z.GetIsRuleArea():
                continue
            bb = z.GetBoundingBox()
            x0, y0 = pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY
            w_, h_ = pcbnew.ToMM(bb.GetWidth()), pcbnew.ToMM(bb.GetHeight())
            lys = [ln for ln, lid in LAYERS.items() if z.IsOnLayer(lid)]
            pads.append({"ref": ref, "num": "keepout", "net": None, "layers": lys, "tht": False,
                         "shape": ("rect", x0 + w_ / 2, y0 + h_ / 2, w_ / 2, h_ / 2, 0.0),
                         "x": x0 + w_ / 2, "y": y0 + h_ / 2})
    nets_meta = {("/" + k): v for k, v in meta["nets"].items()}
    result = router.route(L, pads, nets, nets_meta, origin=(OX, OY))

    for (n, layer, x1, y1, x2, y2, w) in result["tracks"]:
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(V(x1, y1))
        t.SetEnd(V(x2, y2))
        t.SetWidth(MM(float(w)))
        t.SetLayer(LAYERS[layer])
        t.SetNet(netitems[n])
        board.Add(t)
    for (n, x, y, d, drill) in result["vias"]:
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(V(x, y))
        v.SetWidth(MM(float(d)))
        v.SetDrill(MM(float(drill)))
        v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        v.SetNet(netitems[n])
        board.Add(v)

    # ---------------- 존
    for (n, layer, rect, prio, full) in L.ZONES:
        z = pcbnew.ZONE(board)
        z.SetLayer(LAYERS[layer])
        z.SetNet(netitems[n])
        x0, y0, x1, y1 = rect
        ol = z.Outline()
        ol.NewOutline()
        for (x, y) in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]:
            ol.Append(MM(OX + x), MM(OY + y))
        z.SetAssignedPriority(prio)
        z.SetLocalClearance(MM(L.CLEAR + 0.05))
        z.SetMinThickness(MM(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL if full else pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(MM(0.3))
        z.SetThermalReliefSpokeWidth(MM(0.5))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        board.Add(z)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(str(pcb_path), board)
    (ROOT / name / "review").mkdir(exist_ok=True)
    subprocess.run([find_cli(), "pcb", "drc", "--refill-zones", "--save-board", "--format", "json",
                    "--output", str(ROOT / name / "review" / "drc_refill.json"), str(pcb_path)], capture_output=True)
    rep = ROOT / name / "review"
    rep.mkdir(exist_ok=True)
    (rep / "route.json").write_text(json.dumps({"unrouted": result["unrouted"], "stats": result["stats"]},
                                               ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{name}: 트랙 {len(result['tracks'])}, 비아 {len(result['vias'])}, 미배선 연결 {len(result['unrouted'])}")
    # 실크 글자 자리 고르기 (2026-11-24): 구리는 건드리지 않고 참조 글자만 옮기거나 숨긴다
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import silkfix
    silkfix.main(name)
    for u in result["unrouted"][:30]:
        print("  미배선:", u)


def _cy_abs(fp):
    bb = fp.GetCourtyard(pcbnew.F_CrtYd)
    b = bb.BBox() if bb.OutlineCount() else fp.GetBoundingBox(False)
    return (pcbnew.ToMM(b.GetX()) - OX, pcbnew.ToMM(b.GetY()) - OY,
            pcbnew.ToMM(b.GetX() + b.GetWidth()) - OX, pcbnew.ToMM(b.GetY() + b.GetHeight()) - OY)


def _overlap(a, b, gap):
    return not (a[2] + gap <= b[0] or b[2] + gap <= a[0] or a[3] + gap <= b[1] or b[3] + gap <= a[1])


def _pack(fps, refs, rects, occupied, gap, g):
    """영역 안에서 정의 순서대로 줄 단위 배치. 고정 부품과 겹치면 건너뛴다."""
    ri = 0
    x0, y0, x1, y1 = rects[ri]
    cx, cy, row_h = x0, y0, 0.0
    for ref in refs:
        fp = fps[ref]
        fp.SetOrientationDegrees(0)
        fp.SetPosition(V(0, 0))
        bx0, by0, bx1, by1 = _cy_abs(fp)
        w, h = bx1 - bx0, by1 - by0
        while True:
            if cx + w > x1 + 1e-6:
                cx = x0
                cy += row_h + gap
                row_h = 0.0
            if cy + h > y1 + 1e-6:
                ri += 1
                if ri >= len(rects):
                    raise SystemExit(f"그룹 {g} 영역 부족: {ref} ({w:.1f}x{h:.1f})")
                x0, y0, x1, y1 = rects[ri]
                cx, cy, row_h = x0, y0, 0.0
                continue
            cand = (cx, cy, cx + w, cy + h)
            hit = [o for o in occupied if _overlap(cand, o, gap)]
            if hit:
                cx = max(o[2] for o in hit) + gap
                continue
            break
        px, py = router.snap(cx - bx0), router.snap(cy - by0)
        fp.SetPosition(V(px, py))
        occupied.append(_cy_abs(fp))
        cx += w + gap
        row_h = max(row_h, h)


def _pad_shape(ref, pad):
    pos = pad.GetPosition()
    x, y = pcbnew.ToMM(pos.x) - OX, pcbnew.ToMM(pos.y) - OY
    layers = [ln for ln, lid in LAYERS.items() if pad.IsOnLayer(lid)]
    if pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
        layers = list(LAYERS)
    shape = pad.GetShape(pcbnew.F_Cu)
    size = pad.GetSize(pcbnew.F_Cu)
    sx, sy = pcbnew.ToMM(size.x), pcbnew.ToMM(size.y)
    ang = pad.GetOrientation().AsDegrees()
    drill = pcbnew.ToMM(pad.GetDrillSize().x) if pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) else 0.0
    if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH and (sx <= drill + 1e-6):
        sx = sy = drill
    if shape == pcbnew.PAD_SHAPE_CIRCLE:
        kind = ("circle", x, y, sx / 2)
    elif shape == pcbnew.PAD_SHAPE_OVAL:
        kind = ("oval", x, y, sx / 2, sy / 2, ang)
    elif shape in (pcbnew.PAD_SHAPE_RECT, pcbnew.PAD_SHAPE_ROUNDRECT, pcbnew.PAD_SHAPE_TRAPEZOID,
                   pcbnew.PAD_SHAPE_CHAMFERED_RECT):
        kind = ("rect", x, y, sx / 2, sy / 2, ang)
    else:
        bb = pad.GetBoundingBox()
        bx, by = pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY
        bw, bh = pcbnew.ToMM(bb.GetWidth()), pcbnew.ToMM(bb.GetHeight())
        kind = ("rect", bx + bw / 2, by + bh / 2, bw / 2, bh / 2, 0.0)
    net = pad.GetNetname() or None
    if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
        net = None
    return {"ref": ref, "num": pad.GetNumber(), "net": net, "layers": layers, "shape": kind,
            "tht": pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH, "x": x, "y": y}


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    for nm in args:
        build(nm, info="--info" in sys.argv)
