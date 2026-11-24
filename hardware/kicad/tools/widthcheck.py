"""대전류 넷 선폭 확인 (KiCad 동봉 파이썬).

넷 정의에 선폭이 있는 넷마다, 큰 패드(THT 또는 짧은 변 1 mm 이상)에 그 폭 트랙이 닿거나 같은 넷 존이 덮는지 본다.
결과를 <보드>/review/width.json 과 표준 출력에 낸다.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pcbnew

ROOT = Path(__file__).resolve().parent.parent


def main(name: str) -> int:
    meta = json.loads((ROOT / name / f"{name}.meta.json").read_text(encoding="utf-8"))
    b = pcbnew.LoadBoard(str(ROOT / name / f"{name}.kicad_pcb"))
    want = {"/" + n: v["width"] for n, v in meta["nets"].items() if v.get("width")}
    zones = {}
    for z in b.Zones():
        zones.setdefault(z.GetNetname(), []).append(z)
    tracks = {}
    for t in b.GetTracks():
        if t.GetClass() == "PCB_TRACK":
            tracks.setdefault(t.GetNetname(), []).append(t)
    rows, bad = [], 0
    for net, w in sorted(want.items()):
        wmm = pcbnew.FromMM(w)
        for fp in b.GetFootprints():
            for p in fp.Pads():
                if p.GetNetname() != net:
                    continue
                s = p.GetSize(pcbnew.F_Cu)
                big = p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH or min(s.x, s.y) >= pcbnew.FromMM(1.0)
                if not big:
                    continue
                full = [t for t in tracks.get(net, []) if t.GetWidth() >= wmm - 1
                        and (p.HitTest(t.GetStart()) or p.HitTest(t.GetEnd()))]
                inzone = any(z.HitTestFilledArea(lay, p.GetPosition()) for z in zones.get(net, [])
                             for lay in (pcbnew.F_Cu, pcbnew.B_Cu) if z.IsOnLayer(lay))
                ok = bool(full) or inzone
                bad += not ok
                rows.append({"net": net, "pad": f"{fp.GetReference()}.{p.GetNumber()}", "width_mm": w,
                             "full_width_tracks": len(full), "zone": inzone, "ok": ok})
    (ROOT / name / "review").mkdir(exist_ok=True)
    (ROOT / name / "review" / "width.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{name}: 큰 패드 {len(rows)}개 중 넷 선폭 트랙·존 연결 없음 {bad}개")
    for r in rows:
        if not r["ok"]:
            print("  ", r)
    return bad


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.exit(1 if sum(main(n) for n in sys.argv[1:]) else 0)
