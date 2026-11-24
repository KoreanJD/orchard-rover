"""실크 글자 자리 고르기 (2026-11-24). 배선이 끝난 보드에서 참조 글자와 보드 글자만 옮긴다 (구리는 그대로).

KiCad 의 python 으로 실행한다:
    "%LOCALAPPDATA%/Programs/KiCad/10.0/bin/python.exe" hardware/kicad/tools/silkfix.py mcu_can

참조 글자마다 지금 자리가 다른 실크 (부품 외곽선, 이미 놓은 글자), 노출 구리 (패드·비아), 보드 가장자리와 겹치는지
본다. 겹치면 부품 몸체 둘레 (위, 아래, 왼쪽, 오른쪽, 네 모서리, 0°·90°) 에서 처음으로 빈 자리를 고르고, 없으면
숨긴다 (글자를 줄이면 보드 최소 높이 0.8 mm 위반. 조립도는 F.Fab 의 값·참조를 쓴다). 보드 글자 (PCB_TEXT) 는
원래 자리에서 1~30 mm 밀어 본다 (옮긴 자리를 출력, 보드 레이아웃 SILK_TEXT 에 반영). 결과를 저장하고 옮김·줄임·숨김 수를 출력한다. DRC 는 kicad_review 로 다시 돌린다.
"""
import sys
from pathlib import Path

import pcbnew

MM = 1_000_000
GAP = int(0.15 * MM)        # 실크끼리·실크와 구리 사이 여유
EDGE = int(0.5 * MM)        # 보드 가장자리 안쪽 여유


def rect(bb, grow=0):
    return (bb.GetLeft() - grow, bb.GetTop() - grow, bb.GetRight() + grow, bb.GetBottom() + grow)


def hit(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def inside(a, outer):
    return a[0] >= outer[0] and a[1] >= outer[1] and a[2] <= outer[2] and a[3] <= outer[3]


def body_rect(fp):
    rs = [rect(p.GetBoundingBox()) for p in fp.Pads()]
    rs += [rect(g.GetBoundingBox()) for g in fp.GraphicalItems() if g.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS)]
    if not rs:
        return rect(fp.GetBoundingBox(False))
    return (min(r[0] for r in rs), min(r[1] for r in rs), max(r[2] for r in rs), max(r[3] for r in rs))


def main(board: str) -> None:
    path = Path(__file__).resolve().parents[1] / board / f"{board}.kicad_pcb"
    b = pcbnew.LoadBoard(str(path))
    e = rect(b.GetBoardEdgesBoundingBox())
    edge = (e[0] + EDGE, e[1] + EDGE, e[2] - EDGE, e[3] - EDGE)
    fixed = []                                  # (rect, owner) : 실크 그림·구리
    for fp in b.GetFootprints():
        for p in fp.Pads():
            fixed.append((rect(p.GetBoundingBox(), GAP), fp.GetReference()))
        for g in fp.GraphicalItems():
            if g.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS) and not isinstance(g, pcbnew.PCB_TEXT):
                fixed.append((rect(g.GetBoundingBox(), GAP), fp.GetReference()))
    for t in b.GetTracks():
        if isinstance(t, pcbnew.PCB_VIA):
            fixed.append((rect(t.GetBoundingBox(), GAP), None))
    for d in b.GetDrawings():
        if d.GetLayer() == pcbnew.F_SilkS and not isinstance(d, pcbnew.PCB_TEXT):
            fixed.append((rect(d.GetBoundingBox(), GAP), None))
    placed = []                                 # 이미 놓은 글자

    def free(r, own=None):
        if not inside(r, edge):
            return False
        return not any(hit(r, f) for f, _ in fixed) and not any(hit(r, p) for p in placed)

    moved = shrunk = hidden = kept = 0
    # 보드 글자 먼저 (자리가 정해진 표시), 그다음 참조 글자를 큰 부품부터
    texts = [d for d in b.GetDrawings() if isinstance(d, pcbnew.PCB_TEXT) and d.GetLayer() == pcbnew.F_SilkS]
    for t in texts:
        p0 = t.GetPosition()
        done = False
        for dist in range(0, 31):                # 0~30 mm
            for dx, dy in ((0, 0), (0, -1), (0, 1), (-1, 0), (1, 0)) if dist else ((0, 0),):
                t.SetPosition(pcbnew.VECTOR2I(p0.x + dx * dist * MM, p0.y + dy * dist * MM))
                r = rect(t.GetBoundingBox())
                if free(r):
                    placed.append(r)
                    done = True
                    moved += dist > 0
                    if dist:
                        q = t.GetPosition()
                        print(f"  글자 '{t.GetText()}' → ({q.x / MM:.1f}, {q.y / MM:.1f}) mm: 보드 레이아웃 SILK_TEXT 에도 반영할 것")
                    kept += dist == 0
                    break
            if done:
                break
        if not done:
            t.SetPosition(p0)
            placed.append(rect(t.GetBoundingBox()))
    fps = sorted(b.GetFootprints(), key=lambda f: -(lambda r: (r[2] - r[0]) * (r[3] - r[1]))(body_rect(f)))
    for fp in fps:
        ref = fp.Reference()
        if not ref.IsVisible() or ref.GetLayer() not in (pcbnew.F_SilkS, pcbnew.B_SilkS):
            continue
        r = rect(ref.GetBoundingBox())
        if free(r):
            placed.append(r)
            kept += 1
            continue
        h0, w0 = ref.GetTextHeight(), ref.GetTextWidth()
        th0 = ref.GetTextThickness()
        a0, p0 = ref.GetTextAngleDegrees(), ref.GetPosition()
        bx = body_rect(fp)
        cx, cy = (bx[0] + bx[2]) // 2, (bx[1] + bx[3]) // 2
        done = False
        for scale in (1.0,):                     # 줄이면 최소 글자 높이 0.8 mm 위반 → 줄이지 않음
            ref.SetTextHeight(int(h0 * scale))
            ref.SetTextWidth(int(w0 * scale))
            ref.SetTextThickness(max(int(th0 * scale), int(0.1 * MM)))
            for ang in (0.0, 90.0):
                ref.SetTextAngleDegrees(ang)
                ref.SetPosition(pcbnew.VECTOR2I(cx, cy))
                tr = rect(ref.GetBoundingBox())
                hw, hh = (tr[2] - tr[0]) // 2, (tr[3] - tr[1]) // 2
                s = GAP + int(0.05 * MM)
                cands = [(cx, bx[1] - hh - s), (cx, bx[3] + hh + s), (bx[0] - hw - s, cy), (bx[2] + hw + s, cy),
                         (bx[0] - hw - s, bx[1] - hh - s), (bx[2] + hw + s, bx[1] - hh - s),
                         (bx[0] - hw - s, bx[3] + hh + s), (bx[2] + hw + s, bx[3] + hh + s)]
                for x, y in cands:
                    ref.SetPosition(pcbnew.VECTOR2I(x, y))
                    r = rect(ref.GetBoundingBox())
                    if free(r):
                        placed.append(r)
                        done = True
                        break
                if done:
                    break
            if done:
                moved += scale == 1.0
                shrunk += scale < 1.0
                break
        if not done:
            ref.SetTextHeight(h0)
            ref.SetTextWidth(w0)
            ref.SetTextThickness(th0)
            ref.SetTextAngleDegrees(a0)
            ref.SetPosition(p0)
            ref.SetVisible(False)
            hidden += 1
    b.Save(str(path))
    print(f"{board}: 그대로 {kept}, 옮김 {moved}, 줄임 {shrunk}, 숨김 {hidden}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "mcu_can")
