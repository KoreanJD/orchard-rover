"""K2 가공 도면 (1단계 J2·J3 감속기, 2단계 구동 유닛·서스펜션 피벗, 3단계 J1·손목) 검증.

- `자동` 기준: 도면에 적은 핵심 치수가 CAD 형상과 같다. CAD 는 shoulder_joint·rocker_bogie_cad·base_joint·
  wrist_joint 의 make_* 로 이 시험에서 다시 만들고 (축을 Z 로 돌리는 것도 이 시험이 따로 한다), 원통면 지름·축 위치,
  Z 평면 위치, 구멍 수·PCD·위상·깊이, 외형 범위를 형상에서 직접 잰다.
- output/drawings 의 PDF·STEP·JSON 이 지금 파라미터로 만든 것과 같다 (재생성 누락 검출).
- 1~3단계 BOM 가공 줄은 모두 도면 또는 판재 DXF 가 있다. 남은 줄은 machining_drawings.NOT_DRAWN 에 이유와 함께 있다.
"""

from __future__ import annotations

import json
import math
import re
from typing import Dict, List, Tuple

import cadquery as cq
import pytest
from OCP.BRepAdaptor import BRepAdaptor_Surface

from orchard_rover import base_joint as bj
from orchard_rover import bom
from orchard_rover import machining_drawings as md
from orchard_rover import rocker_bogie_cad as rbc
from orchard_rover import shoulder_joint as sj
from orchard_rover import wrist_joint as wj
from orchard_rover.rocker_bogie_params import ROCKER_TRB, SuspensionParams

TOL = 1e-3
# CAD 는 조립 간섭을 피하려고 끼워맞춤 기준 지름에서 반경 0.01 이하를 더하거나 뺀다 (보어 +0.02, 디스크 보어 −0.01)
CAD_FIT_OFFSET = 0.021
# 그보다 크게 다른 곳: 도면은 끼워맞춤 의도를 따르고 CAD 는 간극으로 그렸다. CAD 수정 제안 항목 (docs/machining-drawings.md)
KNOWN_CAD_OFFSETS = {("AM-j2-03", "recess"), ("AM-j3-03", "recess"), ("AM-j1-03", "recess"), ("AM-01", "pilot")}


@pytest.fixture(scope="module")
def parts() -> Dict[str, md.Part]:
    return {p.id: p for p in md.all_parts()}


def _solids(wp: cq.Workplane) -> List[cq.Shape]:
    out = []
    for v in wp.vals():
        out += v.Solids()
    return sorted(out, key=lambda s: s.BoundingBox().zmin)


O = cq.Vector(0, 0, 0)


def _ax(wp, axis: str, origin=(0.0, 0.0, 0.0), spin: float = 0.0) -> cq.Shape:
    """CAD 부품 축을 Z 로: y 축은 X 둘레 +90° ((x, y, z) → (x, −z, y)), x 축은 Y 둘레 −90° ((x, y, z) → (−z, y, x))."""
    vals = wp.vals() if isinstance(wp, cq.Workplane) else [wp]
    s = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    s = s.translate(cq.Vector(*(-c for c in origin)))
    if axis == "y":
        s = s.rotate(O, cq.Vector(1, 0, 0), 90)
    elif axis == "x":
        s = s.rotate(O, cq.Vector(0, 1, 0), -90)
    return s.rotate(O, cq.Vector(0, 0, 1), spin) if spin else s


def stage23_bodies(pid: str) -> List[cq.Shape]:
    """2·3단계 부품 CAD (축을 Z 로 돌린 것, Z 이동 전)."""
    p = SuspensionParams()
    d = p.derived
    if pid == "DR-06":
        return [_ax(rbc.make_wheel_shaft(p, rbc.wheel_shaft_span(p, k)[1]), "y", spin=90.0) for k in ("F", "M")]
    if pid == "DR-08":
        return [_ax(rbc.make_wheel_bearing_housing(p), "y")]
    if pid == "DR-09":
        return [_ax(rbc.make_wheel_spacer(p, L), "y") for L in (22.0, 36.0)]
    if pid == "CH-14":
        return [_ax(rbc.make_pivot_clamp(p), "y")]
    if pid == "CH-15":
        return [_ax(rbc.make_spindle(p), "y")]
    if pid == "CH-20":
        return [_ax(rbc.make_bogie_shaft(p), "y")]
    if pid == "CH-22":
        g, tw = p.pivot_geometry(), ROCKER_TRB["width"]
        l12 = rbc.BEARING_HOLDERS[12]["l"]
        y_box = d["y_inner_fork_in"] + p.plate_t
        rings = [(25.02, 30.0, g["y_trb_out"] - g["y_trb_in"] - tw), (20.02, 24.0, d["y_bogie_in"] - d["y_rocker_in"] - 12),
                 (20.02, 24.0, d["y_inner_fork_in"] - d["y_bogie_in"] - 12), (20.02, 24.0, d["y_fork_in"] - 2 - y_box)]
        out = [_ax(rbc.make_ring(a, b, L), "y") for a, b, L in rings]
        return out + [_ax(rbc.make_spacer(p, L, 12, 16.0), "y") for L in (2 + l12, l12 + 1)]
    if pid == "CH-11":
        return [_ax(rbc.make_standoff(p), "y"),
                _ax(rbc.make_standoff(p, d["y_inner_fork_in"] - (d["y_rocker_in"] + p.plate_t)), "y")]
    if pid == "CH-12":
        return [_ax(rbc.make_standoff(p, p.bogie_standoff_len, p.bogie_standoff_d), "y")]
    if pid == "CH-34":
        return [_ax(rbc.make_standoff(p, d["y_inner_fork_in"] - (d["y_rocker_in"] + p.plate_t)), "y")]
    if pid == "CH-35":
        return [_ax(rbc.make_seat_spacer(p), "y")]
    if pid == "CH-23":
        return [_ax(rbc.make_diff_post(p), "z")]
    b, p1 = bj.BaseJointParams(), sj.j1_params()
    z = bj.j1_drive_z(b, p, p1)
    if pid == "AM-19":
        return [_ax(bj.make_turret(b), "z")]
    if pid == "AM-24":
        return [_ax(bj.make_j1_output_shaft(b, p1, z["hub_bottom"] - z["cap_top"]), "z")]
    if pid == "AM-23":
        x, y = bj.standoff_points(b)[0]
        sols = bj.make_j1_standoffs(b, z["crossmember_bottom"] - z["mount_top"]).val().Solids()
        sol = min(sols, key=lambda s: (s.Center() - cq.Vector(x, y, s.Center().z)).Length)
        return [sol.translate(cq.Vector(-x, -y, 0))]
    w = wj.WristParams(x_j3=500.0, x_flange=1050.0)        # arm_assembly: UPPER_LEN 500, + FORE_LEN 450 + 100
    s = wj.build_wrist(w)
    x_h = w.x_j3 + w.j4_offset
    if pid == "AM-10":
        return [_ax(s["j4_housing"][0], "x", (x_h, 0, 0))]
    if pid == "AM-11":
        return [_ax(s["forearm_tube"][0], "x", (x_h + wj.J4_BRG_U, 0, 0))]   # 6810 자리 (u_brg = J4_BRG_U)
    if pid == "AM-13":
        return [_ax(s["j5_yoke"][0], "y", (wj.wrist_axes(w)["J5_pitch_x"], 0, 0))]
    if pid == "AM-15":
        return [_ax(s["wrist_block"][0], "y", (wj.wrist_axes(w)["J5_pitch_x"], 0, 0))]
    if pid == "AM-16":
        return [_ax(s["iso_flange"][0], "x", (w.x_flange - w.flange_t, 0, 0))]
    raise KeyError(pid)


def cad_bodies(pid: str) -> List[cq.Shape]:
    """도면과 독립으로 CAD 를 다시 만들고, 몸체마다 가장 낮은 면을 Z 0 으로 옮긴다 (도면 기준면)."""
    if not pid.startswith("AM-j") and pid not in ("AM-01", "AM-02"):
        return [s.translate(cq.Vector(0, 0, -s.BoundingBox().zmin)) for s in stage23_bodies(pid)]
    if pid in ("AM-01", "AM-02"):
        p = sj.ShoulderParams()
        wp = sj.make_prestage_adapter(p) if pid == "AM-01" else sj.make_input_sleeve(p)
    else:
        p = {"j2": sj.ShoulderParams, "j3": sj.elbow_params, "j1": sj.j1_params}[pid[3:5]]()
        c = p.cyc
        if pid.endswith("-13"):                       # 핀 부시 단품 (축을 원점으로)
            b = sj.make_pin_bushes(c, p).val().Solids()[0]
            return [b.translate(cq.Vector(-c.r_out_pcd, 0, -b.BoundingBox().zmin))]
        wp = {
            "01": lambda: sj.make_ring_housing(c, p),
            "03": lambda: sj.make_input_carrier(p),
            "04": lambda: sj.make_eccentric_cam(c, p.motor_shaft_d, p.support_bearing, p.out_lift),
            "05": lambda: sj.make_cam_spacers(c, p),
            "06": lambda: sj.make_cycloid_disc(c),
            "07": lambda: sj.make_output_flange(c, p),
            "08": lambda: sj.make_output_collar(c, p),
        }[pid[-2:]]()
    out = [s.translate(cq.Vector(0, 0, -s.BoundingBox().zmin)) for s in _solids(wp)]
    if pid.endswith("-07") and p.pin_bush_od:          # M3 J2 핀 부시 (몸체 1, 축을 원점으로)
        b = sj.make_pin_bushes(c, p).val().Solids()[0]
        out.append(b.translate(cq.Vector(-c.r_out_pcd, 0, -b.BoundingBox().zmin)))
    return out


def cylinders(shape: cq.Shape) -> List[Tuple[float, float, float, float, float]]:
    """(지름, 축 x, 축 y, zmin, zmax) — Z 축 원통면만 (손목 블록·클램프 모서리 R 처럼 다른 축은 뺀다)."""
    out = []
    for f in shape.Faces():
        if f.geomType() != "CYLINDER":
            continue
        cyl = BRepAdaptor_Surface(f.wrapped).Cylinder()
        if abs(abs(cyl.Axis().Direction().Z()) - 1) > 1e-9:
            continue
        loc, bb = cyl.Location(), f.BoundingBox()
        out.append((2 * cyl.Radius(), loc.X(), loc.Y(), bb.zmin, bb.zmax))
    return out


def planes(shape: cq.Shape, axis: str) -> List[float]:
    i = "xyz".index(axis)
    out = []
    for f in shape.Faces():
        if f.geomType() != "PLANE":
            continue
        n = f.normalAt().toTuple()
        if abs(abs(n[i]) - 1) < 1e-9:
            out.append(f.Center().toTuple()[i])
    return out


def check_dim(d: md.Dim, body: cq.Shape) -> None:
    v = d.cad_value
    if d.kind == "dia":
        hits = [c for c in cylinders(body) if abs(c[0] - v) < TOL
                and math.hypot(c[1] - d.center[0], c[2] - d.center[1]) < TOL]
        assert hits, f"{d.key}: Ø{v} 원통면이 ({d.center}) 에 없음"
        hits = [h for h in hits if h[3] > d.z[0] - TOL and h[4] < d.z[1] + TOL]   # 같은 지름 다른 구간 (허브·저널)
        assert hits, f"{d.key}: Ø{v} 원통면이 Z {d.z} 안에 없음"
        assert abs(min(h[3] for h in hits) - d.z[0]) < TOL and abs(max(h[4] for h in hits) - d.z[1]) < TOL, \
            f"{d.key}: Z 구간 {d.z} ≠ CAD {min(h[3] for h in hits):.3f}~{max(h[4] for h in hits):.3f}"
    elif d.kind == "len":
        zs = planes(body, "z")
        for z in d.z:
            assert any(abs(z - q) < TOL for q in zs), f"{d.key}: Z {z} 평면 없음 (CAD {sorted(set(round(q, 3) for q in zs))})"
    elif d.kind == "pattern":
        hits = [c for c in cylinders(body) if abs(c[0] - v) < TOL and abs(math.hypot(c[1], c[2]) - d.pcd / 2) < TOL]
        centers = {(round(c[1], 3), round(c[2], 3)) for c in hits}
        assert len(centers) == d.n, f"{d.key}: 구멍 {len(centers)} 개 ≠ 도면 {d.n}"
        pitch = 360.0 / d.n
        for x, y in centers:
            a = (math.degrees(math.atan2(y, x)) - d.phase) % pitch
            assert min(a, pitch - a) < 1e-3, f"{d.key}: 위상 {d.phase}° 아님"
        if d.depth:
            span = max(h[4] for h in hits) - min(h[3] for h in hits)
            assert abs(span - d.depth) < TOL, f"{d.key}: 깊이 {span:.3f} ≠ 도면 {d.depth}"
    elif d.kind == "holes":
        hits = [c for c in cylinders(body) if abs(c[0] - v) < TOL]
        centers = {(round(c[1], 3), round(c[2], 3)) for c in hits}
        want = {(round(x, 3), round(y, 3)) for x, y in d.pts}
        assert centers == want, f"{d.key}: 구멍 {sorted(centers)} ≠ 도면 {sorted(want)}"
        if d.depth:
            span = max(h[4] for h in hits) - min(h[3] for h in hits)
            assert abs(span - d.depth) < TOL, f"{d.key}: 깊이 {span:.3f} ≠ 도면 {d.depth}"
    elif d.kind == "ecc":
        hits = [c for c in cylinders(body) if abs(c[0] - d.ref_d) < TOL and abs(c[2]) < TOL]
        xs = {round(c[1], 4) for c in hits}
        assert round(d.center[0], 4) in xs and abs(abs(d.center[0]) - d.nominal) < TOL, f"{d.key}: 편심 {xs}"
    elif d.kind == "bbox":
        bb = body.BoundingBox()
        ext = {"x": bb.xlen, "y": bb.ylen, "z": bb.zlen}[d.axis]
        assert abs(ext - v) < 0.02, f"{d.key}: 범위 {ext:.3f} ≠ 도면 {v}"
    elif d.kind == "radial":
        rs = [math.hypot(v.X, v.Y) * 2 for v in body.Vertices()]
        rs = [r for r in rs if r > d.pcd]
        got = max(rs) if d.axis == "max" else min(rs)
        assert abs(got - d.nominal) < 0.02, f"{d.key}: 치형 Ø{got:.3f} ≠ 도면 {d.nominal}"
    elif d.kind == "plane":
        ps = planes(body, d.axis[0])
        want = [v] if d.axis in ("x", "y1") else [v, -v]
        for w in want:
            assert any(abs(w - q) < TOL for q in ps), f"{d.key}: {d.axis} = {w} 평면 없음"
    else:
        assert d.kind == "gtol", d.kind


def test_drawing_dims_match_cad(parts) -> None:
    """K2 `자동`: 도면 치수 = CAD 치수."""
    n = 0
    for pid, part in parts.items():
        bodies = cad_bodies(pid)
        assert len(bodies) == len(part.bodies), pid
        for b_cad, (_, b_dwg) in zip(bodies, part.bodies):
            assert abs(b_cad.Volume() - b_dwg.Volume()) < 1e-3 * b_cad.Volume(), pid
            assert abs(b_dwg.BoundingBox().zmin) < 1e-9, f"{pid}: 도면 기준면이 Z 0 이 아님"
        for d in part.dims:
            check_dim(d, bodies[d.body])
            n += d.kind != "gtol"
    assert n > 150


def test_fit_nominal_equals_cad_value(parts) -> None:
    """끼워맞춤 기준 지름은 CAD 값과 같다. 다른 곳은 KNOWN_CAD_OFFSETS 에만 있다."""
    seen = set()
    for pid, part in parts.items():
        for d in part.dims:
            if d.cad is None or d.kind != "dia":
                continue
            if abs(d.cad - d.nominal) > CAD_FIT_OFFSET:
                assert (pid, d.key) in KNOWN_CAD_OFFSETS, f"{pid} {d.key}: 도면 Ø{d.nominal} ≠ CAD Ø{d.cad}"
                seen.add((pid, d.key))
    assert seen == KNOWN_CAD_OFFSETS


def test_tolerance_table_is_iso286() -> None:
    """공차역 표가 ISO 286 의 IT 폭과 맞는다 (표 오기 방지)."""
    it = {("6", 10): 9, ("6", 18): 11, ("6", 30): 13, ("6", 50): 16, ("6", 80): 19, ("7", 6): 12, ("7", 10): 15,
          ("7", 18): 18, ("7", 30): 21, ("7", 50): 25, ("7", 80): 30, ("7", 120): 35, ("8", 180): 63, ("5", 18): 8,
          ("5", 50): 11, ("9", 6): 30, ("9", 10): 36}
    for (code, size), (hi, lo) in md.FIT_UM.items():
        grade = re.sub(r"\D", "", code)
        upper = min(u for g, u in it if g == grade and u >= size)
        assert hi - lo == it[(grade, upper)], (code, size)


def test_outputs_current(parts) -> None:
    """output/drawings 가 지금 파라미터로 만든 것과 같다 (python -m orchard_rover.machining_drawings)."""
    for f in md.SET_PDFS.values():
        assert (md.OUT / f).stat().st_size > 100_000, f
    for pid, part in parts.items():
        for f in part.manifest()["files"]:
            assert (md.OUT / f).stat().st_size > 1000, f
        on_disk = json.loads((md.OUT / f"{pid}.json").read_text(encoding="utf-8"))
        assert on_disk == json.loads(json.dumps(part.manifest(), ensure_ascii=False)), f"{pid}: 도면 재생성 필요"
        step = cq.importers.importStep(str(md.OUT / f"{pid}.step")).val()
        vol = sum(s.Volume() for _, s in part.bodies)
        assert abs(step.Volume() - vol) < 1e-3 * vol, pid


def test_title_block_content(parts) -> None:
    """K2 `검토` 항목: 재질, 공차, 끼워맞춤, 표면처리, 수량이 모든 도면에 있다."""
    for pid, part in parts.items():
        m = part.manifest()
        r = part.row
        assert m["qty_per_set"] == r.qty and r.stage in md.SET_PDFS
        assert m["material"] and m["treatment"] and m["general_tolerance"] == "KS B ISO 2768-mK"
        crit = [d for d in part.dims if d.critical]
        assert crit, pid
        for d in crit:
            assert d.tol and d.basis and d.status in (md.CONFIRMED, md.PROVISIONAL), (pid, d.key)
        # 도면에서 고른 값은 모두 잠정
        for d in part.dims:
            if d.basis.startswith(md.CHOSEN):
                assert d.status == md.PROVISIONAL, (pid, d.key)
        # BOM 재질 문자열과 어긋나지 않는다 (강 부품은 BOM 이 '강' 만 적음)
        base = part.material.split()[0]
        assert base in r.part or r.part.startswith("강"), (pid, part.material, r.part)
        # 재질·처리가 확정 출처 없이 정해진 곳은 잠정 표시 (2·3단계는 모두 견적 전)
        if r.stage > 1:
            assert "잠정" in part.material + part.treatment or part.material in (md.AL6061, md.AL7075), pid


def test_doc_values_on_drawings(parts) -> None:
    """reducer-design 의 지정값이 도면에 그대로 있다."""
    tq = {pid: d.nominal for pid, p in parts.items() for d in p.dims if d.key == "torque"}
    assert tq["AM-j2-07"] == 7.2 and tq["AM-j3-07"] == 5.8           # 8절 조임 토크
    assert tq["AM-j2-08"] == tq["AM-j3-08"] == 0.6                     # 칼라 M3
    for pid in ("AM-j2-07", "AM-j3-07"):
        pins = next(d for d in parts[pid].dims if d.key == "pin_holes")
        assert "H7" in pins.label and ("H7/n6" in pins.basis if pid == "AM-j3-07" else "H7/k6" in pins.basis)
        pocket = next(d for d in parts[pid].dims if d.key == "pocket")
        assert "N7" in pocket.label
    coax = next(d for d in parts["AM-01"].dims if d.key == "coax")
    assert coax.nominal == 0.02 and coax.status == md.PROVISIONAL
    for j, pcd in (("j2", 68.0), ("j3", 49.0)):
        assert next(d for d in parts[f"AM-{j}-06"].dims if d.key == "out_holes").pcd == pcd
        assert next(d for d in parts[f"AM-{j}-07"].dims if d.key == "pin_holes").pcd == pcd
    # M3 (2026-11-08): J2 플랜지 핀 구멍 Ø10 (부시 자리) + 부시 몸체, J3 은 Ø8 그대로. 디스크 스포크 구멍 (R13)
    assert next(d for d in parts["AM-j2-07"].dims if d.key == "pin_holes").nominal == 10.0
    assert next(d for d in parts["AM-j3-07"].dims if d.key == "pin_holes").nominal == 8.0
    assert len(parts["AM-j2-07"].bodies) == 2 and {"bush_od", "bush_id", "bush_l"} <= {d.key for d in parts["AM-j2-07"].dims}
    for j in ("j2", "j3"):
        assert any(d.key == "spoke_holes" for d in parts[f"AM-{j}-06"].dims)
    for j in ("j2", "j3"):
        assert next(d for d in parts[f"AM-{j}-04"].dims if d.key == "ecc").nominal == 1.0


def test_every_machined_row_has_drawing(parts) -> None:
    """1~3단계 가공 (make) 줄은 모두 도면이나 판재 DXF 가 있다. 감속기 (AM-j1·j2·j3-*) 는 모두 도면.
    남은 줄은 NOT_DRAWN 에 이유와 함께 있고, 그 목록이 늘면 이 시험이 실패한다."""
    for r in bom.ROWS:
        if re.match(r"AM-j[123]-", r.id) and r.make_buy == bom.MAKE:
            assert r.id in parts, r.id
        if r.make_buy != bom.MAKE:
            continue
        if r.id in parts:
            assert (md.OUT / f"{r.id}.pdf").exists(), r.id
        elif r.id in md.PLATE_DXF:
            assert (bom.ROOT / "output" / "dxf" / md.PLATE_DXF[r.id]).exists(), r.id
        else:
            assert r.id in md.NOT_DRAWN, f"{r.id} {r.item}: {r.stage}단계 가공품인데 도면 없음"
    assert set(md.NOT_DRAWN) == {"AM-06", "AM-21", "AM-26", "AM-32", "AM-36", "WD-04", "WD-05", "WD-06", "DK-01", "DR-05", "DR-10", "DR-14", "CH-29",  # AM-36 (2026-11-19): AM-10 도면 주기에 치수
                                 "CH-32", "EL-33", "EL-40", "TL-02"}
    assert not set(md.NOT_DRAWN) & (set(parts) | set(md.PLATE_DXF))
    for pid in parts:
        assert next(r for r in bom.ROWS if r.id == pid).make_buy == bom.MAKE, pid


def test_stage23_doc_values(parts) -> None:
    """2·3단계 도면이 설계 문서·파라미터 값을 그대로 쓴다."""
    p = SuspensionParams()
    dim = lambda pid, key: next(d for d in parts[pid].dims if d.key == key)
    # 휠축 Ø25 중공 Ø10 (drive-unit-design 14절 R6), 키 8×7 t1 4.0, 전방·보기 길이 178 / 158, 바깥 끝 = 전폭 끝
    assert dim("DR-06", "od_F").nominal == p.wheel_shaft_d == 25.0 and dim("DR-06", "bore_M").nominal == 10.0
    assert dim("DR-06", "key_t1_F").nominal == 8.5 and "N9" in dim("DR-06", "key_w_M").label
    assert (dim("DR-06", "L_F").nominal, dim("DR-06", "L_M").nominal) == (178.0, 158.0)
    # 하우징 6005 시트 Ø47, 몸통 Ø60 g6 (판 H7), PCD 70
    assert dim("DR-08", "seat").nominal == 47.0 and dim("DR-08", "m5").pcd == 70.0
    # 스페이서 수량 합 = BOM
    assert sum(md._wheel_spacer_lengths(p).values()) == parts["DR-09"].qty == 12
    assert sum(s[4] for s in md._pivot_spacer_specs(p)) == parts["CH-22"].qty == 10
    # P2 피벗: 축 Ø36/Ø32/Ø25 중공 Ø10 길이 89, 클램프 M5 ×8 + 핀 Ø5 ×2, 보기 축 Ø20 × 161.5 (W3-c 머리 + 안쪽 STW20 홈)
    assert [dim("CH-15", k).nominal for k in ("head", "root", "journal", "bore", "total")] == [36, 32, 25, 10, 89]
    assert dim("CH-14", "m5").n == 8 and dim("CH-14", "pins").n == 2 and dim("CH-14", "rail_w").nominal == 40
    assert dim("CH-20", "od").nominal == 20 and dim("CH-20", "total").nominal == 161.5
    assert dim("CH-20", "land").nominal >= 1.5 and dim("CH-20", "head").nominal == 25.0
    # J1: 감속부 = J3 (같은 치수), 플랜지 토크 J3 값 준용
    for k in ("01", "03", "04", "05", "06", "07", "08"):
        a = {d.key: d.nominal for d in parts[f"AM-j1-{k}"].dims}
        b = {d.key: d.nominal for d in parts[f"AM-j3-{k}"].dims}
        assert a == b, k
    assert dim("AM-j1-07", "torque").nominal == md.TORQUE["J3"]
    assert dim("AM-24", "m6").pcd == sj.j1_params().flange_bolt_pcd
    # 손목: 6810 시트 Ø65, ISO 9409-1-50-4-M6
    assert dim("AM-10", "seat").nominal == 65.0 and dim("AM-16", "m6").pcd == 50.0
    assert dim("AM-16", "recess").nominal == 31.5
    # 모두 새 개정 A
    for pid, part in parts.items():
        if part.stage > 1:
            assert (part.rev, part.date) == (md.REV23, md.DATE23), pid
