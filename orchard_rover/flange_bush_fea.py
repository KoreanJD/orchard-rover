"""J2 출력 플랜지 강 부시 (M3, 2026-11-08 `잠정`) FEA 확인 — C7 SF ≥ 2.5.

fea_cases.j2_flange (부시 없음, FEA 2.48) 와 같은 하중·고정을 쓰고, 형상만 플랜지 (Al 7075, 구멍 Ø10) + 부시
(SUJ2, Ø10/Ø8) 를 한 메시로 묶는다 (gmsh Coherence → 맞닿은 면 공유 = 접착 가정). 핀 힘은 부시 안지름 (Ø8) 의 하중
쪽 반원을 강체로 누른다. 판정은 fea_cases 와 같은 조합: Al 노드의 (vM + 압입 면압 손계산) 으로 SF.

fea_core·fea_cases 는 읽기만 한다 (다른 작업 담당). 실행: python -m orchard_rover.flange_bush_fea (gmsh·ccx 필요, 약 1 분)
"""

from __future__ import annotations

import math
import tempfile
from pathlib import Path
from typing import Dict

import numpy as np

C7_SF = 2.5
SUJ2_E, SUJ2_NU = 206_000.0, 0.30


def _shape():
    import cadquery as cq

    from orchard_rover.shoulder_joint import ShoulderParams, make_output_flange, make_pin_bushes

    p = ShoulderParams()
    fl = make_output_flange(p.cyc, p).val()
    bushes = make_pin_bushes(p.cyc, p).val().Solids()
    return cq.Compound.makeCompound([fl, *bushes])


def run(size: float = 3.0, workdir: Path = None) -> Dict[str, float]:
    """FEA 를 돌려 Al·부시 최대 응력과 SF 를 돌려준다."""
    from orchard_rover import cycloid_check as cc
    from orchard_rover import fea_core as fc
    from orchard_rover.fea_cases import flange_load

    fl = flange_load()
    p = fl["p"]
    c = p.cyc
    hand = cc.rated_results()["J2"]
    with tempfile.TemporaryDirectory() as td:
        wd = Path(workdir) if workdir else Path(td)
        step = fc.export_step(_shape(), wd / "j2_flange_bush.step")
        refine = tuple(((c.r_out_pcd * math.cos(2 * math.pi * k / c.n_out_pins),
                         c.r_out_pcd * math.sin(2 * math.pi * k / c.n_out_pins), 3.0), 7.0, 0.8)
                       for k in range(c.n_out_pins))
        mesh = fc.mesh_step(step, size, wd, refine=refine)
        cen = mesh.centroids
        steel = np.zeros(len(mesh.tets), dtype=bool)
        z0, z1 = p.out_lift, p.out_lift + p.out_pin_seat + 0.4
        for k in range(c.n_out_pins):
            th = 2 * math.pi * k / c.n_out_pins
            r = np.hypot(cen[:, 0] - c.r_out_pcd * math.cos(th), cen[:, 1] - c.r_out_pcd * math.sin(th))
            steel |= (r < p.pin_bush_od / 2) & (cen[:, 2] > z0 - 1e-6) & (cen[:, 2] < z1 + 1e-6)
        suj2 = fc.Material("SUJ2 담금질", SUJ2_E, SUJ2_NU, cc.BUSH_SY, "cycloid_check.BUSH_SY (보수 추정)")
        # 하중·고정: fea_cases.flange_model 과 같음 (핀 지름 = 부시 안지름)
        ib, ob, wb = p.output_bearing
        z_top = p.out_lift + wb + p.flange_cap_t
        rigid, used = [], np.zeros(mesh.n_nodes, dtype=bool)
        by_pin: Dict[int, list] = {}
        for pin in fl["pins"]:
            k = int(round(pin["theta"] / (2 * math.pi / c.n_out_pins))) % c.n_out_pins
            by_pin.setdefault(k, []).append(pin)
        for k, loads in by_pin.items():
            th = 2 * math.pi * k / c.n_out_pins
            cx, cy = c.r_out_pcd * math.cos(th), c.r_out_pcd * math.sin(th)
            fx = sum(l["f"] * l["dir"][0] for l in loads)
            fy = sum(l["f"] * l["dir"][1] for l in loads)
            z = sum(l["f"] * l["z"] for l in loads) / sum(l["f"] for l in loads)
            mag = math.hypot(fx, fy)
            nodes = fc.on_cylinder(mesh, (cx, cy, 0), (0, 0, 1), c.d_out_pin / 2, span=(z0, z0 + p.out_pin_seat),
                                   half=(fx / mag, fy / mag, 0.0))
            nodes = nodes[~used[nodes]]
            used[nodes] = True
            rigid.append(fc.RigidLoad(f"pin{k}", nodes, (cx, cy, z), (fx, fy, 0.0)))
        fix = []
        for k in range(p.flange_bolt_n):
            th = 2 * math.pi * k / p.flange_bolt_n
            bx, by = p.flange_bolt_pcd / 2 * math.cos(th), p.flange_bolt_pcd / 2 * math.sin(th)
            fix += [fc.on_cylinder(mesh, (bx, by, 0), (0, 0, 1), 3.3), fc.annulus(mesh, 2, z_top, (bx, by), 3.3, 5.5)]
        fixed = np.unique(np.concatenate([np.asarray(a, dtype=int) for a in fix]))
        model = fc.Model(mesh, [(fc.AL7075_T651, ~steel), (suj2, steel)], fixed=[("m6", fixed, (1, 2, 3))],
                         rigid=rigid)
        res = fc.solve(model, wd)
    al_nodes = np.zeros(mesh.n_nodes, dtype=bool)
    al_nodes[np.unique(mesh.tets[~steel].ravel())] = True
    st_nodes = np.zeros(mesh.n_nodes, dtype=bool)
    st_nodes[np.unique(mesh.tets[steel].ravel())] = True
    # 1 mm 제외는 강체 핀 면 둘레만 (fea_cases 와 같음). Al 은 부시 바깥이라 강체 면에서 1 mm 이상 떨어져 있다
    w_al = res.worst(1.0, region=al_nodes & ~st_nodes, only=[r.name for r in rigid])
    w_st = res.worst(1.0, region=st_nodes, only=[r.name for r in rigid])
    p_fit = hand["flange_p_pin_fit"]
    vm_al = w_al["vm"]
    # 부시 ↔ Al 경계 노드는 두 재료 요소의 평균 응력이라 Al 값보다 크게 나온다 → 보수 판정값으로 따로 둔다
    vm_if = float(np.max(np.where(al_nodes & st_nodes, res.vm, 0.0)))
    sf_al = fc.AL7075_T651.Sy / (vm_al + p_fit)
    sf_if = fc.AL7075_T651.Sy / (vm_if + p_fit)
    return {"vm_al": vm_al, "p_fit_al": p_fit, "sf_al": sf_al, "vm_al_interface": vm_if, "sf_al_interface": sf_if,
            "vm_bush": w_st["vm"], "sf_bush": cc.BUSH_SY / (w_st["vm"] + hand["flange_bush_vm_fit"]),
            "hand_sf_al": hand["SF_flange_pin_bearing"], "hand_sf_bush": hand["SF_bush"],
            "n_nodes": mesh.n_nodes, "max_disp": w_al["max_disp"], "ok": min(sf_al, sf_if) >= C7_SF}


if __name__ == "__main__":
    import sys

    sys.stdout.reconfigure(encoding="utf-8")
    r = run()
    for k, v in r.items():
        print(f"{k:18s} {v:.3f}" if isinstance(v, float) else f"{k:18s} {v}")
