"""J2·J3 사이클로이드 감속기 가공품 견적용 도면 (WBS K2, 1단계, 견적 4번).

부품마다 output/drawings/ 에 다음을 쓴다.

- `<ID>.pdf`  : A3 도면. 단면 A–A, 축 방향 정면도, 끼워맞춤·기하 공차 표, 주기, 표제란.
- `<ID>.step` : 같은 부품 3D (도면 기준면 Z=0 으로 옮긴 것).
- `<ID>.json` : 도면에 적은 핵심 치수 목록. tests/test_machining_drawings.py 가 이 값을 CAD 와 대조한다 (K2 `자동`).
- 디스크는 `<ID>.dxf` (치형 와이어 컷용 단면 윤곽) 도 쓴다.
- `J2_J3_reducer_set.pdf` : 위 PDF 를 한 파일로 묶은 견적 세트.

뷰 생성 방법: FreeCAD 1.1 TechDraw 는 freecadcmd 에서 뷰 계산은 되지만 PDF·SVG 페이지 내보내기가 GUI 모듈을
요구한다 (`Cannot load Gui module in console application`). 그래서 TechDraw 와 같은 OCCT 은선 제거 (HLRBRep) 로
투영선을 만들고 matplotlib 로 치수·표제란을 그려 PDF 로 쓴다.

치수 값은 모두 `shoulder_joint` 파라미터에서 계산한다. 끼워맞춤·기하 공차는 docs/reducer-design.md,
docs/sealing-design.md 값을 쓰고, 문서에 없어 이 도면에서 고른 값은 `잠정` 으로 표시한다 (docs/machining-drawings.md).

실행: PYTHONUTF8=1 .venv/Scripts/python.exe -m orchard_rover.machining_drawings
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cadquery as cq
import numpy as np

from orchard_rover import bom
from orchard_rover import shoulder_joint as sj

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "output" / "drawings"
SET_PDF = "J2_J3_reducer_set.pdf"
REV, DATE = "B", "2026-11-08"   # B: J2 플랜지 강 부시 (M3), 디스크 스포크 구멍 (R13)
GENERAL_TOL = "KS B ISO 2768-mK"
CONFIRMED, PROVISIONAL = "확정", "잠정"
RD, SD = "reducer-design", "sealing-design"
CHOSEN = "도면 선정"          # 문서에 값이 없어 이 도면에서 고른 값 → 잠정
CAD = "CAD"                   # CAD 파라미터 그대로

# ---------------------------------------------------------------------------
# ISO 286 한계 편차 (µm). 쓰는 (공차역, 지름) 만 표로 둔다. 범위: JIS B 0401 / KS B ISO 286-2 표값
# ---------------------------------------------------------------------------
FIT_UM: Dict[Tuple[str, float], Tuple[int, int]] = {
    ("M7", 100.0): (0, -35), ("M7", 78.0): (0, -30),
    ("H8", 139.6): (63, 0), ("H8", 125.6): (63, 0),
    ("G7", 5.0): (16, 4),
    ("r6", 40.0): (50, 34),
    ("H7", 38.1): (25, 0), ("g6", 38.1): (-9, -25),
    ("N7", 24.0): (-7, -28),
    ("j5", 12.0): (5, -3), ("j5", 15.0): (5, -3),
    ("H7", 8.0): (15, 0), ("F7", 8.0): (28, 13), ("g6", 8.0): (-5, -14),
    ("M6", 35.0): (-4, -20), ("M6", 32.0): (-4, -20),
    ("H6", 10.0): (9, 0), ("H7", 10.0): (15, 0), ("k6", 10.0): (10, 1),
    ("h6", 80.0): (0, -19), ("h6", 60.0): (0, -19),
    ("F7", 12.0): (34, 16),
    ("H7", 40.0): (25, 0), ("H7", 14.0): (18, 0),
    ("JS9", 5.0): (15, -15),
}


def _mm(um: int) -> str:
    return "0" if um == 0 else f"{um / 1000:+.3f}".replace("-", "-")


def fit_tol(code: str, size: float) -> str:
    hi, lo = FIT_UM[(code, round(size, 3))]
    return f"{_mm(hi)} / {_mm(lo)}"


# ---------------------------------------------------------------------------
# 도면 치수 정의
# ---------------------------------------------------------------------------
@dataclass
class Dim:
    """도면에 적는 치수 하나. kind 별 CAD 대조 방법은 tests/test_machining_drawings.py.

    dia     : 원통면 지름 (center 가 축 위치), z = 도면에 그릴 구간
    len     : Z 방향 두 평면 z0, z1 (z = (z0, z1))
    pattern : 같은 지름 구멍 n 개, PCD, 위상 phase (deg), 깊이 depth
    bbox    : 외형 범위 (axis 방향 길이)
    radial  : 지름 pcd 밖 꼭짓점의 최대 (axis "max") / 최소 ("min") 지름 — 디스크 치형 끝·뿌리
    plane   : axis 에 수직인 평면 위치 (키홈 등)
    gtol    : 기하 공차 (CAD 대조 없음)
    """

    key: str
    kind: str
    nominal: float
    label: str
    tol: str = ""
    status: str = CONFIRMED
    basis: str = CAD
    critical: bool = False
    body: int = 0
    z: Optional[Tuple[float, float]] = None
    center: Tuple[float, float] = (0.0, 0.0)
    n: int = 0
    pcd: float = 0.0
    phase: float = 0.0
    depth: float = 0.0
    cad: Optional[float] = None       # CAD 가 모델링한 값 (나사 하지, 끼워맞춤 기준값과 다를 때)
    ref_d: float = 0.0                # ecc: 편심 원통 지름
    axis: str = "z"

    @property
    def cad_value(self) -> float:
        return self.nominal if self.cad is None else self.cad

    @property
    def text(self) -> str:
        star = "*" if self.status == PROVISIONAL else ""
        return f"{self.label}{star}" + (f" ({self.tol})" if self.tol else "")


def dia(key, d, z, fit=None, status=CONFIRMED, basis=CAD, critical=False, center=(0.0, 0.0), cad=None,
        body=0, label=None, tol="") -> Dim:
    lab = label or (f"Ø{d:g} {fit}" if fit else f"Ø{d:g}")
    if fit:
        tol = fit_tol(fit, d)
    return Dim(key, "dia", round(d, 4), lab, tol, status, basis, critical, body, z=z, center=center, cad=cad)


def length(key, z0, z1, label=None, tol="", status=CONFIRMED, basis=CAD, critical=False, body=0) -> Dim:
    v = round(z1 - z0, 4)
    return Dim(key, "len", v, label or f"{v:g}", tol, status, basis, critical, body, z=(round(z0, 4), round(z1, 4)))


def pattern(key, n, d, pcd, label, phase=0.0, depth=0.0, tol="", status=CONFIRMED, basis=CAD, critical=False,
            cad=None, body=0) -> Dim:
    return Dim(key, "pattern", round(d, 4), label, tol, status, basis, critical, body, n=n, pcd=round(pcd, 4),
               phase=phase, depth=round(depth, 4), cad=cad)


def gtol(key, label, value, status=PROVISIONAL, basis=CHOSEN) -> Dim:
    return Dim(key, "gtol", value, label, f"{value:g}", status, basis, True)


@dataclass
class Part:
    id: str
    joint: str
    name: str
    material: str
    treatment: str
    process: str
    bodies: List[Tuple[str, cq.Shape]]
    dims: List[Dim]
    notes: List[str]
    datums: str
    plan_from: float = 1.0            # 정면도 방향: +1 은 +Z 에서, -1 은 -Z 에서 봄
    plan_hidden: bool = True
    extra_files: List[str] = field(default_factory=list)

    @property
    def row(self) -> bom.Row:
        return next(r for r in bom.ROWS if r.id == self.id)

    @property
    def qty(self) -> int:
        return self.row.qty

    def manifest(self) -> dict:
        r = self.row
        return {"id": self.id, "joint": self.joint, "name": self.name, "bom_item": r.item, "bom_part": r.part,
                "stage": r.stage, "qty_per_set": r.qty, "material": self.material, "treatment": self.treatment,
                "general_tolerance": GENERAL_TOL, "rev": REV, "date": DATE,
                "files": [f"{self.id}.pdf", f"{self.id}.step", *self.extra_files],
                "bodies": [b for b, _ in self.bodies],
                "dims": [asdict(d) for d in self.dims]}


def _shape(wp: cq.Workplane, dz: float) -> cq.Shape:
    vals = wp.vals()
    s = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    return s.translate(cq.Vector(0, 0, dz))


def _params(joint: str) -> sj.ShoulderParams:
    return sj.ShoulderParams() if joint == "J2" else sj.elbow_params()


AL_ANODIZE = ("황산 아노다이징 15~25 µm + 봉공 (sealing-design 12절, 잠정). "
              "끼워맞춤면·나사부·접합면은 마스킹")
STEEL_INTERNAL = "처리 없음, 방청유 (감속기 안쪽, 그리스 보호. sealing-design 12절, 잠정)"
TORQUE = {"J2": 7.2, "J3": 5.8}   # 출력 플랜지 M6 조임 토크 N·m (reducer-design 8절, 잠정)


# ---------------------------------------------------------------------------
# 부품별 도면 정의
# ---------------------------------------------------------------------------
def ring_housing(joint: str) -> Part:
    p = _params(joint)
    c = p.cyc
    L, lift = c.cavity_len, p.out_lift
    _, ob, wb = p.output_bearing
    top = L + lift + wb - 0.5
    z_step = L + 0.2 + sj.RING_CEIL_T
    shoulder = PROVISIONAL if joint == "J2" else CONFIRMED   # 61816 어깨값은 61813 차이로 추정 (미확인)
    dims = [
        dia("od", 2 * sj.adapter_radius(p), (0, z_step)),
        dia("seat_wall_od", ob + 2 * c.housing_t, (z_step, top)),
        dia("bore", 2 * c.r_ring_bore, (0, L), "H8", PROVISIONAL, CHOSEN + " (디스크 최외곽 간극 0.3)"),
        dia("lip_bore", 2 * sj.lip_radius(p), (L, L + lift), status=shoulder,
            basis=f"{RD} 3절 립 반경 (외륜 D2~Da)"),
        dia("seat", ob, (L + lift, top), "M7", PROVISIONAL, CHOSEN + f" ({p.out_bearing_spec.name} 외륜 압입, "
            f"{RD} 5절 2단계)", True),
        length("height", 0, top),
        length("cavity", 0, L, basis=f"{RD} 3절 공간 = 링 핀 길이"),
        length("seat_floor", 0, L + lift),
        length("step", 0, z_step),
        pattern("pin_pockets", c.pins, 2 * c.r_pin, 2 * c.r_pin_circle,
                f"{c.pins}× Ø{2 * c.r_pin:g} G7 막힘 깊이 {L + 0.2:g}, 등분, 핀 원 Ø{2 * c.r_pin_circle:g}",
                depth=L + 0.2, tol=fit_tol("G7", 2 * c.r_pin), status=PROVISIONAL,
                basis=CHOSEN + " (Ø5 h6 핀 + 그리스)", critical=True),
        pattern("m5", sj.RING_BOLT_N, 4.2, sj.ring_bolt_pcd(c),
                f"{sj.RING_BOLT_N}× M5 나사 깊이 7, 하지 Ø4.2 깊이 9, PCD {sj.ring_bolt_pcd(c):g}, 위상 11.25°",
                phase=11.25, depth=9.0, basis=f"{RD} 3절 링 ↔ 어댑터 볼트"),
        gtol("pin_position", "핀 포켓 위치도 Ø (A|B)", 0.02),
        gtol("seat_coax", "시트 Ø{:g} ↔ 핀 원 동축도 Ø".format(ob), 0.02, basis=f"{RD} 10.3 동축 0.02 준용"),
        gtol("seat_perp", "시트 ↔ 면 A 직각도", 0.02),
        gtol("face_a_flat", "면 A 평탄도 (액상 개스킷 면)", 0.02),
    ]
    notes = [
        f"면 A (어댑터 접합면) 는 액상 개스킷 (Loctite 518 상당) 면이다. Ra 1.6. O링 홈 없음 ({SD} 4.1).",
        f"핀 포켓은 보어 쪽으로 열린다 (보어 반경 = 핀 원 - {c.ring_bore_offset:g}). 포켓 입구 버 제거, 모서리 날 세움 금지.",
        f"베어링 시트 Ra 0.8, 립 면은 외륜만 받는다. 출력 베어링 {p.out_bearing_spec.name}-2RZ (비접촉, J1 은 -2RS1, {SD} 4.1·5.3).",
        "링 핀 Ø5 h6 (AM-{}-02, 구매품) 은 공급 범위 밖이다.".format(joint.lower()),
    ]
    if joint == "J2":
        notes.append("립 내경은 61816 어깨값 추정 (61813 차이) 에서 정했다. 베어링 제조사 표 확인 후 확정.")
    return Part(f"AM-{joint.lower()}-01", joint, f"{joint} 링 하우징", "Al 6061-T6", AL_ANODIZE,
                "CNC 선반·머시닝", [("링 하우징", _shape(cq.Workplane().add(sj.make_ring_housing(c, p).val()), 0))],
                dims, notes, "A = 어댑터 접합면 (Z 0), B = 출력 베어링 시트 축", plan_from=-1.0, plan_hidden=False)


def input_carrier(joint: str) -> Part:
    p = _params(joint)
    s = p.support_bearing
    dz = -sj.CARRIER_Z0
    h = sj.ADAPTER_T + dz
    z_lip = sj.MOTOR_BOSS_H + sj.CARRIER_Z0 + dz
    z_seat = sj.SUPPORT_Z_A + dz
    boss = "입력 슬리브 전단 어댑터판 보스 (AM-01)" if joint == "J2" else "모터 보스 (NEMA23 Ø38.1)"
    dims = [
        dia("od", sj.ADAPTER_BORE_D, (0, h), "r6", PROVISIONAL, f"{RD} 5절 11단계 H7/r6 + 접착 (Q7)", True),
        dia("recess", sj.MOTOR_BOSS_D, (0, z_lip), "H7", PROVISIONAL, CHOSEN + f" ({boss} 동심)", True,
            cad=sj.MOTOR_BOSS_D + 0.1),
        dia("lip_bore", (s.D2 + s.Da_max) / 2, (z_lip, z_seat), basis=f"{RD} 3절 (6901 D2~Da)"),
        dia("seat", s.D, (z_seat, h), "N7", PROVISIONAL, CHOSEN + f" ({s.name} 외륜 회전 하중, {RD} 8절 B 포켓 준용)",
            True),
        length("height", 0, h),
        length("recess_depth", 0, z_lip),
        length("lip_top", 0, z_seat),
        gtol("seat_coax", "시트 ↔ 외경 동축도 Ø", 0.02),
        gtol("recess_coax", "리세스 ↔ 외경 동축도 Ø", 0.02, basis=f"{RD} 10.3 (인로·보스 동축 0.02)"),
    ]
    notes = [
        "어댑터 보어 Ø40 H7 에 압입 + 혐기성 고정제 (reducer-design 5절 11단계).",
        f"리세스 Ø{sj.MOTOR_BOSS_D:g} H7 이 {boss} 와 동심을 맞춘다. CAD 는 Ø{sj.MOTOR_BOSS_D + 0.1:g} (간극 0.1) 로 "
        "그려져 있다. 도면 값을 따른다.",
        "감속기 안쪽 부품이다. 아노다이징 하지 않는다 (BOM 'Al 6061-T6 CNC').",
    ]
    return Part(f"AM-{joint.lower()}-03", joint, f"{joint} 입력 캐리어", "Al 6061-T6",
                "처리 없음 (감속기 안쪽, 잠정)", "CNC 선반",
                [("입력 캐리어", _shape(sj.make_input_carrier(p), dz))], dims, notes,
                "A = 리세스 반대쪽 끝면 (Z 9.8), B = 외경 Ø40 축", plan_from=-1.0)


def eccentric_cam(joint: str) -> Part:
    p = _params(joint)
    c, s = p.cyc, p.support_bearing
    z_d1 = sj.ADAPTER_T + c.end_gap
    dz = -(sj.CAM_LOW_Z - z_d1)                 # 허브 끝 = Z 0
    pitch = c.disc_t + c.disc_gap
    z_high = pitch + c.w_cam_bearing + c.end_gap + p.out_lift + s.B - 0.2 + dz
    l1, r0 = dz, dz + c.disc_t
    l2 = dz + pitch
    e = c.ecc
    bore_top = sj.MOTOR_SHAFT_L + 0.5 - z_d1 + dz
    cam_brg = c.cam_brg.name
    dims = [
        dia("hub", s.d, (0, l1), "j5", PROVISIONAL, CHOSEN + f" ({s.name} A 내륜)", True),
        dia("lobe1", c.d_cam_journal, (l1, r0), "j5", PROVISIONAL, CHOSEN + f" ({cam_brg} #1 내륜)", True,
            center=(e, 0.0), label=f"Ø{c.d_cam_journal:g} j5 (+e)"),
        dia("rib1", sj.RIB_D, (r0, r0 + c.disc_gap / 2), center=(e, 0.0), label=f"Ø{sj.RIB_D:g} 리브 (+e)"),
        dia("rib2", sj.RIB_D, (r0 + c.disc_gap / 2, l2), center=(-e, 0.0), label=f"Ø{sj.RIB_D:g} 리브 (-e)"),
        dia("lobe2", c.d_cam_journal, (l2, l2 + c.disc_t), "j5", PROVISIONAL, CHOSEN + f" ({cam_brg} #2 내륜)",
            True, center=(-e, 0.0), label=f"Ø{c.d_cam_journal:g} j5 (-e)"),
        dia("journal", s.d, (l2 + c.disc_t, z_high), "j5", PROVISIONAL, CHOSEN + f" ({s.name} B 내륜)", True),
        dia("bore", p.motor_shaft_d, (0, bore_top), "H7", PROVISIONAL, f"{RD} 2절 (Ø8 H7, 물림 19)", True,
            cad=p.motor_shaft_d + 0.02),
        Dim("ecc", "ecc", e, f"편심 e {e:g}, 두 로브 180°", "±0.005", PROVISIONAL, f"{RD} 1절 e 1.0 / 공차 {CHOSEN}",
            True, center=(e, 0.0), ref_d=c.d_cam_journal),
        length("total", 0, z_high, label=f"{z_high:g} 전장"),
        length("lobe1_start", 0, l1, label=f"{l1:g}"),
        length("lobe1_end", 0, r0, label=f"{r0:g} 로브1"),
        length("rib_mid", 0, r0 + c.disc_gap / 2, label=f"{r0 + c.disc_gap / 2:g}"),
        length("lobe2_start", 0, l2, label=f"{l2:g} 로브2"),
        length("lobe2_end", 0, l2 + c.disc_t, label=f"{l2 + c.disc_t:g}"),
        length("bore_depth", 0, bore_top, basis=f"{RD} 2절 물림 19", label=f"{bore_top:g} 보어"),
        gtol("journal_runout", "허브·저널 원주 흔들림 (공통 축 A–B)", 0.005),
        gtol("lobe_runout", "로브 원주 흔들림 (각 로브 축)", 0.005),
        gtol("bore_coax", "보어 ↔ 공통 축 동축도 Ø", 0.01),
    ]
    d_cut = ("모터 23HS45-4204D-B200 축 D-컷 (판매처 컷 길이 15만 확인, 평면 깊이 미확인 → 잠정)" if joint == "J3"
             else "입력 슬리브 스터브 D-컷 7.5 (AM-02, 자체 가공)")
    notes = [
        f"재질 SCM440 조질 HRC 28~32 (Sy 785 가정, {RD} 7절, 잠정). 저널·로브는 연삭 Ra 0.4.",
        f"보어 Ø8 H7 에 D-컷 평면 7.5 (보어 축에서 3.5) 을 와이어 가공한다. 짝: {d_cut}.",
        "CAD 보어는 원형 Ø8.02 로 그려져 있다. 도면의 D-컷 형상을 따른다.",
        f"로브 편심은 공통 축 기준 {e:g} ±0.005. 리브 Ø18 은 각 로브와 동심 2단 (두께 0.5 + 0.5).",
        f"캠 베어링 {cam_brg} ×2, 지지 베어링 {s.name} ×2 는 구매품이다.",
    ]
    return Part(f"AM-{joint.lower()}-04", joint, f"{joint} 편심 캠 (입력축)", "SCM440 조질 (잠정)", STEEL_INTERNAL,
                "선반 + 연삭 + 와이어 (D-컷)", [("편심 캠", _shape(sj.make_eccentric_cam(c, p.motor_shaft_d, s,
                                                                                  p.out_lift), dz))],
                dims, notes, "A = 허브 Ø12 축, B = 저널 Ø12 축 (공통 축 A–B)", plan_from=-1.0)


def cam_spacers(joint: str) -> Part:
    p = _params(joint)
    c, s = p.cyc, p.support_bearing
    e, pitch = c.ecc, c.disc_t + c.disc_gap
    z_d1 = sj.ADAPTER_T + c.end_gap
    a0 = sj.SUPPORT_Z_A + s.B - z_d1
    a_step = a0 + (0.0 - a0) / 3
    b0 = pitch + c.w_cam_bearing
    b1 = b0 + c.end_gap + p.out_lift
    both = sj.make_cam_spacers(c, p).val()
    sa, sb = sorted(both.Solids(), key=lambda x: x.BoundingBox().zmin)
    sa, sb = sa.translate(cq.Vector(0, 0, -a0)), sb.translate(cq.Vector(0, 0, -b0))
    ta, tb = -a0, b1 - b0
    dims = [
        dia("a_small", sj.SPACER_D_SUPPORT, (0, a_step - a0), body=0, label=f"A: Ø{sj.SPACER_D_SUPPORT:g}"),
        dia("a_big", sj.RIB_D, (a_step - a0, ta), body=0, center=(e, 0.0), label=f"A: Ø{sj.RIB_D:g} (+e)"),
        dia("a_bore", s.d, (0, ta), "F7", PROVISIONAL, CHOSEN + " (허브 j5 + 접착)", True, body=0,
            label=f"A: Ø{s.d:g} F7"),
        length("a_t", 0, ta, tol="±0.01", status=PROVISIONAL, basis=CHOSEN + " (축방향 유격 0.2 안)", critical=True,
               body=0, label=f"A 두께 {ta:g}"),
        length("a_step", 0, a_step - a0, body=0, label=f"{a_step - a0:g}"),
        dia("b_big", sj.RIB_D, (0, 1.0), body=1, center=(-e, 0.0), label=f"B: Ø{sj.RIB_D:g} (-e)"),
        dia("b_small", sj.SPACER_D_SUPPORT, (1.0, tb), body=1, label=f"B: Ø{sj.SPACER_D_SUPPORT:g}"),
        dia("b_bore", s.d, (0, tb), "F7", PROVISIONAL, CHOSEN + " (저널 j5 + 접착)", True, body=1,
            label=f"B: Ø{s.d:g} F7"),
        length("b_t", 0, tb, tol="±0.01", status=PROVISIONAL, basis=CHOSEN + " (축방향 유격 0.2 안)", critical=True,
               body=1, label=f"B 두께 {tb:g}"),
        length("b_step", 0, 1.0, body=1),
        Dim("ecc_a", "ecc", e, f"A 편심 e {e:g}", "±0.01", PROVISIONAL, CHOSEN, True, 0, center=(e, 0.0),
            ref_d=sj.RIB_D),
        Dim("ecc_b", "ecc", e, f"B 편심 e {e:g}", "±0.01", PROVISIONAL, CHOSEN, True, 1, center=(-e, 0.0),
            ref_d=sj.RIB_D),
        gtol("faces_parallel", "양 끝면 평행도", 0.005),
    ]
    notes = [
        "한 세트 = 스페이서 A 1개 + B 1개. 재질 S45C (잠정).",
        f"Ø18 쪽은 캠 로브와 동심 (편심 {e:g}), Ø15 쪽과 보어는 축 동심. 조립 때 위상을 맞춰 접착한다 ({RD} 5절 7단계).",
        "Ø18 면은 캠 베어링 내륜만, Ø15 면은 지지 베어링 내륜만 누른다. 모서리 C0.2 이하.",
    ]
    return Part(f"AM-{joint.lower()}-05", joint, f"{joint} 캠 스페이서 (A·B)", "S45C (잠정)", STEEL_INTERNAL, "선반",
                [("스페이서 A", sa), ("스페이서 B", sb)], dims, notes, "A = 보어 축")


def cycloid_disc(joint: str) -> Part:
    p = _params(joint)
    c = p.cyc
    tip = c.r_pin_circle - c.r_pin - c.profile_clearance + c.ecc      # 등거리 수정 포함 끝 반경
    prof_min = 2 * (c.r_light_pcd + c.d_light_hole / 2 + 1.0)         # 이 지름 밖 꼭짓점 = 치형
    dims = [
        Dim("tip", "radial", round(2 * tip, 4), f"치형 끝 Ø{2 * tip:.2f} (참고)", "", CONFIRMED,
            f"{RD} 3절 (R - Rr - 수정 + e)", False, z=(0.0, c.disc_t), axis="max", pcd=prof_min),
        Dim("root", "radial", round(2 * c.r_root, 4), f"치형 뿌리 Ø{2 * c.r_root:.2f} (참고)", "", CONFIRMED,
            f"{RD} 3절 (R - Rr - 수정 - e)", False, z=(0.0, c.disc_t), axis="min", pcd=prof_min),
        dia("bore", c.d_cam_bearing, (0, c.disc_t), "M6", PROVISIONAL, CHOSEN + f" ({c.cam_brg.name} 외륜, 접착)", True,
            cad=c.d_cam_bearing - 0.01),
        length("t", 0, c.disc_t, tol="-0.010 / -0.030", status=PROVISIONAL, basis=CHOSEN + " (끝 간극 0.5 안)",
               critical=True, label=f"두께 {c.disc_t:g}"),
        pattern("out_holes", c.n_out_pins, c.d_out_hole, 2 * c.r_out_pcd,
                f"{c.n_out_pins}× Ø{c.d_out_hole:g} H6 관통, 등분, PCD {2 * c.r_out_pcd:g} (= 핀 Ø8 + 2e)",
                tol=fit_tol("H6", c.d_out_hole), status=PROVISIONAL, basis=CHOSEN, critical=True, depth=c.disc_t),
        pattern("light_holes", c.n_light_holes, c.d_light_hole, 2 * c.r_light_pcd,
                f"{c.n_light_holes}× Ø{c.d_light_hole:g} 관통, PCD {2 * c.r_light_pcd:g}, 위상 {c.light_hole_phase:g}°",
                phase=c.light_hole_phase, depth=c.disc_t, basis=f"{RD} 8절 경량 구멍"),
        pattern("spoke_holes", c.n_spoke_holes, c.d_spoke_hole, 2 * c.r_spoke_pcd,
                f"{c.n_spoke_holes}× Ø{c.d_spoke_hole:g} 관통, PCD {2 * c.r_spoke_pcd:g}, 위상 {c.spoke_hole_phase:g}° "
                "(출력 홀과 같은 각, 경량화 R13)",
                phase=c.spoke_hole_phase, depth=c.disc_t, status=PROVISIONAL,
                basis="mass-reduction R13 (2026-11-08), 림 살 ≥ 경량 구멍 위 살"),
        Dim("profile", "gtol", 0.01, "치형 윤곽도 (DXF 기준, A|B)", "0.01", PROVISIONAL, CHOSEN, True),
        gtol("holes_pos", "출력 홀 위치도 Ø (A|B)", 0.01),
        gtol("parallel", "양면 평행도", 0.005),
        gtol("bore_perp", "보어 ↔ 면 A 직각도", 0.01),
    ]
    notes = [
        f"재질 SUJ2, 담금질·뜨임 HRC 58~62 ({RD} 7절 HRC58 가정, 잠정). 구멍 가공 → 열처리 → 치형 와이어 컷 → 양면·보어 연삭.",
        f"치형은 output/drawings/AM-{joint.lower()}-06.dxf 윤곽을 따른다. 로브 {c.ratio}, 핀 원 R {c.r_pin_circle:g}, "
        f"핀 Rr {c.r_pin:g}, 편심 e {c.ecc:g}, 등거리 수정 {c.profile_clearance:g} ({RD} 3절, 잠정).",
        f"치형 뿌리 Ø{2 * c.r_root:.2f}, 끝 Ø{2 * tip:.2f} (디스크 중심 기준, 참고). 치면 Ra 0.4~0.8.",
        "열처리 변형을 와이어 컷 전에 확인한다. 2장 한 쌍으로 같은 로트에서 가공한다.",
        f"2번 디스크는 {c.disc2_phase:g}° 돌려 끼운다. 부품은 한 종류다.",
    ]
    return Part(f"AM-{joint.lower()}-06", joint, f"{joint} 사이클로이드 디스크", "SUJ2 (HRC 58~62, 잠정)",
                STEEL_INTERNAL, "와이어 컷 + 열처리 + 연삭",
                [("디스크", _shape(sj.make_cycloid_disc(c), 0))], dims, notes,
                "A = 한쪽 면, B = 보어 축", extra_files=[f"AM-{joint.lower()}-06.dxf"])


def output_flange(joint: str) -> Part:
    p = _params(joint)
    c, s = p.cyc, p.support_bearing
    ib, ob, wb = p.output_bearing
    t = p.flange_cap_t
    dz = -p.out_lift
    top = wb + t
    r_sk, r_cap = sj.cap_skirt_radii(p)
    z_sk = wb + 0.5 - sj.CAP_SKIRT_LEN               # 래버린스 스커트 아래 끝 (2026-11-07, sealing-design 13절 1번)
    col = 2 * sj.collar_radius(p)
    seat = p.out_pin_seat + 0.4
    n6 = p.flange_bolt_n
    dims = [
        dia("journal", ib, (0, wb), "h6", PROVISIONAL, CHOSEN + f" ({p.out_bearing_spec.name} 내륜, 핀 압입 후 마무리)",
            True),
        dia("cap", 2 * r_cap, (z_sk, top)),               # 캡 외경 = 스커트 외경 (스커트 아래 끝 ~ 캡 상면)
        dia("skirt_id", 2 * r_sk, (z_sk, wb + 0.5), label=f"스커트 안지름 Ø{2 * r_sk:g} (링 시트 벽 + 간극 "
            f"{sj.CAP_SKIRT_GAP:g})", status=PROVISIONAL, basis="sealing-design 4.1절 래버린스 (비접촉)"),
        length("skirt", z_sk, wb + 0.5, label=f"스커트 {sj.CAP_SKIRT_LEN:g} (캡 하면 릴리프 면에서)"),
        dia("pocket", s.D, (0, s.B + sj.SUPPORT_LOC_FLOAT), "N7", PROVISIONAL, f"{RD} 8절 (지지 B 외륜 N7, Q7)", True),
        dia("relief_id", col, (wb, wb + 0.5), label=f"릴리프 안지름 Ø{col:g}"),
        length("height", 0, top),
        length("journal_l", 0, wb),
        length("relief", 0, wb + 0.5, label=f"{wb + 0.5:g} (릴리프 0.5)"),
        length("pocket_depth", 0, s.B + sj.SUPPORT_LOC_FLOAT, basis=f"{RD} 3절 유격 0.2"),
        (pattern("pin_holes", c.n_out_pins, p.pin_bush_od, 2 * c.r_out_pcd,
                 f"{c.n_out_pins}× Ø{p.pin_bush_od:g} H7 막힘 깊이 {seat:g} (부시 자리), 등분, PCD {2 * c.r_out_pcd:g}",
                 depth=seat, tol=fit_tol("H7", p.pin_bush_od), status=PROVISIONAL,
                 basis=f"M3 (2026-11-08) 부시 {sj.PIN_BUSH_FIT} + Loctite 638, {RD} 8절", critical=True)
         if p.pin_bush_od else
         pattern("pin_holes", c.n_out_pins, c.d_out_pin, 2 * c.r_out_pcd,
                 f"{c.n_out_pins}× Ø{c.d_out_pin:g} H7 막힘 깊이 {seat:g}, 등분, PCD {2 * c.r_out_pcd:g}",
                 depth=seat, tol=fit_tol("H7", c.d_out_pin), status=PROVISIONAL,
                 basis=f"{RD} 5절·8절 H7/n6 + Loctite 638 (Q7)", critical=True)),
        pattern("m6", n6, 6.6, p.flange_bolt_pcd,
                f"{n6}× M6 관통 (캡 {t:g} / 릴리프 쪽 실두께 {t - 0.5:g}), PCD {p.flange_bolt_pcd:g}, 입구 C0.5",
                depth=t - 0.5 if p.flange_bolt_pcd / 2 - 3.3 >= col / 2 else t, cad=6.6, tol="6H", basis=f"{RD} 8절 (7075 직접 탭, CAD 는 Ø6.6 로 표현)",
                critical=True),
        pattern("m3", 4, 3.4, 2 * c.r_out_pcd,
                f"4× Ø3.4 관통 + 자리파기 Ø6.5 깊이 3.2, PCD {2 * c.r_out_pcd:g}, 위상 22.5° (칼라 M3)",
                phase=22.5, depth=top - 3.2),
        pattern("m3_cbore", 4, 6.5, 2 * c.r_out_pcd, "4× 자리파기 Ø6.5 깊이 3.2 (캡 상면에서)", phase=22.5, depth=3.2),
        gtol("pocket_coax", "포켓 ↔ 저널 동축도 Ø", 0.02),
        gtol("cap_perp", "캡 상면 ↔ 저널 직각도", 0.02),
        gtol("pin_pos", "핀 구멍 위치도 Ø (A|B)", 0.02),
        Dim("torque", "gtol", TORQUE[joint], f"상완 측판 M6 조임 토크 N·m", f"{TORQUE[joint]:g}", PROVISIONAL,
            f"{RD} 8절 (탭 끊김 제한)", True),
    ]
    notes = [
        f"재질 Al 7075-T651 판재 (Sy 460 보수값, {RD} 7절). 6061 대체 금지 (핀 지압 SF 2 미만, {RD} 8절).",
        f"출력 핀 Ø8 h6 ×{c.n_out_pins} 를 H7/n6 + 혐기성 고정제로 압입한 뒤 저널 Ø{ib:g} h6 을 마무리 가공한다 "
        f"({RD} 5절 1단계). 핀 압입은 업체 범위 여부를 견적에서 정한다.",
        f"M6 탭 유효 물림 {t - 1.0:g} (릴리프 0.5, 입구 모따기 0.5 제외). 조임 토크 {TORQUE[joint]:g} N·m 이하, "
        "M6 8.8 아연 플레이크 (sealing-design 12절).",
        f"캡 하면 릴리프 0.5 는 Ø{col:g} 바깥이다. 내륜만 캡에 닿는다.",
        "아노다이징 때 저널·핀 구멍·포켓·나사부는 마스킹한다 (sealing-design 12절).",
    ]
    bodies = [("출력 플랜지", _shape(sj.make_output_flange(c, p), dz))]
    if p.pin_bush_od:
        # M3 (2026-11-08 잠정): 핀 구멍 강 부시. 몸체 1 = 부시 1 개 (축을 원점으로 옮김), 수량 ×n
        L = seat
        bush = sj.make_pin_bushes(c, p).val().Solids()[0].translate(cq.Vector(-c.r_out_pcd, 0, dz))
        bodies.append((f"핀 부시 ×{c.n_out_pins}", bush))
        dims += [
            dia("bush_od", p.pin_bush_od, (0, L), "k6", PROVISIONAL, CHOSEN + " (Al Ø10 H7 에 압입 + Loctite 638)",
                True, body=1, label=f"부시 Ø{p.pin_bush_od:g} k6"),
            dia("bush_id", c.d_out_pin, (0, L), status=PROVISIONAL, critical=True, body=1,
                basis=CHOSEN + " (핀 Ø8 m6 ↔ 죔새 최대 10 µm, cycloid_check 부시 원주 응력)",
                label=f"부시 안 Ø{c.d_out_pin:g}", tol="+0.015 / +0.005"),
            length("bush_l", 0, L, tol="0 / -0.1", status=PROVISIONAL, basis=CHOSEN + " (막힘 구멍 깊이와 같음)",
                   critical=True, body=1, label=f"부시 길이 {L:g}"),
        ]
        notes[1] = (f"핀 부시 {sj.PIN_BUSH_MATERIAL} HRC 58~62 ×{c.n_out_pins} (Ø{p.pin_bush_od:g} k6 / Ø{c.d_out_pin:g} "
                    f"+0.005/+0.015, 연삭) 를 Ø{p.pin_bush_od:g} H7 구멍에 Loctite 638 로 압입 → 출력 핀 Ø8 m6 (ISO 8734) "
                    f"를 고정제로 끼움 → 저널 Ø{ib:g} h6 마무리 (M3, 2026-11-08 잠정). 저널 쪽 Al 벽 1.0 — 압입 후 저널 "
                    "마무리에서 벽을 확인한다.")
    return Part(f"AM-{joint.lower()}-07", joint, f"{joint} 출력 플랜지", "Al 7075-T651", AL_ANODIZE, "CNC 선반·머시닝",
                bodies, dims, notes, "A = 캡 상면 (측판 체결면), B = 저널 축", plan_from=1.0)


def output_collar(joint: str) -> Part:
    p = _params(joint)
    c, s = p.cyc, p.support_bearing
    t = p.out_lift
    od = 2 * sj.collar_radius(p)
    shoulder = PROVISIONAL if joint == "J2" else CONFIRMED
    dims = [
        dia("od", od, (0, t), status=shoulder, basis=f"{RD} 3절 칼라 반경 (내륜 어깨 da 안)"),
        dia("id", s.D + 1.0, (0, t)),
        length("t", 0, t, tol="±0.02", status=PROVISIONAL, basis=CHOSEN, critical=True, label=f"두께 {t:g}"),
        pattern("pin_holes", c.n_out_pins, c.d_out_pin, 2 * c.r_out_pcd,
                f"{c.n_out_pins}× Ø{c.d_out_pin:g} F7 관통, 등분, PCD {2 * c.r_out_pcd:g}", depth=t,
                tol=fit_tol("F7", c.d_out_pin), status=PROVISIONAL, basis=CHOSEN + " (핀에 끼움)", critical=True),
        pattern("m3", 4, 2.5, 2 * c.r_out_pcd, f"4× M3 관통 (하지 Ø2.5), PCD {2 * c.r_out_pcd:g}, 위상 22.5°",
                phase=22.5, depth=t, cad=2.5),
        gtol("parallel", "양면 평행도", 0.01),
        Dim("torque", "gtol", 0.6, "칼라 M3 조임 토크 N·m", "0.6", PROVISIONAL, f"{RD} 8절 (체결력 1.2 kN 제한)", True),
    ]
    notes = [
        "재질 Al 7075-T651. 출력 베어링 내륜 하면을 받는다.",
        "M3 는 플랜지 캡 위에서 체결한다. 물림 2.5 (모따기 0.5 제외). 토크 0.6 N·m 이하.",
    ]
    if joint == "J2":
        notes.append("외경은 61816 어깨값 추정에서 정했다. 베어링 제조사 표 확인 후 확정.")
    return Part(f"AM-{joint.lower()}-08", joint, f"{joint} 출력 칼라", "Al 7075-T651", AL_ANODIZE, "CNC 선반·머시닝",
                [("출력 칼라", _shape(sj.make_output_collar(c, p), 0))], dims, notes, "A = 한쪽 면, B = 핀 구멍 PCD 중심")


def pin_bushes(joint: str) -> Part:
    """출력 핀 강 부시 (BOM AM-j2-13, M3 2026-11-08 잠정). 플랜지 도면 (AM-jx-07) 몸체 2 와 같은 형상, 단품 도면."""
    p = _params(joint)
    c = p.cyc
    L = p.out_pin_seat + 0.4
    bush = sj.make_pin_bushes(c, p).val().Solids()[0].translate(cq.Vector(-c.r_out_pcd, 0, -p.out_lift))
    dims = [
        dia("bush_od", p.pin_bush_od, (0, L), "k6", PROVISIONAL, CHOSEN + " (플랜지 Ø10 H7 에 압입 + Loctite 638)",
            True, label=f"바깥 Ø{p.pin_bush_od:g} k6"),
        dia("bush_id", c.d_out_pin, (0, L), status=PROVISIONAL, critical=True,
            basis=CHOSEN + " (핀 Ø8 m6 ↔ 죔새 최대 10 µm, cycloid_check 부시 원주 응력)",
            label=f"안 Ø{c.d_out_pin:g}", tol="+0.015 / +0.005"),
        length("bush_l", 0, L, tol="0 / -0.1", status=PROVISIONAL, basis=CHOSEN + " (플랜지 막힘 구멍 깊이와 같음)",
               critical=True, label=f"길이 {L:g}"),
        gtol("coax", "안지름 ↔ 바깥지름 동축도 Ø", 0.005),
    ]
    notes = [
        f"재질 {sj.PIN_BUSH_MATERIAL}, HRC 58~62. 담금질 뒤 안·바깥 지름 연삭.",
        f"플랜지 (AM-{joint.lower()}-07) Ø{p.pin_bush_od:g} H7 구멍에 Loctite 638 로 압입한다. 끼워맞춤 {sj.PIN_BUSH_FIT}.",
        "양 끝 모서리 C0.2. 압입 쪽 바깥 모서리는 R0.3 안내 모따기.",
    ]
    return Part(f"AM-{joint.lower()}-13", joint, f"{joint} 출력 핀 부시", "SUJ2 담금질 (잠정)", "처리 없음, 방청유",
                "선반 + 열처리 + 연삭", [("핀 부시", bush)], dims, notes, "A = 바깥지름 축")


def prestage_adapter() -> Part:
    p = sj.ShoulderParams()
    g, t = p.prestage, p.prestage_adapter_t
    side = sj.PRESTAGE_ADAPTER_SIDE
    sq_pcd = math.hypot(*sj.NEMA23_HOLES[0]) * 2
    dims = [
        Dim("side", "bbox", side, f"{side:g} □ (모서리 C4)", "", CONFIRMED, CAD, False, z=(0.0, t), axis="x"),
        dia("boss", sj.MOTOR_BOSS_D, (t, t + sj.MOTOR_BOSS_H), "g6", PROVISIONAL,
            CHOSEN + " (캐리어 리세스 H7 에 동심)", True),
        dia("through", sj.SLEEVE_OD + 2.0, (g.pilot_h, t + sj.MOTOR_BOSS_H)),   # 인로 바닥 ~ 보스 상면
        dia("pilot", g.pilot_d, (0, g.pilot_h), "H7", PROVISIONAL, CHOSEN + " (기어 인로, 인로 치수 미확인)", True,
            cad=g.pilot_d + 0.05),
        length("thick", 0, t, tol="±0.02", status=PROVISIONAL, basis=f"{RD} 10.3 (기어 축 35 + 간극 1)", critical=True),
        length("boss_h", t, t + sj.MOTOR_BOSS_H),
        length("pilot_depth", 0, g.pilot_h),
        pattern("m5_top", 4, 4.2, sq_pcd, "4× M5 깊이 8, 하지 Ø4.2 깊이 10, 47.14 □ (J1 브라켓 체결)",
                phase=45.0, depth=10.0, basis=f"{RD} 10.3"),
        pattern("m5_bottom", 4, 4.2, g.bolt_pcd, f"4× M5 깊이 8, 하지 Ø4.2 깊이 10, PCD {g.bolt_pcd:g}, 0/90/180/270°",
                depth=10.0, status=PROVISIONAL, basis="TQEG23 출력면 PCD 미확인 (60 프레임 일반값)"),
        gtol("coax", "보스 ↔ 인로 동축도 Ø", 0.02, basis=f"{RD} 10.3 (잠정 0.02)"),
        gtol("parallel", "상·하면 평행도", 0.02),
    ]
    notes = [
        f"인로 Ø{g.pilot_d:g}×{g.pilot_h:g} 와 PCD {g.bolt_pcd:g} 는 유성 기어 도면 (TQEG23-G5-D10.pdf) 미확인 값이다. "
        "기어 도면 확인 전 가공하지 않는다.",
        "CAD 인로는 Ø40.05 로 그려져 있다. 도면 값을 따른다.",
        "보스가 입력 캐리어 리세스에 들어가 기어 ↔ 캠 동심을 맞춘다. 동축도 0.02 는 사슬 전체 목표다.",
    ]
    return Part("AM-01", "J2", "J2 유성 전단 어댑터판", "Al 6061-T6", AL_ANODIZE + " (보스·인로 마스킹)", "CNC 머시닝",
                [("어댑터판", _shape(sj.make_prestage_adapter(p), t))], dims, notes,
                "A = 하면 (기어 체결면), B = 인로 축", plan_from=1.0)


def input_sleeve() -> Part:
    p = sj.ShoulderParams()
    g, t = p.prestage, p.prestage_adapter_t
    z0 = sj.sleeve_bottom_z(p)
    dz = -z0
    z_end = -t + g.out_shaft_l + dz
    body_top = sj.SLEEVE_TOP_Z + dz
    stub_top = sj.MOTOR_SHAFT_L + dz
    key_x = g.out_shaft_d / 2 + sj.SLEEVE_KEY_T2
    dims = [
        dia("body", sj.SLEEVE_OD, (0, body_top)),
        dia("bore", g.out_shaft_d, (0, z_end), "H7", PROVISIONAL, CHOSEN + " (기어 출력축 Ø14)", True,
            cad=g.out_shaft_d + 0.02),
        dia("stub", p.motor_shaft_d, (body_top, stub_top), "g6", PROVISIONAL, CHOSEN + " (캠 보어 H7 + 접착)", True),
        length("body_l", 0, body_top),
        length("bore_depth", 0, z_end),
        length("total", 0, stub_top),
        Dim("key_t2", "plane", round(key_x, 4), f"키홈 바닥 (축 중심에서 {key_x:g})", "+0.1 / 0", CONFIRMED,
            f"{RD} 10.3 DIN 6885 A 5×5 허브 깊이 2.3", True, axis="x"),
        Dim("key_w", "plane", sj.SLEEVE_KEY_W / 2, f"키홈 폭 {sj.SLEEVE_KEY_W:g} JS9", fit_tol("JS9", 5.0),
            PROVISIONAL, CHOSEN + " (DIN 6885 일반)", True, axis="y"),
        gtol("coax", "스터브 ↔ 보어 동축도 Ø", 0.02),
    ]
    notes = [
        f"재질 S45C ({RD} 10.3). 처리 없음 + 방청유 (어댑터판 안쪽, 잠정).",
        "스터브 Ø8 에 D-컷 평면 7.5 (축에서 3.5), 스터브 끝에서 길이 15 (잠정). CAD 는 원형으로 그려져 있다.",
        "키 위 M4 세트 스크루 1개 (키홈 중앙 길이 위치, 잠정) 를 탭한다. CAD 에 없다.",
        f"끝판 두께 {body_top - z_end:g}. 보어 바닥 모서리 R0.4 이하.",
    ]
    return Part("AM-02", "J2", "J2 입력 슬리브", "S45C", "처리 없음, 방청유 (잠정)", "선반 + 키홈 (슬로터·와이어)",
                [("입력 슬리브", _shape(sj.make_input_sleeve(p), dz))], dims, notes,
                "A = 보어 Ø14 축", plan_from=-1.0)


def all_parts() -> List[Part]:
    parts: List[Part] = []
    for j in ("J2", "J3"):
        parts += [ring_housing(j), input_carrier(j), eccentric_cam(j), cam_spacers(j), cycloid_disc(j),
                  output_flange(j), output_collar(j)]
        if _params(j).pin_bush_od:
            parts.append(pin_bushes(j))
    parts += [prestage_adapter(), input_sleeve()]
    return parts


# 1단계 가공 줄 중 이 도면 세트 밖: 판재 DXF 가 있는 줄, 아직 도면이 없는 줄
PLATE_DXF = {"AM-04": "upper_plate_J2.dxf", "AM-05": "upper_plate_J3.dxf", "AM-08": "fore_plate_J3.dxf"}
NOT_DRAWN = {"AM-06": "가스 스프링 상완 앵커 — CAD 가 스페이서 + 핀 외형뿐 (나사 미정). 감속기 세트 밖"}


# ---------------------------------------------------------------------------
# 투영 (OCCT HLR, TechDraw 와 같은 엔진)
# ---------------------------------------------------------------------------
def _edge_pts(edge, defl: float = 0.02) -> np.ndarray:
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.GCPnts import GCPnts_QuasiUniformDeflection
    from OCP.BRepLib import BRepLib
    BRepLib.BuildCurves3d_s(edge, 1e-6)
    cur = BRepAdaptor_Curve(edge)
    d = GCPnts_QuasiUniformDeflection(cur, defl, cur.FirstParameter(), cur.LastParameter())
    if not d.IsDone() or d.NbPoints() < 2:
        a, b = cur.Value(cur.FirstParameter()), cur.Value(cur.LastParameter())
        return np.array([[a.X(), a.Y()], [b.X(), b.Y()]])
    return np.array([[cur.Value(d.Parameter(i)).X(), cur.Value(d.Parameter(i)).Y()]
                     for i in range(1, d.NbPoints() + 1)])


def _edges_of(shape) -> list:
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopoDS import TopoDS
    out = []
    if shape is None or shape.IsNull():
        return out
    ex = TopExp_Explorer(shape, TopAbs_EDGE)
    while ex.More():
        out.append(TopoDS.Edge_s(ex.Current()))
        ex.Next()
    return out


def hlr(shape: cq.Shape, direction, xdir, hidden: bool = False):
    """(보이는 선, 숨은 선) 2D 점열. direction 은 보는 사람 쪽, 화면 x = xdir, y = direction × xdir."""
    from OCP.HLRAlgo import HLRAlgo_Projector
    from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    algo = HLRBRep_Algo()
    algo.Add(shape.wrapped)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*direction), gp_Dir(*xdir))))
    algo.Update()
    algo.Hide()
    h = HLRBRep_HLRToShape(algo)
    vis = [_edge_pts(e) for s in (h.VCompound(), h.OutLineVCompound()) for e in _edges_of(s)]
    hid = [_edge_pts(e) for s in (h.HCompound(), h.OutLineHCompound()) for e in _edges_of(s)] if hidden else []
    return vis, hid


def _wire_pts(wire) -> np.ndarray:
    from OCP.BRepAdaptor import BRepAdaptor_CompCurve
    from OCP.GCPnts import GCPnts_QuasiUniformDeflection
    cur = BRepAdaptor_CompCurve(wire.wrapped)
    d = GCPnts_QuasiUniformDeflection(cur, 0.02, cur.FirstParameter(), cur.LastParameter())
    return np.array([[cur.Value(d.Parameter(i)).X(), cur.Value(d.Parameter(i)).Z()]
                     for i in range(1, d.NbPoints() + 1)])


def section_view(shape: cq.Shape):
    """XZ 평면 단면 (-Y 에서 봄, y ≥ 0 반쪽). (보이는 선, 단면 다각형 [(외곽, [구멍…])])."""
    big = 1000.0
    half = shape.intersect(cq.Solid.makeBox(2 * big, big, 2 * big, cq.Vector(-big, 0, -big)))
    vis, _ = hlr(half, (0, -1, 0), (1, 0, 0))
    polys = []
    for f in half.Faces():
        if f.geomType() != "PLANE" or abs(abs(f.normalAt().y) - 1) > 1e-6 or abs(f.Center().y) > 1e-6:
            continue
        polys.append((_wire_pts(f.outerWire()), [_wire_pts(w) for w in f.innerWires()]))
    return vis, polys


# ---------------------------------------------------------------------------
# 도면 그리기 (A3 가로, 단위 = 종이 mm)
# ---------------------------------------------------------------------------
PAGE = (420.0, 297.0)
REG_SECTION = (15.0, 100.0, 245.0, 280.0)
REG_PLAN = (252.0, 118.0, 410.0, 282.0)
REG_TABLE = (252.0, 54.0, 410.0, 114.0)
REG_NOTES = (15.0, 12.0, 245.0, 95.0)
REG_TITLE = (252.0, 12.0, 410.0, 50.0)
SCALES = (10.0, 5.0, 2.0, 1.0, 0.5, 0.2)
LW, LW_THIN = 0.5, 0.25
FS = 6.0


def _setup_mpl():
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import font_manager, rcParams
    for f in ("C:/Windows/Fonts/malgun.ttf", "/mnt/c/Windows/Fonts/malgun.ttf"):
        if Path(f).exists():
            font_manager.fontManager.addfont(f)
            rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
            break
    rcParams["pdf.fonttype"] = 42
    rcParams["hatch.linewidth"] = 0.2


def _scale_label(s: float) -> str:
    return f"{s:g}:1" if s >= 1 else f"1:{1 / s:g}"


def _pick_scale(w: float, h: float, aw: float, ah: float) -> float:
    for s in SCALES:
        if w * s <= aw and h * s <= ah:
            return s
    return SCALES[-1]


def _bbox(lines: Sequence[np.ndarray]) -> Tuple[float, float, float, float]:
    allp = np.vstack(lines)
    return allp[:, 0].min(), allp[:, 0].max(), allp[:, 1].min(), allp[:, 1].max()


def _arrow(ax, p, q):
    ax.annotate("", xy=q, xytext=p, arrowprops=dict(arrowstyle="<|-|>", lw=LW_THIN, mutation_scale=4,
                                                     shrinkA=0, shrinkB=0, color="k"))


def _draw_section(ax, part: Part, body: int, region, title: str):
    from matplotlib.patches import PathPatch
    from matplotlib.path import Path as MPath
    shape = part.bodies[body][1]
    vis, polys = section_view(shape)
    x0, x1, z0, z1 = _bbox(vis)
    ddims = [d for d in part.dims if d.body == body and (d.kind in ("dia", "radial") or (d.kind == "bbox" and d.axis == "x"))]
    ldims = [d for d in part.dims if d.body == body and d.kind == "len"]
    mt, mr = 9 + 5.5 * len(ddims), 8 + 6.5 * len(ldims)
    rx0, ry0, rx1, ry1 = region
    s = _pick_scale(x1 - x0, z1 - z0, rx1 - rx0 - mr - 4, ry1 - ry0 - mt - 8)
    ox = rx0 + (rx1 - rx0 - mr - s * (x1 - x0)) / 2 - s * x0
    oy = ry0 + 6 + (ry1 - ry0 - mt - 8 - s * (z1 - z0)) / 2 - s * z0
    T = lambda x, z: (ox + s * x, oy + s * z)
    for poly, holes in polys:
        verts, codes = [], []
        for k, ring in enumerate([poly] + holes):
            ring = ring if (k == 0) == (_area(ring) > 0) else ring[::-1]
            pts = [T(x, z) for x, z in ring]
            verts += pts + [pts[0]]
            codes += [MPath.MOVETO] + [MPath.LINETO] * (len(pts) - 1) + [MPath.CLOSEPOLY]
        ax.add_patch(PathPatch(MPath(verts, codes), facecolor="none", edgecolor="none", hatch="/////", lw=0))
    for ln in vis:
        ax.plot(*zip(*[T(x, z) for x, z in ln]), color="k", lw=LW, solid_capstyle="round")
    # 중심선
    ax.plot(*zip(T(0, z0 - 3 / s), T(0, z1 + 3 / s)), color="k", lw=LW_THIN, ls=(0, (8, 2, 1, 2)))
    top = T(0, z1)[1]
    for i, d in enumerate(sorted(ddims, key=lambda d: d.nominal)):
        y = top + 7 + 5.5 * i
        cx = d.center[0]
        a, b = T(cx - d.nominal / 2, d.z[1]), T(cx + d.nominal / 2, d.z[1])
        for q in (a, b):
            ax.plot([q[0], q[0]], [q[1] + 0.8, y + 1.2], color="k", lw=LW_THIN)
        _arrow(ax, (a[0], y), (b[0], y))
        ax.text((a[0] + b[0]) / 2, y + 0.5, d.text, ha="center", va="bottom", fontsize=FS - 0.5,
                color="#b00000" if d.critical else "k")
    right = T(x1, 0)[0]
    for i, d in enumerate(sorted(ldims, key=lambda d: d.nominal)):
        x = right + 6 + 6.5 * i
        a, b = T(x1, d.z[0]), T(x1, d.z[1])
        for q in (a, b):
            ax.plot([q[0] + 0.8, x + 1.2], [q[1], q[1]], color="k", lw=LW_THIN)
        _arrow(ax, (x, a[1]), (x, b[1]))
        ax.text(x - 0.6, (a[1] + b[1]) / 2, d.text, ha="right", va="center", rotation=90, fontsize=FS - 0.5,
                color="#b00000" if d.critical else "k")
    ax.text((rx0 + rx1 - mr) / 2, ry0 - 1, f"{title}  {_scale_label(s)}", ha="center", va="top", fontsize=FS + 1.5,
            weight="bold")


def _area(r: np.ndarray) -> float:
    x, y = r[:, 0], r[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


KEY_KO = {
    "seat": "베어링 시트", "bore": "보어", "od": "외경", "journal": "저널", "pocket": "지지 B 포켓",
    "recess": "보스 리세스", "hub": "허브 (지지 A)", "lobe1": "로브 #1", "lobe2": "로브 #2", "ecc": "편심",
    "pin_pockets": "링 핀 포켓", "pin_holes": "출력 핀 구멍", "out_holes": "출력 홀", "m6": "M6 탭",
    "a_bore": "A 보어", "b_bore": "B 보어", "a_t": "A 두께", "b_t": "B 두께", "ecc_a": "A 편심", "ecc_b": "B 편심",
    "t": "두께", "boss": "보스", "pilot": "기어 인로", "thick": "판 두께", "stub": "스터브", "key_t2": "키홈 깊이",
    "key_w": "키홈 폭", "bush_od": "핀 부시 바깥", "bush_id": "핀 부시 안", "bush_l": "핀 부시 길이",
}
CALLOUTS = "①②③④⑤⑥⑦⑧"


def _draw_plan(ax, part: Part, body: int, region, title: str, callout_start: int) -> List[str]:
    from matplotlib.patches import Circle
    shape = part.bodies[body][1]
    k = part.plan_from
    vis, hid = hlr(shape, (0, 0, k), (1, 0, 0), hidden=part.plan_hidden)
    x0, x1, y0, y1 = _bbox(vis)
    pats = [d for d in part.dims if d.body == body and d.kind == "pattern"]
    rx0, ry0, rx1, ry1 = region
    legend_h = 4.2 * len(pats) + 2
    s = _pick_scale(x1 - x0, y1 - y0, rx1 - rx0 - 8, ry1 - ry0 - legend_h - 12)
    cx_p, cy_p = (rx0 + rx1) / 2, ry0 + legend_h + 6 + (ry1 - ry0 - legend_h - 12) / 2
    ox, oy = cx_p - s * (x0 + x1) / 2, cy_p - s * (y0 + y1) / 2
    T = lambda x, y: (ox + s * x, oy + s * y)
    for ln in hid:
        ax.plot(*zip(*[T(*q) for q in ln]), color="0.35", lw=LW_THIN, ls=(0, (3, 1.5)))
    for ln in vis:
        ax.plot(*zip(*[T(*q) for q in ln]), color="k", lw=LW, solid_capstyle="round")
    ext = 3 / s
    for a, b in (((x0 - ext, 0), (x1 + ext, 0)), ((0, y0 - ext), (0, y1 + ext))):
        ax.plot(*zip(T(*a), T(*b)), color="k", lw=LW_THIN, ls=(0, (8, 2, 1, 2)))
    # 단면 위치 표시 (XZ 평면 = 화면 가로 중심선)
    for xa, ha in ((x0 - ext, "right"), (x1 + ext, "left")):
        ax.text(*T(xa, 0), " A ", ha=ha, va="center", fontsize=FS + 1, weight="bold")
    legend = []
    for i, d in enumerate(pats):
        n = callout_start + i
        sign = 1 if k > 0 else -1     # -Z 에서 보면 화면 y = -Y
        r = d.pcd / 2
        circ = Circle(T(0, 0), r * s, fill=False, lw=LW_THIN, ls=(0, (8, 2, 1, 2)))
        ax.add_patch(circ)
        ang = math.radians(d.phase)
        hx, hy = r * math.cos(ang), sign * r * math.sin(ang)
        tx, ty = T(hx, hy)
        lab_ang = ang + math.radians(15 + 25 * i)
        lx, ly = T((r + d.nominal + 6 / s) * math.cos(lab_ang), sign * (r + d.nominal + 6 / s) * math.sin(lab_ang))
        ax.plot([tx, lx], [ty, ly], color="k", lw=LW_THIN)
        ax.text(lx, ly, CALLOUTS[n], ha="center", va="center", fontsize=FS + 1, color="#b00000" if d.critical else "k",
                bbox=dict(boxstyle="circle,pad=0.05", fc="white", ec="none"))
        legend.append(f"{CALLOUTS[n]} {d.text}")
    for i, t in enumerate(legend):
        ax.text(rx0, ry0 + legend_h - 4.2 * (i + 1), t, fontsize=FS - 0.5, va="bottom")
    view = "+Z" if k > 0 else "-Z"
    ax.text(cx_p, ry1, f"{title} ({view} 에서 봄)  {_scale_label(s)}", ha="center", va="top", fontsize=FS + 1.5,
            weight="bold")
    return legend


def _table(ax, part: Part):
    rx0, ry0, rx1, ry1 = REG_TABLE
    rows = [d for d in part.dims if d.critical]
    cols = [("항목", 0.0), ("규격", 0.36), ("근거", 0.62), ("상태", 0.92)]
    h = min(5.6, (ry1 - ry0 - 8) / max(1, len(rows)))
    w = rx1 - rx0
    ax.text(rx0, ry1, "핵심 끼워맞춤·공차 (빨간 치수, * = 잠정)", fontsize=FS + 1, weight="bold", va="top")
    y = ry1 - 6
    for name, fx in cols:
        ax.text(rx0 + fx * w + 0.6, y, name, fontsize=FS, weight="bold", va="center")
    ax.plot([rx0, rx1], [y - h / 2, y - h / 2], color="k", lw=LW_THIN)
    fs = FS - 0.8 if h < 5 else FS - 0.5
    for d in rows:
        y -= h
        spec = d.text.replace("*", "")
        if d.kind == "gtol":
            spec = d.tol
        elif d.kind == "pattern":
            spec = d.label.split(",")[0] + (f" ({d.tol})" if d.tol else "")
        item = d.label if d.kind == "gtol" else KEY_KO.get(d.key, d.key)
        for txt, (_, fx) in zip((item, spec, d.basis, d.status), cols):
            ax.text(rx0 + fx * w + 0.6, y, _clip(txt, 46 if fx < 0.3 else 34), fontsize=fs, va="center")
        ax.plot([rx0, rx1], [y - h / 2, y - h / 2], color="0.6", lw=0.15)


def _clip(t: str, n: int) -> str:
    return t if len(t) <= n else t[: n - 1] + "…"


def _notes(ax, part: Part):
    rx0, ry0, rx1, ry1 = REG_NOTES
    gen = [
        f"일반 공차 {GENERAL_TOL} (확정 요구 K2, 등급 선택 잠정). 단위 mm. 제3각법.",
        "지시 없는 모서리 C0.3, 버 제거. 지시 없는 면 Ra 3.2.",
        f"데이텀: {part.datums}.",
        "빨간 치수와 오른쪽 표 항목은 검사 성적서 (3차원 측정) 를 요청한다.",
        f"STEP ({part.id}.step) 은 참고 형상이다. 치수·공차는 이 도면이 우선한다.",
    ]
    if part.joint == "J3":   # j1_params 는 J3 감속부를 그대로 쓴다 (shoulder_joint.j1_params)
        gen.append(f"3단계 J1 세트 ({part.id.replace('j3', 'j1')}) 는 같은 부품이다. 그 수량은 이 견적에 넣지 않는다.")
    lines = gen + part.notes
    ax.text(rx0, ry1, "주기", fontsize=FS + 1, weight="bold", va="top")
    y = ry1 - 5.5
    import textwrap
    for i, t in enumerate(lines, 1):
        wrapped = textwrap.wrap(t, 92)
        for j, w in enumerate(wrapped):
            ax.text(rx0 + (0 if j == 0 else 4), y, (f"{i}. " if j == 0 else "") + w, fontsize=FS - 0.3, va="top")
            y -= 3.4
        if y < ry0:
            break


def _title(ax, part: Part, sheet: str):
    from matplotlib.patches import Rectangle
    rx0, ry0, rx1, ry1 = REG_TITLE
    ax.add_patch(Rectangle((rx0, ry0), rx1 - rx0, ry1 - ry0, fill=False, lw=LW))
    r = part.row
    fields = [
        ("품명", part.name), ("부품 ID (BOM)", part.id),
        ("재질", part.material), ("BOM 사양", r.part),
        ("수량", f"{r.qty} / {part.joint} 1세트 (1단계 {r.qty})"), ("표면처리", _clip(part.treatment, 40)),
        ("가공", part.process), ("일반 공차", GENERAL_TOL),
        ("도면 번호", f"OR-K2-{part.id}"), ("개정 / 날짜", f"{REV} / {DATE}  견적용 (잠정)"),
    ]
    rows = (len(fields) + 1) // 2
    h = (ry1 - ry0) / rows
    w = (rx1 - rx0) / 2
    for i, (k, v) in enumerate(fields):
        cx, cy = rx0 + (i % 2) * w, ry1 - (i // 2 + 1) * h
        ax.add_patch(Rectangle((cx, cy), w, h, fill=False, lw=LW_THIN))
        ax.text(cx + 0.8, cy + h - 0.6, k, fontsize=FS - 1.8, va="top", color="0.3")
        ax.text(cx + 0.8, cy + 0.9, _clip(v, 44), fontsize=FS - 0.2, va="bottom",
                weight="bold" if k in ("품명", "부품 ID (BOM)") else "normal")
    ax.text(rx1, ry0 - 1.5, f"과수원 로봇 팔 J2·J3 감속기 가공 세트 (WBS K2)  {sheet}", fontsize=FS - 1, ha="right",
            va="top")


def draw(part: Part, sheet: str):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig = plt.figure(figsize=(PAGE[0] / 25.4, PAGE[1] / 25.4))
    ax = fig.add_axes((0, 0, 1, 1))
    ax.set_xlim(0, PAGE[0])
    ax.set_ylim(0, PAGE[1])
    ax.set_aspect("equal")
    ax.axis("off")
    ax.add_patch(Rectangle((10, 8), PAGE[0] - 20, PAGE[1] - 13, fill=False, lw=0.7))
    nb = len(part.bodies)
    sx0, sy0, sx1, sy1 = REG_SECTION
    px0, py0, px1, py1 = REG_PLAN
    callout = 0
    for b, (label, _) in enumerate(part.bodies):
        sw, pw = (sx1 - sx0) / nb, (px1 - px0) / nb
        _draw_section(ax, part, b, (sx0 + b * sw, sy0, sx0 + (b + 1) * sw, sy1), f"단면 A–A {label if nb > 1 else ''}")
        callout += len(_draw_plan(ax, part, b, (px0 + b * pw, py0, px0 + (b + 1) * pw, py1),
                                  f"정면도 {label if nb > 1 else ''}", callout))
    _table(ax, part)
    _notes(ax, part)
    _title(ax, part, sheet)
    return fig


# ---------------------------------------------------------------------------
# 내보내기
# ---------------------------------------------------------------------------
def export(out: Path = OUT, parts: Optional[List[Part]] = None) -> List[Path]:
    _setup_mpl()
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    out.mkdir(parents=True, exist_ok=True)
    parts = parts if parts is not None else all_parts()
    written = []
    with PdfPages(out / SET_PDF) as book:
        for i, part in enumerate(parts, 1):
            sheet = f"{i}/{len(parts)}"
            fig = draw(part, sheet)
            fig.savefig(out / f"{part.id}.pdf")
            book.savefig(fig)
            plt.close(fig)
            shapes = [s for _, s in part.bodies]
            comp = shapes[0] if len(shapes) == 1 else cq.Compound.makeCompound(shapes)
            cq.exporters.export(cq.Workplane().add(comp), str(out / f"{part.id}.step"))
            if part.id.endswith("-06"):
                cq.exporters.exportDXF(cq.Workplane("XY").add(comp).section(part.bodies[0][1].BoundingBox().zlen / 2),
                                       str(out / f"{part.id}.dxf"))
            (out / f"{part.id}.json").write_text(json.dumps(part.manifest(), ensure_ascii=False, indent=1),
                                                 encoding="utf-8")
            written.append(out / f"{part.id}.pdf")
    index = ["부품 ID\t관절\t품명\t재질\t수량/세트\t파일"]
    index += [f"{p.id}\t{p.joint}\t{p.name}\t{p.material}\t{p.qty}\t{', '.join(p.manifest()['files'])}" for p in parts]
    index += ["", f"묶음: {SET_PDF}", "판재 DXF (output/dxf): " + ", ".join(f"{k} {v}" for k, v in PLATE_DXF.items()),
              "도면 없음: " + "; ".join(f"{k} {v}" for k, v in NOT_DRAWN.items())]
    (out / "index.txt").write_text("\n".join(index) + "\n", encoding="utf-8")
    return written


if __name__ == "__main__":
    for f in export():
        print(f.relative_to(ROOT))
