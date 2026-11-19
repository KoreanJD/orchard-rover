"""가공품 견적용 도면 (WBS K2). 1단계 J2·J3 감속기 (견적 4번), 2단계 구동 유닛·서스펜션 피벗, 3단계 J1·손목.

부품마다 output/drawings/ 에 다음을 쓴다.

- `<ID>.pdf`  : A3 도면. 단면 A–A, 축 방향 정면도, 끼워맞춤·기하 공차 표, 주기, 표제란.
- `<ID>.step` : 같은 부품 3D (도면 기준면 Z=0 으로 옮긴 것).
- `<ID>.json` : 도면에 적은 핵심 치수 목록. tests/test_machining_drawings.py 가 이 값을 CAD 와 대조한다 (K2 `자동`).
- 디스크는 `<ID>.dxf` (치형 와이어 컷용 단면 윤곽) 도 쓴다.
- 단계별 묶음 PDF (`SET_PDFS`): `J2_J3_reducer_set.pdf` (1단계), `stage2_drive_suspension_set.pdf`,
  `stage3_j1_wrist_set.pdf`.

2·3단계 (2026-11-09, W2-i): 축이 Y·X 인 CAD 부품 (휠축, 피벗 축, 손목) 은 `_orient` 로 부품 축을 +Z 로 돌려 그린다.
치수는 rocker_bogie_params·base_joint·wrist_joint 파라미터에서 계산한다. wrist_joint.build_wrist 처럼 지역 상수로만
있는 값 (J4 하우징 보어 단 등) 은 CAD 형상에서 재어 (`_cyl_faces`) 도면에 옮긴다.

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

from orchard_rover import base_joint as bj
from orchard_rover import bom
from orchard_rover import rocker_bogie_cad as rbc
from orchard_rover import shoulder_joint as sj
from orchard_rover import wrist_joint as wj
from orchard_rover.rocker_bogie_params import BOGIE_BEARING, ROCKER_TRB, WHEEL_BEARING, WHEELS, SuspensionParams

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "output" / "drawings"
SET_PDF = "J2_J3_reducer_set.pdf"
SET_PDFS = {1: SET_PDF, 2: "stage2_drive_suspension_set.pdf", 3: "stage3_j1_wrist_set.pdf"}
SET_TITLE = {1: "과수원 로봇 팔 J2·J3 감속기 가공 세트", 2: "과수원 로봇 2단계 구동 유닛·서스펜션 가공 세트",
             3: "과수원 로봇 3단계 J1·손목 가공 세트"}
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
    # 2·3단계 (2026-11-09)
    ("j6", 25.0): (9, -4), ("N9", 8.0): (0, -36), ("g6", 60.0): (-10, -29), ("K7", 47.0): (7, -18),
    ("F7", 25.0): (41, 20), ("F7", 20.0): (41, 20),
    ("h6", 36.0): (0, -16), ("p6", 32.0): (42, 26), ("g6", 25.0): (-7, -20), ("H7", 36.0): (25, 0),
    ("H7", 32.0): (25, 0), ("h6", 20.0): (0, -13), ("h6", 12.0): (0, -11), ("H7", 5.0): (12, 0),
    ("H7", 65.0): (30, 0), ("H7", 42.0): (25, 0), ("k5", 50.0): (13, 2),
    ("k5", 12.0): (9, 1), ("H7", 31.5): (25, 0), ("H7", 6.0): (12, 0),
    # W3-c (2026-11-13): J1 출력축 인로, J5 요크 인로·6001 포켓, 손목 Ø8 D-보어
    ("H7", 50.0): (25, 0), ("h6", 50.0): (0, -16), ("g6", 46.0): (-9, -25), ("H7", 46.0): (25, 0),
    ("H7", 28.0): (21, 0), ("H7", 22.0): (21, 0),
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
    plane   : axis 에 수직인 평면 위치 (키홈 등). axis "x" 는 +값 하나, "y" 는 ±값 두 면, "y1" 은 y = 값 한 면
    holes   : 같은 지름 구멍이 pts (XY) 에 하나씩, 깊이 depth (원형 배열이 아닌 구멍군)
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
    pts: Tuple[Tuple[float, float], ...] = ()   # holes: 구멍 중심 (XY)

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


def holes(key, d, pts, label, depth=0.0, tol="", status=CONFIRMED, basis=CAD, critical=False, cad=None,
          body=0) -> Dim:
    return Dim(key, "holes", round(d, 4), label, tol, status, basis, critical, body, n=len(pts), depth=round(depth, 4),
               cad=cad, pts=tuple((round(x, 4), round(y, 4)) for x, y in pts))


def plane(key, axis, v, label, tol="", status=CONFIRMED, basis=CAD, critical=False, body=0) -> Dim:
    return Dim(key, "plane", round(v, 4), label, tol, status, basis, critical, body, axis=axis)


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
    rev: str = REV
    date: str = DATE

    @property
    def row(self) -> bom.Row:
        return next(r for r in bom.ROWS if r.id == self.id)

    @property
    def qty(self) -> int:
        return self.row.qty

    @property
    def stage(self) -> int:
        return self.row.stage

    def manifest(self) -> dict:
        r = self.row
        return {"id": self.id, "joint": self.joint, "name": self.name, "bom_item": r.item, "bom_part": r.part,
                "stage": r.stage, "qty_per_set": r.qty, "material": self.material, "treatment": self.treatment,
                "general_tolerance": GENERAL_TOL, "rev": self.rev, "date": self.date,
                "files": [f"{self.id}.pdf", f"{self.id}.step", *self.extra_files],
                "bodies": [b for b, _ in self.bodies],
                "dims": [asdict(d) for d in self.dims]}


def _shape(wp: cq.Workplane, dz: float) -> cq.Shape:
    vals = wp.vals()
    s = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    return s.translate(cq.Vector(0, 0, dz))


def _params(joint: str) -> sj.ShoulderParams:
    """J1 은 j1_params (감속부·모터가 J3 와 같음, 3단계)."""
    return {"J2": sj.ShoulderParams, "J3": sj.elbow_params, "J1": sj.j1_params}[joint]()


AL_ANODIZE = ("황산 아노다이징 15~25 µm + 봉공 (sealing-design 12절, 잠정). "
              "끼워맞춤면·나사부·접합면은 마스킹")
STEEL_INTERNAL = "처리 없음, 방청유 (감속기 안쪽, 그리스 보호. sealing-design 12절, 잠정)"
TORQUE = {"J2": 7.2, "J3": 5.8}   # 출력 플랜지 M6 조임 토크 N·m (reducer-design 8절, 잠정)
TORQUE["J1"] = TORQUE["J3"]       # J1 플랜지 = J3 플랜지 (j1_params). J1 출력축 M6 ×6, J3 값 준용 (잠정)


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
    d_cut = ("모터 23HS45-4204D-B200 축 D-컷 (판매처 컷 길이 15만 확인, 평면 깊이 미확인 → 잠정)" if joint in ("J1", "J3")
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
        Dim("torque", "gtol", TORQUE[joint],
            ("J1 출력축 (AM-24)" if joint == "J1" else "상완 측판") + " M6 조임 토크 N·m", f"{TORQUE[joint]:g}",
            PROVISIONAL, f"{RD} 8절 (탭 끊김 제한)" + (", J3 값 준용" if joint == "J1" else ""), True),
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


# ---------------------------------------------------------------------------
# 2·3단계 (W2-i, 2026-11-09): 구동 유닛·서스펜션 피벗 (2단계), J1·손목 (3단계)
# ---------------------------------------------------------------------------
REV23, DATE23 = "A", "2026-11-09"
RBS, DUD = "rocker-bogie-suspension", "drive-unit-design"
AL6061, AL7075 = "Al 6061-T6", "Al 7075-T651"
STEEL_EXPOSED = ("무전해 니켈 10~15 µm (노출 강 부품, sealing-design 12절, 잠정). 끼워맞춤 치수는 도금 후 값")
AL_HARD = ("경질 아노다이징 25~50 µm (잠정). 끼워맞춤면은 처리 후 치수 (가공 여유는 업체 지정) 또는 마스킹")
MISSING = "CAD 미반영 → 도면 주기로만 지시 (잠정)"


def _orient(obj, axis: str = "z", origin=(0.0, 0.0, 0.0), spin: float = 0.0) -> cq.Shape:
    """CAD 부품을 도면 좌표로: origin 을 원점으로 옮기고, 부품 축 axis 를 +Z 로 돌린다 (y: X 축 둘레 +90°,
    x: Y 축 둘레 -90°). 그 뒤 Z 둘레 spin° 돌리고 가장 낮은 면을 Z 0 에 둔다."""
    s = _shape(obj, 0) if isinstance(obj, cq.Workplane) else obj
    o = cq.Vector(0, 0, 0)
    s = s.translate(cq.Vector(*(-c for c in origin)))
    if axis == "y":
        s = s.rotate(o, cq.Vector(1, 0, 0), 90)
    elif axis == "x":
        s = s.rotate(o, cq.Vector(0, 1, 0), -90)
    if spin:
        s = s.rotate(o, cq.Vector(0, 0, 1), spin)
    return s.translate(cq.Vector(0, 0, -s.BoundingBox().zmin))


def _cyl_faces(shape: cq.Shape) -> List[Tuple[float, float, float, float, float]]:
    """(지름, 축 x, 축 y, zmin, zmax) — Z 축 원통면. CAD 지역 상수 (wrist_joint) 를 재는 데 쓴다."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    out = []
    for f in shape.Faces():
        if f.geomType() != "CYLINDER":
            continue
        cyl = BRepAdaptor_Surface(f.wrapped).Cylinder()
        if abs(abs(cyl.Axis().Direction().Z()) - 1) > 1e-9:
            continue
        loc, bb = cyl.Location(), f.BoundingBox()
        out.append((round(2 * cyl.Radius(), 4), round(loc.X(), 4), round(loc.Y(), 4), round(bb.zmin, 4),
                    round(bb.zmax, 4)))
    return out


def _span(shape: cq.Shape, d: float, center=(0.0, 0.0), z_in=(-1e9, 1e9)) -> Tuple[float, float]:
    """지름 d, 축 center 원통면이 z_in 안에서 차지하는 Z 구간 (조각을 합침)."""
    hits = [c for c in _cyl_faces(shape) if abs(c[0] - d) < 1e-3 and math.hypot(c[1] - center[0], c[2] - center[1])
            < 1e-3 and c[3] > z_in[0] - 1e-3 and c[4] < z_in[1] + 1e-3]
    assert hits, f"Ø{d} 원통면 없음"
    return min(h[3] for h in hits), max(h[4] for h in hits)


def _plane_zs(shape: cq.Shape, axis: str = "z") -> List[float]:
    i = "xyz".index(axis)
    return sorted({round(f.Center().toTuple()[i], 4) for f in shape.Faces()
                   if f.geomType() == "PLANE" and abs(abs(f.normalAt().toTuple()[i]) - 1) < 1e-9})


# ---- 2단계: 구동 유닛 ------------------------------------------------------
def wheel_shaft() -> Part:
    """DR-06 휠축 (F 전방 ×2, 보기 M·R ×4 길이가 다름 → 몸체 2)."""
    p = SuspensionParams()
    d = p.derived
    r, bw = p.wheel_shaft_d / 2, WHEEL_BEARING["width"]
    out_end = d["y_fork_in"] + p.plate_t                    # 바깥 끝 = 전폭 끝 (Y 591)
    bodies, dims, notes_z = [], [], []
    for b, (key, name, n) in enumerate((("F", "전방 F", 2), ("M", "보기 M·R", 4))):
        y0, L = rbc.wheel_shaft_span(p, key)
        bodies.append((f"휠축 {name} ×{n}", _orient(rbc.make_wheel_shaft(p, L), "y", spin=90.0)))
        kc = L - (out_end - d["y_wheel_c"])                  # 키홈 중심 = 휠 중심
        z_bi = rbc.inner_support_y(p, key) + p.wb_lip_t - y0
        z_bo = out_end - p.wb_lip_t - bw - y0
        dims += [
            dia(f"od_{key}", p.wheel_shaft_d, (0, L), "j6", PROVISIONAL,
                CHOSEN + " (6005 내륜 회전 하중·가벼운 하중, 베어링을 축 따라 끼움)", True, body=b),
            dia(f"bore_{key}", p.wheel_shaft_bore, (0, L), status=PROVISIONAL, basis=f"{DUD} 14절 R6 중공 건드릴",
                body=b, label=f"Ø{p.wheel_shaft_bore:g} 관통 (건드릴)"),
            length(f"L_{key}", 0, L, tol="0 / -0.2", status=PROVISIONAL, critical=True, body=b,
                   basis=CHOSEN + f" (바깥 끝 = 전폭 끝 Y {out_end:g})", label=f"전장 {L:g}"),
            length(f"key_{key}", kc - p.wheel_key_len / 2, kc + p.wheel_key_len / 2, body=b,
                   label=f"키홈 {p.wheel_key_len:g} (바깥 끝에서 {L - kc - p.wheel_key_len / 2:g})"),
            plane(f"key_t1_{key}", "x", r - p.wheel_key_t1, f"키홈 바닥 (축 중심에서 {r - p.wheel_key_t1:g})",
                  "+0.2 / 0", CONFIRMED, f"JIS B 1301 {p.wheel_key_b:g}×7 축 홈 t1 {p.wheel_key_t1:g}", True, body=b),
            plane(f"key_w_{key}", "y", p.wheel_key_b / 2, f"키홈 폭 {p.wheel_key_b:g} N9", fit_tol("N9", p.wheel_key_b),
                  PROVISIONAL, CHOSEN + " (JIS B 1301 보통형 축 홈)", True, body=b),
        ]
        notes_z.append(f"{name}: 커플링 물림 0~{p.wheel_shaft_in:g}, 6005 자리 {z_bi:g}~{z_bi + bw:g} (고정 측) · "
                       f"{z_bo:g}~{z_bo + bw:g} (바깥), 키홈 {kc - p.wheel_key_len / 2:g}~{kc + p.wheel_key_len / 2:g}")
    dims.append(gtol("runout", "6005 자리 원주 흔들림 (두 자리 공통 축 A–B)", 0.01))
    notes = [
        f"재질 S45C 조질 (σy {p.wheel_shaft_yield:g} 가정, {DUD} 6절, 잠정). 처리 무전해 니켈 (BOM DR-06).",
        "Z 위치 (축 안쪽 끝 = 커플링 쪽 Z 0): " + " / ".join(notes_z) + ".",
        f"키 {p.wheel_key_b:g}×7×{p.wheel_key_len:g} (S45C) 는 휠 키 허브 (DR-10) 와 짝이다. 키홈 끝은 엔드밀 R 끝 허용.",
        "멈춤링 홈 (6005 축방향 위치) 은 " + MISSING + ": 바깥 6005 바깥 면·안쪽 6005 안쪽 면에 축용 C형 멈춤링 "
        "(STW25 상당) 홈. 홈 위치·폭 확정 전에는 홈 없이 견적한다.",
        f"커플링 쪽 축 끝 (0~{p.wheel_shaft_in:g}) 의 체결 (키·클램프) 은 커플링 품번 미선정이라 미정 (잠정).",
    ]
    return Part("DR-06", "구동", "휠축 Ø25 중공 (F·M·R)", "S45C 조질 (잠정)", STEEL_EXPOSED,
                "선반 + 건드릴 + 키홈 밀링 + 6005 자리 연삭", bodies, dims, notes,
                "A·B = 두 6005 자리 축, 키홈은 +X 방향", rev=REV23, date=DATE23)


def wheel_bearing_housing() -> Part:
    """DR-08 휠축 베어링 하우징 (안쪽 고정 측과 바깥 자유 측이 같은 부품, Y 반전 장착)."""
    p = SuspensionParams()
    t, ft, lip = p.plate_t, p.wb_flange_t, p.wb_lip_t
    h = t + ft
    od = WHEEL_BEARING["od"]
    dims = [
        dia("body", p.wb_body_d, (0, t), "g6", PROVISIONAL, CHOSEN + " (판 구멍 H7, rocker_bogie_cad._wheel_seat)",
            True),
        dia("flange", p.wb_flange_d, (t, h)),
        dia("lip", p.wb_lip_d, (0, lip), label=f"립 안지름 Ø{p.wb_lip_d:g}"),
        dia("seat", od, (lip, h), "K7", PROVISIONAL, CHOSEN + f" (6005 외륜 정지 하중, Al 하우징 -10~50 °C 헐거움 보정, "
            f"{DUD} 14.3 확인)", True),
        length("height", 0, h),
        length("body_t", 0, t, basis=f"판 두께 plate_t {t:g} (보기 판은 10 + 자리 스페이서 2)"),
        length("lip_t", 0, lip, tol="±0.02", status=PROVISIONAL, basis=CHOSEN + " (6005 축방향 위치)", critical=True,
               label=f"립 {lip:g}"),
        pattern("m5", 4, 5.5, p.wb_bolt_pcd, f"4× Ø5.5 관통 (M5), PCD {p.wb_bolt_pcd:g}, 위상 45°", phase=45.0,
                depth=ft),
        gtol("seat_coax", "시트 ↔ 몸통 동축도 Ø", 0.02),
        gtol("flange_perp", "플랜지 면 ↔ 시트 축 직각도", 0.02),
    ]
    notes = [
        f"재질 7075 (BOM DR-08 'Al 7075-T6', {DUD} 14절 R5, 잠정). CAD docstring 의 '강' 은 R5 이전 값이다.",
        "안쪽 지지 (고정 측) 는 립이 차체 쪽, 바깥 지지 (자유 측) 는 Y 반전해 립이 바깥이다. 같은 부품 12개.",
        f"M5 ×4 는 포크·보기 외측 판 탭 또는 보기 판 → 어댑터 링 관통 볼트 (rocker_bogie_cad._wheel_seat).",
        f"시트 Ø{od:g} 는 처리 후 치수다. 경질 아노다이징 두께만큼 가공 여유를 업체가 정한다.",
    ]
    return Part("DR-08", "구동", "휠축 베어링 하우징 (6005)", "Al 7075-T6 (잠정)", AL_HARD, "CNC 선반",
                [("하우징", _orient(rbc.make_wheel_bearing_housing(p), "y"))], dims, notes,
                "A = 몸통 Ø60 축, B = 플랜지 면", plan_from=1.0, rev=REV23, date=DATE23)


def _wheel_spacer_lengths(p: SuspensionParams) -> Dict[float, int]:
    """휠축 스페이서 길이별 수량 (rocker_bogie_cad._drive_wheel_parts 와 같은 식): F 2 유닛, M·R 4 유닛 × 안·밖."""
    d, wdt, bw = p.derived, WHEELS[p.wheel_d]["width"], WHEEL_BEARING["width"]
    out: Dict[float, int] = {}
    for key, n in (("F", 2), ("M", 4)):
        y_bi = rbc.inner_support_y(p, key) + p.wb_lip_t
        y_bo = d["y_fork_in"] + p.plate_t - p.wb_lip_t - bw
        for L in (d["y_wheel_in"] - (y_bi + bw), y_bo - (d["y_wheel_in"] + wdt)):
            out[round(L, 4)] = out.get(round(L, 4), 0) + n
    return dict(sorted(out.items()))


def wheel_spacers() -> Part:
    """DR-09 휠축 스페이서 (베어링 내륜 ↔ 휠 허브, 축방향만)."""
    p = SuspensionParams()
    bodies, dims = [], []
    for b, (L, n) in enumerate(_wheel_spacer_lengths(p).items()):
        bodies.append((f"L{L:g} ×{n}", _orient(rbc.make_wheel_spacer(p, L), "y")))
        dims += [
            dia(f"od_{b}", p.wheel_spacer_d, (0, L), body=b),
            dia(f"bore_{b}", p.wheel_shaft_d, (0, L), "F7", PROVISIONAL, CHOSEN + " (축 j6 에 미끄럼)", True,
                cad=p.wheel_shaft_d + 0.02, body=b),
            length(f"L_{b}", 0, L, tol="±0.05", status=PROVISIONAL, basis=CHOSEN + " (휠 Y 위치 적층)", critical=True,
                   body=b, label=f"길이 {L:g}"),
        ]
    dims.append(gtol("parallel", "양 끝면 평행도", 0.02))
    notes = ["재질 Al 6061-T6 (BOM 'Al 선반', 잠정). 내륜만 누른다 (외경 Ø32 < 6005 내륜 어깨).",
             "CAD 보어는 Ø25.02 로 그려져 있다. 도면 F7 을 따른다.",
             "길이별 수량: " + ", ".join(f"L{L:g} ×{n}" for L, n in _wheel_spacer_lengths(p).items()) + "."]
    return Part("DR-09", "구동", "휠축 스페이서", AL6061 + " (잠정)", AL_ANODIZE, "선반", bodies, dims, notes,
                "A = 보어 축", rev=REV23, date=DATE23)


# ---- 2단계: 서스펜션 피벗 --------------------------------------------------
def pivot_clamp() -> Part:
    """CH-14 로커 피벗 클램프 (P2). 도면 Z = 원래 +Y (레일 바깥 쪽), Y = -원래 Z (피벗 축 높이 Y 0)."""
    p = SuspensionParams()
    rail, t_in, t_w = p.frame_profile, p.pivot_web_in_t, p.pivot_web_t
    zo = rail + p.pivot_lip_y                               # 레일 바깥 면 (원래 Y 0) 의 도면 Z
    z_top = p.z_frame_low_rail + rail / 2 - p.z_rocker_pivot
    z_rb = p.z_frame_low_rail - rail / 2 - p.z_rocker_pivot
    bolts = [(sx * x, -z) for x in p.pivot_tnut_x for sx in (1, -1) for z in (0.0, 2 * p.hfs5_slot_offset)]
    pins = [(sx * p.stop_pin_x, -p.hfs5_slot_offset) for sx in (1, -1)]
    cb = 5.5                                                # 자리파기 깊이 (make_pivot_clamp)
    dims = [
        Dim("len_x", "bbox", 2 * p.pivot_clamp_x, f"{2 * p.pivot_clamp_x:g} (레일 방향)", "", CONFIRMED, CAD, False,
            z=(0.0, zo + t_w), axis="x"),
        dia("head", p.spindle_head_d, (zo - 0.01, zo + t_in), "H7", PROVISIONAL, CHOSEN + " (축 머리 h6, 빠짐 방지)", True,
            label=f"Ø{p.spindle_head_d:g} H7 깊이 {t_in:g}"),
        dia("root", p.spindle_root_d, (zo + t_in, zo + t_w), "H7", PROVISIONAL,
            CHOSEN + f" (축 뿌리 p6 압입, {RBS} P2)", True),
        dia("boss", p.pivot_boss_d, (zo + t_in, zo + t_w), label=f"보스 Ø{p.pivot_boss_d:g}"),
        length("total", 0, zo + t_w),
        length("rail_w", p.pivot_lip_y, zo, tol="+0.1 / 0", status=PROVISIONAL, critical=True,
               basis=f"{RBS} P2 (받침·립 틈 0.1 이하, 심 조정)", label=f"레일 폭 자리 {rail:g}"),
        length("web", zo, zo + t_w, label=f"웹 {t_w:g}"),
        length("web_in", zo, zo + t_in, label=f"안쪽 층 {t_in:g}"),
        plane("seat_bot", "y1", -p.pivot_clamp_z_bot, f"받침 아랫면 (축 아래 {-p.pivot_clamp_z_bot:g})"),
        plane("rail_bot", "y1", -z_rb, f"레일 받침 면 (축 아래 {-z_rb:g})", "±0.05", PROVISIONAL,
              CHOSEN + " (레일 아랫면 접촉)", True),
        plane("lip_top", "y1", -(z_rb + p.pivot_lip_h), f"립 윗면 (축 아래 {-(z_rb + p.pivot_lip_h):g})"),
        plane("stop", "y1", -p.stop_z_low, f"로커 멈춤 면 (축 아래 {-p.stop_z_low:g})", "±0.1", PROVISIONAL,
              f"{RBS} 로커 멈춤 ±14°", True),
        plane("top", "y1", -z_top, f"윗면 (축 위 {z_top:g})"),
        holes("m5", 5.5, bolts, f"8× Ø5.5 관통 (M5 + HNTT5-5) + 자리파기 Ø9.5 깊이 {cb:g}, X ±{p.pivot_tnut_x[0]:g}·"
              f"±{p.pivot_tnut_x[1]:g}, 축 높이·축 위 {2 * p.hfs5_slot_offset:g}", depth=t_w - cb,
              basis=f"{RBS} P2 (레일 홈 2 줄)"),
        holes("m5_cb", 9.5, bolts, f"8× 자리파기 Ø9.5 깊이 {cb:g} (바깥 면)", depth=cb),
        holes("pins", p.stop_pin_d, pins, f"2× Ø{p.stop_pin_d:g} H7 관통 (평행 핀, 레일 가운데 리브), X ±{p.stop_pin_x:g}",
              depth=t_w, tol=fit_tol("H7", p.stop_pin_d), status=PROVISIONAL, critical=True,
              basis=CHOSEN + " (전후력을 핀이 받음, 프레임 구멍과 같은 위치)"),
        gtol("bore_coax", "머리 ↔ 뿌리 구멍 동축도 Ø", 0.01),
        gtol("bore_perp", "구멍 축 ↔ 면 A (레일 바깥 면 접촉) 직각도", 0.02),
        gtol("face_a_flat", "면 A·레일 받침 면 평탄도", 0.02),
    ]
    notes = [
        f"재질 {AL7075} (σy {p.pivot_clamp_yield:g} 보수값, {RBS} P2). 6061 대체 금지 (pivot_clamp_seat 면압).",
        "도면 좌표: Z = 차체 바깥 방향 (원래 +Y), Z 0 = 립 바깥 면, Z 48 = 면 A (레일 바깥 면). Y 0 = 로커 피벗 축 높이 "
        "(Z 300), +Y = 아래.",
        f"축 (CH-15) 뿌리 Ø{p.spindle_root_d:g} p6 를 구멍 H7 에 압입한다. 머리 Ø{p.spindle_head_d:g} 는 안쪽 층 "
        f"{t_in:g} 에 들어가 빠짐을 막는다. CAD 는 머리 구멍이 받침 면을 0.01 파고든다 (무시).",
        "레일 (HFS5-4040) 외형 공차 안에서 받침·립 틈을 0.1 이하로 심 조정한다 (C6 레일 접촉 시험).",
        "평행 핀 구멍은 프레임 레일 가운데 리브 구멍 (Ø5, base_joint.frame_cut_list) 과 맞춰 가공하거나 조립 때 함께 리머.",
    ]
    return Part("CH-14", "피벗", "로커 피벗 클램프", AL7075, AL_ANODIZE, "CNC 머시닝 (밀링)",
                [("클램프", _orient(rbc.make_pivot_clamp(p), "y"))], dims, notes,
                "A = 레일 바깥 면 접촉면 (Z 48), B = 축 구멍 축", plan_from=1.0, rev=REV23, date=DATE23)


def rocker_spindle() -> Part:
    """CH-15 로커 고정 축 (P2): 머리 Ø36 | 뿌리 Ø32 | 저널 Ø25, 중공."""
    p = SuspensionParams()
    g, tw = p.pivot_geometry(), ROCKER_TRB["width"]
    L = rbc.spindle_length(p)
    z_root = g["y_trb_in"] - tw / 2 - p.frame_half_w
    z_t1 = g["y_trb_out"] - tw / 2 - p.frame_half_w
    z_nut = z_t1 + tw
    t_in = p.pivot_web_in_t
    dims = [
        dia("head", p.spindle_head_d, (0, t_in), "h6", PROVISIONAL, CHOSEN + " (클램프 안쪽 층 H7)", True),
        dia("root", p.spindle_root_d, (t_in, z_root), "p6", PROVISIONAL, CHOSEN + f" (클램프 H7 압입, {RBS} P2)", True),
        dia("journal", p.spindle_d, (z_root, L), "g6", PROVISIONAL,
            CHOSEN + f" ({ROCKER_TRB['name']} 내륜 정지 하중, KM5 예압 조정 위해 축방향 이동)", True),
        dia("bore", p.spindle_bore, (0, L), status=PROVISIONAL, basis=f"{RBS} P2 중공 (건드릴)",
            label=f"Ø{p.spindle_bore:g} 관통"),
        length("total", 0, L, tol="±0.1", label=f"전장 {L:g}"),
        length("head_t", 0, t_in, tol="0 / -0.05", status=PROVISIONAL, basis=CHOSEN + " (안쪽 층 깊이 안)",
               critical=True, label=f"머리 {t_in:g}"),
        length("shoulder", 0, z_root, tol="±0.02", status=PROVISIONAL, critical=True,
               basis=CHOSEN + f" (안쪽 {ROCKER_TRB['name']} 내륜 뒷면 위치)", label=f"어깨 {z_root:g}"),
        gtol("journal_runout", "저널 원주 흔들림 (뿌리 축 A)", 0.01),
        gtol("shoulder_perp", "어깨 면 ↔ 축 A 직각도", 0.01),
    ]
    notes = [
        f"재질 SCM440 조질 (σy {p.spindle_yield:g} 가정, {RBS} P2, 잠정). 저널 경질 크롬 도금 검토 (BOM CH-15, sealing 11절).",
        f"{ROCKER_TRB['name']} 자리: {z_root:g}~{z_root + tw:g}, {z_t1:g}~{z_t1 + tw:g} (사이 내륜 스페이서 CH-22).",
        f"끝 {z_nut:g}~{L:g} 에 KM5 너트 나사 M25×1.5 와 MB5 와셔 혀 홈 — " + MISSING + ". 예압은 KM5 조임으로.",
        f"중공 Ø{p.spindle_bore:g} 은 건드릴 (질량 경감, rocker_shaft_at_support 단면에 반영).",
    ]
    return Part("CH-15", "피벗", "로커 고정 축 (단붙이, 중공)", "SCM440 조질 (잠정)", STEEL_EXPOSED,
                "선반 + 건드릴 + 저널 연삭", [("고정 축", _orient(rbc.make_spindle(p), "y"))], dims, notes,
                "A = 뿌리 Ø32 축", rev=REV23, date=DATE23)


def bogie_shaft() -> Part:
    """CH-20 보기 축 Ø20 중공 (로커 판·바깥 판 압입, 6004 ×2). 2026-11-13 W3-c: 바깥 끝 머리 + 안쪽 끝 STW20 홈."""
    p = SuspensionParams()
    d, bw = p.derived, BOGIE_BEARING["width"]
    L = rbc.bogie_shaft_length(p)
    y0 = rbc.bogie_shaft_y0(p)
    zg0, zg1 = p.bogie_ring_land, p.bogie_ring_land + p.bogie_ring_groove_w   # 홈 (zg1 = 로커 판 안쪽 면)
    ht = p.bogie_shaft_head_t
    z_bo = d["y_fork_in"] - 2.0 - y0                         # 바깥 6004 안쪽 면 (rocker_bogie_cad._side)
    dims = [
        dia("od", p.bogie_shaft_d, (zg1, L - ht), "h6", PROVISIONAL,
            CHOSEN + f" (판 구멍 N7 압입 + 6004 내륜 정지 하중, {RBS} 'N7 / h6 상당' 준용)", True),
        dia("bore", p.bogie_shaft_bore, (0, L), status=PROVISIONAL, basis=f"{RBS} P2 중공", label=f"Ø{p.bogie_shaft_bore:g} 관통"),
        dia("head", p.bogie_shaft_head_d, (L - ht, L), status=PROVISIONAL, tol="±0.1",
            basis=CHOSEN + " (6004 내륜 어깨 da 23.2~27.2 안, 외륜·실드에 닿지 않음)", label=f"머리 Ø{p.bogie_shaft_head_d:g}"),
        dia("groove", p.bogie_ring_groove_d, (zg0, zg1), None, PROVISIONAL,
            "JIS B 2804 STW20 홈 지름 (MISUMI 확인 전)", True, label=f"홈 Ø{p.bogie_ring_groove_d:g}", tol="0 / -0.21"),
        length("total", 0, L, tol="±0.1", status=PROVISIONAL, basis=CHOSEN, label=f"전장 {L:g}"),
        length("head_t", L - ht, L, tol="0 / -0.05", status=PROVISIONAL, critical=True,
               basis=CHOSEN + f" (머리 바깥 면 = 전폭 끝 Y {d['y_fork_in'] + p.plate_t:g})", label=f"머리 {ht:g}"),
        length("clamp", zg1, L - ht, tol="+0.15 / 0", status=PROVISIONAL, critical=True,
               basis=CHOSEN + " (머리 밑 ↔ 홈 바깥 벽 = 로커 판·스페이서·6004·바깥 판·스페이서 관·6004 적층)",
               label=f"머리 밑 ↔ 홈 벽 {L - ht - zg1:g}"),
        length("groove_w", zg0, zg1, tol="+0.14 / 0", status=PROVISIONAL, critical=True,
               basis="JIS B 2804 STW20 (t 1.2, 홈 폭 1.35, MISUMI 확인 전)", label=f"홈 폭 {p.bogie_ring_groove_w:g}"),
        length("land", 0, zg0, label=f"살 {zg0:g} (n ≥ 1.5)"),
        gtol("runout", "원주 흔들림 (압입 두 자리 공통 축)", 0.01),
        gtol("head_perp", "머리 밑면 ↔ 축 직각도", 0.02),
    ]
    notes = [
        f"재질 SCM440 조질 (σy {p.bogie_shaft_yield:g} 가정, {RBS} P2, 잠정).",
        f"Z 위치 (축 안쪽 끝 = Z 0, 로커 판 안쪽 면 = Z {zg1:g}): 로커 판 압입 {zg1:g}~{zg1 + p.plate_t:g}, 6004 "
        f"{d['y_bogie_in'] - y0:g}~{d['y_bogie_in'] - y0 + bw:g}, 바깥 판 압입 {d['y_inner_fork_in'] - y0:g}~"
        f"{d['y_inner_fork_in'] - y0 + p.plate_t:g}, 6004 {z_bo:g}~{z_bo + bw:g}, 머리 {L - ht:g}~{L:g}.",
        "축방향 고정 (2026-11-13 W3-c, 잠정): 축을 바깥에서 끼워 머리가 바깥 6004 내륜 → 스페이서 관 (CH-22) → 바깥 판을 "
        "누르고, 안쪽 끝 STW20 (CH-33) 이 로커 판 안쪽 면을 받는다. 이전 바깥 끝 STW20 홈은 축 끝까지 살 0.85 라 버림.",
        "머리 밑 모서리는 R0.3 이하 또는 언더컷 (6004 내륜 모따기 r 0.6 과 닿지 않게). 머리는 소재 Ø28 이상에서 깎는다.",
        "압입 두 곳은 같은 축 (바깥 판·로커 판 구멍을 함께 가공) 이어야 한다 (rocker-bogie P2 남은 일). "
        "멈춤링 유격 (홈 폭 - 링 두께 0.15) 을 넘으면 스페이서 관 길이로 맞춘다.",
    ]
    return Part("CH-20", "피벗", "보기 축 Ø20 중공", "SCM440 조질 (잠정)", STEEL_EXPOSED, "선반 + 건드릴 + 연삭",
                [("보기 축", _orient(rbc.make_bogie_shaft(p), "y"))], dims, notes, "A = 축 (압입 두 자리), B = 머리 밑면",
                rev=REV23, date=DATE23)


def _pivot_spacer_specs(p: SuspensionParams):
    """CH-22 스페이서 (이름, 안지름, 바깥지름, 길이, 수량, 재질) — rocker_bogie_cad._side·build_assembly 와 같은 식."""
    d, g, tw = p.derived, p.pivot_geometry(), ROCKER_TRB["width"]
    hb = rbc.BEARING_HOLDERS[12]
    y_t0, y_t1 = g["y_trb_in"] - tw / 2, g["y_trb_out"] - tw / 2
    y_box_out = d["y_inner_fork_in"] + p.plate_t
    return [
        ("로커 (32005X 내륜 사이)", p.spindle_d, 30.0, y_t1 - (y_t0 + tw), 2, "S45C"),
        ("보기 안쪽", p.bogie_shaft_d, 24.0, d["y_bogie_in"] - (d["y_rocker_in"] + p.plate_t), 2, "Al"),
        ("보기 가운데", p.bogie_shaft_d, 24.0, d["y_inner_fork_in"] - (d["y_bogie_in"] + p.plate_t), 2, "Al"),
        ("보기 바깥", p.bogie_shaft_d, 24.0, d["y_fork_in"] - 2.0 - y_box_out, 2, "Al"),
        ("차동 아래", 12.0, 16.0, 2 + hb["l"], 1, "S45C"),
        ("차동 위", 12.0, 16.0, hb["l"] + 1, 1, "S45C"),
    ]


def pivot_spacers() -> Part:
    p = SuspensionParams()
    bodies, dims = [], []
    for b, (name, di, do, L, n, mat) in enumerate(_pivot_spacer_specs(p)):
        cadw = rbc.make_spacer(p, L, di, do) if di == 12.0 else rbc.make_ring(di + 0.02, do, L)
        bodies.append((f"{name} ×{n} ({mat})", _orient(cadw, "y")))
        tol_l = "±0.02" if mat == "S45C" else "±0.05"
        dims += [
            dia(f"od_{b}", do, (0, L), body=b),
            dia(f"bore_{b}", di, (0, L), "F7", PROVISIONAL, CHOSEN + " (축에 미끄럼, 내륜만 누름)", True, cad=di + 0.02,
                body=b),
            length(f"L_{b}", 0, L, tol=tol_l, status=PROVISIONAL, basis=CHOSEN + " (축 위 적층)", critical=True, body=b,
                   label=f"길이 {L:g}"),
        ]
    dims.append(gtol("parallel", "양 끝면 평행도 (로커 스페이서 0.01)", 0.02))
    notes = [
        "재질: 로커 스페이서 (32005X 예압 경로)·차동 스페이서는 S45C + 무전해 니켈, 보기 스페이서는 Al 6061-T6 + 황산 "
        "아노다이징 (BOM 'S45C/Al', 잠정).",
        "CAD 보어는 축 지름 + 0.02 로 그려져 있다. 도면 F7 을 따른다.",
        f"수량 합 {sum(s[4] for s in _pivot_spacer_specs(p))} (BOM CH-22). STW20·STWN12 멈춤링, KM5 너트는 구매품.",
    ]
    return Part("CH-22", "피벗", "피벗 스페이서 (로커·보기·차동)", "S45C / Al 6061-T6 (잠정)",
                STEEL_EXPOSED + " / Al: " + AL_ANODIZE, "선반", bodies, dims, notes, "A = 보어 축",
                rev=REV23, date=DATE23)


def _standoff_part(pid: str, name: str, specs, note: str) -> Part:
    """스탠드오프 (Al Ø od, M10 관통 Ø10.2). specs: [(이름, 길이, 바깥지름, 수량)]."""
    p = SuspensionParams()
    bodies, dims = [], []
    for b, (nm, L, od, n) in enumerate(specs):
        bodies.append((f"{nm} ×{n}", _orient(rbc.make_standoff(p, L, od), "y")))
        dims += [
            dia(f"od_{b}", od, (0, L), body=b),
            dia(f"bore_{b}", 10.2, (0, L), body=b, label="Ø10.2 관통 (M10)"),
            length(f"L_{b}", 0, L, tol="±0.05", status=PROVISIONAL, basis=CHOSEN + " (판 간격 = 길이)", critical=True,
                   body=b, label=f"길이 {L:g}"),
        ]
    dims.append(gtol("parallel", "양 끝면 평행도", 0.02))
    notes = ["재질 Al 6061-T6 (잠정). M10 10.9 관통 볼트로 두 판을 묶는다 (CAD 관통 Ø10.2, BOM '+ 탭' 표기와 다름).", note]
    return Part(pid, "피벗", name, AL6061 + " (잠정)", AL_ANODIZE, "선반", bodies, dims, notes, "A = 한쪽 끝면",
                rev=REV23, date=DATE23)


def fork_standoffs() -> Part:
    p = SuspensionParams()
    d = p.derived
    return _standoff_part("CH-11", "포크 스탠드오프", [
        ("내측 ↔ 외측 포크", d["y_fork_in"] - (d["y_inner_fork_in"] + p.plate_t), p.standoff_d, 4),
        ("로커 판 ↔ 내측 포크", d["y_inner_fork_in"] - (d["y_rocker_in"] + p.plate_t), p.standoff_d, 4)],
        "전방 포크 S 자리 2 개 × 좌우 (rocker_bogie_cad.fork_standoff_points).")


def bogie_standoffs() -> Part:
    p = SuspensionParams()
    return _standoff_part("CH-12", "보기 스탠드오프", [("보기 판 ↔ 보기 외측 판", p.bogie_standoff_len,
                                                    p.bogie_standoff_d, 4)],
                          f"{RBS} R3: 스페이서 층을 지나 판까지 (bogie_standoff_len).")


def box_standoffs() -> Part:
    p = SuspensionParams()
    d = p.derived
    n = 2 * (len(rbc.box_standoff_points(p)) + len(rbc.box_rear_standoff_points(p)))
    return _standoff_part("CH-34", "로커 상자 스탠드오프", [
        ("로커 판 ↔ 상자 판", d["y_inner_fork_in"] - (d["y_rocker_in"] + p.plate_t), p.standoff_d, n)],
        f"{RBS} M1 상자: P→F 중심선 위 {len(rbc.box_standoff_points(p))} 개 + 후방 암 "
        f"{len(rbc.box_rear_standoff_points(p))} 개 × 좌우. CH-11 의 짧은 스탠드오프와 같은 형상.")


def seat_spacer() -> Part:
    """CH-35 휠 자리 스페이서 (R3)."""
    p = SuspensionParams()
    t = p.bogie_plate_spacer_t
    dims = [
        dia("od", p.wb_flange_d, (0, t)),
        dia("id", p.wb_body_d, (0, t), label=f"Ø{p.wb_body_d:g} (하우징 몸통 통과)"),
        length("t", 0, t, tol="±0.02", status=PROVISIONAL, basis=CHOSEN + " (휠 자리 Y 적층, R3)", critical=True,
               label=f"두께 {t:g}"),
        pattern("m5", 4, 5.5, p.wb_bolt_pcd, f"4× Ø5.5 관통, PCD {p.wb_bolt_pcd:g}, 위상 45°", phase=45.0, depth=t),
        gtol("parallel", "양면 평행도", 0.02),
    ]
    notes = [f"재질 Al 6061-T6 (잠정). 보기 판·보기 외측 판 휠 자리에 하나씩 ({RBS} R3).",
             "레이저·워터젯 + 양면 면삭으로도 된다 (두께 공차가 핵심)."]
    return Part("CH-35", "피벗", "휠 자리 스페이서", AL6061 + " (잠정)", AL_ANODIZE, "선반 또는 판재 + 면삭",
                [("자리 스페이서", _orient(rbc.make_seat_spacer(p), "y"))], dims, notes, "A = 한쪽 면",
                plan_from=1.0, rev=REV23, date=DATE23)


def diff_post() -> Part:
    """CH-23 차동 포스트 (Al 베이스 + 기둥, S45C Ø12 핀 압입)."""
    p = SuspensionParams()
    base = p.z_frame_top_rail + p.frame_profile / 2
    col = rbc.diff_holder_bottom_z(p) - 2 - base
    top = p.diff_holder_top_z + 4 - base
    zg, gw = p.diff_holder_top_z + 1 - base, p.diff_ring_groove_w
    ys = [p.diff_base_bolt_y] + ([p.diff_base_bolt_y_inner] if p.diff_base_bolt_y_inner > 0 else [])
    slot = p.hfs5_slot_offset
    bolts = [(sx * slot, sy * y) for y in ys for sx in (1, -1) for sy in (1, -1)]
    dims = [
        Dim("base_x", "bbox", 80.0, "80 (X)", "", CONFIRMED, CAD, False, z=(0.0, 10.0), axis="x"),
        Dim("base_y", "bbox", p.diff_base_w, f"{p.diff_base_w:g} (Y)", "", CONFIRMED, CAD, False, axis="y"),
        dia("col", 32.0, (10.0, col), label="기둥 Ø32"),
        dia("pin", 12.0, (col, top), "h6", PROVISIONAL, CHOSEN + " (6001 내륜 정지 하중, 홀더 안)", True,
            label="핀 Ø12 h6"),
        dia("groove", p.diff_ring_groove_d, (zg, zg + gw), status=PROVISIONAL, critical=True, tol="0 / -0.11",
            basis=f"{RBS} (STWN12 홈 Ø{p.diff_ring_groove_d:g} × {gw:g}, MISUMI 확인 전)"),
        length("base_t", 0, 10.0, label="베이스 10"),
        length("col_h", 0, col, label=f"기둥 {col:g}"),
        length("total", 0, top, tol="±0.1", label=f"핀 끝 {top:g}"),
        length("groove_z", 0, zg, tol="±0.05", status=PROVISIONAL, basis=CHOSEN + " (홀더 윗면 위 1)", critical=True,
               label=f"홈 {zg:g}"),
        length("groove_w", zg, zg + gw, tol="+0.14 / 0", status=PROVISIONAL, basis=f"{RBS} STWN12", critical=True,
               label=f"홈 폭 {gw:g}"),
        holes("m5", 5.5, bolts, f"{len(bolts)}× Ø5.5 관통 (M5 + HNTT5-5), X ±{slot:g} · Y ±" +
              "·±".join(f"{y:g}" for y in ys), depth=10.0, basis=f"{RBS} C5 (크로스멤버 윗면 홈 2 줄)"),
        gtol("pin_perp", "핀 축 ↔ 베이스 아랫면 직각도", 0.05),
    ]
    notes = [
        "베이스·기둥 Al 6061-T6, 핀 S45C 조질 Ø12 압입 (CAD 는 한 몸으로 그림). 핀 구멍은 기둥 전장 N7 (잠정), "
        "핀은 무전해 니켈 (sealing 11절 차동 핀).",
        f"핀 위로 6001 ×2 (BGRBB6001DD 홀더, 차동 바) 와 스페이서 (CH-22), 홈에 STWN12 ({RBS}).",
        "Al 부분 황산 아노다이징 (핀 구멍 마스킹).",
    ]
    return Part("CH-23", "피벗", "차동 포스트 (핀 Ø12 포함)", "Al 6061-T6 + S45C 핀 (잠정)", AL_ANODIZE + " / 핀: " +
                STEEL_EXPOSED, "CNC 머시닝 + 핀 선반 + 압입", [("차동 포스트", _orient(rbc.make_diff_post(p)))],
                dims, notes, "A = 베이스 아랫면, B = 핀 축", plan_from=1.0, rev=REV23, date=DATE23)


# ---- 3단계: J1 -------------------------------------------------------------
def j1_turret() -> Part:
    """AM-19 J1 터릿 (판 12t + 크로스롤러 내륜 허브 + 래버린스 링, 일체 가공)."""
    b = bj.BaseJointParams()
    hub = b.bearing[2] + 2                                   # 허브 높이 (make_turret)
    ring_h = bj.turret_ring_height(b)
    tt = b.turret_t
    r0, r1 = b.lab_ring_r
    bp = (b.bearing[0] + 10) / 2
    dims = [
        Dim("side", "bbox", b.turret_size, f"{b.turret_size:g} □ (모서리 R15)", "", CONFIRMED, CAD, False,
            z=(hub, hub + tt), axis="x"),
        dia("hub", b.bearing[0], (0, hub), "h6", PROVISIONAL, CHOSEN + " (크로스롤러 내륜 ID 80, 품번 미선정)", True,
            cad=b.bearing[0] - 0.02, label=f"허브 Ø{b.bearing[0]:g} h6"),
        dia("center", 14.1, (b.out_register_h, hub + tt), label="Ø14.1 관통"),
        dia("register", b.out_shaft_d, (0, b.out_register_h), "H7", PROVISIONAL,
            CHOSEN + " (J1 출력축 AM-24 위끝 Ø50 h6 인로, 크로스롤러 쪽 한 곳)", True, cad=b.out_shaft_d + 0.02,
            label=f"인로 Ø{b.out_shaft_d:g} H7 (허브 하면)"),
        length("register_h", 0, b.out_register_h, tol="+0.05 / 0", status=PROVISIONAL, critical=True,
               basis=CHOSEN + " (출력축 윗면이 바닥에 닿음, 크로스롤러·61812 축방향 사슬)",
               label=f"인로 깊이 {b.out_register_h:g}"),
        dia("lab_od", 2 * r1, (hub - ring_h, hub), status=PROVISIONAL, basis=f"{SD} 4.2 래버린스 (반경 간극 1.5)",
            label=f"링 Ø{2 * r1:g}", tol="±0.1"),
        dia("lab_id", 2 * r0, (hub - ring_h, hub), status=PROVISIONAL, basis=f"{SD} 4.2 래버린스",
            label=f"링 안 Ø{2 * r0:g}", tol="±0.1"),
        length("total", 0, hub + tt), length("hub_h", 0, hub, tol="±0.05", status=PROVISIONAL, critical=True,
                                             basis=CHOSEN + " (크로스롤러 W16 + 2, 내륜 체결면)", label=f"허브 {hub:g}"),
        length("plate", hub, hub + tt, label=f"판 {tt:g}"),
        length("ring", hub - ring_h, hub, label=f"링 {ring_h:g}"),
        length("pocket", hub, hub + b.turret_pocket_depth, label=f"포켓 깊이 {b.turret_pocket_depth:g} (아래면에서)"),
        pattern("m6", b.turret_bolt_n, 6.6, b.turret_bolt_pcd,
                f"{b.turret_bolt_n}× Ø6.6 관통 + 자리파기 Ø11 깊이 4 (M6 저두, J1 출력축), PCD {b.turret_bolt_pcd:g}, "
                "위상 30°", phase=30.0, depth=hub + tt - 4.0 - b.out_register_h),
        pattern("m6_cb", b.turret_bolt_n, 11.0, b.turret_bolt_pcd, "자리파기 Ø11 깊이 4 (윗면)", phase=30.0, depth=4.0),
        pattern("brg", 8, 4.4, 2 * bp, f"8× Ø4.4 관통, PCD {2 * bp:g}, 위상 22.5° (크로스롤러 내륜 체결, 나사 규격 "
                "미정)", phase=22.5, depth=tt, status=PROVISIONAL, basis="크로스롤러 품번 미선정"),
        gtol("hub_perp", "허브 축 ↔ 판 윗면 직각도", 0.01),
        gtol("hub_runout", "허브 원주 흔들림", 0.01),
        gtol("top_flat", "판 윗면 (브라켓 체결면) 평탄도", 0.02),
    ]
    notes = [
        f"재질 {AL6061}. 판 {tt:g} 과 허브 {hub:g} 가 한 몸이라 소재는 두께 {hub + tt:g} 이상 블록 (BOM '12t + 허브' 는 "
        "소재 표기 수정 제안).",
        f"래버린스 링 r {r0:g}~{r1:g} 은 베이스판 홈 (AM-17) 에 {b.lab_ring_engage:g} 들어간다 ({SD} 4.2, 13절 5번).",
        f"경량화 포켓 (R12): 모서리 r {b.turret_pocket_r:g} 밖, 아래면에서 깊이 {b.turret_pocket_depth:g}, -Y 쪽 관통. "
        "형상은 STEP 을 따른다.",
        f"허브 하면 인로 Ø{b.out_shaft_d:g} H7 깊이 {b.out_register_h:g} (2026-11-13 W3-c): J1 출력축 (AM-24) 위끝이 "
        "들어가 동심을 잡는다. M6 은 인로 바닥에서 출력축 탭으로.",
        "J2 브라켓 바닥 플랜지 M6 ×4 (X ±60, Y 20·40) 와 가스 스프링 클레비스 체결 탭은 " + MISSING + ".",
        "크로스롤러 내륜 체결 구멍 Ø4.4 는 품번 확정 뒤 나사 규격을 다시 정한다 (가공 보류).",
    ]
    return Part("AM-19", "J1", "J1 터릿", AL6061, AL_ANODIZE + " (허브 끼움면 마스킹)", "CNC 머시닝 + 허브 선반",
                [("터릿", _orient(bj.make_turret(b)))], dims, notes, "A = 판 윗면, B = 허브 축", plan_from=-1.0,
                rev=REV23, date=DATE23)


def j1_output_shaft() -> Part:
    """AM-24 J1 출력축 관 (출력 플랜지 캡 ↔ 터릿 허브)."""
    b, p, p1 = bj.BaseJointParams(), SuspensionParams(), sj.j1_params()
    z = bj.j1_drive_z(b, p, p1)
    L0 = z["hub_bottom"] - z["cap_top"]
    reg = b.out_register_h
    L = L0 + reg
    t = b.out_flange_t
    dims = [
        dia("flange", b.out_flange_d, (0, t)),
        dia("tube", b.out_shaft_d, (t, L), "h6", PROVISIONAL,
            CHOSEN + f" (인로: 위끝 {reg:g} 이 터릿 허브 자리파기 Ø{b.out_shaft_d:g} H7 에 들어감, 그 구간에만 적용)", True,
            label=f"Ø{b.out_shaft_d:g} h6 (위끝 {reg:g} 인로)"),
        dia("bore", b.out_shaft_bore, (0, L)),
        length("total", 0, L, tol="±0.05", status=PROVISIONAL, critical=True,
               basis=CHOSEN + f" (캡 상면 ↔ 터릿 인로 바닥 = 허브 하면 + {reg:g}, 크로스롤러·61812 축방향 사슬)",
               label=f"전장 {L:g}"),
        length("flange_t", 0, t),
        pattern("m6", p1.flange_bolt_n, 6.6, p1.flange_bolt_pcd,
                f"{p1.flange_bolt_n}× Ø6.6 관통 + 자리파기 Ø11 깊이 4 (M6 저두, 출력 플랜지 AM-j1-07), PCD "
                f"{p1.flange_bolt_pcd:g}", depth=t - 4.0),
        pattern("m6_cb", p1.flange_bolt_n, 11.0, p1.flange_bolt_pcd, "자리파기 Ø11 깊이 4", depth=4.0),
        pattern("top_tap", b.turret_bolt_n, 5.0, b.turret_bolt_pcd,
                f"{b.turret_bolt_n}× M6 탭 깊이 10, 하지 Ø5 깊이 12, PCD {b.turret_bolt_pcd:g}, 위상 30° (터릿)",
                phase=30.0, depth=12.0, tol="6H", cad=5.0, critical=True, basis="base_joint.make_j1_output_shaft"),
        gtol("parallel", "윗면 ↔ 플랜지 면 평행도", 0.02),
        gtol("coax", "관 ↔ 플랜지 PCD 동축도 Ø", 0.05),
    ]
    notes = [
        f"재질 {AL6061} 선반. 길이 {L:g} = 출력 플랜지 캡 상면 ~ 터릿 허브 하면 (base_joint.j1_drive_z).",
        "출력축은 61812 (감속기) 와 크로스롤러 (터릿) 를 강체로 잇는다. 동심 오차가 두 베어링에 하중을 만든다 "
        f"(reducer-design 11절, 잠정). 인로는 위끝 한 곳 (Ø{b.out_shaft_d:g} h6 × {reg:g}, 터릿 AM-19 허브 H7, "
        "2026-11-13 W3-c): 크로스롤러에 동심. 아래 플랜지는 Ø6.6 구멍 여유로 감속기 쪽 동심 오차를 흡수하고 조립 때 "
        "다이얼 게이지로 확인한다 (양 끝 인로는 두 하우징 위치 오차를 베어링 하중으로 바꾼다).",
        f"M6 조임 토크는 출력 플랜지 쪽 {TORQUE['J1']:g} N·m 이하 (reducer-design 8절 J3 값 준용, 잠정).",
    ]
    return Part("AM-24", "J1", "J1 출력축 관", AL6061, AL_ANODIZE + " (나사부 마스킹)", "CNC 선반",
                [("출력축", _orient(bj.make_j1_output_shaft(b, p1, L0)))], dims, notes,
                "A = 플랜지 아랫면 (캡 체결면), B = 관 축", plan_from=1.0, rev=REV23, date=DATE23)


def j1_standoffs() -> Part:
    """AM-23 J1 스탠드오프 세트 (Ø16 ×4, 같은 부품)."""
    b, p, p1 = bj.BaseJointParams(), SuspensionParams(), sj.j1_params()
    z = bj.j1_drive_z(b, p, p1)
    L = z["crossmember_bottom"] - z["mount_top"]
    sol = bj.make_j1_standoffs(b, L).val().Solids()[0]
    c = sol.BoundingBox().center
    dims = [
        dia("od", b.standoff_d, (0, L)),
        dia("bore", 5.5, (0, L), label="Ø5.5 관통 (M5)"),
        length("L", 0, L, tol="±0.05", status=PROVISIONAL, critical=True,
               basis=CHOSEN + " (마운트판 ↔ 크로스멤버 하면, 감속기 높이)", label=f"길이 {L:g}"),
        gtol("parallel", "양 끝면 평행도", 0.02),
    ]
    notes = [f"재질 {AL6061} (잠정: 시판 규격 미선정, base_joint). 한 세트 = 4 개 (같은 부품).",
             "M5 관통 볼트로 크로스멤버 하면 홈 T너트에 마운트판을 매단다."]
    return Part("AM-23", "J1", "J1 스탠드오프 (×4)", AL6061, AL_ANODIZE, "선반",
                [("스탠드오프 ×4", _orient(sol, origin=(c.x, c.y, 0.0)))], dims, notes, "A = 한쪽 끝면",
                rev=REV23, date=DATE23)


# ---- 3단계: 손목 J4~J6 -----------------------------------------------------
def _wrist():
    from orchard_rover.arm_assembly import FORE_LEN, UPPER_LEN
    w = wj.WristParams(x_j3=UPPER_LEN, x_flange=UPPER_LEN + FORE_LEN + 100)   # arm_assembly.build_arm 과 같음
    return w, wj.build_wrist(w)


def j4_housing() -> Part:
    """AM-10 J4 하우징 (고정): 보어 단은 build_wrist 지역 상수라 CAD 에서 잰다."""
    w, s = _wrist()
    x0 = w.x_j3 + w.j4_offset
    h = _orient(s["j4_housing"][0], "x", origin=(x0, 0, 0))
    L = w.j4_housing_len
    by_d: Dict[float, List[float]] = {}
    for c in _cyl_faces(h):
        if c[0] < w.j4_housing_d - 1 and abs(c[1]) + abs(c[2]) < 1e-3:
            by_d.setdefault(c[0], []).extend(c[3:])
    bores = sorted(((k, min(v), max(v)) for k, v in by_d.items()), key=lambda b: b[1])
    assert len(bores) == 6, bores        # 모터 여유 | 감속기 인로 | 받침 벽 | 축 여유 | 6810 시트 | 멈춤링 홈
    (dm, _, _), (dg, g0, g1), (dw, w0, w1), (dc, _, _), (ds, s0, _), (dr, r0, r1) = bores
    s1 = r0                                                  # 시트 원통면은 홈까지 (H7 은 6810 폭 7 에만, 주기)
    sp_o, sp_i, sp_t = wj.J4_SPACER
    gp, gd, _, _ = wj.GEAR_SCREW
    fb, fd = wj.J4_FLANGE_BOLT
    flange_t = _plane_zs(h)[1]                               # 플랜지 앞면 (Z 0 다음 평면)
    sq = h.BoundingBox().xlen
    dims = [
        Dim("flange", "bbox", round(sq, 4), f"{sq:g} □ 플랜지 (R8)", "", CONFIRMED, CAD, False, z=(0.0, flange_t),
            axis="x"),
        dia("od", w.j4_housing_d, (flange_t, L)),
        dia("motor", dm, _span(h, dm), label=f"Ø{dm:g} (모터 여유)"),
        dia("pilot", dg, (g0, g1), "H7", PROVISIONAL, CHOSEN + " (유성 감속기 Ø42 몸통, 품번 미선정)", True),
        dia("clear", dc, _span(h, dc), label=f"Ø{dc:g} (축 여유)"),
        dia("seat", ds, (s0, s1), "H7", PROVISIONAL, CHOSEN + " (6810-2RZ 외륜 정지 하중, sealing 4.3)", True),
        length("total", 0, L), length("flange_t", 0, flange_t),
        length("seat_floor", 0, s0, tol="±0.02", status=PROVISIONAL, critical=True,
               basis=CHOSEN + " (6810 축방향 위치 = 어깨)", label=f"시트 어깨 {s0:g}"),
        dia("ring_groove", dr, (r0, r1), status=PROVISIONAL, tol="+0.3 / 0", critical=True,
            basis="JIS B 2804 홀용 C형 멈춤링 호칭 65 홈 (이와타 JO-65, MISUMI 221000767588, 2026-11-19 확인)",
            label=f"멈춤링 홈 Ø{dr:g}"),
        length("ring_groove_w", r0, r1, tol="+0.14 / 0", status=PROVISIONAL, critical=True,
               basis="JO-65 홈 폭 2.7 (+0.14/0), MISUMI 221000767588", label=f"홈 폭 {r1 - r0:g}"),
        length("ring_groove_pos", s0, r0, tol="+0.05 / 0", status=PROVISIONAL, critical=True,
               basis=CHOSEN + f" (6810 폭 7 + 스페이서 {sp_t:g}: 어깨 → 홈 뒷면, 축방향 유격 ≤ 0.2)",
               label=f"어깨 → 홈 {r0 - s0:g}"),
        length("ring_land", r1, L, status=PROVISIONAL, basis="JIS B 2804 n 최소 2.5 (호칭 65), Al 이라 여유",
               label=f"홈 앞 살 {L - r1:g}"),
        dia("wall_bore", dw, (w0, w1), status=PROVISIONAL, basis=CHOSEN + " (감속기 출력 보스·축 여유, 품번 미선정)",
            label=f"받침 벽 구멍 Ø{dw:g}"),
        length("gear_face", 0, w0, tol="±0.05", status=PROVISIONAL, critical=True,
               basis=CHOSEN + " (감속기 출력면 자리 = 감속기 축방향 위치, 2026-11-13 W3-c)", label=f"감속기 자리 {w0:g}"),
        length("wall", w0, w1, label=f"받침 벽 {w1 - w0:g}"),
        pattern("gear_m4", 4, gd, gp, f"4× Ø{gd:g} 관통 (M4, 감속기 출력면 탭에), PCD {gp:g}, 위상 45°", phase=45.0,
                depth=w1 - w0, status=PROVISIONAL, basis="유성 감속기 Ø42 품번 미선정 — 출력면 체결 PCD 확인 후 확정",
                critical=True, tol="±0.1"),
        pattern("flange_m6", 4, fd, 2 * math.hypot(fb, fb),
                f"4× Ø{fd:g} 관통 (M6, 연결 브라켓 AM-09 탭에), 플랜지 모서리 (±{fb:g}, ±{fb:g})", phase=45.0,
                depth=flange_t, status=PROVISIONAL, basis=CHOSEN + " (볼트 머리가 몸통 Ø76 밖)", critical=True,
                tol="±0.1"),
        gtol("seat_coax", "시트 ↔ 인로 동축도 Ø", 0.02),
        gtol("flange_perp", "플랜지 면 ↔ 시트 축 직각도", 0.02),
    ]
    notes = [
        f"재질 {AL6061}. 6810-2RZ (50×65×7) + 래버린스 스커트 (전완 관 AM-11) ({SD} 4.3·13절 13번).",
        f"2026-11-13 (W3-c): 감속기 받침 벽 {w1 - w0:g} (Ø{dw:g}) 에 감속기 출력면을 M4 ×4 (PCD {gp:g}) 로 붙인다 (앞에서 "
        f"볼트, 머리는 허브 목 Ø{wj.J4_HUB_NECK[0]:g} 바깥). 플랜지 M6 ×4 는 모서리 (±{fb:g}) — 연결 브라켓 AM-09 "
        "(-Y 귀 2 곳 추가) 탭에 체결.",
        f"6810 외륜 멈춤 (2026-11-19): 어깨 {s0:g} 가 뒤쪽, 앞쪽은 스페이서 + 홀용 C형 멈춤링 JIS B 2804 호칭 65 "
        f"(이와타 JO-65, 두께 2.5, 홈 Ø{dr:g} × {r1 - r0:g}) 가 받는다. 하우징 길이 80 → {L:g} (6810 자리는 그대로).",
        f"스페이서 (이 도면 부속, 1 개): SUS304 Ø{sp_o:g} h9 × Ø{sp_i:g} × {sp_t:g} ±0.02, 양면 평행 0.01. 외륜 면만 누른다 "
        f"(멈춤링 귀 안쪽이 약 Ø53.6 까지 내려와 내륜 앞면과 겹치므로 링을 외륜에 바로 대지 않는다). 조립 때 6810 앞면 ↔ "
        "홈 뒷면 거리를 재서 스페이서 뒤 유격이 0.2 를 넘으면 (공차 합 최대 0.19) 두꺼운 스페이서 (1.1, 1.2) 로 바꾼다.",
        f"Ø{ds:g} H7 은 6810 자리 (Z {s0:g}~{s0 + 7:g}) 에만 적용. 앞쪽 Ø{ds:g} 는 일반 공차 (스페이서·링 삽입 통로).",
        "보어 단 지름은 wrist_joint.build_wrist 지역 상수를 CAD 형상에서 잰 값이다.",
    ]
    return Part("AM-10", "J4", "J4 하우징", AL6061, AL_ANODIZE + " (시트·인로 마스킹)", "CNC 선반 + 머시닝",
                [("J4 하우징", h)], dims, notes, "A = 플랜지 뒷면 (Z 0), B = 시트 축", plan_from=-1.0,
                rev=REV23, date=DATE23)


def forearm_tube() -> Part:
    """AM-11 전완 관·허브 (회전): 롤 허브 + 관 Ø50 + 래버린스 스커트, 한 몸."""
    w, s = _wrist()
    nd, nl = wj.J4_HUB_NECK
    x_brg = s["j4_bearing"][0].val().BoundingBox().xmin       # 6810 내륜 자리 시작
    x0 = x_brg - nl                                          # 허브 목 뒤끝 = 부품 Z 0
    t = _orient(s["forearm_tube"][0], "x", origin=(x0, 0, 0))
    L = t.BoundingBox().zlen
    x_face = w.x_j3 + w.j4_offset + w.j4_housing_len
    z_lip0 = x_face - wj.J4_SKIRT_OVERLAP - x0
    z_disc = x_face + wj.J4_SKIRT_AXIAL_GAP - x0
    r_lip = w.j4_housing_d / 2 + wj.J4_SKIRT_GAP
    d_in = w.tube_d - 2 * w.tube_t
    small = [c for c in _cyl_faces(t) if c[0] < 10]          # 감속기 출력축 D-보어
    db, b0, b1 = small[0][0], min(c[3] for c in small), max(c[4] for c in small)
    z_in0 = _span(t, d_in)[0]
    dims = [
        dia("seat", w.tube_d, (nl, L), "k5", PROVISIONAL, CHOSEN + f" (6810 내륜 회전 하중, 자리 {nl:g}~{nl + 7:g} 에만 적용)",
            True, label=f"Ø{w.tube_d:g} k5 (6810 자리)"),
        dia("bore", d_in, (z_in0, L), "H7", PROVISIONAL,
            CHOSEN + f" (요크 AM-13 인로 Ø{d_in:g} g6, 앞끝 {wj.YOKE_SPIGOT[2]:g} 에만 적용)", True,
            label=f"관 안 Ø{d_in:g} (두께 {w.tube_t:g}, 앞끝 H7)"),
        dia("neck", nd, (0, nl), label=f"목 Ø{nd:g}"),
        length("neck_l", 0, nl, label=f"목 {nl:g}"),
        dia("hub_bore", db, (b0, b1), "H7", PROVISIONAL,
            CHOSEN + " (J4 감속기 출력축 Ø8 D-컷 + Loctite 648, 2026-11-13 W3-c)", True,
            label=f"Ø{db:g} H7 D-보어 깊이 {b1 - b0:g}"),
        plane("hub_flat", "x", -wj.WRIST_FLAT, f"D-컷 평면 (축에서 {wj.WRIST_FLAT:g}, 맞변 {4 + wj.WRIST_FLAT:g})",
              "+0.03 / 0", PROVISIONAL, CHOSEN + " (J1~J3 모터축 D-컷과 같은 형식)", True),
        dia("lip_id", 2 * r_lip, (z_lip0, z_disc), status=PROVISIONAL, tol="+0.1 / 0",
            basis=f"{SD} 4.3 래버린스 (반경 간극 {wj.J4_SKIRT_GAP:g})", label=f"스커트 안 Ø{2 * r_lip:g}"),
        dia("skirt_od", 2 * (r_lip + wj.J4_SKIRT_T), (z_lip0, z_disc + wj.J4_SKIRT_T)),
        length("total", 0, L, tol="±0.1", label=f"전장 {L:g}"),
        length("hub_solid", 0, z_in0, label=f"허브 {z_in0:g}"),
        length("disc", z_disc, z_disc + wj.J4_SKIRT_T, tol="±0.05", status=PROVISIONAL, critical=True,
               basis=f"{SD} 4.3 (하우징 앞면과 축방향 {wj.J4_SKIRT_AXIAL_GAP:g})", label=f"원판 {wj.J4_SKIRT_T:g}"),
        gtol("runout", "6810 자리 ↔ 출력축 보어 동축도 Ø", 0.02),
    ]
    notes = [
        f"재질 {AL6061}. 관 두께 {w.tube_t:g} (전완 관, D12 처짐 예산 대상).",
        f"씰 궤도 (Ø{w.tube_d:g}, 스커트 안쪽 띠) 는 경질 아노다이징 50 µm (BOM AM-11, {SD} 4.3, 잠정). 나머지 황산 "
        "아노다이징.",
        f"k5 는 6810 자리 (Z {nl:g}~{nl + 7:g}) 에만, 관 안 H7 은 앞끝 {wj.YOKE_SPIGOT[2]:g} 에만 적용, 나머지는 일반 공차.",
        f"J4 감속기 출력축: Ø8 D-컷 보어 (평면 +Z 쪽, 와이어 또는 브로치) + Loctite 648. 허브는 6810 안이라 세트 스크루를 "
        f"두지 않는다 (축방향은 6810). 감속기 축 물림 {wj.J4_HUB_NECK[1] + 4:g} 은 CAD 더미 축 15 기준 — 품번 확정 후 확인 (잠정).",
        f"앞끝에서 {wj.YOKE_SCREW_X:g}: 4× Ø{wj.YOKE_SCREW_CLEAR:g} 반경 관통 (±Y·±Z) → 요크 인로 M4 탭. M4 저두 "
        "(ISO 7380) + Loctite 243, 인로 면 Loctite 638. +Z 볼트는 J4 회전 케이블 클램프 (P-클립) 를 겸한다 (2026-11-13 W3-c, 잠정).",
    ]
    return Part("AM-11", "J4", "전완 관·허브", AL6061, "경질 아노다이징 (씰 궤도) + 황산 아노다이징 (잠정)",
                "CNC 선반", [("전완 관", t)], dims, notes, "A = 6810 자리 축", plan_from=-1.0, rev=REV23, date=DATE23)


def wrist_block() -> Part:
    """AM-15 손목 블록 (J5 회전부, J6 모터 포켓). 도면 Z = J5 축 (원래 +Y)."""
    w, s = _wrist()
    xc5 = wj.wrist_axes(w)["J5_pitch_x"]
    blk = _orient(s["wrist_block"][0], "y", origin=(xc5, 0, 0))
    bx, by, bz = w.wrist_block
    stubs = [c for c in _cyl_faces(blk) if 10 < c[0] < 20 and abs(c[1]) + abs(c[2]) < 1e-3]
    sb = [c for c in _cyl_faces(blk) if abs(c[0] - wj.WRIST_SHAFT_D) < 1e-3 and abs(c[1]) + abs(c[2]) < 1e-3]
    n0, p1 = min(c[3] for c in stubs), max(c[4] for c in stubs)
    ds, n1 = next((c[0], c[4]) for c in stubs if c[3] < n0 + 1e-3)          # -Y 축 (6001)
    dp, p0 = next((c[0], c[3]) for c in stubs if c[4] > p1 - 1e-3)          # +Y 축 (감속기 쪽)
    xs = _plane_zs(blk, "x")
    front, floor = xs[-1], xs[-2]                            # 블록 앞면 (J6 체결면), 포켓 바닥
    z_b0 = n1
    dims = [
        Dim("bx", "bbox", bx, f"{bx:g} (X)", "", CONFIRMED, CAD, False, z=(z_b0, z_b0 + by),
            center=(round(blk.BoundingBox().center.x, 4), 0.0), axis="x"),
        dia("stub_n", ds, (n0, n1), "k5", PROVISIONAL, CHOSEN + " (6001 내륜 회전 하중, 요크 -Y 포켓)", True,
            label=f"-Y 축 Ø{ds:g} k5"),
        dia("stub_p", dp, (p0, p1), status=PROVISIONAL, basis="CAD 표현 (J5 감속기 출력면까지)",
            label=f"+Y 축 Ø{dp:g}"),
        dia("stub_bore", wj.WRIST_SHAFT_D, (min(c[3] for c in sb), max(c[4] for c in sb)), "H7", PROVISIONAL,
            CHOSEN + " (J5 감속기 출력축 Ø8 D-컷 + Loctite 648, 2026-11-13 W3-c)", True,
            label=f"+Y 축 Ø{wj.WRIST_SHAFT_D:g} H7 D-보어 깊이 {wj.J5_STUB_BORE:g}"),
        plane("stub_flat", "y1", -wj.WRIST_FLAT, f"D-컷 평면 (축에서 {wj.WRIST_FLAT:g})", "+0.03 / 0", PROVISIONAL,
              CHOSEN + " (J1~J3 모터축 D-컷과 같은 형식)", True),
        length("total", 0, p1), length("block", z_b0, z_b0 + by, label=f"블록 {by:g}"),
        plane("front", "x", front, f"앞면 (J5 축에서 {front:g})"),
        plane("floor", "x", floor, f"포켓 바닥 (앞벽 {front - floor:g})", "±0.05", PROVISIONAL,
              CHOSEN + " (J6 모터 전면 밀착)", True),
        gtol("stub_coax", "양쪽 축 동축도 Ø", 0.01),
        gtol("front_perp", "앞면 ↔ J5 축 평행도 (J6 축은 J5 축에 수직)", 0.02),
    ]
    notes = [
        f"재질 {AL6061}. 도면 Z = J5 축 (원래 +Y), X = J6 축 방향 (앞면 X {front:g}).",
        f"J6 모터 포켓 (NEMA17 + 여유) 은 뒤가 열려 있다. 포켓 형상은 STEP 을 따른다.",
        f"앞벽 (두께 {front - floor:g}): NEMA17 보스 인로 Ø{wj.J6_PILOT_D:g} H7 ({fit_tol('H7', wj.J6_PILOT_D)}) 관통 + "
        "31 □ (±15.5) 4× Ø3.4 관통 — J6 감속기 입력 플랜지 → 앞벽 → 모터 M3 탭 (2026-11-13 W3-c, 감속기 품번 미선정 잠정).",
        "+Y 축 D-보어에 J5 감속기 출력축 (Ø8 D-컷, 물림 12) + Loctite 648. 축은 요크 치크 구멍 안이라 세트 스크루를 "
        "두지 않는다 (축방향은 블록이 치크 사이에 갇힘). 카메라 자리는 " + MISSING + ".",
        "축 지름·앞벽 두께는 wrist_joint.build_wrist 지역 상수를 CAD 형상에서 잰 값이다.",
    ]
    return Part("AM-15", "J5", "손목 블록", AL6061, AL_ANODIZE + " (축 끼움부 마스킹)", "CNC 머시닝",
                [("손목 블록", blk)], dims, notes, "A = J5 축 (양쪽 축), B = 앞면", plan_from=1.0,
                rev=REV23, date=DATE23)


def j5_yoke() -> Part:
    """AM-13 J5 요크 (J4 회전부): 뒷판 + 치크 2 장 + 전완 관 인로, 한 몸. 도면 Z = J5 축 (원래 +Y), X = 원래 X - J5 축."""
    w, s = _wrist()
    xc5 = wj.wrist_axes(w)["J5_pitch_x"]
    y = _orient(s["j5_yoke"][0], "y", origin=(xc5, 0, 0))
    by = w.wrist_block[1]
    arm_w = 12.0
    zc = by / 2 + 2 + arm_w                                  # 원래 Y → 도면 Z 이동량 (-Y 바깥 면 = Z 0)
    z_in_n, z_in_p = zc - by / 2 - 2, zc + by / 2 + 2       # 치크 안쪽 면
    zt = 2 * zc
    x_back = -(w.j5_yoke_len - 10)                           # 뒷판 뒷면 (관 끝) = J5 축 - (요크 길이 - 10)
    x_front = x_back + wj.YOKE_PLATE_T
    so, si, sl = wj.YOKE_SPIGOT
    gp, gd, gcb, gch = wj.GEAR_SCREW
    x0w, x1w, hzw = wj.J5_CHEEK_WINDOW
    pk = _span(y, 28.0)
    xl = y.BoundingBox().xlen
    dims = [
        Dim("len_x", "bbox", round(xl, 4), f"{xl:g} (X, 인로 끝 ~ 치크 앞끝)", "", CONFIRMED, CAD, False, z=(0.0, zt),
            axis="x"),
        dia("pocket", 28.0, pk, "H7", PROVISIONAL, CHOSEN + " (6001-2RS 외륜, AM-14)", True,
            label="6001 포켓 Ø28 H7 (막힘)"),
        dia("gear_hole", 14.0, _span(y, 14.0), status=PROVISIONAL, basis="CAD (J5 감속기 출력축·보스 여유, 품번 미선정)",
            label="Ø14 관통 (감속기 출력)"),
        pattern("gear_m4", 4, gd, gp, f"4× Ø{gd:g} 관통 (M4, J5 감속기 출력면 탭에), PCD {gp:g}, 위상 45°", phase=45.0,
                depth=arm_w - gch, status=PROVISIONAL, basis="유성 감속기 Ø42 품번 미선정 — 출력면 체결 PCD 확인 후 확정",
                critical=True, tol="±0.1"),
        pattern("gear_m4_cb", 4, gcb, gp, f"자리파기 Ø{gcb:g} 깊이 {gch:g} (안쪽 면, 머리가 블록 쪽 간극 2 안으로 안 나옴)",
                phase=45.0, depth=gch),
        length("total", 0, zt, label=f"폭 {zt:g}"),
        length("cheek_n", 0, z_in_n, label=f"치크 {arm_w:g}"),
        length("gap", z_in_n, z_in_p, tol="+0.1 / 0", status=PROVISIONAL, critical=True,
               basis=CHOSEN + f" (손목 블록 {by:g} + 양쪽 간극 2)", label=f"치크 사이 {z_in_p - z_in_n:g}"),
        length("pocket_wall", 0, pk[0], tol="±0.1", status=PROVISIONAL, critical=True,
               basis=f"{SD} 4.4·13절 7번 (막힘 포켓, 바깥 막힘 {wj.J5_POCKET_WALL:g})", label=f"막힘 {pk[0]:g}"),
        plane("spigot_end", "x", round(x_back - sl, 4), f"인로 끝 (J5 축에서 {sl - x_back:g})"),
        plane("plate_back", "x", round(x_back, 4), f"뒷판 뒷면 = 관 끝 맞닿음 (J5 축에서 {-x_back:g})", "±0.05",
              PROVISIONAL, CHOSEN + " (J5 축 위치 = 전완 길이)", True),
        plane("plate_front", "x", round(x_front, 4),
              f"뒷판 앞면 (J5 축에서 {-x_front:g}, J5 회전부 r 67.8 과 12)"),
        plane("win_x0", "x", x0w, f"창 시작 (J5 축에서 {-x0w:g})"),
        plane("win_x1", "x", x1w, f"창 끝 (J5 축에서 {-x1w:g})"),
        plane("win_z", "y", hzw, f"창 높이 ±{hzw:g} (위아래 띠 {30 - hzw:g})"),
        Dim("spigot", "gtol", so, f"인로 Ø{so:g} g6 × {sl:g} (전완 관 AM-11 안 Ø{so:g} H7), 안 Ø{si:g} 관통",
            fit_tol("g6", so), PROVISIONAL, CHOSEN + " (CAD 는 Ø45.98 로 그림)", True),
        gtol("pocket_coax", "6001 포켓 ↔ 감속기 구멍 동축도 Ø (J5 축)", 0.02),
        gtol("axis_perp", "J5 축 ↔ 뒷판 뒷면 평행도 (J4 축에 수직)", 0.02),
        gtol("spigot_perp", "인로 축 ↔ 뒷판 뒷면 직각도", 0.02),
    ]
    notes = [
        f"재질 {AL6061}. 한 덩어리 머시닝 (2026-11-13 W3-c): 이전 CAD 는 허브 원판 Ø50 과 치크 2 장이 떨어진 세 조각이었다. "
        f"뒷판 {2 * zc:g} × {2 * wj.YOKE_PLATE_HZ:g} × {wj.YOKE_PLATE_T:g} (모서리 R6) 이 치크를 잇고, 가운데 Ø{si:g} 관통.",
        "도면 Z = J5 축 (-Y 치크 바깥 면 Z 0), X = J5 축에서 앞 (+), 원래 Z → 도면 -Y. 단면 A–A 는 원래 Z = 0 면.",
        f"인로 Ø{so:g} g6 × {sl:g}: 끝에서 {wj.YOKE_SCREW_X:g} 위치에 4× M4 반경 탭 (하지 Ø{wj.YOKE_SCREW_TAP:g}, ±Y·±Z) — "
        "전완 관 (AM-11) Ø4.5 관통으로 체결. 인로 면 Loctite 638.",
        f"치크 창 (경량화, 2026-11-08, 시작 -60 → {x0w:g} 로 늘림): X {x0w:g}~{x1w:g}, Z ±{hzw:g}, 모서리 R6. "
        "6001 포켓 바깥 막힘 1.0 (밖에서 베어링이 보이지 않음).",
        "+Y 치크 안쪽 면 자리파기에 M4 저두 볼트 머리가 들어간다 (손목 블록과 간극 2). 감속기 Ø42 의 출력 보스 인로는 "
        "품번 확정 후 Ø14 구멍을 H7 인로로 바꿀 수 있다 (잠정).",
        "J5 ±110° 회전 간섭 (손목 블록·J6 적층·J6 커버): 최소 간극 치크 축 구멍 1.0, 치크 안쪽 면 2, 뒷판 12 이상.",
    ]
    return Part("AM-13", "J5", "J5 요크", AL6061, AL_ANODIZE + " (포켓·인로·나사부 마스킹)", "CNC 머시닝 (5면)",
                [("J5 요크", y)], dims, notes, "A = J5 축 (6001 포켓), B = 뒷판 뒷면", plan_from=1.0,
                rev=REV23, date=DATE23)


ISO9409 = {"pcd": 50.0, "tap_drill": 5.0, "pin_d": 6.0, "pin_depth": 6.0, "recess_d": 31.5, "recess_h": 3.0}


def iso_flange() -> Part:
    """AM-16 ISO 9409-1-50-4-M6 툴 플랜지."""
    w, s = _wrist()
    t = w.flange_t
    fl = _orient(s["iso_flange"][0], "x", origin=(w.x_flange - t, 0, 0))
    iso = ISO9409
    pin = next(c for c in _cyl_faces(fl) if abs(c[0] - iso["pin_d"]) < 1e-3)
    pin_ang = math.degrees(math.atan2(pin[2], pin[1]))
    rb = t - iso["recess_h"]
    dims = [
        dia("hub_bore", wj.WRIST_SHAFT_D, (0, rb), "H7", PROVISIONAL,
            CHOSEN + " (J6 감속기 출력축 Ø8 D-컷, 물림 5, 2026-11-13 W3-c)", True, label=f"Ø{wj.WRIST_SHAFT_D:g} H7 D-보어 관통"),
        plane("hub_flat", "x", wj.WRIST_FLAT, f"D-컷 평면 (축에서 {wj.WRIST_FLAT:g}, 세트 스크루 쪽)", "+0.03 / 0",
              PROVISIONAL, CHOSEN + " (J1~J3 모터축 D-컷과 같은 형식)", True),
        dia("od", w.flange_d, (0, t)),
        dia("recess", iso["recess_d"], (t - iso["recess_h"], t), "H7", CONFIRMED, "ISO 9409-1-50 센터링 Ø31.5 H7", True),
        length("t", 0, t, tol="±0.05"),
        length("recess_h", t - iso["recess_h"], t, label=f"인로 깊이 {iso['recess_h']:g}"),
        pattern("m6", 4, iso["tap_drill"], iso["pcd"], f"4× M6 관통 탭 (하지 Ø5), PCD {iso['pcd']:g}, 위상 45°",
                phase=45.0, depth=t, tol="6H", cad=iso["tap_drill"], critical=True, basis="ISO 9409-1-50-4-M6"),
        pattern("pin", 1, iso["pin_d"], iso["pcd"], f"Ø6 H7 깊이 {iso['pin_depth']:g} (위치 핀), PCD 50, {pin_ang:g}°",
                phase=round(pin_ang, 4), depth=iso["pin_depth"], tol=fit_tol("H7", iso["pin_d"]), critical=True,
                basis="ISO 9409-1-50 위치 핀 Ø6 H7"),
        gtol("face_flat", "툴 체결면 평탄도", 0.02),
        gtol("recess_coax", "인로 ↔ PCD 위치도 Ø", 0.02, CONFIRMED, "ISO 9409-1"),
    ]
    notes = [
        f"재질 {AL6061}. ISO 9409-1-50-4-M6 (Ø{w.flange_d:g} × {t:g}). 툴 체인저 (TL-02) 가 이 면에 붙는다.",
        f"J6 감속기 출력축: Ø8 D-컷 보어 (뒷면 ~ 인로 바닥) + Loctite 648, 뒷면에서 {wj.J6_SET_SCREW_X:g} 위치에 M4 세트 "
        "스크루 탭 (하지 Ø3.3, 외경에서 D-컷 평면까지, 위치 핀 반대쪽 -Z). 토크 용량은 감속기 품번 확정 후 확인 (잠정).",
        "M6 탭은 아노다이징 뒤 재탭 또는 마스킹.",
    ]
    return Part("AM-16", "J6", "ISO 플랜지 (ISO 9409-1-50-4-M6)", AL6061, AL_ANODIZE, "CNC 선반 + 머시닝",
                [("ISO 플랜지", fl)], dims, notes, "A = 툴 체결면 (Z 8), B = 인로 축", plan_from=1.0,
                rev=REV23, date=DATE23)


REDUCER_PARTS = (ring_housing, input_carrier, eccentric_cam, cam_spacers, cycloid_disc, output_flange, output_collar)


def all_parts() -> List[Part]:
    parts: List[Part] = []
    for j in ("J2", "J3"):
        parts += [f(j) for f in REDUCER_PARTS]
        if _params(j).pin_bush_od:
            parts.append(pin_bushes(j))
    parts += [prestage_adapter(), input_sleeve()]
    # 2단계: 구동 유닛, 서스펜션 피벗
    parts += [wheel_shaft(), wheel_bearing_housing(), wheel_spacers(), pivot_clamp(), rocker_spindle(), bogie_shaft(),
              pivot_spacers(), fork_standoffs(), bogie_standoffs(), box_standoffs(), seat_spacer(), diff_post()]
    # 3단계: J1 감속기 (J3 와 같은 형상), J1 구조, 손목
    j1 = [f("J1") for f in REDUCER_PARTS]
    for prt in j1:
        prt.rev, prt.date = REV23, DATE23
    parts += j1 + [j1_turret(), j1_output_shaft(), j1_standoffs(), j4_housing(), forearm_tube(), j5_yoke(),
                   wrist_block(), iso_flange()]
    return parts


# 가공 (make) 줄 중 이 도면 세트 밖: 판재 DXF 가 있는 줄 (output/dxf), 도면이 없는 줄 (이유)
PLATE_DXF = {"AM-04": "upper_plate_J2.dxf", "AM-05": "upper_plate_J3.dxf", "AM-08": "fore_plate_J3.dxf",
             "AM-09": "fore_offset_bracket.dxf", "AM-17": "j1_base_plate.dxf", "AM-20": "shoulder_bracket.dxf",
             "AM-22": "j1_mount.dxf",
             "CH-07": "rocker_plate.dxf", "CH-08": "bogie_plate.dxf", "CH-09": "bogie_outer_plate.dxf",
             "CH-10": "front_fork.dxf", "CH-24": "diff_bar.dxf", "CH-36": "rocker_box_plate.dxf"}
NOT_DRAWN = {
    "WD-04": "예초 장치 비켜 돌기 스윙 암 — 설계 전 (2026-11-19 범위 변경, requirements-review 6.2 B 단계)",
    "WD-05": "예초 장치 높이 조절 — 설계 전 (B 단계)",
    "WD-06": "예초 장치 장착 브라켓·비산 덮개 — 설계 전 (B 단계)",
    "DK-01": "적재대 — 설계 전 (B 단계)",
    "AM-36": "J4 6810 멈춤링 스페이서 — 와셔형 판 (SUS304 Ø65 h9 × Ø59 × 1 t, 1.1·1.2 선택 끼움). AM-10 도면 주기에 치수 지정",
    "AM-06": "가스 스프링 상완 앵커 — CAD 가 스페이서 + 핀 외형뿐 (나사 미정). 감속기 세트 밖",
    "AM-21": "가스 스프링 베이스 클레비스 — CAD 에 터릿 체결 구멍 없음, 핀 일체 표현. 앵커 설계 (AM-06) 와 같이 확정",
    "AM-26": "팔 모터 커버 — ASA 3D 프린트·사출 (가공품 아님)",
    "AM-32": "J4·J6 뒤판, J5 베어링 캡, J1 래버린스 링 — 형상 CAD 없음 (래버린스 링은 터릿 AM-19 일체로 반영)",
    "DR-05": "어댑터 링 — CAD 는 구동 유닛 외형 (make_drive_unit) 에 포함, PLE060 플랜지 체결 치수 미반영",
    "DR-10": "키 허브 어댑터 — CAD 는 휠 형상에 포함, Tente 휠 허브 체결 치수 미확인",
    "DR-14": "감속기 IP54 보강 커버 — 판금·ASA, 형상 CAD 미반영 (sealing Z8)",
    "CH-29": "후방 범프 멈춤 브라켓 — CAD 가 블록 외형 (체결 구멍·판금 형태 미정)",
    "CH-32": "배터리·제어함 받침 — 판금 (전개도는 enclosure 작업 범위)",
    "EL-33": "제어함 차양 — 판금 (enclosure 작업 범위)",
    "EL-40": "SBC 방열 브래킷 — 형상 CAD 없음 (전장 범위)",
    "TL-02": "수동 퀵체인저 + 툴 브라켓 — 툴 모듈 (tool-design.md) 범위, 이번 손목 도면 밖",
}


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
    # 2·3단계 (접미사 _F, _0 … 는 몸체 구분, _key_ko 가 뗀다)
    "key_t1": "키홈 깊이", "L": "길이", "body": "몸통", "lip_t": "립 두께", "head": "머리", "root": "뿌리",
    "journal_r": "저널", "rail_w": "레일 자리 폭", "rail_bot": "레일 받침 면", "stop": "멈춤 면", "pins": "평행 핀 구멍",
    "head_t": "머리 두께", "shoulder": "어깨 위치", "total": "전장", "pin": "핀", "groove": "멈춤링 홈",
    "groove_z": "홈 위치", "groove_w": "홈 폭", "hub": "허브", "hub_h": "허브 높이", "top_tap": "윗면 M6 탭",
    "floor": "포켓 바닥", "stub_n": "-Y 축", "disc": "스커트 원판", "hub_bore": "출력축 보어", "seat_floor": "시트 어깨",
}


def _key_ko(key: str) -> str:
    return KEY_KO.get(key) or KEY_KO.get(key.rsplit("_", 1)[0], key)
CALLOUTS = "①②③④⑤⑥⑦⑧"


def _draw_plan(ax, part: Part, body: int, region, title: str, callout_start: int) -> List[str]:
    from matplotlib.patches import Circle
    shape = part.bodies[body][1]
    k = part.plan_from
    vis, hid = hlr(shape, (0, 0, k), (1, 0, 0), hidden=part.plan_hidden)
    x0, x1, y0, y1 = _bbox(vis)
    pats = [d for d in part.dims if d.body == body and d.kind in ("pattern", "holes")]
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
        if d.kind == "holes":         # 원형 배열이 아닌 구멍군: 첫 구멍에서 지시선
            hx, hy = d.pts[0][0], sign * d.pts[0][1]
            r, ang = max(math.hypot(hx, hy), 1.0), math.atan2(hy, hx)
        else:
            r = d.pcd / 2
            ax.add_patch(Circle(T(0, 0), r * s, fill=False, lw=LW_THIN, ls=(0, (8, 2, 1, 2))))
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
        elif d.kind in ("pattern", "holes"):
            spec = d.label.split(",")[0] + (f" ({d.tol})" if d.tol else "")
        item = d.label if d.kind == "gtol" else _key_ko(d.key)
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
        gen.append(f"3단계 J1 세트 ({part.id.replace('j3', 'j1')}, 별도 도면) 는 같은 형상이다. 그 수량은 이 견적에 "
                   "넣지 않는다.")
    if part.id.startswith("AM-j1-"):
        gen.append(f"1단계 J3 ({part.id.replace('j1', 'j3')}) 와 같은 형상이다 (shoulder_joint.j1_params). J3 와 한 로트로 "
                   "가공할 수 있다.")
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
        ("수량", f"{r.qty} / {part.joint} 1세트 (1단계 {r.qty})" if r.stage == 1 else f"{r.qty} / 로봇 1대 ({r.stage}단계)"),
        ("표면처리", _clip(part.treatment, 40)),
        ("가공", part.process), ("일반 공차", GENERAL_TOL),
        ("도면 번호", f"OR-K2-{part.id}"), ("개정 / 날짜", f"{part.rev} / {part.date}  견적용 (잠정)"),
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
    ax.text(rx1, ry0 - 1.5, f"{SET_TITLE[r.stage]} (WBS K2)  {sheet}", fontsize=FS - 1, ha="right", va="top")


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
    for stage, set_pdf in SET_PDFS.items():
        group = [p for p in parts if p.stage == stage]
        if not group:
            continue
        with PdfPages(out / set_pdf) as book:
            for i, part in enumerate(group, 1):
                fig = draw(part, f"{i}/{len(group)}")
                fig.savefig(out / f"{part.id}.pdf")
                book.savefig(fig)
                plt.close(fig)
                shapes = [s for _, s in part.bodies]
                comp = shapes[0] if len(shapes) == 1 else cq.Compound.makeCompound(shapes)
                cq.exporters.export(cq.Workplane().add(comp), str(out / f"{part.id}.step"))
                if any(f.endswith(".dxf") for f in part.extra_files):    # 디스크 치형 와이어 컷 윤곽
                    cq.exporters.exportDXF(cq.Workplane("XY").add(comp).section(part.bodies[0][1].BoundingBox().zlen / 2),
                                           str(out / f"{part.id}.dxf"))
                (out / f"{part.id}.json").write_text(json.dumps(part.manifest(), ensure_ascii=False, indent=1),
                                                     encoding="utf-8")
                written.append(out / f"{part.id}.pdf")
    index = ["부품 ID\t단계\t관절\t품명\t재질\t수량/세트\t파일"]
    index += [f"{p.id}\t{p.stage}\t{p.joint}\t{p.name}\t{p.material}\t{p.qty}\t{', '.join(p.manifest()['files'])}"
              for p in parts]
    index += ["", "묶음: " + ", ".join(f"{k}단계 {v}" for k, v in SET_PDFS.items()),
              "판재 DXF (output/dxf): " + ", ".join(f"{k} {v}" for k, v in PLATE_DXF.items()),
              "도면 없음: " + "; ".join(f"{k} {v}" for k, v in NOT_DRAWN.items())]
    (out / "index.txt").write_text("\n".join(index) + "\n", encoding="utf-8")
    return written


if __name__ == "__main__":
    for f in export():
        print(f.relative_to(ROOT))
