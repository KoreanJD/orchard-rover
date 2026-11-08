"""선형 정적 FEA 공통부 (WBS C7) — CadQuery 형상 → gmsh 2차 사면체 → CalculiX → von Mises.

FreeCAD GUI 없이 FreeCAD 1.1 에 들어 있는 gmsh.exe 와 ccx.exe 를 직접 부른다.
- 메시: 2차 사면체 C3D10 만 쓴다. 1차 사면체는 굽힘에서 지나치게 뻣뻣해 안전율을 높게 착각하게 한다
  (docs/productization-wbs.md "FEA 메시 주의", cantilever_check 로 다시 확인).
- 경계·하중: 노드를 좌표 조건으로 고른다. 볼트·핀·베어링 자리는 *RIGID BODY (참조점에 힘·모멘트) 로 건다.
- 평가: 노드 von Mises. 강체 결합·고정 노드 근처는 국부 특이 응력이라 exclude_mm 안을 판정에서 뺀다
  (생브낭). 뺀 영역의 최대값도 같이 낸다.

도구 경로: 환경 변수 ORCHARD_CCX, ORCHARD_GMSH 가 우선, 없으면 FreeCAD 설치 폴더를 찾는다.
단위: mm, N, MPa.
"""

from __future__ import annotations

import glob
import os
import shutil
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FREECAD_BIN_GLOBS = (
    os.path.expandvars(r"%LOCALAPPDATA%\Programs\FreeCAD*\bin"),
    r"C:\Program Files\FreeCAD*\bin",
    "/usr/bin",
)

# gmsh tet10 (0-based) 꼭짓점 4 + 변 (0-1, 1-2, 2-0, 0-3, 2-3, 1-3) → ccx C3D10 (…, 0-3, 1-3, 2-3)
_GMSH_TO_CCX_TET10 = (0, 1, 2, 3, 4, 5, 6, 7, 9, 8)
_FACES_TET10 = ((0, 1, 2, 4, 5, 6), (0, 1, 3, 4, 9, 7), (1, 2, 3, 5, 8, 9), (0, 2, 3, 6, 8, 7))


@dataclass(frozen=True)
class Material:
    name: str
    E: float        # MPa
    nu: float
    Sy: float       # 항복 (MPa), 판정 기준
    source: str = ""


# 저장소 손계산과 같은 값 (rocker_bogie_params, arm_check, cycloid_check)
AL6061_T6 = Material("Al 6061-T6", 69_000.0, 0.33, 276.0, "rocker_bogie_params.yield_mpa, arm_check.E_AL")
AL7075_T651 = Material("Al 7075-T651", 71_700.0, 0.33, 460.0, "cycloid_check.FLANGE_MATERIAL (보수 가정)")
S45C_QT = Material("S45C 조질", 205_000.0, 0.30, 490.0, "rocker_bogie_params.wheel_shaft_yield")
# 차동 핀 (M2, 2026-11-08, 잠정): JIS G 4053 SCM440 조질 σy 835 이상 → 보수 785 (rocker_bogie_params.diff_pin_yield)
SCM440_QT = Material("SCM440 조질", 205_000.0, 0.30, 785.0, "rocker_bogie_params.diff_pin_yield")


def find_tool(name: str) -> Optional[str]:
    """ccx 또는 gmsh 실행 파일 경로. 못 찾으면 None."""
    env = os.environ.get(f"ORCHARD_{name.upper()}")
    if env and Path(env).exists():
        return env
    exe = f"{name}.exe" if os.name == "nt" else name
    for pattern in FREECAD_BIN_GLOBS:
        for d in sorted(glob.glob(pattern), reverse=True):
            cand = Path(d) / exe
            if cand.exists():
                return str(cand)
    return shutil.which(name)


def available() -> bool:
    return find_tool("ccx") is not None and find_tool("gmsh") is not None


# ---------------------------------------------------------------------------
# 메시
# ---------------------------------------------------------------------------
@dataclass
class Mesh:
    nodes: np.ndarray            # (N, 3)
    tets: np.ndarray             # (M, 10) 노드 인덱스 (0-based), ccx C3D10 순서 (order 1 이면 (M, 4))
    surface: np.ndarray          # (N,) bool, 표면 노드
    order: int = 2
    straight: bool = False       # 곧은 변 2차 요소로 다시 만든 메시

    @property
    def centroids(self) -> np.ndarray:
        return self.nodes[self.tets[:, :4]].mean(axis=1)

    @property
    def n_nodes(self) -> int:
        return len(self.nodes)


def _surface_mask(tets: np.ndarray, n_nodes: int, order: int) -> np.ndarray:
    faces = _FACES_TET10 if order == 2 else ((0, 1, 2), (0, 1, 3), (1, 2, 3), (0, 2, 3))
    allf = np.concatenate([tets[:, list(f)] for f in faces], axis=0)
    key = np.sort(allf[:, :3], axis=1)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    boundary = allf[cnt[inv.ravel()] == 1]
    mask = np.zeros(n_nodes, dtype=bool)
    mask[boundary.ravel()] = True
    return mask


def _read_msh22(path: Path, order: int) -> Mesh:
    lines = path.read_text().splitlines()
    i = lines.index("$Nodes")
    n = int(lines[i + 1])
    raw = np.array([list(map(float, s.split())) for s in lines[i + 2:i + 2 + n]])
    ids = raw[:, 0].astype(int)
    index = np.full(ids.max() + 1, -1, dtype=int)
    index[ids] = np.arange(n)
    nodes = raw[:, 1:4]
    j = lines.index("$Elements")
    m = int(lines[j + 1])
    etype, nn = (11, 10) if order == 2 else (4, 4)
    tets = []
    for s in lines[j + 2:j + 2 + m]:
        v = s.split()
        if int(v[1]) == etype:
            ntag = int(v[2])
            tets.append([int(x) for x in v[3 + ntag:3 + ntag + nn]])
    t = index[np.array(tets, dtype=int)]
    if order == 2:
        t = t[:, list(_GMSH_TO_CCX_TET10)]
    # 요소에 쓰이지 않는 노드 (표면 메시만의 노드 없음이 보통이지만 안전하게) 는 그대로 둔다
    return Mesh(nodes=nodes, tets=t, surface=_surface_mask(t, n, order), order=order)


def mesh_step(step: Path, size: float, workdir: Path, order: int = 2, size_min: Optional[float] = None,
              refine: Sequence[Tuple[Tuple[float, float, float], float, float]] = (),
              straight: bool = False) -> Mesh:
    """STEP 을 gmsh 로 사면체 메시. size: 최대 요소 크기 (mm).

    refine: ((x, y, z), 반경, 크기) — 점 둘레 구 안을 더 잘게 (Ball 필드).
    여러 솔리드는 Coherence 로 맞닿은 면을 공유 (재료 구분용).
    straight=True: 2차 요소의 중간 노드를 곧은 변 위에 둔다 (곡면 근사가 거칠어지지만 야코비안이 뒤집히지 않음).
    """
    gmsh = find_tool("gmsh")
    if gmsh is None:
        raise RuntimeError("gmsh 를 찾지 못함 (FreeCAD 1.1 설치 또는 ORCHARD_GMSH)")
    workdir.mkdir(parents=True, exist_ok=True)
    geo = workdir / "mesh.geo"
    out = workdir / "mesh.msh"
    txt = [
        'SetFactory("OpenCASCADE");',
        f'Merge "{Path(step).resolve().as_posix()}";',
        "Coherence;",
        f"Mesh.CharacteristicLengthMax = {size};",
        f"Mesh.CharacteristicLengthMin = {size_min if size_min else min([size / 4] + [r[2] for r in refine])};",
        "Mesh.CharacteristicLengthFromCurvature = 1;",
        "Mesh.MinimumElementsPerTwoPi = 16;",
        f"Mesh.ElementOrder = {order};",
        f"Mesh.SecondOrderLinear = {1 if straight else 0};",
        "Mesh.HighOrderOptimize = 2;",
        "Mesh.Algorithm3D = 1;",
        "Mesh.Optimize = 1;",
        "Mesh.MshFileVersion = 2.2;",
        "Mesh.Binary = 0;",
        "Mesh.SaveAll = 0;",
        "General.NumThreads = 8;",
    ]
    fields = []
    for k, ((x, y, z), r, s) in enumerate(refine, start=1):
        txt += [f"Field[{k}] = Ball;", f"Field[{k}].XCenter = {x};", f"Field[{k}].YCenter = {y};",
                f"Field[{k}].ZCenter = {z};", f"Field[{k}].Radius = {r};", f"Field[{k}].VIn = {s};",
                f"Field[{k}].VOut = {size};"]
        fields.append(k)
    if fields:
        k = len(fields) + 1
        txt += [f"Field[{k}] = Min;", f"Field[{k}].FieldsList = {{{', '.join(map(str, fields))}}};",
                f"Background Field = {k};", "Mesh.CharacteristicLengthExtendFromBoundary = 0;"]
    txt += ["Mesh 3;", "Physical Volume(1) = Volume{:};", f'Save "{out.as_posix()}";']
    geo.write_text("\n".join(txt) + "\n")
    r = subprocess.run([gmsh, str(geo), "-0", "-nopopup"], capture_output=True, text=True, cwd=workdir)
    if r.returncode != 0 or not out.exists():
        raise RuntimeError(f"gmsh 실패: {r.stdout[-2000:]} {r.stderr[-2000:]}")
    return _read_msh22(out, order)


def export_step(shape, path: Path) -> Path:
    """CadQuery Workplane/Shape → STEP."""
    import cadquery as cq

    path.parent.mkdir(parents=True, exist_ok=True)
    obj = shape.val() if isinstance(shape, cq.Workplane) else shape
    if isinstance(shape, cq.Workplane) and len(shape.vals()) > 1:
        obj = cq.Compound.makeCompound([v for v in shape.vals()])
    cq.exporters.export(cq.Workplane().add(obj), str(path))
    return path


# ---------------------------------------------------------------------------
# 모델
# ---------------------------------------------------------------------------
@dataclass
class RigidLoad:
    """노드 집합을 강체로 묶고 참조점에 힘·모멘트. fix: 참조점 고정 자유도 (1~3 병진, 4~6 회전)."""
    name: str
    nodes: np.ndarray
    ref: Tuple[float, float, float]
    force: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    moment: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    fix: Tuple[int, ...] = ()


@dataclass
class Model:
    mesh: Mesh
    materials: List[Tuple[Material, np.ndarray]]     # (재료, 요소 bool 마스크)
    fixed: List[Tuple[str, np.ndarray, Tuple[int, ...]]] = field(default_factory=list)   # (이름, 노드, 자유도)
    rigid: List[RigidLoad] = field(default_factory=list)


@dataclass
class Result:
    mesh: Mesh
    vm: np.ndarray               # (N,) von Mises, MPa
    disp: np.ndarray             # (N, 3) mm
    bc_nodes: np.ndarray         # 고정·강체 노드 인덱스
    sy: np.ndarray               # (N,) 노드 항복 (그 노드에 붙은 재료 중 낮은 값)
    mat_of_node: np.ndarray      # (N,) 재료 번호
    bc_sets: Dict[str, np.ndarray] = field(default_factory=dict)   # 이름별 경계 노드

    def far_mask(self, exclude_mm: float, only: Optional[Sequence[str]] = None) -> np.ndarray:
        """경계 노드 (only 가 있으면 그 이름들만) 에서 exclude_mm 보다 먼 노드."""
        from scipy.spatial import cKDTree

        nodes = self.bc_nodes if only is None else np.unique(np.concatenate([self.bc_sets[k] for k in only]))
        if exclude_mm <= 0 or len(nodes) == 0:
            return np.ones(self.mesh.n_nodes, dtype=bool)
        d, _ = cKDTree(self.mesh.nodes[nodes]).query(self.mesh.nodes)
        return d > exclude_mm

    def worst(self, exclude_mm: float, region: Optional[np.ndarray] = None,
              only: Optional[Sequence[str]] = None) -> Dict[str, float]:
        """판정값: exclude_mm 밖 (그리고 region 안) 노드의 최소 안전율 = Sy / vM."""
        mask = self.far_mask(exclude_mm, only)
        if region is not None:
            mask &= region
        ratio = np.where(mask, self.vm / self.sy, -1.0)
        k = int(np.argmax(ratio))
        allk = int(np.argmax(self.vm / self.sy))
        return {"vm": float(self.vm[k]), "sf": float(self.sy[k] / self.vm[k]), "node": k,
                "x": float(self.mesh.nodes[k, 0]), "y": float(self.mesh.nodes[k, 1]), "z": float(self.mesh.nodes[k, 2]),
                "vm_peak_all": float(self.vm[allk]), "sf_peak_all": float(self.sy[allk] / self.vm[allk]),
                "max_disp": float(np.linalg.norm(self.disp, axis=1).max())}


def _fmt_ids(ids: np.ndarray) -> str:
    ids = list(map(int, ids))
    return "\n".join(", ".join(str(i) for i in ids[k:k + 12]) for k in range(0, len(ids), 12))


def write_inp(model: Model, path: Path) -> None:
    m = model.mesh
    etype = "C3D10" if m.order == 2 else "C3D4"
    out = ["*HEADING", "orchard_rover fea_core", "*NODE"]
    out += [f"{i + 1}, {x:.6f}, {y:.6f}, {z:.6f}" for i, (x, y, z) in enumerate(m.nodes)]
    n_extra = m.n_nodes
    refs = []
    for rb in model.rigid:
        ref, rot = n_extra + 1, n_extra + 2
        n_extra += 2
        out += [f"{ref}, {rb.ref[0]:.6f}, {rb.ref[1]:.6f}, {rb.ref[2]:.6f}",
                f"{rot}, {rb.ref[0]:.6f}, {rb.ref[1]:.6f}, {rb.ref[2]:.6f}"]
        refs.append((ref, rot))
    for k, (_, mask) in enumerate(model.materials):
        ids = np.nonzero(mask)[0]
        out.append(f"*ELEMENT, TYPE={etype}, ELSET=EM{k}")
        out += [f"{e + 1}, " + ", ".join(str(int(n) + 1) for n in m.tets[e]) for e in ids]
    for k, (mat, _) in enumerate(model.materials):
        out += [f"*MATERIAL, NAME=M{k}", "*ELASTIC", f"{mat.E}, {mat.nu}", f"*SOLID SECTION, ELSET=EM{k}, MATERIAL=M{k}"]
    for name, nodes, _ in model.fixed:
        out += [f"*NSET, NSET=F_{name}", _fmt_ids(np.asarray(nodes) + 1)]
    for rb, (ref, rot) in zip(model.rigid, refs):
        out += [f"*NSET, NSET=R_{rb.name}", _fmt_ids(np.asarray(rb.nodes) + 1),
                f"*RIGID BODY, NSET=R_{rb.name}, REF NODE={ref}, ROT NODE={rot}"]
    out += ["*STEP", "*STATIC", "*BOUNDARY"]
    for name, _, dofs in model.fixed:
        for d in dofs:
            out.append(f"F_{name}, {d}, {d}, 0.0")
    for rb, (ref, rot) in zip(model.rigid, refs):
        for d in rb.fix:
            out.append(f"{ref if d <= 3 else rot}, {(d - 1) % 3 + 1}, {(d - 1) % 3 + 1}, 0.0")
    out.append("*CLOAD")
    for rb, (ref, rot) in zip(model.rigid, refs):
        for d in range(3):
            if rb.force[d] and (d + 1) not in rb.fix:
                out.append(f"{ref}, {d + 1}, {rb.force[d]:.6f}")
            if rb.moment[d] and (d + 4) not in rb.fix:
                out.append(f"{rot}, {d + 1}, {rb.moment[d]:.6f}")
    out += ["*NODE FILE", "U", "*EL FILE", "S", "*END STEP"]
    path.write_text("\n".join(out) + "\n")


def _parse_frd(path: Path, n_nodes: int) -> Tuple[np.ndarray, np.ndarray]:
    disp = np.zeros((n_nodes, 3))
    stress = np.zeros((n_nodes, 6))
    block = None
    with open(path, "r") as f:
        for line in f:
            if line.startswith(" -4"):
                name = line.split()[1]
                block = name if name in ("DISP", "STRESS") else "skip"
                continue
            if line.startswith(" -3"):
                block = None
                continue
            if block in ("DISP", "STRESS") and line.startswith(" -1"):
                s = line.rstrip("\n")
                k = 3 if block == "DISP" else 6
                width = len(s) - 3 - 12 * k
                nid = int(s[3:3 + width])
                vals = [float(s[3 + width + 12 * j:3 + width + 12 * (j + 1)]) for j in range(k)]
                if nid <= n_nodes:
                    (disp if block == "DISP" else stress)[nid - 1] = vals
    return disp, stress


def von_mises(s: np.ndarray) -> np.ndarray:
    sxx, syy, szz, sxy, syz, szx = s.T
    return np.sqrt(0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2)
                   + 3.0 * (sxy ** 2 + syz ** 2 + szx ** 2))


def solve(model: Model, workdir: Optional[Path] = None, threads: int = 8) -> Result:
    ccx = find_tool("ccx")
    if ccx is None:
        raise RuntimeError("ccx 를 찾지 못함 (FreeCAD 1.1 설치 또는 ORCHARD_CCX)")
    tmp = None
    if workdir is None:
        tmp = tempfile.TemporaryDirectory()
        workdir = Path(tmp.name)
    workdir.mkdir(parents=True, exist_ok=True)
    write_inp(model, workdir / "job.inp")
    env = dict(os.environ, OMP_NUM_THREADS=str(threads), CCX_NPROC_EQUATION_SOLVER=str(threads))
    r = subprocess.run([ccx, "-i", "job"], cwd=workdir, capture_output=True, text=True, env=env)
    frd = workdir / "job.frd"
    if r.returncode != 0 or not frd.exists() or "ERROR" in r.stdout:
        raise RuntimeError(f"ccx 실패: {r.stdout[-3000:]}")
    m = model.mesh
    disp, stress = _parse_frd(frd, m.n_nodes)
    vm = von_mises(stress)
    sy = np.full(m.n_nodes, np.inf)
    mat_of = np.zeros(m.n_nodes, dtype=int)
    for k, (mat, mask) in enumerate(model.materials):
        nodes = np.unique(m.tets[mask].ravel())
        lower = mat.Sy < sy[nodes]
        sy[nodes[lower]] = mat.Sy
        mat_of[nodes[lower]] = k
    bc = [n for _, n, _ in model.fixed] + [rb.nodes for rb in model.rigid]
    bc_nodes = np.unique(np.concatenate(bc)) if bc else np.zeros(0, dtype=int)
    sets = {name: np.asarray(n) for name, n, _ in model.fixed}
    sets.update({rb.name: np.asarray(rb.nodes) for rb in model.rigid})
    res = Result(mesh=m, vm=vm, disp=disp, bc_nodes=bc_nodes, sy=sy, mat_of_node=mat_of, bc_sets=sets)
    if tmp is not None:
        tmp.cleanup()
    return res


# ---------------------------------------------------------------------------
# 노드 선택 도우미
# ---------------------------------------------------------------------------
def on_cylinder(mesh: Mesh, center: Sequence[float], axis: Sequence[float], radius: float, tol: float = 0.3,
                span: Optional[Tuple[float, float]] = None, surface_only: bool = True,
                half: Optional[Sequence[float]] = None) -> np.ndarray:
    """축 (center, axis) 둘레 반경 radius 원통면의 노드. span: 축 방향 구간 (center 기준).
    half: 이 방향 쪽 반원만 (접촉면 근사)."""
    c, a = np.asarray(center, float), np.asarray(axis, float) / np.linalg.norm(axis)
    d = mesh.nodes - c
    t = d @ a
    radial = d - np.outer(t, a)
    r = np.linalg.norm(radial, axis=1)
    mask = np.abs(r - radius) < tol
    if span is not None:
        mask &= (t >= span[0] - 1e-6) & (t <= span[1] + 1e-6)
    if surface_only:
        mask &= mesh.surface
    if half is not None:
        h = np.asarray(half, float)
        mask &= radial @ h > 0.0
    return np.nonzero(mask)[0]


def on_plane(mesh: Mesh, axis: int, value: float, tol: float = 0.05,
             where: Optional[Callable[[np.ndarray], np.ndarray]] = None) -> np.ndarray:
    """좌표 axis (0 X, 1 Y, 2 Z) 가 value 인 면의 표면 노드, where(nodes) 로 더 거른다."""
    mask = (np.abs(mesh.nodes[:, axis] - value) < tol) & mesh.surface
    if where is not None:
        mask &= where(mesh.nodes)
    return np.nonzero(mask)[0]


def annulus(mesh: Mesh, axis: int, value: float, center2: Tuple[float, float], r_in: float, r_out: float,
            tol: float = 0.05) -> np.ndarray:
    """면 (좌표 axis = value) 위 고리 r_in..r_out 노드. center2 는 나머지 두 좌표 (오름차순 축)."""
    others = [k for k in range(3) if k != axis]

    def where(n):
        rr = np.hypot(n[:, others[0]] - center2[0], n[:, others[1]] - center2[1])
        return (rr >= r_in - 1e-6) & (rr <= r_out + 1e-6)

    return on_plane(mesh, axis, value, tol, where)


# ---------------------------------------------------------------------------
# 검증: 외팔보 (보 이론, docs/productization-wbs.md)
# ---------------------------------------------------------------------------
def cantilever_check(order: int = 2, size: float = 6.0, workdir: Optional[Path] = None) -> Dict[str, float]:
    """Al 각봉 20×20×200 외팔보, 끝단 1,000 N. FEA 끝 처짐·뿌리 응력을 보 이론 (굽힘 + 전단) 과 비교.

    뿌리 응력은 고정면의 특이를 피해 뿌리에서 40 mm 떨어진 단면의 윗면 값으로 본다 (σ = M c / I).
    """
    import cadquery as cq

    L, b, P = 200.0, 20.0, 1000.0
    mat = AL6061_T6
    with tempfile.TemporaryDirectory() as td:
        wd = Path(workdir) if workdir else Path(td)
        step = export_step(cq.Workplane("XY").box(L, b, b, centered=(False, True, True)), wd / "beam.step")
        mesh = mesh_step(step, size, wd, order=order)
        root = on_plane(mesh, 0, 0.0)
        tip = on_plane(mesh, 0, L)
        model = Model(mesh, [(mat, np.ones(len(mesh.tets), dtype=bool))],
                      fixed=[("root", root, (1, 2, 3))],
                      rigid=[RigidLoad("tip", tip, (L, 0.0, 0.0), force=(0.0, 0.0, -P))])
        res = solve(model, wd)
    i = b ** 4 / 12.0
    g = mat.E / (2 * (1 + mat.nu))
    d_theory = P * L ** 3 / (3 * mat.E * i) + P * L / ((5.0 / 6.0) * g * b * b)
    tip_nodes = np.abs(mesh.nodes[:, 0] - L) < 1e-6
    d_fea = -float(res.disp[tip_nodes, 2].mean())
    x_s = 40.0
    sec = (np.abs(mesh.nodes[:, 0] - x_s) < size / 2) & (np.abs(mesh.nodes[:, 2] - b / 2) < 1e-6) \
        & (np.abs(mesh.nodes[:, 1]) < b / 4)
    s_fea = float(res.vm[sec].mean()) if sec.any() else float("nan")
    s_theory = P * (L - x_s) * (b / 2) / i
    return {"tip_fea": d_fea, "tip_theory": d_theory, "tip_ratio": d_fea / d_theory,
            "sigma_fea": s_fea, "sigma_theory": s_theory, "sigma_ratio": s_fea / s_theory,
            "elements": len(mesh.tets), "nodes": mesh.n_nodes, "order": order}
