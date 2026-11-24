"""URDF 관절 원점·축 ↔ CAD 대조 (WBS G5 "URDF가 CAD와 0.01 mm 이내").

세 곳을 비교한다.
  1. URDF 파일 (output/urdf/.../orchard_rover.urdf, urdf_export.py 생성물). 홈 자세에서 관절 원점과 축을 누적한다.
  2. 설계 값: 질량 시트 (mass_budget.X_J3·X_J5·X_FLANGE), 작업 영역 (arm_workspace.J2_ORIGIN·링크 길이),
     손목 (wrist_joint.WristParams.j4_offset), 생성기 (urdf_export.joint_frames). 파일이 생성기와 같은지도 본다.
  3. CAD 형상: 관절 축을 감싸는 부품의 원형 모서리 중심 (가장 큰 원). 축 방향은 원의 법선.
       J1 cross_roller (Z), J2 shoulder_bracket 보어 (Y, base_joint 가 구동체 좌표로 만든 부품이라 J2_ORIGIN 과 독립),
       J3 J3_output_bearing (Y), J4 j4_bearing (X) + j4_housing 뒷면, J5 j5_bearing (Y), J6 iso_flange (X) + 앞면.
     팔 부품은 팔 좌표라 transport_check.J2_ORIGIN 만큼 옮긴다 (motion_check 과 같은 배치).

판정: 회전 관절은 URDF 원점이 CAD 축선에서 떨어진 거리 ≤ 0.01 mm, 축 방향 차 ≤ 0.01° (부호는 관절 방향 정의라
보지 않는다). J4·J6 은 축 위 위치도 하우징 뒷면·플랜지 앞면과 비교한다 (URDF 링크 원점 정의).
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = ROOT / "output" / "urdf" / "orchard_rover_description" / "urdf" / "orchard_rover.urdf"
TOL_MM = 0.01
TOL_DEG = 0.01
JOINT_NAMES = ("J1", "J2", "J3", "J4", "J5", "J6")

Vec = np.ndarray


@dataclass(frozen=True)
class Axis:
    point: Tuple[float, float, float]     # 구동체 좌표 mm
    direction: Tuple[float, float, float]
    face: Optional[float] = None          # 축 방향 위치 기준 (J4·J6: X mm)


def _rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def urdf_joints(path: Path = URDF_PATH) -> Dict[str, dict]:
    root = ET.parse(path).getroot()
    out = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        ax = j.find("axis")
        out[j.get("name")] = {
            "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
            "xyz_mm": np.array([float(v) for v in o.get("xyz").split()]) * 1000.0,
            "rpy": tuple(float(v) for v in o.get("rpy", "0 0 0").split()),
            "axis": np.array([float(v) for v in ax.get("xyz").split()]) if ax is not None else None,
        }
    return out


def urdf_axes(path: Path = URDF_PATH) -> Dict[str, Axis]:
    """홈 자세 (관절각 0) 에서 각 관절의 원점·축 (구동체 좌표)."""
    joints = urdf_joints(path)
    by_child = {j["child"]: (n, j) for n, j in joints.items()}
    cache: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}

    def frame(link: str) -> Tuple[np.ndarray, np.ndarray]:
        if link in cache:
            return cache[link]
        if link not in by_child:
            cache[link] = (np.eye(3), np.zeros(3))
            return cache[link]
        _, j = by_child[link]
        r0, p0 = frame(j["parent"])
        cache[link] = (r0 @ _rpy(*j["rpy"]), p0 + r0 @ j["xyz_mm"])
        return cache[link]

    out = {}
    for name, j in joints.items():
        if j["type"] != "revolute":
            continue
        r, p = frame(j["child"])
        d = r @ j["axis"]
        out[name] = Axis(tuple(p), tuple(d / np.linalg.norm(d)))
    return out


def urdf_tool0_mm(path: Path = URDF_PATH) -> np.ndarray:
    """홈 자세 tool0 원점 (구동체 mm)."""
    joints = urdf_joints(path)
    p = np.zeros(3)
    link = "tool0"
    by_child = {j["child"]: j for j in joints.values()}
    while link in by_child:                 # rpy 가 모두 0 인 체인 (시험이 확인)
        j = by_child[link]
        p = p + j["xyz_mm"]
        link = j["parent"]
    return p


def design_axes() -> Dict[str, Axis]:
    """설계 시트 값으로 만든 관절 축 (홈 자세, 구동체 좌표 mm). CAD 를 만들지 않는다."""
    from orchard_rover.arm_workspace import J2_ORIGIN, L_FORE, L_UPPER
    from orchard_rover.mass_budget import X_FLANGE, X_J3, X_J5
    from orchard_rover.wrist_joint import WristParams

    assert X_J3 == L_UPPER and X_J5 == L_UPPER + L_FORE, "질량 시트와 작업 영역 길이가 다르다"
    ox, oy, oz = J2_ORIGIN
    x_j4 = X_J3 + WristParams(x_j3=X_J3, x_flange=X_FLANGE).j4_offset
    z, y_neg, x = (0.0, 0.0, 1.0), (0.0, -1.0, 0.0), (1.0, 0.0, 0.0)
    return {"J1": Axis((ox, oy, oz), z), "J2": Axis((ox, oy, oz), y_neg),
            "J3": Axis((ox + X_J3, oy, oz), y_neg), "J4": Axis((ox + x_j4, oy, oz), x, ox + x_j4),
            "J5": Axis((ox + X_J5, oy, oz), y_neg), "J6": Axis((ox + X_FLANGE, oy, oz), x, ox + X_FLANGE)}


def generator_axes() -> Dict[str, Axis]:
    """urdf_export.joint_frames (생성기) 의 홈 자세 축. 파일이 생성기 최신 값인지 확인용."""
    from orchard_rover.urdf_export import joint_frames, link_origins

    org = link_origins()
    return {j: Axis(org[child], axis) for j, _, child, _, axis in joint_frames()}


# ---------------------------------------------------------------------------
# CAD 형상에서 축 추출 (느림: 팔·J1 조립을 만든다, 약 35 s)
# ---------------------------------------------------------------------------
def _largest_circle(shape, normal_axis: int) -> Tuple[np.ndarray, np.ndarray, float]:
    best = None
    for e in shape.Edges():
        if e.geomType() != "CIRCLE":
            continue
        n = np.array(e.normal().toTuple())
        if abs(abs(n[normal_axis]) - 1.0) > 1e-9:
            continue
        r = e.radius()
        if best is None or r > best[2] + 1e-9:
            best = (np.array(e.arcCenter().toTuple()), n, r)
    if best is None:
        raise ValueError("축 방향 원형 모서리 없음")
    return best


def cad_axes() -> Dict[str, Axis]:
    import cadquery as cq

    from orchard_rover.arm_assembly import build_arm
    from orchard_rover.base_joint import BaseJointParams, build_j1
    from orchard_rover.motion_check import _walk
    from orchard_rover.rocker_bogie_params import SuspensionParams
    from orchard_rover.shoulder_joint import ShoulderParams
    from orchard_rover.transport_check import J2_ORIGIN

    arm: Dict[str, object] = {}
    _walk(build_arm(j2_adapter=False), cq.Location(), arm)
    j1: Dict[str, object] = {}
    _walk(build_j1(BaseJointParams(), SuspensionParams(), ShoulderParams())[0], cq.Location(), j1)
    org = np.array(J2_ORIGIN)

    def ax(shape, i: int, offset=np.zeros(3), face: Optional[float] = None) -> Axis:
        c, n, _ = _largest_circle(shape, i)
        return Axis(tuple(c + offset), tuple(n), face)

    return {
        "J1": ax(j1["cross_roller"], 2),
        "J2": ax(j1["shoulder_bracket"], 1),
        "J3": ax(arm["J3_output_bearing"], 1, org),
        "J4": ax(arm["j4_bearing"], 0, org, arm["j4_housing"].BoundingBox().xmin + org[0]),
        "J5": ax(arm["j5_bearing"], 1, org),
        "J6": ax(arm["iso_flange"], 0, org, arm["iso_flange"].BoundingBox().xmax + org[0]),
    }


# ---------------------------------------------------------------------------
# 비교
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Row:
    joint: str
    source: str
    offset_mm: float        # URDF 원점 ↔ 기준 축선 거리
    angle_deg: float        # 축 방향 차 (부호 무시)
    face_mm: float          # 축 방향 위치 차 (J4·J6, 없으면 0)

    @property
    def ok(self) -> bool:
        return self.offset_mm <= TOL_MM and self.angle_deg <= TOL_DEG and self.face_mm <= TOL_MM


def compare(urdf: Dict[str, Axis], ref: Dict[str, Axis], source: str) -> List[Row]:
    rows = []
    for j in JOINT_NAMES:
        u, r = urdf[j], ref[j]
        d = np.array(r.direction) / np.linalg.norm(r.direction)
        du = np.array(u.direction) / np.linalg.norm(u.direction)
        w = np.array(u.point) - np.array(r.point)
        off = float(np.linalg.norm(w - np.dot(w, d) * d))
        ang = math.degrees(math.acos(min(1.0, abs(float(np.dot(d, du))))))
        face = 0.0
        if r.face is not None:
            k = int(np.argmax(np.abs(d)))
            face = abs(u.point[k] - r.face)
        rows.append(Row(j, source, off, ang, face))
    return rows


def report(with_cad: bool = True) -> Tuple[str, List[Row]]:
    u = urdf_axes()
    rows = compare(u, generator_axes(), "생성기") + compare(u, design_axes(), "설계 시트")
    if with_cad:
        rows += compare(u, cad_axes(), "CAD 형상")
    lines = ["=== URDF ↔ CAD 관절 대조 (G5, orchard_rover/plan_urdf_cad.py) ===",
             f"기준: 축선 거리 ≤ {TOL_MM} mm, 축 방향 ≤ {TOL_DEG}°, J4·J6 축 위치 ≤ {TOL_MM} mm",
             f"{'관절':4s} {'기준':10s} {'축선 거리 mm':>12s} {'방향 차 °':>10s} {'축 위치 mm':>10s} 판정"]
    for r in rows:
        lines.append(f"{r.joint:4s} {r.source:10s} {r.offset_mm:12.6f} {r.angle_deg:10.6f} {r.face_mm:10.6f} "
                     f"{'OK' if r.ok else 'NG'}")
    lines.append(f"tool0 홈 위치 (mm): {tuple(round(float(v), 6) for v in urdf_tool0_mm())}")
    lines.append(f"전체 {len(rows)} 항목, 불합격 {sum(not r.ok for r in rows)}")
    return "\n".join(lines), rows


def main(with_cad: bool = True) -> str:
    txt, _ = report(with_cad)
    out = ROOT / "sim" / "results"
    out.mkdir(parents=True, exist_ok=True)
    (out / "urdf_cad_check.txt").write_text(txt + "\n", encoding="utf-8")
    return txt


if __name__ == "__main__":
    print(main())
