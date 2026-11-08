"""G5: URDF 관절 원점·축이 생성기, 설계 시트, CAD 형상과 0.01 mm 이내 (plan_urdf_cad.py)."""

from __future__ import annotations

import numpy as np
import pytest

from orchard_rover import plan_urdf_cad as puc


def test_urdf_chain_has_no_rotated_origins() -> None:
    """원점 회전(rpy)이 없어야 홈 자세 누적이 단순 합이 된다 (urdf_tool0_mm 전제)."""
    for name, j in puc.urdf_joints().items():
        assert j["rpy"] == (0.0, 0.0, 0.0), name


def test_urdf_matches_generator_and_design_sheet() -> None:
    u = puc.urdf_axes()
    rows = puc.compare(u, puc.generator_axes(), "gen") + puc.compare(u, puc.design_axes(), "sheet")
    bad = [r for r in rows if not r.ok]
    assert not bad, bad
    assert len(rows) == 12


def test_tool0_at_flange_face() -> None:
    from orchard_rover.mass_budget import X_FLANGE
    from orchard_rover.arm_workspace import J2_ORIGIN

    assert np.allclose(puc.urdf_tool0_mm(), (J2_ORIGIN[0] + X_FLANGE, 0.0, J2_ORIGIN[2]), atol=puc.TOL_MM)


def test_compare_detects_offset() -> None:
    """판정 함수가 0.01 mm 를 넘는 어긋남을 실제로 잡는지 (축선 거리, 방향, 축 위치)."""
    u = puc.urdf_axes()
    ref = dict(puc.design_axes())
    a = ref["J3"]
    ref["J3"] = puc.Axis((a.point[0], a.point[1], a.point[2] + 0.02), a.direction)
    ref["J5"] = puc.Axis(ref["J5"].point, (0.0, -1.0, 0.0005))
    f = ref["J6"]
    ref["J6"] = puc.Axis(f.point, f.direction, f.face + 0.02)
    bad = {r.joint for r in puc.compare(u, ref, "x") if not r.ok}
    assert bad == {"J3", "J5", "J6"}
    # 축 방향으로만 옮긴 점은 같은 축선이다 (J2 는 Y 방향)
    b = puc.design_axes()["J2"]
    ref2 = dict(puc.design_axes())
    ref2["J2"] = puc.Axis((b.point[0], b.point[1] + 50.0, b.point[2]), b.direction)
    assert all(r.ok for r in puc.compare(u, ref2, "y"))


@pytest.mark.slow
def test_urdf_matches_cad_geometry() -> None:
    """CAD 부품의 원형 모서리 (베어링·보어·플랜지) 로 찾은 관절 축과 URDF 가 0.01 mm·0.01° 이내."""
    rows = puc.compare(puc.urdf_axes(), puc.cad_axes(), "cad")
    bad = [r for r in rows if not r.ok]
    assert not bad, bad
