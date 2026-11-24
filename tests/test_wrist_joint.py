"""J4 6810 외륜 멈춤 (2026-11-19): 스페이서 + 홀용 C형 멈춤링 JIS 65 (이와타 JO-65, MISUMI 221000767588).

구매품 치수 (Q3) 와 하우징 축방향 적층을 고정한다. 카탈로그 값은 docs/misumi-ledger.csv JO-65 행."""

from __future__ import annotations

import itertools

import pytest

from orchard_rover import wrist_joint as wj


@pytest.fixture(scope="module")
def wrist():
    w = wj.WristParams()
    return w, wj.build_wrist(w)


def test_jo65_catalog_dims_pinned() -> None:
    """JO-65: 홈 지름 68.0 (+0.3/0), 홈 폭 2.70 (+0.14/0), 링 두께 2.50. JIS n 최소 2.5 이상 남김."""
    assert wj.J4_RING_GROOVE == (68.0, 2.7)
    assert wj.J4_RING[0] == 2.5
    assert wj.J4_RING_LAND >= 2.5
    assert wj.J4_SPACER[0] == 65.0 and wj.J4_SPACER[1] > 53.6     # 링 귀 안쪽 (설치 약 Ø53.6) 보다 크게 → 외륜만 누름


def test_housing_stack_closes() -> None:
    """하우징 길이 = 6810 자리 + 폭 7 + 스페이서 + 홈 폭 + 홈 앞 살."""
    w = wj.WristParams()
    stack = wj.J4_BRG_U + 7.0 + wj.J4_SPACER[2] + wj.J4_RING_GROOVE[1] + wj.J4_RING_LAND
    assert w.j4_housing_len == pytest.approx(stack)


def test_retention_parts_fit(wrist) -> None:
    """6810·스페이서·링이 차례로 닿고 하우징·허브와 겹치지 않는다. 링은 하우징 홈 안, 허브와 반경 3 이상."""
    w, s = wrist
    names = ("j4_housing", "j4_bearing", "j4_bearing_spacer", "j4_bearing_ring", "forearm_tube")
    for a, b in itertools.combinations(names, 2):
        assert s[a][0].val().intersect(s[b][0].val()).Volume() < 1e-3, (a, b)
    brg, sp, ring = (s[k][0].val().BoundingBox() for k in ("j4_bearing", "j4_bearing_spacer", "j4_bearing_ring"))
    assert sp.xmin == pytest.approx(brg.xmax) and ring.xmin == pytest.approx(sp.xmax)
    x_h = w.x_j3 + w.j4_offset
    assert ring.xmin - x_h == pytest.approx(wj.J4_BRG_U + 7.0 + wj.J4_SPACER[2])
    assert ring.ymax == pytest.approx(wj.J4_RING_GROOVE[0] / 2)
    assert s["j4_bearing_ring"][0].val().distance(s["forearm_tube"][0].val()) >= 3.0
