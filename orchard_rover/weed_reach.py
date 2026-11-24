"""밑동 제초 도달 범위: 툴 길이별로 팔이 지면 풀에 닿는 평면 영역 (H6 2차 후보, 2026-11-11 검토).

`arm_workspace.fk` 와 같은 링크 (J2 축 (300, 958), 상완 500, 전완 422, 손목 128) 에 툴 길이 L 을 붙인다.
J1 요는 피치 평면을 J1 축 (X 300, Y 0) 둘레로 돌린다. 판정:

- 툴 끝 높이 50~150 mm, 툴이 수평에서 아래로 20° 이상 (예초 헤드 각도)
- 상완·전완·플랜지 높이 30 mm 이상 (`arm_workspace.GROUND_CLEAR`)
- 팔 링크 (J2 → 툴 끝, 선분 14 등분) 가 차체 외곽 상자에서 15 mm 이상 떨어짐.
  상자는 조립 STEP 외곽 X −591~602, Y ±591, 높이 800 (보수적, 실제 옆면은 비어 있다)

결과는 J1 방위각마다 닿는 반경 (J1 축 기준) 의 최소·최대다. 과수원 값 (열 간 4 m 는 사진 판독, 수관 폭·주 간은 가정) 은
`docs/weeding-reach.md` 에 있다.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, Tuple

import numpy as np

from orchard_rover import arm_workspace as aw

BODY_BOX = (-591.0, 602.0, -591.0, 591.0, 800.0)   # x0, x1, y0, y1, z 위 (mm)
BODY_MARGIN = 15.0
TIP_Z = (50.0, 150.0)
TOOL_DOWN_DEG = -20.0
J1_XY = (300.0, 0.0)

# 과수원 (docs/usage-definition.md 6절). 열 간은 사진 판독 (사용자 확인), 나머지는 가정
ROW_SPACING = 4000.0
CANOPY_HALF = 800.0
TREE_SPACING = 1500.0
TRUNK_R = 80.0


def _chains(n=(111, 121, 45)):
    j2, j3, j5 = (np.radians(np.linspace(*aw.LIMITS[k], m)) for k, m in zip(("J2", "J3", "J5"), n))
    q = np.array(np.meshgrid(j2, j3, j5, indexing="ij")).reshape(3, -1)
    a2 = q[0]
    a3 = a2 + q[1]
    a5 = a3 + q[2]
    p0 = np.tile([aw.J2_ORIGIN[0], aw.J2_ORIGIN[2]], (a2.size, 1))
    step = lambda p, length, a: p + np.stack([length * np.cos(a), length * np.sin(a)], 1)
    p3 = step(p0, aw.L_UPPER, a2)
    p5 = step(p3, aw.L_FORE, a3)
    pf = step(p5, aw.L_WRIST, a5)
    return p0, p3, p5, pf, a5, step


def reach(tool_len: float, az_step_deg: float = 2.0, n=(111, 121, 45)) -> np.ndarray:
    """(방위각 rad, 반경 최소 mm, 반경 최대 mm) 배열. 반경은 J1 축 기준 지면 거리."""
    p0, p3, p5, pf, a5, step = _chains(n)
    tip = step(pf, tool_len, a5)
    ok = ((tip[:, 1] >= TIP_Z[0]) & (tip[:, 1] <= TIP_Z[1])
          & (np.minimum.reduce([p3[:, 1], p5[:, 1], pf[:, 1]]) >= aw.GROUND_CLEAR)
          & (np.degrees(a5) <= TOOL_DOWN_DEG) & (tip[:, 0] > J1_XY[0]))
    chain = np.stack([p0[ok], p3[ok], p5[ok], pf[ok], tip[ok]], 1)
    t = np.linspace(0.0, 1.0, 14)
    dense = (chain[:, :-1, None, :] + (chain[:, 1:, None, :] - chain[:, :-1, None, :]) * t[None, None, :, None])
    dense = dense.reshape(len(chain), -1, 2)
    d = dense[:, :, 0] - J1_XY[0]
    z = dense[:, :, 1]
    r = tip[ok, 0] - J1_XY[0]
    x0, x1, y0, y1, ztop = BODY_BOX
    m = BODY_MARGIN
    out = []
    for a in np.radians(np.arange(-180.0, 180.0, az_step_deg)):
        x = J1_XY[0] + d * math.cos(a)
        y = d * math.sin(a)
        hit = ((x > x0 - m) & (x < x1 + m) & (y > y0 - m) & (y < y1 + m) & (z < ztop + m)).any(1)
        rs = r[~hit]
        if rs.size:
            out.append((a, rs.min(), rs.max()))
    return np.array(out)


def summary(tool_len: float, **kw) -> Dict[str, float]:
    """주행 중 깎는 폭, 앞쪽 도달, 나무 열을 보고 섰을 때 밑동까지 남는 거리 (음수면 닿음)."""
    g = reach(tool_len, **kw)
    r_fwd = g[np.argmin(np.abs(g[:, 0])), 2]
    swath = max(rr * math.sin(aa) for aa, _, rr in g)
    # 나무 열을 보고 차체 앞면을 수관 끝에 붙임: J1 은 수관 끝에서 (602 − 300) 안쪽
    j1_to_trunk = CANOPY_HALF + (BODY_BOX[1] - J1_XY[0])
    return {"az_min_deg": math.degrees(g[:, 0].min()), "az_max_deg": math.degrees(g[:, 0].max()),
            "r_fwd": r_fwd, "front_beyond_body": J1_XY[0] + r_fwd - BODY_BOX[1],
            "swath_half": swath, "uncut_to_canopy": ROW_SPACING / 2 - CANOPY_HALF - swath,
            "trunk_gap": j1_to_trunk - r_fwd}


# 툴 모멘트: 설계 기준 (가반 3 kg, CG 플랜지 +80, arm_check.SEGMENTS) 대비 비율
ARM_TO_FLANGE = {"J5": aw.L_WRIST, "J3": aw.L_FORE + aw.L_WRIST, "J2": aw.L_UPPER + aw.L_FORE + aw.L_WRIST}
BASIS_KG, BASIS_CG = 3.0, 80.0
QC_KG, QC_CG = 0.47, 40.0            # 퀵체인저 양쪽 + 브라켓 (tool_module 0.20+0.21+0.03+0.03, 어림)
SHAFT_KG_PER_M = 0.25                # Al 튜브 Ø20×1.5 + 케이블 (어림)


def tool_moment_ratio(tool_len: float, head_kg: float) -> Dict[str, float]:
    """관절별 툴 중력 모멘트 / 설계 기준 모멘트 (수평 전개). 1 이하면 기존 D8 판정이 그대로 성립."""
    parts = [(QC_KG, QC_CG), (SHAFT_KG_PER_M * tool_len / 1000.0, tool_len / 2.0), (head_kg, tool_len)]
    out = {"tool_kg": sum(m for m, _ in parts)}
    for j, arm in ARM_TO_FLANGE.items():
        out[j] = sum(m * (arm + d) for m, d in parts) / (BASIS_KG * (arm + BASIS_CG))
    return out


def max_head_kg(tool_len: float) -> float:
    """J5 비율 1 이 되는 헤드 질량 (가장 엄격한 관절)."""
    arm = ARM_TO_FLANGE["J5"]
    rest = QC_KG * (arm + QC_CG) + SHAFT_KG_PER_M * tool_len / 1000.0 * (arm + tool_len / 2.0)
    return (BASIS_KG * (arm + BASIS_CG) - rest) / (arm + tool_len)


def plot(out: Path, lengths: Tuple[float, ...] = (150, 300, 500, 700)) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle
    from matplotlib.transforms import Affine2D

    plt.rcParams["font.family"] = "Malgun Gothic"
    plt.rcParams["axes.unicode_minus"] = False
    cols = ["#d62728", "#ff7f0e", "#2ca02c", "#1f77b4", "#9467bd"]
    polys = {}
    for L in lengths:
        g = reach(L)
        o = [(J1_XY[0] + r * math.cos(a), r * math.sin(a)) for a, _, r in g]
        i = [(J1_XY[0] + r * math.cos(a), r * math.sin(a)) for a, r, _ in g[::-1]]
        polys[L] = np.array(o + i) / 1000.0
    row, can, ts = ROW_SPACING / 1000, CANOPY_HALF / 1000, TREE_SPACING / 1000
    x0, x1, y0, y1, _ = (v / 1000 for v in BODY_BOX)
    fig, axs = plt.subplots(1, 2, figsize=(16, 7.5), dpi=110)
    for k, ax in enumerate(axs):
        for yc in (-row / 2, row / 2):
            ax.add_patch(Rectangle((-3, yc - can), 9, 2 * can, color="#6abf69", alpha=0.3, lw=0))
            for x in np.arange(-3, 6, ts):
                ax.add_patch(Circle((x, yc), TRUNK_R / 1000, color="#8b5a2b"))
        cy = 0.0 if k == 0 else row / 2 - can - x1
        tf = Affine2D() if k == 0 else Affine2D().rotate_deg(90).translate(0, cy)
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, lw=1.6, color="k", transform=tf + ax.transData))
        for L, c in zip(lengths[::-1], cols[:len(lengths)][::-1]):
            ax.add_patch(Polygon(polys[L], closed=True, facecolor=c, alpha=0.45, edgecolor=c, lw=1.2,
                                 transform=tf + ax.transData, label=f"툴 {L:.0f} mm"))
        ax.plot(*tf.transform([(J1_XY[0] / 1000, 0)]).T, "k+", ms=10)
        ax.set_aspect("equal"); ax.grid(alpha=0.25); ax.set_xlim(-2.2, 4.2); ax.set_ylim(-2.6, 2.6); ax.set_xlabel("m")
    axs[0].set_title("A. 통로 주행 (위에서 본 지면 도달 영역)", fontsize=11)
    axs[1].set_title("B. 나무 열을 보고 수관 끝에 붙여 섬", fontsize=11)
    axs[0].legend(loc="lower right", fontsize=9)
    fig.suptitle("툴 길이별 지면 제초 도달 (툴 끝 50~150 mm, 툴 아래로 20° 이상, 차체 15 mm 간섭 제외)\n"
                 "열 간 4 m (사진 판독), 수관 폭 1.6 m·주 간 1.5 m 가정", fontsize=10)
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


if __name__ == "__main__":
    import sys

    for L in (150, 300, 400, 500, 600, 700):
        s = summary(L)
        print(f"툴 {L:4d} mm: 방위 ±{s['az_max_deg']:.0f}°, 앞 {s['r_fwd']:.0f} (차체 밖 {s['front_beyond_body']:.0f}), "
              f"깎는 폭 ±{s['swath_half']:.0f}, 수관까지 안 깎임 {max(0, s['uncut_to_canopy']):.0f}, 밑동까지 {s['trunk_gap']:.0f}")
    for L in (300, 500, 700):
        print(f"툴 {L} mm 헤드 한도 {max_head_kg(L):.2f} kg", {k: round(v, 2) for k, v in tool_moment_ratio(L, 0.5).items()})
    if len(sys.argv) > 1:
        plot(Path(sys.argv[1]))
