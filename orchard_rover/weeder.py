"""1차 밑동 제초 장치 (S22) 와 적재대 (S23) 설계 계산 — 2026-11-19 범위 변경 B 단계.

구성 (docs/weeder-design.md, 모두 `잠정`):
- 차체 옆 (기본 오른쪽, 앞쪽 절반) 에 붙인 가로 붐 + 좌우 슬라이드 1축 (벨트 구동, 브레이크 모터).
- 슬라이드 끝에 줄날 예초 헤드 (BLDC, 지름 350 mm, 헤드 0.79 kg 이하 — weeding-reach 와 같은 한도).
- 헤드 앞에 촉수 (feeler) 가 나무를 먼저 만나면 슬라이드가 헤드를 당겨 나무를 비켜 가고, 지나면 다시 민다 (능동).
- 슬라이드가 늦거나 멈춰도 헤드는 스프링 복귀 스윙 암에 달려 나무에 닿으면 뒤로 돈다 (수동 보호, 접촉력 한도).

이 모듈은 치수·속도·전력·전도·질량 어림과 판정만 한다. 값은 측정 전 제안값이다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Tuple

G = 9.81

# 과수원 (usage-definition 6절 항공사진 판독, weed_reach 와 같은 가정)
ROW_SPACING = 4000.0          # 열 간 mm
CANOPY_HALF = 800.0           # 수관 반폭 mm (가정)
TREE_SPACING = 1500.0         # 주 간 mm (가정)
TRUNK_R = 80.0                # 밑동 반경 mm (가정)
AREA_M2 = 26_400.0            # 8천 평 (사용자 답)

# 차체 (weed_reach.BODY_BOX, rocker_bogie_params 휠 중심 Y 529)
BODY_HALF_W = 591.0
WHEEL_Y = 529.0


@dataclass(frozen=True)
class Part:
    name: str
    kg: float
    y: float          # 차체 중심에서 옆으로 mm (장착 쪽 +)
    z: float          # 지면 위 mm
    status: str       # listing / estimate
    note: str = ""


@dataclass(frozen=True)
class WeederParams:
    # 주행 위치: 차체 옆면이 나무 열 선에서 이만큼 떨어져 달린다 (수관 끝 + 여유, 차체가 수관 밑에 들어가지 않음)
    canopy_clear: float = 100.0
    # 헤드
    head_d: float = 350.0             # 줄날 절단 지름 (어림, 시판 36 V 예초기 300~400)
    head_kg: float = 0.79             # weeding-reach 한도와 같음
    head_avg_w: float = 350.0         # 제초 중 평균 (어림, 시판 36 V 예초기 300~500 W)
    head_peak_w: float = 500.0
    cut_z: float = 60.0               # 절단 높이 (S22 30~100)
    # 슬라이드 (헤드 중심 위치를 차체 옆면에서 잰 거리)
    slide_min: float = 450.0
    slide_max: float = 950.0
    slide_speed: float = 0.8          # m/s (벨트 구동 어림)
    slide_accel: float = 3.0          # m/s²
    slide_avg_w: float = 30.0
    # 촉수
    feeler_lead: float = 550.0        # 헤드 중심보다 진행 방향 앞 mm (450 이면 비킴 비 0.82 미달, 2026-11-19)
    trunk_margin: float = 50.0        # 헤드 끝과 밑동 사이 여유 mm
    # 수동 스윙 암
    swing_arm: float = 300.0          # 축 → 헤드 중심 mm
    contact_force_max: float = 30.0   # 나무 껍질 보호 한도 N (잠정, 측정 필요)
    # 주행
    weed_speed: float = 0.25          # m/s
    grade_deg: float = 3.0            # 평균 경사 (power_budget 전정 작업과 같음)
    mount_x: float = 350.0            # 붐 장착 X (차체 앞쪽 절반)


P = WeederParams()


# ---------------------------------------------------------------------------
# 기하
# ---------------------------------------------------------------------------
def edge_to_trunk_line(p: WeederParams = P) -> float:
    """주행 중 차체 옆면 → 나무 열 선 거리 mm."""
    return CANOPY_HALF + p.canopy_clear


def head_r(p: WeederParams = P) -> float:
    return p.head_d / 2.0


def retract_clear(p: WeederParams = P) -> float:
    """밑동을 비켜 갈 때 헤드 중심이 열 선에서 떨어져야 하는 거리 mm."""
    return TRUNK_R + head_r(p) + p.trunk_margin


def geometry(p: WeederParams = P) -> Dict[str, float]:
    e = edge_to_trunk_line(p)
    need_out = e                          # 헤드 중심을 열 선 위에
    need_in = e - retract_clear(p)        # 밑동 비킴
    band_b = e - (head_r(p) + head_r(p))  # 두 번째 통과: 열 선에서 헤드 지름만큼 바깥 띠
    return {"edge_to_line": e, "need_out": need_out, "need_in": need_in, "band_b_center": band_b,
            "stroke": p.slide_max - p.slide_min, "ok_out": p.slide_max >= need_out,
            "ok_in": p.slide_min <= need_in, "ok_band_b": p.slide_min <= band_b <= p.slide_max,
            "head_center_from_body_c": BODY_HALF_W + p.slide_max}


def coverage(p: WeederParams = P) -> Dict[str, float]:
    """한 열을 한쪽 통로에서 지날 때 깎이는 띠 (열 선 기준 mm). A = 열 선 통과, B = 바깥 띠."""
    r = head_r(p)
    g = geometry(p)
    a = (-r, r)
    b_c = g["edge_to_line"] - g["band_b_center"]
    b = (b_c - r, b_c + r)
    return {"pass_a_from": a[0], "pass_a_to": a[1], "pass_b_from": b[0], "pass_b_to": b[1],
            "under_canopy_covered_to": b[1], "canopy_half": CANOPY_HALF,
            "gap_to_canopy_edge": max(0.0, CANOPY_HALF - b[1])}


def trunk_shadow_mm(p: WeederParams = P) -> float:
    """밑동 둘레에서 헤드가 못 들어가는 반경 (어림) = 밑동 반경 + 여유. 줄날이 헤드 밖 몇 cm 를 더 치지만 넣지 않았다."""
    return TRUNK_R + p.trunk_margin


# ---------------------------------------------------------------------------
# 촉수 → 슬라이드 비킴 시간
# ---------------------------------------------------------------------------
def _move_time(dist_m: float, v: float, a: float) -> float:
    """사다리꼴 속도 이동 시간 (s)."""
    d_acc = v * v / a
    if dist_m <= d_acc:
        return 2.0 * math.sqrt(dist_m / a)
    return dist_m / v + v / a


def dodge_check(p: WeederParams = P, detect_s: float = 0.05) -> Dict[str, float]:
    """촉수가 밑동에 닿은 뒤 헤드가 밑동 앞에 이르기 전에 비킴을 끝내는가.

    여유 시간 = (촉수 앞섬 − 밑동 반경 − 헤드 반경 − 여유) / 주행 속도 − 감지 지연.
    """
    avail = (p.feeler_lead - TRUNK_R - head_r(p) - p.trunk_margin) / 1000.0 / p.weed_speed - detect_s
    need = _move_time(retract_clear(p) / 1000.0, p.slide_speed, p.slide_accel)
    return {"available_s": avail, "needed_s": need, "margin": avail / need if need else math.inf,
            "max_speed_mps": (p.feeler_lead - TRUNK_R - head_r(p) - p.trunk_margin) / 1000.0 / (need + detect_s)}


def swing_spring(p: WeederParams = P, drag_n: float = 5.0) -> Dict[str, float]:
    """수동 스윙 암 스프링 예압: 절단 끌림 (drag) 에는 버티고, 나무 접촉력은 한도 아래.

    헤드가 열 선에서 밑동을 정면으로 만나면 접촉점이 헤드 둘레라 레버는 스윙 암 + 헤드 반경 근처다.
    """
    lever = (p.swing_arm + head_r(p)) / 1000.0
    hold = drag_n * p.swing_arm / 1000.0 * 2.0          # 끌림 × 2 배
    trip = p.contact_force_max * lever
    return {"preload_min_nm": hold, "preload_max_nm": trip, "preload_nm": 0.5 * (hold + trip),
            "ok": hold < trip}


# ---------------------------------------------------------------------------
# 질량과 전도
# ---------------------------------------------------------------------------
def parts(p: WeederParams = P) -> List[Part]:
    e = BODY_HALF_W
    yh = e + p.slide_max
    return [
        Part("예초 헤드 (BLDC + 줄날 + 헤드 덮개)", p.head_kg, yh, 150.0, "estimate", "weeding-reach 한도"),
        Part("헤드 드라이버", 0.30, e + 100.0, 400.0, "estimate"),
        Part("슬라이드 (레일 800 + 캐리지 + 벨트 + 브레이크 모터)", 3.50, e + 0.5 * (p.slide_min + p.slide_max), 350.0,
             "estimate"),
        Part("붐·장착 브라켓", 1.50, e + 250.0, 350.0, "estimate"),
        Part("스윙 암·스프링·각도 센서", 0.60, yh - 150.0, 200.0, "estimate"),
        Part("비산 덮개", 0.60, yh, 180.0, "estimate"),
        Part("촉수·근접 센서", 0.30, yh, 150.0, "estimate"),
        Part("케이블", 0.30, e + 300.0, 350.0, "estimate"),
    ]


DECK_PARTS = [
    Part("적재대 판 Al 600×500×3", 0.6 * 0.5 * 0.003 * 2700.0, 0.0, 820.0, "estimate", "체적 × 밀도"),
    Part("적재대 테·고정 고리", 0.6, 0.0, 840.0, "estimate"),
]


def weeder_kg(p: WeederParams = P) -> float:
    return sum(x.kg for x in parts(p))


def deck_kg() -> float:
    return sum(x.kg for x in DECK_PARTS)


# 빈 차 (gates.toml phase1-weed-carry 와 같은 어림): 구동체 99.05 − 팔 DC-DC 1.15 − 홀드업 1.10
CHASSIS_KG = 99.05 - 1.15 - 1.10
CHASSIS_CG_Z = 450.0          # rocker_bogie_params.body_cg_z (보수)
PAYLOAD_KG = 30.0             # S23
PAYLOAD_CG_Z = 1000.0         # 적재대 위 상자 중심 (어림)
MASS_LIMIT = 140.0            # S11


def mass_summary(p: WeederParams = P) -> Dict[str, float]:
    empty = CHASSIS_KG + weeder_kg(p) + deck_kg()
    return {"chassis": CHASSIS_KG, "weeder": weeder_kg(p), "deck": deck_kg(), "empty": empty,
            "loaded": empty + PAYLOAD_KG, "limit": MASS_LIMIT, "margin": MASS_LIMIT - empty - PAYLOAD_KG}


def side_tilt(p: WeederParams = P, slope_deg: float = 15.0, loaded: bool = True) -> Dict[str, float]:
    """횡경사에서 예초 장치 쪽이 내리막일 때 아래쪽 휠 선 (Y 529) 둘레 모멘트 비 (S8 1.5 이상).

    안정 = 차체 (+ 적재) 의 복원 모멘트, 전도 = 예초 장치 질량 (휠 선 밖) 의 모멘트.
    """
    th = math.radians(slope_deg)
    a = WHEEL_Y / 1000.0
    m_body = CHASSIS_KG + deck_kg() + (PAYLOAD_KG if loaded else 0.0)
    z_body = (CHASSIS_KG * CHASSIS_CG_Z + deck_kg() * 820.0
              + (PAYLOAD_KG * PAYLOAD_CG_Z if loaded else 0.0)) / m_body / 1000.0
    stab = m_body * G * (a * math.cos(th) - z_body * math.sin(th))
    over = sum(x.kg * G * ((x.y / 1000.0 - a) * math.cos(th) + x.z / 1000.0 * math.sin(th)) for x in parts(p))
    return {"stabilizing_nm": stab, "overturning_nm": over, "ratio": stab / over if over > 0 else math.inf,
            "body_cg_z_m": z_body}


# ---------------------------------------------------------------------------
# 전력·작업 시간·작업량 (S14, S22)
# ---------------------------------------------------------------------------
def power(p: WeederParams = P) -> Dict[str, float]:
    from orchard_rover import power_budget as pb

    m = mass_summary(p)["loaded"]
    drive = pb.drive_power_w(m, p.weed_speed, p.grade_deg, pb.CRR_SOFT, wheels=6)
    aux = (pb.SBC_W + pb.MCU_W + pb.SENSOR_W + pb.COIL_W) / pb.DCDC_EFF + pb.wheel_brake_w() / pb.DCDC_EFF
    weed = drive + aux + p.head_avg_w + p.slide_avg_w
    patrol = pb.drive_power_w(m, pb.SPEED_WORK, p.grade_deg, pb.CRR_SOFT, wheels=6) + aux
    e = pb.BATTERIES[pb.SELECTED_BATTERY].energy_wh
    return {"drive_w": drive, "aux_w": aux, "weeding_w": weed, "patrol_w": patrol, "battery_wh": e,
            "weeding_h": e / weed, "weeding_h_80": 0.8 * e / weed, "patrol_h": e / patrol,
            "patrol_h_80": 0.8 * e / patrol}


def workload(p: WeederParams = P) -> Dict[str, float]:
    """한 번 전체를 도는 시간. 나무 열 길이 합 = 면적 / 열 간. 열마다 A (열 선, 한쪽에서 1 번) + B (바깥 띠, 양쪽) = 3 통과."""
    row_len_m = AREA_M2 / (ROW_SPACING / 1000.0)
    dist = row_len_m * 3
    hours = dist / p.weed_speed / 3600.0
    pw = power(p)
    return {"tree_row_length_m": row_len_m, "distance_m": dist, "hours": hours,
            "packs": hours / pw["weeding_h_80"]}


# ---------------------------------------------------------------------------
# CAD (단순 외형, 위치 확인용)
# ---------------------------------------------------------------------------
def build_cad(p: WeederParams = P):
    import cadquery as cq

    e, z = BODY_HALF_W, 350.0
    y0, y1 = e, e + p.slide_max + head_r(p)
    rail = cq.Workplane("XY").box(60.0, y1 - y0 - 100.0, 40.0).translate((p.mount_x, 0.5 * (y0 + y1 - 100.0), z))
    bracket = cq.Workplane("XY").box(120.0, 20.0, 200.0).translate((p.mount_x, e + 10.0, z - 60.0))
    yh = e + p.slide_max
    swing = cq.Workplane("XY").box(30.0, p.swing_arm, 20.0).translate((p.mount_x, yh - 0.5 * p.swing_arm, 200.0))
    post = cq.Workplane("XY").circle(15.0).extrude(z - 150.0).translate((p.mount_x, yh - p.swing_arm, 150.0))
    head = cq.Workplane("XY").circle(60.0).extrude(90.0).translate((p.mount_x, yh, p.cut_z + 20.0))
    line = cq.Workplane("XY").circle(head_r(p)).extrude(2.0).translate((p.mount_x, yh, p.cut_z))
    guard = (cq.Workplane("XY").circle(head_r(p) + 20.0).circle(head_r(p) + 18.0).extrude(60.0)
             .translate((p.mount_x, yh, p.cut_z)))
    feeler = cq.Workplane("XY").box(p.feeler_lead, 10.0, 10.0).translate(
        (p.mount_x + 0.5 * p.feeler_lead, yh, 150.0))
    deck = cq.Workplane("XY").box(600.0, 500.0, 3.0).translate((0.0, 0.0, 818.0))
    return {"weeder_rail": rail, "weeder_bracket": bracket, "weeder_swing_arm": swing, "weeder_post": post,
            "weeder_head": head, "weeder_line": line, "weeder_guard": guard, "weeder_feeler": feeler,
            "deck_plate": deck}


def export(out: Path) -> Path:
    import cadquery as cq

    out.mkdir(parents=True, exist_ok=True)
    asm = cq.Assembly(name="weeder_deck")
    for name, wp in build_cad().items():
        asm.add(wp, name=name)
    path = out / "weeder_deck.step"
    asm.save(str(path))
    (out / "weeder_report.txt").write_text(report() + "\n", encoding="utf-8")
    return path


def report(p: WeederParams = P) -> str:
    g, c, d, s = geometry(p), coverage(p), dodge_check(p), swing_spring(p)
    m, t, pw, w = mass_summary(p), side_tilt(p), power(p), workload(p)
    t_empty = side_tilt(p, loaded=False)
    L = ["밑동 제초 장치·적재대 (S22, S23) 설계 계산 — 2026-11-19, 모두 잠정", "",
         f"주행: 차체 옆면 → 열 선 {g['edge_to_line']:.0f} mm (수관 반폭 {CANOPY_HALF:.0f} + 여유 {p.canopy_clear:.0f})",
         f"슬라이드 (헤드 중심, 차체 옆면에서): {p.slide_min:.0f}~{p.slide_max:.0f} mm, 행정 {g['stroke']:.0f}. "
         f"필요 바깥 {g['need_out']:.0f} ({'통과' if g['ok_out'] else '미달'}), 비킴 {g['need_in']:.0f} "
         f"({'통과' if g['ok_in'] else '미달'}), 바깥 띠 {g['band_b_center']:.0f} ({'통과' if g['ok_band_b'] else '미달'})",
         f"덮는 띠 (열 선 기준): A {c['pass_a_from']:.0f}~{c['pass_a_to']:.0f}, B {c['pass_b_from']:.0f}~{c['pass_b_to']:.0f} mm, "
         f"수관 끝까지 남는 띠 {c['gap_to_canopy_edge']:.0f} mm (통로 예초기 몫), 밑동 그늘 반경 {trunk_shadow_mm(p):.0f} mm",
         f"촉수 비킴: 여유 {d['available_s']:.2f} s / 필요 {d['needed_s']:.2f} s → 비 {d['margin']:.2f} "
         f"(주행 상한 {d['max_speed_mps']:.2f} m/s, 지금 {p.weed_speed:.2f})",
         f"스윙 스프링 예압: {s['preload_min_nm']:.2f}~{s['preload_max_nm']:.2f} N·m, 설정 {s['preload_nm']:.2f} "
         f"(접촉력 한도 {p.contact_force_max:.0f} N)",
         "",
         f"질량: 빈 차 {m['empty']:.1f} kg (차체 {m['chassis']:.2f} + 예초 {m['weeder']:.2f} + 적재대 {m['deck']:.2f}), "
         f"적재 {PAYLOAD_KG:.0f} 포함 {m['loaded']:.1f} kg / 한도 {m['limit']:.0f} (여유 {m['margin']:.1f})",
         f"15° 횡경사 (예초 쪽 내리막): 적재 {t['ratio']:.1f}, 빈 차 {t_empty['ratio']:.1f} (S8 기준 1.5)",
         "",
         f"전력: 제초 {pw['weeding_w']:.0f} W (주행 {pw['drive_w']:.0f} + 보조 {pw['aux_w']:.0f} + 헤드 {p.head_avg_w:.0f} "
         f"+ 슬라이드 {p.slide_avg_w:.0f}), 순찰 0.5 m/s {pw['patrol_w']:.0f} W",
         f"작업 시간 ({pw['battery_wh']:.0f} Wh): 제초 {pw['weeding_h']:.2f} h (80 % {pw['weeding_h_80']:.2f}), "
         f"순찰 {pw['patrol_h']:.2f} h (80 % {pw['patrol_h_80']:.2f})",
         f"작업량: 나무 열 길이 합 {w['tree_row_length_m']:.0f} m, A 1 + B 2 통과 {w['distance_m'] / 1000:.1f} km, "
         f"{w['hours']:.1f} h, 팩 {w['packs']:.1f} 개 분"]
    return "\n".join(L)


if __name__ == "__main__":
    print(export(Path(__file__).resolve().parents[1] / "output" / "weeder"))
    print(report())
