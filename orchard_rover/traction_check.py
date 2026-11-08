"""주행 성능 판정 (WBS C2, C9 계산) — 등판, 턱 넘기, 제자리 선회, 정지 거리, 주차 유지.

쿨롱 마찰과 강체 모델의 손계산이다. 타이어 변형, 지면 침하, 동적 효과는 넣지 않았다.
측정 전 추정값이며 J5 시험과 C8 시뮬레이션으로 확인한다.

휠 조합: n_driven 2 = 전방 2WD, 4 = 전·후 4WD, 6 = 6WD. 생략하면 gate_n_driven(p)로 정한다.
일반 제동력은 구동 휠에서만 낸다고 본다 (design-targets-qa.md 1절).
단위: 입력 mm·kg·m/s·deg, 출력은 함수 이름에 표시.
"""

from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

from orchard_rover.rocker_bogie_params import SuspensionParams

G = 9.81

# ---- 판정 기준 (docs/design-targets-qa.md 1절, 테스트로 문서와 대조) ----
S6_CLIMB_DEG = 15.0        # 확정, μ 0.6
S7_STEP_MM = 100.0         # 확정, μ 0.6
S9_TURN_MARGIN = 1.5       # 잠정
S12_SPEED_M_S = 1.0        # 확정
S12_STOP_FLAT_M = 0.5      # 확정, μ 0.4
S12_STOP_SLOPE_M = 1.0     # 확정, μ 0.4
S12_SLOPE_DEG = 15.0       # 확정
S13_SLOPE_DEG = 15.0       # 잠정
S13_MARGIN = 1.0           # 잠정, gates.toml S13-parking

# ---- 가정값 ----
MU_CLIMB = 0.6             # S6, S7 조건 (확정). 과수원 실측은 A4
MU_BRAKE = 0.4             # S12 조건 (확정). S13에는 μ 명시가 없어 같은 값을 씀 (잠정)
ROLLING_RESISTANCE = {0.6: 0.08, 0.4: 0.10}   # 잠정, design-targets-qa.md 5절. 측정 없음
CG_Z_MM = 600.0            # 운반 자세 무게중심 높이. 잠정, 손계산 가정. F11·J4에서 교체
REACTION_S = 0.2           # 정지 지령 → 제동력 발생. 잠정, 손계산 가정. QA 문서에 없고 측정 없음
# 잠정: 구동부 뺀 구동체 52 + 구동 유닛 6 × 4.92 kg (브레이크 포함) + 보강·주행부 (SuspensionParams.for_drive, 2026-11-06)
SIX_WD_ROBOT_MASS_KG = SuspensionParams.for_drive("6WD").robot_mass_kg
# 휠당 주차 브레이크 정적 토크 (N·m), 휠 환산 하한. C9 결정 6A + 2026-11-06 구동 유닛 결정:
# 모터축 스프링 체결 브레이크 최소 0.56 N·m × 감속비 32 × 효율 1 = 17.9 N·m (구매 사양 0.56~0.62, 2026-11-08 R7·R14.
# 이전 0.60 ±10 % × 30 = 16.2. 잠정: 품번 미선정).
# 정지·주차 판정 (S12 브레이크만, S13) 은 이 하한을 쓴다. 구조 하중은 상한 SuspensionParams.brake_torque_max_nm (23.3)
PARKING_BRAKE_TORQUE_NM = SuspensionParams.brake_torque_nm

DRIVEN_WHEELS: Dict[int, Tuple[str, ...]] = {
    2: ("front",),
    4: ("front", "rear"),
    6: ("front", "mid", "rear"),
}


def gate_n_driven(p: SuspensionParams) -> int:
    """구동 휠 수. p.drive_config(2WD, 4WD, 6WD)의 구동 차축 수 × 2."""
    return 2 * len(p.driven_wheels)


# ---------------------------------------------------------------------------
# 공통
# ---------------------------------------------------------------------------
def _setup(p: Optional[SuspensionParams], n_driven: Optional[int],
           mass_kg: Optional[float], cg_x: Optional[float]) -> Tuple[SuspensionParams, int, float, float]:
    """기본값 채우기: 질량은 완성 질량, 무게중심 X는 운반 자세 (팔·툴이 J1 축 위)."""
    p = p if p is not None else SuspensionParams()
    n = gate_n_driven(p) if n_driven is None else n_driven
    if n not in DRIVEN_WHEELS:
        raise ValueError(f"구동 휠 수는 2, 4, 6 중 하나: {n}")
    payload = p.arm_mass_kg + p.tool_mass_kg
    mass = p.robot_mass_kg + payload if mass_kg is None else mass_kg
    if mass <= 0:
        raise ValueError(f"질량은 양수: {mass}")
    x = p.arm_mount_x * payload / mass if cg_x is None else cg_x
    return p, n, mass, x


def _rolling(mu: float, crr: Optional[float]) -> float:
    if crr is not None:
        return crr
    if mu not in ROLLING_RESISTANCE:
        raise ValueError(f"μ {mu}의 구름 저항 가정이 없음. crr을 직접 지정할 것")
    return ROLLING_RESISTANCE[mu]


def wheel_shares(p: SuspensionParams, cg_x: float, nose_up_deg: float = 0.0,
                 cg_z: float = CG_Z_MM) -> Dict[str, float]:
    """축별 수직 하중 비율 (좌우 합, 세 값의 합 1).

    경사는 무게중심을 z·tanθ만큼 옮긴 것으로 본다 (p.wheel_loads의 분배 그대로).
    구동력이 피벗에 만드는 모멘트는 넣지 않았다. 앞바퀴가 뜨는 구간은 0으로 두고 나머지가 전부 받는다.
    """
    x_eff = cg_x - cg_z * math.tan(math.radians(nose_up_deg))
    raw = p.wheel_loads(2.0 / G, x_eff, 0.0)["left"]     # 한쪽 하중 합이 1이 되는 질량
    k = (p.x_bogie_pivot - p.x_rear) / (p.x_mid - p.x_bogie_pivot)
    front = min(1.0, max(0.0, raw["front"]))
    rear = (1.0 - front) / (1.0 + k)
    return {"front": front, "mid": k * rear, "rear": rear}


def _share(shares: Dict[str, float], n: int) -> float:
    return sum(shares[w] for w in DRIVEN_WHEELS[n])


def _check_mu(mu: float) -> None:
    if mu < 0:
        raise ValueError(f"μ는 음수가 될 수 없음: {mu}")


# ---------------------------------------------------------------------------
# S6 등판
# ---------------------------------------------------------------------------
def climb_angle_deg(p: Optional[SuspensionParams] = None, *, n_driven: Optional[int] = None,
                    mass_kg: Optional[float] = None, mu: float = MU_CLIMB, crr: Optional[float] = None,
                    cg_x: Optional[float] = None, cg_z: float = CG_Z_MM) -> float:
    """최대 등판각 (deg): μ·f(θ)·cosθ = sinθ + c·cosθ. 평지에서도 못 움직이면 0.

    f(θ)는 구동 휠 하중 비율로, 오르막에서 앞바퀴 하중이 줄어든다. 6WD는 f = 1이라 atan(μ − c).
    """
    _check_mu(mu)
    p, n, _, x = _setup(p, n_driven, mass_kg, cg_x)
    c = _rolling(mu, crr)

    def surplus(deg: float) -> float:
        th = math.radians(deg)
        f = _share(wheel_shares(p, x, deg, cg_z), n)
        return mu * f * math.cos(th) - math.sin(th) - c * math.cos(th)

    if surplus(0.0) < 0:
        return 0.0
    lo, step = 0.0, 0.25
    while lo + step < 89.0 and surplus(lo + step) >= 0:
        lo += step
    hi = lo + step
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if surplus(mid) >= 0:
            lo = mid
        else:
            hi = mid
    return lo


# ---------------------------------------------------------------------------
# S7 턱 넘기
# ---------------------------------------------------------------------------
def step_climb_detail(p: Optional[SuspensionParams] = None, *, n_driven: Optional[int] = None,
                      mass_kg: Optional[float] = None, mu: float = MU_CLIMB, cg_x: Optional[float] = None,
                      both_front: bool = False) -> Dict[str, float]:
    """앞바퀴 첫 진입 조건: tan(φ − atan μ) ≤ 미는 힘 / 앞바퀴 하중, 높이 = r(1 − cos φ).

    φ는 수직선과 휠 중심-턱 모서리 선의 각도. φ가 90°에 닿으면 높이는 휠 반경으로 잘린다 (capped).
    이때 값은 상한일 뿐이므로 100 mm 달성 여부에만 쓴다 (QA 5절).

    both_front=False (기본, 손계산과 같음): 앞바퀴 하나만 턱에 닿고, 양쪽의 다른 구동 휠이 모두 그
    휠을 민다. 반대쪽 앞바퀴 구동력은 넣지 않는다.
    both_front=True: 턱이 차폭 전체에 걸려 앞바퀴 둘이 동시에 닿고, 미는 힘을 반씩 나눈다.
    구름 저항, 구동력에 의한 앞바퀴 하중 감소, 중간·뒷바퀴 진입, 차체 간섭은 넣지 않았다 (C8).
    """
    _check_mu(mu)
    p, n, mass, x = _setup(p, n_driven, mass_kg, cg_x)
    shares = wheel_shares(p, x)
    wheel_n = {k: v * mass * G / 2.0 for k, v in shares.items()}   # 휠 하나의 하중
    pushers = [w for w in DRIVEN_WHEELS[n] if w != "front"]
    per_axle = sum(wheel_n[w] for w in pushers)
    push = mu * per_axle * (1.0 if both_front else 2.0)
    phi = math.atan2(push, wheel_n["front"]) + math.atan(mu)
    capped = phi >= math.pi / 2
    phi = min(phi, math.pi / 2)
    r = p.derived["wheel_r"]
    return {
        "height_mm": r * (1.0 - math.cos(phi)),
        "capped": float(capped),
        "push_n": push,
        "front_n": wheel_n["front"],
        "phi_deg": math.degrees(phi),
    }


def step_climb_mm(p: Optional[SuspensionParams] = None, **kwargs) -> float:
    """오를 수 있는 턱 높이 (mm). 인자는 step_climb_detail과 같다."""
    return step_climb_detail(p, **kwargs)["height_mm"]


# ---------------------------------------------------------------------------
# S9 제자리 선회
# ---------------------------------------------------------------------------
def turn_margin(p: Optional[SuspensionParams] = None, *, n_driven: Optional[int] = None,
                mass_kg: Optional[float] = None, cg_x: Optional[float] = None,
                count_driven_scrub: bool = True) -> float:
    """중간 축 기준 스키드 선회 여유비 = 구동 휠 종방향 모멘트 / 축 밖 휠 횡방향 끌림 모멘트.

    종방향·횡방향 μ를 같다고 보면 μ는 약분된다.
    count_driven_scrub=True (기본): 축 밖 휠을 구동 여부와 상관없이 전부 끌림에 넣는다. 한 휠이 종방향과
    횡방향 마찰을 동시에 다 쓴다고 보므로 보수적이다. 2WD, 4WD, 6WD에 같은 식을 쓸 수 있다.
    count_driven_scrub=False: 구동 휠은 헛돌아 횡력이 없다고 보고 끌림에서 뺀다. QA 문서의 2WD 1.82가
    이 방식이다. 축 밖 휠이 모두 구동이면 끌림이 0이 되어 무한대가 나오므로 4WD, 6WD 판정에는 못 쓴다.
    """
    p, n, _, x = _setup(p, n_driven, mass_kg, cg_x)
    shares = wheel_shares(p, x)
    y = p.derived["y_wheel_c"]
    arms = {"front": abs(p.x_front - p.x_mid), "mid": 0.0, "rear": abs(p.x_rear - p.x_mid)}
    avail = sum(shares[w] * y for w in DRIVEN_WHEELS[n])
    need = sum(shares[w] * arms[w] for w in arms
               if count_driven_scrub or w not in DRIVEN_WHEELS[n])
    return avail / need if need > 0 else math.inf


# ---------------------------------------------------------------------------
# S12 정지 거리
# ---------------------------------------------------------------------------
def stopping_distance_m(p: Optional[SuspensionParams] = None, *, n_driven: Optional[int] = None,
                        mass_kg: Optional[float] = None, mu: float = MU_BRAKE,
                        downhill_deg: float = 0.0, speed_m_s: float = S12_SPEED_M_S,
                        reaction_s: float = REACTION_S, crr: float = 0.0,
                        load_share: Optional[float] = None, load_transfer: bool = False,
                        brake_torque_nm: Optional[float] = None, cg_x: Optional[float] = None,
                        cg_z: float = CG_Z_MM) -> float:
    """정지 거리 (m) = v·t + v²/(2a), a = g((μf + c)cosθ − sinθ). 감속이 안 되면 inf.

    일반 제동은 구동 휠에서만 낸다. 기본은 마찰 한계의 값이고 제동 장치 성능은 보지 않는다.
    brake_torque_nm(휠당)을 주면 휠마다 min(T/r, μN)으로 제한한다. 스프링 브레이크처럼 토크가 고정인 경우에 쓴다.
    crr 기본 0: QA 표의 0.60 m, 2.83 m는 구름 저항 없이 나온 값이다 (보수적).
    load_transfer 기본 False: 경사와 감속에 의한 앞쪽 하중 이동을 넣지 않는다. 앞바퀴를 포함하는
    2WD, 4WD에는 보수적이고 6WD에는 영향이 없다. True면 경사에 의한 이동만 넣는다.
    load_share: 구동 휠 하중 비율을 직접 지정 (손계산 재현용).
    """
    _check_mu(mu)
    if speed_m_s < 0 or reaction_s < 0:
        raise ValueError("속도와 반응 시간은 음수가 될 수 없음")
    p, n, mass, x = _setup(p, n_driven, mass_kg, cg_x)
    th = math.radians(downhill_deg)
    weight = mass * G
    limit = math.inf if brake_torque_nm is None else brake_torque_nm / (p.derived["wheel_r"] / 1000.0)
    if load_share is None:
        shares = wheel_shares(p, x, -downhill_deg if load_transfer else 0.0, cg_z)
        friction = sum(2.0 * min(limit, mu * shares[w] * weight * math.cos(th) / 2.0) for w in DRIVEN_WHEELS[n])
    else:
        friction = min(mu * load_share * weight * math.cos(th), 2.0 * len(DRIVEN_WHEELS[n]) * limit)
    decel = (friction + crr * weight * math.cos(th) - weight * math.sin(th)) / mass
    if speed_m_s == 0:
        return 0.0
    if decel <= 0:
        return math.inf
    return speed_m_s * reaction_s + speed_m_s ** 2 / (2.0 * decel)


def max_reaction_s(limit_m: float, p: Optional[SuspensionParams] = None, **kwargs) -> float:
    """정지 거리 limit_m을 지키는 최대 반응 시간 (s). 음수면 반응 0이어도 불가, 정지 불가면 −inf."""
    speed = kwargs.get("speed_m_s", S12_SPEED_M_S)
    kwargs["reaction_s"] = 0.0
    braking = stopping_distance_m(p, **kwargs)
    return -math.inf if math.isinf(braking) else (limit_m - braking) / speed


def service_brake_torque_nm(p: Optional[SuspensionParams] = None, *, n_braked: Optional[int] = None,
                            mass_kg: Optional[float] = None, limit_m: float = S12_STOP_FLAT_M,
                            downhill_deg: float = 0.0, speed_m_s: float = S12_SPEED_M_S,
                            reaction_s: float = REACTION_S) -> float:
    """정지 거리 limit_m에 필요한 휠당 평균 제동 토크 (N·m). 구름 저항 없음."""
    p, n, mass, _ = _setup(p, n_braked, mass_kg, None)
    distance = limit_m - speed_m_s * reaction_s
    if distance <= 0:
        raise ValueError(f"반응 시간만으로 {limit_m} m를 넘음")
    decel = speed_m_s ** 2 / (2.0 * distance)
    force = mass * (decel + G * math.sin(math.radians(downhill_deg)))
    return force * (p.derived["wheel_r"] / 1000.0) / (len(DRIVEN_WHEELS[n]) * 2)


def grip_limit_torque_nm(p: Optional[SuspensionParams] = None, *, mass_kg: Optional[float] = None,
                         mu: float = MU_BRAKE, downhill_deg: float = 0.0, cg_x: Optional[float] = None,
                         cg_z: float = CG_Z_MM) -> float:
    """가장 많이 눌리는 휠이 미끄러지기 시작하는 토크 (N·m). 경사에 의한 하중 이동 포함, 감속 이동 제외."""
    _check_mu(mu)
    p, _, mass, x = _setup(p, 2, mass_kg, cg_x)
    th = math.radians(downhill_deg)
    shares = wheel_shares(p, x, -downhill_deg, cg_z)
    return mu * max(shares.values()) * mass * G * math.cos(th) / 2.0 * (p.derived["wheel_r"] / 1000.0)


# ---------------------------------------------------------------------------
# S13 주차 유지
# ---------------------------------------------------------------------------
def holding_torque_nm(p: Optional[SuspensionParams] = None, *, n_braked: Optional[int] = None,
                      mass_kg: Optional[float] = None, slope_deg: float = S13_SLOPE_DEG) -> float:
    """경사에서 정지 유지에 필요한 휠당 토크 (N·m). 브레이크 휠이 고르게 나눠 받는다고 본다. 구름 저항 없음."""
    p, n, mass, _ = _setup(p, n_braked, mass_kg, None)
    force = mass * G * math.sin(math.radians(slope_deg))
    return force * (p.derived["wheel_r"] / 1000.0) / (len(DRIVEN_WHEELS[n]) * 2)


def parking_grip_margin(p: Optional[SuspensionParams] = None, *, n_braked: Optional[int] = None,
                        mass_kg: Optional[float] = None, mu: float = MU_BRAKE,
                        slope_deg: float = S13_SLOPE_DEG, nose: Optional[str] = None,
                        cg_x: Optional[float] = None, cg_z: float = CG_Z_MM) -> float:
    """미끄러지지 않는 여유비 = 브레이크 휠의 μ·N 합 / 경사 분력. 평지 하중 분배가 기본.

    nose: "up"(앞이 오르막 쪽) 또는 "down"이면 경사에 의한 하중 이동을 넣는다.
    """
    _check_mu(mu)
    p, n, _, x = _setup(p, n_braked, mass_kg, cg_x)
    if nose not in (None, "up", "down"):
        raise ValueError(f"nose는 None, 'up', 'down' 중 하나: {nose}")
    pitch = {None: 0.0, "up": slope_deg, "down": -slope_deg}[nose]
    th = math.radians(slope_deg)
    if slope_deg <= 0:
        return math.inf
    return mu * _share(wheel_shares(p, x, pitch, cg_z), n) * math.cos(th) / math.sin(th)


def parking_margin(p: Optional[SuspensionParams] = None, *, n_braked: Optional[int] = None,
                   brake_torque_nm: Optional[float] = None, mass_kg: Optional[float] = None,
                   mu: float = MU_BRAKE, slope_deg: float = S13_SLOPE_DEG, nose: str = "worst",
                   cg_x: Optional[float] = None, cg_z: float = CG_Z_MM) -> float:
    """전원 없는 주차 유지 여유비 = Σ min(T/r, μ·N_i) / 경사 분력. i는 브레이크 휠.

    전원 없이 체결되는 브레이크의 휠당 토크를 T = brake_torque_nm으로 준다. 기본값은 p.brake_torque_nm
    (휠 환산 하한, 코드 기본 PARKING_BRAKE_TORQUE_NM 17.9, 잠정).
    브레이크 휠은 n_braked (기본 gate_n_driven, 6WD면 6)다.
    하중이 적은 휠은 T를 다 쓰기 전에 미끄러지므로 토크 여유와 마찰 여유의 단순 최솟값보다 작게 나온다.
    nose: "up", "down", 또는 둘 중 나쁜 쪽 "worst"(기본).
    """
    _check_mu(mu)
    if brake_torque_nm is not None and brake_torque_nm < 0:
        raise ValueError(f"토크는 음수가 될 수 없음: {brake_torque_nm}")
    if nose not in ("up", "down", "worst"):
        raise ValueError(f"nose는 'up', 'down', 'worst' 중 하나: {nose}")
    p, n, mass, x = _setup(p, n_braked, mass_kg, cg_x)
    if brake_torque_nm is None:
        brake_torque_nm = p.brake_torque_nm
    if nose == "worst":
        return min(parking_margin(p, n_braked=n, brake_torque_nm=brake_torque_nm, mass_kg=mass, mu=mu,
                                  slope_deg=slope_deg, nose=side, cg_x=x, cg_z=cg_z)
                   for side in ("up", "down"))
    th = math.radians(slope_deg)
    demand = mass * G * math.sin(th)
    if demand <= 0:
        return math.inf
    shares = wheel_shares(p, x, slope_deg if nose == "up" else -slope_deg, cg_z)
    limit = brake_torque_nm / (p.derived["wheel_r"] / 1000.0)
    capacity = sum(2.0 * min(limit, mu * shares[w] * mass * G * math.cos(th) / 2.0) for w in DRIVEN_WHEELS[n])
    return capacity / demand


def parking_torque_required_nm(p: Optional[SuspensionParams] = None, *, n_braked: Optional[int] = None,
                               margin: float = S13_MARGIN, mass_kg: Optional[float] = None,
                               mu: float = MU_BRAKE, slope_deg: float = S13_SLOPE_DEG,
                               nose: str = "worst") -> float:
    """parking_margin이 margin이 되는 휠당 토크 (N·m). 지면 마찰이 모자라 어떤 토크로도 안 되면 inf."""
    p, n, mass, _ = _setup(p, n_braked, mass_kg, None)
    kwargs = dict(n_braked=n, mass_kg=mass, mu=mu, slope_deg=slope_deg, nose=nose)
    lo, hi = 0.0, 1000.0
    if parking_margin(p, brake_torque_nm=hi, **kwargs) < margin:
        return math.inf
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if parking_margin(p, brake_torque_nm=mid, **kwargs) >= margin:
            hi = mid
        else:
            lo = mid
    return hi


# ---------------------------------------------------------------------------
# 보고
# ---------------------------------------------------------------------------
def report() -> str:
    """구동 구성별 판정값 표. 값은 모두 계산이며 실물 확인이 아니다."""
    configs = ((2, 60.0), (4, 60.0), (6, SIX_WD_ROBOT_MASS_KG))
    lines = ["구동 질량 | 등판° | 턱mm(하나/동시) | 선회 | 정지 평지/15° m | 필요 유지 토크 N·m | 마찰 여유"]
    for n, body in configs:
        p = SuspensionParams(robot_mass_kg=body)
        mass = body + p.arm_mass_kg + p.tool_mass_kg
        lines.append(
            f"{n}WD {mass:.0f} kg | {climb_angle_deg(p, n_driven=n):.2f} "
            f"| {step_climb_mm(p, n_driven=n):.1f} / {step_climb_mm(p, n_driven=n, both_front=True):.1f} "
            f"| {turn_margin(p, n_driven=n):.2f} "
            f"| {stopping_distance_m(p, n_driven=n):.3f} / "
            f"{stopping_distance_m(p, n_driven=n, downhill_deg=S12_SLOPE_DEG):.3f} "
            f"| {holding_torque_nm(p, n_braked=n):.2f} | {parking_grip_margin(p, n_braked=n):.2f}"
        )
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
