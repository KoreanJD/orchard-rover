"""6축 팔 케이블 라우팅 — 전장 구성, 트렁크 케이블 산정, 관절별 여유 길이, CAD 경로 생성.

전제 (제어 아키텍처): 각 관절 모터 후면에 CAN 폐루프 스테퍼 드라이버 일체형 → 팔을 따라
올라가는 케이블은 **36 V 전원 + CAN 버스 + 비상정지/24 V** 트렁크 1본과 **툴 케이블 + 카메라** 뿐.
관절마다 드라이버를 두므로 모터 상선(4선 대전류)이 팔을 타지 않는다.

경로 원칙
  - 상완: HFS6-3030 사다리의 레일 사이 60 mm 공간을 케이블 채널로 사용. 2026-11-06부터 분할 주름관 Ø20 2본
    (전원관: 24V_A·36V_T 단심 4가닥, 신호관: CAN·BRK·툴 5C·카메라·본딩선). 단심을 한 가닥씩 세면 한 관에 들어가지 않는다
  - 피치 관절(J2, J3, J5): 관절 축 동축 드럼(J2는 링 하우징 외주)에 감기. 가닥마다 굽힘 반경 ≥ 계수 × OD (DRUMS, 4절 주석)
  - 롤 관절(J1, J4, J6): 중공축 없음 → 케이블 꼬임 허용 구간(길이 L 당 ±180° 는 고유연 로봇 케이블 기준 L ≥ 150~200 mm)
  - 툴: 손목 블록(J5 회전부)에 M12 커넥터 고정, 툴 피그테일 250 mm 로 J6 ±180° 흡수

좌표계: 팔 좌표 (X 전개, Y 관절축, Z 상방), J2 축 원점.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Tuple

import cadquery as cq

from orchard_rover.arm_assembly import UPPER_LEN
from orchard_rover.wrist_joint import WristParams

Vec = Tuple[float, float, float]


# ---------------------------------------------------------------------------
# 1. 케이블 구성 및 번들 산정
# ---------------------------------------------------------------------------
@dataclass
class Conductor:
    """케이블 한 종류. qty 가닥이 같은 구간을 나란히 지난다 (단심 +/− 는 qty=2)."""
    name: str
    cores: int
    mm2: float
    od: float          # 완성 외경 (mm), 가닥 하나
    note: str = ""
    qty: int = 1
    bend_factor: float = 7.5   # 동적 최소 굽힘 반경 / OD. 기본 7.5 는 이 저장소의 가정 (잠정)
    source: str = "가정 7.5×OD (잠정)"


# 동적 굽힘 계수 근거 (2026-11-06 조사)
#   7.5×d: 고유연 케이블 일반 가정. 이 저장소의 기존 기준. 아래 가닥별 품번이 정해지면 제조사 값으로 바꾼다 (잠정)
#   10×d : igus chainflex 로봇(비틀림) 케이블 데이터시트 값. CFROBOT8.PLUS "flexible/twisted 10 x d",
#          CF ROBOT9 "twisted 10 x d" (igus 데이터시트, Mouser 게시본 EU_Data_sheet_chainflex_CFROBOT8.PLUS.pdf).
#          버스 케이블(CAN)은 보수적으로 이 값을 쓴다
#   5×d  : igus chainflex CF9 (TPE 제어 케이블) "moved minimum 5 x d" (igus chainflex 카탈로그 CF9 쪽, 발행일 미상의
#          구판). 단 비틀림은 ±90°/1 m 뿐이라 J1·J4·J6 꼬임 구간(±180°/200 mm)에 쓸 수 없다. 이번 설계에는 쓰지 않고
#          대안으로만 남긴다 (DRUM_ALTERNATIVES)
K_BUS = 10.0
SRC_BUS = "igus CFROBOT8.PLUS 데이터시트 10×d (moving/twisted), 같은 계수를 CAN STP에 보수 적용 (잠정)"

# 가닥 정의 (하네스 목록 H-A1~H-A6, H-A11, docs/harness-list.md 3절과 같은 구성. 외경은 어림, 잠정)
# 2026-11-13 (W3-b): 팔 DC-DC SD-500L-24 정격 21 A → 퓨즈 30 A → 24V_A S1~S3 4 → 6 mm². 2026-11-18 이 표에 반영
# (그동안 harness_margin.trunk_bonding_check()가 대체 표로 점검). 6 mm² 외경 Ø6.4는 고유연 PUR 단심 어림 (잠정).
# 베이스 X_BASE의 DTHD 사이즈 8 단극 커넥터 실(seal)은 절연 외경 4.83~6.09 mm (TE 제품 쪽, 2026-11-18 확인)라
# Ø6.4 가닥은 실에 들어가지 않는다. 그래서 커넥터 꼬리선과 S1(베이스 판 아래 정지 구간)은 외경 ≤ 6.0 단심을 쓰고
# JB1에서 고유연 6 mm²로 바꾼다 (docs/harness-list.md H-A1). 굽힘·묶음 계산은 큰 쪽 Ø6.4로 본다 (보수)
P24_6 = Conductor("24V_A 단심 6 mm² (+, 0V)", 1, 6.0, 6.4, "21 A, DC-DC 출력 30 A 퓨즈, S1~S3 (외경 어림, 잠정)", qty=2)
P24_4 = Conductor("24V_A 단심 4 mm² (+, 0V)", 1, 4.0, 5.0, "이전 값 (2026-11-13 전), 비교용. SECTIONS에 쓰지 않는다", qty=2)
P24_075 = Conductor("24V_A 단심 0.75 mm² (+, 0V)", 1, 0.75, 2.6, "J5+J6 2.3 A, JB3 3 A 퓨즈, S4~S5", qty=2)
P36_4 = Conductor("36V_T 단심 4 mm² (+, 0V)", 1, 4.0, 5.0, "툴 12 A, 15 A 퓨즈, S1~S5", qty=2)
P36_25 = Conductor("36V_T 단심 2.5 mm² (+, 0V)", 1, 2.5, 4.0, "툴 피그테일 S6, M12 L", qty=2)
PJ2 = Conductor("J2 버스 단심 1.5 mm² (+, 0V)", 1, 1.5, 3.5, "주 버스 5.3 A, 60 V 절연, S1~S2만", qty=2)
CAN_STP = Conductor("CAN STP 1P×0.25", 2, 0.25, 4.5, "1 Mbps, 실드, S1~S4", bend_factor=K_BUS, source=SRC_BUS)
BRK3 = Conductor("BRK24± / DRV_EN 3C×0.5", 3, 0.5, 4.2, "브레이크 J1~J6 1.54 A, S1~S5")
TOOL5 = Conductor("툴 5C×0.25 (CAN 페어 + TOOL_EN + IO_GND + 예비)", 5, 0.25, 5.0, "JB5부터 CAN, S1~S6")
# 손목 카메라: GMSL2 동축 Ø4 (PoC: 영상+전원+제어 1가닥, 잠정, 2026-11-08). 기존 USB3 8C Ø5.5는 수동 3 m 한계로 폐기.
# 굽힘 계수 10×d는 플렉스 정격 동축의 보수 가정이다 (제조사 품번 미정, 품번이 정해지면 데이터시트 값으로 교체. 잠정)
K_COAX = 10.0
SRC_COAX = "가정 10×d: 플렉스 정격 GMSL2 동축 (품번 미정, 잠정)"
GMSL2 = Conductor("손목 카메라 GMSL2 동축 (PoC)", 1, 0.08, 4.0, "영상+전원+제어 1가닥, 선정 조건: 동적 10×d 이하 (잠정)",
                  bend_factor=K_COAX, source=SRC_COAX)
# 팔 본딩선 H-A11 (F12, 2026-11-13): 녹황 1.5 mm² 1가닥, X_BASE 베이스 판 스터드 → JB1~JB6, 접속함마다 모터 플랜지로 분기.
# 부하 전류 없음. 외경 Ø3.2 어림 (잠정). docs/grounding-shielding.md 2, 6절. 상완 채널에서는 신호관으로 간다
BOND = Conductor("본딩선 1.5 mm² 녹황 (BOND)", 1, 1.5, 3.2, "부하 전류 없음, JB1~JB6·모터 플랜지, S1~S5 (외경 어림, 잠정)")

# 하네스 구간별 가닥 (hardware/harness/harness_margin.py의 S1~S6과 같은 구간)
SECTIONS: Dict[str, List[Conductor]] = {
    "S1": [P24_6, P36_4, PJ2, CAN_STP, BRK3, TOOL5, GMSL2, BOND],      # 베이스 → JB1
    "S2": [P24_6, P36_4, PJ2, CAN_STP, BRK3, TOOL5, GMSL2, BOND],      # J1 꼬임
    "S3": [P24_6, P36_4, CAN_STP, BRK3, TOOL5, GMSL2, BOND],           # J2 드럼, 상완, J3 드럼
    "S4": [P24_075, P36_4, CAN_STP, BRK3, TOOL5, GMSL2, BOND],         # J4 꼬임, 전완
    "S5": [P24_075, P36_4, BRK3, TOOL5, GMSL2, BOND],                  # J5 드럼 (CAN은 툴 5C 페어로 넘어감)
    "S6": [P36_25, TOOL5, GMSL2],                                      # J6 피그테일 (본딩선은 JB6에서 끝)
}


def sections_before_2026_11_13() -> Dict[str, List[Conductor]]:
    """비교용: 24V_A 4 mm², 본딩선 없음 (2026-11-13 전 구성)."""
    return {sec: [P24_4 if c is P24_6 else c for c in conds if c is not BOND] for sec, conds in SECTIONS.items()}


# 상완 채널 주름관 2본. test_shoulder_joint는 TRUNK + TOOL + CAMERA(신호관)가 Ø20의 70% 안에 드는지 본다
POWER: List[Conductor] = [P24_6, P36_4]          # 전원관 (S1~S3)
TRUNK: List[Conductor] = [CAN_STP, BRK3, BOND]    # 신호관: 트렁크 신호 + 본딩선 (부하 전류 없음)
TOOL: List[Conductor] = [TOOL5]                   # 신호관: 툴 신호 (툴 전원 36V_T는 POWER)
CAMERA: List[Conductor] = [GMSL2]


def bundle_od(conds: List[Conductor]) -> float:
    """원형 패킹 근사: 번들 외경 ≈ 1.15 · sqrt(Σ od²) (3~8 가닥 범위 경험식). qty 만큼 가닥을 센다."""
    return 1.15 * math.sqrt(sum(c.qty * c.od ** 2 for c in conds))


# ---------------------------------------------------------------------------
# 드럼 (2026-11-06 개정, 잠정). 기존 J2 Ø60(Y −84), J3 Ø60(Y −16), J5 Ø50(Y −55)은 가닥 굽힘 15개 중 11개 미달이었고,
# CAD(arm_assembly.build_arm)와 대조하니 J2, J3 자리는 실제로 비어 있지 않았다:
#   J2: 가스 스프링 중심 평면 Y −80 (실린더 r11, Y −91~−69)이 J2 각 +40° 이상에서 J2 축 46 mm 안, +70°에서 5 mm까지
#       지나간다 → 그 평면과 그 바깥(−Y)에는 축 동축 드럼도 축도 둘 수 없다
#   J3: Y −16 슬랩은 J3 감속기(링 r76, 디스크 r62, 모터 보스) 안이다
# 새 자리 (CAD 슬랩 반경 프로파일로 확인한 빈 공간):
#   J2: 링 하우징(베이스측) 외주 Ø165에 1.5 t 라이너를 감고 그 위에 감는다. Y −38~−12 (J1 브라켓 −Y 면 −10 과
#       링 하우징 단차 −40 사이). 라이너 반경 84. 단, 상완 레일 J2쪽 끝(축에서 85, 모서리 r90)이 감긴 번들(외곽 r≈100)과
#       같은 Y(−54~−24)에 있어 **레일 J2쪽 끝을 축에서 105 이상으로 줄여야 한다 (arm_assembly.RAIL_END, D11 요청)**
#   J3: 전완판 +Y 면(−5) 위 Y −3~+25, J3 모터(57각, 모서리 r37)를 둘러싸는 링 드럼 Ø100 (전완측). 감긴 번들 외곽
#       r≈66 < J4 후면 드라이버 r82. 상완측 케이블은 J3 축 뒤쪽(상완 방향, 레일 사이 Z≈0) r≈88에서 Y −34 → +11 로
#       건넌다. 그 자리는 J3 링(r76)·전완판 원판(r75.5) 밖이고, 전완판 팔(±45)이 ±120° 회전해도 29° 떨어져 있다
#   J5: 요크 −Y 치크 바깥(−44) Y −68~−46. 슬랩 안 r120 이내에 부품 없음. Ø90 (손목 외형이 커지는 것이 대가)
# 반경은 가닥 중 가장 엄한 CAN 10×4.5 = 45 (J3)와 GMSL2 동축 10×4 = 40 (J5)을 넘도록 골랐다.
@dataclass(frozen=True)
class Drum:
    radius: float        # 감기는 면 반경 (가닥 중심 반경 = radius + od/2)
    y_center: float      # 팔 좌표 Y
    width: float         # 축 방향 사용 폭
    section: str         # 지나가는 하네스 구간
    note: str


DRUMS: Dict[str, Drum] = {
    "J2": Drum(84.0, -25.0, 26.0, "S3", "J2 링 하우징 Ø165 + 라이너 1.5 t (베이스측). 레일 J2쪽 끝 r105 이상 필요"),
    "J3": Drum(50.0, 11.0, 28.0, "S3", "전완판 +Y 면 링 드럼 Ø100, J3 모터 둘레 (전완측)"),
    "J5": Drum(45.0, -57.0, 22.0, "S5", "요크 −Y 치크 바깥 드럼 Ø90"),
}
DRUM_Y = {k: d.y_center for k, d in DRUMS.items()}

# 검토했으나 택하지 않은 안 (보고서·문서용 근거)
DRUM_ALTERNATIVES = (
    "드럼 제자리 확대: J2·J3 자리가 CAD에서 막혀 있어 불가 (위 주석)",
    "CF9급 5×d 케이블: 굽힘은 통과하지만 비틀림 ±90°/m라 꼬임 구간(S2, S4, S6)에 못 쓴다. 드럼 구간만 바꾸면 "
    "케이블 종류가 접속함마다 바뀐다. 드럼을 키운 뒤에는 7.5×d로도 통과하므로 대안으로만 둔다",
    "24V_A 4 mm²를 2.5 mm² 2쌍 병렬로: 강하는 1.92 → 약 1.6%로 좋아지지만, 한 가닥이 피로 단선되면 남은 "
    "2.5 mm²(허용 20.9 A)를 25 A 퓨즈가 보호하지 못한다. 굽힘은 드럼 확대로 이미 통과해 이득이 없다",
    "클록 스프링·슬립링: 중공축이 없고, 24V_A 21 A와 GMSL2 동축을 함께 넘기는 품이 크고 비싸다",
)


def drum_for(route_name: str) -> Drum:
    return DRUMS[route_name.split("_")[0]]


# ---------------------------------------------------------------------------
# 2. 관절별 클램프 위치와 여유 길이
# ---------------------------------------------------------------------------
@dataclass
class JointRoute:
    """관절 하나를 가로지르는 구간: 상류 클램프(고정측) → 하류 클램프(회전측)."""
    name: str
    axis_origin: Vec
    axis_dir: Vec
    clamp_fixed: Vec          # 고정측 링크 좌표(월드, 홈 자세)
    clamp_moving: Vec         # 회전측 링크 좌표(월드, 홈 자세)
    range_deg: Tuple[float, float]
    kind: str = "pitch"       # pitch | roll | wrap
    bundle: float = 15.0      # 번들 외경
    r_wrap: float = 0.0       # wrap: 하우징 외주 감기 반경 (하우징 OD/2 + 번들/2)
    wrap_home_deg: float = 0.0  # wrap: 홈 자세에서 감긴 각도 (클램프 사이 호)
    wrap_sign: float = 1.0      # wrap: 감김 = 홈 + wrap_sign × 관절각 (관절각이 늘 때 풀리면 −1)

    def wrap_deg(self, deg: float) -> float:
        return self.wrap_home_deg + self.wrap_sign * deg

    def moving_point(self, deg: float) -> Vec:
        """회전측 클램프를 관절각 deg 만큼 회전시킨 위치."""
        o = cq.Vector(*self.axis_origin)
        p = cq.Vector(*self.clamp_moving)
        return tuple((p - o).rotate(cq.Vector(*self.axis_dir), deg) + o) if False else \
            _rotate_point(self.clamp_moving, self.axis_origin, self.axis_dir, deg)

    def analyse(self) -> Dict[str, float]:
        """각도 범위에서 클램프 간 직선 거리 최소/최대와 필요 케이블 길이."""
        lo, hi = self.range_deg
        d = [math.dist(self.clamp_fixed, self.moving_point(a)) for a in _frange(lo, hi, 2.0)]
        d_min, d_max = min(d), max(d)
        r_bend = 7.5 * self.bundle            # 동적 굽힘 반경 ≥ 7.5×OD (고유연 케이블)
        if self.kind == "wrap":
            # 하우징에 감김: 감긴 각도 = 홈 각도 + 관절각. 범위 전체에서 0° < 감김 < 330° 이어야 함
            span = hi - lo
            wrap_min = min(self.wrap_deg(lo), self.wrap_deg(hi))
            wrap_max = max(self.wrap_deg(lo), self.wrap_deg(hi))
            need = self.r_wrap * math.radians(wrap_max) + 2 * 40.0      # 최대 감김 호 + 접선 2×40
            slack_at_min = self.r_wrap * math.radians(span)              # 최소 감김 시 풀려 나오는 길이
            d_min, d_max = wrap_min, wrap_max                             # 보고용: 감김 각도(°)
            r_bend = self.r_wrap - self.bundle / 2                        # 보고용: 드럼 면 반경 (가닥별 판정은 harness_margin)
            if wrap_min < 15 or wrap_max > 330:
                raise ValueError(f"{self.name}: 감김 각도 범위 {wrap_min:.0f}~{wrap_max:.0f}° 부적합")
        elif self.kind == "pitch":
            # 최대 거리 + 양단 굽힘 반원 여유 → 최소 거리에서 남는 길이가 루프로 처짐
            need = d_max + math.pi * r_bend * 0.5
            slack_at_min = need - d_min
        else:
            # 롤: 꼬임 흡수 직선 구간 — ±180° 당 ≥ 200 mm, 범위에 비례
            twist = max(abs(lo), abs(hi))
            need = max(d_max, 200.0 * twist / 180.0)
            slack_at_min = need - d_min
        return {"d_min": d_min, "d_max": d_max, "bend_radius": r_bend,
                "cable_len": need, "slack_at_min": slack_at_min}


def _rotate_point(p: Vec, o: Vec, axis: Vec, deg: float) -> Vec:
    v = cq.Vector(*p) - cq.Vector(*o)
    ax = cq.Vector(*axis).normalized()
    a = math.radians(deg)
    # Rodrigues
    term1 = v * math.cos(a)
    term2 = ax.cross(v) * math.sin(a)
    term3 = ax * (ax.dot(v)) * (1 - math.cos(a))
    r = term1 + term2 + term3 + cq.Vector(*o)
    return (r.x, r.y, r.z)


def _frange(a: float, b: float, step: float):
    n = int((b - a) / step) + 1
    return [a + i * step for i in range(n)] + [b]


J4_TWIST_LEN = 200.0     # J4 꼬임 구간 X 길이 (±180° 당 200 mm, 경로 원칙)


def define_routes(x_j3: float = UPPER_LEN, x_j5: float = 922.0, x_fl: float = 1050.0) -> List[JointRoute]:
    """홈 자세(팔 수평 전개) 기준 클램프 좌표. Y 는 팔 중심선 기준 (+ 좌측)."""
    od = {k: bundle_od(v) for k, v in SECTIONS.items()}
    w = WristParams()
    x_j4 = x_j3 + w.j4_offset                             # J4 하우징 후단 (wrist_joint)
    x_tube_end = x_fl - w.flange_t - w.j6_len - w.wrist_block[0] - w.j5_yoke_len   # 전완 튜브 끝 = 요크 시작 (836)
    d2, d3, d5 = DRUMS["J2"], DRUMS["J3"], DRUMS["J5"]
    return [
        # J1: 터릿 아래 베이스 플레이트 → 터릿 상단. 요 ±180°, 꼬임 구간 = 터릿 포스트 옆 수직 루프
        JointRoute("J1_yaw", (0, 0, -230), (0, 0, 1), (120, -60, -250), (90, -40, -40),
                   (-180, 180), "roll", od["S2"]),
        # J2: 링 하우징 외주 감기 (DRUMS 주석). 고정 클램프는 J1 브라켓 135° (레일이 J2 +90°에서 125°까지 쓸고 지나감),
        # 회전 클램프는 상완 채널 입구 (레일 사이 Z 0). 감김 = 135 − J2 각 → +90°: 45°, −20°: 155°
        JointRoute("J2_shoulder", (0, 0, 0), (0, 1, 0), (-71, d2.y_center, 71), (125, -34, 0),
                   (-20, 90), "wrap", od["S3"], r_wrap=d2.radius + od["S3"] / 2, wrap_home_deg=135, wrap_sign=-1),
        # J3: 상완측은 J3 축 뒤 r≈88 (레일 사이)에서 +Y로 건너와 전완측 링 드럼 Ø100에 감긴다.
        # 범위 ±120° (케이블 때문에 ±140 → ±120 로 제한) → 홈 150° → 30°~270°
        JointRoute("J3_elbow", (x_j3, 0, 0), (0, 1, 0), (x_j3 - 88, -34, 0), (x_j3 + 60, d3.y_center, 35),
                   (-120, 120), "wrap", od["S3"], r_wrap=d3.radius + od["S3"] / 2, wrap_home_deg=150),
        # J4: J4 브레이크 위 고정 클램프 (전완판에 받침) → 전완 튜브 끝 외면 클램프 (롤 ±180). 2026-11-07 J4 하우징
        # +12 (j4_offset 182) 로 보이는 튜브가 74 mm (X 762~836) 가 됐다. 회전 클램프를 튜브 끝 −6 에, 고정 클램프를
        # 그보다 J4_TWIST_LEN 뒤 (J4 하우징 후단 −52, J4 브레이크 위) 에 두어 꼬임 구간 200 을 지킨다 (잠정)
        JointRoute("J4_roll", (x_j4, 0, 0), (1, 0, 0), (x_tube_end - 6 - J4_TWIST_LEN, 0, 50), (x_tube_end - 6, 0, 32),
                   (-180, 180), "roll", od["S4"]),
        # J5: 요크 −Y 치크 바깥 드럼 Ø90. ±110° → 홈 150° → 40°~260°
        JointRoute("J5_pitch", (x_j5, 0, 0), (0, 1, 0), (x_j5 - 60, d5.y_center, 36), (x_j5 + 25, d5.y_center, 45),
                   (-110, 110), "wrap", od["S5"], r_wrap=d5.radius + od["S5"] / 2, wrap_home_deg=150),
        # J6: 손목 블록 M12 커넥터 → 툴 피그테일 (툴 측 고정점은 플랜지 밖 60)
        JointRoute("J6_tool_roll", (x_fl, 0, 0), (1, 0, 0), (x_fl - 45, 0, 42), (x_fl + 60, 0, 20),
                   (-180, 180), "roll", od["S6"]),
    ]


# ---------------------------------------------------------------------------
# 2b. 접속함 위치, 직선 구간, 드라이버 분기 (2026-11-07, 잠정)
# ---------------------------------------------------------------------------
# 접속함 (팔 좌표, 홈 자세, 함 중심). 구간 경계는 harness_margin.arm_sections 와 같다. 함은 CAD 에 없다 (H-A9).
#   JB3: 전완판 +Y 쪽 받침 위, J4 브레이크·드라이버 위 (단계 2, J3 회전부). J3 드라이버 (J3 모터 57×113 로 +Y 37
#        밀려 Y 138~163) 와 J4 드라이버 둘 다 분기 150 이내가 되도록 J3 쪽으로 당겼다
#   JB5: 요크 +Y 쪽, J5 감속기 뒤 (−X) (단계 3, J4 회전부). J5 적층이 +Y 204 까지 나와 요크 위 중앙 (Y 0) 에서는
#        J5 분기가 150 을 넘는다 (약 240). 그래서 +Y 로 옮기고, 트렁크는 JB5 에서 요크 위를 건너 −Y 드럼으로 간다
#   JB6: 손목 블록 위 (단계 4, J5 회전부). J6 드라이버 (+Z 커넥터) 가 바로 뒤에 있다
JUNCTIONS: Dict[str, Vec] = {"JB3": (580.0, 60.0, 40.0), "JB5": (868.0, 95.0, 40.0), "JB6": (932.0, 0.0, 45.0)}
# 드라이버 커넥터 면 중심 (arm_assembly.build_arm 홈 자세 바운딩 박스, 2026-11-07. test_motion 이 CAD 와 대조).
#   J3: J3_motor_driver X 471.5~540.5, Y 138~163 → +X 면.  J4: j4_motor_driver Y −21.1~33.1 → +Y 면
#   J5: j5_motor_driver X 888.9~943.2, Y 184~204 → −X 면.  J6: j6_motor_driver Z −21.1~33.1 → +Z 면
DRIVER_PORTS: Dict[str, Tuple[str, Vec]] = {
    "J3": ("JB3", (540.5, 150.5, 0.0)),
    "J4": ("JB3", (592.0, 33.1, 0.0)),
    "J5": ("JB5", (888.9, 194.0, 0.0)),
    "J6": ("JB6", (872.0, 0.0, 33.1)),
}
DRIVER_PART = {"J3": "J3_motor_driver", "J4": "j4_motor_driver", "J5": "j5_motor_driver", "J6": "j6_motor_driver"}
ROUTE_FACTOR = 1.10      # 직선 구간 굴곡 (harness_margin.ROUTING_FACTOR 와 같은 값, 잠정)
TAP_FACTOR = 1.20        # 분기는 모터 둘레를 돌아 굴곡을 더 크게 본다 (잠정)
TAP_MAX_MM = 150.0       # 드라이버 분기 (CAN 스터브 포함) 상한, harness-list H-A7


def straight_runs(routes: List[JointRoute] = None) -> Dict[str, float]:
    """관절 루프 밖 직선 구간 mm (클램프·접속함 사이 직선 × ROUTE_FACTOR).

    upper   : J2 회전 클램프 → J3 고정 클램프 (상완 레일 사이)
    forearm : J3 회전 클램프 → JB3 → J4 고정 클램프, J4 회전 클램프 → JB5   (S4)
    yoke    : JB5 → J5 고정 클램프 (요크 위를 +Y → −Y 로 건넘)                  (S5)
    wrist   : J5 회전 클램프 → JB6                                               (S5)
    tool    : JB6 → J6 고정 클램프 (손목 M12)                                    (S6)
    """
    r = {rt.name: rt for rt in (routes or define_routes())}
    j = JUNCTIONS
    d = math.dist
    return {k: v * ROUTE_FACTOR for k, v in {
        "upper": d(r["J2_shoulder"].clamp_moving, r["J3_elbow"].clamp_fixed),
        "forearm": d(r["J3_elbow"].clamp_moving, j["JB3"]) + d(j["JB3"], r["J4_roll"].clamp_fixed)
        + d(r["J4_roll"].clamp_moving, j["JB5"]),
        "yoke": d(j["JB5"], r["J5_pitch"].clamp_fixed),
        "wrist": d(r["J5_pitch"].clamp_moving, j["JB6"]),
        "tool": d(j["JB6"], r["J6_tool_roll"].clamp_fixed),
    }.items()}


def tap_lengths() -> Dict[str, float]:
    """드라이버 분기 필요 길이 mm (접속함 → 커넥터 직선 × TAP_FACTOR). TAP_MAX_MM 이하여야 한다."""
    return {jt: math.dist(JUNCTIONS[jb], port) * TAP_FACTOR for jt, (jb, port) in DRIVER_PORTS.items()}


# ---------------------------------------------------------------------------
# 3. CAD: 홈 자세 케이블 경로 스윕 + 클램프
# ---------------------------------------------------------------------------
def cable_sweep(points: List[Vec], od: float) -> cq.Workplane:
    path = cq.Workplane("XY").spline([cq.Vector(*p) for p in points])
    p0, p1 = cq.Vector(*points[0]), cq.Vector(*points[1])
    tangent = (p1 - p0).normalized()
    plane = cq.Plane(origin=p0, normal=tangent)
    return cq.Workplane(plane).circle(od / 2).sweep(path, transition="round")


# 드럼 Y 위치는 DRUMS (1절). J2 = 링 하우징 외주 Y −25, J3 = 전완판 +Y 면 위 +11, J5 = 요크 −Y 치크 바깥 −57


def _wrap_arc(rt: JointRoute, y_side: float, start_deg: float, n: int = 12) -> List[Vec]:
    """관절 축 둘레 XZ 평면 호 (y_side 에서), start_deg 에서 wrap_home_deg 만큼 반시계(앞쪽 위→뒤) 감김."""
    ox, _, oz = rt.axis_origin
    pts = []
    for i in range(n + 1):
        a = math.radians(start_deg - rt.wrap_home_deg * i / n)
        pts.append((ox + rt.r_wrap * math.cos(a), y_side, oz + rt.r_wrap * math.sin(a)))
    return pts


def home_path_points(routes: List[JointRoute]) -> Dict[str, List[Vec]]:
    """홈 자세에서 관절별 루프/감김을 포함한 경로 점열 (상완 채널은 직선)."""
    r = {rt.name: rt for rt in routes}
    x_j3 = UPPER_LEN
    pts: Dict[str, List[Vec]] = {}
    # J1 수직 루프 (터릿 옆)
    pts["J1"] = [r["J1_yaw"].clamp_fixed, (140, -70, -200), (150, -60, -120), r["J1_yaw"].clamp_moving]
    # J2 감김: 링 하우징 외주, 브라켓 135° 클램프에서 앞쪽으로 135° 감아 0° (팔 방향) 에서 채널 입구로
    rt = r["J2_shoulder"]
    arc = _wrap_arc(rt, DRUM_Y["J2"], 130.0)
    pts["J2"] = [rt.clamp_fixed] + arc[1:-1] + [(110, -30, 12), rt.clamp_moving]
    # 상완 채널 직선 (레일 사이, Y ≈ −34)
    pts["upper_channel"] = [rt.clamp_moving, r["J3_elbow"].clamp_fixed]
    # J3: 축 뒤 r 88 에서 +Y 로 건너 (Y −34 → +11) 전완측 드럼에 180° → 30° 로 감김
    rt = r["J3_elbow"]
    arc = _wrap_arc(rt, DRUM_Y["J3"], 175.0)
    pts["J3"] = [rt.clamp_fixed, (x_j3 - 88, -12, 0), (x_j3 - 86, DRUM_Y["J3"], 8)] + arc + [rt.clamp_moving]
    a, b = r["J4_roll"].clamp_fixed, r["J4_roll"].clamp_moving
    pts["J4_forearm"] = [a, ((a[0] + b[0]) / 2, 10, 48), b]
    rt = r["J5_pitch"]
    arc = _wrap_arc(rt, DRUM_Y["J5"], 130.0)
    y5 = DRUM_Y["J5"]
    pts["J5"] = [rt.clamp_fixed, (922 - 50, y5, 40)] + arc + [(922 + 15, y5, 50), rt.clamp_moving]
    a, b = r["J6_tool_roll"].clamp_fixed, r["J6_tool_roll"].clamp_moving
    pts["J6_pigtail"] = [a, (1050 - 10, 25, 70), (1050 + 30, 20, 60), b]
    return pts


def build_cable_shapes(routes: List[JointRoute]) -> Dict[str, Tuple[cq.Workplane, cq.Color]]:
    shapes: Dict[str, Tuple[cq.Workplane, cq.Color]] = {}
    od_map = {rt.name.split("_")[0]: rt.bundle for rt in routes}
    col = cq.Color(0.95, 0.6, 0.1)
    for name, pts in home_path_points(routes).items():
        od = od_map.get(name.split("_")[0], 12.0)
        try:
            shapes[f"cable_{name}"] = (cable_sweep(pts, od), col)
        except Exception as exc:  # 스윕 실패 시 폴리라인 점열만 남김
            print(f"[warn] sweep failed for {name}: {exc}")
    # 케이블 드럼 (wrap 관절, 관절 축 동축, 폭 = Drum.width). J2는 링 하우징 위 라이너 1.5 t (J1 브라켓이 한쪽 플랜지),
    # J3·J5는 링 드럼 (벽 6) + 바깥쪽 플랜지 3 t
    for rt in routes:
        if rt.kind == "wrap":
            d = drum_for(rt.name)
            x0, z0 = rt.axis_origin[0], rt.axis_origin[2]
            wall = 1.5 if rt.name.startswith("J2") else 6.0
            y0 = d.y_center - d.width / 2
            drum = (cq.Workplane("XZ").circle(d.radius).circle(d.radius - wall).extrude(-d.width)
                    .translate((x0, y0, z0)))
            if wall > 2:
                outer = y0 if d.y_center < 0 else y0 + d.width     # 팔 중심에서 먼 쪽
                flange = (cq.Workplane("XZ").circle(d.radius + rt.bundle).circle(d.radius - wall).extrude(-3)
                          .translate((x0, outer - (3 if d.y_center < 0 else 0), z0)))
                drum = drum.union(flange)
            shapes[f"drum_{rt.name}"] = (drum, cq.Color(0.5, 0.5, 0.55))
    # 클램프: 각 클램프 점에 새들 블록
    for rt in routes:
        for tag, p in (("fixed", rt.clamp_fixed), ("moving", rt.clamp_moving)):
            blk = cq.Workplane("XY").box(16, rt.bundle + 8, 10).translate(p)
            shapes[f"clamp_{rt.name}_{tag}"] = (blk, cq.Color(0.3, 0.3, 0.35))
    return shapes


# ---------------------------------------------------------------------------
# 4. 보고서
# ---------------------------------------------------------------------------
def report(routes: List[JointRoute]) -> str:
    lines = ["=== 케이블 구성 (하네스 구간별) ==="]
    for sec, conds in SECTIONS.items():
        lines.append(f"[{sec}]  번들 OD ≈ {bundle_od(conds):.1f} mm")
        for c in conds:
            lines.append(f"  - {c.name}: {c.qty}× {c.cores}C × {c.mm2} mm², Ø{c.od}, 동적 {c.bend_factor:g}×d  {c.note}")
    lines.append(f"상완 채널: 전원관 OD ≈ {bundle_od(POWER):.1f}, 신호관(본딩선 포함) OD ≈ {bundle_od(TRUNK + TOOL + CAMERA):.1f} mm "
                 f"→ 분할 주름관 Ø20 2본")
    lines.append("드럼: " + ", ".join(f"{k} Ø{2 * d.radius:.0f} (Y {d.y_center:+.0f}, {d.section})" for k, d in DRUMS.items()))
    lines += ["", "=== 관절별 여유 길이 (mm) ===",
              f"{'관절':14s} {'종류':5s} {'범위':>12s} {'min':>7s} {'max':>7s} {'Rbend':>6s} {'케이블':>7s} {'여유/풀림':>10s}",
              "  (wrap 은 min/max = 감김 각도 °, 나머지는 클램프 간 거리 mm)"]
    total = 0.0
    for rt in routes:
        a = rt.analyse()
        total += a["cable_len"]
        lines.append(f"{rt.name:14s} {rt.kind:5s} {rt.range_deg[0]:+5.0f}~{rt.range_deg[1]:+4.0f}° "
                     f"{a['d_min']:7.0f} {a['d_max']:7.0f} {a['bend_radius']:6.0f} "
                     f"{a['cable_len']:7.0f} {a['slack_at_min']:10.0f}")
    runs = straight_runs(routes)
    straight = sum(runs.values())
    lines.append(f"\n직선 구간 (× {ROUTE_FACTOR:.2f}): " + ", ".join(f"{k} {v:.0f}" for k, v in runs.items()))
    lines.append(f"드라이버 분기 (× {TAP_FACTOR:.2f}, 상한 {TAP_MAX_MM:.0f}): "
                 + ", ".join(f"{k} {v:.0f}" for k, v in tap_lengths().items()))
    lines.append(f"직선 구간 합 ≈ {straight:.0f}, 관절 루프 합 ≈ {total:.0f} → 트렁크 총장 ≈ {straight + total + 300:.0f} (베이스 여유 300 포함)")
    return "\n".join(lines)


if __name__ == "__main__":
    routes = define_routes()
    print(report(routes))
