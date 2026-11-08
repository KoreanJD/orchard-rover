"""CAN 메시지 정의(hardware/can/orchard.dbc) 검증과 1 Mbit/s 버스 부하 계산 (WBS F6).

DBC는 선 위에 실제로 흐르는 프레임을 적는다. 관절은 MKS SERVO 고유 프레임, 휠은 VESC 고유 프레임,
나머지는 이 프로젝트가 정한 프레임이다. 드라이버와 허브 컨트롤러는 아직 후보(F4, F5 미선정, 잠정)다.

프레임 비트 수는 최악 비트 스터핑을 넣은 값이다 (Davis et al., "Controller Area Network schedulability
analysis", 2007). 프레임 사이 3비트(IFS)가 포함된다. 재전송은 넣지 않았다.

    C = g + 8n + 13 + floor((g + 8n - 1) / 4)     g = 34(표준 ID), 54(확장 ID), n = 데이터 바이트

게이트에서는 인자 없는 bus_load_percent()를 쓴다. cantools는 pyproject의 [tools] 선택 의존성이라
함수 안에서 불러온다.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

DBC_PATH = Path(__file__).resolve().parent.parent / "hardware" / "can" / "orchard.dbc"

BITRATE_BPS = 1_000_000            # 확정: robot-arm-cable-routing.md, QA F6
LOAD_LIMIT_PERCENT = 40.0          # 잠정: QA F6 합격 기준
MKS_NODE_BASE = 0x100              # 잠정: 관절 CAN ID = 0x100 + 관절 번호. 8BH 명령으로 설정 (기본값 1)


@dataclass(frozen=True)
class Traffic:
    """주기적으로 흐르는 프레임 한 종류."""

    name: str
    frame_id: int
    extended: bool
    dlc: int
    rate_hz: float
    bus: str          # arm | chassis | both

    @property
    def bits(self) -> int:
        return frame_bits(self.dlc, self.extended)

    @property
    def bits_per_s(self) -> float:
        return self.bits * self.rate_hz


def frame_bits(dlc: int, extended: bool = False, worst_case_stuffing: bool = True) -> int:
    """클래식 CAN 프레임 1개의 비트 수 (IFS 3비트 포함)."""
    if not 0 <= dlc <= 8:
        raise ValueError(f"DLC 범위 밖: {dlc}")
    g = 54 if extended else 34
    stuff = (g + 8 * dlc - 1) // 4 if worst_case_stuffing else 0
    return g + 8 * dlc + 13 + stuff


@lru_cache(maxsize=1)
def load_database():
    """DBC를 strict 모드로 읽는다. 신호 겹침이나 범위 오류가 있으면 예외가 난다."""
    import cantools

    return cantools.database.load_file(str(DBC_PATH), strict=True, encoding="ascii")


def _attribute(message, name: str):
    attributes = message.dbc.attributes if message.dbc else {}
    return attributes[name].value if name in attributes else None


def traffic() -> List[Traffic]:
    """DBC의 GenMsgCycleTime과 TrafficSpec에서 주기 프레임 목록을 만든다.

    MKS는 한 ID에 코드별로 DLC와 주기가 다르고 양방향이어서 TrafficSpec("코드:DLC:Hz,...")에 적었다.
    주기가 없는 메시지(비상 명령 등 이벤트 프레임)는 부하에 넣지 않는다.
    """
    items: List[Traffic] = []
    for m in load_database().messages:
        bus = _attribute(m, "BusSegment") or ""
        spec = _attribute(m, "TrafficSpec") or ""
        if spec:
            for entry in spec.split(","):
                code, dlc, hz = entry.split(":")
                items.append(Traffic(f"{m.name}.{code}", m.frame_id, m.is_extended_frame,
                                     int(dlc), float(hz), bus))
        elif m.cycle_time:
            items.append(Traffic(m.name, m.frame_id, m.is_extended_frame,
                                 m.length, 1000.0 / m.cycle_time, bus))
    return items


def _load(items: Sequence[Traffic], bitrate: float = BITRATE_BPS) -> float:
    return 100.0 * sum(t.bits_per_s for t in items) / bitrate


def bus_load_percent() -> float:
    """버스 하나에 전부 올렸을 때의 부하 %, 최악 스터핑, 1 Mbit/s. 게이트 F6-busload 값."""
    return _load(traffic())


def split_bus_load() -> Dict[str, float]:
    """팔 버스와 차체 버스로 나눴을 때의 부하 %. SAFETY_HEARTBEAT는 양쪽에 보낸다."""
    items = traffic()
    return {segment: _load([t for t in items if t.bus in (segment, "both")])
            for segment in ("arm", "chassis")}


def load_scenarios() -> Dict[str, float]:
    """기준값과 대안의 부하 %를 비교한다. F6 초과 또는 여유 부족 때의 대안 판단용."""
    items = traffic()
    nominal_bits = sum(frame_bits(t.dlc, t.extended, False) * t.rate_hz for t in items)

    def wheels_at(hz: float) -> float:
        def rate(t: Traffic) -> float:
            return hz if t.name.endswith(("_SET_RPM", "_STATUS")) else t.rate_hz
        return 100.0 * sum(t.bits * rate(t) for t in items) / BITRATE_BPS

    split = split_bus_load()
    joints = 6
    base = bus_load_percent()
    return {
        "단일 버스, 최악 스터핑": base,
        "단일 버스, 스터핑 없음(하한)": 100.0 * nominal_bits / BITRATE_BPS,
        "단일 버스, 휠 지령·상태 50 Hz": wheels_at(50.0),
        "단일 버스, F5 응답(DLC 3) 100 Hz가 남을 때": base + 100.0 * joints * frame_bits(3) * 100 / BITRATE_BPS,
        "단일 버스, 31H 자동 보고 불가로 질의(DLC 2) 100 Hz 추가": base + 100.0 * joints * frame_bits(2) * 100 / BITRATE_BPS,
        "단일 버스, 출력단 엔코더를 CAN에 100 Hz(DLC 8) 추가": base + 100.0 * joints * frame_bits(8) * 100 / BITRATE_BPS,
        "분할: 팔 버스": split["arm"],
        "분할: 차체 버스": split["chassis"],
    }


# ---------------------------------------------------------------------------
# 인코딩
# ---------------------------------------------------------------------------
def mks_checksum(frame_id: int, data: bytes) -> int:
    """MKS 체크섬: (ID + 코드 + 데이터) & 0xFF. CAN 매뉴얼 V1.0.9 Part 4."""
    return (frame_id + sum(data)) & 0xFF


def _mks_layout(code: int) -> Tuple[int, str]:
    """코드별 (DLC, 체크섬 신호 이름). DBC는 ID 하나에 DLC를 하나만 적어서 여기서 보완한다."""
    layouts = {
        0xF5: (8, "f5_checksum"), 0xF6: (5, "f6_checksum"), 0xF3: (3, "f3_checksum"),
        0xF7: (2, "f7_checksum"), 0x31: (8, "r31_checksum"), 0x32: (4, "r32_checksum"),
        0xF1: (3, "rf1_checksum"),
    }
    return layouts[code]


def encode_mks(message_name: str, signals: Dict[str, float], frame_id: Optional[int] = None) -> bytes:
    """MKS 프레임을 실제 DLC로 자르고 체크섬을 넣는다.

    frame_id를 주면 그 ID로 체크섬을 계산한다 (매뉴얼 예제는 ID 1이다).
    """
    message = load_database().get_message_by_name(message_name)
    code = int(signals["mks_code"])
    dlc, checksum_signal = _mks_layout(code)
    data = bytearray(message.encode({**signals, checksum_signal: 0}, scaling=False, padding=False))[:dlc]
    data[-1] = mks_checksum(message.frame_id if frame_id is None else frame_id, bytes(data[:-1]))
    return bytes(data)


def decode_mks(message_name: str, data: bytes, frame_id: Optional[int] = None) -> Dict[str, float]:
    """MKS 프레임을 풀고 체크섬을 확인한다. 질의 프레임(DLC 2)은 코드 F7만 지원한다."""
    message = load_database().get_message_by_name(message_name)
    fid = message.frame_id if frame_id is None else frame_id
    if data[-1] != mks_checksum(fid, data[:-1]):
        raise ValueError(f"MKS 체크섬 불일치: {data.hex()}")
    return dict(message.decode(bytes(data), decode_choices=False, scaling=False, allow_truncated=True))


def round_trip_failures() -> List[str]:
    """DBC의 모든 메시지를 최솟값·최댓값·중간값으로 인코딩·디코딩해 어긋난 신호를 돌려준다."""
    failures: List[str] = []
    for m in load_database().messages:
        for variant in _signal_variants(m):
            decoded = m.decode(m.encode(variant, scaling=True, strict=True), decode_choices=False)
            for name, value in variant.items():
                signal = m.get_signal_by_name(name)
                tolerance = abs(signal.scale) / 2 + 1e-9
                if name in decoded and abs(decoded[name] - value) > tolerance:
                    failures.append(f"{m.name}.{name}: {value} -> {decoded[name]}")
    return failures


def _signal_variants(message) -> List[Dict[str, float]]:
    """다중화 값마다, 신호 범위의 양 끝과 중간으로 신호 묶음을 만든다."""
    multiplexers = [s for s in message.signals if s.is_multiplexer]
    if not multiplexers:
        groups = [(None, list(message.signals))]
    else:
        ids = sorted({i for s in message.signals for i in (s.multiplexer_ids or [])})
        groups = [(i, [s for s in message.signals if s.multiplexer_ids and i in s.multiplexer_ids]) for i in ids]
    variants: List[Dict[str, float]] = []
    for mux_id, signals in groups:
        for pick in (lambda s: s.minimum, lambda s: s.maximum, lambda s: (s.minimum + s.maximum) / 2):
            values = {s.name: _snap(s, pick(s)) for s in signals}
            if mux_id is not None:
                values[multiplexers[0].name] = mux_id
            variants.append(values)
    return variants


def _snap(signal, value: float) -> float:
    """값을 신호 분해능 격자에 맞춘다."""
    steps = round((value - signal.offset) / signal.scale)
    return steps * signal.scale + signal.offset


def validate() -> Dict[str, object]:
    """DBC 검증 결과 요약. 문제가 있으면 issues에 담는다."""
    db = load_database()
    issues: List[str] = list(round_trip_failures())
    seen = {}
    for m in db.messages:
        key = (m.frame_id, m.is_extended_frame)
        if key in seen:
            issues.append(f"ID 중복: {m.name}, {seen[key]}")
        seen[key] = m.name
        if not m.is_extended_frame and m.frame_id == 0:
            issues.append(f"{m.name}: 표준 ID 0은 MKS 브로드캐스트 주소다")
    return {"messages": len(db.messages), "periodic_frames": len(traffic()), "issues": issues}


# ---------------------------------------------------------------------------
# SBC <-> MCU 링크 (hardware/can/orchard_sbc.dbc, MCU FDCAN3). 별도 물리 버스라 위 부하 합에 넣지 않는다.
# ---------------------------------------------------------------------------
SBC_DBC_PATH = DBC_PATH.parent / "orchard_sbc.dbc"


@lru_cache(maxsize=1)
def load_sbc_database():
    import cantools

    return cantools.database.load_file(str(SBC_DBC_PATH), strict=True, encoding="ascii")


def sbc_bus_load_percent() -> float:
    """SBC 링크 부하 %. 주기 메시지만, 최악 스터핑, 1 Mbit/s. 기록 덤프(MCU_LOG_*)는 최악 100 Hz로 들어 있다."""
    return _load([Traffic(m.name, m.frame_id, m.is_extended_frame, m.length, 1000.0 / m.cycle_time, "sbc")
                  for m in load_sbc_database().messages if m.cycle_time])


def e2e_crc(frame_id: int, payload: bytes) -> int:
    """SBC 링크 E2E CRC-8/SAE-J1850 (다항식 0x1D, 초깃값 0xFF, 출력 XOR 0xFF).

    [ID 하위 바이트, ID 상위 바이트] + payload (CRC 바이트를 뺀 데이터). firmware/core orc_e2e_crc 와 같다.
    """
    crc = 0xFF
    for b in bytes([frame_id & 0xFF, (frame_id >> 8) & 0xFF]) + bytes(payload):
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def report() -> str:
    lines = [f"{'프레임':32s} {'ID':>6s} {'종류':>4s} {'DLC':>3s} {'Hz':>5s} {'bit':>4s} {'부하%':>6s} 버스"]
    for t in traffic():
        kind = "확장" if t.extended else "표준"
        lines.append(f"{t.name:32s} {t.frame_id:#6x} {kind:>4s} {t.dlc:3d} {t.rate_hz:5.0f} {t.bits:4d} "
                     f"{100 * t.bits_per_s / BITRATE_BPS:6.2f} {t.bus}")
    lines.append("")
    for name, value in load_scenarios().items():
        lines.append(f"{name}: {value:.2f} %")
    lines.append(f"합격 기준: {LOAD_LIMIT_PERCENT:.0f} % 이하")
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
    print(validate())
