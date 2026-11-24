"""G4: C++ 하드웨어 인터페이스 시험이 쓰는 기준 벡터가 지금의 DBC·금지 구역 코드와 같은지.

ros/orchard_hw/test/data/*.csv 는 make_golden.py 가 cantools + hardware/can/orchard_sbc.dbc (SBC ↔ MCU 링크) 와
motion_check.keep_out 으로 만든다. DBC 나 금지 구역이 바뀌면 이 시험이 실패하므로, 다시 만들고
WSL 에서 colcon test (gtest) 를 돌린다.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "ros" / "orchard_hw" / "test" / "data"

pytest.importorskip("cantools")


def _gen():
    spec = importlib.util.spec_from_file_location("make_golden", DATA / "make_golden.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize("name", ["golden_frames.csv", "keep_out_vectors.csv"])
def test_vectors_up_to_date(name: str) -> None:
    fresh = _gen().render()[name]
    assert (DATA / name).read_text(encoding="utf-8") == fresh, f"{name} 를 make_golden.py 로 다시 만들 것"


def test_vectors_cover_all_link_messages_and_zones() -> None:
    from orchard_rover.can_bus import load_sbc_database

    rows = (DATA / "golden_frames.csv").read_text(encoding="utf-8").splitlines()[1:]
    kinds = {r.split(",")[0] for r in rows}
    assert {"sbc_hb", "op_drive", "op_arm", "log_req", "mcu_status", "mcu_snapshot", "mcu_joint", "mcu_wheel",
            "mcu_driver", "mcu_log_a", "mcu_log_b", "twist", "cdeg", "op_weed", "mcu_weeder"} <= kinds
    # orchard_sbc.dbc 의 모든 메시지 ID 가 기준 벡터에 있다 (SBC 가 쓰는 프레임 전부)
    ids = {int(r.split(",")[9], 16) for r in rows if not r.startswith(("twist", "cdeg"))}
    assert ids == {m.frame_id for m in load_sbc_database().messages}
    # SBC 는 드라이버 프레임을 만들지 않는다 (MKS 0x101·0x103~0x106, J2 CANopen, VESC 확장 ID 없음)
    assert all(r.split(",")[10] == "0" for r in rows)
    from orchard_rover.can_bus import load_database

    driver_ids = {m.frame_id for m in load_database().messages}
    assert not ids & driver_ids
    masks = [int(r.rsplit(",", 1)[1]) for r in (DATA / "keep_out_vectors.csv").read_text().splitlines()[1:]]
    assert masks.count(1) > 10 and masks.count(2) > 10 and masks.count(0) > 100
