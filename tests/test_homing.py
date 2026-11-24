"""D10: 원점 복귀 절차 (homing.py) — 센서 판정, 부호 확인, 복귀 경로 충돌 없음."""

from __future__ import annotations

import numpy as np
import pytest

from orchard_rover import homing as h
from orchard_rover import plan_arm as pa


# --- H1 절대 각 ---------------------------------------------------------------
@pytest.mark.parametrize("joint, raw, sector, want, reason", [
    ("J1", 179.0, True, 179.0, "ok"),
    ("J1", -179.0, False, -179.0, "ok"),
    ("J1", -175.0, True, 185.0, "overrun"),        # 과꼬임 (+185°) 은 단회전 값만 보면 −175°
    ("J1", 175.0, False, -185.0, "overrun"),
    ("J1", 3.0, False, 3.0, "ok"),                 # 경계 근처는 표시를 보지 않는다
    ("J4", 90.0, False, None, "sector_mismatch"),
    ("J6", 10.0, None, None, "sector_missing"),
    ("J3", 150.0, None, None, "out_of_range"),
    ("J2", -25.0, None, -25.0, "overrun"),
    ("J5", 450.0, None, 90.0, "ok"),
])
def test_resolve_angle(joint, raw, sector, want, reason):
    q, why = h.resolve_angle(joint, raw, sector)
    assert why == reason
    assert (q is None) if want is None else q == pytest.approx(want)


def test_twist_joints_have_sector_sensor_and_others_do_not():
    for s in h.SENSORS:
        assert ("홀" in s.sector) == (s.joint in h.TWIST_JOINTS)
        assert "절대" in s.output_side


# --- H3 부호·비 확인 -----------------------------------------------------------
def test_sign_ratio_check():
    j, nudge = "J2", 2.0
    good = nudge * 250 * h.MOTOR_COUNTS_PER_REV / 360.0
    assert h.sign_ratio_check(j, good, nudge) == (True, "ok")
    assert h.sign_ratio_check(j, -good, nudge)[1] == "sign"
    assert h.sign_ratio_check(j, good * 45 / 250, nudge)[1] == "ratio"     # 감속비를 J3 값으로 잘못 넣음
    assert h.sign_ratio_check(j, good, 0.1)[1] == "no_output_motion"


def test_nudge_directions_at_stow_poses():
    for goal in h.TARGETS.values():
        n = h.nudge_plan(goal)
        assert all(n[j] for j in n), n                  # 모든 관절이 적어도 한쪽으로 움직여 확인할 수 있다
    assert h.nudge_plan(h.STOW_T1)["J3"] == [h.NUDGE_DEG]   # J3 −120 은 한계라 + 쪽만


def test_repeatability_budget_within_d10():
    r = h.repeatability_budget()
    assert r["ok"] and r["linear_deg"] <= h.REPEAT_LIMIT_DEG
    assert h.OUTPUT_ENC_COUNT_DEG == pytest.approx(360 / 16384)


# --- H4 복귀 경로 ----------------------------------------------------------------
def test_stow_poses_are_valid_and_t1_to_t3_is_clear():
    for goal in h.TARGETS.values():
        assert h.pose_ok(goal)
    p = h.plan_homing(h.STOW_T1, h.STOW_T3)
    assert p.ok and h.verify(p)["violations"] == 0
    np.testing.assert_allclose(h.STOW_FW, [180, 60, -120, 0, 60, 0])   # firmware ORC_STOW_POSE_CDEG (T3)


def test_firmware_stow_pose_is_t3():
    """펌웨어 운반 자세 (SF-08, SF-05 접기 전용) 는 사양서 기본 운반 자세 T3 와 같아야 한다."""
    import re
    from pathlib import Path

    hdr = (Path(__file__).resolve().parent.parent / "firmware" / "core" / "include" / "orc_config.h").read_text(
        encoding="utf-8")
    m = re.search(r"#define ORC_STOW_POSE_CDEG\s+\{([^}]*)\}", hdr)
    np.testing.assert_allclose([int(v) / 100 for v in m.group(1).split(",")], h.STOW_T3)
    np.testing.assert_allclose(h.STOW_T3, [pa.TRANSPORT[j] for j in h.JOINTS])


@pytest.mark.parametrize("goal_name", ["T1_fold_fwd", "T3_transport"])
def test_homing_collision_free_from_all_sampled_starts(goal_name):
    c = h.coverage(h.TARGETS[goal_name], n_random=40)
    assert c["starts"] >= 70
    assert c["rate"] == 1.0, c["failures"]
    assert c["violations"] == 0


@pytest.mark.parametrize("q", [
    [126, 80, -109, -60, -68, -11],     # 정해진 순서로는 막히는 자세 (무작위 표본에서 찾음)
    [62, 52, -120, 133, -75, -115],
])
def test_rrt_fallback_when_fixed_orders_blocked(q):
    p = h.plan_homing(q)
    assert p.method == "rrt"
    v = h.verify(p)
    assert v["violations"] == 0 and v["end_err_deg"] < 1e-6


def test_start_inside_keep_out_needs_manual_recovery():
    q = pa.as_vec({"J1": 180, "J2": 45, "J3": -120, "J5": -110})      # KR 안 (motion_check 표본)
    p = h.plan_homing(q)
    assert not p.ok and p.reason.startswith("start:") and "KR" in p.reason


def test_homing_time_uses_reduced_speed():
    p = h.plan_homing(pa.NAMED_POSES["home"])
    t = h.homing_time_s(p)
    d = np.abs(h.STOW_FW - pa.NAMED_POSES["home"])
    v = np.array([h.JOINT_DRIVES[j].speed_deg_s for j in h.JOINTS]) * h.HOMING_SPEED_FRAC
    assert t >= float(np.max(d / v)) - 1e-9


def test_arrival_tolerance():
    assert h.arrived(h.STOW_FW + 0.9)
    assert not h.arrived(h.STOW_FW + np.array([0, 0, 1.2, 0, 0, 0]))
