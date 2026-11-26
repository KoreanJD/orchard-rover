"""2차 자율 주행·자율 제초 알고리즘 (ros/orchard_autonomy, docs/autonomy-plan.md). ROS 없이 돈다.

닫힌 고리 시뮬레이션 (sim.py) 은 측정이 아니다. 알고리즘이 설계 가정에서 끝까지 도는지와 지표 상한을 고정한다.
"""
from __future__ import annotations

import math
import re
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros" / "orchard_autonomy"))

from orchard_autonomy import control, guard, mission, planner, rows, sim  # noqa: E402
from orchard_autonomy.params import DEFAULT  # noqa: E402

from orchard_rover import weeder  # noqa: E402


# ---------------------------------------------------------------------------
# 파라미터가 다른 설계 값과 같은지
# ---------------------------------------------------------------------------
def test_params_match_weeder_firmware_and_controllers() -> None:
    r = DEFAULT.robot
    assert r.body_half_w * 1000 == pytest.approx(weeder.BODY_HALF_W)
    assert r.row_gap * 1000 == pytest.approx(weeder.CANOPY_HALF + weeder.P.canopy_clear)
    assert r.head_x * 1000 == pytest.approx(weeder.P.mount_x)
    assert r.head_r * 2000 == pytest.approx(weeder.P.head_d)
    assert (r.slide_min * 1000, r.slide_max * 1000) == (weeder.P.slide_min, weeder.P.slide_max)
    assert r.v_weed == pytest.approx(weeder.P.weed_speed)
    cfg_h = (ROOT / "firmware" / "core" / "include" / "orc_config.h").read_text(encoding="utf-8")
    assert int(re.search(r"ORC_SLIDE_MIN_MM\s+(\d+)", cfg_h).group(1)) == round(r.slide_min * 1000)
    assert int(re.search(r"ORC_SLIDE_MAX_MM\s+(\d+)", cfg_h).group(1)) == round(r.slide_max * 1000)
    ctl = (ROOT / "ros" / "orchard_bringup" / "config" / "controllers.yaml").read_text(encoding="utf-8")
    assert float(re.search(r"angular\.z\.max_velocity:\s*([\d.]+)", ctl).group(1)) == pytest.approx(r.w_max)
    assert float(re.search(r"linear\.x\.max_acceleration:\s*([\d.]+)", ctl).group(1)) == pytest.approx(r.a_max)
    pw = weeder.power()
    assert DEFAULT.plan.p_weed == pytest.approx(pw["weeding_w"], abs=1.0)
    assert DEFAULT.plan.p_patrol == pytest.approx(pw["patrol_w"], abs=1.0)
    # MCU 요청 번호 (hardware/can/orchard_sbc.dbc)
    dbc = (ROOT / "hardware" / "can" / "orchard_sbc.dbc").read_text(encoding="utf-8")
    vals = dict((name, int(n)) for n, name in re.findall(r'(\d+) "([A-Z_]+)"', dbc.split("VAL_ 33 request")[1]
                                                          .split(";")[0]))
    assert (vals["DRIVE"], vals["STOP"], vals["WEED"], vals["IDLE"]) == (
        mission.REQ_DRIVE, mission.REQ_STOP, mission.REQ_WEED, mission.REQ_IDLE)


# ---------------------------------------------------------------------------
# 열 찾기
# ---------------------------------------------------------------------------
def _scan(world, pose, seed=0):
    r = DEFAULT.robot
    x, y, yaw = pose
    lid = (x + math.cos(yaw) * r.lidar_x, y + math.sin(yaw) * r.lidar_x)
    return sim.to_body(sim.raycast(lid, yaw, world.objects(0), np.random.default_rng(seed)), pose)


@pytest.mark.parametrize("yaw_deg,offset", [(0.0, 0.0), (5.0, 0.10), (-8.0, -0.15)])
def test_detect_row_with_weeds_and_clutter(yaw_deg: float, offset: float) -> None:
    """키 큰 풀 덩이 (0.6 개/m, 열 선 ± 0.5 m) 와 헛점이 섞여도 열 선 옆 거리 5 cm, 방향 1.5° 안.

    풀 덩이는 로봇 쪽 것만 보이고 (먼 쪽은 줄기·풀에 가림) 선을 로봇 쪽으로 평균 약 2 cm 당긴다 (기록, 7절)."""
    c = DEFAULT.robot.center_to_row
    pose = (4.0 - c + offset, 10.0, math.pi / 2 + math.radians(yaw_deg))   # 열 1 (x = 4) 이 오른쪽
    errs = []
    for ws in range(5):
        w = sim.make_world(3, 30.0, bend=0.0, jitter=0.0, seed=ws)       # 줄기 옆 흔들림 0: 방법 오차만
        obs = rows.detect_row(_scan(w, pose, ws))
        assert obs.ok and obs.n_inliers >= 3
        errs.append((obs.line.a + (c - offset) / math.cos(math.radians(yaw_deg)),
                     math.degrees(obs.line.heading) + yaw_deg))
    e = np.array(errs)
    assert np.abs(e[:, 0]).max() < 0.05
    assert abs(e[:, 0].mean()) < 0.03
    assert np.abs(e[:, 1]).max() < 1.5


def test_detect_row_rejects_big_blobs_and_empty() -> None:
    assert not rows.detect_row(np.zeros((0, 2))).ok
    # 사람 크기 (0.5 m) 덩이 하나뿐이면 열이 아니다
    ang = np.linspace(0, 2 * np.pi, 80)
    blob = np.c_[2.0 + 0.25 * np.cos(ang), -1.5 + 0.25 * np.sin(ang)]
    assert not rows.detect_row(blob).ok


def test_rowline_moved_is_consistent() -> None:
    L = rows.RowLine(-1.5, 0.05)
    L2 = L.moved(1.0, 0.0)
    assert L2.a == pytest.approx(-1.5 + 0.05, abs=1e-9) and L2.b == pytest.approx(0.05)
    L3 = rows.RowLine(-1.5, 0.0).moved(0.0, math.radians(10))
    assert math.degrees(L3.heading) == pytest.approx(-10.0, abs=1e-6)


# ---------------------------------------------------------------------------
# 따라가기·헤드 서보
# ---------------------------------------------------------------------------
def test_pursuit_steers_toward_offset_line_and_head_servo_clamps() -> None:
    c = DEFAULT.robot.center_to_row
    assert control.pursue(rows.RowLine(-c, 0.0), 0.25) == pytest.approx(0.0, abs=1e-9)
    assert control.pursue(rows.RowLine(-c - 0.2, 0.0), 0.25) < 0      # 열이 멀다 → 오른쪽으로
    assert control.pursue(rows.RowLine(-c + 0.2, 0.0), 0.25) > 0
    line = rows.RowLine(-c, 0.0)
    s = DEFAULT.robot.slide_min
    for _ in range(50):
        s = control.head_servo(line, "A", s, 0.1)
    assert s == pytest.approx(DEFAULT.robot.row_gap, abs=1e-6)                  # A: 헤드 = 열 선
    for _ in range(50):
        s = control.head_servo(line, "B", s, 0.1)
    assert s == pytest.approx(DEFAULT.robot.row_gap - 0.35, abs=1e-6)           # B: 열 선에서 0.35 m
    far = rows.RowLine(-c - 1.0, 0.0)
    for _ in range(100):
        s = control.head_servo(far, "A", s, 0.1)
    assert s == pytest.approx(DEFAULT.robot.slide_max)                          # 행정 끝에서 멈춤
    s2 = control.head_servo(line, "A", s, 0.1)
    assert s - s2 == pytest.approx(DEFAULT.robot.slide_rate * 0.1)              # 속도 한도


# ---------------------------------------------------------------------------
# 감독
# ---------------------------------------------------------------------------
def test_stop_distance_and_field() -> None:
    assert guard.stop_distance(0.25) == pytest.approx(0.25 * 0.4 + 0.25 ** 2 / 2 + 0.3)
    assert guard.stop_distance(0.5) < 0.75
    box = guard.field_box(0.25)
    assert box[0] == DEFAULT.robot.front_x and box[3] - box[2] == pytest.approx(2 * (0.591 + 0.10))
    sup = guard.Supervisor()
    blob = np.array([[0.8, 0.0], [0.82, 0.02], [0.81, -0.03], [0.83, -0.01]])
    assert not sup.step(0.1, 0.25, blob, None, False).stop                    # 한 번은 아직 (persist 2)
    out = sup.step(0.1, 0.25, blob, None, False)
    assert out.stop and out.reason == "obstacle"
    assert not sup.resume(blob)                                                # 아직 있으면 재개 거부
    assert sup.resume(np.zeros((0, 2)))
    scattered = np.array([[0.7, 0.4], [0.9, -0.4], [1.0, 0.1]])               # 흩어진 풀잎 헛점
    for _ in range(5):
        assert not sup.step(0.1, 0.25, scattered, None, False).stop


def test_supervisor_row_lost_geofence_and_fix() -> None:
    sup = guard.Supervisor()
    for _ in range(10):
        out = sup.step(0.1, 0.25, np.zeros((0, 2)), None, need_row=True)
    assert not out.stop
    out = sup.step(0.1, 0.25, np.zeros((0, 2)), None, need_row=True)
    assert out.stop and out.reason == "row_lost"
    sup = guard.Supervisor(geofence=[(0, 0), (10, 0), (10, 10), (0, 10)])
    assert not sup.step(0.1, 0.3, np.zeros((0, 2)), None, False, pose_xy=(5, 5)).stop
    assert sup.step(0.1, 0.3, np.zeros((0, 2)), None, False, pose_xy=(11, 5)).reason == "geofence"
    sup = guard.Supervisor()
    assert sup.step(0.1, 0.3, None, None, False).reason == "lidar_lost"
    sup = guard.Supervisor()
    assert sup.step(0.1, 0.3, np.zeros((0, 2)), None, False, path_dev=0.6).reason == "path_dev"
    sup = guard.Supervisor()
    assert sup.step(0.1, 0.3, np.zeros((0, 2)), None, False, pos_err=0.3, need_fix=True).reason == "no_fix"


# ---------------------------------------------------------------------------
# 덮기 계획
# ---------------------------------------------------------------------------
def test_block_plan_covers_every_row_three_times() -> None:
    """8천 평 어림 (열 40 × 160 m): 열마다 A 1 + B 서·동 1. 4 주로 나눠 주 6 h 안, 동적 계획이 고정 배정보다 짧다."""
    o = planner.Orchard.grid(40, 160.0)
    plans = planner.plan_block(o, 4)
    cov = planner.coverage(plans, 40)
    assert all(sorted(v) == ["A", "BE", "BW"] for v in cov.values())
    for sp in plans:
        assert sp.time_h < 6.0
        assert sp.time_h < planner.naive_sector_time(o, *sp.rows)
        assert sp.swaps == 3                        # 팩 4 개 (weeder-design 1절 "주 약 5.5 h, 팩 4 개")
        for s in sp.passes():                       # 열이 늘 오른쪽: NB 는 열 서쪽, SB 는 동쪽
            if s.job.mode != "-":
                row_x = o.rows[s.job.row].south[0]
                assert (s.start[0] - row_x) == pytest.approx(-DEFAULT.robot.center_to_row if s.job.side == "W"
                                                              else DEFAULT.robot.center_to_row)
    total = sum(sp.time_h for sp in plans)
    assert 20.0 < total < 26.0                      # weeder-design 1절 어림 22 h
    assert planner.headland_needed() == pytest.approx(4.15, abs=0.01)


def test_turn_cost_kinds_and_no_edge_alleys() -> None:
    t_arc = planner.turn_cost(2.98)
    t_piv = planner.turn_cost(1.02)
    assert t_arc[2] == "arc" and t_piv[2] == "pivot"
    cfg = planner.DEFAULT.__class__(plan=planner.DEFAULT.plan.__class__(edge_alleys=False))
    o = planner.Orchard.grid(4, 50.0)
    sp = planner.plan_sector(o, 0, 4, cfg)
    cov = planner.coverage([sp], 4)
    # 바깥 통로가 없으면 첫 열 서쪽 B, 끝 열 동쪽 B 만 빠진다
    assert cov[0] and "BW" not in cov[0] and "A" in cov[0]
    assert "BE" not in cov[3] and "A" in cov[3]
    assert sorted(cov[1]) == ["A", "BE", "BW"]


def test_plan_json_roundtrip(tmp_path) -> None:
    o = planner.Orchard.grid(3, 20.0)
    sp = planner.plan_sector(o, 0, 3)
    sp2 = planner.plan_from_dict(planner.plan_to_dict(sp))
    assert [(s.kind, s.job, s.turn_kind) for s in sp.steps] == [(s.kind, s.job, s.turn_kind) for s in sp2.steps]
    ex = ROOT / "ros" / "orchard_autonomy" / "config" / "example_orchard.json"
    planner.main([str(ex), str(tmp_path)])
    assert sorted(p.name for p in tmp_path.iterdir()) == ["week1.json", "week2.json", "week3.json", "week4.json"]


def test_turn_prims_reach_next_pass() -> None:
    prims = mission.turn_prims((-1.491, 15.65), math.pi / 2, (1.491, 15.65), -math.pi / 2)
    assert [p.kind for p in prims] == ["path", "path", "path"]           # 반원
    arc = prims[1].pts
    assert np.hypot(arc[:, 0] - 0.0, arc[:, 1] - 17.15).max() == pytest.approx(1.491, abs=1e-6)
    assert arc[:, 1].min() >= 17.15 - 1e-6                                # 머리땅 쪽으로 볼록
    prims = mission.turn_prims((1.491, -0.65), -math.pi / 2, (2.509, -0.65), math.pi / 2)
    assert [p.kind for p in prims] == ["path", "pivot", "path", "pivot", "path"]


# ---------------------------------------------------------------------------
# 닫힌 고리 (느림)
# ---------------------------------------------------------------------------
@pytest.fixture(scope="module")
def small_run():
    return sim.run_small(2, 15.0, seed=1)


def test_closed_loop_mission_completes(small_run) -> None:
    """열 2 개 × 15 m, 결주 8 %, 휜 열 0.1 m, 풀 덩이, 오도메트리 흐름, 수관 아래 RTK float."""
    res, plan, world = small_run
    assert res.done, res.log[-5:]
    assert res.holds == 0
    assert res.lat_rms < 0.05 and max(map(abs, res.lat_err)) < 0.15     # 차체 옆면 → 열 선 0.9 m
    assert res.head_rms < 0.06                                            # B 헤드 ↔ 띠 가운데 (반폭 0.175)
    assert res.min_body_clear > 0.3                                       # 차체는 줄기에 안 닿음
    assert res.min_head_clear > 0.0                                       # 헤드는 비킴으로 안 닿음
    assert res.coverage["BW"] > 0.9 and res.coverage["BE"] > 0.9
    assert res.coverage["A"] > 0.5                                        # 비킴·되돌림 몫 (autonomy-plan 7절)
    assert res.time_s < plan.time_h * 3600 * 1.4


def test_closed_loop_person_in_path_stops_and_holds() -> None:
    """열 안 길 위에 사람 (반경 0.2 m) 이 3 m 앞에 나타남 → 닿기 전에 서고, 재개 전에는 움직이지 않는다."""
    w = sim.make_world(2, 15.0, seed=1)
    plan = planner.plan_sector(w.orchard, 0, 2)
    s0 = plan.steps[0]
    w.persons.append((s0.start[0], 8.0, 0.2, 20.0))      # 20 s 에 로봇 (y ≈ 4) 앞 약 4 m
    res = sim.Sim(w, plan, seed=1, resume_after=None).run(t_max=80.0)
    assert res.stops and res.stops[0][1] == "obstacle"
    assert res.min_person_gap > 0.1
    assert all(st == "HOLD" for *_, st in res.path[-100:])


def test_closed_loop_lidar_dropout_and_missing_trees() -> None:
    """라이다 1 s 끊김 → lidar_lost 정지. 연속 결주 2 그루 (빈 4.5 m) 는 열 끝으로 착각하지 않는다."""
    res, _, _ = sim.run_small(1, 15.0, seed=2, lidar_drop=(30.0, 31.0), resume_after=3.0)
    assert any(r == "lidar_lost" for _, r, _ in res.stops)
    assert res.done
    res, _, _ = sim.run_small(1, 15.0, seed=3, missing=((0, 4), (0, 5)), p_miss=0.0)
    assert res.done and res.holds == 0
    assert res.coverage["BW"] > 0.9


# ---------------------------------------------------------------------------
# 3D 라이다 (lidar3d): Mid-360 시야·장착 자세 (2026-11-24 Isaac Sim 점검, autonomy-plan 9절)
# ---------------------------------------------------------------------------
def test_upright_mid360_cannot_see_trunk_band_near_robot_inverted_can() -> None:
    from orchard_autonomy import lidar3d as L
    lat = DEFAULT.robot.center_to_row
    up_hi, up_lo = L.visible_band(L.UPRIGHT, 0.60, lat), L.visible_band(L.UPRIGHT, 0.42, lat)
    assert up_hi[0] > 1.8 and up_lo[0] > 3.5          # 바로 달면 띠 위 끝 1.9 m, 기둥 판정 3.6 m 안쪽은 못 본다
    for z in (0.25, 0.42, 0.60):
        assert L.visible_band(L.INVERTED, z, lat)[0] == 0.0
    m = L.Mount.from_cfg(DEFAULT)
    assert m.roll == pytest.approx(math.pi) and (m.x, m.z) == (DEFAULT.robot.lidar_x, DEFAULT.robot.lidar_z)


def _one_trunk_scan(mount, terrain=None, pose=None):
    from orchard_autonomy import lidar3d as L
    rng = np.random.default_rng(0)
    terrain = terrain or L.Terrain()
    pose = pose or L.Pose6(0, 0, 0, 0, 0, 0)
    objs = np.array([[3.0, -1.49, 0.08, 3.0]])
    return L.bands(L.scan(pose, mount, terrain, objs, rng, n=40000), mount)


def test_inverted_scan_gives_trunk_column_and_ground_stays_out_of_band() -> None:
    from orchard_autonomy import lidar3d as L
    trunk, obst = _one_trunk_scan(L.INVERTED)
    near = trunk[np.hypot(trunk[:, 0] - 3.0, trunk[:, 1] + 1.49) < 0.2]
    assert len(near) > 20 and np.ptp(near[:, 2]) > 0.3              # 띠 전체 높이에 걸쳐 보인다
    assert len(trunk) - len(near) < 5                                 # 평지 지면은 띠 (0.25 m 위) 에 안 들어온다
    c, _ = rows.trunk_candidates(trunk, DEFAULT, origin=(DEFAULT.robot.lidar_x, 0.0))
    assert len(c) == 1 and abs(c[0, 1] + 1.49) < 0.06
    trunk_up, _ = _one_trunk_scan(L.UPRIGHT)
    cu, _ = rows.trunk_candidates(trunk_up, DEFAULT, origin=(DEFAULT.robot.lidar_x, 0.0))
    assert len(cu) == 0                                               # 3 m 앞 줄기를 기둥으로 못 본다


def test_self_points_are_filtered() -> None:
    from orchard_autonomy import lidar3d as L
    r = DEFAULT.robot
    p = np.array([[0.45, 0.53, 0.2], [0.0, -0.53, 0.3], [r.head_x, -(r.body_half_w + 0.6), 0.25],
                  [3.0, -1.49, 0.4], [r.head_x, -1.49, 0.55]])
    keep = L.not_self(p, DEFAULT)
    assert keep.tolist() == [False, False, False, True, True]


def test_sloped_bumpy_ground_pose_follows_terrain() -> None:
    from orchard_autonomy import lidar3d as L
    from orchard_autonomy.sim3d import ground_pose
    t = L.Terrain(slope_y=math.tan(math.radians(8)))
    p = ground_pose(t, 0.0, 5.0, math.pi / 2)                          # 오르막을 향한다 → 머리 듦 (숙임 음수)
    assert p.pitch == pytest.approx(-math.radians(8), abs=1e-3) and abs(p.roll) < 1e-6
    p = ground_pose(t, 0.0, 5.0, 0.0)                                  # 가로로 서면 왼쪽 (+y) 이 높다 → 롤 양수
    assert p.roll == pytest.approx(math.radians(8), abs=1e-3)


def test_yaw_governor_boosts_turn_and_slows_when_plant_understeers() -> None:
    """스키드 조향이 지령 ω 의 15 % 만 돌 때: ω 지령을 한도까지 올리고, 그래도 모자라면 v 를 줄인다."""
    gov = control.YawGovernor(DEFAULT)
    w_true, dt = 0.0, 0.1
    for _ in range(60):
        v, w = gov.step(0.30, 0.25, w_true, dt)
        w_true = 0.15 * w if v > 0.1 else 0.6 * w            # 빨리 갈수록 덜 돈다 (Isaac 0.3 m/s 13 %, 제자리 70 %)
    assert w == pytest.approx(DEFAULT.robot.w_max)
    assert v < 0.30 * 0.6
    gov2 = control.YawGovernor(DEFAULT)
    for _ in range(30):
        v2, w2 = gov2.step(0.25, 0.10, 0.10, dt)              # 잘 돌면 손대지 않는다
    assert v2 == pytest.approx(0.25) and w2 == pytest.approx(0.10, abs=0.01)
    assert gov2.step(0.0, 0.0, 0.0, dt) == (0.0, 0.0)


def test_ground_segmentation_ignores_hump_but_keeps_obstacle_on_it() -> None:
    from orchard_autonomy import lidar3d as L
    rng = np.random.default_rng(0)
    xs, ys = rng.uniform(0.7, 2.0, 3000), rng.uniform(-0.6, 0.6, 3000)
    ground = np.c_[xs, ys, 0.15 * (xs > 1.0)]                         # 1 m 앞부터 15 cm 둔덕 (접지면 기준)
    leg = np.c_[np.full(60, 1.5), rng.uniform(-0.05, 0.05, 60), rng.uniform(0.15, 0.85, 60)]   # 둔덕 위 사람 다리
    h = L.above_ground(np.vstack([ground, leg]), DEFAULT)
    assert np.abs(h[:3000, 2]).max() < 0.02                           # 땅은 높이 0
    assert (h[3000:, 2] > DEFAULT.guard.obstacle_z[0]).sum() > 40     # 다리는 장애물 띠에 남는다
    lonely = L.above_ground(np.array([[3.0, 0.0, 0.5], [3.1, 0.0, 0.7]]), DEFAULT)
    assert lonely[:, 2].tolist() == [0.5, 0.7]                        # 땅이 안 보이는 칸은 접지면 기준 그대로


def test_recover_prims_replans_turn_from_current_pose() -> None:
    """회전 중 0.5 m 넘게 밀려 선 뒤 재개: 지금 자리에서 들어가는 점까지 다시 짠 길 (옛 길을 고집하면 곧바로 다시 선다)."""
    start, ys = (2.51, -0.65), math.pi / 2
    prims = mission.recover_prims((1.0, -3.5, -0.07), start, ys, DEFAULT)
    kinds = [p.kind for p in prims]
    assert kinds == ["pivot", "path", "pivot", "path"]
    assert prims[1].pts[0] == pytest.approx([1.0, -3.5]) and prims[1].pts[-1] == pytest.approx([2.51, -0.65 - DEFAULT.plan.exit_len])
    assert prims[2].yaw == pytest.approx(ys) and prims[-1].pts[-1] == pytest.approx(start)


def test_recover_prims_near_entry_goes_straight_to_pass_start() -> None:
    start, ys = (5.491, 20.65), -math.pi / 2
    prims = mission.recover_prims((4.8, 22.3, -1.9), start, ys, DEFAULT)
    assert [p.kind for p in prims] == ["pivot", "path"]
    assert prims[0].yaw == pytest.approx(ys) and prims[1].pts[-1] == pytest.approx(start)
