"""느린 CAD 시험에 `slow` 마커를 자동으로 붙인다 (WBS G13). 시험 파일은 고치지 않는다.

    빠른 시험: pytest -m "not slow"
    느린 시험: pytest -m slow

분류는 2026-11-06 `--durations` 실측 기준이다(다른 작업이 돌던 PC).
준비와 실행을 합쳐 3초 이상인 시험을 골랐다. 근거는 docs/software-architecture.md 5절.

- 파일 전체: 비싼 모듈 고정구를 공유해, 일부만 고르면 빠른 쪽도 그 비용을 낸다.
- 시험 단위: 같은 파일에 계산 시험이 섞여 있다. 매개변수 시험은 원래 이름으로 적는다.

새 시험은 기본이 빠른 쪽이다. CI는 빠른 시험을 5분에 끊고 느린 순서를 출력하므로,
오래 걸리는 시험이 생기면 여기에 추가한다.
"""

from __future__ import annotations

import pytest

SLOW_MODULES = {
    "test_motion.py",  # 전체 281초. parts 고정구 15초, 지지 경로 검사 274초
    "test_urdf.py",    # 전체 166초. pkg 고정구 23초, 순기구학 대조 각 약 47초
    "test_enclosure.py",  # 2026-11-07 F11·I2: 전체 로봇 + 서스펜션 9 자세 + 운반 자세 5 거리 계산 (수 분)
}

SLOW_TESTS = {
    "test_autonomy.py": {                                   # 2026-11-24 닫힌 고리 시뮬레이션 (임무 하나 약 20초)
        "test_closed_loop_mission_completes",
        "test_closed_loop_lidar_dropout_and_missing_trees",
    },
    "test_rocker_bogie.py": {
        "test_frame_members_are_profiles_without_overlap",  # 58초
        "test_assembly_builds_at_pose",                     # 10초
        "test_bearing_holders_seat_and_stack",              # 5.7초
        "test_idler_axle_stack_is_retained",                # 4.8초
        "test_frame_slots_under_pivot_holder_bolts",        # 3.3초
        "test_inner_fork_and_standoffs_in_assembly",        # 13초
        "test_stopper_clears_rocker_through_travel",        # 8.6초
        "test_pivot_stopper_fits_around_holder",            # 4.3초
        "test_bogie_stop_pin_in_slot_and_drive_units_clear",  # 4 자세 조립
    },
    "test_shoulder_joint.py": {
        "test_full_robot_integration",                         # 19초
        "test_bracket_replaces_j2_adapter_and_spring_anchors", # 17초
        "test_rails_clear_ring_housings",                      # 13초
        "test_arm_mating_faces_flush",                         # 12초
        "test_arm_assembly_axes",                              # 12초
        "test_arm_excludes_joint_placeholders",                # 11초
        "test_disc_is_valid_solid",                            # 5.2초
        "test_d4_zero_interference",                           # 관절별 약 9초
    },
    "test_mass_budget.py": {"test_cad_masses_match_current_geometry"},  # 11초
    "test_drive_unit.py": {"test_envelope_model_matches_cad"},          # CAD 거리 3 자세
    "test_tip_speed.py": {"test_worst_case_within_s4"},                 # 4.7초
    "test_homing.py": {"test_homing_collision_free_from_all_sampled_starts"},  # 목표별 약 10초
}


def is_slow(module: str, test_name: str) -> bool:
    return module in SLOW_MODULES or test_name in SLOW_TESTS.get(module, ())


def pytest_collection_modifyitems(items: list[pytest.Item]) -> None:
    for item in items:
        name = getattr(item, "originalname", None) or item.name
        if is_slow(item.path.name, name):
            item.add_marker(pytest.mark.slow)
