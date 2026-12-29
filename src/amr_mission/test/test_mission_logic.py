# Copyright 2026 Yash Surve
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Comprehensive pure-Python pytest unit suite for M8.3 mission_logic."""

import math

from amr_mission.mission_logic import (
    ActionResult,
    CancelReason,
    compute_estimated_pose_error,
    CSV_COLUMNS,
    csv_header,
    evaluate_guard_health,
    evaluate_localization_health,
    format_csv_row,
    MissionConfig,
    MissionCsvRow,
    MissionState,
    MissionStateMachine,
    quaternion_to_yaw,
    Station,
    wrap_angle,
    yaw_to_quaternion,
)
import pytest


def _three_stations():
    return [
        Station('station_a', 'Bay A', 2.8, 0.0, 0.0),
        Station('station_b', 'Bay B', 0.2, 2.3, 3.14),
        Station('station_c', 'Bay C', -1.0, -2.3, 0.0),
    ]


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2.0, -math.pi / 2.0, math.pi, 3.0 * math.pi])
def test_yaw_quaternion_roundtrip_and_unit_norm(yaw):
    qx, qy, qz, qw = yaw_to_quaternion(yaw)
    assert qx == 0.0 and qy == 0.0
    assert abs(qz * qz + qw * qw - 1.0) < 1e-12
    assert abs(wrap_angle(quaternion_to_yaw(qx, qy, qz, qw) - wrap_angle(yaw))) < 1e-9


def test_invalid_yaw_and_quaternion_rejected():
    for bad in (float('nan'), float('inf'), float('-inf'), True):
        with pytest.raises(ValueError):
            yaw_to_quaternion(bad)
    with pytest.raises(ValueError):
        quaternion_to_yaw(0.0, 0.0, 0.0, 0.0)


def test_estimated_pose_error_wrapping():
    xy, dyaw = compute_estimated_pose_error(1.0, 2.0, math.pi - 0.05, 1.3, 2.4, -math.pi + 0.05)
    assert abs(xy - 0.5) < 1e-9
    assert abs(dyaw - 0.1) < 1e-9


def test_readiness_health_accepts_idle_guard_and_checks_localization():
    assert evaluate_guard_health('IDLE_CMD_TIMEOUT', 0, 0.2, 2.0, True) == (True, 'OK')
    assert evaluate_guard_health('NORMAL', 0, 0.1, 2.0, True) == (True, 'OK')
    assert not evaluate_guard_health('FAULT', 2, 0.1, 2.0, True)[0]
    assert not evaluate_guard_health('IDLE_CMD_TIMEOUT', 0, 3.0, 2.0, True)[0]

    assert evaluate_localization_health(True, 0.2, 1.0, 0.08, 0.35, 0.05, 0.35, True, 0.1, 1.0)[0]
    assert not evaluate_localization_health(
        True, 2.0, 1.0, 0.08, 0.35, 0.05, 0.35, True, 0.1, 1.0)[0]
    assert not evaluate_localization_health(
        True, 0.2, 1.0, 0.50, 0.35, 0.05, 0.35, True, 0.1, 1.0)[0]
    assert not evaluate_localization_health(
        True, 0.2, 1.0, 0.08, 0.35, 0.05, 0.35, False, 0.1, 1.0)[0]


def test_nominal_three_station_progression():
    fsm = MissionStateMachine(_three_stations())
    fsm.start(0.0)
    assert fsm.on_readiness_tick(1.0, True) == MissionState.SEND_GOAL

    seen_attempts = set()
    for idx in range(3):
        aid = fsm.begin_send_goal(10.0 * idx, 10.0 * idx)
        assert aid not in seen_attempts
        seen_attempts.add(aid)
        st, cancel = fsm.on_goal_response(aid, True, 10.0 * idx + 0.1)
        assert st == MissionState.NAVIGATING and not cancel
        # Stale attempt callback must be ignored
        assert fsm.on_goal_result(aid - 1, ActionResult.ABORTED) == MissionState.NAVIGATING
        assert fsm.on_goal_result(aid, ActionResult.SUCCEEDED) == MissionState.ARRIVED
        nxt = fsm.advance_after_arrival()
        assert nxt == (MissionState.COMPLETED if idx == 2 else MissionState.SEND_GOAL)
    assert fsm.is_terminal


def test_readiness_timeout_fails_without_goal():
    fsm = MissionStateMachine(_three_stations(), MissionConfig(server_timeout_s=5.0))
    fsm.start(0.0)
    assert fsm.on_readiness_tick(4.9, False, 'AMCL') == MissionState.WAIT_FOR_SERVER
    assert fsm.on_readiness_tick(5.0, False, 'AMCL') == MissionState.FAILED
    assert 'READINESS_TIMEOUT:AMCL' in fsm.reason


def test_dual_clock_timeouts_and_retry_limits():
    # max_retries=0: timeout -> cancel -> FAILED
    fsm0 = MissionStateMachine(
        _three_stations(),
        MissionConfig(goal_timeout_s=10.0, goal_wall_timeout_s=20.0, max_retries=0),
    )
    fsm0.start(0.0)
    fsm0.on_readiness_tick(0.5, True)
    aid = fsm0.begin_send_goal(1.0, 1.0)
    fsm0.on_goal_response(aid, True, 1.1)
    st, need_cancel = fsm0.on_timer_tick(11.0, 5.0)
    assert st == MissionState.CANCELING and need_cancel
    assert fsm0.on_goal_result(aid, ActionResult.CANCELED) == MissionState.FAILED

    # max_retries=1: abort retries once, second abort fails; wall timeout also triggers cancel
    fsm1 = MissionStateMachine(
        _three_stations(),
        MissionConfig(goal_timeout_s=120.0, goal_wall_timeout_s=15.0, max_retries=1),
    )
    fsm1.start(0.0)
    fsm1.on_readiness_tick(0.5, True)
    a1 = fsm1.begin_send_goal(0.0, 0.0)
    fsm1.on_goal_response(a1, True, 0.1)
    assert fsm1.on_goal_result(a1, ActionResult.ABORTED) == MissionState.SEND_GOAL
    assert fsm1.retries_used == 1
    a2 = fsm1.begin_send_goal(1.0, 1.0)
    fsm1.on_goal_response(a2, True, 1.1)
    st2, need_cancel2 = fsm1.on_timer_tick(5.0, 17.0)
    assert st2 == MissionState.CANCELING and need_cancel2
    assert fsm1.on_goal_result(a2, ActionResult.CANCELED) == MissionState.FAILED


def test_late_succeeded_after_operator_stop_or_safety_fault_never_dispatches():
    # Operator stop
    fsm_op = MissionStateMachine(_three_stations(), MissionConfig(max_retries=1))
    fsm_op.start(0.0)
    fsm_op.on_readiness_tick(0.2, True)
    aid = fsm_op.begin_send_goal(0.0, 0.0)
    fsm_op.on_goal_response(aid, True, 0.3)
    assert fsm_op.request_cancel(CancelReason.OPERATOR_STOP, 2.0)
    assert fsm_op.on_goal_result(aid, ActionResult.SUCCEEDED) == MissionState.CANCELED
    assert fsm_op.is_terminal and fsm_op.waypoint_index == 0

    # Safety fault
    fsm_sf = MissionStateMachine(_three_stations(), MissionConfig(max_retries=1))
    fsm_sf.start(0.0)
    fsm_sf.on_readiness_tick(0.2, True)
    aid2 = fsm_sf.begin_send_goal(0.0, 0.0)
    fsm_sf.on_goal_response(aid2, True, 0.3)
    assert fsm_sf.request_cancel(CancelReason.SAFETY_FAULT, 2.0)
    assert fsm_sf.on_goal_result(aid2, ActionResult.SUCCEEDED) == MissionState.FAILED
    assert fsm_sf.is_terminal and 'LATE_SUCCEEDED' in fsm_sf.reason


def test_pending_goal_acceptance_cancel_and_unconfirmed_cancel():
    # Shutdown before goal_response arrives -> late acceptance triggers defensive cancel
    fsm = MissionStateMachine(_three_stations(), MissionConfig(cancel_timeout_s=5.0))
    fsm.start(0.0)
    fsm.on_readiness_tick(0.2, True)
    aid = fsm.begin_send_goal(0.0, 0.0)
    assert not fsm.request_cancel(CancelReason.OPERATOR_STOP, 0.5)
    assert fsm.state == MissionState.CANCELING
    st, should_cancel = fsm.on_goal_response(aid, True, 0.7)
    assert st == MissionState.CANCELING and should_cancel
    assert fsm.on_timer_tick(6.0, 6.0)[0] == MissionState.FAILED
    assert fsm.reason == 'CANCEL_UNCONFIRMED_TIMEOUT'

    # Rejected goal never retries even with max_retries=1
    fsm_r = MissionStateMachine(_three_stations(), MissionConfig(max_retries=1))
    fsm_r.start(0.0)
    fsm_r.on_readiness_tick(0.2, True)
    a_r = fsm_r.begin_send_goal(0.0, 0.0)
    assert fsm_r.on_goal_response(a_r, False, 0.3) == (MissionState.FAILED, False)


def test_csv_header_and_row_formatting():
    assert csv_header().split(',') == list(CSV_COLUMNS)
    row = MissionCsvRow(
        run_id='r1', waypoint_id='station_a', waypoint_name='Bay A',
        attempt=1, goal_x=2.8, goal_y=0.0, goal_yaw=0.0,
        start_sim_s=1.0, end_sim_s=12.5,
        start_wall_iso='2026-12-29T14:00:00Z', end_wall_iso='2026-12-29T14:00:18Z',
        sim_duration_s=11.5, wall_duration_s=18.0,
        result='SUCCEEDED', retry_count=0,
        estimated_final_xy_error_m=0.12345,
        estimated_final_yaw_error_rad=0.05432,
        notes='ok',
    )
    fields = format_csv_row(row).split(',')
    assert len(fields) == len(CSV_COLUMNS)
    assert fields[13] == 'SUCCEEDED' and fields[15] == '0.12345'

    row_none = MissionCsvRow(
        **{**row.__dict__, 'result': 'FAILED', 'estimated_final_xy_error_m': None,
           'estimated_final_yaw_error_rad': None}
    )
    assert format_csv_row(row_none).split(',')[15:17] == ['', '']
    with pytest.raises(ValueError):
        format_csv_row(MissionCsvRow(**{**row.__dict__, 'sim_duration_s': float('nan')}))
