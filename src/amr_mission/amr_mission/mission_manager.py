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
"""
Asynchronous NavigateToPose mission manager for Atlas AMR (M8.4–M8.5).

Supervises sequential waypoint patrol strictly above Nav2 using
MissionStateMachine, publishes /mission/status JSON (RELIABLE/TRANSIENT_LOCAL),
and writes flushed CSV mission reports. Never publishes to /cmd_vel or
/cmd_vel_requested.
"""

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
from typing import Dict, Optional, Tuple
import uuid

from ament_index_python.packages import get_package_share_directory
from amr_mission.mission_logic import (
    ActionResult,
    CancelReason,
    compute_estimated_pose_error,
    csv_header,
    evaluate_guard_health,
    evaluate_localization_health,
    format_csv_row,
    load_waypoints_yaml,
    MissionConfig,
    MissionCsvRow,
    MissionState,
    MissionStateMachine,
    quaternion_to_yaw,
    yaw_to_quaternion,
)
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

GUARD_DIAG_NAME = 'amr_safety/velocity_guard'


def _utc_iso_now() -> str:
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ')


def _generate_run_id() -> str:
    ts = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    return f'{ts}_{uuid.uuid4().hex[:8]}'


class MissionManagerNode(Node):
    """Thin rclpy supervisor executing validated waypoints via NavigateToPose."""

    def __init__(self, node_name: str = 'mission_manager', **kwargs):
        """Initialize parameters, publishers, subscriptions, TF2, action client, and timer."""
        super().__init__(node_name, **kwargs)

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('run_id', '')
        self.declare_parameter('report_csv_path', '')
        self.declare_parameter('server_timeout_s', 15.0)
        self.declare_parameter('goal_timeout_s', 120.0)
        self.declare_parameter('goal_wall_timeout_s', 240.0)
        self.declare_parameter('cancel_timeout_s', 10.0)
        self.declare_parameter('server_disconnect_debounce_s', 2.0)
        self.declare_parameter('max_retries', 0)
        self.declare_parameter('require_localization', True)
        self.declare_parameter('require_velocity_guard', True)
        self.declare_parameter('max_tf_age_s', 1.0)
        # AMCL publishes /amcl_pose only on /initialpose and motion >= update_min_d (0.10 m)
        # or update_min_a (0.15 rad); continuous TF freshness guards live localization.
        self.declare_parameter('max_amcl_pose_age_s', 30.0)
        self.declare_parameter('max_amcl_sigma_xy_m', 0.35)
        self.declare_parameter('max_amcl_sigma_yaw_rad', 0.35)
        self.declare_parameter('max_guard_diag_age_s', 2.0)

        wp_path = str(self.get_parameter('waypoints_file').value)
        if not wp_path:
            share = get_package_share_directory('amr_mission')
            wp_path = os.path.join(share, 'config', 'waypoints.yaml')
        self.waypoints = load_waypoints_yaml(wp_path, expected_frame_id='map')

        cfg_run_id = str(self.get_parameter('run_id').value).strip()
        self.run_id = cfg_run_id if cfg_run_id else _generate_run_id()

        csv_param = str(self.get_parameter('report_csv_path').value).strip()
        if csv_param:
            self.report_csv_path = Path(csv_param).expanduser()
        else:
            self.report_csv_path = (
                Path.home() / '.ros' / 'atlas_missions' / f'mission_{self.run_id}.csv'
            )

        cfg = MissionConfig(
            server_timeout_s=float(self.get_parameter('server_timeout_s').value),
            goal_timeout_s=float(self.get_parameter('goal_timeout_s').value),
            goal_wall_timeout_s=float(self.get_parameter('goal_wall_timeout_s').value),
            cancel_timeout_s=float(self.get_parameter('cancel_timeout_s').value),
            max_retries=int(self.get_parameter('max_retries').value),
        )
        self.fsm = MissionStateMachine(self.waypoints.stations, config=cfg)

        self._use_sim_time = bool(self.get_parameter('use_sim_time').value)
        self._require_loc = bool(self.get_parameter('require_localization').value)
        self._require_guard = bool(self.get_parameter('require_velocity_guard').value)
        self._max_tf_age_s = float(self.get_parameter('max_tf_age_s').value)
        self._max_amcl_age_s = float(self.get_parameter('max_amcl_pose_age_s').value)
        self._max_sigma_xy = float(self.get_parameter('max_amcl_sigma_xy_m').value)
        self._max_sigma_yaw = float(self.get_parameter('max_amcl_sigma_yaw_rad').value)
        self._max_guard_age_s = float(self.get_parameter('max_guard_diag_age_s').value)
        self._disconnect_debounce_s = float(
            self.get_parameter('server_disconnect_debounce_s').value
        )

        # Latest sensor/status snapshots (single-threaded executor)
        self._last_sim_s: Optional[float] = None
        self._sim_clock_advanced = False
        self._amcl_rx_wall_s: Optional[float] = None
        self._amcl_sigma_xy = float('inf')
        self._amcl_sigma_yaw = float('inf')
        self._guard_rx_wall_s: Optional[float] = None
        self._guard_state = ''
        self._guard_level = 2

        self._active_handles: Dict[int, object] = {}
        self._sigint_requested = False
        self._server_down_since_wall_s: Optional[float] = None
        self._last_dist_remaining: Optional[float] = None
        self._last_status_state: Optional[MissionState] = None
        self._last_status_reason: str = ''
        self._last_status_wall_s: float = -1e9

        # Per-attempt tracking for CSV report
        self._attempt_meta: Optional[dict] = None
        self._csv_written_attempts = set()
        self._init_csv_file()

        status_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(String, '/mission/status', status_qos)

        amcl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl_pose, amcl_qos
        )
        self._diag_sub = self.create_subscription(
            DiagnosticArray, '/diagnostics', self._on_diagnostics, 10
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        # 10 Hz steady-clock supervisor timer (keeps watchdogs live if /clock freezes)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(0.1, self._on_timer, clock=self._steady_clock)

        self.fsm.start(time.monotonic())
        self._publish_status(time.monotonic(), force=True)
        self.get_logger().info(
            f'mission_manager run_id={self.run_id} started '
            f'({self.fsm.total_waypoints} waypoints, csv={self.report_csv_path})'
        )

    def _init_csv_file(self) -> None:
        self.report_csv_path.parent.mkdir(parents=True, exist_ok=True)
        if not self.report_csv_path.exists() or self.report_csv_path.stat().st_size == 0:
            with self.report_csv_path.open('w', encoding='utf-8') as f:
                f.write(csv_header() + '\n')
                f.flush()

    def _write_csv_attempt(
        self,
        result_label: str,
        notes: str,
        xy_err: Optional[float] = None,
        yaw_err: Optional[float] = None,
    ) -> None:
        if self._attempt_meta is None:
            return
        aid = self._attempt_meta['attempt_id']
        if aid in self._csv_written_attempts:
            return
        self._csv_written_attempts.add(aid)

        end_sim_s = self._sim_now_s()
        end_wall_s = time.monotonic()
        end_wall_iso = _utc_iso_now()
        m = self._attempt_meta
        row = MissionCsvRow(
            run_id=self.run_id,
            waypoint_id=m['station'].station_id,
            waypoint_name=m['station'].name,
            attempt=m['attempt_num'],
            goal_x=m['station'].x,
            goal_y=m['station'].y,
            goal_yaw=m['station'].yaw,
            start_sim_s=m['start_sim_s'],
            end_sim_s=end_sim_s,
            start_wall_iso=m['start_wall_iso'],
            end_wall_iso=end_wall_iso,
            sim_duration_s=max(0.0, end_sim_s - m['start_sim_s']),
            wall_duration_s=max(0.0, end_wall_s - m['start_wall_s']),
            result=result_label,
            retry_count=m['retry_count'],
            estimated_final_xy_error_m=xy_err,
            estimated_final_yaw_error_rad=yaw_err,
            notes=notes,
        )
        with self.report_csv_path.open('a', encoding='utf-8') as f:
            f.write(format_csv_row(row) + '\n')
            f.flush()

    def _publish_status(self, now_wall_s: float, force: bool = False) -> None:
        st = self.fsm.state
        reason = self.fsm.reason
        changed = (st != self._last_status_state) or (reason != self._last_status_reason)
        periodic_due = (
            st == MissionState.NAVIGATING and (now_wall_s - self._last_status_wall_s) >= 1.0
        )
        if not (force or changed or periodic_due):
            return

        self._last_status_state = st
        self._last_status_reason = reason
        self._last_status_wall_s = now_wall_s

        station = self.fsm.current_station
        sim_elapsed = 0.0
        wall_elapsed = 0.0
        if self._attempt_meta is not None:
            sim_elapsed = max(0.0, self._sim_now_s() - self._attempt_meta['start_sim_s'])
            wall_elapsed = max(0.0, now_wall_s - self._attempt_meta['start_wall_s'])

        payload = {
            'run_id': self.run_id,
            'state': st.value,
            'waypoint_id': station.station_id if station is not None else '',
            'waypoint_index': self.fsm.waypoint_index,
            'total_waypoints': self.fsm.total_waypoints,
            'attempt': self.fsm.waypoint_attempt_num,
            'distance_remaining_m': (
                round(self._last_dist_remaining, 4)
                if self._last_dist_remaining is not None
                else None
            ),
            'sim_elapsed_s': round(sim_elapsed, 3),
            'wall_elapsed_s': round(wall_elapsed, 3),
            'reason': reason,
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(',', ':'))
        self._status_pub.publish(msg)

    def request_operator_stop(self) -> None:
        """Set stop flag safely (callable from OS signal handlers)."""
        self._sigint_requested = True

    def _sim_now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        cov = msg.pose.covariance
        if not all(math.isfinite(float(v)) for v in (p.x, p.y, p.z, o.x, o.y, o.z, o.w)):
            return
        cxx, cyy, cyaw = float(cov[0]), float(cov[7]), float(cov[35])
        if (not all(math.isfinite(v) for v in (cxx, cyy, cyaw)) or
                cxx < 0.0 or cyy < 0.0 or cyaw < 0.0):
            return
        self._amcl_rx_wall_s = time.monotonic()
        self._amcl_sigma_xy = math.hypot(math.sqrt(cxx), math.sqrt(cyy))
        self._amcl_sigma_yaw = math.sqrt(cyaw)

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        for st in msg.status:
            if st.name == GUARD_DIAG_NAME:
                self._guard_rx_wall_s = time.monotonic()
                lvl = st.level
                self._guard_level = (
                    int.from_bytes(lvl, 'little')
                    if isinstance(lvl, (bytes, bytearray))
                    else int(lvl)
                )
                self._guard_state = ''
                for kv in st.values:
                    if kv.key == 'state':
                        self._guard_state = kv.value
                        break

    def _check_tf_map_base(self) -> Tuple[bool, float, Optional[Tuple[float, float, float]]]:
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time()
            )
            tf_stamp_s = (
                tf_msg.header.stamp.sec + tf_msg.header.stamp.nanosec * 1e-9
            )
            age_s = max(0.0, self._sim_now_s() - tf_stamp_s) if self._use_sim_time else 0.0
            t = tf_msg.transform.translation
            r = tf_msg.transform.rotation
            yaw = quaternion_to_yaw(r.x, r.y, r.z, r.w)
            return (True, age_s, (float(t.x), float(t.y), yaw))
        except (TransformException, ValueError):
            return (False, float('inf'), None)

    def _check_guard_and_routing(self, now_wall_s: float, initial: bool) -> Tuple[bool, str]:
        if not self._require_guard:
            return (True, 'OK')
        age_s = (
            (now_wall_s - self._guard_rx_wall_s)
            if self._guard_rx_wall_s is not None
            else float('inf')
        )
        ok, reason = evaluate_guard_health(
            self._guard_state, self._guard_level, age_s, self._max_guard_age_s,
            require_idle_or_normal=initial,
        )
        if not ok:
            return (False, reason)
        cmd_pubs = [x.node_name for x in self.get_publishers_info_by_topic('/cmd_vel')]
        if cmd_pubs != ['velocity_guard']:
            return (False, f'CMD_VEL_BYPASS:{cmd_pubs}')
        req_pubs = [x.node_name for x in self.get_publishers_info_by_topic('/cmd_vel_requested')]
        if req_pubs != ['velocity_smoother']:
            return (False, f'CMD_VEL_REQUESTED_OWNER:{req_pubs}')
        return (True, 'OK')

    def _check_localization(self, now_wall_s: float) -> Tuple[bool, str]:
        if not self._require_loc:
            return (True, 'OK')
        tf_ok, tf_age_s, _ = self._check_tf_map_base()
        has_pose = self._amcl_rx_wall_s is not None
        pose_age_s = (now_wall_s - self._amcl_rx_wall_s) if has_pose else float('inf')
        return evaluate_localization_health(
            has_pose=has_pose,
            pose_age_s=pose_age_s,
            max_pose_age_s=self._max_amcl_age_s,
            sigma_xy_m=self._amcl_sigma_xy,
            max_sigma_xy_m=self._max_sigma_xy,
            sigma_yaw_rad=self._amcl_sigma_yaw,
            max_sigma_yaw_rad=self._max_sigma_yaw,
            tf_ok=tf_ok,
            tf_age_s=tf_age_s,
            max_tf_age_s=self._max_tf_age_s,
        )

    def _check_readiness(self, now_wall_s: float) -> Tuple[bool, str]:
        missing = []
        if self._use_sim_time:
            sim_s = self._sim_now_s()
            if sim_s > 0.0 and self._last_sim_s is not None and sim_s > self._last_sim_s:
                self._sim_clock_advanced = True
            self._last_sim_s = sim_s
            if not self._sim_clock_advanced:
                missing.append('CLOCK')

        if not self._action_client.server_is_ready():
            missing.append('NAV_SERVER')

        loc_ok, loc_reason = self._check_localization(now_wall_s)
        if not loc_ok:
            missing.append(loc_reason)

        guard_ok, guard_reason = self._check_guard_and_routing(now_wall_s, initial=True)
        if not guard_ok:
            missing.append(guard_reason)

        return (len(missing) == 0, ','.join(missing))

    def _on_timer(self) -> None:
        now_wall_s = time.monotonic()
        now_sim_s = self._sim_now_s()

        if self._sigint_requested and not self.fsm.is_terminal:
            self._sigint_requested = False
            if self.fsm.request_cancel(CancelReason.OPERATOR_STOP, now_wall_s):
                self._cancel_active_handle(self.fsm.active_attempt_id)
            if self.fsm.is_terminal:
                self._write_csv_attempt(self.fsm.state.value, self.fsm.reason)

        if self.fsm.state == MissionState.WAIT_FOR_SERVER:
            ready, detail = self._check_readiness(now_wall_s)
            new_st = self.fsm.on_readiness_tick(now_wall_s, ready, detail)
            if new_st == MissionState.SEND_GOAL:
                self._dispatch_current_goal(now_sim_s, now_wall_s)
            elif new_st == MissionState.FAILED:
                self.get_logger().error(f'Mission readiness failed: {self.fsm.reason}')
            self._publish_status(now_wall_s)
            return

        if self.fsm.state in (MissionState.SEND_GOAL, MissionState.NAVIGATING):
            # Debounced action-server disconnect detection
            if not self._action_client.server_is_ready():
                if self._server_down_since_wall_s is None:
                    self._server_down_since_wall_s = now_wall_s
                elif (now_wall_s - self._server_down_since_wall_s) >= self._disconnect_debounce_s:
                    self.get_logger().error('Action server disconnected during mission')
                    if self.fsm.request_cancel(CancelReason.SERVER_DISCONNECTED, now_wall_s):
                        self._cancel_active_handle(self.fsm.active_attempt_id)
                    self._publish_status(now_wall_s)
                    return
            else:
                self._server_down_since_wall_s = None

            loc_ok, loc_reason = self._check_localization(now_wall_s)
            if not loc_ok:
                self.get_logger().error(f'Localization fault during mission: {loc_reason}')
                if self.fsm.request_cancel(CancelReason.LOCALIZATION_FAULT, now_wall_s):
                    self._cancel_active_handle(self.fsm.active_attempt_id)
                self._publish_status(now_wall_s)
                return

            guard_ok, guard_reason = self._check_guard_and_routing(now_wall_s, initial=False)
            if not guard_ok:
                self.get_logger().error(f'Safety guard fault during mission: {guard_reason}')
                if self.fsm.request_cancel(CancelReason.SAFETY_FAULT, now_wall_s):
                    self._cancel_active_handle(self.fsm.active_attempt_id)
                self._publish_status(now_wall_s)
                return

        if self.fsm.state in (MissionState.NAVIGATING, MissionState.CANCELING):
            new_st, should_cancel = self.fsm.on_timer_tick(now_sim_s, now_wall_s)
            if should_cancel:
                self._cancel_active_handle(self.fsm.active_attempt_id)
            if self.fsm.is_terminal:
                self._write_csv_attempt(new_st.value, self.fsm.reason)

        self._publish_status(now_wall_s)

    def _dispatch_current_goal(self, now_sim_s: float, now_wall_s: float) -> None:
        station = self.fsm.current_station
        if station is None:
            return
        attempt_id = self.fsm.begin_send_goal(now_sim_s, now_wall_s)
        self._last_dist_remaining = None
        self._server_down_since_wall_s = None
        self._attempt_meta = {
            'attempt_id': attempt_id,
            'station': station,
            'attempt_num': self.fsm.waypoint_attempt_num,
            'retry_count': self.fsm.retries_used,
            'start_sim_s': now_sim_s,
            'start_wall_s': now_wall_s,
            'start_wall_iso': _utc_iso_now(),
        }
        qx, qy, qz, qw = yaw_to_quaternion(station.yaw)

        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.waypoints.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = station.x
        pose.pose.position.y = station.y
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal_msg.pose = pose

        self._publish_status(now_wall_s, force=True)
        self.get_logger().info(
            f'Sending goal {self.fsm.waypoint_index + 1}/{self.fsm.total_waypoints}: '
            f'{station.station_id} ({station.x:.2f}, {station.y:.2f}, {station.yaw:.2f}) '
            f'[attempt_id={attempt_id}]'
        )
        send_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=lambda fb, aid=attempt_id: self._on_feedback(aid, fb),
        )
        send_future.add_done_callback(
            lambda fut, aid=attempt_id: self._on_goal_response(aid, fut)
        )

    def _on_goal_response(self, attempt_id: int, future) -> None:
        now_wall_s = time.monotonic()
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Goal send exception (attempt {attempt_id}): {exc}')
            self.fsm.on_goal_response(attempt_id, accepted=False, now_wall_s=now_wall_s)
            self._write_csv_attempt('REJECTED', f'SEND_EXCEPTION:{exc}')
            self._publish_status(now_wall_s, force=True)
            return

        if not goal_handle.accepted:
            self.fsm.on_goal_response(attempt_id, accepted=False, now_wall_s=now_wall_s)
            self._write_csv_attempt('REJECTED', self.fsm.reason)
            self.get_logger().error(f'Goal rejected (attempt {attempt_id})')
            self._publish_status(now_wall_s, force=True)
            return

        self._active_handles[attempt_id] = goal_handle
        _, should_cancel = self.fsm.on_goal_response(
            attempt_id, accepted=True, now_wall_s=now_wall_s
        )
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda fut, aid=attempt_id: self._on_goal_result(aid, fut)
        )
        if should_cancel:
            self._cancel_active_handle(attempt_id)
        self._publish_status(now_wall_s, force=True)

    def _on_feedback(self, attempt_id: int, feedback_msg) -> None:
        if attempt_id != self.fsm.active_attempt_id:
            return
        if self.fsm.state != MissionState.NAVIGATING:
            return
        self._last_dist_remaining = float(feedback_msg.feedback.distance_remaining)

    def _on_goal_result(self, attempt_id: int, future) -> None:
        now_wall_s = time.monotonic()
        self._active_handles.pop(attempt_id, None)
        if attempt_id != self.fsm.active_attempt_id:
            return
        try:
            wrapped = future.result()
            status = int(wrapped.status)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Result exception (attempt {attempt_id}): {exc}')
            self.fsm.on_goal_result(attempt_id, ActionResult.ABORTED)
            self._write_csv_attempt('ABORTED', f'RESULT_EXCEPTION:{exc}')
            self._publish_status(now_wall_s, force=True)
            return

        if status == 4:
            result_enum = ActionResult.SUCCEEDED
        elif status == 5:
            result_enum = ActionResult.CANCELED
        else:
            result_enum = ActionResult.ABORTED

        new_st = self.fsm.on_goal_result(attempt_id, result_enum)
        if new_st == MissionState.ARRIVED:
            station = self.fsm.current_station
            xy_err, yaw_err = None, None
            tf_ok, _, tf_pose = self._check_tf_map_base()
            if tf_ok and tf_pose is not None and station is not None:
                xy_err, yaw_err = compute_estimated_pose_error(
                    tf_pose[0], tf_pose[1], tf_pose[2],
                    station.x, station.y, station.yaw,
                )
            self._write_csv_attempt('SUCCEEDED', 'OK', xy_err=xy_err, yaw_err=yaw_err)
            nxt = self.fsm.advance_after_arrival()
            if nxt == MissionState.SEND_GOAL:
                self._dispatch_current_goal(self._sim_now_s(), time.monotonic())
            elif nxt == MissionState.COMPLETED:
                self.get_logger().info('Mission COMPLETED: all waypoints reached.')
        elif new_st == MissionState.SEND_GOAL:
            self._write_csv_attempt(result_enum.value, self.fsm.reason)
            self._dispatch_current_goal(self._sim_now_s(), time.monotonic())
        else:
            self._write_csv_attempt(result_enum.value, self.fsm.reason)
            self.get_logger().warn(f'Mission terminal: {new_st.value} ({self.fsm.reason})')
        self._publish_status(now_wall_s, force=True)

    def _cancel_active_handle(self, attempt_id: int) -> None:
        handle = self._active_handles.get(attempt_id)
        if handle is None:
            return
        cancel_future = handle.cancel_goal_async()
        cancel_future.add_done_callback(
            lambda fut, aid=attempt_id: self._on_cancel_response(aid, fut)
        )

    def _on_cancel_response(self, attempt_id: int, future) -> None:
        try:
            resp = future.result()
            terminated = int(resp.return_code) == 3
        except Exception:  # noqa: BLE001
            terminated = False
        self.fsm.on_cancel_response(attempt_id, terminated, time.monotonic())


def build_parser() -> argparse.ArgumentParser:
    """Create CLI parser supporting --help alongside ROS arguments."""
    return argparse.ArgumentParser(
        prog='mission_manager',
        description='Atlas AMR sequential waypoint mission manager (NavigateToPose client).',
    )


def main(args=None) -> int:
    """Run mission_manager under SingleThreadedExecutor until terminal state."""
    raw_args = sys.argv[1:] if args is None else list(args)
    if '-h' in raw_args or '--help' in raw_args:
        build_parser().print_help()
        return 0

    rclpy.init(args=raw_args)
    node = MissionManagerNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _handle_sigint(_signum, _frame):
        node.request_operator_stop()

    prev_sigint = signal.signal(signal.SIGINT, _handle_sigint)
    exit_code = 1
    try:
        while rclpy.ok() and not node.fsm.is_terminal:
            executor.spin_once(timeout_sec=0.1)
        if node.fsm.state == MissionState.COMPLETED:
            exit_code = 0
        elif node.fsm.state == MissionState.CANCELED:
            exit_code = 2
        else:
            exit_code = 1
    finally:
        signal.signal(signal.SIGINT, prev_sigint)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
