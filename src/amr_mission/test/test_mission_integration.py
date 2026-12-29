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
"""Isolated mock NavigateToPose integration tests for M8.4–M8.5."""

import csv
import json
import threading
import time

from amr_mission.mission_logic import CSV_COLUMNS, MissionState
from amr_mission.mission_manager import GUARD_DIAG_NAME, MissionManagerNode
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class MockNavServer(Node):
    """Configurable fake NavigateToPose action server."""

    def __init__(self, mode='succeed', node_name='mock_nav_server'):
        super().__init__(node_name)
        self.mode = mode
        self.received_goals = []
        self.active_goals = 0
        self.max_concurrent = 0
        self.cancel_requests = 0
        self._server = ActionServer(
            self,
            NavigateToPose,
            '/navigate_to_pose',
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            execute_callback=self._execute_cb,
        )

    def _goal_cb(self, _goal_request):
        if self.mode == 'reject':
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle):
        self.cancel_requests += 1
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        self.active_goals += 1
        self.max_concurrent = max(self.max_concurrent, self.active_goals)
        p = goal_handle.request.pose.pose.position
        self.received_goals.append((round(p.x, 2), round(p.y, 2)))
        fb = NavigateToPose.Feedback()
        fb.distance_remaining = 0.5
        goal_handle.publish_feedback(fb)

        try:
            if self.mode == 'succeed':
                goal_handle.succeed()
                return NavigateToPose.Result()
            if self.mode == 'abort':
                goal_handle.abort()
                return NavigateToPose.Result()
            if self.mode == 'hang_cancel':
                end = time.monotonic() + 4.0
                while time.monotonic() < end:
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                        return NavigateToPose.Result()
                    time.sleep(0.02)
                goal_handle.abort()
                return NavigateToPose.Result()
            if self.mode == 'unconfirmed_cancel':
                time.sleep(2.5)
                goal_handle.abort()
                return NavigateToPose.Result()
            if self.mode == 'late_succeed':
                end = time.monotonic() + 1.5
                while time.monotonic() < end:
                    if goal_handle.is_cancel_requested:
                        time.sleep(0.05)
                        goal_handle.succeed()
                        return NavigateToPose.Result()
                    time.sleep(0.02)
                goal_handle.succeed()
                return NavigateToPose.Result()
            goal_handle.abort()
            return NavigateToPose.Result()
        finally:
            self.active_goals -= 1


class _RunningServer:
    """Runs MockNavServer in its own MultiThreadedExecutor thread."""

    def __init__(self, mode='succeed', node_name='mock_nav_server'):
        self.node = MockNavServer(mode, node_name)
        self._ex = MultiThreadedExecutor(num_threads=2)
        self._ex.add_node(self.node)
        self._thread = threading.Thread(target=self._ex.spin, daemon=True)
        self._thread.start()
        self._stopped = False

    def stop(self):
        if self._stopped:
            return
        self._stopped = True
        self._ex.shutdown(timeout_sec=1.0)
        self._thread.join(timeout=2.0)
        self._ex.remove_node(self.node)
        self.node._server.destroy()
        self.node.destroy_node()
        time.sleep(0.15)


class MockGuardAndSmoother:
    """Provides velocity_guard (/cmd_vel, /diagnostics) and velocity_smoother."""

    def __init__(self, guard_name='velocity_guard', smoother_name='velocity_smoother'):
        self.guard = Node(guard_name)
        self.smoother = Node(smoother_name)
        self.cmd_pub = self.guard.create_publisher(Twist, '/cmd_vel', 10)
        self.diag_pub = self.guard.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.req_pub = self.smoother.create_publisher(Twist, '/cmd_vel_requested', 10)

    def publish_diag(self, state='IDLE_CMD_TIMEOUT', level=DiagnosticStatus.OK):
        arr = DiagnosticArray()
        st = DiagnosticStatus()
        st.name = GUARD_DIAG_NAME
        st.level = level
        st.message = f'{state}: TEST'
        st.values = [KeyValue(key='state', value=state)]
        arr.status.append(st)
        self.diag_pub.publish(arr)

    def nodes(self):
        return (self.guard, self.smoother)

    def destroy(self, ex):
        for n in (self.guard, self.smoother):
            ex.remove_node(n)
            n.destroy_node()


def _publish_amcl_and_tf(helper_node, tf_pub, amcl_pub, sim_sec=None):
    tf = TransformStamped()
    tf.header.frame_id = 'map'
    tf.child_frame_id = 'base_link'
    if sim_sec is not None:
        sec_i = int(sim_sec)
        nsec_i = int(round((sim_sec - sec_i) * 1e9))
        tf.header.stamp.sec = sec_i
        tf.header.stamp.nanosec = nsec_i
    else:
        tf.header.stamp = helper_node.get_clock().now().to_msg()
    tf.transform.rotation.w = 1.0
    tf_pub.sendTransform(tf)

    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.pose.pose.orientation.w = 1.0
    cov = [0.0] * 36
    cov[0] = 0.01
    cov[7] = 0.01
    cov[35] = 0.01
    pose.pose.covariance = cov
    amcl_pub.publish(pose)


def _spin_until(executor, gs, amcl_fn, cond, timeout_s=5.0, diag_state='IDLE_CMD_TIMEOUT',
                diag_level=DiagnosticStatus.OK):
    end = time.monotonic() + timeout_s
    last_pub = 0.0
    while time.monotonic() < end and not cond():
        now = time.monotonic()
        if now - last_pub >= 0.06:
            if gs is not None:
                gs.publish_diag(diag_state, diag_level)
            if amcl_fn is not None:
                amcl_fn()
            last_pub = now
        executor.spin_once(timeout_sec=0.02)


@pytest.fixture
def ros_context():
    rclpy.init()
    try:
        yield
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def _make_mission_node(tmp_path, **overrides):
    csv_path = str(tmp_path / 'mission.csv')
    params = [
        Parameter('use_sim_time', Parameter.Type.BOOL, False),
        Parameter('report_csv_path', Parameter.Type.STRING, csv_path),
        Parameter('server_timeout_s', Parameter.Type.DOUBLE, 1.2),
        Parameter('goal_timeout_s', Parameter.Type.DOUBLE, 5.0),
        Parameter('goal_wall_timeout_s', Parameter.Type.DOUBLE, 5.0),
        Parameter('cancel_timeout_s', Parameter.Type.DOUBLE, 1.0),
        Parameter('server_disconnect_debounce_s', Parameter.Type.DOUBLE, 0.3),
        Parameter('require_localization', Parameter.Type.BOOL, True),
        Parameter('require_velocity_guard', Parameter.Type.BOOL, True),
    ]
    for k, v in overrides.items():
        if isinstance(v, bool):
            ptype = Parameter.Type.BOOL
        elif isinstance(v, int):
            ptype = Parameter.Type.INTEGER
        elif isinstance(v, str):
            ptype = Parameter.Type.STRING
        else:
            ptype = Parameter.Type.DOUBLE
        params.append(Parameter(k, ptype, v))
    return MissionManagerNode(parameter_overrides=params)


def _setup_amcl(node):
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    pub = node.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', qos)
    tf_pub = StaticTransformBroadcaster(node)
    return pub, tf_pub


def _read_csv_rows(path):
    with path.open('r', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def test_three_sequential_goals_status_and_csv(ros_context, tmp_path):
    srv = _RunningServer('succeed', 'srv_seq')
    gs = MockGuardAndSmoother()
    amcl_pub, tf_pub = _setup_amcl(gs.guard)
    mission = _make_mission_node(tmp_path)
    statuses = []
    status_qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    gs.guard.create_subscription(
        String, '/mission/status', lambda m: statuses.append(json.loads(m.data)), status_qos
    )

    ex = SingleThreadedExecutor()
    for n in (*gs.nodes(), mission):
        ex.add_node(n)
    try:
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: mission.fsm.is_terminal, timeout_s=6.0,
        )
        # Allow final TRANSIENT_LOCAL /mission/status callback to deliver
        _spin_until(
            ex, gs, None,
            lambda: any(s['state'] == 'COMPLETED' for s in statuses), timeout_s=1.0,
        )
        assert mission.fsm.state == MissionState.COMPLETED
        assert srv.node.max_concurrent == 1
        assert srv.node.received_goals == [(2.8, 0.0), (0.2, 2.3), (-1.0, -2.3)]
        assert any(s['state'] == 'COMPLETED' for s in statuses)
        rows = _read_csv_rows(mission.report_csv_path)
        assert len(rows) == 3
        assert tuple(rows[0].keys()) == CSV_COLUMNS
        assert all(r['result'] == 'SUCCEEDED' and r['run_id'] == mission.run_id for r in rows)
    finally:
        gs.destroy(ex)
        ex.remove_node(mission)
        mission.destroy_node()
        srv.stop()


def test_unavailable_server_and_readiness_rejections(ros_context, tmp_path):
    # Unavailable server
    gs = MockGuardAndSmoother()
    amcl_pub, tf_pub = _setup_amcl(gs.guard)
    m0 = _make_mission_node(tmp_path, server_timeout_s=0.6)
    ex0 = SingleThreadedExecutor()
    for n in (*gs.nodes(), m0):
        ex0.add_node(n)
    try:
        _spin_until(
            ex0, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: m0.fsm.is_terminal, timeout_s=2.5,
        )
        assert m0.fsm.state == MissionState.FAILED and 'NAV_SERVER' in m0.fsm.reason
    finally:
        gs.destroy(ex0)
        ex0.remove_node(m0)
        m0.destroy_node()

    # Wrong /cmd_vel_requested owner (not velocity_smoother)
    srv = _RunningServer('succeed', 'srv_owner')
    gs_bad = MockGuardAndSmoother('velocity_guard', 'rogue_teleop')
    amcl_p2, tf_p2 = _setup_amcl(gs_bad.guard)
    m1 = _make_mission_node(tmp_path, server_timeout_s=0.6)
    ex1 = SingleThreadedExecutor()
    for n in (*gs_bad.nodes(), m1):
        ex1.add_node(n)
    try:
        _spin_until(
            ex1, gs_bad, lambda: _publish_amcl_and_tf(gs_bad.guard, tf_p2, amcl_p2),
            lambda: m1.fsm.is_terminal, timeout_s=2.5,
        )
        assert m1.fsm.state == MissionState.FAILED
        assert 'CMD_VEL_REQUESTED_OWNER' in m1.fsm.reason
        assert srv.node.received_goals == []
    finally:
        gs_bad.destroy(ex1)
        ex1.remove_node(m1)
        m1.destroy_node()
        srv.stop()


@pytest.mark.parametrize('mode,expected_result', [('reject', 'REJECTED'), ('abort', 'ABORTED')])
def test_rejected_and_aborted_halt_without_next_goal(ros_context, tmp_path, mode, expected_result):
    srv = _RunningServer(mode, f'srv_{mode}')
    gs = MockGuardAndSmoother()
    amcl_pub, tf_pub = _setup_amcl(gs.guard)
    mission = _make_mission_node(tmp_path)
    ex = SingleThreadedExecutor()
    for n in (*gs.nodes(), mission):
        ex.add_node(n)
    try:
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: mission.fsm.is_terminal, timeout_s=5.0,
        )
        assert mission.fsm.state == MissionState.FAILED
        assert len(srv.node.received_goals) <= 1
        rows = _read_csv_rows(mission.report_csv_path)
        assert len(rows) == 1 and rows[0]['result'] == expected_result
    finally:
        gs.destroy(ex)
        ex.remove_node(mission)
        mission.destroy_node()
        srv.stop()


def test_timeout_confirmed_cancel_and_unconfirmed_cancel(ros_context, tmp_path):
    # Confirmed cancel on wall timeout
    s1 = _RunningServer('hang_cancel', 'srv_hang')
    gs1 = MockGuardAndSmoother()
    a1, t1 = _setup_amcl(gs1.guard)
    m1 = _make_mission_node(tmp_path, goal_wall_timeout_s=0.4, cancel_timeout_s=1.5)
    ex1 = SingleThreadedExecutor()
    for n in (*gs1.nodes(), m1):
        ex1.add_node(n)
    try:
        _spin_until(
            ex1, gs1, lambda: _publish_amcl_and_tf(gs1.guard, t1, a1),
            lambda: m1.fsm.is_terminal, timeout_s=4.0,
        )
        assert m1.fsm.state == MissionState.FAILED
        assert s1.node.cancel_requests >= 1
        assert len(s1.node.received_goals) == 1
    finally:
        gs1.destroy(ex1)
        ex1.remove_node(m1)
        m1.destroy_node()
        s1.stop()

    # Unconfirmed cancel -> CANCEL_UNCONFIRMED_TIMEOUT
    s2 = _RunningServer('unconfirmed_cancel', 'srv_unconf')
    gs2 = MockGuardAndSmoother()
    a2, t2 = _setup_amcl(gs2.guard)
    m2 = _make_mission_node(tmp_path, goal_wall_timeout_s=0.3, cancel_timeout_s=0.4)
    ex2 = SingleThreadedExecutor()
    for n in (*gs2.nodes(), m2):
        ex2.add_node(n)
    try:
        _spin_until(
            ex2, gs2, lambda: _publish_amcl_and_tf(gs2.guard, t2, a2),
            lambda: m2.fsm.is_terminal, timeout_s=4.0,
        )
        assert m2.fsm.state == MissionState.FAILED
        assert m2.fsm.reason == 'CANCEL_UNCONFIRMED_TIMEOUT'
        assert len(s2.node.received_goals) == 1
    finally:
        gs2.destroy(ex2)
        ex2.remove_node(m2)
        m2.destroy_node()
        s2.stop()


def test_late_succeeded_after_operator_stop_never_dispatches_next(ros_context, tmp_path):
    srv = _RunningServer('late_succeed', 'srv_late')
    gs = MockGuardAndSmoother()
    amcl_pub, tf_pub = _setup_amcl(gs.guard)
    mission = _make_mission_node(tmp_path)
    ex = SingleThreadedExecutor()
    for n in (*gs.nodes(), mission):
        ex.add_node(n)
    try:
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: mission.fsm.state == MissionState.NAVIGATING, timeout_s=3.0,
        )
        mission.request_operator_stop()
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: mission.fsm.is_terminal, timeout_s=4.0,
        )
        assert mission.fsm.state == MissionState.CANCELED
        assert len(srv.node.received_goals) == 1
    finally:
        gs.destroy(ex)
        ex.remove_node(mission)
        mission.destroy_node()
        srv.stop()


def test_guard_fault_and_loc_loss_during_nav(ros_context, tmp_path):
    # Guard fault during navigation
    s1 = _RunningServer('hang_cancel', 'srv_gf')
    gs1 = MockGuardAndSmoother()
    a1, t1 = _setup_amcl(gs1.guard)
    m1 = _make_mission_node(tmp_path)
    ex1 = SingleThreadedExecutor()
    for n in (*gs1.nodes(), m1):
        ex1.add_node(n)
    try:
        _spin_until(
            ex1, gs1, lambda: _publish_amcl_and_tf(gs1.guard, t1, a1),
            lambda: m1.fsm.state == MissionState.NAVIGATING, timeout_s=3.0,
        )
        _spin_until(
            ex1, gs1, lambda: _publish_amcl_and_tf(gs1.guard, t1, a1),
            lambda: m1.fsm.is_terminal, timeout_s=3.0,
            diag_state='FAULT', diag_level=DiagnosticStatus.ERROR,
        )
        assert m1.fsm.state == MissionState.FAILED
        assert 'SAFETY_FAULT' in m1.fsm.reason
        assert len(s1.node.received_goals) == 1
    finally:
        gs1.destroy(ex1)
        ex1.remove_node(m1)
        m1.destroy_node()
        s1.stop()

    # Localization loss during navigation (stale AMCL pose)
    s2 = _RunningServer('hang_cancel', 'srv_ll')
    gs2 = MockGuardAndSmoother()
    a2, t2 = _setup_amcl(gs2.guard)
    m2 = _make_mission_node(tmp_path, max_amcl_pose_age_s=0.3)
    ex2 = SingleThreadedExecutor()
    for n in (*gs2.nodes(), m2):
        ex2.add_node(n)
    try:
        _spin_until(
            ex2, gs2, lambda: _publish_amcl_and_tf(gs2.guard, t2, a2),
            lambda: m2.fsm.state == MissionState.NAVIGATING, timeout_s=3.0,
        )
        # Stop publishing AMCL pose
        _spin_until(ex2, gs2, None, lambda: m2.fsm.is_terminal, timeout_s=3.0)
        assert m2.fsm.state == MissionState.FAILED
        assert 'LOCALIZATION_FAULT' in m2.fsm.reason
        assert len(s2.node.received_goals) == 1
    finally:
        gs2.destroy(ex2)
        ex2.remove_node(m2)
        m2.destroy_node()
        s2.stop()


def test_frozen_sim_clock_wall_timeout(ros_context, tmp_path):
    srv = _RunningServer('hang_cancel', 'srv_clk')
    gs = MockGuardAndSmoother()
    clk_pub = gs.guard.create_publisher(Clock, '/clock', 10)
    a1, _ = _setup_amcl(gs.guard)
    t1 = TransformBroadcaster(gs.guard)
    m = _make_mission_node(
        tmp_path, use_sim_time=True, goal_timeout_s=120.0, goal_wall_timeout_s=0.4
    )
    ex = SingleThreadedExecutor()
    for n in (*gs.nodes(), m):
        ex.add_node(n)
    try:
        # Advance /clock in 0.1 s steps and stamp TF with matching sim time
        sim_sec = [1.0]

        def pub_adv():
            t = sim_sec[0]
            c = Clock()
            c.clock.sec = int(t)
            c.clock.nanosec = int(round((t - int(t)) * 1e9))
            clk_pub.publish(c)
            _publish_amcl_and_tf(gs.guard, t1, a1, sim_sec=t)
            sim_sec[0] = round(t + 0.1, 3)

        _spin_until(ex, gs, pub_adv, lambda: m.fsm.state == MissionState.NAVIGATING, timeout_s=3.0)
        assert m.fsm.state == MissionState.NAVIGATING
        frozen_s = max(1.0, round(sim_sec[0] - 0.1, 3))
        # Freeze /clock while keeping guard and AMCL fresh
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, t1, a1, sim_sec=frozen_s),
            lambda: m.fsm.is_terminal, timeout_s=3.5,
        )
        assert m.fsm.state == MissionState.FAILED
        assert m.fsm.reason == 'GOAL_TIMEOUT_CANCELED'
        assert srv.node.cancel_requests >= 1
        assert len(srv.node.received_goals) == 1
    finally:
        gs.destroy(ex)
        ex.remove_node(m)
        m.destroy_node()
        srv.stop()


def test_server_disconnect_during_nav(ros_context, tmp_path):
    srv = _RunningServer('hang_cancel', 'srv_disc')
    gs = MockGuardAndSmoother()
    amcl_pub, tf_pub = _setup_amcl(gs.guard)
    m = _make_mission_node(
        tmp_path,
        server_disconnect_debounce_s=0.3,
        cancel_timeout_s=0.4,
    )
    ex = SingleThreadedExecutor()
    for n in (*gs.nodes(), m):
        ex.add_node(n)
    try:
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: m.fsm.state == MissionState.NAVIGATING, timeout_s=3.0,
        )
        assert len(srv.node.received_goals) == 1
        # Simulate action server disappearing mid-goal
        srv.stop()

        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: m.fsm.is_terminal, timeout_s=4.0,
        )
        assert m.fsm.state == MissionState.FAILED
        assert m.fsm.reason in ('SERVER_DISCONNECTED', 'CANCEL_UNCONFIRMED_TIMEOUT')
        rows = _read_csv_rows(m.report_csv_path)
        assert len(rows) == 1
    finally:
        gs.destroy(ex)
        ex.remove_node(m)
        m.destroy_node()
        srv.stop()


def test_late_goal_acceptance_during_shutdown(ros_context, tmp_path):
    srv = _RunningServer('hang_cancel', 'srv_late_accept')
    gs = MockGuardAndSmoother()
    amcl_pub, tf_pub = _setup_amcl(gs.guard)
    m = _make_mission_node(tmp_path, cancel_timeout_s=1.5)

    # Intercept send_goal_async so we can inject operator stop BEFORE acceptance
    real_send_goal_async = m._action_client.send_goal_async
    deferred = {}

    def delayed_send(goal_msg, feedback_callback=None):
        real_fut = real_send_goal_async(goal_msg, feedback_callback=feedback_callback)
        proxy_fut = rclpy.task.Future()
        deferred['real_fut'] = real_fut
        deferred['proxy_fut'] = proxy_fut
        return proxy_fut

    m._action_client.send_goal_async = delayed_send

    ex = SingleThreadedExecutor()
    for n in (*gs.nodes(), m):
        ex.add_node(n)
    try:
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: 'real_fut' in deferred and deferred['real_fut'].done(), timeout_s=4.0,
        )
        assert m.fsm.state == MissionState.SEND_GOAL

        # Request operator stop while goal acceptance is still pending
        m.request_operator_stop()
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: m.fsm.state == MissionState.CANCELING, timeout_s=2.0,
        )
        assert not m.fsm.is_terminal

        # Deliver late goal acceptance; manager must cancel immediately and never advance
        deferred['proxy_fut'].set_result(deferred['real_fut'].result())
        _spin_until(
            ex, gs, lambda: _publish_amcl_and_tf(gs.guard, tf_pub, amcl_pub),
            lambda: m.fsm.is_terminal, timeout_s=4.0,
        )
        assert m.fsm.state in (MissionState.CANCELED, MissionState.FAILED)
        assert srv.node.cancel_requests >= 1
        assert len(srv.node.received_goals) == 1
    finally:
        gs.destroy(ex)
        ex.remove_node(m)
        m.destroy_node()
        srv.stop()
