#!/usr/bin/env python3
"""M9.2 automated live bringup integration, readiness, TF, safety, and restart suite."""

import csv
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

ROOT = Path('/home/yash_surve/amr_ws')
OUT = ROOT / 'docs' / 'results'
GUARD_YAML = ROOT / 'src' / 'amr_safety' / 'config' / 'guard.yaml'
ALIGN = json.loads((OUT / 'm5_map_world_alignment.json').read_text())['world_to_map']
TX, TY, THETA = ALIGN['tx_m'], ALIGN['ty_m'], ALIGN['yaw_rad']

STATIONS = {
    'station_a': (2.80, 0.00, 0.00),
    'station_b': (0.20, 2.30, 3.14),
    'station_c': (-1.00, -2.30, 0.00),
}
NAV_MANAGED = [
    'map_server', 'amcl', 'controller_server', 'planner_server',
    'behavior_server', 'bt_navigator', 'velocity_smoother',
]
XY_TOL = 0.25
YAW_TOL = 0.25


def stamp_sec(s):
    return s.sec + s.nanosec * 1e-9


def q_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def world_to_map(x, y, yaw):
    xm = TX + math.cos(THETA) * x - math.sin(THETA) * y
    ym = TY + math.sin(THETA) * x + math.cos(THETA) * y
    return xm, ym, wrap(yaw + THETA)


def pgrep_atlas():
    res = subprocess.run(
        [
            'pgrep', '-af',
            'gz sim|parameter_bridge|robot_state_publisher|joint_state_publisher|'
            'map_server|amcl|slam_toolbox|planner_server|controller_server|'
            'behavior_server|bt_navigator|velocity_smoother|velocity_guard|'
            'lifecycle_manager|mission_manager|rviz2',
        ],
        capture_output=True,
        text=True,
    )
    return [
        line for line in res.stdout.splitlines()
        if 'pgrep' not in line and Path(__file__).name not in line
    ]


def stop_proc(p, timeout_s=15.0):
    t0 = time.monotonic()
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            rc = p.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            rc = p.wait(timeout=5.0)
    else:
        rc = p.returncode
    return rc, round(time.monotonic() - t0, 3)


def get_param(node, target_node, param_name, timeout_s=2.0):
    cli = node.create_client(GetParameters, f'/{target_node}/get_parameters')
    try:
        if not cli.wait_for_service(timeout_sec=timeout_s):
            return None
        req = GetParameters.Request()
        req.names = [param_name]
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
        if not fut.done() or not fut.result() or not fut.result().values:
            return None
        val = fut.result().values[0]
        if val.type == 1:
            return bool(val.bool_value)
        if val.type == 2:
            return int(val.integer_value)
        if val.type == 3:
            return float(val.double_value)
        if val.type == 4:
            return str(val.string_value)
        return f'type={val.type}'
    finally:
        node.destroy_client(cli)


def get_lifecycle(node, target_node, timeout_s=2.0):
    cli = node.create_client(GetState, f'/{target_node}/get_state')
    try:
        if not cli.wait_for_service(timeout_sec=timeout_s):
            return 'unavailable'
        fut = cli.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
        if fut.done() and fut.result():
            s = fut.result().current_state
            return f'{s.label} [{s.id}]'
        return 'timeout'
    finally:
        node.destroy_client(cli)


def run_mode_cycle(mode, cycle, domain_id, extra_args=None, check_guard_diag_hz=None):
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['GZ_PARTITION'] = f'atlas_m92_{mode}_c{cycle}_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)

    log_path = Path(f'/tmp/m92_{mode}_c{cycle}.log')
    cmd = [
        'ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
        f'mode:={mode}', 'gui:=false', 'rviz:=false',
    ] + (extra_args or [])

    rec = {
        'mode': mode,
        'cycle': cycle,
        'domain_id': domain_id,
        'nodes': [],
        'expected_ok': False,
        'forbidden_ok': False,
        'cmd_vel_pub_samples': [],
        'cmd_vel_req_pub_samples': [],
        'cmd_vel_max_abs_idle': 0.0,
        'clock_advanced': None,
        'use_sim_time': {},
        'tf_checks': {},
        'tf_publishers': [],
        'lifecycle': {},
        'guard_diag_hz_param': None,
        'guard_shutdown_zero_logged': None,
        'shutdown_rc': None,
        'shutdown_wall_s': None,
        'survivors': [],
    }

    with log_path.open('w') as f:
        proc = subprocess.Popen(
            cmd, env=env, stdout=f, stderr=subprocess.STDOUT,
            text=True, start_new_session=True,
        )
        rclpy.init()
        node = rclpy.create_node(f'm92_obs_{mode}_{cycle}')
        try:
            st = {
                'clk_first': None, 'clk_last': None,
                'max_vx': 0.0, 'max_wz': 0.0,
                'map_odom_seen': False, 'odom_base_seen': False,
                'tf_pairs': set(),
            }
            if mode != 'description':
                node.create_subscription(
                    Clock, '/clock',
                    lambda m: st.update(
                        clk_first=stamp_sec(m.clock) if st['clk_first'] is None else st['clk_first'],
                        clk_last=stamp_sec(m.clock),
                    ),
                    10,
                )
                node.create_subscription(
                    Twist, '/cmd_vel',
                    lambda m: st.update(
                        max_vx=max(st['max_vx'], abs(float(m.linear.x))),
                        max_wz=max(st['max_wz'], abs(float(m.angular.z))),
                    ),
                    20,
                )

            def on_tf(m):
                for tr in m.transforms:
                    pair = f'{tr.header.frame_id}->{tr.child_frame_id}'
                    st['tf_pairs'].add(pair)
                    if pair == 'map->odom':
                        st['map_odom_seen'] = True
                    if pair == 'odom->base_link':
                        st['odom_base_seen'] = True

            node.create_subscription(TFMessage, '/tf', on_tf, 20)
            tf_buf = Buffer()
            TransformListener(tf_buf, node)

            # Wait for expected readiness (bounded)
            if mode == 'description':
                expected = ['joint_state_publisher', 'robot_state_publisher']
                forbidden = ['gazebo', 'slam_toolbox', 'amcl', 'map_server',
                             'planner_server', 'velocity_guard', 'mission_manager', 'rviz2']
                wait_limit = 6.0
            elif mode == 'mapping':
                expected = ['robot_state_publisher', 'ros_gz_bridge', 'slam_toolbox', 'velocity_guard']
                forbidden = ['amcl', 'map_server', 'planner_server', 'controller_server',
                             'bt_navigator', 'mission_manager', 'rviz2']
                wait_limit = 20.0
            else:
                expected = ['robot_state_publisher', 'ros_gz_bridge', 'velocity_guard',
                            'map_server', 'amcl', 'planner_server', 'controller_server',
                            'behavior_server', 'bt_navigator', 'velocity_smoother']
                forbidden = ['slam_toolbox', 'mission_manager', 'rviz2']
                wait_limit = 35.0

            t_end = time.monotonic() + wait_limit
            last_sample = 0.0
            while time.monotonic() < t_end:
                rclpy.spin_once(node, timeout_sec=0.1)
                nodes = sorted({
                    nm for nm, _ in node.get_node_names_and_namespaces()
                    if not nm.startswith('m92_obs_') and not nm.startswith('transform_listener_')
                })
                all_exp = all(e in nodes for e in expected)
                if mode != 'description' and (time.monotonic() - last_sample) >= 1.5 and 'velocity_guard' in nodes:
                    last_sample = time.monotonic()
                    rec['cmd_vel_pub_samples'].append(
                        sorted(x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel'))
                    )
                    rec['cmd_vel_req_pub_samples'].append(
                        sorted(x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel_requested'))
                    )
                if all_exp and len(rec['cmd_vel_pub_samples']) >= (0 if mode == 'description' else 3):
                    if mode in ('navigation', 'mission'):
                        # Check lifecycle nodes active
                        lc_tmp = {nm: get_lifecycle(node, nm, 1.0) for nm in NAV_MANAGED}
                        if all('active [3]' in v for v in lc_tmp.values()):
                            rec['lifecycle'] = lc_tmp
                            break
                    elif mode == 'mapping' and st['map_odom_seen'] and st['odom_base_seen']:
                        break
                    elif mode == 'description' and tf_buf.can_transform('base_link', 'laser_link', rclpy.time.Time()):
                        break

            # Publish 1 extra spin for TF/clock/ownership sample
            t_extra = time.monotonic() + 1.5
            while time.monotonic() < t_extra:
                rclpy.spin_once(node, timeout_sec=0.05)

            nodes = sorted({
                nm for nm, _ in node.get_node_names_and_namespaces()
                if not nm.startswith('m92_obs_') and not nm.startswith('transform_listener_')
            })
            rec['nodes'] = nodes
            rec['expected_ok'] = all(e in nodes for e in expected)
            rec['forbidden_ok'] = all(fb not in nodes for fb in forbidden)
            rec['tf_publishers'] = sorted(x.node_name for x in node.get_publishers_info_by_topic('/tf'))

            if mode == 'description':
                rec['use_sim_time']['robot_state_publisher'] = get_param(node, 'robot_state_publisher', 'use_sim_time')
                rec['use_sim_time']['joint_state_publisher'] = get_param(node, 'joint_state_publisher', 'use_sim_time')
                rec['tf_checks']['base_to_laser'] = tf_buf.can_transform('base_link', 'laser_link', rclpy.time.Time())
            else:
                rec['cmd_vel_pub_samples'].append(
                    sorted(x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel'))
                )
                rec['cmd_vel_req_pub_samples'].append(
                    sorted(x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel_requested'))
                )
                rec['cmd_vel_max_abs_idle'] = round(max(st['max_vx'], st['max_wz']), 5)
                rec['clock_advanced'] = (
                    st['clk_first'] is not None and st['clk_last'] is not None and st['clk_last'] > st['clk_first']
                )
                rec['use_sim_time']['robot_state_publisher'] = get_param(node, 'robot_state_publisher', 'use_sim_time')
                rec['use_sim_time']['velocity_guard'] = get_param(node, 'velocity_guard', 'use_sim_time')
                rec['guard_diag_hz_param'] = get_param(node, 'velocity_guard', 'diagnostics_rate_hz')
                rec['tf_checks'] = {
                    'odom_to_base_link': tf_buf.can_transform('odom', 'base_link', rclpy.time.Time()),
                    'base_to_laser': tf_buf.can_transform('base_link', 'laser_link', rclpy.time.Time()),
                    'map_to_odom_seen_on_tf': st['map_odom_seen'],
                    'dynamic_pairs_seen': sorted(st['tf_pairs']),
                }
                if mode == 'mapping':
                    rec['use_sim_time']['slam_toolbox'] = get_param(node, 'slam_toolbox', 'use_sim_time')
                else:
                    rec['use_sim_time']['amcl'] = get_param(node, 'amcl', 'use_sim_time')
                    rec['use_sim_time']['bt_navigator'] = get_param(node, 'bt_navigator', 'use_sim_time')
                    if not rec['lifecycle']:
                        rec['lifecycle'] = {nm: get_lifecycle(node, nm, 1.0) for nm in NAV_MANAGED}
        finally:
            node.destroy_node()
            rclpy.shutdown()
            rc, wall_s = stop_proc(proc)
            rec['shutdown_rc'] = rc
            rec['shutdown_wall_s'] = wall_s

    time.sleep(0.5)
    log_txt = log_path.read_text(errors='replace')
    if mode != 'description':
        rec['guard_shutdown_zero_logged'] = 'Published shutdown zero /cmd_vel' in log_txt
    rec['survivors'] = pgrep_atlas()
    if check_guard_diag_hz is not None:
        rec['custom_guard_hz_matched'] = (rec['guard_diag_hz_param'] == check_guard_diag_hz)
    print(
        f'[{mode} c{cycle}] rc={rec["shutdown_rc"]}, exp={rec["expected_ok"]}, '
        f'forb={rec["forbidden_ok"]}, clk={rec["clock_advanced"]}, '
        f'cmd_pubs={rec["cmd_vel_pub_samples"][-1:]}, surv={len(rec["survivors"])}',
        flush=True,
    )
    return rec


def run_mission_scenario_b():
    """Scenario B: start_mission:=true with NO /initialpose — must block & timeout with 0 goals."""
    domain_id = 228
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['GZ_PARTITION'] = f'atlas_m92_sb_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    log_path = Path('/tmp/m92_mission_sb.log')
    res = {'scenario': 'B_uninitialized_localization', 'transitions': [], 'goals_dispatched': 0}

    with log_path.open('w') as f:
        proc = subprocess.Popen(
            ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
             'mode:=mission', 'start_mission:=true', 'gui:=false', 'rviz:=false'],
            env=env, stdout=f, stderr=subprocess.STDOUT, text=True, start_new_session=True,
        )
        rclpy.init()
        node = rclpy.create_node('m92_obs_sb')
        try:
            st = {'max_cmd': 0.0, 'terminal': False}
            qos_tl = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)

            def on_status(m):
                p = json.loads(m.data)
                if not res['transitions'] or res['transitions'][-1]['state'] != p.get('state'):
                    res['transitions'].append({
                        'state': p.get('state'), 'reason': p.get('reason'),
                        'waypoint_id': p.get('waypoint_id'),
                    })
                if p.get('state') in ('SEND_GOAL', 'NAVIGATING'):
                    res['goals_dispatched'] += 1
                if p.get('state') in ('COMPLETED', 'FAILED', 'CANCELED'):
                    st['terminal'] = True

            node.create_subscription(String, '/mission/status', on_status, qos_tl)
            node.create_subscription(
                Twist, '/cmd_vel',
                lambda m: st.update(max_cmd=max(st['max_cmd'], abs(m.linear.x), abs(m.angular.z))),
                20,
            )
            t_end = time.monotonic() + 30.0
            while time.monotonic() < t_end and not st['terminal']:
                rclpy.spin_once(node, timeout_sec=0.1)
            res['max_cmd_vel'] = round(st['max_cmd'], 5)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            rc, wall_s = stop_proc(proc)
            res['shutdown_rc'] = rc
            res['shutdown_wall_s'] = wall_s
    time.sleep(0.5)
    res['survivors'] = pgrep_atlas()
    print(f'[mission B] goals={res["goals_dispatched"]}, transitions={res["transitions"]}, surv={len(res["survivors"])}', flush=True)
    return res


def run_mission_scenario_c():
    """Scenario C: unified bringup mode:=mission start_mission:=true + live AMCL init & nudge."""
    domain_id = 229
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['GZ_PARTITION'] = f'atlas_m92_sc_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    log_path = Path('/tmp/m92_mission_sc.log')
    res = {
        'scenario': 'C_initialized_full_mission_via_bringup',
        'transitions': [], 'cmd_vel_pub_samples': [], 'ground_truth_stations': {},
        'mission_csv_rows': [], 'map_to_base_ok': False,
    }
    gt_proc = None
    with log_path.open('w') as f:
        proc = subprocess.Popen(
            ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
             'mode:=mission', 'start_mission:=true', 'gui:=false', 'rviz:=false'],
            env=env, stdout=f, stderr=subprocess.STDOUT, text=True, start_new_session=True,
        )
        gt_log = Path('/tmp/m92_mission_sc_gt.log').open('w')
        gt_proc = subprocess.Popen(
            ['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge',
             '/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V',
             '--ros-args', '-r', '__node:=m92_gt', '-r', '/world/warehouse/pose/info:=/m92_gt'],
            env=env, stdout=gt_log, stderr=subprocess.STDOUT, text=True, start_new_session=True,
        )
        rclpy.init()
        node = rclpy.create_node('m92_obs_sc')
        try:
            # Find atlas index
            t_idx = time.monotonic() + 25.0
            atlas_idx = None
            while time.monotonic() < t_idx and atlas_idx is None:
                out = subprocess.run(
                    ['gz', 'topic', '-e', '-t', '/world/warehouse/pose/info', '-n', '1'],
                    env=env, capture_output=True, text=True, timeout=8,
                ).stdout
                names = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', out)
                if 'atlas' in names:
                    atlas_idx = names.index('atlas')
                else:
                    time.sleep(0.5)
            assert atlas_idx is not None, 'atlas not spawned'

            st = {
                'sim_s': None, 'clock_msg': None, 'gt': None,
                'amcl_sxy': float('inf'), 'amcl_syaw': float('inf'),
                'terminal': False, 'last_pub_check': 0.0, 'cmd_vel': (0.0, 0.0),
                'run_id': '',
            }
            traj = []
            qos_tl1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            qos_tl10 = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)

            def on_gt(m):
                p = m.poses[atlas_idx]
                xw, yw, yaww = float(p.position.x), float(p.position.y), q_yaw(p.orientation)
                xm, ym, yawm = world_to_map(xw, yw, yaww)
                st['gt'] = (stamp_sec(m.header.stamp), xw, yw, yaww, xm, ym, yawm)

            def on_amcl(m):
                c = m.pose.covariance
                st['amcl_sxy'] = math.hypot(math.sqrt(max(0.0, c[0])), math.sqrt(max(0.0, c[7])))
                st['amcl_syaw'] = math.sqrt(max(0.0, c[35]))

            def on_status(m):
                p = json.loads(m.data)
                if p.get('run_id'):
                    st['run_id'] = p['run_id']
                if (not res['transitions'] or
                        res['transitions'][-1]['state'] != p.get('state') or
                        res['transitions'][-1]['waypoint_id'] != p.get('waypoint_id')):
                    res['transitions'].append({
                        'sim_s': round(st['sim_s'], 3) if st['sim_s'] is not None else None,
                        'state': p.get('state'), 'waypoint_id': p.get('waypoint_id'),
                        'reason': p.get('reason'),
                    })
                if p.get('state') in ('COMPLETED', 'FAILED', 'CANCELED'):
                    st['terminal'] = True

            node.create_subscription(Clock, '/clock', lambda m: st.update(sim_s=stamp_sec(m.clock), clock_msg=m.clock), 20)
            node.create_subscription(PoseArray, '/m92_gt', on_gt, qos_profile_sensor_data)
            node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, qos_tl1)
            node.create_subscription(String, '/mission/status', on_status, qos_tl10)
            node.create_subscription(Twist, '/cmd_vel', lambda m: st.update(cmd_vel=(m.linear.x, m.angular.z)), 20)
            pub_init = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            tf_buf = Buffer()
            TransformListener(tf_buf, node)

            t_w = time.monotonic() + 25.0
            while not (st['clock_msg'] and st['gt'] and pub_init.get_subscription_count() >= 1):
                assert time.monotonic() < t_w, 'AMCL /initialpose wait timeout'
                rclpy.spin_once(node, timeout_sec=0.05)

            _, _, _, _, mx0, my0, myaw0 = st['gt']
            im = PoseWithCovarianceStamped()
            im.header.frame_id = 'map'
            im.header.stamp = st['clock_msg']
            im.pose.pose.position.x = mx0
            im.pose.pose.position.y = my0
            im.pose.pose.orientation.z = math.sin(myaw0 / 2.0)
            im.pose.pose.orientation.w = math.cos(myaw0 / 2.0)
            im.pose.covariance[0] = 0.25
            im.pose.covariance[7] = 0.25
            im.pose.covariance[35] = 0.0685389
            pub_init.publish(im)

            # Wait for velocity_guard ready then run ordinary motion nudge so AMCL converges
            t_g = time.monotonic() + 15.0
            while time.monotonic() < t_g and not tf_buf.can_transform('map', 'base_link', rclpy.time.Time()):
                rclpy.spin_once(node, timeout_sec=0.05)
            res['map_to_base_ok'] = tf_buf.can_transform('map', 'base_link', rclpy.time.Time())

            nudge_pub = node.create_publisher(Twist, '/cmd_vel_requested', 10)
            t_n = time.monotonic() + 2.0
            while time.monotonic() < t_n and nudge_pub.get_subscription_count() < 1:
                rclpy.spin_once(node, timeout_sec=0.05)
            for vx, wz, dur_s in [(0.15, 0.0, 2.5), (0.0, 0.35, 1.5), (-0.15, 0.0, 2.5)]:
                if st['amcl_sxy'] <= 0.30 and st['amcl_syaw'] <= 0.30:
                    break
                c = Twist()
                c.linear.x = vx
                c.angular.z = wz
                p0 = st['sim_s'] or 0.0
                pe = time.monotonic() + dur_s * 3.0
                while (time.monotonic() < pe and ((st['sim_s'] or 0.0) - p0) < dur_s and
                       not (st['amcl_sxy'] <= 0.30 and st['amcl_syaw'] <= 0.30)):
                    nudge_pub.publish(c)
                    rclpy.spin_once(node, timeout_sec=0.05)
            z = Twist()
            for _ in range(5):
                nudge_pub.publish(z)
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_publisher(nudge_pub)
            res['post_nudge_amcl_sigma'] = {
                'xy_m': round(st['amcl_sxy'], 4),
                'yaw_rad': round(st['amcl_syaw'], 4),
            }

            # Observe mission completion (bounded 240 s wall)
            t_m_end = time.monotonic() + 240.0
            last_tr = 0.0
            while time.monotonic() < t_m_end and not st['terminal']:
                rclpy.spin_once(node, timeout_sec=0.05)
                nw = time.monotonic()
                if st['gt'] is not None and (nw - last_tr) >= 0.2:
                    last_tr = nw
                    gs_s, xw, yw, yaww, xm, ym, yawm = st['gt']
                    traj.append({'sim_s': gs_s, 'x_m': xm, 'y_m': ym, 'yaw_m': yawm})
                if (nw - st['last_pub_check']) >= 3.0:
                    st['last_pub_check'] = nw
                    cp = sorted(x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel'))
                    if cp:
                        res['cmd_vel_pub_samples'].append(cp)

            # Drain briefly and read CSV generated by mission_manager
            t_dr = time.monotonic() + 1.0
            while time.monotonic() < t_dr:
                rclpy.spin_once(node, timeout_sec=0.05)
                if st['gt'] is not None:
                    gs_s, xw, yw, yaww, xm, ym, yawm = st['gt']
                    traj.append({'sim_s': gs_s, 'x_m': xm, 'y_m': ym, 'yaw_m': yawm})

            res['final_cmd_vel'] = [round(st['cmd_vel'][0], 4), round(st['cmd_vel'][1], 4)]
            res['run_id'] = st['run_id']
            if st['run_id']:
                csv_p = Path.home() / '.ros' / 'atlas_missions' / f'mission_{st["run_id"]}.csv'
                if csv_p.exists():
                    with csv_p.open('r', encoding='utf-8') as cf:
                        res['mission_csv_rows'] = list(csv.DictReader(cf))
                    for row in res['mission_csv_rows']:
                        wid = row['waypoint_id']
                        if wid in STATIONS and row['result'] == 'SUCCEEDED' and traj:
                            es = float(row['end_sim_s'])
                            gp = min(traj, key=lambda r: abs(r['sim_s'] - es))
                            gx, gy, gyaw = STATIONS[wid]
                            xy_e = math.hypot(gp['x_m'] - gx, gp['y_m'] - gy)
                            yaw_e = abs(wrap(gp['yaw_m'] - gyaw))
                            res['ground_truth_stations'][wid] = {
                                'gt_xy_error_m': round(xy_e, 4),
                                'gt_yaw_error_rad': round(yaw_e, 4),
                                'xy_pass': xy_e <= XY_TOL,
                                'yaw_pass': yaw_e <= YAW_TOL,
                            }
        finally:
            node.destroy_node()
            rclpy.shutdown()
            rc, wall_s = stop_proc(proc)
            if gt_proc is not None:
                stop_proc(gt_proc, 5.0)
                gt_log.close()
            res['shutdown_rc'] = rc
            res['shutdown_wall_s'] = wall_s
    time.sleep(0.5)
    res['survivors'] = pgrep_atlas()
    print(
        f'[mission C] run_id={res["run_id"]}, rows={len(res["mission_csv_rows"])}, '
        f'final={res["transitions"][-1:] if res["transitions"] else []}, '
        f'rc={res["shutdown_rc"]}, surv={len(res["survivors"])}',
        flush=True,
    )
    return res


def main():
    part = sys.argv[1] if len(sys.argv) > 1 else 'all'
    OUT.mkdir(parents=True, exist_ok=True)

    if part in ('modes', 'all'):
        custom_yaml = Path('/tmp/m92_custom_guard.yaml')
        custom_yaml.write_text(GUARD_YAML.read_text().replace('diagnostics_rate_hz: 2.0', 'diagnostics_rate_hz: 4.0'))
        cycles = []
        base_dom = 212
        for mode in ('description', 'mapping', 'navigation', 'mission'):
            for c in (1, 2):
                cycles.append(run_mode_cycle(mode, c, base_dom))
                base_dom += 1
        custom_guard = run_mode_cycle(
            'navigation', 3, 225,
            extra_args=[f'guard_params_file:={custom_yaml}'],
            check_guard_diag_hz=4.0,
        )
        modes_out = {'restart_cycles': cycles, 'custom_guard_params_test': custom_guard}
        (OUT / 'm92_modes_and_restarts.json').write_text(json.dumps(modes_out, indent=2))

    if part in ('mission', 'all'):
        sb = run_mission_scenario_b()
        sc = run_mission_scenario_c()
        (OUT / 'm92_mission_readiness.json').write_text(json.dumps({'scenario_b': sb, 'scenario_c': sc}, indent=2))

    print('M9.2 PART DONE:', part)


if __name__ == '__main__':
    main()
