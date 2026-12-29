#!/usr/bin/env python3
"""M9.4 reproducible autonomous navigation benchmark runner (nominal episodes + F1/F2/F3)."""

import argparse
import csv
import json
import math
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT / 'docs' / 'results'
OUT = Path(os.environ.get('ATLAS_M94_OUTPUT', EVIDENCE)).resolve()
TRAJ_DIR = OUT / 'm94_trajectories'
WAYPOINTS_YAML = ROOT / 'src' / 'amr_mission' / 'config' / 'waypoints.yaml'
ALIGN = json.loads((EVIDENCE / 'm5_map_world_alignment.json').read_text())['world_to_map']
TX, TY, THETA = ALIGN['tx_m'], ALIGN['ty_m'], ALIGN['yaw_rad']

PROTOCOL = json.loads((EVIDENCE / 'm94_protocol.json').read_text())
EP_CSV = OUT / 'm94_episodes.csv'
WP_CSV = OUT / 'm94_waypoints.csv'
FLT_CSV = OUT / 'm94_faults.csv'

MANAGED_NODES = [
    'map_server', 'amcl', 'controller_server', 'planner_server',
    'behavior_server', 'bt_navigator', 'velocity_smoother',
]
XY_TOL = 0.25
YAW_TOL = 0.25
LIDAR_THRESH_M = 0.14

EP_COLS = ['protocol_id', 'source_tree',
    'episode_id', 'classification', 'domain_id', 'init_ok',
    'post_nudge_sigma_xy_m', 'post_nudge_sigma_yaw_rad',
    'mission_rc', 'terminal_state', 'terminal_reason',
    'planned_waypoints', 'dispatched_waypoints', 'completed_waypoints',
    'retries', 'cancellations', 'overlapping_goal_violations',
    'sim_duration_s', 'wall_duration_s', 'rtf', 'path_length_m',
    'peak_ram_mb', 'peak_ram_pct', 'min_scan_range_m', 'lidar_events_lt_0_14m',
    'cmd_vel_ownership_ok', 'ownership_violations',
    'final_cmd_vx_mps', 'final_cmd_wz_radps',
    'final_gt_v_mps', 'final_gt_w_radps',
    'shutdown_rc', 'survivors', 'notes',
]

WP_COLS = ['sample_delta_s',
    'episode_id', 'waypoint_id', 'result', 'retry_count',
    'goal_x', 'goal_y', 'goal_yaw',
    'gt_x_m', 'gt_y_m', 'gt_yaw_m',
    'gt_xy_error_m', 'gt_yaw_error_rad', 'xy_pass', 'yaw_pass',
    'amcl_est_xy_error_m', 'amcl_est_yaw_error_rad',
    'loc_xy_error_m', 'loc_yaw_error_rad',
    'sim_duration_s', 'wall_duration_s', 'notes',
]

FLT_COLS = [
    'fault_id', 'scenario', 'domain_id', 'pass_check',
    'goals_dispatched', 'terminal_state', 'terminal_reason',
    'cmd_vel_ownership_ok', 'configured_watchdog_ms',
    'fault_to_guard_diag_ms', 'fault_to_zero_cmd_ms',
    'watchdog_overhead_ms', 'zero_cmd_to_settled_ms',
    'stop_distance_m', 'final_cmd_vx', 'final_cmd_wz',
    'settled_max_v_gt', 'settled_max_w_gt',
    'shutdown_rc', 'survivors', 'notes',
]


def load_stations():
    data = yaml.safe_load(WAYPOINTS_YAML.read_text())
    return [(s['id'], float(s['x']), float(s['y']), float(s['yaw'])) for s in data['stations']]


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


def mem_used():
    info = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        k, v = line.split(':', 1)
        info[k] = int(v.strip().split()[0])
    total_mb = info['MemTotal'] / 1024.0
    used_mb = (info['MemTotal'] - info['MemAvailable']) / 1024.0
    return round(used_mb, 1), round(100.0 * used_mb / total_mb, 2)


def pgrep_atlas():
    """Inspect only processes that inherited this runner's partition."""
    partition = os.environ.get('GZ_PARTITION')
    if not partition:
        return []
    tag = ('GZ_PARTITION=' + partition).encode()
    found = []
    for path in Path('/proc').glob('[0-9]*'):
        try:
            if path.name != str(os.getpid()) and tag in (path / 'environ').read_bytes().split(b'\0'):
                found.append(int(path.name))
        except OSError:
            continue
    return found


def stop_proc(p, timeout_s=15.0):
    if p is None:
        return 0
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            return p.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            return p.wait(timeout=5.0)
    return p.returncode


def append_csv(path, cols, row):
    exists = path.exists() and path.stat().st_size > 0
    with path.open('a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=cols, lineterminator='\n')
        if not exists:
            w.writeheader()
        w.writerow(row)


def completed_ids(path, key_col):
    if not path.exists():
        return set()
    with path.open('r', encoding='utf-8') as f:
        return {r[key_col] for r in csv.DictReader(f) if r.get(key_col)}


def compute_path_length(traj_pts):
    dist = 0.0
    for a, b in zip(traj_pts, traj_pts[1:]):
        d = math.hypot(b['x_m'] - a['x_m'], b['y_m'] - a['y_m'])
        if d < 0.5:  # ignore spurious jumps
            dist += d
    return round(dist, 4)


def run_nominal_episode(ep_id, domain_id, stations, goal_timeout_s=120.0,
                        goal_wall_s=240.0, is_fault_f1=False):
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['GZ_PARTITION'] = f'atlas_m94_{ep_id}_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    os.environ['GZ_PARTITION'] = env['GZ_PARTITION']

    log_dir = Path(f'/tmp/atlas-m94-{ep_id}-{os.getpid()}')
    log_dir.mkdir(parents=True, exist_ok=True)
    m_csv = log_dir / 'mission.csv'
    if m_csv.exists():
        raise FileExistsError(m_csv)

    bringup_proc = None
    gt_proc = None
    m_proc = None
    node = None
    bringup_f = (log_dir / 'bringup.log').open('w')
    gt_f = (log_dir / 'gt.log').open('w')
    m_f = (log_dir / 'mission.log').open('w')

    ep_row = {c: '' for c in EP_COLS}
    ep_row.update({
        'protocol_id': PROTOCOL['protocol_id'], 'source_tree': PROTOCOL['source_tree'],
        'episode_id': ep_id, 'classification': 'infra_failure', 'domain_id': domain_id,
        'init_ok': False, 'planned_waypoints': len(stations), 'dispatched_waypoints': 0,
        'completed_waypoints': 0, 'retries': 0, 'cancellations': 0,
        'overlapping_goal_violations': 0, 'ownership_violations': 0,
        'cmd_vel_ownership_ok': False, 'lidar_events_lt_0_14m': 0,
    })
    wp_rows = []
    traj = []
    try:
        bringup_proc = subprocess.Popen(
            ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
             'mode:=mission', 'start_mission:=false', 'gui:=false', 'rviz:=false',
             'world:=warehouse'],
            env=env, stdout=bringup_f, stderr=subprocess.STDOUT, text=True,
            start_new_session=True,
        )
        gt_proc = subprocess.Popen(
            ['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge',
             '/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V',
             '--ros-args', '-r', '__node:=m94_gt', '-r', '/world/warehouse/pose/info:=/m94_gt'],
            env=env, stdout=gt_f, stderr=subprocess.STDOUT, text=True,
            start_new_session=True,
        )

        # Wait for Atlas spawn in Gazebo
        t_idx = time.monotonic() + 35.0
        atlas_idx = None
        while time.monotonic() < t_idx and atlas_idx is None:
            if bringup_proc.poll() is not None:
                raise RuntimeError('bringup exited early during spawn')
            r = subprocess.run(
                ['gz', 'topic', '-e', '-t', '/world/warehouse/pose/info', '-n', '1'],
                env=env, capture_output=True, text=True, timeout=8,
            )
            names = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', r.stdout)
            if 'atlas' in names:
                atlas_idx = names.index('atlas')
            else:
                time.sleep(0.5)
        if atlas_idx is None:
            raise RuntimeError('atlas spawn timeout')

        rclpy.init()
        node = rclpy.create_node(f'm94_obs_{ep_id}')
        st = {
            'sim_s': None, 'clock_msg': None, 'gt': None, 'amcl': None,
            'sxy': float('inf'), 'syaw': float('inf'),
            'min_scan': float('inf'), 'lidar_ev': 0,
            'cmd': (0.0, 0.0), 'guard_state': '',
            'peak_mb': 0.0, 'peak_pct': 0.0,
            'own_viol': 0, 'own_ok': True,
            'terminal_state': '', 'terminal_reason': '',
            'active_wps': set(), 'overlap_viol': 0, 'dispatched': set(),
            'cancels': 0,
        }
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
            p = m.pose.pose.position
            st['amcl'] = (float(p.x), float(p.y), q_yaw(m.pose.pose.orientation))
            st['sxy'] = math.hypot(math.sqrt(max(0.0, c[0])), math.sqrt(max(0.0, c[7])))
            st['syaw'] = math.sqrt(max(0.0, c[35]))

        def on_scan(m):
            vals = [r for r in m.ranges if math.isfinite(r) and r >= m.range_min]
            if vals:
                mn = min(vals)
                st['min_scan'] = min(st['min_scan'], mn)
                if mn < LIDAR_THRESH_M:
                    st['lidar_ev'] += 1

        from action_msgs.msg import GoalStatusArray

        def on_actions(msg):
            active = [g for g in msg.status_list if g.status in (1, 2, 3)]
            st['overlap_viol'] += int(len(active) > 1)

        node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', on_actions, qos_tl1)

        def on_status(m):
            p = json.loads(m.data)
            s = p.get('state', '')
            wid = p.get('waypoint_id', '')
            if s in ('SEND_GOAL', 'NAVIGATING') and wid:
                st['dispatched'].add(wid)
                st['active_wps'].add(wid)
            elif s == 'CANCELING':
                st['cancels'] += 1
            elif s in ('ARRIVED', 'COMPLETED', 'FAILED', 'CANCELED'):
                st['active_wps'].clear()
                if s in ('COMPLETED', 'FAILED', 'CANCELED'):
                    st['terminal_state'] = s
                    st['terminal_reason'] = p.get('reason', '')

        def on_diag(m):
            for s in m.status:
                if s.name == 'amr_safety/velocity_guard':
                    for kv in s.values:
                        if kv.key == 'state':
                            st['guard_state'] = kv.value

        node.create_subscription(Clock, '/clock', lambda m: st.update(sim_s=stamp_sec(m.clock), clock_msg=m.clock), 20)
        node.create_subscription(PoseArray, '/m94_gt', on_gt, qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, qos_tl1)
        node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
        node.create_subscription(Twist, '/cmd_vel', lambda m: st.update(cmd=(m.linear.x, m.angular.z)), 20)
        node.create_subscription(String, '/mission/status', on_status, qos_tl10)
        node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 20)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        t_w = time.monotonic() + 30.0
        while not (st['clock_msg'] and st['gt'] and pub_init.get_subscription_count() >= 1):
            if time.monotonic() >= t_w:
                raise RuntimeError('AMCL /initialpose wait timeout')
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

        t_tf = time.monotonic() + 15.0
        while time.monotonic() < t_tf and not tf_buf.can_transform('map', 'base_link', rclpy.time.Time()):
            rclpy.spin_once(node, timeout_sec=0.05)
        if not tf_buf.can_transform('map', 'base_link', rclpy.time.Time()):
            raise RuntimeError('map->base_link TF timeout')

        # Wait for all 7 managed lifecycle nodes active [3]
        t_lc = time.monotonic() + 40.0
        all_active = False
        while time.monotonic() < t_lc:
            all_active = True
            for nm in MANAGED_NODES:
                c = node.create_client(GetState, f'/{nm}/get_state')
                ok = False
                if c.wait_for_service(timeout_sec=1.0):
                    f = c.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(node, f, timeout_sec=2.0)
                    if f.done() and f.result() and f.result().current_state.id == 3:
                        ok = True
                node.destroy_client(c)
                if not ok:
                    all_active = False
                    break
            if all_active:
                break
            time.sleep(0.4)
        if not all_active:
            raise RuntimeError('lifecycle nodes did not all reach active [3]')

        # Ordinary motion nudge via /cmd_vel_requested until AMCL converges (no nomotion call)
        npub = node.create_publisher(Twist, '/cmd_vel_requested', 10)
        tn = time.monotonic() + 2.0
        while time.monotonic() < tn and npub.get_subscription_count() < 1:
            rclpy.spin_once(node, timeout_sec=0.05)
        for vx, wz, dur_s in [(0.15, 0.0, 2.5), (0.0, 0.35, 1.5), (-0.15, 0.0, 2.5), (0.0, -0.35, 1.5)]:
            if st['sxy'] <= 0.30 and st['syaw'] <= 0.30:
                break
            cmd_n = Twist()
            cmd_n.linear.x = vx
            cmd_n.angular.z = wz
            p0 = st['sim_s'] or 0.0
            pe = time.monotonic() + dur_s * 3.0
            while (time.monotonic() < pe and ((st['sim_s'] or 0.0) - p0) < dur_s and
                   not (st['sxy'] <= 0.30 and st['syaw'] <= 0.30)):
                npub.publish(cmd_n)
                rclpy.spin_once(node, timeout_sec=0.05)
        z = Twist()
        for _ in range(5):
            npub.publish(z)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_publisher(npub)
        ts = time.monotonic() + 1.5
        while time.monotonic() < ts:
            rclpy.spin_once(node, timeout_sec=0.05)

        ep_row['init_ok'] = True
        ep_row['post_nudge_sigma_xy_m'] = round(st['sxy'], 4) if math.isfinite(st['sxy']) else ''
        ep_row['post_nudge_sigma_yaw_rad'] = round(st['syaw'], 4) if math.isfinite(st['syaw']) else ''
        if not (st['sxy'] <= .30 and st['syaw'] <= .30):
            raise RuntimeError('AMCL convergence bounds missed')
        ep_row['classification'] = 'nominal_valid' if not is_fault_f1 else 'fault_f1'

        # Reset collision stats right before mission execution
        st['min_scan'] = float('inf')
        st['lidar_ev'] = 0

        # Launch mission_manager
        w_start = time.monotonic()
        s_start = st['sim_s']
        m_proc = subprocess.Popen(
            ['ros2', 'run', 'amr_mission', 'mission_manager', '--ros-args',
             '-p', 'use_sim_time:=true',
             '-p', f'run_id:={ep_id}',
             '-p', f'report_csv_path:={m_csv}',
             '-p', f'goal_timeout_s:={goal_timeout_s}',
             '-p', f'goal_wall_timeout_s:={goal_wall_s}',
             '-p', 'max_retries:=0'],
            env=env, stdout=m_f, stderr=subprocess.STDOUT, text=True,
            start_new_session=True,
        )

        last_tr = 0.0
        last_own = 0.0
        while m_proc.poll() is None and (time.monotonic() - w_start) < 300.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            nw = time.monotonic()
            if st['gt'] is not None and (nw - last_tr) >= 0.2:
                last_tr = nw
                gs, xw, yw, yaww, xm, ym, yawm = st['gt']
                ax, ay, ayaw = st['amcl'] if st['amcl'] else (None, None, None)
                traj.append({
                    'sim_s': round(gs, 4), 'x_m': round(xm, 4), 'y_m': round(ym, 4),
                    'yaw_m': round(yawm, 4),
                    'amcl_x': round(ax, 4) if ax is not None else '',
                    'amcl_y': round(ay, 4) if ay is not None else '',
                    'amcl_yaw': round(ayaw, 4) if ayaw is not None else '',
                })
            if (nw - last_own) >= 2.0:
                last_own = nw
                cp = [x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel')]
                if cp != ['velocity_guard']:
                    st['own_viol'] += 1
                    st['own_ok'] = False
                mb, pct = mem_used()
                if mb > st['peak_mb']:
                    st['peak_mb'] = mb
                    st['peak_pct'] = pct

        # Drain + settle check (2.0 s wall)
        gt_tail = []
        t_dr = time.monotonic() + (2.5 if is_fault_f1 else 0.8)
        while time.monotonic() < t_dr:
            rclpy.spin_once(node, timeout_sec=0.05)
            if st['gt'] is not None:
                gs, xw, yw, yaww, xm, ym, yawm = st['gt']
                if not gt_tail or gs > gt_tail[-1][0] + 0.05:
                    gt_tail.append((gs, xw, yw, yaww))
                if not traj or gs > traj[-1]['sim_s'] + 0.05:
                    traj.append({
                        'sim_s': round(gs, 4), 'x_m': round(xm, 4), 'y_m': round(ym, 4),
                        'yaw_m': round(yawm, 4),
                        'amcl_x': round(st['amcl'][0], 4) if st['amcl'] else '',
                        'amcl_y': round(st['amcl'][1], 4) if st['amcl'] else '',
                        'amcl_yaw': round(st['amcl'][2], 4) if st['amcl'] else '',
                    })

        if m_proc.poll() is None:
            stop_proc(m_proc, 10.0)

        w_end = time.monotonic()
        s_end = st['sim_s']
        w_dur = w_end - w_start
        s_dur = (s_end - s_start) if (s_start is not None and s_end is not None) else 0.0

        # Final GT speed over settled tail
        v_gt, w_gt = 0.0, 0.0
        if len(gt_tail) >= 2:
            tail = [r for r in gt_tail if (gt_tail[-1][0] - r[0]) <= 1.0]
            for a, b in zip(tail, tail[1:]):
                dt = b[0] - a[0]
                if dt > 0.02:
                    v_gt = max(v_gt, math.hypot(b[1] - a[1], b[2] - a[2]) / dt)
                    w_gt = max(w_gt, abs(wrap(b[3] - a[3])) / dt)

        # Parse mission CSV
        m_rows = []
        if m_csv.exists():
            with m_csv.open('r', encoding='utf-8') as f:
                m_rows = list(csv.DictReader(f))

        st_map = {wid: (gx, gy, gyaw) for wid, gx, gy, gyaw in stations}
        retries = sum(int(r.get('retry_count', 0) or 0) for r in m_rows)
        completed = sum(1 for r in m_rows if r['result'] == 'SUCCEEDED')

        for r in m_rows:
            wid = r['waypoint_id']
            gx, gy, gyaw = st_map.get(wid, (0.0, 0.0, 0.0))
            es = float(r['end_sim_s'])
            gp = min(traj, key=lambda t: abs(t['sim_s'] - es)) if traj else None
            gt_xy_e, gt_yaw_e, xy_p, yaw_p = '', '', '', ''
            loc_xy_e, loc_yaw_e = '', ''
            gt_xm, gt_ym, gt_yawm = '', '', ''
            if gp is not None:
                gt_xm, gt_ym, gt_yawm = gp['x_m'], gp['y_m'], gp['yaw_m']
                gt_xy_e = round(math.hypot(gp['x_m'] - gx, gp['y_m'] - gy), 4)
                gt_yaw_e = round(abs(wrap(gp['yaw_m'] - gyaw)), 4)
                xy_p = gt_xy_e <= XY_TOL
                yaw_p = gt_yaw_e <= YAW_TOL
                if gp['amcl_x'] != '':
                    loc_xy_e = round(math.hypot(float(gp['amcl_x']) - gp['x_m'], float(gp['amcl_y']) - gp['y_m']), 4)
                    loc_yaw_e = round(abs(wrap(float(gp['amcl_yaw']) - gp['yaw_m'])), 4)
            wp_rows.append({
                'sample_delta_s': round(gp['sim_s'] - es, 5) if gp else '',
                'episode_id': ep_id, 'waypoint_id': wid, 'result': r['result'],
                'retry_count': r['retry_count'],
                'goal_x': gx, 'goal_y': gy, 'goal_yaw': gyaw,
                'gt_x_m': gt_xm, 'gt_y_m': gt_ym, 'gt_yaw_m': gt_yawm,
                'gt_xy_error_m': gt_xy_e, 'gt_yaw_error_rad': gt_yaw_e,
                'xy_pass': xy_p, 'yaw_pass': yaw_p,
                'amcl_est_xy_error_m': r['estimated_final_xy_error_m'],
                'amcl_est_yaw_error_rad': r['estimated_final_yaw_error_rad'],
                'loc_xy_error_m': loc_xy_e, 'loc_yaw_error_rad': loc_yaw_e,
                'sim_duration_s': r['sim_duration_s'],
                'wall_duration_s': r['wall_duration_s'],
                'notes': r['notes'],
            })

        ep_row.update({
            'mission_rc': m_proc.returncode,
            'terminal_state': st['terminal_state'] or 'NO_TERMINAL',
            'terminal_reason': st['terminal_reason'],
            'dispatched_waypoints': len(st['dispatched'] | {r['waypoint_id'] for r in m_rows}),
            'completed_waypoints': completed,
            'retries': retries,
            'cancellations': st['cancels'],
            'overlapping_goal_violations': st['overlap_viol'],
            'sim_duration_s': round(s_dur, 3),
            'wall_duration_s': round(w_dur, 3),
            'rtf': round(s_dur / w_dur, 3) if w_dur > 0 else 0.0,
            'path_length_m': compute_path_length(traj),
            'peak_ram_mb': st['peak_mb'],
            'peak_ram_pct': st['peak_pct'],
            'min_scan_range_m': round(st['min_scan'], 4) if math.isfinite(st['min_scan']) else '',
            'lidar_events_lt_0_14m': st['lidar_ev'],
            'cmd_vel_ownership_ok': st['own_ok'],
            'ownership_violations': st['own_viol'],
            'final_cmd_vx_mps': round(st['cmd'][0], 4),
            'final_cmd_wz_radps': round(st['cmd'][1], 4),
            'final_gt_v_mps': round(v_gt, 4),
            'final_gt_w_radps': round(w_gt, 4),
            'notes': 'OK' if st['terminal_state'] == 'COMPLETED' else st['terminal_reason'],
        })

        # Save compact trajectory for plotting
        TRAJ_DIR.mkdir(parents=True, exist_ok=True)
        if traj:
            with (TRAJ_DIR / f'{ep_id}.csv').open('w', newline='', encoding='utf-8') as tf:
                w = csv.DictWriter(tf, fieldnames=list(traj[0].keys()), lineterminator='\n')
                w.writeheader()
                w.writerows(traj)
    except (Exception, KeyboardInterrupt) as exc:
        ep_row['notes'] = f'ERROR:{exc}'
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
            if rclpy.ok():
                rclpy.shutdown()
        stop_proc(m_proc, 10.0)
        rc_b = stop_proc(bringup_proc, 15.0)
        stop_proc(gt_proc, 5.0)
        bringup_f.close()
        gt_f.close()
        m_f.close()
        time.sleep(0.5)
        surv = pgrep_atlas()
        ep_row['shutdown_rc'] = rc_b
        ep_row['survivors'] = len(surv)

    print(
        f'[{ep_id}] class={ep_row["classification"]} state={ep_row["terminal_state"]} '
        f'done={ep_row["completed_waypoints"]}/{ep_row["planned_waypoints"]} '
        f'sim={ep_row["sim_duration_s"]}s rtf={ep_row["rtf"]} '
        f'own_ok={ep_row["cmd_vel_ownership_ok"]} surv={ep_row["survivors"]}',
        flush=True,
    )
    return ep_row, wp_rows


def start_fault_gt(env, gt_f):
    return subprocess.Popen(
        ['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge',
         '/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V',
         '--ros-args', '-r', '__node:=m94_fault_gt', '-r', '/world/warehouse/pose/info:=/m94_fault_gt'],
        env=env, stdout=gt_f, stderr=subprocess.STDOUT, text=True, start_new_session=True,
    )


def atlas_index(env):
    t_idx = time.monotonic() + 30.0
    atlas_idx = None
    while time.monotonic() < t_idx and atlas_idx is None:
        r = subprocess.run(
            ['gz', 'topic', '-e', '-t', '/world/warehouse/pose/info', '-n', '1'],
            env=env, capture_output=True, text=True, timeout=8,
        )
        names = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', r.stdout)
        if 'atlas' in names:
            atlas_idx = names.index('atlas')
        else:
            time.sleep(0.5)
    if atlas_idx is None:
        raise RuntimeError('atlas spawn timeout')
    return atlas_idx


def run_f2_readiness(domain_id=142):
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['GZ_PARTITION'] = f'atlas_m94_f2_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    os.environ['GZ_PARTITION'] = env['GZ_PARTITION']
    log_f = Path(f'/tmp/m94_f2_{domain_id}.log').open('w')
    p = subprocess.Popen(
        ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
         'mode:=mission', 'start_mission:=true', 'gui:=false', 'rviz:=false'],
        env=env, stdout=log_f, stderr=subprocess.STDOUT, text=True, start_new_session=True,
    )
    gt_f = Path(f'/tmp/m94_f2_gt_{domain_id}.log').open('w')
    gt_p = start_fault_gt(env, gt_f)
    observed = []
    goals = 0
    term_state, term_reason = '', ''
    max_cmd = 0.0
    samples = []
    own_ok = True
    owners_seen = False
    try:
        rclpy.init()
        n = rclpy.create_node('m94_f2')
        qos_tl = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        done = [False]

        def observe_pose(msg):
            # The model index is determined from the native Gazebo message.
            if model[0] is None or len(msg.poses) <= model[0]:
                return
            pose = msg.poses[model[0]]
            ts = stamp_sec(msg.header.stamp)
            if not observed or ts - observed[-1][0] >= .04:
                observed.append((ts, pose.position.x, pose.position.y, q_yaw(pose.orientation)))

        model = [None]

        n.create_subscription(PoseArray, '/m94_fault_gt', observe_pose, qos_profile_sensor_data)
        def on_st(m):
            nonlocal goals, term_state, term_reason
            d = json.loads(m.data)
            if d.get('state') in ('SEND_GOAL', 'NAVIGATING'):
                goals += 1
            if d.get('state') in ('COMPLETED', 'FAILED', 'CANCELED'):
                term_state = d.get('state', '')
                term_reason = d.get('reason', '')
                done[0] = True

        n.create_subscription(String, '/mission/status', on_st, qos_tl)

        def on_cv(m):
            nonlocal max_cmd
            samples.append((m.linear.x, m.angular.z))
            max_cmd = max(max_cmd, abs(m.linear.x), abs(m.angular.z))
        n.create_subscription(Twist, '/cmd_vel', on_cv, 20)

        t_end = time.monotonic() + 30.0
        last_o = 0.0
        while time.monotonic() < t_end and not done[0]:
            rclpy.spin_once(n, timeout_sec=0.1)
            if time.monotonic() - last_o >= 2.0:
                last_o = time.monotonic()
                cp = [x.node_name for x in n.get_publishers_info_by_topic('/cmd_vel')]
                if model[0] is None and cp:
                    model[0] = atlas_index(env)
                owners_seen |= cp == ['velocity_guard']
                if cp and cp != ['velocity_guard']:
                    own_ok = False
        n.destroy_node()
        rclpy.shutdown()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        rc = stop_proc(p, 15.0)
        stop_proc(gt_p, 5.0)
        gt_f.close()
        log_f.close()
    time.sleep(0.5)
    surv = len(pgrep_atlas())
    speeds = []
    for a, b in zip(observed, observed[1:]):
        dt = b[0] - a[0]
        speeds.append((math.hypot(b[1]-a[1], b[2]-a[2])/dt, abs(wrap(b[3]-a[3]))/dt))
    vmax = max((v for v, w in speeds), default=None)
    wmax = max((w for v, w in speeds), default=None)
    with (OUT / f'm94_readiness_{domain_id}.csv').open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['sim_s', 'world_x_m', 'world_y_m', 'world_yaw_rad'])
        writer.writerows(observed)
    return {
        'fault_id': 'F2', 'scenario': 'uninitialized_localization', 'domain_id': domain_id,
        'pass_check': (goals == 0 and term_state == 'FAILED' and term_reason.startswith('READINESS_TIMEOUT:')
                       and len(observed)>10 and observed[-1][0]-observed[0][0] >= 1 and
                       max(vmax,wmax)<.015 and rc==0 and bool(samples) and max_cmd == 0.0 and own_ok and owners_seen and surv == 0),
        'goals_dispatched': goals, 'terminal_state': term_state, 'terminal_reason': term_reason,
        'cmd_vel_ownership_ok': own_ok, 'configured_watchdog_ms': '',
        'fault_to_guard_diag_ms': '', 'fault_to_zero_cmd_ms': '', 'watchdog_overhead_ms': '',
        'zero_cmd_to_settled_ms': '', 'stop_distance_m': '',
        'final_cmd_vx': samples[-1][0] if samples else '', 'final_cmd_wz': samples[-1][1] if samples else '',
        'settled_max_v_gt': vmax, 'settled_max_w_gt': wmax,
        'shutdown_rc': rc, 'survivors': surv,
        'notes': f'max_cmd_vel={max_cmd:.4f}, observations={len(samples)}',
    }


def run_f3_guard_latency(domain_id=143):
    """F3: Stale /cmd_vel_requested watchdog latency on real Gazebo + velocity_guard."""
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['GZ_PARTITION'] = f'atlas_m94_f3_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    os.environ['GZ_PARTITION'] = env['GZ_PARTITION']
    log_f = Path(f'/tmp/m94_f3_{domain_id}.log').open('w')
    gt_f = Path(f'/tmp/m94_f3_gt_{domain_id}.log').open('w')
    p = subprocess.Popen(
        ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
         'mode:=navigation', 'gui:=false', 'rviz:=false'],
        env=env, stdout=log_f, stderr=subprocess.STDOUT, text=True, start_new_session=True,
    )
    gt_p = start_fault_gt(env, gt_f)
    res = {
        'fault_id': 'F3', 'scenario': 'guard_stale_cmd_watchdog', 'domain_id': domain_id,
        'pass_check': False, 'goals_dispatched': 0, 'terminal_state': '', 'terminal_reason': '',
        'cmd_vel_ownership_ok': True, 'configured_watchdog_ms': 500.0,
        'fault_to_guard_diag_ms': '', 'fault_to_zero_cmd_ms': '', 'watchdog_overhead_ms': '',
        'zero_cmd_to_settled_ms': '', 'stop_distance_m': '',
        'final_cmd_vx': '', 'final_cmd_wz': '', 'settled_max_v_gt': '', 'settled_max_w_gt': '',
        'shutdown_rc': '', 'survivors': '', 'notes': '',
    }
    try:
        atlas_idx = atlas_index(env)

        rclpy.init()
        n = rclpy.create_node('m94_f3')
        st = {
            'gt': None, 'guard_state': '', 'cmd': (0.0, 0.0), 'sim_s': None,
            't_last_cmd': None, 't_zero_cmd': None, 't_diag': None, 't_settled': None,
            'moving': False, 'cmd_age': None, 'gt_at_zero': None, 'gt_samples': [], 'own_ok': True,
        }

        def on_gt(m):
            pos = m.poses[atlas_idx]
            xw, yw, yaww = float(pos.position.x), float(pos.position.y), q_yaw(pos.orientation)
            s = stamp_sec(m.header.stamp)
            nw = time.monotonic()
            st['gt'] = (s, nw, xw, yw, yaww)
            if st['t_last_cmd'] is not None:
                st['gt_samples'].append((s, nw, xw, yw, yaww))

        def on_cmd(m):
            vx, wz = float(m.linear.x), float(m.angular.z)
            st['cmd'] = (vx, wz)
            if vx > .15:
                st['moving'] = True
            if st['moving'] and st['t_zero_cmd'] is None and abs(vx) < 1e-4 and abs(wz) < 1e-4:
                st['t_zero_cmd'] = time.monotonic()
                st['gt_at_zero'] = st['gt']

        def on_diag(m):
            for s in m.status:
                if s.name == 'amr_safety/velocity_guard':
                    for kv in s.values:
                        if kv.key == 'state':
                            st['guard_state'] = kv.value
                            if st['moving'] and st['t_diag'] is None and kv.value == 'IDLE_CMD_TIMEOUT':
                                st['cmd_age'] = float(next(k.value for k in s.values if k.key == 'cmd_age_ms'))
                                st['t_diag'] = time.monotonic()

        n.create_subscription(Clock, '/clock', lambda m: st.update(sim_s=stamp_sec(m.clock)), 20)
        n.create_subscription(PoseArray, '/m94_fault_gt', on_gt, qos_profile_sensor_data)
        n.create_subscription(Twist, '/cmd_vel', on_cmd, 50)
        n.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 20)
        pub_req = n.create_publisher(Twist, '/cmd_vel_requested', 10)

        # Wait for guard ready (IDLE_CMD_TIMEOUT)
        t_r = time.monotonic() + 20.0
        while time.monotonic() < t_r and not (st['guard_state'] == 'IDLE_CMD_TIMEOUT' and st['gt'] is not None):
            rclpy.spin_once(n, timeout_sec=0.05)

        cp = [x.node_name for x in n.get_publishers_info_by_topic('/cmd_vel')]
        st['own_ok'] = (cp == ['velocity_guard'])

        if not st['own_ok'] or st['gt'] is None or st['guard_state'] != 'IDLE_CMD_TIMEOUT':
            raise RuntimeError('F3 guard ownership or GT readiness failed')

        # Drive forward at 0.20 m/s for 2.0 s sim (20 Hz), confirm moving
        cmd = Twist()
        cmd.linear.x = 0.20
        s0 = st['sim_s'] or 0.0
        t_drive = time.monotonic() + 6.0
        while time.monotonic() < t_drive and ((st['sim_s'] or 0.0) - s0) < 2.0:
            pub_req.publish(cmd)
            st['t_last_cmd'] = time.monotonic()
            rclpy.spin_once(n, timeout_sec=0.025)
            time.sleep(0.025)

        if not st['moving'] or st['t_zero_cmd'] is not None or st['t_diag'] is not None:
            raise RuntimeError('F3 lacks uninterrupted motion before injection')
        # Fault injection: stop publishing /cmd_vel_requested completely
        t_obs = time.monotonic() + 3.5
        while time.monotonic() < t_obs:
            rclpy.spin_once(n, timeout_sec=0.01)

        cp_after = [x.node_name for x in n.get_publishers_info_by_topic('/cmd_vel')]
        st['own_ok'] = st['own_ok'] and (cp_after == ['velocity_guard'])

        # Accumulate sub-20 ms Gazebo samples instead of rejecting all adjacent pairs.
        samples = st['gt_samples']
        if not st['moving'] or not st['gt_at_zero'] or st['cmd_age'] is None:
            raise RuntimeError('missing watchdog transition')
        if not samples or samples[-1][0] - samples[0][0] <= 1.:
            raise RuntimeError('insufficient GT')
        anchor = samples[0]
        windows = []
        for current in samples[1:]:
            dt = current[0] - anchor[0]
            if dt < .020:
                continue
            v = math.hypot(current[2]-anchor[2], current[3]-anchor[3]) / dt
            w = abs(wrap(current[4]-anchor[4])) / dt
            windows.append((current[0], current[1], v, w, dt))
            anchor = current
        with (OUT / f'm94_guard_{domain_id}.csv').open('w', newline='') as f:
            writer = csv.writer(f, lineterminator='\n')
            writer.writerow(['sim_s', 'wall_since_request_ms', 'gt_v_mps', 'gt_w_radps', 'window_sim_s'])
            for sim, wall, v, w, dt in windows:
                writer.writerow([round(sim, 5), round((wall-st['t_last_cmd'])*1000, 3),
                                 round(v, 6), round(w, 6), round(dt, 5)])
        if max((r[2] for r in windows if r[1] < st['t_zero_cmd']), default=0.) <= .10:
            raise RuntimeError('no observed motion')
        tail = [r for r in windows if windows[-1][0] - r[0] <= .8]
        settled_v = max(r[2] for r in tail)
        settled_w = max(r[3] for r in tail)
        for sim, wall, v, w, dt in windows:
            if wall < st['t_zero_cmd']:
                continue
            if v >= .015 or w >= .015:
                st['t_settled'] = None
            elif st['t_settled'] is None and windows[-1][0] - sim >= .4:
                st['t_settled'] = wall

        if st['t_diag'] is not None:
            res['fault_to_guard_diag_ms'] = round((st['t_diag'] - st['t_last_cmd']) * 1000.0, 2)
        if st['t_zero_cmd'] is not None:
            fz = (st['t_zero_cmd'] - st['t_last_cmd']) * 1000.0
            res['fault_to_zero_cmd_ms'] = round(fz, 2)
            res['watchdog_overhead_ms'] = round(fz - 500.0, 2)
            if st['t_settled'] is not None:
                res['zero_cmd_to_settled_ms'] = round((st['t_settled'] - st['t_zero_cmd']) * 1000.0, 2)
            if st['gt_at_zero'] is not None and st['gt'] is not None:
                res['stop_distance_m'] = round(math.hypot(st['gt'][2] - st['gt_at_zero'][2], st['gt'][3] - st['gt_at_zero'][3]), 4)

        res.update({
            'terminal_state': st['guard_state'],
            'terminal_reason': 'CMD_TIMEOUT_IDLE' if st['guard_state'] == 'IDLE_CMD_TIMEOUT' else st['guard_state'],
            'cmd_vel_ownership_ok': st['own_ok'],
            'final_cmd_vx': round(st['cmd'][0], 4),
            'final_cmd_wz': round(st['cmd'][1], 4),
            'settled_max_v_gt': round(settled_v, 4),
            'settled_max_w_gt': round(settled_w, 4),
            'pass_check': (
                st['own_ok'] and st['t_zero_cmd'] is not None and
                st['guard_state'] == 'IDLE_CMD_TIMEOUT' and
                st['t_settled'] is not None and 500 <= st['cmd_age'] <= 600 and
                500 <= fz <= 600 and max(map(abs, st['cmd'])) < 1e-4 and
                max(settled_v, settled_w) < 0.015
            ),
            'notes': f"Guard decision cmd_age_ms={st['cmd_age']}. Diagnostic emitted on state change. Observer uses monotonic receipt times.",
        })
        n.destroy_node()
        rclpy.shutdown()
    except Exception as exc:
        res['notes'] = f'ERROR:{exc}'
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        res['shutdown_rc'] = stop_proc(p, 15.0)
        stop_proc(gt_p, 5.0)
        log_f.close()
        gt_f.close()
    time.sleep(0.5)
    res['survivors'] = len(pgrep_atlas())
    res['pass_check'] &= res['shutdown_rc'] == 0 and res['survivors'] == 0
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=int, default=10)
    ap.add_argument('--only', choices=['nominal', 'faults', 'all'], default='all')
    ap.add_argument('--repeat-f2', action='store_true', help='Verify F2 physical motion with Gazebo')
    ap.add_argument('--repeat-f3', action='store_true', help='Append F3_repeat once for physical latency')
    args = ap.parse_args()

    OUT.mkdir(parents=True, exist_ok=True)

    stations = load_stations()
    done_eps = completed_ids(EP_CSV, 'episode_id')
    done_flts = completed_ids(FLT_CSV, 'fault_id')
    if EP_CSV.exists():
        with EP_CSV.open() as f:
            for record in csv.DictReader(f):
                if record['source_tree'] != PROTOCOL['source_tree'] or record['protocol_id'] != PROTOCOL['protocol_id']:
                    ap.error('Cannot combine episodes with a different source or protocol')
    if args.episodes < 1 or args.episodes > 10:
        ap.error('The protocol permits up to 10 valid episodes per series')
    tree = subprocess.check_output(['git', 'rev-parse', 'HEAD:src'], cwd=ROOT, text=True).strip()
    if tree != PROTOCOL['source_tree'] or subprocess.check_output(['git','status','--porcelain','--','src'],cwd=ROOT):
        ap.error('Source configuration differs from frozen protocol')
    if WP_CSV.exists():
        with WP_CSV.open() as wp_file:
            dangling = {row['episode_id'] for row in csv.DictReader(wp_file)} - done_eps
        if dangling:
            # Resume a partially appended waypoints file only if its rows match a saved checkpoint.
            for label in dangling:
                checkpoint = OUT / 'm94_checkpoints' / f'{label}.json'
                if not checkpoint.exists():
                    ap.error(f'Interrupted rows without checkpoint for {label}')
                _, records = json.loads(checkpoint.read_text())
                with WP_CSV.open() as f:
                    saved = [r for r in csv.DictReader(f) if r['episode_id'] == label]
                if saved != [{k:str(v) for k,v in r.items()} for r in records[:len(saved)]]:
                    ap.error(f'Interrupted rows differ for {label}')
    if args.repeat_f2:
        if 'F2_repeat' not in done_flts:
            row = run_f2_readiness(145)
            row['fault_id'] = 'F2_repeat'
            append_csv(FLT_CSV, FLT_COLS, row)
            print(row, flush=True)
        return

    if args.repeat_f3:
        if 'F3_repeat' not in done_flts:
            row = run_f3_guard_latency(144)
            row['fault_id'] = 'F3_repeat'
            append_csv(FLT_CSV, FLT_COLS, row)
            print(row, flush=True)
        return

    if args.only in ('nominal', 'all'):
        valid = 0
        if EP_CSV.exists():
            with EP_CSV.open() as f:
                valid = sum(r['classification'] == 'nominal_valid' for r in csv.DictReader(f))
        for i in range(1, 21):
            if valid >= args.episodes:
                break
            ep_id = f'ep_{i:02d}'
            if ep_id in done_eps:
                print(f'[{ep_id}] already completed, skipping (resume)', flush=True)
                continue
            checkpoint = OUT / 'm94_checkpoints' / f'{ep_id}.json'
            checkpoint.parent.mkdir(exist_ok=True)
            if checkpoint.exists():
                ep_row, wp_rows = json.loads(checkpoint.read_text())
                if ep_row['episode_id'] != ep_id or ep_row['source_tree'] != tree:
                    raise ValueError('Checkpoint source or episode mismatch')
            else:
                ep_row, wp_rows = run_nominal_episode(ep_id, 120 + i, stations)
                tmp = checkpoint.with_suffix('.tmp')
                tmp.write_text(json.dumps([ep_row, wp_rows], indent=2)+'\n')
                tmp.replace(checkpoint)
            saved_count = 0
            if WP_CSV.exists():
                with WP_CSV.open() as f:
                    saved_count = sum(r['episode_id']==ep_id for r in csv.DictReader(f))
            for wr in wp_rows[saved_count:]:
                append_csv(WP_CSV, WP_COLS, wr)
            append_csv(EP_CSV, EP_COLS, ep_row)
            checkpoint.unlink()
            valid += ep_row['classification'] == 'nominal_valid'
            if ep_row['survivors'] or ep_row['shutdown_rc'] or (i >= 2 and valid == 0):
                raise RuntimeError('Inspect shutdown or repeated infrastructure failures before resuming')

    if args.only in ('faults', 'all'):
        if 'F1' not in done_flts:
            ep_row, _ = run_nominal_episode('F1_timeout', 141, stations,
                                            goal_timeout_s=8.0, goal_wall_s=25.0, is_fault_f1=True)
            f1 = {
                'fault_id': 'F1', 'scenario': 'mission_goal_timeout_cancel',
                'domain_id': 141,
                'pass_check': (
                    ep_row['terminal_state'] == 'FAILED' and
                    ep_row['terminal_reason'] == 'GOAL_TIMEOUT_CANCELED' and
                    ep_row['dispatched_waypoints'] == 1 and ep_row['cancellations'] == 1 and
                    abs(float(ep_row['final_cmd_wz_radps'])) < 1e-4 and
                    float(ep_row['final_gt_w_radps']) < .015 and
                    abs(float(ep_row['final_cmd_vx_mps'] or 0)) < 1e-4 and
                    float(ep_row['final_gt_v_mps'] or 0) < 0.015 and
                    ep_row['cmd_vel_ownership_ok'] and ep_row['survivors'] == 0
                ),
                'goals_dispatched': ep_row['dispatched_waypoints'],
                'terminal_state': ep_row['terminal_state'],
                'terminal_reason': ep_row['terminal_reason'],
                'cmd_vel_ownership_ok': ep_row['cmd_vel_ownership_ok'],
                'configured_watchdog_ms': 8000.0,
                'fault_to_guard_diag_ms': '', 'fault_to_zero_cmd_ms': '',
                'watchdog_overhead_ms': '', 'zero_cmd_to_settled_ms': '',
                'stop_distance_m': '',
                'final_cmd_vx': ep_row['final_cmd_vx_mps'],
                'final_cmd_wz': ep_row['final_cmd_wz_radps'],
                'settled_max_v_gt': ep_row['final_gt_v_mps'],
                'settled_max_w_gt': ep_row['final_gt_w_radps'],
                'shutdown_rc': ep_row['shutdown_rc'], 'survivors': ep_row['survivors'],
                'notes': f'sim_dur={ep_row["sim_duration_s"]}s cancels={ep_row["cancellations"]}',
            }
            append_csv(FLT_CSV, FLT_COLS, f1)
            print(f'[F1] pass={f1["pass_check"]} state={f1["terminal_state"]} reason={f1["terminal_reason"]}', flush=True)

        if 'F2' not in done_flts:
            f2 = run_f2_readiness(142)
            append_csv(FLT_CSV, FLT_COLS, f2)
            print(f'[F2] pass={f2["pass_check"]} goals={f2["goals_dispatched"]} reason={f2["terminal_reason"]}', flush=True)

        if 'F3' not in done_flts:
            f3 = run_f3_guard_latency(143)
            append_csv(FLT_CSV, FLT_COLS, f3)
            print(f'[F3] pass={f3["pass_check"]} zero_ms={f3["fault_to_zero_cmd_ms"]} diag_ms={f3["fault_to_guard_diag_ms"]} stop_m={f3["stop_distance_m"]}', flush=True)


if __name__ == '__main__':
    main()
