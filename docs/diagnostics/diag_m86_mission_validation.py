#!/usr/bin/env python3
"""M8.6 automated headless Gazebo + AMCL + Nav2 + velocity_guard + mission_manager validation."""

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
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

ROOT = Path('/home/yash_surve/amr_ws')
OUT = ROOT / 'docs' / 'results'
ALIGN = json.loads((OUT / 'm5_map_world_alignment.json').read_text())['world_to_map']
TX, TY, THETA = ALIGN['tx_m'], ALIGN['ty_m'], ALIGN['yaw_rad']

MANAGED_NODES = [
    'map_server', 'amcl', 'controller_server', 'planner_server',
    'behavior_server', 'bt_navigator', 'velocity_smoother',
]
STATIONS = {
    'station_a': (2.80, 0.00, 0.00),
    'station_b': (0.20, 2.30, 3.14),
    'station_c': (-1.00, -2.30, 0.00),
}
XY_TOL = 0.25
YAW_TOL = 0.25
COLLISION_SCAN_THRESH_M = 0.14  # robot circumscribed half-length ~0.29 m; laser at center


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
    res = subprocess.run(
        [
            'pgrep', '-af',
            'gz sim|parameter_bridge|robot_state_publisher|map_server|amcl|'
            'planner_server|controller_server|behavior_server|bt_navigator|'
            'velocity_smoother|velocity_guard|lifecycle_manager|mission_manager',
        ],
        capture_output=True,
        text=True,
    )
    return [
        line for line in res.stdout.splitlines()
        if 'pgrep' not in line and Path(__file__).name not in line
    ]


def stop_proc(name, p):
    t0 = time.monotonic()
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            rc = p.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            rc = p.wait(timeout=5)
    else:
        rc = p.returncode
    return {'name': name, 'rc': rc, 'wall_s': round(time.monotonic() - t0, 3)}


def nearest_gt(traj, target_sim_s):
    if not traj:
        return None
    return min(traj, key=lambda r: abs(r['sim_s'] - target_sim_s))


def run_scenario(scenario_name, domain_id, mission_params, csv_out, traj_out,
                 status_out, max_wall_s=360.0, measure_stop_after=False):
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['GZ_PARTITION'] = f'atlas_m86_{scenario_name}_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)

    log_dir = Path(f'/tmp/atlas-m86-{scenario_name}')
    log_dir.mkdir(parents=True, exist_ok=True)
    if csv_out.exists():
        csv_out.unlink()

    procs = []

    def start(name, cmd):
        f = (log_dir / f'{name}.log').open('w')
        p = subprocess.Popen(
            cmd, env=env, stdout=f, stderr=subprocess.STDOUT,
            text=True, start_new_session=True,
        )
        procs.append((name, p, f))
        return p

    node = None
    shutdowns = []
    result = {
        'scenario': scenario_name,
        'domain_id': domain_id,
        'alignment_world_to_map': ALIGN,
        'preflight': {},
        'mission_rc': None,
        'csv_rows': [],
        'ground_truth_stations': {},
        'status_transitions': [],
        'performance': {},
        'collisions': {},
        'cmd_vel_ownership_samples': [],
        'stop_verification': None,
        'shutdowns': [],
        'survivors_after_shutdown': [],
    }
    try:
        # 1. Start warehouse simulation (headless)
        sim = start('simulation', [
            'ros2', 'launch', 'amr_simulation', 'simulation.launch.py',
            'world:=warehouse', 'gui:=false', 'rviz:=false',
        ])
        t_end = time.monotonic() + 35.0
        while 'Entity creation successful' not in (
            log_dir / 'simulation.log'
        ).read_text(errors='replace'):
            assert time.monotonic() < t_end and sim.poll() is None, 'spawn timeout'
            time.sleep(0.25)

        # 2. Ground-truth pose bridge (passive observer only)
        start('ground_truth', [
            '/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge',
            '/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V',
            '--ros-args', '-r', '__node:=m86_gt', '-r', '/world/warehouse/pose/info:=/m86_gt',
        ])

        # 3. Localization (AMCL + map_server)
        start('localization', ['ros2', 'launch', 'amr_navigation', 'localization.launch.py'])

        native = subprocess.run(
            ['gz', 'topic', '-e', '-t', '/world/warehouse/pose/info', '-n', '1'],
            env=env, capture_output=True, text=True, timeout=12,
        ).stdout
        atlas_idx = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', native).index('atlas')

        rclpy.init()
        node = rclpy.create_node(f'm86_probe_{scenario_name}')

        st = {
            'sim_s': None, 'clock_msg': None, 'gt': None, 'amcl': None,
            'amcl_sigma_xy': float('inf'), 'amcl_sigma_yaw': float('inf'),
            'min_scan': float('inf'), 'min_scan_sim_s': None,
            'low_scan_events': 0, 'cmd_vel': (0.0, 0.0), 'guard_state': '',
            'last_traj_wall': 0.0, 'last_pub_check_wall': 0.0,
            'peak_ram_mb': 0.0, 'peak_ram_pct': 0.0,
        }
        traj = []
        statuses = []

        def on_gt(m):
            s = stamp_sec(m.header.stamp)
            p = m.poses[atlas_idx]
            xw, yw, yaww = float(p.position.x), float(p.position.y), q_yaw(p.orientation)
            xm, ym, yawm = world_to_map(xw, yw, yaww)
            st['gt'] = (s, xw, yw, yaww, xm, ym, yawm)

        def on_scan(m):
            vals = [r for r in m.ranges if math.isfinite(r) and r >= m.range_min]
            if vals:
                mn = min(vals)
                if mn < st['min_scan']:
                    st['min_scan'] = mn
                    st['min_scan_sim_s'] = st['sim_s']
                if mn < COLLISION_SCAN_THRESH_M:
                    st['low_scan_events'] += 1

        def on_status(m):
            try:
                payload = json.loads(m.data)
            except ValueError:
                return
            rec = {
                'wall_s': round(time.monotonic(), 3),
                'sim_s': round(st['sim_s'], 3) if st['sim_s'] is not None else None,
                **payload,
            }
            statuses.append(rec)
            if (not result['status_transitions'] or
                    result['status_transitions'][-1]['state'] != payload.get('state') or
                    result['status_transitions'][-1]['waypoint_id'] != payload.get('waypoint_id')):
                result['status_transitions'].append({
                    'sim_s': rec['sim_s'],
                    'state': payload.get('state'),
                    'waypoint_id': payload.get('waypoint_id'),
                    'attempt': payload.get('attempt'),
                    'reason': payload.get('reason'),
                })

        def on_diag(m):
            for s in m.status:
                if s.name == 'amr_safety/velocity_guard':
                    for kv in s.values:
                        if kv.key == 'state':
                            st['guard_state'] = kv.value

        qos_tl_1 = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        qos_tl_10 = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            Clock, '/clock',
            lambda m: st.update(sim_s=stamp_sec(m.clock), clock_msg=m.clock), 20,
        )
        node.create_subscription(PoseArray, '/m86_gt', on_gt, qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
        node.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose',
            lambda m: st.update(
                amcl=(
                    float(m.pose.pose.position.x),
                    float(m.pose.pose.position.y),
                    q_yaw(m.pose.pose.orientation),
                ),
                amcl_sigma_xy=math.hypot(
                    math.sqrt(max(0.0, float(m.pose.covariance[0]))),
                    math.sqrt(max(0.0, float(m.pose.covariance[7]))),
                ),
                amcl_sigma_yaw=math.sqrt(max(0.0, float(m.pose.covariance[35]))),
            ),
            qos_tl_1,
        )
        node.create_subscription(
            Twist, '/cmd_vel',
            lambda m: st.update(cmd_vel=(float(m.linear.x), float(m.angular.z))), 20,
        )
        node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 20)
        node.create_subscription(String, '/mission/status', on_status, qos_tl_10)

        pub_init = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        t_wait = time.monotonic() + 30.0
        while not (st['clock_msg'] and st['gt'] and pub_init.get_subscription_count() >= 1):
            assert time.monotonic() < t_wait, 'AMCL /initialpose wait timeout'
            rclpy.spin_once(node, timeout_sec=0.05)

        # Publish /initialpose at GT aligned pose
        _, _, _, _, mx0, my0, myaw0 = st['gt']
        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = 'map'
        init_msg.header.stamp = st['clock_msg']
        init_msg.pose.pose.position.x = mx0
        init_msg.pose.pose.position.y = my0
        init_msg.pose.pose.orientation.z = math.sin(myaw0 / 2.0)
        init_msg.pose.pose.orientation.w = math.cos(myaw0 / 2.0)
        init_msg.pose.covariance[0] = 0.25
        init_msg.pose.covariance[7] = 0.25
        init_msg.pose.covariance[35] = 0.0685389
        pub_init.publish(init_msg)

        t_tf = time.monotonic() + 15.0
        while time.monotonic() < t_tf and not (
            tf_buf.can_transform('map', 'base_link', rclpy.time.Time()) and st['amcl'] is not None
        ):
            rclpy.spin_once(node, timeout_sec=0.05)
        assert tf_buf.can_transform('map', 'base_link', rclpy.time.Time()), 'map->base_link missing'

        # 4. Navigation + default velocity_guard (no duplicate guard!)
        start('navigation', ['ros2', 'launch', 'amr_navigation', 'navigation.launch.py'])

        # Wait for all 7 managed lifecycle nodes active [3]
        lc = {}
        t_lc = time.monotonic() + 45.0
        while time.monotonic() < t_lc:
            all_ok = True
            for nm in MANAGED_NODES:
                c = node.create_client(GetState, f'/{nm}/get_state')
                if c.wait_for_service(timeout_sec=1.0):
                    f = c.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(node, f, timeout_sec=2.0)
                    lc[nm] = (
                        f'{f.result().current_state.label} [{f.result().current_state.id}]'
                        if f.done() and f.result() else 'timeout'
                    )
                else:
                    lc[nm] = 'unavailable'
                node.destroy_client(c)
                if 'active [3]' not in lc[nm]:
                    all_ok = False
            if all_ok:
                break
            time.sleep(0.5)

        # Ordinary motion nudge via /cmd_vel_requested (through velocity_guard) so AMCL
        # converges organically beyond update_min_d=0.10 m / update_min_a=0.15 rad without
        # calling /request_nomotion_update. Stop once sigma_xy<=0.30 and sigma_yaw<=0.30.
        nudge_pub = node.create_publisher(Twist, '/cmd_vel_requested', 10)
        t_n = time.monotonic() + 2.0
        while time.monotonic() < t_n and nudge_pub.get_subscription_count() < 1:
            rclpy.spin_once(node, timeout_sec=0.05)
        phases = [(0.15, 0.0, 2.5), (0.0, 0.35, 1.5), (-0.15, 0.0, 2.5), (0.0, -0.35, 1.5)]
        for vx, wz, dur_s in phases:
            if st['amcl_sigma_xy'] <= 0.30 and st['amcl_sigma_yaw'] <= 0.30:
                break
            cmd_n = Twist()
            cmd_n.linear.x = vx
            cmd_n.angular.z = wz
            sim_p0 = st['sim_s'] or 0.0
            t_p_end = time.monotonic() + dur_s * 3.0
            while (time.monotonic() < t_p_end and
                   ((st['sim_s'] or 0.0) - sim_p0) < dur_s and
                   not (st['amcl_sigma_xy'] <= 0.30 and st['amcl_sigma_yaw'] <= 0.30)):
                nudge_pub.publish(cmd_n)
                rclpy.spin_once(node, timeout_sec=0.05)
        # Explicit zero stop
        zero_cmd = Twist()
        for _ in range(5):
            nudge_pub.publish(zero_cmd)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_publisher(nudge_pub)
        # Allow DDS graph to remove temporary nudge publisher and robot to settle
        t_settle = time.monotonic() + 1.5
        while time.monotonic() < t_settle:
            rclpy.spin_once(node, timeout_sec=0.05)
        print(
            f'[{scenario_name}] post-nudge AMCL sigma_xy={st["amcl_sigma_xy"]:.4f}m, '
            f'sigma_yaw={st["amcl_sigma_yaw"]:.4f}rad',
            flush=True,
        )

        cmd_pubs = [x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel')]
        req_pubs = [x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel_requested')]
        result['preflight'] = {
            'lifecycle_states': lc,
            'cmd_vel_publishers': cmd_pubs,
            'cmd_vel_requested_publishers': req_pubs,
            'initial_pose_map': {'x': round(mx0, 4), 'y': round(my0, 4), 'yaw': round(myaw0, 4)},
            'guard_state': st['guard_state'],
            'min_scan_before_m': round(st['min_scan'], 4),
        }
        assert all('active [3]' in v for v in lc.values()), f'Lifecycle not all active: {lc}'
        assert cmd_pubs == ['velocity_guard'], f'/cmd_vel bypass: {cmd_pubs}'
        assert req_pubs == ['velocity_smoother'], f'/cmd_vel_requested owner: {req_pubs}'

        # Reset scan collision counter right before mission starts
        st['min_scan'] = float('inf')
        st['low_scan_events'] = 0

        # 5. Launch mission_manager
        cmd = [
            'ros2', 'run', 'amr_mission', 'mission_manager', '--ros-args',
            '-p', 'use_sim_time:=true',
            '-p', f'report_csv_path:={csv_out}',
        ]
        for k, v in mission_params.items():
            cmd.extend(['-p', f'{k}:={v}'])

        wall_start = time.monotonic()
        sim_start = st['sim_s']
        m_proc = start('mission_manager', cmd)
        print(f'[{scenario_name}] mission_manager launched (pid={m_proc.pid}, sim_start={sim_start:.2f}s)', flush=True)

        while m_proc.poll() is None and (time.monotonic() - wall_start) < max_wall_s:
            rclpy.spin_once(node, timeout_sec=0.05)
            now_w = time.monotonic()
            if st['gt'] is not None and (now_w - st['last_traj_wall']) >= 0.2:
                st['last_traj_wall'] = now_w
                gs_s, xw, yw, yaww, xm, ym, yawm = st['gt']
                ax, ay, ayaw = st['amcl'] if st['amcl'] is not None else (None, None, None)
                traj.append({
                    'sim_s': round(gs_s, 4),
                    'wall_s': round(now_w - wall_start, 3),
                    'x_w': round(xw, 4), 'y_w': round(yw, 4), 'yaw_w': round(yaww, 4),
                    'x_m': round(xm, 4), 'y_m': round(ym, 4), 'yaw_m': round(yawm, 4),
                    'amcl_x': round(ax, 4) if ax is not None else '',
                    'amcl_y': round(ay, 4) if ay is not None else '',
                    'amcl_yaw': round(ayaw, 4) if ayaw is not None else '',
                    'cmd_vx': round(st['cmd_vel'][0], 4),
                    'cmd_wz': round(st['cmd_vel'][1], 4),
                    'guard_state': st['guard_state'],
                    'mission_state': statuses[-1]['state'] if statuses else '',
                    'waypoint_id': statuses[-1]['waypoint_id'] if statuses else '',
                })
            if (now_w - st['last_pub_check_wall']) >= 2.0:
                st['last_pub_check_wall'] = now_w
                cp = [x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel')]
                if cp != result['cmd_vel_ownership_samples'][-1:] and cp:
                    result['cmd_vel_ownership_samples'].append(cp)
                used_mb, used_pct = mem_used()
                if used_mb > st['peak_ram_mb']:
                    st['peak_ram_mb'] = used_mb
                    st['peak_ram_pct'] = used_pct

        # Drain briefly
        drain_end = time.monotonic() + 0.5
        while time.monotonic() < drain_end:
            rclpy.spin_once(node, timeout_sec=0.05)

        if m_proc.poll() is None:
            print(f'[{scenario_name}] mission_manager exceeded wall timeout; sending SIGINT', flush=True)
            stop_proc('mission_manager', m_proc)

        wall_end = time.monotonic()
        sim_end = st['sim_s']
        wall_dur = wall_end - wall_start
        sim_dur = (sim_end - sim_start) if (sim_start is not None and sim_end is not None) else 0.0
        rtf = (sim_dur / wall_dur) if wall_dur > 0 else 0.0

        result['mission_rc'] = m_proc.returncode
        result['performance'] = {
            'sim_duration_s': round(sim_dur, 3),
            'wall_duration_s': round(wall_dur, 3),
            'rtf': round(rtf, 3),
            'peak_ram_used_mb': st['peak_ram_mb'],
            'peak_ram_used_pct': st['peak_ram_pct'],
        }
        result['collisions'] = {
            'min_scan_range_m': round(st['min_scan'], 4) if math.isfinite(st['min_scan']) else None,
            'min_scan_sim_s': round(st['min_scan_sim_s'], 3) if st['min_scan_sim_s'] is not None else None,
            'low_scan_events_below_0_14m': st['low_scan_events'],
            'note': 'LaserScan minimum range used as collision proxy; no Gazebo contact sensors mounted.',
        }

        # Optional physical stopping verification after terminal failure/cancel
        if measure_stop_after:
            stop_samples = []
            t_stop_end = time.monotonic() + 2.5
            while time.monotonic() < t_stop_end:
                rclpy.spin_once(node, timeout_sec=0.05)
                if st['gt'] is not None:
                    gs_s, xw, yw, yaww, xm, ym, yawm = st['gt']
                    if not stop_samples or gs_s > stop_samples[-1]['sim_s'] + 0.05:
                        stop_samples.append({
                            'sim_s': gs_s, 'x_w': xw, 'y_w': yw, 'yaw_w': yaww,
                            'cmd_vx': st['cmd_vel'][0], 'cmd_wz': st['cmd_vel'][1],
                        })
            max_v_gt = 0.0
            max_w_gt = 0.0
            # Check settled last 1.0 s of sim samples
            if len(stop_samples) >= 2:
                s_end = stop_samples[-1]['sim_s']
                tail = [r for r in stop_samples if (s_end - r['sim_s']) <= 1.0]
                for a, b in zip(tail, tail[1:]):
                    dt = b['sim_s'] - a['sim_s']
                    if dt > 0.02:
                        max_v_gt = max(max_v_gt, math.hypot(b['x_w'] - a['x_w'], b['y_w'] - a['y_w']) / dt)
                        max_w_gt = max(max_w_gt, abs(wrap(b['yaw_w'] - a['yaw_w'])) / dt)
            last_cmd = stop_samples[-1] if stop_samples else {'cmd_vx': 0.0, 'cmd_wz': 0.0}
            result['stop_verification'] = {
                'samples': len(stop_samples),
                'settled_max_abs_v_gt_mps': round(max_v_gt, 4),
                'settled_max_abs_w_gt_radps': round(max_w_gt, 4),
                'final_cmd_vx_mps': round(last_cmd['cmd_vx'], 4),
                'final_cmd_wz_radps': round(last_cmd['cmd_wz'], 4),
                'stopped_below_0_015': (max_v_gt < 0.015 and max_w_gt < 0.015),
            }

        # Read CSV rows & compute independent GT errors
        if csv_out.exists():
            with csv_out.open('r', encoding='utf-8') as f:
                result['csv_rows'] = list(csv.DictReader(f))

        for row in result['csv_rows']:
            wid = row['waypoint_id']
            if wid in STATIONS and row['result'] == 'SUCCEEDED':
                end_s = float(row['end_sim_s'])
                gt_pt = nearest_gt(traj, end_s)
                if gt_pt is not None:
                    gx, gy, gyaw = STATIONS[wid]
                    gt_xy_err = math.hypot(gt_pt['x_m'] - gx, gt_pt['y_m'] - gy)
                    gt_yaw_err = abs(wrap(gt_pt['yaw_m'] - gyaw))
                    result['ground_truth_stations'][wid] = {
                        'goal_map': {'x': gx, 'y': gy, 'yaw': gyaw},
                        'gt_aligned_map': {
                            'x': gt_pt['x_m'], 'y': gt_pt['y_m'], 'yaw': gt_pt['yaw_m'],
                        },
                        'gt_sim_s': gt_pt['sim_s'],
                        'csv_end_sim_s': end_s,
                        'gt_xy_error_m': round(gt_xy_err, 4),
                        'gt_yaw_error_rad': round(gt_yaw_err, 4),
                        'xy_pass': gt_xy_err <= XY_TOL,
                        'yaw_pass': gt_yaw_err <= YAW_TOL,
                    }

        # Save trajectory CSV and status JSON
        if traj:
            with traj_out.open('w', newline='', encoding='utf-8') as f:
                w = csv.DictWriter(f, fieldnames=list(traj[0].keys()))
                w.writeheader()
                w.writerows(traj)
        status_out.write_text(json.dumps(statuses, indent=2))
        print(f'[{scenario_name}] rc={result["mission_rc"]}, perf={result["performance"]}', flush=True)
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
            if rclpy.ok():
                rclpy.shutdown()
        for name, p, f in reversed(procs):
            shutdowns.append(stop_proc(name, p))
            f.close()
        result['shutdowns'] = shutdowns
        time.sleep(0.5)
        result['survivors_after_shutdown'] = pgrep_atlas()

    return result


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'both'
    OUT.mkdir(parents=True, exist_ok=True)
    summary = {}

    if mode in ('both', 'nominal'):
        res_nom = run_scenario(
            scenario_name='nominal',
            domain_id=192,
            mission_params={
                'run_id': 'm86_nominal_01',
                'goal_timeout_s': '120.0',
                'goal_wall_timeout_s': '240.0',
                'max_retries': '0',
            },
            csv_out=OUT / 'm86_mission_report.csv',
            traj_out=OUT / 'm86_nominal_trajectory.csv',
            status_out=OUT / 'm86_nominal_status.json',
            max_wall_s=360.0,
            measure_stop_after=False,
        )
        summary['nominal'] = res_nom
        (OUT / 'm86_nominal_summary.json').write_text(json.dumps(res_nom, indent=2))

    if mode in ('both', 'fault'):
        res_flt = run_scenario(
            scenario_name='timeout_fault',
            domain_id=193,
            mission_params={
                'run_id': 'm86_timeout_01',
                'goal_timeout_s': '8.0',
                'goal_wall_timeout_s': '25.0',
                'cancel_timeout_s': '10.0',
                'max_retries': '0',
            },
            csv_out=OUT / 'm86_fault_report.csv',
            traj_out=OUT / 'm86_fault_trajectory.csv',
            status_out=OUT / 'm86_fault_status.json',
            max_wall_s=120.0,
            measure_stop_after=True,
        )
        summary['fault_timeout'] = res_flt
        (OUT / 'm86_fault_summary.json').write_text(json.dumps(res_flt, indent=2))

    if mode == 'both':
        (OUT / 'm86_validation_summary.json').write_text(json.dumps(summary, indent=2))
    print('DONE', json.dumps({k: v['mission_rc'] for k, v in summary.items()}))


if __name__ == '__main__':
    main()
