#!/usr/bin/env python3
"""M9.5 controlled A/B/C/D WSL2 performance comparison (headless/GUI x RViz)."""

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
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

ROOT = Path('/home/yash_surve/amr_ws')
OUT = ROOT / 'docs' / 'results'
CSV_OUT = OUT / 'm95_performance_trials.csv'
ALIGN = json.loads((OUT / 'm5_map_world_alignment.json').read_text())['world_to_map']
TX, TY, THETA = ALIGN['tx_m'], ALIGN['ty_m'], ALIGN['yaw_rad']

MANAGED_NODES = [
    'map_server', 'amcl', 'controller_server', 'planner_server',
    'behavior_server', 'bt_navigator', 'velocity_smoother',
]
CONFIGS = {
    'A': ('false', 'false', 'Headless Gazebo, RViz off'),
    'B': ('false', 'true', 'Headless Gazebo, RViz on'),
    'C': ('true', 'false', 'Gazebo GUI on, RViz off'),
    'D': ('true', 'true', 'Gazebo GUI on, RViz on'),
}
COLS = [
    'config', 'trial', 'gui', 'rviz', 'domain_id', 'ok',
    'startup_wall_s', 'steady_wall_s', 'steady_sim_s', 'rtf',
    'scan_hz_wall', 'scan_count', 'max_scan_gap_ms',
    'guard_scan_stale_events', 'controller_missed_warnings',
    'cpu_sys_avg_pct', 'cpu_tree_avg_pct',
    'wsl_mem_avg_mb', 'wsl_mem_peak_mb', 'wsl_mem_peak_pct',
    'tree_rss_avg_mb', 'tree_rss_peak_mb',
    'cmd_vel_ownership_ok', 'guard_shutdown_zero_logged',
    'shutdown_rc', 'shutdown_wall_s', 'survivors', 'notes',
]


def stamp_sec(s):
    return s.sec + s.nanosec * 1e-9


def q_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def world_to_map(x, y, yaw):
    return (
        TX + math.cos(THETA) * x - math.sin(THETA) * y,
        TY + math.sin(THETA) * x + math.cos(THETA) * y,
        wrap(yaw + THETA),
    )


def wsl_mem_mb():
    info = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        k, v = line.split(':', 1)
        info[k] = int(v.strip().split()[0])
    tot = info['MemTotal'] / 1024.0
    used = (info['MemTotal'] - info['MemAvailable']) / 1024.0
    return used, 100.0 * used / tot


def proc_stat_cpu():
    vals = [int(x) for x in Path('/proc/stat').read_text().splitlines()[0].split()[1:]]
    idle = vals[3] + vals[4]
    total = sum(vals)
    return idle, total


def tree_pids(root_pid):
    children = {}
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():
            continue
        try:
            st = (p / 'stat').read_text()
            ppid = int(st.rsplit(')', 1)[1].split()[1])
            children.setdefault(ppid, []).append(int(p.name))
        except (OSError, ValueError, IndexError):
            continue
    seen, stack = set(), [root_pid]
    while stack:
        cur = stack.pop()
        if cur in seen:
            continue
        seen.add(cur)
        stack.extend(children.get(cur, []))
    return seen


def tree_rss_and_jiffies(root_pid):
    rss_kb = 0
    jiffies = 0
    for pid in tree_pids(root_pid):
        try:
            st = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
            jiffies += int(st[11]) + int(st[12])
            for line in Path(f'/proc/{pid}/status').read_text().splitlines():
                if line.startswith('VmRSS:'):
                    rss_kb += int(line.split()[1])
                    break
        except (OSError, ValueError, IndexError):
            continue
    return rss_kb / 1024.0, jiffies


def pgrep_atlas():
    r = subprocess.run(
        [
            'pgrep', '-af',
            'gz sim|parameter_bridge|robot_state_publisher|map_server|amcl|'
            'planner_server|controller_server|behavior_server|bt_navigator|'
            'velocity_smoother|velocity_guard|lifecycle_manager|rviz2',
        ],
        capture_output=True, text=True,
    )
    return [l for l in r.stdout.splitlines() if 'pgrep' not in l and Path(__file__).name not in l]


def stop_proc(p, timeout_s=15.0):
    t0 = time.monotonic()
    if p is None:
        return 0, 0.0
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


def append_row(row):
    exists = CSV_OUT.exists() and CSV_OUT.stat().st_size > 0
    with CSV_OUT.open('a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=COLS, lineterminator='\n')
        if not exists:
            w.writeheader()
        w.writerow(row)


def run_trial(cfg_key, trial, domain_id, steady_s=20.0):
    gui, rviz, desc = CONFIGS[cfg_key]
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['GZ_PARTITION'] = f'atlas_m95_{cfg_key}_t{trial}_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    # Ensure WSLg vars remain intact when GUI/RViz enabled
    for k in ('DISPLAY', 'WAYLAND_DISPLAY', 'XDG_RUNTIME_DIR', 'PULSE_SERVER'):
        if k in os.environ:
            env[k] = os.environ[k]

    log_path = Path(f'/tmp/m95_{cfg_key}_t{trial}.log')
    gt_log = Path(f'/tmp/m95_{cfg_key}_t{trial}_gt.log').open('w')
    row = {c: '' for c in COLS}
    row.update({'config': cfg_key, 'trial': trial, 'gui': gui, 'rviz': rviz,
                'domain_id': domain_id, 'ok': False, 'cmd_vel_ownership_ok': True})

    t_launch = time.monotonic()
    p = None
    gt_p = None
    node = None
    with log_path.open('w') as lf:
        p = subprocess.Popen(
            ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
             'mode:=navigation', f'gui:={gui}', f'rviz:={rviz}', 'world:=warehouse'],
            env=env, stdout=lf, stderr=subprocess.STDOUT, text=True, start_new_session=True,
        )
        gt_p = subprocess.Popen(
            ['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge',
             '/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V',
             '--ros-args', '-r', '__node:=m95_gt', '-r', '/world/warehouse/pose/info:=/m95_gt'],
            env=env, stdout=gt_log, stderr=subprocess.STDOUT, text=True, start_new_session=True,
        )
        try:
            # Wait for Atlas spawn
            t_sp = time.monotonic() + 40.0
            atlas_idx = None
            while time.monotonic() < t_sp and atlas_idx is None:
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
                raise RuntimeError('spawn timeout')

            rclpy.init()
            node = rclpy.create_node(f'm95_obs_{cfg_key}_{trial}')
            st = {
                'sim_s': None, 'clock_msg': None, 'gt': None,
                'measuring': False, 'scan_count': 0, 'last_scan_w': None,
                'max_gap_ms': 0.0, 'stale_ev': 0, 'guard_state': '',
            }

            def on_scan(_m):
                if not st['measuring']:
                    return
                nw = time.monotonic()
                st['scan_count'] += 1
                if st['last_scan_w'] is not None:
                    gap = (nw - st['last_scan_w']) * 1000.0
                    st['max_gap_ms'] = max(st['max_gap_ms'], gap)
                st['last_scan_w'] = nw

            def on_diag(m):
                for s in m.status:
                    if s.name == 'amr_safety/velocity_guard':
                        for kv in s.values:
                            if kv.key == 'state':
                                if st['measuring'] and kv.value == 'FAULT' and st['guard_state'] != 'FAULT':
                                    st['stale_ev'] += 1
                                st['guard_state'] = kv.value

            def on_gt(m):
                pos = m.poses[atlas_idx]
                st['gt'] = (float(pos.position.x), float(pos.position.y), q_yaw(pos.orientation))

            node.create_subscription(Clock, '/clock', lambda m: st.update(sim_s=stamp_sec(m.clock), clock_msg=m.clock), 20)
            node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
            node.create_subscription(PoseArray, '/m95_gt', on_gt, qos_profile_sensor_data)
            node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 20)
            pub_init = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            pub_req = node.create_publisher(Twist, '/cmd_vel_requested', 10)
            tf_buf = Buffer()
            TransformListener(tf_buf, node)

            t_w = time.monotonic() + 30.0
            while not (st['clock_msg'] and st['gt'] and pub_init.get_subscription_count() >= 1):
                if time.monotonic() >= t_w:
                    raise RuntimeError('AMCL init timeout')
                rclpy.spin_once(node, timeout_sec=0.05)

            mx0, my0, myaw0 = world_to_map(*st['gt'])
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

            t_lc = time.monotonic() + 45.0
            all_ok = False
            while time.monotonic() < t_lc:
                all_ok = True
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
                        all_ok = False
                        break
                if all_ok:
                    break
                time.sleep(0.4)
            if not all_ok:
                raise RuntimeError('lifecycle activation timeout')

            startup_s = time.monotonic() - t_launch
            row['startup_wall_s'] = round(startup_s, 3)

            # 20 s steady-state workload: gentle alternating forward/reverse via /cmd_vel_requested
            st['measuring'] = True
            clk_hz = os.sysconf('SC_CLK_TCK')
            ncpu = os.cpu_count() or 1
            idle0, tot0 = proc_stat_cpu()
            _, jif0 = tree_rss_and_jiffies(p.pid)
            sim0 = st['sim_s']
            w0 = time.monotonic()
            wsl_samples, tree_samples = [], []
            own_ok = True
            last_s = w0
            cmd = Twist()
            while (time.monotonic() - w0) < steady_s:
                el = time.monotonic() - w0
                cmd.linear.x = 0.12 if int(el // 5.0) % 2 == 0 else -0.12
                pub_req.publish(cmd)
                rclpy.spin_once(node, timeout_sec=0.05)
                if (time.monotonic() - last_s) >= 1.0:
                    last_s = time.monotonic()
                    wm, wp = wsl_mem_mb()
                    tr, _ = tree_rss_and_jiffies(p.pid)
                    wsl_samples.append((wm, wp))
                    tree_samples.append(tr)
                    cp = [x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel')]
                    if cp != ['velocity_guard']:
                        own_ok = False

            # Explicit zero stop
            z = Twist()
            for _ in range(5):
                pub_req.publish(z)
                rclpy.spin_once(node, timeout_sec=0.03)
            st['measuring'] = False
            w_dur = time.monotonic() - w0
            sim_dur = (st['sim_s'] - sim0) if (sim0 is not None and st['sim_s'] is not None) else 0.0
            idle1, tot1 = proc_stat_cpu()
            _, jif1 = tree_rss_and_jiffies(p.pid)

            dtot = max(1, tot1 - tot0)
            cpu_sys = 100.0 * (1.0 - (idle1 - idle0) / dtot)
            cpu_tree = 100.0 * ((jif1 - jif0) / clk_hz) / max(0.1, w_dur)

            row.update({
                'ok': True,
                'steady_wall_s': round(w_dur, 3),
                'steady_sim_s': round(sim_dur, 3),
                'rtf': round(sim_dur / w_dur, 4) if w_dur > 0 else 0.0,
                'scan_hz_wall': round(st['scan_count'] / w_dur, 3) if w_dur > 0 else 0.0,
                'scan_count': st['scan_count'],
                'max_scan_gap_ms': round(st['max_gap_ms'], 2),
                'guard_scan_stale_events': st['stale_ev'],
                'cpu_sys_avg_pct': round(cpu_sys, 2),
                'cpu_tree_avg_pct': round(cpu_tree, 2),
                'wsl_mem_avg_mb': round(sum(x[0] for x in wsl_samples) / len(wsl_samples), 1) if wsl_samples else 0.0,
                'wsl_mem_peak_mb': round(max(x[0] for x in wsl_samples), 1) if wsl_samples else 0.0,
                'wsl_mem_peak_pct': round(max(x[1] for x in wsl_samples), 2) if wsl_samples else 0.0,
                'tree_rss_avg_mb': round(sum(tree_samples) / len(tree_samples), 1) if tree_samples else 0.0,
                'tree_rss_peak_mb': round(max(tree_samples), 1) if tree_samples else 0.0,
                'cmd_vel_ownership_ok': own_ok,
                'notes': desc,
            })
        except Exception as exc:
            row['notes'] = f'ERROR:{exc}'
        finally:
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    pass
                if rclpy.ok():
                    rclpy.shutdown()
            rc, sd_s = stop_proc(p, 15.0)
            stop_proc(gt_p, 5.0)
            row['shutdown_rc'] = rc
            row['shutdown_wall_s'] = sd_s
    gt_log.close()
    txt = log_path.read_text(errors='replace')
    row['controller_missed_warnings'] = txt.count('Control loop missed its desired rate')
    row['guard_shutdown_zero_logged'] = 'Published shutdown zero /cmd_vel' in txt
    time.sleep(0.5)
    row['survivors'] = len(pgrep_atlas())
    print(
        f'[{cfg_key} t{trial}] ok={row["ok"]} rtf={row["rtf"]} scan_hz={row["scan_hz_wall"]} '
        f'gap_ms={row["max_scan_gap_ms"]} tree_rss={row["tree_rss_peak_mb"]}MB '
        f'cpu_tree={row["cpu_tree_avg_pct"]}% rc={row["shutdown_rc"]} surv={row["survivors"]}',
        flush=True,
    )
    return row


def main():
    cfgs = sys.argv[1:] if len(sys.argv) > 1 else ['A', 'B', 'C', 'D']
    OUT.mkdir(parents=True, exist_ok=True)
    if CSV_OUT.exists():
        existing = {(r['config'], int(r['trial'])) for r in csv.DictReader(CSV_OUT.open())}
    else:
        existing = set()
    dom = 150
    for c in cfgs:
        for t in (1, 2, 3):
            if (c, t) in existing:
                print(f'[{c} t{t}] already done, skipping', flush=True)
                dom += 1
                continue
            append_row(run_trial(c, t, dom))
            dom += 1


if __name__ == '__main__':
    main()
