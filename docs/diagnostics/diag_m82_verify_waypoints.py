#!/usr/bin/env python3
"""M8.2 station verification against warehouse.pgm + live /global_costmap/costmap.

Verifies:
  - Each station is in the connected spawn-center free component (>= 250)
  - All cells within a 0.35 m disk around each station are FREE (>= 250)
  - Live /global_costmap/costmap cell cost at each station == 0
  - Consecutive Euclidean leg lengths >= 2.0 m
  - Saves labeled docs/images/m82_warehouse_stations.png
  - Saves docs/results/m82_waypoints_verification.json
  - Leaves warehouse.pgm/.yaml untouched and shuts down cleanly (0 survivors)
"""

from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
from PIL import Image, ImageDraw
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener
import yaml

MAP_YAML = Path('/home/yash_surve/amr_ws/src/amr_navigation/maps/warehouse.yaml')
WAYPOINTS_YAML = Path('/home/yash_surve/amr_ws/src/amr_mission/config/waypoints.yaml')
OUT_PNG = Path('/home/yash_surve/amr_ws/docs/images/m82_warehouse_stations.png')
OUT_JSON = Path('/home/yash_surve/amr_ws/docs/results/m82_waypoints_verification.json')

CANDIDATES = [
    {'id': 'station_a', 'name': 'East Central Inspection Bay', 'x': 2.80, 'y': 0.00, 'yaw': 0.00},
    {'id': 'station_b', 'name': 'North Corridor Inspection Bay', 'x': 0.20, 'y': 2.30, 'yaw': 3.14},
    {'id': 'station_c', 'name': 'South Corridor Inspection Bay', 'x': -1.00, 'y': -2.30, 'yaw': 0.00},
]
MIN_CLEARANCE_M = 0.35
MIN_LEG_M = 2.0


def load_pgm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    idx = 0
    tokens = []
    while len(tokens) < 4:
        while idx < len(data) and data[idx:idx + 1] in (b' ', b'\t', b'\r', b'\n'):
            idx += 1
        if data[idx:idx + 1] == b'#':
            while idx < len(data) and data[idx:idx + 1] != b'\n':
                idx += 1
            continue
        start = idx
        while idx < len(data) and data[idx:idx + 1] not in (b' ', b'\t', b'\r', b'\n'):
            idx += 1
        tokens.append(data[start:idx].decode('ascii'))
    assert tokens[0] == 'P5', f'Expected P5 PGM, got {tokens[0]}'
    w, h, _ = int(tokens[1]), int(tokens[2]), int(tokens[3])
    while idx < len(data) and data[idx:idx + 1] in (b' ', b'\t', b'\r', b'\n'):
        idx += 1
    return np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape((h, w))


def world_to_px(x, y, ox, oy, res, h):
    col = int(math.floor((x - ox) / res))
    row_from_bottom = int(math.floor((y - oy) / res))
    row = h - 1 - row_from_bottom
    return col, row


def pgrep_atlas():
    res = subprocess.run(
        [
            'pgrep', '-af',
            'gz sim|parameter_bridge|robot_state_publisher|map_server|amcl|'
            'planner_server|controller_server|behavior_server|bt_navigator|'
            'velocity_smoother|velocity_guard|lifecycle_manager',
        ],
        capture_output=True, text=True,
    )
    return [
        line for line in res.stdout.splitlines()
        if 'pgrep' not in line and Path(__file__).name not in line
    ]


def flood_free(pgm: np.ndarray, start_col: int, start_row: int) -> np.ndarray:
    h, w = pgm.shape
    visited = np.zeros((h, w), dtype=bool)
    if pgm[start_row, start_col] < 250:
        return visited
    q = deque([(start_row, start_col)])
    visited[start_row, start_col] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and not visited[nr, nc] and pgm[nr, nc] >= 250:
                visited[nr, nc] = True
                q.append((nr, nc))
    return visited


def min_dist_to_nonfree(pgm: np.ndarray, col: int, row: int, res: float) -> float:
    h, w = pgm.shape
    ys, xs = np.where(pgm < 250)
    dists = np.hypot((xs - col) * res, (ys - row) * res)
    return float(np.min(dists))


def disk_all_free(pgm: np.ndarray, col: int, row: int, res: float, radius_m: float) -> bool:
    h, w = pgm.shape
    r_px = int(math.ceil(radius_m / res))
    for dr in range(-r_px, r_px + 1):
        for dc in range(-r_px, r_px + 1):
            if math.hypot(dc * res, dr * res) <= radius_m:
                nr, nc = row + dr, col + dc
                if nr < 0 or nr >= h or nc < 0 or nc >= w or pgm[nr, nc] < 250:
                    return False
    return True


def costmap_val(msg: OccupancyGrid, mx: float, my: float):
    ox = msg.info.origin.position.x
    oy = msg.info.origin.position.y
    res = msg.info.resolution
    ix = int(math.floor((mx - ox) / res))
    iy = int(math.floor((my - oy) / res))
    if ix < 0 or iy < 0 or ix >= msg.info.width or iy >= msg.info.height:
        return None
    return int(msg.data[iy * msg.info.width + ix])


def render_map_png(pgm, ox, oy, res, stations):
    scale = 6
    h, w = pgm.shape
    rgb = np.stack([pgm, pgm, pgm], axis=-1)
    img = Image.fromarray(rgb, mode='RGB').resize((w * scale, h * scale), resample=Image.NEAREST)
    draw = ImageDraw.Draw(img)
    colors = [(0, 160, 0), (0, 90, 220), (210, 70, 0)]

    # Draw spawn (0, 0) cross
    sc, sr = world_to_px(0.0, 0.0, ox, oy, res, h)
    sx, sy = (sc + 0.5) * scale, (sr + 0.5) * scale
    draw.line([(sx - 8, sy), (sx + 8, sy)], fill=(120, 120, 120), width=2)
    draw.line([(sx, sy - 8), (sx, sy + 8)], fill=(120, 120, 120), width=2)
    draw.text((sx + 10, sy - 10), 'spawn (0,0)', fill=(60, 60, 60))

    r_px = (MIN_CLEARANCE_M / res) * scale
    for st, color in zip(stations, colors):
        c, r = world_to_px(st['x'], st['y'], ox, oy, res, h)
        px, py = (c + 0.5) * scale, (r + 0.5) * scale
        draw.ellipse([(px - r_px, py - r_px), (px + r_px, py + r_px)], outline=color, width=3)
        draw.ellipse([(px - 5, py - 5), (px + 5, py + 5)], fill=color)
        # Heading arrow (image Y is inverted relative to map Y)
        ax = px + math.cos(st['yaw']) * 24
        ay = py - math.sin(st['yaw']) * 24
        draw.line([(px, py), (ax, ay)], fill=color, width=3)
        label = f"{st['id']} ({st['x']:.2f}, {st['y']:.2f})"
        draw.text((px - 42, py - r_px - 16), label, fill=color)

    OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    img.save(OUT_PNG)


def fetch_live_global_costmap():
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '182'
    env['GZ_PARTITION'] = f'atlas_m82_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = '182'

    log_dir = Path('/tmp/atlas-m82-cm')
    log_dir.mkdir(parents=True, exist_ok=True)
    procs = []

    def start(name, cmd):
        f = (log_dir / f'{name}.log').open('w')
        p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        procs.append((name, p, f))
        return p

    node = None
    try:
        sim = start('simulation', [
            'ros2', 'launch', 'amr_simulation', 'simulation.launch.py',
            'world:=warehouse', 'gui:=false', 'rviz:=false',
        ])
        t_end = time.monotonic() + 30.0
        while 'Entity creation successful' not in (log_dir / 'simulation.log').read_text(errors='replace'):
            assert time.monotonic() < t_end and sim.poll() is None, 'spawn timeout'
            time.sleep(0.25)

        start('localization', ['ros2', 'launch', 'amr_navigation', 'localization.launch.py'])
        rclpy.init()
        node = rclpy.create_node('m82_costmap_probe')
        clocks = []
        gc_msgs = []
        qos_tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Clock, '/clock', lambda m: clocks.append(m), 20)
        node.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: gc_msgs.append(m), qos_tl)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        t_w = time.monotonic() + 25.0
        while not (clocks and pub_init.get_subscription_count() >= 1):
            assert time.monotonic() < t_w, 'AMCL readiness timeout'
            rclpy.spin_once(node, timeout_sec=0.05)

        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = 'map'
        init_msg.header.stamp = clocks[-1].clock
        init_msg.pose.pose.orientation.w = 1.0
        init_msg.pose.covariance[0] = 0.25
        init_msg.pose.covariance[7] = 0.25
        init_msg.pose.covariance[35] = 0.0685389
        pub_init.publish(init_msg)

        t_tf = time.monotonic() + 10.0
        while time.monotonic() < t_tf and not tf_buf.can_transform('map', 'base_link', rclpy.time.Time()):
            rclpy.spin_once(node, timeout_sec=0.05)

        start('navigation', ['ros2', 'launch', 'amr_navigation', 'navigation.launch.py'])
        t_cm = time.monotonic() + 35.0
        while time.monotonic() < t_cm and not gc_msgs:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert gc_msgs, 'No /global_costmap/costmap received'
        return gc_msgs[-1]
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        for _, p, f in reversed(procs):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait(timeout=5)
            f.close()
        time.sleep(0.5)


def main():
    meta = yaml.safe_load(MAP_YAML.read_text(encoding='utf-8'))
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    res = float(meta['resolution'])
    pgm = load_pgm(MAP_YAML.parent / meta['image'])
    h, w = pgm.shape

    sc, sr = world_to_px(0.0, 0.0, ox, oy, res, h)
    connected = flood_free(pgm, sc, sr)
    connected_count = int(np.sum(connected))

    gc_msg = fetch_live_global_costmap()
    survivors = pgrep_atlas()

    station_reports = []
    for st in CANDIDATES:
        col, row = world_to_px(st['x'], st['y'], ox, oy, res, h)
        px_val = int(pgm[row, col])
        in_conn = bool(connected[row, col])
        disk_ok = disk_all_free(pgm, col, row, res, MIN_CLEARANCE_M)
        min_clr = min_dist_to_nonfree(pgm, col, row, res)
        cm_cost = costmap_val(gc_msg, st['x'], st['y'])
        station_reports.append({
            **st,
            'pixel_col': col,
            'pixel_row': row,
            'pgm_value': px_val,
            'in_connected_free_component': in_conn,
            'disk_0.35m_all_free': disk_ok,
            'min_clearance_to_nonfree_m': round(min_clr, 4),
            'live_global_costmap_cost': cm_cost,
            'passed': in_conn and disk_ok and min_clr >= MIN_CLEARANCE_M and cm_cost == 0,
        })

    legs = []
    for a, b in zip(CANDIDATES, CANDIDATES[1:]):
        d = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
        legs.append({'from': a['id'], 'to': b['id'], 'euclidean_m': round(d, 4), 'ge_2.0m': d >= MIN_LEG_M})

    render_map_png(pgm, ox, oy, res, CANDIDATES)

    result = {
        'map_resolution_m': res,
        'map_origin': [ox, oy],
        'map_size_px': [w, h],
        'connected_free_cells': connected_count,
        'stations': station_reports,
        'legs': legs,
        'image_path': str(OUT_PNG),
        'survivors': survivors,
        'all_passed': (
            all(s['passed'] for s in station_reports)
            and all(l['ge_2.0m'] for l in legs)
            and len(survivors) == 0
        ),
    }
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
