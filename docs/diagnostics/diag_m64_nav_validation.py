#!/usr/bin/env python3
"""M6.4 bounded autonomous navigation validation runner.

Executes clean ordered bringup (headless Gazebo -> AMCL + /initialpose -> Nav2),
verifies graph/TF/costmaps/QoS/cmd_vel ownership, retests RViz shutdown while
servers remain active, validates candidate goals against saved map + live
costmap, executes the full M6.4/M6.5 NavigateToPose test suite via native
ActionClient, logs timestamped GT/AMCL/odom/scan/cmd_vel metrics, and shuts
down cleanly with zero surviving Atlas processes.
"""

import csv
import json
import math
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

OUT = Path("/home/yash_surve/amr_ws/docs/results")
ALIGN = json.loads((OUT / "m5_map_world_alignment.json").read_text())["world_to_map"]
TX, TY, THETA = ALIGN["tx_m"], ALIGN["ty_m"], ALIGN["yaw_rad"]
RVIZ_CFG = "/home/yash_surve/amr_ws/install/amr_navigation/share/amr_navigation/rviz/navigation.rviz"

MANAGED_NODES = [
    "map_server", "amcl", "controller_server", "planner_server",
    "behavior_server", "bt_navigator", "velocity_smoother",
]
EXCLUDED_SERVERS = [
    "smoother_server", "route_server", "waypoint_follower",
    "collision_monitor", "docking_server", "slam_toolbox",
]
STATUS_NAMES = {
    0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING",
    4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED",
}
XY_TOL_PASS = 0.20
YAW_TOL_PASS = 0.25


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


def mem_used_pct():
    info = {}
    for line in Path("/proc/meminfo").read_text().splitlines():
        k, v = line.split(":", 1)
        info[k] = int(v.strip().split()[0])
    return round(100.0 * (info["MemTotal"] - info["MemAvailable"]) / info["MemTotal"], 2)


def pgrep_atlas():
    res = subprocess.run(
        [
            "pgrep", "-af",
            "gz sim|parameter_bridge|robot_state_publisher|map_server|amcl|"
            "planner_server|controller_server|behavior_server|bt_navigator|"
            "velocity_smoother|lifecycle_manager|rviz2",
        ],
        capture_output=True,
        text=True,
    )
    return [
        line for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def grid_cost(grid_msg, mx, my):
    ox = grid_msg.info.origin.position.x
    oy = grid_msg.info.origin.position.y
    res = grid_msg.info.resolution
    ix = int(math.floor((mx - ox) / res))
    iy = int(math.floor((my - oy) / res))
    if ix < 0 or iy < 0 or ix >= grid_msg.info.width or iy >= grid_msg.info.height:
        return None
    return int(grid_msg.data[iy * grid_msg.info.width + ix])


def footprint_clear_on_grid(grid_msg, mx, my, yaw, hx=0.20, hy=0.21, lethal=99):
    """Checks 4 corners + center + midpoints of padded footprint (0.40 x 0.42 m)."""
    samples = [
        (0.0, 0.0), (hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy),
        (hx, 0.0), (-hx, 0.0), (0.0, hy), (0.0, -hy),
    ]
    c_y, s_y = math.cos(yaw), math.sin(yaw)
    costs = []
    for lx, ly in samples:
        px = mx + c_y * lx - s_y * ly
        py = my + s_y * lx + c_y * ly
        c = grid_cost(grid_msg, px, py)
        if c is None or c < 0 or c >= lethal:
            return False, c
        costs.append(c)
    return True, max(costs)


def make_pose_stamped(frame_id, stamp_msg, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = frame_id
    p.header.stamp = stamp_msg
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def spawn_box(env, name, x, y, z, sx, sy, sz):
    sdf = (
        f'<sdf version="1.8"><model name="{name}"><static>true</static>'
        f'<pose>{x} {y} {z} 0 0 0</pose><link name="link">'
        f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
        f'<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
        f'<material><ambient>0.8 0.2 0.2 1</ambient><diffuse>0.8 0.2 0.2 1</diffuse></material>'
        f'</visual></link></model></sdf>'
    )
    req = f'sdf: "{sdf.replace(chr(34), chr(92) + chr(34))}"'
    r = subprocess.run(
        ["gz", "service", "-s", "/world/warehouse/create",
         "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
         "--timeout", "5000", "--req", req],
        env=env, capture_output=True, text=True, timeout=10,
    )
    return r.returncode == 0 and "true" in r.stdout.lower(), r.stdout.strip() + " " + r.stderr.strip()


def remove_entity(env, name):
    req = f'name: "{name}" type: MODEL'
    r = subprocess.run(
        ["gz", "service", "-s", "/world/warehouse/remove",
         "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
         "--timeout", "5000", "--req", req],
        env=env, capture_output=True, text=True, timeout=10,
    )
    return r.returncode == 0 and "true" in r.stdout.lower()


def main():
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "164"
    env["GZ_PARTITION"] = f"atlas_m64_{os.getpid()}"
    os.environ["ROS_DOMAIN_ID"] = "164"
    env.setdefault("DISPLAY", ":0")
    if Path("/run/user/1000").exists():
        env.setdefault("XDG_RUNTIME_DIR", "/run/user/1000")
    if Path("/mnt/wslg/runtime-dir/wayland-0").exists() or env.get("WAYLAND_DISPLAY"):
        env.setdefault("WAYLAND_DISPLAY", "wayland-0")

    log_dir = Path("/tmp/atlas-m64-val")
    log_dir.mkdir(parents=True, exist_ok=True)
    procs = []

    def start(name, cmd):
        f = (log_dir / f"{name}.log").open("w")
        p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        procs.append((name, p, f))
        return p

    def stop(name, p, sig=signal.SIGINT, wait_s=12.0):
        t0 = time.monotonic()
        used = "SIGINT"
        if p.poll() is None:
            os.killpg(p.pid, sig)
            try:
                rc = p.wait(timeout=wait_s)
            except subprocess.TimeoutExpired:
                used = "SIGTERM"
                os.killpg(p.pid, signal.SIGTERM)
                try:
                    rc = p.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    used = "SIGKILL"
                    os.killpg(p.pid, signal.SIGKILL)
                    rc = p.wait(timeout=5.0)
        else:
            rc = p.returncode
        return {"name": name, "rc": rc, "signal_needed": used, "wall_s": round(time.monotonic() - t0, 3)}

    node = None
    action_cli = None
    shutdowns = []
    ts_rows = []
    goal_results = []
    summary = {"alignment": ALIGN, "tests": []}

    try:
        # 1. Start headless Gazebo
        sim = start("simulation", [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ])
        t_end = time.monotonic() + 30.0
        while "Entity creation successful" not in (log_dir / "simulation.log").read_text(errors="replace"):
            assert time.monotonic() < t_end and sim.poll() is None, "spawn timeout"
            time.sleep(0.25)

        # 2. Start isolated ground-truth bridge + localization
        start("ground_truth", [
            "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
            "/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
            "--ros-args", "-r", "__node:=m64_ground_truth",
            "-r", "/world/warehouse/pose/info:=/m64_ground_truth",
        ])
        start("localization", ["ros2", "launch", "amr_navigation", "localization.launch.py"])

        native = subprocess.run(
            ["gz", "topic", "-e", "-t", "/world/warehouse/pose/info", "-n", "1"],
            env=env, capture_output=True, text=True, timeout=10,
        ).stdout
        atlas_idx = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', native).index("atlas")

        rclpy.init()
        node = rclpy.create_node("m64_validator")
        state = {
            "time": None, "clock_msg": None, "odom": None, "gt": None,
            "amcl": None, "min_scan": None, "map": None, "global_cm": None,
            "local_cm": None, "cmd_vel": (0.0, 0.0), "phase": "startup",
        }
        edges = {}
        last_ts_wall = [0.0]

        def on_clock(m):
            state["time"] = stamp_sec(m.clock)
            state["clock_msg"] = m.clock

        def on_gt(m):
            p = m.poses[atlas_idx]
            state["gt"] = (stamp_sec(m.header.stamp), float(p.position.x), float(p.position.y), q_yaw(p.orientation))
            now_w = time.monotonic()
            if now_w - last_ts_wall[0] >= 0.25 and state["time"] is not None:
                last_ts_wall[0] = now_w
                gx_m, gy_m, gyaw_m = world_to_map(p.position.x, p.position.y, q_yaw(p.orientation))
                ax, ay, ayaw = state["amcl"] if state["amcl"] else (float("nan"), float("nan"), float("nan"))
                vx, wz = state["cmd_vel"]
                ts_rows.append({
                    "sim_s": round(state["time"], 4),
                    "phase": state["phase"],
                    "gt_map_x": round(gx_m, 5), "gt_map_y": round(gy_m, 5), "gt_map_yaw": round(gyaw_m, 5),
                    "amcl_x": round(ax, 5) if not math.isnan(ax) else "",
                    "amcl_y": round(ay, 5) if not math.isnan(ay) else "",
                    "amcl_yaw": round(ayaw, 5) if not math.isnan(ayaw) else "",
                    "cmd_vx": round(vx, 4), "cmd_wz": round(wz, 4),
                    "min_scan_m": round(state["min_scan"], 4) if state["min_scan"] is not None else "",
                })

        def on_scan(m):
            valid = [r for r in m.ranges if math.isfinite(r) and r >= m.range_min]
            state["min_scan"] = min(valid) if valid else float("inf")

        def on_pose(m):
            p = m.pose.pose
            state["amcl"] = (float(p.position.x), float(p.position.y), q_yaw(p.orientation))

        qos_tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Clock, "/clock", on_clock, 20)
        node.create_subscription(PoseArray, "/m64_ground_truth", on_gt, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", lambda m: state.update(odom=m), qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_pose, qos_tl)
        node.create_subscription(Twist, "/cmd_vel", lambda m: state.update(cmd_vel=(m.linear.x, m.angular.z)), 20)
        node.create_subscription(OccupancyGrid, "/map", lambda m: state.update(map=m), qos_tl)
        node.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: state.update(global_cm=m), qos_tl)
        node.create_subscription(OccupancyGrid, "/local_costmap/costmap", lambda m: state.update(local_cm=m), qos_tl)
        node.create_subscription(TFMessage, "/tf", lambda m: [edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id) for t in m.transforms], 100)
        node.create_subscription(TFMessage, "/tf_static", lambda m: [edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id) for t in m.transforms], qos_tl)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        # Wait for clock, GT, map, and AMCL subscriber
        t_wait = time.monotonic() + 25.0
        while not (state["clock_msg"] and state["gt"] and state["map"] and pub_init.get_subscription_count() >= 1):
            assert time.monotonic() < t_wait, "AMCL readiness timeout"
            rclpy.spin_once(node, timeout_sec=0.05)

        # Publish /initialpose at verified spawn transformed into map frame
        _, gx0, gy0, gyaw0 = state["gt"]
        mx0, my0, myaw0 = world_to_map(gx0, gy0, gyaw0)
        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = "map"
        init_msg.header.stamp = state["clock_msg"]
        init_msg.pose.pose.position.x = mx0
        init_msg.pose.pose.position.y = my0
        init_msg.pose.pose.orientation.z = math.sin(myaw0 / 2.0)
        init_msg.pose.pose.orientation.w = math.cos(myaw0 / 2.0)
        init_msg.pose.covariance[0] = 0.25
        init_msg.pose.covariance[7] = 0.25
        init_msg.pose.covariance[35] = 0.0685389
        pub_init.publish(init_msg)

        t_tf = time.monotonic() + 10.0
        while time.monotonic() < t_tf and not tf_buf.can_transform("map", "base_link", rclpy.time.Time()):
            rclpy.spin_once(node, timeout_sec=0.05)

        # 3. Start standalone Nav2 navigation
        start("navigation", ["ros2", "launch", "amr_navigation", "navigation.launch.py"])
        action_cli = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        assert action_cli.wait_for_server(timeout_sec=35.0), "NavigateToPose server timeout"

        # Verify all 7 lifecycle states active [3]
        lc_states = {}
        t_lc = time.monotonic() + 25.0
        while time.monotonic() < t_lc:
            ok = True
            for nm in MANAGED_NODES:
                cli = node.create_client(GetState, f"/{nm}/get_state")
                if cli.wait_for_service(timeout_sec=1.0):
                    fut = cli.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
                    lc_states[nm] = f"{fut.result().current_state.label} [{fut.result().current_state.id}]" if fut.done() and fut.result() else "timeout"
                else:
                    lc_states[nm] = "unavailable"
                node.destroy_client(cli)
                if "active [3]" not in lc_states[nm]:
                    ok = False
            if ok:
                break
            time.sleep(0.4)

        # Wait for costmaps
        t_cm = time.monotonic() + 15.0
        while time.monotonic() < t_cm and not (state["global_cm"] and state["local_cm"] and tf_buf.can_transform("map", "laser_link", rclpy.time.Time())):
            rclpy.spin_once(node, timeout_sec=0.05)

        # Pre-test graph check
        nodes = sorted(node.get_node_names())
        cmd_vel_pubs = [{"node": x.node_name, "type": x.topic_type} for x in node.get_publishers_info_by_topic("/cmd_vel")]
        scan_pubs = [(x.node_name, str(x.qos_profile.reliability)) for x in node.get_publishers_info_by_topic("/scan")]
        scan_subs = [(x.node_name, str(x.qos_profile.reliability)) for x in node.get_subscriptions_info_by_topic("/scan")]
        summary["preflight"] = {
            "lifecycle_states": lc_states,
            "all_7_active": all("active [3]" in v for v in lc_states.values()) and len(lc_states) == 7,
            "duplicate_nodes": sorted(n for n in set(nodes) if nodes.count(n) > 1),
            "excluded_servers_present": [e for e in EXCLUDED_SERVERS if any(e in n for n in nodes)],
            "navigate_to_pose_ready": True,
            "cmd_vel_publishers": cmd_vel_pubs,
            "cmd_vel_nav_subscribers": sorted(x.node_name for x in node.get_subscriptions_info_by_topic("/cmd_vel_nav")),
            "scan_publishers": scan_pubs,
            "scan_subscribers": scan_subs,
            "global_costmap_size": [state["global_cm"].info.width, state["global_cm"].info.height] if state["global_cm"] else None,
            "local_costmap_size": [state["local_cm"].info.width, state["local_cm"].info.height] if state["local_cm"] else None,
            "tf_parents": {k: sorted(v) for k, v in edges.items()},
            "map_laser_tf_ok": bool(tf_buf.can_transform("map", "laser_link", rclpy.time.Time())),
        }

        # 4. Retest RViz shutdown while navigation & localization remain active
        rviz_p = start("rviz_retest", ["rviz2", "-d", RVIZ_CFG, "--ros-args", "-p", "use_sim_time:=true"])
        t_rv = time.monotonic() + 6.0
        while time.monotonic() < t_rv:
            rclpy.spin_once(node, timeout_sec=0.05)
        rviz_alive_before_sig = rviz_p.poll() is None
        rviz_shutdown = stop("rviz_retest", rviz_p, sig=signal.SIGINT, wait_s=10.0)
        procs = [x for x in procs if x[0] != "rviz_retest"]
        summary["rviz_shutdown_retest"] = {
            "alive_before_sigint": rviz_alive_before_sig,
            **rviz_shutdown,
        }

        # Helper to run one NavigateToPose goal
        def run_goal(test_name, gx_goal, gy_goal, gyaw_goal, max_sim_s=90.0, max_wall_s=180.0, cancel_after_dist=None, expect_status="SUCCEEDED"):
            state["phase"] = test_name
            saved_cost = grid_cost(state["map"], gx_goal, gy_goal)
            cm_cost = grid_cost(state["global_cm"], gx_goal, gy_goal)
            fp_ok, fp_max = footprint_clear_on_grid(state["global_cm"], gx_goal, gy_goal, gyaw_goal)

            goal = NavigateToPose.Goal()
            goal.pose = make_pose_stamped("map", state["clock_msg"], gx_goal, gy_goal, gyaw_goal)

            fb_state = {"recoveries": 0, "dist_rem": None}
            def on_fb(fb_msg):
                fb_state["recoveries"] = int(fb_msg.feedback.number_of_recoveries)
                fb_state["dist_rem"] = float(fb_msg.feedback.distance_remaining)

            _, px0, py0, _ = state["gt"]
            t0_sim = state["time"]
            t0_wall = time.monotonic()
            dist_travelled = 0.0
            last_xy = (px0, py0)
            max_vx, max_wz = 0.0, 0.0
            min_scan_m = float("inf")
            mem_peak = mem_used_pct()
            canceled = False

            send_fut = action_cli.send_goal_async(goal, feedback_callback=on_fb)
            rclpy.spin_until_future_complete(node, send_fut, timeout_sec=10.0)
            gh = send_fut.result() if send_fut.done() else None
            if gh is None or not gh.accepted:
                return {
                    "test": test_name, "goal": [gx_goal, gy_goal, gyaw_goal],
                    "saved_map_cost": saved_cost, "global_cm_cost": cm_cost,
                    "footprint_clear": fp_ok, "footprint_max_cost": fp_max,
                    "status": "REJECTED", "expected": expect_status,
                }

            res_fut = gh.get_result_async()
            cancel_fut = None
            while not res_fut.done():
                rclpy.spin_once(node, timeout_sec=0.05)
                _, cx, cy, _ = state["gt"]
                dist_travelled += math.hypot(cx - last_xy[0], cy - last_xy[1])
                last_xy = (cx, cy)
                vx, wz = state["cmd_vel"]
                max_vx = max(max_vx, abs(vx))
                max_wz = max(max_wz, abs(wz))
                if state["min_scan"] is not None:
                    min_scan_m = min(min_scan_m, state["min_scan"])
                mem_peak = max(mem_peak, mem_used_pct())

                if cancel_after_dist is not None and not canceled and dist_travelled >= cancel_after_dist:
                    cancel_fut = gh.cancel_goal_async()
                    canceled = True
                if (state["time"] - t0_sim > max_sim_s) or (time.monotonic() - t0_wall > max_wall_s):
                    if not canceled:
                        cancel_fut = gh.cancel_goal_async()
                        canceled = True
                    break

            if not res_fut.done():
                rclpy.spin_until_future_complete(node, res_fut, timeout_sec=10.0)
            status_code = res_fut.result().status if res_fut.done() and res_fut.result() else 0
            status_name = STATUS_NAMES.get(status_code, str(status_code))
            sim_dt = state["time"] - t0_sim
            wall_dt = time.monotonic() - t0_wall

            # Independent stopping check (1.5 s wall)
            t_stop = time.monotonic() + 1.5
            while time.monotonic() < t_stop:
                rclpy.spin_once(node, timeout_sec=0.05)
            odom_vx = state["odom"].twist.twist.linear.x if state["odom"] else 0.0
            odom_wz = state["odom"].twist.twist.angular.z if state["odom"] else 0.0
            stopped = abs(odom_vx) < 0.015 and abs(odom_wz) < 0.015

            _, gxf, gyf, gyawf = state["gt"]
            gt_mx, gt_my, gt_myaw = world_to_map(gxf, gyf, gyawf)
            gt_xy_err = math.hypot(gt_mx - gx_goal, gt_my - gy_goal)
            gt_yaw_err = abs(wrap(gt_myaw - gyaw_goal))
            ax, ay, ayaw = state["amcl"] if state["amcl"] else (gt_mx, gt_my, gt_myaw)
            amcl_xy_err = math.hypot(ax - gx_goal, ay - gy_goal)
            amcl_yaw_err = abs(wrap(ayaw - gyaw_goal))

            if expect_status == "SUCCEEDED":
                passed = (status_name == "SUCCEEDED" and gt_xy_err <= XY_TOL_PASS and gt_yaw_err <= YAW_TOL_PASS and stopped)
            elif expect_status == "ABORTED":
                passed = (status_name in ("ABORTED", "REJECTED") and stopped)
            elif expect_status == "CANCELED":
                passed = (status_name == "CANCELED" and stopped)
            else:
                passed = (status_name == expect_status)

            rec = {
                "test": test_name,
                "goal_x": gx_goal, "goal_y": gy_goal, "goal_yaw": gyaw_goal,
                "saved_map_cost": saved_cost, "global_cm_cost": cm_cost,
                "footprint_clear": fp_ok, "footprint_max_cost": fp_max,
                "status": status_name, "expected": expect_status, "passed": passed,
                "recoveries": fb_state["recoveries"],
                "sim_s": round(sim_dt, 3), "wall_s": round(wall_dt, 3),
                "rtf": round(sim_dt / max(wall_dt, 1e-6), 4),
                "dist_travelled_m": round(dist_travelled, 4),
                "gt_xy_err_m": round(gt_xy_err, 4), "gt_yaw_err_rad": round(gt_yaw_err, 4),
                "amcl_xy_err_m": round(amcl_xy_err, 4), "amcl_yaw_err_rad": round(amcl_yaw_err, 4),
                "max_cmd_vx": round(max_vx, 4), "max_cmd_wz": round(max_wz, 4),
                "min_scan_m": round(min_scan_m, 4) if math.isfinite(min_scan_m) else None,
                "stop_odom_vx": round(odom_vx, 5), "stop_odom_wz": round(odom_wz, 5),
                "stopped_ok": stopped, "mem_peak_pct": mem_peak,
            }
            goal_results.append(rec)
            summary["tests"].append(rec)
            print(f"[{test_name}] status={status_name} passed={passed} gt_xy={gt_xy_err:.3f}m gt_yaw={gt_yaw_err:.3f}rad rec={fb_state['recoveries']} min_scan={rec['min_scan_m']} rtf={rec['rtf']}", flush=True)
            return rec

        # Execute M6.4 / M6.5 test suite
        run_goal("T1_short_straight", 1.20, 0.00, 0.00, max_sim_s=45.0, expect_status="SUCCEEDED")
        run_goal("T2_heading_change", 1.20, 0.00, 1.57, max_sim_s=30.0, expect_status="SUCCEEDED")
        run_goal("T3_sequential_G1", 2.80, 0.00, 0.00, max_sim_s=45.0, expect_status="SUCCEEDED")
        run_goal("T4_sequential_G2", 0.20, 2.30, 3.14, max_sim_s=75.0, expect_status="SUCCEEDED")
        run_goal("T5_sequential_G3", -1.00, -2.30, 0.00, max_sim_s=95.0, expect_status="SUCCEEDED")

        # T6: Obstacle avoidance & replanning (block north cross-aisle at (0.20, 1.35))
        spawned_ok, spawn_out = spawn_box(env, "m64_blocker_box", 0.20, 1.35, 0.30, 1.10, 0.40, 0.60)
        summary["blocker_box_spawned"] = {"ok": spawned_ok, "output": spawn_out}
        t_obs = time.monotonic() + 3.0
        while time.monotonic() < t_obs:
            rclpy.spin_once(node, timeout_sec=0.05)
        run_goal("T6_obstacle_replan", 0.20, 2.30, 3.14, max_sim_s=95.0, expect_status="SUCCEEDED")
        summary["blocker_box_removed"] = remove_entity(env, "m64_blocker_box")

        # T7: Deeply obstructed goal (inside shelf_south)
        run_goal("T7_obstructed_goal", -0.20, -1.35, 0.00, max_sim_s=45.0, expect_status="ABORTED")

        # T8: Active goal cancellation (send far goal, cancel after moving >0.45 m)
        run_goal("T8_cancel_active", 2.80, 0.00, 0.00, max_sim_s=45.0, cancel_after_dist=0.45, expect_status="CANCELED")

    finally:
        if action_cli is not None:
            action_cli.destroy()
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        for name, p, f in reversed(procs):
            shutdowns.append(stop(name, p))
            f.close()
        time.sleep(0.5)
        survivors = pgrep_atlas()
        summary["shutdown"] = shutdowns
        summary["survivors"] = survivors
        summary["collision_note"] = (
            "Collision inferred via minimum 360-deg planar LiDAR range (laser_link) and "
            "ground-truth continuity; no Gazebo contact sensors are attached to Atlas."
        )
        summary["all_passed"] = all(t.get("passed", False) for t in summary["tests"]) and len(summary["tests"]) == 8

        if goal_results:
            with (OUT / "m64_nav_goals.csv").open("w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(goal_results[0].keys()))
                w.writeheader()
                w.writerows(goal_results)
        if ts_rows:
            with (OUT / "m64_nav_timeseries.csv").open("w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(ts_rows[0].keys()))
                w.writeheader()
                w.writerows(ts_rows)
        (OUT / "m64_nav_validation_summary.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps({"all_passed": summary["all_passed"], "survivors": len(survivors)}, indent=2))


if __name__ == "__main__":
    main()
