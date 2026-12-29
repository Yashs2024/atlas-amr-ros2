#!/usr/bin/env python3
"""M7.6 automated headless Gazebo + AMCL + Nav2 + velocity_guard integration suite."""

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
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

OUT = Path("/home/yash_surve/amr_ws/docs/results")
ALIGN = json.loads((OUT / "m5_map_world_alignment.json").read_text())["world_to_map"]
TX, TY, THETA = ALIGN["tx_m"], ALIGN["ty_m"], ALIGN["yaw_rad"]

MANAGED_NODES = [
    "map_server", "amcl", "controller_server", "planner_server",
    "behavior_server", "bt_navigator", "velocity_smoother",
]
STATUS_NAMES = {
    0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING",
    4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED",
}
XY_TOL = 0.20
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
            "velocity_smoother|velocity_guard|lifecycle_manager",
        ],
        capture_output=True,
        text=True,
    )
    return [
        line for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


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
    return r.returncode == 0 and "true" in r.stdout.lower()


def remove_entity(env, name):
    req = f'name: "{name}" type: MODEL'
    r = subprocess.run(
        ["gz", "service", "-s", "/world/warehouse/remove",
         "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
         "--timeout", "5000", "--req", req],
        env=env, capture_output=True, text=True, timeout=10,
    )
    return r.returncode == 0 and "true" in r.stdout.lower()


def make_pose_stamped(stamp_msg, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = stamp_msg
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def run_part_a_nav_suite():
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "176"
    env["GZ_PARTITION"] = f"atlas_m76a_{os.getpid()}"
    os.environ["ROS_DOMAIN_ID"] = "176"

    log_dir = Path("/tmp/atlas-m76-nav")
    log_dir.mkdir(parents=True, exist_ok=True)
    procs = []

    def start(name, cmd):
        f = (log_dir / f"{name}.log").open("w")
        p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        procs.append((name, p, f))
        return p

    def stop(name, p):
        t0 = time.monotonic()
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                rc = p.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                rc = p.wait(timeout=5)
        else:
            rc = p.returncode
        return {"name": name, "rc": rc, "wall_s": round(time.monotonic() - t0, 3)}

    node = None
    action_cli = None
    shutdowns = []
    goal_results = []
    out = {"tests": [], "preflight": {}}
    try:
        sim = start("simulation", [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ])
        t_end = time.monotonic() + 30.0
        while "Entity creation successful" not in (log_dir / "simulation.log").read_text(errors="replace"):
            assert time.monotonic() < t_end and sim.poll() is None, "spawn timeout"
            time.sleep(0.25)

        start("ground_truth", [
            "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
            "/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
            "--ros-args", "-r", "__node:=m76_gt", "-r", "/world/warehouse/pose/info:=/m76_gt",
        ])
        start("localization", ["ros2", "launch", "amr_navigation", "localization.launch.py"])

        native = subprocess.run(
            ["gz", "topic", "-e", "-t", "/world/warehouse/pose/info", "-n", "1"],
            env=env, capture_output=True, text=True, timeout=10,
        ).stdout
        atlas_idx = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', native).index("atlas")

        rclpy.init()
        node = rclpy.create_node("m76_nav_probe")
        st = {
            "time": None, "clock_msg": None, "gt": None, "odom": None,
            "amcl": None, "min_scan": None, "cmd_vel": (0.0, 0.0),
            "guard_state": "", "guard_blocked_events": 0,
        }

        def on_diag(m):
            for s in m.status:
                if s.name == "amr_safety/velocity_guard":
                    vals = {kv.key: kv.value for kv in s.values}
                    gs = vals.get("state", "")
                    if gs == "OBSTACLE_BLOCKED" and st["guard_state"] != "OBSTACLE_BLOCKED":
                        st["guard_blocked_events"] += 1
                    st["guard_state"] = gs

        qos_tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Clock, "/clock", lambda m: st.update(time=stamp_sec(m.clock), clock_msg=m.clock), 20)
        node.create_subscription(PoseArray, "/m76_gt", lambda m: st.update(gt=(stamp_sec(m.header.stamp), float(m.poses[atlas_idx].position.x), float(m.poses[atlas_idx].position.y), q_yaw(m.poses[atlas_idx].orientation))), qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", lambda m: st.update(odom=m), qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/scan", lambda m: st.update(min_scan=min([r for r in m.ranges if math.isfinite(r) and r >= m.range_min], default=float("inf"))), qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: st.update(amcl=(float(m.pose.pose.position.x), float(m.pose.pose.position.y), q_yaw(m.pose.pose.orientation))), qos_tl)
        node.create_subscription(Twist, "/cmd_vel", lambda m: st.update(cmd_vel=(float(m.linear.x), float(m.angular.z))), 20)
        node.create_subscription(DiagnosticArray, "/diagnostics", on_diag, 20)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        t_wait = time.monotonic() + 25.0
        while not (st["clock_msg"] and st["gt"] and pub_init.get_subscription_count() >= 1):
            assert time.monotonic() < t_wait, "AMCL timeout"
            rclpy.spin_once(node, timeout_sec=0.05)

        _, gx0, gy0, gyaw0 = st["gt"]
        mx0, my0, myaw0 = world_to_map(gx0, gy0, gyaw0)
        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = "map"
        init_msg.header.stamp = st["clock_msg"]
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

        # Default guarded navigation.launch.py!
        start("navigation", ["ros2", "launch", "amr_navigation", "navigation.launch.py"])
        action_cli = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        assert action_cli.wait_for_server(timeout_sec=35.0), "NavigateToPose timeout"

        lc = {}
        t_lc = time.monotonic() + 25.0
        while time.monotonic() < t_lc:
            ok = True
            for nm in MANAGED_NODES:
                c = node.create_client(GetState, f"/{nm}/get_state")
                if c.wait_for_service(timeout_sec=1.0):
                    f = c.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(node, f, timeout_sec=2.0)
                    lc[nm] = f"{f.result().current_state.label} [{f.result().current_state.id}]" if f.done() and f.result() else "timeout"
                else:
                    lc[nm] = "unavailable"
                node.destroy_client(c)
                if "active [3]" not in lc[nm]:
                    ok = False
            if ok:
                break
            time.sleep(0.4)

        cmd_pubs = [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel")]
        req_pubs = [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel_requested")]
        out["preflight"] = {
            "all_7_active": all("active [3]" in v for v in lc.values()) and len(lc) == 7,
            "cmd_vel_publishers": cmd_pubs,
            "cmd_vel_requested_publishers": req_pubs,
            "sole_cmd_vel_is_guard": cmd_pubs == ["velocity_guard"],
        }

        def run_goal(name, gx, gy, gyaw, max_sim_s=95.0, cancel_after_dist=None, expect="SUCCEEDED"):
            st["guard_blocked_events"] = 0
            goal = NavigateToPose.Goal()
            goal.pose = make_pose_stamped(st["clock_msg"], gx, gy, gyaw)
            fb = {"rec": 0}
            t0_s = st["time"]
            t0_w = time.monotonic()
            _, px0, py0, _ = st["gt"]
            last_xy = (px0, py0)
            dist = 0.0
            max_vx, max_wz = 0.0, 0.0
            min_scan = float("inf")
            mem_pk = mem_used_pct()
            canceled = False

            sf = action_cli.send_goal_async(goal, feedback_callback=lambda m: fb.update(rec=int(m.feedback.number_of_recoveries)))
            rclpy.spin_until_future_complete(node, sf, timeout_sec=10.0)
            gh = sf.result()
            rf = gh.get_result_async()
            while not rf.done():
                rclpy.spin_once(node, timeout_sec=0.05)
                _, cx, cy, _ = st["gt"]
                dist += math.hypot(cx - last_xy[0], cy - last_xy[1])
                last_xy = (cx, cy)
                vx, wz = st["cmd_vel"]
                max_vx = max(max_vx, abs(vx))
                max_wz = max(max_wz, abs(wz))
                if st["min_scan"] is not None:
                    min_scan = min(min_scan, st["min_scan"])
                mem_pk = max(mem_pk, mem_used_pct())
                if cancel_after_dist is not None and not canceled and dist >= cancel_after_dist:
                    gh.cancel_goal_async()
                    canceled = True
                if (st["time"] - t0_s > max_sim_s) or (time.monotonic() - t0_w > 180.0):
                    if not canceled:
                        gh.cancel_goal_async()
                        canceled = True
                    break

            if not rf.done():
                rclpy.spin_until_future_complete(node, rf, timeout_sec=10.0)
            status = STATUS_NAMES.get(rf.result().status if rf.done() and rf.result() else 0, "UNKNOWN")
            sim_dt = st["time"] - t0_s
            wall_dt = time.monotonic() - t0_w

            t_stop = time.monotonic() + 1.5
            while time.monotonic() < t_stop:
                rclpy.spin_once(node, timeout_sec=0.05)
            ovx = st["odom"].twist.twist.linear.x if st["odom"] else 0.0
            owz = st["odom"].twist.twist.angular.z if st["odom"] else 0.0
            stopped = abs(ovx) < 0.015 and abs(owz) < 0.015

            _, gxf, gyf, gyawf = st["gt"]
            gmx, gmy, gmyaw = world_to_map(gxf, gyf, gyawf)
            xy_err = math.hypot(gmx - gx, gmy - gy)
            yaw_err = abs(wrap(gmyaw - gyaw))

            if expect == "SUCCEEDED":
                passed = (status == "SUCCEEDED" and xy_err <= XY_TOL and yaw_err <= YAW_TOL and stopped)
            elif expect == "ABORTED":
                passed = (status == "ABORTED" and stopped)
            else:
                passed = (status == expect and stopped)

            rec = {
                "test": name, "goal_x": gx, "goal_y": gy, "goal_yaw": gyaw,
                "status": status, "expected": expect, "passed": passed,
                "recoveries": fb["rec"], "guard_blocked_events": st["guard_blocked_events"],
                "sim_s": round(sim_dt, 3), "wall_s": round(wall_dt, 3),
                "rtf": round(sim_dt / max(wall_dt, 1e-6), 4),
                "dist_m": round(dist, 4),
                "gt_xy_err_m": round(xy_err, 4), "gt_yaw_err_rad": round(yaw_err, 4),
                "max_cmd_vx": round(max_vx, 4), "max_cmd_wz": round(max_wz, 4),
                "min_scan_m": round(min_scan, 4) if math.isfinite(min_scan) else None,
                "stopped_ok": stopped, "mem_peak_pct": mem_pk,
            }
            goal_results.append(rec)
            out["tests"].append(rec)
            print(f"[{name}] {status} pass={passed} gt_xy={xy_err:.3f}m gt_yaw={yaw_err:.3f}rad rec={fb['rec']} guard_blk={st['guard_blocked_events']} min_scan={rec['min_scan_m']} rtf={rec['rtf']}", flush=True)

        run_goal("T1_short_straight", 1.20, 0.00, 0.00, max_sim_s=45.0)
        run_goal("T2_heading_change", 1.20, 0.00, 1.57, max_sim_s=30.0)
        run_goal("T3_sequential_G1", 2.80, 0.00, 0.00, max_sim_s=45.0)
        run_goal("T4_sequential_G2", 0.20, 2.30, 3.14, max_sim_s=75.0)
        run_goal("T5_sequential_G3", -1.00, -2.30, 0.00, max_sim_s=95.0)

        spawn_box(env, "m76_blocker", 0.20, 1.35, 0.30, 1.10, 0.40, 0.60)
        t_obs = time.monotonic() + 3.0
        while time.monotonic() < t_obs:
            rclpy.spin_once(node, timeout_sec=0.05)
        run_goal("T6_obstacle_replan", 0.20, 2.30, 3.14, max_sim_s=110.0)
        remove_entity(env, "m76_blocker")

        run_goal("T7_obstructed_goal", -0.20, -1.35, 0.00, max_sim_s=50.0, expect="ABORTED")
        run_goal("T8_cancel_active", 2.80, 0.00, 0.00, max_sim_s=45.0, cancel_after_dist=0.45, expect="CANCELED")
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
        out["shutdown"] = shutdowns
        out["survivors"] = pgrep_atlas()
        if goal_results:
            with (OUT / "m76_nav_guard_goals.csv").open("w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(goal_results[0].keys()))
                w.writeheader()
                w.writerows(goal_results)
    return out


def run_part_b_physical_stop():
    """Live physics test: forward obstacle stop, GT stopping distance, safe retreat, E-stop & cmd timeout."""
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "177"
    env["GZ_PARTITION"] = f"atlas_m76b_{os.getpid()}"
    os.environ["ROS_DOMAIN_ID"] = "177"

    log_dir = Path("/tmp/atlas-m76-phys")
    log_dir.mkdir(parents=True, exist_ok=True)
    procs = []

    def start(name, cmd):
        f = (log_dir / f"{name}.log").open("w")
        p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        procs.append((name, p, f))
        return p

    def stop(name, p):
        t0 = time.monotonic()
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                rc = p.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                rc = p.wait(timeout=5)
        else:
            rc = p.returncode
        return {"name": name, "rc": rc, "wall_s": round(time.monotonic() - t0, 3)}

    node = None
    shutdowns = []
    res = {}
    try:
        sim = start("simulation", [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ])
        t_end = time.monotonic() + 30.0
        while "Entity creation successful" not in (log_dir / "simulation.log").read_text(errors="replace"):
            assert time.monotonic() < t_end and sim.poll() is None, "spawn timeout"
            time.sleep(0.25)

        start("ground_truth", [
            "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
            "/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
            "--ros-args", "-r", "__node:=m76b_gt", "-r", "/world/warehouse/pose/info:=/m76b_gt",
        ])
        # Standalone velocity_guard (no Nav2 running concurrently!)
        start("safety", ["ros2", "launch", "amr_safety", "safety.launch.py", "use_sim_time:=true"])

        # Spawn stop-test box at x=1.20 (west face at x=1.00)
        assert spawn_box(env, "m76_stop_box", 1.20, 0.0, 0.30, 0.40, 0.80, 0.60)
        box_west_face_x = 1.00

        native = subprocess.run(
            ["gz", "topic", "-e", "-t", "/world/warehouse/pose/info", "-n", "1"],
            env=env, capture_output=True, text=True, timeout=10,
        ).stdout
        atlas_idx = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', native).index("atlas")

        rclpy.init()
        node = rclpy.create_node("m76_phys_probe")
        st = {"gt": None, "cmd_out": (0.0, 0.0), "diag_state": "", "diag_reason": ""}

        def on_diag(m):
            for s in m.status:
                if s.name == "amr_safety/velocity_guard":
                    vals = {kv.key: kv.value for kv in s.values}
                    st["diag_state"] = vals.get("state", "")
                    st["diag_reason"] = vals.get("reason_code", "")

        pub_req = node.create_publisher(Twist, "/cmd_vel_requested", 10)
        node.create_subscription(PoseArray, "/m76b_gt", lambda m: st.update(gt=(stamp_sec(m.header.stamp), float(m.poses[atlas_idx].position.x), float(m.poses[atlas_idx].position.y))), qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel", lambda m: st.update(cmd_out=(float(m.linear.x), float(m.angular.z))), 20)
        node.create_subscription(DiagnosticArray, "/diagnostics", on_diag, 20)
        estop_cli = node.create_client(SetBool, "/safety/estop")

        t_ready = time.monotonic() + 15.0
        while not (st["gt"] and pub_req.get_subscription_count() >= 1):
            assert time.monotonic() < t_ready, "readiness timeout"
            rclpy.spin_once(node, timeout_sec=0.05)
        assert estop_cli.wait_for_service(timeout_sec=5.0)

        # 1. Drive straight at 0.25 m/s until velocity_guard triggers OBSTACLE_BLOCKED
        fwd = Twist()
        fwd.linear.x = 0.25
        trig_x = None
        trig_sim = None
        t_lim = time.monotonic() + 20.0
        while time.monotonic() < t_lim:
            pub_req.publish(fwd)
            rclpy.spin_once(node, timeout_sec=0.02)
            if st["diag_state"] == "OBSTACLE_BLOCKED" and st["cmd_out"][0] == 0.0:
                trig_sim, trig_x, _ = st["gt"]
                break
        assert trig_x is not None, "guard did not trigger OBSTACLE_BLOCKED"

        # Wait until physically at rest in GT
        t_rest = time.monotonic() + 2.0
        while time.monotonic() < t_rest:
            pub_req.publish(fwd)
            rclpy.spin_once(node, timeout_sec=0.02)
        rest_sim, rest_x, _ = st["gt"]

        stop_dist_m = rest_x - trig_x
        unpadded_clearance_m = box_west_face_x - (rest_x + 0.18)
        padded_clearance_m = box_west_face_x - (rest_x + 0.20)
        # Conservative bound: v^2/(2*0.40) + v*0.20 at v=0.25 = 0.128 m
        res["forward_obstacle_stop"] = {
            "trigger_gt_x_m": round(trig_x, 5),
            "rest_gt_x_m": round(rest_x, 5),
            "physical_stopping_distance_m": round(stop_dist_m, 5),
            "unpadded_front_clearance_m": round(unpadded_clearance_m, 5),
            "padded_front_clearance_m": round(padded_clearance_m, 5),
            "within_conservative_bound_0.13m": stop_dist_m <= 0.13,
            "no_contact": unpadded_clearance_m > 0.0,
        }

        # 2. Safe retreat (reverse -0.20 m/s -> guard moves robot away from box)
        rev = Twist()
        rev.linear.x = -0.20
        t_rev = time.monotonic() + 2.5
        while time.monotonic() < t_rev:
            pub_req.publish(rev)
            rclpy.spin_once(node, timeout_sec=0.02)
        _, after_rev_x, _ = st["gt"]
        res["safe_retreat_live"] = {
            "start_x_m": round(rest_x, 5),
            "end_x_m": round(after_rev_x, 5),
            "retreated_m": round(rest_x - after_rev_x, 5),
            "passed": (rest_x - after_rev_x) > 0.08,
        }

        # 3. Live E-stop latch + release without stale-command restart
        fut = estop_cli.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        t_es = time.monotonic() + 0.3
        while time.monotonic() < t_es:
            pub_req.publish(rev)
            rclpy.spin_once(node, timeout_sec=0.02)
        estop_zero = (st["diag_state"] == "ESTOP_LATCHED" and st["cmd_out"] == (0.0, 0.0))

        fut_rel = estop_cli.call_async(SetBool.Request(data=False))
        rclpy.spin_until_future_complete(node, fut_rel, timeout_sec=3.0)
        t_wait_fresh = time.monotonic() + 0.25
        while time.monotonic() < t_wait_fresh:
            rclpy.spin_once(node, timeout_sec=0.02)
        no_stale_restart = (st["diag_reason"] == "WAITING_FOR_FRESH_CMD" and st["cmd_out"] == (0.0, 0.0))
        res["estop_and_no_stale_restart"] = {
            "estop_latched_zero": estop_zero,
            "no_stale_restart_after_release": no_stale_restart,
            "passed": estop_zero and no_stale_restart,
        }

        # 4. Command timeout check (no publish for 0.8 s -> IDLE_CMD_TIMEOUT)
        t_to = time.monotonic() + 0.8
        while time.monotonic() < t_to:
            rclpy.spin_once(node, timeout_sec=0.02)
        res["cmd_timeout_live"] = {
            "diag_state": st["diag_state"],
            "cmd_out": list(st["cmd_out"]),
            "passed": st["diag_state"] == "IDLE_CMD_TIMEOUT" and st["cmd_out"] == (0.0, 0.0),
        }

        remove_entity(env, "m76_stop_box")
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        for name, p, f in reversed(procs):
            shutdowns.append(stop(name, p))
            f.close()
        time.sleep(0.5)
        res["shutdown"] = shutdowns
        res["survivors"] = pgrep_atlas()
    return res


def main():
    part_a = run_part_a_nav_suite()
    part_b = run_part_b_physical_stop()
    all_passed = (
        part_a["preflight"]["all_7_active"]
        and part_a["preflight"]["sole_cmd_vel_is_guard"]
        and all(t["passed"] for t in part_a["tests"])
        and len(part_a["tests"]) == 8
        and len(part_a["survivors"]) == 0
        and part_b["forward_obstacle_stop"]["no_contact"]
        and part_b["forward_obstacle_stop"]["within_conservative_bound_0.13m"]
        and part_b["safe_retreat_live"]["passed"]
        and part_b["estop_and_no_stale_restart"]["passed"]
        and part_b["cmd_timeout_live"]["passed"]
        and len(part_b["survivors"]) == 0
    )
    summary = {
        "part_a_nav_suite": part_a,
        "part_b_physical_stop": part_b,
        "all_passed": all_passed,
    }
    (OUT / "m76_nav_guard_summary.json").write_text(json.dumps(summary, indent=2))
    (OUT / "m76_physical_stop.json").write_text(json.dumps(part_b, indent=2))
    print(json.dumps({"all_passed": all_passed, "part_b": part_b}, indent=2))


if __name__ == "__main__":
    main()
