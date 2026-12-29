#!/usr/bin/env python3
"""M6.2 bounded headless integrated navigation smoke test (no autonomous goals).

Launches:
  1) amr_simulation simulation.launch.py world:=warehouse gui:=false rviz:=false
  2) amr_navigation localization.launch.py
  3) amr_navigation navigation.launch.py (standalone, no excluded servers)
Initializes AMCL with /initialpose at (0, 0, 0), then verifies:
  - All 7 managed lifecycle nodes active [3]
  - NavigateToPose action server available
  - /global_costmap/costmap and /local_costmap/costmap published
  - map -> odom -> base_link -> laser_link TF chain
  - Exactly 1 publisher on /cmd_vel (velocity_smoother, geometry_msgs/msg/Twist)
  - /cmd_vel_nav routing (controller_server & behavior_server -> velocity_smoother)
  - No duplicate nodes, no slam_toolbox, no excluded Nav2 servers
  - No plugin-loading or missing-BT-dependency errors in logs
  - Clean SIGINT shutdown with 0 surviving project processes
"""

import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m62_nav_smoke.json")
MANAGED_NODES = [
    "map_server",
    "amcl",
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "velocity_smoother",
]
EXCLUDED_SERVERS = [
    "smoother_server",
    "route_server",
    "waypoint_follower",
    "collision_monitor",
    "docking_server",
    "slam_toolbox",
]


def pgrep_sim():
    res = subprocess.run(
        [
            "pgrep", "-af",
            "gz sim|parameter_bridge|robot_state_publisher|map_server|amcl|"
            "planner_server|controller_server|behavior_server|bt_navigator|"
            "velocity_smoother|lifecycle_manager",
        ],
        capture_output=True,
        text=True,
    )
    return [
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def main():
    os.environ["ROS_DOMAIN_ID"] = "162"
    os.environ["GZ_PARTITION"] = f"atlas_m62_{os.getpid()}"
    env = os.environ.copy()

    log_dir = Path("/tmp/atlas-m62-smoke")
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
    report = {}
    shutdowns = []
    try:
        sim = start("simulation", [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ])
        t_end = time.monotonic() + 30.0
        while "Entity creation successful" not in (log_dir / "simulation.log").read_text(errors="replace"):
            assert time.monotonic() < t_end and sim.poll() is None, "spawn timeout"
            time.sleep(0.25)

        start("localization", ["ros2", "launch", "amr_navigation", "localization.launch.py"])
        time.sleep(2.0)

        rclpy.init()
        node = rclpy.create_node("m62_smoke_probe")
        clocks = []
        gc_msgs = []
        lc_msgs = []
        edges = {}

        node.create_subscription(Clock, "/clock", lambda m: clocks.append(m), 20)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        qos_tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        qos_vol = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: gc_msgs.append(m), qos_tl)
        node.create_subscription(OccupancyGrid, "/local_costmap/costmap", lambda m: lc_msgs.append(m), qos_vol)
        node.create_subscription(TFMessage, "/tf", lambda m: [edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id) for t in m.transforms], 100)
        node.create_subscription(TFMessage, "/tf_static", lambda m: [edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id) for t in m.transforms], qos_tl)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        # Wait for clock & AMCL initialpose subscriber, then initialize AMCL
        t_wait = time.monotonic() + 25.0
        while not (clocks and pub_init.get_subscription_count() >= 1):
            assert time.monotonic() < t_wait, "AMCL readiness timeout"
            rclpy.spin_once(node, timeout_sec=0.05)

        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = "map"
        init_msg.header.stamp = clocks[-1].clock
        init_msg.pose.pose.orientation.w = 1.0
        init_msg.pose.covariance[0] = 0.25
        init_msg.pose.covariance[7] = 0.25
        init_msg.pose.covariance[35] = 0.0685389
        pub_init.publish(init_msg)

        t_tf = time.monotonic() + 10.0
        while time.monotonic() < t_tf and not tf_buf.can_transform("map", "base_link", rclpy.time.Time()):
            rclpy.spin_once(node, timeout_sec=0.05)

        # Launch navigation stack after AMCL initialization
        start("navigation", ["ros2", "launch", "amr_navigation", "navigation.launch.py"])

        # Poll all 7 managed lifecycle states until active [3]
        lc_states = {}
        t_lc = time.monotonic() + 40.0
        while time.monotonic() < t_lc:
            all_active = True
            for nm in MANAGED_NODES:
                cli = node.create_client(GetState, f"/{nm}/get_state")
                if cli.wait_for_service(timeout_sec=1.0):
                    fut = cli.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
                    if fut.done() and fut.result() is not None:
                        lc_states[nm] = f"{fut.result().current_state.label} [{fut.result().current_state.id}]"
                    else:
                        lc_states[nm] = "timeout"
                else:
                    lc_states[nm] = "unavailable"
                node.destroy_client(cli)
                if "active [3]" not in lc_states[nm]:
                    all_active = False
            if all_active:
                break
            time.sleep(0.5)

        # Wait for both costmaps and map -> laser_link TF
        t_cm = time.monotonic() + 15.0
        while time.monotonic() < t_cm:
            rclpy.spin_once(node, timeout_sec=0.05)
            if gc_msgs and lc_msgs and tf_buf.can_transform("map", "laser_link", rclpy.time.Time()):
                break

        cmd_vel_pubs = [
            {"node": x.node_name, "type": x.topic_type}
            for x in node.get_publishers_info_by_topic("/cmd_vel")
        ]
        cmd_vel_nav_pubs = sorted(
            x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel_nav")
        )
        cmd_vel_nav_subs = sorted(
            x.node_name for x in node.get_subscriptions_info_by_topic("/cmd_vel_nav")
        )
        tf_pubs = sorted(x.node_name for x in node.get_publishers_info_by_topic("/tf"))
        nodes = sorted(node.get_node_names())
        present_excluded = [e for e in EXCLUDED_SERVERS if any(e in n for n in nodes)]
        action_cli = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        nav_to_pose_ready = action_cli.wait_for_server(timeout_sec=10.0)
        action_cli.destroy()

        nav_log = (log_dir / "navigation.log").read_text(errors="replace")
        bad_lines = [
            line for line in nav_log.splitlines()
            if any(k in line.lower() for k in ("error", "failed to load", "exception", "missing", "pluginlib"))
            and "error_code" not in line.lower()
        ]

        report = {
            "lifecycle_states": lc_states,
            "all_7_active": all("active [3]" in v for v in lc_states.values()) and len(lc_states) == 7,
            "nodes": nodes,
            "duplicate_nodes": sorted(n for n in set(nodes) if nodes.count(n) > 1),
            "excluded_servers_present": present_excluded,
            "navigate_to_pose_action_ready": nav_to_pose_ready,
            "global_costmap": {
                "received": len(gc_msgs) > 0,
                "frame_id": gc_msgs[-1].header.frame_id if gc_msgs else None,
                "width": int(gc_msgs[-1].info.width) if gc_msgs else None,
                "height": int(gc_msgs[-1].info.height) if gc_msgs else None,
                "resolution": round(float(gc_msgs[-1].info.resolution), 4) if gc_msgs else None,
            },
            "local_costmap": {
                "received": len(lc_msgs) > 0,
                "frame_id": lc_msgs[-1].header.frame_id if lc_msgs else None,
                "width": int(lc_msgs[-1].info.width) if lc_msgs else None,
                "height": int(lc_msgs[-1].info.height) if lc_msgs else None,
                "resolution": round(float(lc_msgs[-1].info.resolution), 4) if lc_msgs else None,
            },
            "tf_parents": {k: sorted(v) for k, v in edges.items()},
            "tf_publishers": tf_pubs,
            "map_laser_tf_resolved": tf_buf.can_transform("map", "laser_link", rclpy.time.Time()),
            "cmd_vel_publishers": cmd_vel_pubs,
            "cmd_vel_nav_publishers": cmd_vel_nav_pubs,
            "cmd_vel_nav_subscribers": cmd_vel_nav_subs,
            "nav_log_errors": bad_lines[:20],
        }
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        for name, p, f in reversed(procs):
            shutdowns.append(stop(name, p))
            f.close()
        time.sleep(0.5)
        survivors = pgrep_sim()
        report["shutdown"] = shutdowns
        report["survivors"] = survivors
        OUT_JSON.write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
