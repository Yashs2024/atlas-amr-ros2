#!/usr/bin/env python3
"""M7.5 automated guarded-routing and legacy M6 compatibility verification."""

import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m75_routing_check.json")
MANAGED_NODES = [
    "map_server", "amcl", "controller_server", "planner_server",
    "behavior_server", "bt_navigator", "velocity_smoother",
]
EXCLUDED = [
    "smoother_server", "route_server", "waypoint_follower",
    "collision_monitor", "docking_server", "slam_toolbox",
]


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


def run_mode(mode_name, nav_args, domain_id):
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["GZ_PARTITION"] = f"atlas_m75_{mode_name}_{os.getpid()}"
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)

    log_dir = Path(f"/tmp/atlas-m75-{mode_name}")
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
    report = {}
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
        rclpy.init()
        node = rclpy.create_node(f"m75_probe_{mode_name}")
        clocks = []
        edges = {}
        qos_tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Clock, "/clock", lambda m: clocks.append(m), 20)
        node.create_subscription(TFMessage, "/tf", lambda m: [edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id) for t in m.transforms], 100)
        node.create_subscription(TFMessage, "/tf_static", lambda m: [edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id) for t in m.transforms], qos_tl)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        t_wait = time.monotonic() + 25.0
        while not (clocks and pub_init.get_subscription_count() >= 1):
            assert time.monotonic() < t_wait, "AMCL timeout"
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

        start("navigation", ["ros2", "launch", "amr_navigation", "navigation.launch.py"] + nav_args)
        cli = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        nav_ready = cli.wait_for_server(timeout_sec=35.0)
        cli.destroy()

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

        t_spin = time.monotonic() + 2.0
        while time.monotonic() < t_spin:
            rclpy.spin_once(node, timeout_sec=0.05)

        nodes = sorted(node.get_node_names())
        cmd_pubs = [{"node": x.node_name, "type": x.topic_type} for x in node.get_publishers_info_by_topic("/cmd_vel")]
        req_pubs = [{"node": x.node_name, "type": x.topic_type} for x in node.get_publishers_info_by_topic("/cmd_vel_requested")]
        req_subs = sorted(x.node_name for x in node.get_subscriptions_info_by_topic("/cmd_vel_requested"))
        nav_subs = sorted(x.node_name for x in node.get_subscriptions_info_by_topic("/cmd_vel_nav"))
        scan_subs = sorted((x.node_name, str(x.qos_profile.reliability)) for x in node.get_subscriptions_info_by_topic("/scan"))
        nav_log = (log_dir / "navigation.log").read_text(errors="replace")

        report = {
            "mode": mode_name,
            "all_7_active": all("active [3]" in v for v in lc.values()) and len(lc) == 7,
            "lifecycle_states": lc,
            "navigate_to_pose_ready": nav_ready,
            "duplicate_nodes": sorted(n for n in set(nodes) if nodes.count(n) > 1),
            "excluded_servers_present": [e for e in EXCLUDED if any(e in n for n in nodes)],
            "velocity_guard_present": "velocity_guard" in nodes,
            "cmd_vel_publishers": cmd_pubs,
            "cmd_vel_requested_publishers": req_pubs,
            "cmd_vel_requested_subscribers": req_subs,
            "cmd_vel_nav_subscribers": nav_subs,
            "scan_subscribers": scan_subs,
            "tf_parents": {k: sorted(v) for k, v in edges.items()},
            "map_laser_tf_ok": bool(tf_buf.can_transform("map", "laser_link", rclpy.time.Time())),
            "bypass_warning_logged": "explicit legacy M6 bypass mode" in nav_log,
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
        survivors = pgrep_atlas()
        report["shutdown"] = shutdowns
        report["survivors"] = survivors
    return report


def main():
    guarded = run_mode("guarded_default", [], 175)
    legacy = run_mode("legacy_m6_bypass", ["launch_guard:=false", "cmd_vel_topic:=/cmd_vel"], 176)
    out = {
        "guarded_default": guarded,
        "legacy_m6_bypass": legacy,
        "all_passed": (
            guarded["all_7_active"]
            and guarded["navigate_to_pose_ready"]
            and guarded["velocity_guard_present"]
            and guarded["cmd_vel_publishers"] == [{"node": "velocity_guard", "type": "geometry_msgs/msg/Twist"}]
            and guarded["cmd_vel_requested_publishers"] == [{"node": "velocity_smoother", "type": "geometry_msgs/msg/Twist"}]
            and guarded["cmd_vel_requested_subscribers"] == ["velocity_guard"]
            and guarded["cmd_vel_nav_subscribers"] == ["velocity_smoother"]
            and guarded["map_laser_tf_ok"]
            and not guarded["duplicate_nodes"]
            and not guarded["excluded_servers_present"]
            and len(guarded["survivors"]) == 0
            and legacy["all_7_active"]
            and not legacy["velocity_guard_present"]
            and legacy["cmd_vel_publishers"] == [{"node": "velocity_smoother", "type": "geometry_msgs/msg/Twist"}]
            and legacy["bypass_warning_logged"]
            and len(legacy["survivors"]) == 0
        ),
    }
    OUT_JSON.write_text(json.dumps(out, indent=2))
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
