#!/usr/bin/env python3
"""M6.3 bounded integrated visualization smoke test (no autonomous goals).

Launches simulation + localization + navigation + RViz2 (navigation.rviz),
preserving WSLg display variables, initializes AMCL, verifies displays/topics,
costmaps, TF chain, /navigate_to_pose action server, captures screenshot if
a capture tool is available, and shuts down cleanly with 0 survivors.
"""

import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m63_rviz_smoke.json")
OUT_PNG = Path("/home/yash_surve/amr_ws/docs/images/m63_navigation_rviz.png")
RVIZ_CFG = "/home/yash_surve/amr_ws/install/amr_navigation/share/amr_navigation/rviz/navigation.rviz"


def pgrep_sim():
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
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def main():
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "163"
    env["GZ_PARTITION"] = f"atlas_m63_{os.getpid()}"
    os.environ["ROS_DOMAIN_ID"] = "163"
    # Ensure WSLg display variables are set when invoked from a stripped shell
    env.setdefault("DISPLAY", ":0")
    if Path("/run/user/1000").exists():
        env.setdefault("XDG_RUNTIME_DIR", "/run/user/1000")
    if Path("/mnt/wslg/runtime-dir/wayland-0").exists() or env.get("WAYLAND_DISPLAY"):
        env.setdefault("WAYLAND_DISPLAY", "wayland-0")

    log_dir = Path("/tmp/atlas-m63-smoke")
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
        rclpy.init()
        node = rclpy.create_node("m63_rviz_probe")
        clocks = []
        gc_msgs = []
        lc_msgs = []
        node.create_subscription(Clock, "/clock", lambda m: clocks.append(m), 20)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        qos_tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: gc_msgs.append(m), qos_tl)
        node.create_subscription(OccupancyGrid, "/local_costmap/costmap", lambda m: lc_msgs.append(m), qos_tl)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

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

        start("navigation", ["ros2", "launch", "amr_navigation", "navigation.launch.py"])
        rviz_proc = start("rviz", ["rviz2", "-d", RVIZ_CFG, "--ros-args", "-p", "use_sim_time:=true"])

        action_cli = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        nav_ready = action_cli.wait_for_server(timeout_sec=35.0)
        action_cli.destroy()

        t_cm = time.monotonic() + 15.0
        while time.monotonic() < t_cm:
            rclpy.spin_once(node, timeout_sec=0.05)
            if gc_msgs and lc_msgs and tf_buf.can_transform("map", "laser_link", rclpy.time.Time()):
                break

        # Allow RViz to subscribe to all displays and render a few frames
        t_rv = time.monotonic() + 5.0
        while time.monotonic() < t_rv:
            rclpy.spin_once(node, timeout_sec=0.05)

        rviz_topics = [
            "/map", "/global_costmap/costmap", "/local_costmap/costmap",
            "/scan", "/robot_description", "/particle_cloud", "/amcl_pose",
            "/plan", "/local_plan", "/local_costmap/published_footprint",
        ]
        rviz_subs = {}
        for t in rviz_topics:
            subs = [x.node_name for x in node.get_subscriptions_info_by_topic(t)]
            rviz_subs[t] = [s for s in subs if "rviz" in s.lower()]

        screenshot_saved = False
        screenshot_tool = None
        if rviz_proc.poll() is None:
            OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
            if shutil.which("import"):
                screenshot_tool = "import"
                r = subprocess.run(["import", "-window", "root", str(OUT_PNG)], env=env, capture_output=True, text=True, timeout=10)
                screenshot_saved = (r.returncode == 0 and OUT_PNG.exists())
            elif shutil.which("scrot"):
                screenshot_tool = "scrot"
                r = subprocess.run(["scrot", str(OUT_PNG)], env=env, capture_output=True, text=True, timeout=10)
                screenshot_saved = (r.returncode == 0 and OUT_PNG.exists())

        report = {
            "rviz_running_at_check": rviz_proc.poll() is None,
            "navigate_to_pose_action_ready": nav_ready,
            "global_costmap_received": len(gc_msgs) > 0,
            "local_costmap_received": len(lc_msgs) > 0,
            "map_laser_tf_resolved": bool(tf_buf.can_transform("map", "laser_link", rclpy.time.Time())),
            "rviz_subscriptions": rviz_subs,
            "screenshot_tool": screenshot_tool,
            "screenshot_saved": screenshot_saved,
            "rviz_log_tail": (log_dir / "rviz.log").read_text(errors="replace").splitlines()[-20:],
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
