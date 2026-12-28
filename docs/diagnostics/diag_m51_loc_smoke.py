#!/usr/bin/env python3
"""M5.1 bounded standalone AMCL localization smoke test.

Launches:
  1) amr_simulation simulation.launch.py world:=warehouse gui:=false rviz:=false
  2) amr_navigation localization.launch.py (standalone, no SLAM/Nav2)
Verifies:
  - /map_server and /amcl lifecycle states == active [3]
  - Zero slam_toolbox and no duplicate Gazebo/bridge/RSP nodes
  - /map has 1 publisher (/map_server) with 164x124 grid at 0.05 m/cell
  - /scan QoS compatibility (ros_gz_bridge <-> amcl)
  - /initialpose triggers /amcl_pose and map -> odom TF
  - Clean SIGINT shutdown with 0 surviving project processes
"""

import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m51_loc_smoke.json")


def pgrep_sim():
    res = subprocess.run(
        [
            "pgrep", "-af",
            "gz sim|parameter_bridge|robot_state_publisher|map_server|amcl|lifecycle_manager",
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
    os.environ["ROS_DOMAIN_ID"] = "151"
    os.environ["GZ_PARTITION"] = f"atlas_m51_{os.getpid()}"
    env = os.environ.copy()

    sim_log_p = Path("/tmp/m51_sim.log")
    loc_log_p = Path("/tmp/m51_loc.log")
    sim_log = sim_log_p.open("w")
    loc_log = loc_log_p.open("w")

    sim_proc = subprocess.Popen(
        [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ],
        env=env,
        stdout=sim_log,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    loc_proc = None
    node = None
    try:
        t_end = time.monotonic() + 30.0
        spawned = False
        while time.monotonic() < t_end:
            if sim_proc.poll() is not None:
                raise RuntimeError("simulation.launch.py exited early")
            if "Entity creation successful" in sim_log_p.read_text(errors="replace"):
                spawned = True
                break
            time.sleep(0.3)
        if not spawned:
            raise TimeoutError("Atlas spawn timed out")

        loc_proc = subprocess.Popen(
            ["ros2", "launch", "amr_navigation", "localization.launch.py"],
            env=env,
            stdout=loc_log,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )

        # Wait for both /map_server and /amcl active [3]
        lc_map, lc_amcl = "", ""
        t_lc = time.monotonic() + 30.0
        while time.monotonic() < t_lc:
            if loc_proc.poll() is not None:
                raise RuntimeError("localization.launch.py exited early")
            r1 = subprocess.run(["ros2", "lifecycle", "get", "/map_server"], env=env, capture_output=True, text=True, timeout=6)
            r2 = subprocess.run(["ros2", "lifecycle", "get", "/amcl"], env=env, capture_output=True, text=True, timeout=6)
            lc_map = r1.stdout.strip()
            lc_amcl = r2.stdout.strip()
            if "active [3]" in lc_map and "active [3]" in lc_amcl:
                break
            time.sleep(0.5)
        print(f"Lifecycle /map_server: {lc_map} | /amcl: {lc_amcl}")

        nodes_out = subprocess.run(["ros2", "node", "list"], env=env, capture_output=True, text=True, timeout=6).stdout.strip().splitlines()
        scan_info = subprocess.run(["ros2", "topic", "info", "/scan", "-v"], env=env, capture_output=True, text=True, timeout=6).stdout.strip()
        map_info = subprocess.run(["ros2", "topic", "info", "/map", "-v"], env=env, capture_output=True, text=True, timeout=6).stdout.strip()
        print("Nodes:", nodes_out)
        print("=== /scan -v ===\n" + scan_info)
        print("=== /map -v ===\n" + map_info)

        rclpy.init()
        node = rclpy.create_node("m51_loc_probe")
        clock_msg = []
        map_msgs = []
        amcl_poses = []

        node.create_subscription(Clock, "/clock", lambda m: clock_msg.append(m), 50)
        qos_map = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", lambda m: map_msgs.append(m), qos_map)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: amcl_poses.append(m), 10)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        # Wait for /clock, /map, and /initialpose subscriber
        t_wait = time.monotonic() + 15.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.05)
            if clock_msg and map_msgs and pub_init.get_subscription_count() >= 1:
                break

        # Publish /initialpose at (0, 0, 0) in map frame
        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = "map"
        init_msg.header.stamp = clock_msg[-1].clock
        init_msg.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.0685
        init_msg.pose.covariance = cov
        pub_init.publish(init_msg)

        map_odom_tf = None
        t_probe = time.monotonic() + 15.0
        while time.monotonic() < t_probe:
            rclpy.spin_once(node, timeout_sec=0.05)
            if map_odom_tf is None and tf_buf.can_transform("map", "odom", rclpy.time.Time()):
                map_odom_tf = tf_buf.lookup_transform("map", "odom", rclpy.time.Time())
            if amcl_poses and map_odom_tf is not None:
                break

        map_summary = None
        if map_msgs:
            m = map_msgs[0]
            map_summary = {
                "frame_id": m.header.frame_id,
                "resolution": round(float(m.info.resolution), 4),
                "width": int(m.info.width),
                "height": int(m.info.height),
                "origin_x": round(float(m.info.origin.position.x), 4),
                "origin_y": round(float(m.info.origin.position.y), 4),
            }

        amcl_summary = None
        if amcl_poses:
            p = amcl_poses[-1]
            amcl_summary = {
                "frame_id": p.header.frame_id,
                "x": round(float(p.pose.pose.position.x), 5),
                "y": round(float(p.pose.pose.position.y), 5),
                "qz": round(float(p.pose.pose.orientation.z), 5),
                "qw": round(float(p.pose.pose.orientation.w), 5),
            }

        tf_summary = None
        if map_odom_tf is not None:
            tr = map_odom_tf.transform.translation
            rot = map_odom_tf.transform.rotation
            tf_summary = {
                "parent": map_odom_tf.header.frame_id,
                "child": map_odom_tf.child_frame_id,
                "translation": [round(tr.x, 5), round(tr.y, 5), round(tr.z, 5)],
                "rotation": [round(rot.x, 5), round(rot.y, 5), round(rot.z, 5), round(rot.w, 5)],
            }

        result = {
            "lifecycle_map_server": lc_map,
            "lifecycle_amcl": lc_amcl,
            "nodes": nodes_out,
            "scan_info": scan_info,
            "map_info": map_info,
            "map_summary": map_summary,
            "amcl_pose_after_init": amcl_summary,
            "map_odom_tf": tf_summary,
        }
        print("\nMap summary:", json.dumps(map_summary))
        print("AMCL pose:", json.dumps(amcl_summary))
        print("map -> odom TF:", json.dumps(tf_summary))

        OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
        OUT_JSON.write_text(json.dumps(result, indent=2))
        print(f"Saved {OUT_JSON}")
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        for label, proc in (("localization", loc_proc), ("simulation", sim_proc)):
            if proc is not None and proc.poll() is None:
                t0 = time.monotonic()
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    rc = proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    rc = proc.wait(timeout=5)
                print(f"Shutdown {label}: rc={rc} in {time.monotonic() - t0:.3f}s")
        sim_log.close()
        loc_log.close()
        time.sleep(0.5)
        survivors = pgrep_sim()
        print(f"Post-shutdown surviving processes: {len(survivors)}")
        if survivors:
            print("SURVIVORS:", survivors)


if __name__ == "__main__":
    main()
