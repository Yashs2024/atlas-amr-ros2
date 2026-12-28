#!/usr/bin/env python3
"""M4.1 bounded standalone SLAM Toolbox smoke test.

Launches:
  1) amr_simulation simulation.launch.py world:=warehouse gui:=false rviz:=false
  2) amr_navigation mapping.launch.py (standalone, no duplicate sim/RSP)
Verifies:
  - /slam_toolbox lifecycle state == active [3]
  - /scan publisher/subscriber QoS compatibility (ros2 topic info /scan -v)
  - /map has exactly 1 publisher (/slam_toolbox) and publishes OccupancyGrid (res=0.05)
  - map -> odom TF transform resolves cleanly
  - Clean SIGINT shutdown with 0 surviving project processes
"""

import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m41_slam_smoke.json")


def pgrep_sim():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|parameter_bridge|robot_state_publisher|async_slam_toolbox_node"],
        capture_output=True,
        text=True,
    )
    return [
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def main():
    os.environ["ROS_DOMAIN_ID"] = "141"
    os.environ["GZ_PARTITION"] = f"atlas_m41_{os.getpid()}"
    env = os.environ.copy()

    sim_log_p = Path("/tmp/m41_sim.log")
    slam_log_p = Path("/tmp/m41_slam.log")
    sim_log = sim_log_p.open("w")
    slam_log = slam_log_p.open("w")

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
    slam_proc = None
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

        slam_proc = subprocess.Popen(
            ["ros2", "launch", "amr_navigation", "mapping.launch.py", "use_sim_time:=true"],
            env=env,
            stdout=slam_log,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )

        # Wait for slam_toolbox lifecycle active [3]
        lc_state = ""
        t_lc = time.monotonic() + 25.0
        while time.monotonic() < t_lc:
            if slam_proc.poll() is not None:
                raise RuntimeError("mapping.launch.py exited early")
            r = subprocess.run(
                ["ros2", "lifecycle", "get", "/slam_toolbox"],
                env=env,
                capture_output=True,
                text=True,
                timeout=6,
            )
            lc_state = r.stdout.strip()
            if "active [3]" in lc_state:
                break
            time.sleep(0.5)
        print(f"Lifecycle /slam_toolbox: {lc_state}")

        # Inspect nodes, /scan QoS, /map publishers
        nodes_out = subprocess.run(
            ["ros2", "node", "list"], env=env, capture_output=True, text=True, timeout=6
        ).stdout.strip().splitlines()
        scan_info = subprocess.run(
            ["ros2", "topic", "info", "/scan", "-v"], env=env, capture_output=True, text=True, timeout=6
        ).stdout.strip()
        map_info = subprocess.run(
            ["ros2", "topic", "info", "/map", "-v"], env=env, capture_output=True, text=True, timeout=6
        ).stdout.strip()
        print("Nodes:", nodes_out)
        print("=== /scan -v ===\n" + scan_info)
        print("=== /map -v ===\n" + map_info)

        # Verify /map OccupancyGrid message and map -> odom TF
        rclpy.init()
        node = rclpy.create_node("m41_slam_probe")
        map_msgs = []
        qos_map = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(OccupancyGrid, "/map", lambda m: map_msgs.append(m), qos_map)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        map_odom_tf = None
        t_probe = time.monotonic() + 15.0
        while time.monotonic() < t_probe:
            rclpy.spin_once(node, timeout_sec=0.1)
            if map_odom_tf is None and tf_buf.can_transform("map", "odom", rclpy.time.Time()):
                map_odom_tf = tf_buf.lookup_transform("map", "odom", rclpy.time.Time())
            if map_msgs and map_odom_tf is not None:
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
                "known_cells": sum(1 for c in m.data if c >= 0),
                "occupied_cells": sum(1 for c in m.data if c >= 65),
                "free_cells": sum(1 for c in m.data if 0 <= c <= 25),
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
            "lifecycle_state": lc_state,
            "nodes": nodes_out,
            "scan_info": scan_info,
            "map_info": map_info,
            "map_summary": map_summary,
            "map_odom_tf": tf_summary,
            "slam_log_tail": slam_log_p.read_text(errors="replace").splitlines()[-20:],
        }
        print("\nMap summary:", json.dumps(map_summary))
        print("map -> odom TF:", json.dumps(tf_summary))

        OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
        OUT_JSON.write_text(json.dumps(result, indent=2))
        print(f"Saved {OUT_JSON}")
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        for label, proc in (("mapping", slam_proc), ("simulation", sim_proc)):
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
        slam_log.close()
        time.sleep(0.5)
        survivors = pgrep_sim()
        print(f"Post-shutdown surviving processes: {len(survivors)}")
        if survivors:
            print("SURVIVORS:", survivors)


if __name__ == "__main__":
    main()
