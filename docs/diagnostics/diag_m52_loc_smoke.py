#!/usr/bin/env python3
"""M5.2 bounded AMCL localization smoke test.

Verifies:
  - /map_server and /amcl lifecycle states == active [3]
  - /initialpose initialization -> /amcl_pose & /particle_cloud
  - /particle_cloud (nav2_msgs/msg/ParticleCloud, BEST_EFFORT/VOLATILE)
  - /amcl_pose (geometry_msgs/msg/PoseWithCovarianceStamped, RELIABLE/VOLATILE)
  - map -> odom -> base_link TF chain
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
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m52_loc_smoke.json")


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
    os.environ["ROS_DOMAIN_ID"] = "152"
    os.environ["GZ_PARTITION"] = f"atlas_m52_{os.getpid()}"
    env = os.environ.copy()

    sim_log_p = Path("/tmp/m52_sim.log")
    loc_log_p = Path("/tmp/m52_loc.log")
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
        print("Nodes:", nodes_out)

        rclpy.init()
        node = rclpy.create_node("m52_loc_probe")
        clock_msg = []
        map_msgs = []
        amcl_poses = []
        particle_clouds = []

        node.create_subscription(Clock, "/clock", lambda m: clock_msg.append(m), 50)
        qos_map = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        qos_pc = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(OccupancyGrid, "/map", lambda m: map_msgs.append(m), qos_map)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: amcl_poses.append(m), 10)
        node.create_subscription(ParticleCloud, "/particle_cloud", lambda m: particle_clouds.append(m), qos_pc)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        t_wait = time.monotonic() + 15.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.05)
            if clock_msg and map_msgs and pub_init.get_subscription_count() >= 1:
                break

        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = "map"
        init_msg.header.stamp = clock_msg[-1].clock
        init_msg.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.06853891909122467
        init_msg.pose.covariance = cov
        pub_init.publish(init_msg)

        map_odom_tf = None
        map_base_tf = None
        t_probe = time.monotonic() + 15.0
        while time.monotonic() < t_probe:
            rclpy.spin_once(node, timeout_sec=0.05)
            if map_odom_tf is None and tf_buf.can_transform("map", "odom", rclpy.time.Time()):
                map_odom_tf = tf_buf.lookup_transform("map", "odom", rclpy.time.Time())
            if map_base_tf is None and tf_buf.can_transform("map", "base_link", rclpy.time.Time()):
                map_base_tf = tf_buf.lookup_transform("map", "base_link", rclpy.time.Time())
            if amcl_poses and particle_clouds and map_odom_tf is not None and map_base_tf is not None:
                break

        amcl_pose_info = subprocess.run(["ros2", "topic", "info", "/amcl_pose", "-v"], env=env, capture_output=True, text=True, timeout=6).stdout.strip()
        pc_info = subprocess.run(["ros2", "topic", "info", "/particle_cloud", "-v"], env=env, capture_output=True, text=True, timeout=6).stdout.strip()
        print("=== /amcl_pose -v ===\n" + amcl_pose_info)
        print("=== /particle_cloud -v ===\n" + pc_info)

        amcl_summary = None
        if amcl_poses:
            p = amcl_poses[-1]
            amcl_summary = {
                "frame_id": p.header.frame_id,
                "x": round(float(p.pose.pose.position.x), 5),
                "y": round(float(p.pose.pose.position.y), 5),
                "qz": round(float(p.pose.pose.orientation.z), 5),
                "qw": round(float(p.pose.pose.orientation.w), 5),
                "cov_x": round(float(p.pose.covariance[0]), 5),
                "cov_y": round(float(p.pose.covariance[7]), 5),
                "cov_yaw": round(float(p.pose.covariance[35]), 5),
            }

        pc_summary = None
        if particle_clouds:
            pc = particle_clouds[-1]
            pc_summary = {
                "frame_id": pc.header.frame_id,
                "num_particles": len(pc.particles),
            }

        def fmt_tf(t):
            if t is None:
                return None
            return {
                "parent": t.header.frame_id,
                "child": t.child_frame_id,
                "translation": [round(t.transform.translation.x, 5), round(t.transform.translation.y, 5), round(t.transform.translation.z, 5)],
                "rotation": [round(t.transform.rotation.x, 5), round(t.transform.rotation.y, 5), round(t.transform.rotation.z, 5), round(t.transform.rotation.w, 5)],
            }

        result = {
            "lifecycle_map_server": lc_map,
            "lifecycle_amcl": lc_amcl,
            "nodes": nodes_out,
            "amcl_pose_info": amcl_pose_info,
            "particle_cloud_info": pc_info,
            "amcl_pose_after_init": amcl_summary,
            "particle_cloud_after_init": pc_summary,
            "map_odom_tf": fmt_tf(map_odom_tf),
            "map_base_link_tf": fmt_tf(map_base_tf),
        }
        print("\nAMCL pose:", json.dumps(amcl_summary))
        print("Particle cloud:", json.dumps(pc_summary))
        print("map -> odom TF:", json.dumps(result["map_odom_tf"]))
        print("map -> base_link TF:", json.dumps(result["map_base_link_tf"]))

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
