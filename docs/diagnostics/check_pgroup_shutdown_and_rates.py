#!/usr/bin/env python3
"""Check process-group SIGINT (real terminal Ctrl-C) shutdown for simulation.launch.py,
and record live topic rates (/joint_states, /odom, /clock, /tf), RTF, and ground-truth Pose_V format.
"""

import os
import signal
import subprocess
import time
from pathlib import Path


def pgrep_sim():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|ruby|parameter_bridge|robot_state_publisher|rviz2"],
        capture_output=True,
        text=True,
    )
    return [
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and "check_pgroup_shutdown_and_rates.py" not in line
    ]


def test_pgroup_cycle(gui: str, domain_id: int, gz_partition: str, inspect_topics: bool):
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["GZ_PARTITION"] = gz_partition
    log_path = Path(f"/tmp/m2_pgroup_gui_{gui}.log")
    log_f = log_path.open("w")
    proc = subprocess.Popen(
        [
            "ros2",
            "launch",
            "amr_simulation",
            "simulation.launch.py",
            f"gui:={gui}",
            "rviz:=false",
        ],
        env=env,
        stdout=log_f,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        deadline = time.monotonic() + 25.0
        spawned = False
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                break
            if "Entity creation successful" in log_path.read_text(errors="replace"):
                spawned = True
                break
            time.sleep(0.3)
        time.sleep(2.0)

        if inspect_topics and spawned:
            print("=== GZ TOPICS ===")
            print(subprocess.run(["gz", "topic", "-l"], env=env, capture_output=True, text=True, timeout=5).stdout.strip())
            print("=== GZ STATS (n=2) ===")
            print(subprocess.run(["gz", "topic", "-e", "-t", "/world/empty_warehouse/stats", "-n", "2"], env=env, capture_output=True, text=True, timeout=10).stdout.strip())
            print("=== GZ POSE/INFO (n=1) ===")
            print(subprocess.run(["gz", "topic", "-e", "-t", "/world/empty_warehouse/pose/info", "-n", "1"], env=env, capture_output=True, text=True, timeout=10).stdout.strip()[:1500])

            # Test bridging pose/info as PoseArray AND TFMessage briefly to inspect headers/names
            br_posearr = subprocess.Popen(
                [
                    "ros2",
                    "run",
                    "ros_gz_bridge",
                    "parameter_bridge",
                    "/world/empty_warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
                    "--ros-args",
                    "-r",
                    "__node:=diag_pose_arr_bridge",
                    "-r",
                    "/world/empty_warehouse/pose/info:=/diag_gt_pose_array",
                ],
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            br_tf = subprocess.Popen(
                [
                    "ros2",
                    "run",
                    "ros_gz_bridge",
                    "parameter_bridge",
                    "/world/empty_warehouse/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                    "--ros-args",
                    "-r",
                    "__node:=diag_tf_bridge",
                    "-r",
                    "/world/empty_warehouse/pose/info:=/diag_gt_tf",
                ],
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            time.sleep(1.5)
            print("=== BRIDGED /diag_gt_pose_array --once ===")
            print(subprocess.run(["ros2", "topic", "echo", "/diag_gt_pose_array", "--once"], env=env, capture_output=True, text=True, timeout=8).stdout.strip()[:1200])
            print("=== BRIDGED /diag_gt_tf --once ===")
            print(subprocess.run(["ros2", "topic", "echo", "/diag_gt_tf", "--once"], env=env, capture_output=True, text=True, timeout=8).stdout.strip()[:1200])
            br_posearr.terminate()
            br_tf.terminate()
            br_posearr.wait(timeout=5)
            br_tf.wait(timeout=5)

            print("=== ROS TOPIC HZ (wall-clock, 3s window each) ===")
            for t in ["/joint_states", "/odom", "/clock", "/tf"]:
                try:
                    hz = subprocess.run(
                        ["ros2", "topic", "hz", t, "-w", "60"],
                        env=env,
                        capture_output=True,
                        text=True,
                        timeout=4,
                    )
                    print(f"[{t}] {hz.stdout.strip()}")
                except subprocess.TimeoutExpired as exc:
                    out = (exc.stdout or b"").decode("utf-8", "replace").strip()
                    print(f"[{t}] (4s sample)\n{out}")

        # Now send process-group SIGINT (real Ctrl-C behavior)
        t0 = time.monotonic()
        os.killpg(proc.pid, signal.SIGINT)
        try:
            rc = proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            rc = proc.wait(timeout=5)
        dt = time.monotonic() - t0
        time.sleep(0.8)
        survivors = pgrep_sim()
        if survivors:
            subprocess.run(["pkill", "-KILL", "-f", "gz sim|ruby .*gz|parameter_bridge|robot_state_publisher"], check=False)
            time.sleep(0.5)
        log_f.close()
        txt = log_path.read_text(errors="replace")
        print(f"\nPGROUP SIGINT gui={gui}: spawned={spawned} rc={rc} dt={dt:.3f}s sigterm={'SIGTERM' in txt} survivors={len(survivors)}")
        if survivors:
            print("  SURVIVORS:", survivors)
        print("--- TAIL ---")
        print("\n".join(txt.splitlines()[-15:]))
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=5)
        log_f.close()


if __name__ == "__main__":
    test_pgroup_cycle("false", 191, "atlas_pg_false", inspect_topics=True)
    test_pgroup_cycle("true", 192, "atlas_pg_true", inspect_topics=False)
