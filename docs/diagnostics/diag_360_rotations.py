#!/usr/bin/env python3
"""Diagnostic Run 2:
- Launches clean headless simulation.launch.py + external timestamped ground-truth bridge (PoseArray).
- Verifies atlas index in /world/empty_warehouse/pose/info, topic rates (/joint_states, /odom, /clock), and RTF.
- Executes 3x 360-deg CCW and 3x 360-deg CW rotations at w = ±0.5 rad/s.
- Accounts for yaw angle wrapping and compares rest-to-rest odometry vs timestamped Gazebo ground truth.
- Saves detailed time-series CSV and summary CSV under docs/results/.
"""

import csv
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_rpy(q):
    # q has x, y, z, w
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def stamp_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def pgrep_sim():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|ruby|parameter_bridge|robot_state_publisher|rviz2"],
        capture_output=True,
        text=True,
    )
    return [
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def find_atlas_pose_index(env) -> int:
    res = subprocess.run(
        ["gz", "topic", "-e", "-t", "/world/empty_warehouse/pose/info", "-n", "1"],
        env=env,
        capture_output=True,
        text=True,
        timeout=10,
    )
    names = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', res.stdout)
    if "atlas" not in names:
        raise RuntimeError(f"Could not find 'atlas' in pose/info names: {names}")
    return names.index("atlas")


def sample_gz_stats(env):
    res = subprocess.run(
        ["gz", "topic", "-e", "-t", "/world/empty_warehouse/stats", "-n", "1"],
        env=env,
        capture_output=True,
        text=True,
        timeout=6,
    )
    m_rtf = re.search(r"real_time_factor:\s*([0-9eE.+-]+)", res.stdout)
    m_sim = re.search(r"sim_time\s*\{\s*sec:\s*(\d+)\s*(?:nsec:\s*(\d+))?", res.stdout)
    rtf = float(m_rtf.group(1)) if m_rtf else float("nan")
    sim_t = (
        int(m_sim.group(1)) + (int(m_sim.group(2)) * 1e-9 if m_sim.group(2) else 0.0)
        if m_sim
        else float("nan")
    )
    return sim_t, rtf


def main():
    domain_id = 211
    gz_part = "atlas_diag_360"
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ["GZ_PARTITION"] = gz_part
    env = os.environ.copy()

    sim_log = Path("/tmp/m2_diag_360_sim.log").open("w")
    sim_proc = subprocess.Popen(
        ["ros2", "launch", "amr_simulation", "simulation.launch.py", "gui:=false", "rviz:=false"],
        env=env,
        stdout=sim_log,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    gt_proc = None
    try:
        # Wait for atlas spawn
        deadline = time.monotonic() + 30.0
        spawned = False
        while time.monotonic() < deadline:
            if sim_proc.poll() is not None:
                raise RuntimeError("simulation.launch.py exited prematurely")
            if "Entity creation successful" in Path("/tmp/m2_diag_360_sim.log").read_text(errors="replace"):
                spawned = True
                break
            time.sleep(0.3)
        if not spawned:
            raise TimeoutError("Timed out waiting for Atlas spawn")

        atlas_idx = find_atlas_pose_index(env)
        print(f"Verified atlas index in /world/empty_warehouse/pose/info: {atlas_idx}")

        gt_proc = subprocess.Popen(
            [
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                "/world/empty_warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
                "--ros-args",
                "-r",
                "__node:=diag_gt_pose_bridge",
                "-r",
                "/world/empty_warehouse/pose/info:=/diag_gt_poses",
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )

        rclpy.init()
        node = rclpy.create_node("diag_360_runner")
        pub = node.create_publisher(Twist, "/cmd_vel", 10)

        state = {
            "clock": None,
            "odom": None,
            "gt": None,
            "joints": None,
            "phase": "init_settle",
            "cmd_v": 0.0,
            "cmd_w": 0.0,
        }
        odom_stamps = []
        gt_stamps = []
        js_stamps = []
        clock_stamps = []
        rows = []

        def on_clock(m: Clock):
            t = m.clock.sec + m.clock.nanosec * 1e-9
            state["clock"] = t
            clock_stamps.append((time.monotonic(), t))

        def on_odom(m: Odometry):
            state["odom"] = m
            odom_stamps.append((time.monotonic(), stamp_sec(m.header.stamp)))

        def on_gt(m: PoseArray):
            state["gt"] = m
            gt_stamps.append((time.monotonic(), stamp_sec(m.header.stamp)))

        def on_joints(m: JointState):
            state["joints"] = m
            js_stamps.append((time.monotonic(), stamp_sec(m.header.stamp)))

        node.create_subscription(Clock, "/clock", on_clock, 200)
        node.create_subscription(Odometry, "/odom", on_odom, 50)
        node.create_subscription(PoseArray, "/diag_gt_poses", on_gt, qos_profile_sensor_data)
        node.create_subscription(JointState, "/joint_states", on_joints, qos_profile_sensor_data)

        def record_sample():
            o = state["odom"]
            g = state["gt"]
            j = state["joints"]
            if o is None or g is None or j is None or len(g.poses) <= atlas_idx:
                return None
            gp = g.poses[atlas_idx]
            _, _, oyaw = quat_to_rpy(o.pose.pose.orientation)
            groll, gpitch, gyaw = quat_to_rpy(gp.orientation)
            jpos = list(j.position) if len(j.position) >= 2 else [0.0, 0.0]
            jvel = list(j.velocity) if len(j.velocity) >= 2 else [0.0, 0.0]
            row = {
                "sim_t_clock": state["clock"] or 0.0,
                "odom_stamp_s": stamp_sec(o.header.stamp),
                "gt_stamp_s": stamp_sec(g.header.stamp),
                "js_stamp_s": stamp_sec(j.header.stamp),
                "phase": state["phase"],
                "cmd_v": state["cmd_v"],
                "cmd_w": state["cmd_w"],
                "odom_x": o.pose.pose.position.x,
                "odom_y": o.pose.pose.position.y,
                "odom_yaw": oyaw,
                "odom_v": o.twist.twist.linear.x,
                "odom_w": o.twist.twist.angular.z,
                "gt_x": gp.position.x,
                "gt_y": gp.position.y,
                "gt_z": gp.position.z,
                "gt_roll": groll,
                "gt_pitch": gpitch,
                "gt_yaw": gyaw,
                "jpos_l": jpos[0],
                "jpos_r": jpos[1],
                "jvel_l": jvel[0],
                "jvel_r": jvel[1],
            }
            rows.append(row)
            return row

        # Wait for all streams + cmd_vel bridge subscriber
        t_wait = time.monotonic() + 20.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.02)
            if (
                state["clock"] is not None
                and state["odom"] is not None
                and state["gt"] is not None
                and state["joints"] is not None
                and pub.get_subscription_count() >= 1
            ):
                break
        if state["gt"] is None or pub.get_subscription_count() < 1:
            raise RuntimeError("Bridge/streams failed to connect")

        def run_sim_phase(phase_name: str, v: float, w: float, sim_dur: float, hz: float = 20.0):
            state["phase"] = phase_name
            state["cmd_v"] = v
            state["cmd_w"] = w
            t0 = state["clock"]
            next_pub_sim = t0
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
            wall_deadline = time.monotonic() + max(15.0, sim_dur * 4.0)
            last_odom_t = -1.0
            while state["clock"] - t0 < sim_dur and time.monotonic() < wall_deadline:
                if state["clock"] >= next_pub_sim:
                    pub.publish(msg)
                    next_pub_sim += 1.0 / hz
                rclpy.spin_once(node, timeout_sec=0.005)
                if state["odom"] is not None:
                    ot = stamp_sec(state["odom"].header.stamp)
                    if ot != last_odom_t:
                        record_sample()
                        last_odom_t = ot

        def wait_rest(phase_name: str, min_sim_s: float = 1.5):
            state["phase"] = phase_name
            state["cmd_v"] = 0.0
            state["cmd_w"] = 0.0
            t0 = state["clock"]
            msg = Twist()
            next_pub_sim = t0
            settled_since = None
            wall_deadline = time.monotonic() + 25.0
            last_odom_t = -1.0
            while time.monotonic() < wall_deadline:
                if state["clock"] >= next_pub_sim:
                    pub.publish(msg)
                    next_pub_sim += 0.05
                rclpy.spin_once(node, timeout_sec=0.005)
                if state["odom"] is not None:
                    ot = stamp_sec(state["odom"].header.stamp)
                    if ot != last_odom_t:
                        r = record_sample()
                        last_odom_t = ot
                        if r is not None:
                            at_rest = (
                                abs(r["odom_v"]) < 1e-5
                                and abs(r["odom_w"]) < 1e-5
                                and abs(r["jvel_l"]) < 1e-4
                                and abs(r["jvel_r"]) < 1e-4
                            )
                            if at_rest:
                                if settled_since is None:
                                    settled_since = state["clock"]
                            else:
                                settled_since = None
                            if (
                                settled_since is not None
                                and (state["clock"] - t0) >= min_sim_s
                                and (state["clock"] - settled_since) >= 0.5
                            ):
                                break

        # Measure baseline rates during 3.0s settle
        wait_rest("init_settle", min_sim_s=3.0)
        _, rtf_rest = sample_gz_stats(env)

        # 3x CCW 360-deg, 3x CW 360-deg at w = +/-0.5 rad/s
        # Exact trapezoidal target: 2*pi / 0.5 = 12.56637s
        t_360 = 2.0 * math.pi / 0.5
        maneuvers = [
            ("ccw_360_1", 0.5),
            ("ccw_360_2", 0.5),
            ("ccw_360_3", 0.5),
            ("cw_360_1", -0.5),
            ("cw_360_2", -0.5),
            ("cw_360_3", -0.5),
        ]

        summary = []
        for mname, w_cmd in maneuvers:
            r_start = rows[-1]
            idx_start = len(rows) - 1
            run_sim_phase(mname, 0.0, w_cmd, t_360, hz=20.0)
            wait_rest(f"{mname}_stop", min_sim_s=1.2)
            idx_end = len(rows) - 1
            seg = rows[idx_start : idx_end + 1]

            # Unwrapped yaw integration over full rest-to-rest span
            odom_dyaw = sum(
                wrap_angle(seg[k]["odom_yaw"] - seg[k - 1]["odom_yaw"])
                for k in range(1, len(seg))
            )
            gt_dyaw = sum(
                wrap_angle(seg[k]["gt_yaw"] - seg[k - 1]["gt_yaw"])
                for k in range(1, len(seg))
            )
            # Also direct wheel joint integration check: (d_r - d_l) * R / sep
            dl = seg[-1]["jpos_l"] - seg[0]["jpos_l"]
            dr = seg[-1]["jpos_r"] - seg[0]["jpos_r"]
            wheel_dyaw = (dr - dl) * 0.05 / 0.34

            gt_dx = seg[-1]["gt_x"] - seg[0]["gt_x"]
            gt_dy = seg[-1]["gt_y"] - seg[0]["gt_y"]
            gt_dxy = math.hypot(gt_dx, gt_dy)
            gt_span = math.hypot(
                max(x["gt_x"] for x in seg) - min(x["gt_x"] for x in seg),
                max(x["gt_y"] for x in seg) - min(x["gt_y"] for x in seg),
            )
            max_pitch_deg = max(abs(x["gt_pitch"]) for x in seg) * 180.0 / math.pi
            max_roll_deg = max(abs(x["gt_roll"]) for x in seg) * 180.0 / math.pi
            err_rad = odom_dyaw - gt_dyaw
            err_pct = (abs(odom_dyaw) - abs(gt_dyaw)) / abs(gt_dyaw) * 100.0
            eff_sep = 0.34 * (abs(odom_dyaw) / abs(gt_dyaw))

            summary.append(
                {
                    "maneuver": mname,
                    "w_cmd": w_cmd,
                    "sim_dur_s": round(seg[-1]["sim_t_clock"] - seg[0]["sim_t_clock"], 4),
                    "odom_dyaw_rad": round(odom_dyaw, 6),
                    "wheel_dyaw_rad": round(wheel_dyaw, 6),
                    "gt_dyaw_rad": round(gt_dyaw, 6),
                    "dyaw_err_rad": round(err_rad, 6),
                    "dyaw_err_deg": round(err_rad * 180.0 / math.pi, 4),
                    "mag_err_pct": round(err_pct, 4),
                    "eff_wheel_sep_m": round(eff_sep, 5),
                    "gt_net_drift_m": round(gt_dxy, 6),
                    "gt_xy_span_m": round(gt_span, 6),
                    "max_pitch_deg": round(max_pitch_deg, 6),
                    "max_roll_deg": round(max_roll_deg, 6),
                    "gt_stamp_lag_end_s": round(seg[-1]["odom_stamp_s"] - seg[-1]["gt_stamp_s"], 4),
                }
            )
            print(
                f"{mname:10s}: odom={odom_dyaw:+.5f} gt={gt_dyaw:+.5f} "
                f"err={err_rad:+.5f} rad ({err_pct:+.3f}%) eff_sep={eff_sep:.5f}m "
                f"drift={gt_dxy:.5f}m span={gt_span:.5f}m pitch={max_pitch_deg:.6f}deg"
            )

        _, rtf_end = sample_gz_stats(env)
        print(f"\nRTF at rest: {rtf_rest:.4f}, RTF at end: {rtf_end:.4f}")

        # Report topic rates across full run
        print("\n=== MEASURED TOPIC RATES ===")
        for label, st in [
            ("clock", clock_stamps),
            ("odom", odom_stamps),
            ("gt_poses", gt_stamps),
            ("joint_states", js_stamps),
        ]:
            if len(st) >= 2:
                wdt = st[-1][0] - st[0][0]
                sdt = st[-1][1] - st[0][1]
                print(
                    f"{label:12s}: n={len(st):6d} wall_hz={(len(st)-1)/wdt:7.2f} "
                    f"sim_hz={(len(st)-1)/sdt:7.2f} mean_rtf={sdt/wdt:.4f}"
                )

        # Save CSVs
        ts_path = Path("/home/yash_surve/amr_ws/docs/results/m2_360_rotations_timeseries.csv")
        sum_path = Path("/home/yash_surve/amr_ws/docs/results/m2_360_rotations_summary.csv")
        with ts_path.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        with sum_path.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
            w.writeheader()
            w.writerows(summary)
        print(f"Saved {ts_path} and {sum_path}")

        node.destroy_node()
        rclpy.shutdown()
    finally:
        if gt_proc is not None and gt_proc.poll() is None:
            os.killpg(gt_proc.pid, signal.SIGKILL)
            gt_proc.wait(timeout=5)
        if sim_proc.poll() is None:
            os.killpg(sim_proc.pid, signal.SIGINT)
            try:
                sim_proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(sim_proc.pid, signal.SIGKILL)
                sim_proc.wait(timeout=5)
        sim_log.close()
        time.sleep(0.5)
        leftover = pgrep_sim()
        if leftover:
            subprocess.run(["pkill", "-KILL", "-f", "gz sim|ruby .*gz|parameter_bridge|robot_state_publisher"], check=False)


if __name__ == "__main__":
    main()
