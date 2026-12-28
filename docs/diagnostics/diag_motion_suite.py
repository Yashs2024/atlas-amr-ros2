#!/usr/bin/env python3
"""Diagnostic Run 4:
Tests on unmodified production simulation:
1. Straight-line motion over 2 metres (+0.25 m/s and -0.25 m/s for 8.0 s sim time).
2. Combined linear/angular motion: (0.25, ±0.8) and (0.15, ±0.5) for 4.0 s sim time.
3. Over-limit commands: (1.0, 0.0), (0.0, 2.0), (1.0, 2.0), (-1.0, -2.0) for 2.5 s sim time.
Explicit zero velocity after every maneuver, resting until settled, with timestamped
Gazebo PoseArray ground truth, pitch, drift, RTF, and joint-state rates.
"""

import csv
import math
import os
import re
import signal
import subprocess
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
        ["pgrep", "-af", "gz sim|ruby|parameter_bridge|robot_state_publisher"],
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
    return float(m_rtf.group(1)) if m_rtf else float("nan")


def main():
    os.environ["ROS_DOMAIN_ID"] = "213"
    os.environ["GZ_PARTITION"] = "atlas_diag_suite"
    env = os.environ.copy()

    sim_log = Path("/tmp/m2_diag_suite_sim.log").open("w")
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
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            if sim_proc.poll() is not None:
                raise RuntimeError("simulation.launch.py exited prematurely")
            if "Entity creation successful" in Path("/tmp/m2_diag_suite_sim.log").read_text(errors="replace"):
                break
            time.sleep(0.3)

        atlas_idx = find_atlas_pose_index(env)
        gt_proc = subprocess.Popen(
            [
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                "/world/empty_warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
                "--ros-args",
                "-r",
                "__node:=diag_gt_suite_bridge",
                "-r",
                "/world/empty_warehouse/pose/info:=/diag_gt_poses",
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )

        rclpy.init()
        node = rclpy.create_node("diag_motion_suite")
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
        rows = []

        node.create_subscription(Clock, "/clock", lambda m: state.__setitem__("clock", m.clock.sec + m.clock.nanosec * 1e-9), 200)
        node.create_subscription(Odometry, "/odom", lambda m: state.__setitem__("odom", m), 50)
        node.create_subscription(PoseArray, "/diag_gt_poses", lambda m: state.__setitem__("gt", m), qos_profile_sensor_data)
        node.create_subscription(JointState, "/joint_states", lambda m: state.__setitem__("joints", m), qos_profile_sensor_data)

        def record():
            o, g, j = state["odom"], state["gt"], state["joints"]
            if o is None or g is None or j is None or len(g.poses) <= atlas_idx:
                return None
            gp = g.poses[atlas_idx]
            _, _, oyaw = quat_to_rpy(o.pose.pose.orientation)
            groll, gpitch, gyaw = quat_to_rpy(gp.orientation)
            jvel = list(j.velocity) if len(j.velocity) >= 2 else [0.0, 0.0]
            r = {
                "sim_t": state["clock"] or 0.0,
                "odom_stamp": stamp_sec(o.header.stamp),
                "gt_stamp": stamp_sec(g.header.stamp),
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
                "jvel_l": jvel[0],
                "jvel_r": jvel[1],
            }
            rows.append(r)
            return r

        t_wait = time.monotonic() + 20.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.02)
            if (
                all(state[k] is not None for k in ["clock", "odom", "gt", "joints"])
                and pub.get_subscription_count() >= 1
            ):
                break

        def run_phase(phase_name: str, v: float, w: float, dur_s: float):
            state["phase"] = phase_name
            state["cmd_v"] = v
            state["cmd_w"] = w
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
            t0 = state["clock"]
            next_p = t0
            last_ot = -1.0
            deadline = time.monotonic() + max(20.0, dur_s * 4.0)
            while state["clock"] - t0 < dur_s and time.monotonic() < deadline:
                if state["clock"] >= next_p:
                    pub.publish(msg)
                    next_p += 0.05
                rclpy.spin_once(node, timeout_sec=0.005)
                if state["odom"] is not None:
                    ot = stamp_sec(state["odom"].header.stamp)
                    if ot != last_ot:
                        record()
                        last_ot = ot

        def stop_and_settle(phase_name: str, min_s: float = 1.5):
            state["phase"] = phase_name
            state["cmd_v"] = 0.0
            state["cmd_w"] = 0.0
            msg = Twist()
            t0 = state["clock"]
            next_p = t0
            last_ot = -1.0
            settled = None
            deadline = time.monotonic() + 25.0
            while time.monotonic() < deadline:
                if state["clock"] >= next_p:
                    pub.publish(msg)
                    next_p += 0.05
                rclpy.spin_once(node, timeout_sec=0.005)
                if state["odom"] is not None:
                    ot = stamp_sec(state["odom"].header.stamp)
                    if ot != last_ot:
                        r = record()
                        last_ot = ot
                        if r is not None:
                            at_rest = (
                                abs(r["odom_v"]) < 1e-5
                                and abs(r["odom_w"]) < 1e-5
                                and abs(r["jvel_l"]) < 1e-4
                                and abs(r["jvel_r"]) < 1e-4
                            )
                            settled = state["clock"] if (at_rest and settled is None) else (settled if at_rest else None)
                            if settled is not None and (state["clock"] - t0) >= min_s and (state["clock"] - settled) >= 0.5:
                                break

        stop_and_settle("init_settle", min_s=2.0)
        rtf0 = sample_gz_stats(env)

        tests = [
            ("straight_2m_fwd", 0.25, 0.0, 8.0),
            ("straight_2m_rev", -0.25, 0.0, 8.0),
            ("comb_025_p08", 0.25, 0.8, 4.0),
            ("comb_025_m08", 0.25, -0.8, 4.0),
            ("comb_015_p05", 0.15, 0.5, 4.0),
            ("comb_015_m05", 0.15, -0.5, 4.0),
            ("over_lin_pos", 1.0, 0.0, 2.5),
            ("over_ang_pos", 0.0, 2.0, 2.5),
            ("over_comb_pos", 1.0, 2.0, 2.5),
            ("over_comb_neg", -1.0, -2.0, 2.5),
        ]

        summary = []
        print(
            f"\n{'test':16s} {'cmd(v,w)':12s} {'max_odom(v,w)':14s} {'odom_dxy':>8s} {'gt_dxy':>8s} "
            f"{'end_xy_err':>10s} {'odom_dyaw':>9s} {'gt_dyaw':>9s} {'dyaw%':>7s} {'pitch_deg':>10s}"
        )
        for name, v, w, dur in tests:
            idx0 = len(rows) - 1
            run_phase(name, v, w, dur)
            stop_and_settle(f"{name}_stop", min_s=1.5)
            idx1 = len(rows) - 1
            seg = rows[idx0 : idx1 + 1]
            # Local displacement from start pose in odom and gt frames
            odx = seg[-1]["odom_x"] - seg[0]["odom_x"]
            ody = seg[-1]["odom_y"] - seg[0]["odom_y"]
            gdx = seg[-1]["gt_x"] - seg[0]["gt_x"]
            gdy = seg[-1]["gt_y"] - seg[0]["gt_y"]
            odxy = math.hypot(odx, ody)
            gdxy = math.hypot(gdx, gdy)

            # Rotate local displacement into each start frame to remove global heading offset
            oy0 = seg[0]["odom_yaw"]
            gy0 = seg[0]["gt_yaw"]
            olx = math.cos(oy0) * odx + math.sin(oy0) * ody
            oly = -math.sin(oy0) * odx + math.cos(oy0) * ody
            glx = math.cos(gy0) * gdx + math.sin(gy0) * gdy
            gly = -math.sin(gy0) * gdx + math.cos(gy0) * gdy
            end_xy_err = math.hypot(olx - glx, oly - gly)

            odyaw = sum(wrap_angle(seg[k]["odom_yaw"] - seg[k - 1]["odom_yaw"]) for k in range(1, len(seg)))
            gdyaw = sum(wrap_angle(seg[k]["gt_yaw"] - seg[k - 1]["gt_yaw"]) for k in range(1, len(seg)))
            dyaw_pct = (
                ((abs(odyaw) - abs(gdyaw)) / abs(gdyaw) * 100.0)
                if abs(gdyaw) > 0.05
                else float("nan")
            )
            dxy_pct = ((odxy - gdxy) / gdxy * 100.0) if gdxy > 0.05 else float("nan")
            max_v = max(abs(x["odom_v"]) for x in seg)
            max_w = max(abs(x["odom_w"]) for x in seg)
            # Signed plateau peak
            pk_v = max((x["odom_v"] for x in seg), key=abs)
            pk_w = max((x["odom_w"] for x in seg), key=abs)
            max_jl = max((x["jvel_l"] for x in seg), key=abs)
            max_jr = max((x["jvel_r"] for x in seg), key=abs)
            max_p_deg = max(abs(x["gt_pitch"]) for x in seg) * 180.0 / math.pi

            summary.append(
                {
                    "test": name,
                    "cmd_v": v,
                    "cmd_w": w,
                    "dur_s": dur,
                    "peak_odom_v": round(pk_v, 5),
                    "peak_odom_w": round(pk_w, 5),
                    "peak_jvel_l": round(max_jl, 4),
                    "peak_jvel_r": round(max_jr, 4),
                    "odom_dxy_m": round(odxy, 5),
                    "gt_dxy_m": round(gdxy, 5),
                    "dxy_pct": round(dxy_pct, 4) if not math.isnan(dxy_pct) else "nan",
                    "local_end_xy_err_m": round(end_xy_err, 5),
                    "odom_dyaw_rad": round(odyaw, 5),
                    "gt_dyaw_rad": round(gdyaw, 5),
                    "dyaw_mag_pct": round(dyaw_pct, 4) if not math.isnan(dyaw_pct) else "nan",
                    "max_pitch_deg": round(max_p_deg, 6),
                }
            )
            print(
                f"{name:16s} ({v:+4.2f},{w:+4.2f}) ({pk_v:+6.3f},{pk_w:+6.3f}) "
                f"{odxy:8.5f} {gdxy:8.5f} {end_xy_err:10.5f} {odyaw:+9.5f} {gdyaw:+9.5f} "
                f"{dyaw_pct:7.3f} {max_p_deg:10.6f}"
            )

        rtf1 = sample_gz_stats(env)
        print(f"\nRTF start: {rtf0:.4f}, RTF end: {rtf1:.4f}")

        out_sum = Path("/home/yash_surve/amr_ws/docs/results/m2_motion_suite_summary.csv")
        out_ts = Path("/home/yash_surve/amr_ws/docs/results/m2_motion_suite_timeseries.csv")
        with out_sum.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
            w.writeheader()
            w.writerows(summary)
        with out_ts.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"Saved {out_sum} and {out_ts}")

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
        if pgrep_sim():
            subprocess.run(["pkill", "-KILL", "-f", "gz sim|ruby .*gz|parameter_bridge|robot_state_publisher"], check=False)


if __name__ == "__main__":
    main()
