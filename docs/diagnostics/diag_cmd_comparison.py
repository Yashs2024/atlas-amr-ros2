#!/usr/bin/env python3
"""Diagnostic Run 3:
Compare keyboard (teleop_twist_keyboard) vs scripted commands under IDENTICAL
speed (0.5 rad/s), acceleration (1.5 rad/s^2), command frequency (1-shot vs 20 Hz),
and sim-time duration (4.00 s), both BEFORE and AFTER linear forward/reverse motion.
"""

import csv
import math
import os
import pty
import re
import signal
import subprocess
import time
from pathlib import Path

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
        ["pgrep", "-af", "gz sim|ruby|parameter_bridge|robot_state_publisher|teleop_twist_keyboard"],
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


def main():
    os.environ["ROS_DOMAIN_ID"] = "212"
    os.environ["GZ_PARTITION"] = "atlas_diag_cmp"
    env = os.environ.copy()

    sim_log = Path("/tmp/m2_diag_cmp_sim.log").open("w")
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
            if "Entity creation successful" in Path("/tmp/m2_diag_cmp_sim.log").read_text(errors="replace"):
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
                "__node:=diag_gt_cmp_bridge",
                "-r",
                "/world/empty_warehouse/pose/info:=/diag_gt_poses",
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )

        rclpy.init()
        node = rclpy.create_node("diag_cmd_compare")
        state = {
            "clock": None,
            "odom": None,
            "gt": None,
            "joints": None,
            "phase": "init_settle",
            "cmd_count": 0,
        }
        rows = []
        cmd_events = []

        node.create_subscription(Clock, "/clock", lambda m: state.__setitem__("clock", m.clock.sec + m.clock.nanosec * 1e-9), 200)
        node.create_subscription(Odometry, "/odom", lambda m: state.__setitem__("odom", m), 50)
        node.create_subscription(PoseArray, "/diag_gt_poses", lambda m: state.__setitem__("gt", m), qos_profile_sensor_data)
        node.create_subscription(JointState, "/joint_states", lambda m: state.__setitem__("joints", m), qos_profile_sensor_data)

        def on_cmd(m: Twist):
            state["cmd_count"] += 1
            cmd_events.append((state["phase"], state["clock"], m.linear.x, m.angular.z))

        node.create_subscription(Twist, "/cmd_vel", on_cmd, 50)

        def record():
            o, g, j = state["odom"], state["gt"], state["joints"]
            if o is None or g is None or j is None or len(g.poses) <= atlas_idx:
                return None
            gp = g.poses[atlas_idx]
            _, _, oyaw = quat_to_rpy(o.pose.pose.orientation)
            groll, gpitch, gyaw = quat_to_rpy(gp.orientation)
            jvel = list(j.velocity) if len(j.velocity) >= 2 else [0.0, 0.0]
            jpos = list(j.position) if len(j.position) >= 2 else [0.0, 0.0]
            r = {
                "sim_t": state["clock"] or 0.0,
                "odom_stamp": stamp_sec(o.header.stamp),
                "gt_stamp": stamp_sec(g.header.stamp),
                "phase": state["phase"],
                "odom_x": o.pose.pose.position.x,
                "odom_y": o.pose.pose.position.y,
                "odom_yaw": oyaw,
                "odom_v": o.twist.twist.linear.x,
                "odom_w": o.twist.twist.angular.z,
                "gt_x": gp.position.x,
                "gt_y": gp.position.y,
                "gt_yaw": gyaw,
                "gt_roll": groll,
                "gt_pitch": gpitch,
                "jpos_l": jpos[0],
                "jpos_r": jpos[1],
                "jvel_l": jvel[0],
                "jvel_r": jvel[1],
            }
            rows.append(r)
            return r

        def spin_step(last_ot):
            rclpy.spin_once(node, timeout_sec=0.005)
            if state["odom"] is not None:
                ot = stamp_sec(state["odom"].header.stamp)
                if ot != last_ot:
                    r = record()
                    return ot, r
            return last_ot, None

        t_wait = time.monotonic() + 20.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.02)
            if all(state[k] is not None for k in ["clock", "odom", "gt", "joints"]):
                break

        def wait_sim_only(dur_s: float, wait_for_rest: bool = False):
            t0 = state["clock"]
            settled_since = None
            last_ot = -1.0
            deadline = time.monotonic() + max(20.0, dur_s * 4.0)
            while time.monotonic() < deadline:
                last_ot, r = spin_step(last_ot)
                elapsed = state["clock"] - t0
                if not wait_for_rest:
                    if elapsed >= dur_s:
                        break
                else:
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
                        if settled_since is not None and elapsed >= dur_s and (state["clock"] - settled_since) >= 0.4:
                            break

        def run_scripted_pair(prefix: str, hz: float, one_shot: bool, dur_s: float = 4.0):
            pub = node.create_publisher(Twist, "/cmd_vel", 10)
            # Wait for bridge discovery
            t_d = time.monotonic() + 5.0
            while pub.get_subscription_count() < 1 and time.monotonic() < t_d:
                rclpy.spin_once(node, timeout_sec=0.02)
            wait_sim_only(0.5, wait_for_rest=False)
            # Send initial zero once to prime connection cleanly
            z = Twist()
            pub.publish(z)
            wait_sim_only(0.5, wait_for_rest=True)

            results = []
            for label, v, w in [(f"{prefix}_ccw", 0.0, 0.5), (f"{prefix}_cw", 0.0, -0.5)]:
                idx0 = len(rows) - 1
                state["phase"] = label
                c0 = state["cmd_count"]
                msg = Twist()
                msg.linear.x = float(v)
                msg.angular.z = float(w)
                t0 = state["clock"]
                if one_shot:
                    pub.publish(msg)
                    wait_sim_only(dur_s, wait_for_rest=False)
                    state["phase"] = f"{label}_stop"
                    pub.publish(Twist())
                    wait_sim_only(1.5, wait_for_rest=True)
                else:
                    next_p = t0
                    last_ot = -1.0
                    while state["clock"] - t0 < dur_s:
                        if state["clock"] >= next_p:
                            pub.publish(msg)
                            next_p += 1.0 / hz
                        last_ot, _ = spin_step(last_ot)
                    state["phase"] = f"{label}_stop"
                    t_s0 = state["clock"]
                    next_p = t_s0
                    settled = None
                    while True:
                        if state["clock"] >= next_p:
                            pub.publish(Twist())
                            next_p += 0.05
                        last_ot, r = spin_step(last_ot)
                        if r is not None:
                            at_rest = abs(r["odom_v"]) < 1e-5 and abs(r["odom_w"]) < 1e-5 and abs(r["jvel_l"]) < 1e-4 and abs(r["jvel_r"]) < 1e-4
                            settled = state["clock"] if (at_rest and settled is None) else (settled if at_rest else None)
                            if settled is not None and (state["clock"] - t_s0) >= 1.5 and (state["clock"] - settled) >= 0.4:
                                break
                c1 = state["cmd_count"]
                results.append((label, idx0, len(rows) - 1, c1 - c0))
            node.destroy_publisher(pub)
            return results

        def run_teleop_pair(prefix: str, dur_s: float = 4.0):
            master, slave = pty.openpty()
            teleop_log = Path(f"/tmp/m2_cmp_{prefix}_teleop.log").open("w")
            p = subprocess.Popen(
                ["ros2", "run", "teleop_twist_keyboard", "teleop_twist_keyboard", "--ros-args", "-p", "speed:=0.15", "-p", "turn:=0.5"],
                stdin=slave,
                stdout=teleop_log,
                stderr=subprocess.STDOUT,
                env=env,
                start_new_session=True,
            )
            results = []
            try:
                # Wait until teleop appears as publisher on /cmd_vel + extra 1.5s for DDS endpoint match
                t_d = time.monotonic() + 10.0
                while node.count_publishers("/cmd_vel") < 1 and time.monotonic() < t_d:
                    rclpy.spin_once(node, timeout_sec=0.05)
                wait_sim_only(2.0, wait_for_rest=False)
                # Send 'k' first to verify teleop -> bridge link is live without moving
                os.write(master, b"k")
                wait_sim_only(0.5, wait_for_rest=True)

                for key, label in [(b"j", f"{prefix}_ccw"), (b"l", f"{prefix}_cw")]:
                    idx0 = len(rows) - 1
                    state["phase"] = label
                    c0 = state["cmd_count"]
                    os.write(master, key)
                    wait_sim_only(dur_s, wait_for_rest=False)
                    state["phase"] = f"{label}_stop"
                    os.write(master, b"k")
                    wait_sim_only(1.5, wait_for_rest=True)
                    c1 = state["cmd_count"]
                    results.append((label, idx0, len(rows) - 1, c1 - c0))
                os.write(master, b"\x03")
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait(timeout=5)
            finally:
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait(timeout=5)
                os.close(master)
                os.close(slave)
                teleop_log.close()
            return results

        def run_linear_block():
            pub = node.create_publisher(Twist, "/cmd_vel", 10)
            t_d = time.monotonic() + 5.0
            while pub.get_subscription_count() < 1 and time.monotonic() < t_d:
                rclpy.spin_once(node, timeout_sec=0.02)
            for label, v in [("lin_forward", 0.15), ("lin_reverse", -0.15)]:
                state["phase"] = label
                msg = Twist()
                msg.linear.x = v
                t0 = state["clock"]
                next_p = t0
                last_ot = -1.0
                while state["clock"] - t0 < 2.0:
                    if state["clock"] >= next_p:
                        pub.publish(msg)
                        next_p += 0.05
                    last_ot, _ = spin_step(last_ot)
                state["phase"] = f"{label}_stop"
                pub.publish(Twist())
                wait_sim_only(1.5, wait_for_rest=True)
            node.destroy_publisher(pub)

        state["phase"] = "init_settle"
        wait_sim_only(2.0, wait_for_rest=True)

        all_blocks = []
        all_blocks.extend(run_scripted_pair("pre_script_20hz", hz=20.0, one_shot=False, dur_s=4.0))
        all_blocks.extend(run_scripted_pair("pre_script_1shot", hz=0.0, one_shot=True, dur_s=4.0))
        all_blocks.extend(run_teleop_pair("pre_teleop_1shot", dur_s=4.0))
        run_linear_block()
        all_blocks.extend(run_scripted_pair("post_script_20hz", hz=20.0, one_shot=False, dur_s=4.0))
        all_blocks.extend(run_scripted_pair("post_script_1shot", hz=0.0, one_shot=True, dur_s=4.0))
        all_blocks.extend(run_teleop_pair("post_teleop_1shot", dur_s=4.0))

        summary = []
        print(f"\n{'case':22s} {'cmds':>4s} {'dt_s':>6s} {'odom_dyaw':>10s} {'gt_dyaw':>10s} {'err_rad':>9s} {'err%':>8s} {'eff_sep':>8s} {'drift_m':>8s} {'span_m':>8s}")
        for label, i0, i1, ncmd in all_blocks:
            seg = rows[i0 : i1 + 1]
            odyaw = sum(wrap_angle(seg[k]["odom_yaw"] - seg[k - 1]["odom_yaw"]) for k in range(1, len(seg)))
            gdyaw = sum(wrap_angle(seg[k]["gt_yaw"] - seg[k - 1]["gt_yaw"]) for k in range(1, len(seg)))
            drift = math.hypot(seg[-1]["gt_x"] - seg[0]["gt_x"], seg[-1]["gt_y"] - seg[0]["gt_y"])
            span = math.hypot(max(x["gt_x"] for x in seg) - min(x["gt_x"] for x in seg), max(x["gt_y"] for x in seg) - min(x["gt_y"] for x in seg))
            err = odyaw - gdyaw
            pct = (abs(odyaw) - abs(gdyaw)) / abs(gdyaw) * 100.0 if abs(gdyaw) > 1e-4 else float("nan")
            eff_sep = 0.34 * (abs(odyaw) / abs(gdyaw)) if abs(gdyaw) > 1e-4 else float("nan")
            dt = seg[-1]["sim_t"] - seg[0]["sim_t"]
            summary.append(
                {
                    "case": label,
                    "cmd_msgs": ncmd,
                    "sim_dur_s": round(dt, 4),
                    "odom_dyaw_rad": round(odyaw, 6),
                    "gt_dyaw_rad": round(gdyaw, 6),
                    "dyaw_err_rad": round(err, 6),
                    "mag_err_pct": round(pct, 4),
                    "eff_wheel_sep_m": round(eff_sep, 5),
                    "gt_net_drift_m": round(drift, 6),
                    "gt_xy_span_m": round(span, 6),
                    "max_pitch_deg": round(max(abs(x["gt_pitch"]) for x in seg) * 180.0 / math.pi, 6),
                }
            )
            print(f"{label:22s} {ncmd:4d} {dt:6.2f} {odyaw:+10.5f} {gdyaw:+10.5f} {err:+9.5f} {pct:+8.3f} {eff_sep:8.5f} {drift:8.5f} {span:8.5f}")

        out_sum = Path("/home/yash_surve/amr_ws/docs/results/m2_cmd_comparison_summary.csv")
        out_ts = Path("/home/yash_surve/amr_ws/docs/results/m2_cmd_comparison_timeseries.csv")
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
            subprocess.run(["pkill", "-KILL", "-f", "gz sim|ruby .*gz|parameter_bridge|robot_state_publisher|teleop_twist_keyboard"], check=False)


if __name__ == "__main__":
    main()
