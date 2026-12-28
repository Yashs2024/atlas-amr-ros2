#!/usr/bin/env python3
"""Bounded A/B wheel collision-width experiment (scratch-only).

Variant A: Existing 35 mm wheel collision cylinder (length=0.035 m).
Variant B: Proposed 4 mm wheel collision cylinder (length=0.004 m), keeping
           visual geometry, radius, separation, mass, and inertia unchanged.

Uses the verified production bridge.yaml for /clock, /cmd_vel, /odom, /tf,
/joint_states, plus one separate PoseArray ground-truth bridge for timestamped
Gazebo world poses. Asserts actual motion before accepting results.
No contact sensors, no sphere collisions, no production file edits.
"""

import csv
import difflib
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

WORKSPACE = Path("/home/yash_surve/amr_ws")
WORLD_SDF = WORKSPACE / "src/amr_simulation/worlds/empty_warehouse.sdf"
BRIDGE_YAML = WORKSPACE / "src/amr_simulation/config/bridge.yaml"
XACRO_PATH = WORKSPACE / "src/amr_description/urdf/amr.urdf.xacro"
SCRATCH_DIR = Path("/tmp/atlas_ab_scratch")
OUT_SUMMARY = WORKSPACE / "docs/results/m2_ab_wheel_width_summary.csv"
OUT_TIMESERIES = WORKSPACE / "docs/results/m2_ab_wheel_width_timeseries.csv"

WHEEL_RADIUS = 0.05
WHEEL_SEP = 0.34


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


def geometric_clearances(pos, q, wheel_coll_width: float):
    """Bottom heights of caster, chassis, and wheels from rigid-body world pose."""
    x, y, z = q.x, q.y, q.z
    w = q.w
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    caster_b = pos.z + float(R[2] @ np.array([-0.145, 0.0, 0.015])) - 0.015
    chassis_b = min(
        pos.z + float(R[2] @ np.array([cx, cy, cz]))
        for cx in (-0.18, 0.18)
        for cy in (-0.15, 0.15)
        for cz in (0.03, 0.15)
    )
    half_w = wheel_coll_width * 0.5
    wheel_ext = WHEEL_RADIUS * math.sqrt(max(0.0, 1.0 - R[2, 1] ** 2)) + half_w * abs(R[2, 1])
    wl_b = pos.z + float(R[2] @ np.array([0.0, 0.17, 0.05])) - wheel_ext
    wr_b = pos.z + float(R[2] @ np.array([0.0, -0.17, 0.05])) - wheel_ext
    return caster_b, chassis_b, wl_b, wr_b


def pgrep_sim():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|parameter_bridge"],
        capture_output=True,
        text=True,
    )
    return [
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def build_variant_urdfs():
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    proc = subprocess.run(
        ["xacro", str(XACRO_PATH), "gazebo:=true"],
        capture_output=True,
        text=True,
        check=True,
    )
    urdf_a = proc.stdout
    urdf_b = urdf_a
    for link_name in ("left_wheel_link", "right_wheel_link"):
        pat = rf'(<link name="{link_name}">.*?<collision>.*?<cylinder[^>]*length=")0\.035(")'
        urdf_b, n = re.subn(pat, r"\g<1>0.004\g<2>", urdf_b, flags=re.DOTALL)
        if n != 1:
            raise RuntimeError(f"Expected 1 collision cylinder replacement on {link_name}, got {n}")

    path_a = SCRATCH_DIR / "atlas_A_35mm.urdf"
    path_b = SCRATCH_DIR / "atlas_B_4mm.urdf"
    path_a.write_text(urdf_a)
    path_b.write_text(urdf_b)

    diff = list(
        difflib.unified_diff(
            urdf_a.splitlines(),
            urdf_b.splitlines(),
            fromfile="atlas_A_35mm.urdf",
            tofile="atlas_B_4mm.urdf",
            lineterm="",
        )
    )
    print("=== URDF DIFF (A vs B) ===")
    for line in diff:
        print(line)
    changed_lines = [d for d in diff if (d.startswith("+") or d.startswith("-")) and not d.startswith(("+++", "---"))]
    if len(changed_lines) != 4:
        raise RuntimeError(f"Unexpected diff size ({len(changed_lines)} lines) between A and B")
    return path_a, path_b


def find_atlas_pose_index(env) -> int:
    res = subprocess.run(
        ["gz", "topic", "-e", "-t", "/world/empty_warehouse/pose/info", "-n", "1"],
        env=env,
        capture_output=True,
        text=True,
        timeout=10,
        check=True,
    )
    names = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', res.stdout)
    if "atlas" not in names:
        raise RuntimeError(f"'atlas' not found in pose/info names: {names}")
    return names.index("atlas")


def sample_rtf(env) -> float:
    res = subprocess.run(
        ["gz", "topic", "-e", "-t", "/world/empty_warehouse/stats", "-n", "1"],
        env=env,
        capture_output=True,
        text=True,
        timeout=6,
    )
    m = re.search(r"real_time_factor:\s*([0-9eE.+-]+)", res.stdout)
    return float(m.group(1)) if m else float("nan")


def run_variant(label: str, urdf_path: Path, wheel_coll_width: float, domain_id: int, deadline_wall: float):
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ["GZ_PARTITION"] = f"atlas_ab_{label}"
    env = os.environ.copy()

    gz_log = (SCRATCH_DIR / f"gz_{label}.log").open("w")
    gz_proc = subprocess.Popen(
        ["gz", "sim", "-r", "-s", "-v", "1", str(WORLD_SDF)],
        env=env,
        stdout=gz_log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    bridge_proc = None
    gt_bridge_proc = None
    node = None
    try:
        # Wait for world clock
        t_wait = time.monotonic() + 15.0
        clock_ready = False
        while time.monotonic() < t_wait:
            if gz_proc.poll() is not None:
                raise RuntimeError(f"gz sim exited early for {label}")
            r = subprocess.run(
                ["gz", "topic", "-e", "-t", "/world/empty_warehouse/clock", "-n", "1"],
                env=env,
                capture_output=True,
                text=True,
                timeout=3,
            )
            if r.returncode == 0 and "sec:" in r.stdout:
                clock_ready = True
                break
            time.sleep(0.2)
        if not clock_ready:
            raise TimeoutError(f"Gazebo clock timed out for {label}")

        subprocess.run(
            [
                "ros2", "run", "ros_gz_sim", "create",
                "-world", "empty_warehouse",
                "-file", str(urdf_path),
                "-name", "atlas",
                "-allow_renaming", "false",
                "-x", "0", "-y", "0", "-z", "0",
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        )
        atlas_idx = find_atlas_pose_index(env)
        print(f"\n[{label}] spawned atlas (pose index {atlas_idx})")

        # Verified production bridge.yaml for /clock, /cmd_vel, /odom, /tf, /joint_states
        bridge_proc = subprocess.Popen(
            [
                "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
                "--ros-args",
                "-r", "__node:=ab_sim_bridge",
                "-p", f"config_file:={BRIDGE_YAML}",
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        # Separate timestamped PoseArray ground-truth bridge
        gt_bridge_proc = subprocess.Popen(
            [
                "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
                "/world/empty_warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
                "--ros-args",
                "-r", "__node:=ab_gt_bridge",
                "-r", "/world/empty_warehouse/pose/info:=/diag_gt_poses",
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )

        rclpy.init()
        node = rclpy.create_node(f"ab_runner_{label}")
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
            caster_b, chassis_b, wl_b, wr_b = geometric_clearances(gp.position, gp.orientation, wheel_coll_width)
            jpos = list(j.position) if len(j.position) >= 2 else [0.0, 0.0]
            jvel = list(j.velocity) if len(j.velocity) >= 2 else [0.0, 0.0]
            r = {
                "variant": label,
                "wheel_coll_width_m": wheel_coll_width,
                "sim_t": state["clock"] or 0.0,
                "odom_stamp_s": stamp_sec(o.header.stamp),
                "gt_stamp_s": stamp_sec(g.header.stamp),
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
                "caster_bottom_m": caster_b,
                "chassis_bottom_m": chassis_b,
                "wheel_l_bottom_m": wl_b,
                "wheel_r_bottom_m": wr_b,
                "jpos_l": jpos[0],
                "jpos_r": jpos[1],
                "jvel_l": jvel[0],
                "jvel_r": jvel[1],
            }
            rows.append(r)
            return r

        # Wait for all streams and bridge /cmd_vel subscriber
        t_conn = time.monotonic() + 20.0
        while time.monotonic() < t_conn:
            rclpy.spin_once(node, timeout_sec=0.02)
            if (
                all(state[k] is not None for k in ("clock", "odom", "gt", "joints"))
                and pub.get_subscription_count() >= 1
            ):
                break
        if state["gt"] is None or pub.get_subscription_count() < 1:
            raise RuntimeError(f"Streams/bridge failed to connect for {label}")

        def run_phase(name: str, v: float, w: float, dur_s: float):
            state["phase"] = name
            state["cmd_v"] = v
            state["cmd_w"] = w
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
            t0 = state["clock"]
            next_p = t0
            last_ot = -1.0
            while state["clock"] - t0 < dur_s:
                if time.monotonic() > deadline_wall:
                    raise TimeoutError("Experiment exceeded 10-minute wall budget")
                if state["clock"] >= next_p:
                    pub.publish(msg)
                    next_p += 0.05
                rclpy.spin_once(node, timeout_sec=0.005)
                if state["odom"] is not None:
                    ot = stamp_sec(state["odom"].header.stamp)
                    if ot != last_ot:
                        record()
                        last_ot = ot

        def stop_and_settle(name: str, min_s: float = 1.4):
            state["phase"] = name
            state["cmd_v"] = 0.0
            state["cmd_w"] = 0.0
            msg = Twist()
            t0 = state["clock"]
            next_p = t0
            last_ot = -1.0
            settled = None
            while True:
                if time.monotonic() > deadline_wall:
                    raise TimeoutError("Experiment exceeded 10-minute wall budget")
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
                            if settled is not None and (state["clock"] - t0) >= min_s and (state["clock"] - settled) >= 0.4:
                                break

        # Prime bridge link with explicit zero
        stop_and_settle("init_settle", min_s=2.0)
        rtf_start = sample_rtf(env)

        t_360 = 2.0 * math.pi / 0.5
        sequence = [
            # Preconditioning sequence (identical for A and B)
            ("pre_ccw_4s", 0.0, 0.5, 4.0, "rot"),
            ("pre_cw_4s", 0.0, -0.5, 4.0, "rot"),
            ("precond_fwd", 0.15, 0.0, 2.0, "lin"),
            ("precond_rev", -0.15, 0.0, 2.0, "lin"),
            # Post-preconditioning evaluation
            ("post_ccw_360_1", 0.0, 0.5, t_360, "rot"),
            ("post_cw_360_1", 0.0, -0.5, t_360, "rot"),
            ("post_ccw_360_2", 0.0, 0.5, t_360, "rot"),
            ("post_cw_360_2", 0.0, -0.5, t_360, "rot"),
            ("comb_025_p08", 0.25, 0.8, 4.0, "comb"),
            ("comb_025_m08", 0.25, -0.8, 4.0, "comb"),
            ("comb_015_p05", 0.15, 0.5, 4.0, "comb"),
            ("comb_015_m05", 0.15, -0.5, 4.0, "comb"),
        ]

        summary = []
        print(
            f"{'variant':10s} {'maneuver':15s} {'odom_dxy':>8s} {'gt_dxy':>8s} {'loc_err':>8s} "
            f"{'odom_dyaw':>9s} {'gt_dyaw':>9s} {'dyaw_err':>8s} {'dyaw%':>7s} {'eff_sep':>7s} "
            f"{'xy_span':>7s} {'pitch°':>8s}"
        )
        for name, v, w, dur, kind in sequence:
            idx0 = len(rows) - 1
            run_phase(name, v, w, dur)
            stop_and_settle(f"{name}_stop", min_s=1.2)
            idx1 = len(rows) - 1
            seg = rows[idx0 : idx1 + 1]

            odx = seg[-1]["odom_x"] - seg[0]["odom_x"]
            ody = seg[-1]["odom_y"] - seg[0]["odom_y"]
            gdx = seg[-1]["gt_x"] - seg[0]["gt_x"]
            gdy = seg[-1]["gt_y"] - seg[0]["gt_y"]
            odxy = math.hypot(odx, ody)
            gdxy = math.hypot(gdx, gdy)

            # Rotate local displacement into maneuver start heading frame
            oy0 = seg[0]["odom_yaw"]
            gy0 = seg[0]["gt_yaw"]
            olx = math.cos(oy0) * odx + math.sin(oy0) * ody
            oly = -math.sin(oy0) * odx + math.cos(oy0) * ody
            glx = math.cos(gy0) * gdx + math.sin(gy0) * gdy
            gly = -math.sin(gy0) * gdx + math.cos(gy0) * gdy
            loc_xy_err = math.hypot(olx - glx, oly - gly)

            xy_span = math.hypot(
                max(x["gt_x"] for x in seg) - min(x["gt_x"] for x in seg),
                max(x["gt_y"] for x in seg) - min(x["gt_y"] for x in seg),
            )
            odyaw = sum(wrap_angle(seg[k]["odom_yaw"] - seg[k - 1]["odom_yaw"]) for k in range(1, len(seg)))
            gdyaw = sum(wrap_angle(seg[k]["gt_yaw"] - seg[k - 1]["gt_yaw"]) for k in range(1, len(seg)))
            dyaw_err = odyaw - gdyaw
            dyaw_pct = (
                ((abs(odyaw) - abs(gdyaw)) / abs(gdyaw) * 100.0)
                if abs(gdyaw) > 0.1
                else float("nan")
            )
            eff_sep = (WHEEL_SEP * (abs(odyaw) / abs(gdyaw))) if abs(gdyaw) > 0.1 else float("nan")

            # Confirm actual movement before accepting data
            if kind in ("lin", "comb") and (odxy < 0.05 or gdxy < 0.05):
                raise RuntimeError(f"[{label}] {name} failed motion check: odom_dxy={odxy}, gt_dxy={gdxy}")
            if kind in ("rot", "comb") and (abs(odyaw) < 0.5 or abs(gdyaw) < 0.5):
                raise RuntimeError(f"[{label}] {name} failed rotation check: odom_dyaw={odyaw}, gt_dyaw={gdyaw}")

            max_pitch_deg = max(abs(x["gt_pitch"]) for x in seg) * 180.0 / math.pi
            max_roll_deg = max(abs(x["gt_roll"]) for x in seg) * 180.0 / math.pi
            min_chassis = min(x["chassis_bottom_m"] for x in seg)
            min_caster = min(x["caster_bottom_m"] for x in seg)
            max_caster = max(x["caster_bottom_m"] for x in seg)
            min_wheel = min(min(x["wheel_l_bottom_m"], x["wheel_r_bottom_m"]) for x in seg)
            max_wheel = max(max(x["wheel_l_bottom_m"], x["wheel_r_bottom_m"]) for x in seg)

            summary.append(
                {
                    "variant": label,
                    "wheel_coll_width_m": wheel_coll_width,
                    "maneuver": name,
                    "kind": kind,
                    "cmd_v": v,
                    "cmd_w": w,
                    "sim_dur_s": round(seg[-1]["sim_t"] - seg[0]["sim_t"], 3),
                    "odom_dxy_m": round(odxy, 5),
                    "gt_dxy_m": round(gdxy, 5),
                    "local_xy_err_m": round(loc_xy_err, 5),
                    "gt_xy_span_m": round(xy_span, 5),
                    "odom_dyaw_rad": round(odyaw, 5),
                    "gt_dyaw_rad": round(gdyaw, 5),
                    "dyaw_err_rad": round(dyaw_err, 5),
                    "dyaw_mag_pct": round(dyaw_pct, 4) if not math.isnan(dyaw_pct) else "nan",
                    "eff_wheel_sep_m": round(eff_sep, 5) if not math.isnan(eff_sep) else "nan",
                    "max_pitch_deg": round(max_pitch_deg, 6),
                    "max_roll_deg": round(max_roll_deg, 6),
                    "min_chassis_m": round(min_chassis, 8),
                    "caster_bottom_min_m": round(min_caster, 9),
                    "caster_bottom_max_m": round(max_caster, 9),
                    "wheel_bottom_min_m": round(min_wheel, 9),
                    "wheel_bottom_max_m": round(max_wheel, 9),
                }
            )
            print(
                f"{label:10s} {name:15s} {odxy:8.5f} {gdxy:8.5f} {loc_xy_err:8.5f} "
                f"{odyaw:+9.5f} {gdyaw:+9.5f} {dyaw_err:+8.5f} {dyaw_pct:+7.3f} "
                f"{eff_sep:7.5f} {xy_span:7.5f} {max_pitch_deg:8.6f}"
            )

        rtf_end = sample_rtf(env)
        print(f"[{label}] RTF start={rtf_start:.4f}, end={rtf_end:.4f}")
        return summary, rows
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        for p in (gt_bridge_proc, bridge_proc):
            if p is not None and p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait(timeout=4)
        if gz_proc.poll() is None:
            os.killpg(gz_proc.pid, signal.SIGINT)
            try:
                gz_proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(gz_proc.pid, signal.SIGKILL)
                gz_proc.wait(timeout=4)
        gz_log.close()
        time.sleep(0.5)


def main():
    t_start = time.monotonic()
    deadline_wall = t_start + 540.0  # 9 min hard cap (< 10 min limit)
    path_a, path_b = build_variant_urdfs()

    all_summary = []
    all_rows = []
    for label, path, width, dom in (
        ("A_35mm", path_a, 0.035, 231),
        ("B_4mm", path_b, 0.004, 232),
    ):
        s, r = run_variant(label, path, width, dom, deadline_wall)
        all_summary.extend(s)
        all_rows.extend(r)

    OUT_SUMMARY.parent.mkdir(parents=True, exist_ok=True)
    with OUT_SUMMARY.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(all_summary[0].keys()))
        w.writeheader()
        w.writerows(all_summary)
    with OUT_TIMESERIES.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)

    survivors = pgrep_sim()
    elapsed = time.monotonic() - t_start
    print(f"\nCompleted in {elapsed:.1f}s. Saved {OUT_SUMMARY} and {OUT_TIMESERIES}.")
    print(f"Remaining gz sim / parameter_bridge processes: {len(survivors)}")
    if survivors:
        for s in survivors:
            print("  SURVIVOR:", s)


if __name__ == "__main__":
    main()
