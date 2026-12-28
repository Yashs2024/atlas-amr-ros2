#!/usr/bin/env python3
"""M5 gate completion diagnostic:
1. Ordinary motion-triggered covariance validation (no /request_nomotion_update spam).
2. Collision-free T5 corridor loop (~16 m around shelf_south) with frozen world->map alignment.
3. T6 2.5 m corner-recovery route (perturbed /initialpose +0.40 m, +0.40 rad).
4. Quantitative weighted particle-cloud unimodality evaluation (XY + circular yaw).
5. Final TF graph (view_frames) and unique map -> odom ownership check.
6. Clean SIGINT shutdown with 0 surviving project processes.
"""

import csv
import json
import math
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

OUT = Path("/home/yash_surve/amr_ws/docs/results")
ALIGN = json.loads((OUT / "m5_map_world_alignment.json").read_text())["world_to_map"]
TX, TY, THETA = ALIGN["tx_m"], ALIGN["ty_m"], ALIGN["yaw_rad"]

MAX_LIN = 0.25
MAX_ANG = 0.60


def stamp_sec(s):
    return s.sec + s.nanosec * 1e-9


def q_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def world_to_map(x, y, yaw):
    xm = TX + math.cos(THETA) * x - math.sin(THETA) * y
    ym = TY + math.sin(THETA) * x + math.cos(THETA) * y
    return xm, ym, wrap(yaw + THETA)


def check_cov(cov36):
    mat = np.array(cov36, dtype=float).reshape(6, 6)
    finite = bool(np.all(np.isfinite(mat)))
    sym_err = float(np.max(np.abs(mat - mat.T))) if finite else float("nan")
    eig_6 = np.linalg.eigvalsh(0.5 * (mat + mat.T)) if finite else np.array([float("nan")])
    mat_xy = mat[:2, :2]
    eig_xy = np.linalg.eigvalsh(0.5 * (mat_xy + mat_xy.T)) if finite else np.array([float("nan")])
    diag = [float(mat[0, 0]), float(mat[1, 1]), float(mat[5, 5])]
    valid = (
        finite
        and sym_err < 1e-9
        and float(np.min(eig_6)) >= -1e-12
        and float(np.min(eig_xy)) > 0.0
        and diag[2] > 0.0
    )
    return {
        "finite": finite,
        "sym_max_err": sym_err,
        "min_eig_6x6": float(np.min(eig_6)),
        "min_eig_xy": float(np.min(eig_xy)),
        "diag_xy_yaw": diag,
        "valid_psd_and_positive": valid,
    }


def eval_particle_cloud(pc_msg):
    n = len(pc_msg.particles)
    if n == 0:
        return {"num_particles": 0, "valid": False}
    xs = np.array([p.pose.position.x for p in pc_msg.particles], dtype=float)
    ys = np.array([p.pose.position.y for p in pc_msg.particles], dtype=float)
    yaws = np.array([q_yaw(p.pose.orientation) for p in pc_msg.particles], dtype=float)
    ws = np.array([p.weight for p in pc_msg.particles], dtype=float)
    w_sum = float(np.sum(ws))
    if w_sum <= 0.0:
        ws = np.ones(n, dtype=float) / n
    else:
        ws = ws / w_sum

    mx = float(np.sum(ws * xs))
    my = float(np.sum(ws * ys))
    dists = np.hypot(xs - mx, ys - my)
    xy_rms = float(np.sqrt(np.sum(ws * (dists ** 2))))
    xy_max = float(np.max(dists))

    c = float(np.sum(ws * np.cos(yaws)))
    s = float(np.sum(ws * np.sin(yaws)))
    myaw = math.atan2(s, c)
    R = math.hypot(c, s)
    circ_std = float(math.sqrt(max(0.0, -2.0 * math.log(max(R, 1e-12)))))
    yaw_diffs = np.abs(np.array([wrap(y - myaw) for y in yaws]))
    yaw_max = float(np.max(yaw_diffs))

    # Weight fraction within 0.30 m XY and 0.25 rad yaw of weighted mean
    in_core = (dists <= 0.30) & (yaw_diffs <= 0.25)
    core_weight = float(np.sum(ws[in_core]))

    return {
        "num_particles": n,
        "weighted_mean_x": round(mx, 5),
        "weighted_mean_y": round(my, 5),
        "weighted_mean_yaw_rad": round(myaw, 5),
        "weighted_xy_rms_m": round(xy_rms, 5),
        "max_xy_spread_m": round(xy_max, 5),
        "circular_resultant_R": round(R, 6),
        "circular_std_rad": round(circ_std, 5),
        "max_yaw_spread_rad": round(yaw_max, 5),
        "core_weight_within_0.30m_0.25rad": round(core_weight, 5),
    }


def pgrep_sim():
    res = subprocess.run(
        [
            "pgrep", "-af",
            "gz sim|parameter_bridge|robot_state_publisher|map_server|amcl|lifecycle_manager|rviz2",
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
    os.environ["ROS_DOMAIN_ID"] = "155"
    os.environ["GZ_PARTITION"] = f"atlas_m5_gate_{os.getpid()}"
    env = os.environ.copy()

    log_dir = Path("/tmp/atlas-m5-gate")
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
    amcl_samples = []
    gt_samples = []
    particle_evals = {}
    cov_checks = []
    report = {}

    try:
        sim = start("simulation", [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ])
        t_end = time.monotonic() + 30.0
        while "Entity creation successful" not in (log_dir / "simulation.log").read_text(errors="replace"):
            assert time.monotonic() < t_end and sim.poll() is None, "simulation spawn timeout"
            time.sleep(0.25)

        loc = start("localization", ["ros2", "launch", "amr_navigation", "localization.launch.py"])
        start("ground_truth", [
            "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
            "/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
            "--ros-args", "-r", "__node:=m5_ground_truth", "-r", "/world/warehouse/pose/info:=/m5_ground_truth",
        ])

        native = subprocess.run(["gz", "topic", "-e", "-t", "/world/warehouse/pose/info", "-n", "1"],
                                env=env, capture_output=True, text=True, timeout=10).stdout
        idx = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', native).index("atlas")

        rclpy.init()
        node = rclpy.create_node("m5_gate_probe")
        pub_cmd = node.create_publisher(Twist, "/cmd_vel", 10)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        state = {"time": None, "odom": None, "phase": "startup", "last_pc": None, "last_pose": None}
        edges = {}

        def on_gt(m):
            p = m.poses[idx]
            gt_samples.append({
                "stamp": stamp_sec(m.header.stamp),
                "x": float(p.position.x),
                "y": float(p.position.y),
                "yaw": q_yaw(p.orientation),
            })

        def on_pose(m):
            c = m.pose.covariance
            p = m.pose.pose
            s_t = stamp_sec(m.header.stamp)
            rec = {
                "stamp": s_t,
                "phase": state["phase"],
                "x": float(p.position.x),
                "y": float(p.position.y),
                "yaw": q_yaw(p.orientation),
                "cov_x": float(c[0]),
                "cov_y": float(c[7]),
                "cov_yaw": float(c[35]),
            }
            amcl_samples.append(rec)
            state["last_pose"] = rec
            cc = check_cov(c)
            cc["phase"] = state["phase"]
            cc["stamp"] = s_t
            cov_checks.append(cc)

        def on_tf(m):
            for t in m.transforms:
                edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id)

        node.create_subscription(Clock, "/clock", lambda m: state.update(time=stamp_sec(m.clock)), 20)
        node.create_subscription(Odometry, "/odom", lambda m: state.update(odom=m), qos_profile_sensor_data)
        node.create_subscription(PoseArray, "/m5_ground_truth", on_gt, qos_profile_sensor_data)
        node.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            on_pose,
            QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE),
        )
        node.create_subscription(
            ParticleCloud,
            "/particle_cloud",
            lambda m: state.update(last_pc=m),
            QoSProfile(depth=5, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        node.create_subscription(TFMessage, "/tf", on_tf, 100)
        node.create_subscription(TFMessage, "/tf_static", on_tf, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        t_ready = time.monotonic() + 25.0
        while not (gt_samples and state["time"] and pub_init.get_subscription_count() >= 1):
            assert time.monotonic() < t_ready, "readiness timeout"
            rclpy.spin_once(node, timeout_sec=0.05)

        def get_lifecycle():
            out = {}
            for nm in ("map_server", "amcl"):
                cli = node.create_client(GetState, f"/{nm}/get_state")
                assert cli.wait_for_service(timeout_sec=10.0), f"{nm} get_state unavailable"
                fut = cli.call_async(GetState.Request())
                rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
                assert fut.done(), f"{nm} get_state timeout"
                out[nm] = f"{fut.result().current_state.label} [{fut.result().current_state.id}]"
                node.destroy_client(cli)
            return out

        def stop_robot(wait_s=1.2):
            end = time.monotonic() + max(wait_s, 5.0)
            min_end = time.monotonic() + wait_s
            while time.monotonic() < end:
                pub_cmd.publish(Twist())
                rclpy.spin_once(node, timeout_sec=0.025)
                if time.monotonic() >= min_end and state["odom"]:
                    if abs(state["odom"].twist.twist.linear.x) < 0.005 and abs(state["odom"].twist.twist.angular.z) < 0.005:
                        return
            if state["odom"]:
                assert abs(state["odom"].twist.twist.linear.x) < 0.01
                assert abs(state["odom"].twist.twist.angular.z) < 0.01

        def send_initial(dx=0.0, dy=0.0, dyaw=0.0):
            g = gt_samples[-1]
            xm, ym, ym_yaw = world_to_map(g["x"], g["y"], g["yaw"])
            m = PoseWithCovarianceStamped()
            m.header.frame_id = "map"
            m.header.stamp.sec = int(state["time"])
            m.header.stamp.nanosec = int((state["time"] % 1.0) * 1e9)
            m.pose.pose.position.x = xm + dx
            m.pose.pose.position.y = ym + dy
            a = wrap(ym_yaw + dyaw)
            m.pose.pose.orientation.z = math.sin(a / 2.0)
            m.pose.pose.orientation.w = math.cos(a / 2.0)
            m.pose.covariance[0] = 0.25
            m.pose.covariance[7] = 0.25
            m.pose.covariance[35] = 0.0685389
            pub_init.publish(m)
            t_spin = time.monotonic() + 0.5
            while time.monotonic() < t_spin:
                rclpy.spin_once(node, timeout_sec=0.025)

        def drive_to(phase_name, tx_w, ty_w, tol=0.14, max_wall=95.0):
            state["phase"] = phase_name
            t_lim = time.monotonic() + max_wall
            while time.monotonic() < t_lim:
                rclpy.spin_once(node, timeout_sec=0.025)
                g = gt_samples[-1]
                # Safety check: inside warehouse walls with margin
                assert abs(g["x"]) < 3.60 and abs(g["y"]) < 2.65, f"safety bounds exceeded: {g}"
                dx = tx_w - g["x"]
                dy = ty_w - g["y"]
                dist = math.hypot(dx, dy)
                if dist < tol:
                    break
                des_yaw = math.atan2(dy, dx)
                err_yaw = wrap(des_yaw - g["yaw"])
                cmd = Twist()
                if abs(err_yaw) > 0.35:
                    cmd.angular.z = max(-MAX_ANG, min(MAX_ANG, 1.2 * err_yaw))
                else:
                    cmd.linear.x = min(MAX_LIN, max(0.10, 0.4 * dist))
                    cmd.angular.z = max(-MAX_ANG, min(MAX_ANG, 1.0 * err_yaw))
                pub_cmd.publish(cmd)
            stop_robot(1.0)

        def turn_to(phase_name, target_yaw_w, tol=0.06, max_wall=20.0):
            state["phase"] = phase_name
            t_lim = time.monotonic() + max_wall
            while time.monotonic() < t_lim:
                rclpy.spin_once(node, timeout_sec=0.025)
                g = gt_samples[-1]
                err = wrap(target_yaw_w - g["yaw"])
                if abs(err) < tol:
                    break
                cmd = Twist()
                cmd.angular.z = max(-MAX_ANG, min(MAX_ANG, 1.2 * err))
                if abs(cmd.angular.z) < 0.15:
                    cmd.angular.z = math.copysign(0.15, err)
                pub_cmd.publish(cmd)
            stop_robot(0.8)

        def nudge_ordinary(phase_name):
            state["phase"] = phase_name
            for v, w, sim_d in ((0.20, 0.0, 1.5), (0.0, 0.5, 0.7), (0.0, -0.5, 0.7)):
                t0 = state["time"]
                while state["time"] - t0 < sim_d:
                    m = Twist()
                    m.linear.x = v
                    m.angular.z = w
                    pub_cmd.publish(m)
                    rclpy.spin_once(node, timeout_sec=0.025)
            stop_robot(1.2)

        report["lifecycle_initial"] = get_lifecycle()
        send_initial(0.0, 0.0, 0.0)
        nudge_ordinary("init_nudge")
        if state["last_pc"]:
            particle_evals["init_nudge"] = eval_particle_cloud(state["last_pc"])

        # T5: Collision-free rectangular corridor loop around shelf_south (~16 m)
        loop_waypoints = [
            ("loop_east_1", 2.85, 0.0),
            ("loop_south", 2.85, -2.30),
            ("loop_west", -2.90, -2.30),
            ("loop_north", -2.90, 0.0),
            ("loop_return", 0.0, 0.0),
        ]
        for wname, wx, wy in loop_waypoints:
            drive_to(wname, wx, wy)
        turn_to("loop_align_yaw", 0.0)
        state["phase"] = "loop_settle"
        stop_robot(1.5)
        if state["last_pc"]:
            particle_evals["t5_loop_settle"] = eval_particle_cloud(state["last_pc"])

        # T6: 2.5 m corner-recovery route (perturbed /initialpose +0.40 m, +0.40 rad)
        state["phase"] = "t6_perturbed_init"
        send_initial(0.40, 0.0, 0.40)
        drive_to("t6_corner_approach", 0.20, 0.0, tol=0.10, max_wall=15.0)
        turn_to("t6_corner_turn", math.pi / 2.0)
        drive_to("t6_corner_aisle", 0.20, 2.25, tol=0.12, max_wall=25.0)
        state["phase"] = "t6_settle"
        stop_robot(1.5)
        if state["last_pc"]:
            particle_evals["t6_recovery_settle"] = eval_particle_cloud(state["last_pc"])

        # Ordinary-update restart check (1 cycle, no /request_nomotion_update)
        shutdowns.append(stop("localization_before_restart", loc))
        procs = [x for x in procs if x[0] != "localization"]
        loc = start("localization_restart", ["ros2", "launch", "amr_navigation", "localization.launch.py"])
        t_spin = time.monotonic() + 5.0
        while time.monotonic() < t_spin:
            rclpy.spin_once(node, timeout_sec=0.05)
        report["lifecycle_restart"] = get_lifecycle()
        send_initial(0.15, -0.10, 0.17)
        nudge_ordinary("restart_ordinary_nudge")
        if state["last_pc"]:
            particle_evals["restart_settle"] = eval_particle_cloud(state["last_pc"])

        # Final TF graph & ownership
        report["tf_parents"] = {k: sorted(v) for k, v in edges.items()}
        report["tf_publishers"] = [x.node_name for x in node.get_publishers_info_by_topic("/tf")]
        report["map_publishers"] = [x.node_name for x in node.get_publishers_info_by_topic("/map")]
        report["nodes"] = node.get_node_names()
        subprocess.run(
            ["ros2", "run", "tf2_tools", "view_frames", "-o", str(OUT / "m5_final_tf_frames")],
            env=env, check=True, capture_output=True, text=True, timeout=20,
        )

    finally:
        if node is not None:
            try:
                pub_cmd.publish(Twist())
            except Exception:
                pass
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

        # Match AMCL samples to GT
        gt_t = np.array([g["stamp"] for g in gt_samples], dtype=float)
        matched = []
        for a in amcl_samples:
            i = int(np.searchsorted(gt_t, a["stamp"]))
            cand = []
            if i > 0:
                cand.append(i - 1)
            if i < len(gt_t):
                cand.append(i)
            best_i = min(cand, key=lambda k: abs(gt_t[k] - a["stamp"]))
            dt = abs(gt_t[best_i] - a["stamp"])
            if dt <= 0.1:
                g = gt_samples[best_i]
                gx_m, gy_m, gyaw_m = world_to_map(g["x"], g["y"], g["yaw"])
                xy_err = math.hypot(a["x"] - gx_m, a["y"] - gy_m)
                yaw_err = abs(wrap(a["yaw"] - gyaw_m))
                matched.append({
                    **a,
                    "gt_map_x": gx_m,
                    "gt_map_y": gy_m,
                    "gt_map_yaw": gyaw_m,
                    "xy_err_m": xy_err,
                    "yaw_err_rad": yaw_err,
                    "dt_s": dt,
                })

        # Compute T5 loop metrics & T6 final metrics
        loop_phases = {"loop_east_1", "loop_south", "loop_west", "loop_north", "loop_return", "loop_align_yaw", "loop_settle"}
        loop_rows = [m for m in matched if m["phase"] in loop_phases]
        t6_rows = [m for m in matched if m["phase"] == "t6_settle"]
        restart_rows = [m for m in matched if m["phase"] == "restart_ordinary_nudge"]

        report["t5_corridor_loop"] = {
            "samples": len(loop_rows),
            "xy_rmse_m": round(math.sqrt(sum(r["xy_err_m"] ** 2 for r in loop_rows) / max(1, len(loop_rows))), 5),
            "xy_max_m": round(max((r["xy_err_m"] for r in loop_rows), default=0.0), 5),
            "yaw_max_rad": round(max((r["yaw_err_rad"] for r in loop_rows), default=0.0), 5),
            "final_xy_err_m": round(loop_rows[-1]["xy_err_m"], 5) if loop_rows else None,
            "final_yaw_err_rad": round(loop_rows[-1]["yaw_err_rad"], 5) if loop_rows else None,
        }
        report["t6_corner_recovery"] = {
            "samples": len(t6_rows),
            "final_xy_err_m": round(t6_rows[-1]["xy_err_m"], 5) if t6_rows else None,
            "final_yaw_err_rad": round(t6_rows[-1]["yaw_err_rad"], 5) if t6_rows else None,
            "final_sigma_yaw_rad": round(math.sqrt(max(0.0, t6_rows[-1]["cov_yaw"])), 5) if t6_rows else None,
        }
        report["restart_ordinary_nudge_final"] = {
            "samples": len(restart_rows),
            "final_xy_err_m": round(restart_rows[-1]["xy_err_m"], 5) if restart_rows else None,
            "final_yaw_err_rad": round(restart_rows[-1]["yaw_err_rad"], 5) if restart_rows else None,
            "final_cov_diag": [restart_rows[-1]["cov_x"], restart_rows[-1]["cov_y"], restart_rows[-1]["cov_yaw"]] if restart_rows else None,
        }
        report["covariance_validation"] = {
            "total_amcl_pose_msgs": len(cov_checks),
            "all_finite": all(c["finite"] for c in cov_checks),
            "all_valid_psd_and_positive": all(c["valid_psd_and_positive"] for c in cov_checks),
            "max_symmetry_err": max((c["sym_max_err"] for c in cov_checks), default=0.0),
            "min_eig_6x6_overall": min((c["min_eig_6x6"] for c in cov_checks), default=0.0),
            "min_eig_xy_overall": min((c["min_eig_xy"] for c in cov_checks), default=0.0),
        }
        report["particle_unimodality"] = particle_evals

        if matched:
            with (OUT / "m5_gate_aligned_errors.csv").open("w") as f:
                w = csv.DictWriter(f, fieldnames=list(matched[0].keys()))
                w.writeheader()
                w.writerows(matched)
        (OUT / "m5_gate_completion_summary.json").write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
