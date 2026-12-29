#!/usr/bin/env python3
"""M7.G targeted live Gazebo stopping tests for remaining gaps:
  1) Live reverse obstacle stop (GT stopping distance + rear clearance)
  2) Live sudden-obstacle insertion while moving forward at 0.25 m/s
  3) Live rotation obstacle stop (corner swing toward side/front obstacle)
  4) Live combined-motion arc obstacle stop (vx=0.25, wz=+0.80)
  5) Bounded SIGKILL guard-crash DiffDrive retention evidence (stopped safely by test harness)

Uses standalone velocity_guard + headless Gazebo (no Nav2 running concurrently).
"""

import json
import math
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseArray, Twist
from rclpy.qos import qos_profile_sensor_data

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m7g_live_stopping_gaps.json")


def stamp_sec(s):
    return s.sec + s.nanosec * 1e-9


def q_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def pgrep_atlas():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|parameter_bridge|robot_state_publisher|velocity_guard"],
        capture_output=True,
        text=True,
    )
    return [
        line for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def spawn_box(env, name, x, y, z, sx, sy, sz):
    sdf = (
        f'<sdf version="1.8"><model name="{name}"><static>true</static>'
        f'<pose>{x} {y} {z} 0 0 0</pose><link name="link">'
        f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
        f'<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
        f'<material><ambient>0.8 0.2 0.2 1</ambient><diffuse>0.8 0.2 0.2 1</diffuse></material>'
        f'</visual></link></model></sdf>'
    )
    req = f'sdf: "{sdf.replace(chr(34), chr(92) + chr(34))}"'
    r = subprocess.run(
        ["gz", "service", "-s", "/world/warehouse/create",
         "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
         "--timeout", "5000", "--req", req],
        env=env, capture_output=True, text=True, timeout=10,
    )
    return r.returncode == 0 and "true" in r.stdout.lower()


def remove_entity(env, name):
    req = f'name: "{name}" type: MODEL'
    r = subprocess.run(
        ["gz", "service", "-s", "/world/warehouse/remove",
         "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
         "--timeout", "5000", "--req", req],
        env=env, capture_output=True, text=True, timeout=10,
    )
    return r.returncode == 0 and "true" in r.stdout.lower()


def make_twist(vx, wz):
    m = Twist()
    m.linear.x = float(vx)
    m.angular.z = float(wz)
    return m


def main():
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "179"
    env["GZ_PARTITION"] = f"atlas_m7g_{os.getpid()}"
    os.environ["ROS_DOMAIN_ID"] = "179"

    log_dir = Path("/tmp/atlas-m7g-gaps")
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
    results = {}

    try:
        sim = start("simulation", [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ])
        t_end = time.monotonic() + 30.0
        while "Entity creation successful" not in (log_dir / "simulation.log").read_text(errors="replace"):
            assert time.monotonic() < t_end and sim.poll() is None, "spawn timeout"
            time.sleep(0.25)

        start("ground_truth", [
            "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
            "/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
            "--ros-args", "-r", "__node:=m7g_gt", "-r", "/world/warehouse/pose/info:=/m7g_gt",
        ])
        safety_proc = start("safety", [
            "ros2", "launch", "amr_safety", "safety.launch.py", "use_sim_time:=true",
        ])

        native = subprocess.run(
            ["gz", "topic", "-e", "-t", "/world/warehouse/pose/info", "-n", "1"],
            env=env, capture_output=True, text=True, timeout=10,
        ).stdout
        atlas_idx = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', native).index("atlas")

        rclpy.init()
        node = rclpy.create_node("m7g_gap_probe")
        st = {"gt": None, "cmd_out": (0.0, 0.0), "diag_state": "", "diag_reason": ""}

        def on_diag(m):
            for s in m.status:
                if s.name == "amr_safety/velocity_guard":
                    vals = {kv.key: kv.value for kv in s.values}
                    st["diag_state"] = vals.get("state", "")
                    st["diag_reason"] = vals.get("reason_code", "")

        pub_req = node.create_publisher(Twist, "/cmd_vel_requested", 10)
        pub_direct_stop = node.create_publisher(Twist, "/cmd_vel", 10)  # Used ONLY after SIGKILL test
        node.create_subscription(
            PoseArray, "/m7g_gt",
            lambda m: st.update(gt=(stamp_sec(m.header.stamp), float(m.poses[atlas_idx].position.x),
                                    float(m.poses[atlas_idx].position.y), q_yaw(m.poses[atlas_idx].orientation))),
            qos_profile_sensor_data,
        )
        node.create_subscription(Twist, "/cmd_vel", lambda m: st.update(cmd_out=(float(m.linear.x), float(m.angular.z))), 20)
        node.create_subscription(DiagnosticArray, "/diagnostics", on_diag, 20)

        t_ready = time.monotonic() + 15.0
        while not (st["gt"] and pub_req.get_subscription_count() >= 1):
            assert time.monotonic() < t_ready, "readiness timeout"
            rclpy.spin_once(node, timeout_sec=0.05)

        def hold_cmd(vx, wz, wall_s):
            end_t = time.monotonic() + wall_s
            while time.monotonic() < end_t:
                pub_req.publish(make_twist(vx, wz))
                rclpy.spin_once(node, timeout_sec=0.02)

        def wait_rest(vx, wz, wall_s=1.8):
            hold_cmd(vx, wz, wall_s)

        # Wait for first valid scan (leave STARTUP_HOLD)
        hold_cmd(0.0, 0.0, 0.8)

        # ------------------------------------------------------------------
        # 1) LIVE REVERSE OBSTACLE STOP (box at x=-1.10 -> east face x=-0.90)
        # ------------------------------------------------------------------
        assert spawn_box(env, "m7g_rev_box", -1.10, 0.0, 0.30, 0.40, 0.80, 0.60)
        box_east_face = -0.90
        hold_cmd(0.0, 0.0, 0.5)
        trig_x = None
        t_lim = time.monotonic() + 20.0
        while time.monotonic() < t_lim:
            pub_req.publish(make_twist(-0.25, 0.0))
            rclpy.spin_once(node, timeout_sec=0.02)
            if st["diag_state"] == "OBSTACLE_BLOCKED" and st["cmd_out"][0] == 0.0:
                _, trig_x, _, _ = st["gt"]
                break
        assert trig_x is not None, "reverse OBSTACLE_BLOCKED did not trigger"
        wait_rest(-0.25, 0.0, 1.8)
        _, rest_x, _, _ = st["gt"]
        rev_stop_dist = trig_x - rest_x
        rev_unpadded_clr = (rest_x - 0.18) - box_east_face
        rev_padded_clr = (rest_x - 0.20) - box_east_face
        results["live_reverse_obstacle_stop"] = {
            "box_east_face_x_m": box_east_face,
            "trigger_gt_x_m": round(trig_x, 5),
            "rest_gt_x_m": round(rest_x, 5),
            "physical_stopping_distance_m": round(rev_stop_dist, 5),
            "unpadded_rear_clearance_m": round(rev_unpadded_clr, 5),
            "padded_rear_clearance_m": round(rev_padded_clr, 5),
            "within_conservative_bound_0.13m": rev_stop_dist <= 0.13,
            "no_contact": rev_unpadded_clr > 0.0,
            "passed": rev_unpadded_clr > 0.0 and rev_stop_dist <= 0.13,
        }
        remove_entity(env, "m7g_rev_box")
        hold_cmd(0.0, 0.0, 0.8)

        # ------------------------------------------------------------------
        # 2) LIVE SUDDEN-OBSTACLE INSERTION WHILE MOVING FORWARD (0.25 m/s)
        # ------------------------------------------------------------------
        # Accelerate forward in clear central aisle for 1.5 s wall
        hold_cmd(0.25, 0.0, 1.5)
        _, x_ins, y_ins, _ = st["gt"]
        # Spawn box ahead so front face is 0.65 m ahead of robot center (0.47 m ahead of front bumper)
        box_center_x = x_ins + 0.85
        box_west_face = box_center_x - 0.20
        assert spawn_box(env, "m7g_sudden_box", box_center_x, y_ins, 0.30, 0.40, 0.80, 0.60)
        t_ins_wall = time.monotonic()
        trig_x_s = None
        t_lim = time.monotonic() + 12.0
        while time.monotonic() < t_lim:
            pub_req.publish(make_twist(0.25, 0.0))
            rclpy.spin_once(node, timeout_sec=0.02)
            if st["diag_state"] == "OBSTACLE_BLOCKED" and st["cmd_out"][0] == 0.0:
                _, trig_x_s, _, _ = st["gt"]
                break
        assert trig_x_s is not None, "sudden obstacle OBSTACLE_BLOCKED did not trigger"
        wait_rest(0.25, 0.0, 1.8)
        _, rest_x_s, _, _ = st["gt"]
        s_stop_dist = rest_x_s - trig_x_s
        s_unpadded_clr = box_west_face - (rest_x_s + 0.18)
        s_padded_clr = box_west_face - (rest_x_s + 0.20)
        results["live_sudden_obstacle_insertion"] = {
            "spawn_robot_gt_x_m": round(x_ins, 5),
            "box_west_face_x_m": round(box_west_face, 5),
            "trigger_gt_x_m": round(trig_x_s, 5),
            "rest_gt_x_m": round(rest_x_s, 5),
            "physical_stopping_distance_m": round(s_stop_dist, 5),
            "unpadded_front_clearance_m": round(s_unpadded_clr, 5),
            "padded_front_clearance_m": round(s_padded_clr, 5),
            "within_conservative_bound_0.13m": s_stop_dist <= 0.13,
            "no_contact": s_unpadded_clr > 0.0,
            "passed": s_unpadded_clr > 0.0 and s_stop_dist <= 0.13,
        }
        remove_entity(env, "m7g_sudden_box")
        # Return safely near center before rotation/arc checks
        hold_cmd(0.0, 0.0, 0.8)

        # ------------------------------------------------------------------
        # 3) LIVE ROTATION OBSTACLE STOP (front-left corner swing into box)
        # ------------------------------------------------------------------
        _, rx, ry, ryaw = st["gt"]
        # Place a small pillar at (+0.12, +0.265) in robot frame (blocks CCW rotation wz=+0.80)
        c, s = math.cos(ryaw), math.sin(ryaw)
        px = rx + c * 0.12 - s * 0.315  # box half-width 0.05 -> inner face at +0.265
        py = ry + s * 0.12 + c * 0.315
        assert spawn_box(env, "m7g_rot_pillar", px, py, 0.30, 0.10, 0.10, 0.60)
        hold_cmd(0.0, 0.0, 0.6)
        # First confirm rotation toward pillar is blocked
        hold_cmd(0.0, 0.80, 0.5)
        rot_blocked = (st["diag_state"] == "OBSTACLE_BLOCKED" and st["cmd_out"] == (0.0, 0.0))
        _, rx_after, ry_after, ryaw_after = st["gt"]
        yaw_drift = abs(wrap(ryaw_after - ryaw))
        # Confirm straight forward past the side pillar is still allowed
        hold_cmd(0.15, 0.0, 0.5)
        straight_allowed_past_side = (abs(st["cmd_out"][0] - 0.15) < 1e-3 or st["diag_state"] == "NORMAL")
        hold_cmd(0.0, 0.0, 0.4)
        results["live_rotation_obstacle_stop"] = {
            "diag_state_on_rot": "OBSTACLE_BLOCKED" if rot_blocked else st["diag_state"],
            "yaw_drift_rad": round(yaw_drift, 5),
            "rot_blocked": rot_blocked,
            "straight_allowed_note": straight_allowed_past_side,
            "passed": rot_blocked and yaw_drift < 0.08,
        }
        remove_entity(env, "m7g_rot_pillar")
        hold_cmd(0.0, 0.0, 0.6)

        # ------------------------------------------------------------------
        # 4) LIVE COMBINED-MOTION ARC OBSTACLE STOP (vx=0.25, wz=+0.80)
        # ------------------------------------------------------------------
        _, ax, ay, ayaw = st["gt"]
        c, s = math.cos(ayaw), math.sin(ayaw)
        # Box centered so face sits near (+0.24, +0.26) in robot frame (curved arc path)
        bx = ax + c * 0.24 - s * 0.31
        by = ay + s * 0.24 + c * 0.31
        assert spawn_box(env, "m7g_arc_pillar", bx, by, 0.30, 0.10, 0.10, 0.60)
        hold_cmd(0.0, 0.0, 0.6)
        hold_cmd(0.25, 0.80, 0.5)
        arc_blocked = (st["diag_state"] == "OBSTACLE_BLOCKED" and st["cmd_out"] == (0.0, 0.0))
        _, ax_after, ay_after, ayaw_after = st["gt"]
        arc_disp = math.hypot(ax_after - ax, ay_after - ay)
        results["live_combined_arc_obstacle_stop"] = {
            "diag_state_on_arc": "OBSTACLE_BLOCKED" if arc_blocked else st["diag_state"],
            "disp_m": round(arc_disp, 5),
            "arc_blocked": arc_blocked,
            "passed": arc_blocked and arc_disp < 0.05,
        }
        remove_entity(env, "m7g_arc_pillar")
        hold_cmd(0.0, 0.0, 0.6)

        # ------------------------------------------------------------------
        # 5) BOUNDED SIGKILL CRASH LIMITATION CAPTURE (safety doc evidence)
        # ------------------------------------------------------------------
        # Move slowly forward (0.15 m/s) in open space, then SIGKILL velocity_guard
        hold_cmd(0.15, 0.0, 0.8)
        _, x_pre_kill, _, _ = st["gt"]
        # Kill only the velocity_guard process group
        os.killpg(safety_proc.pid, signal.SIGKILL)
        kill_rc = safety_proc.wait(timeout=5)
        procs = [x for x in procs if x[0] != "safety"]
        # Observe 0.6 s wall time without sending any zero command
        t_obs = time.monotonic() + 0.6
        while time.monotonic() < t_obs:
            rclpy.spin_once(node, timeout_sec=0.02)
        _, x_post_kill, _, _ = st["gt"]
        # Safely stop robot directly via /cmd_vel (harness cleanup ONLY)
        for _ in range(10):
            pub_direct_stop.publish(make_twist(0.0, 0.0))
            rclpy.spin_once(node, timeout_sec=0.02)
        drift_after_sigkill = x_post_kill - x_pre_kill
        results["sigkill_crash_limitation_evidence"] = {
            "sigkill_rc": kill_rc,
            "drift_after_sigkill_0.6s_m": round(drift_after_sigkill, 5),
            "diffdrive_retained_velocity": abs(drift_after_sigkill) > 0.02,
            "note": "Demonstrates documented limitation: Gazebo DiffDrive has no built-in command timeout and keeps moving after abrupt guard SIGKILL until external stop.",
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
        survivors = pgrep_atlas()
        results["shutdown"] = shutdowns
        results["survivors"] = survivors
        results["all_stop_tests_passed"] = (
            results.get("live_reverse_obstacle_stop", {}).get("passed", False)
            and results.get("live_sudden_obstacle_insertion", {}).get("passed", False)
            and results.get("live_rotation_obstacle_stop", {}).get("passed", False)
            and results.get("live_combined_arc_obstacle_stop", {}).get("passed", False)
            and len(survivors) == 0
        )
        OUT_JSON.write_text(json.dumps(results, indent=2))
        print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
