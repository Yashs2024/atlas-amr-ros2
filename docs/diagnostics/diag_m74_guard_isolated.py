#!/usr/bin/env python3
"""M7.4 automated isolated ROS 2 fault-injection & latency test (no Gazebo)."""

import csv
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool, Trigger

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m74_guard_isolated_summary.json")
OUT_CSV = Path("/home/yash_surve/amr_ws/docs/results/m74_guard_latency.csv")


def pgrep_guard():
    res = subprocess.run(
        ["pgrep", "-af", "velocity_guard|safety.launch.py"],
        capture_output=True,
        text=True,
    )
    return [
        line for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def percentile(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    idx = min(len(s) - 1, max(0, int(math.ceil((p / 100.0) * len(s))) - 1))
    return round(s[idx], 3)


def make_scan(stamp_s, default_r=4.0, frame_id="laser_link"):
    msg = LaserScan()
    sec = int(stamp_s)
    nsec = int((stamp_s - sec) * 1e9)
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nsec
    msg.header.frame_id = frame_id
    msg.angle_min = -math.pi
    msg.angle_increment = (2.0 * math.pi) / 360.0
    msg.angle_max = msg.angle_min + 359.0 * msg.angle_increment
    msg.range_min = 0.12
    msg.range_max = 8.0
    msg.ranges = [float(default_r)] * 360
    return msg


def put_obstacle(scan_msg, x, y):
    r = math.hypot(x, y)
    phi = math.atan2(y, x)
    idx = int(round((phi - scan_msg.angle_min) / scan_msg.angle_increment)) % 360
    scan_msg.ranges[idx] = float(r)


def make_twist(vx, wz):
    t = Twist()
    t.linear.x = float(vx)
    t.angular.z = float(wz)
    return t


def main():
    os.environ["ROS_DOMAIN_ID"] = "174"
    env = os.environ.copy()
    log_p = Path("/tmp/m74_guard_isolated.log")
    log_f = log_p.open("w")

    proc = subprocess.Popen(
        ["ros2", "launch", "amr_safety", "safety.launch.py", "use_sim_time:=false"],
        env=env,
        stdout=log_f,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )

    node = None
    summary = {"checks": {}, "latency": {}}
    latency_rows = []
    cmd_rx = []

    try:
        rclpy.init()
        node = rclpy.create_node("m74_fault_injector")
        diags = []

        qos_scan = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        pub_scan = node.create_publisher(LaserScan, "/scan", qos_scan)
        pub_cmd = node.create_publisher(Twist, "/cmd_vel_requested", 10)
        node.create_subscription(
            Twist, "/cmd_vel",
            lambda m: cmd_rx.append((time.monotonic(), float(m.linear.x), float(m.angular.z))),
            50,
        )
        node.create_subscription(DiagnosticArray, "/diagnostics", lambda m: diags.append(m), 20)
        estop_cli = node.create_client(SetBool, "/safety/estop")
        reset_cli = node.create_client(Trigger, "/safety/reset")

        # Wait for discovery
        t_wait = time.monotonic() + 15.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.02)
            if pub_cmd.get_subscription_count() >= 1 and pub_scan.get_subscription_count() >= 1 and cmd_rx:
                break
        assert estop_cli.wait_for_service(timeout_sec=5.0)
        assert reset_cli.wait_for_service(timeout_sec=5.0)

        cmd_pubs = [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel")]
        summary["checks"]["sole_cmd_vel_publisher"] = (cmd_pubs == ["velocity_guard"])

        sim_t = [10.0]

        def step_feed(scan_fn, cmd_fn, duration_s=0.35):
            end_t = time.monotonic() + duration_s
            last_pub = 0.0
            while time.monotonic() < end_t:
                now = time.monotonic()
                if now - last_pub >= 0.08:
                    sim_t[0] += 0.10
                    if scan_fn is not None:
                        pub_scan.publish(scan_fn(sim_t[0]))
                    if cmd_fn is not None:
                        pub_cmd.publish(cmd_fn())
                    last_pub = now
                rclpy.spin_once(node, timeout_sec=0.01)

        def last_cmd():
            return cmd_rx[-1][1], cmd_rx[-1][2]

        def last_diag_state():
            if not diags or not diags[-1].status:
                return "", ""
            vals = {kv.key: kv.value for kv in diags[-1].status[0].values}
            return vals.get("state", ""), vals.get("reason_code", "")

        # 1. Startup zero before first scan
        cmd_rx.clear()
        step_feed(None, lambda: make_twist(0.20, 0.20), 0.35)
        summary["checks"]["startup_zero"] = all(vx == 0.0 and wz == 0.0 for _, vx, wz in cmd_rx)

        # 2. Normal & clamping
        step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, -0.30), 0.35)
        vx, wz = last_cmd()
        summary["checks"]["normal_passthrough"] = (abs(vx - 0.20) < 1e-6 and abs(wz + 0.30) < 1e-6)

        step_feed(lambda t: make_scan(t), lambda: make_twist(1.0, 2.0), 0.35)
        vx, wz = last_cmd()
        summary["checks"]["velocity_clamping"] = (abs(vx - 0.25) < 1e-6 and abs(wz - 0.80) < 1e-6)

        # 3. Forward obstacle -> blocks fwd, allows reverse
        def fwd_obs(t):
            s = make_scan(t)
            put_obstacle(s, 0.32, 0.0)
            return s
        step_feed(fwd_obs, lambda: make_twist(0.25, 0.0), 0.30)
        summary["checks"]["forward_obstacle_blocked"] = (last_cmd() == (0.0, 0.0))
        step_feed(lambda t: make_scan(t), lambda: make_twist(-0.15, 0.0), 0.35)
        summary["checks"]["reverse_after_forward_block"] = (abs(last_cmd()[0] + 0.15) < 1e-6)

        # 4. Reverse obstacle -> blocks reverse
        def rev_obs(t):
            s = make_scan(t)
            put_obstacle(s, -0.28, 0.0)
            return s
        step_feed(rev_obs, lambda: make_twist(-0.15, 0.0), 0.30)
        summary["checks"]["reverse_obstacle_blocked"] = (last_cmd() == (0.0, 0.0))

        # 5. Narrow corridor + rotation block + combined arc block
        def corridor_scan(t):
            s = make_scan(t)
            put_obstacle(s, 0.0, 0.26)
            put_obstacle(s, 0.0, -0.26)
            return s
        step_feed(corridor_scan, lambda: make_twist(0.25, 0.0), 0.35)
        summary["checks"]["narrow_corridor_straight"] = (abs(last_cmd()[0] - 0.25) < 1e-6)

        def rot_wall_scan(t):
            s = make_scan(t)
            put_obstacle(s, 0.12, 0.26)
            return s
        step_feed(rot_wall_scan, lambda: make_twist(0.0, 0.80), 0.30)
        summary["checks"]["rotation_obstacle_blocked"] = (last_cmd() == (0.0, 0.0))

        def arc_scan(t):
            s = make_scan(t)
            put_obstacle(s, 0.24, 0.25)
            return s
        step_feed(arc_scan, lambda: make_twist(0.25, 0.80), 0.30)
        summary["checks"]["combined_arc_blocked"] = (last_cmd() == (0.0, 0.0))

        # 6. Safe retreat (encroaching +0.205, 0.0 -> reverse capped to -0.15)
        def retreat_scan(t):
            s = make_scan(t)
            put_obstacle(s, 0.205, 0.0)
            return s
        step_feed(retreat_scan, lambda: make_twist(0.20, 0.0), 0.25)
        blocked_fwd = (last_cmd() == (0.0, 0.0))
        step_feed(retreat_scan, lambda: make_twist(-0.25, 0.0), 0.25)
        st, _ = last_diag_state()
        summary["checks"]["safe_retreat"] = (blocked_fwd and st == "SAFE_RETREAT" and abs(last_cmd()[0] + 0.15) < 1e-6)

        # 7. Multi-trial obstacle-injection stop latency (20 trials, p99 <= 150 ms)
        obs_lat_ms = []
        for trial in range(20):
            # Restore clear motion
            step_feed(lambda t: make_scan(t), lambda: make_twist(0.25, 0.0), 0.32)
            assert abs(last_cmd()[0] - 0.25) < 1e-6, f"trial {trial} did not reach 0.25"
            sim_t[0] += 0.10
            s_obs = make_scan(sim_t[0])
            put_obstacle(s_obs, 0.30, 0.0)
            idx0 = len(cmd_rx)
            t_pub = time.monotonic()
            pub_scan.publish(s_obs)
            pub_cmd.publish(make_twist(0.25, 0.0))
            lat = None
            t_lim = t_pub + 1.0
            while time.monotonic() < t_lim:
                rclpy.spin_once(node, timeout_sec=0.005)
                for ts, vx, wz in cmd_rx[idx0:]:
                    if vx == 0.0 and wz == 0.0:
                        lat = (ts - t_pub) * 1000.0
                        break
                if lat is not None:
                    break
            assert lat is not None, f"obstacle trial {trial} never stopped"
            obs_lat_ms.append(lat)
            latency_rows.append({"kind": "obstacle", "trial": trial, "latency_ms": round(lat, 3)})

        # 8. Command watchdog latency (5 trials, <= 600 ms)
        cmd_wd_ms = []
        for trial in range(5):
            step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.32)
            t_last_cmd = time.monotonic()
            pub_cmd.publish(make_twist(0.20, 0.0))
            idx0 = len(cmd_rx)
            lat = None
            last_scan_pub = 0.0
            t_lim = t_last_cmd + 1.5
            while time.monotonic() < t_lim:
                if time.monotonic() - last_scan_pub >= 0.09:
                    sim_t[0] += 0.10
                    pub_scan.publish(make_scan(sim_t[0]))
                    last_scan_pub = time.monotonic()
                rclpy.spin_once(node, timeout_sec=0.005)
                for ts, vx, wz in cmd_rx[idx0:]:
                    if vx == 0.0 and wz == 0.0:
                        lat = (ts - t_last_cmd) * 1000.0
                        break
                if lat is not None:
                    break
            assert lat is not None, f"cmd watchdog trial {trial} failed"
            cmd_wd_ms.append(lat)
            latency_rows.append({"kind": "cmd_watchdog", "trial": trial, "latency_ms": round(lat, 3)})

        # 9. Scan watchdog latency (5 trials, <= 600 ms)
        scan_wd_ms = []
        for trial in range(5):
            step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.32)
            sim_t[0] += 0.10
            t_last_scan = time.monotonic()
            pub_scan.publish(make_scan(sim_t[0]))
            idx0 = len(cmd_rx)
            lat = None
            last_cmd_pub = 0.0
            t_lim = t_last_scan + 1.5
            while time.monotonic() < t_lim:
                if time.monotonic() - last_cmd_pub >= 0.09:
                    pub_cmd.publish(make_twist(0.20, 0.0))
                    last_cmd_pub = time.monotonic()
                rclpy.spin_once(node, timeout_sec=0.005)
                for ts, vx, wz in cmd_rx[idx0:]:
                    if vx == 0.0 and wz == 0.0:
                        lat = (ts - t_last_scan) * 1000.0
                        break
                if lat is not None:
                    break
            assert lat is not None, f"scan watchdog trial {trial} failed"
            scan_wd_ms.append(lat)
            latency_rows.append({"kind": "scan_watchdog", "trial": trial, "latency_ms": round(lat, 3)})
            # Recover from SCAN_STALE with 3 distinct scans + fresh cmd
            step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.45)

        # 10. Malformed scans: >25% NaN, contiguous invalid sector, wrong frame
        def nan_scan(t):
            s = make_scan(t)
            for i in range(0, 360, 3):
                s.ranges[i] = float("nan")
            return s
        step_feed(nan_scan, lambda: make_twist(0.20, 0.0), 0.25)
        summary["checks"]["nan_scan_fault"] = (last_cmd() == (0.0, 0.0) and last_diag_state()[1] == "SCAN_INVALID_RANGES")
        step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.45)

        def sector_scan(t):
            s = make_scan(t)
            for i in range(170, 190):
                s.ranges[i] = float("nan")
            return s
        step_feed(sector_scan, lambda: make_twist(0.20, 0.0), 0.25)
        summary["checks"]["invalid_sector_fault"] = (last_cmd() == (0.0, 0.0) and last_diag_state()[1] == "SCAN_INVALID_SECTOR")
        step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.45)

        step_feed(lambda t: make_scan(t, frame_id="base_link"), lambda: make_twist(0.20, 0.0), 0.25)
        summary["checks"]["wrong_frame_fault"] = (last_cmd() == (0.0, 0.0) and last_diag_state()[1] == "SCAN_WRONG_FRAME")
        step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.45)

        # 11. Sim clock freeze, backward jump, duplicate scan non-recovery & fresh-cmd recovery
        frozen_t = sim_t[0]
        step_feed(lambda _t: make_scan(frozen_t), lambda: make_twist(0.20, 0.0), 0.40)
        summary["checks"]["clock_freeze_fault"] = (last_cmd() == (0.0, 0.0) and last_diag_state()[1] == "CLOCK_FROZEN")

        # Backward jump to 2.0
        sim_t[0] = 2.0
        pub_scan.publish(make_scan(sim_t[0]))
        step_feed(lambda _t: make_scan(2.05), lambda: make_twist(0.20, 0.0), 0.20)
        # Re-publish duplicate 2.05 scans: must NOT recover!
        dup_stayed_fault = (last_diag_state()[0] == "FAULT" and last_cmd() == (0.0, 0.0))
        summary["checks"]["duplicate_scans_do_not_recover"] = dup_stayed_fault

        # Recover with 3 distinct scans (2.15, 2.25, 2.35), no cmd published during recovery -> WAITING_FOR_FRESH_CMD
        sim_t[0] = 2.05
        step_feed(lambda t: make_scan(t), None, 0.30)
        t_spin_diag = time.monotonic() + 0.08
        while time.monotonic() < t_spin_diag:
            rclpy.spin_once(node, timeout_sec=0.01)
        st_wait, r_wait = last_diag_state()
        waited_for_fresh = (st_wait == "IDLE_CMD_TIMEOUT" and r_wait == "WAITING_FOR_FRESH_CMD" and last_cmd() == (0.0, 0.0))
        step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.30)
        summary["checks"]["fresh_cmd_after_fault_recovery"] = (waited_for_fresh and abs(last_cmd()[0] - 0.20) < 1e-6)

        # 12. E-stop latch, reset rejection, and release
        fut = estop_cli.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.20)
        estop_latched_ok = (last_diag_state()[0] == "ESTOP_LATCHED" and last_cmd() == (0.0, 0.0))

        fut_rst = reset_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fut_rst, timeout_sec=3.0)
        reset_rejected = (fut_rst.done() and not fut_rst.result().success)

        fut_rel = estop_cli.call_async(SetBool.Request(data=False))
        rclpy.spin_until_future_complete(node, fut_rel, timeout_sec=3.0)
        step_feed(lambda t: make_scan(t), lambda: make_twist(0.20, 0.0), 0.30)
        summary["checks"]["estop_latch_reset_release"] = (
            estop_latched_ok and reset_rejected and abs(last_cmd()[0] - 0.20) < 1e-6
        )

        # 13. Shutdown zero received by subscriber while driving non-zero
        idx_pre_sd = len(cmd_rx)
        t0_sd = time.monotonic()
        os.killpg(proc.pid, signal.SIGINT)
        rc_sd = proc.wait(timeout=10)
        t_spin = time.monotonic() + 0.5
        while time.monotonic() < t_spin:
            rclpy.spin_once(node, timeout_sec=0.02)
        sd_zeros = [1 for _, vx, wz in cmd_rx[idx_pre_sd:] if vx == 0.0 and wz == 0.0]
        summary["checks"]["shutdown_zero_received_by_subscriber"] = (len(sd_zeros) >= 1 and rc_sd == 0)
        summary["shutdown"] = {"rc": rc_sd, "wall_s": round(time.monotonic() - t0_sd, 3)}

        summary["latency"] = {
            "obstacle_stop": {
                "count": len(obs_lat_ms),
                "min_ms": round(min(obs_lat_ms), 3),
                "mean_ms": round(sum(obs_lat_ms) / len(obs_lat_ms), 3),
                "p99_ms": percentile(obs_lat_ms, 99),
                "max_ms": round(max(obs_lat_ms), 3),
                "pass_p99_le_150ms": percentile(obs_lat_ms, 99) <= 150.0,
            },
            "cmd_watchdog": {
                "count": len(cmd_wd_ms),
                "min_ms": round(min(cmd_wd_ms), 3),
                "p99_ms": percentile(cmd_wd_ms, 99),
                "max_ms": round(max(cmd_wd_ms), 3),
                "pass_max_le_600ms": max(cmd_wd_ms) <= 600.0,
            },
            "scan_watchdog": {
                "count": len(scan_wd_ms),
                "min_ms": round(min(scan_wd_ms), 3),
                "p99_ms": percentile(scan_wd_ms, 99),
                "max_ms": round(max(scan_wd_ms), 3),
                "pass_max_le_600ms": max(scan_wd_ms) <= 600.0,
            },
        }
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=10)
        log_f.close()
        time.sleep(0.3)
        survivors = pgrep_guard()
        summary["survivors"] = survivors
        summary["all_passed"] = (
            all(summary["checks"].values())
            and summary["latency"]["obstacle_stop"]["pass_p99_le_150ms"]
            and summary["latency"]["cmd_watchdog"]["pass_max_le_600ms"]
            and summary["latency"]["scan_watchdog"]["pass_max_le_600ms"]
            and len(survivors) == 0
        )
        with OUT_CSV.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["kind", "trial", "latency_ms"])
            w.writeheader()
            w.writerows(latency_rows)
        OUT_JSON.write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
