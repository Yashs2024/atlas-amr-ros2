#!/usr/bin/env python3
"""M3.3 bounded warehouse spawn, ROS /scan, publisher ownership, and RTF smoke test."""

import csv
import math
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

WORKSPACE = Path("/home/yash_surve/amr_ws")
OUT_CSV = WORKSPACE / "docs/results/m33_warehouse_smoke.csv"


def pgrep_sim():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|parameter_bridge|robot_state_publisher"],
        capture_output=True,
        text=True,
    )
    return [
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def main():
    os.environ["ROS_DOMAIN_ID"] = "137"
    os.environ["GZ_PARTITION"] = f"atlas_m33_wh_{os.getpid()}"
    env = os.environ.copy()

    log_path = Path("/tmp/m33_warehouse_sim.log")
    sim_log = log_path.open("w")
    sim_proc = subprocess.Popen(
        [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "gui:=false", "rviz:=false", "world:=warehouse",
        ],
        env=env,
        stdout=sim_log,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    node = None
    try:
        deadline = time.monotonic() + 30.0
        spawned = False
        while time.monotonic() < deadline:
            if sim_proc.poll() is not None:
                raise RuntimeError("simulation.launch.py exited prematurely")
            if "Entity creation successful" in log_path.read_text(errors="replace"):
                spawned = True
                break
            time.sleep(0.3)
        if not spawned:
            raise TimeoutError("Timed out waiting for Atlas spawn in warehouse")

        # Check publisher ownership via ROS CLI
        print("=== TOPIC INFO ===")
        for topic in ("/clock", "/odom", "/joint_states", "/scan", "/tf", "/tf_static"):
            info = subprocess.run(
                ["ros2", "topic", "info", topic],
                env=env,
                capture_output=True,
                text=True,
                timeout=6,
            ).stdout.strip()
            pub_line = next((l for l in info.splitlines() if "Publisher count:" in l), info)
            print(f"{topic}: {pub_line}")

        # Sample RTF from /world/warehouse/stats
        st_out = subprocess.run(
            ["gz", "topic", "-e", "-t", "/world/warehouse/stats", "-n", "1"],
            env=env,
            capture_output=True,
            text=True,
            timeout=8,
        ).stdout
        m_rtf = re.search(r"real_time_factor:\s*([0-9eE.+-]+)", st_out)
        rtf = float(m_rtf.group(1)) if m_rtf else float("nan")
        print(f"RTF (/world/warehouse/stats): {rtf:.4f}")

        # Collect 20 ROS /scan messages with SENSOR_DATA (BEST_EFFORT) QoS
        rclpy.init()
        node = rclpy.create_node("m33_warehouse_probe")
        scans = []
        node.create_subscription(
            LaserScan,
            "/scan",
            lambda m: scans.append(m),
            qos_profile_sensor_data,
        )
        t_end = time.monotonic() + 15.0
        while len(scans) < 20 and time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(scans) >= 20, f"Expected 20 /scan messages, got {len(scans)}"

        rows = []
        stamps = []
        for idx, sc in enumerate(scans):
            t_s = sc.header.stamp.sec + sc.header.stamp.nanosec * 1e-9
            stamps.append(t_s)
            n_pts = len(sc.ranges)

            def ray_at(target_ang):
                best_i = min(
                    range(n_pts),
                    key=lambda i: abs((sc.angle_min + i * sc.angle_increment) - target_ang),
                )
                return float(sc.ranges[best_i])

            nan_count = sum(1 for r in sc.ranges if math.isnan(r))
            rows.append({
                "scan_idx": idx,
                "sim_stamp_s": round(t_s, 4),
                "frame_id": sc.header.frame_id,
                "count": n_pts,
                "angle_min_rad": round(sc.angle_min, 6),
                "angle_max_rad": round(sc.angle_max, 6),
                "range_min_m": round(sc.range_min, 4),
                "range_max_m": round(sc.range_max, 4),
                "nan_count": nan_count,
                "ray_0deg_east_m": round(ray_at(0.0), 4),
                "ray_180deg_west_m": round(ray_at(sc.angle_min), 4),
                "ray_p90deg_north_m": round(ray_at(math.pi / 2.0), 4),
                "ray_m90deg_south_m": round(ray_at(-math.pi / 2.0), 4),
            })

        dts = [stamps[i] - stamps[i - 1] for i in range(1, len(stamps)) if stamps[i] > stamps[i - 1]]
        rate_hz = 1.0 / (sum(dts) / len(dts))
        east_m = sum(r["ray_0deg_east_m"] for r in rows) / len(rows)
        west_m = sum(r["ray_180deg_west_m"] for r in rows) / len(rows)
        north_m = sum(r["ray_p90deg_north_m"] for r in rows) / len(rows)
        south_m = sum(r["ray_m90deg_south_m"] for r in rows) / len(rows)
        total_nans = sum(r["nan_count"] for r in rows)

        print(f"\nframe_id={rows[0]['frame_id']} count={rows[0]['count']} rate_sim={rate_hz:.3f} Hz NaNs={total_nans}")
        print(f"  0 deg (+X, East wall,  exp 4.00 m): {east_m:.4f} m")
        print(f"180 deg (-X, West wall,  exp 4.00 m): {west_m:.4f} m")
        print(f"+90 deg (+Y, North wall, exp 3.00 m): {north_m:.4f} m")
        print(f"-90 deg (-Y, South shlf, exp 1.05 m): {south_m:.4f} m")

        assert rows[0]["frame_id"] == "laser_link"
        assert rows[0]["count"] == 360
        assert total_nans == 0
        assert abs(rate_hz - 10.0) <= 0.5
        assert abs(east_m - 4.00) <= 0.05
        assert abs(west_m - 4.00) <= 0.05
        assert abs(north_m - 3.00) <= 0.05
        assert abs(south_m - 1.05) <= 0.05

        OUT_CSV.parent.mkdir(parents=True, exist_ok=True)
        with OUT_CSV.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"Saved {OUT_CSV}")
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        if sim_proc.poll() is None:
            t0 = time.monotonic()
            sim_proc.send_signal(signal.SIGINT)
            try:
                rc = sim_proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                sim_proc.kill()
                rc = sim_proc.wait(timeout=5)
            print(f"Launch SIGINT shutdown: rc={rc} in {time.monotonic() - t0:.3f}s")
        sim_log.close()
        time.sleep(0.5)
        survivors = pgrep_sim()
        print(f"Post-shutdown surviving processes: {len(survivors)}")
        if survivors:
            print("SURVIVORS:", survivors)


if __name__ == "__main__":
    main()
