#!/usr/bin/env python3
"""M3.1 bounded native Gazebo LiDAR smoke test.

Launches simulation.launch.py (gui:=false rviz:=false) in a clean session/partition,
spawns one temporary static model with two box obstacles (+X face at 2.00 m,
+Y face at 1.50 m), and reads native /model/atlas/scan (gz.msgs.LaserScan) via
`gz topic -e --json-output` to verify frame_id, sample count, FOV, range bounds,
10 Hz update rate, and measured obstacle distances.
"""

import csv
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

WORKSPACE = Path("/home/yash_surve/amr_ws")
OUT_CSV = WORKSPACE / "docs/results/m31_native_lidar_smoke.csv"

TEMP_OBSTACLES_SDF = """<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="temp_obstacles">
    <static>true</static>
    <link name="box_front">
      <pose>2.25 0.0 0.40 0 0 0</pose>
      <collision name="c_front"><geometry><box><size>0.5 1.0 0.8</size></box></geometry></collision>
      <visual name="v_front"><geometry><box><size>0.5 1.0 0.8</size></box></geometry></visual>
    </link>
    <link name="box_left">
      <pose>0.0 1.75 0.40 0 0 0</pose>
      <collision name="c_left"><geometry><box><size>0.5 0.5 0.8</size></box></geometry></collision>
      <visual name="v_left"><geometry><box><size>0.5 0.5 0.8</size></box></geometry></visual>
    </link>
  </model>
</sdf>
"""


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


def parse_json_stream(text: str):
    dec = json.JSONDecoder()
    objs = []
    idx = 0
    n = len(text)
    while idx < n:
        while idx < n and text[idx].isspace():
            idx += 1
        if idx >= n:
            break
        obj, end = dec.raw_decode(text, idx)
        objs.append(obj)
        idx = end
    return objs


def main():
    os.environ["ROS_DOMAIN_ID"] = "135"
    os.environ["GZ_PARTITION"] = f"atlas_m31_lidar_{os.getpid()}"
    env = os.environ.copy()

    Path("/tmp/m31_temp_obstacles.sdf").write_text(TEMP_OBSTACLES_SDF)

    sim_log = Path("/tmp/m31_sim.log").open("w")
    sim_proc = subprocess.Popen(
        ["ros2", "launch", "amr_simulation", "simulation.launch.py", "gui:=false", "rviz:=false"],
        env=env,
        stdout=sim_log,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        deadline = time.monotonic() + 30.0
        spawned = False
        while time.monotonic() < deadline:
            if sim_proc.poll() is not None:
                raise RuntimeError("simulation.launch.py exited prematurely")
            if "Entity creation successful" in Path("/tmp/m31_sim.log").read_text(errors="replace"):
                spawned = True
                break
            time.sleep(0.3)
        if not spawned:
            raise TimeoutError("Timed out waiting for Atlas spawn")

        subprocess.run(
            [
                "ros2", "run", "ros_gz_sim", "create",
                "-world", "empty_warehouse",
                "-file", "/tmp/m31_temp_obstacles.sdf",
                "-name", "temp_obstacles",
                "-x", "0", "-y", "0", "-z", "0",
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        )
        time.sleep(0.5)

        gz_topics = subprocess.run(["gz", "topic", "-l"], env=env, capture_output=True, text=True, timeout=5).stdout.strip()
        assert "/model/atlas/scan" in gz_topics.splitlines(), f"/model/atlas/scan missing from:\n{gz_topics}"

        gz_info = subprocess.run(
            ["gz", "topic", "-i", "-t", "/model/atlas/scan"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5,
        ).stdout.strip()
        print("=== GZ TOPIC INFO (/model/atlas/scan) ===")
        print(gz_info)

        echo_res = subprocess.run(
            ["gz", "topic", "-e", "-t", "/model/atlas/scan", "-n", "15", "--json-output"],
            env=env,
            capture_output=True,
            text=True,
            timeout=20,
            check=True,
        )
        scans = parse_json_stream(echo_res.stdout)
        print(f"\nCaptured {len(scans)} native LaserScan messages")
        assert len(scans) >= 10, f"Expected >=10 scans, got {len(scans)}"

        rows = []
        stamps = []
        for idx, sc in enumerate(scans):
            hdr = sc.get("header", {})
            st = hdr.get("stamp", {})
            t_s = float(st.get("sec", 0)) + float(st.get("nsec", st.get("nanosec", 0))) * 1e-9
            stamps.append(t_s)

            frame_id = ""
            for kv in hdr.get("data", []):
                if kv.get("key") == "frame_id":
                    val = kv.get("value", [])
                    frame_id = val[0] if isinstance(val, list) and val else str(val)

            ranges = sc.get("ranges", [])
            n_pts = len(ranges)
            a_min = float(sc.get("angleMin", 0.0))
            a_max = float(sc.get("angleMax", 0.0))
            a_step = float(sc.get("angleStep", 0.0))
            r_min = float(sc.get("rangeMin", 0.0))
            r_max = float(sc.get("rangeMax", 0.0))

            def ray_at(target_ang):
                best_i = min(range(n_pts), key=lambda i: abs((a_min + i * a_step) - target_ang))
                return ranges[best_i]

            r_front = ray_at(0.0)
            r_left = ray_at(math.pi / 2.0)
            r_right = ray_at(-math.pi / 2.0)
            r_back = ray_at(a_min)

            nan_count = sum(1 for x in ranges if isinstance(x, str) and x.lower() == "nan" or (isinstance(x, float) and math.isnan(x)))
            finite_vals = [float(x) for x in ranges if isinstance(x, (int, float)) and math.isfinite(x)]

            rows.append({
                "scan_idx": idx,
                "sim_stamp_s": round(t_s, 4),
                "frame_id": frame_id,
                "count": n_pts,
                "angle_min_rad": round(a_min, 6),
                "angle_max_rad": round(a_max, 6),
                "angle_step_rad": round(a_step, 6),
                "range_min_m": r_min,
                "range_max_m": r_max,
                "nan_count": nan_count,
                "finite_count": len(finite_vals),
                "ray_0deg_front_m": r_front,
                "ray_p90deg_left_m": r_left,
                "ray_m90deg_right_m": r_right,
                "ray_m180deg_back_m": r_back,
            })

        dts = [round(stamps[i] - stamps[i - 1], 4) for i in range(1, len(stamps))]
        print("Per-scan sim dt (s):", dts)
        steady_dts = [d for d in dts if d > 0.0]
        mean_dt = sum(steady_dts) / len(steady_dts)
        rate_hz = 1.0 / mean_dt
        front_vals = [float(r["ray_0deg_front_m"]) for r in rows]
        left_vals = [float(r["ray_p90deg_left_m"]) for r in rows]
        front_mean = sum(front_vals) / len(front_vals)
        left_mean = sum(left_vals) / len(left_vals)

        print(f"frame_id={rows[0]['frame_id']} count={rows[0]['count']} rate_sim={rate_hz:.3f} Hz (dt={mean_dt:.4f}s)")
        print(f"angle=[{rows[0]['angle_min_rad']}, {rows[0]['angle_max_rad']}] range=[{rows[0]['range_min_m']}, {rows[0]['range_max_m']}]")
        print(f"+X front ray (expected ~2.00 m): mean={front_mean:.4f} m (min={min(front_vals):.4f}, max={max(front_vals):.4f})")
        print(f"+Y left ray  (expected ~1.50 m): mean={left_mean:.4f} m (min={min(left_vals):.4f}, max={max(left_vals):.4f})")
        print(f"-Y right ray: {rows[0]['ray_m90deg_right_m']}, -X back ray: {rows[0]['ray_m180deg_back_m']}, total NaNs: {sum(r['nan_count'] for r in rows)}")

        assert rows[0]["frame_id"] == "laser_link", f"Unexpected frame_id: {rows[0]['frame_id']}"
        assert rows[0]["count"] == 360, f"Unexpected sample count: {rows[0]['count']}"
        assert abs(rate_hz - 10.0) <= 0.5, f"Rate out of bounds: {rate_hz}"
        assert abs(front_mean - 2.00) <= 0.05, f"Front distance error: {front_mean}"
        assert abs(left_mean - 1.50) <= 0.05, f"Left distance error: {left_mean}"
        assert sum(r["nan_count"] for r in rows) == 0, "Unexpected NaNs in scan"

        OUT_CSV.parent.mkdir(parents=True, exist_ok=True)
        with OUT_CSV.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"Saved {OUT_CSV}")
    finally:
        if sim_proc.poll() is None:
            sim_proc.send_signal(signal.SIGINT)
            try:
                sim_proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                sim_proc.kill()
                sim_proc.wait(timeout=5)
        sim_log.close()
        time.sleep(0.5)
        survivors = pgrep_sim()
        print(f"Post-shutdown surviving processes: {len(survivors)}")
        if survivors:
            print("SURVIVORS:", survivors)


if __name__ == "__main__":
    main()
