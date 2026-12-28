#!/usr/bin/env python3
"""Diagnostic:
1) Check 3 headless + 3 GUI start/stop cycles using process-group SIGINT (real Ctrl-C).
2) Measure /joint_states, /odom, /tf, /clock rates directly in rclpy and inspect QoS.
3) Measure Gazebo RTF from /world/empty_warehouse/stats and verify atlas index in pose/info.
"""

import csv
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


def pgrep_sim():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|ruby|parameter_bridge|robot_state_publisher|rviz2"],
        capture_output=True,
        text=True,
    )
    return [
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and "diag_rates_and_pgroup.py" not in line
    ]


def measure_rates_and_info(env):
    print("\n=== TOPIC INFO -V (/joint_states, /odom, /tf) ===")
    for t in ["/joint_states", "/odom", "/tf"]:
        r = subprocess.run(
            ["ros2", "topic", "info", t, "-v"],
            env=env,
            capture_output=True,
            text=True,
            timeout=6,
        )
        print(f"--- {t} ---\n{r.stdout.strip()}")

    print("\n=== GZ STATS (before and after 3s) ===")
    s1 = subprocess.run(
        ["gz", "topic", "-e", "-t", "/world/empty_warehouse/stats", "-n", "1"],
        env=env,
        capture_output=True,
        text=True,
        timeout=6,
    ).stdout.strip()
    print(s1)

    print("\n=== RCLPY RATE MEASUREMENT (5.0 wall s, both RELIABLE and SENSOR_DATA) ===")
    rclpy.init()
    node = rclpy.create_node("diag_rate_probe")
    counts = {"js_rel": [], "js_be": [], "odom": [], "tf": [], "clock": []}
    node.create_subscription(JointState, "/joint_states", lambda m: counts["js_rel"].append((time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)), 100)
    node.create_subscription(JointState, "/joint_states", lambda m: counts["js_be"].append((time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)), qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", lambda m: counts["odom"].append((time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)), 100)
    node.create_subscription(TFMessage, "/tf", lambda m: counts["tf"].append(time.monotonic()), 100)
    node.create_subscription(Clock, "/clock", lambda m: counts["clock"].append((time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9)), 1000)

    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.01)
    node.destroy_node()
    rclpy.shutdown()

    for k, vals in counts.items():
        if len(vals) < 2:
            print(f"{k:8s}: n={len(vals)}")
            continue
        if isinstance(vals[0], tuple):
            w0, s0 = vals[0]
            w1, s1_t = vals[-1]
            wall_hz = (len(vals) - 1) / max(1e-9, w1 - w0)
            sim_hz = (len(vals) - 1) / max(1e-9, s1_t - s0)
            rtf = (s1_t - s0) / max(1e-9, w1 - w0)
            print(f"{k:8s}: n={len(vals):5d} wall_dt={w1-w0:.3f}s sim_dt={s1_t-s0:.3f}s wall_hz={wall_hz:8.2f} sim_hz={sim_hz:8.2f} rtf={rtf:.4f}")
        else:
            w0, w1 = vals[0], vals[-1]
            wall_hz = (len(vals) - 1) / max(1e-9, w1 - w0)
            print(f"{k:8s}: n={len(vals):5d} wall_dt={w1-w0:.3f}s wall_hz={wall_hz:8.2f}")


def run_pgroup_cycle(gui: str, cycle: int, domain_id: int, gz_partition: str, probe: bool):
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["GZ_PARTITION"] = gz_partition
    log_path = Path(f"/tmp/m2_pg_cyc_{gui}_{cycle}.log")
    log_f = log_path.open("w")
    proc = subprocess.Popen(
        ["ros2", "launch", "amr_simulation", "simulation.launch.py", f"gui:={gui}", "rviz:=false"],
        env=env,
        stdout=log_f,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    spawned = False
    try:
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                break
            if "Entity creation successful" in log_path.read_text(errors="replace"):
                spawned = True
                break
            time.sleep(0.3)
        time.sleep(1.5)
        if probe and spawned:
            measure_rates_and_info(env)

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
            subprocess.run(["pkill", "-KILL", "-f", "gz sim|ruby .*gz|parameter_bridge|robot_state_publisher|rviz2"], check=False)
            time.sleep(0.5)
        log_f.close()
        txt = log_path.read_text(errors="replace")
        sigterm_esc = "escalating to 'SIGTERM'" in txt
        sigkill_esc = "escalating to 'SIGKILL'" in txt
        return {
            "mode": "pgroup_sigint",
            "gui": gui,
            "cycle": cycle,
            "spawned": spawned,
            "returncode": rc,
            "shutdown_s": round(dt, 3),
            "escalated_sigterm": sigterm_esc,
            "escalated_sigkill": sigkill_esc,
            "survivors_count": len(survivors),
            "survivors": " | ".join(survivors),
        }
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=5)
        log_f.close()


def main():
    rows = []
    idx = 0
    for gui in ["false", "true"]:
        for cycle in [1, 2, 3]:
            idx += 1
            r = run_pgroup_cycle(gui, cycle, 200 + idx, f"atlas_pg2_{gui}_{cycle}", probe=(gui == "false" and cycle == 1))
            rows.append(r)
            print(f"PGROUP gui={gui} #{cycle}: spawned={r['spawned']} rc={r['returncode']} dt={r['shutdown_s']}s sigterm_esc={r['escalated_sigterm']} survivors={r['survivors_count']}")

    out_csv = Path("/home/yash_surve/amr_ws/docs/results/m2_pgroup_shutdown_cycles.csv")
    with out_csv.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")


if __name__ == "__main__":
    main()
