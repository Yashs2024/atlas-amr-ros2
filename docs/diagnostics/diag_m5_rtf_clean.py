#!/usr/bin/env python3
"""M5 clean normal-operation RTF measurement (60 s wall window each).

Measures:
  1) Headless Gazebo + localization.launch.py (RViz disabled)
  2) Headless Gazebo + localization.launch.py + RViz2 (localization.rviz)
Avoids GT bridge and heavy diagnostic logging during measurement.
"""

import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rosgraph_msgs.msg import Clock

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m5_rtf_clean.json")
RVIZ_CFG = "/home/yash_surve/amr_ws/install/amr_navigation/share/amr_navigation/rviz/localization.rviz"


def mem_used_pct():
    info = {}
    for line in Path("/proc/meminfo").read_text().splitlines():
        k, v = line.split(":", 1)
        info[k] = int(v.strip().split()[0])
    total = info["MemTotal"]
    avail = info["MemAvailable"]
    return round(100.0 * (total - avail) / total, 2)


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


def measure_mode(mode_name, with_rviz, domain_id):
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ["GZ_PARTITION"] = f"atlas_rtf_{mode_name}_{os.getpid()}"
    env = os.environ.copy()

    log_dir = Path("/tmp/atlas-m5-rtf")
    log_dir.mkdir(parents=True, exist_ok=True)
    procs = []

    def start(name, cmd):
        f = (log_dir / f"{mode_name}_{name}.log").open("w")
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
    try:
        sim = start("sim", [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ])
        t_end = time.monotonic() + 30.0
        while "Entity creation successful" not in (log_dir / f"{mode_name}_sim.log").read_text(errors="replace"):
            assert time.monotonic() < t_end and sim.poll() is None, "spawn timeout"
            time.sleep(0.25)

        start("loc", ["ros2", "launch", "amr_navigation", "localization.launch.py"])
        if with_rviz:
            start("rviz", ["rviz2", "-d", RVIZ_CFG, "--ros-args", "-p", "use_sim_time:=true"])

        # Let localization and RViz settle for 5 s wall time
        time.sleep(5.0)

        rclpy.init()
        node = rclpy.create_node(f"rtf_probe_{mode_name}")
        clocks = []
        node.create_subscription(Clock, "/clock", lambda m: clocks.append(m.clock.sec + m.clock.nanosec * 1e-9), 20)

        # Wait for first clock
        t_wait = time.monotonic() + 10.0
        while not clocks and time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert clocks, "no /clock received"

        t0_wall = time.monotonic()
        t0_sim = clocks[-1]
        mem_peak = mem_used_pct()
        while time.monotonic() - t0_wall < 60.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            mem_peak = max(mem_peak, mem_used_pct())
        t1_wall = time.monotonic()
        t1_sim = clocks[-1]

        wall_dt = t1_wall - t0_wall
        sim_dt = t1_sim - t0_sim
        rtf = sim_dt / wall_dt
        return {
            "mode": mode_name,
            "with_rviz": with_rviz,
            "wall_s": round(wall_dt, 3),
            "sim_s": round(sim_dt, 3),
            "rtf": round(rtf, 5),
            "mem_peak_pct": mem_peak,
            "shutdown": shutdowns,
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
        survivors = pgrep_sim()
        assert len(survivors) == 0, f"Survivors after {mode_name}: {survivors}"


def main():
    r1 = measure_mode("headless_no_rviz", False, 156)
    r2 = measure_mode("headless_with_rviz", True, 157)
    out = {"headless_no_rviz": r1, "headless_with_rviz": r2}
    OUT_JSON.write_text(json.dumps(out, indent=2))
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
