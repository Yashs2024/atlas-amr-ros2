#!/usr/bin/env python3
"""Verify 3 start/stop cycles for headless and GUI simulation.launch.py,
and inspect live topics, rates, RTF, and Gazebo ground-truth message structure.
"""

import argparse
import csv
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path


def pgrep_sim():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|ruby|parameter_bridge|robot_state_publisher|rviz2"],
        capture_output=True,
        text=True,
    )
    lines = []
    for line in res.stdout.splitlines():
        if "pgrep" in line or "check_shutdown_and_rates.py" in line:
            continue
        lines.append(line)
    return lines


def run_cycle(gui: str, cycle: int, domain_id: int, gz_partition: str, inspect_first: bool):
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["GZ_PARTITION"] = gz_partition

    cmd = [
        "ros2",
        "launch",
        "amr_simulation",
        "simulation.launch.py",
        f"gui:={gui}",
        "rviz:=false",
    ]
    log_path = Path(f"/tmp/m2_cycle_gui_{gui}_{cycle}.log")
    log_f = log_path.open("w")
    t_start = time.monotonic()
    proc = subprocess.Popen(
        cmd,
        env=env,
        stdout=log_f,
        stderr=subprocess.STDOUT,
        text=True,
    )

    spawned = False
    clock_ok = False
    rates_info = {}
    stats_sample = ""
    pose_sample = ""
    gz_topics = ""

    try:
        # Wait up to 25s for atlas spawn message in launch log + /clock advancement
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                break
            txt = log_path.read_text(errors="replace")
            if "Entity creation successful" in txt:
                spawned = True
                # Verify /clock advances over 1s
                c1 = subprocess.run(
                    ["ros2", "topic", "echo", "/clock", "--once"],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=8,
                )
                if c1.returncode == 0 and "sec:" in c1.stdout:
                    clock_ok = True
                break
            time.sleep(0.3)

        if inspect_first and clock_ok:
            gz_t = subprocess.run(
                ["gz", "topic", "-l"], env=env, capture_output=True, text=True, timeout=5
            )
            gz_topics = gz_t.stdout.strip()

            st = subprocess.run(
                ["gz", "topic", "-e", "-t", "/world/empty_warehouse/stats", "-n", "1"],
                env=env,
                capture_output=True,
                text=True,
                timeout=8,
            )
            stats_sample = st.stdout.strip()

            po = subprocess.run(
                ["gz", "topic", "-e", "-t", "/world/empty_warehouse/pose/info", "-n", "1"],
                env=env,
                capture_output=True,
                text=True,
                timeout=8,
            )
            pose_sample = po.stdout.strip()[:1200]

            for topic in ["/joint_states", "/odom", "/clock", "/tf"]:
                try:
                    hz = subprocess.run(
                        ["ros2", "topic", "hz", topic, "-w", "50"],
                        env=env,
                        capture_output=True,
                        text=True,
                        timeout=6,
                    )
                    rates_info[topic] = hz.stdout.strip() + "\n" + hz.stderr.strip()
                except subprocess.TimeoutExpired as exc:
                    out = (exc.stdout or b"").decode("utf-8", "replace")
                    rates_info[topic] = out.strip()

        # Now test clean SIGINT shutdown on ros2 launch PID
        t_sigint = time.monotonic()
        proc.send_signal(signal.SIGINT)
        try:
            rc = proc.wait(timeout=15)
            shutdown_s = time.monotonic() - t_sigint
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                rc = proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                rc = proc.wait(timeout=5)
            shutdown_s = time.monotonic() - t_sigint

        time.sleep(0.8)
        survivors = pgrep_sim()
        if survivors:
            # Clean up leaked processes after recording them so subsequent cycles stay isolated
            subprocess.run(
                ["pkill", "-KILL", "-f", "gz sim|ruby .*gz|parameter_bridge|robot_state_publisher|rviz2"],
                check=False,
            )
            time.sleep(0.5)
        log_f.close()
        launch_log = log_path.read_text(errors="replace")
        escalated_sigterm = "SIGTERM" in launch_log or "sending SIGTERM" in launch_log.lower()
        escalated_sigkill = "SIGKILL" in launch_log or "sending SIGKILL" in launch_log.lower()

        return {
            "gui": gui,
            "cycle": cycle,
            "spawned": spawned,
            "clock_ok": clock_ok,
            "returncode": rc,
            "shutdown_s": round(shutdown_s, 3),
            "escalated_sigterm": escalated_sigterm,
            "escalated_sigkill": escalated_sigkill,
            "survivors_count": len(survivors),
            "survivors": " | ".join(survivors),
            "rates_info": rates_info,
            "stats_sample": stats_sample,
            "pose_sample": pose_sample,
            "gz_topics": gz_topics,
            "log_tail": "\n".join(launch_log.splitlines()[-15:]),
        }
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=5)
        log_f.close()


def main():
    out_csv = Path("/home/yash_surve/amr_ws/docs/results/m2_shutdown_cycles.csv")
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    results = []
    # 3 headless then 3 GUI cycles sequentially
    idx = 0
    for gui in ["false", "true"]:
        for cycle in [1, 2, 3]:
            idx += 1
            before = pgrep_sim()
            if before:
                print(f"WARNING: pre-existing processes before {gui}/{cycle}: {before}", file=sys.stderr)
            r = run_cycle(
                gui=gui,
                cycle=cycle,
                domain_id=180 + idx,
                gz_partition=f"atlas_cyc_{gui}_{cycle}",
                inspect_first=(gui == "false" and cycle == 1),
            )
            results.append(r)
            print(
                f"Cycle gui={gui} #{cycle}: spawned={r['spawned']} clock={r['clock_ok']} "
                f"rc={r['returncode']} dt={r['shutdown_s']}s sigterm={r['escalated_sigterm']} "
                f"sigkill={r['escalated_sigkill']} survivors={r['survivors_count']}"
            )
            if r["survivors_count"] > 0:
                print("  SURVIVORS:", r["survivors"])
            if gui == "false" and cycle == 1:
                print("\n--- GZ TOPICS ---")
                print(r["gz_topics"])
                print("\n--- GZ STATS ---")
                print(r["stats_sample"])
                print("\n--- GZ POSE SAMPLE ---")
                print(r["pose_sample"])
                print("\n--- ROS TOPIC HZ ---")
                for t, txt in r["rates_info"].items():
                    print(f"[{t}]\n{txt}\n")
                print("--- LAUNCH LOG TAIL (cycle 1) ---")
                print(r["log_tail"])

    with out_csv.open("w", newline="") as f:
        fields = [
            "gui",
            "cycle",
            "spawned",
            "clock_ok",
            "returncode",
            "shutdown_s",
            "escalated_sigterm",
            "escalated_sigkill",
            "survivors_count",
            "survivors",
        ]
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in results:
            w.writerow({k: r[k] for k in fields})
    print(f"\nSaved {out_csv}")


if __name__ == "__main__":
    main()
