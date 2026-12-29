#!/usr/bin/env python3
"""M7.3 isolated ROS 2 smoke test for velocity_guard (no Gazebo or robot motion).

Verifies:
  - Topic types and QoS (/cmd_vel_requested, /scan SensorDataQoS, /cmd_vel, /diagnostics)
  - Services (/safety/estop, /safety/reset)
  - Startup zero /cmd_vel output and STARTUP_HOLD diagnostics when /cmd_vel_requested is active without /scan
  - Graceful SIGINT shutdown zero publication and clean exit (0 survivors)
"""

import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.qos import ReliabilityPolicy
from std_srvs.srv import SetBool, Trigger

OUT_JSON = Path("/home/yash_surve/amr_ws/docs/results/m73_guard_smoke.json")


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


def main():
    os.environ["ROS_DOMAIN_ID"] = "173"
    env = os.environ.copy()
    log_p = Path("/tmp/m73_guard_smoke.log")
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
    report = {}
    try:
        rclpy.init()
        node = rclpy.create_node("m73_smoke_probe")
        cmds_out = []
        diags = []

        pub_req = node.create_publisher(Twist, "/cmd_vel_requested", 10)
        node.create_subscription(Twist, "/cmd_vel", lambda m: cmds_out.append((m.linear.x, m.angular.z)), 20)
        node.create_subscription(DiagnosticArray, "/diagnostics", lambda m: diags.append(m), 10)
        estop_cli = node.create_client(SetBool, "/safety/estop")
        reset_cli = node.create_client(Trigger, "/safety/reset")

        t_wait = time.monotonic() + 15.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.05)
            if pub_req.get_subscription_count() >= 1 and diags and cmds_out:
                break

        # Publish non-zero /cmd_vel_requested without /scan; expect zero /cmd_vel
        req = Twist()
        req.linear.x = 0.20
        req.angular.z = 0.30
        t_hold = time.monotonic() + 1.0
        while time.monotonic() < t_hold:
            pub_req.publish(req)
            rclpy.spin_once(node, timeout_sec=0.05)

        estop_ready = estop_cli.wait_for_service(timeout_sec=3.0)
        reset_ready = reset_cli.wait_for_service(timeout_sec=3.0)

        scan_subs = [
            {"node": x.node_name, "type": x.topic_type, "reliability": str(x.qos_profile.reliability)}
            for x in node.get_subscriptions_info_by_topic("/scan")
        ]
        cmd_req_subs = [
            {"node": x.node_name, "type": x.topic_type, "reliability": str(x.qos_profile.reliability)}
            for x in node.get_subscriptions_info_by_topic("/cmd_vel_requested")
        ]
        cmd_out_pubs = [
            {"node": x.node_name, "type": x.topic_type, "reliability": str(x.qos_profile.reliability)}
            for x in node.get_publishers_info_by_topic("/cmd_vel")
        ]
        diag_pubs = [
            {"node": x.node_name, "type": x.topic_type}
            for x in node.get_publishers_info_by_topic("/diagnostics")
        ]

        last_diag = None
        if diags and diags[-1].status:
            st = diags[-1].status[0]
            last_diag = {
                "level": int.from_bytes(st.level, "little") if isinstance(st.level, bytes) else int(st.level),
                "message": st.message,
                "values": {kv.key: kv.value for kv in st.values},
            }

        report = {
            "scan_subs": scan_subs,
            "scan_best_effort": any("BEST_EFFORT" in str(x["reliability"]) or x["reliability"] == "2" for x in scan_subs),
            "cmd_vel_requested_subs": cmd_req_subs,
            "cmd_vel_pubs": cmd_out_pubs,
            "diagnostics_pubs": diag_pubs,
            "estop_service_ready": estop_ready,
            "reset_service_ready": reset_ready,
            "cmd_vel_count": len(cmds_out),
            "all_startup_cmds_zero": bool(cmds_out) and all(vx == 0.0 and wz == 0.0 for vx, wz in cmds_out),
            "last_diag": last_diag,
        }
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        t0 = time.monotonic()
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            rc = proc.wait(timeout=10)
        else:
            rc = proc.returncode
        log_f.close()
        time.sleep(0.3)
        log_txt = log_p.read_text(errors="replace")
        report["shutdown"] = {
            "rc": rc,
            "wall_s": round(time.monotonic() - t0, 3),
            "zero_published_on_shutdown": "Published shutdown zero /cmd_vel" in log_txt,
        }
        report["survivors"] = pgrep_guard()
        OUT_JSON.write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
