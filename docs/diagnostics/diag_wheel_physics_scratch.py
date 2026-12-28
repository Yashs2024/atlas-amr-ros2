#!/usr/bin/env python3
"""Diagnostic Run 5 (Scratch-only, no production file edits):
Investigates wheel collision geometry, contact point positions (via Gazebo Contact
system), friction, and effective wheel separation across 4 scratch variants:
  1. prod_35mm      : 0.035 m collision cylinder, mu=1.0 (production geometry + contact sensors)
  2. narrow_4mm     : 0.004 m collision cylinder, mu=1.0 (Claude's hypothesis)
  3. sphere_50mm    : r=0.05 m sphere collision, mu=1.0 (single-point reference)
  4. prod_35mm_mu05 : 0.035 m collision cylinder, mu=0.5 (friction sensitivity)
"""

import csv
import math
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState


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


def pgrep_sim():
    res = subprocess.run(
        ["pgrep", "-af", "gz sim|ruby|parameter_bridge|robot_state_publisher"],
        capture_output=True,
        text=True,
    )
    return [
        line
        for line in res.stdout.splitlines()
        if "pgrep" not in line and Path(__file__).name not in line
    ]


def build_scratch_files(scratch_dir: Path, variant: str):
    scratch_dir.mkdir(parents=True, exist_ok=True)
    world_src = Path("/home/yash_surve/amr_ws/src/amr_simulation/worlds/empty_warehouse.sdf").read_text()
    contact_plugin = """    <plugin
      filename="gz-sim-contact-system"
      name="gz::sim::systems::Contact">
    </plugin>
"""
    world_sdf = world_src.replace(
        "    <light type=\"directional\"",
        contact_plugin + "\n    <light type=\"directional\"",
    )
    world_path = scratch_dir / "scratch_world.sdf"
    world_path.write_text(world_sdf)

    urdf_proc = subprocess.run(
        [
            "xacro",
            "/home/yash_surve/amr_ws/src/amr_description/urdf/amr.urdf.xacro",
            "gazebo:=true",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    urdf = urdf_proc.stdout

    if variant == "narrow_4mm":
        for link_name in ["left_wheel_link", "right_wheel_link"]:
            pattern = rf'(<link name="{link_name}">.*?<collision>.*?<cylinder[^>]*length=")0\.035(")'
            urdf, n = re.subn(pattern, r"\g<1>0.004\g<2>", urdf, flags=re.DOTALL)
            assert n == 1, f"Failed narrow_4mm edit on {link_name}"
    elif variant == "sphere_50mm":
        for link_name in ["left_wheel_link", "right_wheel_link"]:
            pattern = rf'(<link name="{link_name}">.*?<collision>.*?<geometry>\s*)<cylinder[^>]*/>'
            urdf, n = re.subn(pattern, r'\g<1><sphere radius="0.05"/>', urdf, flags=re.DOTALL)
            assert n == 1, f"Failed sphere_50mm edit on {link_name}"
    elif variant == "prod_35mm_mu05":
        for link_name in ["left_wheel_link", "right_wheel_link"]:
            pattern = rf'(<gazebo reference="{link_name}">\s*<mu1>)1\.0(</mu1>\s*<mu2>)1\.0(</mu2>)'
            urdf, n = re.subn(pattern, r"\g<1>0.5\g<2>0.5\g<3>", urdf, flags=re.DOTALL)
            assert n == 1, f"Failed mu05 edit on {link_name}"

    contact_sensors = """
  <gazebo reference="left_wheel_link">
    <sensor name="left_wheel_contact" type="contact">
      <always_on>true</always_on>
      <update_rate>25</update_rate>
      <topic>/scratch/left_contact</topic>
      <contact><collision>left_wheel_link_collision</collision></contact>
    </sensor>
  </gazebo>
  <gazebo reference="right_wheel_link">
    <sensor name="right_wheel_contact" type="contact">
      <always_on>true</always_on>
      <update_rate>25</update_rate>
      <topic>/scratch/right_contact</topic>
      <contact><collision>right_wheel_link_collision</collision></contact>
    </sensor>
  </gazebo>
  <gazebo reference="caster_link">
    <sensor name="caster_contact" type="contact">
      <always_on>true</always_on>
      <update_rate>25</update_rate>
      <topic>/scratch/caster_contact</topic>
      <contact><collision>base_link_fixed_joint_lump__caster_link_collision</collision></contact>
    </sensor>
  </gazebo>
</robot>"""
    urdf = urdf.replace("</robot>", contact_sensors)
    urdf_path = scratch_dir / f"atlas_{variant}.urdf"
    urdf_path.write_text(urdf)
    return world_path, urdf_path


def find_atlas_pose_index(env) -> int:
    res = subprocess.run(
        ["gz", "topic", "-e", "-t", "/world/empty_warehouse/pose/info", "-n", "1"],
        env=env,
        capture_output=True,
        text=True,
        timeout=10,
    )
    names = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', res.stdout)
    return names.index("atlas")


def run_variant(variant: str, domain_id: int):
    scratch_dir = Path("/tmp/atlas_scratch")
    world_path, urdf_path = build_scratch_files(scratch_dir, variant)

    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ["GZ_PARTITION"] = f"atlas_scr_{variant}"
    env = os.environ.copy()

    gz_proc = subprocess.Popen(
        ["gz", "sim", "-r", "-s", "-v", "1", str(world_path)],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    bridge_proc = None
    try:
        # Wait for world clock
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            r = subprocess.run(
                ["gz", "topic", "-e", "-t", "/world/empty_warehouse/clock", "-n", "1"],
                env=env,
                capture_output=True,
                text=True,
                timeout=3,
            )
            if r.returncode == 0 and "sec:" in r.stdout:
                break
            time.sleep(0.2)

        sp = subprocess.run(
            [
                "ros2",
                "run",
                "ros_gz_sim",
                "create",
                "-world",
                "empty_warehouse",
                "-file",
                str(urdf_path),
                "-name",
                "atlas",
                "-x",
                "0",
                "-y",
                "0",
                "-z",
                "0",
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        )
        atlas_idx = find_atlas_pose_index(env)

        bridge_proc = subprocess.Popen(
            [
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                "/model/atlas/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "/model/atlas/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                "/world/empty_warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
                "/scratch/left_contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
                "/scratch/right_contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
                "/scratch/caster_contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
                "--ros-args",
                "-r",
                "/model/atlas/odometry:=/odom",
                "-r",
                "/model/atlas/joint_states:=/joint_states",
                "-r",
                "/world/empty_warehouse/pose/info:=/diag_gt_poses",
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )

        rclpy.init()
        node = rclpy.create_node(f"diag_scr_{variant}")
        pub = node.create_publisher(Twist, "/cmd_vel", 10)
        state = {
            "clock": None,
            "odom": None,
            "gt": None,
            "joints": None,
            "lc": None,
            "rc": None,
            "cc": None,
            "phase": "init_settle",
        }
        rows = []

        node.create_subscription(Clock, "/clock", lambda m: state.__setitem__("clock", m.clock.sec + m.clock.nanosec * 1e-9), 200)
        node.create_subscription(Odometry, "/odom", lambda m: state.__setitem__("odom", m), 50)
        node.create_subscription(PoseArray, "/diag_gt_poses", lambda m: state.__setitem__("gt", m), qos_profile_sensor_data)
        node.create_subscription(JointState, "/joint_states", lambda m: state.__setitem__("joints", m), qos_profile_sensor_data)
        node.create_subscription(Contacts, "/scratch/left_contact", lambda m: state.__setitem__("lc", m), qos_profile_sensor_data)
        node.create_subscription(Contacts, "/scratch/right_contact", lambda m: state.__setitem__("rc", m), qos_profile_sensor_data)
        node.create_subscription(Contacts, "/scratch/caster_contact", lambda m: state.__setitem__("cc", m), qos_profile_sensor_data)

        def extract_contact_y_and_fz(cmsg, gx, gy, gyaw):
            if cmsg is None or not cmsg.contacts:
                return [], 0.0
            ys = []
            fz = 0.0
            c_yaw = math.cos(gyaw)
            s_yaw = math.sin(gyaw)
            for c in cmsg.contacts:
                for p in c.positions:
                    dx = p.x - gx
                    dy = p.y - gy
                    loc_y = -s_yaw * dx + c_yaw * dy
                    ys.append(loc_y)
                for w in c.wrenches:
                    fz += abs(w.body_1_wrench.force.z) + abs(w.body_2_wrench.force.z)
                if c.wrenches:
                    # each JointWrench pair has body_1 and body_2 equal & opposite; take half of sum
                    pass
            # Use body_1_wrench magnitude summed across contact points
            fz = sum(abs(w.body_1_wrench.force.z) for c in cmsg.contacts for w in c.wrenches)
            return ys, fz

        def record():
            o, g, j = state["odom"], state["gt"], state["joints"]
            if o is None or g is None or j is None or len(g.poses) <= atlas_idx:
                return None
            gp = g.poses[atlas_idx]
            _, _, oyaw = quat_to_rpy(o.pose.pose.orientation)
            groll, gpitch, gyaw = quat_to_rpy(gp.orientation)
            jvel = list(j.velocity) if len(j.velocity) >= 2 else [0.0, 0.0]
            lys, lfz = extract_contact_y_and_fz(state["lc"], gp.position.x, gp.position.y, gyaw)
            rys, rfz = extract_contact_y_and_fz(state["rc"], gp.position.x, gp.position.y, gyaw)
            _, cfz = extract_contact_y_and_fz(state["cc"], gp.position.x, gp.position.y, gyaw)
            r = {
                "variant": variant,
                "sim_t": state["clock"] or 0.0,
                "phase": state["phase"],
                "odom_x": o.pose.pose.position.x,
                "odom_y": o.pose.pose.position.y,
                "odom_yaw": oyaw,
                "odom_v": o.twist.twist.linear.x,
                "odom_w": o.twist.twist.angular.z,
                "gt_x": gp.position.x,
                "gt_y": gp.position.y,
                "gt_yaw": gyaw,
                "gt_pitch": gpitch,
                "gt_roll": groll,
                "jvel_l": jvel[0],
                "jvel_r": jvel[1],
                "l_npts": len(lys),
                "l_y_mean": sum(lys) / len(lys) if lys else float("nan"),
                "l_y_min": min(lys) if lys else float("nan"),
                "l_y_max": max(lys) if lys else float("nan"),
                "r_npts": len(rys),
                "r_y_mean": sum(rys) / len(rys) if rys else float("nan"),
                "r_y_min": min(rys) if rys else float("nan"),
                "r_y_max": max(rys) if rys else float("nan"),
                "l_fz": lfz,
                "r_fz": rfz,
                "caster_fz": cfz,
            }
            rows.append(r)
            return r

        t_wait = time.monotonic() + 20.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.02)
            if (
                all(state[k] is not None for k in ["clock", "odom", "gt", "joints", "lc", "rc", "cc"])
                and pub.get_subscription_count() >= 1
            ):
                break

        def run_phase(name: str, v: float, w: float, dur: float):
            state["phase"] = name
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
            t0 = state["clock"]
            next_p = t0
            last_ot = -1.0
            deadline = time.monotonic() + max(20.0, dur * 4.0)
            while state["clock"] - t0 < dur and time.monotonic() < deadline:
                if state["clock"] >= next_p:
                    pub.publish(msg)
                    next_p += 0.05
                rclpy.spin_once(node, timeout_sec=0.005)
                if state["odom"] is not None:
                    ot = stamp_sec(state["odom"].header.stamp)
                    if ot != last_ot:
                        record()
                        last_ot = ot

        def settle(name: str, min_s: float = 1.2):
            state["phase"] = name
            msg = Twist()
            t0 = state["clock"]
            next_p = t0
            last_ot = -1.0
            settled = None
            deadline = time.monotonic() + 20.0
            while time.monotonic() < deadline:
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
                            at_rest = abs(r["odom_v"]) < 1e-5 and abs(r["odom_w"]) < 1e-5 and abs(r["jvel_l"]) < 1e-4 and abs(r["jvel_r"]) < 1e-4
                            settled = state["clock"] if (at_rest and settled is None) else (settled if at_rest else None)
                            if settled is not None and (state["clock"] - t0) >= min_s and (state["clock"] - settled) >= 0.4:
                                break

        settle("init_settle", 1.5)

        if variant == "prod_35mm":
            seq = [
                ("spin_y0_ccw", 0.0, 0.5, 4.0),
                ("spin_y0_cw", 0.0, -0.5, 4.0),
                ("turn_to_014", 0.0, 0.5, 0.28),
                ("rev_at_014", -0.15, 0.0, 1.5),
                ("spin_014_ccw", 0.0, 0.5, 4.0),
                ("spin_014_cw", 0.0, -0.5, 4.0),
                ("turn_to_45", 0.0, 0.5, 1.29),
                ("fwd_at_45", 0.15, 0.0, 1.5),
                ("spin_45_ccw", 0.0, 0.5, 4.0),
                ("spin_45_cw", 0.0, -0.5, 4.0),
            ]
        elif variant == "narrow_4mm":
            seq = [
                ("ccw_360", 0.0, 0.5, 2.0 * math.pi / 0.5),
                ("cw_360", 0.0, -0.5, 2.0 * math.pi / 0.5),
                ("turn_to_014", 0.0, 0.5, 0.28),
                ("rev_at_014", -0.15, 0.0, 1.5),
                ("spin_014_ccw", 0.0, 0.5, 4.0),
                ("spin_014_cw", 0.0, -0.5, 4.0),
                ("straight_2m", 0.25, 0.0, 8.0),
                ("comb_025_p08", 0.25, 0.8, 4.0),
                ("comb_025_m08", 0.25, -0.8, 4.0),
            ]
        elif variant == "sphere_50mm":
            seq = [
                ("ccw_360", 0.0, 0.5, 2.0 * math.pi / 0.5),
                ("cw_360", 0.0, -0.5, 2.0 * math.pi / 0.5),
                ("turn_to_014", 0.0, 0.5, 0.28),
                ("rev_at_014", -0.15, 0.0, 1.5),
                ("spin_014_ccw", 0.0, 0.5, 4.0),
                ("spin_014_cw", 0.0, -0.5, 4.0),
                ("comb_025_p08", 0.25, 0.8, 4.0),
                ("comb_025_m08", 0.25, -0.8, 4.0),
            ]
        else:  # prod_35mm_mu05
            seq = [
                ("spin_y0_ccw", 0.0, 0.5, 4.0),
                ("spin_y0_cw", 0.0, -0.5, 4.0),
                ("turn_to_014", 0.0, 0.5, 0.28),
                ("rev_at_014", -0.15, 0.0, 1.5),
                ("spin_014_ccw", 0.0, 0.5, 4.0),
                ("spin_014_cw", 0.0, -0.5, 4.0),
                ("comb_025_p08", 0.25, 0.8, 4.0),
            ]

        summary = []
        for name, v, w, dur in seq:
            i0 = len(rows) - 1
            run_phase(name, v, w, dur)
            settle(f"{name}_stop", 1.2)
            i1 = len(rows) - 1
            seg = rows[i0 : i1 + 1]
            odyaw = sum(wrap_angle(seg[k]["odom_yaw"] - seg[k - 1]["odom_yaw"]) for k in range(1, len(seg)))
            gdyaw = sum(wrap_angle(seg[k]["gt_yaw"] - seg[k - 1]["gt_yaw"]) for k in range(1, len(seg)))
            odx = seg[-1]["odom_x"] - seg[0]["odom_x"]
            ody = seg[-1]["odom_y"] - seg[0]["odom_y"]
            gdx = seg[-1]["gt_x"] - seg[0]["gt_x"]
            gdy = seg[-1]["gt_y"] - seg[0]["gt_y"]
            odxy = math.hypot(odx, ody)
            gdxy = math.hypot(gdx, gdy)
            span = math.hypot(max(x["gt_x"] for x in seg) - min(x["gt_x"] for x in seg), max(x["gt_y"] for x in seg) - min(x["gt_y"] for x in seg))
            dyaw_pct = ((abs(odyaw) - abs(gdyaw)) / abs(gdyaw) * 100.0) if abs(gdyaw) > 0.1 else float("nan")
            eff_sep = 0.34 * (abs(odyaw) / abs(gdyaw)) if abs(gdyaw) > 0.1 else float("nan")

            # Contact stats during active move phase only
            move_seg = [x for x in seg if x["phase"] == name]
            ly_vals = [x["l_y_mean"] for x in move_seg if not math.isnan(x["l_y_mean"])]
            ry_vals = [x["r_y_mean"] for x in move_seg if not math.isnan(x["r_y_mean"])]
            ly_mean = sum(ly_vals) / len(ly_vals) if ly_vals else float("nan")
            ry_mean = sum(ry_vals) / len(ry_vals) if ry_vals else float("nan")
            meas_sep = ly_mean - ry_mean if (not math.isnan(ly_mean) and not math.isnan(ry_mean)) else float("nan")
            cfz_min = min(x["caster_fz"] for x in seg)
            cfz_mean = sum(x["caster_fz"] for x in seg) / len(seg)
            max_p_deg = max(abs(x["gt_pitch"]) for x in seg) * 180.0 / math.pi

            summary.append(
                {
                    "variant": variant,
                    "phase": name,
                    "cmd_v": v,
                    "cmd_w": w,
                    "odom_dxy_m": round(odxy, 5),
                    "gt_dxy_m": round(gdxy, 5),
                    "odom_dyaw_rad": round(odyaw, 5),
                    "gt_dyaw_rad": round(gdyaw, 5),
                    "dyaw_mag_pct": round(dyaw_pct, 4) if not math.isnan(dyaw_pct) else "nan",
                    "eff_sep_m": round(eff_sep, 5) if not math.isnan(eff_sep) else "nan",
                    "contact_y_L": round(ly_mean, 5) if not math.isnan(ly_mean) else "nan",
                    "contact_y_R": round(ry_mean, 5) if not math.isnan(ry_mean) else "nan",
                    "contact_sep_m": round(meas_sep, 5) if not math.isnan(meas_sep) else "nan",
                    "gt_xy_span_m": round(span, 5),
                    "caster_fz_min_N": round(cfz_min, 3),
                    "caster_fz_mean_N": round(cfz_mean, 3),
                    "max_pitch_deg": round(max_p_deg, 6),
                }
            )
            print(
                f"[{variant:14s}] {name:14s} o_dyaw={odyaw:+7.4f} g_dyaw={gdyaw:+7.4f} "
                f"dyaw%={dyaw_pct:+7.3f} eff_sep={eff_sep:7.4f} "
                f"c_yL={ly_mean:+7.4f} c_yR={ry_mean:+7.4f} c_sep={meas_sep:7.4f} "
                f"span={span:6.4f} casterFz={cfz_mean:5.2f}N"
            )

        node.destroy_node()
        rclpy.shutdown()
        return summary, rows
    finally:
        if bridge_proc is not None and bridge_proc.poll() is None:
            os.killpg(bridge_proc.pid, signal.SIGKILL)
            bridge_proc.wait(timeout=5)
        if gz_proc.poll() is None:
            os.killpg(gz_proc.pid, signal.SIGINT)
            try:
                gz_proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(gz_proc.pid, signal.SIGKILL)
                gz_proc.wait(timeout=5)
        time.sleep(0.5)
        if pgrep_sim():
            subprocess.run(["pkill", "-KILL", "-f", "gz sim|ruby .*gz|parameter_bridge|robot_state_publisher"], check=False)


def main():
    all_sum = []
    all_rows = []
    for idx, var in enumerate(["prod_35mm", "narrow_4mm", "sphere_50mm", "prod_35mm_mu05"], start=1):
        s, r = run_variant(var, 220 + idx)
        all_sum.extend(s)
        all_rows.extend(r)

    out_sum = Path("/home/yash_surve/amr_ws/docs/results/m2_scratch_wheel_physics_summary.csv")
    out_ts = Path("/home/yash_surve/amr_ws/docs/results/m2_scratch_wheel_physics_timeseries.csv")
    with out_sum.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(all_sum[0].keys()))
        w.writeheader()
        w.writerows(all_sum)
    with out_ts.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)
    print(f"Saved {out_sum} and {out_ts}")


if __name__ == "__main__":
    main()
