"""Supplement M6.4 suite with isolated, time-stamped obstacle and stop evidence."""
import os
import re
import sys
import gzip
import json
import math
import subprocess
import time
import signal
from pathlib import Path

from nav_msgs.msg import Path as NavPath
from geometry_msgs.msg import PolygonStamped
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python

import diag_m64_nav_validation as suite
from diag_m64_nav_validation import (
    ALIGN, EXCLUDED_SERVERS, MANAGED_NODES, RVIZ_CFG, STATUS_NAMES,
    XY_TOL_PASS, YAW_TOL_PASS, ActionClient, Buffer, Clock, DurabilityPolicy,
    GetState, LaserScan, NavigateToPose, OccupancyGrid, Odometry, PoseArray,
    PoseWithCovarianceStamped, QoSProfile, ReliabilityPolicy, TFMessage,
    TransformListener, Twist, footprint_clear_on_grid, grid_cost, make_pose_stamped,
    mem_used_pct, rclpy, remove_entity,
    q_yaw, stamp_sec, world_to_map, wrap, qos_profile_sensor_data,
)

ROOT = suite.OUT / 'm64_t6'
BOX = 'm64_blocker_box'


def pose(p):
    return [p.position.x, p.position.y, q_yaw(p.orientation)]


def owned():
    found = {}
    for path in Path('/proc').glob('[0-9]*'):
        try:
            if ('GZ_PARTITION=' + os.environ['GZ_PARTITION']).encode() in (
                    path / 'environ').read_bytes().split(b'\0'):
                found[path.name] = (path / 'cmdline').read_bytes()[:130].decode(errors='replace')
        except OSError:
            pass
    found.pop(str(os.getpid()), None)
    return found


class Recorder:
    def __init__(self, node, state, buffer, idx):
        self.state = state
        self.buf = buffer
        self.idx = idx
        self.previous = None
        self.box = False
        self.node = node
        self.vel = []
        for topic, typ in [
            ('/scan', LaserScan), ('/odom', Odometry), ('/amcl_pose', PoseWithCovarianceStamped),
            ('/plan', NavPath), ('/local_plan', NavPath),
            ('/global_costmap/costmap', OccupancyGrid), ('/local_costmap/costmap', OccupancyGrid),
            ('/cmd_vel_nav', Twist), ('/cmd_vel', Twist), ('/m64_ground_truth', PoseArray),
            ('/local_costmap/published_footprint', PolygonStamped),
            ('/global_costmap/published_footprint', PolygonStamped),
        ]:
            node.create_subscription(typ, topic, lambda m, k=topic: self.record(k, m),
                                     qos_profile_sensor_data)

    def emit(self, topic, data, stamp=None):
        trace.write(json.dumps([self.state['time'], self.state['phase'], topic,
                                stamp, data], separators=(',', ':')) + '\n')

    def record(self, topic, m):
        t = stamp_sec(m.header.stamp) if hasattr(m, 'header') else None
        if isinstance(m, Twist):
            data = [m.linear.x, m.angular.z]
        elif isinstance(m, PoseArray):
            if len(m.poses) <= self.idx:
                return
            p = pose(m.poses[self.idx])
            if self.previous:
                dt = t - self.previous[0]
                if dt <= 0 or dt < .025:
                    return
                x, y, a = self.previous[1]
                v = ((p[0]-x)*math.cos(a)+(p[1]-y)*math.sin(a))/dt
                w = wrap(p[2]-a)/dt
                self.vel.append((t, v, w))
            else:
                v = w = 0.
            self.previous = t, p
            data = [*p, v, w]
        elif isinstance(m, OccupancyGrid):
            data = [m.header.frame_id, m.info.width, m.info.height, m.info.resolution,
                    *pose(m.info.origin), list(m.data)]
        elif isinstance(m, NavPath):
            data = [m.header.frame_id, [pose(x.pose) for x in m.poses]]
        elif isinstance(m, Odometry):
            data = [*pose(m.pose.pose), m.twist.twist.linear.x, m.twist.twist.angular.z]
        elif isinstance(m, LaserScan):
            data = [m.header.frame_id, m.angle_min, m.angle_increment,
                    [round(r, 4) if math.isfinite(r) else None for r in m.ranges]]
        elif isinstance(m, PolygonStamped):
            data = [m.header.frame_id, [[p.x, p.y] for p in m.polygon.points]]
        else:
            data = [*pose(m.pose.pose), list(m.pose.covariance)]
        self.emit(topic, data, t)

    def snapshot(self):
        for frame, child in [('map','odom'), ('odom','base_link'), ('base_link','laser_link')]:
            try:
                tr = self.buf.lookup_transform(frame, child, suite.rclpy.time.Time())
                a = tr.transform.translation
                self.emit(frame+'>'+child, [a.x,a.y,a.z,q_yaw(tr.transform.rotation)],
                          stamp_sec(tr.header.stamp))
            except Exception as e:
                self.emit('tf_error',str(e))

    def obstacle(self, env):
        before = self.state['gt']
        ok, output = suite.spawn_box(env, BOX, .20, 1.35, .30, 1.10, .40, .60)
        assert ok, output
        self.box = True
        native = subprocess.run(['gz','topic','-e','-t','/world/warehouse/pose/info','-n','1'],
                                env=env,capture_output=True,text=True,timeout=5).stdout
        names = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"',native)
        assert names.index('atlas')==self.idx and BOX in names
        (DEST/'obstacle_pose.txt').write_text(native)
        self.emit('insert', [before, output])
        print('BOX',before,flush=True)

    def live(self):
        for name in ['controller_server','global_costmap/global_costmap','local_costmap/local_costmap']:
            cli = self.node.create_client(GetParameters, '/'+name+'/get_parameters')
            assert cli.wait_for_service(timeout_sec=4)
            req = GetParameters.Request()
            req.names = (['FollowPath.critics','FollowPath.ObstacleFootprint.scale',
                          'FollowPath.BaseObstacle.scale','FollowPath.sim_time',
                          'FollowPath.linear_granularity','FollowPath.plugin'] if name=='controller_server'
                         else ['footprint','footprint_padding','plugins','global_frame',
                               'obstacle_layer.enabled','obstacle_layer.observation_sources',
                               'obstacle_layer.max_obstacle_height','obstacle_layer.min_obstacle_height',
                               'obstacle_layer.footprint_clearing_enabled'] +
                         ['obstacle_layer.scan.'+p for p in ['topic','sensor_frame','marking','clearing',
                            'max_obstacle_height','min_obstacle_height','obstacle_max_range',
                            'raytrace_max_range','inf_is_valid']])
            f=cli.call_async(req)
            suite.rclpy.spin_until_future_complete(self.node,f,timeout_sec=4)
            params=dict(zip(req.names, map(parameter_value_to_python,f.result().values)))
            print(name,params,flush=True)
            self.emit(name,params)
            self.node.destroy_client(cli)
        self.emit('topics',self.node.get_topic_names_and_types())
        self.snapshot()


def main():
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = os.environ.get("ATLAS_TEST_DOMAIN","186")
    env["GZ_PARTITION"] = f"atlas_m64_{os.getpid()}"
    os.environ["ROS_DOMAIN_ID"] = os.environ.get("ATLAS_TEST_DOMAIN","186")
    os.environ["GZ_PARTITION"]=env["GZ_PARTITION"]
    env.setdefault("DISPLAY", ":0")
    if Path("/run/user/1000").exists():
        env.setdefault("XDG_RUNTIME_DIR", "/run/user/1000")
    if Path("/mnt/wslg/runtime-dir/wayland-0").exists() or env.get("WAYLAND_DISPLAY"):
        env.setdefault("WAYLAND_DISPLAY", "wayland-0")

    log_dir = DEST
    log_dir.mkdir(parents=True, exist_ok=True)
    procs = []

    def start(name, cmd):
        f = (log_dir / f"{name}.log").open("w")
        p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        procs.append((name, p, f))
        return p

    def stop(name, p, sig=signal.SIGINT, wait_s=12.0):
        t0 = time.monotonic()
        used = "SIGINT"
        if p.poll() is None:
            os.killpg(p.pid, sig)
            try:
                rc = p.wait(timeout=wait_s)
            except subprocess.TimeoutExpired:
                used = "SIGTERM"
                os.killpg(p.pid, signal.SIGTERM)
                try:
                    rc = p.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    used = "SIGKILL"
                    os.killpg(p.pid, signal.SIGKILL)
                    rc = p.wait(timeout=5.0)
        else:
            rc = p.returncode
        return {"name": name, "rc": rc, "signal_needed": used, "wall_s": round(time.monotonic() - t0, 3)}

    node = None
    action_cli = None
    shutdowns = []
    ts_rows = []
    goal_results = []
    summary = {"alignment": ALIGN, "tests": []}

    try:
        # 1. Start headless Gazebo
        sim = start("simulation", [
            "ros2", "launch", "amr_simulation", "simulation.launch.py",
            "world:=warehouse", "gui:=false", "rviz:=false",
        ])
        t_end = time.monotonic() + 30.0
        while "Entity creation successful" not in (log_dir / "simulation.log").read_text(errors="replace"):
            assert time.monotonic() < t_end and sim.poll() is None, "spawn timeout"
            time.sleep(0.25)

        # 2. Start isolated ground-truth bridge + localization
        start("ground_truth", [
            "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
            "/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
            "--ros-args", "-r", "__node:=m64_ground_truth",
            "-r", "/world/warehouse/pose/info:=/m64_ground_truth",
        ])
        start("localization", ["ros2", "launch", "amr_navigation", "localization.launch.py"])

        native = subprocess.run(
            ["gz", "topic", "-e", "-t", "/world/warehouse/pose/info", "-n", "1"],
            env=env, capture_output=True, text=True, timeout=10,
        ).stdout
        atlas_idx = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', native).index("atlas")

        rclpy.init()
        node = rclpy.create_node("m64_validator")
        state = {
            "time": None, "clock_msg": None, "odom": None, "gt": None,
            "amcl": None, "min_scan": None, "map": None, "global_cm": None,
            "local_cm": None, "cmd_vel": (0.0, 0.0), "phase": "startup",
        }
        edges = {}
        last_ts_wall = [0.0]

        def on_clock(m):
            state["time"] = stamp_sec(m.clock)
            state["clock_msg"] = m.clock

        def on_gt(m):
            p = m.poses[atlas_idx]
            state["gt"] = (stamp_sec(m.header.stamp), float(p.position.x), float(p.position.y), q_yaw(p.orientation))
            now_w = time.monotonic()
            if now_w - last_ts_wall[0] >= 0.25 and state["time"] is not None:
                last_ts_wall[0] = now_w
                gx_m, gy_m, gyaw_m = world_to_map(p.position.x, p.position.y, q_yaw(p.orientation))
                ax, ay, ayaw = state["amcl"] if state["amcl"] else (float("nan"), float("nan"), float("nan"))
                vx, wz = state["cmd_vel"]
                ts_rows.append({
                    "sim_s": round(state["time"], 4),
                    "phase": state["phase"],
                    "gt_map_x": round(gx_m, 5), "gt_map_y": round(gy_m, 5), "gt_map_yaw": round(gyaw_m, 5),
                    "amcl_x": round(ax, 5) if not math.isnan(ax) else "",
                    "amcl_y": round(ay, 5) if not math.isnan(ay) else "",
                    "amcl_yaw": round(ayaw, 5) if not math.isnan(ayaw) else "",
                    "cmd_vx": round(vx, 4), "cmd_wz": round(wz, 4),
                    "min_scan_m": round(state["min_scan"], 4) if state["min_scan"] is not None else "",
                })

        def on_scan(m):
            valid = [r for r in m.ranges if math.isfinite(r) and r >= m.range_min]
            state["min_scan"] = min(valid) if valid else float("inf")

        def on_pose(m):
            p = m.pose.pose
            state["amcl"] = (float(p.position.x), float(p.position.y), q_yaw(p.orientation))

        qos_tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Clock, "/clock", on_clock, 20)
        node.create_subscription(PoseArray, "/m64_ground_truth", on_gt, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", lambda m: state.update(odom=m), qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_pose, qos_tl)
        node.create_subscription(Twist, "/cmd_vel", lambda m: state.update(cmd_vel=(m.linear.x, m.angular.z)), 20)
        node.create_subscription(OccupancyGrid, "/map", lambda m: state.update(map=m), qos_tl)
        node.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: state.update(global_cm=m), qos_tl)
        node.create_subscription(OccupancyGrid, "/local_costmap/costmap", lambda m: state.update(local_cm=m), qos_tl)
        node.create_subscription(TFMessage, "/tf", lambda m: [edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id) for t in m.transforms], 100)
        node.create_subscription(TFMessage, "/tf_static", lambda m: [edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id) for t in m.transforms], qos_tl)
        pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        tf_buf = Buffer()
        TransformListener(tf_buf, node)

        rec = Recorder(node,state,tf_buf,atlas_idx)
        # Wait for clock, GT, map, and AMCL subscriber
        t_wait = time.monotonic() + 25.0
        while not (state["clock_msg"] and state["gt"] and state["map"] and pub_init.get_subscription_count() >= 1):
            assert time.monotonic() < t_wait, "AMCL readiness timeout"
            rclpy.spin_once(node, timeout_sec=0.05)

        # Publish /initialpose at verified spawn transformed into map frame
        _, gx0, gy0, gyaw0 = state["gt"]
        mx0, my0, myaw0 = world_to_map(gx0, gy0, gyaw0)
        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = "map"
        init_msg.header.stamp = state["clock_msg"]
        init_msg.pose.pose.position.x = mx0
        init_msg.pose.pose.position.y = my0
        init_msg.pose.pose.orientation.z = math.sin(myaw0 / 2.0)
        init_msg.pose.pose.orientation.w = math.cos(myaw0 / 2.0)
        init_msg.pose.covariance[0] = 0.25
        init_msg.pose.covariance[7] = 0.25
        init_msg.pose.covariance[35] = 0.0685389
        pub_init.publish(init_msg)

        t_tf = time.monotonic() + 10.0
        while time.monotonic() < t_tf and not tf_buf.can_transform("map", "base_link", rclpy.time.Time()):
            rclpy.spin_once(node, timeout_sec=0.05)

        # 3. Start standalone Nav2 navigation
        start("navigation", ["ros2", "launch", "amr_navigation", "navigation.launch.py"])
        action_cli = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        assert action_cli.wait_for_server(timeout_sec=35.0), "NavigateToPose server timeout"

        # Verify all 7 lifecycle states active [3]
        lc_states = {}
        t_lc = time.monotonic() + 25.0
        while time.monotonic() < t_lc:
            ok = True
            for nm in MANAGED_NODES:
                cli = node.create_client(GetState, f"/{nm}/get_state")
                if cli.wait_for_service(timeout_sec=1.0):
                    fut = cli.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
                    lc_states[nm] = f"{fut.result().current_state.label} [{fut.result().current_state.id}]" if fut.done() and fut.result() else "timeout"
                else:
                    lc_states[nm] = "unavailable"
                node.destroy_client(cli)
                if "active [3]" not in lc_states[nm]:
                    ok = False
            if ok:
                break
            time.sleep(0.4)

        # Wait for costmaps
        t_cm = time.monotonic() + 15.0
        while time.monotonic() < t_cm and not (state["global_cm"] and state["local_cm"] and tf_buf.can_transform("map", "laser_link", rclpy.time.Time())):
            rclpy.spin_once(node, timeout_sec=0.05)

        # Pre-test graph check
        nodes = sorted(node.get_node_names())
        cmd_vel_pubs = [{"node": x.node_name, "type": x.topic_type} for x in node.get_publishers_info_by_topic("/cmd_vel")]
        scan_pubs = [(x.node_name, str(x.qos_profile.reliability)) for x in node.get_publishers_info_by_topic("/scan")]
        scan_subs = [(x.node_name, str(x.qos_profile.reliability)) for x in node.get_subscriptions_info_by_topic("/scan")]
        summary["preflight"] = {
            "lifecycle_states": lc_states,
            "all_7_active": all("active [3]" in v for v in lc_states.values()) and len(lc_states) == 7,
            "duplicate_nodes": sorted(n for n in set(nodes) if nodes.count(n) > 1),
            "excluded_servers_present": [e for e in EXCLUDED_SERVERS if any(e in n for n in nodes)],
            "navigate_to_pose_ready": True,
            "cmd_vel_publishers": cmd_vel_pubs,
            "cmd_vel_nav_subscribers": sorted(x.node_name for x in node.get_subscriptions_info_by_topic("/cmd_vel_nav")),
            "scan_publishers": scan_pubs,
            "scan_subscribers": scan_subs,
            "global_costmap_size": [state["global_cm"].info.width, state["global_cm"].info.height] if state["global_cm"] else None,
            "local_costmap_size": [state["local_cm"].info.width, state["local_cm"].info.height] if state["local_cm"] else None,
            "tf_parents": {k: sorted(v) for k, v in edges.items()},
            "map_laser_tf_ok": bool(tf_buf.can_transform("map", "laser_link", rclpy.time.Time())),
        }

        rec.live()
        assert summary['preflight']['all_7_active'] and summary['preflight']['map_laser_tf_ok']
        assert [x['node'] for x in cmd_vel_pubs]==['velocity_smoother']
        print('ready', summary['preflight'],flush=True)
        if MODE.startswith('rviz'):
            rv = start('rviz', ['rviz2','-d', RVIZ_CFG,'--ros-args','-p','use_sim_time:=true'])
            until = time.monotonic()+8
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.05)
            print('RViz active',rv.poll(),flush=True)
            summary['alive_before_sigint'] = rv.poll() is None
            summary['rviz']=stop('rviz',rv,wait_s=10.)
            procs.pop()[2].close()
            print(summary['rviz'],flush=True)
            return

        probe=rec
        # Helper to run one NavigateToPose goal
        def run_goal(test_name, gx_goal, gy_goal, gyaw_goal, max_sim_s=90.0, max_wall_s=180.0, cancel_after_dist=None, expect_status="SUCCEEDED"):
            state["phase"] = test_name
            probe.emit('goal',[gx_goal,gy_goal,gyaw_goal])
            probe.snapshot()
            saved_cost = grid_cost(state["map"], gx_goal, gy_goal)
            cm_cost = grid_cost(state["global_cm"], gx_goal, gy_goal)
            fp_ok, fp_max = footprint_clear_on_grid(state["global_cm"], gx_goal, gy_goal, gyaw_goal)

            goal = NavigateToPose.Goal()
            goal.pose = make_pose_stamped("map", state["clock_msg"], gx_goal, gy_goal, gyaw_goal)

            fb_state = {"recoveries": 0, "dist_rem": None}
            def on_fb(fb_msg):
                probe.emit('feedback',[fb_msg.feedback.distance_remaining,fb_msg.feedback.number_of_recoveries,pose(fb_msg.feedback.current_pose.pose)])
                fb_state["recoveries"] = int(fb_msg.feedback.number_of_recoveries)
                fb_state["dist_rem"] = float(fb_msg.feedback.distance_remaining)

            _, px0, py0, _ = state["gt"]
            t0_sim = state["time"]
            t0_wall = time.monotonic()
            dist_travelled = 0.0
            last_xy = (px0, py0)
            max_vx, max_wz = 0.0, 0.0
            min_scan_m = float("inf")
            mem_peak = mem_used_pct()
            canceled = False

            send_fut = action_cli.send_goal_async(goal, feedback_callback=on_fb)
            rclpy.spin_until_future_complete(node, send_fut, timeout_sec=10.0)
            gh = send_fut.result() if send_fut.done() else None
            if gh is None or not gh.accepted:
                return {
                    "test": test_name, "goal": [gx_goal, gy_goal, gyaw_goal],
                    "saved_map_cost": saved_cost, "global_cm_cost": cm_cost,
                    "footprint_clear": fp_ok, "footprint_max_cost": fp_max,
                    "status": "REJECTED", "expected": expect_status,
                }

            res_fut = gh.get_result_async()
            cancel_fut = None
            last_tf = -1
            while not res_fut.done():
                rclpy.spin_once(node, timeout_sec=0.05)
                _, cx, cy, _ = state["gt"]
                if state["time"]-last_tf >= .1:
                    probe.snapshot()
                    last_tf=state["time"]
                if test_name.startswith("T6") and MODE.startswith("dynamic") and not probe.box and state['time']-t0_sim>3. and -.38<cy<.45 and abs(cx)<1.85:
                    probe.obstacle(env)
                dist_travelled += math.hypot(cx - last_xy[0], cy - last_xy[1])
                last_xy = (cx, cy)
                vx, wz = state["cmd_vel"]
                max_vx = max(max_vx, abs(vx))
                max_wz = max(max_wz, abs(wz))
                if state["min_scan"] is not None:
                    min_scan_m = min(min_scan_m, state["min_scan"])
                mem_peak = max(mem_peak, mem_used_pct())

                if cancel_after_dist is not None and not canceled and dist_travelled >= cancel_after_dist:
                    cancel_fut = gh.cancel_goal_async()
                    canceled = True
                if (state["time"] - t0_sim > max_sim_s) or (time.monotonic() - t0_wall > max_wall_s):
                    if not canceled:
                        cancel_fut = gh.cancel_goal_async()
                        canceled = True
                    break

            if not res_fut.done():
                rclpy.spin_until_future_complete(node, res_fut, timeout_sec=10.0)
            status_code = res_fut.result().status if res_fut.done() and res_fut.result() else 0
            status_name = STATUS_NAMES.get(status_code, str(status_code))
            sim_dt = state["time"] - t0_sim
            wall_dt = time.monotonic() - t0_wall

            # Independent stopping check (1.5 s wall)
            t_stop = time.monotonic() + 1.5
            while time.monotonic() < t_stop:
                rclpy.spin_once(node, timeout_sec=0.05)
            odom_vx = state["odom"].twist.twist.linear.x if state["odom"] else 0.0
            odom_wz = state["odom"].twist.twist.angular.z if state["odom"] else 0.0
            stopped = abs(odom_vx) < 0.015 and abs(odom_wz) < 0.015

            _, gxf, gyf, gyawf = state["gt"]
            gt_mx, gt_my, gt_myaw = world_to_map(gxf, gyf, gyawf)
            gt_xy_err = math.hypot(gt_mx - gx_goal, gt_my - gy_goal)
            gt_yaw_err = abs(wrap(gt_myaw - gyaw_goal))
            ax, ay, ayaw = state["amcl"] if state["amcl"] else (gt_mx, gt_my, gt_myaw)
            amcl_xy_err = math.hypot(ax - gx_goal, ay - gy_goal)
            amcl_yaw_err = abs(wrap(ayaw - gyaw_goal))

            if expect_status == "SUCCEEDED":
                passed = (status_name == "SUCCEEDED" and gt_xy_err <= XY_TOL_PASS and gt_yaw_err <= YAW_TOL_PASS and stopped)
            elif expect_status == "ABORTED":
                passed = (status_name in ("ABORTED", "REJECTED") and stopped)
            elif expect_status == "CANCELED":
                passed = (status_name == "CANCELED" and stopped)
            else:
                passed = (status_name == expect_status)

            rec = {
                "test": test_name,
                "goal_x": gx_goal, "goal_y": gy_goal, "goal_yaw": gyaw_goal,
                "saved_map_cost": saved_cost, "global_cm_cost": cm_cost,
                "footprint_clear": fp_ok, "footprint_max_cost": fp_max,
                "status": status_name, "expected": expect_status, "passed": passed,
                "recoveries": fb_state["recoveries"],
                "sim_s": round(sim_dt, 3), "wall_s": round(wall_dt, 3),
                "rtf": round(sim_dt / max(wall_dt, 1e-6), 4),
                "dist_travelled_m": round(dist_travelled, 4),
                "gt_xy_err_m": round(gt_xy_err, 4), "gt_yaw_err_rad": round(gt_yaw_err, 4),
                "amcl_xy_err_m": round(amcl_xy_err, 4), "amcl_yaw_err_rad": round(amcl_yaw_err, 4),
                "max_cmd_vx": round(max_vx, 4), "max_cmd_wz": round(max_wz, 4),
                "min_scan_m": round(min_scan_m, 4) if math.isfinite(min_scan_m) else None,
                "stop_odom_vx": round(odom_vx, 5), "stop_odom_wz": round(odom_wz, 5),
                "stopped_ok": stopped, "mem_peak_pct": mem_peak,
            }
            recent=[(abs(v),abs(w)) for t,v,w in probe.vel if t>=state["gt"][0]-.4]
            rec['gt_peak_stop_v']=max(v for v,w in recent)
            rec['gt_peak_stop_w']=max(w for v,w in recent)
            rec['stopped_ok']=bool(stopped and len(recent)>3 and max(max(s) for s in recent)<.015)
            rec['passed']=bool(passed and rec['stopped_ok'])
            probe.emit("terminal",rec)
            goal_results.append(rec)
            summary["tests"].append(rec)
            print(f"[{test_name}] status={status_name} passed={rec['passed']} gt_xy={gt_xy_err:.3f}m gt_yaw={gt_yaw_err:.3f}rad rec={fb_state['recoveries']} min_scan={rec['min_scan_m']} rtf={rec['rtf']}", flush=True)
            return rec

        if MODE.startswith(('suite','baseline')):
            # Execute M6.4 / M6.5 test suite
            run_goal("T1_short_straight", 1.20, 0.00, 0.00, max_sim_s=45.0, expect_status="SUCCEEDED")
            run_goal("T2_heading_change", 1.20, 0.00, 1.57, max_sim_s=30.0, expect_status="SUCCEEDED")
            run_goal("T3_sequential_G1", 2.80, 0.00, 0.00, max_sim_s=45.0, expect_status="SUCCEEDED")
            run_goal("T4_sequential_G2", 0.20, 2.30, 3.14, max_sim_s=75.0, expect_status="SUCCEEDED")
            run_goal("T5_sequential_G3", -1.00, -2.30, 0.00, max_sim_s=95.0, expect_status="SUCCEEDED")

        elif not MODE.endswith('_spawn'):
            setup = run_goal('G3_setup', -1., -2.30, 0., max_sim_s=80.)
            if not setup.get('passed'):
                raise RuntimeError('G3 setup failed, invalid start for T6')
        if not MODE.startswith(('control','dynamic')):
            probe.obstacle(env)
            t_obs=time.monotonic()+3
            while time.monotonic()<t_obs:
                rclpy.spin_once(node,timeout_sec=.05)
        run_goal("T6_obstacle_replan", .20,2.30,3.14,max_sim_s=95.,max_wall_s=165.)
        if MODE.startswith('dynamic') and not probe.box:
            raise RuntimeError('Dynamic insertion condition was never reached')
        if probe.box:
            summary["removed"]=remove_entity(env,BOX)
        if MODE.startswith('suite'):
            # T7: Deeply obstructed goal (inside shelf_south)
            run_goal("T7_obstructed_goal", -0.20, -1.35, 0.00, max_sim_s=45.0, expect_status="ABORTED")

            # T8: Active goal cancellation (send far goal, cancel after moving >0.45 m)
            run_goal("T8_cancel_active", 2.80, 0.00, 0.00, max_sim_s=45.0, cancel_after_dist=0.45, expect_status="CANCELED")


    finally:

        if node is not None and rclpy.ok():
            zero=node.create_publisher(Twist,'/cmd_vel',10)
            until=time.monotonic()+1.
            while time.monotonic()<until:
                zero.publish(Twist())
                rclpy.spin_once(node,timeout_sec=.02)
        if action_cli is not None:
            action_cli.destroy()
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        for name, p, f in reversed(procs):
            shutdowns.append(stop(name, p))
            f.close()
        time.sleep(0.5)
        trace.close()
        summary['shutdown']=shutdowns
        summary['survivors']=owned()
        print('shutdown',shutdowns,summary['survivors'],flush=True)
        (DEST/'summary.json').write_text(json.dumps(summary,indent=2))


if __name__ == '__main__':
    if len(sys.argv) != 2 or not re.fullmatch(
            r'(suite|baseline|control|static|dynamic|rviz)(_[A-Za-z0-9]+)*', sys.argv[1]):
        sys.exit("Supply a fresh run label, e.g. suite_retry or dynamic_retry_spawn")
    MODE = sys.argv[1]
    DEST = ROOT / MODE
    DEST.mkdir(parents=True, exist_ok=False)
    trace = gzip.open(DEST / 'events.jsonl.gz', 'wt', compresslevel=2)
    main()
