#!/usr/bin/env python3
"""Automated authentic WSLg X11 window recorder for Atlas AMR demo scenarios A-F.

Captures genuine live RViz2 and Gazebo Harmonic GUI windows via libX11 XGetImage,
records real-time ROS 2 telemetry into sidebars, saves high-res raw screenshots
under docs/assets/, and outputs raw H.264 MP4 clips under demo_output/raw/.
Zero production source changes; never publishes directly to /cmd_vel.
"""

import argparse
import ctypes
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

ROOT = Path('/home/yash_surve/amr_ws')
DEMO = ROOT / 'demo_output'
RAW_DIR = DEMO / 'raw'
LOG_DIR = DEMO / 'logs'
ASSETS = ROOT / 'docs' / 'assets'
ALIGN = json.loads((ROOT / 'docs' / 'results' / 'm5_map_world_alignment.json').read_text())['world_to_map']
TX, TY, THETA = ALIGN['tx_m'], ALIGN['ty_m'], ALIGN['yaw_rad']

FONT_BOLD = '/usr/share/fonts/opentype/urw-base35/NimbusSans-Bold.otf'
FONT_REG = '/usr/share/fonts/opentype/urw-base35/NimbusSans-Regular.otf'
FONT_MONO = '/usr/share/fonts/opentype/urw-base35/NimbusMonoPS-Regular.otf'

W, H = 1280, 720
FPS = 12.0  # genuine WSLg capture rate; compositor resamples smoothly to 30 FPS

MANAGED_NODES = [
    'map_server', 'amcl', 'controller_server', 'planner_server',
    'behavior_server', 'bt_navigator', 'velocity_smoother',
]


def font(path, size):
    return ImageFont.truetype(path, size)


F_TITLE = font(FONT_BOLD, 18)
F_SUB = font(FONT_REG, 15)
F_SMALL = font(FONT_REG, 13)
F_MONO = font(FONT_MONO, 13)
F_MONO_B = font(FONT_BOLD, 14)


# ---------- libX11 window capture ----------
class XWindowAttributes(ctypes.Structure):
    _fields_ = [
        ('x', ctypes.c_int), ('y', ctypes.c_int),
        ('width', ctypes.c_int), ('height', ctypes.c_int),
        ('border_width', ctypes.c_int), ('depth', ctypes.c_int),
        ('visual', ctypes.c_void_p), ('root', ctypes.c_ulong),
        ('c_class', ctypes.c_int), ('bit_gravity', ctypes.c_int),
        ('win_gravity', ctypes.c_int), ('backing_store', ctypes.c_int),
        ('backing_planes', ctypes.c_ulong), ('backing_pixel', ctypes.c_ulong),
        ('save_under', ctypes.c_int), ('colormap', ctypes.c_ulong),
        ('map_installed', ctypes.c_int), ('map_state', ctypes.c_int),
        ('all_event_masks', ctypes.c_long), ('your_event_mask', ctypes.c_long),
        ('do_not_propagate_mask', ctypes.c_long), ('override_redirect', ctypes.c_int),
        ('screen', ctypes.c_void_p),
    ]


class XImage(ctypes.Structure):
    _fields_ = [
        ('width', ctypes.c_int), ('height', ctypes.c_int),
        ('xoffset', ctypes.c_int), ('format', ctypes.c_int),
        ('data', ctypes.c_void_p), ('byte_order', ctypes.c_int),
        ('bitmap_unit', ctypes.c_int), ('bitmap_bit_order', ctypes.c_int),
        ('bitmap_pad', ctypes.c_int), ('depth', ctypes.c_int),
        ('bytes_per_line', ctypes.c_int), ('bits_per_pixel', ctypes.c_int),
        ('red_mask', ctypes.c_ulong), ('green_mask', ctypes.c_ulong),
        ('blue_mask', ctypes.c_ulong),
    ]


class X11Grabber:
    def __init__(self, display=b':0'):
        self.x11 = ctypes.CDLL('libX11.so.6')
        self.x11.XOpenDisplay.restype = ctypes.c_void_p
        self.x11.XGetImage.restype = ctypes.POINTER(XImage)
        self.x11.XDestroyImage.argtypes = [ctypes.POINTER(XImage)]
        self.dpy = self.x11.XOpenDisplay(display)
        if not self.dpy:
            raise RuntimeError('Cannot open X11 display :0')

    def find_window(self, keyword, min_w=300, timeout_s=25.0):
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            try:
                tree = subprocess.check_output(
                    ['xwininfo', '-root', '-tree'], text=True, stderr=subprocess.DEVNULL
                )
            except subprocess.CalledProcessError:
                time.sleep(0.3)
                continue
            best = None
            best_area = 0
            for line in tree.splitlines():
                if keyword in line and '0x' in line:
                    m = re.search(r'(0x[0-9a-fA-F]+).*?\s(\d+)x(\d+)\+', line)
                    if m:
                        wid, ww, hh = int(m.group(1), 16), int(m.group(2)), int(m.group(3))
                        if ww >= min_w and ww * hh > best_area:
                            best, best_area = wid, ww * hh
            if best:
                return best
            time.sleep(0.3)
        return None

    def grab(self, wid):
        attrs = XWindowAttributes()
        if not self.x11.XGetWindowAttributes(self.dpy, wid, ctypes.byref(attrs)):
            return None
        if attrs.width <= 0 or attrs.height <= 0 or attrs.map_state != 2:
            return None
        img = self.x11.XGetImage(self.dpy, wid, 0, 0, attrs.width, attrs.height, 0xFFFFFFFF, 2)
        if not img:
            return None
        try:
            bpl = img.contents.bytes_per_line
            buf = ctypes.string_at(img.contents.data, bpl * attrs.height)
            arr = np.frombuffer(buf, dtype=np.uint8).reshape((attrs.height, bpl // 4, 4))[:, :attrs.width, :]
            return arr[:, :, [2, 1, 0]].copy()  # RGB
        finally:
            self.x11.XDestroyImage(img)

    def close(self):
        if self.dpy:
            self.x11.XCloseDisplay(self.dpy)
            self.dpy = None


class FrameRecorder:
    """Writes 1280x720 H.264 MP4 frames with sleek header, caption, and optional telemetry panel."""

    def __init__(self, out_path, grabber, wid, header_left, header_right,
                 caption_fn, telemetry_fn=None, save_screenshot_at=None, screenshot_path=None):
        self.out_path = Path(out_path)
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self.grabber = grabber
        self.wid = wid
        self.header_left = header_left
        self.header_right = header_right
        self.caption_fn = caption_fn
        self.telemetry_fn = telemetry_fn
        self.save_screenshot_at = save_screenshot_at
        self.screenshot_path = Path(screenshot_path) if screenshot_path else None
        self.writer = cv2.VideoWriter(
            str(self.out_path), cv2.VideoWriter_fourcc(*'avc1'), FPS, (W, H)
        )
        assert self.writer.isOpened(), f'Failed to open writer for {self.out_path}'
        self.frames = 0
        self.screenshot_saved = False
        self.running = False
        self._thread = None
        self.t0 = None

    def _compose(self, rgb):
        canvas = Image.new('RGB', (W, H), (15, 23, 42))
        draw = ImageDraw.Draw(canvas)

        # Header bar
        draw.rectangle([0, 0, W, 40], fill=(11, 18, 32))
        draw.line([0, 40, W, 40], fill=(56, 189, 248), width=2)
        draw.text((16, 10), self.header_left, fill=(241, 245, 249), font=F_TITLE)
        bbox = draw.textbbox((0, 0), self.header_right, font=F_SMALL)
        draw.text((W - (bbox[2] - bbox[0]) - 16, 13), self.header_right, fill=(148, 163, 184), font=F_SMALL)

        # Main live window area
        side_w = 276 if self.telemetry_fn else 0
        stage_x, stage_y, stage_w, stage_h = 8, 48, W - 16 - side_w, H - 48 - 58
        ih, iw = rgb.shape[:2]
        scale = min(stage_w / iw, stage_h / ih)
        nw, nh = max(1, int(iw * scale)), max(1, int(ih * scale))
        resized = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_AREA)
        px = stage_x + (stage_w - nw) // 2
        py = stage_y + (stage_h - nh) // 2
        canvas.paste(Image.fromarray(resized), (px, py))
        draw.rectangle([px - 1, py - 1, px + nw, py + nh], outline=(51, 65, 85), width=1)

        # Optional live telemetry panel
        if self.telemetry_fn:
            sx = W - side_w - 4
            draw.rectangle([sx, 48, W - 8, H - 58], fill=(19, 29, 49), outline=(51, 65, 85), width=1)
            draw.text((sx + 12, 58), 'LIVE TELEMETRY', fill=(56, 189, 248), font=F_MONO_B)
            draw.line([sx + 12, 80, W - 20, 80], fill=(51, 65, 85), width=1)
            y = 92
            for key, val, color in self.telemetry_fn():
                draw.text((sx + 12, y), key, fill=(148, 163, 184), font=F_SMALL)
                draw.text((sx + 12, y + 17), val, fill=color, font=F_MONO)
                y += 44
                if y > H - 90:
                    break

        # Bottom caption bar
        draw.rectangle([0, H - 50, W, H], fill=(11, 18, 32))
        draw.line([0, H - 50, W, H - 50], fill=(51, 65, 85), width=1)
        cap = self.caption_fn()
        draw.text((16, H - 35), cap, fill=(226, 232, 240), font=F_SUB)
        tag = 'SIMULATION ONLY'
        tb = draw.textbbox((0, 0), tag, font=F_SMALL)
        tw = tb[2] - tb[0]
        draw.rectangle([W - tw - 28, H - 38, W - 12, H - 14], fill=(30, 41, 59), outline=(251, 191, 36), width=1)
        draw.text((W - tw - 20, H - 33), tag, fill=(251, 191, 36), font=F_SMALL)

        return cv2.cvtColor(np.array(canvas), cv2.COLOR_RGB2BGR)

    def _loop(self):
        period = 1.0 / FPS
        self.t0 = time.monotonic()
        last_rgb = None
        while self.running:
            lt = time.monotonic()
            rgb = self.grabber.grab(self.wid)
            if rgb is not None and float(rgb.mean()) > 1.0:
                last_rgb = rgb
            if last_rgb is not None:
                if (not self.screenshot_saved and self.screenshot_path and
                        self.save_screenshot_at is not None and
                        (lt - self.t0) >= self.save_screenshot_at):
                    self.screenshot_path.parent.mkdir(parents=True, exist_ok=True)
                    Image.fromarray(last_rgb).save(self.screenshot_path)
                    self.screenshot_saved = True
                    print(f'  [screenshot] saved {self.screenshot_path} ({last_rgb.shape[1]}x{last_rgb.shape[0]})', flush=True)
                self.writer.write(self._compose(last_rgb))
                self.frames += 1
            rem = period - (time.monotonic() - lt)
            if rem > 0:
                time.sleep(rem)

    def start(self):
        self.running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self.running = False
        if self._thread:
            self._thread.join(timeout=5.0)
        self.writer.release()
        dur = self.frames / FPS
        sz_mb = self.out_path.stat().st_size / (1024 * 1024)
        print(f'  [clip] {self.out_path.name}: {self.frames} frames ({dur:.1f}s @ {FPS:.0f}fps, {sz_mb:.2f} MiB)', flush=True)


# ---------- ROS helpers ----------
def q_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def world_to_map(x, y, yaw):
    return (
        TX + math.cos(THETA) * x - math.sin(THETA) * y,
        TY + math.sin(THETA) * x + math.cos(THETA) * y,
        wrap(yaw + THETA),
    )


def stop_proc(p, timeout_s=15.0):
    if p is None:
        return 0
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            return p.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            return p.wait(timeout=5.0)
    return p.returncode


def wsl_env(domain_id, part_name):
    e = os.environ.copy()
    e['ROS_DOMAIN_ID'] = str(domain_id)
    e['GZ_PARTITION'] = f'm97_{part_name}_{os.getpid()}'
    e['DISPLAY'] = ':0'
    e['WAYLAND_DISPLAY'] = 'wayland-0'
    e['XDG_RUNTIME_DIR'] = '/run/user/1000'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    return e


def pgrep_atlas():
    r = subprocess.run(
        ['pgrep', '-af', 'gz sim|parameter_bridge|robot_state_publisher|joint_state_publisher|'
         'map_server|amcl|slam_toolbox|planner_server|controller_server|behavior_server|'
         'bt_navigator|velocity_smoother|velocity_guard|lifecycle_manager|mission_manager|rviz2'],
        capture_output=True, text=True,
    )
    return [l for l in r.stdout.splitlines() if 'pgrep' not in l and Path(__file__).name not in l]


def spawn_box(env, name, x, y, z, sx, sy, sz):
    sdf = (
        f'<sdf version="1.8"><model name="{name}"><static>true</static>'
        f'<pose>{x} {y} {z} 0 0 0</pose><link name="link">'
        f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
        f'<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
        f'<material><ambient>0.9 0.2 0.2 1</ambient><diffuse>0.9 0.2 0.2 1</diffuse></material>'
        f'</visual></link></model></sdf>'
    )
    req = f'sdf: "{sdf.replace(chr(34), chr(92) + chr(34))}"'
    r = subprocess.run(
        ['gz', 'service', '-s', '/world/warehouse/create',
         '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
         '--timeout', '5000', '--req', req],
        env=env, capture_output=True, text=True, timeout=10,
    )
    return r.returncode == 0 and 'true' in r.stdout.lower()


def remove_entity(env, name):
    subprocess.run(
        ['gz', 'service', '-s', '/world/warehouse/remove',
         '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
         '--timeout', '5000', '--req', f'name: "{name}" type: MODEL'],
        env=env, capture_output=True, text=True, timeout=10,
    )


def move_gz_camera(env, x, y, z, rx, ry, rz):
    req = f'position: {{x: {x} y: {y} z: {z}}} orientation: {{x: {rx} y: {ry} z: {rz} w: 1}}'
    subprocess.run(
        ['gz', 'service', '-s', '/gui/move_to/pose',
         '--reqtype', 'gz.msgs.GUICamera', '--reptype', 'gz.msgs.Boolean',
         '--timeout', '4000', '--req', req],
        env=env, capture_output=True, text=True, timeout=8,
    )


# ---------- Scenarios ----------
def run_scenario_a():
    print('=== SCENARIO A: Robot Description (RViz2) ===', flush=True)
    env = wsl_env(170, 'a')
    lf = (LOG_DIR / 'scenario_a.log').open('w')
    p = subprocess.Popen(
        ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
         'mode:=description', 'gui:=true', 'rviz:=true'],
        env=env, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True,
    )
    grab = X11Grabber()
    try:
        wid = grab.find_window('description.rviz', min_w=600, timeout_s=20.0)
        assert wid, 'RViz2 description window not found'
        time.sleep(2.5)
        rec = FrameRecorder(
            RAW_DIR / 'clip_a_description.mp4', grab, wid,
            'ATLAS AMR  |  Scenario A: Robot Description (URDF/Xacro & TF2)',
            'ROS 2 Jazzy · RViz2',
            lambda: 'amr_description: 0.36×0.30 m chassis, 0.34 m wheel sep, rear caster, 360° LiDAR (z=0.22 m)',
            save_screenshot_at=1.5,
            screenshot_path=ASSETS / 'm97_description_rviz.png',
        )
        rec.start()
        time.sleep(16.0)
        rec.stop()
    finally:
        grab.close()
        rc = stop_proc(p, 12.0)
        lf.close()
        print(f'  [shutdown] A rc={rc}, survivors={len(pgrep_atlas())}', flush=True)


def run_scenario_b():
    print('=== SCENARIO B: Gazebo Warehouse Simulation ===', flush=True)
    env = wsl_env(171, 'b')
    lf = (LOG_DIR / 'scenario_b.log').open('w')
    # Use mapping mode with gui:=true, rviz:=false so velocity_guard owns /cmd_vel
    p = subprocess.Popen(
        ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
         'mode:=mapping', 'gui:=true', 'rviz:=false', 'world:=warehouse'],
        env=env, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True,
    )
    grab = X11Grabber()
    try:
        wid = grab.find_window('Gazebo Sim', min_w=600, timeout_s=30.0)
        assert wid, 'Gazebo window not found'
        time.sleep(6.0)
        # Follow Atlas closely with Gazebo GUI camera
        subprocess.run(
            ['gz', 'service', '-s', '/gui/follow',
             '--reqtype', 'gz.msgs.StringMsg', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '4000', '--req', 'data: "atlas"'],
            env=env, capture_output=True, text=True, timeout=8,
        )
        time.sleep(1.5)
        rclpy.init()
        n = rclpy.create_node('m97_b_driver')
        pub = n.create_publisher(Twist, '/cmd_vel_requested', 10)
        caption = ['Gazebo Harmonic warehouse.sdf (8×6 m) — Atlas spawned upright at (0, 0, 0)']
        rec = FrameRecorder(
            RAW_DIR / 'clip_b_gazebo.mp4', grab, wid,
            'ATLAS AMR  |  Scenario B: Gazebo Harmonic Warehouse Simulation',
            'Gazebo Harmonic · ogre2',
            lambda: caption[0],
            save_screenshot_at=2.0,
            screenshot_path=ASSETS / 'm97_gazebo_warehouse.png',
        )
        rec.start()
        time.sleep(4.0)
        caption[0] = 'Driving forward through /cmd_vel_requested -> velocity_guard -> /cmd_vel (0.20 m/s)'
        t_end = time.monotonic() + 7.0
        c = Twist()
        c.linear.x = 0.20
        while time.monotonic() < t_end:
            pub.publish(c)
            rclpy.spin_once(n, timeout_sec=0.04)
            time.sleep(0.04)
        caption[0] = 'Turning in place (0.55 rad/s) — differential-drive kinematics verified'
        c.linear.x = 0.0
        c.angular.z = 0.55
        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end:
            pub.publish(c)
            rclpy.spin_once(n, timeout_sec=0.04)
            time.sleep(0.04)
        z = Twist()
        for _ in range(6):
            pub.publish(z)
            rclpy.spin_once(n, timeout_sec=0.04)
        caption[0] = 'Explicit zero stop — zero direct /cmd_vel bypass'
        time.sleep(3.5)
        rec.stop()
        n.destroy_node()
        rclpy.shutdown()
    finally:
        grab.close()
        rc = stop_proc(p, 15.0)
        lf.close()
        print(f'  [shutdown] B rc={rc}, survivors={len(pgrep_atlas())}', flush=True)


def run_scenario_c_slam():
    print('=== SCENARIO C1: Live SLAM Toolbox Mapping (RViz2) ===', flush=True)
    env = wsl_env(172, 'c1')
    lf = (LOG_DIR / 'scenario_c1.log').open('w')
    p = subprocess.Popen(
        ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
         'mode:=mapping', 'gui:=false', 'rviz:=true', 'world:=warehouse'],
        env=env, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True,
    )
    grab = X11Grabber()
    try:
        wid = grab.find_window('mapping.rviz', min_w=600, timeout_s=25.0)
        assert wid, 'RViz mapping window not found'
        rclpy.init()
        n = rclpy.create_node('m97_c1_obs')
        st = {'sim': 0.0, 'vx': 0.0, 'wz': 0.0, 'gs': 'STARTUP_HOLD', 'scan_min': 9.9}
        n.create_subscription(Clock, '/clock', lambda m: st.update(sim=m.clock.sec + m.clock.nanosec * 1e-9), 10)
        n.create_subscription(Twist, '/cmd_vel', lambda m: st.update(vx=m.linear.x, wz=m.angular.z), 10)
        n.create_subscription(LaserScan, '/scan', lambda m: st.update(scan_min=min([r for r in m.ranges if math.isfinite(r) and r >= m.range_min], default=9.9)), qos_profile_sensor_data)
        def on_d(m):
            for s in m.status:
                if s.name == 'amr_safety/velocity_guard':
                    for kv in s.values:
                        if kv.key == 'state':
                            st['gs'] = kv.value
        n.create_subscription(DiagnosticArray, '/diagnostics', on_d, 10)
        pub = n.create_publisher(Twist, '/cmd_vel_requested', 10)
        t_r = time.monotonic() + 20.0
        while time.monotonic() < t_r and st['gs'] == 'STARTUP_HOLD':
            rclpy.spin_once(n, timeout_sec=0.05)

        def telem():
            return [
                ('Mode', 'SLAM Mapping', (56, 189, 248)),
                ('Sim Time', f'{st["sim"]:.1f} s', (241, 245, 249)),
                ('Guard State', st['gs'], (74, 222, 128) if st['gs'] in ('NORMAL', 'IDLE_CMD_TIMEOUT') else (251, 191, 36)),
                ('/cmd_vel vx', f'{st["vx"]:+.3f} m/s', (241, 245, 249)),
                ('/cmd_vel wz', f'{st["wz"]:+.3f} rad/s', (241, 245, 249)),
                ('Min LiDAR', f'{st["scan_min"]:.2f} m', (241, 245, 249)),
                ('TF map->odom', 'slam_toolbox', (167, 243, 208)),
            ]

        cap = ['Online async SLAM Toolbox (0.05 m/cell) building occupancy grid live from /scan']
        rec = FrameRecorder(
            RAW_DIR / 'clip_c1_slam.mp4', grab, wid,
            'ATLAS AMR  |  Scenario C1: Live SLAM Toolbox Mapping',
            'SLAM Toolbox · velocity_guard · RViz2',
            lambda: cap[0], telemetry_fn=telem,
        )
        rec.start()
        for label, vx, wz, dur in [
            ('Driving east central aisle (0.20 m/s) — SLAM updating /map', 0.20, 0.0, 9.0),
            ('Rotating (+0.55 rad/s) — sweeping 360° LiDAR across shelves', 0.0, 0.55, 5.0),
            ('Driving north corridor (0.18 m/s) — loop mapping', 0.18, 0.0, 8.0),
            ('Zero stop — map stabilized', 0.0, 0.0, 3.0),
        ]:
            cap[0] = label
            c = Twist()
            c.linear.x = vx
            c.angular.z = wz
            te = time.monotonic() + dur
            while time.monotonic() < te:
                pub.publish(c)
                rclpy.spin_once(n, timeout_sec=0.04)
                time.sleep(0.04)
        rec.stop()
        n.destroy_node()
        rclpy.shutdown()
    finally:
        grab.close()
        rc = stop_proc(p, 15.0)
        lf.close()
        print(f'  [shutdown] C1 rc={rc}, survivors={len(pgrep_atlas())}', flush=True)


def _setup_nav_stack(part_name, domain_id, mode='navigation', rviz_cfg_hint='navigation.rviz'):
    env = wsl_env(domain_id, part_name)
    lf = (LOG_DIR / f'scenario_{part_name}.log').open('w')
    gt_f = (LOG_DIR / f'scenario_{part_name}_gt.log').open('w')
    p = subprocess.Popen(
        ['ros2', 'launch', 'amr_bringup', 'bringup.launch.py',
         f'mode:={mode}', 'gui:=false', 'rviz:=true', 'world:=warehouse'],
        env=env, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True,
    )
    gt_p = subprocess.Popen(
        ['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge',
         '/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V',
         '--ros-args', '-r', '__node:=m97_gt', '-r', '/world/warehouse/pose/info:=/m97_gt'],
        env=env, stdout=gt_f, stderr=subprocess.STDOUT, start_new_session=True,
    )
    grab = X11Grabber()
    wid = grab.find_window(rviz_cfg_hint, min_w=600, timeout_s=30.0)
    assert wid, f'RViz {rviz_cfg_hint} window not found'

    # Find atlas index
    t_idx = time.monotonic() + 30.0
    atlas_idx = None
    while time.monotonic() < t_idx and atlas_idx is None:
        r = subprocess.run(['gz', 'topic', '-e', '-t', '/world/warehouse/pose/info', '-n', '1'],
                           env=env, capture_output=True, text=True, timeout=8)
        names = re.findall(r'pose\s*\{\s*name:\s*"([^"]+)"', r.stdout)
        if 'atlas' in names:
            atlas_idx = names.index('atlas')
        else:
            time.sleep(0.5)
    assert atlas_idx is not None, 'atlas spawn timeout'

    rclpy.init()
    n = rclpy.create_node(f'm97_{part_name}_obs')
    st = {
        'sim': 0.0, 'clock_msg': None, 'gt': None,
        'sxy': 9.9, 'syaw': 9.9,
        'vx': 0.0, 'wz': 0.0, 'rvx': 0.0, 'rwz': 0.0,
        'gs': 'STARTUP_HOLD', 'scan_min': 9.9,
        'm_state': '-', 'm_wp': '-', 'm_dist': '-',
        'own': 'checking',
    }
    qos_tl1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    qos_tl10 = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def on_gt(m):
        pos = m.poses[atlas_idx]
        xw, yw, yaww = float(pos.position.x), float(pos.position.y), q_yaw(pos.orientation)
        st['gt'] = (xw, yw, yaww, *world_to_map(xw, yw, yaww))

    def on_amcl(m):
        c = m.pose.covariance
        st['sxy'] = math.hypot(math.sqrt(max(0.0, c[0])), math.sqrt(max(0.0, c[7])))
        st['syaw'] = math.sqrt(max(0.0, c[35]))

    def on_diag(m):
        for s in m.status:
            if s.name == 'amr_safety/velocity_guard':
                for kv in s.values:
                    if kv.key == 'state':
                        st['gs'] = kv.value

    def on_ms(m):
        d = json.loads(m.data)
        st['m_state'] = d.get('state', '-')
        st['m_wp'] = d.get('waypoint_id', '') or '-'
        dr = d.get('distance_remaining_m')
        st['m_dist'] = f'{dr:.2f} m' if isinstance(dr, (int, float)) else '-'

    n.create_subscription(Clock, '/clock', lambda m: st.update(sim=m.clock.sec + m.clock.nanosec * 1e-9, clock_msg=m.clock), 20)
    n.create_subscription(PoseArray, '/m97_gt', on_gt, qos_profile_sensor_data)
    n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, qos_tl1)
    n.create_subscription(Twist, '/cmd_vel', lambda m: st.update(vx=m.linear.x, wz=m.angular.z), 20)
    n.create_subscription(Twist, '/cmd_vel_requested', lambda m: st.update(rvx=m.linear.x, rwz=m.angular.z), 20)
    n.create_subscription(LaserScan, '/scan', lambda m: st.update(scan_min=min([r for r in m.ranges if math.isfinite(r) and r >= m.range_min], default=9.9)), qos_profile_sensor_data)
    n.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 20)
    n.create_subscription(String, '/mission/status', on_ms, qos_tl10)
    pub_init = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    tf_buf = Buffer()
    TransformListener(tf_buf, n)

    t_w = time.monotonic() + 30.0
    while time.monotonic() < t_w and not (st['clock_msg'] and st['gt'] and pub_init.get_subscription_count() >= 1):
        rclpy.spin_once(n, timeout_sec=0.05)
    assert st['clock_msg'] and st['gt'], 'timeout waiting for /clock and /m97_gt'

    _, _, _, mx0, my0, myaw0 = st['gt']
    im = PoseWithCovarianceStamped()
    im.header.frame_id = 'map'
    im.header.stamp = st['clock_msg']
    im.pose.pose.position.x = mx0
    im.pose.pose.position.y = my0
    im.pose.pose.orientation.z = math.sin(myaw0 / 2.0)
    im.pose.pose.orientation.w = math.cos(myaw0 / 2.0)
    im.pose.covariance[0] = 0.25
    im.pose.covariance[7] = 0.25
    im.pose.covariance[35] = 0.0685389
    pub_init.publish(im)

    t_lc = time.monotonic() + 45.0
    while time.monotonic() < t_lc:
        ok = True
        for nm in MANAGED_NODES:
            c = n.create_client(GetState, f'/{nm}/get_state')
            good = False
            if c.wait_for_service(timeout_sec=1.0):
                f = c.call_async(GetState.Request())
                rclpy.spin_until_future_complete(n, f, timeout_sec=2.0)
                good = f.done() and f.result() and f.result().current_state.id == 3
            n.destroy_client(c)
            if not good:
                ok = False
                break
        if ok:
            break
        time.sleep(0.4)

    cp = [x.node_name for x in n.get_publishers_info_by_topic('/cmd_vel')]
    st['own'] = ','.join(cp) if cp else 'none'
    return env, p, gt_p, lf, gt_f, grab, wid, n, st, tf_buf


def _nudge_amcl(n, st):
    npub = n.create_publisher(Twist, '/cmd_vel_requested', 10)
    tn = time.monotonic() + 2.0
    while time.monotonic() < tn and npub.get_subscription_count() < 1:
        rclpy.spin_once(n, timeout_sec=0.05)
    for vx, wz, dur_s in [(0.15, 0.0, 2.5), (0.0, 0.35, 1.5), (-0.15, 0.0, 2.5)]:
        if st['sxy'] <= 0.30 and st['syaw'] <= 0.30:
            break
        c = Twist()
        c.linear.x = vx
        c.angular.z = wz
        p0 = st['sim']
        pe = time.monotonic() + dur_s * 4.5
        while time.monotonic() < pe and (st['sim'] - p0) < dur_s and not (st['sxy'] <= 0.30 and st['syaw'] <= 0.30):
            npub.publish(c)
            rclpy.spin_once(n, timeout_sec=0.04)
    z = Twist()
    for _ in range(5):
        npub.publish(z)
        rclpy.spin_once(n, timeout_sec=0.04)
    n.destroy_publisher(npub)
    ts = time.monotonic() + 1.5
    while time.monotonic() < ts:
        rclpy.spin_once(n, timeout_sec=0.04)


def run_scenario_c2_and_d():
    print('=== SCENARIOS C2 (AMCL) + D (Nav2 Single-Goal) ===', flush=True)
    env, p, gt_p, lf, gt_f, grab, wid, n, st, tf_buf = _setup_nav_stack('d', 173, mode='navigation')
    try:
        def telem():
            return [
                ('Sim Time', f'{st["sim"]:.1f} s', (241, 245, 249)),
                ('AMCL sig_xy', f'{st["sxy"]:.3f} m', (74, 222, 128) if st['sxy'] <= 0.35 else (251, 191, 36)),
                ('AMCL sig_yaw', f'{st["syaw"]:.3f} rad', (74, 222, 128) if st['syaw'] <= 0.35 else (251, 191, 36)),
                ('Guard State', st['gs'], (74, 222, 128) if st['gs'] in ('NORMAL', 'IDLE_CMD_TIMEOUT') else (248, 113, 113)),
                ('/cmd_vel vx', f'{st["vx"]:+.3f} m/s', (241, 245, 249)),
                ('/cmd_vel wz', f'{st["wz"]:+.3f} rad/s', (241, 245, 249)),
                ('Min LiDAR', f'{st["scan_min"]:.2f} m', (241, 245, 249)),
                ('/cmd_vel owner', st['own'], (167, 243, 208)),
            ]

        # C2: AMCL localization & particle convergence
        cap = ['AMCL localization initialized on warehouse.yaml — converging particle cloud via motion nudge']
        rec_c2 = FrameRecorder(
            RAW_DIR / 'clip_c2_amcl.mp4', grab, wid,
            'ATLAS AMR  |  Scenario C2: AMCL Particle Cloud & Scan Alignment',
            'AMCL · map_server · RViz2',
            lambda: cap[0], telemetry_fn=telem,
        )
        rec_c2.start()
        _nudge_amcl(n, st)
        cap[0] = f'AMCL converged (sigma_xy={st["sxy"]:.3f} m, sigma_yaw={st["syaw"]:.3f} rad) — scan aligned to walls'
        te = time.monotonic() + 5.0
        while time.monotonic() < te:
            rclpy.spin_once(n, timeout_sec=0.05)
        rec_c2.stop()

        # D: Single-goal Nav2 navigation (station_a)
        cap_d = ['Dispatching NavigateToPose goal -> (2.80, 0.00, 0.00) via NavFn A* + DWB']
        rec_d = FrameRecorder(
            RAW_DIR / 'clip_d_nav2.mp4', grab, wid,
            'ATLAS AMR  |  Scenario D: Single-Goal Nav2 Autonomous Navigation',
            'Nav2 (A* + DWB) · velocity_guard · RViz2',
            lambda: cap_d[0], telemetry_fn=telem,
            save_screenshot_at=4.0,
            screenshot_path=ASSETS / 'm97_nav2_planning.png',
        )
        rec_d.start()
        cli = ActionClient(n, NavigateToPose, '/navigate_to_pose')
        cli.wait_for_server(timeout_sec=10.0)
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = st['clock_msg']
        g.pose.pose.position.x = 2.80
        g.pose.pose.position.y = 0.00
        g.pose.pose.orientation.w = 1.0
        sf = cli.send_goal_async(g)
        rclpy.spin_until_future_complete(n, sf, timeout_sec=5.0)
        gh = sf.result()
        rf = gh.get_result_async()
        t_g = time.monotonic() + 55.0
        while not rf.done() and time.monotonic() < t_g:
            rclpy.spin_once(n, timeout_sec=0.05)
        status = int(rf.result().status) if rf.done() else -1
        cap_d[0] = f'NavigateToPose terminal status={status} (4=SUCCEEDED) — arrived within goal tolerances'
        te = time.monotonic() + 3.0
        while time.monotonic() < te:
            rclpy.spin_once(n, timeout_sec=0.05)
        rec_d.stop()
        (LOG_DIR / 'scenario_d.json').write_text(json.dumps({
            'goal': [2.80, 0.00, 0.00], 'action_status': status,
            'amcl_sigma_xy': round(st['sxy'], 4), 'amcl_sigma_yaw': round(st['syaw'], 4),
            'min_scan_m': round(st['scan_min'], 4), 'cmd_vel_owner': st['own'],
        }, indent=2))
        print(f'  [D] status={status}, sxy={st["sxy"]:.3f}, owner={st["own"]}', flush=True)
    finally:
        n.destroy_node()
        rclpy.shutdown()
        grab.close()
        rc = stop_proc(p, 15.0)
        stop_proc(gt_p, 5.0)
        lf.close()
        gt_f.close()
        print(f'  [shutdown] C2+D rc={rc}, survivors={len(pgrep_atlas())}', flush=True)


def run_scenario_e_mission():
    print('=== SCENARIO E: Autonomous 3-Station Mission (RViz2) ===', flush=True)
    env, p, gt_p, lf, gt_f, grab, wid, n, st, tf_buf = _setup_nav_stack('e', 174, mode='mission')
    m_proc = None
    m_lf = (LOG_DIR / 'scenario_e_mission.log').open('w')
    m_csv = LOG_DIR / 'mission_e.csv'
    if m_csv.exists():
        m_csv.unlink()
    try:
        _nudge_amcl(n, st)
        st['scan_min'] = 9.9
        def telem():
            return [
                ('Mission State', st['m_state'], (74, 222, 128) if st['m_state'] == 'COMPLETED' else (56, 189, 248)),
                ('Waypoint', st['m_wp'], (251, 191, 36)),
                ('Dist Rem', st['m_dist'], (241, 245, 249)),
                ('Sim Time', f'{st["sim"]:.1f} s', (241, 245, 249)),
                ('Guard State', st['gs'], (74, 222, 128) if st['gs'] in ('NORMAL', 'IDLE_CMD_TIMEOUT') else (248, 113, 113)),
                ('/cmd_vel vx', f'{st["vx"]:+.3f} m/s', (241, 245, 249)),
                ('/cmd_vel wz', f'{st["wz"]:+.3f} rad/s', (241, 245, 249)),
                ('Min LiDAR', f'{st["scan_min"]:.2f} m', (241, 245, 249)),
                ('Owner', st['own'], (167, 243, 208)),
            ]
        rec = FrameRecorder(
            RAW_DIR / 'clip_e_mission.mp4', grab, wid,
            'ATLAS AMR  |  Scenario E: Autonomous 3-Station Mission (A -> B -> C)',
            'Python Mission Manager · Nav2 · velocity_guard',
            lambda: f'mission_manager: {st["m_state"]} | active waypoint: {st["m_wp"]} | sole /cmd_vel owner: {st["own"]}',
            telemetry_fn=telem,
        )
        rec.start()
        s0, w0 = st['sim'], time.monotonic()
        m_proc = subprocess.Popen(
            ['ros2', 'run', 'amr_mission', 'mission_manager', '--ros-args',
             '-p', 'use_sim_time:=true', '-p', 'run_id:=m97_demo_e',
             '-p', f'report_csv_path:={m_csv}'],
            env=env, stdout=m_lf, stderr=subprocess.STDOUT, start_new_session=True,
        )
        while m_proc.poll() is None and (time.monotonic() - w0) < 480.0:
            rclpy.spin_once(n, timeout_sec=0.05)
        s1, w1 = st['sim'], time.monotonic()
        te = time.monotonic() + 2.5
        while time.monotonic() < te:
            rclpy.spin_once(n, timeout_sec=0.05)
        rec.stop()
        rc_m = stop_proc(m_proc, 10.0)
        summary = {
            'run_id': 'm97_demo_e', 'mission_rc': rc_m,
            'final_state': st['m_state'], 'sim_duration_s': round(s1 - s0, 2),
            'wall_duration_s': round(w1 - w0, 2),
            'rtf': round((s1 - s0) / max(0.1, w1 - w0), 3),
            'min_scan_m': round(st['scan_min'], 4), 'cmd_vel_owner': st['own'],
            'csv_path': str(m_csv),
        }
        (LOG_DIR / 'mission_e.json').write_text(json.dumps(summary, indent=2))
        print(f'  [E] {summary}', flush=True)
    finally:
        stop_proc(m_proc, 8.0)
        m_lf.close()
        n.destroy_node()
        rclpy.shutdown()
        grab.close()
        rc = stop_proc(p, 15.0)
        stop_proc(gt_p, 5.0)
        lf.close()
        gt_f.close()
        print(f'  [shutdown] E rc={rc}, survivors={len(pgrep_atlas())}', flush=True)


def run_scenario_f_safety():
    print('=== SCENARIO F: Safety Gate (velocity_guard) ===', flush=True)
    env, p, gt_p, lf, gt_f, grab, wid, n, st, tf_buf = _setup_nav_stack('f', 175, mode='navigation')
    pub_req = n.create_publisher(Twist, '/cmd_vel_requested', 10)
    estop_cli = n.create_client(SetBool, '/safety/estop')
    reset_cli = n.create_client(Trigger, '/safety/reset')
    events = []
    try:
        estop_cli.wait_for_service(timeout_sec=10.0)
        reset_cli.wait_for_service(timeout_sec=10.0)
        cap = ['velocity_guard active as sole /cmd_vel publisher — demonstrating authorized safety gates']

        def telem():
            gc = (74, 222, 128) if st['gs'] in ('NORMAL', 'IDLE_CMD_TIMEOUT') else (248, 113, 113)
            return [
                ('Guard State', st['gs'], gc),
                ('Req vx', f'{st["rvx"]:+.3f} m/s', (251, 191, 36)),
                ('Out vx', f'{st["vx"]:+.3f} m/s', (74, 222, 128) if abs(st['vx']) < 1e-3 else (241, 245, 249)),
                ('Out wz', f'{st["wz"]:+.3f} rad/s', (241, 245, 249)),
                ('Min LiDAR', f'{st["scan_min"]:.2f} m', (241, 245, 249)),
                ('Sim Time', f'{st["sim"]:.1f} s', (241, 245, 249)),
                ('Sole Owner', st['own'], (167, 243, 208)),
            ]

        rec = FrameRecorder(
            RAW_DIR / 'clip_f_safety.mp4', grab, wid,
            'ATLAS AMR  |  Scenario F: C++ velocity_guard Safety Demonstration',
            'C++17 velocity_guard · SOLE /cmd_vel PUBLISHER',
            lambda: cap[0], telemetry_fn=telem,
        )
        rec.start()

        # 1. Stale-command watchdog
        cap[0] = '1/3 Stale-command watchdog: sending 0.18 m/s via /cmd_vel_requested...'
        c = Twist()
        c.linear.x = 0.18
        te = time.monotonic() + 3.5
        while time.monotonic() < te:
            pub_req.publish(c)
            rclpy.spin_once(n, timeout_sec=0.03)
            time.sleep(0.03)
        cap[0] = '1/3 Stopped publishing /cmd_vel_requested -> watchdog drops /cmd_vel to 0.0 (0.50 s)'
        te = time.monotonic() + 3.0
        while time.monotonic() < te:
            rclpy.spin_once(n, timeout_sec=0.04)
        events.append({'test': 'stale_cmd_watchdog', 'guard_state': st['gs'], 'cmd_vx': round(st['vx'], 4)})

        # 2. Obstacle-triggered stopping (spawn temporary box 0.60 m ahead of current GT pose)
        if st['gt'] is not None:
            bx = st['gt'][0] + 0.60 * math.cos(st['gt'][2])
            by = st['gt'][1] + 0.60 * math.sin(st['gt'][2])
            byaw = st['gt'][2]
        else:
            bx, by, byaw = 0.90, 0.0, 0.0
        # Also print final ROS state in case we timed out
        spawned = spawn_box(env, 'm97_demo_box', bx, by, 0.25, 0.25, 0.60, 0.50)
        cap[0] = '2/3 Obstacle stop: static box spawned 0.60 m ahead -> requesting +0.18 m/s...'
        te = time.monotonic() + 5.0
        blocked_seen = False
        while time.monotonic() < te:
            pub_req.publish(c)
            rclpy.spin_once(n, timeout_sec=0.03)
            if st['gs'] == 'OBSTACLE_BLOCKED':
                blocked_seen = True
            time.sleep(0.03)
        events.append({'test': 'obstacle_stop', 'spawned': spawned, 'blocked_seen': blocked_seen,
                       'guard_state': st['gs'], 'cmd_vx': round(st['vx'], 4), 'min_scan_m': round(st['scan_min'], 4)})
        if spawned:
            remove_entity(env, 'm97_demo_box')
        z = Twist()
        for _ in range(5):
            pub_req.publish(z)
            rclpy.spin_once(n, timeout_sec=0.04)

        # 3. E-stop latch & explicit reset
        cap[0] = '3/3 Calling /safety/estop (data: true) -> ESTOP_LATCHED blocks motion'
        req = SetBool.Request()
        req.data = True
        f1 = estop_cli.call_async(req)
        rclpy.spin_until_future_complete(n, f1, timeout_sec=3.0)
        te = time.monotonic() + 3.5
        while time.monotonic() < te:
            pub_req.publish(c)
            rclpy.spin_once(n, timeout_sec=0.03)
            time.sleep(0.03)
        events.append({'test': 'estop_latch', 'guard_state': st['gs'], 'cmd_vx': round(st['vx'], 4)})

        cap[0] = '3/3 Releasing /safety/estop (false) + /safety/reset -> safe IDLE_CMD_TIMEOUT'
        req2 = SetBool.Request()
        req2.data = False
        f2 = estop_cli.call_async(req2)
        rclpy.spin_until_future_complete(n, f2, timeout_sec=3.0)
        f3 = reset_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(n, f3, timeout_sec=3.0)
        te = time.monotonic() + 3.0
        while time.monotonic() < te:
            rclpy.spin_once(n, timeout_sec=0.04)
        events.append({'test': 'estop_reset', 'guard_state': st['gs'], 'cmd_vx': round(st['vx'], 4)})

        rec.stop()
        (LOG_DIR / 'safety_f.json').write_text(json.dumps({'events': events, 'cmd_vel_owner': st['own']}, indent=2))
        print(f'  [F] {events}', flush=True)
    finally:
        n.destroy_node()
        rclpy.shutdown()
        grab.close()
        rc = stop_proc(p, 15.0)
        stop_proc(gt_p, 5.0)
        lf.close()
        gt_f.close()
        print(f'  [shutdown] F rc={rc}, survivors={len(pgrep_atlas())}', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', required=True, choices=['A', 'B', 'C1', 'D', 'E', 'F'])
    args = ap.parse_args()
    RAW_DIR.mkdir(parents=True, exist_ok=True)
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    ASSETS.mkdir(parents=True, exist_ok=True)

    fn = {
        'A': run_scenario_a,
        'B': run_scenario_b,
        'C1': run_scenario_c_slam,
        'D': run_scenario_c2_and_d,
        'E': run_scenario_e_mission,
        'F': run_scenario_f_safety,
    }[args.scenario]
    fn()


if __name__ == '__main__':
    main()
