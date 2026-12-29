#!/usr/bin/env python3
"""Assemble recruiter-ready Atlas AMR demonstration videos and thumbnail.

Reads genuine recorded clips from demo_output/raw/ and verified result plots
from docs/results/, renders polished title/architecture/results/credits cards
at 1280x720 30 FPS (H.264 avc1), adds visible playback-speed badges whenever
footage is accelerated, and writes:
  - demo_output/Atlas_AMR_Demo.mp4       (~3-4 min full technical demo)
  - demo_output/Atlas_AMR_Short_Demo.mp4 (~52 s recruiter highlight cut)
  - demo_output/Atlas_AMR_Thumbnail.png  (1280x720 portfolio thumbnail)
"""

import json
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path('/home/yash_surve/amr_ws')
DEMO = ROOT / 'demo_output'
RAW = DEMO / 'raw'
LOGS = DEMO / 'logs'
ASSETS = ROOT / 'docs' / 'assets'
RESULTS = ROOT / 'docs' / 'results'

FONT_BOLD = '/usr/share/fonts/opentype/urw-base35/NimbusSans-Bold.otf'
FONT_REG = '/usr/share/fonts/opentype/urw-base35/NimbusSans-Regular.otf'
FONT_MONO = '/usr/share/fonts/opentype/urw-base35/NimbusMonoPS-Regular.otf'

W, H = 1280, 720
OUT_FPS = 30.0

BG = (11, 18, 32)
CARD = (19, 29, 49)
BORDER = (51, 65, 85)
ACCENT = (56, 189, 248)
GREEN = (74, 222, 128)
AMBER = (251, 191, 36)
TEXT = (241, 245, 249)
MUTED = (148, 163, 184)


def fnt(path, size):
    return ImageFont.truetype(path, size)


def bg_canvas():
    img = Image.new('RGB', (W, H), BG)
    draw = ImageDraw.Draw(img)
    # Subtle engineering grid
    for x in range(0, W, 64):
        draw.line([(x, 0), (x, H)], fill=(18, 28, 48), width=1)
    for y in range(0, H, 64):
        draw.line([(0, y), (W, y)], fill=(18, 28, 48), width=1)
    draw.rectangle([0, 0, W, 5], fill=ACCENT)
    return img, draw


def to_bgr(pil_img):
    return cv2.cvtColor(np.array(pil_img), cv2.COLOR_RGB2BGR)


def badge(draw, x, y, text, color=AMBER):
    f = fnt(FONT_BOLD, 14)
    bb = draw.textbbox((0, 0), text, font=f)
    tw, th = bb[2] - bb[0], bb[3] - bb[1]
    draw.rectangle([x, y, x + tw + 22, y + th + 12], fill=(20, 30, 50), outline=color, width=2)
    draw.text((x + 11, y + 5), text, fill=color, font=f)
    return x + tw + 22


def stamp_speed_badge(frame_bgr, speed_label):
    if not speed_label:
        return frame_bgr
    img = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(img)
    f = fnt(FONT_BOLD, 15)
    bb = draw.textbbox((0, 0), speed_label, font=f)
    tw, th = bb[2] - bb[0], bb[3] - bb[1]
    x = W - 292 - tw - 24
    y = 56
    draw.rectangle([x, y, x + tw + 24, y + th + 12], fill=(120, 53, 15), outline=AMBER, width=2)
    draw.text((x + 12, y + 5), speed_label, fill=(254, 243, 199), font=f)
    return to_bgr(img)


def add_chapter_banner(draw, kicker, title, subtitle=None):
    draw.text((64, 52), kicker.upper(), fill=ACCENT, font=fnt(FONT_MONO, 16))
    draw.text((64, 80), title, fill=TEXT, font=fnt(FONT_BOLD, 42))
    draw.line([(64, 138), (300, 138)], fill=ACCENT, width=3)
    if subtitle:
        draw.text((64, 152), subtitle, fill=MUTED, font=fnt(FONT_REG, 22))


def make_intro_card():
    img, draw = bg_canvas()
    badge(draw, 64, 72, 'ROS 2 JAZZY · GAZEBO HARMONIC · WSL2', ACCENT)
    draw.text((64, 132), 'ATLAS AMR', fill=TEXT, font=fnt(FONT_BOLD, 88))
    draw.text((64, 232), 'Autonomous Mobile Robot Software Stack', fill=ACCENT, font=fnt(FONT_BOLD, 34))
    draw.text((64, 286), 'End-to-end simulation, mapping, localization, Nav2 navigation,', fill=MUTED, font=fnt(FONT_REG, 22))
    draw.text((64, 316), 'C++17 fail-safe velocity guard, and multi-station autonomy.', fill=MUTED, font=fnt(FONT_REG, 22))

    # Mini real screenshot preview mosaic on the right
    p1 = ASSETS / 'm97_gazebo_warehouse.png'
    p2 = ASSETS / 'm97_nav2_planning.png'
    if p1.exists() and p2.exists():
        i1 = Image.open(p1).convert('RGB')
        i1.thumbnail((420, 260))
        i2 = Image.open(p2).convert('RGB')
        i2.thumbnail((420, 260))
        x0 = 780
        draw.rectangle([x0 - 4, 116, x0 + i1.width + 4, 116 + i1.height + 8], fill=BORDER)
        img.paste(i1, (x0, 120))
        y2 = 120 + i1.height + 24
        draw.rectangle([x0 - 4, y2 - 4, x0 + i2.width + 4, y2 + i2.height + 4], fill=BORDER)
        img.paste(i2, (x0, y2))

    # Key verified highlights bar
    items = [('6', 'ROS 2 Packages'), ('116/121', 'Tests Passed*'), ('9/10', 'M9.4 Missions'), ('0', 'Guard Bypasses')]
    bx = 64
    for big, lbl in items:
        draw.rectangle([bx, 420, bx + 158, 510], fill=CARD, outline=BORDER, width=2)
        draw.text((bx + 16, 434), big, fill=GREEN if big != '9/10' else ACCENT, font=fnt(FONT_BOLD, 30))
        draw.text((bx + 16, 476), lbl, fill=MUTED, font=fnt(FONT_REG, 15))
        bx += 172

    badge(draw, 64, 560, 'SIMULATION-ONLY VALIDATION  |  CONDITIONAL RELEASE ACCEPTANCE', AMBER)
    draw.text((64, 624), 'github.com/Yashs2024/atlas-amr-ros2   ·   *5 cppcheck skips (upstream Jazzy ament_cppcheck)', fill=MUTED, font=fnt(FONT_MONO, 15))
    return to_bgr(img)


def make_architecture_card():
    img, draw = bg_canvas()
    add_chapter_banner(draw, 'System Architecture', 'Six-Package ROS 2 Pipeline',
                       'Single-authority TF2 tree · C++17 velocity_guard as sole /cmd_vel publisher')

    boxes = [
        ('amr_description', 'URDF / Xacro · TF2\n0.36×0.30 m chassis\n360° LiDAR (z=0.22 m)', 64, 220, ACCENT),
        ('amr_simulation', 'Gazebo Harmonic\nwarehouse.sdf (8×6 m)\nros_gz_bridge + /clock', 364, 220, ACCENT),
        ('amr_navigation', 'SLAM Toolbox (0.05 m)\nAMCL + map_server\nNav2 (NavFn A* + DWB)', 664, 220, ACCENT),
        ('amr_mission', 'Python Mission Mgr\n3-Station State Machine\nReadiness + CSV Reports', 964, 220, GREEN),
    ]
    for title, body, x, y, col in boxes:
        draw.rectangle([x, y, x + 250, y + 148], fill=CARD, outline=col, width=2)
        draw.text((x + 16, y + 16), title, fill=col, font=fnt(FONT_BOLD, 20))
        draw.line([(x + 16, y + 48), (x + 234, y + 48)], fill=BORDER, width=1)
        yy = y + 60
        for line in body.split('\n'):
            draw.text((x + 16, yy), line, fill=TEXT, font=fnt(FONT_REG, 17))
            yy += 26

    # Arrows between top row
    for ax in (314, 614, 914):
        draw.line([(ax + 4, 294), (ax + 44, 294)], fill=MUTED, width=3)
        draw.polygon([(ax + 48, 294), (ax + 38, 287), (ax + 38, 301)], fill=MUTED)

    # Bottom row: safety guard & bringup
    draw.rectangle([64, 424, 728, 560], fill=(22, 34, 44), outline=GREEN, width=3)
    draw.text((84, 442), 'amr_safety — C++17 velocity_guard (SOLE /cmd_vel)', fill=GREEN, font=fnt(FONT_BOLD, 19))
    draw.text((84, 478), 'Subscribes: /cmd_vel_requested (Twist) · /scan (SensorDataQoS)', fill=TEXT, font=fnt(FONT_MONO, 14))
    draw.text((84, 504), 'Publishes:  /cmd_vel (clamped & collision-checked) · /diagnostics', fill=TEXT, font=fnt(FONT_MONO, 14))
    draw.text((84, 530), 'Services:   /safety/estop (SetBool) · /safety/reset (Trigger)', fill=MUTED, font=fnt(FONT_MONO, 14))

    draw.rectangle([752, 424, 1216, 560], fill=CARD, outline=AMBER, width=2)
    draw.text((776, 442), 'amr_bringup — Unified Launch', fill=AMBER, font=fnt(FONT_BOLD, 20))
    draw.text((776, 478), 'mode:=description | mapping |', fill=TEXT, font=fnt(FONT_MONO, 16))
    draw.text((776, 504), '      navigation  | mission', fill=TEXT, font=fnt(FONT_MONO, 16))
    draw.text((776, 530), 'gui:=true|false · rviz:=true|false', fill=MUTED, font=fnt(FONT_MONO, 15))

    draw.text((64, 616), 'TF2: map -> odom (SLAM or AMCL, mutually exclusive) -> base_link -> laser_link', fill=MUTED, font=fnt(FONT_MONO, 16))
    draw.text((64, 650), 'All footage captured live from WSLg X11 windows via libX11 XGetImage — zero fabricated clips.', fill=MUTED, font=fnt(FONT_REG, 16))
    return to_bgr(img)


def make_results_card():
    img, draw = bg_canvas()
    add_chapter_banner(draw, 'Verified Engineering Results', 'Benchmark & WSL2 Performance Evidence',
                       'Original M9.4 baseline preserved unchanged (including failures) · M9.5 trials (n=3 each)')

    # Place real verified matplotlib plots side-by-side
    acc_p = RESULTS / 'm94_accuracy.png'
    perf_p = RESULTS / 'm95_performance_comparison.png'
    if acc_p.exists():
        im = Image.open(acc_p).convert('RGB')
        im.thumbnail((565, 315))
        draw.rectangle([60, 196, 60 + im.width + 8, 196 + im.height + 8], fill=(255, 255, 255))
        img.paste(im, (64, 200))
    if perf_p.exists():
        im2 = Image.open(perf_p).convert('RGB')
        im2.thumbnail((575, 315))
        x2 = 646
        draw.rectangle([x2 - 4, 196, x2 + im2.width + 4, 196 + im2.height + 8], fill=(255, 255, 255))
        img.paste(im2, (x2, 200))

    # Verified metric tiles
    metrics = [
        ('M9.4 Benchmark (n=10)', '9/10 missions · 28/30 planned\n28/29 dispatched succeeded\nMean XY 0.1353 m · Yaw 0.1302 rad', ACCENT),
        ('M9.5 WSL2 Perf (n=12)', 'Headless RTF: 0.522 (target 0.55)\nRViz only: 0.351 · Gz GUI: 0.426\nBoth GUIs: 0.304 · 0 SCAN_STALE', AMBER),
        ('Tests & Clean Build', '121 total: 116 passed, 5 skipped*\n0 failures · 0 errors · rosdep OK\nClean overlay build: 27.47 s', GREEN),
        ('M9.G Regression Run†', '3/3 stations · 14.0901 m path\nRTF 0.58 (single run only)\n0 /cmd_vel ownership violations', (196, 181, 253)),
    ]
    bx = 64
    for title, txt, col in metrics:
        draw.rectangle([bx, 534, bx + 280, 646], fill=CARD, outline=col, width=2)
        draw.text((bx + 12, 544), title, fill=col, font=fnt(FONT_BOLD, 16))
        yy = 570
        for line in txt.split('\n'):
            draw.text((bx + 12, yy), line, fill=TEXT, font=fnt(FONT_REG, 14))
            yy += 22
        bx += 292

    draw.text((64, 666), '*5 ament_cppcheck skips (upstream Jazzy cppcheck 2.13.0)  ·  †Separate single regression run; NOT mean benchmark RTF', fill=MUTED, font=fnt(FONT_REG, 14))
    return to_bgr(img)


def make_limitations_credits_card():
    img, draw = bg_canvas()
    add_chapter_banner(draw, 'Engineering Honesty & Release Status', 'Conditional Acceptance & Repository',
                       'Simulation-only validation | Zero fabricated metrics | Unresolved anomalies preserved')

    draw.rectangle([64, 210, 626, 548], fill=CARD, outline=AMBER, width=2)
    draw.text((88, 230), 'DOCUMENTED LIMITATIONS (M9.G)', fill=AMBER, font=fnt(FONT_BOLD, 21))
    lims = [
        '• M9.4 ep_07 failed with SCAN_STALE (original kept)',
        '• M9.4 ep_10 lifecycle_manager SIGKILL on teardown',
        '• Upstream Nav2 planner_server SIGABRT on F2/F3 exit',
        '• Headless mean RTF 0.522 (M9.5) / 0.515 (M9.4) < 0.55',
        '• 5 upstream ament_cppcheck skips (direct scan: 0 issues)',
        '• Guard process crash: DiffDrive may hold last Twist',
        '• No contact sensors (LiDAR-based collision proxy)',
        '• AMCL motion-triggered pose updates (30 s age limit)',
        '• Mermaid diagrams structurally checked; manual render pending',
    ]
    yy = 270
    for l in lims:
        draw.text((88, yy), l, fill=TEXT, font=fnt(FONT_REG, 16))
        yy += 29

    draw.rectangle([660, 210, 1216, 548], fill=CARD, outline=ACCENT, width=2)
    draw.text((684, 230), 'LIVE DEMO RECORDING INFO', fill=ACCENT, font=fnt(FONT_BOLD, 21))
    info = [
        'Author:      Yash Surve',
        'Repository:  github.com/Yashs2024/atlas-amr-ros2',
        'Baseline:    85a8fe7 (M9.G Conditional Audit)',
        'Platform:    Ubuntu 24.04 WSL2 · Ryzen 5 5500U',
        'Middleware:  ROS 2 Jazzy · Gazebo Harmonic v8',
        'Capture:     libX11 XGetImage on live WSLg windows',
        'Encoder:     OpenCV H.264 (avc1) · 1280×720 30 FPS',
        'Safety:      All motion routed via velocity_guard',
    ]
    yy = 272
    for l in info:
        draw.text((684, yy), l, fill=TEXT, font=fnt(FONT_MONO, 15))
        yy += 32

    badge(draw, 64, 586, 'SIMULATION ONLY  |  NOT FOR PHYSICAL DEPLOYMENT WITHOUT HARDWARE VALIDATION', AMBER)
    draw.text((64, 644), 'Thank you for watching — source code, benchmark CSVs, and architecture docs available in repository.', fill=MUTED, font=fnt(FONT_REG, 18))
    return to_bgr(img)


def make_thumbnail():
    img, draw = bg_canvas()
    badge(draw, 54, 48, 'ROS 2 JAZZY  ·  GAZEBO HARMONIC  ·  NAV2', ACCENT)
    draw.text((54, 102), 'ATLAS AMR', fill=TEXT, font=fnt(FONT_BOLD, 96))
    draw.text((54, 210), 'Autonomous Warehouse Robot', fill=ACCENT, font=fnt(FONT_BOLD, 34))
    draw.text((54, 260), 'SLAM · AMCL · Nav2 · C++ Safety Guard', fill=TEXT, font=fnt(FONT_REG, 24))
    draw.text((54, 298), 'Multi-Station Mission Autonomy', fill=MUTED, font=fnt(FONT_REG, 22))

    # Real screenshots on the right
    p_nav = ASSETS / 'm97_nav2_planning.png'
    p_gz = ASSETS / 'm97_gazebo_warehouse.png'
    if p_nav.exists():
        i_nav = Image.open(p_nav).convert('RGB')
        # Crop right map viewport cleanly for maximum visual punch!
        iw, ih = i_nav.size
        crop = i_nav.crop((int(iw * 0.34), int(ih * 0.20), int(iw * 0.96), int(ih * 0.84)))
        crop.thumbnail((560, 460))
        x1, y1 = 668, 70
        draw.rectangle([x1 - 5, y1 - 5, x1 + crop.width + 5, y1 + crop.height + 5], fill=ACCENT)
        img.paste(crop, (x1, y1))
    if p_gz.exists():
        i_gz = Image.open(p_gz).convert('RGB')
        gw, gh = i_gz.size
        crop_gz = i_gz.crop((0, int(gh * 0.22), int(gw * 0.57), int(gh * 0.88)))
        crop_gz.thumbnail((290, 220))
        x2, y2 = 576, 420
        draw.rectangle([x2 - 4, y2 - 4, x2 + crop_gz.width + 4, y2 + crop_gz.height + 4], fill=GREEN)
        img.paste(crop_gz, (x2, y2))

    stats = [('9/10', 'Missions'), ('0.135m', 'Mean Err'), ('116/121', 'Tests')]
    sx = 54
    for big, lbl in stats:
        draw.rectangle([sx, 404, sx + 150, 496], fill=CARD, outline=BORDER, width=2)
        draw.text((sx + 14, 418), big, fill=GREEN, font=fnt(FONT_BOLD, 30))
        draw.text((sx + 14, 462), lbl, fill=MUTED, font=fnt(FONT_REG, 16))
        sx += 164

    badge(draw, 54, 548, 'SIMULATION ONLY  |  LIVE RECORDED FOOTAGE', AMBER)
    draw.text((54, 622), 'github.com/Yashs2024/atlas-amr-ros2', fill=MUTED, font=fnt(FONT_MONO, 18))
    out = DEMO / 'Atlas_AMR_Thumbnail.png'
    img.save(out)
    print(f'[thumbnail] saved {out} ({img.size[0]}x{img.size[1]}, {out.stat().st_size / 1024:.1f} KiB)')


class VideoAssembler:
    def __init__(self, out_path):
        self.out_path = Path(out_path)
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self.writer = cv2.VideoWriter(str(self.out_path), cv2.VideoWriter_fourcc(*'avc1'), OUT_FPS, (W, H))
        assert self.writer.isOpened(), f'Cannot open {out_path}'
        self.last_frame = None
        self.total_frames = 0

    def _emit(self, frame):
        self.writer.write(frame)
        self.last_frame = frame
        self.total_frames += 1

    def _crossfade(self, first_frame, n=10):
        if self.last_frame is None:
            return
        for i in range(1, n + 1):
            a = i / (n + 1)
            blended = cv2.addWeighted(first_frame, a, self.last_frame, 1.0 - a, 0.0)
            self._emit(blended)

    def add_card(self, card_bgr, duration_s, fade=True):
        if fade:
            self._crossfade(card_bgr, 10)
        count = max(1, int(round(duration_s * OUT_FPS)))
        for _ in range(count):
            self._emit(card_bgr)

    def add_clip(self, path, speed=1.0, max_out_s=None, skip_start_s=0.0, speed_label=None, fade=True):
        p = Path(path)
        assert p.exists(), f'Missing clip: {p}'
        cap = cv2.VideoCapture(str(p))
        in_fps = cap.get(cv2.CAP_PROP_FPS) or 12.0
        n_in = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        start_f = int(skip_start_s * in_fps)
        in_dur = max(0.0, (n_in - start_f) / in_fps)
        out_dur = in_dur / speed
        if max_out_s is not None:
            out_dur = min(out_dur, max_out_s)
        n_out = max(1, int(round(out_dur * OUT_FPS)))

        first = True
        cur_idx = -1
        cur_raw = None
        cur_out = None
        # Sequential advance is ~30x faster than random H.264 seeking
        for _ in range(start_f):
            ok, _ = cap.read()
            if not ok:
                break
            cur_idx += 1
        for i in range(n_out):
            t_in = skip_start_s + (i / OUT_FPS) * speed
            target_idx = min(n_in - 1, max(0, int(round(t_in * in_fps))))
            while cur_idx < target_idx:
                ok, fr = cap.read()
                if not ok or fr is None:
                    break
                cur_raw = fr
                cur_idx += 1
                cur_out = stamp_speed_badge(cur_raw, speed_label) if speed_label else cur_raw
            if cur_out is None:
                continue
            if first and fade:
                self._crossfade(cur_out, 10)
                first = False
            self._emit(cur_out)
        cap.release()

    def close(self):
        self.writer.release()
        dur = self.total_frames / OUT_FPS
        sz = self.out_path.stat().st_size / (1024 * 1024)
        print(f'[video] {self.out_path.name}: {self.total_frames} frames, {dur:.1f}s ({dur/60:.2f} min), {sz:.2f} MiB')
        return dur, sz


def clip_duration(path):
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS) or 12.0
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    return n / fps


def build_full_demo():
    # Compute smart speed for mission clip so it fits ~48-55 s cleanly
    e_dur = clip_duration(RAW / 'clip_e_mission.mp4')
    e_speed = max(1.0, round(e_dur / 52.0, 1)) if e_dur > 55.0 else 1.0
    e_label = f'{e_speed:.1f}x SPEED' if e_speed >= 1.2 else None
    print(f'[plan] clip_e_mission raw={e_dur:.1f}s -> speed={e_speed:.1f}x (badge={e_label})')

    v = VideoAssembler(DEMO / 'Atlas_AMR_Demo.mp4')
    v.add_card(make_intro_card(), 7.0, fade=False)
    v.add_card(make_architecture_card(), 7.0)
    v.add_clip(RAW / 'clip_a_description.mp4', speed=1.0, max_out_s=15.0)
    v.add_clip(RAW / 'clip_b_gazebo.mp4', speed=1.0, max_out_s=20.0)
    v.add_clip(RAW / 'clip_c1_slam.mp4', speed=1.25, max_out_s=20.0, speed_label='1.25x SPEED')
    v.add_clip(RAW / 'clip_c2_amcl.mp4', speed=1.0, max_out_s=12.0)
    v.add_clip(RAW / 'clip_d_nav2.mp4', speed=1.0, max_out_s=18.0)
    v.add_clip(RAW / 'clip_e_mission.mp4', speed=e_speed, max_out_s=54.0, speed_label=e_label)
    v.add_clip(RAW / 'clip_f_safety.mp4', speed=1.0, max_out_s=28.0)
    v.add_card(make_results_card(), 12.0)
    v.add_card(make_limitations_credits_card(), 9.0)
    return v.close()


def build_short_demo():
    e_dur = clip_duration(RAW / 'clip_e_mission.mp4')
    e_speed = max(2.0, round(e_dur / 15.0, 1))
    v = VideoAssembler(DEMO / 'Atlas_AMR_Short_Demo.mp4')
    v.add_card(make_intro_card(), 4.5, fade=False)
    v.add_clip(RAW / 'clip_b_gazebo.mp4', speed=1.5, max_out_s=7.0, skip_start_s=2.0, speed_label='1.5x SPEED')
    v.add_clip(RAW / 'clip_c1_slam.mp4', speed=2.5, max_out_s=8.0, speed_label='2.5x SPEED')
    v.add_clip(RAW / 'clip_d_nav2.mp4', speed=1.8, max_out_s=7.5, speed_label='1.8x SPEED')
    v.add_clip(RAW / 'clip_e_mission.mp4', speed=e_speed, max_out_s=14.0, speed_label=f'{e_speed:.1f}x SPEED')
    v.add_clip(RAW / 'clip_f_safety.mp4', speed=2.0, max_out_s=7.5, skip_start_s=4.0, speed_label='2.0x SPEED')
    v.add_card(make_results_card(), 5.5)
    return v.close()


def main():
    make_thumbnail()
    build_full_demo()
    build_short_demo()


if __name__ == '__main__':
    main()
