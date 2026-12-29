#!/usr/bin/env python3
"""Generate M8.6 visual evidence plot overlaying warehouse.pgm and GT trajectories."""

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from PIL import Image
import yaml

ROOT = Path('/home/yash_surve/amr_ws')
MAP_YAML = ROOT / 'src' / 'amr_navigation' / 'maps' / 'warehouse.yaml'
RES = ROOT / 'docs' / 'results'
OUT_IMG = ROOT / 'docs' / 'images' / 'm86_mission_trajectory.png'

meta = yaml.safe_load(MAP_YAML.read_text())
pgm_path = MAP_YAML.parent / meta['image']
img = np.array(Image.open(pgm_path))
res = float(meta['resolution'])
ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
h, w = img.shape
extent = [ox, ox + w * res, oy, oy + h * res]


def load_traj(path):
    xs, ys, wids = [], [], []
    with path.open('r', encoding='utf-8') as f:
        for r in csv.DictReader(f):
            xs.append(float(r['x_m']))
            ys.append(float(r['y_m']))
            wids.append(r['waypoint_id'])
    return np.array(xs), np.array(ys), wids


nom_x, nom_y, nom_w = load_traj(RES / 'm86_nominal_trajectory.csv')
flt_x, flt_y, _ = load_traj(RES / 'm86_fault_trajectory.csv')
nom_sum = json.loads((RES / 'm86_nominal_summary.json').read_text())
flt_sum = json.loads((RES / 'm86_fault_summary.json').read_text())

fig, ax = plt.subplots(figsize=(9.5, 6.8), dpi=140)
ax.imshow(img, cmap='gray', origin='upper', extent=extent, vmin=0, vmax=255, zorder=0)

colors = {'station_a': '#1f77b4', 'station_b': '#2ca02c', 'station_c': '#9467bd'}
labels_done = set()
for i in range(len(nom_x) - 1):
    wid = nom_w[i]
    c = colors.get(wid, '#555555')
    lbl = f'Nominal leg: {wid}' if wid in colors and wid not in labels_done else None
    if lbl:
        labels_done.add(wid)
    ax.plot(nom_x[i:i + 2], nom_y[i:i + 2], color=c, linewidth=2.3, label=lbl, zorder=2)

# Plot fault run trajectory
ax.plot(
    flt_x, flt_y, color='#d62728', linestyle='--', linewidth=2.0,
    label='Timeout/cancel run (8 s sim limit)', zorder=3,
)
ax.scatter([flt_x[-1]], [flt_y[-1]], color='#d62728', marker='X', s=110, zorder=5,
           label='Fault stop (|v|=0, |w|=0)')

# Plot start & station goals with 0.25 m tolerance circles
ax.scatter([nom_x[0]], [nom_y[0]], color='#ff7f0e', marker='o', s=75, zorder=5, label='Mission start')

for wid, info in nom_sum['ground_truth_stations'].items():
    gx, gy = info['goal_map']['x'], info['goal_map']['y']
    ax_x, ax_y = info['gt_aligned_map']['x'], info['gt_aligned_map']['y']
    circ = Circle((gx, gy), 0.25, fill=False, edgecolor='#111111',
                  linestyle=':', linewidth=1.3, zorder=4)
    ax.add_patch(circ)
    ax.scatter([gx], [gy], marker='*', s=150, color='#ffd700', edgecolor='#111111',
               linewidth=0.7, zorder=6)
    ax.scatter([ax_x], [ax_y], marker='o', s=45, color=colors[wid],
               edgecolor='#ffffff', linewidth=0.8, zorder=6)
    err_txt = (
        f'{wid}\nXY={info["gt_xy_error_m"]:.3f} m\n'
        f'Yaw={info["gt_yaw_error_rad"]:.3f} rad'
    )
    dx, dy = (-0.55, 0.35) if wid != 'station_c' else (0.20, 0.28)
    if wid == 'station_a':
        dx, dy = -0.35, 0.35
    ax.annotate(
        err_txt, (gx, gy), xytext=(gx + dx, gy + dy),
        fontsize=8, bbox=dict(boxstyle='round,pad=0.25', fc='white', ec='#444444', alpha=0.9),
        arrowprops=dict(arrowstyle='->', color='#444444', lw=0.8), zorder=7,
    )

ax.set_title(
    'Atlas AMR M8.6 — Autonomous 3-Station Mission & Timeout Cancel (Aligned Gazebo GT)\n'
    f'Nominal: 3/3 SUCCEEDED, RTF={nom_sum["performance"]["rtf"]}, '
    f'min_scan={nom_sum["collisions"]["min_scan_range_m"]} m | '
    f'Fault: CANCELED, stopped={flt_sum["stop_verification"]["stopped_below_0_015"]}',
    fontsize=10.5,
)
ax.set_xlabel('map X [m]')
ax.set_ylabel('map Y [m]')
ax.set_aspect('equal')
ax.grid(True, linestyle=':', alpha=0.35)
ax.legend(loc='lower left', fontsize=8, framealpha=0.92)
fig.tight_layout()
OUT_IMG.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT_IMG)
print(f'Saved {OUT_IMG}')
