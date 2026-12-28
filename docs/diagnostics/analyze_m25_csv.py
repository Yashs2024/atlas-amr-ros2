#!/usr/bin/env python3
"""Independent analysis of docs/results/m25_motion_2026-12-28.csv and raw logs.

Calculates per-maneuver rest-to-rest odometry vs Gazebo ground-truth errors
with proper yaw angle unwrapping, and summarizes drift, pitch, and wheel rates.
"""

import csv
import json
import math
from pathlib import Path


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def analyze_segments(rows, col_map):
    segs = []
    for r in rows:
        key = (r.get("run", col_map["default_run"]), r["phase"])
        if not segs or segs[-1][0] != key:
            segs.append((key, [r]))
        else:
            segs[-1][1].append(r)

    results = []
    i = 0
    while i < len(segs):
        (run, phase), seg = segs[i]
        # Pair <move> with <move>_stop for true rest-to-rest maneuver span
        if (
            i + 1 < len(segs)
            and segs[i + 1][0] == (run, f"{phase}_stop")
        ):
            prev_r = segs[i - 1][1][-1] if i > 0 else seg[0]
            stop_seg = segs[i + 1][1]
            combined = [prev_r] + seg + stop_seg
            t_col = col_map["t"]
            ox_c, oy_c, oyaw_c = col_map["ox"], col_map["oy"], col_map["oyaw"]
            gx_c, gy_c, gyaw_c = col_map["gx"], col_map["gy"], col_map["gyaw"]
            v_c, w_c, pitch_c = col_map["v"], col_map["w"], col_map["pitch"]

            odxy = math.hypot(
                float(combined[-1][ox_c]) - float(combined[0][ox_c]),
                float(combined[-1][oy_c]) - float(combined[0][oy_c]),
            )
            gdxy = math.hypot(
                float(combined[-1][gx_c]) - float(combined[0][gx_c]),
                float(combined[-1][gy_c]) - float(combined[0][gy_c]),
            )
            odyaw = sum(
                wrap_angle(float(combined[j][oyaw_c]) - float(combined[j - 1][oyaw_c]))
                for j in range(1, len(combined))
            )
            gdyaw = sum(
                wrap_angle(float(combined[j][gyaw_c]) - float(combined[j - 1][gyaw_c]))
                for j in range(1, len(combined))
            )
            gx_span = max(float(x[gx_c]) for x in combined) - min(
                float(x[gx_c]) for x in combined
            )
            gy_span = max(float(x[gy_c]) for x in combined) - min(
                float(x[gy_c]) for x in combined
            )
            drift_span = math.hypot(gx_span, gy_span)
            max_pitch_deg = (
                max(abs(float(x[pitch_c])) for x in combined) * 180.0 / math.pi
            )
            dt_move = float(seg[-1][t_col]) - float(prev_r[t_col])
            dt_stop = float(combined[-1][t_col]) - float(seg[-1][t_col])

            dxy_err = odxy - gdxy
            dxy_pct = (dxy_err / gdxy * 100.0) if gdxy > 0.01 else float("nan")
            dyaw_err = odyaw - gdyaw
            dyaw_pct = (
                ((abs(odyaw) - abs(gdyaw)) / abs(gdyaw) * 100.0)
                if abs(gdyaw) > 0.05
                else float("nan")
            )
            results.append(
                {
                    "run": run,
                    "maneuver": phase,
                    "dt_move": dt_move,
                    "dt_stop": dt_stop,
                    "odom_dxy": odxy,
                    "gt_dxy": gdxy,
                    "dxy_err": dxy_err,
                    "dxy_pct": dxy_pct,
                    "odom_dyaw": odyaw,
                    "gt_dyaw": gdyaw,
                    "dyaw_err": dyaw_err,
                    "dyaw_mag_pct": dyaw_pct,
                    "gt_xy_span": drift_span,
                    "max_pitch_deg": max_pitch_deg,
                    "end_v": float(combined[-1][v_c]),
                    "end_w": float(combined[-1][w_c]),
                }
            )
            i += 2
        else:
            i += 1
    return results


def print_table(title, results):
    print(f"\n=== {title} ===")
    hdr = (
        f"{'run':15s} {'maneuver':14s} {'dt_m+s':12s} "
        f"{'odom_dxy':>8s} {'gt_dxy':>8s} {'dxy%':>7s} "
        f"{'odom_dyaw':>9s} {'gt_dyaw':>9s} {'dyaw_err':>9s} {'|dyaw|%':>8s} "
        f"{'xy_span':>8s} {'pitch_deg':>10s}"
    )
    print(hdr)
    print("-" * len(hdr))
    for r in results:
        dt_str = f"{r['dt_move']:5.2f}+{r['dt_stop']:4.2f}"
        print(
            f"{r['run']:15s} {r['maneuver']:14s} {dt_str:12s} "
            f"{r['odom_dxy']:8.5f} {r['gt_dxy']:8.5f} {r['dxy_pct']:7.3f} "
            f"{r['odom_dyaw']:9.5f} {r['gt_dyaw']:9.5f} {r['dyaw_err']:9.5f} "
            f"{r['dyaw_mag_pct']:8.3f} {r['gt_xy_span']:8.5f} {r['max_pitch_deg']:10.7f}"
        )


def main():
    csv_path = Path("/home/yash_surve/amr_ws/docs/results/m25_motion_2026-12-28.csv")
    csv_rows = list(csv.DictReader(csv_path.open()))
    csv_map = {
        "default_run": "",
        "t": "sim_s",
        "ox": "odom_x_m",
        "oy": "odom_y_m",
        "oyaw": "odom_yaw_rad",
        "gx": "world_x_m",
        "gy": "world_y_m",
        "gyaw": "world_yaw_rad",
        "v": "odom_v_mps",
        "w": "odom_w_radps",
        "pitch": "pitch_rad",
    }
    res_csv = analyze_segments(csv_rows, csv_map)
    print_table(f"Rest-to-rest analysis of {csv_path.name} ({len(csv_rows)} rows)", res_csv)

    raw_dir = Path("/tmp/atlas-m25.ziHvLkar")
    raw_map = {
        "default_run": "direct",
        "t": "t",
        "ox": "ox",
        "oy": "oy",
        "oyaw": "oyaw",
        "gx": "gx",
        "gy": "gy",
        "gyaw": "gyaw",
        "v": "v",
        "w": "w",
        "pitch": "pitch",
    }
    if (raw_dir / "raw.json").exists():
        raw_rows = json.loads((raw_dir / "raw.json").read_text())
        print_table("raw.json", analyze_segments(raw_rows, raw_map))
    if (raw_dir / "teleop_raw.json").exists():
        teleop_map = dict(raw_map, default_run="keyboard_repeat")
        teleop_rows = json.loads((raw_dir / "teleop_raw.json").read_text())
        print_table("teleop_raw.json", analyze_segments(teleop_rows, teleop_map))


if __name__ == "__main__":
    main()
