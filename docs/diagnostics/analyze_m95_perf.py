#!/usr/bin/env python3
"""Analyze M9.5 A/B/C/D performance trials and generate summary, stability report, and plot."""

import csv
import json
import statistics
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path('/home/yash_surve/amr_ws')
RES = ROOT / 'docs' / 'results'
CSV_IN = RES / 'm95_performance_trials.csv'

rows = list(csv.DictReader(CSV_IN.open('r', encoding='utf-8')))
cfg_labels = {
    'A': 'A: Headless\nRViz Off',
    'B': 'B: Headless\nRViz On',
    'C': 'C: Gz GUI\nRViz Off',
    'D': 'D: Gz GUI\nRViz On',
}
cfg_order = ['A', 'B', 'C', 'D']

summary = {
    'milestone': 'M9.5',
    'date': '2026-12-29',
    'm94_baseline_commit': 'c926640',
    'machine': {
        'cpu_model': 'AMD Ryzen 5 5500U with Radeon Graphics',
        'physical_cores': 6,
        'logical_cpus': 12,
        'wsl_ram_total_mib': 7619,
        'wsl_swap_total_mib': 2048,
        'os': 'Ubuntu 24.04.4 LTS (WSL2)',
        'kernel': '6.6.87.2-microsoft-standard-WSL2',
        'ros_distro': 'jazzy',
        'gazebo': 'Gazebo Harmonic (version 8)',
        'display_env': 'DISPLAY=:0, WAYLAND_DISPLAY=wayland-0 (WSLg active)',
        'render_engine': 'ogre2 (warehouse.sdf)',
    },
    'simulation_config': {
        'physics_max_step_size_s': 0.001,
        'physics_target_rtf': 1.0,
        'lidar_type': 'gpu_lidar',
        'lidar_update_rate_sim_hz': 10,
        'lidar_samples': 360,
        'lidar_range_m': [0.12, 8.0],
        'lidar_resolution_m': 0.01,
        'odom_joint_pub_hz': 25,
        'nav2_controller_hz': 10.0,
        'guard_control_hz': 20.0,
        'guard_scan_timeout_wall_s': 0.50,
    },
    'methodology': {
        'workload': '20 s wall-clock steady-state alternating +/-0.12 m/s via /cmd_vel_requested through velocity_guard after /initialpose and full 7-node lifecycle activation',
        'trials_per_config': 3,
        'sampling_interval_s': 1.0,
        'memory_distinction': 'Whole-WSL memory (MemTotal - MemAvailable) recorded separately from Atlas process-tree VmRSS sum.',
    },
    'plan_rtf_reference': 0.55,
    'configs': {},
}

for c in cfg_order:
    sub = [r for r in rows if r['config'] == c and r['ok'] == 'True']
    def vals(k):
        return [float(r[k]) for r in sub]
    def st(k):
        v = vals(k)
        return {
            'n': len(v),
            'mean': round(statistics.mean(v), 4),
            'median': round(statistics.median(v), 4),
            'sd': round(statistics.stdev(v), 4) if len(v) >= 2 else 0.0,
            'min': round(min(v), 4),
            'max': round(max(v), 4),
        }
    summary['configs'][c] = {
        'label': cfg_labels[c].replace('\n', ' '),
        'gui': sub[0]['gui'],
        'rviz': sub[0]['rviz'],
        'trials_ok': len(sub),
        'rtf': st('rtf'),
        'scan_hz_wall': st('scan_hz_wall'),
        'max_scan_gap_ms': st('max_scan_gap_ms'),
        'startup_wall_s': st('startup_wall_s'),
        'shutdown_wall_s': st('shutdown_wall_s'),
        'cpu_sys_avg_pct': st('cpu_sys_avg_pct'),
        'cpu_tree_avg_pct': st('cpu_tree_avg_pct'),
        'wsl_mem_peak_mb': st('wsl_mem_peak_mb'),
        'tree_rss_peak_mb': st('tree_rss_peak_mb'),
        'guard_scan_stale_events_total': sum(int(r['guard_scan_stale_events']) for r in sub),
        'controller_missed_warnings_total': sum(int(r['controller_missed_warnings']) for r in sub),
        'cmd_vel_ownership_all_ok': all(r['cmd_vel_ownership_ok'] == 'True' for r in sub),
        'guard_shutdown_zero_all_ok': all(r['guard_shutdown_zero_logged'] == 'True' for r in sub),
        'shutdown_rc_all_zero': all(int(r['shutdown_rc']) == 0 for r in sub),
        'survivors_total': sum(int(r['survivors']) for r in sub),
    }

(RES / 'm95_performance_summary.json').write_text(json.dumps(summary, indent=2) + '\n')

stability = {
    'milestone': 'M9.5',
    'm94_baseline_commit': 'c926640',
    'scan_stale_investigation': {
        'episode': 'ep_07',
        'status': 'confirmed_mechanism_suspected_wsl2_cpu_stall',
        'configured_scan_timeout_s': 0.50,
        'clock_domain': 'Steady monotonic wall clock (20 Hz guard timer in src/amr_safety/src/guard_logic.cpp:495)',
        'evidence': [
            '1798560472.014562: velocity_guard entered FAULT (SCAN_STALE) while navigating station_b at ep_07 RTF=0.501.',
            '1798560472.130246: controller_server logged "Control loop missed its desired rate of 10.0000 Hz" (simultaneous stall).',
            '1798560473.009168: velocity_guard recovered cleanly (WAITING_FOR_FRESH_CMD -> NORMAL ZERO_CMD) ~0.99 s later.',
            'M9.5 measured max wall-time scan gaps even without heavy navigation load: A=441.96 ms, B=478.21 ms, C=388.42 ms, D=486.46 ms (only 13.5-58.0 ms below the 500.0 ms wall-time watchdog).',
        ],
        'threshold_changed': False,
        'rationale': 'scan_timeout_s kept at 0.50 s per fail-safe policy; never weaken safety watchdogs to mask WSL2 scheduling stalls.',
    },
    'shutdown_investigations': {
        'ep_10_lifecycle_manager_sigkill': {
            'origin': 'Upstream ROS 2 Jazzy nav2_lifecycle_manager',
            'classification': 'forced_termination_not_graceful',
            'evidence': 'process[lifecycle_manager-13] failed to terminate 10.0 s after SIGTERM and escalated to SIGKILL (-9); 0 survivors remained.',
            'm95_retest': '12/12 M9.5 trials exited rc=0 with 0 survivors and guard shutdown zero logged.',
        },
        'fault_planner_server_sigabrt': {
            'origin': 'Upstream ROS 2 Jazzy nav2_planner / class_loader',
            'classification': 'upstream_mid_activation_abort',
            'evidence': 'In F2/F3/F2_145/F3_144 (no /initialpose), SIGINT arrived while planner_server was blocked inside on_activate waiting for map->base_link; global_costmap failed transition 3, class_loader warned about live heap objects, and std::terminate() raised SIGABRT (-6).',
            'note': 'Never occurred in ep_01..ep_10 or any of the 12 M9.5 initialized trials.',
        },
    },
    'm94_original_results_preserved': True,
    'production_code_modified': False,
    'recommendation': 'Use Config A (mode:=navigation|mission gui:=false rviz:=false) for headless benchmarks and reliable autonomy; use Config B (gui:=false rviz:=true) for interactive demos when needed (expect ~0.35 RTF and higher SCAN_STALE risk on Ryzen 5 5500U WSL2).',
}
(RES / 'm95_stability_report.json').write_text(json.dumps(stability, indent=2) + '\n')

# Plot 2x2 comparison figure
fig, axes = plt.subplots(2, 2, figsize=(11.2, 7.6), dpi=140)
x = np.arange(len(cfg_order))
labels = [cfg_labels[c] for c in cfg_order]
palette = ['#2ca02c', '#1f77b4', '#ff7f0e', '#d62728']

# 1. RTF
ax = axes[0, 0]
rtf_means = [summary['configs'][c]['rtf']['mean'] for c in cfg_order]
rtf_sds = [summary['configs'][c]['rtf']['sd'] for c in cfg_order]
bars = ax.bar(x, rtf_means, yerr=rtf_sds, capsize=5, color=palette, alpha=0.88, edgecolor='#222')
ax.axhline(0.55, color='#333333', linestyle='--', linewidth=1.3, label='PLAN.md RTF ref (0.55)')
for b, m in zip(bars, rtf_means):
    ax.text(b.get_x() + b.get_width() / 2, m + 0.025, f'{m:.3f}', ha='center', va='bottom', fontsize=8.5)
ax.set_xticks(x, labels, fontsize=8.5)
ax.set_ylabel('Real-Time Factor (sim s / wall s)')
ax.set_ylim(0, 0.72)
ax.set_title('Simulation RTF (n=3 per config, mean ± SD)')
ax.legend(fontsize=8)
ax.grid(axis='y', linestyle=':', alpha=0.45)

# 2. Max LaserScan gap vs 500 ms watchdog
ax = axes[0, 1]
gap_means = [summary['configs'][c]['max_scan_gap_ms']['mean'] for c in cfg_order]
gap_maxs = [summary['configs'][c]['max_scan_gap_ms']['max'] for c in cfg_order]
ax.bar(x, gap_means, color=palette, alpha=0.85, edgecolor='#222', label='Mean max gap')
ax.scatter(x, gap_maxs, color='#111111', zorder=5, s=45, label='Worst trial gap')
ax.axhline(500.0, color='#b22222', linestyle='--', linewidth=1.5, label='scan_timeout_s (500 ms)')
for xi, mx in zip(x, gap_maxs):
    ax.text(xi, mx + 12, f'{mx:.0f} ms', ha='center', va='bottom', fontsize=8)
ax.set_xticks(x, labels, fontsize=8.5)
ax.set_ylabel('Max Wall-Time Scan Gap [ms]')
ax.set_ylim(0, 580)
ax.set_title('LaserScan Inter-Arrival Gap vs Watchdog')
ax.legend(fontsize=8, loc='lower right')
ax.grid(axis='y', linestyle=':', alpha=0.45)

# 3. Memory: Process-tree RSS vs Whole-WSL RAM
ax = axes[1, 0]
w = 0.36
tree_p = [summary['configs'][c]['tree_rss_peak_mb']['mean'] for c in cfg_order]
wsl_p = [summary['configs'][c]['wsl_mem_peak_mb']['mean'] for c in cfg_order]
b1 = ax.bar(x - w / 2, tree_p, width=w, color='#4c78a8', edgecolor='#222', label='Atlas process-tree VmRSS')
b2 = ax.bar(x + w / 2, wsl_p, width=w, color='#bab0ac', edgecolor='#222', label='Whole-WSL RAM used')
for b, m in zip(b1, tree_p):
    ax.text(b.get_x() + b.get_width() / 2, m + 70, f'{m:.0f}', ha='center', fontsize=7.5)
for b, m in zip(b2, wsl_p):
    ax.text(b.get_x() + b.get_width() / 2, m + 70, f'{m:.0f}', ha='center', fontsize=7.5)
ax.set_xticks(x, labels, fontsize=8.5)
ax.set_ylabel('Peak Memory [MiB]')
ax.set_ylim(0, 5200)
ax.set_title('Peak Memory: Process Tree vs Whole WSL (7619 MiB total)')
ax.legend(fontsize=8)
ax.grid(axis='y', linestyle=':', alpha=0.45)

# 4. Atlas Process-tree CPU (%)
ax = axes[1, 1]
cpu_m = [summary['configs'][c]['cpu_tree_avg_pct']['mean'] for c in cfg_order]
cpu_sd = [summary['configs'][c]['cpu_tree_avg_pct']['sd'] for c in cfg_order]
bars = ax.bar(x, cpu_m, yerr=cpu_sd, capsize=5, color=palette, alpha=0.88, edgecolor='#222')
for b, m in zip(bars, cpu_m):
    ax.text(b.get_x() + b.get_width() / 2, m + 20, f'{m:.0f}%', ha='center', va='bottom', fontsize=8.5)
ax.set_xticks(x, labels, fontsize=8.5)
ax.set_ylabel('CPU Utilization [% of 1 core, max 1200%]')
ax.set_ylim(0, 1000)
ax.set_title('Atlas Process-Tree CPU Usage (12 logical CPUs)')
ax.grid(axis='y', linestyle=':', alpha=0.45)

fig.suptitle('Atlas AMR M9.5 — WSL2 Performance Comparison (AMD Ryzen 5 5500U, n=12 trials)', fontsize=12)
fig.tight_layout(rect=[0, 0, 1, 0.96])
fig.savefig(RES / 'm95_performance_comparison.png')

# Markdown report
lines = [
    '# Atlas AMR M9.5 — WSL2 Performance & Stability Report',
    '',
    '**Baseline commit:** `c926640` (original M9.4 benchmark preserved untouched: 9/10 missions, 28/30 planned waypoints).',
    '',
    '## Host & Simulation Configuration',
    '- **CPU:** AMD Ryzen 5 5500U with Radeon Graphics (6 physical cores, 12 logical CPUs)',
    '- **WSL2 Memory:** 7619 MiB RAM, 2048 MiB swap | **OS/Kernel:** Ubuntu 24.04.4 LTS, `6.6.87.2-microsoft-standard-WSL2`',
    '- **Stack:** ROS 2 Jazzy, Gazebo Harmonic (v8), `ogre2` render engine, WSLg active (`DISPLAY=:0`, `WAYLAND_DISPLAY=wayland-0`)',
    '- **Rates:** physics `1 ms` step (target RTF `1.0`), `gpu_lidar` `10 Hz` sim (360 samples, `0.12–8.0 m`), DiffDrive/JointState `25 Hz`, Nav2 controller `10 Hz`, `velocity_guard` `20 Hz` (`scan_timeout_s = 0.50 s` wall)',
    '',
    '## Controlled A/B/C/D Performance Comparison (n = 3 trials each, 20 s workload)',
    '',
    '| Config | GUI / RViz | RTF mean (SD) | Scan Hz (wall) | Max scan gap ms (worst) | Tree RSS peak MiB | Whole-WSL peak MiB | Tree CPU % | Shutdown rc=0 / surv |',
    '| --- | --- | --- | --- | --- | --- | --- | --- | --- |',
]
for c in cfg_order:
    d = summary['configs'][c]
    lines.append(
        f'| **{c}** | {d["gui"]} / {d["rviz"]} | {d["rtf"]["mean"]:.3f} ({d["rtf"]["sd"]:.3f}) | '
        f'{d["scan_hz_wall"]["mean"]:.2f} | {d["max_scan_gap_ms"]["mean"]:.1f} ({d["max_scan_gap_ms"]["max"]:.1f}) | '
        f'{d["tree_rss_peak_mb"]["mean"]:.1f} | {d["wsl_mem_peak_mb"]["mean"]:.1f} | '
        f'{d["cpu_tree_avg_pct"]["mean"]:.1f}% | {d["trials_ok"]}/3 (`rc=0`) / {d["survivors_total"]} |'
    )
lines += [
    '',
    '![M9.5 WSL2 Performance Comparison](m95_performance_comparison.png)',
    '',
    '## Root-Cause Investigations',
    '1. **`ep_07` `SCAN_STALE` (confirmed mechanism, suspected transient WSL2 CPU stall):** `velocity_guard` checks steady monotonic wall-clock `scan_age_s > 0.50 s` (`src/amr_safety/src/guard_logic.cpp:495`). In `ep_07`, `SCAN_STALE` tripped at `1798560472.015`, `controller_server` logged a missed loop `116 ms` later, and the guard recovered `0.99 s` later. Even in headless Config A (`mean RTF = 0.522`), wall-time scan rate is only `~5.2 Hz` and worst gap hit `441.96 ms` — leaving minimal headroom under `500 ms` (`486.46 ms` in Config D). **`scan_timeout_s` was NOT increased** to preserve fail-safe stopping.',
    '2. **`ep_10` `lifecycle_manager` `SIGKILL (-9)`:** Upstream ROS 2 Jazzy `nav2_lifecycle_manager` exceeded the `10.0 s` `SIGTERM` grace window during concurrent shutdown. Classified honestly as forced termination (not graceful). Zero survivors remained. All `12/12` M9.5 trials exited `rc=0`.',
    '3. **`planner_server` `SIGABRT (-6)` in F2/F3:** Upstream ROS 2 Jazzy `nav2_planner` / `class_loader` abort when `SIGINT` interrupts `planner_server` while blocked inside `on_activate` waiting for `map->base_link` (uninitialized AMCL). Never occurred in any initialized trial (`ep_01`–`ep_10` or M9.5 `12/12`).',
    '',
    '## Recommended Launch Configuration',
    '- **Headless benchmarking & reliable autonomy:** `ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=false rviz:=false` (Config A: `RTF 0.522`, `1018 MiB` tree RSS, lowest `SCAN_STALE` risk).',
    '- **Interactive demo with RViz:** `mode:=navigation gui:=false rviz:=true` (Config B: `RTF 0.351`, `1301 MiB` tree RSS). Avoid full Gazebo GUI + RViz (Config D: `RTF 0.304`, `1874 MiB`, `max_scan_gap = 486.5 ms`) during strict watchdog validation.',
    '',
    '## Limitations',
    '- Only Config A approaches the `PLAN.md` `0.55` RTF target (`0.522` mean; `2/3` trials `>= 0.55`). B/C/D fall below `0.55` on Ryzen 5 5500U WSL2.',
    '- No production robot/nav/safety code was modified; M9.4 `9/10` (`90.0%`) remains the official benchmark baseline.',
    '- Simulation-only validation without Gazebo contact sensors.',
]
(RES / 'm95_performance_report.md').write_text('\n'.join(lines) + '\n')
print('M9.5 analysis complete')
