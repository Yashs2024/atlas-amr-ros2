#!/usr/bin/env python3
"""Rebuild M9.4 statistics and plots from compact saved evidence, without ROS."""
import csv
import json
import os
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(os.environ.get('ATLAS_M94_OUTPUT', ROOT / 'docs/results')).resolve()
PROTOCOL = json.loads((ROOT / 'docs/results/m94_protocol.json').read_text())
STATIONS = yaml.safe_load((ROOT / PROTOCOL['waypoints_yaml']).read_text())['stations']
NAV_MAP = ROOT / PROTOCOL['map_yaml']
BLUE, GREEN, RED, GOLD = '#1b5585', '#137364', '#bd3938', '#af5709'


def read_csv(name):
    with (OUT / f'm94_{name}.csv').open(newline='') as stream:
        return list(csv.DictReader(stream))


def describe(values):
    data = np.array([float(x) for x in values if x not in (None, '')])
    if not data.size:
        return {'n': 0}
    assert np.all(np.isfinite(data))
    return dict(n=len(data), mean=float(np.mean(data)), median=float(np.median(data)),
                sd=float(np.std(data, ddof=1)) if len(data) > 1 else None,
                rmse=float(np.sqrt(np.mean(data**2))), p95=float(np.percentile(data, 95)),
                min=float(min(data)), max=float(max(data)))


def table(headers, rows):
    return '\n'.join('| ' + ' | '.join(map(str, row)) + ' |'
                     for row in [headers, ['---']*len(headers), *rows])


def ratio(a, b):
    return f'{a}/{b} ({100*a/b:.1f}%)' if b else 'unavailable'


def metric_table(stats):
    return table(['Metric', 'n', 'Mean', 'Median', 'SD', 'RMSE', 'P95', 'Min', 'Max'],
                 [[key, values['n']] + [f'{values[k]:.4f}' if values.get(k) is not None else '—'
                                      for k in ('mean', 'median', 'sd', 'rmse', 'p95', 'min', 'max')]
                  for key, values in stats.items()])


def save_plot(fig, name):
    fig.savefig(OUT / f'm94_{name}.png', dpi=150, facecolor='white')
    plt.close(fig)


def figures(episodes, goals, faults):
    ids = [r['episode_id'] for r in episodes]
    good = sum(r['success'] for r in episodes)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), layout='constrained')
    fig.suptitle(f'Atlas   /   Arrival errors against Gazebo     •     {len(goals)} attempts', fontsize=15)
    for ax, key, unit in zip(axes, ['gt_xy_error_m', 'gt_yaw_error_rad'], ['Position (m)', 'Absolute yaw (rad)']):
        for i, st in enumerate(STATIONS):
            rows = [r for r in goals if r['waypoint_id']==st['id'] and r[key]]
            delta = np.linspace(-.16, .16, len(rows))
            for j, r in enumerate(rows):
                ax.scatter(i+delta[j], float(r[key]), s=34, color=BLUE if r['result']=='SUCCEEDED' else RED)
            if rows:
                ax.hlines(np.median([float(r[key]) for r in rows]), i-.22, i+.22, color=GREEN, lw=2)
        ax.set_xticks(range(3), [s['id'].replace('station_', '').upper() for s in STATIONS])
        ax.set(xlim=(-.5, 2.5), ylim=(0, None), xlabel='Station', ylabel=unit)
        ax.axhline(.25, color=RED, ls='--', label='Acceptance limit')
        top = max(.29, ax.dataLim.ymax*1.13)
        if top > .75:
            ax.set_yscale('symlog', linthresh=.25)
            ax.set_yticks([0, .1, .25, .5, 1, 2])
            ax.yaxis.set_major_formatter(matplotlib.ticker.StrMethodFormatter('{x:g}'))
        ax.set_ylim(0, top)
        ax.scatter([], [], color=BLUE, label='Reached')
        ax.scatter([], [], color=RED, label='Unsuccessful')
        ax.plot([], [], color=GREEN, label='Median')
        ax.legend(fontsize=8, loc='upper center', ncol=2, bbox_to_anchor=(.5, -.14))
        ax.grid(axis='y', alpha=.22)
    save_plot(fig, 'accuracy')

    fig, axes = plt.subplots(2, 2, figsize=(11, 7.2), layout='constrained')
    fig.suptitle(f'Atlas   /   {len(ids)} nominal missions     •     {good} succeeded     •     {len(ids)-good} failed', fontsize=15)
    x = np.arange(len(ids))
    for ax, key, ylabel, color in zip(axes.flat[:3],
                ['wall_duration_s','rtf','peak_ram_pct'],
                ['Mission duration (s)','Real-time factor (sim / wall)','Peak WSL RAM used (%)'],
                [BLUE, GREEN, GOLD]):
        vals = [float(e[key] or 'nan') for e in episodes]
        if key == 'wall_duration_s':
            ax.bar(x-.2, vals, width=.4, color=color, label='Wall')
            ax.bar(x+.2, [float(e['sim_duration_s'] or 'nan') for e in episodes], width=.4, color=GREEN, label='Simulated')
            ax.legend(fontsize=8)
        else:
            ax.bar(x, vals, color=color)
        ax.set_xticks(x, [i[3:] for i in ids])
        for tick, episode in zip(ax.get_xticklabels(),episodes):
            if not episode['success']:
                tick.set_color(RED)
                tick.set_fontweight('bold')
        ax.set(xlabel='Episode', ylabel=ylabel)
        ax.grid(axis='y', alpha=.20)
    ax = axes[1,1]
    row = next((r for r in reversed(faults) if r['fault_id'].startswith('F3') and r['fault_to_zero_cmd_ms']),None)
    if row is None:
        raise ValueError('F3 zero measurement is required for the final report')
    metrics = ['fault_to_guard_diag_ms','fault_to_zero_cmd_ms','zero_cmd_to_settled_ms']
    vals = [float(row[k] or 'nan') for k in metrics]
    bars = ax.barh(['Last input → diag','Last input → zero','Zero → settled'], vals, color=[BLUE,GREEN,GOLD])
    ax.bar_label(bars, fmt='%.1f', padding=4)
    ax.set_xlim(0, max(600, np.nanmax(vals))*1.16)
    ax.set(xlabel='Observer elapsed time (ms)', title=f"Stale command • {row['fault_id']} (n=1)")
    ax.axvline(500, color=RED, ls='--', label='500 ms input watchdog')
    ax.legend(fontsize=8, loc='lower center', bbox_to_anchor=(.50, -.44))
    save_plot(fig, 'performance')

    fig, ax = plt.subplots(figsize=(10, 7.4), layout='constrained')
    meta = yaml.safe_load(NAV_MAP.read_text())
    raster = np.asarray(Image.open(NAV_MAP.parent / meta['image']))
    x0, y0, _ = meta['origin']
    ax.imshow(raster, extent=(x0, x0+raster.shape[1]*meta['resolution'], y0,
                              y0+raster.shape[0]*meta['resolution']), cmap='gray', origin='upper')
    for ep in episodes:
        name = ep['episode_id']
        path = OUT / 'm94_trajectories' / (name+'.csv')
        if not path.exists():
            continue
        points = read_csv('trajectories/'+name)
        ax.plot([float(r['x_m']) for r in points], [float(r['y_m']) for r in points],
                lw=1.2 if ep['success'] else 2.3, alpha=.62 if ep['success'] else 1,
                zorder=2 if ep['success'] else 5, color=BLUE if ep['success'] else RED)
        if not ep['success']:
            last = points[-1]
            ax.scatter(float(last['x_m']), float(last['y_m']), marker='X', s=95,
                       color=RED, edgecolors='white', zorder=7)
    for st in STATIONS:
        ax.scatter(st['x'],st['y'],marker='*',s=245,color='#fec344',edgecolor='#292e36',zorder=8)
        ax.annotate(st['id'], (st['x'],st['y']), xytext=(0,15), textcoords='offset points',ha='center')
    for status, color, count in [('Completed',BLUE,good),('Failed',RED,len(ids)-good)]:
        ax.plot([],[],color=color,label=f'{status} ({count})')
    ax.set(title='Atlas   /   Aligned Gazebo trajectories on the saved warehouse map',
           xlabel='Map X (m)', ylabel='Map Y (m)',aspect='equal')
    ax.legend(loc='upper left',fontsize=9)
    save_plot(fig, 'trajectories')


def geometry(episode):
    # M6.4 separating-axis test in the Gazebo world, excluding the temporary T6 box.
    from analyze_t6 import inverse, rects, robot_gap, transform
    registration = json.loads((ROOT / PROTOCOL['alignment_file']).read_text())['world_to_map']
    shift = inverse((registration['tx_m'], registration['ty_m'], registration['yaw_rad']))
    name = episode['episode_id']
    if not (OUT / 'm94_trajectories' / (name+'.csv')).exists():
        return {'samples': 0}
    rows = read_csv('trajectories/'+name)
    gaps = []
    for row in rows:
        x, y = transform((float(row['x_m']), float(row['y_m'])), shift)
        yaw = float(row['yaw_m']) + shift[2]
        gaps.append(min(robot_gap(x, y, yaw, obstacle) for obstacle in rects))
    times = np.array([float(row['sim_s']) for row in rows])
    return dict(samples=len(gaps), min_separation_m=round(min(gaps),5),
                sampled_intersections=sum(x<=0 for x in gaps),
                max_interval_sim_s=round(float(np.max(np.diff(times))),5))


def report(s, attempts, valid, goals, faults):
    count = len(valid)
    geometry = list(s['geometry'].values())
    saved = OUT == (ROOT / 'docs/results').resolve()
    lines = [
        '# Atlas M9.4 • Three-station navigation benchmark',
        f"**{ratio(s['successes'],count)} successful missions.** {len(attempts)} nominal launches, "
        f"{len(s['infrastructure'])} infrastructure exclusions. "
        f"Completed {s['completed']} of {s['planned']} planned goals and {s['dispatched']} dispatches.",
        f"Joint GT compliance was {ratio(s['compliant'],s['planned'])} planned, "
        f"{ratio(s['compliant'],s['dispatched'])} dispatched and {ratio(s['compliant'],s['completed'])} reached. "
        f"Retries per dispatch were {ratio(s['retries'],s['dispatched'])}. "
        f"Observed {s['cancellations']} cancellation status messages and {s['overlapping_goal_violations']} concurrent-goal observations.",
        f"TF estimates met the position limit in {s['estimated_xy_within_limit']}/{s['completed']} arrivals and both limits in {s['pose_limits_both']}/{s['completed']}. "
        f"The target is 80% mission success. The secondary RTF reference is 0.55. "
        f"{sum(float(e['rtf'] or 0)>=.55 for e in valid)}/{count} runs met the latter and {sum(float(e['peak_ram_pct'] or 100)<80 for e in valid)}/{count} stayed below 80% sampled RAM.",
        '## Nominal trials',
        table(['ID','Status','Goals','Sim s','Wall s','RTF','Path m','Peak MiB','Scan min m','XY / yaw max','Shutdown / survivors'],
              [[e['episode_id'],e['terminal_state'] or e['notes'],
                e['completed_waypoints']+'/'+e['planned_waypoints'],e['sim_duration_s'],e['wall_duration_s'],
                e['rtf'],e['path_length_m'],e['peak_ram_mb'],e['min_scan_range_m'],
                ' / '.join(str(max((float(g[k]) for g in goals if g['episode_id']==e['episode_id'] and g[k]),default='—'))
                           for k in ('gt_xy_error_m','gt_yaw_error_rad')),
                e['shutdown_rc']+' / '+e['survivors']] for e in attempts]),
        table(['Trial','Terminal reason','Cancellations','GT tail peak m/s','GT tail peak rad/s','Notes'],
              [[e['episode_id'], e['terminal_reason'], e['cancellations'], e['final_gt_v_mps'],
                e['final_gt_w_radps'], e['notes']] for e in attempts if not e.get('success')]),
        '## Arrival accuracy',
        'Errors use metres and radians. GT is registered Gazebo ground truth. Estimates are the mission manager’s AMCL-backed map-to-base TF errors. Localization columns compare the latest observed AMCL pose against sampled GT at arrival.',
        table(['Episode','Station','Result','GT XY','GT yaw','TF XY','TF yaw','Localization XY','Localization yaw','Both GT limits'],
              [[r['episode_id'],r['waypoint_id'],r['result'],r['gt_xy_error_m'],r['gt_yaw_error_rad'],
                r['amcl_est_xy_error_m'],r['amcl_est_yaw_error_rad'],r['loc_xy_error_m'],r['loc_yaw_error_rad'],
                'Pass' if r['xy_pass']==r['yaw_pass']=='True' else 'Fail or unavailable'] for r in goals]),
        'Reached goals only. The JSON also includes all available terminal samples, including unsuccessful attempts.',
        metric_table(s['goal_errors']),
        '## Runtime and resources', metric_table(s['resources']),
        '## Safety and shutdown',
        f"Observed {s['lidar_events_lt_0_14m']} scan messages below 0.14 m and {s['ownership_violations']} ownership violations. "
        f"Measured final command and GT stop checks passed in {len(s['clean_stop'])}/{count}. "
        f"Shutdown exceptions by launch exit or survivors: {s['shutdown_failures'] or 'none'}.",
        f"Across {sum(x['samples'] for x in geometry)} trajectory samples, the M6 separating-axis test found "
        f"{sum(x.get('sampled_intersections',0) for x in geometry)} sampled intersections with the static warehouse. "
        f"Minimum sampled separating-axis gap {min(x['min_separation_m'] for x in geometry if x['samples']):.4f} m. "
        f"Maximum GT interval {max(x['max_interval_sim_s'] for x in geometry if x['samples']):.3f} simulation seconds. "
        "These checks can miss between-sample contacts. LiDAR range measures distance from the sensor, not body clearance.",
        '## Fault checks outside the denominator',
        table(['Run','Observed state','Reason','Goals','Check','Shutdown / survivors'],
              [[r['fault_id'],r['terminal_state'],r['terminal_reason'],r['goals_dispatched'],
                r['pass_check'],r['shutdown_rc']+' / '+r['survivors']] for r in faults]),
        'F1 uses an 8 s simulation timeout and a 25 s wall bound. The original CSV shows a single canceled goal. F2 withheld initialization. Its original evidence records a zero command maximum. Its GT speed fields were placeholders, so independent physical motion is unverified for that attempt.',
        table(['Trial','Watchdog ms','Input to diagnostic ms','Input to zero ms','Excess over watchdog ms','Zero to settled ms','Stop m'],
              [[r['fault_id'],r['configured_watchdog_ms'],r['fault_to_guard_diag_ms'],r['fault_to_zero_cmd_ms'],
                r['watchdog_overhead_ms'],r['zero_cmd_to_settled_ms'] or 'unavailable',r['stop_distance_m']]
               for r in faults if r['fault_id'].startswith('F3')]),
        'F3 stops the 0.20 m/s request and leaves velocity_guard as the sole final publisher. The original differencing discarded adjacent pose samples spaced under 20 ms and could report default zero peaks. The repeat accumulates samples over ≥20 ms and requires speed below 0.015 m/s and 0.015 rad/s through a final interval of ≥0.4 simulation seconds. Observer intervals use monotonic wall time. Guard diagnostics publish on transitions. The guard publishes the command before the diagnostic. Subtracting their receipt timestamps gives delivery order, not internal processing time.',
        '## Protocol and interpretation',
        'The [frozen protocol](m94_protocol.json) records the source tree, domains, timeouts and denominators. Each fresh headless warehouse uses mission mode with automatic dispatch disabled. The runner registers the spawn using M5, waits for clock, GT, TF and seven active lifecycle nodes, then nudges through the guard until combined XY and yaw sigmas are each ≤0.30. The manager loads the station YAML in order. A planner failure or timeout after invocation stays in the denominator.',
        'The pre-existing M5 transform was fitted once to warehouse perimeter faces independently of AMCL. No fit per episode. GT is sampled about every 0.2 wall seconds, with extra settling samples. Position is planar Euclidean distance and yaw is the absolute shortest angle. The nearest Gazebo sample to the goal end stamp supplies GT. AMCL updates depend on motion, so the last pose can be older. The localization columns are asynchronous snapshots.',
        'Mission timing starts at manager invocation and includes the drain window. RTF is simulated divided by monotonic wall time. The path sums consecutive sampled XY steps under 0.5 m. RAM is sampled every two wall seconds and covers WSL memory use, including other processes. Ownership checks use the same interval. Metrics exclude the convergence nudge.',
        'Statistics omit missing numeric measurements and show n. SD uses n−1 and P95 uses linear interpolation. The route, spawn and warehouse are fixed. Randomness uses simulator and localization defaults. These simulation trials have a small sample size and do not establish production reliability. Jazzy skips five amr_safety cppcheck checks due to the upstream 2.13.0 performance exclusion.',
        '## Reproduction',
        'From the workspace root, use a clean Jazzy shell and a built overlay. The runner resumes by ID. Use a fresh evidence directory for an independent series.',
        '```bash\nsource /opt/ros/jazzy/setup.bash\nsource install/setup.bash\n# For a new series, set ATLAS_M94_OUTPUT to a fresh absolute directory.\npython3 docs/diagnostics/diag_m94_benchmark.py --only nominal --episodes 10\npython3 docs/diagnostics/diag_m94_benchmark.py --only faults\npython3 docs/diagnostics/diag_m94_benchmark.py --only faults --repeat-f2\npython3 docs/diagnostics/diag_m94_benchmark.py --only faults --repeat-f3\npython3 docs/diagnostics/analyze_m94_benchmark.py\n```',
        '[Accuracy](m94_accuracy.png) · [Performance](m94_performance.png) · [Trajectories](m94_trajectories.png) · [Summary](m94_benchmark_summary.json)',
    ]
    lines.extend(['## Evidence notes',
        'Position / orientation and localization metrics use recorded rounded terminal samples. '
        'Maximum absolute arrival timestamp mismatch was %.4f simulated seconds. Ground-truth velocities in the episode table are the maximum over the recorded end window, not instantaneous last-sample speeds.' % s['timing_offset_abs_s']['max'],
        'The real-time factor is an observation of these runs. A fast simulation cannot establish navigation accuracy, and a slow run can still complete correctly. A scan-staleness transition does not identify the cause of the scan delay.',
        'All ten nominal launchers and five fault launches reported zero survivors. Child exit codes distinguish group SIGINT (−2) from crashes and escalations. Episode 10 required SIGKILL for lifecycle_manager after SIGINT and SIGTERM timed out. The initial F2 and F3 trials and both follow-ups logged planner_server SIGABRT on teardown. These events followed the mission results. Graceful shutdown remains unresolved. [Compact shutdown audit](m94_shutdown.csv)',
        'Episode 07 recorded SCAN_STALE at B. The manager canceled B and never dispatched C. Its final four Gazebo samples had the same rounded pose over 0.167 simulated seconds. The recorded end-window velocity includes braking. [Fault and mission transitions](m94_ep_07.txt)',
        'The sensor proxy and geometry checks are independent of the action result. The fixed map and route, simulation-only implementation, small n, intermittent pose updates and system-wide memory measurements limit generalization. The aligned pose uses the M5 transform throughout.'
    ])
    lines.extend(['## Gate comparison',
        f"Mission success {ratio(s['successes'], count)} against ≥80%. "
        f"Estimated XY ≤0.25 m in {s['estimated_xy_within_limit']}/{s['completed']} arrivals. "
        f"Sampled LiDAR events {s['lidar_events_lt_0_14m']}. "
        f"Mean RTF {s['resources']['rtf']['mean']:.3f}. Peak sampled memory {s['resources']['peak_ram_pct']['max']:.2f}%. "
        "Child shutdown remains a limitation. The trials used the same robot settings throughout.",
        '## Station statistics',
        'Each station table includes all observed terminal poses. The canceled B sample is included. Missing C contributes to the planned denominator only.'])
    for station, values in s['station_errors'].items():
        lines.extend(['### '+station, metric_table(values)])
    if saved:
        lines.insert(2, '**M9.4 acceptance is partial.** The success and arrival accuracy targets passed. A scan timeout canceled one run. A lifecycle manager required SIGKILL and four fault launches recorded planner aborts on shutdown. No benchmark process remained. See [child shutdown evidence](m94_shutdown.csv).')
        lines.extend(['## Archived benchmark checks',
            'F1 sent only A. Its [mission row](m94_f1_cancel.csv) records a canceled action after 8.035 simulated seconds with no subsequent dispatch. Terminal velocity and ground-truth speeds came from the observer. The original F2 zero motion evidence covers observed commands. Use the supplemental pose record for measured motion.',
            'The watchdog command age at decision was 545.075 ms. That includes the 500 ms timer setting and 45.075 ms until evaluation. The external last-input to zero interval was 546.82 ms. The 1.745 ms residual is an estimate of delivery and processing overhead across both endpoints. The guard publishes zero before its state-change diagnostic, so callback order cannot measure internal execution time. The signed diagnostic-to-zero observation is −0.33 ms. One physical settling measurement limits generalization.',
            'Headless WSL timing was variable. On this series the mean RTF was below 0.55. Only one of ten runs reached that comparison value. The peak system-wide WSL memory sample was 4206.5 MiB. These figures include unrelated OS allocations. Repeated starts use default simulator and AMCL randomization.',
            'The saved series includes the original three pilot checks and two measurements with added physical observations. The current runner retains their fault settings and adds measurement checks. Per-episode trajectories are compact map-frame exports. The timing columns compare nearest sampled GT with action terminal time. Station B errors include the partial navigation to B in episode 07.',
            'The source baseline is the M9.3 checkpoint. Run from the workspace root in the same Jazzy overlay. Each ROS domain is distinct and the Gazebo identifier also includes the PID. GT initializes the nominal spawn estimate once. The benchmark never corrects localization while a navigation goal is active. Only the measurements are aligned to the M5 map.',
        ])
    else:
        lines = [line for line in lines if not any(t in line for t in
                 ('Episode 07','SIGKILL','original CSV','m94_shutdown.csv','m94_regression.txt','original pilot','default zero','ep_07','m94_ep_07'))]
    failed = [e for e in valid if not e['success']]
    for e in failed:
        lines.append(f"{e['episode_id']} ended with {e['terminal_reason']}. "
                     f"Only {e['dispatched_waypoints']} of {e['planned_waypoints']} stations were dispatched. "
                     "The [episode records](m94_episodes.csv) preserve the original result.")
    lines.extend(['## Guard observations',
        'The original pilot records are archived [as received](m94_faults_original.csv). The second F2 and F3 measurements address missing physical measurements. The F3 follow-up measures elapsed time from the last request and keeps guard-reported command age separate. The benchmark has one physical settling observation. F1’s 8000 ms CSV field is a mission timeout, not a guard setting.',
        'The original fault table uses a shared pass field for scenario behavior. It cannot certify child teardown or missing GT. All nominal stops used the existing final command path. No controller, planner, localization or watchdog parameters were tuned.',
        '## Regression',
        'The two-worker isolated Jazzy run built all six packages. Tests reported 121 results with zero failures, zero errors and 5 upstream cppcheck skips. [Test breakdown](m94_regression.txt)',
        '## Fault timing interpretation'])
    for f in faults:
        if f['fault_id'].startswith('F3') and 'cmd_age_ms=' in f['notes']:
            age = float(f['notes'].split('cmd_age_ms=')[-1].split('. ')[0])
            lines.append(f"The 500 ms command watchdog expired at a guard-reported command age of {age:.3f} ms. "
                         f"Decision to observed zero is approximately {float(f['fault_to_zero_cmd_ms']) - age:.3f} ms by duration subtraction. "
                         "This duration estimate mixes delivery and observer overhead. It is sensitive to clock-rate differences and callback scheduling. The state-change diagnostic arrives after command publication. "
                         "The guard age uses its own steady clock. External timings use only the observer's monotonic clock.")
        if saved and f['fault_id'] == 'F3':
            lines.append("The original F3 measured diagnostic and zero arrival but lacked a settling time. Its default zero GT peaks cannot demonstrate physical stopping. [Follow-up speed windows](m94_guard_144.csv)")
        if f['fault_id'] == 'F2_repeat':
            lines.append('[Gazebo readiness samples](m94_readiness_145.csv)')
    for f in faults:
        if f['fault_id'].startswith('F3') and f['zero_cmd_to_settled_ms']:
            delta = float(f['fault_to_zero_cmd_ms']) - float(f['fault_to_guard_diag_ms'])
            lines.append(f"**{f['fault_id']}**. Last request to timeout diagnostic took {f['fault_to_guard_diag_ms']} ms. "
                         f"Zero receipt minus diagnostic receipt was {delta:+.2f} ms. "
                         f"Ground truth settled {f['zero_cmd_to_settled_ms']} ms after zero. "
                         f"{f['notes']} Internal decision-to-publish latency is unavailable without instrumentation inside the guard. "
                         "The difference between last input and observed zero includes the watchdog, timer phase, transport and callback scheduling.")
        if f['fault_id'].startswith('F2_'):
            lines.append(f"{f['fault_id']} repeated the readiness test using the Gazebo pose bridge. "
                         f"Maximum measured speeds were {f['settled_max_v_gt']} m/s and {f['settled_max_w_gt']} rad/s. "
                         f"{f['notes']}.")
    (OUT / 'm94_benchmark_report.md').write_text('\n\n'.join(lines)+'\n')


def main():
    attempts = read_csv('episodes')
    goals = read_csv('waypoints')
    faults = read_csv('faults')
    valid = [r for r in attempts if r['classification']=='nominal_valid']
    ids = {r['episode_id'] for r in valid}
    assert len({r['episode_id'] for r in attempts}) == len(attempts)
    assert all(r['episode_id'] in ids for r in goals)
    assert all(r['source_tree']==PROTOCOL['source_tree'] for r in attempts)
    expected = [s['id'] for s in STATIONS]
    for r in valid:
        r['geometry'] = geometry(r)
        rows = [g for g in goals if g['episode_id']==r['episode_id']]
        r['success'] = (r['terminal_state']=='COMPLETED' and r['mission_rc']=='0'
                        and [g['waypoint_id'] for g in rows]==expected
                        and all(g['result']=='SUCCEEDED' for g in rows)
                        and r['geometry'].get('sampled_intersections') == 0)
    arrived = [g for g in goals if g['result']=='SUCCEEDED']
    compliant = [g for g in arrived if g['xy_pass']=='True' and g['yaw_pass']=='True']
    planned = sum(int(e['planned_waypoints']) for e in valid)
    dispatched = sum(int(e['dispatched_waypoints']) for e in valid)
    def stats(rows, keys):
        return {k: describe(r[k] for r in rows) for k in keys}
    accuracy = ['gt_xy_error_m','gt_yaw_error_rad','amcl_est_xy_error_m',
                'amcl_est_yaw_error_rad','loc_xy_error_m','loc_yaw_error_rad']
    timing = ['sim_duration_s','wall_duration_s','path_length_m','rtf','peak_ram_mb',
              'peak_ram_pct','min_scan_range_m']
    summary = dict(protocol=PROTOCOL, attempts=len(attempts), valid=len(valid),
                   infrastructure=[r for r in attempts if r['episode_id'] not in ids],
                   successes=sum(e['success'] for e in valid),
                   planned=planned, dispatched=dispatched, completed=len(arrived),
                   compliant=len(compliant), resources=stats(valid,timing),
                   goal_errors=stats(arrived,accuracy), all_attempt_errors=stats(goals,accuracy),
                   station_errors={s:stats([g for g in goals if g['waypoint_id']==s],accuracy) for s in expected},
                   faults=faults)
    for key in ['retries','cancellations','overlapping_goal_violations',
                'lidar_events_lt_0_14m','ownership_violations','survivors']:
        summary[key] = sum(int(r[key] or 0) for r in valid)
    summary['retry_rate'] = summary['retries']/dispatched if dispatched else None
    summary['mission_success_rate'] = summary['successes']/len(valid) if valid else None
    for key, count in [('planned',planned), ('dispatched',dispatched),('completed',len(arrived))]:
        summary['completion_per_'+key] = len(arrived)/count if count else None
        summary['compliance_per_'+key] = len(compliant)/count if count else None
    summary['estimated_xy_within_limit'] = sum(bool(r['amcl_est_xy_error_m']) and float(r['amcl_est_xy_error_m']) <= .25 for r in arrived)
    summary['estimates_present'] = sum(bool(r['amcl_est_xy_error_m']) for r in arrived)
    summary['pose_limits_both'] = sum(bool(r['amcl_est_xy_error_m']) and bool(r['amcl_est_yaw_error_rad']) and
                                      float(r['amcl_est_xy_error_m']) <= .25 and float(r['amcl_est_yaw_error_rad']) <= .25
                                      for r in arrived)
    summary['shutdown_failures'] = [r['episode_id'] for r in attempts if r['shutdown_rc']!='0' or r['survivors']!='0']
    summary['episodes_below_rtf_055'] = [e['episode_id'] for e in valid if e['rtf'] and float(e['rtf']) < .55]
    summary['waypoint_results'] = goals
    summary['fault_latency_observations'] = [
        dict(run=f['fault_id'], detection_proxy_ms=float(f['fault_to_guard_diag_ms']),
             input_to_zero_ms=float(f['fault_to_zero_cmd_ms']),
             zero_minus_diag_ms=round(float(f['fault_to_zero_cmd_ms']) - float(f['fault_to_guard_diag_ms']), 3),
             zero_to_settled_ms=float(f['zero_cmd_to_settled_ms']) if f['zero_cmd_to_settled_ms'] else None,
             internal_decision_to_publish_ms=None)
        for f in faults if f['fault_to_zero_cmd_ms'] and f['fault_to_guard_diag_ms']]
    summary['fault_shutdown_exceptions'] = [f['fault_id'] for f in faults if f['shutdown_rc']!='0' or f['survivors']!='0']
    summary['dispatch_rate'] = dispatched/planned if planned else None
    summary['collision_proxy_episode_count'] = sum(int(e['lidar_events_lt_0_14m'])>0 for e in valid)
    summary['accuracy_missing_or_failed'] = planned-len(compliant)
    summary['achieved_80pct'] = summary['mission_success_rate'] >= .80 and len(valid) >= 10
    summary['child_exit_review'] = read_csv('shutdown') if (OUT/'m94_shutdown.csv').exists() else []
    summary['graceful_shutdown_exceptions'] = {x['episode']: x['other_child_errors'] for x in summary['child_exit_review'] if x['other_child_errors']}
    summary['physical_settling_observations'] = sum(bool(row['zero_cmd_to_settled_ms']) for row in faults)
    summary['collision_observation_method'] = 'Planar SAT on sampled Gazebo poses, scan proxy only. No contact sensors.'
    summary['guard_decision_age_ms'] = {
        f['fault_id']: float(f['notes'].split('cmd_age_ms=')[-1].split('. ')[0])
        for f in faults if 'cmd_age_ms=' in f['notes']}
    summary['settling_intervals'] = [
        dict(fault_id=f['fault_id'], source='steady guard age + monotonic observer durations',
             fault_to_detection_ms=summary['guard_decision_age_ms'][f['fault_id']],
             configured_timeout_ms=float(f['configured_watchdog_ms']),
             sampling_overhead_ms=round(summary['guard_decision_age_ms'][f['fault_id']]-float(f['configured_watchdog_ms']),4),
             decision_to_zero_estimate_ms=round(float(f['fault_to_zero_cmd_ms'])-summary['guard_decision_age_ms'][f['fault_id']],4),
             zero_to_rest_wall_ms=float(f['zero_cmd_to_settled_ms']))
        for f in faults if f['fault_id'] in summary['guard_decision_age_ms'] and f['zero_cmd_to_settled_ms']]
    summary['geometry'] = {e['episode_id']:e['geometry'] for e in valid}
    summary['aggregate_factors'] = {'rtf_ratio_of_sums': sum(float(e['sim_duration_s']) for e in valid)/sum(float(e['wall_duration_s']) for e in valid),
                                    'n_succeeded':len(arrived), 'missing_goal_records':planned-len(goals),
                                    'goals_not_dispatched':planned-dispatched}
    summary['attempts_by_id'] = {e['episode_id']:e for e in attempts}
    summary['clean_stop'] = [e['episode_id'] for e in valid
                            if all(e[k] and abs(float(e[k])) < threshold for k,threshold in
                                   [('final_cmd_vx_mps',1e-4),('final_cmd_wz_radps',1e-4),
                                    ('final_gt_v_mps',.015),('final_gt_w_radps',.015)])]
    summary['timing_offset_abs_s'] = describe(abs(float(g['sample_delta_s'])) for g in goals if g['sample_delta_s'])
    (OUT/'m94_benchmark_summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    figures(valid,goals,faults)
    report(summary, attempts, valid, goals, faults)
    print('Nominal',summary['successes'],len(valid),'GT compliance',len(compliant),planned)
    print(metric_table(summary['resources']))
    print(metric_table(summary['goal_errors']))


if __name__ == '__main__':
    main()
