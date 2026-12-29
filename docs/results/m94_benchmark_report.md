# Atlas M9.4 • Three-station navigation benchmark

**9/10 (90.0%) successful missions.** 10 nominal launches, 0 infrastructure exclusions. Completed 28 of 30 planned goals and 29 dispatches.

**M9.4 acceptance is partial.** The success and arrival accuracy targets passed. A scan timeout canceled one run. A lifecycle manager required SIGKILL and four fault launches recorded planner aborts on shutdown. No benchmark process remained. See [child shutdown evidence](m94_shutdown.csv).

Joint GT compliance was 28/30 (93.3%) planned, 28/29 (96.6%) dispatched and 28/28 (100.0%) reached. Retries per dispatch were 0/29 (0.0%). Observed 1 cancellation status messages and 0 concurrent-goal observations.

TF estimates met the position limit in 28/28 arrivals and both limits in 28/28. The target is 80% mission success. The secondary RTF reference is 0.55. 1/10 runs met the latter and 10/10 stayed below 80% sampled RAM.

## Nominal trials

| ID | Status | Goals | Sim s | Wall s | RTF | Path m | Peak MiB | Scan min m | XY / yaw max | Shutdown / survivors |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ep_01 | COMPLETED | 3/3 | 68.657 | 128.823 | 0.533 | 13.9822 | 3789.2 | 0.4048 | 0.1692 / 0.2004 | 0 / 0 |
| ep_02 | COMPLETED | 3/3 | 68.459 | 144.108 | 0.475 | 13.831 | 3773.6 | 0.3893 | 0.1412 / 0.2063 | 0 / 0 |
| ep_03 | COMPLETED | 3/3 | 69.406 | 117.573 | 0.59 | 14.0497 | 3828.8 | 0.3871 | 0.1664 / 0.193 | 0 / 0 |
| ep_04 | COMPLETED | 3/3 | 68.481 | 130.935 | 0.523 | 14.0646 | 3769.3 | 0.386 | 0.1467 / 0.1887 | 0 / 0 |
| ep_05 | COMPLETED | 3/3 | 68.201 | 139.814 | 0.488 | 14.1988 | 4206.5 | 0.3915 | 0.168 / 0.2146 | 0 / 0 |
| ep_06 | COMPLETED | 3/3 | 68.62 | 153.321 | 0.448 | 13.9515 | 4027.9 | 0.3703 | 0.1409 / 0.2075 | 0 / 0 |
| ep_07 | FAILED | 1/3 | 24.65 | 49.233 | 0.501 | 4.192 | 3978.0 | 0.5884 | 2.1758 / 0.036 | 0 / 0 |
| ep_08 | COMPLETED | 3/3 | 69.146 | 131.877 | 0.524 | 14.0906 | 3988.5 | 0.3831 | 0.1654 / 0.1991 | 0 / 0 |
| ep_09 | COMPLETED | 3/3 | 68.671 | 128.237 | 0.536 | 14.0129 | 4024.4 | 0.4049 | 0.1588 / 0.1984 | 0 / 0 |
| ep_10 | COMPLETED | 3/3 | 68.148 | 128.107 | 0.532 | 13.8962 | 4069.8 | 0.3867 | 0.1649 / 0.1906 | 0 / 0 |

| Trial | Terminal reason | Cancellations | GT tail peak m/s | GT tail peak rad/s | Notes |
| --- | --- | --- | --- | --- | --- |
| ep_07 | SAFETY_FAULT:CANCELED | 1 | 0.0908 | 0.0 | SAFETY_FAULT:CANCELED |

## Arrival accuracy

Errors use metres and radians. GT is registered Gazebo ground truth. Estimates are the mission manager’s AMCL-backed map-to-base TF errors. Localization columns compare the latest observed AMCL pose against sampled GT at arrival.

| Episode | Station | Result | GT XY | GT yaw | TF XY | TF yaw | Localization XY | Localization yaw | Both GT limits |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ep_01 | station_a | SUCCEEDED | 0.1236 | 0.0067 | 0.16713 | 0.01731 | 0.109 | 0.0055 | Pass |
| ep_01 | station_b | SUCCEEDED | 0.1243 | 0.2004 | 0.15244 | 0.18552 | 0.0499 | 0.008 | Pass |
| ep_01 | station_c | SUCCEEDED | 0.1692 | 0.1392 | 0.17921 | 0.12578 | 0.0855 | 0.0373 | Pass |
| ep_02 | station_a | SUCCEEDED | 0.1361 | 0.0211 | 0.17916 | 0.03232 | 0.1113 | 0.0061 | Pass |
| ep_02 | station_b | SUCCEEDED | 0.1097 | 0.2063 | 0.15336 | 0.19902 | 0.0439 | 0.1462 | Pass |
| ep_02 | station_c | SUCCEEDED | 0.1412 | 0.0827 | 0.16649 | 0.07055 | 0.0847 | 0.0184 | Pass |
| ep_03 | station_a | SUCCEEDED | 0.1428 | 0.0735 | 0.17278 | 0.06154 | 0.1124 | 0.02 | Pass |
| ep_03 | station_b | SUCCEEDED | 0.123 | 0.193 | 0.14946 | 0.19284 | 0.0345 | 0.0122 | Pass |
| ep_03 | station_c | SUCCEEDED | 0.1664 | 0.0989 | 0.17689 | 0.09142 | 0.1161 | 0.0277 | Pass |
| ep_04 | station_a | SUCCEEDED | 0.1149 | 0.1823 | 0.16882 | 0.17071 | 0.1164 | 0.0432 | Pass |
| ep_04 | station_b | SUCCEEDED | 0.1346 | 0.1887 | 0.16672 | 0.19261 | 0.0576 | 0.0229 | Pass |
| ep_04 | station_c | SUCCEEDED | 0.1467 | 0.1033 | 0.17787 | 0.08800 | 0.0436 | 0.0009 | Pass |
| ep_05 | station_a | SUCCEEDED | 0.1089 | 0.2146 | 0.15839 | 0.20563 | 0.1453 | 0.0054 | Pass |
| ep_05 | station_b | SUCCEEDED | 0.1413 | 0.1964 | 0.15468 | 0.19552 | 0.0459 | 0.0217 | Pass |
| ep_05 | station_c | SUCCEEDED | 0.168 | 0.0702 | 0.16990 | 0.06713 | 0.0845 | 0.0285 | Pass |
| ep_06 | station_a | SUCCEEDED | 0.11 | 0.0502 | 0.17532 | 0.04123 | 0.1066 | 0.013 | Pass |
| ep_06 | station_b | SUCCEEDED | 0.1396 | 0.2075 | 0.16089 | 0.19262 | 0.0372 | 0.0201 | Pass |
| ep_06 | station_c | SUCCEEDED | 0.1409 | 0.1717 | 0.17489 | 0.16287 | 0.0775 | 0.0447 | Pass |
| ep_07 | station_a | SUCCEEDED | 0.1368 | 0.036 | 0.17635 | 0.05217 | 0.0555 | 0.008 | Pass |
| ep_07 | station_b | CANCELED | 2.1758 | 0.0184 |  |  | 0.0461 | 0.0042 | Fail or unavailable |
| ep_08 | station_a | SUCCEEDED | 0.1087 | 0.1991 | 0.15838 | 0.18470 | 0.1002 | 0.0087 | Pass |
| ep_08 | station_b | SUCCEEDED | 0.1212 | 0.1937 | 0.15606 | 0.19878 | 0.0406 | 0.0499 | Pass |
| ep_08 | station_c | SUCCEEDED | 0.1654 | 0.0518 | 0.17122 | 0.03981 | 0.0482 | 0.0016 | Pass |
| ep_09 | station_a | SUCCEEDED | 0.1148 | 0.0466 | 0.17045 | 0.04399 | 0.1101 | 0.0382 | Pass |
| ep_09 | station_b | SUCCEEDED | 0.1306 | 0.1984 | 0.14028 | 0.19681 | 0.0486 | 0.1213 | Pass |
| ep_09 | station_c | SUCCEEDED | 0.1588 | 0.1024 | 0.17425 | 0.09950 | 0.0414 | 0.0005 | Pass |
| ep_10 | station_a | SUCCEEDED | 0.1384 | 0.1453 | 0.17529 | 0.14700 | 0.0906 | 0.0305 | Pass |
| ep_10 | station_b | SUCCEEDED | 0.1075 | 0.1906 | 0.14808 | 0.19224 | 0.0676 | 0.0004 | Pass |
| ep_10 | station_c | SUCCEEDED | 0.1649 | 0.0757 | 0.18286 | 0.07002 | 0.1253 | 0.0422 | Pass |

Reached goals only. The JSON also includes all available terminal samples, including unsuccessful attempts.

| Metric | n | Mean | Median | SD | RMSE | P95 | Min | Max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| gt_xy_error_m | 28 | 0.1353 | 0.1365 | 0.0200 | 0.1367 | 0.1674 | 0.1075 | 0.1692 |
| gt_yaw_error_rad | 28 | 0.1302 | 0.1422 | 0.0687 | 0.1467 | 0.2071 | 0.0067 | 0.2146 |
| amcl_est_xy_error_m | 28 | 0.1663 | 0.1694 | 0.0112 | 0.1667 | 0.1792 | 0.1403 | 0.1829 |
| amcl_est_yaw_error_rad | 28 | 0.1256 | 0.1364 | 0.0666 | 0.1416 | 0.1989 | 0.0173 | 0.2056 |
| loc_xy_error_m | 28 | 0.0782 | 0.0810 | 0.0327 | 0.0845 | 0.1222 | 0.0345 | 0.1453 |
| loc_yaw_error_rad | 28 | 0.0280 | 0.0200 | 0.0336 | 0.0432 | 0.0963 | 0.0004 | 0.1462 |

## Runtime and resources

| Metric | n | Mean | Median | SD | RMSE | P95 | Min | Max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| sim_duration_s | 10 | 64.2439 | 68.5505 | 13.9172 | 65.5866 | 69.2890 | 24.6500 | 69.4060 |
| wall_duration_s | 10 | 125.2028 | 129.8790 | 28.4786 | 128.0846 | 149.1752 | 49.2330 | 153.3210 |
| path_length_m | 10 | 13.0269 | 13.9976 | 3.1060 | 13.3560 | 14.1501 | 4.1920 | 14.1988 |
| rtf | 10 | 0.5150 | 0.5235 | 0.0392 | 0.5163 | 0.5657 | 0.4480 | 0.5900 |
| peak_ram_mb | 10 | 3945.6000 | 3983.2500 | 148.3750 | 3948.1101 | 4144.9850 | 3769.3000 | 4206.5000 |
| peak_ram_pct | 10 | 51.7850 | 52.2800 | 1.9477 | 51.8180 | 54.4000 | 49.4700 | 55.2100 |
| min_scan_range_m | 10 | 0.4092 | 0.3882 | 0.0638 | 0.4137 | 0.5058 | 0.3703 | 0.5884 |

## Safety and shutdown

Observed 0 scan messages below 0.14 m and 0 ownership violations. Measured final command and GT stop checks passed in 9/10. Shutdown exceptions by launch exit or survivors: none.

Across 6263 trajectory samples, the M6 separating-axis test found 0 sampled intersections with the static warehouse. Minimum sampled separating-axis gap 0.1796 m. Maximum GT interval 0.159 simulation seconds. These checks can miss between-sample contacts. LiDAR range measures distance from the sensor, not body clearance.

## Fault checks outside the denominator

| Run | Observed state | Reason | Goals | Check | Shutdown / survivors |
| --- | --- | --- | --- | --- | --- |
| F1 | FAILED | GOAL_TIMEOUT_CANCELED | 1 | True | 0 / 0 |
| F2 | FAILED | READINESS_TIMEOUT:TF_UNAVAILABLE | 0 | True | 0 / 0 |
| F3 | IDLE_CMD_TIMEOUT | CMD_TIMEOUT_IDLE | 0 | True | 0 / 0 |
| F3_repeat | IDLE_CMD_TIMEOUT | CMD_TIMEOUT_IDLE | 0 | True | 0 / 0 |
| F2_repeat | FAILED | READINESS_TIMEOUT:TF_UNAVAILABLE | 0 | True | 0 / 0 |

F1 uses an 8 s simulation timeout and a 25 s wall bound. The original CSV shows a single canceled goal. F2 withheld initialization. Its original evidence records a zero command maximum. Its GT speed fields were placeholders, so independent physical motion is unverified for that attempt.

| Trial | Watchdog ms | Input to diagnostic ms | Input to zero ms | Excess over watchdog ms | Zero to settled ms | Stop m |
| --- | --- | --- | --- | --- | --- | --- |
| F3 | 500.0 | 539.86 | 539.53 | 39.53 | unavailable | 0.0409 |
| F3_repeat | 500.0 | 547.15 | 546.82 | 46.82 | 590.35 | 0.0423 |

F3 stops the 0.20 m/s request and leaves velocity_guard as the sole final publisher. The original differencing discarded adjacent pose samples spaced under 20 ms and could report default zero peaks. The repeat accumulates samples over ≥20 ms and requires speed below 0.015 m/s and 0.015 rad/s through a final interval of ≥0.4 simulation seconds. Observer intervals use monotonic wall time. Guard diagnostics publish on transitions. The guard publishes the command before the diagnostic. Subtracting their receipt timestamps gives delivery order, not internal processing time.

## Protocol and interpretation

The [frozen protocol](m94_protocol.json) records the source tree, domains, timeouts and denominators. Each fresh headless warehouse uses mission mode with automatic dispatch disabled. The runner registers the spawn using M5, waits for clock, GT, TF and seven active lifecycle nodes, then nudges through the guard until combined XY and yaw sigmas are each ≤0.30. The manager loads the station YAML in order. A planner failure or timeout after invocation stays in the denominator.

The pre-existing M5 transform was fitted once to warehouse perimeter faces independently of AMCL. No fit per episode. GT is sampled about every 0.2 wall seconds, with extra settling samples. Position is planar Euclidean distance and yaw is the absolute shortest angle. The nearest Gazebo sample to the goal end stamp supplies GT. AMCL updates depend on motion, so the last pose can be older. The localization columns are asynchronous snapshots.

Mission timing starts at manager invocation and includes the drain window. RTF is simulated divided by monotonic wall time. The path sums consecutive sampled XY steps under 0.5 m. RAM is sampled every two wall seconds and covers WSL memory use, including other processes. Ownership checks use the same interval. Metrics exclude the convergence nudge.

Statistics omit missing numeric measurements and show n. SD uses n−1 and P95 uses linear interpolation. The route, spawn and warehouse are fixed. Randomness uses simulator and localization defaults. These simulation trials have a small sample size and do not establish production reliability. Jazzy skips five amr_safety cppcheck checks due to the upstream 2.13.0 performance exclusion.

## Reproduction

From the workspace root, use a clean Jazzy shell and a built overlay. The runner resumes by ID. Use a fresh evidence directory for an independent series.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
# For a new series, set ATLAS_M94_OUTPUT to a fresh absolute directory.
python3 docs/diagnostics/diag_m94_benchmark.py --only nominal --episodes 10
python3 docs/diagnostics/diag_m94_benchmark.py --only faults
python3 docs/diagnostics/diag_m94_benchmark.py --only faults --repeat-f2
python3 docs/diagnostics/diag_m94_benchmark.py --only faults --repeat-f3
python3 docs/diagnostics/analyze_m94_benchmark.py
```

[Accuracy](m94_accuracy.png) · [Performance](m94_performance.png) · [Trajectories](m94_trajectories.png) · [Summary](m94_benchmark_summary.json)

## Evidence notes

Position / orientation and localization metrics use recorded rounded terminal samples. Maximum absolute arrival timestamp mismatch was 0.0590 simulated seconds. Ground-truth velocities in the episode table are the maximum over the recorded end window, not instantaneous last-sample speeds.

The real-time factor is an observation of these runs. A fast simulation cannot establish navigation accuracy, and a slow run can still complete correctly. A scan-staleness transition does not identify the cause of the scan delay.

All ten nominal launchers and five fault launches reported zero survivors. Child exit codes distinguish group SIGINT (−2) from crashes and escalations. Episode 10 required SIGKILL for lifecycle_manager after SIGINT and SIGTERM timed out. The initial F2 and F3 trials and both follow-ups logged planner_server SIGABRT on teardown. These events followed the mission results. Graceful shutdown remains unresolved. [Compact shutdown audit](m94_shutdown.csv)

Episode 07 recorded SCAN_STALE at B. The manager canceled B and never dispatched C. Its final four Gazebo samples had the same rounded pose over 0.167 simulated seconds. The recorded end-window velocity includes braking. [Fault and mission transitions](m94_ep_07.txt)

The sensor proxy and geometry checks are independent of the action result. The fixed map and route, simulation-only implementation, small n, intermittent pose updates and system-wide memory measurements limit generalization. The aligned pose uses the M5 transform throughout.

## Gate comparison

Mission success 9/10 (90.0%) against ≥80%. Estimated XY ≤0.25 m in 28/28 arrivals. Sampled LiDAR events 0. Mean RTF 0.515. Peak sampled memory 55.21%. Child shutdown remains a limitation. The trials used the same robot settings throughout.

## Station statistics

Each station table includes all observed terminal poses. The canceled B sample is included. Missing C contributes to the planned denominator only.

### station_a

| Metric | n | Mean | Median | SD | RMSE | P95 | Min | Max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| gt_xy_error_m | 10 | 0.1235 | 0.1192 | 0.0137 | 0.1242 | 0.1408 | 0.1087 | 0.1428 |
| gt_yaw_error_rad | 10 | 0.0975 | 0.0619 | 0.0794 | 0.1233 | 0.2076 | 0.0067 | 0.2146 |
| amcl_est_xy_error_m | 10 | 0.1702 | 0.1716 | 0.0072 | 0.1703 | 0.1779 | 0.1584 | 0.1792 |
| amcl_est_yaw_error_rad | 10 | 0.0957 | 0.0569 | 0.0724 | 0.1177 | 0.1962 | 0.0173 | 0.2056 |
| loc_xy_error_m | 10 | 0.1057 | 0.1096 | 0.0225 | 0.1079 | 0.1323 | 0.0555 | 0.1453 |
| loc_yaw_error_rad | 10 | 0.0179 | 0.0108 | 0.0144 | 0.0225 | 0.0409 | 0.0054 | 0.0432 |

### station_b

| Metric | n | Mean | Median | SD | RMSE | P95 | Min | Max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| gt_xy_error_m | 10 | 0.3308 | 0.1275 | 0.6484 | 0.6984 | 1.2603 | 0.1075 | 2.1758 |
| gt_yaw_error_rad | 10 | 0.1793 | 0.1951 | 0.0569 | 0.1873 | 0.2070 | 0.0184 | 0.2075 |
| amcl_est_xy_error_m | 9 | 0.1536 | 0.1534 | 0.0076 | 0.1537 | 0.1644 | 0.1403 | 0.1667 |
| amcl_est_yaw_error_rad | 9 | 0.1940 | 0.1928 | 0.0042 | 0.1940 | 0.1989 | 0.1855 | 0.1990 |
| loc_xy_error_m | 10 | 0.0472 | 0.0460 | 0.0097 | 0.0481 | 0.0631 | 0.0345 | 0.0676 |
| loc_yaw_error_rad | 10 | 0.0407 | 0.0209 | 0.0513 | 0.0634 | 0.1350 | 0.0004 | 0.1462 |

### station_c

| Metric | n | Mean | Median | SD | RMSE | P95 | Min | Max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| gt_xy_error_m | 9 | 0.1579 | 0.1649 | 0.0117 | 0.1583 | 0.1687 | 0.1409 | 0.1692 |
| gt_yaw_error_rad | 9 | 0.0995 | 0.0989 | 0.0367 | 0.1054 | 0.1587 | 0.0518 | 0.1717 |
| amcl_est_xy_error_m | 9 | 0.1748 | 0.1749 | 0.0051 | 0.1749 | 0.1814 | 0.1665 | 0.1829 |
| amcl_est_yaw_error_rad | 9 | 0.0906 | 0.0880 | 0.0362 | 0.0968 | 0.1480 | 0.0398 | 0.1629 |
| loc_xy_error_m | 9 | 0.0785 | 0.0845 | 0.0301 | 0.0835 | 0.1216 | 0.0414 | 0.1253 |
| loc_yaw_error_rad | 9 | 0.0224 | 0.0277 | 0.0179 | 0.0281 | 0.0437 | 0.0005 | 0.0447 |

## Archived benchmark checks

F1 sent only A. Its [mission row](m94_f1_cancel.csv) records a canceled action after 8.035 simulated seconds with no subsequent dispatch. Terminal velocity and ground-truth speeds came from the observer. The original F2 zero motion evidence covers observed commands. Use the supplemental pose record for measured motion.

The watchdog command age at decision was 545.075 ms. That includes the 500 ms timer setting and 45.075 ms until evaluation. The external last-input to zero interval was 546.82 ms. The 1.745 ms residual is an estimate of delivery and processing overhead across both endpoints. The guard publishes zero before its state-change diagnostic, so callback order cannot measure internal execution time. The signed diagnostic-to-zero observation is −0.33 ms. One physical settling measurement limits generalization.

Headless WSL timing was variable. On this series the mean RTF was below 0.55. Only one of ten runs reached that comparison value. The peak system-wide WSL memory sample was 4206.5 MiB. These figures include unrelated OS allocations. Repeated starts use default simulator and AMCL randomization.

The saved series includes the original three pilot checks and two measurements with added physical observations. The current runner retains their fault settings and adds measurement checks. Per-episode trajectories are compact map-frame exports. The timing columns compare nearest sampled GT with action terminal time. Station B errors include the partial navigation to B in episode 07.

The source baseline is the M9.3 checkpoint. Run from the workspace root in the same Jazzy overlay. Each ROS domain is distinct and the Gazebo identifier also includes the PID. GT initializes the nominal spawn estimate once. The benchmark never corrects localization while a navigation goal is active. Only the measurements are aligned to the M5 map.

ep_07 ended with SAFETY_FAULT:CANCELED. Only 2 of 3 stations were dispatched. The [episode records](m94_episodes.csv) preserve the original result.

## Guard observations

The original pilot records are archived [as received](m94_faults_original.csv). The second F2 and F3 measurements address missing physical measurements. The F3 follow-up measures elapsed time from the last request and keeps guard-reported command age separate. The benchmark has one physical settling observation. F1’s 8000 ms CSV field is a mission timeout, not a guard setting.

The original fault table uses a shared pass field for scenario behavior. It cannot certify child teardown or missing GT. All nominal stops used the existing final command path. No controller, planner, localization or watchdog parameters were tuned.

## Regression

The two-worker isolated Jazzy run built all six packages. Tests reported 121 results with zero failures, zero errors and 5 upstream cppcheck skips. [Test breakdown](m94_regression.txt)

## Fault timing interpretation

The original F3 measured diagnostic and zero arrival but lacked a settling time. Its default zero GT peaks cannot demonstrate physical stopping. [Follow-up speed windows](m94_guard_144.csv)

The 500 ms command watchdog expired at a guard-reported command age of 545.075 ms. Decision to observed zero is approximately 1.745 ms by duration subtraction. This duration estimate mixes delivery and observer overhead. It is sensitive to clock-rate differences and callback scheduling. The state-change diagnostic arrives after command publication. The guard age uses its own steady clock. External timings use only the observer's monotonic clock.

[Gazebo readiness samples](m94_readiness_145.csv)

**F3_repeat**. Last request to timeout diagnostic took 547.15 ms. Zero receipt minus diagnostic receipt was -0.33 ms. Ground truth settled 590.35 ms after zero. Guard decision cmd_age_ms=545.0746. Diagnostic emitted on state change. Observer uses monotonic receipt times. Internal decision-to-publish latency is unavailable without instrumentation inside the guard. The difference between last input and observed zero includes the watchdog, timer phase, transport and callback scheduling.

F2_repeat repeated the readiness test using the Gazebo pose bridge. Maximum measured speeds were 6.236228133174838e-05 m/s and 5.0801032757146456e-08 rad/s. max_cmd_vel=0.0000, observations=268.
