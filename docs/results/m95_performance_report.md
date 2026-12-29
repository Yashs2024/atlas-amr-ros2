# Atlas AMR M9.5 — WSL2 Performance & Stability Report

**Baseline commit:** `c926640` (original M9.4 benchmark preserved untouched: 9/10 missions, 28/30 planned waypoints).

## Host & Simulation Configuration
- **CPU:** AMD Ryzen 5 5500U with Radeon Graphics (6 physical cores, 12 logical CPUs)
- **WSL2 Memory:** 7619 MiB RAM, 2048 MiB swap | **OS/Kernel:** Ubuntu 24.04.4 LTS, `6.6.87.2-microsoft-standard-WSL2`
- **Stack:** ROS 2 Jazzy, Gazebo Harmonic (v8), `ogre2` render engine, WSLg active (`DISPLAY=:0`, `WAYLAND_DISPLAY=wayland-0`)
- **Rates:** physics `1 ms` step (target RTF `1.0`), `gpu_lidar` `10 Hz` sim (360 samples, `0.12–8.0 m`), DiffDrive/JointState `25 Hz`, Nav2 controller `10 Hz`, `velocity_guard` `20 Hz` (`scan_timeout_s = 0.50 s` wall)

## Controlled A/B/C/D Performance Comparison (n = 3 trials each, 20 s workload)

| Config | GUI / RViz | RTF mean (SD) | Scan Hz (wall) | Max scan gap ms (worst) | Tree RSS peak MiB | Whole-WSL peak MiB | Tree CPU % | Shutdown rc=0 / surv |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **A** | false / false | 0.522 (0.069) | 5.21 | 346.8 (442.0) | 1018.1 | 3859.2 | 553.1% | 3/3 (`rc=0`) / 0 |
| **B** | false / true | 0.351 (0.030) | 3.50 | 394.5 (478.2) | 1300.9 | 4022.8 | 744.3% | 3/3 (`rc=0`) / 0 |
| **C** | true / false | 0.426 (0.017) | 4.25 | 336.3 (388.4) | 1592.3 | 4266.6 | 700.7% | 3/3 (`rc=0`) / 0 |
| **D** | true / true | 0.304 (0.022) | 3.03 | 435.6 (486.5) | 1874.3 | 4414.7 | 805.1% | 3/3 (`rc=0`) / 0 |

![M9.5 WSL2 Performance Comparison](m95_performance_comparison.png)

## Root-Cause Investigations
1. **`ep_07` `SCAN_STALE` (confirmed mechanism, suspected transient WSL2 CPU stall):** `velocity_guard` checks steady monotonic wall-clock `scan_age_s > 0.50 s` (`src/amr_safety/src/guard_logic.cpp:495`). In `ep_07`, `SCAN_STALE` tripped at `1798560472.015`, `controller_server` logged a missed loop `116 ms` later, and the guard recovered `0.99 s` later. Even in headless Config A (`mean RTF = 0.522`), wall-time scan rate is only `~5.2 Hz` and worst gap hit `441.96 ms` — leaving minimal headroom under `500 ms` (`486.46 ms` in Config D). **`scan_timeout_s` was NOT increased** to preserve fail-safe stopping.
2. **`ep_10` `lifecycle_manager` `SIGKILL (-9)`:** Upstream ROS 2 Jazzy `nav2_lifecycle_manager` exceeded the `10.0 s` `SIGTERM` grace window during concurrent shutdown. Classified honestly as forced termination (not graceful). Zero survivors remained. All `12/12` M9.5 trials exited `rc=0`.
3. **`planner_server` `SIGABRT (-6)` in F2/F3:** Upstream ROS 2 Jazzy `nav2_planner` / `class_loader` abort when `SIGINT` interrupts `planner_server` while blocked inside `on_activate` waiting for `map->base_link` (uninitialized AMCL). Never occurred in any initialized trial (`ep_01`–`ep_10` or M9.5 `12/12`).

## Recommended Launch Configuration
- **Headless benchmarking & reliable autonomy:** `ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=false rviz:=false` (Config A: `RTF 0.522`, `1018 MiB` tree RSS, lowest `SCAN_STALE` risk).
- **Interactive demo with RViz:** `mode:=navigation gui:=false rviz:=true` (Config B: `RTF 0.351`, `1301 MiB` tree RSS). Avoid full Gazebo GUI + RViz (Config D: `RTF 0.304`, `1874 MiB`, `max_scan_gap = 486.5 ms`) during strict watchdog validation.

## Limitations
- Only Config A approaches the `PLAN.md` `0.55` RTF target (`0.522` mean; `2/3` trials `>= 0.55`). B/C/D fall below `0.55` on Ryzen 5 5500U WSL2.
- No production robot/nav/safety code was modified; M9.4 `9/10` (`90.0%`) remains the official benchmark baseline.
- Simulation-only validation without Gazebo contact sensors.
