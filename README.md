# Atlas AMR

Atlas is a simulated differential-drive autonomous mobile robot (AMR) built with **ROS 2 Jazzy**, **Gazebo Harmonic**, and **Nav2** for indoor warehouse mapping, localization, obstacle-aware navigation, C++ velocity safety gating, and multi-station waypoint missions.

**Status:** Pre-release (`M0`–`M8` complete, `M9.1`–`M9.3` & `M9.5` complete, `M9.4` benchmark recorded with partial acceptance, `M9.6` documentation & live demo video recorded; **conditional release acceptance**). This is a **simulation-only** portfolio project — not production-ready or safety-certified.

## Demo Video

[![Watch Atlas AMR 54-second technical demo](docs/assets/Atlas_AMR_Thumbnail.png)](docs/assets/Atlas_AMR_Short_Demo.mp4)

*Live-recorded **54-second** technical highlight cut (Gazebo Harmonic warehouse → SLAM Toolbox → Nav2 A\* + DWB → 3-station mission → C++ `velocity_guard` safety gate). Click the thumbnail to open [`docs/assets/Atlas_AMR_Short_Demo.mp4`](docs/assets/Atlas_AMR_Short_Demo.mp4) (`2.22 MiB`, `1280×720` H.264, accelerated segments labeled).*

![Atlas AMR autonomous 3-station mission and timeout cancellation trajectory](docs/images/m86_mission_trajectory.png)

## Objectives & Key Capabilities

- **Robot model & simulation:** Custom primitive URDF/Xacro differential-drive robot (`0.36 × 0.30 × 0.12 m`, `0.34 m` wheel separation, `0.05 m` wheels, `360°` planar LiDAR at `z = 0.22 m`) inside an `8 × 6 m` static warehouse world (`warehouse.sdf`).
- **Mapping & localization:** Async online SLAM Toolbox map generation (`warehouse.{yaml,pgm}` at `0.05 m/cell`) and AMCL localization validated against an independent perimeter-fitted map-to-world alignment.
- **Navigation & replanning:** NavFn A* global planner, DWB differential-drive controller with `ObstacleFootprint` critic, static + rolling obstacle/inflation costmaps, and velocity smoothing.
- **Independent C++17 safety gate (`velocity_guard`):** Pure-logic collision checking, conservative momentum tracking, steady-clock scan/command watchdogs (`0.50 s`), safe retreat, E-stop latching, and sole `/cmd_vel` ownership.
- **Python waypoint mission manager (`mission_manager`):** Strict YAML validation, ROS-independent FSM with monotonic `attempt_id` callback rejection, dual-clock timeouts, confirmed cancellation, `/mission/status` JSON, and flushed CSV reports.
- **Unified bringup (`amr_bringup`):** Single `bringup.launch.py` supporting `description`, `mapping`, `navigation`, and `mission` modes with headless WSL2 defaults.

## Technology Stack

| Layer | Technology |
| --- | --- |
| OS / Platform | Ubuntu 24.04.4 LTS on WSL2 (`6.6.87.2-microsoft-standard-WSL2`) |
| Middleware | ROS 2 Jazzy Jalisco (`rclcpp`, `rclpy`, TF2, `ros_gz_bridge`) |
| Simulator | Gazebo Harmonic (v8), `ogre2` render engine, `gpu_lidar` |
| Mapping / Navigation | `slam_toolbox`, Nav2 (`nav2_amcl`, `nav2_navfn_planner`, `dwb_core`, `nav2_bt_navigator`, `nav2_velocity_smoother`) |
| Languages & Tests | C++17 (GoogleTest, `cppcheck 2.13.0`), Python 3 (`pytest`, `flake8`, `pep257`), Xacro/SDF/YAML |

## System Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic"] -->|"/scan, /odom, /tf, /clock"| BR["ros_gz_bridge"]
    BR -->|"/scan"| A["AMCL / SLAM Toolbox"]
    BR -->|"/scan"| C["Global & Local Costmaps"]
    BR -->|"/scan"| VG["velocity_guard (SOLE /cmd_vel publisher)"]
    MM["mission_manager (amr_mission)"] -->|"NavigateToPose"| NAV["Nav2 (A* + DWB + Velocity Smoother)"]
    NAV -->|"/cmd_vel_requested"| VG
    VG -->|"/cmd_vel (Twist)"| BR
    BR -->|"/model/atlas/cmd_vel"| GZ
```

Full package graph, TF tree, lifecycle details, state machines, and sequence diagrams: **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**.

## Package Structure

| Package | Build | Description |
| --- | --- | --- |
| [amr_description](src/amr_description) | `ament_cmake` | URDF/Xacro chassis, wheels, caster, LiDAR, `display.launch.py`, URDF tests |
| [amr_simulation](src/amr_simulation) | `ament_cmake` | `warehouse.sdf`, `empty_warehouse.sdf`, `bridge.yaml`, `simulation.launch.py`, `world.launch.py` |
| [amr_navigation](src/amr_navigation) | `ament_cmake` | SLAM Toolbox, saved warehouse map, AMCL, Nav2 configs, launches, RViz views |
| [amr_safety](src/amr_safety) | `ament_cmake` | Pure C++17 `guard_logic` library, `velocity_guard` node, GoogleTest suite |
| [amr_mission](src/amr_mission) | `ament_python` | `mission_logic.py` FSM, `mission_manager.py` action client, `waypoints.yaml`, pytest suite |
| [amr_bringup](src/amr_bringup) | `ament_cmake` | Unified mode-based `bringup.launch.py` and launch verification tests |

## Installation, Build & Quickstart

Requirements: Ubuntu 24.04 LTS (WSL2 or native) with ROS 2 Jazzy Desktop, Gazebo Harmonic, `ros_gz`, `slam_toolbox`, and `navigation2`. Full commands and troubleshooting: **[docs/QUICKSTART.md](docs/QUICKSTART.md)**.

```bash
source /opt/ros/jazzy/setup.bash
cd <your_workspace>   # e.g. ~/amr_ws
rosdep check --from-paths src --ignore-src --rosdistro jazzy
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

### Unified Bringup Modes (Headless WSL2 Defaults)

```bash
# 1. Robot description only (no Gazebo/SLAM/Nav2)
ros2 launch amr_bringup bringup.launch.py mode:=description gui:=true rviz:=true

# 2. SLAM mapping (run remapped teleop in a second terminal)
ros2 launch amr_bringup bringup.launch.py mode:=mapping gui:=false rviz:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_requested

# 3. Map-based localization + guarded Nav2 (recommended headless)
ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=false rviz:=false

# 4. Mission mode (never auto-dispatches; initialize AMCL first, then start explicitly)
ros2 launch amr_bringup bringup.launch.py mode:=mission gui:=false rviz:=false
ros2 run amr_mission mission_manager --ros-args -p use_sim_time:=true
```

In navigation/mission mode, set **2D Pose Estimate** near `(0.0, 0.0)` facing `+X` and nudge Atlas slightly so AMCL converges (`sigma_xy <= 0.35 m`, `sigma_yaw <= 0.35 rad`).

## Safety Mechanisms

- `velocity_guard` is the **sole `/cmd_vel` publisher** in `mapping`, `navigation`, and `mission` modes (`velocity_smoother` publishes `/cmd_vel_requested`).
- Finite validation, velocity clamping (`0.25 m/s` linear, `0.80 rad/s` angular), direction-aware swept-footprint collision checks, safe retreat, E-stop latch (`/safety/estop`), and steady-clock watchdogs (`scan_timeout_s = 0.50 s`, `cmd_timeout_s = 0.50 s`).
- Graceful `SIGINT`/`SIGTERM` publishes zero `/cmd_vel` before shutdown; abrupt `SIGKILL`/crash leaves DiffDrive holding the last velocity (`0.09120 m` drift in `0.6 s`, documented in M7.G).
- Isolated M7.4 latencies ([m74_guard_latency.csv](docs/results/m74_guard_latency.csv)): obstacle stop `p99 = 29.979 ms` (`<= 150 ms`), cmd/scan watchdogs `<= 529 ms` (`<= 600 ms`).

## Testing & Reproducibility

Clean isolated-overlay validation (`M9.3`, [m93_clean_build_summary.json](docs/results/m93_clean_build_summary.json)):
- `rosdep check`: **All system dependencies have been satisfied** (`0` hardcoded home paths in `src/`).
- Fresh build (`6/6` packages, `--parallel-workers 2`): **`27.468 s`**, `0` errors, `0` warnings.
- Regression suite (`ROS_DOMAIN_ID=111`, within FastDDS `0..232` limit): **`121 tests, 116 passed, 5 skipped, 0 errors, 0 failures`** (`5` skipped checks are upstream ROS 2 Jazzy `ament_cppcheck` skipping `cppcheck 2.13.0` for performance; direct `cppcheck --library=googletest` reports `0` errors / `0` warnings).

```bash
ROS_DOMAIN_ID=111 colcon test --parallel-workers 2 --return-code-on-test-failure
colcon test-result --all --verbose
```

## Verified Benchmark Results (M9.4 — Partial Acceptance)

Ten independently initialized headless 3-station missions (`station_a -> station_b -> station_c`, frozen protocol [m94_protocol.json](docs/results/m94_protocol.json)). Full report: **[docs/results/m94_benchmark_report.md](docs/results/m94_benchmark_report.md)**.

| Metric | Measured Result | Evidence |
| --- | --- | --- |
| Nominal mission completion | **9/10 (`90.0%`)** (target `>= 80%`) | [m94_episodes.csv](docs/results/m94_episodes.csv) |
| Planned waypoints reached | **28/30 (`93.3%`)** | [m94_waypoints.csv](docs/results/m94_waypoints.csv) |
| Dispatched goals succeeded | **28/29 (`96.6%`)** | [m94_waypoints.csv](docs/results/m94_waypoints.csv) |
| GT tolerance compliance (`<= 0.25 m / 0.25 rad`) | **28/28 (`100.0%`)** of reached goals | [m94_accuracy.png](docs/results/m94_accuracy.png) |
| GT position error (mean / P95) | **`0.1353 m`** / **`0.1674 m`** | [m94_benchmark_summary.json](docs/results/m94_benchmark_summary.json) |
| GT orientation error (mean / max) | **`0.1302 rad`** / `0.2146 rad` | [m94_benchmark_summary.json](docs/results/m94_benchmark_summary.json) |
| Mean RTF (10 nominal episodes) | **`0.515`** (secondary ref `0.55`) | [m94_performance.png](docs/results/m94_performance.png) |
| Nominal failures | `1` (`ep_07`: `SCAN_STALE`, kept in denominator) | [m94_ep_07.txt](docs/results/m94_ep_07.txt) |
| `/cmd_vel` ownership violations | **`0`** | [m94_episodes.csv](docs/results/m94_episodes.csv) |

Separate fault-injection experiments (outside nominal denominator, [m94_faults.csv](docs/results/m94_faults.csv)): **F1** goal timeout canceled cleanly with physical stop; **F2** uninitialized localization dispatched `0` goals; **F3** stale-command watchdog (`500 ms` configured) produced zero `/cmd_vel` in `546.82 ms` (`F3_repeat`) with `590.35 ms` GT settling and `0.0423 m` stop distance.

## WSL2 Performance Comparison (M9.5)

Controlled comparison on **AMD Ryzen 5 5500U** (6C/12T, `7619 MiB` WSL2 RAM, `n = 3` trials/config, 20 s steady-state workload). Full report: **[docs/results/m95_performance_report.md](docs/results/m95_performance_report.md)**.

| Config | GUI / RViz | Mean RTF | Scan Hz (wall) | Worst Scan Gap | Tree RSS Peak |
| --- | :---: | :---: | :---: | :---: | :---: |
| **A (Recommended)** | `false / false` | **`0.522`** | `5.21 Hz` | `442.0 ms` | `1018.1 MiB` |
| **B (Interactive)** | `false / true` | `0.351` | `3.50 Hz` | `478.2 ms` | `1300.9 MiB` |
| **C** | `true / false` | `0.426` | `4.25 Hz` | `388.4 ms` | `1592.3 MiB` |
| **D** | `true / true` | `0.304` | `3.03 Hz` | `486.5 ms` | `1874.3 MiB` |

![M9.5 WSL2 Performance Comparison](docs/results/m95_performance_comparison.png)

## Known Limitations

- **Simulation-only:** Tested on WSL2 Ubuntu 24.04.4 LTS with Gazebo Harmonic; no physical hardware.
- **No contact sensors:** Collision checks use a LiDAR minimum-range proxy (`0.14 m` threshold) and sampled separating-axis checks; brief between-sample contacts could be missed.
- **Small fixed benchmark:** `10` episodes in one static `8 × 6 m` warehouse with fixed waypoints; not a claim of production reliability.
- **AMCL motion-triggered updates:** `/amcl_pose` publishes only on `/initialpose` or motion `>= 0.10 m` / `0.15 rad`; `mission_manager` defaults `max_amcl_pose_age_s` to `30.0 s` and relies on continuous `map -> base_link` TF freshness.
- **`SCAN_STALE` sensitivity & RTF:** Headless mean RTF (`0.522` in M9.5, `0.515` in M9.4) is below the `PLAN.md` `0.55` reference. Wall-time scan gaps hit `442–486 ms` against the `500 ms` steady-clock watchdog (confirmed mechanism for `ep_07`; `scan_timeout_s` intentionally unchanged).
- **Upstream Jazzy shutdown quirks:** `ep_10` required `lifecycle_manager` `SIGKILL (-9)` after `10.0 s` `SIGTERM`; F2/F3 hit `planner_server` `SIGABRT (-6)` when interrupted mid-`on_activate` without `/initialpose` (`0` survivors in all runs).
- **Skipped static analysis:** `5` `ament_cppcheck` skips from upstream Jazzy `cppcheck 2.13.0` handling (direct `cppcheck --library=googletest` passes cleanly).
- **Demo video:** Short 54-second live-recorded highlight cut added in [`docs/assets/Atlas_AMR_Short_Demo.mp4`](docs/assets/Atlas_AMR_Short_Demo.mp4) (`1280×720` H.264, simulation-only). Full 3-minute demo (`Atlas_AMR_Demo.mp4`) is generated locally via `docs/diagnostics/build_m97_video.py`.

## Roadmap & Release Readiness

See **[docs/RELEASE_READINESS.md](docs/RELEASE_READINESS.md)** for full milestone status, partial acceptance criteria, open items, M9.7 demo tasks, and M9.G release gate requirements.

## Future Improvements

- Hardware bringup / `ros2_control` integration and physical E-stop relay.
- Gazebo contact sensors for direct collision ground truth.
- Multi-map / dynamic-obstacle benchmark suites and CI smoke testing.
- IMU + EKF (`robot_localization`) sensor fusion.

## Author & Acknowledgments

**Yash Surve** — Project author and maintainer. Built with open-source packages from ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox, and Nav2. Licensed under Apache-2.0.
