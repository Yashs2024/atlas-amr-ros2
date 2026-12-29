# Atlas AMR — Portfolio, Resume & Asset Manifest

All metrics below are strictly verified from repository evidence (`M0`–`M9.6`). **No physical hardware deployment, industrial certification, or production readiness is claimed.**

## 1. Project Title
**Atlas AMR — Autonomous Warehouse Mobile Robot in ROS 2 Jazzy & Gazebo Harmonic**

## 2. Short Description
A simulation-first differential-drive autonomous mobile robot integrating SLAM Toolbox, AMCL, Nav2, an independent C++17 velocity safety guard, and a Python waypoint mission manager with reproducible benchmarking and automated regression testing.

## 3. Detailed Technical Description
Atlas AMR is organized into six ROS 2 Jazzy packages (`amr_description`, `amr_simulation`, `amr_navigation`, `amr_safety`, `amr_mission`, `amr_bringup`). It models a `0.36 × 0.30 × 0.12 m` differential-drive platform with a `360°` planar `gpu_lidar` operating inside an `8 × 6 m` static warehouse world (`warehouse.sdf`). Mapping uses async online SLAM Toolbox (`0.05 m/cell`), localization uses AMCL validated against an independent perimeter-fitted map-to-world transform, and navigation combines NavFn A*, DWB (`ObstacleFootprint`), and velocity smoothing. Two original modules provide core autonomy and safety: a zero-ROS-dependency C++17 `velocity_guard` enforcing swept-footprint collision checks, conservative momentum tracking, E-stop latching, and steady-clock watchdogs as the sole `/cmd_vel` publisher; and a Python `mission_manager` supervising sequential `NavigateToPose` goals with monotonic `attempt_id` callback rejection, dual-clock timeouts, confirmed cancellation, `/mission/status` JSON, and flushed CSV reports.

## 4. Technology Stack
ROS 2 Jazzy Jalisco · Gazebo Harmonic (v8) · Nav2 · SLAM Toolbox · AMCL · TF2 · `ros_gz_bridge` · C++17 (`rclcpp`, GoogleTest, `cppcheck 2.13.0`) · Python 3 (`rclpy`, `pytest`, `flake8`, `pep257`) · URDF/Xacro · SDF · YAML · Ubuntu 24.04.4 LTS (WSL2)

## 5. ATS-Friendly Resume Bullet Points (Verified Results Only)
- Engineered a **6-package ROS 2 Jazzy** differential-drive AMR in **Gazebo Harmonic** integrating `360°` LiDAR, TF2, SLAM Toolbox, AMCL, and Nav2 (NavFn A* + DWB) for autonomous indoor warehouse navigation.
- Built an independent **C++17 `velocity_guard`** node as the sole `/cmd_vel` publisher with swept-footprint collision checking, E-stop latching, and `0.50 s` steady-clock watchdogs (`p99 = 29.979 ms` isolated obstacle-stop latency).
- Developed a **Python `mission_manager`** `NavigateToPose` client with a ROS-independent FSM, monotonic `attempt_id` race-condition guards, dual-clock timeouts, confirmed cancellation, and flushed CSV mission reporting.
- Benchmarked autonomous multi-station missions across **10 trials** (**9/10 completed**, **28/30 planned / 28/29 dispatched waypoints reached**, **0.1353 m** mean GT XY error, **0.1302 rad** mean yaw error) and **12 controlled WSL2 performance trials**.
- Verified clean isolated-overlay reproducibility with **121 automated tests** (**116 passed, 5 upstream `ament_cppcheck` skips, 0 errors, 0 failures**), `rosdep` compliance, and **zero** `/cmd_vel` ownership violations.

## 6. GitHub Repository Description
`Simulation-first ROS 2 Jazzy & Gazebo Harmonic warehouse AMR with SLAM, AMCL, Nav2, a C++17 velocity safety guard, Python waypoint missions, and reproducible benchmarks.`

## 7. Suggested GitHub Topics
`ros2` `ros2-jazzy` `gazebo-harmonic` `nav2` `slam-toolbox` `amcl` `autonomous-mobile-robot` `robotics` `cpp17` `python` `tf2` `wsl2`

## 8. LinkedIn Project Announcement Draft
> Excited to share **Atlas AMR**, a simulation-first autonomous warehouse robot built with **ROS 2 Jazzy**, **Gazebo Harmonic**, and **Nav2** on WSL2!
>
> Beyond integrating SLAM Toolbox, AMCL, and Nav2 (A* + DWB), I built two original modules from scratch:
> - A **C++17 `velocity_guard`** sitting as the sole `/cmd_vel` publisher with swept-footprint collision checks, E-stop latching, and steady-clock watchdogs.
> - A **Python `mission_manager`** supervising sequential multi-station `NavigateToPose` goals with race-condition-safe callback tracking, dual-clock timeouts, and CSV reporting.
>
> Across a frozen 10-trial headless benchmark (honestly keeping failures in the denominator): **9/10 missions completed**, **28/30 planned waypoints reached** (**28/29 dispatched**), **0.1353 m** mean ground-truth position error, **0.1302 rad** mean yaw error, and **116/121 tests passing** (0 failures, 5 upstream `ament_cppcheck` skips) in a clean isolated overlay.
>
> Check out the architecture diagrams, benchmarks, and quickstart guide here: `<repo-link>` (demo video coming next!).

## 9. Sixty-Second Interview Project Pitch
"Atlas AMR is a simulated warehouse mobile robot I built in ROS 2 Jazzy and Gazebo Harmonic to go beyond tutorials and practice real robotics software engineering. It maps an 8-by-6 meter warehouse with SLAM Toolbox, localizes with AMCL, and navigates with Nav2. My two original contributions are safety and mission autonomy: first, a pure C++17 `velocity_guard` node that acts as the sole `/cmd_vel` publisher, validating every Twist command against a swept robot footprint, conservative momentum bounds, E-stop latch, and steady-clock watchdogs. Second, a Python `mission_manager` with a tested state machine that handles sequential `NavigateToPose` goals, stale async callbacks, dual-clock timeouts, and confirmed cancellation. I validated the whole stack from a clean isolated workspace across 121 automated tests, 10 headless benchmark missions—where 9 of 10 completed with 0.135 m mean ground-truth position error—and 12 WSL2 performance trials."

## 10. Verified Achievements & Known Limitations
- **Verified:** 6-package isolated build (`27.468 s`, 0 errors/warnings); 121 tests (116 passed, 5 skipped, 0 failures/errors); 9/10 missions, 28/30 planned / 28/29 dispatched waypoints, 28/28 reached goals inside `0.25 m / 0.25 rad`; F1/F2/F3 fault tests passed; 12 WSL2 perf trials completed cleanly.
- **Limitations:** Simulation-only (no hardware, no Gazebo contact sensors); small fixed `8 × 6 m` benchmark; motion-triggered AMCL updates; headless mean RTF `0.522` (below `0.55` target); `ep_07` `SCAN_STALE` (transient WSL2 stall, watchdog kept at `0.50 s`); upstream Jazzy `lifecycle_manager` `SIGKILL` (`ep_10`) and `planner_server` `SIGABRT` (F2/F3 mid-activation); demo video pending manual capture.

---

## 11. Portfolio Asset Manifest

| Asset Path | Status | Caption / Content | Provenance & Limitations |
| --- | :---: | --- | --- |
| `docs/images/m34_scan_overlay.png` | Available | 360° LiDAR scan overlay in warehouse | M3.4 automated perception run |
| `docs/images/m5_localization_validation.png` | Available | AMCL localization on saved warehouse map | M5 RViz2 validation |
| `docs/images/m82_warehouse_stations.png` | Available | Verified 3-station occupancy map | M8.2 programmatic clearance check |
| `docs/images/m86_mission_trajectory.png` | Available | Aligned GT 3-station trajectory + F1 cancel | M8.6 headless Gazebo run |
| `docs/results/m94_accuracy.png` | Available | Per-station GT XY/yaw error distributions | M9.4 10-episode benchmark (`n=28` reached) |
| `docs/results/m94_performance.png` | Available | Episode durations, RTF & WSL RAM | M9.4 10-episode benchmark |
| `docs/results/m94_trajectories.png` | Available | All 10 nominal GT trajectories | M9.4 benchmark (includes `ep_07` cancel) |
| `docs/results/m95_performance_comparison.png` | Available | A/B/C/D headless vs GUI/RViz comparison | M9.5 (`n=12` trials, Ryzen 5 5500U WSL2) |
| `docs/images/frames_2026-12-27_20.55.43.pdf` | Available | `view_frames` TF diagram | M1.5 `base_link` TF verification |
| `docs/images/m97_description_rviz.png` | **Missing** | URDF model + TF + sliders screenshot | Requires manual owner capture |
| `docs/images/m97_gazebo_warehouse.png` | **Missing** | Gazebo Harmonic 3/4 warehouse screenshot | Requires manual owner capture |
| `docs/images/m97_nav2_planning.png` | **Missing** | Live Nav2 costmaps + global/local path | Requires manual owner capture |
| 3-minute demo video | **Missing** | Storyboarded walkthrough (`DEMO_GUIDE.md`) | Requires manual owner recording |
