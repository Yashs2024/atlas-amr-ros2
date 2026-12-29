# Atlas AMR — Proposed Release Notes (`v1.0.0`, Draft)

> **Draft only — do NOT tag `v1.0.0` until owner approves `docs/FINAL_RELEASE_AUDIT.md`.**

## Highlights

Atlas AMR is a simulation-first differential-drive autonomous mobile robot built with **ROS 2 Jazzy**, **Gazebo Harmonic**, and **Nav2** on Ubuntu 24.04.4 LTS (WSL2).

- **6 modular ROS 2 packages (`Apache-2.0`):** `amr_description`, `amr_simulation`, `amr_navigation`, `amr_safety`, `amr_mission`, and `amr_bringup`.
- **Unified bringup (`amr_bringup`):** Single `bringup.launch.py` supporting `description`, `mapping`, `navigation`, and `mission` modes with headless WSL2 defaults and consistent `guard_params_file` forwarding.
- **Mapping, localization & navigation:** `slam_toolbox` async mapping (`warehouse.{yaml,pgm}`), AMCL localization verified against an independent perimeter-fitted map-to-world alignment, and Nav2 (`NavFn A*` + `DWB` with `ObstacleFootprint`).
- **Original C++17 `velocity_guard` (`amr_safety`):** Pure-logic swept-footprint collision checking, conservative momentum tracking, E-stop latching (`/safety/estop`), and `0.50 s` steady-clock watchdogs as the sole `/cmd_vel` publisher.
- **Original Python `mission_manager` (`amr_mission`):** ROS-independent FSM, monotonic `attempt_id` callback rejection, dual-clock timeouts, confirmed cancellation, `/mission/status` JSON, and flushed CSV reports.

## Verified Metrics

- **Clean isolated build (`M9.3`):** `6/6` packages in `27.468 s` (`0` errors, `0` warnings); `rosdep` satisfied.
- **Automated regression (`M9.G`):** `121` tests (`116` passed, `5` upstream `ament_cppcheck` skips, `0` errors, `0` failures); incremental `3.27 s` rebuild (`M9.3` `27.468 s` remains the verified fresh clean-build baseline).
- **10-episode benchmark (`M9.4`, original baseline):** `9/10` (`90.0%`) completed missions, `28/30` planned waypoints, `28/29` dispatched goals, `28/28` reached goals within `0.25 m / 0.25 rad` (`0.1353 m` mean GT XY error, `0.1302 rad` mean yaw error, `P95 = 0.1674 m`).
- **Final `M9.G` nominal mission:** `COMPLETED` (`3/3 SUCCEEDED`, `RTF = 0.58`, `0` collisions/violations, `0` survivors).
- **WSL2 performance (`M9.5`, Ryzen 5 5500U):** Headless mean `RTF = 0.522` (`1018 MiB` tree RSS); RViz only `0.351`; Gazebo GUI only `0.426`; both `0.304`.

## Known Limitations

- **Simulation-only & `velocity_guard` crash limitation:** No physical hardware or Gazebo contact sensors (LiDAR minimum-range proxy). **If `velocity_guard` is forcibly terminated (`SIGKILL`/crash), Gazebo DiffDrive retains the last received velocity** (`0.09120 m` drift in `0.6 s` measured in M7.G); not certified industrial safety.
- Original M9.4 dataset includes `ep_07` `SCAN_STALE` (transient WSL2 stall; `0.50 s` watchdog retained), `ep_10` forced `lifecycle_manager` `SIGKILL (-9)`, and F2/F3 upstream Jazzy `planner_server` `SIGABRT (-6)`.
- Mean headless RTF (`0.522` M9.5 / `0.515` M9.4) is below the `PLAN.md` `0.55` target.
- `5` upstream Jazzy `ament_cppcheck` skips with `cppcheck 2.13.0` (direct `cppcheck --library=googletest` passes with `0` errors/warnings).
- Manual demo video, 3 screenshots, and live Mermaid visual rendering verification remain pending.

## Documentation

- [README.md](../README.md) · [Architecture](ARCHITECTURE.md) · [Quickstart](QUICKSTART.md) · [Demo Guide](DEMO_GUIDE.md) · [Portfolio](PORTFOLIO.md) · [Interview Guide](INTERVIEW_GUIDE.md) · [Final Release Audit](FINAL_RELEASE_AUDIT.md)
