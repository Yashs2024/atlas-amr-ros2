# Atlas AMR — Final Release Audit (`M9.G`)

**Date:** 2026-12-29
**Baseline Commit:** `045fbde` (`M9.7` documentation checkpoint; M9.G audit uncommitted)
**Release Recommendation:** **`CONDITIONAL`**

The software stack, clean isolated build, automated regression suite, safety gate ownership, and live headless 3-station mission execution all **pass**. A `CONDITIONAL` recommendation is issued strictly because of the honestly preserved partial acceptance items below (original M9.4 `SCAN_STALE`/shutdown anomalies, unmet `0.55` mean RTF target on WSL2, 5 upstream `ament_cppcheck` skips, simulation-only validation, and pending manual screenshots, video, and live Mermaid visual rendering).

---

## 1. Architecture & Package Inventory

| Package | Build Type | License | Role |
| --- | --- | --- | --- |
| `amr_description` | `ament_cmake` | `Apache-2.0` | Differential-drive URDF/Xacro, inertias, collisions, optional Gazebo plugin include |
| `amr_simulation` | `ament_cmake` | `Apache-2.0` | `warehouse.sdf`, `empty_warehouse.sdf`, `bridge.yaml`, `simulation.launch.py`, `world.launch.py` |
| `amr_navigation` | `ament_cmake` | `Apache-2.0` | SLAM Toolbox, saved `warehouse.{yaml,pgm}`, AMCL, Nav2 stack & RViz views |
| `amr_safety` | `ament_cmake` | `Apache-2.0` | Pure C++17 `guard_logic` + `velocity_guard` node (sole `/cmd_vel` publisher) |
| `amr_mission` | `ament_python` | `Apache-2.0` | Pure-Python `MissionStateMachine`, `waypoints.yaml`, `mission_manager` action client |
| `amr_bringup` | `ament_cmake` | `Apache-2.0` | Unified `bringup.launch.py` (`description`, `mapping`, `navigation`, `mission`) |

## 2. Milestone-by-Milestone Acceptance Matrix

| Milestone | Status | Key Evidence / Notes |
| --- | :---: | --- |
| M0 — Environment | DONE | Ubuntu 24.04.4 LTS, ROS 2 Jazzy, Gazebo Harmonic (v8), WSL2 |
| M1 — Robot Description | DONE | `check_urdf`, `test_urdf.py`, `view_frames` PDF |
| M2 — Drive Physics & Odom | DONE | Motion validation, bridge verified (historical `10.294%` yaw anomaly documented) |
| M3 — LiDAR & Warehouse | DONE | `gpu_lidar` `360°`, `10 Hz` sim, `warehouse.sdf` (`b1b18cb`) |
| M4 — SLAM Toolbox | DONE | Saved `warehouse.{yaml,pgm}` (`0.05 m/cell`) |
| M5 — AMCL Localization | DONE | Independent perimeter-fitted alignment (`5799099`) |
| M6 — Nav2 Single-Goal | DONE | `8/8` corrected suite (`max_obstacle_height: 2.0 m`) |
| M7 — C++ `velocity_guard` | DONE | Sole `/cmd_vel` publisher, live stopping `<= 0.066 m` (`16aca45`) |
| M8 — Python `mission_manager` | DONE | 3-station patrol + timeout cancel + mocks (`8060bab`) |
| M9.1–M9.2 — Unified Bringup | DONE | Shutdown race fixed, `guard_params_file` forwarded, `2×` restarts `rc=0` (`3f550ab`) |
| M9.3 — Clean Isolated Build | DONE | `6/6` built in `27.468 s`, `rosdep` satisfied (`141bbd8`) |
| M9.4 — Benchmark | **PARTIAL** | `9/10` missions, `28/30` planned, `ep_07` `SCAN_STALE`, `ep_10` `SIGKILL`, F2/F3 `SIGABRT` (`c926640`) |
| M9.5 — WSL2 Performance | DONE | `12/12` A/B/C/D trials, root causes confirmed, `RTF` `0.522` headless (`423ff76`) |
| M9.6 — Architecture & Docs | DONE | `README.md`, `ARCHITECTURE.md` (8 Mermaid), `QUICKSTART.md`, `RELEASE_READINESS.md` (`d8110de`) |
| M9.7 — Portfolio & Demo | **PARTIAL** | `DEMO_GUIDE.md`, `PORTFOLIO.md`, `INTERVIEW_GUIDE.md` (`045fbde`); manual captures pending |
| M9.G — Final Release Audit | **CONDITIONAL** | This audit (uncommitted; no push, no tag) |

## 3. Repository Audit

- **Tracked files:** `304` files audited.
- **Build/temp artifacts:** `0` (`build/`, `install/`, `log/`, `__pycache__`, `.pyc`, `.bag`, `.db3` excluded via `.gitignore`).
- **Credentials / secrets:** `0` matches.
- **Hardcoded developer paths in `src/`:** `0`.
- **Licenses:** All `6` `package.xml` manifests consistently specify `Apache-2.0`.
- **Internal links & image references:** `0` broken across `README.md` and all `docs/*.md`.
- **Mermaid rendering:** `9` Mermaid blocks pass structural syntax checks (`0` issues); local `mmdc`/`mermaid-cli` is absent, so **live visual rendering remains pending manual check** (GitHub preview / Mermaid Live Editor).
- **Historical evidence:** All M2–M9.5 CSV/JSON/log/plot evidence preserved untouched.

## 4. Final Build, `rosdep` & Automated Test Evidence

- `rosdep check --from-paths src --ignore-src --rosdistro jazzy` → **`All system dependencies have been satisfied`**.
- **Final build (`M9.G`):** `colcon build --symlink-install --parallel-workers 2` → **`6/6` finished in `3.27 s`** (**incremental build** reusing existing `build/`/`install/` artifacts; **`M9.3` `27.468 s` in `/tmp/atlas_m93_clean_ws` remains the verified fresh clean-build baseline**).
- `colcon test --parallel-workers 2 --return-code-on-test-failure` (`ROS_DOMAIN_ID=105`, `18.4 s`) → **`121 tests, 116 passed, 0 errors, 0 failures, 5 skipped`** (upstream ROS 2 Jazzy `ament_cppcheck` skips `cppcheck 2.13.0`; direct `cppcheck --library=googletest` passed with `0` errors / `0` warnings).

## 5. Final Runtime Regression Evidence (`docs/results/m9g_regression_mission.json`)

1. **Ownership gate check (concurrent cold start):** `mission_manager` detected temporary nudge publisher `['m92_obs_sc', 'velocity_smoother']` on `/cmd_vel_requested` and refused to dispatch any goal (`0` rows, `READINESS_TIMEOUT:CMD_VEL_REQUESTED_OWNER`, `rc=0`, `0` survivors).
2. **Nominal 3-station mission (`m9g_final`, `ROS_DOMAIN_ID=107`):**
   - Outcome: **`COMPLETED`** (`3/3 SUCCEEDED`, `retries=0`, `cancellations=0`, `overlap=0`).
   - Timing & resources: `69.492 s` sim / `119.903 s` wall (**`RTF = 0.58`**), path `14.0901 m`, peak RAM `4072.1 MiB` (`53.45%`).
   - Aligned GT accuracy (`<= 0.25 m / 0.25 rad`): `station_a 0.1454 m / 0.0553 rad`, `station_b 0.1192 m / 0.2006 rad`, `station_c 0.1706 m / 0.1255 rad`.
   - Safety & shutdown: `min_scan = 0.3769 m` (`0` events `< 0.14 m`), `cmd_vel_ownership_ok = true` (`0` violations), final `/cmd_vel = (0.0, 0.0)`, final GT `(0.0, 0.0)`, `shutdown_rc = 0`, `0` survivors.

## 6. Preserved Benchmark Summary (M9.4 & M9.5)

- **M9.4 original baseline (`c926640`, untouched):** `9/10` (`90.0%`) completed missions, `28/30` planned waypoints, `28/29` dispatched goals, `28/28` reached inside tolerances, `0.1353 m` mean GT XY error, `0.1302 rad` mean yaw error, `P95 = 0.1674 m`, mean `RTF = 0.515`.
- **M9.5 WSL2 A/B/C/D (`423ff76`, `n=3` each):** Config A headless `RTF = 0.522` (`1018 MiB` tree RSS), B RViz only `0.351`, C Gazebo GUI only `0.426`, D both `0.304` (`1874 MiB` tree RSS).

## 7. Retained Known Limitations & Outstanding Items

1. **`ep_07` `SCAN_STALE` benchmark failure** (transient WSL2 CPU stall against `500 ms` steady-clock watchdog; `scan_timeout_s` intentionally unchanged).
2. **`ep_10` `lifecycle_manager` `SIGKILL (-9)`** (upstream Jazzy `10.0 s` `SIGTERM` timeout; `0` survivors).
3. **F2/F3 `planner_server` `SIGABRT (-6)`** (upstream Jazzy `nav2_planner` / `class_loader` abort when interrupted mid-`on_activate` without `/initialpose`).
4. **Unmet mean RTF target (`0.55`):** M9.5 Config A mean `0.522` (`M9.4` mean `0.515`).
5. **Five skipped `ament_cppcheck` tests** (upstream Jazzy skips `cppcheck 2.13.0`; direct scan `0` errors/warnings).
6. **Simulation-only & `velocity_guard` process-crash limitation:** No physical hardware and no Gazebo contact sensors (LiDAR proxy only). Graceful `SIGINT`/`SIGTERM` publishes zero `/cmd_vel` before shutdown, **but if `velocity_guard` is forcibly terminated (`SIGKILL`/segfault/OOM), Gazebo DiffDrive retains the last received velocity** (`0.09120 m` drift measured in `0.6 s` during M7.G). `velocity_guard` is a simulation software gate, not certified industrial safety.
7. **Pending manual portfolio tasks:** `m97_description_rviz.png`, `m97_gazebo_warehouse.png`, `m97_nav2_planning.png`, 3-minute demo video, and visual Mermaid rendering verification on GitHub.

## 8. Release Recommendation: `CONDITIONAL`

Ready for private/portfolio publication **with all limitations disclosed**; defer tagging `v1.0.0` until the owner reviews this audit and finishes (or formally waives) the pending M9.7 manual captures.
