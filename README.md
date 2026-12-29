# Atlas AMR

Autonomous indoor warehouse inspection and waypoint patrol robot simulation, built with ROS 2 Jazzy Jalisco, Gazebo Harmonic, RViz2, SLAM Toolbox and Nav2 on Ubuntu 24.04 (WSL2).

## Status

M0 through M6 are complete. The `amr_description` package provides the validated Atlas URDF/Xacro model (including the optional Gazebo `gpu_lidar`), `amr_simulation` provides the integrated Gazebo Harmonic warehouse world, ROS–Gazebo bridge and RViz2 verification, and `amr_navigation` provides SLAM Toolbox mapping, the saved `warehouse` map, AMCL localization, and Nav2 single-goal navigation.

## Platform

- OS: Ubuntu 24.04 Noble (WSL2)
- ROS 2: Jazzy Jalisco
- Simulator: Gazebo Harmonic
- Workspace: `~/amr_ws` (separate from any existing ROS workspace)

## Repository contents

- `AGENTS.md` — agent operating rules
- `PROJECT_CONTEXT.md` — project objectives, scope, design assumptions and interface contracts
- `PLAN.md` — milestone roadmap and acceptance criteria
- `TASKS.md` — task list and evidence log
- `src/` — ROS packages (created per milestone)

## Approved simulation design assumptions

Recorded in `PROJECT_CONTEXT.md` section 2.1:

| Item | Approved value |
| --- | --- |
| Chassis | 0.36 m × 0.30 m × 0.12 m |
| Wheel radius / width | 0.05 m / 0.035 m |
| Wheel separation | 0.34 m center-to-center |
| Ground clearance | 0.03 m |
| Rear caster | radius 0.015 m at x = -0.145 m |
| Chassis CoM offset | x = -0.045 m from base_link |
| Laser frame z | 0.22 m above base_link |
| Pedestal | radius 0.03 m, height 0.05 m |
| Assumed total mass | 5 kg |

## Milestones

- M0 — Environment and new workspace baseline (complete)
- M1 — Minimal robot description (complete)
- M2 — Simulated drive, physics, differential drive, odometry (complete)
- M3 — LiDAR and repeatable warehouse world (complete)
- M4 — SLAM Toolbox mapping and saved map (complete)
- M5 — Offline map loading and AMCL localization (complete)
- M6 — Nav2 single-goal navigation and costmaps
- M7 — Original C++ velocity guard
- M8 — Original Python mission manager
- M9 — Bringup, reproducibility and portfolio

## Build

Source only the Jazzy overlay and build the intended package:

```
source /opt/ros/jazzy/setup.bash
cd ~/amr_ws
colcon build --symlink-install --packages-select <package> --parallel-workers 2
source install/setup.bash
```

Do not source another ROS workspace or modify `.bashrc`. This repository is simulation-only unless explicitly authorized.

## M1 display verification

Build and source the description package:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/amr_ws
colcon build --symlink-install --packages-select amr_description --parallel-workers 2
source install/setup.bash
```

Interactive RViz launch:

```bash
ros2 launch amr_description display.launch.py gui:=true rviz:=true
```

Headless launch branch checks:

```bash
ros2 launch amr_description display.launch.py gui:=false rviz:=false
ros2 launch amr_description display.launch.py gui:=true rviz:=false
```

M1 verifies the `base_link` fixed frame, `/joint_states`, the wheel and laser TF transforms and the complete robot description.

Useful TF and validation commands:

```bash
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link left_wheel_link
ros2 run tf2_ros tf2_echo base_link laser_link
ros2 run tf2_tools view_frames
colcon test --packages-select amr_description --return-code-on-test-failure
```

The TF graph artifact is stored in `docs/images/frames_2026-12-27_20.55.43.pdf` and `docs/images/frames_2026-12-27_20.55.43.gv`.

## M2 acceptance results

The current production simulation passed a fresh Jazzy two-worker build and all
19 regression results on 2026-12-28. Timestamped Gazebo ground truth verified
bounded forward/reverse, clockwise/counterclockwise and combined motion. Maximum
per-maneuver errors were **0.354% distance** and **0.5254% yaw**, within the
requested 1% and 2% thresholds. Straight runs measured 1.99500 m forward and
2.00100 m reverse. Over-limit commands clamped to ±0.25 m/s and ±0.8 rad/s.
Explicit zero commands stopped motion.

The default model retains 35 mm wheel collisions. Gazebo mode uses the approved
4 mm collision cylinders, retaining 35 mm visuals, 50 mm radius, 340 mm
separation, mass and inertia. Each collision face ends 15.5 mm inside its visual
face. Sampled peak pitch was 0.00005632 degrees and chassis clearance remained
at least 29.9998 mm.

Gazebo and RViz ran together with valid TF. Integrated PID-only and process-group
SIGINT shutdown checks passed with zero survivors. All numerical results and
partial-run limitations are recorded in [TASKS.md](TASKS.md). Measurements are in
[the final summary](docs/results/m2_final_acceptance_summary.csv) and
[timestamped data](docs/results/m2_final_acceptance_timeseries.csv).

Harmonic ignores the requested 25 Hz joint-state rate in this installation.
Prior measurements were near 990 Hz in simulation time, with lower wall-time
rates. The historical 10.294% yaw event remains unexplained and was not reproduced
in fresh A/B or final production checks. Accuracy thresholds apply per maneuver,
with rest-to-rest comparisons. Contact-force verification remains outside this
geometric stability check.

M2 is approved complete. The controlled-motion video was manually recorded.
The historical yaw anomaly remains documented as unresolved, and the
joint-state-rate and GUI timeout limitations are explicitly accepted. M3
awaits explicit approval.

Run the installed simulation after sourcing Jazzy and this workspace.

```bash
ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=true rviz:=true
```

## M3 perception and warehouse results

Added an optional planar `gpu_lidar` (`atlas_lidar`) on `laser_link` (`gazebo:=true` only: `360` samples, `±3.141593 rad`, `10 Hz`, `0.12–8.0 m`, `0.01 m` resolution, Gaussian noise `stddev=0.01 m`, `gz_frame_id=laser_link`), bridged `/model/atlas/scan` → `/scan` with `SENSOR_DATA` QoS (`BEST_EFFORT`/`VOLATILE`), and created the `8 × 6 m` static primitive `warehouse.sdf` (`9` models, `Sensors`/`ogre2`, shadows disabled). Minimum aisle width is `1.20 m` (north cross-aisle; central aisle `2.10 m`, outer corridors `1.35 m`, west pilaster gap `1.30 m`, east end `1.60 m`), and spawn `(0, 0, 0)` clears the nearest obstacle by `1.05 m`.

**Measured automated results (2026-12-28):**
- Clean Jazzy two-worker build and `colcon test` passed (`20` tests, `0` errors, `0` failures, `0` skipped).
- All `937` `/scan` messages across sustained/smoke runs had `360` ranges, `laser_link` frame, `10.000 Hz` simulation rate, strictly increasing timestamps, and `0` NaNs.
- Stationary cardinal means matched analytical `4.00 / 4.00 / 3.00 / 1.05 m` targets within `±0.05 m` (`4.0017 / 3.9978 / 3.0017 / 1.0439 m` GUI-off; `3.9980 / 4.0007 / 2.9997 / 1.0485 m` GUI-on). A `1.00830 m` forward move updated East/West/North to `2.9910 / 5.0099 / 1.0476 m`.
- Over 60 wall seconds with RViz active: `warehouse` GUI-off achieved `7.503 Hz` wall / `RTF 0.7503` / `806672 KiB` peak summed RSS / `0.416 s` `SIGINT` shutdown; GUI-on achieved `4.987 Hz` wall / `RTF 0.4987` / `1399500 KiB` peak summed RSS / `0.869 s` shutdown (zero survivors).
- Artifacts: [m34_scan_overlay.png](docs/images/m34_scan_overlay.png), [m34_scan_measurements.csv](docs/results/m34_scan_measurements.csv), [m34_validation_summary.json](docs/results/m34_validation_summary.json), [m33_warehouse_smoke.csv](docs/results/m33_warehouse_smoke.csv), and [m31_native_lidar_smoke.csv](docs/results/m31_native_lidar_smoke.csv).

**Owner-reported verification & known limitations:**
- The owner manually completed and confirmed the warehouse corridor loop and accepted the GUI performance (`RTF 0.4987`).
- Per-message TF publisher-GID attribution was unavailable in the installed Jazzy `rclpy` diagnostic API; ownership is supported by the live publisher graph (`ros_gz_bridge` + `robot_state_publisher`), observed parent frames, and config.
- `scan_time` and `time_increment` are `0.0` in bridged `/scan` messages.

## M4 mapping results

Map saved with `nav2_map_server map_saver_cli` (owner-completed manual warehouse exploration):

```bash
source /opt/ros/jazzy/setup.bash
source ~/amr_ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/src/amr_navigation/maps/warehouse --ros-args -p use_sim_time:=true
```

- Artifacts: `src/amr_navigation/maps/warehouse.pgm` and `src/amr_navigation/maps/warehouse.yaml` (installed by `amr_navigation` CMake into `share/amr_navigation/maps/`).
- `warehouse.yaml`: `image: warehouse.pgm` (relative), `mode: trinary`, `resolution: 0.050`, `origin: [-4.136, -3.101, 0]`, `negate: 0`, `occupied_thresh: 0.65`, `free_thresh: 0.196`.
- `warehouse.pgm`: 164 × 124 px at 0.05 m → 8.2 × 6.2 m extent. Cells: free 16,727, occupied 1,512, unknown 2,097.
- Corridor continuity: flood fill from spawn center reached 16,708/16,727 free cells (99.89%); corridors connected.
- Validated with isolated `map_server` (lifecycle configure + activate): published `/map` OccupancyGrid `frame_id=map`, `resolution=0.05`, `width=164`, `height=124`, `origin [-4.136, -3.101, 0]`, identity orientation. AMCL/full Nav2 not run. No map geometry modified.

Recommended daily launch (headless Gazebo + RViz):

```bash
ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=false rviz:=true
# M2 regression world: world:=empty_warehouse

## License

Apache-2.0 proposal; review licenses of any reused assets or code.


## M5 localization validation

M5 (`amr_navigation` `map_server`, `amcl`, `lifecycle_manager_localization`, `localization.launch.py`, and `localization.rviz`) is complete (2026-12-28).

Launch in three clean Jazzy terminals (`source /opt/ros/jazzy/setup.bash && source ~/amr_ws/install/setup.bash`):

```bash
ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=false rviz:=false
ros2 launch amr_navigation localization.launch.py
rviz2 -d $(ros2 pkg prefix amr_navigation)/share/amr_navigation/rviz/localization.rviz --ros-args -p use_sim_time:=true
```

**Verified results (2026-12-28):**
- Clean Jazzy two-worker build passed all packages; `colcon test` passed `29` results (`0` errors, `0` failures, `0` skipped).
- Independent perimeter-feature world-to-map alignment (`+0.02375 m, +0.02593 m, -0.00489 rad`, `29 mm` perimeter RMS) kept all tested post-settle errors within limits:
  - Straight (`2 m`): `0.03140 m` XY, `0.00857 rad` yaw.
  - Corridor loop (`~16 m` around `shelf_south`, `151` samples): `0.04909 m` XY RMSE (≤0.10), `0.13740 m` max XY (≤0.15), `0.01944 rad` max yaw (≤0.12), final `0.03856 m` / `0.00034 rad`.
  - Corner recovery (`2.5 m` from `+0.40 m, +0.40 rad` perturbation): converged to `0.0636 m` XY (≤0.15), `0.0018 rad` yaw (≤0.12), `sigma_yaw = 0.0826 rad` (≤0.12).
- Ordinary motion-triggered covariance (`190` `/amcl_pose` messages without `/request_nomotion_update`): `100%` finite, symmetric (`max_err = 1.78e-15`), PSD (`min_eig_xy = 0.000883`), zero numerical warnings; restart ordinary nudge converged to `0.06283 m` / `0.02014 rad` with positive diagonal `[0.11137, 0.01093, 0.01148]`.
- Weighted particle concentration after settling (`301` particles): `0.09797 m` / `0.08089 m` weighted XY RMS, circular resultant `R = 0.9978` / `0.9966`, and `99.34%` weight within `(0.30 m, 0.25 rad)` (note: `GEMINI_M5_DESIGN.md` specifies no formal numeric unimodality threshold).
- TF graph (`docs/results/m5_final_tf_frames.pdf`/`.gv`): unique `map -> odom` from `/amcl`, `odom -> base_link` from `/ros_gz_bridge`, zero `slam_toolbox`, sole `/map` from `/map_server`, clean `SIGINT` shutdown (`0` survivors).
- Performance & limitations: headless Gazebo + localization (no RViz) measured `RTF = 0.66909` (`48.77%` memory, meets `>= 0.65`). RViz-enabled runs showed lower RTF (`0.41881` with full diagnostics/motion; `0.62200` in an `env -i` run where `rviz2` aborted at startup due to missing `DISPLAY`, not a runtime/shutdown defect — with a valid display, RViz rendered `docs/images/m5_localization_validation.png` at `29 fps` and exited `rc=0` in `0.366 s`), accepted as a documented WSL2 GUI performance limitation.

## M6 autonomous navigation validation (complete)

- M6.1 (`nav2.yaml`), M6.2 (`navigation.launch.py`), and M6.3 (`navigation.rviz`) are implemented and verified (`30` passing `colcon test` results).
- **The owner approved M6.G after all eight cases passed.** T1–T6 reached their goals, T7 aborted at an obstructed goal and T8 honored cancellation. Both costmaps now accept returns from the laser at 0.22 m. Atlas cleared the preplaced warehouse blocker and reached the suite goal with 0.1000 m position error and 0.1950 rad yaw error against Gazebo ground truth. When the box appeared during motion, Atlas passed it with at least 0.234 m sampled clearance and reached the goal with errors of 0.1663 m and 0.1654 rad. [Measurements and limitations](docs/results/m64_t6/report.md)
- The original scan height limit of 0.0 m caused a false success with 1.3599 m position error on replay. Both scan sources now allow 2.0 m. From spawn, errors were 0.1274 m / 0.1928 rad without the box and 0.1497 m / 0.0768 rad with it preplaced.
- One lifecycle startup failed and one setup goal timed out. Both attempts are recorded separately. Clearance uses sampled Gazebo poses because Atlas lacks contact sensors. The longest gap during box insertion was 0.476 s.
- The separate RViz shutdown retest exited cleanly in 0.796 s. The cause of the earlier shutdown crash remains open. [RViz evidence](docs/results/m64_t6/rviz_check/rviz.log)
