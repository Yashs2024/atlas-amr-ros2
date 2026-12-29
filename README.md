# Atlas AMR

Atlas is a simulated differential-drive robot that navigates a warehouse using a planar LiDAR, a saved occupancy map and ROS 2 Nav2. Give Atlas a goal in RViz and it can plan around shelves, respond to a newly blocked aisle and stop at the destination.

**M0–M6 complete · ROS 2 Jazzy · Gazebo Harmonic · Ubuntu 24.04 on WSL2**

In the corrected eight-case navigation suite, Atlas reached six reachable goals, aborted at an obstructed goal and honored a cancellation. The tests measured the robot's actual position in Gazebo independently of the pose Nav2 used to report success. [Navigation validation report](docs/results/m64_t6/report.md)

![RViz localization validation with Atlas on the saved warehouse map](docs/images/m5_localization_validation.png)

## How Atlas navigates

Gazebo simulates the robot, wheels and laser. The ROS–Gazebo bridge brings scans, wheel odometry, joint states and simulation time into ROS 2. A mapping session uses SLAM Toolbox to build the warehouse map. A navigation session loads that map and uses AMCL to estimate the robot's pose.

```mermaid
flowchart LR
    G[Gazebo Harmonic] -->|scan and odometry| B[ros_gz_bridge]
    B -->|/scan| A[AMCL]
    M[Map server] --> A
    M --> C[Global and local costmaps]
    B -->|/scan| C
    R[RViz Nav2 Goal] --> N[BT Navigator]
    N --> P[NavFn A* planner]
    C --> P
    P -->|/plan| D[DWB controller]
    C --> D
    D -->|/cmd_vel_nav| V[Velocity smoother]
    V -->|/cmd_vel| B
    B -->|Twist| G
```

AMCL provides `map → odom`, Gazebo supplies `odom → base_link` through the bridge, and the robot state publisher provides `base_link → laser_link`. The global costmap uses the saved map and live scans. The rolling local costmap follows the robot in `odom`. During autonomous operation the velocity smoother owns the final unstamped `/cmd_vel` output.

| Package | Contents |
| --- | --- |
| [amr_description](src/amr_description) | URDF/Xacro chassis, differential drive, caster, simulated LiDAR and description tests |
| [amr_simulation](src/amr_simulation) | Warehouse and empty test worlds, Gazebo spawn, bridge and simulation RViz configuration |
| [amr_navigation](src/amr_navigation) | SLAM Toolbox, warehouse map, AMCL, Nav2 parameters, launch files and RViz views |
| [amr_safety](src/amr_safety) | C++17 `velocity_guard` node, pure collision/watchdog library and GoogleTest suite |
| [amr_mission](src/amr_mission) | Python `mission_manager` action client, state machine, waypoints and pytest suite |
| [amr_bringup](src/amr_bringup) | Unified mode-based `bringup.launch.py` (`description`, `mapping`, `navigation`, `mission`) |

## Install and build

The validated environment uses Ubuntu 24.04 on WSL2 with ROS 2 Jazzy Desktop, Gazebo Harmonic and WSLg for RViz. Start with Jazzy installed and the ROS apt repository configured. While the repository is private, clone with a GitHub account that has read access.

```bash
git clone https://github.com/Yashs2024/atlas-amr-ros2.git ~/amr_ws
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard
# First-time rosdep setup only
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
colcon test --parallel-workers 2 --return-code-on-test-failure
colcon test-result --all --verbose
```

Verified clean isolated build & regression baseline (M9.3, [summary](docs/results/m93_clean_build_summary.json)): `rosdep check --from-paths src --ignore-src --rosdistro jazzy` reports all dependencies satisfied; `6/6` packages build in `27.468 s` with `0` errors/warnings; `colcon test` reports **`121 tests, 0 errors, 0 failures, 5 skipped`** (upstream Jazzy skips `ament_cppcheck` with `cppcheck 2.13.0`; direct `cppcheck --library=googletest` passes with `0` errors/warnings). Use `ROS_DOMAIN_ID` in `0..232` for FastDDS.

## Navigate the warehouse

### Unified bringup (`amr_bringup`, M9.1)

Headless WSL2 defaults (`gui:=false`, `rviz:=false`, `start_mission:=false`, `world:=warehouse`) are enabled in `bringup.launch.py`. Source Jazzy and the workspace overlay in each terminal first:

```bash
source /opt/ros/jazzy/setup.bash
source ~/amr_ws/install/setup.bash

# Robot description only (no Gazebo/SLAM/Nav2)
ros2 launch amr_bringup bringup.launch.py mode:=description gui:=true rviz:=true

# SLAM mapping (start remapped teleop in a second terminal)
ros2 launch amr_bringup bringup.launch.py mode:=mapping gui:=false rviz:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_requested

# Localization + guarded Nav2 (no auto-goal)
ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=false rviz:=true

# Mission stack (never auto-dispatches; initialize AMCL first, then start mission explicitly)
ros2 launch amr_bringup bringup.launch.py mode:=mission gui:=false rviz:=true
ros2 run amr_mission mission_manager --ros-args -p use_sim_time:=true
```

### Component-level launch (M1–M8)

Use four terminals. Run these lines in **each terminal** before its command, starting from a clean shell with only the Atlas overlay.

```bash
source /opt/ros/jazzy/setup.bash
source ~/amr_ws/install/setup.bash
```

1. **Start Gazebo** in terminal 1. Wait for Atlas to spawn. The server runs without the Gazebo window.

   ```bash
   ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=false rviz:=false
   ```

2. **Load the warehouse map and AMCL** in terminal 2. Wait for the localization lifecycle manager to activate its nodes.

   ```bash
   ros2 launch amr_navigation localization.launch.py
   ```

3. **Open RViz** in terminal 3. Use **2D Pose Estimate** at the center of the central aisle, near map coordinates (0, 0). Drag toward positive X to match a fresh spawn. Check that the scan follows the shelf edges and walls.

   ```bash
   rviz2 -d "$(ros2 pkg prefix --share amr_navigation)/rviz/navigation.rviz" --ros-args -p use_sim_time:=true
   ```

4. **Start navigation** in terminal 4 once the pose has settled. Wait for the navigation servers to activate.

   ```bash
   ros2 launch amr_navigation navigation.launch.py
   ```

Select **Nav2 Goal** in RViz and drag an arrow in free space. For a first trip, try the central aisle near (1.20, 0.00) facing positive X. The global plan shows the route and the local plan shows the controller's immediate trajectory. Keep teleoperation closed during navigation. To shut down, cancel the goal, wait for Atlas to stop, then use Ctrl+C in terminals 4, 3, 2 and 1.

### Explore with SLAM Toolbox

Start a fresh simulation using step 1. In separate sourced terminals, run each command below. Drive manually to explore the corridors. The saved [warehouse map](src/amr_navigation/maps/warehouse.yaml) is already included for navigation.

```bash
ros2 launch amr_navigation mapping.launch.py
rviz2 -d "$(ros2 pkg prefix --share amr_navigation)/rviz/mapping.rviz" --ros-args -p use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

![Atlas LiDAR scan overlay during warehouse perception validation](docs/images/m34_scan_overlay.png)

## Validation results

| Check | Measured result | Evidence |
| --- | --- | --- |
| Warehouse mapping | 164 × 124 cells at 0.05 m per cell | [Saved map](src/amr_navigation/maps/warehouse.pgm) |
| AMCL corridor loop | 0.04909 m XY RMSE and 0.13740 m maximum error | [Aligned measurements](docs/results/m5_gate_aligned_errors.csv) |
| Corrected navigation suite | 8/8 expected outcomes. All six reachable goals finished within 0.20 m and 0.25 rad | [Goal results](docs/results/m64_t6/suite_fixed/summary.json) |
| Original blocked aisle after correction | 0.1000 m position error, 0.1950 rad yaw error and 0.509 m minimum sampled box clearance | [Geometry](docs/results/m64_t6/suite_fixed/geometry.json) |
| Box introduced during motion | 0.1663 m position error, 0.1654 rad yaw error and 0.234 m minimum sampled clearance | [Dynamic trial](docs/results/m64_t6/dynamic_spawn/summary.json) |
| Package regression tests | 30 passed across three packages | [Test log](docs/results/m64_t6/test.log) |

A false navigation success exposed a height filter in both costmaps. The laser saw the box at 0.22 m, but the scan sources rejected returns above 0.0 m. Wheel odometry advanced while the chassis was blocked. The replay ended 1.3599 m from the goal. Setting both scan limits to 2.0 m restored obstacle marking and replanning. [Before and after traces](docs/results/m64_t6/report.md)

Run the package checks from the built workspace with the Atlas overlay sourced.

```bash
cd ~/amr_ws
colcon test --parallel-workers 2 --return-code-on-test-failure
colcon test-result --verbose
```

## M9.4 autonomous warehouse benchmark

Atlas completed **9 of 10** independently initialized three-station missions. All 28 arrivals met the 0.25 m and 0.25 rad Gazebo limits. One stale scan caused the guard to stop episode 07 at station B. That leaves **28 of 30 planned goals** within tolerance. The mean arrival error was 0.1353 m and 0.1302 rad. The mean real-time factor was 0.515 and peak sampled WSL memory use was 55.21%.

[Benchmark report](docs/results/m94_benchmark_report.md) · [Episodes](docs/results/m94_episodes.csv) · [Waypoint errors](docs/results/m94_waypoints.csv) · [Fault observations](docs/results/m94_faults.csv)

![Aligned warehouse routes with the canceled approach highlighted](docs/results/m94_trajectories.png)

The watchdog follow-up measured 546.82 ms from the last request to observed zero, including the 500 ms watchdog. Gazebo motion settled another 590.35 ms later. The trials recorded no sampled footprint intersections or scans below 0.14 m. These simulation checks lack contact sensing. Ten runs on one route provide limited evidence of reliability. All processes exited, though one nominal shutdown required SIGKILL and four fault teardowns logged planner aborts.

Rebuild statistics and plots from the saved CSVs with Python 3, NumPy, PyYAML, Matplotlib and Pillow. For an independent simulation series, source the installed Jazzy workspace and select a new output directory. The runner skips completed IDs on restart.

```bash
# From the workspace root
python3 docs/diagnostics/analyze_m94_benchmark.py

# New simulated trials
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ATLAS_M94_OUTPUT="$(mktemp -d /tmp/atlas-m94.XXXXXXXX)"
python3 docs/diagnostics/diag_m94_benchmark.py --only nominal --episodes 10
python3 docs/diagnostics/diag_m94_benchmark.py --only faults
python3 docs/diagnostics/diag_m94_benchmark.py --only faults --repeat-f2
python3 docs/diagnostics/diag_m94_benchmark.py --only faults --repeat-f3
python3 docs/diagnostics/analyze_m94_benchmark.py
```

## Known limitations

- Validation covers simulation. Sampled Gazebo poses and collision geometry provide the clearance estimates. Atlas lacks contact sensors, and ground-truth samples were 0.476 simulated seconds apart during obstacle insertion.
- A lifecycle startup failure and a canceled setup goal are recorded separately from the accepted suite. An earlier RViz shutdown crashed with SIGABRT. One bounded retest exited cleanly. [Excluded runs and shutdown evidence](docs/results/m64_t6/report.md)
- WSL2 graphics load can slow the simulation. Bridged scans report zero scan time and time increment. An earlier 10.294% yaw error remains unexplained. [Validation history](TASKS.md)

## Roadmap

| Milestone | Scope | Status |
| --- | --- | --- |
| M0 | ROS 2 and Gazebo environment | Complete |
| M1 | Robot model and TF | Complete |
| M2 | Differential drive, physics and odometry | Complete |
| M3 | LiDAR and warehouse simulation | Complete |
| M4 | SLAM Toolbox mapping | Complete |
| M5 | AMCL localization | Complete |
| M6 | Nav2 single-goal navigation and replanning | Complete |
| M7 | C++ velocity guard | Complete |
| M8 | Python waypoint mission manager | Complete (`M8.1`–`M8.6`, `M8.G`) |
| M9 | Integrated bringup and reproducibility | M9.1–M9.4 committed (`3f550ab`, `141bbd8`, `c926640`); M9.5 complete (uncommitted); M9.6–M9.G pending |

## M8 waypoint mission manager (DONE — M8.1–M8.6, M8.G)

- Package [amr_mission](src/amr_mission) supervises sequential `NavigateToPose` patrols strictly above Nav2 and `velocity_guard`, with zero velocity publishers.
- **Verified stations (`config/waypoints.yaml`):** `station_a (2.80, 0.00, 0.00)`, `station_b (0.20, 2.30, 3.14)`, `station_c (-1.00, -2.30, 0.00)` (`>= 0.65 m` clearance).
- **Automated M8.6 Gazebo validation (`docs/results/m86_nominal_summary.json`, `docs/results/m86_fault_summary.json`, `docs/results/m86_mission_report.csv`):**
  - **Nominal 3-station mission (`m86_nominal_01`):** `rc=0`, `3/3 SUCCEEDED` sequentially, `retries=0`, `68.911 s` sim / `103.664 s` wall (`RTF=0.665`), peak RAM `3802.8 MB` (`49.91%`), min LiDAR range `0.3976 m` (`0` events `< 0.14 m`), sole `/cmd_vel` publisher `velocity_guard` (`52/52` samples).
  - **Aligned Gazebo GT accuracy (frozen M5 alignment, threshold `<= 0.25 m / 0.25 rad`):** `station_a` `0.1200 m / 0.0303 rad`, `station_b` `0.1245 m / 0.1978 rad`, `station_c` `0.1298 m / 0.1222 rad`.
  - **Timeout cancellation test (`m86_timeout_01`, `8.0 s` sim limit):** `rc=1`, `CANCELED` (`GOAL_TIMEOUT_CANCELED`), `1` CSV row (zero subsequent goals), settled GT `|v|=0.0 m/s`, `|w|=0.0 rad/s`, `RTF=0.674`, `0` survivors.
  - **Full regression suite (5 packages, 2 workers):** `99 tests, 0 errors, 0 failures, 5 skipped` (solely `ament_cppcheck`).
- **Known M8 limitations:** motion-triggered AMCL `/amcl_pose` updates (`update_min_d=0.10 m`, `update_min_a=0.15 rad`) with `max_amcl_pose_age_s=30.0 s` default; LiDAR-based collision proxy (no contact sensors); `5` skipped `ament_cppcheck` tests; simulation-only validation; demo video deferred to M9.7.

![M8.6 autonomous 3-station mission and timeout cancellation trajectory](docs/images/m86_mission_trajectory.png)

## M7 velocity guard routing & validation (DONE — M7.1–M7.6, M7.G)

- By default, `ros2 launch amr_navigation navigation.launch.py` outputs Nav2 velocity commands to `/cmd_vel_requested` and launches `amr_safety/velocity_guard` as the sole `/cmd_vel` publisher (`controller_server`/`behavior_server` → `/cmd_vel_nav` → `velocity_smoother` → `/cmd_vel_requested` → `velocity_guard` → `/cmd_vel`).
- **Integrated M7.6 & M7.G results (`docs/results/m76_nav_guard_summary.json`, `docs/results/m7g_live_stopping_gaps.json`, `docs/results/m74_guard_isolated_summary.json`):**
  - `8/8` M6 navigation tests passed with `velocity_guard` enabled (`0` false `OBSTACLE_BLOCKED` stops, GT `0.063–0.145 m` XY, `RTF 0.5432–0.7942`).
  - Live Gazebo GT stopping distances (all `<= 0.13 m` conservative bound, zero contact): forward **`0.06612 m`** (`0.13250 m` clr), reverse **`0.06262 m`** (`0.15250 m` clr), sudden obstacle insertion **`0.06337 m`** (`0.14638 m` clr); rotation (`0.0 rad`) and combined arc (`0.0 m`) blocked cleanly; safe retreat moved `0.40850 m`.
  - Isolated ROS 2 latencies (`m74_guard_latency.csv`): obstacle stop `p99 = 29.979 ms` (`<= 150 ms`), cmd watchdog `max = 528.949 ms` (`<= 600 ms`), scan watchdog `max = 528.866 ms` (`<= 600 ms`).
  - Full workspace build & tests passed (`61` tests, `0` errors, `0` failures, `5` skipped — solely `ament_cppcheck` as `cppcheck` is absent).
- **Legacy M6 standalone bypass (explicit only):** `ros2 launch amr_navigation navigation.launch.py launch_guard:=false cmd_vel_topic:=/cmd_vel` (logs a bypass warning).
- **Guarded manual teleop (stop Nav2 first):** run `ros2 launch amr_safety safety.launch.py use_sim_time:=true` alongside `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_requested`.
- **Guard-process-crash & limitations:** graceful `SIGINT`/`SIGTERM` publishes zero `/cmd_vel` before ROS context invalidation, but an abrupt crash (`SIGKILL`/segfault/OOM) leaves Gazebo DiffDrive holding the last received velocity (empirically confirmed: **`0.09120 m`** drift in `0.6 s` after `SIGKILL`). Collision checks rely on planar LiDAR/GT (no contact sensors). `velocity_guard` is a simulation software gate, **not** certified industrial safety.

[Design decisions](PROJECT_CONTEXT.md) · [Development plan](PLAN.md) · [Milestone evidence](TASKS.md)
