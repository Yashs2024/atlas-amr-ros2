# Atlas AMR — M6 Autonomous Navigation Design

**Target artifact:** `ai_reviews/GEMINI_M6_DESIGN.md`

**Scope:** Milestone M6 (`M6.1`–`M6.5`, `M6.G`) only — ROS 2 Jazzy Nav2 single-goal autonomous navigation, costmaps, launch integration, RViz configuration, and bounded verification.

**Baseline:** M0–M5 complete (M5 checkpoint `5799099`); validated Gazebo Harmonic physics (`±0.25 m/s`, `±0.8 rad/s`, `±0.5 m/s²`, `±1.5 rad/s²`), 360-sample 10 Hz LiDAR on `laser_link`, saved `0.05 m` warehouse map, and AMCL (`0.04909 m` loop RMSE; headless RTF `0.669`; RViz-enabled performance constrained by WSL2).

**Exclusions:** No code implementation, M7 velocity guard, M8 mission manager, custom planners, or modifications to validated physics, `warehouse.pgm`/`.yaml`, or `amcl.yaml`.

---

## 1. Architecture, Velocity Authority & M7/M8 Compatibility

To preserve WSL2 CPU headroom (headless RTF `0.669`), M6 uses a lean, project-owned `navigation.launch.py` instead of `nav2_bringup/launch/navigation_launch.py`, which otherwise starts unused `smoother_server`, `waypoint_follower`, `docking_server`, and `collision_monitor` nodes.

| Node / Interface | Package & Authority | Topic / Action Contract |
| --- | --- | --- |
| `planner_server` | `nav2_planner` | Action `/compute_path_to_pose`; publishes `/plan` (`nav_msgs/msg/Path`) |
| `controller_server` | `nav2_controller` | Action `/follow_path`; consumes `/odom`, `/scan`; publishes `cmd_vel` remapped to `/cmd_vel_nav` |
| `behavior_server` | `nav2_behaviors` | Actions `/spin`, `/backup`, `/drive_on_heading`, `/wait`; publishes `cmd_vel` remapped to `/cmd_vel_nav` |
| `bt_navigator` | `nav2_bt_navigator` | Action `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) for RViz2 and future M8 `mission_manager` |
| `velocity_smoother` | `nav2_velocity_smoother` | Subscribes `/cmd_vel_nav`; sole publisher to `cmd_vel_topic` (default `/cmd_vel` in M6; `/cmd_vel_requested` in M7) |
| `lifecycle_manager_navigation` | `nav2_lifecycle_manager` | Manages only the 5 navigation servers above; never touches `/map_server` or `/amcl` |



**Twist vs. TwistStamped & Single Command Authority:** In ROS 2 Jazzy Nav2, `enable_stamped_cmd_vel` defaults to `false` (unstamped `geometry_msgs/msg/Twist`). Because `bridge.yaml` maps `/cmd_vel` as `geometry_msgs/msg/Twist`, `enable_stamped_cmd_vel: false` is set explicitly on `controller_server`, `behavior_server` (and each velocity behavior plugin), and `velocity_smoother`. Including `velocity_smoother` is justified because both `controller_server` and `behavior_server` emit velocity commands; funneling both through `/cmd_vel_nav` into `velocity_smoother` enforces Atlas's kinematic bounds, guarantees a zero-twist timeout stop (`velocity_timeout: 1.0`), and establishes **one** `/cmd_vel` publisher without deploying `collision_monitor` (which would conflict with M7's C++ `velocity_guard`).

---

## 2. Planner & Controller Trade Study

### Global Planner Comparison

* **`nav2_navfn_planner::NavfnPlanner` (`use_astar: true`):** Fast 2D grid A*/potential-field planner (<2 ms on `164 × 124` cells), minimal memory/CPU, native Jazzy default, and well matched to a compact near-square differential-drive robot capable of in-place rotation.


* **`nav2_smac_planner::SmacPlanner2D`:** Multi-resolution 2D A* with built-in smoothing; improves large-map cornering but adds tuning complexity unnecessary for an `8 × 6 m` primitive warehouse.


* **`nav2_smac_planner::SmacPlannerHybrid`:** SE(2) lattice/Reeds-Shepp planner designed for Ackermann/non-circular robots; unjustified CPU cost for Atlas.

### Local Controller Comparison

* **`dwb_core::DWBLocalPlanner`:** Evaluates forward-simulated `(v_x, \omega)` rollouts against local costmap and path critics, enabling reactive local obstacle avoidance around unmapped obstructions within corridors while staying lightweight when capped at `10 Hz` with modest sample grids.


* **`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` (RPP):** Very low CPU and smooth corridor tracking via curvature/proximity velocity scaling and `use_rotate_to_heading: true`, but stops rather than locally steering around unexpected obstacles (relying wholly on global replanning).

**Recommendation:** Use **`NavfnPlanner` (`use_astar: true`) + `DWBLocalPlanner`** as the M6 default, matching `PLAN.md` and supporting local obstruction avoidance in `M6.5`. Retain RPP as a documented low-CPU fallback only if WSL2 RTF falls below acceptable navigation stability.

---

## 3. Task-by-Task & File-Level Design (`src/amr_navigation/`)

### M6.1 — Nav2 Parameter Baseline & Package Dependencies

**Files:** `package.xml` (update), `CMakeLists.txt` (verify existing `config/`, `launch/`, `rviz/` installs), `config/nav2.yaml` (new — isolated from M4 `slam.yaml` and M5 `amcl.yaml`).

**`package.xml` additions (`<exec_depend>`):** `nav2_planner`, `nav2_controller`, `dwb_core`, `dwb_critics`, `nav2_navfn_planner`, `nav2_behaviors`, `nav2_bt_navigator`, `nav2_velocity_smoother`, `nav2_costmap_2d` (alongside existing `nav2_bringup`, `nav2_lifecycle_manager`, `nav2_rviz_plugins`).

**Footprint & Costmap Justification:**
Atlas's chassis is `0.36 × 0.30 m`, while visual wheels (`0.34 m` separation + `0.035 m` width) span `0.375 m` laterally (`±0.1875 m`), extending `15.5 mm` outside Gazebo's `4 mm` wheel collision cylinders. To cover the full visual envelope and prevent visual grazing, set a rectangular polygon footprint `[[0.18, 0.19], [0.18, -0.19], [-0.18, -0.19], [-0.18, 0.19]]` with `footprint_padding: 0.02` m (effective `0.40 × 0.42 m`, inscribed radius `0.20 m`, circumscribed radius `0.29 m`), leaving `0.39 m` per side in the narrowest `1.20 m` aisle. Setting `inflation_radius: 0.45` m (`> 0.29 m` circumscribed radius) and `cost_scaling_factor: 4.0` centers Atlas softly down corridors while keeping a `0.30 m`-wide zero-cost channel through the `1.20 m` north cross-aisle (`0.45 + 0.45 < 1.20 m`).

| Costmap Parameter | Global Costmap | Local Costmap | Rationale |
| --- | --- | --- | --- |
| `global_frame` / `robot_base_frame` | `"map"` / `"base_link"` | `"odom"` / `"base_link"` | Matches Atlas TF contract; local avoids AMCL jump jitter. |
| `rolling_window` / `width` × `height` | `false` / map-sized (`8.2 × 6.2 m`) | `true` / `3` × `3` m | `3 × 3 m` covers >1.5 s stopping/lookahead at `0.25 m/s` cheaply. |
| `resolution` | `0.05` m | `0.05` m | Matches saved `warehouse.yaml` grid; avoids resampling overhead. |
| `update_frequency` / `publish_frequency` | `1.0` / `1.0` Hz | `5.0` / `2.0` Hz | Lightweight for WSL2; tracks 10 Hz scans without starving CPU. |
| `transform_tolerance` | `0.5` s | `0.5` s | Absorbs WSL2 RTF jitter safely at `≤0.25 m/s`. |
| `track_unknown_space` | `true` | `false` | Global blocks planning into unmapped shelf interiors (`unknown=205`); local clears open rolling cells. |
| `plugins` | `["static_layer", "obstacle_layer", "inflation_layer"]` | `["obstacle_layer", "inflation_layer"]` | Jazzy `nav2_costmap_2d::StaticLayer`, `ObstacleLayer`, `InflationLayer`. |
| `scan` source (`obstacle_layer`) | `topic: /scan`, `sensor_frame: laser_link`, `data_type: LaserScan`, `clearing: true`, `marking: true`, `obstacle_min_range: 0.12`, `obstacle_max_range: 4.0`, `raytrace_min_range: 0.12`, `raytrace_max_range: 5.0`, `inf_is_valid: true` | Same (`obstacle_max_range: 2.5`, `raytrace_max_range: 3.0`) | Matches `gpu_lidar` (`0.12–8.0 m`), clears `+Inf` rays safely, limits marking to nearby reliable hits. |



**Verified Jazzy Server & Plugin Parameters (`config/nav2.yaml`):**

* **`planner_server`:** `expected_planner_frequency: 5.0`, `planner_plugins: ["GridBased"]`, `GridBased.plugin: "nav2_navfn_planner::NavfnPlanner"`, `use_astar: true`, `tolerance: 0.25`, `allow_unknown: false`.


* **`controller_server`:** `controller_frequency: 10.0`, `costmap_update_timeout: 0.5`, `odom_topic: "odom"`, `publish_zero_velocity: true`, `enable_stamped_cmd_vel: false`, `failure_tolerance: 0.5`, `min_x_velocity_threshold: 0.001`, `min_y_velocity_threshold: 0.5`, `min_theta_velocity_threshold: 0.001`.
* `progress_checker_plugins: ["progress_checker"]` → `nav2_controller::SimpleProgressChecker` (`required_movement_radius: 0.25`, `movement_time_allowance: 12.0` — accounts for `0.25 m/s` max speed andWSL2 sim pacing).
* `goal_checker_plugins: ["general_goal_checker"]` → `nav2_controller::SimpleGoalChecker` (`xy_goal_tolerance: 0.18`, `yaw_goal_tolerance: 0.20`, `stateful: true`) — tighter than M9's `0.25 m` benchmark target while accommodating M5 `0.049 m` RMSE.


* `controller_plugins: ["FollowPath"]` → `dwb_core::DWBLocalPlanner`: `min_vel_x: 0.0`, `max_vel_x: 0.25`, `min_vel_y: 0.0`, `max_vel_y: 0.0`, `max_vel_theta: 0.8`, `min_speed_xy: 0.0`, `max_speed_xy: 0.25`, `min_speed_theta: 0.0`, `acc_lim_x: 0.5`, `acc_lim_y: 0.0`, `acc_lim_theta: 1.5`, `decel_lim_x: -0.5`, `decel_lim_y: 0.0`, `decel_lim_theta: -1.5`, `vx_samples: 10`, `vy_samples: 0`, `vtheta_samples: 15`, `sim_time: 1.5`, `linear_granularity: 0.05`, `angular_granularity: 0.025`, `transform_tolerance: 0.5`, `xy_goal_tolerance: 0.18`, `trans_stopped_velocity: 0.05`, `short_circuit_trajectory_evaluation: true`, `stateful: true`; `critics: ["RotateToGoal", "Oscillation", "BaseObstacle", "GoalAlign", "PathAlign", "PathDist", "GoalDist"]` (`BaseObstacle.scale: 0.02`, `PathAlign.scale: 32.0`, `GoalAlign.scale: 24.0`, `PathDist.scale: 32.0`, `GoalDist.scale: 24.0`, `RotateToGoal.scale: 32.0`, `RotateToGoal.slowing_factor: 5.0`).




* **`behavior_server`:** `cycle_frequency: 10.0`, `local_frame: "odom"`, `global_frame: "map"`, `robot_base_frame: "base_link"`, `transform_tolerance: 0.5`, `simulate_ahead_time: 2.0`, `max_rotational_vel: 0.6`, `min_rotational_vel: 0.25`, `rotational_acc_lim: 1.5`, `enable_stamped_cmd_vel: false`, `behavior_plugins: ["spin", "backup", "drive_on_heading", "wait"]` using `nav2_behaviors::Spin`, `nav2_behaviors::BackUp`, `nav2_behaviors::DriveOnHeading`, `nav2_behaviors::Wait` (explicitly setting `enable_stamped_cmd_vel: false` per plugin).
* **`bt_navigator`:** `global_frame: "map"`, `robot_base_frame: "base_link"`, `odom_topic: "/odom"`, `bt_loop_duration: 20`, `default_server_timeout: 20`, `wait_for_service_timeout: 1000`, `transform_tolerance: 0.5`, `navigators: ["navigate_to_pose"]`, `navigate_to_pose.plugin: "nav2_bt_navigator::NavigateToPoseNavigator"` (omitting `plugin_lib_names` and `default_nav_to_pose_bt_xml` uses Jazzy's auto-loaded BT plugins and default `navigate_to_pose_w_replanning_and_recovery.xml`).
* **`velocity_smoother`:** `smoothing_frequency: 15.0`, `scale_velocities: false`, `feedback: "OPEN_LOOP"`, `max_velocity: [0.25, 0.0, 0.8]`, `min_velocity: [-0.15, 0.0, -0.8]` (allows safe backup recovery), `max_accel: [0.5, 0.0, 1.5]`, `max_decel: [-0.5, 0.0, -1.5]`, `odom_topic: "odom"`, `velocity_timeout: 1.0`, `enable_stamped_cmd_vel: false`.

Verify all keys against installed `/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml` before implementation.

### M6.2 — Standalone Navigation Launch Integration

**File:** `launch/navigation.launch.py` (new).

Starts only the 5 navigation nodes + `lifecycle_manager_navigation` (`autostart: true`, `bond_timeout: 4.0`, `use_sim_time: true`). Declares launch arguments:

* `use_sim_time` (`'true'`, choices `['true', 'false']`)
* `params_file` (default `FindPackageShare('amr_navigation')/config/nav2.yaml`)
* `autostart` (`'true'`, choices `['true', 'false']`)
* `cmd_vel_topic` (default `'/cmd_vel'` — M7 passes `cmd_vel_topic:=/cmd_vel_requested` cleanly)
* `log_level` (default `'info'`)

**Strict separation:** Runs in Terminal 3 alongside Terminal 1 (`amr_simulation/simulation.launch.py world:=warehouse gui:=false rviz:=false`) and Terminal 2 (`amr_navigation/localization.launch.py`). Never launches Gazebo, bridge, RSP, `map_server`, `amcl`, `lifecycle_manager_localization`, `slam_toolbox`, or RViz2.

### M6.3 — Navigation RViz Configuration

**File:** `rviz/navigation.rviz` (new — preserves `mapping.rviz` and `localization.rviz` untouched).

Fixed Frame `map`, `rviz_default_plugins/TF` transformer, Orbit view. Displays:

* `Map` (`/map`, `Reliable`/`Transient Local`), `RobotModel`, `TF`, `LaserScan` (`/scan`, `Best Effort`/`Volatile`, `0.03 m`), `ParticleCloud` (`/particle_cloud`, `Best Effort`/`Volatile`), `AMCL Pose` (`/amcl_pose`)


* `Global Costmap` (`Map` display on `/global_costmap/costmap`, `Reliable`/`Transient Local`, `costmap` color scheme, alpha `0.45`)
* `Local Costmap` (`Map` display on `/local_costmap/costmap`, `Reliable`/`Volatile`, `costmap` color scheme, alpha `0.55`)
* `Footprint` (`Polygon` display on `/local_costmap/published_footprint`)
* `Global Plan` (`Path` on `/plan`, green) and `Local Plan` (`Path` on `/local_plan`, yellow)
* Tools: `rviz_default_plugins/SetInitialPose` (`/initialpose`), `nav2_rviz_plugins/GoalTool` (or `rviz_default_plugins/SetGoal` bound to `/goal_pose`, which `bt_navigator` translates to `/navigate_to_pose` — verify Jazzy `nav2_default_view.rviz` tool class before coding) plus optional `nav2_rviz_plugins/Navigation 2` panel.



---

## 4. Verification Plan & Acceptance Criteria (`M6.3`–`M6.5`, `M6.G`)

All tests run after AMCL initialization at spawn `(0, 0, 0)` with zero concurrent teleop. Goal coordinates below are verified clear in `warehouse.sdf` (`x ∈ [-4, 4]`, `y ∈ [-3, 3]`, shelves at `y = ±1.35 ± 0.30`) and must be confirmed as free (`value == 0`) in `warehouse.pgm` and `/global_costmap/costmap` prior to execution. Evaluate true goal error offline using M5's frozen `m5_map_world_alignment.json` transform and isolated Gazebo `PoseArray` ground truth (never fed to Nav2).

| Test | Scenario & Verified `map` Goal `(x, y, yaw)` | Bound | Measurable Pass Criteria |
| --- | --- | --- | --- |
| **T1 — Graph & Lifecycle (`M6.2`–`M6.3`)** | Launch sim + localization + navigation; inspect lifecycle, `/cmd_vel`, costmaps, `/navigate_to_pose`. | 60 s | All 7 lifecycle nodes (`map_server`, `amcl`, 5 nav) `active [3]`; zero `slam_toolbox`; exactly 1 `/cmd_vel` publisher (`/velocity_smoother`, `Twist`); global & local costmaps update cleanly. |
| **T2 — Straight Corridor (`M6.4`)** | From spawn → **G1 `(2.80, 0.00, 0.00)`** down `2.10 m` central aisle. | 45 s sim | `SUCCEEDED`; aligned XY error `≤ 0.20 m`, yaw `≤ 0.25 rad`; ` |
| **T3 — Turn & Narrow Aisle (`M6.4`)** | From G1 → **G2 `(0.20, 2.30, 3.14)`** through `1.20 m` north cross-aisle into north corridor. | 60 s sim | `SUCCEEDED`; aligned XY `≤ 0.20 m`, yaw `≤ 0.25 rad`; zero wall/shelf contact; smooth turn without sustained oscillation. |
| **T4 — Multi-Turn Around Shelf (`M6.4`)** | From spawn or G2 → **G3 `(-1.00, -2.30, 0.00)`** around `shelf_south` into south corridor. | 90 s sim | `SUCCEEDED`; aligned XY `≤ 0.20 m`, yaw `≤ 0.25 rad`; zero collision; TF `map -> odom -> base_link -> laser_link` valid throughout. |
| **T5 — Obstruction & Replan (`M6.5`)** | Spawn temporary `1.10 × 0.40 × 0.60 m` static box blocking north cross-aisle at `(0.20, 1.35, 0.30)`; send G2 `(0.20, 2.30, 3.14)` from spawn. | 90 s sim | Obstacle appears in local/global costmaps; Nav2 replans around east/west shelf end and returns `SUCCEEDED` with zero collision (or cleanly aborts if test box blocks a single-path corridor). |
| **T6 — Unreachable / Blocked Goal (`M6.5`)** | Send goal inside `shelf_south` `(-0.20, -1.35, 0.0)` and/or place box on G1 `(2.80, 0.00)`. | 60 s sim | Terminates cleanly as `ABORTED` (no false `SUCCEEDED`, no hang); zero collision; final velocity returns to zero. |
| **T7 — Preemption / Cancellation** | Send G3, wait until moving `>0.5 m`, issue `NavigateToPose` cancel request. | 15 s sim | Action enters `CANCELED` within `3.0 s` sim; robot halts (` |
| **T8 — Performance & Regressions (`M6.G`)** | 60 s wall sustained navigation window (headless, no RViz), PID-only `SIGINT` shutdown, M4/M5 smoke check, `colcon test`. | 60 s wall | Headless RTF `≥ 0.55` (document RViz-enabled RTF honestly), WSL RAM `< 80%`, `0` OOM/TF extrapolation errors; clean `rc=0` exit with `0` survivors; all unit/lint tests pass and M4/M5 launches remain intact. |



**M6.G Gate Artifacts:** Save RViz screenshot (map, costmaps, footprint, global/local plans), `view_frames` PDF/GV, `/cmd_vel` & lifecycle snapshots, goal-accuracy CSV with aligned ground truth, and `colcon test` report before authorizing the M6 checkpoint commit.