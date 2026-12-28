# Atlas AMR — M5 AMCL Localization Design

**Target artifact:** `ai_reviews/GEMINI_M5_DESIGN.md`

**Scope:** Milestone M5 (`M5.1`–`M5.3`, `M5.G`) only — static map loading and AMCL localization on ROS 2 Jazzy using `nav2_map_server`, `nav2_amcl`, and `nav2_lifecycle_manager`.

**Baseline:** M0–M4 complete (M4 checkpoint `0ba8a53`), validated 4 mm Gazebo wheel-collision physics, 10 Hz / 360-sample `gpu_lidar` on `laser_link`, and unmodified saved warehouse map (`164 × 124` cells, `0.05 m/cell`, origin `[-4.136, -3.101, 0]`).

**Exclusions:** No implementation code, Nav2 planners/controllers/costmaps/behavior trees, M6, physics edits, or manual map painting.

---

## 1. Architecture, Interfaces & TF Ownership

Localization mirrors the standalone M4 mapping pattern: `amr_simulation/launch/simulation.launch.py` runs in Terminal 1, `amr_navigation/launch/localization.launch.py` runs in Terminal 2, and RViz2 runs in Terminal 3. `localization.launch.py` never launches Gazebo, `ros_gz_bridge`, `robot_state_publisher`, or RViz2, eliminating duplicate simulation or bridge instances. SLAM Toolbox (`mapping.launch.py`) must be stopped before launching localization.

| Interface / Authority | Owner | Consumers | Type / QoS & Notes |
| --- | --- | --- | --- |
| `map -> odom` (TF) | `/amcl` (`tf_broadcast: true`) | RViz2, TF2 consumers | Sole authority; no SLAM Toolbox or static identity fallback |
| `odom -> base_link` (TF) | `/ros_gz_bridge` | `/amcl`, RViz2 | Unchanged from M2–M4 |
| `base_link -> laser_link` (TF) | `/robot_state_publisher` | `/amcl`, RViz2 | Static (`z = 0.22 m`), unchanged |
| `/clock` | `/ros_gz_bridge` | `map_server`, `amcl`, lifecycle mgr, `rviz2` | `use_sim_time: true` mandatory on all M5 nodes |
| `/map` | `/map_server` | `/amcl`, RViz2 | `nav2_msgs`/`nav_msgs/OccupancyGrid`, `RELIABLE`/`TRANSIENT_LOCAL`, `frame_id: map` |
| `/scan` | `/ros_gz_bridge` | `/amcl`, RViz2 | `sensor_msgs/LaserScan`, `BEST_EFFORT`/`VOLATILE` (`SENSOR_DATA`); matches `nav2_amcl` native sensor QoS |
| `/initialpose` | RViz2 (*2D Pose Estimate*) | `/amcl` | `geometry_msgs/PoseWithCovarianceStamped` in `map` frame |
| `/amcl_pose` | `/amcl` | Diagnostics, RViz2 | `geometry_msgs/PoseWithCovarianceStamped` |
| `/particle_cloud` | `/amcl` | RViz2 | `nav2_msgs/ParticleCloud`, `BEST_EFFORT`/`VOLATILE` |



Lifecycle management is owned by `/lifecycle_manager_localization` (`nav2_lifecycle_manager`), configured with `autostart: true`, ordered `node_names: ['map_server', 'amcl']`, `bond_timeout: 4.0` s, and `use_sim_time: true`. Starting `map_server` before `amcl` guarantees `/map` is latched (`TRANSIENT_LOCAL`) prior to AMCL activation.

---

## 2. File-by-File Design (`src/amr_navigation/`)

### 2.1 `package.xml` (Update)

Add missing Jazzy runtime dependencies required by M5 alongside existing `nav2_map_server`, `rviz2`, `launch`, `launch_ros`, and `ament_index_python`: `nav2_bringup`, `nav2_amcl`, `nav2_lifecycle_manager`, and `nav2_rviz_plugins`. Keep `slam_toolbox` for M4 regression compatibility.

### 2.2 `CMakeLists.txt` (Verify — No Structural Change)

Retain existing `install(DIRECTORY config/ launch/ maps/ rviz/ DESTINATION share/${PROJECT_NAME}/...)` rules. After verifying M5 files, rebuild with `colcon build --symlink-install --packages-up-to amr_navigation --parallel-workers 2` so `share/amr_navigation/maps/warehouse.yaml` and `warehouse.pgm` resolve cleanly from the install tree.

### 2.3 `config/amcl.yaml` (New — Standalone M5 Parameters)

Keeping localization parameters in `config/amcl.yaml` isolates M5 from M6's future `config/nav2.yaml`. All keys below match official ROS 2 Jazzy `nav2_amcl`, `nav2_map_server`, and `nav2_lifecycle_manager` schemas (verify live defaults against `/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml` before implementation).

| Node / Parameter | Proposed Value | Jazzy Default | Engineering Justification |
| --- | --- | --- | --- |
| `map_server.topic_name` / `frame_id` | `"map"` / `"map"` | `"map"` / `"map"` | Matches Atlas TF and topic contract. |
| `map_server.yaml_filename` | `""` (launch-injected) | N/A | Overridden by installed `warehouse.yaml` via `localization_launch.py` `map` arg. |
| `amcl.robot_model_type` | `"nav2_amcl::DifferentialMotionModel"` | Same | Jazzy `::` plugin convention; matches 2-wheel diff-drive kinematics. |
| `amcl.global/odom/base_frame_id` | `"map"` / `"odom"` / `"base_link"` | `"map"`/`"odom"`/`"base_footprint"` | Atlas uses planar `base_link` root, not `base_footprint`. |
| `amcl.scan_topic` / `map_topic` | `"scan"` / `"map"` | `"scan"` / `"map"` | Resolves to `/scan` and `/map` in root namespace. |
| `amcl.min_particles` / `max_particles` | `300` / `1000` | `500` / `2000` | Cuts CPU ~50% on Ryzen 5500U WSL2; ample density for an `8 × 6 m` map. |
| `amcl.alpha1` / `alpha2` | `0.10` / `0.08` | `0.2` / `0.2` | Statistical filter process noise, **not** M2 deterministic error (≤0.53% yaw). Prevents particle collapse on turns, contact slip, and 5 cm map quantization. |
| `amcl.alpha3` / `alpha4` / `alpha5` | `0.10` / `0.08` / `0.0` | `0.2` / `0.2` / `0.2` | Covers linear/cross-coupling drift without over-diffusing; `alpha5` unused by diff-drive. |
| `amcl.laser_model_type` | `"likelihood_field"` | `"likelihood_field"` | Precomputed distance field is faster and smoother than `"beam"` under 0.75 RTF. |
| `amcl.max_beams` | `60` | `60` | Subsamples 360 rays to 6° spacing; preserves wall/shelf geometry cheaply. |
| `amcl.laser_min_range` / `max_range` | `0.12` / `8.0` | `-1.0` / `100.0` | Explicitly matches Atlas `gpu_lidar` physical bounds. |
| `amcl.laser_likelihood_max_dist` | `2.0` | `2.0` | Sufficient attraction basin across 1.2–2.1 m aisles. |
| `amcl.z_hit` / `z_rand` | `0.8` / `0.2` | `0.5` / `0.5` | `likelihood_field` uses `z_hit` and `z_rand`; clean static sim warrants higher `z_hit` while retaining 0.2 random floor against outliers (`z_short: 0.05`, `z_max: 0.05`, `lambda_short: 0.1` retained). |
| `amcl.sigma_hit` | `0.10` | `0.2` | Tighter than 0.2 m default given 0.01 m LiDAR stddev, yet wide enough for 0.05 m grid discretization and minor SLAM skew. |
| `amcl.do_beamskip` | `false` | `false` | Static warehouse has no dynamic clutter in M5. |
| `amcl.update_min_d` / `update_min_a` | `0.10` m / `0.15` rad | `0.25` / `0.2` | Tighter updates (~0.4 s at 0.25 m/s, ~8.6° turns) keep localization crisp in short corridors. |
| `amcl.resample_interval` / `pf_err` / `pf_z` | `1` / `0.05` / `0.99` | `1` / `0.05` / `0.99` | Standard KLD-sampling adapts particle count smoothly between 300 and 1000. |
| `amcl.recovery_alpha_slow` / `_fast` | `0.0` / `0.0` | `0.0` / `0.0` | Disables unrequested random pose injection that causes jumps in symmetric aisles; recovery tested explicitly via `/initialpose` or `/reinitialize_global_localization`. |
| `amcl.transform_tolerance` | `1.0` s | `1.0` s | Absorbs WSL2 ~0.75 RTF scheduling jitter without TF extrapolation warnings; acceptable at ≤0.25 m/s. |
| `amcl.set_initial_pose` / `always_reset_initial_pose` | `false` / `false` | `false` / `false` | Enforces explicit RViz `/initialpose` per `PROJECT_CONTEXT.md` §3 instead of hidden spawn hardcoding. |
| `amcl.first_map_only` / `save_pose_rate` | `false` / `0.5` | `false` / `0.5` | Standard Jazzy defaults; compatible with single latched map. |
| `lifecycle_manager_localization.bond_timeout` | `4.0` s | `4.0` s | Prevents premature bond drop during WSL2 startup CPU spikes. |



**Initial pose covariance rationale:** RViz2's *2D Pose Estimate* publishes default diagonal covariances $\sigma_x^2 = 0.25\text{ m}^2$ ($\sigma_x = 0.5\text{ m}$), $\sigma_y^2 = 0.25\text{ m}^2$ ($\sigma_y = 0.5\text{ m}$), and $\sigma_\theta^2 \approx 0.0685\text{ rad}^2$ ($\sigma_\theta \approx 15^\circ$). Because `warehouse.sdf` aisles are 1.20–2.10 m wide, this spread reliably brackets manual click error without scattering particles into adjacent corridors.

### 2.4 `launch/localization.launch.py` (New)

Include `nav2_bringup/launch/localization_launch.py` (verify exact Jazzy argument list before coding) with declared launch arguments:

* `use_sim_time` (default `'true'`, choices `['true', 'false']`)
* `map` (default `PathJoinSubstitution([FindPackageShare('amr_navigation'), 'maps', 'warehouse.yaml'])`)
* `params_file` (default `PathJoinSubstitution([FindPackageShare('amr_navigation'), 'config', 'amcl.yaml'])`)
* `autostart` (default `'true'`)
* `use_composition` (default `'false'` — standalone processes preserve clean `ros2 node list` / lifecycle / PID shutdown auditing)



No simulator, bridge, RSP, SLAM, or RViz nodes are launched here.

### 2.5 `rviz/localization.rviz` (New)

Clone the validated M4 `mapping.rviz` structure (Fixed Frame `map`, `rviz_default_plugins/TF` transformer, Orbit view) and configure:

* `Grid` (enabled)
* `Map` on `/map` (`Reliable` / `Transient Local`)
* `LaserScan` on `/scan` (`Best Effort` / `Volatile`, size `0.03 m`, red)
* `RobotModel` on `/robot_description` (`Reliable` / `Transient Local`)
* `TF` (names + axes)
* `nav2_rviz_plugins/ParticleCloud` on `/particle_cloud` (`Best Effort` / `Volatile`)
* `PoseWithCovariance` on `/amcl_pose` (covariance ellipse enabled)
* Toolbar: standard `2D Pose Estimate` tool bound to `/initialpose`



---

## 3. Manual Initial Pose Procedure (`M5.2`)

1. Start Terminal 1 (`ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=false rviz:=false`), Terminal 2 (`ros2 launch amr_navigation localization.launch.py`), and Terminal 3 (`rviz2 -d $(ros2 pkg prefix amr_navigation)/share/amr_navigation/rviz/localization.rviz --ros-args -p use_sim_time:=true`).


2. Confirm `ros2 lifecycle get /map_server` and `/amcl` both return `active [3]` and `ros2 topic info /map -v` shows exactly one publisher (`/map_server`).


3. In RViz2, verify the warehouse map renders in `map` frame; select **2D Pose Estimate**, click near the spawn center `(0, 0)`, and drag along `+X` (east) to match Atlas's heading.


4. Verify `/amcl_pose` publishes, `tf2_ros tf2_echo map base_link` resolves, and `/particle_cloud` clusters around the robot.


5. If scans show slight residual offset, teleoperate briefly (e.g., 0.15 m forward + 0.3 rad turn, then explicit zero stop) to trigger `update_min_d`/`update_min_a` scan-matching updates until red `/scan` hits snap onto map walls.



---

## 4. Verification Plan, Ground-Truth Alignment & Acceptance (`M5.1`–`M5.3`, `M5.G`)

### 4.1 Ground-Truth Comparison & Map-to-World Alignment

Do **not** assume Gazebo `world` and SLAM `map` frames coincide: M4's `warehouse.yaml` origin `[-4.136, -3.101, 0]` already differs by ~36 mm from nominal `[-4.1, -3.1]` walls due to SLAM pose-graph optimization. Never feed ground truth into AMCL. For offline evaluation:

1. Capture timestamped Gazebo `PoseArray` ground truth via a separate diagnostic bridge (reusing the M2 pattern, isolated from `/tf`).


2. Calibrate a static rigid 2D transform $T_{\text{world}\to\text{map}} = (t_x, t_y, \Delta\psi)$ using stationary wall-feature alignment or a 2D least-squares (Kabsch) fit across rest-to-rest calibration poses, and log $(t_x, t_y, \Delta\psi)$ explicitly.


3. Transform Gazebo poses into `map` via $T_{\text{world}\to\text{map}}$ before computing rest-to-rest XY and yaw errors against `/amcl_pose` (`map -> base_link`), and also report frame-invariant relative displacement error.



### 4.2 Measurable Test Matrix

| Test | Procedure | Pass Threshold |
| --- | --- | --- |
| **T1 — Lifecycle & Graph (`M5.1`)** | Launch sim + localization; inspect nodes, lifecycle states, `/map`, `/scan`, `view_frames`. | Both nodes `active [3]`; zero `slam_toolbox`; 1 `/map` publisher; sole `map -> odom` from `/amcl`; `/scan` QoS matched. |
| **T2 — Stationary Convergence (`M5.2`)** | Publish `/initialpose` offset by `(+0.15 m, -0.10 m, +0.17 rad)`; nudge 0.20 m + 0.25 rad then stop. | Aligned XY error ≤ `0.10 m`, yaw ≤ `0.08 rad`; posterior $\sqrt{\sigma_x^2+\sigma_y^2} \le 0.10\text{ m}$, $\sigma_\theta \le 0.10\text{ rad}$. |
| **T3 — Straight-Line Corridor** | Drive `2.0 m` east along central aisle at `0.20 m/s`, stop with zero Twist. | Aligned final XY error ≤ `0.10 m`, yaw ≤ `0.08 rad`; no scan-wall drift or TF extrapolation warnings. |
| **T4 — Turning Maneuver** | Execute `90°` and `180°` in-place turns (`0.5 rad/s`) plus combined arc `(0.15 m/s, 0.5 rad/s)`, stop. | Aligned XY error ≤ `0.12 m`, yaw ≤ `0.10 rad` post-settle; particle cloud stays unimodal. |
| **T5 — Corridor Loop** | Teleoperate full warehouse shelf loop (~14–16 m) returning near spawn, stop. | Aligned XY RMSE ≤ `0.10 m`, max XY ≤ `0.15 m`, max yaw ≤ `0.12 rad` (leaves ≥0.10 m margin for M9's `0.25 m` nav target). |
| **T6 — Recovery** | Inject perturbed `/initialpose` (`+0.40 m`, `+0.40 rad` in open aisle) or call `/reinitialize_global_localization`; drive 2–3 m around shelf corner. | Re-converges to aligned XY ≤ `0.15 m`, yaw ≤ `0.12 rad`, and $\sigma_\theta \le 0.12\text{ rad}$. |
| **T7 — Restart & Reinit (`M5.3`)** | Stop `localization.launch.py` with PID-only `SIGINT`, restart twice, re-issue `/initialpose`. | Clean exit (`rc=0`, 0 survivors) both cycles; repeatable convergence without fake static `map -> odom`. |



### 4.3 WSL2 Performance & Gate Evidence (`M5.G`)

Under headless Gazebo + localization + RViz2 (60 wall seconds sustained), target effective RTF ≥ `0.65` (compared against M3.4's `0.7503` baseline), WSL memory occupancy < `80%` with zero OOM kills, and zero TF extrapolation errors. Record RViz screenshot (map + scan + particle cloud + covariance ellipse), `view_frames` PDF/GV, lifecycle/topic snapshots, aligned error CSV, and `colcon test` output before authorizing the M5 commit.