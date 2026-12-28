# Atlas AMR — M4 Architecture & Design Specification (`ai_reviews/GEMINI_M4_DESIGN.md`)

**Milestone:** M4 — Online Asynchronous SLAM & Saved Map (`M4.1`–`M4.4`, `M4.G`)

**Baseline:** M0–M3 complete (M3 checkpoint `b1b18cb`; `amr_description` and `amr_simulation` frozen)

**Target Stack:** ROS 2 Jazzy Jalisco, `slam_toolbox` (2.8.x lifecycle node), `nav2_map_server` (`map_saver_cli`), Gazebo Harmonic, Ubuntu 24.04 WSL2 (Ryzen 5 5500U, 16 GB host RAM / ~7.4 GiB WSL allocation)

**Status:** Architecture design only — no code, AMCL, Nav2 stack, autonomous exploration, or physics edits

---

## 1. Scope & Preserved M1–M3 Invariants

M4 introduces `amr_navigation` (`ament_cmake`, `Apache-2.0`) solely to run online asynchronous `slam_toolbox`, map the `8 × 6 m` warehouse via manual teleoperation, and export a verified static occupancy grid (`warehouse.yaml` + `warehouse.pgm`) for M5.

* **Frozen Upstream Graph:** `simulation.launch.py world:=warehouse gui:=false rviz:=false` remains the sole owner of Gazebo, `/clock`, `/odom`, `/scan` (`360` rays, `360°`, `10 Hz` sim, `0.12–8.0 m`, `laser_link` at `z = 0.22 m`, `SENSOR_DATA` Best Effort/Volatile), `odom -> base_link` (`ros_gz_bridge`), and `base_link -> {chassis, wheels, caster, laser}` (`robot_state_publisher`).


* **Exclusive `map -> odom` Authority:** `mapping.launch.py` launches **only** `slam_toolbox` (never Gazebo, `map_server`, AMCL, or Nav2). During M4, `/slam_toolbox` is the sole publisher of `/map` and `map -> odom`.


* **Zero `scan_time` / `time_increment` Compatibility:** Bridged `/scan` messages carry `scan_time = 0.0` and `time_increment = 0.0`. `slam_toolbox` (Open Karto 2D graph SLAM) aligns scans using `header.stamp` TF lookup rather than per-beam motion deskewing, so zero beam-time fields are safe—provided linear/angular speeds stay slow during mapping.



---

## 2. Online Asynchronous SLAM Toolbox Design (`config/slam.yaml`)

Copy `/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml` as the verified Jazzy parameter template before applying overrides. The top-level YAML key **must** be `slam_toolbox:` (matching the node name); any other root key is silently ignored in Jazzy. Pass `use_sim_time: true` via launch argument rather than hardcoding it in YAML.

| Parameter | Value | Justification (Atlas `8 × 6 m` Warehouse, `~0.75` RTF WSL2) |
| --- | --- | --- |
| `solver_plugin` | `solver_plugins::CeresSolver` | Jazzy default (`SPARSE_NORMAL_CHOLESKY`, `SCHUR_JACOBI`) |
| `mode` | `mapping` | Online async SLAM; drops excess scans instead of building backlog at `~0.75` RTF |
| `odom_frame` / `map_frame` / `base_frame` | `odom` / `map` / `base_link` | Matches M1–M3 TF tree; avoids default `base_footprint` mismatch

 |
| `scan_topic` | `/scan` | Matches `bridge.yaml` output

 |
| `use_map_saver` | `true` | Enables `/slam_toolbox/save_map` and serialization services |
| `resolution` | `0.05` | Matches `PROJECT_CONTEXT.md`; `0.05 m/cell` resolves `1.20 m` aisles cleanly (`24` cells)

 |
| `min_laser_range` / `max_laser_range` | `0.12` / `8.0` | Matches `atlas_lidar` physical bounds; excludes housing and out-of-range noise |
| `throttle_scans` | `1` | At `10 Hz` sim (`~7.5 Hz` wall), processing every eligible scan is lightweight; raise to `2` only if queue lag appears |
| `minimum_time_interval` | `0.2` | Bounds pose-graph insertion rate (`≤ 5 Hz` sim) without starving corners |
| `minimum_travel_distance` | `0.20` | Tightened from `0.50 m` default so short `1.20–2.10 m` corridors insert dense graph nodes |
| `minimum_travel_heading` | `0.25` | Tightened from `0.50 rad` (`~14°` vs `29°`) to anchor `90°` shelf turns cleanly |
| `scan_buffer_size` / `scan_buffer_maximum_scan_distance` | `10` / `8.0` | Local correlative window sized to the `8 m` room |
| `use_scan_matching` / `use_scan_barycenter` | `true` / `true` | Refines wheel odometry (M2 `≤ 0.35%` dist, `≤ 0.53%` yaw) against walls and `west_pilaster`

 |
| `do_loop_closing` | `true` | Eliminates residual drift when revisiting spawn and perimeter loops |
| `loop_search_maximum_distance` | `3.0` | Covers cross-aisle and return-to-origin closure without false matches across thin shelves |
| `loop_match_minimum_chain_size` | `8` | Slightly below default `10` to trigger reliable closures inside an `8 × 6 m` space |
| `loop_match_maximum_variance_coarse` | `3.0` | Standard Jazzy bound; keeps coarse matcher selective |
| `loop_match_minimum_response_coarse` / `_fine` | `0.35` / `0.45` | Standard thresholds; prevents false closures between parallel North/South corridors |
| `map_update_interval` | `2.0` | Faster feedback than `5.0 s` default for a small `160 × 120` cell grid (~20 KB), negligible CPU cost |
| `transform_publish_period` | `0.02` | `50 Hz` `map -> odom` publication matching Jazzy default |
| `transform_timeout` | `0.5` | Raised from `0.2 s` default to absorb WSL2 `~0.75` RTF TF scheduling jitter |
| `tf_buffer_duration` | `30.0` | Sufficient history for async scan matching and loop-closure optimization |

### Jazzy Lifecycle & `/scan` QoS Verification Gate

* **Lifecycle Activation:** In ROS 2 Jazzy, `async_slam_toolbox_node` is a `LifecycleNode`; launching it as a raw `Node` leaves it `unconfigured` with no `/map` or `/scan` subscription. `mapping.launch.py` **must** include `slam_toolbox/launch/online_async_launch.py` with `use_sim_time`, `slam_params_file`, `autostart:=true`, and `use_lifecycle_manager:=false`. Verify `ros2 lifecycle get /slam_toolbox` returns `active [3]`.
* **`/scan` QoS Compatibility Check (Mandatory in M4.2):** `bridge.yaml` publishes `/scan` as `BEST_EFFORT / VOLATILE` (`SENSOR_DATA`). Immediately after launching `mapping.launch.py`, inspect `ros2 topic info /scan -v`. A `BEST_EFFORT` subscription matches directly; if the installed Jazzy `slam_toolbox` binary subscribes `RELIABLE`, DDS drops all scans silently (with an incompatible-QoS warning). If mismatch occurs, do **not** add a relay node: first verify whether `qos_overrides` is accepted by the installed subscription, otherwise request an owner change-control record to switch `bridge.yaml`'s `/scan` publisher QoS to `RELIABLE` (which legally serves both `RELIABLE` and `BEST_EFFORT` subscribers).



---

## 3. File-by-File Implementation Plan (`M4.1`–`M4.G`)

| Task | File / Path | Action & Architectural Details |
| --- | --- | --- |
| **M4.1** | `src/amr_navigation/package.xml` | Create (`format="3"`, `Apache-2.0`). Declare `<buildtool_depend>ament_cmake</buildtool_depend>`, `<exec_depend>` for `slam_toolbox`, `nav2_map_server`, `rviz2`, `launch`, `launch_ros`, `ament_index_python` (defer `nav2_amcl`/`nav2_bringup` until M5/M6 or keep only M4-used deps per Section 7), and `<test_depend>` for `ament_lint_auto`/`ament_lint_common`.

 |
| **M4.1** | `src/amr_navigation/CMakeLists.txt` | Install `config/`, `launch/`, `maps/`, `rviz/` (create all four directories plus `maps/.gitkeep` before building so `colcon build` succeeds). Enable `ament_lint_auto` tests.

 |
| **M4.2** | `src/amr_navigation/config/slam.yaml` | Populate verified Jazzy `online_async` parameters from Section 2 under `slam_toolbox: ros__parameters:`. |
| **M4.2** | `src/amr_navigation/launch/mapping.launch.py` | Include `slam_toolbox/launch/online_async_launch.py` with `use_sim_time` (default `'true'`), `slam_params_file` (default `amr_navigation/config/slam.yaml`), `autostart:='true'`, `use_lifecycle_manager:='false'`. Launch **no** simulator, bridge, AMCL, `map_server`, or default RViz (optional `rviz:=false` arg allowed only if simulation runs with `rviz:=false` to prevent duplicate RViz).

 |
| **M4.2** | `src/amr_navigation/rviz/mapping.rviz` | `Fixed Frame: map`, `rviz_default_plugins/TF` transformer. Displays: `Grid`, `Map` (`/map`, Reliability `Reliable`, Durability `Transient Local`), `LaserScan` (`/scan`, `Best Effort`, `Volatile`, size `0.03 m`), `RobotModel` (`/robot_description`, `Reliable`, `Transient Local`), `TF` (names + axes), optional `Odometry` (`/odom`, `Reliable`).

 |
| **M4.3** | Manual teleop session | Run `simulation.launch.py world:=warehouse gui:=false rviz:=false` (T1), `mapping.launch.py` (T2), `rviz2 -d .../mapping.rviz --ros-args -p use_sim_time:=true` (T3), `teleop_twist_keyboard` capped to slow mapping speeds (T4).

 |
| **M4.4** | `src/amr_navigation/maps/warehouse.{yaml,pgm}` | Save occupancy grid via `map_saver_cli`, inspect YAML/PGM integrity, rebuild `amr_navigation` so `maps/` installs to share, and optionally export pose graph.

 |
| **M4.G** | `TASKS.md`, `docs/images/`, `docs/results/` | Archive map PNG/PGM preview, RViz mapping screenshot, `view_frames` PDF (`map -> odom -> base_link -> laser_link`), telemetry log, and commit after owner review.

 |

---

## 4. Manual Exploration Strategy & Distortion Prevention

### 4.1 Recommended Warehouse Exploration Route

Run `teleop_twist_keyboard` with reduced velocities: **`v ≤ 0.15 m/s`** linear, **`ω ≤ 0.40 rad/s`** angular (pause `2–3 s` at spawn before moving so initial scan anchors the origin).

1. **Central Aisle & East Bay:** Drive East along `y = 0` from `(0, 0)` to `(+3.10, 0.0)`, pause, turn South to `SE bay (+2.90, -2.25)`.
2. **South Corridor:** Drive West along `y ≈ -2.30` past `shelf_south` to `(-3.10, -2.25)`.
3. **West Corridor & Pilaster:** Drive North along `x ≈ -3.10`, passing `west_pilaster` (`x = -3.85, y = +0.80`) slowly—this asymmetric feature locks global orientation—to `NW bay (-3.10, +2.30)`.
4. **North Corridor & NE Bay:** Drive East along `y ≈ +2.30` past `shelf_north_west` and `shelf_north_east` to `NE bay (+3.10, +2.30)`.
5. **Cross-Aisle & Loop Closure:** Return West along North corridor to `x = +0.20`, drive South through the `1.20 m` North cross-aisle back into the central aisle, revisit `(0, 0)`, execute one slow `360°` turn to close the loop, send explicit zero (`k`), and wait `5 s` (`≥ 2` map update intervals) before saving.

### 4.2 Preventing Distorted or Incomplete Maps

* **Avoid fast in-place spinning:** High `ω` with `0.0` `time_increment` causes rotational scan blur and double-walled corners; stay `≤ 0.40 rad/s`.
* **Never collide or scrape shelves:** Wheel slip violates odometry priors (remember the `4 mm` collision wheel ends `15.5 mm` inside each visual wheel face). Keep centered in aisles (`≥ 0.41 m` side margin in the `1.20 m` cross-aisle).


* **Always close the loop:** Stopping immediately after the outer perimeter leaves minor angular drift uncorrected; revisiting `(0, 0)` via the cross-aisle gives Ceres a strong loop constraint.
* **Wait for `/map` settle:** Because `map_update_interval` is `2.0 s`, saving while moving captures an outdated grid.

---

## 5. Map Saving Procedure

While `simulation.launch.py` and `mapping.launch.py` are still running (robot stopped and map settled):

* **Occupancy Grid (Mandatory for M5 AMCL):**
Run `ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/src/amr_navigation/maps/warehouse --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0`. Verify `warehouse.yaml` contains relative `image: warehouse.pgm` (not an absolute path), `resolution: 0.05`, `mode: trinary`, `occupied_thresh: 0.65`, `free_thresh: 0.25`, and valid `origin: [x, y, 0.0]`.


* **Serialized Pose Graph (Optional, for future mapping continuation):**
Call `ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/yash_surve/amr_ws/src/amr_navigation/maps/warehouse_posegraph'}"`. Produces `.posegraph` and `.data` files; keep optional (M5 AMCL consumes only `.yaml` + `.pgm`).



---

## 6. Measurable Acceptance Criteria & Lightweight Performance Test

### 6.1 Map & Graph Acceptance Criteria

* **Build & Lint:** Clean Jazzy two-worker build of `amr_navigation` plus `colcon test --packages-select amr_navigation` pass with `0` failures; `maps/warehouse.{yaml,pgm}` resolve under `install/amr_navigation/share/amr_navigation/maps/`.


* **Node & TF Ownership:** `ros2 lifecycle get /slam_toolbox` returns `active [3]`; `use_sim_time` is `true`; `/map` has exactly `1` publisher (`/slam_toolbox`, `RELIABLE`/`TRANSIENT_LOCAL`); `view_frames` confirms unbroken `map -> odom -> base_link -> laser_link` with zero duplicate `map -> odom` publishers.


* **Geometric Map Fidelity (Measured on `warehouse.pgm` + `warehouse.yaml`):**
* Interior wall-to-wall dimensions measure **`8.00 ± 0.15 m` (X)** and **`6.00 ± 0.15 m` (Y)**; perimeter walls are closed with no gaps.
* All four interior structures (`shelf_north_west`, `shelf_north_east`, `shelf_south`, `west_pilaster`) appear cleanly without double-wall ghosting exceeding `2` cells (`0.10 m`).
* Narrowest cross-aisle measures `≥ 1.10 m` (`≥ 22` contiguous free white pixels).
* All three planned M8 station centers—NW `(-3.10, +2.30)`, NE `(+3.10, +2.30)`, SE `(+2.90, -2.25)`—lie in contiguous free space (`value == 0` / white) with `≥ 0.50 m` free radius and `0` unmapped grey holes inside navigable aisles.



### 6.2 Lightweight WSL2 Performance Test

* Run the full exploration loop (`~3–5 min` wall time) with `gui:=false` Gazebo + `mapping.launch.py` + `rviz2` (`mapping.rviz`).
* Record effective RTF, `map -> odom` transform rate (`view_frames`), `/slam_toolbox` + `gz` + `rviz2` peak summed RSS (`ps`/`free -h`), and `SIGINT` shutdown time.
* **Pass Criteria:** No crashes or `Message Filter dropping message` floods, sustained headless `RTF ≥ 0.60` (vs `0.75` M3 baseline), WSL memory usage `< 75%` of `~7.4 GiB` (`MemAvailable` positive, zero OOM kills), and clean `SIGINT` exit with zero surviving processes.