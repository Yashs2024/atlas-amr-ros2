# Atlas AMR — M3 Architecture & Design Specification (`ai_reviews/GEMINI_M3_DESIGN.md`)

**Milestone:** M3 — Simulated 2D LiDAR and Warehouse Environment (`M3.1`–`M3.4`, `M3.G`)

**Target Stack:** ROS 2 Jazzy Jalisco, Gazebo Harmonic (`gz-sim8`), `ros_gz` (1.0.x), Ubuntu 24.04 WSL2 (16 GB host RAM)

**Status:** Design review only (no code implementation; SLAM and Nav2 remain out of scope)

---

## 1. Scope & Preserved M1/M2 Invariants

M3 adds planar 2D LiDAR perception and a repeatable `8 × 6 m` warehouse world inside the existing `amr_description` and `amr_simulation` packages without creating `amr_navigation` or starting SLAM/Nav2. All validated M1/M2 artifacts remain frozen:

* **Geometry & Mass:** Chassis `0.36 × 0.30 × 0.12 m`, `0.03 m` clearance, `0.05 m` wheel radius, `0.34 m` separation, rear caster `r = 0.015 m` at `x = -0.145 m`, pedestal (`r = 0.03 m`, `h = 0.05 m` merged in `chassis_link`), `laser_link` cylinder (`r = 0.035 m`, `h = 0.040 m`) fixed at `(0, 0, 0.22) m`, and `5.00 kg` total mass with CoM `(-0.0389, 0, 0.0881) m`.
* **Physics & Motion:** Simulation-only `0.004 m` Gazebo wheel collision width (`wheel_collision_width` under `gazebo:=true`; `0.035 m` visual and M1 default retained), unrotated wheel inertia (`Iyy = 0.0004375`, `Ixx = Izz = 0.0002545`), `DiffDrive` limits (`±0.25 m/s`, `±0.8 rad/s`, `±0.5 m/s²`, `±1.5 rad/s²`, `25 Hz` odom), and `JointStatePublisher` (documented Harmonic 8.11.0 high-rate limitation retained).
* **TF & Process Architecture:** Single `odom -> base_link` authority (bridge), single `base_link -> {chassis_link, left_wheel_link, right_wheel_link, caster_link, laser_link}` authority (`robot_state_publisher`), `use_sim_time:=true`, `shell=False` direct `gz sim` execution for clean SIGINT shutdown, and `empty_warehouse.sdf` preserved for M2 regression checks.



---

## 2. Lightweight 2D LiDAR Design (`laser_link`, `z = 0.22 m`)

### 2.1 Sensor Parameters & Justification

| Parameter | Setting | Architectural Rationale |
| --- | --- | --- |
| Gazebo sensor type | `gpu_lidar` (`GpuLidarSensor`) | Standard supported lidar in Harmonic `gz-sensors8` (`ray` is legacy Classic syntax) |
| Mount link & pose | `laser_link`, `(0, 0, 0, 0, 0, 0)` | Centered at `z = 0.22 m` (`0.07 m` above chassis top, `0.12 m` above wheels); unobstructed 360° plane

 |
| Horizontal FOV | `360°` (`-3.141593` to `+3.141593 rad`) | Full surround coverage for SLAM loop closure, AMCL, and M7 radial velocity guard

 |
| Samples & resolution | `360` horizontal (`~1.0°` step), `1` vertical (`0 rad`), resolution `1` | Low WSL2 GPU/CPU load; at `4 m` yields `~0.07 m` chord spacing—sufficient for `0.05 m` occupancy cells

 |
| Range & range res. | `0.12 m` to `8.00 m`, `0.01 m` resolution | `0.12 m` clears the `0.035 m` housing with zero self-occlusion; `8.0 m` spans the `8 m` warehouse; `0.01 m` is `5×` finer than `0.05 m` map cells

 |
| Update rate | `10 Hz` (sim time) | Matches project contract; at `0.25 m/s` and `0.8 rad/s`, motion between scans is `≤ 2.5 cm` and `≤ 4.6°`, avoiding scan skew

 |
| Noise model | Gaussian, `mean = 0.0`, `stddev = 0.01 m` | Mimics indoor 2D LiDAR (`±3 cm` 3σ < `0.05 m` grid); avoids zero-variance degeneracy in AMCL/SLAM |
| Gazebo flags | `always_on = true`, `visualize = false` | Eliminates unnecessary Gazebo 3D ray-fan rendering overhead on WSL2; visualize scans in RViz2

 |

### 2.2 Harmonic System, Frame ID, Bridge & QoS (Verified Against Jazzy/Harmonic Docs)

* **World Sensors System:** Add `gz-sim-sensors-system` (`gz::sim::systems::Sensors`) with `<render_engine>ogre2</render_engine>` to `warehouse.sdf` alongside existing `Physics`, `UserCommands`, and `SceneBroadcaster` plugins. Note: `gz-sensors8` only publishes scans when a subscriber exists—the running bridge satisfies this.


* **Fixed-Joint Lumping & `frame_id`:** Because `laser_joint` is `fixed`, URDF-to-SDF conversion lumps `laser_link` into `base_link`, causing default sensor headers to emit a scoped string (e.g., `atlas/base_link/gpu_lidar`). Setting `<gz_frame_id>laser_link</gz_frame_id>` inside the `<sensor>` tag is officially supported in Harmonic (`gz-sensors8`) and Nav2 Jazzy guides. Never invent a workaround static TF.


* **ROS–Gazebo Bridge (`config/bridge.yaml`):** Map Gazebo `/model/atlas/scan` (`gz.msgs.LaserScan`) → ROS `/scan` (`sensor_msgs/msg/LaserScan`) with `direction: GZ_TO_ROS` and `qos_profile: SENSOR_DATA` (verified supported in Jazzy `ros_gz_bridge` 1.0.25, publishing `BEST_EFFORT`/`VOLATILE` SensorDataQoS). If frame verification reveals any scoped header fallback, Jazzy `ros_gz_bridge` also supports YAML `frame_id: "laser_link"`, though `<gz_frame_id>` remains the primary source of truth.
* **RViz2 (`rviz/simulation.rviz`):** Retain `Fixed Frame: odom`, `Grid`, `RobotModel`, and `TF`; add `LaserScan` (`/scan`, Reliability: `Best Effort`, Durability: `Volatile`, `Size: 0.03 m`, flat bright color) and `Odometry` (`/odom`, covariance disabled).



---

## 3. Repeatable `8 × 6 m` Warehouse World Design (`worlds/warehouse.sdf`)

All obstacles are static axis-aligned primitives (`9` models total: `1` floor, `4` perimeter walls, `3` shelf blocks, `1` asymmetric pilaster)—zero external meshes, zero dynamic clutter, and solid faces through `z = 0.22 m` so LiDAR returns match physical collision hulls. Disable directional light shadows (`<cast_shadows>false</cast_shadows>`) to conserve WSL2 OGRE2 budget.

### 3.1 Coordinate Layout (Interior `x ∈ [-4.0, +4.0] m`, `y ∈ [-3.0, +3.0] m`)

| Structure | Center `(x, y, z)` m | Size `(L × W × H)` m | Inner Bounds / Role |
| --- | --- | --- | --- |
| Perimeter Walls (N / S) | `(0.0, ±3.10, 0.75)` | `8.40 × 0.20 × 1.50` | Inner faces at `y = ±3.00 m` |
| Perimeter Walls (E / W) | `(±4.10, 0.0, 0.75)` | `0.20 × 6.00 × 1.50` | Inner faces at `x = ±4.00 m` |
| `shelf_north_west` | `(-1.40, +1.35, 0.60)` | `2.00 × 0.60 × 1.20` | `x ∈ [-2.40, -0.40]`, `y ∈ [+1.05, +1.65]` |
| `shelf_north_east` | `(+1.60, +1.35, 0.60)` | `1.60 × 0.60 × 1.20` | `x ∈ [+0.80, +2.40]`, `y ∈ [+1.05, +1.65]` |
| `shelf_south` | `(-0.20, -1.35, 0.60)` | `4.00 × 0.60 × 1.20` | `x ∈ [-2.20, +1.80]`, `y ∈ [-1.65, -1.05]` |
| `west_pilaster` | `(-3.85, +0.80, 0.60)` | `0.30 × 0.60 × 1.20` | Breaks 180° rotational symmetry for SLAM/AMCL |

### 3.2 Clearance, Spawn & Downstream Readiness

* **Spawn Pose:** `(0.0, 0.0, 0.0)`, `yaw = 0.0` (center of main aisle; `≥ 1.05 m` from nearest obstacle).
* **Aisle Widths (All `≥ 1.20 m`, exceeding `≥ 0.85 m` target):** Main central aisle `2.10 m`; North and South outer corridors `1.35 m`; North cross-aisle (`x ∈ [-0.40, +0.80]`) `1.20 m`; West end aisle `1.30–1.60 m`; East end aisle `1.60–2.20 m`.
* **Nav2 & M7 Velocity Guard Margin:** Atlas's footprint (`0.36 × 0.38 m`, turning diameter `0.53 m`) plus M7's `~0.34 m` radial stop threshold (`0.68 m` diameter) retains `≥ 0.26 m` lateral centering buffer per side in the narrowest `1.20 m` aisle, preventing false guard triggers while ensuring robust Nav2 inflation clearances.


* **Planned Reachable Station Zones (M8 targets, verified on saved map in M4):** NW bay `(-3.10, +2.30)`, NE bay `(+3.10, +2.30)`, SE bay `(+2.90, -2.25)`—all with `≥ 0.65 m` radial free space.



---

## 4. File-by-File Implementation Plan (`M3.1`–`M3.G`)

* **`M3.1` — LiDAR Sensor (`src/amr_description/urdf/amr.gazebo.xacro`, `src/amr_description/test/test_urdf.py`):**
* Add `<gazebo reference="laser_link">` inside `amr_gazebo` (`gazebo:=true` only) defining the `gpu_lidar` sensor (`360` samples, `10 Hz`, `0.12–8.0 m`, `0.01 m` Gaussian noise, `<topic>/model/atlas/scan</topic>`, `<gz_frame_id>laser_link</gz_frame_id>`, `visualize=false`).
* Extend `test_urdf.py` to assert `gazebo:=false` remains sensor-free while `gazebo:=true` contains `gpu_lidar` on `laser_link` and passes `check_urdf` and `gz sdf --check`.


* **`M3.2` — LaserScan Bridge (`src/amr_simulation/config/bridge.yaml`):**
* Append the `/scan` ↔ `/model/atlas/scan` `GZ_TO_ROS` entry (`sensor_msgs/msg/LaserScan` / `gz.msgs.LaserScan`, `qos_profile: SENSOR_DATA`). Verify live `gz topic -l` before finalizing topic name.


* **`M3.3` — Warehouse World & Parameterized Launch (`src/amr_simulation/worlds/warehouse.sdf`, `launch/world.launch.py`, `launch/simulation.launch.py`):**
* Create `worlds/warehouse.sdf` (`<world name="warehouse">`) with Section 3 geometry and the `Sensors` (`ogre2`) system. Keep `empty_warehouse.sdf` untouched.
* Parameterize `world` / `world_name` launch arguments in `world.launch.py` and `simulation.launch.py` (default `warehouse.sdf` / `warehouse`, overridable to `empty_warehouse` for M2 regressions) so `spawn_atlas` dynamically waits on `/world/<world_name>/clock` and spawns into `<world_name>`. Support optional `headless_rendering` argument (`--headless-rendering`) for `gui:=false`.




* **`M3.4` — RViz Validation (`src/amr_simulation/rviz/simulation.rviz`):**
* Add `LaserScan` (`/scan`, Best Effort) and `Odometry` (`/odom`) displays to `simulation.rviz`; visually confirm scans match walls/shelves while driving manually along all corridors.


* **`M3.G` — Gate M3:**
* Run clean two-worker build, all `colcon test` regressions, measurable scan/performance tests (Section 6), capture RViz scan-overlay screenshot and CLI logs in `TASKS.md`, and commit after owner review.





---

## 5. Expected ROS Graph & TF Architecture

* **Active Nodes (Simulation):** `/ros_gz_bridge` (1), `/robot_state_publisher` (1), optional `/rviz2` (1), all `use_sim_time:=true`; zero `joint_state_publisher[_gui]` nodes.


* **Topics:** Existing `/clock`, `/cmd_vel`, `/odom`, `/tf`, `/tf_static`, `/joint_states`, `/robot_description` unchanged, plus `/scan` (`sensor_msgs/msg/LaserScan`, 1 publisher `/ros_gz_bridge`, `BEST_EFFORT`/`VOLATILE`, `header.frame_id == "laser_link"`, sim-time stamp matching `/clock`).


* **TF Tree:** Unchanged `odom -> base_link` (bridge) and `base_link -> {chassis_link, left_wheel_link, right_wheel_link, caster_link, laser_link}` (RSP), with zero duplicate edges.



---

## 6. Measurable Acceptance & Lightweight Performance Tests

1. **Static Cardinal Distance Accuracy (Robot Stationary at Spawn `(0, 0, 0)`):**
* Verify `header.frame_id == "laser_link"`, `len(ranges) == 360`, `angle_min/max ≈ ±π`, `range_min = 0.12`, `range_max = 8.0`, and `0%` unexpected `NaN` returns.
* Mean over `20` scans at cardinal bearings must match analytical wall/shelf distances within `±0.05 m` (`5σ` noise + `0.01 m` resolution): **`0° (+X): 4.00 m`** (East wall), **`180° (-X): 4.00 m`** (West wall), **`+90° (+Y): 3.00 m`** (North wall via cross-aisle), **`-90° (-Y): 1.05 m`** (`shelf_south`). Distinct `+90°` vs `-90°` values explicitly prove non-inverted scan orientation.


2. **Obstacle Detection & Dynamic TF Alignment:**
* Drive forward `+0.15 m/s` for `1.00 m` along the central aisle (stop with explicit zero): verify `+X` ray decreases by `1.00 ± 0.05 m` (`~3.00 m`), `-X` ray increases to `~5.00 m`, and `+90°` ray shifts from `3.00 m` (cross-aisle) to `1.05 m` (`shelf_north_east` face at `x = +1.00 m`).
* Drive a manual loop through central aisle, East/North/West corridors, and North cross-aisle without collisions or stale TF warnings; verify `tf2_echo odom laser_link` resolves continuously.


3. **Lightweight WSL2 Performance Test (60 s Sustained Run, `gui:=false` and `gui:=true`):**
* Measure simulated scan rate (`~10.0 ± 0.5 Hz` via stamp deltas) vs wall-clock `ros2 topic hz /scan`, Gazebo RTF (`/world/warehouse/stats`), and peak RSS memory (`free -h`, `ps` on `gz`/`rviz2`).
* **Pass threshold:** No sensor/renderer crash, `RTF ≥ 0.70` headless (record actual GUI RTF honestly), `/scan` simulated rate `9.5–10.5 Hz`, and WSL2 memory stays safely under `75%` of available RAM (`~7.4 GiB` WSL allocation observed in M0) with zero OOM kills.





---

## 7. WSL2 Rendering Risks & Practical Fallbacks

* **Headless `gpu_lidar` Failure Without `DISPLAY`:** Harmonic `gpu_lidar` requires an OpenGL/EGL context even in `-s` server mode. *Fallback:* Pass `--headless-rendering` to `gz sim -s -r` (uses EGL with `ogre2`); if WSL2 lacks working EGL without WSLg, keep WSLg `DISPLAY` exported while still running `-s` server-only.
* **OGRE2 Shader / WSLg d3d12 Driver Crash:** Certain WSL2 Mesa/D3D12 stacks fail with `ogre2`. *Fallback 1:* Switch `<render_engine>` in `warehouse.sdf` to `ogre`. *Fallback 2:* Test `LIBGL_ALWAYS_SOFTWARE=1` (llvmpipe) strictly for headless `gui:=false` verification—expect lower RTF and record measured impact.
* **High CPU / RAM Contention When Running GUI + RViz2 Together:** *Fallback:* Default daily mapping/testing to `gui:=false rviz:=true` (matching `PLAN.md` M3–M6 workflow), keep `<visualize>false</visualize>` on the LiDAR and `<cast_shadows>false</cast_shadows>` on lighting, and avoid altering `.wslconfig` unless sustained OOM occurs.