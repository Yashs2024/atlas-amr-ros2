# Atlas AMR — Technical Interview Guide (32 Project-Specific Q&As)

Every answer below is grounded directly in the actual Atlas AMR implementation and measured engineering history.

### Architecture, ROS 2 & QoS
1. **Why six separate ROS 2 packages instead of one monolith?**
   Clean dependency layering and isolated testing: `amr_description`, `amr_safety`, and `amr_mission` have zero sibling dependencies, `amr_simulation` depends on `amr_description`, `amr_navigation` depends on `amr_safety`, and `amr_bringup` orchestrates all five.
2. **Why is `amr_safety` `ament_cmake` (C++17) while `amr_mission` is `ament_python`?**
   `velocity_guard` runs in the `20 Hz` velocity hot path with deterministic memory and swept-footprint geometry math (`guard_logic`), fitting C++17 and GoogleTest. `mission_manager` is high-level async action orchestration, YAML parsing, JSON status, and CSV reporting, where Python/`rclpy`/`pytest` maximize clarity and test speed.
3. **What QoS does `/scan` use and why?**
   `SENSOR_DATA` (`BEST_EFFORT`, volatile) from `ros_gz_bridge` (`bridge.yaml`). Matching `SensorDataQoS` in `velocity_guard`, AMCL, and costmaps prevents silent zero-message discovery mismatches.
4. **What QoS do `/map`, `/amcl_pose`, and `/mission/status` use?**
   `RELIABLE` + `TRANSIENT_LOCAL` so late-joining subscribers (RViz2, costmaps, `mission_manager`, observers) immediately receive the latest latched map, pose, or mission state.
5. **Why does FastDDS reject `ROS_DOMAIN_ID=236`?**
   Discovered during M9.3: FastDDS's default multicast port formula overflows above domain `232`, so all isolated test runs must use `ROS_DOMAIN_ID` in `0..232`.
6. **How do you prevent duplicate `velocity_guard` instances across modes?**
   `navigation.launch.py` already includes `safety.launch.py` (`launch_guard:=true`). In `bringup.launch.py`, `mapping` includes `safety.launch.py` directly, while `navigation`/`mission` rely solely on `navigation.launch.py`'s include.

### Robot Model, TF2 & Gazebo
7. **Why separate `amr.urdf.xacro` from `amr.gazebo.xacro`?**
   Keeps `amr_description` simulator-agnostic (`gazebo:=false` default) for `display.launch.py`, while `simulation.launch.py` passes `gazebo:=true` to attach DiffDrive, JointStatePublisher, friction, and `gpu_lidar`.
8. **What is the TF tree and who owns each transform?**
   `map -> odom` (`amcl` in nav/mission OR `slam_toolbox` in mapping — strictly exclusive), `odom -> base_link` (`ros_gz_bridge` from Gazebo DiffDrive), and `base_link -> {chassis_link, caster_link, laser_link, left_wheel_link, right_wheel_link}` (`robot_state_publisher`).
9. **Why must `wheel` inertial `rpy` be `0 0 0` while visual/collision are rotated?**
   To keep the wheel spin axis aligned with link-Y (`iyy = 0.0004375`, `ixx = izz = 0.0002545`) without accidentally swapping principal inertia moments during cylindrical rotation.
10. **How did you fix the `mapping` mode SIGINT exit code `1` race?**
    In `world.launch.py`, `ExecuteProcess(..., on_exit=Shutdown())` emitted a second `Shutdown` event during an already-in-progress `SIGINT` teardown, racing with `launch_ros`'s `ROSAdapter.shutdown()`. Guarding it with `if context.is_shutdown: return None` inside `OnProcessExit` eliminated the race (`rc=0`) while preserving crash/close shutdown.

### SLAM, AMCL & Ground Truth
11. **How did you measure true localization and goal accuracy without trusting AMCL's own pose?**
    We fitted a frozen rigid `world_to_map` transform (`docs/results/m5_map_world_alignment.json`) via robust least squares to the four warehouse perimeter inner faces — completely independent of AMCL and robot trajectories — and compared aligned Gazebo ground-truth poses against goal coordinates.
12. **Why did `mission_manager` fail with `AMCL_POSE_STALE` during M8.6 startup?**
    `amcl.yaml` sets `update_min_d: 0.10` and `update_min_a: 0.15`, so AMCL publishes `/amcl_pose` only on `/initialpose` or sufficient motion — not continuously when stationary. Raising `max_amcl_pose_age_s` default from `2.0 s` to `30.0 s` while keeping continuous `map -> base_link` TF freshness eliminated the false rejection.
13. **Why did you use an ordinary motion nudge instead of `/request_nomotion_update`?**
    `/initialpose` uses RViz-default covariance (`0.25` → `sigma_xy = 0.707 m`). A short motion nudge through `/cmd_vel_requested` -> `velocity_guard` lets AMCL converge organically (`sigma_xy <= 0.30 m`) through real odometry + scan updates.
14. **Why are `mapping` and `localization` mutually exclusive?**
    Both `slam_toolbox` and `amcl` publish `map -> odom`; running both simultaneously causes TF fighting and corrupted costmaps.

### Nav2 & Costmaps
15. **Why NavFn A* + DWB with `ObstacleFootprint` critic?**
    NavFn A* gives deterministic global paths in the small `8 × 6 m` warehouse (`0.05 m` tolerance); DWB with `vy_samples: 1` enforces non-holonomic differential-drive motion, and adding `ObstacleFootprint` evaluates the full padded rectangular robot body instead of just the center cell.
16. **What real bug caused false navigation success in M6.4?**
    Both costmaps had scan `max_obstacle_height: 0.0 m`, silently rejecting LiDAR returns from a box at the `0.22 m` laser height! Nav2 thought the aisle was clear, wheel odometry slipped against the box, and it reported `SUCCEEDED` `1.36 m` short. Raising both limits to `2.0 m` restored obstacle marking and replanning.
17. **Why does `planner_server` wait during cold start before `/initialpose` is set?**
    Its global costmap needs the `map -> base_link` transform, which AMCL intentionally withholds until `/initialpose` is received (no fake static `map -> odom`).
18. **Why does `velocity_smoother` sit before `velocity_guard` instead of after?**
    Safety must always be the **final authority** closest to the actuator bridge (`controller`/`behavior` → `/cmd_vel_nav` → `velocity_smoother` → `/cmd_vel_requested` → `velocity_guard` → `/cmd_vel`).

### C++ `velocity_guard` Safety Design
19. **Why keep `guard_logic` independent of ROS?**
    Pure C++17 with injectable timestamps enables fast, deterministic GoogleTest coverage of boundary conditions, NaN/Inf scans, contiguous invalid sectors, clock resets, E-stop latching, and swept-footprint collisions with zero middleware flakiness.
20. **How does `velocity_guard` handle sudden deceleration and momentum?**
    It tracks conservative linear/angular velocity envelopes (`0.40 m/s²`, `1.20 rad/s²` — deliberately under-promising vs Gazebo DiffDrive's `0.50` / `1.50` limits) plus a `0.20 s` latency budget when projecting swept footprints.
21. **Why require distinct fresh scans for fault recovery?**
    Prevents a single cached/duplicate scan message from clearing a `FAULT` or `ESTOP_LATCHED` state (`recovery_valid_scans: 3`).
22. **Why require a fresh command after fault clearance?**
    Prevents a stale pre-fault velocity command from unexpectedly restarting motion the instant an obstacle moves away or E-stop clears.
23. **What happens if `velocity_guard` is killed with `SIGKILL`?**
    Graceful `SIGINT`/`SIGTERM` publishes zero `/cmd_vel`, but abrupt `SIGKILL` cannot run cleanup handlers — Gazebo DiffDrive holds the last velocity (`0.09120 m` drift measured in `0.6 s`). That is why `velocity_guard` is documented as a simulation software gate, not certified industrial safety.

### Python `mission_manager` & Concurrency
24. **How do you prevent a late `SUCCEEDED` callback from dispatching the next waypoint after an operator stop?**
    `MissionStateMachine` uses monotonic `attempt_id`s to discard stale async callbacks and latches a `_stop_latched` flag when stop/fault occurs; a late `SUCCEEDED` transitions to `CANCELED`/`FAILED`, never `ARRIVED -> SEND_GOAL`.
25. **Why does `mission_manager` accept `IDLE_CMD_TIMEOUT` as healthy at startup?**
    Before the first goal is dispatched, no velocity command has been sent, so a healthy `velocity_guard` sits in `IDLE_CMD_TIMEOUT` (`level=OK`). Rejecting it would deadlock mission startup.
26. **Why use dual clocks (sim + steady wall) in `mission_manager`?**
    If Gazebo `/clock` freezes, a sim-time-only timer would hang forever. A `10 Hz` `ClockType.STEADY_TIME` timer ensures watchdogs, `goal_wall_timeout_s`, and cancellation deadlines always fire.

### Benchmarking, WSL2 & Debugging
27. **Why did `ep_07` fail with `SCAN_STALE` during M9.4?**
    `guard_logic.cpp` uses a `500 ms` steady-clock watchdog. At headless `RTF ~0.50`, a `10 Hz` sim LiDAR delivers at `~5 Hz` wall (`~200 ms`/scan), and M9.5 measured worst wall gaps of `442 ms` headless (`486 ms` with GUI+RViz). A transient WSL2 stall pushed `ep_07` past `500 ms`; `controller_server` logged a missed loop `116 ms` later, and the guard recovered `0.99 s` later.
28. **Why didn't you just raise `scan_timeout_s` to fix `ep_07`?**
    Masking a WSL2 scheduling stall by weakening a safety watchdog would degrade real obstacle/sensor-loss stopping response. Keeping `0.50 s` preserves honest fail-safe behavior and exposes the real compute constraint.
29. **Why did `planner_server` abort with `SIGABRT (-6)` in fault tests F2/F3?**
    Confirmed upstream ROS 2 Jazzy `nav2_planner` / `class_loader` issue: interrupting `planner_server` with `SIGINT` while blocked inside `on_activate` (waiting for `map -> base_link` because AMCL was uninitialized) fails global costmap transition `3`, triggers a live-object library-unload warning, and calls `std::terminate()`.
30. **Why were `5` `ament_cppcheck` tests skipped even though `cppcheck` is installed?**
    Upstream ROS 2 Jazzy `ament_cppcheck` automatically skips `cppcheck 2.13.0` due to known performance issues. Running `cppcheck --library=googletest` directly on `src/amr_safety` reported `0` errors and `0` warnings.
31. **How did you fix the `test_mission_integration.py` blocking tests?**
    Originally `MockNavServer` shared the same `SingleThreadedExecutor` as `mission_manager`, so `time.sleep()` in `_execute_cb` starved timers and cancel callbacks. Moving `MockNavServer` onto a background `MultiThreadedExecutor(num_threads=2)` with explicit `ActionServer.destroy()` made all 10 integration tests deterministic.
32. **Why is headless Config A recommended on WSL2?**
    On the Ryzen 5 5500U (6C/12T, `7619 MiB` WSL2 RAM), headless Config A runs at `RTF 0.522`, `1018 MiB` process-tree RSS, and `553%` CPU — vs `RTF 0.304`, `1874 MiB` RSS, and `805%` CPU when Gazebo GUI and RViz2 run together.
