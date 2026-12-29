# Atlas AMR — System Architecture

Every interface, topic, frame, state, and package relationship in this document is verified against the repository source files under `src/`.

## 1. Six-Package Layout & Responsibilities

| Package | Build Type | Primary Role | Key Artifacts |
| --- | --- | --- | --- |
| `amr_description` | `ament_cmake` | Differential-drive URDF/Xacro model, inertias, collision geometry, optional Gazebo extensions | `urdf/amr.urdf.xacro`, `urdf/amr.gazebo.xacro`, `launch/display.launch.py`, `rviz/description.rviz` |
| `amr_simulation` | `ament_cmake` | Gazebo Harmonic worlds, spawning, ROS–Gazebo bridge config | `worlds/warehouse.sdf`, `worlds/empty_warehouse.sdf`, `config/bridge.yaml`, `launch/simulation.launch.py`, `launch/world.launch.py` |
| `amr_navigation` | `ament_cmake` | SLAM Toolbox config, saved warehouse map, AMCL, Nav2 stack & RViz views | `maps/warehouse.{yaml,pgm}`, `config/{slam,amcl,nav2}.yaml`, `launch/{mapping,localization,navigation}.launch.py`, `rviz/*.rviz` |
| `amr_safety` | `ament_cmake` | Pure C++17 collision/watchdog logic + `rclcpp` `velocity_guard` node (sole `/cmd_vel` publisher) | `include/amr_safety/guard_logic.hpp`, `src/{guard_logic,velocity_guard}.cpp`, `config/guard.yaml`, `launch/safety.launch.py` |
| `amr_mission` | `ament_python` | Pure-Python FSM & strict waypoint validator + `rclpy` `NavigateToPose` client | `config/waypoints.yaml`, `amr_mission/{mission_logic,mission_manager}.py`, `test/*.py` |
| `amr_bringup` | `ament_cmake` | Unified mode-based top-level launch orchestration (`description`, `mapping`, `navigation`, `mission`) | `launch/bringup.launch.py`, `test/test_bringup_launch.py` |

## 2. Overall Architecture

```mermaid
flowchart TB
    subgraph Bringup["amr_bringup (bringup.launch.py)"]
        M["mode:=description|mapping|navigation|mission"]
    end

    subgraph Sim["Simulation Layer (amr_simulation + amr_description)"]
        GZ["Gazebo Harmonic (warehouse.sdf, ogre2)"]
        BR["ros_gz_bridge (parameter_bridge)"]
        RSP["robot_state_publisher"]
    end

    subgraph Perc["Mapping / Localization (amr_navigation)"]
        SLAM["slam_toolbox (mapping mode only)"]
        MS["map_server (nav/mission only)"]
        AMCL["amcl (nav/mission only)"]
    end

    subgraph Nav["Navigation & Mission"]
        NAV["Nav2 (planner, controller, behavior, bt_navigator, velocity_smoother)"]
        MM["mission_manager (amr_mission, explicit opt-in)"]
    end

    subgraph Safe["Safety Gate (amr_safety)"]
        VG["velocity_guard — SOLE /cmd_vel publisher"]
    end

    M --> Sim
    M --> Perc
    M --> Nav
    M --> Safe
    GZ <--> BR
    BR -->|"/scan, /odom, /tf, /clock"| Perc
    BR -->|"/scan, /odom"| Nav
    BR -->|"/scan"| VG
    MM -->|"NavigateToPose action"| NAV
    NAV -->|"/cmd_vel_requested"| VG
    VG -->|"/cmd_vel (Twist)"| BR
```

## 3. Package Dependencies

```mermaid
flowchart LR
    AB["amr_bringup"] --> AD["amr_description"]
    AB --> AS["amr_simulation"]
    AB --> AN["amr_navigation"]
    AB --> ASF["amr_safety"]
    AB --> AM["amr_mission"]
    AS --> AD
    AN --> ASF
```

- `amr_description`, `amr_safety`, and `amr_mission` have zero dependencies on sibling Atlas packages.
- `amr_simulation` depends on `amr_description`.
- `amr_navigation` depends on `amr_safety` (launches `velocity_guard` by default inside `navigation.launch.py`).
- `amr_bringup` depends on all five sibling packages.

## 4. ROS 2 Navigation Data Flow

```mermaid
flowchart LR
    GZ["Gazebo DiffDrive & gpu_lidar"] -->|"/model/atlas/scan"| BR["ros_gz_bridge"]
    GZ -->|"/model/atlas/odometry"| BR
    BR -->|"/scan (SENSOR_DATA)"| AMCL["amcl"]
    BR -->|"/scan (SENSOR_DATA)"| GC["global_costmap"]
    BR -->|"/scan (SENSOR_DATA)"| LC["local_costmap"]
    BR -->|"/scan (SENSOR_DATA)"| VG["velocity_guard"]
    MS["map_server"] -->|"/map (TRANSIENT_LOCAL)"| AMCL
    MS -->|"/map (TRANSIENT_LOCAL)"| GC
    MM["mission_manager"] -->|"NavigateToPose"| BT["bt_navigator"]
    BT --> PL["planner_server (NavFn A*)"]
    BT --> CT["controller_server (DWB)"]
    BT --> BH["behavior_server"]
    CT -->|"/cmd_vel_nav"| VS["velocity_smoother"]
    BH -->|"/cmd_vel_nav"| VS
    VS -->|"/cmd_vel_requested (Twist)"| VG
    VG -->|"/cmd_vel (Twist) — SOLE PUBLISHER"| BR
    BR -->|"/model/atlas/cmd_vel"| GZ
```

**Exclusivity invariant:** `slam_toolbox` (`mapping` mode) and `map_server` + `amcl` (`navigation`/`mission` modes) are mutually exclusive so only one node publishes `map -> odom` at any time.

## 5. Topic, Service & Action Interfaces

| Topic / Interface | Type | Producer | Consumer(s) | QoS / Notes |
| --- | --- | --- | --- | --- |
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` | All sim-mode nodes | `GZ_TO_ROS`, `use_sim_time=true` |
| `/scan` | `sensor_msgs/msg/LaserScan` | `ros_gz_bridge` | `slam_toolbox`, `amcl`, costmaps, `velocity_guard` | `SENSOR_DATA` (`BEST_EFFORT`) |
| `/odom` | `nav_msgs/msg/Odometry` | `ros_gz_bridge` | Nav2, RViz | `GZ_TO_ROS`, 25 Hz sim |
| `/joint_states` | `sensor_msgs/msg/JointState` | `ros_gz_bridge` | `robot_state_publisher` | `GZ_TO_ROS`, 25 Hz sim |
| `/tf` | `tf2_msgs/msg/TFMessage` | `ros_gz_bridge`, `robot_state_publisher`, `amcl` or `slam_toolbox` | TF2 listeners | Single `map -> odom` owner |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map_server` / `slam_toolbox` | `amcl`, `global_costmap`, RViz | `RELIABLE` / `TRANSIENT_LOCAL` |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | `amcl` | `mission_manager`, RViz | `RELIABLE` / `TRANSIENT_LOCAL` (motion-triggered: `update_min_d=0.10 m`, `update_min_a=0.15 rad`) |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | `controller_server`, `behavior_server` | `velocity_smoother` | Internal unstamped Twist |
| `/cmd_vel_requested` | `geometry_msgs/msg/Twist` | `velocity_smoother` (or remapped teleop) | `velocity_guard` | Owned by `velocity_smoother` in nav/mission |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | **`velocity_guard` (sole publisher)** | `ros_gz_bridge` | `ROS_TO_GZ` -> `/model/atlas/cmd_vel` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | `velocity_guard` | `mission_manager`, diagnostics | `QoS(10)`, name `amr_safety/velocity_guard` |
| `/mission/status` | `std_msgs/msg/String` (JSON) | `mission_manager` | Operators / observers | `RELIABLE` / `TRANSIENT_LOCAL`, depth 10 |
| `/safety/estop` | `std_srvs/srv/SetBool` | `velocity_guard` | Operators | Latches / clears `ESTOP_LATCHED` |
| `/safety/reset` | `std_srvs/srv/Trigger` | `velocity_guard` | Operators | Fault recovery reset |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `bt_navigator` | `mission_manager`, RViz | Single active goal enforced |

## 6. TF Frame Tree

```mermaid
flowchart TD
    MAP["map"] -->|"amcl (nav/mission) OR slam_toolbox (mapping)"| ODOM["odom"]
    ODOM -->|"ros_gz_bridge (Gazebo DiffDrive)"| BASE["base_link"]
    BASE -->|"robot_state_publisher (static)"| CHASSIS["chassis_link"]
    BASE -->|"robot_state_publisher (static)"| CASTER["caster_link"]
    BASE -->|"robot_state_publisher (static)"| LASER["laser_link (z = 0.22 m)"]
    BASE -->|"robot_state_publisher (continuous)"| LW["left_wheel_link (y = +0.17 m)"]
    BASE -->|"robot_state_publisher (continuous)"| RW["right_wheel_link (y = -0.17 m)"]
```

- In `description` mode, `map` and `odom` are not published; `base_link` is the TF root with `use_sim_time=false`.

## 7. Unified Launch Mode Relationships

```mermaid
flowchart LR
    B["bringup.launch.py"] -->|"mode:=description"| D["display.launch.py (use_sim_time=false)"]
    B -->|"mode:=mapping"| SIM1["simulation.launch.py (rviz:=false)"]
    B -->|"mode:=mapping"| SAFE1["safety.launch.py (velocity_guard)"]
    B -->|"mode:=mapping"| MAP["mapping.launch.py (slam_toolbox)"]
    B -->|"mode:=navigation"| SIM2["simulation.launch.py (rviz:=false)"]
    B -->|"mode:=navigation"| LOC2["localization.launch.py (map_server + amcl)"]
    B -->|"mode:=navigation"| NAV2["navigation.launch.py (Nav2 + velocity_guard)"]
    B -->|"mode:=mission"| SIM2
    B -->|"mode:=mission"| LOC2
    B -->|"mode:=mission"| NAV2
    B -->|"mode:=mission & start_mission:=true"| MM["mission_manager (amr_mission)"]
```

- `navigation.launch.py` already includes `safety.launch.py` (`launch_guard:=true`, `cmd_vel_topic:=/cmd_vel_requested`), preventing duplicate `velocity_guard` instances.
- `guard_params_file` is forwarded consistently across `mapping`, `navigation`, and `mission`.
- `start_mission` defaults to `false` so launching `mode:=mission` never auto-dispatches a mission; `start_mission:=true` outside `mode:=mission` is rejected with `ValueError`.
- `world.launch.py` guards `Shutdown()` with `context.is_shutdown` inside `OnProcessExit` to prevent the Jazzy `ROSAdapter.shutdown()` race on `SIGINT` while preserving crash/close shutdown propagation.

## 8. Velocity Guard State Machine (`amr_safety`)

```mermaid
stateDiagram-v2
    [*] --> STARTUP_HOLD
    STARTUP_HOLD --> IDLE_CMD_TIMEOUT : valid scan, stale/missing cmd
    STARTUP_HOLD --> NORMAL : valid scan & fresh safe cmd
    STARTUP_HOLD --> FAULT : invalid/stale scan
    IDLE_CMD_TIMEOUT --> NORMAL : fresh safe cmd
    IDLE_CMD_TIMEOUT --> OBSTACLE_BLOCKED : cmd collides w/ swept footprint
    IDLE_CMD_TIMEOUT --> FAULT : scan stale / invalid
    NORMAL --> IDLE_CMD_TIMEOUT : cmd_timeout_s (0.50 s)
    NORMAL --> OBSTACLE_BLOCKED : swept-footprint collision
    NORMAL --> SAFE_RETREAT : clearance-improving retreat cmd
    NORMAL --> FAULT : scan_timeout_s (0.50 s) / invalid scan
    OBSTACLE_BLOCKED --> SAFE_RETREAT : clearance-improving retreat cmd
    OBSTACLE_BLOCKED --> NORMAL : clear debounce scans + fresh cmd
    SAFE_RETREAT --> NORMAL : clear debounce scans + fresh cmd
    FAULT --> IDLE_CMD_TIMEOUT : recovery_valid_scans distinct fresh scans
    STARTUP_HOLD --> ESTOP_LATCHED : /safety/estop true
    IDLE_CMD_TIMEOUT --> ESTOP_LATCHED : /safety/estop true
    NORMAL --> ESTOP_LATCHED : /safety/estop true
    OBSTACLE_BLOCKED --> ESTOP_LATCHED : /safety/estop true
    SAFE_RETREAT --> ESTOP_LATCHED : /safety/estop true
    FAULT --> ESTOP_LATCHED : /safety/estop true
    ESTOP_LATCHED --> IDLE_CMD_TIMEOUT : /safety/estop false + valid scans + reset
```

- Pure C++17 `guard_logic` has zero ROS dependencies and enforces finite validation, velocity clamping (`0.25 m/s`, `0.80 rad/s`), direction-aware swept-footprint collision checking, conservative momentum tracking, steady-clock watchdogs (`scan_timeout_s = 0.50 s`, `cmd_timeout_s = 0.50 s`), distinct-scan recovery (`3` valid scans), and fresh-command requirement after faults.
- Graceful `SIGINT`/`SIGTERM` publishes zero `/cmd_vel` before context shutdown. Abrupt `SIGKILL`/crash leaves Gazebo DiffDrive holding the last velocity (`0.09120 m` drift in `0.6 s`, documented in M7.G).

## 9. Mission Manager State Machine (`amr_mission`)

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> WAIT_FOR_SERVER : start()
    WAIT_FOR_SERVER --> SEND_GOAL : clock + Nav2 + AMCL/TF + guard OK
    WAIT_FOR_SERVER --> FAILED : server_timeout_s
    SEND_GOAL --> NAVIGATING : goal accepted (matching attempt_id)
    SEND_GOAL --> FAILED : goal rejected
    SEND_GOAL --> CANCELING : stop/fault while acceptance pending
    NAVIGATING --> ARRIVED : SUCCEEDED (no stop latched)
    NAVIGATING --> CANCELING : timeout / stop / fault / disconnect
    NAVIGATING --> SEND_GOAL : ABORTED & retry available
    NAVIGATING --> FAILED : ABORTED & retries exhausted
    CANCELING --> CANCELED : operator stop confirmed (incl. late SUCCEEDED)
    CANCELING --> FAILED : fault/timeout confirmed or CANCEL_UNCONFIRMED_TIMEOUT
    ARRIVED --> SEND_GOAL : more waypoints remain
    ARRIVED --> COMPLETED : all waypoints reached
    COMPLETED --> [*]
    FAILED --> [*]
    CANCELED --> [*]
```

- Pure-Python `MissionStateMachine` tracks monotonic `attempt_id`s to discard stale asynchronous callbacks and latches stop/fault flags so a **late `SUCCEEDED` never dispatches another waypoint**.
- Readiness accepts healthy `IDLE_CMD_TIMEOUT` (`level=OK`), requires valid `/amcl_pose` with `sigma_xy <= 0.35 m` and `sigma_yaw <= 0.35 rad`, fresh `map -> base_link` TF, sole `/cmd_vel` owner `velocity_guard`, and sole `/cmd_vel_requested` owner `velocity_smoother`.

## 10. Mission Execution Sequence

```mermaid
sequenceDiagram
    participant Op as Operator
    participant MM as mission_manager
    participant AMCL as amcl / TF2
    participant VG as velocity_guard
    participant Nav2 as bt_navigator + DWB
    participant GZ as Gazebo Harmonic

    Op->>AMCL: Publish /initialpose + motion nudge
    AMCL-->>MM: /amcl_pose (sigma <= 0.35) + map->base_link TF
    VG-->>MM: /diagnostics (IDLE_CMD_TIMEOUT, OK)
    MM->>Nav2: SendGoal (station_a)
    Nav2->>VG: /cmd_vel_requested (Twist)
    VG->>GZ: /cmd_vel (Twist, validated)
    Nav2-->>MM: Result SUCCEEDED (station_a)
    MM->>Nav2: SendGoal (station_b) -> SUCCEEDED
    MM->>Nav2: SendGoal (station_c) -> SUCCEEDED
    MM-->>Op: /mission/status COMPLETED + flushed CSV report
```

## 11. Simulation Clock & Nav2 Lifecycle

- All simulation-mode nodes run with `use_sim_time=true` fed from Gazebo `/clock` via `ros_gz_bridge`.
- `velocity_guard` watchdogs and `mission_manager` wall-clock deadlines use **steady monotonic clocks**, remaining active even if `/clock` freezes.
- `lifecycle_manager_localization` manages `map_server` and `amcl`; `lifecycle_manager_navigation` manages `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, and `velocity_smoother`.
- `planner_server` and downstream nodes intentionally wait until `/initialpose` provides `map -> odom` before completing activation.
