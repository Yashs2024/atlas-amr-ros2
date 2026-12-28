PROJECT_CONTEXT.md — Atlas AMR

Status: Planning only — no robot code, packages, worlds or launch files have been implemented.
Project owner: Yash Surve
Project: Atlas AMR — autonomous indoor warehouse inspection and waypoint patrol
Platform: ROS 2 Jazzy Jalisco, Ubuntu 24.04 Noble on WSL2, Gazebo Harmonic, RViz2
Workspace (proposed): ~/amr_ws (separate from an existing ROS workspace)
Languages: C++17 (rclcpp), Python 3 (rclpy), XML/Xacro, YAML, SDF
License proposal: Apache-2.0; review licenses of any reused assets or code.

1. Objective and demonstration

Build a simulation-first differential-drive autonomous mobile robot (AMR) able to:

Display a custom robot description and consistent TF tree in RViz2.

Drive in a small indoor warehouse using simulated wheel odometry and 2D LiDAR.

Generate and save a 2D occupancy grid using SLAM Toolbox.

Restart in localization mode using the saved map and Nav2 AMCL.

Navigate to a single goal, avoid obstacles and execute a sequence of inspection waypoints.

Run an original Python mission action client and an original C++ velocity guard with explicit diagnostics, timeouts and unit tests.

Produce reproducible simulation evidence, a short demo video, a documented benchmark, and a GitHub-ready README.

This is a realistic student portfolio project, not a safety-certified robot or a claim of physical deployment. A warehouse inspection mission means visiting marked locations; no camera-based inspection is required in the MVP.

2. Scope and design constraints

Item

Proposed initial value

Drive

Two driven wheels, one passive low-friction caster/support

Chassis

0.36 m length × 0.30 m width × 0.12 m height

Wheel radius / width

0.05 m / 0.035 m

Wheel separation

0.34 m center-to-center

Base frame

base_link, ground projection of drive axle midpoint, x forward, y left, z up

LiDAR

360° planar scan, centered over base, approximately 0.22 m above ground

Scan

360 samples, 10 Hz, intended range 0.12–8 m

Odometry

Gazebo DiffDrive, 20–30 Hz; no simulated ground-truth pose fed to navigation

Initial speed limit

0.25 m/s linear; 0.8 rad/s angular

Nav2 footprint

Approximate measured outer envelope, initial rectangle x ±0.18 m, y ±0.19 m; refine after collision model review

World

Approximately 8 × 6 m, flat floor, walls, two shelf rows, corridors ≥0.85 m, three reachable stations

Map resolution

0.05 m/cell

Hardware

MSI-class Ryzen 5 laptop, WSL2 Ubuntu, 16 GB total system RAM

All dimensions, rates and performance numbers are starting design targets, not measurements. Confirm collision clearances, inertia and wheel geometry in simulation before tuning Nav2. Use original primitive geometry; no heavy meshes, camera, AI model or GPU requirement.

2.1 Approved simulation design assumptions (source of truth for M1 geometry)

Item | Approved value
--- | ---
Chassis | 0.36 m length × 0.30 m width × 0.12 m height
Wheel radius / width | 0.05 m / 0.035 m
Wheel separation | 0.34 m center-to-center (drive axle)
Ground clearance | 0.03 m (chassis bottom above floor)
Rear caster | one passive caster, radius 0.015 m, at x = -0.145 m (behind axle)
Chassis CoM offset | x = -0.045 m from base_link (rear of base_link)
Laser frame | z = 0.22 m above base_link, centered over base
Pedestal | radius 0.03 m, height 0.05 m
Assumed total mass | 5 kg (distributed across links; composite CoM verified by URDF validation)
Base frame | base_link, ground projection of drive axle midpoint, x forward, y left, z up

These assumptions are fixed for M1. Changing chassis, wheel, caster, CoM, laser or mass requires a change-control record and owner approval before any geometry edit.

MVP exclusions: physical motors, micro-ROS, camera/deep learning, multi-robot fleet, docking, custom SLAM/planner, ROS 2 Control hardware interface, manipulation and outdoor terrain. Optional after the baseline: IMU + robot_localization EKF, ros2_control migration, physical hardware interface, CI integration tests. Do not add these before milestone M9 passes.

3. Technical decisions and invariants

Use modern Gazebo Harmonic and ros_gz; do not use Gazebo Classic, gazebo_ros_pkgs plugins, or old gazebo commands.

Keep all ROS packages in a clean workspace sourced from /opt/ros/jazzy/setup.bash; avoid sourcing another overlay unintentionally.

Use ament_cmake for description, simulation, navigation, bringup and C++ guard; use ament_python for Python mission code.

URDF/Xacro is the model source of truth. Add Gazebo-specific tags/includes for systems and sensor integration; inspect converted SDF. Define physical inertia and collision geometry, not visuals alone.

Use Gazebo DiffDrive and joint-state publication first, not ros2_control. Use a Gazebo SDF world with required Physics, Sensors (rendering engine), UserCommands and SceneBroadcaster systems as needed.

For each simulated node that consumes ROS time set use_sim_time:=true. Bridge Gazebo clock one-way into ROS; use a real steady clock for the velocity guard's receive watchdog.

Start with geometry_msgs/msg/Twist (unstamped), compatible with Jazzy Nav2 defaults and Gazebo DiffDrive bridge. Explicitly align any Nav2 component supporting enable_stamped_cmd_vel to false.

No more than one active command source per mode and exactly one publisher of final /cmd_vel in the release architecture. No duplicate TF authority for any child frame.

Mapping: SLAM Toolbox owns map -> odom and /map; do not run AMCL/map_server simultaneously.

Localization/navigation: map_server publishes saved map, AMCL owns map -> odom, SLAM Toolbox is stopped.

Initial pose is set explicitly in RViz2 for AMCL. Goals must use the map frame and valid quaternion.

Use standard ROS interfaces; no custom message package required for MVP.

Do not treat the test velocity guard as a real emergency stop or human-safety system. It is a simulated software demonstration.

3.1 Approved URDF and physics invariants (independent review requirements)

- Wheel inertia orientation is rpy = 0 0 0 with Iyy = 0.0004375 and Ixx = Izz = 0.0002545. Visual and collision geometry are rotated; the inertial frame is not rotated with the visuals.
- Rotating wheel TF is verified explicitly instead of relying on wheel visual symmetry.
- Automated URDF validation is mandatory before every description change. It must confirm: positive link mass, valid positive-definite inertia matrix, correct wheel joint axes, ground contact (wheels/caster touch the floor, no chassis intersection), and composite CoM within chassis bounds consistent with the recorded CoM offset. check_urdf (or equivalent) must pass cleanly.
- M2 requirements: record acceleration limits and pitch testing (chassis pitch under acceleration/deceleration and caster contact under pitch) as M2 acceptance requirements. Do not treat these as M1 deliverables.

### 3.2 Approved simulation wheel-collision approximation

The Gazebo-enabled model uses a parameterized simulation collision cylinder width
of `0.004 m` (`wheel_collision_width`) for both drive wheels. The visual cylinder
remains `0.035 m` (`wheel_width`) and the non-Gazebo URDF retains the original
`0.035 m` wheel collision. Simulation-only use is selected by `gazebo:=true`;
`gazebo:=false` preserves the validated M1 geometry.

A/B evidence is recorded in `docs/results/m2_ab_wheel_width_summary.csv` and
was reviewed in `ai_reviews/HYDROGEN_M2_INVESTIGATION.md`. In the tested 4 mm
variant, post-preconditioning 360° runs showed approximately `0.0027%` to
`0.0076%` yaw magnitude error and `1.08–1.32 mm` XY drift. Combined arcs stayed
within approximately `0.161%` yaw error and `0.81–2.90 mm` XY error. The 35 mm
variant showed larger tested regime shifts and combined-arc error.

The 4 mm collision approximation is a simulation correction, not a change to
visual geometry, wheel radius `0.050 m`, wheel separation `0.340 m`, wheel mass,
inertia, joint axes or the planned Nav2 footprint. Each 4 mm collision cylinder
ends `15.5 mm` inside each corresponding 35 mm visual wheel face.

The original M2.5 `10.294%` keyboard yaw event was not reproduced in fresh
controlled runs or in the 35 mm/4 mm A/B experiment. Its exact root cause remains
unconfirmed; the 4 mm result should therefore be treated as an empirical
simulation approximation rather than proof of the original contact-edge mechanism.

4. Target repository tree (planned, not generated yet)

amr_ws/
├── PROJECT_CONTEXT.md
├── PLAN.md
├── TASKS.md
├── README.md                         # run instructions, diagram, demo, metrics
├── LICENSE
├── .gitignore                        # build/, install/, log/, bags/, caches
├── docs/
│   ├── architecture.md
│   ├── test_protocol.md
│   ├── results.md
│   └── images/
├── src/
│   ├── amr_description/              # ament_cmake
│   │   ├── package.xml
│   │   ├── CMakeLists.txt
│   │   ├── urdf/
│   │   │   ├── amr.urdf.xacro
│   │   │   ├── materials.xacro
│   │   │   └── amr.gazebo.xacro      # added in M2/M3
│   │   ├── launch/display.launch.py
│   │   └── rviz/description.rviz
│   ├── amr_simulation/               # ament_cmake
│   │   ├── package.xml
│   │   ├── CMakeLists.txt
│   │   ├── worlds/warehouse.sdf
│   │   ├── config/bridge.yaml
│   │   └── launch/simulation.launch.py
│   ├── amr_navigation/               # ament_cmake
│   │   ├── package.xml
│   │   ├── CMakeLists.txt
│   │   ├── config/slam.yaml
│   │   ├── config/nav2.yaml
│   │   ├── maps/warehouse.yaml       # generated after mapping
│   │   ├── maps/warehouse.pgm
│   │   ├── launch/mapping.launch.py
│   │   ├── launch/localization.launch.py
│   │   ├── launch/navigation.launch.py
│   │   └── rviz/navigation.rviz
│   ├── amr_safety/                   # ament_cmake; original C++
│   │   ├── package.xml
│   │   ├── CMakeLists.txt
│   │   ├── include/amr_safety/guard_logic.hpp
│   │   ├── src/guard_logic.cpp
│   │   ├── src/velocity_guard.cpp
│   │   ├── config/guard.yaml
│   │   └── test/test_guard_logic.cpp
│   ├── amr_mission/                  # ament_python; original Python
│   │   ├── package.xml
│   │   ├── setup.py
│   │   ├── setup.cfg
│   │   ├── resource/amr_mission
│   │   ├── amr_mission/__init__.py
│   │   ├── amr_mission/mission_manager.py
│   │   ├── amr_mission/mission_logic.py
│   │   ├── config/waypoints.yaml
│   │   └── test/test_mission_logic.py
│   └── amr_bringup/                  # ament_cmake
│       ├── package.xml
│       ├── CMakeLists.txt
│       └── launch/bringup.launch.py  # release modes and composition
└── bags/                            # local only; selected metrics in docs/

Only create packages as required by the current milestone. Every CMake package must install its relevant launch/config/urdf/world/map/rviz resources in the package share directory. The Python package must install its resource marker, package.xml, waypoint YAML and console-script entry point. Avoid circular package dependencies; bringup depends on all component packages, never the reverse.

5. ROS graph and interface contracts

TF tree and authority

map                           [SLAM Toolbox OR AMCL; mutually exclusive]
└── odom                      [Gazebo DiffDrive via bridge: odom -> base_link]
    └── base_link             [robot_state_publisher: base -> robot links]
        ├── chassis_link
        ├── left_wheel_link   (joint-state driven)
        ├── right_wheel_link  (joint-state driven)
        ├── caster_link
        └── laser_link

Use a single base_link as the planar root. Chassis geometry is vertically offset; all sensor/joint origins must match the actual geometry. If wheel joints use opposite mirrored axis conventions, verify forward velocity and correct steering direction. During description-only mode, joint_state_publisher_gui provides joint states; in simulation, disable it and bridge real simulated joint states. Fixed transforms belong to /tf_static; moving transforms belong to /tf. Laser scan header.frame_id must match laser_link (set sensor frame or appropriate bridge frame override, verify actual Jazzy bridge capabilities); never hide a wrong transform by inventing an unrelated static TF.

Nodes

Node/function

Implementation

Publishes/serves

Consumes

robot_state_publisher

ROS standard

/robot_description, /tf, /tf_static

/joint_states, robot_description parameter

joint_state_publisher_gui

ROS standard, M1 only

/joint_states

robot description

Gazebo simulator (DiffDrive / JointStatePublisher / lidar)

Gazebo systems, not ROS nodes

Native Gazebo topics

Native velocity commands

ros_gz_bridge parameter_bridge

ROS standard

/clock, /scan, /odom, /tf, /joint_states

/cmd_vel

teleop_twist_keyboard

ROS standard

/cmd_vel (early tests) or /cmd_vel_requested (release manual)

keyboard

slam_toolbox

ROS standard, mapping mode

/map, map -> odom

/scan, TF

map_server

Nav2 lifecycle, localization mode

/map

map YAML

amcl

Nav2 lifecycle

/amcl_pose, map -> odom

/map, /scan, TF, /initialpose

planner_server

Nav2 lifecycle

global path via planning action

costmap, TF, goal

controller_server

Nav2 lifecycle

velocity commands via configured chain

path, local costmap, TF, /odom

behavior_server, bt_navigator, lifecycle managers

Nav2 standard

navigation and recovery actions, lifecycle state

costmaps, TF, goal

velocity_smoother (if enabled in Nav2 chain)

Nav2 standard

smoothed velocity

internal Nav2 commands, /odom if closed-loop

velocity_guard

Original C++ executable

/cmd_vel, /diagnostics

/cmd_vel_requested, /scan

mission_manager

Original Python executable

/mission/status, CSV results; action client

/navigate_to_pose action result/feedback, TF for metrics

rviz2

Standard visualization

/initialpose and interactive navigation requests

URDF, /tf, /scan, /map, costmaps, path

Topics and standard interfaces

ROS name

ROS interface

Intended direction / details

/robot_description

std_msgs/msg/String

state publisher -> visualization/spawn if supported; transient local

/joint_states

sensor_msgs/msg/JointState

M1 GUI OR M2 bridge -> state publisher

/tf

tf2_msgs/msg/TFMessage

state publisher, bridge, SLAM or AMCL (distinct children)

/tf_static

tf2_msgs/msg/TFMessage

state publisher -> consumers, transient local

/clock

rosgraph_msgs/msg/Clock

Gazebo -> all simulated time users

/scan

sensor_msgs/msg/LaserScan

Gazebo -> SLAM/AMCL/costmaps/guard; sensor-data QoS

/odom

nav_msgs/msg/Odometry

Gazebo -> Nav2; frame_id odom, child_frame_id base_link

/cmd_vel_requested

geometry_msgs/msg/Twist

final Nav2 pipeline OR manual command -> guard

/cmd_vel

geometry_msgs/msg/Twist

final guard output -> Gazebo bridge; early milestones temporarily bypass guard

/map

nav_msgs/msg/OccupancyGrid

SLAM OR map_server -> AMCL/Nav2/RViz; use transient-local compatible QoS when supported

/amcl_pose

geometry_msgs/msg/PoseWithCovarianceStamped

AMCL -> diagnostics / visualization

/initialpose

geometry_msgs/msg/PoseWithCovarianceStamped

RViz -> AMCL

/plan

nav_msgs/msg/Path

planner visualization, confirm actual installed plugin/topic

/global_costmap/costmap

nav_msgs/msg/OccupancyGrid

Nav2 -> RViz

/local_costmap/costmap

nav_msgs/msg/OccupancyGrid

Nav2 -> RViz

/diagnostics

diagnostic_msgs/msg/DiagnosticArray

guard -> debugging

/mission/status

std_msgs/msg/String

mission manager -> monitoring

/navigate_to_pose

nav2_msgs/action/NavigateToPose

Python client or RViz -> bt_navigator

/compute_path_to_pose

nav2_msgs/action/ComputePathToPose

Nav2 planner action; introspection if needed

/map_saver/save_map

nav2_msgs/srv/SaveMap

optional map_saver_server when launched; CLI alternative in PLAN.md

Node names and remapped Nav2 internal topics may differ with upstream launch composition. Verify actual endpoints via topic/node/action/lifecycle CLI; do not duplicate publishers to force a name. Using ROS actions instead of polling a goal topic is a central mission-manager design choice.

Planned bridge mapping (YAML, not implementation)

Gazebo source/destination (configured names)

Gazebo type

ROS name/type

Direction

/clock (or actual /world/warehouse/clock)

gz.msgs.Clock

/clock, rosgraph_msgs/msg/Clock

GZ_TO_ROS

/model/atlas/cmd_vel

gz.msgs.Twist

/cmd_vel, geometry_msgs/msg/Twist

ROS_TO_GZ

/model/atlas/odometry

gz.msgs.Odometry

/odom, nav_msgs/msg/Odometry

GZ_TO_ROS

/model/atlas/tf

gz.msgs.Pose_V

/tf, tf2_msgs/msg/TFMessage

GZ_TO_ROS

/model/atlas/scan

gz.msgs.LaserScan

/scan, sensor_msgs/msg/LaserScan

GZ_TO_ROS

actual joint-state topic, e.g. /world/warehouse/model/atlas/joint_state

gz.msgs.Model

/joint_states, sensor_msgs/msg/JointState

GZ_TO_ROS

Configure names on the Gazebo systems/sensor, and check gz topic -l before writing the bridge YAML. Gazebo scoped names can differ after URDF conversion; explicitly set the DiffDrive frame_id and child_frame_id, and bridge only its odometry TF. Do not bridge all world poses into ROS /tf.

6. Custom software

C++ velocity_guard (amr_safety)

rclcpp node, pure guard logic separated from ROS wrapper for gtest.

Subscribe to /cmd_vel_requested and /scan; publish /cmd_vel at around 20 Hz, plus diagnostics at a lower rate.

Clamp finite linear x and angular z to ±0.25 m/s and ±0.8 rad/s; force unused axes to zero.

Start stopped; reject malformed/non-finite requests, absent or stale scan (initial receive timeout 0.5 s) and stale commands (0.5 s). Use steady-clock elapsed time and fail closed with zero.

For MVP, stop on a valid obstacle return within a configurable approximately 0.34 m radial threshold from centered LiDAR in any direction; choose final value after clearance tests. Ignore out-of-range/NaN samples, accept positive infinity as no return only when sensor semantics support it; malformed/empty/all-invalid scans fail closed.

Include diagnostics reason, ages and min valid range. Avoid logging every tick.

Integrate as a terminal command gate in M7. Nav2's existing non-final topics remain distinct; remap its final output to /cmd_vel_requested. Manual teleop is disabled during autonomy. Do not activate a second command source or bypass the guard when it blocks.

If the guard dies entirely, it cannot publish a stop; demonstrate this limitation explicitly. Review simulator controller timeout behavior; do not claim independent actuator failsafe.

Python mission_manager (amr_mission)

rclpy action client to NavigateToPose; not a competing motion controller.

Load verified waypoint list (station_a, station_b, station_c) from YAML in map coordinates: x, y and yaw radians, converted to normalized quaternion.

State machine: IDLE -> WAIT_FOR_SERVER -> SEND_GOAL -> NAVIGATING -> ARRIVED -> next station -> COMPLETED. Terminal FAILED/CANCELED paths for rejected/aborted goals, user cancellation, server wait timeout, or goal timeout.

Use asynchronous action calls; prevent overlapping goals, wait for cancellation confirmation/result before any new goal. If cancel cannot be confirmed, halt mission and require operator intervention; never silently continue.

Start explicitly via a launch argument or executable; no automatic movement on bringup.

Initial targets: 15 s server discovery timeout, 120 s per-goal timeout, 1 retry only after confirmed terminal failure/cancel (default no retry until verified).

Publish readable status and append one CSV row per goal: run ID, waypoint, start/end, result, duration, retry count, estimated final position error, notes. Report simulated versus wall duration separately if collecting both.

Unit-test YAML parsing, quaternion conversion, state transitions, timeout/cancel behavior and outcome reporting. Integration-test actual action server.

7. Dependencies (package.xml)

Package

Build/test and runtime dependencies

amr_description

ament_cmake; xacro, robot_state_publisher, joint_state_publisher_gui, rviz2, launch, launch_ros, ament_index_python

amr_simulation

ament_cmake; amr_description, ros_gz_sim, ros_gz_bridge, robot_state_publisher, xacro, launch, launch_ros, ament_index_python

amr_navigation

ament_cmake; slam_toolbox, navigation2/nav2_bringup, nav2_map_server, nav2_amcl, rviz2, launch, launch_ros, ament_index_python; specific Nav2 server packages if directly launched

amr_safety

ament_cmake, rclcpp, geometry_msgs, sensor_msgs, diagnostic_msgs; ament_cmake_gtest (test)

amr_mission

ament_python, rclpy, nav2_msgs, geometry_msgs, action_msgs, std_msgs, tf2_ros, ament_index_python, python3-yaml; python3-pytest (test)

amr_bringup

ament_cmake; amr_description, amr_simulation, amr_navigation, amr_safety, amr_mission, teleop_twist_keyboard, rviz2, launch, launch_ros, ament_index_python

Declare dependencies as actually used; use rosdep and installed Jazzy packages to resolve names. Do not require custom messages. Use C++17 and standard Python tooling.

8. Definition of done (release targets)

Clean launch of mapping and navigation modes without manual topic republishing or duplicate TF.

Maps saved and reloaded; correct localization visible in RViz.

Three-station autonomous mission completed; map/odom/base/laser transforms valid during motion.

Benchmark at least 10 repeatable episodes (start pose, goal and obstacle configuration documented); target >= 8 successful episodes, no observed collisions, goal position error <= 0.25 m estimated from localization, and record failures honestly. For independent accuracy, compare to Gazebo ground-truth position separately with documented map/world alignment; do not feed ground truth to navigation.

Velocity gate stops command within 0.6 s of timeout condition under normal scheduling; report measured latency, not a real-time bound. Test normal, blocked, stale command, stale sensor, malformed input and restart behavior.

Publish only measured outcomes. Include screenshots, rosbag or trimmed CLI evidence, benchmark CSV, diagram, installation/run instructions, and test results.

WSL2 performance target: usable Gazebo/RViz operation with headless/server-only alternative, no sustained out-of-memory kills. Record real-time factor and peak process memory instead of asserting hardware-independent performance.

9. Engineering workflow rules

Read this context plus PLAN.md and TASKS.md before each implementation session.

Work only on the next unblocked task; make a small, reviewable change and run its acceptance checks.

Never implement later milestones to fix an earlier merge or runtime problem. Never claim a passing test without evidence.

Require explicit approval before changing core geometry, interfaces, simulator, ROS distribution, or scope.

Avoid overwriting unrelated existing ROS work. Source system and intended overlay only.

Commit each verified milestone with meaningful Git message; update TASKS.md status, test evidence and blockers.

Keep raw large bags/build outputs out of Git; commit map files and small reproducible configuration/evidence.

Keep no credentials in source and do not add unnecessary dependencies.

10. Official technical references

Gazebo ROS compatibility: https://gazebosim.org/docs/harmonic/ros_installation/

Gazebo Harmonic DiffDrive: https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html

Jazzy Nav2 setup guide: https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/gazebo/

Jazzy Nav2 quickstart: https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/

Nav2 TF and state estimation: https://docs.nav2.org/jazzy/getting_started/navigation_concepts/state_estimation/

Nav2 SLAM tutorial: https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/

Nav2 Jazzy velocity smoother: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_velocity_smoother/