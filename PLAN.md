PLAN.md — Atlas AMR

Status: Planning only. Commands below are for future use by the developer, not commands already executed. See PROJECT_CONTEXT.md for interface contracts, package structure and out-of-scope exclusions. No implementation is included.

Project roadmap

Suggested pace: 5–7 weeks part-time (approximately 45–65 focused hours). Advance by acceptance tests, not calendar dates. Use one milestone branch/commit at a time.

Milestone

Deliverable

Approx. hours

Dependency

M0

Environment and new workspace baseline

2–3

—

M1

Minimal robot description, ROS package, RViz and TF

4–6

M0

M2

Spawn robot, physics, differential drive, odom, joint states

6–8

M1

M3

LiDAR and repeatable warehouse world

4–6

M2

M4

SLAM Toolbox mapping and saved map

4–6

M3

M5

Offline map loading and AMCL localization

3–4

M4

M6

Nav2 single-goal navigation and costmaps

6–8

M5

M7

Original C++ velocity guard

6–8

M6

M8

Original Python mission manager

6–8

M7

M9

Integration, benchmark and portfolio

4–8

M8

M0 — Development baseline

Prepare a clean Jazzy environment on Ubuntu 24.04 (WSL2). Existing installations need not be reinstalled. Do not alter a working existing ROS workspace.

Future commands:

lsb_release -ds
source /opt/ros/jazzy/setup.bash
echo "$ROS_DISTRO"
ros2 doctor --report
free -h
nproc
df -h "$HOME"
gz sim --help

If required, install missing packages after Ubuntu/Jazzy apt repository setup:

sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions python3-rosdep python3-pytest \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 \
  ros-jazzy-urdf ros-jazzy-tf2-tools ros-jazzy-ros-gz \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-ament-cmake-gtest
# Only if rosdep has never been initialized:
# sudo rosdep init
rosdep update

For a missing package, confirm its Jazzy Debian package exists before changing dependencies. Useful checks: ros2 pkg prefix ros_gz_bridge, ros2 pkg prefix slam_toolbox, ros2 pkg prefix nav2_bringup, ros2 pkg prefix rviz2.

Create the new workspace only after approval to begin implementation:

mkdir -p ~/amr_ws/src
cd ~/amr_ws
git init
# Copy the three planning documents here and create .gitignore.

WSL2: place the workspace in the Linux filesystem (not /mnt/c). Start with 1–2 build workers, 360-sample 10 Hz LiDAR, primitive meshes, no camera. Use Gazebo GUI to debug, then launch server-only with the GUI-disabled launch argument planned below. WSLg/graphics behavior varies; if rendering is slow, monitor host/WSL memory and CPU with free -h, top and gz stats if available, lower sensor resolution or rendering workload. Test a simple scene before adding Nav2. Keep Windows applications closed when needed. Do not change .wslconfig or graphics drivers by default.

Acceptance: ROS_DISTRO is jazzy, OS is Noble (24.04), ROS and required packages resolve, a basic Gazebo scene and RViz2 can open or headless Gazebo is usable; no unintended overlay; clean Git workspace. Record environment and any limitations.

M1 — Minimal robot description

Create only amr_description; ament_cmake with URDF/Xacro and resource installation. Start with base_link, primitive chassis, 2 continuous wheel joints, fixed caster and laser mount. Correct links, joint origins/axis, dimensions, mass/inertia and collision geometry. The description launch starts robot_state_publisher, joint_state_publisher_gui, RViz2 (optional gui true); fixed frame base_link. Do not add Gazebo plugins, SLAM or Nav2 yet.

Future package creation/build:

cd ~/amr_ws/src
ros2 pkg create amr_description --build-type ament_cmake --license Apache-2.0
# Next: create and install only the M1 URDF/Xacro, launch and RViz files.
cd ~/amr_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select amr_description --parallel-workers 2
source install/setup.bash
ros2 pkg prefix amr_description
xacro src/amr_description/urdf/amr.urdf.xacro > /tmp/atlas.urdf
check_urdf /tmp/atlas.urdf
ros2 launch amr_description display.launch.py

If check_urdf is absent, install the appropriate Ubuntu urdfdom tools (e.g. liburdfdom-tools after apt verification). In another terminal (source system and overlay first):

ros2 node list
ros2 topic list -t
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link laser_link
ros2 run tf2_tools view_frames

Open RViz RobotModel and TF, move wheel sliders, visually inspect the robot.

Acceptance: URDF expands and parses; one robot model with correct orientation, wheels and laser mount; wheel joint state changes visible; no missing-transform errors; laser frame transform correct; no simulator/nav packages created. Save RViz image and TF diagram; commit M1.

M2 — Physics, driving and odometry

Create amr_simulation and add Gazebo-specific robot Xacro include. Use a simple SDF world first. Enable Gazebo DiffDrive (correct left/right wheel joint names, wheel radius/separation, matching frame IDs), joint-state publication and required world systems. Add physical collision/inertia and stable support. Spawn converted description with a unique model name atlas; avoid competing robot_state_publisher and GUI joints. Configure one-way bridge for /clock, /odom, /tf, /joint_states and /cmd_vel. Launch with planned gui:=true|false, default true, ROS sim time.

cd ~/amr_ws
colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2
source install/setup.bash
ros2 launch amr_simulation simulation.launch.py gui:=true
# Separate terminals:
gz topic -l
ros2 topic info /cmd_vel -v
ros2 topic echo /clock --once
ros2 topic echo /odom --once
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo odom base_link
ros2 run teleop_twist_keyboard teleop_twist_keyboard

Controlled test only in an empty area, teleop stopped first (Ctrl+C the repeating publisher, then send zero):

ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}, angular: {z: 0.0}}'
# Stop the previous publisher with Ctrl+C.
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'

Repeat at angular.z 0.5, linear.x 0 to verify rotation. Use /odom and Gazebo pose for motion direction checks. No other source should publish movement commands simultaneously. Do not assume DiffDrive stops immediately when commands cease; explicitly send zero in early tests.

Acceptance: robot spawns without intersection or falling through floor, moves forward and turns correctly, stops on explicit zero, odometry and wheel transforms update, clock progresses while running; no duplicated odom->base_link or joint-state publishers. Save test readings/video. Do not proceed if physics or TF is faulty.

M3 — LiDAR and warehouse

Add a centered planar LiDAR to URDF/Gazebo; enable the correct sensor system in SDF (GPU lidar may need offscreen rendering in headless mode). Add /scan bridge and confirm laser_link header. Create approximately 8 × 6 m warehouse with primitive walls, shelves, corridors and accessible station areas. Avoid thin diagonal walls and clutter that complicate the first SLAM run. Add navigation RViz config later; can add LaserScan display manually today.

cd ~/amr_ws
colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2
source install/setup.bash
ros2 launch amr_simulation simulation.launch.py gui:=false
# Separate terminals
gz topic -l
ros2 topic info /scan -v
ros2 topic echo /scan --once --qos-reliability best_effort
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo base_link laser_link
rviz2 --ros-args -p use_sim_time:=true

Set RViz fixed frame odom; display RobotModel, TF, LaserScan, Odometry. Match LaserScan reliability to the publisher (often best effort). When testing sensor rates, note whether wall time or simulation time is being measured; slow real-time factor affects wall-clock rate.

Acceptance: scans visibly match walls and shelves, valid frame/timestamps and usable update rate (target 10 Hz simulated), 360° coverage, TF available during motion, no sensor/graphics crashes in the supported run mode.

M4 — Mapping with SLAM Toolbox

Create amr_navigation. Configure async online SLAM Toolbox: scan_topic /scan, map_frame map, odom_frame odom, base_frame base_link, map resolution 0.05, use_sim_time true. Use installed Jazzy parameter defaults as a starting template; verify keys. mapping.launch.py starts SLAM Toolbox only (not Gazebo, AMCL or map server). Drive manually around perimeter and internal shelves; revisit starting region (loop). Drive slowly and avoid collisions.

cd ~/amr_ws
colcon build --symlink-install --packages-up-to amr_navigation --parallel-workers 2
source install/setup.bash
# T1
ros2 launch amr_simulation simulation.launch.py gui:=false
# T2
ros2 launch amr_navigation mapping.launch.py
# T3
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# T4
rviz2 --ros-args -p use_sim_time:=true
# T5 diagnostics
ros2 topic info /map -v
ros2 topic echo /map --once --field info
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_tools view_frames

In RViz use map as fixed frame; Map display, TF, LaserScan, RobotModel. If /map echo misses late data, set transient_local durability to match the map publisher. Save after map stabilizes (package maps directory already created):

mkdir -p ~/amr_ws/src/amr_navigation/maps
ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/src/amr_navigation/maps/warehouse --ros-args -p use_sim_time:=true
ls -lh ~/amr_ws/src/amr_navigation/maps/

Check warehouse.yaml image reference, resolution and origin; verify PGM content visually. Optional: save serialized SLAM pose graph for continuing mapping, not required for AMCL.

Acceptance: map contains perimeter, shelf obstacles, traversable free space, no severe duplicate walls; map->odom->base_link->laser_link resolves; map YAML/image are saved together and reproducible. Record map image and route.

M5 — Static map and localization

Stop mapping process before starting localization. Create localization.launch.py around installed Nav2 localization launch, parameters use_sim_time, base_frame_id base_link, odom_frame_id odom, global_frame_id map, scan_topic scan. Use map_server, AMCL, localization lifecycle manager. Keep simulation running or restart consistently. Add installed map path by package share; rebuild after map creation.

cd ~/amr_ws
colcon build --symlink-install --packages-up-to amr_navigation --parallel-workers 2
source install/setup.bash
# T1
ros2 launch amr_simulation simulation.launch.py gui:=false
# T2
ros2 launch amr_navigation localization.launch.py
# T3
rviz2 --ros-args -p use_sim_time:=true
# After setting 2D Pose Estimate in RViz:
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 topic echo /amcl_pose --once
ros2 run tf2_ros tf2_echo map base_link
ros2 topic info /map -v

Set initial pose in RViz 2D Pose Estimate near actual spawn/heading. Teleop a little if needed for particle convergence. Check scans and static map alignment. Do not run SLAM Toolbox concurrently or fake map->odom identity.

Acceptance: map loads from disk, lifecycle nodes active, AMCL produces reasonable pose/covariance, laser alignment improves, map->odom has one authority. Restart localization twice and repeat pose initialization.

M6 — Autonomous single-goal Nav2

Add navigation.launch.py that includes Jazzy nav2_bringup navigation launch or explicitly launches its required servers. Do not start a second localization lifecycle manager. Base initial params on the installed Jazzy configuration; copy only necessary settings, then customize. Use NavFn planner (e.g. A* if selected), DWB differential-drive controller, obstacle+inflation layers, global static layer, rolling local costmap, scan source /scan, footprint from measured collision envelope, global map frame and local odom frame. Use linear and angular limits in context, goal tolerances ~0.20 m and ~0.25 rad as first tuning values. Keep Twist unstamped throughout. Use the default smoother/collision-monitor arrangement only if configured and verified; no competing final publishers.

cd ~/amr_ws
colcon build --symlink-install --packages-up-to amr_navigation --parallel-workers 2
source install/setup.bash
# T1
ros2 launch amr_simulation simulation.launch.py gui:=false
# T2
ros2 launch amr_navigation localization.launch.py
# T3
ros2 launch amr_navigation navigation.launch.py
# T4
rviz2 --ros-args -p use_sim_time:=true
# Initialize AMCL pose in RViz first. Then:
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 action list -t
ros2 action info /navigate_to_pose
ros2 topic info /cmd_vel -v
ros2 topic info /global_costmap/costmap -v
ros2 topic info /local_costmap/costmap -v

Use RViz Nav2 Goal tool, or send a CLI goal only after confirming its coordinates are free in your saved map. Example placeholders (replace X/Y with numeric, reachable map coordinates):

ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: X, y: Y, z: 0.0}, orientation: {w: 1.0}}}}" --feedback

Test goals down a corridor, around a shelf, with a safely placed new obstruction and with a blocked goal. Do not run teleop at the same time. Observe path, costmap, replanning/recovery and goal result. Moving obstacles are optional; first prove static obstruction avoidance.

Acceptance: 3 reachable single goals return SUCCEEDED, robot obeys velocity bounds, no observed collision, obstacle appears in local costmap and robot avoids/stops appropriately; blocked goal terminates/reports failure without collision (no promise every layout permits replanning). Record observed goal errors. Retest M4/M5 interfaces after changes.

M7 — C++ velocity guard (original contribution)

Create amr_safety (ament_cmake), pure logic + rclcpp executable velocity_guard. Implement context contract: finite command validation, clamping, scan obstacle guard, steady-clock stale command/scan watchdogs, diagnostic reason. Parameterize thresholds. Use gtest first for pure logic; then run independent ROS integration with simulator disconnected.

Define final ROS route:

Early M2–M6: teleop OR Nav2 final output -> /cmd_vel -> bridge.

Release manual: teleop remap -> /cmd_vel_requested -> velocity_guard -> /cmd_vel -> bridge.

Release autonomous: Nav2 final output -> /cmd_vel_requested -> velocity_guard -> /cmd_vel -> bridge.

Inspect Jazzy installed Nav2 launch files for internal controller/smoother/collision-monitor remappings. Remap only the final external output, maintain internal links, and ensure any external consumer that checks actual velocity sees /odom where required. If include launch cannot safely apply remap, use a small explicit project-owned launch of the required upstream nodes with equivalent parameters/lifecycle management. Never edit installed ROS files. Keep mapping manual and navigation autonomous exclusive. Update navigation configuration and test it again.

cd ~/amr_ws/src
ros2 pkg create amr_safety --build-type ament_cmake --license Apache-2.0 \
  --dependencies rclcpp geometry_msgs sensor_msgs diagnostic_msgs
# Future implementation goes here.
cd ~/amr_ws
colcon build --symlink-install --packages-select amr_safety --parallel-workers 2
source install/setup.bash
colcon test --packages-select amr_safety --event-handlers console_direct+
colcon test-result --verbose
ros2 run amr_safety velocity_guard

Run isolated tests before attachment to the simulator. In separate terminals use ros2 topic echo /cmd_vel, ros2 topic echo /diagnostics. For a timeout/no-scan test publish a request with no sensor (expect zeros); for allowed motion, ensure a fresh clear scan via a dedicated test fixture or simulation (never simultaneously publish synthetic and real scan on /scan).

ros2 topic pub -r 10 /cmd_vel_requested geometry_msgs/msg/Twist '{linear: {x: 1.0}, angular: {z: 2.0}}'
# Observe clamping only with fresh clear /scan; otherwise zero.
# Ctrl+C the request publisher; observe watchdog zero.
ros2 topic info /cmd_vel -v
ros2 topic info /cmd_vel_requested -v

Add launch/start conditions in M9 bringup; during M7 use explicit mode and remappings. For scan stale, stop the scan publisher/bridge in a controlled isolated test or use fixture; do not assume stopping all simulator time reliably triggers a steady-time watchdog output.

Acceptance: unit cases pass (normal, limits, obstacle, stale, invalid, startup); final command has precisely one publisher (guard). Guard produces zero for blockage/stale data and recovers on fresh valid inputs per policy. Measure command-output latency without claiming physical stopping distance; rerun 3-goal Nav2 test with guard in the loop. Document that guard process failure is not independently safeguarded.

M8 — Python waypoint mission

Create amr_mission (ament_python) and a mission_manager console executable. Use a YAML of three verified stations, rclpy NavigateToPose action client, explicit state machine, feedback, goal timeout and confirmed cancellation handling, terminal success/failure, CSV summary. Choose station poses after map creation; visual verification of free space is mandatory. Do not hardcode guessed map coordinates or implement another planner.

cd ~/amr_ws/src
ros2 pkg create amr_mission --build-type ament_python --license Apache-2.0 \
  --dependencies rclpy nav2_msgs geometry_msgs action_msgs std_msgs tf2_ros
# Future implementation, setup.py entry_point, config install, tests.
cd ~/amr_ws
colcon build --symlink-install --packages-select amr_mission --parallel-workers 2
source install/setup.bash
colcon test --packages-select amr_mission --event-handlers console_direct+
colcon test-result --verbose
ros2 run amr_mission mission_manager --ros-args -p use_sim_time:=true
# In separate terminals
ros2 topic echo /mission/status
ros2 action info /navigate_to_pose

Before launching mission, simulation + localization + navigation + guard must be running, map localized, and no manual teleop. The executable will explicitly start a mission when invoked, and load installed YAML or accept a path parameter. Test server unavailable, rejected/blocked goal, timeout followed by confirmed cancellation, and success. If cancellation fails or server disconnects, do not continue sending goals; operator must stop the simulation if needed.

Acceptance: three stations visited sequentially with action feedback and one terminal outcome per waypoint; no overlapping goals; timeout and cancellation are handled; result CSV includes real values and failure reasons. Goal execution remains Nav2's responsibility.

M9 — Bringup, reproducibility and evidence

Create amr_bringup. Define one top-level launch bringup.launch.py with mode:=description|mapping|navigation|mission, gui:=true|false and rviz:=true|false. Modes:

description: RSP + GUI joints + RViz, no sim time.

mapping: simulator, guard, SLAM, optional RViz; manually start teleop remapped to /cmd_vel_requested.

navigation: simulator, guard, map_server, AMCL, Nav2; no teleop/automatic goal.

mission: same as navigation, plus mission executable only after explicit user start (use explicit start_mission:=true only after localization confirmed; otherwise run the mission separately). Avoid automatic start before pose initialization; prefer separate explicit mission executable even in mission mode.

Delay or gate lifecycle/motion sequencing by actual readiness (services, actions, valid TF, map and initialized pose), not solely fixed sleeps. Ensure inactive action/invalid pose cannot trigger mission movement. All simulation mode nodes consume sim time.

cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
ros2 launch amr_bringup bringup.launch.py mode:=mapping gui:=false rviz:=true
# Separate terminal, mapping only:
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_requested
# Stop completely and restart:
ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=false rviz:=true
# Initialize pose then start explicit mission:
ros2 run amr_mission mission_manager --ros-args -p use_sim_time:=true

Diagnostic toolkit:

ros2 node list
ros2 topic list -t
ros2 topic info /cmd_vel -v
ros2 topic info /scan -v
ros2 run tf2_tools view_frames
ros2 action list -t
ros2 param get /bt_navigator use_sim_time
ros2 bag record -o bags/run_01 /scan /odom /tf /tf_static /cmd_vel /cmd_vel_requested /amcl_pose /mission/status /diagnostics /clock

Record a short selected run only; avoid huge bags and avoid committing them. Record QoS issues if rosbag missing data; check metadata/playback in an isolated environment (no live controller graph). Capture Git commit hash, Ubuntu/ROS/Gazebo versions, world/map configs, station coordinates, launch command.

Benchmark protocol

Run >=10 labeled repeatable episodes (same world and map; fixed start/goal set; documented obstacle placement). Include e.g. three clear corridor/around-shelf goals repeated twice (6), two detour scenarios (2), two three-station missions (2). Keep deliberate impossible-goal/stale-sensor tests separate from nominal success-rate denominator, but report them. Define episode successful only if all requested goals finish successfully within timeout and no observed collision. Record reset procedure and AMCL initialization each time. Record observed minimum clearance if independently measured; don't equate LiDAR minimum to collision status. Inspect Gazebo collision/geometry or contact evidence if available.

CSV columns: run_id, scenario, git_commit, start_pose, goals, obstacle_setup, success, simulated_duration_s, wall_duration_s, estimated_goal_error_m, observed_collision, min_clearance_if_measured, retries, notes. If using localized pose error, label it estimated; use independent Gazebo pose and map/world alignment for true error.

Report:

success rate = successful episodes / total nominal episodes × 100%

median/mean elapsed time, estimated position error (per reached goal), observed collisions

guard stop latency for stale command/scan and close obstacle, with timestamps

WSL real-time factor and memory observations; if low, rerun with GUI off and describe constraints.

Targets (not results): >=80% nominal success, zero observed collisions in benchmark, estimated final XY error <=0.25 m, guard stops as specified, clean build/test. If not reached, report actual result and unresolved failure; don't fabricate metrics.

Portfolio evidence

README: problem, architecture/TF graph, software roles, setup command, mapping/localization/nav run modes, screenshot, tests, benchmark table, demo video link, tradeoffs and limitations. Record 60–90 s demo: URDF and TF -> Gazebo teleop/scan -> map creation -> restart AMCL -> RViz goal/obstacle -> three-station mission/status -> guard diagnostic/test output. Include original C++/Python code design explanation.

Resume bullets (replace brackets only with verified results):

Developed a ROS 2 Jazzy differential-drive AMR in Gazebo Harmonic, integrating 2D LiDAR, TF2, SLAM Toolbox, AMCL and Nav2 for indoor autonomous navigation.

Implemented a C++ velocity guard with watchdogs and obstacle-stop diagnostics and a Python waypoint mission manager using ROS 2 action clients and explicit failure handling.

Evaluated robot navigation across [N] reproducible simulation episodes, obtaining [measured success rate], [actual estimated final pose error] and [observed collision count], with automated tests and documented WSL2 deployment.

Acceptance: fresh overlay build and test pass; mapping and localization modes work independently; single and multi-goal missions reproducible; final cmd_vel owner verified; benchmark and failure cases documented; GitHub-ready repo with no unverified claims.

Stop rule

If a milestone fails, create a short issue with exact command, observed output, hypothesis, and smallest next diagnostic. Do not continue to the next milestone until current acceptance criteria pass or a documented waiver is approved.