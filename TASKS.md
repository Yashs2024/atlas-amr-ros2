TASKS.md — Atlas AMR

M0 through M8 are complete. M8.G passed and was pushed to `origin/main`. M9.1–M9.3 are committed through `141bbd8`. M9.4 evidence is collected. Graceful teardown remains open.

Authoritative design: PROJECT_CONTEXT.md (sections 2.1, 3.1); review notes: ai_reviews/GEMINI_M1_DESIGN.md, ai_reviews/CLAUDE_M1_REVIEW.md, ai_reviews/CLAUDE_M2_REVIEW.md and ai_reviews/HYDROGEN_M2_INVESTIGATION.md; detailed commands and gates: PLAN.md.

Task workflow

Every checkbox is initially unchecked. Task statuses: TODO, IN_PROGRESS, BLOCKED, DONE. Pick only the first unblocked task in the current milestone. Before starting: state the objective, files to change, expected outcome and tests. After completing: paste relevant test evidence in the log, mark DONE only with passing acceptance evidence, commit or explain why not. On failure, stop; do not skip ahead or modify unrelated packages.

M0 — Environment (gate: Jazzy and Gazebo known working)

M0.1 Verify OS, ROS and WSL resources — run environment checks in PLAN.md; log Ubuntu version, ROS_DISTRO, RAM, CPU, disk, existing overlays. Acceptance: Noble 24.04 + Jazzy; no unintended workspace overlay.

M0.2 Verify/install missing dependencies — check package prefixes, resolve rosdep, verify Gazebo Harmonic and RViz availability. Acceptance: packages resolve and small scene / GUI or headless route works.

M0.3 Initialize separate workspace and Git — create ~/amr_ws/src, place three planning files, .gitignore, initial README stub, license after review. Acceptance: no modifications to existing ~/ros2_ws; clean intended workspace.

M0.G Gate M0 — collect environment log; confirm setup reproducible; commit baseline.

M1 — Minimal robot description (gate: valid URDF/TF)

M1.1 Scaffold amr_description only — create ament_cmake package.xml and CMakeLists.txt; build and source package. Acceptance: ros2 pkg prefix amr_description resolves.

M1.2 Minimal Xacro geometry — base_link, chassis, left/right wheel links and joints, fixed caster and laser_link; no external meshes. Acceptance: xacro expansion + check_urdf returns valid tree.

M1.3 Physical geometry parameters — masses/inertia, collision origins, wheel radius/separation consistent with context, joint axis verified. Acceptance: visual vs collision geometry review, wheel centers/ground clearance correct.

M1.4 Display launch and RViz config — RSP, joint_state_publisher_gui, RViz fixed frame base_link, installed resources. Acceptance: ros2 launch opens model and sliders.

M1.5 TF and joint tests — check /joint_states, base_link->laser_link, view_frames; inspect wheel motion. Acceptance: no missing frames/incorrect rotations.

M1.G Gate M1 — save screenshot and TF graph, record commands and observed outputs; commit.

M2 — Simulated drive (gate: stable motion and odometry)

M2.1 Scaffold amr_simulation — ament_cmake package and dependencies; simple world SDF, required world systems. Acceptance: world launches alone.

M2.2 Gazebo robot extensions and spawn — physical support, DiffDrive systems and joint-state publishing. Acceptance: robot spawns upright with wheels on floor and no unintended bouncing.

M2.3 Bridge clock/commands/odom/TF/joints — inspect gz topic -l and actual message names before bridge YAML. Acceptance: ROS types/directions/frames match context.

M2.4 Simulation launch — start Gazebo, spawn, bridge, one RSP with use_sim_time true; GUI optional. Acceptance: launch is repeatable and topic graph has no duplicate TF or joint publishers.

M2.5 Teleoperation and explicit stop — test forward, rotate, stop; verify /odom and wheel direction. Acceptance: motions correct; zero command stops robot.

M2.G Gate M2 — record topic snapshot and controlled motion video; commit.

M3 — Perception and world (gate: scan alignment)

M3.1 Add LiDAR sensor — 360 samples/360°/10 Hz, proper world Sensors system and pose. Acceptance: native Gazebo scan exists and updates.

M3.2 Bridge LaserScan — match header.frame_id to laser_link, clock and sensor QoS. Acceptance: topic info and echo confirm message, ranges, timestamps and frame.

M3.3 Warehouse SDF — walls, shelf rows, free corridors, stations, stable spawn and primitive geometry. Acceptance: robot can manually traverse planned routes.

M3.4 Visual sensor validation — RViz displays RobotModel, LaserScan, Odometry, TF; drive and compare scan to visible obstacles. Acceptance: correct alignment; no stale transform warnings.

M3.G Gate M3 — record scan rate and headless/GUI behavior; commit.

M4 — SLAM (gate: usable saved map)

M4.1 Scaffold amr_navigation — runtime dependencies and installed config/launch/maps/rviz resources. Acceptance: package builds.

M4.2 SLAM YAML and mapping launch — base_link/odom/map, scan_topic, sim time, async mode. Acceptance: map updates while robot moves.

M4.3 Map full warehouse — teleoperate slowly around perimeter and shelf corridors; revisit initial area. Acceptance: enough mapped free space for intended stations, no severe duplicated walls.

M4.4 Save occupancy grid — map_saver_cli; inspect YAML/PGM resolution, origin and relative image path. Acceptance: both map artifacts exist, loadable and committed.

M4.G Gate M4 — review TF chain, map screenshot, recorded mapping route; commit.

M5 — Localization (gate: AMCL in saved map)

M5.1 Localize launch — configure map_server, AMCL, localization manager with use_sim_time; mapping stopped. Acceptance: map loaded and both lifecycle nodes active.

M5.2 Initial pose and alignment — RViz 2D Pose Estimate, observe /amcl_pose and scan. Acceptance: map->odom->base_link valid; laser matches map.

M5.3 Restart and reinitialize twice — check no simultaneous SLAM, no duplicate map publishers, map path installed. Acceptance: reproducible localization without fake static map->odom.

M5.G Gate M5 — save screenshots and topic/lifecycle evidence; commit.

M6 — Nav2 navigation (gate: three successful goals)

M6.1 DONE — Nav2 parameter baseline — copy/review installed Jazzy template, configure footprint, speed limits, frames, scan, costmap layers, planner/controller. Acceptance: supported keys/plugins, matching Twist type, no duplicate command authority.

M6.2 DONE — Navigation launch — planner/controller/BT/behavior and required lifecycle support, integrate existing localization only. Acceptance: nodes active, /navigate_to_pose available.

M6.3 DONE — Global/local costmap and path validation — RViz map, footprints, paths, obstacles. Acceptance: costmap visible, valid free-space path.

M6.4 DONE — Three single-goal tests — free corridor, turn, around shelf; use confirmed goal coordinates. Acceptance: all three return SUCCEEDED, no observed collision.

M6.5 DONE — Obstruction and blocked goal — add stationary obstacle safely, observe response and terminal failure behavior when path impossible. Acceptance: no observed collision; no false success.

M6.G DONE — Gate M6 — record results and tuning changes; commit.

M7 — Original C++ velocity guard (gate: unit tests and one final command owner)

M7.1 Scaffold amr_safety — package manifest, C++17, gtest deps; compile skeleton after implementation starts. Acceptance: build succeeds.

M7.2 Pure guard logic — finite input checks, clamp, radial obstacle threshold, invalid scan handling and freshness decisions. Acceptance: gtests for valid command, limit, obstacle, NaN/empty scan, +Inf semantics, stale data and startup zero.

M7.3 rclcpp adapter — subscriptions, timer, steady watchdog, /cmd_vel output, /diagnostics and YAML. Acceptance: isolated ROS graph publishes zero until valid fresh inputs.

M7.4 Isolated integration tests — clear/blocked/invalid scan fixture plus command source; no robot attached. Acceptance: observed clamp and watchdog outputs, measured timing recorded.

M7.5 Insert terminal gate — change Nav2 final-output routing to /cmd_vel_requested; manual teleop only mapping/explicit tests. Acceptance: guard is only final /cmd_vel publisher; inspect /cmd_vel_requested and upstream links.

M7.6 Integrated navigation retest — repeat M6 three-goal test and blockage/timeout test in controlled sim. Acceptance: navigation works with gate; no collisions observed or bypasses; document guard-process-death limitations.

M7.G Gate M7 — unit-test report, ROS topic evidence, timing results; commit.

M8 — Original Python mission manager (gate: reliable three-station run)

M8.1 Scaffold amr_mission — ament_python package, console entry point, test and config installation. Acceptance: executable resolves after build.

M8.2 Waypoint YAML and validation — choose 3 measured reachable station poses; use map frame and yaw radians. Acceptance: invalid config rejected; positions verified in actual map.

M8.3 Pure mission logic + tests — finite checks, yaw quaternion, state machine, terminal states, timing. Acceptance: pytest for invalid YAML, transitions and failure cases.

M8.4 rclpy NavigateToPose action client — async server discovery, sequential goals, feedback, terminal statuses. Acceptance: one goal at a time and clear success/failure.

M8.5 Timeout/cancel/report — confirm terminal cancellation before next goal, limit retries, handle unavailable server. Add /mission/status and CSV. Acceptance: failure stops mission; CSV records actual terminal result and duration.

M8.6 Run 3-station mission — after AMCL initialized, no concurrent teleop. Acceptance: sequential successful mission with measured time and estimated final error for reached goals.

M8.G Gate M8 — record video, pytest output and sample CSV; commit.

M9 — Release (gate: reproducibility and portfolio)

M9.1 Scaffold amr_bringup — mode arguments, include component launch files correctly, GUI options; no duplication. Acceptance: description/mapping/navigation modes run independently.

M9.2 Mode/readiness validation — mapping/navigation exclusive, one /cmd_vel source, correct sim time; mission starts only on explicit request with localization ready. Acceptance: shutdown/restart twice without leftover nodes or unwanted motion.

M9.3 Clean build and automated tests — verify in fresh terminal/overlay, rosdep, colcon build/test/test-result; check warnings/failure. Acceptance: actual test results documented.

M9.4 Run benchmark — >=10 nominal labeled episodes; record success, errors, time and observed collision; separately record deliberate failure checks and guard latency. Acceptance: complete honest benchmark, compare against targets; do not claim unmet targets.

M9.5 WSL performance review — record GUI/headless settings, real-time factor and memory observations. Acceptance: usable run mode documented; limitations clearly stated.

M9.6 README and architecture docs — topic diagram, TF, packages, dependencies, launch instructions, test protocol/results, screenshots. Acceptance: another developer can follow documented run steps.

M9.7 Demo, GitHub and resume — create brief demonstration recording, small representative CSV, map, screenshots, commit history; no large bags or credentials. Acceptance: resume bullets describe actual results only.

M9.G Release gate — review definition of done; tag release (proposed v1.0.0) only if accepted, else document unresolved issues.

Evidence log (fill as tasks complete)

Date

Task ID

Status

Commands/test evidence

Commit

Blocker/next action

—

M0.1

DONE

2026-12-27 — source /opt/ros/jazzy/setup.bash; lsb_release -ds; echo $ROS_DISTRO; free -h; nproc; df -h /home; ros2 pkg prefix ros_gz_bridge slam_toolbox nav2_bringup rviz2 robot_state_publisher xacro; gz sim --help; which check_urdf xacro

Ubuntu 24.04.4 LTS (Noble); ROS_DISTRO=jazzy; Mem 7.4GiB total / 4.5GiB free; 12 CPUs; /dev/sdd 1007G, 925G avail; ros_gz_bridge, slam_toolbox, nav2_bringup, rviz2, robot_state_publisher, xacro all resolve to /opt/ros/jazzy; gz available; check_urdf and xacro binaries present. ROS_DISTRO empty before sourcing — no unintended overlay. Acceptance met: Noble 24.04 + Jazzy, no unintended workspace overlay.

Commit: baseline commit (pending M0.G)
Blocker/next action: none — proceed to M0.2 evidence

—

M0.2

DONE

2026-12-27 — source /opt/ros/jazzy/setup.bash; ros2 pkg prefix ros_gz_bridge slam_toolbox nav2_bringup rviz2 robot_state_publisher xacro; gz sim --help; which check_urdf xacro

All required Jazzy packages resolve to /opt/ros/jazzy. Gazebo Harmonic (gz) available. check_urdf and xacro binaries present. RViz2 resolvable. Acceptance met: packages resolve and Gazebo/RViz route available.

Commit: baseline commit (pending M0.G)
Blocker/next action: none — proceed to M0.3

—

M0.3

DONE

2026-12-27 — git init already performed (main branch, no commits yet); ~/amr_ws/src exists; AGENTS.md, PLAN.md, PROJECT_CONTEXT.md, TASKS.md present; created .gitignore (build/, install/, log/, *.bag, caches, editor artifacts); created README.md baseline (project info, platform, design assumptions, milestones, build instructions, license proposal). No modifications to any existing ~/ros2_ws or .bashrc. Clean intended workspace. License remains a proposal pending review.

Commit: baseline commit (pending M0.G)
Blocker/next action: none — proceed to M0.G commit

—

M0.G

IN_PROGRESS

2026-12-27 — collect environment log (above), confirm reproducible clean Jazzy shell, stage baseline files and commit.

Commit: pending
Blocker/next action: commit M0 baseline; then await owner approval before M1.1

—

M1.1

DONE

2026-12-27 — created src/amr_description/package.xml and src/amr_description/CMakeLists.txt (ament_cmake skeleton, no URDF/Gazebo/nav yet). source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select amr_description --parallel-workers 2 -> Finished <<< amr_description [1.12s], Summary: 1 package finished. source install/setup.bash && ros2 pkg prefix amr_description -> /home/yash_surve/amr_ws/install/amr_description. Acceptance met: ros2 pkg prefix amr_description resolves.

Commit: pending (awaiting approval)
Blocker/next action: await owner approval before committing or starting M1.3

—

M1.2

DONE

2026-12-27 — created urdf/materials.xacro (robot-rooted xacro library; defines amr_materials macro with chassis/wheel/caster/pedestal/laser materials) and urdf/amr.urdf.xacro (robot name="atlas", massless base_link, chassis_link box 0.36x0.30x0.12 at z=0.09, left/right_wheel_link continuous axis 0 1 0 at y=±0.17 z=0.05, caster_link sphere r=0.015 at x=-0.145 z=0.015, pedestal_link cylinder r=0.03 h=0.05 at z=0.175, laser_link box at z=0.22 via pedestal offset 0.045). Applied Claude Major #1: wheel inertial rpy="0 0 0", mass=0.35, ixx=izz=0.0002545, iyy=0.0004375 (spin on link-Y); visual/collision rotated rpy=-1.570796 only. Chassis/caster/laser inertial deferred to M1.3 per owner scope. Updated CMakeLists.txt: install(DIRECTORY urdf/ DESTINATION share/${PROJECT_NAME}/urdf) with trailing slash (fixes nested urdf/urdf on prior build). Commands: source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select amr_description --parallel-workers 2 -> Finished [0.22s], Summary: 1 package finished. xacro src/amr_description/urdf/amr.urdf.xacro > /tmp/atlas.urdf -> exit 0 (162 lines). check_urdf /tmp/atlas.urdf -> "Successfully Parsed XML", root base_link has 5 children (caster_link, chassis_link, left_wheel_link, pedestal_link->laser_link, right_wheel_link), exit 0. Verified expanded values: wheel inertial ixx=izz=0.0002545 iyy=0.0004375 rpy=0 0 0; wheel joints y=±0.17 z=0.05 axis 0 1 0; caster x=-0.145 z=0.015; pedestal z=0.175; laser z=0.22; ground contact z=0 for wheels/caster. Acceptance met: xacro expansion + check_urdf valid tree.

Commit: pending (awaiting approval)
Blocker/next action: await owner approval; defer chassis/caster/laser mass+inertia and automated test_urdf.py (Claude Major #3) and launch/RViz (M1.4) to M1.3/M1.4 per scope; M2 requirement: record acceleration limits + pitch testing (Claude Major #4)

—

M1.3

DONE

2026-12-27 — Verified the interrupted edits. The laser lookup already used _joints(urdf_root). Running python3 -m pytest -p no:cacheprovider -q src/amr_description/test/test_urdf.py reproduced 1 failure and 6 passes. The hierarchy check collected parent names, yielding only base_link. It now checks each child's actual parent. The chassis inertial origin now uses the box center height (0.09 m) with the approved rear bias (-0.045 m). The pedestal is part of chassis_link, and the cylindrical laser housing attaches directly to base_link.

Clean Jazzy shell (env -i, Bash --noprofile --norc, source /opt/ros/jazzy/setup.bash). Initial AMENT_PREFIX_PATH=/opt/ros/jazzy. Only this workspace's install/local_setup.bash was added for manual package lookup and Xacro expansion.

- colcon build --symlink-install --packages-select amr_description --parallel-workers 2 --cmake-clean-cache → 1 package finished.
- xacro src/amr_description/urdf/amr.urdf.xacro > /tmp/atlas-m13.EosO19pK/atlas.urdf → exit 0. check_urdf /tmp/atlas-m13.EosO19pK/atlas.urdf → Successfully Parsed XML, base_link has 5 direct children.
- colcon test --packages-select amr_description --return-code-on-test-failure --event-handlers console_direct+ → 8 pytest cases passed, 1/1 CTest passed.
- colcon test-result --verbose → Summary: 9 tests, 0 errors, 0 failures, 0 skipped (includes the CTest wrapper).

Static checks: visual and collision shapes and origins match. Both wheels have radius 0.05 m, width 0.035 m, centers (0, ±0.17, 0.05) m, separation 0.34 m, axis +Y and unrotated inertial frames. Wheel-to-chassis gap is 0.0025 m per side. Wheels and caster touch z=0, chassis clearance is 0.03 m. Physical links have positive mass and valid diagonal inertia tensors. Total mass 5.00 kg, composite CoM (-0.0389, 0, 0.0881) m in base_link. In-memory negative checks rejected a centered chassis mass, rotated wheel inertia, raised wheel collision and mismatched wheel width.

Commit: pending owner approval. Existing uncommitted M1 work preserved.
Blocker/next action: M1.3 acceptance met. M1.4 implementation complete; graphical acceptance and M1.5 approval remain pending. M2 must record acceleration limits, chassis pitch and caster contact during acceleration and braking.

—

M1.4

DONE

2026-12-27 — Created src/amr_description/launch/display.launch.py and src/amr_description/rviz/description.rviz. The launch expands amr.urdf.xacro with xacro through FindExecutable/Command and wraps the result in launch_ros.parameter_descriptions.ParameterValue with value_type=str. It launches robot_state_publisher with use_sim_time false; gui:=true selects joint_state_publisher_gui, gui:=false selects joint_state_publisher; rviz:=true/false controls the RViz2 node. The RViz config uses base_link as Fixed Frame and includes Grid, RobotModel and TF displays. Updated package.xml with joint_state_publisher and CMakeLists.txt installs launch/ and rviz/.

Clean Jazzy shell (env -i, Bash --noprofile --norc, source /opt/ros/jazzy/setup.bash): colcon build --symlink-install --packages-select amr_description --parallel-workers 2 --cmake-clean-cache → 1 package finished. ros2 pkg prefix amr_description → /home/yash_surve/amr_ws/install/amr_description. colcon test ... → all 8 URDF pytest cases passed; colcon test-result --verbose → 9 tests, 0 errors, 0 failures, 0 skipped.

Headless runtime verification: gui:=false rviz:=false produced /joint_state_publisher and /robot_state_publisher; gui:=true rviz:=false produced /joint_state_publisher_gui and /robot_state_publisher. use_sim_time was false for the robot_state_publisher and both joint publisher branches; the robot_description parameter contained 5677 characters. An offscreen rviz:=true attempt could not initialize RViz and rviz2 exited with code -6 in the current headless environment, so no graphical acceptance claim is made.

2026-12-27 — Corrected description.rviz so Transformation.Current uses rviz_default_plugins/TF. Removed the camera fields from the transformer and retained Orbit under Views.Current. In a clean Jazzy shell, colcon build --symlink-install --packages-select amr_description --parallel-workers 2 finished one package. After sourcing install/setup.bash, the installed YAML matched the source and retained base_link as the fixed frame. Jazzy's plugin manifest confirmed TF as a FrameTransformer and Orbit as a ViewController. colcon test --packages-select amr_description --return-code-on-test-failure passed. colcon test-result --verbose reported 9 tests, 0 errors, 0 failures, 0 skipped.

Interactive GUI verification is complete: the Atlas model, sliders, base_link fixed frame, Grid, RobotModel and TF displays were verified. The stale duplicate robot_state_publisher process issue and the RViz transformer configuration issue were resolved. The launch now produces exactly one robot_state_publisher in either gui branch, and rviz:=false does not start an RViz node.

Graphical acceptance command:
source /opt/ros/jazzy/setup.bash
source /home/yash_surve/amr_ws/install/setup.bash
ros2 launch amr_description display.launch.py gui:=true rviz:=true

Commit: pending owner approval.
Blocker/next action: M1.4 graphical acceptance complete. M1.5 verification and M1.G checkpoint follow below.

—

M1.5

DONE

2026-12-27 — Final isolated gui:=false rviz:=false launch showed exactly one /robot_state_publisher and one /joint_state_publisher, with no /rviz2 node. /joint_states published. tf2_echo confirmed base_link -> laser_link at translation z=0.220 m and base_link -> left_wheel_link at y=+0.170 m, z=0.050 m. The GUI joint-state and TF verification also passed. view_frames generated docs/images/frames_2026-12-27_20.55.43.pdf and docs/images/frames_2026-12-27_20.55.43.gv. The TF graph contains base_link as root and chassis_link, left_wheel_link, right_wheel_link, caster_link and laser_link as direct children. Moving wheel transforms were reported at approximately 10.267 Hz; fixed transforms were reported by robot_state_publisher.

Acceptance met: no duplicate robot_state_publisher, no duplicate TF authority, no unexpected RViz node in headless launch, joint states publish, and the TF tree is complete and rooted at base_link.

—

M1.G

DONE

2026-12-27 — M1 acceptance was finalized using owner-verified GUI model/sliders/TF evidence, isolated joint-state and TF evidence, the automated URDF suite, and a fresh TF graph artifact. No robot geometry was changed during M1 finalization. Existing URDF geometry remains unchanged and the launch/RViz configuration is corrected. Final clean build passed one package; all 8 pytest cases passed and colcon test-result reported 9 tests, 0 errors, 0 failures, 0 skipped.

Blocker/next action: prepare the M1 Git checkpoint for owner approval. Do not start M2.

—

M2.1

DONE

2026-12-27 — Created the amr_simulation ament_cmake package with Apache-2.0 metadata and dependencies on amr_description, ros_gz_sim, ros_gz_bridge, robot_state_publisher, xacro, launch, launch_ros and ament_index_python. Added worlds/empty_warehouse.sdf with a 1 ms physics step, 100 m ground plane, directional sun, Physics, UserCommands and SceneBroadcaster systems. The world has no Atlas model, DiffDrive plugin or ROS bridge. Added launch/world.launch.py with gui:=true/false and gui:=false selecting the Harmonic server-only `-s` mode.

Clean Jazzy build: colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2 --cmake-clean-cache → amr_description and amr_simulation built successfully. ros2 pkg prefix amr_simulation → /home/yash_surve/amr_ws/install/amr_simulation.

Validation: gz sdf -p and gz sdf --check both validated empty_warehouse.sdf. colcon test --packages-select amr_simulation --return-code-on-test-failure passed; colcon test-result --verbose → 17 tests, 0 errors, 0 failures, 0 skipped.

Independent headless launch: ros2 launch amr_simulation world.launch.py gui:=false started gz sim with the installed SDF. Gazebo topics included /world/empty_warehouse/clock, /world/empty_warehouse/stats, /world/empty_warehouse/scene/info and /world/empty_warehouse/pose/info. A /world/empty_warehouse/stats sample showed sim_time=36.655 s, real_time_factor=1.000287, iteration count=36655 and 1 ms step_size.

M1 and the robot description remain unchanged. M2.2 awaits owner approval.

—

M2.2

DONE

2026-12-27 — Added optional urdf/amr.gazebo.xacro and included it from urdf/amr.urdf.xacro with gazebo:=false default. Plain M1 expansion remains free of Gazebo plugin and friction tags; gazebo:=true adds the Harmonic extensions. Existing geometry, masses, inertia and wheel axes are unchanged.

The Gazebo macro defines wheel friction mu1/mu2=1.0, caster friction=0.01, gz-sim-diff-drive-system and gz-sim-joint-state-publisher-system. Verified Harmonic parameters match the installed Nav2 and Gazebo examples. DiffDrive uses left_wheel_joint/right_wheel_joint, wheel separation 0.34 m, wheel radius 0.05 m, max/min linear velocity ±0.25 m/s, angular velocity ±0.8 rad/s, linear acceleration ±0.5 m/s², angular acceleration ±1.5 rad/s², odometry 25 Hz, odom/base_link frames and /model/atlas topics.

Clean build: colcon build --symlink-install --packages-up-to amr_description amr_simulation --parallel-workers 2 --cmake-clean-cache → both packages finished. Plain and gazebo:=true Xacro expansions both check_urdf successfully with base_link as root and five direct children. gz sdf -p converted the Gazebo-enabled URDF and gz sdf --check reported Valid.

Converted SDF fixed-joint lumping preserved a 4.2999999999999998 kg lumped base frame and collision links for caster, chassis and laser, while left/right wheel links retained 0.35 kg and inertia ixx/izz=0.0002545, iyy=0.0004375. Wheel revolute joints retained the +Y axes and 0.05 m wheel radius/collision geometry.

Spawn verification: ros2 launch amr_simulation world.launch.py gui:=false, then ros2 run ros_gz_sim create -world empty_warehouse -file /tmp/atlas-m22-gazebo.urdf -name atlas -x 0 -y 0 -z 0 → Entity creation successful. After settling, Atlas pose remained at approximately x=2.56e-6 m, y=0 m and z=-5.53e-9 m with no repeated falling or bouncing. Native /model/atlas/joint_states reported left/right wheel +Y axes and near-zero velocity; /model/atlas/odometry reported odom/base_link and near-zero stationary twist.

Tests: existing amr_description M1 suite passed all 8 pytest cases; amr_description/amr_simulation colcon test returned 17 additional/package test results with 0 failures.

GUI verification commands:
source /opt/ros/jazzy/setup.bash
source /home/yash_surve/amr_ws/install/setup.bash
ros2 launch amr_simulation world.launch.py gui:=true

In a second terminal:
source /opt/ros/jazzy/setup.bash
source /home/yash_surve/amr_ws/install/setup.bash
xacro $(ros2 pkg prefix amr_description)/share/amr_description/urdf/amr.urdf.xacro gazebo:=true >/tmp/atlas-m22-gazebo.urdf
ros2 run ros_gz_sim create -world empty_warehouse -file /tmp/atlas-m22-gazebo.urdf -name atlas -x 0 -y 0 -z 0

M2.3 ROS–Gazebo bridge work follows below. M2.2 robot geometry and package scope are complete.

—

M2.3

DONE

2026-12-28 — Inspected live Gazebo Transport endpoints after launching empty_warehouse and spawning Atlas. Confirmed /clock = gz.msgs.Clock, /model/atlas/cmd_vel subscriber = gz.msgs.Twist, /model/atlas/odometry = gz.msgs.Odometry, /model/atlas/tf = gz.msgs.Pose_V and /model/atlas/joint_states = gz.msgs.Model. Native TF payload contains only frame_id=odom and child_frame_id=base_link.

Added config/bridge.yaml using Jazzy ros_gz_bridge config-file format: /cmd_vel geometry_msgs/msg/Twist ROS_TO_GZ; /clock rosgraph_msgs/msg/Clock, /odom nav_msgs/msg/Odometry, /tf tf2_msgs/msg/TFMessage and /joint_states sensor_msgs/msg/JointState GZ_TO_ROS. Existing CMake resource install rule installs config/. No simulation launch, ROS state publisher or other task files changed.

Clean environment: env -i, source /opt/ros/jazzy/setup.bash; AMENT_PREFIX_PATH initially /opt/ros/jazzy. Build command `colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2 --cmake-clean-cache` built amr_description and amr_simulation. Tests: existing M1 suite passed 8/8 pytest cases; amr_simulation lint/test suite passed 4/4 (flake8, lint_cmake, pep257, xmllint); colcon test-result summary 17 tests, 0 errors, 0 failures, 0 skipped.

Standalone parameter_bridge with installed config created ROS topics with matching Jazzy types. Endpoint inspection found exactly one ROS publisher for /clock, /odom, /tf and /joint_states (ros_gz_bridge), exactly one /cmd_vel bridge subscription, and Gazebo's /model/atlas/cmd_vel subscriber. `/tf` contained exactly one transform, odom -> base_link; no robot_state_publisher was running, so no duplicate TF authority.

Verified /clock advanced, /odom frame_id=odom and child_frame_id=base_link, /joint_states contained left_wheel_joint and right_wheel_joint, and `tf2_echo odom base_link` resolved. In simulation only, a 0.05 m/s command was published at 10 Hz for 1.5 s, then an explicit zero Twist was sent. The final odometry position was x=0.0889 m and linear/angular velocities were zero; Gazebo had an active Twist subscriber.

M2.4 motion/odometry acceptance and M2.5 acceleration/pitch testing remain pending; no LiDAR, SLAM, Nav2, bridge launch integration or commit was added.

—

M2.4

DONE

2026-12-28 — Added launch/simulation.launch.py and rviz/simulation.rviz. The launch reuses world.launch.py, bridge.yaml and the optional gazebo:=true Xacro expansion. It starts Gazebo, one ros_gz_bridge, one robot_state_publisher and exactly one Atlas spawn. use_sim_time=true is set on the bridge and robot_state_publisher/RViz. gui:=true/false controls the Gazebo GUI and rviz:=true/false controls RViz. No joint_state_publisher or joint_state_publisher_gui is launched; Gazebo JointStatePublisher supplies /joint_states and robot_state_publisher converts it to TF.

The spawn action waits for /world/empty_warehouse/clock before invoking ros_gz_sim create with -topic /robot_description, -name atlas and renaming disabled. Clean process shutdown is provided by the Gazebo launch on_exit_shutdown setting and normal launch process ownership.

The simulation RViz config uses odom as Fixed Frame and enables Grid, RobotModel and TF displays. M1 description RViz remains unchanged and retains base_link.

Clean build: colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2 --cmake-clean-cache → amr_description and amr_simulation passed. Existing M1/M2 tests: 8 pytest cases passed; amr_simulation linters passed flake8, lint_cmake, pep257 and xmllint; colcon test-result reported 18 tests, 0 errors, 0 failures, 0 skipped.

Integrated headless launch: ros2 launch amr_simulation simulation.launch.py gui:=false rviz:=false. Launch output confirmed Gazebo, ros_gz_bridge, robot_state_publisher and the spawn process. The spawn waited for /robot_description and reported Entity creation successful. Node verification found exactly one /robot_state_publisher and /ros_gz_bridge and zero joint_state_publisher or joint_state_publisher_gui nodes.

/clock advanced across samples. /odom advanced and reported frame_id=odom and child_frame_id=base_link. /joint_states reported left_wheel_joint and right_wheel_joint. `/tf` had one bridge publisher and one robot_state_publisher publisher for different authorities; the bridge publishes odom -> base_link and robot_state_publisher publishes the URDF/static and wheel TF edges. `/tf_static` had one robot_state_publisher publisher.

tf2_echo resolved base_link -> laser_link and base_link -> left_wheel_link. view_frames produced docs/images/frames_2026-12-28_09.41.45.pdf and .gv, showing odom -> base_link at approximately 25.325 Hz and base_link -> left/right wheel at approximately 20.328 Hz, plus caster, chassis and laser children.

No M2.5 motion-acceleration/pitch test, LiDAR, SLAM or Nav2 work was added.

—

M2.5

DONE — bounded simulation validation, 2026-12-28.

Clean env -i Bash --noprofile --norc, system Jazzy only before build; install/local_setup.bash added for runtime. Isolated ROS_DOMAIN_ID=174 and GZ_PARTITION=atlas_m25_ziHvLkar. Launched simulation.launch.py gui:=false rviz:=false. Sandbox blocked sockets, so authorized runtime checks ran outside the sandbox. No motion command preceded successful simulation startup.

Configured DiffDrive limits inspected in amr.gazebo.xacro: linear velocity ±0.25 m/s, angular velocity ±0.8 rad/s, linear acceleration ±0.5 m/s², angular acceleration ±1.5 rad/s². Geometry and limits needed no confirmed bug fix.

Direct commands were published for 2.5 wall seconds, followed by explicit zero for 1.5 wall seconds per case. Simulation ran slower than wall time; measured moving phases lasted 1.14–1.33 simulated seconds. Plateau measurements follow.

| Command v, w | Measured odom v, w | Gazebo speed magnitude, yaw rate | Wheel velocities L, R |
| --- | --- | --- | --- |
| +0.15, 0 | +0.15, 0 | 0.15002, 0 | +3, +3 rad/s |
| -0.15, 0 | -0.15, 0 | 0.15049, 0 | -3, -3 rad/s |
| 0, +0.5 | 0, +0.5 | 0.00654, +0.49136 | -1.7, +1.7 rad/s |
| 0, -0.5 | 0, -0.5 | 0.00871, -0.49810 | +1.7, -1.7 rad/s |
| +0.25, 0 | +0.25, 0 | 0.25044, 0 | +5, +5 rad/s |
| -0.25, 0 | -0.25, 0 | 0.25122, 0 | -5, -5 rad/s |
| 0, +0.8 | 0, +0.8 | 0.01407, +0.80573 | -2.72, +2.72 rad/s |
| 0, -0.8 | 0, -0.8 | 0.00324, -0.77950 | +2.72, -2.72 rad/s |

Gazebo rates are linear fits over the last 0.35 simulated seconds of each phase. Linear-rate magnitudes in reverse are positive in this column; position changes confirmed reverse direction. Turning produced small ground-truth translation (approximately 3–7 mm during each direct spin), indicating small contact drift/slip. Wheel-derived odometry does not capture that translation. Linear acceleration/braking fits over the 10–90% ramp were -0.5047 to +0.5047 m/s²; angular fits -1.5207 to +1.5144 rad/s². These fit estimates use asynchronously received odometry and clock, so small excesses over the configured limits are measurement uncertainty. Overspeed saturation beyond the approved command bounds was not exercised.

Keyboard teleop used the installed teleop_twist_keyboard through a pseudo-terminal, speed:=0.15 and turn:=0.5, keys i, comma, j, l with k after each, then Ctrl-C. First forward key produced zero motion during discovery. Repeating after a longer discovery wait reached +0.15, -0.15 m/s and +0.5, -0.5 rad/s; each k phase ended at zero. Only teleop owned the command publisher during the keyboard sequence. Final explicit zero hold measured v=w=0, near-zero wheel velocity, and zero world displacement.

Ground truth came from /world/empty_warehouse/pose/info, whose native message identified atlas as pose index 1. Temporary Pose_V to TFMessage bridge remapped this stream to /m25_ground_truth, separate from /tf. It drops names and timestamps, so measurements use contemporaneous /clock and a verified pose index. Maximum instantaneous XY odom/world difference was 0.01214 m. After direct sequence settling, XY error was 0.004194 m and yaw error 0.001169 rad. After the keyboard repeat, cumulative XY error was approximately 0.00529 m and yaw error 0.004274 rad. These are observed values; the approved plan defines no numerical odometry-error threshold.

Sampled peak absolute pitch was 0.00005655 degrees. Chassis minimum bottom height was 0.02999982 m; caster bottom ranged -0.000000149 to -0.00000000465 m; wheel bottoms stayed within about 7 nanometres of the floor. No sampled lift, grounding, tipping or persistent bouncing occurred. Contact was inferred geometrically from the world pose and approved primitive collision shapes. Contact forces were not instrumented; short events between pose samples cannot be excluded. Pitch was evaluated during every acceleration and explicit braking phase, including reverse braking.

Clock had zero backwards steps. TF showed odom -> base_link with chassis, caster, laser and both wheels as base_link children. Both wheel joint signs matched translation and rotation; full odom-to-child lookups were checked at rest. The temporary measurement bridge shared the default ros_gz_bridge node name, creating a diagnostic duplicate-name warning; it published only /m25_ground_truth. Existing simulation bridge/RSP ownership stayed intact.

Evidence data: docs/results/m25_motion_2026-12-28.csv (approximately 25 Hz downsample, phase labels and telemetry). Raw data, analysis scripts and teleop log remain in /tmp/atlas-m25.ziHvLkar, which is temporary. No video/interactive human keyboard observation was captured.

Regression commands: colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2 --cmake-clean-cache passed both packages. colcon test --packages-select amr_description amr_simulation --return-code-on-test-failure --executor parallel --parallel-workers 2 initially failed xmllint because the ROS schema download was blocked. Retrying with network access passed both packages. colcon test-result --verbose reported 18 tests, 0 errors, 0 failures, 0 skipped.

Shutdown evidence: final zero was verified before stopping the isolated launch and diagnostic bridge. RSP and bridges exited cleanly. Gazebo exceeded the launch SIGINT grace period and required SIGTERM (exit -15). This shutdown limitation remains recorded for review.

M2.5 qualitative motion/stability criteria met within the sampled headless test; however, conditional review (`ai_reviews/CLAUDE_M2_REVIEW.md`) identified an ~8.9–10.3% keyboard-spin yaw discrepancy in `docs/results/m25_motion_2026-12-28.csv`, untested combined/2 m/over-limit maneuvers, and unverified Gazebo shutdown cleanup.

M2 Conditional Investigation (Hydrogen, 2026-12-28 — production files untouched, no commit):

- Full report: `ai_reviews/HYDROGEN_M2_INVESTIGATION.md`. Diagnostic scripts preserved in `docs/diagnostics/`; results in `docs/results/`.
- Re-analysis of M2.5 logs (`docs/diagnostics/analyze_m25_csv.py`): straight moves had 0.000–0.001% rest-to-rest XY error; original scripted spins had +0.366% to +0.476% yaw error (7.2–10.6 mm XY span); original keyboard spins had +10.294% (`eff_sep = 0.375 m`, 0 mm drift) on 3 spins and +8.927% on `keyboard_repeat/key_cw` (`teleop_raw.json` continued at `world_yaw = +0.14633 rad`).
- New 3x CCW + 3x CW 360° rotations (`docs/diagnostics/diag_360_rotations.py`, `docs/results/m2_360_rotations_summary.csv`, timestamped `PoseArray` ground truth, yaw-unwrapped): did not reproduce the +10.294% under-rotation; instead showed consistent -0.244% to -0.296% over-rotation (`eff_sep ≈ 0.3391 m`, `21.5–22.2 mm` XY orbit span, peak pitch 0.000057°). `ccw_360_1` reached 6.073 rad due to ~0.25 s startup bridge latency.
- Command comparison (`docs/diagnostics/diag_cmd_comparison.py`, `docs/results/m2_cmd_comparison_summary.csv`): under identical `±0.5 rad/s`, `1.5 rad/s²`, and 4.00 s conditions, `script_20hz`, `script_1shot`, and `teleop_twist_keyboard` matched to 4 decimals before linear drive (-0.248% CCW / -0.262% CW, ~16.1 mm span) and shifted together after `0.15 m/s` forward/reverse to -1.10% to -1.53% (`eff_sep = 0.3348–0.3363 m`, 4.7–6.2 mm span), disproving command-source/frequency causation.
- Motion suite (`docs/diagnostics/diag_motion_suite.py`, `docs/results/m2_motion_suite_summary.csv`): 2 m straight achieved 1.92100 m fwd / 2.00025 m rev with 0.00000 m local XY error; combined `(0.25, +0.8)` reached -2.611% yaw error and 22.98 mm XY error (`comb_015_m05`: -2.088%, 20.52 mm); over-limit commands `(1.0, 2.0)` / `(-1.0, -2.0)` clamped to `±0.250 m/s` and `±0.800 rad/s` (peak pitch 0.000001°).
- Shutdown cycles (`m2_shutdown_cycles.csv`, `m2_pgroup_shutdown_cycles.csv`): PID-only `SIGINT` (non-TTY launch stop) escalated to `SIGTERM` (`exit -15`) and left orphan `gz sim` processes in 6/6 cycles (1 headless, 3 GUI); process-group `SIGINT` exited cleanly (`exit -2`) with 0 survivors in 6/6 cycles.
- Live rates & RTF: `/joint_states` published at 990.01 Hz sim (962.82 Hz wall, ignoring `<update_rate>25</update_rate>`); `/odom` at 25.00 Hz sim; `/clock` at 997.30 Hz sim; RTF 0.9725–1.0006.
- Incomplete / unproven: `docs/diagnostics/diag_wheel_physics_scratch.py` (`m2_scratch_wheel_physics_summary.csv`) recorded 0 motion/contacts due to bridge `/cmd_vel` mapping and Gazebo contact topic scoping before scratch experiments were halted. Narrow 4 mm cylinder hypothesis, friction sensitivity, and caster normal force remain unproven.

M2.G video/checkpoint acceptance remains pending fixes/owner review. No commit created. M3 awaits explicit approval.

M2 A1 — Gazebo shutdown

DONE (2026-12-28). Hydrogen recorded Gazebo survivors in all six PID-only baseline runs. The installed Jazzy gz_sim.launch.py uses shell=True. ROS launch signals its direct child, and the shell could exit while Gazebo continued running. simulation.launch.py already includes world.launch.py for both modes. The shared world launch now executes gz sim directly with shell=False, preserving Harmonic 8, run mode, optional -s and shutdown on Gazebo exit. Harmonic handles its own GUI and server children.

Clean Jazzy build from /opt/ros/jazzy with colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2 --cmake-clean-cache finished both packages. colcon test --packages-select amr_description amr_simulation --parallel-workers 2 --return-code-on-test-failure and colcon test-result --verbose passed 18 results, 0 errors, 0 failures, 0 skipped. This included the eight URDF cases and simulation linters.

Adapted the existing shutdown diagnostics in a temporary harness. Ran ros2 launch amr_simulation simulation.launch.py gui:=false/true rviz:=false in a fresh session and Gazebo partition per cycle. Required Atlas creation within 30 s and two world clock messages within 8 s. Confirmed live Gazebo processes including both GUI and server in GUI mode. Sent SIGINT to the launch PID alone with non-TTY stdin or to its process group with PTY stdin. Shutdown timeout was 12 s. Times measure signal to launch exit.

| Signal | Headless seconds | GUI seconds |
| --- | --- | --- |
| Launch PID | 0.215, 0.215, 0.215 | 1.168, 0.818, 0.667 |
| Process group | 0.215 | 0.619 |

All eight launch processes returned 0. Gazebo exited cleanly in every log. No SIGTERM/SIGKILL escalation or survivors at 0.8 s or delayed recheck. Checked session IDs and inherited GZ_PARTITION tags in /proc, including detached children. The preliminary harness flagged the normal ROS SIGINT/SIGTERM handler banner. The recorded rerun checked actual escalation messages and exit status. Temporary logs and harness are under /tmp/atlas-a1.wVLueqgr.

Owner requested no commit. M2 remains conditional pending separate review and gate evidence.

—

C1 — Gazebo-only 4 mm wheel collision width

DONE (2026-12-28). Owner-approved production change implemented after the Hydrogen A/B evidence. Visual wheel width remains 0.035 m and radius 0.050 m. Wheel separation remains 0.340 m, mass/inertia, joint axes and planned Nav2 footprint are unchanged. gazebo:=false keeps the original 0.035 m collision cylinder. gazebo:=true uses the clear wheel_collision_width parameter set to 0.004 m.

test_urdf.py explicitly expands both modes and validates: default collision 0.035 m, Gazebo collision 0.004 m, Gazebo visual 0.035 m, 0.050 m collision radius and matching origins. The existing positive-mass, inertia, ground-contact, joint-axis, hierarchy and composite-COM assertions remain active.

Clean Jazzy validation:
- colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2 --cmake-clean-cache passed amr_description and amr_simulation.
- Default and Gazebo Xacro expansions passed check_urdf.
- Gazebo-expanded URDF passed gz sdf -p and gz sdf --check.
- Converted SDF has 0.0040000000000000001 m collision cylinders and 0.035000000000000003 m visual cylinders. Wheel radius, +Y revolute axes, 0.35 kg mass, ixx/izz=0.0002545 and iyy=0.0004375 are unchanged.
- colcon test passed 9 URDF pytest cases and 4 amr_simulation lints; colcon test-result reported 19 tests, 0 errors, 0 failures, 0 skipped.
- Integrated gui:=false rviz:=false launch spawned Atlas once successfully and reported stationary odom/joint-state output with no extra joint publishers.

Evidence: docs/results/m2_ab_wheel_width_summary.csv and ai_reviews/HYDROGEN_M2_INVESTIGATION.md. B improves the tested 360° and combined-arc measurements versus A, while visual/collision wheel faces differ by 15.5 mm per face. The original M2.5 10.294% yaw event was not reproduced in fresh A/B runs; the exact root cause remains unconfirmed.

No joint-state publishing, other physics parameters, M3 or Nav2 behavior was changed. No commit was created.

—

JointStatePublisher 990 Hz investigation

DONE — Harmonic limitation documented, 2026-12-28.

- C1 baseline passed: 9 URDF pytest cases and 19 package test results earlier; no implementation changes were needed for C1.
- Installed Harmonic examples support `<update_rate>` on gz-sim-joint-state-publisher-system, including 25/30 Hz examples. The Atlas plugin currently retains the established 25 Hz request.
- Live 25 Hz/30 Hz test: changing only `<update_rate>` from 25 to 30 did not reduce publishing. During a 10-second ROS `/joint_states` sample, measured averages were approximately 780–825 Hz (windowed final average about 810 Hz), with 1 ms-class intervals. The 30 Hz setting was reverted to 25 Hz.
- `ros2 topic info /joint_states` found one publisher; `/odom` and TF remained functional. A 3-second 0.05 m/s command moved Atlas to x≈0.12965 m, and an explicit zero command produced zero linear/angular twist. TF lookups resolved odom -> base_link and base_link -> left_wheel_link.
- No supported 30–50 Hz effect is implemented in this Harmonic build. No custom throttling node or physics-timestep change was added.
- Existing working 25 Hz plugin configuration and Gazebo 1 ms physics timestep are retained.

Final M2 acceptance — 2026-12-28

DONE. The owner approved M2 closure and the historical +10.294% yaw event remains a documented unresolved simulation anomaly, not a confirmed fixed root cause. The joint-state 780–825 Hz wall-time observation and GUI timeout limitation are accepted and documented. Controlled-motion video was manually recorded.

Built from system Jazzy in fresh /tmp/atlas-final.KMIy6KSZ/build and install directories using colcon build --build-base /tmp/atlas-final.KMIy6KSZ/build --install-base /tmp/atlas-final.KMIy6KSZ/install --symlink-install --parallel-workers 2. Both packages passed. All existing tests ran against that install with two workers. colcon test-result --test-result-base /tmp/atlas-final.KMIy6KSZ/build --verbose reported 19 results, 0 errors, 0 failures, 0 skipped, including 9 URDF pytest cases and simulation lint. An initial test command omitted its temporary path variable and failed before executing tests. The corrected full run passed.

Expanded default URDF is structurally identical to M1 checkpoint 145c5ff. Gazebo mode differs only in its simulation tags and two collision cylinder widths. Default collision and both visual widths are 0.035 m. Gazebo collision width is 0.004 m. Radius 0.05 m, separation 0.34 m, axes, link masses, inertia, chassis/caster/laser geometry and total 5 kg mass were preserved. Both expansions passed check_urdf, and converted Gazebo SDF passed gz sdf --check.

Reused diag_motion_suite.py logic with timestamped PoseArray ground truth, dynamically verified atlas pose index, rest-to-rest endpoints and unwrapped yaw. The final headless repeat included bounded CW/CCW turns, forward/reverse 8 s steps at ±0.25 m/s, four 2 s combined arcs at (0.25,±0.8) and (0.15,±0.5), and four 1.5 s over-limit commands up to ±1 m/s and ±2 rad/s. Each move had an explicit zero stop and at least 0.5 s of rest. Data and adapted diagnostic are preserved in docs/results/m2_final_acceptance_summary.csv, docs/results/m2_final_acceptance_timeseries.csv, docs/results/m2_final_acceptance_runtime.log and docs/diagnostics/diag_final_m2_acceptance.py. Existing full-turn A/B evidence was reused.

| Check | Actual result |
| --- | --- |
| Forward/reverse straight distance | 1.99500 / 2.00100 m, odometry matched Gazebo to 5 decimal places |
| CW/CCW bounded yaw error | -0.0870% / -0.0003% |
| Four combined-arc yaw errors | +0.0889%, -0.3292%, +0.3050%, -0.5254% |
| Maximum distance error, all applicable moves | 0.3540%, passes ≤1% |
| Maximum yaw error, all applicable turns | 0.5254%, passes ≤2% |
| Maximum combined-arc local endpoint error | 2.38 mm |
| Over-limit clamping | ±0.250 m/s and ±0.800 rad/s |
| All explicit stops | Zero odometry velocity and wheel rates below 0.0001 rad/s |
| Peak sampled pitch | 0.00005632 degrees |
| Minimum chassis clearance | 0.029999817 m |
| Caster bottom range | -1.4863e-7 to -4.6514e-9 m |
| Wheel bottoms | Approximately -6.65e-9 to -6.00e-9 m |
| Sampled RTF, repeat start/end | 0.7679 / 0.9411 |

Distance percentage compares rest-to-rest displacement magnitudes for translating phases. Yaw percentage compares accumulated absolute yaw change when rotation exceeds 0.05 rad. Pure-spin translational drift has no nonzero intended-distance denominator. Ground-truth/odometry stamps were preserved, with up to 0.369 s receipt skew during motion. Accuracy is judged after settling. First commands experienced discovery latency, so command duration alone does not establish traveled distance. Final cumulative world/odom difference was approximately 18.4 mm XY and 0.01364 rad yaw, distinct from the per-maneuver threshold calculations. Collision heights support no sampled lift, grounding or tipping, with contact forces unmeasured.

Integrated gui:=true rviz:=true showed a live RViz window and OpenGL 4.5. All odom-to-model TF lookups resolved during motion. /clock, /odom and /joint_states each had one bridge publisher, /tf had the bridge plus RSP for their separate edges, and /tf_static had one RSP. Separate GUI+RViz cycles passed PID-only SIGINT in 1.339 s and process-group SIGINT in 1.712 s, launch return 0, no escalation and zero session/partition survivors. This extends the prior eight A1 cycles with RViz disabled.

The initial GUI motion suite hit its time bound and its final-zero cleanup failed after rclpy had shut down. Its partial log is retained. The completed repeat supplied every explicit zero stop, including the final hold. Final headless Gazebo/RSP/bridge stopped cleanly with SIGINT and no surviving simulator processes. The temporary ground-truth ros2 run wrapper initially retained its child after SIGINT. Sending SIGINT directly to that identified diagnostic child stopped it and its wrapper. Final checks found neither PID remaining. The initial GUI timeout used SIGTERM and is excluded from clean-SIGINT acceptance claims.

Known limitations remain. JointStatePublisher ignores the requested 25 Hz here, with prior measurements near 990 Hz simulation time and 780–825 Hz wall time. RSP separately throttles TF. The historical +10.294% yaw event was not reproduced in fresh A/B or final production tests, and its exact cause remains unconfirmed. The approved narrow collision lies 15.5 mm inside each visual wheel face. DiffDrive retains the last command until explicit zero.

M2.G — DONE

Owner approved closure on 2026-12-28. Controlled-motion video was manually recorded. The final numerical evidence, unresolved historical yaw anomaly, Harmonic joint-state frequency limitation and GUI timeout evidence remain documented. The M2 checkpoint is authorized; M3 requires explicit approval.

—

M3.1
DONE (2026-12-28, uncommitted).

- Design check against `ai_reviews/GEMINI_M3_DESIGN.md`: `GEMINI_M3_DESIGN.md` deferred `gz-sim-sensors-system` to `warehouse.sdf` (`M3.3`) while keeping `empty_warehouse.sdf` unchanged. Because `TASKS.md` `M3.1` requires the world Sensors system and live native Gazebo scan before `M3.2`/`M3.3`, `gz-sim-sensors-system` (`<render_engine>ogre2</render_engine>`) was added to `src/amr_simulation/worlds/empty_warehouse.sdf` while preserving all M2 physics, DiffDrive, and `shell=False` shutdown behavior. No `warehouse.sdf`, `/scan` ROS bridge, SLAM, or Nav2 files were added.
- Added optional `gpu_lidar` (`atlas_lidar`) on `laser_link` inside `src/amr_description/urdf/amr.gazebo.xacro` (`gazebo:=true` only): `always_on=true`, `visualize=false`, `pose="0 0 0 0 0 0"`, `update_rate=10`, `topic=/model/atlas/scan`, `gz_frame_id=laser_link`, `360` horizontal samples (`-3.141593` to `+3.141593` rad, `1` vertical), `0.12–8.0 m` range (`0.01 m` resolution), Gaussian noise (`mean=0.0`, `stddev=0.01`). Extended `src/amr_description/test/test_urdf.py` (`test_gazebo_lidar_sensor`) to verify default `gazebo:=false` remains sensor-free and `gazebo:=true` matches all sensor specs.
- Clean Jazzy build & validation: `colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2 --cmake-clean-cache` passed both packages. Both `gazebo:=false` and `gazebo:=true` Xacro expansions passed `check_urdf`; `gz sdf -p` preserved `<pose>0 0 0.22 0 0 0</pose>` and `<gz_frame_id>laser_link</gz_frame_id>`; `gz sdf --check` passed on both the converted model SDF and `empty_warehouse.sdf`. `colcon test --packages-select amr_description amr_simulation --parallel-workers 2 --return-code-on-test-failure` passed `20` results (`0` errors, `0` failures, `0` skipped).
- Native Gazebo smoke test (`docs/diagnostics/diag_m31_native_lidar.py`, `docs/results/m31_native_lidar_smoke.csv`): launched `simulation.launch.py gui:=false rviz:=false` (`ROS_DOMAIN_ID=135`), spawned temporary static boxes (`+X` face at `2.00 m`, `+Y` face at `1.50 m`), and captured `15` native `/model/atlas/scan` (`gz.msgs.LaserScan`) messages. Verified `frame_id=laser_link`, `count=360`, `angle=[-3.141593, 3.141593]`, `range=[0.12, 8.0]`, steady `0.100 s` (`10.0 Hz`; `10.123 Hz` including initial `0.083 s` sample), `+X` mean `2.0003 m` (`1.9889–2.0147 m`), `+Y` mean `1.4972 m` (`1.4689–1.5103 m`), `-Y/-X = Infinity`, `0` NaNs, and `0` surviving processes after `SIGINT` shutdown.

M3.2

DONE

2026-12-28 — Appended `/scan` ↔ `/model/atlas/scan` `GZ_TO_ROS` entry (`sensor_msgs/msg/LaserScan` / `gz.msgs.LaserScan`, `qos_profile: SENSOR_DATA`) to `src/amr_simulation/config/bridge.yaml`, preserving existing directions/publisher ownership. Added LaserScan (`/scan`, Best Effort/Volatile, 0.03 m) to `src/amr_simulation/rviz/simulation.rviz` while retaining Fixed Frame `odom`, RobotModel, TF and Grid. Clean Jazzy two-worker build passed `amr_description`+`amr_simulation`; `colcon test` passed 20 tests, 0 errors/failures/skips. Next: bounded native + `/scan` verification and regression rerun before M3.G commit.

M3.3

DONE (2026-12-28, uncommitted).

- Added `src/amr_simulation/worlds/warehouse.sdf` (`<world name="warehouse">`, 1 ms physics, `Physics`/`UserCommands`/`SceneBroadcaster`/`Sensors` with `ogre2`, `<cast_shadows>false</cast_shadows>`, 9 static primitives: `ground_plane`, `wall_north`/`south`/`east`/`west` for `8 × 6 m` interior, `shelf_north_west`, `shelf_north_east`, `shelf_south`, `west_pilaster`; all solid through `z=0.22 m` scan plane). Preserved `empty_warehouse.sdf` untouched.
- Aisle clearances (Atlas footprint `0.36 × 0.38 m`): central aisle `2.10 m`, north/south outer corridors `1.35 m`, north cross-aisle `1.20 m`, west end aisle `1.30–1.80 m`, east end aisle `1.60–2.20 m`, spawn `(0, 0, 0)` nearest clearance `1.05 m` (`shelf_south`).
- Parameterized `world` (`warehouse`|`empty_warehouse`, default `warehouse`) in `src/amr_simulation/launch/world.launch.py` and `src/amr_simulation/launch/simulation.launch.py` (preserving `gui`, `rviz`, `shell=False` shutdown, dynamic `/world/<world>/clock` wait and `-world <world>` spawn).
- Validation: `gz sdf --check` passed both `warehouse.sdf` and `empty_warehouse.sdf`; clean Jazzy two-worker build passed both packages; `colcon test` passed `20` tests (`0` errors, `0` failures, `0` skipped).
- Bounded warehouse smoke test (`docs/diagnostics/diag_m33_warehouse_smoke.py`, `docs/results/m33_warehouse_smoke.csv`, `ROS_DOMAIN_ID=137`): single publisher on `/clock`, `/odom`, `/joint_states`, `/scan`, `/tf_static` and 2 on `/tf` (bridge + RSP); `20` `/scan` messages with `frame_id=laser_link`, `count=360`, `rate_sim=10.000 Hz`, `0` NaNs; cardinal means: `0° (+X East)=4.0021 m` (exp `4.00`), `180° (-X West)=3.9999 m` (exp `4.00`), `+90° (+Y North)=3.0043 m` (exp `3.00`), `-90° (-Y South shelf)=1.0478 m` (exp `1.05`). Sampled RTF `0.5999` (measured while a separate pre-existing `empty_warehouse.sdf` GUI session was running on the host). `warehouse` launch exited with `rc=0` in `5.724 s` on `SIGINT`; the 5 remaining `empty_warehouse` processes were pre-existing and left untouched.
- Manual commands: `ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=true rviz:=true` (or `gui:=false rviz:=true`); M2 regression: `world:=empty_warehouse`.

M3.4 — sensor and RViz validation

DONE (2026-12-28). Bounded automated scan, geometry, display, motion, and shutdown checks passed, and the owner manually completed and confirmed the warehouse corridor loop.

Confirmed M3 fixes were limited to simulation.rviz. TF/LaserScan blocks and the visualization manager Enabled field had invalid YAML indentation, reproduced with yaml.safe_load. Corrected indentation and added the Odometry display required by TASKS.md and PLAN.md. The file parses with Grid, RobotModel, TF, LaserScan and Odometry enabled, Fixed Frame odom, TF transformer, Orbit view, /scan Best Effort/Volatile and /odom Reliable. RViz rendered the model and red scan overlay with Global Status OK. Only the live camera view was zoomed out for inspection. The saved camera settings were preserved.

Stopped the identified pre-existing project launch (PID 148703) with SIGINT. A host process listing confirmed zero project simulations before testing. Each new run used one simulation, a separate Gazebo partition and ROS domain 169. Existing M3.1 native and M3.3 cardinal evidence was reused. Temporary validation harness /tmp/atlas-m34.2YnPnmOW/validate.py extended the existing smoke-test patterns. Early diagnostic callback failures were due to unsupported publisher-GID metadata in installed rclpy, and their launches shut down cleanly. Final ownership checks use the live publisher graph, observed frame parents and unchanged bridge/RSP configuration.

Geometry inspection confirmed nine static primitives, matching box visual/collision bounds and solid obstacles through z=0.22 m. Interior is 8 × 6 m. Central aisle is 2.10 m, outer corridors 1.35 m, north cross-aisle 1.20 m, west pilaster gap 1.30 m and east end gap 1.60 m. Minimum 1.20 m exceeds the 0.85 m project requirement. With the planned 0.36 × 0.38 m footprint, centered side margin is 0.41 m and turning diameter is 0.52345 m. Spawn center is 1.05 m from the nearest obstacle, giving 0.86 m side clearance for that footprint. The design's future 0.34 m radial guard envelope has 0.26 m centering margin per side in the narrowest aisle.

| Run, RViz enabled throughout | Sustained wall seconds | Scan Hz simulated | Scan Hz wall | Effective RTF | Shutdown seconds |
| --- | --- | --- | --- | --- | --- |
| warehouse, GUI disabled | 60.028 | 10.000 | 7.503 | 0.7503 | 0.416 |
| warehouse, GUI enabled | 60.017 | 10.000 | 4.987 | 0.4987 | 0.869 |
| empty_warehouse, GUI disabled | 5.010 | 10.000 | 8.046 | 0.8046 | 0.416 |

RTF is simulation-stamp elapsed divided by monotonic wall elapsed over the same sustained scan window. GUI-off warehouse met the design threshold >=0.70. GUI performance is reported as observed. Peak summed process RSS was 806672 KiB server-only and 1399500 KiB with GUI, including RViz. Minimum system MemAvailable was 3952104 and 3566712 KiB respectively, against MemTotal 7802056 KiB. Available-memory-based occupancy remained below 75%. No tested sensor or renderer process crashed. Shared pages may be counted more than once in summed RSS. No kernel-wide OOM audit was performed.

All 937 scans across the three runs had 360 ranges, laser_link frame, strictly increasing simulation stamps, no NaNs or negative infinities. Warehouse had finite cardinal returns. Positive infinity in empty_warehouse represented open space as expected. Angle bounds were ±3.141593 rad and increment 0.01750191 rad, with range limits 0.12–8.0 m and 360 intensities. scan_time and time_increment are both zero in these bridge messages, so frequency was measured from timestamps instead of those fields.

At stationary warehouse spawn, GUI-off means over 20 scans were East 4.00173, West 3.99778, North 3.00171 and South 1.04387 m. GUI-on means were 3.99796, 4.00072, 2.99966 and 1.04848 m. All were within ±0.05 m of the analytical 4, 4, 3, 1.05 m targets.

A bounded +0.15 m/s command moved the robot 1.00830 m along the central aisle. Explicit zero stopped measured linear velocity at 0. East/West means became 2.99095/5.00987 m and North became 1.04758 m at the northeast shelf, within the required 0.05 m transition tolerance. odom -> laser_link resolved during movement. Scan observations and the visual overlay agreed with the warehouse geometry.

One /scan publisher (ros_gz_bridge) and a live rviz2 Best Effort subscription were verified in every mode. Expected TF parents were odom -> base_link and base_link -> the five model links. /tf had only ros_gz_bridge and robot_state_publisher publishers. Bridge configuration supplies odom -> base_link and RSP supplies the URDF children. laser_link was at base_link z=0.22 m with identity rotation. Per-message publisher-GID attribution was unavailable in this diagnostic API, so the data records graph ownership and parent structure.

All three GPU LiDAR + RViz runs ended with launch return 0 after PID-only SIGINT, without signal escalation or survivors identified by inherited partition tags. A delayed host process check confirmed cleanup. Screenshot docs/images/m34_scan_overlay.png shows the enabled displays, robot and warehouse scan outline. Measurements are in docs/results/m34_scan_measurements.csv, m34_validation_summary.json, m34_geometry.json and m34_validation_runtime.log.

Clean Jazzy env -i with only /opt/ros/jazzy/setup.bash before build. colcon build --symlink-install --parallel-workers 2 --cmake-clean-cache passed both packages. colcon test --parallel-workers 2 --return-code-on-test-failure passed both packages. colcon test-result --verbose reported 20 tests, 0 errors, 0 failures, 0 skipped.

M3.G — DONE (2026-12-28)

- Owner-reported evidence: Owner confirmed a successful manual warehouse corridor loop and accepted the documented GUI performance limitation (`RTF 0.4987`, `4.987 Hz` wall scan rate with Gazebo GUI + RViz2 enabled). These manual observations are recorded separately from automated measurements.
- Measured automated evidence: `20` passing tests (`0` errors, `0` failures, `0` skipped); `937` valid `/scan` messages across `warehouse` GUI-off (`10.000 Hz` sim, `7.503 Hz` wall, `RTF 0.7503`, `806672 KiB` peak summed RSS), `warehouse` GUI-on (`10.000 Hz` sim, `4.987 Hz` wall, `RTF 0.4987`, `1399500 KiB` peak summed RSS), and `empty_warehouse` GUI-off (`10.000 Hz` sim, `8.046 Hz` wall, `RTF 0.8046`); cardinal means within `±0.05 m` (`4/4/3/1.05 m` targets); `1.00830 m` forward move updated East/West/North rays accurately; clean PID-only `SIGINT` shutdown (`0.416/0.869/0.416 s`, `0` survivors). Artifacts: `docs/images/m34_scan_overlay.png`, `docs/results/m31_native_lidar_smoke.csv`, `docs/results/m33_warehouse_smoke.csv`, `docs/results/m34_*`, `docs/diagnostics/diag_m31_native_lidar.py`, `docs/diagnostics/diag_m33_warehouse_smoke.py`.
- Documented limitations: Per-message TF publisher-GID attribution was unavailable in the installed Jazzy `rclpy` diagnostic API, so TF ownership is supported by the live publisher graph (`ros_gz_bridge` + `robot_state_publisher`), observed parent frames, and launch/bridge config rather than per-message GID tags. `scan_time` and `time_increment` are `0.0` in bridged `/scan` messages, so scan rate was computed from timestamps.
- Checkpoint commit authorized: `feat(perception): integrate lidar and warehouse simulation`. Do not push remotely or start M4 without explicit approval.

—

M4.1

DONE (2026-12-28, uncommitted).

- Reviewed `ai_reviews/GEMINI_M4_DESIGN.md` against installed Jazzy `slam_toolbox` (`/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml` and `launch/online_async_launch.py`). All proposed parameter keys match installed Jazzy defaults; root key `slam_toolbox:` matches the lifecycle node name.
- Created `src/amr_navigation` (`ament_cmake`, `Apache-2.0`): `package.xml` (`slam_toolbox`, `nav2_map_server`, `rviz2`, `launch`, `launch_ros`, `ament_index_python`, lint test deps), `CMakeLists.txt` (installs `config/`, `launch/`, `maps/`, `rviz/`), `config/slam.yaml` (`odom`/`map`/`base_link`, `/scan`, `resolution: 0.05`, `min/max_laser_range: 0.12/8.0`, `minimum_travel_distance: 0.20`, `minimum_travel_heading: 0.25`, `map_update_interval: 2.0`, `transform_timeout: 0.5`, `loop_match_minimum_chain_size: 8`), `launch/mapping.launch.py` (includes `online_async_launch.py` with `autostart=true`, `use_lifecycle_manager=false`, `use_sim_time=true`; no Gazebo/bridge/RSP/AMCL/map_server/RViz), `maps/.gitkeep`, and `rviz/.gitkeep`.
- Clean Jazzy build & tests: `colcon build --symlink-install --packages-select amr_navigation --parallel-workers 2 --cmake-clean-cache` finished in `2.40 s`; `ros2 pkg prefix amr_navigation` resolved to `/home/yash_surve/amr_ws/install/amr_navigation`; `colcon test --packages-select amr_navigation --parallel-workers 2 --return-code-on-test-failure` passed (`28` total results, `0` errors, `0` failures, `0` skipped).
- Standalone SLAM smoke test (`docs/diagnostics/diag_m41_slam_smoke.py`, `docs/results/m41_slam_smoke.json`, `ROS_DOMAIN_ID=141`): launched `simulation.launch.py world:=warehouse gui:=false rviz:=false` + `mapping.launch.py`. Verified `/slam_toolbox` lifecycle `active [3]`, no duplicate Gazebo or `robot_state_publisher`, matching `/scan` QoS (`ros_gz_bridge` `BEST_EFFORT`/`VOLATILE` ↔ `slam_toolbox` `BEST_EFFORT`/`VOLATILE`), sole `/map` publisher (`slam_toolbox`, `RELIABLE`/`TRANSIENT_LOCAL`), `OccupancyGrid` `frame_id=map`, `resolution=0.05`, `161×106` cells (`1514` known, `80` occupied, `1434` free), `map -> odom` TF resolved cleanly (`[0,0,0]` / `[0,0,0,1]`), and clean `SIGINT` shutdown (`mapping` `0.616 s`, `simulation` `0.368 s`, `rc=0`, `0` survivors).
- No `rviz/mapping.rviz`, production saved map, AMCL, Nav2, or commit created.

—

M4.2

DONE (2026-12-28, uncommitted).

- Created `src/amr_navigation/rviz/mapping.rviz`: Fixed Frame `map`; `Grid`; `Map` (`/map`, Reliability `Reliable`, Durability `Transient Local`); `LaserScan` (`/scan`, Best Effort/Volatile, size 0.03 m); `RobotModel` (`/robot_description`, Reliable/Transient Local); `TF` (names + axes); optional `Odometry` (`/odom`, Reliable) disabled by default to avoid accumulated arrows.
- Clean Jazzy build & tests: `colcon build --symlink-install --packages-select amr_navigation --parallel-workers 2 --cmake-clean-cache` finished in `5.45 s`; `ros2 pkg prefix amr_navigation` resolved; `colcon test --packages-select amr_navigation --parallel-workers 2 --return-code-on-test-failure` passed (`28` total results, `0` errors, `0` failures, `0` skipped); `rviz/mapping.rviz` installed under `share/amr_navigation/rviz`.
- Integrated workflow verified: Terminal T1 `simulation.launch.py world:=warehouse gui:=false rviz:=false` (sole Gazebo, bridge, RSP, `use_sim_time:=true`); Terminal T2 `mapping.launch.py` (`slam_toolbox` `active [3]`, `autostart=true`, `use_lifecycle_manager=false`, no second lifecycle manager); Terminal T3 `rviz2 -d <install>/share/amr_navigation/rviz/mapping.rviz --ros-args -p use_sim_time:=true`. Exactly one `/map` publisher (`slam_toolbox`, `RELIABLE`/`TRANSIENT_LOCAL`), matching `/scan` QoS between `ros_gz_bridge` and `slam_toolbox`, full `map -> odom -> base_link -> laser_link` TF chain, clean `SIGINT` shutdown (`mapping` `0.616 s`, `simulation` `0.368 s`, `rc=0`, `0` survivors).
- Standalone SLAM capability retained via `mapping.launch.py` (no Gazebo/bridge/RSP/AMCL/map_server/RViz). No production saved map, AMCL, Nav2, full warehouse exploration, or commit created.

—

M4.3

DONE (2026-12-28, owner-completed manual warehouse exploration).

- Owner manually drove Atlas around the warehouse perimeter and shelf corridors, revisiting the start region, then saved the map with `nav2_map_server map_saver_cli`:
  `source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/src/amr_navigation/maps/warehouse --ros-args -p use_sim_time:=true`
- Artifacts created: `src/amr_navigation/maps/warehouse.pgm` (20351 bytes) and `src/amr_navigation/maps/warehouse.yaml` (131 bytes).

M4.4

DONE (2026-12-28).

- `warehouse.yaml`: `image: warehouse.pgm` (relative path OK), `mode: trinary`, `resolution: 0.050`, `origin: [-4.136, -3.101, 0]`, `negate: 0`, `occupied_thresh: 0.65`, `free_thresh: 0.196`. Origin/bounds agree with `warehouse.sdf` (walls at ±4.1/±3.1; interior x∈[-4.0,+4.0], y∈[-3.0,+3.0]).
- `warehouse.pgm`: 164 × 124 pixels at 0.05 m → 8.2 × 6.2 m physical extent. Cell distribution: free 16,727 (≥250), occupied 1,512 (==0), unknown 2,097 (==205).
- Corridor continuity: flood fill from spawn-center pixel (row 62, col 83) reached 16,708 of 16,727 free cells (99.89%); 19 unreachable free cells are isolated pockets near obstacles/map edge — navigable corridors are connected.
- No inaccessible obstacle interior misclassified as free; unknown cells remain unexplored, not painted as free.
- Map installed by `amr_navigation` CMake (`install(DIRECTORY maps/ ...)`), verified present under `share/amr_navigation/maps/`.
- Isolated `map_server` validation: loaded `warehouse.yaml`, activated lifecycle, published `/map` OccupancyGrid with `frame_id=map`, `resolution=0.05`, `width=164`, `height=124`, `origin [-4.136, -3.101, 0]`, orientation identity. Clean shutdown after test; AMCL and full Nav2 stack not run.
- No map geometry modified/painted; original mapping evidence preserved.

—

M4.G

DONE (2026-12-28, owner-approved commit authorized).

- Gate review: TF chain `map -> odom -> base_link -> laser_link` verified during M4.2 integration; map screenshot provided by owner; recorded mapping route from owner-completed manual warehouse exploration preserved as mapping evidence (not committed).
- All M4 tasks DONE: M4.1 scaffold, M4.2 RViz config + standalone SLAM integration, M4.3 owner-completed map save, M4.4 map validation (geometry, connectivity, installation, map-server loading, regression tests).
- Clean Jazzy two-worker build passed `amr_navigation`; `colcon test` passed 28 tests, 0 errors/failures/skips.
- Commit: `feat(mapping): integrate SLAM Toolbox and save warehouse map`. Do not push remotely. M5 (AMCL localization) not started.

—

M5.1

DONE (2026-12-28).

- Verified `ai_reviews/GEMINI_M5_DESIGN.md` against installed ROS 2 Jazzy `nav2_bringup` (`localization_launch.py` and `nav2_params.yaml`). Documented two Jazzy integration findings:
  1. `nav2_bringup/launch/localization_launch.py` evaluates `PythonExpression(['not ', use_composition])`, requiring capitalized `'False'`/`'True'` rather than lowercase `'false'`.
  2. `nav2_bringup/launch/localization_launch.py` passes `parameters=[configured_params, {'yaml_filename': map_yaml_file}]`; leaving `yaml_filename: ""` active under `map_server:` in `amcl.yaml` overrides the wildcard dict override and causes `map_server` to log an empty `yaml-filename`, so `yaml_filename` is left unset in `config/amcl.yaml` (matching Jazzy `nav2_params.yaml`). Note also that `nav2_bringup` passes inline `autostart`/`node_names` to `lifecycle_manager_localization` (using its `4.0 s` `bond_timeout` default rather than YAML).
- Updated `src/amr_navigation/package.xml` with `nav2_amcl`, `nav2_bringup`, `nav2_lifecycle_manager`, and `nav2_rviz_plugins` (`CMakeLists.txt` already installs `config/`, `launch/`, `maps/`, `rviz/`).
- Created `src/amr_navigation/config/amcl.yaml` (`DifferentialMotionModel`, `LikelihoodFieldModel`, `min_particles: 300`, `max_particles: 1000`, `laser_max_range: 10.0`, `scan_topic: /scan`, `odom_frame_id: odom`, `base_frame_id: base_link`, `global_frame_id: map`, `tf_broadcast: true`, `set_initial_pose: false`) and `src/amr_navigation/launch/localization.launch.py` (standalone localization only, `use_sim_time:=true`, default `maps/warehouse.yaml`, `use_composition:=False`, no SLAM Toolbox, no Gazebo/bridge/RSP/Nav2 planners/controllers/costmaps).
- Clean Jazzy two-worker build passed `amr_navigation` (`1.30 s`); `colcon test --packages-select amr_navigation --parallel-workers 2 --return-code-on-test-failure` passed `29 tests, 0 errors, 0 failures, 0 skipped`.
- Standalone smoke test (`docs/diagnostics/diag_m51_loc_smoke.py`, `docs/results/m51_loc_smoke.json`) with `simulation.launch.py world:=warehouse gui:=false rviz:=false` + `localization.launch.py`:
  - `/map_server` and `/amcl` reached `active [3]`.
  - ROS graph nodes: `['/amcl', '/lifecycle_manager_localization', '/map_server', '/robot_state_publisher', '/ros_gz_bridge']` (no `slam_toolbox`, no duplicate sim/map_server/RSP).
  - `/scan` QoS matched (`BEST_EFFORT`/`VOLATILE`: `ros_gz_bridge` pub, `amcl` sub); `/map` QoS matched (`RELIABLE`/`TRANSIENT_LOCAL`: `map_server` pub, `amcl` sub).
  - `/map` published `frame_id=map`, `164x124`, `0.05 m/cell`, origin `[-4.136, -3.101, 0]`.
  - After `/initialpose` at `(0, 0, 0)`: `/amcl_pose` published `(0.00876, -0.04403)` and `map -> odom` TF resolved (`[0.00876, -0.04403, 0.0]`, `[0.0, 0.0, 0.00356, 0.99999]`).
  - Clean `SIGINT` shutdown: localization `rc=0` in `0.315 s`, simulation `rc=0` in `0.265 s`, `0` surviving processes.
- M5.2 (`rviz/localization.rviz`), M5.3, full Nav2, and commits not performed.

—

M5.2

DONE (2026-12-28, automated config/smoke checks complete; interactive RViz visual scan-alignment inspection ready for owner).

- Verified installed Jazzy RViz plugin descriptors: `nav2_rviz_plugins/ParticleCloud` (`nav2_rviz_plugins::ParticleCloudDisplay`) subscribes to `/particle_cloud` (`nav2_msgs/msg/ParticleCloud`, `BEST_EFFORT`/`VOLATILE`); `rviz_default_plugins/PoseWithCovariance` (`rviz_default_plugins::displays::PoseWithCovarianceDisplay`) subscribes to `/amcl_pose` (`geometry_msgs/msg/PoseWithCovarianceStamped`); `rviz_default_plugins/SetInitialPose` (`2D Pose Estimate`) publishes to `/initialpose`.
- Added missing `<exec_depend>` entries to `src/amr_navigation/package.xml`: `rviz_common`, `rviz_default_plugins`, `tf2_ros`.
- Created `src/amr_navigation/rviz/localization.rviz` (Fixed Frame `map`, `rviz_default_plugins/TF` transformer, `Orbit` view): `Grid`, `Map` (`/map`, Reliable/Transient Local), `LaserScan` (`/scan`, Best Effort/Volatile, size `0.03 m`), `RobotModel` (`/robot_description`, Reliable/Transient Local), `TF`, `nav2_rviz_plugins/ParticleCloud` (`/particle_cloud`, Best Effort/Volatile), `rviz_default_plugins/PoseWithCovariance` (`/amcl_pose`, Reliable/Volatile, covariance enabled), and `2D Pose Estimate` (`rviz_default_plugins/SetInitialPose`, `/initialpose`, default covariances `0.25 / 0.25 / 0.0685389`).
- Clean Jazzy two-worker build passed `amr_navigation` (`1.61 s`); `colcon test --packages-select amr_navigation --parallel-workers 2 --return-code-on-test-failure` passed `29 tests, 0 errors, 0 failures, 0 skipped`.
- Smoke test (`docs/diagnostics/diag_m52_loc_smoke.py`, `docs/results/m52_loc_smoke.json`):
  - `/map_server` and `/amcl` reached `active [3]`.
  - After `/initialpose` `(0, 0, 0)`: `/amcl_pose` published `(-0.01379, -0.03781)` (`cov_x=0.19127, cov_y=0.1784, cov_yaw=0.05912`, `RELIABLE`/`TRANSIENT_LOCAL` publisher); `/particle_cloud` published `1000` particles (`BEST_EFFORT`/`VOLATILE` match); `map -> odom` and `map -> base_link` TFs resolved (`[-0.01379, -0.03781, 0.0]`).
  - Clean `SIGINT` shutdown: localization `rc=0` in `0.315 s`, simulation `rc=0` in `0.315 s`, `0` surviving processes.
- M5.3, Nav2 navigation, and commits not performed.

Final M5 validation — 2026-12-28

CONDITIONAL PASS for tested localization. M5.G remains open. Owner-provided RViz initialization/driving evidence was accepted as approximate visual evidence, with numerical validation performed separately here.

Clean env -i Jazzy two-worker build passed all three packages. All 29 existing regression results passed. No production parameters, physics or map files were changed. Initial lifecycle CLI discovery timed out, so the diagnostic retry used native GetState services. Active states were verified at initial startup and after both localization restarts.

Independent map-feature alignment was frozen before runtime tests. Occupied perimeter cell centers were fitted to Gazebo inner wall faces x=±4, y=±3 using robust least squares. The world-to-map transform is (+0.0237484 m, +0.0259283 m, -0.00489350 rad). The 803 calibration cells gave 0.02902 m RMS residual. Interior shelf edges were held out, with median 0.00963 m and 95th-percentile 0.05295 m residual. No trajectory or AMCL samples were used to fit alignment and no per-maneuver alignment was fitted. Calibration source and saved-map hash are recorded in docs/results/m5_map_world_alignment.json.

Timestamped Gazebo PoseArray ground truth was isolated from /tf. All 181 AMCL samples matched reference data, with nearest-reference timing gaps no greater than 0.005 s. AMCL estimates were compared against interpolated ground truth at their own stamps, rejecting unavailable or >0.1 s nearest-sample matches. Matched-window relative displacement/yaw metrics are in m5_localization_summary.json. Those relative windows begin with the first AMCL sample in each phase and exclude any earlier motion. The full straight command interval independently measured approximately 2.000 m ground-truth translation. The matched straight window measured AMCL 1.91273 m versus GT 1.88750 m, a 0.02523 m relative distance difference. The measured initial straight command was 0.20 m/s for 10 simulated seconds. Turns commanded 0.5 rad/s for π and 2π simulated seconds, and the combined command was (0.15 m/s, 0.5 rad/s) for 2 simulated seconds.

| Test | XY error m | Yaw error rad | sigma XY m | sigma yaw rad |
| --- | --- | --- | --- | --- |
| stationary_convergence | 0.06749 | 0.00800 | 0.04043 | 0.00532 |
| straight_settle | 0.03140 | 0.00857 | 0.05285 | 0.04095 |
| turn_90_settle | 0.04615 | 0.00401 | 0.05263 | 0.03426 |
| turn_180_settle | 0.03771 | 0.00835 | 0.06644 | 0.03639 |
| combined_settle | 0.04881 | 0.00649 | 0.06551 | 0.03425 |
| recovery_final | 0.04632 | 0.00437 | 0.03020 | 0.01235 |
| restart_0 | 0.07962 | 0.00640 | 0.00000 | 0.00000 |
| restart_1 | 0.07962 | 0.00640 | 0.00000 | 0.00000 |

Post-settle accuracy met T2/T3 (0.10 m, 0.08 rad), T4 (0.12 m, 0.10 rad), and the tested T6 recovery endpoint (0.15 m, 0.12 rad, sigma yaw <=0.12 rad). Stationary convergence required three consecutive qualifying updates, reached in 1.306 sim / 3.699 wall seconds. The injected incorrect pose was +0.40 m in map X and +0.40 rad yaw, with initial covariance (0.25, 0.25, 0.0685389). Recovery met the limits after 3.850 sim / 9.310 wall seconds, initially missing the position limit at the stationary-only hold (0.176 m error). Turning and bounded reverse motion reduced final error to 0.04632 m / 0.00437 rad. This tested recovery path was shorter than the proposed 2–3 m shelf-corner route.

Controlled /initialpose test inputs were constructed with the fixed transform and known perturbed reference pose. Ground truth was never supplied as a continuous filter measurement or TF source. Stationary holds requested /request_nomotion_update about every 0.4 wall seconds. These requests caused resampling without motion. After restart holds, covariance collapsed to near zero with small negative numerical values (minimum X diagonal about -1.75e-13), and RViz warned about negative eigenvalues. Raw covariance is preserved. Analysis clamps only negative roundoff when computing standard deviations, so near-zero reported sigma is a diagnostic resampling artifact, not demonstrated certainty. A normal motion-triggered covariance repeat remains required.

Both PID-only localization restart shutdowns returned 0 in 0.521 and 0.572 s. Reinitialization met the measured pose limits after 1.278/1.344 sim seconds (3.271/2.994 wall seconds). Final localization, RViz, GT bridge and simulation shutdowns returned 0, with no project processes found on the final host check. Explicit zero velocity was published after each motion and at final cleanup.

Map data hashes matched across four received maps, including fresh transient-local delivery after tests and restarts. Map remained 164×124 at 0.05 m with origin [-4.136,-3.101]. The saved PGM hash remains f95229ad0c9533f768ce97308ad82d6a1e4931b4a1a2867e589ac686c410ce32. Only map_server published /map. AMCL was the sole map->odom producer in the verified graph/config, with bridge odom->base_link and RSP children. SLAM Toolbox was absent. Scan publisher and AMCL subscription were Best Effort compatible. Map->laser_link resolved. RViz subscribed to particle_cloud and amcl_pose; screenshot docs/images/m5_localization_validation.png shows Global Status OK, map and scan overlay. Particle unimodality was not quantitatively established.

Performance did not meet the M5.G target. A complete 60.000 s wall window measured 25.129 sim seconds, RTF 0.41881 versus target >=0.65. Available-memory-based occupancy peaked at approximately 51.3%, below 80%. This window included active diagnostics/motion. No kernel-wide OOM audit was performed. No parameter tuning was attempted.

Preserved diagnostics are docs/diagnostics/align_m5_map_world.py, diag_m5_localization_validation.py and analyze_m5_localization.py. Raw AMCL/GT samples, alignment, aligned errors, per-phase covariance/convergence results, lifecycle/map/TF snapshots, performance and logs are in docs/results/m5_*.

Remaining M5 gate requirements
- Repeat initialization/restarts with ordinary motion-triggered updates to verify covariance without repeated stationary resampling. -> DONE (2026-12-28).
- Complete or obtain owner disposition of T5 corridor-loop metrics and the full T6 2–3 m corner recovery trajectory. -> DONE (2026-12-28).
- Resolve or obtain owner acceptance of the failed sustained RTF target, with a representative repeat outside diagnostic overhead if appropriate. -> MEASURED (2026-12-28; headless no-RViz passed, headless+RViz below 0.65 / RViz rc=-6).
- Complete the particle-unimodality and final TF graph PDF/GV gate evidence, then owner review and separately authorized checkpoint. M6 requires explicit approval. -> DONE (2026-12-28).

M5 Gate Completion — 2026-12-28

- Diagnostic script: `docs/diagnostics/diag_m5_gate_completion.py`; outputs: `docs/results/m5_gate_completion_summary.json`, `docs/results/m5_gate_aligned_errors.csv`, `docs/results/m5_final_tf_frames.pdf` / `.gv`.
- Ordinary motion-triggered covariance (no `/request_nomotion_update`): across all `190` `/amcl_pose` messages (including `init_nudge`, T5 loop, T6 corner recovery, and 1 restart with ordinary motion nudge), `100%` were finite, symmetric (`max_err = 1.78e-15`), PSD (`min_eig_6x6 = 0.0`, `min_eig_xy = 0.000883`), with zero numerical/eigenvalue warnings. Restart ordinary nudge converged to `0.06283 m` / `0.02014 rad` with positive diagonal `[0.11137, 0.01093, 0.01148]`.
- T5 collision-free corridor loop (~16 m around `shelf_south`, frozen `m5_map_world_alignment.json`): `151` matched samples, `xy_rmse = 0.04909 m` (<=0.10), `xy_max = 0.13740 m` (<=0.15), `yaw_max = 0.01944 rad` (<=0.12), final `0.03856 m` / `0.00034 rad`.
- T6 2.5 m corner-recovery route (`+0.40 m, +0.40 rad` perturbation, through north shelf gap): final `t6_corner_aisle` converged to `0.0636 m` XY (<=0.15), `0.0018 rad` yaw (<=0.12), `sigma_yaw = 0.0826 rad` (<=0.12). (Note: the single row tagged `t6_settle` in JSON was the subsequent restart's `/initialpose` stamped right after phase transition.)
- Particle unimodality (`eval_particle_cloud`, weighted XY + circular yaw): settled `t5_loop_settle` (`301` particles) had `weighted_xy_rms = 0.09797 m`, circular resultant `R = 0.997829` (`circular_std = 0.06594 rad`), and `99.34%` weight within `(0.30 m, 0.25 rad)`; settled `t6_recovery_settle` (`301` particles) had `weighted_xy_rms = 0.08089 m`, `R = 0.996593` (`circular_std = 0.08262 rad`), and `99.34%` core weight. Limitation: `GEMINI_M5_DESIGN.md` specifies no formal numeric unimodality threshold.
- Final TF graph (`docs/results/m5_final_tf_frames.pdf` / `.gv`): `map -> odom` solely from `/amcl`, `odom -> base_link` from `/ros_gz_bridge`, and 5 links from `/robot_state_publisher`; `/map` sole publisher `/map_server`; zero `slam_toolbox`. Clean `SIGINT` shutdown (`0` survivors).
- Clean 60 s RTF (`docs/diagnostics/diag_m5_rtf_clean.py`, `docs/results/m5_rtf_clean.json`, no GT bridge): headless without RViz `RTF = 0.66909` (`40.146 s` sim / `60.001 s` wall, mem `48.77%`, passes `>=0.65`); `headless_with_rviz` measured `RTF = 0.62200` (`48.73%` mem), where `rviz2` aborted at startup (`rc=-6`, `qt.qpa.xcb: could not connect to display`) because `env -i` stripped `DISPLAY` — not a runtime or shutdown defect (with a valid display, RViz rendered `docs/images/m5_localization_validation.png` and exited `rc=0` in `0.366 s`).

—

M5.G

DONE (2026-12-28, owner-approved gate closure and checkpoint commit authorized).

- Owner accepts measured localization accuracy, ordinary-update covariance validity, particle concentration evidence (with no formal numeric unimodality threshold in `GEMINI_M5_DESIGN.md`), headless RTF `0.66909` (>=0.65), and RViz-enabled performance as a documented limitation.
- All M5 tasks (`M5.1`–`M5.3`, `M5.G`) DONE. Commit authorized: `feat(localization): integrate AMCL and validate warehouse localization`. Do not push remotely or start M6.

—

M6.1

DONE (2026-12-28).

- Verified M5 checkpoint commit `5799099` before editing.
- Created `src/amr_navigation/config/nav2.yaml` (isolated from `slam.yaml` and `amcl.yaml`) incorporating approved review corrections:
  - Planner: `nav2_navfn_planner::NavfnPlanner` with `use_astar: true`, `tolerance: 0.05`, `allow_unknown: false`.
  - Controller: `dwb_core::DWBLocalPlanner` with `vy_samples: 1` (lateral velocity fixed at `0.0`), critics including both `BaseObstacle` and `ObstacleFootprint` (`scale: 0.02`), and approved M2 limits (`vx: 0.0..0.25`, `wz: ±0.8`, `acc_x/decel_x: ±0.5`, `acc_theta/decel_theta: ±1.5`).
  - Footprint & costmaps: rectangular `[[0.18, 0.19], [0.18, -0.19], [-0.18, -0.19], [-0.18, 0.19]]`, `footprint_padding: 0.02`, `inflation_radius: 0.45`, `cost_scaling_factor: 4.0`, `static_layer.map_subscribe_transient_local: true`, `/scan` on `laser_link` (`LaserScan`, `inf_is_valid: true`).
  - Unstamped `Twist` (`enable_stamped_cmd_vel: false`) explicitly configured on `controller_server`, `behavior_server` (and each plugin), and `velocity_smoother`.
  - `velocity_smoother` configured for `cmd_vel_nav -> cmd_vel` routing (`min_velocity: [-0.15, 0.0, -0.8]`, `max_velocity: [0.25, 0.0, 0.8]`, `velocity_timeout: 1.0`); explicit launch remappings deferred to M6.2.
- Verified plugin IDs, parameter names, and `navigate_to_pose_w_replanning_and_recovery.xml` against installed ROS 2 Jazzy Nav2 files: zero dependency on excluded servers (`smoother_server`, `waypoint_follower`, `docking_server`, `collision_monitor`, `route_server`).
- Updated `src/amr_navigation/package.xml` with `<exec_depend>` entries: `dwb_core`, `dwb_critics`, `dwb_plugins`, `nav2_behaviors`, `nav2_bt_navigator`, `nav2_controller`, `nav2_costmap_2d`, `nav2_navfn_planner`, `nav2_planner`, `nav2_velocity_smoother`.
- Clean Jazzy two-worker build passed `amr_navigation` (`3.61 s`); `colcon test --packages-select amr_navigation --parallel-workers 2 --return-code-on-test-failure` passed `29 tests, 0 errors, 0 failures, 0 skipped`; installed `nav2.yaml` parsed cleanly via `yaml.safe_load`.
- M6.2 (`navigation.launch.py`), `navigation.rviz`, M7 safety guard, mission management, and commits not performed.

—

M6.2

DONE (2026-12-28).

- Created `src/amr_navigation/launch/navigation.launch.py` using verified `config/nav2.yaml`:
  - Launches exactly one instance each of `planner_server`, `controller_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, and `lifecycle_manager_navigation` (`autostart`, `bond_timeout: 4.0`, `use_sim_time`).
  - Exposes `use_sim_time` (`true`), `params_file` (`amr_navigation/config/nav2.yaml`), `autostart` (`true`), `cmd_vel_topic` (`/cmd_vel`, overridable for M7 `/cmd_vel_requested`), and `log_level` (`info`).
  - Remaps `controller_server` and `behavior_server` `cmd_vel` → `/cmd_vel_nav`; remaps `velocity_smoother` `cmd_vel` → `/cmd_vel_nav` and `cmd_vel_smoothed` → `cmd_vel_topic`.
  - Excludes `smoother_server`, `route_server`, `waypoint_follower`, `collision_monitor`, `docking_server`, and duplicates of Gazebo/RSP/`map_server`/`amcl`/SLAM.
- Clean Jazzy two-worker build passed `amr_navigation` (`2.43 s`); `colcon test --packages-select amr_navigation --parallel-workers 2 --return-code-on-test-failure` passed `30 tests, 0 errors, 0 failures, 0 skipped` (fixed 1 flake8 E501 line length on `cmd_vel_topic` description).
- Bounded headless integrated smoke test (`docs/diagnostics/diag_m62_nav_smoke.py`, `docs/results/m62_nav_smoke.json`) with `simulation.launch.py` + `localization.launch.py` (initialized via `/initialpose`) + `navigation.launch.py`:
  - All 7 managed nodes reached `active [3]` (`map_server`, `amcl`, `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`).
  - Native `ActionClient` verified `/navigate_to_pose` action server ready.
  - Global costmap (`map`, `164×124`, `0.05 m/cell`) and local costmap (`odom`, `60×60`, `0.05 m/cell`) received.
  - TF chain `map -> odom -> base_link -> laser_link` resolved; `/tf` publishers `["amcl", "robot_state_publisher", "ros_gz_bridge"]`.
  - Sole `/cmd_vel` publisher: `velocity_smoother` (`geometry_msgs/msg/Twist`); `/cmd_vel_nav` routed from `controller_server` + `behavior_server` (4 plugins) to `velocity_smoother`.
  - Zero duplicate nodes, zero excluded servers, zero plugin-loading/missing-BT errors (only benign startup TF warm-up `INFO` messages).
  - Clean `SIGINT` shutdown: `navigation rc=0 (1.579 s)`, `localization rc=0 (0.518 s)`, `simulation rc=0 (0.416 s)`, `0` survivors.
- Autonomous goal motion, `navigation.rviz`, M6.3, M7, mission management, and commits not performed.

—

M6.3

DONE (2026-12-28; manual screenshot pending owner interactive review).

- Created `src/amr_navigation/rviz/navigation.rviz` (symlink-installed by `CMakeLists.txt` `install(DIRECTORY rviz/ ...)`):
  - Fixed Frame `map`, `rviz_default_plugins/TopDownOrtho` view (`X: 0`, `Y: 0`, `Scale: 90` showing full `8 × 6 m` warehouse), `rviz_default_plugins/TF` transformer.
  - Displays: `Grid`, `Map` (`/map`, Reliable/Transient Local, `Draw Behind: true`), `Global Costmap` (`/global_costmap/costmap`, `costmap` scheme, alpha `0.30`, Reliable/Transient Local), `Local Costmap` (`/local_costmap/costmap`, `costmap` scheme, alpha `0.65`, Reliable/Transient Local), `LaserScan` (`/scan`, Best Effort/Volatile, `0.03 m`), `RobotModel` (`/robot_description`, Reliable/Transient Local), `TF` (clutter reduced: `Show Names: false`, `Show Arrows: false`, `Marker Scale: 0.4`), `nav2_rviz_plugins/ParticleCloud` (`/particle_cloud`, Best Effort/Volatile), `rviz_default_plugins/PoseWithCovariance` (`/amcl_pose`, Reliable/Transient Local), `Global Plan` (`/plan`, green `0; 200; 0`), `Local Plan` (`/local_plan`, gold `255; 215; 0`), `Robot Footprint` (`rviz_default_plugins/Polygon` on `/local_costmap/published_footprint`), and `Odometry` (`Enabled: false`, `Keep: 1`).
  - Panels: `Displays`, `Selection`, `Tool Properties`, `Views`, and `nav2_rviz_plugins/Navigation 2`.
  - Tools: `Interact`, `MoveCamera`, `Select`, `FocusCamera`, `rviz_default_plugins/SetInitialPose` (`2D Pose Estimate` on `/initialpose`), and `nav2_rviz_plugins/GoalTool` (`NavigateToPose`).
- Clean Jazzy two-worker build passed `amr_navigation` (`2.18 s`); `colcon test --packages-select amr_navigation --parallel-workers 2 --return-code-on-test-failure` passed `30 tests, 0 errors, 0 failures, 0 skipped`.
- Bounded integrated visualization smoke test (`docs/diagnostics/diag_m63_rviz_smoke.py`, `docs/results/m63_rviz_smoke.json`) preserving WSLg display vars:
  - `rviz2` started cleanly (`OpenGl version: 4.5 (GLSL 4.5)`), created `164×124` and `60×60` map/costmap swatches, and subscribed to all 10 expected topics (`/map`, `/global_costmap/costmap`, `/local_costmap/costmap`, `/scan`, `/robot_description`, `/particle_cloud`, `/amcl_pose`, `/plan`, `/local_plan`, `/local_costmap/published_footprint`).
  - `/navigate_to_pose` action server ready; global/local costmaps received; `map -> laser_link` TF resolved.
  - Note: neither `import` nor `scrot` was installed, so automated screenshot capture to `docs/images/m63_navigation_rviz.png` was unavailable.
  - Shutdown: `navigation rc=0 (1.739 s)`, `localization rc=0 (0.671 s)`, `simulation rc=0 (0.466 s)`; `rviz` required `SIGKILL` (`rc=-9`) after `12 s` `SIGINT` wait; `0` survivors.
- No autonomous movement goals, M6.4, tuning changes, M7, or commits performed.

—

M6.4 DONE — PASS after the T6 correction

The original route now succeeds with 0.1000 m XY and 0.1950 rad yaw error. The spawn control, preplaced blocker and moving-insertion trials all passed the 0.20 m / 0.25 rad limits and stopped. The smallest measured blocker clearance in these trials was 0.234 m. The corrected eight-case suite and all 30 regression tests passed. The previous RViz SIGABRT remains an open, separate teardown issue. [Detailed results and raw evidence](docs/results/m64_t6/report.md)

M6.5 and M6.G — DONE

The owner approved closure using the corrected suite. T6 rerouted, T7 returned ABORTED for the blocked goal and T8 returned CANCELED on request. Both scan sources filtered out the 0.22 m laser at their 0.0 m height limit. Setting both to 2.0 m corrected a reproduced false success at 1.3599 m / 0.1969 rad. From spawn, the preplaced and mid-motion boxes yielded 0.1497 m / 0.0768 rad and 0.1663 m / 0.1654 rad respectively. Peak recorded commands in the suite were 0.25 m/s and 0.8 rad/s.

The lifecycle preflight failure and canceled setup remain excluded from the pass count. Collision evidence relies on sampled geometry, with a 0.476 s gap at insertion and no contact sensor. The earlier RViz shutdown SIGABRT remains unresolved after a clean SIGINT retest. The approved gate uses the saved runtime evidence with the manual RViz screenshot still outstanding. [Gate evidence](docs/results/m64_t6/report.md)

Historical M6.4 baseline

CONDITIONAL PASS (2026-12-28; 7/8 tests passed; `T6_obstacle_replan` defect diagnosed before any tuning).

- Diagnostic runner: `docs/diagnostics/diag_m64_nav_validation.py`; outputs: `docs/results/m64_nav_validation_summary.json`, `docs/results/m64_nav_goals.csv`, `docs/results/m64_nav_timeseries.csv`.
- Pre-flight clean ordered startup (stopped prior live session cleanly first): all 7 managed nodes `active [3]`, zero duplicates, zero excluded servers, `/navigate_to_pose` ready, sole `/cmd_vel` publisher `velocity_smoother` (`geometry_msgs/msg/Twist`), `/scan` QoS matched (`BEST_EFFORT`), global (`164×124`) & local (`60×60`) costmaps valid, `map -> odom -> base_link -> laser_link` TF complete.
- RViz shutdown retest (servers active): `rviz2` started and rendered cleanly (`alive_before_sigint: true`), then aborted during `SIGINT` shutdown with `rc=-6` (`corrupted double-linked list` in `/tmp/atlas-m64-val/rviz_retest.log`, `7.32 s`). Runtime unaffected.
- Native `ActionClient(NavigateToPose)` results (frozen M5 `m5_map_world_alignment.json`; thresholds: `XY <= 0.20 m`, `yaw <= 0.25 rad`, independent stop check):
  - `T1_short_straight` `(1.20, 0.00, 0.00)`: `SUCCEEDED`, `PASS` — GT `0.1193 m` / `0.0040 rad`, `0` rec, `min_scan 1.0012 m`, `RTF 1.2719`.
  - `T2_heading_change` `(1.20, 0.00, 1.57)`: `SUCCEEDED`, `PASS` — GT `0.1193 m` / `0.1625 rad`, `0` rec, `min_scan 1.0018 m`, `RTF 0.7260`.
  - `T3_sequential_G1` `(2.80, 0.00, 0.00)`: `SUCCEEDED`, `PASS` — GT `0.1205 m` / `0.1940 rad`, `0` rec, `min_scan 0.8787 m`, `RTF 0.7334`.
  - `T4_sequential_G2` `(0.20, 2.30, 3.14)`: `SUCCEEDED`, `PASS` — GT `0.1255 m` / `0.1786 rad`, `0` rec, `min_scan 0.4355 m`, `RTF 0.7324`.
  - `T5_sequential_G3` `(-1.00, -2.30, 0.00)`: `SUCCEEDED`, `PASS` — GT `0.1609 m` / `0.2047 rad`, `0` rec, `min_scan 0.3115 m`, `RTF 0.6597`.
  - `T6_obstacle_replan` `(0.20, 2.30, 3.14)` with temporary box `(0.20, 1.35, 0.30, 1.10×0.40×0.60 m)`: `SUCCEEDED`, **`FAIL`** — GT `1.3589 m` / `0.3057 rad` (AMCL `0.1116 m`), `0` rec, `min_scan 0.1503 m`, `RTF 0.6827`. Diagnosis: robot rounded `shelf_south` toward the occluded box and stopped physically at `gt=(+0.19, +1.00)` while DiffDrive wheel odometry kept advancing `+y`, pulling AMCL through the box to `(+0.12, +2.22)` and producing a false `SUCCEEDED`. Box removed cleanly afterward.
  - `T7_obstructed_goal` `(-0.20, -1.35, 0.00)`: `ABORTED`, `PASS` — `15` rec, `min_scan 0.2133 m`, `stopped_ok: true`, `RTF 0.7198`.
  - `T8_cancel_active` `(2.80, 0.00, 0.00)` canceled after `0.45 m`: `CANCELED`, `PASS` — `0` rec, `min_scan 0.3821 m`, `stopped_ok: true`, `RTF 0.7122`.
- Collision limitation: inferred via `laser_link` min scan range and GT continuity; no Gazebo contact sensors on Atlas. Peak RAM `53.54–54.80%`.
- Clean Jazzy two-worker build (`1.55 s`) and `colcon test` passed (`30` results, `0` errors/failures/skips); clean `SIGINT` shutdown (`0` survivors).
- No production parameters modified, no M7 started, no commit created.

—

M7.1

DONE (2026-12-29, uncommitted; scaffold only).

- Reviewed `ai_reviews/GEMINI_,M7_DESIGN.md` (note comma typo in filename) and recorded ChatGPT's M7 review corrections to carry into M7.2–M7.5:
  1. **Conservative momentum tracking:** track an internal worst-case velocity bound decayed at approved decel (`0.5 m/s²` linear, `1.5 rad/s²` angular) when evaluating braking distance during rapid speed reductions.
  2. **Distinct-scan recovery:** count recovery scans only on genuinely distinct new scans (reject duplicate/replayed timestamps or identical stale payloads).
  3. **Fresh commands after faults:** require a fresh `/cmd_vel_requested` message arriving *after* fault clearance before resuming non-zero output.
  4. **Guarded routing at M7.5:** enforce `/cmd_vel_requested` → `velocity_guard` → `/cmd_vel` routing at M7.5 while preserving M6 standalone launch compatibility until then.
- Created `src/amr_safety/` (`ament_cmake`, C++17, Apache-2.0):
  - `package.xml` (`diagnostic_msgs`, `geometry_msgs`, `rclcpp`, `sensor_msgs`, `std_srvs`, `launch`, `launch_ros`, `ament_index_python`, `ament_cmake_gtest`, `ament_lint_auto`, `ament_lint_common`)
  - `CMakeLists.txt` (`guard_logic` pure C++17 library with zero ROS link deps, `velocity_guard` executable, `ament_add_gtest(test_guard_logic ...)`, installs for `include/`, `config/`, `launch/`)
  - Scaffold headers/sources: `include/amr_safety/guard_logic.hpp`, `src/guard_logic.cpp`, `include/amr_safety/velocity_guard_node.hpp`, `src/velocity_guard.cpp`
  - Parameter scaffold: `config/guard.yaml` (records review corrections; finalized in M7.2/M7.3)
  - `launch/.gitkeep` (`safety.launch.py` deferred to M7.3)
  - GoogleTest scaffold: `test/test_guard_logic.cpp` (`GuardLogicScaffold.LinksAndInitializes`)
- Clean Jazzy two-worker build passed `amr_safety` (`10.4 s`); `colcon test --packages-select amr_safety --parallel-workers 2 --return-code-on-test-failure` passed (`48 tests, 0 errors, 0 failures, 5 skipped` across gtest + ament lint).
- Verified package resolution: `ros2 pkg prefix amr_safety` → `/home/yash_surve/amr_ws/install/amr_safety`; `velocity_guard` and `guard.yaml` symlink-installed.
- No M7.2 logic implementation, Nav2 routing changes, simulation motion tests, or commits performed.

—

M7.2

DONE (2026-12-29, uncommitted).

- Implemented pure C++17 `guard_logic` (`include/amr_safety/guard_logic.hpp`, `src/guard_logic.cpp`) with zero ROS dependencies and injectable steady-clock time:
  - Finite 6-axis command validation (`CMD_NON_FINITE`) and differential-drive clamping (`vx ∈ [-0.25, +0.25] m/s`, `wz ∈ [-0.80, +0.80] rad/s`, unused axes zeroed).
  - LaserScan metadata, geometry, range, and coverage validation (`SCAN_EMPTY`, `SCAN_WRONG_FRAME`, `SCAN_NON_FINITE_META`, `SCAN_INVALID_META`, `SCAN_INSUFFICIENT_COVERAGE` `< 60` beams or `< 5.5 rad` span, `SCAN_BLIND_ZONE_HIT` `< range_min`, `SCAN_INVALID_RANGES` `> 25%` invalid, `+Inf` treated as clear free space).
  - Sim-clock anomaly checks (`CLOCK_BACKWARD_JUMP`, `CLOCK_FROZEN`, `CLOCK_GAP`).
  - Direction-aware swept-footprint collision checking across forward, reverse, in-place rotation, and combined arcs, with fine sub-stepping (`<= 0.02 m`, `<= 0.03 rad`) and inter-pose chord padding (`0.5 * step`) to prevent points slipping between sampled poses.
  - Safe retreat (`SAFE_RETREAT`, capped to `0.15 m/s`, `0.50 rad/s`) requiring strict clearance gain from encroaching points without introducing any new collision or penetrating the unpadded hull.
  - Conservative linear/angular momentum envelope tracking (`0.40 m/s²` linear, `1.20 rad/s²` angular — more conservative than `0.50 / 1.50` max decel) covering rapid deceleration and direction reversals.
  - Steady-clock watchdogs (`scan_timeout_s = 0.50`, `cmd_timeout_s = 0.50`), E-stop latch (`ESTOP_LATCHED`), fault recovery requiring `3` distinct new scans (rejecting duplicate sequence/stamps), and fresh-command-after-fault gating (`WAITING_FOR_FRESH_CMD`).
- Implemented `test/test_guard_logic.cpp` (`10` GoogleTest cases covering startup hold, pass-through/clamping, non-finite commands & fresh-cmd gating, direction-aware forward/reverse/narrow-corridor/rotation, combined arc, safe & blocked retreat, conservative momentum on rapid decel & reversal, malformed scans & insufficient coverage, clock resets/frozen stamps/distinct-scan recovery, steady-clock watchdogs & E-stop).
- Clean Jazzy two-worker build passed `amr_safety` (`3.43 s`, zero compiler warnings); `colcon test --packages-select amr_safety --parallel-workers 2 --return-code-on-test-failure` passed `27 tests, 0 errors, 0 failures, 5 skipped` (`test_guard_logic.gtest.xml`: `10` tests, `0` failures, `0` skipped; all `5` skipped items are `ament_cppcheck` in `cppcheck.xunit.xml` because `cppcheck` is not installed; `uncrustify` and `lint_cmake`/`xmllint` passed).
- No ROS adapter (`M7.3`), Nav2 routing changes, or commits performed.

—

M7.3

DONE (2026-12-29, uncommitted).

- Fixed contiguous invalid-beam sector blind spot in `guard_logic` (`include/amr_safety/guard_logic.hpp`, `src/guard_logic.cpp`): added `max_contiguous_invalid_beams` (`10`, including circular wrap-around) failing closed with `SCAN_INVALID_SECTOR` even when total invalid ratio is `< 25%`, plus targeted GTest `MalformedScansAndInsufficientCoverageFailClosed` check.
- Implemented `VelocityGuardNode` (`include/amr_safety/velocity_guard_node.hpp`, `src/velocity_guard.cpp`) reusing pure `GuardLogic`:
  - Subscribes `/cmd_vel_requested` (`geometry_msgs/msg/Twist`, `QoS(10)`), `/scan` (`sensor_msgs/msg/LaserScan`, `SensorDataQoS` `BEST_EFFORT`).
  - Publishes `/cmd_vel` (`geometry_msgs/msg/Twist`, `QoS(10)`) and `/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`, `2.0 Hz` + on state transitions).
  - Services `/safety/estop` (`std_srvs/srv/SetBool`) and `/safety/reset` (`std_srvs/srv/Trigger`) with `ServicesQoS`.
  - `20 Hz` `create_wall_timer` using `std::chrono::steady_clock`; `std::mutex` protects callbacks, services, and timer state.
  - Parameter loading and validation against `config/guard.yaml` (`std::invalid_argument` on invalid rates/limits/bounds).
  - Graceful shutdown zero publication registered via `ctx->add_pre_shutdown_callback(...)` (before ROS context invalidation).
- Populated `src/amr_safety/config/guard.yaml` and created `src/amr_safety/launch/safety.launch.py` (`use_sim_time`, `params_file`, `log_level`).
- Clean Jazzy two-worker build passed `amr_safety` (`16.7 s`, zero warnings); `colcon test` passed (`31 tests, 0 errors, 0 failures, 5 skipped` — `5` skipped solely `ament_cppcheck` as `cppcheck` is absent; `test_guard_logic`, `uncrustify`, `flake8`, `lint_cmake`, `xmllint` passed).
- Isolated ROS 2 smoke test (`docs/diagnostics/diag_m73_guard_smoke.py`, `docs/results/m73_guard_smoke.json`, no Gazebo/motion): verified topic types/QoS (`BEST_EFFORT` on `/scan`), `/safety/estop` & `/safety/reset` ready, `32` startup zero `/cmd_vel` outputs under active `/cmd_vel_requested` without `/scan`, `WARN`/`STARTUP_HOLD` diagnostics, pre-invalidation shutdown zero `/cmd_vel` (`zero_published_on_shutdown: true`), `rc=0` (`0.515 s`), and `0` survivors.
- M1–M6 files untouched; Nav2 routing (`M7.5`), `M7.4`, and commits not performed.

—

M7.4

DONE (2026-12-29, uncommitted).

- Bug fixed during fault-injection verification (`src/amr_safety/src/guard_logic.cpp`): `CLOCK_BACKWARD_JUMP` now resets `last_recovery_stamp_s_ = -1e9` so distinct-scan recovery is not blocked by a higher pre-jump timestamp.
- Created `docs/diagnostics/diag_m74_guard_isolated.py` (no Gazebo); preserved `docs/results/m74_guard_isolated_summary.json` and `docs/results/m74_guard_latency.csv`.
- All `19/19` automated isolated ROS 2 checks passed (`all_passed: true`):
  - Sole `/cmd_vel` publisher: `velocity_guard`; startup zero; normal pass-through `(0.20, -0.30)`; velocity clamping `(1.0, 2.0) -> (0.25, 0.80)`.
  - Forward, reverse, narrow-corridor straight, rotation, and combined-arc obstacle blocking; safe retreat (`-0.25 -> -0.15`, `SAFE_RETREAT`).
  - Malformed scans: `>25%` NaN (`SCAN_INVALID_RANGES`), contiguous invalid sector (`SCAN_INVALID_SECTOR`), wrong frame (`SCAN_WRONG_FRAME`).
  - Sim clock freeze (`CLOCK_FROZEN`), backward jump (`CLOCK_BACKWARD_JUMP`), duplicate-scan non-recovery, and fresh-command-after-fault recovery (`WAITING_FOR_FRESH_CMD` -> `NORMAL`).
  - E-stop latching, `/safety/reset` rejection while latched, and clean release.
  - Shutdown zero `/cmd_vel` received by active subscriber (`rc=0`, `0.734 s`), `0` surviving processes.
- Measured stopping-command wall latencies:
  - Obstacle stop (`n=20`): `min = 28.084 ms`, `mean = 28.981 ms`, `p99 = 29.979 ms`, `max = 29.979 ms` (target `p99 <= 150 ms`).
  - Command watchdog (`n=5`): `min = 528.163 ms`, `p99 = 528.949 ms`, `max = 528.949 ms` (target `<= 600 ms`).
  - Scan watchdog (`n=5`): `min = 527.502 ms`, `p99 = 528.544 ms`, `max = 528.544 ms` (target `<= 600 ms`).
- Clean Jazzy two-worker build (`1.85 s`) and `colcon test` passed (`31 tests, 0 errors, 0 failures, 5 skipped` — `5` skipped solely `ament_cppcheck` as `cppcheck` is absent).
- No M7.5, Nav2 routing changes, or commits performed.

—

M7.5

DONE (2026-12-29, uncommitted).

- Updated `src/amr_navigation/package.xml` to add `<exec_depend>amr_safety</exec_depend>` (no circular dependency).
- Updated `src/amr_navigation/launch/navigation.launch.py`:
  - Changed default `cmd_vel_topic` to `'/cmd_vel_requested'`.
  - Added `launch_guard` argument (default `'true'`) including `amr_safety/launch/safety.launch.py` (`use_sim_time`, `log_level`) so `velocity_guard` is the sole `/cmd_vel` publisher by default.
  - Preserved explicit legacy M6 standalone compatibility via `launch_guard:=false cmd_vel_topic:=/cmd_vel` and added a `LogInfo` warning when `cmd_vel_topic == '/cmd_vel'` (explicit bypass).
- Guarded manual teleop route (stop Nav2 first; do not run Nav2 concurrently with teleop): `ros2 launch amr_safety safety.launch.py use_sim_time:=true` and `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_requested`.
- **Guard-process-crash limitation:** graceful `SIGINT`/`SIGTERM` publishes zero `/cmd_vel` before context invalidation (`M7.3`/`M7.4`), but an abrupt crash (`SIGKILL`/segfault/OOM) stops `/cmd_vel` without a zero message; Gazebo Harmonic DiffDrive has no built-in command timeout and retains the last velocity until stopped externally. `velocity_guard` is a simulation software gate, not certified physical safety.
- Automated verification (`docs/diagnostics/diag_m75_routing_check.py`, `docs/results/m75_routing_check.json`): **`all_passed: true`**:
  - `guarded_default`: all 7 nodes `active [3]`, `/navigate_to_pose` ready, sole `/cmd_vel` pub `velocity_guard` (`Twist`), sole `/cmd_vel_requested` pub `velocity_smoother` (`Twist`) & sole sub `velocity_guard`, `/cmd_vel_nav` sub `velocity_smoother`, `/scan` `BEST_EFFORT` on `amcl`/`global_costmap`/`local_costmap`/`velocity_guard`, `map -> odom -> base_link -> laser_link` TF complete, `0` duplicates/excluded servers, clean `SIGINT` shutdown (`0` survivors).
  - `legacy_m6_bypass` (`launch_guard:=false cmd_vel_topic:=/cmd_vel`): all 7 nodes `active [3]`, `velocity_guard` absent, sole `/cmd_vel` pub `velocity_smoother` (`Twist`), bypass warning logged, clean `SIGINT` shutdown (`0` survivors).
- Clean Jazzy two-worker build and regression tests passed: `amr_safety` (`2.48 s` build; `31 tests, 0 errors, 0 failures, 5 skipped` — `5` `cppcheck` skips only) and `amr_navigation` (`1.34 s` build; `10 tests, 0 errors, 0 failures, 0 skipped`).
- No M7.6 or commit performed.

—

M7.6

DONE (2026-12-29, uncommitted).

- Automated headless Gazebo + AMCL + Nav2 + `velocity_guard` suite (`docs/diagnostics/diag_m76_nav_guard.py`; saved `docs/results/m76_nav_guard_summary.json`, `m76_nav_guard_goals.csv`, `m76_physical_stop.json`): **`all_passed: true`**.
- **Part A — Full 8/8 M6 navigation suite with `velocity_guard` enabled** (default guarded `navigation.launch.py`, sole `/cmd_vel` publisher `velocity_guard`, frozen M5 `m5_map_world_alignment.json`, `XY <= 0.20 m`, `yaw <= 0.25 rad`, **`0` false `OBSTACLE_BLOCKED` stops**):
  - `T1_short_straight` `(1.20, 0.00, 0.00)`: `SUCCEEDED` — GT `0.145 m` / `0.029 rad`, `0` rec, `0` guard blk, `min_scan 1.0023 m`, `RTF 0.6626`.
  - `T2_heading_change` `(1.20, 0.00, 1.57)`: `SUCCEEDED` — GT `0.141 m` / `0.195 rad`, `0` rec, `0` guard blk, `min_scan 0.9935 m`, `RTF 0.5955`.
  - `T3_sequential_G1` `(2.80, 0.00, 0.00)`: `SUCCEEDED` — GT `0.137 m` / `0.188 rad`, `0` rec, `0` guard blk, `min_scan 0.8466 m`, `RTF 0.5432`.
  - `T4_sequential_G2` `(0.20, 2.30, 3.14)`: `SUCCEEDED` — GT `0.113 m` / `0.183 rad`, `0` rec, `0` guard blk, `min_scan 0.4816 m`, `RTF 0.6761`.
  - `T5_sequential_G3` `(-1.00, -2.30, 0.00)`: `SUCCEEDED` — GT `0.115 m` / `0.170 rad`, `0` rec, `0` guard blk, `min_scan 0.3998 m`, `RTF 0.7566`.
  - `T6_obstacle_replan` `(0.20, 2.30, 3.14)` with blocker `(0.20, 1.35, 0.30, 1.10×0.40×0.60 m)`: `SUCCEEDED` — GT `0.063 m` / `0.177 rad`, `0` rec, `0` guard blk, `min_scan 0.3521 m`, `RTF 0.7504`.
  - `T7_obstructed_goal` `(-0.20, -1.35, 0.00)`: `ABORTED` — `15` rec, `0` guard blk, `min_scan 0.3504 m`, `RTF 0.7942`.
  - `T8_cancel_active` `(2.80, 0.00, 0.00)` canceled after `0.45 m`: `CANCELED` — `0` rec, `0` guard blk, `min_scan 0.3631 m`, `RTF 0.7571`.
- **Part B — Live Gazebo ground-truth physical stopping & guard tests** (Nav2 stopped, standalone `velocity_guard` + remapped `/cmd_vel_requested` publisher):
  - Forward obstacle stop (`0.25 m/s` toward box west face at `x=1.00 m`): trigger `gt_x=0.62138 m`, rest `gt_x=0.68750 m`, **actual physical stopping distance `0.06612 m`** (`<= 0.13 m` conservative bound), unpadded front clearance **`0.13250 m`** (`no_contact: true`), padded clearance `0.11250 m`.
  - Live safe retreat: reversed from `0.68750 m` to `0.27900 m` (**`0.40850 m`** retreated).
  - Live E-stop & fresh-command gating: `ESTOP_LATCHED` stopped output to `0.0`, release waited for fresh command (`WAITING_FOR_FRESH_CMD`, no stale-command restart).
  - Live command timeout: `IDLE_CMD_TIMEOUT`, `[0.0, 0.0]`.
  - Clean `SIGINT` shutdown on both Part A and Part B (`0` surviving processes).
- **Limitations:** collision evidence relies on planar LiDAR range and Gazebo GT (no contact sensors). Scan-loss, malformed-scan, and sim-clock faults were verified automatically in isolated M7.4 (not duplicated inside Gazebo). `SIGKILL`/crash limitation remains (DiffDrive has no built-in command timeout).
- Full workspace Jazzy two-worker build (`0.74 s`) and `colcon test` passed: **`61 tests, 0 errors, 0 failures, 5 skipped`** (`5` skipped solely `ament_cppcheck`).
- No commits or M8 started.

—

M7.G

DONE (2026-12-29, owner-authorized independent review & checkpoint commit).

- Independent review verified M7 source code and M7.1–M7.6 evidence against `ai_reviews/GEMINI_,M7_DESIGN.md` and ChatGPT's review corrections (conservative momentum tracking, distinct-scan recovery, fresh-command-after-fault gating, guarded default `/cmd_vel_requested -> /cmd_vel` routing).
- Closed remaining live Gazebo stopping evidence gaps (`docs/diagnostics/diag_m7g_live_gaps.py`, `docs/results/m7g_live_stopping_gaps.json`): **`all_stop_tests_passed: true`**, `0` survivors:
  - Live reverse obstacle stop (`-0.25 m/s`): trigger `-0.50487 m`, rest `-0.56750 m`, **physical stop `0.06262 m`** (`<= 0.13 m`), unpadded rear clearance **`0.15250 m`** (`no_contact: true`).
  - Live sudden-obstacle insertion (`0.25 m/s`): trigger `-0.06912 m`, rest `-0.00575 m`, **physical stop `0.06337 m`** (`<= 0.13 m`), unpadded front clearance **`0.14638 m`** (`no_contact: true`).
  - Live rotation obstacle stop: `OBSTACLE_BLOCKED`, `yaw_drift = 0.0 rad` (straight motion past side pillar allowed).
  - Live combined-motion arc stop (`0.25 m/s, +0.80 rad/s`): `OBSTACLE_BLOCKED`, `disp = 0.0 m`.
  - Live `SIGKILL` crash demonstration (`sigkill_rc: -9`): robot drifted **`0.09120 m`** over `0.6 s` (`diffdrive_retained_velocity: true`) before harness stopped it, empirically confirming Gazebo DiffDrive has no built-in command timeout.
- Documented limitations: no Gazebo contact sensors (collision inferred via LiDAR/GT); `5` skipped `colcon test` checks are solely `ament_cppcheck` (`cppcheck` absent; all GTest cases ran with `0` skipped); abrupt guard crash (`SIGKILL`/segfault/OOM) leaves DiffDrive holding last velocity. `velocity_guard` is a simulation software gate, **not** certified industrial safety.
- All M7 tasks (`M7.1`–`M7.6`, `M7.G`) **DONE**. Commit authorized: `feat(safety): integrate C++ velocity guard and validate fail-safe navigation`. Do not start M8.

—

M8.1

DONE (2026-12-29, uncommitted; scaffold only).

- Verified M7.G checkpoint commit `16aca45` (`feat(safety): integrate C++ velocity guard and validate fail-safe navigation`) pushed to `origin/main` before starting M8.1.
- Reviewed `ai_reviews/GEMINI_M8_DESIGN.md` and repaired the truncated live-sim fault-test acceptance criterion row (`halts robot (|v| < 0.015 m/s, |w| < 0.015 rad/s), writes failure CSV row, and stops without dispatching subsequent waypoints.`).
- **ChatGPT M8 review corrections recorded verbatim (carried into M8.2–M8.6):**
  1. **Duplicate safety guard:** `navigation.launch.py` already launches `velocity_guard` by default; removed duplicate guard launch from `GEMINI_M8_DESIGN.md` §6.3.
  2. **Guard readiness:** accept healthy `IDLE_CMD_TIMEOUT` before mission start (otherwise mission could never begin).
  3. **Cancellation race:** a late `SUCCEEDED` result after an operator stop or safety fault must not dispatch another waypoint.
  4. **Pending goal acceptance:** keep executor alive for bounded cancellation handling when shutdown occurs before goal acceptance.
  5. **Localization readiness:** check actual `/amcl_pose` message freshness, covariance, and TF validity throughout the mission, not only at startup.
  - Also repaired the truncated §6.3 live-sim fault-test acceptance criterion.
- Scaffolded `src/amr_mission/` (`ament_python`, Apache-2.0):
  - `package.xml` (`action_msgs`, `ament_index_python`, `diagnostic_msgs`, `geometry_msgs`, `nav2_msgs`, `python3-yaml`, `rclpy`, `std_msgs`, `tf2_ros`; test deps `ament_copyright`, `ament_flake8`, `ament_pep257`, `python3-pytest`)
  - `setup.py` & `setup.cfg` (console script `mission_manager = amr_mission.mission_manager:main`, installs `resource/amr_mission`, `package.xml`, `config/*.yaml` into `share/amr_mission/config/`)
  - `resource/amr_mission`, placeholder `config/waypoints.yaml` (`frame_id: map`, `stations: []`, no guessed coordinates)
  - `amr_mission/__init__.py` and non-moving `amr_mission/mission_manager.py` stub (`--help` supported, zero goals or velocity commands)
  - `test/test_copyright.py`, `test/test_flake8.py`, `test/test_pep257.py`
- Clean Jazzy two-worker build passed `amr_mission` (`4.48 s`); `colcon test --packages-select amr_mission --parallel-workers 2 --return-code-on-test-failure` passed **`3 tests, 0 errors, 0 failures, 0 skipped`**.
- Verified package resolution: `ros2 pkg prefix amr_mission` → `/home/yash_surve/amr_ws/install/amr_mission`; `waypoints.yaml` symlink-installed; `ros2 run amr_mission mission_manager --help` and stub invocation exited `0`.
- No M8.2, navigation goals, or commits performed.

—

M8.2

DONE (2026-12-29, uncommitted; warehouse map untouched).

- Verified M8.1 passed before starting M8.2.
- Programmatic station verification (`docs/diagnostics/diag_m82_verify_waypoints.py` → `docs/results/m82_waypoints_verification.json`): **`all_passed: true`**, `0` survivors. Checked against saved `warehouse.pgm` (`164×124`, `0.05 m/cell`, origin `[-4.136, -3.101]`, `16,708`-cell spawn flood-fill component) and live `/global_costmap/costmap`:
  - `station_a` (`East Central Inspection Bay`, `2.80, 0.00, 0.00`): `pgm=254`, connected, `0.35 m` disk free, `min_clearance = 1.1068 m`, live global costmap `0`.
  - `station_b` (`North Corridor Inspection Bay`, `0.20, 2.30, 3.14`): `pgm=254`, connected, `0.35 m` disk free, `min_clearance = 0.7000 m`, live global costmap `0`.
  - `station_c` (`South Corridor Inspection Bay`, `-1.00, -2.30, 0.00`): `pgm=254`, connected, `0.35 m` disk free, `min_clearance = 0.6500 m`, live global costmap `0`.
  - Consecutive legs: `station_a -> station_b = 3.4713 m`, `station_b -> station_c = 4.7539 m` (both `>= 2.0 m`).
- Saved labeled map image: `docs/images/m82_warehouse_stations.png` (inspected visually).
- Updated `src/amr_mission/config/waypoints.yaml` with the three verified stations.
- Implemented strict pure-Python YAML validation in `src/amr_mission/amr_mission/mission_logic.py` (`Station`, `MissionWaypoints`, `WaypointValidationError`, `validate_waypoints_dict`, `load_waypoints_yaml`): rejects wrong/missing `frame_id`, empty/non-list `stations`, missing fields, empty strings, duplicate IDs, non-numeric/bool types, and `NaN`/`±Inf`.
- Added `src/amr_mission/test/test_waypoints_yaml.py` (`11` pytest cases covering valid installed YAML and rejection cases).
- Clean Jazzy two-worker build passed `amr_mission` (`2.39 s`); `colcon test --packages-select amr_mission --parallel-workers 2 --return-code-on-test-failure` passed **`14 tests, 0 errors, 0 failures, 0 skipped`** (`copyright`, `flake8`, `pep257`, and `11` pytest cases); installed `share/amr_mission/config/waypoints.yaml` loaded cleanly.
- No M8.3, warehouse map modifications, or commits performed.

—

M8.3

DONE (2026-12-29, uncommitted).

- Verified M8.2 passed (`14 tests, 0 errors, 0 failures, 0 skipped`).
- Implemented pure-Python `src/amr_mission/amr_mission/mission_logic.py` (zero ROS imports), preserving M8.2 strict YAML validation and incorporating all ChatGPT review corrections:
  - Angle & quaternion math: `wrap_angle`, `yaw_to_quaternion` (normalized `(0, 0, z, w)`, rejects non-finite), `quaternion_to_yaw`, `compute_estimated_pose_error`.
  - Readiness & continuous health helpers: `evaluate_guard_health` (accepts healthy `IDLE_CMD_TIMEOUT` and `NORMAL` at level `OK=0`), `evaluate_localization_health` (checks `/amcl_pose` freshness, covariance bounds, and `map -> base_link` TF validity).
  - Explicit FSM (`MissionStateMachine`, canonical states `IDLE`, `WAIT_FOR_SERVER`, `SEND_GOAL`, `NAVIGATING`, `CANCELING`, `ARRIVED`, `COMPLETED`, `FAILED`, `CANCELED`): monotonic `attempt_id` rejecting stale callbacks, dual-clock timeouts (`goal_timeout_s` sim + `goal_wall_timeout_s` wall + `server_timeout_s` + `cancel_timeout_s`), bounded retries (`0..1`) only on confirmed `ABORTED` or timeout-induced `CANCELED`, `ERROR_GOAL_TERMINATED` grace window, pending-goal-acceptance cancellation, and latched stop invariant ensuring **late `SUCCEEDED` after operator stop or safety/localization/disconnect fault never dispatches another waypoint**.
  - CSV formatting: `CSV_COLUMNS`, `MissionCsvRow`, `csv_header`, `format_csv_row` (rejects `NaN`/`Inf`, handles optional error fields cleanly).
- Added `src/amr_mission/test/test_mission_logic.py` (`14` pytest cases covering quaternion roundtrip/invalid input, error wrapping, guard/localization health, 3-station nominal FSM & stale `attempt_id` rejection, readiness timeout, dual-clock timeouts & retries, late `SUCCEEDED` after operator stop / safety fault, pending-goal-acceptance cancellation & unconfirmed cancel, rejected goal non-retry, and CSV formatting).
- Clean Jazzy two-worker build passed `amr_mission` (`2.40 s`); `colcon test --packages-select amr_mission --parallel-workers 2 --return-code-on-test-failure` passed **`28 tests, 0 errors, 0 failures, 0 skipped`** (`copyright`, `flake8`, `pep257`, `11` YAML validator tests, and `14` FSM/math/CSV tests).
- No M8.4, Gazebo launches, or commits performed.

—

M8.4

DONE (2026-12-29, uncommitted).

- Verified diagnostic status name & QoS directly against M7 `src/amr_safety/src/velocity_guard.cpp`: topic `/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`, `QoS(10)` `RELIABLE`/`VOLATILE`), status name `amr_safety/velocity_guard`, level `OK=0` (`NORMAL`, `IDLE_CMD_TIMEOUT`), `WARN=1`, `ERROR=2`.
- Implemented `src/amr_mission/amr_mission/mission_manager.py` (zero velocity publishers; reuses tested `MissionStateMachine`):
  - Asynchronous `NavigateToPose` `ActionClient` under `SingleThreadedExecutor` with `10 Hz` `ClockType.STEADY_TIME` timer.
  - Readiness checks in `WAIT_FOR_SERVER`: advancing sim clock (if `use_sim_time`), `/navigate_to_pose` ready, `/amcl_pose` (`RELIABLE`/`TRANSIENT_LOCAL`) freshness + covariance + `map -> base_link` TF validity, healthy `amr_safety/velocity_guard` diagnostics (accepting `NORMAL` and `IDLE_CMD_TIMEOUT`), sole `/cmd_vel` publisher `velocity_guard`, and `<= 1` publisher on `/cmd_vel_requested` (no concurrent teleop).
  - Continuous localization, guard health, and routing checks throughout `SEND_GOAL`/`NAVIGATING`.
  - Monotonic `attempt_id` callback validation, pending-goal-acceptance cancellation, latched stop rules, and `SIGINT` flag-based graceful shutdown.
- Added isolated mock action-server tests in `src/amr_mission/test/test_mission_integration.py` (no Gazebo, no velocity publishers):
  - Three sequential goals (`station_a`, `station_b`, `station_c`) with `max_concurrent == 1`.
  - Uninitialized localization rejected (`READINESS_TIMEOUT`, zero goals dispatched).
  - Missing `velocity_guard` diagnostics rejected (`GUARD_DIAG_STALE`, zero goals dispatched).
  - Non-guard `/cmd_vel` bypass publisher rejected (`CMD_VEL_BYPASS`, zero goals dispatched).
- Clean Jazzy two-worker build passed `amr_mission` (`2.42 s`); `colcon test --packages-select amr_mission --parallel-workers 2 --return-code-on-test-failure` passed **`31 tests, 0 errors, 0 failures, 0 skipped`** (copyright, flake8, pep257, 11 YAML tests, 14 FSM/math/CSV tests, and 3 mock-server integration tests).
- No velocity publishers, Gazebo runs, M8.5 (`/mission/status`, CSV writer, fault tests), or commits performed.

—

M8.5

DONE (2026-12-29, uncommitted).

- Completed `src/amr_mission/amr_mission/mission_manager.py`:
  - `/mission/status` JSON publisher (`std_msgs/msg/String`, `RELIABLE` / `TRANSIENT_LOCAL` QoS, depth `10`), emitted on state/reason changes and throttled to `1.0 Hz` during `NAVIGATING`.
  - CSV mission reports with unique `run_id` (`<UTC>_<8-hex>`), default path `~/.ros/atlas_missions/mission_<run_id>.csv`, flushed per terminal attempt (`sim_duration_s`, `wall_duration_s`, terminal `result`, `estimated_final_xy_error_m`, `estimated_final_yaw_error_rad`, `notes`); never writes inside `install/`.
  - Confirmed cancellation, bounded retries, debounced action-server disconnect detection (`server_disconnect_debounce_s`, default `2.0 s`), graceful `SIGINT` shutdown, and exit codes (`0` `COMPLETED`, `2` `CANCELED`, `1` `FAILED`).
  - Strengthened `/cmd_vel_requested` ownership check to require exactly `['velocity_smoother']` (rejects with `CMD_VEL_REQUESTED_OWNER:{req_pubs}`).
- Extended isolated mock action-server tests in `src/amr_mission/test/test_mission_integration.py` (no Gazebo; `MockNavServer` isolated in a background `MultiThreadedExecutor(num_threads=2)` thread so blocking `_execute_cb` never stalls `SingleThreadedExecutor`, with explicit `ActionServer.destroy()` teardown):
  - Three sequential goals with `max_concurrent == 1`, `/mission/status` `COMPLETED` verification, and CSV row/column/`run_id` assertions.
  - Unavailable server (`NAV_SERVER`) and wrong `/cmd_vel_requested` owner (`CMD_VEL_REQUESTED_OWNER`) rejections.
  - Rejected (`REJECTED`) and aborted (`ABORTED`) goals halt with no subsequent goal and write CSV rows.
  - Goal wall-timeout with confirmed cancellation and unconfirmed cancellation (`CANCEL_UNCONFIRMED_TIMEOUT`).
  - Late `SUCCEEDED` after operator stop (`CANCELED`, `len(received_goals) == 1`).
  - Guard fault (`SAFETY_FAULT`) and localization loss (`LOCALIZATION_FAULT`) during navigation.
  - Frozen simulation clock (`/clock` stopped) triggering wall-clock timeout (`GOAL_TIMEOUT_CANCELED`).
  - Action-server disconnect during navigation (`SERVER_DISCONNECTED` / `CANCEL_UNCONFIRMED_TIMEOUT`, CSV written).
  - Late goal acceptance during pending-acceptance operator stop (defensive cancel sent, `len(received_goals) == 1`).
- Clean Jazzy two-worker build passed `amr_mission` (`2.57 s`, `ROS_DOMAIN_ID=190`); `colcon test --packages-select amr_mission --parallel-workers 2 --return-code-on-test-failure` passed **`38 tests, 0 errors, 0 failures, 0 skipped`** (`copyright`, `flake8`, `pep257`, `11` YAML tests, `14` FSM/math/CSV tests, and `10` mock-server integration tests).
- No Gazebo runs, M8.6, or commits performed.

—

M8.6

DONE (2026-12-29, uncommitted).

- Root-cause finding during first live Gazebo run: AMCL (`amcl.yaml`) publishes `/amcl_pose` only on `/initialpose` or motion `>= update_min_d (0.10 m)` / `update_min_a (0.15 rad)`, so stationary startup exceeded the initial `2.0 s` `max_amcl_pose_age_s` default (`READINESS_TIMEOUT:AMCL_POSE_STALE`). Fixed in `src/amr_mission/amr_mission/mission_manager.py` by raising default `max_amcl_pose_age_s` to `30.0 s` (parameter remains overridable; continuous `map -> base_link` TF freshness still guards live localization).
- Also verified AMCL's RViz-default `/initialpose` covariance (`cov[0]=cov[7]=0.25` → `sigma_xy=0.707 m`) properly trips `AMCL_SIGMA_XY_HIGH` until organic motion converges particle uncertainty below `0.35 m` (no `/request_nomotion_update` used; `diag_m86_mission_validation.py` runs an ordinary motion nudge through `/cmd_vel_requested` -> `velocity_guard` and destroys the nudge publisher before launching `mission_manager`).
- **Run 1 — Nominal 3-station mission (`m86_nominal_01`, headless Gazebo + AMCL + Nav2 + `velocity_guard` + `mission_manager`, `docs/results/m86_nominal_summary.json`, `docs/results/m86_mission_report.csv`, `docs/results/m86_nominal_status.json`, `docs/results/m86_nominal_trajectory.csv`):**
  - Post-nudge AMCL: `sigma_xy = 0.2797 m`, `sigma_yaw = 0.0873 rad`.
  - Exit code `0`, `COMPLETED` (`ALL_WAYPOINTS_REACHED`), `retries = 0`, zero overlapping goals.
  - Independent aligned Gazebo ground-truth errors (frozen M5 alignment `tx=0.0237, ty=0.0259, yaw=-0.0049`):
    - `station_a (2.80, 0.00, 0.00)`: GT XY **`0.1200 m`** (`<= 0.25 m`), yaw **`0.0303 rad`** (`<= 0.25 rad`), AMCL est `0.1761 m / 0.0236 rad`, `10.340 s` sim / `15.713 s` wall, `SUCCEEDED`.
    - `station_b (0.20, 2.30, 3.14)`: GT XY **`0.1245 m`**, yaw **`0.1978 rad`**, AMCL est `0.1652 m / 0.2003 rad`, `23.301 s` sim / `35.009 s` wall, `SUCCEEDED`.
    - `station_c (-1.00, -2.30, 0.00)`: GT XY **`0.1298 m`**, yaw **`0.1222 rad`**, AMCL est `0.1887 m / 0.1174 rad`, `31.378 s` sim / `47.208 s` wall, `SUCCEEDED`.
  - Total mission: `68.911 s` sim / `103.664 s` wall (`RTF = 0.665`), peak RAM `3802.8 MB` (`49.91%`).
  - Collision proxy: `min_scan_range_m = 0.3976 m` (`0` events `< 0.14 m`; no Gazebo contact sensors mounted).
  - `/cmd_vel` sole publisher `['velocity_guard']` across `52/52` periodic samples; `/cmd_vel_requested` owner `['velocity_smoother']`.
  - Clean `SIGINT` shutdown: all processes `rc=0`, `0` survivors.
- **Run 2 — Timeout cancellation & physical stopping (`m86_timeout_01`, `goal_timeout_s=8.0`, `max_retries=0`, `docs/results/m86_fault_summary.json`, `docs/results/m86_fault_report.csv`, `docs/results/m86_fault_status.json`, `docs/results/m86_fault_trajectory.csv`):**
  - Exit code `1`, transitions `WAIT_FOR_SERVER -> SEND_GOAL -> NAVIGATING -> CANCELING (CANCELING:TIMEOUT) -> FAILED (GOAL_TIMEOUT_CANCELED)`.
  - CSV contains `1` row (`station_a`, `CANCELED`, `8.038 s` sim / `12.131 s` wall, zero subsequent goals dispatched).
  - Physical stopping verified over `33` Gazebo GT samples: settled max `|v_gt| = 0.0 m/s`, `|w_gt| = 0.0 rad/s`, final `/cmd_vel` `(0.0, 0.0)` (`stopped_below_0_015: true`).
  - `RTF = 0.674`, peak RAM `3798.3 MB` (`49.85%`), sole `/cmd_vel` publisher `['velocity_guard']` (`10/10` samples), `0` survivors.
- Visual evidence saved and inspected: `docs/images/m86_mission_trajectory.png` (via `docs/diagnostics/plot_m86_trajectory.py`).
- Full 5-package two-worker build & regression suite (`ROS_DOMAIN_ID=194`): `colcon build --symlink-install --parallel-workers 2` finished in `3.43 s`; `colcon test --parallel-workers 2 && colcon test-result --all --verbose` → **`Summary: 99 tests, 0 errors, 0 failures, 5 skipped`** (solely `ament_cppcheck` in `amr_safety`).
- No commits or M9 work performed.

—

M8.G

DONE (2026-12-29; M8.1–M8.6 committed at `e3c549e`, M8.G doc closure committed separately).

- **M8 acceptance gate audit:**
  - Verified branch `main`, HEAD `e3c549e`, remote `origin` (`https://github.com/Yashs2024/atlas-amr-ros2.git`), clean working tree, and zero tracked `__pycache__`, `.pyc`, `build/`, `install/`, or `log/` files (`.log` entries under `docs/results/` are historical M2–M6 validation logs).
  - Consistent evidence across `mission_logic.py`, `mission_manager.py`, `config/waypoints.yaml`, `m82_waypoints_verification.json`, `m86_nominal_*`, `m86_fault_*`, `m86_mission_trajectory.png`, and the 5-package regression suite (`99 tests, 0 errors, 0 failures, 5 skipped`).
  - Verified velocity ownership (`velocity_guard` sole `/cmd_vel` publisher, `velocity_smoother` sole `/cmd_vel_requested` publisher), sequential non-overlapping 3-station completion (`station_a -> station_b -> station_c`), aligned Gazebo GT accuracy (`0.1200–0.1298 m` XY `<= 0.25 m`, `0.0303–0.1978 rad` yaw `<= 0.25 rad`), confirmed timeout cancellation (`CANCELED` / `GOAL_TIMEOUT_CANCELED`), zero subsequent waypoint dispatch, and physical stopping (`|v|=0.0 m/s`, `|w|=0.0 rad/s`).
- **Known limitations:**
  - Motion-triggered AMCL `/amcl_pose` publication (`update_min_d = 0.10 m`, `update_min_a = 0.15 rad`) with `max_amcl_pose_age_s = 30.0 s` default; live localization freshness relies on continuous `map -> base_link` TF updates.
  - LiDAR minimum-range collision proxy (`min_scan_range_m = 0.3976 m`, `0` events `< 0.14 m`) rather than Gazebo contact-sensor verification.
  - Five skipped regression tests (`ament_cppcheck` in `amr_safety`, as `cppcheck` is not installed).
  - Simulation-only validation (no hardware).
  - Portfolio demo video deferred to M9.7 (`docs/images/m86_mission_trajectory.png` and `docs/images/m82_warehouse_stations.png` archived for M8).
- **Final status:** **M8 (`M8.1`–`M8.6`, `M8.G`) DONE**. Ready for M9 upon owner approval.

—

M9.1

DONE (2026-12-29, uncommitted).

- Created `src/amr_bringup/` (`ament_cmake` per `PROJECT_CONTEXT.md` §3):
  - `package.xml`, `CMakeLists.txt`, `launch/bringup.launch.py`, `test/test_bringup_launch.py`.
- Reuses verified component launches without duplicating Gazebo, `robot_state_publisher`, `velocity_guard`, lifecycle managers, or `rviz2`:
  - `mode:=description` → `amr_description/launch/display.launch.py` (`gui`, `rviz` forwarded; `use_sim_time=false`).
  - `mode:=mapping` → `amr_simulation/launch/simulation.launch.py` (`rviz:=false`, `world` forwarded) + `amr_safety/launch/safety.launch.py` (`use_sim_time:=true`, `guard_params_file`, `log_level`) + `amr_navigation/launch/mapping.launch.py` (`use_sim_time:=true`, `slam_params_file`) + optional single `rviz2` (`mapping.rviz`).
  - `mode:=navigation` → `amr_simulation/launch/simulation.launch.py` (`rviz:=false`, `world`) + `amr_navigation/launch/localization.launch.py` (`map`, `amcl_params_file`, `autostart`, `use_composition`) + `amr_navigation/launch/navigation.launch.py` (`cmd_vel_topic:=/cmd_vel_requested`, `launch_guard:=true`, `nav2_params_file`, `autostart`, `log_level`) + optional single `rviz2` (`navigation.rviz`).
  - `mode:=mission` → same as `navigation` + `amr_mission/mission_manager` **only** when `start_mission:=true` (`start_mission:=false` by default so launch never auto-dispatches a mission; `start_mission:=true` rejected outside `mode:=mission`).
- Headless WSL2 defaults: `mode:=navigation`, `gui:=false`, `rviz:=false`, `start_mission:=false`, `world:=warehouse`. Invalid modes rejected by both `choices` and explicit `ValueError`.
- Build & tests (`ROS_DOMAIN_ID=195`, 2 workers): `colcon build --symlink-install --parallel-workers 2 --packages-select amr_bringup` finished in `3.44 s`; `ros2 pkg prefix amr_bringup` → `/home/yash_surve/amr_ws/install/amr_bringup`; `ros2 launch amr_bringup bringup.launch.py --show-args` exposed all 14 arguments; `colcon test --packages-select amr_bringup --parallel-workers 2 --return-code-on-test-failure` passed **`22 tests, 0 errors, 0 failures, 0 skipped`** (`12` pytest cases + linters).
- Preliminary smoke tests (headless, isolated `ROS_DOMAIN_ID`/`GZ_PARTITION`, direct `rclpy` node/publisher checks):
  - `mode:=bogus`: rejected (`rc=1`).
  - `mode:=description`: `rc=0`, `[/joint_state_publisher, /robot_state_publisher]`, `0` survivors.
  - `mode:=mapping`: `[robot_state_publisher, ros_gz_bridge, slam_toolbox, velocity_guard]`, `/cmd_vel` sole publisher `['velocity_guard']`, `/cmd_vel_requested` pubs `[]`, `0` AMCL/Nav2/mission/RViz, `0` survivors (`rc=1` teardown message only from existing `world.launch.py` `on_exit=Shutdown()` adapter-shutdown race after SIGINT; all 6 processes exited cleanly and `velocity_guard` published shutdown zero `/cmd_vel`).
  - `mode:=navigation`: `rc=0`, full localization + Nav2 + `velocity_guard` stack, `/cmd_vel` sole publisher `['velocity_guard']`, `/cmd_vel_requested` sole publisher `['velocity_smoother']`, `0` SLAM/mission/RViz, `0` survivors.
  - `mode:=mission` (`start_mission:=false`): `rc=0`, identical to `navigation`, `0` `mission_manager` auto-launched, `/cmd_vel` sole publisher `['velocity_guard']`, `/cmd_vel_requested` sole publisher `['velocity_smoother']`, `0` survivors.
- Known limitations: `navigation.launch.py` does not expose a `guard_params_file` arg (so `guard_params_file` applies to `mapping` mode only until modified); `mapping` mode teardown shows the existing Jazzy `on_exit=Shutdown()` adapter-shutdown `rc=1` message after SIGINT; full repeated live integration/readiness/restart validation belongs to M9.2.
- No commits, pushes, or M9.2 work performed.

—

M9.2

DONE (2026-12-29, uncommitted).

- **Task 1 — Mapping shutdown race fixed (`src/amr_simulation/launch/world.launch.py`):**
  - Reproduced `mapping` teardown `rc=1` with `Cannot shutdown a ROS adapter that is not running`.
  - Root cause: `ExecuteProcess(..., on_exit=Shutdown())` emitted a second `Shutdown` event during an already-in-progress `SIGINT` teardown (after `LaunchService._shutdown()` set `context.is_shutdown = True`), racing with `launch_ros`'s `ROSAdapter.shutdown()`.
  - Minimal fix: registered `OnProcessExit` calling `_on_gazebo_exit(event, context)`, returning `None` when `context.is_shutdown` is already `True`, and returning `Shutdown(reason=f'Gazebo exited with code {event.returncode}')` otherwise (preserving unexpected crash/close shutdown and failure propagation; zero exception suppression).
  - Verified: `mapping` exited **`rc=0`** on repro and both restart cycles, with `velocity_guard` logging `Published shutdown zero /cmd_vel`.
- **Task 2 — Consistent `guard_params_file` forwarding (`src/amr_navigation/launch/navigation.launch.py`, `src/amr_bringup/launch/bringup.launch.py`, `src/amr_bringup/test/test_bringup_launch.py`):**
  - Exposed `guard_params_file` (default `<amr_safety>/config/guard.yaml`) in `navigation.launch.py` and forwarded it through `bringup.launch.py` across `mapping`, `navigation`, and `mission` modes. No safety thresholds modified; single `velocity_guard` instance preserved.
  - Verified live custom YAML (`diagnostics_rate_hz: 4.0`) in `navigation` cycle 3: `/velocity_guard` reported `diagnostics_rate_hz = 4.0` (`custom_guard_hz_matched: true`).
- **Tasks 3–5, 7 — Live isolation, clock/TF, safety ownership & 2× restart cycles (`docs/diagnostics/diag_m92_bringup_validation.py` → `docs/results/m92_modes_and_restarts.json`):**
  - `description` (×2): `rc=0`, `[/joint_state_publisher, /robot_state_publisher]`, `use_sim_time=false`, `base_link->laser_link` valid, `0` survivors.
  - `mapping` (×2): `rc=0`, `[robot_state_publisher, ros_gz_bridge, slam_toolbox, velocity_guard]`, `/clock` advancing, `use_sim_time=true`, `odom->base_link` + `map->odom` (sole `slam_toolbox`) + `base_link->laser_link`, sole `/cmd_vel` publisher `['velocity_guard']`, `/cmd_vel_requested` `[]`, idle max `0.0`, shutdown zero logged, `0` survivors.
  - `navigation` (×2 + custom guard): `rc=0`, full localization + Nav2 + `velocity_guard` stack, `/clock` advancing, `use_sim_time=true`, `map_server`/`amcl`/`controller_server` `active [3]` (note: `planner_server` and downstream nodes intentionally wait for `/initialpose` `map->odom` before completing activation), sole `/cmd_vel` publisher `['velocity_guard']`, sole `/cmd_vel_requested` publisher `['velocity_smoother']`, idle max `0.0`, shutdown zero logged, `0` survivors.
  - `mission` (`start_mission:=false`, ×2): `rc=0`, identical to `navigation`, `0` `mission_manager`, `0` goals dispatched, idle max `0.0`, shutdown zero logged, `0` survivors.
- **Task 6 — Mission readiness integration (`docs/results/m92_mission_readiness.json`):**
  - Scenario A (`start_mission:=false`): covered by `mission` cycles 1–2 (`0` goals dispatched, `0` `mission_manager`).
  - Scenario B (`start_mission:=true`, uninitialized AMCL): `0` goals dispatched, `WAIT_FOR_SERVER -> FAILED (READINESS_TIMEOUT:TF_UNAVAILABLE)`, `max_cmd_vel=0.0`, `shutdown_rc=0`, `0` survivors.
  - Scenario C (`mode:=mission start_mission:=true` via unified `amr_bringup`, initialized & converged AMCL via `/initialpose` + ordinary nudge `sigma_xy=0.2641 m, sigma_yaw=0.0889 rad`): `COMPLETED` (`run_id=20261229T151144Z_8c97825b`, `3/3 SUCCEEDED`, `retries=0`), aligned GT errors `station_a 0.1397 m / 0.1389 rad`, `station_b 0.1167 m / 0.1971 rad`, `station_c 0.1434 m / 0.0706 rad` (all `<= 0.25 m / 0.25 rad`), sole `/cmd_vel` publisher `['velocity_guard']` (`41/41` samples), final `/cmd_vel=[0.0, 0.0]`, `shutdown_rc=0`, `0` survivors.
- **Task 8 — Full 6-package build & regression suite (`ROS_DOMAIN_ID=230`, 2 workers):**
  - `colcon build --symlink-install --parallel-workers 2` finished in `4.00 s`.
  - `colcon test --parallel-workers 2 && colcon test-result --all --verbose` → **`Summary: 121 tests, 0 errors, 0 failures, 5 skipped`** (solely `ament_cppcheck` in `amr_safety`).
- **Known limitations:** `navigation`/`mission` cold-start probes without `/initialpose` leave `planner_server` and downstream nodes waiting for `map->odom` (expected behavior); `slam_toolbox` registers two internal `/tf` publishers on one node (no competing `map->odom` authority); fresh-overlay validation remains M9.3.
- No commits, pushes, or M9.3 work performed.

—

M9.3

DONE (2026-12-29, checkpoint `141bbd8`; M9.1/M9.2 baseline committed at `3f550ab`).

- **Task 1 — M9.1/M9.2 checkpoint committed:** `3f550ab` (`feat(bringup): unify launch modes and validate system integration`, not pushed).
- **Task 2–3 — Dependency & path audit + `rosdep check`:**
  - `rosdep check --from-paths src --ignore-src --rosdistro jazzy` → **`All system dependencies have been satisfied`**.
  - Zero hardcoded `/home/yash` references in source files across all 6 packages.
  - Added two missing manifest deps: `<exec_depend>rviz2</exec_depend>` in `src/amr_simulation/package.xml` and `<test_depend>rosgraph_msgs</test_depend>` in `src/amr_mission/package.xml`.
- **Task 4 — `cppcheck` investigation:**
  - Corrected prior note: `/usr/bin/cppcheck` **`2.13.0` IS installed**. The `5` skipped checks in `amr_safety` are skipped by **upstream ROS 2 Jazzy `ament_cppcheck`** itself (`Tests Skipped due to cppcheck 2.13.0 performance issues`).
  - Direct scan (`cppcheck --enable=warning,style,performance,portability --std=c++17 --library=googletest -I src/amr_safety/include src/amr_safety/src src/amr_safety/test --suppress=missingIncludeSystem --inline-suppr --error-exitcode=0`) reported **`0` errors, `0` warnings**. No tests disabled or weakened.
- **Task 5–6 — Isolated clean build & regression tests (`/tmp/atlas_m93_clean_ws`, main workspace untouched):**
  - Pre-build env clean (`AMENT_PREFIX_PATH=/opt/ros/jazzy`, `COLCON_PREFIX_PATH=""`, zero Atlas overlay).
  - `colcon list` discovered all 6 packages; `colcon build --symlink-install --parallel-workers 2` finished **`6/6` in `27.468 s`** (`0` errors, `0` warnings).
  - All 6 `ros2 pkg prefix` lookups resolved strictly under `/tmp/atlas_m93_clean_ws/install/<pkg>`.
  - `colcon test --parallel-workers 2 --return-code-on-test-failure` (`ROS_DOMAIN_ID=111`, `18.1 s`) → **`Summary: 121 tests, 0 errors, 0 failures, 5 skipped`** (solely upstream `ament_cppcheck` 2.13.0 skips; initial run on `ROS_DOMAIN_ID=236` hit FastDDS `0..232` port limit, re-run cleanly on `111`).
  - Per-package totals (incl. CTest wrappers): `amr_bringup 22`, `amr_description 11`, `amr_mission 38`, `amr_navigation 10`, `amr_safety 30 (5 skipped)`, `amr_simulation 10`.
- **Task 7 — Installed resource verification & isolated smoke test:**
  - `bringup.launch.py --show-args` succeeded; `0` missing URDF/world/map/YAML/launch/RViz resources; `velocity_guard` binary present; `mission_manager --help` exited `0`.
  - Headless `mode:=navigation` smoke test from isolated overlay (`ROS_DOMAIN_ID=112`): `exit_rc=0`, sole `/cmd_vel` `['velocity_guard']`, sole `/cmd_vel_requested` `['velocity_smoother']`, `0` survivors.
- **Task 8 — Summary & docs:** saved `docs/results/m93_clean_build_summary.json`; removed `/tmp/atlas_m93_clean_ws`; verified `/home/yash_surve/amr_ws/{build,install,log}` intact.
- No commits, pushes, or M9.4 work performed.

M9.4 — Benchmark data collected, acceptance PARTIAL (uncommitted)

- Confirmed M9.3 checkpoint `141bbd8`. [Protocol](docs/results/m94_protocol.json) and [results](docs/results/m94_benchmark_report.md) cover ten launches with fresh Gazebo, mission and AMCL state. All ten count. Compare the 90% mission result with the 80% target. Station visits were 28/30 planned, 28/29 dispatched, and 28/28 successful arrivals inside both tolerances. No retries, overlapping-goal observations, command ownership violations or LiDAR events below 0.14 m.
- Episode 07 failed with stale scan data and a canceled second goal. The GT end-window peak of 0.0908 m/s includes braking. Only 9/10 passed the full stop-window check. The minimum valid beam was 0.3703 m. Sampled geometry and scan measurements can miss physical contacts.
- F1 canceled its only goal, F2 rejected missing localization, and F3 stopped on stale input. Measured command-to-zero delay was 546.82 ms in the supplemental trial, followed by 590.35 ms to sustained GT settling. Preserve the pilot measurements and missing settling sample.
- Mean RTF 0.515 and peak sampled WSL memory 55.21%. Regression ran against a fresh isolated build of six packages using two workers. 116 passed and five upstream cppcheck checks skipped. All three plots inspected.
- Zero survivors. Graceful shutdown remains open after ep_10 lifecycle SIGKILL and four fault planner SIGABRT exits. [Shutdown evidence](docs/results/m94_shutdown.csv)
- Rebuild the evidence with `python3 docs/diagnostics/analyze_m94_benchmark.py`. The [README](README.md) includes the bounded, resumable collection commands.

—

M9.5

DONE (2026-12-29, uncommitted; M9.4 baseline committed at `c926640`, not pushed; M9.4 acceptance remains partial as originally recorded).

- **Task 1 — M9.4 baseline preserved:** committed `c926640` (`test(benchmark): record Atlas navigation and fault-response baseline`). Original `9/10` (`90.0%`) dataset untouched.
- **Task 2 — `ep_07` `SCAN_STALE` investigation (confirmed mechanism, suspected transient WSL2 CPU stall):**
  - `src/amr_safety/src/guard_logic.cpp:495` checks steady monotonic wall-clock `scan_age_s > 0.50 s` (`scan_timeout_s = 0.50 s`, `20 Hz` guard timer).
  - In `ep_07`, `velocity_guard` entered `FAULT (SCAN_STALE)` at `1798560472.015`, `controller_server` logged a missed loop `116 ms` later, and the guard recovered `0.99 s` later (`WAITING_FOR_FRESH_CMD -> NORMAL ZERO_CMD`).
  - M9.5 measured worst wall-time scan gaps even under light alternating motion: `A = 441.96 ms`, `B = 478.21 ms`, `C = 388.42 ms`, `D = 486.46 ms` — leaving only `13.5–58.0 ms` margin under `500 ms`.
  - **`scan_timeout_s` was NOT increased**; fail-safe stopping preserved.
- **Task 3 — Shutdown anomalies investigated:**
  - `ep_10` `lifecycle_manager` `SIGKILL (-9)`: upstream ROS 2 Jazzy `nav2_lifecycle_manager` exceeded the `10.0 s` `SIGTERM` grace window during concurrent shutdown (classified honestly as forced termination, not graceful; `0` survivors).
  - F2/F3 `planner_server` `SIGABRT (-6)`: upstream ROS 2 Jazzy `nav2_planner` / `class_loader` abort when `SIGINT` interrupts `planner_server` blocked inside `on_activate` waiting for `map->base_link` (uninitialized AMCL). Never occurred in `ep_01`–`ep_10` or any of the `12/12` M9.5 initialized trials.
- **Tasks 4–6 — Controlled A/B/C/D WSL2 performance trials (`docs/diagnostics/diag_m95_perf_trials.py` → `docs/results/m95_performance_trials.csv`, `m95_performance_summary.json`, `m95_performance_comparison.png`, `m95_performance_report.md`, `m95_stability_report.json`):**
  - Host: AMD Ryzen 5 5500U (6C/12T), `7619 MiB` WSL2 RAM / `2048 MiB` swap, Ubuntu 24.04.4 LTS (`6.6.87.2-microsoft-standard-WSL2`), WSLg active (`DISPLAY=:0`), `ogre2`.
  - Workload: 3 trials per config, 20 s steady-state alternating `±0.12 m/s` through `velocity_guard` after `/initialpose` and 7/7 active lifecycle nodes.
    - **A (Headless, RViz off):** mean RTF **`0.522`** (`SD 0.069`), `5.21 Hz` scan, worst gap `441.96 ms`, tree RSS peak `1018.1 MiB`, whole-WSL peak `3859.2 MiB`, tree CPU `553.1%`, `3/3 rc=0 / 0 surv`.
    - **B (Headless, RViz on):** mean RTF **`0.351`**, `3.50 Hz` scan, worst gap `478.21 ms`, tree RSS peak `1300.9 MiB`, whole-WSL peak `4022.8 MiB`, tree CPU `744.3%`, `3/3 rc=0 / 0 surv`.
    - **C (Gz GUI, RViz off):** mean RTF **`0.426`**, `4.25 Hz` scan, worst gap `388.42 ms`, tree RSS peak `1592.3 MiB`, whole-WSL peak `4266.6 MiB`, tree CPU `700.7%`, `3/3 rc=0 / 0 surv`.
    - **D (Gz GUI, RViz on):** mean RTF **`0.304`**, `3.03 Hz` scan, worst gap `486.46 ms`, tree RSS peak `1874.3 MiB`, whole-WSL peak `4414.7 MiB`, tree CPU `805.1%`, `3/3 rc=0 / 0 surv`.
  - `0` `SCAN_STALE` events, `0` controller missed-rate warnings, `12/12` exclusive `velocity_guard` `/cmd_vel` ownership, `12/12` shutdown zero logged, `12/12` `rc=0`, `0` survivors.
- **Tasks 7–8:** No production robot/nav/safety code modified (original M9.4 benchmark preserved untouched; no 10-episode rerun warranted). Recommended config: **Config A** (`mode:=navigation|mission gui:=false rviz:=false`) for reliable autonomy/benchmarks; **Config B** for interactive RViz demos.
- **Limitations:** Only Config A approaches the `PLAN.md` `0.55` RTF target (`0.522` mean, `2/3` trials `>= 0.55`); B/C/D fall below `0.55` on Ryzen 5 5500U WSL2. Simulation-only without contact sensors.
- No commits, pushes, or M9.6 work performed.

—

M9.6

DONE (2026-12-29, uncommitted; M9.5 committed at `423ff76`, not pushed).

- **Task 1 — M9.5 baseline preserved:** committed `423ff76` (`perf: characterize WSL2 simulation and scan watchdog performance`). Original M9.4 results untouched.
- **Tasks 2–7 — Documentation created / rewritten (zero source behavior changes):**
  - `README.md`: rewritten into a concise, engineering-focused GitHub README covering overview, image, objectives/status, capabilities, stack, architecture diagram, 6-package table, installation/build, unified bringup modes, safety mechanisms, M9.3 testing, M9.4 benchmark table (`9/10`, `28/30`, `28/29`, `0.1353 m`, `0.1302 rad`, `P95 0.1674 m`, `RTF 0.515`), M9.5 WSL2 A/B/C/D comparison (`0.522 / 0.351 / 0.426 / 0.304`), known limitations, roadmap link, future work, and author/Apache-2.0 acknowledgment (demo video clearly noted as planned for `M9.7`).
  - `docs/ARCHITECTURE.md`: verified 6-package layout, topic/service/action/QoS table, TF tree, SLAM/AMCL exclusivity, Nav2 lifecycle, simulation clock, and **8 Mermaid diagrams** (overall architecture, package deps, data flow, TF tree, launch modes, `velocity_guard` FSM, `mission_manager` FSM, mission sequence).
  - `docs/QUICKSTART.md`: reproducible setup, `rosdep`, 2-worker build/test (`ROS_DOMAIN_ID` `0..232`), all 4 bringup modes, AMCL init/convergence, clean shutdown, and troubleshooting table (zero hardcoded home paths).
  - `docs/RELEASE_READINESS.md`: completed milestones, partial M9.4 acceptance & open items, M9.7 demo tasks, and M9.G release gate requirements (no `v1.0.0` tag).
- **Task 8 — Presentation audit:** `4` docs checked, `9` Mermaid blocks (balanced fences), `0` broken internal links or missing images, `0` hardcoded `/home/yash` paths, `0` secret patterns, `git diff --check` clean.
- No commits, pushes, tags, or M9.7 work performed.

—

M9.7

DONE (2026-12-29; M9.6 committed at `d8110de`, demo guide/portfolio committed at `045fbde`, 54 s live demo video + thumbnail pushed at `8fc1597`).

- **Mermaid & link validation:** all `9` Mermaid blocks (`1` in `README.md`, `8` in `docs/ARCHITECTURE.md`) passed structural validation (`0` issues: valid headers, balanced `subgraph`/`end`, even quotes, no unquoted parens in node labels). Local `mmdc` is not installed, so **live visual rendering remains a quick manual check on GitHub web**. All `82` local links and image paths across `22` Markdown files resolved with **`0` broken**.
- **Demo guide, portfolio & interview prep:** `docs/DEMO_GUIDE.md` (`180 s` storyboard, 8 source-verified scenarios), `docs/PORTFOLIO.md` (5 ATS bullets, description/topics, LinkedIn draft, 60 s pitch, asset manifest), and `docs/INTERVIEW_GUIDE.md` (`32` Q&As).
- **Live recorded media (`libX11` `XGetImage` on WSLg, zero production source edits):**
  - 3 raw screenshots saved under `docs/assets/`: `m97_description_rviz.png` (`1200×800`), `m97_gazebo_warehouse.png` (`1000×845`), `m97_nav2_planning.png` (`1280×1108`).
  - `docs/assets/Atlas_AMR_Short_Demo.mp4` (`53.9 s`, `1280×720`, `30 FPS`, `H.264 avc1`, `2.22 MiB`) and `docs/assets/Atlas_AMR_Thumbnail.png` (`1280×720`, `120.6 KiB`) added to `README.md` (`8fc1597`).
  - Full `3.13 min` demo (`demo_output/Atlas_AMR_Demo.mp4`) and raw clips remain untracked locally (reproducible via `docs/diagnostics/record_m97_demo.py` and `build_m97_video.py`).
- **Repository audit:** `315` files audited — `0` suspicious filenames, `0` secret hits, `0` `/home/yash_surve` paths in `src/`.
- **M9.G verdict remains `CONDITIONAL`** (all historical limitations preserved; no `v1.0.0` tag, no visibility change).

—

M9.G

CONDITIONAL (2026-12-29, uncommitted; M9.7 committed at `045fbde`, not pushed, no release tag).

- **Checkpoint M9.7 committed:** `045fbde` (`docs: prepare Atlas portfolio and demonstration guides`, `6` files, `+323 / -2`).
- **Repository audit:** `304` tracked files, `0` build/temp artifacts, `0` secrets, `0` hardcoded `/home/yash` paths in `src/`, all `6` packages `Apache-2.0`, `0` broken links across `README.md` and `docs/*.md`, `9` Mermaid blocks structurally valid (live rendering pending manual check).
- **Final regression (`ROS_DOMAIN_ID=105`):** `rosdep check` satisfied; **incremental** `colcon build --symlink-install --parallel-workers 2` → `6/6` in `3.27 s` (reused existing `build/`/`install/`; `M9.3` `27.468 s` remains the verified fresh clean-build baseline); `colcon test` → **`121 tests, 116 passed, 0 errors, 0 failures, 5 skipped`** (upstream Jazzy `ament_cppcheck` 2.13.0).
- **Final runtime check (`docs/results/m9g_regression_mission.json`, `ROS_DOMAIN_ID=107`):**
  - Concurrent cold-start check proved `/cmd_vel_requested` ownership gate (`0` goals dispatched, `rc=0`, `0` survivors).
  - Sequential nominal `m9g_final`: **`COMPLETED`** (`3/3 SUCCEEDED`, `retries=0`, `overlap=0`, `69.492 s` sim / `119.903 s` wall, **`RTF = 0.58`**, `min_scan=0.3769 m`, GT errors `0.1454/0.0553`, `0.1192/0.2006`, `0.1706/0.1255`, `cmd_vel_ownership_ok=true`, final cmd/GT `0.0`, `shutdown_rc=0`, `0` survivors).
- **Created:** `docs/FINAL_RELEASE_AUDIT.md`, `docs/RELEASE_NOTES.md`, `docs/results/m9g_regression_mission.json`.
- **Retained open items (`CONDITIONAL` recommendation):** M9.4 `ep_07` `SCAN_STALE`, `ep_10` forced `lifecycle_manager` `SIGKILL`, F2/F3 `planner_server` `SIGABRT`, mean headless RTF `0.522` (`< 0.55`), `5` `ament_cppcheck` skips, simulation-only limits, and pending manual screenshots/demo video/Mermaid visual render check.
- No production source changes, push, or `v1.0.0` tag performed.


M2.4 follow-up — Gazebo viewer startup (2026-12-29)

- Start the simulation server first and attach one GUI after successful Atlas creation.
- Built and tested `amr_simulation` (9 tests passed). Isolated navigation launch showed one server, one viewer after spawn and `atlas` in the warehouse model list. The viewer parsed the Atlas sensor description. Headless launch also spawned Atlas.
- Verified `mode:=navigation gui:=true rviz:=true` on WSL2. One Gazebo window showed Atlas in the center aisle and listed `atlas` in the Entity Tree.
- The GUI test harness timed out matching the viewer process name. Signaling the isolated viewer directly triggered launch shutdown. Both test sessions cleared. Headless shutdown during Nav2 activation logged lifecycle errors.

Task ID:

Expected behavior:

Exact command:

Actual output/error:

Minimal reproduction:

Diagnostic hypothesis:

One next diagnostic:

Impact on acceptance:

Resolution / evidence:

Change-control checklist

Before changing a design contract, record proposed change, rationale, affected packages/topics and tests; ask owner to approve major changes. Maintain a single source of truth. Do not mark any task completed when only planned. Do not implement this project until asked.
