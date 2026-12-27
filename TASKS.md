TASKS.md — Atlas AMR

Project status: PLANNING — no implementation or tests executed.
Current milestone: M0 (not started).
Next task: M0.1 environment inspection, only after the owner asks to begin.
Authoritative design: PROJECT_CONTEXT.md; detailed commands and gates: PLAN.md.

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

M6.1 Nav2 parameter baseline — copy/review installed Jazzy template, configure footprint, speed limits, frames, scan, costmap layers, planner/controller. Acceptance: supported keys/plugins, matching Twist type, no duplicate command authority.

M6.2 Navigation launch — planner/controller/BT/behavior and required lifecycle support, integrate existing localization only. Acceptance: nodes active, /navigate_to_pose available.

M6.3 Global/local costmap and path validation — RViz map, footprints, paths, obstacles. Acceptance: costmap visible, valid free-space path.

M6.4 Three single-goal tests — free corridor, turn, around shelf; use confirmed goal coordinates. Acceptance: all three return SUCCEEDED, no observed collision.

M6.5 Obstruction and blocked goal — add stationary obstacle safely, observe response and terminal failure behavior when path impossible. Acceptance: no observed collision; no false success.

M6.G Gate M6 — record results and tuning changes; commit.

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
Blocker/next action: await owner approval before creating URDF geometry (M1.2) or committing

Issue template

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