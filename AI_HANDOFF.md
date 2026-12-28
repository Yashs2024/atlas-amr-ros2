# Atlas AMR — AI Handoff

Current task: M2 and M2.G complete; owner-authorized checkpoint pending (2026-12-28).

Completed:
- ROS 2 Jazzy environment verified.
- Gazebo and RViz2 working.
- SLAM Toolbox and Nav2 installed.
- amr_description package built successfully.
- M1.2 geometry and materials retained. The pedestal is part of chassis_link.
- M1.3 verified the existing _joints(urdf_root) fix and corrected the parent/child
  comparison. The chassis inertial origin is now (-0.045, 0, 0.09) m.

M1.3 evidence (clean Jazzy shell, only the Atlas overlay for local package lookup):
- Xacro expanded and check_urdf parsed base_link with five direct children.
- colcon build and colcon test each finished one package, amr_description.
- All 8 pytest cases passed. colcon test-result --verbose counted 9 results
  including the CTest wrapper, with 0 errors, 0 failures and 0 skipped.
- Visual and collision geometry matched. Wheel separation is 0.34 m, both
  axes are +Y, wheels and caster touch z=0, and chassis clearance is 0.03 m.
- Total mass is 5.00 kg. Composite centre of mass is (-0.0389, 0, 0.0881) m.
- TASKS.md contains the commands, negative checks and results. Changes are
  uncommitted pending owner approval.

M1.4 and M1.5 evidence:
- Added launch/display.launch.py and rviz/description.rviz.
- The launch expands amr.urdf.xacro, wraps it as a String ParameterValue and
  launches robot_state_publisher with use_sim_time false.
- gui:=true/false selects joint_state_publisher_gui/joint_state_publisher.
- rviz:=true/false controls RViz2.
- Updated package.xml and CMakeLists.txt for launch/RViz dependencies and installs.
- The RViz transformer configuration was corrected to use
  rviz_default_plugins/TF; camera fields were removed from the transformer.
- Clean Jazzy build passed; package prefix resolved to
  /home/yash_surve/amr_ws/install/amr_description.
- Clean test passed: all 8 URDF pytest cases and the CTest wrapper passed.
- An isolated gui:=false rviz:=false launch showed exactly one
  /robot_state_publisher and one /joint_state_publisher, with no /rviz2 node.
- An isolated gui:=true rviz:=false launch showed exactly one GUI joint
  publisher and one robot_state_publisher.
- use_sim_time was false for robot_state_publisher and both joint publisher modes.
- The owner-verified GUI showed the Atlas model, sliders, base_link fixed frame,
  Grid, RobotModel and TF displays.
- tf2_echo verified base_link -> laser_link at z=0.220 m and
  base_link -> left_wheel_link at y=+0.170 m, z=0.050 m.
- view_frames produced docs/images/frames_2026-12-27_20.55.43.pdf and
  docs/images/frames_2026-12-27_20.55.43.gv.
- The TF graph has base_link as root and all five description links as direct
  children, with approximately 10.267 Hz for moving wheel transforms.

Resolved issues:
- Duplicate/stale robot_state_publisher processes were stopped and the launch
  now has only one RSP node for each gui branch.
- The RViz YAML transformer was changed to the Jazzy TF FrameTransformer and
  its incompatible camera fields were removed.

Interactive verification command:
source /opt/ros/jazzy/setup.bash
source /home/yash_surve/amr_ws/install/setup.bash
ros2 launch amr_description display.launch.py gui:=true rviz:=true

Design: Gemini reviewed.
Engineering: Claude reviewed.
Approved specifications: PROJECT_CONTEXT.md.

Remaining M2 review requirements:
- Record acceleration limits, pitch under acceleration and braking,
  and caster contact during pitch.

M2.1 evidence:
- Verified M1 checkpoint commit 145c5ff.
- Created the amr_simulation ament_cmake package.
- Added empty_warehouse.sdf with a 1 ms physics step, ground plane,
  directional lighting, Physics, UserCommands and SceneBroadcaster systems.
- Added world.launch.py with gui:=true/false and no Atlas model.
- Clean Jazzy build with two workers passed for amr_description and
  amr_simulation. ros2 pkg prefix amr_simulation resolved to
  /home/yash_surve/amr_ws/install/amr_simulation.
- gz sdf parsing/check passed.
- amr_simulation tests passed: 17 tests, 0 errors, 0 failures.
- gui:=false launched the installed world and produced active world clock,
  scene, pose and stats topics. Stats showed real-time-factor near 1.

M2.2 evidence:
- Added optional amr.gazebo.xacro and included it behind gazebo:=false default.
- Plain M1 and gazebo:=true expansions both pass check_urdf.
- Gazebo-enabled SDF passes gz sdf --check.
- Verified Harmonic DiffDrive and JointStatePublisher parameter names against
  installed Jazzy/Nav2 examples and a live spawned model.
- DiffDrive preserves 0.34 m separation, 0.05 m wheel radius, ±0.25 m/s linear
  limit, ±0.8 rad/s angular limit and proposed ±0.5 m/s² linear acceleration.
- Converted fixed-joint lumping, wheel inertia, wheel +Y axes and collision
  geometry were inspected.
- Headless Atlas spawn succeeded and settled near z=0 with no repeated falling
  or bouncing. Native joint-state and odometry topics were active.
- M1 pytest and amr_description/amr_simulation package tests passed.

GUI verification commands:
Terminal 1:
source /opt/ros/jazzy/setup.bash
source /home/yash_surve/amr_ws/install/setup.bash
ros2 launch amr_simulation world.launch.py gui:=true

Terminal 2:
source /opt/ros/jazzy/setup.bash
source /home/yash_surve/amr_ws/install/setup.bash
xacro $(ros2 pkg prefix amr_description)/share/amr_description/urdf/amr.urdf.xacro gazebo:=true >/tmp/atlas-m22-gazebo.urdf
ros2 run ros_gz_sim create -world empty_warehouse -file /tmp/atlas-m22-gazebo.urdf -name atlas -x 0 -y 0 -z 0

M2.3 evidence:
- Live Gazebo topics/types verified: /clock (gz.msgs.Clock),
  /model/atlas/cmd_vel (gz.msgs.Twist), /model/atlas/odometry
  (gz.msgs.Odometry), /model/atlas/tf (gz.msgs.Pose_V),
  /model/atlas/joint_states (gz.msgs.Model).
- Added config/bridge.yaml with the five requested ROS/Gazebo topic mappings.
- Gazebo TF payload contains only odom -> base_link.
- Clean Jazzy two-worker build passed for amr_description and amr_simulation.
- M1 pytest passed 8/8; amr_simulation linters passed 4/4; no failures.
- Standalone parameter_bridge published exactly one publisher each on /clock,
  /odom, /tf and /joint_states, and subscribed to /cmd_vel. Gazebo subscribed
  to /model/atlas/cmd_vel. No robot_state_publisher was active.
- /clock advanced; /odom frames were odom/base_link; joint states included
  both wheels; tf2_echo odom base_link resolved.
- Simulation-only command test: 0.05 m/s at 10 Hz for 1.5 s, followed by
  explicit zero Twist. Final x was 0.0889 m and final linear/angular twist zero.

M2.4 evidence:
- Added launch/simulation.launch.py and rviz/simulation.rviz.
- The launch reuses world.launch.py, bridge.yaml and the gazebo:=true Xacro.
- It starts Gazebo, one ros_gz_bridge, one robot_state_publisher and one
  Atlas spawn with use_sim_time=true. gui and rviz switches work independently.
- No joint_state_publisher or joint_state_publisher_gui is launched.
- Spawn waits for /world/empty_warehouse/clock and then spawns atlas once
  from /robot_description with renaming disabled.
- Clean Jazzy build passed for amr_description and amr_simulation.
- M1 pytest passed 8/8; amr_simulation tests passed 4/4.
- Integrated gui:=false rviz:=false launch showed exactly one bridge and RSP.
- /clock, /odom and /joint_states advanced/published. /tf showed separate
  odom->base_link bridge and robot_state_publisher authorities, with no
  duplicate edge from two nodes.
- view_frames produced docs/images/frames_2026-12-28_09.41.45.pdf and .gv.

Manual integrated launch commands:
source /opt/ros/jazzy/setup.bash
source /home/yash_surve/amr_ws/install/setup.bash
ros2 launch amr_simulation simulation.launch.py gui:=true rviz:=true

Headless verification:
ros2 launch amr_simulation simulation.launch.py gui:=false rviz:=false

ROS graph checks:
ros2 node list
ros2 topic echo /clock --once
ros2 topic echo /odom --once
ros2 topic echo /joint_states --once
ros2 topic echo /tf --once
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser_link
ros2 run tf2_ros tf2_echo base_link left_wheel_link
ros2 run tf2_tools view_frames

M2.5 evidence:
- Clean two-worker build passed amr_description and amr_simulation.
- Existing regressions passed, 18 results, zero errors/failures/skips after retrying
  xmllint with network access for its schema download.
- Bounded direct commands reached ±0.15/±0.25 m/s and ±0.5/±0.8 rad/s.
- Keyboard teleop through a pseudo-terminal verified i/comma/j/l and k stops.
  First forward attempt was missed during discovery; the settled repeat passed.
- Explicit zero holds stopped motion. Final odometry and wheel rates were zero.
- Measured ramp fits approximately ±0.5 m/s² and ±1.5 rad/s² agree with config.
- Final direct-sequence odom/world error 4.194 mm and 0.001169 rad.
  Instantaneous XY discrepancy peaked at 12.14 mm with asynchronous sampling.
- Small translation during spins indicates contact drift/slip absent from odometry.
- Peak sampled pitch 0.00005655 degrees, chassis clearance >=0.02999982 m.
  Geometric caster/wheel heights showed no sampled lift or grounding. Contact
  forces and events between samples were not measured.
- TF retained odom -> base_link -> all five children; clock never went backwards.
- Approved geometry/limits needed no confirmed bug fix.
- Full values, caveats and commands are in TASKS.md; phase-labelled measurements
  are in docs/results/m25_motion_2026-12-28.csv. Raw temporary logs/scripts are
  in /tmp/atlas-m25.ziHvLkar. No video captured.

Shutdown evidence: final zero was verified before stopping the isolated launch and diagnostic bridge. RSP and bridges exited cleanly. Gazebo exceeded the launch SIGINT grace period and required SIGTERM (exit -15).

M2 conditional investigation (Hydrogen, 2026-12-28 — see `ai_reviews/HYDROGEN_M2_INVESTIGATION.md`):
- Re-analyzed `docs/results/m25_motion_2026-12-28.csv` and `/tmp/atlas-m25.ziHvLkar/{raw,teleop_raw}.json` via `docs/diagnostics/analyze_m25_csv.py`: confirmed 0.000–0.001% straight error, +0.37–0.48% original scripted spin error, and +8.93–10.294% (`eff_sep = 0.375 m`, 0 mm drift) on the original keyboard spins.
- New 3x CCW + 3x CW 360° rotations (`docs/diagnostics/diag_360_rotations.py`, `docs/results/m2_360_rotations_summary.csv`) with timestamped `PoseArray` ground truth showed consistent -0.244% to -0.296% over-rotation (`eff_sep ≈ 0.3391 m`, `21.5–22.2 mm` XY orbit span) rather than the +10.294% under-rotation.
- Command comparison (`docs/diagnostics/diag_cmd_comparison.py`, `docs/results/m2_cmd_comparison_summary.csv`) proved scripted 20 Hz, scripted 1-shot, and `teleop_twist_keyboard` behave identically before linear motion (-0.248%/-0.262%) and shift identically after linear motion (-1.10% to -1.53%), ruling out command frequency/source.
- Straight 2 m, combined, and over-limit suite (`docs/diagnostics/diag_motion_suite.py`, `docs/results/m2_motion_suite_summary.csv`) passed 2 m straight (1.921 m fwd / 2.00025 m rev, 0.000 m local error) and clamping (`±0.250 m/s`, `±0.800 rad/s`), while combined arcs hit -2.611% yaw / 22.98 mm XY error (`comb_025_p08`) and -2.088% / 20.52 mm (`comb_015_m05`).
- Shutdown testing (`m2_shutdown_cycles.csv`, `m2_pgroup_shutdown_cycles.csv`) confirmed A1: PID-only `SIGINT` leaves orphan `gz sim` processes in 6/6 cycles (1 headless, 3 GUI) after `SIGTERM`, whereas process-group `SIGINT` exits cleanly in 6/6 cycles (`0.27 s` / `0.77–0.92 s`).
- Measured `/joint_states` at 990.01 Hz sim (ignoring `<update_rate>25</update_rate>`), `/odom` at 25.00 Hz sim, RTF 0.9725–1.0006, and peak pitch 0.000057°.
- `docs/diagnostics/diag_wheel_physics_scratch.py` (`m2_scratch_wheel_physics_summary.csv`) halted incomplete (0 motion/contacts due to `/model/atlas/cmd_vel` and scoped contact-topic mismatch); narrow 4 mm cylinder, friction, and caster force remain unproven.
- Production URDF, launch files, plugins, and Git commits were left untouched.

M2 A1 shutdown verification (2026-12-28)
- world.launch.py now starts Harmonic gz sim directly using ExecuteProcess with
  shell=False. simulation.launch.py includes this launch in both modes.
- PID-only SIGINT passed 3/3 headless (0.215 s each) and 3/3 GUI
  (1.168, 0.818, 0.667 s). Process-group SIGINT with PTY stdin passed
  headless (0.215 s) and GUI (0.619 s). RViz was disabled for every cycle.
- Atlas spawned and the world clock published in each run. All eight launches
  returned 0 within 12 s, with zero escalations and zero survivors on session
  and partition checks. TASKS.md records the harness and delayed recheck.
- Clean Jazzy two-worker build passed both packages. All 18 regression results
  passed, including simulation lint. Owner requested no commit.

M2 A/B wheel-width scratch experiment (2026-12-28):
- Script: `docs/diagnostics/diag_ab_wheel_width.py` (scratch URDFs in `/tmp/atlas_ab_scratch`; diff verified only the two wheel `<collision><cylinder length>` lines changed from `0.035` to `0.004` m). No production files modified, no contact sensors or sphere collisions added.
- Verified production `bridge.yaml` used for `/clock`, `/cmd_vel`, `/odom`, `/tf`, `/joint_states`; separate `PoseArray` ground-truth bridge (`atlas` index 1) provided timestamped poses. Actual movement asserted on every maneuver; completed in `256.4 s` with `0` surviving processes.
- Results: `docs/results/m2_ab_wheel_width_summary.csv` and `docs/results/m2_ab_wheel_width_timeseries.csv`.
  - Preconditioning (`pre_ccw_4s`/`pre_cw_4s`, `precond_fwd`/`precond_rev`): straight `0.00000 m` error on both.
  - 360° spins (2x CCW, 2x CW, post-preconditioning): A (`35 mm`) `-0.250%` to `-0.286%` yaw (`eff_sep = 0.33903–0.33915 m`), `9.90–11.73 mm` drift, `21.5–21.7 mm` span; B (`4 mm`) `-0.003%` to `+0.008%` yaw (`eff_sep = 0.33999–0.34003 m`), `1.08–1.32 mm` drift, `2.49–2.54 mm` span.
  - Combined arcs: A reached `-2.064%` yaw / `11.44 mm` XY (`comb_015_p05`) and `-1.907%` / `30.30 mm` (`comb_015_m05`); B stayed within `±0.161%` yaw and `0.81–2.90 mm` XY error across all four combined arcs.
  - Stability identical: peak pitch `0.000057°` (A) vs `0.000056°` (B), chassis `>= 0.02999982 m`, caster/wheel bottoms within `1.49e-7 m` of floor.
- Trade-off: `4 mm` collision ends `15.5 mm` inside each visual wheel face (`0.035 m` visual retained), so grazing contacts could visually overlap by up to `15.5 mm`, and `test_urdf.py`'s exact visual/collision match assertion would need an explicit exception if adopted.
- Caveat: Neither A nor B reproduced the earlier M2.5 `+10.294%` event; A/B still shows a clear, repeatable ~`9–95x` reduction in yaw error and ~`9x` reduction in XY drift/span on the tested maneuvers.

C1 production validation:
- Added parameterized wheel_collision_width=0.004 m for gazebo:=true; visual
  wheel width remains 0.035 m and gazebo:=false retains original 0.035 m collision.
- test_urdf.py expands and validates both default and Gazebo-enabled variants,
  including the intentional 35 mm visual / 4 mm Gazebo collision difference.
- Clean two-worker build passed amr_description and amr_simulation.
- Default/Gazebo check_urdf and Gazebo gz sdf --check passed.
- 9 URDF pytest cases and 4 package lints passed; 19 test results, zero failures.
- Integrated headless spawn succeeded; odom/joint state remained stationary and
  no additional joint publishers appeared.
- The 4 mm result leaves a 15.5 mm per-face visual/collision mismatch.
- The original 10.294% yaw event was not reproduced; its exact root cause remains
  unconfirmed. A/B evidence is in docs/results/m2_ab_wheel_width_summary.csv.

JointStatePublisher frequency investigation (2026-12-28):
- Verified the C1 4 mm Gazebo collision implementation and 19 test baseline.
- Checked installed Harmonic examples and plugin XML: `<update_rate>` is a
  supported-looking parameter used by Jazzy packages.
- Live test changed only `<update_rate>` from 25 to 30 Hz, rebuilt and launched.
  ROS `/joint_states` remained around 780–825 Hz rather than 30 Hz.
- Reverted the tag to the existing 25 Hz configuration. No custom throttler,
  bridge change or 1 ms physics-timestep change was introduced.
- A 3-second 0.05 m/s command moved Atlas to x≈0.12965 m; explicit zero left
  odom twist at zero. odom -> base_link and base_link -> wheel TF remained valid.
- Conclusion: this Harmonic 8.11.0 plugin/installation ignores the requested
  update rate for this model; 30–50 Hz is not achievable with a simple supported
  plugin setting here. Retain existing configuration and document limitation.

Final production acceptance (2026-12-28)
- Fresh clean Jazzy two-worker build passed both packages. All 19 test results
  passed, including 9 URDF cases and simulation lint.
- Default expanded model matches M1 checkpoint 145c5ff. Gazebo mode uses 4 mm
  collision cylinders, retaining 35 mm visuals and the default 35 mm collision.
  Geometry, inertia and mass were verified. Both URDFs and converted SDF passed.
- Completed bounded production run passed ≤1% distance and ≤2% yaw criteria.
  Maximum errors were 0.3540% distance and 0.5254% yaw. Straight runs measured
  1.99500 m forward and 2.00100 m reverse. Over-limit commands clamped to
  ±0.25 m/s and ±0.8 rad/s. Every explicit stop settled to zero.
- Peak sampled pitch 0.00005632 degrees, chassis clearance >=0.029999817 m.
  Geometric collision heights showed no sampled lift or grounding.
- GUI+RViz launch, TF integrity and publisher ownership were verified.
  PID-only and group SIGINT cleanup passed in 1.339 s and 1.712 s, with no
  escalation or survivors. Existing A1 cycles were reused as additional evidence.
- Initial GUI motion attempt hit its time bound and cleanup attempted to publish
  after rclpy shutdown. Final acceptance uses the completed headless repeat.
- Results and partial-run limitations are in TASKS.md and
  docs/results/m2_final_acceptance_{summary,timeseries}.csv, with runtime logs.
- The temporary ground-truth bridge required SIGINT to its exact child PID after
  its wrapper signal. Both diagnostic processes then exited.
- Joint-state frequency remains a known Harmonic limitation. Historical 10.294%
  yaw error remains unexplained and unreproduced. Narrow collision retains the
  approved 15.5 mm visual-face mismatch.

Next action:
M2 and M2.G are complete and owner-approved. Controlled-motion video was
manually recorded. The historical +10.294% yaw event remains a documented
unresolved anomaly, not a confirmed root-cause fix. The joint-state frequency
limitation and GUI timeout are accepted. Create the authorized M2 checkpoint;
do not push or start M3.
