# Atlas AMR — AI Handoff

**M9.7 is complete (live demo video & 3 screenshots recorded, `8fc1597` pushed); M9.G Final Release Audit remains `CONDITIONAL` (2026-12-29, `85a8fe7`; no `v1.0.0` tag, no repository visibility change).** M9.6 at `d8110de`; M9.5 at `423ff76`; M9.4 original baseline at `c926640`; M9.3 at `141bbd8`; M9.1/M9.2 at `3f550ab`; M8 at `8060bab`.

M9.7 final audit (2026-12-29): `9/9` Mermaid blocks structurally valid (`0` issues; live GitHub render check pending manually, `mmdc` absent), `82/82` local links/images valid (`0` broken), `315` files audited (`0` secrets, `0` build/temp files, `0` `/home/yash_surve` paths in `src/`). Committed M9.7 portfolio screenshots (`docs/assets/m97_*.png`), reusable demo scripts (`docs/diagnostics/record_m97_demo.py`, `build_m97_video.py`), and updated `TASKS.md`, `RELEASE_READINESS.md`, `RELEASE_NOTES.md`, and `AI_HANDOFF.md`. `demo_output/` (full `3.13 min` video, raw clips, logs) stays untracked locally.

Final audit: [docs/FINAL_RELEASE_AUDIT.md](docs/FINAL_RELEASE_AUDIT.md) · Draft notes: [docs/RELEASE_NOTES.md](docs/RELEASE_NOTES.md). All software/build/test/runtime gates pass (`121` tests: `116` passed, `5` upstream skips; `m9g_final` `3/3 SUCCEEDED`, `RTF 0.58`, `0` survivors; `M9.G` `3.27 s` build was incremental — `M9.3` `27.468 s` remains the clean-build baseline). Retained open items: M9.4 `ep_07` `SCAN_STALE`, `ep_10` `SIGKILL`, F2/F3 `planner_server` `SIGABRT`, M9.5 headless mean RTF `0.522 < 0.55`, simulation-only & `velocity_guard` `SIGKILL` crash limitation (DiffDrive retains last command, `0.09120 m` drift in `0.6 s`), and pending manual video/3 screenshots/Mermaid visual check.

Key M9.5 finding: even headless Config A (`mean RTF 0.522`) sees wall-time scan gaps up to `441.96 ms` against the `500 ms` steady-clock `scan_timeout_s` (`486.46 ms` in Config D with Gazebo GUI + RViz). `scan_timeout_s` was NOT increased. Recommended launch: Config A (`gui:=false rviz:=false`) for benchmarks/reliability; Config B (`gui:=false rviz:=true`) for interactive demos. [M9.5 report](docs/results/m95_performance_report.md)

All three deliberate faults ran separately. Preserve the original fault CSV and use F2_repeat for observed GT motion and F3_repeat for speed windows. Configured watchdog 500 ms, decision command age 545.075 ms, zero observed 546.82 ms after last request, physical settling 590.35 ms after zero. Internal processing latency is unresolved at callback resolution. Episode 10 required a lifecycle manager kill on shutdown. F2 and F3 planner exits included SIGABRT. Zero remaining processes. [Shutdown audit](docs/results/m94_shutdown.csv)

Clean two-worker build and regression run covered six packages with 116 passed and 5 upstream skips. The diagnostic runner resumes by ID. Use `python3 docs/diagnostics/analyze_m94_benchmark.py` from the root for offline analysis. The owner retains gate approval.

Correction: `cppcheck 2.13.0` **is** installed at `/usr/bin/cppcheck`. The 5 skipped `amr_safety` `ament_cppcheck` checks are skipped by upstream ROS 2 Jazzy (`cppcheck 2.13.0` performance issues); direct `cppcheck --library=googletest` reports 0 errors / 0 warnings.

Known M8 limitations:
- AMCL publishes `/amcl_pose` only on `/initialpose` or motion `>= update_min_d (0.10 m)` / `update_min_a (0.15 rad)`; `mission_manager` defaults `max_amcl_pose_age_s` to `30.0 s` and relies on continuous `map -> base_link` TF freshness.
- Collision checks use a LiDAR minimum-range proxy (`min_scan_range_m`, threshold `0.14 m`) rather than Gazebo contact sensors.
- Five regression tests are skipped solely from `ament_cppcheck` in `amr_safety` (`cppcheck` not installed).
- Simulation-only validation; portfolio demo video is deferred to M9.7.

Both scan sources rejected the 0.22 m laser at a 0.0 m maximum height. The reproducer returned SUCCEEDED 1.3599 m from the goal with 0.1969 rad yaw error. Setting both scan maxima to 2.0 m restored marking and reduced the original route errors to 0.1000 m and 0.1950 rad. Fresh-spawn XY/yaw errors reached 0.1274 m / 0.1928 rad without the box, 0.1497 m / 0.0768 rad with it preplaced and 0.1663 m / 0.1654 rad with insertion during motion.

Retain the excluded lifecycle failure and canceled G3 setup when evaluating repeatability. Contact checks use sampled Gazebo geometry with a 0.476 s gap around insertion. RViz previously aborted during teardown and exited cleanly on one bounded retry. The manual screenshot remains outstanding. [Evidence and limitations](docs/results/m64_t6/report.md)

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

M3.1 LiDAR sensor integration (2026-12-28, uncommitted):
- Design note: `ai_reviews/GEMINI_M3_DESIGN.md` placed `gz-sim-sensors-system` only in `warehouse.sdf` (M3.3); to satisfy `TASKS.md` M3.1 (live native scan without creating `warehouse.sdf`), `gz-sim-sensors-system` (`<render_engine>ogre2</render_engine>`) was added to `src/amr_simulation/worlds/empty_warehouse.sdf`.
- Added optional `gpu_lidar` (`atlas_lidar`) to `src/amr_description/urdf/amr.gazebo.xacro` (`gazebo:=true` only) on `laser_link`: `360` samples, `±3.141593 rad`, `10 Hz`, `0.12–8.0 m` (`0.01 m` res), Gaussian noise `0.01 m`, `/model/atlas/scan`, `gz_frame_id=laser_link`, `visualize=false`.
- Extended `src/amr_description/test/test_urdf.py` (`test_gazebo_lidar_sensor`). Clean Jazzy two-worker build, `check_urdf` (both variants), `gz sdf --check` (model + world), and `colcon test` (`20` tests, `0` failures) passed.
- Bounded native smoke test (`docs/diagnostics/diag_m31_native_lidar.py`, `docs/results/m31_native_lidar_smoke.csv`) with temporary static boxes (`+X` at `2.00 m`, `+Y` at `1.50 m`) verified `15` native `/model/atlas/scan` scans: `frame_id=laser_link`, `count=360`, `0.100 s` steady interval (`10.123 Hz` incl. first sample), `+X` mean `2.0003 m`, `+Y` mean `1.4972 m`, `-Y/-X=Infinity`, `0` NaNs, and `0` surviving processes after `SIGINT`.

M3.3 warehouse environment (2026-12-28, uncommitted):
- Created `src/amr_simulation/worlds/warehouse.sdf` (`8 × 6 m` interior, 9 static primitives, `Sensors`/`ogre2`, `<cast_shadows>false</cast_shadows>`), preserving `empty_warehouse.sdf` untouched.
- Parameterized `world` (`warehouse`|`empty_warehouse`, default `warehouse`) in `world.launch.py` and `simulation.launch.py` (preserving `gui`, `rviz`, `shell=False` shutdown, dynamic clock wait and spawn).
- Clearances: central `2.10 m`, N/S corridors `1.35 m`, cross-aisle `1.20 m`, west `1.30–1.80 m`, east `1.60–2.20 m`, spawn `(0,0,0)` `1.05 m` from `shelf_south`.
- `gz sdf --check` (both worlds), clean two-worker build, and `colcon test` (`20` tests, `0` failures) passed.
- Smoke test (`docs/diagnostics/diag_m33_warehouse_smoke.py`, `docs/results/m33_warehouse_smoke.csv`): single publisher on `/clock`, `/odom`, `/joint_states`, `/scan`, `/tf_static` (2 on `/tf`); `frame_id=laser_link`, `count=360`, `10.000 Hz`, `0` NaNs; `+X=4.0021 m`, `-X=3.9999 m`, `+Y=3.0043 m`, `-Y=1.0478 m`; RTF `0.5999` (with a separate pre-existing `empty_warehouse` GUI session running on the host). `warehouse` launch exited `rc=0` in `5.724 s`.
- Manual launch: `ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=true rviz:=true` (or `gui:=false rviz:=true`; M2 regression: `world:=empty_warehouse`).

M3.G closure (2026-12-28):
- Owner confirmed a successful manual warehouse corridor loop (recorded as owner-reported evidence, separate from automated measurements) and accepted the documented GUI performance limitation (`RTF 0.4987`, `4.987 Hz` wall scan rate with Gazebo GUI + RViz2 enabled).
- Measured automated evidence: `20` passing tests; `937` valid `/scan` messages (`360` ranges, `laser_link`, `10.000 Hz` sim, `0` NaNs); GUI-off `RTF 0.7503` / `806672 KiB` peak summed RSS / `0.416 s` shutdown; GUI-on `RTF 0.4987` / `1399500 KiB` / `0.869 s`; cardinal means within `±0.05 m`; `1.00830 m` move shifted East/West/North correctly.
- Documented limitations: per-message TF publisher-GID attribution was unavailable in the installed Jazzy `rclpy` diagnostic API (ownership supported by live graph, parent frames, and config); `scan_time`/`time_increment` are `0.0` on bridged `/scan`.
- Owner authorized checkpoint commit: `feat(perception): integrate lidar and warehouse simulation`.

M4.1 amr_navigation & SLAM Toolbox setup (2026-12-28, uncommitted):
- Verified all `ai_reviews/GEMINI_M4_DESIGN.md` keys against installed Jazzy `slam_toolbox` (`mapper_params_online_async.yaml` and `online_async_launch.py`).
- Created `src/amr_navigation` (`package.xml`, `CMakeLists.txt`, `config/slam.yaml`, `launch/mapping.launch.py`, `maps/.gitkeep`, `rviz/.gitkeep`). Standalone launch starts only `slam_toolbox` lifecycle node (`autostart=true`, `use_sim_time=true`, `odom`/`map`/`base_link`, `/scan`, `0.05 m/cell`).
- Clean Jazzy two-worker build and `colcon test` passed (`28` total results, `0` failures).
- Smoke test (`docs/diagnostics/diag_m41_slam_smoke.py`, `docs/results/m41_slam_smoke.json`): `/slam_toolbox` `active [3]`, `/scan` QoS matched (`BEST_EFFORT`/`VOLATILE`), sole `/map` publisher (`RELIABLE`/`TRANSIENT_LOCAL`, `161×106` cells, `0.05 m`, `1514` known), `map -> odom` TF resolved, zero duplicate sim/RSP nodes, clean `SIGINT` shutdown (`0.616 s`/`0.368 s`, `0` survivors).

Next action:
Owner review of M4.1 before M4.2 (`rviz/mapping.rviz` and dynamic map-update verification). No map saved, no AMCL/Nav2, no commit.

M3.2 LaserScan ROS-Gazebo bridge (2026-12-28, uncommitted):
- Appended `/scan` ↔ `/model/atlas/scan` `GZ_TO_ROS` entry to `src/amr_simulation/config/bridge.yaml`: `sensor_msgs/msg/LaserScan` / `gz.msgs.LaserScan`, `qos_profile: SENSOR_DATA` (best-effort/volatile sensor QoS). Preserved existing clock/cmd_vel/odom/tf/joint_states directions and publisher ownership.
- Updated `src/amr_simulation/rviz/simulation.rviz`: added LaserScan display on `/scan` with `Reliability: Best Effort`, `Durability: Volatile`, size 0.03 m; retained Fixed Frame `odom`, RobotModel, TF and Grid.
- Clean Jazzy two-worker build passed `amr_description` and `amr_simulation`; `colcon test` passed 20 tests, 0 failures. No `warehouse.sdf`, SLAM, or Nav2 changes.


M3.4 validation (2026-12-28)
- Fixed invalid RViz YAML indentation and added the required Odometry display.
  RobotModel, TF, LaserScan and Odometry rendered with Global Status OK.
- Stopped the pre-existing Atlas launch and confirmed zero duplicates before tests.
- Clean two-worker Jazzy build and all 20 regression results passed.
- Warehouse scan rates over 60 wall seconds were 10.000 Hz simulation time in
  both modes. With RViz active, GUI-off measured 7.503 Hz wall and RTF 0.7503,
  GUI-on measured 4.987 Hz wall and RTF 0.4987.
- All 937 scans across warehouse GUI-off/GUI-on and empty_warehouse smoke runs
  had 360 ranges, laser_link frame, progressing stamps and zero NaNs.
  scan_time/time_increment are zero, so stamp deltas supplied the rate.
- Cardinal means passed ±0.05 m targets. A 1.0083 m forward move changed
  East/West to 2.99095/5.00987 m and North to the shelf at 1.04758 m.
  Explicit zero stopped motion and odom -> laser_link resolved while moving.
- Live /scan publisher/subscriber and expected TF graph ownership were checked.
  Direct per-message publisher-GID metadata was unavailable in this Jazzy API.
- Geometry/footprint checks passed. Narrowest aisle 1.20 m, centered side margin
  0.41 m, spawn footprint clearance 0.86 m.
- GPU LiDAR + RViz PID-only shutdown passed all three runs in 0.416/0.869/0.416 s,
  return 0, no escalation or surviving project processes.
- Full measurements and caveats are in TASKS.md and docs/results/m34_*.
  RViz screenshot is docs/images/m34_scan_overlay.png.
- M3.4 and M3.G marked DONE (see closure note above).

M4.2 — Standalone mapping + RViz config complete (2026-12-28, uncommitted):
- Created `src/amr_navigation/rviz/mapping.rviz`: Fixed Frame `map`; `Grid`; `Map` (`/map`, Reliable/Transient Local); `LaserScan` (`/scan`, Best Effort/Volatile, 0.03 m); `RobotModel` (`/robot_description`, Reliable/Transient Local); `TF`; optional `Odometry` (`/odom`, Reliable) disabled by default.
- Reused existing `launch/mapping.launch.py` (`online_async_launch.py`, `autostart=true`, `use_lifecycle_manager=false`, `use_sim_time=true`, `/scan`, `odom`/`map`/`base_link`, resolution 0.05) and `config/slam.yaml`; no changes to either.
- Clean Jazzy build (`amr_navigation`) and `colcon test`: 28 results, 0 errors/failures/skips.
- Verified integrated workflow: T1 `simulation.launch.py world:=warehouse gui:=false rviz:=false` (sole Gazebo/bridge/RSP, sim time); T2 `mapping.launch.py` (`/slam_toolbox` lifecycle `active [3]`, single SLAM instance, no second lifecycle manager); T3 `rviz2 -d .../mapping.rviz --ros-args -p use_sim_time:=true`. Sole `/map` publisher (`slam_toolbox`, RELIABLE/TRANSIENT_LOCAL), `/scan` QoS matched between bridge and SLAM Toolbox, full `map -> odom -> base_link -> laser_link` TF chain resolved, clean `SIGINT` shutdown (`mapping` 0.616 s, `simulation` 0.368 s, rc=0, 0 survivors).
- Standalone SLAM capability retained (no Gazebo/bridge/RSP/AMCL/map_server/RViz in `mapping.launch.py`). No production saved map, full warehouse exploration, AMCL, Nav2, or commit created.

Next action:
Owner review of M4 evidence (map saved, validated, loadable via map_server) before M4.G commit. No commit created. M5 (AMCL localization) not started.

M4.3 — Owner-completed manual warehouse exploration and map save (2026-12-28, uncommitted):
- Owner teleoperated Atlas around perimeter and shelf corridors, revisiting start region.
- Map saved: `source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/src/amr_navigation/maps/warehouse --ros-args -p use_sim_time:=true`
- Artifacts: `src/amr_navigation/maps/warehouse.pgm` (20351 bytes) and `warehouse.yaml` (131 bytes), saved directly under `src/amr_navigation/maps/`.

M4.4 — Map validation (2026-12-28, uncommitted):
- `warehouse.yaml`: relative `image: warehouse.pgm`, `mode: trinary`, `resolution: 0.050`, `origin: [-4.136, -3.101, 0]`, `negate: 0`, `occupied_thresh: 0.65`, `free_thresh: 0.196`. Bounds agree with `warehouse.sdf` walls (±4.1/±3.1).
- `warehouse.pgm`: 164 × 124 px at 0.05 m → 8.2 × 6.2 m extent. Cells: free 16,727, occupied 1,512, unknown 2,097.
- Corridor continuity: flood fill from spawn center reached 16,708/16,727 free cells (99.89%); connected corridors, no obstacle interior misclassified as free.
- Isolated `map_server` validation: lifecycle configure + activate, published `/map` OccupancyGrid `frame_id=map`, `resolution=0.05`, `width=164`, `height=124`, `origin [-4.136, -3.101, 0]`, identity orientation. Clean shutdown; AMCL/full Nav2 not run. No map geometry modified/painted; original mapping evidence preserved.

M5.1 — AMCL & map_server localization setup (2026-12-28, uncommitted):
- Verified `ai_reviews/GEMINI_M5_DESIGN.md` against Jazzy `nav2_bringup` (`localization_launch.py`, `nav2_params.yaml`). Two Jazzy integration findings: `use_composition` requires `'False'`/`'True'` for `PythonExpression(['not ', use_composition])`, and `yaml_filename` must be unset under `map_server:` in `amcl.yaml` so `localization_launch.py`'s `{'yaml_filename': map}` override is not shadowed. (`lifecycle_manager_localization` also uses `nav2_bringup`'s inline `4.0 s` `bond_timeout` default.)
- Updated `src/amr_navigation/package.xml` (`nav2_amcl`, `nav2_bringup`, `nav2_lifecycle_manager`, `nav2_rviz_plugins`), created `src/amr_navigation/config/amcl.yaml` (`DifferentialMotionModel`, `LikelihoodFieldModel`, `300–1000` particles, `/scan`, `map`/`odom`/`base_link`, `tf_broadcast: true`) and `src/amr_navigation/launch/localization.launch.py` (standalone, `use_sim_time:=true`, default `maps/warehouse.yaml`, no SLAM/sim/Nav2 planners).
- Clean Jazzy 2-worker build passed `amr_navigation` (`1.30 s`); `colcon test` passed `29` results (`0` errors/failures/skips).
- Smoke test (`docs/diagnostics/diag_m51_loc_smoke.py`, `docs/results/m51_loc_smoke.json`): `/map_server` and `/amcl` `active [3]`; sole `/map` (`164x124`, `0.05 m`) and `/scan` QoS matched; `/initialpose` -> `/amcl_pose` `(0.00876, -0.04403)` and `map -> odom` TF valid; zero `slam_toolbox`/duplicates; clean `SIGINT` shutdown (`0.315 s` / `0.265 s`, `0` survivors).

Next action:
Owner review of M5.1 before M5.2 (`rviz/localization.rviz` and interactive alignment). No commit created.

M5.2 — localization.rviz & initial pose smoke test (2026-12-28, uncommitted):
- Verified Jazzy RViz plugins: `nav2_rviz_plugins/ParticleCloud` (`nav2_rviz_plugins::ParticleCloudDisplay` on `/particle_cloud`, `nav2_msgs/msg/ParticleCloud`, `BEST_EFFORT`/`VOLATILE`), `rviz_default_plugins/PoseWithCovariance` (`/amcl_pose`, `geometry_msgs/msg/PoseWithCovarianceStamped`), and `rviz_default_plugins/SetInitialPose` (`2D Pose Estimate` on `/initialpose`).
- Added `rviz_common`, `rviz_default_plugins`, `tf2_ros` `<exec_depend>` entries to `src/amr_navigation/package.xml`.
- Created `src/amr_navigation/rviz/localization.rviz` (Fixed Frame `map`, `rviz_default_plugins/TF`, `Orbit` view) with `Grid`, `Map`, `LaserScan`, `RobotModel`, `TF`, `ParticleCloud`, `AMCL Pose` (`PoseWithCovariance`), and `SetInitialPose` tool.
- Clean Jazzy 2-worker build (`1.61 s`) and `colcon test` passed (`29` results, `0` errors/failures/skips).
- Smoke test (`docs/diagnostics/diag_m52_loc_smoke.py`, `docs/results/m52_loc_smoke.json`): `/map_server` and `/amcl` `active [3]`; `/initialpose` -> `/amcl_pose` `(-0.01379, -0.03781)` and `/particle_cloud` `1000` particles (`BEST_EFFORT`/`VOLATILE` match); `map -> odom -> base_link` TFs resolved; clean `SIGINT` shutdown (`0.315 s` / `0.315 s`, `0` survivors).

Next action:
Owner interactive RViz `2D Pose Estimate` scan-alignment check, then approval for M5.3. No commit created.


Final M5 validation (2026-12-28)
- Clean two-worker build passed all three packages and all 29 regressions.
- Frozen independent wall-feature world-to-map alignment is (0.0237484,
  0.0259283, -0.00489350), with 29 mm perimeter RMS and held-out shelf
  95th-percentile residual 53 mm. No per-maneuver fit.
- Timestamp-matched post-settle pose errors passed tested T2/T3/T4/T6 bounds.
  Straight final error 0.03140 m / 0.00857 rad. Combined 0.04881 m / 0.00649 rad.
  Controlled incorrect-pose recovery ended at 0.04632 m / 0.00437 rad,
  converging in 3.850 sim / 9.310 wall seconds.
- Stationary holds requested no-motion updates, causing covariance collapse and
  tiny negative roundoff after restarts. Ordinary-update repeat remains required.
- Two PID-only localization restarts and all final shutdowns returned 0.
  Map hashes stayed static, AMCL alone supplied map->odom, SLAM was absent,
  lifecycle states active, scan QoS compatible and RViz displays subscribed.
- Sustained RTF 0.41881 failed the >=0.65 target over 60 wall seconds.
- T5 corridor loop and full 2–3 m T6 corner route were deferred within time budget.
- Measurements/scripts are preserved in docs/results/m5_* and docs/diagnostics.
  TASKS.md lists exact thresholds, uncertainty, covariance artifacts and gaps.
- M5.G remains open. Owner review and later checkpoint authorization are required
  before explicit M6 approval.

M5 Gate Completion (2026-12-28):
- Ordinary motion-triggered covariance (`diag_m5_gate_completion.py`, `190` `/amcl_pose` msgs, no `/request_nomotion_update`): 100% finite, symmetric (`1.78e-15`), PSD (`min_eig_xy=0.000883`), zero numerical warnings; restart ordinary nudge `0.06283 m` / `0.02014 rad`, positive cov `[0.11137, 0.01093, 0.01148]`.
- T5 corridor loop (~16 m, frozen alignment): `xy_rmse=0.04909 m` (<=0.10), `xy_max=0.13740 m` (<=0.15), `yaw_max=0.01944 rad` (<=0.12).
- T6 2.5 m corner recovery: converged to `0.0636 m` XY, `0.0018 rad` yaw, `sigma_yaw=0.0826 rad`.
- Weighted particle unimodality: T5/T6 settled clouds (`301` particles) had `weighted_xy_rms` `0.09797`/`0.08089 m`, circular resultant `R` `0.9978`/`0.9966`, and `99.34%` core weight (note: design doc has no numeric threshold).
- Final TF graph saved (`docs/results/m5_final_tf_frames.pdf`/`.gv`), unique `map->odom` from `amcl`, `0` survivors.
- Clean 60 s RTF (`diag_m5_rtf_clean.py`): headless no-RViz `0.66909` (passes `>=0.65`); `headless_with_rviz` `0.62200` (`rviz2 rc=-6` was startup `xcb` missing `DISPLAY` under `env -i`, not a runtime/shutdown defect; with display, RViz exited `rc=0` in `0.366 s`).
- M5 and M5.G marked DONE (owner-approved). Commit `feat(localization): integrate AMCL and validate warehouse localization` created; M6 awaits explicit approval.

M6.1 — Nav2 parameter baseline & dependencies (2026-12-28):
- Verified M5 checkpoint `5799099` and installed Jazzy Nav2 plugin XMLs / `nav2_params.yaml` / `navigate_to_pose_w_replanning_and_recovery.xml` (no dependency on excluded `smoother_server`, `waypoint_follower`, `docking_server`, `collision_monitor`, or `route_server`).
- Created `src/amr_navigation/config/nav2.yaml`: `NavfnPlanner` (`use_astar: true`, `tolerance: 0.05`), `DWBLocalPlanner` (`vy_samples: 1`, `BaseObstacle` + `ObstacleFootprint`, approved M2 limits), rectangular footprint (`0.02 m` padding, `0.45 m` inflation), Transient Local static map + `/scan` (`laser_link`, `inf_is_valid: true`), `enable_stamped_cmd_vel: false`, and `velocity_smoother` (`cmd_vel_nav -> cmd_vel` remappings deferred to M6.2).
- Added `dwb_core`, `dwb_critics`, `dwb_plugins`, `nav2_behaviors`, `nav2_bt_navigator`, `nav2_controller`, `nav2_costmap_2d`, `nav2_navfn_planner`, `nav2_planner`, and `nav2_velocity_smoother` to `src/amr_navigation/package.xml`.
- Clean Jazzy 2-worker build (`3.61 s`) and `colcon test` passed (`29` results, `0` errors/failures/skips); installed `nav2.yaml` verified with `yaml.safe_load`.
- M6.2 (`navigation.launch.py`), `navigation.rviz`, M7, mission management, and commits not performed.

M6.2 — Standalone Nav2 navigation launch (2026-12-28):
- Created `src/amr_navigation/launch/navigation.launch.py` launching only `planner_server`, `controller_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, and `lifecycle_manager_navigation` (`bond_timeout: 4.0`). Exposes `use_sim_time`, `params_file`, `autostart`, `cmd_vel_topic` (default `/cmd_vel`), and `log_level`.
- Remaps `controller_server`/`behavior_server` `cmd_vel` → `/cmd_vel_nav` and `velocity_smoother` `cmd_vel` → `/cmd_vel_nav`, `cmd_vel_smoothed` → `cmd_vel_topic`. Zero excluded servers or duplicate sim/RSP/localization/SLAM nodes.
- Clean Jazzy 2-worker build (`2.43 s`) and `colcon test` passed (`30` results, `0` errors/failures/skips).
- Headless smoke test (`docs/diagnostics/diag_m62_nav_smoke.py`, `docs/results/m62_nav_smoke.json`): all 7 nodes `active [3]`; `/navigate_to_pose` action ready; global (`164×124`, `map`) & local (`60×60`, `odom`) costmaps received; `map -> odom -> base_link -> laser_link` TF valid; sole `/cmd_vel` publisher `velocity_smoother` (`Twist`); `/cmd_vel_nav` routed cleanly; zero plugin/BT errors; clean `SIGINT` shutdown (`0` survivors).
- No autonomous goal tests, `navigation.rviz`, M6.3, M7, mission management, or commit.

M6.3 — Nav2 RViz visualization (2026-12-28):
- Created `src/amr_navigation/rviz/navigation.rviz` (Fixed Frame `map`, `TopDownOrtho` view `Scale: 90`): `Grid`, `Map`, `Global Costmap` (alpha `0.30`), `Local Costmap` (alpha `0.65`), `LaserScan`, `RobotModel`, reduced-clutter `TF`, `ParticleCloud`, `AMCL Pose`, `Global Plan`, `Local Plan`, `Robot Footprint`, disabled `Odometry`, `Navigation 2` panel, `2D Pose Estimate`, and `nav2_rviz_plugins/GoalTool`.
- Clean Jazzy 2-worker build (`2.18 s`) and `colcon test` passed (`30` results, `0` errors/failures/skips); `navigation.rviz` symlink-installed.
- Integrated RViz smoke test (`docs/diagnostics/diag_m63_rviz_smoke.py`, `docs/results/m63_rviz_smoke.json`): `rviz2` OpenGL 4.5 active, subscribed to all 10 display topics, `/navigate_to_pose` ready, global/local costmaps and `map -> laser_link` TF verified; `navigation`/`localization`/`simulation` exited `rc=0` (`rviz` required `SIGKILL` after `12 s`, `0` survivors). Automated screenshot unavailable (`import`/`scrot` absent).
- No autonomous goals, M6.4, M7, or commit.

Historical M6.4 baseline — Autonomous navigation validation (2026-12-28):
- Verdict: **CONDITIONAL PASS** (7/8 passed). Runner: `docs/diagnostics/diag_m64_nav_validation.py`; outputs: `docs/results/m64_nav_validation_summary.json`, `m64_nav_goals.csv`, `m64_nav_timeseries.csv`.
- Pre-flight clean startup: all 7 nodes `active [3]`, `/navigate_to_pose` ready, sole `/cmd_vel` publisher `velocity_smoother` (`Twist`), valid costmaps/TF/QoS, `0` duplicates/excluded servers.
- T1–T5 (`short_straight`, `heading_change`, `G1`, `G2`, `G3`): all `SUCCEEDED` (`0` recoveries, GT `0.1193–0.1609 m` XY, `0.0040–0.2047 rad` yaw, `min_scan 0.3115–1.0018 m`, `RTF 0.6597–1.2719`, stopped OK).
- T7 (`obstructed_goal`): `ABORTED` (`15` rec, stopped OK). T8 (`cancel_active`): `CANCELED` (stopped OK).
- T6 (`obstacle_replan`): **FAILED** (`SUCCEEDED` reported with GT `1.3589 m` / `0.3057 rad`, `min_scan 0.1503 m`). Chassis contacted occluded blocker box at `gt=(+0.19, +1.00)` while wheel slip pushed AMCL to `y=+2.22`.
- RViz shutdown retest (servers active): `rc=-6` SIGABRT (`corrupted double-linked list`) during `SIGINT` teardown only.
- Clean Jazzy 2-worker build (`1.55 s`) and `colcon test` passed (`30` results, `0` failures); `0` surviving processes. No production tuning, M7, or commit.

M7.1 — `amr_safety` C++17 package scaffold (2026-12-29, uncommitted):
- Created `src/amr_safety/` (`package.xml`, `CMakeLists.txt`, pure C++17 `guard_logic` library with zero ROS deps, `velocity_guard` executable stub, `config/guard.yaml` scaffold, `launch/.gitkeep`, and `test/test_guard_logic.cpp` GTest scaffold).
- Recorded M7 review corrections (conservative momentum envelope tracking, distinct-scan recovery counting, fresh command required after fault clearance, and guarded `/cmd_vel_requested -> /cmd_vel` routing at M7.5).
- Clean Jazzy 2-worker build passed `amr_safety` (`10.4 s`); `colcon test` passed (`48 tests, 0 errors, 0 failures, 5 skipped`).
- `ros2 pkg prefix amr_safety` resolved to `/home/yash_surve/amr_ws/install/amr_safety` with `velocity_guard` and `guard.yaml` symlink-installed.
- Scaffold only: no M7.2 logic, Nav2 routing changes, sim motion tests, or commit.

M7.2 — Pure C++17 `guard_logic` & GoogleTest (2026-12-29, uncommitted):
- Implemented `include/amr_safety/guard_logic.hpp` and `src/guard_logic.cpp` (zero ROS deps, injectable steady-clock time): 6-axis finite check + clamping, LaserScan metadata/range/coverage fail-closed (`<60` beams or `<5.5 rad`), sim-clock jump/freeze/gap checks, direction-aware swept-footprint with inter-pose chord padding, safe retreat, conservative momentum tracking (`0.40 m/s²`, `1.20 rad/s²`), steady-clock watchdogs, E-stop latch, distinct-scan recovery (`3` scans), and fresh-command-after-fault gating.
- Implemented `test/test_guard_logic.cpp` (`10` GTest cases).
- Clean Jazzy 2-worker build (`3.43 s`) and `colcon test` passed (`27 tests, 0 errors, 0 failures, 5 skipped`; `test_guard_logic` `10/10` passed with `0` skipped, and the `5` skipped items are solely `ament_cppcheck` because `cppcheck` is absent).
- No ROS adapter (`M7.3`), Nav2 routing changes, or commit.

M7.3 — `velocity_guard` rclcpp adapter & `safety.launch.py` (2026-12-29, uncommitted):
- Added `max_contiguous_invalid_beams` (`10`) check (`SCAN_INVALID_SECTOR`) + targeted GTest to `guard_logic` for contiguous blind sectors `< 25%` total ratio.
- Implemented `VelocityGuardNode` (`velocity_guard_node.hpp`, `velocity_guard.cpp`): `/cmd_vel_requested` & `/scan` (`SensorDataQoS`) subs, `/cmd_vel` & `/diagnostics` pubs, `/safety/estop` & `/safety/reset` services, `20 Hz` steady wall timer, `std::mutex` protection, `guard.yaml` validation, and `add_pre_shutdown_callback` zero `/cmd_vel` publish before context invalidation.
- Populated `config/guard.yaml` and created `launch/safety.launch.py`.
- Clean Jazzy 2-worker build (`16.7 s`) and `colcon test` passed (`31 tests, 0 errors, 0 failures, 5 skipped` — `5` `cppcheck` skips only).
- Isolated ROS smoke test (`docs/diagnostics/diag_m73_guard_smoke.py`, `docs/results/m73_guard_smoke.json`): verified QoS, services, `32` startup zero `/cmd_vel` outputs, `STARTUP_HOLD` diagnostics, pre-invalidation shutdown zero publish (`rc=0`, `0.515 s`, `0` survivors).
- No Nav2 routing changes (`M7.5`), `M7.4`, or commit.

M7.4 — Isolated ROS 2 fault-injection & latency verification (2026-12-29, uncommitted):
- Fixed `last_recovery_stamp_s_` reset on `CLOCK_BACKWARD_JUMP` in `src/amr_safety/src/guard_logic.cpp` so backward-jump recovery is not blocked by higher pre-jump timestamps.
- Ran `docs/diagnostics/diag_m74_guard_isolated.py` (no Gazebo; saved `m74_guard_isolated_summary.json`, `m74_guard_latency.csv`): `19/19` checks passed (`all_passed: true`), sole `/cmd_vel` publisher `velocity_guard`, shutdown zero `/cmd_vel` received by subscriber (`rc=0`, `0` survivors).
- Latencies: obstacle stop (`n=20`) `p99 = 29.979 ms` (`max = 29.979 ms`, target `<= 150 ms`); cmd watchdog (`n=5`) `max = 528.949 ms` (`<= 600 ms`); scan watchdog (`n=5`) `max = 528.544 ms` (`<= 600 ms`).
- Clean Jazzy 2-worker build (`1.85 s`) and `colcon test` passed (`31 tests, 0 errors, 0 failures, 5 skipped` — `5` `cppcheck` skips only).
- No M7.5, Nav2 routing changes, or commit.

M7.5 — Guarded default Nav2 routing & legacy M6 compatibility (2026-12-29, uncommitted):
- Added `amr_safety` `<exec_depend>` to `src/amr_navigation/package.xml`.
- Updated `src/amr_navigation/launch/navigation.launch.py`: default `cmd_vel_topic:=/cmd_vel_requested` and `launch_guard:=true` (includes `amr_safety/launch/safety.launch.py`), making `velocity_guard` the sole `/cmd_vel` publisher. Legacy M6 bypass requires explicit `launch_guard:=false cmd_vel_topic:=/cmd_vel` and logs a warning.
- Documented guarded teleop routing (`cmd_vel:=/cmd_vel_requested`, Nav2 stopped) and the guard-process-crash limitation (`SIGKILL`/crash leaves Gazebo DiffDrive holding the last velocity; no built-in DiffDrive timeout).
- Automated verification (`docs/diagnostics/diag_m75_routing_check.py`, `docs/results/m75_routing_check.json`): `all_passed: true` across both `guarded_default` and `legacy_m6_bypass` (`0` duplicates, `0` excluded servers, clean `SIGINT` shutdown, `0` survivors).
- Clean Jazzy 2-worker build & tests passed: `amr_safety` (`31` tests, `0` failures, `5` `cppcheck` skips) and `amr_navigation` (`10` tests, `0` failures, `0` skipped).
- No M7.6 or commit.

M7.6 — Integrated headless Gazebo + AMCL + Nav2 + `velocity_guard` validation (2026-12-29, uncommitted):
- Ran `docs/diagnostics/diag_m76_nav_guard.py` (`m76_nav_guard_summary.json`, `m76_nav_guard_goals.csv`, `m76_physical_stop.json`): **`all_passed: true`**.
- **Part A (8/8 M6 suite with guard enabled):** `T1`–`T6` all `SUCCEEDED` (`0` recoveries, `0` false `OBSTACLE_BLOCKED` stops, GT `0.063–0.145 m` XY, `0.029–0.195 rad` yaw, `min_scan 0.3521–1.0023 m`, `RTF 0.5432–0.7566`); `T7` `ABORTED`; `T8` `CANCELED`; sole `/cmd_vel` publisher `velocity_guard`; `0` survivors.
- **Part B (live GT stopping & guard checks, Nav2 stopped):** `0.25 m/s` forward stop triggered at `0.62138 m`, rested at `0.68750 m` (physical stop distance **`0.06612 m`**, `<= 0.13 m` bound; unpadded clearance **`0.13250 m`**); safe retreat `0.40850 m`; E-stop latch/release held `WAITING_FOR_FRESH_CMD`; live cmd timeout `IDLE_CMD_TIMEOUT`; `0` survivors.
- Full workspace 2-worker build (`0.74 s`) & `colcon test` passed (`61 tests, 0 errors, 0 failures, 5 skipped` — `5` `cppcheck` skips only).
- Limitations: no contact sensors; scan/clock faults verified in isolated M7.4; `SIGKILL`/crash DiffDrive timeout limitation remains. No commit or M8 started.

M7.G — Final independent review & gate closure (2026-12-29):
- Audited M7 code & M7.1–M7.6 evidence against `ai_reviews/GEMINI_,M7_DESIGN.md` and review corrections; all criteria passed.
- Live Gazebo gap tests (`docs/diagnostics/diag_m7g_live_gaps.py`, `docs/results/m7g_live_stopping_gaps.json`): reverse stop `0.06262 m` (`0.15250 m` clr), sudden-obstacle insertion stop `0.06337 m` (`0.14638 m` clr), rotation stop (`0.0 rad` drift), combined-arc stop (`0.0 m` disp), all passed with `0` survivors.
- Empirical `SIGKILL` crash evidence: robot drifted `0.09120 m` in `0.6 s` after guard `SIGKILL` (`diffdrive_retained_velocity: true`). Simulation software gate only — **not** certified industrial safety.
- Documented limitations: no contact sensors; `5` `cppcheck` skips (`cppcheck` absent); `SIGKILL`/crash DiffDrive timeout gap.
- M7 & M7.G marked **DONE**; commit `feat(safety): integrate C++ velocity guard and validate fail-safe navigation` pushed to `origin/main`. M8 not started.

M8.1 — `amr_mission` `ament_python` scaffold (2026-12-29, uncommitted):
- Verified M7.G (`16aca45`) complete and pushed; repaired truncated live-sim fault-test acceptance criterion in `ai_reviews/GEMINI_M8_DESIGN.md`.
- Recorded all five ChatGPT M8 review corrections verbatim (no duplicate guard launch in §6.3, accept healthy `IDLE_CMD_TIMEOUT`, late `SUCCEEDED` after stop/fault never dispatches next waypoint, keep executor alive for bounded cancel before goal acceptance, continuous `/amcl_pose` freshness/covariance/TF check throughout mission) plus repaired §6.3 fault-test acceptance criterion.
- Created `src/amr_mission/` (`package.xml`, `setup.py`, `setup.cfg`, `resource/amr_mission`, placeholder `config/waypoints.yaml`, `amr_mission/__init__.py`, non-moving `mission_manager.py` stub, and `test_{copyright,flake8,pep257}.py`).
- Clean Jazzy 2-worker build (`4.48 s`), lint (`3 tests, 0 errors, 0 failures, 0 skipped`), and package resolution (`ros2 pkg prefix amr_mission`, `waypoints.yaml` installed, `mission_manager --help` / stub exited `0`) passed.
- No M8.2, navigation goals, or commit.

M8.2 — Verified warehouse stations & strict YAML validator (2026-12-29, uncommitted):
- Verified 3 stations against `warehouse.pgm` (`16,708`-cell connected component, `0.35 m` free disk) and live `/global_costmap/costmap` (`cost == 0`) via `docs/diagnostics/diag_m82_verify_waypoints.py` (`docs/results/m82_waypoints_verification.json`, `all_passed: true`, `0` survivors): `station_a (2.80, 0.00, 0.00)` clr `1.1068 m`, `station_b (0.20, 2.30, 3.14)` clr `0.7000 m`, `station_c (-1.00, -2.30, 0.00)` clr `0.6500 m`; legs `3.4713 m` and `4.7539 m`.
- Saved labeled map image `docs/images/m82_warehouse_stations.png` (warehouse map untouched).
- Populated `src/amr_mission/config/waypoints.yaml`, implemented strict pure-Python YAML validation in `amr_mission/mission_logic.py`, and added `test/test_waypoints_yaml.py`.
- Clean Jazzy 2-worker build (`2.39 s`) and `colcon test` passed (`14 tests, 0 errors, 0 failures, 0 skipped`); installed `waypoints.yaml` loaded cleanly.
- No M8.3 or commit.

M8.3 — Pure-Python `mission_logic.py` & pytest suite (2026-12-29, uncommitted):
- Extended `src/amr_mission/amr_mission/mission_logic.py` (zero ROS imports): `wrap_angle`, `yaw_to_quaternion`, `quaternion_to_yaw`, `compute_estimated_pose_error`, `evaluate_guard_health` (accepts healthy `IDLE_CMD_TIMEOUT`), `evaluate_localization_health` (freshness + covariance + TF), `MissionStateMachine` (monotonic `attempt_id`, dual-clock timeouts, retry bounds `0..1`, pending-acceptance cancel, `ERROR_GOAL_TERMINATED` grace, late `SUCCEEDED` after stop/fault never dispatches next waypoint), and CSV formatting.
- Added `src/amr_mission/test/test_mission_logic.py` (`14` pytest cases).
- Clean Jazzy 2-worker build (`2.40 s`) and `colcon test` passed **`28 tests, 0 errors, 0 failures, 0 skipped`**.
- No M8.4, Gazebo launches, or commit.

M8.4 — `mission_manager.py` & isolated mock-server tests (2026-12-29, uncommitted):
- Verified M7 diagnostic contract against `velocity_guard.cpp`: `/diagnostics` (`QoS(10)`), status name `amr_safety/velocity_guard`, `OK=0` on `NORMAL`/`IDLE_CMD_TIMEOUT`.
- Implemented `src/amr_mission/amr_mission/mission_manager.py` (zero velocity pubs): async `NavigateToPose` client, `SingleThreadedExecutor`, `10 Hz` `STEADY_TIME` timer, readiness & continuous monitoring for clock/AMCL/TF/guard/routing (no bypass, no concurrent teleop), `attempt_id` gating, pending-acceptance cancel, and `SIGINT` flag handling.
- Added `src/amr_mission/test/test_mission_integration.py` (3 sequential goals with `max_concurrent == 1`, uninitialized localization rejection, missing guard & bypass rejection).
- Clean Jazzy 2-worker build (`2.42 s`) and `colcon test` passed **`31 tests, 0 errors, 0 failures, 0 skipped`**.
- No Gazebo runs, M8.5, or commit.
