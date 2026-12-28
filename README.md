# Atlas AMR

Autonomous indoor warehouse inspection and waypoint patrol robot simulation, built with ROS 2 Jazzy Jalisco, Gazebo Harmonic, RViz2, SLAM Toolbox and Nav2 on Ubuntu 24.04 (WSL2).

## Status

M0, M1 and M2 are complete. The `amr_description` package provides the validated Atlas URDF/Xacro model, and `amr_simulation` provides the integrated Gazebo Harmonic, bridge and RViz verification.

## Platform

- OS: Ubuntu 24.04 Noble (WSL2)
- ROS 2: Jazzy Jalisco
- Simulator: Gazebo Harmonic
- Workspace: `~/amr_ws` (separate from any existing ROS workspace)

## Repository contents

- `AGENTS.md` — agent operating rules
- `PROJECT_CONTEXT.md` — project objectives, scope, design assumptions and interface contracts
- `PLAN.md` — milestone roadmap and acceptance criteria
- `TASKS.md` — task list and evidence log
- `src/` — ROS packages (created per milestone)

## Approved simulation design assumptions

Recorded in `PROJECT_CONTEXT.md` section 2.1:

| Item | Approved value |
| --- | --- |
| Chassis | 0.36 m × 0.30 m × 0.12 m |
| Wheel radius / width | 0.05 m / 0.035 m |
| Wheel separation | 0.34 m center-to-center |
| Ground clearance | 0.03 m |
| Rear caster | radius 0.015 m at x = -0.145 m |
| Chassis CoM offset | x = -0.045 m from base_link |
| Laser frame z | 0.22 m above base_link |
| Pedestal | radius 0.03 m, height 0.05 m |
| Assumed total mass | 5 kg |

## Milestones

- M0 — Environment and new workspace baseline (complete)
- M1 — Minimal robot description (complete)
- M2 — Simulated drive, physics, differential drive, odometry
- M3 — LiDAR and repeatable warehouse world
- M4 — SLAM Toolbox mapping and saved map
- M5 — Offline map loading and AMCL localization
- M6 — Nav2 single-goal navigation and costmaps
- M7 — Original C++ velocity guard
- M8 — Original Python mission manager
- M9 — Bringup, reproducibility and portfolio

## Build

Source only the Jazzy overlay and build the intended package:

```
source /opt/ros/jazzy/setup.bash
cd ~/amr_ws
colcon build --symlink-install --packages-select <package> --parallel-workers 2
source install/setup.bash
```

Do not source another ROS workspace or modify `.bashrc`. This repository is simulation-only unless explicitly authorized.

## M1 display verification

Build and source the description package:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/amr_ws
colcon build --symlink-install --packages-select amr_description --parallel-workers 2
source install/setup.bash
```

Interactive RViz launch:

```bash
ros2 launch amr_description display.launch.py gui:=true rviz:=true
```

Headless launch branch checks:

```bash
ros2 launch amr_description display.launch.py gui:=false rviz:=false
ros2 launch amr_description display.launch.py gui:=true rviz:=false
```

M1 verifies the `base_link` fixed frame, `/joint_states`, the wheel and laser TF transforms and the complete robot description.

Useful TF and validation commands:

```bash
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link left_wheel_link
ros2 run tf2_ros tf2_echo base_link laser_link
ros2 run tf2_tools view_frames
colcon test --packages-select amr_description --return-code-on-test-failure
```

The TF graph artifact is stored in `docs/images/frames_2026-12-27_20.55.43.pdf` and `docs/images/frames_2026-12-27_20.55.43.gv`.

## M2 acceptance results

The current production simulation passed a fresh Jazzy two-worker build and all
19 regression results on 2026-12-28. Timestamped Gazebo ground truth verified
bounded forward/reverse, clockwise/counterclockwise and combined motion. Maximum
per-maneuver errors were **0.354% distance** and **0.5254% yaw**, within the
requested 1% and 2% thresholds. Straight runs measured 1.99500 m forward and
2.00100 m reverse. Over-limit commands clamped to ±0.25 m/s and ±0.8 rad/s.
Explicit zero commands stopped motion.

The default model retains 35 mm wheel collisions. Gazebo mode uses the approved
4 mm collision cylinders, retaining 35 mm visuals, 50 mm radius, 340 mm
separation, mass and inertia. Each collision face ends 15.5 mm inside its visual
face. Sampled peak pitch was 0.00005632 degrees and chassis clearance remained
at least 29.9998 mm.

Gazebo and RViz ran together with valid TF. Integrated PID-only and process-group
SIGINT shutdown checks passed with zero survivors. All numerical results and
partial-run limitations are recorded in [TASKS.md](TASKS.md). Measurements are in
[the final summary](docs/results/m2_final_acceptance_summary.csv) and
[timestamped data](docs/results/m2_final_acceptance_timeseries.csv).

Harmonic ignores the requested 25 Hz joint-state rate in this installation.
Prior measurements were near 990 Hz in simulation time, with lower wall-time
rates. The historical 10.294% yaw event remains unexplained and was not reproduced
in fresh A/B or final production checks. Accuracy thresholds apply per maneuver,
with rest-to-rest comparisons. Contact-force verification remains outside this
geometric stability check.

M2 is approved complete. The controlled-motion video was manually recorded.
The historical yaw anomaly remains documented as unresolved, and the
joint-state-rate and GUI timeout limitations are explicitly accepted. M3
awaits explicit approval.

Run the installed simulation after sourcing Jazzy and this workspace.

```bash
ros2 launch amr_simulation simulation.launch.py gui:=true rviz:=true
```

## License

Apache-2.0 proposal; review licenses of any reused assets or code.
