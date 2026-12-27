# Atlas AMR

Autonomous indoor warehouse inspection and waypoint patrol robot simulation, built with ROS 2 Jazzy Jalisco, Gazebo Harmonic, RViz2, SLAM Toolbox and Nav2 on Ubuntu 24.04 (WSL2).

## Status

Planning and M0 baseline only. No robot code, packages, worlds or launch files have been implemented yet.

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

- M0 — Environment and new workspace baseline (in progress)
- M1 — Minimal robot description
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

## License

Apache-2.0 proposal; review licenses of any reused assets or code.
