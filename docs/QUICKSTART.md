# Atlas AMR — Quickstart Guide

Validated on **Ubuntu 24.04.4 LTS (WSL2)** with **ROS 2 Jazzy Jalisco** and **Gazebo Harmonic (v8)**. Headless execution (`gui:=false rviz:=false`) is the default and recommended configuration on WSL2.

## 1. Prerequisites & Dependency Setup

```bash
source /opt/ros/jazzy/setup.bash
cd <your_workspace>   # e.g. ~/amr_ws
rosdep check --from-paths src --ignore-src --rosdistro jazzy
# If any system dependencies are missing:
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## 2. Clean Build & Test

Use two parallel workers on WSL2 to keep peak RAM bounded:

```bash
source /opt/ros/jazzy/setup.bash
cd <your_workspace>
colcon build --symlink-install --parallel-workers 2
source install/setup.bash

# Automated regression suite (use ROS_DOMAIN_ID in 0..232 for FastDDS)
ROS_DOMAIN_ID=111 colcon test --parallel-workers 2 --return-code-on-test-failure
colcon test-result --all --verbose
```

## 3. Unified Bringup Modes

Source both Jazzy and the workspace overlay in **every terminal**:

```bash
source /opt/ros/jazzy/setup.bash
source <your_workspace>/install/setup.bash
```

### A. Robot Description Only (no Gazebo, SLAM, or Nav2)
```bash
ros2 launch amr_bringup bringup.launch.py mode:=description gui:=true rviz:=true
```

### B. SLAM Mapping Mode
```bash
# Terminal 1: simulation + velocity_guard + slam_toolbox
ros2 launch amr_bringup bringup.launch.py mode:=mapping gui:=false rviz:=true

# Terminal 2: manual teleop routed through velocity_guard
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_requested
```

### C. Localization & Single-Goal Navigation (recommended headless)
```bash
# Headless (best RTF and lowest SCAN_STALE risk on WSL2)
ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=false rviz:=false

# Interactive RViz2 visualization (lower RTF ~0.35 on Ryzen 5 5500U WSL2)
ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=false rviz:=true

# Gazebo and RViz2 together in one launch
ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=true rviz:=true
```

With `gui:=true`, the Gazebo window opens after Atlas spawns. Look for `atlas` in the Entity Tree. Running `gz sim -g` separately opens a second viewer.

Before sending any navigation goal in RViz2:
1. Click **2D Pose Estimate** near map `(0.0, 0.0)` facing `+X`.
2. Move Atlas slightly (or send a short velocity command through `/cmd_vel_requested`) so AMCL converges (`sigma_xy <= 0.35 m`, `sigma_yaw <= 0.35 rad`).
3. Confirm laser scans align with the walls and shelves, then send a **Nav2 Goal**.

### D. Autonomous 3-Station Mission Mode
Launching `mode:=mission` does **not** automatically dispatch a mission (`start_mission:=false` by default):

```bash
# Terminal 1: bring up simulation + localization + guarded Nav2
ros2 launch amr_bringup bringup.launch.py mode:=mission gui:=false rviz:=false

# Initialize AMCL pose and converge particles first, then in Terminal 2:
ros2 run amr_mission mission_manager --ros-args -p use_sim_time:=true

# Monitor status JSON in Terminal 3:
ros2 topic echo /mission/status
```

CSV mission reports are written to `~/.ros/atlas_missions/mission_<run_id>.csv` (override with `-p report_csv_path:=<path>`).

## 4. Clean Shutdown

1. Cancel any active goal and wait for Atlas to stop.
2. Press `Ctrl+C` (`SIGINT`) in each terminal in reverse order (mission/teleop → RViz → bringup).
3. Verify no leftover simulation or navigation processes remain:
   ```bash
   pgrep -af "gz sim|parameter_bridge|amcl|planner_server|velocity_guard|mission_manager" || echo "CLEAN"
   ```

## 5. Common Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| `READINESS_TIMEOUT:TF_UNAVAILABLE` | `/initialpose` not published | Set **2D Pose Estimate** in RViz or publish `/initialpose` |
| `READINESS_TIMEOUT:AMCL_SIGMA_XY_HIGH` | Initial covariance (`0.707 m`) not converged | Drive `>= 0.15 m` / `>= 0.20 rad` through `/cmd_vel_requested` so AMCL updates |
| `RTPS Error: domainId is over 232` | Invalid FastDDS domain ID | Set `ROS_DOMAIN_ID` in `0..232` |
| `SCAN_STALE` fault under GUI/RViz | WSL2 CPU stall caused `> 500 ms` scan gap | Use headless Config A (`gui:=false rviz:=false`); do not disable the watchdog |
| `planner_server` waits indefinitely on startup | `map -> odom` unavailable without `/initialpose` | Normal Nav2 behavior; initialize AMCL pose |
| `planner_server` `SIGABRT` on Ctrl+C before init | Upstream Jazzy `nav2_planner` mid-activation abort | Initialize AMCL before interrupting, or ignore post-SIGINT exit |
