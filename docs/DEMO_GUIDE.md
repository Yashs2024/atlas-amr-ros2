# Atlas AMR — Demonstration & Recording Guide

All commands below are verified against the repository launch files and nodes. **Never publish directly to `/cmd_vel`** — always route manual commands through `/cmd_vel_requested` so `velocity_guard` remains the sole `/cmd_vel` publisher.

**Status:** No video footage has been recorded yet. This guide defines the recording plan and manual capture checklist for the owner.

## Common Terminal Setup

Run in **every terminal** before executing commands:

```bash
source /opt/ros/jazzy/setup.bash
source <your_workspace>/install/setup.bash
```

Use `ROS_DOMAIN_ID` in `0..232` if isolating sessions.

---

## 1. Scenario-by-Scenario Demo Commands

### 1.1 Robot Description Visualization
- **Prerequisites:** Clean shell, no Gazebo running.
- **Command:**
  ```bash
  ros2 launch amr_bringup bringup.launch.py mode:=description gui:=true rviz:=true
  ```
- **Expected output:** RViz2 opens showing Atlas (`base_link` fixed frame) with `RobotModel`, `TF`, and `Grid`; Joint State Publisher GUI moves `left_wheel_joint` and `right_wheel_joint`.
- **Success criteria:** All 6 links visible, zero TF warnings, wheels rotate about `+Y` axis.
- **Screenshot:** `docs/images/m97_description_rviz.png` (robot + TF tree + sliders).
- **Recovery:** Press `Ctrl+C`; if stale RSP remains, check `pgrep -af robot_state_publisher`.

### 1.2 Gazebo Warehouse Simulation
- **Prerequisites:** Description mode stopped; WSLg active (`DISPLAY=:0`).
- **Command:**
  ```bash
  ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=true rviz:=false
  ```
- **Expected output:** Gazebo Harmonic GUI loads `warehouse.sdf` (`8 × 6 m`, static shelves) and spawns `atlas` at `(0, 0, 0)`.
- **Success criteria:** Robot rests upright on wheels/caster with zero bouncing or sinking.
- **Screenshot:** `docs/images/m97_gazebo_warehouse.png` (angled 3/4 view showing Atlas and shelves).
- **Recovery:** If Gazebo stalls on WSL2, press `Ctrl+C` and re-run with `gui:=false`.

### 1.3 SLAM Mapping
- **Prerequisites:** No navigation/AMCL running.
- **Commands:**
  ```bash
  # Terminal 1
  ros2 launch amr_bringup bringup.launch.py mode:=mapping gui:=false rviz:=true
  # Terminal 2 (remapped strictly to /cmd_vel_requested)
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_requested
  ```
- **Expected output:** `slam_toolbox` activates, `/map` updates live in RViz2 as Atlas drives slowly through aisles.
- **Success criteria:** Perimeter walls and shelves appear cleanly with `velocity_guard` sole `/cmd_vel` publisher.
- **Screenshot:** `docs/images/m97_slam_live.png` (optional; `m34_scan_overlay.png` already archived).
- **Recovery:** Press `Ctrl+C` in T2 first, then T1.

### 1.4 AMCL Localization
- **Prerequisites:** Mapping stopped.
- **Command:**
  ```bash
  ros2 launch amr_bringup bringup.launch.py mode:=navigation gui:=false rviz:=true
  ```
- **Expected output:** Saved `warehouse.yaml` loads; `map_server`, `amcl`, and `controller_server` become `active`; `planner_server` waits until `/initialpose` is set.
- **Action:** Click **2D Pose Estimate** in RViz near `(0.0, 0.0)` facing `+X`, then nudge Atlas gently via `/cmd_vel_requested` so particle covariance tightens (`sigma_xy <= 0.35 m`, `sigma_yaw <= 0.35 rad`).
- **Success criteria:** Red laser scan aligns tightly onto map walls and shelves; `map -> odom -> base_link` TF resolves.
- **Existing evidence:** `docs/images/m5_localization_validation.png`.

### 1.5 Single-Goal Nav2 Navigation
- **Prerequisites:** AMCL initialized and converged in §1.4.
- **Action:** Click **Nav2 Goal** in RViz2 in free space (e.g., central aisle `(1.20, 0.00)` facing `+X`).
- **Expected output:** Global NavFn A* path and local DWB trajectory appear in RViz2; Atlas accelerates smoothly, avoids obstacles, and stops within `0.25 m / 0.25 rad`.
- **Success criteria:** `NavigateToPose` returns `SUCCEEDED`, zero collisions observed.
- **Screenshot:** `docs/images/m97_nav2_planning.png` (showing global path, local trajectory, costmaps, and footprint).

### 1.6 Multi-Waypoint Autonomous Mission (`station_a -> station_b -> station_c`)
- **Prerequisites:** AMCL initialized and converged (`sigma_xy <= 0.35 m`), no teleop running.
- **Commands:**
  ```bash
  # Terminal 1 (never auto-dispatches because start_mission:=false)
  ros2 launch amr_bringup bringup.launch.py mode:=mission gui:=false rviz:=true
  # (Initialize AMCL in RViz, then Terminal 2:)
  ros2 run amr_mission mission_manager --ros-args -p use_sim_time:=true
  # Terminal 3:
  ros2 topic echo /mission/status
  ```
- **Verified waypoints (`src/amr_mission/config/waypoints.yaml`):**
  - `station_a`: `(2.80, 0.00, 0.00)`
  - `station_b`: `(0.20, 2.30, 3.14)`
  - `station_c`: `(-1.00, -2.30, 0.00)`
- **Expected output:** `/mission/status` cycles sequentially `WAIT_FOR_SERVER -> SEND_GOAL -> NAVIGATING -> COMPLETED`; flushed CSV saved to `~/.ros/atlas_missions/mission_<run_id>.csv`.
- **Success criteria:** `3/3 SUCCEEDED`, exit code `0`, `velocity_guard` sole `/cmd_vel` publisher.
- **Recovery:** Press `Ctrl+C` in T2 for graceful goal cancellation (`rc=2`).

### 1.7 Controlled Safety Stop Demonstration (`velocity_guard`)
- **Prerequisites:** Navigation or mapping mode running; never publish directly to `/cmd_vel`.
- **E-stop latch test:**
  ```bash
  # Trigger E-stop latch
  ros2 service call /safety/estop std_srvs/srv/SetBool "{data: true}"
  ros2 topic echo /diagnostics --once
  # Release latch and reset after ensuring clear scan
  ros2 service call /safety/estop std_srvs/srv/SetBool "{data: false}"
  ros2 service call /safety/reset std_srvs/srv/Trigger "{}"
  ```
- **Stale-command watchdog test (no teleop running):**
  ```bash
  # Send bounded 0.15 m/s request for ~2 s, then Ctrl+C to stop publishing
  ros2 topic pub -r 20 /cmd_vel_requested geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
  # Verify /cmd_vel drops to 0.0 after ~0.50 s watchdog timeout
  ros2 topic echo /cmd_vel --once
  ```
- **Success criteria:** `ESTOP_LATCHED` / `IDLE_CMD_TIMEOUT` appears on `/diagnostics`, `/cmd_vel` outputs zero, Atlas stops cleanly.

### 1.8 Clean Shutdown
1. Cancel any active goal and wait for Atlas to stop.
2. Press `Ctrl+C` in reverse order (`mission_manager` / teleop → RViz → `bringup.launch.py`).
3. Confirm zero survivors:
   ```bash
   pgrep -af "gz sim|parameter_bridge|amcl|planner_server|velocity_guard|mission_manager" || echo "CLEAN"
   ```

---

## 2. Three-Minute Demo Video Storyboard (`180 s` total)

Record **Gazebo GUI** and **RViz2** in **separate sessions** (Config C and Config B) to reduce WSL2 CPU load (`RTF` drops to `~0.304` when both run together). If any clip is sped up during editing, **overlay a visible playback-speed label** (e.g., `2x speed — sim RTF ~0.35`).

| Time | Duration | Segment | Source / Visual |
| --- | :---: | --- | --- |
| `0:00–0:10` | `10 s` | Introduction | Title card: Atlas AMR, ROS 2 Jazzy, Gazebo Harmonic, 6 packages |
| `0:10–0:30` | `20 s` | Robot & simulation | Separate `description` RViz clip (sliders + TF) → separate Gazebo warehouse shot |
| `0:30–0:55` | `25 s` | Mapping & localization | `mapping` scan-to-map growth → `m5_localization_validation.png` / AMCL alignment |
| `0:55–1:30` | `35 s` | Autonomous navigation | Single-goal Nav2 RViz clip showing A* global path, DWB local plan & costmaps |
| `1:30–2:10` | `40 s` | Multi-waypoint mission | `mission_manager` visiting `station_a -> b -> c` + `/mission/status` JSON + CSV |
| `2:10–2:35` | `25 s` | Safety demonstration | `/safety/estop` call + `/diagnostics` + stale-command zero stop on `/cmd_vel` |
| `2:35–3:00` | `25 s` | Engineering results | Show `m94_accuracy.png`, `m95_performance_comparison.png`, `121` tests (`116` passed, `5` skipped) |

---

## 3. Manual Owner Recording Checklist

**Automated evidence already available (complete):**
- [x] `docs/images/m34_scan_overlay.png` — LiDAR scan overlay in warehouse
- [x] `docs/images/m5_localization_validation.png` — AMCL localization in RViz2
- [x] `docs/images/m82_warehouse_stations.png` — Verified 3-station occupancy map
- [x] `docs/images/m86_mission_trajectory.png` — Aligned GT trajectory + timeout cancel
- [x] `docs/results/m94_{accuracy,performance,trajectories}.png` — 10-episode benchmark plots
- [x] `docs/results/m95_performance_comparison.png` — A/B/C/D WSL2 performance plot

**Manual captures pending owner action (NOT yet completed):**
- [ ] Screenshot: Robot description RViz2 (`m97_description_rviz.png`)
- [ ] Screenshot: Gazebo Harmonic 3/4 warehouse view (`m97_gazebo_warehouse.png`)
- [ ] Screenshot: Nav2 global/local costmaps + planned path (`m97_nav2_planning.png`)
- [ ] Video clip: `description` + Gazebo warehouse (30 s)
- [ ] Video clip: RViz2 single-goal Nav2 navigation (35 s)
- [ ] Video clip: `mission_manager` 3-station patrol + `/mission/status` (40 s)
- [ ] Video clip: `/safety/estop` & stale-cmd stop demo (25 s)
- [ ] Final assembled 3-minute demo video (with playback-speed labels if accelerated)
