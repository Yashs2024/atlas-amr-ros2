# Atlas AMR

Atlas is a simulated differential-drive robot that navigates a warehouse using a planar LiDAR, a saved occupancy map and ROS 2 Nav2. Give Atlas a goal in RViz and it can plan around shelves, respond to a newly blocked aisle and stop at the destination.

**M0–M6 complete · ROS 2 Jazzy · Gazebo Harmonic · Ubuntu 24.04 on WSL2**

In the corrected eight-case navigation suite, Atlas reached six reachable goals, aborted at an obstructed goal and honored a cancellation. The tests measured the robot's actual position in Gazebo independently of the pose Nav2 used to report success. [Navigation validation report](docs/results/m64_t6/report.md)

![RViz localization validation with Atlas on the saved warehouse map](docs/images/m5_localization_validation.png)

## How Atlas navigates

Gazebo simulates the robot, wheels and laser. The ROS–Gazebo bridge brings scans, wheel odometry, joint states and simulation time into ROS 2. A mapping session uses SLAM Toolbox to build the warehouse map. A navigation session loads that map and uses AMCL to estimate the robot's pose.

```mermaid
flowchart LR
    G[Gazebo Harmonic] -->|scan and odometry| B[ros_gz_bridge]
    B -->|/scan| A[AMCL]
    M[Map server] --> A
    M --> C[Global and local costmaps]
    B -->|/scan| C
    R[RViz Nav2 Goal] --> N[BT Navigator]
    N --> P[NavFn A* planner]
    C --> P
    P -->|/plan| D[DWB controller]
    C --> D
    D -->|/cmd_vel_nav| V[Velocity smoother]
    V -->|/cmd_vel| B
    B -->|Twist| G
```

AMCL provides `map → odom`, Gazebo supplies `odom → base_link` through the bridge, and the robot state publisher provides `base_link → laser_link`. The global costmap uses the saved map and live scans. The rolling local costmap follows the robot in `odom`. During autonomous operation the velocity smoother owns the final unstamped `/cmd_vel` output.

| Package | Contents |
| --- | --- |
| [amr_description](src/amr_description) | URDF/Xacro chassis, differential drive, caster, simulated LiDAR and description tests |
| [amr_simulation](src/amr_simulation) | Warehouse and empty test worlds, Gazebo spawn, bridge and simulation RViz configuration |
| [amr_navigation](src/amr_navigation) | SLAM Toolbox, warehouse map, AMCL, Nav2 parameters, launch files and RViz views |

## Install and build

The validated environment uses Ubuntu 24.04 on WSL2 with ROS 2 Jazzy Desktop, Gazebo Harmonic and WSLg for RViz. Start with Jazzy installed and the ROS apt repository configured. While the repository is private, clone with a GitHub account that has read access.

```bash
git clone https://github.com/Yashs2024/atlas-amr-ros2.git ~/amr_ws
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard
# First-time rosdep setup only
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

## Navigate the warehouse

Use four terminals. Run these lines in **each terminal** before its command, starting from a clean shell with only the Atlas overlay.

```bash
source /opt/ros/jazzy/setup.bash
source ~/amr_ws/install/setup.bash
```

1. **Start Gazebo** in terminal 1. Wait for Atlas to spawn. The server runs without the Gazebo window.

   ```bash
   ros2 launch amr_simulation simulation.launch.py world:=warehouse gui:=false rviz:=false
   ```

2. **Load the warehouse map and AMCL** in terminal 2. Wait for the localization lifecycle manager to activate its nodes.

   ```bash
   ros2 launch amr_navigation localization.launch.py
   ```

3. **Open RViz** in terminal 3. Use **2D Pose Estimate** at the center of the central aisle, near map coordinates (0, 0). Drag toward positive X to match a fresh spawn. Check that the scan follows the shelf edges and walls.

   ```bash
   rviz2 -d "$(ros2 pkg prefix --share amr_navigation)/rviz/navigation.rviz" --ros-args -p use_sim_time:=true
   ```

4. **Start navigation** in terminal 4 once the pose has settled. Wait for the navigation servers to activate.

   ```bash
   ros2 launch amr_navigation navigation.launch.py
   ```

Select **Nav2 Goal** in RViz and drag an arrow in free space. For a first trip, try the central aisle near (1.20, 0.00) facing positive X. The global plan shows the route and the local plan shows the controller's immediate trajectory. Keep teleoperation closed during navigation. To shut down, cancel the goal, wait for Atlas to stop, then use Ctrl+C in terminals 4, 3, 2 and 1.

### Explore with SLAM Toolbox

Start a fresh simulation using step 1. In separate sourced terminals, run each command below. Drive manually to explore the corridors. The saved [warehouse map](src/amr_navigation/maps/warehouse.yaml) is already included for navigation.

```bash
ros2 launch amr_navigation mapping.launch.py
rviz2 -d "$(ros2 pkg prefix --share amr_navigation)/rviz/mapping.rviz" --ros-args -p use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

![Atlas LiDAR scan overlay during warehouse perception validation](docs/images/m34_scan_overlay.png)

## Validation results

| Check | Measured result | Evidence |
| --- | --- | --- |
| Warehouse mapping | 164 × 124 cells at 0.05 m per cell | [Saved map](src/amr_navigation/maps/warehouse.pgm) |
| AMCL corridor loop | 0.04909 m XY RMSE and 0.13740 m maximum error | [Aligned measurements](docs/results/m5_gate_aligned_errors.csv) |
| Corrected navigation suite | 8/8 expected outcomes. All six reachable goals finished within 0.20 m and 0.25 rad | [Goal results](docs/results/m64_t6/suite_fixed/summary.json) |
| Original blocked aisle after correction | 0.1000 m position error, 0.1950 rad yaw error and 0.509 m minimum sampled box clearance | [Geometry](docs/results/m64_t6/suite_fixed/geometry.json) |
| Box introduced during motion | 0.1663 m position error, 0.1654 rad yaw error and 0.234 m minimum sampled clearance | [Dynamic trial](docs/results/m64_t6/dynamic_spawn/summary.json) |
| Package regression tests | 30 passed across three packages | [Test log](docs/results/m64_t6/test.log) |

A false navigation success exposed a height filter in both costmaps. The laser saw the box at 0.22 m, but the scan sources rejected returns above 0.0 m. Wheel odometry advanced while the chassis was blocked. The replay ended 1.3599 m from the goal. Setting both scan limits to 2.0 m restored obstacle marking and replanning. [Before and after traces](docs/results/m64_t6/report.md)

Run the package checks from the built workspace with the Atlas overlay sourced.

```bash
cd ~/amr_ws
colcon test --parallel-workers 2 --return-code-on-test-failure
colcon test-result --verbose
```

## Known limitations

- Validation covers simulation. Sampled Gazebo poses and collision geometry provide the clearance estimates. Atlas lacks contact sensors, and ground-truth samples were 0.476 simulated seconds apart during obstacle insertion.
- A lifecycle startup failure and a canceled setup goal are recorded separately from the accepted suite. An earlier RViz shutdown crashed with SIGABRT. One bounded retest exited cleanly. [Excluded runs and shutdown evidence](docs/results/m64_t6/report.md)
- WSL2 graphics load can slow the simulation. Bridged scans report zero scan time and time increment. An earlier 10.294% yaw error remains unexplained. [Validation history](TASKS.md)

## Roadmap

| Milestone | Scope | Status |
| --- | --- | --- |
| M0 | ROS 2 and Gazebo environment | Complete |
| M1 | Robot model and TF | Complete |
| M2 | Differential drive, physics and odometry | Complete |
| M3 | LiDAR and warehouse simulation | Complete |
| M4 | SLAM Toolbox mapping | Complete |
| M5 | AMCL localization | Complete |
| M6 | Nav2 single-goal navigation and replanning | Complete |
| M7 | C++ velocity guard | Planned |
| M8 | Python waypoint mission manager | Planned |
| M9 | Integrated bringup and reproducibility | Planned |

[Design decisions](PROJECT_CONTEXT.md) · [Development plan](PLAN.md) · [Milestone evidence](TASKS.md)
