**Harmonic & Jazzy Compatibility Gate**
Confirm ROS 2 Jazzy pairs with Gazebo Harmonic (`gz-sim8`) and `ros_gz` 1.0.x using `gz-sim-*-system` libraries and `gz::sim::systems::*` namespaces—not Gazebo Classic plugins or `gz_server.launch.py` (absent in Jazzy). Launch worlds via `ros_gz_sim` `gz_sim.launch.py` (`-r` run, `-s` headless) and spawn via `ros_gz_sim` `create` from `/robot_description`. Keep `geometry_msgs/msg/Twist` unstamped and re-run M1 URDF validation before any edit.

**M2.1 — `amr_simulation` Package & SDF World**

* Create `~/amr_ws/src/amr_simulation` (`ament_cmake`, Apache-2.0), installing `worlds/`, `config/`, and `launch/`.
* Depend on `amr_description`, `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `xacro`, `launch`, `launch_ros`, and `ament_index_python`.
* Add `worlds/empty_warehouse.sdf`: flat floor, lighting, typical 1 ms physics step, and explicit `Physics`, `UserCommands`, and `SceneBroadcaster` plugins (listing any world plugin overrides Harmonic's `server.config` defaults; defer `Sensors` to M3).
* **Accept:** `colcon build --symlink-install --packages-up-to amr_simulation --parallel-workers 2` passes and the empty world loads cleanly.



**M2.2 — `amr.gazebo.xacro` & URDF-to-SDF Conversion**

* Add `amr_description/urdf/amr.gazebo.xacro`, preserving M1 geometry (`0.36×0.30×0.12 m` chassis, `0.03 m` clearance, `0.05 m` wheel radius, `0.035 m` width, `0.34 m` separation, `0.015 m` rear caster at `x=-0.145 m`, CoM `x=-0.045 m`, `0.03×0.05 m` pedestal, `laser_link` at `z=0.22 m`, `5 kg` mass), unrotated wheel inertia (`Iyy=0.0004375`, `Ixx=Izz=0.0002545`), and `base_link` TF root.
* Set low caster friction, drive-wheel traction friction, `JointStatePublisher` (both wheels), and `DiffDrive` (`left_wheel_joint`, `right_wheel_joint`, `odom_publish_frequency` 25 Hz, `frame_id` `odom`, `child_frame_id` `base_link`, `/model/atlas/*` topics).
* Configure speed bounds (`±0.25 m/s`, `±0.8 rad/s`) plus Harmonic DiffDrive linear/angular acceleration limits (starting estimate: `~0.5 m/s²`, `~1.5 rad/s²`, unverified until pitch-tested).
* Inspect conversion via `gz sdf -p` and `gz sdf --check` so fixed-joint lumping preserves mass, CoM, wheel inertia orientation, and contacts.
* **Accept:** Clean Xacro expansion, passing M1 checks, and valid SDF.



**M2.3 — ROS–Gazebo Bridges & Launch**

* Inspect live topics via `gz topic -l`, then map `config/bridge.yaml` using `ros_gz_bridge` `parameter_bridge`:
* `/clock`: `gz.msgs.Clock` → `rosgraph_msgs/msg/Clock` (`GZ_TO_ROS`)
* `/cmd_vel`: `geometry_msgs/msg/Twist` → `/model/atlas/cmd_vel` `gz.msgs.Twist` (`ROS_TO_GZ`)
* `/odom`: `/model/atlas/odometry` `gz.msgs.Odometry` → `nav_msgs/msg/Odometry` (`GZ_TO_ROS`)
* `/tf`: `/model/atlas/tf` `gz.msgs.Pose_V` → `tf2_msgs/msg/TFMessage` (`GZ_TO_ROS`, DiffDrive only)
* `/joint_states`: Gazebo joint-state `gz.msgs.Model` → `sensor_msgs/msg/JointState` (`GZ_TO_ROS`)


* Add `launch/simulation.launch.py` (`gui:=true|false`, default `true`, `use_sim_time:=true`), spawning `atlas`, running `robot_state_publisher`, disabling `joint_state_publisher_gui`, and enabling shutdown cleanup.
* **Accept:** One publisher each for `/clock`, `/joint_states`, and `odom → base_link`.



**M2.4 — Motion, Odometry & TF Verification**

* Test open-space forward (`0.15 m/s`) and turn (`0.5 rad/s`) commands with explicit zero stops; verify `/clock`, `/odom`, `/joint_states`, rotating wheel TF, and Gazebo pose match sign and rate.
* **Accept:** Stable spawn, monotonic `/clock`, and intact `odom → base_link → {chassis, wheels, caster, laser}` TF.



**M2.5 — Acceleration-Limit & Pitch Tests**

* Run max-accel/decel steps (`0 ↔ ±0.25 m/s`, reverse braking, `±0.8 rad/s` spin) against configured limits, recording chassis pitch under accel/decel, wheel slip, and `caster_link` contact.
* Tune acceleration limits—not M1 geometry—if lift or tipping appears; log peak pitch, final limits, video/data, and commit M2.
* **Accept:** Maintained wheel/caster contact without chassis grounding or tipping under approved limits.
