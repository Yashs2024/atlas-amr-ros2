# Atlas AMR — AI Handoff

Current task: M1 complete; Git checkpoint prepared for owner approval (2026-12-27).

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

Next action:
M1 is finalized and ready for a Git checkpoint/owner approval. Do not begin M2.
