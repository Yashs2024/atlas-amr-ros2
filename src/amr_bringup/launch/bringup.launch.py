# Copyright 2026 Yash Surve
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Unified mode-based bringup launch file for Atlas AMR (M9.1).

Reuses verified component launch files without duplicating Gazebo,
robot_state_publisher, velocity_guard, lifecycle managers, or RViz2.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

VALID_MODES = ('description', 'mapping', 'navigation', 'mission')


def _build_mode_actions(context):
    """Validate selected mode and compose only the required subsystems."""
    mode = LaunchConfiguration('mode').perform(context).strip()
    if mode not in VALID_MODES:
        raise ValueError(
            f"Invalid mode '{mode}'. Expected one of: {', '.join(VALID_MODES)}."
        )

    gui = LaunchConfiguration('gui').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    start_mission = LaunchConfiguration('start_mission').perform(context)

    if start_mission == 'true' and mode != 'mission':
        raise ValueError(
            f"start_mission:=true is only valid with mode:=mission (got mode:='{mode}')."
        )

    description_share = FindPackageShare(package='amr_description')
    simulation_share = FindPackageShare(package='amr_simulation')
    navigation_share = FindPackageShare(package='amr_navigation')
    safety_share = FindPackageShare(package='amr_safety')

    if mode == 'description':
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([description_share, 'launch', 'display.launch.py'])
                ),
                launch_arguments={
                    'gui': gui,
                    'rviz': rviz,
                }.items(),
            ),
        ]

    # Operational modes (mapping, navigation, mission) share one simulation stack
    # with RViz suppressed in simulation.launch.py so only one mode-specific RViz2 starts.
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([simulation_share, 'launch', 'simulation.launch.py'])
            ),
            launch_arguments={
                'gui': gui,
                'rviz': 'false',
                'world': LaunchConfiguration('world'),
            }.items(),
        ),
    ]

    if mode == 'mapping':
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([safety_share, 'launch', 'safety.launch.py'])
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'params_file': LaunchConfiguration('guard_params_file'),
                    'log_level': LaunchConfiguration('log_level'),
                }.items(),
            )
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([navigation_share, 'launch', 'mapping.launch.py'])
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'slam_params_file': LaunchConfiguration('slam_params_file'),
                }.items(),
            )
        )
        if rviz == 'true':
            actions.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    arguments=[
                        '-d',
                        PathJoinSubstitution([navigation_share, 'rviz', 'mapping.rviz']),
                    ],
                    parameters=[{'use_sim_time': True}],
                    output='screen',
                )
            )
        actions.append(
            LogInfo(
                msg=(
                    '[amr_bringup] mapping mode ready: drive manually in a separate '
                    'terminal via: ros2 run teleop_twist_keyboard teleop_twist_keyboard '
                    '--ros-args -r cmd_vel:=/cmd_vel_requested'
                )
            )
        )
        return actions

    # navigation and mission modes share localization + guarded Nav2 (single velocity_guard
    # launched inside amr_navigation/launch/navigation.launch.py).
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([navigation_share, 'launch', 'localization.launch.py'])
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('amcl_params_file'),
                'autostart': LaunchConfiguration('autostart'),
                'use_composition': LaunchConfiguration('use_composition'),
            }.items(),
        )
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([navigation_share, 'launch', 'navigation.launch.py'])
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'params_file': LaunchConfiguration('nav2_params_file'),
                'guard_params_file': LaunchConfiguration('guard_params_file'),
                'autostart': LaunchConfiguration('autostart'),
                'cmd_vel_topic': '/cmd_vel_requested',
                'launch_guard': 'true',
                'log_level': LaunchConfiguration('log_level'),
            }.items(),
        )
    )

    if rviz == 'true':
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=[
                    '-d',
                    PathJoinSubstitution([navigation_share, 'rviz', 'navigation.rviz']),
                ],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )

    if mode == 'mission':
        if start_mission == 'true':
            actions.append(
                Node(
                    package='amr_mission',
                    executable='mission_manager',
                    name='mission_manager',
                    output='screen',
                    parameters=[
                        {
                            'use_sim_time': True,
                            'waypoints_file': LaunchConfiguration('waypoints_file'),
                        }
                    ],
                )
            )
        else:
            actions.append(
                LogInfo(
                    msg=(
                        '[amr_bringup] mission mode launched without auto-dispatch '
                        '(start_mission:=false). Initialize AMCL pose first, then run '
                        'ros2 run amr_mission mission_manager --ros-args '
                        '-p use_sim_time:=true (or relaunch with start_mission:=true).'
                    )
                )
            )

    return actions


def generate_launch_description():
    """Declare unified bringup arguments and dispatch selected mode."""
    navigation_share = FindPackageShare(package='amr_navigation')
    safety_share = FindPackageShare(package='amr_safety')
    mission_share = FindPackageShare(package='amr_mission')

    default_map = PathJoinSubstitution([navigation_share, 'maps', 'warehouse.yaml'])
    default_slam_params = PathJoinSubstitution([navigation_share, 'config', 'slam.yaml'])
    default_amcl_params = PathJoinSubstitution([navigation_share, 'config', 'amcl.yaml'])
    default_nav2_params = PathJoinSubstitution([navigation_share, 'config', 'nav2.yaml'])
    default_guard_params = PathJoinSubstitution([safety_share, 'config', 'guard.yaml'])
    default_waypoints = PathJoinSubstitution([mission_share, 'config', 'waypoints.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='navigation',
            choices=list(VALID_MODES),
            description='Bringup mode: description, mapping, navigation, or mission',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='false',
            choices=['true', 'false'],
            description='Enable Gazebo GUI (or joint_state_publisher_gui in description mode)',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            choices=['true', 'false'],
            description='Launch RViz2 with the mode-appropriate configuration',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            choices=['warehouse', 'empty_warehouse'],
            description='Gazebo world name passed to amr_simulation/simulation.launch.py',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Full path to map YAML passed to amr_navigation/localization.launch.py',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
            description='Full path to SLAM Toolbox YAML passed to mapping.launch.py',
        ),
        DeclareLaunchArgument(
            'amcl_params_file',
            default_value=default_amcl_params,
            description='Full path to AMCL/map_server YAML passed to localization.launch.py',
        ),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=default_nav2_params,
            description='Full path to Nav2 YAML passed to navigation.launch.py',
        ),
        DeclareLaunchArgument(
            'guard_params_file',
            default_value=default_guard_params,
            description=(
                'Full path to velocity_guard YAML forwarded to safety.launch.py '
                'or navigation.launch.py across mapping, navigation, and mission modes'
            ),
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            choices=['true', 'false'],
            description='Automatically start localization/navigation lifecycle nodes',
        ),
        DeclareLaunchArgument(
            'use_composition',
            default_value='False',
            choices=['True', 'False'],
            description='Use composed container in localization.launch.py',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Log level forwarded to navigation/safety nodes',
        ),
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=default_waypoints,
            description='Full path to waypoints YAML passed to mission_manager',
        ),
        DeclareLaunchArgument(
            'start_mission',
            default_value='false',
            choices=['true', 'false'],
            description=(
                'Explicit authorization to launch mission_manager in mission mode '
                '(false by default so bringup never auto-dispatches a mission)'
            ),
        ),
        OpaqueFunction(function=_build_mode_actions),
    ])
