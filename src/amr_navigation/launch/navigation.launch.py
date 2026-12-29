from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EqualsSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_share = FindPackageShare(package='amr_navigation')
    safety_share = FindPackageShare(package='amr_safety')
    default_params = PathJoinSubstitution([nav_share, 'config', 'nav2.yaml'])
    default_guard_params = PathJoinSubstitution([safety_share, 'config', 'guard.yaml'])
    safety_launch = PathJoinSubstitution(
        [safety_share, 'launch', 'safety.launch.py']
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    guard_params_file = LaunchConfiguration('guard_params_file')
    autostart = LaunchConfiguration('autostart')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    launch_guard = LaunchConfiguration('launch_guard')
    log_level = LaunchConfiguration('log_level')

    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    tf_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    nav_nodes = GroupAction(
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[params_file],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=tf_remappings,
            ),
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=[params_file],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=tf_remappings + [('cmd_vel', '/cmd_vel_nav')],
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[params_file],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=tf_remappings + [('cmd_vel', '/cmd_vel_nav')],
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[params_file],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=tf_remappings,
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                parameters=[params_file],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=tf_remappings + [
                    ('cmd_vel', '/cmd_vel_nav'),
                    ('cmd_vel_smoothed', cmd_vel_topic),
                ],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[
                    {'autostart': autostart},
                    {'bond_timeout': 4.0},
                    {'node_names': lifecycle_nodes},
                ],
            ),
        ]
    )

    guard_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(safety_launch),
        condition=IfCondition(launch_guard),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': guard_params_file,
            'log_level': log_level,
        }.items(),
    )

    bypass_warning = LogInfo(
        condition=IfCondition(
            EqualsSubstitution(cmd_vel_topic, '/cmd_vel')
        ),
        msg=(
            '[WARN] navigation.launch.py: cmd_vel_topic=/cmd_vel '
            '(explicit legacy M6 bypass mode; do not run with velocity_guard).'
        ),
    )

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to Nav2 parameters YAML file',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            choices=['true', 'false'],
            description='Automatically start navigation lifecycle nodes',
        ),
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='/cmd_vel_requested',
            description=(
                'Output Twist topic for velocity_smoother '
                '(default /cmd_vel_requested for M7 guard; '
                'pass /cmd_vel with launch_guard:=false for legacy M6)'
            ),
        ),
        DeclareLaunchArgument(
            'launch_guard',
            default_value='true',
            choices=['true', 'false'],
            description=(
                'Launch velocity_guard as the sole /cmd_vel publisher '
                '(set false for explicit legacy M6 or external guard)'
            ),
        ),
        DeclareLaunchArgument(
            'guard_params_file',
            default_value=default_guard_params,
            description='Full path to velocity_guard parameters YAML file',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Log level for navigation nodes',
        ),
        bypass_warning,
        nav_nodes,
        guard_include,
    ])
