from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_share = FindPackageShare(package='amr_navigation')
    default_params = PathJoinSubstitution([nav_share, 'config', 'nav2.yaml'])

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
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
            default_value='/cmd_vel',
            description=(
                'Final output Twist topic for velocity_smoother '
                '(use /cmd_vel_requested in M7)'
            ),
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Log level for navigation nodes',
        ),
        nav_nodes,
    ])
