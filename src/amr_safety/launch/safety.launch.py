from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    safety_share = FindPackageShare(package='amr_safety')
    default_params = PathJoinSubstitution([safety_share, 'config', 'guard.yaml'])

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')

    guard_node = Node(
        package='amr_safety',
        executable='velocity_guard',
        name='velocity_guard',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to velocity_guard parameters YAML file',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Log level for velocity_guard',
        ),
        guard_node,
    ])
