from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    slam_params_default = PathJoinSubstitution([
        FindPackageShare(package='amr_navigation'), 'config', 'slam.yaml'
    ])
    slam_launch = PathJoinSubstitution([
        FindPackageShare(package='slam_toolbox'), 'launch', 'online_async_launch.py'
    ])

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')

    online_async_slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
            'autostart': 'true',
            'use_lifecycle_manager': 'false',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='Use simulation/Gazebo clock',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=slam_params_default,
            description='Full path to SLAM Toolbox parameters YAML',
        ),
        online_async_slam,
    ])
