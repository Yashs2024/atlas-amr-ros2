from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_share = FindPackageShare(package='amr_navigation')
    nav2_bringup_share = FindPackageShare(package='nav2_bringup')

    default_map = PathJoinSubstitution([nav_share, 'maps', 'warehouse.yaml'])
    default_params = PathJoinSubstitution([nav_share, 'config', 'amcl.yaml'])
    nav2_loc_launch = PathJoinSubstitution(
        [nav2_bringup_share, 'launch', 'localization_launch.py']
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_loc_launch),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_yaml,
            'params_file': params_file,
            'autostart': autostart,
            'use_composition': use_composition,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Full path to map YAML file to load',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to AMCL/map_server parameters YAML',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            choices=['true', 'false'],
            description='Automatically start localization lifecycle nodes',
        ),
        DeclareLaunchArgument(
            'use_composition',
            default_value='False',
            choices=['True', 'False'],
            description='Use composed container if True',
        ),
        localization,
    ])
