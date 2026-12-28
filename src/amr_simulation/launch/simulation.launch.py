from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def make_spawn_action(context):
    world_name = LaunchConfiguration('world').perform(context)
    return [ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            (
                'attempt=0; '
                f'until gz topic -e -t /world/{world_name}/clock -n 1 '
                '>/dev/null 2>&1; do '
                'attempt=$((attempt + 1)); '
                'if [ "$attempt" -ge 100 ]; then '
                'echo "Timed out waiting for Gazebo world clock"; exit 1; '
                'fi; '
                'sleep 0.1; '
                'done; '
                'exec ros2 run ros_gz_sim create '
                f'-world {world_name} '
                '-topic /robot_description '
                '-name atlas '
                '-allow_renaming false '
                '-x 0 -y 0 -z 0'
            ),
        ],
        output='screen',
    )]


def generate_launch_description():
    description_share = FindPackageShare(package='amr_description')
    simulation_share = FindPackageShare(package='amr_simulation')

    urdf_file = PathJoinSubstitution(
        [description_share, 'urdf', 'amr.urdf.xacro']
    )
    world_launch = PathJoinSubstitution(
        [simulation_share, 'launch', 'world.launch.py']
    )
    bridge_config = PathJoinSubstitution(
        [simulation_share, 'config', 'bridge.yaml']
    )
    rviz_config = PathJoinSubstitution(
        [simulation_share, 'rviz', 'simulation.rviz']
    )

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    world = LaunchConfiguration('world')

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' ',
            urdf_file,
            ' gazebo:=true',
        ]),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(world_launch),
        launch_arguments={
            'gui': gui,
            'world': world,
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[
            {
                'config_file': bridge_config,
            }
        ],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': True,
            }
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(rviz),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            choices=['true', 'false'],
            description='Launch the Gazebo GUI',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            choices=['true', 'false'],
            description='Launch RViz2',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            choices=['warehouse', 'empty_warehouse'],
            description='Gazebo world name (matches worlds/<world>.sdf)',
        ),
        gazebo,
        bridge,
        robot_state_publisher,
        OpaqueFunction(function=make_spawn_action),
        rviz,
    ])
