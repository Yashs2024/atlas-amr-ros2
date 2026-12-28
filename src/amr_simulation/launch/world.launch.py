from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def launch_gazebo(context):
    world_file = PathJoinSubstitution([
        FindPackageShare(package='amr_simulation'), 'worlds', 'empty_warehouse.sdf'
    ])
    args = ['gz', 'sim', '-r']
    if LaunchConfiguration('gui').perform(context) == 'false':
        args.append('-s')

    # Signal gz directly so Harmonic can stop and reap its server and GUI.
    return [ExecuteProcess(
        cmd=[*args, '-v', '1', world_file, '--force-version', '8'],
        name='gazebo',
        output='screen',
        shell=False,
        on_exit=Shutdown(),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            choices=['true', 'false'],
            description='Launch the Gazebo GUI',
        ),
        OpaqueFunction(function=launch_gazebo),
    ])
