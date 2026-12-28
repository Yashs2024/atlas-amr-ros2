from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def launch_gazebo(context):
    world_name = LaunchConfiguration('world').perform(context)
    world_file = PathJoinSubstitution([
        FindPackageShare(package='amr_simulation'), 'worlds', f'{world_name}.sdf'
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
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            choices=['warehouse', 'empty_warehouse'],
            description='Gazebo world name (matches worlds/<world>.sdf)',
        ),
        OpaqueFunction(function=launch_gazebo),
    ])
