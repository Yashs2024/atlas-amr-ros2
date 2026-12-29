from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _on_gazebo_exit(event, context):
    # During SIGINT/SIGTERM teardown, LaunchService already sets context.is_shutdown=True.
    # Re-emitting Shutdown() races with launch_ros's ROSAdapter.shutdown() and causes rc=1.
    if context.is_shutdown:
        return None
    return [Shutdown(reason=f'Gazebo exited with code {event.returncode}')]


def launch_gazebo(context):
    world_name = LaunchConfiguration('world').perform(context)
    world_file = PathJoinSubstitution([
        FindPackageShare(package='amr_simulation'), 'worlds', f'{world_name}.sdf'
    ])
    args = ['gz', 'sim', '-r']
    if LaunchConfiguration('gui').perform(context) == 'false':
        args.append('-s')

    # Signal gz directly so Harmonic can stop and reap its server and GUI.
    gz_proc = ExecuteProcess(
        cmd=[*args, '-v', '1', world_file, '--force-version', '8'],
        name='gazebo',
        output='screen',
        shell=False,
    )
    return [
        gz_proc,
        RegisterEventHandler(
            OnProcessExit(target_action=gz_proc, on_exit=_on_gazebo_exit)
        ),
    ]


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
