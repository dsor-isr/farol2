"""Start one independent simulation world: its clock, in its own ROS domain."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from farol2_sim.simulation_launch_utils import (
    DEFAULT_WORLD, configure_domain, ensure_clock_unowned, load_world)


def _start_world(context):
    world = LaunchConfiguration('world').perform(context)
    origin = load_world(world)['origin']
    speedup = LaunchConfiguration('speedup').perform(context)
    try:
        speedup_value = float(speedup)
    except ValueError:
        speedup_value = 0.0
    if not speedup_value > 0 or speedup_value == float('inf'):
        raise RuntimeError(f'speedup must be a positive number, got {speedup!r}')
    ensure_clock_unowned(context.environment['ROS_DOMAIN_ID'])
    return [
        LogInfo(msg=f"World {world}: origin {origin['latitude']}, {origin['longitude']}; "
                    f"vehicles join it with world:={world}"),
        Node(
            package='farol2_sim', executable='sim_clock', name='sim_clock',
            namespace='world', output='screen',
            parameters=[{'use_sim_time': False, 'speedup': speedup_value}],
            on_exit=Shutdown(reason='World clock exited'),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'ros_domain_id', default_value='0',
            description='DDS domain for this world instance (0..232); defaults to 0.'),
        DeclareLaunchArgument(
            'world', default_value=DEFAULT_WORLD,
            description='World to start: farol2_sim/worlds/<world>.yaml.'),
        DeclareLaunchArgument(
            'speedup', default_value='1.0',
            description='Simulated seconds per wall second, positive.'),
        OpaqueFunction(function=configure_domain),
        OpaqueFunction(function=_start_world),
    ])
