"""Join an existing world with three Medusas and native DDS CPF participants."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch three scoped vehicle stacks in an existing simulation world."""
    vehicles = []
    for name, vehicle_id in [('mred', '0'), ('myellow', '1'), ('mblack', '2')]:
        vehicles.append(GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('farol2_bringup'), 'launch', 'start_vehicle_sim.launch.py'])),
            launch_arguments={
                'vehicle_name': name, 'vehicle_id': vehicle_id,
                'config_to_use': LaunchConfiguration('config_to_use'),
                'ros_domain_id': LaunchConfiguration('ros_domain_id'),
                'world_config': LaunchConfiguration('world_config'),
                'clock_timeout': LaunchConfiguration('clock_timeout'),
                'cpf': 'true', 'cpf_fleet': LaunchConfiguration('cpf_fleet'),
            }.items(),
        )]))
    return LaunchDescription([
        DeclareLaunchArgument('ros_domain_id', default_value='0'),
        DeclareLaunchArgument('config_to_use', default_value='default'),
        DeclareLaunchArgument('cpf_fleet', default_value='medusas'),
        DeclareLaunchArgument('clock_timeout', default_value='5.0'),
        DeclareLaunchArgument('world_config', default_value=PathJoinSubstitution([
            FindPackageShare('farol2_bringup'), 'config', 'simple_world.yaml'])),
        *vehicles,
    ])
