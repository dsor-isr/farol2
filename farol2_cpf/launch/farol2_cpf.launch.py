"""One CPF participant, exchanging event-triggered gamma directly over DDS."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def _launch(context):
    name = LaunchConfiguration('vehicle_name').perform(context)
    vehicle_id = int(LaunchConfiguration('vehicle_id').perform(context))
    profile = LaunchConfiguration('config_to_use').perform(context)
    fleet = LaunchConfiguration('fleet_name').perform(context)
    namespace = f'/{name}{vehicle_id}'
    bringup = Path(get_package_share_directory('farol2_bringup')) / 'config' / name
    vehicle_config = bringup / 'default' / 'cpf.yaml'
    if not vehicle_config.is_file():
        raise RuntimeError(f'Required vehicle CPF configuration not found: {vehicle_config}')
    params = [str(vehicle_config)]
    # The package YAML is a reference only; selected profiles optionally override the vehicle.
    override = bringup / profile / 'cpf.yaml'
    if profile != 'default' and override.is_file():
        params.append(str(override))
    # Identity and clock always come from launch, after YAML overrides.
    params.append({'vehicle_id': vehicle_id,
                   'use_sim_time': LaunchConfiguration('use_sim_time')})
    return [Node(
        package='farol2_cpf', executable='cpf_node', name='cpf',
        namespace=f'{namespace}/cooperative', output='screen', parameters=params,
        remappings=[
            ('path_data', f'{namespace}/path_following/path_data'),
            ('vc', f'{namespace}/path_following/vc'),
            ('mission_status', f'{namespace}/mission_status'),
            ('network_gamma', f'/cpf/{fleet}/gamma'),
            ('start', f'{namespace}/cooperative/Start'),
            ('stop', f'{namespace}/cooperative/Stop'),
            ('change_topology', f'{namespace}/cooperative/ChangeTopology'),
        ])]


def generate_launch_description():
    """Declare vehicle identity, configuration, clock, and cooperative fleet."""
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_name', default_value='mred'),
        DeclareLaunchArgument('vehicle_id', default_value='0'),
        DeclareLaunchArgument('config_to_use', default_value='default'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('fleet_name', default_value='medusas'),
        OpaqueFunction(function=_launch),
    ])
