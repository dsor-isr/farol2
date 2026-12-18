from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from farol2_sim.simulation_launch_utils import (
  DEFAULT_WORLD, configure_domain, current_parameters, initial_state_overrides, load_world,
  node_parameter_file, wait_for_clock)


def _start_simulator(context):
  def argument(name):
    return LaunchConfiguration(name).perform(context)

  # The world (its origin), the current and the start pose, checked before
  # waiting for the clock.
  parameters = {'environment': {
    **load_world(argument('world')),
    'current': current_parameters(argument('current_speed'), argument('current_angle')),
  }}
  initial_state = initial_state_overrides(argument('initial_position'), argument('initial_yaw'))
  if initial_state:
    parameters['initial_state'] = initial_state
  wait_for_clock(context.environment['ROS_DOMAIN_ID'], argument('clock_timeout'))
  return [_vehicle_sim_node([node_parameter_file('vehicle_sim', parameters)])]


def _vehicle_sim_node(overrides=()):
  vehicle_ns = PythonExpression(["'", LaunchConfiguration('vehicle_name'), "' + '", LaunchConfiguration('vehicle_id'), "'"])

  ##############################################################
  # Parameters — vehicle sim nodes are driven by the /clock pub #
  ##############################################################
  params = [
    {'vehicle_name': LaunchConfiguration('vehicle_name')},
    {'vehicle_id': LaunchConfiguration('vehicle_id')},
    {'frame_prefix': [vehicle_ns, TextSubstitution(text='/')]},

    # default sim config
    PathJoinSubstitution([
      FindPackageShare('farol2_bringup'),
      'config',
      LaunchConfiguration('vehicle_name'),
      'default',
      'sim.yaml'
    ]),
    # Selected config overlays the default (same file for config_to_use=default).
    PathJoinSubstitution([
      FindPackageShare('farol2_bringup'), 'config',
      LaunchConfiguration('vehicle_name'), LaunchConfiguration('config_to_use'), 'sim.yaml'
    ]),

    # World, current and start pose from the launch arguments.
    *overrides,

    {'use_sim_time': True},
  ]

  ###################
  # Nodes to launch #
  ###################
  
  return Node(
    package='farol2_sim',
    namespace=[vehicle_ns, '/sim'],
    executable='vehicle_sim',
    name='vehicle_sim',
    output='screen',
    parameters=params,
    remappings=[
      # Subscribers
      ('rudder_cmd', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sim/rudder_cmd')]),
      ('rpm_command', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/allocation/rpm_command')]),
      ('control_surface_angle_ref', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/allocation/control_surface_angle')]),
      # Publishers
      ('position', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sim/position')]),
      ('body_velocity', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sim/body_velocity')]),
      ('orientation', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sim/orientation')]),
      ('orientation_rate', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sim/orientation_rate')]),
      ('body_acceleration', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sim/body_acceleration')]),
      ('angular_acceleration', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sim/angular_acceleration')]),
      ('joint_states', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/joint_states')]),
      ('control_surface_angle', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/control_surface_angle')]),
      ('imu', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/imu')]),
      ('gnss', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/gnss')]),
      ('ned_utm', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/ned_utm')]),
      ('velocity_over_ground', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/velocity_over_ground')]),
      ('velocity_through_water', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/velocity_through_water')]),
      ('depth', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/depth')]),
      ('altimeter', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/altimeter')]),
      ('thruster_rpm', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/sensor/thruster_rpm')]),
    ]
  )


def generate_launch_description():

  ####################
  # Launch arguments #
  ####################
  vehicle_id_arg = DeclareLaunchArgument(
    'vehicle_id',
    default_value='0',
    description='Vehicle ID'
  )

  vehicle_name_arg = DeclareLaunchArgument(
    'vehicle_name',
    default_value='vehicle',
    description='Vehicle name'
  )

  config_to_use = DeclareLaunchArgument(
    'config_to_use',
    default_value='default',
    description='Config folder to use.'
  )

  ######################################################
  # Return launch description with arguments and nodes #
  ######################################################
  return LaunchDescription([
    vehicle_id_arg,
    vehicle_name_arg,
    config_to_use,
    DeclareLaunchArgument('world', default_value=DEFAULT_WORLD,
      description='World to join: farol2_sim/worlds/<world>.yaml; use the same as the world launcher.'),
    DeclareLaunchArgument('current_speed', default_value='0.0',
      description='Water current in m/s; use the same for every vehicle of a world.'),
    DeclareLaunchArgument('current_angle', default_value='0.0',
      description='Direction the current flows toward, degrees clockwise from north.'),
    DeclareLaunchArgument('ros_domain_id',
      default_value='0',
      description='DDS domain of the world to join.'),
    DeclareLaunchArgument('clock_timeout', default_value='5.0',
      description='Wall seconds to wait for advancing /clock.'),
    DeclareLaunchArgument('initial_position', default_value='',
      description='Start position [north, east, down] in m; empty keeps the vehicle config.'),
    DeclareLaunchArgument('initial_yaw', default_value='',
      description='Start heading in degrees clockwise from north, level; empty keeps the vehicle config.'),
    OpaqueFunction(function=configure_domain),
    OpaqueFunction(function=_start_simulator),
  ])
