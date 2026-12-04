from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition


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

  use_sim_time_arg = DeclareLaunchArgument(
    'use_sim_time',
    default_value='false',
    description='Use simulation time'
  )

  config_to_use = DeclareLaunchArgument(
    'config_to_use',
    default_value='default',
    description='Config folder to use.'
  )

  vehicle_ns = PythonExpression(["'", LaunchConfiguration('vehicle_name'), "' + '", LaunchConfiguration('vehicle_id'), "'"])

  ###################################
  # Define parameters for all nodes #
  ###################################
  params = [
            # vehicle namespace
            {'vehicle_id': LaunchConfiguration('vehicle_id')},
            {'vehicle_name': LaunchConfiguration('vehicle_name')},
            {'frame_prefix': [vehicle_ns, TextSubstitution(text='/')]},
            {'use_sim_time': LaunchConfiguration('use_sim_time')},

            # load default nav configs
            PathJoinSubstitution([
              FindPackageShare('farol2_bringup'),
              'config',
              LaunchConfiguration('vehicle_name'),
              'default',
              'nav.yaml'
            ]),
            # override config — same path as default when config_to_use == 'default'
          #   PathJoinSubstitution([
          #     FindPackageShare('farol2_bringup'),
          #     'config',
          #     LaunchConfiguration('vehicle_name'),
          #     LaunchConfiguration('config_to_use'),
          #     'nav.yaml'
          #   ]),
          ]


  ###################
  # Nodes to launch #
  ###################

  filter_node = Node(
    package='farol2_nav',
    namespace=PathJoinSubstitution([vehicle_ns]),
    executable='filter_node',
    name='navigation_filter',
    output='screen',
    condition=IfCondition(LaunchConfiguration('filter_node')),
    parameters=params,
    remappings=[
      # Subscribers
      ('imu', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/imu')]),
      ('gnss', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/gnss')]),
      ('ned_utm', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/ned_utm')]),
      ('velocity_over_ground', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/velocity_over_ground')]),
      ('velocity_through_water', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/velocity_through_water')]),
      ('current_velocity', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/current_velocity')]),
      ('depth', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/depth')]),
      ('altimeter', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/altimeter')]),
      ('altitude', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/altitude')]),
      ('control_surface_angle', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/control_surface_angle')]),
      ('thruster_rpm', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/measurement/thruster_rpm')]),
      # Publishers
      ('state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/nav/filter/state')]),
      ##############################################################################################################################
      ## this needs to be like this because the rcl library doesnt support wildcards in remaping.
      ##  it is only possible via the cli. if it changes in the future it should work like this:
      ##
      # ('/**/state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/nav/\\1/state')]),
      ##
      ## instead we roll like this, every new filter plugin needs to be added here manually:
      ##############################################################################################################################
      ('sample_and_hold/state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/nav/sample_and_hold/state')]),
      ('water_velocity_predictor/state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/nav/water_velocity_predictor/state')]),
      ('current_estimator/state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/nav/current_estimator/state')]),
      ('horizontal_ckf/state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/nav/horizontal_ckf/state')]),
      ('yaw_rate_ekf/state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/nav/yaw_rate_ekf/state')]),
    ]
  )


  ######################################################
  # Return launch description with arguments and nodes #
  ######################################################
  return LaunchDescription([
    # launch arguments
    vehicle_id_arg,
    vehicle_name_arg,
    use_sim_time_arg,
    config_to_use,
    # nodes
    filter_node,
  ])
