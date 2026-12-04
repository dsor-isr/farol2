from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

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
            {'vehicle_name': LaunchConfiguration('vehicle_name')},
            {'vehicle_id': LaunchConfiguration('vehicle_id')},
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            
            # load default console configs
            PathJoinSubstitution([
              FindPackageShare('farol2_bringup'),
              'config',
              LaunchConfiguration('vehicle_name'),
              'default',
              'addons.yaml'
            ]),
            # override config — same path as default when config_to_use == 'default'
            # PathJoinSubstitution([
            #   FindPackageShare('farol2_bringup'),
            #   'config',
            #   LaunchConfiguration('vehicle_name'),
            #   LaunchConfiguration('config_to_use'),
            #   'addons.yaml'
            # ]),
          ]


  ###################
  # Nodes to launch #
  ###################

  console_server_node = Node(
    package='farol2_console',
    namespace=PathJoinSubstitution([vehicle_ns, 'addons']),
    executable='console_server',
    name='console_server',
    output='screen',
    additional_env={
      'PYTHONWARNINGS': "ignore:'cgi' is deprecated and slated for removal in Python 3.13:DeprecationWarning,ignore:'cgitb' is deprecated and slated for removal in Python 3.13:DeprecationWarning",
    },
    parameters=params,
    remappings=[
      # Services
      ('wp_standard', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/waypoint/send_wp_standard')]),
    ],
  )

  nav2console_state_node = Node(
    package='farol2_console',
    namespace=PathJoinSubstitution([vehicle_ns, 'addons']),
    executable='nav2console_state_node',
    name='nav2console_state',
    output='screen',
    parameters=params,
    remappings=[
      # Subscribers
      ('nav_state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/nav/filter/state')]),
      # Publishers
      ('console_state', [TextSubstitution(text='/'), vehicle_ns, TextSubstitution(text='/State')]),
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
    # console_server_node,
    # nav2console_state_node
  ])