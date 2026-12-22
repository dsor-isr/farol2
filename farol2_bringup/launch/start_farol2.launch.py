# Explicit, hand-edited Farol stack orchestrator (replaces old process.yaml)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition

def generate_launch_description():
    # Arguments for vehicle identity and config
    vehicle_name_arg = DeclareLaunchArgument(
        'vehicle_name', default_value='magicelectric', description='Vehicle name.'
    )
    vehicle_id_arg = DeclareLaunchArgument(
        'vehicle_id', default_value='0', description='Vehicle ID.'
    )
    
    config_to_use_arg = DeclareLaunchArgument(
        'config_to_use', default_value='default', description='Config folder to use.'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false', description='Use simulation time for Farol stack.'
    )
    cpf_arg = DeclareLaunchArgument('cpf', default_value='true',
        description='Launch the cooperative path-following node (initially stopped).')
    cpf_fleet_arg = DeclareLaunchArgument('cpf_fleet', default_value='medusas',
        description='Fleet sharing CPF gamma over DDS.')

    #########################
    ## PROCESS LAUNCHES    ##
    #########################

    tf_static = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('farol2_description'), 'launch', 'tf_static.launch.py'
            ])
        ]),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items()
    )

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('farol2_nav'), 'launch', 'farol2_nav.launch.py'
            ])
        ]),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'config_to_use': LaunchConfiguration('config_to_use'),
            'sample_and_hold': 'false',
            'filter_node': 'true',
        }.items()
    )

    allocation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('farol2_allocation'), 'launch', 'farol2_allocation.launch.py'
            ])
        ]),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }.items()
    )

    inner_loop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('farol2_inner_loop'), 'launch', 'farol2_inner_loop.launch.py'
            ])
        ]),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'config_to_use': LaunchConfiguration('config_to_use'),
            'pid': 'true',
        }.items()
    )

    waypoint = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('farol2_waypoint'), 'launch', 'farol2_waypoint.launch.py'
            ])
        ]),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'config_to_use': LaunchConfiguration('config_to_use'),
        }.items()
    )

    path_following = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('farol2_path_following'), 'launch', 'farol2_path_following.launch.py'
            ])
        ]),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'config_to_use': LaunchConfiguration('config_to_use'),
            # Example: add custom args here if needed
        }.items()
    )

    planning = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('farol2_planning'), 'launch', 'farol2_planning.launch.py'
            ])
        ]),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'config_to_use': LaunchConfiguration('config_to_use'),
        }.items()
    )

    cpf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('farol2_cpf'), 'launch', 'farol2_cpf.launch.py'])),
        condition=IfCondition(LaunchConfiguration('cpf')),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'config_to_use': LaunchConfiguration('config_to_use'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'fleet_name': LaunchConfiguration('cpf_fleet'),
        }.items(),
    )

    distributed_planning = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('farol2_motion_planning'), 'launch', 'distributed_planner.launch.py'
            ])
        ]),
        launch_arguments={
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'vehicle_id': LaunchConfiguration('vehicle_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'config_to_use': LaunchConfiguration('config_to_use'),
        }.items()
    )
    # --- END EDIT ---

    return LaunchDescription([
        # args
        vehicle_name_arg,
        vehicle_id_arg,
        config_to_use_arg,
        use_sim_time_arg,
        cpf_arg,
        cpf_fleet_arg,
        # launches (one per package)
        tf_static,
        nav,
        allocation,
        inner_loop,
        waypoint,
        path_following,
        planning,
        cpf,
        distributed_planner,
    ])
