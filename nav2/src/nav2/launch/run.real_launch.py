import os
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 获取与拼接默认路径
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    launch_real_dir = get_package_share_directory('launch_real')
    ground_dir = get_package_share_directory('ground')
    rviz_config_dir = os.path.join(
        nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')
    
    # 地图路径 - 默认使用学校室外地图
    # map_path = "/home/akun/workspace/Car_jetson/utils/src/pcd2pgm/pgm/real/map_room.yaml" # 实验室地图
    map_path = "/home/akun/Desktop/K8.yaml"
    # map_path = "/home/akun/workspace/Car_jetson/mapp5.yaml" # 学校室外地图

    # nav2配置路径
    nav2_dir = get_package_share_directory('nav2')
    params_dir = os.path.join(nav2_dir, 'config', 'nav2_real_params.yaml')

    # 创建 Launch 配置
    use_sim_time = launch.substitutions.LaunchConfiguration(
        'use_sim_time', default='false')
    map_yaml_path = launch.substitutions.LaunchConfiguration(
        'map', default=map_path)
    nav2_param_path = launch.substitutions.LaunchConfiguration(
        'nav2_params_file')
    use_rviz = launch.substitutions.LaunchConfiguration('use_rviz')
    use_costmap_cloud = launch.substitutions.LaunchConfiguration(
        'use_costmap_cloud')
    log_level = launch.substitutions.LaunchConfiguration('log_level')
    sensors_ready_timeout = launch.substitutions.LaunchConfiguration(
        'sensors_ready_timeout_sec')
    pothole_detector_params = launch.substitutions.LaunchConfiguration(
        'pothole_detector_params_file')
    pothole_bridge_params = launch.substitutions.LaunchConfiguration(
        'pothole_bridge_params')
    depth_camera_serial = launch.substitutions.LaunchConfiguration(
        'depth_camera_serial')
    depth_profile = launch.substitutions.LaunchConfiguration(
        'depth_module.depth_profile')
    docking_params = launch.substitutions.LaunchConfiguration(
        'relative_docking_params')
    # 三维点云转laserscan
    pointcloud2d_to_laser = launch_ros.actions.Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        remappings=[('cloud_in', '/livox_Pointcloud2'),
                        ('scan', '/scan')],
        parameters=[{
                'target_frame': 'livox_frame',
                'transform_tolerance': 0.01,
                'min_height': 0.0,
                'max_height': 2.0,
                'angle_min': -3.1415,  # -M_PI/2
                'angle_max': 3.1415,  # M_PI/2
                'angle_increment': 0.0087,  # M_PI/360.0
                'scan_time': 0.3333,
                'range_min': 0.45,
                'range_max': 30.0,
                'use_inf': True,
                'inf_epsilon': 1.0,
                'qos_overrides./cloud_in.reliability': 'best_effort',
                'qos_overrides./cloud_in.durability': 'volatile',
                'qos_overrides./scan.reliability': 'best_effort',
                'qos_overrides./scan.durability': 'volatile'
            }],
        name='pointcloud_to_laserscan'
    )

     # 发布体素点云节点
    voxel_pub = launch_ros.actions.Node(
        package='nav2_costmap_2d',
        executable='nav2_costmap_2d_cloud',
        output='screen',
        condition=IfCondition(use_costmap_cloud)
    )

    ecu_config = os.path.join(
        get_package_share_directory('cmdvel_2_ecu'), 'config', 'config.yaml')
    command_mux = launch_ros.actions.Node(
        package='charging_dock', executable='command_mux',
        name='command_mux', parameters=[docking_params], output='screen')
    docking_controller = launch_ros.actions.Node(
        package='charging_dock', executable='relative_docking_controller',
        name='relative_docking_controller', parameters=[docking_params],
        output='screen')
    ecu_converter = launch_ros.actions.Node(
        package='cmdvel_2_ecu', executable='cmdvel_2_ecu',
        name='cmdvel_to_ecu', output='screen', parameters=[
            ecu_config,
            {
                'cmd_vel_topic': '/cmd_vel_selected',
                'docking_mode': False,
                'sensors_ready_timeout_sec': ParameterValue(
                    sensors_ready_timeout, value_type=float),
            },
        ])
    converter_required = RegisterEventHandler(OnProcessExit(
        target_action=ecu_converter,
        on_exit=[EmitEvent(event=Shutdown(
            reason='required cmdvel_to_ecu process exited'))]))

    return launch.LaunchDescription([
        # pointcloud2d_to_laser,

        # 声明新的 Launch 参数
        launch.actions.DeclareLaunchArgument('use_sim_time', default_value=use_sim_time,
                                             description='Use simulation (Gazebo) clock if true'),
        launch.actions.DeclareLaunchArgument('map', default_value=map_yaml_path,
                                             description='Full path to map file to load'),
        launch.actions.DeclareLaunchArgument(
            'nav2_params_file', default_value=params_dir,
            description='Full path to the Navigation2 parameter file'),
        launch.actions.DeclareLaunchArgument('use_rviz', default_value='false',
                                             description='Start RViz for Nav2 visualization'),
        launch.actions.DeclareLaunchArgument(
            'use_costmap_cloud', default_value='false',
            description='Publish costmap voxel cloud for diagnostics'),
        launch.actions.DeclareLaunchArgument('log_level', default_value='warn',
                                             description='Nav2 logging level'),
        DeclareLaunchArgument('sensors_ready_timeout_sec'),
        DeclareLaunchArgument(
            'pothole_detector_params_file',
            default_value=os.path.join(
                ground_dir, 'config', 'pothole_detector.yaml')),
        DeclareLaunchArgument(
            'pothole_bridge_params',
            default_value=os.path.join(
                ground_dir, 'config', 'pothole_nav_bridge.yaml')),
        DeclareLaunchArgument(
            'depth_camera_serial', default_value="'117322074703'"),
        DeclareLaunchArgument(
            'depth_module.depth_profile', default_value='848x480x30'),
        DeclareLaunchArgument(
            'relative_docking_params', default_value=os.path.join(
                get_package_share_directory('charging_dock'), 'config',
                'relative_docking.yaml')),

        # Start perception with navigation. Its readiness controls only the
        # optional pothole costmap layers, never Navigation2 startup success.
        GroupAction(
            scoped=True,
            forwarding=False,
            launch_configurations={
                'use_sim_time': use_sim_time,
                'serial_no': depth_camera_serial,
                'depth_module.depth_profile': depth_profile,
                'pothole_detector_params_file': pothole_detector_params,
                'bridge_params_file': pothole_bridge_params,
            },
            actions=[launch.actions.IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    launch_real_dir, 'launch',
                    'depth_perception.launch.py')),
            )],
        ),
        GroupAction(
            scoped=True,
            forwarding=False,
            launch_configurations={
                'map': map_yaml_path,
                'use_sim_time': use_sim_time,
                'params_file': nav2_param_path,
                'log_level': log_level,
            },
            actions=[launch.actions.IncludeLaunchDescription(
                # PythonLaunchDescriptionSource(
                #     [nav2_bringup_dir, '/launch', '/bringup_launch.py']),
                PythonLaunchDescriptionSource([
                    nav2_bringup_dir, '/launch',
                    '/bringup_launch_without_amcl.py']),
                # Refer only to names retained inside this isolated group.
                launch_arguments={
                    'map': launch.substitutions.LaunchConfiguration('map'),
                    'use_sim_time': launch.substitutions.LaunchConfiguration(
                        'use_sim_time'),
                    'params_file': launch.substitutions.LaunchConfiguration(
                        'params_file'),
                    'log_level': launch.substitutions.LaunchConfiguration(
                        'log_level'),
                }.items(),
            )],
        ),
        # A detector/bridge exit intentionally does not emit launch-wide
        # Shutdown. Pothole perception is optional; a stale ready heartbeat
        # only disables and clears its two costmap layers.
        launch_ros.actions.Node(
           package='rviz2',
           executable='rviz2',
           name='rviz2',
           arguments=['-d', rviz_config_dir],
           parameters=[{'use_sim_time': use_sim_time}],
           condition=IfCondition(use_rviz),
           output='screen'),
        voxel_pub,
        command_mux,
        docking_controller,
        converter_required,
        ecu_converter,

        
    ])
