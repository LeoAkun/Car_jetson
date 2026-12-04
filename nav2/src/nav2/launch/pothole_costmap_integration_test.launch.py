"""Start only map_server and local/global costmaps for pothole tests."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav2_share = get_package_share_directory('nav2')
    params_file = os.path.join(nav2_share, 'config', 'nav2_real_params.yaml')
    map_file = os.path.join(
        nav2_share, 'config', 'pothole_costmap_test_map.yaml')
    static_base_tf = LaunchConfiguration('static_base_tf')
    autostart = LaunchConfiguration('autostart')

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_file,
            'use_sim_time': False,
        }],
    )
    costmap_host = Node(
        package='nav2',
        executable='pothole_costmap_test_host',
        name='pothole_costmap_test_host',
        output='screen',
        parameters=[params_file, {'use_sim_time': False}],
    )
    map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='test_map_to_odom',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'map', '--child-frame-id', 'odom',
        ],
        output='screen',
    )
    static_odom_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='test_odom_to_base_link',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'odom', '--child-frame-id', 'base_link',
        ],
        condition=IfCondition(static_base_tf),
        output='screen',
    )
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='pothole_costmap_test_lifecycle_manager',
        output='screen',
        parameters=[{
            'autostart': ParameterValue(autostart, value_type=bool),
            'node_names': [
                'map_server',
                'local_costmap/local_costmap',
                'global_costmap/global_costmap',
            ],
            # Costmap2DROS is normally embedded in controller/planner servers,
            # whose lifecycle nodes provide the manager bond. This test host
            # exposes the costmaps directly, so disable bond checks here.
            'bond_timeout': 0.0,
            'use_sim_time': False,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'static_base_tf',
            default_value='true',
            description=(
                'Publish a fixed odom-to-base_link transform. Set false when '
                'running the dynamic historical-TF probe.'
            ),
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description=(
                'Disable lifecycle autostart when the probe must publish a '
                'dynamic base transform before activating costmaps.'
            ),
        ),
        map_to_odom,
        static_odom_to_base,
        map_server,
        costmap_host,
        lifecycle_manager,
    ])
