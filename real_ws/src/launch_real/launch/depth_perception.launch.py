"""Start the optional D435i and pothole detector as one process group."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    launch_dir = os.path.join(
        get_package_share_directory('launch_real'), 'launch')
    use_sim_time = LaunchConfiguration('use_sim_time')
    serial_no = LaunchConfiguration('serial_no')
    depth_profile = LaunchConfiguration('depth_module.depth_profile')
    pothole_detector_params_file = LaunchConfiguration(
        'pothole_detector_params_file')
    bridge_params_file = LaunchConfiguration('bridge_params_file')

    camera = GroupAction(
        scoped=True,
        forwarding=False,
        launch_configurations={
            'use_sim_time': use_sim_time,
            'serial_no': serial_no,
            'depth_module.depth_profile': depth_profile,
        },
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, 'realsense.launch.py')),
        )])
    detector = GroupAction(
        scoped=True,
        forwarding=False,
        launch_configurations={
            'use_sim_time': use_sim_time,
            'pothole_detector_params_file': pothole_detector_params_file,
        },
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, 'pothole_detection.launch.py')),
        )])

    ground_share = get_package_share_directory('ground')
    bridge = Node(
        package='ground',
        executable='pothole_nav_bridge',
        name='pothole_nav_bridge',
        output='screen',
        parameters=[
            bridge_params_file,
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('serial_no', default_value="'117322074703'"),
        DeclareLaunchArgument(
            'depth_module.depth_profile', default_value='848x480x30'),
        DeclareLaunchArgument(
            'pothole_detector_params_file',
            default_value=os.path.join(
                ground_share, 'config', 'pothole_detector.yaml')),
        DeclareLaunchArgument(
            'bridge_params_file',
            default_value=os.path.join(
                ground_share, 'config', 'pothole_nav_bridge.yaml')),
        camera,
        detector,
        # This optional perception chain is non-blocking. A detector/bridge
        # exit must not shut down the parent Navigation2 launch; its stale
        # ready heartbeat only disables and clears the pothole costmap layers.
        bridge,
    ])
