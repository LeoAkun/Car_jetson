"""Production base-sensor launch with fixed staggered startup."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _include(package, relative_path, launch_arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), relative_path)),
        launch_arguments=(launch_arguments or {}).items())


def _require_systemd_owner(_context):
    if os.environ.get('CAR_SENSORS_SYSTEMD_OWNER') != '1':
        raise RuntimeError(
            'sensors.launch.py is a systemd-internal entry; use '
            '`sudo systemctl start car-sensors`')
    return []


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    sensor_data_timeout = LaunchConfiguration('sensor_data_timeout_sec')

    chassis = _include(
        'chassis_driver', 'launch/chassis_driver.launch.py')
    imu = _include('fdilink_ahrs', 'launch/ahrs_driver.launch.py')
    scan_lasers = _include(
        'lakibeam1', 'launch/lakibeam1_scan_dual_lidar.launch.py', {
            'front_frame_id': 'front_laser',
            'rear_frame_id': 'rear_laser',
        })
    scan_merge = _include(
        'ros2_laser_scan_merger', 'launch/merge_2_scan.launch.py')
    rslidar = _include('rslidar_sdk', 'launch/start.py')
    gnss = _include(
        'gnss_converter', 'launch/gnss_converter.launch.py', {
            'serial_port': '/dev/ttyS8',
        })
    lock_controller = _include(
        'lock_controller', 'launch/lock_controller.launch.py', {
            'serial_port': (
                '/dev/serial/by-path/'
                'pci-0000:00:14.0-usb-0:1.4:1.0-port0'),
        })
    alarm = Node(
        package='alarm_controller', executable='alarm_controller',
        name='alarm_controller', output='screen', parameters=[os.path.join(
            get_package_share_directory('alarm_controller'), 'config',
            'alarm_controller.yaml')])
    health_monitor = Node(
        package='launch_real', executable='sensor_health_monitor',
        name='sensor_health_monitor', output='screen', parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'sensor_data_timeout_sec': ParameterValue(
                sensor_data_timeout, value_type=float),
            'heartbeat_hz': 5.0,
            'diagnostics_hz': 1.0,
        }])

    static_transforms = [
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_livox_frame_publisher', arguments=[
                '--x', '0.35', '--y', '0.0', '--z', '0.51',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_link', '--child-frame-id', 'livox_frame']),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_rslidar_frame_publisher', arguments=[
                '--x', '0.35', '--y', '0.0', '--z', '0.51',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_link', '--child-frame-id', 'rslidar']),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_imu_publisher', arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '-0.11',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'livox_frame', '--child-frame-id', 'imu_link']),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_gnss_publisher', arguments=[
                '--x', '-0.7', '--y', '0.03', '--z', '0.0',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'livox_frame', '--child-frame-id', 'gnss_link']),
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description=(
                'Production base sensors and the readiness stamp gate use '
                'system ROS time; simulation time is not supported by this '
                'hardware launch')),
        DeclareLaunchArgument(
            'sensor_data_timeout_sec', default_value='1.0',
            description=(
                'Production system-time freshness window for the initial '
                'readiness latch and runtime diagnostics warning; it does '
                'not clear readiness after the latch is set')),
        OpaqueFunction(function=_require_systemd_owner),
        *static_transforms,
        TimerAction(period=0.0, actions=[chassis]),
        TimerAction(period=2.0, actions=[imu]),
        TimerAction(period=5.0, actions=[scan_lasers]),
        TimerAction(period=8.0, actions=[scan_merge]),
        TimerAction(period=11.0, actions=[rslidar]),
        TimerAction(period=14.0, actions=[gnss]),
        TimerAction(period=16.0, actions=[alarm]),
        TimerAction(period=18.0, actions=[lock_controller]),
        TimerAction(period=20.0, actions=[health_monitor]),
    ])
