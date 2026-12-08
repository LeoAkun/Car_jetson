"""Run standalone docking against the already-running base sensor stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    charging = get_package_share_directory('charging_dock')
    standalone = get_package_share_directory('charging_dock_standalone')
    converter = get_package_share_directory('cmdvel_2_ecu')
    config = os.path.join(charging, 'config', 'relative_docking.yaml')
    hardware = os.path.join(standalone, 'config', 'hardware.yaml')
    ecu_config = os.path.join(converter, 'config', 'config.yaml')
    with open(config, encoding='utf-8') as stream:
        geometry = yaml.safe_load(stream)['relative_docking_controller']['ros__parameters']

    local = 'dock_odom'
    base = geometry.get('base_frame', 'base_link')
    scan = geometry.get('scan_frame', 'rear_laser')
    scan_topic = geometry.get('scan_topic', '/laser/scan_back')
    frames = {'local_frame': local, 'base_frame': base}

    nodes = [
        Node(
            package='charging_dock', executable='command_mux', name='command_mux',
            parameters=[config, frames, {
                'measured_handoff': True,
                'nav_topic': '/charging_dock_standalone/unused_nav',
                'legacy_nav_topic': '',
                'output_topic': '/cmd_vel_remote',
            }], output='screen'),
        Node(
            package='charging_dock', executable='relative_docking_controller',
            name='relative_docking_controller', parameters=[config, frames, {
                'global_frame': local,
                'allow_motion': True,
                'calibrated': True,
            }], output='screen'),
        Node(
            package='cmdvel_2_ecu', executable='cmdvel_2_ecu', name='cmdvel_to_ecu',
            parameters=[ecu_config, {
                'cmd_vel_topic': '/cmd_vel_remote',
                'control_context': 'remote_exclusive',
                'docking_mode': False,
                'docking_max_speed': 0.10,
                'docking_max_steer_deg': 8.0,
                'docking_ecu_speed_scale': 3.6,
                'docking_stop_threshold': 0.001,
                'input_timeout_sec': 0.20,
                'sensors_ready_timeout_sec': 0.0,
            }], output='screen'),
        Node(
            package='charging_dock_standalone', executable='feedback_odometry',
            name='docking_feedback_odometry', parameters=[hardware, frames],
            output='screen'),
        Node(
            package='charging_dock_standalone', executable='standalone_docking',
            name='standalone_docking', parameters=[hardware, frames, {
                'scan_frame': scan,
                'scan_topic': scan_topic,
                'dry_run': False,
                'auto_start': False,
            }], output='screen'),
    ]
    handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(
                reason='A required standalone docking process exited'))]))
        for node in nodes
    ]
    return LaunchDescription(handlers + nodes)
