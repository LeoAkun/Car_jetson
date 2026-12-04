# Copyright 2026 akun
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Launch the fail-closed Stage 5 fixed-trajectory docking stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    charging_share = get_package_share_directory('charging_dock')
    stage5_config = os.path.join(
        charging_share, 'config', 'stage5_docking.yaml')
    ecu_config = os.path.join(
        get_package_share_directory('cmdvel_2_ecu'),
        'config', 'docking_config.yaml')

    dry_run = LaunchConfiguration('dry_run')
    allow_motion = LaunchConfiguration('allow_motion')
    run_distance_limit = LaunchConfiguration('run_distance_limit_m')
    sensors_ready_timeout = LaunchConfiguration('sensors_ready_timeout_sec')
    converter = Node(
        package='cmdvel_2_ecu',
        executable='cmdvel_2_ecu',
        name='cmdvel_to_ecu',
        parameters=[ecu_config, {
            'sensors_ready_timeout_sec': ParameterValue(
                sensors_ready_timeout, value_type=float),
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'dry_run', default_value='true',
            description='Keep the active controller at zero velocity.'),
        DeclareLaunchArgument(
            'allow_motion', default_value='false',
            description='Second interlock required for non-zero commands.'),
        DeclareLaunchArgument(
            'run_distance_limit_m', default_value='0.10',
            description='Maximum travel permitted for this test run.'),
        DeclareLaunchArgument('sensors_ready_timeout_sec'),
        Node(
            package='charging_dock',
            executable='command_mux',
            name='command_mux',
            parameters=[stage5_config],
            output='screen',
        ),
        Node(
            package='charging_dock',
            executable='active_docking_controller',
            name='active_docking_controller',
            parameters=[
                stage5_config,
                {
                    'dry_run': ParameterValue(dry_run, value_type=bool),
                    'publish_nonzero_command': ParameterValue(
                        allow_motion, value_type=bool),
                    'run_distance_limit_m': ParameterValue(
                        run_distance_limit, value_type=float),
                },
            ],
            output='screen',
        ),
        RegisterEventHandler(OnProcessExit(
            target_action=converter,
            on_exit=[EmitEvent(event=Shutdown(
                reason='required cmdvel_to_ecu process exited'))])),
        converter,
    ])
