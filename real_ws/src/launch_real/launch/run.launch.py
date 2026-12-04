"""
Rejected legacy entry point.

Production sensor processes are owned by car-sensors.service. Keeping this
file as a hard failure prevents old scripts from starting duplicate drivers.
"""

from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction


def _reject(_context):
    raise RuntimeError(
        'run.launch.py is disabled; use `sudo systemctl start car-sensors`')


def generate_launch_description():
    return LaunchDescription([
        LogInfo(msg=(
            'Legacy sensor entry is disabled. Use '
            '`sudo systemctl start car-sensors`.')),
        OpaqueFunction(function=_reject),
    ])
