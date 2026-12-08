"""Inspect the resolved graph without starting hardware processes."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import pytest
import yaml


def launch_module():
    path = Path(__file__).resolve().parents[1] / 'launch' / 'standalone_docking.launch.py'
    spec = importlib.util.spec_from_file_location('standalone_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context_with_defaults(module):
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            if action.name == 'sensors_ready_timeout_sec':
                context.launch_configurations[action.name] = '0.75'
            action.execute(context)
    return context


def resolved_overrides(node, context):
    result = {}
    for item in node._Node__parameters:
        if not isinstance(item, dict):
            continue
        for key, value in item.items():
            key = (''.join(part.perform(context) for part in key).strip()
                   if isinstance(key, tuple) else key)
            value = (''.join(part.perform(context) for part in value).strip()
                     if isinstance(value, tuple) else value)
            if isinstance(value, str):
                value = value.splitlines()[0]
            result[key] = value
    return result


def test_default_graph_reuses_base_sensors_and_has_no_navigation():
    module = launch_module()
    nodes = [n for n in module.create_nodes(context_with_defaults(module)) if isinstance(n, Node)]
    packages = [n.node_package for n in nodes]
    assert packages.count('cmdvel_2_ecu') == 1
    assert packages.count('lakibeam1') == 0
    assert 'chassis_driver' not in packages and 'fdilink_ahrs' not in packages
    assert 'nav2' not in packages and 'multi_map_navigation' not in packages
    assert len(nodes) == 5


def test_rear_lidar_scan_order_matches_static_p0_diagnostics():
    config = Path(__file__).resolve().parents[1] / 'config' / 'hardware.yaml'
    params = yaml.safe_load(config.read_text())['standalone_rear_lidar']['ros__parameters']
    assert (params['hostip'], params['port']) == ('192.168.1.140', '2369')
    assert params['inverted'] is True


def test_motion_requires_explicit_calibration_and_external_sensors_can_be_reused():
    module = launch_module()
    context = context_with_defaults(module)
    context.launch_configurations['dry_run'] = 'false'
    with pytest.raises(ValueError, match='calibrated'):
        module.create_nodes(context)
    context.launch_configurations['calibrated'] = 'true'
    for name in ('start_chassis', 'start_imu', 'start_rear_lidar', 'publish_rear_tf'):
        context.launch_configurations[name] = 'false'
    nodes = [n for n in module.create_nodes(context) if isinstance(n, Node)]
    assert len(nodes) == 5


def test_remote_exclusive_context_routes_mux_and_converter_to_remote_topic():
    module = launch_module()
    context = context_with_defaults(module)
    context.launch_configurations.update(
        control_context='remote_exclusive', dry_run='false', calibrated='true')
    nodes = [n for n in module.create_nodes(context) if isinstance(n, Node)]
    assert nodes[0].node_package == 'charging_dock'
    assert nodes[2].node_package == 'cmdvel_2_ecu'
    mux, converter = nodes[0], nodes[2]
    mux_parameters = resolved_overrides(mux, context)
    converter_parameters = resolved_overrides(converter, context)

    assert mux_parameters['output_topic'] == '/cmd_vel_remote'
    assert converter_parameters['control_context'] == 'remote_exclusive'
    assert converter_parameters['cmd_vel_topic'] == '/cmd_vel_remote'
