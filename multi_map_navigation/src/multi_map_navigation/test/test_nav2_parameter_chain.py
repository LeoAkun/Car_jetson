import ast
from pathlib import Path

import yaml


REPO_ROOT = Path(__file__).resolve().parents[4]
RUN_LAUNCH = REPO_ROOT / 'nav2/src/nav2/launch/run.real_launch.py'
NAVIGATION_LAUNCH = (
    REPO_ROOT /
    'nav2/src/navigation2/nav2_bringup/launch/navigation_launch.py')
NAV2_PARAMS = REPO_ROOT / 'nav2/src/nav2/config/nav2_real_params.yaml'
DEPTH_PERCEPTION_LAUNCH = (
    REPO_ROOT / 'real_ws/src/launch_real/launch/depth_perception.launch.py')
POTHOLE_DETECTION_LAUNCH = (
    REPO_ROOT / 'real_ws/src/launch_real/launch/pothole_detection.launch.py')
REALSENSE_LAUNCH = (
    REPO_ROOT / 'real_ws/src/launch_real/launch/realsense.launch.py')


def _scoped_group_count(source):
    tree = ast.parse(source)
    return sum(
        1 for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == 'GroupAction'
        and any(
            keyword.arg == 'scoped'
            and isinstance(keyword.value, ast.Constant)
            and keyword.value.value is True
            for keyword in node.keywords))


def _isolated_group_count(source):
    tree = ast.parse(source)
    return sum(
        1 for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == 'GroupAction'
        and any(
            keyword.arg == 'scoped'
            and isinstance(keyword.value, ast.Constant)
            and keyword.value.value is True
            for keyword in node.keywords)
        and any(
            keyword.arg == 'forwarding'
            and isinstance(keyword.value, ast.Constant)
            and keyword.value.value is False
            for keyword in node.keywords))


def _include_call(source, child_launch_filename):
    tree = ast.parse(source)
    matches = []
    for node in ast.walk(tree):
        if not (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'IncludeLaunchDescription'):
            continue
        if any(
                isinstance(child, ast.Constant)
                and child.value == child_launch_filename
                for child in ast.walk(node)):
            matches.append(node)

    assert len(matches) == 1
    return matches[0]


def _group_call(source, child_launch_filename):
    tree = ast.parse(source)
    matches = []
    for node in ast.walk(tree):
        if not (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Name)
                and node.func.id == 'GroupAction'):
            continue
        if any(
                isinstance(child, ast.Constant)
                and child.value == child_launch_filename
                for child in ast.walk(node)):
            matches.append(node)

    assert len(matches) == 1
    return matches[0]


def _keyword_dict(call, keyword_name):
    dictionary = next(
        (keyword.value for keyword in call.keywords
         if keyword.arg == keyword_name),
        None)
    if dictionary is None:
        return None

    if isinstance(dictionary, ast.Call):
        assert isinstance(dictionary.func, ast.Attribute)
        assert dictionary.func.attr == 'items'
        dictionary = dictionary.func.value

    assert isinstance(dictionary, ast.Dict)
    return dict(zip(dictionary.keys, dictionary.values))


def _launch_configuration_name(value):
    assert isinstance(value, ast.Call)
    assert isinstance(value.func, ast.Attribute)
    assert value.func.attr == 'LaunchConfiguration'
    assert len(value.args) == 1
    assert isinstance(value.args[0], ast.Constant)
    assert isinstance(value.args[0].value, str)
    return value.args[0].value


def _launch_argument_configurations(include_call):
    arguments = _keyword_dict(include_call, 'launch_arguments')
    if arguments is None:
        return None

    return {
        key.value: _launch_configuration_name(value)
        for key, value in arguments.items()
        if isinstance(key, ast.Constant) and isinstance(key.value, str)
    }


def _name_mappings(call, keyword_name):
    arguments = _keyword_dict(call, keyword_name)
    return {
        key.value: value.id
        for key, value in arguments.items()
        if isinstance(key, ast.Constant)
        and isinstance(key.value, str)
        and isinstance(value, ast.Name)
    }


def test_parent_launch_passes_original_yaml_without_rewriting():
    source = RUN_LAUNCH.read_text(encoding='utf-8')

    assert 'from nav2_common.launch import RewrittenYaml' not in source
    assert "'nav2_params_file'" in source
    assert "'pothole_detector_params_file'" in source
    assert "'params_file': nav2_param_path" in source
    assert "default_value=params_dir" in source
    assert _scoped_group_count(source) >= 2
    assert _isolated_group_count(source) >= 2


def test_nav2_child_receives_all_required_launch_arguments():
    source = RUN_LAUNCH.read_text(encoding='utf-8')
    group_call = _group_call(
        source, '/bringup_launch_without_amcl.py')
    include_call = _include_call(
        source, '/bringup_launch_without_amcl.py')

    assert _name_mappings(group_call, 'launch_configurations') == {
        'map': 'map_yaml_path',
        'use_sim_time': 'use_sim_time',
        'params_file': 'nav2_param_path',
        'log_level': 'log_level',
    }
    assert _launch_argument_configurations(include_call) == {
        'map': 'map',
        'use_sim_time': 'use_sim_time',
        'params_file': 'params_file',
        'log_level': 'log_level',
    }


def test_depth_child_does_not_receive_nav2_launch_arguments():
    source = RUN_LAUNCH.read_text(encoding='utf-8')
    include_call = _include_call(source, 'depth_perception.launch.py')

    assert _launch_argument_configurations(include_call) is None


def test_pothole_parameter_name_is_isolated_until_leaf_include():
    depth_source = DEPTH_PERCEPTION_LAUNCH.read_text(encoding='utf-8')
    detector_source = POTHOLE_DETECTION_LAUNCH.read_text(encoding='utf-8')

    for source in (depth_source, detector_source):
        assert "'pothole_detector_params_file'" in source
        assert "LaunchConfiguration('params_file')" not in source
        assert _scoped_group_count(source) >= 1
        assert _isolated_group_count(source) >= 1

    assert "'params_file': pothole_detector_params_file" in detector_source


def test_realsense_child_receives_only_camera_launch_arguments():
    source = REALSENSE_LAUNCH.read_text(encoding='utf-8')

    assert _isolated_group_count(source) >= 1
    assert "'nav2_params_file'" not in source
    assert "'pothole_detector_params_file'" not in source
    assert "'bridge_params_file'" not in source
    assert "'params_file'" not in source


def test_navigation_launch_owns_bt_path_rewrites():
    source = NAVIGATION_LAUNCH.read_text(encoding='utf-8')

    assert "'default_nav_to_pose_bt_xml': os.path.join(" in source
    assert "'default_nav_through_poses_bt_xml': os.path.join(" in source


def test_production_yaml_keeps_explicit_mppi_configuration():
    params = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    controller = params['controller_server']['ros__parameters']
    follow_path = controller['FollowPath']

    assert controller['controller_plugins'] == ['FollowPath']
    assert follow_path['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert follow_path['critics']
