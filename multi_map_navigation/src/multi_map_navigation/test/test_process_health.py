from types import SimpleNamespace
import threading
import time

import pytest
from std_msgs.msg import String

from multi_map_navigation.navigation_manager import NavigationManager
from multi_map_navigation.process_manager import ProcessManagerNode


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message.data)


class FakeLogger:
    def __init__(self):
        self.errors = []

    def error(self, message):
        self.errors.append(message)

    def warning(self, message):
        self.errors.append(message)

    def info(self, _message):
        return None


class FakeGoalHandle:
    def __init__(self):
        self.cancel_count = 0

    def cancel_goal_async(self):
        self.cancel_count += 1


class FakeTwistPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeFuture:
    def __init__(self, state_id, label):
        self._result = SimpleNamespace(
            current_state=SimpleNamespace(id=state_id, label=label))

    def done(self):
        return True

    def result(self):
        return self._result


class FakeLifecycleClient:
    def __init__(self, state_id, label):
        self.state_id = state_id
        self.label = label

    def service_is_ready(self):
        return True

    def call_async(self, request):
        return FakeFuture(self.state_id, self.label)


@pytest.fixture
def manager():
    instance = ProcessManagerNode.__new__(ProcessManagerNode)
    instance.process_states = {'navigation2': 'HEALTHY'}
    instance.health_failures = {'navigation2': 0}
    instance.fault_reasons = {}
    instance.confirmed_healthy_processes = {'navigation2'}
    instance.health_failure_threshold = 3
    instance.liosam_ready = False
    instance.liosam_ever_ready = False
    instance.liosam_not_ready_since = None
    instance.liosam_recovery_grace_sec = 5.0
    instance.fault_pub = FakePublisher()
    instance.get_logger = lambda: FakeLogger()
    instance.sensors_ready_timeout_sec = 0.75
    instance.sensors_ready_now = lambda: (True, '')
    instance.pothole_ready_timeout_sec = 0.75
    instance.pothole_ready_value = False
    instance.pothole_ready_received_monotonic = None
    instance.pothole_layer_desired = False
    instance.pothole_layer_applied = {}
    instance.pothole_layer_inflight = {}
    instance.pothole_layer_retry_initial_sec = 0.25
    instance.pothole_layer_retry_max_sec = 2.0
    instance.pothole_layer_retry_limit = 8
    instance.pothole_layer_retry_count = {}
    instance.pothole_layer_retry_after = {}
    instance.pothole_layer_retry_stopped = {}
    return instance


def test_transient_health_failures_are_degraded(manager):
    manager.update_process_health('navigation2', False, 'graph discovery delay')
    manager.update_process_health('navigation2', False, 'graph discovery delay')

    assert manager.process_states['navigation2'] == 'DEGRADED'
    assert manager.fault_pub.messages == []

    manager.update_process_health('navigation2', True, '')
    assert manager.process_states['navigation2'] == 'HEALTHY'
    assert manager.health_failures['navigation2'] == 0


def test_repeated_health_failure_is_published_once(manager):
    for _ in range(3):
        manager.update_process_health('navigation2', False, 'planner_server missing')

    assert manager.process_states['navigation2'] == 'FAILED'
    assert manager.fault_reasons['navigation2'] == 'planner_server missing'
    assert manager.fault_pub.messages == ['navigation2: planner_server missing']

    manager.update_process_health('navigation2', False, 'planner_server missing')
    assert manager.fault_pub.messages == ['navigation2: planner_server missing']


def test_launch_exit_fails_immediately(manager):
    manager.update_process_health(
        'navigation2', False, 'launch process exited with code -6', True)

    assert manager.process_states['navigation2'] == 'FAILED'
    assert manager.fault_pub.messages == [
        'navigation2: launch process exited with code -6']


def test_probe_requires_child_process_and_ros_nodes(manager):
    manager.processes = {
        'navigation2': SimpleNamespace(poll=lambda: None, returncode=None)}
    manager.required_process_patterns = {
        'navigation2': ('component_container_isolated',)}
    manager.required_nodes = {
        'navigation2': ('/planner_server', '/controller_server')}
    manager._running_process_commands = lambda process: [
        '/opt/ros/humble/lib/rclcpp_components/component_container_isolated']
    manager._current_node_names = lambda: {'/planner_server'}

    healthy, reason, immediate = manager.probe_process_health('navigation2')

    assert not healthy
    assert reason == 'missing ROS nodes: /controller_server'
    assert not immediate


def test_liosam_external_guard_recognizes_frontend_processes():
    frontend_command = '/opt/example/lib/lio_sam/lio_sam_frontend'
    container_command = (
        '/opt/ros/humble/lib/rclcpp_components/component_container_mt '
        '--ros-args -r __node:=lio_sam_frontend_container'
    )

    assert ProcessManagerNode._command_matches_process(
        'liosam', frontend_command)
    assert ProcessManagerNode._command_matches_process(
        'liosam', container_command)


def test_nav2_does_not_wait_for_liosam_scan_stability(manager):
    manager.processes = {
        'navigation2': SimpleNamespace(poll=lambda: None, returncode=None),
        'liosam': SimpleNamespace(poll=lambda: None, returncode=None),
    }
    manager.required_process_patterns = {'navigation2': ()}
    manager.required_nodes = {'navigation2': ()}
    manager.required_services = {}
    manager.lifecycle_clients = {}
    manager.process_dependencies = {}
    manager._running_process_commands = lambda _process: []
    manager.liosam_ready = True
    healthy, reason, immediate = manager.probe_process_health('navigation2')

    assert healthy
    assert reason == ''
    assert not immediate


def test_liosam_requires_preintegration_readiness(manager):
    manager.processes = {
        'liosam': SimpleNamespace(poll=lambda: None, returncode=None)}
    manager.required_process_patterns = {
        'liosam': ('lio_sam_imuPreintegration',)}
    manager.required_nodes = {
        'liosam': ('/lio_sam_imuPreintegration',)}
    manager.required_services = {}
    manager._running_process_commands = lambda _process: [
        '/opt/lio_sam/lib/lio_sam/lio_sam_imuPreintegration']
    manager._current_node_names = lambda: {'/lio_sam_imuPreintegration'}
    manager.liosam_ready = False

    healthy, reason, immediate = manager.probe_process_health('liosam')

    assert not healthy
    assert reason == 'IMU preintegration is not ready'
    assert not immediate

    manager.liosam_ready = True
    healthy, reason, immediate = manager.probe_process_health('liosam')
    assert healthy
    assert reason == ''
    assert not immediate


def test_liosam_recovery_grace_does_not_accumulate_health_failures(
        manager, monkeypatch):
    manager.processes = {
        'liosam': SimpleNamespace(poll=lambda: None, returncode=None)}
    manager.process_states = {'liosam': 'HEALTHY'}
    manager.health_failures = {'liosam': 0}
    manager.confirmed_healthy_processes = {'liosam'}
    manager.required_process_patterns = {
        'liosam': ('lio_sam_imuPreintegration',)}
    manager.required_nodes = {
        'liosam': ('/lio_sam_imuPreintegration',)}
    manager.required_services = {}
    manager._running_process_commands = lambda _process: [
        '/opt/lio_sam/lib/lio_sam/lio_sam_imuPreintegration']
    manager._current_node_names = lambda: {'/lio_sam_imuPreintegration'}
    manager.liosam_ever_ready = True
    manager.liosam_ready = False
    manager.liosam_not_ready_since = 100.0
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 101.0)

    for _ in range(4):
        healthy, reason, immediate = manager.probe_process_health('liosam')
        assert not healthy
        assert reason == 'IMU preintegration is recovering (1.0/5.0 s)'
        assert not immediate
        manager.update_process_health('liosam', healthy, reason, immediate)

    assert manager.process_states['liosam'] == 'DEGRADED'
    assert manager.health_failures['liosam'] == 0
    assert manager.fault_pub.messages == []


def test_liosam_recovery_timeout_fails_immediately(manager, monkeypatch):
    manager.processes = {
        'liosam': SimpleNamespace(poll=lambda: None, returncode=None)}
    manager.process_states = {'liosam': 'DEGRADED'}
    manager.health_failures = {'liosam': 0}
    manager.confirmed_healthy_processes = {'liosam'}
    manager.required_process_patterns = {
        'liosam': ('lio_sam_imuPreintegration',)}
    manager.required_nodes = {
        'liosam': ('/lio_sam_imuPreintegration',)}
    manager.required_services = {}
    manager._running_process_commands = lambda _process: [
        '/opt/lio_sam/lib/lio_sam/lio_sam_imuPreintegration']
    manager._current_node_names = lambda: {'/lio_sam_imuPreintegration'}
    manager.liosam_ever_ready = True
    manager.liosam_ready = False
    manager.liosam_not_ready_since = 100.0
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 105.1)

    healthy, reason, immediate = manager.probe_process_health('liosam')
    manager.update_process_health('liosam', healthy, reason, immediate)

    assert not healthy
    assert immediate
    assert reason == 'IMU preintegration recovery timed out after 5.1 s'
    assert manager.process_states['liosam'] == 'FAILED'
    assert manager.fault_pub.messages == [
        'liosam: IMU preintegration recovery timed out after 5.1 s']


def test_ready_callback_tracks_recovery_from_first_false_message(
        manager, monkeypatch):
    manager.processes = {'liosam': object()}
    manager.process_generations = {'liosam': 12}
    manager.process_instance_ids = {'liosam': 'lio-current'}
    manager.process_states = {'liosam': 'HEALTHY'}
    monotonic_values = iter([10.0, 11.0])
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic',
        lambda: next(monotonic_values))

    def readiness(ready):
        return SimpleNamespace(
            ready=ready,
            instance_id='lio-current',
            generation=12,
        )

    manager.liosam_ready_callback(readiness(True))
    manager.liosam_ready_callback(readiness(False))
    manager.liosam_ready_callback(readiness(False))

    assert not manager.liosam_ready
    assert manager.liosam_ever_ready
    assert manager.liosam_not_ready_since == 10.0

    manager.liosam_ready_callback(readiness(True))
    assert manager.liosam_ready
    assert manager.liosam_not_ready_since is None


def test_ready_callback_rejects_previous_liosam_instance(manager):
    manager.processes = {'liosam': object()}
    manager.process_generations = {'liosam': 22}
    manager.process_instance_ids = {'liosam': 'lio-new'}
    manager.process_states = {'liosam': 'STARTING'}

    manager.liosam_ready_callback(SimpleNamespace(
        ready=True,
        instance_id='lio-old',
        generation=21,
    ))
    manager.liosam_ready_callback(SimpleNamespace(
        ready=True,
        instance_id='lio-new',
        generation=21,
    ))
    manager.liosam_ready_callback(SimpleNamespace(
        ready=True,
        instance_id='lio-old',
        generation=22,
    ))

    assert not manager.liosam_ready
    assert not manager.liosam_ever_ready

    manager.liosam_ready_callback(SimpleNamespace(
        ready=True,
        instance_id='lio-new',
        generation=22,
    ))

    assert manager.liosam_ready
    assert manager.liosam_ever_ready


def test_healthy_process_missing_required_child_fails_immediately(manager):
    manager.processes = {
        'navigation2': SimpleNamespace(poll=lambda: None, returncode=None)}
    manager.required_process_patterns = {
        'navigation2': ('component_container_isolated',)}
    manager.required_nodes = {}
    manager.required_services = {}
    manager._running_process_commands = lambda _process: []

    healthy, reason, immediate = manager.probe_process_health('navigation2')

    assert not healthy
    assert reason == 'missing child processes: component_container_isolated'
    assert immediate


def test_starting_process_missing_required_child_uses_failure_threshold(manager):
    manager._mark_starting('navigation2')
    manager.processes = {
        'navigation2': SimpleNamespace(poll=lambda: None, returncode=None)}
    manager.required_process_patterns = {
        'navigation2': ('component_container_isolated',)}
    manager.required_nodes = {}
    manager.required_services = {}
    manager._running_process_commands = lambda _process: []

    healthy, reason, immediate = manager.probe_process_health('navigation2')

    assert not healthy
    assert reason == 'missing child processes: component_container_isolated'
    assert not immediate


def test_required_child_loss_stays_immediate_after_graph_degradation(manager):
    manager.update_process_health(
        'navigation2', False, 'missing ROS nodes: /planner_server')
    assert manager.process_states['navigation2'] == 'DEGRADED'

    manager.processes = {
        'navigation2': SimpleNamespace(poll=lambda: None, returncode=None)}
    manager.required_process_patterns = {
        'navigation2': ('component_container_isolated',)}
    manager.required_nodes = {}
    manager.required_services = {}
    manager._running_process_commands = lambda _process: []

    healthy, reason, immediate = manager.probe_process_health('navigation2')

    assert not healthy
    assert reason == 'missing child processes: component_container_isolated'
    assert immediate


def test_lifecycle_nodes_must_be_active(manager):
    manager.lifecycle_query_timeout = 0.1
    manager.lifecycle_clients = {
        '/planner_server': FakeLifecycleClient(3, 'active'),
        '/controller_server': FakeLifecycleClient(2, 'inactive'),
    }

    active, reason = manager._lifecycle_nodes_active()

    assert not active
    assert reason == 'lifecycle nodes not active: /controller_server=inactive'


def test_probe_accepts_complete_healthy_nav2_stack(manager):
    manager.processes = {
        'navigation2': SimpleNamespace(poll=lambda: None, returncode=None),
        'liosam': SimpleNamespace(poll=lambda: None, returncode=None),
    }
    manager.process_states['liosam'] = 'HEALTHY'
    manager.liosam_ready = True
    manager.required_process_patterns = {
        'navigation2': ('component_container_isolated',)}
    manager.required_nodes = {
        'navigation2': ('/planner_server', '/controller_server')}
    manager.required_services = {
        'navigation2': ('/navigate_to_pose/_action/send_goal',)}
    manager._running_process_commands = lambda process: [
        '/opt/ros/humble/lib/rclcpp_components/component_container_isolated']
    manager._current_node_names = lambda: {
        '/planner_server', '/controller_server'}
    manager._current_service_names = lambda: {
        '/navigate_to_pose/_action/send_goal'}
    manager._lifecycle_nodes_active = lambda: (True, '')

    healthy, reason, immediate = manager.probe_process_health('navigation2')

    assert healthy
    assert reason == ''
    assert not immediate


def test_healthy_nav2_fails_immediately_when_liosam_is_not_tracked(manager):
    manager.processes = {
        'navigation2': SimpleNamespace(poll=lambda: None, returncode=None)}
    manager.required_process_patterns = {'navigation2': ()}
    manager.required_nodes = {'navigation2': ()}
    manager.required_services = {'navigation2': ()}
    manager._running_process_commands = lambda _process: []
    manager._lifecycle_nodes_active = lambda: (True, '')

    healthy, reason, immediate = manager.probe_process_health('navigation2')

    assert not healthy
    assert reason == 'required LIO-SAM process is not healthy and tracked'
    assert immediate


def test_nav2_waits_without_failure_count_while_liosam_recovers(manager):
    manager.processes = {
        'navigation2': SimpleNamespace(poll=lambda: None, returncode=None),
        'liosam': SimpleNamespace(poll=lambda: None, returncode=None),
    }
    manager.required_process_patterns = {
        'navigation2': ('component_container_isolated',)}
    manager.required_nodes = {'navigation2': ('/planner_server',)}
    manager.required_services = {
        'navigation2': ('/navigate_to_pose/_action/send_goal',)}
    manager._running_process_commands = lambda _process: [
        '/opt/ros/humble/lib/rclcpp_components/component_container_isolated']
    manager._current_node_names = lambda: {'/planner_server'}
    manager._current_service_names = lambda: {
        '/navigate_to_pose/_action/send_goal'}
    manager._lifecycle_nodes_active = lambda: (True, '')
    manager.liosam_ready = False

    for _ in range(4):
        healthy, reason, immediate = manager.probe_process_health('navigation2')
        assert not healthy
        assert reason == 'waiting for LIO-SAM IMU preintegration recovery'
        assert not immediate
        manager.update_process_health('navigation2', healthy, reason, immediate)

    assert manager.process_states['navigation2'] == 'DEGRADED'
    assert manager.health_failures['navigation2'] == 0
    assert manager.fault_pub.messages == []


def test_nav2_startup_poll_does_not_multiply_non_immediate_liosam_failure(
        manager):
    manager.processes = {'liosam': object()}
    manager.process_states = {'liosam': 'HEALTHY'}
    manager.health_failures = {'liosam': 0}
    manager.probe_process_health = lambda _name: (
        False, 'missing ROS nodes: /lio_sam_mapOptimization', False)

    for _ in range(4):
        assert manager._tracked_liosam_failure_reason() == ''

    assert manager.process_states['liosam'] == 'HEALTHY'
    assert manager.health_failures['liosam'] == 0


def test_nav2_uses_independent_startup_timeout(manager):
    manager.max_startup_time = 60.0
    manager.nav2_max_startup_time = 150.0

    assert manager._startup_timeout_for('liosam') == 60.0
    assert manager._startup_timeout_for('navigation2') == 150.0


def test_nav2_wait_stops_immediately_when_tracked_liosam_exits(
        manager, monkeypatch):
    manager.max_startup_time = 60.0
    manager.nav2_max_startup_time = 150.0
    manager.processes = {'navigation2': object(), 'liosam': object()}
    manager.process_states = {'navigation2': 'STARTING', 'liosam': 'HEALTHY'}
    manager.health_failures = {'navigation2': 0, 'liosam': 0}
    manager.confirmed_healthy_processes.add('liosam')
    probes = []

    def probe(name):
        probes.append(name)
        if name == 'liosam':
            return False, 'launch process exited with code -6', True
        raise AssertionError('Nav2 must not be probed after LIO-SAM exits')

    manager.probe_process_health = probe
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 0.0)
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.sleep',
        lambda _seconds: pytest.fail('must stop without sleeping'))

    assert not manager.wait_for_process_healthy('navigation2')
    assert probes == ['liosam']
    assert manager.process_states['liosam'] == 'FAILED'
    assert manager.process_states['navigation2'] == 'FAILED'
    assert manager.fault_reasons['navigation2'] == (
        'LIO-SAM failed while waiting for Navigation2 startup: '
        'launch process exited with code -6')


def test_nav2_wait_stops_when_liosam_is_already_confirmed_failed(
        manager, monkeypatch):
    manager.max_startup_time = 60.0
    manager.nav2_max_startup_time = 150.0
    manager.processes = {'navigation2': object()}
    manager.process_states = {'navigation2': 'STARTING', 'liosam': 'FAILED'}
    manager.health_failures = {'navigation2': 0, 'liosam': 3}
    manager.fault_reasons = {'liosam': 'IMU preintegration crashed'}
    manager.probe_process_health = lambda _name: pytest.fail(
        'confirmed LIO-SAM failure must stop before probing Nav2')
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 0.0)

    assert not manager.wait_for_process_healthy('navigation2')
    assert manager.process_states['navigation2'] == 'FAILED'
    assert manager.fault_reasons['navigation2'].endswith(
        'IMU preintegration crashed')


def test_nav2_wait_stops_immediately_after_healthy_liosam_loses_child(
        manager, monkeypatch):
    manager.max_startup_time = 60.0
    manager.nav2_max_startup_time = 150.0
    manager.health_failure_threshold = 3
    manager.processes = {
        'navigation2': object(),
        'liosam': SimpleNamespace(poll=lambda: None, returncode=None),
    }
    manager.process_states = {'navigation2': 'STARTING', 'liosam': 'HEALTHY'}
    manager.health_failures = {'navigation2': 0, 'liosam': 0}
    manager.confirmed_healthy_processes.add('liosam')
    manager.required_process_patterns = {
        'liosam': ('lio_sam_imuPreintegration',),
    }
    manager.required_nodes = {}
    manager.required_services = {}
    manager._running_process_commands = lambda _process: []
    probes = []
    real_probe = manager.probe_process_health

    def probe(name):
        probes.append(name)
        if name == 'liosam':
            return real_probe(name)
        return False, 'Nav2 still starting', False

    monotonic_values = iter([0.0, 0.0])
    manager.probe_process_health = probe
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic',
        lambda: next(monotonic_values))
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.sleep', lambda _seconds: None)

    assert not manager.wait_for_process_healthy('navigation2')
    assert probes == ['liosam']
    assert manager.process_states['liosam'] == 'FAILED'
    assert manager.process_states['navigation2'] == 'FAILED'
    assert manager.fault_reasons['liosam'] == (
        'missing child processes: lio_sam_imuPreintegration')
    assert manager.fault_reasons['navigation2'] == (
        'LIO-SAM failed while waiting for Navigation2 startup: '
        'missing child processes: lio_sam_imuPreintegration')


def test_nav2_wait_continues_while_tracked_liosam_is_healthy(
        manager, monkeypatch):
    manager.max_startup_time = 60.0
    manager.nav2_max_startup_time = 150.0
    manager.processes = {'navigation2': object(), 'liosam': object()}
    manager.process_states = {'navigation2': 'STARTING', 'liosam': 'HEALTHY'}
    manager.health_failures = {'navigation2': 0, 'liosam': 0}
    nav2_results = iter([
        (False, 'lifecycle nodes not active', False),
        (True, '', False),
    ])
    probes = []

    def probe(name):
        probes.append(name)
        if name == 'liosam':
            return True, '', False
        return next(nav2_results)

    monotonic_values = iter([0.0, 0.0, 0.25])
    manager.probe_process_health = probe
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic',
        lambda: next(monotonic_values))
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.sleep', lambda _seconds: None)

    assert manager.wait_for_process_healthy('navigation2')
    assert probes == ['liosam', 'navigation2', 'liosam', 'navigation2']
    assert manager.process_states['navigation2'] == 'HEALTHY'


def test_nav2_timeout_boundary_checks_liosam_before_final_nav2_probe(
        manager, monkeypatch):
    manager.max_startup_time = 60.0
    manager.nav2_max_startup_time = 150.0
    manager.processes = {'navigation2': object(), 'liosam': object()}
    manager.process_states = {'navigation2': 'STARTING', 'liosam': 'HEALTHY'}
    manager.health_failures = {'navigation2': 0, 'liosam': 0}
    probes = []

    def probe(name):
        probes.append(name)
        if name == 'liosam':
            return False, 'launch process exited with code -6', True
        raise AssertionError('final Nav2 probe must not run after LIO-SAM fails')

    monotonic_values = iter([0.0, 150.0])
    manager.probe_process_health = probe
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic',
        lambda: next(monotonic_values))

    assert not manager.wait_for_process_healthy('navigation2')
    assert probes == ['liosam']
    assert manager.process_states['navigation2'] == 'FAILED'


def test_nav2_launch_environment_fills_only_missing_gui_values(
        manager, monkeypatch):
    gui_values = {
        'DISPLAY': ':0',
        'WAYLAND_DISPLAY': 'wayland-0',
        'XAUTHORITY': '/run/user/1001/.mutter-Xwaylandauth.test',
        'XDG_RUNTIME_DIR': '/run/user/1001',
        'DBUS_SESSION_BUS_ADDRESS': 'unix:path=/run/user/1001/bus',
    }
    for key in gui_values:
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv('DISPLAY', ':9')
    monkeypatch.setenv('WAYLAND_DISPLAY', '')
    monkeypatch.setenv('NAV2_ENV_SENTINEL', 'preserved')
    calls = []

    def fake_run(command, **kwargs):
        calls.append((command, kwargs))
        stdout = '\n'.join(
            f'{key}={value}' for key, value in gui_values.items())
        return SimpleNamespace(stdout=stdout)

    monkeypatch.setattr(
        'multi_map_navigation.process_manager.subprocess.run', fake_run)

    launch_env = manager._nav2_launch_environment()

    assert launch_env['DISPLAY'] == ':9'
    for key, value in gui_values.items():
        if key != 'DISPLAY':
            assert launch_env[key] == value
    assert launch_env['NAV2_ENV_SENTINEL'] == 'preserved'
    assert calls == [(
        ['systemctl', '--user', 'show-environment'],
        {
            'check': True,
            'capture_output': True,
            'text': True,
            'timeout': 2.0,
        },
    )]


def test_nav2_launch_environment_skips_systemctl_when_gui_values_exist(
        manager, monkeypatch):
    for key in (
            'DISPLAY', 'WAYLAND_DISPLAY', 'XAUTHORITY', 'XDG_RUNTIME_DIR',
            'DBUS_SESSION_BUS_ADDRESS'):
        monkeypatch.setenv(key, f'existing-{key}')

    def unexpected_run(*_args, **_kwargs):
        raise AssertionError('systemctl must not run for a complete environment')

    monkeypatch.setattr(
        'multi_map_navigation.process_manager.subprocess.run', unexpected_run)

    launch_env = manager._nav2_launch_environment()

    assert launch_env['DISPLAY'] == 'existing-DISPLAY'
    assert launch_env['XAUTHORITY'] == 'existing-XAUTHORITY'


def test_launch_navigation2_passes_gui_environment_to_child(
        manager, monkeypatch, tmp_path):
    launch_env = {'DISPLAY': ':0', 'NAV2_ENV_SENTINEL': 'preserved'}
    popen_calls = []
    child_process = SimpleNamespace()
    manager.map_dir = '/maps'
    liosam_process = SimpleNamespace()
    manager.processes = {'liosam': liosam_process}
    manager.process_generations = {'liosam': 7}
    manager.process_cancel_events = {'liosam': threading.Event()}
    manager.process_states = {'liosam': 'HEALTHY'}
    manager._nav2_launch_environment = lambda: launch_env
    manager._mark_starting = lambda _name: None
    manager.wait_for_process_healthy = lambda _name, _generation, **_deps: True
    monkeypatch.setenv('CAR_JETSON_MONITOR_ROOT', str(tmp_path))

    def fake_popen(command, **kwargs):
        popen_calls.append((command, kwargs))
        return child_process

    monkeypatch.setattr(
        'multi_map_navigation.process_manager.subprocess.Popen', fake_popen)

    assert manager.launch_navigation2('3b2mus')
    assert manager.processes['navigation2'] is child_process
    assert popen_calls[0][0] == [
        'stdbuf', '-o0', '-e0',
        'ros2', 'launch', 'nav2', 'run.real_launch.py',
        'map:=/maps/3b2mus/3b2mus_clean.yaml',
        'log_level:=info',
        'sensors_ready_timeout_sec:=0.75',
    ]
    child_env = popen_calls[0][1]['env']
    assert child_env is not launch_env
    assert child_env['DISPLAY'] == ':0'
    assert child_env['NAV2_ENV_SENTINEL'] == 'preserved'
    assert child_env['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
    assert child_env['FASTRTPS_DEFAULT_PROFILES_FILE'] == (
        '/etc/fastdds/car-jetson.xml')
    assert child_env['FASTDDS_DEFAULT_PROFILES_FILE'] == (
        '/etc/fastdds/car-jetson.xml')
    manager.nav2_log_file.close()


def test_confirmed_failure_reports_without_process_manager_cleanup(manager):
    manager.processes = {'navigation2': object()}
    manager.health_failure_threshold = 1
    manager.probe_process_health = lambda name: (
        False, 'component container missing', False)
    shutdown_calls = []
    manager.shutdown_process = (
        lambda name, preserve_fault=False, **_kwargs:
        shutdown_calls.append((name, preserve_fault)) or True)

    manager.health_check_callback()

    assert shutdown_calls == []
    assert manager.process_states['navigation2'] == 'FAILED'
    assert manager.fault_pub.messages == [
        'navigation2: component container missing']


def test_sensors_ready_now_requires_true_and_fresh_heartbeat(
        manager, monkeypatch):
    manager.sensors_ready_now = ProcessManagerNode.sensors_ready_now.__get__(
        manager, ProcessManagerNode)
    manager.sensors_ready_timeout_sec = 0.75
    manager.sensors_ready_value = True
    manager.sensors_ready_received_monotonic = 10.0
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 10.5)

    assert manager.sensors_ready_now() == (True, '')

    manager.sensors_ready_value = False
    ready, reason = manager.sensors_ready_now()
    assert not ready
    assert '不可用' in reason

    manager.sensors_ready_value = True
    manager.sensors_ready_received_monotonic = 9.0
    ready, reason = manager.sensors_ready_now()
    assert not ready
    assert '超时' in reason


def test_pothole_ready_cache_is_cleared_for_each_navigation_generation(manager):
    manager.pothole_ready_value = True
    manager.pothole_ready_received_monotonic = 10.0
    manager.pothole_layer_desired = True
    manager.pothole_layer_applied = {'/local_costmap/local_costmap': True}
    manager.pothole_layer_inflight = {'/local_costmap/local_costmap': True}
    manager.pothole_layer_retry_count = {'/local_costmap/local_costmap': 4}
    manager.pothole_layer_retry_after = {'/local_costmap/local_costmap': 20.0}
    manager.pothole_layer_retry_stopped = {'/local_costmap/local_costmap': True}

    generation = manager._begin_start_admission('navigation2')

    assert generation is not None
    assert not manager.pothole_ready_value
    assert manager.pothole_ready_received_monotonic is None
    assert not manager.pothole_layer_desired
    assert manager.pothole_layer_applied['/local_costmap/local_costmap'] is None
    assert manager.pothole_layer_inflight['/local_costmap/local_costmap'] is None
    assert manager.pothole_layer_retry_count['/local_costmap/local_costmap'] == 0
    assert manager.pothole_layer_retry_after['/local_costmap/local_costmap'] == 0.0
    assert not manager.pothole_layer_retry_stopped['/local_costmap/local_costmap']


def test_nav2_start_does_not_wait_for_pothole_ready(manager):
    manager.nav2_max_startup_time = 5.0
    manager.processes = {'navigation2': object()}
    manager.process_generations = {'navigation2': 18}
    manager.process_cancel_events = {'navigation2': threading.Event()}
    manager.process_states = {'navigation2': 'STARTING'}
    manager.process_started_at = {'navigation2': time.monotonic()}
    manager.process_maps = {'navigation2': 'map'}
    manager.pothole_ready_value = False
    manager.pothole_ready_received_monotonic = None
    manager.probe_process_health = lambda _name: (True, '', False)

    assert manager.wait_for_process_healthy('navigation2', 18)
    assert manager.process_states['navigation2'] == 'HEALTHY'


def test_pothole_layer_waits_for_nav2_health_before_enabling(
        manager, monkeypatch):
    manager.process_generations = {'navigation2': 30}
    manager.process_states = {'navigation2': 'STARTING'}
    manager.pothole_ready_value = True
    manager.pothole_ready_received_monotonic = 10.0
    manager.pothole_layer_health_check_callback = (
        ProcessManagerNode.pothole_layer_health_check_callback.__get__(
            manager, ProcessManagerNode))
    manager._sync_pothole_costmap_layers = lambda: None
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 10.1)

    manager.pothole_layer_health_check_callback()
    assert not manager.pothole_layer_desired

    manager.process_states['navigation2'] = 'HEALTHY'
    manager.pothole_layer_health_check_callback()
    assert manager.pothole_layer_desired


def test_pothole_ready_changes_only_optional_layer_state(manager, monkeypatch):
    manager.process_generations = {'navigation2': 31}
    manager.process_states = {'navigation2': 'HEALTHY'}
    manager.pothole_layer_health_check_callback = (
        ProcessManagerNode.pothole_layer_health_check_callback.__get__(
            manager, ProcessManagerNode))
    manager._sync_pothole_costmap_layers = lambda: None
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 10.0)

    manager.pothole_ready_callback(type('BoolMessage', (), {'data': True})())
    assert manager.pothole_layer_desired
    manager.pothole_ready_callback(type('BoolMessage', (), {'data': False})())
    assert not manager.pothole_layer_desired
    assert manager.process_states['navigation2'] == 'HEALTHY'
    assert manager.fault_pub.messages == []


def test_stale_pothole_ready_disables_optional_layer_only(manager, monkeypatch):
    manager.process_generations = {'navigation2': 32}
    manager.process_states = {'navigation2': 'HEALTHY'}
    manager.pothole_ready_value = True
    manager.pothole_ready_received_monotonic = 10.0
    manager.pothole_layer_desired = True
    manager.pothole_layer_health_check_callback = (
        ProcessManagerNode.pothole_layer_health_check_callback.__get__(
            manager, ProcessManagerNode))
    manager._sync_pothole_costmap_layers = lambda: None
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 11.0)

    manager.pothole_layer_health_check_callback()

    assert not manager.pothole_layer_desired
    assert manager.process_states['navigation2'] == 'HEALTHY'
    assert manager.fault_pub.messages == []


def test_optional_pothole_state_is_sent_to_both_costmaps(manager):
    class ImmediateFuture:
        def __init__(self, response):
            self._response = response

        def add_done_callback(self, callback):
            callback(self)

        def result(self):
            return self._response

    class ParameterClient:
        def __init__(self):
            self.values = []

        def service_is_ready(self):
            return True

        def call_async(self, request):
            parameter = request.parameters[0]
            self.values.append((parameter.name, parameter.value.bool_value))
            return ImmediateFuture(SimpleNamespace(results=[
                SimpleNamespace(successful=True, reason='')]))

    clients = {
        '/local_costmap/local_costmap': ParameterClient(),
        '/global_costmap/global_costmap': ParameterClient(),
    }
    manager.pothole_costmap_clients = clients
    manager.pothole_layer_applied = {name: None for name in clients}
    manager.pothole_layer_inflight = {name: None for name in clients}
    manager.pothole_layer_retry_count = {name: 0 for name in clients}
    manager.pothole_layer_retry_after = {name: 0.0 for name in clients}
    manager.pothole_layer_retry_stopped = {name: False for name in clients}
    manager.pothole_layer_desired = True
    manager._pothole_layer_parameter_done = (
        ProcessManagerNode._pothole_layer_parameter_done.__get__(
            manager, ProcessManagerNode))
    manager._sync_pothole_costmap_layers = (
        ProcessManagerNode._sync_pothole_costmap_layers.__get__(
            manager, ProcessManagerNode))
    manager._sync_pothole_costmap_layers()

    assert all(client.values == [('pothole_layer.enabled', True)]
               for client in clients.values())
    assert all(manager.pothole_layer_applied[name] is True for name in clients)

    manager.pothole_layer_desired = False
    manager._sync_pothole_costmap_layers()
    assert all(client.values[-1] == ('pothole_layer.enabled', False)
               for client in clients.values())


def test_missing_optional_layer_is_safely_disabled_without_retry(manager):
    node_name = '/local_costmap/local_costmap'
    manager.pothole_layer_applied = {node_name: None}
    manager.pothole_layer_retry_count = {node_name: 0}
    manager.pothole_layer_retry_after = {node_name: 0.0}
    manager.pothole_layer_retry_stopped = {node_name: False}
    manager._clear_pothole_layer_retry = (
        ProcessManagerNode._clear_pothole_layer_retry.__get__(
            manager, ProcessManagerNode))
    manager._schedule_pothole_layer_retry = (
        ProcessManagerNode._schedule_pothole_layer_retry.__get__(
            manager, ProcessManagerNode))

    manager._schedule_pothole_layer_retry(
        node_name, False,
        "parameter 'pothole_layer.enabled' cannot be set because it was not declared")

    assert manager.pothole_layer_applied[node_name] is False
    assert manager.pothole_layer_retry_count[node_name] == 0
    assert not manager.pothole_layer_retry_stopped[node_name]


def test_optional_layer_retry_uses_backoff_and_stops(manager, monkeypatch):
    node_name = '/local_costmap/local_costmap'
    now = [10.0]
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: now[0])
    manager.pothole_layer_retry_initial_sec = 0.25
    manager.pothole_layer_retry_max_sec = 1.0
    manager.pothole_layer_retry_limit = 3
    manager.pothole_layer_desired = True
    manager.pothole_layer_retry_count = {node_name: 0}
    manager.pothole_layer_retry_after = {node_name: 0.0}
    manager.pothole_layer_retry_stopped = {node_name: False}
    manager._schedule_pothole_layer_retry = (
        ProcessManagerNode._schedule_pothole_layer_retry.__get__(
            manager, ProcessManagerNode))

    manager._schedule_pothole_layer_retry(node_name, True, 'not ready')
    assert manager.pothole_layer_retry_count[node_name] == 1
    assert manager.pothole_layer_retry_after[node_name] == pytest.approx(10.25)
    assert not manager.pothole_layer_retry_stopped[node_name]

    now[0] = 11.0
    manager._schedule_pothole_layer_retry(node_name, True, 'not ready')
    assert manager.pothole_layer_retry_count[node_name] == 2
    assert manager.pothole_layer_retry_after[node_name] == pytest.approx(11.5)

    manager._schedule_pothole_layer_retry(node_name, True, 'not ready')
    assert manager.pothole_layer_retry_count[node_name] == 3
    assert manager.pothole_layer_retry_stopped[node_name]


def test_optional_layer_disable_keeps_retrying_after_enable_limit(
        manager, monkeypatch):
    node_name = '/global_costmap/global_costmap'
    now = [10.0]
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: now[0])
    manager.pothole_layer_desired = False
    manager.pothole_layer_retry_initial_sec = 0.25
    manager.pothole_layer_retry_max_sec = 1.0
    manager.pothole_layer_retry_limit = 2
    manager.pothole_layer_retry_count = {node_name: 0}
    manager.pothole_layer_retry_after = {node_name: 0.0}
    manager.pothole_layer_retry_stopped = {node_name: False}
    manager._schedule_pothole_layer_retry = (
        ProcessManagerNode._schedule_pothole_layer_retry.__get__(
            manager, ProcessManagerNode))

    manager._schedule_pothole_layer_retry(node_name, False, 'not ready')
    now[0] = 11.0
    manager._schedule_pothole_layer_retry(node_name, False, 'not ready')
    now[0] = 12.0
    manager._schedule_pothole_layer_retry(node_name, False, 'not ready')

    assert manager.pothole_layer_retry_count[node_name] == 3
    assert manager.pothole_layer_retry_after[node_name] == pytest.approx(13.0)
    assert not manager.pothole_layer_retry_stopped[node_name]


def test_stale_optional_layer_failure_does_not_delay_current_state(manager):
    node_name = '/local_costmap/local_costmap'
    manager.pothole_layer_desired = False
    manager.pothole_layer_retry_count = {node_name: 4}
    manager.pothole_layer_retry_after = {node_name: 20.0}
    manager.pothole_layer_retry_stopped = {node_name: True}
    manager._clear_pothole_layer_retry = (
        ProcessManagerNode._clear_pothole_layer_retry.__get__(
            manager, ProcessManagerNode))
    manager._schedule_pothole_layer_retry = (
        ProcessManagerNode._schedule_pothole_layer_retry.__get__(
            manager, ProcessManagerNode))

    manager._schedule_pothole_layer_retry(
        node_name, True, 'late enable response failed')

    assert manager.pothole_layer_retry_count[node_name] == 0
    assert manager.pothole_layer_retry_after[node_name] == 0.0
    assert not manager.pothole_layer_retry_stopped[node_name]


def test_optional_layer_call_exception_uses_same_backoff(manager, monkeypatch):
    class FailingParameterClient:
        def service_is_ready(self):
            return True

        def call_async(self, _request):
            raise RuntimeError('service transport unavailable')

    node_name = '/local_costmap/local_costmap'
    monkeypatch.setattr(
        'multi_map_navigation.process_manager.time.monotonic', lambda: 10.0)
    manager.pothole_costmap_clients = {node_name: FailingParameterClient()}
    manager.pothole_layer_desired = True
    manager.pothole_layer_applied = {node_name: None}
    manager.pothole_layer_inflight = {node_name: None}
    manager.pothole_layer_retry_count = {node_name: 0}
    manager.pothole_layer_retry_after = {node_name: 0.0}
    manager.pothole_layer_retry_stopped = {node_name: False}
    manager._schedule_pothole_layer_retry = (
        ProcessManagerNode._schedule_pothole_layer_retry.__get__(
            manager, ProcessManagerNode))
    manager._sync_pothole_costmap_layers = (
        ProcessManagerNode._sync_pothole_costmap_layers.__get__(
            manager, ProcessManagerNode))

    manager._sync_pothole_costmap_layers()

    assert manager.pothole_layer_inflight[node_name] is None
    assert manager.pothole_layer_retry_count[node_name] == 1
    assert manager.pothole_layer_retry_after[node_name] == pytest.approx(10.25)


def test_runtime_sensor_fault_is_reported_once_per_nav2_generation(manager):
    process = object()
    manager.processes = {'navigation2': process}
    manager.process_generations = {'navigation2': 31}
    manager.process_states = {'navigation2': 'HEALTHY'}
    manager.process_cancel_events = {'navigation2': threading.Event()}
    manager.sensor_fault_reported_generation = None
    manager.sensors_ready_now = lambda: (False, 'heartbeat timed out')
    manager.probe_process_health = lambda _name: (
        True, '', False)

    manager.health_check_callback()
    manager.health_check_callback()

    assert manager.fault_pub.messages == [
        'navigation2: 传感器健康故障: heartbeat timed out']
    assert manager.process_states['navigation2'] == 'FAILED'


def test_navigation_fault_cancels_goal_stops_robot_and_starts_cleanup(monkeypatch):
    navigation = NavigationManager.__new__(NavigationManager)
    navigation.state_lock = threading.RLock()
    navigation.is_navigating = True
    navigation.stack_fault_active = False
    navigation.current_goal_handle = FakeGoalHandle()
    navigation.emergency_cmd_vel_pub = FakeTwistPublisher()
    navigation.get_logger = lambda: FakeLogger()
    robot_states = []
    navigation.publish_robot_state = robot_states.append
    started_threads = []

    class FakeThread:
        def __init__(self, target, args, daemon):
            started_threads.append((target, args, daemon))

        def start(self):
            return None

    monkeypatch.setattr(
        'multi_map_navigation.navigation_manager.threading.Thread', FakeThread)

    fault = String()
    fault.data = 'navigation2: planner_server missing'
    navigation.process_fault_callback(fault)

    assert navigation.stack_fault_active
    assert navigation.current_goal_handle.cancel_count == 1
    assert robot_states == ['fault']
    assert len(navigation.emergency_cmd_vel_pub.messages) == 3
    for message in navigation.emergency_cmd_vel_pub.messages:
        assert message.linear.x == 0.0
        assert message.angular.z == 0.0
    assert started_threads == [(
        navigation._cleanup_failed_stack,
        ('navigation2: planner_server missing',),
        True,
    )]

    navigation.process_fault_callback(fault)
    assert navigation.current_goal_handle.cancel_count == 1
    assert len(navigation.emergency_cmd_vel_pub.messages) == 3


def test_localization_degraded_latches_motion_without_killing_stack():
    navigation = NavigationManager.__new__(NavigationManager)
    navigation.state_lock = threading.RLock()
    navigation.is_navigating = True
    navigation.is_map_switching = False
    navigation.pending_replan_endpoints = object()
    navigation.waypoint_list = [object()]
    navigation.current_waypoint_index = 1
    navigation._navigation_generation = 7
    navigation._active_goal_token = 11
    navigation._localization_motion_inhibited = False
    navigation._localization_release_pending = False
    goal_handle = FakeGoalHandle()
    navigation.current_goal_handle = goal_handle
    navigation.emergency_cmd_vel_pub = FakeTwistPublisher()
    navigation.get_logger = lambda: FakeLogger()
    navigation._reset_stack_recovery = lambda: None
    docking_stops = []
    navigation.stop_docking_for_fault = lambda: docking_stops.append(True)
    robot_states = []
    navigation.publish_robot_state = robot_states.append

    status = String()
    status.data = 'DEGRADED: correction target step exceeds guard'
    navigation.map_odom_status_callback(status)

    assert navigation._localization_motion_inhibited
    assert not navigation.is_navigating
    assert navigation.current_goal_handle is None
    assert navigation.waypoint_list is None
    assert goal_handle.cancel_count == 1
    assert docking_stops == [True]
    assert robot_states == ['fault']
    assert len(navigation.emergency_cmd_vel_pub.messages) == 3


def test_localization_active_only_releases_after_fresh_stopped_status():
    navigation = NavigationManager.__new__(NavigationManager)
    navigation.state_lock = threading.RLock()
    navigation._localization_motion_inhibited = True
    navigation._localization_release_pending = False
    navigation._vehicle_speed_mps = 0.2
    navigation._vehicle_status_received_monotonic = time.monotonic()
    navigation.get_logger = lambda: FakeLogger()
    robot_states = []
    navigation.publish_robot_state = robot_states.append

    status = String()
    status.data = 'ACTIVE: stationary relocalization accepted'
    navigation.map_odom_status_callback(status)

    assert navigation._localization_motion_inhibited
    assert navigation._localization_release_pending

    navigation._vehicle_speed_mps = 0.0
    navigation._vehicle_status_received_monotonic = time.monotonic()
    navigation.map_odom_status_callback(status)

    assert not navigation._localization_motion_inhibited
    assert not navigation._localization_release_pending
    assert robot_states == ['idle']


def test_map_to_odom_wait_stops_immediately_after_stack_fault():
    navigation = NavigationManager.__new__(NavigationManager)
    navigation.state_lock = threading.RLock()
    navigation.is_navigating = False
    navigation.stack_fault_active = True
    navigation.get_logger = lambda: FakeLogger()

    assert not navigation.wait_for_map_to_odom_link_tf(
        timeout_sec=600.0,
        check_interval=0.5,
    )
