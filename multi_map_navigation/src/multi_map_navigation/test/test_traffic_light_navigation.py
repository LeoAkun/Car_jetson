"""Regression tests for NavigationManager's traffic-light waypoint FSM."""

from types import SimpleNamespace
import threading

from std_msgs.msg import String

from multi_map_navigation.navigation_manager import NavigationManager


class FakeLogger:
    """Collect log messages without requiring an initialized ROS node."""

    def __init__(self):
        self.messages = []

    def _record(self, level, message):
        self.messages.append((level, message))

    def debug(self, message):
        self._record('debug', message)

    def info(self, message):
        self._record('info', message)

    def warning(self, message):
        self._record('warning', message)

    warn = warning

    def error(self, message):
        self._record('error', message)


def waypoint(waypoint_id, waypoint_type):
    """Create the waypoint fields used by the traffic-light FSM."""
    return SimpleNamespace(
        id=waypoint_id,
        name=f'waypoint-{waypoint_id}',
        type=waypoint_type,
        map_name='map1',
    )


def state_message(state):
    """Create one traffic-light state message."""
    message = String()
    message.data = state
    return message


def traffic_manager(waypoints=None, current_index=0):
    """Build a state-complete NavigationManager test double."""
    manager = NavigationManager.__new__(NavigationManager)
    manager.state_lock = threading.RLock()
    manager.waypoint_list = waypoints or [waypoint(1, 2), waypoint(2, 1)]
    manager.current_waypoint_index = current_index
    manager.current_map = 'map1'
    manager.is_navigating = True
    manager.is_map_switching = False
    manager.stack_fault_active = False
    manager.docking_hold = False
    manager._navigation_cleanup_active = False
    manager._navigation_generation = 7
    manager._active_goal_token = None
    manager.current_goal_handle = None
    manager.current_traffic_light_state = 'UNKNOWN'
    manager.waiting_for_green = False
    manager.red_seen_since_arrival = False
    manager._traffic_light_wait_context = None
    manager._stack_start_retry_timer = None
    manager._stack_start_retry_generation = 0
    manager._stack_recovery_generation = 0
    manager._stack_recovery_timer = None
    manager._stack_recovery_token = None
    manager.logger = FakeLogger()
    manager.get_logger = lambda: manager.logger
    manager.robot_states = []
    manager.publish_robot_state = manager.robot_states.append
    manager.navigation_requests = []
    manager.navigate_to_next_waypoint = (
        lambda navigation_context=None:
        manager.navigation_requests.append(navigation_context))
    manager.completions = []
    manager.complete_navigation = (
        lambda expected_generation=None:
        manager.completions.append(expected_generation))
    manager.faults = []
    manager.process_fault_callback = (
        lambda message: manager.faults.append(message.data))
    manager.start_docking = (
        lambda _waypoint: (_ for _ in ()).throw(
            AssertionError('traffic-light test must not start docking')))
    manager.trigger_map_switch = (
        lambda _waypoint: (_ for _ in ()).throw(
            AssertionError('traffic-light test must not switch maps')))
    return manager


def arrive_at_current_waypoint(manager):
    """Deliver a current navigation context as a successful arrival."""
    manager.on_goal_reached(navigation_context=(
        manager._navigation_generation,
        manager.current_waypoint_index,
    ))


def test_green_at_arrival_does_not_release_without_post_arrival_red():
    manager = traffic_manager()

    arrive_at_current_waypoint(manager)
    manager.traffic_light_state_callback(state_message('GREEN'))
    manager.traffic_light_state_callback(state_message('GREEN'))

    assert manager.waiting_for_green
    assert not manager.red_seen_since_arrival
    assert manager.current_waypoint_index == 0
    assert manager.navigation_requests == []


def test_red_before_arrival_cannot_satisfy_current_wait():
    manager = traffic_manager()

    manager.traffic_light_state_callback(state_message('RED'))
    assert manager.current_traffic_light_state == 'RED'
    assert not manager.red_seen_since_arrival

    arrive_at_current_waypoint(manager)
    assert manager.current_traffic_light_state == 'UNKNOWN'
    manager.traffic_light_state_callback(state_message('GREEN'))

    assert manager.waiting_for_green
    assert manager.current_waypoint_index == 0
    assert manager.navigation_requests == []


def test_red_unknown_green_releases_exactly_once():
    manager = traffic_manager()
    arrive_at_current_waypoint(manager)

    manager.traffic_light_state_callback(state_message('RED'))
    assert manager.red_seen_since_arrival
    manager.traffic_light_state_callback(state_message('UNKNOWN'))
    assert manager.red_seen_since_arrival
    manager.traffic_light_state_callback(state_message('GREEN'))

    assert not manager.waiting_for_green
    assert not manager.red_seen_since_arrival
    assert manager.current_waypoint_index == 1
    assert manager.navigation_requests == [(7, 1)]

    manager.traffic_light_state_callback(state_message('GREEN'))
    assert manager.current_waypoint_index == 1
    assert manager.navigation_requests == [(7, 1)]


def test_concurrent_green_callbacks_advance_only_once():
    manager = traffic_manager()
    arrive_at_current_waypoint(manager)
    manager.traffic_light_state_callback(state_message('RED'))
    barrier = threading.Barrier(3)

    def publish_green():
        barrier.wait()
        manager.traffic_light_state_callback(state_message('GREEN'))

    workers = [threading.Thread(target=publish_green) for _ in range(2)]
    for worker in workers:
        worker.start()
    barrier.wait()
    for worker in workers:
        worker.join(timeout=2.0)

    assert manager.current_waypoint_index == 1
    assert manager.navigation_requests == [(7, 1)]


def test_duplicate_arrival_does_not_erase_latched_red():
    manager = traffic_manager()
    arrive_at_current_waypoint(manager)
    manager.traffic_light_state_callback(state_message('RED'))

    arrive_at_current_waypoint(manager)

    assert manager.red_seen_since_arrival
    manager.traffic_light_state_callback(state_message('GREEN'))
    assert manager.current_waypoint_index == 1


def test_unknown_and_invalid_states_never_release_or_clear_red():
    manager = traffic_manager()
    arrive_at_current_waypoint(manager)
    manager.traffic_light_state_callback(state_message('RED'))

    manager.traffic_light_state_callback(state_message('BLUE'))
    manager.traffic_light_state_callback(state_message(' GREEN '))

    assert manager.current_traffic_light_state == 'UNKNOWN'
    assert manager.waiting_for_green
    assert manager.red_seen_since_arrival
    assert manager.current_waypoint_index == 0
    assert manager.navigation_requests == []


def test_stale_task_generation_cannot_release_replacement_task():
    manager = traffic_manager()
    arrive_at_current_waypoint(manager)
    manager.traffic_light_state_callback(state_message('RED'))
    manager._navigation_generation += 1

    manager.traffic_light_state_callback(state_message('GREEN'))

    assert not manager.waiting_for_green
    assert manager.current_waypoint_index == 0
    assert manager.navigation_requests == []


def test_each_traffic_light_waypoint_requires_a_new_red():
    route = [
        waypoint(1, 2),
        waypoint(2, 1),
        waypoint(3, 2),
        waypoint(4, 1),
    ]
    manager = traffic_manager(route)
    arrive_at_current_waypoint(manager)
    manager.traffic_light_state_callback(state_message('RED'))
    manager.traffic_light_state_callback(state_message('GREEN'))
    assert manager.current_waypoint_index == 1

    manager._advance_current_waypoint()
    assert manager.current_waypoint_index == 2
    arrive_at_current_waypoint(manager)
    manager.traffic_light_state_callback(state_message('GREEN'))

    assert manager.waiting_for_green
    assert not manager.red_seen_since_arrival
    assert manager.current_waypoint_index == 2


def test_final_traffic_light_waypoint_fails_closed():
    manager = traffic_manager([waypoint(1, 2)])

    arrive_at_current_waypoint(manager)

    assert manager.faults == [
        'TRAFFIC_LIGHT_ROUTE_INVALID: type=2 航点后没有普通出口点']
    assert manager.current_waypoint_index == 0
    assert manager.navigation_requests == []
    assert manager.completions == []


def test_traffic_light_exit_must_be_a_common_waypoint():
    manager = traffic_manager([waypoint(1, 2), waypoint(2, 4)])

    arrive_at_current_waypoint(manager)

    assert manager.faults == [
        'TRAFFIC_LIGHT_ROUTE_INVALID: '
        'type=2 航点后的出口点必须为 type=1']
    assert manager.current_waypoint_index == 0
    assert manager.navigation_requests == []
    assert manager.completions == []


def test_final_common_waypoint_still_completes_normally():
    manager = traffic_manager([waypoint(1, 1)])

    arrive_at_current_waypoint(manager)

    assert manager.completions == [7]
    assert manager.faults == []
